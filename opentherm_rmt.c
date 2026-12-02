/**
 * OpenTherm master transport on the ESP32 RMT peripheral.
 *
 * Why: the historical bit-bang driver shifts a 34-bit frame with
 * ets_delay_us(500).  Any interrupt or scheduler tick landing inside those
 * ~34 ms stretches a bit, and the boiler silently discards the malformed
 * master frame.  Field logs showed 94% of stretched frames ending in a
 * timeout.  RMT generates the frame from a symbol table in hardware, so the
 * frame shape no longer depends on CPU load, and RX gives us per-pulse
 * durations instead of a single "750 us passed" decision.
 *
 * The component is self-contained: opentherm_rmt.h carries the OpenTherm
 * types, message identifiers and the full helper API, so no other OpenTherm
 * library is needed.
 */

#include "opentherm_rmt.h"
#include "ot_manchester.h"

#include <string.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "soc/soc_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if defined(CONFIG_OPENTHERM_RMT_ENABLE) && CONFIG_OPENTHERM_RMT_ENABLE

static const char *TAG = "ot-rmt";

/* Per-frame traces (rx_done/tx_done/timeouts) are useful when bringing up the
 * physical layer, but in normal operation they add two lines per OpenTherm
 * transaction.  Keep them behind this switch; errors that mean "the frame did
 * not go out" or "the reply did not decode" stay at WARN.  To actually see
 * these lines the project log level must also allow DEBUG
 * (CONFIG_LOG_MAXIMUM_LEVEL_DEBUG). */
#ifndef OT_RMT_VERBOSE_LOG
#define OT_RMT_VERBOSE_LOG 0
#endif

#if OT_RMT_VERBOSE_LOG
#define OT_RMT_LOGD(...) ESP_LOGD(TAG, __VA_ARGS__)
#else
#define OT_RMT_LOGD(...) do { } while (0)
#endif

/* ---- OpenTherm physical layer ------------------------------------------- */

#define OT_FRAME_BITS   OT_MC_FRAME_BITS   /* start + 32 data + stop */
#define OT_HALVES       OT_MC_HALVES
#define OT_HALF_US      500

/* RMT resolution 1 MHz => one tick is one microsecond. */
#define OT_RMT_RESOLUTION_HZ 1000000

/* A Manchester half is 500 us nominal, a merged pair is 1000 us.  The
 * OpenTherm spec allows +-15% on the 1 ms bit period, so accept a generous
 * window and report anything outside the tight window as a diagnostic. */
/* RMT ping-pong halves the hardware block, so the software buffer must cover a
 * whole 68-pulse frame plus glitches; 96 symbols leaves room for both. */
#define OT_RX_SYMBOLS 96

/* TX pad: active (current drawn) is LOW, idle is HIGH. */
#define OT_TX_ACTIVE 0
#define OT_TX_IDLE   1
/* RX pad: the adapter drives active as HIGH. */
#define OT_RX_ACTIVE 1

/* Per-capture idle timeout.  RMT rejects a signal_range_max_ns above ~32.7 ms,
 * so one capture cannot span the whole pause before the slave answers.  A
 * Manchester frame never stays on one level longer than 1 ms, so 4 ms is
 * already "line is idle" while keeping the re-arm latency tiny.  Each short
 * capture is re-armed from the RX done ISR (see rmt_rx_done_cb) so the line is
 * never left deaf between captures. */
#define OT_REPLY_IDLE_US  10000

/* Total time after TX in which the slave reply may start.  OpenTherm v2.2
 * section 4.3.1: the slave answers 20..800 ms after the end of the master
 * frame.  This is a maximum wait, not a fixed pause: a normal answer arrives in
 * tens of milliseconds and the next frame follows after the 100 ms bus gap. */
#define OT_REPLY_WINDOW_US 800000
/* Give up shortly after the window closes. */
#define OT_REPLY_TIMEOUT_US (OT_REPLY_WINDOW_US + 50000)

/* ---- state -------------------------------------------------------------- */

static gpio_num_t s_pin_in;
static gpio_num_t s_pin_out;
static bool s_is_slave;

static rmt_channel_handle_t s_tx_chan;
static rmt_channel_handle_t s_rx_chan;
static rmt_encoder_handle_t s_encoder;

static rmt_symbol_word_t s_rx_buf[OT_RX_SYMBOLS];
static volatile size_t s_rx_count;
static volatile bool s_rx_done;
static volatile bool s_rx_armed;
static volatile bool s_expect_reply;
static volatile bool s_rx_aborting;
static volatile unsigned long s_reply_deadline_us;

/* Decoded halves of the last captured frame (levels and durations). */
static uint8_t  s_half_level[OT_HALVES];
static uint16_t s_half_dur[OT_HALVES];
static size_t   s_half_count;
static esp_ot_rmt_rx_stats_t s_rx_stats;

static void (*s_response_cb)(unsigned long, open_therm_response_status_t);

static volatile unsigned long s_response;
static volatile esp_ot_opentherm_status_t s_status = OT_NOT_INITIALIZED;
static volatile open_therm_response_status_t s_response_status = OT_STATUS_NONE;
static volatile unsigned long s_response_timestamp;

static unsigned long s_diag_request;
static unsigned long s_diag_started_us;
static unsigned long s_diag_response_delay_us;
static unsigned long s_diag_elapsed_us;
static unsigned long s_diag_edges_tx;
static unsigned long s_diag_tx_gap_us;
static unsigned long s_diag_last_end_us;
static unsigned long s_diag_tx_duration_us;
static unsigned long s_diag_tx_bit_max_us;
static volatile uint8_t s_diag_rx_bits;

static unsigned long s_min_tx_gap_us;

/* Task currently blocked in esp_ot_send_request().  The RX-done callback wakes
 * it as soon as a frame has been captured, so the wait is event-driven instead
 * of a 10 ms poll.  Only the OpenTherm task owns the bus, so a single handle is
 * enough. */
static TaskHandle_t s_wait_task;

/* Fallback poll period.  It only bounds how late the idle-window and internal
 * timeout checks run when no frame arrives; a real reply wakes the task at
 * once. */
#define OT_WAIT_TICK_MS 20

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
#define OT_LOCK()   portENTER_CRITICAL(&s_mux)
#define OT_UNLOCK() portEXIT_CRITICAL(&s_mux)

/* ---- RMT plumbing ------------------------------------------------------- */

static bool rx_arm_core(uint32_t idle_us);

static void IRAM_ATTR ot_notify_waiter(void)
{
    if (s_wait_task == NULL) {
        return;
    }
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_wait_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static bool IRAM_ATTR rmt_rx_done_cb(rmt_channel_handle_t chan,
                                     const rmt_rx_done_event_data_t *edata,
                                     void *ctx)
{
    (void)chan;
    (void)ctx;
    /* An aborted receive (rx_stop) also reports a done event, usually with
     * zero symbols.  Without this guard that stale event is mistaken for an
     * empty reply and ends the transaction immediately. */
    if (s_rx_aborting) {
        return false;
    }
    s_rx_count = edata->num_symbols;
    s_rx_armed = false;

    /* Empty or noise-only capture while the reply is still expected: re-arm
     * right here instead of waiting for the task.  The task loop sleeps in
     * 10 ms ticks (CONFIG_FREERTOS_HZ=100), so a task-side re-arm would leave
     * the line deaf for a third of the reply window and cut off the start of
     * a late answer.  rmt_receive() is documented as ISR-callable. */
    if (s_expect_reply && edata->num_symbols == 0 &&
        esp_timer_get_time() < s_reply_deadline_us) {
        if (rx_arm_core(OT_REPLY_IDLE_US)) {
            return false;
        }
    }

    s_rx_done = true;
    /* Wake the transaction owner immediately: it will decode the capture in
     * process() instead of waiting for the next 10 ms tick. */
    ot_notify_waiter();
    return false;
}

static void rx_stop(void)
{
    if (s_rx_chan == NULL || !s_rx_armed) {
        return;
    }
    /* Disabling and re-enabling aborts the pending transaction. */
    s_rx_aborting = true;
    rmt_disable(s_rx_chan);
    rmt_enable(s_rx_chan);
    s_rx_aborting = false;
    s_rx_armed = false;
    s_rx_done = false;
}

static bool IRAM_ATTR rx_arm_core(uint32_t idle_us)
{
    if (s_rx_chan == NULL) {
        return false;
    }
    rmt_receive_config_t cfg = {
        /* The glitch filter is limited to a few microseconds, so it only
         * suppresses real spikes; the diagnostics keep a tighter view. */
        .signal_range_min_ns = 3000,
        /* A Manchester frame never holds one level for longer than 1 ms, so a
         * longer flat level means the line is idle and the capture is over. */
        .signal_range_max_ns = idle_us * 1000,
    };
    s_rx_count = 0;
    if (rmt_receive(s_rx_chan, s_rx_buf, sizeof(s_rx_buf), &cfg) != ESP_OK) {
        return false;
    }
    s_rx_armed = true;
    return true;
}

static bool rx_start_with_idle(uint32_t idle_us)
{
    if (s_rx_chan == NULL) {
        return false;
    }
    if (s_rx_armed) {
        rx_stop();
    }
    s_rx_done = false;
    return rx_arm_core(idle_us);
}

static bool rx_start_reply(void)
{
    return rx_start_with_idle(OT_REPLY_IDLE_US);
}

static bool tx_frame(unsigned long frame)
{
    if (s_tx_chan == NULL || s_encoder == NULL) {
        return false;
    }
    rmt_symbol_word_t sym[OT_FRAME_BITS];
    for (int i = 0; i < OT_FRAME_BITS; i++) {
        bool bit;
        if (i == 0 || i == OT_FRAME_BITS - 1) {
            bit = true;                                   /* start / stop */
        } else {
            bit = (frame >> (OT_FRAME_BITS - 2 - i)) & 1u;
        }
        uint32_t d0, d1;
        uint8_t l0, l1;
        ot_mc_encode_bit(bit, OT_HALF_US, OT_TX_ACTIVE, &d0, &l0, &d1, &l1);
        sym[i].level0 = l0;
        sym[i].duration0 = d0;
        sym[i].level1 = l1;
        sym[i].duration1 = d1;
    }

    rmt_transmit_config_t cfg = {
        .loop_count = 0,
        .flags.eot_level = OT_TX_IDLE,
    };
    if (rmt_transmit(s_tx_chan, s_encoder, sym, sizeof(sym), &cfg) != ESP_OK) {
        return false;
    }
    /* 34 ms of frame plus slack; the task sleeps instead of spinning. */
    return rmt_tx_wait_all_done(s_tx_chan, 100) == ESP_OK;
}

/* ---- Manchester decoder ------------------------------------------------- */

static void stats_reset(void)
{
    memset(&s_rx_stats, 0, sizeof(s_rx_stats));
}

/* Flattens the RMT symbols into the pure decoder's pulse list, then decodes.
 * The captured halves are kept for the raw diagnostic dump. */
static bool decode_frame_polarity(unsigned long *frame, uint8_t *bits_out, bool invert)
{
    ot_mc_pulse_t pulses[OT_RX_SYMBOLS * 2];
    size_t n = 0;
    for (size_t i = 0; i < s_rx_count && n < sizeof(pulses) / sizeof(pulses[0]); i++) {
        const uint32_t dur[2] = {s_rx_buf[i].duration0, s_rx_buf[i].duration1};
        const uint8_t lvl[2] = {(uint8_t)s_rx_buf[i].level0, (uint8_t)s_rx_buf[i].level1};
        for (int k = 0; k < 2; k++) {
            if (dur[k] == 0) {
                continue;
            }
            bool active = (lvl[k] == OT_RX_ACTIVE);
            pulses[n].level = (active != invert) ? 1 : 0;
            pulses[n].dur_us = dur[k];
            n++;
        }
    }

    /* Keep the raw pulse train so a failed decode can be dumped to the serial
     * log.  Without this the "halves=0" line says nothing about whether the
     * problem is polarity, a missing reply or a malformed frame. */
    s_half_count = n < OT_HALVES ? n : OT_HALVES;
    for (size_t i = 0; i < s_half_count; i++) {
        s_half_level[i] = pulses[i].level;
        s_half_dur[i] = pulses[i].dur_us > UINT16_MAX ? UINT16_MAX : (uint16_t)pulses[i].dur_us;
    }

    uint32_t decoded = 0;
    ot_mc_stats_t st;
    memset(&st, 0, sizeof(st));
    bool ok = ot_mc_decode(pulses, n, &decoded, &st);

    s_rx_stats.halves = st.halves;
    s_rx_stats.min_us = st.min_us;
    s_rx_stats.median_us = st.median_us;
    s_rx_stats.max_us = st.max_us;
    s_rx_stats.out_of_range = st.out_of_range;
    if (bits_out) {
        *bits_out = st.bits;
    }
    if (ok) {
        *frame = decoded;
    }
    return ok;
}

/* The OpenTherm adapter on the bench inverts the line, while the bit-bang
 * driver never cared because it counted edges only.  RMT decodes levels, so the
 * same capture may be Manchester-valid only after inversion.  Try both
 * polarities and keep whichever actually decodes. */
static bool decode_frame(unsigned long *frame, uint8_t *bits_out)
{
    unsigned long f = 0;
    uint8_t b = 0;
    if (decode_frame_polarity(&f, &b, false)) {
        if (frame) *frame = f;
        if (bits_out) *bits_out = b;
        return true;
    }
    if (decode_frame_polarity(&f, &b, true)) {
        if (frame) *frame = f;
        if (bits_out) *bits_out = b;
        return true;
    }
    return false;
}

/* ---- protocol helpers (identical to the bit-bang driver) --------------- */

open_therm_message_type_t esp_ot_get_message_type(unsigned long message)
{
    return (open_therm_message_type_t)((message >> 28) & 7);
}

open_therm_message_id_t esp_ot_get_data_id(unsigned long frame)
{
    return (open_therm_message_id_t)((frame >> 16) & 0xFF);
}

bool parity(unsigned long frame)
{
    uint8_t p = 0;
    while (frame > 0) {
        if (frame & 1) {
            p++;
        }
        frame >>= 1;
    }
    return (p & 1);
}

unsigned long esp_ot_build_request(open_therm_message_type_t type,
                                   open_therm_message_id_t id,
                                   unsigned int data)
{
    unsigned long request = data;
    if (type == OT_WRITE_DATA) {
        request |= 1ul << 28;
    }
    request |= ((unsigned long)id) << 16;
    if (parity(request)) {
        request |= (1ul << 31);
    }
    return request;
}

unsigned long esp_ot_build_response(open_therm_message_type_t type,
                                    open_therm_message_id_t id,
                                    unsigned int data)
{
    unsigned long response = data;
    response |= ((unsigned long)type) << 28;
    response |= ((unsigned long)id) << 16;
    if (parity(response)) {
        response |= (1ul << 31);
    }
    return response;
}

bool esp_ot_is_valid_request(unsigned long request)
{
    if (parity(request)) {
        return false;
    }
    uint8_t msg_type = (request << 1) >> 29;
    return msg_type == (uint8_t)OT_READ_DATA || msg_type == (uint8_t)OT_WRITE_DATA;
}

bool esp_ot_is_valid_response(unsigned long response)
{
    if (parity(response)) {
        return false;
    }
    uint8_t msg_type = (response << 1) >> 29;
    return msg_type == (uint8_t)OT_READ_ACK || msg_type == (uint8_t)OT_WRITE_ACK;
}

bool esp_ot_is_valid_response_type(unsigned long response)
{
    if (parity(response)) {
        return false;
    }
    uint8_t msg_type = (response << 1) >> 29;
    return msg_type == (uint8_t)OT_DATA_INVALID || msg_type == (uint8_t)OT_UNKNOWN_DATA_ID;
}

unsigned long esp_ot_build_set_boiler_status_request(bool ch, bool dhw, bool cooling,
                                                      bool otc, bool ch2)
{
    unsigned int data = ch | (dhw << 1) | (cooling << 2) | (otc << 3) | (ch2 << 4);
    data <<= 8;
    return esp_ot_build_request(OT_READ_DATA, MSG_ID_STATUS, data);
}

unsigned long esp_ot_build_set_boiler_temperature_request(float temperature)
{
    return esp_ot_build_request(OT_WRITE_DATA, MSG_ID_T_SET,
                                esp_ot_temperature_to_data(temperature));
}

unsigned long esp_ot_build_get_boiler_temperature_request(void)
{
    return esp_ot_build_request(OT_READ_DATA, MSG_ID_TBOILER, 0);
}

bool esp_ot_is_fault(unsigned long r)        { return r & 0x1; }
bool esp_ot_is_central_heating_active(unsigned long r) { return r & 0x2; }
bool esp_ot_is_hot_water_active(unsigned long r)       { return r & 0x4; }
bool esp_ot_is_flame_on(unsigned long r)               { return r & 0x8; }
bool esp_ot_is_cooling_active(unsigned long r)         { return r & 0x10; }
bool esp_ot_is_diagnostic(unsigned long r)             { return r & 0x40; }

uint16_t esp_ot_get_uint(const unsigned long response)
{
    return (uint16_t)(response & 0xffff);
}

float esp_ot_get_float(const unsigned long response)
{
    const uint16_t u88 = esp_ot_get_uint(response);
    return (u88 & 0x8000) ? -(0x10000L - u88) / 256.0f : u88 / 256.0f;
}

unsigned int esp_ot_temperature_to_data(float temperature)
{
    if (temperature < 0) {
        temperature = 0;
    }
    if (temperature > 100) {
        temperature = 100;
    }
    return (unsigned int)(temperature * 256);
}

/* ---- transaction state machine ----------------------------------------- */

void esp_ot_process_response(void)
{
    if (s_response_cb != NULL) {
        s_response_cb(s_response, s_response_status);
    }
}

esp_ot_opentherm_status_t esp_ot_get_state(void)
{
    return s_status;
}
bool esp_ot_is_ready(void)
{
    return s_status == OT_READY;
}

open_therm_response_status_t esp_ot_get_last_response_status(void)
{
    return s_response_status;
}

unsigned long esp_ot_get_last_response(void)
{
    return s_response;
}

void esp_ot_set_min_tx_gap_ms(unsigned long gap_ms)
{
    s_min_tx_gap_us = gap_ms * 1000UL;
}

void process(void)
{
    if (s_status == OT_NOT_INITIALIZED || s_status == OT_READY) {
        return;
    }
    unsigned long now = esp_timer_get_time();

    if (s_status == OT_RESPONSE_WAITING) {
        if (s_rx_done) {
            s_rx_done = false;
            const size_t count = s_rx_count;

            /* An empty capture is just an idle window: either the ISR already
             * re-armed the receiver or the reply window closed and the task
             * timeout below decides the transaction. */
            if (count == 0) {
                return;
            }

            s_expect_reply = false;
            rx_stop();

            unsigned long frame = 0;
            uint8_t bits = 0;
            bool decoded = decode_frame(&frame, &bits);
            s_diag_rx_bits = bits;
            s_diag_response_delay_us = (s_response_timestamp != 0 && now > s_response_timestamp)
                ? (now - s_response_timestamp) : 0;
            s_response = frame;
            s_status = OT_DELAY;
            s_response_timestamp = now;
            bool id_matches = s_is_slave ||
                              esp_ot_get_data_id(frame) == esp_ot_get_data_id(s_diag_request);
            bool valid = decoded && id_matches &&
                         (s_is_slave ? esp_ot_is_valid_request(frame)
                                     : esp_ot_is_valid_response(frame));
            bool unsupported = !valid && id_matches && esp_ot_is_valid_response_type(frame);
            s_response_status = valid ? OT_STATUS_SUCCESS
                                      : (unsupported ? OT_STATUS_UNSUPPORTED : OT_STATUS_INVALID);
            OT_RMT_LOGD("OTRMT rx_done req=%08lx rsp=%08lx valid=%d type=%u id=%u req_id=%u id_match=%d halves=%u bits=%u min=%u med=%u max=%u oor=%u delay_ms=%lu",
                     s_diag_request, frame, (int)valid,
                     (unsigned)((frame >> 28) & 7u),
                     (unsigned)esp_ot_get_data_id(frame),
                     (unsigned)esp_ot_get_data_id(s_diag_request),
                     (int)id_matches,
                     (unsigned)s_half_count, (unsigned)bits,
                     s_rx_stats.min_us, s_rx_stats.median_us, s_rx_stats.max_us,
                     s_rx_stats.out_of_range,
                     s_diag_response_delay_us / 1000u);
            if (!decoded) {
                /* One line per failed frame with the raw Manchester halves.
                 * `L`/`H` is the level seen on the RX pad, the number is its
                 * duration in microseconds.  Compare with the TX frame to see
                 * whether the adapter inverts the line or the reply is being
                 * cut off mid-frame. */
                char dump[256];
                esp_ot_rmt_dump_last_rx(dump, sizeof(dump));
                ESP_LOGW(TAG, "OTRMT rx_raw req=%08lx pulses=%u %s",
                         s_diag_request, (unsigned)s_half_count, dump);
            }
            esp_ot_process_response();
            return;
        }

        if (now - s_response_timestamp > OT_REPLY_TIMEOUT_US) {
            s_expect_reply = false;
            rx_stop();
            s_status = OT_DELAY;
            s_response_timestamp = now;
            s_response_status = OT_STATUS_TIMEOUT;
            OT_RMT_LOGD("OTRMT rx_timeout req=%08lx halves=%u bits=%u delay_ms=%lu",
                     s_diag_request, (unsigned)s_rx_count, (unsigned)s_diag_rx_bits,
                     s_diag_response_delay_us / 1000u);
            esp_ot_process_response();
        }
        return;
    }

    if (s_status == OT_DELAY) {
        if (now - s_response_timestamp > 100000) {
            s_status = OT_READY;
        }
    }
}

bool esp_ot_send_request_async(unsigned long request)
{
    if (s_min_tx_gap_us != 0 && s_diag_last_end_us != 0) {
        for (;;) {
            unsigned long now = esp_timer_get_time();
            unsigned long waited = now - s_diag_last_end_us;
            if (waited >= s_min_tx_gap_us) {
                break;
            }
            /* One full tick, not pdMS_TO_TICKS(1): with CONFIG_FREERTOS_HZ=100
             * that macro yields 0, and vTaskDelay(0) only forces a reschedule,
             * so the task is runnable again immediately.  Because this task
             * outranks the Zigbee stack task, spinning here starved
             * Zigbee_main and delayed commissioning by seconds. */
            unsigned long remaining_ms = (s_min_tx_gap_us - waited + 999UL) / 1000UL;
            vTaskDelay(pdMS_TO_TICKS(remaining_ms ? remaining_ms : 1UL));
        }
    }

    if (!esp_ot_is_ready()) {
        return false;
    }

    /* Remember who is going to block in esp_ot_send_request().  The RX-done
     * ISR notifies this handle when the reply has been captured. */
    s_wait_task = xTaskGetCurrentTaskHandle();

    s_status = OT_REQUEST_SENDING;
    s_response = 0;
    s_response_status = OT_STATUS_NONE;
    s_diag_request = request;
    s_diag_started_us = esp_timer_get_time();
    s_diag_tx_gap_us = s_diag_last_end_us == 0 ? 0 :
        s_diag_started_us - s_diag_last_end_us;
    s_diag_response_delay_us = 0;
    s_diag_edges_tx = 0;
    s_diag_tx_duration_us = 0;
    s_diag_tx_bit_max_us = 0;
    s_diag_rx_bits = 0;
    s_reply_deadline_us = 0;
    s_expect_reply = false;
    stats_reset();

    /* Arm RX only AFTER the master frame is on the wire.  The reference
     * implementation (avp-avp/opentherm_library, derived from ihormelnyk)
     * never listens during TX: it sets RESPONSE_WAITING only once the frame
     * has been fully transmitted.  Listening during TX makes the adapter's
     * own echo indistinguishable from a reply and was the source of the
     * bogus "answer" captures. */

    bool sent = tx_frame(request);
    unsigned long tx_done_us = esp_timer_get_time();
    s_diag_tx_duration_us = tx_done_us - s_diag_started_us;
    /* RMT guarantees the symbol shape; report the nominal bit period so the
     * legacy "tx_stretched" diagnostic stays meaningful (and silent). */
    s_diag_tx_bit_max_us = OT_HALF_US * 2;
    /* RX is armed after TX (see below), so there is no echo capture to
     * count.  The edge counter stays 0 for the RMT backend; the bit-bang
     * value it replaces was a property of polling the pin, not of the bus. */
    s_diag_edges_tx = 0;

    /* Arm the reply capture right here: the master frame is already on the
     * wire, so nothing captured from now on can be our own echo.  If arming
     * fails the transaction will time out, but never with a bogus frame. */
    s_reply_deadline_us = tx_done_us + OT_REPLY_WINDOW_US;
    s_expect_reply = sent;
    if (!sent || !rx_start_reply()) {
        ESP_LOGW(TAG, "OTRMT rx arm failed req=%08lx", request);
    }

    if (!sent) {
        s_expect_reply = false;
        rx_stop();
        s_wait_task = NULL;
        s_status = OT_READY;
        s_response_status = OT_STATUS_TIMEOUT;
        ESP_LOGW(TAG, "OTRMT tx_failed req=%08lx", request);
        esp_ot_process_response();
        return false;
    }

    s_response_timestamp = esp_timer_get_time();
    s_status = OT_RESPONSE_WAITING;
    s_diag_last_end_us = s_response_timestamp;
    OT_RMT_LOGD("OTRMT tx_done req=%08lx type=%u id=%u gap_ms=%lu tx_ms=%lu",
             request, (unsigned)((request >> 28) & 7u), (unsigned)((request >> 16) & 0xFFu),
             s_diag_tx_gap_us / 1000u, s_diag_tx_duration_us / 1000u);
    return true;
}

unsigned long esp_ot_send_request(unsigned long request)
{
    if (!esp_ot_send_request_async(request)) {
        return 0;
    }

    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(OT_REPLY_TIMEOUT_US / 1000u + 150u);

    while (!esp_ot_is_ready()) {
        process();
        if (esp_ot_is_ready()) {
            break;
        }
        /* Sleep until the RX-done ISR reports a captured frame.  The timeout is
         * only a safety net for a missing reply and for the idle-window check;
         * a normal answer wakes the task as soon as it arrives.  Unlike the old
         * vTaskDelay(1), this never spins on the CPU and never starves the
         * lower-priority Zigbee task. */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(OT_WAIT_TICK_MS));

        if ((xTaskGetTickCount() - start) > timeout) {
            s_diag_elapsed_us = esp_timer_get_time() - s_diag_started_us;
            s_expect_reply = false;
            rx_stop();
            s_status = OT_READY;
            s_response_status = OT_STATUS_TIMEOUT;
            OT_RMT_LOGD("OTRMT tx_timeout req=%08lx elapsed_ms=%lu edges_tx=%lu bits=%u",
                     request, s_diag_elapsed_us / 1000u, s_diag_edges_tx,
                     (unsigned)s_diag_rx_bits);
            s_wait_task = NULL;
            esp_ot_process_response();
            return 0;
        }
    }

    s_wait_task = NULL;
    s_diag_elapsed_us = esp_timer_get_time() - s_diag_started_us;
    return s_response;
}

bool esp_ot_send_response(unsigned long request)
{
    if (!esp_ot_is_ready()) {
        return false;
    }
    s_status = OT_REQUEST_SENDING;
    s_response = 0;
    s_response_status = OT_STATUS_NONE;
    bool ok = tx_frame(request);
    s_status = OT_READY;
    return ok;
}

/* ---- init / teardown --------------------------------------------------- */

esp_err_t esp_ot_init(gpio_num_t pin_in,
                      gpio_num_t pin_out,
                      bool is_slave,
                      void (*response_callback)(unsigned long, open_therm_response_status_t))
{
    s_pin_in = pin_in;
    s_pin_out = pin_out;
    s_is_slave = is_slave;
    s_response_cb = response_callback;

    s_response = 0;
    s_response_status = OT_STATUS_NONE;
    s_response_timestamp = 0;
    s_diag_request = 0;
    s_diag_started_us = 0;
    s_diag_response_delay_us = 0;
    s_diag_elapsed_us = 0;
    s_diag_edges_tx = 0;
    s_diag_tx_gap_us = 0;
    s_diag_last_end_us = 0;
    s_diag_tx_duration_us = 0;
    s_diag_tx_bit_max_us = 0;
    s_diag_rx_bits = 0;
    s_min_tx_gap_us = 0;
    s_rx_armed = false;
    s_rx_done = false;
    s_expect_reply = false;
    s_rx_aborting = false;
    s_rx_count = 0;

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = pin_out,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = OT_RMT_RESOLUTION_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
        .trans_queue_depth = 2,
        .flags.init_level = OT_TX_IDLE,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_tx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_new_tx_channel: %s", esp_err_to_name(err));
        return err;
    }

    rmt_copy_encoder_config_t enc_cfg = {};
    err = rmt_new_copy_encoder(&enc_cfg, &s_encoder);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_new_copy_encoder: %s", esp_err_to_name(err));
        return err;
    }

    rmt_rx_channel_config_t rx_cfg = {
        .gpio_num = pin_in,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = OT_RMT_RESOLUTION_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL * 2,
    };
    err = rmt_new_rx_channel(&rx_cfg, &s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_new_rx_channel: %s", esp_err_to_name(err));
        return err;
    }

    rmt_rx_event_callbacks_t cbs = { .on_recv_done = rmt_rx_done_cb };
    err = rmt_rx_register_event_callbacks(s_rx_chan, &cbs, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_rx_register_event_callbacks: %s", esp_err_to_name(err));
        return err;
    }

    err = rmt_enable(s_tx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_enable(tx): %s", esp_err_to_name(err));
        return err;
    }
    err = rmt_enable(s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_enable(rx): %s", esp_err_to_name(err));
        return err;
    }

    /* OpenTherm masters keep the line idle for a moment after power-up. */
    vTaskDelay(pdMS_TO_TICKS(1000));

    s_status = OT_READY;
    ESP_LOGI(TAG, "OpenTherm RMT initialized: in=%d out=%d", (int)pin_in, (int)pin_out);
    return ESP_OK;
}

/* ---- diagnostics ------------------------------------------------------- */

void esp_ot_get_transaction_diagnostics(esp_ot_transaction_diagnostics_t *out)
{
    if (out == NULL) {
        return;
    }
    OT_LOCK();
    out->request = s_diag_request;
    out->response = s_response;
    out->elapsed_us = s_diag_elapsed_us;
    out->response_delay_us = s_diag_response_delay_us;
    /* Cumulative error statistics are intentionally not collected: the
     * driver's UART log is the single debugging source.  The fields stay in
     * the public struct for API compatibility. */
    out->transactions = 0;
    out->timeouts = 0;
    out->invalids = 0;
    out->unsupported = 0;
    out->rx_bits = s_diag_rx_bits;
    out->edges_tx = s_diag_edges_tx;
    out->tx_gap_us = s_diag_tx_gap_us;
    out->tx_duration_us = s_diag_tx_duration_us;
    out->tx_bit_max_us = s_diag_tx_bit_max_us;
    out->status = s_response_status;
    OT_UNLOCK();
}

size_t esp_ot_rmt_dump_last_rx(char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return 0;
    }
    buf[0] = '\0';
    size_t pos = 0;
    for (size_t i = 0; i < s_half_count; i++) {
        int w = snprintf(buf + pos, len - pos, "%s%c%u", pos ? " " : "",
                         s_half_level[i] == OT_RX_ACTIVE ? 'H' : 'L',
                         (unsigned)s_half_dur[i]);
        if (w < 0 || (size_t)w >= len - pos) {
            buf[pos] = '\0';
            break;
        }
        pos += (size_t)w;
    }
    return pos;
}

void esp_ot_rmt_get_last_rx_stats(esp_ot_rmt_rx_stats_t *out)
{
    if (out != NULL) {
        *out = s_rx_stats;
    }
}

/* ---- high-level requests ---------------------------------------------- */

unsigned long esp_ot_set_boiler_status(bool ch, bool dhw, bool cooling, bool otc, bool ch2)
{
    return esp_ot_send_request(esp_ot_build_set_boiler_status_request(ch, dhw, cooling, otc, ch2));
}

bool esp_ot_set_boiler_temperature(float temperature)
{
    return esp_ot_is_valid_response(
        esp_ot_send_request(esp_ot_build_set_boiler_temperature_request(temperature)));
}

bool esp_ot_set_dhw_setpoint(float temperature)
{
    unsigned int data = esp_ot_temperature_to_data(temperature);
    return esp_ot_is_valid_response(
        esp_ot_send_request(esp_ot_build_request(OT_WRITE_DATA, MSG_ID_TDHW_SET, data)));
}

bool esp_ot_set_modulation_level(int percent)
{
    return esp_ot_is_valid_response(
        esp_ot_send_request(esp_ot_build_request(OT_WRITE_DATA, MSG_ID_MAX_REL_MOD_LEVEL_SETTING,
                                                 (unsigned int)percent)));
}

static float read_float_id(open_therm_message_id_t id)
{
    unsigned long response = esp_ot_send_request(esp_ot_build_request(OT_READ_DATA, id, 0));
    return esp_ot_is_valid_response(response) ? esp_ot_get_float(response) : 0.0f;
}

static uint16_t read_uint_id(open_therm_message_id_t id)
{
    unsigned long response = esp_ot_send_request(esp_ot_build_request(OT_READ_DATA, id, 0));
    return esp_ot_is_valid_response(response) ? esp_ot_get_uint(response) : 0;
}

float esp_ot_get_boiler_temperature(void) { return read_float_id(MSG_ID_TBOILER); }
float esp_ot_get_return_temperature(void) { return read_float_id(MSG_ID_TRET); }
float esp_ot_get_dhw_temperature(void)    { return read_float_id(MSG_ID_TDHW); }
float esp_ot_get_exhaust_temperature(void){ return read_float_id(MSG_ID_TEXHAUST); }
float esp_ot_get_dhw2_temperature(void)   { return read_float_id(MSG_ID_TDHW2); }
float esp_ot_get_modulation(void)         { return read_float_id(MSG_ID_REL_MOD_LEVEL); }
float esp_ot_get_ch2_flow(void)           { return read_float_id(MSG_ID_TR_SET_CH2); }
float esp_ot_get_pressure(void)           { return read_float_id(MSG_ID_CH_PRESSURE); }
float esp_ot_get_outside_temperature(void){ return read_float_id(MSG_ID_TOUTSIDE); }
float esp_ot_get_flow_rate(void)          { return read_float_id(MSG_ID_DHW_FLOW_RATE); }
float esp_ot_get_ch_max_setpoint(void)    { return read_float_id(MSG_ID_MAX_TSET); }
float esp_ot_get_dhw_setpoint(void)       { return read_float_id(MSG_ID_TDHW_SET); }

unsigned char esp_ot_get_fault(void)
{
    return (unsigned char)((esp_ot_send_request(
        esp_ot_build_request(OT_READ_DATA, MSG_ID_ASF_FLAGS, 0)) >> 8) & 0xff);
}

uint16_t esp_ot_get_fault_code(void)
{
    return read_uint_id(MSG_ID_ASF_FLAGS);
}

uint16_t esp_ot_get_oem_diagnostic_code(void)
{
    return read_uint_id(MSG_ID_OEM_DDIAGNOSTIC_CODE);
}

unsigned long ot_reset(void)
{
    return esp_ot_send_request(esp_ot_build_request(OT_WRITE_DATA, MSG_ID_REMOTE_REQUEST, 1));
}

unsigned long esp_ot_get_slave_product_version(void)
{
    return esp_ot_send_request(
        esp_ot_build_request(OT_READ_DATA, MSG_ID_SLAVE_VERSION, 0));
}

float esp_ot_get_slave_ot_version(void)
{
    return read_float_id(MSG_ID_OPENTERM_VERSION_SLAVE);
}

esp_ot_slave_config_t esp_ot_get_slave_configuration(void)
{
    uint16_t result = read_uint_id(MSG_ID_S_CONFIG_S_MEMEBER_ID_CODE);
    uint8_t flags = (uint8_t)((result & 0xFF00) >> 8);
    esp_ot_slave_config_t cfg = {
        .dhw_present = (flags & (1 << 0)) != 0,
        .control_type = (flags & (1 << 1)) != 0,
        .cooling_supported = (flags & (1 << 2)) != 0,
        .dhw_config = (flags & (1 << 3)) != 0,
        .pump_control_allowed = (flags & (1 << 4)) != 0,
        .ch2_present = (flags & (1 << 5)) != 0,
    };
    return cfg;
}

static esp_ot_min_max_t min_max_from_uint(uint16_t result)
{
    esp_ot_min_max_t mm = { .min = (uint8_t)(result & 0xFF),
                            .max = (uint8_t)((result >> 8) & 0xFF) };
    return mm;
}

esp_ot_min_max_t esp_ot_get_ch_upper_lower_bounds(void)
{
    return min_max_from_uint(read_uint_id(MSG_ID_MAX_TSET_UB_MAX_TSET_LB));
}

esp_ot_min_max_t esp_ot_get_dhw_upper_lower_bounds(void)
{
    return min_max_from_uint(read_uint_id(MSG_ID_TDHW_SET_UBT_DHW_SET_LB));
}

esp_ot_min_max_t esp_ot_get_heat_curve_ul_bounds(void)
{
    return min_max_from_uint(read_uint_id(MSG_ID_OTC_HEAT_CURVE_UL_BOUNDS));
}

esp_ot_cap_mod_t esp_ot_get_max_capacity_min_modulation(void)
{
    uint16_t result = read_uint_id(MSG_ID_MAX_CAPACITY_MIN_MOD_LEVEL);
    esp_ot_cap_mod_t cap = {
        .kw = (uint16_t)((result >> 8) & 0xFF),
        .min_modulation = (int)(result & 0xFF),
    };
    return cap;
}

esp_ot_asf_flags_t esp_ot_get_asf_flags(void)
{
    uint16_t faults = esp_ot_get_fault_code();
    uint8_t fault_codes = (uint8_t)((faults >> 8) & 0xFF);
    esp_ot_asf_flags_t flags = {
        .diag_code = esp_ot_get_oem_diagnostic_code(),
        .fault_code = (char)(faults & 0xFF),
        .is_service_request = (fault_codes & (1 << 0)) != 0,
        .can_reset = (fault_codes & (1 << 1)) != 0,
        .is_low_water_press = (fault_codes & (1 << 2)) != 0,
        .is_gas_flame_fault = (fault_codes & (1 << 3)) != 0,
        .is_air_press_fault = (fault_codes & (1 << 4)) != 0,
        .is_water_over_temp = (fault_codes & (1 << 5)) != 0,
    };
    return flags;
}

#endif /* CONFIG_OPENTHERM_RMT_ENABLE */
