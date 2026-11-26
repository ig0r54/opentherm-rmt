/*
 * Pure Manchester encoder/decoder for OpenTherm.
 *
 * Deliberately free of ESP-IDF dependencies so it can be unit-tested on the
 * host (see tests/test_ot_manchester.c).  The RMT driver feeds captured pulse
 * durations into ot_mc_decode() and the encoder helpers build the symbol
 * durations for transmission.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define OT_MC_FRAME_BITS 34
#define OT_MC_HALVES     (OT_MC_FRAME_BITS * 2)

/* Capture window for a single Manchester half.  The spec allows +-15% on the
 * 1 ms bit, i.e. 850..1150 us per bit, so a half may drift to ~425..575 us;
 * the outer bounds are deliberately generous and the tight bounds are only
 * used to count suspicious halves. */
#define OT_MC_HALF_MIN      350
#define OT_MC_HALF_MAX      700
#define OT_MC_FULL_MIN      750
#define OT_MC_FULL_MAX     1300
#define OT_MC_HALF_NOM_MIN  450
#define OT_MC_HALF_NOM_MAX  575

/* One captured pulse: level on the RX pin and its duration. */
typedef struct {
    uint8_t  level;   /* 1 = active level on RX */
    uint32_t dur_us;
} ot_mc_pulse_t;

typedef struct {
    uint16_t halves;        /* valid halves decoded */
    uint16_t min_us;
    uint16_t median_us;
    uint16_t max_us;
    uint16_t out_of_range;  /* halves outside the nominal window */
    uint8_t  bits;          /* complete protocol bits recovered */
} ot_mc_stats_t;

/* Definitions follow below as `static inline`, so each translation unit gets
 * its own copy and the driver needs no extra object file. */
/* How many pulses a frame occupies when idle-level merging is not applied. */
#define OT_MC_PULSES_FOR_FRAME OT_MC_FRAME_BITS

/* ------------------------------------------------------------------ */

static inline uint16_t ot_mc__median(const uint16_t *v, size_t n)
{
    uint16_t tmp[OT_MC_HALVES];
    if (n == 0 || n > OT_MC_HALVES) {
        return 0;
    }
    memcpy(tmp, v, n * sizeof(*tmp));
    for (size_t i = 1; i < n; i++) {
        uint16_t key = tmp[i];
        size_t j = i;
        while (j > 0 && tmp[j - 1] > key) {
            tmp[j] = tmp[j - 1];
            j--;
        }
        tmp[j] = key;
    }
    return tmp[n / 2];
}

static inline void ot_mc__stats_add(ot_mc_stats_t *st, uint16_t dur_us)
{
    if (st->halves == 0) {
        st->min_us = dur_us;
        st->max_us = dur_us;
    } else {
        if (dur_us < st->min_us) st->min_us = dur_us;
        if (dur_us > st->max_us) st->max_us = dur_us;
    }
    if (dur_us < OT_MC_HALF_NOM_MIN || dur_us > OT_MC_HALF_NOM_MAX) {
        st->out_of_range++;
    }
    if (st->halves < UINT16_MAX) {
        st->halves++;
    }
}

/* Decodes captured pulses into a 32-bit OpenTherm frame (start/stop bits
 * stripped).  Returns true only for a complete, Manchester-valid frame whose
 * start and stop bits are both '1'.  stats is always filled in. */
static inline bool ot_mc_decode(const ot_mc_pulse_t *pulses, size_t count,
                                uint32_t *frame, ot_mc_stats_t *stats)
{
    uint8_t  levels[OT_MC_HALVES];
    uint16_t durs[OT_MC_HALVES];
    size_t   n = 0;
    bool     ended = false;
    ot_mc_stats_t st;
    memset(&st, 0, sizeof(st));

    for (size_t i = 0; i < count && !ended; i++) {
        const uint32_t d = pulses[i].dur_us;
        const uint8_t  lvl = pulses[i].level;

        if (d == 0) {
            continue;
        }
        /* Leading idle before the start bit: inactive level, or anything
         * longer than a whole Manchester bit. */
        if (n == 0 && ((d > OT_MC_FULL_MAX) || lvl == 0)) {
            continue;
        }

        int units;
        if (d >= OT_MC_HALF_MIN && d <= OT_MC_HALF_MAX) {
            units = 1;
        } else if (d >= OT_MC_FULL_MIN && d <= OT_MC_FULL_MAX) {
            units = 2;   /* two halves of the same level merged by the pad */
        } else if (n >= OT_MC_HALVES - 1) {
            ended = true; /* trailing idle after a complete frame */
            break;
        } else {
            st.bits = (uint8_t)(n / 2);
            if (stats) *stats = st;
            return false;
        }

        const uint16_t per_unit = (uint16_t)(d / (uint32_t)units);
        for (int u = 0; u < units; u++) {
            if (n >= OT_MC_HALVES) {
                ended = true;
                break;
            }
            levels[n] = lvl;
            durs[n] = per_unit;
            ot_mc__stats_add(&st, per_unit);
            n++;
        }
    }

    /* The second half of the stop bit merges with the idle line and is not
     * captured as a separate pulse; restore it. */
    if (n == OT_MC_HALVES - 1) {
        levels[n] = !levels[n - 1];
        durs[n] = 500;
        ot_mc__stats_add(&st, 500);
        n++;
    }

    st.median_us = ot_mc__median(durs, n);
    if (n < OT_MC_HALVES) {
        st.bits = (uint8_t)(n / 2);
        if (stats) *stats = st;
        return false;
    }

    uint32_t result = 0;
    for (int b = 0; b < OT_MC_FRAME_BITS; b++) {
        const uint8_t first = levels[2 * b];
        const uint8_t second = levels[2 * b + 1];
        if (first == second) {
            st.bits = (uint8_t)b;
            if (stats) *stats = st;
            return false;   /* no mid-bit transition: not Manchester */
        }
        const bool bit = (first != 0);
        if (b == 0 || b == OT_MC_FRAME_BITS - 1) {
            if (!bit) {
                st.bits = 0;
                if (stats) *stats = st;
                return false;   /* start/stop must be '1' */
            }
        } else {
            result = (result << 1) | (bit ? 1u : 0u);
        }
    }

    st.bits = 32;
    if (frame) *frame = result;
    if (stats) *stats = st;
    return true;
}

/* Fills two durations/levels for one protocol bit at half_bit_us each.
 * bit==true is active->idle, bit==false is idle->active. */
static inline void ot_mc_encode_bit(bool bit, uint32_t half_bit_us, uint8_t active_level,
                                    uint32_t *dur0, uint8_t *lvl0,
                                    uint32_t *dur1, uint8_t *lvl1)
{
    *dur0 = half_bit_us;
    *dur1 = half_bit_us;
    *lvl0 = bit ? active_level : (uint8_t)!active_level;
    *lvl1 = bit ? (uint8_t)!active_level : active_level;
}
