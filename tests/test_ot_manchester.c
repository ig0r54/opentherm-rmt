/*
 * Host test for the OpenTherm Manchester codec.
 *   cc -std=c11 -Wall -Wextra -o /tmp/t tests/test_ot_manchester.c && /tmp/t
 *
 * Builds an RMT-like pulse list from a protocol frame (including the merged
 * trailing stop-bit half), decodes it back and checks the failure modes that
 * matter in the field: truncated capture, missing mid-bit transition and
 * out-of-window halves.
 */
#include <stdio.h>
#include <stdlib.h>

#include "../ot_manchester.h"

static int failures;

static void check(bool cond, const char *what)
{
    if (!cond) {
        printf("FAIL: %s\n", what);
        failures++;
    }
}

/* Builds pulses the way the RMT receiver would: consecutive identical levels
 * merge into one pulse of twice the duration.  'active' is 1. */
static size_t build_pulses(uint32_t frame, uint16_t half_us, ot_mc_pulse_t *out, size_t cap)
{
    uint8_t levels[OT_MC_HALVES];
    uint16_t durs[OT_MC_HALVES];
    size_t n = 0;
    for (int i = 0; i < OT_MC_FRAME_BITS; i++) {
        bool bit = (i == 0 || i == OT_MC_FRAME_BITS - 1)
                       ? true
                       : ((frame >> (OT_MC_FRAME_BITS - 2 - i)) & 1u) != 0;
        uint32_t d0, d1;
        uint8_t l0, l1;
        ot_mc_encode_bit(bit, half_us, 1, &d0, &l0, &d1, &l1);
        levels[n] = l0; durs[n++] = (uint16_t)d0;
        levels[n] = l1; durs[n++] = (uint16_t)d1;
    }
    /* The idle half after the stop bit is the line going idle and is not
     * captured as a separate pulse; the decoder restores it. */
    n--;

    size_t out_n = 0;
    for (size_t i = 0; i < n && out_n < cap; i++) {
        if (out_n > 0 && out[out_n - 1].level == levels[i]) {
            out[out_n - 1].dur_us += durs[i];
        } else {
            out[out_n].level = levels[i];
            out[out_n].dur_us = durs[i];
            out_n++;
        }
    }
    return out_n;
}

int main(void)
{
    const uint32_t frames[] = {
        0x00000300u, 0xC0000042u, 0x80191F00u, 0xFFFFFFFFu, 0x00000000u,
    };
    ot_mc_pulse_t pulses[128];
    ot_mc_stats_t st;
    uint32_t out;

    for (size_t f = 0; f < sizeof(frames) / sizeof(frames[0]); f++) {
        size_t n = build_pulses(frames[f], 500, pulses, 128);
        check(n > 0, "pulses built");
        bool ok = ot_mc_decode(pulses, n, &out, &st);
        check(ok, "frame decodes");
        check(out == frames[f], "frame round-trips");
        check(st.bits == 32, "32 bits recovered");
        check(st.halves == OT_MC_HALVES, "68 halves recovered");
        check(st.out_of_range == 0, "no out-of-window halves");
    }

    /* Real-world timing drift: a half at 560 us is still inside the nominal
     * window, 600 us is not and must be flagged while still decoding. */
    {
        size_t n = build_pulses(0x00000300u, 560, pulses, 128);
        check(ot_mc_decode(pulses, n, &out, &st), "560 us frame decodes");
        check(out == 0x00000300u, "560 us frame round-trips");
        check(st.out_of_range == 0, "560 us halves are inside the window");
    }
    {
        size_t n = build_pulses(0x00000300u, 600, pulses, 128);
        check(ot_mc_decode(pulses, n, &out, &st), "600 us frame decodes");
        check(st.out_of_range > 0, "600 us halves are flagged");
    }

    /* Slightly slow half (540 us) must still be inside the nominal window. */
    {
        size_t n = build_pulses(0x00000300u, 540, pulses, 128);
        check(ot_mc_decode(pulses, n, &out, &st), "540 us frame decodes");
        check(st.out_of_range == 0, "540 us halves are inside the window");
    }

    /* Truncated capture: the boiler stopped mid-frame.  The decoder must
     * reject it and report how many bits it got. */
    {
        size_t n = build_pulses(0x00000300u, 500, pulses, 128);
        check(!ot_mc_decode(pulses, n / 2, &out, &st), "truncated frame rejected");
        check(st.bits < 32 && st.bits > 0, "truncation reports partial bit count");
    }

    /* No mid-bit transition: hold one level for a whole bit. */
    {
        ot_mc_pulse_t broken[4] = {
            {.level = 1, .dur_us = 1000},
            {.level = 0, .dur_us = 1000},
            {.level = 1, .dur_us = 1000},
            {.level = 0, .dur_us = 1000},
        };
        check(!ot_mc_decode(broken, 4, &out, &st), "non-Manchester rejected");
    }

    /* Leading idle before the start bit must be skipped, not decoded. */
    {
        size_t n = build_pulses(0x80191F00u, 500, pulses, 128);
        ot_mc_pulse_t shifted[130];
        shifted[0].level = 0;
        shifted[0].dur_us = 5000;
        for (size_t i = 0; i < n; i++) {
            shifted[i + 1] = pulses[i];
        }
        check(ot_mc_decode(shifted, n + 1, &out, &st), "leading idle skipped");
        check(out == 0x80191F00u, "leading idle frame round-trips");
    }

    /* Empty / pure noise capture. */
    {
        ot_mc_pulse_t noise[3] = {
            {.level = 1, .dur_us = 20},
            {.level = 0, .dur_us = 30},
            {.level = 1, .dur_us = 5000},
        };
        check(!ot_mc_decode(noise, 3, &out, &st), "noise rejected");
    }

    if (failures == 0) {
        printf("all Manchester codec tests passed\n");
    }
    return failures == 0 ? 0 : 1;
}
