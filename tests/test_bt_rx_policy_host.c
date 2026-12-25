/*
 * test_bt_rx_policy_host.c - Host ASan+UBSan unit test for QcomBt7850 RX watchdog & IRQ policy (v2.1.6.0).
 */
#include <assert.h>
#include <stdio.h>
#include "QcomBtRxPolicy.h"

int main(void) {
    const uint64_t t0 = 50000000ULL; /* 5.0 s */

    /* 1. No IRQ connected -> tight 2ms polling fallback regardless of display/windows */
    assert(qcombt_rx_wait_timeout_ms(0, 0, 0, t0, 0ULL, 0ULL) == 2U);
    assert(qcombt_rx_wait_timeout_ms(0, 1, 1, t0, 0ULL, 0ULL) == 2U);

    /* 2. IRQ connected, no IRQ observed yet, idle -> 500ms initial check */
    assert(qcombt_rx_wait_timeout_ms(1, 0, 0, t0, 0ULL, 0ULL) == 500U);
    assert(qcombt_rx_wait_timeout_ms(1, 0, 1, t0, 0ULL, 0ULL) == 500U);

    /* 3. Proven IRQ-driven RX, idle screen ON -> 1000ms */
    assert(qcombt_rx_wait_timeout_ms(1, 1, 0, t0, 0ULL, 0ULL) == 1000U);

    /* 4. Proven IRQ-driven RX, idle screen OFF -> 30000ms (0.03 Hz) */
    assert(qcombt_rx_wait_timeout_ms(1, 1, 1, t0, 0ULL, 0ULL) == 30000U);

    /* 5. Active traffic window -> 4 ms guard (v2.1.10.0). Was 16 ms, which the
     *    default 15.625 ms tick rounded up to 31.25 ms; repro2 measured that same
     *    31.25 ms ceiling again at ~133 Hz (7.5 ms period) = 4.17 report periods. */
    assert(qcombt_rx_wait_timeout_ms(1, 1, 0, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL) == QCOMBT_ACTIVE_GUARD_MS);
    assert(QCOMBT_ACTIVE_GUARD_MS == 4U);
    /* Active window expires -> returns to normal 1000ms / 30000ms */
    assert(qcombt_rx_wait_timeout_ms(1, 1, 0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL) == 1000U);
    assert(qcombt_rx_wait_timeout_ms(1, 1, 1, t0 + QCOMBT_ACTIVE_WINDOW_100NS, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL) == 30000U);

    /* 6. Missed-IRQ fast recovery (2ms for 64ms) - NEVER permanent sticky 100ms! */
    uint64_t fastUntil = t0 + QCOMBT_RECOVERY_WINDOW_100NS;
    assert(qcombt_rx_wait_timeout_ms(1, 1, 0, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, fastUntil) == 2U);
    assert(qcombt_rx_wait_timeout_ms(1, 1, 1, t0, 0ULL, fastUntil) == 2U);
    /* Once recovery window expires, normal policy is automatically restored */
    assert(qcombt_rx_wait_timeout_ms(1, 1, 0, fastUntil, 0ULL, fastUntil) == 1000U);
    assert(qcombt_rx_wait_timeout_ms(1, 1, 1, fastUntil, 0ULL, fastUntil) == 30000U);

    /* 7. H4 resync decoupled from short watchdog waits */
    assert(qcombt_should_resync_h4(0, t0 + 20000000ULL, t0) == 0);
    assert(qcombt_should_resync_h4(1, t0 + 160000ULL, t0) == 0); /* 16 ms partial frame preserved */
    assert(qcombt_should_resync_h4(1, t0 + 9999999ULL, t0) == 0);
    assert(qcombt_should_resync_h4(1, t0 + QCOMBT_H4_RESYNC_IDLE_100NS, t0) == 1); /* >= 1s idle resyncs */

    /* 8. TX watermark & RX RFR watermark invariants */
    assert(qcombt_tx_watermark_words(48U) == 24U);
    assert(qcombt_tx_watermark_words(16U) == 8U);
    assert(qcombt_tx_watermark_words(8U) == 4U);
    assert(qcombt_tx_watermark_words(4U) == 2U);
    assert(qcombt_rx_rfr_watermark_words(48U) == 24U);
    assert(qcombt_rx_rfr_watermark_words(16U) == 8U);
    assert(qcombt_rx_rfr_watermark_words(8U) == 6U);
    assert(qcombt_rx_rfr_watermark_words(4U) == 2U);

    /* 9. GENI RX IRQ clear mask acknowledges LAST & FIFO error bits independently of RX_LAST metadata */
    assert(qcombt_rx_irq_clear_mask(QCOMBT_S_RX_FIFO_WATERMARK_BIT | QCOMBT_S_RX_FIFO_LAST_BIT)
           == (QCOMBT_S_RX_FIFO_WATERMARK_BIT | QCOMBT_S_RX_FIFO_LAST_BIT));
    assert(qcombt_rx_irq_clear_mask(QCOMBT_S_RX_FIFO_LAST_BIT) == QCOMBT_S_RX_FIFO_LAST_BIT);
    assert(qcombt_rx_irq_clear_mask(0x0F00003FU) == 0x0F00003FU);
    assert(qcombt_rx_irq_clear_mask(0xF0FFFFC0U) == 0U);
    assert(qcombt_rx_irq_clear_mask(0U) == 0U);

    /* 10. Kernel timer granularity regression (v2.1.8.0) -- the measured root cause of
     *     BLE mouse 30.7-32.6 ms ACL gaps under BT PAN + heavy load. A relative wait is
     *     rounded UP to whole ticks, so at the default 15.625 ms tick the old 16 ms guard
     *     actually slept 31.25 ms (~2x a 15.7 ms report period) and the "2 ms" fallback
     *     slept 15.625 ms. */
    assert(qcombt_effective_wait_100ns(16U, QCOMBT_DEFAULT_TICK_100NS) == 312500ULL); /* 31.25 ms */
    assert(qcombt_effective_wait_100ns(2U,  QCOMBT_DEFAULT_TICK_100NS) == 156250ULL); /* 15.625 ms */
    /* Both must therefore request high resolution. */
    assert(qcombt_wait_needs_hires(2U) == 1);
    assert(qcombt_wait_needs_hires(4U) == 1);
    assert(qcombt_wait_needs_hires(16U) == 1);
    /* Long idle waits must NOT keep the raised resolution (power). */
    assert(qcombt_wait_needs_hires(500U) == 0);
    assert(qcombt_wait_needs_hires(1000U) == 0);
    assert(qcombt_wait_needs_hires(30000U) == 0);
    assert(qcombt_wait_needs_hires(0U) == 0);
    /* With the requested 0.5 ms resolution the new 4 ms guard is honoured closely and
     * stays well below one BLE HID report period, unlike the old effective 31.25 ms. */
    uint64_t eff2 = qcombt_effective_wait_100ns(2U, QCOMBT_TIMER_RES_HIREQ_100NS);
    assert(eff2 == 20000ULL);                                  /* exactly 2 ms */
    assert(eff2 < 75000ULL);                                   /* < 7.5 ms (133 Hz, repro2) */
    assert(eff2 < 157000ULL);                                  /* < 15.7 ms (66 Hz, round 1) */
    /* The active guard must stay under the FASTEST observed report period, and the
     * old effective 31.25 ms must be strictly worse than it (the measured bug).
     * The factor was 10 when the guard was 2 ms (31.25/2 = 15.6); the guard is now
     * 4 ms, so the real ratio is 31.25/4 = 7.81. Assert the recomputed ratio. */
    uint64_t guard = (uint64_t)qcombt_rx_wait_timeout_ms(1, 1, 0, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL) * 10000ULL;
    assert(guard < 75000ULL);
    assert(qcombt_effective_wait_100ns(16U, QCOMBT_DEFAULT_TICK_100NS) > guard * 7ULL);
    assert(qcombt_effective_wait_100ns(16U, QCOMBT_DEFAULT_TICK_100NS) / guard == 7ULL);
    assert(qcombt_effective_wait_100ns(2U, QCOMBT_TIMER_RES_HIREQ_100NS) == 20000ULL);
    /* Same requested value, different tick -> different real latency (the bug). */
    assert(qcombt_effective_wait_100ns(16U, QCOMBT_DEFAULT_TICK_100NS)
           != qcombt_effective_wait_100ns(16U, QCOMBT_TIMER_RES_HIREQ_100NS));
    /* Zero tick must not divide by zero. */
    assert(qcombt_effective_wait_100ns(4U, 0ULL) == 40000ULL);
    /* Every timeout the policy can return is classified consistently. */
    assert(qcombt_wait_needs_hires(qcombt_rx_wait_timeout_ms(0, 0, 0, t0, 0ULL, 0ULL)) == 1);
    assert(qcombt_wait_needs_hires(qcombt_rx_wait_timeout_ms(1, 1, 0, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL)) == 1);
    assert(qcombt_wait_needs_hires(qcombt_rx_wait_timeout_ms(1, 1, 0, t0, 0ULL, 0ULL)) == 0);
    assert(qcombt_wait_needs_hires(qcombt_rx_wait_timeout_ms(1, 1, 1, t0, 0ULL, 0ULL)) == 0);

    /* ---- 11. CPU regression fixed in v2.1.10.0 ----
     * v2.1.9.0 burned ~50% of one core whenever a BLE HID mouse was connected:
     * a 2000 ms active window renewed every 7.5-15 ms never expired, and the guard
     * spun 40x50us=2ms per pass. These assertions lock the fix in. */

    /* 11a. The active window must expire between BLE reports of an IDLE mouse.
     *      2000 ms could not; 64 ms must. */
    assert(QCOMBT_ACTIVE_WINDOW_100NS == 640000ULL);
    assert(QCOMBT_ACTIVE_WINDOW_100NS < 20000000ULL);
    {
        /* Mouse stops moving: last byte at t0, nothing after. */
        uint64_t lastByte = t0;
        uint64_t activeUntil = lastByte + QCOMBT_ACTIVE_WINDOW_100NS;
        /* Still inside the window right after the last report. */
        assert(qcombt_rx_wait_timeout_ms(1, 1, 0, lastByte + 10000ULL, activeUntil, 0ULL) == QCOMBT_ACTIVE_GUARD_MS);
        /* 100 ms later the window is gone -> normal IRQ-driven idle wait. */
        assert(qcombt_rx_wait_timeout_ms(1, 1, 0, lastByte + 1000000ULL, activeUntil, 0ULL) == 1000U);
        assert(qcombt_rx_wait_timeout_ms(1, 1, 1, lastByte + 1000000ULL, activeUntil, 0ULL) == 30000U);
        /* The OLD 2000 ms window would still be "active" here (the bug). */
        assert(lastByte + 1000000ULL < lastByte + 20000000ULL);
    }

    /* 11b. Busy-poll is EVIDENCE-GATED: mere traffic must NOT trigger a spin. */
    assert(qcombt_should_busy_poll(1, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL) == 0);
    assert(qcombt_should_busy_poll(1, t0, 0ULL, 0ULL) == 0);
    /* Only a proven missed IRQ (fast-recovery window open) may spin. */
    assert(qcombt_should_busy_poll(1, t0, 0ULL, t0 + QCOMBT_RECOVERY_WINDOW_100NS) == 1);
    assert(qcombt_should_busy_poll(1, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, t0 + QCOMBT_RECOVERY_WINDOW_100NS) == 1);
    /* Recovery window expiry stops the spin even if traffic continues. */
    assert(qcombt_should_busy_poll(1, t0 + QCOMBT_RECOVERY_WINDOW_100NS,
                                   t0 + QCOMBT_ACTIVE_WINDOW_100NS,
                                   t0 + QCOMBT_RECOVERY_WINDOW_100NS) == 0);
    /* No IRQ connected -> the separate polling path owns it, never this spin. */
    assert(qcombt_should_busy_poll(0, t0, 0ULL, t0 + QCOMBT_RECOVERY_WINDOW_100NS) == 0);

    /* 11c. Per-pass spin budget shrank 4x: 2 ms -> 500 us. */
    assert(qcombt_busy_poll_budget_us() == 500U);
    assert(QCOMBT_BUSY_POLL_SLICE_US == 50U);
    assert(QCOMBT_BUSY_POLL_MAX_SLICES == 10U);

    /* 11d. Hard duty cap: even a permanent IRQ-loss storm cannot exceed 2% of a core. */
    assert(qcombt_spin_duty_percent(QCOMBT_SPIN_BUDGET_US_DEFAULT) == 2U);
    assert(qcombt_spin_duty_percent(QCOMBT_SPIN_BUDGET_US_MAX) == 20U);
    assert(qcombt_spin_duty_percent(0U) == 0U);
    {
        /* Reproduce the v2.1.9.0 storm: 130 passes/s, all wanting to spin. */
        uint64_t winStart = t0;
        uint32_t spent = 0U;
        uint32_t totalUs = 0U;
        /* 130 passes inside one 100 ms window is 13 passes; use 1000 passes over 1 s. */
        for (uint32_t i = 0; i < 1000U; ++i) {
            uint64_t now = t0 + (uint64_t)i * 10000ULL; /* 1 ms apart = 1000 Hz */
            uint32_t allow = qcombt_spin_allowance_us(now, &winStart, &spent,
                                                      QCOMBT_SPIN_BUDGET_US_DEFAULT);
            if (allow != 0U) {
                qcombt_spin_charge_us(&spent, allow, QCOMBT_SPIN_BUDGET_US_DEFAULT);
                totalUs += allow;
            }
        }
        /* 1 s = 10 windows of 100 ms, each capped at 2000 us. */
        assert(totalUs <= 10U * QCOMBT_SPIN_BUDGET_US_DEFAULT);
        assert(totalUs > 0U);
        /* Duty over that second must be <= 2% of one core, not ~26%. */
        assert((totalUs * 100U) / 1000000U <= 2U);
    }

    /* 11e. Allowance/charging edge cases. */
    {
        uint64_t ws = t0;
        uint32_t spent = 0U;
        /* budget 0 = spin disabled entirely. */
        assert(qcombt_spin_allowance_us(t0, &ws, &spent, 0U) == 0U);
        /* Fresh window grants one full pass. */
        assert(qcombt_spin_allowance_us(t0, &ws, &spent, QCOMBT_SPIN_BUDGET_US_DEFAULT) == 500U);
        qcombt_spin_charge_us(&spent, 500U, QCOMBT_SPIN_BUDGET_US_DEFAULT);
        assert(spent == 500U);
        /* Exhaust the budget -> no more spinning inside this window. */
        qcombt_spin_charge_us(&spent, 1500U, QCOMBT_SPIN_BUDGET_US_DEFAULT);
        assert(spent == QCOMBT_SPIN_BUDGET_US_DEFAULT);
        assert(qcombt_spin_allowance_us(t0 + 1000ULL, &ws, &spent, QCOMBT_SPIN_BUDGET_US_DEFAULT) == 0U);
        /* Window rollover resets the allowance. */
        assert(qcombt_spin_allowance_us(t0 + QCOMBT_SPIN_WINDOW_100NS, &ws, &spent,
                                        QCOMBT_SPIN_BUDGET_US_DEFAULT) == 500U);
        assert(spent == 0U);
        /* Partial remainder smaller than a full pass is granted as-is. */
        ws = t0; spent = QCOMBT_SPIN_BUDGET_US_DEFAULT - 120U;
        assert(qcombt_spin_allowance_us(t0, &ws, &spent, QCOMBT_SPIN_BUDGET_US_DEFAULT) == 120U);
        /* Charging saturates, never wraps. */
        spent = QCOMBT_SPIN_BUDGET_US_DEFAULT - 10U;
        qcombt_spin_charge_us(&spent, 500U, QCOMBT_SPIN_BUDGET_US_DEFAULT);
        assert(spent == QCOMBT_SPIN_BUDGET_US_DEFAULT);
        /* Clock going backwards restarts the window instead of underflowing. */
        ws = t0 + 5000000ULL; spent = 1000U;
        assert(qcombt_spin_allowance_us(t0, &ws, &spent, QCOMBT_SPIN_BUDGET_US_DEFAULT) == 500U);
        assert(spent == 0U);
    }

    /* ---- 12. Hi-res hysteresis: no more ON/OFF thrash (and no log-flush storm) ---- */
    {
        uint64_t idleSince = 0ULL;
        /* Not held + needed -> acquire immediately (latency first). */
        assert(qcombt_hires_hold_decision(0, 1, t0, &idleSince) == 1);
        assert(idleSince == 0ULL);
        /* Not held + not needed -> stay off. */
        assert(qcombt_hires_hold_decision(0, 0, t0, &idleSince) == 0);
        /* Held, need drops -> linger starts, still held. */
        assert(qcombt_hires_hold_decision(1, 0, t0, &idleSince) == 1);
        assert(idleSince == t0);
        /* Brief pause (mouse between reports) must NOT release. */
        assert(qcombt_hires_hold_decision(1, 0, t0 + 100000ULL, &idleSince) == 1);  /* +10 ms */
        assert(qcombt_hires_hold_decision(1, 0, t0 + 2000000ULL, &idleSince) == 1); /* +200 ms */
        /* Need returns mid-linger -> timer resets, no ON/OFF pair was emitted. */
        assert(qcombt_hires_hold_decision(1, 1, t0 + 2100000ULL, &idleSince) == 1);
        assert(idleSince == 0ULL);
        /* Now really idle: linger starts again and expires after 250 ms. */
        assert(qcombt_hires_hold_decision(1, 0, t0 + 3000000ULL, &idleSince) == 1);
        assert(idleSince == t0 + 3000000ULL);
        assert(qcombt_hires_hold_decision(1, 0, idleSince + QCOMBT_HIRES_LINGER_100NS - 1ULL, &idleSince) == 1);
        assert(qcombt_hires_hold_decision(1, 0, idleSince + QCOMBT_HIRES_LINGER_100NS, &idleSince) == 0);
        /* Long idle stays released. */
        assert(qcombt_hires_hold_decision(0, 0, idleSince + 50000000ULL, &idleSince) == 0);
        /* A 130 Hz mouse alternating need/no-need must not thrash: count transitions. */
        idleSince = 0ULL;
        int held = 0;
        uint32_t transitions = 0U;
        for (uint32_t i = 0; i < 260U; ++i) {
            uint64_t now = t0 + (uint64_t)i * 76923ULL; /* ~7.69 ms = 130 Hz */
            int needs = (i % 2U == 0U) ? 1 : 0;         /* worst-case alternation */
            int want = qcombt_hires_hold_decision(held, needs, now, &idleSince);
            if (want != held) { transitions++; held = want; }
        }
        assert(transitions == 1U);   /* exactly one acquire, zero releases */
    }

    /* ---- 13. Registry tuning: defaults, clamping, and full opt-out ---- */
    {
        QCOMBT_RX_TUNING t;
        qcombt_tuning_defaults(&t);
        assert(t.active_window_ms == 64U);
        assert(t.guard_ms == QCOMBT_ACTIVE_GUARD_MS);
        assert(t.hires_enable == 1U);
        assert(t.busy_poll_enable == 1U);
        assert(t.spin_budget_us == QCOMBT_SPIN_BUDGET_US_DEFAULT);
        qcombt_tuning_clamp(&t);
        assert(t.active_window_ms == 64U);   /* defaults survive clamping unchanged */
        assert(t.guard_ms == 4U);
        assert(t.spin_budget_us == 2000U);

        /* Out-of-range / hostile registry values are clamped, never trusted. */
        t.active_window_ms = 0xFFFFFFFFU; t.guard_ms = 0U;
        t.hires_enable = 7U; t.busy_poll_enable = 99U; t.spin_budget_us = 0xFFFFFFFFU;
        qcombt_tuning_clamp(&t);
        assert(t.active_window_ms == QCOMBT_ACTIVE_WINDOW_MS_MAX);
        assert(t.guard_ms == QCOMBT_ACTIVE_GUARD_MS);  /* 0 is invalid for a guard */
        assert(t.hires_enable == 1U);                  /* non-zero normalises to 1 */
        assert(t.busy_poll_enable == 1U);
        assert(t.spin_budget_us == QCOMBT_SPIN_BUDGET_US_MAX);

        /* Full opt-out: everything off must yield pure IRQ + long idle waits. */
        QCOMBT_RX_TUNING off;
        qcombt_tuning_defaults(&off);
        off.active_window_ms = 0U; off.hires_enable = 0U;
        off.busy_poll_enable = 0U; off.spin_budget_us = 0U;
        qcombt_tuning_clamp(&off);
        assert(off.active_window_ms == 0U);   /* 0 window is a VALID "off", not clamped away */
        assert(off.spin_budget_us == 0U);
        assert(off.hires_enable == 0U);
        /* With the window disabled the caller passes active_until=0 -> idle policy. */
        assert(qcombt_rx_wait_timeout_ms_tuned(1, 1, 0, t0, 0ULL, 0ULL, &off) == 1000U);
        assert(qcombt_rx_wait_timeout_ms_tuned(1, 1, 1, t0, 0ULL, 0ULL, &off) == 30000U);
        /* Spin fully disabled even inside a genuine recovery window. */
        assert(qcombt_should_busy_poll_tuned(1, t0, 0ULL, t0 + QCOMBT_RECOVERY_WINDOW_100NS, &off) == 0);
        assert(qcombt_spin_allowance_us(t0, &(uint64_t){t0}, &(uint32_t){0U}, off.spin_budget_us) == 0U);
        /* Hi-res never held when disabled, even if a short wait wants it. */
        uint64_t idleSince = 0ULL;
        assert(qcombt_hires_hold_decision_tuned(1, 1, t0, &idleSince, &off) == 0);
        assert(qcombt_hires_hold_decision_tuned(0, 1, t0, &idleSince, &off) == 0);

        /* Custom guard honoured only inside the active window, not elsewhere. */
        QCOMBT_RX_TUNING cust;
        qcombt_tuning_defaults(&cust);
        cust.guard_ms = 8U;
        qcombt_tuning_clamp(&cust);
        assert(qcombt_rx_wait_timeout_ms_tuned(1, 1, 0, t0, t0 + 640000ULL, 0ULL, &cust) == 8U);
        assert(qcombt_rx_wait_timeout_ms_tuned(1, 1, 0, t0, 0ULL, 0ULL, &cust) == 1000U);
        /* Fast-recovery still wins over the custom active guard. */
        assert(qcombt_rx_wait_timeout_ms_tuned(1, 1, 0, t0, t0 + 640000ULL, t0 + 640000ULL, &cust) == 2U);
        /* No-IRQ path is untouched by tuning. */
        assert(qcombt_rx_wait_timeout_ms_tuned(0, 0, 0, t0, 0ULL, 0ULL, &cust) == 2U);
        /* Tuned spin still works when enabled. */
        assert(qcombt_should_busy_poll_tuned(1, t0, 0ULL, t0 + QCOMBT_RECOVERY_WINDOW_100NS, &cust) == 1);
    }

    /* ---- 14. Latency must NOT regress: the guard still beats every observed report period ---- */
    {
        uint64_t guardHires = qcombt_effective_wait_100ns(QCOMBT_ACTIVE_GUARD_MS, QCOMBT_TIMER_RES_HIREQ_100NS);
        assert(guardHires == 40000ULL);       /* exactly 4 ms with hires held */
        assert(guardHires < 75000ULL);        /* < 7.5 ms fastest observed BLE period */
        assert(guardHires < 157000ULL);       /* < 15.7 ms round-1 period */
        /* Without hires the same request would round up to a whole tick (why hires stays). */
        assert(qcombt_effective_wait_100ns(QCOMBT_ACTIVE_GUARD_MS, QCOMBT_DEFAULT_TICK_100NS) == 156250ULL);
        assert(qcombt_wait_needs_hires(QCOMBT_ACTIVE_GUARD_MS) == 1);
        /* The old 31.25 ms bug remains strictly worse than the new guard. */
        assert(qcombt_effective_wait_100ns(16U, QCOMBT_DEFAULT_TICK_100NS) > guardHires * 7ULL);
        /* Recovery wait unchanged at 2 ms. */
        assert(qcombt_effective_wait_100ns(2U, QCOMBT_TIMER_RES_HIREQ_100NS) == 20000ULL);
    }

    printf("PASS: test_bt_rx_policy_host (all assertions passed)\n");
    return 0;
}
