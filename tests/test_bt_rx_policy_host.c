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

    /* 5. Active traffic window -> 2 ms tight guard (v2.1.9.0). Was 16 ms, which the
     *    default 15.625 ms tick rounded up to 31.25 ms; repro2 measured that same
     *    31.25 ms ceiling again at ~133 Hz (7.5 ms period) = 4.17 report periods. */
    assert(qcombt_rx_wait_timeout_ms(1, 1, 0, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL) == 2U);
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
     * old effective 31.25 ms must be strictly worse than both (the measured bug). */
    uint64_t guard = (uint64_t)qcombt_rx_wait_timeout_ms(1, 1, 0, t0, t0 + QCOMBT_ACTIVE_WINDOW_100NS, 0ULL) * 10000ULL;
    assert(guard < 75000ULL);
    assert(qcombt_effective_wait_100ns(16U, QCOMBT_DEFAULT_TICK_100NS) > guard * 10ULL);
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

    printf("PASS: test_bt_rx_policy_host (all assertions passed)\n");
    return 0;
}
