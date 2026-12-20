/*
 * QcomBtRxPolicy.h - Pure-C UART14 RX fallback timeout & IRQ acknowledgement policy for QcomBt7850.
 *
 * Host unit-testable (zero WDM dependencies).
 */
#ifndef QCOMBT_RX_POLICY_H
#define QCOMBT_RX_POLICY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QCOMBT_S_RX_FIFO_WATERMARK_BIT (1U << 26)
#define QCOMBT_S_RX_FIFO_LAST_BIT      (1U << 27)
#define QCOMBT_RX_FIFO_LAST_STATUS_BIT (1U << 31)
/* Bits 0..5 (CMD_DONE/OVERRUN/FAILURE/etc.), 24..25 (RX_FIFO_RD/WR_ERR), 26 (WATERMARK), 27 (LAST) */
#define QCOMBT_S_RX_IRQ_ENABLE_MASK    0x0F00003FU

#define QCOMBT_RECOVERY_WINDOW_100NS   640000ULL   /* 64 ms */
#define QCOMBT_ACTIVE_WINDOW_100NS     20000000ULL /* 2000 ms (keeps BLE HID mice responsive across brief pauses) */
#define QCOMBT_H4_RESYNC_IDLE_100NS    10000000ULL /* 1000 ms */

/* Time-limited RX watchdog policy (eliminates permanent sticky 100 ms degradation):
 * - Disconnected IRQ: 2 ms tight polling fallback.
 * - Missed-IRQ fast recovery window (64 ms after fallback caught unread FIFO bytes): 2 ms,
 *   automatically restoring normal IRQ-driven waits once the window expires.
 * - Active traffic window (2000 ms after last received byte): 4 ms tight safety guard.
 *   Was 16 ms, which the default 15.625 ms kernel tick rounded up to 31.25 ms and
 *   therefore cost a whole extra BLE HID report period on every late RX IRQ.
 *   4 ms is only meaningful together with qcombt_wait_needs_hires() raising the
 *   timer resolution; it stays well under one ~15.7 ms report period.
 * - Initial pre-first-IRQ window: 500 ms.
 * - Screen-off idle: 30000 ms (0.03 Hz).
 * - Screen-on idle: 1000 ms (strictly < Windows 2-4s HCI command timeout). */
static inline uint32_t qcombt_rx_wait_timeout_ms(
    int irq_connected,
    int seen_irq,
    int display_off,
    uint64_t now_100ns,
    uint64_t active_until_100ns,
    uint64_t fast_until_100ns)
{
    if (!irq_connected) {
        return 2U;
    }
    if (now_100ns < fast_until_100ns) {
        return 2U;
    }
    if (now_100ns < active_until_100ns) {
        return 4U;
    }
    if (!seen_irq) {
        return 500U;
    }
    if (display_off) {
        return 30000U;
    }
    return 1000U;
}

static inline int qcombt_should_resync_h4(
    int rx_in_frame,
    uint64_t now_100ns,
    uint64_t last_byte_100ns)
{
    if (!rx_in_frame || last_byte_100ns == 0ULL || now_100ns < last_byte_100ns) {
        return 0;
    }
    return (now_100ns - last_byte_100ns) >= QCOMBT_H4_RESYNC_IDLE_100NS ? 1 : 0;
}

/* ---- Kernel timer granularity compensation (v2.1.8.0) ----
 *
 * A relative KeWaitForMultipleObjects timeout is rounded UP to a whole number of
 * kernel timer ticks. With the default ~15.625 ms (64 Hz) tick that means:
 *   request  2 ms -> 1 tick  = 15.625 ms  (the "tight" fallback was never tight)
 *   request 16 ms -> 2 ticks = 31.250 ms  (~2x a 15.7 ms BLE HID report period)
 * So every missed/delayed UART14 RX IRQ cost a full extra report period, which is
 * exactly the 30.7-32.6 ms ACL gap bursts measured on a BLE mouse while a BT PAN
 * link and heavy system load made IRQ delivery late.
 *
 * Fix: while a short watchdog wait is in effect, raise the system timer resolution
 * so the requested timeout is actually honoured, and restore it once we go back to
 * long idle waits (no permanent power cost).
 */
#define QCOMBT_TIMER_RES_HIREQ_100NS   5000ULL   /* 0.5 ms requested resolution */
#define QCOMBT_DEFAULT_TICK_100NS      156250ULL /* 15.625 ms default tick */
/* Waits at or below this need high resolution to be meaningful. */
#define QCOMBT_SHORT_WAIT_MAX_MS       16U

/* 1 when the caller must hold high timer resolution for this wait. */
static inline int qcombt_wait_needs_hires(uint32_t wait_ms)
{
    return (wait_ms != 0U && wait_ms <= QCOMBT_SHORT_WAIT_MAX_MS) ? 1 : 0;
}

/* Effective wake-up latency of a relative wait under a given tick, in 100 ns units.
 * Used by tests/diagnostics to show why 16 ms became ~31 ms at the default tick. */
static inline uint64_t qcombt_effective_wait_100ns(uint32_t wait_ms, uint64_t tick_100ns)
{
    if (tick_100ns == 0ULL) {
        return (uint64_t)wait_ms * 10000ULL;
    }
    uint64_t want = (uint64_t)wait_ms * 10000ULL;
    uint64_t ticks = (want + tick_100ns - 1ULL) / tick_100ns; /* ceil */
    if (ticks == 0ULL) {
        ticks = 1ULL;
    }
    return ticks * tick_100ns;
}

static inline uint32_t qcombt_tx_watermark_words(uint32_t tx_depth)
{
    if (tx_depth >= 16U) {
        return tx_depth / 2U;
    }
    if (tx_depth > 4U) {
        return tx_depth - 4U;
    }
    return 2U;
}

static inline uint32_t qcombt_rx_rfr_watermark_words(uint32_t rx_depth)
{
    /* Deassert RTS/RFR at half FIFO depth (24/48 words = 96 B / 300 us @ 3.2 Mbps skid margin)
     * so concurrent A2DP + BLE HID + Wi-Fi DPC bursts never overrun the GENI RX FIFO. */
    if (rx_depth >= 16U) {
        return rx_depth / 2U;
    }
    if (rx_depth > 4U) {
        return rx_depth - 2U;
    }
    return 2U;
}

/* Acknowledge all captured, handled secondary RX IRQ sources independently of FIFO RX_LAST
 * metadata (matching Linux qcom_geni_serial.c so a latched S_RX_FIFO_LAST when RX_LAST=0
 * never stays pending and triggers an IRQ storm / empty wake loop). */
static inline uint32_t qcombt_rx_irq_clear_mask(uint32_t s_irq_status)
{
    return s_irq_status & QCOMBT_S_RX_IRQ_ENABLE_MASK;
}

#ifdef __cplusplus
}
#endif

#endif /* QCOMBT_RX_POLICY_H */
