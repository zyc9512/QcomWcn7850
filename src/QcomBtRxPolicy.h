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
#define QCOMBT_ACTIVE_WINDOW_100NS     640000ULL   /* 64 ms (v2.1.10.0: was 2000 ms, see CPU note below) */
#define QCOMBT_H4_RESYNC_IDLE_100NS    10000000ULL /* 1000 ms */

/* ---- CPU cost regression fixed in v2.1.10.0 ----
 *
 * v2.1.9.0 removed the BLE mouse stutter but burned ~50% of one core whenever any
 * BLE HID mouse stayed connected (measured 45.6-56.9%, ~130 wakeups/s, System PID 4).
 * Two compounding causes, both arithmetic consequences of the old constants:
 *
 *  1. The active window was 2000 ms and was renewed by EVERY received byte. A BLE
 *     HID link delivers a report every 7.5-15 ms, i.e. the window was renewed ~267x
 *     before it could ever expire, so "active" effectively meant "link exists".
 *     The RX thread therefore never left the tight loop, even with the mouse idle.
 *  2. Inside that window the guard spun 40 x 50 us = 2 ms per pass and then waited
 *     2 ms: a 4 ms cycle at ~130 Hz = ~52% of one core, matching the measurement.
 *
 * Fix: the active window is back to 64 ms, so it only covers real traffic and expires
 * ~64 ms after the last byte. An idle mouse falls back to the normal IRQ-driven
 * 1000 ms / 30000 ms waits (~1 wakeup/s). Latency is preserved because a mouse that
 * is actually moving keeps renewing the window with its own reports.
 *
 * Time-limited RX watchdog policy (eliminates permanent sticky 100 ms degradation):
 * - Disconnected IRQ: 2 ms tight polling fallback.
 * - Missed-IRQ fast recovery window (64 ms after fallback caught unread FIFO bytes): 2 ms,
 *   automatically restoring normal IRQ-driven waits once the window expires.
 * - Active traffic window (64 ms after last received byte): 4 ms safety guard.
 *   16 ms was wrong because the default 15.625 ms tick rounded it up to 31.25 ms;
 *   4 ms with the 0.5 ms resolution held is honoured exactly and stays under the
 *   fastest observed 7.5 ms BLE HID report period. It is a *timeout fallback* only:
 *   the IRQ still delivers data immediately, so this costs no latency when healthy.
 * - Initial pre-first-IRQ window: 500 ms.
 * - Screen-off idle: 30000 ms (0.03 Hz).
 * - Screen-on idle: 1000 ms (strictly < Windows 2-4s HCI command timeout). */
#define QCOMBT_ACTIVE_GUARD_MS         4U

/* Runtime-tunable policy (registry: HKR\Parameters). Host-testable, no WDM types. */
typedef struct _QCOMBT_RX_TUNING {
    uint32_t active_window_ms;   /* 0 disables the active-window guard entirely */
    uint32_t guard_ms;           /* active-window timeout fallback */
    uint32_t hires_enable;       /* 0 = never raise the system timer resolution */
    uint32_t busy_poll_enable;   /* 0 = never busy-poll (pure IRQ + timeout) */
    uint32_t spin_budget_us;     /* max busy-poll microseconds per 100 ms window */
} QCOMBT_RX_TUNING;

#define QCOMBT_SPIN_WINDOW_100NS       1000000ULL /* 100 ms accounting window */
#define QCOMBT_SPIN_BUDGET_US_DEFAULT  2000U      /* <= 2% of one core, hard ceiling */
#define QCOMBT_SPIN_BUDGET_US_MAX      20000U     /* user override ceiling: 20% */
#define QCOMBT_ACTIVE_WINDOW_MS_MAX    2000U
#define QCOMBT_GUARD_MS_MAX            16U

static inline void qcombt_tuning_defaults(QCOMBT_RX_TUNING *t)
{
    t->active_window_ms = (uint32_t)(QCOMBT_ACTIVE_WINDOW_100NS / 10000ULL);
    t->guard_ms         = QCOMBT_ACTIVE_GUARD_MS;
    t->hires_enable     = 1U;
    t->busy_poll_enable = 1U;
    t->spin_budget_us   = QCOMBT_SPIN_BUDGET_US_DEFAULT;
}

/* Clamp untrusted registry input. Booleans normalise to 0/1; 0 is a valid "off". */
static inline void qcombt_tuning_clamp(QCOMBT_RX_TUNING *t)
{
    if (t->active_window_ms > QCOMBT_ACTIVE_WINDOW_MS_MAX) {
        t->active_window_ms = QCOMBT_ACTIVE_WINDOW_MS_MAX;
    }
    if (t->guard_ms == 0U || t->guard_ms > QCOMBT_GUARD_MS_MAX) {
        t->guard_ms = QCOMBT_ACTIVE_GUARD_MS;
    }
    t->hires_enable     = t->hires_enable     ? 1U : 0U;
    t->busy_poll_enable = t->busy_poll_enable ? 1U : 0U;
    if (t->spin_budget_us > QCOMBT_SPIN_BUDGET_US_MAX) {
        t->spin_budget_us = QCOMBT_SPIN_BUDGET_US_MAX;
    }
}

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
        return QCOMBT_ACTIVE_GUARD_MS;
    }
    if (!seen_irq) {
        return 500U;
    }
    if (display_off) {
        return 30000U;
    }
    return 1000U;
}

/* Same policy with user tuning applied. active_until is computed by the caller from
 * tuning.active_window_ms, so a 0 window simply never matches and the guard is off. */
static inline uint32_t qcombt_rx_wait_timeout_ms_tuned(
    int irq_connected,
    int seen_irq,
    int display_off,
    uint64_t now_100ns,
    uint64_t active_until_100ns,
    uint64_t fast_until_100ns,
    const QCOMBT_RX_TUNING *t)
{
    uint32_t ms = qcombt_rx_wait_timeout_ms(irq_connected, seen_irq, display_off,
                                          now_100ns, active_until_100ns, fast_until_100ns);
    if (irq_connected && now_100ns >= fast_until_100ns && now_100ns < active_until_100ns) {
        ms = t->guard_ms;
    }
    return ms;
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

/* ---- Hi-res hold hysteresis (v2.1.10.0) ----
 *
 * The CPU report showed [TIMER] hires ON / OFF appearing in repeated PAIRS. Each
 * transition also flushed the whole 64 KB log file synchronously from the RX thread,
 * so a mouse alternating between "moving" and "brief pause" caused a storm of
 * ExSetTimerResolution calls plus synchronous disk I/O on the hot path.
 *
 * Hysteresis: acquire immediately when a short wait needs it (latency first), but
 * release only after the need has been absent for QCOMBT_HIRES_LINGER_100NS. This
 * collapses the ON/OFF thrash into a single hold across a burst of reports, and an
 * idle link still releases the resolution promptly.
 */
#define QCOMBT_HIRES_LINGER_100NS      2500000ULL /* 250 ms */

/* Decide the desired hold state.
 *   held        : current state (0/1)
 *   needs       : qcombt_wait_needs_hires(wait_ms)
 *   now         : current time
 *   idle_since  : time the need last went away (only meaningful when needs == 0)
 * Returns 1 to hold, 0 to release. *idle_since is updated when the need drops. */
static inline int qcombt_hires_hold_decision(int held,
                                             int needs,
                                             uint64_t now_100ns,
                                             uint64_t *idle_since_100ns)
{
    if (needs) {
        *idle_since_100ns = 0ULL;
        return 1;
    }
    if (!held) {
        return 0;
    }
    if (*idle_since_100ns == 0ULL || now_100ns < *idle_since_100ns) {
        *idle_since_100ns = now_100ns;
        return 1;   /* start the linger period */
    }
    return (now_100ns - *idle_since_100ns < QCOMBT_HIRES_LINGER_100NS) ? 1 : 0;
}

/* Tuning-aware wrapper: hires_enable=0 must never hold a raised resolution. */
static inline int qcombt_hires_hold_decision_tuned(int held,
                                                   int needs,
                                                   uint64_t now_100ns,
                                                   uint64_t *idle_since_100ns,
                                                   const QCOMBT_RX_TUNING *t)
{
    if (!t->hires_enable) {
        *idle_since_100ns = 0ULL;
        return 0;
    }
    return qcombt_hires_hold_decision(held, needs, now_100ns, idle_since_100ns);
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

/* ---- Evidence-gated busy-poll guard (v2.1.10.0) ----
 *
 * v2.1.9.0 spun whenever the *active* window was open. Because a connected BLE HID
 * mouse renews that window every 7.5-15 ms, the spin ran forever: 2 ms of
 * KeStallExecutionProcessor per pass at ~130 Hz = ~26% of a core from spinning alone,
 * ~52% including the 2 ms wait. That is the CPU regression this version fixes.
 *
 * The spin is now EVIDENCE-GATED: it only runs inside the fast-recovery window, which
 * is entered ONLY when a timeout actually found unread bytes in the RX FIFO, i.e. when
 * the hardware has proven that IRQ delivery is unreliable right now. Healthy IRQ
 * delivery (the normal case, and the case in the CPU report: st=0x00000000) never
 * spins at all. Latency is still protected there by the hires-guarded short timeout.
 *
 * Two independent bounds keep the worst case cheap even during a real IRQ-loss storm:
 *   - per pass: QCOMBT_BUSY_POLL_MAX_SLICES x QCOMBT_BUSY_POLL_SLICE_US = 500 us
 *   - per 100 ms: spin_budget_us (default 2000 us) = at most 2% of one core
 */
#define QCOMBT_BUSY_POLL_SLICE_US      50U     /* 50 us per KeStallExecutionProcessor slice */
#define QCOMBT_BUSY_POLL_MAX_SLICES    10U     /* <= 500 us of busy polling per pass */

/* 1 when the caller should busy-poll the FIFO instead of trusting a timed wait.
 * active_until is deliberately NOT consulted: mere traffic is not evidence of a
 * missed IRQ, and treating it as such is exactly the v2.1.9.0 CPU regression. */
static inline int qcombt_should_busy_poll(int irq_connected,
                                          uint64_t now_100ns,
                                          uint64_t active_until_100ns,
                                          uint64_t fast_until_100ns)
{
    (void)active_until_100ns;
    if (!irq_connected) {
        return 0;   /* no IRQ: existing 2 ms polling path already handles it */
    }
    return (now_100ns < fast_until_100ns) ? 1 : 0;
}

/* Tuning-aware gate: busy_poll_enable=0 turns the spin off completely. */
static inline int qcombt_should_busy_poll_tuned(int irq_connected,
                                                uint64_t now_100ns,
                                                uint64_t active_until_100ns,
                                                uint64_t fast_until_100ns,
                                                const QCOMBT_RX_TUNING *t)
{
    if (!t->busy_poll_enable) {
        return 0;
    }
    return qcombt_should_busy_poll(irq_connected, now_100ns, active_until_100ns, fast_until_100ns);
}

/* Per-pass busy-poll budget in microseconds (bounded, for tests/diagnostics). */
static inline uint32_t qcombt_busy_poll_budget_us(void)
{
    return QCOMBT_BUSY_POLL_SLICE_US * QCOMBT_BUSY_POLL_MAX_SLICES;
}

/* Sliding-window spin accounting. *win_start is the start of the current 100 ms
 * accounting window, *spent_us the microseconds already spun inside it. Returns the
 * number of microseconds this pass may still spin (0 = must not spin). */
static inline uint32_t qcombt_spin_allowance_us(uint64_t now_100ns,
                                                uint64_t *win_start_100ns,
                                                uint32_t *spent_us,
                                                uint32_t budget_us)
{
    if (budget_us == 0U) {
        return 0U;
    }
    if (now_100ns < *win_start_100ns) {          /* counter went backwards: restart */
        *win_start_100ns = now_100ns;
        *spent_us = 0U;
    } else if (now_100ns - *win_start_100ns >= QCOMBT_SPIN_WINDOW_100NS) {
        *win_start_100ns = now_100ns;
        *spent_us = 0U;
    }
    if (*spent_us >= budget_us) {
        return 0U;
    }
    uint32_t left = budget_us - *spent_us;
    uint32_t per_pass = qcombt_busy_poll_budget_us();
    return (left < per_pass) ? left : per_pass;
}

/* Charge consumed spin time. Saturates at the budget so it can never wrap. */
static inline void qcombt_spin_charge_us(uint32_t *spent_us, uint32_t used_us, uint32_t budget_us)
{
    if (used_us >= budget_us || *spent_us >= budget_us - used_us) {
        *spent_us = budget_us;
    } else {
        *spent_us += used_us;
    }
}

/* Worst-case sustained spin duty in percent of one core, for diagnostics/tests. */
static inline uint32_t qcombt_spin_duty_percent(uint32_t budget_us)
{
    /* window is 100 ms = 100000 us */
    return (budget_us * 100U) / 100000U;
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
