/*
 * Copyright 2024-2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component — CPU/task diagnostic
 *
 * Collects per-task %CPU, per-core utilization, and stack high-water
 * marks every AVB_STATS_WINDOW_MS. The verbose per-task/CPU/RX dumps
 * log at debug level (compiled out at the default log level); only
 * the heap line and abnormal EMAC counters appear at info.
 * Computes deltas between two snapshots of uxTaskGetSystemState so
 * each window is independent.
 *
 * Enable by calling avb_cpu_stats_start() during init. Remove or
 * #ifdef-gate once the performance investigation is complete.
 */

#include "avb.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
#if SOC_EMAC_SUPPORTED
#include "esp_rom_sys.h" /* esp_rom_delay_us for the RX FIFO recovery */
#include "soc/emac_dma_struct.h" /* dmamissedfr loss diagnostics */
#include "soc/emac_mac_struct.h"
/* Full EMAC core reset that carries the live configuration across it,
 * from the local ESP-IDF EMAC patch. Weak, so builds against stock
 * ESP-IDF still link; there the guard stops at the receiver toggle. */
extern esp_err_t emac_esp_rx_full_recover(void) __attribute__((weak));
static uint32_t s_emac_kick_count = 0;
static uint32_t s_emac_toggle_count = 0;
static uint32_t s_emac_recover_count = 0;

/* EMAC_DMA.dmamissedfr clears on read, so one reader sums it for the
 * stats line and stamps the last drop for esp_ptp, which holds the AVB
 * Lite fallback while the receiver drops frames (avb_emac_rx_drop_probe). */
static portMUX_TYPE s_emac_drop_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_emac_missed_frames = 0;   /* host receive buffer full */
static uint32_t s_emac_overflow_frames = 0; /* MTL RX FIFO overflow */
static bool s_emac_missed_wrapped = false;
static bool s_emac_overflow_wrapped = false;
static int64_t s_emac_last_drop_us = 0;

static void avb_emac_poll_drops(void) {
  portENTER_CRITICAL(&s_emac_drop_lock);
  uint32_t dma_miss = EMAC_DMA.dmamissedfr.val;
  if (dma_miss != 0) {
    s_emac_missed_frames += dma_miss & 0xFFFF;
    s_emac_overflow_frames += (dma_miss >> 17) & 0x7FF;
    s_emac_missed_wrapped |= ((dma_miss >> 16) & 1) != 0;
    s_emac_overflow_wrapped |= ((dma_miss >> 28) & 1) != 0;
    s_emac_last_drop_us = esp_timer_get_time();
  }
  portEXIT_CRITICAL(&s_emac_drop_lock);
}
#endif

int64_t avb_emac_rx_drop_probe(void) {
#if SOC_EMAC_SUPPORTED
  avb_emac_poll_drops();
  return s_emac_last_drop_us;
#else
  return 0;
#endif
}

/* EMAC RX un-wedge guard, call every main loop pass.
 *
 * Two ingress-death modes are recovered here, both triggered by RX
 * descriptor exhaustion (bursts, or the cache-off window of a flash
 * write at stream rate) and both otherwise permanent:
 *
 * Case 1, RX DMA Suspended (descriptor unavailable): the driver's
 * recovery (free descriptors, then the receive poll demand) can lose a
 * race against the DMA entering Suspended; the demand is ignored and a
 * suspended DMA raises no further interrupts. Re-issuing the poll
 * demand is always safe. While the ring drains, the DMA's descriptor
 * pointer moves between demands. With receive frame flushing disabled
 * it has also stayed frozen through demands for hours; after 1 s
 * frozen, case 1 escalates like case 2.
 *
 * Case 2, MTL RX FIFO lockup: the P4 RX FIFO is only 256 B, which
 * forces cut-through mode, where an EMAC IP erratum lets a DMA flush of
 * a timestamped frame on descriptor exhaustion stop the FIFO read
 * controller. An IDF with receive frame flushing disabled avoids it;
 * this stays as the fallback. Observed state: receive process
 * Running-waiting (RS=3), descriptors free, overflow flag latched, RX
 * buffer pointer frozen while the wire carries traffic. Detection is
 * debounced on the frozen pointer, so a transient overflow never
 * triggers it.
 *
 * Escalation: receiver toggle and poll demand first; if the pointer is
 * still frozen, a full EMAC core reset (emac_esp_rx_full_recover),
 * rate-limited so a persistent fault cannot become a reset storm. */
#if SOC_EMAC_SUPPORTED
static int64_t s_emac_last_toggle_us = 0;
static int64_t s_emac_last_restart_us = 0;

/* Cheap attempt: receiver toggle and poll demand. */
static void avb_emac_rx_toggle(int64_t now_us) {
  EMAC_DMA.dmaoperation_mode.start_stop_rx = 0;
  EMAC_MAC.gmacconfig.rx = 0;
  esp_rom_delay_us(100);
  EMAC_MAC.gmacconfig.rx = 1;
  EMAC_DMA.dmaoperation_mode.start_stop_rx = 1;
  EMAC_DMA.dmarxpolldemand = 1;
  s_emac_toggle_count++;
  s_emac_last_toggle_us = now_us;
}

/* After a toggle the pass count starts over, so a latch the toggle
 * cannot clear kept the escalation from reaching the full reset
 * (observed: 126 toggles over 43 s). A lockup seen again within 2 s of
 * a toggle goes straight to it. */
static bool avb_emac_rx_toggle_failed(int64_t now_us) {
  return s_emac_last_toggle_us != 0 &&
         now_us - s_emac_last_toggle_us < 2 * 1000 * 1000;
}

static bool avb_emac_rx_may_restart(int64_t now_us) {
  return now_us - s_emac_last_restart_us > 10 * 1000 * 1000;
}

/* Full EMAC core reset; callers check avb_emac_rx_may_restart first.
 * lockup and pointer_name only label the log line. */
static void avb_emac_rx_full_reset(int64_t now_us, const char *lockup,
                                   uint32_t status, const char *pointer_name,
                                   uint32_t pointer) {
  static bool warned_no_full_recover = false;
  s_emac_last_restart_us = now_us;
  /* Whether the RX task is stuck inside our callback, which no EMAC
   * reset can clear. */
  uint32_t callback_busy_ms = avb_emac_rx_cb_busy_ms();
  if (emac_esp_rx_full_recover) {
    s_emac_recover_count++;
    esp_err_t err = emac_esp_rx_full_recover();
    avbwarn("EMAC %s (dmastatus=0x%08lx %s=0x%08lx, rx callback busy "
            "%lu ms): full EMAC reset %s",
            lockup, (unsigned long)status, pointer_name,
            (unsigned long)pointer, (unsigned long)callback_busy_ms,
            err == ESP_OK ? "done" : "failed");
    /* Pdelay responses lost to the lockup could have sprung the AVB
     * Lite fallback latch; the restart re-arms it. */
    if (err == ESP_OK)
      ptpd_eth_rx_restarted();
  } else if (!warned_no_full_recover) {
    warned_no_full_recover = true;
    avberr("EMAC %s (dmastatus=0x%08lx %s=0x%08lx): this ESP-IDF has no "
           "full EMAC recovery, reception stays down until restart",
           lockup, (unsigned long)status, pointer_name,
           (unsigned long)pointer);
  }
}
#endif

void avb_emac_rx_unwedge_tick(void) {
#if SOC_EMAC_SUPPORTED
  avb_emac_poll_drops();
  uint32_t status = EMAC_DMA.dmastatus.val;
  uint32_t recv_state = (status >> 17) & 0x7; /* RS, bits 19:17 */
  int64_t now_us = esp_timer_get_time();

  /* Case 1: Suspended (descriptor unavailable) = 100b, escalating once
   * the DMA's descriptor pointer has stayed put for 1 s. */
  static uint32_t suspended_desc = 0;
  static int64_t suspended_since_us = 0;
  if (recv_state == 4) {
    EMAC_DMA.dmarxpolldemand = 1;
    s_emac_kick_count++;
    uint32_t cur_desc = EMAC_DMA.dmarxcurrdesc;
    if (suspended_since_us == 0 || cur_desc != suspended_desc) {
      suspended_desc = cur_desc;
      suspended_since_us = now_us;
    } else if (now_us - suspended_since_us >= 1000 * 1000) {
      bool may_restart = avb_emac_rx_may_restart(now_us);
      if (avb_emac_rx_toggle_failed(now_us) && may_restart) {
        avb_emac_rx_full_reset(now_us, "RX DMA stuck suspended", status,
                               "rxdesc", cur_desc);
      } else if (!avb_emac_rx_toggle_failed(now_us)) {
        avb_emac_rx_toggle(now_us);
      }
      suspended_since_us = now_us;
    }
    return;
  }
  suspended_since_us = 0;

  /* Case 2: Running-waiting (011b), latched overflow and a frozen RX
   * buffer pointer across consecutive passes. */
  static uint32_t last_rx_buf = 0;
  static uint32_t stagnant_passes = 0;
  uint32_t cur_rx_buf = EMAC_DMA.dmarxcurraddr_buf;
  bool overflow_latched = (status & 0x10) != 0;
  if (recv_state == 3 && overflow_latched && cur_rx_buf == last_rx_buf) {
    stagnant_passes++;
    bool toggle_failed = avb_emac_rx_toggle_failed(now_us);
    bool may_restart = avb_emac_rx_may_restart(now_us);
    if (stagnant_passes == 3 && !(toggle_failed && may_restart)) {
      avb_emac_rx_toggle(now_us);
    } else if (stagnant_passes >= 6 || stagnant_passes == 3) {
      if (may_restart)
        avb_emac_rx_full_reset(now_us, "RX FIFO lockup", status, "rxbuf",
                               cur_rx_buf);
      stagnant_passes = 0;
    }
  } else {
    stagnant_passes = 0;
  }
  last_rx_buf = cur_rx_buf;
#endif
}
/* L1 instrument: esp_wifi driver/MAC RX counters, available only on a
 * native HE Wi-Fi target (the C6 endpoint). The P4 bridge reaches Wi-Fi
 * via esp_wifi_remote and exposes no local HE stats, so gate it out.
 *
 * Both headers live in esp_wifi's public "include" dir (the private one
 * at include/esp_private/), reachable now that esp_wifi is in the
 * component's PRIV_REQUIRES. */
#if defined(CONFIG_IDF_TARGET_ESP32C6)
#define AVB_WIFI_RX_STATS 1
#include "esp_wifi_he.h"
#include "esp_private/esp_wifi_he_private.h"
#endif
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define AVB_STATS_MAX_TASKS 32
#define AVB_STATS_WINDOW_MS 10000

/* Pointer to avb_state so AVB-STATS can drive the MCLK print that was
 * previously embedded in the main loop. Stream-in/out diag state is
 * owned by their respective contexts in avtp.c. */
static avb_state_s *s_state = NULL;

typedef struct {
  UBaseType_t tn; /* xTaskNumber — stable per task, used to match snapshots */
  uint32_t rt;    /* ulRunTimeCounter at snapshot time */
} snap_entry_t;

static snap_entry_t s_prev[AVB_STATS_MAX_TASKS];
static UBaseType_t s_prev_n = 0;
static int64_t s_prev_at_us = 0;

/* Previous cumulative productive-work microseconds for AVB-OUT. Delta
 * against the window gives the "real" CPU AVB-OUT needs (excludes
 * busy-wait). */
static uint64_t s_prev_avbout_work_us = 0;

/* Previous cumulative PTP frame count seen in avb_unified_rx_cb. Delta is
 * the count of PTP frames that emac_rx delivered to our callback this
 * window — compare against ptpd's rx_sync to see if drops are in our
 * callback or in the L2TAP filter/queue path below it. */
static uint32_t s_prev_ptp_rx_seen = 0;

/* Starts with "IDLE" — we match by prefix because ESP-IDF's idle task
 * name is "IDLE0" / "IDLE1" on dual-core builds. */
static bool is_idle_task(const char *name) {
  return name && name[0] == 'I' && name[1] == 'D' && name[2] == 'L' &&
         name[3] == 'E';
}

/* The task snapshot and the largest-block query feed debug output only.
 * uxTaskGetSystemState suspends the scheduler while it scans every task
 * stack and the query walks the heap under its lock: on a bridge the tick
 * held off emac_rx for about 11 ms, longer than the RX ring lasts under a
 * Class B stream. */
#if CONFIG_ESP_AVB_STATS_CPU_TABLE
#define AVB_STATS_DEBUG 1
#define cpu_table_log avbinfo
#else
#define AVB_STATS_DEBUG (LOG_LOCAL_LEVEL >= ESP_LOG_DEBUG)
#define cpu_table_log avbdebug
#endif

#if defined(AVB_WIFI_RX_STATS) && CONFIG_ESP_AVB_STATS_WIFI_AIR
/* What the station's radio saw this window, for setting against an AP's
 * retry counts. fcs and the PHY errors point at interference here,
 * other_ucast at someone else's traffic, buf_full and fifo_ovf at a
 * station too busy to take frames. On the transmit side rtt_max is the
 * longest a best-effort frame took from queue to completion, so it grows
 * while the channel is busy. The hardware counters are 16 bits wide, so
 * they and the transmit counters are cleared every window; the receive
 * counters are cumulative and logged as deltas. */
static void avb_wifi_air_log(const esp_test_rx_statistics_t *rx0) {
  static esp_test_rx_statistics_t s_prev_rx0;
  static uint32_t s_prev_su7;
  static bool s_tx_stats_enabled = false;
  if (!s_tx_stats_enabled &&
      esp_wifi_enable_tx_statistics(ESP_WIFI_ACI_BE, true) == ESP_OK) {
    s_tx_stats_enabled = true;
  }
  esp_test_rx_statistics_t rx7;
  memset(&rx7, 0, sizeof(rx7));
  esp_wifi_get_rx_statistics(7, &rx7);
  esp_test_hw_rx_statistics_t hw;
  memset(&hw, 0, sizeof(hw));
  esp_test_get_hw_rx_statistics(&hw);
  esp_test_clr_hw_statistics();
  /* No failure breakdown: the driver fills TEST_TX_FAIL_MAX of those
   * (984 bytes) and skips the copy for a NULL pointer. */
  esp_test_tx_statistics_t tx;
  memset(&tx, 0, sizeof(tx));
  if (s_tx_stats_enabled &&
      esp_wifi_get_tx_statistics(ESP_WIFI_ACI_BE, &tx, NULL) == ESP_OK) {
    esp_wifi_clr_tx_statistics(ESP_WIFI_ACI_BE);
  }
  avbinfo("WIFI-AIR: rx su=%u su_retry=%u su7=%u legacy=%u ht=%u isr=%u | "
          "hw mpdu=%u datasuc=%u fcs=%u abort=%u other_ucast=%u "
          "buf_full=%u fifo_ovf=%u btblock=%u brx_err=%u nrx_err=%u "
          "nrx_abort=%u | tx done=%u ok=%u retry=%u coll=%u timeout=%u "
          "rtt_max=%u seq_rtt_max=%u",
          (unsigned)(rx0->su - s_prev_rx0.su),
          (unsigned)(rx0->su_retry - s_prev_rx0.su_retry),
          (unsigned)(rx7.su - s_prev_su7),
          (unsigned)(rx0->legacy - s_prev_rx0.legacy),
          (unsigned)(rx0->ht - s_prev_rx0.ht),
          (unsigned)(rx0->rx_isr - s_prev_rx0.rx_isr),
          (unsigned)hw.rx_mpdu, (unsigned)hw.rx_datasuc,
          (unsigned)hw.rx_fcs_err, (unsigned)hw.rx_abort,
          (unsigned)hw.rx_other_ucast, (unsigned)hw.rx_buf_fullcnt,
          (unsigned)hw.rx_fifo_ovfcnt, (unsigned)hw.rx_btblock_err,
          (unsigned)hw.brx_err, (unsigned)hw.nrx_err,
          (unsigned)hw.nrx_err_abort, (unsigned)tx.tx_complete,
          (unsigned)tx.tx_succ, (unsigned)tx.retry_edca,
          (unsigned)tx.collision, (unsigned)tx.timeout,
          (unsigned)tx.tx_max_rtt, (unsigned)tx.tx_seq_max_rtt);
  s_prev_rx0 = *rx0;
  s_prev_su7 = rx7.su;
}
#endif

static void avb_cpu_stats_tick(void) {
  TaskStatus_t cur[AVB_STATS_MAX_TASKS];
  uint32_t cur_total = 0;
  UBaseType_t cur_n = AVB_STATS_DEBUG
      ? uxTaskGetSystemState(cur, AVB_STATS_MAX_TASKS, &cur_total)
      : 0;
  int64_t now = esp_timer_get_time();
  int64_t window_us = now - s_prev_at_us;

  /* On the first call we just save the snapshot and wait for the next
   * window — there's no prior baseline to diff against. */
  if (s_prev_at_us == 0 || window_us < 1000) {
    goto save_baseline;
  }

  uint32_t idle0_delta = 0, idle1_delta = 0;
  cpu_table_log("CPU-STATS: window=%lldms (%u tasks)", window_us / 1000,
          (unsigned)cur_n);
  cpu_table_log("  %-16s core prio  %%cpu  stackHW  state", "task");

  for (UBaseType_t i = 0; i < cur_n; i++) {
    /* Find matching prior entry by stable xTaskNumber. */
    uint32_t prev_rt = 0;
    bool found = false;
    for (UBaseType_t j = 0; j < s_prev_n; j++) {
      if (s_prev[j].tn == cur[i].xTaskNumber) {
        prev_rt = s_prev[j].rt;
        found = true;
        break;
      }
    }
    uint32_t drt = found ? (cur[i].ulRunTimeCounter - prev_rt) : 0;

    /* Runtime counter is sourced from esp_timer (µs) in ESP-IDF by
     * default, matching window_us units — so percentage is direct. */
    uint32_t pct = (uint32_t)((uint64_t)drt * 100u / (uint64_t)window_us);

    const char *core_s;
    switch (cur[i].xCoreID) {
    case 0:
      core_s = "0";
      break;
    case 1:
      core_s = "1";
      break;
    default:
      core_s = "*";
      break; /* tskNO_AFFINITY / unpinned */
    }

    const char *state_s;
    switch (cur[i].eCurrentState) {
    case eRunning:
      state_s = "run";
      break;
    case eReady:
      state_s = "rdy";
      break;
    case eBlocked:
      state_s = "blk";
      break;
    case eSuspended:
      state_s = "sus";
      break;
    case eDeleted:
      state_s = "del";
      break;
    default:
      state_s = "?";
      break;
    }

    cpu_table_log("  %-16s %4s %4u  %3u%%  %7u  %s", cur[i].pcTaskName, core_s,
            (unsigned)cur[i].uxCurrentPriority, pct,
            (unsigned)cur[i].usStackHighWaterMark, state_s);

    if (is_idle_task(cur[i].pcTaskName)) {
      if (cur[i].xCoreID == 0)
        idle0_delta = drt;
      else if (cur[i].xCoreID == 1)
        idle1_delta = drt;
    }
  }

  /* Per-core busy % derived directly from IDLE runtime on that core.
   * Each core had `window_us` of wall time available; IDLE time is
   * time not spent running anything else. */
  uint32_t cpu0_busy =
      100 - (uint32_t)((uint64_t)idle0_delta * 100u / (uint64_t)window_us);
  uint32_t cpu1_busy =
      100 - (uint32_t)((uint64_t)idle1_delta * 100u / (uint64_t)window_us);
  cpu_table_log("  ====> CPU0 busy=%u%% idle=%u%%  |  CPU1 busy=%u%% idle=%u%%",
          cpu0_busy, 100 - cpu0_busy, cpu1_busy, 100 - cpu1_busy);

  /* Break AVB-OUT's CPU time down into "real work" vs. busy-wait spin.
   * work_pct = productive µs accumulated this window / window µs × 100.
   * The busy-wait portion = (AVB-OUT total %CPU) − work_pct. */
  uint64_t cur_work = avb_stream_out_work_us_total();
  if (cur_work >= s_prev_avbout_work_us) {
    uint64_t dwork = cur_work - s_prev_avbout_work_us;
    uint32_t work_pct =
        (uint32_t)((dwork * 100ull) / (uint64_t)window_us);
    cpu_table_log("  ====> AVB-OUT real work=%u%% (rest of its slot is busy-wait)",
            work_pct);
  }
  s_prev_avbout_work_us = cur_work;

  /* PTP frames seen in our RX callback this window. ptpd's rx_sync from
   * the ptpd-late line should be close to this for syncs; a gap here
   * means L2TAP tail-dropped on full queue. */
  uint32_t cur_ptp = avb_net_ptp_rx_seen();
  uint32_t dptp = cur_ptp - s_prev_ptp_rx_seen;
  extern uint32_t avb_net_ptp_l2tap_consumed(void);
  extern uint32_t avb_net_ptp_l2tap_unmatched(void);
  avbdebug("  ====> PTP frames: emac_rx=%u l2tap_consumed=%u l2tap_unmatched=%u",
          dptp, avb_net_ptp_l2tap_consumed(), avb_net_ptp_l2tap_unmatched());
  s_prev_ptp_rx_seen = cur_ptp;

  /* Per-ethertype RX breakdown into avb_unified_rx_cb (monotonic totals).
   * Diagnostic for SoftAP→STA delivery: if total stays flat on a Wi-Fi
   * endpoint while the bridge's fwd-wifi counter is climbing, the
   * SoftAP isn't actually putting our frames OTA (or the STA filter
   * is rejecting them). */
  uint32_t rx_total, rx_avtp, rx_msrp, rx_mvrp, rx_vlan, rx_other;
  avb_net_rx_breakdown(&rx_total, &rx_avtp, &rx_msrp, &rx_mvrp, &rx_vlan,
                       &rx_other);
  cpu_table_log("  ====> RX breakdown total=%u avtp=%u msrp=%u mvrp=%u vlan=%u other=%u",
          rx_total, rx_avtp, rx_msrp, rx_mvrp, rx_vlan, rx_other);

  /* Hot-path cycle profile of the unified RX dispatcher (per stats
   * window, self-resetting). cyc/frame localizes emac_rx CPU burn:
   * high cb-avg = our dispatch/handler; low cb-avg with emac_rx task
   * still hot = the esp_eth driver side. */
  {
    extern void avb_net_rx_prof(uint32_t *, uint32_t *, uint32_t *,
                                uint32_t *);
    uint32_t cbf, cbc, stf, stc;
    avb_net_rx_prof(&cbf, &cbc, &stf, &stc);
    uint32_t drain_calls, drain_cycles, drain_write_cycles;
    avb_stream_in_drain_prof(&drain_calls, &drain_cycles, &drain_write_cycles);
    cpu_table_log("  ====> drain prof: %u calls avg=%u cyc, i2s write avg=%u cyc",
                  (unsigned)drain_calls,
                  (unsigned)(drain_calls ? drain_cycles / drain_calls : 0),
                  (unsigned)(drain_calls ? drain_write_cycles / drain_calls : 0));
    cpu_table_log("  ====> RX prof: cb=%u frames avg=%u cyc | stream=%u frames "
            "avg=%u cyc",
            cbf, cbf ? cbc / cbf : 0, stf, stf ? stc / stf : 0);
  }

#ifdef AVB_WIFI_RX_STATS
  /* L1/L2 RX localization for the C6 Wi-Fi RX-stall. Three layers,
   * all collected here in the slow stats task and logged at debug
   * level — NO logging in the RX hot path:
   *   L1 = esp_wifi driver/MAC counters (esp_wifi_get_rx_statistics):
   *        frames the radio+driver actually received, below our callback.
   *   L2 = avb_net_wifi_rx_cb_count(): entries into avb_wifi_rx_cb,
   *        counted before the per-frame malloc.
   *   L3 = RX breakdown total (above): frames that reached the dispatcher.
   * In the frozen state, L1-climbs-while-L2/L3-frozen => the driver
   * stopped delivering to our callback (host-side wedge); L1-also-frozen
   * => the stall is at/below the MAC/driver RX path. esp_wifi_get_rx_
   * statistics counts ALL PHY RX (beacons etc.), so discriminate AECP
   * delivery with a dense burst vs the beacon-only baseline, not absolute
   * values. Enable the driver's stat collection once (HT/legacy SU only;
   * skip the heavy MU-MIMO/OFDMA buffers). */
  static bool s_rx_stats_enabled = false;
  if (!s_rx_stats_enabled &&
      esp_wifi_enable_rx_statistics(true, false) == ESP_OK) {
    s_rx_stats_enabled = true;
  }
  esp_test_rx_statistics_t rxs;
  memset(&rxs, 0, sizeof(rxs));
  if (s_rx_stats_enabled && esp_wifi_get_rx_statistics(0, &rxs) == ESP_OK) {
    avbdebug("  ====> WIFI L1 rx legacy=%u ht=%u ht_retry=%u rx_isr=%u "
            "rx_nblks=%u | L2 wifi_cb=%u",
            rxs.legacy, rxs.ht, rxs.ht_retry, rxs.rx_isr, rxs.rx_nblks,
            avb_net_wifi_rx_cb_count());
#if CONFIG_ESP_AVB_STATS_WIFI_AIR
    avb_wifi_air_log(&rxs);
#endif
  } else {
    avbdebug("  ====> WIFI L1 rx stats pending/unavailable | L2 wifi_cb=%u",
            avb_net_wifi_rx_cb_count());
  }
#endif

  /* Heap watcher — surfaces exhaustion vs. fragmentation. The wifi
   * RX path mallocs per-frame at ~1500 B; when the largest contiguous
   * block falls below that, RX stops cold. */
  size_t heap_free = heap_caps_get_free_size(MALLOC_CAP_DEFAULT);
  size_t heap_largest =
      AVB_STATS_DEBUG ? heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT)
                      : 0;
  size_t heap_min_ever = heap_caps_get_minimum_free_size(MALLOC_CAP_DEFAULT);
  avbdebug("  ====> HEAP free=%u largest=%u min_ever=%u",
          (unsigned)heap_free, (unsigned)heap_largest, (unsigned)heap_min_ever);

  /* EMAC DMA hardware missed-frame counter. missed_fc counts frames the
   * DMA discarded because the Host Receive Buffer was unavailable (the
   * RX descriptor ring was full). overflow_fc counts frames lost inside
   * the MTL FIFO (before DMA). Both fields clear on read. Either one
   * non-zero means emac_rx isn't draining fast enough, the most likely
   * explanation for PTP frames visible on the wire but never reaching
   * avb_unified_rx_cb. With receive frame flushing disabled, a full
   * ring backs up into the FIFO, so its drops land in the 11-bit
   * overflow_fc, which can wrap between reads (bfoc_ovf).
   *
   * Only meaningful on targets with on-chip EMAC (e.g. esp32p4). On
   * Wi-Fi-only targets (e.g. esp32c6 endpoint) the AVB ingress comes
   * from esp_wifi instead and these registers don't exist. */
#if SOC_EMAC_SUPPORTED
  avb_emac_poll_drops();
  portENTER_CRITICAL(&s_emac_drop_lock);
  uint32_t missed_frames = s_emac_missed_frames;
  uint32_t overflow_frames = s_emac_overflow_frames;
  bool missed_wrapped = s_emac_missed_wrapped;
  bool overflow_wrapped = s_emac_overflow_wrapped;
  s_emac_missed_frames = s_emac_overflow_frames = 0;
  s_emac_missed_wrapped = s_emac_overflow_wrapped = false;
  portEXIT_CRITICAL(&s_emac_drop_lock);
  /* Quiet when clean: these counters are all-zero in normal operation,
   * so an info-level line only appears when frames were actually lost. */
  if (missed_frames || overflow_frames || missed_wrapped || overflow_wrapped) {
    avbinfo("  ====> EMAC DMA missed_fc=%u overflow_fc=%u bmfc_ovf=%u bfoc_ovf=%u",
            (unsigned)missed_frames, (unsigned)overflow_frames,
            (unsigned)missed_wrapped, (unsigned)overflow_wrapped);
  }
  /* Frames of unrelated ethertypes dropped on arrival: zero in normal
   * operation, a flood when not. */
  {
    extern uint32_t avb_net_rx_dropped_other(void);
    static uint32_t s_prev_dropped_other;
    uint32_t dropped_other = avb_net_rx_dropped_other();
    if (dropped_other != s_prev_dropped_other)
      avbinfo("  ====> RX dropped %u frames of unrelated ethertypes",
              (unsigned)(dropped_other - s_prev_dropped_other));
    s_prev_dropped_other = dropped_other;
  }
  /* Un-wedge guard activity (avb_emac_rx_unwedge_tick): all zero in
   * normal operation. */
  if (s_emac_kick_count || s_emac_toggle_count || s_emac_recover_count) {
    avbinfo("  ====> EMAC unwedge kicks=%u toggles=%u recovers=%u rs=%u",
            (unsigned)s_emac_kick_count, (unsigned)s_emac_toggle_count,
            (unsigned)s_emac_recover_count,
            (unsigned)((EMAC_DMA.dmastatus.val >> 17) & 0x7));
  }
#endif

  /* Stream-in (listener) + stream-out (talker) + MCLK / PLL state —
   * centralized periodic diagnostics. Each print function is silent
   * when its session isn't active. */
  avb_stream_in_print_diag();
  avb_stream_out_print_diag();
  avb_cvf_print_diag();
  if (s_state)
    avb_pll_print_stats(s_state);

save_baseline:
  s_prev_n = cur_n < AVB_STATS_MAX_TASKS ? cur_n : AVB_STATS_MAX_TASKS;
  for (UBaseType_t i = 0; i < s_prev_n; i++) {
    s_prev[i].tn = cur[i].xTaskNumber;
    s_prev[i].rt = cur[i].ulRunTimeCounter;
  }
  s_prev_at_us = now;
}

static void avb_cpu_stats_task(void *arg) {
  (void)arg;
  /* Initial settle before the first snapshot. */
  vTaskDelay(pdMS_TO_TICKS(5000));
  avb_cpu_stats_tick(); /* seed baseline */
  for (;;) {
    /* Between windows, poll the listener's one-shot first-packet line
     * so it prints when audio arrives, not up to a window later. */
    TickType_t window_start = xTaskGetTickCount();
    while (xTaskGetTickCount() - window_start <
           pdMS_TO_TICKS(AVB_STATS_WINDOW_MS)) {
      vTaskDelay(pdMS_TO_TICKS(250));
      avb_stream_in_print_first_packet();
    }
    avb_cpu_stats_tick();
  }
}

void avb_cpu_stats_set_state(avb_state_s *state) {
  s_state = state;
}

void avb_cpu_stats_start(void) {
  /* Pin to core 0. Unpinned placed us on core 1 behind AVB-OUT's prio-24
   * busy-wait, which meant we only woke up every ~22 s instead of the
   * requested 10 s — making the "window" math in the per-task %CPU
   * numbers misleading. Core 0 has >20 % idle headroom even under
   * streaming, so a low-priority sampler there is reliable. Priority 5
   * sits above AVB-NVS (3) and PTPD (2) so neither can delay our wake,
   * and well below real-time work so we never disturb it. */
  xTaskCreatePinnedToCore(avb_cpu_stats_task, "AVB-STATS", 4096, NULL, 5,
                          NULL, 0);
}
