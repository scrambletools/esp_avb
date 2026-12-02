/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * Bridge-role L2 forwarding task. Defines the public init/stop
 * surface and the forwarding task entry point. EtherType dispatch
 * happens inline in avb_unified_rx_cb (avbnet.c): PTP/MSRP/MVRP
 * terminate locally and re-declare via MRP MAP; AVTP frames classify
 * by VLAN PCP and route through avbfqtss; Class A from Ethernet is
 * dropped on Wi-Fi egress per the Class-B-only Wi-Fi policy.
 *
 * "port" indexes into avb_state_s.port[]. With NUM_PORTS=2 (bridge
 * build) port[0] is Ethernet and port[1] is Wi-Fi.
 */

#include "avbbridge.h"

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "avb_bridge";

static TaskHandle_t s_bridge_task = NULL;
static volatile bool s_bridge_stop = false;

/* STA-association counter for the SoftAP. The bridge application
 * (which owns esp_wifi event handling) calls
 * avb_bridge_set_wifi_ap_sta_count() on WIFI_EVENT_AP_STA{CONNECTED,
 * DISCONNECTED}; mrp.c's LeaveAll suppression reads it via the getter.
 * Kept here as an integer counter rather than a Wi-Fi event handler
 * so esp_avb avoids a hard esp_wifi PRIV_REQUIRES — Wi-Fi headers
 * stay in the application layer. */
static volatile unsigned int s_wifi_ap_sta_count = 0;

unsigned int avb_bridge_wifi_ap_sta_count(void) { return s_wifi_ap_sta_count; }

void avb_bridge_set_wifi_ap_sta_count(unsigned int count) {
  s_wifi_ap_sta_count = count;
}

static void bridge_task(void *arg) {
  (void)arg;
  ESP_LOGI(TAG, "bridge L2 forwarding task started; ports=%d",
           CONFIG_ESP_AVB_NUM_PORTS);

  while (!s_bridge_stop) {
    /* Forwarding runs out of avb_unified_rx_cb (avbnet.c); this task
     * is reserved for future shaper bookkeeping. */
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  ESP_LOGI(TAG, "bridge L2 forwarding task exiting");
  s_bridge_task = NULL;
  vTaskDelete(NULL);
}

int avb_bridge_init(avb_state_s *state) {
  if (s_bridge_task != NULL) {
    ESP_LOGW(TAG, "bridge already running");
    return 0;
  }
  s_bridge_stop = false;
  /* Pin to core 1 alongside AVB-OUT so the EMAC RX cores stay free. */
  BaseType_t r = xTaskCreatePinnedToCore(bridge_task, "AVB-BR", 8192, state, 22,
                                         &s_bridge_task, 1);
  return (r == pdPASS) ? 0 : -1;
}

void avb_bridge_stop(avb_state_s *state) {
  (void)state;
  s_bridge_stop = true;
}

/* EtherType / VLAN-PCP based forwarding decision tree. Pure function;
 * pure-software CBS shaping decisions live in avbfqtss.c, MSRP/MVRP
 * attribute propagation lives in msrp.c — this just decides which
 * subsystem owns the frame.
 *
 * Per IEEE 802.1Q-2022 / 802.1AS-2020:
 *   PTP (0x88f7)    — link-local; each port runs its own time-aware
 *                      bridge logic; the bridge does NOT forward.
 *   MSRP (0x22ea),
 *   MVRP (0x88f5)   — MRP attribute frames; the bridge MAP terminates
 *                      and re-declares per port, never forwards raw.
 *   AVTP control
 *   (0x22f0)        — ADP / AECP / ACMP / MAAP. We forward to the
 *                      other port best-effort (no FQTSS shaping —
 *                      these are low-rate and untagged).
 *   AVTP stream
 *   (0x8100 VLAN)   — Class A (PCP 3) and Class B (PCP 2) audio /
 *                      video stream data. Routed through FQTSS.
 *                      Class A from Ethernet to Wi-Fi is dropped per
 *                      the v1 plan (Wi-Fi admits Class B only).
 *   Other           — IP, ARP, etc. — forwarded best-effort. */

#define ETHERTYPE_PTP 0x88f7
#define ETHERTYPE_AVTP 0x22f0
#define ETHERTYPE_MSRP 0x22ea
#define ETHERTYPE_MVRP 0x88f5
#define ETHERTYPE_VLAN 0x8100

static bool s_allow_class_a_over_wifi;

void avb_bridge_set_allow_class_a_over_wifi(bool allow) {
  s_allow_class_a_over_wifi = allow;
}

avb_bridge_disposition_t
avb_bridge_classify(int ingress_port, uint16_t ethertype, uint8_t vlan_pcp) {
  avb_bridge_disposition_t d = {0};
  /* Egress is always the OTHER port. Asserts NUM_PORTS == 2 in the
   * bridge build; with NUM_PORTS=1 nothing can actually be forwarded. */
  d.egress_port = (uint8_t)((ingress_port == 0) ? 1 : 0);

  switch (ethertype) {
  case ETHERTYPE_PTP:
  case ETHERTYPE_MSRP:
  case ETHERTYPE_MVRP:
    /* Terminated locally by ptpd / msrp.c MRP MAP. The existing
     * per-protocol handlers in avb_process_rx_message do the work; the
     * bridge does NOT forward raw frames. */
    d.verdict = AVB_BRIDGE_TERMINATE;
    return d;

  case ETHERTYPE_AVTP:
    /* AVTP control (untagged) — ADP / AECP / ACMP / MAAP. Forward
     * best-effort to the other port (no shaping — low-rate). The
     * bridge endpoint also lets these reach its own protocol handler
     * via the existing dispatch in avb_process_rx_message; the
     * forwarder copies the frame onto the egress wire in parallel. */
    d.verdict = AVB_BRIDGE_BRIDGE;
    d.shaped = false;
    return d;

  case ETHERTYPE_VLAN:
    /* VLAN-tagged AVTP stream data. PCP encodes the SR class:
     *   PCP 3 → Class A, PCP 2 → Class B (matches our Kconfig
     *   defaults ESP_AVB_VLAN_PRIO_CLASS_A / _CLASS_B). */
    if (vlan_pcp == CONFIG_ESP_AVB_VLAN_PRIO_CLASS_A) {
      d.sr_class = AVB_SR_CLASS_A;
    } else if (vlan_pcp == CONFIG_ESP_AVB_VLAN_PRIO_CLASS_B) {
      d.sr_class = AVB_SR_CLASS_B;
    } else {
      /* Unrecognized PCP on a VLAN frame — best-effort forward. */
      d.verdict = AVB_BRIDGE_BRIDGE;
      d.shaped = false;
      return d;
    }
    /* Class A → Wi-Fi: dropped at the data plane as defense in depth.
     * The MAP propagation in mrp.c already declares TALKER_FAILED for
     * Class A streams egressing a Wi-Fi port, which keeps any
     * conformant talker from emitting onto VLAN A in the first place
     * (no Listener Ready ever reaches them). A non-conformant talker
     * that streams anyway gets caught here. egress_port == 1 means
     * "Wi-Fi" — bridge wires port[0] = Ethernet, port[1] = Wi-Fi.
     * Skipped when allow_class_a_over_wifi is set so the MAP and the
     * data plane stay consistent. */
    if (d.sr_class == AVB_SR_CLASS_A && d.egress_port == 1 &&
        !s_allow_class_a_over_wifi) {
      d.verdict = AVB_BRIDGE_DROP;
      return d;
    }
    d.verdict = AVB_BRIDGE_BRIDGE;
    d.shaped = true;
    return d;

  default:
    /* Untagged non-AVB traffic (ARP, IP, etc.) — best-effort. */
    d.verdict = AVB_BRIDGE_BRIDGE;
    d.shaped = false;
    return d;
  }
}

/* ATDECC entry-point stubs have been removed — every call site in
 * avb.c / mrp.c is now gated by CONFIG_ESP_AVB_ATDECC, which is off
 * on the bridge build. Add a stub here ONLY if a new caller is
 * introduced that can't reasonably be wrapped in an #ifdef. */

/* avbcodec.c stubs — bridge has no codec / I2S. */
esp_err_t avb_config_i2s(avb_state_s *state) {
  (void)state;
  return ESP_OK;
}

esp_err_t avb_config_codec(avb_state_s *state) {
  (void)state;
  return ESP_OK;
}

int16_t avb_codec_quantize_tenth_db(const codec_control_range_s *ranges,
                                    bool gain, int16_t value_tenth_db) {
  (void)ranges;
  (void)gain;
  return value_tenth_db;
}

void avb_codec_set_vol(avb_state_s *state, float db) {
  (void)state;
  (void)db;
}

void avb_codec_set_mic_gain(avb_state_s *state, float db) {
  (void)state;
  (void)db;
}

/* avtp.c stubs, the bridge has no streams of its own. */
int avb_start_stream_in(avb_state_s *state, uint16_t index) {
  (void)state;
  (void)index;
  return ERROR;
}

void avb_stop_stream_in(avb_state_s *state, uint16_t index) {
  (void)state;
  (void)index;
}

int avb_start_stream_out(avb_state_s *state, uint16_t index) {
  (void)state;
  (void)index;
  return ERROR;
}

int avb_stop_stream_out(avb_state_s *state, uint16_t index) {
  (void)state;
  (void)index;
  return OK;
}

int64_t avb_stream_in_last_rx_us(avb_state_s *state, uint16_t index) {
  (void)state;
  (void)index;
  return 0;
}

void avb_stream_in_sample_drift(avb_state_s *state) { (void)state; }
/* avb.c's, for a failover handover the bridge never makes. */
void avb_lite_update_stream_tx_addrs(avb_state_s *state) { (void)state; }
void avb_superfast_connect_start(avb_state_s *state) { (void)state; }
void avb_stream_in_print_diag(void) {}
void avb_stream_in_reserve(void) {}
void avb_stream_in_print_first_packet(void) {}
void avb_stream_in_drain_prof(uint32_t *calls, uint32_t *cycles,
                              uint32_t *write_cycles) {
  *calls = *cycles = *write_cycles = 0;
}
void avb_stream_out_print_diag(void) {}
uint64_t avb_stream_out_work_us_total(void) { return 0; }

/* Reached only from AECP handlers the maintenance entity (ATDECC on a
 * bridge build) refuses before dispatch; they link against these. */
bool avb_stream_in_playout_delay_us(int32_t *delay_us) {
  (void)delay_us;
  return false;
}
bool avb_crf_stream_valid(void) { return false; }
bool avb_talker_audio_streaming(const avb_state_s *state) {
  (void)state;
  return false;
}
void avb_get_stream_in_counters(aem_stream_in_counters_val_s *valid,
                                aem_stream_in_counters_s *counters) {
  memset(valid, 0, sizeof(*valid));
  memset(counters, 0, sizeof(*counters));
}
void avb_get_stream_out_counters(aem_stream_out_counters_val_s *valid,
                                 aem_stream_out_counters_s *counters) {
  memset(valid, 0, sizeof(*valid));
  memset(counters, 0, sizeof(*counters));
}
esp_err_t avb_audio_set_rate(avb_state_s *state, uint32_t rate) {
  (void)state;
  (void)rate;
  return ESP_ERR_NOT_SUPPORTED;
}

/* avbpll.c stubs — bridge has no media-clock PLL. */
void avb_pll_tick(avb_state_s *state) { (void)state; }
void avb_pll_print_stats(avb_state_s *state) { (void)state; }
/* avb.c's NVS apply path calls this unconditionally; the bridge has no
 * media-clock PLL to preload. Without the stub the bridge links only
 * while --gc-sections happens to drop avb_persist_apply. */
void avb_pll_preload_trim(avb_state_s *state, int32_t trim_ppm_q16) {
  (void)state;
  (void)trim_ppm_q16;
}

#endif /* CONFIG_ESP_AVB_ROLE_BRIDGE */
