/*
 * Copyright 2024-2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component
 *
 * This component provides an implementation of an AVB talker and listener.
 *
 * This file provides the common definitions and types for the AVB protocol.
 */

#ifndef _ESP_AVB_AVB_H_
#define _ESP_AVB_AVB_H_

#include "avbconfig.h"
#include "avbutils.h"
#include "esp_avb.h"
#include "esp_eth_clock.h"
#include <arpa/inet.h>
#include <esp_check.h>
#include <esp_err.h>
#include <esp_eth_driver.h>
#include <esp_heap_caps.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_ptp.h>
#include <esp_vfs_l2tap.h>
#include <fcntl.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <lwip/prot/ethernet.h> // Ethernet headers
#include <net/if.h>
#include <netinet/in.h>
#include <sched.h>
#include <semaphore.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/poll.h>
#include <sys/time.h>
#include <sys/timex.h>
#include <time.h>
#include <unistd.h>

/* The I2S channel handle, as driver/i2s_types.h declares it, so this header
 * does not pull the drivers into a bridge. */
typedef struct i2s_channel_obj_t *i2s_chan_handle_t;

/* Number of protocols to use for L2TAP (AVTP, MSRP, MVRP) */
#define AVB_NUM_PROTOCOLS 4

/* Protocol indexes */
#define AVTP 0
#define MSRP 1
#define MVRP 2
#define VLAN 3

/* Maximum number of endpoints to remember */
#define AVB_MAX_NUM_TALKERS 32
#define AVB_MAX_NUM_LISTENERS 10
#define AVB_MAX_NUM_CONTROLLERS 10

/* Maximum number of listeners connected to a talker stream */
#define AVB_MAX_NUM_CONNECTED_LISTENERS 10

/* Stream IDs an output stream moves through, one per grown reservation
 * (see avb_talker_stream_s.stream_id_gen). */
#define AVB_STREAM_ID_GENERATIONS 4

/* Unicast fan-out limit is Kconfig-gated on AVB Lite compliance;
 * builds without it still need the tx_da[] mailbox to compile. */
#ifndef CONFIG_ESP_AVB_LITE_MEDIA_VLAN_ID
#define CONFIG_ESP_AVB_LITE_MEDIA_VLAN_ID 2
#endif
#ifndef CONFIG_ESP_AVB_LITE_UNICAST_FANOUT
#define CONFIG_ESP_AVB_LITE_UNICAST_FANOUT 1
#endif

/* Maximum number of inflight commands */
#define AVB_MAX_NUM_INFLIGHT_COMMANDS 20

/* Maximum number of streams.
 * When audio listener support is enabled: input stream 0 is AAF/61883 audio
 * and input stream 1 is CRF media clock. In talker-only mode: the only input
 * stream is CRF media clock at index 0. Talker endpoints expose output stream
 * 0 as audio and output stream 1 as CRF media clock. The CRF streams are
 * present regardless of CONFIG_ESP_AVB_MILAN; the Kconfig option only toggles
 * whether we advertise Milan compliance in discovery. With
 * CONFIG_ESP_AVB_VIDEO and a registered video source, output stream 2 is
 * the compressed video stream (avtp_cvf.c). */
#define AVB_MAX_NUM_INPUT_STREAMS 2
#define AVB_NUM_AUDIO_OUTPUT_STREAMS 2 /* audio and CRF */
#if CONFIG_ESP_AVB_VIDEO
#define AVB_MAX_NUM_OUTPUT_STREAMS (AVB_NUM_AUDIO_OUTPUT_STREAMS + 1)
#else
#define AVB_MAX_NUM_OUTPUT_STREAMS AVB_NUM_AUDIO_OUTPUT_STREAMS
#endif
#define AVB_DEFAULT_CRF_INPUT_INDEX 1
#define AVB_DEFAULT_CRF_OUTPUT_INDEX 1
#define AVB_VIDEO_OUTPUT_INDEX 2

/* Periodic message intervals */
#define MSRP_DOMAIN_INTERVAL_MSEC 500
#define MVRP_VLAN_ID_INTERVAL_MSEC 500
#define MSRP_TALKER_IDLE_INTERVAL_MSEC 1000 // when idle
#define MSRP_TALKER_CONN_INTERVAL_MSEC                                         \
  500 // when connected (must be < MRP Leave timer ~1s)
#define MSRP_LISTENER_CONN_INTERVAL_MSEC                                       \
  500 // when connected (must be < MRP Leave timer ~1s)
#define MSRP_LEAVEALL_INTERVAL_MSEC 10000
#define ADP_ENTITY_AVAIL_INTERVAL_MSEC 5000
#define PTP_STATUS_UPDATE_INTERVAL_MSEC 3000
/* Milan §5.5.3.6.x TMR_RETRY is 4s on probe failure. Use the same
 * cadence for fast-connect retries while a saved binding waits for
 * its talker to be discovered / respond. */
#define AVB_FAST_CONNECT_RETRY_MSEC 4000
/* Controllers registered for unsolicited notifications, Milan v1.3
 * §5.3.4.2 requires at least 16 per AVB interface. */
#define AVB_MAX_UNSOL_CONTROLLERS 16
/* Milan v1.3 §5.4.2.2: an entity lock lapses after one minute */
#define AVB_LOCK_TIMEOUT_US (60 * 1000000LL)
/* Poll interval for the dedicated NVS-save task. The task wakes every
 * N ms, and if state->persist_dirty is set, snapshots and writes to
 * flash. Naturally coalesces bursts of marks in one flash write. */
#define AVB_PERSIST_POLL_MSEC 1000
/* Maximum age a dirty persist snapshot is allowed to wait while audio
 * streams are active before we force-flush it anyway.
 *
 * The snapshot carries only non-critical config (volume, mic gain,
 * descriptor names, clock source) — stream bindings meet the Milan
 * §5.5.3.6.17 durability guarantee through the 32-byte journal
 * appends, which fire immediately at connect/disconnect. So there is
 * no protocol reason to force a ~1.2 KB blob write mid-stream: the
 * flash commit disables cache system-wide for tens of ms, starving
 * the listener drain and the EMAC RX path (a SET_CONTROL volume
 * change used to go silent 1-2 s later exactly this way, and on
 * pre-un-wedge-guard firmware the resulting RX overflow could latch
 * ingress permanently). Defer during streaming; the save lands when
 * streams stop, or after this ceiling for devices that stream
 * indefinitely — one bounded glitch per config change at worst. */
#define AVB_PERSIST_FORCED_FLUSH_MSEC (10 * 60 * 1000)

// Commonly used mac addresses
/* SET_LITE_CONFIG config_flags (profiles/avb_lite.md §2.4). */
#define LITE_CONFIG_FLAG_ESCALATION_ALLOWED 0x01
#define LITE_CONFIG_FLAGS_KNOWN LITE_CONFIG_FLAG_ESCALATION_ALLOWED

/* AVB Lite tags CVU SRP and media frames at 802.1p priority 5
 * (profiles/avb_lite.md section 7), regardless of SR class. */
#define AVB_LITE_PCP 5
#define ADP_ACMP_MCAST_MAC_ADDR                                                \
  (uint8_t[6]){0x91, 0xe0, 0xf0, 0x01, 0x00, 0x00} // adp,acmp
#define ETH_BCAST_MAC_ADDR                                                     \
  (uint8_t[6]){0xff, 0xff, 0xff, 0xff, 0xff, 0xff} // cvu srp talker decl
#define MAAP_MCAST_MAC_ADDR                                                    \
  (uint8_t[6]){0x91, 0xe0, 0xf0, 0x00, 0xff, 0x00} // maap
#define SPANTREE_MAC_ADDR                                                      \
  (uint8_t[6]){0x01, 0x80, 0xc2, 0x00, 0x00, 0x21} // mvrp
#define LLDP_MCAST_MAC_ADDR                                                    \
  (uint8_t[6]){0x01, 0x80, 0xc2, 0x00, 0x00, 0x0e} // msrp

/* Empty ID */
#define EMPTY_ID (uint8_t[8]){0, 0, 0, 0, 0, 0, 0, 0}

/* CVU Protocol ID — AVB Lite CVU SRP, per profiles/avb_lite.md §6.
 * MA-S OUI 0x8C1F6436C (bits 47..12), sub-protocol 0x002 (bits 11..0). */
#define CVU_PROTOCOL_ID {0x8C, 0x1F, 0x64, 0x36, 0xC0, 0x02}

/* MVU Protocol ID */
#define MVU_PROTOCOL_ID {0x00, 0x1B, 0xC5, 0x0A, 0xC1, 0x00}

/* IEEE 1722 CRF AudioSample stream format used for the media-clock input.
 * This is also the Milan-compatible 48 kHz CRF profile. 64-bit value;
 * encoded as 8 big-endian bytes in the stream_format field:
 *   subtype=0x04 (CRF), crf_type=1 (AudioSample), timestamp_interval=96,
 *   timestamps_per_pdu=1, pull=0 (1.0x), base_frequency=48000 Hz. */
#define AVB_CRF_AUDIO_SAMPLE_48K_FORMAT_BYTES                                  \
  {0x04, 0x10, 0x60, 0x01, 0x00, 0x00, 0xBB, 0x80}

/* Milan CRF (Milan v1.3 §7.3.1): base_frequency is ALWAYS 48000 Hz,
 * timestamp_interval 96, ONE timestamp per PDU, 500 PDU/s — regardless
 * of the audio sampling rate (96/192 kHz devices lock to the 48 kHz
 * reference at 2x/4x). ATDECC format string 0x041060010000BB80.
 * macOS lists this in its CRF input supported formats at every device
 * rate. Do NOT use the 1722 Table-28 "300 ts/s, 6/PDU" cadence toward
 * macOS: its media-clock servo runs +17 % fast on that flavor no
 * matter how the timestamps are generated (measured 2026-07-08). */
#define AVB_CRF_BASE_FREQ_HZ 48000
#define AVB_CRF_TS_PER_SEC 500
#define AVB_CRF_TS_PER_PDU 1

/* Build the 8-byte Milan CRF AudioSample stream format. The audio rate
 * argument is ignored — Milan CRF is rate-independent (see above). */
static inline void avb_crf_format_for_rate(uint32_t rate, uint8_t out[8]) {
  (void)rate;
  uint16_t interval = (uint16_t)(AVB_CRF_BASE_FREQ_HZ / AVB_CRF_TS_PER_SEC);
  out[0] = 0x04;
  out[1] = 0x10 | ((interval >> 8) & 0x0F);
  out[2] = interval & 0xFF;
  out[3] = AVB_CRF_TS_PER_PDU;
  out[4] = (AVB_CRF_BASE_FREQ_HZ >> 24) & 0x1F;
  out[5] = (AVB_CRF_BASE_FREQ_HZ >> 16) & 0xFF;
  out[6] = (AVB_CRF_BASE_FREQ_HZ >> 8) & 0xFF;
  out[7] = AVB_CRF_BASE_FREQ_HZ & 0xFF;
}

/* Poll interval for checking for incoming frames on L2TAP FDs */
#define AVB_POLL_INTERVAL_MS 1

/* Maximum message length */
#define AVB_MAX_MSG_LEN 600

/* MRPDUs can fill a whole Ethernet payload. */
#define AVB_MAX_RX_MSG_LEN 1500

/* Preamble before the control data */
#define AVTP_CDL_PREAMBLE_LEN 12

/* Preamble before the descriptor */
#define AECP_DESC_PREAMBLE_LEN 28

/* Size of a unique ID */
#define UNIQUE_ID_LEN 8

/* Configuration index settings */
#define DEFAULT_CONFIG_INDEX 0

/* AVTP data limits. Must cover the largest Class A packet we accept:
 * 8ch x 32-bit at 192 kHz = 24 samples x 8 x 4 = 768 B (AAF), 776 B
 * with the AM824 CIP header. 512 silently dropped every packet of a
 * 192 kHz 8ch stream in the listener RX path. */
#define AVTP_STREAM_DATA_PER_MSG 1024 // max stream data bytes per AVTP packet

/* AEM descriptor limits */
#define AEM_MAX_DESC_LEN                                                       \
  504 // descriptor max length (not including descriptor type and index)
#define AEM_MAX_NUM_CONFIGS 1       // only one config supported for now
#define AEM_MAX_NUM_DESC 20         // max number of descriptors in a config
#define AEM_MAX_DESC_COUNT 1        // max count of each descriptor in a config
#define AEM_NUM_CONTROLS 4          // IDENTIFY, Speaker Volume, Mic Gain, Test Tone
#define AEM_CONTROL_TEST_TONE 3     // control index of the talker's test tone
/* A listener built with CONFIG_ESP_AVB_PLAYOUT_DELAY_CONTROL publishes one
 * more CONTROL after these: the audio stream input's playout delay. */
#define AEM_CONTROL_PLAYOUT_DELAY 4
#define AEM_MAX_NUM_SAMPLE_RATES 10 // max number of sample rates
#define AEM_MAX_NUM_FORMATS 35      // 8 ch at 5 rates: AM824 + AAF 32/24 at two cadences and 8/2 channels
/* The listener's one audio cluster: the two I2S slots it plays, each
 * from the STREAM_INPUT 0 channel its dynamic mapping names. */
#define AVB_INPUT_CLUSTER_CHANNELS 2
#define AVB_INPUT_MAP_UNMAPPED 0xFFFF
/* Mappings one ADD/REMOVE_AUDIO_MAPPINGS command can carry. */
#define AVB_AEM_MAX_MSG_MAPPINGS 62
#define AEM_MAX_NUM_MAPPINGS                                                   \
  10 // max number of mappings per map descriptor (spec max is 62)
#define AEM_MAX_NUM_CLOCK_SOURCES                                              \
  10 // max number of clock sources per clock domain descriptor (spec max is
     // 216)
#define AEM_MAX_LEN_CONTROL_VAL_DETAILS                                        \
  100 // max length of control value details (spec max is 404)

/* Descriptor name indices for state->descriptor_names[] */
typedef enum {
  AVB_NAME_ENTITY = 0, // entity_name (name_index 0)
  AVB_NAME_GROUP,      // group_name (name_index 1)
  AVB_NAME_AVB_INTERFACE,
  AVB_NAME_CONTROL_0, // IDENTIFY
  AVB_NAME_CONTROL_1, // Speaker Volume
  AVB_NAME_CONTROL_2, // Mic Gain
  AVB_NAME_STREAM_INPUT_0,
  AVB_NAME_STREAM_INPUT_1, // CRF media clock input when audio input is present
  AVB_NAME_STREAM_OUTPUT_0,
  AVB_NAME_STREAM_OUTPUT_1, // CRF media clock output
  AVB_NAME_CONTROL_3,       // Test Tone, last so persisted names keep their slots
#if CONFIG_ESP_AVB_VIDEO
  AVB_NAME_STREAM_OUTPUT_2, // compressed video output
#endif
  AVB_NAME_COUNT            // total number of settable names
} avb_name_index_t;

/* The descriptor_names[] slot of a STREAM_OUTPUT's object_name, -1 for
 * an index without one. */
static inline int avb_stream_output_name_slot(uint16_t index) {
  if (index < AVB_NUM_AUDIO_OUTPUT_STREAMS)
    return AVB_NAME_STREAM_OUTPUT_0 + index;
#if CONFIG_ESP_AVB_VIDEO
  if (index == AVB_VIDEO_OUTPUT_INDEX)
    return AVB_NAME_STREAM_OUTPUT_2;
#endif
  return -1;
}

/* Persistent data saved to NVS flash.
 * Holds user-settable names, control values, stream formats, and
 * listener connection state that survive reboots. Stored as a single
 * blob under NVS namespace "avb" / key "persist".
 *
 * WARNING — THIS STRUCT IS APPEND-ONLY.
 *
 * On-disk layout is a raw memcpy of this struct. Loader tolerance
 * (avb_persist_load) only works if every byte offset of every existing
 * field stays identical across firmware versions.
 *
 * MUST: only ADD fields at the END; bump AVB_PERSIST_VERSION.
 * MUST NOT: reorder/resize/remove/retype existing fields; change any
 * AVB_PERSIST_MAX_* below (those freeze array dimensions independently
 * of build-time AVB_MAX_* so config changes cannot shift offsets).
 *
 * Breaking these silently corrupts saved data on every upgrade — no
 * wire integrity check will catch it. */

/* Fixed upper bounds for the NVS blob layout. Do NOT change these
 * without also writing a migration path — see the warning above.
 * Build-time AVB_MAX_* constants may shrink/grow independently as
 * long as they stay ≤ these persist maxes (_Static_assert below). */
#define AVB_PERSIST_MAX_NAMES 16
#define AVB_PERSIST_MAX_INPUT_STREAMS 8
#define AVB_PERSIST_MAX_OUTPUT_STREAMS 8

/* Per-input-stream (listener) persistence. Only fields not derivable
 * on reconnect: vlan_id, class, and presentation-time offset all come
 * back from the talker's ACMP CONNECT_TX_RESPONSE and the AVTP stream
 * itself, so they are not stored. Inner fields are APPEND-ONLY — to
 * add new per-stream state later, append a parallel array at the end
 * of avb_persistent_data_s rather than growing this struct. */
typedef struct {
  uint8_t talker_id[8];     /* talker entity ID; all-zero = not configured */
  uint8_t talker_uid[2];    /* talker unique_id / stream output index */
  uint8_t controller_id[8]; /* controller that originated the CONNECT_RX */
  uint8_t stream_format[8]; /* AVTP stream format */
  uint8_t connected;        /* 1 = was connected at last save */
  uint8_t streaming_wait;   /* 1 = STREAMING_WAIT mode, per Milan §5.5.3.6.17 */
  uint8_t class_b;          /* 1 = connection is Class B (was reserved, old
                             * records read 0 = Class A, the correct default) */
  uint8_t reserved[1];      /* pad to 4-byte boundary */
} avb_persist_input_stream_s; /* 32 bytes */

/* Per-output-stream (talker) persistence. APPEND-ONLY (see above). */
typedef struct {
  uint8_t stream_format[8]; /* AVTP stream format */
  uint32_t
      presentation_time_offset_ns; /* user-configured presentation offset. */
} avb_persist_output_stream_s;     /* 12 bytes */

#define AVB_PERSIST_VERSION 6
typedef struct {
  uint8_t version;       /* struct version — bump on every append */
  uint8_t reserved_v[3]; /* pad to 4-byte boundary */

  /* ----- Fixed-size arrays — capped by AVB_PERSIST_MAX_* above ----- */

  /* Descriptor names — indexed by avb_name_index_t */
  char descriptor_names[AVB_PERSIST_MAX_NAMES][64];

  /* Per-stream state (format + connection for inputs, format + PTO for outputs)
   */
  avb_persist_input_stream_s input_streams[AVB_PERSIST_MAX_INPUT_STREAMS];
  avb_persist_output_stream_s output_streams[AVB_PERSIST_MAX_OUTPUT_STREAMS];

  /* ----- Controls (growable tail — new controls append HERE) ----- */
  /* New scalar controls go at the very end so that appending a new
   * one doesn't shift any existing field's offset. */
  float speaker_vol_db;               /* speaker volume in dB */
  float mic_gain_db;                  /* mic gain in dB */
  uint16_t active_clock_source_index; /* CLOCK_DOMAIN 0 active source */
  uint16_t reserved_cs;               /* pad to 4-byte boundary */
  uint32_t audio_unit_sample_rate_hz; /* unused: the rate has its own key */
  /* v4: last converged media-clock PLL correction (Q16 ppm). Preloaded
   * into the APLL at boot (before streams start) so the servo begins
   * within a few ppm of equilibrium instead of slewing tens of ppm
   * from zero — the crystal offset is a per-board constant modulo
   * temperature and grandmaster changes; the acquisition one-shot
   * trims any residual. 0 = never converged / no preload. */
  int32_t pll_trim_ppm_q16;
  /* v5: BTC clock identity the trim above was converged against. A
   * trim is only valid relative to its reference, so a boot that
   * locks to a different BTC re-acquires instead of holding a stale
   * value (observed: talker held at +25 ppm, measured -90 ppm, after
   * moving benches). All-zero = unknown (pre-v5 blob). */
  uint8_t pll_trim_btc_id[8];
  /* v6: AVB Lite SET_LITE_CONFIG flags (LITE_CONFIG_FLAG_*). Zero, as
   * an older blob reads, leaves escalation off (profile §2.4). */
  uint8_t lite_config_flags;
  uint8_t reserved_lite[3];
} avb_persistent_data_s;

/* Enforce that build-time sizes fit in the frozen persist layout.
 * If these fail: either shrink the AVB_MAX_* constant, or bump the
 * AVB_PERSIST_MAX_* constant AND write a migration path for every
 * device already in the field (see warning above). */
_Static_assert(AVB_NAME_COUNT <= AVB_PERSIST_MAX_NAMES,
               "AVB_NAME_COUNT exceeds AVB_PERSIST_MAX_NAMES — "
               "persist layout cannot hold all descriptor names");
_Static_assert(
    AVB_MAX_NUM_INPUT_STREAMS <= AVB_PERSIST_MAX_INPUT_STREAMS,
    "AVB_MAX_NUM_INPUT_STREAMS exceeds AVB_PERSIST_MAX_INPUT_STREAMS");
_Static_assert(
    AVB_MAX_NUM_OUTPUT_STREAMS <= AVB_PERSIST_MAX_OUTPUT_STREAMS,
    "AVB_MAX_NUM_OUTPUT_STREAMS exceeds AVB_PERSIST_MAX_OUTPUT_STREAMS");

/* One row of a codec's clock plan: a sample rate and the MCLKs the
 * codec can run it from, in preference order (0 ends the list). The
 * matching codec_data entry is the codec-private register row that
 * apply_clock programs for that (rate, MCLK) pair; NULL when the
 * driver's own set_fs does the job. Rates are offered from this table:
 * a rate with no row is not advertised. */
#define AVB_CODEC_MCLK_CANDIDATES 2
typedef struct {
  uint32_t sample_rate_hz;
  uint32_t mclk_hz[AVB_CODEC_MCLK_CANDIDATES];
  const void *codec_data[AVB_CODEC_MCLK_CANDIDATES];
} avb_codec_clock_plan_s;

struct avb_state_s;

/* Codec hardware capability. Codec-specific truth lives in avbcodec.c;
 * avbconfig.h policy filters are intersected with these capabilities during
 * AVB state initialization to produce the effective advertised capabilities. */
typedef struct {
  avb_bit_rates_s bit_rates;
  uint8_t max_input_channels;
  uint8_t max_output_channels;
  codec_control_range_s control_ranges;
  /* Clocking. The plan is the codec's sample-rate truth (see
   * avb_codec_plan_sample_rates); the limits feed the plan check
   * (avb_codec_validate_clock_plan): highest MCLK the codec accepts,
   * and the lowest MCLK/BCLK ratio proven on it (the ESP32-P4 I2S
   * full-duplex slave warns below 4). */
  const avb_codec_clock_plan_s *clock_plan;
  uint8_t num_clock_plans;
  uint32_t max_mclk_hz;
  uint8_t min_mclk_bclk_ratio;
  /* Program the codec's clock manager for (rate, MCLK) after set_fs,
   * with the codec disabled. NULL when set_fs already covers it. */
  esp_err_t (*apply_clock)(struct avb_state_s *state, uint32_t rate_hz,
                           uint32_t mclk_hz, const void *codec_data);
  /* Listener playout delay in frames, up to 48 kHz and above it: from
   * the audio's DAC position (where the DMA is inside the buffer it
   * plays) to the analog output. 0 when not measured; the listener
   * then assumes 2 ms. */
  uint16_t output_delay_frames;
  uint16_t output_delay_frames_fast;
} avb_codec_caps_s;

/* Default format */
#define AVB_DEFAULT_FORMAT_AM824(cip_sfc_sample_rate, channels)                \
  {.subtype = 0,                                                               \
   .vendor_defined = 0,                                                        \
   .format = 0x10,                                                             \
   .sf = 1,                                                                    \
   .fdf_sfc = cip_sfc_sample_rate,                                             \
   .fdf_evt = 0,                                                               \
   .dbs = (channels),                                                          \
   .sc = 0,                                                                    \
   .ut = 0,                                                                    \
   .nb = 1,                                                                    \
   .b = 0,                                                                     \
   .label_iec_60958_cnt = 0,                                                   \
   .label_mbla_cnt = (channels),                                               \
   .label_smptecnt = 0,                                                        \
   .label_midi_cnt = 0}

/* Default format for AAF */
#define AVB_DEFAULT_FORMAT_AAF(bit_rate, aaf_pcm_sample_rate, channels, upto)  \
  {.subtype = 2,                                                               \
   .vendor_defined = 0,                                                        \
   .sample_rate = aaf_pcm_sample_rate,                                         \
   .ut = (upto),                                                               \
   .format = 0x02,                                                             \
   .bit_depth = bit_rate,                                                      \
   .chan_per_frame_h = ((channels) >> 2),                                      \
   .chan_per_frame = ((channels) & 0x03),                                      \
   .samples_per_frame_h = 0,                                                   \
   .samples_per_frame = 6}

/* AVB Enums*/

/* Ethertypes
 * must convert to big-endian before writing to Ethernet header
 */
typedef enum {
  ethertype_msrp = 0x22ea,
  ethertype_avtp = 0x22f0,
  ethertype_vlan = 0x8100,
  ethertype_mvrp = 0x88f5,
  ethertype_gptp = 0x88f7
} ethertype_t;

/* AVB types of entities */
typedef enum {
  avb_entity_type_talker,
  avb_entity_type_listener,
  avb_entity_type_controller
} avb_entity_type_t;

/* ATDECC enums (ADP/AECP/AEM/ACMP) live in atdecc.h. */

/* Network types */

typedef uint8_t eth_addr_t[ETH_ADDR_LEN];
typedef uint8_t unique_id_t[UNIQUE_ID_LEN];
typedef struct {
  unique_id_t id; // entity id
  uint8_t uid[2]; // unique id
} identity_pair_t;

/* MRP / MSRP / MVRP types and protocol message declarations */
#include "mrp.h"

/* AVTP / MAAP types and protocol message declarations */
#include "avtp.h"

/* An IEC 61883-6 AM824 word that differs from a listed one only in the
 * UT ("up to" this many channels) flag. MOTU endpoints and others
 * declare their AM824 formats with UT set; a stream of exactly the
 * listed channel count fits both, so either word is accepted and the
 * requested one is kept. */
static inline bool avb_am824_same_but_upto(const avtp_stream_format_s *requested,
                                           const avtp_stream_format_s *listed) {
  const uint8_t *req = (const uint8_t *)requested;
  const uint8_t *lst = (const uint8_t *)listed;
  const uint8_t upto_bit = 0x20; /* byte 4: b, nb, ut, sc */
  if ((req[0] & 0x7f) != avtp_subtype_61883 || req[0] != lst[0])
    return false;
  for (int i = 1; i < 8; i++) {
    uint8_t mask = i == 4 ? (uint8_t)~upto_bit : 0xff;
    if ((req[i] & mask) != (lst[i] & mask))
      return false;
  }
  return true;
}

/* ATDECC (IEEE 1722.1) types and protocol message declarations.
 * Also provides avtp_msgbuf_u — the AVTP envelope union spanning
 * every subtype, including the ATDECC ones (ADP/AECP/ACMP). */
#include "atdecc.h"

/* General */

/* Generic AVB message buffer */
typedef union {
  avtp_msgbuf_u avtp;
  msrp_msgbuf_s msrp;
  mvrp_vlan_id_message_s mvrp;
  uint8_t raw[AVB_MAX_RX_MSG_LEN];
} avb_msgbuf_u;

/* Talker */
typedef struct {
  unique_id_t entity_id;       // entity ID
  unique_id_t model_id;        // model ID
  eth_addr_t mac_addr;         // mac address
  aem_stream_summary_s stream; // from get stream info
  uint8_t talker_uid[2];       // stream output descr index
  uint8_t failure_code;        // msrp failure code
  bool streaming;              // streaming status
  uint8_t last_msrp_event;     // last talker event
  bool ready;                  // general status
} avb_talker_s;

/* Listener */
typedef struct {
  unique_id_t stream_id;       // stream ID
  uint8_t vlan_id[2];          // vlan ID
  unique_id_t entity_id;       // entity ID
  unique_id_t model_id;        // model ID
  eth_addr_t mac_addr;         // mac address
  uint8_t listener_uid[2];     // stream input descr index
  uint8_t last_msrp_event;     // last msrp event
  uint8_t last_listener_event; // last listener event
  bool ready;                  // status
} avb_listener_s;

/* Controller */
typedef struct {
  unique_id_t entity_id; // entity ID
  unique_id_t model_id;  // model ID
  eth_addr_t mac_addr;   // mac address
  bool ready;            // status
} avb_controller_s;

/* A controller registered for unsolicited notifications (Milan v1.3
 * §5.3.4.2). RAM only, a power cycle clears the list. */
typedef struct {
  unique_id_t entity_id; // controller entity ID
  eth_addr_t mac_addr;   // controller MAC address
  uint16_t aem_seq_id;   // next AEM notification sequence ID
  uint16_t mvu_seq_id;   // next MVU notification sequence ID
  uint16_t vu_seq_id;    // next AVB Lite / Wireless sequence ID
  bool time_limited;     // IEEE 1722.1 §7.4.37.2, re-registers every 100 s
  int64_t expires_us;    // time-limited registration deadline
  int64_t check_due_us;  // Milan §5.4.5.4 CONTROLLER_AVAILABLE due
  int64_t reply_due_us;  // nonzero while a CONTROLLER_AVAILABLE is pending
  uint16_t check_seq_id; // sequence ID of the pending CONTROLLER_AVAILABLE
  uint8_t checks_sent;   // CONTROLLER_AVAILABLE sent without a reply
} avb_unsol_controller_s;

/* Listener stream flags */
typedef struct {
  uint8_t class_b : 1;      // connection is class B, instead of class A
  uint8_t fast_connect : 1; // connection is using fast connect mode
  uint8_t
      saved_state : 1; // connection has saved ACMP state for fast connect mode
  uint8_t streaming_wait : 1;          // for milan, this must be false
  uint8_t supports_encrypted : 1;      // stream supports encrypted PDU
  uint8_t encrypted_pdu : 1;           // stream is using encrypted PDU
  uint8_t srp_registration_failed : 1; // listener has registered an SRP talker
                                       // failed attr or talker as registered an
                                       // SRP listener asking failed attr
  uint8_t cl_entries_valid : 1;        // connected_listeners field is valid
  uint8_t no_srp : 1;                  // SRP not used for the stream
  uint8_t udp : 1;                     // stream using UDP transport
  uint8_t reserved : 6;                // reserved for future use
} avb_listener_stream_flags_s;         // 2 bytes

/* Listener stream */
typedef struct {
  unique_id_t talker_id;       // talker entity ID
  uint8_t talker_uid[2];       // talker UID (same as stream output descr index)
  unique_id_t controller_id;   // controller entity ID
  unique_id_t stream_id;       // stream ID
  eth_addr_t stream_dest_addr; // stream destination address
  avb_listener_stream_flags_s stream_flags;  // stream flags
  aem_stream_info_flags_s stream_info_flags; // stream info flags
  uint8_t vlan_id[2];                        // vlan ID
  avtp_stream_format_s stream_format;        // stream format
  uint8_t msrp_accumulated_latency[4];       // msrp accumulated latency
  uint8_t msrp_failure_code[2];              // msrp failure code (kept in
                                             // sync by the MRP talker callback
                                             // for ATDECC stream_info responses;
                                             // decl_event derivation queries
                                             // the SM directly instead)
  bool connected;                            // status as connected
  bool pending_connection;                   // status as pending connection
  /* Timestamp of last fast-connect (CONNECT_TX) attempt. Runtime-only,
   * not persisted. Used by avb_periodic_send to throttle retries when
   * a saved binding is waiting for its talker to come back. */
  struct timespec last_fast_connect_attempt;
  /* When the bound talker was just discovered: probe at this time
   * (CLOCK_MONOTONIC), Milan v1.3 §5.5.3.6.9's random 0-1 s TMR_DELAY,
   * instead of waiting for the retry cadence. Zero when none is due. */
  struct timespec fast_connect_due;
  /* Superfast connect (Kconfig): stream-in was started provisionally
   * at boot from the NVS binding with a derived stream_id, before
   * ACMP/MSRP completed. Fast-connect keeps probing while set (its
   * gate ignores `connected`); cleared by the first authoritative
   * ACMP connect response or a disconnect. */
  bool provisional;
  /* Staleness clock for the connected-demotion pass: stamped while
   * the stream shows life (frames arriving or talker advertise
   * registered); when it runs 10 s without a restamp (Milan
   * TMR_NO_TK), `connected` is demoted back to provisional so
   * fast-connect resumes probing — heals the case where the talker
   * changed stream identity during a link outage. ADP
   * ENTITY_DEPARTING demotes immediately. Runtime-only. */
  int64_t demote_ref_us;
  /* Failover to Wi-Fi (CONFIG_ESP_AVB_WIFI_FAILOVER): the class the
   * stream had on wired, restored when wired returns, and whether the
   * talker refused Class B while on Wi-Fi (parked until wired). */
  bool failover_parked;
  bool failover_wired_class_saved;
  bool failover_wired_class_b;
} avb_listener_stream_s;

/* Talker stream */
typedef struct {
  unique_id_t stream_id;                     // stream ID
  /* A format change that grows the stream's reservation moves it to a
   * new stream ID, so no bridge applies the old reservation to it: the
   * generation is kept in the top two bits of the ID's last octet, and
   * stream_id_retired_us[] says when each generation's ID last left the
   * wire. */
  uint8_t stream_id_gen;
  int64_t stream_id_retired_us[AVB_STREAM_ID_GENERATIONS];
  eth_addr_t stream_dest_addr;               // stream destination address
  aem_stream_info_flags_s stream_info_flags; // stream info flags
  uint8_t vlan_id[2];                        // vlan ID
  avtp_stream_format_s stream_format;        // stream format
  uint8_t msrp_accumulated_latency[4];       // msrp accumulated latency
  uint8_t msrp_failure_code[2];              // msrp failure code
  uint8_t connection_count[2];               // number of connected listeners
  volatile bool stop_streaming;              // cross-core stop signal
  bool streaming;                       // true when stream_out_task running
  uint32_t presentation_time_offset_ns; // AVTP presentation offset /
                                        // max_transit_time
  /* AVB Lite unicast transport (avb_lite.md §6, "Stream transport
   * addressing"): active per-listener destination MACs, published by
   * the control plane (AVB main loop) and read lock-free by the TX
   * paths on the other core (stream-out task, CRF timer). Seqlock:
   * tx_da_seq is odd while a write is in progress; readers retry on
   * a seq change. tx_da_count == 0 means transmit to the stream's
   * multicast (MAAP) address — both the non-Lite default and the
   * Lite fan-out-exceeded escalation. */
  volatile uint32_t tx_da_seq;
  volatile uint8_t tx_da_count;
  eth_addr_t tx_da[CONFIG_ESP_AVB_LITE_UNICAST_FANOUT];
  /* AVB Lite escalation (profiles/avb_lite.md §6, Stream transport
   * addressing): the declaration shows the multicast address first,
   * the frames follow at lite_multicast_tx_at_us. */
  bool lite_declared_multicast;
  bool lite_tx_multicast;
  bool lite_multicast_admitted; /* the multicast copy holds egress budget */
  int64_t lite_multicast_tx_at_us;
  int64_t lite_start_retry_us; /* next allowed stream start attempt */
  struct timespec last_declared; /* periodic Talker Advertise */
  struct {
    eth_addr_t mac_addr;      // from MSRP source
    identity_pair_t identity; // from ACMP connect_tx
    bool msrp_ready;          // MSRP listener declared ready
    /* True when msrp_ready was set by a live wire Ready this boot (vs
     * restored from the NVS journal). An AskingFailed declaration —
     * "no downstream listener can receive" per the §35.2.4.4.3 merge
     * rules — clears only live readiness: journal-restored readiness
     * is provisional (superfast connect streams on it while listeners
     * transiently declare AskingFailed during their own boot) and is
     * torn down only by the leave/age-out paths. */
    bool msrp_ready_live;
    /* First time the current uninterrupted run of AskingFailed
     * declarations was seen for this row (0 = none). Readiness is
     * only cleared once AskingFailed has been SUSTAINED past the
     * hold-down: a rebooting listener transits AskingFailed for a
     * few seconds before its Ready returns, and stopping the stream
     * for that window would defeat its superfast reconnect. */
    int64_t asking_failed_since_us;
    bool acmp_connected;      // ACMP connect_tx received
    /* True when this listener currently has an MSRP Listener Asking
     * Failed declaration registered against this talker stream. Used
     * by ACMP GET_TX_STATE_RESPONSE to set REGISTERING_FAILED per
     * Milan v1.3 Table 5.23 — any non-zero entry flips the flag. */
    bool asking_failed;
    /* Per-listener liveness stamp, refreshed by this listener's own
     * CVU/MSRP declarations and ACMP activity. Needed because the
     * MRP listener registrar is keyed by stream_id — with several
     * listeners on one stream, the survivors' refreshes keep the
     * shared registrar alive forever, so a vanished listener can
     * only be detected per-row. AVB Lite ages stale rows on this
     * stamp (a dead listener's unicast copy otherwise floods as
     * unknown-unicast indefinitely); plain AVB ignores it. */
    int64_t last_seen_us;
    /* AVB Lite service order: when this listener first asked for the
     * stream (0 = not asking), whether a unicast Talker Failed refuses
     * it, and how long it keeps its place after a refusal ends. */
    uint32_t lite_order;
    bool lite_refused;
    bool lite_admitted; /* its unicast copy holds egress budget */
    int64_t lite_hold_until_us;
  } connected_listeners[AVB_MAX_NUM_CONNECTED_LISTENERS];
  /* Failover to Wi-Fi: a Class A stream is withdrawn and not declared
   * until wired returns (the bridge refuses Class A toward Wi-Fi). */
  bool failover_parked;
  /* Failing back, a Class B stream goes on through the station while it
   * is declared over Ethernet, until a listener is ready there or the
   * deadline passes (make-before-break). */
  bool failover_handover;
  int64_t failover_handover_deadline_us;
} avb_talker_stream_s;

/* Stream Input — handled by avb_stream_rx_handler callback registered
 * via avb_net_set_stream_rx_handler. Runs inline in EMAC RX task. */

/* Control frame queue item — used by EMAC RX dispatcher to forward
 * non-stream frames (AVTP control, MSRP, MVRP) to the AVB main loop */
typedef struct {
  uint8_t protocol_idx;           // AVTP=0, MSRP=1, MVRP=2
  uint8_t ingress_port;           // 0 = Ethernet (port[0]), 1 = Wi-Fi (port[1]
                                  // on bridge builds). Always 0 in endpoint
                                  // mode where NUM_PORTS = 1.
  uint8_t src_addr[ETH_ADDR_LEN]; // source MAC address
  uint16_t length;                // payload length (ETH header stripped)
  uint8_t data[AVB_MAX_RX_MSG_LEN]; // payload data
} ctrl_rx_pkt_t;

/* Stream RX handler callback — invoked inline from the EMAC RX task
 * context (see avb_unified_rx_cb in avbnet.c).
 *   avtp_data/len — raw AVTP data (ETH+VLAN headers already stripped). */
typedef void (*avb_stream_rx_handler_t)(uint8_t *avtp_data, uint16_t len,
                                        void *ctx);

/* Stream Output params */
struct stream_out_params_s {
  void *state;                          // pointer to AVB state (avb_state_s *)
  i2s_chan_handle_t i2s_rx_handle;      // handle to i2s rx channel
  esp_eth_handle_t eth_handle;          // EMAC handle for esp_eth_transmit
  uint16_t buffer_size;                 // buffer size in bytes
  uint16_t samples_per_packet;          // samples per AVTP packet
  uint16_t interval;                    // interval in microseconds
  uint16_t stream_index;                // output stream index (talker_uid)
  unique_id_t stream_id;                // stream ID
  eth_addr_t dest_addr;                 // stream destination MAC address
  uint8_t vlan_id[2];                   // stream VLAN ID
  uint8_t bit_depth;                    // bit depth
  uint8_t channels;                     // channels per frame
  uint32_t sample_rate;                 // sample rate
  uint32_t presentation_time_offset_ns; // AVTP presentation offset /
                                        // max_transit_time
  bool use_sine_wave;     // generate sine wave instead of reading mic
  float sine_freq;        // sine wave frequency in Hz
  uint8_t format_subtype; // 0 = IEC 61883 (AM824), 2 = AAF
  uint8_t cip_sfc;        // CIP SFC code (for AM824 format)
  uint8_t dbs;            // data block size (for AM824 format)
};

/* Carrier structure for querying AVB status */
typedef struct {
  sem_t *done;
  avb_status_s *dest;
} avb_statusreq_s;

/* Per-port AVB state. Holds per-port configuration plus asCapable /
 * neighborGptpCapable. Some historical per-port runtime state
 * (eth_handle, internal_mac_addr, l2if[], last_transmitted_* timers)
 * still lives in avb_state_s; migrating those scalars in and
 * threading port_index through the network + timer paths is a
 * pending cleanup.
 *
 * With CONFIG_ESP_AVB_NUM_PORTS=1 (the default) only port[0] exists. */
typedef struct {
  /* Configuration. */
  bool enabled;
  avb_port_medium_e medium;
  avb_port_host_if_e host_if;       /* how this port attaches to the SoC */
  avb_port_type_e type;             /* primary / failover / bridged */
  avb_port_wifi_mode_e wifi_mode;   /* ap/sta for wifi, none otherwise */
  uint32_t link_speed_mbps;         /* nominal PHY-rate cap */
  avb_port_time_source_e time_source;
  char eth_interface[16];

  /* IEEE 802.1AS-2020 §10.2.5 / §12.4 per-port flags. Populated by
   * port-init in avb_task; read by per-port logic. */
  bool as_capable;
  bool neighbor_gptp_capable;

  /* Per-port runtime state. */
  eth_addr_t internal_mac_addr;
  int l2if[AVB_NUM_PROTOCOLS]; // L2TAP fds for AVTP, MSRP, MVRP

  /* Last time we sent a periodic message on this port. */
  struct timespec last_transmitted_adp_entity_avail;
  struct timespec last_transmitted_mvrp_vlan_id;
  struct timespec last_transmitted_msrp_domain;
  struct timespec last_transmitted_msrp_listener;
  struct timespec last_transmitted_msrp_leaveall;

  /* MRP per-port timers (IEEE 802.1Q-2018 §10.7.11). All in
   * monotonic microseconds (esp_timer_get_time). 0 = idle/disarmed.
   * Fed by mrp_port_tick() in mrp.c. */
  int64_t mrp_join_timer_us;     /* tx! fires when now >= this */
  int64_t mrp_leaveall_timer_us; /* LeaveAll fires when now >= this */
  int64_t mrp_periodic_timer_us; /* periodic! fires when now >= this */
  bool mrp_leaveall_tx_pending;  /* next outgoing MRPDU sets LeaveAll bit */
} avb_port_s;

/* Main AVB state storage */
typedef struct avb_state_s {

  /* AVB configuration */
  avb_config_s config;
  avb_sample_rates_s supported_sample_rates; // codec caps ∩ config policy
  avb_bit_rates_s supported_bits_per_sample; // codec caps ∩ config policy

  /* Per-port array. */
  avb_port_s port[CONFIG_ESP_AVB_NUM_PORTS];

  /* Request for AVB task to stop or report status */
  bool stop;
  avb_statusreq_s status_req;
  struct ptpd_status_s ptp_status;

  QueueHandle_t ctrl_rx_queue; // control frame queue from EMAC dispatcher
  bool stream_in_active;       // stream-in handler is registered
  bool avb_lite;               // operating in AVB Lite mode (standard PTP)
  bool codec_enabled;          // codec enabled
  const void *codec_if;        // codec interface (audio_codec_if_t *)
  const void *codec_ctrl_if;   // register access (audio_codec_ctrl_if_t *), NULL if unused
  uint32_t codec_mclk_hz;      // MCLK the I2S master generates right now (0 before init)
  /* Clock-plan check bookkeeping: bit (row * AVB_CODEC_MCLK_CANDIDATES
   * + candidate) is set for a candidate the check rejected, so the MCLK
   * selection skips it. due_us != 0 schedules a deferred check (boot
   * with a persisted binding armed for fast-connect). */
  uint32_t clock_plan_invalid_mask;
  int64_t clock_plan_check_due_us;

  /* AECP control values */
  codec_control_range_s codec_ranges;        // codec-specific control ranges
  uint8_t ctrl_identify;                     // IDENTIFY control (0=off, 255=on)
  float ctrl_speaker_vol;                    // speaker volume in dB
  float ctrl_mic_gain;                       // mic gain in dB
  volatile uint8_t ctrl_test_tone;           // Test Tone control (0=off, 255=on)
  char descriptor_names[AVB_NAME_COUNT][64]; // user-settable descriptor names
  avb_persistent_data_s persist;             // persistent data (saved to NVS)

  // PTP clock snapshot for stream out media clock PLL (updated by main task
  // on core 0, read by stream out task on core 1)
  volatile uint32_t ptp_avtp_ts; // AVTP-format timestamp (lower 32b of PTP ns)
  volatile int64_t ptp_snapshot_us; // esp_timer_get_time() at moment of read

  /* Media-clock drift tracking. Measures how far the talker's media
   * clock (carried in stream AVTP timestamps or CRF payload
   * timestamps) has drifted from our local gPTP clock. Updated
   * inline by RX handlers (EMAC task); read by periodic log + the
   * future MCLK PLL. Values are plain (not atomic) — occasional
   * torn reads in log output are acceptable. */
  struct {
    /* CRF Media Clock input (STREAM_INPUT[avb_get_crf_input_index(state)]).
     * drift_ns = crf_timestamp - local_gptp_ns at moment of reception. */
    int64_t crf_last_drift_ns;
    int32_t crf_drift_min_ns;
    int32_t crf_drift_max_ns;
    int64_t crf_drift_sum_ns; /* for running mean */
    uint32_t crf_samples;
    /* Audio stream input (AAF or IEC 61883-6 AM824, STREAM_INPUT[0]).
     * drift_ns = avtp_timestamp (32-bit) - local_gptp_ns & 0xFFFFFFFF.
     * Expected to be ~+max_transit_time (2 ms Class A). */
    int32_t stream_last_drift_ns;
    int32_t stream_drift_min_ns;
    int32_t stream_drift_max_ns;
    int64_t stream_drift_sum_ns;
    uint32_t stream_samples;

    /* MCLK PLL counter: cumulative bytes accepted by I2S DMA. Pumped by
     * the stream-in drain callback (avtp.c) using the bytes-sent count
     * reported per DMA descriptor. avb_pll.c reads this paired with a
     * CRF-timestamp anchor to measure I2S rate error. */
    _Atomic uint64_t i2s_bytes_written;

    /* ADC-side twin of i2s_bytes_written: bytes the I2S RX DMA has
     * captured, counted in the on_recv callback (avbcodec.c). This is
     * the media-clock rate sensor for a TALKER: a pure talker never
     * writes I2S TX, so the DAC counter above is frozen and the PLL
     * would measure zero error forever while the APLL free-runs
     * (observed +31.5 ppm against the PreSonus grandmaster). ADC and
     * DAC share the APLL/MCLK, so either counter senses the same
     * clock; avb_pll's INTERNAL reference picks whichever is live. */
    _Atomic uint64_t i2s_bytes_captured;
    /* Captured bytes the RX DMA queue overwrote before anyone read
     * them (on_recv_q_ovf). They count in i2s_bytes_captured but can
     * never be consumed, so the talker's backlog excludes them. */
    _Atomic uint64_t i2s_bytes_dropped;
    /* Playback bytes the TX DMA sent from a buffer nobody refilled
     * (on_send_q_ovf): silence at the DAC that consumed no ring data. */
    _Atomic uint64_t i2s_tx_starved_bytes;
    /* DMA buffers a completion interrupt passed over (see
     * i2s_ring_skipped in avbcodec.c): uncounted above. */
    _Atomic uint32_t i2s_rx_skipped;
    _Atomic uint32_t i2s_tx_skipped;
    /* esp_timer's low word at the last TX DMA completion, stored after
     * i2s_bytes_written; 0 = not kept (esp_timer not in IRAM). */
    _Atomic uint32_t i2s_tx_sent_us;
    /* Listener drain task on single-core chips, woken by the TX DMA's
     * on_sent interrupt; NULL when the drain runs from a timer. */
    void *volatile drain_task;
    /* Talker capture ring, filled by the RX DMA interrupt on single-core
     * stations (avtp.c), NULL when unused. capture_write_pos belongs to
     * the interrupt; capture_head counts bytes written. */
    uint8_t *volatile capture_ring;
    uint32_t capture_ring_size;
    uint32_t capture_write_pos;
    _Atomic uint64_t capture_head;

    /* Listener stream reference (avb_pll): bytes the audio stream has
     * delivered into the jitter ring, loss-concealment fill included
     * (it stands in for talker samples). Paired with i2s_bytes_written
     * so the DAC is steered to consume exactly what arrives. The epoch
     * bumps when a playout (re-)gate moved the ring fill by a step,
     * so the PLL re-seeds instead of reading the step as a rate. */
    _Atomic uint64_t stream_bytes_received;
    _Atomic uint32_t stream_ref_epoch;
    /* The listener holds this entity's clock instead of following its
     * input (avb_pll stream_ref_hold): the drain then holds the playout
     * phase with frame slips. */
    volatile bool stream_ref_held;
    /* Stream-reference sample pair, published by the 1 ms drain right
     * after its I2S write so both counters are read at the same phase
     * of the I2S queue (sampling them at the PLL tick instead read the
     * queue level as +/-100 ppm of jitter per 5 s window). Seqlock as
     * crf_anchor; stamp_us = esp_timer at publish for staleness. */
    struct {
      _Atomic uint32_t seq;
      uint64_t written;
      uint64_t credited;
      int64_t stamp_us;
    } stream_anchor;
    /* Presentation-phase reference (avb_pll), published by the drain
     * while playout is locked on presentation time: media_ns is the
     * gPTP time elapsed since the lock less the change in playout
     * phase (playout time against presentation time), with the phase
     * steps of starvation, late-audio skips and re-alignments taken
     * out, so it advances exactly at the talker's media rate when the
     * DAC does. Arrival jitter never enters it. The epoch bumps at
     * every lock. Seqlock as crf_anchor. */
    struct {
      _Atomic uint32_t seq;
      uint64_t media_ns;
      uint64_t gptp_ns;
      int64_t stamp_us;
    } stream_phase;
    _Atomic uint32_t stream_phase_epoch;
    /* Bytes per I2S TX DMA buffer; the drain writes whole buffers so a
     * starved DMA's silence is always counted. */
    uint32_t i2s_tx_dma_buf_bytes;
    /* Bytes in the whole TX DMA ring. */
    uint32_t i2s_tx_dma_ring_bytes;

    /* Last CONVERGED-STABLE PLL correction (Q16 ppm), 0 = none yet.
     * This is the authoritative live source for the persisted trim:
     * avb_persist_gather rebuilds the whole persist struct from live
     * state on every save, so the PLL cannot write persist fields
     * directly (observed: a direct write was wiped by the gather in
     * the same request_save call and 0 hit flash). Written by the
     * PLL's stability hook; seeded from the blob at load. */
    int32_t pll_converged_trim_q16;
    /* BTC identity pll_converged_trim_q16 was converged against,
     * persisted with it (see avb_persistent_data_s). */
    uint8_t pll_trim_btc_id[8];

    /* CRF-driven PLL anchor — atomically-published pair of
     *   (crf_ts_ns, i2s_bytes_written at the moment the CRF PDU arrived)
     * Writer: avb_crf_rx_handler (EMAC RX task). Reader: avb_pll_tick.
     * Uses a seqlock pattern: `seq` odd = write in progress, even =
     * complete; readers retry if they observe a torn pair. Milan §7.2
     * designates the CRF stream as the media clock reference, so the
     * PLL uses these timestamps rather than local gPTP wall-clock
     * reads whenever a CRF stream is connected. */
    struct {
      _Atomic uint32_t seq;
      uint64_t ts_ns;
      uint64_t bytes;
    } crf_anchor;

    /* PLL state owned by avb_pll.c. Fields public for log visibility. */
    int32_t pll_last_ppm_error_q16;       /* last 5 s window, Q16 */
    int32_t pll_cumulative_ppm_error_q16; /* since baseline, Q16 */
    int32_t pll_applied_ppm_q16;          /* last correction written to HW */
    int32_t pll_target_ppm_q16;           /* slew destination for applied */
    /* Talker ADC rate against its gPTP-locked packet cadence, ppm x 256,
     * positive = ADC fast: the settled ADC-following cadence trim
     * (avtp.c), an exact measurement of the media clock's rate error.
     * stamp_ms = esp_timer at publish (32 bits, so readers never see
     * half a write), 0 = never. Read by avb_pll to refine a held trim. */
    int32_t talker_adc_error_ppm_q8;
    volatile uint32_t talker_adc_error_stamp_ms;

    /* Milan GET_COUNTERS media_reset counter — bumped by the PLL when
     * gPTP discontinuity detection resets the baseline. Read by
     * avb_get_stream_in_counters. */
    uint32_t media_reset_count;

    /* Currently-selected CLOCK_SOURCE for the CLOCK_DOMAIN. Written by
     * AECP SET_CLOCK_SOURCE, read by the PLL (picks CRF vs gPTP), and
     * echoed in GET_CLOCK_SOURCE and the CLOCK_DOMAIN descriptor.
     *   0 = INTERNAL (gPTP) — PLL measures against local gPTP wall clock
     *   1 = CRF stream input — PLL requires a fresh CRF anchor to tick
     * Uint16 to match on-wire width; atomic isn't needed because this is
     * only written from the AECP RX task. */
    uint16_t active_clock_source_index;

    /* Effective listener-side sample rate and byterate, derived from
     * state->config at I2S init time. `listener_byterate` is the
     * nominal bytes/s the DAC should consume at zero ppm error — the
     * PLL uses it as its reference in compute_ppm_q16. `sample_rate`
     * is the audio sample rate in Hz. Both assume stereo 24-bit out
     * (2 ch × 3 B/frame) which the drain always produces; only the
     * rate varies across configurations. Set once at init; changing
     * the DAC rate at runtime would require I2S reconfiguration so
     * these stay constant for the lifetime of the AVB stack. */
    uint32_t listener_sample_rate;
    uint32_t listener_byterate;
  } media_clock;

  /* Our own entity */
  aem_entity_desc_s own_entity;

  /* AVB interface */
  // only one interface is supported currently
  aem_avb_interface_desc_s avb_interface;
  /* Its counters (Milan Table 5.10): link up and down events and gPTP
   * grandmaster changes, counted by the AVB task. */
  uint32_t iface_link_up_count, iface_link_down_count, iface_btc_changed_count;
  bool iface_link_known, iface_link_last;
  uint8_t iface_last_btc[8];
  aem_msrp_mapping_s msrp_mappings[2];
  uint16_t msrp_mappings_count;

  /* Inflight commands */
  atdecc_inflight_command_s inflight_commands[AVB_MAX_NUM_INFLIGHT_COMMANDS];
  size_t num_inflight_commands;

  /* AVB streams */
  // index of input_streams is the listener_uid
  // index of output_streams is the talker_uid
  avb_listener_stream_s input_streams[AVB_MAX_NUM_INPUT_STREAMS];
  avb_talker_stream_s output_streams[AVB_MAX_NUM_OUTPUT_STREAMS];
  /* Stream Port Input dynamic mappings (Milan v1.3 5.3.10.1): the
   * channel of STREAM_INPUT 0 each cluster channel plays, or
   * AVB_INPUT_MAP_UNMAPPED. */
  volatile uint16_t input_map[AVB_INPUT_CLUSTER_CHANNELS];
  maap_stream_state_s maap[AVB_MAX_NUM_OUTPUT_STREAMS];
  size_t num_input_streams;
  size_t num_output_streams;

  /* Supported stream formats */
  avtp_stream_format_s supported_formats_in[AEM_MAX_NUM_FORMATS];
  size_t num_supported_formats_in;
  avtp_stream_format_s supported_formats_out[AEM_MAX_NUM_FORMATS];
  size_t num_supported_formats_out;
  avtp_stream_format_s default_format;

  /* Endpoints that we are aware of */
  avb_talker_s talkers[AVB_MAX_NUM_TALKERS];
  avb_listener_s listeners[AVB_MAX_NUM_LISTENERS];
  avb_controller_s controllers[AVB_MAX_NUM_CONTROLLERS];
  size_t num_talkers;
  size_t num_listeners;
  size_t num_controllers;

  /* Access restriction */
  bool acquired;
  bool locked;
  unique_id_t acquired_by;
  unique_id_t locked_by;
  struct timeval last_acquired;
  int64_t lock_expires_us; // esp_timer time the lock lapses

  /* Unsolicited notifications */
  avb_unsol_controller_s unsol_controllers[AVB_MAX_UNSOL_CONTROLLERS];
  size_t num_unsol_controllers;
  uint8_t lite_status_sent[28]; // last AVB Lite status body sent unsolicited
  bool lite_status_sent_valid;
  bool lite_offset_alarm;       // |offset| above the §9 50 us threshold
  uint8_t lite_config_flags;    // SET_LITE_CONFIG flags, persisted
  uint8_t wireless_status_sent[74]; // last AVB Wireless status sent
  bool wireless_status_sent_valid;
  int64_t wireless_status_tick_us;

  /* Deferred NVS persist.
   *  persist_dirty  — set by any writer that wants the current state
   *                   flushed to flash; cleared by the persist task
   *                   before it performs the gather. Single-byte store,
   *                   no lock needed to set (idempotent across writers).
   *  persist_mutex  — guards state->persist (the gather snapshot buffer)
   *                   against concurrent access between AVB main
   *                   (writer, inside avb_persist_request_save) and the
   *                   persist task (reader, copying out for flash).
   *                   Held for a ~µs memcpy; never held during flash I/O. */
  volatile bool persist_dirty;
  /* Tick count (xTaskGetTickCount) of the moment persist_dirty most
   * recently transitioned 0→1. Used by the persist task to force a
   * flush past the streaming gate once the snapshot has waited longer
   * than AVB_PERSIST_FORCED_FLUSH_MSEC. Cleared together with
   * persist_dirty when the task completes a write. */
  volatile TickType_t persist_dirty_since_tick;
  /* Only lazy marks since the last write (avb_persist_request_lazy_save):
   * nothing forces those past the streaming gate. */
  volatile bool persist_lazy;
  SemaphoreHandle_t persist_mutex;

  /* Latest received packet and its timestamp (CLOCK_REALTIME)
   * 3 elements, 1 for each protocol (AVTP, MSRP, MVRP)
   */
  avb_msgbuf_u rxbuf[AVB_NUM_PROTOCOLS];     // received frame buffer
  size_t rxbuf_size[AVB_NUM_PROTOCOLS];      // size of the received frame
  struct timespec rxtime[AVB_NUM_PROTOCOLS]; // timestamp of the received frame
  eth_addr_t rxsrc[AVB_NUM_PROTOCOLS]; // source address of the received frame
  uint8_t rxport[AVB_NUM_PROTOCOLS];   // ingress port of the received frame
                                       // (0 = Eth, 1 = Wi-Fi on bridge)

  /* I2S handles */
  i2s_chan_handle_t i2s_tx_handle;
  i2s_chan_handle_t i2s_rx_handle;

  /* Last time we sent a periodic message (per-port timers migrated
   * into avb_port_s; these two stay in state because they are not
   * tied to a specific port). */
  struct timespec last_ptp_status_update;

  /* Sequence IDs for outbound ATDECC messages */
  uint32_t adp_seq_id;
  uint16_t aecp_seq_id;
  int16_t acmp_seq_id;

  /* Logo */
  const uint8_t *logo_start;
  uint32_t logo_length;

} avb_state_s;

/* AVB Functions */

/* Network functions */
int avb_net_init(avb_state_s *state);
void avb_create_eth_frame(uint8_t *eth_frame, eth_addr_t *dest_addr,
                          avb_state_s *state, ethertype_t ethertype, void *msg,
                          uint16_t msg_len, uint8_t *vlan_id);
int avb_net_send_to(avb_state_s *state, ethertype_t ethertype, void *msg,
                    uint16_t msg_len, struct timespec *ts,
                    eth_addr_t *dest_addr);
int avb_net_send_to_vlan(avb_state_s *state, ethertype_t ethertype, void *msg,
                         uint16_t msg_len, struct timespec *ts,
                         eth_addr_t *dest_addr, uint8_t *vlan_id);
int avb_net_send(avb_state_s *state, ethertype_t ethertype, void *msg,
                 uint16_t msg_len, struct timespec *t);
/* Per-port variant of avb_net_send. Identical to avb_net_send for
 * port 0. For port > 0 the frame is built with the egress port's own
 * source MAC and dispatched via that port's medium — esp_wifi_internal_tx
 * (WIFI_IF_AP) for the bridge SoftAP, L2TAP for a second Ethernet port.
 * Used by bridge MAP to route SM TX flushes to the right port. */
int avb_net_send_on(avb_state_s *state, int port_index,
                    ethertype_t ethertype, void *msg, uint16_t msg_len,
                    struct timespec *ts);
int avb_net_recv_ctrl(avb_state_s *state, int *protocol_idx, int *ingress_port,
                      void *msg,
                      uint16_t msg_len, eth_addr_t *src_addr, int timeout_ms);

/* Fast-path raw frame TX for AVTP stream egress.
 *
 * The control-plane senders (avb_net_send / _send_to / _send_to_vlan)
 * write to L2TAP file descriptors so the netif stack handles framing.
 * The talker stream tasks bypass that and shoot the already-built
 * Ethernet frame directly into the DMA ring — every microsecond
 * counts on the audio path.
 *
 * Implementation is the medium-abstraction seam: wraps
 * esp_eth_transmit on EMAC-backed ports and esp_wifi_internal_tx on
 * wifi-backed ports. Callers don't branch on medium. */
esp_err_t avb_net_transmit_raw(esp_eth_handle_t eth_handle, const void *frame,
                               size_t frame_len);
/* Catch the calling task's next avb_net_send_to message in buf instead of
 * sending it; end returns its length, or -1 when nothing was sent. */
void avb_net_capture_begin(uint8_t *buf, size_t cap);

/* Failover to the Wi-Fi coprocessor's station (CONFIG_ESP_AVB_WIFI_FAILOVER):
 * whether port 0 runs over the station now, and (AVB task) whether that
 * changed since the last call. Both false without failover. */
bool avb_net_failover_wifi(void);
bool avb_net_failover_take_change(void);
/* A switch the AVB task has not restarted the streams for yet. */
bool avb_net_failover_change_pending(void);
/* Failovers to Wi-Fi, fail-backs to wired and whole seconds spent on
 * Wi-Fi so far (all 0 without failover). */
void avb_net_failover_counts(uint32_t *to_wifi, uint32_t *to_wired,
                             uint32_t *wifi_seconds);
void avb_failover_restart_listeners(avb_state_s *state);
void avb_failover_restart_talkers(avb_state_s *state);
void avb_failover_recheck_talker(avb_state_s *state, uint16_t index);
/* Failback (CONFIG_ESP_AVB_WIFI_FAILOVER): whether a return to wired
 * waits, then (AVB task) withdraw over the station and commit it. */
bool avb_net_failover_wired_pending(void);
void avb_net_failover_commit_wired(void);
void avb_failover_leave_wifi(avb_state_s *state);
/* A fail-back handover ends (AVB task): the stream moves to Ethernet,
 * restarted when a listener is ready there, and its declaration over
 * the station is withdrawn. The periodic check ends one past its
 * deadline. */
void avb_failover_finish_handover(avb_state_s *state, uint16_t index,
                                  bool listener_ready);
void avb_failover_check_handovers(avb_state_s *state);
/* While true, port 0's frames go out through the station although
 * Ethernet carries port 0 (a withdrawal sent after a fail-back). */
void avb_net_failover_tx_station(bool on);
/* The source MAC port 0's frames carry now: the station's on Wi-Fi. */
const uint8_t *avb_net_tx_mac(const avb_state_s *state);
int avb_net_capture_end(void);

/* A dual-core talker runs its send loop from IRAM. In flash, the
 * listener's data streaming through the shared L2 cache evicted the
 * loop's code, and refetching it (DIO flash, about 4 us a line) sent
 * frames 25-200 us past their slots. A single-core station keeps the
 * loop in flash for the RAM. */
#if portNUM_PROCESSORS > 1
#define AVB_TALKER_IRAM_ATTR IRAM_ATTR
#else
#define AVB_TALKER_IRAM_ATTR
#endif

/* Around a send from core 0 on the talker's EMAC: it runs above the
 * EMAC RX task and right after a talker frame (see avbnet.c). A talker
 * on the EMAC reports its start and stop and each transmit. */
UBaseType_t avb_net_tx_begin(void);
void avb_net_tx_end(UBaseType_t prio);
void avb_net_talker_tx_done(uint32_t done_us);
void avb_net_talker_tx_wired(bool wired);

/* Frames in the stream's open Wi-Fi bundle, not yet sent; 0 where
 * frames are not bundled. Only the task that sends the stream may ask. */
int avb_net_tx_bundle_frames(const uint8_t *stream_id);

void avb_net_set_stream_rx_handler(avb_stream_rx_handler_t handler, void *ctx);

/* Number of received frames dropped because a receive queue was full
 * (a single-core station's Wi-Fi receive worker). Diagnostic counter;
 * persistent across the session. */
uint32_t avb_net_stream_rx_drops(void);
/* Total PTP (0x88f7) frames seen in the EMAC RX callback — before the
 * L2TAP filter/forward layer. Compare against ptpd's rx_sync counter to
 * split where drops occur. */
uint32_t avb_net_ptp_rx_seen(void);

/* Per-ethertype RX counters into avb_unified_rx_cb. Used to confirm that
 * frames actually arrive on a given port's Wi-Fi/EMAC ingress, separate
 * from whether any specific handler later acts on them. Counters are
 * monotonic. */
void avb_net_rx_breakdown(uint32_t *total, uint32_t *avtp, uint32_t *msrp,
                          uint32_t *mvrp, uint32_t *vlan, uint32_t *other);

/* L2 RX instrument: count of entries into the Wi-Fi RX callback, taken
 * before the per-frame malloc. Compare against avb_net_rx_breakdown's
 * total to localize a Wi-Fi RX stall (driver-not-delivering vs OOM-drop
 * vs dispatch). Monotonic; zero on builds with no Wi-Fi RX path. */
uint32_t avb_net_wifi_rx_cb_count(void);

/* Bridge forwarding stats — per-direction OK / fail / OOM counters
 * bumped inside avb_bridge_forward. Used to diagnose missing
 * wired->Wi-Fi or Wi-Fi->wired multicast traffic. Zero on non-bridge
 * builds (the forwarder isn't compiled in). */
void avb_bridge_forward_stats(uint32_t *eth_ok, uint32_t *eth_fail,
                              uint32_t *wifi_ok, uint32_t *wifi_fail,
                              uint32_t *wifi_oom);

/* Wi-Fi-side OK forwards split by destination MAC type (multicast bit).
 * Used by the bridge heartbeat to surface whether the AP path can deliver
 * unicast frames to associated STAs vs only multicast — IDF's wifi driver
 * uses different TX paths for the two cases. */
void avb_bridge_forward_stats_wifi_split(uint32_t *wifi_ok_ucast,
                                         uint32_t *wifi_ok_mcast);

#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
/* Stream frames re-addressed for the Wi-Fi hop, and group addressed
 * frames left alone because no Listener declaration resolved to a STA.
 * A healthy wireless listener shows readdressed climbing with the
 * stream rate and no_mapping flat. */
void avb_bridge_forward_stats_readdress(uint32_t *readdressed,
                                        uint32_t *no_mapping);
/* Frames dropped at the bounded Wi-Fi in-flight cap. A steadily
 * climbing value means ingress exceeds the Wi-Fi drain rate (e.g. a
 * Class A stream over the ~4-8k pps unicast ceiling) - the stream
 * loses frames but the bridge stays healthy. */
uint32_t avb_bridge_forward_stats_bp_drop(void);
/* Uplink stream frames restored from BSSID addressing to the talker's
 * advertised MAAP destination on wired egress (AVB Wireless 3.3). */
uint32_t avb_bridge_forward_stats_restored(void);
#endif
/* ACMP frames also sent individually addressed to the station of the
 * entity they are for (AVB Wireless 3.5). */
uint32_t avb_bridge_forward_stats_acmp_copies(void);
uint32_t avb_bridge_forward_stats_adp_copies(void);
/* Station stream frames held by the uplink pacer, those sent unpaced
 * because a pacer queue was full, and the deepest queue since the last
 * call. */
void avb_bridge_forward_stats_paced(uint32_t *paced, uint32_t *overflow,
                                    uint32_t *depth_max);
/* Wi-Fi bundles sent and the stream frames they carried. */
void avb_bridge_forward_stats_bundles(uint32_t *bundles, uint32_t *frames);
/* Bridge: station stream frames forwarded unpaced because their Talker
 * Advertise was not found, or no pacer entry was free. */
void avb_bridge_pacer_bypass_stats(uint32_t *no_tspec, uint32_t *no_entry);
/* Bridge: uplink pacer alarms fired, pacer task wakeups, queued frames
 * released by the pacer task and by the forward path, and alarm arms
 * that failed. */
void avb_bridge_pacer_wake_stats(uint32_t *alarms, uint32_t *wakeups,
                                 uint32_t *task_sent, uint32_t *forward_sent,
                                 uint32_t *arm_fail);
/* Bridge: stream frames missing or late on arrival from Ethernet, and
 * frames sent unbundled for lack of a slot. */
void avb_bridge_bundle_ingress_stats(uint32_t *lost, uint32_t *late,
                                     uint32_t *bypass);
/* Wi-Fi bundles received, the stream frames split out of them, and
 * frames dropped when splitting failed. */
void avb_wifi_bundle_rx_stats(uint32_t *bundles, uint32_t *frames,
                              uint32_t *split_fail);
/* Wi-Fi hop retransmission, receiver side: NACKs sent, bundles
 * recovered by a retransmission, gaps given up, duplicates dropped. */
void avb_wifi_retx_stats(uint32_t *nacks, uint32_t *recovered,
                         uint32_t *given_up, uint32_t *duplicates);
/* NACKs a receiver left unsent: the gap could not wait for an answer. */
void avb_wifi_retx_detail(uint32_t *skipped);
/* Audio the listener of stream_id holds ahead of its playout, in us;
 * false unless that listener is playing. */
bool avb_stream_in_buffered_us(const uint8_t *stream_id, int32_t *buffered_us);
/* How long after presentation time the audio stream input plays at the
 * codec's analog output, in us; false unless that input is playing. */
bool avb_stream_in_playout_delay_us(int32_t *delay_us);
/* Wi-Fi hop retransmission, bridge side: NACKs received, bundles resent,
 * requests too old to resend. */
void avb_bridge_retx_stats(uint32_t *nacks, uint32_t *retx, uint32_t *stale);
/* Outcome of every bundle NACKs asked for: requested = retx + late +
 * spaced + evicted + no_slot + no_room + tx_fail. */
void avb_bridge_retx_detail(uint32_t *requested, uint32_t *late,
                            uint32_t *spaced, uint32_t *evicted,
                            uint32_t *no_slot, uint32_t *no_room,
                            uint32_t *tx_fail);
/* Station talker: Wi-Fi bundles sent and frames in them, the bridge's
 * NACKs received and bundles resent. */
void avb_wifi_tx_bundle_stats(uint32_t *bundles, uint32_t *frames);
/* Given-up Wi-Fi bundle gaps by length: 1, 2, 3, 4, 5-8, 9-16, more. */
void avb_wifi_gap_histogram(uint32_t hist[7]);
void avb_wifi_tx_retx_stats(uint32_t *nacks, uint32_t *retx);
/* Uplink NACK requests left unanswered: too late, or no longer kept. */
void avb_wifi_tx_retx_detail(uint32_t *late, uint32_t *evicted);

/* AVB send functions */

/* MVRP and MSRP send functions live in mrp.h. */

/* dest = NULL broadcasts (talker declarations); listener declarations
 * pass the talker's MAC per avb_lite.md §6 item 2. */
void avb_lite_status_tick(avb_state_s *state);
void avb_wireless_status_tick(avb_state_s *state);
int avb_send_cvu_srp_attr(avb_state_s *state, void *attr, int attr_list_len,
                          const char *label, const eth_addr_t *dest);

/* AVTP / MAAP send functions live in avtp.h. */

/* AVB processing functions */

/* MVRP and MSRP processing functions live in mrp.h. */

/* AVTP / MAAP processing functions live in avtp.h. */


/* Identify tone */
void avb_identify_tone(avb_state_s *state, uint32_t duration_ms);


/* Listener decl_event derivation. Returns the msrp_listener_event_t
 * code (AskingFailed / Ready / ReadyFailed) that an input_stream
 * should declare based on its ACMP connection state and the upstream
 * talker's MSRP state. See avb.c for the rule. */
msrp_listener_event_t
avb_input_stream_decl_event(const avb_listener_stream_s *s);
/* avb_input_stream_decl_event plus the AVB Lite listener rules. */
msrp_listener_event_t avb_listener_decl_event(avb_state_s *state,
                                              uint16_t index);
/* Wire bandwidth of one stream copy from its TSpec, bit/s, and of one
 * copy of output stream `index` (profiles/avb_lite.md §6 admission). */
uint64_t avb_tspec_copy_bps(uint16_t max_frame_size,
                            uint16_t max_interval_frames, bool class_b,
                            uint32_t overhead_octets);
uint64_t avb_stream_out_copy_bps(avb_state_s *state, uint16_t index);

/* Stream functions */
int avb_start_stream_in(avb_state_s *state, uint16_t index);
void avb_stop_stream_in(avb_state_s *state, uint16_t index);
uint16_t avb_get_crf_input_index(avb_state_s *state);
uint16_t avb_get_crf_output_index(avb_state_s *state);
/* Rate correction (Q16 ppm) the listener applies as sample slips on
 * chips without a tunable audio clock; 0 where the clock is tuned. */
int32_t avb_pll_software_rate_ppm_q16(void);
bool avb_crf_stream_valid(void);
void avb_stream_in_print_diag(void);
/* Print the listener's one-shot first-packet line if it is pending. */
void avb_stream_in_print_first_packet(void);
/* Listener drain cost since the last call (diagnostic): calls, CPU
 * cycles in the drain, and in its I2S writes. Resets the counts. */
void avb_stream_in_drain_prof(uint32_t *calls, uint32_t *cycles,
                              uint32_t *write_cycles);
/* Deferred drift sampler — called from AVB main's periodic loop.
 * Replaces the per-packet clock_gettime(CLOCK_PTP_SYSTEM) calls that
 * used to live in avb_stream_rx_handler / avb_crf_rx_handler and were
 * contending with PTPD on CPU0. Rate-limits itself to ~100 Hz. */
void avb_stream_in_sample_drift(avb_state_s *state);

/* avbpll.c — Milan media-clock PLL: measures I2S MCLK rate vs gPTP and
 * retunes the underlying hardware (APLL on ESP32-P4) to close the loop.
 * The hardware backend is kept behind a thin internal abstraction so
 * porting to a different SoC / to an external clock chip (e.g. Cirrus
 * CS2000) only touches avbpll.c. */
int avb_pll_init(uint32_t nominal_mclk_hz);
/* Whether the APLL can produce mclk_hz the way avb_pll_init would set
 * it up; apll_hz receives the APLL frequency that would be programmed
 * (0 on targets without an APLL, where the crystal must reach it with
 * the I2S divider of 2 or more). */
bool avb_pll_mclk_derivable(uint32_t mclk_hz, uint32_t *apll_hz);
void avb_pll_deinit(void);
/* Preload the persisted media-clock trim (persist v4) — call after
 * avb_pll_init and before streams start. */
void avb_pll_preload_trim(avb_state_s *state, int32_t trim_ppm_q16);
/* Re-apply the currently accounted trim after avb_pll_init re-ran on a
 * live system (runtime rate change). */
void avb_pll_restore_trim(avb_state_s *state);
/* Re-seed the PLL's measurement baselines only (rate change, same MCLK). */
void avb_pll_reseed(void);
/* Called ~once per second from the AVB main loop. Updates measurements,
 * logs stats (including the drift sums maintained by the RX handlers),
 * and applies any due MCLK correction. */
void avb_pll_tick(avb_state_s *state);
void avb_get_stream_out_counters(aem_stream_out_counters_val_s *valid,
                                 aem_stream_out_counters_s *counters);
void avb_get_stream_in_counters(aem_stream_in_counters_val_s *valid,
                                aem_stream_in_counters_s *counters);
uint32_t aaf_code_to_sample_rate(uint8_t code);
int avb_start_stream_out(avb_state_s *state, uint16_t index);
int avb_stop_stream_out(avb_state_s *state, uint16_t index);
bool avb_talker_audio_streaming(const avb_state_s *state);
void avb_remove_talker_listener_by_index(avb_talker_stream_s *stream, int idx);

#ifdef CONFIG_ESP_AVB_SUPERFAST_CONNECT
/* Provisional stream-in start from restored NVS bindings — called
 * once at boot after avb_persist_load (see avtp.c). */
void avb_superfast_connect_start(avb_state_s *state);
#endif

/* Most recent stream-frame arrival for an input stream (µs,
 * esp_timer domain); 0 when RX inactive. Defined in avtp.c. */
int64_t avb_stream_in_last_rx_us(avb_state_s *state, uint16_t index);

/* AVB Lite unicast transport — control-plane writer, called from the
 * AVB main loop. Publishes each output stream's active unicast
 * destination MACs (from connected_listeners[]) into the tx_da[]
 * mailbox, or count 0 for multicast (non-Lite, no listeners, or
 * fan-out exceeded → MAAP escalation). */
void avb_lite_update_stream_tx_addrs(avb_state_s *state);

/* Writes stream journal records deferred while ingress was heavy (a
 * flash write then can latch the EMAC RX FIFO). Main loop, every pass. */
void avb_persist_journal_tick(avb_state_s *state);

/* EMAC RX un-wedge guard: recovers a receive DMA stuck in Suspended and
 * the P4's latched RX FIFO. Call every main-loop pass; no-op on targets
 * without an on-chip EMAC. */
void avb_emac_rx_unwedge_tick(void);
/* How long the EMAC frame now in the receive callback has been there,
 * 0 if none: tells a stuck RX task from a stuck DMA. */
uint32_t avb_emac_rx_cb_busy_ms(void);
/* esp_timer time of the last frame the EMAC dropped on receive, 0 if
 * none; registered as esp_ptp's receive-drop probe. */
int64_t avb_emac_rx_drop_probe(void);
bool avb_persist_ingress_quiet(void);

/* Lock-free TX-side snapshot of a stream's published unicast DAs.
 * Safe from the stream-out task / CRF timer while the control plane
 * updates concurrently. Returns the number of DAs copied into out[]
 * (0 → caller transmits to its multicast template DA). */
static inline AVB_TALKER_IRAM_ATTR int
avb_stream_tx_addrs_snapshot(const avb_talker_stream_s *stream,
                             eth_addr_t *out) {
  uint32_t s1, s2;
  int n;
  do {
    s1 = stream->tx_da_seq;
    __sync_synchronize();
    n = stream->tx_da_count;
    if (n > CONFIG_ESP_AVB_LITE_UNICAST_FANOUT)
      n = CONFIG_ESP_AVB_LITE_UNICAST_FANOUT;
    memcpy(out, stream->tx_da, (size_t)n * sizeof(eth_addr_t));
    __sync_synchronize();
    s2 = stream->tx_da_seq;
  } while (s1 != s2 || (s1 & 1));
  return n;
}

/* The presentation offset a Stream Output uses: its max transit time,
 * raised to CONFIG_ESP_AVB_TALKER_MIN_OFFSET_WIFI_US on a Wi-Fi
 * station, a failover one included: with its wired offset 1.4 % of a
 * failed-over Class B talker's frames reached a wired listener late.
 * A failover restarts the stream, which picks the offset up. */
static inline uint32_t avb_output_presentation_offset_ns(const avb_state_s *state,
                                                         int index) {
  uint32_t offset_ns = state->output_streams[index].presentation_time_offset_ns;
  uint32_t floor_ns = (uint32_t)CONFIG_ESP_AVB_TALKER_MIN_OFFSET_WIFI_US * 1000U;
  bool station = state->port[0].medium == avb_port_medium_wifi_ftm ||
                 avb_net_failover_wifi();
  if (station && offset_ns < floor_ns)
    offset_ns = floor_ns;
  return offset_ns;
}

/* True for the compressed video output, which exists while a video
 * source is registered (CONFIG_ESP_AVB_VIDEO). */
static inline bool avb_output_is_video(const avb_state_s *state,
                                       uint16_t index) {
#if CONFIG_ESP_AVB_VIDEO
  return index == AVB_VIDEO_OUTPUT_INDEX && index < state->num_output_streams;
#else
  (void)state;
  (void)index;
  return false;
#endif
}

/* avtp_cvf.c: the compressed video talker (IEEE 1722-2016 clause 8) on
 * output stream AVB_VIDEO_OUTPUT_INDEX. */
#if CONFIG_ESP_AVB_VIDEO
bool avb_cvf_registered(void);
/* The formats the video output lists: MJPEG's for each mode, then
 * H.264's. */
size_t avb_cvf_formats(const avtp_stream_format_s **formats);
bool avb_cvf_format_supported(const avtp_stream_format_s *format);
/* The source's current codec and mode as a stream format; false with no
 * source. */
bool avb_cvf_current_format(avtp_stream_format_s *format);
/* Switch the source to a listed format's codec, and an MJPEG format's
 * mode (SET_STREAM_FORMAT); with the stream stopped. */
esp_err_t avb_cvf_select_format(const avtp_stream_format_s *format);
/* The source's modes, the one it runs in and the one it started in; the
 * Video size CONTROL switches modes, the codec kept. */
size_t avb_cvf_modes(const esp_avb_video_mode_t **modes);
uint8_t avb_cvf_mode(void);
uint8_t avb_cvf_start_mode(void);
esp_err_t avb_cvf_select_mode(uint8_t mode);
int avb_cvf_start(avb_state_s *state, uint16_t index);
void avb_cvf_stop(avb_state_s *state, uint16_t index);
bool avb_cvf_streaming(void);
void avb_cvf_get_counters(aem_stream_out_counters_val_s *valid,
                          aem_stream_out_counters_s *counters);
/* The VIDEO-OUT line, from AVB-STATS. */
void avb_cvf_print_diag(void);
#else
static inline bool avb_cvf_registered(void) { return false; }
static inline size_t avb_cvf_formats(const avtp_stream_format_s **formats) {
  *formats = NULL;
  return 0;
}
static inline bool avb_cvf_format_supported(const avtp_stream_format_s *format) {
  (void)format;
  return false;
}
static inline bool avb_cvf_current_format(avtp_stream_format_s *format) {
  (void)format;
  return false;
}
static inline esp_err_t avb_cvf_select_format(const avtp_stream_format_s *format) {
  (void)format;
  return ESP_ERR_NOT_SUPPORTED;
}
static inline size_t avb_cvf_modes(const esp_avb_video_mode_t **modes) {
  *modes = NULL;
  return 0;
}
static inline uint8_t avb_cvf_mode(void) { return 0; }
static inline uint8_t avb_cvf_start_mode(void) { return 0; }
static inline esp_err_t avb_cvf_select_mode(uint8_t mode) {
  (void)mode;
  return ESP_ERR_NOT_SUPPORTED;
}
static inline int avb_cvf_start(avb_state_s *state, uint16_t index) {
  (void)state;
  (void)index;
  return ERROR;
}
static inline void avb_cvf_stop(avb_state_s *state, uint16_t index) {
  (void)state;
  (void)index;
}
static inline bool avb_cvf_streaming(void) { return false; }
static inline void avb_cvf_get_counters(aem_stream_out_counters_val_s *valid,
                                        aem_stream_out_counters_s *counters) {
  (void)valid;
  (void)counters;
}
static inline void avb_cvf_print_diag(void) {}
#endif

/* Codec functions */
const avb_codec_caps_s *avb_codec_get_caps(avb_codec_type_t codec_type);
/* Sample rates the codec's clock plan offers, in plan order. */
void avb_codec_plan_sample_rates(const avb_codec_caps_s *caps,
                                 avb_sample_rates_s *out);
/* MCLK to run `rate` from: the plan candidate equal to preferred_mclk_hz
 * when the plan lists it (keeps the APLL and its trim across a rate
 * change), else the first candidate the plan check has not rejected.
 * 0 when the rate has no usable candidate. codec_data receives the
 * matching codec-private row (may be NULL). */
uint32_t avb_codec_select_mclk(const avb_state_s *state, uint32_t rate,
                               uint32_t preferred_mclk_hz,
                               const void **codec_data);
/* Arithmetic check of every plan candidate against the codec limits,
 * the I2S divider rule and the APLL range; logs one line per candidate
 * and flags rejects in clock_plan_invalid_mask. No hardware access. */
esp_err_t avb_codec_validate_clock_plan(avb_state_s *state);
esp_err_t avb_config_i2s(avb_state_s *state);
/* Allocates what a stream-in keeps, while the heap is still whole. */
void avb_stream_in_reserve(void);
esp_err_t avb_config_codec(avb_state_s *state);
/* Reconfigure I2S + codec to a new sample rate. Only valid while no
 * stream is running in either direction (codecs need a stop/start
 * around a rate change); the AECP SET_STREAM_FORMAT handler gates
 * this with STREAM_IS_RUNNING. */
esp_err_t avb_audio_set_rate(avb_state_s *state, uint32_t rate);
int16_t avb_codec_quantize_tenth_db(const codec_control_range_s *ranges,
                                    bool gain, int16_t value_tenth_db);
void avb_codec_set_vol(avb_state_s *state, float db);
void avb_codec_set_mic_gain(avb_state_s *state, float db);

/* NVS persistent storage */
esp_err_t avb_persist_load(avb_state_s *state);
esp_err_t avb_persist_save(avb_state_s *state);

/* Centralized periodic diagnostic — prints per-task %CPU, per-core
 * utilization, stack high-water marks, STREAM-IN, STREAM-OUT, and
 * MCLK/PLL state every AVB_STATS_WINDOW_MS (see avbstats.c). All
 * periodic logging runs from this low-priority sampler; measurement
 * code (handlers, drain, PLL tick) only updates shared counters. */
void avb_cpu_stats_start(void);

/* Give AVB-STATS a pointer to the AVB state so it can sample
 * media-clock/PLL data for the MCLK line. Must be called before
 * the first stats tick fires (safe to call immediately after
 * avb_create_state). */
void avb_cpu_stats_set_state(avb_state_s *state);

/* Print the MCLK/PLL status line using the latest computed values in
 * state->media_clock. Called by AVB-STATS. Resets the per-window
 * drift accumulators after printing. */
void avb_pll_print_stats(avb_state_s *state);

/* Cumulative productive-work microseconds spent inside avb_stream_out_task
 * (excludes busy-wait). Delta over a window gives the "real" CPU AVB-OUT
 * would need if the busy-wait were replaced with a yielding wait. */
uint64_t avb_stream_out_work_us_total(void);

/* Print the per-window STREAM-OUT diagnostic line — called by AVB-STATS.
 * Silent when no TX session is active. Mirrors avb_stream_in_print_diag. */
void avb_stream_out_print_diag(void);
/* Hot-path API: capture a snapshot of current state under the persist
 * mutex and mark it dirty. Returns immediately — the actual flash
 * write happens later from the persist task. Safe to call from any
 * task that writes persist-tracked state. */
void avb_persist_request_save(avb_state_s *state);
/* As avb_persist_request_save, for state that only seeds the next boot
 * (the media-clock trim): written with the next save or once streams
 * stop, never by a forced flush, which stalls a talker about 30 ms. */
void avb_persist_request_lazy_save(avb_state_s *state);
/* Record the stream ID a talker confirmed for an input binding; saved
 * lazily. avb_persist_saved_stream_id returns it while the binding still
 * names the same talker and talker_uid. */
void avb_persist_note_stream_id(avb_state_s *state, uint16_t index);
bool avb_persist_saved_stream_id(const avb_state_s *state, uint16_t index,
                                 uint8_t *stream_id);
/* Stream-journal persistence: append one 32-byte stream record instead of
 * rewriting the whole persistent blob. Intended for connect/disconnect hot
 * paths where a full NVS blob write is too disruptive. */
esp_err_t avb_persist_append_input_stream(avb_state_s *state, uint16_t index);
esp_err_t avb_persist_append_output_stream(avb_state_s *state, uint16_t index);
/* Save the operating sample rate, after a stream format changed it, so
 * the next boot comes up at that rate. Written like a journal record. */
esp_err_t avb_persist_save_rate(avb_state_s *state);
/* The video source's mode, deferred like the rate while ingress is busy. */
esp_err_t avb_persist_save_video_mode(avb_state_s *state);
/* Save the Stream Port Input mappings, deferred like the rate. */
esp_err_t avb_persist_save_input_map(avb_state_s *state);
/* Audio channels a stream format carries; 0 for CRF or unknown. */
uint16_t avb_stream_format_channels(const avtp_stream_format_s *fmt);
/* SR class an AAF output format's frame interval implies (250 us: Class B,
 * 125 us: Class A); false for any other format. */
bool avb_output_format_class(const avtp_stream_format_s *fmt, bool *class_b);
/* The supported format of a stream's format family at rate_hz, written
 * over `format`; false when the family has none at that rate. */
bool avb_stream_format_at_rate(avb_state_s *state, bool is_output,
                               uint16_t index, uint8_t format[8],
                               uint32_t rate_hz);
/* Set an output stream's class and VLAN to the class its format implies;
 * false, changing nothing, when the format implies none. */
bool avb_output_stream_class_from_format(avb_state_s *state, uint16_t index);
/* Declare an output stream's Talker Advertise at once, after a change of
 * its format or class, instead of at the next periodic declaration.
 * except_listener is a connected_listeners[] row whose ACMP connection
 * does not hold the stream ID (the listener the change is made for), or
 * -1. */
void avb_output_stream_declare_now(avb_state_s *state, uint16_t index,
                                   int except_listener);
/* FreeRTOS task entry point for the deferred NVS writer. */
void avb_persist_task(void *arg);
void i2s_task(void *arg);

/* Helper functions */
void stream_id_from_mac(eth_addr_t *mac_addr, uint8_t *stream_id, size_t uid);

/* A factory-MAC entity ID of a registered device to its registered one,
 * in place; false when not one (avbregistry.c). */
bool avb_registry_translate_entity_id(uint8_t entity_id[8]);

/* The NVS namespace esp_avb keeps its settings in. */
#define AVB_NVS_NAMESPACE "avb"

/* Logs this boot's reset reason and counts unexpected ones (crashes,
 * watchdogs, power) in NVS; the log object's header carries both. From
 * avb_start, once NVS is up. */
void avb_log_note_reset(void);

/* avblog.c: the console log as MEMORY_OBJECT 1, type LOG_OBJECT. The
 * object's addresses start at AVB_LOG_OBJECT_BASE (above the 32-bit
 * space, so it can't overlap the logo's real address): a 128-byte ASCII
 * header, then the ring. */
#define AVB_LOG_OBJECT_BASE 0x100000000ULL
#define AVB_LOG_HEADER_LEN 128
#define AVB_LOG_READ_OK 0
#define AVB_LOG_READ_TOO_HIGH 1
/* One ADDRESS_ACCESS READ: offset from AVB_LOG_OBJECT_BASE, length, and
 * where the bytes go. */
typedef struct {
  uint64_t offset;
  uint32_t length;
  uint8_t *data;
} avb_log_read_s;
#if CONFIG_ESP_AVB_LOG_OBJECT
bool avb_log_object_enabled(void);
/* Header plus the bytes held: 128 + min(total, ring). */
uint64_t avb_log_object_length(void);
uint64_t avb_log_object_max_length(void);
/* Answers all READs of one command under one lock; ptp_ns is the gPTP
 * time for the header, 0 while unsynced. AVB_LOG_READ_TOO_HIGH when any
 * read runs past the object, and then nothing is read. */
int avb_log_object_read(avb_log_read_s *reads, int count, uint64_t ptp_ns);
/* Counts one ADDRESS_ACCESS command's cost (cycles, response sent) for
 * the summary. */
void avb_log_object_note_command(uint32_t cycles);
/* Logs a summary of the log object's own cost every 60 s. */
void avb_log_object_tick(void);
#else
static inline bool avb_log_object_enabled(void) { return false; }
static inline uint64_t avb_log_object_length(void) { return 0; }
static inline uint64_t avb_log_object_max_length(void) { return 0; }
static inline int avb_log_object_read(avb_log_read_s *reads, int count,
                                      uint64_t ptp_ns) {
  return AVB_LOG_READ_TOO_HIGH;
}
static inline void avb_log_object_note_command(uint32_t cycles) {}
static inline void avb_log_object_tick(void) {}
#endif

/* avbcrash.c: the last crash's core dump as a CRASH_DUMP memory object,
 * from AVB_CRASH_OBJECT_BASE (the raw ESP-IDF core dump image). */
#define AVB_CRASH_OBJECT_BASE 0x200000000ULL
#if CONFIG_ESP_AVB_CRASH_OBJECT
/* Finds the coredump partition and checks for a stored dump; at start. */
void avb_crash_object_init(void);
bool avb_crash_object_enabled(void);
/* The stored dump's size, 0 when there is none. */
uint64_t avb_crash_object_length(void);
/* The coredump partition's size. */
uint64_t avb_crash_object_max_length(void);
/* AVB_LOG_READ_TOO_HIGH past the stored dump. */
int avb_crash_object_read(uint64_t offset, uint32_t length, uint8_t *data);
/* Invalidates the stored dump (START_OPERATION ERASE). */
esp_err_t avb_crash_object_erase(void);
#else
static inline void avb_crash_object_init(void) {}
static inline bool avb_crash_object_enabled(void) { return false; }
static inline uint64_t avb_crash_object_length(void) { return 0; }
static inline uint64_t avb_crash_object_max_length(void) { return 0; }
static inline int avb_crash_object_read(uint64_t offset, uint32_t length,
                                        uint8_t *data) {
  return AVB_LOG_READ_TOO_HIGH;
}
static inline esp_err_t avb_crash_object_erase(void) {
  return ESP_ERR_NOT_SUPPORTED;
}
#endif
#if CONFIG_ESP_AVB_CRASH_TEST
/* Test builds: an ADDRESS_ACCESS EXECUTE at AVB_CRASH_OBJECT_BASE aborts
 * the board, so the crash dump path can be tried without a USB cable. */
void avb_crash_object_test_crash(void);
#endif

/* avbfw.c: firmware update over ATDECC (IEEE 1722.1-2021 Annex D) into
 * the inactive OTA slot, a FIRMWARE_IMAGE memory object from
 * AVB_FIRMWARE_OBJECT_BASE. */
#define AVB_FIRMWARE_OBJECT_BASE 0x300000000ULL
#define AVB_FW_WRITE_OK 0
#define AVB_FW_WRITE_INVALID 1  /* ADDRESS_INVALID */
#define AVB_FW_WRITE_TOO_HIGH 2 /* ADDRESS_TOO_HIGH */
#if CONFIG_ESP_AVB_FIRMWARE_OBJECT
/* Finds the inactive slot, and whether this boot runs an image not yet
 * kept; at start. */
void avb_fw_init(void);
bool avb_fw_object_enabled(void);
/* 0, or the stored image's length while it waits for the reboot. */
uint64_t avb_fw_object_length(void);
/* The inactive slot's size. */
uint64_t avb_fw_object_max_length(void);
/* START_OPERATION UPLOAD, STORE / STORE_AND_REBOOT and ABORT_OPERATION;
 * op_id receives the new operation's ID. */
aecp_status_t avb_fw_start_upload(avb_state_s *state, uint64_t length,
                                  uint16_t *op_id);
aecp_status_t avb_fw_start_store(avb_state_s *state, bool reboot,
                                 uint16_t *op_id);
aecp_status_t avb_fw_abort(avb_state_s *state, uint16_t op_id);
/* One ADDRESS_ACCESS WRITE at an offset into the image: AVB_FW_WRITE_*. */
int avb_fw_write(uint64_t offset, const uint8_t *data, uint32_t length);
/* True while the board's streams are stopped for an upload:
 * avb_start_stream_in/out then start nothing. */
bool avb_fw_streams_paused(void);
/* From the AVB task: keeps or rolls back a new image, finishes a store
 * (status, reboot), restarts paused streams when the lock goes. */
void avb_fw_tick(avb_state_s *state);
#else
static inline void avb_fw_init(void) {}
static inline bool avb_fw_object_enabled(void) { return false; }
static inline uint64_t avb_fw_object_length(void) { return 0; }
static inline uint64_t avb_fw_object_max_length(void) { return 0; }
static inline bool avb_fw_streams_paused(void) { return false; }
static inline void avb_fw_tick(avb_state_s *state) {}
#endif

/* A bridge is an ATDECC entity for maintenance only (CONFIG_ESP_AVB_ATDECC
 * on a bridge build): its model has the AVB interface, the strings and
 * the memory objects, and no streams, audio, clocks or controls. */
#if defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
#define AVB_ENTITY_HAS_STREAMS 0
#else
#define AVB_ENTITY_HAS_STREAMS 1
#endif

/* avbcpfw.c: the coprocessor's firmware over ATDECC, a second
 * FIRMWARE_IMAGE memory object from AVB_COPROCESSOR_FW_OBJECT_BASE that
 * the app registered (esp_avb_register_coprocessor_fw). */
#define AVB_COPROCESSOR_FW_OBJECT_BASE 0x400000000ULL
#if CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT
bool avb_cpfw_object_enabled(void);
const char *avb_cpfw_object_name(void);
/* 0, or the stored image's length while the restart is pending. */
uint64_t avb_cpfw_object_length(void);
uint64_t avb_cpfw_object_max_length(void);
/* START_OPERATION UPLOAD, STORE / STORE_AND_REBOOT and ABORT_OPERATION. */
aecp_status_t avb_cpfw_start_upload(avb_state_s *state, uint64_t length,
                                    uint16_t *op_id);
aecp_status_t avb_cpfw_start_store(avb_state_s *state, uint16_t *op_id);
aecp_status_t avb_cpfw_abort(avb_state_s *state, uint16_t op_id);
/* One ADDRESS_ACCESS WRITE at an offset into the image: AVB_FW_WRITE_*. */
int avb_cpfw_write(uint64_t offset, const uint8_t *data, uint32_t length);
/* From the AVB task: reports a store's progress and result, then
 * switches the coprocessor and restarts. */
void avb_cpfw_tick(avb_state_s *state);
#else
static inline bool avb_cpfw_object_enabled(void) { return false; }
static inline void avb_cpfw_tick(avb_state_s *state) {}
#endif

/* Memory objects by descriptor index: 0 is the logo, then the console log,
 * the crash dump, the firmware image and the coprocessor's firmware when
 * they are on, in that order. Controllers find them by memory_object_type
 * (and the two firmware images by name). */
typedef enum {
  avb_memory_object_none,
  avb_memory_object_logo,
  avb_memory_object_log,
  avb_memory_object_crash,
  avb_memory_object_firmware,
  avb_memory_object_coprocessor_firmware,
} avb_memory_object_kind_t;
static inline int avb_memory_object_count(void) {
  return 1 + (avb_log_object_enabled() ? 1 : 0) +
         (avb_crash_object_enabled() ? 1 : 0) +
         (avb_fw_object_enabled() ? 1 : 0) +
         (avb_cpfw_object_enabled() ? 1 : 0);
}
static inline avb_memory_object_kind_t
avb_memory_object_kind(uint16_t index) {
  int next = 0;
  if (index == next++)
    return avb_memory_object_logo;
  if (avb_log_object_enabled() && index == next++)
    return avb_memory_object_log;
  if (avb_crash_object_enabled() && index == next++)
    return avb_memory_object_crash;
  if (avb_fw_object_enabled() && index == next++)
    return avb_memory_object_firmware;
  if (avb_cpfw_object_enabled() && index == next++)
    return avb_memory_object_coprocessor_firmware;
  return avb_memory_object_none;
}
static inline int avb_crash_object_index(void) {
  return avb_log_object_enabled() ? 2 : 1;
}
static inline int avb_fw_object_index(void) {
  return 1 + (avb_log_object_enabled() ? 1 : 0) +
         (avb_crash_object_enabled() ? 1 : 0);
}
static inline int avb_cpfw_object_index(void) {
  return avb_fw_object_index() + (avb_fw_object_enabled() ? 1 : 0);
}

#endif /* _ESP_AVB_AVB_H_ */
