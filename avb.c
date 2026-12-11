/*
 * Copyright 2024-2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component
 *
 * This component provides an implementation of an AVB talker and listener.
 *
 * This file provides the main entry point for the AVB task.
 */

#include "avb.h"
#include "driver/i2s_std.h"
#include "avbbridge.h"
#include "audio_codec_if.h"
#include "esp_codec_dev.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include <driver/gpio.h>
#include <esp_task_wdt.h>
#include <esp_wifi.h>
#include <math.h>
#include <nvs_flash.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Global state */
avb_state_s *s_state;

bool esp_avb_busy(void) {
  avb_state_s *state = s_state;
  if (!state)
    return false;
  avb_entity_cap_s caps;
  memcpy(&caps, &state->own_entity.summary.entity_capabilities, sizeof(caps));
  if (caps.efu_mode)
    return true;
  for (int i = 0; i < state->num_output_streams; i++)
    if (state->output_streams[i].streaming)
      return true;
  return state->stream_in_active;
}

#if AVB_AUDIO_TEST_BOOT_RATE_HZ > 0
static void avb_audio_test_run(avb_state_s *state);
#endif
static void avb_refresh_link_speed(avb_state_s *state);

// logo.png
#ifdef CONFIG_ESP_AVB_ATDECC
/* The ATDECC memory object's logo. */
extern const char logo_png_start[] asm("_binary_logo_png_start");
extern const char logo_png_end[] asm("_binary_logo_png_end");
#endif

/* Return the local STREAM_INPUT index used for the CRF media-clock input.
 * Talker-only endpoints expose only the CRF input at index 0. Endpoints with
 * audio listener support keep audio at index 0 and CRF at index 1. */
uint16_t avb_get_crf_input_index(avb_state_s *state) {
  return state->config.listener ? AVB_DEFAULT_CRF_INPUT_INDEX : 0;
}

/* Return the local STREAM_OUTPUT index used for the CRF media-clock output.
 * Talker endpoints expose audio at index 0 and CRF at index 1. */
uint16_t avb_get_crf_output_index(avb_state_s *state) {
  (void)state;
  return AVB_DEFAULT_CRF_OUTPUT_INDEX;
}

static cip_sfc_sample_rate_t avb_cip_sfc_from_hz(uint32_t hz) {
  switch (hz) {
  case 32000:
    return cip_sfc_sample_rate_32k;
  case 44100:
    return cip_sfc_sample_rate_44_1k;
  case 48000:
    return cip_sfc_sample_rate_48k;
  case 88200:
    return cip_sfc_sample_rate_88_2k;
  case 96000:
    return cip_sfc_sample_rate_96k;
  case 176400:
    return cip_sfc_sample_rate_176_4k;
  case 192000:
    return cip_sfc_sample_rate_192k;
  default:
    return cip_sfc_sample_rate_48k;
  }
}

static aaf_pcm_sample_rate_t avb_aaf_rate_from_hz(uint32_t hz) {
  switch (hz) {
  case 8000:
    return aaf_pcm_sample_rate_8k;
  case 16000:
    return aaf_pcm_sample_rate_16k;
  case 24000:
    return aaf_pcm_sample_rate_24k;
  case 32000:
    return aaf_pcm_sample_rate_32k;
  case 44100:
    return aaf_pcm_sample_rate_44_1k;
  case 48000:
    return aaf_pcm_sample_rate_48k;
  case 88200:
    return aaf_pcm_sample_rate_88_2k;
  case 96000:
    return aaf_pcm_sample_rate_96k;
  case 176400:
    return aaf_pcm_sample_rate_176_4k;
  case 192000:
    return aaf_pcm_sample_rate_192k;
  default:
    return aaf_pcm_sample_rate_48k;
  }
}

static uint16_t avb_samples_per_frame_from_hz(uint32_t hz) {
  switch (hz) {
  case 88200:
  case 96000:
    return 12;
  case 176400:
  case 192000:
    return 24;
  default:
    return 6;
  }
}

static bool avb_sample_rate_supported(const avb_sample_rates_s *rates,
                                      uint32_t hz) {
  for (uint8_t i = 0; i < rates->num_rates && i < ARRAY_SIZE(rates->sample_rates);
       i++) {
    if (rates->sample_rates[i] == hz)
      return true;
  }
  return false;
}

static bool avb_bit_rate_supported(const avb_bit_rates_s *rates, uint8_t bits) {
  for (uint8_t i = 0; i < rates->num_rates && i < ARRAY_SIZE(rates->bit_rates);
       i++) {
    if (rates->bit_rates[i] == bits)
      return true;
  }
  return false;
}

static void avb_intersect_sample_rates(avb_sample_rates_s *out,
                                       const avb_sample_rates_s *a,
                                       const avb_sample_rates_s *b) {
  memset(out, 0, sizeof(*out));
  for (uint8_t i = 0; i < a->num_rates && i < ARRAY_SIZE(a->sample_rates); i++) {
    uint32_t hz = a->sample_rates[i];
    if (avb_sample_rate_supported(b, hz) &&
        out->num_rates < ARRAY_SIZE(out->sample_rates)) {
      out->sample_rates[out->num_rates++] = hz;
    }
  }
}

static void avb_intersect_bit_rates(avb_bit_rates_s *out,
                                    const avb_bit_rates_s *a,
                                    const avb_bit_rates_s *b) {
  memset(out, 0, sizeof(*out));
  for (uint8_t i = 0; i < a->num_rates && i < ARRAY_SIZE(a->bit_rates); i++) {
    uint8_t bits = a->bit_rates[i];
    if (avb_bit_rate_supported(b, bits) &&
        out->num_rates < ARRAY_SIZE(out->bit_rates)) {
      out->bit_rates[out->num_rates++] = bits;
    }
  }
}

/* Media VLAN for the current mode: the AVB Lite media VLAN
 * (profiles/avb_lite.md §7, 2 by default or 0 for a priority tag only)
 * while in AVB Lite, the SR class VLANs otherwise. Streams already
 * running keep their tag until they restart. */
static void avb_apply_media_vlan(avb_state_s *state) {
  uint16_t class_a_vlan = state->config.class_a_vlan_id
                              ? state->config.class_a_vlan_id
                              : CONFIG_ESP_AVB_STREAM_VLAN_ID_CLASS_A;
  uint16_t class_b_vlan = state->config.class_b_vlan_id
                              ? state->config.class_b_vlan_id
                              : CONFIG_ESP_AVB_STREAM_VLAN_ID_CLASS_B;
  if (state->avb_lite) {
    class_a_vlan = CONFIG_ESP_AVB_LITE_MEDIA_VLAN_ID;
    class_b_vlan = CONFIG_ESP_AVB_LITE_MEDIA_VLAN_ID;
  }
  int_to_octets(&class_a_vlan, state->msrp_mappings[0].vlan_id, 2);
  int_to_octets(&class_b_vlan, state->msrp_mappings[1].vlan_id, 2);
  for (int i = 0; i < state->num_output_streams; i++) {
    uint16_t mapping_index =
        state->output_streams[i].stream_info_flags.class_b ? 1 : 0;
    memcpy(state->output_streams[i].vlan_id,
           state->msrp_mappings[mapping_index].vlan_id, 2);
  }
}

static void avb_declare_output_stream(avb_state_s *state, uint16_t index,
                                      int except_listener);

static void avb_update_avb_lite_from_ptp(avb_state_s *state) {
  bool avb_lite = state->config.avb_lite_compliant &&
                  state->ptp_status.ptp_profile == ptp_profile_standard;
  if (state->avb_lite != avb_lite) {
    avbinfo("AVB Lite mode %s (PTP profile: %s, compliant: %s)",
            avb_lite ? "enabled" : "disabled",
            state->ptp_status.ptp_profile == ptp_profile_gptp ? "gPTP" : "standard",
            state->config.avb_lite_compliant ? "yes" : "no");
    /* MVRP stops in AVB Lite: withdraw the SR class VLANs once. */
    if (avb_lite) {
      for (int m = 0; m < state->msrp_mappings_count; m++)
        mrp_withdraw_vlan(state, 0, state->msrp_mappings[m].vlan_id);
    }
    state->avb_lite = avb_lite;
    avb_apply_media_vlan(state);
    for (int i = 0; i < state->num_output_streams; i++) {
      avb_talker_stream_s *stream = &state->output_streams[i];
      stream->lite_declared_multicast = false;
      stream->lite_tx_multicast = false;
      stream->lite_multicast_admitted = false;
    }
    if (avb_lite) {
      /* Declare the Lite value (zero address, priority 5, media VLAN)
       * before the CVU redeclaration, so the gPTP value never goes out
       * as CVU SRP. */
      if (state->config.talker) {
        for (int i = 0; i < state->num_output_streams; i++) {
          static const uint8_t zero_sid[UNIQUE_ID_LEN] = {0};
          if (memcmp(state->output_streams[i].stream_id, zero_sid,
                     UNIQUE_ID_LEN) != 0)
            avb_declare_output_stream(state, i, -1);
        }
      }
      mrp_lite_enter(state, 0);
    } else {
      mrp_lite_exit(state);
    }
  }
  state->avb_lite = avb_lite;
}

/* Class B's own cadence, one frame each 250 us: rate/4000 samples a
 * frame, for the 48 kHz family (profiles/avb_wireless.md §4). */
static uint16_t avb_class_b_samples_per_frame(uint32_t hz) {
  switch (hz) {
  case 48000:
    return 12;
  case 96000:
    return 24;
  case 192000:
    return 48;
  default:
    return 0;
  }
}

/* Largest AAF payload one Ethernet frame carries after the 24-octet
 * AVTPDU header. */
#define AVB_AAF_MAX_PAYLOAD (1500 - 24)

static void avb_add_aaf_format(avtp_stream_format_s *formats,
                               size_t max_formats, size_t *count,
                               uint8_t bit_depth, uint32_t hz,
                               uint8_t channels, uint16_t samples_per_frame) {
  /* Both depths travel in 32-bit containers. */
  if (samples_per_frame == 0 || *count >= max_formats ||
      (uint32_t)samples_per_frame * channels * 4 > AVB_AAF_MAX_PAYLOAD)
    return;
  avtp_stream_format_aaf_pcm_s aaf = AVB_DEFAULT_FORMAT_AAF(
      bit_depth, avb_aaf_rate_from_hz(hz), channels, false);
  /* The wire field is 10 bits split 6+4. */
  aaf.samples_per_frame_h = (samples_per_frame >> 4) & 0x3F;
  aaf.samples_per_frame = samples_per_frame & 0x0F;
  formats[(*count)++].aaf_pcm = aaf;
}

/* Per supported rate, in sample_rates[] order: AM824; AAF at Milan's
 * cadence (one Class A interval a frame, rate/8000 samples) and at Class
 * B's own (rate/4000), each 32-bit (Milan Base, Milan v1.3 §6.2: our
 * 24-bit codec pads the low byte as a talker and truncates as a
 * listener) and 24-in-32 (what macOS advertises natively), at the full
 * channel count and at 2 channels (AVB Wireless §4). Formats that do not
 * fit one Ethernet frame are left out. */
static size_t avb_build_audio_formats(avtp_stream_format_s *formats,
                                      size_t max_formats,
                                      const uint32_t *sample_rates,
                                      size_t sample_rate_count,
                                      uint8_t channels_per_stream) {
  size_t n = 0;
  for (size_t i = 0; i < sample_rate_count && n < max_formats; i++) {
    uint32_t hz = sample_rates[i];
    formats[n++].am824 = (avtp_stream_format_am824_s)AVB_DEFAULT_FORMAT_AM824(
        avb_cip_sfc_from_hz(hz), channels_per_stream);
    uint16_t cadences[2] = {avb_samples_per_frame_from_hz(hz),
                            avb_class_b_samples_per_frame(hz)};
    uint8_t channel_counts[2] = {channels_per_stream,
                                 channels_per_stream > 2 ? 2 : 0};
    for (int channel_idx = 0; channel_idx < 2; channel_idx++) {
      uint8_t channels = channel_counts[channel_idx];
      if (channels == 0)
        continue;
      for (int cadence_idx = 0; cadence_idx < 2; cadence_idx++) {
        avb_add_aaf_format(formats, max_formats, &n, 32, hz, channels,
                           cadences[cadence_idx]);
        avb_add_aaf_format(formats, max_formats, &n, 24, hz, channels,
                           cadences[cadence_idx]);
      }
    }
  }
  return n;
}

/* Remove one entry from a talker stream's connected_listeners[] table,
 * compacting the tail and keeping connection_count in sync. Shared by
 * the ACMP disconnect path (atdecc.c) and the MSRP leave/age-out path
 * (mrp.c); lives here because atdecc.c is not compiled in every build. */
void avb_remove_talker_listener_by_index(avb_talker_stream_s *stream,
                                         int idx) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  if (count > AVB_MAX_NUM_CONNECTED_LISTENERS)
    count = AVB_MAX_NUM_CONNECTED_LISTENERS;
  if (idx < 0 || idx >= count)
    return;
  for (int i = idx; i < count - 1; i++) {
    stream->connected_listeners[i] = stream->connected_listeners[i + 1];
  }
  count--;
  int_to_octets(&count, stream->connection_count, 2);
  memset(&stream->connected_listeners[count], 0,
         sizeof(stream->connected_listeners[0]));
}

/* Bandwidth one copy of a stream takes on the wire, in bit/s: TSpec
 * frames plus the 42 octets per frame MaxFrameSize leaves out
 * (preamble, header, tag, FCS, interframe gap), at the class
 * measurement interval (IEEE 802.1Q-2022 34.4, 35.2.2.8.4). */
#define AVB_TSPEC_OVERHEAD_OCTETS 42u
uint64_t avb_tspec_copy_bps(uint16_t max_frame_size,
                            uint16_t max_interval_frames, bool class_b,
                            uint32_t overhead_octets) {
  uint64_t intervals = class_b ? 4000u : 8000u;
  return ((uint64_t)max_frame_size + overhead_octets) * max_interval_frames *
         intervals * 8u;
}

uint64_t avb_stream_out_copy_bps(avb_state_s *state, uint16_t index) {
  return avb_tspec_copy_bps(
      avb_compute_tspec_max_frame_size(state, index),
      avb_compute_tspec_max_interval_frames(state, index),
      state->output_streams[index].stream_info_flags.class_b,
      AVB_TSPEC_OVERHEAD_OCTETS);
}

/* Destination address an output stream's Talker declaration carries.
 * In AVB Lite it shows the transport mode: zero while the stream goes
 * unicast, the MAAP address once it has escalated (profiles/avb_lite.md
 * §6, Declaration content). */
static const eth_addr_t *avb_declared_dest_addr(avb_state_s *state,
                                                avb_talker_stream_s *stream) {
  static const eth_addr_t zero_da = {0};
  if (state->avb_lite && !stream->lite_declared_multicast)
    return &zero_da;
  return &stream->stream_dest_addr;
}

/* Class each output stream last ran in, as an ACMP listener or a format
 * change set it, from the stream journal: 0 when none was saved, else
 * 1 + class_b. A listener that reconnects after this talker restarts
 * asks for the class it saved, and changing class then withdraws the
 * Talker Advertise for two LeaveAll periods (observed: 19 s without
 * audio after a reboot reset a Class A stream to the Class B of its
 * frame interval). */
static uint8_t s_output_class_journaled[AVB_PERSIST_MAX_OUTPUT_STREAMS];
/* Each output stream's journaled stream ID generation + 1; 0 for none. */
static uint8_t s_output_gen_journaled[AVB_PERSIST_MAX_OUTPUT_STREAMS];

/* An AAF output's frame interval is its SR class: 250 us of samples per
 * frame is Class B, 125 us is Class A. Talkers advertise from boot,
 * before any listener picks a class, and a switch may keep the first
 * value it learned (observed: a switch still forwarding Class A 30 s
 * after the talker re-declared Class B), so the boot declaration has
 * to carry the class the format was built for. A compressed video
 * format is Class B, the class its TSpec is sized for. */
bool avb_output_format_class(const avtp_stream_format_s *fmt, bool *class_b) {
  if (fmt->cvf.subtype == avtp_subtype_cvf) {
    *class_b = AVTP_CVF_CLASS_B;
    return true;
  }
  if (fmt->aaf_pcm.subtype != avtp_subtype_aaf)
    return false;
  uint32_t sample_rate = aaf_code_to_sample_rate(fmt->aaf_pcm.sample_rate);
  uint32_t samples_per_frame = (fmt->aaf_pcm.samples_per_frame_h << 4) |
                               fmt->aaf_pcm.samples_per_frame;
  if (sample_rate == 0 || samples_per_frame == 0)
    return false;
  uint32_t interval_us = samples_per_frame * 1000000u / sample_rate;
  if (interval_us != 125 && interval_us != 250)
    return false;
  *class_b = interval_us == 250;
  return true;
}

static void avb_output_stream_set_class(avb_state_s *state, uint16_t index,
                                        bool class_b) {
  avb_talker_stream_s *stream = &state->output_streams[index];
  stream->stream_info_flags.class_b = class_b ? 1 : 0;
  int mapping_index = class_b ? 1 : 0;
  if (mapping_index < state->msrp_mappings_count)
    memcpy(stream->vlan_id, state->msrp_mappings[mapping_index].vlan_id, 2);
}

bool avb_output_stream_class_from_format(avb_state_s *state, uint16_t index) {
  bool class_b = false;
  if (!avb_output_format_class(&state->output_streams[index].stream_format,
                               &class_b))
    return false;
  avb_output_stream_set_class(state, index, class_b);
  if (state->output_streams[index].stream_format.cvf.subtype ==
      avtp_subtype_cvf)
    avbinfo("Stream out %u: class %c for compressed video", index,
            class_b ? 'B' : 'A');
  else
    avbinfo("Stream out %u: class %c from its %u us frames", index,
            class_b ? 'B' : 'A', class_b ? 250u : 125u);
  return true;
}

#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
static void avb_output_streams_class_from_format(avb_state_s *state) {
  for (uint16_t i = 0; i < state->num_output_streams; i++) {
    /* The video stream is Class B whatever a journal record says. */
    if (i < AVB_PERSIST_MAX_OUTPUT_STREAMS && s_output_class_journaled[i] &&
        !avb_output_is_video(state, i)) {
      bool class_b = s_output_class_journaled[i] == 2;
      avb_output_stream_set_class(state, i, class_b);
      avbinfo("Stream out %u: class %c as last saved", i,
              class_b ? 'B' : 'A');
      continue;
    }
    avb_output_stream_class_from_format(state, i);
  }
}
#endif

#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE) &&                                    \
    defined(CONFIG_ESP_AVB_TALKER_NEW_STREAM_ID_ON_GROW)
/* A stream ID left the wire this long ago is gone from every bridge: two
 * of the longest Milan LeaveAll periods and a LeaveTime, as for a value
 * change (MSRP_VALUE_CHANGE_HOLDOFF_US in mrp.c). */
#define AVB_STREAM_ID_REUSE_US (32 * 1000 * 1000)

static void stream_id_set_generation(uint8_t *stream_id, uint8_t gen) {
  stream_id[UNIQUE_ID_LEN - 1] =
      (uint8_t)((stream_id[UNIQUE_ID_LEN - 1] & 0x3f) | (gen << 6));
}

/* IEEE 802.1Q-2022 35.2.2.8 lets no FirstValue change for a registered
 * stream ID: a stream that grows its reservation under the same ID waits
 * two LeaveAll periods with no Talker Advertise (13 to 23 s on a MOTU
 * switch), or a bridge that kept the old, smaller TSpec polices it (seen:
 * 36 % of the frames dropped). Under a stream ID no bridge has seen for
 * AVB_STREAM_ID_REUSE_US the grown stream is declared, with the old ID's
 * Leave, as soon as MAAP has its generation's own address (about 1.5 s),
 * and a PC endpoint doing so had audio 1 to 3 s after the connect. Only
 * while nothing would lose the stream: it is not running,
 * so its frame template is rebuilt at the next start, and no listener
 * other than except_listener holds an ACMP connection to the old ID. */
static bool avb_output_stream_renew_id(avb_state_s *state, uint16_t index,
                                       int except_listener) {
  avb_talker_stream_s *stream = &state->output_streams[index];
  if (stream->streaming)
    return false;
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++)
    if (stream->connected_listeners[i].acmp_connected && i != except_listener)
      return false;
  int64_t now_us = esp_timer_get_time();
  for (int step = 1; step < AVB_STREAM_ID_GENERATIONS; step++) {
    uint8_t gen = (uint8_t)((stream->stream_id_gen + step) %
                            AVB_STREAM_ID_GENERATIONS);
    if (now_us - stream->stream_id_retired_us[gen] < AVB_STREAM_ID_REUSE_US) {
      avbinfo("Stream out %u: stream ID generation %u left the wire %lld s "
              "ago",
              index, gen,
              (long long)((now_us - stream->stream_id_retired_us[gen]) /
                          1000000));
      continue;
    }
    unique_id_t next;
    memcpy(next, stream->stream_id, UNIQUE_ID_LEN);
    stream_id_set_generation(next, gen);
    if (!mrp_talker_forget(0, &next))
      continue; /* a bridge still reflects it */
    mrp_withdraw_talker(state, 0, &stream->stream_id);
    stream->stream_id_retired_us[stream->stream_id_gen] = now_us;
    stream->stream_id_gen = gen;
    memcpy(stream->stream_id, next, UNIQUE_ID_LEN);
    /* Readiness was declared for the old ID. Listeners known only from
     * MSRP go with it, ACMP ones declare again for the new ID. */
    for (int i = count - 1; i >= 0; i--) {
      if (i >= AVB_MAX_NUM_CONNECTED_LISTENERS)
        continue;
      if (!stream->connected_listeners[i].acmp_connected) {
        avb_remove_talker_listener_by_index(stream, i);
        continue;
      }
      stream->connected_listeners[i].msrp_ready = false;
      stream->connected_listeners[i].msrp_ready_live = false;
      stream->connected_listeners[i].asking_failed = false;
      stream->connected_listeners[i].asking_failed_since_us = 0;
    }
    avbinfo("Stream out %u: reservation grows, moved to stream "
            "%02x%02x%02x%02x%02x%02x%02x%02x",
            index, next[0], next[1], next[2], next[3], next[4], next[5],
            next[6], next[7]);
    /* The new ID takes its generation's own address, declared once MAAP
     * has it (mrp.c, maap_generate_addr); ACMP reports it meanwhile. */
    avb_maap_restart(state, index, true);
    memcpy(stream->stream_dest_addr, state->maap[index].acquired_addr,
           ETH_ADDR_LEN);
    /* Kept across a reboot: back on the old ID, the grown stream would
     * meet the old ID's smaller reservation a bridge still holds. */
    avb_persist_append_output_stream(state, index);
    return true;
  }
  avbinfo("Stream out %u: reservation grows, no stream ID free yet; "
          "keeping this one",
          index);
  return false;
}

/* At start: each output stream takes the stream ID generation it last
 * saved, so a stream that grew comes back on the ID of its grown
 * reservation, not on one a bridge may still hold a smaller TSpec for. */
static void avb_output_streams_restore_id_gen(avb_state_s *state) {
  for (uint16_t i = 0; i < state->num_output_streams; i++) {
    if (i >= AVB_PERSIST_MAX_OUTPUT_STREAMS || !s_output_gen_journaled[i])
      continue;
    avb_talker_stream_s *stream = &state->output_streams[i];
    uint8_t gen = (uint8_t)((s_output_gen_journaled[i] - 1) %
                            AVB_STREAM_ID_GENERATIONS);
    stream->stream_id_gen = gen;
    stream_id_set_generation(stream->stream_id, gen);
    if (gen != 0) {
      avbinfo("Stream out %u: stream ID generation %u as last saved", i, gen);
      /* MAAP started on generation 0's address before the load. */
      if (state->config.talker)
        avb_maap_restart(state, i, false);
    }
  }
}
#endif

/* Declare (or keep declaring) an output stream's Talker Advertise. */
static void avb_declare_output_stream(avb_state_s *state, uint16_t index,
                                      int except_listener) {
  avb_talker_stream_s *stream = &state->output_streams[index];
  const eth_addr_t *dest_addr = avb_declared_dest_addr(state, stream);
  uint16_t max_frame_size = avb_compute_tspec_max_frame_size(state, index);
  uint16_t max_interval_frames =
      avb_compute_tspec_max_interval_frames(state, index);
#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE) &&                                    \
    defined(CONFIG_ESP_AVB_TALKER_NEW_STREAM_ID_ON_GROW)
  if (!state->avb_lite &&
      mrp_talker_advertise_change_waits(
          state, 0, &stream->stream_id, dest_addr, stream->vlan_id,
          max_frame_size, max_interval_frames,
          stream->stream_info_flags.class_b))
    avb_output_stream_renew_id(state, index, except_listener);
  if (state->maap[index].hold_declaration)
    return; /* its new ID's address is still being probed */
#else
  (void)except_listener;
#endif
  mrp_declare_talker_advertise(state, 0, &stream->stream_id, dest_addr,
                               stream->vlan_id, max_frame_size,
                               max_interval_frames,
                               stream->stream_info_flags.class_b);
  mrp_set_talker_latency(state, 0, &stream->stream_id);
}

void avb_output_stream_declare_now(avb_state_s *state, uint16_t index,
                                   int except_listener) {
  static const uint8_t zero_mac[ETH_ADDR_LEN] = {0};
  if (!state->config.talker || index >= state->num_output_streams)
    return;
  /* As in the periodic loop: no declaration before MAAP has an address. */
  if (!state->avb_lite &&
      memcmp(state->output_streams[index].stream_dest_addr, zero_mac,
             ETH_ADDR_LEN) == 0)
    return;
  avb_declare_output_stream(state, index, except_listener);
}

#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
/* A bridge has no output streams of its own. */
/* AVB Lite unicast transport (profiles/avb_lite.md §6, "Stream transport
 * addressing"): publish each output stream's active unicast DAs into
 * its tx_da[] seqlock mailbox for the TX paths. Listeners are served in
 * the order they first asked for the stream, up to the fan-out limit.
 * Beyond it the stream escalates to its multicast (MAAP) address only
 * where escalation is allowed (SET_LITE_CONFIG, off by default): the
 * declaration shows the multicast address first and the frames move
 * JoinTime later; going back, the frames move first and the zero
 * address is declared after. Committed egress stays within 75% of the
 * link, each unicast copy counted: copies are admitted across all
 * streams in the order their listeners first asked, and an admitted
 * copy keeps its place. A listener the talker cannot serve gets a
 * unicast Talker Failed, failure code 2 beyond the fan-out limit with
 * escalation off, 1 past the egress budget (§6 items 5 and 10).
 * Published count 0 means multicast, which the TX paths resolve to
 * their template DA. On a Wi-Fi egress port group addressing cannot
 * carry even one Class B stream, so escalation never applies there.
 * Called every main loop tick; publishes (and logs) only on change. */
/* Per-listener idle limit for AVB Lite: 16 s, the CVU registration
 * age-out in mrp.c. */
#define AVB_LITE_LISTENER_IDLE_US (16 * 1000 * 1000)
/* JoinTime: escalated frames follow the multicast declaration by this. */
#define AVB_LITE_JOIN_TIME_US (200 * 1000)
/* A listener whose refusal was just withdrawn keeps its place in line
 * this long while its Ready declaration arrives. */
#define AVB_LITE_SLOT_HOLD_US (3 * 1000 * 1000)
/* Stream starts are retried no more often than this. */
#define AVB_LITE_START_RETRY_US (1000 * 1000)

typedef __typeof__(((avb_talker_stream_s *)0)->connected_listeners[0])
    avb_lite_listener_row_t;

/* Per-stream working set of one transport pass. */
typedef struct {
  bool lite;
  int candidates;
  int ready_candidates;
  int order[AVB_MAX_NUM_CONNECTED_LISTENERS];
  bool escalation_allowed;
  uint64_t copy_bps;
  bool declaration_changed;
} avb_lite_plan_s;

/* Age out silent listeners, order the ones asking for the stream and
 * run the escalation sequence. */
static void avb_lite_plan_stream(avb_state_s *state, uint16_t index,
                                 int64_t now, uint32_t *order_seq,
                                 avb_lite_plan_s *plan) {
  avb_talker_stream_s *s = &state->output_streams[index];
  uint16_t count = octets_to_uint(s->connection_count, 2);
  if (count > AVB_MAX_NUM_CONNECTED_LISTENERS)
    count = AVB_MAX_NUM_CONNECTED_LISTENERS;
  /* Age out listeners that stopped refreshing. The MRP listener
   * registrar is shared per stream_id, so with several listeners on one
   * stream the survivors keep it alive forever, a vanished listener is
   * only detectable per-row, and its unicast copy would otherwise flood
   * as unknown-unicast indefinitely. Reverse walk: removal compacts the
   * tail. */
  for (int j = (int)count - 1; j >= 0; j--) {
    int64_t seen = s->connected_listeners[j].last_seen_us;
    if (seen == 0) { /* legacy/ACMP-only row: arm the clock */
      s->connected_listeners[j].last_seen_us = now;
      continue;
    }
    if (now - seen > AVB_LITE_LISTENER_IDLE_US) {
      avbwarn("Stream out %d: listener %02x:%02x:%02x:%02x:%02x:%02x aged out "
              "(idle > %ds)",
              index, s->connected_listeners[j].mac_addr[0],
              s->connected_listeners[j].mac_addr[1],
              s->connected_listeners[j].mac_addr[2],
              s->connected_listeners[j].mac_addr[3],
              s->connected_listeners[j].mac_addr[4],
              s->connected_listeners[j].mac_addr[5],
              (int)(AVB_LITE_LISTENER_IDLE_US / 1000000));
      avb_remove_talker_listener_by_index(s, j);
    }
  }
  count = octets_to_uint(s->connection_count, 2);
  if (count > AVB_MAX_NUM_CONNECTED_LISTENERS)
    count = AVB_MAX_NUM_CONNECTED_LISTENERS;

  /* Candidates: listeners asking for the stream (ready, refused, or
   * holding their place after a refusal was withdrawn), in the order
   * they first asked. ACMP-created rows carry no MAC until the
   * listener's CVU declaration merges it; they can't receive a unicast
   * copy and take no place. */
  static const uint8_t zero_mac[ETH_ADDR_LEN] = {0};
  plan->lite = true;
  plan->candidates = 0;
  plan->ready_candidates = 0;
  for (int j = 0; j < count; j++) {
    avb_lite_listener_row_t *row = &s->connected_listeners[j];
    bool ready = row->msrp_ready || row->acmp_connected;
    bool holding = row->lite_hold_until_us != 0 && now < row->lite_hold_until_us;
    if (memcmp(row->mac_addr, zero_mac, ETH_ADDR_LEN) == 0 ||
        !(ready || row->lite_refused || holding)) {
      row->lite_order = 0;
      row->lite_refused = false;
      row->lite_admitted = false;
      row->lite_hold_until_us = 0;
      continue;
    }
    if (row->lite_order == 0)
      row->lite_order = ++*order_seq;
    int pos = plan->candidates++;
    while (pos > 0 && s->connected_listeners[plan->order[pos - 1]].lite_order >
                          row->lite_order) {
      plan->order[pos] = plan->order[pos - 1];
      pos--;
    }
    plan->order[pos] = j;
    if (ready)
      plan->ready_candidates++;
  }

  plan->escalation_allowed =
      (state->lite_config_flags & LITE_CONFIG_FLAG_ESCALATION_ALLOWED) &&
      state->port[0].medium != avb_port_medium_wifi_ftm &&
      memcmp(s->stream_dest_addr, zero_mac, ETH_ADDR_LEN) != 0;
  bool want_multicast = plan->escalation_allowed &&
                        plan->ready_candidates > CONFIG_ESP_AVB_LITE_UNICAST_FANOUT;
  plan->declaration_changed = false;
  if (want_multicast && !s->lite_declared_multicast) {
    s->lite_declared_multicast = true;
    s->lite_multicast_tx_at_us = now + AVB_LITE_JOIN_TIME_US;
    plan->declaration_changed = true;
  } else if (!want_multicast && s->lite_declared_multicast) {
    /* Frames return to unicast in this pass, the zero address is
     * declared after they are published. */
    s->lite_declared_multicast = false;
    s->lite_tx_multicast = false;
    plan->declaration_changed = true;
  }
  if (s->lite_declared_multicast && !s->lite_tx_multicast &&
      now >= s->lite_multicast_tx_at_us)
    s->lite_tx_multicast = true;

  /* One kind of copy at a time holds a place in the budget. */
  if (s->lite_tx_multicast) {
    for (int k = 0; k < plan->candidates; k++)
      s->connected_listeners[plan->order[k]].lite_admitted = false;
  } else {
    s->lite_multicast_admitted = false;
    for (int k = CONFIG_ESP_AVB_LITE_UNICAST_FANOUT; k < plan->candidates; k++)
      s->connected_listeners[plan->order[k]].lite_admitted = false;
  }
  plan->copy_bps = avb_stream_out_copy_bps(state, index);
}

/* Order of the earliest candidate of a stream, which a multicast copy
 * is admitted by. */
static uint32_t avb_lite_plan_first_order(avb_talker_stream_s *s,
                                          const avb_lite_plan_s *plan) {
  return plan->candidates > 0 ? s->connected_listeners[plan->order[0]].lite_order
                              : UINT32_MAX;
}

/* Share out the egress budget: copies already admitted keep their
 * place unless the budget shrank (link speed or format change), then
 * the newest go first; waiting copies are admitted in the order their
 * listeners first asked. */
static void avb_lite_admit_copies(avb_state_s *state, avb_lite_plan_s *plans) {
  uint64_t budget_bps =
      (uint64_t)state->port[0].link_speed_mbps * 1000000u * 3u / 4u;
  uint64_t committed_bps = 0;
  for (int i = 0; i < state->num_output_streams; i++) {
    if (!plans[i].lite)
      continue;
    avb_talker_stream_s *s = &state->output_streams[i];
    if (s->lite_tx_multicast) {
      if (s->lite_multicast_admitted)
        committed_bps += plans[i].copy_bps;
      continue;
    }
    for (int k = 0; k < plans[i].candidates && k < CONFIG_ESP_AVB_LITE_UNICAST_FANOUT; k++) {
      if (s->connected_listeners[plans[i].order[k]].lite_admitted)
        committed_bps += plans[i].copy_bps;
    }
  }
  /* Over budget: release the most recently admitted copies. */
  while (committed_bps > budget_bps) {
    uint32_t newest = 0;
    int newest_stream = -1, newest_row = -1;
    for (int i = 0; i < state->num_output_streams; i++) {
      if (!plans[i].lite)
        continue;
      avb_talker_stream_s *s = &state->output_streams[i];
      if (s->lite_tx_multicast) {
        uint32_t order = avb_lite_plan_first_order(s, &plans[i]);
        if (s->lite_multicast_admitted && order != UINT32_MAX && order >= newest) {
          newest = order;
          newest_stream = i;
          newest_row = -1;
        }
        continue;
      }
      for (int k = 0; k < plans[i].candidates && k < CONFIG_ESP_AVB_LITE_UNICAST_FANOUT; k++) {
        avb_lite_listener_row_t *row = &s->connected_listeners[plans[i].order[k]];
        if (row->lite_admitted && row->lite_order >= newest) {
          newest = row->lite_order;
          newest_stream = i;
          newest_row = plans[i].order[k];
        }
      }
    }
    if (newest_stream < 0)
      break;
    avb_talker_stream_s *s = &state->output_streams[newest_stream];
    if (newest_row < 0)
      s->lite_multicast_admitted = false;
    else
      s->connected_listeners[newest_row].lite_admitted = false;
    committed_bps -= plans[newest_stream].copy_bps;
  }
  /* Admit waiting copies, earliest listener first. */
  for (;;) {
    uint32_t earliest = UINT32_MAX;
    int earliest_stream = -1, earliest_row = -1;
    for (int i = 0; i < state->num_output_streams; i++) {
      if (!plans[i].lite)
        continue;
      avb_talker_stream_s *s = &state->output_streams[i];
      if (s->lite_tx_multicast) {
        uint32_t order = avb_lite_plan_first_order(s, &plans[i]);
        if (!s->lite_multicast_admitted && plans[i].ready_candidates > 0 &&
            order < earliest && committed_bps + plans[i].copy_bps <= budget_bps) {
          earliest = order;
          earliest_stream = i;
          earliest_row = -1;
        }
        continue;
      }
      for (int k = 0; k < plans[i].candidates && k < CONFIG_ESP_AVB_LITE_UNICAST_FANOUT; k++) {
        avb_lite_listener_row_t *row = &s->connected_listeners[plans[i].order[k]];
        if (!row->lite_admitted && row->lite_order < earliest &&
            committed_bps + plans[i].copy_bps <= budget_bps) {
          earliest = row->lite_order;
          earliest_stream = i;
          earliest_row = plans[i].order[k];
        }
      }
    }
    if (earliest_stream < 0)
      break;
    avb_talker_stream_s *s = &state->output_streams[earliest_stream];
    if (earliest_row < 0)
      s->lite_multicast_admitted = true;
    else
      s->connected_listeners[earliest_row].lite_admitted = true;
    committed_bps += plans[earliest_stream].copy_bps;
  }
}

static void avb_lite_publish_tx_addrs(avb_talker_stream_s *s,
                                      const eth_addr_t *das, int n) {
  s->tx_da_seq++; /* odd: write in progress */
  __sync_synchronize();
  memcpy(s->tx_da, das, (size_t)n * sizeof(eth_addr_t));
  s->tx_da_count = (uint8_t)n;
  __sync_synchronize();
  s->tx_da_seq++; /* even: stable */
}

void avb_lite_update_stream_tx_addrs(avb_state_s *state) {
  if (!state->config.talker)
    return;
  static uint32_t s_lite_order_seq;
  int64_t now = esp_timer_get_time();
  avb_lite_plan_s plans[AVB_MAX_NUM_OUTPUT_STREAMS];
  memset(plans, 0, sizeof(plans));
  bool wifi_port = false;
#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
  wifi_port = state->port[0].medium == avb_port_medium_wifi_ftm ||
              avb_net_failover_wifi();
#endif
  if (state->avb_lite && !wifi_port) {
    for (int i = 0; i < state->num_output_streams; i++)
      avb_lite_plan_stream(state, i, now, &s_lite_order_seq, &plans[i]);
    avb_lite_admit_copies(state, plans);
  }

  for (int i = 0; i < state->num_output_streams; i++) {
    avb_talker_stream_s *s = &state->output_streams[i];
    eth_addr_t das[CONFIG_ESP_AVB_LITE_UNICAST_FANOUT];
    int n = 0;
    bool publish = true;
#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
    /* A fail-back handover still goes out through the station. */
    if (wifi_port || s->failover_handover) {
      /* AVB Wireless profile 3.3: a wireless talker advertises its
       * MAAP destination in SRP/ATDECC but transmits stream frames
       * individually addressed to the BSSID, the AVB Wireless bridge
       * restores the advertised destination on wired egress keyed by
       * stream_id. Group addressed uplink is driver-throttled to a few
       * hundred pps, an order of magnitude under one Class B stream.
       * Not associated yet: n stays 0 and the TX paths fall back to
       * the template DA, nothing reaches the air until association
       * anyway. */
      /* Cache the last-known BSSID rather than trusting each poll:
       * esp_wifi_sta_get_ap_info fails transiently under RX load and a
       * per-tick fail would flap the published DA between BSSID and
       * multicast. A stale BSSID is harmless, when truly disassociated
       * nothing reaches the air anyway. */
      static eth_addr_t s_bssid;
      static bool s_bssid_known;
      /* Polled once a second, every 10 s while it fails with a BSSID
       * already known: unassociated, each poll logs the driver's
       * "Haven't to connect to a suitable AP now!", which every tick
       * made about 200 lines a second. */
      static int64_t s_bssid_next_poll_us;
      int64_t poll_now_us = esp_timer_get_time();
      if (poll_now_us >= s_bssid_next_poll_us) {
        wifi_ap_record_t ap;
        bool polled = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
        if (polled) {
          memcpy(s_bssid, ap.bssid, ETH_ADDR_LEN);
          s_bssid_known = true;
        }
        s_bssid_next_poll_us =
            poll_now_us + (polled || !s_bssid_known ? 1000000 : 10000000);
      }
      if (s_bssid_known) {
        memcpy(&das[0], s_bssid, ETH_ADDR_LEN);
        /* Carrier DA: BSSID with the locally-administered bit set.
         * Any individual DA gets the unicast air treatment (RA is the
         * BSSID for every uplink frame per 802.11 addressing, the
         * driver's group-frame throttle keys on the MSDU DA), but a
         * frame whose MSDU DA equals the AP's own MAC is consumed
         * inside the esp_hosted radio processor and never crosses to
         * the bridge host. Flipping the U/L bit yields a deterministic
         * locally administered unicast address the radio forwards as
         * unknown DA, the bridge restores the advertised destination
         * by stream_id regardless of the carrier value. */
        das[0][0] |= 0x02;
        n = 1;
      }
    } else
#endif
    if (plans[i].lite) {
      avb_lite_plan_s *plan = &plans[i];
      eth_addr_t refused[AVB_MAX_NUM_CONNECTED_LISTENERS];
      uint8_t refusal_codes[AVB_MAX_NUM_CONNECTED_LISTENERS];
      int refused_count = 0;
      bool serving = false;
      for (int k = 0; k < plan->candidates; k++) {
        avb_lite_listener_row_t *row = &s->connected_listeners[plan->order[k]];
        bool ready = row->msrp_ready || row->acmp_connected;
        uint8_t code = no_failure;
        if (s->lite_tx_multicast) {
          if (!s->lite_multicast_admitted)
            code = insufficient_bandwidth;
        } else if (k >= CONFIG_ESP_AVB_LITE_UNICAST_FANOUT) {
          if (!plan->escalation_allowed)
            code = insufficient_bridge_resources;
        } else if (!row->lite_admitted) {
          code = insufficient_bandwidth;
        }
        if (code != no_failure) {
          row->lite_refused = true;
          row->lite_hold_until_us = 0;
          memcpy(&refused[refused_count], row->mac_addr, ETH_ADDR_LEN);
          refusal_codes[refused_count++] = code;
          continue;
        }
        if (row->lite_refused)
          row->lite_hold_until_us = now + AVB_LITE_SLOT_HOLD_US;
        row->lite_refused = false;
        /* Beyond the fan-out limit a listener waits for the escalation
         * to move the frames. */
        if (!s->lite_tx_multicast && k < CONFIG_ESP_AVB_LITE_UNICAST_FANOUT &&
            ready)
          memcpy(&das[n++], row->mac_addr, ETH_ADDR_LEN);
      }
      if (s->lite_tx_multicast)
        serving = s->lite_multicast_admitted && plan->ready_candidates > 0;
      else
        serving = n > 0;
      mrp_lite_sync_refusals(state, &s->stream_id, refused, refusal_codes,
                             refused_count, avb_declared_dest_addr(state, s),
                             s->vlan_id,
                             avb_compute_tspec_max_frame_size(state, i),
                             avb_compute_tspec_max_interval_frames(state, i),
                             s->stream_info_flags.class_b);
      if (!serving && s->streaming) {
        avb_stop_stream_out(state, i);
      } else if (serving && !s->streaming && now >= s->lite_start_retry_us) {
        s->lite_start_retry_us = now + AVB_LITE_START_RETRY_US;
        /* Published before the task starts, so its first frame already
         * goes to the listeners. */
        avb_lite_publish_tx_addrs(s, das, s->lite_tx_multicast ? 0 : n);
        avb_start_stream_out(state, i);
      }
      if (s->lite_tx_multicast)
        n = 0;
      /* A unicast stream that serves nobody is stopped, keep its last
       * addresses so frames still in flight never go multicast. */
      else if (n == 0)
        publish = false;
    }
    if (publish &&
        (n != s->tx_da_count ||
         (n != 0 && memcmp(das, s->tx_da, (size_t)n * sizeof(eth_addr_t)) != 0))) {
      avb_lite_publish_tx_addrs(s, das, n);
      if (n > 0) {
        avbinfo("Stream out %d transport: unicast x%d "
                "(%02x:%02x:%02x:%02x:%02x:%02x%s)",
                i, n, das[0][0], das[0][1], das[0][2], das[0][3], das[0][4],
                das[0][5], n > 1 ? ", ..." : "");
      } else {
        avbinfo("Stream out %d transport: multicast%s", i,
                s->lite_tx_multicast ? " (escalated)" : "");
      }
    }
    /* The zero address is declared only once frames are unicast again;
     * the multicast address is declared before frames move to it. */
    if (plans[i].declaration_changed) {
      avbinfo("Stream out %d declares %s", i,
              s->lite_declared_multicast ? "its multicast address (escalating)"
                                         : "unicast (zero address)");
      avb_declare_output_stream(state, i, -1);
    }
  }
}
#endif

/* Initialize AVB state and create L2TAP FDs */
static int avb_initialize_state(avb_state_s *state, avb_config_s *config) {
  // Copy config to state
  memcpy(&state->config, config, sizeof(avb_config_s));

  /* Seed port[0] from the config; per-port runtime state lives in
   * state->port[0] and is populated by avb_net_init. */
  state->port[0].enabled = true;
#if defined(CONFIG_ESP_AVB_PORT0_MEDIUM_WIFI_FTM)
  state->port[0].medium = avb_port_medium_wifi_ftm;
#else
  state->port[0].medium = avb_port_medium_eth_hwts;
#endif
#if defined(CONFIG_ESP_AVB_PORT0_HOST_IF_EMAC)
  state->port[0].host_if = avb_port_host_if_emac;
#elif defined(CONFIG_ESP_AVB_PORT0_HOST_IF_AHB)
  state->port[0].host_if = avb_port_host_if_ahb;
#elif defined(CONFIG_ESP_AVB_PORT0_HOST_IF_SDIO)
  state->port[0].host_if = avb_port_host_if_sdio;
#elif defined(CONFIG_ESP_AVB_PORT0_HOST_IF_SPI)
  state->port[0].host_if = avb_port_host_if_spi;
#elif defined(CONFIG_ESP_AVB_PORT0_HOST_IF_USB)
  state->port[0].host_if = avb_port_host_if_usb;
#else
  state->port[0].host_if = avb_port_host_if_other;
#endif
#if defined(CONFIG_ESP_AVB_PORT0_TYPE_FAILOVER)
  state->port[0].type = avb_port_type_failover;
#elif defined(CONFIG_ESP_AVB_PORT0_TYPE_BRIDGED)
  state->port[0].type = avb_port_type_bridged;
#else
  state->port[0].type = avb_port_type_primary;
#endif
#if defined(CONFIG_ESP_AVB_PORT0_WIFI_MODE_AP)
  state->port[0].wifi_mode = avb_port_wifi_mode_ap;
#elif defined(CONFIG_ESP_AVB_PORT0_WIFI_MODE_STA)
  state->port[0].wifi_mode = avb_port_wifi_mode_sta;
  /* A station's formats stop at its channel limit, see the Kconfig. */
  if (state->config.channels_per_stream > CONFIG_ESP_AVB_STATION_CHANNELS_PER_STREAM)
    state->config.channels_per_stream = CONFIG_ESP_AVB_STATION_CHANNELS_PER_STREAM;
#else
  state->port[0].wifi_mode = avb_port_wifi_mode_none;
#endif
#ifdef CONFIG_ESP_AVB_PORT0_LINK_SPEED_MBPS
  state->port[0].link_speed_mbps = CONFIG_ESP_AVB_PORT0_LINK_SPEED_MBPS;
#endif
#if defined(CONFIG_ESP_AVB_PORT0_TIME_SOURCE_BEACON_IE_WIFI)
  state->port[0].time_source = avb_port_time_source_beacon_ie_wifi;
#elif defined(CONFIG_ESP_AVB_PORT0_TIME_SOURCE_FTM_ONLY)
  state->port[0].time_source = avb_port_time_source_ftm_only;
#else
  state->port[0].time_source = avb_port_time_source_gptp_wired;
#endif
  if (config->eth_interface) {
    strncpy(state->port[0].eth_interface, config->eth_interface,
            sizeof(state->port[0].eth_interface) - 1);
    state->port[0].eth_interface[sizeof(state->port[0].eth_interface) - 1] = '\0';
  }
  /* asCapable defaults to true on the wired path because the gPTP
   * daemon owns that determination; placeholder until per-port
   * asCapable machinery lands. */
  state->port[0].as_capable = true;
  state->port[0].neighbor_gptp_capable = true;

#if CONFIG_ESP_AVB_NUM_PORTS > 1
  /* Port 1 — second medium for the bridge role. Configuration mirrors
   * port[0] but driven by CONFIG_ESP_AVB_PORT1_*. Runtime state
   * (internal_mac_addr, l2if[], last_transmitted_*) is populated by
   * avb_net_init's per-port loop. */
  state->port[1].enabled = true;
#if defined(CONFIG_ESP_AVB_PORT1_MEDIUM_WIFI_FTM)
  state->port[1].medium = avb_port_medium_wifi_ftm;
#else
  state->port[1].medium = avb_port_medium_eth_hwts;
#endif
#if defined(CONFIG_ESP_AVB_PORT1_HOST_IF_EMAC)
  state->port[1].host_if = avb_port_host_if_emac;
#elif defined(CONFIG_ESP_AVB_PORT1_HOST_IF_AHB)
  state->port[1].host_if = avb_port_host_if_ahb;
#elif defined(CONFIG_ESP_AVB_PORT1_HOST_IF_SDIO)
  state->port[1].host_if = avb_port_host_if_sdio;
#elif defined(CONFIG_ESP_AVB_PORT1_HOST_IF_SPI)
  state->port[1].host_if = avb_port_host_if_spi;
#elif defined(CONFIG_ESP_AVB_PORT1_HOST_IF_USB)
  state->port[1].host_if = avb_port_host_if_usb;
#else
  state->port[1].host_if = avb_port_host_if_other;
#endif
#if defined(CONFIG_ESP_AVB_PORT1_TYPE_FAILOVER)
  state->port[1].type = avb_port_type_failover;
#elif defined(CONFIG_ESP_AVB_PORT1_TYPE_BRIDGED)
  state->port[1].type = avb_port_type_bridged;
#else
  state->port[1].type = avb_port_type_primary;
#endif
#if defined(CONFIG_ESP_AVB_PORT1_WIFI_MODE_AP)
  state->port[1].wifi_mode = avb_port_wifi_mode_ap;
#elif defined(CONFIG_ESP_AVB_PORT1_WIFI_MODE_STA)
  state->port[1].wifi_mode = avb_port_wifi_mode_sta;
#else
  state->port[1].wifi_mode = avb_port_wifi_mode_none;
#endif
#ifdef CONFIG_ESP_AVB_PORT1_LINK_SPEED_MBPS
  state->port[1].link_speed_mbps = CONFIG_ESP_AVB_PORT1_LINK_SPEED_MBPS;
#endif
#if defined(CONFIG_ESP_AVB_PORT1_TIME_SOURCE_BEACON_IE_WIFI)
  state->port[1].time_source = avb_port_time_source_beacon_ie_wifi;
#elif defined(CONFIG_ESP_AVB_PORT1_TIME_SOURCE_FTM_ONLY)
  state->port[1].time_source = avb_port_time_source_ftm_only;
#else
  state->port[1].time_source = avb_port_time_source_gptp_wired;
#endif
  /* The if_key for the Wi-Fi AP netif, as the bridge application gave
   * it to esp_netif_create_wifi(WIFI_IF_AP, ...). */
  if (config->wifi_interface) {
    strncpy(state->port[1].eth_interface, config->wifi_interface,
            sizeof(state->port[1].eth_interface) - 1);
    state->port[1].eth_interface
        [sizeof(state->port[1].eth_interface) - 1] = '\0';
  }
  /* Wi-Fi port asCapable / neighbor_gptp_capable will be updated by
   * the per-port asCapable logic (clause 12.4); default false until
   * the wireless endpoint negotiates. */
  state->port[1].as_capable = false;
  state->port[1].neighbor_gptp_capable = false;
#endif /* CONFIG_ESP_AVB_NUM_PORTS > 1 */

  /* Initialize per-port MRP timer state (JoinTimer disarmed,
   * LeaveAllTimer and PeriodicTimer armed). */
  for (int p = 0; p < CONFIG_ESP_AVB_NUM_PORTS; p++) {
    mrp_port_init(state, p);
  }

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  /* Initialize per-port SRP admission caps (75 % of link rate per SR
   * class). Must run after state->port[*].link_speed_mbps is set
   * above; otherwise cap_bps stays 0 and every MAP propagation that
   * goes through the admission branch (i.e. not is_failed and not
   * Class A → Wi-Fi) returns -ENOSPC and the bridge emits
   * TalkerFailed for every well-formed Talker Advertise. */
  avb_srp_admission_init(state);
  avb_refresh_link_speed(state);
  /* Mirror the Class-A-over-Wi-Fi opt-in onto the L2 forwarder so
   * the MAP layer and the data plane stay aligned. Off by default;
   * see avb_config_s comment. */
#ifdef CONFIG_ESP_AVB_WIFI_DELIVERABLE_FRAMES
  /* AVB Wireless §5.2: CLASS_A_ALLOWED takes effect only where the access
   * point delivers at least 12000 frames a second. */
  if (state->config.allow_class_a_over_wifi &&
      CONFIG_ESP_AVB_WIFI_DELIVERABLE_FRAMES < 12000) {
    avbwarn("Class A over Wi-Fi needs 12000 deliverable frames a second, "
            "this bridge delivers %d: not allowed",
            CONFIG_ESP_AVB_WIFI_DELIVERABLE_FRAMES);
    state->config.allow_class_a_over_wifi = false;
  }
#endif
  avb_bridge_set_allow_class_a_over_wifi(state->config.allow_class_a_over_wifi);
  /* Override IDF's netstack-buf callbacks with a chained pair so the
   * Wi-Fi-egress hot path can hand the EMAC RX buffer over by
   * reference (saves the IDF-internal memcpy). lwIP's pbuf path is
   * preserved by chaining through on non-tagged netstack_buf. */
  avb_bridge_install_zero_copy_tx();
#endif

#if defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
  /* Bridge has no codec / talker / listener. Skip the entire codec
   * caps + sample-rate / bits-per-sample intersection block. */
  const avb_codec_caps_s *codec_caps = NULL;
  (void)codec_caps;
#else
  const avb_codec_caps_s *codec_caps = avb_codec_get_caps(state->config.codec_type);
  if (!codec_caps) {
    avberr("Unsupported codec type: %d", state->config.codec_type);
    return ERROR;
  }
  avb_sample_rates_s allowed_sample_rates = {0};
  allowed_sample_rates.num_rates = state->config.num_allowed_sample_rates;
  memcpy(allowed_sample_rates.sample_rates, state->config.allowed_sample_rates,
         sizeof(allowed_sample_rates.sample_rates));
  avb_bit_rates_s allowed_bits_per_sample = {0};
  allowed_bits_per_sample.num_rates =
      state->config.num_allowed_bits_per_sample;
  memcpy(allowed_bits_per_sample.bit_rates,
         state->config.allowed_bits_per_sample,
         sizeof(allowed_bits_per_sample.bit_rates));
  avb_sample_rates_s codec_sample_rates = {0};
  avb_codec_plan_sample_rates(codec_caps, &codec_sample_rates);
  avb_intersect_sample_rates(&state->supported_sample_rates,
                             &allowed_sample_rates, &codec_sample_rates);
  avb_intersect_bit_rates(&state->supported_bits_per_sample,
                          &allowed_bits_per_sample,
                          &codec_caps->bit_rates);
  if (state->supported_sample_rates.num_rates == 0 ||
      state->supported_bits_per_sample.num_rates == 0) {
    avberr("Codec capabilities and AVB config filters have empty intersection");
    return ERROR;
  }
  if (!avb_sample_rate_supported(&state->supported_sample_rates,
                                 state->config.default_sample_rate)) {
    avbwarn("Default sample rate %lu not supported by effective caps; using %lu",
            state->config.default_sample_rate,
            state->supported_sample_rates.sample_rates[0]);
    state->config.default_sample_rate = state->supported_sample_rates.sample_rates[0];
  }
  if (!avb_bit_rate_supported(&state->supported_bits_per_sample,
                              state->config.default_bits_per_sample)) {
    avbwarn("Default bits/sample %u not supported by effective caps; using %u",
            state->config.default_bits_per_sample,
            state->supported_bits_per_sample.bit_rates[0]);
    state->config.default_bits_per_sample =
        state->supported_bits_per_sample.bit_rates[0];
  }
  if (state->config.input_channels_usable > codec_caps->max_input_channels ||
      state->config.output_channels_usable > codec_caps->max_output_channels) {
    avberr("Codec channel capability exceeded: config %u in/%u out, caps %u in/%u out",
           state->config.input_channels_usable,
           state->config.output_channels_usable, codec_caps->max_input_channels,
           codec_caps->max_output_channels);
    return ERROR;
  }
#endif /* CONFIG_ESP_AVB_ROLE_BRIDGE */

  // Initialize the low level ethernet interface
  int ret = avb_net_init(state);
  if (ret < 0) {
    avberr("Failed to initialize AVB network interface");
    return ERROR;
  }

  // Set entity id based on MAC address and model id
  memcpy(state->own_entity.summary.entity_id, state->port[0].internal_mac_addr,
         ETH_ADDR_LEN);
  uint64_t model_id = state->config.model_id;
  int_to_octets(&model_id, state->own_entity.summary.model_id, 8);

  /* The video output (Stream Output 2) exists with a registered video
   * source; it streams in Class B. */
  bool video_output = config->talker && AVB_ENTITY_HAS_STREAMS &&
                      avb_cvf_registered();

  // Set entity capabilities
  avb_entity_cap_s entity_caps;
  memset(&entity_caps, 0, sizeof(avb_entity_cap_s));
  entity_caps.gptp_supported = true;
  /* SR class advertised in the entity capabilities. On Wi-Fi-medium
   * ports the bridge's v1 admission policy admits Class B only, so
   * the endpoint advertises Class B and not Class A there. On wired
   * Ethernet we keep the historical Class A advertisement, and Class B
   * too for a video output. */
  if (state->port[0].medium == avb_port_medium_wifi_ftm) {
    entity_caps.class_a = false;
    entity_caps.class_b = true;
  } else {
    entity_caps.class_a = true;
    entity_caps.class_b = video_output;
  }
  entity_caps.aem_supported = true;
  entity_caps.aem_config_index_valid = true;
  /* A maintenance entity has no controls, so no IDENTIFY. */
  entity_caps.aem_identify_control_index_valid = AVB_ENTITY_HAS_STREAMS;
  entity_caps.aem_interface_index_valid = true;
  /* vendor_unique_supported signals the Milan MVU protocol. Only advertise
   * it when Milan-compliant mode is enabled so non-Milan controllers (e.g.
   * macOS native AVDECC) don't run Milan-specific validation against us. */
  entity_caps.vendor_unique_supported =
      state->config.milan_compliant && AVB_ENTITY_HAS_STREAMS;
  entity_caps.address_access_supported = true;
  memcpy(&state->own_entity.summary.entity_capabilities, &entity_caps,
         sizeof(avb_entity_cap_s));

  // Set AVB interface defaults
  memset(&state->avb_interface, 0, sizeof(aem_avb_interface_desc_s));
  /* object_name fields are intentionally left empty unless restored from NVS
   * or set via AECP SET_NAME. Localized fallback strings are provided by the
   * STRINGS descriptors. */
  memcpy(state->avb_interface.mac_address, state->port[0].internal_mac_addr,
         ETH_ADDR_LEN);
  state->avb_interface.flags.gptp_btc_supported = true;
  state->avb_interface.flags.gptp_supported = true;
  state->avb_interface.flags.srp_supported = true;
  state->avb_interface.domain_number = 0; // gPTP domain 0 per 802.1AS
  state->avb_interface.log_sync_interval = (int8_t)-3;
  state->avb_interface.log_announce_interval = 0;
  state->avb_interface.log_pdelay_interval = 0;
  uint16_t port_number = state->config.port_id;
  int_to_octets(&port_number, state->avb_interface.port_number, 2);

  /* Seed AVB_INTERFACE with spec-valid clock fields before the first
   * ptpd_status() snapshot lands (up to PTP_STATUS_UPDATE_INTERVAL_MSEC
   * after init). EUI-64 from port MAC per IEEE 802.1AS §8.5.2.2;
   * priority1/priority2/clockClass/accuracy/variance per IEEE 1588-2008
   * Table 5 for an unsynchronized non-BTC slave clock. */
  const uint8_t *mac = state->port[0].internal_mac_addr;
  state->avb_interface.clock_identity[0] = mac[0];
  state->avb_interface.clock_identity[1] = mac[1];
  state->avb_interface.clock_identity[2] = mac[2];
  state->avb_interface.clock_identity[3] = 0xff;
  state->avb_interface.clock_identity[4] = 0xfe;
  state->avb_interface.clock_identity[5] = mac[3];
  state->avb_interface.clock_identity[6] = mac[4];
  state->avb_interface.clock_identity[7] = mac[5];
  state->avb_interface.priority1 = 255;
  state->avb_interface.clock_class = 248;
  state->avb_interface.clock_accuracy = 0xFE;
  uint16_t default_variance = 0xFFFF;
  int_to_octets(&default_variance,
                state->avb_interface.offset_scaled_log_variance, 2);
  state->avb_interface.priority2 = 255;

  // Set default MSRP mappings (class A and class B).
  //
  // IEEE 802.1Q-2018 §35.2.2.8.2.3 Table 35-7 places both SR Class A
  // and Class B on VLAN 2 by default — class is distinguished by PCP
  // (3 for A, 2 for B), not by VID. Observed AVB networks (MOTU AVB
  // switch and the Mac mini controller) advertise both classes on
  // VLAN 2 accordingly. VIDs remain configurable so projects that
  // segment classes by VLAN can override either independently.
  state->msrp_mappings_count = 2;
  state->msrp_mappings[0].traffic_class = 1;
  state->msrp_mappings[0].priority = CONFIG_ESP_AVB_VLAN_PRIO_CLASS_A;
  uint16_t class_a_vlan = state->config.class_a_vlan_id
                              ? state->config.class_a_vlan_id
                              : CONFIG_ESP_AVB_STREAM_VLAN_ID_CLASS_A;
  uint16_t class_b_vlan = state->config.class_b_vlan_id
                              ? state->config.class_b_vlan_id
                              : CONFIG_ESP_AVB_STREAM_VLAN_ID_CLASS_B;
  int_to_octets(&class_a_vlan, state->msrp_mappings[0].vlan_id, 2);
  state->msrp_mappings[1].traffic_class = 0;
  state->msrp_mappings[1].priority = CONFIG_ESP_AVB_VLAN_PRIO_CLASS_B;
  int_to_octets(&class_b_vlan, state->msrp_mappings[1].vlan_id, 2);

  // Set talker sources and capabilities
  if (config->talker && AVB_ENTITY_HAS_STREAMS) {
    uint16_t talker_sources =
        video_output ? AVB_VIDEO_OUTPUT_INDEX + 1 : AVB_NUM_AUDIO_OUTPUT_STREAMS;
    int_to_octets(&talker_sources,
                  state->own_entity.summary.talker_stream_sources, 2);
    avb_talker_cap_s talker_caps;
    memset(&talker_caps, 0, sizeof(avb_talker_cap_s));
    talker_caps.implemented = true;
    talker_caps.audio_source = 1;
    talker_caps.video_source = video_output ? 1 : 0;
    memcpy(&state->own_entity.summary.talker_capabilities, &talker_caps,
           sizeof(avb_talker_cap_s));
    avbinfo("AVB endpoint configured as TALKER");
  }

  // Set listener sinks and capabilities. When talker is enabled we still
  // expose the CRF media clock input, but talker-only mode exposes only that
  // media-clock input rather than an extra audio sink. Only advertise
  // audio_sink when the application is actually configured as an audio
  // listener; a talker-only endpoint may still be a media_clock_sink for CRF.
  if ((config->listener || config->talker) && AVB_ENTITY_HAS_STREAMS) {
    uint16_t listener_sinks = config->listener ? AVB_MAX_NUM_INPUT_STREAMS : 1;
    int_to_octets(&listener_sinks,
                  state->own_entity.summary.listener_stream_sinks, 2);
    avb_listener_cap_s listener_caps;
    memset(&listener_caps, 0, sizeof(avb_listener_cap_s));
    listener_caps.implemented = true;
    listener_caps.audio_sink = config->listener ? 1 : 0;
    listener_caps.media_clock_sink = 1;
    memcpy(&state->own_entity.summary.listener_capabilities, &listener_caps,
           sizeof(avb_listener_cap_s));
    if (config->listener)
      avbinfo("AVB endpoint configured as LISTENER");
  }

  // Set entity detail info
  uint64_t association_id = state->config.association_id;
  int_to_octets(&association_id, state->own_entity.detail.association_id,
                UNIQUE_ID_LEN);
  if (state->config.entity_name)
    snprintf((char *)state->own_entity.detail.entity_name,
             sizeof(state->own_entity.detail.entity_name), "%s",
             state->config.entity_name);
  {
    /* esp_avb appends its version and the build, the ELF hash prefix
     * the boot log prints, so a controller can tell what a device runs
     * without a serial connection. A long application version gives
     * way to the suffix. */
    char elf_sha[10];
    esp_app_get_elf_sha256(elf_sha, sizeof(elf_sha));
    char suffix[40];
    int suffix_len = snprintf(suffix, sizeof(suffix), "(esp_avb %s - %s)",
                              ESP_AVB_VERSION, elf_sha);
    /* Without an explicit version, the app's own (PROJECT_VER: version.txt,
     * CONFIG_APP_PROJECT_VER or git describe), the one an update carries. */
    const char *app_version = state->config.firmware_version
                                  ? state->config.firmware_version
                                  : esp_app_get_description()->version;
    int room = (int)sizeof(state->own_entity.detail.firmware_version) - 2 -
               suffix_len;
    snprintf((char *)state->own_entity.detail.firmware_version,
             sizeof(state->own_entity.detail.firmware_version), "%.*s%s%s",
             room > 0 ? room : 0, app_version, *app_version ? " " : "",
             suffix);
  }
  avbinfo("Firmware version: %.64s",
          (const char *)state->own_entity.detail.firmware_version);
  if (state->config.group_name)
    snprintf((char *)state->own_entity.detail.group_name,
             sizeof(state->own_entity.detail.group_name), "%s",
             state->config.group_name);
  if (state->config.serial_number)
    snprintf((char *)state->own_entity.detail.serial_number,
             sizeof(state->own_entity.detail.serial_number), "%s",
             state->config.serial_number);
  size_t config_num = AEM_MAX_NUM_CONFIGS;
  int_to_octets(&config_num, state->own_entity.detail.configurations_count, 2);
  size_t config_index = DEFAULT_CONFIG_INDEX;
  int_to_octets(&config_index, state->own_entity.detail.current_configuration,
                2);

  // Build supported stream formats for each direction from the effective
  // sample-rate capabilities (codec caps ∩ config policy).
  state->num_supported_formats_in = avb_build_audio_formats(
      state->supported_formats_in, AEM_MAX_NUM_FORMATS,
      state->supported_sample_rates.sample_rates,
      state->supported_sample_rates.num_rates,
      state->config.channels_per_stream);
  state->num_supported_formats_out = avb_build_audio_formats(
      state->supported_formats_out, AEM_MAX_NUM_FORMATS,
      state->supported_sample_rates.sample_rates,
      state->supported_sample_rates.num_rates,
      state->config.channels_per_stream);
#ifdef CONFIG_ESP_AVB_DEFAULT_FORMAT_AM824
  /* AM824 (IEC 61883-6) default — see the Kconfig help: some listeners
   * (MOTU 8D observed) default their stream inputs to AM824 and decode
   * whatever arrives as such. */
  avtp_stream_format_am824_s format = AVB_DEFAULT_FORMAT_AM824(
      avb_cip_sfc_from_hz(state->config.default_sample_rate),
      state->config.channels_per_stream);
#else
  avtp_stream_format_aaf_pcm_s format = AVB_DEFAULT_FORMAT_AAF(
      24, avb_aaf_rate_from_hz(state->config.default_sample_rate),
      state->config.channels_per_stream, false);
  /* Milan-canonical samples_per_frame for the boot rate (the macro
   * default of 6 only matches at 48 kHz). 10-bit field split 6+4. */
  uint16_t default_spf =
      avb_samples_per_frame_from_hz(state->config.default_sample_rate);
  /* Streams on a Wi-Fi port are Class B (below) and default to Class B's
   * own cadence, half the frames over the hop (AVB Wireless §4). */
  uint16_t class_b_spf =
      avb_class_b_samples_per_frame(state->config.default_sample_rate);
  if (state->port[0].medium == avb_port_medium_wifi_ftm && class_b_spf)
    default_spf = class_b_spf;
  format.samples_per_frame_h = (default_spf >> 4) & 0x3F;
  format.samples_per_frame = default_spf & 0x0F;
#endif

  // setup listener stream flags, and stream info flags, default vlan id and
  // stream format
  avb_listener_stream_flags_s flags = {0};
  // set any flags here
  /* Default streams to SR Class B on Wi-Fi-medium ports — the bridge
   * admission policy on the Wi-Fi egress rejects Class A, so declaring
   * Class A on a Wi-Fi endpoint creates an MSRP TALKER ADVERTISE ↔
   * TALKER_FAILED feedback loop that floods the wireless channel.
   * Wired ports keep the historical Class A default. */
  bool stream_class_b = (state->port[0].medium == avb_port_medium_wifi_ftm);
  aem_stream_info_flags_s info_flags = {.stream_vlan_id_valid = 1,
                                        .stream_format_valid = 1,
                                        .stream_id_valid = 1,
                                        .stream_dest_mac_valid = 1,
                                        .msrp_failure_valid = 1,
                                        .msrp_acc_lat_valid = 1,
                                        .class_b = stream_class_b};

  // Build input streams. With audio listener support enabled, stream 0 is
  // AAF/61883 audio and stream 1 is CRF media clock. In talker-only mode, the
  // sole input stream is CRF media clock at index 0.
  if (state->config.listener || state->config.talker) {
    state->num_input_streams =
        state->config.listener ? AVB_MAX_NUM_INPUT_STREAMS : 1;
    avb_listener_stream_s input_stream = {0};
    memcpy(&input_stream.stream_flags, &flags,
           sizeof(avb_listener_stream_flags_s));
    memcpy(&input_stream.stream_info_flags, &info_flags,
           sizeof(aem_stream_info_flags_s));
    int mapping_index = input_stream.stream_info_flags.class_b ? 1 : 0;
    memcpy(input_stream.vlan_id, state->msrp_mappings[mapping_index].vlan_id,
           2);
    memcpy(&input_stream.stream_format, &format, sizeof(avtp_stream_format_s));
    for (int i = 0; i < state->num_input_streams; i++) {
      memcpy(&state->input_streams[i], &input_stream,
             sizeof(avb_listener_stream_s));
    }
    /* Each cluster channel plays the stream channel of its index until a
     * controller maps it otherwise. */
    for (int i = 0; i < AVB_INPUT_CLUSTER_CHANNELS; i++)
      state->input_map[i] = (uint16_t)i;
    /* CRF input carries the IEEE 1722 CRF media-clock format at the
     * configured sample rate */
    uint16_t crf_index = avb_get_crf_input_index(state);
    uint8_t crf_bytes[8];
    avb_crf_format_for_rate(state->config.default_sample_rate, crf_bytes);
    memset(&state->input_streams[crf_index].stream_format, 0,
           sizeof(avtp_stream_format_s));
    memcpy(&state->input_streams[crf_index].stream_format, crf_bytes,
           sizeof(crf_bytes));
  }

  // Build output streams
  if (state->config.talker) {
    state->num_output_streams =
        video_output ? AVB_VIDEO_OUTPUT_INDEX + 1 : AVB_NUM_AUDIO_OUTPUT_STREAMS;
    avb_talker_stream_s output_stream = {0};

    memcpy(&output_stream.stream_info_flags, &info_flags,
           sizeof(aem_stream_info_flags_s));
    int mapping_index = output_stream.stream_info_flags.class_b ? 1 : 0;
    memcpy(output_stream.vlan_id, state->msrp_mappings[mapping_index].vlan_id,
           2);
    memcpy(&output_stream.stream_format, &format, sizeof(avtp_stream_format_s));
    output_stream.presentation_time_offset_ns =
        state->config.default_presentation_time_offset_ns;
    for (int i = 0; i < state->num_output_streams; i++) {
      memcpy(&state->output_streams[i], &output_stream,
             sizeof(avb_talker_stream_s));
      stream_id_from_mac(&state->port[0].internal_mac_addr,
                         state->output_streams[i].stream_id, i);
      /* Stream dest addr will be set by MAAP after address acquisition */
      memset(&state->output_streams[i].stream_dest_addr, 0, ETH_ADDR_LEN);
    }
    /* CRF output carries the IEEE 1722 CRF media-clock format at the
     * configured sample rate */
    uint16_t crf_out_index = avb_get_crf_output_index(state);
    if (crf_out_index < state->num_output_streams) {
      uint8_t crf_out_bytes[8];
      avb_crf_format_for_rate(state->config.default_sample_rate, crf_out_bytes);
      memset(&state->output_streams[crf_out_index].stream_format, 0,
             sizeof(avtp_stream_format_s));
      memcpy(&state->output_streams[crf_out_index].stream_format, crf_out_bytes,
             sizeof(crf_out_bytes));
    }
    /* The video output: the format of the codec and mode the source
     * starts in, in its class (A unless ESP_AVB_VIDEO_CLASS_A is off),
     * with Class A's max transit time when in Class A. */
    if (video_output) {
      avb_talker_stream_s *video =
          &state->output_streams[AVB_VIDEO_OUTPUT_INDEX];
      avb_cvf_current_format(&video->stream_format);
      video->stream_info_flags.class_b = AVTP_CVF_CLASS_B;
      memcpy(video->vlan_id,
             state->msrp_mappings[AVTP_CVF_CLASS_B ? 1 : 0].vlan_id, 2);
      if (!AVTP_CVF_CLASS_B)
        video->presentation_time_offset_ns = AVTP_CVF_CLASS_A_MAX_TRANSIT_NS;
    }
  }

  // Set logo start and length
#ifdef CONFIG_ESP_AVB_ATDECC
  state->logo_start = (uint8_t *)logo_png_start;
  state->logo_length = logo_png_end - logo_png_start;
#endif

  // Get latest PTP status. Skip on wifi-medium ports where ptpd
  // isn't started — the wifi endpoint syncs via beacon-IE
  // FollowUpInformation, not the on-wire ptpd loop. The ptpd_status
  // call would otherwise crash on s_state==NULL even with its own
  // NULL guard — observed under -O2 the guard branch didn't reliably
  // bypass the s_state-> stores on at least one build.
  if (state->port[0].medium == avb_port_medium_eth_hwts) {
    struct ptpd_status_s ptp_status;
      if (ptpd_status(0, &ptp_status) == 0) {
      state->ptp_status = ptp_status;
      avb_update_avb_lite_from_ptp(state);
    }
  }

  // Initialize MAAP for output stream multicast address acquisition
  if (config->talker) {
    avb_maap_init(state);
  }

  // Set stop to false
  state->stop = false;

  // Set global state
  s_state = state;
  return OK;
}

/* Destroy l2ifs */
static int avb_destroy_state(avb_state_s *state) {

  for (int i = 0; i < AVB_NUM_PROTOCOLS; i++) {
    if (state->port[0].l2if[i] > 0) {
      close(state->port[0].l2if[i]);
      state->port[0].l2if[i] = -1;
    }
  }
  return OK;
}

/* Replace the configured nominal link speed of the wired port with the
 * speed the PHY negotiated. The EMAC on the P4 is 100 Mb/s while the
 * default configuration says 1000, so the reported link_speed and the
 * 75 % admission cap would otherwise be ten times the real link. */
static void avb_refresh_link_speed(avb_state_s *state) {
  if (state->port[0].medium != avb_port_medium_eth_hwts ||
      state->config.eth_handle == NULL)
    return;
  eth_speed_t speed;
  if (esp_eth_ioctl(state->config.eth_handle, ETH_CMD_G_SPEED, &speed) != ESP_OK)
    return;
  uint32_t mbps = speed == ETH_SPEED_1000M ? 1000u
                  : speed == ETH_SPEED_100M ? 100u : 10u;
  if (mbps == state->port[0].link_speed_mbps)
    return;
  avbinfo("port 0 link speed %u Mbps (configured %u)", (unsigned)mbps,
           (unsigned)state->port[0].link_speed_mbps);
  state->port[0].link_speed_mbps = mbps;
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  avb_srp_admission_set_link_speed(0, mbps);
#endif
}

/* Refresh the AVB_INTERFACE / clock_source descriptor sources from
 * the daemon's latest BMCA / selected_source view. Runs on every port
 * medium — esp_ptp populates valid clock state regardless. */
static void avb_update_ptp_status(avb_state_s *state) {
  struct ptpd_status_s ptp_status;
  if (ptpd_status(0, &ptp_status) == 0) {
    memcpy(&state->ptp_status, &ptp_status, sizeof(struct ptpd_status_s));
    /* AVB_INTERFACE gptp_btc_changed: a new grandmaster selected. */
    static const uint8_t zero_btc[8] = {0};
    if (ptp_status.clock_source_selected &&
        memcmp(ptp_status.clock_source_info.btc_id, zero_btc, 8) != 0) {
      if (memcmp(state->iface_last_btc, zero_btc, 8) != 0 &&
          memcmp(state->iface_last_btc, ptp_status.clock_source_info.btc_id,
                 8) != 0)
        state->iface_btc_changed_count++;
      memcpy(state->iface_last_btc, ptp_status.clock_source_info.btc_id, 8);
    }
    avb_update_avb_lite_from_ptp(state);
#ifdef CONFIG_ESP_AVB_ATDECC
    avb_update_avb_interface_from_ptp(state);
#endif
  }
}

/* Derive the listener decl_event for an input stream per IEEE 802.1Qat
 * §35.2.4.4.4 / Milan §5.5. The wire codes are:
 *   1 = AskingFailed — registered but path not yet open (no TALKER_ADVERTISE
 *                      seen, or ACMP CONNECT_TX pending)
 *   2 = Ready        — ACMP path open + talker advertising healthy
 *   3 = ReadyFailed  — talker is TALKER_FAILED upstream (e.g. insufficient
 *                      bandwidth at a bridge hop).
 *
 * Queries the MRP attribute SMs directly via mrp_talker_advertise_active /
 * mrp_talker_failed_active rather than relying on cached flags. The cached
 * approach missed the case where the listener binds a stream whose TALKER
 * Registrar was already IN (no transition fires at bind-time, so a flag
 * driven from transitions stays stuck at false). Querying the SM state on
 * each invocation sidesteps the race. */
msrp_listener_event_t
avb_input_stream_decl_event(const avb_listener_stream_s *s) {
  uint8_t failure_code = 0;
  if (mrp_talker_failed_active(0, &s->stream_id, &failure_code) &&
      failure_code != 0) {
    return msrp_listener_event_ready_failed;
  }
  if (s->connected && mrp_talker_advertise_active(0, &s->stream_id))
    return msrp_listener_event_ready;
  return msrp_listener_event_asking_failed;
}

/* Listener declaration with the AVB Lite rules on top
 * (profiles/avb_lite.md §6 items 6 and 10): a talker's unicast Talker
 * Failed refusing this listener is answered with Asking Failed, and
 * Ready is declared only while the streams this listener is Ready for,
 * each counted by its talker's TSpec, stay within 75% of its link.
 * Lower-numbered inputs keep their place. */
msrp_listener_event_t avb_listener_decl_event(avb_state_s *state,
                                              uint16_t index) {
  static bool s_admission_refused[AVB_MAX_NUM_INPUT_STREAMS];
  avb_listener_stream_s *stream = &state->input_streams[index];
  msrp_listener_event_t decl = avb_input_stream_decl_event(stream);
  if (!state->avb_lite)
    return decl;
  if (decl == msrp_listener_event_ready_failed)
    return msrp_listener_event_asking_failed;
  if (decl != msrp_listener_event_ready)
    return decl;
  uint64_t budget_bps =
      (uint64_t)state->port[0].link_speed_mbps * 1000000u * 3u / 4u;
  uint64_t ready_bps = 0;
  for (uint16_t j = 0; j <= index && j < state->num_input_streams; j++) {
    avb_listener_stream_s *other = &state->input_streams[j];
    if (j != index &&
        avb_listener_decl_event(state, j) != msrp_listener_event_ready)
      continue;
    uint16_t max_frame_size = 0, max_interval_frames = 0;
    if (!mrp_talker_advertise_tspec(0, &other->stream_id, &max_frame_size,
                                    &max_interval_frames))
      continue;
    ready_bps += avb_tspec_copy_bps(max_frame_size,
                                    max_interval_frames ? max_interval_frames
                                                        : 1,
                                    other->stream_info_flags.class_b,
                                    AVB_TSPEC_OVERHEAD_OCTETS);
  }
  bool refused = ready_bps > budget_bps;
  if (index < AVB_MAX_NUM_INPUT_STREAMS &&
      refused != s_admission_refused[index]) {
    s_admission_refused[index] = refused;
    if (refused)
      avbwarn("Stream in %u: %llu bps of Ready streams exceed 75%% of the "
              "link, declaring Asking Failed",
              index, (unsigned long long)ready_bps);
    else
      avbinfo("Stream in %u: back within 75%% of the link", index);
  }
  return refused ? msrp_listener_event_asking_failed : decl;
}

#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
/* True when NVS restored a listener binding that fast-connect (and
 * superfast connect) will act on right after init. */
static bool avb_persist_binding_armed(const avb_state_s *state) {
  static const unique_id_t zero_id = {0};
  for (int i = 0; i < state->num_input_streams; i++) {
    if (memcmp(state->input_streams[i].talker_id, zero_id, UNIQUE_ID_LEN) !=
        0)
      return true;
  }
  return false;
}

/* Boot with a persisted binding: run the codec clock-plan check this
 * long after init instead, once superfast connect has settled. */
#define AVB_CLOCK_PLAN_CHECK_DEFER_US (30LL * 1000000LL)
#endif /* !CONFIG_ESP_AVB_ROLE_BRIDGE */

/* Send periodic messages */
static int avb_periodic_send(avb_state_s *state) {
  struct timespec time_now;
  struct timespec delta;
  clock_gettime(CLOCK_MONOTONIC, &time_now);

  /* Advance per-port MRP timers (JoinTimer / LeaveAllTimer /
   * PeriodicTimer). No-op when no attributes are declared — safe
   * to call before SM-driven origination is wired up. */
  for (int p = 0; p < CONFIG_ESP_AVB_NUM_PORTS; p++) {
    mrp_port_tick(state, p);
  }

  /* Track listener churn into the per-stream unicast DA mailboxes
   * (AVB Lite unicast transport; no-op outside Lite mode). */
#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
  avb_lite_update_stream_tx_addrs(state);
  avb_persist_journal_tick(state);
#endif
  avb_emac_rx_unwedge_tick();

  // PTP snapshot for the stream out PLL is no longer needed here — the
  // stream out task now reads the PTP clock directly on Core 1 with a
  // double-read consistency check instead of projecting a stale snapshot.

#ifdef CONFIG_ESP_AVB_ATDECC
  // Send ADP entity available message when ATDECC control or Milan mode is enabled.
  if (state->config.atdecc_control || state->config.milan_compliant) {
    timespecsub(&time_now, &state->port[0].last_transmitted_adp_entity_avail,
                            &delta);
    if (timespec_to_ms(&delta) > ADP_ENTITY_AVAIL_INTERVAL_MSEC) {
      state->port[0].last_transmitted_adp_entity_avail = time_now;
      avb_send_adp_entity_available(state);
    }
  }
#endif

  /* MVRP VLAN — SM-driven. mrp_declare_vlan seeds the Applicant on
   * first call and keeps it alive on subsequent calls; the SM's
   * JoinTimer + PeriodicTimer drive the actual MRPDU cadence. The
   * timestamp guard rate-limits the declare() calls themselves so
   * we don't thrash the SM.
   *
   * Required for MSRP Listener registrations to be accepted by the
   * switch — declares membership in the SR VLAN. */
  timespecsub(&time_now, &state->port[0].last_transmitted_mvrp_vlan_id,
                          &delta);
  /* AVB Lite has no bridges to register VLANs with. */
  if (timespec_to_ms(&delta) > MVRP_VLAN_ID_INTERVAL_MSEC && !state->avb_lite) {
    state->port[0].last_transmitted_mvrp_vlan_id = time_now;
    /* Declare each SR class's VLAN separately. Class A and Class B
     * may share a VID or use separate ones (see msrp_mappings init);
     * the SM dedups identical declarations, so this is safe either
     * way. */
    for (int m = 0; m < state->msrp_mappings_count; m++) {
      mrp_declare_vlan(state, 0, state->msrp_mappings[m].vlan_id);
    }
  }

  /* MSRP domain — SM-driven. mrp_declare_domain is idempotent on
   * already-active SMs (Join! is a no-op); rate-limiting via the
   * legacy timestamp keeps it tidy. The SM's PeriodicTimer +
   * JoinTimer drive the actual MRPDU cadence.
   *
   * Declare BOTH Class A (sr_class_id=6) and Class B (sr_class_id=5)
   * per §35.2.2.7 Domain Discovery, so SR-aware switches accept
   * Class B TalkerAdvertise from us. With only the Class A Domain
   * announced, MOTU's SRP layer treated incoming Class B advertises
   * as out-of-domain and rewrote priority to 3 (Class A) before
   * forwarding, which made the bridge correctly refuse Class A →
   * Wi-Fi propagation and breaks the streaming path. The class_id
   * values are the IEEE 802.1Q-2018 Table 35-7 defaults. */
  timespecsub(&time_now, &state->port[0].last_transmitted_msrp_domain,
                          &delta);
  if (timespec_to_ms(&delta) > MSRP_DOMAIN_INTERVAL_MSEC) {
    state->port[0].last_transmitted_msrp_domain = time_now;
    mrp_declare_domain(state, 0, /*sr_class_id=*/6,
                       state->msrp_mappings[0].priority,
                       state->msrp_mappings[0].vlan_id);
    if (state->msrp_mappings_count > 1) {
      mrp_declare_domain(state, 0, /*sr_class_id=*/5,
                         state->msrp_mappings[1].priority,
                         state->msrp_mappings[1].vlan_id);
    }
  }

  // Send MSRP talker and AVTP MAAP announce messages
  if (state->config.talker) {
    static const uint8_t zero_mac[ETH_ADDR_LEN] = {0};
    for (int i = 0; i < state->num_output_streams; i++) {
      /* Skip Talker Advertise until MAAP has acquired a dest — sending
       * with Stream DA = 0 makes the switch cache a useless registration
       * that blocks forwarding even after MAAP later updates our state.
       * AVB Lite declares the zero address while the stream goes
       * unicast, so it needs no MAAP address for that. */
      if (!state->avb_lite &&
          memcmp(state->output_streams[i].stream_dest_addr, zero_mac,
                 ETH_ADDR_LEN) == 0)
        continue;
      /* A Class A stream is not offered over a failover to Wi-Fi. */
#if defined(CONFIG_ESP_AVB_ATDECC) && defined(CONFIG_ESP_AVB_WIFI_FAILOVER)
      if (avb_net_failover_wifi())
        avb_failover_recheck_talker(state, i);
#endif
      if (state->output_streams[i].failover_parked && avb_net_failover_wifi())
        continue;
      /* MSRP talker — SM-driven; the SM resolves JoinIn vs JoinMt
       * at TX time. Keep the declaration alive at a steady cadence.
       * Each stream keeps its own time: on a shared one, a connected
       * stream's 500 ms redeclares held an idle stream's 1 s interval
       * off for good, so a CRF output whose MAAP address came after the
       * audio stream's was never declared (9 min on the amp). */
      int interval = (octets_to_uint(state->output_streams[i].connection_count,
                                     2) > 0)
                         ? MSRP_TALKER_CONN_INTERVAL_MSEC
                         : MSRP_TALKER_IDLE_INTERVAL_MSEC;
      timespecsub(&time_now, &state->output_streams[i].last_declared, &delta);
      if (timespec_to_ms(&delta) > interval) {
        state->output_streams[i].last_declared = time_now;
        avb_declare_output_stream(state, i, -1);
      }
    }
    avb_maap_tick(state);
  }

  // Send MSRP listener message
  if (state->config.listener) {
    timespecsub(&time_now, &state->port[0].last_transmitted_msrp_listener,
                            &delta);
    static const uint8_t zero_sid[UNIQUE_ID_LEN] = {0};
    for (int i = 0; i < state->num_input_streams; i++) {
      /* Never declare a Listener attribute with a zero stream_id — a
       * malformed attribute can poison the whole MRPDU at a bridge,
       * deregistering every other attribute we carry in it. */
      if (memcmp(state->input_streams[i].stream_id, zero_sid,
                 UNIQUE_ID_LEN) == 0)
        continue;
      if (state->input_streams[i].connected &&
          timespec_to_ms(&delta) > MSRP_LISTENER_CONN_INTERVAL_MSEC) {
        state->port[0].last_transmitted_msrp_listener = time_now;
        /* SM-driven listener declaration. The decl_event reflects
         * actual ACMP/MSRP state: Ready when path is open and the
         * talker is advertising healthy; ReadyFailed when the talker
         * is FAILED upstream; AskingFailed if we haven't heard the
         * talker's ADVERTISE yet. */
        mrp_declare_listener(state, 0, &state->input_streams[i].stream_id,
                             avb_listener_decl_event(state, i));
      }
    }
  }

  /* MSRP / MVRP LeaveAll driven by per-port LeaveAllTimer (10–15 s
   * wired, 30–60 s Wi-Fi per §10.7.11); Applicants re-declare on rLA. */

#ifdef CONFIG_ESP_AVB_ATDECC
  avb_unsol_tick(state);

  /* Process ACMP/AECP command timeouts. This is especially important for
   * listener DISCONNECT_RX: if the talker does not answer our forwarded
   * DISCONNECT_TX quickly, we must still answer the controller instead of
   * leaving it to time out. */
  avb_process_inflight_timeouts(state);

#if AVB_ENTITY_HAS_STREAMS
  /* Attempt fast-connect for any listener stream with a saved binding
   * that hasn't reconnected yet (self-throttled per-stream). Disabled
   * under CONFIG_ESP_AVB_DISABLE_FAST_CONNECT for class-selection
   * testing — the auto-rebind otherwise masks controller-driven
   * Class B connections within milliseconds. */
  avb_periodic_playout_delay_notify(state);
  /* AVB_INTERFACE link counters: the wired port's carrier. */
  bool link = ptpd_port_link_up(0);
  if (state->iface_link_known && link != state->iface_link_last) {
    if (link)
      state->iface_link_up_count++;
    else
      state->iface_link_down_count++;
  }
  state->iface_link_known = true;
  state->iface_link_last = link;
#ifdef CONFIG_ESP_AVB_WIFI_FAILOVER
  /* Back to wired: withdraw over the station first (avbnet.c). */
  if (avb_net_failover_wired_pending()) {
    avb_failover_leave_wifi(state);
    avb_net_failover_commit_wired();
  }
#endif
  /* A failover switch restarts the streams over the new path. */
  if (avb_net_failover_take_change()) {
    if (state->config.listener)
      avb_failover_restart_listeners(state);
    if (state->config.talker)
      avb_failover_restart_talkers(state);
  }
#ifdef CONFIG_ESP_AVB_WIFI_FAILOVER
  if (state->config.talker)
    avb_failover_check_handovers(state);
#endif
#ifndef CONFIG_ESP_AVB_DISABLE_FAST_CONNECT
  if (state->config.listener) {
    avb_periodic_fast_connect(state);

    /* Connected-demotion hardening: a stream that is `connected` but
     * has shown no life — no frames arriving AND no talker advertise
     * registered — for 10 s is demoted back to provisional. That
     * re-enables fast-connect probing (its gates pass provisional
     * streams), healing the case where the talker changed stream
     * identity during a link outage: we would otherwise declare
     * Ready for a dead stream_id forever with fast-connect
     * suppressed by connected=true. Frames or an advertise restamp
     * the clock, so an intact-but-quiet path is never demoted.
     * 10 s matches Milan's TMR_NO_TK (DCC v1.1a §8.3.3): a settled
     * sink with no registered Talker attribute re-probes after 10 s. */
#define AVB_LISTENER_DEMOTE_US (10 * 1000 * 1000)
    int64_t demote_now = esp_timer_get_time();
    for (uint16_t i = 0; i < state->num_input_streams; i++) {
      avb_listener_stream_s *stream = &state->input_streams[i];
      if (!stream->connected || stream->provisional) {
        stream->demote_ref_us = 0;
        continue;
      }
      int64_t last_rx = avb_stream_in_last_rx_us(state, i);
      bool alive = (last_rx != 0 && demote_now - last_rx < 1000000) ||
                   mrp_talker_advertise_active(0, &stream->stream_id);
      if (alive || stream->demote_ref_us == 0) {
        stream->demote_ref_us = demote_now;
        continue;
      }
      if (demote_now - stream->demote_ref_us > AVB_LISTENER_DEMOTE_US) {
        avbwarn("Stream in %u: no frames or talker advertise for 10s "
                "— demoted to provisional, fast-connect re-probing", i);
        stream->provisional = true;
        stream->demote_ref_us = 0;
      }
    }
  }
#endif
#endif /* AVB_ENTITY_HAS_STREAMS */
#endif /* CONFIG_ESP_AVB_ATDECC */

  return OK;
} // avb_periodic_send

/* Determine received message type and process it */

static int avb_process_rx_message(avb_state_s *state, int protocol_idx,
                                  ssize_t length) {
  // Length is payload only (ETH header already stripped by EMAC dispatcher)
  if (length <= 0) {
    avbwarn("Ignoring invalid message, length only %d bytes", (int)length);
    return OK;
  }
  eth_addr_t src_addr;
  memcpy(&src_addr, &state->rxsrc[protocol_idx], ETH_ADDR_LEN);

  // String representation of source address
  char src_addr_str[ETH_ADDR_LEN * 3 + 1];
  octets_to_hex_string((uint8_t *)src_addr, ETH_ADDR_LEN, src_addr_str, ':');

  /* Route the message to the appropriate handler */
  switch (protocol_idx) {
  case AVTP: {
    avtp_msgbuf_u *msg = (avtp_msgbuf_u *)&state->rxbuf[protocol_idx].avtp;
    switch (msg->subtype) {
    case avtp_subtype_61883:
      avbinfo("***** Got an IEC 61883 message from %s", src_addr_str);
      return avb_process_iec_61883(state, &msg->iec);
      break;
    case avtp_subtype_aaf:
      return avb_process_aaf(state, &msg->aaf);
      break;
    case avtp_subtype_maap:
      return avb_process_maap(state, &msg->maap);
      break;
#ifdef CONFIG_ESP_AVB_ATDECC
    case avtp_subtype_adp:
    case avtp_subtype_aecp:
    case avtp_subtype_acmp:
      return atdecc_dispatch_avtp_rx(state, msg, &src_addr);
#endif
    default:
      avbinfo("Ignoring unsupported AVTP message subtype: 0x%02x",
              msg->subtype);
    }
    break;
  }
  case MSRP: {
    msrp_msgbuf_s *msg = (msrp_msgbuf_s *)&state->rxbuf[protocol_idx].msrp;
    /* Single MSRP RX entry point. mrp_rx_msrp walks the buffer,
     * dispatches SM events, and calls the legacy avb_process_msrp_*
     * application reactions for each attribute. */
    mrp_rx_msrp(state, state->rxport[protocol_idx], msg, (size_t)length,
                &src_addr);
    break;
  }
  case MVRP: {
    /* Single MVRP RX entry point — drives per-VLAN MRP SMs directly. */
    mvrp_vlan_id_message_s *msg =
        (mvrp_vlan_id_message_s *)&state->rxbuf[protocol_idx].mvrp;
    mrp_rx_mvrp(state, state->rxport[protocol_idx], msg, (size_t)length,
                &src_addr);
    break;
  }
    /* VLAN stream data is handled directly by the EMAC RX dispatcher
     * via the registered stream handler — never reaches this function. */
  }
  return OK;
}

/* Stream-in code is in avtp.c (avb_start_stream_in, avb_stop_stream_in).
 * Diagnostics accessor declared there as avb_stream_in_get_ctx(). */

/* Process status information request */
static void avb_process_statusreq(avb_state_s *state) {
  avb_status_s *status;

  if (!state->status_req.dest) {
    return; /* No active request */
  }
  // Get the status structure
  status = state->status_req.dest;

  status->clock_source_valid = state->ptp_status.clock_source_valid;
  status->avb_lite = state->avb_lite;
  /* Runtime rate changes write back to config.default_sample_rate,
   * so it is the current media rate, same source the AUDIO_UNIT
   * descriptor reports as current_sampling_rate. */
  status->sample_rate = state->config.default_sample_rate;
  memcpy(status->entity.id, state->own_entity.summary.entity_id,
         sizeof(status->entity.id));

  for (int i = 0; i < state->num_input_streams; i++) {
    if (state->input_streams[i].connected) {
      status->streaming_in = true;
      break;
    }
  }
  for (int i = 0; i < state->num_output_streams; i++) {
    if (state->output_streams[i].streaming) {
      status->streaming_out = true;
      break;
    }
  }

  /* Post semaphore to inform that we are done */
  if (state->status_req.done) {
    sem_post(state->status_req.done);
  }
  state->status_req.done = NULL;
  state->status_req.dest = NULL;
}

/* Main AVB task */
static void avb_persist_restore_video(avb_state_s *state);

static void avb_task(void *task_param) {

  // Create AVB state structure
  avb_state_s *state = NULL;
  state = calloc(1, sizeof(avb_state_s));
  if (!state) {
    avberr("Failed to allocate memory for AVB state");
    goto err;
  }

  avbinfo("AVB state size: %d bytes", sizeof(avb_state_s));

  // Get configuration from task_param
  if (task_param == NULL) {
    avberr("No configuration provided");
    goto err;
  }

  // Fall back to default ethernet interface if not provided
  avb_config_s *config = (avb_config_s *)task_param;
  if (config->eth_interface == NULL) {
    config->eth_interface = "ETH_DEF";
  }

  if (config->milan_compliant) {
    avbinfo("AVB endpoint configured for Milan 1.3 compliance");
  }
  if (config->avb_lite_compliant) {
    avbinfo("AVB endpoint configured for AVB Lite compliance");
  }

  // Initialize AVB state
  if (avb_initialize_state(state, config) != OK) {
    avberr("Failed to initialize AVB state, stopping AVB task");
    goto err;
  }

  state->codec_enabled = false;

  if ((state->config.talker || state->config.listener) &&
      !state->config.codec_disabled) {

    /* Initialize i2s interface to codec */
    if (avb_config_i2s(state) != ESP_OK) {
      avberr("I2S init failed");
      goto err;
    }

    /* Initialize codec */
    if (avb_config_codec(state) != ESP_OK) {
      avberr("Codec init failed");
      goto err;
    } else {
      state->codec_enabled = true;
    }
    if (state->config.listener)
      avb_stream_in_reserve();
  } else if (state->config.codec_disabled) {
    avbinfo("Codec disabled by config — skipping I2S + codec init");
  }

  // Load persistent data from NVS — must be after codec init so
  // persisted volume/gain override the codec defaults
#ifdef CONFIG_ESP_AVB_LITE_ESCALATION_ALLOWED
  /* Operator default until a controller sets it (profile §2.4). */
  state->lite_config_flags = LITE_CONFIG_FLAG_ESCALATION_ALLOWED;
#endif
#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
  /* A bridge has no stream formats, bindings or levels to keep. */
  avb_persist_load(state);
  avb_persist_restore_video(state);
  avb_output_streams_class_from_format(state);
#if defined(CONFIG_ESP_AVB_TALKER_NEW_STREAM_ID_ON_GROW)
  avb_output_streams_restore_id_gen(state);
#endif
#endif

  /* Codec clock-plan check: arithmetic plus one log line per candidate,
   * so its only cost is console time. A persisted binding means
   * superfast connect starts provisional playout next; stay out of its
   * way and run the check from the main loop later instead. */
#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
  if (state->codec_enabled) {
    if (avb_persist_binding_armed(state)) {
      state->clock_plan_check_due_us =
          esp_timer_get_time() + AVB_CLOCK_PLAN_CHECK_DEFER_US;
      avbinfo("codec clock plan check deferred %d s (persisted binding "
              "armed for fast-connect)",
              (int)(AVB_CLOCK_PLAN_CHECK_DEFER_US / 1000000LL));
    } else {
      avb_codec_validate_clock_plan(state);
    }
  }
#endif

#ifdef CONFIG_ESP_AVB_SUPERFAST_CONNECT
  /* Provisional playout from the restored bindings, before any
   * handshake completes (see avb_superfast_connect_start). */
  if (state->config.listener) {
    avb_superfast_connect_start(state);
  }
#endif

  /* Centralized periodic diagnostic (CPU, stream-in, stream-out, MCLK).
   * Must set the state pointer before starting so the first tick has
   * access to media_clock data. */
  avb_cpu_stats_set_state(state);
  avb_cpu_stats_start();
  /* Pdelay responses our own receiver dropped hold the AVB Lite fallback. */
  ptpd_set_rx_drop_probe(avb_emac_rx_drop_probe);

  // Apply persisted codec values to hardware
  if (state->codec_enabled) {
    avb_codec_set_vol(state, state->ctrl_speaker_vol);
    avb_codec_set_mic_gain(state, state->ctrl_mic_gain);
  }

#if AVB_AUDIO_TEST_BOOT_RATE_HZ > 0
  /* Boot-time audio test (avbconfig.h: AVB_AUDIO_TEST_BOOT_RATE_HZ).
   * Spawn as a dedicated task at the same priority that identify_tone_task
   * uses, then block here for the test duration so the test completes
   * before the main control loop starts and AVTP streaming begins. */
  if (state->codec_enabled) {
    avb_audio_test_run(state);
  }
#endif

  /* Spin up the deferred NVS writer. Create the snapshot mutex first
   * so avb_persist_request_save() calls from protocol handlers will
   * take the lock path. Task priority sits well below AVB main (21)
   * and AVB-OUT (configMAX_PRIORITIES-1) so flash I/O never preempts
   * time-critical work; pin to core 0 so CPU1 stays free for AVB-OUT. */
#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
  state->persist_mutex = xSemaphoreCreateMutex();
  if (state->persist_mutex == NULL) {
    avberr("Failed to create persist mutex; NVS saves disabled");
  } else {
    xTaskCreatePinnedToCore(avb_persist_task, "AVB-NVS", 4096, state, 3, NULL,
                            0);
  }
#endif

  // Main AVB loop — receive control frames from EMAC RX dispatcher queue,
  // process them, and handle periodic tasks. VLAN stream data is handled
  // directly by the registered stream handler in the EMAC RX task.
  while (!state->stop) {
    int protocol_idx;
    int ingress_port = 0;
    eth_addr_t src_addr;
    /* Use max(AVB_POLL_INTERVAL_MS, one tick) to guarantee yield.
     * With 100Hz ticks, pdMS_TO_TICKS(1) = 0 which busy-loops. */
    int ret = avb_net_recv_ctrl(state, &protocol_idx, &ingress_port,
                                &state->rxbuf[0], AVB_MAX_RX_MSG_LEN,
                                &src_addr, portTICK_PERIOD_MS);
    if (ret > 0 && protocol_idx >= 0 && protocol_idx < AVB_NUM_PROTOCOLS) {
      /* Copy payload and source addr into the protocol-indexed slot so
       * avb_process_rx_message can access them at state->rxbuf[idx] */
      if (protocol_idx != 0) {
        memmove(&state->rxbuf[protocol_idx], &state->rxbuf[0], ret);
      }
      memcpy(&state->rxsrc[protocol_idx], &src_addr, ETH_ADDR_LEN);
      state->rxport[protocol_idx] = (uint8_t)ingress_port;
      avb_process_rx_message(state, protocol_idx, ret);
    }

    // Get PTP status (needed for ADP and AECP responses, not just streaming)
    struct timespec time_now;
    struct timespec delta;
    clock_gettime(CLOCK_MONOTONIC, &time_now);
    timespecsub(&time_now, &state->last_ptp_status_update, &delta);
    if (timespec_to_ms(&delta) > PTP_STATUS_UPDATE_INTERVAL_MSEC) {
      state->last_ptp_status_update = time_now;
      avb_refresh_link_speed(state);
      avb_update_ptp_status(state);
#if defined(CONFIG_ESP_AVB_ATDECC) && AVB_ENTITY_HAS_STREAMS
      avb_lite_status_tick(state);
#endif
    }

    // Send periodic messages such as announcing entity available, etc
    avb_periodic_send(state);
#ifdef CONFIG_ESP_AVB_ATDECC
    avb_wireless_status_tick(state);
#endif

#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
    /* Deferred codec clock-plan check (see the gate after persist load). */
    if (state->clock_plan_check_due_us != 0 &&
        esp_timer_get_time() >= state->clock_plan_check_due_us) {
      state->clock_plan_check_due_us = 0;
      avb_codec_validate_clock_plan(state);
    }
#endif

    // Sample AAF/CRF drift vs. CLOCK_PTP_SYSTEM at ~100 Hz (the call
    // itself self-rate-limits). Moved here so the 800 Hz RX handlers
    // don't contend with PTPD on the PTP clock driver — that was the
    // suspected cause of the MSRP LeaveAll flap.
    avb_stream_in_sample_drift(state);

    // Media-clock PLL: measure, apply MCLK correction (no print — all
    // periodic diagnostic logging is centralized in AVB-STATS).
    avb_pll_tick(state);


    // The console log object's 60 s cost summary.
    avb_log_object_tick();

    // Firmware update: keep or roll back a new image, finish a store.
    avb_fw_tick(state);
    avb_cpfw_tick(state);

    // Process status requests
    avb_process_statusreq(state);
  } // while (!state->stop)
err:
  if (state) {
    avb_destroy_state(state);
    free(state);
    s_state = NULL;
  }
  vTaskDelete(NULL);
}

/* Start the AVB task */
int avb_start(avb_config_s *config) {
  esp_avb_log_capture_start(); /* no-op if the app already started it */
  avb_log_note_reset();
  avb_crash_object_init();
  avb_fw_init();
  if (!config->talker && !config->listener) {
    avberr("No talker or listener enabled");
    return ERROR;
  }
  if (s_state == NULL) {
    /* Pinned to core 0. AVB-OUT busy-waits at prio 24 on core 1 — any task
     * at lower prio pinned to core 1 (e.g., if the scheduler happened to
     * place AVB there on an unpinned xTaskCreate) is permanently starved,
     * which freezes ATDECC (Hive can't enumerate), MSRP, MAAP, and ADP.
     * Core 0 has plenty of headroom since emac_rx is driven by IRQs and
     * AVB-IN only runs when stream packets are queued. */
    /* Copy the caller's config before returning — callers commonly pass a
     * stack local, and avb_task reads it asynchronously. Once the caller's
     * frame dies those reads return garbage (observed: talker flag cleared
     * mid-init when a boot-time ptpd_status stall let the caller's task
     * reuse the frame, silently skipping MAAP init). Single instance is
     * enforced above, so one static copy suffices. Pointer members (names,
     * eth_handle) must still reference storage that outlives avb_start. */
    static avb_config_s s_config_copy;
    memcpy(&s_config_copy, config, sizeof(avb_config_s));
    xTaskCreatePinnedToCore(avb_task, "AVB", 16384, (void *)&s_config_copy,
                            21, NULL, 0);
    return OK;
  }
  avberr("Another instance of AVB is already running");
  return ERROR;
}

/* Query status from a running AVB task */
int avb_status(avb_status_s *status) {
  int ret = 0;
  sem_t donesem;
  avb_statusreq_s req;
  struct timespec timeout;

  /* Fill in the status request */
  memset(status, 0, sizeof(avb_status_s));
  sem_init(&donesem, 0, 0);
  req.done = &donesem;
  req.dest = status;
  s_state->status_req = req;

  /* Wait for status request to be handled */
  clock_gettime(CLOCK_REALTIME, &timeout); // sem_timedwait uses CLOCK_REALTIME
  timeout.tv_sec += 1;
  if (sem_timedwait(&donesem, &timeout) != 0) {
    req.done = NULL;
    req.dest = NULL;
    s_state->status_req = req;
    ret = -errno;
  }
  sem_destroy(&donesem);
  return ret;
}

/* Stop the AVB task */
int avb_stop() {
  s_state->stop = true;
  return OK;
}

/* Identify tone task — plays a 24-bit 1kHz sine wave through I2S TX
 * without reconfiguring the codec. Self-deleting. */
static void identify_tone_task(void *param) {
  avb_state_s *state = (avb_state_s *)param;
  if (!state || !state->i2s_tx_handle) {
    vTaskDelete(NULL);
    return;
  }

  /* 1kHz sine LUT, 48 samples/cycle at 48kHz, ~50% amplitude */
  static const int32_t sine48[48] = {
      0,       544665,   1079631,  1595279,  2082235,  2532439, 2938203,
      3293268, 3592842,  3833605,  4013711,  4132776,  4191840, 4193292,
      4140750, 4039013,  3893852,  3711777,  3499778,  3265042, 3014650,
      2755321, 2493117,  2233135,  1979243,  1734805,  1502529, 1284363,
      1081490, 894262,   722287,   564457,   419026,   283660,  155571,
      31687,   -91418,   -217017,  -348206,  -488058,  -639633, -805996,
      -990239, -1195498, -1425006, -1682125, -1970389, -2293550};

  int frames_per_ms = 48;
  uint8_t buf[48 * 8]; /* 1ms worth of 24-in-32 stereo */
  uint32_t duration_ms = 500;
  uint32_t phase = 0;

  const audio_codec_if_t *codec = (const audio_codec_if_t *)state->codec_if;
  if (codec) {
    if (codec->mute) {
      int ret = codec->mute(codec, false);
      avbinfo("Identify tone: codec mute(false) ret=%d", ret);
    }
    if (codec->set_vol) {
      int ret = codec->set_vol(codec, state->ctrl_speaker_vol);
      avbinfo("Identify tone: codec set_vol %.1f dB ret=%d",
              state->ctrl_speaker_vol, ret);
    }
    if (codec->get_reg) {
      int regs[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                    0x08, 0x09, 0x0B, 0x0C, 0x0D, 0x0E, 0x10, 0x11,
                    0x12, 0x13, 0x14, 0x31, 0x32, 0x33, 0x34, 0x35,
                    0x37, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46,
                    0x47, 0x48, 0x49, 0x4A, 0xFD, 0xFE, 0xFF};
      char line[192];
      size_t pos = 0;
      pos += snprintf(line + pos, sizeof(line) - pos, "ES8311 regs:");
      for (int i = 0; i < (int)(sizeof(regs) / sizeof(regs[0])); i++) {
        int val = 0;
        int ret = codec->get_reg(codec, regs[i], &val);
        if (ret == 0) {
          pos += snprintf(line + pos, sizeof(line) - pos, " %02x=%02x", regs[i],
                          val & 0xff);
        } else {
          pos += snprintf(line + pos, sizeof(line) - pos, " %02x=ERR%d", regs[i],
                          ret);
        }
        if (pos > sizeof(line) - 16 || i == (int)(sizeof(regs) / sizeof(regs[0])) - 1) {
          avbinfo("%s", line);
          pos = 0;
          line[0] = '\0';
          pos += snprintf(line + pos, sizeof(line) - pos, "ES8311 regs:");
        }
      }
    }
  }

  if (state->config.codec_pins.pa >= 0) {
    int pa_active = state->config.codec_pins.pa_reverted ? 0 : 1;
    int pa_level = (state->ctrl_identify == 2) ? !pa_active : pa_active;
    gpio_reset_pin(state->config.codec_pins.pa);
    gpio_set_direction(state->config.codec_pins.pa, GPIO_MODE_OUTPUT);
    gpio_set_level(state->config.codec_pins.pa, pa_level);
    avbinfo("Identify tone: forcing PA GPIO%d=%d", state->config.codec_pins.pa,
            pa_level);
  }

  avbinfo("Identify tone: %lums", duration_ms);

  int64_t end_time = esp_timer_get_time() + (int64_t)duration_ms * 1000;
  while (esp_timer_get_time() < end_time) {
    uint8_t *p = buf;
    for (int i = 0; i < frames_per_ms; i++) {
      int32_t val = sine48[phase % 48];
      /* 24-bit big-endian stereo: [MSB, MID, LSB, MSB, MID, LSB].
       * I2S is configured with slot_cfg.big_endian = true. */
      p[0] = (val >> 16) & 0xFF;
      p[1] = (val >> 8) & 0xFF;
      p[2] = val & 0xFF;
      p[3] = 0;
      p[4] = p[0];
      p[5] = p[1];
      p[6] = p[2];
      p[7] = 0;
      p += 8;
      phase++;
    }
    size_t bw = 0;
    i2s_channel_write(state->i2s_tx_handle, buf, sizeof(buf), &bw, 10);
  }

  avbinfo("Identify tone: done");
  vTaskDelete(NULL);
}

/* Play an identify tone — spawns a short-lived task */
void avb_identify_tone(avb_state_s *state, uint32_t duration_ms) {
  xTaskCreatePinnedToCore(identify_tone_task, "IDENTIFY", 4096, (void *)state,
                          configMAX_PRIORITIES - 2, NULL, 0);
}

#if AVB_AUDIO_TEST_BOOT_RATE_HZ > 0
/* Boot-time audio test (avbconfig.h: AVB_AUDIO_TEST_BOOT_RATE_HZ). Plays a
 * 1 kHz sine at the requested sample rate for AVB_AUDIO_TEST_DURATION_MS,
 * Runs the actual write loop on a dedicated task at the same priority
 * identify_tone_task uses, then blocks the caller until the test ends so
 * the main control loop only starts after the tone has finished. */
typedef struct {
  avb_state_s *state;
  uint32_t duration_ms;
  uint32_t sample_rate;
  SemaphoreHandle_t done;
} avb_audio_test_args_s;

static void avb_audio_test_task(void *param) {
  avb_audio_test_args_s *args = (avb_audio_test_args_s *)param;
  avb_state_s *state = args->state;
  uint32_t actual_rate = args->sample_rate;
  uint32_t duration_ms = args->duration_ms;

  /* Make sure the codec is unmuted at the saved volume so the user actually
   * hears the tone (mirrors what identify_tone_task does). */
  const audio_codec_if_t *codec = (const audio_codec_if_t *)state->codec_if;
  if (codec) {
    if (codec->mute) {
      int r = codec->mute(codec, false);
      avbinfo("Audio test: codec mute(false) ret=%d", r);
    }
    if (codec->set_vol) {
      int r = codec->set_vol(codec, state->ctrl_speaker_vol);
      avbinfo("Audio test: codec set_vol %.1f dB ret=%d",
              state->ctrl_speaker_vol, r);
    }
    if (codec->get_reg) {
      int regs[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                    0x08, 0x09, 0x0B, 0x0C, 0x0D, 0x0E, 0x10, 0x11,
                    0x12, 0x13, 0x14, 0x31, 0x32, 0x33, 0x34, 0x35,
                    0x37, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46,
                    0x47, 0x48, 0x49, 0x4A, 0xFD, 0xFE, 0xFF};
      char line[192];
      size_t pos = 0;
      pos += snprintf(line + pos, sizeof(line) - pos, "ES8311 regs:");
      for (int i = 0; i < (int)(sizeof(regs) / sizeof(regs[0])); i++) {
        int val = 0;
        int r = codec->get_reg(codec, regs[i], &val);
        if (r == 0) {
          pos += snprintf(line + pos, sizeof(line) - pos, " %02x=%02x",
                          regs[i], val & 0xff);
        } else {
          pos += snprintf(line + pos, sizeof(line) - pos, " %02x=ERR%d",
                          regs[i], r);
        }
        if (pos > sizeof(line) - 16 ||
            i == (int)(sizeof(regs) / sizeof(regs[0])) - 1) {
          avbinfo("%s", line);
          pos = 0;
          line[0] = '\0';
          pos += snprintf(line + pos, sizeof(line) - pos, "ES8311 regs:");
        }
      }
    }
  }
  if (state->config.codec_pins.pa >= 0) {
    int pa_active = state->config.codec_pins.pa_reverted ? 0 : 1;
    gpio_reset_pin(state->config.codec_pins.pa);
    gpio_set_direction(state->config.codec_pins.pa, GPIO_MODE_OUTPUT);
    gpio_set_level(state->config.codec_pins.pa, pa_active);
    avbinfo("Audio test: forcing PA GPIO%d=%d",
            state->config.codec_pins.pa, pa_active);
  }

  /* Generate 1 kHz sine on the fly so any sample rate works. ~50% amplitude
   * in 24-bit signed (matches identify tone level). 24-bit big-endian stereo
   * to match the I2S slot config. Write 1 ms chunks. */
  const float tone_hz = 1000.0f;
  const float two_pi = 6.28318530717958647692f;
  const float phase_inc = two_pi * tone_hz / (float)actual_rate;
  const int32_t amp = 4194304; /* ~0.5 of full-scale 24-bit */
  uint32_t frames_per_ms = actual_rate / 1000;
  if (frames_per_ms < 1) frames_per_ms = 1;
  size_t buf_len = frames_per_ms * 8; /* 24-in-32 stereo = 8 bytes/frame */
  uint8_t *buf = malloc(buf_len);
  if (buf) {
    float phase = 0.0f;
    int64_t end_time = esp_timer_get_time() + (int64_t)duration_ms * 1000;
    while (esp_timer_get_time() < end_time) {
      uint8_t *p = buf;
      for (uint32_t i = 0; i < frames_per_ms; i++) {
        int32_t v = (int32_t)(sinf(phase) * (float)amp);
        p[0] = (v >> 16) & 0xFF;
        p[1] = (v >> 8)  & 0xFF;
        p[2] = v         & 0xFF;
        p[3] = 0;
        p[4] = p[0]; p[5] = p[1]; p[6] = p[2]; p[7] = 0;
        p += 8;
        phase += phase_inc;
        if (phase >= two_pi) phase -= two_pi;
      }
      size_t bw = 0;
      i2s_channel_write(state->i2s_tx_handle, buf, buf_len, &bw, 100);
    }
    free(buf);
  } else {
    avberr("Audio test: malloc(%u) failed", (unsigned)buf_len);
  }

  avbinfo("Audio test: done");
  xSemaphoreGive(args->done);
  vTaskDelete(NULL);
}

static void avb_audio_test_run(avb_state_s *state) {
  if (!state->i2s_tx_handle) {
    avbwarn("Audio test: i2s_tx_handle is null, skipping");
    return;
  }

  uint32_t configured_rate = AVB_AUDIO_TEST_BOOT_RATE_HZ;
  uint32_t actual_rate = state->config.default_sample_rate;
  uint32_t duration_ms = AVB_AUDIO_TEST_DURATION_MS;

  if (configured_rate != actual_rate) {
    avbwarn("Audio test: AVB_AUDIO_TEST_BOOT_RATE_HZ=%lu but codec is "
            "configured for %lu Hz; tone will play at %lu Hz. To verify "
            "another rate, also set default_sample_rate accordingly.",
            (unsigned long)configured_rate, (unsigned long)actual_rate,
            (unsigned long)actual_rate);
  }
  avbinfo("Audio test: 1 kHz sine, %lu Hz, %lu ms",
          (unsigned long)actual_rate, (unsigned long)duration_ms);

  avb_audio_test_args_s args = {
    .state = state,
    .duration_ms = duration_ms,
    .sample_rate = actual_rate,
    .done = xSemaphoreCreateBinary(),
  };
  if (!args.done) {
    avberr("Audio test: failed to create semaphore");
    return;
  }
  /* Same priority/core as identify_tone_task. */
  if (xTaskCreatePinnedToCore(avb_audio_test_task, "AUDIOTEST", 4096,
                              &args, configMAX_PRIORITIES - 2, NULL,
                              0) != pdPASS) {
    avberr("Audio test: failed to spawn task");
    vSemaphoreDelete(args.done);
    return;
  }
  /* Block here until the task signals it's finished, so the test runs
   * before the main control loop and AVTP streaming start up. */
  xSemaphoreTake(args.done, portMAX_DELAY);
  vSemaphoreDelete(args.done);
}
#endif /* AVB_AUDIO_TEST_BOOT_RATE_HZ > 0 */

/* NVS persistent storage */

#define AVB_NVS_KEY "persist"
/* Operating sample rate a stream format last set, as a u32 in Hz. */
#define AVB_NVS_RATE_KEY "rate"
/* The video source's mode, which an H.264 stream format does not name. */
#define AVB_NVS_VIDEO_MODE_KEY "video_mode"
#define AVB_NVS_INPUT_MAP_KEY "imap"
/* Confirmed stream ID of each input binding (avb_persist_stream_id_s[]). */
#define AVB_NVS_STREAM_IDS_KEY "sids"

/* Helper: true if any byte in an 8-byte array is non-zero.
 * Used to distinguish "never saved" (all zero) from a valid persisted
 * stream_format, since the AM824 format has subtype byte 0x00. */
static inline bool any_nonzero8(const uint8_t *b) {
  return (b[0] | b[1] | b[2] | b[3] | b[4] | b[5] | b[6] | b[7]) != 0;
}

/* Validate that a persisted 8-byte stream_format is still supported by the
 * current descriptor at the same stream index. This prevents stale NVS data
 * from applying a CRF binding/format to an audio stream, or vice versa, after
 * a manufacturing/configuration change alters which descriptors are present. */
static bool avb_persist_stream_format_supported(avb_state_s *state,
                                                bool is_output, uint16_t index,
                                                const uint8_t *format) {
  if (!format || !any_nonzero8(format))
    return false;

  if ((is_output && index >= state->num_output_streams) ||
      (!is_output && index >= state->num_input_streams)) {
    return false;
  }

  /* The video output takes only its source's formats. */
  if (is_output && avb_output_is_video(state, index))
    return avb_cvf_format_supported((const avtp_stream_format_s *)format);

  bool is_crf_stream =
      (!is_output && index == avb_get_crf_input_index(state)) ||
      (is_output && index == avb_get_crf_output_index(state));

  if (is_crf_stream) {
    uint8_t crf_bytes[8];
    avb_crf_format_for_rate(state->config.default_sample_rate, crf_bytes);
    return memcmp(format, crf_bytes, sizeof(crf_bytes)) == 0;
  }

  const avtp_stream_format_s *supported = is_output
                                             ? state->supported_formats_out
                                             : state->supported_formats_in;
  size_t num_supported = is_output ? state->num_supported_formats_out
                                   : state->num_supported_formats_in;
  for (size_t i = 0; i < num_supported; i++) {
    if (memcmp(format, &supported[i], 8) == 0 ||
        avb_am824_same_but_upto((const avtp_stream_format_s *)format,
                                &supported[i]))
      return true;
  }
  return false;
}

/* Sample rate of an AM824 or AAF format word, 0 for any other. */
static uint32_t avb_stream_format_rate_hz(const uint8_t format[8]) {
  avtp_stream_format_s word = {0};
  memcpy(&word, format, 8);
  if (word.aaf_pcm.subtype == avtp_subtype_61883)
    return cip_sfc_to_sample_rate(word.am824.fdf_sfc);
  if (word.aaf_pcm.subtype == avtp_subtype_aaf)
    return aaf_code_to_sample_rate(word.aaf_pcm.sample_rate);
  return 0;
}

/* Two formats of one family differ only in rate: AM824 at the same
 * channel count, or AAF in the same sample format, depth, channel count
 * and cadence (Milan's or Class B's own). */
static bool avb_stream_formats_same_family(const uint8_t first[8],
                                           const uint8_t second[8]) {
  avtp_stream_format_s one = {0}, other = {0};
  memcpy(&one, first, 8);
  memcpy(&other, second, 8);
  if (one.aaf_pcm.subtype != other.aaf_pcm.subtype)
    return false;
  if (one.aaf_pcm.subtype == avtp_subtype_61883)
    return one.am824.dbs == other.am824.dbs;
  if (one.aaf_pcm.subtype != avtp_subtype_aaf)
    return false;
  uint16_t one_spf = (one.aaf_pcm.samples_per_frame_h << 4) |
                     one.aaf_pcm.samples_per_frame;
  uint16_t other_spf = (other.aaf_pcm.samples_per_frame_h << 4) |
                       other.aaf_pcm.samples_per_frame;
  bool one_class_b =
      one_spf == avb_class_b_samples_per_frame(
                     aaf_code_to_sample_rate(one.aaf_pcm.sample_rate));
  bool other_class_b =
      other_spf == avb_class_b_samples_per_frame(
                       aaf_code_to_sample_rate(other.aaf_pcm.sample_rate));
  return one.aaf_pcm.format == other.aaf_pcm.format &&
         one.aaf_pcm.bit_depth == other.aaf_pcm.bit_depth &&
         one.aaf_pcm.chan_per_frame_h == other.aaf_pcm.chan_per_frame_h &&
         one.aaf_pcm.chan_per_frame == other.aaf_pcm.chan_per_frame &&
         one_class_b == other_class_b;
}

uint16_t avb_stream_format_channels(const avtp_stream_format_s *fmt) {
  if (fmt->aaf_pcm.subtype == avtp_subtype_61883)
    return fmt->am824.dbs;
  if (fmt->aaf_pcm.subtype == avtp_subtype_aaf)
    return (fmt->aaf_pcm.chan_per_frame_h << 2) | fmt->aaf_pcm.chan_per_frame;
  return 0;
}

bool avb_stream_format_at_rate(avb_state_s *state, bool is_output,
                               uint16_t index, uint8_t format[8],
                               uint32_t rate_hz) {
  /* Video has no audio rate: its format stays as it is. */
  if (is_output && avb_output_is_video(state, index))
    return true;
  bool is_crf_stream =
      (!is_output && index == avb_get_crf_input_index(state)) ||
      (is_output && index == avb_get_crf_output_index(state));
  if (is_crf_stream) {
    avb_crf_format_for_rate(rate_hz, format);
    return true;
  }
  if (avb_stream_format_rate_hz(format) == rate_hz)
    return true;
  const avtp_stream_format_s *supported = is_output
                                              ? state->supported_formats_out
                                              : state->supported_formats_in;
  size_t num_supported = is_output ? state->num_supported_formats_out
                                   : state->num_supported_formats_in;
  for (size_t i = 0; i < num_supported; i++) {
    const uint8_t *candidate = (const uint8_t *)&supported[i];
    if (avb_stream_format_rate_hz(candidate) == rate_hz &&
        avb_stream_formats_same_family(format, candidate)) {
      memcpy(format, candidate, 8);
      return true;
    }
  }
  return false;
}

/* Milan requires SET_STREAM_FORMAT to persist across power cycles, but a
 * stream format must also stay coherent with the entity's operating
 * sampling rate — which at boot comes from config, not from the persisted
 * format. A persisted format at another rate (e.g. a 192 kHz word left
 * over from an experiment on a board now running 96 kHz) drives the idle
 * talker's MSRP TSpec, advertising tens of Mbps of phantom Class A per
 * port — enough to break admission control on 100 Mbps ports (observed
 * as a bridge TALKER_FAILED code=1 flap). Preserve the persisted format
 * FAMILY (subtype, depth, channels, cadence) but coerce its rate to the
 * operating rate. Returns false if the format is unusable; on success
 * `format` holds the (possibly rewritten) word. */
static bool avb_persist_normalize_stream_format(avb_state_s *state,
                                                bool is_output, uint16_t index,
                                                uint8_t format[8]) {
  if (!avb_persist_stream_format_supported(state, is_output, index, format))
    return false;
  if (is_output && avb_output_is_video(state, index))
    return true; /* a video format has no rate to coerce */

  bool is_crf_stream =
      (!is_output && index == avb_get_crf_input_index(state)) ||
      (is_output && index == avb_get_crf_output_index(state));
  if (is_crf_stream)
    return true; /* already exact-matched against the operating rate */

  const avtp_stream_format_s *supported = is_output
                                              ? state->supported_formats_out
                                              : state->supported_formats_in;
  size_t num_supported = is_output ? state->num_supported_formats_out
                                   : state->num_supported_formats_in;
  uint32_t persisted_hz = avb_stream_format_rate_hz(format);
  if (persisted_hz == state->config.default_sample_rate)
    return true;
  bool rate_enumerable = false;
  for (size_t i = 0; i < num_supported; i++) {
    const uint8_t *candidate = (const uint8_t *)&supported[i];
    if (avb_stream_format_rate_hz(candidate) !=
        state->config.default_sample_rate)
      continue;
    rate_enumerable = true;
    if (!avb_stream_formats_same_family(format, candidate))
      continue;
    avbwarn("NVS: stream_%s %d persisted format at %lu Hz != operating "
            "%lu Hz; coercing rate, keeping format family",
            is_output ? "output" : "input", index,
            (unsigned long)persisted_hz,
            (unsigned long)state->config.default_sample_rate);
    memcpy(format, candidate, 8);
    return true;
  }
  /* The family has no format at the operating rate (Class B's cadence
   * outside the 48 kHz family): unusable. An operating rate that is not
   * enumerable at all leaves the format as it is. */
  return !rate_enumerable;
}

/* Populate the persist struct from current state */
static uint32_t s_persist_journal_seq = 0;

typedef struct {
  avb_persist_input_stream_s stream;
  uint8_t reserved[2];
} avb_persist_input_stream_journal_s;

typedef struct {
  avb_persist_output_stream_s stream;
  /* Stream class; records written before it existed read class_valid 0
   * and take the class of the stream's frame interval. */
  uint8_t class_valid;
  uint8_t class_b;
  /* Stream ID generation (avb_talker_stream_s.stream_id_gen); records
   * written before it existed read id_gen_valid 0, generation 0. */
  uint8_t id_gen_valid;
  uint8_t id_gen;
  uint8_t reserved[16];
} avb_persist_output_stream_journal_s;

_Static_assert(sizeof(avb_persist_input_stream_journal_s) == 32,
               "input stream journal record must remain 32 bytes");
_Static_assert(sizeof(avb_persist_output_stream_journal_s) == 32,
               "output stream journal record must remain 32 bytes");

/* The stream ID a talker last confirmed for each input binding, in its
 * own key so firmware without it still reads the snapshot. Superfast
 * connect starts the provisional stream-in on it: the MAC+uid guess
 * misses a talker that moved its stream to a new ID or numbers its
 * streams its own way, and RX then waits for the ACMP response. */
typedef struct {
  uint8_t talker_id[8];
  uint8_t talker_uid[2];
  uint8_t reserved[2];
  uint8_t stream_id[8];
} avb_persist_stream_id_s;

static avb_persist_stream_id_s s_stream_ids[AVB_PERSIST_MAX_INPUT_STREAMS];
static avb_persist_stream_id_s
    s_stream_ids_written[AVB_PERSIST_MAX_INPUT_STREAMS];

static void avb_persist_load_stream_ids(void) {
  memset(s_stream_ids, 0, sizeof(s_stream_ids));
  nvs_handle_t handle;
  if (nvs_open(AVB_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
    size_t len = sizeof(s_stream_ids);
    if (nvs_get_blob(handle, AVB_NVS_STREAM_IDS_KEY, s_stream_ids, &len) !=
            ESP_OK ||
        len != sizeof(s_stream_ids))
      memset(s_stream_ids, 0, sizeof(s_stream_ids));
    nvs_close(handle);
  }
  memcpy(s_stream_ids_written, s_stream_ids, sizeof(s_stream_ids));
}

/* From the persist task, with a copy taken under the snapshot mutex.
 * Writes only when a record changed. */
static void
avb_persist_write_stream_ids(const avb_persist_stream_id_s *stream_ids) {
  if (memcmp(stream_ids, s_stream_ids_written, sizeof(s_stream_ids)) == 0)
    return;
  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    err = nvs_set_blob(handle, AVB_NVS_STREAM_IDS_KEY, stream_ids,
                       sizeof(s_stream_ids));
    if (err == ESP_OK)
      err = nvs_commit(handle);
    nvs_close(handle);
  }
  if (err != ESP_OK) {
    avberr("NVS: failed to save confirmed stream IDs: %d", err);
    return;
  }
  memcpy(s_stream_ids_written, stream_ids, sizeof(s_stream_ids));
  avbinfo("NVS: saved confirmed stream IDs");
}

void avb_persist_note_stream_id(avb_state_s *state, uint16_t index) {
  if (index >= AVB_PERSIST_MAX_INPUT_STREAMS ||
      index >= state->num_input_streams)
    return;
  const avb_listener_stream_s *stream = &state->input_streams[index];
  avb_persist_stream_id_s record = {0};
  memcpy(record.talker_id, stream->talker_id, 8);
  memcpy(record.talker_uid, stream->talker_uid, 2);
  memcpy(record.stream_id, stream->stream_id, 8);
  if (memcmp(&record, &s_stream_ids[index], sizeof(record)) == 0)
    return;
  if (state->persist_mutex)
    xSemaphoreTake(state->persist_mutex, portMAX_DELAY);
  s_stream_ids[index] = record;
  if (state->persist_mutex)
    xSemaphoreGive(state->persist_mutex);
  /* Lazy: written once no stream runs, never mid-stream. */
  avb_persist_request_lazy_save(state);
}

bool avb_persist_saved_stream_id(const avb_state_s *state, uint16_t index,
                                 uint8_t *stream_id) {
  if (index >= AVB_PERSIST_MAX_INPUT_STREAMS ||
      index >= state->num_input_streams)
    return false;
  const avb_listener_stream_s *stream = &state->input_streams[index];
  const avb_persist_stream_id_s *record = &s_stream_ids[index];
  if (!any_nonzero8(record->stream_id) ||
      memcmp(record->talker_id, stream->talker_id, 8) != 0 ||
      memcmp(record->talker_uid, stream->talker_uid, 2) != 0)
    return false;
  memcpy(stream_id, record->stream_id, 8);
  return true;
}

static bool avb_persist_parse_stream_journal_key(const char *key, bool *input,
                                                 uint16_t *index,
                                                 uint32_t *seq) {
  if (!key || strlen(key) != 9)
    return false;
  if (strncmp(key, "si", 2) == 0) {
    *input = true;
  } else if (strncmp(key, "so", 2) == 0) {
    *input = false;
  } else {
    return false;
  }
  char idx_ch = key[2];
  if (idx_ch < '0' || idx_ch > '7')
    return false;
  *index = idx_ch - '0';
  char *end = NULL;
  *seq = strtoul(&key[3], &end, 16);
  return end && *end == '\0';
}

static void avb_persist_fill_input_stream_record(
    avb_state_s *state, uint16_t index, avb_persist_input_stream_s *dst) {
  memset(dst, 0, sizeof(*dst));
  if (index >= state->num_input_streams)
    return;
  const avb_listener_stream_s *src = &state->input_streams[index];
  memcpy(dst->talker_id, src->talker_id, 8);
  memcpy(dst->talker_uid, src->talker_uid, 2);
  memcpy(dst->controller_id, src->controller_id, 8);
  memcpy(dst->stream_format, &src->stream_format, 8);
  dst->connected = src->connected ? 1 : 0;
  dst->streaming_wait = src->stream_flags.streaming_wait ? 1 : 0;
  dst->class_b = src->stream_info_flags.class_b ? 1 : 0;
}

static void avb_persist_fill_output_stream_record(
    avb_state_s *state, uint16_t index, avb_persist_output_stream_journal_s *dst) {
  memset(dst, 0, sizeof(*dst));
  if (index >= state->num_output_streams)
    return;
  const avb_talker_stream_s *src = &state->output_streams[index];
  memcpy(dst->stream.stream_format, &src->stream_format, 8);
  dst->stream.presentation_time_offset_ns = src->presentation_time_offset_ns;
  dst->class_valid = 1;
  dst->class_b = src->stream_info_flags.class_b ? 1 : 0;
  dst->id_gen_valid = 1;
  dst->id_gen = src->stream_id_gen;
}

/* Rewrite the stream journal as one latest record per stream and erase
 * the rest. The journal is append-only with a unique NVS key per
 * record, so binding churn eventually exhausts the namespace and every
 * later append fails with ESP_ERR_NVS_NOT_ENOUGH_SPACE — after which
 * new bindings silently stop persisting (observed at seq 192: CRF
 * rebinds never survived a reboot). Runs at boot after replay and as
 * the retry path when an append hits the space limit. */
static esp_err_t avb_persist_compact_stream_journal(void) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK)
    return err;

  uint32_t latest_in[AVB_PERSIST_MAX_INPUT_STREAMS] = {0};
  uint32_t latest_out[AVB_PERSIST_MAX_OUTPUT_STREAMS] = {0};
  static avb_persist_input_stream_journal_s in_rec[AVB_PERSIST_MAX_INPUT_STREAMS];
  static avb_persist_output_stream_journal_s out_rec[AVB_PERSIST_MAX_OUTPUT_STREAMS];
  memset(in_rec, 0, sizeof(in_rec));
  memset(out_rec, 0, sizeof(out_rec));

  /* Pass 1: newest record per stream. */
  nvs_iterator_t it = NULL;
  err = nvs_entry_find_in_handle(handle, NVS_TYPE_BLOB, &it);
  while (err == ESP_OK && it) {
    nvs_entry_info_t info;
    if (nvs_entry_info(it, &info) == ESP_OK) {
      bool input = false;
      uint16_t index = 0;
      uint32_t seq = 0;
      if (avb_persist_parse_stream_journal_key(info.key, &input, &index,
                                               &seq)) {
        if (input && index < AVB_PERSIST_MAX_INPUT_STREAMS &&
            seq >= latest_in[index]) {
          size_t len = sizeof(in_rec[index]);
          if (nvs_get_blob(handle, info.key, &in_rec[index], &len) == ESP_OK)
            latest_in[index] = seq;
        } else if (!input && index < AVB_PERSIST_MAX_OUTPUT_STREAMS &&
                   seq >= latest_out[index]) {
          size_t len = sizeof(out_rec[index]);
          if (nvs_get_blob(handle, info.key, &out_rec[index], &len) == ESP_OK)
            latest_out[index] = seq;
        }
      }
    }
    err = nvs_entry_next(&it);
  }
  nvs_release_iterator(it);

  /* Pass 2: erase every journal key. Erasing invalidates the iterator,
   * so re-find from the top each time; boot-time O(n^2) on at most a
   * few hundred keys. */
  int erased = 0;
  for (;;) {
    char victim[NVS_KEY_NAME_MAX_SIZE] = {0};
    it = NULL;
    err = nvs_entry_find_in_handle(handle, NVS_TYPE_BLOB, &it);
    while (err == ESP_OK && it) {
      nvs_entry_info_t info;
      bool input;
      uint16_t index;
      uint32_t seq;
      if (nvs_entry_info(it, &info) == ESP_OK &&
          avb_persist_parse_stream_journal_key(info.key, &input, &index,
                                               &seq)) {
        strlcpy(victim, info.key, sizeof(victim));
        break;
      }
      err = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    if (victim[0] == 0)
      break;
    if (nvs_erase_key(handle, victim) != ESP_OK)
      break;
    erased++;
  }

  /* Pass 3: rewrite the survivors with fresh sequence numbers. */
  s_persist_journal_seq = 0;
  int rewritten = 0;
  for (int i = 0; i < AVB_PERSIST_MAX_INPUT_STREAMS; i++) {
    if (!latest_in[i])
      continue;
    char key[10];
    uint32_t seq = ++s_persist_journal_seq & 0xFFFFFF;
    snprintf(key, sizeof(key), "si%1x%06lx", i, (unsigned long)seq);
    if (nvs_set_blob(handle, key, &in_rec[i], sizeof(in_rec[i])) == ESP_OK)
      rewritten++;
  }
  for (int i = 0; i < AVB_PERSIST_MAX_OUTPUT_STREAMS; i++) {
    if (!latest_out[i])
      continue;
    char key[10];
    uint32_t seq = ++s_persist_journal_seq & 0xFFFFFF;
    snprintf(key, sizeof(key), "so%1x%06lx", i, (unsigned long)seq);
    if (nvs_set_blob(handle, key, &out_rec[i], sizeof(out_rec[i])) == ESP_OK)
      rewritten++;
  }
  err = nvs_commit(handle);
  nvs_close(handle);
  if (erased || rewritten) {
    avbinfo("NVS: compacted stream journal (%d erased, %d live)", erased,
            rewritten);
  }
  return err;
}

static esp_err_t avb_persist_append_stream_record(bool input, uint16_t index,
                                                  const void *record,
                                                  size_t record_len) {
  if (index >= 8 || record_len != 32)
    return ESP_ERR_INVALID_ARG;

  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK) {
    avberr("NVS: failed to open stream journal: %d", err);
    return err;
  }

  uint32_t seq = ++s_persist_journal_seq & 0xFFFFFF;
  char key[10];
  snprintf(key, sizeof(key), "%s%1x%06lx", input ? "si" : "so", index,
           (unsigned long)seq);
  err = nvs_set_blob(handle, key, record, record_len);
  if (err == ESP_OK) {
    err = nvs_commit(handle);
  }
  nvs_close(handle);
  if (err == ESP_ERR_NVS_NOT_ENOUGH_SPACE) {
    /* Journal namespace full — compact to one live record per stream
     * and retry once. */
    if (avb_persist_compact_stream_journal() == ESP_OK &&
        nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
      seq = ++s_persist_journal_seq & 0xFFFFFF;
      snprintf(key, sizeof(key), "%s%1x%06lx", input ? "si" : "so", index,
               (unsigned long)seq);
      err = nvs_set_blob(handle, key, record, record_len);
      if (err == ESP_OK)
        err = nvs_commit(handle);
      nvs_close(handle);
    }
  }
  if (err != ESP_OK) {
    avberr("NVS: failed to append stream journal %s: %d", key, err);
  } else {
    avbinfo("NVS: appended %s stream journal %s (32 bytes)",
            input ? "input" : "output", key);
  }
  return err;
}

/* A flash write disables the cache for milliseconds. Under heavy ingress
 * (a stream still arriving at 8000 frames/s) the P4 EMAC's 256-octet RX
 * FIFO can overflow in that window and latch dead, and ESP-IDF has no
 * recovery for it: reception stops for good while TX carries on. The
 * classic trigger is a disconnect, whose journal record used to be
 * written while the talker was still sending. Journal records and the
 * deferred snapshot therefore wait until ingress has calmed (the talker
 * stops within a few hundred ms of our Lv), and are written anyway after
 * AVB_PERSIST_QUIET_MAX_US. */
#define AVB_PERSIST_BUSY_FRAMES_PER_S 1000u
#define AVB_PERSIST_QUIET_US (300 * 1000)
#define AVB_PERSIST_QUIET_MAX_US (3 * 1000 * 1000)
#define AVB_PERSIST_INGRESS_SAMPLE_US (50 * 1000)
static volatile bool s_ingress_quiet = true;
static int64_t s_ingress_busy_until_us;
static int64_t s_ingress_sample_us;
static uint32_t s_ingress_sample_count;
static bool s_journal_pending[2][AVB_PERSIST_MAX_INPUT_STREAMS];
static bool s_rate_pending;
static bool s_video_mode_pending;
static bool s_input_map_pending;
static int64_t s_journal_pending_since_us;

/* Sampled from the AVB main loop; the persist task only reads the flag. */
static void avb_persist_sample_ingress(int64_t now) {
  if (now - s_ingress_sample_us < AVB_PERSIST_INGRESS_SAMPLE_US)
    return;
  uint32_t total = 0;
  avb_net_rx_breakdown(&total, NULL, NULL, NULL, NULL, NULL);
  uint64_t frames = (uint32_t)(total - s_ingress_sample_count);
  int64_t elapsed_us = now - s_ingress_sample_us;
  if (s_ingress_sample_us != 0 &&
      frames * 1000000u > (uint64_t)AVB_PERSIST_BUSY_FRAMES_PER_S * elapsed_us)
    s_ingress_busy_until_us = now + AVB_PERSIST_QUIET_US;
  s_ingress_sample_us = now;
  s_ingress_sample_count = total;
  s_ingress_quiet = now >= s_ingress_busy_until_us;
}

static esp_err_t avb_persist_write_journal(avb_state_s *state, bool input,
                                           uint16_t index) {
  if (input) {
    avb_persist_input_stream_journal_s rec = {0};
    avb_persist_fill_input_stream_record(state, index, &rec.stream);
    return avb_persist_append_stream_record(true, index, &rec, sizeof(rec));
  }
  avb_persist_output_stream_journal_s rec;
  avb_persist_fill_output_stream_record(state, index, &rec);
  return avb_persist_append_stream_record(false, index, &rec, sizeof(rec));
}

static esp_err_t avb_persist_append_stream(avb_state_s *state, bool input,
                                           uint16_t index) {
  if (index >= AVB_PERSIST_MAX_INPUT_STREAMS)
    return ESP_ERR_INVALID_ARG;
  int64_t now = esp_timer_get_time();
  avb_persist_sample_ingress(now);
  if (s_ingress_quiet)
    return avb_persist_write_journal(state, input, index);
  /* The record is built when it is written, so it holds the latest state. */
  if (s_journal_pending_since_us == 0)
    s_journal_pending_since_us = now;
  s_journal_pending[input ? 1 : 0][index] = true;
  avbinfo("NVS: %s stream %u journal deferred until ingress calms",
          input ? "input" : "output", index);
  return ESP_OK;
}

static esp_err_t avb_persist_write_rate(avb_state_s *state) {
  uint32_t rate = state->config.default_sample_rate;
  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    err = nvs_set_u32(handle, AVB_NVS_RATE_KEY, rate);
    if (err == ESP_OK)
      err = nvs_commit(handle);
    nvs_close(handle);
  }
  if (err != ESP_OK)
    avberr("NVS: failed to save sample rate %lu Hz: %d", (unsigned long)rate,
           err);
  else
    avbinfo("NVS: saved sample rate %lu Hz", (unsigned long)rate);
  return err;
}

static esp_err_t avb_persist_write_input_map(avb_state_s *state) {
  uint16_t map[AVB_INPUT_CLUSTER_CHANNELS];
  for (int i = 0; i < AVB_INPUT_CLUSTER_CHANNELS; i++)
    map[i] = state->input_map[i];
  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    err = nvs_set_blob(handle, AVB_NVS_INPUT_MAP_KEY, map, sizeof(map));
    if (err == ESP_OK)
      err = nvs_commit(handle);
    nvs_close(handle);
  }
  if (err != ESP_OK)
    avberr("NVS: failed to save input mappings: %d", err);
  else
    avbinfo("NVS: saved input mappings");
  return err;
}

esp_err_t avb_persist_save_input_map(avb_state_s *state) {
  int64_t now = esp_timer_get_time();
  avb_persist_sample_ingress(now);
  if (s_ingress_quiet)
    return avb_persist_write_input_map(state);
  if (s_journal_pending_since_us == 0)
    s_journal_pending_since_us = now;
  s_input_map_pending = true;
  avbinfo("NVS: input mappings deferred until ingress calms");
  return ESP_OK;
}

static esp_err_t avb_persist_write_video_mode(void) {
  uint8_t mode = avb_cvf_mode();
  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    err = nvs_set_u8(handle, AVB_NVS_VIDEO_MODE_KEY, mode);
    if (err == ESP_OK)
      err = nvs_commit(handle);
    nvs_close(handle);
  }
  if (err != ESP_OK)
    avberr("NVS: failed to save video mode %u: %d", mode, err);
  else
    avbinfo("NVS: saved video mode %u", mode);
  return err;
}

esp_err_t avb_persist_save_video_mode(avb_state_s *state) {
  (void)state;
  int64_t now = esp_timer_get_time();
  avb_persist_sample_ingress(now);
  if (s_ingress_quiet)
    return avb_persist_write_video_mode();
  if (s_journal_pending_since_us == 0)
    s_journal_pending_since_us = now;
  s_video_mode_pending = true;
  avbinfo("NVS: video mode deferred until ingress calms");
  return ESP_OK;
}

esp_err_t avb_persist_save_rate(avb_state_s *state) {
  int64_t now = esp_timer_get_time();
  avb_persist_sample_ingress(now);
  if (s_ingress_quiet)
    return avb_persist_write_rate(state);
  /* The rate is read when it is written, so it is the latest one. */
  if (s_journal_pending_since_us == 0)
    s_journal_pending_since_us = now;
  s_rate_pending = true;
  avbinfo("NVS: sample rate deferred until ingress calms");
  return ESP_OK;
}

void avb_persist_journal_tick(avb_state_s *state) {
  int64_t now = esp_timer_get_time();
  avb_persist_sample_ingress(now);
  if (s_journal_pending_since_us == 0)
    return;
  bool overdue = now - s_journal_pending_since_us > AVB_PERSIST_QUIET_MAX_US;
  if (!s_ingress_quiet && !overdue)
    return;
  if (overdue && !s_ingress_quiet)
    avbwarn("NVS: writing stream journal during heavy ingress");
  s_journal_pending_since_us = 0;
  /* Before the stream records, whose formats boot checks against it. */
  if (s_rate_pending) {
    s_rate_pending = false;
    avb_persist_write_rate(state);
  }
  if (s_video_mode_pending) {
    s_video_mode_pending = false;
    avb_persist_write_video_mode();
  }
  if (s_input_map_pending) {
    s_input_map_pending = false;
    avb_persist_write_input_map(state);
  }
  for (int direction = 0; direction < 2; direction++) {
    for (uint16_t index = 0; index < AVB_PERSIST_MAX_INPUT_STREAMS; index++) {
      if (!s_journal_pending[direction][index])
        continue;
      s_journal_pending[direction][index] = false;
      avb_persist_write_journal(state, direction == 1, index);
    }
  }
}

bool avb_persist_ingress_quiet(void) { return s_ingress_quiet; }

esp_err_t avb_persist_append_input_stream(avb_state_s *state, uint16_t index) {
  return avb_persist_append_stream(state, true, index);
}

esp_err_t avb_persist_append_output_stream(avb_state_s *state, uint16_t index) {
  return avb_persist_append_stream(state, false, index);
}

static void avb_persist_apply(avb_state_s *state);

static void avb_persist_replay_stream_journal(avb_state_s *state) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READONLY, &handle);
  if (err != ESP_OK)
    return;

  uint32_t latest_in[AVB_PERSIST_MAX_INPUT_STREAMS] = {0};
  uint32_t latest_out[AVB_PERSIST_MAX_OUTPUT_STREAMS] = {0};
  avb_persist_input_stream_journal_s in_rec[AVB_PERSIST_MAX_INPUT_STREAMS] = {0};
  avb_persist_output_stream_journal_s out_rec[AVB_PERSIST_MAX_OUTPUT_STREAMS] =
      {0};
  int replayed = 0;

  nvs_iterator_t it = NULL;
  err = nvs_entry_find_in_handle(handle, NVS_TYPE_BLOB, &it);
  while (err == ESP_OK && it) {
    nvs_entry_info_t info;
    if (nvs_entry_info(it, &info) == ESP_OK) {
      bool input = false;
      uint16_t index = 0;
      uint32_t seq = 0;
      if (avb_persist_parse_stream_journal_key(info.key, &input, &index,
                                               &seq)) {
        s_persist_journal_seq = seq > s_persist_journal_seq
                                    ? seq
                                    : s_persist_journal_seq;
        if (input && index < AVB_PERSIST_MAX_INPUT_STREAMS &&
            seq >= latest_in[index]) {
          size_t len = sizeof(in_rec[index]);
          if (nvs_get_blob(handle, info.key, &in_rec[index], &len) == ESP_OK &&
              len == sizeof(in_rec[index])) {
            latest_in[index] = seq;
            replayed++;
          }
        } else if (!input && index < AVB_PERSIST_MAX_OUTPUT_STREAMS &&
                   seq >= latest_out[index]) {
          size_t len = sizeof(out_rec[index]);
          if (nvs_get_blob(handle, info.key, &out_rec[index], &len) == ESP_OK &&
              len == sizeof(out_rec[index])) {
            latest_out[index] = seq;
            replayed++;
          }
        }
      }
    }
    err = nvs_entry_next(&it);
  }
  nvs_release_iterator(it);
  nvs_close(handle);

  for (int i = 0; i < state->num_input_streams &&
                  i < AVB_PERSIST_MAX_INPUT_STREAMS;
       i++) {
    if (!latest_in[i])
      continue;
    state->persist.input_streams[i] = in_rec[i].stream;
  }
  for (int i = 0; i < state->num_output_streams &&
                  i < AVB_PERSIST_MAX_OUTPUT_STREAMS;
       i++) {
    if (!latest_out[i])
      continue;
    state->persist.output_streams[i] = out_rec[i].stream;
    s_output_class_journaled[i] =
        out_rec[i].class_valid ? (out_rec[i].class_b ? 2 : 1) : 0;
    s_output_gen_journaled[i] =
        out_rec[i].id_gen_valid ? out_rec[i].id_gen + 1 : 0;
  }

  if (replayed || s_persist_journal_seq) {
    avbinfo("NVS: replayed stream journal through seq=%lu",
            (unsigned long)s_persist_journal_seq);
  }
  avb_persist_apply(state);
  /* Keep the journal bounded across sessions. */
  avb_persist_compact_stream_journal();
}

static void avb_persist_gather(avb_state_s *state) {
  avb_persistent_data_s *p = &state->persist;
  memset(p, 0, sizeof(*p));
  p->version = AVB_PERSIST_VERSION;

  /* Descriptor names */
  int n = AVB_NAME_COUNT < AVB_PERSIST_MAX_NAMES ? AVB_NAME_COUNT
                                                 : AVB_PERSIST_MAX_NAMES;
  memcpy(p->descriptor_names, state->descriptor_names, n * 64);

  /* Per-input-stream state (connection + format + streaming_wait) */
  int n_in = state->num_input_streams < AVB_PERSIST_MAX_INPUT_STREAMS
                 ? state->num_input_streams
                 : AVB_PERSIST_MAX_INPUT_STREAMS;
  for (int i = 0; i < n_in; i++) {
    avb_persist_input_stream_s *dst = &p->input_streams[i];
    const avb_listener_stream_s *src = &state->input_streams[i];
    memcpy(dst->talker_id, src->talker_id, 8);
    memcpy(dst->talker_uid, src->talker_uid, 2);
    memcpy(dst->controller_id, src->controller_id, 8);
    memcpy(dst->stream_format, &src->stream_format, 8);
    dst->connected = src->connected ? 1 : 0;
    dst->streaming_wait = src->stream_flags.streaming_wait ? 1 : 0;
    dst->class_b = src->stream_info_flags.class_b ? 1 : 0;
  }

  /* Per-output-stream state (format + presentation offset) */
  int n_out = state->num_output_streams < AVB_PERSIST_MAX_OUTPUT_STREAMS
                  ? state->num_output_streams
                  : AVB_PERSIST_MAX_OUTPUT_STREAMS;
  for (int i = 0; i < n_out; i++) {
    avb_persist_output_stream_s *dst = &p->output_streams[i];
    const avb_talker_stream_s *src = &state->output_streams[i];
    memcpy(dst->stream_format, &src->stream_format, 8);
    dst->presentation_time_offset_ns = src->presentation_time_offset_ns;
  }

  /* Controls */
  p->speaker_vol_db = state->ctrl_speaker_vol;
  p->mic_gain_db = state->ctrl_mic_gain;
  p->active_clock_source_index = state->media_clock.active_clock_source_index;
  /* The rate has its own key (AVB_NVS_RATE_KEY), written when it
   * changes: this snapshot can wait minutes while a stream runs. */
  p->audio_unit_sample_rate_hz = 0;
  p->pll_trim_ppm_q16 = state->media_clock.pll_converged_trim_q16;
  memcpy(p->pll_trim_btc_id, state->media_clock.pll_trim_btc_id,
         sizeof(p->pll_trim_btc_id));
  p->lite_config_flags = state->lite_config_flags;
}

/* Apply loaded persist data to current state */
static void avb_persist_apply(avb_state_s *state) {
  avb_persistent_data_s *p = &state->persist;

  /* Descriptor names */
  int n = AVB_NAME_COUNT < AVB_PERSIST_MAX_NAMES ? AVB_NAME_COUNT
                                                 : AVB_PERSIST_MAX_NAMES;
  memcpy(state->descriptor_names, p->descriptor_names, n * 64);

  /* Copy entity name and group name into their canonical locations too,
   * since the entity descriptor builder reads from there */
  if (state->descriptor_names[AVB_NAME_ENTITY][0])
    memcpy(state->own_entity.detail.entity_name,
           state->descriptor_names[AVB_NAME_ENTITY], 64);
  if (state->descriptor_names[AVB_NAME_GROUP][0])
    memcpy(state->own_entity.detail.group_name,
           state->descriptor_names[AVB_NAME_GROUP], 64);
  if (state->descriptor_names[AVB_NAME_AVB_INTERFACE][0])
    memcpy(state->avb_interface.object_name,
           state->descriptor_names[AVB_NAME_AVB_INTERFACE], 64);

  /* Per-input-stream state */
  int n_in = state->num_input_streams < AVB_PERSIST_MAX_INPUT_STREAMS
                 ? state->num_input_streams
                 : AVB_PERSIST_MAX_INPUT_STREAMS;
  for (int i = 0; i < n_in; i++) {
    const avb_persist_input_stream_s *src = &p->input_streams[i];
    avb_listener_stream_s *dst = &state->input_streams[i];
    uint8_t norm_format[8];
    memcpy(norm_format, src->stream_format, 8);
    bool format_ok =
        avb_persist_normalize_stream_format(state, false, i, norm_format);
    if (format_ok) {
      memcpy(&dst->stream_format, norm_format, 8);
    } else if (any_nonzero8(src->stream_format) ||
               any_nonzero8(src->talker_id)) {
      avbwarn("NVS: ignoring stream_input %d persist data; saved format is not "
              "supported by current descriptor",
              i);
      continue;
    }
    /* Overwrite the binding identity from persist unconditionally. The
     * latest applied source is authoritative: snapshot apply runs first,
     * journal replay then runs apply again with the latest journal record,
     * and a disconnect record carries zeroed talker_id by design. Gating
     * this copy on any_nonzero8(talker_id) would skip the clear and let
     * the snapshot's binding survive after a disconnect, causing
     * fast-connect to fire on the next boot. Do NOT restore `connected` —
     * stream_id, stream_dest_addr, and vlan_id are derived on reconnect
     * (not persisted), so setting connected=true here would make
     * GET_RX_STATE report "connected=1 with zero stream_id/dest", which
     * both violates Milan §5.5.3.6.16 and triggers a Hive enumeration
     * fatal. Fast-connect fires on any stream with a non-zero talker_id
     * and, on success, avb_connect_listener atomically sets
     * connected=true together with stream_id / stream_dest_addr.
     *
     * The post-apply "restored binding" log is emitted once at the end of
     * avb_persist_load, after the journal replay has had a chance to
     * override the snapshot, so the message reflects the final state. */
    memcpy(dst->talker_id, src->talker_id, 8);
    /* A talker that moved to its registered MAC is the same talker. */
    if (avb_registry_translate_entity_id(dst->talker_id))
      avbinfo("NVS: stream_input %d talker moved to its registered MAC", i);
    memcpy(dst->talker_uid, src->talker_uid, 2);
    memcpy(dst->controller_id, src->controller_id, 8);
    dst->stream_flags.streaming_wait = src->streaming_wait ? 1 : 0;
    dst->stream_info_flags.class_b = src->class_b ? 1 : 0;
  }

  /* Per-output-stream state */
  int n_out = state->num_output_streams < AVB_PERSIST_MAX_OUTPUT_STREAMS
                  ? state->num_output_streams
                  : AVB_PERSIST_MAX_OUTPUT_STREAMS;
  for (int i = 0; i < n_out; i++) {
    const avb_persist_output_stream_s *src = &p->output_streams[i];
    avb_talker_stream_s *dst = &state->output_streams[i];
    uint8_t norm_out_format[8];
    memcpy(norm_out_format, src->stream_format, 8);
    if (avb_persist_normalize_stream_format(state, true, i,
                                            norm_out_format)) {
      memcpy(&dst->stream_format, norm_out_format, 8);
    } else if (any_nonzero8(src->stream_format)) {
      avbwarn("NVS: ignoring stream_output %d persist data; saved format is "
              "not supported by current descriptor",
              i);
    }
    if (!any_nonzero8(src->stream_format)) {
      /* No earlier build saved this output (one added since, such as the
       * video output): its zero offset is not a setting. Keep the config
       * default. */
    } else if (p->version < 3 && src->presentation_time_offset_ns == 0) {
      /* v2 had this field but always saved zero as a placeholder. Keep the
       * config default for upgraded blobs. v3+ treats zero as a valid Milan
       * SET_MAX_TRANSIT_TIME value. */
    } else if (src->presentation_time_offset_ns <= 0x7FFFFFFFUL) {
      dst->presentation_time_offset_ns = src->presentation_time_offset_ns;
    }
  }

  /* Controls — apply if non-zero (default struct is zeroed) */
  if (p->speaker_vol_db != 0.0f || p->mic_gain_db != 0.0f) {
    int16_t vol_tenth = (int16_t)(p->speaker_vol_db * 10.0f);
    int16_t gain_tenth = (int16_t)(p->mic_gain_db * 10.0f);
    vol_tenth = avb_codec_quantize_tenth_db(&state->codec_ranges, false,
                                            vol_tenth);
    gain_tenth = avb_codec_quantize_tenth_db(&state->codec_ranges, true,
                                             gain_tenth);
    state->ctrl_speaker_vol = vol_tenth / 10.0f;
    state->ctrl_mic_gain = gain_tenth / 10.0f;
  }
  /* active_clock_source_index: 0 is a valid value (INTERNAL/gPTP), so we
   * always restore it — but only if the blob looks non-trivial. A freshly
   * zeroed persist struct would leave this at 0, which happens to be the
   * compile-time default anyway, so unconditional restore is safe. */
  state->media_clock.active_clock_source_index = p->active_clock_source_index;
  /* p->audio_unit_sample_rate_hz unused: see avb_persist_restore_rate */

  /* v4: preload the persisted media-clock trim so the APLL starts
   * near its converged operating point — streams have not started at
   * this point, so the step disturbs nobody. Zero = never converged
   * (also what an upgraded pre-v4 blob reads as). */
  if (p->pll_trim_ppm_q16 != 0) {
    /* Seed the live copy too — gather rebuilds persist from live
     * state, so an unseeded live field would zero the stored trim on
     * the next unrelated save. */
    state->media_clock.pll_converged_trim_q16 = p->pll_trim_ppm_q16;
    memcpy(state->media_clock.pll_trim_btc_id, p->pll_trim_btc_id,
           sizeof(state->media_clock.pll_trim_btc_id));
    avb_pll_preload_trim(state, p->pll_trim_ppm_q16);
  }

  /* v6: AVB Lite configuration as a controller last set it; older blobs
   * keep the build default. */
  if (p->version >= 6)
    state->lite_config_flags = p->lite_config_flags & LITE_CONFIG_FLAGS_KNOWN;
}

/* Boot brings the audio up at the build's rate. Put it back on the rate
 * a stream format last set before the saved formats are checked against
 * it: without this, a board set to 192 kHz came back at 48 kHz and
 * rewrote its 192 kHz formats to 48 kHz, leaving its peers on 192 kHz. */
static void avb_persist_restore_input_map(avb_state_s *state) {
  nvs_handle_t handle;
  if (nvs_open(AVB_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK)
    return;
  uint16_t map[AVB_INPUT_CLUSTER_CHANNELS];
  size_t size = sizeof(map);
  esp_err_t err = nvs_get_blob(handle, AVB_NVS_INPUT_MAP_KEY, map, &size);
  nvs_close(handle);
  if (err != ESP_OK || size != sizeof(map))
    return;
  for (int i = 0; i < AVB_INPUT_CLUSTER_CHANNELS; i++)
    state->input_map[i] = map[i];
  avbinfo("NVS: restored input mappings");
}

static void avb_persist_restore_rate(avb_state_s *state) {
  nvs_handle_t handle;
  if (nvs_open(AVB_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK)
    return;
  uint32_t rate = 0;
  esp_err_t err = nvs_get_u32(handle, AVB_NVS_RATE_KEY, &rate);
  nvs_close(handle);
  if (err != ESP_OK || rate == state->config.default_sample_rate)
    return;
  if (!state->codec_enabled ||
      !avb_sample_rate_supported(&state->supported_sample_rates, rate)) {
    avbwarn("NVS: saved sample rate %lu Hz not usable; staying at %lu Hz",
            (unsigned long)rate,
            (unsigned long)state->config.default_sample_rate);
    return;
  }
  if (avb_audio_set_rate(state, rate) == ESP_OK)
    avbinfo("NVS: restored sample rate %lu Hz", (unsigned long)rate);
}

/* After the stream formats are restored: the video source back in the
 * mode it was left in (an H.264 format does not name one), then in the
 * saved format's codec, and an MJPEG format's mode. */
static void avb_persist_restore_video(avb_state_s *state) {
  uint16_t index = AVB_VIDEO_OUTPUT_INDEX;
  if (!avb_cvf_registered() || index >= state->num_output_streams ||
      !avb_output_is_video(state, index))
    return;
  avb_talker_stream_s *video = &state->output_streams[index];
  uint8_t mode = 0xFF;
  nvs_handle_t handle;
  if (nvs_open(AVB_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
    nvs_get_u8(handle, AVB_NVS_VIDEO_MODE_KEY, &mode);
    nvs_close(handle);
  }
  const esp_avb_video_mode_t *modes;
  size_t mode_count = avb_cvf_modes(&modes);
  if (mode < mode_count && avb_cvf_select_mode(mode) != ESP_OK)
    avbwarn("NVS: video mode %u not restored", mode);
  if (avb_cvf_format_supported(&video->stream_format) &&
      avb_cvf_select_format(&video->stream_format) != ESP_OK)
    avbwarn("NVS: video format not restored");
  avb_cvf_current_format(&video->stream_format);
  if (mode_count > 0) {
    const esp_avb_video_mode_t *now = &modes[avb_cvf_mode()];
    avbinfo("NVS: video %s, %ux%u",
            video->stream_format.cvf.format_subtype ==
                    AVTP_CVF_FORMAT_SUBTYPE_H264
                ? "H.264"
                : "MJPEG",
            now->width, now->height);
  }
}

/* Load persistent data from NVS */
esp_err_t avb_persist_load(avb_state_s *state) {
  /* Ensure NVS is initialized */
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
      err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    err = nvs_flash_init();
  }
  avb_persist_load_stream_ids();
  if (err != ESP_OK) {
    avberr("NVS: flash init failed: %d", err);
    return err;
  }

  avb_persist_restore_rate(state);
  avb_persist_restore_input_map(state);

  bool need_reinit = false; /* true -> overwrite flash with a fresh current blob */

  nvs_handle_t handle;
  err = nvs_open(AVB_NVS_NAMESPACE, NVS_READONLY, &handle);
  if (err != ESP_OK) {
    avbinfo("NVS: no saved data (namespace not found) — initializing");
    need_reinit = true;
  } else {
    /* Zero the whole struct first so any fields that aren't present in
     * an older (shorter) stored blob stay zero after nvs_get_blob. */
    memset(&state->persist, 0, sizeof(state->persist));
    size_t stored_size = sizeof(avb_persistent_data_s);
    err = nvs_get_blob(handle, AVB_NVS_KEY, &state->persist, &stored_size);
    nvs_close(handle);

    if (err != ESP_OK) {
      avbinfo("NVS: no saved data (key not found) — initializing");
      need_reinit = true;
    } else if (state->persist.version < 2 ||
               state->persist.version > AVB_PERSIST_VERSION ||
               stored_size > sizeof(avb_persistent_data_s)) {
      /* Acceptance policy:
       *  - version < 2: legacy blob with config-derived array sizes.
       *  - version > current: written by newer firmware.
       *  - stored_size > sizeof(current): struct shrank/reshaped.
       * Forward-compat for stored_size < sizeof(current) is handled by
       * the append-only rule + memset above. */
      avbwarn("NVS: incompatible blob (size=%d ver=%d) — discarding and "
              "reinitializing",
              (int)stored_size, state->persist.version);
      memset(&state->persist, 0, sizeof(avb_persistent_data_s));
      need_reinit = true;
    } else {
      avb_persist_apply(state);
      avb_persist_replay_stream_journal(state);
      avbinfo("NVS: loaded persistent data (%d bytes, version %d)",
              (int)stored_size, state->persist.version);
      /* Single post-load summary of any persisted listener bindings.
       * Emitted here so the snapshot apply's tentative binding doesn't
       * log a "restored" line that the journal replay would later
       * silently invalidate (e.g. after a disconnect). */
      for (int i = 0; i < state->num_input_streams; i++) {
        if (any_nonzero8(state->input_streams[i].talker_id)) {
          avbinfo(
              "NVS: restored binding for stream_input %d (pending fast-connect)",
              i);
        }
      }
    }
  }

  /* Replace missing/stale blobs with a fresh current snapshot of current
   * state so the warning doesn't re-fire on every subsequent boot.
   * apply() guards against clobbering runtime defaults with zeros,
   * so it's safe to save here even if state is mostly default. */
  if (need_reinit) {
    avb_persist_save(state);
  }

  return err;
}

/* Write a pre-built persist blob to NVS. Pulled out of avb_persist_save
 * so the deferred persist task can flush a local snapshot without
 * holding the snapshot mutex during the slow flash I/O. */
static esp_err_t avb_persist_write_blob(const avb_persistent_data_s *blob) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(AVB_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK) {
    avberr("NVS: failed to open for writing: %d", err);
    return err;
  }
  err = nvs_set_blob(handle, AVB_NVS_KEY, blob, sizeof(*blob));
  if (err != ESP_OK) {
    avberr("NVS: failed to write: %d", err);
    nvs_close(handle);
    return err;
  }
  err = nvs_commit(handle);
  nvs_close(handle);
  avbinfo("NVS: saved persistent data (%d bytes)", (int)sizeof(*blob));
  return err;
}

/* Synchronous save — gather + write. Used only from the boot-time
 * first-init path (avb_persist_load). Hot-path callers should use
 * avb_persist_request_save instead. */
esp_err_t avb_persist_save(avb_state_s *state) {
  avb_persist_gather(state);
  return avb_persist_write_blob(&state->persist);
}

/* Hot-path API. Gather under the snapshot mutex (micro-second memcpy),
 * then set the dirty flag. The actual flash write happens later from
 * the persist task, so the caller never blocks on nvs_commit. */
static void avb_persist_gather_locked(avb_state_s *state) {
  if (state->persist_mutex) {
    xSemaphoreTake(state->persist_mutex, portMAX_DELAY);
    avb_persist_gather(state);
    xSemaphoreGive(state->persist_mutex);
  } else {
    /* Mutex not yet created (boot-time path before the persist task
     * has been spawned). Gather directly — single-threaded at this
     * point in startup so no race. */
    avb_persist_gather(state);
  }
}

void avb_persist_request_save(avb_state_s *state) {
  avb_persist_gather_locked(state);
  /* Stamp the 0→1 edge so the persist task can force a flush past the
   * streaming gate after AVB_PERSIST_FORCED_FLUSH_MSEC. Subsequent
   * marks before the task clears the flag don't reset the timer; lazy
   * ones never started it. */
  if (!state->persist_dirty || state->persist_lazy) {
    state->persist_dirty_since_tick = xTaskGetTickCount();
  }
  state->persist_lazy = false;
  state->persist_dirty = true;
}

/* A media-clock trim saved on every refinement (about every 6 min on
 * the mic) kept the snapshot dirty, so a forced flush stalled the
 * talker every 12 min and each listener starved for up to 18 ms. */
void avb_persist_request_lazy_save(avb_state_s *state) {
  avb_persist_gather_locked(state);
  if (!state->persist_dirty)
    state->persist_lazy = true;
  state->persist_dirty = true;
}

/* Dedicated low-priority task. Polls the dirty flag and flushes the
 * snapshot to flash when due. Clears the flag BEFORE the flash write
 * so any mark that lands during the write re-triggers on the next
 * poll (no lost updates). The flash write itself runs without the
 * snapshot mutex held — mutex only protects the brief memcpy of the
 * snapshot into a local buffer. */
void avb_persist_task(void *arg) {
  avb_state_s *state = (avb_state_s *)arg;
  avb_persistent_data_s snapshot;
  static avb_persist_stream_id_s stream_ids[AVB_PERSIST_MAX_INPUT_STREAMS];
  while (!state->stop) {
    vTaskDelay(pdMS_TO_TICKS(AVB_PERSIST_POLL_MSEC));
    if (!state->persist_dirty)
      continue;
    /* Gate NVS writes during any active audio streaming (input OR
     * output). Flash-cache-disable during an NVS write stalls ALL non-
     * IRAM code system-wide for 20-50 ms, which:
     *   - Listener path: starves the 1 ms drain timer calling
     *     i2s_channel_write → DAC underrun / audible glitch.
     *   - Talker path (AVB-OUT on core 1): busy-wait keeps cycling but
     *     the work portion (memcpy, i2s_channel_read, esp_eth_transmit
     *     helpers) isn't entirely IRAM — task stalls, listener sees a
     *     20-50 ms packet gap on the wire, blows Milan Class A's 2 ms
     *     max_transit_time.
     * Leaving persist_dirty set means we'll retry on the next poll;
     * the save goes through when streams stop. CRF-only streams are
     * also gated for safety since they still drive the PLL.
     *
     * Override: if the snapshot has already waited longer than
     * AVB_PERSIST_FORCED_FLUSH_MSEC, flush anyway so a device that
     * streams indefinitely still persists config eventually. Stream
     * bindings do NOT rely on this path — they meet the Milan
     * §5.5.3.6.17 durability guarantee via the 32-byte journal
     * appends at connect/disconnect; the snapshot holds only
     * non-critical config (volume, names, clock source), so a long
     * deferral is safe. See AVB_PERSIST_FORCED_FLUSH_MSEC. */
    bool out_streaming = false;
    for (size_t i = 0; i < state->num_output_streams; i++) {
      if (state->output_streams[i].streaming) {
        out_streaming = true;
        break;
      }
    }
    bool streaming = state->stream_in_active || out_streaming;
    /* Heavy ingress counts as streaming (a talker still sending after a
     * disconnect, or a stream flooded to this port): a flash write then
     * can latch the EMAC RX FIFO, see AVB_PERSIST_QUIET_US. */
    streaming = streaming || !avb_persist_ingress_quiet();
    if (streaming) {
      if (state->persist_lazy)
        continue;
      TickType_t age = xTaskGetTickCount() - state->persist_dirty_since_tick;
      if (age < pdMS_TO_TICKS(AVB_PERSIST_FORCED_FLUSH_MSEC)) {
        continue;
      }
      avbwarn("NVS: forcing flush past streaming gate (dirty for %u ms) — "
              "expect a brief audio/CRF glitch",
              (unsigned)(age * portTICK_PERIOD_MS));
    }
    /* Lazy first: a lazy mark between the two then still reads lazy. */
    state->persist_lazy = false;
    state->persist_dirty = false;
    xSemaphoreTake(state->persist_mutex, portMAX_DELAY);
    memcpy(&snapshot, &state->persist, sizeof(snapshot));
    memcpy(stream_ids, s_stream_ids, sizeof(stream_ids));
    xSemaphoreGive(state->persist_mutex);
    avb_persist_write_blob(&snapshot);
    avb_persist_write_stream_ids(stream_ids);
  }
  vTaskDelete(NULL);
}

/* Shared by both roles: the bridge build leaves out avtp.c. */
void stream_id_from_mac(eth_addr_t *mac_addr, uint8_t *stream_id, size_t uid) {
  // copy the mac address octets to the stream id and fill the remaining octects
  // with uid
  memcpy(stream_id, mac_addr, ETH_ADDR_LEN);
  memset(stream_id + ETH_ADDR_LEN, uid, UNIQUE_ID_LEN - ETH_ADDR_LEN);
}

uint32_t aaf_code_to_sample_rate(uint8_t code) {
  switch (code) {
  case aaf_pcm_sample_rate_8k:
    return 8000;
  case aaf_pcm_sample_rate_16k:
    return 16000;
  case aaf_pcm_sample_rate_24k:
    return 24000;
  case aaf_pcm_sample_rate_32k:
    return 32000;
  case aaf_pcm_sample_rate_44_1k:
    return 44100;
  case aaf_pcm_sample_rate_48k:
    return 48000;
  case aaf_pcm_sample_rate_88_2k:
    return 88200;
  case aaf_pcm_sample_rate_96k:
    return 96000;
  case aaf_pcm_sample_rate_176_4k:
    return 176400;
  case aaf_pcm_sample_rate_192k:
    return 192000;
  default:
    return 48000;
  }
}
