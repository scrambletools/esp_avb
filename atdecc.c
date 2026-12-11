/*
 * Copyright 2024-2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component
 *
 * This component provides an implementation of an AVB talker and listener.
 *
 * This file provides the required features of the ATDECC protocol.
 */

#include "avb.h"
#include "esp_cpu.h"
#include "ptp_status_path.h"
#ifdef CONFIG_ESP_AVB_ROLE_ENDPOINT_WIRELESS
#include "esp_wifi.h"
#endif
_Static_assert(AECP_MAX_AS_PATH_COUNT >= PTP_PATH_TRACE_MAX_CLOCKS + 1,
               "AS path response must hold the received path plus this clock");
_Static_assert(sizeof(aem_stream_desc_s) <= AEM_MAX_DESC_LEN,
               "stream descriptor with every format must fit descriptor_data");
#include "esp_timer.h" /* connected-listener liveness stamps */
#include "esp_random.h" /* fast-connect discovery delay */
#include <stddef.h>    /* offsetof */

static uint16_t
count_acmp_connected_talker_listeners(avb_talker_stream_s *stream);

int atdecc_dispatch_avtp_rx(avb_state_s *state, avtp_msgbuf_u *msg,
                            eth_addr_t *src_addr) {
  switch (msg->subtype) {
  case avtp_subtype_adp:
    return avb_process_adp(state, &msg->adp, src_addr);
  case avtp_subtype_aecp:
    return avb_process_aecp(state, &msg->aecp, src_addr);
  case avtp_subtype_acmp:
#if AVB_ENTITY_HAS_STREAMS
    return avb_process_acmp(state, &msg->acmp);
#else
    return OK; /* no streams to connect */
#endif
  default:
    return OK; /* not an ATDECC subtype — caller's default-case handles log */
  }
}

/* Set once ENTITY_DEPARTING has gone out before a restart. An advert in
 * the 300 ms after it had controllers find the entity again and read the
 * old image as the new one. */
static bool s_adp_departed;

int avb_send_adp_entity_available(avb_state_s *state) {
  if (s_adp_departed)
    return OK;
  adp_message_s msg;
  struct timespec ts;
  int ret;
  size_t body_size = 56; // ADP Entity Available message body length
  memset(&msg, 0, sizeof(msg));

  msg.header.subtype = avtp_subtype_adp;
  msg.header.msg_type = adp_msg_type_entity_available;
  msg.header.version = 0;
  msg.header.status_valtime = 10; // valid time: 20 seconds (Milan v1.3)
  msg.header.control_data_len = body_size;
  memcpy(&msg.entity, &state->own_entity.summary, sizeof(avb_entity_summary_s));
  memcpy(msg.gptp_btc_id, ptpd_status_source(&state->ptp_status)->btc_id, 8);
  msg.gptp_domain_num = 0;
  uint16_t current_config_index = 0;
  uint16_t identify_control_index = 0;
  uint16_t interface_index = 0;
  int_to_octets(&current_config_index, msg.current_config_index, 2);
  int_to_octets(&identify_control_index, msg.identify_control_index, 2);
  int_to_octets(&interface_index, msg.interface_index, 2);
  uint64_t association_id = state->config.association_id;
  int_to_octets(&association_id, msg.association_id, 8);

  uint16_t msg_len = 4 + body_size + 8; // header + body
  ret = avb_net_send(state, ethertype_avtp, &msg, msg_len, &ts);
  if (ret < 0) {
    avberr("send ADP Entity Available failed: %d", errno);
  }
  // Increment available index
  uint32_t index = octets_to_uint(state->own_entity.summary.available_index, 4);
  index++;
  int_to_octets(&index, state->own_entity.summary.available_index, 4);
  return ret;
}

/* ADP ENTITY_DEPARTING, before a restart, so controllers drop the entity
 * at once instead of waiting out its valid time. */
int avb_send_adp_entity_departing(avb_state_s *state) {
  adp_message_s msg;
  struct timespec ts;
  size_t body_size = 56;
  memset(&msg, 0, sizeof(msg));
  msg.header.subtype = avtp_subtype_adp;
  msg.header.msg_type = adp_msg_type_entity_departing;
  msg.header.status_valtime = 0;
  msg.header.control_data_len = body_size;
  memcpy(&msg.entity, &state->own_entity.summary, sizeof(avb_entity_summary_s));
  int ret = avb_net_send(state, ethertype_avtp, &msg, 4 + body_size + 8, &ts);
  if (ret < 0)
    avberr("send ADP Entity Departing failed: %d", errno);
  s_adp_departed = true;
  return ret;
}

/* OPERATION_STATUS (IEEE 1722.1-2021 command 0x0036) to the registered
 * controllers: an operation's progress in tenths of a percent, 1000 when
 * done, 0 when it failed. */
void avb_send_operation_status(avb_state_s *state, uint16_t descriptor_type,
                               uint16_t descriptor_index, uint16_t operation_id,
                               uint16_t percent) {
  aecp_operation_status_s status;
  memset(&status, 0, sizeof(status));
  status.common.header.subtype = avtp_subtype_aecp;
  status.common.header.msg_type = aecp_msg_type_aem_response;
  status.common.header.status_valtime = aecp_status_success;
  uint16_t cdl = sizeof(status) - AVTP_CDL_PREAMBLE_LEN;
  status.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  status.common.header.control_data_len = cdl & 0xFF;
  memcpy(status.common.target_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  status.aem.command_type = aecp_cmd_code_operation_status;
  int_to_octets(&descriptor_type, status.descriptor_type, 2);
  int_to_octets(&descriptor_index, status.descriptor_index, 2);
  int_to_octets(&operation_id, status.operation_id, 2);
  int_to_octets(&percent, status.percent_complete, 2);
  avb_unsol_notify(state, &status, sizeof(status), avb_unsol_kind_aem, NULL,
                   NULL);
}

int avb_send_aecp_cmd_get_stream_info(avb_state_s *state,
                                      unique_id_t *target_id) {
  aecp_get_stream_info_s msg;
  struct timespec ts;
  int ret;
  size_t body_size = 24; // AEC Get Stream Info message body length
  memset(&msg, 0, sizeof(msg));

  msg.common.header.subtype = avtp_subtype_aecp;
  msg.common.header.msg_type = aecp_msg_type_aem_command;
  msg.common.header.status_valtime = 8; // valid time: 16 seconds
  msg.common.header.control_data_len = body_size;
  memcpy(msg.common.target_entity_id, target_id, UNIQUE_ID_LEN);
  memcpy(msg.common.controller_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  size_t command_type = aecp_cmd_code_get_stream_info;
  int_to_octets(&command_type, &msg.aem.command_type, 2);
  int descriptor_type = aem_desc_type_stream_output;
  int_to_octets(&descriptor_type, msg.descriptor_type, 2);

  uint16_t msg_len = 4 + body_size; // header + body
  ret = avb_net_send(state, ethertype_avtp, &msg, msg_len, &ts);
  if (ret < 0) {
    avberr("send AECP Get Stream Info failed: %d", errno);
  }
  avbinfo("sent AECP Get Stream Info");
  return ret;
}

/* Build the GET_STREAM_INFO response for a command; 0 when the
 * descriptor does not exist. */
uint16_t avb_fill_rsp_get_stream_info(avb_state_s *state,
                                      aecp_get_stream_info_s *msg,
                                      aecp_get_stream_info_rsp_s *response) {
  uint16_t index = octets_to_uint(msg->descriptor_index, 2);
  uint16_t descriptor_type = octets_to_uint(msg->descriptor_type, 2);

  // set if input or output
  bool is_output = descriptor_type == aem_desc_type_stream_output;

  // check if the index is out of range
  if ((is_output && index >= state->num_output_streams) ||
      (!is_output && index >= state->num_input_streams)) {
    avberr("stream descriptor index out of range: %d", index);
    return 0;
  }

  memset(response, 0, sizeof(*response));
  memcpy(response, msg, sizeof(aecp_get_stream_info_s));
  response->common.header.msg_type = aecp_msg_type_aem_response;

  // populate the response message from the appropriate stream
  static const uint8_t zero_id[UNIQUE_ID_LEN] = {0};
  static const eth_addr_t zero_mac = {0};
  static const uint8_t zero_lat[4] = {0};

  if (is_output) {
    // output stream info
    avb_talker_stream_s *s = &state->output_streams[index];
    aem_stream_info_flags_s flags = s->stream_info_flags;
    flags.stream_id_valid = memcmp(s->stream_id, zero_id, UNIQUE_ID_LEN) != 0;
    flags.stream_format_valid = 1;
    flags.stream_dest_mac_valid =
        memcmp(s->stream_dest_addr, zero_mac, ETH_ADDR_LEN) != 0;
    flags.msrp_acc_lat_valid =
        memcmp(s->msrp_accumulated_latency, zero_lat, 4) != 0;
    flags.msrp_failure_valid = s->msrp_failure_code[0] != 0;
    flags.connected = count_acmp_connected_talker_listeners(s) > 0;
    memcpy(&response->stream.flags, &flags, sizeof(aem_stream_info_flags_s));
    memcpy(&response->stream.stream_format, &s->stream_format,
           sizeof(avtp_stream_format_s));
    memcpy(&response->stream.stream_id, &s->stream_id, UNIQUE_ID_LEN);
    memcpy(&response->stream.msrp_accumulated_latency,
           &s->msrp_accumulated_latency, 4);
    memcpy(&response->stream.dest_addr, &s->stream_dest_addr,
           sizeof(eth_addr_t));
    memcpy(&response->stream.msrp_failure_code, &s->msrp_failure_code, 2);
    memcpy(&response->vlan_id, &s->vlan_id, 2);
  } else {
    // input stream info
    avb_listener_stream_s *s = &state->input_streams[index];
    aem_stream_info_flags_s flags = s->stream_info_flags;
    /* From the fields, not the stored flags: a disconnect clears those
     * and a connect never sets them again. A superfast guess is not
     * valid until the probe confirms it. */
    flags.stream_id_valid =
        memcmp(s->stream_id, zero_id, UNIQUE_ID_LEN) != 0 && !s->provisional;
    flags.stream_vlan_id_valid =
        flags.stream_id_valid && octets_to_uint(s->vlan_id, 2) != 0;
    flags.stream_format_valid = 1;
    flags.stream_dest_mac_valid =
        memcmp(s->stream_dest_addr, zero_mac, ETH_ADDR_LEN) != 0;
    flags.msrp_acc_lat_valid =
        memcmp(s->msrp_accumulated_latency, zero_lat, 4) != 0;
    flags.msrp_failure_valid = s->msrp_failure_code[0] != 0;
    flags.connected = s->connected;
    flags.streaming_wait = memcmp(s->talker_id, zero_id, UNIQUE_ID_LEN) != 0 &&
                           s->stream_flags.streaming_wait;
    memcpy(&response->stream.flags, &flags, sizeof(aem_stream_info_flags_s));
    memcpy(&response->stream.stream_format, &s->stream_format,
           sizeof(avtp_stream_format_s));
    memcpy(&response->stream.stream_id, &s->stream_id, UNIQUE_ID_LEN);
    memcpy(&response->stream.msrp_accumulated_latency,
           &s->msrp_accumulated_latency, 4);
    memcpy(&response->stream.dest_addr, &s->stream_dest_addr,
           sizeof(eth_addr_t));
    memcpy(&response->stream.msrp_failure_code, &s->msrp_failure_code, 2);
    memcpy(&response->vlan_id, &s->vlan_id, 2);
  }

  uint16_t control_data_len =
      sizeof(aecp_get_stream_info_rsp_s) - AVTP_CDL_PREAMBLE_LEN;

  response->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  response->common.header.control_data_len = control_data_len & 0xFF;

  return sizeof(aecp_get_stream_info_rsp_s);
}

int avb_send_aecp_rsp_get_stream_info(avb_state_s *state,
                                      aecp_get_stream_info_s *msg,
                                      eth_addr_t *dest_addr) {
  struct timespec ts;
  aecp_get_stream_info_rsp_s response;
  uint16_t msg_len = avb_fill_rsp_get_stream_info(state, msg, &response);
  if (msg_len == 0)
    return ERROR;
  int ret = avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts,
                            dest_addr);
  if (ret < 0) {
    avberr("send AECP get stream info response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_set_stream_format(avb_state_s *state,
                                        aecp_stream_format_s *msg,
                                        eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  // set the message type to response
  msg->common.header.msg_type = aecp_msg_type_aem_response;

  uint16_t control_data_len =
      sizeof(aecp_stream_format_s) - AVTP_CDL_PREAMBLE_LEN;
  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  // send the response
  uint16_t msg_len = sizeof(aecp_stream_format_s);
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Set Stream Format response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_cmd_get_counters(avb_state_s *state, unique_id_t *target_id) {
  // not implemented
  return OK;
}

// may be sent as an unsolicited notification
int avb_send_aecp_rsp_get_counters(avb_state_s *state, aecp_get_counters_s *msg,
                                   eth_addr_t *dest_addr) {
  // not implemented
  return OK;
}

int avb_send_aecp_rsp_read_descr_entity(avb_state_s *state,
                                        aecp_read_descriptor_rsp_s *msg,
                                        eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;
  uint16_t control_data_len = sizeof(aecp_read_descriptor_rsp_s) -
                              sizeof(atdecc_header_s) - AEM_MAX_DESC_LEN;

  aem_entity_desc_s descriptor;
  memcpy(&descriptor, &state->own_entity, sizeof(aem_entity_desc_s));
  descriptor.detail.vendor_name_ref[1] = 12; // strings desc 1, string_4
  descriptor.detail.model_name_ref[1] = 13;  // strings desc 1, string_5

  memcpy(msg->descriptor_data, &state->own_entity, sizeof(aem_entity_desc_s));
  /* descriptor_type and descriptor_index (4 bytes) are already counted
   * in the initial control_data_len via sizeof(aecp_read_descriptor_rsp_s);
   * only add the descriptor body here. */
  control_data_len += sizeof(aem_entity_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

static int avb_video_size_control_index(avb_state_s *state);

int avb_send_aecp_rsp_read_descr_configuration(avb_state_s *state,
                                               aecp_read_descriptor_rsp_s *msg,
                                               eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;
  uint16_t control_data_len = sizeof(aecp_read_descriptor_rsp_s) -
                              sizeof(atdecc_header_s) - AEM_MAX_DESC_LEN;

  aem_config_desc_s config_desc = {0};

  // give it a name
  // 3bits for base_strings offset, 3bits for index in strings desc
  uint16_t localized_description = 0;
  int_to_octets(&localized_description, config_desc.localized_description, 2);

  // These are the top level descriptors that will be listed in the descriptor
  // counts. Eventually, the entire entity model should probably be stored in
  // state. Talker-only endpoints still expose one STREAM_INPUT for CRF media
  // clock, so include STREAM_INPUT whenever num_input_streams is non-zero.
  /* descriptor_counts enumerates only top-level descriptors per
   * IEEE 1722.1 §7.2.2. Nested descriptors are reached through the
   * parent's base+count fields and are NOT listed here:
   *   STRINGS                     via LOCALE.base_strings / number_of_strings
   *   STREAM_PORT_INPUT/OUTPUT    via AUDIO_UNIT.base_*_port /
   * number_of_*_ports AUDIO_CLUSTER / AUDIO_MAP   via STREAM_PORT.base_cluster
   * / base_map per-port CONTROLs           via STREAM_PORT.base_control /
   * number_of_controls
   */
  uint16_t descriptors[AEM_MAX_NUM_DESC];
  int i = 0;
#if !AVB_ENTITY_HAS_STREAMS
  /* A maintenance entity: no audio, streams, clocks or controls. */
  descriptors[i++] = aem_desc_type_avb_interface;
  descriptors[i++] = aem_desc_type_memory_object;
  descriptors[i++] = aem_desc_type_locale;
#else
  descriptors[i++] = aem_desc_type_audio_unit;
  if (state->num_input_streams > 0) {
    descriptors[i++] = aem_desc_type_stream_input;
  }
  if (state->config.talker) {
    descriptors[i++] = aem_desc_type_stream_output;
  }
  descriptors[i++] = aem_desc_type_avb_interface;
  descriptors[i++] = aem_desc_type_clock_source;
  descriptors[i++] = aem_desc_type_memory_object;
  descriptors[i++] = aem_desc_type_locale;
  descriptors[i++] = aem_desc_type_control;
  descriptors[i++] = aem_desc_type_clock_domain;
#endif
  uint16_t descriptor_counts_count = i;

  // build the descriptor
  for (int i = 0; i < descriptor_counts_count; i++) {
    aem_config_desc_count_s desc_count = {0};
    int_to_octets(&descriptors[i], desc_count.descriptor_type, 2);
    size_t count;
    switch (descriptors[i]) {
    case aem_desc_type_control:
      count = AEM_NUM_CONTROLS;
      if (avb_playout_delay_control_published(state))
        count++;
      if (avb_video_size_control_index(state) >= 0)
        count++;
      break;
    case aem_desc_type_stream_input:
      /* With listener enabled: AAF/61883 audio input plus CRF input.
       * Talker-only: CRF input only. */
      count = state->num_input_streams;
      break;
    case aem_desc_type_stream_output:
      count = state->num_output_streams;
      break;
    case aem_desc_type_clock_source:
      /* Clock source 0: gPTP (INTERNAL); clock source 1: CRF stream input */
      count = 2;
      break;
    case aem_desc_type_locale:
      count = AVB_LOCALIZED_LOCALE_COUNT;
      break;
    case aem_desc_type_memory_object:
      count = avb_memory_object_count(); /* logo, console log, crash dump */
      break;
    default:
      count = AEM_MAX_DESC_COUNT;
      break;
    }
    int_to_octets(&count, desc_count.count, 2);
    memcpy(&config_desc.descriptor_counts[i], &desc_count,
           sizeof(aem_config_desc_count_s));
  }

  int_to_octets(&descriptor_counts_count, config_desc.descriptor_counts_count,
                2);
  uint16_t offset = 74; // As defined in section 7.2.2
  int_to_octets(&offset, config_desc.descriptor_counts_offset, 2);
  memcpy(msg->descriptor_data, &config_desc, sizeof(aem_config_desc_s));
  /* descriptor_type and descriptor_index (4 bytes) are already counted
   * in the initial control_data_len; only add the descriptor body, minus
   * the unused slots in the descriptor_counts array. */
  control_data_len += sizeof(aem_config_desc_s) -
                      (4 * (AEM_MAX_NUM_DESC - descriptor_counts_count));

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_audio_unit(avb_state_s *state,
                                            aecp_read_descriptor_rsp_s *msg,
                                            eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;
  uint16_t control_data_len = sizeof(aecp_read_descriptor_rsp_s) -
                              sizeof(atdecc_header_s) - AEM_MAX_DESC_LEN;

  // data for the audio unit descriptor
  int localized_description = 1;
  /* STREAM_PORT counts — only audio streams have a port. The Milan CRF
   * media clock input/output feed the clock domain, not an audio map, so they
   * have no STREAM_PORT descriptors. Hence port counts stay at one audio port
   * per direction even though CRF adds another stream descriptor. */
  int num_input_ports = state->config.listener ? 1 : 0;
  int num_output_ports = state->config.talker ? 1 : 0;
  int sampling_rate = state->config.default_sample_rate;
  int offset = 144; // 144 for this version of AEM
  int sampling_rates_count = state->supported_sample_rates.num_rates;
  uint32_t sampling_rates[sampling_rates_count];
  for (int i = 0; i < sampling_rates_count; i++) {
    sampling_rates[i] = state->supported_sample_rates.sample_rates[i];
  }

  // create an audio unit descriptor
  aem_audio_unit_desc_s descriptor = {0};

  // populate the audio unit descriptor
  int_to_octets(&localized_description, descriptor.localized_description, 2);
  if (state->config.listener) {
    int_to_octets(&num_input_ports, descriptor.num_stream_input_ports, 2);
  }
  if (state->config.talker) {
    int_to_octets(&num_output_ports, descriptor.num_stream_output_ports, 2);
  }
  int_to_octets(&sampling_rate, descriptor.current_sampling_rate, 4);
  int_to_octets(&offset, descriptor.sampling_rate_offset, 2);
  int_to_octets(&sampling_rates_count, descriptor.sampling_rates_count, 2);
  for (int i = 0; i < sampling_rates_count; i++) {
    int_to_octets(&sampling_rates[i], (uint8_t *)&descriptor.sampling_rates[i],
                  4);
  }

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_audio_unit_desc_s));
  /* descriptor_type and descriptor_index (4 bytes) are already counted
   * in the initial control_data_len; only add the descriptor body, minus
   * the unused slots in the sampling_rates array. */
  control_data_len += sizeof(aem_audio_unit_desc_s) -
                      (sizeof(aem_sample_rate_t) *
                       (AEM_MAX_NUM_SAMPLE_RATES - sampling_rates_count));

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

// TODO: change to use the input_streams and output_streams arrays from the
// state also move the supported formats to the state
int avb_send_aecp_rsp_read_descr_stream(avb_state_s *state,
                                        aecp_read_descriptor_rsp_s *msg,
                                        eth_addr_t *dest_addr, bool is_output) {
  int ret = OK;
  struct timespec ts;
  uint16_t index = octets_to_uint(msg->descriptor_index, 2);

  // data for the stream input descriptor
  uint16_t localized_description = 4; // see below for strings
  avtp_stream_format_s current_format = {0};
  bool is_video_stream = is_output && avb_output_is_video(state, index);
  if (is_output) {
    localized_description = 5;
    if (index < AVB_MAX_NUM_OUTPUT_STREAMS)
      current_format = state->output_streams[index].stream_format;
    if (index == avb_get_crf_output_index(state)) {
      localized_description =
          18; // strings desc 2, string_2: CRF Media Clock Out
    } else if (is_video_stream) {
      localized_description = 26; // strings desc 3, string_2: Video Stream Out
    }
  } else {
    if (index < AVB_MAX_NUM_INPUT_STREAMS)
      current_format = state->input_streams[index].stream_format;
    if (index == avb_get_crf_input_index(state))
      localized_description = 17; // strings desc 2, string_1: CRF Media Clock In
  }
  /* The video output's TSpec is sized for its one class. */
  aem_stream_flags_s stream_flags = {0};
  stream_flags.class_a = !is_video_stream || !AVTP_CVF_CLASS_B;
  stream_flags.class_b = !is_video_stream || AVTP_CVF_CLASS_B;

  /* formats_offset is an offset from the start of the descriptor (which per
   * IEEE 1722.1 begins at the descriptor_type field, 4 bytes before the
   * object_name[] field where aem_stream_desc_s begins in memory). So the
   * on-wire value is offsetof within the struct plus 4. */
  int formats_offset = (int)offsetof(aem_stream_desc_s, formats) + 4;

  /* A stream supporting CRF must not also support AAF.
   * CRF input/output descriptors advertise only the IEEE 1722 CRF media-clock
   * format; audio streams advertise the direction-specific AAF/AM824 format
   * list built from avbconfig.h sample-rate arrays. */
  bool is_crf_stream =
      (!is_output && index == avb_get_crf_input_index(state)) ||
      (is_output && index == avb_get_crf_output_index(state));
  avtp_stream_format_s crf_format = {0};
  uint8_t crf_bytes[8];
  avb_crf_format_for_rate(state->config.default_sample_rate, crf_bytes);
  memcpy(&crf_format, crf_bytes, sizeof(crf_bytes));

  const avtp_stream_format_s *formats_list;
  int number_of_formats;
  if (is_crf_stream) {
    formats_list = &crf_format;
    number_of_formats = 1;
    current_format = crf_format;
  } else if (is_video_stream) {
    /* The video output lists only its source's formats. */
    number_of_formats = (int)avb_cvf_formats(&formats_list);
  } else if (is_output) {
    formats_list = state->supported_formats_out;
    number_of_formats = state->num_supported_formats_out;
  } else {
    formats_list = state->supported_formats_in;
    number_of_formats = state->num_supported_formats_in;
  }

  int buffer_length = 8; // 8ns ingress buffer
  int redundant_offset = formats_offset + 8 * number_of_formats;

  aem_stream_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_stream_desc_s));

  // populate the stream descriptor — copy persisted name if set
  int output_name_slot = avb_stream_output_name_slot(index);
  if (is_output && output_name_slot >= 0)
    memcpy(descriptor.object_name, state->descriptor_names[output_name_slot],
           64);
  else if (!is_output && index < AVB_MAX_NUM_INPUT_STREAMS)
    memcpy(descriptor.object_name,
           state->descriptor_names[AVB_NAME_STREAM_INPUT_0 + index], 64);
  int_to_octets(&localized_description, descriptor.localized_description, 2);
  int_to_octets(&stream_flags, (uint8_t *)&descriptor.stream_flags, 2);
  memcpy(&descriptor.current_format, &current_format,
         sizeof(avtp_stream_format_s));
  int_to_octets(&formats_offset, descriptor.formats_offset, 2);
  int_to_octets(&number_of_formats, descriptor.number_of_formats, 2);
  int_to_octets(&buffer_length, descriptor.buffer_length, 4);
  int_to_octets(&redundant_offset, descriptor.redundant_offset, 2);
  memcpy(&descriptor.formats, formats_list,
         sizeof(avtp_stream_format_s) * number_of_formats);

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_stream_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_stream_desc_s) -
      (AEM_MAX_NUM_FORMATS - number_of_formats) *
          sizeof(avtp_stream_format_s); // resize for actual number of formats

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

/* Update AVB interface descriptor with current PTP status */
void avb_update_avb_interface_from_ptp(avb_state_s *state) {
  const clock_info_s *source = ptpd_status_source(&state->ptp_status);
  memcpy(state->avb_interface.clock_identity,
         state->ptp_status.own_identity_info.id, sizeof(unique_id_t));
  state->avb_interface.priority1 =
      source->priority1;
  state->avb_interface.clock_class =
      source->clockclass;
  uint16_t oslv = source->variance;
  int_to_octets(&oslv, state->avb_interface.offset_scaled_log_variance, 2);
  state->avb_interface.clock_accuracy =
      source->accuracy;
  state->avb_interface.priority2 =
      source->priority2;
}

int avb_send_aecp_rsp_read_descr_avb_interface(avb_state_s *state,
                                               aecp_read_descriptor_rsp_s *msg,
                                               eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  // copy the avb interface descriptor from state
  aem_avb_interface_desc_s descriptor = state->avb_interface;

  // set localized description string reference
  uint16_t localized_description =
      state->port[0].medium == avb_port_medium_wifi_ftm ? 22 : 6;
  int_to_octets(&localized_description, descriptor.localized_description, 2);

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_avb_interface_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_avb_interface_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_clock_source(avb_state_s *state,
                                              aecp_read_descriptor_rsp_s *msg,
                                              eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;
  uint16_t index = octets_to_uint(msg->descriptor_index, 2);

  aem_clock_source_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_clock_source_desc_s));

  if (index == 1) {
    /* Clock source 1: CRF media clock input stream. */
    int localized_description = 17; /* strings desc 2, string_1 */
    uint16_t source_type = aem_clock_source_type_input_stream;
    uint16_t location_type = aem_desc_type_stream_input;
    uint16_t location_index = avb_get_crf_input_index(state);
    int_to_octets(&localized_description, descriptor.localized_description, 2);
    int_to_octets(&source_type, descriptor.clock_source_type, 2);
    int_to_octets(&location_type, &descriptor.clock_source_location_type, 2);
    int_to_octets(&location_index, &descriptor.clock_source_location_index, 2);
    /* clock_source_id stays zero for stream-derived source */
  } else {
    /* Clock source 0: gPTP (INTERNAL), sourced from AVB interface */
    int localized_description = 11; /* strings desc 1, string_3 */
    uint16_t location_type = aem_desc_type_audio_unit;
    int_to_octets(&localized_description, descriptor.localized_description, 2);
    memcpy(&descriptor.clock_source_id,
           ptpd_status_source(&state->ptp_status)->btc_id, sizeof(unique_id_t));
    int_to_octets(&location_type, &descriptor.clock_source_location_type, 2);
  }

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_clock_source_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_clock_source_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_memory_obj(avb_state_s *state,
                                            aecp_read_descriptor_rsp_s *msg,
                                            eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  uint16_t index = octets_to_uint(msg->descriptor_index, 2);
  avb_memory_object_kind_t kind = avb_memory_object_kind(index);
  if (kind == avb_memory_object_none) {
    msg->common.header.status_valtime = aecp_status_no_such_descriptor;
    uint16_t cdl = sizeof(aecp_read_descriptor_s) - AVTP_CDL_PREAMBLE_LEN;
    msg->common.header.control_data_len_h = (cdl >> 8) & 0x07;
    msg->common.header.control_data_len = cdl & 0xFF;
    return avb_net_send_to(state, ethertype_avtp, msg,
                           sizeof(aecp_read_descriptor_s), &ts, dest_addr);
  }

  aem_memory_object_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_memory_object_desc_s));

  if (kind == avb_memory_object_firmware ||
      kind == avb_memory_object_coprocessor_firmware) {
    /* The firmware image: the inactive OTA slot (avbfw.c), or the
     * coprocessor's, staged in PSRAM (avbcpfw.c). */
    bool own = kind == avb_memory_object_firmware;
    const char *name = "Firmware";
    uint64_t base = AVB_FIRMWARE_OBJECT_BASE;
    uint64_t length = 0, max_length = 0;
    if (own) {
      length = avb_fw_object_length();
      max_length = avb_fw_object_max_length();
    }
#if CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT
    if (!own) {
      name = avb_cpfw_object_name();
      base = AVB_COPROCESSOR_FW_OBJECT_BASE;
      length = avb_cpfw_object_length();
      max_length = avb_cpfw_object_max_length();
    }
#endif
    size_t name_length = strlen(name);
    if (name_length > sizeof(descriptor.object_name))
      name_length = sizeof(descriptor.object_name);
    memcpy(descriptor.object_name, name, name_length);
    uint16_t no_string = 0xFFFF;
    uint16_t object_type = aem_memory_obj_type_firmware_image;
    int_to_octets(&no_string, descriptor.localized_description, 2);
    int_to_octets(&object_type, &descriptor.memory_object_type, 2);
    int_to_octets(&base, descriptor.start_address, 8);
    int_to_octets(&length, descriptor.length, 8);
    int_to_octets(&max_length, descriptor.maximum_length, 8);
    int_to_octets(&max_length, descriptor.maximum_segment_length, 8);
  } else if (kind == avb_memory_object_log ||
             kind == avb_memory_object_crash) {
    /* The console log (avblog.c) or the crash dump (avbcrash.c). */
    bool is_log = kind == avb_memory_object_log;
    const char *name = is_log ? "Console log" : "Crash dump";
    memcpy(descriptor.object_name, name, strlen(name));
    uint16_t no_string = 0xFFFF;
    uint16_t object_type = is_log ? aem_memory_obj_type_log_object
                                  : aem_memory_obj_type_crash_dump;
    uint64_t base = is_log ? AVB_LOG_OBJECT_BASE : AVB_CRASH_OBJECT_BASE;
    uint64_t length =
        is_log ? avb_log_object_length() : avb_crash_object_length();
    uint64_t max_length =
        is_log ? avb_log_object_max_length() : avb_crash_object_max_length();
    int_to_octets(&no_string, descriptor.localized_description, 2);
    int_to_octets(&object_type, &descriptor.memory_object_type, 2);
    int_to_octets(&base, descriptor.start_address, 8);
    int_to_octets(&length, descriptor.length, 8);
    int_to_octets(&max_length, descriptor.maximum_length, 8);
    int_to_octets(&max_length, descriptor.maximum_segment_length, 8);
  } else {
    /* Memory object 0: the entity logo. */
    int localized_description = 8; // strings desc 1, string_0
    uint16_t object_type = aem_memory_obj_type_png_entity;
    int_to_octets(&localized_description, descriptor.localized_description, 2);
    int_to_octets(&object_type, &descriptor.memory_object_type, 2);
    int_to_octets(&state->logo_start, &descriptor.start_address[4], 4);
    int_to_octets(&state->logo_length, &descriptor.length[4], 4);
    int_to_octets(&state->logo_length, &descriptor.maximum_length[4], 4);
    uint32_t max_segment = 400; /* safe limit for single AECP frame */
    int_to_octets(&max_segment, &descriptor.maximum_segment_length[4], 4);
  }

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_memory_object_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_memory_object_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_locale(avb_state_s *state,
                                        aecp_read_descriptor_rsp_s *msg,
                                        eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  uint16_t index = octets_to_uint(msg->descriptor_index, 2);
  if (index >= AVB_LOCALIZED_LOCALE_COUNT) {
    avberr("locale descriptor index out of range: %d", index);
    return ERROR;
  }

  const avb_locale_strings_s *locale = &AVB_LOCALIZED_STRINGS[index];
  uint16_t number_of_strings = AVB_LOCALIZED_STRINGS_DESCRIPTORS;
  uint16_t base_strings = index * AVB_LOCALIZED_STRINGS_DESCRIPTORS;

  aem_locale_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_locale_desc_s));

  memcpy(&descriptor.locale_identifier, locale->locale_identifier,
         strlen(locale->locale_identifier));
  int_to_octets(&number_of_strings, &descriptor.number_of_strings, 2);
  int_to_octets(&base_strings, &descriptor.base_strings, 2);

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_locale_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_locale_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_strings(avb_state_s *state,
                                         aecp_read_descriptor_rsp_s *msg,
                                         eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  uint16_t index = octets_to_uint(msg->descriptor_index, 2);
  uint16_t locale_index = index / AVB_LOCALIZED_STRINGS_DESCRIPTORS;
  uint16_t strings_index = index % AVB_LOCALIZED_STRINGS_DESCRIPTORS;
  if (locale_index >= AVB_LOCALIZED_LOCALE_COUNT) {
    avberr("strings descriptor index out of range: %d", index);
    return ERROR;
  }

  const avb_locale_strings_s *locale = &AVB_LOCALIZED_STRINGS[locale_index];

  aem_strings_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_strings_desc_s));

  uint8_t *dst[AVB_LOCALIZED_STRINGS_PER_DESCRIPTOR] = {
      descriptor.string_0, descriptor.string_1, descriptor.string_2,
      descriptor.string_3, descriptor.string_4, descriptor.string_5,
      descriptor.string_6};
  for (int i = 0; i < AVB_LOCALIZED_STRINGS_PER_DESCRIPTOR; i++) {
    const char *src = locale->strings[strings_index][i];
    /* Strings descriptor 1, entries 4/5 are vendor/model names supplied by
     * the runtime config rather than compile-time macros. */
    if (strings_index == 1 && i == 4 && state->config.vendor_name)
      src = state->config.vendor_name;
    else if (strings_index == 1 && i == 5 && state->config.model_name)
      src = state->config.model_name;
    if (src && src[0])
      memcpy(dst[i], src, strlen(src));
  }

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_strings_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_strings_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_stream_port(avb_state_s *state,
                                             aecp_read_descriptor_rsp_s *msg,
                                             eth_addr_t *dest_addr,
                                             bool is_output) {
  int ret = OK;
  struct timespec ts;

  /* One cluster per port. The input port maps dynamically, so it has no
   * AUDIO_MAP (Milan v1.3 5.3.3.9); the output port keeps its static
   * map, AUDIO_MAP 0. */
  uint16_t num_clusters = 1;
  uint16_t num_maps = is_output ? 1 : 0;

  aem_stream_port_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_stream_port_desc_s));

  int_to_octets(&num_clusters, &descriptor.number_of_clusters, 2);
  int_to_octets(&num_maps, &descriptor.number_of_maps, 2);
  if (is_output) // the output port's cluster follows the input port's
    descriptor.base_cluster[1] = 1;

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_stream_port_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_stream_port_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_audio_cluster(avb_state_s *state,
                                               aecp_read_descriptor_rsp_s *msg,
                                               eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  // data for the stream input descriptor
  int localized_description = 2; // strings desc 0, string_1
  /* signal_type/signal_index name the cluster's audio source per
   * IEEE 1722.1 §7.2.17. Input cluster receives from a STREAM_INPUT;
   * output cluster's source is the AUDIO_UNIT (audio_unit → cluster
   * → stream). aem_desc_type_invalid here marks an unconnected
   * cluster and is rejected by spec-strict controllers. */
  aem_desc_type_t signal_type = aem_desc_type_stream_input;
  uint16_t signal_index = 0;
  uint16_t num_channels = AVB_INPUT_CLUSTER_CHANNELS;
  if (msg->descriptor_index[1] == 1) { // index 1 used for output port
    localized_description = 3;         // strings desc 0, string_2
    signal_type = aem_desc_type_audio_unit;
    num_channels = state->config.output_channels_usable;
  }
  // TODO: may need to change depending on 61883 vs aaf
  aem_audio_cluster_format_t cluster_format = aem_audio_cluster_format_mbla;

  aem_audio_cluster_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_audio_cluster_desc_s));

  int_to_octets(&localized_description, descriptor.localized_description, 2);
  int_to_octets(&cluster_format, descriptor.format, 2);
  int_to_octets(&num_channels, descriptor.channel_count, 2);
  int_to_octets(&signal_type, descriptor.signal_type, 2);
  int_to_octets(&signal_index, descriptor.signal_index, 2);

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_audio_cluster_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_audio_cluster_desc_s);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_audio_map(avb_state_s *state,
                                           aecp_read_descriptor_rsp_s *msg,
                                           eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  /* The output port's static map, the only AUDIO_MAP. */
  uint16_t mappings_offset = 8; // Required by spec
  uint16_t num_mappings = state->config.output_channels_usable;
  aem_audio_mapping_s mappings[num_mappings];
  for (uint16_t i = 0; i < num_mappings; i++) {
    aem_audio_mapping_s mapping = {0};
    int_to_octets(&i, mapping.mapping_stream_channel, 2);
    int_to_octets(&i, mapping.mapping_cluster_channel, 2);
    mappings[i] = mapping;
  }

  aem_audio_map_desc_s descriptor = {0};

  int_to_octets(&mappings_offset, &descriptor.mappings_offset, 2);
  int_to_octets(&num_mappings, &descriptor.number_of_mappings, 2);
  memcpy(descriptor.mappings, mappings,
         num_mappings * sizeof(aem_audio_mapping_s));

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_audio_map_desc_s));

  /* Trim unused mapping slots so the on-wire descriptor length matches
   * 8 * number_of_mappings — strict controllers cross-check
   * (control_data_len - preamble - 4) and reject the descriptor when
   * trailing zero slots make those disagree. */
  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_audio_map_desc_s) -
      sizeof(aem_audio_mapping_s) * (AEM_MAX_NUM_MAPPINGS - num_mappings);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

/* The playout delay CONTROL's control_type and value type, set up with
 * avb_playout_delay_control_published() below. */
static uint8_t s_playout_control_type[8];
static uint16_t playout_delay_value_type(bool known);

/* The Video size CONTROL (scrambletools/registry 8C:1F:64:36:C1:00:00:02):
 * on a talker whose video source has more than one mode, after the fixed
 * controls and the playout delay. A CONTROL_SELECTOR_UINT16 whose options
 * are the modes' heights; it picks the source's mode for both codecs. An
 * MJPEG stream format names a mode too, so each change moves the other,
 * and controllers hear of both. */
#define AEM_CONTROL_SELECTOR_UINT16 0x000d
static const uint8_t s_video_size_control_type[8] = {0x8c, 0x1f, 0x64, 0x36,
                                                     0xc1, 0x00, 0x00, 0x02};

/* The Video size CONTROL's index, -1 when it is not published. */
static int avb_video_size_control_index(avb_state_s *state) {
  const esp_avb_video_mode_t *modes;
  if (!state->config.talker || avb_cvf_modes(&modes) < 2 ||
      AVB_VIDEO_OUTPUT_INDEX >= state->num_output_streams ||
      !avb_output_is_video(state, AVB_VIDEO_OUTPUT_INDEX))
    return -1;
  return AEM_NUM_CONTROLS +
         (avb_playout_delay_control_published(state) ? 1 : 0);
}

static uint16_t avb_video_size_now(void) {
  const esp_avb_video_mode_t *modes;
  return avb_cvf_modes(&modes) > 0 ? modes[avb_cvf_mode()].height : 0;
}

static void avb_video_size_control_desc(aem_control_desc_s *descriptor) {
  const esp_avb_video_mode_t *modes;
  size_t count = avb_cvf_modes(&modes);
  static const char name[] = "Video size";
  memcpy(descriptor->object_name, name, sizeof(name) - 1);
  uint16_t no_string = 0xFFFF;
  int_to_octets(&no_string, descriptor->localized_description, 2);
  uint16_t value_type = AEM_CONTROL_SELECTOR_UINT16;
  int_to_octets(&value_type, descriptor->control_value_type, 2);
  memcpy(descriptor->control_type, s_video_size_control_type, 8);
  /* What it sets: the video STREAM_OUTPUT. */
  uint16_t signal_type = aem_desc_type_stream_output;
  uint16_t signal_index = AVB_VIDEO_OUTPUT_INDEX;
  int_to_octets(&signal_type, descriptor->signal_type, 2);
  int_to_octets(&signal_index, descriptor->signal_index, 2);
  uint16_t options = (uint16_t)count;
  int_to_octets(&options, descriptor->number_of_values, 2);
  /* value_details for a selector (§7.3.6.2): current, default, each
   * option, then the unit; no string reference. */
  uint8_t *v = descriptor->value_details;
  uint16_t current = modes[avb_cvf_mode()].height;
  uint16_t preset = modes[avb_cvf_start_mode()].height;
  int_to_octets(&current, v, 2);
  int_to_octets(&preset, v + 2, 2);
  for (size_t i = 0; i < count; i++) {
    uint16_t height = modes[i].height;
    int_to_octets(&height, v + 4 + 2 * i, 2);
  }
  v[4 + 2 * count] = 0x00; /* multiplier 0 */
  v[5 + 2 * count] = 0x00; /* code: UNITLESS */
}

/* A stream format the entity changed itself (the Video size CONTROL
 * moved an MJPEG output's size), reported as an unsolicited
 * SET_STREAM_FORMAT response. */
static void avb_send_aecp_unsol_stream_format(avb_state_s *state,
                                              uint16_t index) {
  aecp_stream_format_s rsp;
  memset(&rsp, 0, sizeof(rsp));
  rsp.common.header.subtype = avtp_subtype_aecp;
  rsp.common.header.msg_type = aecp_msg_type_aem_response;
  rsp.common.header.status_valtime = aecp_status_success;
  uint16_t cdl = sizeof(rsp) - AVTP_CDL_PREAMBLE_LEN;
  rsp.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  rsp.common.header.control_data_len = cdl & 0xFF;
  memcpy(rsp.common.target_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  rsp.aem.command_type = aecp_cmd_code_set_stream_format;
  uint16_t descriptor_type = aem_desc_type_stream_output;
  int_to_octets(&descriptor_type, rsp.descriptor_type, 2);
  int_to_octets(&index, rsp.descriptor_index, 2);
  memcpy(&rsp.stream_format, &state->output_streams[index].stream_format,
         sizeof(rsp.stream_format));
  avb_unsol_notify(state, &rsp, sizeof(rsp), avb_unsol_kind_aem, NULL, NULL);
}

/* A two-octet control the entity changed itself, as an unsolicited
 * SET_CONTROL response. */
static void avb_send_aecp_unsol_control_u16(avb_state_s *state,
                                            uint16_t index, uint16_t value) {
  struct __attribute__((packed)) {
    aecp_aem_short_s aem;
    uint8_t value[2];
  } rsp;
  memset(&rsp, 0, sizeof(rsp));
  rsp.aem.common.header.subtype = avtp_subtype_aecp;
  rsp.aem.common.header.msg_type = aecp_msg_type_aem_response;
  rsp.aem.common.header.status_valtime = aecp_status_success;
  uint16_t cdl = sizeof(rsp) - AVTP_CDL_PREAMBLE_LEN;
  rsp.aem.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  rsp.aem.common.header.control_data_len = cdl & 0xFF;
  memcpy(rsp.aem.common.target_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  rsp.aem.aem.command_type = aecp_cmd_code_set_control;
  uint16_t descriptor_type = aem_desc_type_control;
  int_to_octets(&descriptor_type, rsp.aem.descriptor_type, 2);
  int_to_octets(&index, rsp.aem.descriptor_index, 2);
  int_to_octets(&value, rsp.value, 2);
  avb_unsol_notify(state, &rsp, sizeof(rsp), avb_unsol_kind_aem, NULL, NULL);
}

/* SET_CONTROL on the Video size CONTROL: the mode with that height, with
 * the video stream stopped. An MJPEG output's format follows, saved and
 * reported. */
static uint8_t avb_set_video_size(avb_state_s *state, uint16_t height,
                                  bool *changed) {
  const esp_avb_video_mode_t *modes;
  size_t count = avb_cvf_modes(&modes);
  size_t mode = 0;
  while (mode < count && modes[mode].height != height)
    mode++;
  *changed = false;
  if (mode == count)
    return aecp_status_bad_arguments;
  if (mode == avb_cvf_mode())
    return aecp_status_success;
  avb_talker_stream_s *video = &state->output_streams[AVB_VIDEO_OUTPUT_INDEX];
  if (video->streaming) {
    avbwarn("SET_CONTROL: Video size refused, the video stream is running");
    return aecp_status_stream_is_running;
  }
  if (avb_cvf_select_mode((uint8_t)mode) != ESP_OK)
    return aecp_status_entity_misbehaving;
  *changed = true;
  avtp_stream_format_s now;
  avb_cvf_current_format(&now);
  bool format_changed =
      memcmp(&now, &video->stream_format, sizeof(now)) != 0;
  memcpy(&video->stream_format, &now, sizeof(now));
  avb_persist_save_video_mode(state);
  if (format_changed) {
    avb_persist_append_output_stream(state, AVB_VIDEO_OUTPUT_INDEX);
    avb_send_aecp_unsol_stream_format(state, AVB_VIDEO_OUTPUT_INDEX);
  }
  avbinfo("SET_CONTROL: Video size = %u lines, %ux%u", height,
          modes[mode].width, modes[mode].height);
  return aecp_status_success;
}

/* Send AECP response get descriptor for control message
 * Supports: 0=IDENTIFY, 1=Speaker Volume (listener), 2=Mic Gain (talker),
 * 3=Test Tone (talker), 4=Playout Delay (listener, when published)
 */
int avb_send_aecp_rsp_read_descr_control(avb_state_s *state,
                                         aecp_read_descriptor_rsp_s *msg,
                                         eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;
  uint16_t index = octets_to_uint(msg->descriptor_index, 2);

  aem_control_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_control_desc_s));

  uint16_t values_offset = 104; // Required by spec
  uint16_t num_values = 1;
  uint16_t signal_type = aem_desc_type_invalid;
  int_to_octets(&values_offset, &descriptor.values_offset, 2);
  int_to_octets(&num_values, &descriptor.number_of_values, 2);
  int_to_octets(&signal_type, &descriptor.signal_type, 2);

  int video_size = avb_video_size_control_index(state);
  if (video_size >= 0 && index == (uint16_t)video_size)
    avb_video_size_control_desc(&descriptor);
  else
    switch (index) {
  case 0: { /* IDENTIFY */
    int localized_description = 9;
    uint16_t control_value_type = 1; // CONTROL_LINEAR_UINT8
    uint8_t control_type[8] = {0x90, 0xe0, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x01};
    aem_identify_control_value_s control_values = {
        .values = {0, 255, 255, 0, 0},
        .units = {0},
        .string_ref = {0, 21},
    };
    memcpy(descriptor.object_name, state->descriptor_names[AVB_NAME_CONTROL_0],
           64);
    int_to_octets(&localized_description, descriptor.localized_description, 2);
    int_to_octets(&control_value_type, descriptor.control_value_type, 2);
    memcpy(descriptor.control_type, control_type, 8);
    memcpy(descriptor.value_details, &control_values,
           sizeof(aem_identify_control_value_s));
    break;
  }
  case 1: { /* Speaker Volume (GAIN control type) */
    if (!state->config.listener) {
      avbwarn("Control index 1 (volume) not available: listener not enabled");
      return OK;
    }
    int localized_desc_vol = 14;     /* strings desc 1, string_6 */
    uint16_t control_value_type = 2; // CONTROL_LINEAR_INT16
    uint8_t control_type[8] = {0x90, 0xe0, 0xf0, 0x00,
                               0x00, 0x00, 0x00, 0x04}; // GAIN
    memcpy(descriptor.object_name, state->descriptor_names[AVB_NAME_CONTROL_1],
           64);
    int_to_octets(&localized_desc_vol, descriptor.localized_description, 2);
    int_to_octets(&control_value_type, descriptor.control_value_type, 2);
    memcpy(descriptor.control_type, control_type, 8);
    /* value_details: min(2) max(2) step(2) default(2) current(2) unit(2)
     * string(2) = 14 bytes per IEEE 1722.1 Table 7-39 */
    /* value_details order per §7.3.6.2: min, max, step, default, current,
     * unit, string_ref — each field is 2 bytes for CONTROL_LINEAR_INT16 */
    codec_control_range_s *r = &state->codec_ranges;
    int16_t current = (int16_t)(state->ctrl_speaker_vol * 10.0f);
    uint8_t *v = descriptor.value_details;
    int_to_octets(&r->vol_min_tenth_db, v + 0, 2);
    int_to_octets(&r->vol_max_tenth_db, v + 2, 2);
    int_to_octets(&r->vol_step_tenth_db, v + 4, 2);
    int_to_octets(&r->vol_default_tenth_db, v + 6, 2);
    int_to_octets(&current, v + 8, 2);
    /* units: multiplier=-1 (0xFF), code=0xB0 (DB) */
    v[10] = 0xFF;                   /* multiplier */
    v[11] = 0xB0;                   /* code: DB */
    uint16_t value_string_ref = 19; /* strings desc 2, string_3: Volume */
    int_to_octets(&value_string_ref, v + 12, 2);
    break;
  }
  case 2: { /* Mic Gain (GAIN control type) */
    if (!state->config.talker) {
      avbwarn("Control index 2 (mic gain) not available: talker not enabled");
      return OK;
    }
    int localized_desc_gain = 16;    /* strings desc 2, string_0 */
    uint16_t control_value_type = 2; // CONTROL_LINEAR_INT16
    uint8_t control_type[8] = {0x90, 0xe0, 0xf0, 0x00,
                               0x00, 0x00, 0x00, 0x04}; // GAIN
    memcpy(descriptor.object_name, state->descriptor_names[AVB_NAME_CONTROL_2],
           64);
    int_to_octets(&localized_desc_gain, descriptor.localized_description, 2);
    int_to_octets(&control_value_type, descriptor.control_value_type, 2);
    memcpy(descriptor.control_type, control_type, 8);
    codec_control_range_s *r = &state->codec_ranges;
    int16_t current = (int16_t)(state->ctrl_mic_gain * 10.0f);
    uint8_t *v = descriptor.value_details;
    int_to_octets(&r->gain_min_tenth_db, v + 0, 2);
    int_to_octets(&r->gain_max_tenth_db, v + 2, 2);
    int_to_octets(&r->gain_step_tenth_db, v + 4, 2);
    int_to_octets(&r->gain_default_tenth_db, v + 6, 2);
    int_to_octets(&current, v + 8, 2);
    v[10] = 0xFF;
    v[11] = 0xB0;
    uint16_t value_string_ref = 20; /* strings desc 2, string_4: Gain */
    int_to_octets(&value_string_ref, v + 12, 2);
    break;
  }
  case AEM_CONTROL_TEST_TONE: { /* Test Tone (ENABLE control type) */
    if (!state->config.talker) {
      avbwarn("Control index 3 (test tone) not available: talker not enabled");
      return OK;
    }
    int localized_desc_tone = 24;    /* strings desc 3, string_0 */
    uint16_t control_value_type = 1; // CONTROL_LINEAR_UINT8
    uint8_t control_type[8] = {0x90, 0xe0, 0xf0, 0x00,
                               0x00, 0x00, 0x00, 0x00}; // ENABLE
    aem_identify_control_value_s control_values = {
        .values = {0, 255, 255, 0, state->ctrl_test_tone},
        .units = {0},
        .string_ref = {0, 25}, /* strings desc 3, string_1: Tone */
    };
    memcpy(descriptor.object_name, state->descriptor_names[AVB_NAME_CONTROL_3],
           64);
    int_to_octets(&localized_desc_tone, descriptor.localized_description, 2);
    int_to_octets(&control_value_type, descriptor.control_value_type, 2);
    memcpy(descriptor.control_type, control_type, 8);
    memcpy(descriptor.value_details, &control_values,
           sizeof(aem_identify_control_value_s));
    break;
  }
  case AEM_CONTROL_PLAYOUT_DELAY: { /* Playout delay of the audio input */
    if (!avb_playout_delay_control_published(state)) {
      avbwarn("Unsupported control descriptor index: %d", index);
      return OK;
    }
    static const char name[] = "Playout Delay";
    memcpy(descriptor.object_name, name, sizeof(name) - 1);
    uint16_t no_string = 0xFFFF;
    int_to_octets(&no_string, descriptor.localized_description, 2);
    int32_t current = 0;
    bool known = avb_stream_in_playout_delay_us(&current);
    uint16_t control_value_type = playout_delay_value_type(known);
    int_to_octets(&control_value_type, descriptor.control_value_type, 2);
    memcpy(descriptor.control_type, s_playout_control_type, 8);
    /* The audio stream input, STREAM_INPUT 0, is what it describes. */
    uint16_t signal = aem_desc_type_stream_input;
    int_to_octets(&signal, &descriptor.signal_type, 2);
    /* value_details for CONTROL_LINEAR_INT32 (§7.3.6.2): minimum,
     * maximum, step, default and current, 4 octets each, then units and
     * string_ref. */
    int32_t minimum = 0, maximum = 1000000, step = 1, preset = 0;
    uint8_t *v = descriptor.value_details;
    int_to_octets(&minimum, v + 0, 4);
    int_to_octets(&maximum, v + 4, 4);
    int_to_octets(&step, v + 8, 4);
    int_to_octets(&preset, v + 12, 4);
    int_to_octets(&current, v + 16, 4);
    v[20] = 0xFA; /* multiplier -6 */
    v[21] = 0x08; /* code: SECONDS, so µs */
    uint16_t value_string_ref = 0xFFFF;
    int_to_octets(&value_string_ref, v + 22, 2);
    break;
  }
  default:
    avbwarn("Unsupported control descriptor index: %d", index);
    return OK;
  }

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_control_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_control_desc_s);
  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

/* Process AECP SET_CONTROL command (IEEE 1722.1 §7.4.25) */
int avb_process_aecp_cmd_set_control(avb_state_s *state, aecp_message_u *msg,
                                     eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_aem_short_s *cmd = (aecp_aem_short_s *)msg;
  uint16_t desc_index = octets_to_uint(cmd->descriptor_index, 2);
  uint8_t *values = (uint8_t *)cmd + sizeof(aecp_aem_short_s);
  uint8_t status = aecp_status_success;
  bool changed = false;
  int video_size = avb_video_size_control_index(state);
  bool is_video_size = video_size >= 0 && desc_index == (uint16_t)video_size;

  if (is_video_size)
    status = avb_set_video_size(
        state, (uint16_t)((values[0] << 8) | values[1]), &changed);
  else
    switch (desc_index) {
  case 0: { /* IDENTIFY */
    uint8_t val = values[0];
    changed = val != state->ctrl_identify;
    state->ctrl_identify = val;
    if (val != 0) {
      avb_identify_tone(state, 500);
    }
    avbinfo("SET_CONTROL: IDENTIFY = %d", val);
    break;
  }
  case 1: { /* Speaker Volume */
    if (!state->config.listener) {
      status = aecp_status_not_supported;
      break;
    }
    int16_t raw = (int16_t)((values[0] << 8) | values[1]);
    raw = avb_codec_quantize_tenth_db(&state->codec_ranges, false, raw);
    changed = raw != (int16_t)(state->ctrl_speaker_vol * 10.0f);
    float vol = raw / 10.0f;
    state->ctrl_speaker_vol = vol;
    avb_codec_set_vol(state, vol);
    avbinfo("SET_CONTROL: Speaker Volume = %.1f dB", vol);
    avb_persist_request_save(state);
    break;
  }
  case 2: { /* Mic Gain */
    if (!state->config.talker) {
      status = aecp_status_not_supported;
      break;
    }
    int16_t raw = (int16_t)((values[0] << 8) | values[1]);
    raw = avb_codec_quantize_tenth_db(&state->codec_ranges, true, raw);
    changed = raw != (int16_t)(state->ctrl_mic_gain * 10.0f);
    float gain = raw / 10.0f;
    state->ctrl_mic_gain = gain;
    avb_codec_set_mic_gain(state, gain);
    avbinfo("SET_CONTROL: Mic Gain = %.1f dB", gain);
    avb_persist_request_save(state);
    break;
  }
  case AEM_CONTROL_TEST_TONE: { /* Test Tone */
    if (!state->config.talker) {
      status = aecp_status_not_supported;
      break;
    }
    /* Only a streaming talker plays the tone: otherwise the control
     * stays off and the response says so. Not persisted, and it turns
     * off when the talker stops (avb_stop_stream_out). */
    bool on = values[0] != 0 && avb_talker_audio_streaming(state);
    uint8_t tone = on ? 255 : 0;
    changed = tone != state->ctrl_test_tone;
    state->ctrl_test_tone = tone;
    avbinfo("SET_CONTROL: Test Tone = %s%s", on ? "on" : "off",
            values[0] != 0 && !on ? " (talker not streaming)" : "");
    break;
  }
  case AEM_CONTROL_PLAYOUT_DELAY: /* read only */
    status = avb_playout_delay_control_published(state)
                 ? aecp_status_not_supported
                 : aecp_status_no_such_descriptor;
    break;
  default:
    status = aecp_status_no_such_descriptor;
    break;
  }

  /* Build response: echo command with msg_type=response, set status */
  msg->header.msg_type = aecp_msg_type_aem_response;
  msg->header.status_valtime = status;

  /* Write current value back into response: the size even when refused,
   * so the controller shows what is set. */
  if (is_video_size) {
    uint16_t cur = avb_video_size_now();
    int_to_octets(&cur, values, 2);
  } else if (status == aecp_status_success) {
    switch (desc_index) {
    case 0:
      values[0] = state->ctrl_identify;
      break;
    case 1: {
      int16_t cur = (int16_t)(state->ctrl_speaker_vol * 10.0f);
      values[0] = (cur >> 8) & 0xFF;
      values[1] = cur & 0xFF;
      break;
    }
    case 2: {
      int16_t cur = (int16_t)(state->ctrl_mic_gain * 10.0f);
      values[0] = (cur >> 8) & 0xFF;
      values[1] = cur & 0xFF;
      break;
    }
    case AEM_CONTROL_TEST_TONE:
      values[0] = state->ctrl_test_tone;
      break;
    }
  }

  /* Compute exact response length from value size, not from the incoming
   * command length — some controllers send extra data (full value_details)
   * in the command that must not be echoed back. */
  uint16_t values_len =
      !is_video_size &&
              (desc_index == 0 || desc_index == AEM_CONTROL_TEST_TONE)
          ? 1
          : 2;
  uint16_t control_data_len = sizeof(aecp_common_s) +
                              sizeof(aecp_common_aem_s) + 4 + values_len -
                              AVTP_CDL_PREAMBLE_LEN;
  msg->header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->header.control_data_len = control_data_len & 0xFF;
  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  int ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP SET_CONTROL response failed: %d", errno);
  }
  if (status == aecp_status_success && changed)
    avb_unsol_notify(state, msg, msg_len, avb_unsol_kind_aem,
                     msg->common.controller_entity_id, src_addr);
  return ret;
}

/* A one-byte control the entity changed itself, reported as an unsolicited
 * SET_CONTROL response (IEEE 1722.1-2021 §7.5.2) */
void avb_send_aecp_unsol_control(avb_state_s *state, uint16_t index,
                                 uint8_t value) {
  struct __attribute__((packed)) {
    aecp_aem_short_s aem;
    uint8_t value;
  } rsp;
  memset(&rsp, 0, sizeof(rsp));
  rsp.aem.common.header.subtype = avtp_subtype_aecp;
  rsp.aem.common.header.msg_type = aecp_msg_type_aem_response;
  rsp.aem.common.header.status_valtime = aecp_status_success;
  uint16_t cdl = sizeof(rsp) - AVTP_CDL_PREAMBLE_LEN;
  rsp.aem.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  rsp.aem.common.header.control_data_len = cdl & 0xFF;
  memcpy(rsp.aem.common.target_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  rsp.aem.aem.command_type = aecp_cmd_code_set_control;
  uint16_t descriptor_type = aem_desc_type_control;
  int_to_octets(&descriptor_type, rsp.aem.descriptor_type, 2);
  int_to_octets(&index, rsp.aem.descriptor_index, 2);
  rsp.value = value;
  avb_unsol_notify(state, &rsp, sizeof(rsp), avb_unsol_kind_aem, NULL, NULL);
}

/* Whether this listener publishes the playout delay CONTROL: built with
 * it, and given a control_type in Kconfig (parsed once into
 * s_playout_control_type). */
bool avb_playout_delay_control_published(avb_state_s *state) {
#if CONFIG_ESP_AVB_PLAYOUT_DELAY_CONTROL
  static int parsed = -1; /* -1 unparsed, 0 no type, 1 type set */
  if (parsed < 0) {
    const char *hex = CONFIG_ESP_AVB_PLAYOUT_DELAY_CONTROL_TYPE;
    parsed = 0;
    if (strlen(hex) == 16) {
      char *end = NULL;
      uint64_t type = strtoull(hex, &end, 16);
      if (end && *end == '\0' && type != 0) {
        int_to_octets(&type, s_playout_control_type, 8);
        parsed = 1;
      }
    }
    if (!parsed)
      avbwarn("Playout delay CONTROL off: control_type '%s' is not 16 hex "
              "digits",
              hex);
  }
  return parsed == 1 && state->config.listener;
#else
  (void)state;
  return false;
#endif
}

/* control_value_type of the playout delay CONTROL (1722.1-2021 §7.3.6.1):
 * r, read only, is the top bit and u, value unknown, the next; the value
 * type is CONTROL_LINEAR_INT32 (4). */
static uint16_t playout_delay_value_type(bool known) {
  return 0x8000u | (known ? 0 : 0x4000u) | 0x0004u;
}

/* The playout delay CONTROL's value, reported as an unsolicited
 * GET_CONTROL response (§7.5.2) to registered controllers. */
static void send_unsol_playout_delay(avb_state_s *state, int32_t delay_us) {
  struct __attribute__((packed)) {
    aecp_aem_short_s aem;
    uint8_t value[4];
  } rsp;
  memset(&rsp, 0, sizeof(rsp));
  rsp.aem.common.header.subtype = avtp_subtype_aecp;
  rsp.aem.common.header.msg_type = aecp_msg_type_aem_response;
  rsp.aem.common.header.status_valtime = aecp_status_success;
  uint16_t cdl = sizeof(rsp) - AVTP_CDL_PREAMBLE_LEN;
  rsp.aem.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  rsp.aem.common.header.control_data_len = cdl & 0xFF;
  memcpy(rsp.aem.common.target_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  rsp.aem.aem.command_type = aecp_cmd_code_get_control;
  uint16_t descriptor_type = aem_desc_type_control;
  uint16_t index = AEM_CONTROL_PLAYOUT_DELAY;
  int_to_octets(&descriptor_type, rsp.aem.descriptor_type, 2);
  int_to_octets(&index, rsp.aem.descriptor_index, 2);
  int_to_octets(&delay_us, rsp.value, 4);
  avb_unsol_notify(state, &rsp, sizeof(rsp), avb_unsol_kind_aem, NULL, NULL);
}

/* Tell registered controllers when the playout delay moves: a step of
 * 5 ms or more (an outage moved playout) at once, smaller drift once it
 * reaches 1 ms, at most once a second. A server cancelling echo follows
 * the drift itself; it needs to hear about the steps. */
#define PLAYOUT_NOTIFY_STEP_US 5000
#define PLAYOUT_NOTIFY_DRIFT_US 1000
#define PLAYOUT_NOTIFY_MIN_GAP_US 1000000
void avb_periodic_playout_delay_notify(avb_state_s *state) {
  static bool reported = false;
  static int32_t last_us = 0;
  static int64_t last_sent_us = 0;
  if (!avb_playout_delay_control_published(state))
    return;
  int32_t delay_us = 0;
  if (!avb_stream_in_playout_delay_us(&delay_us)) {
    reported = false; /* report afresh once playing again */
    return;
  }
  int64_t now = esp_timer_get_time();
  int32_t moved = delay_us - last_us;
  if (moved < 0)
    moved = -moved;
  bool send = !reported || moved >= PLAYOUT_NOTIFY_STEP_US ||
              (moved >= PLAYOUT_NOTIFY_DRIFT_US &&
               now - last_sent_us >= PLAYOUT_NOTIFY_MIN_GAP_US);
  if (!send)
    return;
  send_unsol_playout_delay(state, delay_us);
  reported = true;
  last_us = delay_us;
  last_sent_us = now;
}

/* Process AECP GET_CONTROL command (IEEE 1722.1 §7.4.26) */
int avb_process_aecp_cmd_get_control(avb_state_s *state, aecp_message_u *msg,
                                     eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_aem_short_s *cmd = (aecp_aem_short_s *)msg;
  uint16_t desc_index = octets_to_uint(cmd->descriptor_index, 2);
  uint8_t *values = (uint8_t *)cmd + sizeof(aecp_aem_short_s);
  uint8_t status = aecp_status_success;
  int video_size = avb_video_size_control_index(state);
  bool is_video_size = video_size >= 0 && desc_index == (uint16_t)video_size;

  if (is_video_size) {
    uint16_t cur = avb_video_size_now();
    int_to_octets(&cur, values, 2);
  } else
    switch (desc_index) {
  case 0: /* IDENTIFY */
    values[0] = state->ctrl_identify;
    break;
  case 1: { /* Speaker Volume */
    if (!state->config.listener) {
      status = aecp_status_not_supported;
      break;
    }
    int16_t cur = (int16_t)(state->ctrl_speaker_vol * 10.0f);
    values[0] = (cur >> 8) & 0xFF;
    values[1] = cur & 0xFF;
    break;
  }
  case 2: { /* Mic Gain */
    if (!state->config.talker) {
      status = aecp_status_not_supported;
      break;
    }
    int16_t cur = (int16_t)(state->ctrl_mic_gain * 10.0f);
    values[0] = (cur >> 8) & 0xFF;
    values[1] = cur & 0xFF;
    break;
  }
  case AEM_CONTROL_TEST_TONE: /* Test Tone */
    if (!state->config.talker) {
      status = aecp_status_not_supported;
      break;
    }
    values[0] = state->ctrl_test_tone;
    break;
  case AEM_CONTROL_PLAYOUT_DELAY: { /* Playout delay, µs */
    if (!avb_playout_delay_control_published(state)) {
      status = aecp_status_no_such_descriptor;
      break;
    }
    int32_t delay_us = 0;
    avb_stream_in_playout_delay_us(&delay_us);
    int_to_octets(&delay_us, values, 4);
    break;
  }
  default:
    status = aecp_status_no_such_descriptor;
    break;
  }

  msg->header.msg_type = aecp_msg_type_aem_response;
  msg->header.status_valtime = status;

  /* Set control_data_len to include the values field */
  uint16_t values_len =
      !is_video_size &&
              (desc_index == 0 || desc_index == AEM_CONTROL_TEST_TONE)
          ? 1
          : 2;
  if (!is_video_size && desc_index == AEM_CONTROL_PLAYOUT_DELAY)
    values_len = 4;
  uint16_t control_data_len = sizeof(aecp_common_s) +
                              sizeof(aecp_common_aem_s) + 4 + values_len -
                              AVTP_CDL_PREAMBLE_LEN;
  msg->header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  int ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP GET_CONTROL response failed: %d", errno);
  }
  return ret;
}

int avb_send_aecp_rsp_read_descr_clock_domain(avb_state_s *state,
                                              aecp_read_descriptor_rsp_s *msg,
                                              eth_addr_t *dest_addr) {
  int ret = OK;
  struct timespec ts;

  // data for the clock domain descriptor
  int localized_description = 10; // strings desc 1, string_2
  /* clock_sources_offset is from the start of the descriptor (the
   * descriptor_type field, 4 bytes before the struct body). Add 4 to the
   * struct-relative offsetof to get the on-wire value. */
  uint16_t clock_sources_offset =
      (uint16_t)offsetof(aem_clock_domain_desc_s, clock_sources) + 4;
  /* Two clock sources: [0]=gPTP (INTERNAL), [1]=CRF input stream.
   * Milan v1.3 §7.2.2 requires the CRF source to be selectable for
   * each clock domain that serves an AAF talker. */
  uint16_t clock_sources_count = 2;
  aem_clock_source_t clock_sources[2] = {{0, 0}, {0, 1}};
  /* Currently-selected source — reflects any prior SET_CLOCK_SOURCE */
  uint16_t clock_source_index = state->media_clock.active_clock_source_index;

  aem_clock_domain_desc_s descriptor;
  memset(&descriptor, 0, sizeof(aem_clock_domain_desc_s));

  int_to_octets(&localized_description, descriptor.localized_description, 2);
  int_to_octets(&clock_source_index, descriptor.clock_source_index, 2);
  int_to_octets(&clock_sources_offset, &descriptor.clock_sources_offset, 2);
  int_to_octets(&clock_sources_count, &descriptor.clock_sources_count, 2);
  memcpy(descriptor.clock_sources, clock_sources,
         sizeof(aem_clock_source_t) * clock_sources_count);

  memcpy(msg->descriptor_data, &descriptor, sizeof(aem_clock_domain_desc_s));

  uint16_t control_data_len =
      AECP_DESC_PREAMBLE_LEN + sizeof(aem_clock_domain_desc_s) -
      (AEM_MAX_NUM_CLOCK_SOURCES - clock_sources_count) *
          sizeof(aem_clock_source_t);

  msg->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->common.header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, dest_addr);
  if (ret < 0) {
    avberr("send AECP Read Descriptor response failed: %d", errno);
  }
  return ret;
}

/* True when one of this entity's inputs is bound to the talker. */
static bool avb_talker_bound(const avb_state_s *state,
                             const unique_id_t *entity_id) {
  for (size_t i = 0;
       i < state->num_input_streams && i < AVB_MAX_NUM_INPUT_STREAMS; i++) {
    if (memcmp(state->input_streams[i].talker_id, entity_id, UNIQUE_ID_LEN) ==
        0)
      return true;
  }
  return false;
}

int avb_process_adp(avb_state_s *state, adp_message_s *msg,
                    eth_addr_t *src_addr) {

  /* ADP Entity Departing — Milan EVT_TK_DEPARTED fast path (DCC
   * v1.1a §8.3): a bound sink whose talker announces departure
   * returns to probing immediately instead of waiting out the 10 s
   * staleness clock, and the entity is dropped from the discovery
   * tables so fast-connect resumes on re-discovery (PRB_W_AVAIL
   * semantics). */
  if (msg->header.msg_type == adp_msg_type_entity_departing) {
#ifndef CONFIG_ESP_AVB_DISABLE_FAST_CONNECT
    if (state->config.listener) {
      for (uint16_t i = 0; i < state->num_input_streams; i++) {
        avb_listener_stream_s *stream = &state->input_streams[i];
        if (stream->connected && !stream->provisional &&
            memcmp(stream->talker_id, msg->entity.entity_id,
                   UNIQUE_ID_LEN) == 0) {
          avbwarn("Stream in %u: bound talker departing — demoted to "
                  "provisional, fast-connect re-probing", i);
          stream->provisional = true;
          stream->demote_ref_us = 0;
        }
      }
    }
#endif
    int talker_idx = avb_find_entity_by_id(state, &msg->entity.entity_id,
                                           avb_entity_type_talker);
    if (talker_idx != NOT_FOUND) {
      memmove(&state->talkers[talker_idx], &state->talkers[talker_idx + 1],
              (state->num_talkers - 1 - talker_idx) * sizeof(avb_talker_s));
      state->num_talkers--;
    }
    int listener_idx = avb_find_entity_by_id(state, &msg->entity.entity_id,
                                             avb_entity_type_listener);
    if (listener_idx != NOT_FOUND) {
      memmove(&state->listeners[listener_idx],
              &state->listeners[listener_idx + 1],
              (state->num_listeners - 1 - listener_idx) *
                  sizeof(avb_listener_s));
      state->num_listeners--;
    }
    return OK;
  }

  /* Process ADP Entity Available message. The discovery tables are keyed
   * by entity ID: one host can advertise several entities from one MAC. */
  if (msg->header.msg_type == adp_msg_type_entity_available) {

    // If the entity is an audio talker, then remember it
    if (msg->entity.talker_capabilities.implemented &&
        msg->entity.talker_capabilities.audio_source) {

      // if the talker is not already known, add it to the list
      int index = avb_find_entity_by_id(state, &msg->entity.entity_id,
                                        avb_entity_type_talker);
      if (index == NOT_FOUND) {
        // create talker struct
        avb_talker_s talker;
        memset(&talker, 0, sizeof(avb_talker_s));
        memcpy(talker.entity_id, msg->entity.entity_id, UNIQUE_ID_LEN);
        memcpy(talker.model_id, msg->entity.model_id, UNIQUE_ID_LEN);
        memcpy(talker.mac_addr, src_addr, ETH_ADDR_LEN);

        // if talker list is not full, add the talker to the list
        if (state->num_talkers < AVB_MAX_NUM_TALKERS) {
          state->talkers[state->num_talkers] = talker;
          state->num_talkers++;
        }
        // if talker list is full, replace the oldest talker no input uses
        else {
          size_t victim = 0;
          while (victim < state->num_talkers &&
                 avb_talker_bound(state, &state->talkers[victim].entity_id))
            victim++;
          if (victim < state->num_talkers) {
            memmove(&state->talkers[victim], &state->talkers[victim + 1],
                    (state->num_talkers - 1 - victim) * sizeof(avb_talker_s));
            state->talkers[state->num_talkers - 1] = talker;
          }
        }
#ifndef CONFIG_ESP_AVB_DISABLE_FAST_CONNECT
        /* Milan v1.3 §5.5.3.6.9: a listener whose bound talker has just
         * been discovered probes after a random 0-1 s delay, not on its
         * next retry, which could be up to 4 s away. */
        if (state->config.listener)
          avb_fast_connect_talker_discovered(state, &msg->entity.entity_id);
#endif
      }
      // if it is already known, then update the mac address and model id if
      // changed
      else {
        memcpy(state->talkers[index].mac_addr, src_addr, ETH_ADDR_LEN);
        if (memcmp(state->talkers[index].model_id, msg->entity.model_id,
                   UNIQUE_ID_LEN) != 0) {
          memcpy(&state->talkers[index].model_id, msg->entity.model_id,
                 UNIQUE_ID_LEN);
        }
      }
    }
    // If the entity is an audio listener, then remember it
    if (msg->entity.listener_capabilities.implemented &&
        msg->entity.listener_capabilities.audio_sink) {

      // if the listener is not already known, add it to the list
      int index = avb_find_entity_by_id(state, &msg->entity.entity_id,
                                        avb_entity_type_listener);
      if (index == NOT_FOUND) {

        // create listener struct
        avb_listener_s listener;
        memset(&listener, 0, sizeof(avb_listener_s));
        memcpy(listener.entity_id, msg->entity.entity_id, UNIQUE_ID_LEN);
        memcpy(listener.model_id, msg->entity.model_id, UNIQUE_ID_LEN);
        memcpy(listener.mac_addr, src_addr, ETH_ADDR_LEN);

        // if listener list is not full, add the listener to the list
        if (state->num_listeners < AVB_MAX_NUM_LISTENERS) {
          state->listeners[state->num_listeners] = listener;
          state->num_listeners++;
        }
        // if listener list is full, then replace the oldest listener
        else {
          memmove(&state->listeners[0], &state->listeners[1],
                  (state->num_listeners - 1) * sizeof(avb_listener_s));
          state->listeners[state->num_listeners - 1] = listener;
        }
      }
      // if it is already known, then update the mac address and model id if
      // changed
      else {
        memcpy(state->listeners[index].mac_addr, src_addr, ETH_ADDR_LEN);
        if (memcmp(state->listeners[index].model_id, msg->entity.model_id,
                   UNIQUE_ID_LEN) != 0) {
          memcpy(&state->listeners[index].model_id, msg->entity.model_id,
                 UNIQUE_ID_LEN);
        }
      }
    }
    // If the entity is a controller, then remember it
    if (msg->entity.controller_capabilities.implemented) {

      // if the controller is not already known, add it to the list
      int index = avb_find_entity_by_id(state, &msg->entity.entity_id,
                                        avb_entity_type_controller);
      if (index == NOT_FOUND) {

        // create controller struct
        avb_controller_s controller;
        memset(&controller, 0, sizeof(avb_controller_s));
        memcpy(controller.entity_id, msg->entity.entity_id, UNIQUE_ID_LEN);
        memcpy(controller.model_id, msg->entity.model_id, UNIQUE_ID_LEN);
        memcpy(controller.mac_addr, src_addr, ETH_ADDR_LEN);

        // if controller list is not full, add the controller to the list
        if (state->num_controllers < AVB_MAX_NUM_CONTROLLERS) {
          state->controllers[state->num_controllers] = controller;
          state->num_controllers++;
        }
        /* if controller list is full, then replace the oldest controller */
        else {
          memmove(&state->controllers[0], &state->controllers[1],
                  (state->num_controllers - 1) * sizeof(avb_controller_s));
          state->controllers[state->num_controllers - 1] = controller;
        }
      }
      // if it is already known, then update the mac address and model id if
      // changed
      else {
        memcpy(state->controllers[index].mac_addr, src_addr, ETH_ADDR_LEN);
        if (memcmp(state->controllers[index].model_id, msg->entity.model_id,
                   UNIQUE_ID_LEN) != 0) {
          memcpy(&state->controllers[index].model_id, msg->entity.model_id,
                 UNIQUE_ID_LEN);
        }
      }
    }
  }
  return OK;
}

/* Resolve a descriptor's object_name pointer from type/index/name_index.
 * Returns NULL if the descriptor type is not supported for naming. */
static uint8_t *avb_resolve_name_ptr(avb_state_s *state, uint16_t desc_type,
                                     uint16_t desc_index, uint16_t name_index) {
  switch (desc_type) {
  case aem_desc_type_entity:
    if (name_index == 0)
      return (uint8_t *)state->descriptor_names[AVB_NAME_ENTITY];
    if (name_index == 1)
      return (uint8_t *)state->descriptor_names[AVB_NAME_GROUP];
    return NULL;
  case aem_desc_type_avb_interface:
    return (name_index == 0)
               ? (uint8_t *)state->descriptor_names[AVB_NAME_AVB_INTERFACE]
               : NULL;
  case aem_desc_type_stream_input:
    if (desc_index < AVB_MAX_NUM_INPUT_STREAMS && name_index == 0)
      return (uint8_t *)
          state->descriptor_names[AVB_NAME_STREAM_INPUT_0 + desc_index];
    return NULL;
  case aem_desc_type_stream_output: {
    int name_slot = avb_stream_output_name_slot(desc_index);
    if (name_slot >= 0 && name_index == 0)
      return (uint8_t *)state->descriptor_names[name_slot];
    return NULL;
  }
  case aem_desc_type_control:
    if (desc_index == AEM_CONTROL_TEST_TONE && name_index == 0)
      return (uint8_t *)state->descriptor_names[AVB_NAME_CONTROL_3];
    if (desc_index < AEM_CONTROL_TEST_TONE && name_index == 0)
      return (uint8_t *)
          state->descriptor_names[AVB_NAME_CONTROL_0 + desc_index];
    return NULL;
  default:
    return NULL;
  }
}

/* Process AECP SET_NAME command (IEEE 1722.1-2021 §7.4.17)
 * Format after AEM common: descriptor_type(2) descriptor_index(2)
 *   name_index(2) configuration_index(2) name(64) */
int avb_process_aecp_cmd_set_name(avb_state_s *state, aecp_message_u *msg,
                                  eth_addr_t *src_addr) {
  struct timespec ts;
  uint8_t *data = msg->raw + sizeof(aecp_common_s) + sizeof(aecp_common_aem_s);
  uint16_t desc_type = (data[0] << 8) | data[1];
  uint16_t desc_index = (data[2] << 8) | data[3];
  uint16_t name_index = (data[4] << 8) | data[5];
  uint8_t *name = data + 8; /* 64-byte name field at offset 8 */
  uint8_t status = aecp_status_success;
  bool changed = false;

  uint8_t *target =
      avb_resolve_name_ptr(state, desc_type, desc_index, name_index);
  if (target) {
    changed = memcmp(target, name, 64) != 0;
    memcpy(target, name, 64);
    /* Sync to canonical locations for descriptors that read from elsewhere */
    if (desc_type == aem_desc_type_entity && name_index == 0)
      memcpy(state->own_entity.detail.entity_name, target, 64);
    else if (desc_type == aem_desc_type_entity && name_index == 1)
      memcpy(state->own_entity.detail.group_name, target, 64);
    else if (desc_type == aem_desc_type_avb_interface)
      memcpy(state->avb_interface.object_name, target, 64);
    avbinfo("SET_NAME: type=0x%04x idx=%d name='%.64s'", desc_type, desc_index,
            (char *)target);
    avb_persist_request_save(state);
  } else {
    status = aecp_status_not_implemented;
  }

  /* Build response */
  msg->header.msg_type = aecp_msg_type_aem_response;
  msg->header.status_valtime = status;
  if (target) {
    memcpy(name, target, 64); /* echo current value */
  }

  uint16_t control_data_len =
      (msg->header.control_data_len_h << 8) | msg->header.control_data_len;
  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  int ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP SET_NAME response failed: %d", errno);
  }
  if (status == aecp_status_success && changed)
    avb_unsol_notify(state, msg, msg_len, avb_unsol_kind_aem,
                     msg->common.controller_entity_id, src_addr);
  return ret;
}

/* Process AECP GET_NAME command (IEEE 1722.1-2021 §7.4.18)
 * Command format: descriptor_type(2) descriptor_index(2)
 *   name_index(2) configuration_index(2)
 * Response format: same as SET_NAME (adds 64-byte name) */
int avb_process_aecp_cmd_get_name(avb_state_s *state, aecp_message_u *msg,
                                  eth_addr_t *src_addr) {
  struct timespec ts;
  uint8_t *data = msg->raw + sizeof(aecp_common_s) + sizeof(aecp_common_aem_s);
  uint16_t desc_type = (data[0] << 8) | data[1];
  uint16_t desc_index = (data[2] << 8) | data[3];
  uint16_t name_index = (data[4] << 8) | data[5];
  uint8_t *name = data + 8;
  uint8_t status = aecp_status_success;

  uint8_t *target =
      avb_resolve_name_ptr(state, desc_type, desc_index, name_index);
  if (target) {
    memcpy(name, target, 64);
  } else {
    status = aecp_status_not_implemented;
    memset(name, 0, 64);
  }

  msg->header.msg_type = aecp_msg_type_aem_response;
  msg->header.status_valtime = status;

  /* Update control_data_len to include the 64-byte name field */
  uint16_t control_data_len = sizeof(aecp_common_s) +
                              sizeof(aecp_common_aem_s) + 8 + 64 -
                              AVTP_CDL_PREAMBLE_LEN;
  msg->header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  msg->header.control_data_len = control_data_len & 0xFF;

  uint16_t msg_len =
      sizeof(atdecc_header_s) + sizeof(unique_id_t) + control_data_len;
  int ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP GET_NAME response failed: %d", errno);
  }
  return ret;
}

/* AECP ADDRESS_ACCESS (IEEE 1722.1-2021): a TLV is mode (4 bits) and
 * length (12 bits), a 64-bit address, then its data. */
#define AA_TLV_HEADER_LEN 10
#define AA_MAX_TLVS 8
#define AA_MODE_READ 0
#define AA_MODE_WRITE 1
#define AA_MODE_EXECUTE 2
/* After target_entity_id, before the TLVs: controller_entity_id,
 * sequence_id and tlv_count. */
#define AA_PREAMBLE_LEN 12
typedef enum {
  aa_status_success = 0,
  aa_status_not_implemented = 1,
  aa_status_address_too_low = 2,
  aa_status_address_too_high = 3,
  aa_status_address_invalid = 4,
  aa_status_tlv_invalid = 5,
} aa_status_t;

/* Process AECP ADDRESS_ACCESS commands: READs of the memory objects, the
 * entity logo (at its real address), the console log (from
 * AVB_LOG_OBJECT_BASE), the crash dump (from AVB_CRASH_OBJECT_BASE), and
 * WRITEs of a firmware image (from AVB_FIRMWARE_OBJECT_BASE, avbfw.c).
 * In CONFIG_ESP_AVB_CRASH_TEST builds, a lone EXECUTE TLV at the crash
 * dump's base address is answered and then aborts the board. A READ TLV may carry no data octets or as many
 * as it asks for (la_avdecc sends zeros); the response carries the data.
 * The log's READs in one command are answered under one lock, so its
 * header and data agree. A failed command comes back as sent, with the
 * status. */
int avb_process_aecp_addr_access(avb_state_s *state, aecp_message_u *msg,
                                 eth_addr_t *src_addr) {
  uint32_t start = esp_cpu_get_cycle_count();
  struct timespec ts;
  aecp_addr_access_s *cmd = &msg->addr_access;
  uint16_t cdl =
      (msg->header.control_data_len_h << 8) | msg->header.control_data_len;
  int tlv_count = (int)octets_to_uint(cmd->tlv_count, 2);
  int area = (int)cdl - AA_PREAMBLE_LEN;
  uint8_t status = aa_status_success;

  struct {
    uint8_t mode;
    uint16_t length;
    uint64_t address;
    const uint8_t *data; /* a WRITE's data */
  } tlvs[AA_MAX_TLVS];
  bool with_data = false;
  if (tlv_count == 0 || tlv_count > AA_MAX_TLVS || area < 0 ||
      area > (int)sizeof(cmd->tlv_data)) {
    status = aa_status_tlv_invalid;
  } else {
    /* READs without data sit 10 octets apart, with data 10 + length. */
    with_data = area != tlv_count * AA_TLV_HEADER_LEN;
    int pos = 0;
    for (int i = 0; i < tlv_count; i++) {
      if (pos + AA_TLV_HEADER_LEN > area) {
        status = aa_status_tlv_invalid;
        break;
      }
      const uint8_t *tlv = cmd->tlv_data + pos;
      tlvs[i].mode = tlv[0] >> 4;
      tlvs[i].length = ((tlv[0] & 0x0F) << 8) | tlv[1];
      tlvs[i].address = octets_to_uint(tlv + 2, 8);
      tlvs[i].data = tlv + AA_TLV_HEADER_LEN;
      pos += AA_TLV_HEADER_LEN + (with_data ? tlvs[i].length : 0);
    }
    if (status == aa_status_success && pos != area)
      status = aa_status_tlv_invalid;
  }

  uint8_t out[AECP_MAX_CONTROL_DATA_LEN - AA_PREAMBLE_LEN];
  avb_log_read_s log_reads[AA_MAX_TLVS];
  int log_count = 0;
  int out_len = 0;
  uintptr_t logo_base = (uintptr_t)state->logo_start;
  uint32_t logo_len = state->logo_length;
  bool test_crash = false;
  for (int i = 0; i < tlv_count && status == aa_status_success; i++) {
    uint16_t length = tlvs[i].length;
    uint64_t address = tlvs[i].address;
#if CONFIG_ESP_AVB_FIRMWARE_OBJECT || CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT
    bool to_cpfw = avb_cpfw_object_enabled() &&
                   address >= AVB_COPROCESSOR_FW_OBJECT_BASE;
    bool to_fw = !to_cpfw && avb_fw_object_enabled() &&
                 address >= AVB_FIRMWARE_OBJECT_BASE &&
                 address < AVB_COPROCESSOR_FW_OBJECT_BASE;
    if (to_fw || to_cpfw) {
      /* A firmware image: WRITEs in order, answered with their TLV. */
      if (tlvs[i].mode != AA_MODE_WRITE || !with_data) {
        status = aa_status_not_implemented;
        break;
      }
      if (out_len + AA_TLV_HEADER_LEN + length > (int)sizeof(out)) {
        status = aa_status_tlv_invalid;
        break;
      }
      int written = AVB_FW_WRITE_INVALID;
#if CONFIG_ESP_AVB_FIRMWARE_OBJECT
      if (to_fw)
        written = avb_fw_write(address - AVB_FIRMWARE_OBJECT_BASE,
                               tlvs[i].data, length);
#endif
#if CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT
      if (to_cpfw)
        written = avb_cpfw_write(address - AVB_COPROCESSOR_FW_OBJECT_BASE,
                                 tlvs[i].data, length);
#endif
      if (written != AVB_FW_WRITE_OK) {
        status = written == AVB_FW_WRITE_TOO_HIGH
                     ? aa_status_address_too_high
                     : aa_status_address_invalid;
        break;
      }
      memcpy(out + out_len, tlvs[i].data - AA_TLV_HEADER_LEN,
             AA_TLV_HEADER_LEN + length);
      out_len += AA_TLV_HEADER_LEN + length;
      continue;
    }
#endif
    bool is_crash = avb_crash_object_enabled() &&
                    address >= AVB_CRASH_OBJECT_BASE &&
                    address < AVB_FIRMWARE_OBJECT_BASE;
    bool is_log = !is_crash && avb_log_object_enabled() &&
                  address >= AVB_LOG_OBJECT_BASE &&
                  address < AVB_CRASH_OBJECT_BASE;
#if CONFIG_ESP_AVB_CRASH_TEST
    if (tlvs[i].mode == AA_MODE_EXECUTE && is_crash &&
        address == AVB_CRASH_OBJECT_BASE && tlv_count == 1) {
      test_crash = true; /* answered first, then the abort */
      memcpy(out, cmd->tlv_data, AA_TLV_HEADER_LEN);
      out_len = AA_TLV_HEADER_LEN;
      break;
    }
#endif
    if (tlvs[i].mode != AA_MODE_READ) {
      status = aa_status_not_implemented; /* no WRITE or EXECUTE yet */
      break;
    }
    if (is_crash) {
      if (address - AVB_CRASH_OBJECT_BASE + length >
          avb_crash_object_length()) {
        status = aa_status_address_too_high;
        break;
      }
    } else if (!is_log) {
      if (address < logo_base) {
        status = aa_status_address_too_low;
        break;
      }
      uint64_t offset = address - logo_base;
      if (offset >= logo_len) {
        status = aa_status_address_too_high;
        break;
      }
      if (offset + length > logo_len)
        length = logo_len - offset; /* the logo's last segment is short */
    }
    if (out_len + AA_TLV_HEADER_LEN + length > (int)sizeof(out)) {
      status = aa_status_tlv_invalid; /* the response would not fit */
      break;
    }
    uint8_t *tlv = out + out_len;
    tlv[0] = (AA_MODE_READ << 4) | ((length >> 8) & 0x0F);
    tlv[1] = length & 0xFF;
    int_to_octets(&address, tlv + 2, 8);
    uint8_t *data = tlv + AA_TLV_HEADER_LEN;
    if (is_crash) {
      if (avb_crash_object_read(address - AVB_CRASH_OBJECT_BASE, length,
                                data) != AVB_LOG_READ_OK) {
        status = aa_status_address_too_high;
        break;
      }
    } else if (is_log) {
      log_reads[log_count].offset = address - AVB_LOG_OBJECT_BASE;
      log_reads[log_count].length = length;
      log_reads[log_count].data = data;
      log_count++;
    } else {
      memcpy(data, state->logo_start + (address - logo_base), length);
    }
    out_len += AA_TLV_HEADER_LEN + length;
  }

  if (status == aa_status_success && log_count > 0) {
    uint64_t ptp_ns = 0;
    struct timespec now;
    if (state->ptp_status.clock_source_valid && ptpd_now(&now) == 0)
      ptp_ns = (uint64_t)now.tv_sec * 1000000000ULL + (uint64_t)now.tv_nsec;
    if (avb_log_object_read(log_reads, log_count, ptp_ns) != AVB_LOG_READ_OK)
      status = aa_status_address_too_high;
  }

  if (status == aa_status_success) {
    memcpy(cmd->tlv_data, out, out_len);
    cdl = AA_PREAMBLE_LEN + out_len;
    msg->header.control_data_len_h = (cdl >> 8) & 0x07;
    msg->header.control_data_len = cdl & 0xFF;
  }
  msg->header.msg_type = aecp_msg_type_addr_access_response;
  msg->header.status_valtime = status;

  uint16_t msg_len = sizeof(atdecc_header_s) + sizeof(unique_id_t) + cdl;
  int ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP ADDRESS_ACCESS response failed: %d", errno);
  }
  avb_log_object_note_command(esp_cpu_get_cycle_count() - start);
#if CONFIG_ESP_AVB_CRASH_TEST
  if (test_crash && status == aa_status_success) {
    vTaskDelay(pdMS_TO_TICKS(100)); /* let the response go out */
    avb_crash_object_test_crash();
  }
#else
  (void)test_crash;
#endif
  return ret;
}

/* ---- AVB Community Vendor Unique (CVU) command handlers ---- */

/* Send a CVU SRP attribute. CVU SRP attributes are transported as AECP vendor
 * unique commands but semantically originate from the talker/listener endpoint
 * itself, just like native MSRP. They are not answered: MRP's repetition and
 * refresh carry reliability (profiles/avb_lite.md §6, Message format). */
static uint16_t s_cvu_seq_id;

int avb_send_cvu_srp_attr(avb_state_s *state, void *attr, int attr_list_len,
                          const char *label, const eth_addr_t *dest) {
  msrp_attr_header_s *header = (msrp_attr_header_s *)attr;
  /* attr_list_len includes the 2-byte EndMark; copy only the real
   * attribute bytes and let the zeroed msg supply the EndMark (see
   * mrp_send_attr — a struct-sourced EndMark can carry RX junk that
   * parses as a phantom zero-value vector downstream). */
  size_t attr_size = 4 + attr_list_len - 2;
  aecp_message_u msg;
  struct timespec ts;
  memset(&msg, 0, sizeof(msg));

  msg.cvu.common.header.subtype = avtp_subtype_aecp;
  msg.cvu.common.header.version = 0;
  msg.cvu.common.header.sv = 0;
  msg.cvu.common.header.msg_type = aecp_msg_type_vendor_unique_command;
  msg.cvu.common.header.status_valtime = aecp_status_success;
  uint16_t msg_len = sizeof(aecp_cvu_common_s) + 4 + attr_list_len;
  uint16_t cdl = msg_len - AVTP_CDL_PREAMBLE_LEN;
  msg.cvu.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  msg.cvu.common.header.control_data_len = cdl & 0xFF;
  memcpy(msg.cvu.common.target_entity_id, &EMPTY_ID, UNIQUE_ID_LEN);
  memcpy(msg.cvu.common.controller_entity_id,
         state->own_entity.summary.entity_id, UNIQUE_ID_LEN);
  uint16_t seq_id = s_cvu_seq_id++;
  int_to_octets(&seq_id, msg.cvu.common.seq_id, 2);
  uint8_t protocol_id[] = CVU_PROTOCOL_ID;
  memcpy(msg.cvu.protocol_id, protocol_id, sizeof(msg.cvu.protocol_id));
  msg.cvu.command_type = header->attr_type;
  memcpy(((uint8_t *)&msg) + sizeof(aecp_cvu_common_s), attr, attr_size);

  /* Unicast when the caller resolved a target (listener declarations
   * to their talker, avb_lite.md §6 item 2); broadcast otherwise
   * (talker declarations, or no talker registration yet). */
  eth_addr_t dest_addr;
  if (dest != NULL) {
    memcpy(&dest_addr, dest, ETH_ADDR_LEN);
  } else {
    memcpy(&dest_addr, &ETH_BCAST_MAC_ADDR, ETH_ADDR_LEN);
  }
  /* VLAN-tagged in the media VLAN: CVU declarations are each Lite
   * endpoint's only periodic tagged TX, and VLAN-aware switches with
   * per-VLAN (independent) MAC learning need them to learn the
   * endpoint in the stream VLAN's filtering database. Without this,
   * unicast stream frames are flooded as unknown-unicast to every
   * port — exactly what unicast transport exists to prevent. */
  int ret = avb_net_send_to_vlan(state, ethertype_vlan, &msg, msg_len, &ts,
                                 &dest_addr, state->msrp_mappings[0].vlan_id);
  if (ret < 0) {
    avberr("send CVU %s failed: %d", label, errno);
  }
  return ret;
}

static uint16_t avb_aecp_msg_len(aecp_message_u *msg) {
  uint16_t cdl =
      (msg->header.control_data_len_h << 8) | msg->header.control_data_len;
  return AVTP_CDL_PREAMBLE_LEN + cdl;
}

/* AVB Lite CVU SRP wrapper. The embedded payload is a normal MSRP attribute;
 * synthesize a one-attribute MSRP buffer and route through the existing MSRP
 * handlers so talker/listener state logic stays in exactly one place. A
 * target_entity_id of 0 names no entity, so nothing is ever sent back, a
 * malformed message is dropped. */
int avb_process_aecp_cmd_cvu_srp(avb_state_s *state, aecp_message_u *msg,
                                 eth_addr_t *src_addr) {
  size_t msg_len = avb_aecp_msg_len(msg);
  if (msg_len < sizeof(aecp_cvu_common_s) + sizeof(msrp_attr_header_s)) {
    return OK;
  }

  uint8_t *payload = ((uint8_t *)msg) + sizeof(aecp_cvu_common_s);
  msrp_attr_header_s *attr = (msrp_attr_header_s *)payload;
  size_t attr_size = octets_to_uint(attr->attr_list_len, 2) + 4;
  size_t max_attr = msg_len - sizeof(aecp_cvu_common_s);

  if (attr_size < sizeof(msrp_attr_header_s) || attr_size > max_attr ||
      attr_size > sizeof(((msrp_msgbuf_s *)0)->messages_raw)) {
    return OK;
  }

  msrp_msgbuf_s msrp_msg;
  memset(&msrp_msg, 0, sizeof(msrp_msg));
  memcpy(msrp_msg.messages_raw, attr, attr_size);

  /* CVU is endpoint-only (AVB Lite); MSRP dispatch flows through the
   * SM-driven RX entry point on port 0. mrp_rx_msrp walks the single
   * attribute in the wrapped buffer, runs SM transitions, and fires
   * the endpoint-side bookkeeping callbacks (talker DB, latency,
   * listener readiness). Its length counts the ProtocolVersion octet,
   * which the CVU wrapper doesn't carry; passing only the attribute
   * size made every CVU message look one octet short and get dropped
   * as malformed. */
  switch (attr->attr_type) {
  case msrp_attr_type_talker_advertise:
  case msrp_attr_type_talker_failed:
  case msrp_attr_type_listener:
    mrp_rx_msrp(state, 0, &msrp_msg, attr_size + 1, src_addr);
    break;
  default:
    avbdebug("CVU: unsupported MSRP attribute type 0x%02x", attr->attr_type);
    break;
  }
  return OK;
}

/* ---- Milan Vendor Unique (MVU) command handlers ---- */

/* Send an MVU response. The caller passes a pointer to a struct whose first
 * member is aecp_mvu_common_s (which starts with aecp_common_s.header).
 * Sets msg_type, status, control_data_length, then sends. */
static void avb_mvu_rsp_header(void *msg, uint16_t msg_len, uint8_t status) {
  aecp_mvu_common_s *mvu = (aecp_mvu_common_s *)msg;
  mvu->common.header.msg_type = aecp_msg_type_vendor_unique_response;
  mvu->common.header.status_valtime = status;
  uint16_t cdl = msg_len - AVTP_CDL_PREAMBLE_LEN;
  mvu->common.header.control_data_len_h = (cdl >> 8) & 0x07;
  mvu->common.header.control_data_len = cdl & 0xFF;
  mvu->u = 0; /* direct response, not notification */
}

static int avb_send_mvu_response(avb_state_s *state, void *msg,
                                 eth_addr_t *src_addr, uint16_t msg_len,
                                 uint8_t status) {
  struct timespec ts;
  avb_mvu_rsp_header(msg, msg_len, status);
  int ret = avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts, src_addr);
  if (ret < 0)
    avberr("send MVU response failed: %d", errno);
  return ret;
}

/* GET_MILAN_INFO (MVU 0x0000) — returns Milan protocol info.
 *
 * Hive uses the success/failure of this command to decide whether an entity
 * is Milan-compatible. When Milan-compliant mode is disabled we reflect the
 * command with NOT_IMPLEMENTED so Hive treats us as non-Milan and skips
 * Milan-specific validation — useful for interop with pure IEEE 1722.1
 * controllers/talkers that refuse to connect to Milan-advertised devices. */
int avb_process_aecp_cmd_mvu_get_milan_info(avb_state_s *state,
                                            aecp_message_u *msg,
                                            eth_addr_t *src_addr) {
  if (!state->config.milan_compliant) {
    /* Reflect command with NOT_IMPLEMENTED — same length as incoming */
    uint16_t cdl =
        (msg->header.control_data_len_h << 8) | msg->header.control_data_len;
    uint16_t msg_len = AVTP_CDL_PREAMBLE_LEN + cdl;
    return avb_send_mvu_response(state, msg, src_addr, msg_len,
                                 aecp_status_not_implemented);
  }

  aecp_mvu_get_milan_info_rsp_s rsp;
  memset(&rsp, 0, sizeof(rsp));
  memcpy(&rsp.mvu, msg, sizeof(aecp_mvu_common_s));

  uint32_t protocol_version = 1;
  int_to_octets(&protocol_version, rsp.protocol_version, 4);
  uint32_t features = 0x04; /* bit 29: MVU_BINDING */
  int_to_octets(&features, rsp.features_flags, 4);
  rsp.specification_version[0] = 1;
  rsp.specification_version[1] = 3;

  return avb_send_mvu_response(state, &rsp, src_addr, sizeof(rsp),
                               aecp_status_success);
}

/* GET_SYSTEM_UNIQUE_ID (MVU 0x0002) — returns system-wide unique ID */
int avb_process_aecp_cmd_mvu_get_system_unique_id(avb_state_s *state,
                                                  aecp_message_u *msg,
                                                  eth_addr_t *src_addr) {
  aecp_mvu_get_system_unique_id_rsp_s rsp;
  memset(&rsp, 0, sizeof(rsp));
  memcpy(&rsp.mvu, msg, sizeof(aecp_mvu_common_s));
  /* number: 0 (not assigned), name: empty string (defaults) */

  return avb_send_mvu_response(state, &rsp, src_addr, sizeof(rsp),
                               aecp_status_success);
}

static int avb_send_listener_talker_command(avb_state_s *state,
                                            acmp_message_s *msg,
                                            bool disconnect, bool mvu_bind);

/* BIND_STREAM / UNBIND_STREAM (MVU 0x0005 / 0x0006)
 * Binds/unbinds a listener stream input to a talker.
 * BIND layout after aecp_mvu_s: flags(2) descriptor_type(2) descriptor_index(2)
 *   talker_entity_id(8) talker_stream_index(2) reserved(2)
 * UNBIND layout after aecp_mvu_s: reserved(2) descriptor_type(2)
 *   descriptor_index(2) */
int avb_process_aecp_cmd_mvu_bind_stream(avb_state_s *state,
                                         aecp_message_u *msg,
                                         eth_addr_t *src_addr, bool unbind) {
  /* UNBIND_STREAM */
  if (unbind) {
    aecp_mvu_unbind_stream_s *cmd = (aecp_mvu_unbind_stream_s *)msg;
    uint16_t desc_type = octets_to_uint(cmd->descriptor_type, 2);
    uint16_t desc_index = octets_to_uint(cmd->descriptor_index, 2);

    if (desc_type != aem_desc_type_stream_input ||
        desc_index >= state->num_input_streams) {
      return avb_send_mvu_response(state, cmd, src_addr, sizeof(*cmd),
                                   aecp_status_no_such_descriptor);
    }

    /* Per Milan §5.5.3.6.45, UNBIND_STREAM is equivalent to DISCONNECT_RX for
     * local listener state. Synthesize an ACMP message from the current binding
     * and route through the shared CONNECT/DISCONNECT_RX path. */
    avb_listener_stream_s *stream = &state->input_streams[desc_index];
    static const uint8_t unbound[UNIQUE_ID_LEN] = {0};
    bool was_bound = memcmp(stream->talker_id, unbound, UNIQUE_ID_LEN) != 0;
    acmp_message_s synth = {0};
    memcpy(synth.talker_entity_id, stream->talker_id, UNIQUE_ID_LEN);
    memcpy(synth.talker_uid, stream->talker_uid, 2);
    memcpy(synth.listener_entity_id, state->own_entity.summary.entity_id,
           UNIQUE_ID_LEN);
    int_to_octets(&desc_index, synth.listener_uid, 2);
    memcpy(synth.controller_entity_id, msg->common.controller_entity_id,
           UNIQUE_ID_LEN);

    int ret = avb_process_acmp_connect_rx_command(state, &synth, true, true);
    if (ret >= 0) {
      ret = avb_send_mvu_response(state, cmd, src_addr, sizeof(*cmd),
                                  aecp_status_success);
      avb_send_listener_talker_command(state, &synth, true, true);
      if (was_bound)
        avb_unsol_notify(state, cmd, sizeof(*cmd), avb_unsol_kind_mvu,
                         msg->common.controller_entity_id, src_addr);
    } else {
      ret = avb_send_mvu_response(state, cmd, src_addr, sizeof(*cmd),
                                  aecp_status_bad_arguments);
    }
    avbinfo("MVU: unbind stream input %d", desc_index);
    avb_persist_append_input_stream(state, desc_index);
    return ret;
  }

  /* BIND_STREAM */
  aecp_mvu_bind_stream_s *cmd = (aecp_mvu_bind_stream_s *)msg;
  uint16_t desc_type = octets_to_uint(cmd->descriptor_type, 2);
  uint16_t desc_index = octets_to_uint(cmd->descriptor_index, 2);

  if (desc_type != aem_desc_type_stream_input ||
      desc_index >= state->num_input_streams) {
    return avb_send_mvu_response(state, cmd, src_addr, sizeof(*cmd),
                                 aecp_status_no_such_descriptor);
  }

  avb_listener_stream_s *stream = &state->input_streams[desc_index];
  bool was_wait = stream->stream_flags.streaming_wait;
  bool same_talker =
      memcmp(stream->talker_id, cmd->talker_entity_id, UNIQUE_ID_LEN) == 0 &&
      memcmp(stream->talker_uid, cmd->talker_stream_index, 2) == 0;
  uint16_t flags = octets_to_uint(cmd->flags, 2);
  /* Milan v1.3 Table 5.19: the bit column labels STREAMING_WAIT as
   * "bit 15" (MSB-first labeling) but the value column gives the wire
   * value 0x0001, and the value column is authoritative. The earlier
   * 0x8000 read here was a misreading of that labeling convention. */
  stream->stream_flags.streaming_wait = (flags & 0x0001) ? 1 : 0;

  acmp_message_s synth = {0};
  memcpy(synth.talker_entity_id, cmd->talker_entity_id, UNIQUE_ID_LEN);
  memcpy(synth.talker_uid, cmd->talker_stream_index, 2);
  memcpy(synth.listener_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  uint16_t listener_uid = desc_index;
  int_to_octets(&listener_uid, synth.listener_uid, 2);
  memcpy(synth.controller_entity_id, msg->common.controller_entity_id,
         UNIQUE_ID_LEN);

  int ret = avb_process_acmp_connect_rx_command(state, &synth, false, true);
  if (ret >= 0) {
    ret = avb_send_mvu_response(state, cmd, src_addr, sizeof(*cmd),
                                aecp_status_success);
    avb_send_listener_talker_command(state, &synth, false, true);
    if (!same_talker || was_wait != stream->stream_flags.streaming_wait)
      avb_unsol_notify(state, cmd, sizeof(*cmd), avb_unsol_kind_mvu,
                       msg->common.controller_entity_id, src_addr);
  } else {
    ret = avb_send_mvu_response(state, cmd, src_addr, sizeof(*cmd),
                                aecp_status_bad_arguments);
  }
  avbinfo("MVU: bind stream input %d to talker", desc_index);
  avb_persist_append_input_stream(state, desc_index);
  return ret;
}

static uint8_t s_mcr_user_prio = 192;
static uint8_t s_mcr_domain_name[64] = "DEFAULT";

/* SET/GET_MEDIA_CLOCK_REFERENCE_INFO (MVU 0x0003 / 0x0004)
 * Layout: clock_domain_index(2), flags(1), reserved(1), default_mcr_prio(1),
 * user_mcr_prio(1), reserved(4), media_clock_domain_name(64).
 * The command is mandatory for Milan PAADs; Hive sends it during Milan stream
 * binding, so replying NOT_IMPLEMENTED makes connection fail as unsupported. */
int avb_process_aecp_cmd_mvu_media_clock_ref_info(avb_state_s *state,
                                                  aecp_message_u *msg,
                                                  eth_addr_t *src_addr,
                                                  bool set) {
  (void)state;
  aecp_mvu_media_clock_ref_info_s *cmd = (aecp_mvu_media_clock_ref_info_s *)msg;
  uint16_t clock_domain_index = octets_to_uint(cmd->clock_domain_index, 2);

  aecp_mvu_media_clock_ref_info_s rsp;
  memset(&rsp, 0, sizeof(rsp));
  memcpy(&rsp.mvu, &cmd->mvu, sizeof(aecp_mvu_common_s));
  memcpy(rsp.clock_domain_index, cmd->clock_domain_index, 2);

  if (clock_domain_index != 0) {
    return avb_send_mvu_response(state, &rsp, src_addr, sizeof(rsp),
                                 aecp_status_no_such_descriptor);
  }

  /* Milan Table 5.18: bit values are 0x01 (user_mcr_prio valid) and
   * 0x02 (media_clock_domain_name valid). We support changing both. */
  bool changed = false;
  if (set) {
    if ((cmd->flags & 0x01) && s_mcr_user_prio != cmd->user_mcr_prio) {
      s_mcr_user_prio = cmd->user_mcr_prio;
      changed = true;
    }
    if ((cmd->flags & 0x02) &&
        memcmp(s_mcr_domain_name, cmd->media_clock_domain_name,
               sizeof(s_mcr_domain_name)) != 0) {
      memcpy(s_mcr_domain_name, cmd->media_clock_domain_name,
             sizeof(s_mcr_domain_name));
      changed = true;
    }
  }

  rsp.flags = 0x03;
  rsp.default_mcr_prio = 192; /* Stageboxes/audio interfaces */
  rsp.user_mcr_prio = s_mcr_user_prio;
  memcpy(rsp.media_clock_domain_name, s_mcr_domain_name,
         sizeof(rsp.media_clock_domain_name));

  int ret = avb_send_mvu_response(state, &rsp, src_addr, sizeof(rsp),
                                  aecp_status_success);
  if (changed)
    avb_unsol_notify(state, &rsp, sizeof(rsp), avb_unsol_kind_mvu,
                     msg->common.controller_entity_id, src_addr);
  return ret;
}

/* Build the GET_STREAM_INPUT_INFO_EX response, header included */
aecp_status_t avb_fill_rsp_mvu_stream_input_info_ex(
    avb_state_s *state, aecp_mvu_get_stream_input_info_ex_s *cmd,
    aecp_mvu_get_stream_input_info_ex_rsp_s *rsp) {
  uint16_t desc_index = octets_to_uint(cmd->descriptor_index, 2);
  memset(rsp, 0, sizeof(*rsp));
  memcpy(&rsp->mvu, &cmd->mvu, sizeof(aecp_mvu_common_s));
  memcpy(rsp->descriptor_type, cmd->descriptor_type, 2);
  memcpy(rsp->descriptor_index, cmd->descriptor_index, 2);
  aecp_status_t status = aecp_status_success;
  if (desc_index >= state->num_input_streams) {
    status = aecp_status_no_such_descriptor;
  } else {
    avb_listener_stream_s *stream = &state->input_streams[desc_index];
    memcpy(rsp->talker_entity_id, stream->talker_id, UNIQUE_ID_LEN);
    memcpy(rsp->talker_unique_id, stream->talker_uid, 2);
    /* probing_status (Milan Table 5.22): 0=Disabled, 3=Completed.
     * acmp_status mirrors IEEE 1722.1 ACMP status (0=SUCCESS). */
    uint8_t probing = stream->connected ? 3 : 0;
    uint8_t acmp = 0;
    rsp->probing_acmp_status = ((probing << 5) & 0xe0) | (acmp & 0x1f);
  }
  avb_mvu_rsp_header(rsp, sizeof(*rsp), status);
  return status;
}

/* GET_STREAM_INPUT_INFO_EX (MVU 0x0007)
 * Command layout after aecp_mvu_s: reserved(2) descriptor_type(2)
 *   descriptor_index(2)
 * Response adds: talker_entity_id(8) talker_unique_id(2)
 *   probing_acmp_status(1) reserved(1) */
int avb_process_aecp_cmd_mvu_get_stream_input_info_ex(avb_state_s *state,
                                                      aecp_message_u *msg,
                                                      eth_addr_t *src_addr) {
  aecp_mvu_get_stream_input_info_ex_s *cmd =
      (aecp_mvu_get_stream_input_info_ex_s *)msg;
  aecp_mvu_get_stream_input_info_ex_rsp_s rsp;
  aecp_status_t status = avb_fill_rsp_mvu_stream_input_info_ex(state, cmd, &rsp);
  return avb_send_mvu_response(state, &rsp, src_addr, sizeof(rsp), status);
}


/* AVB Lite status query, profiles/avb_lite.md §2.4. */

static void avb_put_be32(uint8_t *out, uint32_t value) {
  out[0] = (uint8_t)(value >> 24);
  out[1] = (uint8_t)(value >> 16);
  out[2] = (uint8_t)(value >> 8);
  out[3] = (uint8_t)value;
}

/* Bandwidth of the streams this entity is sending, in kb/s, as the §6
 * admission rule counts it: each copy's TSpec frames plus Ethernet
 * overhead per class interval, each unicast copy counted separately. */
static uint32_t avb_lite_committed_egress_kbps(avb_state_s *state) {
  uint64_t bps = 0;
  for (int i = 0; i < state->num_output_streams; i++) {
    avb_talker_stream_s *stream = &state->output_streams[i];
    if (!stream->streaming)
      continue;
    uint32_t copies = 1;
    if (state->avb_lite && stream->tx_da_count > 1)
      copies = stream->tx_da_count;
    bps += (uint64_t)avb_stream_out_copy_bps(state, i) * copies;
  }
  return (uint32_t)(bps / 1000u);
}

static void avb_lite_status_fill(avb_state_s *state, uint8_t *body) {
  struct ptpd_status_s *ptp = &state->ptp_status;
  memset(body, 0, LITE_STATUS_BODY_LEN);
  uint8_t flags = 0;
  if (state->config.avb_lite_compliant)
    flags |= LITE_STATUS_FLAG_CAPABLE;
  if (state->avb_lite)
    flags |= LITE_STATUS_FLAG_ACTIVE;
  bool offset_valid =
      ptp->clock_source_selected && ptp->last_clock_update.tv_sec != 0;
  if (offset_valid)
    flags |= LITE_STATUS_FLAG_OFFSET_VALID;
  if (state->config.talker)
    flags |= LITE_STATUS_FLAG_EGRESS_VALID;
  if (state->lite_config_flags & LITE_CONFIG_FLAG_ESCALATION_ALLOWED)
    flags |= LITE_STATUS_FLAG_ESCALATION_ALLOWED;
  body[0] = flags;
  body[1] = state->avb_lite ? ptp->avb_lite_fallback_reason : 0;
  body[2] = ptp->ptp_profile == ptp_profile_gptp ? 0 : 1;
  body[3] = ptp->domain;
  memcpy(&body[4], state->msrp_mappings[0].vlan_id, 2);
  body[6] = state->config.talker ? CONFIG_ESP_AVB_LITE_UNICAST_FANOUT : 0;
  avb_put_be32(&body[8], state->port[0].link_speed_mbps);
  avb_put_be32(&body[12], avb_lite_committed_egress_kbps(state));
  /* Grandmaster followed, or this clock's own identity when it is the
   * grandmaster (matches GET_AVB_INFO). */
  if (ptp->clock_source_selected)
    memcpy(&body[16], ptp->clock_source_info.btc_id, 8);
  else
    memcpy(&body[16], ptp->own_identity_info.id, 8);
  int64_t offset = ptp->last_delta_ns;
  if (offset > INT32_MAX)
    offset = INT32_MAX;
  if (offset < INT32_MIN)
    offset = INT32_MIN;
  avb_put_be32(&body[24], (uint32_t)(int32_t)offset);
}

/* Header of an AVB Lite / AVB Wireless vendor unique response */
static void avb_vendor_rsp_header(aecp_common_s *common, uint16_t msg_len,
                                  uint8_t status) {
  common->header.subtype = avtp_subtype_aecp;
  common->header.msg_type = aecp_msg_type_vendor_unique_response;
  common->header.status_valtime = status;
  uint16_t cdl = msg_len - AVTP_CDL_PREAMBLE_LEN;
  common->header.control_data_len_h = (cdl >> 8) & 0x07;
  common->header.control_data_len = cdl & 0xFF;
}

static int avb_lite_status_send(avb_state_s *state, aecp_lite_status_s *rsp,
                                uint16_t msg_len, uint8_t status,
                                eth_addr_t *dest_addr) {
  struct timespec ts;
  avb_vendor_rsp_header(&rsp->common, msg_len, status);
  int ret =
      avb_net_send_to(state, ethertype_avtp, rsp, msg_len, &ts, dest_addr);
  if (ret < 0)
    avberr("send AVB Lite status response failed: %d", errno);
  return ret;
}

/* SET_LITE_CONFIG: set how the interface runs AVB Lite. The response
 * carries the resulting configuration; a change is persisted and
 * reported with an unsolicited GET_LITE_STATUS. */
static int avb_process_aecp_cmd_lite_config(avb_state_s *state,
                                            aecp_message_u *msg,
                                            eth_addr_t *src_addr) {
  aecp_lite_config_s rsp;
  const uint16_t echo_len = offsetof(aecp_lite_config_s, config_flags);
  memset(&rsp, 0, sizeof(rsp));
  memcpy(&rsp, msg, echo_len);
  uint16_t index = octets_to_uint(rsp.avb_interface_index, 2);
  uint16_t msg_len = avb_aecp_msg_len(msg);
  /* Every response carries the full layout; the configuration is the
   * interface's, none for an interface the endpoint does not have. */
  if (index != 0) {
    return avb_lite_status_send(state, (aecp_lite_status_s *)&rsp, sizeof(rsp),
                                aecp_status_no_such_descriptor, src_addr);
  }
  aecp_status_t status = aecp_status_success;
  uint8_t requested = 0;
  if (msg_len < sizeof(aecp_lite_config_s)) {
    status = aecp_status_bad_arguments;
  } else {
    const aecp_lite_config_s *cmd = (const aecp_lite_config_s *)msg;
    requested = cmd->config_flags;
    bool reserved_set = (requested & ~LITE_CONFIG_FLAGS_KNOWN) ||
                        cmd->reserved[0] || cmd->reserved[1] ||
                        cmd->reserved[2];
    if (state->locked &&
        memcmp(state->locked_by, rsp.common.controller_entity_id,
               UNIQUE_ID_LEN) != 0) {
      status = aecp_status_entity_locked;
    } else if (state->acquired &&
               memcmp(state->acquired_by, rsp.common.controller_entity_id,
                      UNIQUE_ID_LEN) != 0) {
      status = aecp_status_entity_acquired;
    } else if (reserved_set) {
      status = aecp_status_bad_arguments;
    }
  }
  if (status == aecp_status_success &&
      requested != state->lite_config_flags) {
    state->lite_config_flags = requested;
    avb_persist_request_save(state);
    avbinfo("AVB Lite: escalation %s by controller",
            (requested & LITE_CONFIG_FLAG_ESCALATION_ALLOWED) ? "allowed"
                                                              : "not allowed");
  }
  rsp.config_flags = state->lite_config_flags;
  int ret = avb_lite_status_send(state, (aecp_lite_status_s *)&rsp,
                                 sizeof(rsp), status, src_addr);
  if (status == aecp_status_success)
    avb_lite_status_tick(state);
  return ret;
}

int avb_process_aecp_cmd_lite_status(avb_state_s *state, aecp_message_u *msg,
                                     eth_addr_t *src_addr) {
  aecp_lite_status_s rsp;
  const uint16_t echo_len = offsetof(aecp_lite_status_s, body);
  memset(&rsp, 0, sizeof(rsp));
  memcpy(&rsp, msg, echo_len);
  uint16_t command_type = octets_to_uint(rsp.command_type, 2) & 0x7FFF;
  uint16_t index = octets_to_uint(rsp.avb_interface_index, 2);
  /* An endpoint without AVB Lite support answers NOT_IMPLEMENTED. */
  if (!state->config.avb_lite_compliant) {
    return avb_lite_status_send(state, &rsp, echo_len,
                                aecp_status_not_implemented, src_addr);
  }
  if (command_type == LITE_STATUS_CMD_SET_CONFIG)
    return avb_process_aecp_cmd_lite_config(state, msg, src_addr);
  if (command_type != LITE_STATUS_CMD_GET) {
    return avb_lite_status_send(state, &rsp, echo_len,
                                aecp_status_not_implemented, src_addr);
  }
  if (index != 0) {
    return avb_lite_status_send(state, &rsp, echo_len,
                                aecp_status_no_such_descriptor, src_addr);
  }
  avb_lite_status_fill(state, rsp.body);
  return avb_lite_status_send(state, &rsp, sizeof(rsp), aecp_status_success,
                              src_addr);
}

/* Send the status unsolicited when anything but the offset changed, or
 * when the offset crossed the §9 alarm threshold. Runs from the periodic
 * loop, so a change is reported within one PTP status interval. */
void avb_lite_status_tick(avb_state_s *state) {
  uint8_t body[LITE_STATUS_BODY_LEN];
  avb_lite_status_fill(state, body);
  int32_t offset = (int32_t)(((uint32_t)body[24] << 24) |
                             ((uint32_t)body[25] << 16) |
                             ((uint32_t)body[26] << 8) | body[27]);
  bool alarm = (body[0] & LITE_STATUS_FLAG_OFFSET_VALID) &&
               (offset > LITE_STATUS_OFFSET_ALARM_NS ||
                offset < -LITE_STATUS_OFFSET_ALARM_NS);
  bool changed = !state->lite_status_sent_valid ||
                 memcmp(body, state->lite_status_sent,
                        LITE_STATUS_BODY_LEN - 4) != 0 ||
                 alarm != state->lite_offset_alarm;
  if (!changed)
    return;
  memcpy(state->lite_status_sent, body, LITE_STATUS_BODY_LEN);
  state->lite_status_sent_valid = true;
  state->lite_offset_alarm = alarm;

  uint8_t protocol_id[] = LITE_STATUS_PROTOCOL_ID;
  aecp_lite_status_s rsp;
  memset(&rsp, 0, sizeof(rsp));
  memcpy(rsp.common.target_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  memcpy(rsp.protocol_id, protocol_id, sizeof(rsp.protocol_id));
  rsp.command_type[0] = 0x80; // u = 1, GET_LITE_STATUS
  memcpy(rsp.body, body, LITE_STATUS_BODY_LEN);
  avb_vendor_rsp_header(&rsp.common, sizeof(rsp), aecp_status_success);
  avb_unsol_notify(state, &rsp, sizeof(rsp), avb_unsol_kind_vendor, NULL,
                   NULL);
}

/* AVB Wireless (profiles/avb_wireless.md §5). A station answers for its
 * Wi-Fi interface; a wired interface answers NOT_SUPPORTED. */
static bool avb_wireless_station(const avb_state_s *state) {
  return state->port[0].medium == avb_port_medium_wifi_ftm &&
         state->port[0].wifi_mode == avb_port_wifi_mode_sta;
}

static void avb_put_be16(uint8_t *out, uint16_t value) {
  out[0] = (uint8_t)(value >> 8);
  out[1] = (uint8_t)value;
}

#ifdef CONFIG_ESP_AVB_ROLE_ENDPOINT_WIRELESS
/* Link fields at body offsets 2..8 and the BSSID. esp_wifi_sta_get_ap_info
 * fails transiently under RX load, so the last answer stands until the
 * station is known to be disassociated. */
static void avb_wireless_link_fill(uint8_t *body) {
  static wifi_ap_record_t s_ap;
  static bool s_ap_known;
  wifi_ap_record_t ap;
  esp_err_t result = esp_wifi_sta_get_ap_info(&ap);
  if (result == ESP_OK) {
    s_ap = ap;
    s_ap_known = true;
  } else if (result == ESP_ERR_WIFI_NOT_CONNECT) {
    s_ap_known = false;
  }
  body[7] = 0x7F; // rssi not known
  if (!s_ap_known)
    return;
  body[2] = s_ap.primary <= 14 ? 1 : 2; // band: 2.4 GHz, else 5 GHz
  body[3] = s_ap.primary;
  uint16_t width_mhz = 0;
  uint8_t generation = 0;
  wifi_phy_mode_t phy_mode;
  if (esp_wifi_sta_get_negotiated_phymode(&phy_mode) == ESP_OK) {
    switch (phy_mode) {
    case WIFI_PHY_MODE_11B:
    case WIFI_PHY_MODE_11G:
    case WIFI_PHY_MODE_11A:
      generation = 3;
      width_mhz = 20;
      break;
    case WIFI_PHY_MODE_HT20:
      generation = 4;
      width_mhz = 20;
      break;
    case WIFI_PHY_MODE_HT40:
      generation = 4;
      width_mhz = 40;
      break;
    case WIFI_PHY_MODE_VHT20:
      generation = 5;
      width_mhz = 20;
      break;
    case WIFI_PHY_MODE_HE20:
      generation = 6;
      width_mhz = 20;
      break;
    default: // LR is not an IEEE PHY
      break;
    }
  }
  avb_put_be16(&body[4], width_mhz);
  body[6] = generation;
  body[7] = (uint8_t)s_ap.rssi;
  /* phy_rate (body[8..9]) stays 0: the SDK does not report the current
   * transmit rate. */
  memcpy(&body[32], s_ap.bssid, 6);
}
#endif

_Static_assert(sizeof(((avb_state_s *)0)->wireless_status_sent) ==
                   WIRELESS_STATUS_BODY_LEN,
               "the sent copy holds one status body");

/* The station's status from profile offset 4. listeners_unserved, the
 * downlink and uplink counters, frame_budget, frames_committed and
 * station_count are an access point's and stay 0. */
static void avb_wireless_status_fill(avb_state_s *state, uint8_t *body) {
  memset(body, 0, WIRELESS_STATUS_BODY_LEN);
  ptpd_wifi_sta_status_t sta;
  if (ptpd_wifi_sta_status(0, &sta) != 0) {
    memset(&sta, 0, sizeof(sta));
    sta.time_mode = ptp_wifi_time_mode_none;
    sta.ftm_success = PTP_WIFI_STATUS_UNKNOWN;
    sta.ftm_burst_frames = PTP_WIFI_STATUS_UNKNOWN;
    sta.ftm_burst_duration = PTP_WIFI_STATUS_UNKNOWN;
    sta.ftm_min_delta = PTP_WIFI_STATUS_UNKNOWN;
    sta.time_age_ms = PTP_WIFI_STATUS_AGE_NONE;
  }
  uint8_t flags = 0;
  if (sta.locked)
    flags |= WIRELESS_FLAG_LOCKED;
  if (sta.holdover)
    flags |= WIRELESS_FLAG_HOLDOVER;
  if (sta.servo_error_valid)
    flags |= WIRELESS_FLAG_SERVO_ERROR_VALID;
  if (sta.rtt_valid)
    flags |= WIRELESS_FLAG_RTT_VALID;
  body[0] = flags;
  body[1] = (uint8_t)sta.time_mode;
#ifdef CONFIG_ESP_AVB_ROLE_ENDPOINT_WIRELESS
  avb_wireless_link_fill(body);
#else
  body[7] = 0x7F;
#endif
  body[10] = sta.ftm_success;
  body[11] = sta.as_capable_reason;
  body[12] = sta.ftm_burst_frames;
  body[14] = sta.ftm_burst_duration;
  body[15] = sta.ftm_min_delta;
  avb_put_be32(&body[16], sta.rtt_valid ? (uint32_t)sta.rtt_ns : 0);
  avb_put_be32(&body[20],
               sta.servo_error_valid ? (uint32_t)sta.servo_error_ns : 0);
  avb_put_be32(&body[24], sta.association_age_s);
  avb_put_be16(&body[28], sta.time_age_ms);
  avb_put_be16(&body[30], sta.ap_resets);
  memcpy(&body[38], sta.ap_port_identity, 10);
}

static int avb_wireless_send(avb_state_s *state, void *rsp, uint16_t msg_len,
                             uint8_t status, eth_addr_t *dest_addr) {
  struct timespec ts;
  avb_vendor_rsp_header(rsp, msg_len, status);
  int ret =
      avb_net_send_to(state, ethertype_avtp, rsp, msg_len, &ts, dest_addr);
  if (ret < 0)
    avberr("send AVB Wireless response failed: %d", errno);
  return ret;
}

/* SET_WIRELESS_CONFIG: CLASS_A_ALLOWED is an access point's setting, so a
 * station accepts only all flags clear. */
static int avb_process_aecp_cmd_wireless_config(avb_state_s *state,
                                                aecp_message_u *msg,
                                                eth_addr_t *src_addr) {
  aecp_wireless_config_s rsp;
  const uint16_t echo_len = offsetof(aecp_wireless_config_s, config_flags);
  memset(&rsp, 0, sizeof(rsp));
  memcpy(&rsp, msg, echo_len);
  uint16_t index = octets_to_uint(rsp.avb_interface_index, 2);
  aecp_status_t status = aecp_status_success;
  if (index != 0) {
    status = aecp_status_no_such_descriptor;
  } else if (!avb_wireless_station(state)) {
    status = aecp_status_not_supported;
  } else if (avb_aecp_msg_len(msg) < sizeof(aecp_wireless_config_s)) {
    status = aecp_status_bad_arguments;
  } else {
    const aecp_wireless_config_s *cmd = (const aecp_wireless_config_s *)msg;
    if (state->locked &&
        memcmp(state->locked_by, rsp.common.controller_entity_id,
               UNIQUE_ID_LEN) != 0) {
      status = aecp_status_entity_locked;
    } else if (state->acquired &&
               memcmp(state->acquired_by, rsp.common.controller_entity_id,
                      UNIQUE_ID_LEN) != 0) {
      status = aecp_status_entity_acquired;
    } else if (cmd->config_flags || cmd->reserved[0] || cmd->reserved[1] ||
               cmd->reserved[2]) {
      status = aecp_status_bad_arguments;
    }
  }
  return avb_wireless_send(state, &rsp, sizeof(rsp), status, src_addr);
}

static int avb_process_aecp_cmd_wireless_status(avb_state_s *state,
                                                aecp_message_u *msg,
                                                eth_addr_t *src_addr) {
  aecp_wireless_status_s rsp;
  const uint16_t echo_len = offsetof(aecp_wireless_status_s, body);
  memset(&rsp, 0, sizeof(rsp));
  memcpy(&rsp, msg, echo_len);
  uint16_t command_type = octets_to_uint(rsp.command_type, 2) & 0x7FFF;
  uint16_t index = octets_to_uint(rsp.avb_interface_index, 2);
  if (command_type == WIRELESS_CMD_SET_CONFIG)
    return avb_process_aecp_cmd_wireless_config(state, msg, src_addr);
  if (command_type != WIRELESS_CMD_GET_STATUS) {
    return avb_wireless_send(state, &rsp, echo_len,
                             aecp_status_not_implemented, src_addr);
  }
  if (index != 0) {
    return avb_wireless_send(state, &rsp, echo_len,
                             aecp_status_no_such_descriptor, src_addr);
  }
  if (!avb_wireless_station(state)) {
    return avb_wireless_send(state, &rsp, echo_len, aecp_status_not_supported,
                             src_addr);
  }
  avb_wireless_status_fill(state, rsp.body);
  return avb_wireless_send(state, &rsp, sizeof(rsp), aecp_status_success,
                           src_addr);
}

/* Body ranges whose change the profile reports unsolicited: flags through
 * phy_generation, as_capable_reason through ftm_min_delta (the granted
 * burst and listeners_unserved), bssid and ap_port_identity, and
 * frame_budget through station_count. RSSI, the measurements and the
 * counters are polled. */
static bool avb_wireless_status_changed(const uint8_t *body,
                                        const uint8_t *sent) {
  return memcmp(&body[0], &sent[0], 7) != 0 ||
         memcmp(&body[11], &sent[11], 5) != 0 ||
         memcmp(&body[32], &sent[32], 16) != 0 ||
         memcmp(&body[64], &sent[64], 10) != 0;
}

/* Runs from the main loop; checks for a change once a second. */
void avb_wireless_status_tick(avb_state_s *state) {
  if (!avb_wireless_station(state))
    return;
  int64_t now_us = esp_timer_get_time();
  if (state->wireless_status_tick_us &&
      now_us - state->wireless_status_tick_us < 1000000)
    return;
  state->wireless_status_tick_us = now_us;
  uint8_t body[WIRELESS_STATUS_BODY_LEN];
  avb_wireless_status_fill(state, body);
  bool changed = !state->wireless_status_sent_valid ||
                 avb_wireless_status_changed(body,
                                             state->wireless_status_sent);
  if (!changed)
    return;
  memcpy(state->wireless_status_sent, body, WIRELESS_STATUS_BODY_LEN);
  state->wireless_status_sent_valid = true;

  uint8_t protocol_id[] = WIRELESS_STATUS_PROTOCOL_ID;
  aecp_wireless_status_s rsp;
  memset(&rsp, 0, sizeof(rsp));
  memcpy(rsp.common.target_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  memcpy(rsp.protocol_id, protocol_id, sizeof(rsp.protocol_id));
  rsp.command_type[0] = 0x80; // u = 1, GET_WIRELESS_STATUS
  memcpy(rsp.body, body, WIRELESS_STATUS_BODY_LEN);
  avb_vendor_rsp_header(&rsp.common, sizeof(rsp), aecp_status_success);
  avb_unsol_notify(state, &rsp, sizeof(rsp), avb_unsol_kind_vendor, NULL,
                   NULL);
}

/* Process AECP command register unsolicited notification.
 * Response body is target + controller + seq + u+cmd_type + flags = 24
 * bytes, so cdl = 24 and the on-wire frame is 28 bytes (4-byte AVTP
 * common header + cdl). Previously this handler sent 44 bytes from a
 * 28-byte stack buffer (leaking 16 bytes of stack memory) and echoed
 * whatever cdl the command carried — which some Hive versions reject
 * because the declared cdl then doesn't match the frame's effective
 * body length. */
int avb_process_aecp_cmd_register_unsol_notif(avb_state_s *state,
                                              aecp_message_u *msg,
                                              eth_addr_t *src_addr) {
  int ret = OK;
  struct timespec ts;

  /* A command without the flags field registers as if they were 0
   * (IEEE 1722.1-2021 §7.4.37.1). */
  aecp_register_unsol_notif_s response;
  memset(&response, 0, sizeof(response));
  bool has_flags =
      avb_aecp_msg_len(msg) >= sizeof(aecp_register_unsol_notif_s);
  memcpy(&response, msg,
         has_flags ? sizeof(response)
                   : offsetof(aecp_register_unsol_notif_s, flags));
  response.common.header.msg_type = aecp_msg_type_aem_response;
  response.common.header.status_valtime =
      avb_unsol_register(state, &msg->common.controller_entity_id, src_addr,
                         response.flags.time_limited);

  uint16_t cdl = sizeof(aecp_register_unsol_notif_s) - AVTP_CDL_PREAMBLE_LEN;
  response.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  response.common.header.control_data_len = cdl & 0xFF;

  uint16_t msg_len = sizeof(aecp_register_unsol_notif_s);
  ret =
      avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP register unsolicited notification response failed: %d",
           errno);
  }
  return ret;
}

/* Process AECP command deregister unsolicited notification. Same
 * size/cdl hygiene as the register handler above. */
int avb_process_aecp_cmd_deregister_unsol_notif(avb_state_s *state,
                                                aecp_message_u *msg,
                                                eth_addr_t *src_addr) {
  int ret = OK;
  struct timespec ts;

  aecp_register_unsol_notif_s response;
  memset(&response, 0, sizeof(response));
  memcpy(&response, msg, sizeof(aecp_register_unsol_notif_s));
  response.common.header.msg_type = aecp_msg_type_aem_response;

  uint16_t cdl = sizeof(aecp_register_unsol_notif_s) - AVTP_CDL_PREAMBLE_LEN;
  response.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  response.common.header.control_data_len = cdl & 0xFF;

  uint16_t msg_len = sizeof(aecp_register_unsol_notif_s);
  ret =
      avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP deregister unsolicited notification response failed: %d",
           errno);
  }
  avb_unsol_deregister(state, &msg->common.controller_entity_id, src_addr);
  return ret;
}

int avb_process_aecp_cmd_acquire_entity(avb_state_s *state, aecp_message_u *msg,
                                        eth_addr_t *src_addr) {
  int ret;
  struct timespec ts;

  // owner id
  aecp_acquire_entity_s response = {0};
  memcpy(&response, msg, sizeof(aecp_acquire_entity_s));
  response.common.header.msg_type = aecp_msg_type_aem_response;
  /* Milan v1.3 §5.4.2.1: never SUCCESS, LOCK_ENTITY covers a controller's
   * atomic sequences. */
  bool refused = state->config.milan_compliant;
  if (refused) {
    response.common.header.status_valtime = aecp_status_not_supported;
  } else if (!msg->acquire_entity.release) {
    memcpy(response.owner_id, msg->common.controller_entity_id, UNIQUE_ID_LEN);
  }

  uint16_t msg_len = sizeof(aecp_acquire_entity_s);
  ret =
      avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts, src_addr);

  bool was_acquired = state->acquired;
  if (ret < 0) {
    avberr("send AECP Acquire Entity response failed: %d", errno);
  } else if (!refused) {
    if (msg->acquire_entity.release) {
      state->acquired = false;
    } else {
      state->acquired = true;
      memcpy(state->acquired_by, msg->common.controller_entity_id,
             UNIQUE_ID_LEN);
      state->last_acquired.tv_sec = ts.tv_sec;
      state->last_acquired.tv_usec = (suseconds_t)(ts.tv_nsec / 1000);
      /* The acquiring controller is implicitly registered (IEEE
       * 1722.1-2021 §7.5.2). */
      avb_unsol_register(state, &msg->common.controller_entity_id, src_addr,
                         false);
    }
    if (was_acquired != state->acquired)
      avb_unsol_notify(state, &response, msg_len, avb_unsol_kind_aem,
                       msg->common.controller_entity_id, src_addr);
  }
  return ret;
}

int avb_process_aecp_cmd_lock_entity(avb_state_s *state, aecp_message_u *msg,
                                     eth_addr_t *src_addr) {
  int ret;
  struct timespec ts;

  /* Only the owner unlocks, or locks again to restart the 60 s expiry
   * (Milan v1.3 §5.4.2.2); anyone else gets ENTITY_LOCKED and the owner's
   * ID. UNLOCK from a controller holding no lock is a query. */
  aecp_lock_entity_s response = {0};
  memcpy(&response, msg, sizeof(aecp_lock_entity_s));
  response.common.header.msg_type = aecp_msg_type_aem_response;
  aecp_status_t status = aecp_status_success;
  bool was_locked = state->locked;
  bool owner = state->locked &&
               memcmp(state->locked_by, msg->common.controller_entity_id,
                      UNIQUE_ID_LEN) == 0;
  if (octets_to_uint(msg->lock_entity.descriptor_type, 2) !=
      aem_desc_type_entity) {
    status = aecp_status_not_supported;
  } else if (state->locked && !owner) {
    status = aecp_status_entity_locked;
  } else if (msg->lock_entity.unlock) {
    state->locked = false;
    memset(state->locked_by, 0, UNIQUE_ID_LEN);
  } else {
    state->locked = true;
    memcpy(state->locked_by, msg->common.controller_entity_id, UNIQUE_ID_LEN);
    state->lock_expires_us = esp_timer_get_time() + AVB_LOCK_TIMEOUT_US;
  }
  response.common.header.status_valtime = status;
  memcpy(response.locked_id, state->locked_by, UNIQUE_ID_LEN);

  uint16_t msg_len = sizeof(aecp_lock_entity_s);
  ret =
      avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP Lock Entity response failed: %d", errno);
  }
  if (status == aecp_status_success && was_locked != state->locked)
    avb_unsol_notify(state, &response, msg_len, avb_unsol_kind_aem,
                     msg->common.controller_entity_id, src_addr);
  return ret;
}

int avb_process_aecp_cmd_entity_available(avb_state_s *state,
                                          aecp_message_u *msg,
                                          eth_addr_t *src_addr) {
  int ret;
  struct timespec ts;

  /* IEEE 1722.1-2021 Figure 7-29: the response reports who holds the
   * entity acquired and locked. */
  aecp_entity_available_rsp_s response;
  memset(&response, 0, sizeof(aecp_entity_available_rsp_s));
  memcpy(&response.common, &msg->common, sizeof(aecp_common_s));
  memcpy(&response.aem, &msg->basic.aem, sizeof(aecp_common_aem_s));
  response.common.header.msg_type = aecp_msg_type_aem_response;
  response.entity_acquired = state->acquired;
  response.entity_locked = state->locked;
  if (state->acquired)
    memcpy(response.acquired_controller_id, state->acquired_by,
           UNIQUE_ID_LEN);
  if (state->locked)
    memcpy(response.locked_controller_id, state->locked_by, UNIQUE_ID_LEN);
  uint16_t cdl = sizeof(response) - AVTP_CDL_PREAMBLE_LEN;
  response.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  response.common.header.control_data_len = cdl & 0xFF;

  uint16_t msg_len = sizeof(aecp_entity_available_rsp_s);
  ret =
      avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP Entity Available response failed: %d", errno);
  }
  return ret;
}

int avb_process_aecp_cmd_get_configuration(avb_state_s *state,
                                           aecp_message_u *msg,
                                           eth_addr_t *src_addr) {
  int ret;

  struct timespec ts;

  // config index
  aecp_get_configuration_rsp_s response;
  memset(&response, 0, sizeof(aecp_get_configuration_rsp_s));
  memcpy(&response.common, &msg->common, sizeof(aecp_common_s));
  memcpy(&response.aem, &msg->basic.aem, sizeof(aecp_common_aem_s));
  response.common.header.msg_type = aecp_msg_type_aem_response;
  size_t config_index = DEFAULT_CONFIG_INDEX;
  int_to_octets(&config_index, response.configuration_index, 2);
  uint16_t cdl = sizeof(response) - AVTP_CDL_PREAMBLE_LEN;
  response.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  response.common.header.control_data_len = cdl & 0xFF;

  uint16_t msg_len = sizeof(aecp_get_configuration_rsp_s);
  ret =
      avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP Get Configuration response failed: %d", errno);
  }
  return ret;
}

/* Process AECP command set configuration (IEEE 1722.1-2021 §7.4.7, Milan
 * v1.3 §5.4.2.5). There is one configuration, so setting it again is the
 * only success; Milan refuses the command while a Stream Input is bound
 * or a Stream Output streams. */
int avb_process_aecp_cmd_set_configuration(avb_state_s *state,
                                           aecp_message_u *msg,
                                           eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_get_configuration_rsp_s *cmd = (aecp_get_configuration_rsp_s *)msg;
  uint16_t requested = octets_to_uint(cmd->configuration_index, 2);
  static const uint8_t unbound[UNIQUE_ID_LEN] = {0};
  bool any_running = false;
  for (int i = 0; i < state->num_output_streams; i++) {
    if (state->output_streams[i].streaming)
      any_running = true;
  }
  for (int i = 0; i < state->num_input_streams; i++) {
    if (memcmp(state->input_streams[i].talker_id, unbound, UNIQUE_ID_LEN) != 0)
      any_running = true;
  }
  aecp_status_t status = aecp_status_success;
  if (any_running)
    status = aecp_status_stream_is_running;
  else if (requested != DEFAULT_CONFIG_INDEX)
    status = aecp_status_no_such_descriptor;

  uint16_t current = DEFAULT_CONFIG_INDEX;
  int_to_octets(&current, cmd->configuration_index, 2);
  cmd->common.header.msg_type = aecp_msg_type_aem_response;
  cmd->common.header.status_valtime = (uint8_t)status;
  uint16_t cdl = sizeof(*cmd) - AVTP_CDL_PREAMBLE_LEN;
  cmd->common.header.control_data_len_h = (cdl >> 8) & 0x07;
  cmd->common.header.control_data_len = cdl & 0xFF;
  int ret = avb_net_send_to(state, ethertype_avtp, cmd, sizeof(*cmd), &ts,
                            src_addr);
  if (ret < 0)
    avberr("send AECP Set Configuration response failed: %d", errno);
  return ret;
}

/* Process AECP commands start and stop streaming (IEEE 1722.1-2021
 * §7.4.35/36, Milan v1.3 §5.4.2.19/20): a bound Stream Input's started
 * or stopped state, the one BIND_STREAM sets with STREAMING_WAIT, and
 * saved with it. A stopped input discards its stream (avtp.c). Milan
 * leaves a Stream Output always streaming: NOT_SUPPORTED. An unbound
 * input is left as it is. */
int avb_process_aecp_cmd_streaming(avb_state_s *state, aecp_message_u *msg,
                                   eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_aem_short_s *cmd = (aecp_aem_short_s *)msg;
  bool start = cmd->aem.command_type == aecp_cmd_code_start_streaming;
  uint16_t descriptor_type = octets_to_uint(cmd->descriptor_type, 2);
  uint16_t index = octets_to_uint(cmd->descriptor_index, 2);
  static const uint8_t unbound[UNIQUE_ID_LEN] = {0};

  aecp_status_t status = aecp_status_success;
  bool changed = false;
  if (descriptor_type == aem_desc_type_stream_output &&
      index < state->num_output_streams) {
    status = aecp_status_not_supported;
  } else if (descriptor_type != aem_desc_type_stream_input ||
             index >= state->num_input_streams) {
    status = aecp_status_no_such_descriptor;
  } else {
    avb_listener_stream_s *stream = &state->input_streams[index];
    uint8_t wait = start ? 0 : 1;
    if (memcmp(stream->talker_id, unbound, UNIQUE_ID_LEN) != 0 &&
        stream->stream_flags.streaming_wait != wait) {
      stream->stream_flags.streaming_wait = wait;
      changed = true;
      avbinfo("Stream input %u %s", index, start ? "started" : "stopped");
    }
  }

  cmd->common.header.msg_type = aecp_msg_type_aem_response;
  cmd->common.header.status_valtime = (uint8_t)status;
  uint16_t cdl = sizeof(*cmd) - AVTP_CDL_PREAMBLE_LEN;
  cmd->common.header.control_data_len_h = (cdl >> 8) & 0x07;
  cmd->common.header.control_data_len = cdl & 0xFF;
  int ret = avb_net_send_to(state, ethertype_avtp, cmd, sizeof(*cmd), &ts,
                            src_addr);
  if (ret < 0)
    avberr("send AECP %s_STREAMING response failed: %d",
           start ? "START" : "STOP", errno);
  if (changed) {
    avb_unsol_notify(state, cmd, sizeof(*cmd), avb_unsol_kind_aem,
                     cmd->common.controller_entity_id, src_addr);
    avb_persist_append_input_stream(state, index);
  }
  return ret;
}

/* The Stream Port a mapping command names. The input port maps
 * dynamically; the output port has its static AUDIO_MAP, so Milan v1.3
 * 5.4.2.26-28 answer NOT_SUPPORTED there. */
static aecp_status_t avb_audio_map_port_status(avb_state_s *state,
                                               const uint8_t type_octets[2],
                                               const uint8_t index_octets[2]) {
  uint16_t type = octets_to_uint(type_octets, 2);
  uint16_t index = octets_to_uint(index_octets, 2);
  if (index != 0)
    return aecp_status_no_such_descriptor;
  if (type == aem_desc_type_stream_port_input)
    return aecp_status_success;
  if (type == aem_desc_type_stream_port_output && state->config.talker)
    return aecp_status_not_supported;
  return aecp_status_no_such_descriptor;
}

/* A Stream Port Input mapping names the audio STREAM_INPUT (0; CRF has no
 * channels), a channel of its current format, and a channel of the
 * port's one cluster. */
static bool avb_input_mapping_valid(avb_state_s *state,
                                    const aem_audio_mapping_s *mapping) {
  uint16_t stream_index = octets_to_uint(mapping->mapping_stream_index, 2);
  uint16_t stream_channel = octets_to_uint(mapping->mapping_stream_channel, 2);
  uint16_t cluster_offset = octets_to_uint(mapping->mapping_cluster_offset, 2);
  uint16_t cluster_channel =
      octets_to_uint(mapping->mapping_cluster_channel, 2);
  if (stream_index != 0 || state->num_input_streams == 0 ||
      avb_get_crf_input_index(state) == 0)
    return false;
  if (cluster_offset != 0 || cluster_channel >= AVB_INPUT_CLUSTER_CHANNELS)
    return false;
  return stream_channel <
         avb_stream_format_channels(&state->input_streams[0].stream_format);
}

static void avb_fill_input_mapping(aem_audio_mapping_s *mapping,
                                   uint16_t stream_channel,
                                   uint16_t cluster_channel) {
  uint16_t zero = 0;
  int_to_octets(&zero, mapping->mapping_stream_index, 2);
  int_to_octets(&stream_channel, mapping->mapping_stream_channel, 2);
  int_to_octets(&zero, mapping->mapping_cluster_offset, 2);
  int_to_octets(&cluster_channel, mapping->mapping_cluster_channel, 2);
}

/* Process AECP command get audio map (IEEE 1722.1-2021 §7.4.44, Milan
 * v1.3 5.4.2.26). The input port's few channels are one subset: map
 * index 0 holds every mapping. */
int avb_process_aecp_cmd_get_audio_map(avb_state_s *state, aecp_message_u *msg,
                                       eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_get_audio_map_s *rsp = &msg->get_audio_map;
  aecp_status_t status = avb_audio_map_port_status(state, rsp->descriptor_type,
                                                   rsp->descriptor_index);
  uint16_t map_index = octets_to_uint(rsp->map_index, 2);
  if (status == aecp_status_success && map_index != 0)
    status = aecp_status_bad_arguments;
  uint16_t count = 0;
  if (status == aecp_status_success) {
    for (uint16_t channel = 0; channel < AVB_INPUT_CLUSTER_CHANNELS; channel++) {
      uint16_t source = state->input_map[channel];
      if (source != AVB_INPUT_MAP_UNMAPPED)
        avb_fill_input_mapping(&rsp->mappings[count++], source, channel);
    }
  }
  uint16_t number_of_maps = 1;
  int_to_octets(&number_of_maps, rsp->number_of_maps, 2);
  int_to_octets(&count, rsp->number_of_mappings, 2);
  memset(rsp->reserved, 0, sizeof(rsp->reserved));
  uint16_t msg_len = offsetof(aecp_get_audio_map_s, mappings) +
                     count * sizeof(aem_audio_mapping_s);
  rsp->common.header.msg_type = aecp_msg_type_aem_response;
  rsp->common.header.status_valtime = (uint8_t)status;
  uint16_t cdl = msg_len - AVTP_CDL_PREAMBLE_LEN;
  rsp->common.header.control_data_len_h = (cdl >> 8) & 0x07;
  rsp->common.header.control_data_len = cdl & 0xFF;
  int ret = avb_net_send_to(state, ethertype_avtp, rsp, msg_len, &ts, src_addr);
  if (ret < 0)
    avberr("send AECP Get Audio Map response failed: %d", errno);
  return ret;
}

/* Process AECP commands add and remove audio mappings (IEEE 1722.1-2021
 * §7.4.45/46, Milan v1.3 5.4.2.27/28) on the input port, all or none.
 * An add may replace a cluster channel's mapping; the replaced one goes
 * out first as an unsolicited REMOVE, as Milan allows. A remove must
 * name present mappings; repeats are ignored. Mappings can change while
 * the input is bound (Milan v1.3 5.3.10.1) and are saved. */
int avb_process_aecp_cmd_audio_mappings(avb_state_s *state,
                                        aecp_message_u *msg,
                                        eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_audio_mappings_s *cmd = &msg->audio_mappings;
  bool add = cmd->aem.command_type == aecp_cmd_code_add_audio_mappings;
  uint16_t count = octets_to_uint(cmd->number_of_mappings, 2);
  uint16_t cdl_in = (cmd->common.header.control_data_len_h << 8) |
                    cmd->common.header.control_data_len;
  size_t carried = (AVTP_CDL_PREAMBLE_LEN + cdl_in >
                    offsetof(aecp_audio_mappings_s, mappings))
                       ? (AVTP_CDL_PREAMBLE_LEN + cdl_in -
                          offsetof(aecp_audio_mappings_s, mappings)) /
                             sizeof(aem_audio_mapping_s)
                       : 0;

  aecp_status_t status = avb_audio_map_port_status(state, cmd->descriptor_type,
                                                   cmd->descriptor_index);
  if (status == aecp_status_success &&
      (count > AVB_AEM_MAX_MSG_MAPPINGS || count > carried))
    status = aecp_status_bad_arguments;

  uint16_t next[AVB_INPUT_CLUSTER_CHANNELS];
  uint16_t replaced[AVB_INPUT_CLUSTER_CHANNELS];
  uint16_t named[AVB_INPUT_CLUSTER_CHANNELS]; /* source this command gives */
  for (int channel = 0; channel < AVB_INPUT_CLUSTER_CHANNELS; channel++) {
    next[channel] = state->input_map[channel];
    replaced[channel] = AVB_INPUT_MAP_UNMAPPED;
    named[channel] = AVB_INPUT_MAP_UNMAPPED;
  }
  for (uint16_t i = 0; status == aecp_status_success && i < count; i++) {
    const aem_audio_mapping_s *mapping = &cmd->mappings[i];
    if (!avb_input_mapping_valid(state, mapping)) {
      status = aecp_status_bad_arguments;
      break;
    }
    uint16_t source = octets_to_uint(mapping->mapping_stream_channel, 2);
    uint16_t channel = octets_to_uint(mapping->mapping_cluster_channel, 2);
    uint16_t current = state->input_map[channel];
    if (add) {
      /* Two sources for one cluster channel in one command. */
      if (named[channel] != AVB_INPUT_MAP_UNMAPPED &&
          named[channel] != source) {
        status = aecp_status_bad_arguments;
        break;
      }
      named[channel] = source;
      if (current != AVB_INPUT_MAP_UNMAPPED && current != source)
        replaced[channel] = current;
      next[channel] = source;
    } else {
      if (current != source) {
        status = aecp_status_bad_arguments;
        break;
      }
      next[channel] = AVB_INPUT_MAP_UNMAPPED;
    }
  }
  bool changed = false;
  if (status == aecp_status_success) {
    for (int channel = 0; channel < AVB_INPUT_CLUSTER_CHANNELS; channel++) {
      if (next[channel] != state->input_map[channel])
        changed = true;
    }
  }

  /* An add that replaced mappings: their removal goes to every
   * registered controller, the requester too, before the response. */
  if (changed && add) {
    aecp_audio_mappings_s note;
    memset(&note, 0, offsetof(aecp_audio_mappings_s, mappings));
    memcpy(&note, cmd, offsetof(aecp_audio_mappings_s, mappings));
    note.common.header.msg_type = aecp_msg_type_aem_response;
    note.common.header.status_valtime = aecp_status_success;
    note.aem.command_type = aecp_cmd_code_remove_audio_mappings;
    uint16_t removed = 0;
    for (uint16_t channel = 0; channel < AVB_INPUT_CLUSTER_CHANNELS; channel++) {
      if (replaced[channel] != AVB_INPUT_MAP_UNMAPPED)
        avb_fill_input_mapping(&note.mappings[removed++], replaced[channel],
                               channel);
    }
    if (removed) {
      int_to_octets(&removed, note.number_of_mappings, 2);
      uint16_t note_len = offsetof(aecp_audio_mappings_s, mappings) +
                          removed * sizeof(aem_audio_mapping_s);
      uint16_t note_cdl = note_len - AVTP_CDL_PREAMBLE_LEN;
      note.common.header.control_data_len_h = (note_cdl >> 8) & 0x07;
      note.common.header.control_data_len = note_cdl & 0xFF;
      avb_unsol_notify(state, &note, note_len, avb_unsol_kind_aem, NULL, NULL);
    }
  }
  if (changed) {
    for (int channel = 0; channel < AVB_INPUT_CLUSTER_CHANNELS; channel++)
      state->input_map[channel] = next[channel];
    for (int channel = 0; channel < AVB_INPUT_CLUSTER_CHANNELS; channel++) {
      if (next[channel] == AVB_INPUT_MAP_UNMAPPED)
        avbinfo("Input cluster channel %d: unmapped", channel);
      else
        avbinfo("Input cluster channel %d: stream channel %u", channel,
                next[channel]);
    }
  }

  uint16_t echoed = count <= carried ? count : (uint16_t)carried;
  if (echoed > AVB_AEM_MAX_MSG_MAPPINGS)
    echoed = AVB_AEM_MAX_MSG_MAPPINGS;
  uint16_t msg_len = offsetof(aecp_audio_mappings_s, mappings) +
                     echoed * sizeof(aem_audio_mapping_s);
  cmd->common.header.msg_type = aecp_msg_type_aem_response;
  cmd->common.header.status_valtime = (uint8_t)status;
  uint16_t cdl = msg_len - AVTP_CDL_PREAMBLE_LEN;
  cmd->common.header.control_data_len_h = (cdl >> 8) & 0x07;
  cmd->common.header.control_data_len = cdl & 0xFF;
  int ret = avb_net_send_to(state, ethertype_avtp, cmd, msg_len, &ts, src_addr);
  if (ret < 0)
    avberr("send AECP %s Audio Mappings response failed: %d",
           add ? "Add" : "Remove", errno);
  if (changed) {
    avb_unsol_notify(state, cmd, msg_len, avb_unsol_kind_aem,
                     cmd->common.controller_entity_id, src_addr);
    avb_persist_save_input_map(state);
  }
  return ret;
}

/* GET_DYNAMIC_INFO's packed GETs: the fixed-size ones (IEEE 1722.1-2021
 * §7.4.76.2). */
static bool avb_dynamic_info_command(uint16_t type) {
  switch (type) {
  case 0x0007: // GET_CONFIGURATION
  case 0x0009: // GET_STREAM_FORMAT
  case 0x000b: // GET_VIDEO_FORMAT
  case 0x000d: // GET_SENSOR_FORMAT
  case 0x000f: // GET_STREAM_INFO
  case 0x0011: // GET_NAME
  case 0x0013: // GET_ASSOCIATION_ID
  case 0x0015: // GET_SAMPLING_RATE
  case 0x0017: // GET_CLOCK_SOURCE
  case 0x001d: // GET_SIGNAL_SELECTOR
  case 0x0029: // GET_COUNTERS
  case 0x0048: // GET_MEMORY_OBJECT_LENGTH
  case 0x004a: // GET_STREAM_BACKUP
    return true;
  default:
    return false;
  }
}

/* One dynamic_info: its data length, status and command type, then
 * its command-specific data. */
#define AECP_DYNAMIC_INFO_HEADER_LEN 8

/* Process AECP command get dynamic info (IEEE 1722.1-2021 §7.4.76, Milan
 * v1.3 5.4.2.29). Each packed GET goes through the AEM dispatcher as if
 * it came alone, and the reply its handler sends is caught and packed;
 * a reply that would overflow the AECPDU is left out. */
int avb_process_aecp_cmd_get_dynamic_info(avb_state_s *state,
                                          aecp_message_u *msg,
                                          eth_addr_t *src_addr) {
  struct timespec ts;
  uint16_t cdl = (msg->header.control_data_len_h << 8) |
                 msg->header.control_data_len;
  size_t total = AVTP_CDL_PREAMBLE_LEN + cdl;
  size_t head = sizeof(aecp_aem_basic_s);
  if (total > sizeof(msg->raw))
    total = sizeof(msg->raw);
  const uint8_t *in = msg->raw;

  /* Every element must be a fixed-size GET that fits the command. */
  aecp_status_t status = aecp_status_success;
  for (size_t at = head; at < total;) {
    if (at + AECP_DYNAMIC_INFO_HEADER_LEN > total) {
      status = aecp_status_bad_arguments;
      break;
    }
    uint16_t length = (uint16_t)((in[at] << 8) | in[at + 1]);
    uint16_t type = (uint16_t)(((in[at + 6] << 8) | in[at + 7]) & 0x7FFF);
    if (!avb_dynamic_info_command(type) ||
        at + AECP_DYNAMIC_INFO_HEADER_LEN + length > total) {
      status = aecp_status_bad_arguments;
      break;
    }
    at += AECP_DYNAMIC_INFO_HEADER_LEN + length;
  }

  static aecp_message_u rsp;
  size_t out = head;
  memcpy(&rsp, msg, head);
  if (status != aecp_status_success) {
    memcpy(rsp.raw, in, total);
    out = total;
  } else {
    static aecp_message_u sub;
    static uint8_t reply[AVB_MAX_MSG_LEN];
    for (size_t at = head; at < total;) {
      uint16_t length = (uint16_t)((in[at] << 8) | in[at + 1]);
      uint16_t type = (uint16_t)(((in[at + 6] << 8) | in[at + 7]) & 0x7FFF);
      const uint8_t *data = in + at + AECP_DYNAMIC_INFO_HEADER_LEN;
      at += AECP_DYNAMIC_INFO_HEADER_LEN + length;

      memset(&sub, 0, sizeof(sub));
      memcpy(&sub, msg, head);
      sub.header.msg_type = aecp_msg_type_aem_command;
      sub.basic.aem.unsolicited = 0;
      sub.basic.aem.cr = 0;
      sub.basic.aem.command_type_h = (type >> 8) & 0x3F;
      sub.basic.aem.command_type = type & 0xFF;
      memcpy(sub.raw + head, data, length);
      uint16_t sub_cdl = head + length - AVTP_CDL_PREAMBLE_LEN;
      sub.header.control_data_len_h = (sub_cdl >> 8) & 0x07;
      sub.header.control_data_len = sub_cdl & 0xFF;

      avb_net_capture_begin(reply, sizeof(reply));
      avb_process_aecp(state, &sub, src_addr);
      int replied = avb_net_capture_end();

      uint8_t info_status;
      const uint8_t *info_data;
      size_t info_length;
      if (replied >= (int)head) {
        info_status = ((aecp_message_u *)reply)->header.status_valtime;
        info_data = reply + head;
        info_length = (size_t)replied - head;
      } else {
        info_status = aecp_status_not_supported;
        info_data = data;
        info_length = length;
      }
      if (info_status == aecp_status_not_implemented)
        info_status = aecp_status_not_supported;
      if (out + AECP_DYNAMIC_INFO_HEADER_LEN + info_length >
          AVTP_CDL_PREAMBLE_LEN + AECP_MAX_CONTROL_DATA_LEN)
        continue;
      uint8_t *element = rsp.raw + out;
      element[0] = (uint8_t)(info_length >> 8);
      element[1] = (uint8_t)info_length;
      element[2] = element[3] = 0;
      element[4] = info_status;
      element[5] = 0;
      element[6] = (uint8_t)(type >> 8);
      element[7] = (uint8_t)type;
      memcpy(element + AECP_DYNAMIC_INFO_HEADER_LEN, info_data, info_length);
      out += AECP_DYNAMIC_INFO_HEADER_LEN + info_length;
    }
  }

  rsp.header.msg_type = aecp_msg_type_aem_response;
  rsp.header.status_valtime = (uint8_t)status;
  uint16_t rsp_cdl = out - AVTP_CDL_PREAMBLE_LEN;
  rsp.header.control_data_len_h = (rsp_cdl >> 8) & 0x07;
  rsp.header.control_data_len = rsp_cdl & 0xFF;
  int ret = avb_net_send_to(state, ethertype_avtp, &rsp, out, &ts, src_addr);
  if (ret < 0)
    avberr("send AECP Get Dynamic Info response failed: %d", errno);
  return ret;
}

int avb_process_aecp_cmd_read_descriptor(avb_state_s *state,
                                         aecp_message_u *msg,
                                         eth_addr_t *src_addr) {
  int ret = OK;

  aecp_read_descriptor_rsp_s *response = NULL;
  response = (aecp_read_descriptor_rsp_s *)calloc(
      1, sizeof(aecp_read_descriptor_rsp_s));
  memcpy(response, msg, sizeof(aecp_read_descriptor_s));
  response->common.header.msg_type = aecp_msg_type_aem_response;

  // check if the descriptor type is supported
  switch (octets_to_uint(msg->read_descriptor.descriptor_type, 2)) {
  case aem_desc_type_entity:
    avb_send_aecp_rsp_read_descr_entity(state, response, src_addr);
    break;
  case aem_desc_type_configuration:
    avb_send_aecp_rsp_read_descr_configuration(state, response, src_addr);
    break;
  case aem_desc_type_audio_unit:
    avb_send_aecp_rsp_read_descr_audio_unit(state, response, src_addr);
    break;
  case aem_desc_type_stream_input:
    avb_send_aecp_rsp_read_descr_stream(state, response, src_addr, false);
    break;
  case aem_desc_type_stream_output:
    avb_send_aecp_rsp_read_descr_stream(state, response, src_addr, true);
    break;
  case aem_desc_type_avb_interface:
    avb_send_aecp_rsp_read_descr_avb_interface(state, response, src_addr);
    break;
  case aem_desc_type_clock_source:
    avb_send_aecp_rsp_read_descr_clock_source(state, response, src_addr);
    break;
  case aem_desc_type_memory_object:
    avb_send_aecp_rsp_read_descr_memory_obj(state, response, src_addr);
    break;
  case aem_desc_type_locale:
    avb_send_aecp_rsp_read_descr_locale(state, response, src_addr);
    break;
  case aem_desc_type_strings:
    avb_send_aecp_rsp_read_descr_strings(state, response, src_addr);
    break;
  case aem_desc_type_stream_port_input:
    avb_send_aecp_rsp_read_descr_stream_port(state, response, src_addr, false);
    break;
  case aem_desc_type_stream_port_output:
    avb_send_aecp_rsp_read_descr_stream_port(state, response, src_addr, true);
    break;
  case aem_desc_type_audio_cluster:
    avb_send_aecp_rsp_read_descr_audio_cluster(state, response, src_addr);
    break;
  case aem_desc_type_audio_map:
    avb_send_aecp_rsp_read_descr_audio_map(state, response, src_addr);
    break;
  case aem_desc_type_control:
    avb_send_aecp_rsp_read_descr_control(state, response, src_addr);
    break;
  case aem_desc_type_clock_domain:
    avb_send_aecp_rsp_read_descr_clock_domain(state, response, src_addr);
    break;
  default:
    char desc_type_str[7];
    octets_to_hex_string(msg->read_descriptor.descriptor_type, 2, desc_type_str,
                         '-');
    avbinfo("Ignoring AECP Read Descriptor for unsupported descriptor type %s",
            desc_type_str);
    ret = ERROR;
  }
  free(response);
  return ret;
}

int avb_process_aecp_cmd_set_stream_format(avb_state_s *state,
                                           aecp_message_u *msg,
                                           eth_addr_t *src_addr) {
  uint8_t status = aecp_status_success;
  bool changed = false;
  uint8_t video_mode_before = avb_cvf_mode();
  uint16_t descriptor_type =
      octets_to_uint(msg->stream_format.descriptor_type, 2);
  uint16_t index = octets_to_uint(msg->stream_format.descriptor_index, 2);
  bool is_output = descriptor_type == aem_desc_type_stream_output;

  if (descriptor_type != aem_desc_type_stream_input &&
      descriptor_type != aem_desc_type_stream_output) {
    avberr("AECP Set Stream Format: unsupported descriptor type: %d",
           descriptor_type);
    status = aecp_status_no_such_descriptor;
  } else if ((is_output && index >= state->num_output_streams) ||
             (!is_output && index >= state->num_input_streams)) {
    avberr("AECP Set Stream Format: descriptor index out of range: %d", index);
    status = aecp_status_no_such_descriptor;
  } else {
    // check requested format against supported formats. CRF input/output
    // streams only accept the IEEE 1722 CRF media-clock format (AAF and CRF
    // are mutually exclusive in one stream).
    avtp_stream_format_s *requested = &msg->stream_format.stream_format;
    bool is_crf_stream =
        (!is_output && index == avb_get_crf_input_index(state)) ||
        (is_output && index == avb_get_crf_output_index(state));
    bool is_video_stream = is_output && avb_output_is_video(state, index);
    bool format_supported = false;
    if (is_crf_stream) {
      uint8_t crf_bytes[8];
      avb_crf_format_for_rate(state->config.default_sample_rate, crf_bytes);
      if (memcmp(requested, crf_bytes, sizeof(crf_bytes)) == 0)
        format_supported = true;
    } else if (is_video_stream) {
      /* Only the video source's formats; no audio rate goes with them. */
      format_supported = avb_cvf_format_supported(requested);
    } else {
      const avtp_stream_format_s *supported = is_output
                                                  ? state->supported_formats_out
                                                  : state->supported_formats_in;
      size_t num_supported = is_output ? state->num_supported_formats_out
                                       : state->num_supported_formats_in;
      for (size_t i = 0; i < num_supported; i++) {
        if (memcmp(requested, &supported[i], sizeof(avtp_stream_format_s)) ==
                0 ||
            avb_am824_same_but_upto(requested, &supported[i])) {
          format_supported = true;
          break;
        }
      }
    }

    /* A format change cannot be applied to a running stream, and a
     * RATE change cannot be applied while ANY stream runs in either
     * direction — both directions share one I2S/codec clock, and the
     * codec needs a stop/start around a rate change. Milan/1722.1
     * answer for both cases: STREAM_IS_RUNNING, and Milan 5.4.2.7 for a
     * bound input or streaming output whatever the format. A format not
     * supported is BAD_ARGUMENTS (1722.1 Table 7-141: NOT_SUPPORTED is a
     * target that cannot be set, like a read-only control). */
    bool target_running =
        is_output ? state->output_streams[index].streaming
                  : state->input_streams[index].connected;
    /* The video output does not run on the codec clock. */
    bool any_running = false;
    for (int i = 0; i < state->num_output_streams; i++) {
      if (state->output_streams[i].streaming &&
          !avb_output_is_video(state, (uint16_t)i))
        any_running = true;
    }
    for (int i = 0; i < state->num_input_streams; i++) {
      if (state->input_streams[i].connected)
        any_running = true;
    }
    uint32_t new_rate = state->config.default_sample_rate;
    if (format_supported && !is_crf_stream && !is_video_stream) {
      new_rate = (requested->aaf_pcm.subtype == avtp_subtype_61883)
                     ? cip_sfc_to_sample_rate(requested->am824.fdf_sfc)
                     : aaf_code_to_sample_rate(requested->aaf_pcm.sample_rate);
    }
    bool rate_change = new_rate != state->config.default_sample_rate;
    avtp_stream_format_s *current =
        is_output ? &state->output_streams[index].stream_format
                  : &state->input_streams[index].stream_format;

    if (target_running) {
      avbwarn("AECP Set Stream Format: refused, stream is running");
      status = aecp_status_stream_is_running;
    } else if (!format_supported) {
      const uint8_t *format_bytes = (const uint8_t *)requested;
      avberr("AECP Set Stream Format: unsupported format "
             "%02x%02x%02x%02x%02x%02x%02x%02x requested",
             format_bytes[0], format_bytes[1], format_bytes[2],
             format_bytes[3], format_bytes[4], format_bytes[5],
             format_bytes[6], format_bytes[7]);
      status = aecp_status_bad_arguments;
    } else if (rate_change && any_running) {
      avbwarn("AECP Set Stream Format: refused, rate change needs all "
              "streams stopped");
      status = aecp_status_stream_is_running;
    } else {
      changed = memcmp(current, requested, sizeof(avtp_stream_format_s)) != 0;
      if (rate_change && avb_audio_set_rate(state, new_rate) != ESP_OK) {
        status = aecp_status_entity_misbehaving;
      } else if (is_video_stream && changed &&
                 avb_cvf_select_format(requested) != ESP_OK) {
        /* The source could not switch codecs. */
        status = aecp_status_entity_misbehaving;
      } else if (is_output) {
        bool old_class_b = false, new_class_b = false;
        bool old_class_known = avb_output_format_class(current, &old_class_b);
        memcpy(&state->output_streams[index].stream_format, requested,
               sizeof(avtp_stream_format_s));
        /* A class a listener chose belongs to the frame interval it chose
         * it for: a format with another interval takes that interval's
         * class, which the journal record below then keeps (observed: a
         * Class B kept from 250 us frames carried 125 us frames through
         * a reboot). */
        if (avb_output_format_class(requested, &new_class_b) &&
            (!old_class_known || old_class_b != new_class_b))
          avb_output_stream_class_from_format(state, index);
        /* A grown reservation goes out under a new stream ID, which
         * GET_STREAM_INFO and the next connect then report. */
        if (changed)
          avb_output_stream_declare_now(state, index, -1);
      } else {
        memcpy(&state->input_streams[index].stream_format, requested,
               sizeof(avtp_stream_format_s));
      }
      /* Before the stream's journal record below. */
      if (rate_change && status == aecp_status_success)
        avb_persist_save_rate(state);
    }
    /* The response carries the current format: the old one when the
     * command fails (1722.1 7.4.9.1), not the one refused. */
    if (status != aecp_status_success)
      memcpy(requested, current, sizeof(avtp_stream_format_s));
  }

  // Always send a response — silent drops force the controller to wait for a
  // timeout and can't distinguish "no such device" from "format rejected".
  msg->stream_format.common.header.status_valtime = status;
  avb_send_aecp_rsp_set_stream_format(state, &msg->stream_format, src_addr);
  if (status == aecp_status_success && changed)
    avb_unsol_notify(state, msg, sizeof(aecp_stream_format_s),
                     avb_unsol_kind_aem, msg->common.controller_entity_id,
                     src_addr);
  /* An MJPEG format picked another mode: the Video size CONTROL moved. */
  int video_size = avb_video_size_control_index(state);
  if (status == aecp_status_success && video_size >= 0 &&
      avb_cvf_mode() != video_mode_before) {
    avb_persist_save_video_mode(state);
    avb_send_aecp_unsol_control_u16(state, (uint16_t)video_size,
                                    avb_video_size_now());
  }

  if (status != aecp_status_success) {
    return ERROR;
  }
  if (is_output) {
    return avb_persist_append_output_stream(state, index);
  } else {
    return avb_persist_append_input_stream(state, index);
  }
}

static int avb_reflect_aem_command(avb_state_s *state, aecp_message_u *msg,
                                   eth_addr_t *src_addr, aecp_status_t status);

int avb_process_aecp_cmd_get_stream_format(avb_state_s *state,
                                           aecp_message_u *msg,
                                           eth_addr_t *src_addr) {

  /* A descriptor this entity does not have gets NO_SUCH_DESCRIPTOR, here
   * and in the other read commands: without a response the controller
   * waits out its timeout. */
  uint16_t descriptor_type =
      octets_to_uint(msg->stream_format.descriptor_type, 2);
  if (descriptor_type != aem_desc_type_stream_input &&
      descriptor_type != aem_desc_type_stream_output) {
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }

  uint16_t index = octets_to_uint(msg->stream_format.descriptor_index, 2);
  bool is_output = descriptor_type == aem_desc_type_stream_output;
  if ((is_output && index >= state->num_output_streams) ||
      (!is_output && index >= state->num_input_streams)) {
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }

  // fill in the current stream format
  avtp_stream_format_s *fmt = is_output
                                  ? &state->output_streams[index].stream_format
                                  : &state->input_streams[index].stream_format;
  memcpy(&msg->stream_format.stream_format, fmt, sizeof(avtp_stream_format_s));

  return avb_send_aecp_rsp_set_stream_format(state, &msg->stream_format,
                                             src_addr);
}

/* Process AECP command get clock source (IEEE 1722.1 §7.4.12) */
int avb_process_aecp_cmd_get_clock_source(avb_state_s *state,
                                          aecp_message_u *msg,
                                          eth_addr_t *src_addr) {

  struct timespec ts;
  aecp_aem_short_s *cmd = (aecp_aem_short_s *)msg;

  /* Response: descriptor_type + descriptor_index + clock_source_index (2
   * bytes). Echo the currently-selected source the SET command committed, so
   * controllers can read-after-write to confirm the change. */
  uint8_t *clock_source_index = (uint8_t *)cmd + sizeof(aecp_aem_short_s);
  uint16_t active = state->media_clock.active_clock_source_index;
  int_to_octets(&active, clock_source_index, 2);

  cmd->common.header.msg_type = aecp_msg_type_aem_response;
  cmd->common.header.status_valtime = aecp_status_success;
  uint16_t control_data_len =
      sizeof(aecp_aem_short_s) + 2 - AVTP_CDL_PREAMBLE_LEN;
  cmd->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  cmd->common.header.control_data_len = control_data_len & 0xFF;
  uint16_t msg_len = sizeof(aecp_aem_short_s) + 2;

  int ret = avb_net_send_to(state, ethertype_avtp, cmd, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP GET_CLOCK_SOURCE response failed: %d", errno);
  }
  return ret;
}

/* Process AECP command set clock source (IEEE 1722.1 §7.4.24, Milan
 * §5.4.4). Command body after the AEM header is:
 *   descriptor_type (2)       — must be CLOCK_DOMAIN (0x0024)
 *   descriptor_index (2)      — must be 0 (we have one clock domain)
 *   clock_source_index (2)    — which of our advertised sources to make active
 *   reserved (2)
 * The response mirrors the command; the status field signals success or
 * the specific validation failure. Once committed, the PLL (avbpll.c)
 * picks up the new active_clock_source_index on its next tick. */
int avb_process_aecp_cmd_set_clock_source(avb_state_s *state,
                                          aecp_message_u *msg,
                                          eth_addr_t *src_addr) {

  struct timespec ts;
  aecp_aem_short_s *cmd = (aecp_aem_short_s *)msg;

  uint16_t descriptor_type = octets_to_uint(cmd->descriptor_type, 2);
  uint16_t descriptor_index = octets_to_uint(cmd->descriptor_index, 2);
  uint8_t *csi_ptr = (uint8_t *)cmd + sizeof(aecp_aem_short_s);
  uint16_t requested_index = (uint16_t)octets_to_uint(csi_ptr, 2);

  /* The video output does not follow the media clock. */
  bool output_stream_running = false;
  for (uint16_t i = 0; i < state->num_output_streams; i++) {
    if (state->output_streams[i].streaming && !avb_output_is_video(state, i)) {
      output_stream_running = true;
      break;
    }
  }

  aecp_status_t status = aecp_status_success;
  bool changed = false;
  if (descriptor_type != aem_desc_type_clock_domain || descriptor_index != 0) {
    status = aecp_status_no_such_descriptor;
  } else if (requested_index > 1) {
    /* We only advertise clock sources 0 (INTERNAL/gPTP) and 1 (CRF). */
    status = aecp_status_bad_arguments;
  } else if (requested_index != state->media_clock.active_clock_source_index &&
             output_stream_running) {
    /* Output streams reference CLOCK_DOMAIN[0]. Until we implement a
     * glitchless media-clock source switch, reject changes while any output is
     * actively streaming. Idempotent SETs to the already-active source are OK.
     */
    status = aecp_status_stream_is_running;
  } else if (requested_index == 1 &&
             (!state->input_streams[avb_get_crf_input_index(state)].connected ||
              !avb_crf_stream_valid())) {
    /* The CRF clock source exists in the AEM model, but it is not selectable
     * until its STREAM_INPUT is connected and valid CRF timestamps are being
     * received. Otherwise CLOCK_DOMAIN[0] would point at an unusable media
     * clock reference for any dependent output stream. */
    status = aecp_status_not_supported;
  } else {
    changed = requested_index != state->media_clock.active_clock_source_index;
    state->media_clock.active_clock_source_index = requested_index;
    avb_persist_request_save(state);
    avbinfo("Clock source changed to %u (%s)", requested_index,
            requested_index == 0 ? "INTERNAL/gPTP" : "CRF stream input");
  }

  /* SET_CLOCK_SOURCE command/response carries clock_source_index plus a
   * reserved uint16 after the aecp_aem_short_s descriptor fields. Ensure the
   * reserved field is zero before echoing the response. */
  memset(csi_ptr + 2, 0, 2);

  cmd->common.header.msg_type = aecp_msg_type_aem_response;
  cmd->common.header.status_valtime = (uint8_t)status;
  uint16_t control_data_len =
      sizeof(aecp_aem_short_s) + 4 - AVTP_CDL_PREAMBLE_LEN;
  cmd->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  cmd->common.header.control_data_len = control_data_len & 0xFF;
  uint16_t msg_len = sizeof(aecp_aem_short_s) + 4;

  int ret = avb_net_send_to(state, ethertype_avtp, cmd, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP SET_CLOCK_SOURCE response failed: %d", errno);
  }
  if (status == aecp_status_success && changed)
    avb_unsol_notify(state, cmd, msg_len, avb_unsol_kind_aem,
                     cmd->common.controller_entity_id, src_addr);
  return ret;
}

/* Tell registered controllers, the requester too, that a stream's format
 * changed without a SET_STREAM_FORMAT of theirs. */
static void avb_unsol_notify_stream_format(avb_state_s *state,
                                           const aecp_common_s *from,
                                           bool is_output, uint16_t index) {
  aecp_stream_format_s note;
  memset(&note, 0, sizeof(note));
  memcpy(&note.common, from, sizeof(note.common));
  note.common.header.msg_type = aecp_msg_type_aem_response;
  note.common.header.status_valtime = aecp_status_success;
  uint16_t cdl = sizeof(note) - AVTP_CDL_PREAMBLE_LEN;
  note.common.header.control_data_len_h = (cdl >> 8) & 0x07;
  note.common.header.control_data_len = cdl & 0xFF;
  note.aem.command_type = aecp_cmd_code_set_stream_format;
  uint16_t type = is_output ? aem_desc_type_stream_output
                            : aem_desc_type_stream_input;
  int_to_octets(&type, note.descriptor_type, 2);
  int_to_octets(&index, note.descriptor_index, 2);
  memcpy(&note.stream_format,
         is_output ? &state->output_streams[index].stream_format
                   : &state->input_streams[index].stream_format,
         sizeof(avtp_stream_format_s));
  avb_unsol_notify(state, &note, sizeof(note), avb_unsol_kind_aem, NULL, NULL);
}

/* Process AECP command set/get sampling rate (IEEE 1722.1-2021 §7.4.21/22,
 * Milan v1.3 §5.4.2.13/14) on the one AUDIO_UNIT. Both directions share
 * one codec clock, so a SET moves every stream to its format family at
 * the new rate, and is refused while any stream runs, as a rate change
 * by SET_STREAM_FORMAT is. Pull 0 only. */
int avb_process_aecp_cmd_sampling_rate(avb_state_s *state,
                                       aecp_message_u *msg,
                                       eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_sampling_rate_s *cmd = &msg->sampling_rate;
  bool is_set = cmd->aem.command_type == aecp_cmd_code_set_sampling_rate;
  uint16_t descriptor_type = octets_to_uint(cmd->descriptor_type, 2);
  uint16_t descriptor_index = octets_to_uint(cmd->descriptor_index, 2);
  uint32_t requested = octets_to_uint(cmd->sampling_rate, 4);
  uint32_t current = state->config.default_sample_rate;

  aecp_status_t status = aecp_status_success;
  bool changed = false;
  uint8_t formats_in[AVB_MAX_NUM_INPUT_STREAMS][8];
  uint8_t formats_out[AVB_MAX_NUM_OUTPUT_STREAMS][8];
  if (descriptor_type != aem_desc_type_audio_unit || descriptor_index != 0) {
    status = aecp_status_no_such_descriptor;
  } else if (is_set && requested != current) {
    bool supported = false;
    for (size_t i = 0; i < state->supported_sample_rates.num_rates; i++) {
      if (state->supported_sample_rates.sample_rates[i] == requested)
        supported = true;
    }
    /* The video output has no audio rate and may keep streaming. */
    bool any_running = false;
    for (int i = 0; i < state->num_output_streams; i++) {
      if (state->output_streams[i].streaming &&
          !avb_output_is_video(state, (uint16_t)i))
        any_running = true;
    }
    for (int i = 0; i < state->num_input_streams; i++) {
      if (state->input_streams[i].connected)
        any_running = true;
    }
    /* Every stream must have its family at the new rate before anything
     * changes. */
    bool streams_follow = supported;
    for (uint16_t i = 0; streams_follow && i < state->num_input_streams; i++) {
      memcpy(formats_in[i], &state->input_streams[i].stream_format, 8);
      streams_follow =
          avb_stream_format_at_rate(state, false, i, formats_in[i], requested);
    }
    for (uint16_t i = 0; streams_follow && i < state->num_output_streams; i++) {
      memcpy(formats_out[i], &state->output_streams[i].stream_format, 8);
      streams_follow =
          avb_stream_format_at_rate(state, true, i, formats_out[i], requested);
    }
    if (!supported) {
      status = aecp_status_bad_arguments;
    } else if (any_running) {
      status = aecp_status_stream_is_running;
    } else if (!streams_follow) {
      status = aecp_status_not_supported;
    } else if (avb_audio_set_rate(state, requested) != ESP_OK) {
      status = aecp_status_entity_misbehaving;
    } else {
      changed = true;
      avb_persist_save_rate(state);
      for (uint16_t i = 0; i < state->num_input_streams; i++)
        memcpy(&state->input_streams[i].stream_format, formats_in[i], 8);
      for (uint16_t i = 0; i < state->num_output_streams; i++) {
        if (avb_output_is_video(state, i))
          continue;
        memcpy(&state->output_streams[i].stream_format, formats_out[i], 8);
        avb_output_stream_declare_now(state, i, -1);
      }
      avbinfo("Sampling rate changed to %lu Hz", (unsigned long)requested);
    }
  }

  current = state->config.default_sample_rate;
  int_to_octets(&current, cmd->sampling_rate, 4);
  cmd->common.header.msg_type = aecp_msg_type_aem_response;
  cmd->common.header.status_valtime = (uint8_t)status;
  uint16_t control_data_len = sizeof(*cmd) - AVTP_CDL_PREAMBLE_LEN;
  cmd->common.header.control_data_len_h = (control_data_len >> 8) & 0x07;
  cmd->common.header.control_data_len = control_data_len & 0xFF;
  int ret = avb_net_send_to(state, ethertype_avtp, cmd, sizeof(*cmd), &ts,
                            src_addr);
  if (ret < 0)
    avberr("send AECP %s_SAMPLING_RATE response failed: %d",
           is_set ? "SET" : "GET", errno);
  if (changed) {
    avb_unsol_notify(state, cmd, sizeof(*cmd), avb_unsol_kind_aem,
                     cmd->common.controller_entity_id, src_addr);
    for (uint16_t i = 0; i < state->num_input_streams; i++) {
      avb_unsol_notify_stream_format(state, &cmd->common, false, i);
      avb_persist_append_input_stream(state, i);
    }
    for (uint16_t i = 0; i < state->num_output_streams; i++) {
      if (avb_output_is_video(state, i))
        continue; /* its format did not change */
      avb_unsol_notify_stream_format(state, &cmd->common, true, i);
      avb_persist_append_output_stream(state, i);
    }
  }
  return ret;
}

/* Process AECP command get/set max transit time (IEEE 1722.1 §7.4.77/78,
 * Milan v1.3 §5.4.2.30/31). Milan uses this value as the Stream Output
 * presentation-time offset. */
int avb_process_aecp_cmd_get_max_transit_time(avb_state_s *state,
                                              aecp_message_u *msg,
                                              eth_addr_t *src_addr) {

  struct timespec ts;
  aecp_max_transit_time_s *rsp = (aecp_max_transit_time_s *)msg;
  bool is_set = (rsp->aem.command_type == aecp_cmd_code_set_max_transit_time);
  uint16_t descriptor_type = octets_to_uint(rsp->descriptor_type, 2);
  uint16_t index = octets_to_uint(rsp->descriptor_index, 2);
  uint64_t requested_ns = is_set ? octets_to_uint(rsp->max_transit_time, 8) : 0;

  aecp_status_t status = aecp_status_success;
  bool changed = false;
  if (descriptor_type != aem_desc_type_stream_output ||
      index >= state->num_output_streams) {
    status = aecp_status_no_such_descriptor;
  } else if (is_set && state->output_streams[index].streaming) {
    status = aecp_status_stream_is_running;
  } else if (is_set && requested_ns > 0x7FFFFFFFULL) {
    status = aecp_status_bad_arguments;
  } else if (is_set && state->locked &&
             memcmp(state->locked_by, rsp->common.controller_entity_id,
                    UNIQUE_ID_LEN) != 0) {
    status = aecp_status_entity_locked;
  } else if (is_set && state->acquired &&
             memcmp(state->acquired_by, rsp->common.controller_entity_id,
                    UNIQUE_ID_LEN) != 0) {
    status = aecp_status_entity_acquired;
  } else if (is_set) {
    changed = state->output_streams[index].presentation_time_offset_ns !=
              (uint32_t)requested_ns;
    state->output_streams[index].presentation_time_offset_ns =
        (uint32_t)requested_ns;
    avb_persist_append_output_stream(state, index);
    avbinfo("Stream Output %u presentation offset set to %lu ns", index,
            (unsigned long)requested_ns);
  }

  uint64_t current_ns = 0;
  if (index < state->num_output_streams)
    current_ns = avb_output_presentation_offset_ns(state, index);
  int_to_octets(&current_ns, rsp->max_transit_time, 8);

  rsp->common.header.msg_type = aecp_msg_type_aem_response;
  rsp->common.header.status_valtime = (uint8_t)status;
  uint16_t cdl = sizeof(aecp_max_transit_time_s) - AVTP_CDL_PREAMBLE_LEN;
  rsp->common.header.control_data_len_h = (cdl >> 8) & 0x07;
  rsp->common.header.control_data_len = cdl & 0xFF;

  int ret = avb_net_send_to(state, ethertype_avtp, rsp,
                            sizeof(aecp_max_transit_time_s), &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP MAX_TRANSIT_TIME response failed: %d", errno);
  }
  if (status == aecp_status_success && changed)
    avb_unsol_notify(state, rsp, sizeof(aecp_max_transit_time_s),
                     avb_unsol_kind_aem, rsp->common.controller_entity_id,
                     src_addr);
  return ret;
}

/* Process AECP GET_MEMORY_OBJECT_LENGTH: the logo's size, the console
 * log's header plus held bytes, the stored crash dump's size, or a staged
 * firmware image's size. */
int avb_process_aecp_cmd_get_memory_object_length(avb_state_s *state,
                                                  aecp_message_u *msg,
                                                  eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_memory_object_length_s *rsp = &msg->memory_object_length;
  uint16_t index = octets_to_uint(rsp->memory_object_index, 2);
  aecp_status_t status = aecp_status_success;
  uint64_t length = 0;
  switch (avb_memory_object_kind(index)) {
  case avb_memory_object_logo:
    length = state->logo_length;
    break;
  case avb_memory_object_log:
    length = avb_log_object_length();
    break;
  case avb_memory_object_crash:
    length = avb_crash_object_length();
    break;
  case avb_memory_object_firmware:
    length = avb_fw_object_length();
    break;
#if CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT
  case avb_memory_object_coprocessor_firmware:
    length = avb_cpfw_object_length();
    break;
#endif
  default:
    status = aecp_status_no_such_descriptor;
  }
  int_to_octets(&length, rsp->length, 8);

  rsp->common.header.msg_type = aecp_msg_type_aem_response;
  rsp->common.header.status_valtime = (uint8_t)status;
  uint16_t cdl = sizeof(aecp_memory_object_length_s) - AVTP_CDL_PREAMBLE_LEN;
  rsp->common.header.control_data_len_h = (cdl >> 8) & 0x07;
  rsp->common.header.control_data_len = cdl & 0xFF;
  int ret = avb_net_send_to(state, ethertype_avtp, rsp,
                            sizeof(aecp_memory_object_length_s), &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP GET_MEMORY_OBJECT_LENGTH response failed: %d", errno);
  }
  return ret;
}

/* Process AECP START_OPERATION on a memory object: ERASE of the crash dump
 * (one flash sector, ~45 ms, done before the response, then
 * OPERATION_STATUS 1000), and UPLOAD, STORE and STORE_AND_REBOOT of the
 * firmware image (avbfw.c, which reports through OPERATION_STATUS). */
int avb_process_aecp_cmd_start_operation(avb_state_s *state,
                                         aecp_message_u *msg,
                                         eth_addr_t *src_addr) {
  static uint16_t s_erase_op_id;
  struct timespec ts;
  aecp_start_operation_s *rsp = &msg->start_operation;
  uint16_t descriptor_type = octets_to_uint(rsp->descriptor_type, 2);
  uint16_t index = octets_to_uint(rsp->descriptor_index, 2);
  uint16_t operation = octets_to_uint(rsp->operation_type, 2);
  avb_memory_object_kind_t kind = avb_memory_object_kind(index);
  /* values follow operation_type; UPLOAD's is the image length (u64) */
  int values_len = (int)avb_aecp_msg_len(msg) - (int)sizeof(*rsp);
  const uint8_t *values = (const uint8_t *)msg + sizeof(*rsp);

  aecp_status_t status = aecp_status_success;
  uint16_t operation_id = 0;
  bool erased = false;
  if (descriptor_type != aem_desc_type_memory_object ||
      kind == avb_memory_object_none) {
    status = aecp_status_no_such_descriptor;
  } else if (kind == avb_memory_object_crash &&
             operation == aem_memory_obj_op_type_erase) {
    if (avb_crash_object_erase() != ESP_OK) {
      status = aecp_status_entity_misbehaving;
    } else {
      if (++s_erase_op_id == 0)
        s_erase_op_id = 1;
      operation_id = s_erase_op_id;
      erased = true;
    }
#if CONFIG_ESP_AVB_FIRMWARE_OBJECT
  } else if (kind == avb_memory_object_firmware &&
             operation == aem_memory_obj_op_type_upload) {
    if (values_len < 8)
      status = aecp_status_bad_arguments;
    else
      status = avb_fw_start_upload(state, octets_to_uint(values, 8),
                                   &operation_id);
  } else if (kind == avb_memory_object_firmware &&
             (operation == aem_memory_obj_op_type_store ||
              operation == aem_memory_obj_op_type_store_and_reboot)) {
    status = avb_fw_start_store(
        state, operation == aem_memory_obj_op_type_store_and_reboot,
        &operation_id);
#endif
#if CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT
  } else if (kind == avb_memory_object_coprocessor_firmware &&
             operation == aem_memory_obj_op_type_upload) {
    if (values_len < 8)
      status = aecp_status_bad_arguments;
    else
      status = avb_cpfw_start_upload(state, octets_to_uint(values, 8),
                                     &operation_id);
  } else if (kind == avb_memory_object_coprocessor_firmware &&
             (operation == aem_memory_obj_op_type_store ||
              operation == aem_memory_obj_op_type_store_and_reboot)) {
    status = avb_cpfw_start_store(state, &operation_id);
#endif
  } else {
    status = aecp_status_not_supported;
  }
  (void)values;
  (void)values_len;
  int_to_octets(&operation_id, rsp->operation_id, 2);
  rsp->common.header.msg_type = aecp_msg_type_aem_response;
  rsp->common.header.status_valtime = (uint8_t)status;
  int ret = avb_net_send_to(state, ethertype_avtp, rsp, avb_aecp_msg_len(msg),
                            &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP START_OPERATION response failed: %d", errno);
  }
  if (erased)
    avb_send_operation_status(state, descriptor_type, index, operation_id,
                              1000);
  return ret;
}

/* Process AECP ABORT_OPERATION (IEEE 1722.1-2021 command 0x0035): a
 * firmware upload in progress. */
int avb_process_aecp_cmd_abort_operation(avb_state_s *state,
                                         aecp_message_u *msg,
                                         eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_start_operation_s *rsp = &msg->start_operation;
  uint16_t descriptor_type = octets_to_uint(rsp->descriptor_type, 2);
  uint16_t index = octets_to_uint(rsp->descriptor_index, 2);
  uint16_t operation_id = octets_to_uint(rsp->operation_id, 2);
  aecp_status_t status = aecp_status_bad_arguments;
  if (descriptor_type != aem_desc_type_memory_object ||
      avb_memory_object_kind(index) == avb_memory_object_none) {
    status = aecp_status_no_such_descriptor;
#if CONFIG_ESP_AVB_FIRMWARE_OBJECT
  } else if (avb_memory_object_kind(index) == avb_memory_object_firmware) {
    status = avb_fw_abort(state, operation_id);
#endif
#if CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT
  } else if (avb_memory_object_kind(index) ==
             avb_memory_object_coprocessor_firmware) {
    status = avb_cpfw_abort(state, operation_id);
#endif
  }
  (void)operation_id;
  rsp->common.header.msg_type = aecp_msg_type_aem_response;
  rsp->common.header.status_valtime = (uint8_t)status;
  int ret = avb_net_send_to(state, ethertype_avtp, rsp, avb_aecp_msg_len(msg),
                            &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP ABORT_OPERATION response failed: %d", errno);
  }
  return ret;
}

int avb_process_aecp_cmd_get_stream_info(avb_state_s *state,
                                         aecp_message_u *msg,
                                         eth_addr_t *src_addr) {

  // validate descriptor type is stream input or output
  uint16_t descriptor_type =
      octets_to_uint(msg->get_stream_info.descriptor_type, 2);
  if (descriptor_type != aem_desc_type_stream_input &&
      descriptor_type != aem_desc_type_stream_output) {
    avbdebug("AECP Get Stream Info: unsupported descriptor type: %d",
             descriptor_type);
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }

  // validate descriptor index is in range
  uint16_t index = octets_to_uint(msg->get_stream_info.descriptor_index, 2);
  bool is_output = descriptor_type == aem_desc_type_stream_output;
  if ((is_output && index >= state->num_output_streams) ||
      (!is_output && index >= state->num_input_streams)) {
    avbdebug("AECP Get Stream Info: descriptor index out of range: %d", index);
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }

  // send the response
  return avb_send_aecp_rsp_get_stream_info(state, &msg->get_stream_info,
                                           src_addr);
}

uint16_t avb_fill_rsp_get_avb_info(avb_state_s *state, aecp_get_avb_info_s *msg,
                                   aecp_get_avb_info_rsp_s *response) {
  memset(response, 0, sizeof(*response));
  memcpy(response, msg, sizeof(aecp_get_avb_info_s));
  response->common.header.msg_type = aecp_msg_type_aem_response;

  // Populate gPTP BTC ID from PTP status. Two cases:
  //   1. Syncing to a remote BTC → report that BTC's id.
  //   2. BTCA has elected us as BTC (no remote source selected) →
  //      report our own clock identity, otherwise the field stays
  //      zero and looks like "no BTC" to controllers like Hive.
  //      Applies in both gPTP and standard PTP profiles.
  if (state->ptp_status.clock_source_selected) {
    memcpy(&response->gptp_btc_id, state->ptp_status.clock_source_info.btc_id,
           UNIQUE_ID_LEN);
  } else {
    memcpy(&response->gptp_btc_id, state->ptp_status.own_identity_info.id,
           UNIQUE_ID_LEN);
  }

  // populate propagation delay from PTP peer delay measurement
  uint32_t prop_delay = (uint32_t)state->ptp_status.peer_delay_ns;
  int_to_octets(&prop_delay, response->propagation_delay, 4);

  response->gptp_domain_number = state->avb_interface.domain_number;
  response->flags.as_capable = state->ptp_status.as_capable;
  response->flags.gptp_enabled = state->avb_interface.flags.gptp_supported;
  response->flags.srp_enabled = state->avb_interface.flags.srp_supported;

  // populate MSRP mappings from state
  int_to_octets(&state->msrp_mappings_count, response->msrp_mappings_count, 2);
  memcpy(response->msrp_mappings, state->msrp_mappings,
         state->msrp_mappings_count * sizeof(aem_msrp_mapping_s));

  uint16_t control_data_len =
      sizeof(aecp_get_avb_info_rsp_s) - AVTP_CDL_PREAMBLE_LEN;

  response->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  response->common.header.control_data_len = control_data_len & 0xFF;

  return sizeof(aecp_get_avb_info_rsp_s);
}

int avb_send_aecp_rsp_get_avb_info(avb_state_s *state, aecp_get_avb_info_s *msg,
                                   eth_addr_t *dest_addr) {
  struct timespec ts;
  aecp_get_avb_info_rsp_s response;
  uint16_t msg_len = avb_fill_rsp_get_avb_info(state, msg, &response);
  int ret = avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts,
                            dest_addr);
  if (ret < 0) {
    avberr("send AECP Get AVB Info response failed: %d", errno);
  }
  return ret;
}

int avb_process_aecp_cmd_get_avb_info(avb_state_s *state, aecp_message_u *msg,
                                      eth_addr_t *src_addr) {

  // validate descriptor type is avb_interface
  uint16_t descriptor_type =
      octets_to_uint(msg->get_avb_info.descriptor_type, 2);
  if (descriptor_type != aem_desc_type_avb_interface) {
    avbdebug("AECP Get AVB Info: unsupported descriptor type: %d",
             descriptor_type);
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }

  // validate descriptor index (only one interface supported)
  uint16_t index = octets_to_uint(msg->get_avb_info.descriptor_index, 2);
  if (index != 0) {
    avbdebug("AECP Get AVB Info: descriptor index out of range: %d", index);
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }

  // send the response
  return avb_send_aecp_rsp_get_avb_info(state, &msg->get_avb_info, src_addr);
}

uint16_t avb_fill_rsp_get_as_path(avb_state_s *state, aecp_get_as_path_s *msg,
                                  aecp_get_as_path_rsp_s *response) {
  memset(response, 0, sizeof(*response));
  memcpy(response, msg, sizeof(aecp_get_as_path_s));
  response->common.header.msg_type = aecp_msg_type_aem_response;

  uint16_t count = ptpd_status_path(&state->ptp_status,
                                    response->path_sequence, AECP_MAX_AS_PATH_COUNT);
  int_to_octets(&count, response->count, 2);

  uint16_t msg_len = offsetof(aecp_get_as_path_rsp_s, path_sequence) +
                     count * UNIQUE_ID_LEN;
  uint16_t control_data_len = msg_len - AVTP_CDL_PREAMBLE_LEN;

  response->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  response->common.header.control_data_len = control_data_len & 0xFF;

  return msg_len;
}

int avb_send_aecp_rsp_get_as_path(avb_state_s *state, aecp_get_as_path_s *msg,
                                  eth_addr_t *dest_addr) {
  struct timespec ts;
  aecp_get_as_path_rsp_s response;
  uint16_t msg_len = avb_fill_rsp_get_as_path(state, msg, &response);
  int ret = avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts,
                            dest_addr);
  if (ret < 0) {
    avberr("send AECP Get AS Path response failed: %d", errno);
  }
  return ret;
}

int avb_process_aecp_cmd_get_as_path(avb_state_s *state, aecp_message_u *msg,
                                     eth_addr_t *src_addr) {

  // validate descriptor index (only one interface supported)
  uint16_t index = octets_to_uint(msg->get_as_path.descriptor_index, 2);
  if (index != 0) {
    avbdebug("AECP Get AS Path: descriptor index out of range: %d", index);
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }

  // send the response
  return avb_send_aecp_rsp_get_as_path(state, &msg->get_as_path, src_addr);
}

/* Build the GET_COUNTERS response for a command; 0 for a descriptor type
 * without counters. Counters exist for entity, stream input, stream
 * output, avb interface and clock domain. */
uint16_t avb_fill_rsp_get_counters(avb_state_s *state, aecp_get_counters_s *msg,
                                   aecp_get_counters_rsp_s *response) {
  (void)state;
  memset(response, 0, sizeof(*response));
  /* Copy the command only; copying the full response size pulled stale
   * RX buffer bytes into the counters block. */
  memcpy(response, msg, sizeof(aecp_get_counters_s));
  response->common.header.msg_type = aecp_msg_type_aem_response;
  uint16_t descriptor_type = octets_to_uint(msg->descriptor_type, 2);
  uint16_t descriptor_index = octets_to_uint(msg->descriptor_index, 2);

  // check if the descriptor type is supported
  switch (descriptor_type) {
  case aem_desc_type_entity:
    /* no entity specific counters */
    break;
  case aem_desc_type_stream_input:
    avb_get_stream_in_counters(&response->counters_valid.stream_in_counters_val,
                               &response->counters_block.stream_in_counters);
    /* Only stream input 0 carries AVTPDU counters; CRF and other inputs
     * report their valid flags with zero counts. */
    if (descriptor_index != 0)
      memset(&response->counters_block, 0, sizeof(response->counters_block));
    break;
  case aem_desc_type_stream_output:
    /* The video output counts its own AVTPDUs and frames. */
    if (avb_output_is_video(state, descriptor_index)) {
      avb_cvf_get_counters(&response->counters_valid.stream_out_counters_val,
                           &response->counters_block.stream_out_counters);
      break;
    }
    avb_get_stream_out_counters(
        &response->counters_valid.stream_out_counters_val,
        &response->counters_block.stream_out_counters);
    if (descriptor_index != 0)
      memset(&response->counters_block, 0, sizeof(response->counters_block));
    break;
  case aem_desc_type_avb_interface: {
    /* Set valid flags for Milan mandatory counters (Table 5.10) */
    aem_avb_interface_counters_val_s *iface_valid =
        &response->counters_valid.avb_interface_counters_val;
    iface_valid->link_up = true;
    iface_valid->link_down = true;
    iface_valid->gptp_btc_changed = true;
    aem_avb_interface_counters_s *iface =
        &response->counters_block.avb_interface_counters;
    memset(iface, 0, sizeof(*iface));
    int_to_octets(&state->iface_link_up_count, iface->link_up, 4);
    int_to_octets(&state->iface_link_down_count, iface->link_down, 4);
    int_to_octets(&state->iface_btc_changed_count, iface->gptp_btc_changed, 4);
#ifdef CONFIG_ESP_AVB_WIFI_FAILOVER
    /* Entity-specific 1-3: failovers to Wi-Fi, fail-backs to wired, and
     * seconds spent on Wi-Fi. */
    uint32_t to_wifi, to_wired, wifi_seconds;
    avb_net_failover_counts(&to_wifi, &to_wired, &wifi_seconds);
    iface_valid->entity_specific1 = true;
    iface_valid->entity_specific2 = true;
    iface_valid->entity_specific3 = true;
    int_to_octets(&to_wifi, iface->entity_specific1, 4);
    int_to_octets(&to_wired, iface->entity_specific2, 4);
    int_to_octets(&wifi_seconds, iface->entity_specific3, 4);
#endif
    break;
  }
  case aem_desc_type_clock_domain: {
    /* Set valid flags for Milan mandatory counters (Table 5.12) */
    aem_clock_domain_counters_val_s *clock_valid =
        &response->counters_valid.clock_domain_counters_val;
    clock_valid->locked = true;
    clock_valid->unlocked = true;
    break;
  }
  default:
    return 0;
  }

  uint16_t control_data_len =
      sizeof(aecp_get_counters_rsp_s) - AVTP_CDL_PREAMBLE_LEN;
  response->common.header.control_data_len_h = (control_data_len >> 8) & 0xFF;
  response->common.header.control_data_len = control_data_len & 0xFF;
  return sizeof(aecp_get_counters_rsp_s);
}

int avb_process_aecp_cmd_get_counters(avb_state_s *state, aecp_message_u *msg,
                                      eth_addr_t *src_addr) {
  struct timespec ts;
  aecp_get_counters_rsp_s response;
  uint16_t msg_len =
      avb_fill_rsp_get_counters(state, &msg->get_counters, &response);
  if (msg_len == 0) {
    char desc_type_str[7];
    octets_to_hex_string(msg->get_counters.descriptor_type, 2, desc_type_str,
                         '-');
    avbdebug("AECP Get Counters for unsupported descriptor type %s",
             desc_type_str);
    return avb_reflect_aem_command(state, msg, src_addr,
                                   aecp_status_no_such_descriptor);
  }
  int ret =
      avb_net_send_to(state, ethertype_avtp, &response, msg_len, &ts, src_addr);
  if (ret < 0) {
    avberr("send AECP Get Counters response failed: %d", errno);
  }
  return ret;
}

int avb_process_aecp_rsp_register_unsol_notif(avb_state_s *state,
                                              aecp_message_u *msg) {
  return OK;
}

int avb_process_aecp_rsp_deregister_unsol_notif(avb_state_s *state,
                                                aecp_message_u *msg) {
  return OK;
}

int avb_process_aecp_rsp_entity_available(avb_state_s *state,
                                          aecp_message_u *msg) {
  return OK;
}

int avb_process_aecp_rsp_controller_available(avb_state_s *state,
                                              aecp_message_u *msg) {
  avb_unsol_controller_replied(state, msg);
  return OK;
}

/* Process AECP response get stream info
 * this may be sent as an unsolicited notification
 */
int avb_process_aecp_rsp_get_stream_info(avb_state_s *state,
                                         aecp_message_u *msg) {

  // find the talker and update the talker info
  int index = avb_find_entity_by_id(state, &msg->common.target_entity_id,
                                    avb_entity_type_talker);
  if (index == NOT_FOUND) {
    avberr("Ignoring AECP Get Stream Info response for unknown talker");
    return OK;
  }
  // update the talker stream info
  else {
    memcpy(&state->talkers[index].stream, &msg->get_stream_info_rsp.stream,
           sizeof(aem_stream_summary_s));
  }
  return OK;
}

/* Process AECP response get counters
 * this may be sent by the talker as an unsolicited notification
 */
int avb_process_aecp_rsp_get_counters(avb_state_s *state, aecp_message_u *msg) {
  return OK;
}

#if !AVB_ENTITY_HAS_STREAMS
/* A maintenance entity serves discovery, locking, notifications, the
 * descriptors of its model, the AVB interface and the memory objects:
 * SUCCESS for a command it takes, else the status to refuse it with. */
static aecp_status_t avb_maintenance_entity_refuses(aecp_message_u *msg) {
  switch (msg->basic.aem.command_type) {
  case aecp_cmd_code_register_unsol_notif:
  case aecp_cmd_code_deregister_unsol_notif:
  case aecp_cmd_code_acquire_entity:
  case aecp_cmd_code_lock_entity:
  case aecp_cmd_code_entity_available:
  case aecp_cmd_code_get_configuration:
  case aecp_cmd_code_get_avb_info:
  case aecp_cmd_code_get_as_path:
  case aecp_cmd_code_get_memory_object_length:
  case aecp_cmd_code_start_operation:
  case aecp_cmd_code_abort_operation:
    return aecp_status_success;
  case aecp_cmd_code_read_descriptor:
    switch (octets_to_uint(msg->read_descriptor.descriptor_type, 2)) {
    case aem_desc_type_entity:
    case aem_desc_type_configuration:
    case aem_desc_type_avb_interface:
    case aem_desc_type_memory_object:
    case aem_desc_type_locale:
    case aem_desc_type_strings:
      return aecp_status_success;
    default:
      return aecp_status_no_such_descriptor;
    }
  case aecp_cmd_code_get_counters:
    switch (octets_to_uint(msg->get_counters.descriptor_type, 2)) {
    case aem_desc_type_entity:
    case aem_desc_type_avb_interface:
      return aecp_status_success;
    default:
      return aecp_status_no_such_descriptor;
    }
  default:
    return aecp_status_not_implemented;
  }
}
#endif

/* AEM commands that change the entity, refused to a controller other
 * than the one holding the lock or acquisition (IEEE 1722.1-2021 §7.4.2). */
static bool avb_aem_command_changes_state(uint8_t command_type) {
  switch (command_type) {
  case aecp_cmd_code_set_stream_format:
  case aecp_cmd_code_set_clock_source:
  case aecp_cmd_code_set_sampling_rate:
  case aecp_cmd_code_set_configuration:
  case aecp_cmd_code_start_streaming:
  case aecp_cmd_code_stop_streaming:
  case aecp_cmd_code_add_audio_mappings:
  case aecp_cmd_code_remove_audio_mappings:
  case aecp_cmd_code_set_max_transit_time:
  case aecp_cmd_code_set_name:
  case aecp_cmd_code_set_control:
  case aecp_cmd_code_start_operation:
  case aecp_cmd_code_abort_operation:
    return true;
  default:
    return false;
  }
}

/* Answer an AEM command with its own content and an error status */
static int avb_reflect_aem_command(avb_state_s *state, aecp_message_u *msg,
                                   eth_addr_t *src_addr, aecp_status_t status) {
  struct timespec ts;
  msg->header.msg_type = aecp_msg_type_aem_response;
  msg->header.status_valtime = status;
  return avb_net_send_to(state, ethertype_avtp, msg, avb_aecp_msg_len(msg),
                         &ts, src_addr);
}

int avb_process_aecp(avb_state_s *state, aecp_message_u *msg,
                     eth_addr_t *src_addr) {

  /* Drop commands not addressed to us. Responses must always pass through
   * so the inflight tracker can match them. AVB Community Vendor Unique MSRP
   * wrappers are endpoint-origin multicast advertisements, not controller
   * commands, so process them regardless of target_entity_id. */
  uint8_t msg_type = msg->header.msg_type;
  bool is_cvu_command = false;
  if (msg_type == aecp_msg_type_vendor_unique_command) {
    aecp_cvu_common_s *cvu = (aecp_cvu_common_s *)msg;
    uint8_t expected_cvu_pid[] = CVU_PROTOCOL_ID;
    is_cvu_command = memcmp(cvu->protocol_id, expected_cvu_pid, 6) == 0;
  }
  bool is_command = (msg_type == aecp_msg_type_aem_command ||
                     msg_type == aecp_msg_type_addr_access_command ||
                     msg_type == aecp_msg_type_vendor_unique_command);
  if (is_command && !is_cvu_command &&
      memcmp(msg->common.target_entity_id, state->own_entity.summary.entity_id,
             UNIQUE_ID_LEN) != 0) {
    return OK;
  }
  if (is_command && !is_cvu_command)
    avb_unsol_heard(state, &msg->common.controller_entity_id, src_addr);

  /* CVU SRP is never answered; earlier implementations did answer, and
   * those responses must be ignored rather than matched to anything. */
  if (msg_type == aecp_msg_type_vendor_unique_response) {
    aecp_cvu_common_s *cvu = (aecp_cvu_common_s *)msg;
    uint8_t cvu_pid[] = CVU_PROTOCOL_ID;
    if (memcmp(cvu->protocol_id, cvu_pid, 6) == 0)
      return OK;
  }

  /* Process ADDRESS_ACCESS command (separate message type from AEM) */
  if (msg->header.msg_type == aecp_msg_type_addr_access_command) {
    return avb_process_aecp_addr_access(state, msg, src_addr);
  }

#if !AVB_ENTITY_HAS_STREAMS
  /* A maintenance entity: Milan MVU commands get NOT_IMPLEMENTED, the
   * AVB Lite and AVB Wireless ones nothing, as before it was an entity. */
  if (msg->header.msg_type == aecp_msg_type_vendor_unique_command) {
    aecp_mvu_common_s *mvu = (aecp_mvu_common_s *)msg;
    uint8_t mvu_pid[] = MVU_PROTOCOL_ID;
    if (memcmp(mvu->protocol_id, mvu_pid, 6) != 0)
      return OK;
    uint16_t cdl = (mvu->common.header.control_data_len_h << 8) |
                   mvu->common.header.control_data_len;
    return avb_send_mvu_response(state, msg, src_addr,
                                 AVTP_CDL_PREAMBLE_LEN + cdl,
                                 aecp_status_not_implemented);
  }
#endif

  /* Process AVB Lite CVU / Milan MVU Vendor Unique commands */
  if (msg->header.msg_type == aecp_msg_type_vendor_unique_command) {
    aecp_cvu_common_s *cvu = (aecp_cvu_common_s *)msg;
    uint8_t expected_cvu_pid[] = CVU_PROTOCOL_ID;
    if (memcmp(cvu->protocol_id, expected_cvu_pid, 6) == 0) {
      return avb_process_aecp_cmd_cvu_srp(state, msg, src_addr);
    }
    uint8_t lite_status_pid[] = LITE_STATUS_PROTOCOL_ID;
    if (memcmp(cvu->protocol_id, lite_status_pid, 6) == 0) {
      return avb_process_aecp_cmd_lite_status(state, msg, src_addr);
    }
    uint8_t wireless_pid[] = WIRELESS_STATUS_PROTOCOL_ID;
    if (memcmp(cvu->protocol_id, wireless_pid, 6) == 0) {
      return avb_process_aecp_cmd_wireless_status(state, msg, src_addr);
    }

    /* Validate MVU protocol ID */
    aecp_mvu_common_s *mvu = (aecp_mvu_common_s *)msg;
    uint8_t expected_pid[] = MVU_PROTOCOL_ID;
    if (memcmp(mvu->protocol_id, expected_pid, 6) != 0) {
      return OK; /* Not AVB Lite CVU or Milan MVU — ignore */
    }
    uint16_t mvu_cmd = (mvu->command_type_h << 8) | mvu->command_type;
    switch (mvu_cmd) {
    case mvu_cmd_get_milan_info:
      return avb_process_aecp_cmd_mvu_get_milan_info(state, msg, src_addr);
    case mvu_cmd_bind_stream:
      return avb_process_aecp_cmd_mvu_bind_stream(state, msg, src_addr, false);
    case mvu_cmd_unbind_stream:
      return avb_process_aecp_cmd_mvu_bind_stream(state, msg, src_addr, true);
    case mvu_cmd_get_system_unique_id:
      return avb_process_aecp_cmd_mvu_get_system_unique_id(state, msg,
                                                           src_addr);
    case mvu_cmd_set_media_clock_ref_info:
      return avb_process_aecp_cmd_mvu_media_clock_ref_info(state, msg, src_addr,
                                                           true);
    case mvu_cmd_get_media_clock_ref_info:
      return avb_process_aecp_cmd_mvu_media_clock_ref_info(state, msg, src_addr,
                                                           false);
    case mvu_cmd_get_stream_input_info_ex:
      return avb_process_aecp_cmd_mvu_get_stream_input_info_ex(state, msg,
                                                               src_addr);
    default:
      /* Milan v1.3 §5.4.3: unsupported MVU commands must be reflected back
       * with NOT_IMPLEMENTED status rather than silently dropped */
      avbinfo("MVU: unsupported command 0x%04x, returning NOT_IMPLEMENTED",
              mvu_cmd);
      uint16_t cdl = (mvu->common.header.control_data_len_h << 8) |
                     mvu->common.header.control_data_len;
      uint16_t msg_len = AVTP_CDL_PREAMBLE_LEN + cdl;
      return avb_send_mvu_response(state, msg, src_addr, msg_len,
                                   aecp_status_not_implemented);
    }
  }

  /* Process AECP AEM commands */
  if (msg->header.msg_type == aecp_msg_type_aem_command) {
#if !AVB_ENTITY_HAS_STREAMS
    aecp_status_t refused = avb_maintenance_entity_refuses(msg);
    if (refused != aecp_status_success)
      return avb_reflect_aem_command(state, msg, src_addr, refused);
#endif
    if (avb_aem_command_changes_state(msg->basic.aem.command_type) &&
        avb_acquired_or_locked_by_other(state,
                                        &msg->common.controller_entity_id)) {
      return avb_reflect_aem_command(
          state, msg, src_addr,
          state->acquired ? aecp_status_entity_acquired
                          : aecp_status_entity_locked);
    }
    switch (msg->basic.aem.command_type) {
    case aecp_cmd_code_register_unsol_notif:
      return avb_process_aecp_cmd_register_unsol_notif(state, msg, src_addr);
      break;
    case aecp_cmd_code_deregister_unsol_notif:
      return avb_process_aecp_cmd_deregister_unsol_notif(state, msg, src_addr);
      break;
    case aecp_cmd_code_acquire_entity:
      return avb_process_aecp_cmd_acquire_entity(state, msg, src_addr);
      break;
    case aecp_cmd_code_lock_entity:
      return avb_process_aecp_cmd_lock_entity(state, msg, src_addr);
      break;
    case aecp_cmd_code_entity_available:
      return avb_process_aecp_cmd_entity_available(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_configuration:
      return avb_process_aecp_cmd_get_configuration(state, msg, src_addr);
      break;
    case aecp_cmd_code_set_configuration:
      return avb_process_aecp_cmd_set_configuration(state, msg, src_addr);
    case aecp_cmd_code_start_streaming:
    case aecp_cmd_code_stop_streaming:
      return avb_process_aecp_cmd_streaming(state, msg, src_addr);
    case aecp_cmd_code_get_audio_map:
      return avb_process_aecp_cmd_get_audio_map(state, msg, src_addr);
    case aecp_cmd_code_get_dynamic_info:
      return avb_process_aecp_cmd_get_dynamic_info(state, msg, src_addr);
    case aecp_cmd_code_add_audio_mappings:
    case aecp_cmd_code_remove_audio_mappings:
      return avb_process_aecp_cmd_audio_mappings(state, msg, src_addr);
    case aecp_cmd_code_read_descriptor:
      return avb_process_aecp_cmd_read_descriptor(state, msg, src_addr);
      break;
    case aecp_cmd_code_set_stream_format:
      return avb_process_aecp_cmd_set_stream_format(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_stream_format:
      return avb_process_aecp_cmd_get_stream_format(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_clock_source:
      return avb_process_aecp_cmd_get_clock_source(state, msg, src_addr);
      break;
    case aecp_cmd_code_set_clock_source:
      return avb_process_aecp_cmd_set_clock_source(state, msg, src_addr);
      break;
    case aecp_cmd_code_set_sampling_rate:
    case aecp_cmd_code_get_sampling_rate:
      return avb_process_aecp_cmd_sampling_rate(state, msg, src_addr);
    case aecp_cmd_code_get_stream_info:
      return avb_process_aecp_cmd_get_stream_info(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_avb_info:
      return avb_process_aecp_cmd_get_avb_info(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_as_path:
      return avb_process_aecp_cmd_get_as_path(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_counters:
      return avb_process_aecp_cmd_get_counters(state, msg, src_addr);
      break;
    case aecp_cmd_code_set_max_transit_time:
    case aecp_cmd_code_get_max_transit_time:
      return avb_process_aecp_cmd_get_max_transit_time(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_memory_object_length:
      return avb_process_aecp_cmd_get_memory_object_length(state, msg,
                                                           src_addr);
    case aecp_cmd_code_start_operation:
      return avb_process_aecp_cmd_start_operation(state, msg, src_addr);
    case aecp_cmd_code_abort_operation:
      return avb_process_aecp_cmd_abort_operation(state, msg, src_addr);
    case aecp_cmd_code_set_name:
      return avb_process_aecp_cmd_set_name(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_name:
      return avb_process_aecp_cmd_get_name(state, msg, src_addr);
      break;
    case aecp_cmd_code_set_control:
      return avb_process_aecp_cmd_set_control(state, msg, src_addr);
      break;
    case aecp_cmd_code_get_control:
      return avb_process_aecp_cmd_get_control(state, msg, src_addr);
      break;
    default: {
      /* IEEE 1722.1-2021 §9.2.1.3.1.4: unhandled AEM commands must be reflected
       * back with NOT_IMPLEMENTED status rather than silently dropped */
      avbdebug("AECP: unhandled AEM command 0x%04x, returning NOT_IMPLEMENTED",
              msg->basic.aem.command_type);
      struct timespec ts;
      uint16_t cdl =
          (msg->header.control_data_len_h << 8) | msg->header.control_data_len;
      uint16_t msg_len = AVTP_CDL_PREAMBLE_LEN + cdl;
      msg->header.msg_type = aecp_msg_type_aem_response;
      msg->header.status_valtime = aecp_status_not_implemented;
      return avb_net_send_to(state, ethertype_avtp, msg, msg_len, &ts,
                             src_addr);
    }
    }
  }
  /* Process AECP responses */
  else {
    switch (msg->basic.aem.command_type) {
    case aecp_cmd_code_register_unsol_notif:
      return avb_process_aecp_rsp_register_unsol_notif(state, msg);
      break;
    case aecp_cmd_code_deregister_unsol_notif:
      return avb_process_aecp_rsp_deregister_unsol_notif(state, msg);
      break;
    case aecp_cmd_code_entity_available:
      return avb_process_aecp_rsp_entity_available(state, msg);
      break;
    case aecp_cmd_code_controller_available:
      return avb_process_aecp_rsp_controller_available(state, msg);
      break;
    case aecp_cmd_code_get_stream_info:
      return avb_process_aecp_rsp_get_stream_info(state, msg);
      break;
    case aecp_cmd_code_get_counters:
      return avb_process_aecp_rsp_get_counters(state, msg);
      break;
    default:
      return OK;
    }
  }
}

#ifdef CONFIG_ESP_AVB_ROLE_ENDPOINT_WIRELESS
/* AVB Wireless §3.5: the access point sends a station each ACMP frame
 * group addressed and again individually addressed, and the station
 * answers once. The copies arrive milliseconds apart; a controller's
 * retry, the same message again, only after the command's timeout, at
 * least 200 ms, so a retry is still answered. */
#define ACMP_COPY_WINDOW_US 100000
#define ACMP_RECENT_COUNT 8

static bool avb_acmp_received_twice(const acmp_message_s *msg) {
  static acmp_message_s s_recent[ACMP_RECENT_COUNT];
  static int64_t s_recent_us[ACMP_RECENT_COUNT];
  static int s_next_recent;
  int64_t now_us = esp_timer_get_time();
  for (int i = 0; i < ACMP_RECENT_COUNT; i++) {
    if (s_recent_us[i] != 0 &&
        now_us - s_recent_us[i] < ACMP_COPY_WINDOW_US &&
        memcmp(&s_recent[i], msg, sizeof(*msg)) == 0)
      return true;
  }
  s_recent[s_next_recent] = *msg;
  s_recent_us[s_next_recent] = now_us;
  s_next_recent = (s_next_recent + 1) % ACMP_RECENT_COUNT;
  return false;
}
#endif

int avb_process_acmp(avb_state_s *state, acmp_message_s *msg) {
#ifdef CONFIG_ESP_AVB_ROLE_ENDPOINT_WIRELESS
  const uint8_t *target = acmp_target_entity_id(msg);
  if (target != NULL &&
      memcmp(target, state->own_entity.summary.entity_id, UNIQUE_ID_LEN) ==
          0 &&
      avb_acmp_received_twice(msg)) {
    static bool s_copy_seen;
    if (!s_copy_seen) {
      avbinfo("ACMP arrives twice from the access point, answering once");
      s_copy_seen = true;
    }
    avbdebug("%s received twice",
             get_acmp_message_type_name(msg->header.msg_type));
    return OK;
  }
#endif

  switch (msg->header.msg_type) {
  case acmp_msg_type_connect_rx_command:
    if (memcmp(msg->listener_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbdebug("Ignoring ACMP Connect RX Command for different listener");
      break;
    }
    avb_process_acmp_connect_rx_command(state, msg, false, false);
    break;
  case acmp_msg_type_disconnect_rx_command:
    if (memcmp(msg->listener_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbinfo("Ignoring ACMP Disconnect RX Command for different listener");
      break;
    }
    avb_process_acmp_connect_rx_command(state, msg, true, false);
    break;
  case acmp_msg_type_connect_tx_command:
    if (memcmp(msg->talker_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbdebug("Ignoring ACMP Connect TX Command for different talker");
      break;
    }
    avb_process_acmp_connect_tx_command(state, msg, false);
    break;
  case acmp_msg_type_connect_tx_response:
    if (memcmp(msg->listener_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbdebug("Ignoring ACMP Connect TX Response for different listener");
      break;
    }
    avb_process_acmp_connect_tx_response(state, msg, false);
    break;
  case acmp_msg_type_disconnect_tx_command:
    if (memcmp(msg->talker_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbinfo("Ignoring ACMP Disconnect TX Command for different talker");
      break;
    }
    avb_process_acmp_connect_tx_command(state, msg, true);
    break;
  case acmp_msg_type_disconnect_tx_response:
    if (memcmp(msg->listener_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbinfo("Ignoring ACMP Disconnect TX Response for different listener");
      break;
    }
    avb_process_acmp_connect_tx_response(state, msg, true);
    break;
  case acmp_msg_type_get_rx_state_command:
    if (memcmp(msg->listener_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbinfo("Ignoring ACMP Get RX State Command for different listener");
      break;
    }
    avb_process_acmp_get_rx_state_command(state, msg, true);
    break;
  case acmp_msg_type_get_tx_state_command:
    if (memcmp(msg->talker_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbinfo("Ignoring ACMP Get TX State Command for different talker");
      break;
    }
    avb_process_acmp_get_tx_state_command(state, msg, true);
    break;
  case acmp_msg_type_get_tx_connection_command:
    if (memcmp(msg->talker_entity_id, state->own_entity.summary.entity_id,
               UNIQUE_ID_LEN) != 0) {
      avbinfo("Ignoring ACMP Get TX Connection Command for different talker");
      break;
    }
    avb_process_acmp_get_tx_connection_command(state, msg, true);
    break;
  default:
    avbinfo("Ignoring %s (unsupported)",
            get_acmp_message_type_name(msg->header.msg_type));
    break;
  }
  return OK;
}

int avb_send_acmp_command(avb_state_s *state, acmp_msg_type_t msg_type,
                          acmp_message_s *command, bool retried,
                          bool track_inflight) {
  int ret = OK;
  struct timespec ts;
  int control_data_len = 84; // IEEE 1722.1-2021 sets it at 84 bytes

  // Set ACMP common-header fields so callers that build commands from
  // scratch (e.g., MVU UNBIND_STREAM → DISCONNECT_TX) don't have to.
  // Incomplete header bytes cause listeners to silently drop the frame
  // as malformed (observed with Mac's CoreAudio refusing DISCONNECT_TX
  // unless control_data_length is populated).
  command->header.subtype = avtp_subtype_acmp;
  command->header.msg_type = msg_type;
  command->header.sv = 0;
  command->header.version = 0;
  command->header.status_valtime = 0;
  command->header.control_data_len_h = (control_data_len >> 8) & 0x07;
  command->header.control_data_len = control_data_len & 0xFF;

  // increment the sequence ID
  state->acmp_seq_id++;
  int_to_octets(&state->acmp_seq_id, &command->seq_id, 2);

  // send the message
  uint16_t msg_len = control_data_len + 12; // 12 bytes for the header
  ret = avb_net_send(state, ethertype_avtp, command, msg_len, &ts);
  if (ret < 0) {
    avberr("Failed to send %s (error: %d)",
           get_acmp_message_type_name(msg_type), errno);
  }

  if (track_inflight) {
    // add the command to the inflight commands list
    avb_add_inflight_command(state, (atdecc_command_u *)command, false);
  }

  avbdebug("Sent %s%s", get_acmp_message_type_name(msg_type),
          track_inflight ? "" : " (best-effort)");
  return ret;
}

int avb_send_acmp_response(avb_state_s *state, acmp_msg_type_t msg_type,
                           acmp_message_s *response, acmp_status_t status) {
  int ret = OK;
  struct timespec ts;
  int control_data_len = 84; // IEEE 1722.1-2021 sets it at 84 bytes

  // Set the message type and status
  // sequence ID should be already set
  response->header.msg_type = msg_type;
  response->header.status_valtime = status;

  // as the response is mostly a copy of the command we will
  // keep the control data length the same as the command;
  // if the status is success, then we use the new control data length
  if (status == acmp_status_success) {
    response->header.control_data_len = control_data_len;
  }

  // send the message
  uint16_t msg_len =
      response->header.control_data_len + 12; // 12 bytes for the header
  ret = avb_net_send(state, ethertype_avtp, response, msg_len, &ts);
  if (ret < 0) {
    avberr("Failed to send %s (error: %d)",
           get_acmp_message_type_name(msg_type), errno);
  }
  avbdebug("Sent %s", get_acmp_message_type_name(msg_type));
  return ret;
}

/* Behind a Wi-Fi hop a stream is Class B (AVB Wireless §4), so a station
 * listener asks for Class B whatever it was asked or last recorded: a
 * wired talker takes the class from the first connection, and the bridge
 * refuses a Class A stream toward Wi-Fi. CLASS_B is the 0x0001 ACMP flag. */
static uint16_t listener_connect_flags(const avb_state_s *state,
                                       uint16_t flags) {
  if (state->port[0].medium == avb_port_medium_wifi_ftm ||
      avb_net_failover_wifi())
    flags |= 0x0001;
  return flags;
}

/* Process ACMP connect/disconnect rx command */
static int avb_send_listener_talker_command(avb_state_s *state,
                                            acmp_message_s *msg,
                                            bool disconnect, bool mvu_bind) {
  acmp_msg_type_t tx_command_type = disconnect
                                        ? acmp_msg_type_disconnect_tx_command
                                        : acmp_msg_type_connect_tx_command;

  acmp_message_s new_command = {0};
  memcpy(&new_command, msg, sizeof(acmp_message_s));
  if (!disconnect) {
    uint16_t flags =
        listener_connect_flags(state, octets_to_uint(new_command.flags, 2));
    int_to_octets(&flags, new_command.flags, 2);
  }

  /* For MVU BIND/UNBIND the AECP response has already accepted the binding
   * state change. This talker-side ACMP command is the listener's subsequent
   * probe/cleanup step, and is especially needed for non-Milan talkers. */
  int ret = avb_send_acmp_command(state, tx_command_type, &new_command, false,
                                  !mvu_bind && !disconnect);
  return ret;
}

/* Clear a listener's binding, keeping the descriptor's format and VLAN.
 * One that is running or probing also stops its stream and withdraws its
 * SRP Listener declaration. */
static acmp_status_t avb_clear_listener_binding(avb_state_s *state,
                                                acmp_message_s *msg,
                                                bool has_binding) {
  if (has_binding)
    return avb_disconnect_listener(state, msg);

  avb_listener_stream_s *stream =
      &state->input_streams[octets_to_uint(msg->listener_uid, 2)];
  avtp_stream_format_s saved_format = stream->stream_format;
  uint8_t saved_vlan[2];
  memcpy(saved_vlan, stream->vlan_id, 2);
  memset(stream, 0, sizeof(*stream));
  stream->stream_format = saved_format;
  memcpy(stream->vlan_id, saved_vlan, 2);
  return acmp_status_success;
}

int avb_process_acmp_connect_rx_command(avb_state_s *state, acmp_message_s *msg,
                                        bool disconnect, bool mvu_bind) {
  uint16_t index = octets_to_uint(msg->listener_uid, 2);
  acmp_msg_type_t rx_response_type = disconnect
                                         ? acmp_msg_type_disconnect_rx_response
                                         : acmp_msg_type_connect_rx_response;

  /* Basic protocol checks common to ACMP CONNECT/DISCONNECT_RX and MVU
   * BIND/UNBIND_STREAM. MVU callers translate failures to AECP status. */
  if (!avb_valid_talker_listener_uid(state, index, avb_entity_type_listener)) {
    if (!mvu_bind) {
      avb_send_acmp_response(state, rx_response_type, msg,
                             acmp_status_listener_unknown_id);
    }
    return ERROR;
  }
  if (avb_acquired_or_locked_by_other(state, &msg->controller_entity_id)) {
    avberr("ConnRX cmd: Locked or acquired by another controller");
    if (!mvu_bind) {
      avb_send_acmp_response(state, rx_response_type, msg,
                             acmp_status_controller_not_authorized);
    }
    return ERROR;
  }

  avb_listener_stream_s *stream = &state->input_streams[index];
  bool has_binding = stream->connected || stream->pending_connection;
  static const uint8_t unbound[UNIQUE_ID_LEN] = {0};
  bool bound = memcmp(stream->talker_id, unbound, UNIQUE_ID_LEN) != 0;
  bool same_talker =
      memcmp(stream->talker_id, msg->talker_entity_id, UNIQUE_ID_LEN) == 0 &&
      memcmp(stream->talker_uid, msg->talker_uid, 2) == 0;

  if (disconnect && has_binding && !same_talker) {
    avberr("DisconnRX cmd: Listener is connected to a different talker");
    if (!mvu_bind) {
      avb_send_acmp_response(state, rx_response_type, msg,
                             acmp_status_not_connected);
    }
    return ERROR;
  }

  if (disconnect) {
    acmp_status_t status = avb_clear_listener_binding(state, msg, has_binding);
    if (status != acmp_status_success) {
      avberr("Failed to disconnect listener");
      if (!mvu_bind) {
        avb_send_acmp_response(state, rx_response_type, msg, status);
      }
      return ERROR;
    }

    if (mvu_bind) {
      return OK;
    }
    int tx_ret = avb_send_listener_talker_command(state, msg, true, false);
    acmp_status_t rsp_status =
        tx_ret >= 0 ? acmp_status_success : acmp_status_listener_misbehaving;
    avb_send_acmp_response(state, rx_response_type, msg, rsp_status);
    return avb_persist_append_input_stream(state, index);
  }

  /* A bind naming another talker replaces the binding, as Milan v1.3
   * requires in every bound state (RCV_BIND_RX_CMD, e.g. §5.5.3.6.43): stop
   * the stream and SRP, then bind and probe the new talker below. Refusing it
   * with LISTENER_EXCLUSIVE kept a listener on its old talker when a
   * controller moved it to a new one. The old talker also gets the same
   * DISCONNECT_TX an unbind sends, for talkers that count ACMP listeners. */
  if (bound && !same_talker) {
    acmp_message_s old_binding = {0};
    old_binding.header.subtype = avtp_subtype_acmp;
    memcpy(old_binding.talker_entity_id, stream->talker_id, UNIQUE_ID_LEN);
    memcpy(old_binding.talker_uid, stream->talker_uid, 2);
    memcpy(old_binding.listener_entity_id, msg->listener_entity_id,
           UNIQUE_ID_LEN);
    memcpy(old_binding.listener_uid, msg->listener_uid, 2);
    memcpy(old_binding.controller_entity_id, msg->controller_entity_id,
           UNIQUE_ID_LEN);
    /* BIND_STREAM sets STREAMING_WAIT before it calls in here. */
    uint8_t streaming_wait = stream->stream_flags.streaming_wait;
    avb_clear_listener_binding(state, &old_binding, has_binding);
    stream->stream_flags.streaming_wait = streaming_wait;
    avb_send_listener_talker_command(state, &old_binding, true, mvu_bind);
    avbinfo("ConnRX cmd: stream_input %u leaves its old talker for the new "
            "binding",
            index);
  }

  /* CONNECT_RX / BIND_STREAM: update and persist the listener binding before
   * probing the talker. This keeps Milan and non-Milan controller binding state
   * handling aligned and lets the binding survive talker-side ACMP failure. */
  memcpy(stream->talker_id, msg->talker_entity_id, UNIQUE_ID_LEN);
  memcpy(stream->talker_uid, msg->talker_uid, 2);
  memcpy(stream->controller_id, msg->controller_entity_id, UNIQUE_ID_LEN);
  stream->pending_connection = true;

  if (mvu_bind) {
    return OK;
  }
  int tx_ret = avb_send_listener_talker_command(state, msg, false, false);
  acmp_status_t rsp_status =
      tx_ret >= 0 ? acmp_status_success : acmp_status_listener_misbehaving;
  avb_send_acmp_response(state, rx_response_type, msg, rsp_status);
  return avb_persist_append_input_stream(state, index);
}

static int find_talker_listener_by_identity(avb_talker_stream_s *stream,
                                            const unique_id_t entity_id,
                                            const uint8_t uid[2]) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (memcmp(stream->connected_listeners[i].identity.id, entity_id,
               UNIQUE_ID_LEN) == 0 &&
        memcmp(stream->connected_listeners[i].identity.uid, uid, 2) == 0) {
      return i;
    }
  }
  return NOT_FOUND;
}

static int find_talker_listener_by_entity(avb_talker_stream_s *stream,
                                          const unique_id_t entity_id) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (memcmp(stream->connected_listeners[i].identity.id, entity_id,
               UNIQUE_ID_LEN) == 0) {
      return i;
    }
  }
  return NOT_FOUND;
}

static uint16_t
count_acmp_connected_talker_listeners(avb_talker_stream_s *stream) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  uint16_t connected = 0;

  for (uint16_t i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (stream->connected_listeners[i].acmp_connected) {
      connected++;
    }
  }

  return connected;
}

static int find_or_add_talker_listener_by_identity(avb_talker_stream_s *stream,
                                                   const unique_id_t entity_id,
                                                   const uint8_t uid[2]) {
  int idx = find_talker_listener_by_identity(stream, entity_id, uid);
  if (idx != NOT_FOUND)
    return idx;

  /* MSRP Ready can arrive before ACMP and has no listener_uid. In that case an
   * entry may already exist for this listener entity with uid zero/unknown;
   * merge ACMP into it instead of creating a second half-connected entry. */
  idx = find_talker_listener_by_entity(stream, entity_id);
  if (idx != NOT_FOUND && !stream->connected_listeners[idx].acmp_connected) {
    memcpy(stream->connected_listeners[idx].identity.uid, uid, 2);
    return idx;
  }

  /* Last-resort merge: if MSRP Ready arrived before we had ADP identity for
   * the listener, the entry has only MAC/msrp_ready. If it is the sole pending
   * non-ACMP entry for this stream, attach this ACMP identity to it. */
  int pending_idx = NOT_FOUND;
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (!stream->connected_listeners[i].acmp_connected &&
        stream->connected_listeners[i].msrp_ready) {
      if (pending_idx != NOT_FOUND) {
        pending_idx = NOT_FOUND; /* ambiguous */
        break;
      }
      pending_idx = i;
    }
  }
  if (pending_idx != NOT_FOUND) {
    memcpy(stream->connected_listeners[pending_idx].identity.id, entity_id,
           UNIQUE_ID_LEN);
    memcpy(stream->connected_listeners[pending_idx].identity.uid, uid, 2);
    return pending_idx;
  }

  count = octets_to_uint(stream->connection_count, 2);
  if (count >= AVB_MAX_NUM_CONNECTED_LISTENERS)
    return NOT_FOUND;

  idx = count;
  memcpy(stream->connected_listeners[idx].identity.id, entity_id,
         UNIQUE_ID_LEN);
  memcpy(stream->connected_listeners[idx].identity.uid, uid, 2);
  count++;
  int_to_octets(&count, stream->connection_count, 2);
  return idx;
}

int avb_process_acmp_connect_tx_command(avb_state_s *state, acmp_message_s *msg,
                                        bool disconnect) {
  int ret = OK;
  acmp_msg_type_t tx_response_type = disconnect
                                         ? acmp_msg_type_disconnect_tx_response
                                         : acmp_msg_type_connect_tx_response;

  // validate talker UID refers to one of our output streams
  uint16_t talker_uid = octets_to_uint(msg->talker_uid, 2);
  if (!avb_valid_talker_listener_uid(state, talker_uid,
                                     avb_entity_type_talker)) {
    avb_send_acmp_response(state, tx_response_type, msg,
                           acmp_status_talker_unknown_id);
    return ERROR;
  }

  // check if locked or acquired by another controller
  if (avb_acquired_or_locked_by_other(state, &msg->controller_entity_id)) {
    avberr("ConnTX cmd: Locked or acquired by another controller");
    avb_send_acmp_response(state, tx_response_type, msg,
                           acmp_status_controller_not_authorized);
    return ERROR;
  }
  avb_talker_stream_s *stream = &state->output_streams[talker_uid];
  int listener_idx = find_talker_listener_by_identity(
      stream, msg->listener_entity_id, msg->listener_uid);

  if (disconnect && listener_idx == NOT_FOUND) {
    /* Be tolerant of older half-state where the MSRP entry had entity_id but no
     * listener_uid yet. ACMP disconnect is still authoritative for the entity.
     */
    listener_idx =
        find_talker_listener_by_entity(stream, msg->listener_entity_id);
  }

  if (disconnect && state->config.milan_compliant) {
    /* Milan v1.3 §5.5.4.2: a talker only answers DISCONNECT_TX, with the
     * Table 5.50 fields; whether it streams follows the SRP reservation
     * (§5.5.4.1). Behind a bridge every downstream listener is merged into
     * one MSRP row, which an ACMP connect also lands on, so removing the
     * matched row here could stop the stream for listeners still behind
     * it. Only the ACMP mark is cleared, and a row ACMP alone created is
     * dropped. */
    if (listener_idx != NOT_FOUND) {
      if (stream->connected_listeners[listener_idx].msrp_ready) {
        stream->connected_listeners[listener_idx].acmp_connected = false;
      } else {
        avb_remove_talker_listener_by_index(stream, listener_idx);
      }
      avbinfo("ACMP: listener released stream %d by DISCONNECT_TX "
              "(count=%u, streaming unchanged)",
              talker_uid,
              (unsigned)octets_to_uint(stream->connection_count, 2));
    }
    memset(msg->connection_count, 0, 2);
    memset(msg->flags, 0, 2);
    memset(msg->stream_id, 0, UNIQUE_ID_LEN);
    memset(msg->stream_dest_addr, 0, ETH_ADDR_LEN);
    memset(msg->stream_vlan_id, 0, 2);
    avb_send_acmp_response(state, tx_response_type, msg, acmp_status_success);
    return ret;
  }

  if (disconnect) {
    /* ACMP disconnect is authoritative. Remove this listener's ACMP/MSRP state
     * immediately so stale periodic MSRP Ready declarations cannot restart the
     * stream while we wait for an MSRP Leave (which may be delayed or lost). */
    if (listener_idx != NOT_FOUND) {
      avb_remove_talker_listener_by_index(stream, listener_idx);
      avbinfo("ACMP: listener disconnected from stream %d (count=%u)",
              talker_uid, (unsigned)octets_to_uint(stream->connection_count, 2));
    } else {
      avbwarn("ACMP: disconnect for unknown listener on stream %d", talker_uid);
    }

    uint16_t count = octets_to_uint(stream->connection_count, 2);
    if (stream->streaming && count == 0) {
      avb_stop_stream_out(state, talker_uid);
    }
  } else {
    /* IEEE 1722.1-2021 §8.2.1.16 Table 8-4: CLASS_B is the 0x0001
     * flag (the table's bit numbering is MSB-first labeling, every
     * mainstream implementation carries CLASS_B as the least
     * significant bit). One stream goes out in one class: the first
     * ACMP-confirmed listener sets it, and while other such listeners
     * remain, a request for the other class gets the stream's current
     * class instead of a refusal (Milan v1.3 §5.5.4.1: a probe gets
     * success, §5.5.2.7: it does not change the talker's state).
     * MSRP-only listener entries (peers that declared Listener but
     * never completed ACMP CONNECT_TX) do not hold the class. */
    uint16_t cmd_flags = octets_to_uint(msg->flags, 2);
    bool req_class_b = (cmd_flags & 0x0001) != 0;
    /* An AAF format's frame interval is its class: the other class would
     * reserve the wrong interval, twice the bandwidth for 250 us frames
     * sent as Class A, too little for 125 us frames sent as Class B.
     * Controllers mostly leave CLASS_B clear, so without this every Class
     * B format went out as Class A. The response's flag tells the
     * listener. */
    bool format_class_b = false;
    if (avb_output_format_class(&stream->stream_format, &format_class_b) &&
        format_class_b != req_class_b) {
      avbinfo("ACMP: stream %d stays Class %c for its frame interval, "
              "Class %c asked",
              talker_uid, format_class_b ? 'B' : 'A', req_class_b ? 'B' : 'A');
      req_class_b = format_class_b;
    }
    /* Behind a Wi-Fi hop a stream is Class B (AVB Wireless §4) whatever
     * the connect asks; the response's CLASS_B flag tells the listener. */
    if (state->port[0].medium == avb_port_medium_wifi_ftm && !req_class_b) {
      avbinfo("ACMP: stream %d stays Class B behind Wi-Fi", talker_uid);
      req_class_b = true;
    }
    /* On a failover to Wi-Fi a stream keeps its class: a Class A stream
     * is withdrawn until wired returns, and a class change would alter
     * its reservation under the same stream ID, which switches can hold
     * stale for an hour. */
    if (avb_net_failover_wifi()) {
      if (!stream->stream_info_flags.class_b ||
          avb_output_is_video(state, talker_uid)) {
        avbinfo("ACMP: stream %d is %s, not offered over Wi-Fi", talker_uid,
                avb_output_is_video(state, talker_uid) ? "video" : "Class A");
        avb_send_acmp_response(state, tx_response_type, msg,
                               acmp_status_talker_misbehaving);
        return ERROR;
      }
      req_class_b = true;
    }
    /* The requester's own earlier connection does not hold the class. */
    uint16_t conn_count = octets_to_uint(stream->connection_count, 2);
    int other_listeners = 0;
    for (int i = 0; i < conn_count && i < AVB_MAX_NUM_CONNECTED_LISTENERS;
         i++) {
      if (stream->connected_listeners[i].acmp_connected && i != listener_idx)
        other_listeners++;
    }
    if (other_listeners > 0 &&
        (bool)stream->stream_info_flags.class_b != req_class_b) {
      avbinfo("ACMP: stream %d stays Class %s for %d other listener(s), "
              "Class %s asked",
              talker_uid, stream->stream_info_flags.class_b ? "B" : "A",
              other_listeners, req_class_b ? "B" : "A");
      req_class_b = stream->stream_info_flags.class_b;
    }

    listener_idx = find_or_add_talker_listener_by_identity(
        stream, msg->listener_entity_id, msg->listener_uid);
    if (listener_idx == NOT_FOUND) {
      avberr("ACMP: connected_listeners full for stream %d", talker_uid);
      avb_send_acmp_response(state, tx_response_type, msg,
                             acmp_status_talker_exclusive);
      return ERROR;
    }
    stream->connected_listeners[listener_idx].acmp_connected = true;
    stream->connected_listeners[listener_idx].asking_failed = false;
    stream->connected_listeners[listener_idx].last_seen_us =
        esp_timer_get_time();

    /* With no other listener, the request sets the stream's class.
     * Also re-derive vlan_id from msrp_mappings[mapping_index] —
     * Class A and Class B may live on different VIDs (strict AVB
     * switches enforce one-class-per-VLAN), so the per-stream vlan_id
     * has to follow the class flip. */
    if (stream->stream_info_flags.class_b != req_class_b) {
      avbinfo("ACMP: stream %d class set to %s by its only listener",
              talker_uid, req_class_b ? "B" : "A");
      stream->stream_info_flags.class_b = req_class_b ? 1 : 0;
      uint16_t mapping_index = req_class_b ? 1 : 0;
      if (mapping_index < state->msrp_mappings_count) {
        memcpy(stream->vlan_id, state->msrp_mappings[mapping_index].vlan_id, 2);
      }
      /* Boot in this class next time: the listener asks for it again when
       * it reconnects, and a change of class costs two LeaveAll periods. */
      avb_persist_append_output_stream(state, talker_uid);
      /* Unless it moves to a new stream ID, which the response below
       * gives the listener. */
      avb_output_stream_declare_now(state, talker_uid, listener_idx);
    }

    avbinfo(
        "ACMP: listener connected to stream %d (count=%u, msrp=%d, class=%c)",
        talker_uid, (unsigned)octets_to_uint(stream->connection_count, 2),
        stream->connected_listeners[listener_idx].msrp_ready,
        stream->stream_info_flags.class_b ? 'B' : 'A');

    /* If MSRP Ready arrived before ACMP CONNECT_TX, start now that both halves
     * of the connection state are present. In AVB Lite the transport pass
     * starts the stream once it serves a listener. */
    if (stream->connected_listeners[listener_idx].msrp_ready &&
        !stream->streaming && !state->avb_lite) {
      avb_start_stream_out(state, talker_uid);
    }
  }

  /* Respond with current talker stream state. Echo CLASS_B so the
   * listener mirrors the same bit on its side. */
  memcpy(msg->stream_id, state->output_streams[talker_uid].stream_id,
         UNIQUE_ID_LEN);
  memcpy(msg->stream_dest_addr,
         state->output_streams[talker_uid].stream_dest_addr, ETH_ADDR_LEN);
  memcpy(msg->stream_vlan_id, state->output_streams[talker_uid].vlan_id, 2);
  /* ACMP connections only: listeners known only from MSRP (a bridge's
   * merged Listener) made a DISCONNECT_TX answer 1 with none left, and
   * GET_TX_STATE disagree with CONNECT_TX. */
  uint16_t acmp_count = count_acmp_connected_talker_listeners(stream);
  /* Milan v1.3 Table 5.48: a PROBE_TX_RESPONSE carries connection_count 0
   * and REGISTERING_FAILED 0; FAST_CONNECT and STREAMING_WAIT echo the
   * command. */
  if (state->config.milan_compliant)
    acmp_count = 0;
  int_to_octets(&acmp_count, msg->connection_count, 2);
  uint16_t rsp_flags = octets_to_uint(msg->flags, 2);
  if (state->config.milan_compliant)
    rsp_flags &= ~0x0040u; /* REGISTERING_FAILED */
  if (stream->stream_info_flags.class_b)
    rsp_flags |= 0x0001u;
  else
    rsp_flags &= ~0x0001u;
  int_to_octets(&rsp_flags, msg->flags, 2);
  avb_send_acmp_response(state, tx_response_type, msg, acmp_status_success);
  return ret;
}

int avb_process_acmp_connect_tx_response(avb_state_s *state,
                                         acmp_message_s *response,
                                         bool disconnect) {
  int ret = OK;
  acmp_status_t status = response->header.status_valtime;
  uint16_t listener_uid =
      octets_to_uint(response->listener_uid, 2); // for the conn tx command
  acmp_msg_type_t rx_reponse_type = disconnect
                                        ? acmp_msg_type_disconnect_rx_response
                                        : acmp_msg_type_connect_rx_response;

  // check if listener is valid
  if (!avb_valid_talker_listener_uid(state, listener_uid,
                                     avb_entity_type_listener)) {
    if (disconnect) {
      // don't send a disconnect rx response if the listener is unknown
      return ERROR;
    }
    status = acmp_status_listener_unknown_id;
  }

  // TODO: is this needed? create a response message for the controller
  acmp_message_s new_response = {0};
  memcpy(&new_response, response, sizeof(acmp_message_s));

  bool start_stream_in = false;
  if (!disconnect) {
    /* Capture before avb_connect_listener, which sets connected=true.
     * A repeated CONNECT_TX_RESPONSE (controller retry) must not try to
     * restart an already-running stream-in. */
    bool was_connected = state->input_streams[listener_uid].connected;
    bool was_provisional = state->input_streams[listener_uid].provisional;
    unique_id_t old_stream_id;
    memcpy(old_stream_id, state->input_streams[listener_uid].stream_id,
           UNIQUE_ID_LEN);
    // if succcessful connect tx response then connect the listener
    /* On a failover to Wi-Fi a stream goes on only as Class B (the bridge
     * refuses Class A toward Wi-Fi): a talker that answers Class A parks
     * it until wired returns. */
    bool parked = response->header.status_valtime == acmp_status_success &&
                  avb_net_failover_wifi() &&
                  !(octets_to_uint(response->flags, 2) & 0x0001) &&
                  status != acmp_status_listener_unknown_id;
    if (parked) {
      if (!state->input_streams[listener_uid].failover_parked)
        avbwarn("Failover: stream_input %d's talker offers no Class B; "
                "parked until wired", listener_uid);
      state->input_streams[listener_uid].failover_parked = true;
    } else if (response->header.status_valtime == acmp_status_success) {
      status = avb_connect_listener(state, response);
      avbdebug("ConnTX rsp: listener_uid=%d, connect_status=%d", listener_uid,
              status);
      start_stream_in = status == acmp_status_success && !was_connected;
      if (status == acmp_status_success && was_connected) {
        if (memcmp(old_stream_id,
                   state->input_streams[listener_uid].stream_id,
                   UNIQUE_ID_LEN) != 0) {
          /* A provisional stream_id guess was wrong, or the talker moved
           * its stream to a new ID: restart RX on the one from its
           * response, or it keeps filtering on the old ID. */
          avbwarn("ConnTX rsp: %s; restarting stream-in %d",
                  was_provisional ? "provisional stream_id mismatch"
                                  : "talker moved the stream to a new ID",
                  listener_uid);
          avb_stop_stream_in(state, listener_uid);
          start_stream_in = true;
        } else {
          avbdebug("ConnTX rsp: listener_uid=%d already connected; "
                  "keeping stream-in", listener_uid);
        }
      }
    } else {
      avbwarn("ConnTX rsp: talker returned status %d",
              response->header.status_valtime);
    }
    // update input stream
    state->input_streams[listener_uid].pending_connection = false;
  }

  /* Find the original controller-facing RX command and copy its sequence ID
   * before removing anything from the compacted inflight array. Removing the
   * TX inflight first can shift indices; using state->inflight_commands[index]
   * after that is fragile and can remove the wrong RX command or suppress the
   * RX response under load. */
  acmp_message_s lookup_response = {0};
  memcpy(&lookup_response, response, sizeof(lookup_response));
  lookup_response.header.msg_type = rx_reponse_type;

  int inbound_index = avb_find_inflight_command_by_data(
      state, (atdecc_command_u *)&lookup_response, true);
  uint16_t inbound_seq_id = 0;
  bool has_inbound_rx = inbound_index != NOT_FOUND;
  if (has_inbound_rx) {
    inbound_seq_id = state->inflight_commands[inbound_index].acmp_seq_id;
    int_to_octets(&inbound_seq_id, &new_response.seq_id, 2);
  }

  // remove the inflight command for the connect tx command, if tracked.
  // Plain ACMP/MVU disconnect TX is often sent best-effort after the RX
  // response has already gone to the controller, so its TX response may have
  // no outbound inflight entry. Late responses after a timeout can also arrive
  // without an inflight entry. Do not log a removal error for those cases.
  uint16_t tx_seq_id = octets_to_uint(response->seq_id, 2);
  if (avb_find_inflight_command(state, tx_seq_id, false) != NOT_FOUND) {
    avb_remove_inflight_command(state, tx_seq_id, false);
  } else if (!disconnect) {
    avbwarn("ConnTX rsp: no outbound inflight for seq=%u", tx_seq_id);
  }

  // remove the inflight command for the original connect rx command
  if (has_inbound_rx) {
    avb_remove_inflight_command(state, inbound_seq_id, true);
  }

  if (start_stream_in) {
    int stream_ret = avb_start_stream_in(state, listener_uid);
    avbinfo("avb_start_stream_in returned %d", stream_ret);
  }
  return ret;
}

int avb_process_acmp_get_rx_state_command(avb_state_s *state,
                                          acmp_message_s *msg, bool rx) {
  uint16_t listener_uid = octets_to_uint(msg->listener_uid, 2);

  // validate listener UID
  if (!avb_valid_talker_listener_uid(state, listener_uid,
                                     avb_entity_type_listener)) {
    avb_send_acmp_response(state, acmp_msg_type_get_rx_state_response, msg,
                           acmp_status_listener_unknown_id);
    return ERROR;
  }

  // build response from current listener stream state
  acmp_message_s response = {0};
  memcpy(&response, msg, sizeof(acmp_message_s));
  avb_listener_stream_s *stream = &state->input_streams[listener_uid];

  // populate talker info and stream fields from the listener's stored state
  memcpy(&response.talker_entity_id, &stream->talker_id, UNIQUE_ID_LEN);
  memcpy(&response.talker_uid, &stream->talker_uid, 2);
  memcpy(&response.stream_id, &stream->stream_id, UNIQUE_ID_LEN);
  memcpy(&response.stream_dest_addr, &stream->stream_dest_addr,
         sizeof(eth_addr_t));
  memcpy(&response.stream_vlan_id, &stream->vlan_id, 2);

  // set connection count: 1 if connected, 0 otherwise
  uint16_t count = stream->connected ? 1 : 0;
  int_to_octets(&count, response.connection_count, 2);

  return avb_send_acmp_response(state, acmp_msg_type_get_rx_state_response,
                                &response, acmp_status_success);
}

/* Process ACMP get tx state command. In Milan-compliant mode, response fields
 * follow Milan v1.3 Table 5.52 (on success): listener_entity_id,
 * listener_unique_id, connection_count, FAST_CONNECT, STREAMING_WAIT all set
 * to 0. In plain IEEE 1722.1 AVB mode, report the actual ACMP-connected
 * listener count. stream_id / stream_dest_mac / stream_vlan_id reflect our
 * Talker attribute state. REGISTERING_FAILED is per Milan Table 5.23 based on
 * the MSRP state machine — we don't track that per-declaration yet, so leave it
 * cleared until wired up. */
int avb_process_acmp_get_tx_state_command(avb_state_s *state,
                                          acmp_message_s *msg, bool tx) {
  uint16_t talker_uid = octets_to_uint(msg->talker_uid, 2);

  // validate talker UID
  if (!avb_valid_talker_listener_uid(state, talker_uid,
                                     avb_entity_type_talker)) {
    avb_send_acmp_response(state, acmp_msg_type_get_tx_state_response, msg,
                           acmp_status_talker_unknown_id);
    return ERROR;
  }

  // build response — start from the command so shared fields (controller
  // entity id, talker entity id, talker_uid, seq_id) are preserved, then
  // override everything Milan requires to be zero.
  acmp_message_s response = {0};
  memcpy(&response, msg, sizeof(acmp_message_s));
  avb_talker_stream_s *stream = &state->output_streams[talker_uid];

  if (state->config.milan_compliant) {
    // Milan Table 5.52: listener_entity_id, listener_unique_id = 0.
    memset(&response.listener_entity_id, 0, UNIQUE_ID_LEN);
    memset(&response.listener_uid, 0, 2);

    // Milan Table 5.52: connection_count = 0 (unlike 1722.1 default of
    // "number of listeners connected"; Hive flags non-zero as a Milan
    // compliance error).
    memset(&response.connection_count, 0, 2);

    // Milan Table 5.52: FAST_CONNECT = 0, STREAMING_WAIT = 0.
    // Clear the entire flags field first (zeroes the other two bits plus
    // any stale flags inherited from the command).
    memset(&response.flags, 0, 2);
  } else {
    uint16_t connected_count = count_acmp_connected_talker_listeners(stream);
    int_to_octets(&connected_count, response.connection_count, 2);
    memset(&response.flags, 0, 2);
  }

  // Milan Table 5.23 REGISTERING_FAILED (ACMP flags bit 6, 0x0040):
  // set iff we are declaring a Talker Advertise/Failed AND at least
  // one connected listener has registered an Asking Failed
  // declaration against this stream. Aggregate over
  // connected_listeners[] — any entry with asking_failed=true lights
  // the flag. */
  uint16_t n_listeners = octets_to_uint(stream->connection_count, 2);
  bool any_asking_failed = false;
  for (uint16_t i = 0; i < n_listeners; i++) {
    if (stream->connected_listeners[i].asking_failed) {
      any_asking_failed = true;
      break;
    }
  }
  if (any_asking_failed) {
    uint16_t flags_u16 = 0x0040; /* REGISTERING_FAILED */
    int_to_octets(&flags_u16, response.flags, 2);
  }

  // Stream identification fields from current talker state (valid only
  // when we're declaring a Talker attribute, which we always do when
  // MAAP has assigned a dest address).
  memcpy(&response.stream_id, &stream->stream_id, UNIQUE_ID_LEN);
  memcpy(&response.stream_dest_addr, &stream->stream_dest_addr,
         sizeof(eth_addr_t));
  memcpy(&response.stream_vlan_id, &stream->vlan_id, 2);

  return avb_send_acmp_response(state, acmp_msg_type_get_tx_state_response,
                                &response, acmp_status_success);
}

/* Process ACMP get tx connection command. Milan v1.3 5.5.4.4 does not use
 * GET_TX_CONNECTION, but plain IEEE 1722.1 uses connection_count in the command
 * as a zero-based connected_listeners[] index. */
int avb_process_acmp_get_tx_connection_command(avb_state_s *state,
                                               acmp_message_s *msg, bool tx) {
  if (state->config.milan_compliant) {
    return avb_send_acmp_response(state,
                                  acmp_msg_type_get_tx_connection_response, msg,
                                  acmp_status_not_supported);
  }

  uint16_t talker_uid = octets_to_uint(msg->talker_uid, 2);
  if (!avb_valid_talker_listener_uid(state, talker_uid,
                                     avb_entity_type_talker)) {
    return avb_send_acmp_response(state,
                                  acmp_msg_type_get_tx_connection_response, msg,
                                  acmp_status_talker_unknown_id);
  }

  avb_talker_stream_s *stream = &state->output_streams[talker_uid];
  /* The index counts ACMP connections, as connection_count does. */
  uint16_t connection_index = octets_to_uint(msg->connection_count, 2);
  uint16_t entries = octets_to_uint(stream->connection_count, 2);
  uint16_t count = count_acmp_connected_talker_listeners(stream);
  int entry = NOT_FOUND;
  for (uint16_t i = 0, seen = 0;
       i < entries && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (!stream->connected_listeners[i].acmp_connected)
      continue;
    if (seen++ == connection_index) {
      entry = i;
      break;
    }
  }
  if (entry == NOT_FOUND) {
    return avb_send_acmp_response(state,
                                  acmp_msg_type_get_tx_connection_response, msg,
                                  acmp_status_no_such_connection);
  }

  acmp_message_s response = {0};
  memcpy(&response, msg, sizeof(acmp_message_s));
  memcpy(response.listener_entity_id,
         stream->connected_listeners[entry].identity.id, UNIQUE_ID_LEN);
  memcpy(response.listener_uid,
         stream->connected_listeners[entry].identity.uid, 2);
  memcpy(response.stream_id, stream->stream_id, UNIQUE_ID_LEN);
  memcpy(response.stream_dest_addr, stream->stream_dest_addr, ETH_ADDR_LEN);
  memcpy(response.stream_vlan_id, stream->vlan_id, 2);
  int_to_octets(&count, response.connection_count, 2);

  return avb_send_acmp_response(state, acmp_msg_type_get_tx_connection_response,
                                &response, acmp_status_success);
}

/* Find an entity in the known list of talkers, listeners, or controllers */
int avb_find_entity_by_id(avb_state_s *state, unique_id_t *entity_id,
                          avb_entity_type_t entity_type) {
  switch (entity_type) {
  case avb_entity_type_talker:
    for (int i = 0; i < state->num_talkers; i++) {
      if (memcmp(state->talkers[i].entity_id, entity_id, UNIQUE_ID_LEN) == 0) {
        return i;
      }
    }
    break;
  case avb_entity_type_listener:
    for (int i = 0; i < state->num_listeners; i++) {
      if (memcmp(state->listeners[i].entity_id, entity_id, UNIQUE_ID_LEN) ==
          0) {
        return i;
      }
    }
    break;
  case avb_entity_type_controller:
    for (int i = 0; i < state->num_controllers; i++) {
      if (memcmp(state->controllers[i].entity_id, entity_id, UNIQUE_ID_LEN) ==
          0) {
        return i;
      }
    }
    break;
  default:
    return NOT_FOUND;
  }
  return NOT_FOUND;
}

// Get the name of the ADP message type
const char *get_adp_message_type_name(adp_msg_type_t message_type) {
  switch (message_type) {
  case adp_msg_type_entity_available:
    return "ADP Entity Available";
  case adp_msg_type_entity_departing:
    return "ADP Entity Departing";
  case adp_msg_type_entity_discover:
    return "ADP Entity Discover";
  default:
    return "Unknown";
  }
}

// Get the name of the AECP command code
const char *get_aecp_command_code_name(aecp_cmd_code_t command_code) {
  switch (command_code) {
  case aecp_cmd_code_acquire_entity:
    return "AECP Acquire Entity";
  case aecp_cmd_code_lock_entity:
    return "AECP Lock Entity";
  case aecp_cmd_code_entity_available:
    return "AECP Entity Available";
  case aecp_cmd_code_controller_available:
    return "AECP Controller Available";
  case aecp_cmd_code_read_descriptor:
    return "AECP Read Descriptor";
  default:
    return "Unknown";
  }
}

// Get the name of the ACMP message type
const char *get_acmp_message_type_name(acmp_msg_type_t message_type) {
  switch (message_type) {
  case acmp_msg_type_connect_tx_command:
    return "ACMP Connect TX Command";
  case acmp_msg_type_connect_tx_response:
    return "ACMP Connect TX Response";
  case acmp_msg_type_disconnect_tx_command:
    return "ACMP Disconnect TX Command";
  case acmp_msg_type_disconnect_tx_response:
    return "ACMP Disconnect TX Response";
  case acmp_msg_type_get_tx_state_command:
    return "ACMP Get TX State Command";
  case acmp_msg_type_get_tx_state_response:
    return "ACMP Get TX State Response";
  case acmp_msg_type_connect_rx_command:
    return "ACMP Connect RX Command";
  case acmp_msg_type_connect_rx_response:
    return "ACMP Connect RX Response";
  case acmp_msg_type_disconnect_rx_command:
    return "ACMP Disconnect RX Command";
  case acmp_msg_type_disconnect_rx_response:
    return "ACMP Disconnect RX Response";
  case acmp_msg_type_get_rx_state_command:
    return "ACMP Get RX State Command";
  case acmp_msg_type_get_rx_state_response:
    return "ACMP Get RX State Response";
  default:
    return "Unknown";
  }
}

/* Check if the talker or listener unique ID is valid */
bool avb_valid_talker_listener_uid(avb_state_s *state, uint16_t uid,
                                   avb_entity_type_t entity_type) {
  /* uid here is the local listener_uid / talker_uid from ACMP
   * (i.e. our own STREAM_INPUT / STREAM_OUTPUT descriptor index).
   * num_listeners / num_talkers count remotely-discovered entities,
   * not our own streams — wrong array. Use num_input/output_streams. */
  switch (entity_type) {
  case avb_entity_type_listener:
    return uid < state->num_input_streams;
  case avb_entity_type_talker:
    return uid < state->num_output_streams;
  default:
    return false;
  }
}

/* Check if the entity is acquired or locked by another entity */
bool avb_acquired_or_locked_by_other(avb_state_s *state,
                                     unique_id_t *entity_id) {
  if (state->acquired &&
      memcmp(state->acquired_by, entity_id, UNIQUE_ID_LEN) != 0) {
    return true;
  }
  if (state->locked &&
      memcmp(state->locked_by, entity_id, UNIQUE_ID_LEN) != 0) {
    return true;
  }
  return false;
}

/* Check whether the target listener stream input is connected/pending to the
 * same talker stream or to a different talker stream. ACMP listener_uid is the
 * local STREAM_INPUT descriptor index; do not scan all inputs here, otherwise
 * a valid audio+CRF pair from the same talker can cross-contaminate state. */
bool avb_listener_is_connected(avb_state_s *state, acmp_message_s *msg,
                               bool same_talker) {
  uint16_t listener_uid = octets_to_uint(msg->listener_uid, 2);
  if (listener_uid >= state->num_input_streams) {
    return false;
  }

  avb_listener_stream_s *stream = &state->input_streams[listener_uid];
  if (!stream->connected && !stream->pending_connection) {
    return false;
  }

  bool entity_same =
      memcmp(stream->talker_id, msg->talker_entity_id, UNIQUE_ID_LEN) == 0;
  bool uid_same = memcmp(stream->talker_uid, msg->talker_uid, 2) == 0;

  if (same_talker) {
    return entity_same && uid_same;
  }

  return !entity_same || !uid_same;
}

/* add an inflight command to the inflight commands list */
// return the index of the command, if the list is full then return -1
int avb_add_inflight_command(avb_state_s *state, atdecc_command_u *command,
                             bool inbound) {
  if (state->num_inflight_commands >= AVB_MAX_NUM_INFLIGHT_COMMANDS) {
    avberr("Cannot add command: Inflight commands list is full.");
    return ERROR;
  }

  // check if the command is already in the list
  atdecc_command_u match_command = {0};
  memcpy(&match_command, command, sizeof(atdecc_command_u));
  match_command.header.msg_type = command->header.msg_type + 1;
  int index = avb_find_inflight_command_by_data(state, &match_command, inbound);
  if (index != NOT_FOUND) {
    avbwarn("Command already in list at index %d", index);
    return index;
  }

  // set the index to the next available slot
  index = state->num_inflight_commands;
  int timeout_ms = 250; // default timeout amount

  // copy the sequence ID from the command and adjust the timeout_ms for ACMP
  // commands
  if (command->header.subtype == avtp_subtype_acmp) {
    state->inflight_commands[index].acmp_seq_id =
        octets_to_uint(command->acmp.seq_id, 2);
    timeout_ms = avb_get_acmp_timeout_ms(
        command->header.msg_type); // ACMP timeouts are more specific
  } else {
    state->inflight_commands[index].aecp_seq_id =
        octets_to_uint(command->aecp.common.seq_id, 2);
  }

  // set the timeout
  struct timeval timeout;
  gettimeofday(&timeout, NULL);
  timeval_add_ms(&timeout, timeout_ms);
  memcpy(&state->inflight_commands[index].timeout, &timeout,
         sizeof(struct timeval));

  // set the inbound flag
  state->inflight_commands[index].inbound = inbound;

  // copy the command data to the inflight command
  memcpy(&state->inflight_commands[index].command, command,
         sizeof(atdecc_command_u));

  // set retried to false and increment the number of inflight commands
  state->inflight_commands[index].retried = false;
  state->num_inflight_commands++;
  return index;
}

/* find an inflight command by the sequence ID */
int avb_find_inflight_command(avb_state_s *state, uint16_t seq_id,
                              bool inbound) {
  for (int i = 0; i < state->num_inflight_commands; i++) {
    if (state->inflight_commands[i].command.header.subtype ==
        avtp_subtype_acmp) {
      if (state->inflight_commands[i].acmp_seq_id == seq_id &&
          state->inflight_commands[i].inbound == inbound) {
        return i;
      }
    } else {
      if (state->inflight_commands[i].aecp_seq_id == seq_id &&
          state->inflight_commands[i].inbound == inbound) {
        return i;
      }
    }
  }
  return NOT_FOUND;
}

/* find an inflight commands list by the matching command data */
int avb_find_inflight_command_by_data(avb_state_s *state,
                                      atdecc_command_u *data, bool inbound) {

  for (int i = 0; i < state->num_inflight_commands; i++) {
    if (state->inflight_commands[i].inbound == inbound &&
        state->inflight_commands[i].command.header.msg_type + 1 ==
            data->header.msg_type) {
      if (data->header.subtype == avtp_subtype_acmp) {
        if (memcmp(state->inflight_commands[i].command.acmp.talker_uid,
                   data->acmp.talker_uid, 2) == 0 &&
            memcmp(state->inflight_commands[i].command.acmp.listener_uid,
                   data->acmp.listener_uid, 2) == 0 &&
            memcmp(state->inflight_commands[i].command.acmp.talker_entity_id,
                   data->acmp.talker_entity_id, UNIQUE_ID_LEN) == 0 &&
            memcmp(state->inflight_commands[i].command.acmp.listener_entity_id,
                   data->acmp.listener_entity_id, UNIQUE_ID_LEN) == 0 &&
            memcmp(
                state->inflight_commands[i].command.acmp.controller_entity_id,
                data->acmp.controller_entity_id, UNIQUE_ID_LEN) == 0) {
          return i;
        }
      } else {
        if (memcmp(state->inflight_commands[i]
                       .command.aecp.common.target_entity_id,
                   data->aecp.common.target_entity_id, UNIQUE_ID_LEN) == 0 &&
            memcmp(state->inflight_commands[i]
                       .command.aecp.common.controller_entity_id,
                   data->aecp.common.controller_entity_id,
                   UNIQUE_ID_LEN) == 0 &&
            state->inflight_commands[i].command.aecp.aem.command_type ==
                data->aecp.aem.command_type) {
          return i;
        }
      }
    }
  }
  return NOT_FOUND;
}

/* remove an inflight command from the inflight commands list */
// shift any elements after the index to the left
void avb_remove_inflight_command(avb_state_s *state, uint16_t seq_id,
                                 bool inbound) {
  int index = avb_find_inflight_command(state, seq_id, inbound);
  if (index == NOT_FOUND) {
    avberr("Cannot remove: Inflight command with seq ID %d not found.", seq_id);
    return;
  }
  for (int i = index; i < state->num_inflight_commands - 1; i++) {
    state->inflight_commands[i] = state->inflight_commands[i + 1];
  }
  state->num_inflight_commands--;
}

/* Connect a listener to a stream (setup stream as connected, send SRP, send
 * ACMP connect/probe tx as needed)*/
acmp_status_t avb_connect_listener(avb_state_s *state,
                                   acmp_message_s *response) {
  acmp_status_t status = acmp_status_success;
  uint16_t index = octets_to_uint(response->listener_uid, 2);
  avb_listener_stream_s *stream = &state->input_streams[index];

  /* A success response carrying an all-zero stream_id is invalid (a
   * talker mid-teardown or reconfiguring can produce one). Accepting
   * it would mark the stream connected with no identity, and the
   * periodic MSRP loop would then declare a Listener attribute for
   * stream 0x0 — bridges may discard the whole MRPDU carrying it,
   * which silently kills every other declaration in the same PDU. */
  static const uint8_t zero_sid[UNIQUE_ID_LEN] = {0};
  if (memcmp(response->stream_id, zero_sid, UNIQUE_ID_LEN) == 0) {
    avbwarn("ACMP: connect response with zero stream_id — refusing");
    return acmp_status_talker_misbehaving;
  }

  // Copy identity + stream parameters from the talker's response.
  // Works for both plain 1722.1 CONNECT_TX_RESPONSE and Milan
  // PROBE_TX_RESPONSE (same wire format).
  memcpy(stream->talker_id, response->talker_entity_id, UNIQUE_ID_LEN);
  memcpy(stream->talker_uid, response->talker_uid, 2);
  memcpy(stream->controller_id, response->controller_entity_id, UNIQUE_ID_LEN);
  /* A response under another stream ID (the talker moved its stream, or a
   * provisional guess was wrong) replaces the binding. The Listener
   * declared for the old ID would otherwise answer every LeaveAll with a
   * Join for as long as this endpoint runs. */
  if (memcmp(stream->stream_id, zero_sid, UNIQUE_ID_LEN) != 0 &&
      memcmp(stream->stream_id, response->stream_id, UNIQUE_ID_LEN) != 0)
    mrp_withdraw_listener(state, 0, &stream->stream_id);
  memcpy(stream->stream_id, response->stream_id, UNIQUE_ID_LEN);
  memcpy(stream->stream_dest_addr, response->stream_dest_addr, ETH_ADDR_LEN);

  // Class from ACMP flags per IEEE 1722.1-2021 §8.2.1.16 Table 8-4:
  // CLASS_B is the 0x0001 flag. Milan talkers always set this to 0
  // (class is derived from stream_format instead), which is correct
  // since Milan uses Class A by default, so reading the bit works for
  // both.
  uint16_t flags = octets_to_uint(response->flags, 2);
  stream->stream_info_flags.class_b = (flags & 0x0001) ? 1 : 0;

  /* Some talkers send stream_vlan_id=0 meaning "use configured default".
   * Milan §5.5.3.6.16 requires a non-zero vlan_id whenever the listener
   * is connected — Hive flags a zero here as a fatal enumeration error
   * on the next GET_RX_STATE. Fall back to the configured VID for the
   * stream's class in that case. */
  if (octets_to_uint(response->stream_vlan_id, 2) == 0) {
    uint16_t mapping_index = stream->stream_info_flags.class_b ? 1 : 0;
    memcpy(stream->vlan_id, state->msrp_mappings[mapping_index].vlan_id, 2);
  } else {
    memcpy(stream->vlan_id, response->stream_vlan_id, 2);
  }

  // Setting as connected will cause the stream-in handler to start
  stream->connected = true;
  stream->provisional = false; /* authoritative parameters in place */
  /* A connection made on a failover to Wi-Fi is not the one to keep. */
  if (!avb_net_failover_wifi())
    avb_persist_note_stream_id(state, index);

  /* SM-driven listener declaration. Initial decl_event is decided by
   * the current talker state — at the moment of CONNECT_TX_RESPONSE
   * we usually haven't heard the talker's MSRP ADVERTISE yet, so this
   * will declare AskingFailed; the periodic re-declare flips to Ready
   * once the talker_advertised flag is set by the MRP RX callback. */
  mrp_declare_listener(state, 0, &state->input_streams[index].stream_id,
                       avb_listener_decl_event(state, index));

  return status;
}

/* Disconnect a listener from a stream (stop stream-in, reset stream state, send
 * SRP leave) */
acmp_status_t avb_disconnect_listener(avb_state_s *state,
                                      acmp_message_s *response) {
  acmp_status_t status = acmp_status_success;
  uint16_t index = octets_to_uint(response->listener_uid, 2);

  // Stop stream-in handler if active
  avb_stop_stream_in(state, index);

  // Reset connection state but preserve fields needed after clearing state
  avtp_stream_format_s saved_format = state->input_streams[index].stream_format;
  uint8_t saved_vlan[2];
  unique_id_t saved_stream_id;
  memcpy(saved_vlan, state->input_streams[index].vlan_id, 2);
  memcpy(saved_stream_id, state->input_streams[index].stream_id, UNIQUE_ID_LEN);
  memset(&state->input_streams[index], 0, sizeof(avb_listener_stream_s));
  memcpy(&state->input_streams[index].stream_format, &saved_format,
         sizeof(avtp_stream_format_s));
  memcpy(state->input_streams[index].vlan_id, saved_vlan, 2);

  // withdraw the SRP listener via the MRP state machine; the Applicant
  // moves to LA and emits sL at the next JoinTimer fire.
  mrp_withdraw_listener(state, 0, &saved_stream_id);

  return status;
}

/* Issue a fast-connect CONNECT_TX_COMMAND (Milan PROBE_TX_COMMAND) for
 * one listener stream that has a saved talker binding but is not yet
 * connected. Called periodically from the main loop — per Milan
 * §5.5.3.6.17 / TMR_RETRY the listener retries on a 4 s cadence while
 * waiting for the talker to reappear on the network.
 *
 * Returns true if a command was sent, false otherwise (no binding,
 * already connected, talker not yet in ADP discovery table, or
 * attempt too recent). */
static bool avb_fast_connect_listener(avb_state_s *state, uint16_t index) {
  avb_listener_stream_s *stream = &state->input_streams[index];

  /* Gate: must have a saved binding and not already be connected/probing.
   * Provisional (superfast) streams still probe — the early stream-in
   * is a guess that only the ACMP response can confirm. */
  unique_id_t zero_id = {0};
  if (memcmp(stream->talker_id, zero_id, UNIQUE_ID_LEN) == 0)
    return false;
  if ((stream->connected && !stream->provisional) ||
      stream->pending_connection)
    return false;
  if (stream->failover_parked && avb_net_failover_wifi())
    return false;

  /* Milan requires the talker to be ADP-discovered before probing. */
  int talker_idx =
      avb_find_entity_by_id(state, &stream->talker_id, avb_entity_type_talker);
  if (talker_idx == NOT_FOUND)
    return false;

  /* Build CONNECT_TX_COMMAND — same shape as BIND_STREAM's probe. */
  acmp_message_s cmd = {0};
  cmd.header.subtype = avtp_subtype_acmp;
  cmd.header.msg_type = acmp_msg_type_connect_tx_command;
  memcpy(cmd.talker_entity_id, stream->talker_id, UNIQUE_ID_LEN);
  memcpy(cmd.talker_uid, stream->talker_uid, 2);
  memcpy(cmd.listener_entity_id, state->own_entity.summary.entity_id,
         UNIQUE_ID_LEN);
  int_to_octets(&index, cmd.listener_uid, 2);
  memcpy(cmd.controller_entity_id, stream->controller_id, UNIQUE_ID_LEN);
  /* Carry the persisted stream class: without it every journaled
   * rebind after a reboot silently reverted a Class B connection to
   * Class A (the talker stamps the class from these flags on first
   * connection). A station asks for Class B even after a talker answered
   * Class A once. CLASS_B is the 0x0001 ACMP flag. */
  uint16_t rebind_flags = listener_connect_flags(
      state, stream->stream_info_flags.class_b ? 0x0001u : 0u);
  int_to_octets(&rebind_flags, cmd.flags, 2);

  if (avb_send_acmp_command(state, acmp_msg_type_connect_tx_command, &cmd,
                            false, true) < 0) {
    return false;
  }

  stream->pending_connection = true;
  avbinfo("ACMP: fast-connect probe for stream_input %d", index);
  return true;
}

/* Periodically attempt fast-connect for any listener stream with a
 * saved binding that isn't currently connected. Throttled per-stream
 * by AVB_FAST_CONNECT_RETRY_MSEC. Called from avb_periodic_send. */
/* A talker just entered the discovery table: schedule each sink bound to
 * it that still needs confirming to probe within a random 0-1 s
 * (TMR_DELAY), so not every listener of a returning talker probes at
 * once. */
void avb_fast_connect_talker_discovered(avb_state_s *state,
                                        unique_id_t *talker_id) {
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);
  for (uint16_t i = 0; i < state->num_input_streams; i++) {
    avb_listener_stream_s *stream = &state->input_streams[i];
    if ((stream->connected && !stream->provisional) ||
        stream->pending_connection ||
        memcmp(stream->talker_id, talker_id, UNIQUE_ID_LEN) != 0)
      continue;
    uint32_t delay_ms = esp_random() % 1000;
    struct timespec due = now;
    due.tv_sec += delay_ms / 1000;
    due.tv_nsec += (long)(delay_ms % 1000) * 1000000L;
    if (due.tv_nsec >= 1000000000L) {
      due.tv_sec++;
      due.tv_nsec -= 1000000000L;
    }
    stream->fast_connect_due = due;
    avbinfo("ACMP: bound talker discovered, stream_input %u probes in %u ms",
            i, (unsigned)delay_ms);
  }
}

/* Failover moved port 0 between Ethernet and Wi-Fi: every bound input
 * stops and probes again at once over the new path (Class B on Wi-Fi,
 * its own class again on wired). Bindings are kept. AVB task. */
void avb_failover_restart_listeners(avb_state_s *state) {
  bool wifi = avb_net_failover_wifi();
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);
  unique_id_t zero_id = {0};
  for (uint16_t i = 0; i < state->num_input_streams; i++) {
    avb_listener_stream_s *stream = &state->input_streams[i];
    if (memcmp(stream->talker_id, zero_id, UNIQUE_ID_LEN) == 0)
      continue;
    if (stream->connected || stream->provisional) {
      avb_stop_stream_in(state, i);
      mrp_withdraw_listener(state, 0, &stream->stream_id);
    }
    if (wifi && !stream->failover_wired_class_saved) {
      stream->failover_wired_class_b = stream->stream_info_flags.class_b;
      stream->failover_wired_class_saved = true;
    } else if (!wifi && stream->failover_wired_class_saved) {
      stream->stream_info_flags.class_b = stream->failover_wired_class_b;
      stream->failover_wired_class_saved = false;
    }
    stream->failover_parked = false;
    stream->connected = false;
    stream->provisional = false;
    stream->pending_connection = false;
    stream->fast_connect_due = now;
    avbinfo("Failover: stream_input %u probes again over %s", i,
            wifi ? "Wi-Fi" : "Ethernet");
  }
}

/* A fail-back handover may last this long before the stream moves to
 * Ethernet without a listener ready there. One took 1.8 s on the bench,
 * most of it the switch moving the reservation. */
#define AVB_FAILOVER_HANDOVER_US (5 * 1000 * 1000LL)

/* Before failover returns to wired: withdraw every declaration made over
 * the station and send the Lv at once, while port 0 still runs over
 * Wi-Fi, so the access point drops them now. Kept, they aged out there
 * only 15 to 37 s later, and until then the wired network routed the
 * streams' listeners to the access point's port. A Class B stream that
 * goes out through the station is withdrawn too but handed over: it keeps
 * going until a listener is ready over Ethernet
 * (avb_failover_finish_handover): the gap left is the switch moving
 * the reservation, 0.4 s. Stopped here, it was silent 1.6 to 1.75 s
 * while the switch reserved it again on the wired side; still declared
 * over Wi-Fi, it never moved to Ethernet at all, as the switch takes no
 * second port's declaration of a stream while one port's stands. AVB
 * task. */
void avb_failover_leave_wifi(avb_state_s *state) {
  unsigned handed_over = 0;
  for (uint16_t i = 0; i < state->num_output_streams; i++) {
    avb_talker_stream_s *stream = &state->output_streams[i];
    if (stream->failover_parked)
      continue;
    if (stream->streaming && stream->stream_info_flags.class_b &&
        !avb_output_is_video(state, i)) {
      stream->failover_handover = true;
      stream->failover_handover_deadline_us =
          esp_timer_get_time() + AVB_FAILOVER_HANDOVER_US;
      handed_over++;
    }
    mrp_withdraw_talker(state, 0, &stream->stream_id);
  }
  for (uint16_t i = 0; i < state->num_input_streams; i++) {
    avb_listener_stream_s *stream = &state->input_streams[i];
    if (stream->connected || stream->provisional)
      mrp_withdraw_listener(state, 0, &stream->stream_id);
  }
  mrp_tx_flush_port(state, 0);
  avbinfo("Failover: declarations withdrawn over Wi-Fi before Ethernet, "
          "%u stream(s) handed over",
          handed_over);
}

void avb_failover_finish_handover(avb_state_s *state, uint16_t index,
                                  bool listener_ready) {
  avb_talker_stream_s *stream = &state->output_streams[index];
  if (!stream->failover_handover)
    return;
  stream->failover_handover = false;
  if (stream->streaming)
    avb_stop_stream_out(state, index);
  /* The station's declaration was withdrawn at fail-back; its Leave
   * goes again now, twice, in case Wi-Fi lost it. Kept registered at the
   * access point, it would hold the reservation on that port until it
   * aged out there. */
  avb_net_failover_tx_station(true);
  bool withdrawn = mrp_tx_talker_leave_now(state, 0, &stream->stream_id);
  if (withdrawn)
    mrp_tx_talker_leave_now(state, 0, &stream->stream_id);
  avb_net_failover_tx_station(false);
  /* Its addresses go back to the multicast ones before it starts. */
  avb_lite_update_stream_tx_addrs(state);
  if (listener_ready)
    avb_start_stream_out(state, index);
  avbinfo("Failover: stream_output %u moved to Ethernet %s; %s over Wi-Fi",
          index,
          listener_ready ? "with a listener ready there"
                         : "at the deadline, to start on a listener",
          withdrawn ? "withdrawn" : "nothing declared");
}

void avb_failover_check_handovers(avb_state_s *state) {
  int64_t now = esp_timer_get_time();
  for (uint16_t i = 0; i < state->num_output_streams; i++) {
    avb_talker_stream_s *stream = &state->output_streams[i];
    if (stream->failover_handover &&
        now >= stream->failover_handover_deadline_us)
      avb_failover_finish_handover(state, i, false);
  }
}

/* On Wi-Fi a stream's class can change after the failover, by a format
 * change: a Class A one is withdrawn and parked, and a parked one that is
 * Class B now is offered over the station. Reformatted while parked, a
 * stream stayed parked until wired. AVB task. */
void avb_failover_recheck_talker(avb_state_s *state, uint16_t index) {
  if (avb_net_failover_change_pending())
    return; /* the failover restart decides first */
  avb_talker_stream_s *stream = &state->output_streams[index];
  /* The video stream, Class B but far above what Wi-Fi carries, is
   * parked like a Class A one. */
  bool park = !stream->stream_info_flags.class_b ||
              avb_output_is_video(state, index);
  if (park == stream->failover_parked)
    return;
  if (park) {
    if (stream->streaming)
      avb_stop_stream_out(state, index);
    mrp_withdraw_talker(state, 0, &stream->stream_id);
    avbwarn("Failover: stream_output %u is %s now; withdrawn until wired",
            index, avb_output_is_video(state, index) ? "video" : "Class A");
  } else {
    stream->last_declared = (struct timespec){0};
    avbinfo("Failover: stream_output %u is Class B now; declared over Wi-Fi",
            index);
  }
  stream->failover_parked = park;
}

/* Failover moved port 0: every output stops; on Wi-Fi a Class A one is
 * withdrawn and stays down (parked) until wired, a Class B one is
 * declared again over the station and starts on the next Listener Ready.
 * Back on wired all are declared again; a handed-over one keeps going
 * through the station meanwhile. AVB task. */
void avb_failover_restart_talkers(avb_state_s *state) {
  bool wifi = avb_net_failover_wifi();
  for (uint16_t i = 0; i < state->num_output_streams; i++) {
    avb_talker_stream_s *stream = &state->output_streams[i];
    if (!wifi && stream->failover_handover) {
      /* Declared afresh, it goes out over Ethernet with New at once; the
       * switch moves the reservation there once the station's Leave
       * reaches it, the station carrying the stream until then. */
      mrp_talker_drop(0, &stream->stream_id);
      stream->failover_handover_deadline_us =
          esp_timer_get_time() + AVB_FAILOVER_HANDOVER_US;
      stream->last_declared = (struct timespec){0};
      avbinfo("Failover: stream_output %u declared over Ethernet, still sent "
              "through the station until a listener is ready there",
              i);
      continue;
    }
    stream->failover_handover = false; /* failed over again meanwhile */
    if (stream->streaming)
      avb_stop_stream_out(state, i);
    bool video = avb_output_is_video(state, i);
    bool park = wifi && (!stream->stream_info_flags.class_b || video);
    if (park && !stream->failover_parked) {
      mrp_withdraw_talker(state, 0, &stream->stream_id);
      avbwarn("Failover: stream_output %u is %s; withdrawn until wired", i,
              video ? "video" : "Class A");
    }
    stream->failover_parked = park;
    stream->last_declared = (struct timespec){0}; /* declare at once */
    if (!park)
      avbinfo("Failover: stream_output %u declared again over %s", i,
              wifi ? "Wi-Fi" : "Ethernet");
  }
}

void avb_periodic_fast_connect(avb_state_s *state) {
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);

  for (uint16_t i = 0; i < state->num_input_streams; i++) {
    avb_listener_stream_s *stream = &state->input_streams[i];

    /* Cheap early-out: no saved binding or already connected. A
     * provisional (superfast) stream-in doesn't count as connected —
     * keep probing until an authoritative ACMP response lands. */
    if ((stream->connected && !stream->provisional) ||
        stream->pending_connection)
      continue;
    unique_id_t zero_id = {0};
    if (memcmp(stream->talker_id, zero_id, UNIQUE_ID_LEN) == 0)
      continue;

    /* A probe due after the talker's discovery goes at its time;
     * otherwise retries are throttled. A zero-initialized timestamp on
     * boot means the first attempt fires immediately. */
    bool due = stream->fast_connect_due.tv_sec != 0 &&
               (now.tv_sec > stream->fast_connect_due.tv_sec ||
                (now.tv_sec == stream->fast_connect_due.tv_sec &&
                 now.tv_nsec >= stream->fast_connect_due.tv_nsec));
    struct timespec delta;
    timespecsub(&now, &stream->last_fast_connect_attempt, &delta);
    if (!due && stream->last_fast_connect_attempt.tv_sec != 0 &&
        timespec_to_ms(&delta) < AVB_FAST_CONNECT_RETRY_MSEC)
      continue;

    stream->last_fast_connect_attempt = now;
    stream->fast_connect_due = (struct timespec){0};
    avb_fast_connect_listener(state, i);
  }
}

static acmp_msg_type_t
acmp_rx_response_for_tx_command(acmp_msg_type_t msg_type) {
  switch (msg_type) {
  case acmp_msg_type_connect_tx_command:
    return acmp_msg_type_connect_rx_response;
  case acmp_msg_type_disconnect_tx_command:
    return acmp_msg_type_disconnect_rx_response;
  default:
    return 0xff;
  }
}

void avb_process_inflight_timeouts(avb_state_s *state) {
  struct timeval now;
  gettimeofday(&now, NULL);

  for (int i = 0; i < state->num_inflight_commands;) {
    atdecc_inflight_command_s *inflight = &state->inflight_commands[i];
    if (compare_timeval(now, inflight->timeout) < 0) {
      i++;
      continue;
    }

    uint8_t subtype = inflight->command.header.subtype;
    uint8_t msg_type = inflight->command.header.msg_type;
    bool inbound = inflight->inbound;
    uint16_t seq_id = subtype == avtp_subtype_acmp ? inflight->acmp_seq_id
                                                   : inflight->aecp_seq_id;

    avbwarn("Inflight %s command timed out: subtype=0x%02x msg_type=0x%02x "
            "seq=%u inbound=%d",
            subtype == avtp_subtype_acmp ? "ACMP" : "AECP", subtype, msg_type,
            seq_id, inbound);

    if (subtype == avtp_subtype_acmp && !inbound) {
      if (msg_type == acmp_msg_type_connect_tx_command) {
        uint16_t listener_uid =
            octets_to_uint(inflight->command.acmp.listener_uid, 2);
        if (listener_uid < state->num_input_streams) {
          state->input_streams[listener_uid].pending_connection = false;
          avbwarn("Cleared pending connection for listener_uid=%u after "
                  "CONNECT_TX timeout",
                  listener_uid);
        }
      }

      acmp_msg_type_t rx_response_type =
          acmp_rx_response_for_tx_command(msg_type);
      if (rx_response_type != 0xff) {
        /* We forwarded a CONNECT_TX/DISCONNECT_TX to the talker on behalf of a
         * controller's CONNECT_RX/DISCONNECT_RX. If the talker does not respond
         * inside its shorter TX timeout, answer the controller with
         * LISTENER_TALKER_TIMEOUT before the controller's RX timeout expires.
         */
        acmp_message_s response = {0};
        memcpy(&response, &inflight->command.acmp, sizeof(response));
        response.header.msg_type = rx_response_type;

        int inbound_idx = avb_find_inflight_command_by_data(
            state, (atdecc_command_u *)&response, true);
        if (inbound_idx != NOT_FOUND) {
          uint16_t inbound_seq =
              state->inflight_commands[inbound_idx].acmp_seq_id;
          int_to_octets(&inbound_seq, &response.seq_id, 2);
          avb_send_acmp_response(state, rx_response_type, &response,
                                 acmp_status_listener_talker_timeout);
          avb_remove_inflight_command(state, inbound_seq, true);
        } else {
          avbwarn("Timed-out %s had no matching inbound RX command",
                  get_acmp_message_type_name(msg_type));
        }
      }
    }

    /* Remove the expired command. Restart at the same index because removal
     * compacts the array. */
    avb_remove_inflight_command(state, seq_id, inbound);
  }
}

/* Get the timeout for an ACMP message type */
int avb_get_acmp_timeout_ms(acmp_msg_type_t msg_type) {
  switch (msg_type) {
  case acmp_msg_type_connect_tx_command:
    return acmp_timeout_connect_tx;
  case acmp_msg_type_disconnect_tx_command:
    return acmp_timeout_disconnect_tx;
  case acmp_msg_type_get_tx_state_command:
    return acmp_timeout_get_tx_state;
  case acmp_msg_type_connect_rx_command:
    return acmp_timeout_connect_rx;
  case acmp_msg_type_disconnect_rx_command:
    return acmp_timeout_disconnect_rx;
  case acmp_msg_type_get_rx_state_command:
    return acmp_timeout_get_rx_state;
  case acmp_msg_type_get_tx_connection_command:
    return acmp_timeout_get_tx_connection;
  default:
    return 250;
  }
}
