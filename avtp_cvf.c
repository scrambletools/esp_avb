/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component
 *
 * Compressed video talker (CONFIG_ESP_AVB_VIDEO): IEEE 1722-2016
 * Compressed Video Format streams on output stream AVB_VIDEO_OUTPUT_INDEX,
 * MJPEG (RFC 2435, 1722-2016 8.4) or H.264 (RFC 6184, 1722-2016 8.5).
 *
 * esp_avb_video_push, in the encoder's task, checks each frame (a JPEG,
 * whose quantization tables it keeps, or an H.264 Annex B access unit,
 * whose NAL units it finds) and copies its scan or NAL units into a PSRAM
 * ring, with the frame's presentation time in gPTP. A TX task on core 1,
 * woken by a
 * GPTimer alarm, packetizes the frame at the head of the ring and sends
 * its packets spread across the frame period, never closer together
 * than the TSpec allows (MaxIntervalFrames in any class interval, 250
 * us, or 125 us in Class A). A frame whose last packet cannot go at
 * least CVF_LATE_GUARD_US before its presentation time less the max
 * transit time is dropped whole.
 *
 * The listener assembles an MJPEG frame from the RFC 2435 headers: the
 * main header in every packet, the quantization tables (Q 255) in each
 * frame's first one, the fragment offset counting scan octets. An H.264
 * access unit goes as RFC 6184 single NAL unit packets and FU-A
 * fragments (no STAP-A), each after a 4-octet h264_timestamp left
 * invalid (ptv 0). Either way M marks a frame's last packet, every packet
 * of a frame carries its presentation time in avtp_timestamp, and the
 * last one sets tv (1722-2016 8.4.2.2). A frame dropped while streaming
 * (late, queue full, refused) skips one sequence_num, so the listener
 * sees it missing, and asks the source for a key frame.
 */

#include "avb.h"
#include "driver/gptimer.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include <stdatomic.h>

/* Ethernet header with the VLAN tag, then the CVF AVTPDU header (IEEE
 * 1722-2016 Figure 38) and the RFC 2435 headers. */
#define CVF_ETH_HDR_LEN 18
#define CVF_HDR_LEN 24
#define CVF_RFC2435_HDR_LEN 8
#define CVF_QTABLE_HDR_LEN 4
#define CVF_QTABLES_LEN 128 /* two 8-bit tables in zigzag order */
#define CVF_RFC2435_Q_DYNAMIC 255
/* H.264: the h264_timestamp field, then RFC 6184 payloads. */
#define CVF_H264_TS_LEN 4
#define CVF_FU_A_HDR_LEN 2
#define CVF_NAL_TYPE_FU_A 28
#define CVF_H264_MAX_NALS 16
#define CVF_PACKET_MAX_LEN (CVF_ETH_HDR_LEN + AVTP_CVF_MAX_FRAME_SIZE)
#define CVF_HEADER_TEMPLATE_LEN (CVF_ETH_HDR_LEN + CVF_HDR_LEN)

/* Byte 1: sv, version 0, mr (bit 3), tv. Byte 22: ptv (bit 5, H.264
 * only, left 0), M (bit 4). */
#define CVF_SV 0x80
#define CVF_MR 0x08
#define CVF_TV 0x01
#define CVF_M 0x10

/* Packets at least one class interval / MaxIntervalFrames + 1 us
 * apart: no class interval ever holds more than MaxIntervalFrames of
 * them. */
#define CVF_CLASS_INTERVAL_US AVTP_CVF_CLASS_INTERVAL_US
/* A frame's packets spread over this share of the frame interval. */
#define CVF_SPREAD_PERCENT 90
/* A frame is sent only if its planned last packet leaves this long
 * before its deadline: the plan assumes the TSpec's least gap from the
 * first packet, and copy waits or preemption can stretch the send. */
#define CVF_LATE_GUARD_US 2000
/* The timer wakes the task this early, and it spins the rest; waits up
 * to CVF_SPIN_MAX_US are spun whole. */
#define CVF_WAKE_LEAD_US 15
#define CVF_SPIN_MAX_US 30
/* Fallback wakes, should the alarm not come. */
#define CVF_PACKET_WAIT_MS 20
/* The push copies a frame's scan in after publishing it, a small first
 * chunk so the first packet can go at once, then larger ones; the TX
 * task waits (woken per chunk, or after this many ticks) for a packet
 * whose octets are not in yet. */
#define CVF_COPY_FIRST_CHUNK 2048
#define CVF_COPY_CHUNK 16384
#define CVF_COPY_WAIT_TICKS 1
#define CVF_IDLE_WAIT_MS 100
/* A ptpd_now() read bracketed by esp_timer reads wider than this is
 * retried, up to CVF_BRACKET_TRIES reads. */
#define CVF_BRACKET_MAX_US 20
#define CVF_BRACKET_TRIES 4
/* A JPEG's EOI is looked for this far back from its end. */
#define CVF_EOI_SEARCH_LEN 64
/* Refusals of an audio start while video streams, logged this seldom. */
#define CVF_REFUSAL_LOG_US (10 * 1000000LL)

/* A ring record marking the end of the used space: the next record is at
 * the start of the ring. */
#define CVF_RING_WRAP 0xFFFFFFFFu
#define CVF_RING_ALIGN 8

/* One stage's times over a diagnostic window (VIDEO-STAGES), in us;
 * written by one task, read and cleared by the diagnostic. */
typedef struct {
  uint32_t count;
  int32_t min_us, max_us;
  int64_t sum_us;
} cvf_stage_s;

static void cvf_stage_add(volatile cvf_stage_s *stage, int64_t us) {
  int32_t value = us > INT32_MAX ? INT32_MAX
                  : us < INT32_MIN ? INT32_MIN
                                   : (int32_t)us;
  if (stage->count == 0 || value < stage->min_us)
    stage->min_us = value;
  if (stage->count == 0 || value > stage->max_us)
    stage->max_us = value;
  stage->sum_us += value;
  stage->count++;
}

/* One H.264 NAL unit of a queued access unit: where it starts after the
 * record, and its length with its header byte. */
typedef struct {
  uint32_t offset;
  uint32_t len;
} cvf_nal_s;

/* One queued frame in the ring; its scan (MJPEG) or NAL units (H.264)
 * follow. */
typedef struct {
  uint32_t record_len;      /* this record, aligned; or CVF_RING_WRAP */
  uint32_t scan_len;        /* octets after the record */
  uint64_t presentation_ns; /* gPTP */
  int64_t deadline_us;      /* esp_timer: the last packet goes by then */
  int64_t capture_us;       /* esp_timer: the source's capture time */
  int64_t pushed_us;        /* esp_timer: published, header ready */
  _Atomic uint32_t copied;  /* scan octets copied in so far */
  uint32_t jpeg_len;
  uint8_t type;             /* RFC 2435 type */
  uint8_t width;            /* width / 8 */
  uint8_t height;           /* height / 8 */
  uint8_t codec;            /* esp_avb_video_codec_t */
  uint8_t qtables[CVF_QTABLES_LEN];
  uint16_t nal_count; /* H.264 */
  cvf_nal_s nals[CVF_H264_MAX_NALS];
} cvf_frame_s;

/* Where the TX task is in the frame it sends: scan octets sent (MJPEG),
 * or the NAL unit and the octets of it sent after its header (H.264). */
typedef struct {
  uint32_t scan_sent;
  uint16_t nal;
  uint32_t nal_pos;
} cvf_cursor_s;

/* What one start of the stream sends with, from the AVB task. */
typedef struct {
  esp_eth_handle_t eth_handle;
  uint16_t stream_index;
  uint16_t max_frame_size;
  uint16_t min_gap_us;
  eth_addr_t multicast_da;
  uint8_t header[CVF_HEADER_TEMPLATE_LEN];
} cvf_session_s;

/* An H.264 access unit: its NAL units, from the first one on. */
typedef struct {
  uint32_t data_offset; /* the first NAL unit, after its start code */
  uint32_t data_len;
  uint16_t nal_count;
  cvf_nal_s nals[CVF_H264_MAX_NALS]; /* offsets from data_offset */
} cvf_h264_s;

/* A JPEG as RFC 2435 carries it. */
typedef struct {
  uint32_t scan_offset;
  uint32_t scan_len;
  uint8_t type;
  uint8_t qtables[CVF_QTABLES_LEN];
} cvf_jpeg_s;

typedef struct {
  bool registered;
  esp_avb_video_source_t source;
  volatile esp_avb_video_codec_t codec;
  /* The source's modes and the one it runs in (written by the AVB task
   * while the stream is stopped). */
  esp_avb_video_mode_t modes[ESP_AVB_VIDEO_MAX_MODES];
  uint8_t mode_count;
  volatile uint8_t mode;
  /* MJPEG's format for each mode, then H.264's. */
  avtp_stream_format_s formats[ESP_AVB_VIDEO_MAX_MODES + 1];
  size_t format_count;

  /* Ring: the producer (esp_avb_video_push) owns write_pos, the TX task
   * read_pos. */
  uint8_t *ring;
  uint32_t ring_size;
  _Atomic uint32_t write_pos;
  _Atomic uint32_t read_pos;

  /* Stream state, from the AVB task. */
  avb_state_s *state;
  atomic_bool streaming;
  _Atomic uint32_t session_serial;
  _Atomic uint32_t max_transit_ns;
  cvf_session_s session;
  portMUX_TYPE session_lock;
  uint8_t media_restart; /* mr, toggled at each start */

  /* Producer: the measured frame interval, for the pacing. */
  int64_t last_capture_us;
  _Atomic uint32_t interval_us;
  bool reject_logged;
  bool dht_warned;

  /* TX task and its alarm. */
  TaskHandle_t volatile task;
  gptimer_handle_t timer;
  uint8_t sequence;
  uint8_t packet[CVF_PACKET_MAX_LEN];

  /* Counters, each written by one task. */
  volatile uint32_t starts, stops;                        /* AVB task */
  volatile uint32_t frames_pushed, dropped_full;          /* producer */
  volatile uint32_t dropped_bad, peak_frame_bytes;        /* producer */
  volatile uint32_t frames_sent, dropped_late;            /* TX task */
  volatile uint32_t dropped_stopped, packets_sent;        /* TX task */
  volatile uint32_t send_failures, wake_late_max_us;      /* TX task */
  volatile uint64_t bytes_sent;                           /* TX task */
  /* Stage times: capture to published, of it the push's parse and
   * header, then the scan copy after publishing (producer); published
   * to first packet, first to last packet, and the time left to the
   * presentation time at the last packet (TX task). */
  volatile cvf_stage_s stage_queued, stage_push, stage_copy;
  volatile cvf_stage_s stage_wait, stage_send, stage_margin;
  /* The TX task waits for a packet's octets; the push wakes it. */
  _Atomic bool tx_wants_data;
  /* Frames dropped while streaming, not yet shown: each one skips a
   * sequence_num, so a listener sees the frame is missing (an H.264
   * decoder must then wait for an IDR). */
  _Atomic uint32_t sequence_skips;
  volatile uint32_t copy_waits; /* TX task, per diagnostic window */
} cvf_ctx_s;

static cvf_ctx_s s_cvf = {.session_lock = portMUX_INITIALIZER_UNLOCKED};
/* gptimer_set_alarm_action() wants its config in internal RAM. */
static DRAM_ATTR gptimer_alarm_config_t s_cvf_alarm;

extern avb_state_s *s_state;

/* ===== Ring ===== */

static uint32_t cvf_align(uint32_t length) {
  return (length + CVF_RING_ALIGN - 1) & ~(uint32_t)(CVF_RING_ALIGN - 1);
}

/* Producer: where a record of need octets goes, false when the ring has
 * no room. Never fills the ring to read_pos, which would read as empty. */
static bool cvf_ring_reserve(cvf_ctx_s *ctx, uint32_t need, uint32_t *offset) {
  uint32_t write = atomic_load_explicit(&ctx->write_pos, memory_order_relaxed);
  uint32_t read = atomic_load_explicit(&ctx->read_pos, memory_order_acquire);
  if (write >= read) {
    uint32_t tail = ctx->ring_size - write;
    if (tail > need || (tail == need && read != 0)) {
      *offset = write;
      return true;
    }
    if (read > need) {
      /* Records are aligned, so the tail holds the marker. */
      ((cvf_frame_s *)(ctx->ring + write))->record_len = CVF_RING_WRAP;
      *offset = 0;
      return true;
    }
    return false;
  }
  if (read - write > need) {
    *offset = write;
    return true;
  }
  return false;
}

static void cvf_ring_publish(cvf_ctx_s *ctx, uint32_t offset, uint32_t need) {
  uint32_t next = offset + need;
  if (next >= ctx->ring_size)
    next = 0;
  atomic_store_explicit(&ctx->write_pos, next, memory_order_release);
}

/* TX task: the oldest queued frame, NULL for none. */
static cvf_frame_s *cvf_ring_head(cvf_ctx_s *ctx) {
  uint32_t write = atomic_load_explicit(&ctx->write_pos, memory_order_acquire);
  uint32_t read = atomic_load_explicit(&ctx->read_pos, memory_order_relaxed);
  if (read == write)
    return NULL;
  cvf_frame_s *frame = (cvf_frame_s *)(ctx->ring + read);
  if (frame->record_len == CVF_RING_WRAP) {
    atomic_store_explicit(&ctx->read_pos, 0, memory_order_release);
    if (write == 0)
      return NULL;
    frame = (cvf_frame_s *)ctx->ring;
  }
  return frame;
}

static uint32_t cvf_ring_after(const cvf_ctx_s *ctx, const cvf_frame_s *frame) {
  uint32_t next = (uint32_t)((const uint8_t *)frame - ctx->ring) +
                  frame->record_len;
  return next >= ctx->ring_size ? 0 : next;
}

static void cvf_ring_pop(cvf_ctx_s *ctx, const cvf_frame_s *frame) {
  atomic_store_explicit(&ctx->read_pos, cvf_ring_after(ctx, frame),
                        memory_order_release);
}

/* Another frame waits behind this one. */
static bool cvf_ring_has_next(cvf_ctx_s *ctx, const cvf_frame_s *frame) {
  return cvf_ring_after(ctx, frame) !=
         atomic_load_explicit(&ctx->write_pos, memory_order_acquire);
}

/* TX task, while stopped: drop everything queued. */
static void cvf_ring_discard(cvf_ctx_s *ctx) {
  cvf_frame_s *frame;
  while ((frame = cvf_ring_head(ctx)) != NULL) {
    ctx->dropped_stopped++;
    cvf_ring_pop(ctx, frame);
  }
}

/* ===== JPEG ===== */

/* Code-length counts of the ITU T.81 Annex K Huffman tables, which RFC
 * 2435 types 0 and 1 assume. */
static const uint8_t s_dht_standard_counts[4][16] = {
    {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0},    /* DC luma */
    {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0},    /* DC chroma */
    {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d}, /* AC luma */
    {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77}, /* AC chroma */
};

static uint16_t cvf_be16(const uint8_t *bytes) {
  return (uint16_t)((bytes[0] << 8) | bytes[1]);
}

/* Logs the first frame refused in each stream start. */
static bool cvf_frame_reject(cvf_ctx_s *ctx, const char *reason) {
  if (!ctx->reject_logged) {
    ctx->reject_logged = true;
    avbwarn("Video: frame refused, %s (logged once a start)", reason);
  }
  return false;
}

static bool cvf_jpeg_dqt(cvf_ctx_s *ctx, const uint8_t *body, uint32_t body_len,
                         cvf_jpeg_s *jpeg, uint32_t *tables_found) {
  uint32_t pos = 0;
  while (pos < body_len) {
    uint8_t precision = body[pos] >> 4;
    uint8_t table_id = body[pos] & 0x0F;
    if (precision != 0)
      return cvf_frame_reject(ctx, "16-bit quantization table");
    if (table_id > 1)
      return cvf_frame_reject(ctx, "quantization table id above 1");
    if (pos + 1 + 64 > body_len)
      return cvf_frame_reject(ctx, "short DQT");
    memcpy(jpeg->qtables + 64 * table_id, body + pos + 1, 64);
    *tables_found |= 1u << table_id;
    pos += 1 + 64;
  }
  return true;
}

static bool cvf_jpeg_sof0(cvf_ctx_s *ctx, const uint8_t *body, uint32_t body_len,
                          cvf_jpeg_s *jpeg) {
  if (body_len < 6 + 3 * 3 || body[0] != 8 || body[5] != 3)
    return cvf_frame_reject(ctx, "not 8-bit, three components");
  uint16_t height = cvf_be16(body + 1);
  uint16_t width = cvf_be16(body + 3);
  const uint8_t *luma = body + 6;
  if (luma[1] == 0x22)
    jpeg->type = 1; /* 4:2:0 */
  else if (luma[1] == 0x21)
    jpeg->type = 0; /* 4:2:2 */
  else
    return cvf_frame_reject(ctx, "luma sampling neither 2x2 nor 2x1");
  if (luma[2] != 0)
    return cvf_frame_reject(ctx, "luma not on quantization table 0");
  for (int i = 1; i < 3; i++) {
    const uint8_t *chroma = body + 6 + 3 * i;
    if (chroma[1] != 0x11 || chroma[2] != 1)
      return cvf_frame_reject(ctx, "chroma not 1x1 on quantization table 1");
  }
  const esp_avb_video_mode_t *mode = &ctx->modes[ctx->mode];
  if (width != mode->width || height != mode->height ||
      jpeg->type != ctx->source.mjpeg_type)
    return cvf_frame_reject(ctx, "size or sampling not the stream format's");
  return true;
}

/* Warns once when a Huffman table is not the standard one: RFC 2435
 * sends none, and the listener decodes with the standard tables. */
static void cvf_jpeg_dht(cvf_ctx_s *ctx, const uint8_t *body,
                         uint32_t body_len) {
  uint32_t pos = 0;
  while (pos + 17 <= body_len) {
    uint8_t table_class = body[pos] >> 4;
    uint8_t table_id = body[pos] & 0x0F;
    uint32_t value_count = 0;
    for (int i = 0; i < 16; i++)
      value_count += body[pos + 1 + i];
    int which = table_class * 2 + (table_id ? 1 : 0);
    bool standard = table_class < 2 && table_id < 2 &&
                    memcmp(body + pos + 1, s_dht_standard_counts[which], 16) == 0;
    if (!standard && !ctx->dht_warned) {
      ctx->dht_warned = true;
      avbwarn("Video: JPEG Huffman table class %u id %u is not the standard "
              "one; the listener will decode it wrong",
              table_class, table_id);
    }
    pos += 17 + value_count;
  }
}

/* The RFC 2435 view of a baseline JPEG: its two 8-bit quantization tables
 * and its scan, from the octet after the SOS segment up to its EOI. */
static bool cvf_jpeg_parse(cvf_ctx_s *ctx, const uint8_t *data, size_t length,
                           cvf_jpeg_s *jpeg) {
  if (length < 4 || data[0] != 0xFF || data[1] != 0xD8)
    return cvf_frame_reject(ctx, "no SOI");
  uint32_t tables_found = 0;
  bool sof_found = false;
  size_t pos = 2;
  for (;;) {
    if (pos + 4 > length)
      return cvf_frame_reject(ctx, "ends before its scan");
    if (data[pos] != 0xFF)
      return cvf_frame_reject(ctx, "marker expected");
    uint8_t marker = data[pos + 1];
    if (marker == 0xFF) {
      pos++; /* fill byte */
      continue;
    }
    uint32_t segment_len = cvf_be16(data + pos + 2);
    if (segment_len < 2 || pos + 2 + segment_len > length)
      return cvf_frame_reject(ctx, "segment runs past the end");
    const uint8_t *body = data + pos + 4;
    uint32_t body_len = segment_len - 2;
    if (marker == 0xDB) {
      if (!cvf_jpeg_dqt(ctx, body, body_len, jpeg, &tables_found))
        return false;
    } else if (marker == 0xC0) {
      if (!cvf_jpeg_sof0(ctx, body, body_len, jpeg))
        return false;
      sof_found = true;
    } else if (marker >= 0xC1 && marker <= 0xCF && marker != 0xC4 &&
               marker != 0xC8 && marker != 0xCC) {
      return cvf_frame_reject(ctx, "not baseline");
    } else if (marker == 0xC4) {
      cvf_jpeg_dht(ctx, body, body_len);
    } else if (marker == 0xDD) {
      if (body_len >= 2 && cvf_be16(body) != 0)
        return cvf_frame_reject(ctx, "restart markers (DRI)");
    } else if (marker == 0xDA) {
      /* Y on DC/AC tables 0, Cb and Cr on 1, as RFC 2435 decodes. */
      if (body_len < 1 + 3 * 2 || body[0] != 3 || body[2] != 0x00 ||
          body[4] != 0x11 || body[6] != 0x11)
        return cvf_frame_reject(ctx, "scan not three components on the "
                                    "standard Huffman tables");
      if (!sof_found || tables_found != 0x3)
        return cvf_frame_reject(ctx, "no SOF0 or quantization tables 0 and 1 "
                                    "before the scan");
      pos += 2 + segment_len;
      break;
    }
    pos += 2 + segment_len;
  }
  size_t end = length;
  while (end >= pos + 2 && length - end < CVF_EOI_SEARCH_LEN &&
         !(data[end - 2] == 0xFF && data[end - 1] == 0xD9))
    end--;
  if (end < pos + 2 || data[end - 2] != 0xFF || data[end - 1] != 0xD9)
    return cvf_frame_reject(ctx, "no EOI");
  jpeg->scan_offset = (uint32_t)pos;
  jpeg->scan_len = (uint32_t)(end - 2 - pos);
  return true;
}

/* ===== Time ===== */

/* gPTP time at esp_timer time esp_us, from one ptpd_now() read between
 * two esp_timer reads (the narrowest of a few). */
/* An Annex B access unit's NAL units: each start code (00 00 01, or 00 00
 * 00 01) begins one, and a NAL unit ends at the next start code, less any
 * zero octets before it. The first start code's octets are not kept. */
static bool cvf_h264_parse(cvf_ctx_s *ctx, const uint8_t *data, size_t length,
                           cvf_h264_s *au) {
  au->nal_count = 0;
  int64_t nal_start = -1;
  size_t i = 0;
  while (i + 2 < length) {
    if (data[i + 2] > 1) {
      i += 3; /* no start code can end in these three octets */
      continue;
    }
    if (data[i + 2] != 1 || data[i + 1] != 0 || data[i] != 0) {
      i++;
      continue;
    }
    /* A start code at i: it ends the NAL unit before it. */
    if (nal_start >= 0) {
      size_t end = i;
      while (end > (size_t)nal_start && data[end - 1] == 0)
        end--;
      if (end == (size_t)nal_start)
        return cvf_frame_reject(ctx, "empty H.264 NAL unit");
      if (au->nal_count == CVF_H264_MAX_NALS)
        return cvf_frame_reject(ctx, "too many NAL units in an access unit");
      au->nals[au->nal_count].offset = (uint32_t)nal_start;
      au->nals[au->nal_count].len = (uint32_t)(end - (size_t)nal_start);
      au->nal_count++;
    }
    nal_start = (int64_t)(i + 3);
    i += 3;
  }
  if (nal_start < 0)
    return cvf_frame_reject(ctx, "no H.264 start code");
  size_t end = length;
  while (end > (size_t)nal_start && data[end - 1] == 0)
    end--;
  if (end == (size_t)nal_start)
    return cvf_frame_reject(ctx, "empty H.264 NAL unit");
  if (au->nal_count == CVF_H264_MAX_NALS)
    return cvf_frame_reject(ctx, "too many NAL units in an access unit");
  au->nals[au->nal_count].offset = (uint32_t)nal_start;
  au->nals[au->nal_count].len = (uint32_t)(end - (size_t)nal_start);
  au->nal_count++;
  /* Offsets from the first NAL unit, the data copied. */
  au->data_offset = au->nals[0].offset;
  au->data_len = (uint32_t)(end - au->data_offset);
  for (uint16_t n = 0; n < au->nal_count; n++) {
    if (data[au->nals[n].offset] & 0x80)
      return cvf_frame_reject(ctx, "H.264 forbidden_zero_bit set");
    au->nals[n].offset -= au->data_offset;
  }
  return true;
}

static bool cvf_gptp_ns_at(int64_t esp_us, uint64_t *gptp_ns) {
  int64_t best_span_us = INT64_MAX;
  int64_t best_mid_us = 0;
  uint64_t best_ns = 0;
  for (int i = 0; i < CVF_BRACKET_TRIES; i++) {
    struct timespec now;
    int64_t before_us = esp_timer_get_time();
    if (ptpd_now(&now) != 0)
      return false;
    int64_t after_us = esp_timer_get_time();
    int64_t span_us = after_us - before_us;
    if (span_us < best_span_us) {
      best_span_us = span_us;
      best_mid_us = before_us + span_us / 2;
      best_ns = (uint64_t)now.tv_sec * 1000000000ULL + (uint64_t)now.tv_nsec;
    }
    if (span_us <= CVF_BRACKET_MAX_US)
      break;
  }
  *gptp_ns = best_ns - (uint64_t)((best_mid_us - esp_us) * 1000);
  return true;
}

/* The source's frame interval as its capture times show it, for the
 * pacing (a sensor mode runs off its nominal rate: 32.4 fps for "30"). */
static void cvf_note_capture(cvf_ctx_s *ctx, int64_t capture_us) {
  int64_t nominal_us = ctx->modes[ctx->mode].frame_interval_us;
  if (ctx->last_capture_us) {
    int64_t delta_us = capture_us - ctx->last_capture_us;
    if (delta_us >= nominal_us / 2 && delta_us <= nominal_us * 2) {
      int32_t interval_us = (int32_t)atomic_load(&ctx->interval_us);
      interval_us += ((int32_t)delta_us - interval_us) / 8;
      atomic_store(&ctx->interval_us, (uint32_t)interval_us);
    }
  }
  ctx->last_capture_us = capture_us;
}

/* ===== Push ===== */

static void cvf_tx_wake(cvf_ctx_s *ctx) {
  TaskHandle_t task = ctx->task;
  if (task)
    xTaskNotifyGive(task);
}

esp_err_t esp_avb_video_push(esp_avb_video_codec_t codec, const uint8_t *data,
                             size_t length, int64_t capture_us,
                             uint32_t flags) {
  (void)flags; /* key frames are the encoder's business */
  int64_t entry_us = esp_timer_get_time();
  cvf_ctx_s *ctx = &s_cvf;
  if (!ctx->registered)
    return ESP_ERR_INVALID_STATE;
  /* The frame interval is learned from every frame, streaming or not, so
   * esp_avb_video_frame_budget is right before a listener joins. */
  cvf_note_capture(ctx, capture_us);
  if (!atomic_load_explicit(&ctx->streaming, memory_order_acquire))
    return ESP_ERR_INVALID_STATE;
  ctx->frames_pushed++;
  if (length > ctx->peak_frame_bytes)
    ctx->peak_frame_bytes = (uint32_t)length;
  cvf_jpeg_s jpeg = {0};
  cvf_h264_s au = {0};
  uint32_t data_offset = 0, data_len = 0;
  bool parsed = false;
  if (data != NULL && codec == ctx->codec) {
    if (codec == ESP_AVB_VIDEO_CODEC_MJPEG) {
      parsed = cvf_jpeg_parse(ctx, data, length, &jpeg);
      data_offset = jpeg.scan_offset;
      data_len = jpeg.scan_len;
    } else if (codec == ESP_AVB_VIDEO_CODEC_H264) {
      parsed = cvf_h264_parse(ctx, data, length, &au);
      data_offset = au.data_offset;
      data_len = au.data_len;
    }
  }
  if (!parsed) {
    ctx->dropped_bad++;
    atomic_fetch_add_explicit(&ctx->sequence_skips, 1, memory_order_relaxed);
    if (ctx->source.want_keyframe)
      ctx->source.want_keyframe(ctx->source.context);
    return ESP_ERR_INVALID_ARG;
  }
  uint64_t capture_ns;
  if (!cvf_gptp_ns_at(capture_us, &capture_ns)) {
    ctx->dropped_bad++;
    atomic_fetch_add_explicit(&ctx->sequence_skips, 1, memory_order_relaxed);
    if (ctx->source.want_keyframe)
      ctx->source.want_keyframe(ctx->source.context);
    return ESP_ERR_INVALID_STATE;
  }

  uint32_t need = cvf_align(sizeof(cvf_frame_s) + data_len);
  uint32_t offset = 0;
  if (need > ctx->ring_size / 2 || !cvf_ring_reserve(ctx, need, &offset)) {
    ctx->dropped_full++;
    atomic_fetch_add_explicit(&ctx->sequence_skips, 1, memory_order_relaxed);
    if (ctx->source.want_keyframe)
      ctx->source.want_keyframe(ctx->source.context);
    return ESP_ERR_NO_MEM;
  }
  /* Presentation: capture, the encode (latency), one frame interval to
   * send it, and the network's max transit time. */
  const esp_avb_video_mode_t *mode = &ctx->modes[ctx->mode];
  uint32_t send_budget_us = mode->latency_us[codec] + mode->frame_interval_us;
  cvf_frame_s *frame = (cvf_frame_s *)(ctx->ring + offset);
  frame->record_len = need;
  frame->scan_len = data_len;
  frame->presentation_ns =
      capture_ns + (uint64_t)send_budget_us * 1000ULL +
      atomic_load_explicit(&ctx->max_transit_ns, memory_order_relaxed);
  frame->deadline_us = capture_us + send_budget_us;
  frame->jpeg_len = (uint32_t)length;
  frame->type = jpeg.type;
  frame->width = (uint8_t)(mode->width / 8);
  frame->height = (uint8_t)(mode->height / 8);
  frame->codec = (uint8_t)codec;
  memcpy(frame->qtables, jpeg.qtables, CVF_QTABLES_LEN);
  frame->nal_count = au.nal_count;
  memcpy(frame->nals, au.nals, sizeof(au.nals));
  frame->capture_us = capture_us;
  atomic_store_explicit(&frame->copied, 0, memory_order_relaxed);
  frame->pushed_us = esp_timer_get_time();
  cvf_stage_add(&ctx->stage_queued, frame->pushed_us - capture_us);
  cvf_stage_add(&ctx->stage_push, frame->pushed_us - entry_us);
  /* Published before its scan is in: the TX task sends each packet once
   * its octets are copied, so the copy runs under the paced send instead
   * of ahead of it. A frame the TX task drops meanwhile only leaves this
   * copy writing to space no other push can take until it returns. */
  cvf_ring_publish(ctx, offset, need);
  cvf_tx_wake(ctx);
  const uint8_t *scan = data + data_offset;
  uint8_t *dst = (uint8_t *)(frame + 1);
  uint32_t copied = 0;
  while (copied < data_len) {
    uint32_t chunk = copied == 0 ? CVF_COPY_FIRST_CHUNK : CVF_COPY_CHUNK;
    if (chunk > data_len - copied)
      chunk = data_len - copied;
    memcpy(dst + copied, scan + copied, chunk);
    copied += chunk;
    atomic_store_explicit(&frame->copied, copied, memory_order_seq_cst);
    if (atomic_load_explicit(&ctx->tx_wants_data, memory_order_seq_cst))
      cvf_tx_wake(ctx);
  }
  cvf_stage_add(&ctx->stage_copy, esp_timer_get_time() - frame->pushed_us);
  return ESP_OK;
}

/* ===== TX ===== */

static bool IRAM_ATTR cvf_timer_alarm(gptimer_handle_t timer,
                                      const gptimer_alarm_event_data_t *event,
                                      void *arg) {
  (void)timer;
  (void)event;
  cvf_ctx_s *ctx = (cvf_ctx_s *)arg;
  BaseType_t woken = pdFALSE;
  TaskHandle_t task = ctx->task;
  if (task)
    vTaskNotifyGiveFromISR(task, &woken);
  return woken == pdTRUE;
}

static void cvf_timer_arm(cvf_ctx_s *ctx, int64_t delay_us) {
  uint64_t now_count = 0;
  gptimer_get_raw_count(ctx->timer, &now_count);
  s_cvf_alarm.alarm_count = now_count + (uint64_t)(delay_us < 5 ? 5 : delay_us);
  gptimer_set_alarm_action(ctx->timer, &s_cvf_alarm);
}

static uint32_t cvf_mjpeg_packet_count(uint32_t scan_len,
                                       uint16_t max_frame_size) {
  uint32_t capacity = max_frame_size - CVF_HDR_LEN - CVF_RFC2435_HDR_LEN;
  uint32_t first_capacity = capacity - CVF_QTABLE_HDR_LEN - CVF_QTABLES_LEN;
  if (scan_len <= first_capacity)
    return 1;
  return 1 + (scan_len - first_capacity + capacity - 1) / capacity;
}

/* H.264: a NAL unit that fits goes whole; a larger one as FU-A fragments,
 * its header byte folded into each fragment's two FU-A octets. */
static uint32_t cvf_h264_capacity(uint16_t max_frame_size) {
  return max_frame_size - CVF_HDR_LEN - CVF_H264_TS_LEN;
}

static uint32_t cvf_h264_packet_count(const cvf_frame_s *frame,
                                      uint16_t max_frame_size) {
  uint32_t capacity = cvf_h264_capacity(max_frame_size);
  uint32_t fragment = capacity - CVF_FU_A_HDR_LEN;
  uint32_t count = 0;
  for (uint16_t n = 0; n < frame->nal_count; n++) {
    uint32_t len = frame->nals[n].len;
    count += len <= capacity ? 1 : (len - 1 + fragment - 1) / fragment;
  }
  return count;
}

static uint32_t cvf_frame_packet_count(const cvf_frame_s *frame,
                                       uint16_t max_frame_size) {
  return frame->codec == ESP_AVB_VIDEO_CODEC_H264
             ? cvf_h264_packet_count(frame, max_frame_size)
             : cvf_mjpeg_packet_count(frame->scan_len, max_frame_size);
}

/* Time between a frame's packets: an MJPEG frame's spread over
 * CVF_SPREAD_PERCENT of the frame interval, at the TSpec's least gap
 * while another frame waits, and close enough that the last packet goes
 * by its deadline. An H.264 access unit, small but for its spikes, goes
 * at the reserved rate: spreading it would only spend its margin. */
static uint32_t cvf_frame_gap_us(cvf_ctx_s *ctx, const cvf_frame_s *frame,
                                 uint32_t packet_count, int64_t first_us,
                                 uint32_t min_gap_us) {
  if (packet_count < 2 || frame->codec == ESP_AVB_VIDEO_CODEC_H264 ||
      cvf_ring_has_next(ctx, frame))
    return min_gap_us;
  uint32_t interval_us = atomic_load(&ctx->interval_us);
  uint32_t gap_us = interval_us * CVF_SPREAD_PERCENT / 100 / packet_count;
  int64_t fit_us = (frame->deadline_us - CVF_LATE_GUARD_US - first_us) /
                   (packet_count - 1);
  if (fit_us < gap_us)
    gap_us = (uint32_t)fit_us;
  return gap_us < min_gap_us ? min_gap_us : gap_us;
}

/* Fill in a packet's per-packet AVTP fields, stream_data_len octets of
 * stream data already after the CVF header, and send it. */
static void cvf_transmit(cvf_ctx_s *ctx, const cvf_session_s *session,
                         const cvf_frame_s *frame, bool last,
                         uint32_t stream_data_len) {
  uint8_t *packet = ctx->packet;
  uint8_t *avtp = packet + CVF_ETH_HDR_LEN;
  uint32_t presentation = (uint32_t)frame->presentation_ns;
  ctx->sequence += (uint8_t)atomic_exchange_explicit(&ctx->sequence_skips, 0,
                                                     memory_order_relaxed);
  avtp[2] = ctx->sequence++;
  avtp[12] = (uint8_t)(presentation >> 24);
  avtp[13] = (uint8_t)(presentation >> 16);
  avtp[14] = (uint8_t)(presentation >> 8);
  avtp[15] = (uint8_t)presentation;
  avtp[20] = (uint8_t)(stream_data_len >> 8);
  avtp[21] = (uint8_t)stream_data_len;
  /* tv and M on a frame's last AVTPDU only (1722-2016 8.4.2.2); every
   * AVTPDU of a frame carries its presentation time. ptv stays 0. */
  avtp[1] = (uint8_t)((avtp[1] & ~CVF_TV) | (last ? CVF_TV : 0));
  avtp[22] = last ? CVF_M : 0;
  size_t packet_len = CVF_ETH_HDR_LEN + CVF_HDR_LEN + stream_data_len;

  /* AVB Lite unicast transport: one copy per published listener. */
  eth_addr_t destinations[CONFIG_ESP_AVB_LITE_UNICAST_FANOUT];
  int destination_count = avb_stream_tx_addrs_snapshot(
      &ctx->state->output_streams[session->stream_index], destinations);
  if (destination_count == 0) {
    memcpy(&destinations[0], session->multicast_da, ETH_ADDR_LEN);
    destination_count = 1;
  }
  for (int copy = 0; copy < destination_count; copy++) {
    memcpy(packet, &destinations[copy], ETH_ADDR_LEN);
    esp_err_t sent =
        avb_net_transmit_raw(session->eth_handle, packet, packet_len);
    if (sent != ESP_OK) /* one immediate retry, as the audio talker */
      sent = avb_net_transmit_raw(session->eth_handle, packet, packet_len);
    if (sent != ESP_OK)
      ctx->send_failures++;
  }
  ctx->packets_sent++;
  ctx->bytes_sent += packet_len;
}

/* Build and send MJPEG packet packet_index of frame; the cursor counts the
 * scan octets the earlier packets carried. */
static void cvf_send_mjpeg_packet(cvf_ctx_s *ctx, const cvf_session_s *session,
                                  const cvf_frame_s *frame,
                                  uint32_t packet_index, bool last,
                                  cvf_cursor_s *cursor) {
  uint8_t *payload = ctx->packet + CVF_ETH_HDR_LEN + CVF_HDR_LEN;
  uint32_t capacity =
      session->max_frame_size - CVF_HDR_LEN - CVF_RFC2435_HDR_LEN;
  uint32_t offset = cursor->scan_sent;

  /* RFC 2435 main header: type-specific 0 (progressive), fragment offset,
   * type, Q, width / 8, height / 8. */
  payload[0] = 0;
  payload[1] = (uint8_t)(offset >> 16);
  payload[2] = (uint8_t)(offset >> 8);
  payload[3] = (uint8_t)offset;
  payload[4] = frame->type;
  payload[5] = CVF_RFC2435_Q_DYNAMIC;
  payload[6] = frame->width;
  payload[7] = frame->height;
  uint8_t *data = payload + CVF_RFC2435_HDR_LEN;
  if (packet_index == 0) {
    /* Quantization table header: MBZ, precision 0 (both 8-bit), length. */
    data[0] = 0;
    data[1] = 0;
    data[2] = 0;
    data[3] = CVF_QTABLES_LEN;
    memcpy(data + CVF_QTABLE_HDR_LEN, frame->qtables, CVF_QTABLES_LEN);
    data += CVF_QTABLE_HDR_LEN + CVF_QTABLES_LEN;
    capacity -= CVF_QTABLE_HDR_LEN + CVF_QTABLES_LEN;
  }
  uint32_t chunk = frame->scan_len - offset;
  if (chunk > capacity)
    chunk = capacity;
  memcpy(data, (const uint8_t *)(frame + 1) + offset, chunk);
  cursor->scan_sent = offset + chunk;
  cvf_transmit(ctx, session, frame, last,
               (uint32_t)(data + chunk - payload));
}

/* Build and send the next H.264 packet of frame at the cursor: a whole
 * NAL unit (single NAL unit packet) or its next FU-A fragment. */
static void cvf_send_h264_packet(cvf_ctx_s *ctx, const cvf_session_s *session,
                                 const cvf_frame_s *frame, bool last,
                                 cvf_cursor_s *cursor) {
  uint8_t *payload = ctx->packet + CVF_ETH_HDR_LEN + CVF_HDR_LEN;
  /* h264_timestamp: not valid (ptv 0); avtp_timestamp has the time. */
  memset(payload, 0, CVF_H264_TS_LEN);
  uint8_t *data = payload + CVF_H264_TS_LEN;
  uint32_t capacity = cvf_h264_capacity(session->max_frame_size);
  const cvf_nal_s *nal = &frame->nals[cursor->nal];
  const uint8_t *bytes = (const uint8_t *)(frame + 1) + nal->offset;
  uint32_t length;
  if (nal->len <= capacity) {
    memcpy(data, bytes, nal->len);
    length = nal->len;
    cursor->nal++;
    cursor->nal_pos = 0;
  } else {
    /* FU-A: indicator (F, NRI, type 28), header (S, E, the NAL type),
     * then the next octets after the NAL header byte. */
    uint32_t remaining = nal->len - 1 - cursor->nal_pos;
    uint32_t chunk = capacity - CVF_FU_A_HDR_LEN;
    if (chunk > remaining)
      chunk = remaining;
    data[0] = (uint8_t)((bytes[0] & 0xE0) | CVF_NAL_TYPE_FU_A);
    data[1] = (uint8_t)((cursor->nal_pos == 0 ? 0x80 : 0) |
                        (chunk == remaining ? 0x40 : 0) | (bytes[0] & 0x1F));
    memcpy(data + CVF_FU_A_HDR_LEN, bytes + 1 + cursor->nal_pos, chunk);
    length = CVF_FU_A_HDR_LEN + chunk;
    cursor->nal_pos += chunk;
    if (chunk == remaining) {
      cursor->nal++;
      cursor->nal_pos = 0;
    }
  }
  cvf_transmit(ctx, session, frame, last, CVF_H264_TS_LEN + length);
}

/* The octets a frame must have copied in before its next packet can go
 * (as the send functions fill it). */
static uint32_t cvf_packet_scan_end(const cvf_session_s *session,
                                    const cvf_frame_s *frame,
                                    uint32_t packet_index,
                                    const cvf_cursor_s *cursor) {
  if (frame->codec == ESP_AVB_VIDEO_CODEC_H264) {
    if (cursor->nal >= frame->nal_count)
      return frame->scan_len;
    const cvf_nal_s *nal = &frame->nals[cursor->nal];
    uint32_t capacity = cvf_h264_capacity(session->max_frame_size);
    if (nal->len <= capacity)
      return nal->offset + nal->len;
    uint32_t remaining = nal->len - 1 - cursor->nal_pos;
    uint32_t chunk = capacity - CVF_FU_A_HDR_LEN;
    if (chunk > remaining)
      chunk = remaining;
    return nal->offset + 1 + cursor->nal_pos + chunk;
  }
  uint32_t capacity =
      session->max_frame_size - CVF_HDR_LEN - CVF_RFC2435_HDR_LEN;
  if (packet_index == 0)
    capacity -= CVF_QTABLE_HDR_LEN + CVF_QTABLES_LEN;
  uint32_t end = cursor->scan_sent + capacity;
  return end > frame->scan_len ? frame->scan_len : end;
}

static void cvf_tx_task(void *arg) {
  cvf_ctx_s *ctx = (cvf_ctx_s *)arg;
  cvf_session_s session = {0};
  uint32_t session_serial = 0;
  cvf_frame_s *frame = NULL; /* the frame being sent */
  uint32_t packet_index = 0, packet_count = 0;
  cvf_cursor_s cursor = {0};
  uint32_t gap_us = 0;
  int64_t next_tx_us = 0, last_tx_us = 0, frame_first_us = 0;

  for (;;) {
    if (!atomic_load_explicit(&ctx->streaming, memory_order_acquire)) {
      if (frame) {
        ctx->dropped_stopped++;
        cvf_ring_pop(ctx, frame);
        frame = NULL;
      }
      cvf_ring_discard(ctx);
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      continue;
    }
    uint32_t serial =
        atomic_load_explicit(&ctx->session_serial, memory_order_acquire);
    if (serial != session_serial) {
      taskENTER_CRITICAL(&ctx->session_lock);
      session = ctx->session;
      taskEXIT_CRITICAL(&ctx->session_lock);
      session_serial = serial;
      memcpy(ctx->packet, session.header, sizeof(session.header));
      if (frame) {
        ctx->dropped_stopped++;
        cvf_ring_pop(ctx, frame);
        frame = NULL;
      }
      last_tx_us = 0;
    }

    int64_t now_us = esp_timer_get_time();
    if (frame == NULL) {
      frame = cvf_ring_head(ctx);
      if (frame == NULL) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CVF_IDLE_WAIT_MS));
        continue;
      }
      packet_count = cvf_frame_packet_count(frame, session.max_frame_size);
      int64_t first_us = now_us;
      if (last_tx_us && first_us < last_tx_us + session.min_gap_us)
        first_us = last_tx_us + session.min_gap_us;
      int64_t finish_us =
          first_us + (int64_t)(packet_count - 1) * session.min_gap_us;
      if (finish_us > frame->deadline_us - CVF_LATE_GUARD_US) {
        /* Its last packet would miss the presentation time, or come
         * within the guard of it. */
        ctx->dropped_late++;
        atomic_fetch_add_explicit(&ctx->sequence_skips, 1,
                                  memory_order_relaxed);
        cvf_ring_pop(ctx, frame);
        frame = NULL;
        if (ctx->source.want_keyframe)
          ctx->source.want_keyframe(ctx->source.context);
        continue;
      }
      gap_us = cvf_frame_gap_us(ctx, frame, packet_count, first_us,
                                session.min_gap_us);
      next_tx_us = first_us;
      packet_index = 0;
      memset(&cursor, 0, sizeof(cursor));
    }

    /* The push copies the scan in behind the send: wait for this
     * packet's octets, woken as each chunk lands. */
    uint32_t want = cvf_packet_scan_end(&session, frame, packet_index,
                                        &cursor);
    if (atomic_load_explicit(&frame->copied, memory_order_seq_cst) < want) {
      atomic_store_explicit(&ctx->tx_wants_data, true, memory_order_seq_cst);
      if (atomic_load_explicit(&frame->copied, memory_order_seq_cst) < want)
        ulTaskNotifyTake(pdTRUE, CVF_COPY_WAIT_TICKS);
      atomic_store_explicit(&ctx->tx_wants_data, false,
                            memory_order_seq_cst);
      ctx->copy_waits++;
      /* Waiting is not waking late: plan the packet from now. */
      now_us = esp_timer_get_time();
      if (next_tx_us < now_us)
        next_tx_us = now_us;
      continue;
    }

    /* No catching up: never closer than the least gap to the last one. */
    int64_t send_at_us = next_tx_us;
    if (last_tx_us && send_at_us < last_tx_us + session.min_gap_us)
      send_at_us = last_tx_us + session.min_gap_us;
    if (send_at_us - now_us > CVF_SPIN_MAX_US) {
      cvf_timer_arm(ctx, send_at_us - now_us - CVF_WAKE_LEAD_US);
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CVF_PACKET_WAIT_MS));
      continue;
    }
    while ((now_us = esp_timer_get_time()) < send_at_us) {
    }
    if (now_us - send_at_us > (int64_t)ctx->wake_late_max_us)
      ctx->wake_late_max_us = (uint32_t)(now_us - send_at_us);
    bool last = packet_index + 1 == packet_count;
    if (frame->codec == ESP_AVB_VIDEO_CODEC_H264)
      cvf_send_h264_packet(ctx, &session, frame, last, &cursor);
    else
      cvf_send_mjpeg_packet(ctx, &session, frame, packet_index, last,
                            &cursor);
    last_tx_us = now_us;
    if (packet_index == 0)
      frame_first_us = now_us;
    packet_index++;
    if (packet_index == packet_count) {
      int64_t transit_us =
          atomic_load_explicit(&ctx->max_transit_ns, memory_order_relaxed) /
          1000;
      cvf_stage_add(&ctx->stage_wait, frame_first_us - frame->pushed_us);
      cvf_stage_add(&ctx->stage_send, now_us - frame_first_us);
      cvf_stage_add(&ctx->stage_margin,
                    frame->deadline_us + transit_us - now_us);
      ctx->frames_sent++;
      cvf_ring_pop(ctx, frame);
      frame = NULL;
      continue;
    }
    if (cvf_ring_has_next(ctx, frame))
      gap_us = session.min_gap_us;
    next_tx_us += gap_us;
  }
}

/* ===== Registration and formats ===== */

static void cvf_mjpeg_format(uint8_t mjpeg_type,
                             const esp_avb_video_mode_t *mode,
                             avtp_stream_format_s *format) {
  memset(format, 0, sizeof(*format));
  format->cvf.subtype = avtp_subtype_cvf;
  format->cvf.format = AVTP_CVF_FORMAT_RFC;
  format->cvf.format_subtype = AVTP_CVF_FORMAT_SUBTYPE_MJPEG;
  format->cvf.progressive = 1;
  format->cvf.type = mjpeg_type;
  format->cvf.width = (uint8_t)(mode->width / 8);
  format->cvf.height = (uint8_t)(mode->height / 8);
}

/* H.264 (0x0302010000000000): size and rate come from the SPS. */
static void cvf_h264_format(avtp_stream_format_s *format) {
  memset(format, 0, sizeof(*format));
  format->cvf.subtype = avtp_subtype_cvf;
  format->cvf.format = AVTP_CVF_FORMAT_RFC;
  format->cvf.format_subtype = AVTP_CVF_FORMAT_SUBTYPE_H264;
}

static const char *cvf_codec_name(esp_avb_video_codec_t codec) {
  return codec == ESP_AVB_VIDEO_CODEC_H264 ? "H.264" : "MJPEG";
}

/* The current codec and mode's stream format. */
static void cvf_current_format(const cvf_ctx_s *ctx,
                               avtp_stream_format_s *format) {
  if (ctx->codec == ESP_AVB_VIDEO_CODEC_H264)
    cvf_h264_format(format);
  else
    cvf_mjpeg_format(ctx->source.mjpeg_type, &ctx->modes[ctx->mode], format);
}

/* Checks a source's codecs and modes; with modes NULL its one mode is
 * made from the single-mode fields into *single. */
static esp_err_t cvf_check_source(const esp_avb_video_source_t *source,
                                  esp_avb_video_mode_t *single,
                                  const esp_avb_video_mode_t **modes,
                                  uint8_t *mode_count) {
  const uint32_t known = ESP_AVB_VIDEO_CODEC_BIT(ESP_AVB_VIDEO_CODEC_MJPEG) |
                         ESP_AVB_VIDEO_CODEC_BIT(ESP_AVB_VIDEO_CODEC_H264);
  if ((source->codec != ESP_AVB_VIDEO_CODEC_MJPEG &&
       source->codec != ESP_AVB_VIDEO_CODEC_H264) ||
      (source->codecs & ~known) ||
      !(source->codecs & ESP_AVB_VIDEO_CODEC_BIT(source->codec)))
    return ESP_ERR_NOT_SUPPORTED;
  bool mjpeg = source->codecs & ESP_AVB_VIDEO_CODEC_BIT(ESP_AVB_VIDEO_CODEC_MJPEG);
  bool both = source->codecs == known;
  if (source->modes == NULL) {
    *single = (esp_avb_video_mode_t){
        .width = source->width,
        .height = source->height,
        .frame_interval_us = source->frame_interval_us,
        .latency_us = {source->latency_us, source->latency_us}};
    *modes = single;
    *mode_count = 1;
  } else {
    *modes = source->modes;
    *mode_count = source->mode_count;
  }
  uint8_t start = source->modes == NULL ? 0 : source->mode;
  if (*mode_count == 0 || *mode_count > ESP_AVB_VIDEO_MAX_MODES ||
      start >= *mode_count || (mjpeg && source->mjpeg_type > 1))
    return ESP_ERR_INVALID_ARG;
  /* Switching needs the source's help: set_mode for another mode,
   * set_mode or set_codec for the other codec. */
  if ((*mode_count > 1 && source->set_mode == NULL) ||
      (both && source->set_mode == NULL && source->set_codec == NULL))
    return ESP_ERR_INVALID_ARG;
  for (uint8_t i = 0; i < *mode_count; i++) {
    const esp_avb_video_mode_t *mode = &(*modes)[i];
    if (mode->width == 0 || mode->height == 0 || mode->frame_interval_us == 0 ||
        (mjpeg && (mode->width % 8 || mode->width > 2040 ||
                   mode->height % 8 || mode->height > 2040)))
      return ESP_ERR_INVALID_ARG;
    /* The Video size CONTROL tells modes apart by height. */
    for (uint8_t j = 0; j < i; j++)
      if ((*modes)[j].height == mode->height)
        return ESP_ERR_INVALID_ARG;
  }
  return ESP_OK;
}

esp_err_t esp_avb_video_register(const esp_avb_video_source_t *source) {
  cvf_ctx_s *ctx = &s_cvf;
  if (source == NULL)
    return ESP_ERR_INVALID_ARG;
  if (ctx->registered || s_state != NULL)
    return ESP_ERR_INVALID_STATE;
  esp_avb_video_mode_t single;
  const esp_avb_video_mode_t *modes;
  uint8_t mode_count;
  esp_err_t check = cvf_check_source(source, &single, &modes, &mode_count);
  if (check != ESP_OK)
    return check;

  ctx->ring_size = CONFIG_ESP_AVB_VIDEO_QUEUE_KB * 1024;
  ctx->ring = heap_caps_malloc(ctx->ring_size,
                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (ctx->ring == NULL)
    return ESP_ERR_NO_MEM;
  ctx->source = *source;
  ctx->source.modes = NULL; /* copied below */
  ctx->codec = source->codec;
  memcpy(ctx->modes, modes, mode_count * sizeof(*modes));
  ctx->mode_count = mode_count;
  ctx->mode = source->modes == NULL ? 0 : source->mode;
  atomic_store(&ctx->interval_us, ctx->modes[ctx->mode].frame_interval_us);
  size_t count = 0;
  if (source->codecs & ESP_AVB_VIDEO_CODEC_BIT(ESP_AVB_VIDEO_CODEC_MJPEG))
    for (uint8_t i = 0; i < mode_count; i++)
      cvf_mjpeg_format(source->mjpeg_type, &ctx->modes[i],
                       &ctx->formats[count++]);
  if (source->codecs & ESP_AVB_VIDEO_CODEC_BIT(ESP_AVB_VIDEO_CODEC_H264))
    cvf_h264_format(&ctx->formats[count++]);
  ctx->format_count = count;

  /* Core 1, below the audio talker, which does not stream with it. */
  TaskHandle_t task = NULL;
  if (xTaskCreatePinnedToCore(cvf_tx_task, "AVB-VIDEO", 4096, ctx,
                              configMAX_PRIORITIES - 2, &task,
                              portNUM_PROCESSORS - 1) != pdPASS) {
    heap_caps_free(ctx->ring);
    ctx->ring = NULL;
    return ESP_ERR_NO_MEM;
  }
  ctx->task = task;
  gptimer_config_t timer_config = {.clk_src = GPTIMER_CLK_SRC_DEFAULT,
                                   .direction = GPTIMER_COUNT_UP,
                                   .resolution_hz = 1000000};
  gptimer_event_callbacks_t callbacks = {.on_alarm = cvf_timer_alarm};
  gptimer_handle_t timer = NULL;
  if (gptimer_new_timer(&timer_config, &timer) != ESP_OK ||
      gptimer_register_event_callbacks(timer, &callbacks, ctx) != ESP_OK ||
      gptimer_enable(timer) != ESP_OK || gptimer_start(timer) != ESP_OK) {
    /* Without the alarm the task wakes on its tick timeouts only. */
    avberr("Video: no pacing timer");
    if (timer) {
      gptimer_disable(timer);
      gptimer_del_timer(timer);
    }
    vTaskDelete(task);
    ctx->task = NULL;
    heap_caps_free(ctx->ring);
    ctx->ring = NULL;
    return ESP_ERR_NO_MEM;
  }
  ctx->timer = timer;
  ctx->registered = true;
  /* The stream path reads PSRAM, which faults while the flash is erased. */
  esp_avb_fw_keep_streams_paused();
  avtp_stream_format_s current;
  cvf_current_format(ctx, &current);
  const uint8_t *word = (const uint8_t *)&current;
  const esp_avb_video_mode_t *mode = &ctx->modes[ctx->mode];
  avbinfo("Video: %s source %ux%u, %lu us frames, stream format "
          "%02x%02x%02x%02x%02x%02x%02x%02x, %u formats in %u modes, "
          "%lu KB queue",
          cvf_codec_name(source->codec), mode->width, mode->height,
          (unsigned long)mode->frame_interval_us, word[0], word[1], word[2],
          word[3], word[4], word[5], word[6], word[7],
          (unsigned)ctx->format_count, (unsigned)ctx->mode_count,
          (unsigned long)(ctx->ring_size / 1024));
  return ESP_OK;
}

bool avb_cvf_registered(void) { return s_cvf.registered; }

size_t esp_avb_video_frame_budget(void) {
  cvf_ctx_s *ctx = &s_cvf;
  if (!ctx->registered || ctx->codec != ESP_AVB_VIDEO_CODEC_MJPEG)
    return 0;
  /* Every AVTPDU carries the CVF and RFC 2435 headers, the first of a
   * picture the quantization tables too; packets go at least the TSpec's
   * least gap apart. */
  uint32_t gap_us =
      AVTP_CVF_CLASS_INTERVAL_US / AVTP_CVF_MAX_INTERVAL_FRAMES + 1;
  uint32_t packets = atomic_load(&ctx->interval_us) / gap_us;
  uint32_t per_packet =
      AVTP_CVF_MAX_FRAME_SIZE - CVF_HDR_LEN - CVF_RFC2435_HDR_LEN;
  uint32_t first_extra = CVF_QTABLE_HDR_LEN + CVF_QTABLES_LEN;
  if (packets == 0 || packets * per_packet <= first_extra)
    return 0;
  return (size_t)(packets * per_packet - first_extra);
}

size_t avb_cvf_formats(const avtp_stream_format_s **formats) {
  *formats = s_cvf.formats;
  return s_cvf.registered ? s_cvf.format_count : 0;
}

bool avb_cvf_format_supported(const avtp_stream_format_s *format) {
  const avtp_stream_format_s *formats;
  size_t count = avb_cvf_formats(&formats);
  for (size_t i = 0; i < count; i++) {
    if (memcmp(format, &formats[i], sizeof(avtp_stream_format_s)) == 0)
      return true;
  }
  return false;
}

/* Moves the source to codec and mode, the stream stopped (AVB task). */
static esp_err_t cvf_switch(cvf_ctx_s *ctx, esp_avb_video_codec_t codec,
                            uint8_t mode) {
  if (codec == ctx->codec && mode == ctx->mode)
    return ESP_OK;
  if (atomic_load(&ctx->streaming))
    return ESP_ERR_INVALID_STATE;
  esp_err_t err = ESP_ERR_NOT_SUPPORTED;
  if (ctx->source.set_mode != NULL)
    err = ctx->source.set_mode(codec, mode, ctx->source.context);
  else if (mode == ctx->mode && ctx->source.set_codec != NULL)
    err = ctx->source.set_codec(codec, ctx->source.context);
  if (err != ESP_OK)
    return err;
  ctx->codec = codec;
  if (mode != ctx->mode) {
    ctx->mode = mode;
    /* Pacing starts from the new mode's nominal rate. */
    atomic_store(&ctx->interval_us, ctx->modes[mode].frame_interval_us);
  }
  const esp_avb_video_mode_t *now = &ctx->modes[mode];
  avbinfo("Video: source now %s %ux%u, %lu us frames", cvf_codec_name(codec),
          now->width, now->height, (unsigned long)now->frame_interval_us);
  return ESP_OK;
}

esp_err_t avb_cvf_select_format(const avtp_stream_format_s *format) {
  cvf_ctx_s *ctx = &s_cvf;
  if (!avb_cvf_format_supported(format))
    return ESP_ERR_NOT_SUPPORTED;
  /* H.264 keeps the mode (its size is in the stream's SPS); an MJPEG
   * format names its mode by size. */
  if (format->cvf.format_subtype == AVTP_CVF_FORMAT_SUBTYPE_H264)
    return cvf_switch(ctx, ESP_AVB_VIDEO_CODEC_H264, ctx->mode);
  for (uint8_t i = 0; i < ctx->mode_count; i++) {
    if (format->cvf.width == ctx->modes[i].width / 8 &&
        format->cvf.height == ctx->modes[i].height / 8)
      return cvf_switch(ctx, ESP_AVB_VIDEO_CODEC_MJPEG, i);
  }
  return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t avb_cvf_select_mode(uint8_t mode) {
  cvf_ctx_s *ctx = &s_cvf;
  if (!ctx->registered || mode >= ctx->mode_count)
    return ESP_ERR_INVALID_ARG;
  return cvf_switch(ctx, ctx->codec, mode);
}

size_t avb_cvf_modes(const esp_avb_video_mode_t **modes) {
  *modes = s_cvf.modes;
  return s_cvf.registered ? s_cvf.mode_count : 0;
}

uint8_t avb_cvf_mode(void) { return s_cvf.mode; }

uint8_t avb_cvf_start_mode(void) {
  return s_cvf.source.mode < s_cvf.mode_count ? s_cvf.source.mode : 0;
}

bool avb_cvf_current_format(avtp_stream_format_s *format) {
  if (!s_cvf.registered)
    return false;
  cvf_current_format(&s_cvf, format);
  return true;
}

/* ===== Start and stop (AVB task) ===== */

int avb_cvf_start(avb_state_s *state, uint16_t index) {
  cvf_ctx_s *ctx = &s_cvf;
  avb_talker_stream_s *stream = &state->output_streams[index];
  if (!ctx->registered || ctx->task == NULL)
    return ERROR;
  avtp_stream_format_s want;
  cvf_current_format(ctx, &want);
  if (memcmp(&stream->stream_format, &want, sizeof(want)) != 0) {
    const esp_avb_video_mode_t *mode = &ctx->modes[ctx->mode];
    avberr("Video: stream out %u's format is not the source's %s %ux%u",
           index, cvf_codec_name(ctx->codec), mode->width, mode->height);
    return ERROR;
  }
  if (avb_net_failover_wifi()) {
    avbwarn("Video: stream out %u is not sent over Wi-Fi", index);
    return ERROR;
  }

  cvf_session_s session = {0};
  session.eth_handle = (esp_eth_handle_t)state->config.eth_handle;
  session.stream_index = index;
  uint16_t max_interval_frames = 1;
  avtp_cvf_tspec(&stream->stream_format.cvf, &session.max_frame_size,
                 &max_interval_frames);
  session.min_gap_us =
      (uint16_t)(CVF_CLASS_INTERVAL_US / max_interval_frames + 1);
  memcpy(session.multicast_da, stream->stream_dest_addr, ETH_ADDR_LEN);
  ctx->media_restart ^= 1;

  uint8_t *header = session.header;
  memcpy(header, stream->stream_dest_addr, ETH_ADDR_LEN);
  memcpy(header + ETH_ADDR_LEN, avb_net_tx_mac(state), ETH_ADDR_LEN);
  header[12] = 0x81;
  header[13] = 0x00;
  uint16_t vid = (uint16_t)((stream->vlan_id[0] << 8) | stream->vlan_id[1]);
  uint16_t mapping_index = stream->stream_info_flags.class_b ? 1 : 0;
  uint16_t pcp = state->avb_lite ? AVB_LITE_PCP
                                 : state->msrp_mappings[mapping_index].priority;
  uint16_t tci = (uint16_t)((pcp << 13) | (vid & 0x0FFF));
  header[14] = (uint8_t)(tci >> 8);
  header[15] = (uint8_t)tci;
  header[16] = 0x22;
  header[17] = 0xF0;
  uint8_t *avtp = header + CVF_ETH_HDR_LEN;
  avtp[0] = avtp_subtype_cvf;
  avtp[1] = CVF_SV | (ctx->media_restart ? CVF_MR : 0); /* tv per packet */
  avtp[3] = 0; /* tu */
  memcpy(avtp + 4, stream->stream_id, UNIQUE_ID_LEN);
  avtp[16] = stream->stream_format.cvf.format;
  avtp[17] = stream->stream_format.cvf.format_subtype;

  ctx->state = state;
  atomic_store(&ctx->max_transit_ns,
               avb_output_presentation_offset_ns(state, index));
  taskENTER_CRITICAL(&ctx->session_lock);
  ctx->session = session;
  taskEXIT_CRITICAL(&ctx->session_lock);
  ctx->reject_logged = false;
  atomic_store(&ctx->sequence_skips, 0);
  atomic_fetch_add_explicit(&ctx->session_serial, 1, memory_order_release);
  atomic_store_explicit(&ctx->streaming, true, memory_order_release);
  ctx->starts++;
  xTaskNotifyGive(ctx->task);
  avbinfo("Video: stream out %u started, %s, %u-octet AVTPDUs at least "
          "%u us apart",
          index, cvf_codec_name(ctx->codec), session.max_frame_size,
          session.min_gap_us);
  return OK;
}

void avb_cvf_stop(avb_state_s *state, uint16_t index) {
  (void)state;
  cvf_ctx_s *ctx = &s_cvf;
  if (!atomic_exchange(&ctx->streaming, false))
    return;
  ctx->stops++;
  if (ctx->task)
    xTaskNotifyGive(ctx->task);
  avbinfo("Video: stream out %u stopped", index);
}

bool avb_cvf_streaming(void) {
  return atomic_load_explicit(&s_cvf.streaming, memory_order_acquire);
}

/* ===== Counters and diagnostics ===== */

static uint32_t cvf_frames_dropped(const cvf_ctx_s *ctx) {
  return ctx->dropped_full + ctx->dropped_bad + ctx->dropped_late +
         ctx->dropped_stopped;
}

/* STREAM_OUTPUT counters of the video output: its starts and stops, mr
 * toggles (one a start) and AVTPDUs sent; entity specific 1 to 4 count
 * frames pushed, sent and dropped, and the largest frame pushed. */
void avb_cvf_get_counters(aem_stream_out_counters_val_s *valid,
                          aem_stream_out_counters_s *counters) {
  const cvf_ctx_s *ctx = &s_cvf;
  memset(valid, 0, sizeof(*valid));
  memset(counters, 0, sizeof(*counters));
  valid->stream_start = true;
  valid->stream_stop = true;
  valid->media_reset = true;
  valid->ts_uncertain = true;
  valid->frames_tx = true;
  valid->entity_specific1 = true;
  valid->entity_specific2 = true;
  valid->entity_specific3 = true;
  valid->entity_specific4 = true;
  uint32_t value = ctx->starts;
  int_to_octets(&value, counters->stream_start, 4);
  int_to_octets(&value, counters->media_reset, 4);
  value = ctx->stops;
  int_to_octets(&value, counters->stream_stop, 4);
  value = ctx->packets_sent;
  int_to_octets(&value, counters->frames_tx, 4);
  value = ctx->frames_pushed;
  int_to_octets(&value, counters->entity_specific1, 4);
  value = ctx->frames_sent;
  int_to_octets(&value, counters->entity_specific2, 4);
  value = cvf_frames_dropped(ctx);
  int_to_octets(&value, counters->entity_specific3, 4);
  value = ctx->peak_frame_bytes;
  int_to_octets(&value, counters->entity_specific4, 4);
}

/* "VIDEO-STAGES" mean/min/max of each stage over the window, then
 * cleared. A writer may land between the read and the clear; the next
 * window then starts one frame short, which a diagnostic can bear. */
static void cvf_stage_text(char *text, size_t size, const char *name,
                           volatile cvf_stage_s *stage) {
  uint32_t count = stage->count;
  int32_t mean_us = count ? (int32_t)(stage->sum_us / (int64_t)count) : 0;
  snprintf(text, size, " %s %ld/%ld/%ld", name, (long)mean_us,
           (long)(count ? stage->min_us : 0), (long)(count ? stage->max_us : 0));
  stage->count = 0;
  stage->sum_us = 0;
}

static void cvf_stages_diag(cvf_ctx_s *ctx) {
  if (ctx->stage_send.count == 0 && ctx->stage_queued.count == 0)
    return;
  char queued[48], push[48], copy[48], wait[48], send[48], margin[48];
  cvf_stage_text(queued, sizeof(queued), "capture-published",
                 &ctx->stage_queued);
  cvf_stage_text(push, sizeof(push), "push", &ctx->stage_push);
  cvf_stage_text(copy, sizeof(copy), "copy", &ctx->stage_copy);
  cvf_stage_text(wait, sizeof(wait), "published-first", &ctx->stage_wait);
  cvf_stage_text(send, sizeof(send), "first-last", &ctx->stage_send);
  cvf_stage_text(margin, sizeof(margin), "margin", &ctx->stage_margin);
  avbinfo("VIDEO-STAGES us mean/min/max:%s%s%s%s%s%s, copy waits %lu", queued,
          push, copy, wait, send, margin, (unsigned long)ctx->copy_waits);
  ctx->copy_waits = 0;
}

void avb_cvf_print_diag(void) {
  cvf_ctx_s *ctx = &s_cvf;
  static uint32_t last_sent, last_pushed;
  static uint64_t last_bytes;
  static int64_t last_us;
  if (!ctx->registered)
    return;
  int64_t now_us = esp_timer_get_time();
  uint32_t sent = ctx->frames_sent;
  uint32_t pushed = ctx->frames_pushed;
  uint64_t bytes = ctx->bytes_sent;
  bool streaming = avb_cvf_streaming();
  if (streaming || sent != last_sent || pushed != last_pushed) {
    int64_t span_us = last_us ? now_us - last_us : 0;
    uint32_t tenths_fps =
        span_us > 0 ? (uint32_t)((uint64_t)(sent - last_sent) * 10000000ULL /
                                 (uint64_t)span_us)
                    : 0;
    uint32_t kbps = span_us > 0 ? (uint32_t)((bytes - last_bytes) * 8000ULL /
                                             (uint64_t)span_us)
                                : 0;
    avbinfo("VIDEO-OUT %s: pushed %lu sent %lu dropped %lu (queue full %lu, "
            "late %lu, refused %lu, stopped %lu), %lu.%lu fps, %lu kbit/s, "
            "packets %lu, send fails %lu, peak %lu B, interval %lu us, wake "
            "late max %lu us",
            streaming ? "streaming" : "idle", (unsigned long)pushed,
            (unsigned long)sent, (unsigned long)cvf_frames_dropped(ctx),
            (unsigned long)ctx->dropped_full, (unsigned long)ctx->dropped_late,
            (unsigned long)ctx->dropped_bad,
            (unsigned long)ctx->dropped_stopped,
            (unsigned long)(tenths_fps / 10), (unsigned long)(tenths_fps % 10),
            (unsigned long)kbps, (unsigned long)ctx->packets_sent,
            (unsigned long)ctx->send_failures,
            (unsigned long)ctx->peak_frame_bytes,
            (unsigned long)atomic_load(&ctx->interval_us),
            (unsigned long)ctx->wake_late_max_us);
    ctx->wake_late_max_us = 0;
    cvf_stages_diag(ctx);
  }
  last_sent = sent;
  last_pushed = pushed;
  last_bytes = bytes;
  last_us = now_us;
}
