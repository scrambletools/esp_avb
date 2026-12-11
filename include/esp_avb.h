/*
 * Copyright 2024 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component
 *
 * This component provides an implementation of an AVB talker and listener.
 *
 * This file provides the public API for the ESP_AVB component.
 */

#ifndef _ESP_AVB_H_
#define _ESP_AVB_H_

#include <esp_err.h>
#include <esp_eth.h>
#include <stdbool.h>
#include <time.h>

#define DEF_ETH_IF "ETH_0"

/* Selected at compile time via CONFIG_ESP_AVB_ROLE_*. Bridge role
 * enables forwarding + FQTSS; endpoint roles gate codec init. */
typedef enum {
  avb_role_endpoint_wired = 0,
  avb_role_endpoint_wireless = 1,
  avb_role_bridge = 2,
} avb_role_e;

typedef enum {
  avb_port_medium_eth_hwts = 0,
  avb_port_medium_wifi_ftm = 1,
} avb_port_medium_e;

typedef enum {
  avb_port_host_if_emac  = 0,
  avb_port_host_if_ahb   = 1,
  avb_port_host_if_sdio  = 2,
  avb_port_host_if_spi   = 3,
  avb_port_host_if_usb   = 4,
  avb_port_host_if_other = 5,
} avb_port_host_if_e;

/* type=bridged on any port implies the entity is in bridge mode. */
typedef enum {
  avb_port_type_primary  = 0,
  avb_port_type_failover = 1,
  avb_port_type_bridged  = 2,
} avb_port_type_e;

/* Values match IDF's WIFI_IF_STA=0 / WIFI_IF_AP=1. */
typedef enum {
  avb_port_wifi_mode_sta  = 0,
  avb_port_wifi_mode_ap   = 1,
  avb_port_wifi_mode_none = 0xFF,
} avb_port_wifi_mode_e;

/* Where the port's timereceiver-side time comes from:
 *   gptp_wired      — on-wire 802.1AS
 *   beacon_ie_wifi  — Sync via beacon Vendor IE, peer-delay via FTM
 *   ftm_only        — peer-delay only; Sync transport elsewhere */
typedef enum {
  avb_port_time_source_gptp_wired = 0,
  avb_port_time_source_beacon_ie_wifi = 1,
  avb_port_time_source_ftm_only = 2,
} avb_port_time_source_e;

/* Codec types */
typedef enum {
  avb_codec_type_es8311, // Everest Semiconductor ES8311
  avb_codec_type_es8388, // Everest Semiconductor ES8388
  avb_codec_type_es8389, // Everest Semiconductor ES8389
  avb_codec_type_none    // no codec chip: I2S runs with no pins
} avb_codec_type_t;

/* Codec control ranges (in tenths of dB for AECP control values) */
typedef struct {
  int16_t vol_min_tenth_db;      // speaker volume minimum
  int16_t vol_max_tenth_db;      // speaker volume maximum
  int16_t vol_step_tenth_db;     // speaker volume step
  int16_t vol_default_tenth_db;  // speaker volume default
  int16_t gain_min_tenth_db;     // mic gain minimum
  int16_t gain_max_tenth_db;     // mic gain maximum
  int16_t gain_step_tenth_db;    // mic gain step
  int16_t gain_default_tenth_db; // mic gain default
} codec_control_range_s;

/* Sample rates struct */
typedef struct {
  uint32_t sample_rates[8];
  uint8_t num_rates;
} avb_sample_rates_s;

/* Bit rates struct */
typedef struct {
  uint8_t bit_rates[8]; // bits per sample
  uint8_t num_rates;
} avb_bit_rates_s;

/* Pin assignments for the codec audio buses */
typedef struct {
  uint8_t mclk;       // I2S MCLK
  uint8_t bclk;       // I2S BCLK
  uint8_t ws;         // I2S word select / LRCK
  uint8_t dout;       // I2S data out (host -> codec DAC)
  uint8_t din;        // I2S data in (codec ADC -> host)
  uint8_t i2c_scl;    // I2C SCL
  uint8_t i2c_sda;    // I2C SDA
  int16_t pa;         // PA enable (output amplifier), -1 if unused
  bool pa_reverted;   // true if PA enable pin is active-low (inverter on board)
} avb_codec_pins_s;

/* AVB configuration structure
 * Currently sample rate and bit rate must be same for
 * for all inputs and outputs.
 */
typedef struct {
  bool talker;                               // enable talker
  bool listener;                             // enable listener
  bool codec_disabled;                       // skip I2S+codec init (no audio hardware, e.g. c6 Wi-Fi endpoint)
  bool atdecc_control;                       // allow remote control via ATDECC
  bool milan_compliant;                      // enable Milan-specific behavior
  bool avb_lite_compliant;                  // allow AVB Lite mode with standard PTP
  uint64_t association_id;                   // AVDECC association ID
  uint64_t model_id;                         // AVDECC entity model ID
  uint16_t port_id;                          // AVB interface port number
  const char *entity_name;                   // entity name
  const char *vendor_name;                   // vendor name
  const char *model_name;                    // model name
  const char *group_name;                    // group name
  const char *firmware_version;              // firmware version (NULL: the app's); esp_avb appends its version and build
  const char *serial_number;                 // serial number
  char *eth_interface;                       // ethernet interface name
  char *wifi_interface;                      // wifi netif if_key (bridge port[1]); NULL for endpoints
  uint8_t i2s_port;                          // i2s port number
  avb_codec_pins_s codec_pins;               // i2s/i2c/PA pin assignments
  esp_eth_handle_t *eth_handle;              // ethernet handle
  const avb_codec_type_t codec_type;         // codec type
  uint32_t default_sample_rate;              // default sample rate
  uint32_t default_presentation_time_offset_ns; // default Stream Output presentation offset
  uint8_t default_bits_per_sample;           // default bits per sample
  uint8_t input_channels_usable;             // usable input channels
  uint8_t output_channels_usable;            // usable output channels
  uint8_t channels_per_stream;               // advertised AVTP audio channels per stream
  uint8_t num_allowed_sample_rates;          // number of allowed sample rates
  uint32_t allowed_sample_rates[8];          // app policy filter for sample rates
  uint8_t num_allowed_bits_per_sample;       // number of allowed bits/sample
  uint8_t allowed_bits_per_sample[8];        // app policy filter for bits/sample
  int16_t default_mic_gain_tenth_db;         // default mic gain in tenths of dB
  int16_t default_speaker_vol_tenth_db;      // default speaker volume in tenths of dB
  uint16_t class_a_vlan_id;                  // SR Class A VID; 0 = use CONFIG_ESP_AVB_STREAM_VLAN_ID_CLASS_A
  uint16_t class_b_vlan_id;                  // SR Class B VID; 0 = use CONFIG_ESP_AVB_STREAM_VLAN_ID_CLASS_B
  bool allow_class_a_over_wifi;              // bridge: admit Class A toward Wi-Fi (AVB Wireless §5.2 CLASS_A_ALLOWED, off by default); takes effect only where the bridge delivers at least 12000 frames a second
} avb_config_s;

/* AVB status information structure */
typedef struct {
  bool clock_source_valid; // clock source valid
  bool avb_lite;           // operating in AVB Lite mode (standard PTP)
  bool streaming_in;       // one or more input streams are active
  bool streaming_out;      // one or more output streams are active
  uint32_t sample_rate;    // current media sample rate in Hz
  struct {
    uint8_t id[8]; // Entity ID
  } entity;
} avb_status_s;

#ifdef __cplusplus
#define EXTERN extern "C"
extern "C" {
#else
#define EXTERN extern
#endif

/* @brief Start the AVB task and bind it to a specified interface
 *
 * @param config Configuration structure
 *
 * @return OK on success, ERROR on failure
 *
 * @note Make sure i2c is initialized before starting AVB task.
 *       AVB task will handle i2s and codec initialization.
 *       Only one instance of AVB task can run at a time.
 *       Attempting to start multiple instances will fail with an error.
 */
int avb_start(avb_config_s *config);

/* Start keeping the console log for ATDECC (CONFIG_ESP_AVB_LOG_OBJECT):
 * every ESP_LOGx line also goes into a RAM ring that controllers read
 * as a LOG_OBJECT memory object. Call first thing in app_main so boot
 * logs are kept; avb_start calls it too. Does nothing when the option
 * is off. */
void esp_avb_log_capture_start(void);

/* An app that writes log lines to its console itself (instead of through
 * stdio) gives esp_avb its writer here, after esp_avb_log_capture_start:
 * each line is then formatted once, for the log ring and the console.
 * The writer gets a whole line, ending in '\n'. Lines it can't be given
 * whole still reach the vprintf that was installed before the capture
 * started. */
typedef void (*esp_avb_log_line_writer_t)(const char *line, int length);
void esp_avb_log_set_line_writer(esp_avb_log_line_writer_t writer);

/* Firmware updates over ATDECC (CONFIG_ESP_AVB_FIRMWARE_OBJECT): an app
 * whose stream path can't run while the flash is erased or written (it
 * touches PSRAM, which faults then) calls this, so an upload always
 * pauses the streams, whatever CONFIG_ESP_AVB_FW_UPLOAD_WHILE_STREAMING
 * says. */
void esp_avb_fw_keep_streams_paused(void);

/* A coprocessor's firmware over ATDECC
 * (CONFIG_ESP_AVB_COPROCESSOR_FW_OBJECT): a second FIRMWARE_IMAGE memory
 * object, named name, that controllers update the Annex D way. The upload
 * is kept in PSRAM. At STORE or STORE_AND_REBOOT esp_avb calls store()
 * from a task of its own with the whole image, then activate() to switch
 * the coprocessor to it, and reports progress (permille, through
 * OPERATION_STATUS) and the result. When both passed the entity departs
 * and the board restarts, for either operation: a coprocessor can only
 * change images by restarting. Register before avb_start. */
typedef struct {
  const char *name;    /* object_name, up to 64 octets */
  uint32_t max_length; /* largest image accepted */
  esp_err_t (*store)(const uint8_t *image, uint32_t length,
                     void (*progress)(uint16_t permille), void *context);
  esp_err_t (*activate)(void *context);
  void *context;
} esp_avb_coprocessor_fw_t;
esp_err_t esp_avb_register_coprocessor_fw(const esp_avb_coprocessor_fw_t *fw);

/* Wired-to-Wi-Fi failover through a Wi-Fi coprocessor's standby station
 * (CONFIG_ESP_AVB_WIFI_FAILOVER). The application reports the station's
 * association and MAC, and moves the entity's control traffic (ADP,
 * AECP, ACMP, MSRP, MVRP) between Ethernet and the station; the entity
 * ID and stream IDs keep the wired MAC. Streams are not moved yet. */
void esp_avb_failover_set_station(bool associated, const uint8_t station_mac[6]);
void esp_avb_failover_use_wifi(bool wifi);
bool esp_avb_failover_using_wifi(void);

/* True while any stream input or output runs, or a firmware or
 * coprocessor update has the entity in its update mode: a time an
 * application should not restart the board. */
bool esp_avb_busy(void);

/* Restarts the board the way esp_avb does after a firmware upload: with
 * no flash erase or program in flight, and on the ESP32-P4 with a core
 * reset (ESP_AVB_RESTART_CORE_RESET), because after esp_restart()'s
 * CPU-only reset the bootloader sometimes misreads the image it boots.
 * The core reset skips esp_restart()'s shutdown handlers. */
void esp_avb_restart(void);

/* Endpoint link policy (AVB Lite §6 item 9): advertise neither EEE nor
 * PAUSE, and do not act on PAUSE. Call between esp_eth_driver_install
 * and esp_eth_start; restart renegotiates at once if the advertisement
 * had to change. Returns true when it changed. */
bool avb_eth_apply_link_policy(esp_eth_handle_t eth_handle, bool restart);

/* Scramble Tools MA-S addresses (avbregistry.c): the first address of
 * this board's run, false for a board not in the registry. */
bool avb_registry_base_mac(uint8_t base[6]);

/* Set that run's first address as the base MAC, before Ethernet or
 * Wi-Fi starts. False, and the factory MAC kept, for a board not in
 * the registry. */
bool avb_registry_apply_base_mac(void);

/* @brief Query status from a running AVB task
 *
 * @param status Pointer to status storage structure
 *
 * @return OK on success, negative errno on failure
 *
 * @note Multiple threads with priority less than CONFIG_ESP_AVB_TASKPRIO
 *       can request status simultaneously. If higher priority threads
 *       request status simultaneously, some of the requests may timeout.
 */
int avb_status(avb_status_s *status);

/* @brief Stop the AVB task
 *
 * @return OK on success, negative errno on failure
 **/
int avb_stop();

/* Compressed video talker (CONFIG_ESP_AVB_VIDEO): an encoder's frames
 * sent as an IEEE 1722-2016 Compressed Video Format stream on Stream
 * Output 2. The stream is Class A (Class B with ESP_AVB_VIDEO_CLASS_A
 * off) and starts on an MSRP Listener Ready. */
typedef enum {
  ESP_AVB_VIDEO_CODEC_MJPEG = 0, /* baseline JPEG frames, RFC 2435 */
  ESP_AVB_VIDEO_CODEC_H264 = 1,  /* Annex B access units, RFC 6184 */
} esp_avb_video_codec_t;

#define ESP_AVB_VIDEO_CODEC_BIT(codec) (1u << (codec))

/* esp_avb_video_push flags. */
#define ESP_AVB_VIDEO_FLAG_KEY_FRAME 0x01 /* decodes alone (every MJPEG frame) */

/* A capture mode a source offers: its frame size and rate. */
typedef struct {
  uint16_t width;             /* pixels; MJPEG: a multiple of 8 up to 2040 */
  uint16_t height;            /* pixels, a different one for each mode */
  uint32_t frame_interval_us; /* nominal time between frames */
  /* Longest time from capture to the push, for each codec
   * (esp_avb_video_codec_t). */
  uint32_t latency_us[2];
} esp_avb_video_mode_t;

#define ESP_AVB_VIDEO_MAX_MODES 8

typedef struct {
  uint32_t codecs;             /* ESP_AVB_VIDEO_CODEC_BIT() of each codec offered */
  esp_avb_video_codec_t codec; /* the codec the source starts in */
  /* With modes NULL, the source's one mode: */
  uint16_t width;              /* pixels; MJPEG: a multiple of 8 up to 2040 */
  uint16_t height;             /* pixels; MJPEG: a multiple of 8 up to 2040 */
  uint8_t mjpeg_type;          /* RFC 2435 type: 1 for 4:2:0, 0 for 4:2:2 */
  uint32_t frame_interval_us;  /* nominal time between frames */
  uint32_t latency_us;         /* longest time from capture to the push */
  /* Switch the encoder to another offered codec, with one mode; NULL with
   * one codec. */
  esp_err_t (*set_codec)(esp_avb_video_codec_t codec, void *context);
  /* Asks for a key frame soon, after a frame was dropped; may be NULL. */
  void (*want_keyframe)(void *context);
  void *context;
  /* Several modes, up to ESP_AVB_VIDEO_MAX_MODES (the table is copied):
   * MJPEG then lists one stream format per mode, H.264 one for all, and a
   * "Video size" CONTROL picks the mode by its height. NULL for the one
   * mode above. */
  const esp_avb_video_mode_t *modes;
  uint8_t mode_count;
  uint8_t mode; /* the mode the source starts in */
  /* Switch codec and mode, called from the AVB task while the stream is
   * stopped; the source may finish switching after it returns (frames of
   * the old codec or size meanwhile are dropped). Needed with more than
   * one mode, and then used instead of set_codec. */
  esp_err_t (*set_mode)(esp_avb_video_codec_t codec, uint8_t mode,
                        void *context);
} esp_avb_video_source_t;

/* Register the video source, before avb_start: Stream Output 2 exists
 * only with one. A source offers MJPEG, H.264 or both
 * (ESP_ERR_NOT_SUPPORTED otherwise), in one or more modes.
 * ESP_ERR_NO_MEM when the frame queue cannot be had. */
esp_err_t esp_avb_video_register(const esp_avb_video_source_t *source);

/* Queue one encoded frame, a baseline JPEG or an H.264 Annex B access
 * unit (with SPS and PPS before each IDR, and no B-frames): data is
 * copied, so the caller may reuse its buffer at once. capture_us is the esp_timer time the frame was
 * captured; its presentation time is that instant in gPTP time plus the
 * source's latency, one frame interval and the stream's max transit
 * time. ESP_ERR_INVALID_STATE while the stream is not streaming,
 * ESP_ERR_NO_MEM when the queue is full (the frame is dropped),
 * ESP_ERR_INVALID_ARG for a frame the stream format cannot carry. */
esp_err_t esp_avb_video_push(esp_avb_video_codec_t codec, const uint8_t *data,
                             size_t length, int64_t capture_us,
                             uint32_t flags);

/* The most JPEG bytes a frame can have and still go out within one frame
 * period at the stream's reserved rate (the measured frame interval, the
 * TSpec's AVTPDUs at the least gap between them). A source that sizes its
 * frames below this, such as by stepping its JPEG quality, keeps them from
 * being dropped late. 0 before esp_avb_video_register or for H.264. */
size_t esp_avb_video_frame_budget(void);

#undef EXTERN
#if CONFIG_ESP_AVB_TALKER_CAPTURE_HOOK
/**
 * Talker capture hook (CONFIG_ESP_AVB_TALKER_CAPTURE_HOOK, test builds).
 * Called from the talker task once per packet, before the conversion to
 * the stream rate, with `frames` capture frames and as many playout
 * frames from the listener (stereo 24-in-32, MSB first, codec clock;
 * zeros while the listener is idle). It may rewrite `capture` in place:
 * its left and right slots go out on stream channels 0 and 1. It must
 * not block. The default (weak) hook leaves the capture untouched.
 */
void avb_talker_capture_hook(uint8_t *capture, const uint8_t *playout,
                             int frames);
#endif

#ifdef __cplusplus
}
#endif

#include "avbconfig.h"

#endif /* _ESP_AVB_H_ */
