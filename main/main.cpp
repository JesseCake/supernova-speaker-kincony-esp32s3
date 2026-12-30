/*
 * Supernova satellite — Kincony AS, ESP-IDF build
 *
 * Protocol: identical to Pi / Atom satellites.
 *   Client → Server:  HELO  WAKE  MIC1  AUD0  INT0
 *   Server → Client:  RDY0  TTS0  BEEP  THNK  CLOS  CALL  HUSH
 *
 * Hardware (Kincony AS pin map):
 *   INMP441 mic  I2S0: SCK=GPIO2  WS=GPIO3  SD=GPIO4  (32-bit left)
 *   MAX98357A    I2S1: BCLK=GPIO7 LRC=GPIO6 DIN=GPIO8  SD_MODE=GPIO5
 *   1x WS2812   GPIO16  (vertical bar)
 *   3x WS2812   GPIO15  (bottom ring)
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <sys/socket.h>
#include <netdb.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <errno.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <atomic>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "led_strip.h"
#include "esp_heap_caps.h"

#include "config.h"
#include "wake_word.h"
#include "esp_timer.h"
#include "esp_attr.h"
#if AEC_ENABLED
#include "esp_aec.h"
#endif

static const char *TAG = "supernova";

// ── Pins ─────────────────────────────────────────────────────────────────────
#define PIN_MIC_SCK   GPIO_NUM_2
#define PIN_MIC_WS    GPIO_NUM_3
#define PIN_MIC_SD    GPIO_NUM_4
#define PIN_SPK_LRC   GPIO_NUM_6
#define PIN_SPK_BCLK  GPIO_NUM_7
#define PIN_SPK_DIN   GPIO_NUM_8
#define PIN_AMP_SD    GPIO_NUM_5
#define PIN_LED_TOP   GPIO_NUM_16   // 1x WS2812
#define PIN_LED_BOT   GPIO_NUM_15   // 3x WS2812

// ── Audio ─────────────────────────────────────────────────────────────────────
#define SAMPLE_RATE     16000
#define MIC_CHUNK       160          // samples per I2S read (10ms @ 16kHz).
                                      // Independent of WW_FEATURE_STEP_MS —
                                      // WakeWordEngine::feed() accumulates
                                      // across reads until it has a full step.
#define AUD0_SAMPLES    480          // 30 ms per AUD0 frame (3 wake steps)

// Speaker DMA ring. playback_task keeps it full at all times (silence when there is nothing to
// say), so this is also the fixed delay between writing a sample and hearing it.
#define SPK_DMA_DESC    6
#define SPK_DMA_FRAMES  256          // 16 ms
#define SPK_DMA_SAMPLES (SPK_DMA_DESC * SPK_DMA_FRAMES)   // 96 ms
#define MIC_DMA_DESC    8
#define MIC_DMA_FRAMES  256

// ── Connection health ─────────────────────────────────────────────────────────
#define RECONNECT_MIN_MS     2000.0f
#define RECONNECT_MAX_MS     10000.0f
#define CONNECT_TIMEOUT_MS   5000
#define SEND_TIMEOUT_MS      3000     // no progress for this long = dead connection
#define WAKE_REPLY_MS        10000    // no answer to WAKE for this long = dead connection
#define KEEPALIVE_IDLE_S     10       // then probe every INTVL; dead after CNT misses (~25 s)
#define KEEPALIVE_INTVL_S    5
#define KEEPALIVE_CNT        3

// ── Frame protocol ────────────────────────────────────────────────────────────
#pragma pack(push,1)
typedef struct { char tag[4]; uint32_t length; } frame_hdr_t;
#pragma pack(pop)

static inline bool tag_is(const char t[4], const char *s) {
  return memcmp(t, s, 4) == 0;
}

// ── State machine ─────────────────────────────────────────────────────────────
typedef enum { ST_DISCONNECTED, ST_IDLE, ST_WAITING,
               ST_LISTENING, ST_THINKING, ST_SPEAKING, ST_CLOSING } sat_state_t;

static const char *state_name(sat_state_t s) {
  switch (s) {
    case ST_DISCONNECTED: return "DISCONNECTED";
    case ST_IDLE:         return "IDLE";
    case ST_WAITING:      return "WAITING";
    case ST_LISTENING:    return "LISTENING";
    case ST_THINKING:     return "THINKING";
    case ST_SPEAKING:     return "SPEAKING";
    case ST_CLOSING:      return "CLOSING";
  }
  return "?";
}

// ── Globals ───────────────────────────────────────────────────────────────────
static sat_state_t      g_state          = ST_DISCONNECTED;
static int              g_sock           = -1;
static bool             g_session        = false;
static bool             g_discard_tts    = false;
static bool             g_pending_listen = false;
static bool             g_pending_end    = false;   // CLOS: go IDLE once the last words have played
static bool             g_hushed         = false;   // cut off by someone talking: no ready beep
static uint8_t         *g_held_call      = NULL;    // a CALL that arrived while closing
static uint32_t         g_held_call_len  = 0;
static uint32_t         g_last_event_ms  = 0;
static float            g_reconnect_ms   = RECONNECT_MIN_MS;

static volatile bool    g_wake_active    = false;
static volatile bool    g_mic_streaming  = false;
// Only mic_task may touch the wake engine; other tasks ask it to reset.
static std::atomic<bool> g_wake_reset_req{false};
// Set by any task whose send failed; the main loop then drops the connection.
static std::atomic<bool> g_conn_broken{false};

static QueueHandle_t    g_evt_q;          // uint8_t events from mic task
static SemaphoreHandle_t g_sock_mutex;
static QueueHandle_t    g_pcm_q;          // PcmChunk* playback queue

static WakeWordEngine   g_wake;

static led_strip_handle_t g_led_top = NULL;
static led_strip_handle_t g_led_bot = NULL;

// PSRAM playback chunk
typedef struct { int16_t *data; size_t samples; } pcm_chunk_t;

#define EVT_WAKE 1

// ── Utility: ms timestamp ─────────────────────────────────────────────────────
static uint32_t now_ms() {
  return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

// ═════════════════════════════════════════════════════════════════════════════
// LEDs (led_strip IDF component)
// ═════════════════════════════════════════════════════════════════════════════

static void led_set_all(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t rs = r * LED_BRIGHTNESS / 255;
  uint8_t gs = g * LED_BRIGHTNESS / 255;
  uint8_t bs = b * LED_BRIGHTNESS / 255;
  if (g_led_top) {
    led_strip_set_pixel(g_led_top, 0, rs, gs, bs);
    led_strip_refresh(g_led_top);
  }
  if (g_led_bot) {
    for (int i = 0; i < 3; i++)
      led_strip_set_pixel(g_led_bot, i, rs, gs, bs);
    led_strip_refresh(g_led_bot);
  }
}

static void led_off() {
  if (g_led_top) { led_strip_clear(g_led_top); led_strip_refresh(g_led_top); }
  if (g_led_bot) { led_strip_clear(g_led_bot); led_strip_refresh(g_led_bot); }
}

static void led_update() {
  switch (g_state) {
    case ST_DISCONNECTED: {
      static bool blink = false; blink = !blink;
      blink ? led_set_all(200,0,0) : led_off();
      break;
    }
    case ST_IDLE:      led_set_all(25,25,25);  break;
    case ST_WAITING:   led_set_all(200,200,0); break;
    case ST_LISTENING: led_set_all(0,0,200);   break;
    case ST_THINKING:  led_set_all(80,0,200);  break;
    case ST_SPEAKING:  led_set_all(0,200,0);   break;
    case ST_CLOSING:   led_set_all(200,80,0);  break;
  }
}

static void leds_init() {
  led_strip_config_t cfg = {
    .strip_gpio_num   = PIN_LED_TOP,
    .max_leds         = 1,
    .led_model        = LED_MODEL_WS2812,
    .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    .timings = {},   // only used by LED_MODEL_CUSTOM
    .flags = { .invert_out = false },
  };
  led_strip_rmt_config_t rmt = {
    .clk_src       = RMT_CLK_SRC_DEFAULT,
    .resolution_hz = 10000000,
    .mem_block_symbols = 64,
    .flags = { .with_dma = false },
  };
  led_strip_new_rmt_device(&cfg, &rmt, &g_led_top);

  cfg.strip_gpio_num = PIN_LED_BOT;
  cfg.max_leds       = 3;
  led_strip_new_rmt_device(&cfg, &rmt, &g_led_bot);
}

// ═════════════════════════════════════════════════════════════════════════════
// Amp enable
// ═════════════════════════════════════════════════════════════════════════════

static void amp_enable(bool on) {
  gpio_set_level(PIN_AMP_SD, on ? 1 : 0);
}

// ═════════════════════════════════════════════════════════════════════════════
// I2S — two independent channels
// ═════════════════════════════════════════════════════════════════════════════

static i2s_chan_handle_t g_mic_chan  = NULL;
static i2s_chan_handle_t g_spk_chan  = NULL;

// DMA buffers finished so far and when, so a mic sample can be matched to the speaker sample that
// was playing at that moment. Counts wrap; all arithmetic on them is modulo 2^32.
typedef struct { uint32_t bufs; uint32_t lost; int64_t us; } dma_clock_t;
static dma_clock_t  g_spk_clk = {}, g_mic_clk = {};
static portMUX_TYPE g_clk_mux = portMUX_INITIALIZER_UNLOCKED;

static bool IRAM_ATTR on_dma_done(i2s_chan_handle_t, i2s_event_data_t *, void *ctx) {
  dma_clock_t *c = (dma_clock_t *)ctx;
  portENTER_CRITICAL_ISR(&g_clk_mux);
  c->bufs++; c->us = esp_timer_get_time();
  portEXIT_CRITICAL_ISR(&g_clk_mux);
  return false;
}
static bool IRAM_ATTR on_dma_lost(i2s_chan_handle_t, i2s_event_data_t *, void *ctx) {
  portENTER_CRITICAL_ISR(&g_clk_mux);
  ((dma_clock_t *)ctx)->lost++;
  portEXIT_CRITICAL_ISR(&g_clk_mux);
  return false;
}
static dma_clock_t clock_read(const dma_clock_t *c) {
  portENTER_CRITICAL(&g_clk_mux);
  dma_clock_t v = *c;
  portEXIT_CRITICAL(&g_clk_mux);
  return v;
}

static void i2s_init_mic() {
  i2s_chan_config_t ch = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  ch.dma_desc_num  = MIC_DMA_DESC;
  ch.dma_frame_num = MIC_DMA_FRAMES;
  i2s_new_channel(&ch, NULL, &g_mic_chan);

  i2s_std_config_t cfg = {
    .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    
    // Configure as STEREO to keep a stable 64-clock frame required by the INMP441
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                     I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = PIN_MIC_SCK,
      .ws   = PIN_MIC_WS,
      .dout = I2S_GPIO_UNUSED,
      .din  = PIN_MIC_SD,
      .invert_flags = { .mclk_inv=false,.bclk_inv=false,.ws_inv=false },
    },
  };
  // Read both slots; we will separate them in the mic task loop
  i2s_channel_init_std_mode(g_mic_chan, &cfg);
  i2s_event_callbacks_t cb = {};
  cb.on_recv = on_dma_done; cb.on_recv_q_ovf = on_dma_lost;
  i2s_channel_register_event_callback(g_mic_chan, &cb, &g_mic_clk);
  // mic_task enables it, when it's ready to read
}

static void i2s_init_spk() {
  i2s_chan_config_t ch = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  ch.dma_desc_num  = SPK_DMA_DESC;
  ch.dma_frame_num = SPK_DMA_FRAMES;
  ch.auto_clear    = true;
  i2s_new_channel(&ch, &g_spk_chan, NULL);

  i2s_std_config_t cfg = {
    .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                 I2S_SLOT_MODE_MONO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = PIN_SPK_BCLK,
      .ws   = PIN_SPK_LRC,
      .dout = PIN_SPK_DIN,
      .din  = I2S_GPIO_UNUSED,
      .invert_flags = { .mclk_inv=false,.bclk_inv=false,.ws_inv=false },
    },
  };
  i2s_channel_init_std_mode(g_spk_chan, &cfg);
  i2s_event_callbacks_t cb = {};
  cb.on_sent = on_dma_done; cb.on_send_q_ovf = on_dma_lost;
  i2s_channel_register_event_callback(g_spk_chan, &cb, &g_spk_clk);
  // playback_task enables it, when it's ready to write
}

// ═════════════════════════════════════════════════════════════════════════════
// Playback task — a continuous stream to the speaker: queued PCM, or silence
// ═════════════════════════════════════════════════════════════════════════════

static volatile bool     g_playing = false;       // queued audio is still being heard
static std::atomic<bool> g_drop_current{false};   // flush: abandon the chunk being played

// What the speaker plays, by position in its output stream: the echo canceller's reference.
#define REF_RING 16384                            // ~1 s; a power of two
static int16_t *g_ref = NULL;

static void playback_task(void *) {
  static int16_t out[SPK_DMA_FRAMES];
  pcm_chunk_t cur = {};
  size_t   off = 0;
  uint32_t written = 0, pos_end = 0, lost_seen = 0, silent = SAMPLE_RATE;

  i2s_channel_enable(g_spk_chan);
  for (;;) {
    if (g_drop_current.exchange(false) && cur.data) { free(cur.data); cur.data = NULL; }

    size_t n = 0;
    while (n < SPK_DMA_FRAMES) {
      if (!cur.data) {
        if (uxQueueMessagesWaiting(g_pcm_q)) g_playing = true;   // before the queue looks empty
        if (xQueueReceive(g_pcm_q, &cur, 0) != pdTRUE) { cur.data = NULL; break; }
        off = 0;
        amp_enable(true);
      }
      while (n < SPK_DMA_FRAMES && off < cur.samples) {
        int32_t v = (int32_t)(cur.data[off++] * SPK_VOLUME);
        out[n++] = v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
      }
      if (off >= cur.samples) { free(cur.data); cur.data = NULL; }
    }
    if (n) silent = 0; else if (silent < SAMPLE_RATE) silent += SPK_DMA_FRAMES;
    memset(out + n, 0, (SPK_DMA_FRAMES - n) * sizeof(int16_t));
    if (g_playing && silent > SPK_DMA_SAMPLES) g_playing = false;   // the last of it has been heard
    if (silent == SAMPLE_RATE) amp_enable(false);

    // A buffer the driver had to skip (we were too slow) shifts everything after it.
    uint32_t lost = clock_read(&g_spk_clk).lost;
    if (lost != lost_seen) {
      ESP_LOGW("playback", "%lu speaker buffers missed", (unsigned long)(lost - lost_seen));
      lost_seen = lost;
    }
    uint32_t pos = written + SPK_DMA_SAMPLES + lost * SPK_DMA_FRAMES;
    for (uint32_t g = 0; pos_end + g != pos && g < REF_RING; g++) g_ref[(pos_end + g) % REF_RING] = 0;
    for (size_t i = 0; i < SPK_DMA_FRAMES; i++) g_ref[(pos + i) % REF_RING] = out[i];
    pos_end = pos + SPK_DMA_FRAMES;
    written += SPK_DMA_FRAMES;

    size_t bytes = 0;
    i2s_channel_write(g_spk_chan, out, sizeof(out), &bytes, portMAX_DELAY);
  }
}

static void enqueue_pcm(int16_t *psram_buf, size_t samples) {
  pcm_chunk_t c = { psram_buf, samples };
  if (xQueueSend(g_pcm_q, &c, pdMS_TO_TICKS(2000)) != pdTRUE)
    free(psram_buf);
}

static bool playback_idle() {
  return uxQueueMessagesWaiting(g_pcm_q) == 0 && !g_playing;
}

// Stop at once: mute, and forget everything queued.
static void playback_flush() {
  amp_enable(false);
  pcm_chunk_t c;
  while (xQueueReceive(g_pcm_q, &c, 0) == pdTRUE) free(c.data);
  g_drop_current = true;
  g_playing = false;
}

// ── Local sounds ─────────────────────────────────────────────────────────────

static void beep(float freq, float duration, float volume) {
  size_t n = (size_t)(SAMPLE_RATE * duration);
  int16_t *buf = (int16_t *)heap_caps_malloc(n * sizeof(int16_t), MALLOC_CAP_SPIRAM);
  if (!buf) return;
  size_t fade = (size_t)(0.004f * SAMPLE_RATE);
  for (size_t i = 0; i < n; i++) {
    float v = sinf(2.0f * M_PI * freq * i / SAMPLE_RATE) * volume;
    if (i < fade)     v *= (float)i / fade;
    if (i > n - fade) v *= (float)(n - i) / fade;
    float s = v / 0.6f;   // loudest beep (0.6) = full scale; the speaker volume applies on top
    buf[i] = (int16_t)((s > 1.0f ? 1.0f : s < -1.0f ? -1.0f : s) * 32767.0f);
  }
  enqueue_pcm(buf, n);
}

static void silence_ms(int ms) {
  size_t n = (size_t)(SAMPLE_RATE * ms / 1000);
  int16_t *buf = (int16_t *)heap_caps_calloc(n, sizeof(int16_t), MALLOC_CAP_SPIRAM);
  if (buf) enqueue_pcm(buf, n);
}

#if AEC_ENABLED
// A soft wave of noise at startup. It covers every pitch, so the echo canceller can learn how the
// speaker sounds in this room before the first conversation (beeps teach it almost nothing).
static void learning_whoosh() {
  const size_t n = SAMPLE_RATE * 3;
  int16_t *buf = (int16_t *)heap_caps_malloc(n * sizeof(int16_t), MALLOC_CAP_SPIRAM);
  if (!buf) return;
  float low = 0;
  for (size_t i = 0; i < n; i++) {
    float white = rand() / (float)RAND_MAX * 2.0f - 1.0f;
    low = 0.9f * low + 0.1f * white;
    float swell = sinf((float)M_PI * i / n);
    buf[i] = (int16_t)((low + 0.15f * white) * sqrtf(swell) * 0.6f * 32767.0f);
  }
  enqueue_pcm(buf, n);
}
#endif

static void inbound_alert() {
  static const float freqs[] = {50,100,250,400,640,1010,1610,4000,6350,8100};
  for (int rep = 0; rep < 2; rep++) {
    for (int i = 0; i < 10; i++) {
      float vol = 0.45f + (i / 10.0f) * 0.12f;
      if (vol > 1.0f) vol = 1.0f;
      beep(freqs[i], 0.18f, vol);
      silence_ms(23);
    }
    if (rep == 0) silence_ms(300);
  }
}

static void closing_beeps() {
  for (int i = 0; i < 3; i++) { beep(300, 0.20f, 0.6f); silence_ms(150); }
}

// ═════════════════════════════════════════════════════════════════════════════
// Networking
// ═════════════════════════════════════════════════════════════════════════════

static bool send_frame(const char *tag, const uint8_t *payload, uint32_t len) {
  frame_hdr_t hdr;
  memcpy(hdr.tag, tag, 4);
  hdr.length = len;
  if (xSemaphoreTake(g_sock_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
  if (g_sock < 0 || g_conn_broken) { xSemaphoreGive(g_sock_mutex); return false; }

  auto send_all = [](const uint8_t *d, size_t n) -> bool {
    size_t off = 0;
    uint32_t last_progress = now_ms();
    while (off < n) {
      int r = send(g_sock, d + off, n - off, 0);
      if (r > 0) { off += r; last_progress = now_ms(); continue; }
      if (r < 0 && (errno == EWOULDBLOCK || errno == EAGAIN)) {
        if (now_ms() - last_progress > SEND_TIMEOUT_MS) return false;
        vTaskDelay(pdMS_TO_TICKS(10)); continue;
      }
      return false;
    }
    return true;
  };
  bool ok = send_all((uint8_t*)&hdr, sizeof(hdr)) &&
            (!len || send_all(payload, len));
  // A half-sent frame would garble everything after it, so any failure ends the connection.
  if (!ok) g_conn_broken = true;
  xSemaphoreGive(g_sock_mutex);
  if (!ok) ESP_LOGW(TAG, "Sending %.4s failed; dropping the connection", tag);
  return ok;
}

// Incremental socket reader state
static uint8_t  s_hdr_buf[8];
static size_t   s_hdr_fill   = 0;
static char     s_cur_tag[4];
static uint32_t s_cur_len    = 0;
static uint8_t *s_payload    = NULL;
static uint32_t s_pay_fill   = 0;
static bool     s_in_payload = false;

static void reset_frame_state() {
  s_hdr_fill = 0; s_in_payload = false;
  if (s_payload) { free(s_payload); s_payload = NULL; }
  s_pay_fill = 0;
}

// ═════════════════════════════════════════════════════════════════════════════
// State machine
// ═════════════════════════════════════════════════════════════════════════════

static void set_state(sat_state_t s) {
  if (s == g_state) return;
  ESP_LOGI(TAG, "%s -> %s", state_name(g_state), state_name(s));
  g_state = s;
  led_update();
}

static void enter_listening();   // fwd
static void end_session();       // fwd

static void start_session(const uint8_t *payload, size_t len) {
  g_session        = true;
  g_discard_tts    = false;
  g_pending_listen = false;
  g_last_event_ms  = now_ms();
  g_wake_active    = false;
  beep(1000, 0.08f, 0.3f);
  g_hushed         = false;
  set_state(ST_WAITING);
  send_frame("WAKE", payload, (uint32_t)len);
}

static void enter_listening() {
  send_frame("MIC1", NULL, 0);
  g_mic_streaming = true;
  g_hushed = false;
  set_state(ST_LISTENING);
}

static void end_session() {
  g_session        = false;
  g_discard_tts    = false;
  g_pending_listen = false;
  g_pending_end    = false;
  g_mic_streaming  = false;
  g_wake_reset_req = true;
  g_wake_active    = true;
  set_state(ST_IDLE);
  ESP_LOGI(TAG, "IDLE — say the wake word");
}

// The conversation is over: let the last words and the closing beeps play, then go IDLE.
static void close_session() {
  g_session        = false;
  g_pending_listen = false;
  g_mic_streaming  = false;
  g_wake_active    = false;
  set_state(ST_CLOSING);
  closing_beeps();
  g_pending_end    = true;
}

static void barge_in() {
  ESP_LOGI(TAG, "Barge-in -> INT0");
  playback_flush();
  g_discard_tts = true;
  g_wake_active = false;
  send_frame("INT0", NULL, 0);
}

// ═════════════════════════════════════════════════════════════════════════════
// Frame dispatch
// ═════════════════════════════════════════════════════════════════════════════

static void dispatch(const char tag[4], const uint8_t *payload, uint32_t len) {
  g_last_event_ms = now_ms();

  if (tag_is(tag, "TTS0") || tag_is(tag, "BEEP")) {
    if (g_discard_tts) return;
    if (len == 0) return;
    int16_t *buf = (int16_t *)heap_caps_malloc(len, MALLOC_CAP_SPIRAM);
    if (!buf) return;
    memcpy(buf, payload, len);
    enqueue_pcm(buf, len / sizeof(int16_t));
    if (g_state != ST_SPEAKING && g_session) set_state(ST_SPEAKING);
#if AEC_ENABLED
    if (g_session) g_mic_streaming = true;   // the server listens for anyone talking over us
#endif

  } else if (tag_is(tag, "HUSH")) {
    ESP_LOGI(TAG, "HUSH — someone is talking over the reply");
    g_hushed = true;
    playback_flush();

  } else if (tag_is(tag, "RDY0")) {
    ESP_LOGD(TAG, "RDY0");
    g_discard_tts = false;
    if (!g_session) g_session = true;   // channel_already_open path
    // Queue a ready beep then wait for drain before opening mic
    // (not after a barge-in: the person is already mid-sentence)
    if (!g_hushed) beep(700, 0.12f, 0.3f);
    g_pending_listen = true;

  } else if (tag_is(tag, "THNK")) {
    g_hushed = false;
    if (g_state != ST_THINKING) {
      ESP_LOGD(TAG, "THNK");
      g_mic_streaming = AEC_ENABLED;
      silence_ms(150);
      beep(1000, 0.12f, 0.3f);
      set_state(ST_THINKING);
#if WW_BARGE_IN
      g_wake_reset_req = true; g_wake_active = true;
#endif
    }

  } else if (tag_is(tag, "CLOS")) {
    ESP_LOGI(TAG, "CLOS — session ended, connection persists");
    g_discard_tts = false;
    close_session();

  } else if (tag_is(tag, "CALL")) {
    if (g_state == ST_IDLE) {
      ESP_LOGI(TAG, "CALL (%lu bytes)", (unsigned long)len);
      if (len > 0) inbound_alert();
      start_session(payload, len);
    } else if (g_state == ST_CLOSING && !g_held_call) {
      // Still finishing the last words: ring once they're done.
      g_held_call = (uint8_t *)heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM);
      if (g_held_call) { memcpy(g_held_call, payload, len); g_held_call_len = len; }
    } else {
      ESP_LOGW(TAG, "CALL ignored (session active)");
    }

  } else {
    ESP_LOGW(TAG, "Unknown tag %.4s (%lu bytes)", tag, (unsigned long)len);
  }
}

// Non-blocking incremental pump — called from main loop
static bool pump_socket() {
  while (true) {
    if (!s_in_payload) {
      uint8_t tmp[8];
      int r = recv(g_sock, tmp, sizeof(s_hdr_buf) - s_hdr_fill, MSG_DONTWAIT);
      if (r == 0) return false;           // closed
      if (r < 0) {
        if (errno == EWOULDBLOCK || errno == EAGAIN) return true;
        return false;
      }
      memcpy(s_hdr_buf + s_hdr_fill, tmp, r);
      s_hdr_fill += r;
      if (s_hdr_fill < sizeof(s_hdr_buf)) return true;
      memcpy(s_cur_tag, s_hdr_buf, 4);
      memcpy(&s_cur_len, s_hdr_buf + 4, 4);
      s_hdr_fill   = 0;
      s_pay_fill   = 0;
      s_in_payload = true;
      if (s_cur_len > 512 * 1024) return false;   // sanity
      if (s_cur_len > 0) {
        s_payload = (uint8_t *)heap_caps_malloc(s_cur_len, MALLOC_CAP_SPIRAM);
        if (!s_payload) return false;
      }
    }
    if (s_pay_fill < s_cur_len) {
      int r = recv(g_sock, s_payload + s_pay_fill,
                   s_cur_len - s_pay_fill, MSG_DONTWAIT);
      if (r == 0) return false;
      if (r < 0) {
        if (errno == EWOULDBLOCK || errno == EAGAIN) return true;
        return false;
      }
      s_pay_fill += r;
      if (s_pay_fill < s_cur_len) return true;
    }
    // Complete frame
    dispatch(s_cur_tag, s_payload, s_cur_len);
    if (s_payload) { free(s_payload); s_payload = NULL; }
    s_in_payload = false;
    if (g_sock < 0) return false;
  }
}

// ═════════════════════════════════════════════════════════════════════════════
// Debug audio UDP tap
// ═════════════════════════════════════════════════════════════════════════════
// Fire-and-forget raw PCM dump of exactly what the wake-word engine consumes.
// Independent of the TCP control connection and AUD0 session-audio path, so
// it works even while g_sock is down / before a session starts.

static int g_debug_udp_sock = -1;
static struct sockaddr_in g_debug_udp_addr;

static void debug_udp_init() {
#if STREAM_AUDIO_ENABLED
  g_debug_udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (g_debug_udp_sock < 0) {
    ESP_LOGW(TAG, "[dbg-udp] socket() failed: errno=%d", errno);
    return;
  }
  memset(&g_debug_udp_addr, 0, sizeof(g_debug_udp_addr));
  g_debug_udp_addr.sin_family = AF_INET;
  g_debug_udp_addr.sin_port   = htons(DEBUG_AUDIO_PORT);
  if (inet_pton(AF_INET, DEBUG_AUDIO_IP, &g_debug_udp_addr.sin_addr) != 1) {
    ESP_LOGW(TAG, "[dbg-udp] bad IP '%s'", DEBUG_AUDIO_IP);
    close(g_debug_udp_sock);
    g_debug_udp_sock = -1;
    return;
  }
  ESP_LOGI(TAG, "[dbg-udp] streaming raw PCM to %s:%d",
           DEBUG_AUDIO_IP, DEBUG_AUDIO_PORT);
#endif
}

static inline void debug_udp_send(const int16_t *samples, size_t n) {
#if STREAM_AUDIO_ENABLED
  if (g_debug_udp_sock < 0) return;
  // MIC_CHUNK (160 samples = 320 bytes) is already well under a safe UDP
  // datagram size, so send each chunk as one packet — no fragmentation.
  sendto(g_debug_udp_sock, samples, n * sizeof(int16_t), 0,
         (struct sockaddr *)&g_debug_udp_addr, sizeof(g_debug_udp_addr));
#endif
}

// ═════════════════════════════════════════════════════════════════════════════
// Mic / wake task
// ═════════════════════════════════════════════════════════════════════════════

#if AEC_ENABLED
// Speaker-stream position minus mic-stream position at the same instant. Both run off the same
// clock, so it never changes; the median of the first readings removes interrupt jitter.
static int32_t stream_offset() {
  static int32_t seen[31]; static int n = 0; static int32_t fixed = 0;
  const int want = sizeof(seen) / sizeof(seen[0]);
  if (n == want) return fixed;
  dma_clock_t s = clock_read(&g_spk_clk), m = clock_read(&g_mic_clk);
  int32_t v = (int32_t)(s.bufs * SPK_DMA_FRAMES - m.bufs * MIC_DMA_FRAMES) +
              (int32_t)((m.us - s.us) * (SAMPLE_RATE / 1000) / 1000);
  int i = n++;
  for (; i > 0 && seen[i - 1] > v; i--) seen[i] = seen[i - 1];
  seen[i] = v;
  fixed = seen[n / 2];
  if (n == want) ESP_LOGI("aec", "speaker/mic offset %ld samples (spread %ld)",
                          (long)fixed, (long)(seen[n - 1] - seen[0]));
  return fixed;
}

// The canceller starts out knowing nothing about the room, and what leaks through until it has
// heard some speech sounds like someone talking over us. Set once it's removing echo well.
static volatile bool g_aec_learned = false;

// How much echo is being removed, once a second while the speaker is talking.
static void aec_report(const int16_t *mic, const int16_t *ref, const int16_t *out, int n) {
  static double em = 0, er = 0, eo = 0; static int cnt = 0;
  for (int i = 0; i < n; i++) { em += mic[i] * mic[i]; er += ref[i] * ref[i]; eo += out[i] * out[i]; }
  if ((cnt += n) < SAMPLE_RATE) return;
  if (er / cnt > 100.0 * 100.0)
    ESP_LOGI("aec", "vol %.2f: mic %.0f dB, after cancelling %.0f dB (cut %.0f)", SPK_VOLUME,
             10 * log10(em / cnt + 1) - 90.3, 10 * log10(eo / cnt + 1) - 90.3,
             10 * log10((em + 1) / (eo + 1)));
  if (!g_aec_learned && er / cnt > 100.0 * 100.0) {
    static int heard = 0;   // give up waiting after 8 s of playback, or barge-in might never work
    if (em > eo * 300 || ++heard >= 8) {   // 25 dB
      g_aec_learned = true;
      ESP_LOGI("aec", "learned the room; talking over a reply now works");
    }
  }
  em = er = eo = 0; cnt = 0;
}
#endif

// Clean mic audio, on its way to the wake word engine and the server.
static void mic_out(int16_t *pcm, size_t n) {
  static int16_t aud[AUD0_SAMPLES];
  static size_t  aud_fill = 0;

  for (size_t i = 0; i < n; i++) {
    int32_t v = (int32_t)(pcm[i] * MIC_GAIN);
    pcm[i] = v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
  }
  debug_udp_send(pcm, n);   // exactly what the wake-word engine sees

  if (g_wake_active) {
    if (g_wake_reset_req.exchange(false)) g_wake.reset();
    bool detected = g_wake.feed(pcm, n);
    float prob = g_wake.probability();
    if (prob > 0.3f) ESP_LOGI("wake", "Detection probability: %.3f", prob);
    if (detected) {
      uint8_t evt = EVT_WAKE;
      xQueueSend(g_evt_q, &evt, 0);
    }
  }

  bool hold = false;
#if AEC_ENABLED
  hold = g_playing && !g_aec_learned;
#endif
  if (!g_mic_streaming || g_sock < 0 || hold) { aud_fill = 0; return; }
  for (size_t off = 0; off < n;) {
    size_t take = n - off < AUD0_SAMPLES - aud_fill ? n - off : AUD0_SAMPLES - aud_fill;
    memcpy(aud + aud_fill, pcm + off, take * sizeof(int16_t));
    aud_fill += take; off += take;
    if (aud_fill == AUD0_SAMPLES) {
      send_frame("AUD0", (uint8_t *)aud, AUD0_SAMPLES * sizeof(int16_t));
      aud_fill = 0;
    }
  }
}

static void mic_task(void *) {
  static int32_t raw[MIC_CHUNK * 2];   // stereo slots; the INMP441 is on the left
  uint32_t lost_seen = 0, zeros = 0;

#if AEC_ENABLED
  aec_handle_t *aec = aec_create(SAMPLE_RATE, 4, 1, AEC_MODE_FD_HIGH_PERF);
  if (!aec) { ESP_LOGE("aec", "aec_create failed"); abort(); }
  aec_set_nlp_level(aec, (aec_nlp_level_t)0);   // gentlest: more would muffle people talking over us
  const int frame = aec_get_chunksize(aec);
  auto buf = [&]() { return (int16_t *)heap_caps_aligned_calloc(16, frame, sizeof(int16_t), MALLOC_CAP_INTERNAL); };
  int16_t *pcm = buf(), *ref = buf(), *clean = buf();
  if (!pcm || !ref || !clean) { ESP_LOGE("aec", "out of memory"); abort(); }
  uint32_t captured = 0;               // mic-stream position of the next frame's first sample
#else
  const int frame = MIC_CHUNK;
  static int16_t pcm[MIC_CHUNK];
#endif
  int fill = 0;

  i2s_channel_enable(g_mic_chan);
  for (;;) {
    size_t br = 0;
    size_t want = (size_t)(frame - fill) < MIC_CHUNK ? frame - fill : MIC_CHUNK;
    esp_err_t e = i2s_channel_read(g_mic_chan, raw, want * 2 * sizeof(int32_t), &br, pdMS_TO_TICKS(200));
    if (br == 0) { if (e != ESP_OK) ESP_LOGW("mic", "no audio: %s", esp_err_to_name(e)); continue; }
    size_t n = br / sizeof(int32_t) / 2;
    bool silent = true;
    for (size_t i = 0; i < n; i++) {
      pcm[fill + i] = (int16_t)(raw[i * 2] >> 16);
      if (raw[i * 2]) silent = false;
    }
    fill += n;
    if (!silent) zeros = 0;
    else if (++zeros == 100) ESP_LOGW("mic", "only zeros from the microphone");
    if (fill < frame) continue;
    fill = 0;

#if AEC_ENABLED
    // Buffers the driver overwrote before we read them (we were busy) move us along the stream.
    uint32_t lost = clock_read(&g_mic_clk).lost;
    if (lost != lost_seen) {
      ESP_LOGW("mic", "%lu mic buffers missed", (unsigned long)(lost - lost_seen));
      captured += (lost - lost_seen) * MIC_DMA_FRAMES;
      lost_seen = lost;
    }
    uint32_t at = captured + (uint32_t)stream_offset() + AEC_REF_LEAD;
    for (int i = 0; i < frame; i++) ref[i] = g_ref[(at + i) % REF_RING];
    captured += frame;
    aec_process(aec, pcm, ref, clean);
    aec_report(pcm, ref, clean, frame);
    mic_out(clean, frame);
#else
    (void)lost_seen;
    mic_out(pcm, frame);
#endif
  }
}

// ═════════════════════════════════════════════════════════════════════════════
// Wi-Fi
// ═════════════════════════════════════════════════════════════════════════════

static EventGroupHandle_t g_wifi_eg;
#define WIFI_CONNECTED_BIT BIT0

static void wifi_event_handler(void *, esp_event_base_t base,
                                int32_t id, void *data) {
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
    ESP_LOGI(TAG, "[wifi] Connecting to '%s'...", WIFI_SSID);
    esp_wifi_connect();
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    wifi_event_sta_disconnected_t *d = (wifi_event_sta_disconnected_t *)data;
    xEventGroupClearBits(g_wifi_eg, WIFI_CONNECTED_BIT);
    ESP_LOGW(TAG, "[wifi] Disconnected (reason %d). Retrying in 5s...", d->reason);
    vTaskDelay(pdMS_TO_TICKS(5000));
    ESP_LOGI(TAG, "[wifi] Reconnecting to '%s'...", WIFI_SSID);
    esp_wifi_connect();
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
    ESP_LOGI(TAG, "[wifi] Connected! IP: " IPSTR, IP2STR(&e->ip_info.ip));
    xEventGroupSetBits(g_wifi_eg, WIFI_CONNECTED_BIT);
  }
}

static void wifi_init() {
  g_wifi_eg = xEventGroupCreate();
  esp_netif_init();
  esp_event_loop_create_default();
  esp_netif_create_default_wifi_sta();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  esp_wifi_init(&cfg);
  esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL);
  esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL);

  wifi_config_t wc = {};
  strncpy((char *)wc.sta.ssid,     WIFI_SSID, sizeof(wc.sta.ssid) - 1);
  strncpy((char *)wc.sta.password, WIFI_PASS, sizeof(wc.sta.password) - 1);
  esp_wifi_set_mode(WIFI_MODE_STA);
  esp_wifi_set_config(WIFI_IF_STA, &wc);

  ESP_LOGI(TAG, "[wifi] Starting — SSID: '%s'", WIFI_SSID);
  esp_wifi_start();
  esp_wifi_set_ps(WIFI_PS_NONE);   // mains powered: no Wi-Fi naps, so fewer drops and less delay

  int attempts = 0;
  while (true) {
    EventBits_t bits = xEventGroupWaitBits(g_wifi_eg, WIFI_CONNECTED_BIT,
                                            false, true, pdMS_TO_TICKS(10000));
    if (bits & WIFI_CONNECTED_BIT) break;
    attempts++;
    ESP_LOGW(TAG, "[wifi] Still waiting for '%s'... (attempt %d)", WIFI_SSID, attempts);
  }
}

// ═════════════════════════════════════════════════════════════════════════════
// Connection lifecycle
// ═════════════════════════════════════════════════════════════════════════════

static bool wifi_up() {
  return xEventGroupGetBits(g_wifi_eg) & WIFI_CONNECTED_BIT;
}

// connect() with a time limit; leaves the socket non-blocking.
static bool connect_timeout(int sock, const struct sockaddr_in *addr) {
  fcntl(sock, F_SETFL, fcntl(sock, F_GETFL, 0) | O_NONBLOCK);
  if (connect(sock, (const struct sockaddr *)addr, sizeof(*addr)) == 0) return true;
  if (errno != EINPROGRESS) return false;
  fd_set wr;
  FD_ZERO(&wr);
  FD_SET(sock, &wr);
  struct timeval tv = { .tv_sec = CONNECT_TIMEOUT_MS / 1000,
                        .tv_usec = (CONNECT_TIMEOUT_MS % 1000) * 1000 };
  if (select(sock + 1, NULL, &wr, NULL, &tv) <= 0) return false;
  int err = 0;
  socklen_t len = sizeof(err);
  return getsockopt(sock, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0;
}

static bool connect_to_server() {
  if (!wifi_up()) {
    ESP_LOGI(TAG, "Waiting for Wi-Fi...");
    xEventGroupWaitBits(g_wifi_eg, WIFI_CONNECTED_BIT, false, true, portMAX_DELAY);
    g_reconnect_ms = RECONNECT_MIN_MS;
  }
  ESP_LOGI(TAG, "Connecting to %s:%d...", SERVER_HOST, SERVER_PORT);
  struct hostent *he = gethostbyname(SERVER_HOST);
  if (!he) return false;

  int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (sock < 0) return false;

  struct sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port   = htons(SERVER_PORT);
  memcpy(&addr.sin_addr, he->h_addr, sizeof(addr.sin_addr));

  if (!connect_timeout(sock, &addr)) { close(sock); return false; }

  // Keepalive: without it, a connection that dies while idle is never noticed.
  int one = 1, idle = KEEPALIVE_IDLE_S, intvl = KEEPALIVE_INTVL_S, cnt = KEEPALIVE_CNT;
  setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  if (setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one)) != 0 ||
      setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle)) != 0 ||
      setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl)) != 0 ||
      setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt)) != 0)
    ESP_LOGW(TAG, "Could not turn on TCP keepalive: errno=%d", errno);

  g_conn_broken = false;
  g_sock = sock;

  char helo[256];
  int n = snprintf(helo, sizeof(helo),
                   "{\"id\":\"%s\",\"name\":\"%s\",\"features\":{\"echo_cancelling\":%s}}",
                   ENDPOINT_ID, FRIENDLY_NAME, AEC_ENABLED ? "true" : "false");
  if (!send_frame("HELO", (uint8_t *)helo, n)) {
    close(g_sock); g_sock = -1; return false;
  }
  ESP_LOGI(TAG, "Registered as '%s'", ENDPOINT_ID);
  g_reconnect_ms = RECONNECT_MIN_MS;
  reset_frame_state();
  return true;
}

static void disconnect() {
  g_mic_streaming  = false;
  g_wake_active    = false;
  g_conn_broken    = true;    // stops new sends; one in progress gives up within SEND_TIMEOUT_MS
  xSemaphoreTake(g_sock_mutex, portMAX_DELAY);   // never close it under mic_task's send
  if (g_sock >= 0) { close(g_sock); g_sock = -1; }
  xSemaphoreGive(g_sock_mutex);
  g_session        = false;
  g_discard_tts    = false;
  g_pending_listen = false;
  g_pending_end    = false;
  g_hushed         = false;
  if (g_held_call) { free(g_held_call); g_held_call = NULL; }
  playback_flush();
  set_state(ST_DISCONNECTED);
  ESP_LOGW(TAG, "Disconnected. Retry in %.0f s", g_reconnect_ms / 1000.0f);
}

static void run_connection() {
  end_session();   // go IDLE, enable wake word
  g_last_event_ms = now_ms();

  while (g_sock >= 0) {
    // Socket rx
    if (!pump_socket()) { disconnect(); return; }

    // Connection health
    if (g_conn_broken) { disconnect(); return; }
    if (!wifi_up()) {
      ESP_LOGW(TAG, "Wi-Fi lost");
      disconnect(); return;
    }
    if (g_state == ST_WAITING && !g_pending_listen &&
        now_ms() - g_last_event_ms > WAKE_REPLY_MS) {
      ESP_LOGW(TAG, "No answer to WAKE; reconnecting");
      disconnect(); return;
    }

    // Pending listen: wait for playback to drain then open mic
    if (g_pending_listen && playback_idle()) {
      g_pending_listen = false;
      enter_listening();
    }

    // Conversation over and the last words have played
    if (g_pending_end && playback_idle()) {
      end_session();
      if (g_held_call) {
        uint8_t *text = g_held_call; g_held_call = NULL;
        if (g_held_call_len > 0) inbound_alert();
        start_session(text, g_held_call_len);
        free(text);
      }
    }


    // Wake events from mic task
    uint8_t evt;
    while (xQueueReceive(g_evt_q, &evt, 0) == pdTRUE) {
      if (evt != EVT_WAKE) continue;
      if (g_state == ST_IDLE) {
        ESP_LOGI(TAG, "Wake detected (avg=%.2f)", g_wake.probability());
        start_session(NULL, 0);
      } else if ((g_state == ST_SPEAKING || g_state == ST_THINKING) && g_session) {
        barge_in();
      }
    }

    // Session watchdog (still talking: a long reply isn't a silent server)
    if (g_playing && g_state == ST_SPEAKING) g_last_event_ms = now_ms();
    if (g_session && now_ms() - g_last_event_ms > SESSION_TIMEOUT_MS) {
      ESP_LOGW(TAG, "Session timeout");
      close_session();
    }

    led_update();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ═════════════════════════════════════════════════════════════════════════════
// app_main
// ═════════════════════════════════════════════════════════════════════════════

extern "C" void app_main() {
  // 5 s startup delay — gives time to open the serial monitor before boot logs scroll past
  for (int i = 5; i > 0; i--) {
    printf("Starting in %d...\n", i);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  // NVS (needed by Wi-Fi)
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase(); nvs_flash_init();
  }

  ESP_LOGI(TAG, "Kincony AS satellite starting (id='%s')", ENDPOINT_ID);
  ESP_LOGI(TAG, "Heap: %lu  PSRAM: %lu",
           (unsigned long)esp_get_free_heap_size(),
           (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

  // GPIO
  gpio_config_t io = {
    .pin_bit_mask = (1ULL << PIN_AMP_SD),
    .mode         = GPIO_MODE_OUTPUT,
    .pull_up_en   = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type    = GPIO_INTR_DISABLE,
  };
  gpio_config(&io);
  amp_enable(false);

  leds_init();
  led_update();

  i2s_init_mic();
  i2s_init_spk();

  g_evt_q     = xQueueCreate(16, sizeof(uint8_t));
  g_pcm_q     = xQueueCreate(256, sizeof(pcm_chunk_t));   // ~2 min, so HUSH is never stuck behind audio
  g_sock_mutex= xSemaphoreCreateMutex();
  g_ref       = (int16_t *)heap_caps_calloc(REF_RING, sizeof(int16_t), MALLOC_CAP_SPIRAM);
  if (!g_ref) { ESP_LOGE(TAG, "no PSRAM"); abort(); }

  // Wake engine
  if (!g_wake.begin()) {
    ESP_LOGE(TAG, "Wake engine init failed — halting");
    for (;;) { led_set_all(200,0,200); vTaskDelay(pdMS_TO_TICKS(200));
               led_off();              vTaskDelay(pdMS_TO_TICKS(200)); }
  }

  // Startup beeps (Pi client equivalent)
  beep(800, 0.12f, 0.3f); silence_ms(80); beep(400, 0.12f, 0.3f);
#if AEC_ENABLED
  learning_whoosh();
#endif

  // Tasks — both pinned to core 1, leaving core 0 for Wi-Fi + main loop
  xTaskCreatePinnedToCore(playback_task, "playback", 4096, NULL, 10, NULL, 1);
  xTaskCreatePinnedToCore(mic_task,      "mic",      16384, NULL,  5, NULL, 1);

  wifi_init();
  debug_udp_init();

  // Main loop: connect → run → reconnect
  for (;;) {
    if (!connect_to_server()) {
      ESP_LOGW(TAG, "Connection failed. Retry in %.0f s", g_reconnect_ms / 1000.0f);
      vTaskDelay(pdMS_TO_TICKS((uint32_t)g_reconnect_ms));
      g_reconnect_ms = g_reconnect_ms * 2 < RECONNECT_MAX_MS ? g_reconnect_ms * 2 : RECONNECT_MAX_MS;
      continue;
    }
    run_connection();
    vTaskDelay(pdMS_TO_TICKS((uint32_t)g_reconnect_ms));
  }
}