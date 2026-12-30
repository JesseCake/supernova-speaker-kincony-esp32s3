#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// Supernova Kincony AS satellite — user configuration
// ─────────────────────────────────────────────────────────────────────────────

// ── Private settings: Wi-Fi and server address ───────────────────────────────
// Kept in secrets.h, which git ignores, so they can't be published by accident.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy main/secrets.example.h to main/secrets.h and fill in your own settings"
#endif

// --- UDP Audio Debug Streaming Config ---
// Raw PCM tap of exactly what the wake-word engine sees, fired unconditionally
// from mic_task(). This is separate from the AUD0/TCP session audio path
// and lets you dump what the mic is actually producing to disk for inspection.
// Set to 1 and rebuild if you need to capture audio again.
#define STREAM_AUDIO_ENABLED    0
#define DEBUG_AUDIO_IP          "192.168.1.50"   // <-- set to your computer's LAN IP
#define DEBUG_AUDIO_PORT        5001

// ── Supernova voice server ───────────────────────────────────────────────────
#define SERVER_PORT     10400            // voice_server port from config.yaml

// ── Identity ─────────────────────────────────────────────────────────────────
#define ENDPOINT_ID     "kincony-speaker"
#define FRIENDLY_NAME   "Studio Speaker"

// ── Wake word (must match hey_supernova.json manifest exactly) ────────────────
#define WW_PROBABILITY_CUTOFF   0.50f   // raise toward 0.7-0.8 if false triggers
#define WW_SLIDING_WINDOW       5
// Confirmed correct: this model (hey_supernova.tflite, from
// microwakeword.com) was trained with a 20ms feature step, per
// microwakeword.com's own documentation — despite the manifest's
// feature_step_size:10 field. Changing this back to 10 will break
// wake-word detection (verified).
#define WW_FEATURE_STEP_MS      20
#define WW_TENSOR_ARENA_SIZE    60000
#define WW_REFRACTORY_MS        2000    // min ms between detections

// Wake word during SPEAKING/THINKING fires INT0 barge-in
#define WW_BARGE_IN             (!AEC_ENABLED)   // with echo cancelling, just talk over it

// ── Audio tuning ─────────────────────────────────────────────────────────────
#define MIC_GAIN        3.0f    // INMP441 is quiet; 3-6 is typical. Applied after echo cancelling
#define SPK_VOLUME      0.25f   // 0.0-1.0. Louder distorts more, which echo cancelling can't remove

// ── Echo cancelling (ESP-SR) ─────────────────────────────────────────────────
// Removes the speaker's own voice from the mic, so talking over a reply stops it.
#define AEC_ENABLED     1
#define AEC_REF_LEAD    16      // samples the reference runs ahead, to allow for timing jitter

// ── Session ──────────────────────────────────────────────────────────────────
#define SESSION_TIMEOUT_MS  60000

// ── LEDs ─────────────────────────────────────────────────────────────────────
#define LED_BRIGHTNESS  50      // 0-255
