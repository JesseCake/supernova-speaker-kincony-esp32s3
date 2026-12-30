# Supernova Satellite — Kincony AS (ESP-IDF)

ESP-IDF firmware (no Arduino layer) that turns a Kincony AS (ESP32-S3) into a voice speaker:
on-device wake word, echo cancelling so you can talk over a reply, and a simple TCP link to a
Supernova voice server.

## Why ESP-IDF
- TFLM requires `-fno-exceptions`; Arduino enables exceptions by default
- esp-tflite-micro is a native IDF component — it just works here
- Two independent I2S buses, PSRAM, RMT LEDs all have stable ESP-IDF APIs
- No fetch scripts, no vendoring, no patching

## Dependencies (IDF Component Manager — automatic on first build)
- `espressif/esp-tflite-micro` — TensorFlow Lite Micro (Apache 2.0)
- `espressif/esp-sr` — echo cancelling (Espressif MIT licence: only for use on Espressif chips)
- `espressif/led_strip` — WS2812/SK6812 RMT driver (Apache 2.0)
- `espmicrospeechfeatures` (git) — spectrogram frontend (Apache 2.0)

## Setup
Needs [PlatformIO](https://platformio.org/).

1. Copy `main/secrets.example.h` to `main/secrets.h` and fill in your Wi-Fi and server address.
   Git ignores `secrets.h`.
2. Set the speaker's id and name in `main/config.h`, plus the volume if you like
3. `pio run -t upload && pio device monitor`

The wake word is "Hey Supernova" (`main/hey_supernova.tflite`, a microWakeWord model). To use
another one, replace that file and check the `WW_` settings in `config.h`.

First build downloads components and takes a few minutes.

## Behaviour
- "Hey Supernova" while IDLE → WAKE → session starts
- Talk over a reply → the server hears it through the echo cancelling, sends HUSH, and the speaker
  stops at once. (With `AEC_ENABLED 0`, saying "Hey Supernova" interrupts instead, with INT0.)
- At startup it plays a soft 3-second whoosh, so the echo cancelling can learn the room
- No button, no BYE0 — hang-up by voice / server / 60s idle timeout
- CALL → cassette-tone alert → WAKE echo
- Frames: HELO WAKE MIC1 AUD0 INT0 / RDY0 TTS0 BEEP THNK CLOS CALL HUSH

## LED colours
- Blinking red: disconnected / reconnecting
- Dim white: IDLE (listening for wake word)
- Yellow: WAITING (WAKE sent)
- Blue: LISTENING (mic streaming)
- Purple: THINKING
- Green: SPEAKING
- Orange: CLOSING

## Licence
MIT, see [LICENSE](LICENSE). The libraries above are downloaded at build time and keep their own licences.
