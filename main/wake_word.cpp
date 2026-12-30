// microWakeWord inference — ESP-IDF build.
// Identical logic to the Arduino version; only logging and the embedded-file
// symbol differ (IDF uses _binary_<name>_start / _end via EMBED_FILES).

#include "wake_word.h"
#include "config.h"

#include <esp_log.h>
#include <cmath>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_resource_variable.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/schema/schema_generated.h"
#include "frontend.h"
#include "frontend_util.h"

static const char *TAG = "wake";

// IDF EMBED_FILES symbol (declared in CMakeLists.txt EMBED_FILES hey_supernova.tflite)
extern const uint8_t g_model_start[] asm("_binary_hey_supernova_tflite_start");
extern const uint8_t g_model_end[]   asm("_binary_hey_supernova_tflite_end");

static const int   kSampleRate   = 16000;
static const int   kFeatureCount = 40;
static const int   kStepSamples  = kSampleRate * WW_FEATURE_STEP_MS / 1000;  // 160
// Per kahrendt/microwakeword training dataset docs: raw uint16 frontend
// output must be multiplied by this factor before quantizing — it is the
// documented feature-scale conversion the model was trained against, not
// an arbitrary constant.
static const float kFeatureScale = 0.0390625f;

static FrontendConfig fe_config;
static FrontendState  fe_state;

alignas(16) static uint8_t tensor_arena[WW_TENSOR_ARENA_SIZE];

static const tflite::Model      *model       = nullptr;
static tflite::MicroInterpreter *interpreter = nullptr;
static TfLiteTensor             *input       = nullptr;
static TfLiteTensor             *output      = nullptr;

static tflite::MicroMutableOpResolver<20> op_resolver;

static int16_t step_buf[kStepSamples];
static size_t  step_fill = 0;

static float  prob_window[WW_SLIDING_WINDOW];
static size_t prob_idx   = 0;
static size_t prob_count = 0;

static uint32_t last_detection_ms = 0;
static uint32_t ignore_until_ms   = 0;

static bool registerOps() {
  if (op_resolver.AddCallOnce()       != kTfLiteOk) return false;
  if (op_resolver.AddVarHandle()      != kTfLiteOk) return false;
  if (op_resolver.AddReadVariable()   != kTfLiteOk) return false;
  if (op_resolver.AddAssignVariable() != kTfLiteOk) return false;
  if (op_resolver.AddConv2D()         != kTfLiteOk) return false;
  if (op_resolver.AddDepthwiseConv2D()!= kTfLiteOk) return false;
  if (op_resolver.AddFullyConnected() != kTfLiteOk) return false;
  if (op_resolver.AddAveragePool2D()  != kTfLiteOk) return false;
  if (op_resolver.AddMaxPool2D()      != kTfLiteOk) return false;
  if (op_resolver.AddReshape()        != kTfLiteOk) return false;
  if (op_resolver.AddSoftmax()        != kTfLiteOk) return false;
  if (op_resolver.AddLogistic()       != kTfLiteOk) return false;
  if (op_resolver.AddMul()            != kTfLiteOk) return false;
  if (op_resolver.AddAdd()            != kTfLiteOk) return false;
  if (op_resolver.AddMean()           != kTfLiteOk) return false;
  if (op_resolver.AddStridedSlice()   != kTfLiteOk) return false;
  if (op_resolver.AddConcatenation()  != kTfLiteOk) return false;
  if (op_resolver.AddPad()            != kTfLiteOk) return false;
  if (op_resolver.AddQuantize()       != kTfLiteOk) return false;
  if (op_resolver.AddSplitV()         != kTfLiteOk) return false;
  return true;
}

bool WakeWordEngine::begin() {
  FrontendFillConfigWithDefaults(&fe_config);
  fe_config.window.size_ms                        = 30;
  fe_config.window.step_size_ms                   = WW_FEATURE_STEP_MS;
  fe_config.filterbank.num_channels               = kFeatureCount;
  fe_config.filterbank.lower_band_limit           = 125.0f;
  fe_config.filterbank.upper_band_limit           = 7500.0f;
  fe_config.noise_reduction.smoothing_bits        = 10;
  fe_config.noise_reduction.even_smoothing        = 0.025f;
  fe_config.noise_reduction.odd_smoothing         = 0.06f;
  fe_config.noise_reduction.min_signal_remaining  = 0.05f;
  fe_config.pcan_gain_control.enable_pcan         = 1;
  fe_config.pcan_gain_control.strength            = 0.95f;
  fe_config.pcan_gain_control.offset              = 80.0f;
  fe_config.pcan_gain_control.gain_bits           = 21;
  fe_config.log_scale.enable_log                  = 1;
  fe_config.log_scale.scale_shift                 = 6;

  if (!FrontendPopulateState(&fe_config, &fe_state, kSampleRate)) {
    ESP_LOGE(TAG, "Frontend init failed");
    return false;
  }

  model = tflite::GetModel(g_model_start);
  if (model->version() != TFLITE_SCHEMA_VERSION) {
    ESP_LOGE(TAG, "Schema mismatch: model %lu vs %d",
             (unsigned long)model->version(), TFLITE_SCHEMA_VERSION);
    return false;
  }
  if (!registerOps()) {
    ESP_LOGE(TAG, "Op registration failed");
    return false;
  }

  // microWakeWord streaming models use VAR_HANDLE/ReadVariable/AssignVariable
  // for RNN state — MicroResourceVariables must be passed to the interpreter.
  // The sliding-window model typically has 1-4 resource variables.
  static uint8_t resource_arena[1024];
  static tflite::MicroAllocator* resource_allocator =
      tflite::MicroAllocator::Create(resource_arena, sizeof(resource_arena));
  static tflite::MicroResourceVariables* resource_vars =
      tflite::MicroResourceVariables::Create(resource_allocator, 8);

  static tflite::MicroInterpreter static_interp(
      model, op_resolver, tensor_arena, WW_TENSOR_ARENA_SIZE, resource_vars);
  interpreter = &static_interp;

  if (interpreter->AllocateTensors() != kTfLiteOk) {
    ESP_LOGE(TAG, "AllocateTensors failed — increase WW_TENSOR_ARENA_SIZE");
    return false;
  }
  input  = interpreter->input(0);
  output = interpreter->output(0);

  // ────────── DIAGNOSTICS ──────────
  if (input != nullptr && output != nullptr) {
    ESP_LOGI(TAG, "Input tensor shape: [%d] scale=%.6f zp=%d", 
            input->dims->size, input->params.scale, input->params.zero_point);
    ESP_LOGI(TAG, "Output tensor shape: [%d] scale=%.6f zp=%d", 
            output->dims->size, output->params.scale, output->params.zero_point);

    // Calculate total elements across all dimensions (1 * 3 * 40 = 120)
    size_t total_elements = 1;
    for (int i = 0; i < input->dims->size; i++) {
        total_elements *= input->dims->data[i];
    }
    size_t input_bytes = total_elements * sizeof(int8_t);
    
    ESP_LOGI(TAG, "Expected feature count per frame: %d, Total Input capacity: %zu bytes", kFeatureCount, input_bytes);

    ESP_LOGI(TAG, "Input dims count: %d", input->dims->size);
    for (int i = 0; i < input->dims->size; i++) {
        ESP_LOGI(TAG, "Input Dim[%d] = %d", i, input->dims->data[i]);
    }
  } 
  else {
      ESP_LOGE(TAG, "input or output pointer is NULL after AllocateTensors!");
  }

  ESP_LOGI(TAG, "Model loaded: %u bytes, arena %u/%u, scale=%.6f zp=%d",
           (unsigned)(g_model_end - g_model_start),
           (unsigned)interpreter->arena_used_bytes(),
           WW_TENSOR_ARENA_SIZE,
           input->params.scale, (int)input->params.zero_point);
  reset();
  return true;
}

void WakeWordEngine::reset() {
  FrontendReset(&fe_state);
  step_fill  = 0;
  prob_idx   = 0;
  prob_count = 0;
  last_avg_  = 0.0f;
  ignore_until_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) + 1000;
}

bool WakeWordEngine::processStep() {
  size_t num_read = 0;
  FrontendOutput fe_out =
      FrontendProcessSamples(&fe_state, step_buf, kStepSamples, &num_read);
  if (fe_out.size == 0) return false;

  // Log raw frontend output to verify features are not all zeros
  //float first_val = fe_out.values[0];
  //float last_val = fe_out.values[fe_out.size - 1];
  //ESP_LOGI(TAG, "Frontend: read=%zu size=%zu range=[%.2f, %.2f]", 
  //         num_read, fe_out.size, first_val, last_val);

  
  // Debug logging removed after fixing WW_FEATURE_STEP_MS (see config.h).
  // Uncomment this block if you ever need to inspect the raw frontend
  // output again — it dumps min/max and the full 40-value feature vector
  // every ~200ms, which is what let us catch the step-size bug.
  //
  // {
  //   static uint32_t last_feat_log_ms = 0;
  //   uint32_t now_dbg = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
  //   if (now_dbg - last_feat_log_ms >= 200) {
  //     last_feat_log_ms = now_dbg;
  //     uint16_t fmin = 65535, fmax = 0;
  //     for (size_t i = 0; i < fe_out.size; i++) {
  //       if (fe_out.values[i] < fmin) fmin = fe_out.values[i];
  //       if (fe_out.values[i] > fmax) fmax = fe_out.values[i];
  //     }
  //     ESP_LOGI(TAG, "[t=%6.1fs] raw feature range: [%u, %u]  num_read=%zu  size=%zu",
  //              now_dbg / 1000.0f, fmin, fmax, num_read, fe_out.size);
  //   }
  // }

  // ────────── SAFE SCALE CHECK ──────────
  float current_scale = input->params.scale;
  if (current_scale <= 0.0f) {
      // Fallback value for microWakeWord INT8 audio features if scale metadata is missing/0
      current_scale = 0.0390625f; 
  }
  const float inv_scale = 1.0f / current_scale;
  const int   zp        = input->params.zero_point;
  int8_t     *in        = input->data.int8;

  // ────────── SLIDING WINDOW BUFFER SHIFT ──────────
  // The tensor holds 3 frames of 40 features (120 bytes total).
  // Shift older frames back: Move Frame 1 to Frame 0, and Frame 2 to Frame 1.
  // This frees up the last slot (Frame 2) for our brand new data.
  memmove(in, in + kFeatureCount, (3 - 1) * kFeatureCount * sizeof(int8_t));

  // Point to the beginning of the 3rd frame slot (offset index 80)
  int8_t *new_frame_ptr = in + ((3 - 1) * kFeatureCount);

  // ────────── QUANTIZE FRONTEND FEATURES ──────────
  // fe_out.values[i] is a raw uint16_t from the TFLite audio frontend.
  // Per the official microWakeWord training dataset docs (kahrendt/
  // microwakeword on Hugging Face): "These features are not scaled or
  // converted to float. To do so, multiply by a factor of 0.0390625
  // after casting to a float." This is NOT an arbitrary/leftover
  // constant — it's the documented conversion factor the model was
  // actually trained against, and removing it (as we did two revisions
  // ago) was a mistake: it made prob() go from a noisy ~0.5 (reading
  // adjacent memory, a separate bug) to a near-zero floor, because the
  // model was seeing genuinely out-of-distribution feature values.
  // Verified against real measured feature range (0-~600 on this
  // hardware) that this scaling does NOT saturate against this model's
  // input scale (0.101961) — quantized values land in a sane -128..127
  // spread, not pinned at either extreme.
  for (size_t i = 0; i < fe_out.size && i < (size_t)kFeatureCount; i++) {
    float f = (float)fe_out.values[i] * kFeatureScale;
    int   q = (int)roundf(f * inv_scale) + zp;
    new_frame_ptr[i] = (int8_t)((q < -128) ? -128 : (q > 127) ? 127 : q);
  }

  // ────────── RUN INFERENCE ──────────
  if (interpreter->Invoke() != kTfLiteOk) {
      ESP_LOGE(TAG, "Interpreter Invoke failed");
      return false;
  }

  // ────────── READ MODEL OUTPUT ──────────
  // Confirmed via direct .tflite inspection: this model's real output
  // tensor is shape [1, 1] — a single sigmoid probability, uint8,
  // scale=0.00390625, zero_point=0. (The earlier "Output tensor shape: [2]"
  // boot log was dims->size, i.e. "2 dimensions" [1,1], not "2 classes" —
  // that misread sent us down a path of reading a second, nonexistent
  // output element, which was really just adjacent memory.)
  float prob;
  if (output->type == kTfLiteInt8) {
    prob = ((float)output->data.int8[0] - output->params.zero_point) *
           output->params.scale;
  } else {
    prob = ((float)output->data.uint8[0] - output->params.zero_point) *
           output->params.scale;
  }

  // Throttled prob logging removed after fixing WW_FEATURE_STEP_MS.
  // Uncomment to watch live probability again:
  // static uint32_t last_log_ms = 0;
  // uint32_t now_ms_dbg = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
  // if (now_ms_dbg - last_log_ms >= 200) {
  //   last_log_ms = now_ms_dbg;
  //   ESP_LOGI(TAG, "[t=%6.1fs] prob=%.4f", now_ms_dbg / 1000.0f, prob);
  // }

  prob_window[prob_idx] = prob;
  prob_idx = (prob_idx + 1) % WW_SLIDING_WINDOW;
  if (prob_count < WW_SLIDING_WINDOW) prob_count++;

  float sum = 0.0f;
  for (size_t i = 0; i < prob_count; i++) sum += prob_window[i];
  last_avg_ = sum / (float)prob_count;

  uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
  if (prob_count == WW_SLIDING_WINDOW &&
      last_avg_ >= WW_PROBABILITY_CUTOFF &&
      now >= ignore_until_ms &&
      now - last_detection_ms >= WW_REFRACTORY_MS) {
    last_detection_ms = now;
    return true;
  }
  return false;
}

bool WakeWordEngine::feed(const int16_t *samples, size_t n) {
  bool detected = false;
  while (n) {
    size_t take = (n < (size_t)(kStepSamples - (int)step_fill))
                      ? n : (size_t)(kStepSamples - (int)step_fill);
    memcpy(step_buf + step_fill, samples, take * sizeof(int16_t));
    step_fill += take;
    samples   += take;
    n         -= take;
    if (step_fill == (size_t)kStepSamples) {
      step_fill = 0;
      if (processStep()) detected = true;
    }
  }
  return detected;
}