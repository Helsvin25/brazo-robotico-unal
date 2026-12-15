#include <Arduino.h>
#include "esp_camera.h"
#include "model_fasteners_int8.h"

#include <Chirale_TensorFlowLite.h>
#include "tensorflow/lite/micro/all_ops_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"

// Pinout exacto de tu placa ESP32-S3-WROOM CAM (OV3660)
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     15
#define SIOD_GPIO_NUM     4
#define SIOC_GPIO_NUM     5
#define Y9_GPIO_NUM       16
#define Y8_GPIO_NUM       17
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       12
#define Y5_GPIO_NUM       10
#define Y4_GPIO_NUM       8
#define Y3_GPIO_NUM       9
#define Y2_GPIO_NUM       11
#define VSYNC_GPIO_NUM    6
#define HREF_GPIO_NUM     7
#define PCLK_GPIO_NUM     13

const char* CLASSES[] = {
  "1_tuerca",
  "2_tornillo",
  "3_arandela",
  "4_resorte",
  "5_fondo"
};
const int NUM_CLASSES = 5;

constexpr int kTensorArenaSize = 220 * 1024;
uint8_t* tensor_arena = nullptr;
uint16_t* frame_96_rgb565 = nullptr;

tflite::AllOpsResolver resolver;
const tflite::Model* model = nullptr;
tflite::MicroInterpreter* interpreter = nullptr;
TfLiteTensor* input = nullptr;
TfLiteTensor* output = nullptr;

const uint8_t SYNC_BYTES[2] = {0xAA, 0x55};

bool initCameraOV3660() {
  if (!psramFound()) return false;

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;          // Igual que mod1
  config.frame_size   = FRAMESIZE_QVGA;    // 320x240 nitido para OV3660
  config.pixel_format = PIXFORMAT_RGB565;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.fb_count     = 2;

  if (esp_camera_init(&config) != ESP_OK) return false;

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 1); // Misma orientacion que mod1
  }

  // Estabilizar exposicion y balance de blancos (AEC/AWB)
  for (int i = 0; i < 4; i++) {
    camera_fb_t* warm = esp_camera_fb_get();
    if (warm) esp_camera_fb_return(warm);
    delay(40);
  }
  return true;
}

void setup() {
  Serial.begin(921600);
  delay(1500);

  if (!initCameraOV3660()) {
    while (true) delay(1000);
  }

  // Usar SRAM interna rapida si hay espacio; si no, PSRAM
  tensor_arena = (uint8_t*)heap_caps_aligned_alloc(16, kTensorArenaSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!tensor_arena) {
    tensor_arena = (uint8_t*)heap_caps_aligned_alloc(16, kTensorArenaSize, MALLOC_CAP_SPIRAM);
  }
  frame_96_rgb565 = (uint16_t*)heap_caps_malloc(96 * 96 * sizeof(uint16_t), MALLOC_CAP_SPIRAM);

  model = tflite::GetModel(model_fasteners_int8_tflite);
  static tflite::MicroInterpreter static_interpreter(
      model, resolver, tensor_arena, kTensorArenaSize);
  interpreter = &static_interpreter;

  if (interpreter->AllocateTensors() != kTfLiteOk) {
    while (true) delay(1000);
  }

  input = interpreter->input(0);
  output = interpreter->output(0);
}

void loop() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return;

  unsigned long t0 = millis();

  // Recorte central 192x192 dentro de QVGA (320x240) + reduccion suave 2x2 -> 96x96
  const int src_w = 320;
  const int offset_x = (320 - 192) / 2; // 64
  const int offset_y = (240 - 192) / 2; // 24

  uint16_t* src = (uint16_t*)fb->buf;
  int8_t* input_data = input->data.int8;

  for (int y = 0; y < 96; y++) {
    int sy = offset_y + y * 2;
    for (int x = 0; x < 96; x++) {
      int sx = offset_x + x * 2;

      // Promedio de bloque 2x2 para eliminar aliasing
      uint32_t r_sum = 0, g_sum = 0, b_sum = 0;
      for (int dy = 0; dy < 2; dy++) {
        for (int dx = 0; dx < 2; dx++) {
          uint16_t px = __builtin_bswap16(src[(sy + dy) * src_w + (sx + dx)]);
          r_sum += ((px >> 11) & 0x1F) << 3;
          g_sum += ((px >> 5)  & 0x3F) << 2;
          b_sum += (px & 0x1F) << 3;
        }
      }

      uint8_t r = r_sum >> 2;
      uint8_t g = g_sum >> 2;
      uint8_t b = b_sum >> 2;

      int idx = y * 96 + x;
      input_data[idx * 3 + 0] = (int8_t)(r - 128);
      input_data[idx * 3 + 1] = (int8_t)(g - 128);
      input_data[idx * 3 + 2] = (int8_t)(b - 128);

      // Guardar tambien en RGB565 limpio para enviarlo al visor
      uint16_t clean_px = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
      frame_96_rgb565[idx] = __builtin_bswap16(clean_px);
    }
  }

  esp_camera_fb_return(fb);

  // Ejecutar inferencia TinyML en el ESP32-S3
  if (interpreter->Invoke() != kTfLiteOk) return;

  int best_idx = 0;
  int8_t max_val = output->data.int8[0];
  for (int i = 1; i < NUM_CLASSES; i++) {
    if (output->data.int8[i] > max_val) {
      max_val = output->data.int8[i];
      best_idx = i;
    }
  }

  float prob = (max_val - output->params.zero_point) * output->params.scale * 100.0f;
  uint8_t conf_u8 = (uint8_t)constrain((int)prob, 0, 100);
  uint16_t dt = (uint16_t)(millis() - t0);

  uint8_t header[6] = {
    SYNC_BYTES[0],
    SYNC_BYTES[1],
    (uint8_t)best_idx,
    conf_u8,
    (uint8_t)(dt & 0xFF),
    (uint8_t)((dt >> 8) & 0xFF)
  };

  Serial.write(header, 6);
  Serial.write((uint8_t*)frame_96_rgb565, 96 * 96 * 2);
  delay(20);
}