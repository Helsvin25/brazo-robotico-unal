#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include "esp_camera.h"

// =========================================================
// CONFIGURACIÓN DE RED WI-FI (SoftAP creado por el S3-CAM)
// =========================================================
const char* AP_SSID     = "CAM_SENSOR_P4";
const char* AP_PASS     = "vision1234";
const uint16_t TCP_PORT = 8080;

// Pinout ESP32-S3 N16R8 CAM (Sensor OV3660)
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

WiFiServer tcpServer(TCP_PORT);

bool initSensorOV3660() {
  if (!psramFound()) {
    Serial.println("[ERROR] PSRAM no detectada en ESP32-S3.");
    return false;
  }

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
  config.xclk_freq_hz = 20000000;
  config.frame_size   = FRAMESIZE_QVGA;   // 320x240
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count     = 2;

  if (esp_camera_init(&config) != ESP_OK) {
    Serial.println("[ERROR] Fallo inicializando sensor OV3660.");
    return false;
  }

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 1);
  }

  // Estabilizar control automático de exposición y ganancia
  for (int i = 0; i < 4; i++) {
    camera_fb_t* warm = esp_camera_fb_get();
    if (warm) esp_camera_fb_return(warm);
    delay(30);
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== INICIANDO SENSOR INALAMBRICO ESP32-S3-CAM ===");

  if (!initSensorOV3660()) {
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_AP);
  esp_wifi_set_ps(WIFI_PS_NONE); // Desactiva ahorro de energía para respuesta rápida
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 2);

  tcpServer.begin();
  tcpServer.setNoDelay(true);

  Serial.print("[OK] Red Wi-Fi activa: ");
  Serial.println(AP_SSID);
  Serial.print("[OK] Servidor TCP escuchando en ");
  Serial.print(WiFi.softAPIP());
  Serial.printf(":%u\n", TCP_PORT);
}

void loop() {
  WiFiClient client = tcpServer.available();
  if (!client) {
    delay(5);
    return;
  }

  client.setNoDelay(true);
  Serial.println("[TCP S3] ESP32-P4 conectado.");

  while (client.connected()) {
    if (client.available() > 0) {
      char cmd = client.read();
      if (cmd == 'G') {
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) continue;

        uint32_t len = fb->len;
        // Cabecera de 8 bytes: Firma [0xAA, 0x55, 0xFF, 0x01] + Longitud (4 bytes Little-Endian)
        uint8_t hdr[8] = {
          0xAA, 0x55, 0xFF, 0x01,
          (uint8_t)(len & 0xFF),
          (uint8_t)((len >> 8) & 0xFF),
          (uint8_t)((len >> 16) & 0xFF),
          (uint8_t)((len >> 24) & 0xFF)
        };

        client.write(hdr, 8);
        client.write(fb->buf, len);
        esp_camera_fb_return(fb);
      }
    }
    delay(1);
  }

  client.stop();
  Serial.println("[TCP S3] ESP32-P4 desconectado.");
}