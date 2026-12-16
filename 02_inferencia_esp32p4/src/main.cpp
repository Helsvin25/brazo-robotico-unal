#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include "esp_jpg_decode.h"

// =========================================================
// CREDENCIALES DE CONEXIÓN AL SENSOR ESP32-S3-CAM
// =========================================================
const char* CAM_SSID     = "CAM_SENSOR_P4";
const char* CAM_PASS     = "vision1234";
const char* CAM_HOST_IP  = "192.168.4.1";
const uint16_t CAM_PORT  = 8080;

WiFiClient client;

// Dimensiones de imagen y búferes en PSRAM
#define IMG_W 320
#define IMG_H 240
#define MAX_JPEG_SIZE (40 * 1024)

uint8_t* jpegBuffer   = nullptr;
uint8_t* rgb888Buffer = nullptr;

// =========================================================
// CALLBACKS PARA DECODIFICAR JPEG -> MATRIZ RGB888
// =========================================================
static size_t jpgReadCb(void* arg, size_t index, uint8_t* buf, size_t len) {
  uint8_t* src = (uint8_t*)arg;
  if (buf) {
    memcpy(buf, src + index, len);
  }
  return len;
}

static bool jpgWriteCb(void* arg, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t* data) {
  for (uint16_t row = 0; row < h; row++) {
    if ((y + row) >= IMG_H) break;
    size_t dstOffset = ((y + row) * IMG_W + x) * 3;
    size_t srcOffset = row * w * 3;
    memcpy(rgb888Buffer + dstOffset, data + srcOffset, w * 3);
  }
  return true;
}

// =========================================================
// CONEXIÓN WI-FI HACIA EL ESP32-S3-CAM
// =========================================================
void conectarWiFiSensor() {
  if (WiFi.status() == WL_CONNECTED) return;

  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.begin(CAM_SSID, CAM_PASS);

  Serial.printf("[WiFi P4] Conectando a '%s'", CAM_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }

  Serial.println("\n[WiFi P4] Conexion Wi-Fi establecida.");
  Serial.print("[WiFi P4] IP asignada al ESP32-P4: ");
  Serial.println(WiFi.localIP());
}

// =========================================================
// SOLICITAR Y DESCARGAR UN FRAME JPEG POR TCP ('G')
// =========================================================
bool solicitarFrame(uint32_t& outLen, uint32_t& outLatenciaMs) {
  uint32_t tInicio = millis();

  if (!client.connected()) {
    Serial.printf("[TCP P4] Conectando a %s:%u...\n", CAM_HOST_IP, CAM_PORT);
    if (!client.connect(CAM_HOST_IP, CAM_PORT, 2000)) {
      Serial.println("[TCP P4] Error: Servidor TCP del S3-CAM no disponible.");
      return false;
    }
    client.setNoDelay(true);
    Serial.println("[TCP P4] Enlace TCP conectado.");
  }

  // Limpiar cualquier byte residual en el socket
  while (client.available()) client.read();

  // Enviar comando 'G' (Grab)
  client.write((uint8_t)'G');

  // Esperar cabecera de 8 bytes
  uint32_t tEspera = millis();
  while (client.available() < 8) {
    if (millis() - tEspera > 1000) {
      Serial.println("[TCP P4] Timeout esperando cabecera.");
      client.stop();
      return false;
    }
    delay(1);
  }

  uint8_t hdr[8];
  client.readBytes(hdr, 8);

  if (hdr[0] != 0xAA || hdr[1] != 0x55 || hdr[2] != 0xFF || hdr[3] != 0x01) {
    Serial.println("[TCP P4] Cabecera invalida.");
    client.stop();
    return false;
  }

  uint32_t len = (uint32_t)hdr[4] |
                 ((uint32_t)hdr[5] << 8) |
                 ((uint32_t)hdr[6] << 16) |
                 ((uint32_t)hdr[7] << 24);

  if (len == 0 || len > MAX_JPEG_SIZE) {
    Serial.printf("[TCP P4] Tamano JPEG fuera de rango: %lu bytes\n", len);
    client.stop();
    return false;
  }

  // Descargar cuerpo JPEG completo
  uint32_t recibidos = 0;
  tEspera = millis();
  while (recibidos < len) {
    int disp = client.available();
    if (disp > 0) {
      size_t chunk = min((size_t)disp, (size_t)(len - recibidos));
      recibidos += client.readBytes(jpegBuffer + recibidos, chunk);
      tEspera = millis();
    } else if (millis() - tEspera > 1000) {
      Serial.println("[TCP P4] Timeout descargando cuerpo JPEG.");
      client.stop();
      return false;
    }
    delay(1);
  }

  outLen = len;
  outLatenciaMs = millis() - tInicio;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== INICIANDO RECEPTOR INALAMBRICO ESP32-P4 ===");

  jpegBuffer   = (uint8_t*)ps_malloc(MAX_JPEG_SIZE);
  rgb888Buffer = (uint8_t*)ps_malloc(IMG_W * IMG_H * 3);

  // Respaldo en RAM interna si la PSRAM no está habilitada
  if (!jpegBuffer)   jpegBuffer   = (uint8_t*)malloc(MAX_JPEG_SIZE);
  if (!rgb888Buffer) rgb888Buffer = (uint8_t*)malloc(IMG_W * IMG_H * 3);

  if (!jpegBuffer || !rgb888Buffer) {
    Serial.println("[ERROR] Memoria insuficiente para buferes de imagen.");
    while (true) delay(1000);
  }

  conectarWiFiSensor();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    client.stop();
    conectarWiFiSensor();
  }

  uint32_t tamanoJpeg = 0;
  uint32_t latenciaRedMs = 0;

  if (solicitarFrame(tamanoJpeg, latenciaRedMs)) {
    uint32_t tDec = millis();
    esp_err_t err = esp_jpg_decode(tamanoJpeg, JPG_SCALE_NONE, jpgReadCb, jpgWriteCb, jpegBuffer);
    uint32_t tiempoDecMs = millis() - tDec;

    if (err == ESP_OK) {
      Serial.printf("[OK] JPEG: %lu B | Red: %lu ms | Decodificacion RGB888: %lu ms\n",
                    tamanoJpeg, latenciaRedMs, tiempoDecMs);

      // -------------------------------------------------------------
      // Aquí rgb888Buffer contiene los 320x240x3 píxeles listos para:
      // 1. Segmentar el objeto y calcular su centroide (cx, cy).
      // 2. Ejecutar la inferencia con model_fasteners_int8.h.
      // 3. Enviar las coordenadas a tus motores DRV8873.
      // -------------------------------------------------------------
    } else {
      Serial.printf("[ERROR] Fallo decodificando JPEG (err=%d)\n", err);
    }
  }

  delay(200);
}