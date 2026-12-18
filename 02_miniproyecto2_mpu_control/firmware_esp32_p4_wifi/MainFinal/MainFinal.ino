#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <esp_wifi.h>
#include <TJpg_Decoder.h>
#include <cmath>
#include <algorithm>


// Control y Cinematica del Brazo MR4GDL
#include "SystemConfig.h"
#include "Kinematic.h"
#include "ControlManager.h"
#include "MenuManager.h"


// TensorFlow Lite Micro + Modelo INT8
#include <Chirale_TensorFlowLite.h>
#include "tensorflow/lite/micro/all_ops_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"
#include "model_dataset.h"


// ============================================================================
// 1. CONFIGURACIÓN GLOBAL DE LA TARJETA (ESP32-P4 | Tarjeta_de_Control_MR4gdl)
// ============================================================================
constexpr BoardPinsConfig BOARD_CFG = {
    /* pinSCLK          */ 6,
    /* pinSDI (MOSI)    */ 7,
    /* pinSDO (MISO)    */ 8,
    /* pinPWDN          */ 9,
    /* pinNFault        */ 33,
    /* pinNSleep        */ 50,
    /* pinIman          */ 53,
    /* pinLed           */ 54,
    /* spiFreqHz        */ 500000,
    /* pwmFreqHz        */ 30000,
    /* ledcResBits      */ 8,
    /* mcpwmResHz       */ 10000000,
    /* mcpwmPeriodTicks */ 500,       // 10 MHz / 500 = 20 kHz
    /* pcntLimit        */ 30000,
    /* pcntGlitchNs     */ 1000,
    /* drvKIpropi       */ 1100.0f,
    /* rIpropiOhm       */ 1500.0f,
    /* adcSamples       */ 4,
    /* serialBauds      */ 921600
};


// ============================================================================
// 2. CONSTANTES MECÁNICAS Y CONFIGURACIÓN DE LOS 5 MOTORES
// ============================================================================
constexpr float PPR_31ZY   = 5.0f  * 4.0f * 1154.0f; // 23,080.0 (M2 - Hombro)
constexpr float PPR_JGY370 = 11.0f * 4.0f * 1000.0f; // 44,000.0 (M1, M3, M4, M5)


constexpr int NUM_MOTORS = 5;
constexpr MotorHWConfig MOTOR_HW_CFG[NUM_MOTORS] = {
    // name,  CS, IN1, IN2, ADC, EncA, EncB, ppr,        MCPWM, PCNT,  invMotor, invEnc
    { "M1",   28,  27,  26,  23,   39,   40, PPR_JGY370, true,  true,  true,     false },
    { "M2",   31,  30,  29,  49,   41,   42, PPR_31ZY,   true,  true,  true,     true  },
    { "M3",    2,  13,  32,  22,   43,   44, PPR_JGY370, true,  true,  true,     true  },
    { "M4",   10,  11,  12,  21,   45,   46, PPR_JGY370, true,  true,  false,    true  },
    { "M5",    5,   4,   3,  20,   47,   48, PPR_JGY370, true,  false, false,    false }
};


// ============================================================================
// 3. PARÁMETROS GEOMÉTRICOS DH (SIN HERRAMIENTA EN EL TCP) [mm]
// ============================================================================
constexpr float DH_L1 = 116.0f + 16.0f;
constexpr float DH_L2 = 304.3f;
constexpr float DH_L3 = 218.0f;
constexpr float DH_L4 = 103.0f;


constexpr float DH_W1 =   4.75f;
constexpr float DH_W2 = -27.0f;
constexpr float DH_W3 = -30.0f;
constexpr float DH_W4 =  -3.0f;


// ============================================================================
// 4. LÍMITES DE COLISIÓN Y CONFIGURACIÓN DEL CONTROLADOR EN CASCADA
// ============================================================================
constexpr float LIMITES_CORRIENTE[4] = { 0.6f, 1.0f, 0.6f, 0.6f };


constexpr uint32_t SENSOR_PERIOD_US      = 2000;  // 500 Hz
constexpr uint32_t TELEMETRY_INTERVAL_MS = 150;
constexpr uint32_t NVS_SAVE_INTERVAL_MS  = 5000;
constexpr uint32_t TIMEOUT_MOV_MS        = 12000; // Failsafe si una trayectoria se atasca


constexpr ControlSystemConfig CONTROL_CFG = {
    /* dt_pos_us            */ 10000,
    /* dt_curr_us           */ 2000,
    /* dt_tune_us           */ 5000,
    /* max_vel_deg_s        */ 30.0f,
    /* max_pwm              */ 100.0f,
    /* soft_wall_margin_deg */ 1.5f,
    /* pos_tol_deg          */ 0.5f,
    /* v_supply_nominal     */ 12.0f,
    /* use_current_loop     */ true,
    /* traj_profile         */ 'i',
    /* tau_grav [N*m]       */ { 0.0f, 0.25f, 0.15f, 0.05f },
    /* Kp_cart_xyz [N/m]    */ { 120.0f, 120.0f, 140.0f },
    /* Kd_cart_xyz [Ns/m]  */ {  14.0f,  14.0f,  16.0f },
    /* Ki_cart_xyz [N/ms]  */ {  20.0f,  20.0f,  25.0f },
    /* Kp_cart_phi [Nm/rad] */ 6.0f,
    /* Kd_cart_phi [Nms/rd] */ 0.8f,
    /* Kd_null [Nms/rad]    */ 0.35f,
    /* kf_Q_curr [A^2]      */ 0.04f,
    /* kf_R_curr [A^2]      */ 0.09f,
    /* home_q_deg           */ { -90.0f, 90.0f, -90.0f, 90.0f },
    /* home_z_deg           */ {   0.0f,  0.0f,   0.0f,  0.0f },
    {
        { -175.0f, 175.0f,  9.0f, 1.5f, 1.1f, 3.0f, 0.18f, 0.16f, 1.40f, 22.0f, 85.0f, 18.0f, 12.0f, 2.5f, 0.0f, 1.0f, 18.0f },
        {  -45.0f, 135.0f, 14.0f, 2.5f, 1.8f, 4.5f, 0.20f, 0.18f, 1.80f, 22.0f, 85.0f, 18.0f, 12.0f, 3.0f, 0.0f, 1.0f, 12.0f },
        { -160.0f, 160.0f,  9.0f, 1.5f, 1.1f, 3.0f, 0.18f, 0.16f, 1.40f, 22.0f, 85.0f, 18.0f, 12.0f, 2.5f, 0.0f, 1.0f, 18.0f },
        { -100.0f, 100.0f,  9.0f, 1.5f, 1.1f, 3.0f, 0.15f, 0.15f, 1.40f, 22.0f, 85.0f, 18.0f, 12.0f, 2.5f, 0.0f, 1.0f, 18.0f }
    }
};


// ============================================================================
// 5. CONFIGURACIÓN DE VISIÓN E INFERENCIA TINYML (CORE 0)
// ============================================================================
const char* CAM_SSID    = "raspi";
const char* CAM_PASS    = "12345678"; // <-- Clave de tu hotspot "raspi"
const char* CAPTURE_URL = "http://10.42.0.50/capture";


#define IMG_W 640
#define IMG_H 480
#define MAX_JPEG_SIZE     (120 * 1024)
#define MODEL_W           128
#define MODEL_H           128
#define NUM_CLASSES       4
#define CONFIDENCE_THRESH 0.80f
#define CONSENSUS_FRAMES  3
#define TENSOR_ARENA_SIZE (600 * 1024)


const char* CLASES[NUM_CLASSES] = {
    "1_tuerca",
    "2_tornillo",
    "3_arandela",
    "4_fondo"
};


// Poses articulares [q1, q2, q3, q4] en grados dentro de tus límites físicos
constexpr float POSE_ESPERA[4]    = { -90.0f, 90.0f, -90.0f, 90.0f };
constexpr float POSE_TUERCA[4]    = { -45.0f, 65.0f, -70.0f, 75.0f };
constexpr float POSE_TORNILLO[4]  = {   0.0f, 65.0f, -70.0f, 75.0f };
constexpr float POSE_ARANDELA[4]  = {  45.0f, 65.0f, -70.0f, 75.0f };
constexpr float VEL_CLASIF_DEG_S  = 25.0f;


// ============================================================================
// 6. INSTANCIAS DEL SISTEMA Y SINCRONIZACIÓN ENTRE NÚCLEOS
// ============================================================================
SystemConfig   sistema(BOARD_CFG, MOTOR_HW_CFG, NUM_MOTORS, true);
Kinematic      cinBrazo(DH_L1, DH_L2, DH_L3, DH_W1, DH_W2, DH_W3, DH_L4, DH_W4);
ControlManager robotControl(&cinBrazo, &sistema, CONTROL_CFG);
MenuManager    menu(&robotControl, &sistema, LIMITES_CORRIENTE, TELEMETRY_INTERVAL_MS);


float sensor_q[4]      = { 0.0f };
float sensor_q_dot[4]  = { 0.0f };
float sensor_i_meas[4] = { 0.0f };
float sensor_v_fuente  = CONTROL_CFG.v_supply_nominal;


unsigned long last_sensor_us = 0;


QueueHandle_t colaPiezasDetectadas = nullptr;
volatile bool brazoOcupado = false;


enum EstadoClasificacion {
    ESTADO_IDLE = 0,
    ESTADO_YENDO_DEPOSITO,
    ESTADO_PAUSA_DEPOSITO,
    ESTADO_VOLVIENDO_HOME
};
EstadoClasificacion estadoBrazo = ESTADO_IDLE;
unsigned long tEstadoBrazoMs = 0;


// Servidor web para monitoreo en tiempo real desde laptop
WebServer rnaServer(80);
bool rnaServerStarted = false;


volatile int      lastClaseIdx = -1;
volatile float    lastConfMax  = 0.0f;
volatile float    lastProbs[NUM_CLASSES] = { 0.0f, 0.0f, 0.0f, 0.0f };
volatile uint32_t lastInfMs = 0;
volatile bool     lastConfirmado = false;


uint8_t* jpegBuffer   = nullptr;
uint8_t* rgb888Buffer = nullptr;
uint8_t* tensorArena  = nullptr;


const tflite::Model* tflModel = nullptr;
tflite::MicroInterpreter* interpreter = nullptr;
TfLiteTensor* inputTensor  = nullptr;
TfLiteTensor* outputTensor = nullptr;


float   inScale  = 0.0f;
int32_t inZp     = 0;
float   outScale = 0.0f;
int32_t outZp    = 0;


// ============================================================================
// 7. SERVIDOR WEB DE MONITOREO RNA (http://<IP>/ y http://<IP>/rna)
// ============================================================================
void handleRnaStatus() {
    char json[256];
    int idx = lastClaseIdx;
    const char* nombre = (idx >= 0 && idx < NUM_CLASSES) ? CLASES[idx] : "esperando";
    snprintf(json, sizeof(json),
             "{\"clase\":\"%s\",\"conf\":%.3f,\"inf_ms\":%lu,\"confirmado\":%s,"
             "\"probs\":[%.3f,%.3f,%.3f,%.3f],\"brazo_ocupado\":%s}",
             nombre, lastConfMax, (unsigned long)lastInfMs,
             lastConfirmado ? "true" : "false",
             lastProbs[0], lastProbs[1], lastProbs[2], lastProbs[3],
             brazoOcupado ? "true" : "false");


    rnaServer.sendHeader("Access-Control-Allow-Origin", "*");
    rnaServer.send(200, "application/json", json);
}


void handleRnaPage() {
    const char* html = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8"><title>Monitor RNA - ESP32-P4</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;padding:20px;}
.card{background:#1e1e1e;padding:20px;border-radius:10px;max-width:460px;}
h2{margin:0 0 10px 0;color:#4fc3f7;}
.ok{color:#66bb6a;font-weight:bold;}
pre{background:#000;padding:10px;border-radius:6px;font-size:14px;}
</style></head><body><div class="card">
<h2>ESP32-P4 | Monitor RNA en vivo</h2>
<p>Clase: <b id="c">...</b> (<span id="conf">0</span>%)</p>
<p>Inferencia: <b id="ms">0</b> ms | Confirmado: <span id="ok">NO</span></p>
<pre id="probs">Cargando...</pre>
</div><script>
setInterval(async ()=>{
  try{
    const r = await fetch('/rna');
    const d = await r.json();
    document.getElementById('c').textContent = d.clase;
    document.getElementById('conf').textContent = (d.conf*100).toFixed(1);
    document.getElementById('ms').textContent = d.inf_ms;
    const okEl = document.getElementById('ok');
    okEl.textContent = d.confirmado ? 'SI' : 'NO';
    okEl.className = d.confirmado ? 'ok' : '';
    document.getElementById('probs').textContent =
      `1_tuerca:   ${(d.probs[0]*100).toFixed(1)}%\n` +
      `2_tornillo: ${(d.probs[1]*100).toFixed(1)}%\n` +
      `3_arandela: ${(d.probs[2]*100).toFixed(1)}%\n` +
      `4_fondo:    ${(d.probs[3]*100).toFixed(1)}%` ;
  }catch(e){}
}, 250);
</script></body></html>
)rawliteral";
    rnaServer.send(200, "text/html", html);
}


// ============================================================================
// 8. FUNCIONES DE VISIÓN (EJECUTADAS EN CORE 0)
// ============================================================================
bool tjpgOutputCallback(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
    if (!rgb888Buffer || !bitmap || y >= IMG_H) return false;
    for (uint16_t row = 0; row < h; row++) {
        int16_t py = y + row;
        if (py >= IMG_H) break;
        uint8_t* dstRow = rgb888Buffer + (py * IMG_W * 3);
        for (uint16_t col = 0; col < w; col++) {
            int16_t px = x + col;
            if (px >= IMG_W) break;
            uint16_t c = bitmap[row * w + col];
            size_t idx = px * 3;
            dstRow[idx + 0] = ((c >> 11) & 0x1F) * 255 / 31;
            dstRow[idx + 1] = ((c >> 5)  & 0x3F) * 255 / 63;
            dstRow[idx + 2] = (c         & 0x1F) * 255 / 31;
        }
    }
    return true;
}


bool initRedNeuronal() {
    if (!tensorArena) return false;


    tflModel = tflite::GetModel(model_fasteners_int8_tflite);
    if (!tflModel || tflModel->version() != TFLITE_SCHEMA_VERSION) {
        Serial.printf("[RNA ERROR] Esquema incompatible o modelo nulo: %lu vs %d\n",
                      tflModel ? tflModel->version() : 0UL, TFLITE_SCHEMA_VERSION);
        return false;
    }


    static tflite::AllOpsResolver resolver;
    static tflite::MicroInterpreter staticInterpreter(
        tflModel, resolver, tensorArena, TENSOR_ARENA_SIZE);
    interpreter = &staticInterpreter;


    if (interpreter->AllocateTensors() != kTfLiteOk) {
        Serial.println("[RNA ERROR] Fallo AllocateTensors(). Revisa TENSOR_ARENA_SIZE.");
        return false;
    }


    inputTensor  = interpreter->input(0);
    outputTensor = interpreter->output(0);
    if (!inputTensor || !outputTensor) {
        Serial.println("[RNA ERROR] Tensores de entrada/salida nulos.");
        return false;
    }


    inScale  = inputTensor->params.scale;
    inZp     = inputTensor->params.zero_point;
    outScale = outputTensor->params.scale;
    outZp    = outputTensor->params.zero_point;


    Serial.printf("[RNA OK] Arena usada: %u B | Input: %dx%dx%d\n",
                  (unsigned)interpreter->arena_used_bytes(),
                  inputTensor->dims->data[1],
                  inputTensor->dims->data[2],
                  inputTensor->dims->data[3]);
    return true;
}


void preprocesarFrameINT8(const uint8_t* rgb888, int8_t* outTensor) {
    const int cropW  = (IMG_W * 80) / 100;   // 512 px
    const int cropH  = (IMG_H * 80) / 100;   // 384 px
    const int startX = (IMG_W - cropW) / 2;  // 64 px
    const int startY = (IMG_H - cropH) / 2;  // 48 px


    const float scaleX = (float)cropW / (float)MODEL_W;
    const float scaleY = (float)cropH / (float)MODEL_H;


    for (int dy = 0; dy < MODEL_H; dy++) {
        int y0 = startY + (int)(dy * scaleY);
        int y1 = startY + (int)((dy + 1) * scaleY);
        if (y1 <= y0) y1 = y0 + 1;
        if (y1 > IMG_H) y1 = IMG_H;


        for (int dx = 0; dx < MODEL_W; dx++) {
            int x0 = startX + (int)(dx * scaleX);
            int x1 = startX + (int)((dx + 1) * scaleX);
            if (x1 <= x0) x1 = x0 + 1;
            if (x1 > IMG_W) x1 = IMG_W;


            uint32_t sumR = 0, sumG = 0, sumB = 0, count = 0;
            for (int sy = y0; sy < y1; sy++) {
                const uint8_t* row = rgb888 + (sy * IMG_W * 3);
                for (int sx = x0; sx < x1; sx++) {
                    const uint8_t* px = row + (sx * 3);
                    sumR += px[0];
                    sumG += px[1];
                    sumB += px[2];
                    count++;
                }
            }


            if (count == 0) count = 1;
            float r = (float)sumR / (float)count;
            float g = (float)sumG / (float)count;
            float b = (float)sumB / (float)count;


            int32_t qr = (int32_t)lrintf(r / inScale) + inZp;
            int32_t qg = (int32_t)lrintf(g / inScale) + inZp;
            int32_t qb = (int32_t)lrintf(b / inScale) + inZp;


            int idx = (dy * MODEL_W + dx) * 3;
            outTensor[idx + 0] = (int8_t)std::clamp(qr, (int32_t)-128, (int32_t)127);
            outTensor[idx + 1] = (int8_t)std::clamp(qg, (int32_t)-128, (int32_t)127);
            outTensor[idx + 2] = (int8_t)std::clamp(qb, (int32_t)-128, (int32_t)127);
        }
    }
}


bool conectarWiFi() {
    if (WiFi.status() == WL_CONNECTED) return true;


    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.begin(CAM_SSID, CAM_PASS);


    Serial.printf("[WiFi P4] Conectando a %s", CAM_SSID);
    const int maxIntentos = 30;
    for (int i = 0; i < maxIntentos && WiFi.status() != WL_CONNECTED; i++) {
        vTaskDelay(pdMS_TO_TICKS(300));
        Serial.print(".");
    }


    if (WiFi.status() == WL_CONNECTED) {
        Serial.print("\n[WiFi P4 OK] Conectado | IP: ");
        Serial.println(WiFi.localIP());


        if (!rnaServerStarted) {
            rnaServer.on("/", HTTP_GET, handleRnaPage);
            rnaServer.on("/rna", HTTP_GET, handleRnaStatus);
            rnaServer.begin();
            rnaServerStarted = true;
            Serial.println("[HTTP P4 OK] Monitor RNA listo en http://<IP>/ y /rna");
        }
        return true;
    }


    Serial.println("\n[WiFi P4 WARN] Sin conexion. Se reintentara en unos segundos...");
    return false;
}


bool esJpegValido(const uint8_t* buf, size_t len) {
    if (!buf || len < 4) return false;
    bool inicioOk = (buf[0] == 0xFF && buf[1] == 0xD8);
    bool finOk    = (buf[len - 2] == 0xFF && buf[len - 1] == 0xD9);
    return inicioOk && finOk;
}


bool descargarJpegHTTP(size_t& outLen) {
    outLen = 0;
    if (!jpegBuffer || WiFi.status() != WL_CONNECTED) return false;


    HTTPClient http;
    http.setReuse(true);
    http.setTimeout(2500);


    if (!http.begin(CAPTURE_URL)) return false;
    int httpCode = http.GET();
    if (httpCode != HTTP_CODE_OK) {
        http.end();
        return false;
    }


    int totalLen = http.getSize();
    if (totalLen <= 200 || totalLen > MAX_JPEG_SIZE) {
        http.end();
        return false;
    }


    WiFiClient* stream = http.getStreamPtr();
    if (!stream) {
        http.end();
        return false;
    }


    size_t leidos = 0;
    uint32_t t0 = millis();


    while (http.connected() && leidos < (size_t)totalLen) {
        size_t disp = stream->available();
        if (disp > 0) {
            size_t chunk = std::min(disp, (size_t)totalLen - leidos);
            leidos += stream->readBytes(jpegBuffer + leidos, chunk);
            t0 = millis();
        } else if (millis() - t0 > 1500) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }


    http.end();
    if (leidos != (size_t)totalLen || !esJpegValido(jpegBuffer, leidos)) {
        return false;
    }


    outLen = leidos;
    return true;
}


void tareaVisionTinyML(void* pvParameters) {
    int historial[CONSENSUS_FRAMES] = { -1, -1, -1 };
    int histIdx = 0;
    int ultimaPiezaEjecutada = -1;


    for (;;) {
        if (rnaServerStarted) {
            rnaServer.handleClient();
        }


        if (WiFi.status() != WL_CONNECTED) {
            historial[0] = historial[1] = historial[2] = -1;
            if (!conectarWiFi()) {
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
        }


        if (brazoOcupado) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }


        size_t jpegLen = 0;
        if (descargarJpegHTTP(jpegLen)) {
            if (TJpgDec.drawJpg(0, 0, jpegBuffer, jpegLen) == JDR_OK) {
                preprocesarFrameINT8(rgb888Buffer, inputTensor->data.int8);


                uint32_t tInf = millis();
                if (interpreter->Invoke() == kTfLiteOk) {
                    uint32_t msInf = millis() - tInf;


                    int idxMax = 0;
                    float confMax = -1.0f;
                    for (int i = 0; i < NUM_CLASSES; i++) {
                        float p = ((float)outputTensor->data.int8[i] - (float)outZp) * outScale;
                        lastProbs[i] = p;
                        if (p > confMax) {
                            confMax = p;
                            idxMax = i;
                        }
                    }


                    historial[histIdx] = (confMax >= CONFIDENCE_THRESH) ? idxMax : -1;
                    histIdx = (histIdx + 1) % CONSENSUS_FRAMES;


                    bool confirmado = (historial[0] != -1 &&
                                       historial[0] == historial[1] &&
                                       historial[1] == historial[2]);


                    lastClaseIdx   = idxMax;
                    lastConfMax    = confMax;
                    lastInfMs      = msInf;
                    lastConfirmado = confirmado;


                    if (confirmado) {
                        int claseConf = historial[0];
                        if (claseConf != 3 && claseConf != ultimaPiezaEjecutada) {
                            Serial.printf("[VISION] Confirmado: %s (%.1f%%) | Inf:%lums -> Moviendo brazo\n",
                                          CLASES[claseConf], confMax * 100.0f, msInf);
                            ultimaPiezaEjecutada = claseConf;
                            historial[0] = historial[1] = historial[2] = -1;
                            if (colaPiezasDetectadas) {
                                xQueueSend(colaPiezasDetectadas, &claseConf, 0);
                            }
                        } else if (claseConf == 3) {
                            ultimaPiezaEjecutada = -1;
                        }
                    }
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }


        vTaskDelay(pdMS_TO_TICKS(30));
    }
}


// ============================================================================
// 9. GESTIÓN NO BLOQUEANTE DE SECUENCIA DE CLASIFICACIÓN (CORE 1)
// ============================================================================
void iniciarMovimientoClasificacion(int claseId) {
    const float* destino = POSE_ESPERA;
    if (claseId == 0)      destino = POSE_TUERCA;
    else if (claseId == 1) destino = POSE_TORNILLO;
    else if (claseId == 2) destino = POSE_ARANDELA;
    else return;


    brazoOcupado = true;
    robotControl.movA(destino[0], destino[1], destino[2], destino[3], VEL_CLASIF_DEG_S);
    estadoBrazo = ESTADO_YENDO_DEPOSITO;
    tEstadoBrazoMs = millis();
}


void actualizarSecuenciaBrazo(bool trayectoriaEnCurso) {
    switch (estadoBrazo) {
        case ESTADO_IDLE: {
            int claseRecibida = -1;
            if (colaPiezasDetectadas && xQueueReceive(colaPiezasDetectadas, &claseRecibida, 0) == pdTRUE) {
                iniciarMovimientoClasificacion(claseRecibida);
            }
            break;
        }
        case ESTADO_YENDO_DEPOSITO:
            if (!trayectoriaEnCurso && (millis() - tEstadoBrazoMs > 400)) {
                // Aquí puedes accionar el gripper (M5) si tienes pinza conectada
                estadoBrazo = ESTADO_PAUSA_DEPOSITO;
                tEstadoBrazoMs = millis();
            } else if (millis() - tEstadoBrazoMs > TIMEOUT_MOV_MS) {
                Serial.println("[BRAZO WARN] Timeout yendo a deposito. Volviendo a IDLE.");
                estadoBrazo = ESTADO_IDLE;
                brazoOcupado = false;
            }
            break;


        case ESTADO_PAUSA_DEPOSITO:
            if (millis() - tEstadoBrazoMs >= 800) {
                robotControl.movA(POSE_ESPERA[0], POSE_ESPERA[1], POSE_ESPERA[2], POSE_ESPERA[3], VEL_CLASIF_DEG_S);
                estadoBrazo = ESTADO_VOLVIENDO_HOME;
                tEstadoBrazoMs = millis();
            }
            break;


        case ESTADO_VOLVIENDO_HOME:
            if (!trayectoriaEnCurso && (millis() - tEstadoBrazoMs > 400)) {
                estadoBrazo = ESTADO_IDLE;
                brazoOcupado = false;
                Serial.println("[BRAZO] Secuencia completada. Listo para siguiente pieza.");
            } else if (millis() - tEstadoBrazoMs > TIMEOUT_MOV_MS) {
                Serial.println("[BRAZO WARN] Timeout volviendo a HOME. Liberando estado.");
                estadoBrazo = ESTADO_IDLE;
                brazoOcupado = false;
            }
            break;
    }
}


void verificarComandoIP() {
    if (Serial.available() > 0) {
        int c = Serial.peek();
        if (c == 'i' || c == 'I') {
            String cmd = Serial.readStringUntil('\n');
            cmd.trim();
            cmd.toLowerCase();
            if (cmd == "ip") {
                if (WiFi.status() == WL_CONNECTED) {
                    Serial.print("[IP P4] ");
                    Serial.println(WiFi.localIP());
                } else {
                    Serial.println("[IP P4] WiFi no conectado.");
                }
            }
        }
    }
}


// ============================================================================
// 10. SETUP Y LOOP PRINCIPAL (CORE 1 - TIEMPO REAL 500 Hz)
// ============================================================================
void setup() {
    sistema.start();


    robotControl.joinSensors(sensor_q, sensor_q_dot, sensor_i_meas, &sensor_v_fuente);
    robotControl.loadAllGains();
    robotControl.calibrateCurrentSensors(64);


    menu.joinSensors(sensor_q, sensor_q_dot, sensor_i_meas, &sensor_v_fuente);


    robotControl.updateSensors(SENSOR_PERIOD_US * 1e-6f);
    last_sensor_us = micros();


    jpegBuffer   = (uint8_t*)ps_malloc(MAX_JPEG_SIZE);
    rgb888Buffer = (uint8_t*)ps_malloc(IMG_W * IMG_H * 3);
    tensorArena  = (uint8_t*)ps_malloc(TENSOR_ARENA_SIZE);


    if (!jpegBuffer || !rgb888Buffer || !tensorArena) {
        Serial.println("[ERROR] PSRAM insuficiente. Verifica PSRAM: Enabled en Tools.");
    } else {
        TJpgDec.setJpgScale(1);
        TJpgDec.setCallback(tjpgOutputCallback);


        if (initRedNeuronal()) {
            colaPiezasDetectadas = xQueueCreate(2, sizeof(int));
            if (colaPiezasDetectadas) {
                xTaskCreatePinnedToCore(
                    tareaVisionTinyML,
                    "VisionTinyML",
                    16384,
                    nullptr,
                    1,
                    nullptr,
                    0
                );
            } else {
                Serial.println("[ERROR] No se pudo crear la cola FreeRTOS.");
            }
        }
    }


    Serial.println(F("=========================================================="));
    Serial.println(F("  MR4GDL ESP32-P4 | Control Cascada + Vision TinyML Activa  "));
    Serial.println(F("  Escribe 'ip' en el Monitor Serial para ver la IP del P4   "));
    Serial.println(F("=========================================================="));
}


void loop() {
    unsigned long nowUs = micros();


    if (nowUs - last_sensor_us >= SENSOR_PERIOD_US) {
        float dt = (nowUs - last_sensor_us) * 1e-6f;
        last_sensor_us = nowUs;
        robotControl.updateSensors(dt);
    }


    bool enMovimiento = robotControl.CascadeControl();
    actualizarSecuenciaBrazo(enMovimiento);


    verificarComandoIP();
    if (!brazoOcupado) {
        menu.run();
    }


    sistema.savePositionsPeriodically(NVS_SAVE_INTERVAL_MS);
}