# Bitácora Técnica y Trazabilidad — Brazo Robótico 5-DOF (UNAL)

## 1. Arquitectura de Hardware
- **MCU Principal:** ESP32-P4 (88 pines en PCB propia) + ESP32-C6 (WiFi/BLE)
- **Actuadores:** 5x JGY-370 (Encoders cuadráticos -> PCNT) + Drivers DRV8873S (SPI + MCPWM)
- **Nodo Visión / Captura:** ESP32-S3-CAM + Sensor OV5640
- **MPU / MLOps:** Raspberry Pi 5 (Ubuntu)

## 2. Registro de Datasets Propios
| Versión | Fecha | Sensor | Resolución | Clases (Muestras) | Notas |
| :--- | :--- | :--- | :--- | :--- | :--- |
| ds_v0 | 2026-12-13 | OV5640 (S3-CAM) | Pendiente | arandela, resorte, tornillo, tuerca, vacio | En preparación |

## 3. Registro de Modelos RNA (Model Registry)
| ID Modelo | Dataset | Arquitectura | Cuantización | Acc Val | Acc Campo | Estado |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| cnn_v0 | - | - | Int8 | - | - | Pendiente |
