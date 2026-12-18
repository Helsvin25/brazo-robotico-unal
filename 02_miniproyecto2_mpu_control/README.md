# Miniproyecto 2 — Control Inalámbrico MPU–MCU y Visión Embebida

Esta etapa integra la comunicación inalámbrica entre la **MPU (Raspberry Pi 5)**, el controlador principal del brazo robótico (**ESP32-P4** con coprocesador **ESP32-C6**) y el módulo de visión (**ESP32-S3-WROOM CAM** con sensor **OV3660**). El sistema permite la supervisión, el control de movimiento y la clasificación de piezas metálicas mediante TinyML cuantizado en `INT8`.

## Video Demostrativo

* **Demo de funcionamiento (Miniproyecto 2):** [Ver video demostrativo en Google Drive](https://drive.google.com/file/d/1oyWaK3cExEdURkZO7sDxmjeYOKcu8Jo1/view?usp=sharing)

---

## Arquitectura del Sistema

```text
[ ESP32-S3-CAM (OV3660) ] ── UART (921600) / Wi-Fi ──▶ [ ESP32-P4 + C6 (Brazo Robótico) ]
                                                              ▲
                                                              │ Wi-Fi (Hotspot 'raspi')
                                                              ▼
                                                     [ Raspberry Pi 5 (MPU / AP) ]
