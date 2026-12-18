# Miniproyecto 2 — Control Inalámbrico MPU–MCU y Visión Embebida

Esta etapa integra la comunicación inalámbrica entre la **MPU (Raspberry Pi 5)**, el controlador principal del brazo robótico (**ESP32-P4**) y el módulo de visión (**ESP32-S3-WROOM CAM** con sensor **OV3660**) para la clasificación y manipulación de piezas metálicas.

## Video Demostrativo

> Reemplaza el enlace de abajo con la URL de tu video (YouTube, Google Drive o Vimeo):

* **Demo de funcionamiento (Miniproyecto 2):** [Ver video demostrativo]([(https://drive.google.com/file/d/1oyWaK3cExEdURkZO7sDxmjeYOKcu8Jo1/view?usp=sharing)])
0
---

## Estructura de la Carpeta

```text
02_miniproyecto2_mpu_control/
├── docs_comunicacion/
│   └── mod8_ESP_cam/           # Firmware y pruebas de visión/inferencia en ESP32-S3-CAM
├── firmware_esp32_p4_wifi/
│   └── MainFinal/              # Firmware principal del ESP32-P4 (control, cinemática, menú y TinyML)
└── raspberry_pi5_ap/           # Configuración del punto de acceso (hotspot 'raspi') y soporte MPU
