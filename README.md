# Brazo Robótico Clasificador MR4GDL — UNAL

Sistema embebido de clasificación de piezas mecánicas (**tuercas, tornillos, arandelas**) utilizando un brazo robótico de 4 GDL controlado por **ESP32-P4**, adquisición de video inalámbrica mediante **ESP32-CAM / ESP32-S3-CAM**, y nodo de red / procesamiento en **Raspberry Pi 5**.

## Estructura del Repositorio

* **`01_miniproyecto1_mcu_ml/`** — Diseño de hardware/PCB, pipeline de dataset propio, entrenamiento y exportación del modelo TinyML cuantizado en INT8 (`model_fasteners_int8.tflite` / `.h`).
* **`02_miniproyecto2_mpu_control/`** — Configuración de la Raspberry Pi 5 como Access Point (`raspi`), comunicación inalámbrica con la cámara y pruebas de red.
* **`03_proyecto_final_integrado/`** — Integración final: control en cascada a 500 Hz en ESP32-P4 (`Core 1`) + inferencia TinyML INT8 (`Core 0`) + monitoreo y evidencias.
* **`docs/`** — Bitácora técnica, diagramas y documentación del proyecto.

## Arquitectura de Red (Hotspot `raspi`)

| Dispositivo | Rol | Dirección IP | Endpoint / Interfaz |
| :--- | :--- | :--- | :--- |
| **Raspberry Pi 5** | Access Point (`raspi`) | `10.42.0.1` | Enrutamiento Wi-Fi |
| **ESP32-CAM / S3-CAM** | Nodo de captura de video | `10.42.0.50` | `http://10.42.0.50/capture` |
| **ESP32-P4** | Control en cascada + RNA INT8 | DHCP (`10.42.0.x`) | Monitor Serial (`921600` baud) |

## Clases del Modelo TinyML (`128x128` INT8)

1. `1_tuerca`
2. `2_tornillo`
3. `3_arandela`
4. `4_fondo`
