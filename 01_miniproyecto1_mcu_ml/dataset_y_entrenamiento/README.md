# Dataset y Entrenamiento TinyML — Miniproyecto 1

Esta carpeta reúne el flujo completo para la adquisición de imágenes propias, el entrenamiento en la nube y la exportación del modelo cuantizado (`INT8`) que corre en el **ESP32-P4**.

## Arquitectura del Flujo
1. **Adquisición de imágenes (`mod3_dataset_pipeline/adquisicion_imagenes.py`):**
   - La **ESP32-CAM** se conecta al punto de acceso Wi-Fi (`raspi`, IP por defecto `10.42.0.50`) y expone el endpoint HTTP `/capture`.
   - El script en Python solicita los frames en vivo, muestra una guía central del **80%** (alineada con el recorte del entrenamiento) y guarda cada foto en su clase según la tecla presionada:
     - `[1]` `1_tuerca`
     - `[2]` `2_tornillo`
     - `[3]` `3_arandela`
     - `[4]` `4_fondo`
   - Al presionar `[z]` o salir con `[q]`, empaqueta las imágenes en `dataset_propio.zip`.

2. **Entrenamiento y cuantización (`entrenamiento_rna.py`):**
   - Ejecutado en **Google Colab** usando `dataset_propio.zip` (`240x240`, recorte central del 80% a `192x192` y reescalado `area` a **`128x128x3`**).
   - **Arquitectura:** `MobileNetV2` (`alpha=0.50`, pesos `imagenet`) con aumento de datos geométrico y de iluminación.
   - **Entrenamiento en 2 fases:**
     - *Fase 1 (15 épocas):* cabezal denso congelando la base (`lr=1e-3`, `label_smoothing=0.05`).
     - *Fase 2 (hasta 30 épocas):* *fine-tuning* de las últimas 45 capas (`lr=3e-5`, `EarlyStopping` + `ReduceLROnPlateau`).
   - **Cuantización completa INT8:** conversión a TensorFlow Lite con `TFLITE_BUILTINS_INT8` usando `representative_dataset` y verificación de *accuracy* real con el intérprete INT8.

3. **Artefactos del modelo final:**
   - **`model_dataset.tflite`:** modelo cuantizado en INT8 listo para validación en PC.
   - **`model_dataset.h`:** arreglo en C++ (`alignas(16)`) listo para compilar dentro del firmware del **ESP32-P4**.

4. **Prueba de inferencia en PC (`mod7_cuadros_yolo/codigo.py`):**
   - Se conecta a la cámara vía HTTP (`/capture`), carga `model_dataset.tflite` y valida las predicciones en vivo sobre las 4 clases antes del despliegue embebido.
