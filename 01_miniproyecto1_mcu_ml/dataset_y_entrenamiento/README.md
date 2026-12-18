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


## Resultados del Entrenamiento y Cuantización INT8

* **Dataset:** 1,204 imágenes (`964` entrenamiento / `240` validación) en 4 clases: `1_tuerca`, `2_tornillo`, `3_arandela`, `4_fondo`.
* **Tamaño final del modelo cuantizado (`INT8`):** **`974.1 KB`**
* **Accuracy real cuantizado (`INT8`):** **`88.33%`** (`212 / 240` aciertos)

### Matriz de Confusión (INT8 - 128x128)

![Matriz de Confusión INT8](matriz_confusion_int8.png)

### Lectura rápida de resultados
* **`1_tuerca`:** 51 aciertos, 1 confundida con `2_tornillo` y 5 con `4_fondo`.
* **`2_tornillo`:** 45 aciertos, 6 confundidos con `1_tuerca` y 2 con `4_fondo`.
* **`3_arandela`:** 56 aciertos, 8 confundidas con `1_tuerca` y 1 con `4_fondo` (100% de precisión: ningún otro objeto se clasificó erróneamente como arandela).
* **`4_fondo`:** 60 aciertos y 5 falsos positivos hacia `2_tornillo`.
