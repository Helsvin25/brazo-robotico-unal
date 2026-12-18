import os
import shutil
import zipfile
import numpy as np
import tensorflow as tf
from tensorflow.keras import layers, models
from sklearn.metrics import classification_report, confusion_matrix
import matplotlib.pyplot as plt
import seaborn as sns

# ==============================================================================
# 1. DESCOMPRIMIR DATASET LIMPIO
# ==============================================================================
ZIP_PATH = "dataset_propio.zip"
EXTRACT_DIR = "/content/dataset"

if os.path.exists(EXTRACT_DIR):
    shutil.rmtree(EXTRACT_DIR)

if not os.path.exists(ZIP_PATH):
    raise FileNotFoundError("No se encontro 'dataset_propio.zip'. Subelo al panel izquierdo de Colab.")

with zipfile.ZipFile(ZIP_PATH, "r") as z:
    z.extractall(EXTRACT_DIR)

subfolders = [f.path for f in os.scandir(EXTRACT_DIR) if f.is_dir() and not f.name.startswith("__")]
DATA_DIR = subfolders[0] if len(subfolders) == 1 else EXTRACT_DIR
print(f"[INFO] Directorio raiz de clases: {DATA_DIR}")

IMG_SIZE = (128, 128)
BATCH_SIZE = 32
SEED = 42

# ==============================================================================
# 2. PREPROCESAMIENTO GEOMETRICO IDENTICO AL ESP32-CAM / ESP32-P4
# ==============================================================================
def preprocesar_geometria(image, label):
    # Mismo recorte central del 80% (192x192 sobre 240x240) y reescalado a 128x128
    image = tf.image.central_crop(image, central_fraction=0.80)
    image = tf.image.resize(image, IMG_SIZE, method="area")
    return image, label

train_raw = tf.keras.utils.image_dataset_from_directory(
    DATA_DIR, validation_split=0.2, subset="training", seed=SEED,
    image_size=(240, 240), batch_size=BATCH_SIZE
)
val_raw = tf.keras.utils.image_dataset_from_directory(
    DATA_DIR, validation_split=0.2, subset="validation", seed=SEED,
    image_size=(240, 240), batch_size=BATCH_SIZE
)

class_names = train_raw.class_names
NUM_CLASSES = len(class_names)
print("ORDEN DE CLASES:", class_names)

# Aumento de datos realista para piezas metalicas bajo lente OV2640
data_aug = tf.keras.Sequential([
    layers.RandomFlip("horizontal_and_vertical"),
    layers.RandomRotation(0.5),
    layers.RandomTranslation(0.10, 0.10),
    layers.RandomZoom(0.18),
    layers.RandomBrightness(0.22),
    layers.RandomContrast(0.22),
])

AUTOTUNE = tf.data.AUTOTUNE
train_base = train_raw.map(preprocesar_geometria, num_parallel_calls=AUTOTUNE).cache()
val_ds = val_raw.map(preprocesar_geometria, num_parallel_calls=AUTOTUNE).cache().prefetch(AUTOTUNE)

def to_one_hot(x, y):
    return x, tf.one_hot(y, depth=NUM_CLASSES)

train_ds = (
    train_base
    .shuffle(800)
    .map(lambda x, y: (data_aug(x, training=True), y), num_parallel_calls=AUTOTUNE)
    .map(to_one_hot, num_parallel_calls=AUTOTUNE)
    .prefetch(AUTOTUNE)
)
val_oh = val_ds.map(to_one_hot, num_parallel_calls=AUTOTUNE)

# ==============================================================================
# 3. ARQUITECTURA MOBILENETV2 (ALPHA=0.50) OPTIMIZADA PARA ESP32-P4
# ==============================================================================
base_model = tf.keras.applications.MobileNetV2(
    input_shape=(128, 128, 3),
    include_top=False,
    weights="imagenet",
    alpha=0.50
)
base_model.trainable = False

inputs = layers.Input(shape=(128, 128, 3))
x = tf.keras.applications.mobilenet_v2.preprocess_input(inputs)  # [0, 255] -> [-1, 1]
x = base_model(x, training=False)
x = layers.GlobalAveragePooling2D()(x)
x = layers.Dropout(0.35)(x)
outputs = layers.Dense(
    NUM_CLASSES,
    activation="softmax",
    kernel_regularizer=tf.keras.regularizers.l2(1e-4)
)(x)

model = models.Model(inputs, outputs)

# FASE 1: Entrenamiento del cabezal denso
model.compile(
    optimizer=tf.keras.optimizers.Adam(learning_rate=1e-3),
    loss=tf.keras.losses.CategoricalCrossentropy(label_smoothing=0.05),
    metrics=["accuracy"]
)
print("\n[FASE 1] Entrenando cabezal de clasificacion...")
model.fit(train_ds, validation_data=val_oh, epochs=15)

# FASE 2: Fine-tuning de capas profundas para texturas metalicas
base_model.trainable = True
for layer in base_model.layers[:-45]:
    layer.trainable = False

model.compile(
    optimizer=tf.keras.optimizers.Adam(learning_rate=3e-5),
    loss=tf.keras.losses.CategoricalCrossentropy(label_smoothing=0.05),
    metrics=["accuracy"]
)
callbacks = [
    tf.keras.callbacks.EarlyStopping(monitor="val_accuracy", patience=7, restore_best_weights=True),
    tf.keras.callbacks.ReduceLROnPlateau(monitor="val_loss", factor=0.5, patience=3, min_lr=1e-6)
]
print("\n[FASE 2] Fine-tuning de caracteristicas...")
model.fit(train_ds, validation_data=val_oh, epochs=30, callbacks=callbacks)

# ==============================================================================
# 4. CUANTIZACION COMPLETA INT8 Y EVALUACION DE PRECISION REAL
# ==============================================================================
def representative_dataset():
    for images, _ in train_base.take(20):
        for img in images:
            yield [tf.expand_dims(tf.cast(img, tf.float32), axis=0)]

converter = tf.lite.TFLiteConverter.from_keras_model(model)
converter.optimizations = [tf.lite.Optimize.DEFAULT]
converter.representative_dataset = representative_dataset
converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
converter.inference_input_type = tf.int8
converter.inference_output_type = tf.int8

tflite_quant_model = converter.convert()

tflite_filename = "model_fasteners_int8.tflite"
with open(tflite_filename, "wb") as f:
    f.write(tflite_quant_model)

# Verificacion exacta usando el interprete INT8
interpreter = tf.lite.Interpreter(model_path=tflite_filename)
interpreter.allocate_tensors()
in_det = interpreter.get_input_details()[0]
out_det = interpreter.get_output_details()[0]
in_scale, in_zp = in_det["quantization"]
out_scale, out_zp = out_det["quantization"]

print(f"\n[CUANTIZACION] Input -> scale: {in_scale:.6f}, zp: {in_zp}")
print(f"[CUANTIZACION] Output -> scale: {out_scale:.6f}, zp: {out_zp}")

y_true, y_pred = [], []
for imgs, lbls in val_ds:
    for img, lbl in zip(imgs.numpy(), lbls.numpy()):
        q_img = np.clip(np.round(img / in_scale + in_zp), -128, 127).astype(np.int8)
        interpreter.set_tensor(in_det["index"], np.expand_dims(q_img, 0))
        interpreter.invoke()
        pred = np.argmax(interpreter.get_tensor(out_det["index"])[0])
        y_true.append(int(lbl))
        y_pred.append(int(pred))

acc_int8 = 100.0 * np.mean(np.array(y_true) == np.array(y_pred))
print(f"\n[RESULTADO INT8] Accuracy real cuantizado: {acc_int8:.2f}% ({np.sum(np.array(y_true)==np.array(y_pred))}/{len(y_true)})")
print(classification_report(y_true, y_pred, target_names=class_names))

plt.figure(figsize=(6, 5))
sns.heatmap(confusion_matrix(y_true, y_pred), annot=True, fmt="d", cmap="Blues",
            xticklabels=class_names, yticklabels=class_names)
plt.xlabel("Prediccion INT8")
plt.ylabel("Real")
plt.title("Matriz de Confusion INT8 (128x128)")
plt.show()

# ==============================================================================
# 5. EXPORTAR CABECERA C++ (.H) PARA ESP32-P4
# ==============================================================================
hex_array = ", ".join(f"0x{b:02x}" for b in tflite_quant_model)
c_header = f"""#ifndef MODEL_FASTENERS_INT8_H
#define MODEL_FASTENERS_INT8_H

// Resolucion: 128x128x3 | Cuantizacion: INT8
// Clases: {', '.join(class_names)}
alignas(16) const unsigned char model_fasteners_int8_tflite[] = {{
  {hex_array}
}};
const unsigned int model_fasteners_int8_tflite_len = {len(tflite_quant_model)};

#endif
"""

header_filename = "model_fasteners_int8.h"
with open(header_filename, "w") as f:
    f.write(c_header)

print(f"[OK] Tamano final del modelo: {len(tflite_quant_model)/1024:.1f} KB")

from google.colab import files
files.download(header_filename)
files.download(tflite_filename)
