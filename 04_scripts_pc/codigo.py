import os
import datetime
import cv2
import numpy as np
import requests
import time
from collections import deque

try:
    from ai_edge_litert.interpreter import Interpreter
except ImportError:
    try:
        import tensorflow as tf
        Interpreter = tf.lite.Interpreter
    except ImportError:
        from tflite_runtime.interpreter import Interpreter

CAPTURE_URL = "http://192.168.4.1/capture"

# Buscar automaticamente model_test.tflite en la carpeta actual o en la raiz del proyecto
BASE_SCRIPT = os.path.dirname(os.path.abspath(__file__))
RUTAS_POSIBLES = [
    os.path.join(BASE_SCRIPT, "model_test.tflite"),
    os.path.join(BASE_SCRIPT, "..", "model_test.tflite"),
]

MODEL_PATH = next((os.path.abspath(p) for p in RUTAS_POSIBLES if os.path.exists(p)), None)
if MODEL_PATH is None:
    raise FileNotFoundError(
        "No se encontro 'model_test.tflite' ni en mod7_cuadros_yolo ni en la raiz MiniProyecto."
    )

CLASES = ["1_tuerca", "2_tornillo", "3_arandela", "4_fondo"]
UMBRAL_CONFIANZA = 0.75
historial_preds = deque(maxlen=3)

# Verificar archivo cargado
mtime = datetime.datetime.fromtimestamp(os.path.getmtime(MODEL_PATH)).strftime("%Y-%m-%d %H:%M:%S")
print(f"[INFO] Archivo cargado: {MODEL_PATH}")
print(f"[INFO] Fecha de modificacion: {mtime}")

interpreter = Interpreter(model_path=MODEL_PATH)
interpreter.allocate_tensors()
in_det = interpreter.get_input_details()[0]
out_det = interpreter.get_output_details()[0]

INPUT_H = int(in_det["shape"][1])
INPUT_W = int(in_det["shape"][2])
NUM_SALIDAS = int(out_det["shape"][-1])
in_scale, in_zp = in_det["quantization"]
out_scale, out_zp = out_det["quantization"]

print(f"[OK] Resolucion del modelo: {INPUT_W}x{INPUT_H} | Salidas: {NUM_SALIDAS}")
if NUM_SALIDAS != len(CLASES):
    print(f"[ALERTA] Se esperaban {len(CLASES)} salidas pero el modelo tiene {NUM_SALIDAS}.")
    CLASES = [CLASES[i] if i < len(CLASES) else f"Clase_{i}" for i in range(NUM_SALIDAS)]

sesion = requests.Session()

def preprocesar_frame_esp32cam(frame_bgr):
    # 1. Igualar escala de captura del dataset (240x240)
    img_240 = cv2.resize(frame_bgr, (240, 240), interpolation=cv2.INTER_AREA)
    # 2. Recorte central del 80% (192x192)
    crop = img_240[24:216, 24:216]
    # 3. Redimensionar a 128x128 y convertir BGR -> RGB
    img_resized = cv2.resize(crop, (INPUT_W, INPUT_H), interpolation=cv2.INTER_AREA)
    img_rgb = cv2.cvtColor(img_resized, cv2.COLOR_BGR2RGB).astype(np.float32)
    # 4. Cuantizar a INT8
    q_img = np.clip(np.round(img_rgb / in_scale + in_zp), -128, 127).astype(np.int8)
    return np.expand_dims(q_img, axis=0)

print("[INFO] Conectando a http://192.168.4.1/capture (Pulsa 'Q' para salir)")

while True:
    t0 = time.time()
    try:
        resp = sesion.get(CAPTURE_URL, timeout=(2, 4))
        if resp.status_code != 200 or len(resp.content) < 100:
            continue

        arr = np.frombuffer(resp.content, dtype=np.uint8)
        frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is None:
            continue

        tensor_in = preprocesar_frame_esp32cam(frame)
        interpreter.set_tensor(in_det["index"], tensor_in)
        interpreter.invoke()

        raw_out = interpreter.get_tensor(out_det["index"])[0]
        probs = (raw_out.astype(np.float32) - out_zp) * out_scale
        idx_max = int(np.argmax(probs))
        conf = float(probs[idx_max])

        historial_preds.append(idx_max if conf >= UMBRAL_CONFIANZA else -1)

        if len(historial_preds) == 3 and len(set(historial_preds)) == 1 and historial_preds[0] != -1:
            estado_txt = f"CONFIRMADO: {CLASES[historial_preds[0]]} ({conf*100:.1f}%)"
            color = (0, 255, 0)
        else:
            estado_txt = f"ANALIZANDO... ({CLASES[idx_max]}: {conf*100:.1f}%)"
            color = (0, 200, 255)

        fps = 1.0 / max(time.time() - t0, 1e-4)

        # Visualizacion con barras de probabilidad por clase
        vista = cv2.resize(frame, (640, 480))
        cv2.rectangle(vista, (64, 48), (576, 432), (255, 255, 0), 2)
        cv2.rectangle(vista, (0, 0), (640, 45), (20, 20, 20), -1)
        cv2.putText(vista, f"{estado_txt} | {fps:.1f} FPS", (12, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.72, color, 2)

        # Mostrar porcentaje de cada clase en la esquina inferior izquierda
        for i, nombre in enumerate(CLASES):
            y_pos = 370 + i * 24
            p_val = max(0.0, min(1.0, float(probs[i])))
            cv2.putText(vista, f"{nombre}: {p_val*100:5.1f}%", (15, y_pos),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

        cv2.imshow(f"Validacion RNA INT8 ({INPUT_W}x{INPUT_H})", vista)

    except Exception as e:
        print(f"[ERROR] {type(e).__name__}: {e}")
        time.sleep(0.3)

    if (cv2.waitKey(1) & 0xFF) in [ord('q'), ord('Q')]:
        break

cv2.destroyAllWindows()