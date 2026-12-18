import cv2
import numpy as np
import requests
import os
import time
import zipfile

# ==============================================================================
# 1. CONFIGURACION DE RED (HOTSPOT 'raspi' / ESP32-CAM)
# ==============================================================================
ESP32_IP = input("Ingresa la IP de la ESP32-CAM [Enter = 10.42.0.50]: ").strip() or "10.42.0.50"
BASE_URL = f"http://{ESP32_IP}"
CAPTURE_URL = f"{BASE_URL}/capture"

# Directorio de salida para las 4 clases actuales
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BASE_DIR = os.path.join(SCRIPT_DIR, "dataset_propio")
ZIP_PATH = os.path.join(SCRIPT_DIR, "dataset_propio.zip")

CLASES = {
    ord('1'): "1_tuerca",
    ord('2'): "2_tornillo",
    ord('3'): "3_arandela",
    ord('4'): "4_fondo",
}

for nombre in CLASES.values():
    os.makedirs(os.path.join(BASE_DIR, nombre), exist_ok=True)


def contar_imagenes():
    """Cuenta las imagenes actuales por clase."""
    conteo = {}
    for nombre in CLASES.values():
        carpeta = os.path.join(BASE_DIR, nombre)
        conteo[nombre] = len([
            f for f in os.listdir(carpeta)
            if f.lower().endswith((".jpg", ".jpeg", ".png"))
        ])
    return conteo


def empaquetar_zip():
    """Comprime la carpeta dataset_propio en dataset_propio.zip para Google Colab."""
    total = 0
    with zipfile.ZipFile(ZIP_PATH, "w", zipfile.ZIP_DEFLATED) as z:
        for nombre in CLASES.values():
            carpeta = os.path.join(BASE_DIR, nombre)
            for archivo in os.listdir(carpeta):
                if archivo.lower().endswith((".jpg", ".jpeg", ".png")):
                    ruta_completa = os.path.join(carpeta, archivo)
                    ruta_relativa = os.path.join("dataset_propio", nombre, archivo)
                    z.write(ruta_completa, ruta_relativa)
                    total += 1
    print(f"[OK] Dataset comprimido en '{ZIP_PATH}' ({total} imagenes en total).")


# ==============================================================================
# 2. BUCLE DE ADQUISICION EN VIVO DESDE /capture
# ==============================================================================
print("\n========================================================")
print("  ADQUISICION DE DATASET - ESP32-CAM (HOTSPOT 'raspi')")
print("========================================================")
print(f"Conectando a: {CAPTURE_URL}")
print("Controles en la ventana de video:")
print("  [1] Guardar en 1_tuerca")
print("  [2] Guardar en 2_tornillo")
print("  [3] Guardar en 3_arandela")
print("  [4] Guardar en 4_fondo")
print("  [z] Generar dataset_propio.zip")
print("  [q] Salir y empaquetar zip automaticamente")
print("========================================================\n")

sesion = requests.Session()
conteo = contar_imagenes()
ultimo_msg = "Listo para capturar"
ultimo_msg_t = time.time()

while True:
    try:
        resp = sesion.get(CAPTURE_URL, timeout=3.0)
        if resp.status_code != 200:
            print(f"[WARN] HTTP {resp.status_code} desde {CAPTURE_URL}")
            time.sleep(0.2)
            continue

        arr = np.frombuffer(resp.content, dtype=np.uint8)
        frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is None:
            continue

    except requests.exceptions.RequestException:
        print(f"[ERROR] Sin respuesta de {CAPTURE_URL}. Reintentando...")
        time.sleep(0.5)
        continue

    # Vista previa con recuadro guia del recorte central del 80%
    vista = frame.copy()
    h, w = vista.shape[:2]
    margin_x = int(w * 0.10)
    margin_y = int(h * 0.10)
    cv2.rectangle(vista, (margin_x, margin_y), (w - margin_x, h - margin_y), (0, 255, 0), 1)

    # Mostrar contadores por clase en pantalla
    y_txt = 20
    for tecla, nombre in CLASES.items():
        texto = f"[{chr(tecla)}] {nombre}: {conteo[nombre]}"
        cv2.putText(vista, texto, (8, y_txt), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1, cv2.LINE_AA)
        y_txt += 18

    if time.time() - ultimo_msg_t < 1.5:
        cv2.putText(vista, ultimo_msg, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

    cv2.imshow("Captura Dataset ESP32-CAM", vista)
    key = cv2.waitKey(1) & 0xFF

    if key in CLASES:
        clase = CLASES[key]
        nombre_archivo = f"{clase}_{int(time.time() * 1000)}.jpg"
        ruta_salida = os.path.join(BASE_DIR, clase, nombre_archivo)
        cv2.imwrite(ruta_salida, frame)
        conteo[clase] += 1
        ultimo_msg = f"Guardado: {clase}/{nombre_archivo}"
        ultimo_msg_t = time.time()
        print(f"[OK] {ultimo_msg} (total {clase}: {conteo[clase]})")

    elif key == ord('z'):
        empaquetar_zip()
        ultimo_msg = "dataset_propio.zip actualizado"
        ultimo_msg_t = time.time()

    elif key == ord('q'):
        break

cv2.destroyAllWindows()
sesion.close()

# Empaquetar automaticamente al cerrar si hay imagenes
if sum(conteo.values()) > 0:
    empaquetar_zip()
