import os
import time
import cv2
import numpy as np
import requests

ESP32_IP = "192.168.1.100"
CAPTURE_URL = f"http://{ESP32_IP}/capture"
BASE_DIR = os.path.join(os.path.dirname(__file__), "dataset", "raw")

CLASES = {
    ord("1"): "arandela",
    ord("2"): "resorte",
    ord("3"): "tornillo",
    ord("4"): "tuerca",
    ord("5"): "vacio",
}

for nombre in CLASES.values():
    os.makedirs(os.path.join(BASE_DIR, nombre), exist_ok=True)

def contar_imagenes():
    return {c: len(os.listdir(os.path.join(BASE_DIR, c))) for c in CLASES.values()}

def obtener_frame():
    resp = requests.get(CAPTURE_URL, timeout=3)
    arr = np.frombuffer(resp.content, dtype=np.uint8)
    return cv2.imdecode(arr, cv2.IMREAD_COLOR)

def main():
    clase_activa = "arandela"
    rafaga = False
    ultimo_guardado = 0.0

    print("=== RECOLECTOR DE DATASET PROPIO (OV5640) ===")
    print("Teclas [1-5]: Cambiar clase | [ESPACIO]: Capturar 1 foto | [R]: Activar/Desactivar rafaga | [Q]: Salir")

    while True:
        try:
            frame = obtener_frame()
            if frame is None:
                continue
        except Exception as e:
            print(f"[AVISO] Esperando respuesta de {CAPTURE_URL}: {e}")
            time.sleep(0.5)
            continue

        ahora = time.time()
        if rafaga and (ahora - ultimo_guardado >= 0.25):
            ruta = os.path.join(BASE_DIR, clase_activa, f"{clase_activa}_{int(ahora*1000)}.jpg")
            cv2.imwrite(ruta, frame)
            ultimo_guardado = ahora

        vista = frame.copy()
        conteos = contar_imagenes()
        estado_rafaga = "RAFAGA ON" if rafaga else "MANUAL"
        cv2.putText(vista, f"Clase: {clase_activa.upper()} ({estado_rafaga})", (8, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        resumen = f"A:{conteos['arandela']} R:{conteos['resorte']} To:{conteos['tornillo']} Tu:{conteos['tuerca']} V:{conteos['vacio']}"
        cv2.putText(vista, resumen, (8, 228), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)

        cv2.imshow("Dataset OV5640 - Brazo UNAL", vista)
        key = cv2.waitKey(1) & 0xFF

        if key in CLASES:
            clase_activa = CLASES[key]
            rafaga = False
        elif key == ord(" "):
            ruta = os.path.join(BASE_DIR, clase_activa, f"{clase_activa}_{int(time.time()*1000)}.jpg")
            cv2.imwrite(ruta, frame)
            print(f"[GUARDADA] {ruta}")
        elif key == ord("r"):
            rafaga = not rafaga
        elif key == ord("q"):
            break

    cv2.destroyAllWindows()
    print("Conteo final:", contar_imagenes())

if __name__ == "__main__":
    main()
