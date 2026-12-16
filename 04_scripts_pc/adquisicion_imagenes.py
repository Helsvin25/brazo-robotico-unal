import cv2
import numpy as np
import requests
import os
import time

# IP fija del SoftAP del AI Thinker ESP32-CAM (puedes presionar Enter para usar 192.168.4.1)
ip_input = input("Ingresa la IP del ESP32-CAM [Enter para 192.168.4.1]: ").strip()
ESP32_IP = ip_input if ip_input else "192.168.4.1"
BASE_URL = f"http://{ESP32_IP}"
CAPTURE_URL = f"{BASE_URL}/capture"

BASE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dataset_propio")
CLASES = {
    ord('1'): "1_tuerca",
    ord('2'): "2_tornillo",
    ord('3'): "3_arandela",
    ord('4'): "4_fondo"
}

for nombre in CLASES.values():
    os.makedirs(os.path.join(BASE_DIR, nombre), exist_ok=True)

clase_actual = "1_tuerca"
rafaga = False
ultimo_guardado = 0

sesion = requests.Session()
sesion.headers.update({"Connection": "close"})

print("[INFO] Probando conexion con el ESP32-CAM...")
try:
    r_test = sesion.get(CAPTURE_URL, timeout=4)
    if r_test.status_code == 200:
        print(f"[OK] Camara conectada en {BASE_URL}")
    else:
        print(f"[AVISO] Codigo HTTP recibido: {r_test.status_code}")
except Exception as e:
    print(f"[AVISO] No se pudo conectar aun ({e}). Verifica que estes en el Wi-Fi CAM_BRAZO_P4.")

print("\n=== RECOLECTOR DE DATASET PROPIO (OV2640 - AI Thinker) ===")
print("Teclas [1-4]: Cambiar clase | [ESPACIO]: 1 foto | [R]: Rafaga | [Q]: Salir")

def guardar_imagen(img, clase):
    ruta_clase = os.path.join(BASE_DIR, clase)
    total = len([f for f in os.listdir(ruta_clase) if f.endswith(".jpg")])
    nombre_archivo = f"{clase}_{total + 1:04d}_{int(time.time()*1000)%10000}.jpg"
    ruta_completa = os.path.join(ruta_clase, nombre_archivo)
    img_240 = cv2.resize(img, (240, 240), interpolation=cv2.INTER_AREA)
    cv2.imwrite(ruta_completa, img_240)
    return total + 1

while True:
    try:
        resp = sesion.get(CAPTURE_URL, timeout=(3, 5))
        if resp.status_code == 200 and len(resp.content) > 100:
            arr = np.frombuffer(resp.content, dtype=np.uint8)
            frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if frame is not None:
                vista = cv2.resize(frame, (480, 360))
                conteo = len([f for f in os.listdir(os.path.join(BASE_DIR, clase_actual)) if f.endswith(".jpg")])
                
                cv2.putText(vista, f"Clase: {clase_actual} ({conteo} imgs)", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                estado_rafaga = "RAFAGA: ON" if rafaga else "RAFAGA: OFF"
                color_rafaga = (0, 0, 255) if rafaga else (0, 255, 255)
                cv2.putText(vista, estado_rafaga, (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, color_rafaga, 2)
                cv2.putText(vista, "[1]Tuerca [2]Tornillo [3]Arandela [4]Fondo", (10, 345),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

                cv2.imshow("Dataset OV2640 - Brazo UNAL", vista)

                if rafaga and (time.time() - ultimo_guardado) >= 0.25:
                    n = guardar_imagen(frame, clase_actual)
                    ultimo_guardado = time.time()
                    print(f"[RAFAGA] Guardada {clase_actual} #{n}")

    except Exception as e:
        print(f"[AVISO] Reintentando frame: {e}")
        time.sleep(0.3)

    tecla = cv2.waitKey(30) & 0xFF
    if tecla == ord('q') or tecla == ord('Q'):
        break
    elif tecla in CLASES:
        clase_actual = CLASES[tecla]
        print(f"[CLASE] Seleccionada: {clase_actual}")
    elif tecla == 32:  # Espacio
        if 'frame' in locals() and frame is not None:
            n = guardar_imagen(frame, clase_actual)
            print(f"[CAPTURA] Guardada {clase_actual} #{n}")
    elif tecla == ord('r') or tecla == ord('R'):
        rafaga = not rafaga
        print(f"[MODO] Rafaga {'ACTIVADA' if rafaga else 'DESACTIVADA'}")

cv2.destroyAllWindows()