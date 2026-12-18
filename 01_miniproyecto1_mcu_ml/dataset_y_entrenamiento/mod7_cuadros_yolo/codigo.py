import serial
import serial.tools.list_ports
import numpy as np
import cv2

# ==========================================
# CONFIGURACIÓN PUERTO SERIE
# ==========================================
PUERTO_COM = "COM17"  # Puerto real de tu ESP32-S3-CAM
BAUDRATE = 921600

CLASSES = ["1_tuerca", "2_tornillo", "3_arandela", "4_resorte", "5_fondo"]
COLORS = {
    0: (0, 220, 0),     # Verde -> Tuerca
    1: (255, 160, 0),   # Azul/Cian -> Tornillo
    2: (0, 215, 255),   # Amarillo -> Arandela
    3: (220, 0, 220),   # Magenta -> Resorte
    4: (140, 140, 140)  # Gris -> Fondo
}
FRAME_BYTES = 96 * 96 * 2  # 18432 bytes

print("Puertos disponibles:", [p.device for p in serial.tools.list_ports.comports()])
ser = serial.Serial(PUERTO_COM, BAUDRATE, timeout=2)
print(f"[OK] Conectado a {PUERTO_COM}. Mostrando inferencia ejecutada en ESP32-S3-CAM...")

def esperar_cabecera(s):
    while True:
        b1 = s.read(1)
        if not b1:
            return None
        if b1 == b"\xAA":
            b2 = s.read(1)
            if b2 == b"\x55":
                meta = s.read(4)
                if len(meta) == 4:
                    return meta

while True:
    meta = esperar_cabecera(ser)
    if meta is None:
        continue

    class_id = meta[0]
    conf = meta[1]
    dt_ms = meta[2] | (meta[3] << 8)

    raw_img = ser.read(FRAME_BYTES)
    if len(raw_img) != FRAME_BYTES or class_id >= len(CLASSES):
        continue

    # Decodificar RGB565 Big-Endian proveniente del OV3660
    rgb565 = np.frombuffer(raw_img, dtype=">u2").reshape((96, 96))
    r = ((rgb565 >> 11) & 0x1F) << 3
    g = ((rgb565 >> 5)  & 0x3F) << 2
    b = (rgb565 & 0x1F) << 3
    bgr = np.dstack((b, g, r)).astype(np.uint8)

    # Escalar a 480x480 con interpolación suave
    display = cv2.resize(bgr, (480, 480), interpolation=cv2.INTER_CUBIC)

    # Dibujar cuadro estilo YOLO con el resultado calculado por el ESP32-S3
    color = COLORS.get(class_id, (0, 255, 0))
    x1, y1, x2, y2 = 45, 45, 435, 435

    if class_id != 4 and conf >= 70:
        label = f"{CLASSES[class_id]} {conf}% (S3: {dt_ms}ms)"
        cv2.rectangle(display, (x1, y1), (x2, y2), color, 3)
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)
        cv2.rectangle(display, (x1, y1 - th - 12), (x1 + tw + 10, y1), color, -1)
        cv2.putText(display, label, (x1 + 5, y1 - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (15, 15, 15), 2)
    else:
        cv2.rectangle(display, (x1, y1), (x2, y2), (120, 120, 120), 1)
        cv2.putText(display, f"{CLASSES[class_id]} ({conf}%) | S3: {dt_ms}ms",
                    (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)

    cv2.putText(display, "Inferencia TinyML: 100% ESP32-S3-CAM", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

    cv2.imshow("MiniProyecto 1 - Inferencia en ESP32-S3-CAM", display)
    if (cv2.waitKey(1) & 0xFF) in (ord("q"), ord("Q")):
        break

ser.close()
cv2.destroyAllWindows()