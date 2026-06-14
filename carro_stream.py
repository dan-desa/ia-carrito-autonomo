#!/usr/bin/env python3
"""
carro_stream.py — Carro autonomo final.
Motores via Arduino serial. Camara con filtro IR. Stream Flask en http://<IP>:5000

LOGICA:
  - La red neuronal sigue la linea amarilla a VEL_BASE (35%).
  - Mientras HAYA linea, NINGUN comando de interseccion se ejecuta (anti-softlock).
  - Los ArUco solo indican hacia donde curvar; se guardan en cola.
  - Al PERDER la linea con comando en cola -> gira al lado indicado al 100%.
  - STOP (ArUco 6): solo valido si hubo >=2 intersecciones desde el ultimo STOP.
  - Sin comando al perder linea -> retrocede y oscila buscando linea.
  - Antichoque: sensor < DIST_CHOQUE -> detener (maxima prioridad).
  - Giros: un solo lado al 100%, el otro en 0.
"""

import math
import threading
import time

import cv2
import numpy as np
import serial
import RPi.GPIO as GPIO
from flask import Flask, Response
from picamera2 import Picamera2

# ═══════════════════════════════════════════════════════════════════════════════
# CONFIGURACION
# ═══════════════════════════════════════════════════════════════════════════════
CAM_W, CAM_H  = 640, 480
PUERTO_SERIAL = '/dev/ttyAMA0'
BAUDIOS       = 9600

# Sensores ultrasonicos (BCM)
SENSORES = [
    ("frente", 23, 24),
    ("izq",    17, 27),
    ("der",    22, 10),
]
DIST_MAX     = 100.0
DIST_CHOQUE  = 3.0     # cm — minimo detectable + 1; por debajo = anti-choque

# Deteccion de linea
CORTE_Y     = int(CAM_H * 0.4)
COLOR_BAJO  = np.array([15,  80,  80], np.uint8)
COLOR_ALTO  = np.array([40, 255, 255], np.uint8)
AREA_MIN    = 150
ASPECTO_MAX = 2.5
CONF_MIN    = 0.08     # confianza minima para considerar la linea valida

# Velocidades / tiempos
VEL_BASE       = 35    # seguimiento de linea (red neuronal escalada a esto)
VEL_GIRO       = 100   # giros e intersecciones: SIEMPRE 100%, un solo lado
STOP_SECS      = 3.0
MAX_GIRO_SECS  = 3.0   # timeout girando buscando linea
RETRO_SECS     = 0.5   # retroceso al buscar linea sin comando
OSCILA_SECS    = 0.6   # cada barrido al oscilar buscando linea
MIN_INTER_STOP = 2     # intersecciones necesarias entre dos STOP

# ═══════════════════════════════════════════════════════════════════════════════
# PESOS RED NEURONAL — MLP 3→10→2  (entrenado con pista4 espejeada)
# Salida normalizada /90; se reescala a VEL_BASE en lane_nn()
# ═══════════════════════════════════════════════════════════════════════════════
LANE_HIDDEN_WEIGHTS = [
    [3.14364, -8.51190, -0.51635, -2.07418, -3.24745, 0.60272, 0.46994, -5.61741, 0.63828, 1.98873],
    [-0.31271, -0.08577, 0.25265, -0.13068, -0.12137, -0.72662, 0.27729, 0.06194, 0.13723, -0.76326],
    [4.97046, 1.54848, -2.44739, 4.73776, -2.40856, -6.55447, -0.71293, -1.69061, 3.62120, -0.93143],
]
LANE_HIDDEN_BIAS = [-2.62081, -1.23280, -0.18439, -1.43967, 0.49507, 2.52896, 0.22269, -1.34476, -2.23292, 0.01623]
LANE_OUTPUT_WEIGHTS = [
    [-1.05706, -2.00606], [-2.17017, 1.16027],
    [-1.71313, -0.78316], [-0.18183, 1.35669],
    [1.82789, -2.32869],  [1.43477, 0.58286],
    [-0.53887, -0.02345], [-1.51794, 0.03954],
    [1.91658, 0.14676],   [-1.56116, 1.11375],
]
LANE_OUTPUT_BIAS = [-0.05324, -0.42923]
N_LANE_HIDDEN    = len(LANE_HIDDEN_BIAS)

# ═══════════════════════════════════════════════════════════════════════════════
# ARUCO
# ═══════════════════════════════════════════════════════════════════════════════
ARUCO_DICT   = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
ARUCO_PARAMS = cv2.aruco.DetectorParameters()
ARUCO_DET    = cv2.aruco.ArucoDetector(ARUCO_DICT, ARUCO_PARAMS)
ARUCO_MAPA   = {
    0: "INTERSECCION_CRUZ",
    1: "INTERSECCION_T",
    2: "INTERSECCION_ESQUINA",       # esquina derecha
    3: "INTERSECCION_L",
    4: "INTERSECCION_ESQUINA_IZQ",   # esquina izquierda
    5: "INTERSECCION_L_INV",
    6: "STOP",
}
# Hacia donde curva cada cartel
GIRO_ARUCO = {
    "INTERSECCION_ESQUINA":     "der",
    "INTERSECCION_ESQUINA_IZQ": "izq",
    "INTERSECCION_T":           "der",   # default derecha
    "INTERSECCION_L":           "der",
    "INTERSECCION_L_INV":       "izq",
    "INTERSECCION_CRUZ":        "recto",
}

# ═══════════════════════════════════════════════════════════════════════════════
# ESTADO
# ═══════════════════════════════════════════════════════════════════════════════
class E:
    SIGUIENDO = "SIGUIENDO LINEA"
    STOP      = "STOP (3s)"
    GIRANDO   = "GIRANDO INTERSECCION"
    BUSCANDO  = "BUSCANDO LINEA"
    CHOQUE    = "ANTI-CHOQUE"

_lock  = threading.Lock()
shared = {
    "frame":          None,
    "estado":         E.SIGUIENDO,
    "aruco_lista":    [],
    "comando_cola":   None,   # comando de giro/STOP en espera
    "inter_desde_stop": MIN_INTER_STOP,  # arranca permitiendo STOP
    "linea_visible":  False,
    "cx_norm":        0.0,
    "confianza":      0.0,
    "distancias":     {"frente": DIST_MAX, "izq": DIST_MAX, "der": DIST_MAX},
    "vel_izq":        0.0,
    "vel_der":        0.0,
    "historial":      [],
    "accion_actual":  "",
}

# ═══════════════════════════════════════════════════════════════════════════════
# GPIO — SENSORES
# ═══════════════════════════════════════════════════════════════════════════════
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)
for _, trig, echo in SENSORES:
    GPIO.setup(trig, GPIO.OUT)
    GPIO.setup(echo, GPIO.IN)
    GPIO.output(trig, False)

def medir_uno(trig, echo, timeout=0.02):
    GPIO.output(trig, True)
    time.sleep(0.00001)
    GPIO.output(trig, False)
    t0 = time.time()
    while GPIO.input(echo) == 0:
        if time.time() - t0 > timeout: return DIST_MAX
    t1 = time.time()
    while GPIO.input(echo) == 1:
        if time.time() - t1 > timeout: return DIST_MAX
    d = (time.time() - t1) * 17150
    return min(d, DIST_MAX) if d > 0 else DIST_MAX

def leer_sensores():
    out = {}
    for nombre, trig, echo in SENSORES:
        out[nombre] = medir_uno(trig, echo)
        time.sleep(0.01)
    return out

# ═══════════════════════════════════════════════════════════════════════════════
# SERIAL — MOTORES
# ═══════════════════════════════════════════════════════════════════════════════
_ser = None

def iniciar_serial():
    global _ser
    try:
        _ser = serial.Serial(PUERTO_SERIAL, BAUDIOS, timeout=1)
        time.sleep(2)
        print(f"Arduino conectado en {PUERTO_SERIAL}")
    except Exception as e:
        print(f"ERROR serial: {e}")

def set_motors(v_izq, v_der):
    if _ser:
        i = int(max(-100, min(100, v_izq)))
        d = int(max(-100, min(100, v_der)))
        _ser.write(f"{i},{d}\n".encode())

def detener():
    if _ser: _ser.write(b"0,0\n")

# ═══════════════════════════════════════════════════════════════════════════════
# RED NEURONAL
# ═══════════════════════════════════════════════════════════════════════════════
def lane_nn(cx, cy, conf):
    x   = [cx, cy, conf]
    hid = [math.tanh(sum(x[i]*LANE_HIDDEN_WEIGHTS[i][j] for i in range(3))
                     + LANE_HIDDEN_BIAS[j]) for j in range(N_LANE_HIDDEN)]
    out = [math.tanh(sum(hid[j]*LANE_OUTPUT_WEIGHTS[j][k] for j in range(N_LANE_HIDDEN))
                     + LANE_OUTPUT_BIAS[k]) for k in range(2)]
    # out en [-1,1]; reescalar a VEL_BASE
    return out[0]*VEL_BASE, out[1]*VEL_BASE

# ═══════════════════════════════════════════════════════════════════════════════
# DETECCION DE LINEA — misma logica que el detector funcional
# ═══════════════════════════════════════════════════════════════════════════════
def detectar_linea(imagen):
    roi     = imagen[CORTE_Y:CAM_H, :]
    hsv     = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mascara = cv2.inRange(hsv, COLOR_BAJO, COLOR_ALTO)
    nucleo  = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, nucleo)
    mascara = cv2.dilate(mascara, nucleo, iterations=2)

    cnts, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    area_max = 0; mejor = None
    for c in cnts:
        a = cv2.contourArea(c)
        if a < AREA_MIN: continue
        x,y,w,h = cv2.boundingRect(c)
        if h == 0: continue
        if float(w)/h < ASPECTO_MAX and a > area_max:
            area_max = a; mejor = c

    if mejor is None:
        return None, mascara

    M = cv2.moments(mejor)
    if M["m00"] == 0:
        return None, mascara

    cx_roi = int(M["m10"]/M["m00"])
    cy_roi = int(M["m01"]/M["m00"])
    roi_h  = CAM_H - CORTE_Y
    cx_n   = (cx_roi - CAM_W/2.0) / (CAM_W/2.0)
    cy_n   = (cy_roi - roi_h/2.0) / (roi_h/2.0)
    conf   = min(1.0, area_max / (CAM_W*roi_h*0.15))
    return (cx_n, cy_n, conf, cx_roi, cy_roi), mascara

def detectar_aruco(frame):
    corners, ids, _ = ARUCO_DET.detectMarkers(frame[:, :, 1])
    if ids is None: return []
    return [(ARUCO_MAPA[int(a)], corners[i][0].astype(np.int32))
            for i, a in enumerate(ids.flatten()) if int(a) in ARUCO_MAPA]

# ═══════════════════════════════════════════════════════════════════════════════
# ANOTACION
# ═══════════════════════════════════════════════════════════════════════════════
COLOR_EST = {
    E.SIGUIENDO:(0,200,0), E.STOP:(0,0,220), E.GIRANDO:(200,120,0),
    E.BUSCANDO:(0,140,255), E.CHOQUE:(0,0,255),
}

def anotar(imagen, resultado, mascara, st, aruco, vi, vd, dist, accion, comando):
    f = imagen.copy()
    h, w = f.shape[:2]

    cv2.line(f, (0, CORTE_Y), (w, CORTE_Y), (255,255,255), 1)

    overlay = np.zeros_like(f)
    overlay[CORTE_Y:][mascara > 0] = [0, 200, 255]
    f = cv2.addWeighted(f, 1.0, overlay, 0.4, 0)

    if resultado:
        cx_n, cy_n, conf, cx_roi, cy_roi = resultado
        cyg = cy_roi + CORTE_Y
        cv2.circle(f, (cx_roi, cyg), 8, (0,0,255), -1)
        cv2.line(f, (w//2, h), (cx_roi, cyg), (255,0,0), 2)

    for codigo, pts in aruco:
        cv2.polylines(f, [pts.reshape(-1,1,2)], True, (0,255,160), 2)
        x0,y0 = int(pts[:,0].min()), int(pts[:,1].min())
        cv2.rectangle(f,(x0,y0-22),(x0+len(codigo)*9+4,y0-2),(20,20,20),-1)
        cv2.putText(f, codigo, (x0+2,y0-6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0,255,160), 1)

    col = COLOR_EST.get(st, (180,180,180))
    cv2.rectangle(f,(0,0),(280,28),(20,20,20),-1)
    cv2.putText(f, st, (6,20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)

    cv2.putText(f, f"F:{dist['frente']:.0f} I:{dist['izq']:.0f} D:{dist['der']:.0f}",
                (w-220,20), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180,180,180), 1)

    if comando:
        cv2.rectangle(f,(0,h-72),(w,h-50),(40,30,10),-1)
        cv2.putText(f, f"En cola: {comando}", (6,h-56),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (180,200,255), 1)
    if accion:
        cv2.rectangle(f,(0,h-50),(w,h-26),(20,20,40),-1)
        cv2.putText(f, accion, (6,h-32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (180,255,200), 1)

    cv2.rectangle(f,(0,h-24),(w,h),(20,20,20),-1)
    cv2.putText(f, f"I:{vi:+.0f}  D:{vd:+.0f}", (6,h-7),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (180,180,180), 1)
    cv2.putText(f, time.strftime("%H:%M:%S"), (w-90,h-7),
                cv2.FONT_HERSHEY_SIMPLEX, 0.35, (90,90,90), 1)
    return f

# ═══════════════════════════════════════════════════════════════════════════════
# HILO CAMARA
# ═══════════════════════════════════════════════════════════════════════════════
def hilo_camara():
    cam = Picamera2()
    config = cam.create_preview_configuration(
        main={"size": (CAM_W, CAM_H), "format": "RGB888"})
    cam.configure(config)
    cam.start()
    time.sleep(2)

    while True:
        imagen = cam.capture_array()
        imagen = cv2.rotate(imagen, cv2.ROTATE_180)

        resultado, mascara = detectar_linea(imagen)
        aruco = detectar_aruco(imagen)

        with _lock:
            shared["aruco_lista"] = aruco

            if resultado and resultado[2] > CONF_MIN:
                shared["linea_visible"] = True
                shared["cx_norm"]       = resultado[0]
                shared["confianza"]     = resultado[2]
            else:
                shared["linea_visible"] = False
                shared["confianza"]     = resultado[2] if resultado else 0.0

            # Guardar comando ArUco en cola (sin cooldown de tiempo)
            if aruco and shared["comando_cola"] is None:
                codigo = aruco[0][0]
                if codigo == "STOP":
                    # Solo aceptar STOP si hubo suficientes intersecciones
                    if shared["inter_desde_stop"] >= MIN_INTER_STOP:
                        shared["comando_cola"] = codigo
                        shared["historial"].append(
                            f"{time.strftime('%H:%M:%S')}  {codigo} (en cola)")
                        shared["historial"] = shared["historial"][-6:]
                else:
                    shared["comando_cola"] = codigo
                    shared["historial"].append(
                        f"{time.strftime('%H:%M:%S')}  {codigo} (en cola)")
                    shared["historial"] = shared["historial"][-6:]

            shared["frame"] = anotar(
                imagen, resultado, mascara, shared["estado"],
                aruco, shared["vel_izq"], shared["vel_der"],
                shared["distancias"], shared["accion_actual"],
                shared["comando_cola"])
        time.sleep(0.03)

# ═══════════════════════════════════════════════════════════════════════════════
# HILO SENSORES
# ═══════════════════════════════════════════════════════════════════════════════
def hilo_sensores():
    while True:
        d = leer_sensores()
        with _lock:
            shared["distancias"] = d
        time.sleep(0.08)

# ═══════════════════════════════════════════════════════════════════════════════
# MANIOBRAS — giro un solo lado al 100%
# ═══════════════════════════════════════════════════════════════════════════════
def girar(direccion):
    """Giro al 100% activando un solo lado."""
    if direccion == "der":
        set_motors(VEL_GIRO, 0)     # solo motor izquierdo -> gira a la derecha
    else:
        set_motors(0, VEL_GIRO)     # solo motor derecho   -> gira a la izquierda

def girar_hasta_linea(direccion):
    with _lock:
        shared["estado"]        = E.GIRANDO
        shared["accion_actual"] = f"Girando {direccion} hasta linea"
    girar(direccion)
    time.sleep(0.3)   # salir de la interseccion antes de buscar
    t0 = time.time()
    while time.time() - t0 < MAX_GIRO_SECS:
        with _lock:
            lin  = shared["linea_visible"]
            dist = dict(shared["distancias"])
        # Anti-choque durante el giro
        if min(dist.values()) < DIST_CHOQUE:
            detener()
            break
        if lin:
            break
        time.sleep(0.03)
    detener()

def buscar_linea_sin_comando():
    """Retrocede un poco y oscila izquierda/derecha buscando linea."""
    with _lock:
        shared["estado"]        = E.BUSCANDO
        shared["accion_actual"] = "Sin comando: retrocede y busca"

    # Retroceso corto
    set_motors(-VEL_BASE, -VEL_BASE)
    time.sleep(RETRO_SECS)
    detener()
    time.sleep(0.1)

    # Oscilar: derecha, izquierda, derecha...
    for direccion in ("der", "izq", "der", "izq"):
        girar(direccion)
        t0 = time.time()
        while time.time() - t0 < OSCILA_SECS:
            with _lock:
                lin = shared["linea_visible"]
            if lin:
                detener()
                return True
            time.sleep(0.03)
        detener()
        time.sleep(0.05)
    return False

def ejecutar_comando(codigo):
    """Ejecuta el comando en cola cuando el carro ya perdio la linea."""
    if codigo == "STOP":
        with _lock:
            shared["estado"]          = E.STOP
            shared["accion_actual"]   = "STOP — pausa 3s"
            shared["inter_desde_stop"]= 0   # reiniciar contador
        detener()
        time.sleep(STOP_SECS)
        return

    # Es interseccion: contar y girar
    with _lock:
        shared["inter_desde_stop"] += 1
    direccion = GIRO_ARUCO.get(codigo, "recto")

    if direccion == "recto":
        # Cruz: seguir al frente hasta reencontrar linea
        with _lock:
            shared["estado"]        = E.GIRANDO
            shared["accion_actual"] = "Cruz — al frente"
        set_motors(VEL_BASE, VEL_BASE)
        t0 = time.time()
        while time.time() - t0 < MAX_GIRO_SECS:
            with _lock:
                lin  = shared["linea_visible"]
                dist = dict(shared["distancias"])
            if min(dist.values()) < DIST_CHOQUE:
                detener(); break
            if lin: break
            time.sleep(0.03)
        detener()
    else:
        girar_hasta_linea(direccion)

# ═══════════════════════════════════════════════════════════════════════════════
# HILO CONTROL
# ═══════════════════════════════════════════════════════════════════════════════
def hilo_control():
    while True:
        with _lock:
            lin_ok  = shared["linea_visible"]
            cx      = shared["cx_norm"]
            conf    = shared["confianza"]
            comando = shared["comando_cola"]
            dist    = dict(shared["distancias"])

        # ── PRIORIDAD 1: anti-choque ─────────────────────────────────────────
        if min(dist.values()) < DIST_CHOQUE:
            detener()
            with _lock:
                shared["estado"]        = E.CHOQUE
                shared["accion_actual"] = "Obstaculo muy cerca — detenido"
                shared["vel_izq"] = shared["vel_der"] = 0
            time.sleep(0.05)
            continue

        # ── PRIORIDAD 2: seguir linea (anti-softlock) ────────────────────────
        # Si HAY linea, seguirla SIEMPRE. Ningun comando se ejecuta aqui.
        if lin_ok:
            v_izq, v_der = lane_nn(cx, 0.0, conf)
            v_izq = max(-VEL_BASE, min(VEL_BASE, v_izq))
            v_der = max(-VEL_BASE, min(VEL_BASE, v_der))
            set_motors(v_izq, v_der)
            with _lock:
                shared["estado"]        = E.SIGUIENDO
                shared["accion_actual"] = ""
                shared["vel_izq"]       = v_izq
                shared["vel_der"]       = v_der
            time.sleep(0.04)
            continue

        # ── SIN LINEA: aqui si actuan los comandos ───────────────────────────
        if comando is not None:
            # Ejecutar el comando en cola
            with _lock: shared["comando_cola"] = None
            ejecutar_comando(comando)
            with _lock:
                shared["estado"]        = E.SIGUIENDO
                shared["accion_actual"] = ""
            continue
        else:
            # Sin comando: retroceder y oscilar buscando linea
            buscar_linea_sin_comando()
            with _lock:
                shared["estado"]        = E.SIGUIENDO
                shared["accion_actual"] = ""
            continue

# ═══════════════════════════════════════════════════════════════════════════════
# FLASK
# ═══════════════════════════════════════════════════════════════════════════════
app = Flask(__name__)

HTML = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Carro Autonomo</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:#111;color:#ddd;font-family:monospace;
       display:flex;flex-direction:column;align-items:center;padding:16px;gap:12px}
  h2{font-size:13px;letter-spacing:3px;color:#555}
  img{border:2px solid #2a2a2a;display:block}
  .row{display:flex;gap:14px;width:640px}
  .box{background:#1a1a1a;border:1px solid #2a2a2a;border-radius:6px;padding:12px;flex:1}
  .box h3{font-size:11px;letter-spacing:2px;color:#444;margin-bottom:8px}
  .ok{color:#4caf50;font-weight:bold}.warn{color:#ffb300;font-weight:bold}
  .err{color:#f44336;font-weight:bold}.inf{color:#5c9aff;font-weight:bold}.dim{color:#555}
  #hist li{font-size:11px;padding:2px 0;border-bottom:1px solid #222;color:#0f0}
</style></head>
<body>
  <h2>CARRO AUTONOMO — TRANSMISION EN VIVO</h2>
  <img src="/video_feed" width="640" height="480">
  <div class="row">
    <div class="box"><h3>ESTADO</h3><div id="est">cargando...</div></div>
    <div class="box"><h3>HISTORIAL ArUco</h3><ul id="hist"><li class="dim">...</li></ul></div>
  </div>
  <script>
    const EC={'SIGUIENDO LINEA':'ok','STOP (3s)':'err','GIRANDO INTERSECCION':'inf',
              'BUSCANDO LINEA':'warn','ANTI-CHOQUE':'err'};
    setInterval(()=>{fetch('/status').then(r=>r.json()).then(d=>{
      const lin=d.linea?`<span class="ok">● cx=${d.cx} conf=${d.conf}</span>`
                       :'<span class="warn">○ sin linea</span>';
      document.getElementById('est').innerHTML=
        `Estado: <span class="${EC[d.estado]||'dim'}">${d.estado}</span><br><br>`+
        `Linea: ${lin}<br><br>`+
        `En cola: <span class="inf">${d.comando||'—'}</span><br>`+
        `Inter desde STOP: ${d.inter}<br>`+
        `Accion: ${d.accion||'—'}<br><br>`+
        `Dist  F:${d.df} I:${d.di} D:${d.dd}<br>`+
        `Motor I:${d.vi}  D:${d.vd}`;
      if(d.historial.length)
        document.getElementById('hist').innerHTML=
          d.historial.slice().reverse().map(e=>`<li>${e}</li>`).join('');
    });}, 300);
  </script>
</body></html>"""

@app.route('/')
def index(): return HTML

@app.route('/status')
def status():
    with _lock: d = dict(shared)
    return {
        "estado":   d["estado"],
        "linea":    d["linea_visible"],
        "cx":       round(d["cx_norm"], 2),
        "conf":     round(d["confianza"], 2),
        "comando":  d["comando_cola"],
        "inter":    d["inter_desde_stop"],
        "accion":   d["accion_actual"],
        "df":       round(d["distancias"]["frente"], 0),
        "di":       round(d["distancias"]["izq"], 0),
        "dd":       round(d["distancias"]["der"], 0),
        "vi":       round(d["vel_izq"], 0),
        "vd":       round(d["vel_der"], 0),
        "historial":d["historial"],
    }

def generar_frames():
    while True:
        with _lock: frame = shared.get("frame")
        if frame is None: time.sleep(0.04); continue
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok: continue
        yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'
               + buf.tobytes() + b'\r\n')
        time.sleep(0.04)

@app.route('/video_feed')
def video_feed():
    return Response(generar_frames(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

def hilo_flask():
    import logging
    logging.getLogger('werkzeug').setLevel(logging.ERROR)
    app.run(host='0.0.0.0', port=5000, threaded=True, use_reloader=False)

# ═══════════════════════════════════════════════════════════════════════════════
# MAIN
# ═══════════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    import socket
    iniciar_serial()
    ip = socket.gethostbyname(socket.gethostname())
    print(f"\n  Stream: http://{ip}:5000\n")
    threading.Thread(target=hilo_camara,   daemon=True).start()
    threading.Thread(target=hilo_sensores, daemon=True).start()
    threading.Thread(target=hilo_control,  daemon=True).start()
    threading.Thread(target=hilo_flask,    daemon=True).start()
    try:
        while True: time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        detener()
        if _ser: _ser.close()
        GPIO.cleanup()
        print("Apagado.")
