#!/usr/bin/env python3
"""Recorrido manual: respaldo del tramo exterior. Se maneja el robot desde la laptop, se graba y se repite.

    python3 recorrido_manual.py              # menu: grabar / ajustar / correr / listar / borrar / terminar
    python3 recorrido_manual.py grabar       # manejar con el teclado y grabar pasadas
    python3 recorrido_manual.py ajustar      # comparar pasadas, elegir la mejor y el promedio
    python3 recorrido_manual.py correr       # repetir la mejor pasada (PWM grabado + correccion)
    python3 recorrido_manual.py correr --pasada pasada_20261201_090000 --escala-pwm 1.05
    python3 recorrido_manual.py correr --modo trayectoria --vel 0.20   # promedio con el PI (V)
    python3 recorrido_manual.py listar
    python3 recorrido_manual.py --sim ...    # con el simulador, sin robot

GRABAR (por SSH desde la laptop; terminal en modo tecla a tecla):
  w / s  adelante / atras      a / d  izquierda / derecha      q / e  giro antihorario / horario
         cada tecla prende o apaga ese movimiento; se combinan (w + q = curva a la izquierda)
  espacio o x  parar todo      + / -  mas / menos potencia      1..9  potencia fija (1 = 110 ... 9 = 255 PWM)
  l  lazo: PWM directo (por defecto) <-> velocidad con PI (V, + / - cambian m/s)
  m  armar / desarmar desde la Pi (el boton del robot tambien)
  g  empezar / terminar una pasada (al terminar: s = guardar, n = descartar)
  z  salir
  En lazo abierto se manda PWM directo (comando P): evita el PI y el feedforward, que no arrancan
  algunos motores en ciertos movimientos. Se graban los conteos, la referencia y el PWM que el ESP32
  aplico (trama L), los comandos y las teclas, y los sensores de percepcion (TF-Luna y Sharp).
  Antes de cada pasada, el robot en la marca de inicio (posicion y rumbo marcados con cinta).

AJUSTAR: recalcula la odometria de cada pasada (RADIO_RUEDA, L_GEOM actuales), las promedia por
longitud de arco, mide cuanto se aleja cada una del promedio y elige la mas cercana como "mejor".

CORRER (misma marca de inicio; boton o Enter = arrancar; boton = paro, al rearmar sigue):
  --modo pwm (por defecto): reproduce en el tiempo el PWM de una pasada (la mejor del ajuste o
      --pasada) y le suma una correccion proporcional al error de pose respecto a esa pasada,
      convertida a PWM con la pendiente PWM/velocidad medida en la propia grabacion. Compensa
      bateria mas baja o piso distinto. --escala-pwm multiplica el PWM grabado; --sin-correccion
      lo reproduce tal cual.
  --modo trayectoria: sigue el promedio con velocidades V (PI del firmware). Solo si el PI arranca bien.

Archivos: recorridos/pasada_<fecha>/ (loco.csv, tf.csv, sharp.csv, teclas.csv, info.json) y
recorridos/recorrido_final.* del ajuste. Las lineas crudas del USB quedan ademas en registros/<fecha>/.
"""
import argparse
import glob
import json
import math
import os
import select
import shutil
import sys
import time

import numpy as np

import config
from enlaces import Locomocion, Percepcion, buscar_puertos
from falda import Falda
from odometria import Odometria, envolver
from registro import Registro

CARPETA = "recorridos"
PASO_M = 0.01                 # resolucion del promedio
MIN_PASADA_M = 0.30
TOL_LONGITUD = 0.15
RMS_MIN_DESCARTE = 0.05
RMS_FACTOR_DESCARTE = 2.5
# Teleoperacion
POTENCIAS = (110, 128, 146, 164, 182, 200, 218, 236, 255)   # teclas 1..9
POTENCIA_INICIAL = 182
PASO_POTENCIA = 10
MEZCLA_GIRO = 0.5             # peso del giro cuando se combina con traslacion (curvas)
VEL_INICIAL = 0.20
PASO_VEL = 0.05
# Repeticion PWM
KP_POS = 1.5                  # [1/s] error de posicion -> velocidad correctiva
KP_RUMBO = 2.0                # [1/s]
V_CORR_MAX = 0.15             # [m/s]
W_CORR_MAX = 1.0              # [rad/s]
CORR_PWM_MAX = 60             # tope de la correccion por rueda
PENDIENTE_DEFECTO = 15.0      # [PWM por rad/s de rueda] si la grabacion no alcanza para medirla
# Repeticion por trayectoria
ADELANTO_M = 0.20
VENTANA_M = 0.60
TOL_FIN_M = 0.04
T_SIN_AVANCE_S = 8.0
V_MAX_GRABADA = 0.30


# ====================================================================== enlaces
class LocoGrabadora(Locomocion):
    """Locomocion que guarda cada trama L completa mientras graba y cuenta pulsaciones del boton."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.grabando = False
        self.t0 = 0.0
        self.filas = []
        self.n_armados = 0
        self._armado_previo = None

    def trama(self, tipo, v, t_rx):
        super().trama(tipo, v, t_rx)
        if tipo != "L":
            return
        if self.grabando:
            self.filas.append((t_rx - self.t0, *v[1:15]))     # t, ms, c0-3, r0-3, p0-3, flags
        armado = bool(self.flags & 1)
        if self._armado_previo is False and armado:
            self.n_armados += 1
        self._armado_previo = armado


class PercGrabadora(Percepcion):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.grabando = False
        self.t0 = 0.0
        self.tf, self.sharp = [], []

    def trama(self, tipo, v, t_rx):
        super().trama(tipo, v, t_rx)
        if not self.grabando:
            return
        if tipo == "T":
            self.tf.append((t_rx - self.t0, v[2], v[3], v[5]))           # ang_cdeg, dist_mm, flags
        elif tipo == "S":
            self.sharp.append((t_rx - self.t0, v[2], v[3], v[6]))        # izq_mm, der_mm, ir_tras


def abrir(args, reg, armar_sim_en_s):
    odom = Odometria()
    falda = Falda(odom.pose_odom)
    mundo, perc = None, None
    if args.sim:
        import sim
        mundo = sim.Mundo(reg)
        mundo.segs = []                         # sin paredes del croquis
        mundo.bateria = args.bateria_sim
        loco = LocoGrabadora(None, reg, odom, puerto=mundo.puerto_loco)
        if not args.sin_percepcion:
            perc = PercGrabadora(None, reg, falda, puerto=mundo.puerto_perc)
        mundo.iniciar(armar_en_s=armar_sim_en_s)
    else:
        rutas = {"LOCO": config.PUERTO_LOCO, "PERC": None if args.sin_percepcion else config.PUERTO_PERC}
        if rutas["LOCO"] is None or (rutas["PERC"] is None and not args.sin_percepcion):
            enc = buscar_puertos()
            rutas = {k: v or (None if k == "PERC" and args.sin_percepcion else enc.get(k)) for k, v in rutas.items()}
        if rutas["LOCO"] is None:
            raise SystemExit("No encontre el ESP32 de locomocion (python3 diagnostico.py puertos).")
        loco = LocoGrabadora(rutas["LOCO"], reg, odom)
        if rutas["PERC"]:
            perc = PercGrabadora(rutas["PERC"], reg, falda)
        elif not args.sin_percepcion:
            print("!! sin ESP32 de percepcion: se graba solo locomocion")
    loco.iniciar()
    if perc:
        perc.iniciar()
        perc.barrer()
    t = time.monotonic()
    while loco.conteos is None and time.monotonic() - t < 3.0:
        time.sleep(0.05)
    if loco.conteos is None:
        raise SystemExit("El ESP32 de locomocion no manda tramas L.")
    loco.enviar("Q", 1 if args.ir else 0)
    return loco, perc, mundo


class Teclado:
    """Tecla a tecla en Linux/SSH (termios). En el simulador puede venir de un guion."""

    def __init__(self, guion=None):
        self.con_guion = bool(guion)
        self.guion = list(guion or [])
        self.t_guion = time.monotonic()
        self.tty = sys.stdin.isatty() and os.name != "nt" and not guion
        self._viejo = None

    def __enter__(self):
        if self.tty:
            import termios
            import tty
            self._viejo = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, *_):
        self.restaurar()

    def restaurar(self):
        if self._viejo is not None:
            import termios
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._viejo)
            self._viejo = None

    def leer(self, espera=0.0):
        """Una tecla o None."""
        if not self.tty:
            if self.guion and time.monotonic() >= self.t_guion:
                tecla, pausa = self.guion.pop(0)
                self.t_guion = time.monotonic() + pausa
                return tecla
            time.sleep(espera)
            return None
        if select.select([sys.stdin], [], [], espera)[0]:
            return sys.stdin.read(1)
        return None

    def linea(self, texto):
        """Pregunta con Enter (sale del modo tecla a tecla un momento)."""
        if not self.tty:
            return "s"
        import termios
        import tty
        self.restaurar()
        try:
            return input(texto)
        finally:
            self._viejo = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())


def leer_guion(texto):
    """'g w:3 q:1.5 x g' -> [(tecla, segundos hasta la siguiente)]; 'espacio' = ' '."""
    pasos = []
    for item in (texto or "").split():
        tecla, _, seg = item.partition(":")
        pasos.append((" " if tecla == "espacio" else tecla, float(seg or 0.3)))
    return pasos


# ====================================================================== mando
class Mando:
    """Estado del control y comando que se manda cada ciclo."""

    def __init__(self, loco):
        self.loco = loco
        self.mov = [0, 0, 0]                    # vx, vy, wz en {-1, 0, 1}
        self.lazo_abierto = True
        self.potencia = POTENCIA_INICIAL
        self.vel = VEL_INICIAL

    def tecla(self, k):
        k = k.lower()
        ejes = {"w": (0, 1), "s": (0, -1), "a": (1, 1), "d": (1, -1), "q": (2, 1), "e": (2, -1)}
        if k in ejes:
            eje, signo = ejes[k]
            self.mov[eje] = 0 if self.mov[eje] == signo else signo
        elif k in (" ", "x"):
            self.mov = [0, 0, 0]
        elif k in ("+", "="):
            if self.lazo_abierto:
                self.potencia = min(255, self.potencia + PASO_POTENCIA)
            else:
                self.vel = min(0.40, self.vel + PASO_VEL)
        elif k in ("-", "_"):
            if self.lazo_abierto:
                self.potencia = max(60, self.potencia - PASO_POTENCIA)
            else:
                self.vel = max(config.V_RUEDA_MIN, self.vel - PASO_VEL)
        elif k in "123456789":
            self.potencia = POTENCIAS[int(k) - 1]
        elif k == "l":
            self.lazo_abierto = not self.lazo_abierto
            self.mov = [0, 0, 0]
            self.loco.parar()
        elif k == "m":
            self.loco.enviar("A", 0 if self.loco.armado else 1)

    def pwm_ruedas(self):
        """Mezcla Mecanum normalizada: la rueda mas exigida recibe la potencia elegida."""
        vx, vy, wz = self.mov
        kw = MEZCLA_GIRO if (vx or vy) else 1.0
        w = [vx - vy - kw * wz, vx + vy + kw * wz, vx + vy - kw * wz, vx - vy + kw * wz]
        m = max(abs(v) for v in w)
        return [0] * 4 if m == 0 else [round(self.potencia * v / m) for v in w]

    def enviar(self):
        if not self.loco.armado:
            return None
        if self.lazo_abierto:
            p = self.pwm_ruedas()
            self.loco.enviar("P", *p)
            return ("P", *p)
        vx, vy, wz = self.mov
        cmd = (vx * self.vel, vy * self.vel, wz * self.vel / config.L_GEOM)
        if any(self.mov):
            self.loco.velocidad(*cmd)
        else:
            self.loco.enviar("V", 0, 0, 0)
        return ("V", *cmd)

    def estado(self):
        nombres = {(0, 1): "adelante", (0, -1): "atras", (1, 1): "izq", (1, -1): "der", (2, 1): "giro+", (2, -1): "giro-"}
        mov = " + ".join(nombres[(i, v)] for i, v in enumerate(self.mov) if v) or "quieto"
        modo = "PWM %d" % self.potencia if self.lazo_abierto else "V %.2f m/s" % self.vel
        return "%-6s %-12s %-22s" % ("ARMADO" if self.loco.armado else "desarm", modo, mov)


AYUDA_TECLAS = """Teclas (escribir en esta terminal, sin Enter):
  m      ARMAR / desarmar (o el boton del robot). Sin armar no se mueve.
  w / s  adelante / atras     a / d  izquierda / derecha     q / e  giro izq / der
         cada tecla prende o apaga ese movimiento (w otra vez = deja de avanzar); se combinan
  espacio  parar todo         + / -  potencia +-10       1..9  potencia 110..255 PWM
  l  lazo abierto (PWM) <-> velocidad (V)    g  empezar / terminar pasada    h  esta ayuda    z  salir
Linea de estado: ARMADO/desarm, potencia, movimiento, pose y el PWM que el ESP32 aplica de verdad."""


# ====================================================================== archivos
def ruta(*partes):
    return os.path.join(CARPETA, *partes)


def pasadas_disponibles():
    return sorted(d for d in glob.glob(ruta("pasada_*")) if os.path.exists(os.path.join(d, "loco.csv")))


def guardar_pasada(loco, perc, teclas, mando, comandos):
    carpeta = ruta("pasada_%s" % time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(carpeta, exist_ok=True)
    with open(os.path.join(carpeta, "loco.csv"), "w") as f:
        f.write("t_s,ms_esp,c0,c1,c2,c3,r0,r1,r2,r3,p0,p1,p2,p3,flags\n")
        for fila in loco.filas:
            f.write("%.4f," % fila[0] + ",".join(str(int(v)) for v in fila[1:]) + "\n")
    if perc:
        with open(os.path.join(carpeta, "tf.csv"), "w") as f:
            f.write("t_s,ang_cdeg,dist_mm,flags\n")
            f.writelines("%.4f,%d,%d,%d\n" % r for r in perc.tf)
        with open(os.path.join(carpeta, "sharp.csv"), "w") as f:
            f.write("t_s,izq_mm,der_mm,ir_trasero\n")
            f.writelines("%.4f,%d,%d,%d\n" % r for r in perc.sharp)
    with open(os.path.join(carpeta, "teclas.csv"), "w") as f:
        f.write("t_s,tecla,estado\n")
        f.writelines('%.3f,"%s","%s"\n' % (t, "espacio" if k == " " else k, e) for t, k, e in teclas)
    with open(os.path.join(carpeta, "comandos.csv"), "w") as f:
        f.write("t_s,tipo,a,b,c,d\n")
        for t, c in comandos:
            f.write("%.3f,%s\n" % (t, ",".join(str(round(v, 4) if isinstance(v, float) else v) for v in c)))
    json.dump({"fecha": time.strftime("%Y-%m-%d %H:%M:%S"), "radio_rueda": config.RADIO_RUEDA,
               "l_geom": config.L_GEOM, "cpr": list(config.CPR), "lazo_final": "pwm" if mando.lazo_abierto else "vel",
               "potencia_final": mando.potencia, "muestras_loco": len(loco.filas),
               "muestras_tf": len(perc.tf) if perc else 0, "muestras_sharp": len(perc.sharp) if perc else 0},
              open(os.path.join(carpeta, "info.json"), "w"), indent=1)
    return carpeta


def leer_loco(carpeta):
    d = np.loadtxt(os.path.join(carpeta, "loco.csv"), delimiter=",", skiprows=1, ndmin=2)
    return {"t": d[:, 0], "ms": d[:, 1], "c": d[:, 2:6], "ref": d[:, 6:10], "pwm": d[:, 10:14], "flags": d[:, 14].astype(int)}


# ====================================================================== calculo
def integrar(t_ms, conteos, radio=None, l_geom=None):
    """Pose (x, y, th) y rapidez en cada muestra, con la misma odometria que usa el robot."""
    o = Odometria(radio or config.RADIO_RUEDA, l_geom or config.L_GEOM)
    poses, vel = [], []
    for t, c in zip(t_ms, conteos):
        o.actualizar(c, t / 1000.0)
        poses.append(o.pose)
        vel.append(math.hypot(o.vel[0], o.vel[1]))
    p = np.array(poses)
    return p[:, 0], p[:, 1], p[:, 2], np.array(vel)


def residuo_ruedas(conteos):
    """Inconsistencia de las 4 ruedas: en Mecanum sin deslizamiento w0 + w1 - w2 - w3 = 0 [m]."""
    c = np.asarray(conteos, float)
    d = np.diff(c, axis=0) * 2 * math.pi / np.array(config.CPR)
    return float(np.sum(np.abs(config.RADIO_RUEDA / 4 * (d[:, 0] + d[:, 1] - d[:, 2] - d[:, 3]))))


def suavizar(v, n=15):
    if len(v) < n:
        return v
    return np.convolve(np.pad(v, n // 2, mode="edge"), np.ones(n) / n, mode="valid")[:len(v)]


def velocidad_ruedas(datos, n=5):
    """Velocidad de cada rueda [rad/s] por diferencias de n muestras (suaviza la cuantizacion)."""
    c, t = datos["c"], datos["ms"] / 1000.0
    w = np.zeros_like(c, dtype=float)
    if len(t) > n:
        dt = np.maximum(t[n:] - t[:-n], 1e-3)
        w[n:] = (c[n:] - c[:-n]) * 2 * math.pi / np.array(config.CPR) / dt[:, None]
    return w


def pendientes_pwm(datos):
    """Pendiente PWM por rad/s de cada rueda, ajustada en la grabacion: |pwm| = a + b |w|.
    Con pocos datos o un ajuste absurdo se usa PENDIENTE_DEFECTO."""
    w = velocidad_ruedas(datos)
    b = []
    for i in range(4):
        p, wi = np.abs(datos["pwm"][:, i]), np.abs(w[:, i])
        m = (p > 30) & (wi > 1.0)
        if m.sum() < 20 or np.ptp(wi[m]) < 2.0:
            b.append(PENDIENTE_DEFECTO)
            continue
        pend = np.polyfit(wi[m], p[m], 1)[0]
        b.append(float(pend) if 3.0 < pend < 80.0 else PENDIENTE_DEFECTO)
    return b


def analizar(carpeta):
    d = leer_loco(carpeta)
    x, y, th, v = integrar(d["ms"], d["c"])
    ds = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(ds)])
    m = np.concatenate([[True], np.diff(s) > 1e-4])
    t = (d["ms"] - d["ms"][0]) / 1000.0
    en_mov = ds / np.maximum(np.diff(t), 1e-3) > 0.03
    giro = float(np.sum(np.abs(np.diff(np.unwrap(th)))))
    pwm_mov = np.abs(d["pwm"])[np.any(d["pwm"] != 0, axis=1)]
    return {
        "nombre": os.path.basename(carpeta.rstrip("/")),
        "s": s[m], "x": x[m], "y": y[m], "th": np.unwrap(th[m]), "v": suavizar(v)[m],
        "longitud": float(s[-1]), "giro_deg": math.degrees(giro), "duracion": float(t[-1]),
        "t_mov": float(np.sum(np.diff(t)[en_mov])), "v_max": float(np.max(suavizar(v))) if len(v) else 0.0,
        "final": (float(x[-1]), float(y[-1]), math.degrees(th[-1])),
        "residuo": residuo_ruedas(d["c"]),
        "pwm_medio": float(pwm_mov.mean()) if len(pwm_mov) else 0.0,
    }


def remuestrear(p, n):
    u = np.linspace(0.0, 1.0, n)
    su = p["s"] / p["s"][-1]
    return {k: np.interp(u, su, p[k]) for k in ("x", "y", "th", "v")}


def combinar(pasadas):
    """Promedio por longitud de arco normalizada: (recorrido, info de las usadas, descartes)."""
    descartes = []
    validas = [p for p in pasadas if p["longitud"] >= MIN_PASADA_M]
    descartes += [(p["nombre"], "muy corta (%.2f m)" % p["longitud"]) for p in pasadas if p not in validas]
    if not validas:
        raise ValueError("ninguna pasada valida")
    med = float(np.median([p["longitud"] for p in validas]))
    lejos = [p for p in validas if abs(p["longitud"] - med) > TOL_LONGITUD * med]
    if len(validas) >= 3 and len(validas) - len(lejos) >= 1:
        descartes += [(p["nombre"], "longitud %.2f m vs mediana %.2f" % (p["longitud"], med)) for p in lejos]
        validas = [p for p in validas if p not in lejos]
    for _ in range(2):
        L = float(np.mean([p["longitud"] for p in validas]))
        n = max(2, int(round(L / PASO_M)) + 1)
        rs = [remuestrear(p, n) for p in validas]
        x = np.mean([r["x"] for r in rs], axis=0)
        y = np.mean([r["y"] for r in rs], axis=0)
        th = np.arctan2(np.mean([np.sin(r["th"]) for r in rs], axis=0), np.mean([np.cos(r["th"]) for r in rs], axis=0))
        v = np.mean([r["v"] for r in rs], axis=0)
        desv = np.array([np.hypot(r["x"] - x, r["y"] - y) for r in rs])
        rms = np.sqrt(np.mean(desv ** 2, axis=1))
        umbral = max(RMS_MIN_DESCARTE, RMS_FACTOR_DESCARTE * float(np.median(rms)))
        malas = [i for i in range(len(validas)) if rms[i] > umbral] if len(validas) >= 3 else []
        if not malas:
            break
        descartes += [(validas[i]["nombre"], "desviacion RMS %.3f m > %.3f" % (rms[i], umbral)) for i in malas]
        validas = [p for i, p in enumerate(validas) if i not in malas]
    ds = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(ds)])
    recorrido = {"s": s, "x": x, "y": y, "th": np.unwrap(th), "v": v, "dispersion": desv.max(axis=0)}
    info = [dict(p, rms=float(rms[i]), desv_max=float(desv[i].max())) for i, p in enumerate(validas)]
    return recorrido, info, descartes


def guardar_recorrido(rec, info, descartes):
    os.makedirs(CARPETA, exist_ok=True)
    with open(ruta("recorrido_final.csv"), "w") as f:
        f.write("s_m,x_m,y_m,th_deg,v_grabada_mps,dispersion_m\n")
        for i in range(len(rec["s"])):
            f.write("%.4f,%.4f,%.4f,%.3f,%.4f,%.4f\n" % (rec["s"][i], rec["x"][i], rec["y"][i],
                                                       math.degrees(rec["th"][i]), rec["v"][i], rec["dispersion"][i]))
    mejor = min(info, key=lambda p: p["rms"])["nombre"]
    meta = {
        "fecha": time.strftime("%Y-%m-%d %H:%M:%S"),
        "radio_rueda": config.RADIO_RUEDA, "l_geom": config.L_GEOM, "cpr": list(config.CPR),
        "longitud_m": float(rec["s"][-1]),
        "final": [float(rec["x"][-1]), float(rec["y"][-1]), math.degrees(float(rec["th"][-1]))],
        "mejor": mejor,
        "pasadas": [{k: p[k] for k in ("nombre", "longitud", "duracion", "rms", "desv_max")} for p in info],
        "descartadas": [{"nombre": n, "motivo": m} for n, m in descartes],
    }
    json.dump(meta, open(ruta("recorrido_final.json"), "w"), indent=1)
    return meta


def cargar_recorrido():
    if not os.path.exists(ruta("recorrido_final.csv")):
        raise SystemExit("No hay recorrido_final.csv: grabar pasadas y ajustar primero.")
    d = np.loadtxt(ruta("recorrido_final.csv"), delimiter=",", skiprows=1, ndmin=2)
    meta = json.load(open(ruta("recorrido_final.json")))
    return {"s": d[:, 0], "x": d[:, 1], "y": d[:, 2], "th": np.radians(d[:, 3]), "v": d[:, 4]}, meta


def dibujar(rec, info):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 5))
    for p in info:
        a1.plot(p["x"], p["y"], lw=0.8, alpha=0.6, label=p["nombre"])
        a2.plot(p["s"], p["v"], lw=0.8, alpha=0.6)
    a1.plot(rec["x"], rec["y"], "k", lw=2, label="promedio")
    a1.plot(0, 0, "go")
    a1.set_aspect("equal")
    a1.set_xlabel("x odom [m] (adelante al inicio)")
    a1.set_ylabel("y odom [m] (izquierda)")
    a1.grid(True)
    a1.legend(fontsize=7)
    a2.plot(rec["s"], rec["v"], "k", lw=2)
    a2.set_xlabel("s [m]")
    a2.set_ylabel("rapidez [m/s]")
    a2.grid(True)
    fig.tight_layout()
    fig.savefig(ruta("recorrido_final.png"), dpi=110)
    plt.close(fig)
    return ruta("recorrido_final.png")


# ====================================================================== grabar
def cmd_grabar(args):
    reg = Registro(activo=not args.sin_registro)
    loco, perc, mundo = abrir(args, reg, armar_sim_en_s=1e9)
    mando = Mando(loco)
    teclas, comandos = [], []
    grabando = False
    t0 = 0.0
    print(AYUDA_TECLAS)
    print("Armar con el boton o con m. Robot en la marca de inicio -> g para empezar a grabar.")
    with Teclado(leer_guion(args.guion)) as tec:
        try:
            t_print = 0.0
            while True:
                k = tec.leer(config.PERIODO_CMD_S)
                ahora = time.monotonic()
                if k == "z" or (tec.con_guion and not tec.guion and not grabando and k is None):
                    break
                if k == "g":
                    if not grabando:
                        t0 = ahora
                        loco.t0 = t0
                        loco.filas = []
                        loco.odometria = Odometria()
                        if perc:
                            perc.t0, perc.tf, perc.sharp = t0, [], []
                            perc.grabando = True
                        teclas, comandos = [], []
                        loco.grabando = grabando = True
                        print("\n>> GRABANDO pasada (g para terminar)", flush=True)
                    else:
                        loco.grabando = grabando = False
                        if perc:
                            perc.grabando = False
                        mando.mov = [0, 0, 0]
                        loco.parar()
                        terminar_pasada(loco, perc, teclas, mando, comandos, tec, reg)
                    continue
                if k == "h":
                    print("\n" + AYUDA_TECLAS, flush=True)
                    continue
                if k:
                    mando.tecla(k)
                    if k.lower() in "wsadqe" and not loco.armado:
                        print("\n!! DESARMADO: el robot no se mueve. Armar con m o con el boton.", flush=True)
                    if grabando:
                        teclas.append((ahora - t0, k, mando.estado().strip()))
                c = mando.enviar()
                if perc:
                    perc.keepalive()
                if grabando and c:
                    comandos.append((ahora - t0, c))
                if ahora - t_print > 0.25:
                    t_print = ahora
                    p = loco.odometria.pose_odom()
                    print("\r%s %s pose %5.2f %5.2f %4.0f  ESP32 aplica %s%s     " % (
                        "REC %5.1fs" % (ahora - t0) if grabando else "         ", mando.estado(),
                        p[0], p[1], math.degrees(p[2]), list(loco.pwm),
                        " (P)" if loco.flags & 32 else ""), end="", flush=True)
                reg.vaciar()
        finally:
            loco.parar()
            loco.enviar("A", 0)
            if perc:
                perc.fijar(0)
            print()
            if mundo is not None:
                print("Simulador: pose REAL final %.2f %.2f %.0f en el marco del inicio." % sim_pose_real(mundo))
            reg.cerrar()


def terminar_pasada(loco, perc, teclas, mando, comandos, tec, reg):
    print()
    if len(loco.filas) < 10:
        print("Pasada vacia: no se guarda.")
        return
    carpeta = guardar_pasada(loco, perc, teclas, mando, comandos)
    p = analizar(carpeta)
    print("Pasada: %.2f m, giro acumulado %.0f grados, %.1f s (%.1f s en movimiento), v max %.2f m/s, PWM medio %.0f" % (
        p["longitud"], p["giro_deg"], p["duracion"], p["t_mov"], p["v_max"], p["pwm_medio"]))
    print("Pose final (odom): x %.2f  y %.2f  rumbo %.0f.  Sensores: %d TF, %d Sharp" % (
        *p["final"], len(perc.tf) if perc else 0, len(perc.sharp) if perc else 0))
    print("Residuo de ruedas %.1f %% del recorrido (> 5 %% = deslizamiento o rueda trabada)" % (
        100 * p["residuo"] / max(p["longitud"], 1e-3)))
    if tec.linea("Guardar la pasada? [S/n] ").strip().lower() in ("n", "no"):
        shutil.rmtree(carpeta)
        print("Descartada.")
    else:
        print("Guardada en " + carpeta + ". Volver a la marca de inicio para otra (g) o salir (z).")
        reg.evento("Pasada guardada " + carpeta)


# ====================================================================== ajustar
def cmd_ajustar(args):
    carpetas = pasadas_disponibles()
    if args.pasadas:
        carpetas = [c for c in carpetas if os.path.basename(c) in args.pasadas]
    if not carpetas:
        print("No hay pasadas en %s/." % CARPETA)
        return None
    try:
        rec, info, descartes = combinar([analizar(c) for c in carpetas])
    except ValueError as e:
        print("No se pudo ajustar: %s" % e)
        return None
    meta = guardar_recorrido(rec, info, descartes)
    print("\n%-24s %7s %7s %7s %7s %7s %7s" % ("pasada", "long m", "t mov", "v max", "PWM", "RMS m", "max m"))
    for p in info:
        print("%-24s %7.2f %7.1f %7.2f %7.0f %7.3f %7.3f%s" % (
            p["nombre"], p["longitud"], p["t_mov"], p["v_max"], p["pwm_medio"], p["rms"], p["desv_max"],
            "  <- mejor" if p["nombre"] == meta["mejor"] else ""))
    for n, m in descartes:
        print("  descartada %s: %s" % (n, m))
    print("Promedio: %.2f m con %d pasadas; final x %.2f  y %.2f  rumbo %.0f; dispersion max %.3f m" % (
        meta["longitud_m"], len(info), *meta["final"], float(rec["dispersion"].max())))
    if len(info) < 3:
        print("  Con menos de 3 pasadas no se pueden descartar pasadas malas.")
    png = dibujar(rec, info)
    print("Guardado en %s/recorrido_final.csv y .json%s" % (CARPETA, (" y " + png) if png else ""))
    return rec


# ====================================================================== correr
class ReproductorPWM:
    """PWM grabado en el tiempo + correccion proporcional al error de pose respecto a la pasada."""

    def __init__(self, carpeta, escala=1.0, correccion=True):
        d = leer_loco(carpeta)
        self.t = (d["ms"] - d["ms"][0]) / 1000.0
        self.pwm = d["pwm"]
        self.x, self.y, th, _ = integrar(d["ms"], d["c"])
        self.th = np.unwrap(th)
        self.escala, self.correccion = escala, correccion
        self.pendiente = pendientes_pwm(d)
        # La pasada empieza en 'g' y el robot suele arrancar unos segundos despues: se salta lo quieto.
        movio = np.nonzero(np.any(self.pwm != 0, axis=1))[0]
        self.t_ini = self.t[max(0, movio[0] - 1)] if len(movio) else 0.0
        fin = movio[-1] + 1 if len(movio) else len(self.t) - 1
        self.t_fin = self.t[min(fin, len(self.t) - 1)]
        self.terminado = False
        self.error = 0.0

    def paso(self, t_rel, pose):
        t = self.t_ini + t_rel
        if t >= self.t_fin:
            self.terminado = True
            return [0, 0, 0, 0]
        i = int(np.searchsorted(self.t, t, side="right")) - 1
        ff = self.pwm[i] * self.escala
        x, y, th = pose
        ex, ey = self.x[i] - x, self.y[i] - y
        eth = envolver(self.th[i] - th)
        self.error = math.hypot(ex, ey)
        if not self.correccion:
            return [int(max(-255, min(255, round(p)))) for p in ff]
        c, s = math.cos(th), math.sin(th)
        vx = max(-V_CORR_MAX, min(V_CORR_MAX, KP_POS * (c * ex + s * ey)))
        vy = max(-V_CORR_MAX, min(V_CORR_MAX, KP_POS * (-s * ex + c * ey)))
        wz = max(-W_CORR_MAX, min(W_CORR_MAX, KP_RUMBO * eth))
        r, l = config.RADIO_RUEDA, config.L_GEOM
        w = [(vx - vy - l * wz) / r, (vx + vy + l * wz) / r, (vx + vy - l * wz) / r, (vx - vy + l * wz) / r]
        salida = []
        for j in range(4):
            corr = max(-CORR_PWM_MAX, min(CORR_PWM_MAX, self.pendiente[j] * w[j]))
            salida.append(int(max(-255, min(255, round(ff[j] + corr)))))
        return salida

    def objetivo_final(self):
        i = int(np.searchsorted(self.t, self.t_fin, side="right")) - 1
        return self.x[i], self.y[i], math.degrees(self.th[i])


class Seguidor:
    """Seguimiento holonomico del promedio con V (PI del firmware): punto adelantado + rumbo grabado."""

    def __init__(self, rec, vel=None):
        self.p = np.column_stack([rec["x"], rec["y"]])
        self.th, self.s = rec["th"], rec["s"]
        self.v_ref = np.clip(rec["v"], config.V_RUEDA_MIN, V_MAX_GRABADA) if vel is None else np.full(len(self.s), vel)
        self.i = 0
        self.n = len(self.s)
        paso = max(self.s[-1] / max(self.n - 1, 1), 1e-3)
        self.adelanto = max(1, int(ADELANTO_M / paso))
        self.ventana = max(2, int(VENTANA_M / paso))
        self.d_fin_previa = float("inf")
        self.terminado = False

    def paso(self, pose):
        x, y, th = pose
        j = min(self.n, self.i + self.ventana)
        d = np.hypot(self.p[self.i:j, 0] - x, self.p[self.i:j, 1] - y)
        self.i += int(np.argmin(d))
        d_fin = math.hypot(self.p[-1, 0] - x, self.p[-1, 1] - y)
        if self.n - self.i <= self.adelanto and (d_fin < TOL_FIN_M or d_fin > self.d_fin_previa + 0.005):
            self.terminado = True
            return 0.0, 0.0, 0.0
        self.d_fin_previa = d_fin if self.n - self.i <= self.adelanto else float("inf")
        k = min(self.n - 1, self.i + self.adelanto)
        dx, dy = self.p[k, 0] - x, self.p[k, 1] - y
        dist = math.hypot(dx, dy)
        v = float(self.v_ref[self.i])
        if k == self.n - 1:
            v = min(v, max(config.V_RUEDA_MIN, config.K_POS * d_fin))
        vxm, vym = (v * dx / dist, v * dy / dist) if dist > 1e-4 else (0.0, 0.0)
        c, s = math.cos(th), math.sin(th)
        wz = max(-config.W_MAX, min(config.W_MAX, config.K_RUMBO * envolver(self.th[self.i] - th)))
        return c * vxm + s * vym, -s * vxm + c * vym, wz

    def error_lateral(self, pose):
        return float(math.hypot(self.p[self.i, 0] - pose[0], self.p[self.i, 1] - pose[1]))


def elegir_pasada(args):
    if args.pasada:
        carpeta = args.pasada if os.path.isdir(args.pasada) else ruta(args.pasada)
        if not os.path.exists(os.path.join(carpeta, "loco.csv")):
            raise SystemExit("No existe la pasada %s" % args.pasada)
        return carpeta
    if os.path.exists(ruta("recorrido_final.json")):
        mejor = json.load(open(ruta("recorrido_final.json"))).get("mejor")
        if mejor and os.path.exists(ruta(mejor, "loco.csv")):
            return ruta(mejor)
    todas = pasadas_disponibles()
    if not todas:
        raise SystemExit("No hay pasadas grabadas.")
    print("Sin ajuste: se usa la ultima pasada.")
    return todas[-1]


def cmd_correr(args):
    if args.modo == "pwm":
        carpeta = elegir_pasada(args)
        rep = ReproductorPWM(carpeta, args.escala_pwm, not args.sin_correccion)
        print("Repite %s (%.1f s) con PWM x%.2f, correccion %s; pendientes PWM/(rad/s) %s" % (
            os.path.basename(carpeta), rep.t_fin - rep.t_ini, args.escala_pwm,
            "no" if args.sin_correccion else "si", [round(b, 1) for b in rep.pendiente]))
    else:
        rec, meta = cargar_recorrido()
        if abs(meta["radio_rueda"] - config.RADIO_RUEDA) > 1e-6 or abs(meta["l_geom"] - config.L_GEOM) > 1e-6:
            print("AVISO: el ajuste se hizo con otros RADIO/L_GEOM: ajustar de nuevo.")
        rep = Seguidor(rec, None if args.vel_grabada else args.vel)
        print("Sigue el promedio (%.2f m) con V a %s." % (meta["longitud_m"], "la rapidez grabada" if args.vel_grabada else "%.2f m/s" % args.vel))
    reg = Registro(activo=not args.sin_registro)
    loco, perc, mundo = abrir(args, reg, armar_sim_en_s=1.5)
    loco.parar()
    if loco.armado:
        loco.enviar("A", 0)
        time.sleep(0.1)
    print("Robot en la marca de inicio. Boton del robot (o Enter) = ARRANCAR. Boton = paro; Ctrl+C = salir.")
    n0 = loco.n_armados
    with Teclado() as tec:
        while loco.n_armados == n0:
            k = tec.leer(0.02)
            if k in ("\n", "\r"):
                loco.enviar("A", 1)
                break
            if perc:
                perc.keepalive()
    loco.odometria = Odometria()
    t_ini = time.monotonic()
    t_rel, t_prev, t_print = 0.0, time.monotonic(), 0.0
    try:
        while not rep.terminado:
            t0 = time.monotonic()
            pose = loco.odometria.pose_odom()
            if not loco.armado:
                loco.parar()
                if t0 - t_print > 1.0:
                    t_print = t0
                    print("  desarmado (paro): boton para seguir", flush=True)
            else:
                t_rel += t0 - t_prev                 # el tiempo de la pasada solo corre armado
                if args.modo == "pwm":
                    p = rep.paso(t_rel, pose)
                    loco.enviar("P", *p)
                    reg.nav({"t_pasada": "%.2f" % t_rel, "x": "%.3f" % pose[0], "y": "%.3f" % pose[1],
                             "th": "%.1f" % math.degrees(pose[2]), "error": "%.3f" % rep.error,
                             "p0": p[0], "p1": p[1], "p2": p[2], "p3": p[3]})
                    txt = "t %5.1f / %.1f s  error %.3f m  pwm %s" % (t_rel, rep.t_fin - rep.t_ini, rep.error, p)
                else:
                    cmd = rep.paso(pose)
                    loco.velocidad(*cmd)
                    txt = "s %5.2f / %.2f m  error %.3f m" % (rep.s[rep.i], rep.s[-1], rep.error_lateral(pose))
                if t0 - t_print > 1.0:
                    t_print = t0
                    print("  %s  pose %5.2f %5.2f %4.0f" % (txt, pose[0], pose[1], math.degrees(pose[2])), flush=True)
            t_prev = t0
            if perc:
                perc.keepalive()
            reg.vaciar()
            time.sleep(max(0.0, config.PERIODO_CMD_S - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        print("\nInterrumpido.")
    finally:
        loco.parar()
        time.sleep(0.6)
        loco.enviar("A", 0)
        if perc:
            perc.fijar(0)
    pose = loco.odometria.pose_odom()
    if args.modo == "pwm":
        fx, fy, fth = rep.objetivo_final()
    else:
        fx, fy, fth = rep.p[-1, 0], rep.p[-1, 1], math.degrees(rep.th[-1])
    print("%s en %.1f s. Final odom %.2f %.2f %.0f; grabado %.2f %.2f %.0f (diferencia %.3f m, %.0f grados)." % (
        "Terminado" if rep.terminado else "Detenido", time.monotonic() - t_ini, pose[0], pose[1], math.degrees(pose[2]),
        fx, fy, fth, math.hypot(pose[0] - fx, pose[1] - fy), math.degrees(envolver(pose[2] - math.radians(fth)))))
    if mundo is not None:
        print("Simulador: pose REAL final %.2f %.2f %.0f en el marco del inicio." % sim_pose_real(mundo))
    reg.evento("Correr %s: %s, pose final %s" % (args.modo, "terminado" if rep.terminado else "detenido", pose))
    reg.cerrar()


def sim_pose_real(mundo):
    import mapa
    from odometria import a_local
    ini = (mapa.INICIO[0], mapa.INICIO[1], math.radians(mapa.INICIO[2]))
    x, y = a_local(ini, (mundo.x, mundo.y))
    return x, y, math.degrees(envolver(mundo.th - ini[2]))


# ====================================================================== listar / borrar / menu
def cmd_listar(_):
    carpetas = pasadas_disponibles()
    if not carpetas:
        print("No hay pasadas.")
    for c in carpetas:
        p = analizar(c)
        info = json.load(open(os.path.join(c, "info.json")))
        print("%-24s %6.2f m  %5.1f s  PWM medio %3.0f  final %5.2f %5.2f %4.0f  sensores %d TF / %d Sharp" % (
            p["nombre"], p["longitud"], p["duracion"], p["pwm_medio"], *p["final"], info["muestras_tf"], info["muestras_sharp"]))
    if os.path.exists(ruta("recorrido_final.json")):
        m = json.load(open(ruta("recorrido_final.json")))
        print("Ajuste del %s: %d pasadas, mejor %s" % (m["fecha"], len(m["pasadas"]), m["mejor"]))


def cmd_borrar(_):
    carpetas = pasadas_disponibles()
    for i, c in enumerate(carpetas):
        print("  %d  %s" % (i + 1, os.path.basename(c)))
    r = input("Numero de pasada a borrar (Enter = ninguna): ").strip()
    if r.isdigit() and 1 <= int(r) <= len(carpetas):
        shutil.rmtree(carpetas[int(r) - 1])
        print("Borrada. Ajustar de nuevo.")


MENU = """
Recorrido manual (respaldo del tramo exterior)
  g  grabar: manejar con el teclado y grabar pasadas
  a  ajustar: comparar pasadas y elegir la mejor
  c  correr: repetir la mejor pasada (PWM grabado + correccion)
  l  listar pasadas      b  borrar una pasada      t  terminar
> """


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("modo_cmd", nargs="?", metavar="modo", choices=("grabar", "ajustar", "correr", "listar"))
    p.add_argument("--pasadas", nargs="*", help="ajustar: solo estas pasadas (nombre de carpeta)")
    p.add_argument("--modo", choices=("pwm", "trayectoria"), default="pwm", help="correr: como repetir (pwm por defecto)")
    p.add_argument("--pasada", help="correr --modo pwm: pasada a repetir (por defecto la mejor del ajuste)")
    p.add_argument("--escala-pwm", type=float, default=1.0, help="correr --modo pwm: multiplica el PWM grabado")
    p.add_argument("--sin-correccion", action="store_true", help="correr --modo pwm: PWM grabado tal cual")
    p.add_argument("--vel", type=float, default=config.V_CRUCERO, help="correr --modo trayectoria: rapidez [m/s]")
    p.add_argument("--vel-grabada", action="store_true", help="correr --modo trayectoria: rapidez promedio grabada")
    p.add_argument("--ir", action="store_true", help="habilitar el KY-032 frontal (afuera el sol da falsos)")
    p.add_argument("--sin-percepcion", action="store_true", help="no abrir el ESP32 de percepcion")
    p.add_argument("--sim", action="store_true", help="usar el simulador")
    p.add_argument("--bateria-sim", type=float, default=1.0, help=argparse.SUPPRESS)
    p.add_argument("--guion", help=argparse.SUPPRESS)       # teclas para probar grabar en el simulador
    p.add_argument("--sin-registro", action="store_true")
    args = p.parse_args()
    comandos = {"grabar": cmd_grabar, "ajustar": cmd_ajustar, "correr": cmd_correr, "listar": cmd_listar}
    if args.modo_cmd:
        comandos[args.modo_cmd](args)
        return
    teclas = {"g": cmd_grabar, "a": cmd_ajustar, "c": cmd_correr, "l": cmd_listar, "b": cmd_borrar}
    while True:
        try:
            k = input(MENU).strip().lower()[:1]
        except (EOFError, KeyboardInterrupt):
            break
        if k == "t":
            break
        if k in teclas:
            try:
                teclas[k](args)
            except KeyboardInterrupt:
                print("\nCancelado.")
            except SystemExit as e:
                print(e)


if __name__ == "__main__":
    main()
