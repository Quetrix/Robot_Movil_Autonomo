#!/usr/bin/env python3
"""Recorrido manual: respaldo para el tramo exterior (grabar empujando, ajustar y repetir).

El tramo exterior no cambia entre corridas. Se empuja el robot a mano (desarmado: motores libres)
por el recorrido mientras la Pi graba los conteos de los encoders. Se repite varias veces, se
promedian las pasadas en un recorrido final y el robot lo repite solo, siguiendo la trayectoria
con su odometria (lazo cerrado de posicion y rumbo, no una reproduccion ciega de velocidades).

    python3 recorrido_manual.py              # menu: grabar / ajustar / correr / listar / borrar / terminar
    python3 recorrido_manual.py grabar
    python3 recorrido_manual.py ajustar [--pasadas pasada_A pasada_B ...]
    python3 recorrido_manual.py correr [--vel 0.20 | --vel-grabada] [--ir]
    python3 recorrido_manual.py listar
    python3 recorrido_manual.py --sim ...    # todo con el simulador (empujes simulados), sin robot

GRABAR: poner el robot en la marca de inicio, con el mismo rumbo siempre. Boton del robot (o
Enter) = empezar; empujar hasta el final; boton (o Enter) = terminar. El programa desarma el
robot cada vez que se presiona el boton: los motores nunca reciben comando mientras se graba.
Empujar parejo desde el chasis, sin levantarlo, y llevar el rumbo como se quiere que vaya.

AJUSTAR: recalcula cada pasada desde los conteos crudos con RADIO_RUEDA y L_GEOM actuales de
config.py, las reparte por longitud de arco normalizada, promedia posicion, rumbo y rapidez, y
descarta las pasadas que se alejan mucho del promedio. Si se recalibra la odometria, ajustar de
nuevo (correr avisa si los parametros cambiaron).

CORRER: el robot en la misma marca y rumbo de inicio. Boton (o Enter) = arrancar. El boton
durante la corrida es el paro de emergencia del firmware; al volver a armar sigue donde iba.

Archivos en recorridos/: pasada_<fecha>.csv (una por grabacion), recorrido_final.csv/.json
(el ajuste) y recorrido_final.png si hay matplotlib. Las lineas crudas del USB quedan en
registros/<fecha>/ como en robot.py.
"""
import argparse
import glob
import json
import math
import os
import select
import sys
import threading
import time

import numpy as np

import config
from enlaces import Locomocion, buscar_puertos
from odometria import Odometria, envolver
from registro import Registro

CARPETA = "recorridos"
PASO_M = 0.01                 # resolucion del recorrido final
MIN_PASADA_M = 0.30           # pasadas mas cortas se rechazan (boton presionado dos veces)
TOL_LONGITUD = 0.15           # pasada descartada si su longitud difiere mas que esto de la mediana
RMS_MIN_DESCARTE = 0.05       # [m] umbral minimo de desviacion RMS para descartar una pasada
RMS_FACTOR_DESCARTE = 2.5     # ... o mas de este factor por la mediana de las pasadas
ADELANTO_M = 0.20             # punto de persecucion (lookahead) sobre la trayectoria
VENTANA_M = 0.60              # busqueda de avance sobre la trayectoria (evita saltar a otro tramo)
TOL_FIN_M = 0.04
T_SIN_AVANCE_S = 8.0          # armado, con comando y sin avanzar: se detiene y avisa
V_MAX_GRABADA = 0.30          # tope con --vel-grabada (empujando a mano se va mas rapido)


# ====================================================================== utilidades
def ruta(nombre):
    return os.path.join(CARPETA, nombre)


def pasadas_disponibles():
    return sorted(glob.glob(ruta("pasada_*.csv")))


class Teclado:
    """Enter sin bloquear (Linux/SSH). En Windows no hay select sobre stdin: solo el boton."""

    def __init__(self):
        self.ok = os.name != "nt" and sys.stdin.isatty()

    def enter(self):
        if not self.ok:
            return False
        if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            return True
        return False


class LocoGrabadora(Locomocion):
    """Locomocion que ademas guarda cada trama L (ms del ESP32 y conteos) mientras graba."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.grabando = False
        self.muestras = []
        self.n_armados = 0           # flancos de subida de 'armado' = pulsaciones que arman
        self._armado_previo = None

    def trama(self, tipo, v, t_rx):
        super().trama(tipo, v, t_rx)
        if tipo != "L":
            return
        if self.grabando:
            self.muestras.append((v[1], *v[2:6]))
        armado = bool(self.flags & 1)
        if self._armado_previo is False and armado:
            self.n_armados += 1
        self._armado_previo = armado


def abrir_loco(args, reg, armar_sim_en_s):
    odom = Odometria()
    mundo = None
    if args.sim:
        import sim
        mundo = sim.Mundo(reg, error_escala=0.03, deriva_dps=0.3)
        mundo.segs = []                         # sin paredes del croquis: solo interesa la trayectoria
        loco = LocoGrabadora(None, reg, odom, puerto=mundo.puerto_loco)
        mundo.iniciar(armar_en_s=armar_sim_en_s)
    else:
        ruta_loco = config.PUERTO_LOCO or buscar_puertos().get("LOCO")
        if ruta_loco is None:
            raise SystemExit("No encontre el ESP32 de locomocion (python3 diagnostico.py puertos).")
        loco = LocoGrabadora(ruta_loco, reg, odom)
    loco.iniciar()
    t = time.monotonic()
    while loco.conteos is None and time.monotonic() - t < 3.0:
        time.sleep(0.05)
    if loco.conteos is None:
        raise SystemExit("El ESP32 de locomocion no manda tramas L.")
    return loco, mundo


def esperar_inicio(loco, teclado, texto):
    """Espera una pulsacion del boton (flanco que arma) o Enter. Devuelve 'boton' o 'enter'."""
    print(texto, flush=True)
    n0 = loco.n_armados
    while True:
        if loco.n_armados != n0:
            return "boton"
        if teclado.enter():
            return "enter"
        time.sleep(0.02)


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
    """Inconsistencia de las 4 ruedas: en Mecanum sin deslizamiento w0 + w1 - w2 - w3 = 0.
    Se devuelve como distancia equivalente [m] para compararla con lo recorrido."""
    c = np.asarray(conteos, float)
    d = np.diff(c, axis=0) * 2 * math.pi / np.array(config.CPR)
    r = config.RADIO_RUEDA / 4 * (d[:, 0] + d[:, 1] - d[:, 2] - d[:, 3])
    return float(np.sum(np.abs(r)))


def suavizar(v, n=15):
    if len(v) < n:
        return v
    k = np.ones(n) / n
    return np.convolve(np.pad(v, n // 2, mode="edge"), k, mode="valid")[:len(v)]


def leer_pasada(archivo):
    datos = np.loadtxt(archivo, delimiter=",", skiprows=1, ndmin=2)
    return datos[:, 0] * 1000.0, datos[:, 1:5]


def analizar(archivo):
    """Pasada recalculada con la odometria actual: dict con arco, pose, rapidez y estadisticas."""
    t_ms, conteos = leer_pasada(archivo)
    x, y, th, v = integrar(t_ms, conteos)
    ds = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(ds)])
    # Solo puntos que avanzan: quita los tramos quieto (inicio, final, pausas) para el ajuste por arco.
    m = np.concatenate([[True], np.diff(s) > 1e-4])
    t = (t_ms - t_ms[0]) / 1000.0
    en_mov = np.concatenate([[False], ds / np.maximum(np.diff(t), 1e-3) > 0.03])
    return {
        "nombre": os.path.splitext(os.path.basename(archivo))[0],
        "s": s[m], "x": x[m], "y": y[m], "th": np.unwrap(th[m]), "v": suavizar(v)[m],
        "longitud": float(s[-1]), "duracion": float(t[-1]), "t_mov": float(np.sum(np.diff(t)[en_mov[1:]])),
        "v_max": float(np.max(suavizar(v))) if len(v) else 0.0,
        "final": (float(x[-1]), float(y[-1]), math.degrees(th[-1])),
        "residuo": residuo_ruedas(conteos),
    }


def remuestrear(p, n):
    u = np.linspace(0.0, 1.0, n)
    su = p["s"] / p["s"][-1]
    return {k: np.interp(u, su, p[k]) for k in ("x", "y", "th", "v")}


def combinar(pasadas):
    """Promedio por longitud de arco normalizada. Devuelve (recorrido, info de cada pasada usada,
    nombres descartados con motivo). Las pasadas deben empezar en la misma pose fisica."""
    descartes = []
    validas = [p for p in pasadas if p["longitud"] >= MIN_PASADA_M]
    descartes += [(p["nombre"], "muy corta (%.2f m)" % p["longitud"]) for p in pasadas if p not in validas]
    if not validas:
        raise ValueError("ninguna pasada valida")
    med = float(np.median([p["longitud"] for p in validas]))
    lejos = [p for p in validas if abs(p["longitud"] - med) > TOL_LONGITUD * med]
    if len(validas) - len(lejos) >= 1 and len(validas) >= 3:
        descartes += [(p["nombre"], "longitud %.2f m vs mediana %.2f" % (p["longitud"], med)) for p in lejos]
        validas = [p for p in validas if p not in lejos]
    for _ in range(2):                         # promedio -> descartar las alejadas -> promedio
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
    meta = {
        "fecha": time.strftime("%Y-%m-%d %H:%M:%S"),
        "radio_rueda": config.RADIO_RUEDA, "l_geom": config.L_GEOM, "cpr": list(config.CPR),
        "longitud_m": float(rec["s"][-1]),
        "final": [float(rec["x"][-1]), float(rec["y"][-1]), math.degrees(float(rec["th"][-1]))],
        "pasadas": [{k: p[k] for k in ("nombre", "longitud", "duracion", "rms", "desv_max")} for p in info],
        "descartadas": [{"nombre": n, "motivo": m} for n, m in descartes],
    }
    with open(ruta("recorrido_final.json"), "w") as f:
        json.dump(meta, f, indent=1)
    return meta


def cargar_recorrido():
    if not os.path.exists(ruta("recorrido_final.csv")):
        raise SystemExit("No hay recorrido_final.csv: grabar pasadas y ajustar primero.")
    d = np.loadtxt(ruta("recorrido_final.csv"), delimiter=",", skiprows=1, ndmin=2)
    meta = json.load(open(ruta("recorrido_final.json")))
    rec = {"s": d[:, 0], "x": d[:, 1], "y": d[:, 2], "th": np.radians(d[:, 3]), "v": d[:, 4]}
    return rec, meta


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
    a1.plot(rec["x"], rec["y"], "k", lw=2, label="recorrido final")
    a1.plot(0, 0, "go")
    a1.set_aspect("equal")
    a1.set_xlabel("x odom [m] (adelante al inicio)")
    a1.set_ylabel("y odom [m] (izquierda)")
    a1.grid(True)
    a1.legend(fontsize=7)
    a2.plot(rec["s"], rec["v"], "k", lw=2)
    a2.set_xlabel("s [m]")
    a2.set_ylabel("rapidez empujando [m/s]")
    a2.grid(True)
    fig.tight_layout()
    fig.savefig(ruta("recorrido_final.png"), dpi=110)
    plt.close(fig)
    return ruta("recorrido_final.png")


# ====================================================================== simulador (empuje)
def empuje_simulado(mundo, numero):
    """Hilo que 'empuja' el robot simulado: recta, curva a la izquierda, recta, curva a la derecha,
    con variaciones de rapidez y rumbo como las de una persona. Emula tambien el boton."""
    rng = np.random.default_rng(numero)
    tramos = [(2.5, 0.0), (1.6, 1 / 1.0), (2.0, 0.0), (1.2, -1 / 0.8), (1.0, 0.0)]   # (metros, curvatura 1/m)

    def mandar(vx, wz):
        mundo.cmd = [vx, rng.normal(0, 0.01), wz]
        mundo.t_cmd = time.monotonic()

    def bucle():
        time.sleep(1.0)
        mundo.armado = True                   # "boton": empezar
        time.sleep(0.5)
        for dist, k in tramos:
            v = 0.35 * rng.uniform(0.8, 1.2)
            dist *= rng.uniform(0.98, 1.02)
            k_var = k * rng.uniform(0.97, 1.03)
            t0 = time.monotonic()
            while time.monotonic() - t0 < dist / v:
                mandar(v, v * k_var)
                time.sleep(0.05)
        mundo.cmd = [0.0, 0.0, 0.0]
        time.sleep(1.0)
        mundo.armado = True                   # "boton": terminar (el programa lo desarmo al empezar)

    threading.Thread(target=bucle, daemon=True).start()


# ====================================================================== comandos
def cmd_grabar(args):
    reg = Registro(activo=not args.sin_registro)
    loco, mundo = abrir_loco(args, reg, armar_sim_en_s=1e9)
    tec = Teclado()
    loco.parar()
    loco.enviar("A", 0)
    numero = len(pasadas_disponibles()) + 1
    if mundo is not None:
        empuje_simulado(mundo, numero)
    try:
        esperar_inicio(loco, tec, "\nPasada %d. Robot en la marca de inicio, con el rumbo de siempre.\n"
                       "Boton del robot (o Enter) = EMPEZAR." % numero)
        loco.enviar("A", 0)                   # motores libres durante toda la grabacion
        loco.muestras = []
        loco.grabando = True
        n_fin = loco.n_armados
        print("Grabando: empujar el robot. Boton (o Enter) = TERMINAR.", flush=True)
        t_print = 0.0
        while loco.n_armados == n_fin and not tec.enter():
            if loco.armado:
                loco.enviar("A", 0)
            if time.monotonic() - t_print > 0.5 and loco.muestras:
                t_print = time.monotonic()
                p, v = loco.odometria.pose_odom(), loco.odometria.vel
                print("\r  t %5.1f s  recorrido %6.2f m  v %.2f m/s  pose %6.2f %6.2f %5.0f   " % (
                    (loco.muestras[-1][0] - loco.muestras[0][0]) / 1000, loco.odometria.recorrido,
                    math.hypot(v[0], v[1]), p[0], p[1], math.degrees(p[2])), end="", flush=True)
            reg.vaciar()
            time.sleep(0.02)
        loco.grabando = False
        loco.enviar("A", 0)
        print()
    finally:
        loco.grabando = False
        loco.parar()
        loco.enviar("A", 0)
    muestras = loco.muestras
    if len(muestras) < 10:
        print("Pasada vacia: no se guarda.")
        reg.cerrar()
        return
    os.makedirs(CARPETA, exist_ok=True)
    nombre = ruta("pasada_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
    t0 = muestras[0][0]
    with open(nombre, "w") as f:
        f.write("t_s,c0,c1,c2,c3\n")
        for m in muestras:
            f.write("%.3f,%d,%d,%d,%d\n" % ((m[0] - t0) / 1000.0, *m[1:]))
    p = analizar(nombre)
    print("Longitud %.2f m en %.1f s (%.1f s en movimiento), v media %.2f m/s, v max %.2f m/s" % (
        p["longitud"], p["duracion"], p["t_mov"], p["longitud"] / max(p["t_mov"], 1e-3), p["v_max"]))
    print("Pose final (odom): x %.2f  y %.2f  rumbo %.0f grados" % p["final"])
    if mundo is not None:
        print("Simulador: pose REAL final %.2f %.2f %.0f en el marco del inicio." % sim_pose_real(mundo))
    print("Residuo de ruedas %.3f m (%.1f %% del recorrido; > 5 %% sugiere deslizamiento al empujar)" % (
        p["residuo"], 100 * p["residuo"] / max(p["longitud"], 1e-3)))
    guardar = True
    if tec.ok and not args.si:
        guardar = input("Guardar esta pasada? [S/n] ").strip().lower() not in ("n", "no")
    if guardar and p["longitud"] >= MIN_PASADA_M:
        print("Guardada: " + nombre)
        reg.evento("Pasada guardada " + nombre)
    else:
        os.remove(nombre)
        print("Descartada.")
    reg.cerrar()


def cmd_ajustar(args):
    archivos = pasadas_disponibles()
    if args.pasadas:
        archivos = [a for a in archivos if os.path.splitext(os.path.basename(a))[0] in args.pasadas
                    or os.path.basename(a) in args.pasadas]
    if not archivos:
        print("No hay pasadas en %s/." % CARPETA)
        return None
    pasadas = [analizar(a) for a in archivos]
    try:
        rec, info, descartes = combinar(pasadas)
    except ValueError as e:
        print("No se pudo ajustar: %s" % e)
        return None
    meta = guardar_recorrido(rec, info, descartes)
    print("\n%-24s %8s %8s %8s %8s %8s %8s" % ("pasada", "long m", "t mov s", "v med", "v max", "RMS m", "max m"))
    for p in info:
        print("%-24s %8.2f %8.1f %8.2f %8.2f %8.3f %8.3f" % (
            p["nombre"], p["longitud"], p["t_mov"], p["longitud"] / max(p["t_mov"], 1e-3), p["v_max"], p["rms"], p["desv_max"]))
    for n, m in descartes:
        print("  descartada %s: %s" % (n, m))
    print("Recorrido final: %.2f m con %d pasadas; final en x %.2f  y %.2f  rumbo %.0f; dispersion max %.3f m" % (
        meta["longitud_m"], len(info), *meta["final"], float(rec["dispersion"].max())))
    if len(info) < 3:
        print("  Con menos de 3 pasadas no se pueden descartar pasadas malas: grabar mas.")
    png = dibujar(rec, info)
    print("Guardado en %s/recorrido_final.csv y .json%s" % (CARPETA, (" y " + png) if png else ""))
    return rec


class Seguidor:
    """Seguimiento holonomico de la trayectoria grabada: velocidad hacia un punto adelantado sobre
    la trayectoria (pure pursuit) y rumbo al de la grabacion en ese punto. Todo en el marco odom
    del inicio, igual que la grabacion."""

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
            self.terminado = True              # llego, o en el ultimo tramo empezo a alejarse del final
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
        vx, vy = c * vxm + s * vym, -s * vxm + c * vym
        wz = max(-config.W_MAX, min(config.W_MAX, config.K_RUMBO * envolver(self.th[self.i] - th)))
        return vx, vy, wz

    def error_lateral(self, pose):
        return float(math.hypot(self.p[self.i, 0] - pose[0], self.p[self.i, 1] - pose[1]))


def cmd_correr(args):
    rec, meta = cargar_recorrido()
    if abs(meta["radio_rueda"] - config.RADIO_RUEDA) > 1e-6 or abs(meta["l_geom"] - config.L_GEOM) > 1e-6:
        print("AVISO: el ajuste se hizo con RADIO %.4f / L %.3f y config.py tiene %.4f / %.3f. Ajustar de nuevo." % (
            meta["radio_rueda"], meta["l_geom"], config.RADIO_RUEDA, config.L_GEOM))
        if not args.sim and sys.stdin.isatty() and input("Seguir igual? [s/N] ").strip().lower() not in ("s", "si"):
            return
    reg = Registro(activo=not args.sin_registro)
    loco, mundo = abrir_loco(args, reg, armar_sim_en_s=1.5)
    tec = Teclado()
    loco.parar()
    loco.enviar("Q", 1 if args.ir else 0)
    vel = None if args.vel_grabada else args.vel
    seg = Seguidor(rec, vel)
    print("Recorrido de %.2f m (%d pasadas), %s. IR frontal %s." % (
        meta["longitud_m"], len(meta["pasadas"]),
        "rapidez grabada (%.2f-%.2f m/s)" % (config.V_RUEDA_MIN, V_MAX_GRABADA) if vel is None else "%.2f m/s" % vel,
        "habilitado" if args.ir else "ignorado"))
    corriendo = [True]
    try:
        if loco.armado:
            loco.enviar("A", 0)
            time.sleep(0.1)
        como = esperar_inicio(loco, tec, "Robot en la marca de inicio con el rumbo de siempre.\n"
                              "Boton del robot (o Enter) = ARRANCAR. Durante la corrida: boton = paro, Ctrl+C = salir.")
        if como == "enter":
            loco.enviar("A", 1)
        loco.odometria = Odometria()          # marco odom = pose de inicio, como en la grabacion
        t_ini = t_print = t_avance = time.monotonic()
        s_avance = 0.0
        while corriendo[0] and not seg.terminado:
            t0 = time.monotonic()
            pose = loco.odometria.pose_odom()
            if not loco.armado:
                loco.parar()
                t_avance = t0
                if t0 - t_print > 1.0:
                    t_print = t0
                    print("  desarmado (paro). Boton para seguir.", flush=True)
            else:
                cmd = seg.paso(pose)
                loco.velocidad(*cmd)
                if seg.s[seg.i] > s_avance + 0.05:
                    s_avance, t_avance = seg.s[seg.i], t0
                elif t0 - t_avance > T_SIN_AVANCE_S:
                    reg.evento("Sin avance en %.0f s en s = %.2f m: se detiene." % (T_SIN_AVANCE_S, seg.s[seg.i]))
                    break
                reg.nav({"s": "%.3f" % seg.s[seg.i], "x": "%.3f" % pose[0], "y": "%.3f" % pose[1],
                         "th": "%.1f" % math.degrees(pose[2]), "e_lat": "%.3f" % seg.error_lateral(pose),
                         "vx": "%.3f" % cmd[0], "vy": "%.3f" % cmd[1], "wz": "%.3f" % cmd[2]})
                if t0 - t_print > 1.0:
                    t_print = t0
                    print("  s %6.2f / %.2f m  pose %6.2f %6.2f %5.0f  error %.3f m" % (
                        seg.s[seg.i], seg.s[-1], pose[0], pose[1], math.degrees(pose[2]), seg.error_lateral(pose)), flush=True)
            reg.vaciar()
            time.sleep(max(0.0, config.PERIODO_CMD_S - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        print("\nInterrumpido.")
    finally:
        loco.parar()
        time.sleep(0.6)                       # que termine de frenar con la rampa antes de desarmar
        loco.enviar("A", 0)
    pose = loco.odometria.pose_odom()
    fx, fy, fth = meta["final"]
    print("%s en %.1f s. Pose final odom %.2f %.2f %.0f; objetivo %.2f %.2f %.0f (diferencia %.3f m, %.0f grados)." % (
        "Terminado" if seg.terminado else "Detenido", time.monotonic() - t_ini, pose[0], pose[1], math.degrees(pose[2]),
        fx, fy, fth, math.hypot(pose[0] - fx, pose[1] - fy), math.degrees(envolver(pose[2] - math.radians(fth)))))
    if mundo is not None:
        print("Simulador: pose REAL final %.2f %.2f %.0f en el marco del inicio." % sim_pose_real(mundo))
    reg.evento("Correr: %s, pose final %s" % ("terminado" if seg.terminado else "detenido", pose))
    reg.cerrar()


def sim_pose_real(mundo):
    """Pose real del robot simulado en el marco de su pose de inicio (para comparar sin odometria)."""
    import mapa
    from odometria import a_local
    ini = (mapa.INICIO[0], mapa.INICIO[1], math.radians(mapa.INICIO[2]))
    x, y = a_local(ini, (mundo.x, mundo.y))
    return x, y, math.degrees(envolver(mundo.th - ini[2]))


def cmd_listar(_):
    archivos = pasadas_disponibles()
    if not archivos:
        print("No hay pasadas.")
    for a in archivos:
        p = analizar(a)
        print("%-24s %6.2f m  %5.1f s  final %6.2f %6.2f %5.0f" % (p["nombre"], p["longitud"], p["duracion"], *p["final"]))
    if os.path.exists(ruta("recorrido_final.json")):
        m = json.load(open(ruta("recorrido_final.json")))
        print("Ajuste del %s: %.2f m con %s" % (m["fecha"], m["longitud_m"], ", ".join(p["nombre"] for p in m["pasadas"])))


def cmd_borrar(_):
    archivos = pasadas_disponibles()
    for i, a in enumerate(archivos):
        print("  %d  %s" % (i + 1, os.path.basename(a)))
    r = input("Numero de pasada a borrar (Enter = ninguna): ").strip()
    if r.isdigit() and 1 <= int(r) <= len(archivos):
        os.remove(archivos[int(r) - 1])
        print("Borrada. Ajustar de nuevo para actualizar el recorrido final.")


MENU = """
Recorrido manual (respaldo del tramo exterior)
  g  grabar una pasada empujando el robot
  a  ajustar: combinar las pasadas en el recorrido final
  c  correr el recorrido final
  l  listar pasadas      b  borrar una pasada      t  terminar
> """


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("modo", nargs="?", choices=("grabar", "ajustar", "correr", "listar"))
    p.add_argument("--pasadas", nargs="*", help="ajustar: solo estas pasadas (nombre sin .csv)")
    p.add_argument("--vel", type=float, default=config.V_CRUCERO, help="correr: rapidez constante [m/s]")
    p.add_argument("--vel-grabada", action="store_true",
                   help="correr: usar la rapidez promedio grabada, limitada a %.2f-%.2f m/s" % (config.V_RUEDA_MIN, V_MAX_GRABADA))
    p.add_argument("--ir", action="store_true", help="correr: habilitar el KY-032 frontal (afuera el sol da falsos)")
    p.add_argument("--si", action="store_true", help="grabar: guardar sin preguntar")
    p.add_argument("--sim", action="store_true", help="usar el simulador (empuje simulado al grabar)")
    p.add_argument("--sin-registro", action="store_true")
    args = p.parse_args()
    comandos = {"grabar": cmd_grabar, "ajustar": cmd_ajustar, "correr": cmd_correr, "listar": cmd_listar}
    if args.modo:
        comandos[args.modo](args)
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
