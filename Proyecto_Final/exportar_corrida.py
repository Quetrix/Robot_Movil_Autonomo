"""Exporta una corrida de robot_total.py para revisarla (o mandarla a Claude) sin grabar video.

Cada corrida deja registros/<fecha_hora>/ con:
  eventos.txt   transiciones de estado y eventos (lo mismo que se ve en la terminal, con hora)
  nav.csv       20 Hz: estado, comando, pose por odometria
  vision.csv    cada cuadro procesado: conos y puertas vistos (marco robot)
  fotos/        momentos clave (puerta, obstaculo, fin...) y, a --fotos-hz (2 por s), el cuadro de la
                camara con lo detectado, el estado y la pose (*_v.jpg, 320x240)
  crudo_*.txt   tramas serie (no hace falta para revisar)

Este script hace, en registros/:
  <corrida>_resumen.txt   tiempo en cada estado, eventos, puertas cruzadas
  <corrida>_video.mp4     los cuadros *_v.jpg como video (velocidad real x --rapido)
  <corrida>_hoja.jpg      hoja de contactos: un cuadro por transicion de estado (para revisar rapido)
  <corrida>.zip           todo lo anterior + eventos, nav, vision y fotos (sin las tramas crudas)

Uso (en la Pi, desde Proyecto_Final):
  python3 exportar_corrida.py                 # la ultima corrida
  python3 exportar_corrida.py 20261201_193754 # una en particular
  python3 exportar_corrida.py --lista         # las corridas que hay
Despues, desde la laptop:  scp fede@robo-pi-5:~/pruebas-1dic/Proyecto_Final/registros/<corrida>.zip .
"""
import argparse
import csv
import glob
import os
import zipfile
from collections import OrderedDict

import config


def corridas(base):
    return sorted(d for d in glob.glob(os.path.join(base, "2*")) if os.path.isdir(d))


def resumen(carpeta):
    lineas = ["Corrida %s" % os.path.basename(carpeta), ""]
    nav = os.path.join(carpeta, "nav.csv")
    if os.path.exists(nav):
        tiempo, prev, t_prev, t_fin = OrderedDict(), None, None, 0.0
        with open(nav, encoding="utf-8") as f:
            for fila in csv.DictReader(f):
                try:
                    t = float(fila["t"])
                except (KeyError, ValueError):
                    continue
                if prev is not None:
                    tiempo[prev] = tiempo.get(prev, 0.0) + t - t_prev
                prev, t_prev, t_fin = fila.get("estado", "?"), t, t
        lineas.append("Duracion %.1f s. Tiempo por estado:" % t_fin)
        for e, s in sorted(tiempo.items(), key=lambda kv: -kv[1]):
            lineas.append("  %-14s %6.1f s" % (e, s))
        lineas.append("")
    ev = os.path.join(carpeta, "eventos.txt")
    if os.path.exists(ev):
        texto = open(ev, encoding="utf-8").read().splitlines()
        claves = ("cruzada", "deduzco", "retomo", "EVITAR", "ESCAPAR", "FIN", "esquive", "perdi", "deje de ver")
        lineas.append("Eventos clave:")
        lineas += ["  " + l for l in texto if any(k in l for k in claves)][:80]
        lineas += ["", "Eventos completos: eventos.txt (%d lineas)" % len(texto)]
    return "\n".join(lineas)


def cuadros(carpeta):
    return sorted(glob.glob(os.path.join(carpeta, "fotos", "*_v.jpg")))


def video(carpeta, salida, rapido):
    import cv2
    fs = cuadros(carpeta)
    if not fs:
        return 0
    hz = 2.0
    if len(fs) > 1:
        t0, t1 = (float(os.path.basename(f).split("_")[0]) for f in (fs[0], fs[-1]))
        hz = max(0.5, (len(fs) - 1) / max(t1 - t0, 1e-3))
    img = cv2.imread(fs[0])
    h, w = img.shape[:2]
    vw = cv2.VideoWriter(salida, cv2.VideoWriter_fourcc(*"mp4v"), hz * rapido, (w, h))
    for f in fs:
        im = cv2.imread(f)
        if im is not None:
            vw.write(cv2.resize(im, (w, h)))
    vw.release()
    return len(fs)


def hoja(carpeta, salida, max_cuadros=48):
    """Un cuadro por cambio de estado (el primero de cada tramo), en grilla de 6 columnas."""
    import cv2
    import numpy as np
    fs = cuadros(carpeta)
    nav = os.path.join(carpeta, "nav.csv")
    if not fs:
        return 0
    cambios = []
    if os.path.exists(nav):
        prev = None
        with open(nav, encoding="utf-8") as f:
            for fila in csv.DictReader(f):
                if fila.get("estado") != prev:
                    prev = fila.get("estado")
                    try:
                        cambios.append(float(fila["t"]))
                    except (KeyError, ValueError):
                        pass
    ts = [float(os.path.basename(f).split("_")[0]) for f in fs]
    elegidos = []
    for tc in cambios:
        i = min(range(len(ts)), key=lambda k: abs(ts[k] - tc - 0.6))   # poco despues del cambio
        if not elegidos or elegidos[-1] != i:
            elegidos.append(i)
    if len(elegidos) > max_cuadros:
        paso = len(elegidos) / max_cuadros
        elegidos = [elegidos[int(k * paso)] for k in range(max_cuadros)]
    ims = [cv2.resize(cv2.imread(fs[i]), (320, 240)) for i in elegidos]
    while len(ims) % 6:
        ims.append(np.zeros((240, 320, 3), np.uint8))
    filas = [np.hstack(ims[k:k + 6]) for k in range(0, len(ims), 6)]
    cv2.imwrite(salida, np.vstack(filas), [cv2.IMWRITE_JPEG_QUALITY, 75])
    return len(elegidos)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("corrida", nargs="?", help="carpeta dentro de registros/ (por defecto la ultima)")
    p.add_argument("--base", default=config.CARPETA_REGISTROS)
    p.add_argument("--lista", action="store_true", help="lista las corridas")
    p.add_argument("--rapido", type=float, default=2.0, help="velocidad del video respecto al tiempo real")
    p.add_argument("--sin-video", action="store_true")
    a = p.parse_args()
    todas = corridas(a.base)
    if a.lista:
        for d in todas:
            n = len(cuadros(d))
            print("%s  %3d cuadros  %s" % (os.path.basename(d), n,
                  open(os.path.join(d, "eventos.txt"), encoding="utf-8").readline().strip()[:60]
                  if os.path.exists(os.path.join(d, "eventos.txt")) else ""))
        return
    if not todas:
        raise SystemExit("No hay corridas en %s" % a.base)
    carpeta = os.path.join(a.base, a.corrida) if a.corrida else todas[-1]
    nombre = os.path.basename(carpeta.rstrip("/"))
    base = os.path.join(os.path.dirname(carpeta.rstrip("/")), nombre)
    texto = resumen(carpeta)
    open(base + "_resumen.txt", "w", encoding="utf-8").write(texto)
    print(texto)
    extra = [base + "_resumen.txt"]
    try:
        if not a.sin_video and video(carpeta, base + "_video.mp4", a.rapido):
            extra.append(base + "_video.mp4")
        if hoja(carpeta, base + "_hoja.jpg"):
            extra.append(base + "_hoja.jpg")
    except ImportError:
        print("(sin OpenCV: no hay video ni hoja)")
    with zipfile.ZipFile(base + ".zip", "w", zipfile.ZIP_DEFLATED) as z:
        for raiz, _, archivos in os.walk(carpeta):
            for f in archivos:
                if f.startswith("crudo_"):
                    continue
                ruta = os.path.join(raiz, f)
                z.write(ruta, os.path.relpath(ruta, os.path.dirname(carpeta.rstrip("/"))))
        for f in extra:
            z.write(f, os.path.basename(f))
    print("\nListo: %s.zip (%.1f MB)" % (base, os.path.getsize(base + ".zip") / 1e6))
    print("En la laptop: scp <usuario>@<pi>:<ruta>/%s.zip ." % os.path.relpath(base))


if __name__ == "__main__":
    main()
