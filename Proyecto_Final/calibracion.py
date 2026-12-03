"""Calibracion de los sensores de distancia de percepcion (TF-Luna y Sharp), aplicada en la Pi.

Un solo archivo, calibracion.json (junto a este modulo), lo escribe calibrar_sensores.py y lo
lee enlaces.py antes de pasar cada lectura a la falda. Asi la calibracion afecta a TODO lo que
usa la falda (esquivar, robot_total.py, diagnostico) sin recargar el firmware. Si el archivo no existe,
no se corrige nada.

    TF-Luna:  real = k * medido + b          medido = dist_mm que ya entrega el firmware
                                             (el firmware ya aplica TF_ESCALA/TF_OFFSET_MM; esto
                                             se suma ENCIMA de eso)
    Sharp:    real = a / (mV - b)            sale de los mV crudos, no de la curva del firmware

Las funciones de ajuste (ajustar_tf, ajustar_sharp) no necesitan hardware ni numpy.
"""
import json
import math
import os
import time

RUTA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibracion.json")

SHARP_MIN_MM, SHARP_MAX_MM = 100, 800    # alcance util del GP2Y0A21YK0F (igual que el firmware)

_cache = {"datos": None}


# ------------------------------------------------------------------ archivo
def cargar(ruta=None):
    """Devuelve el dict guardado, o {} si no existe o esta danado."""
    ruta = ruta or RUTA
    try:
        with open(ruta, encoding="utf-8") as f:
            datos = json.load(f)
        return datos if isinstance(datos, dict) else {}
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as e:
        print("!! calibracion.json ilegible (%s): se usan los valores del firmware" % e)
        return {}


def guardar(datos, ruta=None):
    """Escribe el archivo (deja calibracion.json.bak con la version anterior)."""
    ruta = ruta or RUTA
    if os.path.exists(ruta):
        os.replace(ruta, ruta + ".bak")
    datos = dict(datos, version=1, fecha=time.strftime("%Y-%m-%d %H:%M:%S"))
    with open(ruta, "w", encoding="utf-8") as f:
        json.dump(datos, f, indent=2, ensure_ascii=False)
    recargar(ruta)


def recargar(ruta=None):
    _cache["datos"] = cargar(ruta)
    return _cache["datos"]


def activa():
    if _cache["datos"] is None:
        recargar()
    return _cache["datos"]


# ------------------------------------------------------------------ correcciones (las usa enlaces.py)
def tf_mm(dist_mm):
    c = activa().get("tf")
    if not c:
        return dist_mm
    return max(0.0, c["k"] * dist_mm + c["b"])


def sharp_mm(lado, mm_fw, mv):
    """mm_fw: lectura del firmware (0 = nada dentro de ~80 cm, 100 = demasiado cerca);
    mv: milivoltios crudos. Si no hay calibracion de ese lado, devuelve mm_fw."""
    c = activa().get("sharp", {}).get(lado)
    if not c or mm_fw <= SHARP_MIN_MM:
        return mm_fw
    den = mv - c["b"]
    if den <= 0:
        return mm_fw
    return min(max(c["a"] / den, SHARP_MIN_MM), SHARP_MAX_MM)


# ------------------------------------------------------------------ ajustes
def rms(errores):
    return math.sqrt(sum(e * e for e in errores) / len(errores)) if errores else 0.0


def ajustar_tf(medidos, reales):
    """Minimos cuadrados real = k * medido + b. Devuelve dict con k, b, n, rms_antes, rms_despues,
    max_abs, residuos (corregido - real, uno por muestra)."""
    n = len(medidos)
    if n < 2 or max(medidos) - min(medidos) < 50:
        raise ValueError("hacen falta al menos 2 distancias distintas (separadas >= 5 cm)")
    mx, my = sum(medidos) / n, sum(reales) / n
    sxx = sum((x - mx) ** 2 for x in medidos)
    k = sum((x - mx) * (y - my) for x, y in zip(medidos, reales)) / sxx
    b = my - k * mx
    residuos = [k * x + b - y for x, y in zip(medidos, reales)]
    return {"k": k, "b": b, "n": n,
            "rms_antes": rms([x - y for x, y in zip(medidos, reales)]),
            "rms_despues": rms(residuos), "max_abs": max(abs(r) for r in residuos),
            "residuos": residuos}


def ajustar_sharp(mvs, reales):
    """Ajusta real = a / (mV - b) minimizando el error en mm (no en voltaje). Para cada b el mejor
    'a' sale en forma cerrada; b se busca en una rejilla y se afina. Devuelve a, b, n, rms_despues,
    max_abs, residuos."""
    n = len(mvs)
    if n < 3 or len({round(d / 10) for d in reales}) < 3:
        raise ValueError("hacen falta al menos 3 distancias distintas (mejor 6 a 8 entre 100 y 800 mm)")
    tope = min(mvs) - 1.0

    def evaluar(b):
        u = [1.0 / (m - b) for m in mvs]
        a = sum(d * x for d, x in zip(reales, u)) / sum(x * x for x in u)
        return sum((a * x - d) ** 2 for d, x in zip(reales, u)), a

    lo, pasos = -500.0, 400
    paso = (tope - lo) / pasos
    mejor = min(range(pasos + 1), key=lambda i: evaluar(lo + paso * i)[0])
    izq, der = max(lo, lo + paso * (mejor - 1)), min(tope, lo + paso * (mejor + 1))
    for _ in range(60):
        m1, m2 = izq + (der - izq) / 3, der - (der - izq) / 3
        if evaluar(m1)[0] < evaluar(m2)[0]:
            der = m2
        else:
            izq = m1
    b = (izq + der) / 2
    _, a = evaluar(b)
    residuos = [a / (m - b) - d for m, d in zip(mvs, reales)]
    return {"a": a, "b": b, "n": n, "rms_despues": rms(residuos),
            "max_abs": max(abs(r) for r in residuos), "residuos": residuos}
