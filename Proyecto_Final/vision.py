"""Camara (Arducam IMX219 USB), conos naranjas y marcador ArUco.

La deteccion de conos es la de Pruebas/Deteccion_Conos/conos.py (color + forma, union de las dos
manchas que deja la franja reflectiva), ahora con posicion en el marco robot:
  - por el plano del piso (base del cono + altura e inclinacion de la camara), si la base se ve;
  - si no, por la altura aparente del cono (CONO_ALTO_M).
El color se calibra con el visor (ver_camara.py) y queda en config_conos.json, un perfil por zona.

Dos metodos de color por perfil ("metodo"):
  "naranja" (1 dic): canal R - max(G, B), cuanto mas rojo que verde y azul es cada pixel. Es como
            un filtro de color en fotografia blanco y negro, pero sin perder la imagen: con sol o en
            sombra el cono queda blanco y casi todo lo demas negro. Se corta con "umbral_naranja"
            y ademas de las formas de siempre se acepta un cono por ser un triangulo con la punta
            arriba (conos sueltos de lejos, despues de cortar el reflejo del piso).
  "hsv"     (antes): caja HSV. Los perfiles guardados sin "metodo" siguen con HSV.
"""
import json
import math
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import config
import geometria_robot as G

RUTA_CONFIG = Path(__file__).with_name("config_conos.json")
CONFIG_DEFECTO = {
    "camara": config.CAMARA_INDICE,
    "ancho": config.CAMARA_ANCHO,
    "alto": config.CAMARA_ALTO,
    "fps": config.CAMARA_PROCESAR_HZ,
    "autofoco": True,
    "fov_horizontal_grados": config.CAMARA_FOV_H_DEG,
    "alto_cono_m": config.CONO_ALTO_M,
    "hsv_min": [2, 120, 90],
    "hsv_max": [22, 255, 255],
    "area_minima_frac": 0.0004,
}


# Perfiles de color: la luz cambia a lo largo del recorrido (pasillo exterior / aula), asi que el
# rango HSV se guarda con nombre. config_conos.json:
#   {..., "hsv_min", "hsv_max", "area_minima_frac",      <- perfil activo (compatibilidad)
#    "perfil": "aula", "perfiles": {"exterior": {...}, "aula": {...}}}
CLAVES_PERFIL = ("hsv_min", "hsv_max", "area_minima_frac", "controles", "metodo", "umbral_naranja")
CONFIG_DEFECTO["controles"] = {}                  # controles V4L2 del perfil; vacio = no tocar (auto)
METODOS = ("naranja", "hsv")
UMBRAL_NARANJA_DEFECTO = 60
UMBRAL_NARANJA_MIN = 40                           # mas bajo acepta piso y madera (R apenas mayor que G)
CONFIG_DEFECTO["metodo"] = "hsv"                  # perfil sin "metodo" = guardado antes del 1 dic
CONFIG_DEFECTO["umbral_naranja"] = UMBRAL_NARANJA_DEFECTO
# Valor de las claves que un perfil viejo no trae (si no, se quedaria el del perfil anterior)
_FALTANTE = {"controles": {}, "metodo": "hsv", "umbral_naranja": UMBRAL_NARANJA_DEFECTO}


def cargar_config():
    cfg = dict(CONFIG_DEFECTO)
    if RUTA_CONFIG.exists():
        cfg.update(json.loads(RUTA_CONFIG.read_text(encoding="utf-8")))
    cfg.setdefault("perfiles", {})
    if not cfg["perfiles"]:                       # archivo viejo: su rango es el perfil "general"
        cfg["perfiles"]["general"] = {k: cfg[k] for k in CLAVES_PERFIL}
    if cfg.get("perfil") not in cfg["perfiles"]:
        cfg["perfil"] = next(iter(cfg["perfiles"]))
    usar_perfil(cfg, cfg["perfil"])
    return cfg


def usar_perfil(cfg, nombre):
    """Pone en cfg el rango del perfil (en vivo). False si no existe."""
    p = cfg.get("perfiles", {}).get(nombre)
    if p is None:
        return False
    for k in CLAVES_PERFIL:
        if k in p:
            cfg[k] = list(p[k]) if isinstance(p[k], list) else (dict(p[k]) if isinstance(p[k], dict) else p[k])
        elif k in _FALTANTE:
            cfg[k] = dict(_FALTANTE[k]) if isinstance(_FALTANTE[k], dict) else _FALTANTE[k]
    cfg["perfil"] = nombre
    return True


def eliminar_perfil(cfg, nombre):
    """Quita el perfil del archivo. False si no estaba guardado."""
    if nombre not in cfg.get("perfiles", {}):
        return False
    del cfg["perfiles"][nombre]
    disco = json.loads(RUTA_CONFIG.read_text(encoding="utf-8")) if RUTA_CONFIG.exists() else {}
    disco.setdefault("perfiles", {}).pop(nombre, None)
    if disco.get("perfil") == nombre:
        disco["perfil"] = next(iter(disco["perfiles"]), "general")
    RUTA_CONFIG.write_text(json.dumps(disco, indent=2), encoding="utf-8")
    return True


def guardar_config(cfg, perfil=None):
    """Escribe config_conos.json. Con perfil, el rango actual se guarda con ese nombre (lo crea si
    no existe) y queda como activo; sin perfil, en el perfil activo."""
    nombre = perfil or cfg.get("perfil") or "general"
    cfg.setdefault("perfiles", {})[nombre] = {
        k: (list(cfg[k]) if isinstance(cfg[k], list) else (dict(cfg[k]) if isinstance(cfg[k], dict) else cfg[k]))
        for k in CLAVES_PERFIL if k in cfg}
    cfg["perfil"] = nombre
    RUTA_CONFIG.write_text(json.dumps(cfg, indent=2), encoding="utf-8")


# ---------------------------------------------------------------- controles de la camara (V4L2)
# Exposicion, ganancia y brillo se fijan con v4l2-ctl (sudo apt install v4l-utils), que funciona
# aunque OpenCV tenga la camara abierta. Los nombres dependen del driver; se listan los que hay.
CONTROLES_UTILES = ("auto_exposure", "exposure_time_absolute", "exposure_absolute", "gain", "brightness",
                    "contrast", "saturation", "white_balance_automatic", "white_balance_temperature",
                    "exposure_dynamic_framerate", "backlight_compensation")
_LINEA_CTRL = re.compile(r"^\s*(\w+)\s+0x[0-9a-f]+\s+\((\w+)\)\s*:\s*(.*)$")


def _dispositivo(indice):
    return indice if isinstance(indice, str) else "/dev/video%d" % indice


def listar_controles(indice):
    """{nombre: {tipo, min, max, step, default, value, inactivo, opciones}} de los controles utiles.
    {} si no hay v4l2-ctl (o no es Linux)."""
    if not shutil.which("v4l2-ctl"):
        return {}
    try:
        txt = subprocess.run(["v4l2-ctl", "-d", _dispositivo(indice), "--list-ctrls-menus"],
                             capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    out, ultimo = {}, None
    for linea in txt.splitlines():
        m = _LINEA_CTRL.match(linea)
        if m:
            nombre, tipo, resto = m.groups()
            ultimo = None
            if nombre not in CONTROLES_UTILES:
                continue
            d = {"tipo": tipo, "inactivo": "inactive" in resto, "opciones": {}}
            for k, v in re.findall(r"(\w+)=(-?\d+)", resto):
                d[k] = int(v)
            out[nombre] = d
            ultimo = nombre
        elif ultimo and re.match(r"^\s+\d+:", linea):        # opcion de un menu
            n, texto = linea.strip().split(":", 1)
            out[ultimo]["opciones"][int(n)] = texto.strip()
    return out


def fijar_controles(indice, valores):
    """Aplica {nombre: valor}. Primero los modos automaticos (si la exposicion automatica esta
    activa, el valor manual se ignora). Devuelve (ok, mensaje)."""
    if not valores:
        return True, ""
    if not shutil.which("v4l2-ctl"):
        return False, "falta v4l2-ctl: sudo apt install v4l-utils"
    orden = sorted(valores, key=lambda n: 0 if n in ("auto_exposure", "white_balance_automatic") else 1)
    errores = []
    for n in orden:
        r = subprocess.run(["v4l2-ctl", "-d", _dispositivo(indice), "-c", "%s=%d" % (n, int(valores[n]))],
                           capture_output=True, text=True, timeout=3)
        if r.returncode != 0:
            errores.append("%s: %s" % (n, (r.stderr or r.stdout).strip()[:80]))
    return (not errores), "; ".join(errores)


# ---------------------------------------------------------------- camara
def abrir_camara(indice, ancho, alto, fps=15, autofoco=True):
    """Abre la camara en MJPG (en YUYV la Arducam baja a ~10 fps). None si no hay camara."""
    if sys.platform == "win32":
        backend = cv2.CAP_DSHOW
    elif sys.platform.startswith("linux"):
        backend = cv2.CAP_V4L2
    else:
        backend = cv2.CAP_ANY
    cap = cv2.VideoCapture(indice, backend)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 1 if autofoco else 0)
    return cap


def describir_camara(cap):
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    codec = "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4)).strip("\x00 ")
    return "%dx%d %s %.0f fps" % (cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT),
                                   codec or "?", cap.get(cv2.CAP_PROP_FPS))


# ---------------------------------------------------------------- conos en la imagen
def canal_naranja(bgr):
    """'Filtro' por software: R - max(G, B) por pixel (0 = nada naranja, 255 = rojo puro).
    El naranja de los conos queda alto con sol y en sombra; paredes, piso, cielo y pasto quedan
    cerca de 0 (G o B igualan a R). Lo rojo de verdad (un logo, un carro) tambien sale: lo descarta
    la forma."""
    f = cv2.GaussianBlur(bgr, (5, 5), 0)
    b, g, r = cv2.split(f)
    return cv2.subtract(r, cv2.max(g, b))          # satura en 0


def umbral_de_muestras(valores):
    """Umbral del canal naranja a partir de los valores del canal dentro de los conos calibrados:
    40 % de la mediana (deja pasar la parte en sombra y el borde), nunca menos de UMBRAL_NARANJA_MIN."""
    v = sorted(int(x) for x in valores)
    if not v:
        return UMBRAL_NARANJA_DEFECTO
    return max(UMBRAL_NARANJA_MIN, int(0.4 * v[len(v) // 2]))


def _limpiar(m, ancho):
    lado = max(3, round(ancho / 256)) | 1
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (lado, lado))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, k, iterations=2)


def mascara_naranja(bgr, cfg):
    """Pixeles que cuentan como cono segun el metodo del perfil (ver arriba)."""
    if cfg.get("metodo") == "naranja":
        u = int(cfg.get("umbral_naranja", UMBRAL_NARANJA_DEFECTO))
        _, m = cv2.threshold(canal_naranja(bgr), u - 1, 255, cv2.THRESH_BINARY)
        return _limpiar(m, bgr.shape[1])
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    h0, s0, v0 = (int(v) for v in cfg["hsv_min"])
    h1, s1, v1 = (int(v) for v in cfg["hsv_max"])
    if h0 <= h1:
        m = cv2.inRange(hsv, (h0, s0, v0), (h1, s1, v1))
    else:  # el rango cruza el rojo (ej. H de 170 a 15)
        m = cv2.inRange(hsv, (h0, s0, v0), (179, s1, v1)) | cv2.inRange(hsv, (0, s0, v0), (h1, s1, v1))
    return _limpiar(m, bgr.shape[1])


TRIANGULARIDAD_MIN = 0.62    # area de la mancha / area del menor triangulo que la encierra (conos: 0.86-0.96)


def triangulo(envolvente):
    """(triangularidad, vertices 3x2) del menor triangulo que encierra la envolvente, si tiene la
    punta arriba y centrada y la base abajo (un cono parado); (0, None) si no."""
    area = cv2.contourArea(envolvente)
    if area < 30:
        return 0.0, None
    area_t, tri = cv2.minEnclosingTriangle(envolvente.astype(np.float32))
    if tri is None or area_t <= 0:
        return 0.0, None
    tri = tri.reshape(3, 2)
    x, y, w, h = cv2.boundingRect(envolvente)
    punta, b1, b2 = tri[np.argsort(tri[:, 1])]
    if not (punta[1] < y + 0.35 * h and abs(punta[0] - (x + w / 2)) < 0.35 * w and min(b1[1], b2[1]) > y + 0.6 * h):
        return 0.0, None
    return area / area_t, tri


def triangulo_rectangulo(propia):
    """Medio cono: cuando el brillo (sol, lampara, reflejo) se come una mitad, queda un triangulo
    rectangulo con un lado vertical (el eje del cono), la punta arriba y la base abajo.
    Recibe la mascara recortada a la caja de la mancha. Devuelve (calidad 0-1, lado del eje) con el
    eje "izq" o "der", o (0.0, None) si no lo es. El eje es la parte vertical: ahi estaba el centro."""
    h, w = propia.shape[:2]
    if h < 14 or w < 4 or not 1.6 <= h / w <= 8.0:
        return 0.0, None
    filas = np.arange(int(0.12 * h), int(0.95 * h))
    mitad = propia > 0
    vacias = ~mitad[filas].any(axis=1)
    if vacias.any():
        return 0.0, None
    izq = np.array([np.argmax(mitad[r]) for r in filas], float)
    der = np.array([w - 1 - np.argmax(mitad[r][::-1]) for r in filas], float)
    relleno = np.count_nonzero(mitad) / float(h * w)
    if not 0.33 <= relleno <= 0.72:                  # un triangulo rectangulo llena ~0.5 de su caja
        return 0.0, None
    mejor = (0.0, None)
    for eje, vertical, inclinado in (("izq", izq, der), ("der", w - 1 - der, w - 1 - izq)):
        # el lado del eje queda quieto y el otro se abre hacia abajo
        if vertical.std() > 0.12 * w or vertical.mean() > 0.2 * w:
            continue
        b, a = np.polyfit(filas.astype(float), inclinado, 1)
        res = inclinado - (a + b * filas)
        tot = ((inclinado - inclinado.mean()) ** 2).sum()
        r2 = 1.0 - (res ** 2).sum() / tot if tot > 0 else 0.0
        abre = b * h                                   # cuanto se abre de punta a base, en pixeles
        if r2 >= 0.8 and abre >= 0.6 * w and inclinado[: max(2, len(filas) // 5)].mean() <= 0.5 * w:
            calidad = r2 * min(1.0, relleno / 0.5)
            if calidad > mejor[0]:
                mejor = (calidad, eje)
    return mejor


def _mitades_de_un_cono(mascara, x, y, w, h, corte):
    """True si las dos partes que dejaria el corte son medios conos espejo: la de la izquierda con el
    eje vertical pegado al corte y la de la derecha igual. Es un solo cono con una franja de brillo."""
    ejes = []
    for x0, x1 in ((x, corte), (corte + 1, x + w)):
        parte = mascara[y:y + h, x0:x1]
        ys, xs = np.nonzero(parte)
        if len(xs) == 0:
            return False
        ejes.append(triangulo_rectangulo(np.ascontiguousarray(parte[ys.min():ys.max() + 1, xs.min():xs.max() + 1]))[1])
    return ejes == ["der", "izq"]


def _juntar_mitades(conos):
    """Dos medios conos espejo (eje vertical de uno frente al del otro, casi pegados, misma base) son
    un solo cono con una franja de brillo en medio: se devuelven como uno con la caja de los dos."""
    usados, salida = set(), []
    medios = [i for i, c in enumerate(conos) if c.get("mitad")]
    for i in medios:
        if i in usados or conos[i]["mitad"] != "der":
            continue
        for j in medios:
            if j in usados or j == i or conos[j]["mitad"] != "izq":
                continue
            a, b = conos[i], conos[j]
            hueco = b["x"] - (a["x"] + a["w"])
            base_a, base_b = a["y"] + a["h"], b["y"] + b["h"]
            if (-2 <= hueco <= max(6, 0.5 * min(a["w"], b["w"])) and abs(base_a - base_b) <= 0.1 * max(a["h"], b["h"])):
                y0 = min(a["y"], b["y"])
                junto = dict(a)
                junto.update({"x": a["x"], "w": b["x"] + b["w"] - a["x"], "y": y0, "h": max(base_a, base_b) - y0,
                              "mitad": None, "por_inclinacion": False, "lado": a["lado"] or b["lado"],
                              "triangulo": round(min(a["triangulo"], b["triangulo"]), 2)})
                salida.append(junto)
                usados.update((i, j))
                break
    return [c for k, c in enumerate(conos) if k not in usados] + salida


def _unir_franjas(contornos):
    """Agrupa manchas apiladas verticalmente: la franja blanca reflejante parte al cono en dos."""
    cajas = [cv2.boundingRect(c) for c in contornos]
    padre = list(range(len(cajas)))

    def raiz(i):
        while padre[i] != i:
            padre[i] = padre[padre[i]]
            i = padre[i]
        return i

    for i in range(len(cajas)):
        for j in range(i + 1, len(cajas)):
            a, b = sorted((cajas[i], cajas[j]), key=lambda r: r[1])
            ax, ay, aw, ah = a
            bx, by, bw, bh = b
            traslape = min(ax + aw, bx + bw) - max(ax, bx)
            hueco = by - (ay + ah)
            if traslape >= 0.6 * min(aw, bw) and hueco <= 0.8 * max(ah, bh) and aw <= 1.15 * bw:
                padre[raiz(i)] = raiz(j)
                continue
            # Mitades izquierda/derecha del mismo cono separadas por el brillo vertical del sol o la luz:
            # misma altura, una al lado de la otra, casi pegadas.
            iz, de = sorted((cajas[i], cajas[j]), key=lambda r: r[0])
            lado = de[0] - (iz[0] + iz[2])
            vert = min(iz[1] + iz[3], de[1] + de[3]) - max(iz[1], de[1])
            if (lado <= max(3, 0.25 * min(iz[2], de[2])) and vert >= 0.7 * min(iz[3], de[3])
                    and max(iz[3], de[3]) <= 1.4 * min(iz[3], de[3])):
                padre[raiz(i)] = raiz(j)
    grupos = {}
    for i, c in enumerate(contornos):
        grupos.setdefault(raiz(i), []).append(c)
    return [np.vstack(g) for g in grupos.values()]


def _corte_dos_puntas(mascara, x, y, w, h):
    """Columna (absoluta) donde partir una mancha con DOS puntas arriba (dos conos pegados por la
    base, la sombra o la perspectiva), o None. Mira filas del 10 al 50 % del alto: si en varias hay
    dos tramos de color separados, corta en el centro del hueco."""
    def tramos_en(r):
        fila = mascara[r, x:x + w] > 0
        cambios = np.flatnonzero(np.diff(fila.astype(np.int8)))
        if fila[0]:
            cambios = np.r_[-1, cambios]
        if fila[-1]:
            cambios = np.r_[cambios, w - 1]
        return [t for t in ((cambios[i] + 1, cambios[i + 1]) for i in range(0, len(cambios) - 1, 2)) if t[1] - t[0] >= 2]
    # Un brillo vertical (sol, lampara) parte UN cono de arriba a abajo; dos conos pegados se juntan
    # abajo. Si el hueco sigue en la parte baja, no se parte.
    bajas = range(y + int(h * 0.7), y + int(h * 0.95))
    if bajas and sum(len(tramos_en(r)) >= 2 for r in bajas) > 0.5 * len(bajas):
        return None
    cortes = []
    for r in range(y + max(1, h // 10), y + h // 2):
        fila = mascara[r, x:x + w] > 0
        cambios = np.flatnonzero(np.diff(fila.astype(np.int8)))
        if fila[0]:
            cambios = np.r_[-1, cambios]
        if fila[-1]:
            cambios = np.r_[cambios, w - 1]
        tramos = [(cambios[i] + 1, cambios[i + 1]) for i in range(0, len(cambios) - 1, 2)]
        tramos = [t for t in tramos if t[1] - t[0] >= 2]
        if len(tramos) >= 2:
            hueco = (tramos[0][1] + tramos[1][0]) / 2
            if tramos[1][0] - tramos[0][1] >= 3:
                cortes.append(hueco)
    if len(cortes) < max(3, h // 15):
        return None
    return x + int(sorted(cortes)[len(cortes) // 2])


CONO_PENDIENTE = (config.CONO_BASE_M - config.CONO_PUNTA_M) / config.CONO_ALTO_M   # ~0.48: ancho/alto


def _inclinacion(mascara, x, y, w, h):
    """Ajuste lineal del ancho de la mancha por fila: ancho = a + b * fila. Un cono se abre hacia
    abajo con b ~ CONO_PENDIENTE a cualquier distancia (la proporcion no depende de la escala), asi
    que sirve para reconocer un cono aunque solo se vea una parte. (b, r2, ancho en la fila de arriba)."""
    anchos = np.count_nonzero(mascara[y:y + h, x:x + w], axis=1).astype(float)
    filas = np.arange(h, dtype=float)
    k0, k1 = int(0.1 * h), max(int(0.9 * h), int(0.1 * h) + 3)
    fy, fw = filas[k0:k1], anchos[k0:k1]
    if len(fy) < 4 or fw.max() <= 0:
        return 0.0, 0.0, 0.0
    b, a = np.polyfit(fy, fw, 1)
    res = fw - (a + b * fy)
    tot = ((fw - fw.mean()) ** 2).sum()
    r2 = 1.0 - (res ** 2).sum() / tot if tot > 0 else 0.0
    return float(b), float(r2), float(a)


def _parece_cono_por_inclinacion(b, r2, h):
    return h >= 12 and 0.5 * CONO_PENDIENTE <= b <= 2.0 * CONO_PENDIENTE and r2 >= 0.85


def detectar_conos(bgr, cfg, manchas=None):
    """(conos, mascara). Cada cono: x, y, w, h (caja en pixeles), cortado (bool, arriba/abajo),
    lado (bool, cortado por el borde izquierdo o derecho: forma relajada).
    Si se pasa la lista manchas, ahi quedan las manchas del color con area suficiente que NO pasaron
    la forma (un pedazo de cono, un cono pegado a otro): sirven para acercarse y volver a mirar."""
    alto_img, ancho_img = bgr.shape[:2]
    mascara = mascara_naranja(bgr, cfg)
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    area_min = cfg["area_minima_frac"] * ancho_img * alto_img
    piezas = [c for c in contornos if cv2.contourArea(c) >= area_min / 4]
    grupos = []
    for puntos in _unir_franjas(piezas):
        x, y, w, h = cv2.boundingRect(cv2.convexHull(puntos))
        # Reflejo en el piso pulido: el cono y su reflejo forman un rombo. La base del cono es la fila
        # mas ancha; si debajo queda mas del 12 % del alto, eso es reflejo y se descarta.
        if h >= 16:
            anchos = np.count_nonzero(mascara[y:y + h, x:x + w], axis=1).astype(float)
            suave = np.convolve(anchos, np.ones(3) / 3, mode="same")
            base = int(np.argmax(suave[h // 3:])) + h // 3
            if h - 1 - base > 0.12 * h:
                parte = np.ascontiguousarray(mascara[y:y + base + 1, x:x + w])
                cs, _ = cv2.findContours(parte, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                if cs:
                    puntos = max(cs, key=cv2.contourArea) + (x, y)
                    x, y, w, h = cv2.boundingRect(cv2.convexHull(puntos))
        corte = _corte_dos_puntas(mascara, x, y, w, h) if h >= 16 and w >= 12 else None
        if corte is not None and _mitades_de_un_cono(mascara, x, y, w, h, corte):
            corte = None                                    # un brillo vertical parte UN cono, no son dos
        if corte is None:
            grupos.append(puntos)
            continue
        for x0, x1 in ((x, corte), (corte + 1, x + w)):     # dos conos pegados: uno por lado del corte
            parte = np.ascontiguousarray(mascara[y:y + h, x0:x1])
            cs, _ = cv2.findContours(parte, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if cs:
                grupos.append(max(cs, key=cv2.contourArea) + (x0, y))
    conos = []
    for puntos in grupos:
        envolvente = cv2.convexHull(puntos)
        x, y, w, h = cv2.boundingRect(envolvente)
        if cv2.contourArea(envolvente) < area_min:
            continue
        lado = x <= 1 or x + w >= ancho_img - 1
        mancha = {"x": x, "y": y, "w": w, "h": h}
        silueta = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(silueta, envolvente - (x, y), 255)
        propia = mascara[y:y + h, x:x + w] & silueta
        b, r2, a = _inclinacion(propia, 0, 0, w, h)
        por_inclinacion = not lado and _parece_cono_por_inclinacion(b, r2, h)
        anchos = np.count_nonzero(silueta, axis=1)
        cuarto = max(1, h // 4)
        relleno = cv2.countNonZero(propia) / max(1, cv2.countNonZero(silueta))
        clasico = (h >= 8 and 0.7 <= h / w <= (8.0 if lado else 3.5)
                   and anchos[:cuarto].mean() <= (0.8 if lado else 0.6) * anchos[-cuarto:].mean()   # punta angosta
                   and relleno >= 0.45)
        # Forma clasica (cono entero) O lados con la inclinacion de un cono (sirve con conos
        # parciales: cortados por el borde de la imagen, tapados o con un brillo que se come un pedazo).
        forma_ok = clasico or (por_inclinacion and relleno >= 0.45)
        # Metodo naranja: un cono que se ve ENTERO (sin tocar ningun borde) tiene que ser un casi
        # triangulo con la punta arriba. El canal naranja tambien deja pasar lo rojo de verdad (logos,
        # carros) y la forma clasica sola aceptaba pedazos de un logo (1 dic, foto frente a Red Bull).
        # Los cortados por un borde (muy cerca o al lado) siguen con las reglas de antes.
        tri, vertices, mitad_eje = 0.0, None, None
        cortado = y <= 1 or y + h >= alto_img - 1
        if cfg.get("metodo") == "naranja" and not lado and not cortado:
            if 0.8 <= h / max(w, 1) <= 3.5:
                tri, vertices = triangulo(envolvente)
            forma_ok = tri >= TRIANGULARIDAD_MIN
            if not forma_ok:
                # Medio cono: el brillo se comio una mitad y queda un triangulo rectangulo.
                calidad, eje = triangulo_rectangulo(propia)
                if eje is not None:
                    forma_ok, mitad_eje, tri = True, eje, calidad
        elif cfg.get("metodo") == "naranja" and y <= 1 and y + h < 0.5 * alto_img:
            # Cortado arriba: el cono esta tan cerca que la punta sale del cuadro, y entonces su base
            # cae en la mitad de abajo. Una mancha pegada arriba y corta es un letrero o un logo.
            forma_ok = False
        es_tri = tri >= TRIANGULARIDAD_MIN and mitad_eje is None
        if not forma_ok:
            if manchas is not None:
                manchas.append(mancha)
            continue
        conos.append({"x": x, "y": y, "w": w, "h": h, "cortado": cortado, "lado": lado,
                      "pendiente": round(b, 3), "ancho_punta": a,
                      "por_inclinacion": not clasico and not es_tri and mitad_eje is None,
                      "triangulo": round(tri, 2), "vertices": vertices, "mitad": mitad_eje})
    conos = _juntar_mitades(conos)
    conos.sort(key=lambda c: -c["h"])
    return conos, mascara


# ---------------------------------------------------------------- pixeles -> marco robot
class ModeloCamara:
    """Pinhole sin distorsion a partir del FOV horizontal; pose de la camara de geometria_robot."""

    def __init__(self, ancho, alto, fov_h_deg, inclinacion_deg=G.CAMARA_INCLINACION_DEG,
                 altura_m=None):
        self.ancho, self.alto = ancho, alto
        self.f = (ancho / 2) / math.tan(math.radians(fov_h_deg) / 2)
        self.cx, self.cy = ancho / 2, alto / 2
        self.t = math.radians(inclinacion_deg)
        self.h = G.altura_camara_m() if altura_m is None else altura_m
        self.x0, self.y0 = G.CAMARA_X_MM / 1000, G.CAMARA_Y_MM / 1000

    def rayo(self, u, v):
        """Direccion (marco robot, sin normalizar) del pixel (u, v)."""
        xn, yn = (u - self.cx) / self.f, (v - self.cy) / self.f
        c, s = math.cos(self.t), math.sin(self.t)
        return (c - yn * s, -xn, -s - yn * c)

    def rumbo(self, u, v):
        r = self.rayo(u, v)
        return math.atan2(r[1], r[0])

    def al_piso(self, u, v):
        """Punto del piso (x, y) visto en el pixel, o None si el rayo no baja."""
        r = self.rayo(u, v)
        if r[2] >= -1e-3:
            return None
        k = self.h / -r[2]
        return self.x0 + k * r[0], self.y0 + k * r[1]

    def matriz(self):
        return np.array([[self.f, 0, self.cx], [0, self.f, self.cy], [0, 0, 1]], float)

    def a_robot(self, p_cam):
        """Vector del marco de la camara de OpenCV (x der, y abajo, z adelante) al marco robot."""
        c, s = math.cos(self.t), math.sin(self.t)
        x, y, z = p_cam
        return (self.x0 + z * c - y * s, self.y0 - x, self.h - z * s - y * c)


def ubicar_conos(conos, modelo, alto_cono):
    """Agrega xr, yr (marco robot, m), distancia y rumbo a cada cono.

    Cono entero en la imagen: distancia por su ALTURA aparente (alto_cono * f / h). Su error es
    proporcional (FOV o alto mal puestos = mismo % en todas las distancias). El plano del piso
    depende de la inclinacion de la camara y su error crece con la distancia: con 2 grados de
    error, una puerta de 0.50 m a 2 m se mide de 0.38 o 0.72 m y deja de reconocerse como puerta
    (30 nov). El piso solo se usa si el cono esta cortado arriba (muy cerca) y su base se ve."""
    alto_img = modelo.alto
    for c in conos:
        u = c["x"] + c["w"] / 2
        if c.get("mitad"):                                   # medio cono: el centro es el lado vertical
            u = c["x"] if c["mitad"] == "izq" else c["x"] + c["w"]
        base_visible = c["y"] + c["h"] < alto_img - 1
        punta_visible = c["y"] > 1
        base = None
        if not (punta_visible and base_visible) and base_visible:
            base = modelo.al_piso(u, c["y"] + c["h"])
        if base is None and punta_visible and not base_visible and c.get("ancho_punta", 0) >= 6:
            # Cono cortado abajo (muy cerca): su alto en la imagen no sirve. El ajuste de los lados
            # extrapolado a la punta da el ancho de la punta (CONO_PUNTA_M) en pixeles: d = D * f / ancho.
            d = config.CONO_PUNTA_M * modelo.f / c["ancho_punta"]
            if 0.2 <= d <= 2.0:
                ang = modelo.rumbo(u, c["y"])         # la punta esta sobre el eje del cono
                c["xr"], c["yr"] = modelo.x0 + d * math.cos(ang), modelo.y0 + d * math.sin(ang)
                c["metodo"] = "inclinacion"
                c["dist"] = math.hypot(c["xr"], c["yr"])
                c["rumbo"] = math.atan2(c["yr"], c["xr"])
                continue
        if base is not None:
            ang = math.atan2(base[1] - modelo.y0, base[0] - modelo.x0)
            base = (base[0] + 0.0675 * math.cos(ang), base[1] + 0.0675 * math.sin(ang))  # centro (base de 13.5 cm)
            c["metodo"] = "piso"
        else:
            d = alto_cono * modelo.f / c["h"]
            ang = modelo.rumbo(u, c["y"] + c["h"] / 2)
            base = (modelo.x0 + d * math.cos(ang), modelo.y0 + d * math.sin(ang))
            c["metodo"] = "altura"
            # Sobre el piso? (1 dic: el toro rojo de la maquina de Red Bull junto a P2 salia como cono). Un cono
            # entero a < 2 m tiene la base en el piso: el rayo de su base tiene que bajar y tocar el piso a una
            # distancia parecida. Algo colgado en una pared o maquina da un rayo que no baja o toca lejisimos.
            # Solo de cerca: de lejos el rayo de la base casi no baja y unos grados de inclinacion lo arruinan.
            if base_visible and d < 2.0:
                piso = modelo.al_piso(u, c["y"] + c["h"])
                if piso is None or math.hypot(piso[0] - modelo.x0, piso[1] - modelo.y0) > 2.5 * d + 0.3:
                    c["elevado"] = True
        c["xr"], c["yr"] = base
        c["dist"] = math.hypot(*base)
        c["rumbo"] = math.atan2(base[1], base[0])
    return conos


def buscar_pares(conos):
    """Todos los pares de conos separados ~0.5 m: lista de (cx, cy, rumbo_cruce, distancia, (cono_a, cono_b))
    en marco robot, del mas cercano al mas lejano. La navegacion escoge el que cuadra con el croquis."""
    pares = []
    for i in range(len(conos)):
        for j in range(i + 1, len(conos)):
            a, b = conos[i], conos[j]
            sep = math.hypot(a["xr"] - b["xr"], a["yr"] - b["yr"])
            if abs(sep - config.CONO_SEPARACION_M) > config.CONO_SEPARACION_TOL_M:
                continue
            cx, cy = (a["xr"] + b["xr"]) / 2, (a["yr"] + b["yr"]) / 2
            nx, ny = -(b["yr"] - a["yr"]), b["xr"] - a["xr"]
            if nx * cx + ny * cy < 0:           # la normal apunta hacia adelante (lejos del robot)
                nx, ny = -nx, -ny
            pares.append((cx, cy, math.atan2(ny, nx), math.hypot(cx, cy), ((a["xr"], a["yr"]), (b["xr"], b["yr"]))))
    return sorted(pares, key=lambda p: p[3])


def buscar_puerta(conos):
    """Par de conos separado ~0.5 m mas cercano. Devuelve (cx, cy, rumbo_cruce) en marco robot."""
    pares = buscar_pares(conos)
    return pares[0] if pares else None


def detectar_y_ubicar(bgr, cfg):
    """Para las herramientas: deteccion + posicion con el modelo de camara de la configuracion."""
    conos, mascara = detectar_conos(bgr, cfg)
    modelo = ModeloCamara(bgr.shape[1], bgr.shape[0], cfg["fov_horizontal_grados"])
    return [c for c in ubicar_conos(conos, modelo, cfg["alto_cono_m"]) if not c.get("elevado")], mascara


def texto_conos(conos):
    if not conos:
        return "sin conos"
    return " | ".join("cono %d: %.2f m, %+.1f grados (%s)" % (i + 1, c["dist"], math.degrees(c["rumbo"]), c["metodo"])
                      for i, c in enumerate(conos))


def dibujar(bgr, conos):
    for c in conos:
        x, y, w, h = c["x"], c["y"], c["w"], c["h"]
        cv2.rectangle(bgr, (x, y), (x + w, y + h), (0, 255, 0), 2)
        if "dist" in c:
            texto = "%.2f m %+.0f" % (c["dist"], math.degrees(c["rumbo"]))
            cv2.putText(bgr, texto, (x, max(18, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
            cv2.putText(bgr, texto, (x, max(18, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return bgr


# ---------------------------------------------------------------- ArUco
def _detector(nombre):
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, nombre))
    if hasattr(cv2.aruco, "ArucoDetector"):                    # OpenCV >= 4.7
        det = cv2.aruco.ArucoDetector(dic, cv2.aruco.DetectorParameters())
        return det.detectMarkers
    params = cv2.aruco.DetectorParameters_create()             # OpenCV 4.6 (apt de Bookworm)
    return lambda gris: cv2.aruco.detectMarkers(gris, dic, parameters=params)


class Aruco:
    """Prueba varios diccionarios hasta que uno detecta y desde ahi usa solo ese."""

    def __init__(self, modelo, lado=config.ARUCO_LADO_M):
        self.modelo = modelo
        self.lado = lado
        self.detectores = {n: _detector(n) for n in config.ARUCO_DICCIONARIOS if hasattr(cv2.aruco, n)}
        self.fijo = None
        h = lado / 2
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)

    def detectar(self, gris):
        nombres = [self.fijo] if self.fijo else list(self.detectores)
        for n in nombres:
            esquinas, ids, _ = self.detectores[n](gris)
            if ids is not None and len(ids):
                self.fijo = n
                return self._pose(n, int(np.asarray(ids).ravel()[0]), np.asarray(esquinas[0]).reshape(4, 2))
        return None

    def _pose(self, dic, ident, esquinas):
        ok, rvec, tvec = cv2.solvePnP(self.obj, esquinas.astype(np.float32), self.modelo.matriz(), None,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None
        rot, _ = cv2.Rodrigues(rvec)
        centro = self.modelo.a_robot(tvec.ravel())
        x0, y0, z0 = self.modelo.a_robot((0, 0, 0))
        normal = [a - b for a, b in zip(self.modelo.a_robot(rot[:, 2]), (x0, y0, z0))]   # hacia la camara
        arriba = [a - b for a, b in zip(self.modelo.a_robot(-rot[:, 1]), (x0, y0, z0))]
        return {"dic": dic, "id": ident, "x": centro[0], "y": centro[1], "z": centro[2],
                "normal": normal, "arriba": arriba, "esquinas": esquinas}


# ---------------------------------------------------------------- hilo de vision
class Vision:
    """Lee la camara en su propio hilo y deja el ultimo resultado en self.resultado."""

    def __init__(self, registro=None, indice=None):
        self.cfg = cargar_config()
        self.registro = registro
        self.indice = self.cfg["camara"] if indice is None else indice
        self.modelo = ModeloCamara(self.cfg["ancho"], self.cfg["alto"], self.cfg["fov_horizontal_grados"])
        self.aruco = Aruco(self.modelo)
        self.buscar_aruco_siempre = False
        self.resultado = {"t": 0.0, "conos": [], "puerta": None, "aruco": None}
        self.ultimo_cuadro = None
        self.fps = 0.0
        self._vivo = threading.Event()
        self._cap = None

    def iniciar(self):
        self._cap = abrir_camara(self.indice, self.cfg["ancho"], self.cfg["alto"],
                                 config.CAMARA_PROCESAR_HZ, self.cfg["autofoco"])
        if self._cap is None:
            raise RuntimeError("No hay camara en %s" % self.indice)
        if self.cfg.get("controles"):
            ok, msg = fijar_controles(self.indice, self.cfg["controles"])
            if self.registro and not ok:
                self.registro.evento("Controles de camara del perfil %s: %s" % (self.cfg["perfil"], msg))
        if self.registro:
            self.registro.evento("Camara: " + describir_camara(self._cap))
        self._vivo.set()
        threading.Thread(target=self._bucle, name="vision", daemon=True).start()
        return self

    def detener(self):
        self._vivo.clear()

    def usar_perfil(self, nombre):
        """Cambia el rango de color y los controles de camara del perfil, en vivo. False si el perfil
        no existe (se queda con el actual)."""
        ok = usar_perfil(self.cfg, nombre)
        msg = ""
        if ok and self.cfg.get("controles"):
            bien, msg = fijar_controles(self.indice, self.cfg["controles"])
        if self.registro:
            self.registro.evento("Perfil de color %s%s%s" % (nombre, "" if ok else ": NO EXISTE, sigue " + self.cfg["perfil"],
                                                            ("  camara: " + msg) if msg else ""))
        return ok

    def procesar(self, cuadro, t, n=0):
        manchas = []
        conos, _ = detectar_conos(cuadro, self.cfg, manchas)
        for m in manchas:                         # solo direccion: sin forma no hay distancia fiable
            m["rumbo"] = self.modelo.rumbo(m["x"] + m["w"] / 2, m["y"] + m["h"] / 2)
        conos = [c for c in ubicar_conos(conos, self.modelo, self.cfg["alto_cono_m"]) if not c.get("elevado")]
        pares = buscar_pares(conos)
        puerta = pares[0] if pares else None
        aruco = None
        if self.buscar_aruco_siempre or n % config.ARUCO_CADA_N_CUADROS == 0:
            aruco = self.aruco.detectar(cv2.cvtColor(cuadro, cv2.COLOR_BGR2GRAY))
        self.resultado = {"t": t, "conos": conos, "puerta": puerta, "aruco": aruco, "manchas": manchas, "pares": pares}
        return self.resultado

    def _bucle(self):
        n, t_fps, cuadros, fallos = 0, time.monotonic(), 0, 0
        while self._vivo.is_set():
            ok, cuadro = self._cap.read()
            t = time.monotonic()
            if not ok:
                fallos += 1
                if fallos in (5, 50) and self.registro:
                    self.registro.evento("Camara sin imagen (%d lecturas fallidas)" % fallos)
                time.sleep(0.05)
                continue
            fallos = 0
            self.ultimo_cuadro = cuadro
            self.procesar(cuadro, t, n)
            n += 1
            cuadros += 1
            if t - t_fps >= 2:
                self.fps, cuadros, t_fps = cuadros / (t - t_fps), 0, t
