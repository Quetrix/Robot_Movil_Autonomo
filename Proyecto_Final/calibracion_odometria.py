"""Calibracion de odometria por piso: la maquina de estados del diagrama "Calibracion" (1 dic).

    INICIO -> PREPARAR -> AVANCE 2 m -> (AVANCE 1 m) -> GIRO +90 (derecha) -> GIRO -90 (izquierda)
           -> VALIDACION (2 m, +90, -90 seguidos) -> GUARDAR
    En cada prueba: el robot se mueve, se mide con cinta lo que hizo DE VERDAD y se compara con lo
    que cree la odometria. Error aceptable -> siguiente. Si no -> AJUSTAR (se corrige el parametro
    con todas las mediciones de esa prueba) y se repite la prueba con el valor nuevo.

Que se calibra (por piso, en calibracion_odometria.json):
  radio   radio de rueda EFECTIVO (con el patinaje de ese piso): real = radio * giro de las ruedas.
          Con 2 m y 1 m se ajusta ademas un error fijo por tramo (arranque y frenado).
  l_der   L_GEOM efectivo al girar a la derecha (horario; en el marco robot es giro negativo).
  l_izq   idem a la izquierda (antihorario, positivo). Por separado porque el robot no gira igual.
  sobrepaso_avance_m / sobrepaso_giro_grados: cuanto sigue despues de mandar parar (para frenar antes).
  desvio_lateral_cm_por_m: cuanto se va de lado en una recta (+ izquierda); informativo.

Signos: el diagrama llama +90 al giro a la DERECHA. En el codigo (marco robot) la derecha es negativa.

La logica no habla con el robot: recibe un "movedor" (MovedorRobot en el robot, uno falso en las
pruebas) y funciones decir/preguntar (la terminal). Asi se prueba sin robot.
"""
import json
import math
import re
import time
from pathlib import Path

import config
import odometria as O

ESTADOS = ("INICIO", "PREPARAR", "AVANCE", "AJUSTAR_AVANCE", "GIRO_DER", "AJUSTAR_GIRO_DER", "GIRO_IZQ",
           "AJUSTAR_GIRO_IZQ", "VALIDACION", "GUARDAR", "FIN")
BRAZO_CM = 50.0          # el error de giro en cm se mide a esta distancia del centro del robot


class Salir(Exception):
    """El usuario pidio salir (q) o el robot se desarmo: se termina sin guardar."""


# ---------------------------------------------------------------- lectura de lo que se mide
def parsear_distancia(texto):
    """Distancia medida con cinta. '201.5' o '201.5cm' -> cm; '2.015m' -> m. Devuelve metros o None."""
    t = texto.strip().lower().replace(",", ".").replace(" ", "")
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)(cm|m)?", t)
    if not m:
        return None
    v = float(m.group(1))
    return v if m.group(2) == "m" else v / 100.0


def parsear_error_giro(texto, brazo_cm=BRAZO_CM):
    """Cuanto giro DE MAS (+) o de menos (-) respecto de 90 grados.
    '3' o '3g' -> grados; '4cm' -> 4 cm de separacion medidos a brazo_cm del centro (atan);
    '4cm@60' -> medidos a 60 cm. Devuelve grados o None."""
    t = texto.strip().lower().replace(",", ".").replace(" ", "")
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)(g|grados|°)?", t)
    if m:
        return float(m.group(1))
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)cm(?:@(\d+(?:\.\d+)?))?", t)
    if m:
        brazo = float(m.group(2)) if m.group(2) else brazo_cm
        return math.degrees(math.atan2(float(m.group(1)), brazo))
    return None


# ---------------------------------------------------------------- ajustes (minimos cuadrados)
def ajustar_radio(muestras):
    """muestras: [{"u": giro de ruedas equivalente = odo / radio_usado, "real": m}].
    Radio por minimos cuadrados por el origen (real = radio * u) y, si hay dos distancias distintas,
    recta con error fijo por tramo (real = k * u + b). Devuelve (radio, b o None)."""
    su2 = sum(m["u"] ** 2 for m in muestras)
    radio = sum(m["u"] * m["real"] for m in muestras) / su2
    b = None
    distintas = {round(m["objetivo"], 2) for m in muestras if "objetivo" in m}
    if len(distintas) >= 2:
        n = len(muestras)
        mu, mr = sum(m["u"] for m in muestras) / n, sum(m["real"] for m in muestras) / n
        var = sum((m["u"] - mu) ** 2 for m in muestras)
        if var > 1e-9:
            k = sum((m["u"] - mu) * (m["real"] - mr) for m in muestras) / var
            b = mr - k * mu
    return radio, b


def ajustar_l(muestras, radio):
    """muestras: [{"q": |giro odo| * L_usado / radio_usado, "real": |giro real| rad}].
    Giro real = radio / L * q  ->  pendiente s por el origen y L = radio / s."""
    s = sum(m["q"] * m["real"] for m in muestras) / sum(m["q"] ** 2 for m in muestras)
    return radio / s


# ---------------------------------------------------------------- movimientos en el robot
class MovedorRobot:
    """Mueve el robot real con la odometria en lazo cerrado, como la navegacion de afuera:
    recto a V_CRUCERO_AFUERA manteniendo el rumbo, y giros en el sitio. Se detiene antes del
    objetivo lo que se paso la vez anterior (sobrepaso) para quedar cerca de la marca."""

    def __init__(self, loco, odom, v=config.V_CRUCERO_AFUERA, w=2.0, quieto_s=2.5):
        self.loco, self.odom, self.v, self.w, self.quieto_s = loco, odom, v, w, quieto_s

    def _esperar_quieto(self, s=1.5):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            self.loco.velocidad(0.0, 0.0, 0.0)
            time.sleep(config.PERIODO_CMD_S)

    def _bucle(self, comando, avance, objetivo):
        """comando(pose) -> (vx, vy, wz); avance(pose) -> progreso; hasta progreso >= objetivo."""
        ultimo, t_mov = avance(self.odom.pose_odom()), time.monotonic()
        while True:
            if not self.loco.armado:
                self.loco.parar()
                raise Salir("el robot se desarmo (boton): prueba cancelada")
            pose = self.odom.pose_odom()
            p = avance(pose)
            if p >= objetivo:
                break
            if abs(p - ultimo) > 0.005:
                ultimo, t_mov = p, time.monotonic()
            elif time.monotonic() - t_mov > self.quieto_s:
                self.loco.parar()
                raise Salir("el robot no se movio en %.1f s (bateria, rueda trabada u obstaculo)" % self.quieto_s)
            self.loco.velocidad(*comando(pose))
            time.sleep(config.PERIODO_CMD_S)
        tope = avance(self.odom.pose_odom())
        self._esperar_quieto()
        return tope

    def recto(self, distancia, anticipo=0.0):
        """Avanza 'distancia' segun la odometria. Devuelve odo (avance final a lo largo del rumbo
        inicial), lateral (de lado, + izquierda), dth (cambio de rumbo) y tope (donde mando parar)."""
        x0, y0, th0 = self.odom.pose_odom()
        c, s = math.cos(th0), math.sin(th0)
        adelante = lambda p: c * (p[0] - x0) + s * (p[1] - y0)
        rumbo = lambda p: (self.v, 0.0, max(-1.0, min(1.0, config.K_RUMBO * O.envolver(th0 - p[2]))))
        tope = self._bucle(rumbo, adelante, distancia - anticipo)
        x, y, th = self.odom.pose_odom()
        return {"odo": adelante((x, y)), "lateral": -s * (x - x0) + c * (y - y0), "dth": O.envolver(th - th0), "tope": tope}

    def girar(self, angulo, anticipo=0.0):
        """Gira en el sitio 'angulo' rad (+ izquierda, - derecha). Devuelve odo (giro final, rad, con
        signo) y tope. Acumula el giro (no se confunde al pasar por +-180)."""
        sentido = 1.0 if angulo >= 0 else -1.0
        estado = {"acum": 0.0, "prev": self.odom.pose_odom()[2]}

        def girado(p):
            estado["acum"] += O.envolver(p[2] - estado["prev"])
            estado["prev"] = p[2]
            return sentido * estado["acum"]
        tope = self._bucle(lambda p: (0.0, 0.0, sentido * self.w), girado, abs(angulo) - anticipo)
        girado(self.odom.pose_odom())
        return {"odo": estado["acum"], "tope": sentido * tope}


# ---------------------------------------------------------------- maquina de estados
class CalibracionOdometria:
    """Ver el diagrama al inicio del archivo. correr() recorre los estados hasta FIN."""

    def __init__(self, odom, movedor, decir=print, preguntar=input, piso="afuera", ruta=None,
                 tol_avance_pct=1.5, tol_avance_cm=2.0, tol_giro_grados=2.0, con_un_metro=None, solo=None):
        self.odom, self.mov, self.decir, self._preguntar = odom, movedor, decir, preguntar
        self.piso, self.ruta = piso, ruta
        self.tol_pct, self.tol_cm, self.tol_g = tol_avance_pct, tol_avance_cm, tol_giro_grados
        self.con_un_metro = con_un_metro          # None = preguntar
        self.solo = solo                          # None | "giros" | "validacion"
        self.estado = "INICIO"
        self.historial = ["INICIO"]
        self.m_avance, self.m_der, self.m_izq = [], [], []
        self.sobrepaso_m, self.sobrepaso_rad = 0.0, 0.0
        self.error_fijo_m = None
        self.validacion = None
        self.intentos_validacion = 0
        self.base = None

    # ---- utilidades
    def preguntar(self, texto):
        r = self._preguntar(texto).strip()
        if r.lower() in ("q", "salir"):
            raise Salir("salida pedida")
        return r

    def _ir(self, estado):
        self.estado = estado
        self.historial.append(estado)

    def _medir(self, texto, parsear):
        while True:
            v = parsear(self.preguntar(texto))
            if v is not None:
                return v
            self.decir("  No entendi el numero. Ejemplos: 201.5   2.015m   (q = salir)")

    def params(self):
        return {"radio": self.odom.radio, "l_der": self.odom.l_der, "l_izq": self.odom.l_izq}

    def _tol_avance(self, d):
        return max(self.tol_cm / 100.0, self.tol_pct / 100.0 * d)

    # ---- estados
    def inicio(self):
        previa = O.cargar_calibracion(self.piso, self.ruta)
        if previa:
            O.aplicar_calibracion(self.odom, self.piso, self.ruta)
            self.sobrepaso_m = previa.get("sobrepaso_avance_m", 0.0)
            self.sobrepaso_rad = math.radians(previa.get("sobrepaso_giro_grados", 0.0))
            self.decir("Piso '%s': cargo la calibracion del %s." % (self.piso, previa.get("fecha", "?")))
        else:
            self.decir("Piso '%s': sin calibracion guardada, parto de config.py." % self.piso)
        self.base = self.params()
        self.decir("  radio %.4f m   L derecha %.4f m   L izquierda %.4f m" % (
            self.odom.radio, self.odom.l_der, self.odom.l_izq))
        self._ir("PREPARAR")

    def preparar(self):
        self.decir("\nPREPARAR: cinta en el piso para la marca de inicio y una linea recta de 2 m al frente.\n"
                   "  Mide siempre desde el mismo punto del robot (por ejemplo, el borde delantero).\n"
                   "  Durante las pruebas: el boton del robot lo detiene; q en cualquier pregunta sale sin guardar.")
        if self.solo == "validacion":
            return self._ir("VALIDACION")
        if self.solo == "giros":
            return self._ir("GIRO_DER")
        self._ir("AVANCE")

    def _prueba_avance(self, d):
        self.preguntar("\nAVANCE %.1f m: robot en la marca, alineado con la linea. [Enter] = avanzar " % d)
        r = self.mov.recto(d, self.sobrepaso_m)
        real = self._medir("  Distancia REAL recorrida, en cm (ej. 198.5): ", parsear_distancia)
        if not self._plausible(real, r["odo"], "%.1f cm" % (100 * real)):
            return self._prueba_avance(d)
        lat = self.preguntar("  Desvio lateral al final en cm (+ izquierda, - derecha; Enter = no medido): ")
        lat = parsear_distancia(lat) if lat else None
        m = {"objetivo": d, "odo": r["odo"], "real": real, "u": r["odo"] / self.odom.radio, "radio": self.odom.radio,
             "sobrepaso": r["odo"] - r["tope"], "lateral_real": lat, "dth_odo": r["dth"]}
        self.m_avance.append(m)
        self.sobrepaso_m = sum(x["sobrepaso"] for x in self.m_avance) / len(self.m_avance)
        err = real - r["odo"]
        self.decir("  odometria %.3f m | real %.3f m | error %+.1f cm (%+.1f %%) | siguio %.1f cm tras mandar parar" % (
            r["odo"], real, 100 * err, 100 * err / max(real, 1e-6), 100 * m["sobrepaso"]))
        return abs(err) <= self._tol_avance(real)

    def _plausible(self, real, odo, texto):
        """Una medicion que difiere > 25 % de la odometria casi siempre es un error al escribir (19.8 en
        vez de 198) o un choque. Se confirma antes de usarla para ajustar."""
        if odo > 0 and abs(real - odo) <= 0.25 * odo:
            return True
        r = self.preguntar("  OJO: %s difiere %.0f %% de la odometria. Esta bien escrito? [Enter] = usarla | "
                           "r = descartarla y repetir la prueba: " % (texto, 100 * abs(real - odo) / max(odo, 1e-6))).lower()
        return r != "r"

    def avance(self):
        if self._prueba_avance(2.0):
            self.decir("  Error aceptable (<= %.1f cm)." % (100 * self._tol_avance(2.0)))
            return self._avance_corto()
        self._ir("AJUSTAR_AVANCE")

    def ajustar_avance(self):
        radio, _ = ajustar_radio([m for m in self.m_avance])
        self.decir("AJUSTAR AVANCE: radio %.4f -> %.4f m (con %d medicion(es))." % (self.odom.radio, radio, len(self.m_avance)))
        r = self.preguntar("  [Enter] = aplicar y repetir 2 m | a = aceptar como esta y seguir: ").lower()
        if r == "a":
            return self._avance_corto()
        self.odom.radio = radio
        self._ir("AVANCE")

    def _avance_corto(self):
        quiere = self.con_un_metro
        if quiere is None:
            quiere = self.preguntar("  Medir tambien 1 m para estimar distancias cortas? (s/N): ").lower() == "s"
        if quiere:
            self._prueba_avance(1.0)
        radio, b = ajustar_radio(self.m_avance)
        self.odom.radio = radio
        self.error_fijo_m = b
        txt = "  Radio final %.4f m con %d mediciones" % (radio, len(self.m_avance))
        if b is not None:
            txt += "; error fijo por tramo %+.1f cm%s" % (100 * b, " (OJO: se suma en cada tramo corto)" if abs(b) > 0.02 else "")
        self.decir(txt + ".")
        self._ir("GIRO_DER")

    def _prueba_giro(self, sentido):
        lado = "DERECHA (+90 del diagrama, horario)" if sentido < 0 else "IZQUIERDA (-90 del diagrama, antihorario)"
        self.preguntar("\nGIRO 90 a la %s: alinea un borde del robot con una linea de cinta. [Enter] = girar " % lado)
        r = self.mov.girar(sentido * math.pi / 2, self.sobrepaso_rad)
        e = self._medir("  Cuanto giro de MAS (+) o de MENOS (-) respecto de 90: grados (ej. 3) o cm a %.0f cm del "
                        "centro (ej. 4cm): " % BRAZO_CM, parsear_error_giro)
        if abs(e) > 25 and self.preguntar("  OJO: %+.1f grados de error es mucho. Esta bien escrito? [Enter] = usarlo | "
                                          "r = descartarlo y repetir el giro: " % e).lower() == "r":
            return self._prueba_giro(sentido)
        real = math.radians(90.0 + e)
        l_usado = self.odom.l_der if sentido < 0 else self.odom.l_izq
        m = {"odo": abs(r["odo"]), "real": real, "q": abs(r["odo"]) * l_usado / self.odom.radio, "l": l_usado,
             "radio": self.odom.radio, "sobrepaso": abs(r["odo"]) - abs(r["tope"])}
        lista = self.m_der if sentido < 0 else self.m_izq
        lista.append(m)
        todos = self.m_der + self.m_izq
        self.sobrepaso_rad = sum(x["sobrepaso"] for x in todos) / len(todos)
        err = math.degrees(real - m["odo"])
        self.decir("  odometria %.1f | real %.1f | error %+.1f grados | siguio %.1f grados tras mandar parar" % (
            math.degrees(m["odo"]), math.degrees(real), err, math.degrees(m["sobrepaso"])))
        return abs(err) <= self.tol_g

    def giro_der(self):
        if self._prueba_giro(-1):
            self.decir("  Error aceptable (<= %.1f grados)." % self.tol_g)
            return self._ir("GIRO_IZQ")
        self._ir("AJUSTAR_GIRO_DER")

    def giro_izq(self):
        if self._prueba_giro(+1):
            self.decir("  Error aceptable (<= %.1f grados)." % self.tol_g)
            return self._ir("VALIDACION")
        self._ir("AJUSTAR_GIRO_IZQ")

    def _ajustar_giro(self, sentido):
        lista = self.m_der if sentido < 0 else self.m_izq
        nombre = "l_der" if sentido < 0 else "l_izq"
        l_nuevo = ajustar_l(lista, self.odom.radio)
        self.decir("AJUSTAR GIRO %s: L %.4f -> %.4f m (con %d medicion(es))." % (
            "DERECHA" if sentido < 0 else "IZQUIERDA", getattr(self.odom, nombre), l_nuevo, len(lista)))
        r = self.preguntar("  [Enter] = aplicar y repetir el giro | a = aceptar como esta y seguir: ").lower()
        siguiente = "GIRO_IZQ" if sentido < 0 else "VALIDACION"
        if r == "a":
            return self._ir(siguiente)
        setattr(self.odom, nombre, l_nuevo)
        self._ir("GIRO_DER" if sentido < 0 else "GIRO_IZQ")

    def ajustar_giro_der(self):
        self._ajustar_giro(-1)

    def ajustar_giro_izq(self):
        self._ajustar_giro(+1)

    def validacion_(self):
        self.preguntar("\nVALIDACION: 2 m, giro a la derecha y giro a la izquierda seguidos. Debe terminar 2 m "
                       "adelante y mirando como empezo.\n  Robot en la marca, alineado. [Enter] = empezar ")
        r = self.mov.recto(2.0, self.sobrepaso_m)
        g1 = self.mov.girar(-math.pi / 2, self.sobrepaso_rad)
        g2 = self.mov.girar(math.pi / 2, self.sobrepaso_rad)
        real = self._medir("  Distancia REAL desde la marca a lo largo de la linea, en cm: ", parsear_distancia)
        e = self._medir("  Rumbo final: cuanto quedo girado a la IZQUIERDA (+) o DERECHA (-) respecto del inicio, "
                        "grados o cm a %.0f cm: " % BRAZO_CM, parsear_error_giro)
        th_odo = math.degrees(r["dth"] + g1["odo"] + g2["odo"])
        err_d, err_g = real - r["odo"], e - th_odo
        ok = abs(err_d) <= 1.5 * self._tol_avance(2.0) and abs(err_g) <= 1.5 * self.tol_g
        self.validacion = {"odo_m": r["odo"], "real_m": real, "error_cm": 100 * err_d,
                           "rumbo_odo_grados": th_odo, "rumbo_real_grados": e, "error_grados": err_g, "ok": ok}
        self.decir("  avance: odometria %.3f m, real %.3f m (%+.1f cm) | rumbo: odometria %+.1f, real %+.1f (%+.1f grados) -> %s" % (
            r["odo"], real, 100 * err_d, th_odo, e, err_g, "CONSISTENTE" if ok else "NO CONSISTENTE"))
        self.intentos_validacion += 1
        if not ok:
            if self.intentos_validacion >= 3:
                r2 = ""
                while r2 not in ("c", "g"):                   # ya no se repite con Enter
                    r2 = self.preguntar("  3 validaciones sin consistencia: c = recalibrar desde el avance | g = guardar "
                                        "igual | q = salir sin guardar: ").lower()
            else:
                r2 = self.preguntar("  [Enter] = repetir la validacion | c = recalibrar desde el avance | g = guardar igual: ").lower()
            if r2 == "c":
                self.intentos_validacion = 0
                return self._ir("AVANCE")
            if r2 != "g":
                return self._ir("VALIDACION")
        self._ir("GUARDAR")

    def guardar(self):
        datos = O.cargar_calibraciones(self.ruta)
        laterales = [m["lateral_real"] / m["real"] for m in self.m_avance if m.get("lateral_real") is not None and m["real"] > 0]
        previo = datos["pisos"].get(self.piso, {})
        datos["pisos"][self.piso] = {
            "radio": round(self.odom.radio, 5), "l_der": round(self.odom.l_der, 5), "l_izq": round(self.odom.l_izq, 5),
            "sobrepaso_avance_m": round(self.sobrepaso_m, 4), "sobrepaso_giro_grados": round(math.degrees(self.sobrepaso_rad), 2),
            "error_fijo_tramo_m": None if self.error_fijo_m is None else round(self.error_fijo_m, 4),
            "desvio_lateral_cm_por_m": round(100 * sum(laterales) / len(laterales), 2) if laterales else previo.get("desvio_lateral_cm_por_m"),
            "validacion": self.validacion, "fecha": time.strftime("%Y-%m-%d %H:%M"),
            "base": self.base, "v_avance_m_s": getattr(self.mov, "v", None), "w_giro_rad_s": getattr(self.mov, "w", None),
            "mediciones": {"avance": self.m_avance, "giro_der": self.m_der, "giro_izq": self.m_izq}}
        datos["activo"] = self.piso
        ruta = Path(self.ruta or O.RUTA_CALIBRACION)
        if ruta.exists():
            ruta.with_suffix(".json.bak").write_text(ruta.read_text(encoding="utf-8"), encoding="utf-8")
        ruta.write_text(json.dumps(datos, indent=2), encoding="utf-8")
        p = datos["pisos"][self.piso]
        self.decir("\nGUARDADO en %s, piso '%s':\n  radio %.4f m | L derecha %.4f m | L izquierda %.4f m | "
                   "frena %.1f cm y %.1f grados tras mandar parar" % (
                       ruta.name, self.piso, p["radio"], p["l_der"], p["l_izq"], 100 * p["sobrepaso_avance_m"],
                       p["sobrepaso_giro_grados"]))
        self._ir("FIN")

    PASOS = {"INICIO": "inicio", "PREPARAR": "preparar", "AVANCE": "avance", "AJUSTAR_AVANCE": "ajustar_avance",
             "GIRO_DER": "giro_der", "AJUSTAR_GIRO_DER": "ajustar_giro_der", "GIRO_IZQ": "giro_izq",
             "AJUSTAR_GIRO_IZQ": "ajustar_giro_izq", "VALIDACION": "validacion_", "GUARDAR": "guardar"}

    def correr(self):
        """Recorre los estados. True si termino guardando; False si se salio (q, boton, atasco)."""
        try:
            while self.estado != "FIN":
                getattr(self, self.PASOS[self.estado])()
            return True
        except Salir as e:
            self.decir("\nSalida sin guardar: %s" % e)
            return False
