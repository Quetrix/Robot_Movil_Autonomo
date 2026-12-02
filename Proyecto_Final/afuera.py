"""Parte 2 de robot_total.py: AFUERA por odometria (diagrama "Comportamiento Afuera", 1 dic).

Recorrido fijo (siempre el mismo, obstaculos fijos):
    INICIO -> AVANZAR tramo 1 (3.5 m, cruza P1) -> GIRO 90 derecha -> VERIFICAR (P2)
           -> AVANZAR tramo 2 (6.3 m, cruza P2) -> GIRO 90 izquierda -> VERIFICAR (P3)
           -> AVANZAR tramo 3 (1.7 m, cruza P3) -> ADENTRO (entrada del laboratorio)

Como avanza cada tramo: es una RECTA en el marco de la odometria (un punto y un rumbo). El robot la
sigue sin desplazarse de lado (afuera el lateral no arranca: ESTADO.md 30 nov), apuntando a un punto
de la recta 0.6 m adelante. Cada --segmento (1 m) se detiene, MIRA quieto y corrige:
  - ve la PUERTA del tramo (prioridad): mueve la recta para que pase por el centro de la puerta y
    corrige el rumbo hacia la normal de la puerta (todas las puertas de afuera se cruzan de frente);
  - si no, ve UN CONO: por el lado en que esta sabe si es el izquierdo o el derecho y deduce el centro
    (media correccion, solo lateral);
  - si no ve nada, sigue por odometria.
  Lo que no cuadra con la recta (atras, a mas de --lateral-max de lado, otra orientacion) se descarta:
  asi no lo confunden los conos de la puerta siguiente que asoman detras.
Tras cada GIRO (por odometria, con el L calibrado de ese lado) VERIFICA quieto la puerta del tramo
siguiente; si no ve nada hace un BARRIDO visual quieto (+-30, +-55 grados) y vuelve al rumbo.
(Apagado el 1 dic, no servia: --barrido-ajuste 2 lo vuelve a prender; por defecto tras el giro 2 solo mira al frente y se
acomoda con la puerta, sin barrer: --sin-barrido-giro 2.) El BARRIDO DE AJUSTE (--barrido-ajuste 2):
SIEMPRE recorre todas las vistas (frente, +-30, +-55, frente) y corrige recta y rumbo con cada una.

Usa la calibracion del piso 'afuera' (robot_total.py calibrar): radio de rueda, L por lado, cuanto
sigue tras mandar parar (para detenerse antes) y el desvio lateral por metro que la odometria no ve
(se compensa: el robot cree estar corrido lo que se desvia de verdad). Sin calibracion usa config.py.

Rumbo con la puerta: solo con la puerta a 1-3 m (de mas cerca los conos quedan en los bordes del
cuadro y la orientacion medida es ruidosa; de mas lejos tambien). Lateral: a cualquier distancia.

--tras-puerta (opcional, por tramo): el tramo termina esa distancia DESPUES del centro de la puerta
que cruza, si la vio; si no, usa el largo fijo. Ancla las esquinas a las puertas en vez de a la
odometria (ej. "0.45,,0.6": gira 0.45 m pasando P1, tramo 2 por largo fijo, entra 0.6 m pasando P3).
El ancla no se aleja mas de --ancla-max del largo fijo (una puerta mal vista no lo manda lejos).
Obstaculos y puertas (1 dic, tarde): IR apagado (el sol lo satura). Tres capas, de la mas fina a la ultima:
  1. EN MARCHA la camara sigue viendo conos: con los dos conos de una puerta se centra en ella; con un
     cono a menos de --holgura de la trayectoria corre la recta para separarse (ajusta, no esquiva).
  2. REUBICAR: si la puerta del tramo ya se vio y el robot va a pasar fuera de ella (o ya paso de largo),
     para, RETROCEDE hasta tener la puerta a ~1.1 m, la vuelve a mirar y reintenta (max --reintentos).
  3. OBSTACULO: el TF-Luna al frente a menos de --paro-m para el robot. Un cono: retrocede y se separa;
     una pared cerca del final del tramo: da el tramo por terminado; si no se va, espera quieto.
ALINEAR (2 dic, 12:45; --alinear-giro -1 = tras el ultimo giro, "" = apagado): en vez de VERIFICAR frente a la
ultima puerta (P3), se alinea con ella como Adentro, con poco retroceso: mira; con un solo cono gira hacia donde
deberia estar el centro (la hipotesis que no exigiria ver el otro cono; empate: la del giro) y mira otra vez; si
aun no ve los dos conos retrocede hasta --d-ver (max --retro-alinear-max en total); con la puerta vista va al
punto --d-alinear delante del centro sobre su normal, gira a la normal, mira de cerca (max 2 pasadas) y cruza
por la recta de la puerta con holgura --holgura-alineado.
Signos: derecha = giro negativo en el marco robot.
"""
import math
import time

import config
import odometria as O
from cruzar_puertas import puertas_en
from odometria import a_global, a_local, envolver

ESTADOS = ("ESPERA", "INICIO", "AVANZAR", "MIRAR", "GIRO", "VERIFICAR", "BARRIDO", "AJUSTE", "ALINEAR", "REUBICAR",
           "OBSTACULO", "ADENTRO")


def ruta(tramos=(3.5, 6.3, 1.7), giros=(-90.0, 90.0), puertas=("P1", "P2", "P3"), ajuste=(), sin_barrido=(), alinear=()):
    """Lista de pasos: tramo, giro, verificar, tramo, ... La puerta de cada tramo es la que cruza.
    ajuste: numeros de giro (1, 2) tras los que se hace el BARRIDO DE AJUSTE en vez de solo verificar.
    sin_barrido: giros tras los que verificar NO barre: mira al frente y se acomoda con la puerta si la ve.
    alinear: giros tras los que, en vez de verificar, se ALINEA con la puerta antes de cruzarla (-1 = el ultimo)."""
    pasos = []
    alinear = {len(tramos) - 1 if g < 0 else g for g in alinear}
    for k, m in enumerate(tramos):
        if k > 0:
            pasos.append({"tipo": "giro", "grados": giros[k - 1], "ajuste": k in ajuste})
            pasos.append({"tipo": "verificar", "puerta": puertas[k], "ajuste": k in ajuste, "sin_barrido": k in sin_barrido,
                          "alinear": k in alinear})
        pasos.append({"tipo": "tramo", "m": m, "puerta": puertas[k], "n": k + 1})
    return pasos


def saturar(v, lim):
    return max(-lim, min(lim, v))


class Afuera:
    """paso() a 20 Hz deja self.cmd y lo manda. self.estado == "ADENTRO" al terminar."""
    verboso = True

    def __init__(self, loco, perc, vision, odom, reg, a, pasos=None):
        self.loco, self.perc, self.vision, self.odom, self.reg, self.a = loco, perc, vision, odom, reg, a
        self.pasos = pasos or ruta(a.tramos, a.giros, ajuste=getattr(a, "barrido_ajuste", ()),
                                      sin_barrido=getattr(a, "sin_barrido_giro", ()),
                                      alinear=getattr(a, "alinear_giro", ()) if vision is not None else ())
        self._al = None                      # ALINEAR (frente a la ultima puerta): estado interno
        self._alineado = False               # el tramo actual empezo alineado con su puerta
        self._tramo_alinear = False          # el tramo actual es de una puerta que se alinea (re-alinear en vez de REUBICAR)
        self._ancla_libre = False
        self.estado, self.t_estado = "ESPERA", time.monotonic()
        self.cmd = (0.0, 0.0, 0.0)
        self.i = -1                          # paso actual
        self.S = self.Q = (0.0, 0.0)         # inicio del tramo y un punto de la recta (odom)
        self.psi = 0.0                       # rumbo de la recta (odom)
        self.seg_fin = 0.0                   # avance (desde S) donde termina el segmento actual
        self.psi_obj = 0.0
        self.sub, self.t_sub, self.obs = "", 0.0, []
        self.vistas, self.i_vista = [], 0
        self.correcciones = []
        self.nota = ""
        self.atasco = (0.0, 0.0)
        self._volviendo = False
        self._inicio_mirando = False
        self._q_verificado = None
        self._ancla_pendiente = None
        self._t_vis = 0.0
        self._armado_antes = False
        self.puerta_mem = None               # centro (odom) de la puerta del tramo, si se vio
        self._puerta_ok = False              # el robot ya cruzo esa puerta dentro de la holgura
        self.reintentos = 0                  # retrocesos por puerta fallada en este tramo
        self.obst_n = 0                      # paros por obstaculo en este tramo
        self.ajustado = 0.0                  # lo que la recta se corrio en marcha en este tramo, m (valor absoluto)
        self._tf_n = 0
        self._par = None
        self._ajustadas = 0
        self._t_marcha = 0.0
        self._t_ajuste = 0.0
        self._p0 = (0.0, 0.0)
        self._retro_m = 0.0
        cal = O.cargar_calibracion(a.piso) or {}
        v_cal = cal.get("v_avance_m_s")
        if getattr(self.a, "vel", None) is None:           # sin --vel: la velocidad con que se calibro el piso
            self.a.vel = float(v_cal) if v_cal else config.V_CRUCERO_AFUERA
        elif v_cal and abs(self.a.vel - v_cal) > 0.01:
            self.reg.evento("AFUERA OJO: vel %.2f m/s distinta de la calibrada (%.2f): el sobrepaso puede variar" % (self.a.vel, v_cal))
            print("OJO: --vel %.2f m/s no es la velocidad con que se calibro (%.2f). Recalibrar: robot_total.py calibrar --vel %.2f" % (
                self.a.vel, v_cal, self.a.vel))
        self.sobrepaso_m = cal.get("sobrepaso_avance_m", 0.02)
        self.sobrepaso_rad = math.radians(cal.get("sobrepaso_giro_grados", 8.0))
        self.desvio_m_por_m = (cal.get("desvio_lateral_cm_por_m") or 0.0) / 100.0 if not getattr(a, "sin_desvio", False) else 0.0
        self.largo = None                    # largo del tramo actual (fijo o anclado a la puerta)

    # ------------------------------------------------------------ utilidades
    def cambiar(self, estado, motivo=""):
        if estado != self.estado:
            self.reg.evento("AFUERA %s -> %s %s" % (self.estado, estado, motivo))
            if self.verboso:
                print("[%s -> %s] %s" % (self.estado, estado, motivo), flush=True)
            self.estado, self.t_estado = estado, time.monotonic()
            self.nota = ""

    def paso_actual(self):
        return self.pasos[self.i] if 0 <= self.i < len(self.pasos) else None

    def _dir(self):
        return math.cos(self.psi), math.sin(self.psi)

    def avance(self, p):
        """Avance a lo largo del tramo desde su inicio S."""
        c, s = self._dir()
        return c * (p[0] - self.S[0]) + s * (p[1] - self.S[1])

    def lateral(self, p):
        """Distancia de lado a la recta (+ izquierda)."""
        c, s = self._dir()
        return -s * (p[0] - self.Q[0]) + c * (p[1] - self.Q[1])

    def lateral_robot(self, pose):
        """Lateral del robot con el desvio calibrado: si en el piso se va d m de lado por metro sin
        que la odometria lo note, de verdad esta d * avance mas alla de lo que dice la odometria."""
        return self.lateral(pose) + self.desvio_m_por_m * max(0.0, self.avance(pose))

    def _tramo(self):
        p = self.paso_actual()
        return p if p and p["tipo"] == "tramo" else None

    # ------------------------------------------------------------ secuencia
    def _siguiente(self, pose, motivo=""):
        self.i += 1
        p = self.paso_actual()
        if p is None:
            self.cmd = (0.0, 0.0, 0.0)
            return self.cambiar("ADENTRO", "recorrido afuera completo; %d correcciones visuales" % len(self.correcciones))
        if p["tipo"] == "tramo":
            self.S = pose[:2]
            self.Q = self._q_inicial(pose)
            self.largo = p["m"]
            self.seg_fin = min(self.a.segmento, self.largo)
            self.atasco = (time.monotonic(), self.odom.recorrido)
            self.puerta_mem, self._puerta_ok, self.reintentos, self.obst_n, self.ajustado, self._par = None, False, 0, 0, 0.0, None
            self._alineado = False
            self._tramo_alinear = bool(self.i > 0 and self.pasos[self.i - 1].get("alinear"))
            if self._ancla_pendiente is not None:
                centro, self._ancla_pendiente = self._ancla_pendiente, None
                self.puerta_mem = centro
                self._anclar(centro, "puerta")
            return self.cambiar("AVANZAR", "tramo %d: %.2f m (cruza %s) %s" % (p["n"], p["m"], p["puerta"], motivo))
        if p["tipo"] == "giro":
            self.psi_obj = envolver(self.psi + math.radians(p["grados"]))
            k = sum(1 for q in self.pasos[:self.i] if q["tipo"] == "giro")       # 0 = primer giro
            aj = self.a.ajuste_giros[k] if k < len(self.a.ajuste_giros) and self.a.ajuste_giros[k] else 0.0
            self._ajuste_giro = math.radians(aj)
            return self.cambiar("GIRO", "%s %.0f%s" % ("derecha" if p["grados"] < 0 else "izquierda", abs(p["grados"]),
                                                       (" (las ruedas giran %+.0f: el piso lo pasa de largo)" % aj) if aj else ""))
        self.Q = pose[:2]                                  # la recta del tramo siguiente empieza aqui
        self._volviendo = False
        if p.get("ajuste") and self.a.vistas_ajuste:       # barrido de ajuste: mira todas las vistas y corrige con cada una
            self._ajustadas = 0
            self._mirar_desde(pose, [0.0] + list(self.a.vistas_ajuste) + [0.0])
            return self.cambiar("AJUSTE", "barrido de ajuste buscando %s (%d vistas)" % (p["puerta"], len(self.vistas)))
        if p.get("alinear"):                               # ultima puerta: alinearse con ella antes de cruzar
            return self._a_alinear(pose, "me alineo con %s antes de cruzarla" % p["puerta"])
        self._sin_barrido = bool(p.get("sin_barrido"))
        self._mirar_desde(pose, [0.0])
        return self.cambiar("VERIFICAR", "busco %s" % p["puerta"])

    def _q_inicial(self, pose):
        """Punto de la recta del tramo nuevo: el centro de la puerta si se vio al verificar, si no, aqui."""
        q = self._q_verificado
        self._q_verificado = None
        return q or pose[:2]

    def _puerta_objetivo(self):
        """Puerta que se busca ahora: la del tramo actual, o la del tramo siguiente al verificar."""
        for p in self.pasos[max(self.i, 0):]:
            if p["tipo"] in ("tramo", "verificar"):
                return p["puerta"]
        return None

    # ------------------------------------------------------------ vision
    def _observar(self, pose):
        """Agrega a self.obs lo que hay en el cuadro nuevo: puertas y conos en odom que cuadran con la recta."""
        if self.vision is None:
            return
        r = self.vision.resultado
        if r["t"] <= max(self._t_vis, self.t_sub):
            return
        self._t_vis = r["t"]
        conos = [k for k in r["conos"] if "xr" in k]
        puertas = []
        for p in puertas_en(conos, config.CONO_SEPARACION_M, config.CONO_SEPARACION_TOL_M):
            if p["dist"] > self.a.alcance:
                continue
            d = a_global(pose, p["c"])
            u = envolver(pose[2] + p["rumbo"])
            ok, por = self._cuadra(pose, d)
            delta = envolver(u - self.psi)
            if abs(delta) > math.pi / 2:                   # la normal sirve en los dos sentidos
                delta = envolver(delta + math.pi)
            if ok and abs(delta) <= math.radians(self.a.rumbo_max):
                puertas.append({"c": d, "delta": delta, "dist": p["dist"]})
            elif not ok:
                self.nota = "puerta descartada (%s)" % por
        sueltos = []
        for k in conos:
            if k["dist"] > self.a.alcance:
                continue
            c = a_global(pose, (k["xr"], k["yr"]))
            if self._cuadra(pose, c)[0]:
                sueltos.append({"c": c, "dist": k["dist"]})
        self.obs.append({"puertas": puertas, "conos": sueltos})

    def _cuadra(self, pose, p):
        """Una puerta o cono sirve si esta adelante del robot sobre la recta y cerca de ella."""
        if self._puerta_ok and self._tramo() is not None:
            # ya cruzo la puerta del tramo: lo que ve adelante es de la puerta siguiente (2 dic 112126: los conos
            # de P3, al costado del final del tramo 2, corrieron la recta 0.20 m hacia la pared de P3)
            return False, "ya cruce la puerta del tramo"
        c, s = self._dir()
        adelante = c * (p[0] - pose[0]) + s * (p[1] - pose[1])
        if adelante < 0.25:
            return False, "atras"
        if abs(self.lateral(p)) > self.a.lateral_max:
            return False, "a %.2f m de lado" % self.lateral(p)
        return True, ""

    def _corregir(self, pose):
        """Con lo observado en esta mirada: corrige la recta (y el rumbo con una puerta). True si corrigio."""
        frames = [o for o in self.obs if o["puertas"]]
        if len(frames) >= self.a.confirmar:
            ps = [o["puertas"][0] for o in frames]
            ref = ps[-1]["c"]
            ps = [p for p in ps if math.dist(p["c"], ref) < 0.3]
            if len(ps) >= self.a.confirmar:
                n = len(ps)
                cen = (sum(p["c"][0] for p in ps) / n, sum(p["c"][1] for p in ps) / n)
                delta = sum(p["delta"] for p in ps) / n
                dist = sum(p["dist"] for p in ps) / n
                return self._aplicar(pose, cen, delta, dist, "puerta")
        conos = [k for o in self.obs for k in o["conos"]]
        if len(conos) >= self.a.confirmar:
            ref = conos[-1]["c"]
            cerca = [k for k in conos if math.dist(k["c"], ref) < 0.3]
            if len(cerca) >= self.a.confirmar:
                n = len(cerca)
                cen = (sum(k["c"][0] for k in cerca) / n, sum(k["c"][1] for k in cerca) / n)
                lat = self.lateral(cen)
                if abs(lat) < 0.08:                        # cono justo enfrente: no se sabe de que lado es
                    self.reg.evento("AFUERA cono enfrente (lateral %+.2f): no se sabe si es el izquierdo o el derecho" % lat)
                    return False
                medio = config.CONO_SEPARACION_M / 2
                centro_lat = lat - medio if lat > 0 else lat + medio
                c, s = self._dir()
                centro = (cen[0] + s * (lat - centro_lat), cen[1] - c * (lat - centro_lat))
                return self._aplicar(pose, centro, None, cerca[0]["dist"], "cono %s" % ("izquierdo" if lat > 0 else "derecho"))
        return False

    def _aplicar(self, pose, centro, delta, dist, que, peso=None):
        lat = saturar(self.lateral(centro), self.a.lateral_max)
        if peso is None:
            peso = (1.0 if dist < 2.5 else 0.6) if que == "puerta" else 0.5
        c, s = self._dir()
        self.Q = (self.Q[0] - s * peso * lat, self.Q[1] + c * peso * lat)
        d_rumbo = 0.0
        tope = 25 if self.reintentos > 0 else 12              # tras retroceder el rumbo puede estar mas torcido
        if delta is not None and (not 1.0 <= dist <= 3.0 or abs(delta) > math.radians(tope)):
            delta = None                                   # de muy cerca o muy lejos la normal es ruidosa
        if delta is not None:                              # dos conos con 4 % de error: varios grados de ruido
            d_rumbo = (0.3 if dist < 2.0 else 0.15) * delta
            self.psi = envolver(self.psi + d_rumbo)
            # tras girar la recta, que siga pasando por el centro corregido
            c2, s2 = self._dir()
            a = c2 * (centro[0] - self.Q[0]) + s2 * (centro[1] - self.Q[1])
            punto = (centro[0] - a * c2, centro[1] - a * s2)
            self.Q = (self.Q[0] + peso * (punto[0] - self.Q[0]), self.Q[1] + peso * (punto[1] - self.Q[1]))
        self.correcciones.append({"que": que, "lateral": lat, "rumbo": d_rumbo, "dist": dist, "paso": self.i})
        if que == "puerta" and self._tramo() is not None:
            self.puerta_mem = centro
        self._anclar(centro, que)
        texto = "%s a %.2f m: recta %+.2f m de lado%s" % (que, dist, peso * lat,
                                                          (", rumbo %+.1f grados" % math.degrees(d_rumbo)) if delta is not None else "")
        self.reg.evento("AFUERA correccion: " + texto)
        if self.verboso:
            print("  correccion: " + texto, flush=True)
        return True

    def _anclar(self, centro, que):
        """--tras-puerta: el tramo termina esa distancia despues del centro de la puerta vista."""
        t = self._tramo()
        if t is None and que == "puerta":                  # verificando tras un giro: es del tramo que viene
            self._ancla_pendiente = centro
            return
        tras = self.a.tras_puerta[t["n"] - 1] if t and t["n"] - 1 < len(self.a.tras_puerta) else None
        if tras is None or que != "puerta":
            return
        nuevo = self.avance(centro) + tras
        if not self._ancla_libre:                          # recien alineado con la puerta: el ancla es confiable
            nuevo = max(t["m"] - self.a.ancla_max, min(t["m"] + self.a.ancla_max, nuevo))
        self._ancla_libre = False
        if abs(nuevo - self.largo) > 0.01:
            self.reg.evento("AFUERA tramo %d anclado a %s: %.2f m (fijo %.2f)" % (t["n"], t["puerta"], nuevo, t["m"]))
            if self.verboso:
                print("  tramo %d anclado a la puerta: termina a %.2f m (largo fijo %.2f)" % (t["n"], nuevo, t["m"]), flush=True)
        self.largo = nuevo
        self.seg_fin = min(self.seg_fin, self.largo)

    # ------------------------------------------------------------ mirar quieto (MIRAR, VERIFICAR, BARRIDO)
    def _mirar_desde(self, pose, vistas_grados):
        self.vistas = [envolver(self.psi + math.radians(g)) for g in vistas_grados]
        self.i_vista = 0
        self.sub, self.t_sub, self.obs = "girar", time.monotonic(), []

    def _mirar(self, ahora, pose):
        """Gira a la vista, se asienta y mira. Devuelve 'listo' (vio algo y corrigio), 'nada' (termino
        las vistas sin ver) o None (sigue)."""
        objetivo = self.vistas[self.i_vista]
        if self.sub == "girar":
            err = envolver(objetivo - pose[2])
            if abs(err) > max(math.radians(6), self.sobrepaso_rad) and ahora - self.t_sub < 3.0:
                self.cmd = (0.0, 0.0, math.copysign(self.a.w, err))
                self.nota = "girando a la vista %+.0f" % math.degrees(envolver(objetivo - self.psi))
                return None
            self.sub, self.t_sub = "asentar", ahora
        if self.sub == "asentar":
            if ahora - self.t_sub < self.a.asentar_s:
                return None
            self.sub, self.t_sub, self.obs = "mirar", ahora, []
        self._observar(pose)
        self.nota = "mirando %s (%d cuadros)" % (self._puerta_objetivo(), len(self.obs))
        if ahora - self.t_sub < self.a.mirar_s:            # siempre el tiempo completo: mas cuadros, mejor promedio
            return None
        if self._corregir(pose):
            return "listo"
        self.i_vista += 1
        if self.i_vista < len(self.vistas):
            self.sub, self.t_sub, self.obs = "girar", ahora, []
            return None
        return "nada"

    # ------------------------------------------------------------ un paso (20 Hz)
    def paso(self):
        ahora = time.monotonic()
        armado = self.loco.armado
        pose = self.odom.pose_odom()
        if armado and not self._armado_antes and self.estado == "ESPERA":
            self.cambiar("INICIO", "(armado)")
        if not armado and self._armado_antes and self.estado != "ADENTRO":
            self.cambiar("ESPERA", "(paro)")
        self._armado_antes = armado
        self.perc.keepalive()
        self.cmd = (0.0, 0.0, 0.0)
        if armado:
            f = {"INICIO": self._inicio, "AVANZAR": self._avanzar, "MIRAR": self._estado_mirar, "GIRO": self._giro,
                 "VERIFICAR": self._verificar, "BARRIDO": self._barrido, "AJUSTE": self._ajuste, "REUBICAR": self._reubicar,
                 "ALINEAR": self._alinear_estado,
                 "OBSTACULO": self._obstaculo}.get(self.estado)
            if f:
                f(ahora, pose)
        self.cmd = presupuesto(*self.cmd)
        if armado:
            self.loco.velocidad(*self.cmd)
        return self.cmd

    def _inicio(self, ahora, pose):
        """Recta del tramo 1 desde donde esta, con su rumbo; mira una vez antes de arrancar."""
        self.psi, self.S, self.Q, self.i = pose[2], pose[:2], pose[:2], 0
        self.largo = self.pasos[0]["m"]
        self.seg_fin = min(self.a.segmento, self.largo)
        self._mirar_desde(pose, [0.0])
        self._inicio_mirando = True
        return self.cambiar("MIRAR", "mirada inicial (%s)" % self.pasos[0]["puerta"])

    def _avanzar(self, ahora, pose):
        t = self._tramo()
        a = self.avance(pose)
        if a >= self.seg_fin - self.sobrepaso_m:
            if self.seg_fin >= self.largo - 1e-6:
                return self._siguiente(pose, "")
            self._mirar_desde(pose, [0.0])
            return self.cambiar("MIRAR", "%.1f / %.1f m" % (a, self.largo))
        if not self.a.sin_obstaculos:
            if self._vigilar_tf(pose):
                return
            if self._vigilar_puerta(ahora, pose, a):
                return
            self._ver_en_marcha(ahora, pose)
        c, s = self._dir()
        lat = self.lateral_robot(pose)
        objetivo = (pose[0] + c * self.a.adelanto - s * (-lat), pose[1] + s * self.a.adelanto + c * (-lat))
        rumbo = math.atan2(objetivo[1] - pose[1], objetivo[0] - pose[0])
        err = envolver(rumbo - pose[2])
        if abs(err) > math.radians(35):                    # muy torcido: primero gira en el sitio
            self.cmd = (0.0, 0.0, math.copysign(self.a.w, err))
        else:                                              # velocidad constante: el sobrepaso se calibro asi
            self.cmd = (self.a.vel, 0.0, saturar(config.K_RUMBO * err, config.W_MAX))
        self.nota = "tramo %d: %.2f / %.2f m, de lado %+.2f m" % (t["n"], a, self.largo, lat)
        # atasco (el hueco del piso, una rueda que no arranca): mas velocidad un momento
        t0, d0 = self.atasco
        if self.odom.recorrido - d0 > 0.03:
            self.atasco = (ahora, self.odom.recorrido)
        elif ahora - t0 > self.a.atasco_s:
            self.reg.evento("AFUERA sin avanzar %.0f s en el tramo %d: empujon" % (self.a.atasco_s, t["n"]))
            self.cmd = (min(0.38, 1.5 * self.a.vel), 0.0, self.cmd[2])
            if ahora - t0 > self.a.atasco_s + 1.5:
                self.atasco = (ahora, self.odom.recorrido)

    # ------------------------------------------------------------ obstaculos y puertas en marcha
    def _desplazar(self, delta, que):
        """Corre la recta para que pase por donde esta el robot (con el desvio calibrado) mas delta a la
        izquierda. Es un objetivo absoluto: repetirlo con el mismo cuadro no acumula."""
        pose = self.odom.pose_odom()
        c, s = self._dir()
        d = self.lateral_robot(pose) + delta
        self.Q = (self.Q[0] - s * d, self.Q[1] + c * d)
        self.ajustado += abs(d)

    def _ver_en_marcha(self, ahora, pose):
        """La camara sigue mirando mientras avanza. Dos conos de una puerta delante -> se centra entre ellos;
        un cono a menos de --holgura de la trayectoria -> la recta se corre para separarse."""
        if self.vision is None:
            return
        r = self.vision.resultado
        if r["t"] <= self._t_marcha or ahora - r["t"] > 0.5:
            return
        self._t_marcha = r["t"]
        if self._puerta_ok:                                 # ya cruzo: los conos de adelante son de la puerta siguiente
            return
        if ahora - self._t_ajuste < 0.4 or self.ajustado > self.a.ajuste_max:
            return
        cono = [k for k in r["conos"] if "xr" in k and 0.15 < k["xr"] < self.a.vista_marcha]
        izq = [k for k in cono if k["yr"] > 0]
        der = [k for k in cono if k["yr"] <= 0]
        delta, que = None, ""
        if izq and der:
            i, d = min(izq, key=lambda k: k["dist"]), min(der, key=lambda k: k["dist"])
            sep = i["yr"] - d["yr"]
            if abs(sep - config.CONO_SEPARACION_M) <= config.CONO_SEPARACION_TOL_M and abs(i["xr"] - d["xr"]) < 0.5:
                medio = (i["yr"] + d["yr"]) / 2
                self._par = (ahora, medio, min(i["xr"], d["xr"]))
                if abs(medio) > 0.05 and min(i["xr"], d["xr"]) > 0.5:     # mas cerca los conos se cortan en el cuadro
                    centro = a_global(pose, ((i["xr"] + d["xr"]) / 2, medio))
                    if abs(self.lateral(centro)) > 0.05:
                        self._t_ajuste = ahora
                        self._aplicar(pose, centro, None, (i["dist"] + d["dist"]) / 2, "puerta", peso=0.7)
                    return
        if delta is None:                                   # un cono que roza la trayectoria
            amenazas = [(k["yr"], k) for k in cono if abs(k["yr"]) < self.a.holgura and not self._es_de_la_puerta(pose, k)]
            if amenazas:
                yr, k = min(amenazas, key=lambda t: t[1]["dist"])
                delta = -(self.a.holgura - abs(yr)) * (1 if yr > 0 else -1)
                que = "cono a %.2f m de la trayectoria (%.2f al frente)" % (yr, k["xr"])
        if delta is None:
            return
        delta = saturar(delta, 0.2)
        self._t_ajuste = ahora
        self._desplazar(delta, que)
        self.reg.evento("AFUERA ajuste en marcha: %s, recta %+.2f m" % (que, delta))
        if self.verboso:
            print("  ajuste: %s, recta %+.2f m" % (que, delta), flush=True)

    def _es_de_la_puerta(self, pose, k):
        """El cono (marco robot) cae donde deberia estar uno de los dos de la puerta del tramo: no es un obstaculo
        sino parte del paso (ahi manda la puerta, no alejarse del cono)."""
        if self.puerta_mem is None:
            return False
        c, s = self._dir()
        medio = config.CONO_SEPARACION_M / 2
        pos = a_global(pose, (k["xr"], k["yr"]))
        return any(math.dist(pos, (self.puerta_mem[0] + sg * medio * -s, self.puerta_mem[1] + sg * medio * c)) < 0.3 for sg in (1, -1))

    def _vigilar_puerta(self, ahora, pose, a):
        """Si la puerta del tramo se vio y el robot va a pasar fuera de ella, o ya paso de largo: REUBICAR.
        Cerca de la puerta manda la camara (los dos conos a la vista dan el descentrado de verdad); la
        odometria sola solo decide cuando ya paso la puerta y quedo claramente fuera."""
        if self.puerta_mem is None or self._puerta_ok:
            return False
        falta = self.avance(self.puerta_mem) - a
        if falta <= 0.0 and self.reintentos >= self.a.reintentos:
            self._al_cruzar("tras %d reintentos" % self.reintentos)
            return False
        des_odo = self.lateral_robot(pose) - self.lateral(self.puerta_mem)
        par = self._par if self._par and ahora - self._par[0] < 0.6 else None
        des, fuente = (-par[1], "camara") if par else (des_odo, "odometria")
        holgura = self.a.holgura_alineado if self._alineado else self.a.holgura_puerta
        if falta <= 0.0 and abs(des) <= holgura:
            self.reg.evento("AFUERA puerta del tramo cruzada, %+.2f m del centro (%s)" % (des, fuente))
            self._al_cruzar("")
            return False
        cerca = par is not None and par[2] < self.a.puerta_cerca + 0.5
        paso = falta < -0.1 and abs(des_odo) > holgura + 0.1
        if not ((cerca and abs(des) > holgura) or paso):
            return False
        if self.reintentos >= self.a.reintentos:
            return False
        self.reintentos += 1
        if self._tramo_alinear and falta > 0.0:            # puerta que se alinea: otra vez ALINEAR (retrocede poco)
            self._par = None
            self.reg.evento("AFUERA puerta %s: %.2f m de lado (%s), a %.2f m de ella: me alineo otra vez (intento %d)" % (
                self._tramo()["puerta"], des, fuente, falta, self.reintentos))
            self._a_alinear(pose, "fuera de la puerta %+.2f m: me alineo otra vez" % des)
            return True
        self._p0 = pose[:2]
        self._retro_m = min(max(0.4, 1.1 - falta), 1.3, max(0.0, a + 0.3))
        self._par = None
        self.reg.evento("AFUERA puerta %s: %.2f m de lado (%s), a %.2f m de ella: retrocedo %.2f m (intento %d)" % (
            self._tramo()["puerta"], des, fuente, falta, self._retro_m, self.reintentos))
        self.cambiar("REUBICAR", "fuera de la puerta %+.2f m: retrocedo %.2f m" % (des, self._retro_m))
        return True

    def _al_cruzar(self, motivo):
        """Puerta del tramo cruzada: ya no se corrige con conos (son de la puerta siguiente) y, si se pidio
        con --lado-tras-puerta, la recta se corre de lado para llegar al giro con espacio frente a la puerta
        siguiente (P3 queda a ~0.5 m de la recta de P2: tras el giro no habia lugar para centrarse)."""
        self._puerta_ok = True
        t = self._tramo()
        lado = self.a.lado_tras_puerta[t["n"] - 1] if t and t["n"] - 1 < len(self.a.lado_tras_puerta) else None
        if lado:
            self._desplazar(lado, "tras la puerta")
            self.reg.evento("AFUERA tras %s: recta %+.2f m de lado (%s)%s" % (
                t["puerta"], lado, "izquierda" if lado > 0 else "derecha", (" " + motivo) if motivo else ""))

    def _reubicar(self, ahora, pose):
        """Marcha atras en linea recta, la recta ya pasa por la puerta; luego mira otra vez y reintenta."""
        hecho = math.dist(pose[:2], self._p0)
        if hecho < self._retro_m - self.sobrepaso_m and ahora - self.t_estado < 8.0:
            self.cmd = (-max(0.2, config.V_RUEDA_MIN + 0.05), 0.0, 0.0)
            self.nota = "retrocede %.2f / %.2f m" % (hecho, self._retro_m)
            return
        self.seg_fin = max(0.0, self.avance(pose))
        self._inicio_mirando = False
        self._mirar_desde(pose, [0.0])
        self._puerta_ok = False
        self.cambiar("MIRAR", "reubicado: miro la puerta otra vez")

    def _vigilar_tf(self, pose):
        """TF-Luna al frente: algo a menos de --paro-m. True si paso a OBSTACULO."""
        tf = self.perc.tf_frontal() if hasattr(self.perc, "tf_frontal") else None
        # recien arrancado no cuenta (1 dic 17:33: 0.27 m justo al arrancar el tramo 2, retrocedio y el rumbo quedo
        # en -104): al acelerar el robot cabecea y el TF puede ver el piso. Afuera no hay obstaculos (30 nov).
        if getattr(self, "_tf_ref", None) != self.t_estado:     # primer paso del AVANZAR: estaba libre al arrancar?
            self._tf_ref = self.t_estado
            self._tf_libre0 = tf is None or tf > self.a.paro_m + 0.3
        if self._tf_libre0 and time.monotonic() - self.t_estado < self.a.tf_gracia:   # (si arranca con algo cerca, no hay gracia)
            self._tf_n = 0
            return False
        self._tf_n = self._tf_n + 1 if (tf is not None and tf < self.a.paro_m) else 0
        if self._tf_n < self.a.tf_n:
            return False
        self._tf_n = 0
        self.obst_n += 1
        self.sub, self.t_sub = "parar", time.monotonic()
        self.reg.evento("AFUERA TF-Luna %.2f m al frente: paro (tramo %d, vez %d)" % (tf, self._tramo()["n"], self.obst_n))
        self.cambiar("OBSTACULO", "TF-Luna a %.2f m" % tf)
        return True

    def _obstaculo(self, ahora, pose):
        """Para; si no se va: cono -> retrocede y se separa; pared al final del tramo -> da el tramo por
        terminado; si no -> espera quieto (nunca avanza contra algo a menos de --paro-m)."""
        tf = self.perc.tf_frontal() if hasattr(self.perc, "tf_frontal") else None
        libre = tf is None or tf >= self.a.paro_m + 0.08
        a = self.avance(pose)
        if self.sub == "parar":
            if ahora - self.t_sub < 0.5:
                return
            if libre:
                self.atasco = (ahora, self.odom.recorrido)
                return self.cambiar("AVANZAR", "TF-Luna libre otra vez")
            falta_tramo = self.largo - a
            if falta_tramo < self.a.pared_cerca and self._obstaculo_lado(pose) is None:
                self.seg_fin = self.largo
                self.reg.evento("AFUERA pared al frente a %.2f m, faltaban %.2f m: tramo terminado" % (tf, falta_tramo))
                return self._siguiente(pose, "(pared al frente)")
            lado = self._obstaculo_lado(pose)
            self._p0 = pose[:2]
            self._retro_m = 0.35
            self.sub, self.t_sub = "retro", ahora
            if lado is None:                                # nada visto: hacia el centro de la puerta, o a la derecha
                lado = (1 if self.lateral(self.puerta_mem) > 0 else -1) if self.puerta_mem else -1
            self._lado_obst = lado
            self.reg.evento("AFUERA obstaculo a %.2f m: retrocedo y me corro %s" % (tf, "a la izquierda" if lado > 0 else "a la derecha"))
        if self.sub == "retro":
            if math.dist(pose[:2], self._p0) < self._retro_m - self.sobrepaso_m and ahora - self.t_sub < 4.0:
                self.cmd = (-max(0.2, config.V_RUEDA_MIN + 0.05), 0.0, 0.0)
                return
            self._desplazar(self._lado_obst * self.a.separar, "obstaculo")
            self.atasco = (ahora, self.odom.recorrido)
            if self.obst_n > self.a.reintentos + 1 and not libre:
                self.sub, self.t_sub = "parar", ahora        # sigue ahi: espera quieto
                self.nota = "obstaculo persistente: espero"
                return
            return self.cambiar("AVANZAR", "separado %.2f m hacia %s" % (self.a.separar, "la izquierda" if self._lado_obst > 0 else "la derecha"))

    def _obstaculo_lado(self, pose):
        """+1 si hay que correrse a la izquierda, -1 a la derecha, None si la camara no ve un cono adelante."""
        if self.vision is None:
            return None
        cono = [k for k in self.vision.resultado["conos"] if "xr" in k and 0.1 < k["xr"] < 1.0 and abs(k["yr"]) < 0.4]
        if not cono:
            return None
        k = min(cono, key=lambda k: k["dist"])
        return -1 if k["yr"] > 0 else 1

    def _estado_mirar(self, ahora, pose):
        r = self._mirar(ahora, pose)
        if r is None:
            return
        if not self._inicio_mirando:
            self.seg_fin = min(self.seg_fin + self.a.segmento, self.largo)
        self._inicio_mirando = False
        self.atasco = (ahora, self.odom.recorrido)
        self.cambiar("AVANZAR", "%s; sigo hasta %.1f m" % ("corregido" if r == "listo" else "sin referencia, por odometria",
                                                            self.seg_fin))

    def _giro(self, ahora, pose):
        aj = getattr(self, "_ajuste_giro", 0.0)
        err = envolver(self.psi_obj + aj - pose[2])
        if abs(err) <= self.sobrepaso_rad or ahora - self.t_estado > 5.0:
            self.psi = self.psi_obj                        # la recta nueva sigue el rumbo planeado
            if aj and hasattr(self.odom, "_lock"):
                # --ajuste-giros: las ruedas giraron de menos a proposito porque en ese piso el robot gira de mas;
                # la odometria pasa a creer que quedo en el rumbo planeado (si no, la recta lo volveria a torcer)
                with self.odom._lock:
                    x, y, th = self.odom.pose
                    self.odom.pose = (x, y, envolver(th - aj))
                self.reg.evento("AFUERA giro con ajuste %+.0f grados: rumbo de odometria corregido" % math.degrees(aj))
            self._ajuste_giro = 0.0
            return self._siguiente(self.odom.pose_odom() if aj else pose, "")
        self.cmd = (0.0, 0.0, math.copysign(self.a.w, err))
        self.nota = "faltan %+.0f grados" % math.degrees(err)

    def _verificar(self, ahora, pose):
        r = self._mirar(ahora, pose)
        if r is None:
            return
        if self._volviendo:                                # volvio al rumbo tras un barrido con referencia
            self._volviendo = False
            self._q_verificado = self.Q
            return self._siguiente(pose, "(referencia del barrido)")
        if r == "listo":
            self._q_verificado = self.Q
            return self._siguiente(pose, "(referencia confirmada)")
        if self.a.sin_barrido or getattr(self, "_sin_barrido", False):
            return self._siguiente(pose, "(sin referencia: por odometria)")
        self._mirar_desde(pose, list(self.a.barrido) + [0.0])
        self.cambiar("BARRIDO", "no veo %s al frente" % self._puerta_objetivo())

    def _ajuste(self, ahora, pose):
        """BARRIDO DE AJUSTE tras el giro: recorre TODAS las vistas (al frente, +-30, +-55 y de nuevo al frente
        con el rumbo ya corregido), quieto en cada una, y con cada puerta o cono que ve corrige la recta y el
        rumbo antes de seguir recto."""
        if self.i_vista == len(self.vistas) - 1 and self.sub == "girar":
            self.vistas[-1] = self.psi                     # la ultima vista es el rumbo corregido de la recta
        r = self._mirar(ahora, pose)
        if r is None:
            return
        if r == "listo":
            self._ajustadas += 1
            self.i_vista += 1
            if self.i_vista < len(self.vistas):
                self.sub, self.t_sub, self.obs = "girar", ahora, []
                return
        self._q_verificado = self.Q if self._ajustadas else None
        self.reg.evento("AFUERA barrido de ajuste: %d correcciones, rumbo de la recta %+.1f grados" % (
            self._ajustadas, math.degrees(self.psi)))
        return self._siguiente(pose, "(barrido de ajuste: %d correcciones)" % self._ajustadas)

    def _barrido(self, ahora, pose):
        r = self._mirar(ahora, pose)
        if r == "listo":                                    # volver al rumbo de la recta
            self._mirar_desde(pose, [0.0])
            self._q_verificado = self.Q
            self.obs, self._volviendo = [], True
            return self.cambiar("VERIFICAR", "referencia en el barrido: vuelvo al rumbo")
        if r == "nada":
            return self._siguiente(pose, "(barrido sin referencia: por odometria)")

    # ------------------------------------------------------------ ALINEAR con la ultima puerta (P3)
    # 2 dic: tras el giro a la izquierda P3 queda a 0.8-1.0 m, el robot gira de mas y solo ve el cono izquierdo;
    # sin lateral no hay espacio para correrse 0.3 m: iba al cono o a la pared. Como ALINEAR de Adentro, pero con
    # poco retroceso: mira quieto; con un solo cono gira hacia donde deberia estar el centro y mira otra vez; si
    # aun no ve los dos conos retrocede lo justo (hasta --d-ver de la puerta, maximo --retro-alinear-max en total).
    # Con la puerta vista va al punto --d-alinear delante del centro sobre su normal, gira a la normal, mira otra
    # vez y cruza por la recta de la puerta (holgura --holgura-alineado, mas amplia que la de los otros tramos).
    def _a_alinear(self, pose, motivo):
        ahora = time.monotonic()
        prev = self._al or {}
        mem = self.puerta_mem if self._tramo() is not None else None     # al verificar, puerta_mem es la del tramo anterior
        self._al = {"sub": "mirar", "t": ahora, "t0": ahora, "obs": [], "conos": [], "intentos": 0, "apuntado": False,
                    "retro_total": prev.get("retro_total", 0.0) if self.estado == "ALINEAR" else 0.0,
                    "c": mem, "u": self.psi if mem else None, "est": None,
                    "pasadas": 0, "visto": False, "girado": 0, "probadas": []}
        self.cmd = (0.0, 0.0, 0.0)
        self.cambiar("ALINEAR", motivo)

    def _ultimo_giro(self):
        """Grados del ultimo giro antes del paso actual (+ izquierda), 0 si no hubo."""
        for p in reversed(self.pasos[:max(self.i, 0)]):
            if p["tipo"] == "giro":
                return p["grados"]
        return 0.0

    def _w_al(self, err, al):
        """Giro en el sitio: proporcional con minimo --w-alinear-min; si no gira en 0.5 s, el de los giros (--w)."""
        pose = self.odom.pose_odom()
        if al.get("th_ult") is None or abs(envolver(pose[2] - al["th_ult"])) > math.radians(1.5):
            al["th_ult"], al["t_ult"] = pose[2], time.monotonic()
        quieto = time.monotonic() - al["t_ult"] > 0.5
        w = self.a.w if quieto else max(self.a.w_alinear_min, min(self.a.w, 2.5 * abs(err)))
        return math.copysign(w, err)

    def _observar_al(self, pose, al):
        """Un cuadro nuevo: puertas (en odom, con su normal) y conos sueltos que cuadran con la recta."""
        if self.vision is None:
            return
        r = self.vision.resultado
        if r["t"] <= max(self._t_vis, al["t"]):
            return
        self._t_vis = r["t"]
        conos = [k for k in r["conos"] if "xr" in k and k["dist"] < 3.0]
        for p in puertas_en(conos, config.CONO_SEPARACION_M, config.CONO_SEPARACION_TOL_M):
            c = a_global(pose, p["c"])
            u = envolver(pose[2] + p["rumbo"])
            if abs(envolver(u - self.psi)) > math.pi / 2:
                u = envolver(u + math.pi)
            if self._cuadra(pose, c)[0] and abs(envolver(u - self.psi)) <= math.radians(45):
                al["obs"].append({"c": c, "u": u, "dist": p["dist"]})
                break
        for k in conos:
            c = a_global(pose, (k["xr"], k["yr"]))
            if k["dist"] < 2.2 and self._cuadra(pose, c)[0]:
                al["conos"].append({"c": c, "yr": k["yr"]})

    def _promedio_puerta(self, obs):
        ref = obs[-1]["c"]
        ps = [p for p in obs if math.dist(p["c"], ref) < 0.3]
        if len(ps) < self.a.confirmar:
            return None
        n = len(ps)
        c = (sum(p["c"][0] for p in ps) / n, sum(p["c"][1] for p in ps) / n)
        u = math.atan2(sum(math.sin(p["u"]) for p in ps), sum(math.cos(p["u"]) for p in ps))
        d = sum(p["dist"] for p in ps) / n
        return c, u, d

    def _geo_al(self, pose, al):
        """(profundidad al centro sobre la normal, lateral a la normal (+ izquierda), rumbo relativo a la normal)."""
        ux, uy = math.cos(al["u"]), math.sin(al["u"])
        dx, dy = al["c"][0] - pose[0], al["c"][1] - pose[1]
        prof = ux * dx + uy * dy
        lat = -(-uy * dx + ux * dy)
        return prof, lat, envolver(al["u"] - pose[2])

    def _alinear_estado(self, ahora, pose):
        al = self._al
        if ahora - al["t0"] > self.a.alinear_max_s:
            return self._al_terminar(pose, "tope de %.0f s" % self.a.alinear_max_s)
        sub = al["sub"]
        if sub in ("mirar", "verificar"):
            return self._al_mirar(ahora, pose, al)
        if sub == "apuntar":
            err = envolver(al["rumbo"] - pose[2])
            if abs(err) <= math.radians(6) or ahora - al["t"] > 3.0:
                al.update(sub="mirar", t=ahora, obs=[], conos=[])
                return
            self.cmd = (0.0, 0.0, self._w_al(err, al))
            self.nota = "alinear: giro %+.0f grados hacia la puerta" % math.degrees(err)
            return
        if sub == "atras":                                 # retroceder para que entren los dos conos
            hecho = math.dist(pose[:2], al["p0"])
            if (hecho >= al["retro"] - self.sobrepaso_m or ahora - al["t"] > 4.0
                    or getattr(self.perc, "ir_trasero", False)):
                al["retro_total"] += hecho
                al.update(sub="mirar", t=ahora, obs=[], conos=[])
                return
            b = 0.0
            if al.get("mira") is not None:                 # retrocede sin dejar de mirar hacia la puerta
                lx, ly = a_local(pose, al["mira"])
                b = math.atan2(ly, lx)
            self.cmd = (-max(0.2, config.V_RUEDA_MIN + 0.05), 0.0, saturar(config.K_RUMBO * b, 1.0))
            self.nota = "alinear: retrocedo %.2f / %.2f m para ver los dos conos" % (hecho, al["retro"])
            return
        prof, lat, rel = self._geo_al(pose, al)
        tol_lat, tol_rel = self.a.tol_lateral_al, math.radians(self.a.tol_rumbo_al)
        d = self.a.d_alinear
        if sub == "orientar":
            if abs(rel) <= tol_rel or ahora - al["t"] > 3.0:
                if abs(lat) > 1.6 * tol_lat and al["pasadas"] < 2:
                    al["pasadas"] += 1
                    al.update(sub="retro" if prof < d + 0.25 else "ir", t=ahora, p0=pose[:2])
                    return
                al.update(sub="verificar", t=ahora, obs=[], conos=[])
                return
            self.cmd = (0.0, 0.0, self._w_al(rel, al))
            self.nota = "alinear: giro a la normal %+.0f grados (lateral %+.2f m)" % (math.degrees(rel), lat)
            return
        ux, uy = math.cos(al["u"]), math.sin(al["u"])
        if sub == "retro":                                 # el punto quedo de lado: atras sobre la normal
            atras = (al["c"][0] - (d + 0.35) * ux, al["c"][1] - (d + 0.35) * uy)
            hecho = math.dist(pose[:2], al["p0"])
            if (prof >= d + 0.30 or getattr(self.perc, "ir_trasero", False) or ahora - al["t"] > 4.0
                    or al["retro_total"] + hecho > self.a.retro_alinear_max + 0.3):
                al["retro_total"] += hecho
                al.update(sub="ir", t=ahora)
                return
            ex, ey = a_local(pose, atras)
            b = envolver(math.atan2(ey, ex) + math.pi)     # el punto queda detras: de espaldas a el
            if abs(b) > math.radians(30):
                self.cmd = (0.0, 0.0, self._w_al(b, al))
            else:
                self.cmd = (-max(0.2, config.V_RUEDA_MIN + 0.05), 0.0, saturar(config.K_RUMBO * b, 1.0))
            self.nota = "alinear: retrocedo para entrar derecho (%.2f m de la puerta)" % prof
            return
        # ir: al punto d delante del centro, sobre la normal
        if prof <= d + 0.03 or (abs(lat) <= tol_lat and abs(prof - d) < 0.12) or ahora - al["t"] > 8.0:
            al.update(sub="orientar", t=ahora)
            return
        punto = (al["c"][0] - d * ux, al["c"][1] - d * uy)
        ex, ey = a_local(pose, punto)
        b = math.atan2(ey, ex)
        if abs(b) > math.radians(65) and prof < d + 0.25:   # punto de lado o atras y sin espacio: no converge
            al.update(sub="retro", t=ahora, p0=pose[:2])
            return
        if abs(b) > math.radians(20):
            self.cmd = (0.0, 0.0, self._w_al(b, al))
        else:
            tf = self.perc.tf_frontal() if hasattr(self.perc, "tf_frontal") else None
            if tf is not None and tf < 0.22:              # algo pegado al frente (un cono): no empujar
                al.update(sub="orientar", t=ahora)
                return
            v = max(config.V_RUEDA_MIN + 0.07, min(self.a.vel, 1.5 * math.hypot(ex, ey)))
            self.cmd = (v, 0.0, saturar(config.K_RUMBO * b, 1.5))
        self.nota = "alinear: al punto %.2f m, lateral %+.2f m" % (math.hypot(ex, ey), lat)

    def _al_mirar(self, ahora, pose, al):
        """Quieto: asienta, mira --mirar-s (+0.4 s) y decide."""
        self.cmd = (0.0, 0.0, 0.0)
        if ahora - al["t"] < self.a.asentar_s:
            self.nota = "alinear: quieto"
            return
        self._observar_al(pose, al)
        self.nota = "alinear: mirando (%d cuadros con puerta, %d conos)" % (len(al["obs"]), len(al["conos"]))
        if ahora - al["t"] < self.a.asentar_s + self.a.mirar_s + 0.4:
            return
        vista = self._promedio_puerta(al["obs"]) if al["obs"] else None
        if al["sub"] == "verificar":                       # ya alineado: ultima mirada de cerca
            if vista:
                c, u, dist = vista
                al["c"] = (al["c"][0] + 0.7 * (c[0] - al["c"][0]), al["c"][1] + 0.7 * (c[1] - al["c"][1]))
                if dist >= 0.9:                            # mas cerca la normal de dos conos es ruido
                    al["u"] = envolver(al["u"] + 0.5 * envolver(u - al["u"]))
            prof, lat, rel = self._geo_al(pose, al)
            if abs(lat) > self.a.tol_cruce_al and al["pasadas"] < 2:
                al["pasadas"] += 1
                al.update(sub="retro" if prof < self.a.d_alinear + 0.25 else "ir", t=ahora, p0=pose[:2])
                return
            if abs(rel) > math.radians(1.6 * self.a.tol_rumbo_al) and al["girado"] < 2:
                al["girado"] += 1
                al.update(sub="orientar", t=ahora)
                return
            return self._al_terminar(pose, "alineado: lateral %+.2f m, %+.0f grados%s" % (
                lat, math.degrees(rel), "" if vista else " (sin verla de cerca)"))
        al["intentos"] += 1
        if vista:
            c, u, dist = vista
            peso = 1.0 if 1.0 <= dist <= 3.0 else 0.5      # de muy cerca la normal es ruidosa: medio camino al rumbo
            u = envolver(self.psi + saturar(peso * envolver(u - self.psi), math.radians(30)))
            al.update(c=c, u=u, visto=True, sub="ir", t=ahora, pasadas=0, girado=0)
            prof, lat, rel = self._geo_al(pose, al)
            self.reg.evento("AFUERA alinear: puerta a %.2f m, lateral %+.2f m, normal %+.0f grados del robot" % (
                dist, lat, math.degrees(rel)))
            if self.verboso:
                print("  alinear: puerta a %.2f m, lateral %+.2f m, normal %+.0f grados" % (dist, lat, math.degrees(rel)), flush=True)
            return
        if al["intentos"] > self.a.alinear_intentos:
            return self._al_terminar(pose, "no vi la puerta en %d miradas" % (al["intentos"] - 1))
        n_left = (-math.sin(self.psi), math.cos(self.psi))
        conos = al["conos"]
        if len(conos) >= self.a.confirmar:
            ref = conos[-1]["c"]
            cerca = [k for k in conos if math.dist(k["c"], ref) < 0.3]
            k = (sum(q["c"][0] for q in cerca) / len(cerca), sum(q["c"][1] for q in cerca) / len(cerca))
            # De que lado es? Con el robot girado de mas la odometria no lo sabe y el cono izquierdo parece el
            # derecho (2 dic). Hipotesis: si fuera el izquierdo, el derecho estaria en tal lugar; si ese lugar
            # cae dentro del cuadro, la camara lo veria: la hipotesis es poco probable. Empata: el lado claro
            # respecto de la recta o, si esta casi enfrente, el del giro (tras girar a la izquierda de mas se
            # ve el izquierdo). Se gira hacia el centro de la mas probable, se mira y, si no, la otra.
            lat_k = n_left[0] * (k[0] - pose[0]) + n_left[1] * (k[1] - pose[1])
            if abs(lat_k) > 0.30:                          # (girado de mas, la odometria lo corre ~0.25 m)
                prior = lat_k > 0
            else:
                prior = self._ultimo_giro() >= 0
            medio = config.CONO_SEPARACION_M / 2
            hip = []
            for izq in (True, False):
                sg = -1 if izq else 1
                est = (k[0] + sg * medio * n_left[0], k[1] + sg * medio * n_left[1])
                otro = (k[0] + 2 * sg * medio * n_left[0], k[1] + 2 * sg * medio * n_left[1])
                lx, ly = a_local(pose, otro)
                se_veria = abs(math.atan2(ly, lx)) < math.radians(config.CAMARA_FOV_H_DEG / 2 - 3) and 0.3 < math.hypot(lx, ly) < 2.5
                hip.append((se_veria, izq != prior, izq, est))
            hip.sort(key=lambda h: (h[0], h[1]))
            al["est"] = hip[0][3]
            pend = [h for h in hip if h[2] not in al["probadas"]]
            if pend:                                       # 1) girar hacia el centro de esa hipotesis y mirar otra vez
                _, _, izq, est = pend[0]
                al["probadas"].append(izq)
                al["est"] = est
                self.reg.evento("AFUERA alinear: un solo cono, supongo el %s; centro estimado a %.2f m" % (
                    "izquierdo" if izq else "derecho", math.dist(pose[:2], est)))
                al.update(sub="apuntar", t=ahora, rumbo=math.atan2(est[1] - pose[1], est[0] - pose[0]))
                return
            al["probadas"] = []
            return self._al_retroceder(ahora, pose, al, al["est"])     # 2) retroceder lo justo
        if abs(envolver(self.psi - pose[2])) > math.radians(10) and not al["apuntado"]:
            al.update(apuntado=True, sub="apuntar", t=ahora, rumbo=self.psi)
            return
        mira = al["est"] or al["c"]
        return self._al_retroceder(ahora, pose, al, mira)

    def _al_retroceder(self, ahora, pose, al, mira):
        """Retrocede hasta tener la puerta a --d-ver (o 0.3 m si no sabe donde esta), sin pasar del tope total."""
        queda = self.a.retro_alinear_max - al["retro_total"]
        falta = (self.a.d_ver - math.dist(pose[:2], mira)) if mira else 0.3
        retro = min(queda, max(0.15, falta))
        if queda < 0.1:
            if al["est"] is not None:                      # ya no retrocede mas: se alinea con el centro estimado
                al.update(c=al["est"], u=self.psi, sub="ir", t=ahora, pasadas=0)
                self.reg.evento("AFUERA alinear: sin ver los dos conos; me alineo con el centro estimado")
                return
            return self._al_terminar(pose, "sin ver la puerta y sin mas retroceso")
        al.update(sub="atras", t=ahora, p0=pose[:2], retro=retro, mira=mira, apuntado=False, probadas=[])
        self.reg.evento("AFUERA alinear: retrocedo %.2f m para ver los dos conos" % retro)

    def _al_terminar(self, pose, motivo):
        """Sigue con el tramo de la puerta: si se alineo, la recta pasa por su centro con su normal."""
        al = self._al
        alineado = al["c"] is not None and al["u"] is not None and (al["visto"] or al["est"] is not None)
        if alineado:
            self.psi = al["u"]
            prof, lat, _ = self._geo_al(pose, al)
            self.correcciones.append({"que": "alinear", "lateral": lat, "rumbo": 0.0, "dist": prof, "paso": self.i})
        self.reg.evento("AFUERA alinear terminado: %s" % motivo)
        if self.verboso:
            print("  alinear: " + motivo, flush=True)
        if self._tramo() is None:                          # venia de un giro: arranca el tramo de la puerta
            if alineado:
                self._q_verificado = al["c"]
                self._ancla_pendiente = al["c"]
                self._ancla_libre = True
            self._siguiente(pose, "(%s)" % motivo)
        else:                                              # re-alineado dentro del tramo
            if alineado:
                falta = self.largo - self.avance(pose)       # lo que faltaba del tramo, desde aqui
                self.S, self.Q = pose[:2], al["c"]
                self.puerta_mem = al["c"]
                self.largo = max(falta, self.avance(al["c"]) + 0.3)
                self._ancla_libre = True
                self._anclar(al["c"], "puerta")
            self.seg_fin = min(max(0.0, self.avance(pose)) + self.a.segmento, self.largo)
            self.atasco = (time.monotonic(), self.odom.recorrido)
            self.cambiar("AVANZAR", "(%s)" % motivo)
        self._alineado = alineado
        self._al = None

    def linea(self):
        return "%-9s paso %d/%d  correcciones %d  %s" % (self.estado, max(self.i, 0) + 1, len(self.pasos),
                                                         len(self.correcciones), self.nota)


def presupuesto(vx, vy, wz):
    """Que ninguna rueda pase de RPM_MAX (avance y giro juntos). Igual que en explorar_aula.py."""
    v_rueda = config.PRESUPUESTO_RUEDA * config.RPM_MAX * 2 * math.pi / 60 * config.RADIO_RUEDA
    lin = abs(vx) + abs(vy)
    if lin > v_rueda:
        vx, vy, lin = vx * v_rueda / lin, vy * v_rueda / lin, v_rueda
    return vx, vy, saturar(wz, max(0.0, v_rueda - lin) / config.L_GEOM)


def opciones(p):
    g = p.add_argument_group("afuera")
    g.add_argument("--tramos", default="3.5,6.3,1.7", help="largo de cada tramo, m (3.5,6.3,1.7: el 3 para 0.3 m antes que el 2.0 anterior; en --sim 3.1,6.7,1.7)")
    g.add_argument("--giros", default="-90,90", help="giro entre tramos, grados (- = derecha): -90,90")
    g.add_argument("--piso", default="afuera", help="calibracion de odometria a usar (afuera)")
    g.add_argument("--segmento", type=float, default=1.0, help="se detiene a mirar cada tantos m (1.0)")
    g.add_argument("--vel", type=float, default=None, help="avance, m/s (por defecto la velocidad guardada en la calibracion "
                                                         "del piso; sin calibracion %.2f)" % config.V_CRUCERO_AFUERA)
    g.add_argument("--w", type=float, default=2.0, help="giro en el sitio, rad/s (2.0, como en la calibracion)")
    g.add_argument("--adelanto", type=float, default=0.6, help="la recta se sigue apuntando a esto adelante, m")
    g.add_argument("--alcance", type=float, default=3.5, help="no usa conos mas lejos que esto, m")
    g.add_argument("--lateral-max", type=float, default=0.8, help="puerta o cono a mas de esto de la recta: no es la nuestra, m")
    g.add_argument("--rumbo-max", type=float, default=30.0, help="puerta con la normal a mas de esto del rumbo: no es la nuestra, grados")
    g.add_argument("--confirmar", type=int, default=2, help="cuadros que deben coincidir para creerle a una puerta o cono")
    g.add_argument("--asentar-s", type=float, default=0.3, help="quieto antes de mirar, s")
    g.add_argument("--mirar-s", type=float, default=0.8, help="tiempo mirando en cada parada, s")
    g.add_argument("--barrido", default="30,-30,55,-55", help="vistas del barrido tras un giro, grados")
    g.add_argument("--barrido-ajuste", default="", help="tras que giros (1, 2) hace el barrido de AJUSTE antes de seguir recto "
                   "(vacio = ninguno; 2 = tras el giro a la izquierda). Apagado el 1 dic: no servia")
    g.add_argument("--sin-barrido-giro", default="2", help="tras que giros (1, 2) NO barre al verificar: mira al frente, se acomoda "
                   "con la puerta si la ve y sigue (2 = el de antes de P3; vacio = barre en los dos)")
    g.add_argument("--vistas-ajuste", default="30,-30,55,-55", help="vistas del barrido de ajuste tras la mirada al frente, grados")
    g.add_argument("--fotos-hz", type=float, default=2.0, help="cuadros anotados por segundo al registro (0 = ninguno)")
    g.add_argument("--sin-barrido", action="store_true", help="tras un giro, si no ve nada sigue sin barrer")
    g.add_argument("--atasco-s", type=float, default=3.0, help="sin avanzar este tiempo: empujon, s")
    g.add_argument("--tras-puerta", default="", help="por tramo: termina esto despues del centro de su puerta, m "
                   "(vacio = largo fijo; ej. 0.45,,0.6)")
    g.add_argument("--ajuste-giros", default="", help="por giro, grados que las ruedas giran de mas (+) o de menos (-) "
                   "SIN cambiar la direccion de la recta siguiente (a diferencia de --giros). Ej. \"0,-8\": el giro a la "
                   "izquierda frente a P3 gira 8 grados menos porque en ese piso el robot se pasa")
    g.add_argument("--lado-tras-puerta", default="", help="por tramo: al cruzar su puerta corre la recta esto de lado, m "
                   "(+ izquierda; ej. ,-0.4, = tras P2 se aleja 0.4 m de P3 para girar con espacio)")
    g.add_argument("--ancla-max", type=float, default=0.6, help="el ancla no cambia el largo fijo mas que esto, m")
    g.add_argument("--sin-obstaculos", action="store_true", help="sin TF-Luna, sin ajuste en marcha ni reubicar (como afuera-v1)")
    g.add_argument("--paro-m", type=float, default=0.30, help="TF-Luna al frente: para si algo esta mas cerca, m [MEDIR el sensor al parachoques]")
    g.add_argument("--tf-n", type=int, default=3, help="lecturas seguidas del TF-Luna bajo --paro-m para parar")
    g.add_argument("--tf-gracia", type=float, default=0.8, help="al (re)arrancar un tramo el TF no cuenta este tiempo, s")
    g.add_argument("--pared-cerca", type=float, default=0.6, help="pared al frente a esto del final del tramo: lo da por terminado, m")
    g.add_argument("--separar", type=float, default=0.30, help="tras parar por un obstaculo la recta se corre esto de lado, m")
    g.add_argument("--holgura", type=float, default=0.24, help="un cono mas cerca que esto de la trayectoria: se corre la recta, m "
                   "(ancho 0.20/2 + cono 0.07 + margen)")
    g.add_argument("--vista-marcha", type=float, default=1.5, help="en marcha solo usa conos a menos de esto al frente, m")
    g.add_argument("--ajuste-max", type=float, default=1.0, help="tope de lo que la recta se corre en marcha por tramo, m")
    g.add_argument("--holgura-puerta", type=float, default=0.17, help="fuera de esto del centro de la puerta no cruza, m")
    g.add_argument("--puerta-cerca", type=float, default=0.5, help="revisa que va a cruzar la puerta cuando esta a menos de esto, m")
    g.add_argument("--reintentos", type=int, default=2, help="retrocesos por tramo si se pasa de la puerta")
    g.add_argument("--sin-desvio", action="store_true", help="no compensar el desvio lateral de la calibracion")
    g.add_argument("--alinear-giro", default="", help="tras que giros (1, 2; -1 = el ultimo) se ALINEA con la puerta "
                   "antes de cruzarla en vez de solo verificar (vacio = nunca, por defecto desde el 2 dic 13:15: Afuera ya "
                   "funcionaba con --ajuste-giros 0,-20; -1 lo prende si P3 vuelve a fallar)")
    g.add_argument("--d-alinear", type=float, default=0.75, help="ALINEAR: punto delante del centro de la puerta, m")
    g.add_argument("--d-ver", type=float, default=1.25, help="ALINEAR: sin los dos conos a la vista retrocede hasta esto de la puerta, m")
    g.add_argument("--retro-alinear-max", type=float, default=0.5, help="ALINEAR: retroceso total maximo para verla, m")
    g.add_argument("--tol-lateral-al", type=float, default=0.05, help="ALINEAR: corrido aceptable al llegar al punto, m")
    g.add_argument("--tol-cruce-al", type=float, default=0.10, help="ALINEAR: corrido maximo visto de cerca para cruzar, m")
    g.add_argument("--tol-rumbo-al", type=float, default=7.0, help="ALINEAR: rumbo aceptable respecto de la normal, grados")
    g.add_argument("--holgura-alineado", type=float, default=0.25, help="tras alinearse: fuera de esto del centro no cruza, m")
    g.add_argument("--alinear-intentos", type=int, default=4, help="ALINEAR: miradas sin ver la puerta antes de seguir por odometria")
    g.add_argument("--alinear-max-s", type=float, default=30.0, help="ALINEAR: tope de tiempo, s")
    g.add_argument("--w-alinear-min", type=float, default=1.2, help="ALINEAR: giro minimo en el sitio, rad/s (sube a --w si no gira)")


def preparar_args(a):
    a.tramos = [float(x) for x in str(a.tramos).split(",")]
    a.giros = [float(x) for x in str(a.giros).split(",") if x.strip()]
    a.barrido = [float(x) for x in str(a.barrido).split(",")] if a.barrido else []
    a.barrido_ajuste = [int(x) for x in str(a.barrido_ajuste).split(",") if x.strip()]
    a.sin_barrido_giro = [int(x) for x in str(a.sin_barrido_giro).split(",") if x.strip()]
    a.vistas_ajuste = [float(x) for x in str(a.vistas_ajuste).split(",") if x.strip()]
    a.tras_puerta = [float(x) if x.strip() else None for x in str(a.tras_puerta).split(",")] if a.tras_puerta else []
    a.ajuste_giros = [float(x) if x.strip() else 0.0 for x in str(getattr(a, "ajuste_giros", "")).split(",")] \
        if getattr(a, "ajuste_giros", "") else []
    a.lado_tras_puerta = [float(x) if x.strip() else None for x in str(getattr(a, "lado_tras_puerta", "")).split(",")] \
        if getattr(a, "lado_tras_puerta", "") else []
    a.alinear_giro = [int(x) for x in str(getattr(a, "alinear_giro", "")).split(",") if x.strip()]
    if len(a.giros) != len(a.tramos) - 1:
        raise SystemExit("--giros debe tener un valor menos que --tramos")
    return a
