"""Parte 2 de robot_total.py: AFUERA por odometria (diagrama "Comportamiento Afuera", 1 dic).

Recorrido fijo (siempre el mismo, obstaculos fijos):
    INICIO -> AVANZAR tramo 1 (3.5 m, cruza P1) -> GIRO 90 derecha -> VERIFICAR (P2)
           -> AVANZAR tramo 2 (6.3 m, cruza P2) -> GIRO 90 izquierda -> VERIFICAR (P3)
           -> AVANZAR tramo 3 (2.0 m, cruza P3) -> ADENTRO (entrada del laboratorio)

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

Usa la calibracion del piso 'afuera' (robot_total.py calibrar): radio de rueda, L por lado, cuanto
sigue tras mandar parar (para detenerse antes) y el desvio lateral por metro que la odometria no ve
(se compensa: el robot cree estar corrido lo que se desvia de verdad). Sin calibracion usa config.py.

Rumbo con la puerta: solo con la puerta a 1-3 m (de mas cerca los conos quedan en los bordes del
cuadro y la orientacion medida es ruidosa; de mas lejos tambien). Lateral: a cualquier distancia.

--tras-puerta (opcional, por tramo): el tramo termina esa distancia DESPUES del centro de la puerta
que cruza, si la vio; si no, usa el largo fijo. Ancla las esquinas a las puertas en vez de a la
odometria (ej. "0.45,,0.6": gira 0.45 m pasando P1, tramo 2 por largo fijo, entra 0.6 m pasando P3).
El ancla no se aleja mas de --ancla-max del largo fijo (una puerta mal vista no lo manda lejos).
Afuera: IR frontal apagado (el sol lo satura), TF-Luna fijo al frente, sin esquivar (obstaculos fijos
fuera de la ruta). Signos: derecha = giro negativo en el marco robot.
"""
import math
import time

import config
import odometria as O
from cruzar_puertas import puertas_en
from odometria import a_global, envolver

ESTADOS = ("ESPERA", "INICIO", "AVANZAR", "MIRAR", "GIRO", "VERIFICAR", "BARRIDO", "ADENTRO")


def ruta(tramos=(3.5, 6.3, 2.0), giros=(-90.0, 90.0), puertas=("P1", "P2", "P3")):
    """Lista de pasos: tramo, giro, verificar, tramo, ... La puerta de cada tramo es la que cruza."""
    pasos = []
    for k, m in enumerate(tramos):
        if k > 0:
            pasos.append({"tipo": "giro", "grados": giros[k - 1]})
            pasos.append({"tipo": "verificar", "puerta": puertas[k]})
        pasos.append({"tipo": "tramo", "m": m, "puerta": puertas[k], "n": k + 1})
    return pasos


def saturar(v, lim):
    return max(-lim, min(lim, v))


class Afuera:
    """paso() a 20 Hz deja self.cmd y lo manda. self.estado == "ADENTRO" al terminar."""
    verboso = True

    def __init__(self, loco, perc, vision, odom, reg, a, pasos=None):
        self.loco, self.perc, self.vision, self.odom, self.reg, self.a = loco, perc, vision, odom, reg, a
        self.pasos = pasos or ruta(a.tramos, a.giros)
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
            if self._ancla_pendiente is not None:
                centro, self._ancla_pendiente = self._ancla_pendiente, None
                self._anclar(centro, "puerta")
            return self.cambiar("AVANZAR", "tramo %d: %.2f m (cruza %s) %s" % (p["n"], p["m"], p["puerta"], motivo))
        if p["tipo"] == "giro":
            self.psi_obj = envolver(self.psi + math.radians(p["grados"]))
            return self.cambiar("GIRO", "%s 90" % ("derecha" if p["grados"] < 0 else "izquierda"))
        self.Q = pose[:2]                                  # la recta del tramo siguiente empieza aqui
        self._volviendo = False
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

    def _aplicar(self, pose, centro, delta, dist, que):
        lat = saturar(self.lateral(centro), self.a.lateral_max)
        peso = (1.0 if dist < 2.5 else 0.6) if que == "puerta" else 0.5
        c, s = self._dir()
        self.Q = (self.Q[0] - s * peso * lat, self.Q[1] + c * peso * lat)
        d_rumbo = 0.0
        if delta is not None and (not 1.0 <= dist <= 3.0 or abs(delta) > math.radians(12)):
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
        nuevo = max(t["m"] - self.a.ancla_max, min(t["m"] + self.a.ancla_max, nuevo))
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
                 "VERIFICAR": self._verificar, "BARRIDO": self._barrido}.get(self.estado)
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
        err = envolver(self.psi_obj - pose[2])
        if abs(err) <= self.sobrepaso_rad or ahora - self.t_estado > 5.0:
            self.psi = self.psi_obj                        # la recta nueva sigue el rumbo planeado
            return self._siguiente(pose, "")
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
        if self.a.sin_barrido:
            return self._siguiente(pose, "(sin referencia: por odometria)")
        self._mirar_desde(pose, list(self.a.barrido) + [0.0])
        self.cambiar("BARRIDO", "no veo %s al frente" % self._puerta_objetivo())

    def _barrido(self, ahora, pose):
        r = self._mirar(ahora, pose)
        if r == "listo":                                    # volver al rumbo de la recta
            self._mirar_desde(pose, [0.0])
            self._q_verificado = self.Q
            self.obs, self._volviendo = [], True
            return self.cambiar("VERIFICAR", "referencia en el barrido: vuelvo al rumbo")
        if r == "nada":
            return self._siguiente(pose, "(barrido sin referencia: por odometria)")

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
    g.add_argument("--tramos", default="3.5,6.3,2.0", help="largo de cada tramo, m (3.5,6.3,2.0; en --sim 3.1,6.7,2.0)")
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
    g.add_argument("--sin-barrido", action="store_true", help="tras un giro, si no ve nada sigue sin barrer")
    g.add_argument("--atasco-s", type=float, default=3.0, help="sin avanzar este tiempo: empujon, s")
    g.add_argument("--tras-puerta", default="", help="por tramo: termina esto despues del centro de su puerta, m "
                   "(vacio = largo fijo; ej. 0.45,,0.6)")
    g.add_argument("--ancla-max", type=float, default=0.6, help="el ancla no cambia el largo fijo mas que esto, m")
    g.add_argument("--sin-desvio", action="store_true", help="no compensar el desvio lateral de la calibracion")


def preparar_args(a):
    a.tramos = [float(x) for x in str(a.tramos).split(",")]
    a.giros = [float(x) for x in str(a.giros).split(",") if x.strip()]
    a.barrido = [float(x) for x in str(a.barrido).split(",")] if a.barrido else []
    a.tras_puerta = [float(x) if x.strip() else None for x in str(a.tras_puerta).split(",")] if a.tras_puerta else []
    if len(a.giros) != len(a.tramos) - 1:
        raise SystemExit("--giros debe tener un valor menos que --tramos")
    return a
