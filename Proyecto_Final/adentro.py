"""Parte 3 de robot_total.py: ADENTRO del laboratorio F3-03 (1 dic, tarde).

Objetivo: cruzar P4, luego P5, y llegar al ArUco del Fin; para cuando el TF-Luna mide menos de
--paro-aruco (0.30 m). Aqui si hay obstaculos (los pone el profesor): se esquivan.

Es explorar_aula.py (diagrama "Busqueda y navegacion hacia un objetivo": BUSCAR, BARRIDO, ACERCARSE,
ATRAVESAR, AVANZAR, AVANZAR_B, EVITAR, ESCAPAR) SIN CAMBIAR SU LOGICA, con estos agregados:

  GIRO_INICIAL  al empezar (justo despues de P3) gira --giro-inicial grados a la IZQUIERDA (72; el croquis da 47-53, en el aula se vio 70-75) por
                odometria, con el L y el sobrepaso calibrados, y recien ahi empieza a buscar.
  PRIMERA BUSQUEDA  hasta ver el primer cono o puerta: busca (BUSCAR y BARRIDO) alrededor de ese rumbo de
                60 y, si no ve nada, AVANZA --d-explorar (1 m) POR ESE MISMO RUMBO y vuelve a buscar; no
                hace media vuelta ni va hacia el croquis (solo se desvia si el camino esta tapado).
                Despues del primer cono o puerta, sigue la logica normal con el croquis (abajo).
  OBJETIVOS     P4 -> P5 -> ArUco. Cuenta las puertas cruzadas desde P3.
  MAPA          (odometria; --sin-mapa lo apaga) el croquis (mapa.py, ESTIMADO, no a escala) se ancla en
                P3: la puerta que Afuera vio al final, o --entrada m detras del robot si no la vio. Da
                donde DEBERIA estar la puerta buscada y se usa con suavidad:
                  - BUSCAR mira primero hacia alli (si esta a mas de 15 grados del frente);
                  - AVANZAR_B (barrido sin nada) avanza hacia alli si esa direccion esta libre;
                  - una puerta o un cono mas lejos que --radio-mapa de lo esperado Y mas cerca de otra
                    puerta del croquis (P3 que quedo atras, P5 cuando se busca P4...) no se toma.
                Al cruzar P4 el croquis se corre a donde estaba P4 de verdad.
  ARUCO         ayuda a ubicar P5: si se ve mientras se busca P5, P5 se espera a la distancia del
                croquis delante del marcador (P5 esta en el pasillo que baja al Fin). Despues de P5:
  IR_ARUCO      con el marcador a la vista va hacia el (esquiva obstaculos solo lejos: el marcador
                esta en la pared); a menos de --d-fijar-tf fija el TF-Luna al frente; FIN cuando
                el TF-Luna mide < --paro-aruco 3 lecturas seguidas (o, sin TF, la camara < 0.35 m).
                Sin marcador: BUSCAR/BARRIDO/AVANZAR_B hacia el Fin del croquis.
  ALINEAR       (1 dic, noche) antes de ATRAVESAR cada puerta: va al punto --d-aprox (0.7 m) delante del
                centro, sobre la normal, de frente y centrado (+-5 cm, +-7 grados); se queda quieto mirando
                la puerta, corrige con lo que ve (hasta 2 veces) y recien ahi cruza. --sin-alinear lo quita.
  NO SOLTAR     una puerta confirmada a menos de --d-memoria (3 m) que la camara deja de ver se sigue por
                odometria y se cruza (antes volvia a BUSCAR y se perdia).
  GIRO TRAS P4  al terminar de cruzar P4 gira --giro-p4 (-60 = derecha) respecto de la normal de P4 y busca
                P5 como tras el giro inicial (avanza un poco, mira al frente). --giro-p5 igual tras P5.
  ESQUIVE       (1 dic, noche) obstaculo: atras --d-atras (0.08 m), de lado (90, el lado mas libre) hasta
                que al frente deja de detectarlo, recto --d-pasar (0.4 m) y BUSCAR mirando hacia lo que
                llevaba. --esquive-viejo vuelve al de explorar_aula.
  SIN LATERAL   (1 dic, 21 h) el robot real NO se desplaza de lado con carga (corridas 20261201_200940 y
                30 nov: odometria quieta 4 s con vy pedido; PWM 170-214 y ruedas en 0). Por defecto todo lo de
                Adentro es diferencial (girar + avanzar/retroceder); --holonomico vuelve a lo anterior:
    ACERCARSE   apunta al punto de alineacion y avanza de frente (gira en el sitio si queda a > 35 grados).
    EVITAR      desvio: obstaculo confirmado (--obst-n lecturas seguidas bajo --d-obst, o una sola bajo
                --d-critico) -> elige el rumbo libre mas cercano al objetivo (+-20..65 grados), gira, avanza
                hasta que el camino al objetivo queda libre (o --desvio-max) y vuelve DIRECTO a lo que hacia
                (sin BUSCAR ni giros de 90). Sin rumbo libre: retrocede --d-atras-desvio y vuelve a elegir;
                2 veces sin salida: ESCAPAR (gira en el sitio al lado libre; sin lateral ni reversa a ciegas).
    ALINEAR     va al punto --d-aprox sobre la normal apuntando a el (si esta muy cerca para converger,
                primero retrocede a --d-aprox + 0.45 m), gira a la normal, mira quieto. NO cruza sin haber
                visto la puerta o corrido mas de --lat-max-cruce: REUBICAR (hasta --reubicar-max veces).
    ATRAVESAR   corrige el lateral con el rumbo (persecucion a 0.6 m), no de lado.
  REUBICAR      (1 dic, 21 h) la puerta objetivo se pierde de cerca (ACERCARSE a < --d-reubicar sin verla
                1 s) o ALINEAR no la ve / no la centra: retrocede mirando el centro hasta --d-reubicar (1.3 m),
                se orienta, mira quieto 1 s, corrige la puerta y vuelve a ACERCARSE. Desde lejos los dos
                conos entran en el cuadro (FOV 60 grados: de cerca no).
  FIN           quieto.
"""
import math
import time

import config
import cruzar_puertas as CP
import explorar_aula as EA
import mapa
import odometria as O
from odometria import a_global, a_local, envolver

ESTADOS_PROPIOS = ("GIRO_INICIAL", "ALINEAR", "IR_ARUCO", "REUBICAR", "PAREJA", "FINAL_SHOW", "FIN")
OBJETIVOS = ("P4", "P5", "FIN")


def _rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


class Adentro(EA.Explorador):
    def __init__(self, loco, perc, vision, odom, reg, args, falda=None, p3_odom=None):
        super().__init__(loco, perc, vision, odom, reg, args, falda)
        self.k = 0                         # objetivo actual: 0 P4, 1 P5, 2 ArUco
        self.p3_odom = p3_odom
        self.esperado = {}                 # nombre -> (x, y) odom
        self.dth = 0.0                     # rumbo odom - rumbo mapa
        self.marcador = None               # {"c": (x, y) odom, "t"}
        self._n0 = 0
        self._tf_n = 0
        self._tf_fijo = False
        self._est = None                   # estacionar frente al ArUco (sub-fase de IR_ARUCO)
        self._aruco_normales = []          # (t, angulo odom de la normal del marcador hacia el cuarto)
        self._psi_giro = None
        self.fin = None                    # motivo del FIN
        self.descartes = 0
        self.inicial = True                # primera busqueda: sin croquis, por el rumbo del giro inicial
        self._rumbo_ini = None
        self._linea = None                 # tras P4: (punto, rumbo) en odom de la recta hacia P5 (se vuelve a ella)
        self._sigue_linea = False          # AVANZAR_B va por esa recta
        self._pa = None                    # PAREJA: cono solo de P5, busca su pareja desde lejos
        self._parejas_probadas = []
        self._ini_n = 0                    # avances de la primera busqueda (sin barrer)
        self._giro_pend = None             # (rumbo, grados) del giro tras la puerta recien cruzada
        self._giro_txt = None
        self._alineada = False             # la puerta actual ya paso por ALINEAR
        self._al = None
        self._memoria_avisada = False
        self._mem = None                   # puerta objetivo confirmada (no se suelta hasta cruzarla)
        self._mem_intentos = 0
        self._visto = 0.0                  # ultima vez que la camara vio la puerta actual (no la memoria)
        self._reubicaciones = 0            # REUBICAR para la puerta actual
        self._ru = None
        self._ev = None
        self._obst_n = 0                   # lecturas seguidas con obstaculo (filtro de EVITAR)
        self._lado_desvio = 0              # lado del ultimo desvio (+1 izq): se repite para no zigzaguear
        self._sin_lat_avisado = False
        cal = {} if getattr(args, "sim", False) else \
            (O.cargar_calibracion(getattr(args, "piso_adentro", "aula")) or O.cargar_calibracion("afuera") or {})
        self.sobrepaso_rad = math.radians(cal.get("sobrepaso_giro_grados", 8.0))

    # ------------------------------------------------------------ croquis anclado en P3
    def anclar_mapa(self, pose):
        """Croquis -> odom. El robot mira por la normal de P3 (Afuera lo dejo asi)."""
        p3 = mapa.PUERTAS[2]
        self.dth = envolver(pose[2] - p3.rumbo)
        if self.p3_odom is not None:
            ancla_m, ancla_o, como = (p3.x, p3.y), tuple(self.p3_odom), "P3 vista por Afuera"
        else:
            ancla_m, ancla_o, como = p3.punto(self.a.entrada), tuple(pose[:2]), "%.2f m pasando P3 (ESTIMADO)" % self.a.entrada
        def a_odom(xy):
            d = _rot((xy[0] - ancla_m[0], xy[1] - ancla_m[1]), self.dth)
            return (ancla_o[0] + d[0], ancla_o[1] + d[1])
        self._a_odom = a_odom
        self.esperado = {p.nombre: a_odom((p.x, p.y)) for p in mapa.PUERTAS[2:]}
        self.esperado["FIN"] = a_odom((mapa.FIN[0], 0.0))        # el marcador, en la pared
        self.cruzadas.append(self.esperado["P3"])                 # P3 ya se cruzo: sus conos no son objetivo
        self._n0 = len(self.cruzadas)
        self.reg.evento("ADENTRO croquis anclado en %s: P4 esperada a %.2f m, P5 a %.2f m, Fin a %.2f m" % (
            como, math.dist(pose[:2], self.esperado["P4"]), math.dist(pose[:2], self.esperado["P5"]),
            math.dist(pose[:2], self.esperado["FIN"])))

    def _objetivo(self):
        return OBJETIVOS[min(self.k, 2)]

    def _esperado_obj(self):
        if self.a.sin_mapa:
            return None
        if self.k >= 2 and self.marcador is not None:
            return self.marcador["c"]
        return self.esperado.get(self._objetivo())

    def _coherente(self, c, que="puerta"):
        """False si c (odom) esta lejos de lo esperado y mas cerca de otra puerta del croquis."""
        if self.k >= 2:
            return False                   # despues de P5 ya no hay puertas: solo el ArUco
        if self.a.sin_mapa or not self.esperado:
            return True
        obj = self._objetivo()
        d = math.dist(c, self.esperado[obj])
        if d <= self.a.radio_mapa:
            return True
        for nombre in ("P3", "P4", "P5"):
            if nombre != obj and math.dist(c, self.esperado[nombre]) < d:
                self.descartes += 1
                if self.descartes % 20 == 1:
                    self.reg.evento("ADENTRO %s descartado: %.2f m de %s esperada, mas cerca de %s" % (que, d, obj, nombre))
                return False
        return True

    # ------------------------------------------------------------ vision (filtros del croquis)
    def _ver(self, pose):
        puertas, hubo = super()._ver(pose)
        puertas = [p for p in puertas if self._coherente(p["c"])]
        m = self._mem_vigente(pose)
        if m is not None:                                  # hay una puerta objetivo cerca: la lejana no compite
            d_m = math.dist(pose[:2], m["c"])
            puertas = [p for p in puertas if math.dist(p["c"], m["c"]) < 0.6
                       or math.dist(pose[:2], p["c"]) < d_m + 0.5]
        return puertas, hubo

    def _mem_vigente(self, pose):
        m = self._mem
        if m is None or self._ignorada(m["c"]) or any(math.dist(m["c"], q) < 0.6 for q in self.cruzadas):
            return None
        return m if math.dist(pose[:2], m["c"]) < self.a.d_memoria else None

    def _cono_cercano(self, pose):
        if self.k >= 2:
            return None
        mejor = None
        for k in self.vision.resultado["conos"]:
            if "xr" not in k or k["dist"] > self.a.alcance:
                continue
            c = a_global(pose, (k["xr"], k["yr"]))
            if any(math.dist(c, q) < 0.6 for q in self.cruzadas) or any(math.dist(c, q) < 0.45 for q in self.descartados) \
                    or self._ignorada(c) or not self._coherente(c, "cono"):
                continue
            if mejor is None or k["dist"] < mejor[1]:
                mejor = (c, k["dist"])
        return mejor[0] if mejor else None

    def _aruco(self, pose):
        """Marcador en odom (suavizado). Mientras se busca P5 corrige donde se espera P5."""
        if self.vision is None:
            return
        m = self.vision.resultado.get("aruco")
        if not m or (self.a.aruco_id >= 0 and m.get("id") != self.a.aruco_id):
            return
        c = a_global(pose, (m["x"], m["y"]))
        ahora = time.monotonic()
        # confirmacion: --aruco-n detecciones en 1.5 s a menos de 0.4 m entre si (1 dic: un "id 0" falso en
        # una escalera movio P5 esperada 4.8 m). Lo mismo para mover un marcador ya aceptado mas de 1 m.
        if self.marcador is None or math.dist(c, self.marcador["c"]) > 1.0:
            cand = [(t, q) for t, q in getattr(self, "_aruco_cand", []) if ahora - t < 1.5 and math.dist(q, c) < 0.4]
            cand.append((ahora, c))
            self._aruco_cand = cand
            if len(cand) < self.a.aruco_n:
                return
            c = (sum(q[0] for _, q in cand) / len(cand), sum(q[1] for _, q in cand) / len(cand))
            self._aruco_cand = []
            if self.marcador is not None:
                self.reg.evento("ADENTRO ArUco reubicado %.2f m (confirmado)" % math.dist(c, self.marcador["c"]))
                self.marcador = None
        nm = m.get("normal")
        if nm and math.hypot(nm[0], nm[1]) > 0.5:
            # normal del marcador (hacia la camara) en odom; solo si de verdad mira hacia el robot
            a_n = math.atan2(nm[1], nm[0])
            if math.cos(a_n - math.atan2(-m["y"], -m["x"])) > 0.3:
                self._aruco_normales = [(t, a) for t, a in self._aruco_normales if ahora - t < 3.0][-20:] + \
                    [(ahora, envolver(pose[2] + a_n))]
        if self.marcador is None:
            self.reg.evento("ADENTRO ArUco id %s visto a %.2f m (objetivo %s)" % (m.get("id"), math.hypot(m["x"], m["y"]),
                                                                                   self._objetivo()))
            self._foto("aruco")
            self.marcador = {"c": c, "t": ahora}
        else:
            q = self.marcador["c"]
            self.marcador = {"c": (q[0] + 0.3 * (c[0] - q[0]), q[1] + 0.3 * (c[1] - q[1])), "t": ahora}
        # (2 dic 134125: lo movio 3 m y mando el robot a buscar P5 a la izquierda; con la recta de P4 se le cree a ella)
        if self.k == 1 and self.esperado and not self.a.sin_mapa and self._linea is None:
            p5, fin = mapa.PUERTAS[4], (mapa.FIN[0], 0.0)
            d = _rot((p5.x - fin[0], p5.y - fin[1]), self.dth)
            nuevo = (self.marcador["c"][0] + d[0], self.marcador["c"][1] + d[1])
            viejo = self.esperado["P5"]
            if math.dist(nuevo, viejo) > 0.3:
                self.reg.evento("ADENTRO P5 esperada movida %.2f m por el ArUco" % math.dist(nuevo, viejo))
            self.esperado["P5"] = (viejo[0] + 0.5 * (nuevo[0] - viejo[0]), viejo[1] + 0.5 * (nuevo[1] - viejo[1]))

    # ------------------------------------------------------------ transiciones con el croquis
    def _a_buscar(self, motivo, pose):
        """BUSCAR mira primero hacia donde deberia estar el objetivo (si esta a mas de 15 grados)."""
        if self.k >= 2 and self.marcador is not None and time.monotonic() - self.marcador["t"] < 1.0:
            return self._a_ir_aruco(pose, motivo)
        m = self._mem_vigente(pose)
        if m is not None and self._mem_intentos < self.a.retomar_max:
            self._mem_intentos += 1                        # tras esquivar / escapar / atasco: vuelve a SU puerta
            self.reg.evento("ADENTRO retomo la puerta a %.2f m (vez %d) %s" % (
                math.dist(pose[:2], m["c"]), self._mem_intentos, motivo))
            return self._a_puerta(m, pose, "(retomo la puerta cercana %s)" % motivo)
        if self._giro_pend is not None:                    # recien cruzada P4 (o P5): primero el giro
            psi, grados = self._giro_pend
            self._giro_pend = None
            return self._iniciar_giro(psi, grados, "tras %s" % OBJETIVOS[self.k - 1])
        super()._a_buscar(motivo, pose)
        if self.inicial:
            return
        e = self._esperado_obj()
        if e is not None and math.dist(e, pose[:2]) > 0.4:
            rumbo = math.atan2(e[1] - pose[1], e[0] - pose[0])
            rel = envolver(rumbo - pose[2])
            if math.radians(15) < abs(rel) <= math.radians(150):
                self.yaw0 = rumbo
                self.nota = "mirando hacia %s del croquis (%+.0f grados)" % (self._objetivo(), math.degrees(rel))

    def _a_avanzar_b(self, motivo, pose):
        """Barrido sin nada. Primera busqueda: avanza por el rumbo del giro inicial si esta libre. Despues:
        hacia el objetivo del croquis si esa direccion esta libre; si no, como siempre."""
        if self.inicial and self._rumbo_ini is not None:
            rel = envolver(self._rumbo_ini - pose[2])
            cerca = [libre for r, libre in self._libres.items() if abs(envolver(r - self._rumbo_ini)) < math.radians(20)]
            libre = min(cerca) if cerca else self._libre(pose, rel)
            if libre >= self.a.d_libre_explorar:
                self.exploraciones += 1
                self._ini_n += 1
                self._yaw_av, self._r0, self._t_av = self._rumbo_ini, self.odom.recorrido, None
                self._sigue_linea = self._linea is not None and self.k == 1
                return self.cambiar("AVANZAR_B", "%s; sigo por el rumbo del giro inicial (%.2f m libres)" % (
                    motivo, min(libre, 9.99)))
        self._sigue_linea = False
        e = self._esperado_obj()
        media_vuelta = (self.exploraciones + 1) % self.a.giro_cada == 0
        if e is not None and not media_vuelta and math.dist(e, pose[:2]) > 0.6:
            rumbo = math.atan2(e[1] - pose[1], e[0] - pose[0])
            vistas = [(abs(envolver(r - rumbo)), libre) for r, libre in self._libres.items()]
            cerca = [libre for dif, libre in vistas if dif < math.radians(20)]
            libre = min(cerca) if cerca else self._libre(pose, envolver(rumbo - pose[2]))
            if libre >= self.a.d_libre_explorar:
                self.exploraciones += 1
                self._yaw_av, self._r0, self._t_av = rumbo, self.odom.recorrido, None
                return self.cambiar("AVANZAR_B", "%s; hacia %s del croquis (%.1f m, %.2f m libres)" % (
                    motivo, self._objetivo(), math.dist(e, pose[:2]), min(libre, 9.99)))
        return super()._a_avanzar_b(motivo, pose)

    def _sin_barrer(self):
        """Primera busqueda: tras el giro inicial solo avanza y mira al frente (sin barrer a los lados)."""
        n = self.a.avances_p5 if (self.k == 1 and self._linea is not None) else self.a.avances_ini
        return self.inicial and self._rumbo_ini is not None and 0 < self._ini_n <= n

    def _avanzar_b(self, ahora, pose, puertas, hubo):
        d0 = self.a.d_explorar
        if self.inicial and self._ini_n == 1 and self.a.avance_inicial > 0:
            self.a.d_explorar = self.a.avance_inicial          # el primer avance es corto
        # el obstaculo al explorar tambien pide --obst-n lecturas seguidas (1 dic, 211159: un punto suelto
        # justo tras el giro inicial lo mando a ESCAPAR)
        if self._sigue_linea and self._linea is not None and self.k == 1 \
                and self.odom.recorrido >= getattr(self, "_linea_pausa", 0.0):
            # tras P4 (2 dic 12:58): vuelve suave a la recta de salida de P4 (alli esta P5) tras cada desvio
            (lx0, ly0), psi = self._linea
            lat = -math.sin(psi) * (pose[0] - lx0) + math.cos(psi) * (pose[1] - ly0)
            self._yaw_av = envolver(psi + CP.saturar(math.atan2(-lat, self.a.d_vuelta_linea), math.radians(25)))
            if abs(lat) > 0.05:
                self.nota = "recta hacia P5: %+.2f m de lado" % lat
        if not self.a.holonomico:
            # obstaculo al explorar (2 dic 123815: tras P4 quedo frente a una caja, barrio pegado a ella 17 s y
            # despues giraba en el sitio sin moverse 45 s): DESVIO como con una puerta: (atras si esta pegado,)
            # rumbo libre de la falda, lo pasa y sigue explorando por el mismo rumbo
            if abs(envolver(self._yaw_av - pose[2])) < math.radians(30):
                self._meta_av = (pose[0] + 2.0 * math.cos(self._yaw_av), pose[1] + 2.0 * math.sin(self._yaw_av))
                if self.a.desvio_explorar and self.k >= 1 and self._bloqueado(pose, 0.0):
                    return
            libre = self._libre(pose, 0.0)
            self._av_obst = getattr(self, "_av_obst", 0) + 1 if libre < self.a.d_obst else 0
            self._forzar_libre = 0 < self._av_obst < self.a.obst_n and libre >= self.a.d_critico
        try:
            return super()._avanzar_b(ahora, pose, puertas, hubo)
        finally:
            self.a.d_explorar = d0
            self._forzar_libre = False

    def _a_puerta(self, puerta, pose, motivo):
        self.inicial, self._giro_pend = False, None
        self._alineada, self._memoria_avisada = False, False
        if self._mem is None or math.dist(self._mem["c"], puerta["c"]) > 0.6:
            self._mem_intentos = 0                         # otra puerta: cuenta de reintentos nueva
            self._reubicaciones, self._lado_desvio = 0, 0
        self._visto = time.monotonic()
        r = super()._a_puerta(puerta, pose, motivo)
        self._mem = self.puerta
        return r

    def _libre(self, pose, direccion):
        if getattr(self, "_forzar_libre", False):           # lectura sin confirmar (ver _avanzar_b)
            return max(self._libre_real(pose, direccion), self.a.d_obst)
        return self._libre_real(pose, direccion)

    # ------------------------------------------------------------ PAREJA: un cono solo de P5
    # 2 dic 12:58: viendo un solo cono de P5 iba hacia el (o hacia una puerta deducida del lado equivocado, cuyos
    # conos la falda ignora) y termino chocando el cono izquierdo. De cerca hay MENOS chance de ver la pareja (campo
    # de 60 grados). Ahora: retrocede hasta tener el cono a --d-pareja, gira hacia donde estaria el centro de la
    # puerta (primero la hipotesis mas probable: la que no exigiria ver ya el otro cono; empate: el lado del cono
    # respecto de la recta de salida de P4) y mira quieto; con la pareja a la vista sigue como con cualquier puerta.
    def _a_pareja(self, c, pose, motivo):
        d = math.dist(pose[:2], c)
        self.puerta, self.cono = None, None
        self._pa = {"sub": "atras" if d < self.a.d_pareja else "mirar", "t": time.monotonic(), "c": c, "obs": 0,
                    "probadas": [], "retro": 0.0, "p0": pose[:2], "intentos": 0, "hacia": None}
        self.reg.evento("ADENTRO un solo cono de P5 a %.2f m: busco su pareja%s" % (
            d, " (retrocedo a %.1f m)" % self.a.d_pareja if d < self.a.d_pareja else ""))
        return self.cambiar("PAREJA", "cono solo %s a %.2f m: busco la pareja desde lejos" % (motivo, d))

    def _pareja_fallo(self, pose, motivo):
        pa = self._pa
        self._parejas_probadas.append(pa["c"])
        self._pa = None
        mejor = pa.get("mejor")
        if mejor is not None and self._linea is not None:
            # 2 dic 134125: la pareja estaba TAPADA por una caja; el croquis dedujo la puerta del lado equivocado y el
            # robot intento cruzar por fuera del cono. Se deduce con la hipotesis mas probable y la normal de la recta de P4.
            _, _, izq, centro = mejor
            u = self._linea[1]
            h = config.CONO_SEPARACION_M / 2
            nl = (-math.sin(u), math.cos(u))
            sg = -1 if izq else 1
            otro = (pa["c"][0] + 2 * sg * h * nl[0], pa["c"][1] + 2 * sg * h * nl[1])
            q = {"c": centro, "u": u, "conos": [pa["c"], otro], "t": time.monotonic(), "deducida": True}
            self.reg.evento("ADENTRO pareja no vista (%s, tapada?): puerta deducida con el cono %s (centro a su %s)" % (
                motivo, "izquierdo" if izq else "derecho", "derecha" if izq else "izquierda"))
            return self._a_puerta(q, pose, "(deducida: cono %s, pareja no vista)" % ("izquierdo" if izq else "derecho"))
        self.reg.evento("ADENTRO pareja no encontrada (%s): sigo con el cono como antes" % motivo)
        return self._a_cono(pa["c"], pose, "(sin pareja)")

    def _hipotesis_pareja(self, pose, c):
        """[(se_veria, no_es_la_previa, izq, centro)] ordenadas: primero la mas probable."""
        ref = self._linea[1] if self._linea else pose[2]
        nl = (-math.sin(ref), math.cos(ref))
        if self._linea:
            (x0, y0), _ = self._linea
            lat = nl[0] * (c[0] - x0) + nl[1] * (c[1] - y0)
        else:
            lat = a_local(pose, c)[1]
        prior = lat > 0                                    # a la izquierda de la recta: es el cono izquierdo
        h = config.CONO_SEPARACION_M / 2
        out = []
        for izq in (True, False):
            sg = -1 if izq else 1
            centro = (c[0] + sg * h * nl[0], c[1] + sg * h * nl[1])
            otro = (c[0] + 2 * sg * h * nl[0], c[1] + 2 * sg * h * nl[1])
            ox, oy = a_local(pose, otro)
            se_veria = abs(math.atan2(oy, ox)) < math.radians(config.CAMARA_FOV_H_DEG / 2 - 3) and 0.3 < math.hypot(ox, oy) < 3.0
            out.append((se_veria, izq != prior, izq, centro))
        out.sort(key=lambda t: (t[0], t[1]))
        return out

    def _pareja(self, ahora, pose, puertas, hubo):
        pa = self._pa
        if pa is None:
            return self._a_buscar("(pareja sin cono)", pose)
        if hubo and puertas:                               # la pareja a la vista: puerta normal (ALINEAR, etc.)
            p = min(puertas, key=lambda p: math.dist(p["c"], pa["c"]))
            if math.dist(p["c"], pa["c"]) < 0.6:
                pa["obs"] += 1
                if pa["obs"] >= 2:
                    self._pa = None
                    self.reg.evento("ADENTRO pareja encontrada: puerta a %.2f m" % math.dist(pose[:2], p["c"]))
                    return self._a_puerta(p, pose, "(pareja del cono encontrada)")
        if hubo and abs(self._wz_prev) < config.VISION_WZ_MAX * 2:
            k = self._cono_cercano(pose)
            if k is not None and math.dist(k, pa["c"]) < 0.4:
                pa["c"] = (pa["c"][0] + 0.5 * (k[0] - pa["c"][0]), pa["c"][1] + 0.5 * (k[1] - pa["c"][1]))
        d = math.dist(pose[:2], pa["c"])
        t = ahora - pa["t"]
        if ahora - self.t_estado > self.a.pareja_max_s:
            return self._pareja_fallo(pose, "%.0f s" % self.a.pareja_max_s)
        if pa["sub"] == "atras":
            hecho = math.dist(pose[:2], pa["p0"])
            if (d >= self.a.d_pareja or pa["retro"] + hecho >= self.a.retro_pareja_max or t > 4.0
                    or getattr(self.perc, "ir_trasero", False)):
                pa["retro"] += hecho
                pa.update(sub="mirar", t=ahora)
                return
            mira = pa["hacia"] or pa["c"]
            mx, my = a_local(pose, mira)
            self.cmd = (-max(self.a.v_lenta, self.a.v_alinear_min), 0.0, CP.saturar(self.a.k_rumbo * math.atan2(my, mx), 1.0))
            self.nota = "pareja: retrocedo, cono a %.2f m" % d
            return
        if pa["sub"] == "apuntar":
            hx, hy = a_local(pose, pa["hacia"])
            err = math.atan2(hy, hx)
            if abs(err) < math.radians(6) or t > 3.0:
                pa.update(sub="mirar", t=ahora)
                return
            self.cmd = (0.0, 0.0, self._w(err))
            self.nota = "pareja: giro %+.0f grados hacia el centro probable" % math.degrees(err)
            return
        # mirar quieto
        self.cmd = (0.0, 0.0, 0.0)
        self.nota = "pareja: mirando (cono a %.2f m)" % d
        if t < self.a.asentar_s + max(1.0, self.a.mirar_s):
            return
        pa["intentos"] += 1
        todas = self._hipotesis_pareja(pose, pa["c"])
        if pa.get("mejor") is None:
            pa["mejor"] = todas[0]                         # la mas probable vista desde lejos (para deducir la puerta)
        hip = [h for h in todas if h[2] not in pa["probadas"]]
        if hip and pa["intentos"] <= 4:
            _, _, izq, centro = hip[0]
            pa["probadas"].append(izq)
            pa.update(sub="apuntar", t=ahora, hacia=centro)
            self.reg.evento("ADENTRO pareja: supongo el cono %s, miro hacia el centro" % ("izquierdo" if izq else "derecho"))
            return
        if pa["retro"] < self.a.retro_pareja_max - 0.1 and d < self.a.d_pareja + 0.4 and pa["intentos"] <= 4:
            pa.update(sub="atras", t=ahora, p0=pose[:2], probadas=[])
            return
        return self._pareja_fallo(pose, "%d miradas" % pa["intentos"])

    # ------------------------------------------------------------ memoria de obstaculos
    # Los puntos de la falda vencen a los 1.2 s y el TF-Luna no mide a menos de ~0.2 m: pegado a una caja,
    # tras girar en el sitio la falda decia "9.99 m libres" hacia ella y el robot volvia a apuntarle (2 dic
    # 123815). Al confirmar un obstaculo se guardan sus puntos (en odom) --mem-obst-s segundos.
    def _recordar_obstaculo(self, pose, direccion, libre):
        if self.a.mem_obst_s <= 0 or self.k < 1:          # solo despues de P4 (antes funcionaba: no se toca)
            return
        ahora = time.monotonic()
        nuevos = []
        if self.falda is not None:
            for x, y, _ in self.falda.puntos():
                if math.hypot(x, y) < 0.8 and x > -0.1:
                    nuevos.append(a_global(pose, (x, y)))
        if not nuevos:                                     # solo el IR (o el TF ciego): un punto delante
            d = config.ROBOT_LARGO_M / 2 + max(0.03, min(libre, 0.4) if libre != math.inf else 0.05)
            nuevos.append(a_global(pose, (d * math.cos(direccion), d * math.sin(direccion))))
        mem = [m for m in getattr(self, "_mem_obst", []) if ahora - m[0] < self.a.mem_obst_s]
        mem += [(ahora, x, y) for x, y in nuevos]
        self._mem_obst = mem[-300:]

    def _libre_mem(self, pose, direccion):
        mem = getattr(self, "_mem_obst", None)
        if not mem:
            return math.inf
        ahora = time.monotonic()
        self._mem_obst = mem = [m for m in mem if ahora - m[0] < self.a.mem_obst_s]
        c, s = math.cos(direccion), math.sin(direccion)
        borde = abs(c) * config.ROBOT_LARGO_M / 2 + abs(s) * config.ROBOT_ANCHO_M / 2
        ancho = config.ROBOT_ANCHO_M + 0.06
        libre = math.inf
        for _, gx, gy in mem:
            x, y = a_local(pose, (gx, gy))
            a, b = c * x + s * y, -s * x + c * y
            if a > 0 and abs(b) <= ancho / 2:
                libre = min(libre, a - borde)
        return libre

    def _libre_real(self, pose, direccion):
        """Cerca de la puerta objetivo el IR frontal (KY-032) ve los conos de la puerta: no cuenta como
        obstaculo (los conos ya se ignoran en el TF-Luna)."""
        if self.puerta is not None and self.estado in ("ACERCARSE", "ALINEAR", "ATRAVESAR") \
                and math.dist(pose[:2], self.puerta["c"]) < self.a.d_puerta_cerca:
            return self.falda.pasillo(direccion, ignorar=self._ignorar(pose)) if self.falda is not None else math.inf
        return min(super()._libre(pose, direccion), self._libre_mem(pose, direccion))

    def _vigilar(self, ahora, pose):
        if self.estado in ("ALINEAR", "REUBICAR", "PAREJA"):   # correcciones chicas / con tope propio: no ESCAPAR
            self._avance = (ahora, self.odom.recorrido)
            return
        return super()._vigilar(ahora, pose)

    def _a_cono(self, c, pose, motivo):
        if self.k == 1 and self.a.pareja and not any(math.dist(c, q) < 0.5 for q in self._parejas_probadas):
            return self._a_pareja(c, pose, motivo)
        self.inicial, self._giro_pend = False, None
        p = self._puerta_de_un_cono(c, pose)
        if p is not None:                                  # un solo cono de la puerta buscada: la puerta se deduce
            self.reg.evento("ADENTRO un cono de %s a %.2f m: deduzco la puerta (centro %.2f m al %s del cono)" % (
                self._objetivo(), math.dist(pose[:2], c), config.CONO_SEPARACION_M / 2, p["lado"]))
            return self._a_puerta(p, pose, "(deducida de un cono %s)" % motivo)
        return super()._a_cono(c, pose, motivo)

    def _puerta_de_un_cono(self, c, pose):
        """Con el croquis: si el cono esta cerca de la puerta buscada, la puerta es ese cono y otro a 0.635 m
        sobre la linea de la puerta (perpendicular a su normal del croquis), del lado del centro esperado.
        Asi el robot va al punto de alineacion FRENTE a la puerta, ve los dos conos y corrige, en vez de ir
        derecho al cono (se pegaba a el y barria buscando la pareja)."""
        if self.a.sin_mapa or self.a.cono_solo or self.k >= 2 or not self.esperado:
            return None
        nombre = self._objetivo()
        e = self.esperado.get(nombre)
        if e is None or math.dist(c, e) > self.a.radio_cono_puerta:
            return None
        u = envolver(next(p.rumbo for p in mapa.PUERTAS if p.nombre == nombre) + self.dth)
        lx, ly = -math.sin(u), math.cos(u)                  # direccion de la linea de la puerta
        h = config.CONO_SEPARACION_M / 2
        cands = [((c[0] + k * h * lx, c[1] + k * h * ly), k) for k in (1, -1)]
        centro, k = min(cands, key=lambda t: math.dist(t[0], e))
        # la normal apunta a donde va el robot (lejos de el)
        if (centro[0] - pose[0]) * math.cos(u) + (centro[1] - pose[1]) * math.sin(u) < 0:
            u = envolver(u + math.pi)
        otro = (c[0] + 2 * k * h * lx, c[1] + 2 * k * h * ly)
        return {"c": centro, "u": u, "conos": [c, otro], "t": time.monotonic(), "deducida": True,
                "lado": "izquierdo" if a_local(pose, centro)[1] > a_local(pose, c)[1] else "derecho"}

    # ------------------------------------------------------------ puerta: no soltarla y alinearse
    def _geo(self, pose):
        """(avance, lateral, rel, d_c) del robot respecto de la puerta actual."""
        q = self.puerta
        ux, uy = math.cos(q["u"]), math.sin(q["u"])
        dx, dy = pose[0] - q["c"][0], pose[1] - q["c"][1]
        return (dx * ux + dy * uy, -dx * uy + dy * ux, envolver(q["u"] - pose[2]), math.hypot(dx, dy))

    def _acercarse(self, ahora, pose, puertas, hubo):
        """Igual que explorar_aula, pero una puerta ya confirmada NO se suelta si la camara deja de
        verla: sigue hacia donde quedo (odometria) mientras este a menos de --d-memoria."""
        q = self.puerta
        if self.cono is None and q is not None and ahora - q["t"] > self.a.perdido_s:
            d_c = self._geo(pose)[3]
            if d_c < self.a.d_memoria:
                q["t"] = ahora - 0.5 * self.a.perdido_s
                if not self._memoria_avisada:
                    self._memoria_avisada = True
                    self.reg.evento("ADENTRO deje de ver la puerta a %.2f m: sigo hacia ella por odometria" % d_c)
        if self.a.holonomico:
            return super()._acercarse(ahora, pose, puertas, hubo)
        if self.cono is not None:                          # cono suelto: lo de siempre, sin lateral
            super()._acercarse(ahora, pose, puertas, hubo)
            if self.estado == "ACERCARSE" and self.cono is not None:
                vx, vy, wz = self.cmd
                self.cmd = (math.hypot(vx, vy) if vx > 0 else vx, 0.0, wz)
            return
        return self._acercarse_dif(ahora, pose, puertas, hubo)

    def _fundir(self, puertas):
        """Como siempre, y anota cuando la camara vio de verdad la puerta (q["t"] tambien lo mueve la
        memoria)."""
        q = self.puerta
        t0 = q["t"] if q else None
        super()._fundir(puertas)
        if q is not None and q["t"] != t0:
            self._visto = time.monotonic()

    def _acercarse_dif(self, ahora, pose, puertas, hubo):
        """ACERCARSE sin lateral: apunta al punto de alineacion (--d-aprox delante del centro, sobre la
        normal) y avanza de frente; si queda a mas de 35 grados gira en el sitio. Las transiciones son
        las de explorar_aula (perdida, tope de tiempo, ATRAVESAR -> ALINEAR)."""
        self._fundir(puertas)
        q = self.puerta
        c_loc = a_local(pose, q["c"])
        d_c = math.hypot(*c_loc)
        if ahora - q["t"] > self.a.perdido_s and d_c > self.a.d_compromiso:
            return self._a_buscar("(perdi la puerta a %.2f m)" % d_c, pose)
        if ahora - self.t_estado > self.a.alinear_s:
            return self._a_buscar("(%.0f s acercandose)" % self.a.alinear_s, pose)
        avance, lateral, rel, _ = self._geo(pose)
        # de cerca y sin verla: los dos conos ya no entran en el cuadro; retroceder y mirar desde lejos
        if (self.a.reubicar and not self._alineada and 0.5 < d_c < self.a.d_reubicar
                and ahora - self._visto > self.a.visto_s and self._reubicaciones < self.a.reubicar_max):
            return self._a_reubicar(pose, "deje de verla a %.2f m (hace %.1f s)" % (d_c, ahora - self._visto))
        ux, uy = math.cos(q["u"]), math.sin(q["u"])
        punto = (q["c"][0] - self.a.d_aprox * ux, q["c"][1] - self.a.d_aprox * uy)
        ex, ey = a_local(pose, punto)
        e = math.hypot(ex, ey)
        eth = rel if d_c < self.a.d_aprox + 0.15 else math.atan2(c_loc[1], c_loc[0])
        listo = e < self.a.tol_pos and abs(eth) < math.radians(self.a.tol_rumbo)
        comprometido = d_c < self.a.d_compromiso and abs(lateral) < 0.25 and abs(rel) < math.radians(40)
        if listo or comprometido or avance > -0.15:
            return self.cambiar("ATRAVESAR", "%s (%.2f m del centro, lateral %+.2f, %+.0f grados)" % (
                "alineado" if listo else "comprometido", d_c, lateral, math.degrees(rel)))
        rumbo = math.atan2(ey, ex) if e > 0.30 else math.atan2(c_loc[1], c_loc[0])
        if abs(rumbo) > math.radians(35):
            self.cmd = (0.0, 0.0, self._w(rumbo))
            self.nota = "puerta: girando %+.0f grados hacia el punto (%.2f m)" % (math.degrees(rumbo), e)
            return
        if self._bloqueado(pose, 0.0):
            return
        v = max(self.a.v_lenta, min(self.a.vel, self.a.k_pos * e))
        self.cmd = (v, 0.0, CP.saturar(self.a.k_rumbo * rumbo, config.W_MAX))
        self.nota = "puerta: %.2f m del punto, %+.0f grados" % (e, math.degrees(rumbo))

    def _w(self, err):
        """Giro en el sitio hacia err (rad): minimo --w-alinear-min (debajo no arranca), maximo 1.5 rad/s."""
        return math.copysign(max(self.a.w_alinear_min, min(1.5, self.a.k_rumbo * abs(err))), err)

    # ------------------------------------------------------------ REUBICAR: atras, mirar desde lejos
    def _a_reubicar(self, pose, motivo):
        self._reubicaciones += 1
        self._ev = None
        self._ru = {"sub": "atras", "t0": time.monotonic(), "obs": [], "r0": self.odom.recorrido}
        self._foto("reubicar")
        return self.cambiar("REUBICAR", "%s: retrocedo a %.1f m y miro (vez %d)" % (
            motivo, self.a.d_reubicar, self._reubicaciones))

    def _reubicar(self, ahora, pose, puertas, hubo):
        ru, q = self._ru, self.puerta
        if q is None:
            return self._a_buscar("(reubicar sin puerta)", pose)
        lx, ly = a_local(pose, q["c"])
        d_c, b = math.hypot(lx, ly), math.atan2(ly, lx)
        t = ahora - ru["t0"]
        if ru["sub"] == "atras":
            atras = getattr(self.perc, "ir_trasero", False)
            if d_c >= self.a.d_reubicar or t > 4.0 or atras or self.odom.recorrido - ru["r0"] > 1.0:
                ru.update(sub="girar", t0=ahora)
                return
            self.cmd = (-max(self.a.v_lenta, self.a.v_alinear_min), 0.0, CP.saturar(self.a.k_rumbo * b, 1.0))
            self.nota = "reubicar: atras, puerta a %.2f m" % d_c
            return
        if ru["sub"] == "girar":
            if abs(b) < math.radians(8) or t > 3.0:
                ru.update(sub="mirar", t0=ahora, obs=[])
                return
            self.cmd = (0.0, 0.0, self._w(b))
            self.nota = "reubicar: de frente a la puerta (%+.0f grados)" % math.degrees(b)
            return
        # mirar quieto
        self.cmd = (0.0, 0.0, 0.0)
        if t < self.a.asentar_s:
            return
        if hubo and puertas:
            p = min(puertas, key=lambda p: math.dist(p["c"], q["c"]))
            if math.dist(p["c"], q["c"]) < 0.7:
                ru["obs"].append(p)
        self.nota = "reubicar: mirando (%d cuadros)" % len(ru["obs"])
        if t < self.a.asentar_s + max(1.0, self.a.mirar_s):
            return
        if ru["obs"]:
            n = len(ru["obs"])
            c = (sum(p["c"][0] for p in ru["obs"]) / n, sum(p["c"][1] for p in ru["obs"]) / n)
            u = math.atan2(sum(math.sin(p["u"]) for p in ru["obs"]), sum(math.cos(p["u"]) for p in ru["obs"]))
            mov = math.dist(c, q["c"])
            q["c"] = (q["c"][0] + 0.8 * (c[0] - q["c"][0]), q["c"][1] + 0.8 * (c[1] - q["c"][1]))
            q["u"] = envolver(q["u"] + 0.8 * envolver(u - q["u"]))
            q["t"] = self._visto = ahora
            self.reg.evento("ADENTRO reubicar: vi la puerta (%d cuadros), la corro %.2f m" % (n, mov))
        else:
            q["t"] = ahora
            self._visto = ahora                            # no repetir enseguida; sigue por memoria
            self.reg.evento("ADENTRO reubicar: no la vi desde %.2f m; sigo con la memoria" % d_c)
        self._alineada = False
        self._mem = self.puerta
        return self.cambiar("ACERCARSE", "puerta %d tras reubicar a %.2f m" % (len(self.cruzadas) + 1, d_c))

    # ------------------------------------------------------------ esquive: atras, de lado, recto, buscar
    def _evitar(self, ahora, pose, puertas, hubo):
        """Obstaculo al frente: 1) ATRAS --d-atras (muy poco), 2) DE LADO (90 grados, el lado mas libre)
        hasta que al frente deje de detectar algo, 3) RECTO --d-pasar por el rumbo que traia, 4) BUSCAR
        mirando hacia la puerta o cono que llevaba. Si de un lado no hay lugar prueba el otro; sin salida
        por ningun lado: ESCAPAR. --esquive-viejo deja el de explorar_aula (diagonal y retoma)."""
        if not self.a.holonomico:
            return self._desvio(ahora, pose, puertas, hubo)
        if self.a.esquive_viejo:
            return super()._evitar(ahora, pose, puertas, hubo)
        if self.puerta:
            self._fundir(puertas)
        ev = getattr(self, "_ev", None)
        if ev is None or ev["t_estado"] != self.t_estado:     # recien entrado a EVITAR
            meta = self.puerta["c"] if self.puerta else (self.cono["c"] if self.cono else None)
            ev = self._ev = {"t_estado": self.t_estado, "fase": "atras", "r0": self.odom.recorrido, "t0": ahora,
                             "yaw": pose[2], "meta": meta, "libres": 0, "probados": 0}
            self.reg.evento("ADENTRO esquive: atras, %s, recto" % ("izquierda" if self._lado > 0 else "derecha"))
        hecho = self.odom.recorrido - ev["r0"]
        v = self.a.v_evitar
        rel = envolver(ev["yaw"] - pose[2])
        wz = CP.saturar(self.a.k_rumbo * rel, 1.0)             # sin girar: mantiene el rumbo que traia
        if ev["fase"] == "atras":
            if hecho >= self.a.d_atras or ahora - ev["t0"] > 2.0:
                ev.update(fase="lado", r0=self.odom.recorrido, t0=ahora)
                return
            self.cmd = (-v, 0.0, wz)
            self.nota = "esquive: atras %.2f m" % hecho
            return
        if ev["fase"] == "lado":
            lado = math.copysign(math.pi / 2, self._lado)
            if self._libre(pose, lado) < 0.12 or hecho > self.a.max_lateral:     # no hay lugar: el otro lado
                if ev["probados"] >= 1:
                    return self._a_escapar("esquive sin salida por ningun lado", pose)
                ev["probados"] += 1
                self._lado = -self._lado
                ev.update(r0=self.odom.recorrido, t0=ahora, libres=0)
                self.reg.evento("ADENTRO esquive: ese lado no da, pruebo el otro")
                return
            frente = self._libre(pose, rel)
            ev["libres"] = ev["libres"] + 1 if frente >= self.a.d_obst + 0.15 else 0
            if ev["libres"] >= 3 and hecho >= 0.05:            # ya no lo detecta al frente (3 lecturas)
                ev.update(fase="recto", r0=self.odom.recorrido, t0=ahora)
                return
            self.cmd = (0.0, math.copysign(v, self._lado), wz)
            self.nota = "esquive: de lado %.2f m, frente libre %.2f m" % (hecho, min(frente, 9.99))
            return
        # recto
        frente = self._libre(pose, rel)
        if frente < self.a.d_obst:                              # otra vez algo: de nuevo atras y de lado
            ev.update(fase="atras", r0=self.odom.recorrido, t0=ahora, libres=0)
            return
        if hecho >= self.a.d_pasar or ahora - ev["t0"] > 4.0:
            self._ev = None
            meta = ev["meta"]
            if self.puerta is not None and self._previo == "ATRAVESAR":     # esquivo a mitad del cruce: lo termina
                return self._retomar(pose, "(esquive en el cruce: sigo cruzando)")
            self._a_buscar("(esquive: %.2f m recto)" % hecho, pose)
            if meta is not None and self.estado == "BUSCAR":    # busca primero hacia lo que llevaba
                self.yaw0 = math.atan2(meta[1] - pose[1], meta[0] - pose[0])
            return
        self.cmd = (self.a.v_explorar, 0.0, wz)
        self.nota = "esquive: recto %.2f / %.2f m" % (hecho, self.a.d_pasar)

    # ------------------------------------------------------------ EVITAR sin lateral: desvio
    def _bloqueado(self, pose, direccion):
        """Filtro: un punto suelto de la falda (piso pulido, ruido del Sharp, desfase del barrido) ya no
        dispara EVITAR. Hace falta --obst-n lecturas seguidas bajo --d-obst (mientras tanto _frenar baja
        a --v-lenta) o una sola bajo --d-critico."""
        if self.a.holonomico:
            return super()._bloqueado(pose, direccion)
        libre = self._libre(pose, direccion)
        if libre >= self.a.d_obst:
            self._obst_n = 0
            return False
        self._obst_n += 1
        if self._obst_n < self.a.obst_n and libre >= self.a.d_critico:
            return False
        n, self._obst_n = self._obst_n, 0
        self._recordar_obstaculo(pose, direccion, libre)
        self.cmd = (0.0, 0.0, 0.0)
        self.esquives += 1
        if self.esquives > self.a.max_evitar:
            meta = self._meta()
            if meta is not None:
                self.ignoradas.append((meta, time.monotonic() + self.a.olvido_s))
            return self._a_escapar("%d esquives para el mismo objetivo: lo dejo %.0f s y exploro" % (
                self.esquives - 1, self.a.olvido_s), pose)
        self._previo = self.estado
        # pegado (< --d-critico): primero atras; girar en el sitio con la esquina tocando lo traba
        # (2 dic 102158: caja a 0.01 m, giro -20 y 4 s atascado)
        self._ev = {"fase": "atras" if libre < self.a.d_critico else "elegir", "atras": 0,
                    "t0": time.monotonic(), "r0": self.odom.recorrido}
        self._foto("obstaculo")
        self.cambiar("EVITAR", "algo a %.2f m (%d lecturas) -> desvio" % (libre, n))
        return True

    def _meta(self):
        if self.puerta:
            return self.puerta["c"]
        if self.cono:
            return self.cono["c"]
        if self._previo == "IR_ARUCO" and self.marcador is not None:
            return self.marcador["c"]
        if self._previo == "AVANZAR_B":
            return getattr(self, "_meta_av", None)
        return None

    def _rumbo_desvio(self, pose):
        """Rumbo (odom) libre mas cercano al objetivo: +-20, 35, 50, 65 grados respecto de la direccion al
        objetivo (o del frente), solo dentro de lo que ve la falda (+-70 del frente). Primero el lado del
        desvio anterior (no zigzaguear); a igual angulo, el lado con mas espacio."""
        meta = self._meta()
        b = 0.0
        if meta is not None:
            mx, my = a_local(pose, meta)
            b = math.atan2(my, mx)
        opciones = []
        pref = {"der": -1, "izq": 1}.get(self.a.lado_desvio, 0) if self.k >= 1 else 0
        for off in (20, 35, 50, 65):
            for lado in (1, -1):
                d = b + lado * math.radians(off)
                if abs(d) > math.radians(70):
                    continue
                libre = self._libre(pose, d)
                if libre >= self.a.d_libre_desvio:
                    # lado preferido (2 dic: el profesor deja mas espacio a la derecha de los obstaculos): el otro lado
                    # cuenta --castigo-lado grados de mas; solo gana si por el preferido hay que desviarse mucho mas
                    costo = off + (self.a.castigo_lado if pref and lado != pref else 0)
                    opciones.append((costo, 0 if lado == self._lado_desvio else 1, -min(libre, 3.0), lado, d, off))
        if not opciones:
            return None
        _, _, _, lado, d, off = min(opciones)
        self._lado_desvio = lado
        return envolver(pose[2] + d), off * lado

    def _desvio(self, ahora, pose, puertas, hubo):
        """elegir -> girar -> pasar -> vuelve a lo que hacia. Sin rumbo libre: atras y elegir de nuevo."""
        if self.puerta:
            self._fundir(puertas)
        ev = self._ev
        if ev is None:
            ev = self._ev = {"fase": "elegir", "atras": 0, "t0": ahora, "r0": self.odom.recorrido}
        t, hecho = ahora - ev["t0"], self.odom.recorrido - ev["r0"]
        if ev["fase"] == "elegir" and self._puede_lateral() and not ev.get("lat_hecho"):
            ev["lat_hecho"] = True
            der, izq = self._libre(pose, -math.pi / 2), self._libre(pose, math.pi / 2)
            lado = -1 if der >= 0.40 else (1 if izq >= 0.40 else 0)
            if lado and self.a.lado_desvio == "izq" and izq >= 0.40:
                lado = 1
            # el obstaculo claramente de un lado del frente: correrse al otro (menos camino; 2 dic 134125 en P5
            # se corria a la derecha hacia la caja y el cono derecho)
            yc = self._centro_obstaculo(pose)
            if yc is not None and abs(yc) > 0.06:
                otro = 1 if yc < 0 else -1
                if (izq if otro > 0 else der) >= 0.40:
                    lado = otro
            if lado:
                ev.update(fase="lado", lado=lado, t0=ahora, p0=pose[:2], th0=pose[2], libre_en=None)
                self.reg.evento("ADENTRO desvio LATERAL a la %s (PWM %d; libre der %.2f, izq %.2f)" % (
                    "derecha" if lado < 0 else "izquierda", self.a.pwm_lateral, min(der, 9.99), min(izq, 9.99)))
                return
        if ev["fase"] == "lado":
            return self._desvio_lateral(ahora, pose, ev)
        if ev["fase"] == "elegir":
            ev["elegidos"] = ev.get("elegidos", 0) + 1
            r = self._rumbo_desvio(pose) if ev["elegidos"] <= 3 else None     # 3 rumbos sin avanzar: atras
            if r is None:
                ev["elegidos"] = 0
                if ev["atras"] >= 2:
                    self._ev = None
                    return self._a_escapar("desvio sin rumbo libre", pose)
                ev.update(fase="atras", t0=ahora, r0=self.odom.recorrido, atras=ev["atras"] + 1)
                self.reg.evento("ADENTRO desvio: nada libre, retrocedo %.2f m (vez %d)" % (self.a.d_atras_desvio, ev["atras"]))
                return
            ev.update(fase="girar", rumbo=r[0], t0=ahora)
            self.reg.evento("ADENTRO desvio %+.0f grados respecto del objetivo" % r[1])
            return
        if ev["fase"] == "atras":
            if hecho >= self.a.d_atras_desvio or t > 2.0 or getattr(self.perc, "ir_trasero", False):
                if ev["atras"] == 0:
                    self.reg.evento("ADENTRO desvio: estaba pegado, retrocedi %.2f m antes de elegir" % hecho)
                ev.update(fase="elegir", t0=ahora, r0=self.odom.recorrido)
                return
            self.cmd = (-self.a.v_desvio, 0.0, 0.0)
            self.nota = "desvio: atras %.2f m" % hecho
            return
        err = envolver(ev["rumbo"] - pose[2])
        if ev["fase"] == "girar":
            if abs(err) < math.radians(6) or t > 3.0:
                ev.update(fase="pasar", t0=ahora, r0=self.odom.recorrido, n=0)
                return
            self.cmd = (0.0, 0.0, self._w(err))
            self.nota = "desvio: girando %+.0f grados" % math.degrees(err)
            return
        # pasar: avanza por el rumbo libre hasta que el camino al objetivo queda libre
        frente = self._libre(pose, err)                    # por el rumbo elegido (el que se esta siguiendo)
        if hecho > 0.10:
            ev["elegidos"] = 0
        ev["n"] = ev["n"] + 1 if frente < self.a.d_obst else 0
        if ev["n"] >= self.a.obst_n or frente < self.a.d_critico:
            ev.update(fase="elegir", t0=ahora, r0=self.odom.recorrido)
            return
        meta = self._meta()
        if meta is not None and hecho >= 0.12:
            lx, ly = a_local(pose, meta)
            dm = math.hypot(lx, ly)
            if self._libre(pose, math.atan2(ly, lx)) >= min(0.8, max(0.3, dm - 0.35)):
                return self._fin_desvio(pose, "camino al objetivo libre tras %.2f m" % hecho)
        if hecho >= self.a.desvio_max or t > 5.0:
            return self._fin_desvio(pose, "%.2f m de desvio" % hecho)
        self.cmd = (self.a.v_desvio, 0.0, CP.saturar(self.a.k_rumbo * err, 1.5))
        self.nota = "desvio: %.2f / %.2f m, frente %.2f m" % (hecho, self.a.desvio_max, min(frente, 9.99))

    # ------------------------------------------------------------ lateral en lazo abierto (despues de P4)
    # 2 dic 13:05: con PWM directo a 255 (teleop con PWM directo, potencia 9) el robot SI se desplaza de lado; con el
    # PI (comando V) no, porque I_TERM_MAX deja la rueda trabada en ~210. Sin tocar el firmware: el desvio de lado
    # manda el comando P (PWM directo) con la mezcla mecanum y corrige el rumbo con la misma mezcla.
    def _puede_lateral(self):
        return self.a.lateral_p4 and self.a.lateral_desde <= self.k <= 1 and not self.a.holonomico   # (k 0 = antes de P4)

    def _pwm_mezcla(self, vx, vy, wz):
        w = [vx - vy - wz, vx + vy + wz, vx + vy - wz, vx - vy + wz]
        m = max(abs(v) for v in w)
        return [0, 0, 0, 0] if m < 1e-9 else [int(round(self.a.pwm_lateral * v / m)) for v in w]

    def _centro_obstaculo(self, pose):
        """Lateral medio (marco robot, + izquierda) de lo que hay delante (falda + memoria), o None."""
        pts = []
        if self.falda is not None:
            pts += [(x, y) for x, y, _ in self.falda.puntos()]
        pts += [a_local(pose, (gx, gy)) for _, gx, gy in getattr(self, "_mem_obst", [])]
        ign = self._ignorar(pose)
        ys = [y for x, y in pts if 0.0 < x < 0.9 and abs(y) < 0.45
              and not any(math.hypot(x - ix, y - iy) < r for ix, iy, r in ign)]
        return sum(ys) / len(ys) if ys else None

    def _desvio_lateral(self, ahora, pose, ev):
        """De lado hasta que el frente queda libre (+ margen); el rumbo se mantiene. Si no se mueve, desvio normal."""
        movido = math.dist(pose[:2], ev["p0"])
        t = ahora - ev["t0"]
        frente = self._libre(pose, 0.0)
        if t > 1.2 and movido < 0.03:                      # no arranco de lado: desvio diferencial de siempre
            self.reg.evento("ADENTRO desvio lateral: no se movio; giro y avanzo como antes")
            ev.update(fase="elegir", t0=ahora, r0=self.odom.recorrido)
            return
        if self._libre(pose, ev["lado"] * math.pi / 2) < 0.12:
            self.reg.evento("ADENTRO desvio lateral: tapado de ese lado tras %.2f m" % movido)
            ev.update(fase="elegir", t0=ahora, r0=self.odom.recorrido)
            return
        if frente >= self.a.d_obst + 0.30 and movido >= 0.10:
            if ev["libre_en"] is None:
                ev["libre_en"] = movido
            if movido >= ev["libre_en"] + self.a.margen_lateral:
                self._linea_pausa = self.odom.recorrido + 0.8      # no volver a la recta hasta pasar el obstaculo
                return self._fin_desvio(pose, "de lado %.2f m, frente libre" % movido)
        elif movido >= self.a.lateral_max_p4 or t > 5.0:
            self.reg.evento("ADENTRO desvio lateral: %.2f m sin liberar el frente; giro y avanzo" % movido)
            ev.update(fase="elegir", t0=ahora, r0=self.odom.recorrido)
            return
        err = envolver(ev["th0"] - pose[2])
        self._pwm = self._pwm_mezcla(0.0, float(ev["lado"]), CP.saturar(1.5 * err, 0.35))
        self.cmd = (0.0, 0.0, 0.0)
        self.nota = "desvio de lado %s %.2f m, frente %.2f m" % ("der" if ev["lado"] < 0 else "izq", movido, min(frente, 9.99))

    def _fin_desvio(self, pose, motivo):
        self._ev = None
        if self._previo == "IR_ARUCO" and self.marcador is not None:
            return self.cambiar("IR_ARUCO", "(%s)" % motivo)
        if self.puerta or self.cono:
            if self.puerta:
                self.puerta["t"] = time.monotonic()
                if self._previo == "ATRAVESAR" and self._geo(pose)[0] > -0.25:
                    return self.cambiar("ATRAVESAR", "(%s: sigo cruzando)" % motivo)
                self._alineada = False                     # corrido por el desvio: alinear de nuevo
            else:
                self.cono["t"] = time.monotonic()
            return self.cambiar("ACERCARSE", "(%s)" % motivo)
        if self._previo == "AVANZAR_B":                    # explorando: sigue por el mismo rumbo, ya corrido de lado
            self._r0 = self.odom.recorrido
            return self.cambiar("AVANZAR_B", "(%s: sigo explorando)" % motivo)
        return self._a_buscar("(%s)" % motivo, pose)

    def _a_escapar(self, motivo, pose):
        """ESCAPAR de explorar_aula sin su fase lateral (no arranca) ni la reversa a ciegas (justo despues
        de P3 la pared queda detras; el IR trasero es lo unico que mira atras): gira en el sitio al lado mas
        libre (180 si todo el frente esta tapado) y vuelve a BUSCAR / a la puerta."""
        self._recordar_obstaculo(pose, 0.0, self._libre_real(pose, 0.0))
        r = super()._a_escapar(motivo, pose)
        if not self.a.holonomico and self._esc is not None:
            self._esc["fase"] = "girar"
        return r

    def _atravesar(self, ahora, pose, puertas, hubo):
        """Cruce por ODOMETRIA (no por la vista): al entrar calcula cuanto le falta para dejar el centro de
        la puerta --d-salida atras (lo que el robot necesita para girar sin tocar los conos) y avanza
        recto exactamente eso, con el rumbo de la puerta. Dentro de la puerta los conos ya no se ven: no
        se para a corregir de lado (eso ya lo hizo ALINEAR), solo una correccion suave."""
        if self.a.cruce_viejo:
            return super()._atravesar(ahora, pose, puertas, hubo)
        q = self.puerta
        avance, lateral, rel, _ = self._geo(pose)
        cr = getattr(self, "_cr", None)
        if cr is None or cr["t_estado"] != self.t_estado:
            cr = self._cr = {"t_estado": self.t_estado, "r0": self.odom.recorrido,
                             "falta": max(0.0, -avance) + self.a.d_salida, "yaw": q["u"]}
            self.reg.evento("ADENTRO cruzando: %.2f m por odometria (centro a %.2f m, lateral %+.2f)" % (
                cr["falta"], max(0.0, -avance), lateral))
        if avance < -0.35:                                # aun se ven los conos: la vista corrige la puerta
            self._fundir(puertas)
            avance, lateral, rel, _ = self._geo(pose)
            cr["yaw"] = q["u"]
        hecho = self.odom.recorrido - cr["r0"]
        if hecho >= cr["falta"] or ahora - self.t_estado > self.a.cruzar_s:
            self._cr = None
            self.cruzadas.append(q["c"])
            self.reg.evento("Puerta %d cruzada (%.2f m recorridos, desvio lateral %.2f m)" % (len(self.cruzadas), hecho, lateral))
            self._r0 = self.odom.recorrido
            return self.cambiar("AVANZAR", "cruce la puerta %d" % len(self.cruzadas))
        if self.a.holonomico:
            rel = envolver(cr["yaw"] - pose[2])
            v_lat = CP.saturar(-self.a.k_pos * lateral, 0.10) if abs(lateral) > 0.04 and avance < 0.0 else 0.0
            v_f = self.a.v_cruce
            c, s = math.cos(rel), math.sin(rel)
            vx, vy = c * v_f - s * v_lat, s * v_f + c * v_lat
        else:                                             # sin lateral: el corrido se corrige con el rumbo
            corr = CP.saturar(math.atan2(-lateral, 0.6), math.radians(12)) if abs(lateral) > 0.03 and avance < 0.0 else 0.0
            rel = envolver(cr["yaw"] + corr - pose[2])
            vx, vy = self.a.v_cruce, 0.0
        if self._bloqueado(pose, math.atan2(vy, vx)):
            return
        self.cmd = (vx, vy, CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "cruzando %.2f / %.2f m, lateral %+.2f m" % (hecho, cr["falta"], lateral)

    def cambiar(self, estado, motivo=""):
        """Antes de ATRAVESAR una puerta, ALINEAR: quieto frente a ella, centrado y de frente."""
        if (estado == "ATRAVESAR" and self.estado == "ACERCARSE" and self.puerta is not None
                and self.a.alinear and not self._alineada):
            avance = self._geo(self.odom.pose_odom())[0]
            if avance < -0.25:                                # (si ya esta metido en la puerta, ATRAVESAR centra solo)
                self._al = {"sub": "mover", "t": time.monotonic(), "vueltas": 0, "obs": []}
                return super().cambiar("ALINEAR", motivo + " -> me alineo antes de cruzar")
        return super().cambiar(estado, motivo)

    def _alinear(self, ahora, pose, puertas, hubo):
        """1) mover: al punto --d-aprox delante del centro, sobre la normal, de frente (mecanum: avanza,
        se corre de lado y gira a la vez). 2) mirar: quieto, promedia la puerta y si quedo corrido vuelve
        a 1 (hasta 2 veces). 3) ATRAVESAR."""
        al, q = self._al, self.puerta
        avance, lateral, rel, _ = self._geo(pose)
        tol_lat, tol_rel = self.a.tol_lateral, math.radians(self.a.tol_alinear)
        if al["sub"] in ("ir", "retro", "orientar"):
            return self._alinear_dif(ahora, pose, al, avance, lateral, rel, tol_lat, tol_rel)
        if al["sub"] == "mover" and not self.a.holonomico:
            al.update(sub="ir", t_mov=ahora, p0=pose)
            return self._alinear_dif(ahora, pose, al, avance, lateral, rel, tol_lat, tol_rel)
        if al["sub"] == "mover":
            listo = abs(lateral) < tol_lat and abs(rel) < tol_rel
            al.setdefault("p0", pose)
            if listo or ahora - al["t"] > self.a.alinear_max_s:
                p0 = al.pop("p0")
                se_movio = math.dist(p0[:2], pose[:2]) > 0.03 or abs(envolver(p0[2] - pose[2])) > math.radians(3)
                al.update(sub="mirar", t=ahora, obs=[], se_movio=se_movio)
                self.cmd = (0.0, 0.0, 0.0)
                return
            ux, uy = math.cos(q["u"]), math.sin(q["u"])
            e_av = -self.a.d_aprox - avance
            v_av = CP.saturar(self.a.k_pos * e_av, self.a.v_alinear) if abs(e_av) > 0.10 else 0.0
            v_lat = CP.saturar(-self.a.k_pos * lateral, self.a.v_alinear) if abs(lateral) >= 0.5 * tol_lat else 0.0
            wx, wy = ux * v_av - uy * v_lat, uy * v_av + ux * v_lat
            # si en 0.5 s no se movio, empuja mas (hasta x1.6): sobre todo de lado las ruedas mecanum piden mas
            if "p_ult" not in al or math.dist(al["p_ult"][:2], pose[:2]) > 0.01 \
                    or abs(envolver(al["p_ult"][2] - pose[2])) > math.radians(1.5):
                al["p_ult"], al["t_ult"] = pose, ahora
            quieto = ahora - al["t_ult"]
            v_min = self.a.v_alinear_min * (1.0 + min(0.6, 0.6 * max(0.0, quieto - 0.5)))
            n = math.hypot(wx, wy)
            if 0 < n < v_min:                              # abajo de esto las ruedas no arrancan
                wx, wy = wx * v_min / n, wy * v_min / n
            c, s = math.cos(pose[2]), math.sin(pose[2])
            wz = math.copysign(max(self.a.w_alinear_min, min(1.5, abs(self.a.k_rumbo * rel))), rel) \
                if abs(rel) >= 0.5 * tol_rel else 0.0
            self.cmd = (c * wx + s * wy, -s * wx + c * wy, wz)
            self.nota = "alineando: lateral %+.2f m, %+.0f grados, %.2f m antes" % (lateral, math.degrees(rel), -avance)
            return
        # mirar
        self.cmd = (0.0, 0.0, 0.0)
        if ahora - al["t"] < self.a.asentar_s:
            self.nota = "quieto"
            return
        if hubo and puertas:
            p = min(puertas, key=lambda p: math.dist(p["c"], q["c"]))
            if math.dist(p["c"], q["c"]) < 0.4:
                al["obs"].append(p)
        self.nota = "mirando la puerta (%d cuadros), lateral %+.2f m" % (len(al["obs"]), lateral)
        if ahora - al["t"] < self.a.asentar_s + self.a.mirar_s:
            return
        if not al["obs"] and not al.get("extra") and not self.a.holonomico:
            al["extra"] = True                             # ningun cuadro todavia: mira un poco mas
            al["t"] = ahora - self.a.asentar_s
            return
        if al["obs"]:
            n = len(al["obs"])
            c = (sum(p["c"][0] for p in al["obs"]) / n, sum(p["c"][1] for p in al["obs"]) / n)
            u = math.atan2(sum(math.sin(p["u"]) for p in al["obs"]), sum(math.cos(p["u"]) for p in al["obs"]))
            q["c"] = (q["c"][0] + 0.7 * (c[0] - q["c"][0]), q["c"][1] + 0.7 * (c[1] - q["c"][1]))
            q["u"] = envolver(q["u"] + 0.7 * envolver(u - q["u"]))
            q["t"] = ahora
            avance, lateral, rel, _ = self._geo(pose)
        se_movio = al.get("se_movio", True)                # trabado: no insiste, cruza igual
        if (abs(lateral) > 1.6 * tol_lat or abs(rel) > 1.6 * tol_rel) and al["vueltas"] < self.a.alinear_vueltas and se_movio:
            al.update(sub="mover", t=ahora, vueltas=al["vueltas"] + 1)
            self.nota = "vista de cerca: corrijo otra vez"
            return
        # nunca cruzar torcido (2 dic 100447: cruzo P4 a -48 grados al vencer el tope): girar a la normal y mirar
        if not self.a.holonomico and abs(rel) > math.radians(20) and al.get("reorientado", 0) < 2:
            al["reorientado"] = al.get("reorientado", 0) + 1
            al.update(sub="orientar", t=ahora)
            self.nota = "torcido %+.0f grados: giro a la normal antes de cruzar" % math.degrees(rel)
            return
        # compuerta: no cruzar sin haber visto la puerta ni muy corrido (empujaba el cono de P5)
        if self.a.reubicar and self._reubicaciones < self.a.reubicar_max:
            if not al["obs"]:
                return self._a_reubicar(pose, "ALINEAR sin ver la puerta")
            if abs(lateral) > self.a.lat_max_cruce:
                return self._a_reubicar(pose, "ALINEAR corrido %+.2f m" % lateral)
        elif not al["obs"] or abs(lateral) > self.a.lat_max_cruce:
            self.reg.evento("ADENTRO cruzo igual (ya reubique %d veces): lateral %+.2f m, %d cuadros" % (
                self._reubicaciones, lateral, len(al["obs"])))
        self._alineada = True
        return super().cambiar("ATRAVESAR", "alineado (lateral %+.2f m, %+.0f grados, %d cuadros)" % (
            lateral, math.degrees(rel), len(al["obs"])))

    def _alinear_dif(self, ahora, pose, al, avance, lateral, rel, tol_lat, tol_rel):
        """ALINEAR sin lateral. ir: apunta al punto --d-aprox delante del centro y avanza hasta llegar a su
        profundidad; retro: si ese punto queda de lado/atras (muy cerca para converger), retrocede hacia
        --d-aprox + 0.45 m; orientar: gira a la normal. Si al orientar quedo corrido, otra pasada
        (retro + ir). Tope total --alinear-max-s: pasa a mirar igual (la compuerta decide)."""
        q = self.puerta
        ux, uy = math.cos(q["u"]), math.sin(q["u"])
        prof = -avance                                    # distancia al centro a lo largo de la normal
        if ahora - al["t"] > self.a.alinear_max_s:
            return self._alinear_a_mirar(ahora, pose, al, "tope %.0f s" % self.a.alinear_max_s)
        if al["sub"] == "orientar":
            if abs(rel) < tol_rel:
                if abs(lateral) > 1.6 * tol_lat and al.get("pasadas", 0) < 2:
                    al["pasadas"] = al.get("pasadas", 0) + 1
                    al["sub"] = "retro" if prof < self.a.d_aprox + 0.25 else "ir"
                    return
                return self._alinear_a_mirar(ahora, pose, al, "orientado")
            self.cmd = (0.0, 0.0, self._w(rel))
            self.nota = "alineando: girando a la normal %+.0f grados (lateral %+.2f)" % (math.degrees(rel), lateral)
            return
        if al["sub"] == "retro":
            atras = (q["c"][0] - (self.a.d_aprox + 0.45) * ux, q["c"][1] - (self.a.d_aprox + 0.45) * uy)
            ex, ey = a_local(pose, atras)
            if prof >= self.a.d_aprox + 0.40 or getattr(self.perc, "ir_trasero", False):
                al["sub"] = "ir"
                return
            b = envolver(math.atan2(ey, ex) + math.pi)     # el punto queda detras: de espaldas a el
            if abs(b) > math.radians(30):
                self.cmd = (0.0, 0.0, self._w(b))
            else:
                self.cmd = (-self.a.v_alinear_min, 0.0, CP.saturar(self.a.k_rumbo * b, 1.5))
            self.nota = "alineando: retrocedo para entrar derecho (%.2f m del centro)" % prof
            return
        # ir
        if abs(lateral) <= tol_lat and abs(prof - self.a.d_aprox) < 0.15:
            al["sub"] = "orientar"
            return
        punto = (q["c"][0] - self.a.d_aprox * ux, q["c"][1] - self.a.d_aprox * uy)
        ex, ey = a_local(pose, punto)
        if prof <= self.a.d_aprox + 0.03:                   # ya llego a la profundidad: orientarse
            al["sub"] = "orientar"
            return
        b = math.atan2(ey, ex)
        if abs(b) > math.radians(60):                        # punto de lado o atras: no converge
            al["sub"] = "retro"
            return
        if abs(b) > math.radians(25):
            self.cmd = (0.0, 0.0, self._w(b))
        else:
            v = max(self.a.v_alinear_min, min(self.a.v_alinear, self.a.k_pos * math.hypot(ex, ey)))
            self.cmd = (v, 0.0, CP.saturar(self.a.k_rumbo * b, 1.5))
        self.nota = "alineando: al punto %.2f m, lateral %+.2f m" % (math.hypot(ex, ey), lateral)

    def _alinear_a_mirar(self, ahora, pose, al, motivo):
        p0 = al.pop("p0", pose)
        se_movio = math.dist(p0[:2], pose[:2]) > 0.03 or abs(envolver(p0[2] - pose[2])) > math.radians(3)
        al.update(sub="mirar", t=ahora, obs=[], se_movio=se_movio, extra=False)
        self.cmd = (0.0, 0.0, 0.0)
        self.nota = "alineado (%s): miro" % motivo

    def _puerta_cruzada(self, pose):
        n = len(self.cruzadas) - self._n0
        if n <= self.k:
            return
        c = self.cruzadas[-1]
        nombre = OBJETIVOS[self.k]
        if self.esperado and nombre in self.esperado:
            off = (c[0] - self.esperado[nombre][0], c[1] - self.esperado[nombre][1])
            self.reg.evento("ADENTRO %s cruzada a %.2f m de lo esperado: corro el croquis" % (nombre, math.hypot(*off)))
            for k in list(self.esperado):
                if k not in ("P3", nombre):
                    self.esperado[k] = (self.esperado[k][0] + off[0], self.esperado[k][1] + off[1])
        self.k = n
        self._mem, self._mem_intentos = None, 0
        grados = (self.a.giro_p4, self.a.giro_p5)[self.k - 1] if self.k <= 2 else 0.0
        if grados:
            base = self.puerta["u"] if self.puerta else pose[2]      # relativo a la normal de la puerta
            self._giro_pend = (envolver(base + math.radians(grados)), grados)
        if self.verboso:
            print("  %s CRUZADA -> objetivo %s" % (nombre, self._objetivo()), flush=True)
        if self.k >= 2 and self.vision is not None:
            self.vision.buscar_aruco_siempre = True

    def _barrer_desde(self, estado, motivo, yaw0, vistas_deg, alrededor=False, conservar_libres=False):
        """Despues de P5, si al frente no esta el ArUco, avanza hacia el Fin del croquis en vez de barrer
        (el pasillo de P5 al Fin es recto; el barrido igual se hace si esa direccion esta tapada)."""
        if self._sin_barrer() and estado == "BARRIDO" and "obstaculo" not in motivo:
            if motivo == "nada al frente":                      # miro al frente y no hay nada: avanzo otro poco
                self._libres = {}
                return self._a_avanzar_b("nada al frente: avanzo y miro otra vez", self.odom.pose_odom())
            # termino de avanzar: mira solo al frente, por el rumbo del giro (sin barrido a los lados)
            return super()._barrer_desde("BUSCAR", motivo, self._rumbo_ini, [0])
        if estado == "BARRIDO" and motivo == "nada al frente" and self.k >= 2 and self._esperado_obj() is not None:
            self._libres = {}
            pose = self.odom.pose_odom()
            e = self._esperado_obj()
            rumbo = math.atan2(e[1] - pose[1], e[0] - pose[0])
            if self._libre(pose, envolver(rumbo - pose[2])) >= self.a.d_libre_explorar and math.dist(e, pose[:2]) > 0.6:
                self.exploraciones += 1
                self._yaw_av, self._r0, self._t_av = rumbo, self.odom.recorrido, None
                return self.cambiar("AVANZAR_B", "sin ArUco al frente: hacia el Fin del croquis (%.1f m)" % math.dist(e, pose[:2]))
        return super()._barrer_desde(estado, motivo, yaw0, vistas_deg, alrededor, conservar_libres)

    # ------------------------------------------------------------ estados propios
    def _iniciar_giro(self, psi, grados, que):
        """Gira quieto a psi (odometria) y despues busca por ese rumbo avanzando y mirando al frente."""
        self.puerta, self.cono, self._cand = None, None, None
        self._psi_giro, self._giro_txt = psi, "%s %+.0f" % (que, grados)
        return self.cambiar("GIRO_INICIAL", "%s: %.0f grados a la %s" % (que, abs(grados), "izquierda" if grados > 0 else "derecha"))

    def _giro_inicial(self, ahora, pose):
        if self._psi_giro is None:
            self._psi_giro = envolver(pose[2] + math.radians(self.a.giro_inicial))
        txt = self._giro_txt or "giro inicial %+.0f" % self.a.giro_inicial
        err = envolver(self._psi_giro - pose[2])
        if abs(err) <= max(math.radians(3), self.sobrepaso_rad) or ahora - self.t_estado > 5.0:
            self._rumbo_ini = self._psi_giro
            if self.k == 1 and self.a.linea_p5:               # tras P4 queda de frente a P5: recordar la recta
                self._linea = (pose[:2], self._psi_giro)
            self.inicial, self._ini_n = True, 0          # busca por este rumbo: avanza un poco, mira al frente
            self.reg.evento("ADENTRO %s hecho (faltaban %+.1f grados al parar)" % (txt, math.degrees(err)))
            if self.a.avance_inicial > 0:
                self._libres = {}
                return self._a_avanzar_b("%s: avanzo un poco y miro" % txt, pose)
            return self._a_buscar("(%s)" % txt, pose)
        self.cmd = (0.0, 0.0, math.copysign(self.a.w_inicial, err))
        self.nota = "giro inicial: faltan %+.0f grados" % math.degrees(err)

    def _a_ir_aruco(self, pose, motivo=""):
        self.puerta, self.cono = None, None
        self._tf_n = 0
        self._est = None
        return self.cambiar("IR_ARUCO", motivo)

    def _ir_aruco(self, ahora, pose, puertas, hubo):
        m = self.marcador
        if m is None or (ahora - m["t"] > self.a.perdido_s and math.dist(m["c"], pose[:2]) > 1.0):
            return self._a_buscar("(perdi el ArUco)", pose)
        lx, ly = a_local(pose, m["c"])
        d, rel = math.hypot(lx, ly), math.atan2(ly, lx)
        if d < self.a.d_fijar_tf and not self._tf_fijo:
            self.perc.enviar("F", 0)                       # TF-Luna fijo al frente para medir la pared
            self._tf_fijo = True
            self.reg.evento("ADENTRO ArUco a %.2f m: TF-Luna fijo al frente" % d)
        tf = self.perc.tf_frontal() if hasattr(self.perc, "tf_frontal") else None
        self._tf_n = self._tf_n + 1 if (tf is not None and tf < self.a.paro_aruco) else 0
        if self._tf_n >= 3:
            return self._a_fin("TF-Luna %.2f m (ArUco a %.2f m por camara)" % (tf, d))
        if tf is None and d < self.a.paro_aruco + 0.05 and ahora - m["t"] < 0.5:
            return self._a_fin("sin TF-Luna: ArUco a %.2f m por camara" % d)
        if self._est is None and not self.a.holonomico and self.a.estacionar and d < self.a.d_estacionar:
            un = self._normal_aruco()
            if un is not None:
                self._est = {"sub": "punto", "t0": ahora, "u": envolver(un + math.pi), "inicio": ahora}
                self.reg.evento("ADENTRO estaciono frente al ArUco (a %.2f m; pared a %+.0f grados del rumbo)" % (
                    d, math.degrees(envolver(self._est["u"] - pose[2]))))
        if self._est is not None:
            return self._estacionar(ahora, pose, m, tf)
        if abs(rel) > math.radians(30):                    # primero de frente al marcador
            self.cmd = (0.0, 0.0, math.copysign(self.a.w_giro, rel))
            self.nota = "girando al ArUco %+.0f grados" % math.degrees(rel)
            return
        v = max(self.a.v_lenta, min(self.a.vel, self.a.k_pos * (d - self.a.paro_aruco)))
        if d > self.a.d_fijar_tf and self._bloqueado(pose, rel):   # cerca, la pared es el marcador: no esquivar
            return
        if self.a.holonomico:
            self.cmd = (v * math.cos(rel), v * math.sin(rel), CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
        else:
            self.cmd = (v, 0.0, CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "ArUco a %.2f m, %+.0f grados, TF %s" % (d, math.degrees(rel), "%.2f" % tf if tf else "-")

    def _normal_aruco(self):
        """Promedio circular de las normales recientes del marcador (odom), o None si son pocas o dispersas."""
        ns = [a for _, a in self._aruco_normales]
        if len(ns) < 5:
            return None
        sx, sy = sum(math.cos(a) for a in ns), sum(math.sin(a) for a in ns)
        if math.hypot(sx, sy) / len(ns) < 0.9:                # mas de ~25 grados de dispersion: no le creo
            return None
        return math.atan2(sy, sx)

    def _estacionar(self, ahora, pose, m, tf):
        """Como ALINEAR con las puertas, pero frente al marcador: punto --d-estacionar-punto delante del
        marcador sobre su normal (girar, avanzar o retroceder), girar de frente a la pared y avanzar recto
        corrigiendo el lateral con el rumbo hasta que el TF-Luna marque --paro-aruco (FIN, arriba)."""
        e = self._est
        un = self._normal_aruco()
        if un is not None:                                 # se afina mientras lo sigue viendo
            e["u"] = envolver(e["u"] + 0.2 * envolver(un + math.pi - e["u"]))
        u = e["u"]
        ux, uy = math.cos(u), math.sin(u)
        dx, dy = pose[0] - m["c"][0], pose[1] - m["c"][1]
        prof = -(dx * ux + dy * uy)                        # distancia al marcador por la normal
        lateral = -dx * uy + dy * ux
        err = envolver(u - pose[2])
        t = ahora - e["t0"]
        if ahora - e["inicio"] > self.a.estacionar_max_s and e["sub"] != "final":
            e.update(sub="final", t0=ahora)
            self.reg.evento("ADENTRO estacionar: tope %.0f s, voy de frente (lateral %+.2f m)" % (self.a.estacionar_max_s, lateral))
        if e["sub"] == "punto":
            dp = self.a.d_estacionar_punto
            punto = (m["c"][0] - dp * ux, m["c"][1] - dp * uy)
            ex, ey = a_local(pose, punto)
            if abs(lateral) <= self.a.tol_lateral or math.hypot(ex, ey) < 0.06 or t > 6.0:
                e.update(sub="orientar", t0=ahora)
                return
            b = math.atan2(ey, ex)
            if abs(b) > math.radians(110):                 # el punto quedo atras: de espaldas hacia el
                bb = envolver(b + math.pi)
                self.cmd = (0.0, 0.0, self._w(bb)) if abs(bb) > math.radians(25) else \
                    (-self.a.v_alinear_min, 0.0, CP.saturar(self.a.k_rumbo * bb, 1.5))
            elif abs(b) > math.radians(25):
                self.cmd = (0.0, 0.0, self._w(b))
            else:
                if math.hypot(*a_local(pose, m["c"])) > self.a.d_fijar_tf and self._bloqueado(pose, 0.0):
                    return
                self.cmd = (self.a.v_alinear_min, 0.0, CP.saturar(self.a.k_rumbo * b, 1.5))
            self.nota = "ArUco: al punto de estacionar (%.2f m), lateral %+.2f" % (math.hypot(ex, ey), lateral)
            return
        if e["sub"] == "orientar":
            if abs(err) < math.radians(5) or t > 3.0:
                if abs(lateral) > 2 * self.a.tol_lateral and e.get("pasadas", 0) < 1 and prof > self.a.paro_aruco + 0.35:
                    e.update(sub="punto", t0=ahora, pasadas=e.get("pasadas", 0) + 1)
                    return
                if self.a.show:                            # final del equipo: media vuelta, de reversa y baile
                    return self._a_show(pose, prof, tf, lateral)
                e.update(sub="final", t0=ahora)
                return
            self.cmd = (0.0, 0.0, self._w(err))
            self.nota = "ArUco: de frente a la pared %+.0f grados (lateral %+.2f)" % (math.degrees(err), lateral)
            return
        # final: recto hacia la pared, corrigiendo el lateral con el rumbo
        corr = CP.saturar(math.atan2(-lateral, 0.4), math.radians(12)) if abs(lateral) > 0.02 else 0.0
        rel_f = envolver(u + corr - pose[2])
        if abs(rel_f) > math.radians(20):
            self.cmd = (0.0, 0.0, self._w(rel_f))
        else:
            v = max(self.a.v_alinear_min, min(0.22, self.a.k_pos * (prof - self.a.paro_aruco)))
            self.cmd = (v, 0.0, CP.saturar(self.a.k_rumbo * rel_f, 1.0))
        self.nota = "ArUco: de frente, lateral %+.2f m, TF %s" % (lateral, "%.2f" % tf if tf else "-")

    # ------------------------------------------------------------ FINAL_SHOW (2 dic, pedido del equipo)
    # Alineado de frente al ArUco: media vuelta, retrocede lo que le faltaba para estacionar (queda a --paro-aruco
    # de la pared, de espaldas), baila girando a un lado y al otro y vuelve al rumbo del centro. --sin-show = lo de antes.
    def _a_show(self, pose, prof, tf, lateral):
        d = (tf if tf is not None and 0.2 < tf < 2.0 else prof) - self.a.paro_aruco
        d = max(0.0, min(1.2, d))
        base = envolver(pose[2] + math.pi)
        self._show = {"sub": "girar", "t0": time.monotonic(), "base": base, "d": d, "k": 0}
        self.reg.evento("ADENTRO de frente al ArUco (lateral %+.2f m): media vuelta y %.2f m de reversa" % (lateral, d))
        self.perc.enviar("F", 0)
        return self.cambiar("FINAL_SHOW", "media vuelta, reversa %.2f m y baile" % d)

    def _final_show(self, ahora, pose, puertas, hubo):
        sh = self._show
        t = ahora - sh["t0"]
        if sh["sub"] == "girar":
            err = envolver(sh["base"] - pose[2])
            if abs(err) < math.radians(4) or t > 6.0:
                sh.update(sub="reversa", t0=ahora, r0=self.odom.recorrido)
                return
            self.cmd = (0.0, 0.0, self._w(err))
            self.nota = "show: media vuelta, faltan %+.0f grados" % math.degrees(err)
            return
        if sh["sub"] == "reversa":
            hecho = self.odom.recorrido - sh["r0"]
            if hecho >= sh["d"] - 0.02 or t > 8.0 or getattr(self.perc, "ir_trasero", False):
                self.reg.evento("ADENTRO show: reversa %.2f m de %.2f; a bailar" % (hecho, sh["d"]))
                sh.update(sub="baile", t0=ahora)
                return
            err = envolver(sh["base"] - pose[2])
            self.cmd = (-self.a.v_alinear_min, 0.0, CP.saturar(self.a.k_rumbo * err, 1.0))
            self.nota = "show: reversa %.2f / %.2f m" % (hecho, sh["d"])
            return
        if sh["sub"] == "baile":
            pasos = self.a.baile_n * 2
            if sh["k"] >= pasos:
                sh.update(sub="centro", t0=ahora)
                return
            obj = envolver(sh["base"] + math.radians(self.a.baile_grados) * (1 if sh["k"] % 2 == 0 else -1))
            err = envolver(obj - pose[2])
            if abs(err) < math.radians(5) or t > 2.0:
                sh.update(k=sh["k"] + 1, t0=ahora)
                return
            self.cmd = (0.0, 0.0, math.copysign(max(self.a.w_alinear_min, 1.5), err))
            self.nota = "show: baile %d / %d" % (sh["k"] + 1, pasos)
            return
        err = envolver(sh["base"] - pose[2])                 # centro
        if abs(err) < math.radians(4) or t > 3.0:
            return self._a_fin("show terminado: de espaldas al ArUco, centrado")
        self.cmd = (0.0, 0.0, self._w(err))
        self.nota = "show: al centro %+.0f grados" % math.degrees(err)

    def _a_fin(self, motivo):
        self.fin = motivo
        self.cmd = (0.0, 0.0, 0.0)
        self._foto("fin")
        return self.cambiar("FIN", motivo)

    # ------------------------------------------------------------ un paso (20 Hz)
    def paso(self):
        ahora = time.monotonic()
        armado = self.loco.armado
        pose = self.odom.pose_odom()
        if armado and not self._armado_antes and self.estado != "FIN":
            self._avance = (ahora, self.odom.recorrido)
            self.exploraciones = 0
            if not self.esperado:
                self.anclar_mapa(pose)
            if self._psi_giro is None and self.a.giro_inicial:
                self.cambiar("GIRO_INICIAL", "%+.0f grados (izquierda +)" % self.a.giro_inicial)
            else:
                self._a_buscar("(armado)", pose)
        if not armado and self._armado_antes and self.estado != "FIN":
            self.cambiar("ESPERA", "(paro)")
        self._armado_antes = armado
        self.perc.keepalive()
        puertas, hubo = self._ver(pose)
        if hubo:
            self._aruco(pose)
        self.cmd = (0.0, 0.0, 0.0)
        self._pwm = None
        if armado and self.estado not in ("ESPERA", "FIN"):
            self._puerta_cruzada(pose)
            if self.k >= 2 and self.estado in ("BUSCAR", "BARRIDO", "AVANZAR", "AVANZAR_B") and self.marcador is not None \
                    and ahora - self.marcador["t"] < 0.5:
                self._a_ir_aruco(pose, "ArUco a la vista")
            if self.estado in ESTADOS_PROPIOS or self.estado in EA.ACTIVOS:
                getattr(self, "_" + self.estado.lower())(ahora, pose, puertas, hubo) if self.estado != "GIRO_INICIAL" \
                    else self._giro_inicial(ahora, pose)
                if self.estado != "FIN":
                    self._vigilar(ahora, pose)
        self.cmd = self._sin_lateral(self.cmd)
        self.cmd = self._frenar(pose, self.cmd)
        self.cmd = EA.presupuesto(*self.cmd)
        self._wz_prev = self.cmd[2]
        if armado:
            if self._pwm is not None and self.estado == "EVITAR":   # lateral en lazo abierto (comando P)
                self.loco.enviar("P", *self._pwm)
            else:
                self.loco.velocidad(*self.cmd)
        return self.cmd

    def _sin_lateral(self, cmd):
        """Red de seguridad (sin --holonomico): ningun estado deberia pedir vy; si alguno heredado lo pide,
        se manda como avance (o reversa) con el mismo giro. Lateral puro: se avisa y no se manda."""
        vx, vy, wz = cmd
        if self.a.holonomico or abs(vy) < 1e-6:
            return cmd
        if abs(vx) < 1e-3:
            if not self._sin_lat_avisado:
                self._sin_lat_avisado = True
                self.reg.evento("ADENTRO aviso: %s pidio lateral puro (%.2f m/s); no se manda" % (self.estado, vy))
            return (0.0, 0.0, wz)
        return (math.copysign(math.hypot(vx, vy), vx), 0.0, wz)

    def _fin(self, ahora, pose, puertas, hubo):
        self.cmd = (0.0, 0.0, 0.0)

    def linea(self):
        return "%s  | objetivo %s" % (super().linea(), self._objetivo())


def opciones(p):
    EA.opciones(p)
    p.set_defaults(perfil="adentro", cono_rapido=True, alinear=True, d_aprox=0.7, d_salida=0.45)
    g = p.add_argument_group("adentro")
    g.add_argument("--giro-inicial", type=float, default=72.0, help="giro al empezar, grados (+ = izquierda): 72 (observado en el aula 70-75; croquis 47-53)")
    g.add_argument("--giro-p4", type=float, default=-60.0, help="giro al terminar de cruzar P4, grados (- = derecha): -60")
    g.add_argument("--giro-p5", type=float, default=0.0, help="giro al terminar de cruzar P5 antes de buscar el ArUco, grados (+ = izq)")
    g.add_argument("--sin-alinear", dest="alinear", action="store_false",
                   help="no se detiene a alinearse frente a la puerta antes de cruzar")
    g.add_argument("--tol-lateral", type=float, default=0.05, help="ALINEAR: corrido de lado aceptable, m")
    g.add_argument("--tol-alinear", type=float, default=7.0, help="ALINEAR: rumbo aceptable respecto de la puerta, grados")
    g.add_argument("--v-alinear", type=float, default=0.25, help="ALINEAR: velocidad maxima, m/s")
    g.add_argument("--alinear-max-s", type=float, default=9.0,
                   help="ALINEAR: tope moviendose antes de mirar, s (9: sin lateral la maniobra es girar-avanzar-girar; con --holonomico usar 3)")
    g.add_argument("--retomar-max", type=int, default=3,
                   help="veces que vuelve a la misma puerta tras esquivar/escapar antes de soltarla")
    g.add_argument("--d-puerta-cerca", type=float, default=1.2,
                   help="a menos de esto de la puerta objetivo el IR frontal no cuenta (ve los conos de la puerta), m")
    g.add_argument("--v-alinear-min", type=float, default=0.22, help="ALINEAR: velocidad minima al moverse (sube sola si no se mueve), m/s")
    g.add_argument("--w-alinear-min", type=float, default=0.9, help="ALINEAR: giro minimo al corregir el rumbo, rad/s")
    g.add_argument("--alinear-vueltas", type=int, default=1, help="ALINEAR: correcciones extra despues de mirar quieto")
    g.add_argument("--cruce-viejo", action="store_true", help="ATRAVESAR de explorar_aula (termina por el centro estimado)")
    g.add_argument("--fotos-hz", type=float, default=2.0, help="cuadros anotados por segundo al registro (0 = ninguno)")
    g.add_argument("--cono-solo", action="store_true",
                   help="un cono solo: ir al cono y barrer buscando la pareja (antes); por defecto deduce la puerta con el croquis")
    g.add_argument("--radio-cono-puerta", type=float, default=1.5,
                   help="un cono a menos de esto de la puerta esperada se toma como de esa puerta, m")
    g.add_argument("--d-memoria", type=float, default=3.0,
                   help="puerta confirmada a menos de esto: si la camara la pierde sigue hacia ella por odometria, m")
    g.add_argument("--d-atras", type=float, default=0.08, help="esquive: retrocede esto antes de correrse de lado, m")
    g.add_argument("--d-pasar", type=float, default=0.40, help="esquive: avance recto despues de correrse de lado, m")
    g.add_argument("--esquive-viejo", action="store_true", help="esquive de explorar_aula (diagonal y retoma el objetivo)")
    g.add_argument("--avance-inicial", type=float, default=0.5,
                   help="tras el giro avanza esto (m) por ese rumbo y mira; 0 = busca sin avanzar antes")
    g.add_argument("--avances-ini", type=int, default=4,
                   help="primera busqueda: hasta cuantos avances de 1 m + mirada al frente antes de barrer de verdad")
    g.add_argument("--w-inicial", type=float, default=2.0, help="velocidad del giro inicial, rad/s (la de la calibracion)")
    g.add_argument("--piso-adentro", default="aula", help="calibracion de odometria del aula (si no hay, la de afuera)")
    g.add_argument("--entrada", type=float, default=0.4, help="sin P3 vista por Afuera: el robot empieza esto pasando P3, m (ESTIMADO)")
    g.add_argument("--radio-mapa", type=float, default=2.0, help="puerta o cono a mas de esto de lo esperado y mas cerca de otra: no, m")
    g.add_argument("--sin-mapa", action="store_true", help="sin croquis: explorar_aula.py puro (cuenta puertas y busca el ArUco)")
    g.add_argument("--paro-aruco", type=float, default=0.30, help="TF-Luna a menos de esto frente al ArUco: FIN, m")
    g.add_argument("--d-fijar-tf", type=float, default=1.2, help="ArUco a menos de esto: TF-Luna fijo al frente y sin esquivar, m")
    g.add_argument("--cono-lento", dest="cono_rapido", action="store_false",
                   help="espera a terminar de mirar cada vista antes de ir al cono (por defecto va al cono apenas lo confirma)")
    h = p.add_argument_group("adentro sin lateral (1 dic, 21 h)")
    h.add_argument("--holonomico", action="store_true",
                   help="vuelve a lo anterior: ACERCARSE/ALINEAR/ATRAVESAR/IR_ARUCO con vy y esquive de lado "
                        "(el robot real no se desplaza de lado con carga: no usar salvo que eso cambie)")
    h.add_argument("--obst-n", type=int, default=3, help="lecturas seguidas bajo --d-obst para entrar a EVITAR")
    h.add_argument("--d-critico", type=float, default=0.12, help="obstaculo a menos de esto: EVITAR con una sola lectura, m")
    h.add_argument("--d-libre-desvio", type=float, default=0.55, help="desvio: pasillo libre minimo del rumbo elegido, m")
    h.add_argument("--desvio-max", type=float, default=0.70, help="desvio: avance maximo por el rumbo libre antes de volver, m")
    h.add_argument("--v-desvio", type=float, default=0.25, help="desvio: velocidad, m/s")
    h.add_argument("--lado-desvio", default="der", choices=("der", "izq", "ninguno"),
                   help="desvio: lado preferido para rodear obstaculos (der: el profesor deja mas espacio a la derecha)")
    h.add_argument("--castigo-lado", type=float, default=30.0,
                   help="desvio: grados de mas que 'cuesta' el lado no preferido (30: a la izquierda solo si a la derecha "
                        "hay que desviarse 35 grados mas o no hay espacio)")
    h.add_argument("--sin-lateral-p4", dest="lateral_p4", action="store_false",
                   help="despues de P4 el desvio NO se desplaza de lado (solo gira y avanza, como antes)")
    h.add_argument("--pwm-lateral", type=int, default=218, help="desvio lateral: PWM directo de la rueda mas exigida (218 = potencia 7: "
                   "2 dic 13:30, de lado arranca desde 218; 200 apenas, 182 no)")
    h.add_argument("--lateral-desde", type=int, default=1, help="desvio lateral desde esta puerta de Adentro (0 = desde P4 ya, "
                   "1 = solo entre P4 y P5)")
    h.add_argument("--margen-lateral", type=float, default=0.10, help="desvio lateral: sigue de lado esto mas tras ver el frente libre, m")
    h.add_argument("--lateral-max-p4", type=float, default=0.8, help="desvio lateral: maximo de lado, m")
    h.add_argument("--sin-linea-p5", dest="linea_p5", action="store_false",
                   help="tras P4 no recuerda la recta hacia P5 (solo el rumbo, como antes del 2 dic 13:30)")
    h.add_argument("--d-vuelta-linea", type=float, default=1.2, help="tras P4: vuelve a la recta en esta distancia de avance, m")
    h.add_argument("--avances-p5", type=int, default=8, help="tras P4: avances por la recta mirando al frente antes de barrer")
    h.add_argument("--sin-pareja", dest="pareja", action="store_false",
                   help="un cono solo de P5: ir hacia el como antes (sin buscar la pareja desde lejos)")
    h.add_argument("--d-pareja", type=float, default=1.6, help="PAREJA: retrocede hasta tener el cono a esto, m")
    h.add_argument("--retro-pareja-max", type=float, default=0.8, help="PAREJA: retroceso total maximo, m")
    h.add_argument("--pareja-max-s", type=float, default=20.0, help="PAREJA: tope de tiempo, s")
    h.add_argument("--sin-desvio-explorar", dest="desvio_explorar", action="store_false",
                   help="explorando (AVANZAR_B) un obstaculo vuelve a mandar a BARRIDO en vez de al desvio (antes del 2 dic 13 h)")
    h.add_argument("--mem-obst-s", type=float, default=20.0, help="un obstaculo confirmado se recuerda esto, s (0 = no)")
    h.add_argument("--d-atras-desvio", type=float, default=0.15, help="desvio sin rumbo libre: retrocede esto y vuelve a elegir, m")
    h.add_argument("--sin-estacionar", dest="estacionar", action="store_false",
                   help="al final solo se acerca al ArUco (sin alinearse de frente como con las puertas)")
    h.add_argument("--sin-show", dest="show", action="store_false",
                   help="al final NO hace media vuelta, reversa y baile: avanza de frente al ArUco y para (como antes)")
    h.add_argument("--baile-n", type=int, default=3, help="show: vaivenes del baile")
    h.add_argument("--baile-grados", type=float, default=25.0, help="show: amplitud del baile a cada lado, grados")
    h.add_argument("--d-estacionar", type=float, default=1.6, help="ArUco a menos de esto: empieza a estacionar, m")
    h.add_argument("--d-estacionar-punto", type=float, default=0.75, help="estacionar: punto sobre la normal del marcador, m")
    h.add_argument("--estacionar-max-s", type=float, default=12.0, help="estacionar: tope para alinearse; despues va de frente, s")
    h.add_argument("--sin-reubicar", dest="reubicar", action="store_false",
                   help="no retrocede a mirar cuando pierde la puerta de cerca y cruza aunque ALINEAR no la vea")
    h.add_argument("--d-reubicar", type=float, default=1.3, help="REUBICAR: retrocede hasta esta distancia del centro, m")
    h.add_argument("--reubicar-max", type=int, default=2, help="REUBICAR: veces por puerta")
    h.add_argument("--visto-s", type=float, default=1.0, help="ACERCARSE: sin ver la puerta este tiempo y a < --d-reubicar: REUBICAR, s")
    h.add_argument("--lat-max-cruce", type=float, default=0.10,
                   help="no cruza con la puerta corrida mas que esto (libres 0.50, robot 0.20: 0.15 es tocar), m")
    g.add_argument("--aruco-n", type=int, default=3, help="detecciones del ArUco coherentes (1.5 s) para creerle")
    g.add_argument("--aruco-id", type=int, default=1,
                   help="solo este ID: 1 = el marcador de la pared de F3-03 (foto del 1 dic, DICT_ARUCO_ORIGINAL); -1 = cualquiera")


def argumentos(lista=None):
    return CP.argumentos(lista, extra=opciones, descripcion=__doc__)
