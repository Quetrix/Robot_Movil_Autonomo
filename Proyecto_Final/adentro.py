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

ESTADOS_PROPIOS = ("GIRO_INICIAL", "ALINEAR", "IR_ARUCO", "FIN")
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
        self._psi_giro = None
        self.fin = None                    # motivo del FIN
        self.descartes = 0
        self.inicial = True                # primera busqueda: sin croquis, por el rumbo del giro inicial
        self._rumbo_ini = None
        self._ini_n = 0                    # avances de la primera busqueda (sin barrer)
        self._giro_pend = None             # (rumbo, grados) del giro tras la puerta recien cruzada
        self._giro_txt = None
        self._alineada = False             # la puerta actual ya paso por ALINEAR
        self._al = None
        self._memoria_avisada = False
        self._mem = None                   # puerta objetivo confirmada (no se suelta hasta cruzarla)
        self._mem_intentos = 0
        cal = O.cargar_calibracion(getattr(args, "piso_adentro", "aula")) or O.cargar_calibracion("afuera") or {}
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
        if self.marcador is None:
            self.reg.evento("ADENTRO ArUco id %s visto a %.2f m (objetivo %s)" % (m.get("id"), math.hypot(m["x"], m["y"]),
                                                                                   self._objetivo()))
            self._foto("aruco")
            self.marcador = {"c": c, "t": ahora}
        else:
            q = self.marcador["c"]
            self.marcador = {"c": (q[0] + 0.3 * (c[0] - q[0]), q[1] + 0.3 * (c[1] - q[1])), "t": ahora}
        if self.k == 1 and self.esperado and not self.a.sin_mapa:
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
                return self.cambiar("AVANZAR_B", "%s; sigo por el rumbo del giro inicial (%.2f m libres)" % (
                    motivo, min(libre, 9.99)))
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
        return self.inicial and self._rumbo_ini is not None and 0 < self._ini_n <= self.a.avances_ini

    def _avanzar_b(self, ahora, pose, puertas, hubo):
        d0 = self.a.d_explorar
        if self.inicial and self._ini_n == 1 and self.a.avance_inicial > 0:
            self.a.d_explorar = self.a.avance_inicial          # el primer avance es corto
        try:
            return super()._avanzar_b(ahora, pose, puertas, hubo)
        finally:
            self.a.d_explorar = d0

    def _a_puerta(self, puerta, pose, motivo):
        self.inicial, self._giro_pend = False, None
        self._alineada, self._memoria_avisada = False, False
        if self._mem is None or math.dist(self._mem["c"], puerta["c"]) > 0.6:
            self._mem_intentos = 0                         # otra puerta: cuenta de reintentos nueva
        r = super()._a_puerta(puerta, pose, motivo)
        self._mem = self.puerta
        return r

    def _libre(self, pose, direccion):
        """Cerca de la puerta objetivo el IR frontal (KY-032) ve los conos de la puerta: no cuenta como
        obstaculo (los conos ya se ignoran en el TF-Luna)."""
        if self.puerta is not None and self.estado in ("ACERCARSE", "ALINEAR", "ATRAVESAR") \
                and math.dist(pose[:2], self.puerta["c"]) < self.a.d_puerta_cerca:
            return self.falda.pasillo(direccion, ignorar=self._ignorar(pose)) if self.falda is not None else math.inf
        return super()._libre(pose, direccion)

    def _vigilar(self, ahora, pose):
        if self.estado == "ALINEAR":                       # correcciones chicas: no es atasco (no ESCAPAR)
            self._avance = (ahora, self.odom.recorrido)
            return
        return super()._vigilar(ahora, pose)

    def _a_cono(self, c, pose, motivo):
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
        return super()._acercarse(ahora, pose, puertas, hubo)

    # ------------------------------------------------------------ esquive: atras, de lado, recto, buscar
    def _evitar(self, ahora, pose, puertas, hubo):
        """Obstaculo al frente: 1) ATRAS --d-atras (muy poco), 2) DE LADO (90 grados, el lado mas libre)
        hasta que al frente deje de detectar algo, 3) RECTO --d-pasar por el rumbo que traia, 4) BUSCAR
        mirando hacia la puerta o cono que llevaba. Si de un lado no hay lugar prueba el otro; sin salida
        por ningun lado: ESCAPAR. --esquive-viejo deja el de explorar_aula (diagonal y retoma)."""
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
        rel = envolver(cr["yaw"] - pose[2])
        v_lat = CP.saturar(-self.a.k_pos * lateral, 0.10) if abs(lateral) > 0.04 and avance < 0.0 else 0.0
        v_f = self.a.v_cruce
        c, s = math.cos(rel), math.sin(rel)
        vx, vy = c * v_f - s * v_lat, s * v_f + c * v_lat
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
        self._alineada = True
        return super().cambiar("ATRAVESAR", "alineado (lateral %+.2f m, %+.0f grados, %d cuadros)" % (
            lateral, math.degrees(rel), len(al["obs"])))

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
        if abs(rel) > math.radians(30):                    # primero de frente al marcador
            self.cmd = (0.0, 0.0, math.copysign(self.a.w_giro, rel))
            self.nota = "girando al ArUco %+.0f grados" % math.degrees(rel)
            return
        v = max(self.a.v_lenta, min(self.a.vel, self.a.k_pos * (d - self.a.paro_aruco)))
        if d > self.a.d_fijar_tf and self._bloqueado(pose, rel):   # cerca, la pared es el marcador: no esquivar
            return
        self.cmd = (v * math.cos(rel), v * math.sin(rel), CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "ArUco a %.2f m, %+.0f grados, TF %s" % (d, math.degrees(rel), "%.2f" % tf if tf else "-")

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
        self.cmd = self._frenar(pose, self.cmd)
        self.cmd = EA.presupuesto(*self.cmd)
        self._wz_prev = self.cmd[2]
        if armado:
            self.loco.velocidad(*self.cmd)
        return self.cmd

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
    g.add_argument("--alinear-max-s", type=float, default=3.0, help="ALINEAR: tope moviendose antes de mirar, s")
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
    g.add_argument("--aruco-id", type=int, default=-1, help="solo este ID (-1 = cualquiera; el de la prueba es 1)")


def argumentos(lista=None):
    return CP.argumentos(lista, extra=opciones, descripcion=__doc__)
