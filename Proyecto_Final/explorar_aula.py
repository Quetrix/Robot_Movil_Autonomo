#!/usr/bin/env python3
"""Exploracion en interiores (aula o laboratorio) con conos y obstaculos, sin croquis. Sigue el
diagrama de estados del informe (Inicio, Buscar, Barrido, Acercarse, Atravesar, Avanzar) y agrega
EVITAR para obstaculos. Reusa piezas probadas de cruzar_puertas.py (deteccion de puertas, fusion
de la puerta en odom, giro a vistas quieto).

  BUSCAR     quieto, mira al frente.
  BARRIDO    quieto en cada vista: +-30, +-60, +-90 grados (cuerpo; la camara va fija al cuerpo).
  ACERCARSE  objetivo = lo primero que vea: una PUERTA (pareja de conos) o, si no, el CONO mas
             cercano. Yendo hacia un cono, en cuanto ve su pareja pasa a la puerta. Si llega al cono
             y no ve pareja, barre alrededor de el (0, +-20, +-40) anotando si hay otros conos a su
             izquierda o derecha. Si aun asi no hay pareja, decide de que lado es el cono: el lado
             vacio en el barrido (nada a la izquierda = es el cono IZQUIERDO); si ambos lados quedan
             iguales, el lado de la camara donde aparecio al elegirlo (a la izquierda del cuadro = cono
             izquierdo). Supone la pareja a --separacion del otro lado, RETROCEDE --d-retro, gira
             hacia el medio y ATRAVIESA esa puerta supuesta (si en el camino ve la real, la corrige).
             Con la puerta a menos de --d-compromiso ya no la suelta aunque la camara deje de verla
             (los conos salen del cuadro al acercarse): pasa a ATRAVESAR con lo que guardo en odom.
  ATRAVESAR  como cruzar_puertas.py: avanza por la normal corrigiendo el lateral. Solo entra
             alineado (a --tol-pos del punto de aproximacion y --tol-rumbo grados). Cerca de la puerta
             (< 1.2 m) los conos ya casi no se ven en camara: la posicion de la puerta se corrige con
             los puntos del TF-Luna y los Sharp que caen junto a cada cono guardado (solo en lateral).
  REINTENTO  una puerta real NUNCA se abandona. Si al atravesar va corrido mas de --tol-cruce antes de
             la linea de conos, si algo lo frena dentro de la puerta, si se atasca o si se pasa de
             tiempo, vuelve en reversa al punto --d-reintento antes del centro, se queda quieto
             mirando la puerta (corrige su posicion con la camara) y la vuelve a ACERCARSE/ATRAVESAR.
             Una puerta supuesta (cono sin pareja) se abandona tras --max-reintentos.
  AVANZAR    tras cruzar, se aleja --d-avance y vuelve a BUSCAR.
  AVANZAR_B  sin nada en el barrido: avanza --d-explorar hacia la vista MAS LIBRE del barrido (la de
             enfrente si tiene > 1 m libre) y repite el barrido. Si ve algo mientras avanza, va hacia
             eso. Cada --giro-cada barridos seguidos sin nada da media vuelta (el barrido solo cubre
             +-90). No termina nunca solo: se detiene con el boton o Ctrl+C.
  EVITAR     algo a menos de --d-obst en la direccion de avance (falda: TF-Luna barriendo + Sharp
             a +-45, y el KY-032 frontal; los conos del objetivo no cuentan): se desplaza en diagonal
             (+-60) hacia el lado mas libre y retoma el objetivo. Si ese lado se tapa prueba el otro;
             si los dos estan tapados, ESCAPAR.
  ESCAPAR    nunca se queda bloqueado: lateral puro (+-90) hacia el lado libre; si no puede, reversa
             --d-reversa; luego gira hacia el lado mas libre (90 grados, o 180 si todo el frente esta
             tapado) y vuelve a BUSCAR. Entra aqui si: EVITAR no tiene salida, el objetivo ya llevo
             --max-evitar esquives (se ignora ese objetivo --olvido-s segundos), el avance de
             exploracion choca enseguida, o el robot no avanza (--atasco-s) aunque se le pida.

LIDAR: el TF-Luna barre +-BARRIDO_AMPLITUD_DEG (config.py) a BARRIDO_VEL_DPS para la falda.
--sin-barrido lo deja fijo al frente (plan B si el cable del servo falla).
PERFIL: --perfil (aula_prueba por defecto); si no existe en config_conos.json no arranca.
SIN VISOR: no abre puertos. Registro en registros/<fecha>/ (eventos.txt, nav.csv, vision.csv, fotos).
ARRANQUE: BOTON del robot o Enter; otra vez = PARO. Ctrl+C sale.
No abrir a la vez robot.py, ver_camara.py, cruzar_puertas.py, buscar_conos.py ni diagnostico.py.

    python3 explorar_aula.py
    python3 explorar_aula.py --sin-barrido             # TF-Luna fijo (servo fallando)
    python3 explorar_aula.py --vel 0.30 --v-cruce 0.28 # mas lento si se pasa de largo
    python3 explorar_aula.py --sim --max-s 120

ESTADOS
  ESPERA -boton-> BUSCAR --algo--> ACERCARSE --> ATRAVESAR --> AVANZAR --> BUSCAR
                    | nada                ^
                    v                     | algo
                  BARRIDO ----------------+
                    | nada
                    v
                  AVANZAR_B --> BARRIDO ... (sigue explorando)
  ACERCARSE / ATRAVESAR --obstaculo--> EVITAR --libre--> objetivo
  ATRAVESAR corrido / trabado / tiempo, ACERCARSE tiempo --> REINTENTO --> ACERCARSE (la misma puerta)
  cono sin pareja --> BARRIDO alrededor --> RETROCEDER --> ACERCARSE (puerta supuesta) --> ATRAVESAR
  FRENADO: en cualquier estado, si hay algo a menos de --d-lento en la direccion de avance, la
  velocidad lineal baja a --v-lenta (el giro no cambia). Los conos de la puerta que se esta
  cruzando no cuentan (al cruzar se usa la velocidad normal, como antes).
  EVITAR sin salida / muchos esquives / atascado --> ESCAPAR (lateral, reversa, giro) --> BUSCAR
"""
import math
import signal
import threading
import time

import config
import cruzar_puertas as CP
import robot
from odometria import a_global, a_local, envolver
from registro import Registro

QUIETOS = ("BUSCAR", "BARRIDO")
ACTIVOS = QUIETOS + ("ACERCARSE", "ATRAVESAR", "AVANZAR", "AVANZAR_B", "EVITAR", "ESCAPAR", "RETROCEDER", "REINTENTO")


def presupuesto(vx, vy, wz):
    """Limita el comando para que ninguna rueda pase de RPM_MAX (|vx|+|vy|+L|wz|)."""
    v_rueda = config.PRESUPUESTO_RUEDA * config.RPM_MAX * 2 * math.pi / 60 * config.RADIO_RUEDA
    lin = abs(vx) + abs(vy)
    if lin > v_rueda:
        vx, vy, lin = vx * v_rueda / lin, vy * v_rueda / lin, v_rueda
    w_max = max(0.0, v_rueda - lin) / config.L_GEOM
    return vx, vy, CP.saturar(wz, w_max)


class Explorador(CP.Cruzador):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.cono = None                  # objetivo cono suelto en odom: {"c", "t"}
        self.descartados = []             # conos ya visitados sin pareja
        self.exploraciones = 0
        self.esquives = 0
        self.alrededor_cono = False       # el barrido actual es alrededor de un cono
        self._cand = None                 # puerta candidata vista en movimiento: (puerta, n)
        self._conos_obs = []
        self._wz_prev = 0.0
        self._lado = 1
        self._lados_probados = 0
        self._previo = None
        self.ignoradas = []               # [(centro odom, hasta t)] objetivos abandonados por obstaculos
        self._libres = {}                 # rumbo odom de cada vista del barrido -> pasillo libre al frente
        self._rumbo_explorar = None
        self._esc = None                  # datos de ESCAPAR
        self._ref = None                  # cono sin pareja: {"c", "lado_cam", "izq", "der"}
        self.frenando = False
        self.reintentos = 0
        self._reint = None
        self._t_mov = (0.0, 0.0)          # (t, recorrido) para detectar atasco

    # ------------------------------------------------------------ vision
    def _ignorada(self, c):
        ahora = time.monotonic()
        self.ignoradas = [(q, t) for q, t in self.ignoradas if t > ahora]
        return any(math.dist(c, q) < 0.5 for q, _ in self.ignoradas)

    def _ver(self, pose):
        puertas, hubo = super()._ver(pose)
        return [p for p in puertas if not self._ignorada(p["c"])], hubo

    def _cono_cercano(self, pose):
        """Cono suelto mas cercano del cuadro actual, en odom (sin los de puertas cruzadas ni descartados)."""
        mejor = None
        for k in self.vision.resultado["conos"]:
            if "xr" not in k or k["dist"] > self.a.alcance:
                continue
            c = a_global(pose, (k["xr"], k["yr"]))
            if any(math.dist(c, q) < 0.6 for q in self.cruzadas) or any(math.dist(c, q) < 0.45 for q in self.descartados) \
                    or self._ignorada(c):
                continue
            if mejor is None or k["dist"] < mejor[1]:
                mejor = (c, k["dist"])
        return mejor[0] if mejor else None

    def _puerta_en_movimiento(self, puertas, hubo):
        """Puerta confirmada en --confirmar cuadros seguidos mientras se mueve (sin girar rapido)."""
        if not hubo:
            return None
        if not puertas or abs(self._wz_prev) > config.VISION_WZ_MAX * 2:
            self._cand = None
            return None
        p = puertas[0]
        if self._cand and math.dist(self._cand[0]["c"], p["c"]) < 0.3:
            self._cand = (p, self._cand[1] + 1)
        else:
            self._cand = (p, 1)
        return p if self._cand[1] >= self.a.confirmar else None

    # ------------------------------------------------------------ transiciones
    def _barrer_desde(self, estado, motivo, yaw0, vistas_deg, alrededor=False, conservar_libres=False):
        self._a_buscar_datos(yaw0)
        self.vistas = [math.radians(v) for v in vistas_deg]
        self.alrededor_cono = alrededor
        self._conos_obs = []
        if not conservar_libres:
            self._libres = {}
        self.cambiar(estado, motivo)

    def _a_buscar(self, motivo, pose):
        self.puerta, self.cono, self._cand = None, None, None
        self._barrer_desde("BUSCAR", motivo, pose[2], [0])

    def _a_puerta(self, puerta, pose, motivo):
        self.puerta, self.cono, self._cand = dict(puerta), None, None
        self.esquives = 0
        self.reintentos = 0
        self.exploraciones = 0
        self._foto("puerta")
        x, y = a_local(pose, self.puerta["c"])
        self.cambiar("ACERCARSE", "puerta %d %s a %.2f m, %+.0f grados" % (
            len(self.cruzadas) + 1, motivo, math.hypot(x, y), math.degrees(math.atan2(y, x))))

    def _a_cono(self, c, pose, motivo):
        x, y = a_local(pose, c)
        rumbo = math.atan2(y, x)                         # > 0: a la izquierda del cuadro
        lado_cam = 0 if abs(rumbo) < math.radians(4) else (1 if rumbo > 0 else -1)
        self.puerta, self.cono = None, {"c": c, "t": time.monotonic(), "lado_cam": lado_cam}
        self.esquives = 0
        self.exploraciones = 0
        self.cambiar("ACERCARSE", "cono %s a %.2f m, %+.0f grados (%s del cuadro)" % (
            motivo, math.hypot(x, y), math.degrees(rumbo), {1: "izquierda", -1: "derecha", 0: "centro"}[lado_cam]))

    def _a_avanzar_b(self, motivo, pose):
        """Elige hacia donde explorar con lo que la falda vio en cada vista del barrido."""
        self.exploraciones += 1
        frente = self._libres.get(round(self.yaw0, 3))
        rumbo = self.yaw0
        if self.exploraciones % self.a.giro_cada == 0:
            rumbo = envolver(self.yaw0 + math.pi)        # el barrido solo cubre +-90: mirar atras
            motivo += "; media vuelta (%d barridos sin nada)" % self.exploraciones
        elif self._libres and (frente is None or frente < self.a.d_libre_explorar):
            mejor = max(self._libres.items(), key=lambda kv: (min(kv[1], 3.0), -abs(envolver(kv[0] - self.yaw0))))
            if mejor[1] < self.a.d_obst + 0.15:          # todo el frente tapado: media vuelta
                rumbo = envolver(self.yaw0 + math.pi)
                motivo += "; frente tapado, media vuelta"
            else:
                rumbo = mejor[0]
                motivo += "; voy a %+.0f grados (%.2f m libres)" % (math.degrees(envolver(rumbo - self.yaw0)), min(mejor[1], 9.99))
        self._yaw_av, self._r0, self._t_av = rumbo, self.odom.recorrido, None
        self.cambiar("AVANZAR_B", motivo)

    def _retomar(self, pose, motivo):
        if self.puerta or self.cono:
            if self.puerta:
                self.puerta["t"] = time.monotonic()
            if self.cono:
                self.cono["t"] = time.monotonic()
            return self.cambiar(self._previo if self._previo in ("ACERCARSE", "ATRAVESAR") else "ACERCARSE", motivo)
        self._a_buscar(motivo, pose)

    # ------------------------------------------------------------ obstaculos
    def _ignorar(self, pose):
        conos = list(self.puerta["conos"]) if self.puerta else []
        if self.cono:
            conos.append(self.cono["c"])
        return [(*a_local(pose, k), self.a.r_cono) for k in conos]

    def _libre(self, pose, direccion):
        libre = math.inf
        if self.falda is not None:
            libre = self.falda.pasillo(direccion, ignorar=self._ignorar(pose))
        if abs(envolver(direccion)) < math.radians(45) and getattr(self.loco, "ir_frente", False):
            libre = 0.0                                  # KY-032 frontal activo
        return libre

    def _bloqueado(self, pose, direccion):
        """True si entro a EVITAR (o ESCAPAR). Se llama antes de cada movimiento."""
        libre = self._libre(pose, direccion)
        if libre >= self.a.d_obst:
            return False
        self.cmd = (0.0, 0.0, 0.0)
        if self.puerta and self.estado == "ATRAVESAR":   # dentro de la puerta: casi seguro es un cono mal ubicado
            lado = self._lado_del_choque(pose)
            if lado:                                     # aprende: corre la puerta hacia el otro lado
                q = self.puerta
                nx, ny = -math.sin(q["u"]), math.cos(q["u"])
                k = -lado * self.a.corrimiento
                q["c"] = (q["c"][0] + k * nx, q["c"][1] + k * ny)
                q["conos"] = [(p[0] + k * nx, p[1] + k * ny) for p in q["conos"]]
            return self._a_reintento("algo a %.2f m al atravesar, %s" % (
                libre, {1: "a la izquierda", -1: "a la derecha", 0: "al centro"}[lado]), pose)
        self.esquives += 1
        if self.esquives > self.a.max_evitar and self.puerta and not self.puerta.get("virtual"):
            self.esquives = 0
            return self._a_reintento("%d esquives: reintento la puerta" % self.a.max_evitar, pose)
        if self.esquives > self.a.max_evitar:
            meta = self.puerta["c"] if self.puerta else (self.cono["c"] if self.cono else None)
            if meta is not None:
                self.ignoradas.append((meta, time.monotonic() + self.a.olvido_s))
            return self._a_escapar("%d esquives para el mismo objetivo: lo dejo %.0f s y exploro" % (
                self.esquives - 1, self.a.olvido_s), pose)
        izq = self._libre(pose, math.radians(60))
        der = self._libre(pose, math.radians(-60))
        self._lado = 1 if izq >= der else -1
        self._lados_probados = 0
        self._r0, self._t_lado = self.odom.recorrido, time.monotonic()
        self._previo = self.estado
        self._foto("obstaculo")
        self.cambiar("EVITAR", "algo a %.2f m (izq %.2f, der %.2f) -> %s" % (
            libre, min(izq, 9.99), min(der, 9.99), "izquierda" if self._lado > 0 else "derecha"))
        return True

    # ------------------------------------------------------------ estados quietos
    def _buscar(self, ahora, pose, puertas, hubo):
        """BUSCAR y BARRIDO: gira a cada vista, se queda quieto y mira. La primera puerta
        confirmada gana; si en una vista solo hay conos, va al mas cercano."""
        objetivo = envolver(self.yaw0 + self.vistas[self.i_vista])
        grados = math.degrees(self.vistas[self.i_vista])
        if self.sub == "girar":
            err = envolver(objetivo - pose[2])
            paso = self._err_prev is not None and err * self._err_prev < 0
            self._err_prev = err
            if abs(err) > math.radians(10) and not paso and ahora - self.t_sub < 3.0:
                self.cmd = (0.0, 0.0, math.copysign(self.a.w_giro, err))
                self.nota = "girando a %+.0f grados" % grados
                return
            self.sub, self.t_sub = "asentar", ahora
        if self.sub == "asentar":
            if ahora - self.t_sub < self.a.asentar_s:
                self.nota = "quieto"
                return
            self.sub, self.t_sub, self.obs, self._conos_obs = "mirar", ahora, [], []
            self._foto("%s_%+.0f" % (self.estado.lower(), grados))
        if hubo and self.vision.resultado["t"] > self.t_sub:
            if self.alrededor_cono and self._ref:
                self._lados_ref(pose)
            self.obs.append(puertas[0] if puertas else None)
            c = self._cono_cercano(pose)
            if c is not None:
                self._conos_obs.append(c)
            ultima = self.obs[-1]
            if ultima is not None:
                iguales = [p for p in self.obs if p is not None and math.dist(p["c"], ultima["c"]) < 0.3]
                if len(iguales) >= self.a.confirmar:
                    n = len(iguales)
                    return self._a_puerta({
                        "c": (sum(p["c"][0] for p in iguales) / n, sum(p["c"][1] for p in iguales) / n),
                        "u": math.atan2(sum(math.sin(p["u"]) for p in iguales), sum(math.cos(p["u"]) for p in iguales)),
                        "conos": ultima["conos"], "t": ultima["t"]}, pose, "(%s %+.0f)" % (self.estado, grados))
        if self.falda is not None:
            self._libres[round(objetivo, 3)] = self._libre(pose, 0.0)
        mirar = self.a.mirar_s * (1.5 if self.i_vista == 0 else 1.0)
        self.nota = "%s: mirando a %+.0f (%d/%d con puerta, %d con cono)" % (
            self.estado, grados, sum(p is not None for p in self.obs), len(self.obs), len(self._conos_obs))
        if ahora - self.t_sub < mirar:
            return
        if len(self._conos_obs) >= self.a.confirmar and not self.alrededor_cono:
            ultimo = self._conos_obs[-1]
            cerca = [c for c in self._conos_obs if math.dist(c, ultimo) < 0.3]
            if len(cerca) >= self.a.confirmar:
                n = len(cerca)
                return self._a_cono((sum(c[0] for c in cerca) / n, sum(c[1] for c in cerca) / n), pose,
                                    "(%s %+.0f)" % (self.estado, grados))
        self.i_vista += 1
        if self.i_vista < len(self.vistas):
            self.sub, self.t_sub, self._err_prev = "girar", ahora, None
            return
        if self.estado == "BUSCAR":
            return self._barrer_desde("BARRIDO", "nada al frente", self.yaw0, [30, -30, 60, -60, 90, -90],
                                      conservar_libres=True)
        if self.alrededor_cono and self._ref:
            return self._puerta_supuesta(pose)
        self._a_avanzar_b("nada en el barrido: avanzo %.1f m" % self.a.d_explorar, pose)

    _barrido = _buscar

    # ------------------------------------------------------------ cono sin pareja
    def _lados_ref(self, pose):
        """Cuenta conos (no pareja valida) a la izquierda / derecha del cono de referencia, vistos
        desde donde se detuvo el robot."""
        r = self._ref
        dx, dy = r["c"][0] - r["desde"][0], r["c"][1] - r["desde"][1]
        for k in self.vision.resultado["conos"]:
            if "xr" not in k:
                continue
            c = a_global(pose, (k["xr"], k["yr"]))
            dist = math.dist(c, r["c"])
            if 0.25 < dist < 1.2:
                cruz = dx * (c[1] - r["c"][1]) - dy * (c[0] - r["c"][0])
                r["izq" if cruz > 0 else "der"] += 1

    def _puerta_supuesta(self, pose):
        """El cono es el izquierdo o el derecho de una puerta; arma la puerta con la pareja supuesta."""
        r = self._ref
        if r["izq"] == 0 and r["der"] > 0:
            lado, razon = 1, "nada a su izquierda"
        elif r["der"] == 0 and r["izq"] > 0:
            lado, razon = -1, "nada a su derecha"
        elif r["lado_cam"] != 0:
            lado, razon = r["lado_cam"], "aparecio a la %s del cuadro" % ("izquierda" if r["lado_cam"] > 0 else "derecha")
        else:
            lado, razon = 1, "sin pistas (supuesto)"
        dx, dy = r["c"][0] - r["desde"][0], r["c"][1] - r["desde"][1]
        n = math.hypot(dx, dy) or 1.0
        ux, uy = dx / n, dy / n                          # direccion de cruce: desde el robot hacia el cono
        # cono izquierdo (lado=1): la pareja esta a su derecha = rotar u -90 grados
        px, py = (uy, -ux) if lado > 0 else (-uy, ux)
        sep = self.a.separacion
        otro = (r["c"][0] + sep * px, r["c"][1] + sep * py)
        centro = (r["c"][0] + sep / 2 * px, r["c"][1] + sep / 2 * py)
        self.puerta = {"c": centro, "u": math.atan2(uy, ux), "conos": [r["c"], otro],
                       "t": time.monotonic(), "virtual": True}
        self.cono, self._cand, self.esquives = None, None, 0
        self.reintentos = 0
        self._ref = None
        self._r0 = self.odom.recorrido
        self._foto("cono_%s" % ("izquierdo" if lado > 0 else "derecho"))
        self.cambiar("RETROCEDER", "cono sin pareja: es el %s (%s); paso por su %s" % (
            "IZQUIERDO" if lado > 0 else "DERECHO", razon, "derecha" if lado > 0 else "izquierda"))

    def _retroceder(self, ahora, pose, puertas, hubo):
        atras = getattr(self.perc, "ir_trasero", False)
        movido = self.odom.recorrido - self._r0
        if atras or movido >= self.a.d_retro or ahora - self.t_estado > 2.5:
            self.puerta["t"] = ahora
            x, y = a_local(pose, self.puerta["c"])
            return self.cambiar("ACERCARSE", "puerta supuesta a %.2f m, %+.0f grados" % (
                math.hypot(x, y), math.degrees(math.atan2(y, x))))
        self.cmd = (-self.a.v_lenta, 0.0, 0.0)
        self.nota = "retrocediendo %.2f m" % movido

    # ------------------------------------------------------------ reintento de puerta
    def _lado_del_choque(self, pose):
        """+1 si lo mas cercano al frente esta a la izquierda, -1 a la derecha, 0 sin datos."""
        if self.falda is None or not hasattr(self.falda, "puntos"):
            return 0
        frente = [(x, y) for x, y, _ in self.falda.puntos() if x > 0 and abs(y) < 0.35]
        if not frente:
            return 0
        x, y = min(frente, key=lambda p: math.hypot(*p))
        return 0 if abs(y) < 0.02 else (1 if y > 0 else -1)

    def _a_reintento(self, motivo, pose):
        q = self.puerta
        self.reintentos += 1
        if q.get("virtual") and self.reintentos > self.a.max_reintentos:
            self.ignoradas.append((q["c"], time.monotonic() + self.a.olvido_s))
            return self._a_escapar("puerta supuesta: %d reintentos, la dejo" % self.a.max_reintentos, pose)
        self._reint = {"fase": "volver", "t0": time.monotonic()}
        self.cmd = (0.0, 0.0, 0.0)
        self._foto("reintento")
        self.cambiar("REINTENTO", "%s (reintento %d)" % (motivo, self.reintentos))
        return True

    def _reintento(self, ahora, pose, puertas, hubo):
        q, r = self.puerta, self._reint
        if r["fase"] == "volver":
            ux, uy = math.cos(q["u"]), math.sin(q["u"])
            punto = (q["c"][0] - self.a.d_reintento * ux, q["c"][1] - self.a.d_reintento * uy)
            ex, ey = a_local(pose, punto)
            e = math.hypot(ex, ey)
            rel = envolver(q["u"] - pose[2])
            if e < 0.10 or ahora - r["t0"] > 6:
                r["fase"], r["t0"] = "mirar", ahora
                return
            v = min(self.a.v_evitar, self.a.k_pos * e + 0.05)
            self.cmd = (v * ex / e, v * ey / e, CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
            self.nota = "volviendo %.2f m (atras de la puerta)" % e
            return
        # mirar: quieto, la camara corrige la puerta guardada
        self._fundir(puertas)
        if ahora - r["t0"] < self.a.asentar_s + self.a.mirar_s:
            self.nota = "quieto mirando la puerta"
            return
        q["t"] = ahora
        self.cambiar("ACERCARSE", "reintento %d" % self.reintentos)

    # ------------------------------------------------------------ estados en movimiento
    def _acercarse(self, ahora, pose, puertas, hubo):
        if self.cono is not None:
            return self._acercarse_cono(ahora, pose, puertas, hubo)
        self._fundir(puertas)
        q = self.puerta
        c_loc = a_local(pose, q["c"])
        d_c = math.hypot(*c_loc)
        self._corregir_con_falda(pose)
        if q.get("virtual"):
            q["t"] = ahora                               # supuesta: no se pierde (la vision la corrige si la ve)
        if ahora - q["t"] > self.a.perdido_s and d_c > self.a.d_compromiso:
            return self._a_buscar("(perdi la puerta a %.2f m)" % d_c, pose)
        if ahora - self.t_estado > self.a.alinear_s:
            return self._a_reintento("%.0f s acercandose sin alinear" % self.a.alinear_s, pose)
        ux, uy = math.cos(q["u"]), math.sin(q["u"])
        dx, dy = pose[0] - q["c"][0], pose[1] - q["c"][1]
        avance, lateral = dx * ux + dy * uy, -dx * uy + dy * ux
        rel = envolver(q["u"] - pose[2])
        punto = (q["c"][0] - self.a.d_aprox * ux, q["c"][1] - self.a.d_aprox * uy)
        ex, ey = a_local(pose, punto)
        e = math.hypot(ex, ey)
        eth = rel if d_c < self.a.d_aprox + 0.15 else math.atan2(c_loc[1], c_loc[0])
        listo = e < self.a.tol_pos and abs(eth) < math.radians(self.a.tol_rumbo)
        if listo or avance > -0.15:
            return self.cambiar("ATRAVESAR", "%s (%.2f m del centro, lateral %+.2f, %+.0f grados)" % (
                "alineado" if listo else "ya en la puerta", d_c, lateral, math.degrees(rel)))
        v = min(self.a.vel, self.a.k_pos * e)
        vx, vy = (v * ex / e, v * ey / e) if e > 1e-6 else (0.0, 0.0)
        if abs(eth) > math.radians(35):
            vx, vy = 0.3 * vx, 0.3 * vy
        if self._bloqueado(pose, math.atan2(vy, vx)):
            return
        self.cmd = (vx, vy, CP.saturar(self.a.k_rumbo * eth, config.W_MAX))
        self.nota = "puerta: %.2f m del punto, %+.0f grados" % (e, math.degrees(eth))

    def _acercarse_cono(self, ahora, pose, puertas, hubo):
        p = self._puerta_en_movimiento(puertas, hubo)
        if p is not None:
            return self._a_puerta(p, pose, "(pareja del cono)")
        if hubo and abs(self._wz_prev) < config.VISION_WZ_MAX * 2:
            c = self._cono_cercano(pose)
            if c is not None and math.dist(c, self.cono["c"]) < 0.4:
                k = self.cono["c"]
                self.cono.update(c=(k[0] + 0.5 * (c[0] - k[0]), k[1] + 0.5 * (c[1] - k[1])), t=ahora)
        k_loc = a_local(pose, self.cono["c"])
        d = math.hypot(*k_loc)
        rumbo = math.atan2(k_loc[1], k_loc[0])
        if d < self.a.d_cono or ahora - self.t_estado > self.a.alinear_s:
            self.descartados.append(self.cono["c"])
            self._ref = {"c": self.cono["c"], "lado_cam": self.cono.get("lado_cam", 0), "izq": 0, "der": 0,
                         "desde": (pose[0], pose[1])}
            return self._barrer_desde("BARRIDO", "junto al cono (%.2f m): busco su pareja" % d, pose[2] + rumbo,
                                      [0, 20, -20, 40, -40], alrededor=True)
        if ahora - self.cono["t"] > self.a.perdido_s and d > self.a.d_compromiso:
            self.descartados.append(self.cono["c"])
            return self._a_buscar("(perdi el cono)", pose)
        v = min(self.a.vel, self.a.k_pos * (d - self.a.d_cono) + 0.1)
        vx, vy = v * math.cos(rumbo), v * math.sin(rumbo)
        if abs(rumbo) > math.radians(35):
            vx, vy = 0.3 * vx, 0.3 * vy
        if self._bloqueado(pose, rumbo):
            return
        self.cmd = (vx, vy, CP.saturar(self.a.k_rumbo * rumbo, config.W_MAX))
        self.nota = "cono a %.2f m, %+.0f grados" % (d, math.degrees(rumbo))

    def _corregir_con_falda(self, pose):
        """Corrige en lateral la puerta guardada con los puntos de la falda junto a cada cono."""
        q = self.puerta
        if self.falda is None or not hasattr(self.falda, "puntos") or math.dist(pose[:2], q["c"]) > 1.2:
            return
        pts = self.falda.puntos()
        c, s = math.cos(pose[2]), math.sin(pose[2])
        desv = []
        for k in q["conos"]:
            kx, ky = a_local(pose, k)
            cerca = [(x, y) for x, y, _ in pts if math.hypot(x - kx, y - ky) < self.a.r_match]
            if len(cerca) < 2:
                continue
            mx, my = sum(p[0] for p in cerca) / len(cerca), sum(p[1] for p in cerca) / len(cerca)
            r = math.hypot(mx, my) or 1.0
            mx, my = mx + 0.03 * mx / r, my + 0.03 * my / r   # del borde al eje del cono (~3 cm de radio a esa altura)
            ex, ey = mx - kx, my - ky                          # error en marco robot -> odom
            desv.append((c * ex - s * ey, s * ex + c * ey))
        if not desv:
            return
        dx = sum(d[0] for d in desv) / len(desv)
        dy = sum(d[1] for d in desv) / len(desv)
        nx, ny = -math.sin(q["u"]), math.cos(q["u"])           # eje lateral de la puerta
        lat = 0.3 * (dx * nx + dy * ny)
        q["c"] = (q["c"][0] + lat * nx, q["c"][1] + lat * ny)
        q["conos"] = [(k[0] + lat * nx, k[1] + lat * ny) for k in q["conos"]]

    def _atravesar(self, ahora, pose, puertas, hubo):
        q = self.puerta
        ux, uy = math.cos(q["u"]), math.sin(q["u"])
        dx, dy = pose[0] - q["c"][0], pose[1] - q["c"][1]
        avance = dx * ux + dy * uy
        if avance < -0.35:                               # los conos aun se ven: la vision corrige
            self._fundir(puertas)
        if avance < 0.10:
            self._corregir_con_falda(pose)
        dx, dy = pose[0] - q["c"][0], pose[1] - q["c"][1]
        avance, lateral = dx * ux + dy * uy, -dx * uy + dy * ux
        if avance >= self.a.d_salida:
            self.cruzadas.append(q["c"])
            self.reg.evento("Puerta %d cruzada (desvio lateral %.2f m, %d reintentos)" % (
                len(self.cruzadas), lateral, self.reintentos))
            self._r0 = self.odom.recorrido
            return self.cambiar("AVANZAR", "cruce la puerta %d" % len(self.cruzadas))
        if ahora - self.t_estado > self.a.cruzar_s:
            return self._a_reintento("%.0f s atravesando" % self.a.cruzar_s, pose)
        if abs(lateral) > self.a.tol_cruce and -0.30 < avance < 0.05:   # chocaria con un cono
            return self._a_reintento("corrido %+.2f m antes de la linea de conos" % lateral, pose)
        v_lat = CP.saturar(-self.a.k_pos * lateral, 0.15)
        rel = envolver(q["u"] - pose[2])
        c, s = math.cos(rel), math.sin(rel)
        vx, vy = c * self.a.v_cruce - s * v_lat, s * self.a.v_cruce + c * v_lat
        if math.hypot(vx, vy) > 0.05 and self._bloqueado(pose, math.atan2(vy, vx)):
            return
        self.cmd = (vx, vy, CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "%+.2f m del centro, lateral %+.2f m" % (avance, lateral)

    def _avanzar(self, ahora, pose, puertas, hubo):
        """Tras cruzar: se aleja --d-avance siguiendo la normal de la puerta."""
        p = self._puerta_en_movimiento(puertas, hubo)
        if p is not None:
            return self._a_puerta(p, pose, "(vista al avanzar)")
        hecho = self.odom.recorrido - self._r0
        if hecho >= self.a.d_avance or ahora - self.t_estado > 6:
            return self._a_buscar("(avance %.2f m)" % hecho, pose)
        rel = envolver(self.puerta["u"] - pose[2]) if self.puerta else 0.0
        if self._libre(pose, rel) < self.a.d_obst:
            return self._a_buscar("(obstaculo al avanzar)", pose)
        self.cmd = (self.a.v_cruce * math.cos(rel), self.a.v_cruce * math.sin(rel),
                    CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "%.2f / %.2f m" % (hecho, self.a.d_avance)

    def _avanzar_b(self, ahora, pose, puertas, hubo):
        """Sin nada en el barrido: avanza --d-explorar y repite el barrido. Si ve algo, va."""
        p = self._puerta_en_movimiento(puertas, hubo)
        if p is not None:
            return self._a_puerta(p, pose, "(vista explorando)")
        hecho = self.odom.recorrido - self._r0
        libre = self._libre(pose, 0.0) if abs(envolver(self._yaw_av - pose[2])) < math.radians(30) else math.inf
        fin = None
        if hecho >= self.a.d_explorar:
            fin = "avance %.2f m" % hecho
        elif libre < self.a.d_obst:
            fin = "obstaculo a %.2f m tras %.2f m" % (libre, hecho)
        elif ahora - self.t_estado > 10:
            fin = "10 s avanzando (%.2f m)" % hecho
        if fin:
            if libre < self.a.d_obst and hecho < 0.15:   # ni arranco: algo enfrente, salir de ahi
                return self._a_escapar("explorando, " + fin, pose)
            return self._barrer_desde("BARRIDO", fin, self._yaw_av, [0, 30, -30, 60, -60, 90, -90])
        rel = envolver(self._yaw_av - pose[2])
        if abs(rel) > math.radians(30):                  # termino el barrido mirando a un lado: primero gira
            self.cmd = (0.0, 0.0, math.copysign(self.a.w_giro, rel))
            self._r0 = self.odom.recorrido
            self.nota = "volviendo al rumbo de avance (%+.0f grados)" % math.degrees(rel)
            return
        self.cmd = (self.a.v_explorar, 0.0, CP.saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "%.2f / %.1f m, libre %.2f m" % (hecho, self.a.d_explorar, min(libre, 9.99))

    def _evitar(self, ahora, pose, puertas, hubo):
        if self.puerta:
            self._fundir(puertas)
        rumbo_lat = self._lado * math.radians(60)
        if self._libre(pose, rumbo_lat) < 0.12:          # ese lado esta ocupado
            if self._lados_probados >= 1:
                return self._a_escapar("EVITAR sin salida por ningun lado", pose)
            self._lados_probados += 1
            self._lado, self._t_lado = -self._lado, ahora
            self.reg.evento("EVITAR: lado bloqueado, pruebo el otro")
            return
        v = self.a.v_evitar
        self.cmd = (v * math.cos(rumbo_lat), v * math.sin(rumbo_lat), 0.0)
        meta = self.puerta["c"] if self.puerta else (self.cono["c"] if self.cono else None)
        if meta is not None:
            m = a_local(pose, meta)
            libre = self._libre(pose, math.atan2(m[1], m[0]))
        else:
            libre = self._libre(pose, 0.0)
        movido = self.odom.recorrido - self._r0
        self.nota = "lateral %.2f m, paso libre %.2f m" % (movido, min(libre, 9.99))
        if (libre > config.D_LIBRE_OBST and movido > 0.10) or movido > self.a.max_lateral or ahora - self.t_estado > 12:
            self._retomar(pose, "retomo el objetivo (lateral %.2f m)" % movido)

    # ------------------------------------------------------------ escapar (nunca bloqueado)
    def _a_escapar(self, motivo, pose):
        izq = self._libre(pose, math.radians(90))
        der = self._libre(pose, math.radians(-90))
        lado = 1 if izq >= der else -1
        self._esc = {"fase": "lateral", "lado": lado, "r0": self.odom.recorrido, "t0": time.monotonic(),
                     "probados": 0, "yaw0": pose[2]}
        self._foto("escapar")
        self.cmd = (0.0, 0.0, 0.0)
        self.cambiar("ESCAPAR", "%s (izq %.2f, der %.2f)" % (motivo, min(izq, 9.99), min(der, 9.99)))
        return True

    def _fase(self, fase, ahora):
        e = self._esc
        e["fase"], e["r0"], e["t0"] = fase, self.odom.recorrido, ahora
        self.reg.evento("ESCAPAR: " + fase)

    def _escapar(self, ahora, pose, puertas, hubo):
        e = self._esc
        movido = self.odom.recorrido - e["r0"]
        t = ahora - e["t0"]
        if e["fase"] == "lateral":
            rumbo = e["lado"] * math.pi / 2
            if self._libre(pose, rumbo) < 0.12 or (t > 1.5 and movido < 0.03):   # tapado o no se mueve
                if e["probados"] == 0:
                    e["probados"], e["lado"] = 1, -e["lado"]
                    return self._fase("lateral (otro lado)", ahora)
                return self._fase("reversa", ahora)
            if movido >= self.a.d_lateral or t > 4:
                return self._fase("girar", ahora)
            self.cmd = (0.0, e["lado"] * self.a.v_evitar, 0.0)
            self.nota = "lateral %s %.2f m" % ("izq" if e["lado"] > 0 else "der", movido)
            return
        if e["fase"] == "reversa":
            atras = getattr(self.perc, "ir_trasero", False)
            if atras or movido >= self.a.d_reversa or t > 3:
                return self._fase("girar", ahora)
            self.cmd = (-self.a.v_evitar, 0.0, 0.0)
            self.nota = "reversa %.2f m" % movido
            return
        # girar: hacia el lado mas libre (o media vuelta si el frente sigue tapado)
        if "meta" not in e:
            izq, der = self._libre(pose, math.radians(60)), self._libre(pose, math.radians(-60))
            frente = self._libre(pose, 0.0)
            if max(izq, der) < self.a.d_obst + 0.15 and frente < self.a.d_obst + 0.15:
                giro = math.pi
            else:
                giro = math.pi / 2 if izq >= der else -math.pi / 2
            e["meta"] = envolver(pose[2] + giro)
            e["t0"] = ahora
        err = envolver(e["meta"] - pose[2])
        if abs(err) < math.radians(12) or ahora - e["t0"] > 4:
            self.esquives = 0
            return self._a_buscar("(sali del obstaculo)", pose)
        self.cmd = (0.0, 0.0, math.copysign(self.a.w_giro, err))
        self.nota = "girando %+.0f grados" % math.degrees(err)

    # ------------------------------------------------------------ un paso (20 Hz)
    def paso(self):
        ahora = time.monotonic()
        armado = self.loco.armado
        pose = self.odom.pose_odom()
        if armado and not self._armado_antes:
            self._avance = (ahora, self.odom.recorrido)
            self.exploraciones = 0
            self._a_buscar("(armado)", pose)
        if not armado and self._armado_antes:
            self.cambiar("ESPERA", "(paro)")
        self._armado_antes = armado
        self.perc.keepalive()
        puertas, hubo = self._ver(pose)
        self.cmd = (0.0, 0.0, 0.0)
        if armado and self.estado in ACTIVOS:
            getattr(self, "_" + self.estado.lower())(ahora, pose, puertas, hubo)
            self._vigilar(ahora, pose)
        self.cmd = self._frenar(pose, self.cmd)
        self.cmd = presupuesto(*self.cmd)
        self._wz_prev = self.cmd[2]
        if armado:
            self.loco.velocidad(*self.cmd)
        return self.cmd

    def _frenar(self, pose, cmd):
        """Algo a menos de --d-lento en la direccion de avance (menos los conos del objetivo):
        baja la velocidad lineal a --v-lenta. No toca el giro ni la reversa."""
        vx, vy, wz = cmd
        v = math.hypot(vx, vy)
        self.frenando = False
        if v <= self.a.v_lenta or vx < 0:
            return cmd
        rumbo = math.atan2(vy, vx)
        ign = self._ignorar(pose) if self.estado in ("ACERCARSE", "ATRAVESAR", "REINTENTO") else ()
        libre = self.falda.pasillo(rumbo, ignorar=ign) if self.falda is not None else math.inf
        if abs(rumbo) < math.radians(45) and getattr(self.loco, "ir_frente", False):
            libre = 0.0
        if libre >= self.a.d_lento:
            return cmd
        self.frenando = True
        k = self.a.v_lenta / v
        return vx * k, vy * k, wz

    def _vigilar(self, ahora, pose):
        """Atasco: se le pide avanzar y la odometria no se mueve (algo que los sensores no ven,
        una rueda trabada, el borde de una mesa). Solo cuenta con comando lineal."""
        t0, d0 = self._avance
        pide = math.hypot(self.cmd[0], self.cmd[1]) > 0.05
        if not pide or self.estado in QUIETOS or self.odom.recorrido - d0 > 0.05:
            self._avance = (ahora, self.odom.recorrido)
        elif ahora - t0 > self.a.atasco_s:
            self._avance = (ahora, self.odom.recorrido)
            if self.estado == "ESCAPAR":                 # tampoco sale escapando: siguiente fase
                fases = {"lateral": "reversa", "reversa": "girar"}
                if self._esc["fase"] in fases:
                    self._fase(fases[self._esc["fase"]], ahora)
                return
            if self.puerta and self.estado in ("ACERCARSE", "ATRAVESAR"):
                return self._a_reintento("atascado %.0f s sin avanzar" % self.a.atasco_s, pose)
            self._a_escapar("atascado %.0f s sin avanzar en %s" % (self.a.atasco_s, self.estado), pose)

    def linea(self):
        return super().linea() + "  | barridos %d  esquives %d%s" % (
            self.exploraciones, self.esquives, "  FRENANDO" if self.frenando else "")


def opciones(p):
    # velocidades mas altas que cruzar_puertas.py (30 nov: iba lento en el aula)
    p.set_defaults(vel=0.34, v_cruce=0.32, w_giro=2.3, asentar_s=0.25, mirar_s=0.6, confirmar=2,
                   r_cono=0.25, perdido_s=2.5)   # alineacion y cruce: los de cruzar_puertas.py
    g = p.add_argument_group("explorar_aula")
    g.add_argument("--perfil", default="aula_prueba", help="perfil de color de config_conos.json (aula_prueba)")
    g.add_argument("--sin-barrido", action="store_true", help="TF-Luna fijo al frente (plan B del servo)")
    g.add_argument("--d-compromiso", type=float, default=1.0,
                   help="mas cerca de la puerta que esto ya no la suelta aunque no la vea, m")
    g.add_argument("--d-cono", type=float, default=1.0,
                   help="se detiene a esta distancia de un cono suelto para buscar su pareja (a 1 m entra la pareja en el cuadro), m")
    g.add_argument("--d-avance", type=float, default=0.40, help="avance despues de cruzar (ademas de --d-salida), m")
    g.add_argument("--d-explorar", type=float, default=1.0, help="avance entre barridos cuando no ve nada, m")
    g.add_argument("--v-explorar", type=float, default=0.32, help="velocidad al avanzar explorando, m/s")
    g.add_argument("--giro-cada", type=int, default=3, help="cada tantos barridos seguidos sin nada da media vuelta")
    g.add_argument("--d-libre-explorar", type=float, default=1.0,
                   help="si al frente hay menos que esto libre, explora hacia la vista mas libre del barrido, m")
    g.add_argument("--tol-cruce", type=float, default=0.15,
                   help="corrido mas que esto antes de la linea de conos: reintento (0.25 libre - 0.10 medio robot), m")
    g.add_argument("--r-match", type=float, default=0.22,
                   help="puntos de la falda a menos de esto de un cono guardado corrigen la puerta, m")
    g.add_argument("--corrimiento", type=float, default=0.06,
                   help="si al atravesar topa un cono de un lado, corre la puerta esto hacia el otro antes de reintentar, m")
    g.add_argument("--d-reintento", type=float, default=0.90, help="punto al que vuelve antes del centro para reintentar, m")
    g.add_argument("--max-reintentos", type=int, default=3, help="reintentos de una puerta SUPUESTA antes de dejarla")
    g.add_argument("--d-lento", type=float, default=0.30, help="algo a menos de esto al frente: baja a --v-lenta, m")
    g.add_argument("--v-lenta", type=float, default=0.17,
                   help="velocidad lineal cerca de objetos, m/s (no bajar de ~0.16: los motores no arrancan)")
    g.add_argument("--d-retro", type=float, default=0.15, help="retroceso antes de pasar junto a un cono sin pareja, m")
    g.add_argument("--d-obst", type=float, default=0.30, help="obstaculo a menos de esto (desde el borde): EVITAR, m")
    g.add_argument("--v-evitar", type=float, default=0.20, help="velocidad al esquivar, m/s")
    g.add_argument("--max-lateral", type=float, default=0.8, help="maximo desplazamiento en un esquive, m")
    g.add_argument("--max-evitar", type=int, default=4, help="esquives para el mismo objetivo antes de dejarlo y explorar")
    g.add_argument("--olvido-s", type=float, default=20.0, help="tiempo que ignora un objetivo abandonado por obstaculos, s")
    g.add_argument("--d-lateral", type=float, default=0.35, help="desplazamiento lateral al escapar, m")
    g.add_argument("--d-reversa", type=float, default=0.30, help="reversa al escapar si no hay lateral, m")
    g.add_argument("--atasco-s", type=float, default=4.0, help="pidiendo avance sin moverse este tiempo: ESCAPAR, s")


def argumentos(lista=None):
    return CP.argumentos(lista, extra=opciones, descripcion=__doc__)


def main():
    args = argumentos()
    args.sin_camara = False
    config.CONO_SEPARACION_M = args.separacion
    args.tol_sep = max(args.tol_sep, config.CONO_SEPARACION_TOL_M)   # importa pasar entre ellos, no la medida

    reg = Registro(activo=not args.sin_registro)
    if reg.carpeta:
        reg.evento("Registro en " + reg.carpeta)
    odom, falda, loco, perc, vision = robot.construir(args, reg)
    vision.buscar_aruco_siempre = False
    if hasattr(vision, "usar_perfil"):
        if not vision.usar_perfil(args.perfil):
            loco.parar()
            raise SystemExit("No existe el perfil de color '%s' en config_conos.json. Crearlo con "
                             "ver_camara.py --perfil %s (y Guardar) o usar --perfil OTRO." % (args.perfil, args.perfil))
        print("Perfil de color: %s" % args.perfil)
    if hasattr(vision, "cfg"):
        if args.alto_cono:
            vision.cfg["alto_cono_m"] = args.alto_cono
        print("Alto de cono: %.3f m (--alto-cono si estos conos son otros)." % vision.cfg["alto_cono_m"])
    if args.sin_barrido or config.BARRIDO_AMPLITUD_DEG == 0:
        perc.enviar("F", 0)
        print("TF-Luna FIJO al frente (falda con un solo rayo).")
    else:
        perc.barrer()
        print("TF-Luna barriendo +-%d grados a %d grados/s." % (config.BARRIDO_AMPLITUD_DEG, config.BARRIDO_VEL_DPS))
    reg.evento("explorar_aula: perfil %s, barrido TF %s" % (
        args.perfil, "no" if args.sin_barrido else config.BARRIDO_AMPLITUD_DEG))
    ex = Explorador(loco, perc, vision, odom, reg, args, falda)
    if not args.sim:
        from buscar_conos import hilo_enter
        threading.Thread(target=hilo_enter, args=(loco,), daemon=True).start()

    corriendo = [True]
    signal.signal(signal.SIGINT, lambda *_: corriendo.__setitem__(0, False))
    signal.signal(signal.SIGTERM, lambda *_: corriendo.__setitem__(0, False))
    print("Puertas de %.2f m +- %.2f entre centros. Obstaculos a < %.2f m: esquiva. "
          "BOTON (o Enter) arranca; otra vez = paro. Ctrl+C sale." % (args.separacion, args.tol_sep, args.d_obst), flush=True)
    t_ini = t_imp = time.monotonic()
    try:
        while corriendo[0]:
            t0 = time.monotonic()
            ex.paso()
            pm = odom.pose_odom()
            reg.nav({"estado": ex.estado, "x": "%.3f" % pm[0], "y": "%.3f" % pm[1], "th": "%.3f" % pm[2],
                     "vx": "%.3f" % ex.cmd[0], "vy": "%.3f" % ex.cmd[1], "wz": "%.3f" % ex.cmd[2],
                     "cruzadas": len(ex.cruzadas), "barridos": ex.exploraciones, "esquives": ex.esquives,
                     "frenando": int(ex.frenando), "reintentos": ex.reintentos})
            if t0 - t_imp >= 1.0:
                t_imp = t0
                print("%-70s pose %.2f %.2f %4.0f  conos %d  fps %.0f" % (
                    ex.linea(), pm[0], pm[1], math.degrees(pm[2]), len(vision.resultado["conos"]),
                    getattr(vision, "fps", 0)), flush=True)
            reg.vaciar()
            if args.max_s and t0 - t_ini > args.max_s:
                break
            time.sleep(max(0.0, config.PERIODO_CMD_S - (time.monotonic() - t0)))
    finally:
        loco.parar()
        perc.enviar("F", 0)
        ex.cerrar()
        reg.evento("Fin. Estado %s, puertas cruzadas %d. Enlaces: loco %s perc %s" % (
            ex.estado, len(ex.cruzadas), loco.stats, perc.stats))
        reg.cerrar()
    return ex


if __name__ == "__main__":
    main()
