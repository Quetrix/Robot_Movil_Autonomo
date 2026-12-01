#!/usr/bin/env python3
"""Exploracion libre en interiores (aula o laboratorio) con conos y obstaculos: va de puerta en
puerta buscando siempre la pareja de conos mas cercana, sin croquis. Reusa la maquina de
cruzar_puertas.py (BUSCAR / ALINEAR / CRUZAR, ya probada) y agrega cuatro cosas:

  1. PAREJA: si al buscar no hay puerta pero si un cono suelto cerca (< --d-cono-cerca), gira hacia
     el y barre alrededor (0, +-25, +-50 grados) para encontrar su pareja.
  2. AVANZAR + GIRO360: si no hay puerta ni cono cerca, avanza --d-explorar (1 m) y gira en el sitio
     una vuelta completa mirando cada 30 grados. Va a la puerta MAS CERCANA que vio; prefiere una
     nueva, pero si solo ve la que acaba de cruzar, la vuelve a cruzar. Si en --max-exploraciones
     vueltas seguidas no ve nada: TERMINADO.
  3. EVITAR: obstaculos (TF-Luna fijo al frente, Sharp a +-45, KY-032 frontal). Si algo queda a menos
     de --d-obst en la direccion de avance (sin contar los conos de la puerta), se desplaza en
     diagonal (+-60 grados) hacia el lado mas libre hasta que el paso a la puerta queda libre, y
     vuelve a ALINEAR. Al explorar, un obstaculo al frente solo corta el avance y empieza el giro.
     Mas de --max-evitar esquives para la misma puerta: BLOQUEADO.
  4. Perfil de color fijo (--perfil, por defecto aula_prueba). Si no existe en config_conos.json,
     no arranca (crearlo antes con ver_camara.py --perfil aula_prueba).

    python3 explorar_aula.py                         # perfil aula_prueba, conos de 23 cm
    python3 explorar_aula.py --d-obst 0.40           # esquiva antes
    python3 explorar_aula.py --sim --max-s 120       # logica sin robot

SIN VISOR: no abre ningun puerto ni transmite la camara (menos carga en la Pi). Lo que se ve queda en
registros/<fecha>/: eventos.txt, nav.csv, vision.csv y fotos al empezar cada vista y en cada decision.
ARRANQUE: BOTON del robot o Enter en esta terminal; otra vez = PARO. Ctrl+C para y sale.
No abrir a la vez robot.py, ver_camara.py, cruzar_puertas.py, buscar_conos.py ni diagnostico.py.
Las opciones de cruzar_puertas.py (--vel, --vistas, --d-aprox, --alto-cono, ...) tambien sirven aqui.

ESTADOS
  ESPERA -boton-> BUSCAR --puerta--> ALINEAR --> CRUZAR --> BUSCAR ...
                    | sin puerta, cono cerca --> PAREJA --puerta--> ALINEAR
                    | nada (o PAREJA sin puerta) --> AVANZAR (1 m) --> GIRO360 --puerta mas cercana--> ALINEAR
                                                                        | nada --> AVANZAR (o TERMINADO)
  ALINEAR / CRUZAR --obstaculo--> EVITAR --paso libre--> ALINEAR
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

BARRIDOS = ("BUSCAR", "PAREJA", "GIRO360")
MOVIMIENTO = ("ALINEAR", "CRUZAR", "EVITAR", "AVANZAR")


class Explorador(CP.Cruzador):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.vistas_buscar = list(self.vistas)
        self.incluir_cruzadas = False      # en GIRO360 tambien vale la puerta ya cruzada
        self.conos_vistos = []             # conos sueltos cercanos, en odom
        self.hallazgos = []                # puertas vistas en GIRO360, en odom
        self.exploraciones = 0             # vueltas seguidas sin encontrar nada
        self.n_cruzadas = 0
        self.esquives = 0                  # para la puerta actual
        self._lado = 1

    # ------------------------------------------------------------ vision
    def _ver(self, pose):
        if not self.incluir_cruzadas:
            return super()._ver(pose)
        guardadas, self.cruzadas = self.cruzadas, []
        try:
            return super()._ver(pose)
        finally:
            self.cruzadas = guardadas

    def _anotar_conos(self, pose):
        """Conos sueltos cercanos del cuadro actual (no los de puertas ya cruzadas)."""
        for k in self.vision.resultado["conos"]:
            if "xr" not in k or k["dist"] > self.a.d_cono_cerca:
                continue
            c = a_global(pose, (k["xr"], k["yr"]))
            if any(math.dist(c, q) < 0.6 for q in self.cruzadas):
                continue
            self.conos_vistos.append(c)

    # ------------------------------------------------------------ transiciones
    def _iniciar_barrido(self, estado, motivo, yaw0, vistas_deg=None, vistas=None):
        self._a_buscar_datos(yaw0)
        self.vistas = vistas if vistas is not None else [math.radians(v) for v in vistas_deg]
        self.cambiar(estado, motivo)

    def _a_buscar(self, motivo, pose):
        self.puerta = None
        self.incluir_cruzadas = False
        self.conos_vistos = []
        self.esquives = 0
        self._iniciar_barrido("BUSCAR", motivo, pose[2], vistas=self.vistas_buscar)

    def _a_avanzar(self, motivo, pose):
        if self.exploraciones >= self.a.max_exploraciones:
            return self.cambiar("TERMINADO", "%d vueltas sin puertas (cruzadas %d)" % (
                self.exploraciones, len(self.cruzadas)))
        self._yaw_av, self._r0 = pose[2], self.odom.recorrido
        self.cambiar("AVANZAR", motivo)

    def _a_alinear(self, puerta, pose, motivo):
        self.puerta = dict(puerta)
        self.esquives = 0
        self._foto("puerta")
        x, y = a_local(pose, self.puerta["c"])
        self.cambiar("ALINEAR", "%s a %.2f m, %+.0f grados" % (motivo, math.hypot(x, y), math.degrees(math.atan2(y, x))))

    # ------------------------------------------------------------ obstaculos
    def _libre(self, pose, direccion):
        if self.falda is None:
            return math.inf
        ign = [(*a_local(pose, k), self.a.r_cono) for k in self.puerta["conos"]] if self.puerta else []
        libre = self.falda.pasillo(direccion, ignorar=ign)
        if abs(envolver(direccion)) < math.radians(45) and getattr(self.loco, "ir_frente", False):
            libre = 0.0                                  # KY-032 frontal activo
        return libre

    def _bloqueado(self, pose, direccion):
        """Llamado por ALINEAR y CRUZAR antes de moverse: si hay algo cerca, EVITAR."""
        libre = self._libre(pose, direccion)
        if libre >= self.a.d_obst:
            return False
        self.cmd = (0.0, 0.0, 0.0)
        self.esquives += 1
        if self.esquives > self.a.max_evitar:
            self.cambiar("BLOQUEADO", "%d esquives para la misma puerta (algo a %.2f m)" % (self.esquives - 1, libre))
            return True
        izq = self._libre(pose, math.radians(60))
        der = self._libre(pose, math.radians(-60))
        self._lado = 1 if izq >= der else -1
        self._r0, self._t_lado = self.odom.recorrido, time.monotonic()
        self._foto("obstaculo")
        self.cambiar("EVITAR", "algo a %.2f m (izq %.2f, der %.2f) -> %s" % (
            libre, min(izq, 9.99), min(der, 9.99), "izquierda" if self._lado > 0 else "derecha"))
        return True

    def _evitar(self, ahora, pose, puertas, hubo):
        if self.puerta:
            self._fundir(puertas)
        rumbo_lat = self._lado * math.radians(60)
        if self._libre(pose, rumbo_lat) < 0.12:          # ese lado tambien esta ocupado
            if ahora - self._t_lado > 0.5:
                self._lado, self._t_lado = -self._lado, ahora
                self.reg.evento("EVITAR: lado bloqueado, cambio de lado")
            atras = getattr(self.perc, "ir_trasero", False)
            self.cmd = (0.0, 0.0, 0.0) if atras else (-0.15, 0.0, 0.0)
            self.nota = "retrocediendo"
            return
        v = self.a.v_evitar
        self.cmd = (v * math.cos(rumbo_lat), v * math.sin(rumbo_lat), 0.0)
        if self.puerta:
            meta = a_local(pose, self.puerta["c"])
            libre = self._libre(pose, math.atan2(meta[1], meta[0]))
        else:
            libre = self._libre(pose, 0.0)
        movido = self.odom.recorrido - self._r0
        self.nota = "lateral %.2f m, paso libre %.2f m" % (movido, min(libre, 9.99))
        if (libre > config.D_LIBRE_OBST and movido > 0.10) or movido > self.a.max_lateral or ahora - self.t_estado > 12:
            if self.puerta:
                self.puerta["t"] = ahora                 # no darla por perdida por haber esquivado
                self.cambiar("ALINEAR", "retomo la puerta (lateral %.2f m)" % movido)
            else:
                self._a_buscar("(despues de esquivar)", pose)

    # ------------------------------------------------------------ barridos
    def _barrer(self, ahora, pose, puertas, hubo):
        """Gira a cada vista, se queda quieto y mira. BUSCAR/PAREJA: la primera puerta confirmada
        gana. GIRO360: junta todas y al final elige la mas cercana."""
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
            self.sub, self.t_sub, self.obs = "mirar", ahora, []
            self._foto("%s_%+.0f" % (self.estado.lower(), grados))
        siguiente = False
        if hubo and self.vision.resultado["t"] > self.t_sub:
            if self.estado == "BUSCAR":
                self._anotar_conos(pose)
            self.obs.append(puertas[0] if puertas else None)
            ultima = self.obs[-1]
            if ultima is not None:
                iguales = [p for p in self.obs if p is not None and math.dist(p["c"], ultima["c"]) < 0.3]
                if len(iguales) >= self.a.confirmar:
                    n = len(iguales)
                    puerta = {
                        "c": (sum(p["c"][0] for p in iguales) / n, sum(p["c"][1] for p in iguales) / n),
                        "u": math.atan2(sum(math.sin(p["u"]) for p in iguales), sum(math.cos(p["u"]) for p in iguales)),
                        "conos": ultima["conos"], "t": ultima["t"]}
                    if self.estado != "GIRO360":
                        return self._a_alinear(puerta, pose, "puerta %d (%s, vista %+.0f)" % (
                            len(self.cruzadas) + 1, self.estado, grados))
                    if not any(math.dist(puerta["c"], h["c"]) < 0.4 for h in self.hallazgos):
                        self.hallazgos.append(puerta)
                        self._foto("puerta_vista")
                    siguiente = True
        mirar = self.a.mirar_s * (1.5 if self.i_vista == 0 else 1.0)
        self.nota = "%s: mirando a %+.0f grados (%d/%d cuadros con puerta)" % (
            self.estado, grados, sum(p is not None for p in self.obs), len(self.obs))
        if not siguiente and ahora - self.t_sub < mirar:
            return
        self.i_vista += 1
        if self.i_vista < len(self.vistas):
            self.sub, self.t_sub, self._err_prev = "girar", ahora, None
            return
        self._fin_barrido(pose)

    def _fin_barrido(self, pose):
        if self.estado == "BUSCAR" and self.conos_vistos:
            c = min(self.conos_vistos, key=lambda k: math.dist(k, pose[:2]))
            x, y = a_local(pose, c)
            return self._iniciar_barrido("PAREJA", "cono suelto a %.2f m, %+.0f grados: busco su pareja" % (
                math.hypot(x, y), math.degrees(math.atan2(y, x))), envolver(pose[2] + math.atan2(y, x)),
                vistas_deg=[0, 25, -25, 50, -50])
        if self.estado in ("BUSCAR", "PAREJA"):
            return self._a_avanzar("sin puerta: avanzo %.1f m para mirar alrededor" % self.a.d_explorar, pose)
        # GIRO360
        if not self.hallazgos:
            self.exploraciones += 1
            return self._a_avanzar("vuelta %d sin puertas" % self.exploraciones, pose)

        def dist(h):
            return math.dist(h["c"], pose[:2])
        nuevas = [h for h in self.hallazgos if not any(math.dist(h["c"], q) < self.a.radio_cruzada for q in self.cruzadas)]
        elegida = min(nuevas or self.hallazgos, key=dist)
        self.incluir_cruzadas = True                     # puede ser la que ya cruzo: no filtrarla
        self._a_alinear(elegida, pose, "(GIRO360, %d vistas) puerta %s" % (
            len(self.hallazgos), "nueva" if nuevas else "ya cruzada, la vuelvo a pasar"))

    def _avanzar(self, ahora, pose, puertas, hubo):
        hecho = self.odom.recorrido - self._r0
        libre = self._libre(pose, 0.0)
        fin = None
        if hecho >= self.a.d_explorar:
            fin = "avance %.2f m" % hecho
        elif libre < self.a.d_obst:
            fin = "obstaculo a %.2f m tras %.2f m" % (libre, hecho)
        elif ahora - self.t_estado > 10:
            fin = "10 s avanzando (%.2f m)" % hecho
        if fin:
            self.hallazgos = []
            self.incluir_cruzadas = True
            return self._iniciar_barrido("GIRO360", fin, pose[2], vistas_deg=list(range(0, 360, 30)))
        self.cmd = (self.a.v_explorar, 0.0, CP.saturar(self.a.k_rumbo * envolver(self._yaw_av - pose[2]), config.W_MAX))
        self.nota = "%.2f / %.1f m, libre %.2f m" % (hecho, self.a.d_explorar, min(libre, 9.99))

    _buscar = _pareja = _giro360 = _barrer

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
        if len(self.cruzadas) != self.n_cruzadas:        # cruzo una: el contador de vueltas vuelve a 0
            self.n_cruzadas, self.exploraciones = len(self.cruzadas), 0
        puertas, hubo = self._ver(pose)
        self.cmd = (0.0, 0.0, 0.0)
        if armado and self.estado in BARRIDOS + MOVIMIENTO:
            getattr(self, "_" + self.estado.lower())(ahora, pose, puertas, hubo)
            self._vigilar(ahora, pose)
        if armado:
            self.loco.velocidad(*self.cmd)
        return self.cmd

    def _vigilar(self, ahora, pose):
        t0, d0 = self._avance
        if self.estado in BARRIDOS or self.odom.recorrido - d0 > 0.05:
            self._avance = (ahora, self.odom.recorrido)
        elif ahora - t0 > self.a.sin_avance_s:
            self._avance = (ahora, self.odom.recorrido)
            self._a_buscar("(%.0f s sin avanzar)" % self.a.sin_avance_s, pose)

    def linea(self):
        return super().linea() + "  | vueltas %d  esquives %d" % (self.exploraciones, self.esquives)


def opciones(p):
    g = p.add_argument_group("explorar_aula")
    g.add_argument("--perfil", default="aula_prueba", help="perfil de color de config_conos.json (aula_prueba)")
    g.add_argument("--d-cono-cerca", type=float, default=1.5, help="cono suelto mas cerca que esto: busca su pareja, m")
    g.add_argument("--d-explorar", type=float, default=1.0, help="avance antes de cada vuelta completa, m")
    g.add_argument("--v-explorar", type=float, default=0.25, help="velocidad al avanzar explorando, m/s")
    g.add_argument("--max-exploraciones", type=int, default=3, help="vueltas seguidas sin puertas antes de TERMINADO")
    g.add_argument("--d-obst", type=float, default=0.30, help="obstaculo a menos de esto (desde el borde): EVITAR, m")
    g.add_argument("--v-evitar", type=float, default=config.V_LATERAL_EVITAR, help="velocidad al esquivar, m/s")
    g.add_argument("--max-lateral", type=float, default=0.8, help="maximo desplazamiento en un esquive, m")
    g.add_argument("--max-evitar", type=int, default=4, help="esquives para la misma puerta antes de BLOQUEADO")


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
    perc.enviar("F", 0)                               # TF-Luna fijo al frente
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
                     "cruzadas": len(ex.cruzadas), "vueltas": ex.exploraciones, "esquives": ex.esquives})
            if t0 - t_imp >= 1.0:
                t_imp = t0
                print("%-70s pose %.2f %.2f %4.0f  conos %d  fps %.0f" % (
                    ex.linea(), pm[0], pm[1], math.degrees(pm[2]), len(vision.resultado["conos"]),
                    getattr(vision, "fps", 0)), flush=True)
            reg.vaciar()
            if ex.estado in ("TERMINADO", "BLOQUEADO") and args.sim:
                break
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
