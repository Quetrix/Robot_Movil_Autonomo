#!/usr/bin/env python3
"""Busca un cono, se acerca y se detiene frente a el; si no ve ninguno gira sobre si mismo.

    python3 buscar_conos.py                  # recorre los conos uno por uno hasta que no vea mas
    python3 buscar_conos.py --uno            # solo va al primer cono y se queda ahi
    python3 buscar_conos.py --vel 0.26       # mas rapido (por defecto 0.22 m/s)
    python3 buscar_conos.py --sim            # prueba la logica sin robot (ver sim.py)

Usa todo lo ya calibrado: ruedas y odometria (config.py), color de conos (config_conos.json, el
que guarda ver_camara.py) y TF-Luna + Sharp (calibracion.json) para no chocar con nada mas.

ARRANQUE (por seguridad el robot nunca se mueve solo):
    BOTON del robot, o Enter en esta terminal. Otra vez = PARO.   Ctrl+C = para y sale.
    La primera vez, con las ruedas en el aire.

VISOR: http://<ip de la Pi>:8080  (con el hotspot: http://192.168.50.1:8080). La franja verde de
arriba dice el estado y la distancia. No abras a la vez robot.py, ver_camara.py ni diagnostico.py.

PERFIL DE VELOCIDAD (distancia del frente del robot al centro del cono)
    mas de 30 cm .... avance normal (--vel, 0.22 m/s = 72 RPM de rueda); a toda velocidad si el cono
                      esta a menos de 8 grados del frente; a 30 grados o mas solo gira (primero apunta)
    30 a 22 cm ...... velocidad lenta (--v-lenta, 0.12 m/s = 39 RPM)
    22 cm ........... PARADA TOTAL -> LLEGUE

PISO DE VELOCIDAD (--v-min, 0.11 m/s = 36 RPM de rueda)
    Con PWM bajo las ruedas no arrancan (arrancan con PWM 150-165, se paran bajo ~20 RPM). Todo
    comando que no sea cero y pida menos que el piso en la rueda mas rapida se escala hacia arriba,
    manteniendo la direccion. Asi nunca queda un motor zumbando sin girar.

CICLO DE CONOS (por defecto)
    llega a un cono -> lo marca como visitado -> retrocede 35 cm -> se queda quieto 1 s mirando y
    elige el cono NUEVO mas cercano que ve -> va hacia el -> ... Si da una vuelta completa sin ver
    ningun cono nuevo, ese era el ultimo: TERMINADO (se para y lo dice). Con --uno se queda en LLEGUE.

DIAGRAMA DE ESTADOS
                            +---------+
                            |  ESPERA |<-------------------- paro (boton / Enter)
                            +---------+
                                 | boton: armado
                                 v
       +------------------>  +--------+  giro libre: gira sobre si mismo (52 grados/s)
       |   cono perdido      | BUSCAR |  1 vuelta sin ver nada -> REUBICAR
       |   (>2 s y lejos)    +--------+  ya visito alguno y 1 vuelta sin nuevos -> TERMINADO
       |                      |   ^  |
       |      cono confirmado |   |  | Sharp/TF a menos de 22 cm: no puedo girar
       |      (3 cuadros)     |   |  v
       |                      |   | +------------+  retrocede 35 cm (o hasta que el IR
       |                      |   +-| RETROCEDER |  trasero vea algo) y vuelve a buscar,
       |                      |     +------------+  descartando el cono ya visitado
       |                      v        ^        ^
       |                 +---------+   |        |
       +-----------------| ACERCAR |---+        | sin salida por los lados / 10 s evadiendo
                         +---------+ atascado   |
                          |   ^   |  (30 s sin avanzar)
             gap <= 22 cm |   |   | obstaculo al frente que no es el cono
                          |   |   v
                          |   | +--------+  se corre de lado hacia donde hay mas espacio;
                          |   +-| EVADIR |  cuando se despeja (>50 cm) retoma el cono
                          |     +--------+
                          v                        +-----------+
                     +--------+  (ciclo)           | BLOQUEADO | (ni avanzar, ni girar,
                     | LLEGUE |-----> RETROCEDER   +-----------+  ni retroceder: se para
                     +--------+  (--uno: queda     +------------+ y avisa)
                                  aqui)            | TERMINADO  | no quedan conos nuevos
                                                   +------------+
"""
import argparse
import math
import signal
import sys
import threading
import time

import config
import robot
from odometria import a_global, a_local, envolver
from registro import Registro

R_ROBOT = math.hypot(config.ROBOT_LARGO_M, config.ROBOT_ANCHO_M) / 2   # radio al girar sobre si mismo


def saturar(v, lim):
    return max(-lim, min(lim, v))


class Buscador:
    """Maquina de estados del diagrama de arriba. paso() se llama a 20 Hz y deja self.cmd."""
    verboso = True                   # las pruebas lo apagan

    def __init__(self, loco, perc, vision, odom, falda, reg, args):
        self.loco, self.perc, self.vision = loco, perc, vision
        self.odom, self.falda, self.reg = odom, falda, reg
        self.a = args
        self.estado = "ESPERA"
        self.t_estado = time.monotonic()
        self.cmd = (0.0, 0.0, 0.0)
        self.nota = ""
        # objetivo
        self.meta = None             # cono que persigue, en marco odom
        self.gap = None              # distancia del frente del robot al cono
        self.vistos = 0              # cuadros seguidos con cono
        self.t_visto = 0.0
        self.visitados = []          # conos ya alcanzados (odom)
        self.d_min = 0.0             # tras visitar uno, solo conos a mas de esto (el de al lado ya fue)
        self.llegadas = 0
        self.mirar_hasta = 0.0       # tras retroceder: quieto un momento eligiendo el mas cercano
        # busqueda
        self.sentido = 1             # +1 antihorario
        self.giro = 0.0
        self.vueltas = 0
        self.yaw_ant = None
        # estorbos
        self.libre = math.inf
        self.lado_evitar = 0
        self.retro_desde = None
        self.retro_motivo = ""
        self.sin_avance = None       # (t, recorrido)
        self._t_vis = 0.0
        self._armado_antes = False

    # ------------------------------------------------------------ utilidades
    def cambiar(self, estado, motivo=""):
        if estado != self.estado:
            self.reg.evento("%s -> %s %s" % (self.estado, estado, motivo))
            if self.verboso:
                print("[%s -> %s] %s" % (self.estado, estado, motivo), flush=True)
            self.estado, self.t_estado = estado, time.monotonic()
            self.nota = ""

    def _cerca(self, xy, lista, radio=0.35):
        return any(math.hypot(xy[0] - q[0], xy[1] - q[1]) < radio for q in lista)

    def estorbo_giro(self):
        """Distancia al punto mas cercano que impide girar sobre si mismo (None si puede girar).
        Mira los Sharp (medianas ya calibradas) y los puntos vigentes de la falda."""
        d = min((m / 1000.0 for m in self.falda.sharp_mm if m), default=math.inf)
        for x, y, _ in self.falda.puntos():
            d = min(d, math.hypot(x, y))
        return d if d < R_ROBOT + self.a.margen_giro else None

    def _elegir(self, pose):
        """(cono_en_odom, hubo_cuadro_nuevo). Descarta los ya visitados y, tras visitar uno,
        los que esten a menos de --d-min (ese ya fue: toca uno mas lejano)."""
        r = self.vision.resultado
        if r["t"] <= self._t_vis:
            return None, False
        self._t_vis = r["t"]
        cand = []
        for c in r["conos"]:
            if "xr" not in c or not self.a.d_cerca <= c["dist"] <= self.a.alcance:
                continue
            p = a_global(pose, (c["xr"], c["yr"]))
            if self._cerca(p, self.visitados) or c["dist"] < self.d_min:
                continue
            cand.append((c, p))
        if not cand:
            return None, True
        if self.estado == "ACERCAR" and self.meta is not None:      # seguir el mismo, no saltar a otro
            c, p = min(cand, key=lambda cp: math.hypot(cp[1][0] - self.meta[0], cp[1][1] - self.meta[1]))
            if math.hypot(p[0] - self.meta[0], p[1] - self.meta[1]) < 0.5:
                return p, True
        return min(cand, key=lambda cp: cp[0]["dist"])[1], True

    def _a_retroceder(self, motivo, pose, descartar=None):
        if descartar is not None and not self._cerca(descartar, self.visitados):
            self.visitados.append(descartar)
        self.retro_desde, self.retro_motivo = pose, motivo
        self.meta, self.vistos = None, 0
        self.cambiar("RETROCEDER", "(%s)" % motivo)

    def _a_buscar(self, motivo):
        self.vistos, self.meta = 0, None
        self.giro, self.yaw_ant = 0.0, None      # 'vueltas' NO se reinicia: solo al encontrar un cono
        self.cambiar("BUSCAR", motivo)

    # ------------------------------------------------------------ un paso (20 Hz)
    def paso(self):
        ahora = time.monotonic()
        armado = self.loco.armado
        if armado and not self._armado_antes:
            self.perc.barrer()
            self.sin_avance = (ahora, self.odom.recorrido)
            self._a_buscar("(armado)")
        if not armado and self._armado_antes:
            self.cambiar("ESPERA", "(paro)")
        self._armado_antes = armado
        self.perc.keepalive()
        self.cmd = (0.0, 0.0, 0.0)
        self.libre = math.inf
        pose = self.odom.pose_odom()
        p, hubo = self._elegir(pose)
        if armado and self.estado not in ("ESPERA", "LLEGUE", "BLOQUEADO", "TERMINADO"):
            getattr(self, "_" + self.estado.lower())(ahora, pose, p, hubo)
            self._vigilar_avance(ahora, pose)
        self.cmd = self.piso(self.cmd)
        if armado:
            self.loco.velocidad(*self.cmd)
        return self.cmd

    def piso(self, cmd):
        """Escala (vx, vy, wz) para que la rueda mas rapida pida al menos --v-min (m/s en rueda)."""
        vx, vy, wz = cmd
        rueda = abs(vx) + abs(vy) + config.L_GEOM * abs(wz)
        if rueda < 1e-4 or rueda >= self.a.v_min:
            return cmd
        k = self.a.v_min / rueda
        return (vx * k, vy * k, saturar(wz * k, config.W_MAX))

    def _vigilar_avance(self, ahora, pose):
        """Si pasa mucho tiempo sin recorrer nada (y no esta girando a proposito), algo pasa."""
        t0, d0 = self.sin_avance
        if self.odom.recorrido - d0 > 0.05 or self.estado in ("BUSCAR", "RETROCEDER"):
            self.sin_avance = (ahora, self.odom.recorrido)
        elif ahora - t0 > self.a.sin_avance_s:
            self.sin_avance = (ahora, self.odom.recorrido)
            self._a_retroceder("atascado %.0f s sin avanzar" % self.a.sin_avance_s, pose)

    # ------------------------------------------------------------ estados
    def _buscar(self, ahora, pose, p, hubo):
        if p is not None:
            self.vistos += 1
        elif hubo:
            self.vistos = 0
        if self.vistos >= self.a.confirmar:
            self.meta, self.t_visto, self.vueltas = p, ahora, 0
            x, y = a_local(pose, p)
            return self.cambiar("ACERCAR", "cono a %.2f m, %+.0f grados" % (math.hypot(x, y), math.degrees(math.atan2(y, x))))
        if ahora < self.mirar_hasta:                    # quieto: el mas cercano de los que se ven
            self.nota = "mirando"
            return
        estorbo = self.estorbo_giro()
        if estorbo is not None:
            return self._a_retroceder("algo a %.2f m: no puedo girar" % estorbo, pose, descartar=self.meta)
        if self.yaw_ant is not None:
            self.giro += abs(envolver(pose[2] - self.yaw_ant))
        self.yaw_ant = pose[2]
        if self.giro > 2 * math.pi:
            self.giro, self.vueltas = 0.0, self.vueltas + 1
            if self.llegadas:                           # ya recorrio conos y no hay nuevos: era el ultimo
                return self.cambiar("TERMINADO", "una vuelta sin conos nuevos: recorri %d conos" % self.llegadas)
            if self.vueltas == 1:                       # nunca vio uno: otro punto de vista
                return self._a_retroceder("una vuelta sin ver conos: me alejo para ver mejor", pose)
            if self.verboso and self.vueltas == 2:
                print("  (2 vueltas sin ver conos: revisa el color en el visor)", flush=True)
        self.cmd = (0.0, 0.0, self.sentido * self.a.w_busqueda)
        self.nota = "girando %3.0f grados" % math.degrees(self.giro)

    def _acercar(self, ahora, pose, p, hubo):
        if p is not None:
            self.meta = (0.6 * p[0] + 0.4 * self.meta[0], 0.6 * p[1] + 0.4 * self.meta[1])   # suaviza el ruido
            self.t_visto = ahora
        ex, ey = a_local(pose, self.meta)
        d = math.hypot(ex, ey)
        rumbo = math.atan2(ey, ex)
        self.gap = d - config.ROBOT_LARGO_M / 2
        # muy cerca el cono se sale del campo de la camara: se sigue por odometria, no es "perdido"
        if ahora - self.t_visto > self.a.perdido_s and self.gap > self.a.d_ciego:
            self.sentido = 1 if rumbo >= 0 else -1
            return self._a_buscar("(perdi el cono: giro hacia donde estaba)")
        if self.gap <= self.a.parar_a:
            self.llegadas += 1
            self.visitados.append(self.meta)
            self.d_min = self.a.d_otro                  # el siguiente, mas lejos: en este ya estuve
            self.reg.evento("Llegue al cono a %.2f m (llegada %d)" % (self.gap, self.llegadas))
            if not self.a.uno:
                return self._a_retroceder("llegue al cono %d: busco el siguiente" % self.llegadas, pose)
            return self.cambiar("LLEGUE", "a %.2f m del cono" % self.gap)
        obst = self.falda.pasillo(0.0, ignorar=[(ex, ey, self.a.r_cono)])    # lo que NO es el cono
        self.libre = obst
        if obst < self.a.d_evadir and self.gap > self.a.parar_a + 0.05:
            return self._entrar_evadir(ahora, pose, ex, ey, obst)
        alin = (math.radians(30) - abs(rumbo)) / math.radians(30 - 8)        # 1 bajo 8 grados, 0 desde 30
        v = self.a.vel * max(0.0, min(1.0, alin))                            # primero apunta, luego avanza
        if self.gap <= self.a.d_lento:                                       # zona lenta 30 -> 22 cm
            v = min(v, self.a.v_lenta)
            self.nota = "frenando"
        wz = 0.0 if abs(rumbo) < math.radians(2) else saturar(self.a.k_giro * rumbo, config.W_MAX)
        self.cmd = (v, 0.0, wz)

    def _entrar_evadir(self, ahora, pose, ex, ey, obst):
        ign = [(ex, ey, self.a.r_cono)]
        izq = self.falda.pasillo(math.radians(55), ignorar=ign)
        der = self.falda.pasillo(-math.radians(55), ignorar=ign)
        if max(izq, der) < self.a.d_libre:                     # tapado por los dos lados
            return self._a_retroceder("obstaculo a %.2f m y sin paso a los lados" % obst, pose)
        self.lado_evitar = 1 if izq >= der else -1
        self.cambiar("EVADIR", "obstaculo a %.2f m: me corro a la %s" % (
            obst, "izquierda" if self.lado_evitar > 0 else "derecha"))

    def _evadir(self, ahora, pose, p, hubo):
        if p is not None:
            self.meta, self.t_visto = p, ahora
        if self.meta is None:
            return self._a_buscar("(perdi el cono evadiendo)")
        ex, ey = a_local(pose, self.meta)
        self.libre = self.falda.pasillo(0.0, ignorar=[(ex, ey, self.a.r_cono)])
        if self.libre >= self.a.d_libre:
            return self.cambiar("ACERCAR", "camino libre (%.2f m)" % min(self.libre, 9.99))
        if ahora - self.t_estado > self.a.evadir_s:
            return self._a_retroceder("%.0f s evadiendo sin salida" % self.a.evadir_s, pose)
        lado = self.falda.pasillo(self.lado_evitar * math.radians(90))
        if lado < 0.25:                                        # tambien tapado de ese lado: pruebo el otro
            self.lado_evitar = -self.lado_evitar
        self.cmd = (0.0, self.lado_evitar * self.a.v_lateral, 0.0)
        self.nota = "esquivando a la %s (libre %.2f m)" % (
            "izquierda" if self.lado_evitar > 0 else "derecha", self.libre)

    def _retroceder(self, ahora, pose, p, hubo):
        d = math.hypot(pose[0] - self.retro_desde[0], pose[1] - self.retro_desde[1])
        if self.perc.ir_trasero and d < 0.05:
            return self.cambiar("BLOQUEADO", "no puedo avanzar, ni girar, ni retroceder")
        if d >= self.a.retro_m or self.perc.ir_trasero or ahora - self.t_estado > 8.0:
            if self.llegadas:
                self.mirar_hasta = ahora + self.a.mirar_s
            return self._a_buscar("(retrocedi %.2f m)" % d)
        self.cmd = (-self.a.v_retro, 0.0, 0.0)
        self.nota = "atras %.2f / %.2f m" % (d, self.a.retro_m)

    # ------------------------------------------------------------ para el visor y la consola
    def linea(self):
        txt = self.estado
        if self.estado in ("ACERCAR", "EVADIR") and self.gap is not None:
            txt += "  cono a %.2f m" % self.gap
        if self.nota:
            txt += "  | " + self.nota
        if self.llegadas:
            txt += "  | llegadas %d" % self.llegadas
        return txt


def hilo_enter(loco):
    """Enter = armar / desarmar, igual que el boton del ESP32."""
    for _ in sys.stdin:
        loco.enviar("A", 0 if loco.armado else 1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_argument_group("movimiento")
    g.add_argument("--vel", type=float, default=0.22, help="avance normal, m/s (0.22)")
    g.add_argument("--d-lento", type=float, default=0.30, help="desde aqui empieza a frenar, m (0.30)")
    g.add_argument("--v-min", type=float, default=0.11, help="piso de velocidad de rueda, m/s (0.11 = 36 RPM)")
    g.add_argument("--v-lenta", type=float, default=0.12, help="velocidad en la zona de frenado, m/s")
    g.add_argument("--parar-a", type=float, default=0.22, help="parada total a esta distancia, m (0.22)")
    g.add_argument("--w-busqueda", type=float, default=0.9, help="giro buscando, rad/s (0.9 = 52 grados/s, 44 RPM)")
    g.add_argument("--k-giro", type=float, default=1.6, help="ganancia del giro hacia el cono")
    g.add_argument("--v-lateral", type=float, default=0.15, help="velocidad al esquivar de lado, m/s")
    g.add_argument("--v-retro", type=float, default=0.15, help="velocidad de retroceso, m/s")
    g.add_argument("--retro-m", type=float, default=0.35, help="cuanto retrocede, m")
    g = p.add_argument_group("decisiones")
    g.add_argument("--alcance", type=float, default=4.0, help="ignora conos mas lejos de esto, m")
    g.add_argument("--d-cerca", type=float, default=0.10, help="ignora detecciones mas cerca de esto, m")
    g.add_argument("--d-otro", type=float, default=0.0, help="tras llegar a uno, el siguiente a mas de esto, m (0 = sin limite)")
    g.add_argument("--confirmar", type=int, default=3, help="cuadros seguidos para creerle a un cono")
    g.add_argument("--perdido-s", type=float, default=2.0, help="segundos sin ver el cono antes de buscar")
    g.add_argument("--d-ciego", type=float, default=0.55, help="mas cerca de esto el cono sale del cuadro, m")
    g.add_argument("--r-cono", type=float, default=0.22, help="radio alrededor del cono que no es obstaculo, m")
    g.add_argument("--d-evadir", type=float, default=0.30, help="obstaculo mas cerca de esto: esquivar, m")
    g.add_argument("--d-libre", type=float, default=0.50, help="camino libre desde esta distancia, m")
    g.add_argument("--margen-giro", type=float, default=0.08, help="holgura extra para girar, m")
    g.add_argument("--evadir-s", type=float, default=10.0, help="maximo esquivando antes de retroceder, s")
    g.add_argument("--sin-avance-s", type=float, default=30.0, help="sin avanzar este tiempo: retrocede, s")
    g = p.add_argument_group("corrida")
    g.add_argument("--uno", action="store_true", help="solo va al primer cono (sin ciclo)")
    g.add_argument("--repetir", action="store_true", help=argparse.SUPPRESS)   # compatibilidad: ya es el defecto
    g.add_argument("--mirar-s", type=float, default=1.0, help="tras retroceder, segundos quieto eligiendo cono")
    g.add_argument("--puerto", type=int, default=8080, help="puerto del visor de camara")
    g.add_argument("--sin-visor", action="store_true")
    g.add_argument("--camara", default=None)
    g.add_argument("--sin-registro", action="store_true")
    g.add_argument("--sim", action="store_true")
    g.add_argument("--max-s", type=float, default=0, help="terminar despues de este tiempo (pruebas)")
    args = p.parse_args()
    args.sin_camara = False
    if args.parar_a >= args.d_lento:
        raise SystemExit("--parar-a (%.2f) debe ser menor que --d-lento (%.2f)" % (args.parar_a, args.d_lento))

    reg = Registro(activo=not args.sin_registro)
    if reg.carpeta:
        reg.evento("Registro en " + reg.carpeta)
    odom, falda, loco, perc, vision = robot.construir(args, reg)
    vision.buscar_aruco_siempre = False
    bus = Buscador(loco, perc, vision, odom, falda, reg, args)

    srv = httpd = None
    if not args.sin_visor and not args.sim:
        from http.server import ThreadingHTTPServer
        import ver_camara
        srv = ver_camara.Servidor(vision, 10)
        httpd = ThreadingHTTPServer(("0.0.0.0", args.puerto), srv.manejador())
        httpd.daemon_threads = True
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        print("Visor de camara:")
        for ip in ver_camara.direcciones() or ["<IP de la Pi>"]:
            print("    http://%s:%d" % (ip, args.puerto))
    if not args.sim:
        threading.Thread(target=hilo_enter, args=(loco,), daemon=True).start()

    corriendo = [True]
    signal.signal(signal.SIGINT, lambda *_: corriendo.__setitem__(0, False))
    signal.signal(signal.SIGTERM, lambda *_: corriendo.__setitem__(0, False))
    print("Listo. BOTON del robot (o Enter aqui) para arrancar; otra vez = paro. Ctrl+C sale.", flush=True)
    t_ini = t_estado = time.monotonic()
    try:
        while corriendo[0]:
            t0 = time.monotonic()
            bus.paso()
            if srv:
                srv.extra = bus.linea()
            if t0 - t_estado >= 1.0:
                t_estado = t0
                pm = odom.pose_mundo()
                print("%-46s pose %.2f %.2f %4.0f  conos %d  loco %s perc %s" % (
                    bus.linea(), pm[0], pm[1], math.degrees(pm[2]), len(vision.resultado["conos"]),
                    "ok" if loco.conectado() else "--", "ok" if perc.conectado() else "--"), flush=True)
            reg.vaciar()
            if args.max_s and t0 - t_ini > args.max_s:
                break
            time.sleep(max(0.0, config.PERIODO_CMD_S - (time.monotonic() - t0)))
    finally:
        loco.parar()
        perc.enviar("F", 0)
        if httpd:
            httpd.shutdown()
        reg.evento("Fin. Estado %s, llegadas %d. Enlaces: loco %s perc %s" % (
            bus.estado, bus.llegadas, loco.stats, perc.stats))
        reg.cerrar()
    return bus


if __name__ == "__main__":
    main()
