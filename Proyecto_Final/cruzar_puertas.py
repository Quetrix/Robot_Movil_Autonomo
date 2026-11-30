#!/usr/bin/env python3
"""Prueba generica de puertas: busca dos conos lado a lado, pasa entre ellos y busca la siguiente
pareja adelante o a los lados. Si no ve ninguna puerta nueva, se detiene. No usa el croquis
(mapa.py): sirve en cualquier lugar con el robot y conos.

    python3 cruzar_puertas.py                       # conos de config_conos.json
    python3 cruzar_puertas.py --alto-cono 0.185     # conos pequenos de practica (18.5 cm)
    python3 cruzar_puertas.py --separacion 0.60     # puertas de otra separacion (centro a centro)
    python3 cruzar_puertas.py --sim                 # logica sin robot (croquis de sim.py)

ARRANQUE: BOTON del robot o Enter en esta terminal; otra vez = PARO. Ctrl+C para y sale.
VISOR: http://<ip de la Pi>:8080 (hotspot: http://192.168.50.1:8080). Recuadros verdes = conos,
linea amarilla = puerta detectada; la franja verde dice el estado. No abrir a la vez robot.py,
ver_camara.py, buscar_conos.py ni diagnostico.py.

ARMADO DE LA PISTA
  - Cada puerta: dos conos a --separacion (0.50 m por defecto) entre CENTROS, +-0.22 m.
  - La siguiente puerta a 1-3 m de la anterior, adelante o desviada hasta ~90 grados.
  - Nada mas naranja a la vista. Sin obstaculos: este script NO esquiva (solo puertas).

ESTADOS
  ESPERA --boton--> BUSCAR --puerta vista (3 cuadros)--> ALINEAR --en el punto--> CRUZAR
                      ^                                                              |
                      +------------------- cruzo (35 cm despues del centro) <--------+
  BUSCAR: mira al frente --mirar-s; si ahi hay una puerta a menos de --d-directa va directo. Si no,
          barre (115 grados/s) hasta +--barrido (izquierda, derecha; 100 cubre puertas a 90 grados) y
          vuelve al frente. Cada puerta nueva: se detiene, vuelve a mirarla y la confirma quieto
          (girando rapido la imagen no sirve para ubicarla). Al final va a la MAS CERCANA de las
          vistas: en una secuencia, la siguiente es la mas cercana, no la primera que aparece.
          Si no vio ninguna puerta nueva: TERMINADO.
  --latencia: retardo de la camara. Si la imagen llega mas de ~0.2 s tarde respecto de lo que se
          compensa, al girar se pierde la puerta y se detiene antes de tiempo: subirlo.
  ALINEAR: va al punto a --d-aprox antes del centro, sobre la normal de la puerta, mirando al centro.
          La puerta se guarda en el marco odom: si los conos salen del cuadro se sigue con odometria.
  CRUZAR: avanza por la normal corrigiendo el desvio lateral hasta --d-salida despues del centro.
  Puerta perdida (> --perdido-s sin verla y lejos), tiempo agotado o sin avanzar: vuelve a BUSCAR.

Todo comando pasa por el piso de velocidad de rueda (config.V_RUEDA_MIN): no hay movimientos tan
lentos que no arranquen los motores.
"""
import argparse
import bisect
import collections
import math
import signal
import threading
import time

import config
import robot
from odometria import a_global, a_local, envolver
from registro import Registro


def saturar(v, lim):
    return max(-lim, min(lim, v))


class Cruzador:
    """Maquina de estados del docstring. paso() se llama a 20 Hz y deja self.cmd."""
    verboso = True

    def __init__(self, loco, perc, vision, odom, reg, args):
        self.loco, self.perc, self.vision, self.odom, self.reg = loco, perc, vision, odom, reg
        self.a = args
        self.estado = "ESPERA"
        self.t_estado = time.monotonic()
        self.cmd = (0.0, 0.0, 0.0)
        self.nota = ""
        self.puerta = None          # {"c": (x, y), "u": rumbo de cruce, "conos": [...], "t": s} en odom
        self.cruzadas = []          # centros (odom) de las puertas ya cruzadas
        self.vistos = 0
        self._t_vis = 0.0
        self._armado_antes = False
        # busqueda
        self.yaw0 = 0.0
        self.fase = 0
        self.metas_giro = []
        self.pausa, self.sin_pausa_hasta = None, 0.0
        self.candidatas = []
        # vigilancia de avance
        self._avance = (0.0, 0.0)
        self._poses = collections.deque(maxlen=60)          # (t, pose odom) de los ultimos ~3 s

    # ------------------------------------------------------------ utilidades
    def cambiar(self, estado, motivo=""):
        if estado != self.estado:
            self.reg.evento("%s -> %s %s" % (self.estado, estado, motivo))
            if self.verboso:
                print("[%s -> %s] %s" % (self.estado, estado, motivo), flush=True)
            self.estado, self.t_estado = estado, time.monotonic()
            self.nota = ""

    def _ya_cruzada(self, c):
        return any(math.dist(c, q) < self.a.radio_cruzada for q in self.cruzadas)

    def _pose_en(self, t):
        """Pose odom en el instante t (la del paso mas cercano): la imagen es de cuando se tomo,
        no de ahora. Girando a 115 grados/s, 0.1 s de diferencia son 11 grados de error."""
        if not self._poses:
            return self.odom.pose_odom()
        ts = [p[0] for p in self._poses]
        i = min(bisect.bisect_left(ts, t), len(ts) - 1)
        if i > 0 and abs(ts[i - 1] - t) < abs(ts[i] - t):
            i -= 1
        return self._poses[i][1]

    def _observar(self, pose):
        """Lee la vision (un cuadro nuevo a la vez). Devuelve la puerta vista en odom o None,
        descartando las ya cruzadas y las mas lejanas que --alcance."""
        r = self.vision.resultado
        if r["t"] <= self._t_vis:
            return None, False
        self._t_vis = r["t"]
        t_img = r["t"] - self.a.latencia
        pose = self._pose_en(t_img)
        # Girando rapido, un error en la latencia se vuelve un error grande de rumbo: esas imagenes
        # sirven para notar que hay algo, no para ubicarlo.
        girando = abs(envolver(pose[2] - self._pose_en(t_img - 0.1)[2])) / 0.1 > math.radians(self.a.w_medir)
        self._ultimos_conos = [] if girando else [a_global(pose, (k["xr"], k["yr"])) for k in r["conos"] if "xr" in k]
        if not r["puerta"]:
            return None, True
        cx, cy, rumbo, dist, pares = r["puerta"]
        if dist > self.a.alcance:
            return None, True
        c = a_global(pose, (cx, cy))
        if self._ya_cruzada(c):
            return None, True
        # La normal medida con conos lejanos es ruidosa: lejos pesa mas la linea robot -> centro.
        rumbo_linea = math.atan2(cy, cx)
        peso = 0.3 if dist > 1.5 else 0.7
        u = envolver(pose[2] + rumbo_linea + peso * saturar(envolver(rumbo - rumbo_linea), math.radians(60)))
        conos = [a_global(pose, k) for k in pares]
        return {"c": c, "u": u, "conos": conos, "t": r["t"], "dist": dist, "girando": girando,
                "yaw_hacia": envolver(pose[2] + rumbo_linea)}, True

    def _actualizar_memoria(self, vista):
        """Funde una observacion con la puerta guardada (si es la misma)."""
        q = self.puerta
        if vista is not None and vista["girando"]:
            return
        if vista is not None:
            if math.dist(vista["c"], q["c"]) < 0.4:
                a = 0.5 if vista["dist"] < 1.5 else 0.25
                q["c"] = (q["c"][0] + a * (vista["c"][0] - q["c"][0]), q["c"][1] + a * (vista["c"][1] - q["c"][1]))
                q["u"] = envolver(q["u"] + a * envolver(vista["u"] - q["u"]))
                q["conos"], q["t"] = vista["conos"], vista["t"]
            return
        # Un solo cono a la vista: corrige la posicion (no la orientacion) con el cono mas cercano.
        for g in getattr(self, "_ultimos_conos", []):
            cerca = min(q["conos"], key=lambda m: math.dist(m, g))
            if math.dist(cerca, g) < 0.25:
                dx, dy = 0.3 * (g[0] - cerca[0]), 0.3 * (g[1] - cerca[1])
                q["c"] = (q["c"][0] + dx, q["c"][1] + dy)
                q["conos"] = [(m[0] + dx, m[1] + dy) for m in q["conos"]]
                q["t"] = self._t_vis
                break
        self._ultimos_conos = []

    def _a_buscar(self, motivo, pose):
        self.puerta, self.vistos = None, 0
        self.yaw0, self.fase = pose[2], 0
        b = math.radians(self.a.barrido)
        self.metas_giro = [b, -b, 0.0]
        self.pausa, self.sin_pausa_hasta = None, 0.0
        self.candidatas = []
        self.cambiar("BUSCAR", motivo)

    # ------------------------------------------------------------ un paso (20 Hz)
    def paso(self):
        ahora = time.monotonic()
        armado = self.loco.armado
        pose = self.odom.pose_odom()
        self._poses.append((ahora, pose))
        if armado and not self._armado_antes:
            self._avance = (ahora, self.odom.recorrido)
            self._a_buscar("(armado)", pose)
        if not armado and self._armado_antes:
            self.cambiar("ESPERA", "(paro)")
        self._armado_antes = armado
        self.perc.keepalive()
        self.cmd = (0.0, 0.0, 0.0)
        vista, hubo = self._observar(pose)
        if armado and self.estado in ("BUSCAR", "ALINEAR", "CRUZAR"):
            getattr(self, "_" + self.estado.lower())(ahora, pose, vista, hubo)
            self._vigilar(ahora, pose)
        if armado:
            self.loco.velocidad(*self.cmd)
        return self.cmd

    def _vigilar(self, ahora, pose):
        t0, d0 = self._avance
        if self.estado == "BUSCAR" or self.odom.recorrido - d0 > 0.05:
            self._avance = (ahora, self.odom.recorrido)
        elif ahora - t0 > self.a.sin_avance_s:
            self._avance = (ahora, self.odom.recorrido)
            self._a_buscar("(%.0f s sin avanzar)" % self.a.sin_avance_s, pose)

    # ------------------------------------------------------------ estados
    def _buscar(self, ahora, pose, vista, hubo):
        """Barre completo (frente, izquierda, derecha) anotando cada puerta confirmada y al final va a
        la MAS CERCANA: en una secuencia de puertas la siguiente es la mas cercana, no la primera que
        aparece. Si mirando al frente ya hay una a menos de --d-directa, va sin barrer."""
        # girando, la posicion puede estar corrida varios decimetros: se compara con mas holgura
        radio = 0.8 if vista is not None and vista["girando"] else 0.4
        conocida = vista is not None and any(math.dist(vista["c"], k["c"]) < radio for k in self.candidatas)
        if conocida:                                        # ya anotada: solo se refina (si esta quieto)
            if not vista["girando"]:
                k = min(self.candidatas, key=lambda k: math.dist(vista["c"], k["c"]))
                q, self.puerta = self.puerta, k
                self._actualizar_memoria(vista)
                self.puerta = q
            vista = None
        # Al ver una nueva se detiene; como al frenar se pasa de largo, vuelve a mirar hacia donde
        # la vio y confirma quieto (girando rapido la imagen no sirve para ubicarla).
        if self.pausa is None and vista is not None and ahora >= self.sin_pausa_hasta:
            self.pausa, self.vistos, self.puerta, self.pfase = ahora, 0, None, "frenar"
            self.yaw_visto = vista["yaw_hacia"]
        elif (self.pausa is not None and vista is not None and not vista["girando"]
              and (self.puerta is None or math.dist(vista["c"], self.puerta["c"]) > 0.4)
              and abs(envolver(vista["yaw_hacia"] - self.yaw_visto)) > math.radians(12)):
            self.yaw_visto, self.pfase, self.pausa = vista["yaw_hacia"], "volver", ahora   # otra puerta
            self.t_visto0, self._err_prev = ahora, None
        if self.pausa is not None:
            # 1) frenar quieto; 2) si al frenar se paso, volver hacia donde la vio (con el piso de giro
            # no se puede afinar: basta con pasar por ese rumbo); 3) quieto otra vez y confirmar.
            if self.pfase == "frenar":
                if ahora - self.pausa < self.a.asentar_s:
                    self.nota = "viendo algo: me detengo"
                    return
                self.pfase, self.t_visto0, self._err_prev = "volver", ahora, None
            if self.pfase == "volver":
                err = envolver(self.yaw_visto - pose[2])
                paso = self._err_prev is not None and err * self._err_prev < 0
                self._err_prev = err
                if abs(err) > math.radians(12) and not paso and ahora - self.t_visto0 < 2.0:
                    self.cmd = (0.0, 0.0, saturar(self.a.k_rumbo * err, config.W_MAX))
                    self.nota = "volviendo a mirar la puerta"
                    return
                self.pfase, self.pausa = "confirmar", ahora
            if ahora - self.pausa < self.a.asentar_s:
                self.nota = "confirmando puerta"
                return
            if ahora - self.pausa > self.a.asentar_s + 1.5:     # quieto y no se confirma: seguir
                self.pausa, self.sin_pausa_hasta = None, ahora + 1.0
                self.vistos, self.puerta = 0, None
        if vista is not None and vista["girando"]:
            vista = None
        if vista is not None:
            self.vistos += 1
            if self.puerta is None or math.dist(vista["c"], self.puerta["c"]) > 0.4:
                self.puerta = dict(vista)
            else:
                self._actualizar_memoria(vista)
        elif hubo and self.pausa is not None:
            self.vistos = 0
        if self.vistos >= self.a.confirmar:
            self.candidatas.append(self.puerta)
            x, y = a_local(pose, self.puerta["c"])
            self.reg.evento("Puerta candidata a %.2f m, %+.0f grados" % (math.hypot(x, y), math.degrees(math.atan2(y, x))))
            if self.verboso:
                print("  puerta vista a %.2f m, %+.0f grados" % (math.hypot(x, y), math.degrees(math.atan2(y, x))), flush=True)
            self.puerta, self.vistos, self.pausa = None, 0, None
            if self.fase == 0 and math.hypot(x, y) < self.a.d_directa:
                return self._ir_a_la_mas_cercana(pose)
        if ahora - self.t_estado < self.a.mirar_s or self.pausa is not None:
            self.nota = "mirando al frente" if self.pausa is None else "confirmando puerta"
            return
        if self.fase >= len(self.metas_giro):
            if self.candidatas:
                return self._ir_a_la_mas_cercana(pose)
            if self.cruzadas:
                return self.cambiar("TERMINADO", "sin puertas nuevas: cruce %d" % len(self.cruzadas))
            return self.cambiar("TERMINADO", "no veo ninguna puerta (revisar color y separacion en el visor)")
        meta = envolver(self.yaw0 + self.metas_giro[self.fase])
        err = envolver(meta - pose[2])
        if abs(err) < math.radians(5):
            self.fase += 1
            return
        self.cmd = (0.0, 0.0, math.copysign(self.a.w_busqueda, err))
        self.nota = "buscando %s (%d vistas)" % ("izquierda" if self.fase == 0 else "derecha" if self.fase == 1 else "al frente", len(self.candidatas))

    def _ir_a_la_mas_cercana(self, pose):
        self.puerta = min(self.candidatas, key=lambda k: math.dist(k["c"], pose[:2]))
        self.puerta["t"] = self._t_vis                       # recien confirmada: no cuenta como perdida
        x, y = a_local(pose, self.puerta["c"])
        return self.cambiar("ALINEAR", "puerta %d a %.2f m, %+.0f grados (de %d vistas)" % (
            len(self.cruzadas) + 1, math.hypot(x, y), math.degrees(math.atan2(y, x)), len(self.candidatas)))

    def _alinear(self, ahora, pose, vista, hubo):
        self._actualizar_memoria(vista)
        q = self.puerta
        c_loc = a_local(pose, q["c"])
        d_c = math.hypot(*c_loc)
        if ahora - q["t"] > self.a.perdido_s and d_c > self.a.d_ciego:
            return self._a_buscar("(perdi la puerta)", pose)
        if ahora - self.t_estado > self.a.alinear_s:
            return self._a_buscar("(%.0f s alineando)" % self.a.alinear_s, pose)
        punto = (q["c"][0] - self.a.d_aprox * math.cos(q["u"]), q["c"][1] - self.a.d_aprox * math.sin(q["u"]))
        ex, ey = a_local(pose, punto)
        e = math.hypot(ex, ey)
        eth = envolver(q["u"] - pose[2]) if d_c < self.a.d_aprox + 0.15 else math.atan2(c_loc[1], c_loc[0])
        if e < self.a.tol_pos and abs(eth) < math.radians(self.a.tol_rumbo):
            return self.cambiar("CRUZAR", "alineado (%.2f m, %+.0f grados)" % (e, math.degrees(eth)))
        v = min(self.a.vel, self.a.k_pos * e) if e >= self.a.tol_pos else 0.0
        vx, vy = (v * ex / e, v * ey / e) if e > 1e-6 else (0.0, 0.0)
        wz = saturar(self.a.k_rumbo * eth, config.W_MAX)
        if abs(eth) > math.radians(35):            # muy torcido: primero apunta
            vx, vy = 0.3 * vx, 0.3 * vy
        self.cmd = (vx, vy, wz)
        self.nota = "a %.2f m del punto, %+.0f grados" % (e, math.degrees(eth))

    def _cruzar(self, ahora, pose, vista, hubo):
        q = self.puerta
        ux, uy = math.cos(q["u"]), math.sin(q["u"])
        dx, dy = pose[0] - q["c"][0], pose[1] - q["c"][1]
        avance = dx * ux + dy * uy                 # < 0 antes del centro
        lateral = -dx * uy + dy * ux               # > 0 a la izquierda de la linea de cruce
        if avance < -0.3:                          # aun lejos: la vision todavia corrige
            self._actualizar_memoria(vista)
        if avance >= self.a.d_salida:
            self.cruzadas.append(q["c"])
            self.reg.evento("Puerta %d cruzada (desvio lateral %.2f m)" % (len(self.cruzadas), lateral))
            return self._a_buscar("(cruce la puerta %d)" % len(self.cruzadas), pose)
        if ahora - self.t_estado > self.a.cruzar_s:
            self.cruzadas.append(q["c"])
            return self._a_buscar("(%.0f s cruzando)" % self.a.cruzar_s, pose)
        v_lat = saturar(-self.a.k_pos * lateral, 0.15)
        rel = envolver(q["u"] - pose[2])           # direccion de cruce vista desde el robot
        c, s = math.cos(rel), math.sin(rel)
        vx = c * self.a.v_cruce - s * v_lat
        vy = s * self.a.v_cruce + c * v_lat
        self.cmd = (vx, vy, saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "%+.2f m del centro, lateral %+.2f m" % (avance, lateral)

    # ------------------------------------------------------------ visor y consola
    def linea(self):
        txt = self.estado
        if self.nota:
            txt += "  | " + self.nota
        txt += "  | cruzadas %d" % len(self.cruzadas)
        return txt


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_argument_group("pista")
    g.add_argument("--separacion", type=float, default=config.CONO_SEPARACION_M,
                   help="distancia entre centros de los conos de una puerta, m (%.2f)" % config.CONO_SEPARACION_M)
    g.add_argument("--alto-cono", type=float, default=None,
                   help="alto del cono, m (por defecto el de config_conos.json; practica: 0.185)")
    g.add_argument("--alcance", type=float, default=4.5, help="ignora puertas mas lejos de esto, m")
    g = p.add_argument_group("movimiento")
    g.add_argument("--vel", type=float, default=0.30, help="velocidad maxima al alinear, m/s (0.30 = ~94 RPM)")
    g.add_argument("--v-cruce", type=float, default=0.28, help="velocidad al cruzar, m/s")
    g.add_argument("--w-busqueda", type=float, default=2.0, help="giro buscando, rad/s (2.0 = 115 grados/s, ~94 RPM)")
    g.add_argument("--k-pos", type=float, default=2.0, help="ganancia de posicion, 1/s")
    g.add_argument("--k-rumbo", type=float, default=2.0, help="ganancia de rumbo, 1/s")
    g = p.add_argument_group("decisiones")
    g.add_argument("--d-aprox", type=float, default=0.45, help="punto de alineacion antes del centro, m")
    g.add_argument("--d-salida", type=float, default=0.35, help="avance despues del centro para darla por cruzada, m")
    g.add_argument("--tol-pos", type=float, default=0.10, help="tolerancia del punto de alineacion, m")
    g.add_argument("--tol-rumbo", type=float, default=12.0, help="tolerancia de rumbo al alinear, grados")
    g.add_argument("--barrido", type=float, default=100.0, help="busqueda: gira hasta +- esto, grados (cubre puertas a 90 grados con la mitad del campo de la camara de margen)")
    g.add_argument("--mirar-s", type=float, default=0.4, help="busqueda: segundos quieto mirando al frente")
    g.add_argument("--latencia", type=float, default=0.05, help="retardo de la camara respecto de su marca de tiempo, s")
    g.add_argument("--w-medir", type=float, default=30.0, help="girando mas rapido que esto (grados/s) la imagen no se usa para ubicar")
    g.add_argument("--asentar-s", type=float, default=0.25, help="busqueda: al ver algo, espera quieto esto antes de medir, s")
    g.add_argument("--d-directa", type=float, default=1.2, help="puerta al frente mas cerca que esto: va sin barrer, m")
    g.add_argument("--confirmar", type=int, default=2, help="cuadros seguidos para creerle a una puerta")
    g.add_argument("--perdido-s", type=float, default=4.0, help="sin ver la puerta este tiempo (y lejos): buscar")
    g.add_argument("--d-ciego", type=float, default=0.8, help="mas cerca de esto no se exige verla, m")
    g.add_argument("--radio-cruzada", type=float, default=0.4, help="puerta a menos de esto de una cruzada = la misma, m")
    g.add_argument("--alinear-s", type=float, default=25.0)
    g.add_argument("--cruzar-s", type=float, default=10.0)
    g.add_argument("--sin-avance-s", type=float, default=15.0)
    g = p.add_argument_group("corrida")
    g.add_argument("--puerto", type=int, default=8080, help="puerto del visor de camara")
    g.add_argument("--sin-visor", action="store_true")
    g.add_argument("--camara", default=None)
    g.add_argument("--sin-registro", action="store_true")
    g.add_argument("--sim", action="store_true")
    g.add_argument("--max-s", type=float, default=0, help="terminar despues de este tiempo (pruebas)")
    args = p.parse_args()
    args.sin_camara = False
    config.CONO_SEPARACION_M = args.separacion        # lo lee vision.buscar_puerta en cada cuadro

    reg = Registro(activo=not args.sin_registro)
    if reg.carpeta:
        reg.evento("Registro en " + reg.carpeta)
    odom, falda, loco, perc, vision = robot.construir(args, reg)
    vision.buscar_aruco_siempre = False
    if args.alto_cono and hasattr(vision, "cfg"):
        vision.cfg["alto_cono_m"] = args.alto_cono     # solo en memoria (ojo: "Guardar color" del visor lo escribe)
    perc.enviar("F", 0)                               # TF-Luna quieto al frente: aqui no se esquiva
    cz = Cruzador(loco, perc, vision, odom, reg, args)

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
        from buscar_conos import hilo_enter
        threading.Thread(target=hilo_enter, args=(loco,), daemon=True).start()

    corriendo = [True]
    signal.signal(signal.SIGINT, lambda *_: corriendo.__setitem__(0, False))
    signal.signal(signal.SIGTERM, lambda *_: corriendo.__setitem__(0, False))
    print("Separacion de puertas %.2f m +- %.2f. BOTON (o Enter) arranca; otra vez = paro. Ctrl+C sale."
          % (config.CONO_SEPARACION_M, config.CONO_SEPARACION_TOL_M), flush=True)
    t_ini = t_estado = time.monotonic()
    try:
        while corriendo[0]:
            t0 = time.monotonic()
            cz.paso()
            if srv:
                srv.extra = cz.linea()
            pm = odom.pose_odom()
            reg.nav({"estado": cz.estado, "x": "%.3f" % pm[0], "y": "%.3f" % pm[1], "th": "%.3f" % pm[2],
                     "vx": "%.3f" % cz.cmd[0], "vy": "%.3f" % cz.cmd[1], "wz": "%.3f" % cz.cmd[2],
                     "cruzadas": len(cz.cruzadas)})
            if t0 - t_estado >= 1.0:
                t_estado = t0
                print("%-60s pose %.2f %.2f %4.0f  conos %d  loco %s" % (
                    cz.linea(), pm[0], pm[1], math.degrees(pm[2]), len(vision.resultado["conos"]),
                    "ok" if loco.conectado() else "--"), flush=True)
            reg.vaciar()
            if cz.estado == "TERMINADO" and args.sim:
                break
            if args.max_s and t0 - t_ini > args.max_s:
                break
            time.sleep(max(0.0, config.PERIODO_CMD_S - (time.monotonic() - t0)))
    finally:
        loco.parar()
        perc.enviar("F", 0)
        if httpd:
            httpd.shutdown()
        reg.evento("Fin. Estado %s, puertas cruzadas %d. Enlaces: loco %s perc %s" % (
            cz.estado, len(cz.cruzadas), loco.stats, perc.stats))
        reg.cerrar()
    return cz


if __name__ == "__main__":
    main()
