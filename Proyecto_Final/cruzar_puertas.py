#!/usr/bin/env python3
"""Prueba generica de puertas: cruza la pareja de conos que tiene enfrente, avanza un poco y busca
la siguiente, primero al frente y luego a los lados. Si no ve ninguna, se detiene. No usa el croquis
(mapa.py): sirve en cualquier lugar con el robot y conos.

    python3 cruzar_puertas.py --alto-cono 0.185     # conos pequenos de practica (18.5 cm)
    python3 cruzar_puertas.py --separacion 0.60     # puertas de otra separacion (centro a centro)
    python3 cruzar_puertas.py --sim                 # logica sin robot (croquis de sim.py)

ARRANQUE: BOTON del robot o Enter en esta terminal; otra vez = PARO. Ctrl+C para y sale.
VISOR: http://<ip de la Pi>:8080 (hotspot: http://192.168.50.1:8080). La franja verde dice el estado.
No abrir a la vez robot.py, ver_camara.py, buscar_conos.py ni diagnostico.py.

IMPORTANTE: --alto-cono debe ser el alto REAL de los conos: la distancia sale de su altura aparente.
Con el alto equivocado todas las distancias salen escaladas (23.5 en vez de 18.5 cm = +27 %).

ARMADO DE LA PISTA
  - Cada puerta: dos conos a --separacion (0.50 m) entre CENTROS. Se acepta +-0.20 m.
  - Siguiente puerta a 1-3 m, al frente o desviada hasta ~90 grados. Nada mas naranja/rojo a la vista.
  - No esquiva: si algo queda a menos de --d-paro en la direccion de avance (TF-Luna fijo al frente,
    Sharp a +-45), se detiene (BLOQUEADO).

ESTADOS
  ESPERA --boton--> BUSCAR --puerta confirmada--> ALINEAR --en el punto--> CRUZAR --+
                      ^                                                             |
                      +----------- avanzo --d-salida despues del centro <-----------+
  BUSCAR: mira QUIETO en --vistas (por defecto 0, +-30, +-60, +-90 grados respecto de donde
          empezo): gira, espera --asentar-s, mira --mirar-s. Toma la PRIMERA vista con una puerta
          confirmada (3 cuadros), asi que la de enfrente gana; dentro de una vista, la mas cercana.
          Si en ninguna vista hay puerta: TERMINADO.
          Mirar quieto evita el desenfoque y el retardo de la camara al girar rapido.
  ALINEAR: va al punto a --d-aprox antes del centro, sobre la normal de la puerta, mirando al centro.
          La puerta se guarda en odom: si los conos salen del cuadro se sigue con odometria.
  CRUZAR: avanza por la normal corrigiendo el desvio lateral hasta --d-salida despues del centro.

DIAGNOSTICO: en registros/<fecha>/ quedan vision.csv (cada cuadro: conos vistos con distancia y
alto en pixeles, puerta elegida), eventos.txt, nav.csv y fotos al empezar cada vista, al confirmar
una puerta y al terminar. Si "no ve" una puerta, ahi se ve si fue el color (0 conos), la distancia
(separacion medida fuera de rango) o la logica.
"""
import argparse
import math
import os
import signal
import threading
import time

import config
import robot
from odometria import a_global, a_local, envolver
from registro import Registro


def saturar(v, lim):
    return max(-lim, min(lim, v))


def puertas_en(conos, separacion, tol):
    """Parejas de conos que forman puerta, en marco robot, la mas cercana primero (dentro de una
    vista; entre vistas gana la primera vista con puerta, o sea la de enfrente).
    Cada una: {"c": (x, y), "rumbo": normal hacia adelante, "dist", "conos", "sep"}."""
    out = []
    for i in range(len(conos)):
        for j in range(i + 1, len(conos)):
            a, b = conos[i], conos[j]
            sep = math.hypot(a["xr"] - b["xr"], a["yr"] - b["yr"])
            if abs(sep - separacion) > tol:
                continue
            if "h" in a and "h" in b and max(a["h"], b["h"]) > 1.8 * min(a["h"], b["h"]):
                continue                                 # tamanos incompatibles: no son pareja
            cx, cy = (a["xr"] + b["xr"]) / 2, (a["yr"] + b["yr"]) / 2
            nx, ny = -(b["yr"] - a["yr"]), b["xr"] - a["xr"]
            if nx * cx + ny * cy < 0:
                nx, ny = -nx, -ny
            out.append({"c": (cx, cy), "rumbo": math.atan2(ny, nx), "dist": math.hypot(cx, cy),
                        "conos": [(a["xr"], a["yr"]), (b["xr"], b["yr"])], "sep": sep})
    out.sort(key=lambda p: p["dist"])
    return out


class Cruzador:
    """Maquina de estados del docstring. paso() se llama a 20 Hz y deja self.cmd."""
    verboso = True

    def __init__(self, loco, perc, vision, odom, reg, args, falda=None):
        self.loco, self.perc, self.vision, self.odom, self.reg = loco, perc, vision, odom, reg
        self.falda = falda
        self.a = args
        self.estado = "ESPERA"
        self.t_estado = time.monotonic()
        self.cmd = (0.0, 0.0, 0.0)
        self.nota = ""
        self.puerta = None          # en odom: {"c", "u", "conos", "t"}
        self.cruzadas = []
        self._t_vis = 0.0
        self._armado_antes = False
        self._avance = (0.0, 0.0)
        self._csv = None
        self.vistas = [math.radians(float(v)) for v in str(args.vistas).split(",")]
        self._a_buscar_datos(0.0)

    # ------------------------------------------------------------ utilidades
    def cambiar(self, estado, motivo=""):
        if estado != self.estado:
            self.reg.evento("%s -> %s %s" % (self.estado, estado, motivo))
            if self.verboso:
                print("[%s -> %s] %s" % (self.estado, estado, motivo), flush=True)
            self.estado, self.t_estado = estado, time.monotonic()
            self.nota = ""
            if estado in ("TERMINADO", "BLOQUEADO"):
                self._foto(estado.lower())

    def _foto(self, etiqueta):
        foto = getattr(self.reg, "foto", None)
        cuadro = getattr(self.vision, "ultimo_cuadro", None)
        if foto and cuadro is not None:
            foto(cuadro, etiqueta)

    def _anotar(self, r, puertas):
        carpeta = getattr(self.reg, "carpeta", None)
        if not carpeta:
            return
        if self._csv is None:
            self._csv = open(os.path.join(carpeta, "vision.csv"), "w", encoding="utf-8")
            self._csv.write("t,estado,n_conos,conos(x:y:dist:h_px),n_puertas,puerta(cx:cy:sep:dist)\n")
        conos = ";".join("%.2f:%.2f:%.2f:%s" % (k["xr"], k["yr"], k["dist"], k.get("h", "")) for k in r["conos"] if "xr" in k)
        p = puertas[0] if puertas else None
        self._csv.write("%.3f,%s,%d,%s,%d,%s\n" % (r["t"], self.estado, len(r["conos"]), conos, len(puertas),
                                                   "%.2f:%.2f:%.2f:%.2f" % (p["c"][0], p["c"][1], p["sep"], p["dist"]) if p else ""))

    def _ver(self, pose):
        """(puertas nuevas en odom, la mas cercana primero, hubo cuadro nuevo)."""
        r = self.vision.resultado
        if r["t"] <= self._t_vis:
            return [], False
        self._t_vis = r["t"]
        conos = [k for k in r["conos"] if "xr" in k]
        puertas = puertas_en(conos, self.a.separacion, self.a.tol_sep)
        self._anotar(r, puertas)
        out = []
        for p in puertas:
            if p["dist"] > self.a.alcance:
                continue
            c = a_global(pose, p["c"])
            if any(math.dist(c, q) < self.a.radio_cruzada for q in self.cruzadas):
                continue
            linea = math.atan2(p["c"][1], p["c"][0])      # lejos, la normal medida es ruidosa
            peso = 0.3 if p["dist"] > 1.5 else 0.8
            u = envolver(pose[2] + linea + peso * saturar(envolver(p["rumbo"] - linea), math.radians(60)))
            out.append({"c": c, "u": u, "conos": [a_global(pose, k) for k in p["conos"]],
                        "t": r["t"], "dist": p["dist"]})
        return out, True

    def _fundir(self, puertas):
        """Actualiza la puerta guardada con la observacion mas cercana a ella."""
        q = self.puerta
        if not puertas or abs(self.cmd[2]) > 0.8:          # girando rapido: imagen poco fiable
            return
        p = min(puertas, key=lambda p: math.dist(p["c"], q["c"]))
        if math.dist(p["c"], q["c"]) > 0.4:
            return
        a = 0.5 if p["dist"] < 1.5 else 0.25
        q["c"] = (q["c"][0] + a * (p["c"][0] - q["c"][0]), q["c"][1] + a * (p["c"][1] - q["c"][1]))
        q["u"] = envolver(q["u"] + a * envolver(p["u"] - q["u"]))
        q["conos"], q["t"] = p["conos"], p["t"]

    def _a_buscar_datos(self, yaw):
        self.yaw0, self.i_vista, self.sub = yaw, 0, "girar"
        self.t_sub, self._err_prev, self.obs = time.monotonic(), None, []

    def _a_buscar(self, motivo, pose):
        self.puerta = None
        self._a_buscar_datos(pose[2])
        self.cambiar("BUSCAR", motivo)

    def _bloqueado(self, pose, direccion):
        """True (y se detiene) si hay algo a menos de --d-paro en la direccion de avance que no
        sea un cono de la puerta actual."""
        if self.falda is None:
            return False
        ign = [(*a_local(pose, k), self.a.r_cono) for k in self.puerta["conos"]] if self.puerta else []
        libre = self.falda.pasillo(direccion, ignorar=ign)
        if libre < self.a.d_paro:
            self.cmd = (0.0, 0.0, 0.0)
            self.cambiar("BLOQUEADO", "algo a %.2f m en la direccion de avance" % libre)
            return True
        return False

    # ------------------------------------------------------------ un paso (20 Hz)
    def paso(self):
        ahora = time.monotonic()
        armado = self.loco.armado
        pose = self.odom.pose_odom()
        if armado and not self._armado_antes:
            self._avance = (ahora, self.odom.recorrido)
            self._a_buscar("(armado)", pose)
        if not armado and self._armado_antes:
            self.cambiar("ESPERA", "(paro)")
        self._armado_antes = armado
        self.perc.keepalive()
        puertas, hubo = self._ver(pose)
        self.cmd = (0.0, 0.0, 0.0)
        if armado and self.estado in ("BUSCAR", "ALINEAR", "CRUZAR"):
            getattr(self, "_" + self.estado.lower())(ahora, pose, puertas, hubo)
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
    def _buscar(self, ahora, pose, puertas, hubo):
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
            self._foto("vista_%+.0f" % grados)
        # mirar: solo cuadros tomados ya quieto
        if hubo and self.vision.resultado["t"] > self.t_sub:
            self.obs.append(puertas[0] if puertas else None)
            ultima = self.obs[-1]
            if ultima is not None:
                iguales = [p for p in self.obs if p is not None and math.dist(p["c"], ultima["c"]) < 0.3]
                if len(iguales) >= self.a.confirmar:
                    n = len(iguales)
                    self.puerta = {
                        "c": (sum(p["c"][0] for p in iguales) / n, sum(p["c"][1] for p in iguales) / n),
                        "u": math.atan2(sum(math.sin(p["u"]) for p in iguales), sum(math.cos(p["u"]) for p in iguales)),
                        "conos": ultima["conos"], "t": ultima["t"]}
                    self._foto("puerta")
                    x, y = a_local(pose, self.puerta["c"])
                    return self.cambiar("ALINEAR", "puerta %d a %.2f m, %+.0f grados (vista %+.0f)" % (
                        len(self.cruzadas) + 1, math.hypot(x, y), math.degrees(math.atan2(y, x)), grados))
        mirar = self.a.mirar_s * (1.5 if self.i_vista == 0 else 1.0)
        self.nota = "mirando a %+.0f grados (%d/%d cuadros con puerta)" % (
            grados, sum(p is not None for p in self.obs), len(self.obs))
        if ahora - self.t_sub < mirar:
            return
        self.i_vista += 1
        if self.i_vista >= len(self.vistas):
            if self.cruzadas:
                return self.cambiar("TERMINADO", "sin puertas nuevas: cruce %d" % len(self.cruzadas))
            return self.cambiar("TERMINADO", "no veo ninguna puerta (ver vision.csv y fotos)")
        self.sub, self.t_sub, self._err_prev = "girar", ahora, None

    def _alinear(self, ahora, pose, puertas, hubo):
        self._fundir(puertas)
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
        if abs(eth) > math.radians(35):                    # muy torcido: primero apunta
            vx, vy = 0.3 * vx, 0.3 * vy
        if v > 0 and self._bloqueado(pose, math.atan2(vy, vx)):
            return
        self.cmd = (vx, vy, saturar(self.a.k_rumbo * eth, config.W_MAX))
        self.nota = "a %.2f m del punto, %+.0f grados" % (e, math.degrees(eth))

    def _cruzar(self, ahora, pose, puertas, hubo):
        q = self.puerta
        ux, uy = math.cos(q["u"]), math.sin(q["u"])
        dx, dy = pose[0] - q["c"][0], pose[1] - q["c"][1]
        avance = dx * ux + dy * uy                 # < 0 antes del centro
        lateral = -dx * uy + dy * ux               # > 0 a la izquierda de la linea de cruce
        if avance < -0.35:                         # los conos aun se ven: la vision corrige
            self._fundir(puertas)
        if avance >= self.a.d_salida:
            self.cruzadas.append(q["c"])
            self.reg.evento("Puerta %d cruzada (desvio lateral %.2f m)" % (len(self.cruzadas), lateral))
            return self._a_buscar("(cruce la puerta %d)" % len(self.cruzadas), pose)
        if ahora - self.t_estado > self.a.cruzar_s:
            self.cruzadas.append(q["c"])
            return self._a_buscar("(%.0f s cruzando)" % self.a.cruzar_s, pose)
        v_lat = saturar(-self.a.k_pos * lateral, 0.15)
        rel = envolver(q["u"] - pose[2])
        c, s = math.cos(rel), math.sin(rel)
        vx, vy = c * self.a.v_cruce - s * v_lat, s * self.a.v_cruce + c * v_lat
        if self._bloqueado(pose, math.atan2(vy, vx)):
            return
        self.cmd = (vx, vy, saturar(self.a.k_rumbo * rel, config.W_MAX))
        self.nota = "%+.2f m del centro, lateral %+.2f m" % (avance, lateral)

    # ------------------------------------------------------------ visor y consola
    def linea(self):
        txt = self.estado
        if self.nota:
            txt += "  | " + self.nota
        return txt + "  | cruzadas %d" % len(self.cruzadas)

    def cerrar(self):
        if self._csv:
            self._csv.close()


def argumentos(lista=None, extra=None, descripcion=None):
    """extra(p): agrega opciones de otro programa que reusa estas (explorar_aula.py)."""
    p = argparse.ArgumentParser(description=descripcion or __doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    agregar_opciones(p)
    if extra:
        extra(p)
    return p.parse_args(lista)


def agregar_opciones(p):
    """Opciones de pista, movimiento, decisiones y corrida (tambien las usa adentro.py)."""
    g = p.add_argument_group("pista")
    g.add_argument("--separacion", type=float, default=config.CONO_SEPARACION_M,
                   help="distancia entre centros de los conos de una puerta, m (%.2f)" % config.CONO_SEPARACION_M)
    g.add_argument("--tol-sep", type=float, default=0.20, help="tolerancia de la separacion, m")
    g.add_argument("--alto-cono", type=float, default=None,
                   help="alto REAL del cono, m (por defecto el de config_conos.json; practica: 0.185)")
    g.add_argument("--alcance", type=float, default=4.0, help="ignora puertas mas lejos de esto, m")
    g = p.add_argument_group("movimiento")
    g.add_argument("--vel", type=float, default=0.30, help="velocidad maxima al alinear, m/s (~94 RPM)")
    g.add_argument("--v-cruce", type=float, default=0.28, help="velocidad al cruzar, m/s")
    g.add_argument("--w-giro", type=float, default=2.0, help="giro entre vistas, rad/s (2.0 = 115 grados/s)")
    g.add_argument("--k-pos", type=float, default=2.0, help="ganancia de posicion, 1/s")
    g.add_argument("--k-rumbo", type=float, default=2.0, help="ganancia de rumbo, 1/s")
    g = p.add_argument_group("decisiones")
    g.add_argument("--vistas", default="0,30,-30,60,-60,90,-90",
                   help="direcciones donde busca, grados, en orden (cada 30: el campo es de 60 y una puerta cercana ocupa ~20)")
    g.add_argument("--asentar-s", type=float, default=0.35, help="espera quieto antes de mirar, s")
    g.add_argument("--mirar-s", type=float, default=0.8, help="tiempo mirando en cada vista, s (al frente x1.5)")
    g.add_argument("--confirmar", type=int, default=3, help="cuadros con la misma puerta para creerle")
    g.add_argument("--d-aprox", type=float, default=0.50, help="punto de alineacion antes del centro, m")
    g.add_argument("--d-salida", type=float, default=0.50, help="avance despues del centro antes de buscar, m")
    g.add_argument("--tol-pos", type=float, default=0.10, help="tolerancia del punto de alineacion, m")
    g.add_argument("--tol-rumbo", type=float, default=12.0, help="tolerancia de rumbo al alinear, grados")
    g.add_argument("--perdido-s", type=float, default=3.0, help="sin ver la puerta este tiempo (y lejos): buscar")
    g.add_argument("--d-ciego", type=float, default=0.8, help="mas cerca de esto no se exige verla, m")
    g.add_argument("--radio-cruzada", type=float, default=0.4)
    g.add_argument("--d-paro", type=float, default=0.15, help="obstaculo a menos de esto: BLOQUEADO, m")
    g.add_argument("--r-cono", type=float, default=0.20, help="radio alrededor de cada cono que no es obstaculo, m")
    g.add_argument("--alinear-s", type=float, default=20.0)
    g.add_argument("--cruzar-s", type=float, default=10.0)
    g.add_argument("--sin-avance-s", type=float, default=15.0)
    g = p.add_argument_group("corrida")
    g.add_argument("--puerto", type=int, default=8080, help="puerto del visor de camara")
    g.add_argument("--sin-visor", action="store_true")
    g.add_argument("--camara", default=None)
    g.add_argument("--sin-registro", action="store_true")
    g.add_argument("--sim", action="store_true")
    g.add_argument("--max-s", type=float, default=0, help="terminar despues de este tiempo (pruebas)")


def main():
    args = argumentos()
    args.sin_camara = False
    config.CONO_SEPARACION_M = args.separacion        # tambien para la linea amarilla del visor

    reg = Registro(activo=not args.sin_registro)
    if reg.carpeta:
        reg.evento("Registro en " + reg.carpeta)
    odom, falda, loco, perc, vision = robot.construir(args, reg)
    vision.buscar_aruco_siempre = False
    if hasattr(vision, "cfg"):
        if args.alto_cono:
            vision.cfg["alto_cono_m"] = args.alto_cono  # solo en memoria (ojo: "Guardar color" del visor lo escribe)
        print("Alto de cono usado: %.3f m. Si no es el de estos conos, todas las distancias salen mal "
              "(--alto-cono)." % vision.cfg["alto_cono_m"], flush=True)
    perc.enviar("F", 0)                               # TF-Luna fijo al frente (solo para frenar)
    cz = Cruzador(loco, perc, vision, odom, reg, args, falda)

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
    print("Puertas de %.2f m +- %.2f. BOTON (o Enter) arranca; otra vez = paro. Ctrl+C sale."
          % (args.separacion, args.tol_sep), flush=True)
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
                print("%-62s pose %.2f %.2f %4.0f  conos %d  fps %.0f" % (
                    cz.linea(), pm[0], pm[1], math.degrees(pm[2]), len(vision.resultado["conos"]),
                    getattr(vision, "fps", 0)), flush=True)
            reg.vaciar()
            if cz.estado in ("TERMINADO", "BLOQUEADO") and args.sim:
                break
            if args.max_s and t0 - t_ini > args.max_s:
                break
            time.sleep(max(0.0, config.PERIODO_CMD_S - (time.monotonic() - t0)))
    finally:
        loco.parar()
        perc.enviar("F", 0)
        if httpd:
            httpd.shutdown()
        cz.cerrar()
        reg.evento("Fin. Estado %s, puertas cruzadas %d. Enlaces: loco %s perc %s" % (
            cz.estado, len(cz.cruzadas), loco.stats, perc.stats))
        reg.cerrar()
    return cz


if __name__ == "__main__":
    main()
