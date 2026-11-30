"""Pruebas sin robot de cruzar_puertas.py con un mundo cinematico simple (reloj simulado):
python3 -m unittest pruebas.test_cruzar_puertas   (desde Proyecto_Final)."""
import math
import random
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import config
import cruzar_puertas as CP
import geometria_robot as G
from enlaces import piso_rueda
from odometria import a_global, a_local, envolver
from vision import buscar_puerta

DT = config.PERIODO_CMD_S


class Reloj:
    def __init__(self):
        self.t = 100.0

    def monotonic(self):
        return self.t


class Mundo:
    """Robot holonomico con retardo de primer orden, odometria con error de escala y camara ideal
    con ruido. Las puertas son (centro_x, centro_y, rumbo_de_cruce_deg)."""

    def __init__(self, puertas, sep=0.5, error_escala=0.03, semilla=1):
        self.rng = random.Random(semilla)
        self.pose = [0.0, 0.0, 0.0]
        self.odom = [0.0, 0.0, 0.0]
        self.v = [0.0, 0.0, 0.0]
        self.k = 1 + error_escala
        self.recorrido = 0.0
        self.puertas = []
        for x, y, r in puertas:
            r = math.radians(r)
            nx, ny = -math.sin(r), math.cos(r)
            self.puertas.append(((x + sep / 2 * nx, y + sep / 2 * ny), (x - sep / 2 * nx, y - sep / 2 * ny)))
        self.camino = [tuple(self.pose[:2])]
        self.min_dist_cono = math.inf

    def mover(self, cmd):
        cmd = piso_rueda(*cmd)
        for i in range(3):
            self.v[i] += (cmd[i] - self.v[i]) * min(1.0, DT / 0.15)
        vx, vy, wz = self.v
        for p, k in ((self.pose, 1.0), (self.odom, self.k)):
            c, s = math.cos(p[2]), math.sin(p[2])
            p[0] += (c * vx - s * vy) * DT * k
            p[1] += (s * vx + c * vy) * DT * k
            p[2] = envolver(p[2] + wz * DT)
        self.recorrido += math.hypot(vx, vy) * DT * self.k
        self.camino.append(tuple(self.pose[:2]))
        for par in self.puertas:
            for c in par:
                self.min_dist_cono = min(self.min_dist_cono, math.dist(c, self.pose[:2]))

    def ver(self, t):
        cam = a_global(self.pose, (G.CAMARA_X_MM / 1000, 0.0)) + (self.pose[2],)
        conos = []
        for par in self.puertas:
            for c in par:
                lx, ly = a_local(cam, c)
                d, ang = math.hypot(lx, ly), math.atan2(ly, lx)
                if 0.3 < d < 4.0 and abs(ang) < math.radians(30):
                    d *= self.rng.gauss(1, 0.04)
                    ang += self.rng.gauss(0, math.radians(1))
                    xr, yr = G.CAMARA_X_MM / 1000 + d * math.cos(ang), d * math.sin(ang)
                    conos.append({"xr": xr, "yr": yr, "dist": math.hypot(xr, yr), "rumbo": math.atan2(yr, xr)})
        return {"t": t, "conos": conos, "puerta": buscar_puerta(conos), "aruco": None}

    def cruzo(self, par):
        """True si el camino real cruza el segmento entre los dos conos."""
        (ax, ay), (bx, by) = par

        def lado(p, q, r):
            return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
        for p, q in zip(self.camino, self.camino[1:]):
            if lado(p, q, (ax, ay)) * lado(p, q, (bx, by)) < 0 and lado((ax, ay), (bx, by), p) * lado((ax, ay), (bx, by), q) < 0:
                return True
        return False


def correr(puertas, segundos=150, **kw):
    reloj = Reloj()
    CP.time = SimpleNamespace(monotonic=reloj.monotonic)
    m = Mundo(puertas, **kw)
    loco = SimpleNamespace(armado=False, velocidad=lambda *c: None)
    perc = SimpleNamespace(keepalive=lambda: None)
    vision = SimpleNamespace(resultado={"t": 0.0, "conos": [], "puerta": None, "aruco": None})
    odom = SimpleNamespace(pose_odom=lambda: tuple(m.odom))
    odom_obj = odom
    reg = SimpleNamespace(evento=lambda *a: None)
    args = CP.argparse.Namespace(
        separacion=0.5, alcance=4.5, vel=0.30, v_cruce=0.28, w_busqueda=2.0, k_pos=2.0, k_rumbo=2.0,
        d_aprox=0.45, d_salida=0.35, tol_pos=0.10, tol_rumbo=12.0, barrido=100.0, mirar_s=0.4, d_directa=1.2, confirmar=2, asentar_s=0.25, latencia=0.05, w_medir=30.0,
        perdido_s=4.0, d_ciego=0.8, radio_cruzada=0.4, alinear_s=25.0, cruzar_s=10.0, sin_avance_s=15.0)
    cz = CP.Cruzador(loco, perc, vision, odom_obj, reg, args)
    cz.verboso = False
    n = 0
    while reloj.t < 100 + segundos:
        odom_obj.recorrido = m.recorrido
        if n == 10:
            loco.armado = True
        if n % 1 == 0:
            vision.resultado = m.ver(reloj.t)
        cmd = cz.paso()
        m.mover(cmd if loco.armado else (0, 0, 0))
        reloj.t += DT
        n += 1
        if cz.estado == "TERMINADO":
            break
    return cz, m


class TestCruzarPuertas(unittest.TestCase):
    def tearDown(self):
        CP.time = __import__("time")

    def test_tres_puertas_y_se_detiene(self):
        puertas = [(1.6, 0.1, 0), (3.4, 1.0, 40), (4.6, -0.2, -60)]
        cz, m = correr(puertas)
        self.assertEqual(cz.estado, "TERMINADO")
        self.assertEqual(len(cz.cruzadas), 3)
        for par in m.puertas:
            self.assertTrue(m.cruzo(par))
        self.assertGreater(m.min_dist_cono, 0.16)        # 0.10 medio robot + 0.0575 radio de la base

    def test_siguiente_puerta_a_la_derecha(self):
        # como en la pista: tras cruzar, la siguiente pareja queda a 90 grados a la derecha
        cz, m = correr([(1.2, 0.0, 0), (2.4, -1.6, -90)])
        self.assertEqual(len(cz.cruzadas), 2)
        self.assertTrue(all(m.cruzo(p) for p in m.puertas))
        self.assertGreater(m.min_dist_cono, 0.16)

    def test_puerta_a_un_lado(self):
        cz, m = correr([(0.3, 1.3, 90)])                  # a la izquierda: la encuentra al barrer
        self.assertEqual(len(cz.cruzadas), 1)
        self.assertTrue(m.cruzo(m.puertas[0]))

    def test_sin_puertas_termina(self):
        cz, m = correr([])
        self.assertEqual(cz.estado, "TERMINADO")
        self.assertEqual(len(cz.cruzadas), 0)

    def test_comandos_respetan_piso(self):
        for cmd in [(0.03, 0, 0), (0, 0, 0.2), (0.02, 0.01, 0.1)]:
            vx, vy, wz = piso_rueda(*cmd)
            self.assertGreaterEqual(abs(vx) + abs(vy) + config.L_GEOM * abs(wz), config.V_RUEDA_MIN - 1e-9)


if __name__ == "__main__":
    unittest.main()
