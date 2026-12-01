"""Pruebas sin robot de explorar_aula.py con el mundo de test_cruzar_puertas (reloj simulado):
python3 -m unittest pruebas.test_explorar_aula   (desde Proyecto_Final)."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import config
import cruzar_puertas as CP
import explorar_aula as EX
from odometria import a_local
from pruebas.test_cruzar_puertas import DT, Mundo, Reloj


class FaldaPostes:
    """Obstaculos redondos (x, y, r) en el marco mundo, vistos como el pasillo de falda.py."""

    def __init__(self, m, postes):
        self.m, self.postes = m, postes

    def pasillo(self, rumbo, ancho=config.ROBOT_ANCHO_M + 0.06, ignorar=(), **kw):
        c, s = math.cos(rumbo), math.sin(rumbo)
        borde = abs(c) * config.ROBOT_LARGO_M / 2 + abs(s) * config.ROBOT_ANCHO_M / 2
        libre = math.inf
        for px, py, r in self.postes:
            x, y = a_local(self.m.pose, (px, py))
            if any(math.hypot(x - ix, y - iy) < ir for ix, iy, ir in ignorar):
                continue
            a, b = c * x + s * y, -s * x + c * y
            if a > 0 and abs(b) <= ancho / 2 + r:
                libre = min(libre, a - r - borde)
        return libre


def correr(puertas, segundos=120, postes=(), lista=()):
    reloj = Reloj()
    falso = SimpleNamespace(monotonic=reloj.monotonic)
    CP.time = EX.time = falso
    m = Mundo(puertas, sep=config.CONO_SEPARACION_M)
    loco = SimpleNamespace(armado=False, velocidad=lambda *c: None, ir_frente=False)
    perc = SimpleNamespace(keepalive=lambda: None, ir_trasero=False)
    vision = SimpleNamespace(resultado={"t": 0.0, "conos": [], "puerta": None, "aruco": None})
    odom = SimpleNamespace(pose_odom=lambda: tuple(m.odom), recorrido=0.0)
    reg = SimpleNamespace(evento=lambda *a: None)
    args = EX.argumentos(list(lista))
    args.tol_sep = config.CONO_SEPARACION_TOL_M
    ex = EX.Explorador(loco, perc, vision, odom, reg, args, FaldaPostes(m, postes))
    ex.verboso = False
    estados, n = [], 0
    while reloj.t < 100 + segundos:
        odom.recorrido = m.recorrido
        if n == 10:
            loco.armado = True
        vision.resultado = m.ver(reloj.t)
        cmd = ex.paso()
        m.mover(cmd if loco.armado else (0, 0, 0))
        if not estados or estados[-1] != ex.estado:
            estados.append(ex.estado)
        for px, py, r in postes:
            m.min_dist_cono = min(m.min_dist_cono, math.dist((px, py), m.pose[:2]) - r + 0.0575)
        reloj.t += DT
        n += 1
        if ex.estado in ("TERMINADO", "BLOQUEADO"):
            break
    return ex, m, estados


class TestExplorarAula(unittest.TestCase):
    def tearDown(self):
        CP.time = EX.time = __import__("time")

    def test_dos_puertas(self):
        ex, m, _ = correr([(1.4, 0.0, 0), (2.8, -1.2, -60)], segundos=60)
        self.assertTrue(all(m.cruzo(p) for p in m.puertas))
        self.assertGreater(m.min_dist_cono, 0.16)

    def test_puerta_detras_explora_con_vuelta(self):
        # la unica puerta queda detras: BUSCAR no la ve, avanza y la encuentra en GIRO360
        ex, m, estados = correr([(-1.0, 0.0, 180)], segundos=90)
        self.assertIn("GIRO360", estados)
        self.assertTrue(m.cruzo(m.puertas[0]))

    def test_vuelve_a_cruzar_la_misma_puerta(self):
        ex, m, estados = correr([(1.2, 0.0, 0)], segundos=150)
        self.assertIn("GIRO360", estados)
        self.assertGreaterEqual(len(ex.cruzadas), 2)

    def test_sin_nada_termina(self):
        ex, m, _ = correr([], segundos=200)
        self.assertEqual(ex.estado, "TERMINADO")

    def test_esquiva_obstaculo_y_cruza(self):
        # poste de 10 cm de radio a medio camino de la puerta
        ex, m, estados = correr([(2.0, 0.0, 0)], segundos=60, postes=[(0.9, 0.0, 0.10)])
        self.assertIn("EVITAR", estados)
        self.assertTrue(m.cruzo(m.puertas[0]))
        self.assertGreater(m.min_dist_cono, 0.10)


if __name__ == "__main__":
    unittest.main()
