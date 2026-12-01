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
from odometria import a_global, a_local
from pruebas.test_cruzar_puertas import DT, Mundo, Reloj


class FaldaPostes:
    """Obstaculos redondos (x, y, r) en el marco mundo, vistos como el pasillo de falda.py.
    Con conos=True los conos de las puertas tambien son obstaculos y dan puntos (puntos()) como el
    TF-Luna barriendo +-60 y los Sharp a +-45: el borde del cono (radio 3 cm a esa altura)."""

    def __init__(self, m, postes, conos=False):
        self.m, self.postes = m, list(postes)
        self.conos = [c for par in m.puertas for c in par] if conos else []
        self.postes += [(x, y, 0.03) for x, y in self.conos]

    def puntos(self, ahora=None):
        out = []
        for c in self.conos:
            x, y = a_local(self.m.pose, c)
            d, a = math.hypot(x, y), math.atan2(y, x)
            if 0.05 < d < 0.8 and abs(a) < math.radians(75):
                r = d - 0.03
                out.append((r * math.cos(a), r * math.sin(a), "tf"))
                out.append((r * math.cos(a) + 0.01, r * math.sin(a), "tf"))
        return out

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


def pared(a, b, paso=0.05):
    """Pared recta como fila de postes delgados."""
    n = max(1, int(math.dist(a, b) / paso))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, 0.03) for i in range(n + 1)]


class MundoConParedes(Mundo):
    """No deja pasar el robot a traves de los postes (choque = no se mueve)."""
    postes = ()

    def mover(self, cmd):
        antes = (list(self.pose), list(self.odom))
        super().mover(cmd)
        if any(math.dist(self.pose[:2], p[:2]) < p[2] + config.ROBOT_LARGO_M / 2 for p in self.postes):
            self.pose[:], self.odom[:] = antes          # choca: se queda (y las ruedas no avanzan)
            self.camino.pop()


def correr(puertas, segundos=120, postes=(), lista=(), ciego=0.0, ocultos=(), conos_falda=False, mundo=None):
    reloj = Reloj()
    falso = SimpleNamespace(monotonic=reloj.monotonic)
    CP.time = EX.time = falso
    m = (mundo or MundoConParedes)(puertas, sep=config.CONO_SEPARACION_M)
    m.postes = list(postes)
    loco = SimpleNamespace(armado=False, velocidad=lambda *c: None, ir_frente=False)
    perc = SimpleNamespace(keepalive=lambda: None, ir_trasero=False)
    vision = SimpleNamespace(resultado={"t": 0.0, "conos": [], "puerta": None, "aruco": None})
    odom = SimpleNamespace(pose_odom=lambda: tuple(m.odom), recorrido=0.0)
    reg = SimpleNamespace(evento=lambda *a: None)
    args = EX.argumentos(list(lista))
    args.tol_sep = config.CONO_SEPARACION_TOL_M
    ex = EX.Explorador(loco, perc, vision, odom, reg, args, FaldaPostes(m, postes, conos_falda))
    ex.verboso = False
    estados, n = [], 0
    while reloj.t < 100 + segundos:
        odom.recorrido = m.recorrido
        if n == 10:
            loco.armado = True
        r = m.ver(reloj.t)
        if ocultos:                                 # conos que la camara nunca detecta
            r["conos"] = [k for k in r["conos"]
                          if all(math.dist(a_global(m.pose, (k["xr"], k["yr"])), o) > 0.2 for o in ocultos)]
        if ciego:                                   # la camara no ve conos mas cerca que esto
            r["conos"] = [k for k in r["conos"] if k["dist"] > ciego]
        vision.resultado = r
        cmd = ex.paso()
        m.mover(cmd if loco.armado else (0, 0, 0))
        if not estados or estados[-1] != ex.estado:
            estados.append(ex.estado)
        for px, py, r in postes:
            m.min_dist_cono = min(m.min_dist_cono, math.dist((px, py), m.pose[:2]) - r + 0.0575)
        reloj.t += DT
        n += 1
    return ex, m, estados


class Deriva(MundoConParedes):
    """Se desliza de lado deriva*vx (m/s) sin que lo vea la odometria."""
    deriva = 0.15

    def mover(self, cmd):
        super().mover(cmd)
        th, d = self.pose[2], -self.deriva * self.v[0] * DT
        self.pose[0] += -math.sin(th) * d
        self.pose[1] += math.cos(th) * d


class TestExplorarAula(unittest.TestCase):
    def tearDown(self):
        CP.time = EX.time = __import__("time")

    def test_dos_puertas(self):
        ex, m, _ = correr([(1.4, 0.0, 0), (2.8, -1.2, -60)], segundos=60)
        self.assertTrue(all(m.cruzo(p) for p in m.puertas))
        self.assertGreater(m.min_dist_cono, 0.16)

    def test_puerta_a_un_lado_por_barrido(self):
        ex, m, estados = correr([(0.3, 1.4, 90)], segundos=60)
        self.assertIn("BARRIDO", estados)
        self.assertTrue(m.cruzo(m.puertas[0]))

    def test_sigue_un_cono_suelto_hasta_ver_la_pareja(self):
        # al inicio solo un cono queda en el campo de la camara (el otro a ~39 grados)
        ex, m, estados = correr([(1.5, 0.9, 0)], segundos=60)
        self.assertTrue(m.cruzo(m.puertas[0]))
        self.assertGreater(m.min_dist_cono, 0.16)

    def test_cruza_aunque_deje_de_ver_los_conos_de_cerca(self):
        ex, m, estados = correr([(2.0, 0.3, 15)], segundos=60, ciego=1.2)
        self.assertTrue(m.cruzo(m.puertas[0]))
        self.assertGreater(m.min_dist_cono, 0.16)

    def test_sin_nada_sigue_explorando(self):
        ex, m, estados = correr([], segundos=200)
        self.assertNotIn("TERMINADO", estados)
        self.assertGreater(estados.count("AVANZAR_B"), 3)
        self.assertGreater(m.recorrido, 3.0)

    def test_pared_enfrente_nunca_se_queda(self):
        # pared en x = 1.0 (de y = -3 a 3), sin conos: debe seguir explorando sin atravesarla
        ex, m, estados = correr([], segundos=150, postes=pared((1.0, -3.0), (1.0, 3.0)))
        self.assertNotIn("BLOQUEADO", estados)
        self.assertNotIn("TERMINADO", estados)
        self.assertLess(max(x for x, _ in m.camino), 1.0 - config.ROBOT_LARGO_M / 2 + 0.02)
        self.assertGreater(m.recorrido, 2.0)

    def test_esquina_usa_lateral_o_reversa(self):
        # esquina: pared enfrente y a la izquierda, puerta a la derecha detras de la esquina
        postes = pared((0.7, -0.3), (0.7, 1.5)) + pared((-1.0, 0.5), (0.7, 0.5))
        ex, m, estados = correr([(0.0, -1.6, -90)], segundos=150, postes=postes)
        self.assertNotIn("BLOQUEADO", estados)
        self.assertLess(max(x for x, _ in m.camino), 0.7 - config.ROBOT_LARGO_M / 2 + 0.02)
        self.assertTrue(m.cruzo(m.puertas[0]))

    def test_objetivo_tapado_se_abandona_y_sigue(self):
        # puerta detras de una pared de 3 m: la deja, explora, rodea la pared y termina cruzandola
        ex, m, estados = correr([(2.0, 0.0, 0)], segundos=150, postes=pared((1.2, -1.5), (1.2, 1.5)))
        self.assertIn("ESCAPAR", estados)
        self.assertNotIn("BLOQUEADO", estados)
        self.assertTrue(m.cruzo(m.puertas[0]))

    def test_esquiva_obstaculo_y_cruza(self):
        ex, m, estados = correr([(2.0, 0.0, 0)], segundos=60, postes=[(0.9, 0.0, 0.10)])
        self.assertIn("EVITAR", estados)
        self.assertTrue(m.cruzo(m.puertas[0]))
        self.assertGreater(m.min_dist_cono, 0.10)

    def test_cono_izquierdo_sin_pareja_pasa_por_su_derecha(self):
        # puerta en x = 2.0; el cono derecho no se detecta nunca; el izquierdo aparece a la izquierda del cuadro
        sep = config.CONO_SEPARACION_M
        ex, m, estados = correr([(2.0, -0.1, 0)], segundos=60, ocultos=[(2.0, -0.1 - sep / 2)])
        self.assertIn("RETROCEDER", estados)
        self.assertTrue(m.cruzo(m.puertas[0]))
        self.assertGreater(m.min_dist_cono, 0.14)

    def test_cono_derecho_sin_pareja_pasa_por_su_izquierda(self):
        sep = config.CONO_SEPARACION_M
        ex, m, estados = correr([(2.0, 0.1, 0)], segundos=60, ocultos=[(2.0, 0.1 + sep / 2)])
        self.assertIn("RETROCEDER", estados)
        self.assertTrue(m.cruzo(m.puertas[0]))
        self.assertGreater(m.min_dist_cono, 0.14)

    def test_frena_cerca_de_un_objeto(self):
        reloj = Reloj()
        EX.time = CP.time = SimpleNamespace(monotonic=reloj.monotonic)
        m = MundoConParedes([], sep=config.CONO_SEPARACION_M)
        args = EX.argumentos([])
        ex = EX.Explorador(SimpleNamespace(armado=False, ir_frente=False), SimpleNamespace(), None,
                           SimpleNamespace(pose_odom=lambda: (0, 0, 0), recorrido=0.0), SimpleNamespace(evento=print),
                           args, FaldaPostes(m, [(0.35, 0.0, 0.03)]))
        vx, vy, wz = ex._frenar((0, 0, 0), (0.34, 0.0, 0.5))
        self.assertAlmostEqual(math.hypot(vx, vy), args.v_lenta)
        self.assertEqual(wz, 0.5)
        self.assertEqual(ex._frenar((0, 0, 0), (0.0, 0.34, 0.0)), (0.0, 0.34, 0.0))   # de lado: libre

    def test_deriva_lateral_cruza_igual(self):
        # el robot real se va de lado (no lo ve la odometria) y la camara no ve conos a < 0.8 m:
        # la falda (TF + Sharp) corrige la puerta y, si no alcanza, reintenta; nunca la abandona
        for deriva in (0.1, 0.2):
            Deriva.deriva = deriva
            for p in ([(1.6, 0.0, 0)], [(2.2, 0.5, 20)]):
                ex, m, estados = correr(p, segundos=90, ciego=0.8, conos_falda=True, mundo=Deriva)
                self.assertTrue(m.cruzo(m.puertas[0]), (deriva, p, estados))
                self.assertGreater(m.min_dist_cono, 0.13, (deriva, p))

    def test_algo_en_la_puerta_reintenta_sin_abandonarla(self):
        # un poste en medio de la puerta: no la abandona, retrocede y reintenta, sin chocar
        ex, m, estados = correr([(1.6, 0.0, 0)], segundos=40, postes=[(1.6, 0.0, 0.03)])
        self.assertIn("REINTENTO", estados)
        self.assertNotIn("ESCAPAR", estados)
        self.assertIsNotNone(ex.puerta)
        self.assertGreater(ex.reintentos, 1)

    def test_presupuesto_de_rueda(self):
        vx, vy, wz = EX.presupuesto(0.34, 0.0, 2.0)
        self.assertLessEqual(abs(vx) + abs(vy) + config.L_GEOM * abs(wz),
                             config.RPM_MAX * 2 * math.pi / 60 * config.RADIO_RUEDA + 1e-9)


if __name__ == "__main__":
    unittest.main()
