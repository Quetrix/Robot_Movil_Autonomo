"""vision.ubicar_conos: un cono tiene la base en el piso; algo colgado (el toro de la maquina de Red Bull junto
a P2, 1 dic) no. Sin camara: python3 -m unittest pruebas.test_vision_piso (desde Proyecto_Final)."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import vision as V


class TestConoEnElPiso(unittest.TestCase):
    def setUp(self):
        self.m = V.ModeloCamara(640, 480, 60.0)

    def _px(self, x, y, z):
        """Punto del marco robot -> pixel (inverso de ModeloCamara.rayo)."""
        m = self.m
        dx, dy, dz = x - m.x0, y - m.y0, z - m.h
        c, s = math.cos(m.t), math.sin(m.t)
        zc, yc, xc = dx * c - dz * s, -(dx * s + dz * c), -dy
        return m.cx + m.f * xc / zc, m.cy + m.f * yc / zc

    def _cono(self, dist, altura_base):
        u, vb = self._px(dist, 0.0, altura_base)
        _, vt = self._px(dist, 0.0, altura_base + 0.23)
        y = max(vt, 0.0)
        c = {"x": u - 10, "w": 20, "y": y, "h": vb - y}
        V.ubicar_conos([c], self.m, 0.23)
        return c

    def test_conos_en_el_piso_se_aceptan(self):
        for d in (0.5, 1.0, 1.5, 3.0):
            c = self._cono(d, 0.0)
            self.assertFalse(c.get("elevado", False), d)
            self.assertAlmostEqual(c["dist"], d, delta=0.1 * d)

    def test_algo_colgado_cerca_se_descarta(self):
        self.assertTrue(self._cono(1.2, 0.15).get("elevado"))
        self.assertTrue(self._cono(1.5, 0.8).get("elevado"))


if __name__ == "__main__":
    unittest.main()
