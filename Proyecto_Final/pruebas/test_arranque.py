"""robot_total.bucle con --reiniciar-al-parar: el boton con el robot en marcha corta la corrida (arrancar.sh la
vuelve a lanzar). Sin robot: python3 -m unittest pruebas.test_arranque (desde Proyecto_Final)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import robot_total as RT


class _Reg:
    activo = False

    def __init__(self):
        self.eventos = []

    def evento(self, t):
        self.eventos.append(t)

    def nav(self, fila):
        pass

    def vaciar(self):
        pass


class _Obj:
    """Armado en el paso 3 (boton), desarmado en el paso `paro` (boton otra vez)."""

    def __init__(self, paro):
        self.n, self.paro, self.estado, self.nota = 0, paro, "ESPERA", ""
        self.loco = self

    @property
    def armado(self):
        return 3 <= self.n < self.paro

    def paso(self):
        self.n += 1

    def pose_odom(self):
        return (0.0, 0.0, 0.0)

    def linea(self):
        return ""


class TestReinicio(unittest.TestCase):
    def setUp(self):
        RT.PARADO["boton"] = False
        self._periodo, RT.config.PERIODO_CMD_S = RT.config.PERIODO_CMD_S, 0.0

    def tearDown(self):
        RT.config.PERIODO_CMD_S = self._periodo
        RT.PARADO["boton"] = False

    def test_boton_en_marcha_corta_la_corrida(self):
        o, reg = _Obj(paro=8), _Reg()
        RT.bucle(o, o, reg, None, [True], 5.0, lambda x: x.n > 50, lambda x, p: {}, reiniciar=True)
        self.assertTrue(RT.PARADO["boton"])
        self.assertEqual(o.n, 8)                              # salio en el paso en que se desarmo
        self.assertTrue(any("BOTON" in e for e in reg.eventos))

    def test_esperando_el_boton_no_corta(self):
        o = _Obj(paro=8)
        o.n = -1000                                           # nunca llega a armarse en estos pasos
        RT.bucle(o, o, _Reg(), None, [True], 5.0, lambda x: x.n > -950, lambda x, p: {}, reiniciar=True)
        self.assertFalse(RT.PARADO["boton"])

    def test_sin_la_opcion_sigue_como_antes(self):
        o = _Obj(paro=8)
        RT.bucle(o, o, _Reg(), None, [True], 5.0, lambda x: x.n > 20, lambda x, p: {}, reiniciar=False)
        self.assertFalse(RT.PARADO["boton"])
        self.assertEqual(o.n, 21)


if __name__ == "__main__":
    unittest.main()
