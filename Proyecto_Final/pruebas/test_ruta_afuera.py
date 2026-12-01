"""Curva con presupuesto de rueda y eleccion del par de conos segun el croquis (30 nov, corridas de P1-P2):
python3 -m unittest pruebas.test_ruta_afuera   (desde Proyecto_Final)."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import config
import mapa
import navegacion as N
from odometria import Odometria


def navegador(pose_mundo):
    odom = Odometria()
    odom.fijar_mundo(pose_mundo)
    reg = SimpleNamespace(evento=lambda *a: None, foto=lambda *a: None)
    return N.Navegador(SimpleNamespace(), SimpleNamespace(), None, odom, None, reg), odom


def par(cx, cy, d=None):
    return (cx, cy, 0.0, d or math.hypot(cx, cy), ((cx, cy - 0.3), (cx, cy + 0.3)))


class TestCurva(unittest.TestCase):
    def test_giro_no_pasa_el_presupuesto_de_rueda(self):
        nav, odom = navegador((7.0, 11.55, math.radians(130)))       # meta al oeste, 40 grados a la izquierda
        nav._i_obst = 99     # afuera: obstaculos inactivos
        nav.ir_a(odom.mundo_a_odom((3.5, 12.0)), math.pi, config.V_CRUCERO_AFUERA)
        vx, vy, wz = nav.cmd
        rueda = abs(vx) + abs(vy) + config.L_GEOM * abs(wz)
        tope = config.RPM_MAX * 2 * math.pi / 60 * config.RADIO_RUEDA
        self.assertLessEqual(rueda, tope)
        self.assertGreater(math.hypot(vx, vy), 0.6 * config.V_CRUCERO_AFUERA)   # el avance no cae
        self.assertGreater(abs(wz), math.radians(25))                          # y aun gira

    def test_afuera_no_manda_lateral(self):
        # el 30 nov vy = 0.2 m/s con PWM de 214 no movio el robot: afuera nunca se pide lateral
        nav, odom = navegador((5.0, 11.6, math.pi))
        nav._i_obst = 99
        for meta in ((3.5, 12.3), (4.9, 12.0), (4.95, 11.4)):       # lejos y a 0.2-0.4 m de lado
            nav.ir_a(odom.mundo_a_odom(meta), math.pi, config.V_CRUCERO_AFUERA)
            self.assertEqual(nav.cmd[1], 0.0)

    def test_adentro_sigue_holonomico(self):
        nav, odom = navegador((5.0, 11.6, math.pi))
        nav._i_obst = 0
        nav.falda = SimpleNamespace(pasillo=lambda *a, **k: 9.0)
        nav.ir_a(odom.mundo_a_odom((4.9, 12.0)), math.pi, 0.2)
        self.assertNotEqual(nav.cmd[1], 0.0)

    def test_afuera_va_mas_rapido(self):
        nav, _ = navegador((7.0, 11.55, 0.0))
        nav._i_obst = 99     # afuera: obstaculos inactivos
        self.assertEqual(nav.v_crucero(), config.V_CRUCERO_AFUERA)
        nav._i_obst = 0
        self.assertEqual(nav.v_crucero(), config.V_CRUCERO)


class TestElegirPar(unittest.TestCase):
    def test_prefiere_el_par_del_croquis_aunque_otro_este_mas_cerca(self):
        p = mapa.PUERTAS[1]                                          # P2, cruce hacia el oeste
        nav, odom = navegador((5.6, 11.6, math.pi))
        pose = odom.pose_odom()
        # P2 en el marco del robot (x adelante, y izquierda): centro 2.64 m adelante, 0.39 m a la derecha
        buena = par(2.64, -0.39)
        # un par mas cercano pero 1.4 m a la derecha: es hacia la cuneta, no la puerta
        mala = par(2.0, -1.8)
        elegido = nav._elegir_par({"pares": [mala, buena], "puerta": mala, "t": 1.0}, pose, p)
        self.assertIs(elegido, buena)

    def test_si_ninguno_cuadra_no_hay_puerta(self):
        p = mapa.PUERTAS[1]
        nav, odom = navegador((5.6, 11.6, math.pi))
        mala = par(2.0, -1.8)
        self.assertIsNone(nav._elegir_par({"pares": [mala], "puerta": mala, "t": 1.0}, odom.pose_odom(), p))


if __name__ == "__main__":
    unittest.main()
