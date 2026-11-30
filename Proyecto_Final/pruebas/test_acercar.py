"""Conos cortados por el borde, manchas sin forma de cono y acercamiento a un cono suelto:
python3 -m unittest pruebas.test_acercar   (desde Proyecto_Final)."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import config
import mapa
import navegacion as N
import vision as V
from odometria import Odometria

CFG = dict(V.CONFIG_DEFECTO, hsv_min=[2, 120, 90], hsv_max=[22, 255, 255])


def imagen(conos):
    img = np.full((480, 640, 3), (190, 190, 190), np.uint8)
    for pts in conos:
        cv2.fillPoly(img, [np.array(pts)], (0, 90, 255))
    return img


class TestDeteccion(unittest.TestCase):
    def test_cono_cortado_por_el_borde_se_acepta(self):
        img = imagen([[(-20, 200), (-60, 330), (30, 330)]])       # la mitad izquierda fuera
        conos, _ = V.detectar_conos(img, CFG)
        self.assertEqual(len(conos), 1)
        self.assertTrue(conos[0]["lado"])

    def test_conos_pegados_se_separan(self):
        img = imagen([[(300, 200), (260, 330), (340, 330)], [(345, 200), (305, 330), (385, 330)]])
        cv2.rectangle(img, (250, 310), (395, 335), (0, 90, 255), -1)   # bases unidas
        conos, _ = V.detectar_conos(img, CFG)
        self.assertEqual(len(conos), 2)
        centros = sorted(c["x"] + c["w"] / 2 for c in conos)
        self.assertLess(abs(centros[0] - 300), 15)
        self.assertLess(abs(centros[1] - 345), 15)

    def test_mancha_sin_forma(self):
        img = imagen([])
        cv2.rectangle(img, (250, 300), (400, 330), (0, 90, 255), -1)   # franja ancha: no es un cono
        manchas = []
        conos, _ = V.detectar_conos(img, CFG, manchas)
        self.assertEqual((len(conos), len(manchas)), (0, 1))

    def test_reflejo_en_el_piso_se_corta(self):
        # cono + su reflejo debajo (rombo), como en el piso pulido del aula
        img = imagen([[(320, 200), (290, 330), (350, 330)], [(295, 330), (345, 330), (320, 420)]])
        conos, _ = V.detectar_conos(img, CFG)
        self.assertEqual(len(conos), 1)
        self.assertLess(abs(conos[0]["y"] + conos[0]["h"] - 331), 6)     # la base, no la punta del reflejo

    def test_cono_normal_no_es_mancha(self):
        manchas = []
        conos, _ = V.detectar_conos(imagen([[(320, 200), (290, 330), (350, 330)]]), CFG, manchas)
        self.assertEqual((len(conos), len(manchas)), (1, 0))


class TestAcercar(unittest.TestCase):
    def navegador(self):
        odom = Odometria()
        odom.fijar_mundo((mapa.INICIO[0], mapa.INICIO[1], math.radians(mapa.INICIO[2])))
        reg = SimpleNamespace(evento=lambda *a: None, foto=lambda *a: None)
        nav = N.Navegador(SimpleNamespace(), SimpleNamespace(), None, odom, None, reg)
        return nav, odom

    def test_con_un_cono_va_frente_a_la_puerta_corregida(self):
        nav, odom = self.navegador()
        p = mapa.PUERTAS[0]
        desplazada = 0.6                                        # la puerta real esta 0.6 m al este del croquis
        cono_real = (p.conos()[0][0] + desplazada, p.conos()[0][1])
        nav._pistas = [("cono", odom.mundo_a_odom(cono_real))]
        meta, rumbo, _ = nav._plan_acercar(p)
        esperado = (p.x + desplazada - config.ACERCAR_VISTA_M * math.cos(p.rumbo),
                    p.y - config.ACERCAR_VISTA_M * math.sin(p.rumbo))
        self.assertLess(math.dist(meta, odom.mundo_a_odom(esperado)), 0.05)

    def test_mancha_hacia_la_puerta(self):
        nav, odom = self.navegador()
        pose = odom.pose_odom()
        nav._pistas = [("mancha", pose[2] + math.radians(10))]
        meta, rumbo, _ = nav._plan_acercar(mapa.PUERTAS[0])
        self.assertAlmostEqual(math.dist(meta, pose[:2]), config.ACERCAR_PASO_M, places=3)

    def test_mancha_en_otra_direccion_se_ignora(self):
        nav, odom = self.navegador()
        nav._pistas = [("mancha", odom.pose_odom()[2] + math.radians(170))]
        self.assertIsNone(nav._plan_acercar(mapa.PUERTAS[0]))


if __name__ == "__main__":
    unittest.main()
