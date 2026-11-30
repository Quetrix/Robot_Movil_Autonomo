"""Flujos del visor (ver_camara.py) con una camara simulada:
python3 -m unittest pruebas.test_visor   (desde Proyecto_Final)."""
import itertools
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import vision as V
import ver_camara as VC

CTR = {"auto_exposure": {"tipo": "menu", "opciones": {1: "Manual Mode", 3: "Aperture Priority Mode"},
                         "min": 0, "max": 3, "default": 3, "value": 3},
       "exposure_time_absolute": {"tipo": "int", "min": 1, "max": 5000, "default": 157, "value": 157},
       "gain": {"tipo": "int", "min": 0, "max": 100, "default": 0, "value": 0}}


class CamaraFalsa:
    """Dos conos; con exposicion alta el naranja se quema a blanco (sol)."""

    def __init__(self):
        self.exp = 300
        self.cfg = V.cargar_config()
        self.indice = 0
        self.fps = 10
        self._t = itertools.count(1)

    @property
    def resultado(self):
        conos, _ = V.detectar_conos(self.ultimo_cuadro, self.cfg)
        V.ubicar_conos(conos, V.ModeloCamara(640, 480, 60), self.cfg["alto_cono_m"])
        return {"t": next(self._t), "conos": conos, "puerta": V.buscar_puerta(conos), "aruco": None}

    @property
    def ultimo_cuadro(self):
        k = self.exp / 40.0
        img = np.full((480, 640, 3), 120, np.float32) * min(k, 1.5)
        for cx in (140, 500):           # ~0.63 m entre centros a ~1 m
            m = np.zeros((480, 640), np.uint8)
            cv2.fillPoly(m, [np.array([[cx, 200], [cx - 40, 330], [cx + 40, 330]])], 1)
            img[m > 0] = np.array([20, 110, 255], np.float32) * k + max(0.0, k - 1) * 120
        return np.clip(img, 0, 255).astype(np.uint8)


class TestVisor(unittest.TestCase):
    def setUp(self):
        self._ruta = V.RUTA_CONFIG
        V.RUTA_CONFIG = Path(tempfile.mkdtemp()) / "c.json"
        self.cam = CamaraFalsa()
        cam = self.cam

        def fijar(indice, valores):
            if "exposure_time_absolute" in valores:
                cam.exp = valores["exposure_time_absolute"]
            return True, ""
        self._orig = (V.listar_controles, V.fijar_controles)
        V.listar_controles, V.fijar_controles = (lambda i: CTR), fijar
        self.s = VC.Servidor(self.cam)

    def tearDown(self):
        V.RUTA_CONFIG = self._ruta
        V.listar_controles, V.fijar_controles = self._orig

    def calibrar(self):
        self.s.cero()
        self.s.caja(125 / 640, 250 / 480, 155 / 640, 320 / 480)
        return self.s.autocalibrar()

    def test_nuevo_guardar_y_estado(self):
        e = self.s.nuevo("aula")
        self.assertTrue(e["sin_guardar"])
        self.assertIn("aula", e["perfiles"])
        e = self.calibrar()
        self.assertTrue(e["sin_guardar"])
        e = self.s.guardar()
        self.assertFalse(e["sin_guardar"])
        self.assertIn("aula", V.cargar_config()["perfiles"])

    def test_auto_detecta_los_dos_conos(self):
        e = self.calibrar()
        self.assertLessEqual(self.cam.exp, 40)              # bajo la exposicion: el naranja ya no se quema
        self.assertEqual(e["conos"], 2)
        self.assertTrue(e["puerta"])

    def test_cambiar_camara_queda_sin_guardar_y_descartar_vuelve(self):
        self.s.nuevo("afuera")
        self.calibrar()
        self.s.guardar()
        exp = self.cam.exp
        e = self.s.control("exposure_time_absolute", 400)
        self.assertTrue(e["sin_guardar"])
        e = self.s.descartar()
        self.assertFalse(e["sin_guardar"])
        self.assertEqual(self.cam.exp, exp)                  # la camara tambien vuelve

    def test_eliminar_perfil(self):
        for n in ("aula", "afuera"):
            self.s.nuevo(n)
            self.s.guardar()
        e = self.s.eliminar("afuera")
        self.assertNotIn("afuera", e["perfiles"])
        self.assertNotIn("afuera", V.cargar_config()["perfiles"])
        self.assertIn(e["perfil"], V.cargar_config()["perfiles"])

    def test_mensaje_caduca(self):
        self.s.mensaje = "hola"
        self.assertEqual(self.s.mensaje, "hola")
        self.s._t_msg -= 60
        self.assertEqual(self.s.mensaje, "")


if __name__ == "__main__":
    unittest.main()
