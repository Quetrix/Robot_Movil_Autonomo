"""Pruebas sin robot de la calibracion de sensores: python3 -m unittest pruebas.test_calibracion
(desde Proyecto_Final)."""
import json
import os
import random
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import calibracion as CAL
import calibrar_sensores as CS
from enlaces import Percepcion


class PercFalsa:
    """Imita al ESP32 de percepcion: TF y Sharp con errores conocidos que la calibracion debe corregir."""
    TF_K, TF_B = 1.02, 6.0                 # real = TF_K * medido + TF_B
    SH = {"izq": (230000.0, 120.0), "der": (210000.0, 90.0)}   # mV = A / real + B

    def __init__(self):
        self.real, self.angulo = 500.0, 0.0
        self.ultimo_t = self.ultimo_s = None
        self.fijados = []
        self._vivo = True
        self._rng = random.Random(1)
        threading.Thread(target=self._correr, daemon=True).start()

    def fijar(self, a):
        self.angulo = a
        self.fijados.append(a)

    def _correr(self):
        seq = 0
        while self._vivo:
            seq += 1
            medido = (self.real - self.TF_B) / self.TF_K + self._rng.uniform(-2, 2)
            self.ultimo_t = [seq, seq * 10, int(self.angulo * 100), int(medido), 900, 0]
            if seq % 4 == 0:
                mv = [self.SH[k][0] / self.real + self.SH[k][1] + self._rng.uniform(-4, 4) for k in ("izq", "der")]
                self.ultimo_s = [seq // 4, seq * 10, int(self.real * 1.15), int(self.real * 1.15), int(mv[0]), int(mv[1]), 0]
            time.sleep(0.005)


class Parseo(unittest.TestCase):
    def test_unidades(self):
        self.assertEqual(CS.parsear_distancia("450"), 450)
        self.assertEqual(CS.parsear_distancia("45cm"), 450)
        self.assertEqual(CS.parsear_distancia("0,45m"), 450)

    def test_perpendicular(self):
        self.assertAlmostEqual(CS.parsear_distancia("50cmp", 60), 1000, places=3)

    def test_errores(self):
        for malo in ("abc", "45", "-5mm", "12000"):
            with self.assertRaises(ValueError):
                CS.parsear_distancia(malo)


class Ajustes(unittest.TestCase):
    def test_tf(self):
        med = [210, 400, 700, 1000, 1500, 2000]
        r = CAL.ajustar_tf(med, [1.02 * m + 6 for m in med])
        self.assertAlmostEqual(r["k"], 1.02, places=6)
        self.assertAlmostEqual(r["b"], 6.0, places=4)
        self.assertLess(r["rms_despues"], 1e-6)
        with self.assertRaises(ValueError):
            CAL.ajustar_tf([500, 505], [500, 505])

    def test_sharp_con_ruido(self):
        rng = random.Random(3)
        reales = [100, 150, 200, 300, 400, 500, 600, 800]
        mvs = [230000 / d + 120 + rng.uniform(-6, 6) for d in reales]
        r = CAL.ajustar_sharp(mvs, reales)
        self.assertAlmostEqual(r["a"], 230000, delta=8000)
        self.assertLess(r["rms_despues"], 12)
        with self.assertRaises(ValueError):
            CAL.ajustar_sharp(mvs[:2], reales[:2])


class SesionCompleta(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self._ruta = CAL.RUTA
        CAL.RUTA = os.path.join(self.tmp, "calibracion.json")
        CAL.recargar()

    def tearDown(self):
        CAL.RUTA = self._ruta
        CAL.recargar()

    def test_flujo_i_d_t_m_g(self):
        perc = PercFalsa()
        out = []
        ses = CS.Sesion(perc, self.tmp, seg=0.25, entrada=lambda _: "", salida=out.append)
        for lado in ("i", "d"):
            ses.procesar(lado)
            for d in (100, 150, 200, 300, 400, 500, 600, 800):
                perc.real = d
                time.sleep(0.05)
                ses.procesar("m %dmm" % d)
        ses.procesar("t 45")
        for d in (250, 500, 1000, 1500):
            perc.real = d
            time.sleep(0.05)
            ses.procesar("m %d" % d)
        ses.procesar("t -90")                       # se limita a -60
        self.assertEqual(ses.angulo, -60)
        self.assertEqual(perc.fijados[-1], -60)
        perc.real = 700
        time.sleep(0.05)
        ses.procesar("m 70cm")
        self.assertEqual(len(ses.muestras), 8 + 8 + 4 + 1)
        ses.procesar("g")
        with open(CAL.RUTA) as f:
            guardado = json.load(f)
        self.assertAlmostEqual(guardado["tf"]["k"], 1.02, delta=0.01)
        self.assertAlmostEqual(guardado["tf"]["b"], 6.0, delta=6)
        self.assertAlmostEqual(guardado["sharp"]["izq"]["a"], 230000, delta=9000)
        self.assertAlmostEqual(guardado["sharp"]["der"]["b"], 90, delta=40)
        self.assertTrue(os.path.exists(os.path.join(self.tmp, "muestras_sensores.csv")))
        # y lo aplica el resto del programa:
        self.assertAlmostEqual(CAL.tf_mm(1000), 1026, delta=8)
        self.assertAlmostEqual(CAL.sharp_mm("izq", 400, 230000 / 400 + 120), 400, delta=15)
        self.assertEqual(CAL.sharp_mm("izq", 0, 300), 0)           # "nada a la vista" se respeta
        self.assertEqual(CAL.sharp_mm("izq", 100, 2800), 100)      # "demasiado cerca" tambien
        perc._vivo = False

    def test_percepcion_aplica_la_calibracion(self):
        CAL.guardar({"tf": {"k": 1.1, "b": 0.0}, "sharp": {"izq": {"a": 200000.0, "b": 100.0}}})

        class Falda:
            def __init__(self):
                self.tf, self.sh = [], []

            def agregar_tf(self, a, d, t):
                self.tf.append(d)

            def agregar_sharp(self, i, d, t):
                self.sh.append((i, d))

        f = Falda()
        p = Percepcion(None, None, f)
        p.trama("T", [1, 0, 0, 1000, 900, 0], 0.0)
        p.trama("S", [1, 0, 300, 300, 600, 600, 0], 0.0)
        self.assertAlmostEqual(f.tf[0], 1.1)                       # 1000 mm * 1.1 -> 1.1 m
        self.assertAlmostEqual(f.sh[0][0], 0.4)                    # 200000 / (600 - 100) = 400 mm
        self.assertAlmostEqual(f.sh[0][1], 0.3)                    # sin calibracion del lado derecho


class SinArchivo(unittest.TestCase):
    def test_identidad(self):
        ruta = CAL.RUTA
        CAL.RUTA = os.path.join(tempfile.mkdtemp(), "no_existe.json")
        CAL.recargar()
        try:
            self.assertEqual(CAL.tf_mm(777), 777)
            self.assertEqual(CAL.sharp_mm("der", 321, 700), 321)
        finally:
            CAL.RUTA = ruta
            CAL.recargar()


if __name__ == "__main__":
    unittest.main()
