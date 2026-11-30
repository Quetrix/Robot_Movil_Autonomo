"""Ajuste y seguimiento del recorrido manual, sin robot: python3 -m unittest pruebas.test_recorrido_manual"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

import recorrido_manual as R


def pasada(nombre, desplaz=0.0, escala=1.0, n=900):
    """Recta de 3 m y cuarto de circulo de radio 1 m a la izquierda, con un corrimiento lateral."""
    s = np.linspace(0, (3 + math.pi / 2) * escala, n)
    x = np.where(s < 3 * escala, s / escala, 3 + np.sin((s / escala - 3)))
    y = np.where(s < 3 * escala, 0.0, 1 - np.cos((s / escala - 3))) + desplaz
    th = np.where(s < 3 * escala, 0.0, s / escala - 3)
    return {"nombre": nombre, "s": s, "x": x, "y": y, "th": th, "v": np.full(n, 0.3), "longitud": float(s[-1])}


class Ajuste(unittest.TestCase):
    def test_promedio_y_descarte(self):
        ps = [pasada("a", 0.01), pasada("b", -0.01), pasada("c", 0.0, 1.01), pasada("d", 0.30)]
        rec, info, descartes = R.combinar(ps)
        self.assertEqual([d[0] for d in descartes], ["d"])
        self.assertAlmostEqual(rec["x"][-1], 4.0, delta=0.03)
        self.assertAlmostEqual(rec["y"][-1], 1.0, delta=0.03)
        self.assertAlmostEqual(rec["th"][-1], math.pi / 2, delta=0.05)

    def test_seguidor_llega(self):
        rec, _, _ = R.combinar([pasada("a")])
        seg = R.Seguidor(rec, vel=0.2)
        x = y = th = 0.0
        for _ in range(2000):
            vx, vy, wz = seg.paso((x, y, th))
            if seg.terminado:
                break
            c, s = math.cos(th), math.sin(th)
            x, y, th = x + (c * vx - s * vy) * 0.05, y + (s * vx + c * vy) * 0.05, th + wz * 0.05
        self.assertTrue(seg.terminado)
        self.assertLess(math.hypot(x - 4.0, y - 1.0), 0.05)


class Mando(unittest.TestCase):
    class LocoFalso:
        armado = True

        def enviar(self, *a):
            self.ultimo = a

        def parar(self):
            pass

    def test_mezcla_mecanum(self):
        m = R.Mando(self.LocoFalso())
        m.potencia = 200
        m.tecla("w")
        self.assertEqual(m.pwm_ruedas(), [200, 200, 200, 200])
        m.tecla("w")                                   # la misma tecla apaga
        m.tecla("a")                                   # izquierda: FL y RR atras
        self.assertEqual(m.pwm_ruedas(), [-200, 200, 200, -200])
        m.tecla(" ")
        m.tecla("q")                                   # giro antihorario: lado derecho adelante
        self.assertEqual(m.pwm_ruedas(), [-200, 200, -200, 200])
        m.tecla("w")                                   # curva: ninguna rueda pasa de la potencia
        self.assertEqual(max(abs(p) for p in m.pwm_ruedas()), 200)
        m.tecla("5")
        self.assertEqual(m.potencia, R.POTENCIAS[4])


if __name__ == "__main__":
    unittest.main()
