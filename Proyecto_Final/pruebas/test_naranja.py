"""Metodo de color "naranja" (1 dic): canal R - max(G,B) + forma de triangulo, y su calibracion en el
visor. python3 -m unittest pruebas.test_naranja   (desde Proyecto_Final)."""
import itertools
import math
import json
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import vision as V
import ver_camara as VC

NARANJA = (20, 90, 240)           # BGR de un cono al sol
NARANJA_SOMBRA = (12, 35, 85)     # el mismo cono en sombra: canal 50, bajo el umbral que deja el cono al sol
PISO = (110, 130, 140)            # concreto: R apenas mayor que G


def cono(img, cx, base_y, alto, ancho, color, reflejo=False):
    """Cono: trapecio con punta angosta; con reflejo, su imagen invertida y tenue debajo."""
    pts = np.array([[cx - 4, base_y - alto], [cx + 4, base_y - alto], [cx + ancho // 2, base_y], [cx - ancho // 2, base_y]])
    cv2.fillPoly(img, [pts], color)
    if reflejo:
        ref = np.array([[cx - ancho // 2, base_y], [cx + ancho // 2, base_y], [cx + 3, base_y + int(0.6 * alto)], [cx - 3, base_y + int(0.6 * alto)]])
        cv2.fillPoly(img, [ref], tuple(int(0.75 * c) for c in color))


def escena(*conos, fondo=PISO):
    img = np.full((480, 640, 3), fondo, np.uint8)
    for c in conos:
        cono(img, *c)
    return img


def cfg_naranja(umbral=60):
    cfg = dict(V.CONFIG_DEFECTO)
    cfg.update({"metodo": "naranja", "umbral_naranja": umbral})
    return cfg


class TestCanal(unittest.TestCase):
    def test_canal_alto_en_el_cono_con_sol_y_sombra_bajo_en_el_piso(self):
        img = escena((200, 330, 120, 70, NARANJA), (450, 330, 120, 70, NARANJA_SOMBRA))
        ch = V.canal_naranja(img)
        self.assertGreater(ch[300, 200], 100)
        self.assertGreater(ch[300, 450], 40)        # en sombra sigue claramente sobre el piso
        self.assertLess(ch[50, 50], 20)             # piso

    def test_umbral_de_muestras(self):
        self.assertEqual(V.umbral_de_muestras([200]), 80)
        self.assertEqual(V.umbral_de_muestras([50]), V.UMBRAL_NARANJA_MIN)
        self.assertEqual(V.umbral_de_muestras([]), V.UMBRAL_NARANJA_DEFECTO)

    def test_la_mascara_depende_del_metodo(self):
        img = escena((200, 330, 120, 70, NARANJA))
        cfg = cfg_naranja()
        self.assertGreater(cv2.countNonZero(V.mascara_naranja(img, cfg)), 2000)
        cfg["umbral_naranja"] = 250                 # nada llega a 250
        self.assertEqual(cv2.countNonZero(V.mascara_naranja(img, cfg)), 0)
        cfg["metodo"] = "hsv"                       # el HSV no mira el umbral
        self.assertGreater(cv2.countNonZero(V.mascara_naranja(img, cfg)), 2000)


class TestForma(unittest.TestCase):
    def test_conos_sueltos_con_sol_y_sombra(self):
        img = escena((200, 330, 120, 70, NARANJA), (450, 330, 120, 70, NARANJA_SOMBRA))
        conos, _ = V.detectar_conos(img, cfg_naranja(50))
        self.assertEqual(len(conos), 2)
        self.assertTrue(all(c["triangulo"] >= V.TRIANGULARIDAD_MIN for c in conos))

    def test_reflejo_cortado(self):
        img = escena((320, 300, 120, 70, NARANJA, True))
        conos, _ = V.detectar_conos(img, cfg_naranja())
        self.assertEqual(len(conos), 1)
        self.assertLessEqual(conos[0]["y"] + conos[0]["h"], 305)   # termina en la base, no en el reflejo

    def test_logo_rojo_entero_no_es_cono(self):
        img = escena((450, 330, 120, 70, NARANJA))
        cv2.rectangle(img, (60, 150), (160, 260), (20, 30, 230), -1)           # un cartel rojo
        cv2.circle(img, (260, 180), 40, (20, 30, 230), -1)                     # un logo redondo
        conos, _ = V.detectar_conos(img, cfg_naranja())
        self.assertEqual(len(conos), 1)
        self.assertGreater(conos[0]["x"], 380)

    def test_triangulo_con_la_punta_abajo_no_es_cono(self):
        img = escena()
        cv2.fillPoly(img, [np.array([[300, 200], [380, 200], [340, 330]])], NARANJA)
        conos, _ = V.detectar_conos(img, cfg_naranja())
        self.assertEqual(conos, [])

    def test_mancha_corta_pegada_arriba_no_es_cono(self):
        img = escena()
        cv2.rectangle(img, (300, 0), (330, 40), (20, 30, 230), -1)             # letras rojas cortadas arriba
        conos, _ = V.detectar_conos(img, cfg_naranja())
        self.assertEqual(conos, [])

    def test_cono_muy_cerca_cortado_arriba_si_es_cono(self):
        img = escena()
        cv2.fillPoly(img, [np.array([[290, 0], [350, 0], [420, 420], [220, 420]])], NARANJA)
        conos, _ = V.detectar_conos(img, cfg_naranja())
        self.assertEqual(len(conos), 1)
        self.assertTrue(conos[0]["cortado"])

    def test_medio_cono_por_brillo_es_cono_y_su_eje_es_el_lado_vertical(self):
        """El brillo se come una mitad: queda un triangulo rectangulo (eje a la izquierda o derecha)."""
        izq = escena()
        cv2.fillPoly(izq, [np.array([[200, 210], [201, 210], [201, 330], [236, 330]])], NARANJA)   # eje a la izquierda
        der = escena()
        cv2.fillPoly(der, [np.array([[486, 210], [487, 210], [487, 330], [452, 330]])], NARANJA)   # eje a la derecha
        for img, eje in ((izq, "izq"), (der, "der")):
            conos, _ = V.detectar_conos(img, cfg_naranja())
            self.assertEqual(len(conos), 1, eje)
            self.assertEqual(conos[0]["mitad"], eje)
            V.ubicar_conos(conos, V.ModeloCamara(640, 480, 62.0), 0.25)
            c = conos[0]
            u = c["x"] if eje == "izq" else c["x"] + c["w"]
            self.assertIn("dist", c)
            self.assertAlmostEqual(math.atan2(c["yr"] - V.ModeloCamara(640, 480, 62.0).y0, c["xr"] - V.ModeloCamara(640, 480, 62.0).x0),
                                   V.ModeloCamara(640, 480, 62.0).rumbo(u, c["y"] + c["h"] / 2), delta=0.02)

    def test_franja_de_brillo_vertical_no_parte_un_cono_en_dos(self):
        """Dos mitades espejo separadas por una franja de brillo son UN cono (con la franja angosta o ancha)."""
        for franja in (0, 3, 8):
            img = escena((320, 330, 120, 70, NARANJA))
            cv2.rectangle(img, (320 - franja // 2, 200), (320 + franja - franja // 2, 331), PISO, -1)
            conos, _ = V.detectar_conos(img, cfg_naranja())
            self.assertEqual(len(conos), 1, "franja %d" % franja)
            self.assertIsNone(conos[0]["mitad"])
            self.assertGreaterEqual(conos[0]["w"], 60)

    def test_cono_entero_no_se_marca_como_mitad(self):
        conos, _ = V.detectar_conos(escena((320, 330, 120, 70, NARANJA)), cfg_naranja())
        self.assertEqual(len(conos), 1)
        self.assertIsNone(conos[0]["mitad"])

    def test_rectangulo_y_triangulo_con_la_punta_abajo_no_son_medio_cono(self):
        img = escena()
        cv2.rectangle(img, (100, 200), (130, 330), NARANJA, -1)                # poste alto: lado vertical pero no se abre
        cv2.fillPoly(img, [np.array([[400, 200], [440, 200], [400, 330]])], NARANJA)   # punta abajo
        conos, _ = V.detectar_conos(img, cfg_naranja())
        self.assertEqual(conos, [])

    def test_hsv_igual_que_antes(self):
        """Con metodo HSV la deteccion no cambia (sin prueba de triangulo ni filtros nuevos)."""
        img = escena((450, 330, 120, 70, NARANJA))
        cv2.rectangle(img, (300, 0), (330, 40), NARANJA, -1)
        cfg = dict(V.CONFIG_DEFECTO)
        conos, _ = V.detectar_conos(img, cfg)
        self.assertTrue(all(c["triangulo"] == 0 for c in conos))


class TestPerfiles(unittest.TestCase):
    def setUp(self):
        self._ruta = V.RUTA_CONFIG
        V.RUTA_CONFIG = Path(tempfile.mkdtemp()) / "c.json"

    def tearDown(self):
        V.RUTA_CONFIG = self._ruta

    def test_perfil_viejo_sigue_en_hsv_y_no_hereda_el_metodo(self):
        V.RUTA_CONFIG.write_text(json.dumps({"perfil": "viejo", "perfiles": {
            "viejo": {"hsv_min": [170, 100, 100], "hsv_max": [15, 255, 255]},
            "nuevo": {"hsv_min": [0, 0, 0], "hsv_max": [0, 0, 0], "metodo": "naranja", "umbral_naranja": 77}}}))
        cfg = V.cargar_config()
        self.assertEqual(cfg["metodo"], "hsv")
        self.assertTrue(V.usar_perfil(cfg, "nuevo"))
        self.assertEqual((cfg["metodo"], cfg["umbral_naranja"]), ("naranja", 77))
        self.assertTrue(V.usar_perfil(cfg, "viejo"))
        self.assertEqual(cfg["metodo"], "hsv")      # no se queda con el del perfil anterior

    def test_guardar_y_cargar(self):
        cfg = V.cargar_config()
        cfg.update({"metodo": "naranja", "umbral_naranja": 66})
        V.guardar_config(cfg, "afuera")
        cfg2 = V.cargar_config()
        self.assertEqual(cfg2["perfiles"]["afuera"]["metodo"], "naranja")
        self.assertEqual(cfg2["perfiles"]["afuera"]["umbral_naranja"], 66)


class CamaraFalsa:
    def __init__(self, img):
        self.cfg = V.cargar_config()
        self.indice, self.fps, self.ultimo_cuadro = 0, 10, img
        self._t = itertools.count(1)

    @property
    def resultado(self):
        conos, _ = V.detectar_conos(self.ultimo_cuadro, self.cfg)
        V.ubicar_conos(conos, V.ModeloCamara(640, 480, 60), self.cfg["alto_cono_m"])
        return {"t": next(self._t), "conos": conos, "puerta": V.buscar_puerta(conos), "aruco": None}


class TestVisor(unittest.TestCase):
    def setUp(self):
        self._ruta = V.RUTA_CONFIG
        V.RUTA_CONFIG = Path(tempfile.mkdtemp()) / "c.json"
        # dos conos de una puerta: el izquierdo al sol, el derecho en sombra
        self.cam = CamaraFalsa(escena((240, 330, 120, 70, NARANJA), (400, 330, 120, 70, NARANJA_SOMBRA)))
        self.s = VC.Servidor(self.cam)

    def tearDown(self):
        V.RUTA_CONFIG = self._ruta

    def caja(self, cx):
        return self.s.caja((cx - 30) / 640, 230 / 480, (cx + 30) / 640, 330 / 480)

    def test_empezar_de_cero_pasa_a_naranja_sin_detectar_nada(self):
        e = self.s.cero()
        self.assertEqual(e["metodo"], "naranja")
        self.assertEqual(e["conos"], 0)

    def test_el_umbral_deja_pasar_el_cono_mas_debil(self):
        self.s.cero()
        e = self.caja(240)
        u_sol = e["umbral_naranja"]
        self.assertEqual(e["conos"], 1)              # el de sombra todavia no
        e = self.caja(400)
        self.assertLess(e["umbral_naranja"], u_sol)
        self.assertEqual(e["conos"], 2)
        self.assertEqual(e["medianas"], 2)

    def test_deshacer_vuelve_al_umbral_anterior(self):
        self.s.cero()
        u1 = self.caja(240)["umbral_naranja"]
        self.caja(400)
        self.assertEqual(self.s.deshacer()["umbral_naranja"], u1)

    def test_guardar_deja_metodo_y_umbral_en_el_perfil(self):
        self.s.nuevo("afuera")
        self.s.cero()
        self.caja(240)
        e = self.caja(400)
        self.assertTrue(e["sin_guardar"])
        e = self.s.guardar()
        self.assertFalse(e["sin_guardar"])
        p = V.cargar_config()["perfiles"]["afuera"]
        self.assertEqual((p["metodo"], p["umbral_naranja"]), ("naranja", e["umbral_naranja"]))

    def test_umbral_a_mano_y_cambio_de_metodo_quedan_sin_guardar(self):
        self.s.nuevo("aula")
        self.s.guardar()
        self.assertTrue(self.s.umbral(90)["sin_guardar"])
        self.s.guardar()
        self.assertTrue(self.s.metodo("hsv")["sin_guardar"])
        self.assertEqual(self.s.descartar()["metodo"], "naranja")

    def test_vistas(self):
        self.s.cero()
        self.caja(240)
        for modo in ("video", "mascara", "canal", "foto"):
            self.assertTrue(self.s.imagen(modo).startswith(b"\xff\xd8"), modo)


if __name__ == "__main__":
    unittest.main()
