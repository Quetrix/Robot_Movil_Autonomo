"""Calibracion de odometria por piso (robot_total.py calibrar) sin robot:
python3 -m unittest pruebas.test_calibracion_odometria   (desde Proyecto_Final)."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import calibracion_odometria as CO
import config
import odometria as O


class RobotFalso:
    """Movedor con un radio y L VERDADEROS (los del piso) distintos de los de la odometria.
    Sigue de largo 2 cm y 10 grados despues de mandar parar, como el robot."""

    def __init__(self, odom, radio=0.0290, l_der=0.160, l_izq=0.145, sigue_m=0.02, sigue_g=10.0, lateral_cm_m=1.5):
        self.odom = odom
        self.radio, self.l_der, self.l_izq = radio, l_der, l_izq
        self.sigue_m, self.sigue_rad = sigue_m, math.radians(sigue_g)
        self.lateral_cm_m = lateral_cm_m
        self.ultimo = None          # lo que hizo de verdad: ("giro", rad)
        self.ultima_recta = None    # ("recto", m, lateral)
        self.v, self.w = 0.25, 2.0

    def recto(self, d, anticipo=0.0):
        k = self.odom.radio / self.radio                  # odo = real * k
        tope_odo = d - anticipo
        real = tope_odo / k + self.sigue_m
        self.ultima_recta = self.ultimo = ("recto", real, self.lateral_cm_m * real / 100)
        return {"odo": real * k, "lateral": 0.0, "dth": 0.0, "tope": tope_odo}

    def girar(self, ang, anticipo=0.0):
        l_ver = self.l_izq if ang > 0 else self.l_der
        l_odo = self.odom.l_izq if ang > 0 else self.odom.l_der
        k = (self.odom.radio / l_odo) / (self.radio / l_ver)  # odo = real * k
        tope = abs(ang) - anticipo
        real = tope / k + self.sigue_rad
        self.ultimo = ("giro", math.copysign(real, ang))
        return {"odo": math.copysign(real * k, ang), "tope": math.copysign(tope, ang)}


class Respuestas:
    """Contesta como alguien con cinta metrica que mide bien, con un error de lectura opcional."""

    def __init__(self, robot, extra=None):
        self.robot, self.extra, self.vistas = robot, list(extra or []), []
        self.acum = 0.0             # rumbo real acumulado en la validacion

    def __call__(self, texto):
        self.vistas.append(texto)
        for clave, resp in list(self.extra):
            if clave in texto:
                self.extra.remove((clave, resp))
                return resp
        u = self.robot.ultimo
        if "empezar" in texto:
            self.acum = 0.0
        if "Distancia REAL" in texto:
            return "%.2f" % (100 * self.robot.ultima_recta[1])
        if "Desvio lateral" in texto:
            return "%.2f" % (100 * self.robot.ultima_recta[2])
        if "respecto de 90" in texto:
            return "%.3f" % (math.degrees(abs(u[1])) - 90)
        if "Rumbo final" in texto:
            return "0"              # recto + derecha + izquierda bien calibrados
        if "(s/N)" in texto:
            return "s"
        if "3 validaciones" in texto:
            return "q"              # una prueba que llega aqui sin pedirlo no debe colgarse
        return ""


def preparar(**kw):
    odom = O.Odometria()
    robot = RobotFalso(odom, **kw)
    return odom, robot


class TestLectura(unittest.TestCase):
    def test_distancias(self):
        self.assertAlmostEqual(CO.parsear_distancia("198.5"), 1.985)
        self.assertAlmostEqual(CO.parsear_distancia("198,5 cm"), 1.985)
        self.assertAlmostEqual(CO.parsear_distancia("2.01m"), 2.01)
        self.assertIsNone(CO.parsear_distancia("dos metros"))

    def test_error_de_giro(self):
        self.assertAlmostEqual(CO.parsear_error_giro("3"), 3.0)
        self.assertAlmostEqual(CO.parsear_error_giro("-2.5g"), -2.5)
        self.assertAlmostEqual(CO.parsear_error_giro("5cm"), math.degrees(math.atan2(5, 50)))
        self.assertAlmostEqual(CO.parsear_error_giro("-5cm@100"), math.degrees(math.atan2(-5, 100)))
        self.assertIsNone(CO.parsear_error_giro("mucho"))


class TestAjustes(unittest.TestCase):
    def test_radio_por_el_origen(self):
        m = [{"u": 2.0 / 0.03, "real": 2.0 * 0.029 / 0.03, "objetivo": 2.0}]
        radio, b = CO.ajustar_radio(m)
        self.assertAlmostEqual(radio, 0.029, places=5)
        self.assertIsNone(b)

    def test_error_fijo_con_dos_distancias(self):
        m = [{"u": d / 0.03, "real": d * 0.029 / 0.03 - 0.03, "objetivo": d} for d in (1.0, 2.0)]
        _, b = CO.ajustar_radio(m)
        self.assertAlmostEqual(b, -0.03, places=4)

    def test_l(self):
        q = math.pi / 2 * 0.15 / 0.03              # giro de ruedas que con L=0.15 da 90 en la odometria
        real = 0.03 / 0.16 * q                      # con L verdadero 0.16
        self.assertAlmostEqual(CO.ajustar_l([{"q": q, "real": real}], 0.03), 0.16, places=5)


class TestOdometriaPorSentido(unittest.TestCase):
    def test_l_distinto_para_cada_lado(self):
        n = config.CPR[0]

        def girar(signo):
            o = O.Odometria(radio=0.03, l_geom=0.15)
            o.l_izq, o.l_der = 0.15, 0.30
            o.actualizar([0, 0, 0, 0], 0.0)
            o.actualizar([-signo * n / 4, signo * n / 4, -signo * n / 4, signo * n / 4], 0.1)  # mismo giro de ruedas
            return o.pose_odom()[2]
        izq, der = girar(+1), girar(-1)
        self.assertGreater(izq, 0)
        self.assertLess(der, 0)
        self.assertAlmostEqual(izq / -der, 2.0, places=6)              # L derecha doble = la mitad de giro


class TestMaquina(unittest.TestCase):
    def setUp(self):
        self.ruta = Path(tempfile.mkdtemp()) / "cal.json"

    def correr(self, odom, robot, extra=None, **kw):
        io = Respuestas(robot, extra)
        salida = []
        cal = CO.CalibracionOdometria(odom, robot, salida.append, io, ruta=self.ruta, **kw)
        ok = cal.correr()
        return cal, ok, io, salida

    def test_recorre_el_diagrama_y_encuentra_los_valores_del_piso(self):
        odom, robot = preparar()
        cal, ok, _, _ = self.correr(odom, robot)
        self.assertTrue(ok)
        self.assertEqual(cal.historial[:4], ["INICIO", "PREPARAR", "AVANCE", "AJUSTAR_AVANCE"])
        self.assertEqual(cal.historial[-2:], ["GUARDAR", "FIN"])
        for e in ("GIRO_DER", "AJUSTAR_GIRO_DER", "GIRO_IZQ", "AJUSTAR_GIRO_IZQ", "VALIDACION"):
            self.assertIn(e, cal.historial)
        self.assertAlmostEqual(odom.radio, robot.radio, delta=0.0002)
        self.assertAlmostEqual(odom.l_der, robot.l_der, delta=0.002)
        self.assertAlmostEqual(odom.l_izq, robot.l_izq, delta=0.002)
        self.assertTrue(cal.validacion["ok"])

    def test_guarda_por_piso_y_la_odometria_lo_usa(self):
        odom, robot = preparar()
        self.correr(odom, robot, piso="afuera")
        datos = json.loads(self.ruta.read_text())
        self.assertEqual(datos["activo"], "afuera")
        p = datos["pisos"]["afuera"]
        self.assertAlmostEqual(p["sobrepaso_avance_m"], 0.02, places=3)
        self.assertAlmostEqual(p["sobrepaso_giro_grados"], 10.0, delta=0.5)
        self.assertAlmostEqual(p["desvio_lateral_cm_por_m"], 1.5, places=1)
        nueva = O.Odometria()
        self.assertTrue(O.aplicar_calibracion(nueva, "afuera", self.ruta))
        self.assertAlmostEqual(nueva.radio, robot.radio, delta=0.0002)
        self.assertFalse(O.aplicar_calibracion(O.Odometria(), "aula", self.ruta))

    def test_otro_piso_no_borra_el_primero(self):
        odom, robot = preparar()
        self.correr(odom, robot, piso="afuera")
        odom2, robot2 = preparar(radio=0.031)
        self.correr(odom2, robot2, piso="aula")
        pisos = json.loads(self.ruta.read_text())["pisos"]
        self.assertEqual(set(pisos), {"afuera", "aula"})
        self.assertNotAlmostEqual(pisos["afuera"]["radio"], pisos["aula"]["radio"], places=4)

    def test_ya_calibrado_no_ajusta(self):
        odom, robot = preparar(radio=config.RADIO_RUEDA, l_der=config.L_GEOM, l_izq=config.L_GEOM)
        cal, ok, _, _ = self.correr(odom, robot, con_un_metro=False)
        self.assertTrue(ok)
        self.assertEqual(cal.historial, ["INICIO", "PREPARAR", "AVANCE", "GIRO_DER", "GIRO_IZQ", "VALIDACION", "GUARDAR", "FIN"])

    def test_la_segunda_vez_carga_lo_guardado(self):
        odom, robot = preparar()
        self.correr(odom, robot)
        odom2 = O.Odometria()
        robot2 = RobotFalso(odom2)
        cal, ok, _, salida = self.correr(odom2, robot2, con_un_metro=False)
        self.assertTrue(ok)
        self.assertNotIn("AJUSTAR_AVANCE", cal.historial)
        self.assertTrue(any("cargo la calibracion" in t for t in salida))

    def test_aceptar_sin_ajustar(self):
        odom, robot = preparar()
        cal, ok, _, _ = self.correr(odom, robot, extra=[("aplicar y repetir 2 m", "a")], con_un_metro=False)
        self.assertTrue(ok)
        self.assertEqual(cal.historial.count("AVANCE"), 1)

    def test_medicion_rara_se_confirma_y_se_repite(self):
        odom, robot = preparar(radio=config.RADIO_RUEDA)
        cal, ok, io, _ = self.correr(odom, robot, extra=[("Distancia REAL", "19.8"), ("OJO", "r")], con_un_metro=False)
        self.assertTrue(ok)
        self.assertEqual(len(cal.m_avance), 1)                  # la de 19.8 cm no quedo
        self.assertAlmostEqual(odom.radio, config.RADIO_RUEDA, places=4)

    def test_solo_giros(self):
        odom, robot = preparar(radio=config.RADIO_RUEDA)
        cal, ok, _, _ = self.correr(odom, robot, solo="giros")
        self.assertTrue(ok)
        self.assertNotIn("AVANCE", cal.historial)
        self.assertEqual(cal.historial[2], "GIRO_DER")

    def test_salir_no_guarda(self):
        odom, robot = preparar()
        cal, ok, _, _ = self.correr(odom, robot, extra=[("GIRO 90 a la DERECHA", "q")])
        self.assertFalse(ok)
        self.assertFalse(self.ruta.exists())

    def test_validacion_que_no_cuadra_ofrece_recalibrar(self):
        odom, robot = preparar(radio=config.RADIO_RUEDA, l_der=config.L_GEOM, l_izq=config.L_GEOM)
        cal, ok, _, _ = self.correr(odom, robot, con_un_metro=False,
                                    extra=[("Rumbo final", "8"), ("repetir la validacion", "g")])
        self.assertTrue(ok)
        self.assertFalse(cal.validacion["ok"])
        self.assertEqual(cal.historial[-2:], ["GUARDAR", "FIN"])

    def test_tres_validaciones_malas_ya_no_repite_con_enter(self):
        odom, robot = preparar(radio=config.RADIO_RUEDA, l_der=config.L_GEOM, l_izq=config.L_GEOM)
        malas = [("Rumbo final", "8")] * 3 + [("3 validaciones", "q")]
        cal, ok, io, _ = self.correr(odom, robot, con_un_metro=False, extra=malas)
        self.assertFalse(ok)
        self.assertEqual(cal.historial.count("VALIDACION"), 3)


class TestMovedor(unittest.TestCase):
    """MovedorRobot con el simulador (tiempo real, unos segundos)."""

    def test_recto_y_giro_en_el_simulador(self):
        import time
        import sim
        from enlaces import Locomocion
        from registro import Registro
        reg = Registro(activo=False)
        mundo = sim.Mundo(reg, error_escala=0.0, deriva_dps=0.0)
        odom = O.Odometria()
        loco = Locomocion(None, reg, odom, puerto=mundo.puerto_loco).iniciar()
        mundo.iniciar(armar_en_s=0.1)
        time.sleep(0.3)
        mov = CO.MovedorRobot(loco, odom)
        r = mov.recto(0.5)
        self.assertGreaterEqual(r["odo"], 0.5)
        self.assertLess(r["odo"], 0.6)
        g = mov.girar(-math.pi / 2)
        self.assertLess(g["odo"], -math.pi / 2 + 0.01)       # derecha = negativo
        self.assertGreater(g["odo"], -math.pi / 2 - math.radians(25))
        loco.parar()


if __name__ == "__main__":
    unittest.main()
