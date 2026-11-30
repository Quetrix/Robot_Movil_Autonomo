"""Pruebas sin robot de la maquina de estados de buscar_conos.py:
python3 -m unittest pruebas.test_buscar_conos   (desde Proyecto_Final)."""
import math
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import buscar_conos as BC
import config


class LocoFalsa:
    def __init__(self):
        self.armado = True
        self.cmds = []

    def velocidad(self, vx, vy, wz):
        self.cmds.append((vx, vy, wz))

    def parar(self):
        self.cmds.append("X")


class PercFalsa:
    def __init__(self):
        self.ir_trasero = False

    def barrer(self, *a):
        pass

    def keepalive(self):
        pass


class VisionFalsa:
    def __init__(self):
        self.resultado = {"t": 0.0, "conos": [], "puerta": None, "aruco": None}

    def ver(self, *conos):
        """ver((x, y), ...) en marco robot."""
        self.resultado = {"t": self.resultado["t"] + 1,
                          "conos": [{"xr": x, "yr": y, "dist": math.hypot(x, y),
                                     "rumbo": math.atan2(y, x)} for x, y in conos],
                          "puerta": None, "aruco": None}


class OdomFalsa:
    def __init__(self):
        self.pose = (0.0, 0.0, 0.0)
        self.recorrido = 0.0

    def pose_odom(self):
        return self.pose

    def pose_mundo(self):
        return self.pose


class FaldaFalsa:
    def __init__(self):
        self.sharp_mm = [None, None]
        self._puntos = []            # (x, y) en marco robot
        self.libre = math.inf        # al frente
        self.libre_lados = math.inf  # a los lados

    def puntos(self, ahora=None):
        return [(x, y, "tf") for x, y in self._puntos]

    def pasillo(self, rumbo, ancho=0.26, ignorar=(), ahora=None):
        return self.libre if abs(rumbo) < 0.3 else self.libre_lados


class RegFalso:
    def evento(self, *a):
        pass


class Args:
    """Los mismos valores por defecto que la linea de comandos."""
    vel, d_lento, v_lenta, parar_a, v_min = 0.22, 0.30, 0.12, 0.22, 0.11
    w_busqueda, k_giro, v_lateral, v_retro, retro_m = 0.9, 1.6, 0.15, 0.15, 0.35
    alcance, d_cerca, d_otro, confirmar, perdido_s, d_ciego = 4.0, 0.10, 0.0, 3, 2.0, 0.55
    r_cono, d_evadir, d_libre, margen_giro, evadir_s, sin_avance_s = 0.22, 0.30, 0.50, 0.08, 10.0, 30.0
    uno = False
    repetir = False
    mirar_s = 1.0


def nuevo(**kw):
    a = Args()
    for k, v in kw.items():
        setattr(a, k, v)
    b = BC.Buscador(LocoFalsa(), PercFalsa(), VisionFalsa(), OdomFalsa(), FaldaFalsa(), RegFalso(), a)
    b.verboso = False
    b.paso()                       # arma y pasa a BUSCAR
    return b


def mirar(b, *conos, n=4):
    """n cuadros seguidos viendo los conos dados (marco robot). 3 confirman, el 4to ya actua."""
    for _ in range(n):
        b.vision.ver(*conos)
        b.paso()


def avanzar(b, n=1):
    for _ in range(n):
        b.paso()


class TestBusqueda(unittest.TestCase):
    def test_gira_sobre_si_mismo_si_no_ve_conos(self):
        b = nuevo()
        avanzar(b, 5)
        self.assertEqual(b.estado, "BUSCAR")
        vx, vy, wz = b.cmd
        self.assertEqual((vx, vy), (0.0, 0.0))
        self.assertGreater(wz, 0)                       # solo gira, no se mueve

    def test_confirma_el_cono_antes_de_perseguirlo(self):
        b = nuevo()
        b.vision.ver((1.5, 0.0))
        b.paso()
        self.assertEqual(b.estado, "BUSCAR")            # un solo cuadro no basta
        mirar(b, (1.5, 0.0), n=2)
        self.assertEqual(b.estado, "ACERCAR")

    def test_persigue_el_mas_cercano(self):
        b = nuevo()
        mirar(b, (2.5, 0.3), (1.0, -0.2), n=3)
        self.assertAlmostEqual(b.meta[0], 1.0, places=2)


class TestPerfilDeVelocidad(unittest.TestCase):
    def acercando_a(self, gap, **kw):
        """Deja el robot en ACERCAR con el cono a 'gap' del frente y devuelve el comando."""
        b = nuevo(**kw)
        mirar(b, (gap + config.ROBOT_LARGO_M / 2, 0.0))
        return b, b.cmd

    def test_lejos_va_a_velocidad_normal(self):
        b, (vx, _, _) = self.acercando_a(1.5)
        self.assertAlmostEqual(vx, b.a.vel, places=3)

    def test_a_30_cm_empieza_a_frenar(self):
        b, (vx, _, _) = self.acercando_a(0.299)
        self.assertLessEqual(vx, b.a.v_lenta)
        self.assertGreater(vx, 0.0)
        self.assertEqual(b.estado, "ACERCAR")

    def test_zona_lenta_mas_lenta_que_crucero(self):
        b, (v25, _, _) = self.acercando_a(0.25)
        self.assertLess(v25, b.a.vel)
        self.assertGreaterEqual(v25, b.a.v_min - 1e-9)   # pero nunca bajo el piso

    def test_ningun_comando_queda_bajo_el_piso(self):
        b = nuevo()
        for cmd in [(0.01, 0, 0), (0, 0.02, 0), (0, 0, 0.1), (0.03, 0, 0.2), (-0.02, 0, 0)]:
            vx, vy, wz = b.piso(cmd)
            rueda = abs(vx) + abs(vy) + config.L_GEOM * abs(wz)
            self.assertGreaterEqual(rueda, b.a.v_min - 1e-9)
            self.assertEqual([math.copysign(1, c) for c in cmd if c], [math.copysign(1, c) for c in (vx, vy, wz) if c])
        self.assertEqual(b.piso((0.0, 0.0, 0.0)), (0.0, 0.0, 0.0))   # parado sigue parado

    def test_a_22_cm_para_del_todo(self):
        b, (vx, vy, wz) = self.acercando_a(0.22, uno=True)
        self.assertEqual(b.estado, "LLEGUE")
        self.assertEqual((vx, vy, wz), (0.0, 0.0, 0.0))
        self.assertEqual(b.llegadas, 1)

    def test_desvio_pequeno_no_lo_frena(self):
        b = nuevo()
        mirar(b, (1.5, 1.5 * math.tan(math.radians(6))))  # 6 grados
        self.assertAlmostEqual(b.cmd[0], b.a.vel, places=3)

    def test_gira_hacia_el_cono_antes_de_avanzar(self):
        b = nuevo()
        mirar(b, (1.0, 1.0))                            # 45 grados a la izquierda
        vx, _, wz = b.cmd
        self.assertEqual(vx, 0.0)                       # fuera de +-25 grados no avanza
        self.assertGreater(wz, 0)


class TestGiroBloqueado(unittest.TestCase):
    def test_sharp_cerca_impide_girar_y_retrocede(self):
        b = nuevo()
        b.falda.sharp_mm = [150.0, None]                # algo a 15 cm del Sharp izquierdo
        b.paso()
        self.assertEqual(b.estado, "RETROCEDER")
        b.paso()
        self.assertLess(b.cmd[0], 0)                    # va hacia atras

    def test_punto_de_la_falda_tambien_impide_girar(self):
        b = nuevo()
        b.falda._puntos = [(0.18, 0.05)]
        b.paso()
        self.assertEqual(b.estado, "RETROCEDER")

    def test_despues_de_retroceder_vuelve_a_buscar(self):
        b = nuevo()
        b.falda.sharp_mm = [150.0, None]
        b.paso()
        b.falda.sharp_mm = [None, None]
        b.odom.pose = (-0.40, 0.0, 0.0)                 # ya retrocedio 40 cm
        b.paso()
        self.assertEqual(b.estado, "BUSCAR")

    def test_sin_salida_por_atras_queda_bloqueado(self):
        b = nuevo()
        b.falda.sharp_mm = [150.0, None]
        b.paso()
        b.perc.ir_trasero = True
        b.paso()
        self.assertEqual(b.estado, "BLOQUEADO")
        b.paso()
        self.assertEqual(b.cmd, (0.0, 0.0, 0.0))


class TestElegirOtroCono(unittest.TestCase):
    def test_tras_llegar_descarta_el_visitado_y_toma_uno_mas_lejano(self):
        b = nuevo()
        mirar(b, (0.32, 0.0))                           # llega al primero
        self.assertEqual(b.estado, "RETROCEDER")
        self.assertEqual(len(b.visitados), 1)
        b.odom.pose = (-0.40, 0.0, 0.0)
        b.paso()
        self.assertEqual(b.estado, "BUSCAR")
        mirar(b, (0.62, 0.0), (1.5, 0.4), n=3)          # el visitado (ahora a 0.6) y otro a 1.5
        self.assertEqual(b.estado, "ACERCAR")
        x, y = b.meta
        self.assertAlmostEqual(math.hypot(x - b.odom.pose[0], y - b.odom.pose[1]), math.hypot(1.5, 0.4), places=2)

    def test_no_vuelve_a_contar_el_mismo_cono_como_llegada(self):
        b = nuevo()
        mirar(b, (0.32, 0.0))
        b.odom.pose = (-0.40, 0.0, 0.0)
        b.paso()
        mirar(b, (0.72, 0.0), n=6)                      # el mismo cono visto de nuevo
        self.assertEqual(b.llegadas, 1)
        self.assertEqual(b.estado, "BUSCAR")


def llegar_y_retroceder(b, cono=(0.32, 0.0)):
    """Llega al cono dado, retrocede (pose 40 cm atras) y queda en BUSCAR."""
    mirar(b, cono)
    b.odom.pose = (b.odom.pose[0] - 0.40, b.odom.pose[1], b.odom.pose[2])
    b.paso()


def dar_vuelta(b):
    """Simula una vuelta completa girando la pose a pasos de 20 grados (sin ver conos)."""
    x, y, _ = b.odom.pose
    for k in range(20):
        b.odom.pose = (x, y, math.radians(20 * (k + 1)))
        b.vision.ver()
        b.paso()


class TestCicloDeConos(unittest.TestCase):
    def test_por_defecto_al_llegar_retrocede(self):
        b = nuevo()
        mirar(b, (0.32, 0.0))
        self.assertEqual(b.estado, "RETROCEDER")

    def test_con_uno_se_queda_en_el_primero(self):
        b = nuevo(uno=True)
        mirar(b, (0.32, 0.0))
        self.assertEqual(b.estado, "LLEGUE")

    def test_tras_retroceder_se_queda_quieto_mirando(self):
        b = nuevo()
        llegar_y_retroceder(b)
        self.assertEqual(b.estado, "BUSCAR")
        b.vision.ver()
        b.paso()
        self.assertEqual(b.cmd, (0.0, 0.0, 0.0))        # no gira mientras mira

    def test_elige_el_nuevo_mas_cercano_de_los_que_ve(self):
        b = nuevo()
        llegar_y_retroceder(b)
        mirar(b, (2.0, 0.5), (1.2, -0.3), (0.67, 0.0), n=3)   # el 3ro es el ya visitado
        self.assertEqual(b.estado, "ACERCAR")
        x, y = b.meta
        self.assertAlmostEqual(math.hypot(x - b.odom.pose[0], y - b.odom.pose[1]), math.hypot(1.2, 0.3), places=2)

    def test_recorre_varios_y_termina_cuando_no_hay_nuevos(self):
        b = nuevo()
        llegar_y_retroceder(b)                          # cono 1
        b.mirar_hasta = 0.0
        mirar(b, (0.32, 0.0))                           # cono 2 (otro, delante de la nueva pose)
        self.assertEqual(b.llegadas, 2)
        b.odom.pose = (b.odom.pose[0] - 0.40, b.odom.pose[1], 0.0)
        b.paso()
        b.mirar_hasta = 0.0
        dar_vuelta(b)
        self.assertEqual(b.estado, "TERMINADO")
        b.paso()
        self.assertEqual(b.cmd, (0.0, 0.0, 0.0))

    def test_sin_haber_llegado_a_ninguno_no_termina(self):
        b = nuevo()
        dar_vuelta(b)
        self.assertNotEqual(b.estado, "TERMINADO")


class TestObstaculos(unittest.TestCase):
    def test_se_corre_de_lado_si_hay_algo_que_no_es_el_cono(self):
        b = nuevo()
        mirar(b, (1.5, 0.0))
        b.falda.libre = 0.25
        b.paso()
        self.assertEqual(b.estado, "EVADIR")
        b.paso()
        self.assertNotEqual(b.cmd[1], 0.0)              # velocidad lateral
        self.assertEqual(b.cmd[0], 0.0)

    def test_retoma_el_cono_cuando_se_despeja(self):
        b = nuevo()
        mirar(b, (1.5, 0.0))
        b.falda.libre = 0.25
        b.paso()
        b.falda.libre = 1.0
        b.paso()
        self.assertEqual(b.estado, "ACERCAR")

    def test_el_cono_mismo_no_cuenta_como_obstaculo(self):
        b = nuevo()
        mirar(b, (0.5, 0.0))
        self.assertEqual(b.estado, "ACERCAR")           # pasillo() devuelve inf: nada estorba


class TestPerdidaDelCono(unittest.TestCase):
    def test_lejos_y_sin_verlo_vuelve_a_buscar(self):
        b = nuevo()
        mirar(b, (1.5, 0.3))
        b.t_visto -= 3.0                                # 3 s sin verlo
        b.vision.ver()
        b.paso()
        self.assertEqual(b.estado, "BUSCAR")
        self.assertEqual(b.sentido, 1)                  # gira hacia donde lo vio (izquierda)

    def test_muy_cerca_sigue_por_odometria_aunque_no_lo_vea(self):
        b = nuevo()
        mirar(b, (0.45, 0.0))                           # gap 0.35 < d_ciego
        b.t_visto -= 3.0
        b.vision.ver()
        b.paso()
        self.assertEqual(b.estado, "ACERCAR")
        self.assertGreater(b.cmd[0], 0.0)


class TestSeguridad(unittest.TestCase):
    def test_no_se_mueve_sin_armar(self):
        a = Args()
        b = BC.Buscador(LocoFalsa(), PercFalsa(), VisionFalsa(), OdomFalsa(), FaldaFalsa(), RegFalso(), a)
        b.verboso = False
        b.loco.armado = False
        b.paso()
        self.assertEqual(b.estado, "ESPERA")
        self.assertEqual(b.cmd, (0.0, 0.0, 0.0))

    def test_el_paro_lo_devuelve_a_espera(self):
        b = nuevo()
        mirar(b, (1.5, 0.0))
        self.assertEqual(b.estado, "ACERCAR")
        b.loco.armado = False
        b.paso()
        self.assertEqual(b.estado, "ESPERA")
        self.assertEqual(b.cmd, (0.0, 0.0, 0.0))

    def test_nunca_pasa_la_velocidad_pedida(self):
        b = nuevo()
        for d in (3.0, 2.0, 1.0, 0.5, 0.35, 0.3):
            mirar(b, (d, 0.0))
            self.assertLessEqual(b.cmd[0], b.a.vel + 1e-9)
            self.assertLessEqual(abs(b.cmd[2]), config.W_MAX + 1e-9)


if __name__ == "__main__":
    unittest.main()
