"""Parte Adentro de robot_total.py (adentro.py): giro inicial, croquis anclado en P3, objetivos P4 -> P5 ->
ArUco y paro con el TF-Luna. Sin robot: python3 -m unittest pruebas.test_adentro (desde Proyecto_Final)."""
import math
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import adentro as AD
import mapa
import odometria as O
from odometria import envolver


class Falso:
    """loco, perc, odom, reg y vision a la vez (cinematica simple, reloj real)."""

    def __init__(self, pose=(0.0, 0.0, 0.0)):
        self.pose = list(pose)
        self.armado = True
        self.recorrido = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.tf = None
        self.enviados = []
        self.eventos = []
        self.buscar_aruco_siempre = False
        self.resultado = {"t": 0.0, "conos": [], "aruco": None}

    def velocidad(self, vx, vy, wz):
        self.cmd = (vx, vy, wz)

    def parar(self):
        self.cmd = (0.0, 0.0, 0.0)

    def enviar(self, *a):
        self.enviados.append(a)

    def keepalive(self):
        pass

    def evento(self, texto):
        self.eventos.append(texto)

    def tf_frontal(self):
        return self.tf

    def pose_odom(self):
        return tuple(self.pose)

    def mover(self, dt=0.05):
        vx, vy, wz = self.cmd
        x, y, th = self.pose
        self.pose = [x + (vx * math.cos(th) - vy * math.sin(th)) * dt, y + (vx * math.sin(th) + vy * math.cos(th)) * dt,
                     envolver(th + wz * dt)]
        self.recorrido += math.hypot(vx, vy) * dt


def nuevo(pose=(0.0, 0.0, -math.pi / 2), p3=None, **kw):
    f = Falso(pose)
    lista = ["--sin-registro"] + sum((["--" + k.replace("_", "-"), str(v)] for k, v in kw.items() if v is not True), []) \
        + ["--" + k.replace("_", "-") for k, v in kw.items() if v is True]
    a = AD.argumentos(lista)
    ad = AD.Adentro(f, f, f, f, f, a, None, p3_odom=p3)
    ad.verboso = False
    return f, ad


class TestAdentro(unittest.TestCase):
    def setUp(self):
        self._ruta = O.RUTA_CALIBRACION
        O.RUTA_CALIBRACION = Path(tempfile.mkdtemp()) / "cal.json"

    def tearDown(self):
        O.RUTA_CALIBRACION = self._ruta

    def test_giro_inicial_72_izquierda_y_luego_busca(self):
        f, ad = nuevo()
        th0 = f.pose[2]
        for _ in range(200):
            ad.paso()
            if ad.estado == "AVANZAR_B":
                break
            f.mover()
        self.assertEqual(ad.estado, "AVANZAR_B")           # al terminar el giro avanza un poco antes de mirar
        girado = math.degrees(envolver(f.pose[2] - th0))
        self.assertGreater(girado, 57)              # para antes lo que sigue rodando (sobrepaso calibrado, 8 sin calibrar)
        self.assertLess(girado, 73)

    def test_primera_busqueda_sigue_el_rumbo_del_giro_sin_croquis(self):
        f, ad = nuevo(pose=(0.0, 0.0, -math.pi / 2), avance_inicial=0)
        ad.anclar_mapa(f.pose_odom())
        for _ in range(200):
            ad.paso()
            if ad.estado == "BUSCAR":
                break
            f.mover()
        rumbo = ad._rumbo_ini
        self.assertAlmostEqual(rumbo, envolver(-math.pi / 2 + math.radians(72)), places=6)
        self.assertAlmostEqual(ad.yaw0, f.pose[2], places=6)          # BUSCAR mira al frente: no se va hacia el croquis
        ad.pose_prueba = f.pose_odom()
        ad._a_avanzar_b("nada en el barrido", f.pose_odom())
        self.assertEqual(ad.estado, "AVANZAR_B")
        self.assertAlmostEqual(ad._yaw_av, rumbo, places=6)           # avanza por el mismo rumbo de 60
        self.assertTrue(ad.inicial)

    def test_primera_busqueda_termina_al_ver_un_cono_o_puerta(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        ad._a_cono((1.0, 0.0), f.pose_odom(), "(prueba)")
        self.assertFalse(ad.inicial)

    def test_tras_el_giro_avanza_poco_mira_al_frente_y_si_nada_avanza_otra_vez_sin_barrer(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=0.1, asentar_s=0.0, avance_inicial=0.4)
        ad.paso()
        estados = []
        for _ in range(4000):
            f.resultado = {"t": time.monotonic(), "aruco": None, "conos": []}
            ad.paso()
            f.mover()
            time.sleep(0.005)
            if not estados or estados[-1] != ad.estado:
                estados.append(ad.estado)
            if ad.k > 0 or len(estados) > 14 or ad._ini_n >= 3:
                break
            if f.pose[0] > 3.0:
                break
        self.assertEqual(estados[:2], ["GIRO_INICIAL", "AVANZAR_B"])
        self.assertNotIn("BARRIDO", estados)                # nunca barre a los lados en la primera busqueda
        self.assertGreaterEqual(ad._ini_n, 2)               # avanzo, miro, avanzo otra vez
        self.assertAlmostEqual(f.pose[2], ad._rumbo_ini, delta=0.3)

    def _puerta(self, c=(2.0, 0.3), u=0.0):
        return {"c": c, "u": u, "conos": [], "t": time.monotonic()}

    def test_alinea_quieto_frente_a_la_puerta_antes_de_cruzar(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=0.2, asentar_s=0.0)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(), f.pose_odom(), "(prueba)")
        estados = []
        for _ in range(1500):
            ad.puerta["t"] = time.monotonic()
            ad.paso()
            f.mover()
            time.sleep(0.003)
            if not estados or estados[-1] != ad.estado:
                estados.append(ad.estado)
            if ad.estado == "ATRAVESAR":
                break
        self.assertIn("ALINEAR", estados)
        self.assertEqual(ad.estado, "ATRAVESAR")
        av, lat, rel, _ = ad._geo(f.pose_odom())
        self.assertLess(abs(lat), 0.08)                      # centrado con la puerta antes de cruzar
        self.assertLess(abs(math.degrees(rel)), 10)          # de frente

    def test_puerta_que_deja_de_verse_se_sigue_y_se_cruza(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=0.2, asentar_s=0.0)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(2.0, 0.0)), f.pose_odom(), "(prueba)")
        ad.puerta["t"] = time.monotonic() - 10                # la camara ya no la ve
        cruzo = False
        for _ in range(3000):
            ad.paso()
            f.mover()
            time.sleep(0.003)
            if ad.cruzadas:
                cruzo = True
                break
            if ad.estado in ("BUSCAR", "BARRIDO"):
                break
        self.assertTrue(cruzo, ad.estado)

    def test_tras_cruzar_p4_gira_60_a_la_derecha_respecto_de_la_puerta(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad.puerta = self._puerta(u=0.2)
        ad.cruzadas.append((0.0, 0.0))
        ad._puerta_cruzada(f.pose_odom())
        self.assertEqual(ad.k, 1)
        ad._a_buscar("(avance)", f.pose_odom())
        self.assertEqual(ad.estado, "GIRO_INICIAL")
        self.assertAlmostEqual(ad._psi_giro, envolver(0.2 - math.radians(60)), places=6)

    def test_esquive_atras_de_lado_hasta_libre_recto_y_buscar(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, holonomico=True)       # esquive lateral (--holonomico)
        ad.paso()
        ad._psi_giro = 0.0
        obst = {"libre": 0.2}
        ad._libre = lambda pose, d: (obst["libre"] if abs(d) < 0.5 else 9.0)
        ad._lado = 1
        ad._previo = "ACERCARSE"
        ad.cambiar("EVITAR", "prueba")
        fases, vys = [], []
        for _ in range(600):
            ad.paso()
            f.mover()
            time.sleep(0.003)
            ev = getattr(ad, "_ev", None)
            if ev and (not fases or fases[-1] != ev["fase"]):
                fases.append(ev["fase"])
            if ev and ev["fase"] == "lado":
                vys.append(ad.cmd[1])
                if f.pose[1] > 0.25:
                    obst["libre"] = 9.0                       # ya no lo detecta al frente
            if ad.estado != "EVITAR":
                break
        self.assertEqual(fases, ["atras", "lado", "recto"])
        self.assertTrue(all(v >= 0 for v in vys) and any(v > 0 for v in vys))   # de lado hacia la izquierda
        self.assertEqual(ad.estado, "BUSCAR")
        self.assertLess(f.pose[0], 0.5)                       # retrocedio poco y avanzo ~0.4

    def test_tras_esquivar_vuelve_a_la_puerta_cercana_no_barre(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(1.5, 0.0)), f.pose_odom(), "(prueba)")
        ad._a_buscar("(esquive: 0.40 m recto)", f.pose_odom())        # fin de un esquive
        self.assertEqual(ad.estado, "ACERCARSE")
        self.assertAlmostEqual(ad.puerta["c"][0], 1.5)

    def test_puerta_lejana_no_compite_con_la_cercana(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad._a_puerta(self._puerta(c=(1.2, 0.0)), f.pose_odom(), "(prueba)")
        lejos = {"c": (3.5, 1.0), "u": 0.0, "conos": [], "t": 0, "dist": 3.6}
        cerca = {"c": (1.25, 0.05), "u": 0.0, "conos": [], "t": 0, "dist": 1.25}
        import explorar_aula as EA
        orig = EA.Explorador._ver
        EA.Explorador._ver = lambda self, pose: ([lejos, cerca], True)
        try:
            puertas, _ = ad._ver(f.pose_odom())
        finally:
            EA.Explorador._ver = orig
        self.assertEqual([p["c"] for p in puertas], [cerca["c"]])

    def test_alinear_no_escapa_por_atasco(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=0.2, asentar_s=0.0, alinear_max_s=2.0,
                      sin_reubicar=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(1.0, 0.2)), f.pose_odom(), "(prueba)")
        ad.cambiar("ATRAVESAR", "prueba")                   # pasa por ALINEAR
        self.assertEqual(ad.estado, "ALINEAR")
        for _ in range(300):                                 # ruedas trabadas: no se mueve nada
            ad.puerta["t"] = time.monotonic()
            ad.paso()
            time.sleep(0.02)
            self.assertNotIn(ad.estado, ("ESCAPAR", "BUSCAR", "BARRIDO"))
            if ad.estado == "ATRAVESAR":
                break
        self.assertEqual(ad.estado, "ATRAVESAR")

    def test_cruce_por_odometria_deja_la_puerta_atras_sin_pararse(self):
        f, ad = nuevo(pose=(0.0, 0.15, 0.0), sin_mapa=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(0.7, 0.0)), f.pose_odom(), "(prueba)")
        ad._alineada = True
        n0 = len(ad.cruzadas)
        ad.cambiar("ATRAVESAR", "prueba")
        vx = []
        for _ in range(600):
            ad.paso()
            if ad.estado != "ATRAVESAR":
                break
            vx.append(ad.cmd[0])
            f.mover()
            time.sleep(0.002)
        self.assertEqual(ad.estado, "AVANZAR")
        self.assertTrue(all(v > 0.2 for v in vx[1:]))         # nunca se queda quieto en medio de los conos
        self.assertGreater(f.pose[0], 0.7 + 0.44)             # el centro de la puerta quedo --d-salida atras
        self.assertEqual(len(ad.cruzadas), n0 + 1)

    def test_un_cono_de_p5_se_vuelve_puerta_hacia_el_centro_esperado(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_pareja=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad.anclar_mapa(f.pose_odom())
        ad.k = 1                                              # buscando P5
        e = ad.esperado["P5"]
        u = envolver(-math.pi / 2 + ad.dth)
        lx, ly = -math.sin(u), math.cos(u)
        cono = (e[0] + 0.3175 * lx, e[1] + 0.3175 * ly)      # el cono de un lado de P5
        ad._a_cono(cono, f.pose_odom(), "(prueba)")
        self.assertEqual(ad.estado, "ACERCARSE")
        self.assertIsNotNone(ad.puerta)
        self.assertIsNone(ad.cono)
        self.assertLess(math.dist(ad.puerta["c"], e), 0.05)  # va al centro de la puerta, no al cono

    def test_cono_solo_va_al_cono(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), cono_solo=True, sin_pareja=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad.anclar_mapa(f.pose_odom())
        ad.k = 1
        ad._a_cono(ad.esperado["P5"], f.pose_odom(), "(prueba)")
        self.assertIsNotNone(ad.cono)

    def _camara(self, f, conos):
        """Camara falsa: conos (odom) a menos de 3.5 m dentro de +-30 grados."""
        out = []
        for c in conos:
            x, y = O.a_local(f.pose_odom(), c)
            d = math.hypot(x, y)
            if 0.15 < d < 3.5 and abs(math.atan2(y, x)) < math.radians(30):
                out.append({"xr": x, "yr": y, "dist": d, "rumbo": math.atan2(y, x)})
        f.resultado = {"t": time.monotonic(), "aruco": None, "conos": out}

    def test_cono_solo_de_p5_retrocede_y_busca_la_pareja(self):
        """2 dic 12:58: con un solo cono de P5 a la vista se acercaba a el hasta chocarlo. Ahora retrocede, gira
        hacia el centro probable, ve la pareja y va a la puerta (no al cono)."""
        f, ad = nuevo(pose=(1.2, 0.0, 0.0), sin_mapa=True, mirar_s=0.3, asentar_s=0.1)
        ad.paso()
        ad.k, ad._linea, ad.inicial = 1, ((0.0, 0.0), 0.0), False
        conos = [(2.0, 0.0175), (2.0, -0.6175)]               # P5 en (2.0, -0.30): de aqui solo se ve el izquierdo
        self._camara(f, conos)
        ad._a_cono(conos[0], f.pose_odom(), "(prueba)")
        self.assertEqual(ad.estado, "PAREJA")
        x_min, estados = 9.0, []
        for _ in range(1500):
            self._camara(f, conos)
            ad.paso()
            f.mover()
            time.sleep(0.003)
            x_min = min(x_min, f.pose[0])
            if not estados or estados[-1] != ad.estado:
                estados.append(ad.estado)
            if ad.puerta is not None:
                break
        self.assertIsNotNone(ad.puerta)
        self.assertLess(math.dist(ad.puerta["c"], (2.0, -0.3)), 0.06)   # la puerta de verdad, no una deducida
        self.assertLess(x_min, 1.05)                                      # retrocedio para verla
        self.assertGreater(x_min, 1.2 - 0.85)                             # sin pasarse del tope
        self.assertTrue(all(math.dist(f.pose[:2], c) > 0.3 for c in conos))

    def test_pareja_tapada_deduce_la_puerta_del_lado_probable(self):
        """2 dic 134125: el cono derecho de P5 estaba detras de una caja. Sin verlo, la puerta se deduce a la
        derecha del cono izquierdo (no del lado que dice el croquis)."""
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=0.2, asentar_s=0.05, pareja_max_s=8)
        ad.paso()
        ad.k, ad._linea, ad.inicial = 1, ((0.0, 0.0), 0.0), False
        conos = [(2.2, 0.0175)]                                 # solo el izquierdo; el derecho (2.2, -0.6175) tapado
        self._camara(f, conos)
        ad._a_cono(conos[0], f.pose_odom(), "(prueba)")
        for _ in range(3000):
            self._camara(f, conos)
            ad.paso()
            f.mover()
            time.sleep(0.002)
            if ad.puerta is not None:
                break
        self.assertIsNotNone(ad.puerta)
        self.assertLess(math.dist(ad.puerta["c"], (2.2, -0.30)), 0.1)

    def test_tras_p4_vuelve_a_la_recta_despues_de_un_desvio(self):
        f, ad = nuevo(pose=(0.0, 0.4, 0.0), sin_mapa=True, d_explorar=3.0)
        ad.paso()
        ad.k, ad._linea, ad._rumbo_ini, ad.inicial = 1, ((0.0, 0.0), 0.0), 0.0, True
        ad._yaw_av, ad._r0, ad._sigue_linea = 0.0, f.recorrido, True
        ad.cambiar("AVANZAR_B", "(prueba)")
        self._correr(f, ad, 600, lambda: f.pose[0] > 2.0)
        self.assertLess(abs(f.pose[1]), 0.12)                 # corrido 0.4 m tras un desvio: volvio a la recta
        self.assertLess(abs(f.pose[2]), math.radians(15))

    def _barrido_con_cono(self, **kw):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=5.0, **kw)
        ad._psi_giro = 0.0                                    # sin giro inicial: directo al barrido
        ad.paso()
        ad.cambiar("BARRIDO", "prueba")
        ad._barrer_desde("BARRIDO", "prueba", 0.0, [30, -30])
        for i in range(60):                                   # cono a 1.5 m, 30 grados a la izquierda del rumbo de la vista
            f.resultado = {"t": time.monotonic(), "aruco": None,
                           "conos": [{"xr": 1.5 * math.cos(math.radians(30)), "yr": 1.5 * math.sin(math.radians(30)),
                                      "dist": 1.5, "rumbo": math.radians(30), "x": 0, "y": 0, "w": 10, "h": 20}]}
            ad.paso()
            f.mover()
            time.sleep(0.02)
            if ad.estado == "ACERCARSE":
                break
        return f, ad

    def test_cono_en_el_barrido_frena_la_vista_y_lo_sigue_sin_esperar(self):
        f, ad = self._barrido_con_cono()
        self.assertEqual(ad.estado, "ACERCARSE")
        self.assertIsNotNone(ad.cono)

    def test_cono_lento_espera_a_terminar_la_vista(self):
        f, ad = self._barrido_con_cono(cono_lento=True)
        self.assertNotEqual(ad.estado, "ACERCARSE")

    def test_croquis_anclado_en_p3_de_afuera(self):
        p3 = mapa.PUERTAS[2]
        f, ad = nuevo(pose=(0.0, -0.5, -math.pi / 2), p3=(0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        p4 = mapa.PUERTAS[3]
        # mapa -> odom: P3 en el origen y el rumbo del mapa igual al de la odometria
        self.assertAlmostEqual(ad.esperado["P4"][0], p4.x - p3.x, places=6)
        self.assertAlmostEqual(ad.esperado["P4"][1], p4.y - p3.y, places=6)

    def test_croquis_rotado_con_el_rumbo_del_robot(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))                       # mira al +x de odom en vez de -y del mapa
        ad.anclar_mapa(f.pose_odom())
        p3, p4 = mapa.PUERTAS[2], mapa.PUERTAS[3]
        e = ad.esperado["P4"]
        # en el mapa P4 esta "abajo" (y menor) de P3: con el robot mirando +x, eso es adelante (+x)
        self.assertGreater(e[0], 2.0)
        self.assertAlmostEqual(math.hypot(*e), math.dist(p3.punto(ad.a.entrada), (p4.x, p4.y)), places=6)

    def test_rechaza_puerta_que_es_p5_cuando_busca_p4(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        self.assertTrue(ad._coherente(ad.esperado["P4"]))
        self.assertTrue(ad._coherente((ad.esperado["P4"][0] + 1.5, ad.esperado["P4"][1])))    # croquis no a escala
        self.assertFalse(ad._coherente(ad.esperado["P5"]))
        self.assertFalse(ad._coherente(ad.esperado["P3"]))

    def test_sin_mapa_acepta_todo(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.anclar_mapa(f.pose_odom())
        self.assertTrue(ad._coherente(ad.esperado["P5"]))

    def test_objetivos_avanzan_al_cruzar_y_el_croquis_se_corre(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        p5 = ad.esperado["P5"]
        real = (ad.esperado["P4"][0] + 0.4, ad.esperado["P4"][1] - 0.2)
        ad.cruzadas.append(real)
        ad._puerta_cruzada(f.pose_odom())
        self.assertEqual(ad._objetivo(), "P5")
        self.assertAlmostEqual(ad.esperado["P5"][0], p5[0] + 0.4, places=6)
        self.assertAlmostEqual(ad.esperado["P5"][1], p5[1] - 0.2, places=6)
        ad.cruzadas.append(ad.esperado["P5"])
        ad._puerta_cruzada(f.pose_odom())
        self.assertEqual(ad._objetivo(), "FIN")
        self.assertTrue(f.buscar_aruco_siempre)
        self.assertFalse(ad._coherente(ad.esperado["P5"]))          # ya no hay puertas

    def test_aruco_ubica_p5(self):
        f, ad = nuevo(pose=(0.0, 0.0, -math.pi / 2), p3=(0.0, 0.5))
        ad.anclar_mapa(f.pose_odom())
        ad.k = 1
        fin = ad.esperado["FIN"]
        ad.esperado["P5"] = (ad.esperado["P5"][0] + 2.0, ad.esperado["P5"][1])          # P5 esperada mal
        # el robot (en el origen, mirando -y) ve el marcador donde dice el croquis
        f.resultado = {"t": time.monotonic(), "conos": [], "aruco": {"id": 1, "x": -fin[1], "y": fin[0]}}
        for _ in range(2):
            ad._aruco(f.pose_odom())
        self.assertIsNone(ad.marcador)                        # 2 detecciones: aun no le cree (--aruco-n 3)
        for _ in range(6):
            ad._aruco(f.pose_odom())
        p5, F = mapa.PUERTAS[4], (mapa.FIN[0], 0.0)
        esperado = (fin[0] + p5.x - F[0], fin[1] + p5.y - F[1])
        self.assertLess(math.dist(ad.esperado["P5"], esperado), 0.1)

    def test_solo_el_aruco_id_1_por_defecto(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        f.resultado = {"t": time.monotonic(), "conos": [], "aruco": {"id": 0, "x": 1.0, "y": 0.0}}
        for _ in range(6):
            ad._aruco(f.pose_odom())
        self.assertIsNone(ad.marcador)                        # el "id 0" falso del 1 dic no cuenta
        f.resultado["aruco"]["id"] = 1
        for _ in range(3):
            ad._aruco(f.pose_odom())
        self.assertIsNotNone(ad.marcador)

    def test_ir_aruco_para_con_el_tf_a_30_cm(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        ad.k = 2
        ad._psi_giro = 0.0
        ad._armado_antes = True
        ad.marcador = {"c": (2.0, 0.0), "t": time.monotonic()}
        ad._a_ir_aruco(f.pose_odom())
        for _ in range(400):
            ad.marcador["t"] = time.monotonic()
            f.tf = max(0.0, 2.0 - 0.05 - f.pose[0])                # pared con el marcador en x = 2
            ad.paso()
            if ad.estado == "FIN":
                break
            f.mover()
        self.assertEqual(ad.estado, "FIN")
        self.assertIn(("F", 0), f.enviados)                         # TF-Luna fijo al frente al acercarse
        self.assertLess(f.tf, 0.30)
        self.assertGreater(f.tf, 0.15)
        ad.paso()
        self.assertEqual(f.cmd, (0.0, 0.0, 0.0))                    # en FIN queda quieto

    def test_estaciona_de_frente_al_aruco(self):
        """Marcador en una pared en x = 2 (normal hacia -x). Robot corrido 0.35 m y torcido: termina centrado
        frente al marcador y de frente a la pared, sin pedir lateral."""
        f, ad = nuevo(pose=(0.5, 0.35, 0.3), sin_show=True)
        ad.anclar_mapa(f.pose_odom())
        ad.k, ad._psi_giro, ad._armado_antes = 2, 0.0, True
        ad.marcador = {"c": (2.0, 0.0), "t": time.monotonic()}
        ad._a_ir_aruco(f.pose_odom())
        vys, estacionar = [], False
        for _ in range(1500):
            ahora = time.monotonic()
            ad.marcador["t"] = ahora
            ad._aruco_normales = [(ahora, math.pi)] * 6           # la camara ve la normal del marcador
            x, y, th = f.pose
            f.tf = max(0.0, (2.0 - 0.05 - x) / max(0.2, math.cos(th)))
            ad.paso()
            vys.append(f.cmd[1])
            estacionar = estacionar or ad._est is not None
            if ad.estado == "FIN":
                break
            f.mover()
            time.sleep(0.002)
        self.assertTrue(estacionar)
        self.assertEqual(ad.estado, "FIN")
        self.assertLess(abs(f.pose[1]), 0.07)                         # centrado frente al marcador
        self.assertLess(abs(math.degrees(f.pose[2])), 8)              # de frente a la pared
        self.assertTrue(all(abs(v) < 1e-9 for v in vys))

    def test_show_final_media_vuelta_reversa_y_baile(self):
        """Alineado frente al ArUco: media vuelta, reversa lo que faltaba (queda donde habria estacionado, de
        espaldas), baile y vuelve al centro."""
        f, ad = nuevo(pose=(0.5, 0.35, 0.3), baile_n=2)
        ad.anclar_mapa(f.pose_odom())
        ad.k, ad._psi_giro, ad._armado_antes = 2, 0.0, True
        ad.marcador = {"c": (2.0, 0.0), "t": time.monotonic()}
        ad._a_ir_aruco(f.pose_odom())
        estados, ths = [], []
        for _ in range(4000):
            ahora = time.monotonic()
            ad.marcador["t"] = ahora
            ad._aruco_normales = [(ahora, math.pi)] * 6
            x, y, th = f.pose
            f.tf = (2.0 - 0.05 - x) / math.cos(th) if math.cos(th) > 0.2 else 9.0
            ad.paso()
            if not estados or estados[-1] != ad.estado:
                estados.append(ad.estado)
            if ad.estado == "FINAL_SHOW" and ad._show["sub"] == "baile":
                ths.append(envolver(f.pose[2] - math.pi))
            if ad.estado == "FIN":
                break
            f.mover()
            time.sleep(0.002)
        self.assertIn("FINAL_SHOW", estados)
        self.assertEqual(ad.estado, "FIN")
        self.assertAlmostEqual(f.pose[0], 1.95 - 0.30, delta=0.08)         # donde habria estacionado
        self.assertLess(abs(f.pose[1]), 0.08)
        self.assertLess(abs(math.degrees(envolver(f.pose[2] - math.pi))), 8)   # de espaldas a la pared
        self.assertGreater(max(ths), math.radians(15))                      # bailo a los dos lados
        self.assertLess(min(ths), -math.radians(15))

    def test_sin_normal_se_acerca_como_antes(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        ad.k, ad._psi_giro, ad._armado_antes = 2, 0.0, True
        ad.marcador = {"c": (2.0, 0.0), "t": time.monotonic()}
        ad._a_ir_aruco(f.pose_odom())
        for _ in range(400):
            ad.marcador["t"] = time.monotonic()
            f.tf = max(0.0, 2.0 - 0.05 - f.pose[0])
            ad.paso()
            if ad.estado == "FIN":
                break
            f.mover()
        self.assertEqual(ad.estado, "FIN")
        self.assertIsNone(ad._est)

    def test_ir_aruco_sin_tf_para_por_camara(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0))
        ad.anclar_mapa(f.pose_odom())
        ad.k, ad._psi_giro, ad._armado_antes = 2, 0.0, True
        ad.marcador = {"c": (1.5, 0.0), "t": time.monotonic()}
        ad._a_ir_aruco(f.pose_odom())
        for _ in range(400):
            ad.marcador["t"] = time.monotonic()
            ad.paso()
            if ad.estado == "FIN":
                break
            f.mover()
        self.assertEqual(ad.estado, "FIN")
        self.assertLess(1.5 - f.pose[0], 0.40)

    # ------------------------------------------------------------ sin lateral (1 dic, 21 h)
    def _correr(self, f, ad, n, cada=None):
        estados, vys = [], []
        for _ in range(n):
            ad.paso()
            vys.append(f.cmd[1])
            f.mover()
            time.sleep(0.003)
            if not estados or estados[-1] != ad.estado:
                estados.append(ad.estado)
            if cada and cada():
                break
        return estados, vys

    def test_sin_lateral_alinea_corrido_sin_pedir_vy(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=0.2, asentar_s=0.0, sin_reubicar=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(1.6, 0.25)), f.pose_odom(), "(prueba)")
        def fin():
            ad.puerta["t"] = time.monotonic()
            return ad.estado == "ATRAVESAR"
        estados, vys = self._correr(f, ad, 3000, fin)
        self.assertIn("ALINEAR", estados)
        self.assertEqual(ad.estado, "ATRAVESAR")
        self.assertTrue(all(abs(v) < 1e-9 for v in vys))   # nunca de lado
        av, lat, rel, _ = ad._geo(f.pose_odom())
        self.assertLess(abs(lat), 0.08)
        self.assertLess(abs(math.degrees(rel)), 10)

    def test_obstaculo_de_una_lectura_no_dispara_evitar(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(3.0, 0.0)), f.pose_odom(), "(prueba)")
        n = {"k": 0}
        def libre(pose, d):
            n["k"] += 1
            return 0.25 if n["k"] in (3, 4) else 9.0         # un punto suelto, dos consultas
        ad._libre = libre
        estados, _ = self._correr(f, ad, 30)
        self.assertNotIn("EVITAR", estados)

    def test_desvio_rodea_sin_lateral_y_vuelve_a_la_puerta(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(3.0, 0.0)), f.pose_odom(), "(prueba)")
        obst = (0.8, 0.0)                                     # caja de 0.3 m en el camino
        def libre(pose, d):
            ox, oy = O.a_local(pose, obst)
            a = math.cos(d) * ox + math.sin(d) * oy
            b = -math.sin(d) * ox + math.cos(d) * oy
            return a - 0.1 - 0.15 if a > 0 and abs(b) < 0.28 else 9.0
        ad._libre = libre
        fases = []
        def fin():
            ad.puerta["t"] = time.monotonic()
            ev = ad._ev
            if ad.estado == "EVITAR" and ev and (not fases or fases[-1] != ev["fase"]):
                fases.append(ev["fase"])
            return f.pose[0] > 1.2 or ad.estado == "ALINEAR"
        estados, vys = self._correr(f, ad, 1500, fin)
        self.assertIn("EVITAR", estados)
        self.assertEqual(fases[:3], ["elegir", "girar", "pasar"])
        self.assertNotIn("ESCAPAR", estados)
        self.assertNotIn("BUSCAR", estados)                   # vuelve directo a la puerta
        self.assertTrue(all(abs(v) < 1e-9 for v in vys))
        self.assertGreater(f.pose[0], 1.0)                    # paso el obstaculo
        self.assertGreater(abs(f.pose[1]), 0.15)              # rodeandolo

    def test_obstaculo_explorando_lo_rodea_y_sigue_por_el_mismo_rumbo(self):
        """2 dic 123815: tras P4, explorando, una caja enfrente: barria pegado a ella y giraba en el sitio sin
        salir. Ahora: desvio (sin lateral) y sigue explorando por el mismo rumbo, sin BARRIDO ni ESCAPAR."""
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, d_explorar=3.0, sin_lateral_p4=True)
        ad.paso()
        ad.inicial, ad._giro_pend, ad.k = False, None, 1
        ad._yaw_av, ad._r0 = 0.0, f.recorrido
        ad.cambiar("AVANZAR_B", "(prueba)")
        obst = (0.8, 0.0)
        def libre(pose, d):
            ox, oy = O.a_local(pose, obst)
            a = math.cos(d) * ox + math.sin(d) * oy
            b = -math.sin(d) * ox + math.cos(d) * oy
            return a - 0.1 - 0.15 if a > 0 and abs(b) < 0.28 else 9.0
        ad._libre_real = libre                                # (el filtro de --obst-n sigue activo)
        estados, vys = self._correr(f, ad, 1500, lambda: f.pose[0] > 1.5)
        self.assertIn("EVITAR", estados)
        self.assertNotIn("BARRIDO", estados)
        self.assertNotIn("ESCAPAR", estados)
        self.assertEqual(estados[-1], "AVANZAR_B")             # sigue explorando
        self.assertGreater(f.pose[0], 1.5)                    # paso la caja
        self.assertTrue(all(abs(v) < 1e-9 for v in vys))

    def test_desvio_prefiere_la_derecha(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad.k = 1
        ad._libre = lambda pose, d: 9.0                       # todo libre: elige el lado preferido
        self.assertLess(ad._rumbo_desvio(f.pose_odom())[1], 0)
        ad._libre = lambda pose, d: 0.1 if -math.radians(55) < d < 0 else 9.0   # a la derecha hay que irse a 65: izquierda 20
        self.assertEqual(ad._rumbo_desvio(f.pose_odom())[1], 20)
        ad._libre = lambda pose, d: 0.1 if -math.radians(30) < d < 0 else 9.0   # a la derecha basta 35: derecha
        self.assertEqual(ad._rumbo_desvio(f.pose_odom())[1], -35)
        f2, ad2 = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, lado_desvio="izq")
        ad2.paso()
        ad2.k = 1
        ad2._libre = lambda pose, d: 9.0
        self.assertGreater(ad2._rumbo_desvio(f2.pose_odom())[1], 0)

    def test_tras_p4_esquiva_de_lado_con_pwm_directo(self):
        """2 dic 13:05: con PWM directo el robot si va de lado. Entre P4 y P5 el desvio manda P (lazo abierto):
        se corre a la derecha hasta que el frente queda libre y sigue recto por el mismo rumbo."""
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, d_explorar=3.0)
        enviar = f.enviar
        def enviar_p(*a):
            enviar(*a)
            if a[0] == "P":                                    # mezcla mecanum -> movimiento (0.35 m/s a 255)
                p = [v / 255.0 * 0.35 for v in a[1:]]
                f.cmd = ((p[0] + p[1] + p[2] + p[3]) / 4, (-p[0] + p[1] + p[2] - p[3]) / 4, 0.0)
        f.enviar = enviar_p
        f.velocidad = lambda vx, vy, wz: setattr(f, "cmd", (vx, vy, wz))
        ad.paso()
        ad.inicial, ad._giro_pend, ad.k = False, None, 1
        ad._yaw_av, ad._r0 = 0.0, f.recorrido
        ad.cambiar("AVANZAR_B", "(prueba)")
        obst = (0.8, 0.0)
        def libre(pose, d):
            ox, oy = O.a_local(pose, obst)
            a = math.cos(d) * ox + math.sin(d) * oy
            b = -math.sin(d) * ox + math.cos(d) * oy
            return a - 0.1 - 0.15 if a > 0 and abs(b) < 0.28 else 9.0
        ad._libre_real = libre
        estados, _ = self._correr(f, ad, 1500, lambda: f.pose[0] > 1.5)
        self.assertIn("EVITAR", estados)
        self.assertTrue(any(e[0] == "P" for e in f.enviados))
        self.assertGreater(f.pose[0], 1.5)                      # paso la caja
        self.assertLess(f.pose[1], -0.25)                       # por la derecha
        self.assertLess(abs(f.pose[2]), math.radians(10))       # sin perder el rumbo
        self.assertTrue(any("LATERAL" in e for e in f.eventos))

    def test_recuerda_el_obstaculo_aunque_la_falda_lo_olvide(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad.k = 1
        self.assertEqual(ad._libre_real(f.pose_odom(), 0.0), math.inf)
        ad._recordar_obstaculo(f.pose_odom(), 0.0, 0.05)      # pegado: solo el IR (sin falda)
        self.assertLess(ad._libre_real(f.pose_odom(), 0.0), 0.2)
        self.assertEqual(ad._libre_real(f.pose_odom(), math.radians(90)), math.inf)   # al costado sigue libre

    def test_pegado_al_obstaculo_retrocede_antes_de_girar(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(3.0, 0.0)), f.pose_odom(), "(prueba)")
        ad._libre = lambda pose, d: 0.05 if abs(d) < 0.3 and pose[0] > -0.1 else 9.0
        ad.paso()
        self.assertEqual(ad.estado, "EVITAR")
        self.assertEqual(ad._ev["fase"], "atras")
        fases = []
        for _ in range(200):
            ad.paso()
            if ad._ev and (not fases or fases[-1] != ad._ev["fase"]):
                fases.append(ad._ev["fase"])
            f.mover()
            time.sleep(0.003)
            if "girar" in fases:
                break
        self.assertEqual(fases[:2], ["atras", "elegir"])
        self.assertLess(f.pose[0], -0.08)                         # retrocedio antes de girar

    def test_alinear_sin_ver_la_puerta_reubica_desde_lejos(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True, mirar_s=0.2, asentar_s=0.0)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(0.9, 0.0)), f.pose_odom(), "(prueba)")
        ad.cambiar("ATRAVESAR", "prueba")                     # pasa por ALINEAR; la vision no ve nada
        self.assertEqual(ad.estado, "ALINEAR")
        estados, _ = self._correr(f, ad, 2000, lambda: "REUBICAR" in [ad.estado] and ad._ru["sub"] == "mirar")
        self.assertIn("REUBICAR", estados)
        self.assertGreater(math.dist(f.pose[:2], ad.puerta["c"]), 1.2)   # retrocedio a mirar desde lejos

    def test_puerta_perdida_de_cerca_reubica(self):
        f, ad = nuevo(pose=(0.0, 0.0, 0.0), sin_mapa=True)
        ad.paso()
        ad._psi_giro = 0.0
        ad._a_puerta(self._puerta(c=(1.6, 0.0)), f.pose_odom(), "(prueba)")
        ad._visto = time.monotonic() - 5                      # no la ve hace rato
        estados, _ = self._correr(f, ad, 400, lambda: ad.estado == "REUBICAR")
        self.assertEqual(ad.estado, "REUBICAR")


if __name__ == "__main__":
    unittest.main()
