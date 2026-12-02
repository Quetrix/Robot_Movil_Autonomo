"""Parte Afuera de robot_total.py (afuera.py) en un mundo cinematico rapido, sin robot:
python3 -m unittest pruebas.test_afuera   (desde Proyecto_Final)."""
import argparse
import json
import math
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import afuera as AF
import config
import odometria as O

DT = 0.05


class Reloj:
    """Reloj simulado: afuera.py y la camara falsa lo usan en vez del reloj real (pruebas instantaneas)."""
    t = 1000.0

    @classmethod
    def monotonic(cls):
        return cls.t


class Mundo:
    """Pose real y pose de odometria por separado. La odometria mide el avance con error de escala y
    no ve una deriva de rumbo mientras avanza. La camara ve conos a menos de 3.5 m en +-30 grados."""

    def __init__(self, puertas, escala=0.0, deriva_dps=0.0, x=0.0, y=0.0, th=0.0):
        self.real = [x, y, th]
        self.odo = [0.0, 0.0, th]
        self.recorrido = 0.0
        self.puertas = puertas                  # [(cx, cy, normal_rad)], conos a +-0.3175 del centro
        self.escala, self.deriva = escala, math.radians(deriva_dps)
        self.cmd = (0.0, 0.0, 0.0)
        self.armado = True
        self.cono_oculto = None                 # (indice_puerta, 0|1): ese cono no se ve
        self.minimos = {}                       # distancia minima del robot al centro de cada puerta
        self.extra = []                         # conos sueltos (obstaculos): la camara los ve y el TF-Luna los mide
        self.paredes = []                       # (px, py, nx, ny): pared por el punto p con normal n (hacia el lado libre)
        self.choques, self._tocando = 0, set()

    # --- loco / perc / odom / reg
    def velocidad(self, vx, vy, wz):
        self.cmd = (vx, vy, wz)

    def parar(self):
        self.cmd = (0.0, 0.0, 0.0)

    def enviar(self, *a):
        pass

    def keepalive(self):
        pass

    def evento(self, *a):
        pass

    def pose_odom(self):
        return tuple(self.odo)

    # como odometria.Odometria (Afuera corrige el rumbo con --ajuste-giros)
    _lock = __import__("threading").Lock()

    @property
    def pose(self):
        return tuple(self.odo)

    @pose.setter
    def pose(self, p):
        self.odo = list(p)

    def avanzar(self):
        vx, _, wz = self.cmd
        x, y, th = self.real
        self.real = [x + vx * math.cos(th) * DT, y + vx * math.sin(th) * DT,
                     th + wz * DT + (self.deriva * DT if abs(vx) > 0.02 else 0.0)]
        ox, oy, oth = self.odo
        d = vx * DT * (1 + self.escala)
        self.odo = [ox + d * math.cos(oth), oy + d * math.sin(oth), O.envolver(oth + wz * DT)]
        self.recorrido += abs(d)
        for k, (cx, cy, _) in enumerate(self.puertas):
            dist = math.hypot(self.real[0] - cx, self.real[1] - cy)
            self.minimos[k] = min(self.minimos.get(k, 9.0), dist)
        for k, (cx, cy) in enumerate(list(self.conos())):
            if math.hypot(self.real[0] - cx, self.real[1] - cy) < 0.17 and k not in self._tocando:
                self._tocando.add(k)
                self.choques += 1
        for k, (px, py, nx, ny) in enumerate(self.paredes):
            if (self.real[0] - px) * nx + (self.real[1] - py) * ny < 0.10 and ("p", k) not in self._tocando:
                self._tocando.add(("p", k))
                self.choques += 1
        Reloj.t += DT

    def tf_frontal(self):
        """TF-Luna al frente (haz de ~2 grados): el cono o la pared mas cercana sobre el rumbo real."""
        x, y, th = self.real
        c, s = math.cos(th), math.sin(th)
        mejor = None
        for cx, cy in self.conos():
            dx, dy = cx - x, cy - y
            ad, la = c * dx + s * dy, -s * dx + c * dy
            if ad > 0 and abs(la) < 0.07:
                mejor = ad if mejor is None else min(mejor, ad)
        for px, py, nx, ny in self.paredes:
            den = c * nx + s * ny
            if den < -1e-6:
                t = ((px - x) * nx + (py - y) * ny) / den
                if t > 0:
                    mejor = t if mejor is None else min(mejor, t)
        return mejor

    def conos(self):
        for cx, cy in self.extra:
            yield cx, cy
        for k, (cx, cy, n) in enumerate(self.puertas):
            for lado, s in enumerate((1, -1)):
                if self.cono_oculto == (k, lado):
                    continue
                yield cx - s * 0.3175 * math.sin(n), cy + s * 0.3175 * math.cos(n)

    @property
    def resultado(self):
        x, y, th = self.real
        out = []
        for cx, cy in self.conos():
            dx, dy = cx - x, cy - y
            lx, ly = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
            d, ang = math.hypot(lx, ly), math.atan2(ly, lx)
            if 0.15 < d < 3.5 and abs(ang) < math.radians(30):
                out.append({"xr": lx, "yr": ly, "dist": d, "rumbo": ang})
        return {"t": Reloj.t, "conos": out}


def args(**kw):
    p = argparse.ArgumentParser()
    AF.opciones(p)
    a = p.parse_args([])
    for k, v in kw.items():
        setattr(a, k, v)
    return AF.preparar_args(a)


def correr(mundo, a, vision=True, pasos=8000):
    af = AF.Afuera(mundo, mundo, mundo if vision else None, mundo, mundo, a)
    af.verboso = False
    estados = []
    for _ in range(pasos):
        af.paso()
        if not estados or estados[-1] != af.estado:
            estados.append(af.estado)
        if af.estado == "ADENTRO":
            break
        mundo.avanzar()
    return af, estados


# Recorrido de prueba: 3 m al este cruzando P1 (x=2), derecha, 2 m al sur cruzando P2 (y=-1.2).
P1 = (2.0, 0.0, 0.0)
P2 = (3.0, -1.2, -math.pi / 2)


class TestAfuera(unittest.TestCase):
    def setUp(self):
        self._ruta = O.RUTA_CALIBRACION
        O.RUTA_CALIBRACION = Path(tempfile.mkdtemp()) / "cal.json"        # sin calibracion guardada
        self._time = AF.time
        AF.time = Reloj

    def tearDown(self):
        O.RUTA_CALIBRACION = self._ruta
        AF.time = self._time

    def test_ruta_del_diagrama(self):
        pasos = AF.ruta()
        self.assertEqual([p["tipo"] for p in pasos], ["tramo", "giro", "verificar", "tramo", "giro", "verificar", "tramo"])
        self.assertEqual([p["m"] for p in pasos if p["tipo"] == "tramo"], [3.5, 6.3, 1.7])
        self.assertEqual([p["grados"] for p in pasos if p["tipo"] == "giro"], [-90.0, 90.0])   # derecha, izquierda

    def test_recorre_los_estados_y_termina(self):
        m = Mundo([P1, P2])
        af, estados = correr(m, args(tramos="3.0,2.0", giros="-90", alinear_giro=""))
        self.assertEqual(af.estado, "ADENTRO")
        for e in ("MIRAR", "AVANZAR", "GIRO", "VERIFICAR"):
            self.assertIn(e, estados)
        self.assertAlmostEqual(m.real[0], 3.0, delta=0.12)
        self.assertAlmostEqual(m.real[1], -2.0, delta=0.12)

    def test_cruza_por_el_centro_de_puertas_corridas(self):
        """Las puertas reales estan 0.25 m corridas de la ruta planeada: pasa por su centro igual."""
        m = Mundo([(2.0, 0.25, 0.0), (3.25, -1.2, -math.pi / 2)])
        af, _ = correr(m, args(tramos="3.0,2.0", giros="-90"))
        self.assertLess(m.minimos[0], 0.08)
        self.assertLess(m.minimos[1], 0.10)
        self.assertGreater(len(af.correcciones), 2)

    def test_la_vision_corrige_la_deriva_de_rumbo(self):
        sin, con = Mundo([P1, P2], deriva_dps=1.0), Mundo([P1, P2], deriva_dps=1.0)
        correr(sin, args(tramos="3.0,2.0", giros="-90"), vision=False)
        correr(con, args(tramos="3.0,2.0", giros="-90"))
        self.assertLess(con.minimos[1], sin.minimos[1])
        self.assertLess(con.minimos[1], 0.12)

    def test_un_solo_cono_corrige_hacia_el_lado_correcto(self):
        m = Mundo([(2.5, 0.25, 0.0)], x=0.0)
        m.cono_oculto = (0, 1)                               # solo se ve el cono izquierdo (y = 0.5675)
        af, _ = correr(m, args(tramos="3.0", giros=""))
        conos = [c for c in af.correcciones if c["que"].startswith("cono")]
        self.assertTrue(conos)
        self.assertEqual(conos[0]["que"], "cono izquierdo")
        self.assertGreater(conos[0]["lateral"], 0.15)         # el centro esta a la izquierda: corre la recta
        self.assertLess(m.minimos[0], 0.2)

    def test_ignora_una_puerta_lejos_de_la_recta(self):
        """Una puerta a 1.5 m de lado (la de mas adelante que asoma) no mueve la recta."""
        m = Mundo([(2.0, 1.5, 0.0)])
        af, _ = correr(m, args(tramos="3.0", giros=""))
        self.assertEqual(af.correcciones, [])
        self.assertAlmostEqual(m.real[1], 0.0, delta=0.05)

    def test_ignora_una_puerta_cruzada_de_lado(self):
        """Una puerta que se cruzaria de lado (normal a 90 grados del rumbo) no cuenta como puerta."""
        m = Mundo([(2.0, 0.3, math.pi / 2)])
        af, _ = correr(m, args(tramos="3.0", giros=""))
        self.assertFalse([c for c in af.correcciones if c["que"] == "puerta"])

    def test_ancla_el_final_del_tramo_a_la_puerta(self):
        """Tramo largo (6 m) con la odometria 5 % larga: el largo fijo se queda ~30 cm corto; anclado
        a 0.5 m pasando la puerta (en x=5.5) termina cerca de x=6."""
        p = (5.5, 0.0, 0.0)
        fijo, ancla = Mundo([p], escala=0.05), Mundo([p], escala=0.05)
        correr(fijo, args(tramos="6.0", giros=""))
        correr(ancla, args(tramos="6.0", giros="", tras_puerta="0.5"))
        self.assertLess(fijo.real[0], 5.8)
        self.assertAlmostEqual(ancla.real[0], 6.0, delta=0.1)
        self.assertLess(abs(ancla.real[0] - 6.0), abs(fijo.real[0] - 6.0))

    def test_ancla_de_la_puerta_vista_al_verificar(self):
        """La puerta del tramo 2 se ve al verificar tras el giro: el ancla vale para ese tramo."""
        m = Mundo([P1, (3.0, -2.5, -math.pi / 2)], escala=0.05)
        correr(m, args(tramos="3.0,3.3", giros="-90", tras_puerta=",0.5", alinear_giro=""))
        self.assertAlmostEqual(m.real[1], -3.0, delta=0.1)

    def test_ancla_acotada(self):
        m = Mundo([(1.0, 0.0, 0.0)])                          # puerta mucho antes de lo esperado
        af, _ = correr(m, args(tramos="3.0", giros="", tras_puerta="0.2", ancla_max=0.5))
        self.assertAlmostEqual(m.real[0], 2.5, delta=0.1)     # no 1.2: el ancla no baja de 3.0 - 0.5

    def test_sin_vision_por_odometria(self):
        m = Mundo([P1, P2])
        af, _ = correr(m, args(tramos="3.0,2.0", giros="-90", sin_barrido=True), vision=False)
        self.assertEqual(af.estado, "ADENTRO")
        self.assertEqual(af.correcciones, [])

    def test_barrido_tras_el_giro_si_no_ve_la_puerta(self):
        """Tras el giro no hay nada al frente: barre (+-30, +-55), vuelve al rumbo y sigue el tramo."""
        m = Mundo([P1])
        af, estados = correr(m, args(tramos="3.0,2.0", giros="-90", alinear_giro=""))
        self.assertIn("BARRIDO", estados)
        self.assertEqual(af.estado, "ADENTRO")
        self.assertAlmostEqual(m.real[0], 3.0, delta=0.12)        # el barrido no lo saco de la recta
        self.assertAlmostEqual(m.real[1], -2.0, delta=0.15)

    def test_usa_la_calibracion_del_piso(self):
        O.RUTA_CALIBRACION.write_text(json.dumps({"activo": "afuera", "pisos": {"afuera": {
            "radio": 0.03, "l_der": 0.15, "l_izq": 0.15, "sobrepaso_avance_m": 0.05, "sobrepaso_giro_grados": 12.0,
            "desvio_lateral_cm_por_m": 2.0}}}))
        af = AF.Afuera(Mundo([]), Mundo([]), None, Mundo([]), Mundo([]), args())
        self.assertAlmostEqual(af.sobrepaso_m, 0.05)
        self.assertAlmostEqual(math.degrees(af.sobrepaso_rad), 12.0)
        self.assertAlmostEqual(af.desvio_m_por_m, 0.02)

    def test_velocidad_sale_de_la_calibracion(self):
        O.RUTA_CALIBRACION.write_text(json.dumps({"activo": "afuera", "pisos": {"afuera": {
            "radio": 0.03, "l_der": 0.15, "l_izq": 0.15, "v_avance_m_s": 0.33}}}))
        self.assertAlmostEqual(AF.Afuera(Mundo([]), Mundo([]), None, Mundo([]), Mundo([]), args()).a.vel, 0.33)
        self.assertAlmostEqual(AF.Afuera(Mundo([]), Mundo([]), None, Mundo([]), Mundo([]), args(vel=0.4)).a.vel, 0.4)

    def test_velocidad_sin_calibracion_es_la_de_config(self):
        self.assertAlmostEqual(AF.Afuera(Mundo([]), Mundo([]), None, Mundo([]), Mundo([]), args()).a.vel,
                               config.V_CRUCERO_AFUERA)

    # --- barrido de ajuste tras el giro
    def test_barrido_de_ajuste_recorre_todas_las_vistas_y_corrige(self):
        m = Mundo([P1, (3.25, -1.2, -math.pi / 2)])
        a = args(tramos="3.0,2.0", giros="-90", barrido_ajuste="1")
        af, estados = correr(m, a)
        self.assertIn("AJUSTE", estados)
        self.assertNotIn("VERIFICAR", estados)             # el ajuste reemplaza a la verificacion simple
        self.assertEqual(estados[-1], "ADENTRO")
        self.assertGreaterEqual(af._ajustadas, 1)          # con la puerta al frente corrige en al menos una vista
        self.assertLess(m.minimos[1], 0.10)

    def test_barrido_de_ajuste_mira_cinco_vistas_aunque_ya_vio_la_puerta(self):
        m = Mundo([P1, P2])
        a = args(tramos="3.0,2.0", giros="-90", barrido_ajuste="1")
        af = AF.Afuera(m, m, m, m, m, a)
        af.verboso = False
        vistas = set()
        for _ in range(8000):
            af.paso()
            if af.estado == "AJUSTE":
                vistas.add(af.i_vista)
            if af.estado == "ADENTRO":
                break
            m.avanzar()
        self.assertEqual(vistas, set(range(6)))            # frente, +30, -30, +55, -55, frente

    def test_sin_barrido_de_ajuste_no_entra(self):
        m = Mundo([P1, P2])
        af, estados = correr(m, args(tramos="3.0,2.0", giros="-90", barrido_ajuste=""))
        self.assertNotIn("AJUSTE", estados)

    def test_ajuste_por_defecto_solo_tras_el_giro_2(self):
        pasos = AF.ruta((3.5, 6.3, 1.7), (-90.0, 90.0), ajuste=[2])
        self.assertEqual([p.get("ajuste") for p in pasos if p["tipo"] == "giro"], [False, True])
        self.assertEqual(args().barrido_ajuste, [])           # apagado el 1 dic: no servia
        self.assertEqual(args().sin_barrido_giro, [2])

    # --- obstaculos y puertas falladas
    def test_cono_en_la_recta_no_choca(self):
        m = Mundo([], escala=0.02)
        m.extra = [(1.6, 0.03)]
        af, _ = correr(m, args(tramos="3.0", giros=""))
        self.assertEqual(af.estado, "ADENTRO")
        self.assertEqual(m.choques, 0)

    def test_tf_para_ante_un_cono_sin_camara(self):
        m = Mundo([])
        m.extra = [(1.6, 0.0)]
        af, estados = correr(m, args(tramos="3.0", giros=""), vision=False)
        self.assertIn("OBSTACULO", estados)
        self.assertEqual(m.choques, 0)
        self.assertEqual(af.estado, "ADENTRO")

    def test_sin_obstaculos_es_como_antes(self):
        m = Mundo([])
        m.extra = [(1.6, 0.0)]
        af, estados = correr(m, args(tramos="3.0", giros="", sin_obstaculos=True), vision=False)
        self.assertNotIn("OBSTACULO", estados)
        self.assertGreater(m.choques, 0)

    def test_pared_cerca_del_final_da_el_tramo_por_terminado(self):
        m = Mundo([])
        m.paredes = [(2.75, 0.0, -1.0, 0.0)]                 # pared en x = 2.75, el tramo era de 3.0 m
        af, estados = correr(m, args(tramos="3.0", giros=""), vision=False)
        self.assertIn("OBSTACULO", estados)
        self.assertEqual(af.estado, "ADENTRO")
        self.assertEqual(m.choques, 0)

    def _afuera_en_tramo(self, odo, puerta_mem, **kw):
        m = Mundo([])
        m.real, m.odo = list(odo), list(odo)
        af = AF.Afuera(m, m, None, m, m, args(tramos="4.0", giros="", **kw))
        af.verboso = False
        af.i, af.estado = 0, "AVANZAR"
        af.S = af.Q = (0.0, 0.0)
        af.psi, af.largo, af.seg_fin = 0.0, 4.0, 4.0
        af.puerta_mem = puerta_mem
        return m, af

    def test_si_paso_de_largo_la_puerta_retrocede_y_la_vuelve_a_mirar(self):
        m, af = self._afuera_en_tramo((2.3, 0.4, 0.0), (2.0, 0.0))
        estados = []
        for _ in range(600):
            af.paso()
            if not estados or estados[-1] != af.estado:
                estados.append(af.estado)
            if af.estado == "MIRAR":
                break
            m.avanzar()
        self.assertEqual(estados, ["REUBICAR", "MIRAR"])
        self.assertLess(m.real[0], 1.4)                      # retrocedio mas de 0.9 m
        self.assertEqual(af.reintentos, 1)

    def test_si_cruza_la_puerta_dentro_de_la_holgura_no_retrocede(self):
        m, af = self._afuera_en_tramo((2.1, 0.08, 0.0), (2.0, 0.0))
        af.paso()
        self.assertEqual(af.estado, "AVANZAR")
        self.assertTrue(af._puerta_ok)

    def test_tras_cruzar_no_corrige_con_los_conos_de_la_puerta_siguiente(self):
        m, af = self._afuera_en_tramo((2.1, 0.0, 0.0), (2.0, 0.0))
        af.paso()
        self.assertTrue(af._puerta_ok)
        ok, motivo = af._cuadra(m.pose_odom(), (3.0, 0.5))    # cono de la puerta siguiente, adelante y a un lado
        self.assertFalse(ok)
        self.assertIn("ya cruce", motivo)

    def test_lado_tras_puerta_corre_la_recta_al_cruzar(self):
        m, af = self._afuera_en_tramo((2.1, 0.0, 0.0), (2.0, 0.0), lado_tras_puerta="-0.4")
        af.paso()
        self.assertTrue(af._puerta_ok)
        self.assertAlmostEqual(af.lateral_robot(m.pose_odom()), 0.4, delta=0.03)   # la recta quedo 0.4 m a su derecha

    def test_ajuste_giros_gira_menos_sin_torcer_la_recta(self):
        m = Mundo([])
        af, estados = correr(m, args(tramos="1.0,1.0", giros="90", ajuste_giros="0", sin_obstaculos=True), vision=False)
        th_normal = m.real[2]
        m2 = Mundo([])
        af2, _ = correr(m2, args(tramos="1.0,1.0", giros="90", ajuste_giros="-8", sin_obstaculos=True), vision=False)
        self.assertEqual(af2.estado, "ADENTRO")
        self.assertAlmostEqual(math.degrees(th_normal - m2.real[2]), 8, delta=2.5)   # giro 8 grados menos de verdad
        self.assertAlmostEqual(af2.psi, math.radians(90), delta=0.01)                 # la recta sigue a 90
        self.assertGreater(m2.real[1], 0.8)                                            # y el tramo 2 avanzo hacia +y

    # --- ALINEAR con la ultima puerta (2 dic: P3 a ~0.9 m tras el giro, el robot gira de mas y ve solo el cono izquierdo)
    def _p3_cerca(self, **kw):
        """Tramo 1 de 2 m al este, giro 90 izquierda que de verdad gira 15 de mas (la odometria no lo ve), y la
        puerta final 0.9 m al norte y 0.25 m a la derecha del punto de giro: tras girar solo se ve el cono izquierdo."""
        m = Mundo([(2.25, 0.9, math.pi / 2)])
        base = dict(tramos="2.0,1.6", giros="90", ajuste_giros="15", tras_puerta=",0.6", alinear_giro="-1")
        base.update(kw)
        af, estados = correr(m, args(**base))
        return m, af, estados

    def test_ruta_alinea_tras_el_ultimo_giro(self):
        pasos = AF.ruta(alinear=[-1])
        self.assertEqual([p.get("alinear") for p in pasos if p["tipo"] == "verificar"], [False, True])

    def test_alinear_con_un_solo_cono_cruza_por_el_centro(self):
        m, af, estados = self._p3_cerca()
        self.assertIn("ALINEAR", estados)
        self.assertEqual(af.estado, "ADENTRO")
        self.assertEqual(m.choques, 0)
        self.assertLess(m.minimos[0], 0.10)
        self.assertGreater(m.real[1], 1.2)                   # entro: termino pasando la puerta

    def test_sin_alinear_pasa_mas_lejos_del_centro(self):
        m, _, _ = self._p3_cerca()
        m0, _, estados = self._p3_cerca(alinear_giro="")
        self.assertNotIn("ALINEAR", estados)
        self.assertLess(m.minimos[0], m0.minimos[0])

    def test_alinear_retrocede_poco(self):
        m = Mundo([(2.25, 0.9, math.pi / 2)])
        af = AF.Afuera(m, m, m, m, m, args(tramos="2.0,1.6", giros="90", ajuste_giros="15", alinear_giro="-1"))
        af.verboso = False
        y_min = 9.0
        for _ in range(8000):
            af.paso()
            if af.estado == "ADENTRO":
                break
            if af.estado == "ALINEAR":
                y_min = min(y_min, m.real[1])
            m.avanzar()
        self.assertGreater(y_min, -0.6)                     # nunca mas de ~0.5 m atras del punto de giro

    def test_reintentos_limitados(self):
        m, af = self._afuera_en_tramo((2.3, 0.4, 0.0), (2.0, 0.0), reintentos=0)
        af.paso()
        self.assertEqual(af.estado, "AVANZAR")               # sin reintentos disponibles: sigue

    def test_compensa_el_desvio_calibrado(self):
        """El robot se va 4 cm/m a la izquierda sin que la odometria lo vea; con el desvio calibrado
        lo compensa y termina mas cerca de la recta."""
        def mundo():
            m = Mundo([])
            return m
        sin, con = mundo(), mundo()
        for m in (sin, con):
            m.deriva = 0.0
        a_sin = args(tramos="4.0", giros="")
        correr_con_desvio(sin, a_sin, 0.0)
        correr_con_desvio(con, args(tramos="4.0", giros=""), 0.04)
        self.assertLess(abs(con.real[1]), abs(sin.real[1]))

    def test_paro_vuelve_a_espera(self):
        m = Mundo([P1])
        af = AF.Afuera(m, m, m, m, m, args(tramos="3.0", giros=""))
        af.verboso = False
        for _ in range(40):
            af.paso()
            m.avanzar()
        self.assertNotEqual(af.estado, "ESPERA")
        m.armado = False
        af.paso()
        self.assertEqual(af.estado, "ESPERA")
        self.assertEqual(af.cmd, (0.0, 0.0, 0.0))


def correr_con_desvio(m, a, desvio_m_por_m):
    """El mundo desplaza de lado al robot desvio_m_por_m por metro (como un piso inclinado)."""
    af = AF.Afuera(m, m, None, m, m, a)
    af.verboso = False
    af.desvio_m_por_m = desvio_m_por_m
    for _ in range(4000):
        af.paso()
        if af.estado == "ADENTRO":
            break
        vx = m.cmd[0]
        m.avanzar()
        m.real[1] += 0.04 * vx * DT                       # 4 cm/m a la izquierda, invisible a la odometria
    return af


if __name__ == "__main__":
    unittest.main()
