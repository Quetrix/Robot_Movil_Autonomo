#!/usr/bin/env python3
"""Robot total: la prueba en tres partes. 1. Calibracion  2. Afuera  3. Adentro.

  Afuera (inicio -> pasillo -> puerta del laboratorio): obstaculos fijos, siempre el mismo recorrido,
  manda la ODOMETRIA. Por eso se calibra en el piso real antes de la prueba.
  Adentro (F3-03 -> ArUco): obstaculos que pone el profesor; la logica de explorar_aula.py.

    python3 robot_total.py calibrar                 # odometria del piso 'afuera' (diagrama Calibracion)
    python3 robot_total.py calibrar --piso aula     # otro piso
    python3 robot_total.py calibrar --solo giros    # repetir solo los giros (el avance ya esta bien)
    python3 robot_total.py calibrar --solo validacion
    python3 robot_total.py calibrar --sim           # todo simulado: responde las mediciones con la pose real del simulador

CALIBRAR (en el lugar de la prueba, con el piso de afuera): el robot avanza 2 m (y 1 m si se quiere),
gira 90 a la derecha y 90 a la izquierda; despues de cada movimiento se mide con cinta lo que hizo de
verdad y se escribe. Si el error no es aceptable, ajusta el parametro (radio de rueda, L de cada
giro) y repite. Termina con una validacion (2 m + derecha + izquierda seguidos) y guarda en
calibracion_odometria.json por piso. Necesita: cinta metrica, cinta de pintor y 2.5 m libres.
El robot se arma solo al empezar; cada movimiento espera Enter; el boton lo detiene.

AFUERA (afuera.py, diagrama "Comportamiento Afuera"): 3.5 m -> derecha 90 -> 6.3 m -> izquierda 90
-> 2.0 m, por odometria con la calibracion del piso, parando cada 1 m a mirar la puerta (o un cono)
para corregir la recta. Tras el giro a la izquierda (antes de P3) hace un barrido de ajuste. Termina en la entrada del laboratorio.

    python3 robot_total.py afuera                   # espera el boton (o Enter); visor en :8080
    python3 robot_total.py afuera --tramos 3.4,6.3,1.7     # ajustar un largo sin tocar el codigo
    python3 robot_total.py afuera --sin-camara      # solo odometria
    python3 robot_total.py afuera --sim             # simulado (croquis del enunciado, no a escala)

ADENTRO (adentro.py, sobre explorar_aula.py): al terminar Afuera gira 72 a la izquierda y busca P4,
luego P5, luego el ArUco; para cuando el TF-Luna mide < 0.30 m. Esquiva obstaculos como explorar_aula.py.
El croquis (mapa.py) anclado en P3 dice hacia donde mirar primero; el ArUco ayuda a ubicar P5.

    python3 robot_total.py total                    # LA PRUEBA: afuera y adentro seguidos
    python3 robot_total.py adentro                  # solo adentro: robot ~0.4 m pasando P3, mirando hacia adentro
    python3 robot_total.py adentro --sin-mapa       # explorar_aula.py puro + ArUco
    python3 robot_total.py adentro -h               # todas las opciones de adentro
    python3 robot_total.py total --sim              # todo simulado
"""
import argparse
import math
import signal
import sys
import threading
import time

import afuera as AF
import config
import calibracion_odometria as CO
import odometria as O
from registro import Registro


class RespuestasSim:
    """Contesta las preguntas de la calibracion con lo que el simulador hizo de verdad."""

    def __init__(self, mundo):
        self.mundo = mundo
        self.marca = (mundo.x, mundo.y, mundo.th)    # marca de inicio en el piso
        self.inicio = None

    def __call__(self, texto):
        m = self.mundo
        if "[Enter]" in texto and ("avanzar" in texto or "girar" in texto or "empezar" in texto):
            m.x, m.y, m.th = self.marca              # como en la vida real: se pone el robot en la marca
            self.inicio = self.marca
            respuesta = ""
        elif "Distancia REAL" in texto:
            x0, y0, th0 = self.inicio
            respuesta = "%.1f" % (100 * (math.cos(th0) * (m.x - x0) + math.sin(th0) * (m.y - y0)))
        elif "Desvio lateral" in texto:
            x0, y0, th0 = self.inicio
            respuesta = "%.1f" % (100 * (-math.sin(th0) * (m.x - x0) + math.cos(th0) * (m.y - y0)))
        elif "respecto de 90" in texto:
            respuesta = "%.2f" % (abs(math.degrees(m.th - self.inicio[2])) - 90.0)
        elif "Rumbo final" in texto:
            respuesta = "%.2f" % math.degrees(math.atan2(math.sin(m.th - self.inicio[2]), math.cos(m.th - self.inicio[2])))
        elif "(s/N)" in texto:
            respuesta = "s"
        elif "3 validaciones" in texto:
            respuesta = "g"
        else:
            respuesta = ""
        print(texto + respuesta)
        return respuesta


def cmd_calibrar(a):
    reg = Registro(activo=not a.sin_registro)
    preguntar = input
    if a.sim:
        import sim
        from enlaces import Locomocion
        from odometria import Odometria
        mundo = sim.Mundo(reg, error_escala=a.error_sim, deriva_dps=0.3)
        # arranca en el Inicio del croquis mirando al pasillo: hay 4.5 m libres al frente
        odom = Odometria()
        loco = Locomocion(None, reg, odom, puerto=mundo.puerto_loco).iniciar()
        mundo.iniciar(armar_en_s=0.2)
        preguntar = RespuestasSim(mundo)
    else:
        from diagnostico import abrir
        odom, _, loco, _ = abrir(reg, ("LOCO",))
        if loco is None:
            raise SystemExit("Sin el ESP32 de locomocion no se puede calibrar (revisar el USB).")
    import time
    time.sleep(0.5)
    loco.enviar("A", 1)                              # armar: el boton lo desarma (y la prueba se cancela)
    time.sleep(0.3)
    v = a.vel
    if v is None:                                    # sin --vel: la guardada del piso, o la de config.py
        v = (O.cargar_calibracion(a.piso) or {}).get("v_avance_m_s") or config.V_CRUCERO_AFUERA
    print("Velocidad de avance de la calibracion: %.2f m/s (se guarda para '%s'; 'afuera' la usa sola)" % (v, a.piso))
    mov = CO.MovedorRobot(loco, odom, v=v)
    cal = CO.CalibracionOdometria(odom, mov, print, preguntar, piso=a.piso, ruta=a.archivo,
                                  tol_avance_pct=a.tol_pct, tol_avance_cm=a.tol_cm, tol_giro_grados=a.tol_grados,
                                  con_un_metro=a.un_metro, solo=a.solo)
    try:
        ok = cal.correr()
    except KeyboardInterrupt:
        ok = False
        print("\nInterrumpido: no se guardo nada.")
    finally:
        loco.parar()
        loco.enviar("A", 0)
        reg.evento("Calibracion de odometria (%s): %s. Estados: %s" % (a.piso, "guardada" if ok else "sin guardar",
                                                                          " ".join(cal.historial)))
        reg.cerrar()
    return cal


TRAMOS_SIM = "3.1,6.7,1.7"   # en el croquis de sim.py (mapa.py, no a escala) la puerta P2 queda a 3.1 m del inicio


def construir(a, reg, pose_sim=None):
    """(mundo o None, odom, falda, loco, perc, vision) del robot real o del simulador."""
    mundo = None
    if a.sim:
        import sim
        from enlaces import Locomocion, Percepcion
        from falda import Falda
        mundo = sim.Mundo(reg, error_escala=a.error_sim, deriva_dps=a.deriva_sim,
                          lateral=getattr(a, "sim_lateral", False))
        if pose_sim:
            mundo.x, mundo.y, mundo.th = pose_sim
        odom = O.Odometria()
        falda = Falda(odom.pose_odom)
        loco = Locomocion(None, reg, odom, puerto=mundo.puerto_loco).iniciar()
        perc = Percepcion(None, reg, falda, puerto=mundo.puerto_perc).iniciar()
        vision = None if a.sin_camara else sim.VisionSim(mundo)
        mundo.iniciar(armar_en_s=1.0)
    else:
        import enlaces
        a.camara = getattr(a, "camara", None)
        odom, falda, loco, perc, vision = enlaces.construir(a, reg)
    return mundo, odom, falda, loco, perc, vision


def abrir_visor(vision, a):
    if vision is None or a.sim or a.sin_visor:
        return None, None
    from http.server import ThreadingHTTPServer
    import ver_camara
    srv = ver_camara.Servidor(vision, 8)
    httpd = ThreadingHTTPServer(("0.0.0.0", a.puerto), srv.manejador())
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    print("Visor: " + ", ".join("http://%s:%d" % (ip, a.puerto) for ip in ver_camara.direcciones() or ["<IP de la Pi>"]))
    return srv, httpd


# Boton apretado con el robot en marcha (--reiniciar-al-parar): se corta la corrida y el programa sale con
# codigo 3; arrancar.sh lo vuelve a lanzar y el siguiente boton empieza la prueba desde cero.
PARADO = {"boton": False}


def bucle(obj, odom, reg, srv, corriendo, max_s, terminado, fila, reiniciar=False):
    """Lazo a 20 Hz hasta terminado(obj), Ctrl+C o max_s (o el boton en marcha con reiniciar)."""
    t_ini = t_imp = time.monotonic()
    t_foto = [0.0]
    armado_visto = getattr(obj.loco, "armado", False)
    while corriendo[0]:
        t0 = time.monotonic()
        obj.paso()
        armado = getattr(obj.loco, "armado", False)
        if reiniciar and armado_visto and not armado:
            PARADO["boton"] = True
            reg.evento("BOTON con el robot en marcha: corto la corrida (arrancar.sh vuelve a empezar)")
            break
        armado_visto = armado_visto or armado
        pm = odom.pose_odom()
        if srv:
            srv.extra = obj.linea()
        reg.nav(dict(fila(obj, pm), x="%.3f" % pm[0], y="%.3f" % pm[1], th="%.3f" % pm[2]))
        hz = getattr(getattr(obj, "a", None), "fotos_hz", 2.0)
        if hz and t0 - t_foto[0] >= 1.0 / hz:
            t_foto[0] = t0
            foto_corrida(obj, reg, pm)
        if t0 - t_imp >= 1.0:
            t_imp = t0
            print("%-75s pose %.2f %.2f %4.0f" % (obj.linea(), pm[0], pm[1], math.degrees(pm[2])), flush=True)
        reg.vaciar()
        if terminado(obj) or (max_s and t0 - t_ini > max_s):
            break
        time.sleep(max(0.0, config.PERIODO_CMD_S - (time.monotonic() - t0)))


def foto_corrida(obj, reg, pm):
    """Cuadro chico (320x240) con lo detectado, el estado y la nota: registros/<corrida>/fotos/*_v.jpg.
    exportar_corrida.py los junta en un video y una hoja de contactos para revisar la corrida."""
    vision = getattr(obj, "vision", None)
    cuadro = getattr(vision, "ultimo_cuadro", None)
    if cuadro is None or not getattr(reg, "activo", False):
        return
    try:
        import cv2
        import vision as V
        img = cuadro.copy()
        V.dibujar(img, [c for c in vision.resultado.get("conos", []) if "x" in c])
        img = cv2.resize(img, (320, 240))
        texto = [obj.estado, (getattr(obj, "nota", "") or "")[:48],
                 "x %.2f y %.2f th %+.0f" % (pm[0], pm[1], math.degrees(pm[2]))]
        for i, t in enumerate(texto):
            cv2.putText(img, t, (4, 14 + 14 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 3)
            cv2.putText(img, t, (4, 14 + 14 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
        reg.foto(img, "v")
    except Exception:
        pass


def senales():
    corriendo = [True]
    signal.signal(signal.SIGINT, lambda *_: corriendo.__setitem__(0, False))
    signal.signal(signal.SIGTERM, lambda *_: corriendo.__setitem__(0, False))
    return corriendo


def preparar_afuera(a, odom, loco, perc, vision, reg):
    if O.aplicar_calibracion(odom, a.piso):
        print("Odometria del piso '%s': radio %.4f m, L derecha %.4f m, L izquierda %.4f m" % (
            a.piso, odom.radio, odom.l_der, odom.l_izq))
    else:
        print("OJO: no hay calibracion del piso '%s' (robot_total.py calibrar): uso config.py." % a.piso)
    reg.evento("Afuera: piso %s radio %.4f l_der %.4f l_izq %.4f tramos %s giros %s" % (
        a.piso, odom.radio, odom.l_der, odom.l_izq, a.tramos, a.giros))
    loco.enviar("Q", 0)                              # IR frontal apagado: el sol lo satura
    perc.enviar("F", 0)                              # TF-Luna fijo: el paro por obstaculo mira al frente
    usar_perfil(vision, a.perfil)


def usar_perfil(vision, perfil):
    if vision is not None and hasattr(vision, "usar_perfil"):
        if vision.usar_perfil(perfil):
            print("Perfil de color: %s" % perfil)
        else:
            print("OJO: no existe el perfil de color '%s' (calibrarlo con ver_camara.py): sigo con '%s'." % (
                perfil, vision.cfg.get("perfil")))


def preparar_adentro(ad_a, odom, loco, perc, vision, reg):
    """Al entrar al aula: IR otra vez, TF-Luna barriendo, perfil de color de adentro, calibracion del aula."""
    config.CONO_SEPARACION_M = ad_a.separacion
    ad_a.tol_sep = max(ad_a.tol_sep, config.CONO_SEPARACION_TOL_M)
    if not ad_a.sim and O.cargar_calibracion(ad_a.piso_adentro):
        x, y, th = odom.pose_odom()
        O.aplicar_calibracion(odom, ad_a.piso_adentro)
        print("Odometria del piso '%s' (aula)." % ad_a.piso_adentro)
    loco.enviar("Q", 1 if config.IR_FRENTE_HABILITADO else 0)
    if ad_a.sin_barrido or config.BARRIDO_AMPLITUD_DEG == 0:
        perc.enviar("F", 0)
    else:
        perc.barrer()
    if vision is not None:
        vision.buscar_aruco_siempre = False
    usar_perfil(vision, ad_a.perfil)
    reg.evento("Adentro: perfil %s, giro inicial %+.0f, paro ArUco %.2f m, croquis %s" % (
        ad_a.perfil, ad_a.giro_inicial, ad_a.paro_aruco, "no" if ad_a.sin_mapa else "si"))


def _ruedas(obj):
    loco = getattr(obj, "loco", None)
    return {"ref_rpm": " ".join(str(v) for v in getattr(loco, "ref_rpm", [])),
            "pwm": " ".join(str(v) for v in getattr(loco, "pwm", []))}


def fila_afuera(af, pm):
    # mismas columnas que fila_adentro: en 'total' el nav.csv es uno solo (el encabezado sale de la primera fila)
    return {"estado": af.estado, "paso": af.i, "vx": "%.3f" % af.cmd[0], "vy": "%.3f" % af.cmd[1], "wz": "%.3f" % af.cmd[2],
            "lateral": "%.3f" % af.lateral(pm), "correcciones": len(af.correcciones), **_ruedas(af), "frente": ""}


def fila_adentro(ad, pm):
    """vy, la referencia y el PWM de cada rueda: sin esto un comando lateral que no mueve al robot
    (las ruedas trabadas) no se distingue de un robot quieto por decision propia."""
    return {"estado": ad.estado, "paso": "ad%d" % ad.k, "vx": "%.3f" % ad.cmd[0], "vy": "%.3f" % ad.cmd[1],
            "wz": "%.3f" % ad.cmd[2], "lateral": "", "correcciones": len(ad.cruzadas), **_ruedas(ad),
            "frente": "%.2f" % min(9.99, ad._libre(pm, 0.0)) if getattr(ad, "falda", None) is not None else ""}


def correr_adentro(ad_a, odom, falda, loco, perc, vision, reg, srv, corriendo, p3_odom=None):
    import adentro as AD
    preparar_adentro(ad_a, odom, loco, perc, vision, reg)
    ad = AD.Adentro(loco, perc, vision, odom, reg, ad_a, falda, p3_odom=p3_odom)
    print("ADENTRO: giro %+.0f, P4 -> P5 -> ArUco (para con el TF-Luna a %.2f m)." % (ad_a.giro_inicial, ad_a.paro_aruco),
          flush=True)
    bucle(ad, odom, reg, srv, corriendo, ad_a.max_s, lambda o: o.estado == "FIN", fila_adentro,
          reiniciar=getattr(ad_a, "reiniciar_al_parar", False))
    return ad


def resumen_sim(mundo, t_ini, dibujo):
    import mapa
    print("SIM: pose real final (%.2f, %.2f, %.0f grados), choques %d, %.0f s, a %.2f m del ArUco. Trayectoria: %s" % (
        mundo.x, mundo.y, math.degrees(mundo.th), mundo.choques, time.monotonic() - t_ini,
        math.hypot(mundo.x - mapa.FIN[0], mundo.y), mapa.dibujar(dibujo, mundo.trayectoria) or dibujo))
    if mundo.lugares_choque:
        print("SIM: choques en " + ", ".join("(%.2f, %.2f) a los %.0f s" % c for c in mundo.lugares_choque[:8]))


def cmd_afuera(a, seguir_adentro=None):
    if a.tramos is None:
        a.tramos = TRAMOS_SIM if a.sim else "3.5,6.3,1.7"
    if a.sim and a.piso == "afuera":
        # el simulador mueve el robot con config.py (radio, L_GEOM): la calibracion real del piso (en git desde
        # el 1 dic) lo haria girar mal. Simulado = sin calibracion, salvo --piso explicito.
        a.piso = "sim"
    AF.preparar_args(a)
    reg = Registro(activo=not a.sin_registro)
    if reg.carpeta:
        reg.evento("Registro en " + reg.carpeta)
    mundo, odom, falda, loco, perc, vision = construir(a, reg)
    preparar_afuera(a, odom, loco, perc, vision, reg)
    af = AF.Afuera(loco, perc, vision, odom, reg, a)
    srv, httpd = abrir_visor(vision, a)
    if not a.sim:
        loco.enviar("A", 0)                          # si quedo armado de la corrida anterior, no arranca solo
        from enlaces import hilo_enter
        threading.Thread(target=hilo_enter, args=(loco,), daemon=True).start()
    corriendo = senales()
    print("Ruta: %s. BOTON (o Enter) arranca; otra vez = paro. Ctrl+C sale." % "  ".join(
        ("%.2f m" % p["m"]) if p["tipo"] == "tramo" else ("%s 90" % ("derecha" if p["grados"] < 0 else "izquierda"))
        for p in af.pasos if p["tipo"] != "verificar"), flush=True)
    t_ini = time.monotonic()
    ad = None
    try:
        bucle(af, odom, reg, srv, corriendo, a.max_s, lambda o: o.estado == "ADENTRO", fila_afuera,
              reiniciar=a.reiniciar_al_parar)
        if seguir_adentro is not None and af.estado == "ADENTRO" and corriendo[0] and not PARADO["boton"]:
            seguir_adentro.reiniciar_al_parar = a.reiniciar_al_parar
            ad = correr_adentro(seguir_adentro, odom, falda, loco, perc, vision, reg, srv, corriendo, p3_odom=af.puerta_mem)
    finally:
        loco.parar()
        loco.enviar("A", 0)                          # terminado: desarmado (el boton arranca la siguiente)
        perc.enviar("F", 0)
        if httpd:
            httpd.shutdown()
        reg.evento("Afuera fin: estado %s, %d correcciones" % (af.estado, len(af.correcciones)))
        if ad is not None:
            reg.evento("Adentro fin: estado %s (%s), puertas %d" % (ad.estado, ad.fin, len(ad.cruzadas) - 1))
        reg.cerrar()
    af.mundo, af.adentro = mundo, ad
    if mundo is not None:
        resumen_sim(mundo, t_ini, a.dibujo)
    return af


def cmd_adentro(ad_a):
    """Adentro solo: el robot se pone pasando P3, mirando hacia adentro (como lo deja Afuera)."""
    import mapa
    reg = Registro(activo=not ad_a.sin_registro)
    if reg.carpeta:
        reg.evento("Registro en " + reg.carpeta)
    p3 = mapa.PUERTAS[2]
    x, y = p3.punto(ad_a.entrada)
    mundo, odom, falda, loco, perc, vision = construir(ad_a, reg, pose_sim=(x, y, p3.rumbo))
    if not ad_a.sim:
        loco.enviar("A", 0)                          # si quedo armado de la corrida anterior, no arranca solo
        O.aplicar_calibracion(odom, "afuera")
        from enlaces import hilo_enter
        threading.Thread(target=hilo_enter, args=(loco,), daemon=True).start()
    srv, httpd = abrir_visor(vision, ad_a)
    corriendo = senales()
    print("Robot pasando P3 (%.2f m), mirando hacia adentro. BOTON (o Enter) arranca; otra vez = paro." % ad_a.entrada)
    t_ini = time.monotonic()
    try:
        ad = correr_adentro(ad_a, odom, falda, loco, perc, vision, reg, srv, corriendo)
    finally:
        loco.parar()
        loco.enviar("A", 0)                          # terminado: desarmado (el boton arranca la siguiente)
        perc.enviar("F", 0)
        if httpd:
            httpd.shutdown()
        reg.cerrar()
    ad.mundo = mundo
    if mundo is not None:
        resumen_sim(mundo, t_ini, ad_a.dibujo)
    return ad


def argumentos_adentro(lista):
    import adentro as AD
    import cruzar_puertas as CP

    def extra(p):
        AD.opciones(p)
        g = p.add_argument_group("simulador")
        g.add_argument("--error-sim", type=float, default=0.03)
        g.add_argument("--deriva-sim", type=float, default=0.3)
        g.add_argument("--dibujo", default="sim_adentro.png")
        g.add_argument("--reiniciar-al-parar", action="store_true",
                       help="el boton con el robot en marcha corta la corrida y sale (codigo 3); lo usa arrancar.sh")
        g.add_argument("--sim-lateral", action="store_true",
                       help="simulador con mecanum ideal (por defecto el lateral puro no arranca, como el robot real)")
    a = CP.argumentos(lista, extra=extra, descripcion="robot_total.py adentro: " + (AD.__doc__ or ""))
    a.sin_camara = False
    return a


def main(lista=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("calibrar", help="odometria del piso (avance 2 m y 1 m, giros de 90 a cada lado)")
    c.add_argument("--piso", default="afuera", help="nombre del piso (afuera)")
    c.add_argument("--vel", type=float, default=None, help="velocidad de avance, m/s: se guarda con la calibracion y "
                   "'afuera' la usa (por defecto la ya guardada del piso, o %.2f)" % config.V_CRUCERO_AFUERA)
    c.add_argument("--solo", choices=("giros", "validacion"), help="empezar en los giros o en la validacion")
    c.add_argument("--un-metro", dest="un_metro", action="store_true", default=None, help="medir tambien 1 m sin preguntar")
    c.add_argument("--sin-un-metro", dest="un_metro", action="store_false", help="no medir 1 m")
    c.add_argument("--tol-pct", type=float, default=1.5, help="error de avance aceptable, %% (1.5 = 3 cm en 2 m)")
    c.add_argument("--tol-cm", type=float, default=2.0, help="error de avance aceptable minimo, cm")
    c.add_argument("--tol-grados", type=float, default=2.0, help="error de giro aceptable, grados")
    c.add_argument("--archivo", default=None, help="otro archivo de calibracion (por defecto calibracion_odometria.json)")
    c.add_argument("--sim", action="store_true", help="simulado, con respuestas automaticas")
    c.add_argument("--error-sim", type=float, default=0.05, help="error de escala de la odometria en el simulador")
    c.add_argument("--sin-registro", action="store_true")
    sub.add_parser("adentro", add_help=False, help="aula F3-03: giro 72 izq, P4, P5 y ArUco (opciones: adentro -h)")
    t = sub.add_parser("total", help="la prueba completa: afuera y, al terminar, adentro")
    for f in (sub.add_parser("afuera", help="recorrido de afuera por odometria con correccion por puertas y conos"), t):
        opciones_afuera(f)
    g = t.add_argument_group("adentro (el resto, con sus valores de robot_total.py adentro)")
    g.add_argument("--perfil-adentro", default="adentro", help="perfil de color del aula")
    g.add_argument("--giro-inicial", type=float, default=72.0, help="giro al entrar, grados (+ izquierda): 72")
    g.add_argument("--paro-aruco", type=float, default=0.30, help="TF-Luna frente al ArUco: FIN, m")
    g.add_argument("--sin-mapa", action="store_true", help="adentro sin croquis")
    g.add_argument("--sin-barrido-tf", action="store_true", help="adentro con el TF-Luna fijo (servo fallando)")
    g.add_argument("--holonomico", action="store_true",
                   help="adentro con desplazamiento lateral (lo anterior al 1 dic 21 h; el robot real no lo ejecuta)")
    g.add_argument("--sin-reubicar", action="store_true", help="adentro: no retrocede a mirar la puerta perdida de cerca")
    g.add_argument("--adentro", default="", metavar='"OPCIONES"',
                   help='cualquier otra opcion de "robot_total.py adentro", entre comillas: --adentro "--d-obst 0.25 --obst-n 4"')
    lista = list(lista) if lista is not None else sys.argv[1:]
    if lista and lista[0] == "adentro":
        return cmd_adentro(argumentos_adentro(lista[1:]))
    a = p.parse_args(lista)
    if a.cmd == "calibrar":
        return cmd_calibrar(a)
    if a.cmd == "afuera":
        return cmd_afuera(a)
    if a.cmd == "total":
        import shlex
        extra = shlex.split(a.adentro) + ["--holonomico"] * a.holonomico + ["--sin-reubicar"] * a.sin_reubicar
        ad = argumentos_adentro((["--sim"] if a.sim else []) + extra)
        ad.perfil, ad.giro_inicial, ad.paro_aruco, ad.sin_mapa = a.perfil_adentro, a.giro_inicial, a.paro_aruco, a.sin_mapa
        ad.sin_barrido, ad.max_s, ad.sin_registro = a.sin_barrido_tf, 0, a.sin_registro
        return cmd_afuera(a, seguir_adentro=ad)


def opciones_afuera(f):
    AF.opciones(f)
    f.set_defaults(tramos=None)
    f.add_argument("--perfil", default="afuera", help="perfil de color de config_conos.json (afuera)")
    f.add_argument("--sin-camara", action="store_true", help="solo odometria")
    f.add_argument("--camara", default=None)
    f.add_argument("--sin-visor", action="store_true")
    f.add_argument("--sim-lateral", action="store_true", help="simulador con mecanum ideal (por defecto el lateral puro no arranca)")
    f.add_argument("--reiniciar-al-parar", action="store_true",
                   help="el boton con el robot en marcha corta la corrida y sale (codigo 3); lo usa arrancar.sh")
    f.add_argument("--puerto", type=int, default=8080)
    f.add_argument("--max-s", type=float, default=0)
    f.add_argument("--sin-registro", action="store_true")
    f.add_argument("--sim", action="store_true")
    f.add_argument("--error-sim", type=float, default=0.03, help="error de escala de la odometria en el simulador")
    f.add_argument("--deriva-sim", type=float, default=0.3, help="deriva de rumbo no vista por la odometria, grados/s")
    f.add_argument("--dibujo", default="sim_afuera.png", help="(sim) dibujo de la trayectoria")


if __name__ == "__main__":
    main()
    sys.exit(3 if PARADO["boton"] else 0)
