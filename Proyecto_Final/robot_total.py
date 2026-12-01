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

Afuera y Adentro: proximas partes (todavia no estan en este programa).
"""
import argparse
import math
import sys

import config
import calibracion_odometria as CO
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
    mov = CO.MovedorRobot(loco, odom)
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


def main(lista=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("calibrar", help="odometria del piso (avance 2 m y 1 m, giros de 90 a cada lado)")
    c.add_argument("--piso", default="afuera", help="nombre del piso (afuera)")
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
    a = p.parse_args(lista)
    if a.cmd == "calibrar":
        return cmd_calibrar(a)


if __name__ == "__main__":
    main()
