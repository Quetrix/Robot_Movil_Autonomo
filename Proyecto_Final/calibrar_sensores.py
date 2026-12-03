#!/usr/bin/env python3
"""Calibracion interactiva de los sensores de distancia: Sharp izquierdo, Sharp derecho y TF-Luna.

    python3 calibrar_sensores.py

Flujo (cada orden termina con Enter):
    i            elige el Sharp IZQUIERDO          d    elige el Sharp DERECHO
    t 0          elige el TF-Luna y gira el servo a 0 grados   (t 45, t -45, t 60, ...)
    m            mide 1.5 s y pide la distancia REAL           m 450    mide y da la real de una vez
    a            analiza: error antes/despues y la formula de cada sensor
    g            guarda en calibracion.json (el programa lo usa al arrancar; no hay que tocar el firmware)
    l  u  c      lista las muestras / borra la ultima / borra las del sensor elegido
    ?            ayuda                                         q    salir

Distancia real: se escribe en mm (450), cm (45cm) o m (0.45m). Con una "p" al final (80cmp) es la
distancia PERPENDICULAR a una pared y el script la convierte a lo largo del haz (divide entre el
coseno del angulo). Sin "p" es la distancia sobre el propio haz.

Cuidado con el servo: el firmware limita el giro a +-60 grados (SERVO_LIMITE_DEG).
Todas las muestras quedan en registros/<fecha_hora>/muestras_sensores.csv.
"""
import argparse
import csv
import math
import os
import re
import statistics
import threading
import time

import calibracion as CAL
import geometria_robot as G
import protocolo as P

AYUDA = ("Flujo" + __doc__.split("Flujo")[1].split("Cuidado")[0]).rstrip()


# ------------------------------------------------------------------ utilidades sin hardware
def parsear_distancia(texto, angulo_deg=0.0):
    """'450' / '45cm' / '0.45m' / '80cmp' -> mm a lo largo del haz. ValueError si no se entiende."""
    m = re.fullmatch(r"\s*(\d+(?:[.,]\d+)?)\s*(mm|cm|m)?\s*(p)?\s*", texto.lower())
    if not m:
        raise ValueError("no entendi '%s' (ejemplos: 450, 45cm, 0.45m, 80cmp)" % texto)
    valor, unidad, perpendicular = float(m.group(1).replace(",", ".")), m.group(2), m.group(3)
    if unidad is None and valor < 50:
        raise ValueError("%g sin unidad se toma como mm y es muy poco: si son cm escribe %gcm" % (valor, valor))
    mm = valor * {"mm": 1, "cm": 10, "m": 1000, None: 1}[unidad]
    if perpendicular:
        c = math.cos(math.radians(angulo_deg))
        if c < 0.2:
            raise ValueError("con ese angulo la distancia perpendicular no sirve; mide sobre el haz")
        mm /= c
    if not 20 <= mm <= 9000:
        raise ValueError("%.0f mm esta fuera de rango" % mm)
    return mm


class Mantener(threading.Thread):
    """Reenvia F <angulo> dos veces por segundo: mantiene el servo en su sitio y evita el
    keepalive de 3 s del firmware (que lo devuelve al centro)."""

    def __init__(self, perc):
        super().__init__(daemon=True)
        self.perc, self.angulo, self.vivo = perc, 0.0, True

    def run(self):
        while self.vivo:
            self.perc.fijar(self.angulo)
            time.sleep(0.5)


NOMBRE = {"izq": "Sharp izquierdo", "der": "Sharp derecho", "tf": "TF-Luna"}
MIN_RECOMENDADO = {"izq": 6, "der": 6, "tf": 4}


class Sesion:
    def __init__(self, perc, carpeta=None, seg=1.5, entrada=input, salida=print):
        self.perc, self.carpeta, self.seg = perc, carpeta, seg
        self.entrada, self.p = entrada, salida
        self.muestras = []            # dicts: sensor, angulo, medido, mv, sigma, n, real
        self.sensor = None
        self.angulo = 0.0
        self.mantener = Mantener(perc)
        self._n_guardadas = 0

    # ------------------------------------------------------------ medicion
    def _recolectar(self):
        """Lee self.seg segundos del sensor elegido. Devuelve (medidos_mm, mvs, angulos)."""
        medidos, mvs, angs = [], [], []
        ultimo = None
        fin = time.monotonic() + self.seg
        while time.monotonic() < fin:
            if self.sensor == "tf":
                t = self.perc.ultimo_t
                if t is not None and t is not ultimo:
                    ultimo = t
                    if not t[5] & P.T_INVALIDA:
                        medidos.append(t[3])
                        angs.append(t[2] / 100.0)
            else:
                s = self.perc.ultimo_s
                if s is not None and s is not ultimo:
                    ultimo = s
                    i = 0 if self.sensor == "izq" else 1
                    medidos.append(s[2 + i])
                    mvs.append(s[4 + i])
            time.sleep(0.003)
        return medidos, mvs, angs

    def medir(self):
        """Mide con el sensor elegido. Devuelve el dict de la muestra (sin 'real') o None."""
        if self.sensor is None:
            self.p("Primero elige sensor: i, d o t <angulo>.")
            return None
        medidos, mvs, angs = self._recolectar()
        minimo = 8 if self.sensor != "tf" else 15
        if len(medidos) < minimo:
            self.p("  Casi no llegaron lecturas (%d). Revisa el cable o que el ESP32 de percepcion este vivo."
                   % len(medidos))
            return None
        m = {"sensor": self.sensor, "n": len(medidos), "medido": statistics.median(medidos),
             "sigma": statistics.pstdev(medidos), "mv": statistics.median(mvs) if mvs else None,
             "angulo": statistics.median(angs) if angs else None}
        if self.sensor == "tf":
            self.p("  TF-Luna a %+.1f grados: %.0f mm (sigma %.1f, %d lecturas)"
                   % (m["angulo"], m["medido"], m["sigma"], m["n"]))
            if abs(m["angulo"] - self.angulo) > 3:
                self.p("  !! el servo esta en %+.1f y pediste %+.1f: aun se movia o esta atascado (cable?)"
                       % (m["angulo"], self.angulo))
        else:
            self.p("  %s: %.0f mV  -> firmware dice %s (sigma %.1f, %d lecturas)"
                   % (NOMBRE[self.sensor], m["mv"], "NADA a la vista" if m["medido"] <= 0 else "%.0f mm" % m["medido"],
                      m["sigma"], m["n"]))
            if m["mv"] < 450:
                self.p("  !! menos de 450 mV: el sensor no ve nada (mas lejos de ~80 cm, objeto oscuro o mal apuntado)")
            elif m["mv"] > 2750:
                self.p("  !! mas de 2750 mV: demasiado cerca (< 10 cm), zona ambigua del Sharp")
        return m

    def _angulo_haz(self):
        return self.angulo if self.sensor == "tf" else G.SHARP_YAW_DEG

    def pedir_real(self, inline=None):
        texto = inline
        while True:
            if texto is None:
                texto = self.entrada("  Distancia REAL (450, 45cm, 0.45m, 80cmp; Enter = descartar): ").strip()
            if not texto:
                return None
            try:
                return parsear_distancia(texto, self._angulo_haz())
            except ValueError as e:
                self.p("  " + str(e))
                texto = None

    def medir_y_guardar(self, inline=None):
        m = self.medir()
        if m is None:
            return
        real = self.pedir_real(inline)
        if real is None:
            self.p("  Descartada.")
            return
        m["real"] = real
        self.muestras.append(m)
        self._volcar_csv()
        n = sum(1 for x in self.muestras if x["sensor"] == self.sensor)
        self.p("  Guardada: %s medido %.0f / real %.0f mm (error %+.0f). Van %d de este sensor."
               % (NOMBRE[self.sensor], m["medido"], real, m["medido"] - real, n))

    def _volcar_csv(self):
        if not self.carpeta:
            return
        with open(os.path.join(self.carpeta, "muestras_sensores.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["sensor", "angulo_deg", "medido_mm", "mv", "sigma_mm", "lecturas", "real_mm"])
            for m in self.muestras:
                w.writerow([m["sensor"], "" if m["angulo"] is None else "%.1f" % m["angulo"], "%.1f" % m["medido"],
                            "" if m["mv"] is None else "%.0f" % m["mv"], "%.2f" % m["sigma"], m["n"], "%.1f" % m["real"]])

    # ------------------------------------------------------------ analisis
    def analizar(self):
        """Imprime el analisis de cada sensor con muestras. Devuelve {sensor: resultado_del_ajuste}."""
        resultados = {}
        for sensor in ("izq", "der", "tf"):
            ms = [m for m in self.muestras if m["sensor"] == sensor]
            if not ms:
                continue
            self.p("\n== %s: %d muestras ==" % (NOMBRE[sensor], len(ms)))
            reales = [m["real"] for m in ms]
            try:
                if sensor == "tf":
                    r = CAL.ajustar_tf([m["medido"] for m in ms], reales)
                    self.p("  formula:  real = %.4f * medido %+.1f mm" % (r["k"], r["b"]))
                    corregidos = [r["k"] * m["medido"] + r["b"] for m in ms]
                    antes = r["rms_antes"]
                else:
                    r = CAL.ajustar_sharp([m["mv"] for m in ms], reales)
                    self.p("  formula:  real = %.0f / (mV %+.0f)" % (r["a"], -r["b"]))
                    corregidos = [r["a"] / (m["mv"] - r["b"]) for m in ms]
                    # "antes" solo cuenta las lecturas donde el firmware daba una distancia
                    con = [m for m in ms if m["medido"] > 0]
                    antes = CAL.rms([m["medido"] - m["real"] for m in con]) if con else float("nan")
            except ValueError as e:
                self.p("  No se puede ajustar todavia: %s." % e)
                continue
            self.p("  error RMS:  antes %.1f mm  ->  despues %.1f mm   (peor caso despues: %.1f mm)"
                   % (antes, r["rms_despues"], r["max_abs"]))
            self.p("  %8s %9s %10s %8s" % ("real", "medido", "corregido", "error"))
            for m, c in sorted(zip(ms, corregidos), key=lambda x: x[0]["real"]):
                etiqueta = "" if m["angulo"] is None else "  (a %+.0f grados)" % m["angulo"]
                self.p("  %8.0f %9.0f %10.0f %+8.1f%s" % (m["real"], m["medido"], c, c - m["real"], etiqueta))
            if sensor == "tf":
                por_ang = {}
                for m, rs in zip(ms, r["residuos"]):
                    por_ang.setdefault(round(m["angulo"] / 5) * 5, []).append(rs)
                if len(por_ang) > 1:
                    self.p("  sesgo medio que queda por angulo: " +
                           ", ".join("%+d grados: %+.1f mm" % (a, statistics.mean(v)) for a, v in sorted(por_ang.items())))
                    if max(abs(statistics.mean(v)) for v in por_ang.values()) > 10:
                        self.p("  !! el sesgo cambia con el angulo: revisa el centro/anclas del servo (5.4) y el lag (5.5)")
                if not 0.9 <= r["k"] <= 1.1:
                    self.p("  !! la pendiente se aleja mucho de 1: revisa las distancias reales que escribiste")
            if len(ms) < MIN_RECOMENDADO[sensor]:
                self.p("  (con %d muestras es poco: se recomiendan %d o mas, repartidas en el rango)"
                       % (len(ms), MIN_RECOMENDADO[sensor]))
            if sensor != "tf" and r["rms_despues"] > 15:
                self.p("  !! error RMS alto para un Sharp: revisa que el carton sea plano, blanco y perpendicular al haz")
            resultados[sensor] = (r, min(reales), max(reales))
        if not resultados:
            self.p("Aun no hay muestras. Elige un sensor (i, d, t 0) y usa m.")
        return resultados

    def guardar(self):
        resultados = self.analizar()
        if not resultados:
            return
        datos = CAL.cargar()
        datos.setdefault("sharp", {})
        for sensor, (r, lo, hi) in resultados.items():
            info = {"n": r["n"], "rms_mm": round(r["rms_despues"], 2), "rango_mm": [round(lo), round(hi)]}
            if sensor == "tf":
                datos["tf"] = {"k": r["k"], "b": r["b"], **info}
            else:
                datos["sharp"][sensor] = {"a": r["a"], "b": r["b"], **info}
        CAL.guardar(datos)
        self._n_guardadas = len(self.muestras)
        self.p("\nGuardado en %s (la version anterior queda en .bak)." % CAL.RUTA)
        self.p("robot_total.py y diagnostico.py lo cargan al arrancar: ya aplica a la falda sin recargar firmware.")
        if self.carpeta:
            copia = os.path.join(self.carpeta, "calibracion.json")
            if os.path.abspath(copia) != os.path.abspath(CAL.RUTA):
                with open(CAL.RUTA, encoding="utf-8") as f:
                    contenido = f.read()
                with open(copia, "w", encoding="utf-8") as f:
                    f.write(contenido)

    # ------------------------------------------------------------ ordenes
    def listar(self):
        if not self.muestras:
            self.p("Sin muestras.")
        for i, m in enumerate(self.muestras, 1):
            ang = "" if m["angulo"] is None else " a %+.0f grados" % m["angulo"]
            self.p("%3d  %-15s%s  medido %.0f  real %.0f mm" % (i, NOMBRE[m["sensor"]], ang, m["medido"], m["real"]))

    def procesar(self, linea):
        """Ejecuta una orden. Devuelve False si hay que salir."""
        linea = linea.strip().lower()
        if not linea:
            return True
        if linea in ("q", "salir"):
            return False
        if linea in ("?", "h", "ayuda"):
            self.p(AYUDA)
        elif linea in ("i", "d"):
            self.sensor = "izq" if linea == "i" else "der"
            self.p("Sensor: %s. Pon el carton plano y PERPENDICULAR a su haz (el Sharp mira a %.0f grados hacia afuera)."
                   % (NOMBRE[self.sensor], G.SHARP_YAW_DEG))
        elif re.fullmatch(r"t\s*(-?\d+(?:[.,]\d+)?)?", linea):
            txt = linea[1:].strip().replace(",", ".")
            ang = float(txt) if txt else self.angulo
            if abs(ang) > G.SERVO_LIMITE_DEG:
                self.p("El firmware limita el servo a +-%.0f grados; uso %+.0f." % (G.SERVO_LIMITE_DEG, math.copysign(G.SERVO_LIMITE_DEG, ang)))
                ang = math.copysign(G.SERVO_LIMITE_DEG, ang)
            self.sensor, self.angulo, self.mantener.angulo = "tf", ang, ang
            self.perc.fijar(ang)
            time.sleep(min(1.0, 0.3 + abs(ang) / 100))      # que el servo llegue
            self.p("Sensor: TF-Luna con el servo en %+.0f grados. Pon el objeto sobre el haz." % ang)
        elif linea == "m" or linea.startswith("m "):
            self.medir_y_guardar(linea[1:].strip() or None)
        elif linea == "v":
            self.medir()
        elif linea == "a":
            self.analizar()
        elif linea == "g":
            self.guardar()
        elif linea == "l":
            self.listar()
        elif linea == "u":
            if self.muestras:
                m = self.muestras.pop()
                self._volcar_csv()
                self.p("Borrada la ultima (%s, real %.0f mm)." % (NOMBRE[m["sensor"]], m["real"]))
        elif linea == "c":
            if self.sensor is None:
                self.p("Elige un sensor primero.")
            else:
                antes = len(self.muestras)
                self.muestras = [m for m in self.muestras if m["sensor"] != self.sensor]
                self._volcar_csv()
                self.p("Borradas %d muestras de %s." % (antes - len(self.muestras), NOMBRE[self.sensor]))
        else:
            self.p("No entendi '%s'. ? para la ayuda." % linea)
        return True

    def repl(self):
        self.mantener.start()
        self.p("Calibracion de sensores. Escribe ? para la ayuda.")
        self.procesar("t 0")
        self.sensor = None
        try:
            while True:
                nombre = NOMBRE.get(self.sensor, "(sin sensor)")
                if self.sensor == "tf":
                    nombre += " %+.0f" % self.angulo
                try:
                    linea = self.entrada("[%s] > " % nombre)
                except (EOFError, KeyboardInterrupt):
                    break
                if not self.procesar(linea):
                    break
        finally:
            self.mantener.vivo = False
        if len(self.muestras) != self._n_guardadas:
            self.p("\nOJO: salgo con muestras que NO se guardaron en calibracion.json (g las guarda). "
                   "Quedaron en muestras_sensores.csv.")


def main():
    from diagnostico import abrir, agregar_puertos, leer_puertos
    from registro import Registro
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--seg", type=float, default=1.5, help="segundos que dura cada medicion")
    agregar_puertos(p)
    args = p.parse_args()
    leer_puertos(args)
    reg = Registro()
    _, _, _, perc = abrir(reg, ("PERC",))
    if perc is None:
        raise SystemExit("Sin el ESP32 de percepcion no hay nada que calibrar (diagnostico.py puertos).")
    fin = time.monotonic() + 3
    while (perc.ultimo_s is None or perc.ultimo_t is None) and time.monotonic() < fin:
        time.sleep(0.05)
    if perc.ultimo_s is None and perc.ultimo_t is None:
        raise SystemExit("No llegan tramas de percepcion. Revisa el cable y que el firmware este cargado.")
    try:
        Sesion(perc, reg.carpeta, args.seg).repl()
    finally:
        reg.cerrar()


if __name__ == "__main__":
    main()
