#!/usr/bin/env python3
"""Ayuda de los programas de Proyecto_Final (lo que se puede correr desde esta carpeta).

uso: python3 ayuda.py [PROGRAMA [SUBCOMANDO]] [-t] [-o] [-h]

  (sin argumentos)          lista de programas con sus subcomandos principales
  PROGRAMA                  detalle: descripcion, subcomandos y ejemplos (p. ej. diagnostico)
  PROGRAMA SUBCOMANDO       detalle de un subcomando con todas sus opciones (p. ej. calibrar odometria)
  -t, --todo                detalle de todos los programas
  -o, --opciones            agrega la salida real de "PROGRAMA.py -h" (todas las opciones)
  -h, --help                esta ayuda

Los nombres aceptan prefijos y van con o sin .py: "ayuda.py diag tel" = diagnostico teleop.
Atajo opcional en la Pi (una vez):
  echo "alias ayuda='python3 ~/Robot_Movil_Autonomo/Proyecto_Final/ayuda.py'" >> ~/.bashrc && source ~/.bashrc
"""
import ast
import os
import signal
import subprocess
import sys
import textwrap

AQUI = os.path.dirname(os.path.abspath(__file__))

# (grupo, [(archivo, resumen, [(subcomando, descripcion)], opciones clave)])
# Los subcomandos deben coincidir con los del codigo (lo verifica pruebas/test_ayuda.py).
PROGRAMAS = [
    ("PRUEBA FINAL", [
        ("robot_total.py", "La prueba en tres partes: calibracion, afuera (odometria + puertas) y adentro (P4, P5, ArUco)",
         [("calibrar", "en el piso real: avance 2 m (y 1 m), giro 90 derecha e izquierda, validacion; guarda por piso"),
          ("afuera", "3.5 m, derecha, 6.3 m, izquierda, 2.0 m por odometria; cada 1 m mira la puerta o un cono y corrige"),
          ("adentro", "giro 72 izquierda, explorar_aula.py hacia P4 y P5 con el croquis, ArUco; para con el TF a 0.30 m"),
          ("total", "la prueba: afuera y adentro seguidos")],
         "--piso afuera  --tramos 3.5,6.3,1.7  --sin-barrido-giro 2  --vel V  --sin-obstaculos  --sin-mapa  --giro-inicial 72  --avance-inicial 0.5  --giro-p4 -60  --giro-p5 G  --sin-alinear  --d-memoria 3  --cono-lento  --cono-solo  --cruce-viejo  --d-salida 0.45  --v-alinear-min 0.22  --fotos-hz 2  --sim"),
        ("exportar_corrida.py", "Junta una corrida de registros/ en un .zip con resumen, video de la camara anotada y hoja de contactos",
         [], "[corrida]  --lista  --rapido 2  --sin-video"),
        ("robot.py", "Programa de la prueba: espera el boton, recorre las puertas, esquiva y se estaciona en el ArUco",
         [], "--sim  --sin-camara  --sin-visor  --max-s S"),
        ("recorrido_manual.py", "Respaldo del exterior: manejar el robot desde la laptop, grabar PWM y sensores, y repetir la pasada",
         [("(nada)", "menu interactivo: grabar / ajustar / correr / listar / borrar / terminar"),
          ("grabar", "teleoperacion (w/s/a/d/q/e, potencia +/- 1-9, l lazo, m armar) y g = grabar pasada"),
          ("ajustar", "compara las pasadas, promedio y mejor pasada en recorridos/recorrido_final.*"),
          ("correr", "repite la mejor pasada: PWM grabado + correccion por odometria (o --modo trayectoria)"),
          ("listar", "pasadas guardadas y el ultimo ajuste")],
         "--pasada NOMBRE  --escala-pwm K  --sin-correccion  --modo trayectoria  --sim"),
    ]),
    ("PRUEBAS POR PARTES (en el robot)", [
        ("cruzar_puertas.py", "Cruza la puerta de conos que tiene enfrente y busca la siguiente, en cualquier lugar (sin croquis)",
         [], "--alto-cono 0.185  --separacion M  --sim"),
        ("explorar_aula.py", "Interiores, diagrama de estados: buscar, barrido +-90, acercarse a puerta o cono, atravesar, avanzar; esquiva obstaculos; sin visor",
         [], "--perfil aula_prueba  --sin-barrido  --vel V  --d-obst M  --sim"),
        ("buscar_conos.py", "Va de cono en cono y se detiene frente a cada uno; si no ve ninguno gira",
         [], "--uno  --vel V  --sim"),
    ]),
    ("DIAGNOSTICO", [
        ("diagnostico.py", "Revisar enlaces, Pi, sensores y mover el robot a mano",
         [("puertos", "que ESP32 hay en cada USB"),
          ("salud", "temperatura, alimentacion (throttled=0x0) y servicios de la Pi"),
          ("monitor", "panel en vivo de ambos enlaces, TF, Sharp y odometria (--barrer)"),
          ("teleop", "manejar con el teclado: r arma, w/s/a/d/q/e, espacio frena, z sale"),
          ("servo", "comando directo al servo: B amp vel / F ang / R / Z lag_ccw lag_cw"),
          ("camara", "fps reales, conos y ArUco vistos; guarda fotos")],
         "--loco PUERTO  --perc PUERTO"),
        ("exportar.py", "Convierte un registro a CSV por trama y escribe resumen.txt con las perdidas",
         [], "[CARPETA]  --zip"),
    ]),
    ("CALIBRACION", [
        ("calibrar.py", "Calibraciones que imprimen valores para config.py o el firmware",
         [("ff", "robot levantado: feedforward de los motores"),
          ("pi", "robot levantado: referencia vs RPM medida"),
          ("odometria", "en el piso: recta y vueltas -> RADIO_RUEDA y L_GEOM"),
          ("lag", "canto de una caja a ~0.8 m -> retardo del servo"),
          ("sharp", "objeto plano a distancias conocidas -> tablas de los Sharp"),
          ("camara", "un cono a distancia conocida -> FOV e inclinacion")],
         "--loco PUERTO  --perc PUERTO"),
        ("calibrar_sensores.py", "Calibracion interactiva de Sharp y TF-Luna -> calibracion.json", [], ""),
        ("ver_camara.py", "Visor web (:8080) de la camara con detecciones; perfiles de color de conos",
         [], "--puerto N  --camara N  --perfil NOMBRE"),
    ]),
    ("SIN ROBOT", [
        ("sim.py", "Simulacion completa de la ruta (resumen de choques y tiempo, dibuja sim_trayectoria.png)", [], ""),
        ("mapa.py", "Lista los objetivos del croquis y dibuja mapa.png", [], ""),
        ("geometria_robot.py", "Imprime la geometria de sensores y la inclinacion optima de la camara", [], ""),
        ("herramientas_conos/paso1_probar_camara.py", "Laptop: que camaras hay y a que fps", [], "--listar  --camara N"),
        ("herramientas_conos/paso2_calibrar_color.py", "Laptop: rango de naranja con ventana", [], "--camara N  --imagen F"),
        ("herramientas_conos/paso3_detectar_conos.py", "Laptop: deteccion de conos en vivo o en una foto", [], "--camara N  --imagen F"),
    ]),
]

ANCHO = 100


def todos():
    return [p for _, ps in PROGRAMAS for p in ps]


def buscar(nombre):
    """Programa por nombre o prefijo (con o sin .py, con o sin carpeta)."""
    n = nombre.lower().removesuffix(".py")
    exactos = [p for p in todos() if os.path.basename(p[0])[:-3] == n or p[0][:-3] == n]
    if exactos:
        return exactos[0]
    pref = [p for p in todos() if os.path.basename(p[0]).startswith(n)]
    pref.sort(key=lambda p: len(p[0]))
    if pref and all(os.path.basename(p[0]).startswith(os.path.basename(pref[0][0])[:-3]) for p in pref):
        return pref[0]              # "cal" -> calibrar.py (calibrar_sensores.py se pide completo)
    if pref:
        sys.exit("'%s' es ambiguo: %s" % (nombre, ", ".join(os.path.basename(p[0]) for p in pref)))
    sys.exit("No hay un programa '%s'. Ver: python3 ayuda.py" % nombre)


def docstring(archivo):
    try:
        with open(os.path.join(AQUI, archivo), encoding="utf-8") as f:
            return ast.get_docstring(ast.parse(f.read())) or ""
    except OSError:
        return ""


def columna(nombre, texto, sangria=26):
    """nombre en una columna fija y el texto envuelto debajo de si mismo."""
    lineas = textwrap.wrap(texto, ANCHO - sangria) or [""]
    primera = "  %-*s%s" % (sangria - 2, nombre, lineas[0]) if len(nombre) < sangria - 3 else \
        "  %s\n%s%s" % (nombre, " " * sangria, lineas[0])
    return "\n".join([primera] + [" " * sangria + l for l in lineas[1:]])


def listado():
    print("Programas de Proyecto_Final.  Detalle: python3 ayuda.py PROGRAMA [SUBCOMANDO]   (-t todo, -h ayuda)\n")
    for grupo, ps in PROGRAMAS:
        print(grupo)
        for archivo, resumen, subs, _ in ps:
            nombre = os.path.basename(archivo)
            print(columna(nombre, resumen))
            if subs:
                print(" " * 26 + "subcomandos: " + " | ".join(s for s, _ in subs if not s.startswith("(")))
        print()
    print("Todo programa que mueve el robot se arma con el boton; el boton otra vez es el paro.")


def correr_help(archivo, sub=None):
    cmd = [sys.executable, os.path.join(AQUI, archivo)] + ([sub] if sub else []) + ["-h"]
    try:
        r = subprocess.run(cmd, cwd=AQUI, capture_output=True, text=True, timeout=20)
    except subprocess.TimeoutExpired:
        return "(no respondio a -h en 20 s)"
    salida = (r.stdout or r.stderr).strip()
    if sub is None:                # el -h general repite el docstring: dejar solo uso y opciones
        lineas = salida.splitlines()
        i = next((k for k, l in enumerate(lineas) if l.startswith(("options:", "optional arguments:", "positional arguments:"))), 0)
        fin_uso = next((k for k, l in enumerate(lineas) if not l.strip()), 1)
        salida = "\n".join(lineas[:fin_uso] + [""] + lineas[i:])
    return salida


def tiene_argparse(archivo):
    try:
        return "ArgumentParser" in open(os.path.join(AQUI, archivo), encoding="utf-8").read()
    except OSError:
        return False


def detalle(prog, sub=None, opciones=False):
    archivo, resumen, subs, clave = prog
    print("=" * ANCHO)
    print("%s  -  %s" % (archivo, resumen))
    print("=" * ANCHO)
    if sub:
        nombres = [s for s, _ in subs if not s.startswith("(")]
        cand = [s for s in nombres if s.startswith(sub.lower())]
        if len(cand) != 1:
            sys.exit("Subcomando '%s' no valido para %s. Opciones: %s" % (sub, archivo, ", ".join(nombres) or "ninguno"))
        sub = cand[0]
        print("%s: %s\n" % (sub, dict(subs)[sub]))
        for linea in docstring(archivo).splitlines():
            if (".py %s " % sub) in linea + " ":
                print("  ejemplo: " + linea.strip())
        print()
        if tiene_argparse(archivo):
            print(correr_help(archivo, sub))
        return
    print(docstring(archivo) or "(sin descripcion)")
    if subs:
        print("\nSubcomandos:")
        for s, d in subs:
            print("  %-10s %s" % (s, d))
        print("  Detalle de uno: python3 ayuda.py %s SUBCOMANDO" % os.path.basename(archivo)[:-3])
    if clave:
        print("\nOpciones clave: " + clave)
    if opciones and tiene_argparse(archivo):
        print("\n" + correr_help(archivo))
    elif tiene_argparse(archivo):
        print("Todas las opciones: python3 ayuda.py %s -o   (o python3 %s -h)" % (os.path.basename(archivo)[:-3], archivo))
    print()


def main(argv):
    if hasattr(signal, "SIGPIPE"):
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)   # sin traza al cortar con | head o salir de less
    if any(a in ("-h", "--help") for a in argv):
        print(__doc__)
        return
    opciones = any(a in ("-o", "--opciones") for a in argv)
    todo = any(a in ("-t", "--todo") for a in argv)
    resto = [a for a in argv if not a.startswith("-")]
    desconocidas = [a for a in argv if a.startswith("-") and a not in ("-o", "--opciones", "-t", "--todo")]
    if desconocidas:
        sys.exit("Opcion desconocida: %s. Ver: python3 ayuda.py -h" % " ".join(desconocidas))
    if todo:
        for p in todos():
            detalle(p, opciones=opciones)
    elif resto:
        detalle(buscar(resto[0]), resto[1] if len(resto) > 1 else None, opciones)
    else:
        listado()


if __name__ == "__main__":
    main(sys.argv[1:])
