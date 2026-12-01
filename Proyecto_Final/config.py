"""Parametros de la Raspberry Pi para la entrega final.

Unidades SI (m, s, rad) salvo que el nombre diga otra cosa. Marco robot: X adelante,
Y izquierda, giro antihorario positivo. Lo marcado [CALIBRAR] / [MEDIR] sale de una
prueba en el robot; ver README.md, seccion "Plan de pruebas".
La geometria de sensores esta en geometria_robot.py.
"""
import math

# ---------------------------------------------------------------- enlaces USB
BAUDIOS = 115200
# Puertos fijos (opcional). Si quedan en None se identifican solos con "?" -> I,LOCO / I,PERC.
# Pi 5: LOCO en el puerto USB 2.0 inferior, PERC en el superior (no intercambiarlos).
# Si la ruta no existe (otra computadora, cable en otro puerto) queda None y se identifican con "?".
def _fijo(ruta):
    import os
    return ruta if os.path.exists(ruta) else None


PUERTO_LOCO = _fijo("/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0")
PUERTO_PERC = _fijo("/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0")
PERIODO_CMD_S = 0.05          # V a 20 Hz; el ESP32 frena solo si pasan 0.5 s sin V
PERIODO_KEEPALIVE_PERC_S = 1.0
TIMEOUT_DATOS_S = 0.5         # sin tramas L/T en este tiempo -> enlace caido

# ---------------------------------------------------------------- locomocion
# Valores del firmware; la odometria usa los calibrados de abajo.
CPR = (903.50, 939.93, 903.21, 905.21)
RADIO_RUEDA = 0.0306          # calibrar.py odometria 30 nov: 2.020 m odometria / 2.130 m real (antes 0.029)
L_GEOM = 0.15                 # a + b [m] [CALIBRAR] calibrar.py odometria (giro)
RPM_MAX = 120.0
# Piso de velocidad de rueda: con poca velocidad las ruedas no arrancan (PWM bajo), sobre todo al
# girar en el sitio con carga (30 nov: 45 grados/s = 39 RPM no logro girar en el piso). Todo comando
# distinto de cero cuya rueda mas rapida pida menos que esto se escala hacia arriba manteniendo la
# direccion (enlaces.piso_rueda). 0.15 m/s = ~47 RPM. [AJUSTAR] si en el piso sigue sin arrancar.
V_RUEDA_MIN = 0.15
# Girar en el sitio pide mucho mas torque (rodillos arrastrando): 45 y 60 grados/s (39-47 RPM) no
# completaron ni media vuelta en el piso. Si el comando es sobre todo giro, el piso es este.
# 0.30 m/s en rueda = ~94 RPM = 115 grados/s en el sitio. [AJUSTAR] con la prueba de giro.
V_RUEDA_MIN_GIRO = 0.30
IR_FRENTE_HABILITADO = True   # False si el KY-032 frontal no esta conectado (GPIO34 flotante)

# ---------------------------------------------------------------- percepcion
BARRIDO_AMPLITUD_DEG = 60
BARRIDO_VEL_DPS = 150         # ~1 s por pasada a 100 Hz -> 1.5 grados entre muestras
FALDA_VIGENCIA_S = 1.2        # un poco mas que una pasada del barrido
FALDA_ALCANCE_TF_M = 2.5      # mas lejos no interesa para esquivar (y evita ver el piso)
FALDA_SECTOR_DEG = 5          # resolucion de la matriz [angulo, distancia]
SHARP_MEDIANA = 3             # muestras para la mediana de cada Sharp

# ---------------------------------------------------------------- camara
CAMARA_INDICE = 0             # /dev/video0 en la Pi; se puede pasar una ruta
CAMARA_ANCHO, CAMARA_ALTO = 640, 480   # 4:3 = campo vertical completo del IMX219
CAMARA_FPS = 30
CAMARA_PROCESAR_HZ = 15       # no subir: a 30 fps la exposicion maxima baja a 33 ms y con el HSV actual (V >= 248) probablemente se pierden conos
CAMARA_FOV_H_DEG = 60.0       # [MEDIR] calibrar.py camara (objeto de ancho conocido)
CONO_ALTO_M = 0.23            # definitivo (30 nov): alto 23 cm, base 13.5 cm, punta 2.5 cm
CONO_BASE_M = 0.135           # diametro de la base del cono
CONO_PUNTA_M = 0.025          # diametro de la punta cortada
CONO_LIBRE_M = 0.50           # definitivo: 50 cm LIBRES entre las bases
CONO_SEPARACION_M = CONO_LIBRE_M + CONO_BASE_M   # 0.635 m entre centros
CONO_SEPARACION_TOL_M = 0.25  # amplio a proposito (0.39-0.89 m): importa pasar entre ellos, no la medida exacta
ARUCO_LADO_M = 0.10           # definitivo: 10 x 10 cm, base del codigo a 22.5 cm del piso (centro a 27.5 cm)
ARUCO_DICCIONARIOS = ("DICT_ARUCO_ORIGINAL",)   # marcador de la prueba: ORIGINAL, ID 1 (foto del 26 nov)
ARUCO_CADA_N_CUADROS = 3      # fuera de la fase final se busca ArUco solo 1 de cada N

# ---------------------------------------------------------------- navegacion
ROBOT_ANCHO_M = 0.20          # con ruedas [MEDIR]
ROBOT_LARGO_M = 0.20
V_CRUCERO = 0.20              # ~66 RPM de rueda (radio 0.029)
V_CRUCE = 0.15
V_CRUCERO_AFUERA = 0.25       # RUTA/ALINEAR sin obstaculos (afuera): mas rapido para pasar el hueco del piso tras P1
# Presupuesto de rueda: |v_rueda| <= |vx|+|vy|+L*|wz| no puede pasar de RPM_MAX (0.38 m/s). Con 0.20 m/s y
# wz = W_MAX (0.31 m/s de giro) se pedian 0.51 m/s: el avance caia a ~0.13 m/s en toda la curva (30 nov).
# ir_a limita wz a lo que sobra del presupuesto: la curva se cierra sin frenar el avance.
PRESUPUESTO_RUEDA = 0.95
# Afuera (sin obstaculos) el desplazamiento lateral puro no arranca: se maneja como diferencial (apuntar al
# punto, avanzar de frente). Dentro del aula sigue holonomico. False = holonomico siempre.
SIN_LATERAL_AFUERA = True
DIF_RADIO_M = 0.25            # a menos de esto del punto no se corrige de lado: solo se avanza y se gira al rumbo final
DIF_TOL_LATERAL_M = 0.18      # error lateral aceptado para dar por alineada la puerta (ancho libre 0.50, robot 0.20: sobran 0.15 por lado; la vision lo corrige al acercarse)
V_APROX = 0.15               # (antes 0.08 = 26 RPM: no arranca; ver V_RUEDA_MIN)
W_MAX = math.radians(120)     # (antes 60: el giro en el sitio no arrancaba)
K_POS = 1.2                   # [1/s] ganancia de posicion
K_RUMBO = 2.0                 # [1/s] ganancia de rumbo
D_APROX_PUERTA = 0.60         # punto de alineacion antes del centro de la puerta
D_SALIDA_PUERTA = 0.30        # se recorre despues del centro antes de dar la puerta por cruzada
TOL_POS = 0.05
TOL_RUMBO = math.radians(12)  # (antes 6: con el piso de giro de 115 grados/s no se alcanzaba sin oscilar)
D_FRENO_OBST = 0.40           # obstaculo en el pasillo de avance mas cerca que esto -> esquivar
D_LIBRE_OBST = 0.60           # se retoma la ruta cuando el pasillo de avance esta libre hasta aqui
V_LATERAL_EVITAR = 0.15
RADIO_IGNORAR_CONO = 0.15     # puntos de la falda cerca de un cono de la puerta actual
BUSCAR_GIRO_DEG = 50          # barrido de busqueda alrededor del rumbo esperado
BUSCAR_ASENTAR_S = 0.35       # BUSCAR: quieto antes de mirar (la imagen tomada girando no sirve)
BUSCAR_MIRAR_S = 1.0          # BUSCAR: tiempo mirando en cada direccion
# Barrido de cuerpo en RUTA: cerca de la puerta que se busca, el robot oscila su rumbo mientras sigue
# avanzando por odometria hacia el punto del croquis; si ve la puerta pasa a ALINEAR, si no, no se detiene.
BARRIDO_RUTA_DESDE_M = 4.0    # empieza a barrer a esta distancia de la puerta del croquis
BARRIDO_RUTA_AMPLITUD_DEG = 30
BARRIDO_RUTA_PERIODO_S = 5.0  # pico de giro = 2*pi/T * A = 0.66 rad/s (< 0.8: la vision sigue ubicando)
ACERCAR_MAX = 2               # BUSCAR sin puerta pero con un cono o mancha naranja: acercarse y volver a mirar (veces por puerta)
ACERCAR_VISTA_M = 1.2         # con un cono: punto de vista a esto antes de la puerta (sobre su normal del croquis)
ACERCAR_PASO_M = 0.5          # con solo una mancha (sin distancia): avance hacia ella
PUERTA_LATERAL_MAX_M = 0.8    # una puerta vista se acepta solo si su centro cae a menos de esto, de lado, de la linea del croquis
VISION_WZ_MAX = 0.25          # [rad/s] con mas giro que esto la imagen llega con retardo: no se usa para ubicar puertas
RADIO_PUERTA_CROQUIS = 2.5    # una puerta vista se acepta si esta a menos de esto de la del croquis (antes 1.5)
# Obstaculos solo dentro del aula: con un nombre de puerta ("P3"), antes de cruzarla no se frena ni
# se esquiva y el TF queda quieto al frente. None = siempre activos. Queda en None porque el croquis
# marca obstaculos FIJOS afuera (sala de inicio y pasillo junto a P2); en simulacion, sin esquivar,
# el robot queda trabado contra el del pasillo. Poner "P3" solo si esos bloques no existen.
OBSTACULOS_DESDE_PUERTA = "P3"   # 30 nov: afuera no hay obstaculos y el sol satura los IR (Sharp, KY-032):
                                 # daban obstaculos falsos y el robot se quedaba quieto despues de P1
# Perfil de color (config_conos.json, se calibran en ver_camara.py) que se usa al buscar cada puerta.
# Si un perfil no existe se sigue con el que este activo.
PERFIL_POR_PUERTA = {"P1": "afuera", "P2": "afuera", "P3": "afuera", "P4": "aula", "P5": "aula",
                     "FIN": "aula"}
D_ESTACIONAR = 0.25           # [AJUSTAR] distancia final al marcador
TOL_FINAL_POS = 0.03
TOL_FINAL_RUMBO = math.radians(3)
T_SIN_AVANCE_S = 30           # el enunciado penaliza > 60 s detenido

# ---------------------------------------------------------------- registro
CARPETA_REGISTROS = "registros"
FOTO_CADA_S = 2.0             # foto de diagnostico (0 = nunca); tambien al ver cono/ArUco nuevo
