"""Enlaces USB con los dos ESP32: hilo lector por puerto, verificacion de tramas y contadores.

Fuentes de perdida de datos que se cubren aqui:
  - nombres /dev/ttyUSB* que cambian de orden: los puertos se identifican con '?' (I,LOCO / I,PERC)
    o se fijan por /dev/serial/by-id;
  - reinicio del ESP32 al abrir el puerto: DTR y RTS quedan en bajo antes de abrir;
  - lineas cortadas o corruptas: checksum XOR; se cuentan y se descartan;
  - tramas perdidas: cada tipo trae un numero de secuencia; los huecos se cuentan;
  - bloqueo del programa principal: cada puerto se lee en su propio hilo, con marca de tiempo
    de la Pi en el momento de llegada;
  - desconexion USB: se reintenta abrir el mismo puerto cada segundo.
"""
import glob
import os
import threading
import time

import calibracion as CAL
import config
import protocolo as P

try:
    import serial
except ImportError:  # el simulador no necesita pyserial
    serial = None


def abrir_puerto(ruta, timeout=0.05):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = ruta, config.BAUDIOS, timeout
    s.dtr = False     # sin esto, abrir el puerto reinicia el ESP32 (EN conectado a DTR/RTS)
    s.rts = False
    s.open()
    # El driver cp210x de Linux solo reprograma el baud del chip cuando la velocidad pedida
    # cambia respecto a la guardada; tras reconectar el USB o usar otro programa el chip puede
    # quedar a otra velocidad (se vio en la Pi: >450 kbaud con 115200 pedido). Forzar el cambio:
    s.baudrate = 9600
    s.baudrate = config.BAUDIOS
    time.sleep(0.02)
    s.reset_input_buffer()
    return s


def candidatos():
    """Puertos seriales posibles. En Linux se usan /dev/serial/by-path: dependen del puerto USB
    fisico y no cambian. /dev/serial/by-id NO sirve con dos ESP32 iguales: los CP2102 traen todos
    el mismo numero de serie (0001) y solo queda un enlace para los dos. En Windows/macOS: COMx."""
    rutas, vistos = [], set()
    for r in sorted(glob.glob("/dev/serial/by-path/*"), key=lambda r: ("usbv2" in r, r)):
        real = os.path.realpath(r)        # udev crea dos nombres (usb- y usbv2-) por dispositivo
        if real not in vistos:
            vistos.add(real)
            rutas.append(r)
    if len(rutas) < len(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")):
        rutas = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if not rutas and serial is not None:
        from serial.tools import list_ports
        rutas = [p.device for p in list_ports.comports() if p.vid is not None]
    return rutas


def identificar(ruta, espera_s=3.0):
    """Devuelve 'LOCO', 'PERC' o None (ver sondear)."""
    return sondear(ruta, espera_s)[0]


def sondear(ruta, espera_s=3.0):
    """(quien, detalle). detalle = error al abrir o los primeros bytes recibidos, para diagnostico.

    En Linux abrir el puerto puede reiniciar el ESP32 (DTR/RTS cambian al abrir y la placa los
    usa para el reset automatico). Por eso se espera hasta 3 s preguntando '?' cada 0.3 s."""
    try:
        s = abrir_puerto(ruta, timeout=0.1)
    except Exception as e:
        return None, "no se pudo abrir: %s" % e
    recibido = b""
    try:
        fin = time.monotonic() + espera_s
        t_pregunta = 0.0
        resto = b""
        while time.monotonic() < fin:
            if time.monotonic() - t_pregunta > 0.3:
                s.write(b"?\n")
                t_pregunta = time.monotonic()
            datos = s.read(max(1, s.in_waiting))
            recibido += datos
            resto += datos
            *lineas, resto = resto.split(b"\n")
            for linea in lineas:
                r = P.separar(linea)
                if r and r[0] == "I" and r[1]:
                    return r[1][0], ""
        if not recibido:
            return None, "no llego ningun byte en %.0f s (ESP32 sin firmware corriendo, en reset o en modo descarga)" % espera_s
        return None, "llegaron %d bytes pero ninguna identificacion; inicio: %r" % (len(recibido), recibido[:120])
    except Exception as e:
        return None, "error leyendo: %s" % e
    finally:
        s.close()


def buscar_puertos():
    encontrados = {}
    for ruta in candidatos():
        quien = identificar(ruta)
        if quien and quien not in encontrados:
            encontrados[quien] = ruta
    return encontrados


class Enlace:
    nombre = "?"

    def __init__(self, ruta, registro, puerto=None):
        self.ruta = ruta
        self.registro = registro
        self._puerto = puerto            # inyectado por el simulador
        self._lock_tx = threading.Lock()
        self._vivo = threading.Event()
        self.version = "?"
        self.ultimo_d = None
        self.t_ultima = 0.0              # tiempo de llegada de la ultima trama valida
        self.stats = {"ok": 0, "malas": 0, "perdidas": 0, "texto": 0, "reconexiones": 0, "tx_error": 0}
        self._seq = {}

    # ------------------------------------------------------------ ciclo de vida
    def iniciar(self):
        if self._puerto is None:
            self._puerto = abrir_puerto(self.ruta)
        self._vivo.set()
        threading.Thread(target=self._leer, name="rx-" + self.nombre, daemon=True).start()
        self.enviar("?")
        return self

    def detener(self):
        self._vivo.clear()

    def conectado(self):
        return time.monotonic() - self.t_ultima < config.TIMEOUT_DATOS_S

    # ------------------------------------------------------------ envio
    def enviar(self, *campos):
        trama = P.armar(*campos)
        with self._lock_tx:
            try:
                self._puerto.write(trama)
            except Exception:
                self.stats["tx_error"] += 1
                return False
        self.registro.crudo(self.nombre, "TX", trama)
        return True

    # ------------------------------------------------------------ recepcion
    def _leer(self):
        resto = b""
        while self._vivo.is_set():
            try:
                # read(1) espera hasta el timeout; luego se toma todo lo que haya (sin latencia extra)
                datos = self._puerto.read(1)
                if datos:
                    datos += self._puerto.read(self._puerto.in_waiting)
            except Exception:
                self._reconectar()
                resto = b""
                continue
            if not datos:
                continue
            ahora = time.monotonic()
            lineas = (resto + datos).split(b"\n")
            resto = lineas.pop()
            if len(resto) > 512:          # basura sin salto de linea (p. ej. arranque del ESP32)
                resto = b""
                self.stats["malas"] += 1
            for linea in lineas:
                self._procesar(linea, ahora)

    def _procesar(self, linea, ahora):
        if not linea.strip():
            return
        self.registro.crudo(self.nombre, "RX", linea)
        r = P.separar(linea)
        if r is None:
            self.stats["malas"] += 1
            return
        tipo, campos = r
        if tipo == "#":
            self.stats["texto"] += 1
            self.registro.evento("[%s] %s" % (self.nombre, campos))
            return
        self.stats["ok"] += 1
        if tipo == "I":
            self.version = ",".join(campos[1:])
            return
        try:
            valores = [int(c) for c in campos]
        except ValueError:
            self.stats["malas"] += 1
            return
        seq = valores[0]
        anterior = self._seq.get(tipo)
        if anterior is not None and seq > anterior + 1:
            self.stats["perdidas"] += seq - anterior - 1
        self._seq[tipo] = seq
        if tipo == "D":
            self.ultimo_d = valores
            return
        self.t_ultima = ahora
        self.trama(tipo, valores, ahora)

    def trama(self, tipo, v, t_rx):
        raise NotImplementedError

    def _reconectar(self):
        if self.ruta is None:            # simulador
            time.sleep(0.1)
            return
        try:
            self._puerto.close()
        except Exception:
            pass
        self.registro.evento("[%s] USB desconectado; reintentando %s" % (self.nombre, self.ruta))
        while self._vivo.is_set():
            time.sleep(1.0)
            if not os.path.exists(self.ruta):
                continue
            try:
                self._puerto = abrir_puerto(self.ruta)
                self.stats["reconexiones"] += 1
                self.registro.evento("[%s] reconectado" % self.nombre)
                return
            except Exception:
                pass


def piso_rueda(vx, vy, wz, v_min=None):
    """Escala (vx, vy, wz) para que la rueda mas rapida pida al menos v_min (m/s en la rueda,
    config.V_RUEDA_MIN). Mecanum: |v_rueda| <= |vx| + |vy| + L*|wz|. Por debajo del 10 % del piso
    se manda cero: una correccion minima no debe salir como un tiron a velocidad de piso."""
    lineal, giro = abs(vx) + abs(vy), config.L_GEOM * abs(wz)
    if v_min is None:
        v_min = config.V_RUEDA_MIN_GIRO if giro > lineal else config.V_RUEDA_MIN
    rueda = lineal + giro
    if rueda >= v_min or v_min <= 0:
        return vx, vy, wz
    if rueda < 0.1 * v_min:
        return 0.0, 0.0, 0.0
    k = v_min / rueda
    return vx * k, vy * k, wz * k


class Locomocion(Enlace):
    """Trama L a 50 Hz. Alimenta la odometria con los conteos acumulados (sin perdida aunque
    falten tramas: el siguiente conteo trae todo lo recorrido)."""
    nombre = "loco"

    def __init__(self, ruta, registro, odometria, puerto=None):
        super().__init__(ruta, registro, puerto)
        self.odometria = odometria
        self.conteos = None
        self.ref_rpm = [0] * 4
        self.pwm = [0] * 4
        self.flags = 0
        self._t_cmd = 0.0

    def trama(self, tipo, v, t_rx):
        if tipo != "L":
            return
        self.conteos = v[2:6]
        self.ref_rpm = v[6:10]
        self.pwm = v[10:14]
        self.flags = v[14]
        self.odometria.actualizar(self.conteos, v[1] / 1000.0)

    @property
    def armado(self):
        return bool(self.flags & P.L_ARMADO)

    @property
    def ir_frente(self):
        return bool(self.flags & P.L_IR_FRENTE) and not self.flags & P.L_IR_OFF

    def velocidad(self, vx, vy, wz):
        """vx, vy en m/s y wz en rad/s (marco robot). Se envian enteros mm/s y grados/s.
        Se aplica el piso de velocidad de rueda (piso_rueda)."""
        vx, vy, wz = piso_rueda(vx, vy, wz)
        self._t_cmd = time.monotonic()
        return self.enviar("V", round(vx * 1000), round(vy * 1000), round(wz * 57.29578))

    def parar(self):
        return self.enviar("X")


class Percepcion(Enlace):
    """Tramas T (TF-Luna, 100 Hz) y S (Sharp + IR trasero, 25 Hz) hacia la falda."""
    nombre = "perc"

    def __init__(self, ruta, registro, falda, puerto=None):
        super().__init__(ruta, registro, puerto)
        self.falda = falda
        self.ultimo_t = None
        self.ultimo_s = None
        self.ir_trasero = False
        self._t_keepalive = 0.0
        self._t_ultimo_t = 0.0

    def trama(self, tipo, v, t_rx):
        if tipo == "T":
            self.ultimo_t = v
            self._t_ultimo_t = time.monotonic()
            if not v[5] & (P.T_INVALIDA | P.T_SIN_ANGULO):
                self.falda.agregar_tf(v[2] / 100.0, CAL.tf_mm(v[3]) / 1000.0, t_rx)
        elif tipo == "S":
            self.ultimo_s = v
            self.ir_trasero = v[6] == 1
            izq, der = CAL.sharp_mm("izq", v[2], v[4]), CAL.sharp_mm("der", v[3], v[5])
            self.falda.agregar_sharp(izq / 1000.0, der / 1000.0, t_rx)

    def tf_frontal(self, max_edad_s=0.3, max_ang_deg=8.0):
        """Distancia [m] al frente de la ultima lectura valida del TF-Luna con el servo al frente, o None
        (sin lectura reciente, invalida o fuera del frente)."""
        v = self.ultimo_t
        if v is None or time.monotonic() - self._t_ultimo_t > max_edad_s:
            return None
        if v[5] & (P.T_INVALIDA | P.T_SIN_ANGULO) or abs(v[2] / 100.0) > max_ang_deg:
            return None
        d = CAL.tf_mm(v[3]) / 1000.0
        return d if d > 0.02 else None

    def barrer(self, amplitud=config.BARRIDO_AMPLITUD_DEG, vel=config.BARRIDO_VEL_DPS):
        return self.enviar("B", amplitud, vel)

    def fijar(self, angulo):
        return self.enviar("F", angulo)

    def keepalive(self):
        if time.monotonic() - self._t_keepalive >= config.PERIODO_KEEPALIVE_PERC_S:
            self._t_keepalive = time.monotonic()
            self.enviar("K")


# ---------------------------------------------------------------- armado del robot (antes en robot.py)
def construir(args, reg):
    """(odom, falda, loco, perc, vision) del robot real o del simulador sencillo (args.sim).
    args: sim, sin_camara, camara. robot_total.py usa esto para el robot real (su simulador es propio)."""
    from falda import Falda
    from odometria import Odometria
    odom = Odometria()
    falda = Falda(odom.pose_odom)
    if args.sim:
        import sim
        mundo = sim.Mundo(reg)
        loco = Locomocion(None, reg, odom, puerto=mundo.puerto_loco)
        perc = Percepcion(None, reg, falda, puerto=mundo.puerto_perc)
        vision = None if args.sin_camara else sim.VisionSim(mundo)
        mundo.iniciar(armar_en_s=1.0)
    else:
        rutas = {"LOCO": config.PUERTO_LOCO, "PERC": config.PUERTO_PERC}
        if None in rutas.values():
            encontrados = buscar_puertos()
            rutas = {k: v or encontrados.get(k) for k, v in rutas.items()}
        reg.evento("Puertos: %s" % rutas)
        if None in rutas.values():
            raise SystemExit("Falta un ESP32 (%s). Revisar USB o usar diagnostico.py puertos." % rutas)
        loco = Locomocion(rutas["LOCO"], reg, odom)
        perc = Percepcion(rutas["PERC"], reg, falda)
        vision = None
        if not args.sin_camara:
            from vision import Vision
            vision = Vision(reg, getattr(args, "camara", None)).iniciar()
    loco.iniciar()
    perc.iniciar()
    loco.enviar("Q", 1 if config.IR_FRENTE_HABILITADO else 0)
    return odom, falda, loco, perc, vision


def hilo_enter(loco):
    """Enter = armar / desarmar, igual que el boton del ESP32 (antes en buscar_conos.py)."""
    import sys
    for _ in sys.stdin:
        loco.enviar("A", 0 if loco.armado else 1)
