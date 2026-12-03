# Proyecto final: programa de la Raspberry Pi 5

Navegación, visión, odometría, diagnóstico y grabación de datos del robot. Esta es la versión con la que se completó la prueba final del 2 de diciembre de 2026. **Para correr las pruebas y calibraciones paso a paso: [`GUIA_PRUEBAS.md`](GUIA_PRUEBAS.md).** Los dos ESP32 son esclavos de la Pi por USB y no usan WiFi. El análisis completo y las decisiones están en [`../Documentos/Historial/Fase_final_analisis.md`](../Documentos/Historial/Fase_final_analisis.md).

```
                  power bank 5 V / 3 A (USB-C)
                             │
 Arducam USB ─────────▶ Raspberry Pi 5 ◀──── SSH por WiFi (laptop)
                        robot_total.py: calibrar | afuera | adentro | total (visión + falda + odometría + registro)
                ┌────────────┴─────────────┐
   USB 115200 ↕ V vx vy wz (20 Hz)           USB 115200 ↕ B / F / K
   L: conteos, ref, PWM, flags (50 Hz)       T: TF-Luna (100 Hz)  S: Sharp + IR trasero (25 Hz)
 ESP32 LOCOMOCIÓN (L1)                      ESP32 PERCEPCIÓN (L3)
 4 motores + encoders, PI + FF,             servo MG996R (barrido continuo), TF-Luna,
 botón de arranque/paro, KY-032 frontal     2 Sharp fijos, KY-032 trasero (opcional)
```

## Archivos

| Archivo | Qué hace |
|---|---|
| `ayuda.py` | Ayuda de todos los programas: `python3 ayuda.py` lista; `python3 ayuda.py PROGRAMA [SUBCOMANDO]` detalle; `-t` todo, `-o` opciones completas |
| `robot_total.py` | Programa de la prueba: `calibrar` (odometría por piso), `afuera`, `adentro`, `total`. Arranca con el botón |
| `arrancar.sh` / `detener.sh` | Prueba sin laptop: lanza `robot_total.py total` y lo relanza al terminar o al apretar el botón en marcha |
| `afuera.py`, `adentro.py` | Lógica de cada parte (adentro se apoya en `explorar_aula.py` y `cruzar_puertas.py`) |
| `mapa.py` | Croquis del enunciado como datos: puertas, ruta, inicio, fin, obstáculos fijos (`python3 mapa.py` lo dibuja) |
| `vision.py` | Cámara, conos (algoritmo de `Pruebas/Deteccion_Conos`) con posición en el piso y ArUco |
| `falda.py` | Matriz de ángulos y distancias con TF-Luna + Sharp, compensada con la odometría |
| `odometria.py` | Odometría Mecanum desde los conteos acumulados de los encoders |
| `enlaces.py`, `protocolo.py` | Puertos USB: identificación, hilos lectores, checksum, contadores de pérdida, reconexión |
| `registro.py` | Graba cada corrida en `registros/<fecha_hora>/` |
| `diagnostico.py` | `puertos`, `salud`, `monitor`, `teleop`, `servo`, `camara` |
| `calibrar.py` | `ff`, `pi`, `odometria`, `lag`, `sharp`, `camara`; cada una guarda su CSV |
| `exportar.py` | Pasa un registro a CSV por tipo de trama y escribe `resumen.txt` con las pérdidas; `--zip` para compartirlo |
| `sim.py` | Simulador de los dos ESP32 y la cámara para probar sin robot |
| `config.py`, `geometria_robot.py`, `config_conos.json` | Parámetros, geometría de sensores y rango de color de los conos |
| `pruebas/` | Pruebas sin robot: `python3 -m unittest discover pruebas` |

## Preparar la Pi (una sola vez)

Todo en la terminal de la Pi (SSH), dentro de `~/Robot_Movil_Autonomo`:

```bash
sudo apt install -y python3-opencv python3-serial python3-numpy
sudo usermod -aG dialout $USER                 # acceso a /dev/ttyUSB*; cerrar sesión y volver a entrar
echo "usb_max_current_enable=1" | sudo tee -a /boot/firmware/config.txt
sudo systemctl disable --now ModemManager 2>/dev/null   # si existe, abre los puertos y manda basura
sudo reboot
```

`usb_max_current_enable=1` es necesario: con una fuente de 5 V / 3 A la Pi 5 limita el USB a 600 mA en total, y la cámara, los dos ESP32 y los sensores que cuelgan de ellos rondan ese valor. Al pasarlo se reinician los USB y se pierden datos. Usen un cable USB-C corto y grueso hacia el power bank. Revisen con `python3 diagnostico.py salud` antes de cada prueba. Debe decir `throttled=0x0`.

OpenCV de apt (4.6 en Bookworm) sirve: `vision.py` usa la API de ArUco vieja o nueva según la versión.

## Uso

```bash
cd ~/Robot_Movil_Autonomo/Proyecto_Final
python3 ayuda.py                      # qué se puede correr aquí (ayuda.py diagnostico teleop = detalle)
python3 diagnostico.py puertos        # debe listar un LOCO y un PERC
python3 diagnostico.py monitor --barrer   # tasas, pérdidas, RPM, TF, Sharp, falda (Ctrl+C sale)
python3 diagnostico.py teleop         # mover con el teclado; r arma, espacio para
./arrancar.sh total ...               # la prueba: arranca con el botón (ver "Prueba final")
python3 robot_total.py total --sim    # en la laptop, sin robot
```

El botón del robot (en el ESP32 de locomoción) alterna **armado / desarmado**. Armar arranca la misión. Desarmar es el paro de emergencia: los motores se cortan en el ESP32 sin depender de la Pi, y al volver a armar la misión sigue donde iba. El LED del ESP32 de locomoción está encendido mientras está armado y parpadea rápido si hubo stall.

## Protocolo serial

115200 baud, líneas ASCII terminadas en `\n`, sufijo `*HH` = XOR de todos los bytes anteriores en hexadecimal. Las tramas que salen de los ESP32 siempre lo llevan. En los comandos es opcional, para poder escribirlos a mano en el monitor serial. Si el sufijo viene, se verifica. Las líneas que empiezan con `#` son texto para humanos. Cada tipo de trama lleva un número de secuencia propio, así que la Pi cuenta las tramas perdidas.

**Pi → locomoción**

| Comando | Efecto |
|---|---|
| `V,vx,vy,wz` | velocidades enteras en mm/s, mm/s y °/s; X adelante, Y izquierda, antihorario + (convención del enunciado). Sin `V` durante 500 ms el robot frena con rampa (watchdog) |
| `X` | parada inmediata |
| `A,1` / `A,0` | armar / desarmar (para pruebas; en la prueba lo hace el botón) |
| `P,p0,p1,p2,p3` | PWM en lazo abierto −255…255 por rueda (calibración de feedforward) |
| `Q,1` / `Q,0` | IR frontal habilitado / ignorado |
| `?` | responde `I,LOCO,<versión>` |

**Locomoción → Pi**

| Trama | Campos |
|---|---|
| `L` (50 Hz) | seq, ms, c0…c3 (conteos ×4 acumulados, + = rueda hacia adelante), r0…r3 (referencia RPM), p0…p3 (PWM con signo), flags |
| `D` (1 Hz) | seq, ms, lazo máx [µs], líneas RX malas, tramas TX descartadas, watchdogs, stalls |

flags de `L`: bit0 armado, bit1 IR frontal con obstáculo, bit2 parado por watchdog, bit3 stall, bit4 frenando, bit5 lazo abierto, bit6 IR frontal deshabilitado. Ruedas: 0 FL, 1 FR, 2 RL, 3 RR.

**Pi → percepción**

| Comando | Efecto |
|---|---|
| `B,amp,vel` | barrido continuo ±amp grados a vel °/s (`B,60,150` por defecto). `amp` = 0 lo deja fijo al centro |
| `F,ang` | mantener un ángulo fijo |
| `R` | quitar la señal del servo |
| `Z,lag_ccw,lag_cw` | retardo del servo por sentido, en ms (lo mide `calibrar.py lag`) |
| `K` | keepalive. Si pasan 3 s sin ninguna línea, el cabezal vuelve al centro y se detiene |
| `?` | responde `I,PERC,<versión>` |

**Percepción → Pi**

| Trama | Campos |
|---|---|
| `T` (100 Hz) | seq, ms de la medición, ángulo estimado [centésimas de grado, + izquierda], distancia [mm], amplitud, flags (bit0 inválida, bit1 cerca del extremo del barrido, bit2 barriendo, bit3 sin ángulo) |
| `S` (25 Hz) | seq, ms, Sharp izq [mm], der [mm], izq [mV], der [mV], IR trasero (1 = obstáculo). 0 mm = nada entre 100 y 800 mm |
| `D` (1 Hz) | seq, ms, lazo máx [µs], RX malas, TX descartadas, errores I2C, lecturas TF válidas en el último segundo, modo (0 sin señal, 1 fijo, 2 barrido) |

Carga del enlace: ~5 kB/s cada uno, ~45 % de 115200 baud (se bajó de 230400 porque corrompía bytes en percepción). Si el buffer de salida del ESP32 se llena, la trama se descarta entera y se cuenta, y el lazo de control nunca espera al USB.

## Pinout final

### ESP32 de locomoción (sin cambios respecto al cableado verificado el 9 nov)

| Rueda | EN (PWM) | IN1 | IN2 | Encoder A | Encoder B |
|---|---|---|---|---|---|
| FL | 13 | 14 | 27 | 15 | 35 |
| FR | 23 | 22 | 21 | 32 | 33 |
| RL | 17 | 16 | 4 | 25 | 26 |
| RR | 19 | 18 | 5 | 36 (VP) | 39 (VN) |

| Señal | GPIO | Notas |
|---|---|---|
| Botón arranque/paro | 12 | a GND, `INPUT_PULLUP`. No agregar pull-up externo (pin de arranque: debe estar en LOW al encender) |
| KY-032 frontal OUT | 34 | VCC a **3.3 V**, LOW = obstáculo. Si no está conectado: `IR_FRENTE_HABILITADO = False` en `config.py` |
| LED de estado | 2 | integrado |
| USB a la Pi | 1 / 3 | UART0 |

Encoders a 3.3 V. Queda libre solo GPIO0 (pin de arranque, no usar). No conviene recablear a 9 días de la prueba: está verificado y usa 23 de los 24 GPIO disponibles. Sin WiFi, GPIO36/39 quedan a salvo del error de silicio del ESP32 que mete pulsos falsos en esos pines con el radio o el ADC1 encendidos. Por eso este ESP32 nunca debe usar WiFi ni `analogRead`.

### ESP32 de percepción

| Señal | GPIO | Notas |
|---|---|---|
| Sharp izquierdo Vo | 34 | ADC1, 11 dB, mediana de 5 lecturas |
| Sharp derecho Vo | 35 | ADC1 |
| TF-Luna SDA (pin 2) / SCL (pin 3) | 21 / 22 | I2C a 400 kHz, dirección 0x10 |
| TF-Luna pin 5 | GND | modo I2C |
| TF-Luna pin 6 | 27 | *data ready*: la medición se lee cuando sube, sin perder ni repetir tramas |
| Servo MG996R, señal | 25 | 50 Hz. Alimentación propia, **nunca** del ESP32 ni de la Pi. GND común |
| KY-032 trasero OUT (opcional) | 32 | pull-up interno: si no está conectado se lee "libre". VCC a 3.3 V |
| LED | 2 | encendido = barriendo; parpadeo = sin enlace con la Pi |

Libres para lo que haga falta: 4, 5, 13, 14, 16–19, 23, 26, 33.

### Alimentación

| Carga | Fuente |
|---|---|
| Raspberry Pi 5 | power bank 5 V / 3 A por USB-C (`usb_max_current_enable=1`) |
| Cámara, ESP32 ×2 y sus sensores (TF-Luna, Sharp, KY-032, encoders) | USB de la Pi |
| Motores | 2 × 18650 (7.4 V, 3000 mAh) → 2 drivers L298N |
| Servo | buck XL4005 ajustado a **6.0 V** desde las 2 × 18650 (instalado el 25 nov). Ajustar el voltaje con multímetro **antes** de conectar el servo, poner 1000 µF en el conector del servo y unir su GND al común. Con la batería baja (< ~7 V) el buck no alcanza a dar 6 V en los picos: cargar las 18650 antes de las pruebas |

Todos los GND unidos.

## Registro de datos

Cada `robot_total.py`, `diagnostico.py monitor/teleop` y `calibrar.py` crea `registros/AAAAMMDD_HHMMSS/` con:

- `crudo_loco.txt` y `crudo_perc.txt`: cada línea del USB, en ambos sentidos, con el tiempo de la Pi. Con esto se reconstruye todo lo demás (odometría con otro radio, otra fusión, etc.).
- `nav.csv` a 10 Hz: estado, objetivo, pose mundo y odom, comando, pasillo libre, conos, puerta y ArUco vistos, IR, armado.
- `eventos.txt`: transiciones, puertas vistas y cruzadas con la corrección de pose, avisos de los ESP32 y estadísticas de los enlaces al final.
- `fotos/`: una foto cada 2 s y al ver una puerta o el ArUco.

Una corrida de 5 min ocupa ~10 MB. Para traerlas a la laptop: `scp -r fede@robo-pi-5.local:~/Robot_Movil_Autonomo/Proyecto_Final/registros/<carpeta> .`

## Prueba final

La prueba se lanza en la Pi sin laptop. Los parámetros de la corrida exitosa del 2 dic (registro `20261202_145730`) fueron tramos 3.2, 6.3 y 2.7 m, ajuste de giros −5° y −20° y giro inicial de +60° al entrar al aula:

```bash
nohup ./arrancar.sh total --tramos 3.2,6.3,2.7 --ajuste-giros=-5,-20 --giro-inicial 60 > arranque.log 2>&1 &
```

El robot espera el botón; el botón en marcha corta la corrida y el programa se reinicia solo. Al terminar: `./detener.sh` y `python3 exportar_corrida.py` (zip con resumen, video anotado y hoja de contactos).

- **Afuera** (`afuera.py`): tres tramos medidos en sitio con giros de −90° y +90°; cada metro se detiene, mira la puerta o un cono y corrige la recta y el rumbo.
- **Adentro** (`adentro.py`, sobre `explorar_aula.py` y `cruzar_puertas.py`): gira +60°, explora hasta ver P4, se alinea y cruza; gira −60° y repite con P5; luego estaciona frente al ArUco (TF-Luna a 0.30 m) y hace la maniobra final.
- Calibraciones usadas: `calibracion_odometria.json` (piso `afuera`) y `calibracion.json` (Sharp y TF-Luna), ambas en git.

El paso a paso de calibraciones está en [`GUIA_PRUEBAS.md`](GUIA_PRUEBAS.md) y la historia de cada prueba en [`../Documentos/Historial/Bitacora_pruebas.md`](../Documentos/Historial/Bitacora_pruebas.md).
