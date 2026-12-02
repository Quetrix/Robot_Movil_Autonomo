# Estado del robot — documento de traspaso

**Última actualización:** 2 dic 2026, 10:20 (estacionar frente al ArUco); antes 1 dic 22:30 (todo en `main`; [secuencia del día de la prueba](#secuencia-del-día-de-la-prueba-2-dic-f3-03); arranque con botón con `arrancar.sh`). Traspaso de la noche: [`TRASPASO_1DIC.md`](TRASPASO_1DIC.md) (rama `1Diciembre`). **Prueba:** miércoles 2 dic, 8:30, F3-03. **Informe y video:** antes del viernes 4 dic, 7:30.

Este archivo es el punto de partida para cualquiera del equipo que trabaje con el robot. Dice qué funciona, qué falta, cómo conectarse y qué cuidar. **Cada prueba o cambio se anota aquí** (ver [cómo mantenerlo](#cómo-mantener-este-documento)). El paso a paso de cada prueba está en [`Proyecto_Final/GUIA_PRUEBAS.md`](Proyecto_Final/GUIA_PRUEBAS.md); la arquitectura, el protocolo y el pinout, en [`Proyecto_Final/README.md`](Proyecto_Final/README.md).

**Resumen:** los enlaces USB, la alimentación, el barrido del TF-Luna y el control de las ruedas (con el robot levantado) están verificados. En el piso: detección de conos en la Pi funcionando, radio de rueda calibrado y Sharp/TF calibrados (30 nov). El giro en el sitio no arrancaba a baja velocidad: se subieron los pisos de velocidad. Falta `L_GEOM`, la cámara en el lugar de la prueba y las corridas de navegación (`cruzar_puertas.py` para practicar puertas en cualquier lugar). El cable del servo es intermitente; hay un plan B con sensores fijos que se activa con una línea. Para el exterior hay un respaldo de emergencia: `recorrido_manual.py` (se maneja desde la laptop con PWM directo, se graba y el robot repite el PWM con corrección por odometría), probado solo en simulación.

---

## Secuencia del día de la prueba (2 dic, F3-03)

Todo desde `~/Robot_Movil_Autonomo/Proyecto_Final` en la Pi, rama `main`. Lo que se calibra en el sitio se sube a git **desde la Pi** (paso 7).

**0. Hoy en la noche (una vez).**
- Cargar las 2×18650, el power bank y la laptop. Llevar cinta métrica y cinta de papel.
- Guardar los perfiles de color de hoy, que solo están en la Pi: `cp ~/pruebas-1dic/Proyecto_Final/config_conos.json ~/config_conos_1dic.json`.
- Pasar a `main` (pasos 1 y 2) y subir esos perfiles como respaldo: `cp ~/config_conos_1dic.json Proyecto_Final/config_conos.json && git add Proyecto_Final/config_conos.json && git commit -m "perfiles de color del 1 dic" && git push`.

**1. Encender y conectarse.** Encender el robot (botón de las 18650 y power bank). `ssh fede@robo-pi-5.local`. `python3 diagnostico.py puertos` (deben salir LOCO y PERC) y `python3 diagnostico.py salud` (`throttled=0x0`).

**2. Código.**
```
cd ~/Robot_Movil_Autonomo
mv Proyecto_Final/calibracion.json Proyecto_Final/calibracion.json.bak 2>/dev/null
mv Proyecto_Final/calibracion_odometria.json Proyecto_Final/calibracion_odometria.json.bak 2>/dev/null
git checkout main && git pull
cd Proyecto_Final && python3 -m unittest discover pruebas     # todo OK
```

**3. Medir el recorrido de afuera** con cinta (anotar en la tabla de abajo). Tramo 1 = inicio → punto donde gira a la derecha (al centro del pasillo). Tramo 2 = ese giro → punto donde gira a la izquierda frente a P3. Tramo 3 = de ahí hasta ~0.4 m pasando P3. Anotar también la distancia del centro de P1 al primer giro (sirve para `--tras-puerta`). Revisar que los dos giros sean de ~90°.

| Medida | Croquis (actual) | Medido |
|---|---|---|
| Tramo 1 (inicio → giro derecha) | 3.5 m | |
| Centro de P1 → giro derecha | — | |
| Tramo 2 (giro → giro izquierda) | 6.3 m | |
| Tramo 3 (giro → 0.4 m pasando P3) | 1.7 m | |

**4. Colores** (con la luz real; repetir si cambia mucho el sol). `python3 ver_camara.py --perfil afuera` y abrir `http://robo-pi-5.local:8080`. Con el robot frente a P1 o P2 a 1–3 m: "1. Empezar de cero" → recuadro sobre un cono → "2. Auto" → recuadro sobre cada cono que falte → línea verde con PUERTA → "3. Guardar". Calibrar `afuera` en P2 **con la máquina de Red Bull en el cuadro** y revisar que el toro no salga como cono (si sale, subir el umbral). Repetir dentro del aula con `--perfil adentro` mirando P4. Ctrl+C.

**4b. ArUco y obstáculos en el aula (5 min).**
- ArUco: con `ver_camara.py --perfil adentro` mirando el marcador de la pared, el visor debe dibujarlo con **ID 1** (el programa acepta solo el 1). Medir con regla el lado del cuadro negro: debe ser 10 cm (`ARUCO_LADO_M`); si no, avisar.
- Obstáculos: `python3 diagnostico.py monitor`, poner una caja de la prueba a 0.5 m al frente y después a 45° a cada lado. El TF-Luna (haz a 15.6 cm del piso) y los Sharp tienen que marcarla. Si una caja baja (15–20 cm) no aparece, pedir al profesor obstáculos más altos (~25 cm o más; la altura se ajusta por equipo). Si no se puede, el IR frontal del firmware frena el avance, pero cerca de la puerta la navegación lo ignora y el robot sale por atasco (ESCAPAR).

**5. Odometría en el concreto de afuera** (recta libre de 2.5 m y espacio para girar): `python3 robot_total.py calibrar --piso afuera --vel 0.30`. Marcar con cinta y responder lo que pide: distancias **en cm** (número solo, p. ej. `201.5`; también sirve `2.015m`), también en la validación (el 1 dic se guardó 0.01 m por escribir 1). Medir el desvío lateral al final del avance (Afuera lo compensa; hoy está sin medir). Guardar. Si sobra tiempo, `--piso aula` en el piso del aula (Adentro lo usa al entrar).

**6. Corridas de prueba** (con la laptop; Enter o el botón arrancan/paran):
- Afuera sola: `python3 robot_total.py afuera --tramos T1,T2,T3`. Exportar (`python3 exportar_corrida.py`) y revisar que las correcciones sean de pocos cm.
- Adentro sola (robot 0.4 m pasando P3, mirando hacia adentro): `python3 robot_total.py adentro`. Si después del giro inicial no ve P4, ajustar `--giro-inicial` (72); si tras P4 no ve P5, `--giro-p4` (−60).
- Completa: `python3 robot_total.py total --tramos T1,T2,T3` (más `--giro-inicial G` y `--adentro "--giro-p4 G4"` si se cambiaron).

**7. Subir lo calibrado** (desde la Pi): `git add Proyecto_Final/config_conos.json Proyecto_Final/calibracion_odometria.json && git commit -m "calibracion en sitio 2 dic" && git push`.

**8. Prueba oficial (sin laptop).**
```
nohup ./arrancar.sh total --tramos T1,T2,T3 > arranque.log 2>&1 &
tail -f arranque.log      # opcional; Ctrl+C sale del tail, el robot sigue esperando
```
- Poner el robot en el inicio y apretar el **BOTÓN**: hace afuera y luego adentro, y para frente al ArUco (TF-Luna < 0.30 m).
- **BOTÓN con el robot en marcha** = para y corta la corrida. El programa se reinicia solo (~5 s; esperar a que `arranque.log` diga "esperando el BOTON" antes de apretar de nuevo). Volver a ponerlo en el inicio y apretar: empieza de cero.
- Al terminar: `./detener.sh` y `python3 exportar_corrida.py` (la última corrida).

**Si algo falla en el sitio:**
- Para afuera sin motivo (TF-Luna con sol): agregar `--sin-obstaculos`. Afuera no hay obstáculos; pierde también el centrado en marcha y el retroceso cuando se pasa de una puerta.
- No reconoce el ArUco (acepta solo el ID 1, el de la foto de la pared): `--adentro "--aruco-id -1"` acepta cualquiera (con riesgo de falsos, como los "id 0" del 1 dic).
- Adentro se traba en ALINEAR o REUBICAR: `--adentro "--sin-reubicar"`. Último recurso: `--holonomico`, pero el robot no se desplaza de lado.
- El FOV (60°) se deja como está: las distancias y las puertas salen bien en todas las corridas del 1 dic.

---

## Checklist

Marcas: ✅ hecho y verificado · 🟡 hecho sin verificar · ⬜ pendiente · ⛔ bloqueado por información externa.

### Enlaces, alimentación y Pi
- ✅ Los dos ESP32 por USB a la Pi, 115200 baud, sin WiFi. 0 tramas perdidas en todas las corridas del 26 nov.
- ✅ `usb_max_current_enable=1` en la Pi; `diagnostico.py salud` → `throttled=0x0` con todo conectado.
- ✅ Prueba de esfuerzo (sección 3 de la guía): `teleop` 4.3 min, servo barriendo y motores girando, sin pérdidas ni reinicios.
- ⬜ Instalar el script de red de respaldo en la Pi (ver [Red de la Pi](#red-de-la-pi-y-ssh)) y comprobarlo en dos lugares: uno con red conocida y otro sin ella.
- 🟡 Arranque sin laptop: `nohup ./arrancar.sh total ... > arranque.log 2>&1 &` (1 dic, 22:30). El botón arranca; el botón en marcha corta y reinicia. Probado en simulación; falta en el robot.

### Locomoción
- ✅ Firmware `loco-final-1.1` cargado: feedforward remedido con 2×18650 e impulso de arranque.
- ✅ 5.1 Feedforward (robot levantado). Seguimiento ±2 RPM de 16 a 100 RPM, ambos sentidos.
- ⬜ 5.2 Verificación del PI **en el piso** (`calibrar.py pi`). Puede pedir más impulso de arranque o subir `I_TERM_MAX`.
- 🟡 **Adentro** con `robot_total.py adentro` / `total` (1 dic, rama `1Diciembre`): giro 72 izquierda, P4, P5, ArUco con paro por TF a 0.30 m. Probado por el equipo el 1 dic (cruza P4; EVITAR/ALINEAR se trababan porque el lateral no arranca). 21:30: todo Adentro sin lateral (desvío, ALINEAR diferencial, REUBICAR); simulado con el lateral bloqueado, falta en el robot.
- ⬜ **Afuera** con `robot_total.py afuera` (1 dic, rama `1Diciembre`): 3.5 m → derecha → 6.3 m → izquierda → 2.0 m por odometría calibrada, mirando cada 1 m la puerta (o un cono) para corregir. Probado en simulación (cruza P1, P2 y P3 por el centro, 0 choques) y con 15 tests; falta en el robot. Pendiente: medir dónde girar respecto de P1 y cuánto entrar después de P3 (`--tras-puerta`).
- ⬜ Calibración de odometría **por piso** con `robot_total.py calibrar` (1 dic, rama `1Diciembre`): avance 2 m (y 1 m), giro 90° a la derecha y a la izquierda por separado, validación y guardado en `calibracion_odometria.json`. Corrido afuera el 1 dic 17:18 (radio 0.03049, `l_der` 0.184, `l_izq` 0.173, 0.30 m/s); `calibracion_odometria.json` **en git desde el 1 dic**. La validación guardada tiene `real_m` 0.01 (mal escrito, se guardó igual); no se usa para navegar. Falta el piso `aula` (Adentro usa el de afuera).
- 🟡 5.3 Odometría (`calibrar.py odometria`): `RADIO_RUEDA = 0.0306` (30 nov, en `config.py`). Falta `L_GEOM`: a 45 y 60 °/s el giro no completó media vuelta; repetir con el nuevo valor por defecto (120 °/s, se aborta solo si el robot no se mueve en 2 s). Después, `RADIO` y `L_GEOM` en `locomocion.ino` (difieren > 5 %) y recargar.
- 🟡 Pisos de velocidad de rueda en la Pi (`enlaces.piso_rueda`, se aplican a todo comando): `V_RUEDA_MIN = 0.15` m/s (~47 RPM) para avanzar y `V_RUEDA_MIN_GIRO = 0.30` m/s (~94 RPM, 115 °/s) cuando el comando es sobre todo giro. Probado en simulación; falta verificar en el piso que el giro arranca. Si no, subir `V_RUEDA_MIN_GIRO` o `I_TERM_MAX` en `locomocion.ino`.
- ⬜ Desvío lateral en recta: en los 2 m de la odometría se fue ligeramente a la derecha (sin medir cuánto).
- 🟡 KY-032 frontal conectado (GPIO34) y habilitado; no se ha probado frenando en el piso.

### Percepción
- ✅ Firmware `perc-final-1.3` cargado. TF-Luna a 102 Hz con el servo barriendo (antes 25 Hz; ver bitácora).
- ✅ 5.4 Anclas del servo: centro 1445 µs, ±60° en 1112/1778 µs. Coincide con las marcas de la placa.
- ⬜ 5.5 Lag del barrido (`calibrar.py lag`).
- 🟡 5.6 Sharp y TF-Luna calibrados (`calibrar_sensores.py`, 29 nov 18:23): `Proyecto_Final/calibracion.json`, **en git desde el 1 dic** (rama `1Diciembre`); `enlaces.py` lo aplica si existe. Sharp izquierdo con ajuste pobre (RMS 56 mm, contra 6 mm el derecho): recalibrarlo si hay tiempo.
- ⬜ 5.7 Ángulo real de los Sharp (están a 45° nominal).
- ⬜ Arreglar el cable del servo (conector triple + 3 jumpers, falla con algunas flexiones). Mientras tanto, ver [plan B](#plan-b-sensores-fijos).
- ⬜ KY-032 trasero: montado, sin conectar; es opcional.

### Cámara y visión
- ✅ Detección de conos probada en Windows; detección del ArUco de la prueba verificada con una foto (`DICT_ARUCO_ORIGINAL`, ID 1).
- 🟡 Cámara a 12° hacia abajo, lente a 222 mm del piso (medido 25 nov).
- ✅ Detección de conos en la Pi (30 nov, visor `ver_camara.py` a ~14 fps): conos y distancias correctos con los conos de práctica.
- 🟡 HSV calibrado el 30 nov fuera del lugar de la prueba: H 142–25, S ≥ 95, V ≥ 248. Funciona con mucha luz, pero V ≥ 248 es frágil; recalibrar en F3-03 con el visor.
- 🟡 Método de color **naranja** (1 dic, rama `1Diciembre`): canal R − máx(G,B) + forma de triángulo. En 4 fotos de celular del lugar real (pasillo y F3-03): 8/8 conos y 0 falsos, contra 6/8 y 4 falsos con la caja HSV. Falta calibrar los perfiles `afuera` y `adentro` con la cámara del robot en el sitio (visor: "1. Empezar de cero" ya usa este método) y verificar en el robot.
- ⬜ 5.8 FOV real de la cámara e inclinación (`calibrar.py camara`).
- ⬜ Detección del ArUco en la Pi.

### Navegación y prueba final
- ✅ Simulador: completa la ruta con barrido y con sensores fijos (una corrida de cada uno; el simulador es idealizado).
- ⬜ Exploración en interiores con `explorar_aula.py` (perfil `aula_prueba`, sin visor, TF-Luna barriendo): diagrama Buscar → Barrido ±90° → Acercarse (puerta o cono) → Atravesar → Avanzar, con EVITAR. Probado solo en simulación.
- ⬜ Prueba de puertas en el robot con `cruzar_puertas.py` (sin croquis, sin obstáculos). En simulación cruza 3 puertas seguidas con ruido de cámara, ±5 % de error de odometría y 0–0.3 s de retardo de cámara.
- ⬜ Respaldo del exterior con `recorrido_manual.py`: marcar con cinta la pose de inicio; grabar ≥ 3 pasadas manejando desde la laptop hasta P3 (lazo abierto, buscar la potencia que arranca todas las ruedas en cada movimiento); ajustar; correr y medir el error al final con cinta métrica. Si se queda corto, `--escala-pwm 1.1`. Probado solo en simulación. No enlazado con `robot.py`.
- ⬜ Repetir P1→P2 con el cambio de 18:30 (curva con presupuesto de rueda, `V_CRUCERO_AFUERA`, par de conos según croquis) y verificar que no deriva a la cuneta.
- ⬜ Corridas reales por tramos con `robot.py`: recta con una puerta, una puerta con obstáculo, estacionar en el ArUco.
- ⛔ Posiciones reales de las puertas en `mapa.py`: el croquis no está a escala y todo lo que no tiene cota está ESTIMADO.
- ⛔ Lado real del ArUco (`ARUCO_LADO_M` = 0.10, estimado de la foto), su altura y si está en pared o en piso.
- ⬜ `D_ESTACIONAR` (distancia final al marcador, 0.25 m) según dónde quede el marcador.

### Entrega
- ⬜ Informe IEEE (≤ 6 páginas): diagrama físico con dimensiones, diagrama eléctrico y lista de componentes, ecuaciones cinemáticas, diagrama de estados, visión, resultados experimentales (navegación, error de odometría, precisión de llegada).
- ⬜ Video.

---

## Configuración activa

| Qué | Valor | Dónde |
|---|---|---|
| Firmware locomoción | `loco-final-1.1` | `Avance_1_Locomocion/locomocion/locomocion.ino` |
| Firmware percepción | `perc-final-1.3` | `Avance_2_Percepcion/percepcion/percepcion.ino` |
| Enlace serie | 115200 baud, ESP32 a 80 MHz | firmwares y `config.py` |
| Puertos USB de la Pi | LOCO en el USB 2.0 **inferior**, PERC en el USB 2.0 **superior**, cámara en USB 3.0 | `config.py` (`PUERTO_LOCO`, `PUERTO_PERC`) |
| Barrido del TF-Luna | ±60° a 150 °/s (`BARRIDO_AMPLITUD_DEG = 60`) | `config.py` |
| Servo | centro 1445 µs, −60° = 1112 µs, +60° = 1778 µs; límite de firmware ±60° | `percepcion.ino` |
| PWM del servo | MCPWM (no LEDC: `ledcWrite` bloqueaba 37 ms) | `percepcion.ino` |
| Sharp | fijos a ±45° hacia afuera | `geometria_robot.py` |
| Cámara | 640×480, 12° hacia abajo, lente a 222 mm | `config.py`, `geometria_robot.py` |
| Conos | 23.5 cm de alto (medido), puertas de 50 cm entre centros (enunciado) | `config.py`, `config_conos.json` |
| Conos de práctica | 18.5 cm de alto (generatriz 19 cm, Ø base 11.5 cm, Ø punta 2.7 cm): usar `--alto-cono 0.185` | argumento de `cruzar_puertas.py` |
| Color de conos | HSV 142–25 / S ≥ 95 / V ≥ 248 (30 nov, no en el lugar de la prueba) | `config_conos.json` (lo escribe el visor) |
| ArUco | `DICT_ARUCO_ORIGINAL`, ID 1, lado ~0.10 m (estimado) | `config.py` |
| Rueda / geometría | Pi: radio 0.0306 m (calibrado), L = 0.15 m (sin calibrar). Firmware: aún 0.029 / 0.15 | `config.py` y `locomocion.ino` |
| Velocidades | crucero 0.20 m/s, cruce 0.15, aproximación 0.15, giro máx. 120 °/s, rueda máx. 120 RPM | `config.py` |
| Pisos de velocidad | rueda ≥ 0.15 m/s (~47 RPM) al avanzar, ≥ 0.30 m/s (~94 RPM) al girar; comandos menores se escalan | `config.py` (`V_RUEDA_MIN`, `V_RUEDA_MIN_GIRO`) |
| Feedforward | curva de mantenimiento 95..255 PWM + impulso de arranque por rueda | `locomocion.ino` |

### Plan C: exterior por recorrido grabado

Si afuera el robot no se mueve bien solo (baja potencia, ruedas que no arrancan en ciertos movimientos) o fallan la cámara o la búsqueda de conos, se usa `recorrido_manual.py`. Se maneja el robot desde la laptop por SSH con PWM directo (sin PI), ajustando la potencia hasta que arranquen todas las ruedas. Se graban el PWM aplicado, la odometría y los sensores, y el robot repite la mejor pasada: el mismo PWM en el tiempo más una corrección por odometría. La pose de inicio se marca con cinta (posición y rumbo). Las pasadas quedan en `Proyecto_Final/recorridos/` de la Pi (no se suben a git). Termina detenido al final de lo grabado; falta enlazarlo con `robot.py`.

### Plan B: sensores fijos

Si el servo falla: fijar el soporte del TF-Luna mirando al frente (con tornillo o cinta, que no dependa del servo) y poner `BARRIDO_AMPLITUD_DEG = 0` en `config.py`. La Pi manda `B,0,…`, el firmware queda fijo en 0° y la falda usa el TF-Luna como un rayo al frente. No hay que tocar firmware. En el simulador la ruta se completa igual. Riesgo: el estado EVITAR se desplaza a ±60°, donde solo ve el Sharp de 45° (hasta ~0.8 m). Si en la pista esquiva mal, hay que ajustar `navegacion.py`.

---

## Conexión y arranque

### Encender el robot
1. Robot **levantado** (sobre una caja) si se van a mover las ruedas en una prueba de banco.
2. Power bank a la Pi (USB-C). Esperar ~1 min a que arranque y se conecte a la red (ver abajo).
3. Los dos ESP32 y la cámara ya van en los USB de la Pi. **No intercambiar** LOCO (inferior) y PERC (superior).
4. Conectar el JST de las 2×18650 (motores y buck del servo) solo cuando se vaya a usar. Se desconecta para programar o cuando no se usa.
5. El botón arma y desarma (paro de emergencia). En las pruebas por SSH también se arma con `r` en `teleop`.

### Red de la Pi y SSH

La Pi (usuario `fede`, nombre `robo-pi-5`) usa NetworkManager. Al arrancar intenta las redes WiFi guardadas, en orden de prioridad. Si no encuentra ninguna, levanta su propio hotspot `Robot-MT9005`. Las claves se pasan por privado, no están en el repo.

**Entrar por SSH** desde PowerShell en la laptop:

| La Pi está en… | Comando |
|---|---|
| la misma red que la laptop | `ssh fede@robo-pi-5.local` (si el nombre no resuelve, usar la IP: ver abajo) |
| su hotspot `Robot-MT9005` | conectar la laptop a `Robot-MT9005` y `ssh fede@192.168.50.1` (sin internet) |
| wTEC u otra red institucional | puede que la laptop no vea a la Pi (aislamiento de clientes, mDNS bloqueado). Usar la IP o Tailscale si está instalado (`tailscale status` en la Pi) |

Para saber la IP o la red actual, en la Pi: `hostname -I` y `nmcli -t -f NAME,DEVICE con show --active`. Sin SSH, conectar monitor (micro-HDMI) y teclado.

**Agregar una red propia** (en la Pi, por SSH o con monitor):
```bash
sudo nmcli dev wifi list                                      # redes visibles
sudo nmcli dev wifi connect "NOMBRE_RED" password "CLAVE"     # se guarda y queda con autoconexión
sudo nmcli con modify "NOMBRE_RED" connection.autoconnect-priority 50
nmcli -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY con show  # revisar
```
Correrlo conectado por SSH desde **otra** red corta la sesión, porque la Pi tiene un solo radio WiFi. Hacerlo con monitor, o estando ya en esa red.

**Hotspot solo como respaldo** (una vez, en la Pi; pendiente de instalar):
```bash
cd ~/Robot_Movil_Autonomo && git pull
sudo cp Proyecto_Final/sistema/red_respaldo.sh /usr/local/bin/
sudo cp Proyecto_Final/sistema/red-respaldo.service /etc/systemd/system/
sudo nmcli con modify robot-ap connection.autoconnect no
sudo systemctl daemon-reload && sudo systemctl enable red-respaldo.service
```
Con esto, al arrancar la Pi espera hasta 60 s a conectarse a alguna red guardada. Si lo logra, queda con internet y sin hotspot. Si no, levanta `robot-ap`. Una vez en hotspot no vuelve a buscar redes hasta reiniciar. Para volver antes: `sudo nmcli con up "NOMBRE_RED"`. Para ver qué decidió al arrancar: `journalctl -t red-respaldo -b`.

Para forzar el hotspot aunque haya red: `sudo nmcli con up robot-ap`. Si en algún momento se quiere el hotspot siempre, deshacer con `sudo systemctl disable red-respaldo.service` y `sudo nmcli con modify robot-ap connection.autoconnect yes`.

### Actualizar el código
- **Laptop:** GitHub Desktop → rama `main` → Fetch origin → Pull.
- **Pi:** `cd ~/Robot_Movil_Autonomo && git pull`.
- **Firmware:** Arduino IDE, placa "ESP32 Dev Module" (core esp32 3.x), ESP32 conectado a la laptop. Al terminar, de vuelta al mismo USB de la Pi. Comprobar la versión: en el Monitor Serie a 115200, escribir `?`; responde `I,LOCO,loco-final-…` o `I,PERC,perc-final-…`. En la Pi también queda en `crudo_*.txt` de cada registro.

### Comandos de uso diario (en la Pi, carpeta `~/Robot_Movil_Autonomo/Proyecto_Final`)

| Comando | Para qué |
|---|---|
| `python3 ayuda.py` | lista de programas y subcomandos; `ayuda.py PROGRAMA [SUBCOMANDO]` detalle, `-t` todo, `-o` todas las opciones. Atajo `ayuda`: `echo "alias ayuda='python3 ~/Robot_Movil_Autonomo/Proyecto_Final/ayuda.py'" >> ~/.bashrc && source ~/.bashrc` |
| `python3 diagnostico.py salud` | temperatura y alimentación (`throttled=0x0` es lo correcto) |
| `python3 diagnostico.py puertos` | qué ESP32 hay en cada USB |
| `python3 diagnostico.py monitor --barrer` | enlaces, TF, Sharp y odometría en vivo; Ctrl+C sale |
| `python3 diagnostico.py teleop` | manejar con el teclado (`r` arma, `w/s/a/d/q/e` suman velocidad, espacio frena, `z` sale) |
| `python3 diagnostico.py servo F 30` | mantener el servo en un ángulo (Ctrl+C sale) |
| `python3 diagnostico.py camara` | fps, conos y ArUco detectados; guarda fotos |
| `python3 exportar.py --zip` | convierte el último registro a CSV + `resumen.txt` y lo comprime |
| `python3 cruzar_puertas.py --alto-cono 0.185` | prueba genérica en cualquier lugar: busca una puerta, la cruza, busca la siguiente adelante o a los lados (±100°) y se detiene si no hay más. Visor en `:8080` |
| `python3 robot.py` | programa de la prueba: espera el botón |
| `python3 robot.py --sim` | simulador completo en cualquier PC |
| `python3 recorrido_manual.py` | respaldo del exterior: menú grabar (teleop con PWM directo) / ajustar / correr / listar / borrar / terminar. Teclas: `python3 ayuda.py recorrido grabar` |

Para copiar un zip a la laptop (PowerShell): `scp fede@<IP o robo-pi-5.local>:~/Robot_Movil_Autonomo/Proyecto_Final/registros/<carpeta>.zip $HOME\Downloads\`.

---

## Cuidados y fallos conocidos

- **Abrir el puerto reinicia el ESP32.** Cada programa que se conecta reinicia la placa (~0.6 s de arranque): el servo queda sin señal y se pierde cualquier ajuste mandado por comando (`Z`, `F`). Los valores permanentes van en el firmware.
- **Un programa por puerto.** Cerrar el Monitor Serie del Arduino IDE antes de correr scripts; `monitor`, `teleop` y `calibrar` no pueden correr a la vez.
- **Salir con `z` en `teleop`.** Ctrl+C también detiene y guarda, pero imprime una traza `KeyboardInterrupt` (inofensiva).
- **Las "líneas malas" del primer segundo** en `resumen.txt` son basura del arranque del ESP32. Solo preocupan si aparecen después.
- **Cable del servo intermitente.** Antes de una corrida, mover el cabezal a mano por todo el recorrido con el monitor abierto y verificar que el servo responde. GND del servo directo al OUT− del buck; un solo cable OUT− → GND del ESP32.
- **Buck del servo a 6.0 V.** Con las 18650 por debajo de ~7 V no alcanza en los picos. Cargar las baterías antes de las pruebas.
- **El servo tiene una zona muerta de ~±2°** (de −9° a −12° de las anclas viejas no se movía). El lag por sentido (5.5) absorbe parte.
- **Feedforward medido con el robot levantado y las baterías cargadas.** En el piso o con la batería baja, el impulso de arranque puede no alcanzar. Si una rueda se queda trabada, es lo primero que hay que revisar (ver la bitácora del 26 nov).
- **El límite de ±60° del servo es del firmware** (`SERVO_LIMITE_DEG`). Pedir 70° deja el servo en 60°.
- **Enunciado:** el robot no puede quedarse más de 1 min sin avanzar; `T_SIN_AVANCE_S = 30` fuerza una evasión antes.
- **El repo es público.** No subir claves, IPs de casa ni datos personales.

---

## Datos de la pista

Del enunciado ([`Documentos/Enunciados/`](Documentos/Enunciados/)) y de lo medido:

- Ruta: pasillo principal → pasillo intermedio → laboratorio F3-03. **El inicio y las dos primeras puertas están en el pasillo de concreto al aire libre; la 3.ª pareja (P3 en `mapa.py`) es la entrada al aula F3-03.** Consecuencias: calibrar el color de los conos con luz de exterior y de interior (el HSV actual exige V ≥ 248, frágil con el cambio de luz), y medir la odometría también sobre concreto (el agarre cambia con el piso). Croquis en la figura 2 del enunciado, cargado en [`Proyecto_Final/mapa.py`](Proyecto_Final/mapa.py) (`python3 mapa.py` lo dibuja). El croquis no está a escala: se respetan las cotas y lo demás está ESTIMADO.
- Conos naranjas en parejas formando puertas de 50 cm, distribuidas "de manera uniforme". Los conos reales miden **23.5 cm** de alto (el enunciado decía ~18). Base y punta sin medir. Foto: [`Documentos/img/cono_prueba.jpg`](Documentos/img/cono_prueba.jpg).
- Obstáculos no mapeados: cajas u objetos opacos de al menos 10 cm de alto, en el pasillo intermedio y en el laboratorio. Chocar penaliza.
- ArUco final: **`DICT_ARUCO_ORIGINAL`, ID 1**, impreso en media hoja carta y pegado en la pared, no muy alto. Lado del cuadro negro ≈ 10 cm (estimado de la foto, sin medir). Foto: [`Documentos/img/aruco_prueba_id1.jpg`](Documentos/img/aruco_prueba_id1.jpg).
- Un botón de arranque y paro. Después del arranque no se permite ninguna interacción física ni por radiofrecuencia.

## Temas por consultar al profesor

1. Posición real de cada par de conos, o al menos la distancia entre puertas.
2. ArUco: tamaño exacto, altura sobre el piso, en qué pared y qué orientación final se espera (¿de frente a la pared a qué distancia?). ¿Será el ID 1?
3. Pose inicial: ¿dónde y con qué orientación se coloca el robot en "Inicio"?
4. ¿Cuenta como "interacción por radiofrecuencia" tener una sesión SSH abierta (sin mandar nada) durante la corrida? Define si `robot.py` se lanza por SSH o arranca solo.
5. ¿Puede haber obstáculos justo antes o después de una puerta, o solo entre puertas?

---

## Cómo trabajar con GitHub

- Todo se trabaja sobre **`main`**. Las ramas `final-limpieza` (PR #3, 26 nov) y `calibracion-y-buscar-conos` (30 nov) ya están unidas y se pueden borrar desde GitHub.
- **La Pi solo hace `git pull`** (el repo es público, no pide clave). Para subir algo hecho en la Pi, copiarlo a la laptop con `scp` y subirlo desde ahí: GitHub no acepta la contraseña de la cuenta para `push`, pide un token.
- **Qué guarda cada calibración:** `calibrar.py` solo imprime valores (se copian a mano a `config.py` o al firmware) y guarda CSV en `registros/` (no se sube). `ver_camara.py`/`paso2_calibrar_color.py` escriben `config_conos.json` y `calibrar_sensores.py` escribe `calibracion.json` y `robot_total.py calibrar` escribe `calibracion_odometria.json`, todos en `Proyecto_Final/` de la carpeta desde donde se corren y todos en git (desde el 1 dic): después de recalibrar en la Pi, hacer commit y push desde la Pi.
- **Antes de empezar:** Pull en la laptop y `git pull` en la Pi.
- **Al terminar un cambio:** commit con un mensaje que diga qué y por qué (por ejemplo "locomocion 1.2: sube I_TERM_MAX a 50 tras la prueba en piso"), push, y anotar el resultado en la bitácora de este archivo.
- Si cambian un firmware, suban la versión (`VERSION[]`) para poder confirmar en la Pi cuál está cargado.
- No se suben: `Proyecto_Final/registros/` (ya está en `.gitignore`), claves ni archivos personales. Los zip de registros se comparten por el chat.
- Si dos personas tocan el mismo archivo y GitHub Desktop marca conflicto: no forzar; resolverlo con quien hizo el otro cambio.

## Cómo mantener este documento

Después de cada prueba o cambio:
1. Actualizar el checklist y, si cambió un valor, la tabla de configuración.
2. Agregar una entrada arriba en la bitácora: fecha, quién, qué se hizo, resultado con números, y el nombre del registro (`AAAAMMDD_HHMMSS`).
3. Cambiar la fecha de "Última actualización".

---

## Bitácora de pruebas

Lo más reciente arriba.

### 2 dic 2026

- **11:40 — Corrida 112126: al llegar a P3 gira de más y va a la pared.** Tras cruzar P2 la cámara tomó los conos de P3 (al costado del final del tramo 2) como "cono izquierdo" de P2 y corrió la recta +0.20 m hacia la pared de P3; tras el giro izquierda quedó con el cono derecho de P3 a 0.48 m y −0.13 m de su trayectoria (giro ~0.19 m tarde). Sin espacio para centrarse: correcciones de un solo cono, paro del TF a 0.26 m, "me corro a la izquierda" 0.30 m y a la pared. Cambios en `afuera.py`: una vez cruzada la puerta del tramo, **no se corrige con lo que se ve adelante** (`_cuadra` y el ajuste en marcha), y opción `--lado-tras-puerta` (por tramo, + izquierda) que al cruzar la puerta corre la recta de lado para llegar al giro con espacio frente a la siguiente (ej. `",-0.4,"` tras P2; **solo si hay espacio a la derecha**: P2 tiene el escalón al zacate). 158 pruebas; sim `total` con y sin la opción, 0 choques.

- **10:40 — Corrida 102158 y desvío pegado.** Afuera completo (8 correcciones, P2 anclada, P3 con REUBICAR y cruzada a −0.01 m); el giro derecha tras P1 se trabó 4 s en el piso irregular (PWM 205–225, sin girar) y hubo que moverlo: girar antes, `--tramos 3.2,...` o anclado a P1 con `--tras-puerta "0.3,1.96,1.4"`. Adentro: caja detectada a 0.01 m, el desvío giró en el sitio con la esquina tocando y quedó atascado. Ahora, si EVITAR arranca con algo a menos de `--d-critico` (0.12 m), primero retrocede `--d-atras-desvio` y después elige rumbo. 156 pruebas.

- **10:20 — Estacionar frente al ArUco y no cruzar torcido.** Corridas en el sitio: 093725 (afuera completo; P3 oscura con exposición fija), 094929 (obstáculo bajo y robot levantado a mano: cruzó una P4 fantasma por memoria), 100447 (recorrido completo en 158 s; ALINEAR de P4 venció el tope y cruzó a −48°). Cambios en `adentro.py`: (1) IR_ARUCO, a menos de `--d-estacionar` 1.6 m y con la normal del marcador estable (≥ 5 lecturas, dispersión < ~25°), **estaciona como con las puertas**: punto a `--d-estacionar-punto` 0.75 m sobre la normal, gira de frente a la pared y avanza recto corrigiendo el lateral con el rumbo hasta el paro del TF-Luna (tope `--estacionar-max-s` 12 s; `--sin-estacionar` = lo anterior; sin normal confiable se acerca como antes). (2) ALINEAR no pasa a ATRAVESAR con más de 20° respecto de la normal: gira a la normal y vuelve a mirar (máx. 2 veces). Sim: termina a 1 cm del eje del marcador y a −90° exactos. 155 pruebas. Para avanzar 1 m más tras P3 (sillas): `--tramos 3.5,6.3,2.7 --tras-puerta ",1.96,1.4" --giro-inicial 65` (65 ESTIMADO con lo visto en 100447: P4 a 3.84 m y −23° tras girar 72).

### 1 dic 2026

- **23:20 — ArUco ID 1 por defecto y verificaciones en el sitio.** Foto del marcador en la pared de F3-03: ID 1. `adentro --aruco-id` pasa de -1 (cualquiera) a **1**; el simulador dibuja el ID 1. Secuencia del día, paso 4b: confirmar el ID y el lado de 10 cm del marcador, y comprobar con `diagnostico.py monitor` que el TF-Luna (haz a 15.6 cm) y los Sharp ven las cajas de prueba (15–20 cm de alto, puestas justo antes de las puertas); calibrar el color de afuera con la máquina de Red Bull en el cuadro. Las medidas de la pizarra son del edificio (pasillo 1.90 m, aula 9.80 m de largo) y no de los conos: no reemplazan medir los tramos ni se pasaron a `mapa.py` (Adentro usa el croquis solo como guía). 153 pruebas.

- **22:30 — Corridas 211159/211408/211745 (aula simulada, `total --tramos 1.7 --giros ""`), revisión de Afuera, arranque con botón, limpieza y merge a `main`.**
  Corridas: Adentro sin lateral funcionó (`vy` = 0 en todo `nav.csv`, la pose se mueve en cada maniobra); P4 y P5 cruzadas en las tres con ≤ 0.08 m de lateral; desvíos de 0.12–0.13 m y de vuelta directo a la puerta; REUBICAR recuperó la puerta en 4 de 5 veces (15–19 cuadros desde 1.3 m). Problemas: (a) **ArUco falsos** "id 0" (foto de 50.62 s en 211745: escalera y cono, sin marcador) movieron P5 esperada 4.8 m y causaron descartes y dos REUBICAR; (b) un punto suelto tras el giro inicial mandó AVANZAR_B a ESCAPAR (211159); (c) ALINEAR tarda 8–10 s (girar-avanzar-girar, a veces dos pasadas); (d) al final siguió un celular que se movía 3.5 m (correcto: la cámara lo seguía viendo).
  Cambios: ArUco solo se cree con `--aruco-n` 3 detecciones coherentes en 1.5 s (también para moverlo > 1 m); AVANZAR_B con el mismo filtro de `--obst-n` lecturas; `vision.ubicar_conos` descarta lo que no apoya en el piso a < 2 m (el rayo de la base no baja o toca el piso a > 2.5× la distancia por altura: el toro de Red Bull); Afuera: el TF-Luna no cuenta los primeros `--tf-gracia` 0.8 s de cada tramo si arrancó libre (17:33: 0.27 m al arrancar el tramo 2); el simulador ya no usa la calibración real del piso (giraba mal con `l_der` 0.184).
  **Arranque sin laptop:** `arrancar.sh` lanza `robot_total.py total --reiniciar-al-parar` y lo relanza al terminar; el botón con el robot en marcha corta la corrida (código 3) y el siguiente botón empieza de cero; `detener.sh` lo para. Al empezar y al terminar se manda desarmar (antes quedaba armado y la siguiente corrida arrancaba sola). Probado con el simulador.
  **Retirados:** `robot.py` y `navegacion.py` (programa anterior a `robot_total.py`; `construir` e `hilo_enter` pasaron a `enlaces.py`), `buscar_conos.py` y sus pruebas (`test_buscar_conos`, `test_ruta_afuera`, `test_acercar`). Quedan como biblioteca `cruzar_puertas.py` y `explorar_aula.py` (los usa Adentro); `recorrido_manual.py` queda como plan C. El visor muestra los perfiles que usa `robot_total.py` (afuera, adentro).
  Secuencia del día arriba. 152 pruebas (5 nuevas, 44 retiradas con los programas viejos); sim `total` 127–138 s y `adentro` 73 s, 0 choques. `1Diciembre` fusionada en `main` (fast-forward).

- **21:10 — Calibraciones en git.** `calibracion.json` (Sharp y TF-Luna, 29 nov) nunca se había subido: en la rama `1Diciembre` se estaba corriendo sin él (valores del firmware), salvo en la carpeta de la Pi donde se generó. Se suben ese y `calibracion_odometria.json` (afuera, 1 dic 17:18); `.gitignore` ya no los excluye (solo los `.bak`). **En la Pi, antes del primer `git pull`:** si existen copias locales sin seguimiento, git se niega a sobrescribirlas; moverlas (`mv calibracion.json calibracion.json.bak`, igual con la de odometría), hacer `git pull` y comparar. De aquí en adelante, quien recalibre en la Pi hace commit y push desde la Pi.

- **21:30 — Adentro sin desplazamiento lateral (análisis de las corridas `20261201_200757` y `20261201_200940`).** Causa principal de los atascos en EVITAR y de que P5 empujara un cono: **el robot no se desplaza de lado en el piso** (ya visto el 30 nov, 19:15). En las tres entradas a EVITAR de la corrida 200940 la odometría quedó congelada 4 s en la fase "de lado" (la foto muestra "frente libre 9.99 m, de lado 0.02 m"); luego `_vigilar` → ESCAPAR, cuyo lateral tampoco movía, y un giro de 90°. En ALINEAR de P5 se pidió casi todo de lado 7.7 s, la pose se movió ~2 cm, y al vencer el tope cruzó con −0.16 m de lateral y "0 cuadros" (margen real: 0.15 m por lado). Probable causa en el firmware, **sin verificar**: `I_TERM_MAX = 30` deja el PWM de una rueda trabada en ff + P + 30 ≈ 200–215 (lo medido el 30 nov), nunca 255. Además: (a) EVITAR salía con un solo punto de la falda < 0.30 m; en los 3 casos no había nada a esa distancia en la foto (falsos positivos; no se sabe de qué sensor: la falda no se registra); (b) la fase de lado exigía 5 cm de lateral para salir aunque el frente ya estuviera libre; (c) ALINEAR cruzaba por tiempo sin haber visto la puerta.
  Cambios (todo en `adentro.py`; `--holonomico` vuelve a lo anterior):
  - **Sin `vy` en ningún estado de Adentro**: ACERCARSE apunta al punto de alineación y avanza de frente; ATRAVESAR corrige el lateral con el rumbo (persecución a 0.6 m, ≤ 12°); IR_ARUCO de frente; red de seguridad en `paso()` que convierte cualquier `vy` heredado en avance.
  - **EVITAR = desvío**: hace falta `--obst-n` 3 lecturas seguidas bajo `--d-obst` (o una bajo `--d-critico` 0.12 m); elige el rumbo libre (≥ `--d-libre-desvio` 0.55 m) más cercano al objetivo (±20/35/50/65°, mismo lado que el desvío anterior), gira, avanza hasta que el camino al objetivo queda libre (máx. `--desvio-max` 0.7 m) y **vuelve directo a ACERCARSE** (o ATRAVESAR/IR_ARUCO), sin BUSCAR ni giros de 90. Sin rumbo libre: atrás `--d-atras-desvio` 0.15 m y elige otra vez; 2 veces: ESCAPAR.
  - **ESCAPAR**: sin lateral ni reversa a ciegas; gira en el sitio al lado más libre.
  - **ALINEAR diferencial**: apunta al punto `--d-aprox` (0.7 m) sobre la normal; si está muy cerca para converger retrocede a 1.15 m y entra derecho; gira a la normal; mira quieto (si no ve nada, mira un poco más). Tope `--alinear-max-s` 9 s (antes 3).
  - **Compuerta de cruce + REUBICAR** (lo pedido: "si se acercó y ya no ve la puerta, retroceder y mirar"): ALINEAR no cruza sin haber visto la puerta ni con más de `--lat-max-cruce` 0.10 m; en su lugar REUBICAR: retrocede mirando el centro hasta `--d-reubicar` 1.3 m (desde ahí los dos conos entran en el cuadro), se orienta, mira quieto 1 s, corrige la puerta y vuelve a ACERCARSE. También entra si en ACERCARSE la puerta está a < 1.3 m y la cámara no la ve hace `--visto-s` 1 s. Máximo `--reubicar-max` 2 por puerta; después cruza igual (evento "cruzo igual"). `--sin-reubicar` lo quita.
  - **Registro**: `nav.csv` tiene ahora `vy`, `ref_rpm`, `pwm` (las 4 ruedas) y `frente` (pasillo libre al frente).
  - **`total`** acepta `--holonomico`, `--sin-reubicar` y `--adentro "<opciones de adentro>"` (cualquier otra, p. ej. `--adentro "--obst-n 4 --d-obst 0.25"`).
  - **Simulador**: por defecto el lateral dominante no traslada (como el robot real; `--sim-lateral` = mecanum ideal) y el resumen dice dónde chocó. Con el código anterior y este simulador, `adentro --sim` quedaba en EVITAR/ESCAPAR igual que en el aula (> 140 s sin cruzar P4); con el nuevo: P4, P5 y ArUco en 68 s, 0 choques, sin pedir `vy`.
  191 pruebas (5 nuevas). **Sin probar en el robot.** Qué mirar en la próxima corrida: eventos "desvio", "reubicar", "cruzo igual"; en `nav.csv`, que `vy` sea 0 y que `pwm` no quede cerca de 200 con `ref_rpm` alto y la pose quieta. Si los motores no arrancan en algún giro corto, subir `--w-alinear-min`. **No se tocó el firmware** (subir `I_TERM_MAX` podría hacer andar el lateral, pero `revisarStall` corta los motores con PWM medio > 245 y no hay tiempo de validarlo antes de la prueba).

- **20:00 — Registro y exportación de corridas.** `robot_total.py` guarda ahora 2 cuadros/s de la cámara con lo detectado, estado y pose (`fotos/*_v.jpg`, 320x240; `--fotos-hz`, 0 = ninguno). `exportar_corrida.py` arma `registros/<corrida>.zip` con resumen (tiempo por estado, eventos clave), video de esos cuadros y hoja de contactos (un cuadro por cambio de estado). Traspaso completo del día en `TRASPASO_1DIC.md`.

- **19:50 — Adentro: un solo cono de la puerta buscada -> se deduce la puerta.** Prueba del equipo: cruzaba P4, pero hacia P5 se pegaba al cono derecho, barria hacia la derecha buscando la pareja y daba vueltas sin alinearse. Causa: con un solo cono confirmado explorar_aula va DERECHO al cono hasta 1 m (queda de lado, sin ver la otra), barre alrededor y si no la ve barre a ±90 y explora. Cambio: con el croquis, si el cono esta a menos de `--radio-cono-puerta` 1.5 m de la puerta buscada, la puerta es ese cono y otro a 0.635 m sobre la linea de la puerta (normal del croquis), del lado del centro esperado; el robot va a ALINEAR frente a ese centro, ahi ve los dos conos y corrige. `--cono-solo` vuelve a lo anterior; `--sin-mapa` tambien. 186 pruebas, sim 0 choques. Sin probar en el robot.

- **19:40 — Adentro: cruce por odometria y ALINEAR con mas fuerza.** Prueba del equipo: llegaba y cruzaba mejor, pero se detenia justo entre los conos y empezaba a barrer; y frente a los conos ALINEAR se quedaba quieto o se movia muy poco. Causas: (a) ATRAVESAR terminaba cuando la odometria creia ir 0.30 m pasado el CENTRO ESTIMADO de la puerta: si la camara estimo la puerta mas cerca de lo real, termina en medio de los conos; ademas entre -0.45 y 0 m se paraba a corregir de lado (con poca fuerza, justo cuando ya no ve los conos); (b) ALINEAR pedia 0.15-0.18 m/s, en el limite de arranque, y peor de lado. Cambios: ATRAVESAR nuevo: al entrar (ya alineado) calcula la distancia que falta para dejar el centro `--d-salida` 0.45 m atras (lo que necesita para girar sin tocar los conos) y avanza recto eso por odometria a `--v-cruce`, sin pararse; solo una correccion de lado suave (≤0.10 m/s) mientras aun no llega a la linea. Despues sigue AVANZAR 0.40 m. ALINEAR: `--v-alinear` 0.25, `--v-alinear-min` 0.22 que sube sola hasta x1.6 si en 0.5 s no se movio, giro minimo `--w-alinear-min` 0.9 rad/s, `--alinear-max-s` 3 s y una sola correccion extra (`--alinear-vueltas` 1). `--cruce-viejo` vuelve al cruce anterior. Sim: cruza P4 y P5 con 1.2 m por odometria, 0 choques, llega al ArUco. 184 pruebas. Sin probar en el robot.

- **19:20 — Adentro: giro al entrar 72 grados a la izquierda** (`--giro-inicial 72`, antes 60). En la prueba del equipo se vio que hacen falta 70-75 para quedar de frente a los conos de P4. El croquis (`mapa.py`, ESTIMADO) da +47 para apuntar al centro de P4 desde 0.4 m pasando P3 y +53 para quedar paralelo a su normal (-37): el croquis subestima el giro, se le cree a lo observado. Sim: tras el giro ve P4 al frente (-23 grados a 3.7 m). 183 pruebas.

- **19:15 — Adentro: no soltar la puerta cercana (prueba del equipo, P4).** En la prueba el robot llegaba a P4, la reconocia entera, empezaba a alinearse, barria, veia P5 y se iba hacia ella. Causas en el codigo: (a) cerca de la puerta el IR frontal (KY-032) ve los conos de la puerta como obstaculo -> EVITAR, y el esquive terminaba en BUSCAR, que olvida la puerta; (b) en ALINEAR las correcciones son chicas, las ruedas no arrancan y el vigilante de atasco (3 s) lo mandaba a ESCAPAR -> BUSCAR; (c) en el barrido gana la primera puerta confirmada, aunque sea la lejana. Cambios: la puerta objetivo confirmada queda en memoria hasta cruzarla; tras esquivar/escapar/perderla vuelve a ELLA (hasta `--retomar-max` 3 veces) si esta a menos de `--d-memoria` 3 m; mientras hay una puerta objetivo cerca, una puerta mas lejana no se toma; a menos de `--d-puerta-cerca` 1.2 m de la puerta el IR frontal no cuenta (el TF-Luna sigue, ignorando los conos de la puerta); ALINEAR no dispara atasco, se mueve a ≥0.15 m/s (`--v-alinear-min`) y si no se pudo mover cruza igual; un esquive a mitad del cruce termina el cruce. 3 corridas sim adentro: 0 choques, llega al ArUco. 183 pruebas. Sin probar en el robot.

- **18:45 — Adentro: esquive nuevo (atras, de lado, recto, buscar).** Con un obstaculo al frente: retrocede muy poco (`--d-atras` 0.08 m), se corre de lado puro (90°, al lado mas libre, sin girar) hasta que al frente deja de detectarlo (3 lecturas con > `--d-obst`+0.15 m libres), avanza recto `--d-pasar` 0.4 m por el rumbo que traia y vuelve a BUSCAR mirando primero hacia la puerta o cono que llevaba. Si de un lado no hay lugar (o pasa de `--max-lateral` 0.8 m) prueba el otro; sin salida: ESCAPAR. Si en el tramo recto vuelve a detectar algo, repite atras/lado. `--esquive-viejo` vuelve al diagonal de explorar_aula. Sim adentro con obstaculos: 3 esquives, 0 choques, llega al ArUco. 180 pruebas. Sin probar en el robot.

- **18:30 — Adentro: alinearse con cada puerta, no soltarla, y girar 60 a la derecha tras P4.** Ruta: tras P3 gira 60 izquierda, avanza y mira, cruza P4; al salir de P4 gira **60 a la derecha** respecto de la normal de P4 (`--giro-p4 -60`) y busca P5 igual (avanza un poco y mira al frente); tras P5 `--giro-p5` (0 por defecto, falta definir) y busca el ArUco. Nuevo estado **ALINEAR** antes de ATRAVESAR: va a 0.7 m delante del centro (`--d-aprox`), de frente y centrado (±5 cm `--tol-lateral`, ±7° `--tol-alinear`, a ≤0.18 m/s), se queda quieto mirando la puerta, corrige (hasta 2 veces) y recien cruza; `--sin-alinear` lo quita. **No soltar la puerta**: una puerta confirmada a menos de `--d-memoria` 3 m que la camara deja de ver se sigue por odometria y se cruza (antes volvia a BUSCAR). Sim `total --sim`: P4 y P5 alineadas y cruzadas, 0 choques, llega al ArUco. 179 pruebas. Sin probar en el robot.

- **23:50 — Afuera sin barrido antes de P3; Adentro avanza y mira en vez de barrer.** (1) Afuera: el barrido de ajuste tras el giro a la izquierda no servia en el robot: queda APAGADO (`--barrido-ajuste ""` por defecto; `2` lo vuelve a prender). Tras ese giro (`--sin-barrido-giro 2`) VERIFICAR solo mira al frente, se acomoda con la puerta si la ve y sigue por odometria si no; no barre. Tras el giro 1 (derecha) todo igual que en `afuera-v1`. (2) Adentro: el robot detectaba los conos a 60 pero al barrer a los lados se perdia. Ahora tras el giro de 60 avanza `--avance-inicial` 0.5 m por ese rumbo, mira al frente y, si ve un cono o puerta, lo sigue (cono: va a el y busca su puerta). Si no ve nada avanza 1 m mas y mira otra vez, sin barrer, hasta `--avances-ini` 4 veces; despues vuelve al barrido normal. Solo en la primera busqueda (hasta el primer cono o puerta). Pruebas nuevas en `test_adentro.py`; 176 en verde. Sin probar en el robot.

- **23:30 — Adentro: el barrido se corta apenas se confirma un cono.** En `robot_total.py adentro/total`, si en cualquier vista del barrido (0, ±30, ±60...) se ven `--confirmar` (2) observaciones del mismo cono, y el cono tiene sentido para el croquis (`_coherente`, no cruzado ni descartado), el robot frena el barrido, va hacia el cono (ACERCARSE) y de ahi busca su pareja (la puerta). Antes esperaba a terminar el tiempo de mirada de la vista (`--mirar-s`, 0.6-0.9 s). `--cono-lento` devuelve el comportamiento de antes; `explorar_aula.py` solo no cambia. Pruebas nuevas en `test_adentro.py`.

- **23:00 — Visor/detección: medio cono por brillo (`vision.py`, método `naranja`).** Cuando el sol o una lámpara se come una mitad del cono queda un triángulo rectangulo (lado vertical + punta arriba + base). Ahora se acepta como cono (`triangulo_rectangulo`, `"mitad": "izq"|"der"` según donde quedó el eje) y la distancia/rumbo usa el lado vertical como centro del cono (`ubicar_conos`). Si una franja vertical de brillo parte UN cono en dos mitades espejo (`_mitades_de_un_cono`, `_juntar_mitades`) se devuelven como un solo cono en vez de dos. Probado con la foto del visor (dos "?" celestes → 1 cono con umbral 50–100) y 3 pruebas nuevas en `test_naranja.py` (172 en total). Falta verlo en el robot con luz real.

- **22:00, rama `1Diciembre`: barrido de ajuste en Afuera tras el giro a la izquierda.** Despues del tramo 2 y el giro de 90 grados a la izquierda (antes de P3) el robot ya no solo verifica: entra al estado **AJUSTE** y SIEMPRE recorre todas las vistas quieto (frente, +30, -30, +55, -55 y de nuevo el frente con el rumbo ya corregido) y con cada puerta o cono que ve corrige la recta y el rumbo (mismas reglas de siempre: descarta lo de atras, lo de mas de 0.8 m de lado y la otra orientacion) antes de arrancar recto el tramo 3. Reemplaza a VERIFICAR/BARRIDO en ese giro; sin referencia visible sigue por odometria. Opciones: `--barrido-ajuste 2` (por defecto: tras el giro 2; `1,2` tambien tras el de la derecha; vacio = ninguno), `--vistas-ajuste 30,-30,55,-55`. Cuesta ~7 s. Simulado con el croquis de sim.py: cruza P3 a 2 cm del centro, 0 choques; 169 tests (4 nuevos). Con deriva de 1 grado/s sin verla la odometria el recorrido completo simulado no llega a P3 ni con ni sin ajuste (se detiene antes por el TF-Luna; el croquis del simulador no esta a escala y la pared de arriba queda a ~0.4 m de P2). **Sin probar en el robot.**
- **21:00, rama `1Diciembre`: Afuera para antes y Adentro gira 60 y busca por ese rumbo.** (1) El tramo 3 de Afuera pasa de 2.0 a **1.7 m** (para 0.3 m antes tras P3; `--tramos 3.5,6.3,X` lo cambia). (2) El giro inicial de Adentro pasa de 45 a **60 grados a la izquierda** (`--giro-inicial`). (3) **Primera busqueda** (hasta el primer cono o puerta): BUSCAR y BARRIDO miran alrededor de ese rumbo, sin ir hacia el croquis; si no ven nada, AVANZAR_B avanza `--d-explorar` 1 m **por ese mismo rumbo** y vuelve a buscar, sin media vuelta; solo se desvia a la vista mas libre si ese camino esta tapado a menos de `--d-libre-explorar`. Al ver el primer cono o puerta sigue la logica normal con el croquis. (4) `--entrada` (sin P3 vista por Afuera) baja de 0.7 a 0.4 m. Simulado: Adentro solo 45 s, 0 choques; con alcance de camara de 2.5 m (no ve P4 al principio) avanza por el rumbo de 60 y encuentra P4, P5 y el ArUco; Afuera + Adentro seguidos 140 s, 0 choques. 165 tests. **Sin probar en el robot.**
- **19:00, rama `1Diciembre`: `robot_total.py adentro` y `robot_total.py total` (parte 3, `adentro.py`).** Definido con el equipo: adentro solo hay dos puertas (P4 y luego P5) y se termina en el ArUco, parando cuando el TF-Luna mide < 0.30 m; sin limite de tiempo; al terminar Afuera gira 45 grados a la izquierda (giro importante) y empieza Adentro; hay obstaculos del profesor y se esquivan; se mantiene la logica de `explorar_aula.py` (al equipo le gusta). `Adentro` hereda de `explorar_aula.Explorador` sin cambiar su logica (BUSCAR, BARRIDO, ACERCARSE, ATRAVESAR, AVANZAR, AVANZAR_B, EVITAR, ESCAPAR) y agrega: GIRO_INICIAL (45 por odometria con el sobrepaso calibrado), objetivos P4 -> P5 -> ArUco contando puertas desde P3, IR_ARUCO (va hacia el marcador; a < 1.2 m fija el TF-Luna al frente y deja de esquivar porque el marcador esta en la pared; FIN con 3 lecturas del TF < `--paro-aruco` 0.30, o por camara si no hay TF) y FIN. **Odometria con el croquis** (`mapa.py`, ESTIMADO; `--sin-mapa` lo apaga): se ancla en P3 (la que Afuera vio al final, o `--entrada` 0.7 m detras del robot); BUSCAR mira primero hacia la puerta esperada, AVANZAR_B avanza hacia ella si esta libre, despues de P5 avanza hacia el Fin en vez de barrer, una puerta o cono a mas de `--radio-mapa` 2 m de lo esperado y mas cerca de otra puerta del croquis no se toma, al cruzar P4 el croquis se corre a la P4 real. El ArUco visto mientras se busca P5 corrige donde se espera P5. Al entrar: IR frontal otra vez, TF-Luna barriendo (`--sin-barrido` lo deja fijo), perfil de color `adentro`, calibracion del piso `aula` si existe (si no, la de afuera). `robot_total.py total` corre Afuera y, al llegar a ADENTRO, Adentro con los mismos objetos (pasa la P3 que vio Afuera). `cruzar_puertas.argumentos` separado en `agregar_opciones`. Simulador: Adentro solo llega al ArUco en 43-58 s con 0 choques arrancando 0.3/0.7/1.2 m pasando P3, con el rumbo torcido +-12 grados y con `--sin-mapa`; con dos cajas de 0.3 m puestas en el camino a P4 y a P5 (dos ubicaciones) tambien, 0 choques; la prueba completa (`total --sim`) termina en 118 s, 0 choques, a 0.34 m del marcador. 9 tests nuevos (`pruebas/test_adentro.py`), 163 en total. **Sin probar en el robot.** Por calibrar: perfil de color `adentro`, el ID del ArUco (`--aruco-id 1` para exigirlo; hoy acepta cualquiera), y si el ArUco real se detecta a mas de 2.5 m.
- **18:00, rama `1Diciembre`: Afuera con deteccion de obstaculos y puertas falladas** (el estado anterior queda en la rama `afuera-v1-respaldo`, commit 562208d, que en el robot real funciono "perfecto"). Tres capas en `afuera.py`, todas apagables con `--sin-obstaculos`: (1) **en marcha** la camara sigue viendo conos: con los dos conos de la puerta delante (a mas de 0.5 m) corre la recta hacia su centro (peso 0.7, objetivo absoluto, cada 0.4 s); un cono suelto a menos de `--holgura` 0.24 m de la trayectoria (y que no sea de la puerta) la corre para separarse (tope `--ajuste-max` 1 m por tramo). (2) **REUBICAR**: si la puerta del tramo ya se vio y con los dos conos a la vista el robot va a pasar a mas de `--holgura-puerta` 0.17 m del centro (o la odometria dice que ya paso de largo, a mas de 0.27 m), para, retrocede hasta tener la puerta a ~1.1 m, mira otra vez y reintenta (`--reintentos` 2 por tramo; tras retroceder la puerta puede corregir el rumbo hasta 25 grados en vez de 12). (3) **OBSTACULO**: `Percepcion.tf_frontal()` (TF-Luna fijo al frente, lectura fresca y valida) a menos de `--paro-m` 0.30 m (3 lecturas seguidas) para el robot; si ya no esta, sigue; si hay un cono a la vista retrocede 0.35 m y corre la recta `--separar` 0.30 m al lado contrario; si no ve cono y falta menos de `--pared-cerca` 0.6 m para terminar el tramo, lo da por terminado (pared); si no, espera quieto (nunca avanza contra algo a menos de `--paro-m`). Paredes laterales: sin sensor (IR apagado por el sol), solo odometria. **Por medir:** distancia real del TF-Luna al parachoques (`--paro-m`), el ancho real del robot (`ROBOT_ANCHO_M` 0.20 estimado) y si el TF-Luna da falsas lecturas con sol directo (si molesta: `--paro-m 0.2` o `--sin-obstaculos`). Simulador: ruta completa, 0 choques, 70 s; barrido de deriva 0-1.5 grados/s y puertas corridas 0.25 m: la puerta se cruza a <= 0.08 m del centro. 154 tests (7 nuevos). **Sin probar en el robot.**
- **17:00, rama `1Diciembre`: velocidad de avance de afuera guardada con la calibración.** Primera prueba real de `robot_total.py afuera`: funcionó perfecto; el piso de afuera es rugoso y se quiere ir más rápido. La velocidad hasta ahora era `V_CRUCERO_AFUERA` = 0.25 m/s (giros a 2 rad/s). Ahora `robot_total.py calibrar --vel V` calibra a esa velocidad y la guarda en `calibracion_odometria.json` (`v_avance_m_s` del piso; sin `--vel` usa la ya guardada del piso, o 0.25). `robot_total.py afuera` la toma sola de la calibración del piso (`--vel` solo la reemplaza, y avisa si no coincide con la calibrada: el sobrepaso depende de la velocidad, hay que recalibrar a la nueva). `config.py` no cambia. 2 tests nuevos, 147 en total. Pendiente: recalibrar afuera a la velocidad nueva (probar 0.35 m/s; tope de rueda 0.38 m/s, el empujón anti-atasco usa hasta 0.38).
- **16:00, rama `1Diciembre`: `robot_total.py afuera` (`afuera.py`), diagrama de estados "Comportamiento Afuera" del equipo.** Recorrido fijo como datos: tramo 1 3.5 m (cruza P1) → giro 90° derecha → verificar P2 → tramo 2 6.3 m (cruza P2) → giro 90° izquierda → verificar P3 → tramo 3 2.0 m (cruza P3) → ADENTRO. Largos y giros por línea de comandos (`--tramos`, `--giros`). Cada tramo es una recta en la odometría que se sigue sin lateral (apunta 0.6 m adelante; afuera el lateral no arranca). Cada `--segmento` 1 m se detiene, mira quieto (0.3 s + 0.8 s) y corrige: con la puerta del tramo mueve la recta a su centro (peso 1 a < 2.5 m, 0.6 más lejos) y corrige el rumbo hacia su normal solo con la puerta a 1–3 m y diferencias < 12° (peso 0.3 o 0.15: la normal de dos conos tiene varios grados de ruido); con un solo cono deduce si es el izquierdo o el derecho por su lado y corrige la mitad; se descarta lo que queda atrás, a más de 0.8 m de la recta o con la normal a más de 30° (los conos de P3 que asoman tras P2). Tras cada giro (por odometría con el L calibrado de ese lado y deteniéndose antes lo que sigue tras parar) verifica al frente y, si no ve nada, barre quieto ±30° y ±55°. Usa la calibración del piso `afuera` y compensa su desvío lateral por metro. Opcional `--tras-puerta` por tramo: el tramo termina esa distancia después del centro de la puerta vista (ancla las esquinas a las puertas; acotado a ±0.6 m del largo fijo). IR frontal apagado, TF-Luna fijo, perfil de color `afuera`, empujón si no avanza en 3 s (hueco del piso). Simulador (croquis no a escala, tramos 3.1/6.7/2.0, 3 % de escala y 0.3°/s de deriva no vista): cruza P1, P2 y P3 por el centro, 0 choques, 65 s, 9 correcciones; con `--tras-puerta 0.46,,0.6` termina a 6 cm del punto pedido tras P3. Riesgo visto: tras P2 no hay referencia hasta el giro y la deriva lo acerca a la pared superior (P2 está a ~0.43 m de ella según la pizarra). 15 tests nuevos (`pruebas/test_afuera.py`), 145 en total. **Sin probar en el robot.**

- **14:00, rama `1Diciembre`: `robot_total.py calibrar`, calibración de odometría por piso (diagrama de estados "Calibración" del equipo).** Primer paso de `robot_total.py` (la prueba en tres partes: calibración, afuera por odometría, adentro con la lógica de `explorar_aula.py`). Estados: INICIO (elige piso y carga lo guardado) → PREPARAR (marcas con cinta) → AVANCE 2 m → ¿error aceptable? no → AJUSTAR (radio de rueda por mínimos cuadrados con todas las mediciones, y repite) → opcional AVANCE 1 m (con 2 y 1 m estima un error fijo por tramo) → GIRO 90° derecha → ajustar `l_der` → GIRO 90° izquierda → ajustar `l_izq` → VALIDACIÓN (2 m + derecha + izquierda seguidos, máximo 3 intentos con Enter) → GUARDAR. Se mueve como la navegación de afuera (recto a `V_CRUCERO_AFUERA` 0.25 m/s con el rumbo sostenido, giros en el sitio a 2 rad/s) y aprende cuánto sigue tras mandar parar (simulado: 2.4 cm y 10° por giro) para detenerse antes la vez siguiente. Tolerancias: avance 1.5 % (3 cm en 2 m, mínimo 2 cm), giro 2°. Mediciones que difieren más de 25 % de la odometría se confirman (errores de escritura). El error de giro se escribe en grados o en cm medidos a 50 cm del centro (`4cm`). **`odometria.py`:** un `L` por sentido de giro (`l_izq`, `l_der`; por defecto `L_GEOM`, así nada cambia sin calibrar) y `aplicar_calibracion`. El diagrama llama +90° al giro a la derecha; en el marco robot la derecha es negativa (el programa escribe "derecha" e "izquierda"). Simulación con 4 % de error de escala: lo corrige (radio 0.0306 → 0.0294 m) y valida en 44 s. `calibracion_odometria.json` no va a git. 18 tests nuevos, 130 en total. **Sin probar en el robot.**

- **13:00, rama `1Diciembre`: método de color "naranja" en `vision.py` y en el visor (`ver_camara.py`).** Con fotos de celular del lugar real (pasillo exterior frente a la máquina de Red Bull, frente a la puerta del laboratorio y dentro de F3-03), el color no era el problema: la caja HSV cubría 94–99 % de cada cono. Los fallos eran forma y fondo: pedazos del logo de Red Bull, un afiche y letras rojas aceptados como conos (4 falsos), y reflejos del cono en el piso pulido y en el concreto brillante. Se probaron y descartaron: un mapa de color aprendido en Lab (cubre igual, pero deja pasar el doble de reflejos y más falsos), un filtro de horizonte (funciona, pero depende de la inclinación nunca medida de la cámara) y un filtro óptico de color (un filtro verde oscurece el cono; uno naranja tiñe el fondo). **Cambio:** cada perfil tiene `metodo` (`naranja` u `hsv`) y `umbral_naranja`. Con `naranja`, la máscara es el canal R − máx(G,B) ≥ umbral (el cono queda blanco con sol y en sombra; pared, piso, cielo y pasto, negros), y un cono que se ve entero tiene que ser un casi triángulo con la punta arriba (área / menor triángulo que lo encierra ≥ 0.62; los conos dieron 0.86–0.97), después de cortar el reflejo. Los conos cortados por un borde siguen con las reglas de antes, salvo que una mancha corta pegada al borde de arriba ya no cuenta (letreros). Resultado en las 4 fotos con el detector del robot: **8/8 conos y 0 falsos** (antes 6/8 y 4 falsos). **Visor:** selector de método, "1. Empezar de cero" pasa a `naranja`, cada recuadro calcula la mediana del canal en el cono y el umbral queda en el 40 % del cono más débil (mínimo 40), deslizador "Umbral naranja a mano", vista nueva "Canal naranja" (triángulo verde = cono, rojo = rechazado) y filas nuevas en la guía de ajuste. Los perfiles guardados antes siguen en HSV hasta recalibrarlos. 18 tests nuevos (`pruebas/test_naranja.py`), 112 en total. **Sin probar con la cámara del robot**: las fotos son de celular (otra altura, lente y procesamiento). Sigue recomendado un polarizador de clip contra los reflejos.

### 30 nov 2026 (Esteban)
- **21:00, revert de `explorar_aula.py` a `a53b434` (19:57, la versión que en el aula "funciona muy bien").** Desde los cambios de cono izquierdo/derecho (`93c74cf`) el robot se desorientaba más en los recorridos; `2d35cc2` (REINTENTO, corrección con la falda) se apoyaba en ese cambio y tampoco se había probado en el robot. Se restauran `explorar_aula.py` y `test_explorar_aula.py` tal como estaban en `a53b434`; las entradas de 20:20 y 20:45 quedan abajo marcadas como revertidas por si se quiere retomar algo. Se vuelve a agregar solo el FRENADO (algo a < `--d-lento` 0.30 m al frente: baja a `--v-lenta` 0.17 m/s, sin contar los conos de la puerta que se cruza; columna `frenando` en `nav.csv`), que Esteban pidió y es independiente de la lógica de conos. Sin otros cambios en el repo. Sin probar en el robot.
- **20:45 (REVERTIDO a las 21:00), `explorar_aula.py`: esquivar funciona muy bien en el aula, pero atravesar puertas empeoró.** Se vuelve al cruce de `cruzar_puertas.py` y se depura: (1) solo pasa a ATRAVESAR alineado (`--tol-pos` 0.10 m, `--tol-rumbo` 12°; se quitó el "comprometido" con 25 cm de lateral y 40° de rumbo de las 19:40, causa probable de los roces); ATRAVESAR sin la regla de "centrarse de lado parado" (lateral con avance, ≤ 0.15 m/s, como antes) y con `--d-salida` 0.50. (2) El frenado de 30 cm ya no cuenta los conos de la puerta que se cruza. (3) Nuevo REINTENTO: una puerta real NUNCA se abandona; si va corrido > `--tol-cruce` 0.15 m antes de la línea de conos, si algo lo frena dentro de la puerta, si se atasca o se pasa de tiempo, vuelve en reversa a 0.9 m antes del centro, se queda quieto mirando (la cámara corrige la puerta) y reintenta; si lo frenó un cono de un lado, corre la puerta 6 cm al otro antes de reintentar. Antes, al pasarse de tiempo la daba por cruzada. (4) Cerca de la puerta (< 1.2 m), su posición se corrige en lateral con los puntos del TF-Luna y los Sharp junto a cada cono guardado. Puertas supuestas (cono sin pareja) se dejan tras 3 reintentos. Esquivar, frenado, escapar y cono sin pareja sin cambios. Simulación: 40/40 puertas al azar; con deriva lateral no medida del 10–20 % y cámara ciega a < 0.8 m cruza 8/8 sin rozar. 15 tests. **Sin probar en el robot.**
- **20:20 (REVERTIDO a las 21:00), `explorar_aula.py` funcionó bien en el aula (prueba de Esteban, 19:57). Dos ajustes:** (1) FRENADO: en cualquier estado, si hay algo a menos de `--d-lento` = 0.30 m en la dirección de avance (también los conos del objetivo, que EVITAR ignora), la velocidad lineal baja a `--v-lenta` = 0.17 m/s; el giro no cambia. `nav.csv` tiene la columna `frenando`. (2) Cono sin pareja: tras el barrido alrededor del cono decide si es el izquierdo o el derecho: el lado sin otros conos en el barrido (nada a la izquierda = cono izquierdo) o, si ambos lados quedan iguales, el lado del cuadro donde apareció al elegirlo (izquierda del cuadro = cono izquierdo). Supone la pareja a `--separacion` del otro lado, retrocede `--d-retro` = 0.15 m (estado RETROCEDER), gira al medio y cruza la puerta supuesta; si la real aparece, la visión la corrige. Limitación: si la puerta está muy de lado, el cono visible puede caer en el lado contrario del cuadro y elegir mal (en simulación, 1 de 4 casos). Lo demás sin cambios. 13 tests en `test_explorar_aula.py`. **Sin probar en el robot.**
- **20:00, `explorar_aula.py` nunca queda bloqueado.** Se quitaron BLOQUEADO y TERMINADO: solo se detiene con el botón o Ctrl+C. Nuevo estado ESCAPAR: lateral puro ±90° hacia el lado libre (prueba el otro si se tapa o no se mueve), si no hay lateral reversa 0.30 m, luego gira 90° hacia el lado más libre (180° si todo el frente está tapado) y vuelve a BUSCAR. Entra si EVITAR no tiene salida por ningún lado, si el objetivo lleva más de `--max-evitar` esquives (se ignora `--olvido-s` = 20 s), si al explorar choca sin avanzar o si pide avance y la odometría no se mueve en `--atasco-s` = 4 s. Al explorar, avanza hacia la vista más libre del barrido (según la falda) si al frente hay < 1 m libre, y cada 3 barridos sin nada da media vuelta. Tests nuevos con paredes que el robot no puede atravesar: pared enfrente, esquina, puerta detrás de una pared de 3 m (la rodea y la cruza). **Sin probar en el robot**; ojo con el lateral (ver 19:15).
- **19:40, `explorar_aula.py` rehecho según el diagrama de estados del informe** (BUSCAR → BARRIDO ±90° → ACERCARSE → ATRAVESAR → AVANZAR; sin nada: AVANZAR_B 1 m y repite el barrido; 4 barridos seguidos sin conos = TERMINADO). Se quitó la vuelta de 360° y el volver a cruzar la puerta anterior. Cambios pedidos tras probar en el aula: (1) más velocidad: `--vel` 0.34, `--v-cruce` 0.32, `--v-explorar` 0.32 m/s, giro 2.3 rad/s, menos tiempo quieto por vista, confirma con 2 cuadros; todo comando pasa por un límite de presupuesto de rueda (`RPM_MAX`). (2) Se detenía muy cerca de los conos porque dejaba de ver la puerta: ahora, a menos de `--d-compromiso` (1.0 m) del centro, la puerta ya no se suelta y pasa a ATRAVESAR con la posición guardada en odom; si va corrido de lado antes de la línea de conos, primero se centra y luego avanza. (3) Objetivo = lo primero que vea: puerta o, si no, el cono más cercano; va hacia el cono, se detiene a 1.0 m y mira a 0, ±20, ±40° para hallar la pareja (a 0.6 m la pareja no cabía en el cuadro). EVITAR en ACERCARSE y ATRAVESAR. El TF-Luna ahora barre ±60° (`--sin-barrido` = plan B). 7 tests en `test_explorar_aula.py`. **Sin probar en el robot.**
- **19:15, causa real de la deriva y el atasco antes de P2 (análisis de `ultimas_3.zip`, 2.ª corrida): el desplazamiento lateral no arranca afuera.** En `loco_L.csv`, de t = 60 s al final: ref de rueda ±99 RPM en modo lateral, PWM 170–214 y las 4 ruedas a 0 RPM; `nav.csv` muestra `vy = 0.2` constante y la pose congelada 25 s en ALINEAR (2.94 m, sin evento "Sin avance" porque el límite es 30 s). Las fotos 66–98 muestran al robot enfrente de P2, centrado a 1.5 m, y luego a 0.8 m con el cono izquierdo cortado: le faltaban ~0.2 m de corrección lateral y no podía darla; antes se había movido ~1 m a la derecha de lado (de 0.4 m necesarios). Cambio: afuera (sin obstáculos) `ir_a` no pide nunca `vy` (`SIN_LATERAL_AFUERA`): lejos apunta al punto y avanza de frente (gira en el sitio si hace falta, reversa si el punto quedó atrás, con histéresis); a menos de `DIF_RADIO_M` = 0.25 solo avanza y gira al rumbo (banda muerta de 5°); ALINEAR da por llegado con error lateral < `DIF_TOL_LATERAL_M` = 0.18 y CRUZAR termina por avance. Adentro sigue holonómico. Las fotos también muestran que el piso afuera es acera con un cantero a la derecha. Simulador a FIN en 155 s; 83 tests. **Sin verificar en el robot.**
- **19:00, `explorar_aula.py` para practicar en el aula o el laboratorio con conos y obstáculos.** Reusa BUSCAR/ALINEAR/CRUZAR de `cruzar_puertas.py` y agrega: PAREJA (cono suelto a < 1.5 m: gira hacia él y mira a 0, ±25, ±50°), AVANZAR 1 m + GIRO360 (12 vistas; elige la puerta más cercana, prefiere una nueva y si solo ve la ya cruzada la vuelve a cruzar; 3 vueltas seguidas sin nada = TERMINADO) y EVITAR (falda + KY-032, `--d-obst` 0.30 m, diagonal ±60° hacia el lado libre, vuelve a ALINEAR; > 4 esquives por puerta = BLOQUEADO). Perfil de color fijo `--perfil aula_prueba` (no arranca si no existe). Sin visor ni puertos abiertos; quedan `vision.csv`, `nav.csv` (con `vueltas` y `esquives`) y fotos. `cruzar_puertas.argumentos` acepta opciones extra. 5 tests nuevos (`test_explorar_aula.py`), 86 en total. **Sin probar en el robot.**
- **18:30, corridas reales P1-P2 (primera vez que cruza P1): curva lenta y deriva a la derecha antes de P2.** En el log, tras P1 el avance cae a ~0.13 m/s en toda la curva: con v = 0.20 m/s y wz saturado (120 °/s = 0.31 m/s de giro en la rueda) se pedían 0.51 m/s a ruedas que topan en 0.38 m/s (`RPM_MAX`), y el robot se arrastraba por el hueco del piso. Además la puerta se aceptaba con el cuerpo barriendo (retardo de imagen a 0.66 rad/s = hasta ~0.7 m de error lateral a 3.5 m) y se tomaba el par de conos más cercano al robot, no el que cuadra con el croquis (los conos de P3 se ven detrás de P2). Cambios: `ir_a` limita `wz` al presupuesto de rueda (`PRESUPUESTO_RUEDA` = 0.95); `V_CRUCERO_AFUERA` = 0.25 m/s sin obstáculos; la visión no ubica con |wz| > `VISION_WZ_MAX` = 0.25 rad/s (antes 0.8); `buscar_pares` + `_elegir_par`: el par debe quedar a menos de `PUERTA_LATERAL_MAX_M` = 0.8 m, de lado, de la línea del croquis (o a < 0.4 m de la memoria); evento "Par de conos descartado". `nav.csv` guarda `pares`, `pc_x`, `pc_y`, `pc_th` (puerta en memoria). `exportar.py --ultimas N` arma un zip con las N últimas corridas. Simulador a FIN en 155 s; 78 tests. **Sin verificar en el robot.** Al final de ambas corridas el robot quedó quieto en ALINEAR (2.94, 12.55) sin evento "Sin avance": probable atasco en la cuneta (y > 12.45 del croquis); correr con el cambio y mirar `nav.csv`/fotos.
- **18:10, `recorrido_manual.py` cambia a teleoperación** (reemplaza "grabar empujando", que no resolvía el problema real: afuera el robot tiene baja potencia y algunas ruedas no arrancan en ciertos movimientos). Se graba manejando desde la laptop en lazo abierto (`P`, potencia 110–255 con `+/-` o `1`–`9`; `l` cambia a `V`). Se graba la trama L completa (PWM aplicado, conteos, referencia, flags), TF, Sharp, teclas y comandos. `correr` repite por defecto el PWM de la mejor pasada con una corrección por odometría. En simulación, con la batería al 85 %, el final queda a 1 cm por odometría (13 cm sin corrección). `sim.py` simula el lazo abierto (zona muerta 90 PWM, ganancia distinta por rueda) y reporta el PWM en L. Sin probar en el robot.
- **17:45, `ayuda.py`:** ayuda tipo `--help` de todos los programas de `Proyecto_Final` (lista agrupada con subcomandos; detalle por programa o subcomando, con prefijos: `ayuda.py diag tel`). `pruebas/test_ayuda.py` falla si un programa ejecutable o un subcomando nuevo no está en la ayuda.
- **17:30, respaldo del exterior: `recorrido_manual.py`.** Graba pasadas empujando el robot desarmado (el firmware sigue mandando `L` con los conteos; desarmado deja los motores libres, sin tocar el firmware). El botón marca inicio/fin. El ajuste promedia por longitud de arco y descarta pasadas alejadas, y la repetición sigue la trayectoria por odometría (persecución de punto + rumbo grabado). `sim.py` ahora acepta `A,0/1`. Simulación con 3 pasadas de 8.5 m empujadas a ~0.33 m/s: final por odometría a 2 cm del objetivo. El final real quedó a ~25 cm a 0.20 m/s (la deriva del simulador depende del tiempo) y coincidió con `--vel-grabada`. Tests en `pruebas/test_recorrido_manual.py`. Sin probar en el robot.
- **17:35, visor revisado:** estado Guardado / SIN GUARDAR siempre correcto (incluye la cámara; perfil nuevo = sin guardar hasta Guardar), eliminar perfil, "Descartar cambios" restaura color y cámara, mensajes que caducan a los 12 s, diagnóstico corto en color (verde PUERTA / amarillo conos / rojo nada), máscara con los conos aceptados en verde, línea "robot.py usa ..." que avisa si falta un perfil. Auto: mismo algoritmo, pero espera 3 cuadros nuevos tras cada cambio de exposición (antes 0.4 s fijos: a veces medía un cuadro viejo, por eso tomaba varios intentos). Tests en `pruebas/test_visor.py`.
- **16:45:** en el recorrido real el robot se detuvo después de P1. Causa probable: obstáculos activos afuera y los IR (Sharp, KY-032) saturados por el sol dan obstáculos falsos (la falda frena a cero). Ahora `OBSTACULOS_DESDE_PUERTA = "P3"`: afuera no frena, no esquiva, el TF queda al frente y el IR frontal se apaga; se activan al cruzar P3. RUTA avanza por odometría al punto del croquis y, a menos de 4 m de la puerta, oscila el rumbo ±30° (periodo 5 s) para buscar conos sin detenerse; si los ve, ALINEAR. Las cajas sorpresa del simulador quedaron solo dentro del aula (afuera no hay obstáculos). Simulación completa: FIN en 165 s. El botón Auto del visor volvió a la versión de las 16:20 (la de "todos los recuadros" empeoraba la calibración en el robot).
- **16:20:** el visor guardaba en el perfil del selector ("general") aunque se abriera con `--perfil aula` (el selector no mostraba perfiles aún no guardados): corregido, y probablemente `general` quedó con la última calibración (la de afuera). Visor reorganizado: perfil + "Nuevo perfil", tres pasos (empezar de cero → Auto → Guardar en <perfil>), estado guardado / sin guardar, controles de cámara principales a la vista y el resto plegado. `robot.py` abre el mismo visor en `:8080` mientras corre (`--sin-visor` para no abrirlo). Detección: un cono también se acepta si sus lados tienen la inclinación de un cono (ancho/alto ≈ 0.48, igual a cualquier distancia), lo que reconoce conos parciales; un cono cortado abajo se ubica extrapolando esa inclinación hasta la punta (Ø 2.5 cm).
- **15:45:** los 50 cm de las puertas son **espacio libre** entre las bases: `CONO_SEPARACION_M` = 0.50 + 0.135 = 0.635 m entre centros, con tolerancia amplia (±0.25) porque importa pasar entre los conos, no la medida. En el visor se escribe el espacio libre. Con V min ≥ 240 solo se detecta la franja más brillante del cono (cajas angostas, distancias falsas): calibrar con el botón Auto, que baja la exposición.
- **15:40, detección con sol y piso pulido.** Los rangos guardados con sol (S ≥ 5, V ≥ 245) detectaban "todo lo blanco": la cámara estaba sobreexpuesta y el cono salía quemado.
  - **Controles de cámara por perfil** (exposición, ganancia, brillo; `v4l2-ctl`, instalar `v4l-utils`). Panel "Cámara" en el visor y botón **"2. Auto"**: con un recuadro sobre un cono, prueba exposiciones y se queda con la que deja más naranja sin quemar, y calcula el color.
  - **Detección:** se corta el reflejo del cono en el piso pulido (cono + reflejo = rombo que no pasaba la forma); se unen las dos mitades de un cono partido por el brillo vertical; se separan dos conos pegados (dos puntas); se aceptan conos cortados por el borde lateral; las manchas del color sin forma de cono quedan como "manchas" (recuadro celeste con "?").
  - **`robot.py` ACERCAR:** si BUSCAR no ve la puerta pero vio un cono suelto cerca de la del croquis, corrige la puerta con ese cono y va a un punto 1.2 m frente a ella; con solo una mancha naranja hacia la puerta, avanza 0.5 m. Luego busca otra vez (hasta 2 veces) antes de cruzar con el croquis.
  - Simulación de la ruta completa: FIN en 214 s.
- **15:20, en el laboratorio. Medidas definitivas:** conos de 23 cm de alto (base Ø13.5, punta Ø2.5), puertas exactamente a 50 cm entre centros (tolerancia bajada a ±0.15), ArUco de 10×10 cm con la base del código a 22.5 cm del piso.
  - **Perfiles de color** en `config_conos.json` (p. ej. `exterior`, `aula`), calibrados y guardados desde `ver_camara.py`. `robot.py` cambia de perfil según la puerta (`config.PERFIL_POR_PUERTA`: P1–P3 exterior, P4–P5 y fin aula). Si un perfil no existe, sigue con el activo.
  - **Visor:** selector de perfil, "Empezar de cero", recuadro sobre cada cono, línea de diagnóstico (cuántos conos, distancias, separación medida contra la esperada) y separación dibujada entre cada par (verde/rojo). Avisa si el rango incluye rosado.
  - **`robot.py` BUSCAR mira quieto** (gira, 0.35 s quieto, 1 s mirando en cada dirección) y no usa imágenes tomadas girando rápido. `TOL_RUMBO` 6° → 12° (con el piso de giro no se alcanzaba). La puerta vista se acepta hasta 2.5 m del croquis (antes 1.5).
  - **Obstáculos solo en el aula:** queda listo (`config.OBSTACULOS_DESDE_PUERTA = "P3"`), pero desactivado (`None`), porque el croquis marca obstáculos fijos afuera y en simulación el robot queda trabado contra el del pasillo si no esquiva. Confirmar si existen.
  - Simulación de la ruta completa: FIN en 177 s.
- **13:15, `cruzar_puertas.py` ignoraba la puerta de enfrente y terminó contra una pared.** Causas encontradas:
  1. **Distancia por el plano del piso:** depende de la inclinación de la cámara (12°, nunca medida). Con 2° de error, una puerta de 0.50 m a 2 m se mide de 0.38 o 0.72 m y deja de reconocerse como puerta; a 1 m casi no se nota. Por eso "funcionaba la mitad de las veces". **Cambio en `vision.ubicar_conos`:** con el cono entero en la imagen, la distancia sale de su altura aparente (error proporcional, sin explotar con la distancia); el piso solo si está cortado arriba. Exige `alto_cono_m` correcto: `--alto-cono 0.185` con los conos de práctica.
  2. **Búsqueda girando a 115 °/s y yendo a la puerta "más cercana" de todo el barrido:** imágenes movidas, retardo de cámara y falsos positivos a los lados ganaban a la puerta de enfrente. **Ahora mira quieto** en 0, ±30, ±60 y ±90° y toma la primera vista con puerta confirmada (3 cuadros): la de enfrente gana.
  3. **Sin freno:** el TF quieto al frente no se usaba. **Ahora se detiene (BLOQUEADO)** si algo que no es un cono de la puerta queda a < 15 cm en la dirección de avance.
  4. La cámara a 30 fps (cambio de las 13:00) acorta la exposición máxima a 33 ms; con V ≥ 248 probablemente perdía conos. **Vuelve a 15 fps.**
  - Diagnóstico nuevo: `vision.csv` (conos, distancias, alto en píxeles y puerta elegida en cada cuadro) y fotos al empezar cada vista, al confirmar y al terminar.
- **Pi pasada a `main`** (estaba en `final-limpieza`, con `alto_cono_m` 0.18 y el código viejo). Las pruebas de cámara se hacían en un segundo clon, `~/camera-calib`, en la rama `calibracion-y-buscar-conos`.
- **Cámara:** detección de conos funcionando en la Pi con el visor (`ver_camara.py`, ~14 fps). HSV guardado en `config_conos.json` y subido. Conos de práctica: 18.5 cm de alto (generatriz 19 cm, bases Ø11.5/2.7 cm); los de la prueba miden 23.5 cm.
- **Sharp y TF-Luna calibrados** (ver checklist 5.6 para dónde queda el archivo).
- **Odometría, recta** (0.15 m/s): 2.020 m por odometría, 2.130 m reales → `RADIO_RUEDA = 0.0306`. Se desvió ligeramente a la derecha durante la recta.
- **Odometría, giro:** a 45 °/s (≈39 RPM de rueda) y luego a 60 °/s (≈47 RPM) el robot no completó media vuelta: el giro en el sitio pide mucho más torque y el PWM no alcanza a esas velocidades. Conclusión: no se prueba a velocidades bajas; un error a velocidad media-alta es preferible a que no se mueva.
  - Pisos de velocidad en la Pi para todo comando: `V_RUEDA_MIN` 0.15 m/s y `V_RUEDA_MIN_GIRO` 0.30 m/s. `W_MAX` 60 → 120 °/s, `V_APROX` 0.08 → 0.15.
  - `calibrar.py odometria`: `--vel` 0.20 m/s y `--w` 120 °/s por defecto; aborta si el robot no se mueve en 2 s.
- **`main` incluye la rama `calibracion-y-buscar-conos`** (visor `ver_camara.py`, `buscar_conos.py`, `calibracion.py`/`calibrar_sensores.py`).
- **`cruzar_puertas.py` más rápido** (13:00): alinea a 0.30 m/s, cruza a 0.28, cámara a 30 fps (antes 15), barre completo ±100° y va a la puerta más cercana de las vistas (antes iba a la primera que aparecía y podía saltarse una). En simulación: 3 puertas en ~40 s (antes ~50 s), incluida una secuencia con la siguiente puerta a 90° a la derecha. El TF-Luna queda quieto al frente en esta prueba (no esquiva); los Sharp son fijos.
- **Nuevo `cruzar_puertas.py`**: prueba de puertas en cualquier lugar, sin croquis. Busca dos conos lado a lado, se alinea 45 cm antes del centro, cruza hasta 35 cm después y busca la siguiente puerta al frente y a ±100°; si no hay una nueva, se detiene. Busca girando a 115 °/s, se detiene al ver algo y confirma quieto; ubica los conos con la pose del instante de la imagen. Visor en `:8080`. Probado solo en simulación (`pruebas/test_cruzar_puertas.py`).

### 26 nov 2026 (Esteban)
- **Unión a `main`** del PR #3 (`final-limpieza`). Conos a 23.5 cm y ArUco ORIGINAL/ID 1 en `config.py`. Script de red de respaldo agregado (sin instalar).
- **`teleop` a baja velocidad con `loco-final-1.1`** (registro `20261126_191124`, robot levantado): 16 RPM pedidas → 16 ± 2 medidas en las 4 ruedas; 33, 49, 66, 82 y 99 RPM con ±1–2 RPM, en ambos sentidos y en lateral. 0 tramas perdidas.
- **Feedforward remedido** (robot levantado, 2×18650 cargadas): desde reposo las ruedas arrancan con PWM 150–165 adelante y 105–165 atrás, según la rueda. Ya girando, se sostienen hasta ~PWM 90 (~20 RPM) y se paran en ~85. Ese salto explicaba que a baja velocidad unas ruedas giraran y otras no. → `loco-final-1.1`: curva de mantenimiento + impulso de arranque.
- **Prueba de esfuerzo** (registro `20261126_184725`): `teleop` 4.3 min con barrido y motores: 0 pérdidas, 0 reinicios, TF 102 Hz, `throttled=0x0`.
- **Servo:** era de posición (no de giro continuo). El frente real quedó en −10° de las anclas viejas → centro a 1445 µs (`perc-final-1.3`). ±60° coinciden con las marcas de la placa.
- **`diagnostico.py servo F …` no hacía nada:** el script cerraba el puerto antes de que el ESP32 terminara de arrancar. Corregido: espera al ESP32 y mantiene el comando hasta Ctrl+C.
- **TF-Luna a 25 Hz con barrido:** `ledcWrite` tardaba ~36.8 ms por llamada y bloqueaba el lazo. `perc-final-1.1` genera el PWM del servo con MCPWM → TF a 102 Hz, lazo máximo 2.2 ms.
- **Enlace serie:** 230400 baud corrompía bytes en percepción → todo a 115200. El driver cp210x de Linux a veces dejaba el chip a otra velocidad → `enlaces.abrir_puerto` lo fuerza (9600 → 115200).
- **Cable del servo intermitente** (conector triple + jumpers). Se dejó listo el plan B con sensores fijos.
