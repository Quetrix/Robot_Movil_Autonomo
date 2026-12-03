> **Documento histórico** (traspaso de la noche del 1 dic 2026). `ESTADO.md` es ahora [`Bitacora_pruebas.md`](Bitacora_pruebas.md).

# Traspaso — 1 dic 2026, 20:00 (noche antes de la prueba)

> **22:30: todo está en `main`.** Para mañana seguir la [secuencia del día en ESTADO.md](Bitacora_pruebas.md#secuencia-del-día-de-la-prueba-2-dic-f3-03). `robot.py`, `navegacion.py` y `buscar_conos.py` ya no existen; la prueba se lanza con `Proyecto_Final/arrancar.sh`.

Para seguir en otro chat o con otro agente. Leer junto con [`ESTADO.md`](Bitacora_pruebas.md) (fuente de verdad, bitácora completa) y [`CLAUDE.md`](../../CLAUDE.md) (convenciones).

- **Repo:** github.com/Quetrix/Robot_Movil_Autonomo, rama **`1Diciembre`** (todo el trabajo del 1 dic). Respaldo de Afuera que funcionó "perfecto": rama `afuera-v1-respaldo` (commit 562208d).
- **Prueba:** mié 2 dic 8:30, aula F3-03. **Informe y video:** antes del vie 4 dic 7:30.
- **En la Pi:** `~/pruebas-1dic/Proyecto_Final` (usuario `fede`, host `robo-pi-5`). Actualizar con `git pull`.
- **Pruebas sin robot:** `cd Proyecto_Final && python3 -m unittest discover pruebas` (186 en verde). Simulador: `python3 robot_total.py total --sim` / `adentro --sim` (croquis NO a escala).

## Qué es la prueba y cómo está dividido el código

`Proyecto_Final/robot_total.py` tiene 4 subcomandos:

| Subcomando | Qué hace | Archivo |
|---|---|---|
| `calibrar` | calibra odometría por piso (radio, L izq/der, sobrepaso de giro, desvío lateral, velocidad `--vel`) y la guarda en `calibracion_odometria.json` (no va a git) | `robot_total.py` |
| `afuera` | ruta fija por odometría: 3.5 m → derecha 90 → 6.3 m → izquierda 90 → 1.7 m (cruza P1, P2, P3), mirando cada 1 m para corregir con la puerta/cono | `afuera.py` |
| `adentro` | aula: giro 72 izq → P4 → giro 60 der → P5 → ArUco (para con TF-Luna < 0.30 m) | `adentro.py` (sobre `explorar_aula.py`) |
| `total` | afuera + adentro seguidos | `robot_total.py` |

Visión: `vision.py` (conos naranjas por canal R−max(G,B) + forma; perfiles de color en `config_conos.json`: `afuera`, `adentro`, `aula_prueba`); visor y calibración de color: `ver_camara.py`.

## Estado por parte

### Afuera — FUNCIONA en el robot real
- Probado varias veces el 1 dic: "funcionó perfecto". Velocidad calibrada por piso (antes 0.25 m/s).
- Agregados del 1 dic (en el robot solo se probó parcialmente): detección de obstáculos (cámara en marcha, paro por TF-Luna a 0.30 m con retroceso + corrimiento, REUBICAR si se pasa la puerta), tramo 3 = 1.7 m.
- **Barrido de ajuste tras el giro izquierdo: APAGADO** (no servía). Tras ese giro solo mira al frente y se acomoda con la puerta (`--sin-barrido-giro 2`).
- Visto en una corrida real (17:33): en el tramo 2 el TF-Luna frenó a 0.27 m justo al arrancar, retrocedió y el rumbo quedó en −104° (vs −90). No se investigó; si se repite usar `--sin-obstaculos`.

### Adentro — EN AJUSTE con pruebas del equipo (montaje de conos como en el mapa)
Flujo actual (`adentro.py`):
1. **GIRO_INICIAL** 72° izquierda (`--giro-inicial`; el equipo vio que hacían falta 70–75; el croquis daba 47–53).
2. **Primera búsqueda sin barrer:** avanza 0.5 m (`--avance-inicial`), mira al frente; si nada, avanza 1 m y mira otra vez (hasta `--avances-ini` 4), después barrido normal.
3. Cono confirmado en un barrido → corta el barrido y va (`--cono-lento` para lo viejo).
4. **Un solo cono de la puerta buscada → deduce la puerta** con el croquis (otro cono a 0.635 m del lado del centro esperado) y va a alinearse frente a ella (`--cono-solo` para lo viejo). Último cambio, **sin probar**: el robot se pegaba al cono derecho de P5 y daba vueltas.
5. **Memoria de la puerta objetivo:** no se suelta hasta cruzarla; tras esquivar/escapar/perderla vuelve a ella (≤3 veces, < 3 m). Una puerta más lejana no compite.
6. **ALINEAR** antes de cruzar: a 0.7 m delante del centro, ±5 cm y ±7°, quieto mirando, 1 corrección extra. Velocidad mínima 0.22 m/s que sube sola ×1.6 si no se mueve; giro mínimo 0.9 rad/s; tope 3 s.
7. **ATRAVESAR por odometría:** calcula una vez la distancia para dejar el centro 0.45 m atrás (`--d-salida`) y avanza recto sin pararse (`--cruce-viejo` para lo viejo). Luego AVANZAR 0.40 m.
8. Tras P4: **giro 60 derecha** respecto de la normal de P4 (`--giro-p4 -60`), y búsqueda como en 2.
9. Tras P5: `--giro-p5 0` (**pendiente: el equipo no ha dicho si gira hacia el ArUco**). IR_ARUCO → FIN con TF < 0.30 m.
10. **Esquive:** atrás 0.08 m → de lado puro hasta que el frente queda libre → recto 0.40 m → BUSCAR hacia lo que llevaba (`--esquive-viejo`). Cerca de la puerta (< 1.2 m) el IR frontal KY-032 no cuenta (ve los conos de la puerta).

Historial de fallas reportadas por el equipo hoy (en orden) y su arreglo:
- barría tras el giro y se perdía → avanzar y mirar sin barrer;
- se alineaba, barría y se iba a la puerta lejana → memoria de puerta, IR ignorado cerca, ALINEAR sin vigilante de atasco;
- se detenía entre los conos → cruce por odometría con distancia fija;
- ALINEAR con poca potencia → velocidades mínimas mayores;
- se pegaba al cono derecho de P5 → puerta deducida de un cono.

Último estado reportado: cruza P4 bien; P5 con el problema del cono derecho (arreglo subido, sin probar).

### Visión
- Medio cono por brillo (triángulo rectángulo) aceptado; mitades espejo de un cono partido por una franja de luz se unen. Probado con foto real; umbral naranja ≥ 50.

## Cómo correr (en la Pi)
```
cd ~/pruebas-1dic/Proyecto_Final && git pull
python3 robot_total.py total                         # prueba completa
python3 robot_total.py afuera                        # solo afuera
python3 robot_total.py adentro                       # robot puesto 0.4 m pasando P3, mirando hacia adentro
python3 robot_total.py total --tramos 1.7 --giros "" # desde antes de P3: último tramo + adentro
python3 exportar_corrida.py                          # zip de la última corrida para analizar
```
Botón (o Enter) arranca/para. Perfiles de color: `--perfil` (afuera) y `--perfil-adentro`.

## Análisis de corridas
Cada corrida guarda `registros/<fecha_hora>/`: `eventos.txt`, `nav.csv` (20 Hz), `vision.csv`, `fotos/` (momentos clave + 2 cuadros/s anotados con detecciones, estado y pose, 320×240). `exportar_corrida.py` arma `<corrida>.zip` con resumen (tiempo por estado, eventos clave), `_video.mp4` (cuadros anotados) y `_hoja.jpg` (un cuadro por cambio de estado). Para que un agente analice: pasarle el `_resumen.txt`, `eventos.txt` y la `_hoja.jpg` (ligero); el video solo si hace falta.

## Supuestos sin verificar (posibles causas de fallas)
- Croquis `mapa.py` ESTIMADO y no a escala (giros 72/−60 elegidos por lo observado, no por el mapa). Si no calza: `--sin-mapa` (pierde la puerta deducida de un cono).
- Conos 23 cm de alto, 0.50 m libres entre conos (0.635 entre centros). Si los conos son otros: `--alto-cono`.
- FOV horizontal 60° [MEDIR]. Ancho del robot 0.20 m [MEDIR]. Offset TF-Luna–parachoques.
- Calibración de odometría del piso del aula (`--piso-adentro aula`); si no existe usa la de afuera.
- Motores no arrancan a baja velocidad: pisos en `config.py` (`V_RUEDA_MIN` 0.15, giro 0.30).
- ID del ArUco: acepta cualquiera (`--aruco-id`).

## Pendientes
0. **21:30: Adentro sin desplazamiento lateral** (EVITAR = desvío, ALINEAR diferencial, REUBICAR, compuerta de cruce, `vy`/PWM en `nav.csv`). Detalle en ESTADO.md (bitácora 21:30). Probar en el robot; `--holonomico` vuelve a lo anterior.
1. Probar en el robot el último cambio (puerta deducida de un cono en P5).
2. Definir `--giro-p5` (hacia dónde queda el ArUco tras P5).
3. Corrida completa `total` en el lugar real; calibrar perfiles de color `afuera`/`adentro` allí.
4. Arranque sin laptop (nohup/systemd) — sigue pendiente en ESTADO.md.
5. Informe y video (antes del 4 dic).

## Commits del 1 dic (rama 1Diciembre, más reciente arriba)
`exportar_corrida` (este) · 3b0fa42 puerta deducida de un cono · a8336f4 cruce por odometría + ALINEAR con fuerza · 0624f4c giro 72 · ae5ab9a memoria de puerta · 9e0694c esquive atrás/lado/recto · 9c0a518 ALINEAR + giro tras P4 · 4ac5eb2 afuera sin barrido antes de P3 / adentro avanza y mira · 8a1986f cono corta barrido · f082f02 medio cono · ac30d50 barrido de ajuste (apagado después) · 6168ec8 tramo 1.7, giro 60 · 97752ef adentro/total · d387c62 obstáculos afuera · 562208d respaldo afuera-v1 · 267a8e1 calibrar --vel.
