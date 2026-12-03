# Robot_Movil_Autonomo

Proyecto final de MT9005 — Simulación de Procesos Industriales Robotizados (Ingeniería Mecatrónica, Instituto Tecnológico de Costa Rica, II semestre 2026): **robot móvil holonómico con ruedas Mecanum para navegación autónoma por odometría e hitos visuales**.

El robot sale de un pasillo exterior, cruza cinco puertas formadas por pares de conos naranjas (tres afuera y dos en el laboratorio F3-03), esquiva obstáculos no mapeados y se estaciona frente a un marcador ArUco, sin intervención después de apretar el botón de arranque.

**Resultado:** en la prueba del 2 de diciembre de 2026 el robot completó el recorrido: cruzó las cinco puertas sin tocar conos ni obstáculos y se estacionó frente al ArUco en 178 s (registro `20261202_145730`).

## Arquitectura

```
 Raspberry Pi 5 ── NAVEGACIÓN: cámara (conos, ArUco), odometría, falda, comportamientos, registro
     │  USB: V vx vy wz (mm/s, °/s), 20 Hz     ▲  USB: muestras del TF-Luna (100 Hz) y Sharp (25 Hz)
     ▼  ▲ conteos de encoders (50 Hz)          │     con ángulo y tiempo
 ESP32 ── LOCOMOCIÓN                        ESP32 ── PERCEPCIÓN
 4 motores CD + encoders, FF + PI por       servo MG996R (barrido del TF-Luna),
 rueda, botón de arranque/paro, IR frontal  2 Sharp fijos, IR trasero
```

La navegación tiene dos etapas. **Afuera** (P1–P3) sigue tramos rectos medidos por odometría y se detiene cada metro a mirar la puerta para corregir la recta. **Adentro** (P4, P5 y ArUco) explora por comportamientos: busca la puerta, se acerca, se alinea con su normal y la cruza; esquiva obstáculos con la falda del TF-Luna y los Sharp.

## Estructura

| Carpeta | Contenido |
|---|---|
| [`Firmware/`](Firmware/) | Firmware de los dos ESP32: [`locomocion/`](Firmware/locomocion/) y [`percepcion/`](Firmware/percepcion/) |
| [`Proyecto_Final/`](Proyecto_Final/) | Programa de la Raspberry Pi: navegación (`robot_total.py`, `afuera.py`, `adentro.py`), visión, odometría, falda, enlaces, calibraciones, diagnóstico, registro, simulador y pruebas automáticas. **Empezar por su [README](Proyecto_Final/README.md)**: protocolo, pinout, alimentación y cómo lanzar la prueba |
| [`Documentos/Geometria_robot.md`](Documentos/Geometria_robot.md) | Marcos de referencia y posición de todos los sensores |
| [`Documentos/Enunciados/`](Documentos/Enunciados/) | Enunciado del proyecto, guías de los módulos y lista de materiales |
| [`Documentos/Datasheets/`](Documentos/Datasheets/) | ESP32-WROOM-32, expansion board, Sharp GP2Y0A21, KY-032, TF-Luna |
| [`Documentos/img/`](Documentos/img/) | Fotos de referencia del cono y del ArUco de la prueba, y el croquis cargado en `mapa.py` |
| [`Documentos/Historial/`](Documentos/Historial/) | Bitácora completa de pruebas y decisiones (26 nov – 2 dic), traspasos y análisis de la fase final |

## Uso rápido

En la Raspberry Pi, dentro de `Proyecto_Final/`:

```bash
python3 ayuda.py                         # lista de programas y opciones
python3 diagnostico.py puertos           # debe listar LOCO y PERC
python3 diagnostico.py monitor --barrer  # enlaces, sensores y odometría en vivo
./arrancar.sh total ...                  # la prueba: espera el botón (ver Proyecto_Final/README.md)
```

Sin robot, en cualquier PC con Python 3, OpenCV y NumPy:

```bash
cd Proyecto_Final
python3 -m unittest discover pruebas     # 168 pruebas
python3 robot_total.py total --sim       # recorrido completo simulado
```

## Hardware

Chasis de aluminio con 4 ruedas Mecanum de 58 mm y 4 motores CD de 6 V (1:10, encoder Hall); 2 drivers L298N; placas de acrílico de 120 × 180 mm y cabezal impreso en PLA; 2 ESP32-WROOM-32; Raspberry Pi 5 (8 GB) con cámara USB Arducam IMX219; LiDAR TF-Luna sobre servo MG996R; 2 Sharp GP2Y0A21YK0F; 2 IR KY-032; botón de arranque y paro. Alimentación: 2 × 18650 (7.4 V, 3000 mAh) para los motores y, con un reductor XL4005 a 6.0 V, para el servo; power bank de 5 V / 3 A (10 000 mAh) para la Pi, que alimenta por USB la cámara, los ESP32 y los sensores. No hay IMU: el rumbo se corrige con las puertas.

## Equipo

Esteban Vargas Monge, Fabián Josué Quesada Granados y Federico López Meneses. Profesor: Juan Carlos Brenes Torres.

La etiqueta `prueba-2dic` conserva el repositorio tal como estaba el día de la prueba, incluidas las versiones de los Avances 1 y 2 y la Tarea 8.
