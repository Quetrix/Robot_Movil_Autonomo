# Firmware de los ESP32

Los dos ESP32-WROOM-32 son esclavos de la Raspberry Pi por USB a 115200 baud y no usan WiFi. El protocolo, el pinout y la alimentación están en [`../Proyecto_Final/README.md`](../Proyecto_Final/README.md).

Se compilan en Arduino IDE con el core **esp32 3.x** y la placa "ESP32 Dev Module", sin librerías externas. Para confirmar la versión cargada, abrir el monitor serie a 115200 y escribir `?`.

| Sketch | Versión | Qué hace |
|---|---|---|
| [`locomocion/locomocion.ino`](locomocion/locomocion.ino) | `loco-final-1.1` | Cinemática inversa Mecanum, encoders en cuadratura 4X por interrupción, control por rueda con prealimentación + PI e impulso de arranque a 50 Hz, botón de arranque y paro, IR frontal, watchdog de 500 ms |
| [`percepcion/percepcion.ino`](percepcion/percepcion.ino) | `perc-final-1.3` | Barrido continuo del servo MG996R (±60° a 150 °/s, MCPWM), TF-Luna en modo continuo a 100 Hz leído con *data ready*, Sharp a 25 Hz con mediana, IR trasero |

## Locomoción

- **Comandos:** `V,vx,vy,wz` (mm/s, mm/s, °/s; X adelante, Y izquierda, antihorario +), `X` (parada), `A,1`/`A,0` (armar/desarmar), `P,p0..p3` (PWM directo, −255…255), `Q,1`/`Q,0` (IR frontal), `?`.
- **Tramas:** `L` a 50 Hz con los conteos acumulados de los encoders, la referencia, el PWM y banderas; `D` a 1 Hz con diagnóstico.
- **Seguridad:** el botón desarma y corta los motores en el propio ESP32; el IR frontal anula el avance; sin comando durante 500 ms el robot frena con rampa.
- **Calibración:** conteos por vuelta medidos por rueda (`CPR`), tablas de prealimentación por rueda y sentido (`FF_RPM_ADE`, `FF_RPM_ATR`), medidas con el robot levantado y las 18650 cargadas.

Prueba sin la Pi: monitor serie, `A,1` y luego `V,100,0,0` (adelante), `V,0,0,45` (giro). Si no se repite el `V`, el robot frena solo a los 0.5 s.

## Percepción

- **Comandos:** `B,amp,vel` (barrido), `F,ang` (ángulo fijo), `R` (quitar señal), `Z,lag_ccw,lag_cw` (retardo del servo por sentido), `K` (keepalive: sin líneas durante 3 s, el cabezal vuelve al centro), `?`.
- **Tramas:** `T` a 100 Hz (ángulo estimado y distancia del TF-Luna), `S` a 25 Hz (Sharp e IR trasero), `D` a 1 Hz.
- **Anclas del servo:** centro 1445 µs, ±60° en 1112/1778 µs (medidas con transportador). El ángulo de cada muestra es la consigna de un retardo antes, porque el servo no tiene realimentación.
- El PWM del servo usa MCPWM: con LEDC cada actualización bloqueaba el lazo 37 ms y el TF-Luna bajaba a 25 Hz.

Prueba sin la Pi: monitor serie, `B,60,150` para barrer, `F,0` para dejarlo al centro y `R` para soltarlo. Hay que escribir alguna línea cada menos de 3 s.

Las versiones anteriores (Avances 1 y 2, Tarea 8) quedaron en el historial de git, en la etiqueta `prueba-2dic` y anteriores.
