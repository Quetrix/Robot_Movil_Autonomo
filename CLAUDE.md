# Contexto para agentes (Claude Code u otros)

Robot móvil Mecanum del proyecto final de MT9005 (2S 2026). La prueba final (2 dic 2026) se completó con el código de `main`; el estado del día quedó en la etiqueta `prueba-2dic`.

## Leer primero
- [`README.md`](README.md): resumen, estructura y uso.
- [`Documentos/Historial/Bitacora_pruebas.md`](Documentos/Historial/Bitacora_pruebas.md): bitácora de pruebas y decisiones hasta el 2 dic (histórica; si se retoma el robot, agregar entradas arriba).
- [`Proyecto_Final/README.md`](Proyecto_Final/README.md): arquitectura, protocolo serie, pinout y cómo lanzar la prueba.
- [`Proyecto_Final/GUIA_PRUEBAS.md`](Proyecto_Final/GUIA_PRUEBAS.md): paso a paso de pruebas y calibraciones.

## Arquitectura en una línea
Raspberry Pi 5 (Python en `Proyecto_Final/`) maestra; dos ESP32 esclavos por USB a 115200 baud sin WiFi: locomoción (`Firmware/locomocion/locomocion.ino`) y percepción (`Firmware/percepcion/percepcion.ino`). Tramas ASCII con checksum `*HH`.

## Convenciones
- Marco robot: X adelante, Y izquierda, giro antihorario positivo. Ruedas 0 FL, 1 FR, 2 RL, 3 RR. Unidades SI en la Pi; mm/s y °/s en el protocolo.
- Código, comentarios y documentos en español. Valores sin medir se marcan `[MEDIR]`, `[CALIBRAR]` o `ESTIMADO`.
- Todo se trabaja sobre `main`; la Pi solo hace `git pull` (y commit/push cuando recalibra: `calibracion*.json` van a git). La prueba se lanza con `Proyecto_Final/arrancar.sh` (arranca con el botón). Si cambia un firmware, subir `VERSION[]`.
- No subir claves, IPs ni datos personales (repo público). `Proyecto_Final/registros/` no va a git.
- Programa nuevo o subcomando nuevo en `Proyecto_Final/`: agregarlo a `PROGRAMAS` en `ayuda.py` (`pruebas/test_ayuda.py` lo exige).
- Pruebas sin robot: `cd Proyecto_Final && python3 -m unittest discover pruebas`; simulador: `python3 robot_total.py total --sim` (por defecto el lateral puro no arranca, como el robot real; `--sim-lateral` = mecanum ideal).

## Restricciones físicas que no se deben olvidar
- A velocidades bajas los motores no arrancan: no plantear pruebas ni calibraciones a velocidad muy baja. Pisos en `config.py` (`V_RUEDA_MIN`, `V_RUEDA_MIN_GIRO`).
- El robot NO se desplaza de lado con carga en el piso (1 dic): nada de `vy` puro en la navegación (Adentro es diferencial; `--holonomico` vuelve a lo anterior).
- Afuera el sol satura los IR (Sharp, KY-032): obstáculos solo dentro del aula (`OBSTACULOS_DESDE_PUERTA = "P3"`).
- Cable del servo intermitente: plan B con sensores fijos (`BARRIDO_AMPLITUD_DEG = 0`).
- Con el PI, el giro en el sitio llega a ~50 % de la velocidad pedida y el lateral no arranca en el piso: el término integral está limitado a ±30 PWM (`I_TERM_MAX`). Los desvíos laterales de Adentro usan PWM directo (`P`).
