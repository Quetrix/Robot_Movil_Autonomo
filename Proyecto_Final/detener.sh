#!/bin/bash
# Detiene arrancar.sh y el robot_total.py que este corriendo (el robot queda parado y desarmado).
cd "$(dirname "$0")" || exit 1
touch .detener
pkill -TERM -f "python3 -u robot_total.py" && echo "robot_total.py detenido"
sleep 3
pgrep -f arrancar.sh > /dev/null && echo "arrancar.sh termina en unos segundos" || echo "listo"
