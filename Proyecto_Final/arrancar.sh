#!/bin/bash
# Arranque de la prueba SIN laptop (ESTADO.md, "Secuencia del dia de la prueba").
#
#   ./arrancar.sh                              -> robot_total.py total (la prueba completa)
#   ./arrancar.sh total --tramos 3.4,6.2,1.7   -> con otras opciones (las mismas de robot_total.py)
#
# Lanza robot_total.py y lo vuelve a lanzar cada vez que termina. Cada vez espera el BOTON:
#   - BOTON: arranca la prueba desde el principio (afuera, luego adentro).
#   - BOTON con el robot en marcha: para y corta la corrida; el programa se reinicia y el siguiente
#     BOTON empieza otra vez desde cero (poner el robot en el inicio antes).
#   - Al llegar al FIN (o si algo falla) tambien se reinicia y queda esperando el BOTON.
# Dejarlo corriendo y desconectar la laptop:
#   nohup ./arrancar.sh > arranque.log 2>&1 &
# Ver lo que pasa (desde otra sesion SSH):  tail -f arranque.log
# Detenerlo:                                 ./detener.sh
cd "$(dirname "$0")" || exit 1
[ $# -eq 0 ] && set -- total
rm -f .detener
while [ ! -f .detener ]; do
  echo "=== $(date '+%H:%M:%S') robot_total.py $* : esperando el BOTON"
  python3 -u robot_total.py "$@" --reiniciar-al-parar
  codigo=$?
  case $codigo in
    3) echo "=== $(date '+%H:%M:%S') BOTON en marcha: corrida cortada, reinicio" ;;
    0) echo "=== $(date '+%H:%M:%S') corrida terminada, reinicio" ;;
    *) echo "=== $(date '+%H:%M:%S') termino con error (codigo $codigo), reinicio en 3 s"; sleep 1 ;;
  esac
  sleep 2
done
rm -f .detener
echo "=== $(date '+%H:%M:%S') arrancar.sh detenido"
