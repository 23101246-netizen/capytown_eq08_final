#!/usr/bin/env bash
# Parte de cuadrado_una_terminal.sh que corre DENTRO del contenedor ros2_dev. No se llama a mano.
# Arranca el bringup si hace falta, espera /odom, revisa /cmd_vel y corre el cuadrado. Al salir publica ceros.

# Los setup.bash de ROS usan variables sin definir: se cargan ANTES de activar set -u
source /opt/ros/humble/setup.bash
[ -f /root/yahboomcar_ws/install/setup.bash ] && source /root/yahboomcar_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-8}
cd "$(dirname "$0")/../.." || exit 1
mkdir -p experimentos/cuadrado
LANZADO=""

# Publica ceros en /cmd_vel durante 1 s
parar() {
  timeout 4 ros2 topic pub -r 10 -t 10 /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1
}

# Al salir: ceros y cierre del bringup que abrimos
limpiar() {
  echo "Publicando ceros en /cmd_vel..."
  parar
  if [ -n "$LANZADO" ]; then
    echo "Cerrando el bringup..."
    kill -INT "$LANZADO" 2>/dev/null
    sleep 3
    kill "$LANZADO" 2>/dev/null
  fi
}
trap limpiar EXIT
trap 'exit 130' INT TERM

if ros2 node list 2>/dev/null | grep -q odom_corrector; then
  echo "El bringup ya está corriendo: se usa ese."
else
  LOG=experimentos/cuadrado/bringup_$(date +%Y%m%d_%H%M%S).log
  echo "Arrancando el bringup (registro en $LOG)..."
  # shellcheck disable=SC2086
  ros2 launch capytown_esan bringup.launch.py ${WHEEL:-} >"$LOG" 2>&1 &
  LANZADO=$!
fi

echo "Esperando /odom (hasta 60 s)..."
OK=0
for _ in $(seq 1 6); do
  # cada intento crea un nodo nuevo, y en el Pi el descubrimiento puede tardar varios segundos
  if timeout 10 ros2 topic echo --once /odom >/dev/null 2>&1; then OK=1; break; fi
done
if [ "$OK" != 1 ]; then
  echo "ERROR: no llega /odom. Revisa el registro del bringup en experimentos/cuadrado/ y que el robot esté encendido." >&2
  [ -n "$LANZADO" ] && tail -20 experimentos/cuadrado/bringup_*.log 2>/dev/null
  exit 2
fi

N_CORR=$(ros2 node list 2>/dev/null | grep -c odom_corrector)
if [ "$N_CORR" -gt 1 ]; then
  echo "ERROR: hay $N_CORR odom_corrector a la vez (un bringup viejo sigue vivo). Reinicia el contenedor o ciérralo." >&2
  exit 2
fi
PUB=$(ros2 topic info /cmd_vel 2>/dev/null | sed -n 's/^Publisher count: //p')
if [ -n "$PUB" ] && [ "$PUB" -gt 0 ]; then
  echo "ERROR: ya hay $PUB programa(s) publicando en /cmd_vel (¿teleop abierto?). Ciérralos antes de seguir." >&2
  ros2 topic info /cmd_vel -v 2>/dev/null | grep -i 'node name'
  exit 2
fi
grep -h -o 'b_eff=[0-9.]*' experimentos/cuadrado/bringup_*.log 2>/dev/null | tail -1

if [ "${1:-}" != "docente" ]; then
  python3 scripts/roscar/cuadrado.py "$@"
  exit $?
fi

# Nodo del docente (RC-1) con las ganancias del ROSCar 4 y el límite de giro del GranPrix (0.8 rad/s)
EXP=${2:-cuadrado}
case "$EXP" in recta|giro90|cuadrado|cuadrado_abierto) ;; *) echo "ERROR: experimento '$EXP' (usa recta, giro90, cuadrado o cuadrado_abierto)" >&2; exit 2;; esac
CSV=$(pwd)/experimentos/cuadrado/docente_${EXP}_$(date +%Y%m%d_%H%M%S).csv
ARGS="-p experimento:=$EXP -p linear_speed:=0.10 -p side:=2.0 -p kp:=3.0 -p ki:=0.0 -p kd:=8.0 \
 -p kp_yaw:=1.0 -p ki_yaw:=0.2 -p kd_yaw:=0.6 -p max_angular:=0.8 -p log_csv:=$CSV"
echo "Nodo del docente, experimento $EXP:"
echo "  $ARGS"
echo "OJO: este nodo arranca SOLO apenas recibe /odom. Cuando diga FIN, pulsa Ctrl+C."
read -r -p "Mano en el interruptor y zona libre. Escribe MOVER para empezar: " RESP
if [ "$RESP" != "MOVER" ]; then echo "Cancelado. No se movió nada."; exit 1; fi
cd /root/cuadrado_rc1 || exit 2
# shellcheck disable=SC2086
python3 cuadrado_controller.py --ros-args $ARGS
echo "CSV: $CSV"
