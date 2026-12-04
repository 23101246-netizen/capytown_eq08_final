#!/usr/bin/env bash
# Graba lo necesario para los cinco CSV de evidencia. SOLO GRABA: no publica nada ni mueve el robot.
# Corre DENTRO del contenedor ros2_dev, en la misma orden que el bringup (con dos terminales separadas
# el 3-dic no se veían los tópicos). Ver docs/evidencia_csv.md.
#
#   bash scripts/roscar/grabar_tanda.sh [nombre_tanda] [host_broker]
#
# Deja en experimentos/<nombre_tanda>/:
#   bags/tanda/           ros2 bag (sqlite3) con /odom /imu /battery... -> sensores.csv
#   mensajes_crudo.txt    todo el broker MQTT (si hay mosquitto_sub o paho) -> mensajes.csv e intervenciones
# La misión debe lanzarse con resultados_dir:=experimentos/<nombre_tanda>/resultados para que deje
# eventos.jsonl y pits.csv (-> vueltas.csv y pits.csv). Ctrl+C cierra todo bien (el bag necesita SIGINT
# para escribir metadata.yaml).

set -u
NOMBRE=${1:-tanda_$(date +%Y%m%d_%H%M%S)}
BROKER=${2:-${GRANPRIX_BROKER:-192.168.50.10}}
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f /root/yahboomcar_ws/install/setup.bash ] && source /root/yahboomcar_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-8}
cd "$(dirname "$0")/../.." || exit 1
DIR=experimentos/$NOMBRE
if [ -e "$DIR/bags/tanda" ]; then
  echo "ERROR: $DIR/bags/tanda ya existe. Usa otro nombre para no pisar una tanda." >&2
  exit 2
fi
mkdir -p "$DIR/bags" "$DIR/resultados"

# Aviso si el año es imposible (el Pi arranca con la fecha mal y los CSV saldrían con hora equivocada)
if [ "$(date +%Y)" -lt 2026 ]; then
  echo "AVISO: la fecha del sistema es $(date). Corrígela antes de grabar (ver docs/procedimiento_laboratorio_roscar.md)." >&2
fi

TOPICOS="/odom /odom_raw /cmd_vel /tf /tf_static /imu /battery /battery_state /pit/medicion /pit/calibracion /tag/pose /scan"
PIDS=""

# Ctrl+C: SIGINT a cada grabador y espera a que cierren
cerrar() {
  echo
  echo "Cerrando grabaciones..."
  for p in $PIDS; do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for p in $PIDS; do kill "$p" 2>/dev/null; done
  echo "Listo. Para los CSV:"
  echo "  python3 evidencia/generar_csv.py todo --tanda $DIR --salida $DIR/evidencia"
}
trap cerrar EXIT
trap 'exit 130' INT TERM

# shellcheck disable=SC2086
ros2 bag record -s sqlite3 -o "$DIR/bags/tanda" $TOPICOS >"$DIR/bag.log" 2>&1 &
PIDS="$PIDS $!"
echo "Bag: $DIR/bags/tanda (registro en $DIR/bag.log)"

if command -v mosquitto_sub >/dev/null 2>&1; then
  ARGS=(-h "$BROKER" -t '#' -v -F '%U\t%t\t%q\t%r\t%p')
  [ -n "${GRANPRIX_MQTT_USUARIO:-}" ] && ARGS+=(-u "$GRANPRIX_MQTT_USUARIO")
  [ -n "${GRANPRIX_MQTT_CLAVE:-}" ] && ARGS+=(-P "$GRANPRIX_MQTT_CLAVE")
  mosquitto_sub "${ARGS[@]}" >"$DIR/mensajes_crudo.txt" 2>"$DIR/mqtt.log" &
  PIDS="$PIDS $!"
  echo "MQTT: $BROKER -> $DIR/mensajes_crudo.txt (mosquitto_sub)"
elif python3 -c 'import paho.mqtt.client' 2>/dev/null; then
  python3 evidencia/generar_csv.py grabar-mqtt --host "$BROKER" --usuario "${GRANPRIX_MQTT_USUARIO:-}" \
    --salida "$DIR/mqtt/mensajes.csv" >"$DIR/mqtt.log" 2>&1 &
  PIDS="$PIDS $!"
  echo "MQTT: $BROKER -> $DIR/mqtt/mensajes.csv (paho)"
else
  echo "AVISO: no hay mosquitto_sub ni paho-mqtt aquí: mensajes.csv quedará PENDIENTE." >&2
  echo "       Grábalo desde la PC o el host del Pi con el comando de docs/evidencia_csv.md." >&2
fi

sleep 8
if ! timeout 3 ros2 topic echo --once /odom >/dev/null 2>&1; then
  echo "AVISO: no se ve /odom desde aquí. ¿Está el bringup en este mismo contenedor y con ROS_DOMAIN_ID=$ROS_DOMAIN_ID?" >&2
fi
echo "Grabando la tanda '$NOMBRE'. Anota intervenciones con:"
echo "  python3 evidencia/generar_csv.py anotar --archivo $DIR/intervenciones_manual.csv --tipo fisica --origen juez --descripcion '...'"
echo "Ctrl+C para terminar."
wait
