#!/usr/bin/env bash
# Parada por software: publica velocidad cero en el tópico de mando durante unos segundos.
# Úsalo tras cortar un script con Ctrl+C (en RC-0 el robot siguió con la última orden) o si algo no se detuvo.
# NO sustituye la parada física: siempre debe haber alguien con la mano en el interruptor.
#
#   bash scripts/roscar/parar.sh              # /cmd_vel, 3 s a 10 Hz
#   bash scripts/roscar/parar.sh /cmd_vel 5   # tópico y segundos

set -u
TOPICO=${1:-/cmd_vel}
SEGUNDOS=${2:-3}
if ! command -v ros2 >/dev/null; then
  echo 'ERROR: ros2 no está disponible en esta terminal (entrar al contenedor y cargar el entorno de ROS 2).' >&2
  exit 1
fi
VECES=$((SEGUNDOS * 10))
echo "Publicando ceros en $TOPICO durante ${SEGUNDOS} s (dominio ${ROS_DOMAIN_ID:-sin definir})..."
ros2 topic pub -r 10 -t "$VECES" "$TOPICO" geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' >/dev/null
echo 'Listo. Si el robot sigue moviéndose: interruptor físico.'
