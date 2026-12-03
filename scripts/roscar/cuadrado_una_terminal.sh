#!/usr/bin/env bash
# Cuadrado con UNA sola terminal, desde el escritorio del robot (host del Pi, fuera del contenedor).
#
#   cd ~/capytown_eq08_final-main
#   bash scripts/roscar/cuadrado_una_terminal.sh                  # cuadrado de 2 m en lazo cerrado
#   bash scripts/roscar/cuadrado_una_terminal.sh --lados 1 --lado 1.0   # solo una recta de 1 m y un giro
#   bash scripts/roscar/cuadrado_una_terminal.sh --modo abierto   # comparación en lazo abierto
#   bash scripts/roscar/cuadrado_una_terminal.sh docente          # nodo del docente (RC-1), experimento cuadrado
#   bash scripts/roscar/cuadrado_una_terminal.sh docente giro90   # nodo del docente: solo un giro de 90°
#
# El nodo del docente (cuadrado_controller.py + core_cuadrado.py) NO está en el repositorio: se busca en la
# carpeta cuadrado_rc1/ junto al repositorio o en ~/cuadrado_rc1/.
#
# Qué hace: copia este repositorio al contenedor ros2_dev, arranca el bringup si no está corriendo (con la
# calibración del ROSCar 4 si el robot se llama roscar4), espera /odom, comprueba que nadie más publique en
# /cmd_vel y corre scripts/roscar/cuadrado.py (que pide escribir MOVER). Al terminar o con Ctrl+C publica ceros
# y cierra el bringup que haya abierto. Los CSV quedan en ~/resultados_cuadrado/ del Pi.

set -u
CONT=${CONTENEDOR:-ros2_dev}
RAIZ=$(cd "$(dirname "$0")/../.." && pwd)
DESTINO=/root/capytown_eq08_final

if ! command -v docker >/dev/null 2>&1; then
  echo "ERROR: no hay docker en esta terminal. Corre este script en el escritorio del robot (pi@roscar4), no dentro del contenedor." >&2
  exit 1
fi
DOCKER=docker
$DOCKER ps >/dev/null 2>&1 || DOCKER="sudo docker"
if ! $DOCKER ps --format '{{.Names}}' | grep -qx "$CONT"; then
  echo "ERROR: el contenedor $CONT no está corriendo. Contenedores activos:" >&2
  $DOCKER ps --format '  {{.Names}}' >&2
  exit 1
fi

WHEEL=""
if [ "$(hostname)" = "roscar4" ]; then
  WHEEL="wheel_params:=$DESTINO/scripts/historicos/rc1/wheel_params_g8.yaml"
  echo "Robot roscar4: se usa la calibración wheel_params_g8.yaml (r=0.03145, b_eff=0.2138)."
else
  echo "AVISO: el robot no se llama roscar4 ($(hostname)): bringup SIN wheel_params_g8.yaml."
fi

if [ "${1:-}" = "docente" ]; then
  RC1=""
  for d in "$RAIZ/../cuadrado_rc1" "$HOME/cuadrado_rc1"; do
    [ -f "$d/cuadrado_controller.py" ] && [ -f "$d/core_cuadrado.py" ] && RC1=$(cd "$d" && pwd) && break
  done
  if [ -z "$RC1" ]; then
    echo "ERROR: no encuentro cuadrado_rc1/ (con cuadrado_controller.py y core_cuadrado.py) junto al repositorio ni en ~/" >&2
    exit 1
  fi
  echo "Nodo del docente: $RC1 (sha256 $(sha256sum "$RC1/cuadrado_controller.py" | cut -c1-16); el del RC-1 empieza por d618e71722c4153d)"
  $DOCKER exec "$CONT" rm -rf /root/cuadrado_rc1
  $DOCKER cp "$RC1" "$CONT:/root/cuadrado_rc1" || { echo "ERROR: no se pudo copiar cuadrado_rc1 al contenedor" >&2; exit 1; }
fi

echo "Copiando el repositorio al contenedor ($CONT:$DESTINO)..."
$DOCKER exec "$CONT" rm -rf "$DESTINO"
$DOCKER cp "$RAIZ" "$CONT:$DESTINO" || { echo "ERROR: no se pudo copiar el repositorio al contenedor" >&2; exit 1; }

$DOCKER exec -it -e WHEEL="$WHEEL" "$CONT" bash "$DESTINO/scripts/roscar/cuadrado_en_contenedor.sh" "$@"
CODIGO=$?

mkdir -p ~/resultados_cuadrado
$DOCKER cp "$CONT:$DESTINO/experimentos/cuadrado/." ~/resultados_cuadrado/ 2>/dev/null \
  && echo "Resultados copiados a ~/resultados_cuadrado/ (en el escritorio del robot)."
exit $CODIGO
