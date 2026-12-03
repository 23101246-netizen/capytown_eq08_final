#!/usr/bin/env bash
# Diagnóstico de solo lectura del ROSCar: no cambia parámetros ni mueve el carrito.

# falla si se usa una variable sin definir
set -u
# raíz del repositorio
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
# archivo de salida: argumento 1 o uno con fecha
OUT=${1:-"$ROOT/experimentos/dia01_roscar/diagnostico_$(date +%Y%m%d_%H%M%S).txt"}
# crea la carpeta de salida
mkdir -p "$(dirname "$OUT")"
# copia la salida a pantalla y archivo
exec > >(tee "$OUT") 2>&1
# ejecuta un comando con límite de 8 s y avisa si falla
run(){ printf '\n$ '; printf '%q ' "$@"; printf '\n'; timeout 8s "$@"; local rc=$?; if ((rc!=0)); then echo "AVISO: salida $rc (revisar; 124 = tiempo límite)"; fi; return 0; }
echo "=== GranPrix G8: diagnóstico $(date -Is) ==="
run hostname
run hostname -I
# variables de ROS
printf 'ROS_DISTRO=%s\nROS_DOMAIN_ID=%s\nROS_LOCALHOST_ONLY=%s\n' "${ROS_DISTRO:-no definido}" "${ROS_DOMAIN_ID:-no definido}" "${ROS_LOCALHOST_ONLY:-no definido}"
# avisa si el dominio no es 8
[[ "${ROS_DOMAIN_ID:-}" == 8 ]] || echo 'AVISO: ROS_DOMAIN_ID no es 8 (valor del GranPrix para eq08)'
[[ "${ROS_LOCALHOST_ONLY:-}" == 1 ]] || echo 'AVISO: ROS_LOCALHOST_ONLY no es 1 (valor del GranPrix)'
run python3 --version
# comprueba PyYAML
python3 -c 'import yaml; print("PyYAML", yaml.__version__)' 2>/dev/null || echo 'AVISO: este python3 no tiene PyYAML: las configuraciones YAML del carrito no se podrán cargar aquí (pip install pyyaml o apt install python3-yaml)'
# detector AprilTag: pupil-apriltags o, si falta, el respaldo con cv2.aruco (vision/detector_aruco.py)
python3 -c 'import pupil_apriltags; print("detector AprilTag: pupil-apriltags")' 2>/dev/null \
  || (cd "$ROOT" && python3 -c 'from vision import detector_aruco as d; print("detector AprilTag: respaldo,", d.disponible())' 2>/dev/null) \
  || echo 'AVISO: sin detector AprilTag: no hay pupil-apriltags y este OpenCV no trae aruco con tag36h11 (no habrá visión)'
# contenedores (si hay docker)
if command -v docker >/dev/null; then run docker ps --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'; fi
# espacio en disco
run df -h .
# cámaras y puertos serie
run bash -c 'ls -l /dev/video* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true'
# sin ros2 no se puede seguir
if ! command -v ros2 >/dev/null; then echo 'ERROR: ros2 no está disponible. Cargar el entorno autorizado. En RC-0/RC-1 ROS 2 estaba dentro del contenedor ros2_dev (bash ~/ros2_humble.sh).'; exit 1; fi
# nodos activos
run ros2 node list
# tópicos y sus tipos
run ros2 topic list -t
# quién publica y escucha el mando
run ros2 topic info /cmd_vel -v
# información y una muestra de cada tópico
for topic in /odom /odom_raw /imu /scan /battery /battery_state; do
  run ros2 topic info "$topic" -v
  if [[ "$topic" != /scan ]]; then run ros2 topic echo "$topic" --once; fi
done
# mide la frecuencia de un tópico durante 6 s
hz(){ printf '\n$ ros2 topic hz %s (6 s)\n' "$1"; PYTHONUNBUFFERED=1 timeout -s INT 6s ros2 topic hz "$1" 2>&1 | grep -E 'average rate|min:|does not appear' | tail -n 2; return 0; }
hz /odom
hz /imu
# parámetros del corrector de odometría
run ros2 param dump /odom_corrector
# quién publica la TF
run ros2 topic info /tf -v
run ros2 topic list -t
echo "=== Fin. Archivo: $OUT ==="
