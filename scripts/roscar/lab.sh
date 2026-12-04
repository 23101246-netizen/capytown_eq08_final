#!/usr/bin/env bash
# Pruebas del día de laboratorio con UNA terminal. Corre DENTRO del contenedor ros2_dev; desde el Pi se llama así:
#
#   docker exec -it ros2_dev bash /root/capytown_eq08_final/scripts/roscar/lab.sh <prueba> [opciones]
#
# Pruebas (en este orden; las marcadas MUEVE piden escribir MOVER antes de moverse):
#   chequeo                     librerías (numpy, cv2, aruco, pupil_apriltags), cámaras y tópicos. No mueve nada
#   giros                MUEVE  4 × 90° en el sitio con el giroscopio; imprime la escala real/odom
#   cuadrado [lado_m]    MUEVE  cuadrado con el giroscopio (0.8 m = una baldosa por defecto)
#   analizar [csv]              resumen del último CSV del cuadrado (o del que se indique)
#   tag [id]                    ve si la cámara detecta el tag (sin calibrar). No mueve nada
#   focal-capturar              etapa 2: fotos del tag a 15, 20, 25, 30, 35 y 40 cm (pide mover el tag a mano)
#   focal-calcular              etapa 2: calcula la focal con esas fotos
#   validar z_cm x_cm dth       etapa 2: una medición contra lo medido con regla (repetir ~10 veces)
#   resumen                     etapa 2: p95 de la validación (pasa con ≤ 1 cm y ≤ 2°)
#   montaje x,y,yaw             etapa 3: robot sobre la cruz; x,y,yaw del tag en el dock medido con cinta
#   convertir                   etapa 3: pose del robot respecto del dock (mover a mano y comparar con cinta)
#   acople [estacion]           etapa 4: cámara + tag en ROS y el acople SOLO CALCULANDO (no publica)
#   acople-mover [estacion] MUEVE  etapa 4: lo mismo, moviendo el robot
#   vuelta-revisar              etapa 5: muestra las órdenes de la misión sin lanzar nada
#
# Lo que sale queda en experimentos/ dentro del contenedor (sacar con docker cp al terminar).
# Siempre alguien con la mano en el interruptor del robot.

source /opt/ros/humble/setup.bash
[ -f /root/yahboomcar_ws/install/setup.bash ] && source /root/yahboomcar_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-8}
export ROS_LOCALHOST_ONLY=0  # igual que el driver del robot; con 1 no se ven
RAIZ="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$RAIZ" || exit 1
export PYTHONPATH="$RAIZ${PYTHONPATH:+:$PYTHONPATH}"
WHEEL="$RAIZ/scripts/historicos/rc1/wheel_params_g8.yaml"
CAM_DIR=experimentos/dia_lab/camara
CAM_YAML=$CAM_DIR/camara_calibrada.yaml
TAMANO=${TAMANO_MM:-60}
[[ $TAMANO == *.* ]] && TAMANO_F=$TAMANO || TAMANO_F=$TAMANO.0  # el nodo declara tamano_mm como decimal
mkdir -p experimentos/cuadrado "$CAM_DIR"
HIJOS=()

# Cierra lo que abrió este script (bringup, nodos de cámara)
limpiar() {
  for pid in "${HIJOS[@]}"; do
    kill -INT "$pid" 2>/dev/null
  done
  sleep 1
  for pid in "${HIJOS[@]}"; do
    kill "$pid" 2>/dev/null
  done
}
trap limpiar EXIT
trap 'exit 130' INT TERM

# Arranca el bringup del robot si no está corriendo y espera a que /odom aparezca
bringup() {
  if pgrep -f "bringup.launch.py" >/dev/null; then
    echo "El bringup ya está corriendo: se usa ese."
    return
  fi
  local log
  log=experimentos/cuadrado/bringup_$(date +%Y%m%d_%H%M%S).log
  echo "Arrancando el bringup (registro en $log); espera 10 s..."
  ros2 launch capytown_esan bringup.launch.py wheel_params:="$WHEEL" >"$log" 2>&1 &
  HIJOS+=($!)
  sleep 10
}

# Arranca los nodos de cámara (imagen y tag) si nadie publica imagen
camara_ros() {
  local id=$1
  [ -f "$CAM_YAML" ] || { echo "Falta $CAM_YAML: haz antes focal-capturar y focal-calcular"; exit 1; }
  if pgrep -f camara_usb_node.py >/dev/null; then
    echo "La cámara ya publica."
  else
    python3 carrito/nodos/camara_usb_node.py --ros-args -p dispositivo:=/dev/video0 -p ancho:=640 -p alto:=480 \
      >experimentos/dia_lab/camara_usb.log 2>&1 &
    HIJOS+=($!)
  fi
  python3 carrito/nodos/camara_apriltag_node.py --ros-args -p camara_yaml:="$CAM_YAML" -p tamano_mm:="$TAMANO_F" \
    -p tag_id:="$id" >experimentos/dia_lab/camara_tag.log 2>&1 &
  HIJOS+=($!)
  echo "Nodos de cámara arrancando; espera 6 s..."
  sleep 6
}

prueba=${1:-ayuda}
shift || true
case "$prueba" in
  chequeo)
    python3 - <<'EOF'
import importlib, platform
print('Python', platform.python_version())
for m in ('numpy', 'cv2', 'yaml', 'pupil_apriltags'):
    try:
        mod = importlib.import_module(m)
        print(f'OK     {m} {getattr(mod, "__version__", "")}')
    except Exception as e:
        print(f'FALTA  {m}: {e}')
try:
    import cv2
    print('OK     cv2.aruco con DICT_APRILTAG_36h11' if hasattr(cv2, 'aruco') and hasattr(cv2.aruco, 'DICT_APRILTAG_36h11')
          else 'FALTA  cv2.aruco: sin pupil_apriltags no hay detector')
except Exception:
    pass
EOF
    echo "Cámaras visibles dentro del contenedor:"; ls /dev/video* 2>/dev/null || echo "FALTA  ninguna /dev/video* (el contenedor no ve la cámara)"
    bringup
    echo "Tópicos de imagen, /imu y /odom:"; ros2 topic list 2>/dev/null | grep -E "image|camera|/imu|/odom" || echo "(ninguno)"
    ;;
  giros)
    bringup
    python3 scripts/roscar/cuadrado.py --solo-giros --yaw imu "$@"
    ;;
  cuadrado)
    lado=${1:-0.8}
    shift || true
    bringup
    python3 scripts/roscar/cuadrado.py --lado "$lado" --yaw imu "$@"
    ;;
  analizar)
    csv=${1:-$(ls -t experimentos/cuadrado/*.csv 2>/dev/null | head -1)}
    [ -n "$csv" ] || { echo "No hay CSV en experimentos/cuadrado"; exit 1; }
    echo "CSV: $csv"
    shift || true
    python3 scripts/roscar/analizar_cuadrado.py "$csv" "$@"
    ;;
  tag)
    python3 scripts/camara/medir_tag.py una --camara 0 --fov-h 60 --tamano-mm "$TAMANO" --tag-id "${1:-1}"
    ;;
  focal-capturar)
    python3 scripts/camara/calibrar_focal.py capturar --camara 0 --ancho 640 --alto 480 --distancias 15,20,25,30,35,40 \
      --tamano-mm "$TAMANO" --tag-id 1 --salida "$CAM_DIR/"
    ;;
  focal-calcular)
    python3 scripts/camara/calibrar_focal.py calcular --csv "$CAM_DIR/capturas.csv" --tamano-mm "$TAMANO" "$@"
    ;;
  validar)
    [ $# -ge 3 ] || { echo "Uso: lab.sh validar z_cm x_cm dth_grados   (lo medido con regla)"; exit 1; }
    python3 scripts/camara/medir_tag.py comparar --camara 0 --camara-yaml "$CAM_YAML" --tag-id 1 \
      --esperado-z-cm "$1" --esperado-x-cm "$2" --esperado-dth "$3" --csv "$CAM_DIR/validacion.csv"
    ;;
  resumen)
    python3 scripts/camara/medir_tag.py resumen --csv "$CAM_DIR/validacion.csv"
    ;;
  montaje)
    [ $# -ge 1 ] || { echo "Uso: lab.sh montaje x_m,y_m,yaw_deg   (tag en el dock, medido con cinta; ej. 0.36,0.0,0)"; exit 1; }
    python3 scripts/camara/medir_tag.py una --camara 0 --camara-yaml "$CAM_YAML" --tag-id 1 > experimentos/dia_lab/tag_sobre_cruz.json \
      && python3 scripts/roscar/pose_dock.py montaje --json experimentos/dia_lab/tag_sobre_cruz.json --tag-en-dock "$1"
    echo "Copia camara_en_robot y tag_en_dock a carrito/config/marcos.yaml (dentro del contenedor) y anótalo."
    ;;
  convertir)
    python3 scripts/camara/medir_tag.py una --camara 0 --camara-yaml "$CAM_YAML" --tag-id "${1:-1}" \
      | python3 scripts/roscar/pose_dock.py convertir
    ;;
  acople|acople-mover)
    est=${1:-1}
    bringup
    camara_ros "$est"
    extra=()
    [ "$prueba" = acople-mover ] && extra=(--ejecutar --zona-segura)
    python3 scripts/roscar/prueba_acople.py ensayo --estacion "$est" --csv experimentos/dia_lab/acople.csv "${extra[@]}"
    ;;
  vuelta-revisar)
    python3 -m carrito.arranque robot --cmd-topic /cmd_vel --camara-yaml "$CAM_YAML" --tamano-mm "$TAMANO" \
      --con-estacion-falsa --dry-run
    ;;
  *)
    sed -n '2,24p' "$0"
    ;;
esac
