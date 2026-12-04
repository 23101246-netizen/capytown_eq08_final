#!/usr/bin/env bash
# Calibración de la cámara del carrito con el damero, paso a paso, desde el escritorio del robot (pi@roscar4).
# NO mueve el robot y NO necesita ROS ni el bringup: solo abre la cámara.
#
#   cd ~/capytown_eq08_final-main
#   bash scripts/camara/calibrar_camara_carro.sh revisar            # 1. ¿Python tiene OpenCV? ¿cuál /dev/videoN es la cámara?
#   bash scripts/camara/calibrar_camara_carro.sh capturar           # 2. guarda 25 fotos del damero (moverlo frente a la cámara)
#   bash scripts/camara/calibrar_camara_carro.sh calcular 20        # 3. calcula la matriz; 20 = lado del cuadro medido en mm
#   bash scripts/camara/calibrar_camara_carro.sh validar            # 4a. 10 fotos nuevas: ¿el modelo sirve en imágenes nuevas?
#   bash scripts/camara/calibrar_camara_carro.sh distancia 28       # 4b. damero de frente a 28 cm (regla): ¿mide 28 cm?
#
# Todo se guarda en el contenedor en /root/calibracion_camara/ y se copia al terminar cada paso a
# ~/calibracion_camara/ del Pi. La cámara se toma de ~/calibracion_camara/camara.txt (la anota el paso
# "revisar" si encuentra una sola) o de la variable CAMARA:  CAMARA=/dev/video2 bash ... capturar

set -u
CONT=${CONTENEDOR:-ros2_dev}
RAIZ=$(cd "$(dirname "$0")/../.." && pwd)
DESTINO=/root/capytown_eq08_final
DATOS=/root/calibracion_camara
LOCAL=$HOME/calibracion_camara
PASO=${1:-}
VALOR=${2:-}

uso() { sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'; }
[ -n "$PASO" ] || { uso; exit 1; }

if ! command -v docker >/dev/null 2>&1; then
  echo "ERROR: no hay docker en esta terminal. Corre esto en el escritorio del robot (pi@roscar4), no dentro del contenedor." >&2
  exit 1
fi
DOCKER=docker
$DOCKER ps >/dev/null 2>&1 || DOCKER="sudo docker"
if ! $DOCKER ps --format '{{.Names}}' | grep -qx "$CONT"; then
  echo "ERROR: el contenedor $CONT no está corriendo. Contenedores activos:" >&2
  $DOCKER ps --format '  {{.Names}}' >&2
  exit 1
fi

# Copia el repositorio al contenedor (los datos de la calibración viven fuera, en $DATOS, y no se pierden)
$DOCKER exec "$CONT" rm -rf "$DESTINO"
$DOCKER cp "$RAIZ" "$CONT:$DESTINO" || { echo "ERROR: no se pudo copiar el repositorio al contenedor" >&2; exit 1; }
$DOCKER exec "$CONT" mkdir -p "$DATOS"
mkdir -p "$LOCAL"

# Corre el script de calibración dentro del contenedor
py() { $DOCKER exec -it "$CONT" bash -c "cd $DESTINO && python3 scripts/camara/calibrar_damero.py $*"; }
# Copia los resultados del contenedor al Pi
traer() { $DOCKER cp "$CONT:$DATOS/." "$LOCAL/" 2>/dev/null && echo "(copiado a $LOCAL/ en el Pi)"; }

CAMARA=${CAMARA:-}
if [ -z "$CAMARA" ] && [ -f "$LOCAL/camara.txt" ]; then CAMARA=$(head -1 "$LOCAL/camara.txt"); fi

necesita_camara() {
  if [ -z "$CAMARA" ]; then
    echo "ERROR: no sé qué cámara usar. Corre primero el paso 'revisar', o indícala: CAMARA=/dev/video0 bash $0 $PASO $VALOR" >&2
    exit 1
  fi
  echo "Cámara: $CAMARA"
}

case "$PASO" in
  revisar)
    echo "== 1/3 ¿Python del contenedor tiene OpenCV, numpy y yaml?"
    if ! $DOCKER exec "$CONT" python3 -c "import cv2, numpy, yaml; cv2.aruco; print('OK: OpenCV', cv2.__version__, '| numpy', numpy.__version__)"; then
      echo "FALTA algo de lo anterior. Plan B: instalar la rueda de OpenCV que va en la carpeta detector_respaldo/ (ver la guía, sección 'Si falta OpenCV')." >&2
      exit 1
    fi
    echo "== 2/3 ¿El contenedor ve la cámara?"
    if ! $DOCKER exec "$CONT" bash -c 'ls -l /dev/video* 2>/dev/null'; then
      echo "El contenedor NO ve ninguna /dev/video*. En el Pi (fuera del contenedor) hay: $(ls /dev/video* 2>/dev/null | tr '\n' ' ')" >&2
      echo "Anótalo en la bitácora y avisa: el contenedor se creó sin acceso a la cámara." >&2
      exit 1
    fi
    echo "== 3/3 Probando cada cámara (unos segundos)..."
    FUENTES=$($DOCKER exec "$CONT" bash -c 'ls /dev/video* | head -8 | paste -sd, -')
    $DOCKER exec "$CONT" rm -f "$DATOS/camara.txt"
    py camaras --fuentes "$FUENTES" --salida "$DATOS/fotos_camaras" --anotar-elegida "$DATOS/camara.txt"
    CODIGO=$?
    rm -f "$LOCAL/camara.txt"
    traer
    [ -f "$LOCAL/camara.txt" ] && echo "Cámara elegida: $(cat "$LOCAL/camara.txt") (anotada en $LOCAL/camara.txt)"
    exit $CODIGO ;;
  capturar)
    necesita_camara
    echo "Mueve el damero DESPACIO frente a la cámara y detente un segundo en cada pose. Ctrl+C para terminar antes."
    py capturar --camara "$CAMARA" --ancho 640 --alto 480 --objetivo "${VALOR:-25}" --max-segundos 600 --salida "$DATOS/imagenes"
    CODIGO=$?; traer; exit $CODIGO ;;
  calcular)
    [ -n "$VALOR" ] || { echo "ERROR: falta el lado del cuadro en mm, medido con regla. Ejemplo: bash $0 calcular 20" >&2; exit 1; }
    py calcular --imagenes "$DATOS/imagenes" --cuadro-mm "$VALOR" --salida "$DATOS/camara_calibrada.yaml" --sobrescribir
    CODIGO=$?; traer
    [ $CODIGO -eq 0 ] && echo "Resultado: $LOCAL/camara_calibrada.yaml"
    exit $CODIGO ;;
  validar)
    necesita_camara
    $DOCKER exec "$CONT" rm -rf "$DATOS/validacion"
    echo "Toma 10 fotos NUEVAS del damero (igual que en 'capturar')."
    py capturar --camara "$CAMARA" --ancho 640 --alto 480 --objetivo 10 --max-segundos 300 --salida "$DATOS/validacion" \
      && py validar --camara-yaml "$DATOS/camara_calibrada.yaml" --imagenes "$DATOS/validacion"
    CODIGO=$?; traer; exit $CODIGO ;;
  distancia)
    necesita_camara
    [ -n "$VALOR" ] || { echo "ERROR: falta la distancia medida con regla en cm. Ejemplo: bash $0 distancia 28" >&2; exit 1; }
    py distancia --camara-yaml "$DATOS/camara_calibrada.yaml" --camara "$CAMARA" --regla-cm "$VALOR"
    exit $? ;;
  *)
    uso; exit 1 ;;
esac
