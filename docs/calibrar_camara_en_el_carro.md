# Calibrar la cámara del carrito (ROSCar 4), paso a paso

Guía corta para hacerlo en el laboratorio. Usa el damero (tablero de ajedrez) y el script
`scripts/camara/calibrar_camara_carro.sh`, que hace todo dentro del contenedor `ros2_dev` con un solo comando por paso.
Los detalles técnicos están en [`procedimiento_calibracion_damero.md`](procedimiento_calibracion_damero.md).

**No mueve el robot.** No usa ROS ni el bringup: solo abre la cámara. Tarda unos 30 minutos.

## Para qué sirve

En cada pit el carrito mira el AprilTag del dock (a unos 28 cm) y calcula dónde está. Para pasar de píxeles a
centímetros necesita conocer su cámara: la **focal** (cuánto "agranda"), el **centro** de la imagen y la
**distorsión** del lente (las rectas que salen curvas en los bordes). Esos números juntos son la **matriz de la
cámara K** y los coeficientes `k1, k2`. Quedan guardados en `camara_calibrada.yaml`, que después lee el nodo
`camara_apriltag_node.py` (parámetro `camara_yaml`).

## Qué está probado y qué no

| | Estado |
|---|---|
| Cálculo de la calibración, validación y medida de distancia | **Simulado**: cámara sintética con focal y distorsión conocidas (pruebas en `tests/vision/test_calibracion_damero.py`). Recupera la focal con < 1 % de error |
| El script `calibrar_camara_carro.sh` | **Simulado** con un `docker` falso en la nube; nunca corrió en el Pi |
| Que el contenedor `ros2_dev` tenga OpenCV y vea `/dev/video*` | **Pendiente**: lo dice el paso 1 |
| Cuál de `/dev/video0`, `/dev/video1`... es la cámara | **Pendiente**: lo dice el paso 1 (en las webcam USB suele ser `video0`; `video1` suele ser de metadatos: **supuesto**) |
| Tolerancia de 1 cm en la prueba de distancia | **Propio** (no es del reto); el reto pide acople ≤ 4 cm y ≤ 6° |

## Lo que necesitas

- El damero impreso: `damero_9x6_20mm_A4.pdf` (carpeta `calibrar_camara/` del proyecto, o generarlo con
  `python3 scripts/camara/calibrar_damero.py crear --salida damero/`).
- Cartón grueso, tabla o carpeta dura, y cinta o pegamento.
- Una regla o cinta métrica en mm.
- La PC conectada a la wifi del carro (el Pi es `10.42.0.1`) y una terminal en el Pi (`ssh pi@10.42.0.1` o el
  escritorio del robot).
- Mejor entre dos: uno mueve el damero y el otro mira la terminal.

## Paso 0. Imprimir el damero

1. Imprime el PDF en A4 horizontal **al 100 %** ("tamaño real"). **Nunca** "ajustar a la página".
2. Abajo de la hoja hay una regla dibujada: mídela. **Debe medir 10 cm.** Si no, la impresora cambió la escala:
   vuelve a imprimir.
3. Pega la hoja en el cartón, bien estirada y **plana** (sin ondas ni burbujas). Un damero doblado arruina la calibración.
4. Mide con la regla el lado de **un cuadro** en mm. Debería dar 20. Anota lo que mida de verdad (por ejemplo 20 o 19.8):
   es el número del paso 3.

El damero tiene 10 × 7 cuadros, que son **9 × 6 esquinas interiores** (donde se tocan cuatro cuadros). El script ya
viene con 9 × 6: no hay que cambiar nada.

## Paso 0b. Pasar los archivos nuevos al Pi (sin internet)

El Pi no tiene internet, así que los archivos se llevan desde la PC con `scp` (copia por la wifi del carro).
En la **PC**, en la carpeta donde descargaste `calibrar_camara_carro.tar.gz`:
```bash
scp calibrar_camara_carro.tar.gz pi@10.42.0.1:/tmp/
```
- `scp` = copiar a otra máquina. `pi@10.42.0.1` = usuario `pi` en el carro. `/tmp/` = carpeta temporal del Pi.

En el **Pi**:
```bash
cd ~/capytown_eq08_final-main
tar -xzf /tmp/calibrar_camara_carro.tar.gz
```
- `cd` entra a la carpeta del repositorio. `tar -xzf` descomprime y deja los 4 archivos en su sitio
  (`scripts/camara/calibrar_camara_carro.sh`, `scripts/camara/calibrar_damero.py`, `vision/calibracion_damero.py`
  y esta guía). Solo reemplaza esos archivos.

## Paso 1. Revisar que todo esté listo

Antes: **no** lances el bringup. Si hay una terminal con el bringup corriendo, ciérrala con Ctrl+C: si un programa
tiene la cámara abierta, otro no puede usarla.

En el **Pi**, siempre desde `~/capytown_eq08_final-main`:
```bash
bash scripts/camara/calibrar_camara_carro.sh revisar
```
Hace tres cosas:
1. Comprueba que el Python del contenedor tenga OpenCV (`OK: OpenCV 4.x`). Si sale "FALTA", ve a
   [Si falta OpenCV](#si-falta-opencv).
2. Comprueba que el contenedor vea la cámara (lista `/dev/video0`, `/dev/video1`...).
3. Prueba cada cámara y dice cuál **FUNCIONA**. Si hay una sola, la anota y los pasos siguientes la usan solos.

Guarda una foto de cada cámara en `~/calibracion_camara/fotos_camaras/`. Para verla en la PC:
```bash
scp -r pi@10.42.0.1:~/calibracion_camara/fotos_camaras .
```
Ábrela y comprueba que se ve **lo que está delante del carro** y que está **enfocada**.

Si dice que hay **más de una** que funciona, mira las fotos y elige la de adelante. En los pasos siguientes
escribe `CAMARA=/dev/videoN` delante del comando, por ejemplo:
`CAMARA=/dev/video2 bash scripts/camara/calibrar_camara_carro.sh capturar`

## Paso 2. Tomar las fotos del damero

```bash
bash scripts/camara/calibrar_camara_carro.sh capturar
```
El script **toma las fotos solo**: guarda una cuando el damero se ve completo, está quieto y en una posición distinta
a las anteriores. Va contando `[1/25] guardada damero_00.png ...`. Para 25 fotos.

Cómo mover el damero delante de la cámara (el carro quieto):
- **Despacio**, y quieto un segundo en cada posición.
- **Inclinado** hacia un lado, hacia el otro, hacia arriba y hacia abajo (hasta unos 40°), no siempre de frente.
- **En todas las zonas** de la imagen: centro, bordes y las cuatro esquinas. El script avisa
  `falta cubrir: arriba-izquierda, ...`: lleva el damero ahí.
- **Cerca y lejos**: entre unos 20 y 45 cm de la cámara. Siempre **entero** a la vista.
- Buena luz y sin reflejos de las lámparas sobre el papel.

Si se acaban los 10 minutos o paras con Ctrl+C, las fotos guardadas no se pierden. Volver a correr `capturar`
**añade** fotos. Para empezar de cero:
`docker exec ros2_dev rm -rf /root/calibracion_camara/imagenes`

## Paso 3. Calcular la matriz de la cámara

Con el lado del cuadro que mediste en el paso 0 (en mm):
```bash
bash scripts/camara/calibrar_camara_carro.sh calcular 20
```
Imprime algo así (los números son de la simulación, no del carro):
```
imágenes usadas: 21 (0 sin damero, 1 descartadas), resolución 640x480, ...
focal: fx = fy = 522.7 px (campo de visión horizontal 63.0°); punto principal (320.1, 240.5)
matriz de la cámara K = [[522.7, 0, 320.1], [0, 522.7, 240.5], [0, 0, 1]]
distorsión: k1 = -0.3025, k2 = +0.0885, ...
error de reproyección: 0.07 px (en imágenes no usadas: 0.05 px)
...
guardado: /root/calibracion_camara/camara_calibrada.yaml
```
Cómo saber si salió bien:

| Dato | Bien | Si no |
|---|---|---|
| error de reproyección | menos de 0.5 px | más de 1.5 px no guarda nada: fotos movidas o borrosas, o damero doblado. Repetir el paso 2 desde cero |
| cobertura | 9/9 zonas | el aviso dice qué zonas faltan: `capturar` otra vez y llevar el damero ahí |
| punto principal | cerca de (320, 240) | avisa si está lejos: más fotos inclinadas y en los bordes |
| imágenes descartadas | 0 a 2 | el script quita solo las malas y dice cuáles |

El archivo queda en el Pi en `~/calibracion_camara/camara_calibrada.yaml`.

## Paso 4. Comprobar la calibración (dos pruebas)

**4a. Con fotos nuevas** (¿el resultado sirve para fotos que no usó?):
```bash
bash scripts/camara/calibrar_camara_carro.sh validar
```
Toma 10 fotos nuevas (mueve el damero igual que en el paso 2) y dice `CUMPLE` si el error es de 0.7 px o menos.
Esta prueba revisa la distorsión, pero **no** la escala; para eso está la 4b.

**4b. Con la regla** (¿mide bien las distancias?):
1. Pon el damero **de frente** a la cámara, derecho y **centrado** en la imagen. Apóyalo en algo para que no se mueva.
2. Mide con la regla la distancia **desde el vidrio del lente hasta el papel**, en línea recta. Empieza con 28 cm
   (la distancia del pit).
3. Corre, con lo que mediste:
```bash
bash scripts/camara/calibrar_camara_carro.sh distancia 28
```
Responde por ejemplo `la cámara mide 28.3 cm ... regla: 28 cm -> diferencia +0.3 cm: CUMPLE`.
Repite a **20 cm** y a **35 cm**. Cumple si en las tres la diferencia es de 1 cm o menos.
- Si la diferencia es casi la misma en las tres (por ejemplo +0.4 cm siempre): es por desde dónde mides con la regla
  (el lente está un poco adentro). Está bien: anótalo.
- Si crece con la distancia (por ejemplo +0.6, +0.8, +1.1): revisa el lado del cuadro que pusiste en `calcular`.
  Si estaba bien, repite la calibración.
- Si avisa "no está de frente" o "no está centrado": endereza o centra el damero y vuelve a medir.

## Paso 5. Guardar los resultados

En la **PC**:
```bash
scp -r pi@10.42.0.1:~/calibracion_camara .
```
Trae `camara_calibrada.yaml`, las fotos y la carpeta de validación. Para el repositorio: copiarlas en
`experimentos/camara_roscar4/` en una rama `sebas/<tema>`. En la bitácora (`docs/bitacora_laboratorio.md`) anota:
fecha, quién, cámara (`/dev/videoN`), lado del cuadro medido, número de fotos, error de reproyección, resultado de 4a
y las tres distancias de 4b. Con eso la calibración pasa de *pendiente* a **verificada**.

Repite la calibración si cambias la cámara de sitio, la resolución o el enfoque, o si el carro se golpea.

## Problemas comunes

| Mensaje | Qué hacer |
|---|---|
| `no hay docker en esta terminal` | Estás dentro del contenedor. Sal con `exit` y corre el comando en el Pi |
| `el contenedor ros2_dev no está corriendo` | Arráncalo como siempre (`docker start ros2_dev`) |
| `El contenedor NO ve ninguna /dev/video*` | El contenedor se creó sin la cámara. Anótalo y avisa: no lo arregles recreando el contenedor el día de la carrera |
| `/dev/video0: no abre` | Otro programa la usa (cierra el bringup) o no es la cámara |
| `abre pero NO entrega imágenes` | Es la entrada de metadatos de la webcam: usa la otra |
| `MUY OSCURA` | Tapa del lente puesta o poca luz |
| `the input device is not a TTY` | Corre el comando en una terminal normal (no en un script ni por un `ssh` sin `-t`) |
| `no se encontró el damero en ninguna imagen` | Damero incompleto en la imagen, con reflejos o impreso con otro número de cuadros |
| `hacen falta al menos 3 imágenes con el damero inclinado` | Inclinar más el damero y `capturar` otra vez |

## Si falta OpenCV

El Pi no tiene internet, pero en la carpeta `detector_respaldo/` del proyecto está la rueda de OpenCV para el Pi
(`opencv_python_headless-4.10.0.84-cp37-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl`). En la PC:
```bash
scp opencv_python_headless-4.10.0.84-cp37-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl pi@10.42.0.1:/tmp/
```
En el Pi:
```bash
docker cp /tmp/opencv_python_headless-4.10.0.84-cp37-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl ros2_dev:/tmp/
docker exec ros2_dev pip3 install --no-deps /tmp/opencv_python_headless-4.10.0.84-cp37-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl
```
- `docker cp` copia el archivo del Pi al contenedor. `pip3 install --no-deps` lo instala sin buscar nada en internet.
- Después vuelve al paso 1. (**Supuesto**: que el contenedor ya tenga `numpy`; ROS 2 Humble lo trae.)
