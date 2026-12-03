# Guion de laboratorio con el ROSCar (primer día con el robot real)

Orden de trabajo para pasar de "simulado" a "probado en el robot". Cada etapa tiene un **criterio para pasar a la siguiente**: si no se cumple, se queda en esa etapa, se anota en la [bitácora](bitacora_laboratorio.md) y se arregla. Es mejor terminar el día con las etapas 0 a 3 bien hechas que con una vuelta que nadie sabe por qué funcionó.

**Estado de este guion:** escrito el 2-dic-2026 a partir de los scripts del repositorio y del procedimiento de RC-0/RC-1 ([`procedimiento_laboratorio_roscar.md`](procedimiento_laboratorio_roscar.md)). **Ningún paso se ha ejecutado aún con el robot del GranPrix.** Todo lo que diga "supuesto" hay que confirmarlo en el robot.

## Reglas de seguridad (siempre)

- Una persona con la mano en el **interruptor físico** durante cualquier movimiento, y otra lista para levantar el robot.
- Zona plana y libre, sin otros robots, brazos ni cables. Cargador desconectado.
- Nada de pruebas de movimiento simultáneas, ni teleop abierto mientras corre un script.
- Si cortas un script con Ctrl+C, ejecuta enseguida `bash scripts/roscar/parar.sh` (en RC-0 el robot siguió con la última orden).
- Antes de subir de 0.25 m o 15°, comprobar que la parada funciona.

## Qué llevar

- Laptop con el repositorio actualizado (`git pull` en `main`) y este guion.
- Cinta métrica, regla o calibre en mm, escuadra, transportador circular, cinta de papel, plumón.
- Los tags **36h11 con ID 1 a 4** impresos **al 100 %** (cuadrado negro de 60 mm, verificar con regla) y pegados en cartón rígido. Se generan con `python3 vendor/granprix/estacion/herramientas/herramienta_apriltag.py crear --id 1-4 --tamano-mm 60 --salida tags`.
- Batería cargada (en RC-0, ≥ 70 en `/battery`).

## Etapa 0 · Preparar el robot (≈ 20 min)

1. **Hora del Pi** (el Pi no la guarda), en el host:
   ```bash
   sudo timedatectl set-time "AAAA-MM-DD HH:MM:SS"
   date -Is ; docker exec ros2_dev date -Is
   ```
2. **Copiar el repositorio** desde la laptop al Pi y de ahí al contenedor (los commits se hacen desde la laptop, nunca desde el Pi):
   ```bash
   # laptop
   scp -r capytown_eq08_final <usuario>@<ip_del_pi>:~/
   # host del Pi
   docker cp ~/capytown_eq08_final ros2_dev:/root/
   ```
3. **Bringup** en una terminal que se queda abierta:
   ```bash
   docker exec -it ros2_dev bash
   source /opt/ros/humble/setup.bash ; source /root/yahboomcar_ws/install/setup.bash
   export ROS_DOMAIN_ID=8 ROS_LOCALHOST_ONLY=1
   ros2 launch capytown_esan bringup.launch.py      # el que tenga el robot; ver procedimiento_laboratorio_roscar.md §3
   ```
   Si el robot es el ROSCar 4, se puede pasar `wheel_params:=/root/wheel_params_g8.yaml` (de `scripts/historicos/rc1/`). Si es otro robot, **no**.
4. **Dependencias** en el contenedor: el Pi no tiene internet, así que no se instala nada con `pip`. Sin `pupil-apriltags` (no tiene versión para aarch64) la visión usa sola el detector de respaldo con `cv2.aruco` (`vision/detector_aruco.py`); solo hace falta que el OpenCV del contenedor traiga aruco. `preflight.sh` dice cuál detector se usará. Comprobarlo a mano: `python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'aruco') and hasattr(cv2.aruco, 'DICT_APRILTAG_36h11'))"` debe terminar en `True`.
5. **Diagnóstico** en otra terminal del contenedor, desde `/root/capytown_eq08_final`:
   ```bash
   export ROS_DOMAIN_ID=8 ROS_LOCALHOST_ONLY=1
   bash scripts/roscar/preflight.sh
   python3 scripts/roscar/diagnostico_roscar.py
   ```

**Para pasar:** el diagnóstico no da FALLA, hay un solo `/odom_corrector`, `/odom` publica (≈ 11 Hz en RC-1) y nadie más publica en `/cmd_vel`. **Anotar** la frecuencia de `/odom`, el valor de batería y si hay un tópico de imagen (`ros2 topic list | grep -i image`).

## Etapa 1 · Movimiento básico y escalas (≈ 45 min)

Cada movimiento primero **solo cálculo** (sin `--ejecutar`), luego de verdad.

```bash
python3 scripts/roscar/prueba_movimiento.py recta --distancia 0.25
python3 scripts/roscar/prueba_movimiento.py recta --distancia 0.25 --velocidad 0.05 --ejecutar --zona-segura
python3 scripts/roscar/prueba_movimiento.py giro --grados 15 --velocidad 0.25 --ejecutar --zona-segura
```

Si eso se detiene bien, subir a los valores de la carrera (0.10 m/s y 0.5 rad/s):

```bash
python3 scripts/roscar/prueba_movimiento.py recta --distancia 1.0 --ejecutar --zona-segura
python3 scripts/roscar/prueba_movimiento.py giro --grados 90 --ejecutar --zona-segura
```

Después de **cada** corrida, medir con cinta o transportador y registrar (`--auto` toma lo comandado y la odometría de la última corrida):

```bash
python3 scripts/roscar/registrar_medicion.py recta --robot roscar4 --superficie piso_lab --corrida 1 --auto --distancia-fisica 0.97 --desvio-lateral-cm 1.5
python3 scripts/roscar/registrar_medicion.py giro  --robot roscar4 --superficie piso_lab --corrida 1 --auto --giro-fisico 84
```

Con **5 rectas de 1 m y 5 giros de 90°** (también los fallidos):

```bash
python3 scripts/roscar/analizar_movimientos.py
```

**Para pasar:** el robot se detiene siempre al terminar, y `analizar_movimientos.py` da una escala de distancia y de giro con poca dispersión. Copiar esos valores como `cd` y `ca` iniciales en `carrito/config/calibracion.yaml` (con fecha y "medido en lab" en el comentario). Con escalas en 1.0 la simulación solo completó 10 de 30 misiones: este paso es importante.

## Etapa 2 · Cámara y tag (≈ 40 min, el robot no se mueve)

1. **¿Quién publica la imagen?** Si `ros2 topic list` muestra un tópico de imagen (`/camera/image_raw` u otro), usar ese y **no** abrir la cámara con otro programa. Si no hay ninguno, la cámara está libre: los scripts la abren con `--camara 0` (o `/dev/video0`).
2. **Enfoque a 28 cm:** poner el tag ID 1 a 28 cm del frente de la lente y comprobar que se detecta:
   ```bash
   python3 scripts/camara/medir_tag.py una --camara 0 --fov-h 60 --tamano-mm 60 --tag-id 1
   ```
   (Sin calibrar es solo para ver que detecta: la distancia puede salir con ~2 cm de error.)
3. **Calibrar la focal** (procedimiento completo en [`procedimiento_calibracion_camara.md`](procedimiento_calibracion_camara.md)):
   ```bash
   python3 scripts/camara/calibrar_focal.py capturar --camara 0 --ancho 640 --alto 480 --distancias 15,20,25,30,35,40 --tamano-mm 60 --salida experimentos/dia_lab/camara/
   python3 scripts/camara/calibrar_focal.py calcular --csv experimentos/dia_lab/camara/capturas.csv --tamano-mm 60
   ```
   Usar el lado **medido con regla** del tag, no 60 si sale distinto.
4. **Validar** con unos 10 puntos entre 20 y 36 cm y giros hasta ±30° ([`procedimiento_medir_tag.md`](procedimiento_medir_tag.md)):
   ```bash
   python3 scripts/camara/medir_tag.py comparar --camara 0 --camara-yaml experimentos/dia_lab/camara/camara_calibrada.yaml --tag-id 1 \
       --esperado-z-cm 28 --esperado-x-cm 0 --esperado-dth 0 --csv experimentos/dia_lab/camara/validacion.csv
   python3 scripts/camara/medir_tag.py resumen --csv experimentos/dia_lab/camara/validacion.csv
   ```

**Para pasar:** error en `z` y `x` ≤ 1 cm y en el ángulo ≤ 2° (p95 de `resumen`). Si no, revisar luz, foco o que el tag esté plano antes de seguir.

## Etapa 3 · Montaje de la cámara y dock de prueba (≈ 30 min)

`carrito/config/marcos.yaml` tiene `null` en `camara_en_robot` y `tag_en_dock`: **la misión no arranca hasta llenarlos**.

1. Armar un **dock de prueba**: marcar con cinta una cruz en el piso (centro del dock) y una flecha con el rumbo de llegada. Pegar el tag ID 1 de frente al carrito, a la altura de la cámara, a unos 28 cm de la lente cuando el robot esté sobre la cruz.
2. Medir con cinta dónde está el **centro del tag** respecto de la cruz, en el marco del dock (x hacia adelante en el rumbo de llegada, y a la izquierda). Ejemplo: `0.36,0.0,0`.
3. Poner el robot exactamente sobre la cruz y medir el tag con la cámara calibrada; con eso se calcula el montaje:
   ```bash
   python3 scripts/camara/medir_tag.py una --camara 0 --camara-yaml experimentos/dia_lab/camara/camara_calibrada.yaml --tag-id 1 > experimentos/dia_lab/tag_sobre_cruz.json
   python3 scripts/roscar/pose_dock.py montaje --json experimentos/dia_lab/tag_sobre_cruz.json --tag-en-dock 0.36,0.0,0
   ```
   Copiar la salida (`camara_en_robot` y `tag_en_dock`) a `carrito/config/marcos.yaml`.
4. Comprobar: mover el robot a mano 3 cm a un lado y 5° de giro, y ver que la conversión lo refleja:
   ```bash
   python3 scripts/camara/medir_tag.py una --camara 0 --camara-yaml ... --tag-id 1 | python3 scripts/roscar/pose_dock.py convertir
   ```

**Para pasar:** la pose convertida coincide con la medida con cinta (≤ 1 cm, ≤ 2°) en 3 posiciones distintas.

## Etapa 4 · Acople en un dock (≈ 30 min)

Con el dock de prueba y el robot a unos 10 cm y 10° de la cruz. La cámara debe publicar en ROS: si en la etapa 2 no había tópico de imagen, lanzar primero el nodo nuevo de cámara (terminal aparte):

```bash
python3 carrito/nodos/camara_usb_node.py --ros-args -p dispositivo:=0 -p ancho:=640 -p alto:=480
python3 carrito/nodos/camara_apriltag_node.py --ros-args -p camara_yaml:=experimentos/dia_lab/camara/camara_calibrada.yaml -p tamano_mm:=60 -p tag_id:=1
ros2 topic echo /tag/pose     # debe salir la pose al ver el tag
```

Luego el ensayo de acople, primero sin `--ejecutar`:

```bash
python3 scripts/roscar/prueba_acople.py ensayo --estacion 1 --csv experimentos/dia_lab/acople.csv
python3 scripts/roscar/prueba_acople.py ensayo --estacion 1 --csv experimentos/dia_lab/acople.csv --ejecutar --zona-segura
python3 scripts/roscar/analizar_acople.py experimentos/dia_lab/acople.csv
```

**Para pasar:** en 5 intentos desde posiciones distintas, el robot termina dentro de 4 cm y 6° (medido con cinta) en 4 o más, y cada corrección tarda pocos segundos. Si se pasa o se queda corto siempre, ajustar `ganancia.pos` / `ganancia.ang` en `carrito/config/acople.yaml`.

## Etapa 5 · Misión completa con la estación falsa (lo que alcance)

Arma los 4 docks en el cuadrado de 2 m (D1 (0.40, 0.40), D2 (2.40, 0.40), D3 (2.40, 2.40), D4 (0.40, 2.40), tags 1 a 4) o, si no hay espacio, solo D1 y D2 y se corta tras el primer tramo. La estación falsa hace de Race Control y de los brazos; **no mueve ningún brazo**.

```bash
# revisar las órdenes sin lanzar nada
python3 -m carrito.arranque robot --cmd-topic /cmd_vel --camara-yaml experimentos/dia_lab/camara/camara_calibrada.yaml --tamano-mm 60 --con-estacion-falsa --dry-run
# lanzar (si no hay tópico de imagen, tener corriendo camara_usb_node.py y pasar --image-topic /camera/image_raw)
python3 -m carrito.arranque robot --cmd-topic /cmd_vel --camara-yaml experimentos/dia_lab/camara/camara_calibrada.yaml --tamano-mm 60 --con-estacion-falsa
# en otra terminal, con el robot sobre la cruz de E1: dar el turno
ros2 service call /estacion_falsa/iniciar std_srvs/srv/Trigger
# para detener la misión en cualquier momento
ros2 service call /estacion_falsa/roja std_srvs/srv/Trigger
```

Mirar `ros2 topic echo /pit/estado` en otra terminal. Ctrl+C en el arranque detiene primero la misión (publica ceros) y luego lo demás.

**Orden sugerido:** (a) solo el pit de E1 y el tramo a E2; (b) una vuelta; (c) varias vueltas. Al terminar, los CSV quedan en `experimentos/arranque_robot_<fecha>/resultados/` (`pits.csv`, `paradas.csv`, `tramos.csv`).

**Para pasar:** una vuelta completa sin tocar el robot. Anotar cada vez que hubo que intervenir y por qué (sirve para el informe y la predicción firmada).

## Al terminar el día

1. Copiar `experimentos/` del contenedor a la laptop (`docker cp` y `scp`). Nunca dejar datos solo en el Pi.
2. Llenar la [bitácora](bitacora_laboratorio.md) con lo medido, lo que falló y los valores que se cambiaron en los YAML.
3. Desde la laptop, en una rama `sebas/<tema>`: subir los YAML actualizados (`calibracion.yaml`, `marcos.yaml`, `acople.yaml`) y los datos de `experimentos/`.

## Si algo falla

| Síntoma | Qué revisar |
|---|---|
| El robot no se mueve con `prueba_movimiento.py` | Otro nodo publica en `/cmd_vel` (`ros2 topic info /cmd_vel -v`); el bringup se cerró; `ROS_DOMAIN_ID` distinto en las terminales |
| Sigue moviéndose al terminar | `bash scripts/roscar/parar.sh` y el interruptor físico. Anotarlo |
| No detecta el tag | Luz, foco, tag doblado o con reflejo, tag de otra familia o ID, cámara abierta por otro programa |
| Error de `marcos.yaml` al arrancar | Faltan valores `null` (etapa 3) |
| La misión no arranca | Falta el turno (`/estacion_falsa/iniciar`), o no llega `/odom` o el enlace; ver `logs/` de la carpeta del arranque |
| `TIMEOUT_MIDIENDO` en un pit | La cámara no ve el tag al llegar: el tramo llega muy desviado (revisar `cd`/`ca`) o el tag está mal puesto |
