# Los cinco CSV de evidencia

El enunciado (sección 9, "Evidencia que se guarda") pide cinco CSV además de los videos y el bag. La rúbrica da 3 puntos a
"un video por vuelta, bag completo y los cinco CSV". Aquí se explica de dónde sale cada uno y qué hacer el día de la tanda:
**en el laboratorio solo se graba**; los CSV se generan después con un comando, en el Pi o en una PC (no hace falta ROS).

## Qué se genera y de dónde

| CSV | Columnas | Sale de | Estado |
|---|---|---|---|
| `sensores.csv` | `t, x, y, theta, v, omega, ax, ay, az, gx, gy, gz, bateria_v, bateria_pct` (10 Hz) | el bag: `/odom`, `/imu` y `/battery_state` o `/battery` | simulado |
| `vueltas.csv` | `vuelta, inicio, fin, tiempo_s, sector1_s … sector4_s, intervenciones, valida` | `eventos.jsonl` de la misión + intervenciones | simulado |
| `pits.csv` | las de la misión (`vuelta, estacion, t_llegada, t_pit_s`, errores antes y después, reintentos, `cd`, `ca`, piezas…) | `eventos.jsonl` (o el `pits.csv` que ya guarda la misión) | simulado |
| `intervenciones.csv` | `tiempo, tipo, origen, descripcion, declarada, vuelta` | lo anotado a mano + los eventos `intervencion` vistos en MQTT | simulado |
| `mensajes.csv` | `t, direccion, topico, qos, retenido, contenido` | la grabación del broker con `mosquitto_sub` (o `paho-mqtt`) | simulado |

Código: [`evidencia/generar_csv.py`](../evidencia/generar_csv.py). Pruebas: `tests/evidencia/test_generar_csv.py` (23), con una
tanda simulada completa (misión simulada de 4 vueltas, bag sintético con mensajes CDR reales de `Odometry`, `Imu` y batería, y
una grabación MQTT inventada). **Nada de esto se probó todavía con un bag ni un broker reales.**

Detalles que conviene saber para la defensa:

- **Hora común:** todo usa la hora Unix del Pi (la del bag es la hora en que se grabó cada mensaje). Si el Pi arranca con la
  fecha mal, todos los CSV salen corridos: corregirla antes de grabar (`grabar_tanda.sh` avisa si el año es imposible).
- **10 Hz en `sensores.csv`:** una fila cada 0,1 s con el último dato de cada sensor. Si un dato tiene más de 0,5 s, la celda
  queda vacía, y si no hay odometría reciente no se escribe la fila: **no se inventan datos**.
- **Batería:** si solo existe `/battery` (`std_msgs/UInt16`, lo que publicó el ROSCar en RC-1), se toma como voltios × 10
  (82 → 8,2 V). *Supuesto*: confirmarlo con un voltímetro. `bateria_pct` solo se llena con `/battery_state`.
- **Vuelta y sectores:** los mismos del tablero (`carrito/granprix_carrito/cronometro.py`): la vuelta va de la llegada a E1 al
  fin del pit de E4 y los cuatro sectores suman la vuelta.
- **Intervenciones por vuelta:** cuentan en la primera vuelta que aún no terminó a esa hora (el traslado E4 → E1 cuenta en la
  siguiente). Las repetidas (QoS 1 entrega dos veces) se cuentan una vez.
- **`direccion` en `mensajes.csv`:** `publicado` si el tópico lo escribe el carrito según `integracion/configuracion/mqtt.yaml`,
  `recibido` si lo escribe otro, vacío si no está en el contrato.
- El nodo de la misión ahora también guarda `eventos.jsonl` en `resultados_dir` (antes solo guardaba `pits.csv`, `paradas.csv`
  y `tramos.csv`), porque `vueltas.csv` necesita las llegadas a cada estación.

## El día de la tanda

1. **Corregir la hora del Pi** (ver [`procedimiento_laboratorio_roscar.md`](procedimiento_laboratorio_roscar.md)).
2. **Lanzar la misión con `resultados_dir`** apuntando a la carpeta de la tanda, p. ej.
   `resultados_dir:=/root/capytown_eq08_final/experimentos/tanda_01/resultados`.
3. **Grabar**, en el mismo `docker exec` que el bringup (con dos terminales separadas el 3-dic no se veían los tópicos):
   ```bash
   bash scripts/roscar/grabar_tanda.sh tanda_01 192.168.50.10
   ```
   Solo graba: no publica nada ni mueve el robot. Ctrl+C al terminar (cierra bien el bag).
   Si no hay `mosquitto_sub` ni `paho-mqtt` en el contenedor, grabar el broker desde la PC:
   ```bash
   mosquitto_sub -h 192.168.50.10 -t '#' -v -F '%U\t%t\t%q\t%r\t%p' > experimentos/tanda_01/mensajes_crudo.txt
   ```
4. **Anotar cada intervención** en cuanto pase (una persona del equipo se encarga):
   ```bash
   python3 evidencia/generar_csv.py anotar --archivo experimentos/tanda_01/intervenciones_manual.csv \
       --tipo fisica --origen juez --descripcion "se acomodó el carro en E3" [--no-declarada]
   ```
   `tipo`: `fisica`, `web`, `teleoperacion` o `software` (los de Race Control). `origen`: `web` o `juez`.
5. **Generar y revisar** (en el Pi o en la PC después de copiar la carpeta):
   ```bash
   python3 evidencia/generar_csv.py todo --tanda experimentos/tanda_01 --salida experimentos/tanda_01/evidencia
   ```
   Imprime de dónde salió cada CSV, lo que quedó PENDIENTE y los avisos (pocas vueltas, columna vacía, menos de 10 Hz).
   Sale con 1 si falta alguno. `python3 evidencia/generar_csv.py revisar CARPETA` solo revisa.

También hay subcomandos sueltos: `sensores --bag`, `vueltas --eventos`, `pits --eventos`, `mensajes --crudo`, `grabar-mqtt`.

## Pendiente y supuestos

- **Pendiente:** probar con el primer bag real (`ros2 bag info` para confirmar `/odom`, `/imu` y el tópico de batería) y con el
  broker del laboratorio (usuario, contraseña y si el usuario del carrito puede suscribirse a `#`).
- **Supuesto:** los nombres exactos de las columnas. El enunciado manda correr `evaluacion/validador_evidencia.py` del repositorio
  general, que todavía no tenemos; si pide otros nombres, se cambian en `COLUMNAS_*` de `generar_csv.py`.
- **Supuesto:** que `mosquitto_sub` o `paho-mqtt` estén en el Pi (no tiene internet para instalarlos).
- **Pendiente:** que `evidencia/verificar_evidencias.py` exija también estos cuatro CSV nuevos (hoy `evidencia.yaml` solo pide el
  de pits); mientras tanto, `generar_csv.py revisar` cubre esa revisión.
