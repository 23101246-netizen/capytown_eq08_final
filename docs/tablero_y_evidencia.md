# Tablero, métricas y evidencia

Esta parte puntúa (evidencia 3 puntos, tablero 2) pero **no bloquea la navegación**: se hizo sobre los eventos de la máquina de la misión y sin tocar el control. Todo se probó con datos simulados; nada con el robot, el `grabador` ni el tablero base del curso.

## Archivos

| Archivo | Función | Prioridad |
|---|---|---|
| `carrito/granprix_carrito/eventos_mision.py` | Eventos de nuestra lógica en JSONL (`eventos.jsonl`) | P0 |
| `carrito/granprix_carrito/registro_experimental.py` | Registro de las pruebas de laboratorio, encadenado por hash | P0 |
| `carrito/granprix_carrito/cronometro.py` | Tiempos de vuelta, sectores, tramos y pits desde los eventos | P1 |
| `carrito/granprix_carrito/tablero_extension/metricas.py` | Indicadores consolidados (el JSON del panel) | P1 |
| `evidencia/verificar_evidencias.py` (+ `evidencia.yaml`) | Comprueba que la evidencia existe y tiene contenido | P1 |
| `tablero/datos_simulados.py` | Datos de prueba para el panel, también en vivo | P1 |
| `tablero/panel.html`, `panel.js`, `panel.css` | Prototipo de extensión del tablero | P1 |
| `tests/carrito/test_metricas.py` (46), `tests/evidencia/test_registro_experimental.py` (24; prueba un módulo de `carrito/`), `test_verificar_evidencias.py` (39) | Pruebas | — |
| `evidencia/archivos_falsos.py` | Genera evidencia sintética con fallos conocidos (para probar) | — |

Eventos y métricas son lo que ya genera `MaquinaPit` (`eventos=` opcional; por defecto en memoria). Un fallo al escribir el registro **nunca** detiene la misión (una prueba lo fuerza).

## Eventos (`eventos.jsonl`)

Una línea por evento: `ts` (reloj de pared), `tipo`, `estado`, `vuelta`, `estacion`, `motivo`, `datos`. Tipos: `inicio`, `estado` (cada transición, con `de`), `entrada` (turno, bandera, enlace y estado de estación, **solo cuando cambian**), `acople`, `solicitud`, `resultado`, `ignorado`, `reset`, `pit_cerrado`, `pit` (la fila completa de `pits.csv`), `vuelta`, `aviso`, `falla`, `fin`. `fsync` solo en `falla`, `vuelta` y `fin`; un corte deja a lo sumo la última línea incompleta, que la lectura descarta (una línea mala en medio es un error).

## Cronómetro y métricas

- **Vuelta** = desde la llegada a E1 hasta el fin del pit de E4 (la misma que se publica en `vuelta`). **Sectores:** S1 llegada E1 → llegada E2, S2 E2 → E3, S3 E3 → E4, S4 llegada E4 → fin de su pit. Suman exactamente la vuelta (una prueba lo exige). Cada sector incluye el pit de su estación de salida. Lo que falta queda en `None`.
- **Métricas:** vueltas cerradas y válidas, pits (tiempo medio, máximo, p95, lentos, con corrección, reintentos), errores antes y después (media y p95), fracción de paradas que mejoran (el criterio del 70 %, con y sin las que ya llegaron dentro), escalas (inicial, final, si convergen: el mismo criterio que el estimador), fallas y la **estimación** de puntos de tanda y de pieza. Los puntos de autonomía solo se calculan si se da el número de intervenciones (`--intervenciones`); nada se rellena con ceros.
- `python3 -m carrito.granprix_carrito.tablero_extension.metricas CARPETA --salida datos.json [--cada 0.5]` (escritura atómica: el panel nunca lee un archivo a medias).

## Verificador de evidencia

`python3 evidencia/verificar_evidencias.py CARPETA [--json informe.json]`. Sale 0 sin fallas, 1 con alguna. No se fía de los metadatos:

| Archivo | Qué se comprueba |
|---|---|
| MP4 | Se recorre por cajas: `ftyp`, **`moov`** (falta si la grabación no se cerró), `mdat` con datos, archivo no cortado; resolución, fps y duración de la pista de video (mínimos 640×480, 15 fps) |
| rosbag2 | Se cuenta **cada mensaje en el SQLite** (no `metadata.yaml`): falla si un dato requerido tiene 0 mensajes, si `metadata.yaml` dice que hay y no hay (el caso de RC-1), si falta `metadata.yaml` (bag sin cerrar), si hay mensajes de contenido vacío, o si la frecuencia es menos de la mitad de la esperada. Bags divididos en varios `.db3` se suman. `mcap` solo se revisa por `metadata.yaml` |
| CSV de eventos del pit | Encabezado, columna de vuelta, filas por vuelta (4), y que el archivo de la vuelta N solo tenga filas de la N |
| Cobertura | Con `eventos.jsonl` en la carpeta: el video y el bag deben cubrir el tiempo de cada vuelta (con 5 s de holgura) |
| Registro experimental | Si hay `registro_experimental.jsonl`, su cadena de hashes y sus adjuntos |

Por cada vuelta se espera un MP4 y un CSV con el número de vuelta en el nombre (`lap01`, `vuelta_2`, `v3`); un bag por vuelta o uno de toda la tanda. En las pruebas, 22 errores introducidos a propósito en el verificador y el registro fueron detectados.

**Lo que NO verifica:** que el video tenga imágenes reproducibles (solo su estructura), que un `mcap` tenga mensajes, que el contenido de los mensajes sea el correcto, ni que el layout del `grabador` real coincida con el supuesto.

**Supuestos por confirmar con el docente y el primer bag real:**
- Los **nombres de tópicos** de `evidencia.yaml` son candidatos (`/odom`, `/imu`, `/tag/pose` o `/pit/medicion`, `/pit/calibracion`): ajústalos tras `ros2 bag info` de un bag real.
- La lista de la referencia del HTML es distinta de la de la imagen que usas (el HTML pide además `sensores.csv`, `vueltas.csv`, `intervenciones.csv` y `mensajes.csv`, y no define cuáles genera el `grabador`). El verificador sigue la lista de la imagen y es configurable; Los cinco CSV se generan con `evidencia/generar_csv.py`: ver [`evidencia_csv.md`](evidencia_csv.md).

## Registro experimental

`python3 -m carrito.granprix_carrito.registro_experimental agregar | listar | verificar | exportar`. Una línea JSON por prueba (tipo, robot, operador, estado `ok|fallo|parcial|abortado`, parámetros, resultados, notas, archivos adjuntos con SHA-256, `corrige`). **Solo se añade**: las pruebas fallidas se registran igual y una corrección es un registro nuevo. Cada línea lleva el hash de la anterior: se detecta que se edite, borre a mitad o reordene una línea, y que un adjunto cambie después. **No detecta** que se borren las últimas líneas ni que alguien reescriba todo el archivo; por eso conviene exportar el CSV y subirlo al repositorio. Un corte a mitad de línea se avisa y no deja seguir hasta revisarlo. Complementa la bitácora escrita (`docs/bitacora_laboratorio.md`); no la sustituye.

## Panel (`tablero/`)

El tablero corre en el Pi5 (`tablero/nodo_tablero.py`, puerto 8080) y se abre desde cualquier navegador de la red. No usa nada de internet. Se refresca cada 0.5 s (2 Hz). Cómo arrancarlo: [`tablero/README.md`](../tablero/README.md).

### Los 6 bloques obligatorios (sección 8 de la guía)

| Bloque | Qué muestra o hace | De dónde sale |
|---|---|---|
| **Control** | «Iniciar» (solo con turno y la misión en espera, con cuenta 3-2-1), Reset carrito, Reiniciar vuelta y un E-STOP rojo siempre visible arriba. Además, «Declarar intervención» (física, teleoperación, software) | Servicios de `maquina_pit`: `~/iniciar`, `~/parar`, `~/reset_carrito`, `~/reiniciar_vuelta`. El E-STOP además publica ceros en el tópico de mando (`cmd_topic`) al instante y mientras siga activo |
| **Cronometraje** | Cronómetro corriendo, vuelta n/4, última, mejor, delta y los 4 sectores con colores F1 | `eventos.jsonl` (`metricas.py`). Morado: el mejor sector de la tanda; verde: mejor personal en ese momento; amarillo: más lento. Con solo nuestros datos, «tanda» es nuestra tanda |
| **Estaciones** | E1 a E4: libre, acoplando, intercambiando, reintento o falla; tiempo de pit y error antes → después | Estado de la estación (`/granprix/estacion_estado`) + estado de la misión |
| **Carrito** | Pieza a bordo, escalas de distancia y giro, v, ω, batería, latencia y video en vivo | `/odom`, `/battery` (tipo detectado al vuelo), la cámara (`/camera/image_raw` → MJPEG), latencia = ida y vuelta del navegador al Pi5 |
| **Banderas** | Verde en carrera, amarilla en un reintento, roja con E-stop o bandera roja de Race Control, a cuadros al terminar | Calculada por el tablero (Race Control solo manda verde o roja) |
| **Intervenciones** | Contador grande y bitácora con hora (desde el inicio), tipo y origen | Las acciones web cuentan 1 por clic **después del inicio** y se publican solas en `/granprix/evento` (`tipo: intervencion, subtipo: web`), que el puente lleva a `granprix/eqNN/evento`. «Iniciar» no cuenta. Reintentos, vueltas y fallas aparecen como «auto» y no cuentan |

### Órdenes en la misión

- «Iniciar»: con `esperar_iniciar` la máquina no arranca solo con el turno; espera esta orden.
- «Reset carrito»: para, vuelve a E1 vuelta 1 sin pits y espera otro «Iniciar». Conserva turno, bandera y enlace. Las métricas del tablero empiezan de nuevo desde ahí; el cronómetro de la tanda no.
- «Reiniciar vuelta»: para y vuelve a E1 de la **misma** vuelta; conserva los pits hechos y la tanda sigue contando. Una persona pone el carrito en E1, sin pieza, y pulsa «Iniciar». Los sectores de esa vuelta se cuentan desde el nuevo arranque.

### Qué está verificado y qué no

- **Simulado (con pruebas):** las reglas del tablero, el servidor HTTP, el ciclo turno → Iniciar → E-STOP → Reiniciar vuelta → Iniciar con la misión simulada, el nodo con un `rclpy` sustituto, y las órdenes en la máquina (una vuelta reiniciada se completa y sus sectores suman su tiempo). La página se revisó en Chromium (escritorio y móvil) sin errores de consola.
- **Supuesto, por confirmar en el laboratorio:** que `/battery` venga en décimas de voltio (`bateria_escala: 0.1`; el panel muestra también el valor crudo); que el contenedor `ros2_dev` exponga el puerto 8080 (red del anfitrión); que la cámara publique `bgr8`, `rgb8` o `mono8`; que el puente del curso lleve `/granprix/evento` a MQTT; el `cmd_topic` asignado al equipo en `twist_mux`.
- **Pendiente:** probarlo en el ROSCar real (nada se ejecutó con el robot) y cómo convive con el `tablero_web` base del curso cuando se publique (pregunta 3 al docente). El E-stop físico y el de Race Control siguen siendo los oficiales.
- Cualquiera en la red del carrito puede pulsar los botones: no hay contraseña.

### Modo archivo (sin servidor)

```bash
python3 tablero/datos_simulados.py [--escenario normal|aprendiendo|falla] [--hasta-s 200] [--evidencia bag_vacio,video_truncado]
# abrir tablero/panel.html con doble clic: muestra los datos, pero los botones no mandan órdenes
```
