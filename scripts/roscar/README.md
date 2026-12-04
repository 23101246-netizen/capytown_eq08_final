# ROSCar GranPrix — inicio v0.1 experimental (con mejoras v0.2 del 24-nov)

> **Nota (26-nov):** el planificador, el ejecutor y los estimadores `cd`/`ca` definitivos ahora están en `carrito/granprix_carrito/` (ver `carrito/README.md`). `matematica.py` queda como referencia histórica; los diagnósticos, el registro de mediciones y `prueba_movimiento.py` de esta carpeta siguen vigentes.

Grupo 8. Código provisional independiente de `granprix-esan`, aún pendiente. No reemplaza driver, agente microROS, odom_corrector ni firmware. Basado en algoritmos de las secciones 3 y 7 del HTML oficial. No incluye aún vigilancia MQTT, visión, acople, reset TF ni FSM; no es apto para la tanda.

## Instalación
Copiar las carpetas `scripts/roscar`, `tests/roscar` y la plantilla CSV al repositorio copia. Desde su raíz, en la terminal local del Pi5 y con el entorno ROS 2 autorizado cargado:

```bash
bash scripts/roscar/preflight.sh
python3 scripts/roscar/matematica.py
python3 -m unittest discover -s tests/roscar -v
python3 scripts/roscar/prueba_movimiento.py recta --distancia 0.25
python3 scripts/roscar/prueba_movimiento.py giro --grados 15
```

Los últimos dos son solo cálculo. Para pruebas físicas: únicamente con autorización, área despejada y plana alejada de los bordes, parada física disponible, supervisor junto al robot, brazo y otros robots fuera del alcance. Confirmar que el driver acepta Twist en `/cmd_vel`, `/odom` está activo y que no hay otro publicador. No usar en red de carrera ni con el vigilante/controlador de otro ensayo activo. No lanzar pruebas de movimiento simultáneas. No detener procesos existentes sin permiso.

```bash
python3 scripts/roscar/prueba_movimiento.py recta --distancia 0.25 --velocidad 0.05 --ejecutar --zona-segura
python3 scripts/roscar/prueba_movimiento.py giro --grados 15 --velocidad 0.25 --ejecutar --zona-segura
```

Solo después de comprobar movimiento y parada, con espacio suficiente y condiciones seguras, ensayar rectas de 2 m a 0.10 m/s y giros de 90° a 0.50 rad/s. Medir con cinta y transportador. `--grados` positivo = giro antihorario convencional ROS. `Ctrl+C` solicita parada con ceros, pero no garantiza parada si falla el Pi, driver, proceso o enlace microROS: mantener medio de corte físico autorizado. El script rechaza publicadores concurrentes detectados y ausencia de odometría; no sustituye vigilancia de bajo nivel. Si se detecta otro controlador durante el ensayo, parar físicamente si procede y coordinar.

## Evidencia
- `preflight.sh` escribe diagnóstico en experimentos/dia01_roscar/.
- `prueba_movimiento.py` guarda medidas odométricas y estado; no mide distancia física. Completar manualmente `mediciones_fisicas_roscar.csv` y conservar corridas fallidas.
- `matematica.py` tiene docks nominales del HTML, planificador, compensación y actualización de escalas. El intervalo [.5,1.5] y mínimo de comando son protecciones provisionales, no reglas oficiales. Calibración de ruedas ≠ escalas cd/ca.
- La caracterización definitiva se hará sobre la base de cartón real cuando esté montada; no usar valores de ejemplo como mediciones.
- `ROS_DOMAIN_ID=8`, `ROS_LOCALHOST_ONLY=1` son los valores de competencia. No cambiar procesos existentes sin coordinar el agente y nodos. No se presupone que la WiFi oficial esté activa.
- Verificar el conteo de mensajes de cualquier bag con `ros2 bag info` antes de guardar evidencias.

## Próximo paso
Revisar diagnóstico; adaptar al robot real (tópicos, cámara, batería, TF y watchdog) y al contrato oficial cuando llegue. Las pruebas de software aquí no validan el movimiento físico.

## Añadido en v0.2 (sin hardware, todo probado con pruebas automáticas)

| Archivo | Para qué sirve |
|---|---|
| `registrar_medicion.py` | Añade una fila **validada** a `mediciones_fisicas_roscar.csv` (rechaza centímetros donde van metros). Con `--auto` toma lo comandado y lo odométrico de la última corrida de `prueba_movimiento.py`; tú solo das lo medido con cinta y transportador |
| `analizar_movimientos.py` | Resume físico/comandado, físico/odometría y dispersión por modo, superficie y velocidad. Da una estimación inicial de `cd` y `ca`; **no aplica nada** |
| `mensajes_contrato.py` | Constructores de los mensajes del carrito según el contrato del docente (`dth` en grados, tópicos `eq08`). Se prueban contra `vendor/granprix/pc-race/contrato` |
| `diagnostico_roscar.py` | Diagnóstico de **solo lectura** con veredicto OK/AVISO/FALLA: entorno ROS, `/YB_Car_Node`, un solo `/odom_corrector`, `/cmd_vel`, publicadores de `/odom`, frecuencia de `/odom`, `/imu` y `/scan`, batería, calibración activa (identifica si coincide con la de RC-1, la de otro grupo o la equivocada), cámara, disco y hora. Complementa a `preflight.sh`, que vuelca datos sin juzgarlos. `--simular ok|mal` lo prueba sin robot |
| `../ejecutar_pruebas.sh` | Ejecuta todas las pruebas de software y devuelve código distinto de 0 si algo falla |
| `matematica.giro_medido` | Giro con signo normalizado, para medir giros que cruzan ±π |

Cambios en lo anterior: `prueba_movimiento.py` acepta `--topic-cmd` y `--topic-odom` (para la entrada de `twist_mux` que indique la plantilla); `preflight.sh` avisa si el dominio no es 8, lista contenedores y mide la frecuencia de `/odom` e `/imu`.

**Advertencia sobre las escalas.** `actualizar_escala(anterior, medido, comandado)` espera lo que se **envió** al robot (la salida de `compensar`), no el valor nominal. Con el nominal converge a un valor sesgado (≈ raíz de la escala real; con un giro 9 % mayor de lo ordenado da 1.044 en lugar de 1.09). Hay una prueba que lo documenta.

## Flujo de una corrida de caracterización (día con robot)

1. `bash scripts/roscar/preflight.sh` y `python3 scripts/roscar/diagnostico_roscar.py --r-esperado <r> --b-eff-esperado <b>` (dentro del contenedor con ROS 2, con el bringup en marcha). Revisar los archivos generados; no seguir si hay FALLA.
2. Solo cálculo: `python3 scripts/roscar/prueba_movimiento.py recta --distancia 0.25`.
3. Con autorización y zona segura: la misma orden con `--ejecutar --zona-segura`.
4. Medir con cinta (recta) o transportador (giro) y registrar: `python3 scripts/roscar/registrar_medicion.py recta --robot <id> --superficie <p. ej. carton_elevado> --corrida 1 --auto --distancia-fisica 0.245 --desvio-lateral-cm 1.2`.
5. Tras 5 corridas por condición: `python3 scripts/roscar/analizar_movimientos.py`.
6. Anotar la sesión en `docs/bitacora_laboratorio.md`. Conservar también las corridas fallidas.

Mientras la parada de bajo nivel no esté verificada, no pasar de 0.25 m ni de 15°.

## Acople y calibración por tramo (v0.3)

| Archivo | Para qué sirve |
|---|---|
| `prueba_acople.py` | Ensayo del acople fino en una estación: `simular` (sin ROS) o `ensayo` (lee `/tag/pose`; con `--ejecutar --zona-segura` mueve el robot) |
| `prueba_calibracion_adaptativa.py` | Evolución de `cd` y `ca` en varios pits: `simular` un circuito o `repetir` con tramos medidos y otro `alpha` |
| `analizar_acople.py` | Resumen y gráficos SVG (errores antes y después, escalas) del CSV de paradas |

Detalle, advertencias de seguridad y resultados de simulación: [`docs/acople.md`](../../docs/acople.md). El modo `ensayo` solo se probó contra un `rclpy` sustituto.

## Día con el robot (v0.4)

Orden de trabajo completo, con criterios para pasar de una etapa a otra: [`docs/guion_laboratorio.md`](../../docs/guion_laboratorio.md). Bitácora: [`docs/bitacora_laboratorio.md`](../../docs/bitacora_laboratorio.md).

| Archivo | Para qué sirve |
|---|---|
| `parar.sh` | Parada por software: publica ceros en `/cmd_vel` (u otro tópico) durante unos segundos. No sustituye el interruptor físico |
| `../../carrito/nodos/camara_usb_node.py` | Publica la cámara USB como `/camera/image_raw` si el robot no tiene ya un nodo de imagen. Solo sus funciones puras están probadas; el nodo, nunca con ROS 2 real |

## Cuadrado de 2 × 2 m con una sola terminal (v0.5)

Para probar en el robot cómo avanza y gira, antes de la misión completa. Se corre desde el **escritorio del robot**
(host del Pi, fuera del contenedor), en la carpeta donde se descomprimió el repositorio:

```bash
cd ~/capytown_eq08_final-main
bash scripts/roscar/cuadrado_una_terminal.sh                   # nuestro cuadrado, lazo cerrado, 2 m
bash scripts/roscar/cuadrado_una_terminal.sh --lados 1 --lado 1.0   # solo una recta de 1 m y un giro
bash scripts/roscar/cuadrado_una_terminal.sh --modo abierto    # lazo abierto, para comparar
bash scripts/roscar/cuadrado_una_terminal.sh docente giro90    # nodo del docente (RC-1): giro de 90°
bash scripts/roscar/cuadrado_una_terminal.sh docente           # nodo del docente: cuadrado
```

| Archivo | Qué hace |
|---|---|
| `cuadrado_una_terminal.sh` | Copia el repositorio al contenedor `ros2_dev`, arranca el bringup si no está (con `wheel_params_g8.yaml` si el robot se llama `roscar4`), espera `/odom`, comprueba que haya un solo `odom_corrector` y nadie más en `/cmd_vel`, corre el cuadrado y al salir publica ceros. Los CSV quedan en `~/resultados_cuadrado/` del Pi |
| `cuadrado.py` | Nuestro cuadrado. **Cerrado:** en las rectas sigue la línea entre las esquinas ideales (calculadas una vez desde la pose inicial) y en los giros lleva el rumbo con un PID que no se queda pegado a 2-3° (mínimo de 0.07 rad/s). **Abierto:** por tiempo, con `cd` y `ca`. Límites del reto (0.20 m/s, 0.80 rad/s), pide MOVER, frena si `/odom` se calla > 0.5 s y aborta a los 3 s. `--simular` y `--solo-calculo` sin ROS |
| nodo del docente | `cuadrado_controller.py` y `core_cuadrado.py` del RC-1. **No están en el repositorio:** se ponen en una carpeta `cuadrado_rc1/` junto al repositorio o en `~/cuadrado_rc1/`. Se corre con las ganancias del ROSCar 4 del RC-1 y `max_angular` 0.8 |

**v0.6 (3-dic, tras la primera prueba en el robot):** cada lado parte de donde quedó el robot con el rumbo ideal
(`--linea inicio`, como el nodo del RC-1), con el final anclado a la esquina ideal y la corrección lateral limitada
(`--w-lat-max`), para quitar la curva en S al empezar cada lado. `--escala-giro` corrige el patinaje en las esquinas
(el robot gira más de lo que dice `/odom` y se mete hacia el centro): se calcula con el ángulo final del cuadrado,
`escala = (360 + grados de más medidos con transportador) / 360`. En simulación, 3 % de patinaje deja el cuadrado a
26 cm y 12° de la cruz; con `--escala-giro 1.03`, a 2 cm.

**v0.7 (3-dic):** `--yaw imu` toma el rumbo del giroscopio (`/imu`) y la posición del avance de `/odom`. El giroscopio
mide lo que gira el cuerpo del robot, así que corrige el patinaje aunque sea distinto en cada esquina (en el robot, con
`--escala-giro 1.059` fijo, una esquina se pasaba y otra se quedaba corta). Calibra el sesgo del giroscopio durante la
cuenta atrás (robot quieto), se detiene si el giroscopio gira al revés que `/odom` (`--imu-signo -1`) o si mide una
escala absurda (¿grados por segundo?), y al final imprime la escala de giro medida en las esquinas. En simulación,
con patinaje de 6/0/5/1 % en las esquinas, cierra el cuadrado de 80 cm a 1.8 cm y 0.9°. **Sin probar en el robot.**

Ganancias por defecto (las del ROSCar 4 en el RC-1): recta `kp` 3, `ki` 0, `kd` 8; giro `kp` 1.0, `ki` 0.2, `kd` 0.6.
El giro con `kp` 1.0 y `kd` 0.6 se probó en el robot real (13-nov-2026, 91° con transportador). `kd` 8 y `ki_yaw` 0.2
salen del análisis del RC-1: **nunca se probaron en el robot**. En simulación (con retardo de `/odom` de hasta
0.65 s, zona muerta y sesgo de motores) el cuadrado cerrado termina siempre con cierre ≤ 3 cm; la simulación **no**
tiene patinaje en las esquinas, que en el RC-1 dominó el error real: medir siempre con cinta y transportador.

### Calibrar los giros y leer el CSV (v0.8, 4-dic)

Se unió lo de `sebas/ajuste-cuadrado` con la convención de v0.7 (`escala_giro` = giro real / giro de `/odom`):

| Paso | Comando | Qué da |
|---|---|---|
| 1 | `cuadrado.py --solo-giros --yaw imu` | 4 × 90° en el sitio con el giroscopio; al final imprime la escala real/odom de ese piso |
| 2 | `cuadrado.py --lado 0.8 --yaw imu` | El cuadrado de una baldosa sin depender del patinaje |
| 3 | `analizar_cuadrado.py CSV` | Giro de cada esquina, error lateral de cada lado y, si el CSV es de `--yaw imu`, la escala real/odom de cada esquina (avisa si varía más de 2 %: es patinaje) |
| 3b | `analizar_cuadrado.py CSV --angulo-final-deg A` | Para un CSV en modo odom: escala con el ángulo final medido con transportador (+ = giró de más) |

`--tol-yaw-deg` cambia la tolerancia del giro (2° por defecto). `--simular --sim-patinaje 1.06 1.02 1.08 1.04` prueba
el patinaje distinto por esquina sin robot: con el lado de 0.8 m el modo odom cierra a ~15 cm y 18°, con `--yaw imu` a
~1 cm (simulado, 4-dic). En el robot: **pendiente**.
