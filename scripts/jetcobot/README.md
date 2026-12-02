# JetCobot — herramientas del día de laboratorio

Scripts para trabajar con el brazo en el laboratorio. Los corre **una persona junto al brazo**; Claude nunca
ejecuta nada que lo mueva. Ninguno es parte de `app_equipo` ni se despliega en la carrera: en la carrera el brazo
lo maneja el `supervisor_estacion` del curso.

| Script | ¿Mueve el brazo? | Qué hace |
|---|---|---|
| `diagnostico_jetcobot.py` | No | Lee ángulos, coordenadas, pinza y servos, y mide la latencia del puerto serie. Una prueba automática comprueba que no contiene órdenes de movimiento |
| `laboratorio.py leer-pose` | No | Lee la pose actual y la imprime lista para pegar en `poses_rolN.yaml`; la anota en un CSV con fecha y autor |
| `laboratorio.py soltar` / `fijar` | Suelta o da torque | Para llevar el brazo a mano a cada pose. `soltar` pide escribir SOLTAR |
| `laboratorio.py medir` | **Sí** | Cronometra movimientos entre dos poses a varias velocidades (y la pinza con `--pinza`). Pide escribir MOVER |
| `laboratorio.py ciclo` | **Sí** | Hace un cambio de pieza completo con **nuestra estrategia** y cronometra cada paso. Pide escribir MOVER |
| `cronometro_ciclo.py` | No | Cronómetro manual por fases (una persona pulsa Enter), para ciclos hechos con cualquier código |
| `presupuesto_pit.py` | No | Con los segundos medidos por movimiento y por pinza, dice si el cambio entra en el tope de 8 s |
| `brazo_laboratorio.py` | — | Adaptador que usan `medir` y `ciclo`: cumple nuestro `puerto.py` con `pymycobot`. Solo hasta que el curso publique el suyo |

`brazo_laboratorio.py` confirma cada movimiento leyendo `get_coords` (llegó si x, y, z quedan a ≤ 5 mm). La
lógica de la pinza (abrir a 100, cerrar a 14, `agarrado`/`vacia`/`error`) viene de `PinzaMyCobot` de Harold855
(Gran Reto del JetCobot, que la tomó del Nivel 5 del Reto 1): hay que volver a comprobarla con los cubos de 25 mm.

## Día de laboratorio, paso a paso

Todo en la Jetson de la estación, con el supervisor del curso **detenido** (nadie más debe tener abierto el puerto
serie) y con alguien con la mano en la parada del brazo. Los CSV quedan en `experimentos/jetcobot/`; al terminar se
copian a `05_Datos_del_laboratorio/<fecha>_jetcobot_<tema>/` con una nota de quién midió.

**1. Diagnóstico (no mueve).**
```bash
python3 scripts/jetcobot/diagnostico_jetcobot.py --puerto /dev/ttyUSB0
```
Si sale FALLA (servos apagados, lecturas inválidas), no seguir.

**2. Enseñar las poses de un rol (no mueve; el brazo se lleva a mano).**
```bash
cp estacion/config/poses.plantilla.yaml estacion/config/poses_rol2.yaml   # y poner rol: 2
python3 scripts/jetcobot/laboratorio.py soltar                 # SUJETAR el brazo antes
# llevar el brazo a mano sobre la cuna del carrito (en su pose nominal del dock):
python3 scripts/jetcobot/laboratorio.py --autor "Jorge" leer-pose --rol 2 --nombre cuna_aprox
# ... cuna_agarre, cuna_dejar, pose_libre, y las de bandeja con --ranura 0..3:
python3 scripts/jetcobot/laboratorio.py --autor "Jorge" leer-pose --rol 2 --nombre almacen_agarre --ranura 0
python3 scripts/jetcobot/laboratorio.py fijar
```
Cada línea impresa se pega en `poses_rol2.yaml`. Las de bandeja van como lista de 4, en orden de ranura.
`posiciones.py` rechaza el archivo si falta una pose o si parece estar en metros.

**3. Medir cuánto tarda el brazo (mueve).** Entre dos poses parecidas a un tramo real (por ejemplo, de
`cuna_aprox` a `recepcion_aprox[0]`):
```bash
python3 scripts/jetcobot/laboratorio.py --autor "Jorge" medir \
    --desde "[x, y, z, rx, ry, rz]" --hasta "[x, y, z, rx, ry, rz]" --velocidades 30 50 70 90 --pinza
python3 scripts/jetcobot/presupuesto_pit.py --mover <s a la velocidad elegida> --pinza <s>
```
Meta: en E2 y E3, **≤ 0.53 s por movimiento** con los dos atajos (≤ 0.46 s sin ellos). Subir la velocidad solo
si el brazo sigue llegando sin golpes y dentro de 5 mm.

**4. Ciclo completo con nuestra estrategia (mueve).** Con el carrito o su plantilla en el dock, la pieza que trae
en la cuna y la bandeja cargada:
```bash
python3 scripts/jetcobot/laboratorio.py --autor "Jorge" ciclo --rol 2 \
    --poses estacion/config/poses_rol2.yaml --velocidad 30 --sin-tope
```
Empezar a velocidad 30 y `--sin-tope`; cuando el ciclo salga bien varias veces, subir la velocidad y quitar
`--sin-tope` para que corte en los 8 s de `estacion.yaml`. Probar también la pose desplazada
(`--dx 0.04`, `--dth 6`) para verificar la compensación. Cada ciclo deja el tiempo de cada paso en
`tiempos_ciclo.csv`.

## Sin brazo

Todos los comandos aceptan `--simular` (brazo falso que llega al instante): sirve para practicar y para revisar
los archivos de poses antes de ir al laboratorio.

## Limitaciones

- Probado solo con pruebas automáticas (`tests/jetcobot/`, con un `pymycobot` falso) y `--simular`, en Python
  3.13 y 3.8.20. **Nunca se ejecutó contra un brazo real.**
- El puerto `/dev/ttyUSB0` y 1 000 000 baudios son los del Reto 1 y del Gran Reto (brazo `arm-07`): confirmar en
  cada estación del GranPrix.
- La llegada se confirma por posición, no por orientación (rx, ry, rz).
- Los límites articulares del diagnóstico son los del Reto 1, no los del supervisor del curso (no publicado).
