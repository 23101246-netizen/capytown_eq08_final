# Estación JetCobot: estrategia de cambio de pieza (`app_equipo`)

Código del equipo que corre en cada estación del GranPrix. Cuando el carrito se detiene en el dock, el brazo JetCobot retira la pieza que trae y deja la siguiente. Hay **un solo programa para las cuatro estaciones**: el rol es un parámetro.

| Rol | Retira de la cuna | Coloca en la cuna |
|---|---|---|
| E1 | — | A |
| E2 | A | B |
| E3 | B | C |
| E4 | C | — |

> **Estado:** todo está probado **solo con el brazo simulado**. Nunca se ejecutó contra un JetCobot real. Ver [Estado](#estado-verificado--simulado--supuesto--pendiente).

## Cómo encaja

```
Race Control (MQTT) ─► supervisor_estacion (curso) ─► EstrategiaCambio.cambiar(pose, pieza_trae) ─► brazo
                                                         (este código)                          (BrazoJetCobot)
```

- El `supervisor_estacion` es del curso: recibe la pose del carrito, llama a la estrategia, valida y congela el brazo si algo sale mal.
- **El equipo solo habla con el objeto `brazo`**, nunca con el puerto serie ni con el broker.
- La estrategia no se recupera sola: si un paso falla, devuelve el error y el supervisor decide.

## Archivos

| Archivo | Qué hace |
|---|---|
| `src/app_equipo/estrategia.py` | `EstrategiaCambio`: valida y luego ejecuta los pasos del rol |
| `src/app_equipo/roles.py` | Qué retira y qué coloca cada estación; 4 piezas por bandeja |
| `src/app_equipo/posiciones.py` | Carga y valida las poses enseñadas (`poses_rolN.yaml` o `.json`) |
| `src/app_equipo/compensacion_pose.py` | Calcula dónde queda la cuna respecto al brazo según la pose del carrito, y si está al alcance |
| `src/app_equipo/configuracion.py` | Carga y valida `config/estacion.yaml` |
| `src/app_equipo/puerto.py` | Contrato: `PoseDock`, `ResultadoCambio` y el puerto `BrazoJetCobot` (**supuesto**) |
| `src/app_equipo/brazo_simulado.py` | Brazo falso con reloj falso, para pruebas |
| `config/estacion.yaml` | Tolerancias, tope de tiempo y geometría del montaje |
| `config/poses.plantilla.yaml` | Plantilla de poses de un rol (todo en `null`) |

## Uso

Desde la raíz del repositorio, con el brazo simulado:

```python
import sys
sys.path[:0] = ['.', 'estacion/src']

from app_equipo.brazo_simulado import BrazoSimulado
from app_equipo.configuracion import cargar_estacion
from app_equipo.estrategia import EstrategiaCambio
from app_equipo.posiciones import cargar
from app_equipo.puerto import PoseDock

cfg = cargar_estacion('estacion/config/estacion.yaml')
poses = cargar('estacion/config/poses_rol2.yaml')   # copia de la plantilla, con poses enseñadas
brazo = BrazoSimulado()
estrategia = EstrategiaCambio(2, brazo, poses, reloj=brazo.reloj, **cfg.argumentos_estrategia())

r = estrategia.cambiar(PoseDock(dx=0.01, dy=-0.005, dth=1.5), pieza_trae='A')
print(r.ok, r.pieza_dejo, r.t_cambio, r.error)
```

- `PoseDock`: desplazamiento del carrito respecto al dock (`dx`, `dy` en **metros**, `dth` en **grados**).
- `ResultadoCambio`: `ok`, `pieza_dejo` (lo que queda en la cuna), `t_cambio` (s) y `error` (texto o `None`).
- La estrategia lleva la cuenta de la ranura de bandeja (`indice`, de 0 a 4). Para reanudar tras un reinicio se usa `fijar_indice(n)`.

## Qué pasa en `cambiar()`

1. **Validación, sin mover el brazo.** Si algo falla, devuelve el error sin llamar al brazo:

   | Error | Causa |
   |---|---|
   | `NO_CONFIGURADO` | No hay poses o son de otro rol |
   | `POSE_NO_FINITA` | `dx`, `dy` o `dth` es NaN o infinito |
   | `FUERA_DE_TOLERANCIA` | El carrito está a más de 4 cm o 6° del dock |
   | `PIEZA_INESPERADA` | La pieza que trae no es la que este rol retira |
   | `BANDEJA_AGOTADA` | Ya se usaron las 4 ranuras |
   | `FUERA_DE_ALCANCE` | La cuna cae fuera del radio de trabajo del brazo |

2. **Ejecución de los pasos.** Primero los pasos de retirar (cuna → recepción), luego los de colocar (almacén → cuna) y al final `pose_libre`, para que el brazo no quede sobre la trayectoria del carrito. Las poses de la cuna se corrigen en x e y con el desplazamiento medido del carrito.
3. **Corte por tiempo o por fallo.** Antes de cada paso revisa el tope (`tiempo_max_s`). Si se pasa, devuelve `TIEMPO_EXCEDIDO antes de <paso>`. Si el brazo falla, devuelve `MOVIMIENTO_FALLIDO`, `PINZA_NO_ABRIO`, `AGARRE_EN_VACIO` o `PINZA_ERROR` junto con el nombre del paso. Si hay una excepción, devuelve `EXCEPCION <tipo>: <mensaje>`.

## Configuración

- **`config/estacion.yaml`**: la tolerancia de 4 cm y 6° es `[reto]`, y el cargador rechaza valores más laxos. El tope de 8 s es `[propio]`. Toda la geometría (cuna, base del brazo y alcance de 0.14 a 0.22 m) es `[supuesto]` hasta recibir `dock_frames.yaml` del docente y medir el montaje.
- **`config/poses.plantilla.yaml`**: se copia a `poses_rolN.yaml` y se llena **en el laboratorio, con el brazo real y el carrito en su pose nominal**. Las poses son `[x, y, z, rx, ry, rz]` en milímetros y grados (convención de `pymycobot`). Nunca se copian de otro día ni de otro brazo. La carga falla y dice qué falta si hay poses sin enseñar, valores que parecen estar en metros o coordenadas de más de 600 mm.

## Estado (verificado · simulado · supuesto · pendiente)

| Tema | Estado |
|---|---|
| Lógica de validación y pasos por rol | **Simulado**: pruebas con `BrazoSimulado` |
| Interfaz `BrazoJetCobot` (`puerto.py`) | **Supuesto**: el curso aún no publica la firma real. Si cambia, solo se ajusta ese archivo |
| Geometría de la cuna y del brazo | **Supuesto**: falta `dock_frames.yaml` y medir el montaje |
| Poses de trabajo | **Pendiente**: todas en `null`, se enseñan en el laboratorio con `scripts/jetcobot/laboratorio.py leer-pose` |
| Adaptador real sobre `pymycobot` | **Pendiente**: no existe todavía |
| Tiempo del pit | **Simulado** con duraciones de ejemplo; **pendiente de medir**. Ver el riesgo abajo |
| Python 3.8 en la Jetson | **Supuesto**: solo análisis estático con `vermin`; probado en 3.13 |

### Riesgo principal: el tiempo

El pit completo debe durar **10 s o menos**, contando acople y reset; el tope del brazo en `estacion.yaml` es
`tiempo_max_s: 8.0`. El brazo simulado usa duraciones de ejemplo, **no medidas**: 1.0 s por movimiento y
0.4 s por pinza.

| Rol | Sin atajos | Con los dos atajos (desde el 2.º pit) |
|---|---|---|
| E1 (solo coloca) | 7 mov + 3 pinza ≈ **8.2 s** | 7 mov + 2 pinza ≈ 7.8 s |
| E2 y E3 (retiran y colocan) | 13 mov + 5 pinza ≈ **15.0 s** | 12 mov + 4 pinza ≈ **13.6 s** |
| E4 (solo retira) | 7 mov + 3 pinza ≈ **8.2 s** | 6 mov + 2 pinza ≈ 6.8 s |

Qué se cambió y qué queda:

- **Siempre (sin riesgo):** E2 y E3 ya no abren la pinza antes de ir al almacén. Acaban de soltar la pieza en la
  recepción, así que ya está abierta. Ahorra 0.4 s (antes 15.4 s).
- **Atajo `reusar_pinza_abierta`** (apagado): todo cambio exitoso termina con la pinza abierta, así que el
  siguiente no la vuelve a abrir. Se olvida tras cualquier fallo, excepción o `fijar_indice`. Encender solo si en
  el laboratorio se ve que nada la cierra entre pits.
- **Atajo `atajo_tras_recepcion`** (apagado): tras soltar en la recepción no vuelve a subir; va directo a la
  pose siguiente. Encender solo si las poses enseñadas permiten salir en diagonal sin arrastrar la pieza.
- **Lo que falta no se arregla quitando pasos:** aun con los dos atajos, E2 y E3 necesitan que cada movimiento
  dure **0.53 s o menos en promedio** (con pinza de 0.4 s). Depende de la velocidad del brazo y de lo cerca
  que estén la cuna, la recepción y el almacén. Por eso hay que medir.

Cómo medir y decidir en el laboratorio:

1. Cronometrar los movimientos (`laboratorio.py medir`) y un ciclo de E2 con nuestra estrategia
   (`laboratorio.py ciclo --rol 2`). Pasos en `scripts/jetcobot/README.md`.
2. Con los tiempos reales por movimiento y por pinza, ver si alcanza:
   `python3 scripts/jetcobot/presupuesto_pit.py --mover 0.6 --pinza 0.3 --reusar-pinza --atajo`.
3. Si no alcanza: subir la velocidad de `mover_coords`, acercar la recepción y el almacén a la cuna, o
   bajar la altura de las poses de aproximación (menos recorrido vertical).

## Pruebas

```bash
pip install pyyaml           # las pruebas de configuración necesitan PyYAML
python3 -m unittest discover -s tests/estacion
```

53 pruebas en `tests/estacion/`, todas con el brazo simulado.

## Ver también

- `scripts/jetcobot/README.md`: el día de laboratorio paso a paso (diagnóstico, enseñar poses, medir tiempos y
  ciclo completo con la estrategia).
- `docs/arquitectura.md` y `docs/configuracion.md`.
