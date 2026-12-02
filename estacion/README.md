# Estación JetCobot · `app_equipo`

Programa del equipo que corre en la Jetson de cada estación. Es **uno solo para las cuatro estaciones**: el rol
(1 a 4) es un parámetro. Recibe la pose del carrito medida en el dock y la pieza que trae, y hace el cambio de
pieza con el brazo.

| Rol | Estación | Retira de la cuna | Coloca en la cuna |
|---|---|---|---|
| 1 | E1 · Largada | — | A |
| 2 | E2 · Pit 1 | A | B |
| 3 | E3 · Pit 2 | B | C |
| 4 | E4 · Meta | C | — |

El equipo **nunca habla con el brazo ni con el broker directamente**: solo usa el objeto `brazo` que le entrega
el `supervisor_estacion` del curso, que valida el turno, habla por MQTT y congela el brazo ante una falla
(`vendor/granprix/docs/arquitectura/02-jetcobot-estacion.md`).

## Archivos

| Archivo | Qué hace |
|---|---|
| `src/app_equipo/puerto.py` | Tipos del contrato: `PoseDock` (dx, dy en m; dth en °), `ResultadoCambio` y el puerto `BrazoJetCobot` (`mover_coords`, `abrir_pinza`, `cerrar_pinza`, `soltar_torque`). **Supuesto**: el curso aún no publica la firma real; si cambia, solo se ajusta este archivo. |
| `src/app_equipo/roles.py` | Qué retira y qué coloca cada rol; 4 piezas por bandeja. |
| `src/app_equipo/estrategia.py` | `EstrategiaCambio.cambiar(pose, pieza_trae)`: valida, arma la lista de pasos del rol y la ejecuta. |
| `src/app_equipo/posiciones.py` | Carga y valida las poses enseñadas (`poses_rolN.yaml` o `.json`). Falla cerrada si falta una pose. |
| `src/app_equipo/compensacion_pose.py` | Calcula dónde quedó la cuna respecto al brazo con la pose medida y si está al alcance. |
| `src/app_equipo/configuracion.py` | Carga `config/estacion.yaml` y rechaza tolerancias más laxas que las del reto. |
| `src/app_equipo/brazo_simulado.py` | Brazo falso con reloj manual, para probar sin hardware. |
| `config/estacion.yaml` | Tolerancias, tiempo máximo del cambio y geometría del dock. |
| `config/poses.plantilla.yaml` | Plantilla de poses: se copia a `poses_rolN.yaml` y se rellena en el laboratorio. |

## Qué hace `cambiar()`

1. **Valida antes de mover.** Si algo falla, devuelve el error **sin tocar el brazo**:

   | Error | Cuándo |
   |---|---|
   | `NO_CONFIGURADO` | No hay poses o son de otro rol |
   | `POSE_NO_FINITA` | dx, dy o dth no son números finitos |
   | `FUERA_DE_TOLERANCIA` | El carrito está a más de 4 cm o 6° del dock |
   | `PIEZA_INESPERADA` | La pieza que trae no es la que este rol retira |
   | `BANDEJA_AGOTADA` | Ya se usaron las 4 ranuras de la bandeja |
   | `FUERA_DE_ALCANCE` | La cuna cae fuera del radio de trabajo del brazo (14 a 22 cm) |

2. **Compensa la pose.** Desplaza en x e y las poses de la cuna según dónde quedó el carrito. El almacén y la
   recepción no se compensan porque están fijos en la mesa.
3. **Ejecuta los pasos** del rol: retirar (cuna → recepción), colocar (almacén → cuna) y llevar el brazo a la
   `pose_libre` para que el carrito pueda salir.
4. **Corta si algo sale mal.** Si un paso falla o se pasa del tiempo máximo, devuelve el error y **no intenta
   recuperarse solo**: el supervisor del curso decide.
5. Si todo sale bien, avanza a la siguiente ranura de la bandeja.

## Tiempo del cambio: el riesgo principal

El pit completo debe durar **≤ 10 s**, incluido el acople del carrito. Con las duraciones **de ejemplo** del
brazo simulado (1.0 s por movimiento y 0.4 s por pinza):

| Rol | Pasos | Movimientos | Pinza | Tiempo simulado |
|---|---|---|---|---|
| E1 · carga | 10 | 7 | 3 | 8.2 s |
| E2 · A → B | 19 | 13 | 6 | **15.4 s** |
| E3 · B → C | 19 | 13 | 6 | **15.4 s** |
| E4 · descarga | 10 | 7 | 3 | 8.2 s |

Estas duraciones **no están medidas**: son de ejemplo. Aun así, E2 y E3 hacen el doble de movimientos que E1 y E4,
así que hay que reducir pasos o medir el brazo real antes de confiar en el pit. El tope configurado es
`tiempo_max_s: 8.0` en `config/estacion.yaml`.

## Cómo probar sin brazo

Desde la raíz del repositorio:

```bash
python3 -m unittest discover -s tests/estacion -v
```

Las pruebas usan `BrazoSimulado`: comprueban cada rol, los rechazos de la validación, la compensación de pose,
el tiempo máximo y que las poses mal escritas (por ejemplo en metros en vez de milímetros) se rechacen.

## Estado

| Qué | Estado |
|---|---|
| Estrategia de los 4 roles, validación y compensación | **Simulado**: probado solo con `BrazoSimulado` |
| Firma de `BrazoJetCobot` | **Supuesto**: falta la versión oficial del curso |
| Geometría (cuna a 11 cm del carrito, brazo a 29 cm del dock, alcance 14 a 22 cm) | **Supuesto**: falta `dock_frames.yaml` del docente y medir el montaje |
| Poses de trabajo | **Pendiente**: todas en `null`; se enseñan en el laboratorio con el brazo real, una vez por brazo |
| Tiempo real del cambio | **Pendiente**: medir con `scripts/jetcobot/cronometro_ciclo.py` |
| Adaptador real sobre `pymycobot` | **Pendiente** |
| Ejecución en la Jetson (Python 3.8) | **Pendiente**: solo análisis estático |
| Despliegue en las 4 Jetson | **Pendiente**: confirmar con el docente si lo hace el equipo (`deploy.sh`) o Race Control por SSH |

Scripts del brazo para el laboratorio (no mueven el brazo): [`scripts/jetcobot/`](../scripts/jetcobot/README.md).
