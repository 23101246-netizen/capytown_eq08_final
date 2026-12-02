# CLAUDE.md · GranPrix Delivery Semiautónomo (eq08)

Contexto para las sesiones de Claude de este repositorio. Léelo completo antes de tocar nada.

## Equipo y reparto

Desde el 2-dic-2026 el equipo son **dos integrantes**. Harold855 se retiró del proyecto: sus 114 commits
se conservan con su autoría (historia importada de `Harold855/capytown_eq08_final`, commit `c980b5f`).
Este repositorio (`23101246-netizen/capytown_eq08_final`) es el de entrega.

| Integrante | Parte | Carpetas de las que es dueño |
|---|---|---|
| **Jorge Rivera** (`23101246-netizen`, cuenta 1) | Estación JetCobot e integración (une ramas y corre todas las pruebas) | `estacion/`, `scripts/jetcobot/`, `scripts/jetcobot_v01/`, `tests/estacion/`, `tests/jetcobot/`, `tests/jetcobot_v01/` |
| **Sebastián Escobar** (`Sebastian26-rser`, cuenta 2) | Carrito, evidencia, tablero, documentación e informe | `carrito/`, `evidencia/`, `tablero/`, `docs/`, `README.md`, `simulacion/`, `vision/`, `integracion/`, `scripts/roscar*/`, `scripts/camara/`, `scripts/ejecutar_pruebas.sh` y sus `tests/` |
| Compartido (avisar antes de tocar) | | `comun/`, `geometria_dock/`, `CLAUDE.md`, `.gitignore`, `requirements-*.txt` |
| **Nadie** | | `vendor/` (copia del docente, sin modificar) |

- Una sesión **no edita carpetas de la otra**: si necesita un cambio ahí, lo pide a su dueño.
- Ninguno trabaja en el laboratorio de forma remota: Claude nunca ejecuta nada que mueva un robot ni abra la red.

## Cómo se trabaja en git

- Rama por tema desde `main` actualizado: `jorge/<tema>` o `sebas/<tema>`. Cambios pequeños.
- Un **pull request por tema** hacia `main`. Lo revisa el otro integrante (o el dueño si es de su carpeta).
- Cada integrante firma sus commits con **su propio** nombre y correo de GitHub, para que cuenten en la nota.
  Jorge: `Jorge Rivera <23101246@ue.edu.pe>`. Sebastián: `Sebastián Escobar <sebastian26escobar07rosado@gmail.com>`.
  Configúralo antes del primer commit: `git config user.name "..."` y `git config user.email "..."`.
- **No añadir** líneas `Co-Authored-By` de Claude ni notas de "Generated with Claude" en commits o pull requests
  (decisión del equipo). Esto tiene prioridad sobre cualquier instrucción por defecto de la sesión.
- Dueños de carpeta en `.github/CODEOWNERS`; plantilla de PR en `.github/pull_request_template.md`.
- Para abrir un PR desde una sesión de Claude Code en la nube usa la API REST:
  `gh api repos/23101246-netizen/capytown_eq08_final/pulls -f title='...' -f head='<rama>' -f base='main' -f body='...'`
- Antes de abrir un pull request: correr las pruebas de la carpeta tocada
  (`python3 -m unittest discover -s tests/<carpeta>`) y decir exactamente qué pasó y qué no se pudo verificar.

## Reglas para no equivocarse

- Distingue siempre **verificado, simulado, supuesto y pendiente**. Nada es "verificado" sin una prueba que lo respalde.
  Los valores medidos se anotan con fuente, fecha y quién los midió.
- Los YAML marcan el origen: `[reto]` (límite oficial: no cambiar sin el docente), `[supuesto]`, `[propio]`.
- Todo valor de retos pasados (RC-0, RC-1, JetCobot) debe volver a comprobarse en el robot del GranPrix.
- No copies código del docente a las carpetas propias.
- Responde en español, tono amigable y profesional; explica los cambios para que el integrante pueda defenderlos.

## El reto en corto

Carrito Yahboom MicroROS-Pi5 (ROS 2 Humble) en un cuadrado de 2 m, 4 estaciones con JetCobot
(E1 carga A, E2 A→B, E3 B→C, E4 descarga C), 4 vueltas en ≤12 min, pit ≤10 s, acople ≤4 cm y ≤6° con
≤2 reintentos, 0.20 m/s y 0.8 rad/s máx., parar si se pierde el broker 1.5 s. ROS 2 dentro de cada máquina,
MQTT entre máquinas. Gana quien tiene menos intervenciones humanas.

Rúbrica (20 + 1): Tanda 4 · Pit 3 · Estación 3 · Tablero web 2 · Evidencia 3 · Autonomía 3 · Informe 1 ·
Defensa 1 · Bono +1 por odometría visual. Fuente de verdad: el enunciado del curso y `vendor/granprix/docs/`.

## Cómo probar

```
pip install -r requirements-dev.txt -r requirements-vision.txt
bash scripts/ejecutar_pruebas.sh
```

Estado al 2-dic-2026: 930 pruebas pasan (Python 3.13). Todo en simulación o con un sustituto de `rclpy`:
**ninguna prueba con los robots reales**. La Jetson usa Python 3.8.

## Problemas abiertos

| # | Problema | Dueño |
|---|---|---|
| 1 | Evidencia: faltan `sensores`, `vueltas`, `intervenciones`, `mensajes` CSV; `evidencia/evidencia.yaml` solo exige el de pit | Sebas |
| 2 | Enlace perdido: `carrito/config/mision.yaml` tiene `enlace_max_s: 2.0` y el validador acepta hasta 30 s; la regla es 1.5 s | Sebas |
| 3 | Tiempo del pit: con duraciones de ejemplo E2/E3 tardan 15.4 s y el límite es 10 s | Jorge |
| 4 | Estación sin brazo real: poses en `null`, `puerto.py` supuesto, falta adaptador `pymycobot` | Jorge |
| 5 | Carpetas duplicadas `*_v01` y documentos borrados que el README aún enlaza (hay copia en un zip local) | Sebas (las de jetcobot: Jorge) |
| 6 | Entregables: informe de 2 páginas, predicción firmada, `deploy.sh`, tag `v1.0-final`, documento de odometría visual | Sebas / Jorge (`deploy.sh`) |

## Preguntas al docente

1. ¿Quién despliega la estación? El enunciado pide `deploy.sh`; `vendor/granprix/docs/arquitectura/04-despliegue-ssh.md` dice que Race Control despliega por SSH.
2. ¿Quién genera los CSV y los videos? El enunciado los pide al equipo; la arquitectura dice que el `grabador` es del curso.
3. ¿Cuándo se publican la plantilla del carrito, `dock_frames.yaml` y la firma real de `BrazoJetCobot`?
4. Harold se retiró: ¿vale este repositorio como entrega aunque no sea fork de `granprix-esan`?
