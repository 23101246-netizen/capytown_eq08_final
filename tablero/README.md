# tablero/ — Tablero de Pits (web) del eq08

Página que corre en el Pi5 del carrito y se abre desde cualquier navegador de la red en `http://IP:8080`.
Solo usa la biblioteca estándar de Python y archivos propios: **no necesita internet** (el carrito no tiene).

| Archivo | Qué hace |
|---|---|
| `nodo_tablero.py` | Nodo ROS 2 `tablero`: sirve la página y la conecta con el carrito (odometría, batería, cámara, turno, bandera, enlace, estaciones y `eventos.jsonl` de la misión). Las órdenes llaman a los servicios de `maquina_pit` |
| `servidor.py` | Servidor HTTP (`/`, `/datos.json`, `POST /orden`, `/video.mjpg`). Con `--simulado` corre una misión simulada para probar sin robot |
| `estado.py` | Reglas del tablero sin ROS: banderas, estados de estación, cronómetro, intervenciones y el JSON que lee la página |
| `panel.html`, `panel.js`, `panel.css` | La página (se refresca cada 0.5 s = 2 Hz) |
| `datos_simulados.py` | Datos de prueba en archivo (modo «doble clic», sin servidor) |

## Probar sin robot

```bash
python3 tablero/servidor.py --simulado --ritmo 5     # abrir http://localhost:8080
```
El turno llega solo a los 3 s; «Iniciar» hace la cuenta 3-2-1 y la misión simulada arranca. E-STOP, Reset carrito y Reiniciar vuelta actúan sobre ella.

## En el carrito

```bash
python3 carrito/arranque.py robot --tablero --cmd-topic <entrada de twist_mux> --camara-yaml ... --tamano-mm ...
```
Con `--tablero` la misión **espera el «Iniciar» del tablero** (aunque tenga el turno) y escribe `resultados/eventos.jsonl`, que el tablero lee.

Detalle de cada bloque, qué está verificado y qué falta probar en el laboratorio: [`docs/tablero_y_evidencia.md`](../docs/tablero_y_evidencia.md#panel-tablero).
