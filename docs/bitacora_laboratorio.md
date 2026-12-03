# Bitácora de laboratorio (ROSCar, eq08)

Una entrada por sesión, la más reciente arriba. Se anota **todo**, también lo que falló: sirve para el informe (causa raíz de cada intervención) y para defender los valores de los YAML. Guion de trabajo: [`guion_laboratorio.md`](guion_laboratorio.md).

Plantilla (copiar debajo y llenar):

```
## AAAA-MM-DD · Sesión N
- Quiénes:
- Robot (número / IP):                  Batería al inicio / al final:
- Superficie:                           Luz:
- Commit del repositorio usado (git rev-parse --short HEAD):
- Frecuencia de /odom:                  ¿Tópico de imagen? (nombre):

### Etapas
| Etapa | ¿Pasó? | Notas |
|---|---|---|
| 0 Preparar robot | | |
| 1 Movimiento y escalas | | |
| 2 Cámara y tag | | |
| 3 Montaje de cámara | | |
| 4 Acople | | |
| 5 Misión | | |

### Valores medidos (fuente: qué script / cinta, quién midió)
- cd = , ca =  (analizar_movimientos.py, N corridas)
- Lado del tag impreso:  mm
- Focal / offset de la cámara:
- camara_en_robot: x = , y = , yaw =
- tag_en_dock: x = , y = , yaw =

### Cambios en la configuración
| Archivo | Clave | Antes | Después | Por qué |
|---|---|---|---|---|

### Intervenciones y fallas
| Hora | Qué pasó | Causa probable | Qué lo evitaría |
|---|---|---|---|

### Pendiente para la próxima sesión
-
```
