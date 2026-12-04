# Predicción firmada · equipo eq08

**Borrador del 4 de diciembre de 2026. Todavía no está firmada.**

Antes de la carrera, cada equipo dice cuántas veces cree que su carrito tendrá que volver a intentar estacionarse y
cuánto tardará cada vuelta. Después se compara con lo que pasó de verdad.

## Nuestra predicción

| | Lo que esperamos | Rango probable |
|---|---|---|
| Veces que el carrito vuelve a intentar estacionarse, sumando las 4 vueltas | **4** | entre 1 y 7 |
| Tiempo por vuelta | **2 minutos** | 1 min 57 s a 2 min 2 s |
| Tiempo total de las 4 vueltas | **8 minutos** | el límite es 12 |

## De dónde salen estos números

- **En simulación:** los sacamos del simulador del curso (la misma cuenta, pasada a Python en
  `simulacion/modelo_granprix.py`), con el carro corrigiéndose en cada esquina, 4 vueltas y 40 carreras distintas.
  En la mitad de las carreras hubo 4 reintentos o menos, y en 9 de cada 10 hubo 6 o menos. La vuelta tardó
  en promedio 2 minutos.
- **Supuesto:** usamos los valores de ejemplo del simulador para el carro, porque todavía no medimos cuánto se
  equivoca nuestro carro al avanzar y al girar. También supusimos que el brazo cambia la pieza en 6 segundos.
- **En simulación, caso malo:** en un reto anterior, un carro parecido giraba entre 7 y 11 % más de lo pedido. Si
  el nuestro hace lo mismo, el simulador da unos 7 reintentos (entre 3 y 10) y la vuelta casi no cambia de tiempo.
- **Pendiente:** antes de firmar, medir el carro en el laboratorio, volver a correr el simulador con esos números y
  cambiar esta tabla si sale distinto. Si el brazo tarda más (con los tiempos de ejemplo de la estación, unos 15
  segundos en las esquinas del medio), cada vuelta durará más de lo que dice aquí.

## Firmas

Firmamos esta predicción antes de la carrera.

| Nombre | Firma | Fecha |
|---|---|---|
| Sebastián Escobar | | |
| Jorge Rivera | | |
