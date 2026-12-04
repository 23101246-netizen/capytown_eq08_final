# Informe del equipo eq08 · GranPrix Delivery

**Borrador del 4 de diciembre de 2026.** Integrantes: Sebastián Escobar y Jorge Rivera.

Este informe se completa después de la carrera. Lo que ya sabemos está escrito; lo que todavía no ha pasado
queda marcado como **[PENDIENTE]** con lo que hay que anotar. En cada dato decimos de dónde sale:

- **Comprobado:** lo vimos pasar con el carro de verdad en el laboratorio.
- **En simulación:** lo vimos en la computadora, no en el carro.
- **Supuesto:** un valor que tomamos de ejemplo y que todavía hay que medir.
- **Pendiente:** aún no se ha hecho.

## 1. Lo que dijimos que pasaría y lo que pasó

Antes de la carrera firmamos una predicción (está en [`prediccion_firmada.md`](prediccion_firmada.md)).
La sacamos del simulador del curso, porque el carro todavía no ha dado una vuelta completa al circuito.

| | Lo que predijimos | Lo que pasó |
|---|---|---|
| Veces que el carrito tuvo que volver a intentar estacionarse (en las 4 vueltas) | unas 4 (entre 1 y 7) | **[PENDIENTE]** |
| Tiempo por vuelta | unos 2 minutos | **[PENDIENTE]** |
| Vueltas completas | 4 | **[PENDIENTE]** |
| Veces que una persona tuvo que meter la mano | 0 | **[PENDIENTE]** |

**[PENDIENTE]** Después de la carrera, explicar en dos o tres frases por qué acertamos o fallamos.

## 2. Hasta dónde llegamos con el carro de verdad

Probamos el carro número 4 en el laboratorio el 3 de diciembre. Esto es lo que vimos:

- **Comprobado:** el carro avanza en línea recta un metro y gira un cuarto de vuelta a la izquierda cuando se lo pedimos.
- **Comprobado:** todo arranca con un solo comando, sin tener que abrir varias ventanas.
- **Comprobado:** cuando le pedimos dar el cuadrado completo, no termina en el mismo punto donde empezó. En el último lado
  se va cargando hacia la izquierda.
- **Pendiente:** no hemos medido cuántos centímetros se desvía ni en qué lado empieza a fallar. Es lo primero que haremos
  en la próxima visita al laboratorio, con una cinta métrica y anotándolo en la bitácora.
- **Pendiente:** la cámara todavía no ha leído las marcas de las esquinas con el carro andando.

Lo que creemos que pasa (**supuesto**): cada vez que el carro gira, se pasa o se queda corto por muy poco, y en cada
lado avanza un poquito más o un poquito menos de lo que cree. Uno solo de esos errores no se nota, pero se van sumando
lado tras lado y por eso al final no cierra el cuadrado. Justamente para eso sirve la parada en cada esquina: el carro
mira la marca de la estación, se da cuenta de dónde está de verdad y corrige antes de seguir.

## 3. Por qué tuvimos que intervenir y cómo se habría evitado

Una fila por cada vez que alguien tocó el carro o el brazo durante la carrera.

| Vuelta y esquina | Qué pasó | Por qué pasó | Qué lo habría evitado |
|---|---|---|---|
| **[PENDIENTE]** | | | |

Lo que ya nos obligó a intervenir en las pruebas (**comprobado**, en el laboratorio):

- El programa del cuadrado no arrancaba dentro del carro por dos detalles en el guion de arranque. Los arreglamos a mano
  en el carro y se los pasamos a Jorge para dejarlos en el repositorio. **Qué lo evita:** probar el arranque en el carro
  antes de cada sesión, no solo en la computadora.
- El carro no tiene internet, así que no pudimos instalar la herramienta que lee las marcas. Preparamos una alternativa que
  usa lo que ya viene instalado (**pendiente** de probar en el carro). **Qué lo evita:** llevar todo lo necesario en una
  memoria antes de ir al laboratorio.

## 4. El error antes y después de cada parada

En cada esquina anotamos qué tan lejos llegó el carro del lugar correcto antes de corregirse y después de corregirse.
Para que la parada sirva, el error de después tiene que ser menor en al menos 7 de cada 10 paradas.

| | Antes de corregir | Después de corregir |
|---|---|---|
| En simulación (40 carreras de 4 vueltas) | el carro llega fuera del margen permitido unas 4 veces por carrera; sin paradas llegaría mal unas 16 veces | queda dentro del margen |
| En la carrera | **[PENDIENTE]** | **[PENDIENTE]** |

**Cómo se va ajustando el carro.** El carro lleva dos números que dicen qué tanto se equivoca: uno para lo que avanza
y otro para lo que gira. Empiezan en "no me equivoco" y en cada parada los corrige un poco, comparando lo que quiso hacer
con lo que de verdad hizo. Si todo va bien, esos números se van acercando poco a poco al valor real y dejan de moverse.

- **En simulación:** con los valores de ejemplo del simulador, los dos números se acercan al valor real en la primera o
  segunda vuelta y después se quedan muy cerca de él (a menos de 1 %).
- **[PENDIENTE]** Poner aquí la gráfica de esos dos números durante la carrera (sale de la evidencia de los pits).

## 5. Qué nos falta y qué mejoraríamos

**Lo que falta antes de la carrera (pendiente):**

1. Medir cuánto se desvía el carro en cada lado y volver a sacar la predicción con esos números.
2. Que la cámara lea las marcas con el carro andando y que la parada corrija de verdad.
3. La estación con el brazo (parte de Jorge): el brazo todavía no se ha probado con nuestro programa. Con los tiempos de
   ejemplo, el cambio de pieza en las esquinas del medio tarda unos 15 segundos y el límite es 10 (**supuesto**, falta
   medir con el brazo real).
4. Dar al menos una vuelta completa al circuito, con el brazo y el carro juntos.

**Nuestra propuesta de mejora.** El problema más grande que vimos es que el carro se va de lado poco a poco y nadie se
entera hasta la siguiente esquina. Proponemos que la cámara también mire hacia adelante mientras el carro avanza y le
ayude a mantenerse derecho, en lugar de esperar a la esquina para corregir. Así llegaría más cerca, necesitaría menos
reintentos y cada vuelta sería más rápida. El curso da un punto extra por esto, así que vale la pena intentarlo si nos
queda tiempo.
