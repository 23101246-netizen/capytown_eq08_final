# Índice de documentación

Qué hay y cuándo leerlo. Los documentos están agrupados por lo que se necesita hacer.

## Para entender el proyecto y su estado
| Documento | Qué contiene |
|---|---|
| [`../README.md`](../README.md) | Página de entrada: equipo, datos, resumen del reto, circuito, pit, rúbrica y estado |
| [`referencia_del_reto.md`](referencia_del_reto.md) | El detalle del reto: reglas, pit, reparto de módulos, intervenciones, tópicos MQTT, evidencia, rúbrica, antecedentes, riesgos y preguntas abiertas al docente |
| [`desarrollo_realizado.md`](desarrollo_realizado.md) | **Registro de todo lo construido**: estado de cada pieza, evidencia, hallazgos con cifras, errores corregidos, qué falta |
| [`arquitectura.md`](arquitectura.md) | Cómo encaja el código del equipo con la arquitectura del curso, dependencias entre paquetes, flujos y adaptadores pendientes |
| [`requerimientos.md`](requerimientos.md) | Cada requisito del reto, qué lo cubre, qué prueba lo comprueba y en qué estado está |
| [`informe.md`](informe.md) | **Borrador del informe de 2 páginas** (se completa después de la carrera) |
| [`prediccion_firmada.md`](prediccion_firmada.md) | Borrador de la predicción firmada: reintentos y tiempo por vuelta, y de dónde salen |
| [`contexto_analisis.md`](contexto_analisis.md) | Análisis de los repositorios previos, del HTML oficial y del repositorio del docente |
| [`../contexto_division_reto_final.md`](../contexto_division_reto_final.md) | División del trabajo del equipo (v1.3): bloques, dependencias, plan por ventanas |

## Para preparar el entorno y correr las pruebas
| Documento | Qué contiene |
|---|---|
| [`entorno_desarrollo.md`](entorno_desarrollo.md) | PC, Race Control, WSL2/ROS 2, Pi5 y Jetson: qué está verificado |
| [`configuracion.md`](configuracion.md) | Los seis archivos YAML, qué valores son reales, supuestos o placeholders, y qué no se creó y por qué |

## Para el día de laboratorio con el ROSCar
| Documento | Qué contiene |
|---|---|
| [`guion_laboratorio.md`](guion_laboratorio.md) | **Guion del día con el ROSCar**: escalera de 10 pasos con comandos, criterios, pruebas con la estación falsa y tabla de valores a medir |
| [`procedimiento_pruebas_roscar.md`](procedimiento_pruebas_roscar.md) | Cómo se trabajó en RC-0 y RC-1 (VNC, contenedor, scripts) |
| [`material_compartido_rc1.md`](material_compartido_rc1.md) | Material del docente de RC-1 y ensayo de los scripts en su simulador |
| [`../scripts/roscar/README.md`](../scripts/roscar/README.md) | Preflight, diagnóstico, prueba de movimiento, registro y análisis de mediciones |
| [`../carrito/README.md`](../carrito/README.md) | Planificador, ejecutor, estimadores y acople: API, supuestos y verificación |
| [`bitacora_laboratorio.md`](bitacora_laboratorio.md) | Plantilla de la bitácora por sesión |

## Para la cámara y el AprilTag
| Documento | Qué contiene |
|---|---|
| [`apriltag_sin_robot.md`](apriltag_sin_robot.md) | Qué se puede probar sin robot, cifras de precisión, el efecto de la calibración y de la distorsión |
| [`procedimiento_calibracion_camara.md`](procedimiento_calibracion_camara.md) | Calibrar la focal con regla y tag (primero) y validarla fuera del eje |
| [`procedimiento_calibracion_damero.md`](procedimiento_calibracion_damero.md) | Calibrar con damero, incluida la distorsión (solo si lo anterior falla fuera del eje) |
| [`tablero_y_evidencia.md`](tablero_y_evidencia.md) | Eventos, métricas, verificador de evidencia (video, rosbag2, CSV), registro experimental y panel del tablero |
| [`mision.md`](mision.md) | Máquina de la misión: estados, vueltas y piezas, seguridad de nuestra lógica, interfaz ROS 2, plazos y lo que mostró la simulación |
| [`acople.md`](acople.md) | Acople fino con el tag y calibración por tramo: ciclo, salvaguardas, cómo se alimenta el estimador, scripts de ensayo y lo que mostró la simulación |
| [`marcos_y_reset_pose.md`](marcos_y_reset_pose.md) | Pasar la pose del tag a pose del robot en el dock y en el mapa, reset de pose, cómo medir el montaje de la cámara y cuánto pesa cada error |
| [`procedimiento_medir_tag.md`](procedimiento_medir_tag.md) | Medir la pose del tag con la cámara calibrada, motivos de rechazo y cómo validarla con regla y transportador |

## Para el día de laboratorio con el JetCobot
| Documento | Qué contiene |
|---|---|
| [`../scripts/jetcobot/README.md`](../scripts/jetcobot/README.md) | Diagnóstico de solo lectura y cronómetro del ciclo |
| [`../estacion/README.md`](../estacion/README.md) | Estrategia de cambio, supuestos, hallazgo de tiempo y cómo enseñar las poses |

## Referencias externas
- [`../vendor/README.md`](../vendor/README.md): copia fija del repositorio del docente; su documentación está en `vendor/granprix/docs/arquitectura/00`–`04`.

## Convención
Todo documento marca lo que es **verificado** (con pruebas), **simulado**, **sin verificar** o **supuesto**. Una prueba simulada no demuestra precisión, tiempo ni seguridad física.
