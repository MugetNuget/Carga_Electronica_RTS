# Prompt para Claude: informe final y presentación de 15 minutos

## Encargo

Lee completos los archivos adjuntos y prepara, en español:

1. El informe académico final en Markdown.
2. Un esquema de presentación oral de **15 minutos exactos**, con diapositivas, tiempos, notas para exponer y evidencia visual requerida.
3. Una matriz final que muestre dónde se cumple cada requisito de la guía y qué evidencia falta recopilar.

El proyecto se titula “Sistema Supervisor y de Control en Tiempo Real para Carga Electrónica”. Conserva los autores **Duván Felipe Vélez Restrepo y Santiago Cáceres**. Escribe para una presentación universitaria; sé claro, técnico y crítico. No inventes nombres, conexiones, pruebas, mediciones, capturas, resultados, bibliografía ni declaraciones de los autores.

## Fuentes y precedencia

Lee:

- `Guía de Proyecto Final_RTS_2026-2.pdf`: requisitos académicos obligatorios.
- `Carga_Electronica_RTS.ino`: implementación actual y fuente principal para describir el software.
- `Practica_Final_RTS.pdf` y `Notas.md`: contexto y borradores anteriores; no asumas que lo descrito allí está implementado.
- `prompt_para_github_copilot.md`: especificación inicial, que puede contener requisitos ya reemplazados.

Si las fuentes discrepan, sigue la guía para los requisitos académicos y el código actual para describir la implementación. La aclaración más reciente de los autores es que el modelo actual va **sin amplificador** y es una **simulación por Serial**. Los documentos anteriores describen un amplificador LM358, pines y una carga física; presenta esa diferencia como una decisión/cambio pendiente de validar, no como una conexión actual.

## Qué pide la guía del curso

El proyecto debe explicar al menos tres componentes generales de un sistema de tiempo real: tareas periódicas y/o aperiódicas, requisitos temporales, llamadas/sincronización/temporizadores, planificación y prioridades, exclusión mutua, reloj de tiempo real y RTOS. La exposición final debe durar 15 minutos y cubrir, según corresponda:

- Procedimiento de diseño e implementación y RTOS utilizado.
- RTC seleccionado/configurado, **si se usó**.
- Código C/C++ y funcionamiento de las tareas.
- Algoritmo de planificación, si aplica.
- Restricciones temporales especificadas.
- Los componentes de tiempo real seleccionados.
- Capturas de la ejecución, bibliografía/cibergrafía, declaración de uso de IA y conclusiones.

El código usa planificación expropiativa de prioridades fijas; no lo describas como un algoritmo dinámico. Rate Monotonic puede mencionarse solo para las tareas periódicas y explicando su alcance. La tarea aperiódica de rearme no se clasifica por RM.

## Implementación actual: simulación por Serial

El archivo actual `Carga_Electronica_RTS.ino`:

- Es un sketch Arduino para ESP32 que usa el FreeRTOS integrado.
- Fue compilado con Arduino CLI 1.6.0, core `esp32:esp32` 4.0.0 y FQBN `esp32:esp32:esp32` (ESP32 Dev Module). La compilación terminó correctamente. Esto **no** significa que se haya cargado o ejecutado en una placa.
- Es una simulación de software: no usa GPIO, PWM, ISR, PCNT, optoacopladores ni circuito físico; no genera pulsos eléctricos. Las frecuencias de entrada y salida son variables numéricas del modelo.
- La interfaz es el Monitor Serial a 115200 baudios. `Vin` inicia en 12 V y `P_obj` en 80 W.
- Crea tres tareas de aplicación en Core 1 y protege el estado compartido con `xSemaphoreCreateMutex()`.

| Tarea del código | Tipo y periodo | Prioridad | Comportamiento real del sketch |
|---|---|---:|---|
| `Task_SafetyReset` | Aperiódica, por notificación | 4 | Espera con `ulTaskNotifyTake()`. El comando `R`/`RESET` la notifica mediante `xTaskNotifyGive()`. Activa la bandera simulada de rearme durante `vTaskDelay(pdMS_TO_TICKS(1000))` y luego limpia la bandera de protección. No acciona un pin. |
| `Task_Simulation` | Periódica, 20 ms con `vTaskDelayUntil()` | 3 | Calcula la referencia, simula la respuesta de frecuencia/realimentación, calcula potencia del MOSFET y del shunt, simula el enclavamiento y registra jitter y máximo observado de ejecución. |
| `Task_ConsoleUI` | Periódica, 150 ms con `vTaskDelayUntil()` | 1 | Lee comandos Serial disponibles sin esperar una línea completa e imprime la telemetría y el estado. |

El `loop()` de Arduino queda bloqueado; las tres tareas de aplicación anteriores realizan el trabajo. No afirmes que la simulación prueba el comportamiento eléctrico de la carga.

### Comandos del Monitor Serial

- `V=12`: cambia el voltaje configurado.
- `P=80`: cambia la potencia objetivo; el máximo aceptado es 80 W.
- `TRIP`: inyecta una falla **simulada** para probar el enclavamiento.
- `R` o `RESET`: solicita el rearme **simulado**, que dura nominalmente un segundo en ticks del RTOS.

La entrada es procesada por la tarea periódica de consola; por ello puede tardar hasta un periodo de consola en atenderse. No llames a esa latencia una medición si no se ha ejecutado y registrado.

## Modelo matemático sin amplificador

No uses la ganancia 31 del borrador anterior en el modelo actual. El sketch supone que la caída del shunt va directamente al rango de 0–3 V asociado al LM331. Indica que la compatibilidad eléctrica real de esa conexión no ha sido verificada.

```text
Vin_seguro = max(Vin, 1.5 V)
I_objetivo = P_obj / Vin_seguro
Vshunt_ref = I_objetivo * Rshunt
Vref = min(max(Vshunt_ref, 0 V), 3 V)
Fout = Vref * 1000 Hz/V

F_in_simulada -> Vshunt = Fin * 0.001 V/Hz
I_simulada = Vshunt / Rshunt
P_MOSFET = Vin_configurado * I_simulada
P_SHUNT = I_simulada^2 * Rshunt
```

Usa `Rshunt = 0.1 Ω`. Distingue siempre la potencia del MOSFET de la disipación del shunt: los 80 W son el objetivo de potencia del MOSFET; el shunt sensa corriente y su potencia se calcula con `I²R`. `P_MOSFET = Vin * I` es la ecuación del modelo y supone que `Vin` representa aproximadamente la tensión sobre el MOSFET. No hay sensor independiente del bus ni medición real de `VDS`.

Valores teóricos de régimen estacionario del modelo para `P_obj = 80 W` (son **cálculos**, no resultados experimentales):

| Vin | Vref / Fout aproximada | Corriente | P_MOSFET | P_SHUNT |
|---:|---:|---:|---:|---:|
| 5 V | 1.60 V / 1600 Hz | 16.0 A | 80 W | 25.6 W |
| 12 V | 0.667 V / 667 Hz | 6.67 A | 80 W | 4.44 W |
| 24 V | 0.333 V / 333 Hz | 3.33 A | 80 W | 1.11 W |

La simulación aproxima la frecuencia medida a la referencia con un filtro sencillo (`Fin += (Fout - Fin) * 0.20` cada 20 ms). Explica que es una respuesta artificial del modelo, no una calibración del LM331. La potencia térmica admisible del shunt es un dato crítico pendiente; no infieras que el componente físico soporte esos valores.

## Tiempo real, reloj y métricas

- Describe prioridades fijas expropiativas en FreeRTOS. Para el subconjunto periódico, la tarea de control de 20 ms tiene más prioridad que la consola de 150 ms, compatible con el orden RM. La tarea de rearme es aperiódica y tiene prioridad 4.
- Explica `xTaskCreatePinnedToCore()`, `vTaskDelayUntil()`, `xSemaphoreCreateMutex()`, `ulTaskNotifyTake()` y `xTaskNotifyGive()` de acuerdo con el código.
- `esp_timer_get_time()` da una base de tiempo monotónica de alta resolución usada para jitter/tiempo de ejecución. No es un RTC de calendario. No se configuró RTC externo; explica esto si la guía pregunta por RTC.
- El código registra máximos observados de jitter y ejecución para la tarea de simulación. No los llames WCET demostrado ni afirmes cumplimiento de deadlines. No hay captura de métricas de ejecución incluida; usa `[PENDIENTE: ejecutar y capturar]`.
- Los periodos están en el código, pero no se mide el incumplimiento de deadlines. Si propones `D=T`, identifícalo como supuesto de diseño, no como resultado.

## Estado de las pruebas y evidencias

Está verificada la **compilación**, no la ejecución en una ESP32. No hay en las fuentes capturas reales del Monitor Serial, mediciones físicas, oscilogramas ni pruebas de carga. En el informe y la presentación:

- Reporta como resultado verificado solo la compilación indicada arriba.
- Separa resultados calculados del modelo, salida observada al ejecutar y pruebas de hardware.
- Deja placeholders como `[CAPTURA SERIAL: PENDIENTE]`, `[CAPTURA DE COMPILACIÓN: PENDIENTE]` y `[EJECUCIÓN EN PLACA: PENDIENTE]`; no generes capturas ni logs ficticios.
- Propón un procedimiento reproducible para subir el sketch, abrir Serial a 115200, probar `V=12`, `P=80`, `TRIP` y `R`, y guardar capturas. Deja los resultados de esa ejecución como pendientes.
- Aclara que el modo actual no controla ni valida una carga física y que el equipo real está reportado como fallando/no conectado.

## Estructura requerida del informe

1. Título, autores, resumen y palabras clave.
2. Introducción, motivación y objetivos.
3. Requisitos del curso y componentes de tiempo real cubiertos.
4. Marco teórico: FreeRTOS, planificación expropiativa por prioridad fija, RM para tareas periódicas, tareas aperiódicas, mutex/herencia de prioridad, notificaciones y tiempo monotónico.
5. Descripción del sistema previsto y separación clara entre hardware propuesto y simulación implementada.
6. Modelo matemático sin amplificador, unidades, cálculo de potencia en MOSFET y shunt, límites y supuestos.
7. Diseño temporal: tabla de tareas, periodos, prioridades y deadlines asumidos o pendientes.
8. Implementación: Arduino/FreeRTOS, tres tareas, Serial, mutex, notificación, comandos y simulación.
9. Procedimiento reproducible de compilación y prueba por Serial.
10. Resultados: compilación verificada, resultados matemáticos identificados como cálculos y espacios para capturas/ejecución pendiente.
11. Discusión: qué demuestra y qué no demuestra la simulación; limitaciones y riesgos, incluida la potencia térmica del shunt.
12. Conclusiones y trabajo futuro, incluyendo validación con circuito funcional.
13. Declaración de uso de IA, pendiente de confirmación de los autores.
14. Referencias verificables.
15. Apéndice opcional con comandos y tabla de requisitos.

## Entregable adicional: presentación oral

Propón una presentación de **15:00 minutos exactos**. Incluye una tabla con número de diapositiva, título, duración, puntos que se explican, evidencia visual y notas para el expositor. Comprueba que la suma de tiempos sea exactamente 15 minutos. Cubre explícitamente los puntos de la guía: diseño/implementación, RTOS, RTC (explicar que no se usa uno dedicado), tareas/código, planificación, restricciones temporales, capturas, bibliografía, uso de IA y conclusiones. Incluye una demostración Serial solo como procedimiento previsto, salvo que haya evidencia de ejecución real.

Termina con una matriz de cumplimiento que asocie cada requisito de la guía con: sección del informe, diapositiva y evidencia disponible o pendiente.

## Declaración de IA y referencias

El borrador previo menciona Gemini. No escribas una declaración final en primera persona ni afirmes qué modelos usaron los autores sin confirmación. Incluye un texto provisional marcado `[CONFIRMAR CON LOS AUTORES]` que permita registrar con transparencia los modelos realmente usados (incluido Claude si se emplea para generar el informe) y un resumen fiel de los prompts.

Usa bibliografía académica y documentación oficial de FreeRTOS/Espressif cuando respalden afirmaciones concretas. Comprueba títulos, autores, fechas y enlaces; no inventes referencias ni conserves citas del borrador si no puedes verificarlas.

## Reglas finales

- Distingue **diseño físico previsto**, **simulación implementada**, **compilación comprobada**, **ejecución en placa** y **medición experimental**.
- No atribuyas a la simulación GPIO, PWM, interrupciones, PCNT, adquisición de sensores ni control de potencia real.
- No llames “medido” a un valor calculado ni “WCET” a un máximo observado sin calificación.
- No afirmes que la carga disipó 80 W durante las pruebas: no se conectó.
- Marca lo no confirmado con `[PENDIENTE: ...]` y termina con una lista breve y priorizada de datos que deben completar los autores.
- Entrega el informe, la presentación y la matriz de cumplimiento en secciones claramente separadas de Markdown.
