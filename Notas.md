# Carga_Electronica_RTSCONTEXTO DEL PROYECTO FINAL - SISTEMAS DE TIEMPO REAL (RTS)
Proyecto: Sistema de Control y Supervisión de Carga Electrónica en Tiempo Real
Integrantes: Duván Felipe Vélez Restrepo y Santiago Cáceres

1. DESCRIPCIÓN DEL SISTEMA (HARDWARE Y FUNCIONAMIENTO)
- Arquitectura física de 2 tarjetas aisladas galvánicamente mediante 3 optoacopladores digitales.
- El lazo rápido de regulación de potencia es analógico (amplificador operacional + MOSFET + resistencia shunt, capaz de disipar hasta 80 W). La ESP32 actúa como supervisor digital, generador de consigna, medidor de telemetría y controlador de rearme.
- Canal 1 (Opto 1 - Referencia | ESP32 -> Tarjeta Potencia): La ESP32 genera una onda cuadrada de 0 a 3 kHz con ciclo de trabajo (duty cycle) fijo al 50%. En la tarjeta de potencia, un integrado LM331 (modo Frecuencia a Voltaje) la convierte en el voltaje de referencia que fija cuánta potencia debe disipar la rama.
- Canal 2 (Opto 2 - Realimentación | Tarjeta Potencia -> ESP32): Un segundo LM331 (modo Voltaje a Frecuencia) convierte el voltaje real de la resistencia shunt en un tren de pulsos de 0 a 3 kHz. La ESP32 mide esta frecuencia para calcular el voltaje real y la potencia disipada.
- Canal 3 (Opto 3 - Rearme / Protección | ESP32 -> Tarjeta Potencia): Un comparador analógico enclava (latch) el apagado del MOSFET ante sobrecorriente o sobrevoltaje. Ante una interrupción de rearme, la ESP32 envía un pulso digital único en ALTO durante 1 segundo (no es PWM) para destrabar la protección.

2. SOLUCIONES PLANTEADAS (ARQUITECTURA EN FREERTOS)
- Plataforma: ESP32-S3 N16R8 (o ESP32 convencional) programada en C/C++ sobre FreeRTOS. Todas las tareas se fijan al Core 1 (xTaskCreatePinnedToCore) para cumplir con la teoría de planificación monoprocesador del curso.
- Planificación: Expropiativa (preemptive) por prioridades fijas. Uso de vTaskDelayUntil() para periodicidad estricta y esp_timer_get_time() (resolución de 1 us) para medir jitter y tiempo de ejecución real (WCET).
- Tareas e Interrupciones definidas:
  * ISR_BotonReset + Task_SafetyReset (Aperiódica | Prioridad 4 - Máxima): Disparada por interrupción externa en GPIO; despierta la tarea con vTaskNotifyGiveFromISR() y pone el Opto 3 en HIGH durante 1000 ms para resetear la protección analógica.
  * Task_GenerarReferencia (Periódica T = 10 ms | Prioridad 3): Lee la consigna actual, calcula la frecuencia proporcional (0-3 kHz) y actualiza el periférico LEDC al 50% de duty cycle. Como respaldo digital, si la potencia supera 80 W, fuerza la salida a 0 Hz.
  * Task_MedirPotencia (Periódica T = 50 ms | Prioridad 2): Lee los pulsos entrantes del Opto 2 usando el contador por hardware (PCNT), aplica la ecuación inversa del LM331 para hallar V_shunt y calcula la potencia en vatios.
  * Task_Interfaz (Periódica T = 150 ms | Prioridad 1 - Soft Real-Time): Procesa nuevas consignas ingresadas por el usuario y muestra la potencia disipada y el estado de la protección.
- Exclusión mutua: Mutex de FreeRTOS (xSemaphoreCreateMutex) con herencia de prioridades (PIP) automática para proteger las variables compartidas (consigna, frecuencia medida, potencia).
- Estado actual: Informe IEEEtran en Overleaf estructurado; falta escribir el firmware definitivo y recolectar las métricas experimentales de jitter y latencias para las capturas del informe y la exposición de 15 minutos.

3. DUDAS Y PARÁMETROS DE HARDWARE PENDIENTES POR DEFINIR
Para escribir el código C/C++ definitivo en FreeRTOS necesitamos definir estos 4 puntos:
1) Pines GPIO asignados en la ESP32-S3 para: salida Opto 1 (0-3 kHz), entrada Opto 2 (0-3 kHz), salida Opto 3 (pulso 1 s) y entrada del botón/señal de interrupción de reset.
2) Ecuaciones de calibración de los LM331 y la shunt: qué voltaje de referencia equivale a 3 kHz en el conversor F/V (Opto 1), qué voltaje de shunt equivale a 3 kHz en el conversor V/F (Opto 2), y el valor en ohmios de R_shunt (o voltaje del bus) para calcular la potencia.
3) Interfaz de usuario: confirmar si el ingreso de consignas y visualización serán solo por monitor Serial o si llevarán pantalla OLED I2C (indicar pines SDA y SCL).
4) Entorno de programación: confirmar si se compilará en Arduino IDE / PlatformIO (framework Arduino) o en ESP-IDF puro.

pero hay dudas que son muy faciles de hacer, por ejemplo:

4) Entorno de programación: confirmar si se compilará en Arduino IDE / PlatformIO (framework Arduino) o en ESP-IDF puro. Usemos Arduino IDE

2) Ecuaciones de calibración de los LM331 y la shunt: qué voltaje de referencia equivale a 3 kHz en el conversor F/V (Opto 1), qué voltaje de shunt equivale a 3 kHz en el conversor V/F (Opto 2), y el valor en ohmios de R_shunt (o voltaje del bus) para calcular la potencia usted las debe tener supongo

3) Interfaz de usuario: confirmar si el ingreso de consignas y visualización serán solo por monitor Serial o si llevarán pantalla OLED I2C (indicar pines SDA y SCL). Supongo que por monitor serial o no?

1) Pines GPIO asignados en la ESP32-S3 para: salida Opto 1 (0-3 kHz), entrada Opto 2 (0-3 kHz), salida Opto 3 (pulso 1 s) y entrada del botón/señal de interrupción de reset. estos pines los sabe vos que conoces el enrutamiento hacia la ESP32