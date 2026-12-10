# Rol y Objetivo
Actúa como un experto en Sistemas Embebidos y Sistemas de Tiempo Real (RTS). Tu objetivo es generar el código completo, funcional y bien comentado en C/C++ para **Arduino IDE**, utilizando **FreeRTOS** (nativo en ESP32), para controlar y supervisar una **Carga Electrónica Aislada Galvánicamente** usando una placa **ESP32 WROOM-32**.

El código debe ser sencillo, determinista, evitar complejidad innecesaria y cumplir con los requisitos de un Sistema de Tiempo Real (tareas periódicas y aperiódicas, prioridades fijas, exclusión mutua con Mutex y medición de métricas temporales).

---

# Contexto del Hardware y Física del Sistema
El sistema consta de una etapa digital (ESP32 WROOM-32) aislada mediante 3 optoacopladores digitales hacia una etapa de potencia analógica (MOSFET de potencia + Amplificador Operacional LM358 + Conversores Frecuencia-Voltaje y Voltaje-Frecuencia LM331).

### 1. Parámetros Físicos Reales (Implementación)
* **Potencia Máxima Objetivo ($P_{obj}$):** $80\,\text{W}$ (en una sola rama/MOSFET).
* **Resistencia Shunt ($R_{shunt}$):** $0.1\,\Omega$.
* **Ganancia del Amplificador Operacional (LM358):** $G = 1 + \frac{R_4}{R_7} = 1 + \frac{30\,\text{k}\Omega}{1\,\text{k}\Omega} = 31$.
* **Conversores LM331:** Relación lineal donde $0\,\text{V}$ equivalen a $0\,\text{Hz}$ y $3.0\,\text{V}$ equivalen a $3000\,\text{Hz}$ ($1\,\text{V} = 1000\,\text{Hz}$).
* **Voltaje de Entrada ($V_{in}$):** Ingresado por el usuario mediante el Monitor Serial (ej. `5`, `12`, `15`, `24` Voltios).

### 2. Fórmulas Matemáticas del Sistema
* **Cálculo del Voltaje de Referencia Amplificado ($V_{ref\_amp}$):**
  Para que el MOSFET disipe $80\,\text{W}$ dado un voltaje de entrada $V_{in}$ (con un mínimo de seguridad de $1.5\,\text{V}$ para evitar división por cero), la corriente deseada es $I = \frac{80}{\max(V_{in}, 1.5)}$. El voltaje amplificado que representa esta corriente es:
  $$V_{ref\_amp} = \left( \frac{80}{\max(V_{in}, 1.5)} \right) \cdot R_{shunt} \cdot G = \left( \frac{80}{\max(V_{in}, 1.5)} \right) \cdot 0.1 \cdot 31$$
  *(Nota: Si $V_{ref\_amp} > 3.0\,\text{V}$, debe saturarse/limitarse a $3.0\,\text{V}$).*
* **Conversión de Referencia a Frecuencia ($F_{out}$):**
  $$F_{out} = \left( \frac{V_{ref\_amp}}{3.0} \right) \cdot 3000\,\text{Hz}$$
* **Cálculo de Potencia Real Medida ($P_{real}$):**
  A partir de la frecuencia leída desde el circuito ($F_{in}$, entre $0$ y $3000\,\text{Hz}$):
  1. $V_{medido\_amp} = \left( \frac{F_{in}}{3000.0} \right) \cdot 3.0$
  2. $V_{shunt} = \frac{V_{medido\_amp}}{31}$
  3. $I_{real} = \frac{V_{shunt}}{0.1}$
  4. $P_{real} = V_{in} \cdot I_{real}$
* *(Nota de contexto: El circuito analógico interno tiene una protección con enclavamiento/latch que se dispara al superar el $105\%$ del valor de referencia; cuando eso ocurre, el MOSFET deja de conducir hasta recibir un pulso de reinicio).*

---

# Distribución de Pines (ESP32 WROOM-32)
1. **Pin IO 22 (Salida - Opto 1):** Genera una señal PWM con **50% de ciclo de trabajo** y frecuencia variable entre **$0\,\text{Hz}$ y $3000\,\text{Hz}$** ($F_{out}$) usando el periférico hardware `ledc`.
2. **Pin IO 2 (Entrada - Opto 2):** Recibe una señal cuadrada/PWM (50% duty) entre **$0\,\text{Hz}$ y $3000\,\text{Hz}$** ($F_{in}$) proveniente del LM331 de sensado. (Implementar lectura precisa mediante interrupción externa o contador de pulsos/timer de microsegundos `esp_timer_get_time()`).
3. **Pin IO 21 (Salida - Opto 3):** Envía un pulso en alto (`HIGH`) de exactamente **1 segundo ($1000\,\text{ms}$)** para resetear/desactivar el latch de protección analógica cuando el usuario lo solicite.

---

# Arquitectura de Tiempo Real Requerida (FreeRTOS)
Fija todas las tareas al **Core 1** (`xTaskCreatePinnedToCore`) para mantener un modelo monoprocesador estricto y utiliza un **Mutex** (`xSemaphoreCreateMutex`) para proteger la estructura de datos compartida (`voltaje_entrada`, `frecuencia_salida`, `frecuencia_medida`, `potencia_actual`, `estado_proteccion`).

Implementa las siguientes **4 tareas**:

1. **`Task_SafetyReset` (Prioridad 4 - Más Alta | Aperiódica):**
   * Se bloquea esperando una notificación (`ulTaskNotifyTake`) disparada cuando el usuario envía el comando de reset (ej. letra `'r'` o `'R'`) por el Monitor Serial (o por un botón físico opcional).
   * Al activarse, pone `IO 21` en `HIGH`, espera exactamente `vTaskDelay(pdMS_TO_TICKS(1000))`, y vuelve a poner `IO 21` en `LOW`.
2. **`Task_GenRef` (Prioridad 3 | Periódica - $T = 20\,\text{ms}$):**
   * Usa `vTaskDelayUntil` para periodicidad estricta.
   * Lee `voltaje_entrada` protegido por Mutex, calcula $V_{ref\_amp}$ y $F_{out}$ ($0 - 3000\,\text{Hz}$).
   * Actualiza la frecuencia del PWM en el **IO 22** manteniendo siempre el **50% de duty cycle** (si $F_{out} == 0$, apaga la salida).
   * Mide y guarda su tiempo de ejecución (WCET) usando `esp_timer_get_time()`.
3. **`Task_MedirPot` (Prioridad 2 | Periódica - $T = 50\,\text{ms}$):**
   * Usa `vTaskDelayUntil`.
   * Lee la frecuencia actual en el **IO 2** ($0 - 3000\,\text{Hz}$). (Si no se detectan flancos en un tiempo prudente, asume $0\,\text{Hz}$).
   * Calcula $V_{medido\_amp}$, $I_{real}$ y $P_{real}$, y actualiza la estructura compartida bajo Mutex.
   * Mide y guarda su tiempo de ejecución (WCET).
4. **`Task_InterfazSerial` (Prioridad 1 - Más Baja | Periódica - $T = 200\,\text{ms}$):**
   * Lee comandos del puerto Serial (`Serial.available()`) sin bloquear el sistema:
     * Si el usuario escribe un número (ej. `12` o `24`), actualiza `voltaje_entrada` (validando que sea $> 0$).
     * Si el usuario escribe `'r'` o `'R'`, notifica a `Task_SafetyReset` (`xTaskNotifyGive`).
   * Imprime de forma ordenada en el Monitor Serial (CMD): Voltaje configurado ($V_{in}$), Frecuencia enviada ($F_{out}$), Frecuencia leída ($F_{in}$), Potencia disipada actual ($P_{real}$ en Watts) y los tiempos de ejecución medidos (WCET en microsegundos) de las tareas críticas para poder reportarlos en el informe académico.

---

# Entregables esperados en tu respuesta
1. Código completo en un único archivo `.ino` listo para copiar, pegar y compilar en Arduino IDE (compatible con el core ESP32 v2.x o v3.x, indicando claramente qué versión de `ledc` estás usando).
2. Breve explicación de cómo probar el código usando únicamente el Monitor Serial de Arduino IDE.