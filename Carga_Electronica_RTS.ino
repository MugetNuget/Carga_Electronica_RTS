 #include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

// ============================================================================
// 1. CONFIGURACIÓN DE HARDWARE Y PINOUT (ESP32-WROOM)
// ============================================================================
static const uint8_t PIN_BTN_RESET      = 0;   // Botón BOOT integrado (ISR externa)
static const uint8_t PIN_OPTO_REF_PWM   = 22;  // Salida Opto 1: PWM 0-3 kHz (50% duty)
static const uint8_t PIN_OPTO_RESET_OUT = 21;  // Salida Opto 3: Pulso 1 s de rearme
static const uint8_t PIN_OPTO_FB_IN     = 2;   // Entrada Opto 2: Pulsos 0-3 kHz (V/F)

// false = Emula internamente la planta/LM331 (ideal para sustentar por USB)
// true  = Mide frecuencia real entrante por GPIO 2 desde la tarjeta de potencia
static const bool USE_HW_FEEDBACK = false;

// Configuración periférico LEDC (compatible con Arduino-ESP32 v2.x y v3.x)
static const uint8_t LEDC_CHANNEL_REF = 0;
static const uint8_t LEDC_RES_BITS    = 8;     // Resolución 0..255 (128 = 50% duty)
static const uint32_t LEDC_INIT_FREQ  = 1000;

// ============================================================================
// 2. PARÁMETROS DEL SISTEMA Y PERIODOS DE TIEMPO REAL
// ============================================================================
static const float R_SHUNT      = 0.002f;   // Resistencia shunt de sensado [2 mOhm]
static const float AMP_GAIN     = 31.0f;    // Ganancia amplificador no inversor Av = 31
static const float MAX_POWER_W  = 80.0f;    // Disipación máxima del MOSFET [W]
static const float MAX_SIGNAL_V = 3.0f;     // Tensión máxima de escala LM331 [V]
static const float HZ_PER_VOLT  = 1000.0f;  // Sensibilidad LM331: 1 kHz/V (0-3 kHz)

static const uint32_t PERIOD_REF_MS   = 10;    // Tarea 2: Control de referencia
static const uint32_t PERIOD_PLANT_MS = 20;    // Tarea 3: Dinámica de planta / captura
static const uint32_t PERIOD_SENSE_MS = 50;    // Tarea 4: Cálculo de potencia y corte
static const uint32_t PERIOD_UI_MS    = 150;   // Tarea 5: Consola Serial
static const uint32_t RESET_PULSE_MS  = 1000;  // Tarea 1: Duración pulso rearme Opto 3

enum TaskMetricIndex {
  IDX_REF = 0,
  IDX_PLANT = 1,
  IDX_SENSE = 2,
  IDX_UI = 3,
  NUM_PERIODIC_TASKS = 4
};

struct SystemState {
  float vin;
  float targetPower;
  float referenceV;
  float frequencyOut;
  float frequencyIn;
  float powerMosfet;
  float powerShunt;
  bool protectionLatched;
  bool resetActive;
  uint32_t jitterMaxUs[NUM_PERIODIC_TASKS];
  uint32_t execMaxUs[NUM_PERIODIC_TASKS];
  uint32_t resetLatencyMaxUs;
  uint32_t resetCount;
};

static SystemState state = {
    12.0f, 80.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    false, false, {0, 0, 0, 0}, {0, 0, 0, 0}, 0, 0};

static SemaphoreHandle_t stateMutex = nullptr;
static TaskHandle_t resetTaskHandle = nullptr;

// Variables compartidas con ISRs
static volatile int64_t lastResetTriggerUs = 0;
static volatile int64_t lastIsrDebounceUs  = 0;
static volatile uint32_t hwPulseCounter    = 0;

// Buffer de comandos Serial
static char inputLine[48];
static size_t inputLength = 0;
static bool inputTooLong  = false;

// ============================================================================
// 3. FUNCIONES AUXILIARES DE HARDWARE Y PARSEO
// ============================================================================
static void setReferencePwmHz(float freqHz) {
  if (freqHz < 1.0f) {
    // Salida en 0 Hz (nivel bajo continuo para evitar división por cero en LEDC)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_OPTO_REF_PWM, 0);
#else
    ledcWrite(LEDC_CHANNEL_REF, 0);
#endif
    return;
  }

  const uint32_t clampedHz = static_cast<uint32_t>(
      freqHz > 3000.0f ? 3000.0f : freqHz);
  const uint32_t halfDuty = (1U << (LEDC_RES_BITS - 1)); // 128 -> 50% duty cycle

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcChangeFrequency(PIN_OPTO_REF_PWM, clampedHz, LEDC_RES_BITS);
  ledcWrite(PIN_OPTO_REF_PWM, halfDuty);
#else
  ledcSetup(LEDC_CHANNEL_REF, clampedHz, LEDC_RES_BITS);
  ledcWrite(LEDC_CHANNEL_REF, halfDuty);
#endif
}

static bool parsePositiveFloat(const char *text, float *value) {
  char *end = nullptr;
  const float parsed = strtof(text, &end);
  if (end == text || !isfinite(parsed) || parsed <= 0.0f) {
    return false;
  }
  while (isspace(static_cast<unsigned char>(*end))) {
    ++end;
  }
  if (*end != '\0') {
    return false;
  }
  *value = parsed;
  return true;
}

static bool equalsIgnoreCase(const char *a, const char *b) {
  while (*a && *b) {
    if (toupper(static_cast<unsigned char>(*a)) !=
        toupper(static_cast<unsigned char>(*b))) {
      return false;
    }
    ++a;
    ++b;
  }
  return *a == '\0' && *b == '\0';
}

static void processCommand(char *line) {
  while (isspace(static_cast<unsigned char>(*line))) {
    ++line;
  }
  size_t length = strlen(line);
  while (length > 0 && isspace(static_cast<unsigned char>(line[length - 1]))) {
    line[--length] = '\0';
  }
  if (length == 0) {
    return;
  }

  if (equalsIgnoreCase(line, "R") || equalsIgnoreCase(line, "RESET")) {
    lastResetTriggerUs = esp_timer_get_time();
    xTaskNotifyGive(resetTaskHandle);
    Serial.println("[CMD] Rearme solicitado por Serial.");
    return;
  }

  if (equalsIgnoreCase(line, "TRIP")) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    state.protectionLatched = true;
    xSemaphoreGive(stateMutex);
    Serial.println("[CMD] Falla simulada: proteccion enclavada.");
    return;
  }

  if (equalsIgnoreCase(line, "STATS")) {
    SystemState snap;
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    snap = state;
    xSemaphoreGive(stateMutex);
    Serial.println("=== METRICAS TEMPORALES PARA CHEDDAR / INFORME ===");
    Serial.printf("T1 SafetyReset (Aperiodica) | LatenciaMax=%lu us | Eventos=%lu\n",
                  (unsigned long)snap.resetLatencyMaxUs,
                  (unsigned long)snap.resetCount);
    Serial.printf("T2 ControlRef  (T=10 ms)    | JitterMax=%lu us | WCET_Obs=%lu us\n",
                  (unsigned long)snap.jitterMaxUs[IDX_REF],
                  (unsigned long)snap.execMaxUs[IDX_REF]);
    Serial.printf("T3 PlantSim    (T=20 ms)    | JitterMax=%lu us | WCET_Obs=%lu us\n",
                  (unsigned long)snap.jitterMaxUs[IDX_PLANT],
                  (unsigned long)snap.execMaxUs[IDX_PLANT]);
    Serial.printf("T4 PowerSense  (T=50 ms)    | JitterMax=%lu us | WCET_Obs=%lu us\n",
                  (unsigned long)snap.jitterMaxUs[IDX_SENSE],
                  (unsigned long)snap.execMaxUs[IDX_SENSE]);
    Serial.printf("T5 ConsoleUI   (T=150 ms)   | JitterMax=%lu us | WCET_Obs=%lu us\n",
                  (unsigned long)snap.jitterMaxUs[IDX_UI],
                  (unsigned long)snap.execMaxUs[IDX_UI]);
    return;
  }

  const char key = static_cast<char>(toupper(static_cast<unsigned char>(line[0])));
  if ((key == 'V' || key == 'P') && line[1] == '=') {
    float value = 0.0f;
    if (!parsePositiveFloat(line + 2, &value) ||
        (key == 'P' && value > MAX_POWER_W)) {
      Serial.println("[ERR] Valor invalido. Use V>0 y 0<P<=80 (ej: V=12, P=60).");
      return;
    }

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    if (key == 'V') {
      state.vin = value;
    } else {
      state.targetPower = value;
    }
    xSemaphoreGive(stateMutex);

    Serial.printf("[CMD] %c configurado: %.2f %s\n", key, value,
                  key == 'V' ? "V" : "W");
    return;
  }

  Serial.println("[INFO] Comandos: V=12, P=60, TRIP, R (o boton BOOT), STATS.");
}

static void readSerialCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (inputTooLong) {
        Serial.println("[ERR] Comando demasiado largo; descartado.");
      } else if (inputLength > 0) {
        inputLine[inputLength] = '\0';
        processCommand(inputLine);
      }
      inputLength = 0;
      inputTooLong = false;
    } else if (!inputTooLong) {
      if (inputLength < sizeof(inputLine) - 1) {
        inputLine[inputLength++] = c;
      } else {
        inputTooLong = true;
      }
    }
  }
}

// ============================================================================
// 4. RUTINAS DE INTERRUPCIÓN (ISR)
// ============================================================================
void IRAM_ATTR ISR_BotonReset() {
  const int64_t nowUs = esp_timer_get_time();
  // Antirrebote por software de 200 ms
  if ((nowUs - lastIsrDebounceUs) > 200000LL) {
    lastIsrDebounceUs  = nowUs;
    lastResetTriggerUs = nowUs;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(resetTaskHandle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

void IRAM_ATTR ISR_FeedbackPulse() {
  hwPulseCounter = hwPulseCounter + 1;
}

// ============================================================================
// 5. TAREAS DE TIEMPO REAL (CORE 1)
// ============================================================================

// TAREA 1 (Aperiódica | Prioridad 5 - Máxima): Gestión de rearme en GPIO 21
static void Task_SafetyReset(void *parameter) {
  (void)parameter;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const int64_t wakeUs = esp_timer_get_time();
    const int64_t diffUs = wakeUs - lastResetTriggerUs;
    const uint32_t latencyUs = diffUs > 0 ? static_cast<uint32_t>(diffUs) : 0;

    digitalWrite(PIN_OPTO_RESET_OUT, HIGH); // Pulso físico 1 s en GPIO 21 (Opto 3)

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    state.resetActive = true;
    state.resetCount++;
    if (latencyUs > state.resetLatencyMaxUs) {
      state.resetLatencyMaxUs = latencyUs;
    }
    xSemaphoreGive(stateMutex);

    vTaskDelay(pdMS_TO_TICKS(RESET_PULSE_MS)); // Sostiene pulso 1000 ms

    digitalWrite(PIN_OPTO_RESET_OUT, LOW);

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    state.resetActive = false;
    state.protectionLatched = false;
    xSemaphoreGive(stateMutex);
  }
}

// TAREA 2 (Periódica T = 10 ms | Prioridad 4): Consigna y salida PWM en GPIO 22
static void Task_ControlRef(void *parameter) {
  (void)parameter;
  const TickType_t period = pdMS_TO_TICKS(PERIOD_REF_MS);
  TickType_t lastWake = xTaskGetTickCount();
  int64_t expectedUs = esp_timer_get_time() + PERIOD_REF_MS * 1000LL;

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    const int64_t startUs = esp_timer_get_time();
    const int64_t diffUs = startUs - expectedUs;
    const uint32_t jitterUs = static_cast<uint32_t>(diffUs < 0 ? -diffUs : diffUs);
    expectedUs += PERIOD_REF_MS * 1000LL;

    xSemaphoreTake(stateMutex, portMAX_DELAY);

    float refV = 0.0f;
    float freqOut = 0.0f;

    if (state.vin > 0.0f && !state.protectionLatched) {
      const float safeVin = state.vin < 1.5f ? 1.5f : state.vin;
      refV = (state.targetPower / safeVin) * R_SHUNT * AMP_GAIN;
      if (!isfinite(refV) || refV > MAX_SIGNAL_V) {
        refV = MAX_SIGNAL_V;
      }
      freqOut = refV * HZ_PER_VOLT;
    }

    state.referenceV   = refV;
    state.frequencyOut = freqOut;
    setReferencePwmHz(freqOut); // Actualiza tren de pulsos en GPIO 22 (Opto 1)

    const int64_t elapsedUs = esp_timer_get_time() - startUs;
    const uint32_t execUs = elapsedUs > 0 ? static_cast<uint32_t>(elapsedUs) : 0;
    if (jitterUs > state.jitterMaxUs[IDX_REF]) {
      state.jitterMaxUs[IDX_REF] = jitterUs;
    }
    if (execUs > state.execMaxUs[IDX_REF]) {
      state.execMaxUs[IDX_REF] = execUs;
    }

    xSemaphoreGive(stateMutex);
  }
}

// TAREA 3 (Periódica T = 20 ms | Prioridad 3): Dinámica de planta o captura GPIO 2
static void Task_PlantSim(void *parameter) {
  (void)parameter;
  const TickType_t period = pdMS_TO_TICKS(PERIOD_PLANT_MS);
  TickType_t lastWake = xTaskGetTickCount();
  int64_t expectedUs = esp_timer_get_time() + PERIOD_PLANT_MS * 1000LL;

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    const int64_t startUs = esp_timer_get_time();
    const int64_t diffUs = startUs - expectedUs;
    const uint32_t jitterUs = static_cast<uint32_t>(diffUs < 0 ? -diffUs : diffUs);
    expectedUs += PERIOD_PLANT_MS * 1000LL;

    xSemaphoreTake(stateMutex, portMAX_DELAY);

    if (USE_HW_FEEDBACK) {
      noInterrupts();
      const uint32_t pulses = hwPulseCounter;
      hwPulseCounter = 0;
      interrupts();
      // Frecuencia en GPIO 2 = pulsos / 0.020 s = pulsos * 50 Hz
      state.frequencyIn = static_cast<float>(pulses) * (1000.0f / PERIOD_PLANT_MS);
    } else {
      // Modelo de primer orden del conjunto LM331 (F/V) + Etapa Analógica + LM331 (V/F)
      state.frequencyIn += (state.frequencyOut - state.frequencyIn) * 0.20f;
      if (state.protectionLatched) {
        state.frequencyIn = 0.0f;
      }
    }

    const int64_t elapsedUs = esp_timer_get_time() - startUs;
    const uint32_t execUs = elapsedUs > 0 ? static_cast<uint32_t>(elapsedUs) : 0;
    if (jitterUs > state.jitterMaxUs[IDX_PLANT]) {
      state.jitterMaxUs[IDX_PLANT] = jitterUs;
    }
    if (execUs > state.execMaxUs[IDX_PLANT]) {
      state.execMaxUs[IDX_PLANT] = execUs;
    }

    xSemaphoreGive(stateMutex);
  }
}

// TAREA 4 (Periódica T = 50 ms | Prioridad 2): Medición de potencia y corte por límite
static void Task_PowerSense(void *parameter) {
  (void)parameter;
  const TickType_t period = pdMS_TO_TICKS(PERIOD_SENSE_MS);
  TickType_t lastWake = xTaskGetTickCount();
  int64_t expectedUs = esp_timer_get_time() + PERIOD_SENSE_MS * 1000LL;

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    const int64_t startUs = esp_timer_get_time();
    const int64_t diffUs = startUs - expectedUs;
    const uint32_t jitterUs = static_cast<uint32_t>(diffUs < 0 ? -diffUs : diffUs);
    expectedUs += PERIOD_SENSE_MS * 1000LL;

    xSemaphoreTake(stateMutex, portMAX_DELAY);

    const float ampShuntV = state.frequencyIn / HZ_PER_VOLT;
    const float shuntV    = ampShuntV / AMP_GAIN;
    const float current   = shuntV / R_SHUNT;
    state.powerMosfet     = state.vin * current;
    state.powerShunt      = current * current * R_SHUNT;

    // Protección digital de respaldo si la potencia excede en >5% la consigna o 80 W
    if (state.powerMosfet > (state.targetPower * 1.05f) ||
        state.powerMosfet > (MAX_POWER_W * 1.02f)) {
      state.protectionLatched = true;
    }

    const int64_t elapsedUs = esp_timer_get_time() - startUs;
    const uint32_t execUs = elapsedUs > 0 ? static_cast<uint32_t>(elapsedUs) : 0;
    if (jitterUs > state.jitterMaxUs[IDX_SENSE]) {
      state.jitterMaxUs[IDX_SENSE] = jitterUs;
    }
    if (execUs > state.execMaxUs[IDX_SENSE]) {
      state.execMaxUs[IDX_SENSE] = execUs;
    }

    xSemaphoreGive(stateMutex);
  }
}

// TAREA 5 (Periódica T = 150 ms | Prioridad 1 - Baja): Telemetría Serial
static void Task_ConsoleUI(void *parameter) {
  (void)parameter;
  const TickType_t period = pdMS_TO_TICKS(PERIOD_UI_MS);
  TickType_t lastWake = xTaskGetTickCount();
  int64_t expectedUs = esp_timer_get_time() + PERIOD_UI_MS * 1000LL;

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    const int64_t startUs = esp_timer_get_time();
    const int64_t diffUs = startUs - expectedUs;
    const uint32_t jitterUs = static_cast<uint32_t>(diffUs < 0 ? -diffUs : diffUs);
    expectedUs += PERIOD_UI_MS * 1000LL;

    readSerialCommands();

    SystemState copy;
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    copy = state;
    xSemaphoreGive(stateMutex);

    const char *status = copy.resetActive ? "REARME" :
                         copy.protectionLatched ? "ALERTA" : "OK";

    Serial.printf(
        "RTS | Vin=%.2fV | Vref=%.3fV | Fout=%.0fHz | Fin=%.1fHz | "
        "P_MOS=%.2fW | P_SHUNT=%.3fW | Est=%s | JitterRef=%luus | WCETRef=%luus\n",
        copy.vin, copy.referenceV, copy.frequencyOut, copy.frequencyIn,
        copy.powerMosfet, copy.powerShunt, status,
        static_cast<unsigned long>(copy.jitterMaxUs[IDX_REF]),
        static_cast<unsigned long>(copy.execMaxUs[IDX_REF]));

    const int64_t elapsedUs = esp_timer_get_time() - startUs;
    const uint32_t execUs = elapsedUs > 0 ? static_cast<uint32_t>(elapsedUs) : 0;

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    if (jitterUs > state.jitterMaxUs[IDX_UI]) {
      state.jitterMaxUs[IDX_UI] = jitterUs;
    }
    if (execUs > state.execMaxUs[IDX_UI]) {
      state.execMaxUs[IDX_UI] = execUs;
    }
    xSemaphoreGive(stateMutex);
  }
}

// ============================================================================
// 6. INICIALIZACIÓN DEL SISTEMA (SETUP)
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(250);

  // Configuración de GPIOs según diseño hardware
  pinMode(PIN_BTN_RESET, INPUT_PULLUP);
  pinMode(PIN_OPTO_RESET_OUT, OUTPUT);
  digitalWrite(PIN_OPTO_RESET_OUT, LOW);
  pinMode(PIN_OPTO_FB_IN, INPUT);

  // Inicialización de PWM hardware (LEDC) en GPIO 22 para Opto 1
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_OPTO_REF_PWM, LEDC_INIT_FREQ, LEDC_RES_BITS);
#else
  ledcSetup(LEDC_CHANNEL_REF, LEDC_INIT_FREQ, LEDC_RES_BITS);
  ledcAttachPin(PIN_OPTO_REF_PWM, LEDC_CHANNEL_REF);
#endif
  setReferencePwmHz(0.0f);

  stateMutex = xSemaphoreCreateMutex();
  if (stateMutex == nullptr) {
    Serial.println("ERROR CRITICO: Fallo al crear stateMutex.");
    while (true) {
      delay(1000);
    }
  }

  // Creación de las 5 tareas fijadas estrictamente al Core 1 (monoprocesador)
  const BaseType_t ok1 = xTaskCreatePinnedToCore(
      Task_SafetyReset, "SafetyReset", 3072, nullptr, 5, &resetTaskHandle, 1);
  const BaseType_t ok2 = xTaskCreatePinnedToCore(
      Task_ControlRef, "ControlRef", 3072, nullptr, 4, nullptr, 1);
  const BaseType_t ok3 = xTaskCreatePinnedToCore(
      Task_PlantSim, "PlantSim", 3072, nullptr, 3, nullptr, 1);
  const BaseType_t ok4 = xTaskCreatePinnedToCore(
      Task_PowerSense, "PowerSense", 3072, nullptr, 2, nullptr, 1);
  const BaseType_t ok5 = xTaskCreatePinnedToCore(
      Task_ConsoleUI, "ConsoleUI", 4096, nullptr, 1, nullptr, 1);

  if (ok1 != pdPASS || ok2 != pdPASS || ok3 != pdPASS ||
      ok4 != pdPASS || ok5 != pdPASS) {
    Serial.println("ERROR CRITICO: No se pudieron crear las 5 tareas.");
    while (true) {
      delay(1000);
    }
  }

  // Habilitar interrupciones externas una vez creadas las tareas
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_RESET), ISR_BotonReset, FALLING);
  if (USE_HW_FEEDBACK) {
    attachInterrupt(digitalPinToInterrupt(PIN_OPTO_FB_IN), ISR_FeedbackPulse, RISING);
  }

  Serial.println("\n========================================================");
  Serial.println(" Sistema RTS Carga Electronica (5 Tareas - Core 1)");
  Serial.println(" Pinout: PWM_Out=GPIO22 | Reset_Out=GPIO21 | FB_In=GPIO2");
  Serial.println(" Comandos: V=12 | P=60 | TRIP | R / Boton BOOT | STATS");
  Serial.println("========================================================");
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}