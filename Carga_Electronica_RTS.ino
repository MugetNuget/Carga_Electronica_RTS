#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// Simulacion por Serial: no usa pines, PWM real ni conexiones externas.
static const float R_SHUNT = 0.1f;
static const float MAX_POWER_W = 80.0f;
static const float MAX_SIGNAL_V = 3.0f;
static const float HZ_PER_VOLT = 1000.0f;
static const uint32_t CONTROL_MS = 20;
static const uint32_t CONSOLE_MS = 150;
static const uint32_t RESET_MS = 1000;

struct State {
  float vin;
  float targetPower;
  float referenceV;
  float frequencyOut;
  float frequencyIn;
  float powerMosfet;
  float powerShunt;
  bool protectionLatched;
  bool resetActive;
  uint32_t jitterMaxUs;
  uint32_t executionMaxUs;
};

static State state = {12.0f, 80.0f, 0, 0, 0, 0, 0, false, false, 0, 0};
static SemaphoreHandle_t stateMutex;
static TaskHandle_t resetTaskHandle;
static char inputLine[48];
static size_t inputLength = 0;
static bool inputTooLong = false;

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
    xTaskNotifyGive(resetTaskHandle);
    Serial.println("Rearme simulado.");
    return;
  }
  if (equalsIgnoreCase(line, "TRIP")) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    state.protectionLatched = true;
    xSemaphoreGive(stateMutex);
    Serial.println("Falla simulada: proteccion enclavada.");
    return;
  }

  const char key = static_cast<char>(toupper(static_cast<unsigned char>(line[0])));
  if ((key == 'V' || key == 'P') && line[1] == '=') {
    float value = 0.0f;
    if (!parsePositiveFloat(line + 2, &value) ||
        (key == 'P' && value > MAX_POWER_W)) {
      Serial.println("Valor invalido. Use V>0 y 0<P<=80; ejemplos: V=12, P=60.");
      return;
    }

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    if (key == 'V') {
      state.vin = value;
    } else {
      state.targetPower = value;
    }
    xSemaphoreGive(stateMutex);
    Serial.printf("%c configurado: %.2f %s\n", key, value,
                  key == 'V' ? "V" : "W");
    return;
  }

  Serial.println("Comandos: V=12, P=80, TRIP, R o RESET.");
}

static void readSerialCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (inputTooLong) {
        Serial.println("Comando demasiado largo; descartado.");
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

static void Task_SafetyReset(void *parameter) {
  (void)parameter;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    state.resetActive = true;
    xSemaphoreGive(stateMutex);

    vTaskDelay(pdMS_TO_TICKS(RESET_MS));

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    state.resetActive = false;
    state.protectionLatched = false;
    xSemaphoreGive(stateMutex);
  }
}

static void Task_Simulation(void *parameter) {
  (void)parameter;
  const TickType_t period = pdMS_TO_TICKS(CONTROL_MS);
  TickType_t lastWake = xTaskGetTickCount();
  int64_t expectedUs = esp_timer_get_time() + CONTROL_MS * 1000LL;

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    const int64_t startUs = esp_timer_get_time();
    const int64_t difference = startUs - expectedUs;
    const uint32_t jitterUs = static_cast<uint32_t>(
        difference < 0 ? -difference : difference);
    expectedUs += CONTROL_MS * 1000LL;

    xSemaphoreTake(stateMutex, portMAX_DELAY);

    float referenceV = 0.0f;
    if (state.vin > 0.0f && !state.protectionLatched) {
      const float safeVin = state.vin < 1.5f ? 1.5f : state.vin;
      referenceV = (state.targetPower / safeVin) * R_SHUNT;
      if (!isfinite(referenceV) || referenceV > MAX_SIGNAL_V) {
        referenceV = MAX_SIGNAL_V;
      }
    }

    const float frequencyOut = referenceV * HZ_PER_VOLT;
    state.frequencyIn += (frequencyOut - state.frequencyIn) * 0.20f;
    if (state.protectionLatched) {
      state.frequencyIn = 0.0f;
    }

    const float shuntV = state.frequencyIn / HZ_PER_VOLT;
    const float current = shuntV / R_SHUNT;
    state.powerMosfet = state.vin * current;
    state.powerShunt = current * current * R_SHUNT;
    if (state.powerMosfet > state.targetPower * 1.05f) {
      state.protectionLatched = true;
    }

    state.referenceV = state.protectionLatched ? 0.0f : referenceV;
    state.frequencyOut = state.protectionLatched ? 0.0f : frequencyOut;

    const int64_t elapsedUs = esp_timer_get_time() - startUs;
    const uint32_t executionUs =
        elapsedUs > 0 ? static_cast<uint32_t>(elapsedUs) : 0;
    if (jitterUs > state.jitterMaxUs) {
      state.jitterMaxUs = jitterUs;
    }
    if (executionUs > state.executionMaxUs) {
      state.executionMaxUs = executionUs;
    }
    xSemaphoreGive(stateMutex);
  }
}

static void Task_ConsoleUI(void *parameter) {
  (void)parameter;
  const TickType_t period = pdMS_TO_TICKS(CONSOLE_MS);
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    readSerialCommands();

    State copy;
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    copy = state;
    xSemaphoreGive(stateMutex);

    const char *status = copy.resetActive ? "REARME" :
                         copy.protectionLatched ? "ALERTA" : "OK";
    Serial.printf(
        "SIM | Vin=%.2fV | Vref=%.3fV | Fout=%.0fHz | Fin=%.1fHz | "
        "P_MOSFET=%.2fW | P_SHUNT=%.3fW | Estado=%s | "
        "JitterMax=%luus | ExecMaxObs=%luus\n",
        copy.vin, copy.referenceV, copy.frequencyOut, copy.frequencyIn,
        copy.powerMosfet, copy.powerShunt, status,
        static_cast<unsigned long>(copy.jitterMaxUs),
        static_cast<unsigned long>(copy.executionMaxUs));
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nSimulacion RTS por Serial; no requiere conexiones.");
  Serial.println("Comandos: V=12, P=80, TRIP, R o RESET (Enter para enviar).");
  Serial.println("Se simulan las frecuencias y las potencias del MOSFET y del shunt.");

  stateMutex = xSemaphoreCreateMutex();
  if (stateMutex == nullptr) {
    Serial.println("ERROR: no se pudo crear el Mutex.");
    while (true) {
      delay(1000);
    }
  }

  if (xTaskCreatePinnedToCore(Task_SafetyReset, "SafetyReset", 3072, nullptr,
                              4, &resetTaskHandle, 1) != pdPASS ||
      xTaskCreatePinnedToCore(Task_Simulation, "Simulation", 4096, nullptr,
                              3, nullptr, 1) != pdPASS ||
      xTaskCreatePinnedToCore(Task_ConsoleUI, "ConsoleUI", 4096, nullptr,
                              1, nullptr, 1) != pdPASS) {
    Serial.println("ERROR: no se pudieron crear las tres tareas.");
    while (true) {
      delay(1000);
    }
  }
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
