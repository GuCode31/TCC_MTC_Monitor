#include <Arduino.h>
#include "max6675.h"
#include "EmonLib.h"

// ─── MAX6675 (Termopar) ───────────────────────────────
int thermoDO  = 5;
int thermoCS  = 19;
int thermoCLK = 23;

MAX6675 thermocouple(thermoCLK, thermoCS, thermoDO);

// ─── SCT-013-030 (Corrente) ───────────────────────────
EnergyMonitor emon1;
const int SCT_PIN       = 36;   // GPIO36 (input-only)
const double CALIBRACAO = 30.0; // SCT-013-030: 30A / 1V
const double THRESHOLD  = 1.5;  // limiar de ruído do ADC

void setup() {
  Serial.begin(115200);

  Serial.println("Iniciando sensores...");
  delay(2000); // MAX6675 estabilizar

  // SCT-013-030
  emon1.current(SCT_PIN, CALIBRACAO);

  // Descarta leituras iniciais para estabilizar offset do ADC
  Serial.println("Calibrando offset do ADC...");
  for (int i = 0; i < 10; i++) {
    emon1.calcIrms(4096);
    delay(100);
  }

  Serial.println("Pronto!");
  Serial.println("─────────────────────────");
}

void loop() {
  // ── Leitura do Termopar ──
  float tempC = thermocouple.readCelsius();
  float tempF = thermocouple.readFahrenheit();

  if (isnan(tempC)) {
    Serial.println("[ERRO] Termopar: verifique conexão!");
  } else {
    Serial.print("Temp: ");
    Serial.print(tempC, 1);
    Serial.print(" °C  |  ");
    Serial.print(tempF, 1);
    Serial.println(" °F");
  }

  // ── Leitura do SCT-013-030 ──
  double Irms = emon1.calcIrms(8192);

  if (Irms < THRESHOLD) Irms = 0.0;

  Serial.print("Corrente: ");
  Serial.print(Irms, 2);
  Serial.println(" A");

  Serial.println("─────────────────────────");

  delay(1000);
}