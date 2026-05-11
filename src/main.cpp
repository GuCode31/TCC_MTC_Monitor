#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "max6675.h"
#include <EmonLib.h>  // Biblioteca para SCT013

/////////////////////////////// OBJETOS ///////////////////////////////////

Adafruit_MPU6050 mpu;
EnergyMonitor emon1;
WiFiClient espClient;
PubSubClient client(espClient);

/////////////////////////////// DEFINIÇÕES ////////////////////////////////

// --- WiFi ---
const char* ssid = "PONGAR-GUSTAVO";
const char* password = "Gustavo@31";

// --- MQTT ---
const char* mqtt_server = "broker.hivemq.com";
const int mqtt_port = 1883;
const char* topic_temp = "mqtt/temp";
const char* topic_vib  = "mqtt/vibration";
const char* topic_corr = "mqtt/current";
const char* topic_pow  = "mqtt/power";


// --- MAX6675 (Termopar) --
int thermoDO  = 5;
int thermoCS  = 19;
int thermoCLK = 23;

MAX6675 thermocouple(thermoCLK, thermoCS, thermoDO);

// --- Sensor SCT013 ---
int sct_pin = 36;   // Pino analógico
int voltage = 127;  // Tensão fixa para cálculo de potência

// --- Filtro gravidade (MPU) ---
const int CALIB_SAMPLES = 500;
const float LPF_ALPHA = 0.99;
const unsigned long SAMPLE_DELAY_MS = 500; // intervalo de envio MQTT

// --- Variáveis globais ---
float grav_x = 0, grav_y = 0, grav_z = 0;
bool calibrated = false;
unsigned long lastPublish = 0;

/////////////////////////////// FUNÇÕES ///////////////////////////////////

void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Conectando em: ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  Serial.println("WiFi conectado!");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());
}

void reconnect_mqtt() {
  while (!client.connected()) {
    Serial.print("Conectando ao MQTT...");
    String clientId = "ESP32Client-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    if (client.connect(clientId.c_str())) {
      Serial.println("Conectado ao broker!");
    } else {
      Serial.print("Falhou, rc=");
      Serial.print(client.state());
      Serial.println(" Tentando novamente em 5s...");
      delay(5000);
    }
  }
}

void calibrar_gravidade() {
  Serial.print("Calibrando gravidade (mantenha o sensor parado)... ");
  float sx = 0, sy = 0, sz = 0;

  for (int i = 0; i < CALIB_SAMPLES; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sx += a.acceleration.x / 9.80665f;
    sy += a.acceleration.y / 9.80665f;
    sz += a.acceleration.z / 9.80665f;
    delay(10);
  }

  grav_x = sx / CALIB_SAMPLES;
  grav_y = sy / CALIB_SAMPLES;
  grav_z = sz / CALIB_SAMPLES;
  calibrated = true;
  Serial.println("OK!");
}

void ler_vibracao_e_enviar() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float ax_g = a.acceleration.x / 9.80665f;
  float ay_g = a.acceleration.y / 9.80665f;
  float az_g = a.acceleration.z / 9.80665f;

  // Filtro passa-baixa
  grav_x = LPF_ALPHA * grav_x + (1.0f - LPF_ALPHA) * ax_g;
  grav_y = LPF_ALPHA * grav_y + (1.0f - LPF_ALPHA) * ay_g;
  grav_z = LPF_ALPHA * grav_z + (1.0f - LPF_ALPHA) * az_g;

  // Remove gravidade
  float ax_dyn = ax_g - grav_x;
  float ay_dyn = ay_g - grav_y;
  float az_dyn = az_g - grav_z;

  float magnitude_dyn = sqrt(ax_dyn * ax_dyn + ay_dyn * ay_dyn + az_dyn * az_dyn);

  // --- MQTT ---
  if (client.connected()) {
    char msgVib[16];
    dtostrf(magnitude_dyn, 4, 3, msgVib);

    client.publish(topic_vib, msgVib);
  }

  // --- Serial ---
  Serial.print("Vib: ");
  Serial.print(magnitude_dyn, 4);
  Serial.print(" g |");
}

void ler_corrente_e_enviar() {

  double Irms = emon1.calcIrms(1480);
  double power = Irms * voltage;

  // MQTT
  if (client.connected()) {
    char msgCorr[16];
    char msgPow[16];
    dtostrf(Irms, 4, 2, msgCorr);
    dtostrf(power, 4, 2, msgPow);
    client.publish(topic_corr, msgCorr);
    client.publish(topic_pow, msgPow);
  }

  // Serial
  Serial.print("Corrente: ");
  Serial.print(Irms, 2);
  Serial.print(" A | Potência: ");
  Serial.print(power, 2);
  Serial.println(" W");
}

void ler_termopar_e_enviar() {

    float tempC = thermocouple.readCelsius();

    // --- MQTT ---
  if (client.connected()) 
  {
    char msgTemp[16];
    dtostrf(tempC, 4, 2, msgTemp);

    client.publish(topic_temp, msgTemp);
  }

  if (isnan(tempC)) 
  {
    Serial.println("[ERRO] Termopar: verifique conexão!");
  } 
  else 
  {
    Serial.print("Temp: ");
    Serial.print(tempC, 1);
    Serial.println(" °C ");
    Serial.println("");

  }
  // Implementação para leitura do termopar MAX6675
  // Exemplo: double tempC = thermocouple.readCelsius();
  // Enviar via MQTT e imprimir no Serial
}

/////////////////////////////// SETUP /////////////////////////////////////

void setup() {
  Serial.begin(115200);
  delay(100);

  // --- Inicializa MPU6050 ---
  if (!mpu.begin()) {
    Serial.println("Falha ao inicializar o MPU6050");
    while (1);
  }
  Serial.println("MPU6050 encontrado!");
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

  calibrar_gravidade();

  // --- Inicializa SCT013 ---
  emon1.current(sct_pin, 3.5); // fator de calibração

  // --- Conexão WiFi e MQTT ---
  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
}

/////////////////////////////// LOOP //////////////////////////////////////

void loop() {
  if (!client.connected()) reconnect_mqtt();
  client.loop();

  if (millis() - lastPublish >= SAMPLE_DELAY_MS) {
    ler_corrente_e_enviar();
    ler_vibracao_e_enviar();
    ler_termopar_e_enviar();
    lastPublish = millis();
  }
}