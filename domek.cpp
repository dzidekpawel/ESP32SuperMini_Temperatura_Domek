#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <time.h>
#include <math.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#include "secrets.h"  // WIFI_SSID, WIFI_PASSWORD, MQTT_SERVER, MQTT_PORT, MQTT_USER, MQTT_PASSWORD

// ---------- Konfiguracja logowania ----------
static const bool SERIAL_LOG_ENABLED = true;  // true = logowanie przez Serial, false = brak logowania  

#define LOG_PRINT(...)   do { if (SERIAL_LOG_ENABLED) Serial.print(__VA_ARGS__); } while (0)
#define LOG_PRINTLN(...) do { if (SERIAL_LOG_ENABLED) Serial.println(__VA_ARGS__); } while (0)
#define LOG_PRINTF(...)  do { if (SERIAL_LOG_ENABLED) Serial.printf(__VA_ARGS__); } while (0)

// ---------- Time / NTP ----------
static const char* NTP_SERVER = "pool.ntp.org";
static const char* TZ_INFO    = "CET-1CEST,M3.5.0/2,M10.5.0/3";

// ---------- DS18B20 ----------
static const int ONE_WIRE_PIN = 5;  // GPIO 5 + pull-up 4.7k do 3.3V

OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
DeviceAddress singleSensorAddress;
bool sensorFound = false;

// ---------- MQTT ----------
const char* MQTT_CLIENT_ID     = "ESP32C3_DomekTemperatura";
const char* TOPIC_STATE        = "home/heating/esp32_domek/state";
const char* TOPIC_AVAILABILITY = "home/heating/esp32_domek/availability";

WiFiClient espClient;
PubSubClient client(espClient);

// ---------- Stan i czasy ----------
static const unsigned long WIFI_CONNECT_TIMEOUT_MS = 20000;
static const unsigned long WIFI_RETRY_INTERVAL_MS  = 10000;
static const unsigned long MQTT_RETRY_MS           = 5000;
static const unsigned long PUBLISH_INTERVAL_MS     = 5000;

unsigned long lastWifiAttempt = 0;
unsigned long lastMqttTry     = 0;
unsigned long lastPublish     = 0;

static const int LED_PIN = 8;  // Wbudowana dioda LED (LOW = ON)
TaskHandle_t Task1 = nullptr;
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

// Globalny stan chroniony przez stateMux
float currentTemp = NAN;

// ---------- Obsługa WiFi ----------
bool setupWifi() {
  LOG_PRINTF("\nConnecting to %s\n", WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - start > WIFI_CONNECT_TIMEOUT_MS) {
      LOG_PRINTLN("\nWiFi connect timeout");
      return false;
    }
    delay(500);
    LOG_PRINT(".");
  }

  LOG_PRINTLN("\nWiFi connected");
  LOG_PRINT("IP address: ");
  LOG_PRINTLN(WiFi.localIP());
  return true;
}

// ---------- Inicjalizacja czujnika DS18B20 ----------
void setupSensors() {
  sensors.begin();

  if (sensors.getDeviceCount() == 0) {
    LOG_PRINTLN("DS18B20 not found!");
    sensorFound = false;
  } else if (sensors.getAddress(singleSensorAddress, 0)) {
    LOG_PRINTLN("DS18B20 found and address cached.");
    sensorFound = true;
  } else {
    LOG_PRINTLN("DS18B20 found, but failed to get address!");
    sensorFound = false;
  }

  sensors.setResolution(12);
  sensors.setWaitForConversion(false);
  if (sensorFound) {
    sensors.requestTemperaturesByAddress(singleSensorAddress);
  }
}

// ---------- Zadanie FreeRTOS (Odczyt czujnika DS18B20) ----------
void TaskCode(void* pvParameters) {
  (void)pvParameters;
  LOG_PRINT("Task running on core ");
  LOG_PRINTLN(xPortGetCoreID());

  unsigned long count = 0;
  static uint8_t failedReadCount = 0;

  for (;;) {
    digitalWrite(LED_PIN, LOW);
    delay(500);
    digitalWrite(LED_PIN, HIGH);
    delay(500);

    float t = sensorFound ? sensors.getTempC(singleSensorAddress) : DEVICE_DISCONNECTED_C;
    bool isReadValid = (!isnan(t) && t != DEVICE_DISCONNECTED_C && t > -55.0f && t < 125.0f);

    portENTER_CRITICAL(&stateMux);
    float tempSnapshot = currentTemp;
    if (isReadValid) {
      currentTemp = t;
      tempSnapshot = t;
      failedReadCount = 0;
    } else {
      failedReadCount++;
      if (failedReadCount >= 5) {
        currentTemp = NAN;
        tempSnapshot = NAN;
      }
    }
    portEXIT_CRITICAL(&stateMux);

    if (!isReadValid) {
      LOG_PRINTF("[OSTRZEZENIE] Blad odczytu temperatury nr %d/5 (raw=%.2f)\n", failedReadCount, t);
    }

    if (sensorFound) {
      sensors.requestTemperaturesByAddress(singleSensorAddress);
    }

    if (isnan(tempSnapshot)) {
      LOG_PRINTF("[#%lu] Temp: n/a (Awaria 5x)\n", count);
    } else {
      LOG_PRINTF("[#%lu] Temp: %.2f C\n", count, tempSnapshot);
    }

    count++;
  }
}

// ---------- Funkcje MQTT ----------
void maintainMqttConnection() {
  if (!client.connected()) {
    unsigned long now = millis();
    if (now - lastMqttTry >= MQTT_RETRY_MS) {
      lastMqttTry = now;
      LOG_PRINT("Laczenie z MQTT... ");
      if (client.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASSWORD,
                         TOPIC_AVAILABILITY, 0, true, "offline")) {
        LOG_PRINTLN("OK");
        client.publish(TOPIC_AVAILABILITY, "online", true);
      } else {
        LOG_PRINTF("blad, rc=%d\n", client.state());
      }
    }
  }
}

void publishState() {
  if (!client.connected()) return;

  portENTER_CRITICAL(&stateMux);
  float tempSnapshot = currentTemp;
  portEXIT_CRITICAL(&stateMux);

  JsonDocument doc;
  if (!isnan(tempSnapshot)) {
    doc["temperature"] = roundf(tempSnapshot * 10.0f) / 10.0f;
  } else {
    doc["temperature"] = nullptr;
  }
  doc["temp_ok"] = !isnan(tempSnapshot);

  char output[128];
  size_t len = serializeJson(doc, output, sizeof(output));
  if (len == 0 || len >= sizeof(output)) {
    LOG_PRINTLN("Bufor JSON za maly");
    return;
  }

  if (client.publish(TOPIC_STATE, output, true)) {
    LOG_PRINT("Opublikowano MQTT: ");
    LOG_PRINTLN(output);
  } else {
    LOG_PRINTLN("Blad publikacji MQTT");
  }
}

// ---------- Setup i Loop ----------
void setup() {
  if (SERIAL_LOG_ENABLED) {
    Serial.begin(115200);
    delay(1000);
  }

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  setupWifi();
  delay(1000);

  setupSensors();
  delay(1000);

  configTzTime(TZ_INFO, NTP_SERVER);
  client.setServer(MQTT_SERVER, MQTT_PORT);

  xTaskCreatePinnedToCore(
      TaskCode,
      "Task1",
      8192,
      nullptr,
      1,
      &Task1,
      0);
}

void loop() {
  unsigned long now = millis();

  if (WiFi.status() != WL_CONNECTED && now - lastWifiAttempt >= WIFI_RETRY_INTERVAL_MS) {
    lastWifiAttempt = now;
    LOG_PRINTLN("WiFi down, reconnecting...");
    WiFi.reconnect();
  }

  if (WiFi.status() == WL_CONNECTED) {
    maintainMqttConnection();
    if (client.connected()) {
      client.loop();
    }
  }

  if (now - lastPublish >= PUBLISH_INTERVAL_MS) {
    lastPublish = now;
    publishState();
  }

  delay(100);
}
