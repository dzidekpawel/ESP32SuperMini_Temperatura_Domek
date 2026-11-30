#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <time.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#include "secrets.h"  // zawiera definicje WIFI_SSID, WIFI_PASSWORD, MQTT_SERVER, MQTT_PORT itp.

// ---------- Konfiguracja logowania ----------
static const bool SERIAL_LOG_ENABLED = false;  // true = logi w Serial Monitor, false = wyłączone

#define LOG_PRINT(...)     do { if (SERIAL_LOG_ENABLED) Serial.print(__VA_ARGS__); } while (0)
#define LOG_PRINTLN(...)   do { if (SERIAL_LOG_ENABLED) Serial.println(__VA_ARGS__); } while (0)
#define LOG_PRINTF(...)    do { if (SERIAL_LOG_ENABLED) Serial.printf(__VA_ARGS__); } while (0)

// ---------- Time / NTP ----------
static const char* NTP_SERVER = "pool.ntp.org";
static const char* TZ_INFO = "CET-1CEST,M3.5.0/2,M10.5.0/3"; // Czas środkowoeuropejski z DST (Warszawa)

// ---------- Display (ESP32-C3 Super Mini / XIAO I2C) ----------
static const int SDA_PIN = 6;
static const int SCL_PIN = 7;
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---------- DS18B20 ----------
static const int ONE_WIRE_PIN = 5;  // GPIO 5 (rezystor podciągający 4.7k do 3.3V)

OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
DeviceAddress singleSensorAddress;
bool sensorFound = false;

// ---------- Wentylator PWM ----------
static const int PIN_FAN = 4;           // GPIO sterujące wentylatorem
static const float FAN_TEMP_MIN = 27.0f;// Temperatura włączenia minimalnego PWM
static const float FAN_TEMP_MAX = 50.0f;// Temperatura dla 100% PWM
static const int   FAN_PWM_MIN  = 30;   // Minimalny PWM

static const int   PWM_CHANNEL = 0;     // Kanał PWM (0)
static const int   PWM_FREQ    = 1000;  // Częstotliwość PWM 1 kHz
static const int   PWM_RES     = 8;     // Rozdzielczość 8-bit (0 - 255)

// ---------- MQTT ----------
const char* MQTT_CLIENT_ID     = "ESP32C3_HeaterClient";
const char* TOPIC_STATE        = "home/heating/esp32_heater_fan_pwm/state";
const char* TOPIC_AVAILABILITY = "home/heating/esp32_heater_fan_pwm/availability";

WiFiClient espClient;
PubSubClient client(espClient);

// ---------- Stan i czasy ----------
static const unsigned long WIFI_CONNECT_TIMEOUT_MS = 20000;
static const unsigned long WIFI_RETRY_INTERVAL_MS = 10000;
static const unsigned long MQTT_RETRY_MS = 5000;
static const unsigned long PUBLISH_INTERVAL_MS = 5000;

unsigned long lastWifiAttempt = 0;
unsigned long lastMqttTry = 0;
unsigned long lastPublish = 0;

static const int LED_PIN = 8; // Wbudowana dioda LED (stan niski = włączona)
TaskHandle_t Task1;

// Globalne zmienne stanu
float currentTemp = NAN;
int currentFanPwm = 0;

// ---------- Funkcja obsługi WiFi ----------
bool setupWifi() {
  LOG_PRINTF("\nConnecting to %s\n", WIFI_SSID);

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("Connecting to:");
  display.println(WIFI_SSID);
  display.display();

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - start > WIFI_CONNECT_TIMEOUT_MS) {
      LOG_PRINTLN("\nWiFi connect timeout");
      display.println();
      display.println("WiFi timeout!");
      display.display();
      return false;
    }
    delay(500);
    LOG_PRINT(".");
    display.print(".");
    display.display();
  }

  LOG_PRINTLN("\nWiFi connected");
  LOG_PRINT("IP address: ");
  LOG_PRINTLN(WiFi.localIP());

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("WiFi connected");
  display.println("IP address:");
  display.println(WiFi.localIP());
  display.display();
  return true;
}

// ---------- Inicjalizacja czujnika DS18B20 (Zoptymalizowana z cache adresu) ----------
void setupSensors() {
  sensors.begin();

  display.clearDisplay();
  display.setCursor(0, 0);

  if (sensors.getDeviceCount() == 0) {
    LOG_PRINTLN("DS18B20 not found!");
    display.println("DS18B20 not found!");
    sensorFound = false;
  } else {
    if (sensors.getAddress(singleSensorAddress, 0)) {
      LOG_PRINTLN("DS18B20 found and address cached.");
      display.println("DS18B20 found.");
      sensorFound = true;
    } else {
      LOG_PRINTLN("DS18B20 found, but failed to get address!");
      sensorFound = false;
    }
  }
  display.display();

  sensors.setResolution(12);
  sensors.setWaitForConversion(false);
  if (sensorFound) {
    sensors.requestTemperaturesByAddress(singleSensorAddress);
  }
}

// ---------- Sterowanie wentylatorem PWM ----------
inline void updateFanControl(float temp) {
  if (isnan(temp) || temp < FAN_TEMP_MIN) {
    currentFanPwm = 0;
  } else if (temp >= FAN_TEMP_MAX) {
    currentFanPwm = 255; // 100% przy osiągnięciu FAN_TEMP_MAX
  } else {
    float span = FAN_TEMP_MAX - FAN_TEMP_MIN;
    float progress = (temp - FAN_TEMP_MIN) / span;
    currentFanPwm = FAN_PWM_MIN + (int)(progress * (255 - FAN_PWM_MIN));
  }

  ledcWrite(PWM_CHANNEL, currentFanPwm);
}

// ---------- Zadanie FreeRTOS (Ekran, NTP, Odczyt czujnika, PWM) ----------
void TaskCode(void* pvParameters) {
  LOG_PRINT("Task running on core ");
  LOG_PRINTLN(xPortGetCoreID());

  unsigned long count = 0;
  static uint8_t failedReadCount = 0; // Licznik kolejnych nieudanych odczytów (do 5)

  for (;;) {
    digitalWrite(LED_PIN, LOW);
    delay(500);
    digitalWrite(LED_PIN, HIGH);
    delay(500);

    // Zoptymalizowany odczyt przy użyciu zapisanego adresu
    float t = sensorFound ? sensors.getTempC(singleSensorAddress) : DEVICE_DISCONNECTED_C;
    bool isReadValid = (t != DEVICE_DISCONNECTED_C && t != 85.0f && !isnan(t));

    if (isReadValid) {
      currentTemp = t;
      failedReadCount = 0; // Resetujemy licznik po poprawnym odczycie
    } else {
      failedReadCount++;
      LOG_PRINTF("[OSTRZEŻENIE] Błąd odczytu temperatury nr %d/5\n", failedReadCount);

      // Uznajemy awarię dopiero po 5 nieudanych kolejnych próbach pod rząd
      if (failedReadCount >= 5) {
        currentTemp = NAN;
      }
    }

    // Zlecenie kolejnej konwersji temperatury w tle dla konkretnego adresu
    if (sensorFound) {
      sensors.requestTemperaturesByAddress(singleSensorAddress);
    }

    // Aktualizacja wyjścia PWM
    updateFanControl(currentTemp);

    // Obliczenie procentowego wypełnienia PWM
    int fanPercent = (currentFanPwm * 100) / 255;

    // Rysowanie na ekranie OLED
    display.clearDisplay();

    // 1. Górny pasek: Data i godzina z NTP
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);

    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 0)) {
      display.print(&timeinfo, "%b %d %Y %H:%M:%S");
    } else {
      display.print("Syncing time...");
    }

    // 2. Środek ekranu: Temperatura
    display.setCursor(0, 20);
    display.setTextSize(2);
    if (isnan(currentTemp)) {
      display.print("Temp: --.-");
    } else {
      char buf[8];
      snprintf(buf, sizeof(buf), "%.1f", currentTemp);
      display.print(buf);
      display.print(" C");
    }

    // 3. Dół ekranu: Wartość PWM w % oraz surowy stan 0-255
    display.setCursor(0, 48);
    display.setTextSize(1);
    display.printf("PWM: %3d%%  (%d/255)", fanPercent, currentFanPwm);

    // Logi w Serial Monitorze
    if (isnan(currentTemp)) {
      LOG_PRINTF("[#%lu] Temp: n/a (Awaria 5x) | PWM: %d%%\n", count, fanPercent);
    } else {
      LOG_PRINTF("[#%lu] Temp: %.2f C | PWM: %d%% (%d/255)\n", count, currentTemp, fanPercent, currentFanPwm);
    }

    display.display();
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

  int fanPercent = (currentFanPwm * 100) / 255;

  JsonDocument doc;
  if (!isnan(currentTemp)) {
    doc["temperature"] = round(currentTemp * 10.0f) / 10.0f;
  } else {
    doc["temperature"] = nullptr;
  }
  doc["temp_ok"] = !isnan(currentTemp);
  doc["fan_pwm"] = currentFanPwm;
  doc["fan_percent"] = fanPercent;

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

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    LOG_PRINTLN(F("SSD1306 allocation failed"));
    while (true) {
      delay(1000);
    }
  }

  display.display();
  delay(1000);

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  // Klasyczna konfiguracja PWM kompatybilna z każdą wersją frameworka
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_FAN, PWM_CHANNEL);
  ledcWrite(PWM_CHANNEL, 0);

  setupWifi();
  delay(1000);

  setupSensors();
  delay(1000);

  configTzTime(TZ_INFO, NTP_SERVER);
  client.setServer(MQTT_SERVER, MQTT_PORT);

  xTaskCreatePinnedToCore(
      TaskCode,
      "Task1",
      10000,
      NULL,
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