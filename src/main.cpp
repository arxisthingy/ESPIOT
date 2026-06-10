#include <WiFi.h>
#include <HTTPClient.h>
#include <ESP32Servo.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <time.h>

#include "config.h"

#define PIN_MQ6        35
#define PIN_SERVO      18
#define PIN_BUZZER     19
#define PIN_RELAY      25
#define BUZZER_CHANNEL 1
#define SERVO_AMAN     0
#define SERVO_BAHAYA   90

Servo        myServo;
WiFiClient   espClient;
PubSubClient mqttClient(espClient);

bool   isFireDetectedByCam = false;
String fireTypeFromCam     = "no_fire";
float  confidenceFromCam   = 0.0f;
bool   sudahKirimFoto      = false;
String statusSistem        = "AMAN";

unsigned long waktuKirimTerakhir = 0;
unsigned long lastMqttAttempt    = 0;
unsigned long lastWifiAttempt    = 0;

void setupNTP();
String getIsoTimestamp();
unsigned long getIntervalForStatus(const String& status);
bool ensureWiFi();
bool ensureMqtt();
void applyActuators(const String& status);
void kirimDataMQTT(int nilaiGas, const String& status);
void kirimPerintahFoto();

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message;
  message.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) {
    message += static_cast<char>(payload[i]);
  }

  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, message)) {
    Serial.println("[MQTT-SUB] Parse gagal");
    return;
  }

  isFireDetectedByCam = doc["fire_detected"] | false;
  fireTypeFromCam     = doc["fire_type"] | "no_fire";
  confidenceFromCam   = doc["confidence"] | 0.0f;

  Serial.printf(
    "[CAM] Api=%s tipe=%s conf=%.2f\n",
    isFireDetectedByCam ? "YA" : "TIDAK",
    fireTypeFromCam.c_str(),
    confidenceFromCam
  );
}

bool ensureWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;

  const unsigned long now = millis();
  if (now - lastWifiAttempt < WIFI_RETRY_MS) return false;
  lastWifiAttempt = now;

  Serial.println("[WiFi] Reconnect...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  return false;
}

bool ensureMqtt() {
  if (!ensureWiFi()) return false;
  if (mqttClient.connected()) return true;

  const unsigned long now = millis();
  if (now - lastMqttAttempt < MQTT_RETRY_MS) return false;
  lastMqttAttempt = now;

  String clientId = "ESP32MAIN-" + String(random(0xffff), HEX);
  if (mqttClient.connect(clientId.c_str())) {
    mqttClient.subscribe(MQTT_TOPIC_SUB);
    Serial.println("[MQTT] Terhubung + subscribe /cam");
    return true;
  }

  Serial.printf("[MQTT] Gagal RC=%d\n", mqttClient.state());
  return false;
}

void setupNTP() {
  configTime(7 * 3600, 0, "pool.ntp.org", "time.google.com");
  struct tm timeinfo;
  for (int i = 0; i < 20; i++) {
    if (getLocalTime(&timeinfo)) {
      Serial.println("[NTP] Sync OK");
      return;
    }
    delay(300);
  }
  Serial.println("[NTP] Sync gagal — pakai fallback waktu");
}

String getIsoTimestamp() {
  struct tm timeinfo;
  if (getLocalTime(&timeinfo)) {
    char buf[25];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &timeinfo);
    return String(buf);
  }

  unsigned long s = millis() / 1000;
  char buf[25];
  snprintf(buf, sizeof(buf), "1970-01-01T%02lu:%02lu:%02lu",
           (s / 3600) % 24, (s / 60) % 60, s % 60);
  return String(buf);
}

unsigned long getIntervalForStatus(const String& status) {
  if (status == "BAHAYA") return INTERVAL_BAHAYA_MS;
  if (status == "WASPADA") return INTERVAL_WASPADA_MS;
  return INTERVAL_AMAN_MS;
}

void applyActuators(const String& status) {
  if (status == "BAHAYA") {
    ledcWriteTone(BUZZER_CHANNEL, 1000);
    myServo.write(SERVO_BAHAYA);
    digitalWrite(PIN_RELAY, HIGH);
    Serial.println("[ACT] BAHAYA");
    return;
  }

  if (status == "WASPADA") {
    ledcWriteTone(BUZZER_CHANNEL, 1000);
    myServo.write(SERVO_BAHAYA);
    digitalWrite(PIN_RELAY, LOW);
    Serial.println("[ACT] WASPADA");
    return;
  }

  ledcWriteTone(BUZZER_CHANNEL, 0);
  myServo.write(SERVO_AMAN);
  digitalWrite(PIN_RELAY, LOW);
  Serial.println("[ACT] AMAN");
}

String computeStatus(int nilaiGas) {
  if (isFireDetectedByCam) return "BAHAYA";
  if (nilaiGas >= GAS_BAHAYA_THRESHOLD) return "BAHAYA";
  if (nilaiGas >= GAS_WASPADA_THRESHOLD) return "WASPADA";
  return "AMAN";
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32 Utama — BOMBE ===");

  // Buzzer passive — LEDC channel 1
  ledcSetup(BUZZER_CHANNEL, 1000, 8);
  ledcAttachPin(PIN_BUZZER, BUZZER_CHANNEL);
  ledcWriteTone(BUZZER_CHANNEL, 0);

  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW);

  // Servo — paksa timer 3 supaya tidak bentrok dengan LEDC buzzer
  ESP32PWM::allocateTimer(3);
  myServo.setPeriodHertz(50);
  myServo.attach(PIN_SERVO, 500, 2400);
  myServo.write(SERVO_AMAN);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_MQ6, INPUT);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[WiFi] Connecting %s", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.printf("\n[WiFi] IP: %s\n", WiFi.localIP().toString().c_str());

  setupNTP();

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);

  if (MDNS.begin("bombe-main")) {
    Serial.println("[mDNS] bombe-main.local aktif");
  }
}

void loop() {
  if (ensureMqtt()) {
    mqttClient.loop();
  }

  const int nilaiGas = analogRead(PIN_MQ6);
  statusSistem = computeStatus(nilaiGas);

  Serial.printf("[DEBUG] gas=%d | cam=%s | status=%s\n",
                nilaiGas,
                isFireDetectedByCam ? "TRUE" : "FALSE",
                statusSistem.c_str());

  applyActuators(statusSistem);

  if (statusSistem == "BAHAYA" && isFireDetectedByCam && !sudahKirimFoto) {
    kirimPerintahFoto();
    sudahKirimFoto = true;
  }
  if (statusSistem != "BAHAYA" || !isFireDetectedByCam) {
    sudahKirimFoto = false;
  }

  const unsigned long now = millis();
  if (now - waktuKirimTerakhir >= getIntervalForStatus(statusSistem)) {
    waktuKirimTerakhir = now;
    kirimDataMQTT(nilaiGas, statusSistem);
  }

  Serial.printf("[LOOP] gas=%d status=%s cam=%s\n",
                nilaiGas, statusSistem.c_str(),
                isFireDetectedByCam ? "API" : "ok");
  delay(1000);
}

void kirimDataMQTT(int nilaiGas, const String& status) {
  if (!mqttClient.connected()) return;

  const bool fireFromGas = (status == "BAHAYA" && !isFireDetectedByCam);

  StaticJsonDocument<384> doc;
  doc["gas_value"]     = nilaiGas;
  doc["fire_detected"] = isFireDetectedByCam || fireFromGas;
  doc["fire_type"]     = isFireDetectedByCam ? fireTypeFromCam
                        : (fireFromGas ? "smoke" : "no_fire");
  doc["confidence"]    = isFireDetectedByCam ? confidenceFromCam
                        : (fireFromGas ? 0.7f : 0.0f);
  doc["status"]        = status;
  doc["buzzer"]        = (status != "AMAN");
  doc["relay"]         = (status == "BAHAYA");
  doc["updated_at"]    = getIsoTimestamp();

  char buffer[384];
  serializeJson(doc, buffer);

  if (mqttClient.publish(MQTT_TOPIC_PUB, buffer)) {
    Serial.printf("[MQTT-PUB] %s\n", buffer);
  } else {
    Serial.println("[MQTT-PUB] Gagal");
  }
}

bool tryAmbilFoto(const char* url) {
  HTTPClient http;
  Serial.printf("[HTTP-CAM] GET %s\n", url);
  http.begin(url);
  http.setTimeout(10000);
  const int code = http.GET();
  http.end();
  return code > 0;
}

void kirimPerintahFoto() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (tryAmbilFoto("http://bombe-cam.local/ambil_foto")) return;

  char fallback[64];
  snprintf(fallback, sizeof(fallback), "http://%s/ambil_foto", ESPCAM_IP);
  if (tryAmbilFoto(fallback)) return;

  Serial.println("[HTTP-CAM] Gagal — cek IP/mDNS ESP32-CAM");
}