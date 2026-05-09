/*
 * bot_firmware.ino — ESP32 Hardware Execution Node
 * ─────────────────────────────────────────────────
 * Receives real-time motor commands from the Raspberry Pi edge server
 * over Wi-Fi (UDP, WebSocket, or MQTT — choose below) and translates
 * them into LEDC PWM signals for the L298N motor driver.
 *
 * Board  : "ESP32 Dev Module" in Arduino IDE
 * Library: Arduino-ESP32 core (>= 2.0), ArduinoWebsockets (if WS mode),
 *          PubSubClient (if MQTT mode)
 *
 * ── Wiring (L298N ↔ ESP32) ───────────────────────────────────
 *  L298N ENA  → GPIO 25   (PWM left)
 *  L298N IN1  → GPIO 26   (left dir A)
 *  L298N IN2  → GPIO 27   (left dir B)
 *  L298N ENB  → GPIO 14   (PWM right)
 *  L298N IN3  → GPIO 12   (right dir A)
 *  L298N IN4  → GPIO 13   (right dir B)
 *  L298N GND  → ESP32 GND → battery GND
 *  L298N +12V → battery positive (via fuse)
 *  L298N +5V  → ESP32 VIN  (if L298N logic 5 V regulator present)
 *
 * ── Protocol selection ───────────────────────────────────────
 *  Uncomment exactly ONE of the three lines below:
 */

#define PROTOCOL_UDP
// #define PROTOCOL_WEBSOCKET
// #define PROTOCOL_MQTT

// ── Credentials ───────────────────────────────────────────────
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// Static IP for ESP32 (MUST match config.py ESP32_IP)
IPAddress STATIC_IP  (192, 168, 1, 200);
IPAddress GATEWAY    (192, 168, 1,   1);
IPAddress SUBNET     (255, 255, 255, 0);
IPAddress DNS_PRIMARY(8,   8,   8,   8);

// ── Timing ────────────────────────────────────────────────────
const uint32_t WATCHDOG_MS  = 500;   // stop motors if no cmd received
const uint32_t UDP_PORT     = 4210;
const uint32_t WS_PORT      = 4210;
const char*    MQTT_BROKER  = "192.168.1.1";  // your router/Pi IP
const uint16_t MQTT_PORT    = 1883;
const char*    MQTT_TOPIC   = "bot/cmd";

// ── L298N pin map ─────────────────────────────────────────────
const int PIN_ENA = 25;
const int PIN_IN1 = 26;
const int PIN_IN2 = 27;
const int PIN_ENB = 14;
const int PIN_IN3 = 12;
const int PIN_IN4 = 13;

// LEDC PWM channels
const int CH_LEFT  = 0;
const int CH_RIGHT = 1;
const int PWM_FREQ = 1000;  // Hz
const int PWM_BITS = 8;     // 0-255 resolution

// ── Includes ──────────────────────────────────────────────────
#include <WiFi.h>
#include <ArduinoJson.h>

#ifdef PROTOCOL_UDP
  #include <WiFiUdp.h>
  WiFiUDP udp;
#endif

#ifdef PROTOCOL_WEBSOCKET
  #include <ArduinoWebsockets.h>
  using namespace websockets;
  WebsocketsServer wsServer;
  WebsocketsClient wsClient;
  bool wsConnected = false;
#endif

#ifdef PROTOCOL_MQTT
  #include <PubSubClient.h>
  WiFiClient mqttWifi;
  PubSubClient mqttClient(mqttWifi);
#endif

// ── Runtime state ─────────────────────────────────────────────
volatile float  gLeftSpeed  = 0;
volatile float  gRightSpeed = 0;
volatile uint32_t gLastCmdMs = 0;

// ─────────────────────────────────────────────────────────────
// MOTOR DRIVER
// ─────────────────────────────────────────────────────────────

void motorSetup() {
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);

  ledcSetup(CH_LEFT,  PWM_FREQ, PWM_BITS);
  ledcSetup(CH_RIGHT, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_ENA, CH_LEFT);
  ledcAttachPin(PIN_ENB, CH_RIGHT);

  motorApply(0, 0);
}

void motorApply(float left, float right) {
  // Left motor direction
  if (left >= 0) {
    digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
  } else {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
  }
  // Right motor direction
  if (right >= 0) {
    digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
  } else {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
  }

  uint8_t lDuty = (uint8_t)constrain(abs(left)  * 2.55f, 0, 255);
  uint8_t rDuty = (uint8_t)constrain(abs(right) * 2.55f, 0, 255);
  ledcWrite(CH_LEFT,  lDuty);
  ledcWrite(CH_RIGHT, rDuty);
}

// ─────────────────────────────────────────────────────────────
// COMMAND PARSING
// ─────────────────────────────────────────────────────────────

/* UDP packet: 4 bytes [L_sign, L_mag, R_sign, R_mag]
   sign: 1=forward 0=reverse   mag: 0-255 = 0-100% * 2.55  */
void parseUDPPacket(uint8_t* buf, int len) {
  if (len == 4) {
    float l = buf[1] / 2.55f * (buf[0] ? 1 : -1);
    float r = buf[3] / 2.55f * (buf[2] ? 1 : -1);
    gLeftSpeed  = constrain(l, -100, 100);
    gRightSpeed = constrain(r, -100, 100);
    gLastCmdMs  = millis();
  }
}

/* JSON payload: {"l": 65.0, "r": -55.0} */
void parseJSON(const char* payload) {
  StaticJsonDocument<64> doc;
  if (deserializeJson(doc, payload) == DeserializationError::Ok) {
    gLeftSpeed  = constrain((float)doc["l"], -100.0f, 100.0f);
    gRightSpeed = constrain((float)doc["r"], -100.0f, 100.0f);
    gLastCmdMs  = millis();
  }
}

// ─────────────────────────────────────────────────────────────
// Wi-Fi SETUP
// ─────────────────────────────────────────────────────────────

void connectWifi() {
  WiFi.config(STATIC_IP, GATEWAY, SUBNET, DNS_PRIMARY);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400); Serial.print(".");
  }
  Serial.println();
  Serial.print("IP: "); Serial.println(WiFi.localIP());
}

// ─────────────────────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  motorSetup();
  connectWifi();

#ifdef PROTOCOL_UDP
  udp.begin(UDP_PORT);
  Serial.printf("UDP listening on :%u\n", UDP_PORT);
#endif

#ifdef PROTOCOL_WEBSOCKET
  wsServer.listen(WS_PORT);
  Serial.printf("WebSocket server on :%u\n", WS_PORT);
#endif

#ifdef PROTOCOL_MQTT
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback([](char* topic, byte* payload, unsigned int len) {
    char buf[128]; memcpy(buf, payload, min(len, (unsigned)127)); buf[len] = '\0';
    parseJSON(buf);
  });
#endif
}

// ─────────────────────────────────────────────────────────────
// LOOP
// ─────────────────────────────────────────────────────────────

void loop() {
  // ── Watchdog: stop if no command received recently ──────────
  if (millis() - gLastCmdMs > WATCHDOG_MS && gLastCmdMs != 0) {
    gLeftSpeed  = 0;
    gRightSpeed = 0;
  }

  // ── Apply motor speeds ─────────────────────────────────────
  motorApply(gLeftSpeed, gRightSpeed);

  // ── Protocol handlers ──────────────────────────────────────

#ifdef PROTOCOL_UDP
  int pktSize = udp.parsePacket();
  if (pktSize > 0) {
    uint8_t buf[32];
    int len = udp.read(buf, sizeof(buf));
    parseUDPPacket(buf, len);
  }
#endif

#ifdef PROTOCOL_WEBSOCKET
  // Accept new client if none connected
  if (wsServer.poll()) {
    wsClient    = wsServer.accept();
    wsConnected = true;
    Serial.println("WebSocket client connected");
  }
  if (wsConnected && wsClient.available()) {
    auto msg = wsClient.readBlocking();
    parseJSON(msg.data().c_str());
  }
#endif

#ifdef PROTOCOL_MQTT
  if (!mqttClient.connected()) {
    Serial.println("MQTT reconnecting…");
    mqttClient.connect("esp32-bot");
    mqttClient.subscribe(MQTT_TOPIC);
    delay(500);
  }
  mqttClient.loop();
#endif

  // Wi-Fi watchdog
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi lost — reconnecting…");
    WiFi.reconnect();
    delay(3000);
  }

  // Minimal delay — keep loop tight for responsiveness
  delay(5);
}
