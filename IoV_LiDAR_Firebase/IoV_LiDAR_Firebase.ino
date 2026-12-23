/*
  IoV Safe Speed System + Firebase Realtime Database
  LiDAR : 5V->VIN, GND->GND, TX->GPIO16, RX->GPIO17
  OLED  : VCC->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22
  LED   : GPIO25 -> 220 ohm -> LED -> GND
  C1    : 470uF between LiDAR 5V and GND (stripe side - to GND)

  loop()    (core 1): sensor, LED, OLED
  taskCloud (core 0): WiFi and Firebase, so slow internet never blocks the sensor
*/
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <time.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ================= SETTINGS (fill in here) =================
const char* WIFI_SSID = "eiklil";      // must be 2.4GHz
const char* WIFI_PASS = "eiklil2003";

const char* FB_API_KEY  = "AIzaSyAJ5LXNrV7SRMyZ4H0WsMwfhTI9pblediY";         // Project settings > Web API key
const char* FB_DB_URL   = "https://iov-safe-speed-detection-fyp-default-rtdb.asia-southeast1.firebasedatabase.app/";  // no trailing /
const char* FB_EMAIL    = "eiklilnash@gmail.com";
const char* FB_PASSWORD = "eiklil2003";
const char* DEVICE_ID   = "lidar-01";        // must match the dashboard

const float SPEED_LIMIT = 10.0;                 // km/h, above this = alert
const float JUMP_LIMIT = 30.0;                   // km/h, a jump this big must happen twice in a row
const uint16_t MIN_STRENGTH = 100;
const uint16_t MAX_DISTANCE = 1200;             // cm, change to 800 for TF-Luna

const int PIN_LIDAR_RX = 16;
const int PIN_LIDAR_TX = 17;
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int PIN_LED = 25;

const unsigned long CALC_INTERVAL   = 200;       // ms
const unsigned long SIGNAL_TIMEOUT  = 1000;      // ms without a valid reading = no signal
const unsigned long LIVE_MOVING  = 1000;      // ms, send interval while moving
const unsigned long LIVE_IDLE   = 5000;      // ms, send interval while idle

// ================= DATA =================
struct Reading {
  uint16_t distance;
  uint16_t strength;
  float speed;
  bool signalOk;
  bool alert;
};

struct SpeedEvent {
  uint32_t id;
  float maxSpeed;
  uint16_t minDistance;
  uint32_t duration;       // ms
  uint32_t epoch;        // seconds, 0 = clock not synced yet
};

enum CloudStatus { NO_WIFI, LOGIN_FAILED, SEND_FAILED, CLOUD_OK };

Adafruit_SSD1306 display(128, 64, &Wire, -1);
HardwareSerial lidarSerial(2);

uint16_t distanceCm = 0;
uint16_t strength = 0;
float speedKmh = 0;
bool hasSignal = false;
unsigned long lastReadingAt = 0;

Reading shared = {0, 0, 0, false, false};     // copied from loop() to taskCloud
portMUX_TYPE sharedLock = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t eventQueue;
volatile CloudStatus cloudStatus = NO_WIFI;

WiFiClientSecure dbClient;
HTTPClient dbHttp;
String idToken;
unsigned long loginAt = 0;

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);
  setupLed();
  setupDisplay();
  setupLidar();
  setupCloud();
}

void loop() {
  readLidar();

  static unsigned long lastCalcAt = 0;
  if (millis() - lastCalcAt >= CALC_INTERVAL) {
    lastCalcAt = millis();
    calculateSpeed();
    trackEvent();
    shareReading();
    updateLed();
    updateDisplay();
  }
}

// ================= LED =================
void setupLed() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);           // LED self-test
  delay(500);
  digitalWrite(PIN_LED, LOW);
}

bool isTooFast() {
  return hasSignal && speedKmh > SPEED_LIMIT;
}

void updateLed() {
  digitalWrite(PIN_LED, isTooFast() ? HIGH : LOW);
}

// ================= LIDAR =================
void setupLidar() {
  lidarSerial.setRxBufferSize(1024);     // must be before begin()
  lidarSerial.begin(115200, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);
}

// Read all available bytes, keep the latest valid reading
void readLidar() {
  static uint8_t frame[9];
  static uint8_t n = 0;

  while (lidarSerial.available() > 0) {
    uint8_t b = lidarSerial.read();
    if (n < 2 && b != 0x59) {            // header 0x59 0x59 not found yet
      n = 0;
      continue;
    }
    frame[n++] = b;
    if (n == 9) {
      n = 0;
      processFrame(frame);
    }
  }
}

void processFrame(const uint8_t* f) {
  uint8_t sum = 0;
  for (int i = 0; i < 8; i++) sum += f[i];
  if (sum != f[8]) return;               // corrupted frame

  uint16_t d = f[2] | (f[3] << 8);
  strength   = f[4] | (f[5] << 8);
  if (d == 0 || d > MAX_DISTANCE || strength < MIN_STRENGTH || strength == 65535) return;

  distanceCm = d;
  lastReadingAt = millis();
}

// ================= SPEED =================
void calculateSpeed() {
  static uint16_t prevDistance = 0;
  static unsigned long prevTime = 0;
  static bool hasReference = false;
  static bool justJumped = false;

  hasSignal = lastReadingAt > 0 && millis() - lastReadingAt < SIGNAL_TIMEOUT;
  if (!hasSignal) {
    speedKmh = 0;
    hasReference = false;
    justJumped = false;
    return;
  }
  if (hasReference && lastReadingAt == prevTime) return;   // no new reading

  if (hasReference) {
    float meters = abs((int)distanceCm - (int)prevDistance) / 100.0;
    float seconds  = (lastReadingAt - prevTime) / 1000.0;
    float speed  = meters / seconds * 3.6;
    // A new object entering the beam looks like a single jump. Ignore the first one.
    if (speed - speedKmh > JUMP_LIMIT && !justJumped) {
      justJumped = true;
    } else {
      justJumped = false;
      speedKmh = 0.7 * speedKmh + 0.3 * speed;
    }
  }
  prevDistance = distanceCm;
  prevTime = lastReadingAt;
  hasReference = true;
}

// One over-limit incident = one record, not one record per reading
void trackEvent() {
  static bool active = false;
  static SpeedEvent p;
  static unsigned long startedAt = 0;

  if (isTooFast()) {
    if (!active) {
      active = true;
      startedAt = millis();
      p.id = esp_random();
      p.maxSpeed = 0;
      p.minDistance = distanceCm;
      time_t t = time(nullptr);
      p.epoch = t > 1700000000 ? (uint32_t)t : 0;
    }
    if (speedKmh > p.maxSpeed) p.maxSpeed = speedKmh;
    if (distanceCm < p.minDistance) p.minDistance = distanceCm;
  } else if (active && (!hasSignal || speedKmh < SPEED_LIMIT * 0.8)) {
    active = false;
    p.duration = millis() - startedAt;
    if (xQueueSend(eventQueue, &p, 0) != pdTRUE) Serial.println("Queue full, event lost");
  }
}

void shareReading() {
  Reading b = {distanceCm, strength, speedKmh, hasSignal, isTooFast()};
  portENTER_CRITICAL(&sharedLock);
  shared = b;
  portEXIT_CRITICAL(&sharedLock);
}

// ================= OLED =================
void setupDisplay() {
  Wire.begin(PIN_SDA, PIN_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED failed! Check wiring or address 0x3C/0x3D");
    while (true) delay(1000);
  }
  display.setTextColor(SSD1306_WHITE);
  showMessage("IoV LiDAR", "Starting...");
}

void showMessage(const String& a, const String& b) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 16);
  display.println(a);
  display.setCursor(0, 36);
  display.println(b);
  display.display();
}

void updateDisplay() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(isTooFast() ? "!! TOO FAST !!" : "IoV SAFE SPEED");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(0, 16);
  if (hasSignal) {
    display.print(distanceCm);
    display.print(" cm");
    display.setCursor(0, 36);
    display.print(speedKmh, 1);
    display.print(" km/h");
  } else {
    display.print("No");
    display.setCursor(0, 36);
    display.print("signal");
  }

  display.setTextSize(1);
  display.setCursor(0, 56);
  display.print(cloudText());
  display.display();
}

const char* cloudText() {
  switch (cloudStatus) {
    case CLOUD_OK:     return "Firebase OK";
    case LOGIN_FAILED:  return "Login failed";
    case SEND_FAILED: return "Send failed";
    default:           return "No WiFi";
  }
}

// ================= FIREBASE (core 0) =================
void setupCloud() {
  eventQueue = xQueueCreate(30, sizeof(SpeedEvent));
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  configTime(0, 0, "pool.ntp.org", "time.google.com");
  dbClient.setInsecure();                    // server certificate is not verified, see README
  dbHttp.setReuse(true);
  xTaskCreatePinnedToCore(taskCloud, "cloud", 12288, NULL, 1, NULL, 0);
}

void taskCloud(void*) {
  for (;;) {
    cloudStep();
    delay(50);
  }
}

void cloudStep() {
  static unsigned long lastWifiAt = 0;
  static unsigned long lastLiveAt = 0;
  static unsigned long retryAt = 0;           // time of the next attempt after a failure

  if (WiFi.status() != WL_CONNECTED) {
    cloudStatus = NO_WIFI;
    if (millis() - lastWifiAt > 20000) {
      lastWifiAt = millis();
      WiFi.reconnect();
    }
    return;
  }
  lastWifiAt = millis();
  if ((long)(millis() - retryAt) < 0) return;

  // Firebase tokens expire after 60 minutes, so log in again every 50 minutes
  if (idToken.length() == 0 || millis() - loginAt > 50UL * 60 * 1000) {
    if (!firebaseLogin()) {
      cloudStatus = LOGIN_FAILED;
      retryAt = millis() + 15000;
      return;
    }
  }

  bool ok = true;
  SpeedEvent p;
  if (xQueuePeek(eventQueue, &p, 0) == pdTRUE) {
    ok = sendEvent(p);
    if (ok) xQueueReceive(eventQueue, &p, 0);   // remove only after success
  }

  Reading b;
  portENTER_CRITICAL(&sharedLock);
  b = shared;
  portEXIT_CRITICAL(&sharedLock);
  unsigned long interval = b.speed > 1.0 ? LIVE_MOVING : LIVE_IDLE;
  if (ok && millis() - lastLiveAt >= interval) {
    lastLiveAt = millis();
    ok = sendLive(b);
    if (ok) cloudStatus = CLOUD_OK;
  }
  if (!ok) {
    cloudStatus = SEND_FAILED;
    retryAt = millis() + 3000;
  }
}

bool firebaseLogin() {
  dbClient.stop();                           // save memory, one TLS connection at a time
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setTimeout(8000);
  String url = String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=") + FB_API_KEY;
  if (!http.begin(client, url)) return false;
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(String("{\"email\":\"") + FB_EMAIL + "\",\"password\":\"" + FB_PASSWORD +
                      "\",\"returnSecureToken\":true}");
  String response = http.getString();
  http.end();
  if (code != 200) {
    Serial.printf("Firebase login failed (%d): %s\n", code, response.c_str());
    return false;
  }
  idToken = jsonString(response, "idToken");
  loginAt = millis();
  return idToken.length() > 0;
}

// Get a string value from simple JSON: "name": "value"
String jsonString(const String& json, const char* name) {
  int i = json.indexOf(String("\"") + name + "\"");
  if (i < 0) return "";
  i = json.indexOf(':', i);
  int a = json.indexOf('"', i);
  int b = json.indexOf('"', a + 1);
  if (i < 0 || a < 0 || b < 0) return "";
  return json.substring(a + 1, b);
}

bool firebasePut(const String& path, const String& json) {
  String url = String(FB_DB_URL) + path + ".json?print=silent&auth=" + idToken;
  dbHttp.setConnectTimeout(5000);
  dbHttp.setTimeout(5000);
  if (!dbHttp.begin(dbClient, url)) return false;
  dbHttp.addHeader("Content-Type", "application/json");
  int code = dbHttp.PUT(json);
  if (code != 200 && code != 204) {
    Serial.printf("Firebase failed (%d): %s\n", code, dbHttp.getString().c_str());
    if (code == 401) idToken = "";            // token or rules problem, try logging in again
  }
  dbHttp.end();
  return code == 200 || code == 204;
}

bool sendLive(const Reading& b) {
  char buf[220];
  snprintf(buf, sizeof(buf),
           "{\"distance_cm\":%u,\"speed_kmh\":%.1f,\"strength\":%u,\"signal\":%s,\"alert\":%s,"
           "\"limit_kmh\":%.1f,\"ts\":{\".sv\":\"timestamp\"}}",
           b.distance, b.speed, b.strength, b.signalOk ? "true" : "false",
           b.alert ? "true" : "false", SPEED_LIMIT);
  return firebasePut(String("/live/") + DEVICE_ID, buf);
}

bool sendEvent(const SpeedEvent& p) {
  char timestamp[32] = "{\".sv\":\"timestamp\"}";
  if (p.epoch > 0) snprintf(timestamp, sizeof(timestamp), "%lu000", (unsigned long)p.epoch);
  char id[12];
  snprintf(id, sizeof(id), "%08lx", (unsigned long)p.id);   // fixed id, so a retry never creates a duplicate
  char buf[220];
  snprintf(buf, sizeof(buf),
           "{\"max_speed_kmh\":%.1f,\"min_distance_cm\":%u,\"duration_ms\":%lu,\"limit_kmh\":%.1f,\"ts\":%s}",
           p.maxSpeed, p.minDistance, (unsigned long)p.duration, SPEED_LIMIT, timestamp);
  return firebasePut(String("/events/") + DEVICE_ID + "/" + id, buf);
}
