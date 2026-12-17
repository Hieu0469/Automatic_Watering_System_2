// ===== NODE TƯỚI CÂY (1 board ESP32): đọc DHT22 + độ ẩm đất -> quyết định tưới -> điều khiển bơm
//       -> gửi dữ liệu lên dashboard qua MQTT =====
// Build/nạp:  pio run -t upload
#include <Arduino.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <DHT.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Chua co include/secrets.h: copy include/secrets.example.h thanh include/secrets.h roi dien WiFi/MQTT"
#endif

// ===== CẤU HÌNH CHÂN =====
#define DHT_PIN        4      // Chân DATA của DHT22 (cần trở kéo lên 10k nếu module không có sẵn)
#define DHT_TYPE       DHT22
#define SOIL_PIN       34     // Chân AO của cảm biến độ ẩm đất (bắt buộc ADC1: GPIO32-39, ADC2 xung đột WiFi)
#define PUMP_PIN       26     // Điều khiển máy bơm (trước đây là GPIO4 trên board nhận, nay GPIO4 dùng cho DHT22)
#define BUTTON_PIN     27     // Nút bấm giữ để bơm: 1 chân nút vào GPIO27, chân kia vào GND (dùng trở kéo lên bên trong)
#define LED_PIN        2      // LED onboard: sáng khi đã kết nối MQTT

// ===== ĐO CẢM BIẾN =====
#define NODE_ID            1
#define DEFAULT_SAMPLE_S   10     // Chu kỳ đo + quyết định tưới mặc định (giây), đổi được từ dashboard
#define SAMPLE_MIN_S       2      // DHT22 cần tối thiểu 2 giây giữa 2 lần đọc
#define SAMPLE_MAX_S       3600   // Tối đa 1 giờ
#define DHT_WARMUP_MS      2000   // Vừa cấp điện DHT22 cần ~2s để ổn định

// Hiệu chuẩn cảm biến đất. Đo thực tế rồi chỉnh lại: cắm cảm biến ngoài không khí -> SOIL_DRY_VALUE,
// nhúng vào nước -> SOIL_WET_VALUE.
#define SOIL_DRY_VALUE 3500
#define SOIL_WET_VALUE 1300
#define SOIL_SAMPLES   10         // Số mẫu lấy trung bình

// ADC nằm ngoài khoảng này -> coi như cảm biến đất chưa kết nối / đứt dây / chập.
// Phải rộng hơn khoảng SOIL_WET_VALUE..SOIL_DRY_VALUE để không báo nhầm.
#define SOIL_RAW_MIN   300
#define SOIL_RAW_MAX   4000

struct SensorData {
  uint32_t seq;           // Số thứ tự lần đo (về 0 khi khởi động lại)
  float    temperature;   // °C
  float    humidity;      // %RH
  uint16_t soilRaw;       // Giá trị ADC thô (0-4095)
  uint8_t  soilPercent;   // % độ ẩm đất (0-100)
  bool     dhtOk;         // false = đọc DHT22 lỗi
  bool     soilOk;        // false = ADC cảm biến đất ngoài khoảng hợp lệ
};

DHT dht(DHT_PIN, DHT_TYPE);
unsigned long lastMeasureMs = 0;
uint32_t sampleS = DEFAULT_SAMPLE_S;   // Chu kỳ đo đang chạy (giây), lưu trong NVS khoá "sampleS"
uint32_t measureCount  = 0;   // Tổng số lần đo
uint32_t dhtErrorCount = 0;   // Số lần đọc DHT22 lỗi

// ===== ĐIỀU KHIỂN MÁY BƠM (PWM) =====
#define PUMP_PWM_FREQ   1000   // Hz
#define PUMP_PWM_BITS   8      // Độ phân giải 8 bit: duty 0-256
#define PUMP_DUTY_MAX   (1 << PUMP_PWM_BITS)   // 256 = 100% (bật liên tục)
#define PUMP_DUTY       PUMP_DUTY_MAX          // Công suất bơm: 0..PUMP_DUTY_MAX (vd 128 = 50%)

// ===== CẤU HÌNH TƯỚI MẶC ĐỊNH =====
// Chỉ dùng khi chưa có cấu hình lưu trong flash, hoặc khi dashboard gửi lệnh "khôi phục mặc định".
// Cấu hình đang chạy (biến cfg bên dưới) chỉnh được từ dashboard qua MQTT và được lưu vào NVS.
#define DEFAULT_WATER_LITTLE_MS 2000   // Tưới ít
#define DEFAULT_WATER_MUCH_MS   4000   // Tưới nhiều

// Ngưỡng phân mức Thấp / Vừa / Cao: giá trị < LOW -> Thấp, > HIGH -> Cao, còn lại -> Vừa
#define DEFAULT_SOIL_LOW   40.0f   // % độ ẩm đất
#define DEFAULT_SOIL_HIGH  70.0f
#define DEFAULT_TEMP_LOW   25.0f   // °C
#define DEFAULT_TEMP_HIGH  32.0f
#define DEFAULT_HUM_LOW    80.0f   // %RH
#define DEFAULT_HUM_HIGH   90.0f

// Giới hạn hợp lệ khi nhận cấu hình mới (chống gửi nhầm giá trị vô lý)
#define WATER_MIN_MS   500
#define WATER_MAX_MS   120000      // Tối đa 2 phút mỗi lần tưới

enum Level  { LV_LOW = 0, LV_MID = 1, LV_HIGH = 2 };
// WATER_MANUAL: giữ nút bấm, WATER_REMOTE: bật từ dashboard. Hai giá trị này không được có trong bảng luật
enum Action { NO_WATER = 0, WATER_LITTLE = 1, WATER_MUCH = 2, WATER_MANUAL = 3, WATER_REMOTE = 4 };

const char *LEVEL_NAME[]  = { "Thap", "Vua", "Cao" };
const char *ACTION_NAME[] = { "Khong tuoi", "Tuoi it", "Tuoi nhieu", "Thu cong (giu nut)", "Tu dashboard" };

// Bảng quyết định mặc định: DEFAULT_RULES[độ ẩm đất][nhiệt độ][độ ẩm KK]
// Chỉ số theo thứ tự Level: 0 = Thấp, 1 = Vừa, 2 = Cao
#define N NO_WATER
#define L WATER_LITTLE
#define M WATER_MUCH
const uint8_t DEFAULT_RULES[3][3][3] = {
  // Độ ẩm đất THẤP          KK thấp, KK vừa, KK cao
  { /* Nhiệt độ thấp */      { M,       M,      L },
    /* Nhiệt độ vừa  */      { M,       L,      N },
    /* Nhiệt độ cao  */      { L,       N,      N } },
  // Độ ẩm đất VỪA
  { /* Nhiệt độ thấp */      { L,       L,      N },
    /* Nhiệt độ vừa  */      { L,       N,      N },
    /* Nhiệt độ cao  */      { L,       N,      N } },
  // Độ ẩm đất CAO: không bao giờ tưới
  { { N, N, N }, { N, N, N }, { N, N, N } },
};
#undef N
#undef L
#undef M

// Cấu hình tưới đang chạy: ngưỡng + thời gian tưới + bảng luật (tuỳ giống cây)
struct IrrigationConfig {
  char     plant[96];       // Tên giống cây / bộ luật (UTF-8), chỉ để hiển thị
  float    soilLow, soilHigh;
  float    tempLow, tempHigh;
  float    humLow, humHigh;
  uint32_t waterLittleMs, waterMuchMs;
  uint8_t  rules[3][3][3];  // [đất][nhiệt độ][độ ẩm KK] -> Action
  uint32_t rev;             // Tăng 1 mỗi lần đổi cấu hình
};

#define CFG_NVS_NAMESPACE "irrigation"
#define CFG_NVS_VERSION   1   // Tăng khi đổi cấu trúc IrrigationConfig để bỏ dữ liệu cũ

IrrigationConfig cfg;
Preferences prefs;

// Chép chuỗi UTF-8, cắt bớt nếu quá dài nhưng không cắt đôi một ký tự có dấu
void copyUtf8(char *dst, const char *src, size_t size) {
  strlcpy(dst, src, size);
  size_t n = strlen(dst);
  if (n < strlen(src)) {
    while (n > 0 && ((uint8_t)dst[n] & 0xC0) == 0x80) n--;   // Lùi về đầu ký tự bị cắt
    dst[n] = '\0';
  }
}

IrrigationConfig defaultConfig() {
  IrrigationConfig c = {};
  strlcpy(c.plant, "Mac dinh", sizeof(c.plant));
  c.soilLow = DEFAULT_SOIL_LOW;  c.soilHigh = DEFAULT_SOIL_HIGH;
  c.tempLow = DEFAULT_TEMP_LOW;  c.tempHigh = DEFAULT_TEMP_HIGH;
  c.humLow  = DEFAULT_HUM_LOW;   c.humHigh  = DEFAULT_HUM_HIGH;
  c.waterLittleMs = DEFAULT_WATER_LITTLE_MS;
  c.waterMuchMs   = DEFAULT_WATER_MUCH_MS;
  memcpy(c.rules, DEFAULT_RULES, sizeof(c.rules));
  return c;
}

void loadConfig() {
  prefs.begin(CFG_NVS_NAMESPACE, true);
  bool ok = prefs.getUChar("ver", 0) == CFG_NVS_VERSION &&
            prefs.getBytesLength("cfg") == sizeof(IrrigationConfig) &&
            prefs.getBytes("cfg", &cfg, sizeof(cfg)) == sizeof(cfg);
  uint32_t s = prefs.getULong("sampleS", DEFAULT_SAMPLE_S);
  prefs.end();
  if (!ok) cfg = defaultConfig();
  sampleS = (s >= SAMPLE_MIN_S && s <= SAMPLE_MAX_S) ? s : DEFAULT_SAMPLE_S;
  cfg.plant[sizeof(cfg.plant) - 1] = '\0';
  Serial.printf("Cau hinh tuoi: %s (rev %lu)%s\n", cfg.plant, (unsigned long)cfg.rev,
                ok ? "" : " - dung mac dinh");
}

void saveConfig() {
  prefs.begin(CFG_NVS_NAMESPACE, false);
  prefs.putUChar("ver", CFG_NVS_VERSION);
  prefs.putBytes("cfg", &cfg, sizeof(cfg));
  prefs.putULong("sampleS", sampleS);
  prefs.end();
}

void printConfig() {
  Serial.printf("  Dat %.0f-%.0f %% | Nhiet %.1f-%.1f *C | KK %.0f-%.0f %% | Tuoi it %.1fs, nhieu %.1fs | Do moi %lus\n",
                cfg.soilLow, cfg.soilHigh, cfg.tempLow, cfg.tempHigh, cfg.humLow, cfg.humHigh,
                cfg.waterLittleMs / 1000.0f, cfg.waterMuchMs / 1000.0f, (unsigned long)sampleS);
}

// Đọc cấu hình mới từ JSON (chỉ các trường có mặt mới bị thay). Hợp lệ thì áp dụng + lưu NVS.
// Trả về false và ghi lý do vào err nếu không hợp lệ; khi đó cấu hình cũ giữ nguyên.
bool applyConfigJson(JsonDocument &doc, String &err) {
  bool reset = doc["reset"] | false;
  IrrigationConfig n = reset ? defaultConfig() : cfg;
  uint32_t newSampleS = reset ? DEFAULT_SAMPLE_S : sampleS;

  if (doc["plant"].is<const char *>()) copyUtf8(n.plant, doc["plant"].as<const char *>(), sizeof(n.plant));
  if (doc["soilLow"].is<float>())  n.soilLow  = doc["soilLow"];
  if (doc["soilHigh"].is<float>()) n.soilHigh = doc["soilHigh"];
  if (doc["tempLow"].is<float>())  n.tempLow  = doc["tempLow"];
  if (doc["tempHigh"].is<float>()) n.tempHigh = doc["tempHigh"];
  if (doc["humLow"].is<float>())   n.humLow   = doc["humLow"];
  if (doc["humHigh"].is<float>())  n.humHigh  = doc["humHigh"];
  if (doc["waterLittleMs"].is<uint32_t>()) n.waterLittleMs = doc["waterLittleMs"];
  if (doc["waterMuchMs"].is<uint32_t>())   n.waterMuchMs   = doc["waterMuchMs"];
  if (!doc["sleepS"].isNull()) {
    if (!doc["sleepS"].is<uint32_t>()) { err = "Chu ky do phai la so nguyen giay"; return false; }
    newSampleS = doc["sleepS"];
  }

  // rules: mảng phẳng 27 phần tử, thứ tự [đất][nhiệt độ][KK], giá trị 0/1/2
  JsonArray rules = doc["rules"].as<JsonArray>();
  if (!rules.isNull()) {
    if (rules.size() != 27) { err = "rules phai co 27 phan tu"; return false; }
    uint8_t *flat = &n.rules[0][0][0];
    for (size_t i = 0; i < 27; i++) {
      if (!rules[i].is<int>()) { err = "rules chi gom so 0/1/2"; return false; }
      int v = rules[i];
      if (v < NO_WATER || v > WATER_MUCH) { err = "rules chi gom so 0/1/2"; return false; }
      flat[i] = v;
    }
  }

  if (!(n.soilLow >= 0 && n.soilLow < n.soilHigh && n.soilHigh <= 100)) { err = "Nguong dat: 0 <= Thap < Cao <= 100"; return false; }
  if (!(n.tempLow >= -20 && n.tempLow < n.tempHigh && n.tempHigh <= 60)) { err = "Nguong nhiet do: -20 <= Thap < Cao <= 60"; return false; }
  if (!(n.humLow >= 0 && n.humLow < n.humHigh && n.humHigh <= 100)) { err = "Nguong do am KK: 0 <= Thap < Cao <= 100"; return false; }
  if (n.waterLittleMs < WATER_MIN_MS || n.waterLittleMs > WATER_MAX_MS ||
      n.waterMuchMs < WATER_MIN_MS || n.waterMuchMs > WATER_MAX_MS) {
    err = "Thoi gian tuoi phai tu 0.5 den 120 giay"; return false;
  }
  if (newSampleS < SAMPLE_MIN_S || newSampleS > SAMPLE_MAX_S) {
    err = "Chu ky do phai tu 2 den 3600 giay"; return false;
  }

  n.rev = cfg.rev + 1;
  cfg = n;
  sampleS = newSampleS;
  saveConfig();
  return true;
}

#define PUMP_LOG_INTERVAL_MS 5000   // Chu kỳ in thời gian còn lại khi đang tưới

bool pumpRunning = false;
unsigned long pumpStartMs = 0;
unsigned long pumpDurationMs = 0;
unsigned long pumpLastLogMs = 0;
Action pumpAction = NO_WATER;

// ===== NÚT BẤM TAY =====
#define BUTTON_DEBOUNCE_MS 30
#define REMOTE_MAX_MS      120000   // Thời gian bơm tối đa cho mỗi lệnh từ dashboard
#define MANUAL_MAX_MS      120000   // Giữ nút quá lâu / nút bị kẹt: tự ngắt bơm, phải nhả ra rồi bấm lại

bool buttonRaw    = false;          // Trạng thái đọc gần nhất (true = đang bấm)
bool buttonStable = false;          // Trạng thái sau khi chống dội
unsigned long buttonChangeMs = 0;

void pumpStart(Action act, unsigned long durationMs);
void pumpStop();
void publishPump();

// ===== WIFI + MQTT =====
// Topic (P = MQTT_TOPIC_PREFIX), "retain" để dashboard mở ra là thấy giá trị cuối ngay:
//   P/gateway/status        "online" / "offline" (LWT)               retain
//   P/gateway/config        cấu hình tưới đang chạy (JSON)           retain
//   P/gateway/config/set    <- dashboard gửi cấu hình mới (thiết bị subscribe), gồm cả sleepS = chu kỳ đo (giây)
//   P/gateway/config/ack    phản hồi: áp dụng được hay bị từ chối
//   P/gateway/stats         uptime, RSSI WiFi, số lần đo (JSON)      30 giây/lần
//   P/node/<id>/data        số đo + quyết định tưới (JSON)           retain
//   P/pump/set              <- dashboard bật/tắt bơm: {"id","on":true,"durationMs"} hoặc {"id","on":false}
//                           KHÔNG được gửi retain, nếu không bơm sẽ chạy lại mỗi lần board kết nối
//   P/pump/ack              phản hồi: {"id","ok","error"}
//   P/pump                  trạng thái máy bơm (JSON)                retain
// Giữ tên topic "gateway/..." và "node/<id>/..." như bản 2 board để tương thích với dashboard.
#define WIFI_CONNECT_TIMEOUT_MS 15000
#define MQTT_RETRY_MS           5000
#define STATS_INTERVAL_MS       30000

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);
unsigned long lastMqttAttemptMs = 0;
unsigned long lastStatsMs = 0;
bool wifiWasConnected = false;

String topic(const String &suffix) { return String(MQTT_TOPIC_PREFIX) + "/" + suffix; }

bool mqttPublish(const String &t, const char *payload, bool retain = false) {
  if (!mqtt.connected()) return false;
  return mqtt.publish(t.c_str(), payload, retain);
}

void publishConfig() {
  // In số thực với 1 chữ số thập phân (float 32.3 đổi sang double sẽ thành 32.29999924)
  auto r1 = [](float v) { return serialized(String(v, 1)); };
  JsonDocument doc;
  doc["plant"] = cfg.plant;
  doc["rev"] = cfg.rev;
  doc["soilLow"] = r1(cfg.soilLow);   doc["soilHigh"] = r1(cfg.soilHigh);
  doc["tempLow"] = r1(cfg.tempLow);   doc["tempHigh"] = r1(cfg.tempHigh);
  doc["humLow"]  = r1(cfg.humLow);    doc["humHigh"]  = r1(cfg.humHigh);
  doc["waterLittleMs"] = cfg.waterLittleMs;
  doc["waterMuchMs"]   = cfg.waterMuchMs;
  doc["sleepS"] = sampleS;               // Chu kỳ đo, dashboard dùng để phát hiện mất tín hiệu
  JsonArray rules = doc["rules"].to<JsonArray>();
  const uint8_t *flat = &cfg.rules[0][0][0];
  for (int i = 0; i < 27; i++) rules.add(flat[i]);
  char buf[640];
  serializeJson(doc, buf, sizeof(buf));
  mqttPublish(topic("gateway/config"), buf, true);
}

// Dashboard gửi cấu hình mới vào P/gateway/config/set (JSON, có "id" để khớp phản hồi).
// Thiết bị trả lời ở P/gateway/config/ack: {"id":..., "ok":true/false, "error":..., "rev":...}
void onConfigSet(const byte *payload, unsigned int len) {
  JsonDocument doc;
  // Ép kiểu const char* để ArduinoJson SAO CHÉP dữ liệu: payload nằm trong bộ đệm của
  // PubSubClient và sẽ bị ghi đè khi publish phản hồi bên dưới.
  DeserializationError de = deserializeJson(doc, (const char *)payload, len);
  String id = de ? "" : String(doc["id"] | "");
  String err;
  bool ok = !de && applyConfigJson(doc, err);
  if (de) err = "JSON khong hop le";

  if (ok) {
    Serial.printf("[MQTT] Da cap nhat cau hinh tuoi: %s (rev %lu)\n", cfg.plant, (unsigned long)cfg.rev);
    printConfig();
  } else {
    Serial.printf("[MQTT] Tu choi cau hinh moi: %s\n", err.c_str());
  }

  JsonDocument ack;
  ack["id"] = id;
  ack["ok"] = ok;
  if (!ok) ack["error"] = err;
  ack["rev"] = cfg.rev;
  char buf[200];
  serializeJson(ack, buf, sizeof(buf));
  mqttPublish(topic("gateway/config/ack"), buf);
  if (ok) publishConfig();
}

// Lệnh bật/tắt bơm từ dashboard. Luôn có giới hạn thời gian nên mất mạng giữa chừng bơm vẫn tự tắt.
void onPumpSet(const byte *payload, unsigned int len) {
  JsonDocument doc;
  DeserializationError de = deserializeJson(doc, (const char *)payload, len);
  String id = de ? "" : String(doc["id"] | "");
  const char *err = nullptr;

  if (de || !doc["on"].is<bool>()) {
    err = "Lenh khong hop le";
  } else if (doc["on"].as<bool>()) {
    uint32_t ms = doc["durationMs"] | 0U;
    if (ms < WATER_MIN_MS || ms > REMOTE_MAX_MS) {
      err = "Thoi gian bom phai tu 0.5 den 120 giay";
    } else if (buttonStable) {
      err = "Nut bam tren thiet bi dang duoc giu";
    } else {
      if (pumpRunning) pumpStop();   // Thay lượt tưới đang chạy
      pumpStart(WATER_REMOTE, ms);
    }
  } else if (pumpRunning) {
    pumpStop();                      // Tắt được mọi lượt bơm, kể cả tưới tự động
  } else {
    publishPump();                   // Bơm đã tắt sẵn: gửi lại trạng thái cho dashboard
  }
  if (err) Serial.printf("[MQTT] Tu choi lenh bom: %s\n", err);

  JsonDocument ack;
  ack["id"] = id;
  ack["ok"] = err == nullptr;
  if (err) ack["error"] = err;
  char buf[160];
  serializeJson(ack, buf, sizeof(buf));
  mqttPublish(topic("pump/ack"), buf);
}

void onMqttMessage(char *t, byte *payload, unsigned int len) {
  if (topic("gateway/config/set") == t) onConfigSet(payload, len);
  else if (topic("pump/set") == t)      onPumpSet(payload, len);
}

// on=true: vừa bật (kèm thời lượng); on=false: vừa tắt (kèm thời gian đã tưới)
void publishPump() {
  char buf[160];
  unsigned long now = millis();
  if (pumpRunning) {
    snprintf(buf, sizeof(buf),
             "{\"on\":true,\"action\":%d,\"durationMs\":%lu,\"elapsedMs\":%lu,\"duty\":%d}",
             pumpAction, pumpDurationMs, now - pumpStartMs, PUMP_DUTY * 100 / PUMP_DUTY_MAX);
  } else {
    snprintf(buf, sizeof(buf), "{\"on\":false,\"action\":%d,\"ranMs\":%lu}",
             pumpAction, pumpStartMs ? now - pumpStartMs : 0UL);
  }
  mqttPublish(topic("pump"), buf, true);
}

void publishStats() {
  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"uptimeS\":%lu,\"wifiRssi\":%d,\"channel\":%d,\"ip\":\"%s\",\"reads\":%lu,"
           "\"dhtErr\":%lu,\"heap\":%lu}",
           millis() / 1000, WiFi.RSSI(), WiFi.channel(), WiFi.localIP().toString().c_str(),
           (unsigned long)measureCount, (unsigned long)dhtErrorCount, (unsigned long)ESP.getFreeHeap());
  mqttPublish(topic("gateway/stats"), buf);
}

// Theo dõi WiFi, giữ kết nối MQTT. Không dùng vòng lặp chờ để không chặn loop().
void mqttLoop() {
  bool wifiOk = WiFi.status() == WL_CONNECTED;
  if (wifiOk != wifiWasConnected) {
    wifiWasConnected = wifiOk;
    if (wifiOk) {
      Serial.printf("[WiFi] Da ket noi %s | IP %s | kenh %d\n",
                    WIFI_SSID, WiFi.localIP().toString().c_str(), WiFi.channel());
    } else {
      Serial.println("[WiFi] Mat ket noi, dang thu lai...");
    }
  }
  digitalWrite(LED_PIN, wifiOk && mqtt.connected());
  if (!wifiOk) return;

  if (mqtt.connected()) {
    mqtt.loop();
    if (millis() - lastStatsMs >= STATS_INTERVAL_MS) {
      lastStatsMs = millis();
      publishStats();
    }
    return;
  }

  // mqtt.connect() có thể chặn vài giây nếu broker không phản hồi:
  // không thử lúc đang tưới để bơm luôn tắt đúng giờ.
  // Cũng không thử khi nút vừa được bấm và còn đang chống dội, để bơm bật ngay.
  if (pumpRunning || buttonRaw != buttonStable) return;
  unsigned long now = millis();
  if (lastMqttAttemptMs != 0 && now - lastMqttAttemptMs < MQTT_RETRY_MS) return;
  lastMqttAttemptMs = now;

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  char clientId[32];
  snprintf(clientId, sizeof(clientId), "sensornode-%02X%02X%02X%02X%02X%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  String willTopic = topic("gateway/status");
  const char *user = strlen(MQTT_USER) ? MQTT_USER : nullptr;
  const char *pass = strlen(MQTT_USER) ? MQTT_PASS : nullptr;

  Serial.printf("[MQTT] Ket noi %s:%d ...", MQTT_HOST, MQTT_PORT);
  if (mqtt.connect(clientId, user, pass, willTopic.c_str(), 1, true, "offline")) {
    Serial.println(" OK");
    mqttPublish(willTopic, "online", true);
    mqtt.subscribe(topic("gateway/config/set").c_str(), 1);
    mqtt.subscribe(topic("pump/set").c_str(), 0);
    publishConfig();
    publishPump();
    publishStats();
    lastStatsMs = millis();
  } else {
    Serial.printf(" loi (state %d), thu lai sau %d giay\n", mqtt.state(), MQTT_RETRY_MS / 1000);
  }
}

void publishSensorData(const SensorData &p, Level soil, Level temp, Level hum, Action act, bool blocked) {
  char t[12], h[12];
  if (p.dhtOk) {
    snprintf(t, sizeof(t), "%.1f", p.temperature);
    snprintf(h, sizeof(h), "%.1f", p.humidity);
  } else {
    strcpy(t, "null");
    strcpy(h, "null");
  }
  char buf[320];
  snprintf(buf, sizeof(buf),
           "{\"node\":%d,\"seq\":%lu,\"t\":%s,\"h\":%s,\"soil\":%d,\"soilRaw\":%d,"
           "\"dhtOk\":%s,\"soilOk\":%s,\"blocked\":%s,\"rssi\":%d,\"lv\":{\"soil\":%d,\"temp\":%d,\"hum\":%d},"
           "\"action\":%d,\"pumpBusy\":%s,\"gwUptimeS\":%lu}",
           NODE_ID, (unsigned long)p.seq, t, h, p.soilPercent, p.soilRaw,
           p.dhtOk ? "true" : "false", p.soilOk ? "true" : "false", blocked ? "true" : "false", WiFi.RSSI(), soil, temp, hum, act,
           pumpRunning ? "true" : "false", millis() / 1000);
  if (!mqttPublish(topic("node/" + String(NODE_ID) + "/data"), buf, true)) {
    Serial.println("   (MQTT chua ket noi, khong gui len dashboard)");
  }
}

// Thời gian kể từ khi khởi động, dạng hh:mm:ss
String uptimeStr(unsigned long ms) {
  unsigned long s = ms / 1000;
  char buf[16];
  snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu", s / 3600, (s / 60) % 60, s % 60);
  return String(buf);
}

Level classify(float v, float lowTh, float highTh) {
  if (v < lowTh)  return LV_LOW;
  if (v > highTh) return LV_HIGH;
  return LV_MID;
}

void pumpStart(Action act, unsigned long durationMs) {
  ledcWrite(PUMP_PIN, PUMP_DUTY);
  pumpRunning = true;
  pumpAction = act;
  pumpStartMs = millis();
  pumpLastLogMs = pumpStartMs;
  pumpDurationMs = durationMs;
  Serial.println("==================== BAT DAU TUOI ====================");
  Serial.printf("[%s] Che do: %s | Thoi gian tuoi: %.1f giay | Cong suat: %d%%\n",
                uptimeStr(pumpStartMs).c_str(), ACTION_NAME[act],
                durationMs / 1000.0f, PUMP_DUTY * 100 / PUMP_DUTY_MAX);
  Serial.printf("           Du kien ket thuc luc: %s\n",
                uptimeStr(pumpStartMs + durationMs).c_str());
  publishPump();
}

void pumpStop() {
  ledcWrite(PUMP_PIN, 0);
  pumpRunning = false;
  unsigned long now = millis();
  Serial.printf("[%s] KET THUC TUOI (%s) - da tuoi %.1f giay\n",
                uptimeStr(now).c_str(), ACTION_NAME[pumpAction],
                (now - pumpStartMs) / 1000.0f);
  Serial.println("======================================================");
  publishPump();
}

// Gọi trong loop(): tắt bơm khi hết giờ, định kỳ in thời gian còn lại
void pumpUpdate() {
  if (!pumpRunning) return;
  unsigned long now = millis();
  unsigned long elapsed = now - pumpStartMs;
  if (elapsed >= pumpDurationMs) {
    pumpStop();
  } else if (now - pumpLastLogMs >= PUMP_LOG_INTERVAL_MS) {
    pumpLastLogMs = now;
    Serial.printf("[%s] Dang tuoi... %.0f/%.0f giay (con %.0f giay)\n",
                  uptimeStr(now).c_str(), elapsed / 1000.0f,
                  pumpDurationMs / 1000.0f, (pumpDurationMs - elapsed) / 1000.0f);
  }
}

// Giữ nút: bơm chạy, nhả nút: bơm tắt. Chạy được cả khi cảm biến lỗi hoặc mất WiFi.
void buttonUpdate() {
  bool raw = digitalRead(BUTTON_PIN) == LOW;
  unsigned long now = millis();
  if (raw != buttonRaw) {
    buttonRaw = raw;
    buttonChangeMs = now;
  }
  if (buttonRaw == buttonStable || now - buttonChangeMs < BUTTON_DEBOUNCE_MS) return;

  buttonStable = buttonRaw;
  if (buttonStable) {
    if (pumpRunning) pumpStop();    // Đang tưới tự động: chuyển sang điều khiển tay
    pumpStart(WATER_MANUAL, MANUAL_MAX_MS);
  } else if (pumpRunning && pumpAction == WATER_MANUAL) {
    pumpStop();
  }
}

// Quyết định tưới dựa vào 3 thông số vừa đo
void handleIrrigation(const SensorData &p) {
  Level soil = classify(p.soilPercent, cfg.soilLow, cfg.soilHigh);
  // Lỗi DHT22: tạm ghi mức Vừa để hiển thị, việc tưới bị chặn ở dưới
  Level temp = p.dhtOk ? classify(p.temperature, cfg.tempLow, cfg.tempHigh) : LV_MID;
  Level hum  = p.dhtOk ? classify(p.humidity, cfg.humLow, cfg.humHigh) : LV_MID;
  Action act = (Action)cfg.rules[soil][temp][hum];

  Serial.printf("   Dat: %s | Nhiet do: %s | Do am KK: %s%s => %s\n",
                LEVEL_NAME[soil], LEVEL_NAME[temp], LEVEL_NAME[hum],
                p.dhtOk ? "" : " (DHT loi)", ACTION_NAME[act]);

  // Gửi trước khi bật bơm: pumpBusy = true nghĩa là quyết định này bị bỏ qua vì đang tưới
  bool blocked = !p.dhtOk || !p.soilOk;
  publishSensorData(p, soil, temp, hum, act, blocked);

  if (blocked) {
    Serial.printf("   !! CHAN TUOI TU DONG do loi cam bien:%s%s\n",
                  p.soilOk ? "" : " [do am dat]", p.dhtOk ? "" : " [DHT22]");
    // Cảm biến đất hỏng giữa chừng: dừng luôn lượt tưới tự động đang chạy.
    // Không dừng vì DHT22: nó có thể đọc lỗi thoáng qua do nhiễu khi bơm chạy.
    if (!p.soilOk && pumpRunning && pumpAction != WATER_MANUAL && pumpAction != WATER_REMOTE) pumpStop();
    return;
  }

  if (pumpRunning) {
    unsigned long elapsed = millis() - pumpStartMs;
    Serial.printf("   (dang %s, con %.0f giay -> bo qua quyet dinh moi)\n",
                  ACTION_NAME[pumpAction], (pumpDurationMs - elapsed) / 1000.0f);
    return;
  }
  if (act == WATER_LITTLE)    pumpStart(act, cfg.waterLittleMs);
  else if (act == WATER_MUCH) pumpStart(act, cfg.waterMuchMs);
}

// ===== CẢM BIẾN =====
int readSoilRaw() {
  long sum = 0;
  for (int i = 0; i < SOIL_SAMPLES; i++) {
    sum += analogRead(SOIL_PIN);
    delay(5);
  }
  return sum / SOIL_SAMPLES;
}

int soilRawToPercent(int raw) {
  // Giá trị ADC càng cao thì đất càng khô
  int percent = map(raw, SOIL_DRY_VALUE, SOIL_WET_VALUE, 0, 100);
  return constrain(percent, 0, 100);
}

SensorData readSensors() {
  SensorData d = {};
  d.seq         = measureCount++;
  d.humidity    = dht.readHumidity();
  d.temperature = dht.readTemperature();
  d.dhtOk       = !(isnan(d.humidity) || isnan(d.temperature));
  if (!d.dhtOk) dhtErrorCount++;

  d.soilRaw     = readSoilRaw();
  d.soilPercent = soilRawToPercent(d.soilRaw);
  d.soilOk      = d.soilRaw >= SOIL_RAW_MIN && d.soilRaw <= SOIL_RAW_MAX;
  return d;
}

void printSensors(const SensorData &d) {
  Serial.printf("[#%lu] ", (unsigned long)d.seq);
  if (d.dhtOk) {
    Serial.printf("Nhiet do: %.1f *C | Do am KK: %.1f %%", d.temperature, d.humidity);
  } else {
    Serial.print("Loi doc DHT22!");
  }
  Serial.printf(" | Dat: %d %% (raw %d)\n", d.soilPercent, d.soilRaw);
}

// In cảnh báo ở mỗi lần đo khi cảm biến mất kết nối, và báo 1 lần khi có lại
void checkSensors(const SensorData &d) {
  static bool dhtFault = false, soilFault = false;

  if (!d.dhtOk) {
    Serial.printf("!! CANH BAO: khong ket noi duoc DHT22 (GPIO%d) - kiem tra day VCC/GND/DATA, tro keo len 10k\n",
                  DHT_PIN);
  } else if (dhtFault) {
    Serial.println("== DHT22 da ket noi lai ==");
  }
  dhtFault = !d.dhtOk;

  if (!d.soilOk) {
    Serial.printf("!! CANH BAO: khong ket noi duoc cam bien do am dat (GPIO%d, raw %d) - kiem tra day VCC/GND/AO\n",
                  SOIL_PIN, d.soilRaw);
  } else if (soilFault) {
    Serial.println("== Cam bien do am dat da ket noi lai ==");
  }
  soilFault = !d.soilOk;
}

void setup() {
  // Tắt bơm trước tiên, ngay khi khởi động
  ledcAttach(PUMP_PIN, PUMP_PWM_FREQ, PUMP_PWM_BITS);
  ledcWrite(PUMP_PIN, 0);

  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Nếu nút đang bị giữ/kẹt lúc khởi động thì không bơm, phải nhả ra rồi bấm lại
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  delay(5);
  buttonRaw = buttonStable = (digitalRead(BUTTON_PIN) == LOW);

  analogReadResolution(12);                       // 0-4095
  analogSetPinAttenuation(SOIL_PIN, ADC_11db);    // Dải đo ~0-3.3V
  dht.begin();
  delay(DHT_WARMUP_MS);

  // Đọc cấu hình tưới đã lưu (ngưỡng + bảng luật), chưa có thì dùng mặc định
  loadConfig();
  printConfig();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // Tắt tiết kiệm điện WiFi để nhận lệnh từ dashboard nhanh, ổn định
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Dang ket noi WiFi \"%s\"", WIFI_SSID);
  unsigned long wifiStart = millis();
  unsigned long lastDotMs = wifiStart;
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < WIFI_CONNECT_TIMEOUT_MS) {
    buttonUpdate();   // Nút bấm vẫn dùng được trong lúc chờ WiFi
    pumpUpdate();
    if (millis() - lastDotMs >= 250) {
      lastDotMs = millis();
      Serial.print(".");
    }
    delay(5);
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    // Không có WiFi vẫn đo và tưới tự động bình thường, chỉ không gửi được lên dashboard
    Serial.println("Chua ket noi duoc WiFi: van chay offline, se tu thu lai.");
  }

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(1024);  // Mặc định 256 byte, không đủ cho gói JSON cấu hình
  mqtt.setCallback(onMqttMessage);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(5);  // Mặc định 15s: rút ngắn để nút bấm không bị treo lâu khi broker lỗi

  lastMeasureMs = millis() - sampleS * 1000UL;   // Đo ngay ở vòng loop() đầu tiên
}

// Không dùng deep sleep: board phải thức liên tục để tắt bơm đúng giờ và nhận lệnh từ dashboard.
void loop() {
  buttonUpdate(); // Giữ nút để bơm bằng tay
  pumpUpdate();   // Tắt bơm khi hết thời gian tưới
  mqttLoop();

  if (millis() - lastMeasureMs >= sampleS * 1000UL) {   // Rút ngắn chu kỳ: đo ngay nếu đã quá hạn
    lastMeasureMs = millis();
    SensorData d = readSensors();
    printSensors(d);
    checkSensors(d);
    handleIrrigation(d);
  }
  delay(2);       // Nhường CPU cho các task khác
}
