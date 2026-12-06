// ===== BÊN NHẬN (Gateway): nhận dữ liệu cảm biến qua ESP-NOW, đẩy lên MQTT =====
// Build/nạp bằng env "receiver":  pio run -e receiver -t upload
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <PubSubClient.h>
#include "sensor_packet.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Chua co include/secrets.h: copy include/secrets.example.h thanh include/secrets.h roi dien WiFi/MQTT"
#endif

// Callback chạy trong task WiFi: chỉ sao chép dữ liệu, xử lý/in ra ở loop()
volatile bool hasNewData = false;
SensorPacket rxPacket;
uint8_t rxMac[6];
int8_t rxRssi = 0;   // Cường độ tín hiệu ESP-NOW của gói vừa nhận (dBm)

// Theo dõi trạng thái bên gửi
#define SENDER_TIMEOUT_MS (3 * (SLEEP_TIME_S + 2) * 1000)   // ~3 chu kỳ (ngủ + thời gian thức)
unsigned long lastRxMs = 0;
bool     senderOnline = false;
bool     hasLastSeq   = false;
uint32_t lastSeq      = 0;
uint8_t  lastNodeId   = 0;
uint32_t rxCount      = 0;   // Tổng số gói đã nhận
uint32_t lostTotal    = 0;   // Tổng số gói bị mất (theo seq)

// ===== ĐIỀU KHIỂN MÁY BƠM (PWM trên GPIO4) =====
#define PUMP_PIN        4
#define PUMP_PWM_FREQ   1000   // Hz
#define PUMP_PWM_BITS   8      // Độ phân giải 8 bit: duty 0-256
#define PUMP_DUTY_MAX   (1 << PUMP_PWM_BITS)   // 256 = 100% (bật liên tục)
#define PUMP_DUTY       PUMP_DUTY_MAX          // Công suất bơm: 0..PUMP_DUTY_MAX (vd 128 = 50%)

// Thời gian tưới cho từng mức (ms) - chỉnh theo thực tế
#define WATER_LITTLE_MS 2000   // Tưới ít
#define WATER_MUCH_MS   4000  // Tưới nhiều

// Ngưỡng phân mức Thấp / Vừa / Cao: giá trị < LOW -> Thấp, > HIGH -> Cao, còn lại -> Vừa
#define SOIL_LOW   40.0f   // % độ ẩm đất
#define SOIL_HIGH  70.0f
#define TEMP_LOW   25.0f   // °C
#define TEMP_HIGH  32.0f
#define HUM_LOW    80.0f   // %RH
#define HUM_HIGH   90.0f

enum Level  { LV_LOW = 0, LV_MID = 1, LV_HIGH = 2 };
enum Action { NO_WATER = 0, WATER_LITTLE = 1, WATER_MUCH = 2 };

const char *LEVEL_NAME[]  = { "Thap", "Vua", "Cao" };
const char *ACTION_NAME[] = { "Khong tuoi", "Tuoi it", "Tuoi nhieu" };

// Bảng quyết định theo bảng màu: RULES[độ ẩm đất][nhiệt độ][độ ẩm KK]
// Chỉ số theo thứ tự Level: 0 = Thấp, 1 = Vừa, 2 = Cao
#define N NO_WATER
#define L WATER_LITTLE
#define M WATER_MUCH
const uint8_t RULES[3][3][3] = {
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

#define PUMP_LOG_INTERVAL_MS 5000   // Chu kỳ in thời gian còn lại khi đang tưới

bool pumpRunning = false;
unsigned long pumpStartMs = 0;
unsigned long pumpDurationMs = 0;
unsigned long pumpLastLogMs = 0;
Action pumpAction = NO_WATER;

// ===== WIFI + MQTT =====
// Lưu ý về kênh: khi gateway kết nối router, ESP-NOW buộc phải dùng CÙNG KÊNH với router
// (không còn là ESPNOW_CHANNEL). Bên gửi tự quét kênh sau LINK_LOST_CYCLES lần gửi lỗi
// nên vẫn tìm lại được; muốn kết nối ngay thì đặt ESPNOW_CHANNEL = kênh của router.
//
// Topic (P = MQTT_TOPIC_PREFIX), "retain" để dashboard mở ra là thấy giá trị cuối ngay:
//   P/gateway/status        "online" / "offline" (LWT)               retain
//   P/gateway/config        ngưỡng phân mức + thời gian tưới (JSON)  retain
//   P/gateway/stats         uptime, RSSI WiFi, kênh, số gói (JSON)   30 giây/lần
//   P/node/<id>/data        số đo + quyết định tưới (JSON)           retain
//   P/node/<id>/status      "online" / "offline"                     retain
//   P/pump                  trạng thái máy bơm (JSON)                retain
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
  char buf[256];
  snprintf(buf, sizeof(buf),
           "{\"soilLow\":%.1f,\"soilHigh\":%.1f,\"tempLow\":%.1f,\"tempHigh\":%.1f,"
           "\"humLow\":%.1f,\"humHigh\":%.1f,\"waterLittleMs\":%d,\"waterMuchMs\":%d,"
           "\"sleepS\":%d}",
           SOIL_LOW, SOIL_HIGH, TEMP_LOW, TEMP_HIGH, HUM_LOW, HUM_HIGH,
           WATER_LITTLE_MS, WATER_MUCH_MS, SLEEP_TIME_S);
  mqttPublish(topic("gateway/config"), buf, true);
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

void publishNodeStatus(uint8_t nodeId, bool online) {
  mqttPublish(topic("node/" + String(nodeId) + "/status"), online ? "online" : "offline", true);
}

void publishStats() {
  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"uptimeS\":%lu,\"wifiRssi\":%d,\"channel\":%d,\"ip\":\"%s\",\"rx\":%lu,"
           "\"lost\":%lu,\"heap\":%lu}",
           millis() / 1000, WiFi.RSSI(), WiFi.channel(), WiFi.localIP().toString().c_str(),
           (unsigned long)rxCount, (unsigned long)lostTotal, (unsigned long)ESP.getFreeHeap());
  mqttPublish(topic("gateway/stats"), buf);
}

// Theo dõi WiFi, giữ kết nối MQTT. Không dùng vòng lặp chờ để không chặn loop().
void mqttLoop() {
  bool wifiOk = WiFi.status() == WL_CONNECTED;
  if (wifiOk != wifiWasConnected) {
    wifiWasConnected = wifiOk;
    if (wifiOk) {
      Serial.printf("[WiFi] Da ket noi %s | IP %s | kenh %d (ESP-NOW cung kenh nay)\n",
                    WIFI_SSID, WiFi.localIP().toString().c_str(), WiFi.channel());
    } else {
      Serial.println("[WiFi] Mat ket noi, dang thu lai...");
    }
  }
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
  if (pumpRunning) return;
  unsigned long now = millis();
  if (lastMqttAttemptMs != 0 && now - lastMqttAttemptMs < MQTT_RETRY_MS) return;
  lastMqttAttemptMs = now;

  String mac = getStaMacString();
  mac.replace(":", "");
  String clientId = "sensornode-gw-" + mac;
  String willTopic = topic("gateway/status");
  const char *user = strlen(MQTT_USER) ? MQTT_USER : nullptr;
  const char *pass = strlen(MQTT_USER) ? MQTT_PASS : nullptr;

  Serial.printf("[MQTT] Ket noi %s:%d ...", MQTT_HOST, MQTT_PORT);
  if (mqtt.connect(clientId.c_str(), user, pass, willTopic.c_str(), 1, true, "offline")) {
    Serial.println(" OK");
    mqttPublish(willTopic, "online", true);
    publishConfig();
    publishPump();
    if (hasLastSeq) publishNodeStatus(lastNodeId, senderOnline);
    publishStats();
    lastStatsMs = millis();
  } else {
    Serial.printf(" loi (state %d), thu lai sau %d giay\n", mqtt.state(), MQTT_RETRY_MS / 1000);
  }
}

void publishSensorData(const SensorPacket &p, Level soil, Level temp, Level hum, Action act,
                       uint32_t lost) {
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
           "\"dhtOk\":%s,\"rssi\":%d,\"lost\":%lu,\"lv\":{\"soil\":%d,\"temp\":%d,\"hum\":%d},"
           "\"action\":%d,\"pumpBusy\":%s,\"gwUptimeS\":%lu}",
           p.nodeId, (unsigned long)p.seq, t, h, p.soilPercent, p.soilRaw,
           p.dhtOk ? "true" : "false", rxRssi, (unsigned long)lost, soil, temp, hum, act,
           pumpRunning ? "true" : "false", millis() / 1000);
  if (!mqttPublish(topic("node/" + String(p.nodeId) + "/data"), buf, true)) {
    Serial.println("   (MQTT chua ket noi, khong gui len dashboard)");
  }
}

// Thời gian kể từ khi receiver khởi động, dạng hh:mm:ss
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

// Quyết định tưới dựa vào 3 thông số nhận được
void handleIrrigation(const SensorPacket &p, uint32_t lost) {
  Level soil = classify(p.soilPercent, SOIL_LOW, SOIL_HIGH);
  // Lỗi DHT22: coi nhiệt độ và độ ẩm KK ở mức Vừa, vẫn tưới được theo độ ẩm đất
  Level temp = p.dhtOk ? classify(p.temperature, TEMP_LOW, TEMP_HIGH) : LV_MID;
  Level hum  = p.dhtOk ? classify(p.humidity, HUM_LOW, HUM_HIGH) : LV_MID;
  Action act = (Action)RULES[soil][temp][hum];

  Serial.printf("   Dat: %s | Nhiet do: %s | Do am KK: %s%s => %s\n",
                LEVEL_NAME[soil], LEVEL_NAME[temp], LEVEL_NAME[hum],
                p.dhtOk ? "" : " (DHT loi, mac dinh Vua)", ACTION_NAME[act]);

  // Gửi trước khi bật bơm: pumpBusy = true nghĩa là quyết định này bị bỏ qua vì đang tưới
  publishSensorData(p, soil, temp, hum, act, lost);

  if (pumpRunning) {
    unsigned long elapsed = millis() - pumpStartMs;
    Serial.printf("   (dang %s, con %.0f giay -> bo qua quyet dinh moi)\n",
                  ACTION_NAME[pumpAction], (pumpDurationMs - elapsed) / 1000.0f);
    return;
  }
  if (act == WATER_LITTLE)    pumpStart(act, WATER_LITTLE_MS);
  else if (act == WATER_MUCH) pumpStart(act, WATER_MUCH_MS);
}

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(SensorPacket)) return;   // Bỏ qua gói sai kích thước
  if (hasNewData) return;                    // loop() chưa xử lý xong gói trước
  memcpy(&rxPacket, data, sizeof(SensorPacket));
  memcpy(rxMac, info->src_addr, 6);
  rxRssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
  hasNewData = true;
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Khởi tạo PWM cho máy bơm, tắt bơm ngay khi khởi động
  ledcAttach(PUMP_PIN, PUMP_PWM_FREQ, PUMP_PWM_BITS);
  ledcWrite(PUMP_PIN, 0);

  // Kết nối WiFi router. Kênh ESP-NOW sẽ theo kênh của router.
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // Tắt tiết kiệm điện WiFi để không bỏ lỡ gói ESP-NOW
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Dang ket noi WiFi \"%s\"", WIFI_SSID);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < WIFI_CONNECT_TIMEOUT_MS) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    // Không có WiFi gateway vẫn tưới tự động bình thường, chỉ không gửi được lên dashboard
    Serial.println("Chua ket noi duoc WiFi: van chay offline, se tu thu lai.");
  }

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);   // Mặc định 256 byte, không đủ cho gói JSON
  mqtt.setKeepAlive(30);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Khoi tao ESP-NOW that bai!");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onDataRecv);

  // Copy địa chỉ MAC này vào receiverMac[] trong src/main.cpp (bên gửi)
  Serial.printf("Receiver san sang. MAC: %s\n", getStaMacString().c_str());
}

void loop() {
  // Tắt bơm khi hết thời gian tưới (không dùng delay để vẫn nhận gói trong lúc bơm)
  pumpUpdate();
  mqttLoop();

  // Phát hiện bên gửi mất tín hiệu: quá SENDER_TIMEOUT_MS không nhận được gói nào
  if (senderOnline && millis() - lastRxMs > SENDER_TIMEOUT_MS) {
    senderOnline = false;
    Serial.printf("!! Mat tin hieu tu node cam bien (qua %d giay khong co du lieu)\n",
                  SENDER_TIMEOUT_MS / 1000);
    publishNodeStatus(lastNodeId, false);
  }

  if (!hasNewData) return;

  SensorPacket p = rxPacket;
  hasNewData = false;
  lastRxMs = millis();
  lastNodeId = p.nodeId;
  rxCount++;

  if (!senderOnline) {
    senderOnline = true;
    Serial.println("== Node cam bien da ket noi ==");
    publishNodeStatus(p.nodeId, true);
  }

  // Phát hiện mất gói dựa vào số thứ tự. Nếu seq nhỏ hơn trước thì bên gửi vừa khởi động lại.
  uint32_t lost = 0;
  if (hasLastSeq && p.seq > lastSeq + 1) {
    lost = p.seq - lastSeq - 1;
    lostTotal += lost;
    Serial.printf("   (mat %lu goi)\n", (unsigned long)lost);
  } else if (hasLastSeq && p.seq <= lastSeq) {
    Serial.println("   (node cam bien vua khoi dong lai)");
  }
  lastSeq = p.seq;
  hasLastSeq = true;

  Serial.printf("Tu %02X:%02X:%02X:%02X:%02X:%02X (%d dBm) | Node %d [#%lu] ",
                rxMac[0], rxMac[1], rxMac[2], rxMac[3], rxMac[4], rxMac[5], rxRssi,
                p.nodeId, (unsigned long)p.seq);
  if (p.dhtOk) {
    Serial.printf("Nhiet do: %.1f *C | Do am KK: %.1f %%", p.temperature, p.humidity);
  } else {
    Serial.print("Loi doc DHT22!");
  }
  Serial.printf(" | Dat: %d %% (raw %d)\n", p.soilPercent, p.soilRaw);

  handleIrrigation(p, lost);
}
