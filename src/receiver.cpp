// ===== BÊN NHẬN (Gateway): nhận dữ liệu cảm biến qua ESP-NOW =====
// Build/nạp bằng env "receiver":  pio run -e receiver -t upload
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "sensor_packet.h"

// Callback chạy trong task WiFi: chỉ sao chép dữ liệu, xử lý/in ra ở loop()
volatile bool hasNewData = false;
SensorPacket rxPacket;
uint8_t rxMac[6];

// Theo dõi trạng thái bên gửi
#define SENDER_TIMEOUT_MS (3 * (SLEEP_TIME_S + 2) * 1000)   // ~3 chu kỳ (ngủ + thời gian thức)
unsigned long lastRxMs = 0;
bool     senderOnline = false;
bool     hasLastSeq   = false;
uint32_t lastSeq      = 0;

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
}

void pumpStop() {
  ledcWrite(PUMP_PIN, 0);
  pumpRunning = false;
  unsigned long now = millis();
  Serial.printf("[%s] KET THUC TUOI (%s) - da tuoi %.1f giay\n",
                uptimeStr(now).c_str(), ACTION_NAME[pumpAction],
                (now - pumpStartMs) / 1000.0f);
  Serial.println("======================================================");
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
void handleIrrigation(const SensorPacket &p) {
  Level soil = classify(p.soilPercent, SOIL_LOW, SOIL_HIGH);
  // Lỗi DHT22: coi nhiệt độ và độ ẩm KK ở mức Vừa, vẫn tưới được theo độ ẩm đất
  Level temp = p.dhtOk ? classify(p.temperature, TEMP_LOW, TEMP_HIGH) : LV_MID;
  Level hum  = p.dhtOk ? classify(p.humidity, HUM_LOW, HUM_HIGH) : LV_MID;
  Action act = (Action)RULES[soil][temp][hum];

  Serial.printf("   Dat: %s | Nhiet do: %s | Do am KK: %s%s => %s\n",
                LEVEL_NAME[soil], LEVEL_NAME[temp], LEVEL_NAME[hum],
                p.dhtOk ? "" : " (DHT loi, mac dinh Vua)", ACTION_NAME[act]);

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
  hasNewData = true;
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Khởi tạo PWM cho máy bơm, tắt bơm ngay khi khởi động
  ledcAttach(PUMP_PIN, PUMP_PWM_FREQ, PUMP_PWM_BITS);
  ledcWrite(PUMP_PIN, 0);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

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

  // Phát hiện bên gửi mất tín hiệu: quá SENDER_TIMEOUT_MS không nhận được gói nào
  if (senderOnline && millis() - lastRxMs > SENDER_TIMEOUT_MS) {
    senderOnline = false;
    Serial.printf("!! Mat tin hieu tu node cam bien (qua %d giay khong co du lieu)\n",
                  SENDER_TIMEOUT_MS / 1000);
  }

  if (!hasNewData) return;

  SensorPacket p = rxPacket;
  hasNewData = false;
  lastRxMs = millis();

  if (!senderOnline) {
    senderOnline = true;
    Serial.println("== Node cam bien da ket noi ==");
  }

  // Phát hiện mất gói dựa vào số thứ tự. Nếu seq nhỏ hơn trước thì bên gửi vừa khởi động lại.
  if (hasLastSeq && p.seq > lastSeq + 1) {
    Serial.printf("   (mat %lu goi)\n", (unsigned long)(p.seq - lastSeq - 1));
  } else if (hasLastSeq && p.seq <= lastSeq) {
    Serial.println("   (node cam bien vua khoi dong lai)");
  }
  lastSeq = p.seq;
  hasLastSeq = true;

  Serial.printf("Tu %02X:%02X:%02X:%02X:%02X:%02X | Node %d [#%lu] ",
                rxMac[0], rxMac[1], rxMac[2], rxMac[3], rxMac[4], rxMac[5],
                p.nodeId, (unsigned long)p.seq);
  if (p.dhtOk) {
    Serial.printf("Nhiet do: %.1f *C | Do am KK: %.1f %%", p.temperature, p.humidity);
  } else {
    Serial.print("Loi doc DHT22!");
  }
  Serial.printf(" | Dat: %d %% (raw %d)\n", p.soilPercent, p.soilRaw);

  handleIrrigation(p);
}
