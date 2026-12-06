// ===== BÊN GỬI (Sensor Node): thức dậy -> đọc DHT22 + độ ẩm đất -> gửi ESP-NOW -> ngủ sâu =====
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <DHT.h>
#include "sensor_packet.h"

// ==================== Cấu hình chân ====================
#define DHT_PIN        4      // Chân DATA của DHT22 (cần trở kéo lên 10k nếu module không có sẵn)
#define DHT_TYPE       DHT22
#define SOIL_PIN       34     // Chân AO của cảm biến độ ẩm đất (dùng ADC1: GPIO32-39 để không xung đột WiFi)

// ==================== Hiệu chuẩn cảm biến đất ====================
// Đo thực tế rồi chỉnh lại: cắm cảm biến ngoài không khí -> SOIL_DRY_VALUE,
// nhúng vào nước -> SOIL_WET_VALUE.
#define SOIL_DRY_VALUE 3500
#define SOIL_WET_VALUE 1300
#define SOIL_SAMPLES   10     // Số mẫu lấy trung bình

// ==================== Cấu hình ngủ sâu ====================
// Thời gian ngủ nằm trong SLEEP_TIME_S (include/sensor_packet.h) để bên nhận dùng chung.
#define LED_PIN        2      // LED onboard của ESP32 DevKit: sáng khi thức, tắt khi ngủ
#define DHT_WARMUP_MS  2000   // Lần khởi động đầu (vừa cấp điện) DHT22 cần ~2s để ổn định

// ==================== Cấu hình ESP-NOW ====================
#define NODE_ID 1
// Địa chỉ MAC của ESP32 nhận (xem trên Serial Monitor khi chạy code receiver).
// Để FF:FF:FF:FF:FF:FF thì gửi broadcast: mọi board đều nhận được,
// nhưng bên gửi sẽ không biết bên nhận có nhận được hay không.
uint8_t receiverMac[] = {0xEC, 0x94, 0xCB, 0x66, 0x91, 0x34};

// ==================== Cấu hình kết nối lại ====================
#define MAX_RETRIES       10    // Số lần gửi lại khi bên nhận không phản hồi (ACK)
#define ACK_TIMEOUT_MS    100  // Thời gian chờ ACK cho mỗi lần gửi
#define LINK_LOST_CYCLES  3    // Số lần thức dậy gửi thất bại liên tiếp -> coi là mất kết nối
#define MAX_WIFI_CHANNEL  13   // Quét kênh 1..13 khi mất kết nối

DHT dht(DHT_PIN, DHT_TYPE);

// Biến RTC_DATA_ATTR nằm trong RTC memory: GIỮ NGUYÊN giá trị qua các lần ngủ sâu
// (biến thường sẽ bị reset vì deep sleep khởi động lại chip từ đầu).
// Chỉ bị xoá khi mất điện hoặc nhấn nút reset.
RTC_DATA_ATTR uint32_t bootCount      = 0;   // Số lần thức dậy
RTC_DATA_ATTR uint32_t seqCounter     = 0;
RTC_DATA_ATTR bool     linkUp         = true;
RTC_DATA_ATTR uint8_t  failCycles     = 0;
RTC_DATA_ATTR uint8_t  currentChannel = ESPNOW_CHANNEL;

// Kết quả gửi được báo trong callback (chạy ở task WiFi)
volatile bool sendDone = false;
volatile bool sendOk = false;

void onDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
  sendOk = (status == ESP_NOW_SEND_SUCCESS);
  sendDone = true;
}

// ==================== Cảm biến ====================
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

SensorPacket readSensors() {
  SensorPacket p = {};
  p.nodeId      = NODE_ID;
  p.seq         = seqCounter++;
  p.humidity    = dht.readHumidity();
  p.temperature = dht.readTemperature();
  p.dhtOk       = !(isnan(p.humidity) || isnan(p.temperature));

  p.soilRaw     = readSoilRaw();
  p.soilPercent = soilRawToPercent(p.soilRaw);
  return p;
}

void printSensors(const SensorPacket &p) {
  Serial.printf("[#%lu] ", (unsigned long)p.seq);
  if (p.dhtOk) {
    Serial.printf("Nhiet do: %.1f *C | Do am KK: %.1f %%", p.temperature, p.humidity);
  } else {
    Serial.print("Loi doc DHT22!");
  }
  Serial.printf(" | Dat: %d %% (raw %d)\n", p.soilPercent, p.soilRaw);
}

// ==================== ESP-NOW ====================
void setChannel(uint8_t ch) {
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  currentChannel = ch;
}

bool initEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  setChannel(currentChannel);   // Dùng lại kênh đã tìm được ở lần thức trước

  if (esp_now_init() != ESP_OK) {
    Serial.println("Khoi tao ESP-NOW that bai!");
    return false;
  }
  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, receiverMac, 6);
  peer.channel = 0;   // 0 = dùng kênh hiện tại của WiFi, để đổi kênh khi quét không cần sửa peer
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Them peer that bai!");
    return false;
  }
  return true;
}

// Gửi 1 lần và chờ ACK từ bên nhận. Trả về true nếu bên nhận đã nhận được.
bool sendAndWaitAck(const SensorPacket &p) {
  sendDone = false;
  if (esp_now_send(receiverMac, (const uint8_t *)&p, sizeof(p)) != ESP_OK) return false;
  unsigned long start = millis();
  while (!sendDone && millis() - start < ACK_TIMEOUT_MS) delay(1);
  return sendDone && sendOk;
}

// Gửi lại tối đa MAX_RETRIES lần trên kênh hiện tại
bool sendWithRetry(const SensorPacket &p) {
  for (int i = 0; i < MAX_RETRIES; i++) {
    if (sendAndWaitAck(p)) return true;
    delay(20);
  }
  return false;
}

// Bên nhận có thể đã đổi kênh (ví dụ khi nó kết nối WiFi router).
// Thử gửi trên từng kênh, kênh nào có ACK thì giữ lại kênh đó.
bool scanForReceiver(const SensorPacket &p) {
  uint8_t oldChannel = currentChannel;
  for (uint8_t ch = 1; ch <= MAX_WIFI_CHANNEL; ch++) {
    setChannel(ch);
    if (sendAndWaitAck(p)) return true;
  }
  setChannel(oldChannel);   // Không tìm thấy: quay về kênh cũ
  return false;
}

void sendData(const SensorPacket &data) {
  bool ok = sendWithRetry(data);

  // Đã mất kết nối và gửi lại vẫn lỗi -> quét các kênh để tìm bên nhận
  if (!ok && !linkUp) {
    Serial.println("  -> Dang quet kenh tim ben nhan...");
    ok = scanForReceiver(data);
  }

  if (ok) {
    if (!linkUp) {
      Serial.printf("  -> DA KET NOI LAI voi ben nhan (kenh %d)\n", currentChannel);
    } else {
      Serial.println("  -> Gui thanh cong");
    }
    linkUp = true;
    failCycles = 0;
  } else {
    failCycles++;
    Serial.printf("  -> Gui that bai (%d lan lien tiep)\n", failCycles);
    if (linkUp && failCycles >= LINK_LOST_CYCLES) {
      linkUp = false;
      Serial.println("  -> MAT KET NOI voi ben nhan! Lan thuc day sau se quet kenh de ket noi lai.");
    }
  }
}

// ==================== Ngủ sâu ====================
void goToSleep() {
  esp_now_deinit();
  WiFi.mode(WIFI_OFF);

  Serial.printf("Ngu %d giay...\n\n", SLEEP_TIME_S);
  Serial.flush();   // Đợi in hết ra Serial trước khi ngủ
  digitalWrite(LED_PIN, LOW);   // Tắt LED: LED tắt = ESP32 đang ngủ

  esp_sleep_enable_timer_wakeup((uint64_t)SLEEP_TIME_S * 1000000ULL);
  esp_deep_sleep_start();
  // Không bao giờ chạy tới đây: khi thức dậy chip chạy lại từ setup()
}

// Deep sleep: mỗi lần thức dậy chip chạy lại setup() từ đầu, loop() không bao giờ được gọi.
void setup() {
  unsigned long wakeStart = millis();
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  // Bật LED: LED sáng = ESP32 đang thức
  Serial.begin(115200);

  bootCount++;
  bool fromSleep = esp_sleep_get_wakeup_causes() & BIT(ESP_SLEEP_WAKEUP_TIMER);
  if (!fromSleep) {
    Serial.printf("\nSensor Node %d khoi dong. MAC: %s\n", NODE_ID, getStaMacString().c_str());
  }
  // Bằng chứng ngủ sâu: nguyên nhân thức = TIMER, bootCount tăng dần (được giữ trong RTC memory)
  // nhưng millis() luôn bắt đầu lại từ ~0 vì chip đã khởi động lại.
  Serial.printf("== Lan thuc #%lu | Nguyen nhan: %s | millis = %lu ms ==\n",
                (unsigned long)bootCount,
                fromSleep ? "TIMER (thuc day tu deep sleep)" : "CAP DIEN / RESET",
                wakeStart);

  analogReadResolution(12);                       // 0-4095
  analogSetPinAttenuation(SOIL_PIN, ADC_11db);    // Dải đo ~0-3.3V
  dht.begin();

  // DHT22 vẫn được cấp điện khi ESP32 ngủ nên thức dậy là đọc được ngay.
  // Chỉ lần cấp điện đầu tiên mới cần chờ cảm biến ổn định.
  if (!fromSleep) delay(DHT_WARMUP_MS);

  SensorPacket data = readSensors();
  printSensors(data);

  if (initEspNow()) {
    sendData(data);
  }

  Serial.printf("  (thoi gian thuc: %lu ms)\n", millis() - wakeStart);
  goToSleep();
}

void loop() {
  // Không dùng: ESP32 ngủ sâu ở cuối setup()
}
