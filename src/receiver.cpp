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
}
