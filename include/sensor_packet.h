#pragma once
#include <stdint.h>
#include <Arduino.h>
#include <esp_mac.h>

// Đọc MAC WiFi STA trực tiếp từ eFuse. Không dùng WiFi.macAddress() vì nó có thể
// trả về 00:00:00:00:00:00 nếu WiFi chưa khởi động xong.
inline String getStaMacString() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

// Gói dữ liệu gửi qua ESP-NOW (tối đa 250 byte).
// File này dùng chung cho cả bên gửi và bên nhận: nếu sửa cấu trúc
// thì phải nạp lại code cho CẢ HAI board.
#define ESPNOW_CHANNEL 1   // Kênh WiFi, hai board phải dùng cùng kênh
#define SLEEP_TIME_S   10  // Thời gian ngủ sâu của bên gửi giữa 2 lần đọc (giây)

typedef struct __attribute__((packed)) {
  uint8_t  nodeId;        // ID của node cảm biến (phân biệt khi có nhiều node)
  uint32_t seq;           // Số thứ tự gói, dùng để phát hiện mất gói
  float    temperature;   // °C
  float    humidity;      // %RH
  uint16_t soilRaw;       // Giá trị ADC thô (0-4095)
  uint8_t  soilPercent;   // % độ ẩm đất (0-100)
  uint8_t  dhtOk;         // 1 = đọc DHT22 thành công, 0 = lỗi
} SensorPacket;
