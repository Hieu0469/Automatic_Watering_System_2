#pragma once
// ===== CẤU HÌNH WIFI + MQTT CHO GATEWAY =====
// Copy file này thành include/secrets.h rồi điền thông tin thật.
// include/secrets.h đã nằm trong .gitignore nên mật khẩu không bị commit lên git.

#define WIFI_SSID      "Ten_WiFi"   // Tên WiFi (SSID) của router
#define WIFI_PASS      "Mat_khau_WiFi"

// Broker MQTT. Mặc định dùng broker công cộng miễn phí của HiveMQ để thử nghiệm:
//   - Gateway kết nối TCP:        broker.hivemq.com:1883
//   - Dashboard kết nối WebSocket: wss://broker.hivemq.com:8884/mqtt
// Broker công cộng thì AI CŨNG ĐỌC ĐƯỢC dữ liệu: chỉ dùng để thử, dùng thật nên
// tự dựng Mosquitto/EMQX hoặc dùng broker có tài khoản (HiveMQ Cloud, EMQX Cloud...).
#define MQTT_HOST      "broker.hivemq.com"
#define MQTT_PORT      1883
#define MQTT_USER      ""      // Để trống nếu broker không cần đăng nhập
#define MQTT_PASS      ""

// Tiền tố topic. Trên broker công cộng hãy đổi thành chuỗi riêng của bạn để
// không trùng với người khác. Dashboard phải dùng ĐÚNG tiền tố này.
#define MQTT_TOPIC_PREFIX "sensornode/demo-7f3a2c"
