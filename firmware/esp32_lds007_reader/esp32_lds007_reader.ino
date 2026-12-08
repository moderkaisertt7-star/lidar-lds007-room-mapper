/*
 * ESP32 LDS-007 LiDAR Reader
 * Doc du lieu tu cam bien Laser LDS-007 (Ecovacs Deebot) qua HardwareSerial (Serial2)
 * 
 * So do dau day:
 * - LiDAR VCC (Do)   -> Nguon 5V ngoai (>= 500mA)
 * - LiDAR GND (Den)  -> GND chung (noi chung GND ESP32 va nguon 5V)
 * - LiDAR TX (Xanh/Vang) -> RX2 (GPIO 16) cua ESP32
 * - LiDAR RX (Xanh la/Xam) -> TX2 (GPIO 17) cua ESP32
 */

#include <Arduino.h>

#define LIDAR_RX 16
#define LIDAR_TX 17

HardwareSerial LidarSerial(2);

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== Khoi dong ESP32 LDS-007 LiDAR Reader ===");

  // Khoi tao cong Serial2 ket noi voi LiDAR
  LidarSerial.begin(115200, SERIAL_8N1, LIDAR_RX, LIDAR_TX);
  delay(500);

  // Gui lenh danh thuc LiDAR quay va phat du lieu
  Serial.println("Gui lenh startlds$...");
  LidarSerial.print("startlds$");
  delay(50);
  LidarSerial.print("startlds$");
}

void loop() {
  // Tim byte dong bo 0xFA
  if (LidarSerial.available() >= 22) {
    if (LidarSerial.read() == 0xFA) {
      uint8_t packet[21];
      LidarSerial.readBytes(packet, 21);

      uint8_t index = packet[0];
      if (index >= 0xA0 && index <= 0xF9) {
        uint16_t base_angle = (index - 0xA0) * 4;
        float speed_rpm = (packet[1] | (packet[2] << 8)) / 64.0;

        // Doc 4 diem do trong goi tin
        for (int i = 0; i < 4; i++) {
          int offset = 3 + i * 4;
          uint16_t dist_raw = packet[offset] | (packet[offset + 1] << 8);
          uint16_t signal = packet[offset + 2] | (packet[offset + 3] << 8);

          bool invalid = (dist_raw & 0x8000) != 0;
          uint16_t distance_mm = dist_raw & 0x3FFF;
          uint16_t angle = base_angle + i;

          if (!invalid && distance_mm > 0) {
            Serial.printf("Goc: %3d deg | Khoang cach: %4d mm (%1.2f m) | Tin hieu: %3d | RPM: %1.1f\n", 
                          angle, distance_mm, distance_mm / 1000.0, signal, speed_rpm);
          }
        }
      }
    }
  }
}
