#include <WiFi.h>
#include <HTTPClient.h>

#define RXD1 16  // GPIO16 = RX
#define TXD1 17  // GPIO17 = TX

// ===== WiFi config =====
const char* ssid     = "MERCUSYS_61B6";
const char* password = "09092004";

// ===== BeagleBone server =====
const char* serverName = "http://192.168.0.107:5000/rssi"; 

void setup() {
  Serial.begin(115200);  
  Serial1.begin(115200, SERIAL_8N1, RXD1, TXD1); // UART1: nhận từ EFR

  Serial.printf("Connecting to %s", ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500); Serial.print(".");
  }
  Serial.println("\nWiFi connected");
  Serial.println(WiFi.localIP());
}

void loop() {
  if (Serial1.available()) {
    String data = Serial1.readStringUntil('\n'); // nhận 3 RSSI
    data.trim(); // bỏ khoảng trắng

    Serial.print("Nhận từ EFR: ");
    Serial.println(data);

    // Gửi lên server
    if (WiFi.status() == WL_CONNECTED) {
      HTTPClient http;
      http.begin(serverName);
      http.addHeader("Content-Type", "application/json");

      String jsonPayload = "{\"data\":\"" + data + "\"}";
      int httpCode = http.POST(jsonPayload);

      if (httpCode > 0) {
        Serial.printf("POST code: %d\n", httpCode);
        Serial.println(http.getString());
      } else {
        Serial.printf("Error code: %d\n", httpCode);
      }
      http.end();
    }
  }
}
