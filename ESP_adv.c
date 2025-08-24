#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEAdvertising.h>
#include "esp_gap_ble_api.h"


static const char* UUID_STR = "12345678-90ab-cdef-1234-567890abcdef";
static const uint16_t MAJOR = 1;
static const uint16_t MINOR = 42;
static const int8_t  TX_PWR_REF = -85;
// 18 86 kien
// static const char* UUID_STR = "12345679-90ab-cdef-1234-567890abcdef";
// static const uint16_t MAJOR = 1;
// static const uint16_t MINOR = 42;
// static const int8_t  TX_PWR_REF = -62;


bool parseUUID(const char* s, uint8_t out[16]) {
  int idx=0;
  for(int i=0;i<36 && idx<16;) {
    if (s[i]=='-'){ i++; continue; }
    char c1=s[i++], c2=s[i++];
    auto hv=[](char c)->int{
      if(c>='0'&&c<='9') return c-'0';
      if(c>='a'&&c<='f') return c-'a'+10;
      if(c>='A'&&c<='F') return c-'A'+10;
      return -1;
    };
    int v1=hv(c1), v2=hv(c2);
    if(v1<0||v2<0) return false;
    out[idx++] = (uint8_t)((v1<<4)|v2);
  }
  return idx==16;
}


void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("Start minimal iBeacon...");


  BLEDevice::init("Minh");
  BLEDevice::setPower(ESP_PWR_LVL_N0, ESP_BLE_PWR_TYPE_ADV);


  uint8_t uuid[16];
  if(!parseUUID(UUID_STR, uuid)) {
    Serial.println("UUID parse fail");
    while(1) delay(1000);
  }


  String mfg;
  mfg.reserve(25);
  mfg += (char)0x4C; // Apple ID
  mfg += (char)0x00; // mandata
  mfg += (char)0x02; // beacon type.
  mfg += (char)0x15;
  for(int i=0;i<16;i++) mfg += (char)uuid[i];
  mfg += (char)(MAJOR >> 8);
  mfg += (char)(MAJOR & 0xFF);
  mfg += (char)(MINOR >> 8);
  mfg += (char)(MINOR & 0xFF);
  mfg += (char)TX_PWR_REF;


  BLEAdvertisementData adv;
  adv.setFlags(0x06);
  adv.setManufacturerData(mfg);
  adv.setName("Minh");


  BLEAdvertising *a = BLEDevice::getAdvertising();
  a->setAdvertisementData(adv);


  // 🔹 Đặt non-connectable + interval = 100ms
  a->setAdvertisementType(ADV_TYPE_NONCONN_IND);
  a->setMinInterval(0x00A0); // 100ms   // 0x0030  48(10) 30ms
  a->setMaxInterval(0x00A0);


  a->start();


  Serial.println("Advertising started (non-connectable, 100ms interval).");
  Serial.print("Self MAC: ");
  Serial.println(BLEDevice::getAddress().toString().c_str());
}


void loop() {
  static unsigned long last=0;
  if (millis()-last > 5000) {
    last = millis();
    Serial.println("Still advertising...");
  }
}



