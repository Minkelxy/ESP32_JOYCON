#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLEAdvertising.h>
#include <Arduino.h>

// 广播使用的随机地址（6字节）
#define ADV_ADDR_BYTES 0x78, 0x81, 0x8c, 0x06, 0x9a, 0xc4
// 主机地址（用于 payload，人类可读顺序，代码会自动反转）
#define HOST_ADDR_BYTES 0x78, 0x81, 0x8C, 0x16, 0x60, 0x6D

// 按钮配置（请使用安全 GPIO，避免 6-11）
#define TRIGGER_PIN          9
#define TRIGGER_ACTIVE_LEVEL 0  // 低电平有效（按钮接地）

// 广播数据：Flags + Manufacturer Specific Data (26 bytes payload)
static uint8_t wake_adv_data[] = {
    // Flags (0x02, 0x01, 0x06)
    0x02, 0x01, 0x06,
    // Manufacturer Specific Data: length=27 (0x1B), type=0xFF
    0x1B, 0xFF,
    // Payload (26 bytes)
    0x53, 0x05, 0x01, 0x00, 0x03, 0x7e, 0x05, 0x66, 0x20, 0x00, 0x01, 0x81,
    // Host address (6 bytes, will be filled at runtime in reverse order)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    // Remaining bytes
    0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

// 编译时常量地址
static const uint8_t COMPILETIME_ADV_ADDR[6] = { ADV_ADDR_BYTES };
static const uint8_t COMPILETIME_HOST_ADDR[6] = { HOST_ADDR_BYTES };

BLEAdvertising *pAdvertising;

void setup() {
  Serial.begin(115200);
  Serial.println("Switch Wake Controller Demo");

  // 初始化按钮
  pinMode(TRIGGER_PIN, INPUT_PULLUP);
  Serial.printf("Button initialized on GPIO %d (active level: %d)\n", TRIGGER_PIN, TRIGGER_ACTIVE_LEVEL);

  // 初始化BLE
  BLEDevice::init("SwitchWake");
  
  // 创建广告对象
  pAdvertising = BLEDevice::getAdvertising();

  // 填充主机地址（以相反顺序）
  const int host_off = 17;
  for (int i = 0; i < 6; ++i) {
    wake_adv_data[host_off + i] = COMPILETIME_HOST_ADDR[5 - i];
  }

  // 设置广播数据
  pAdvertising->setAdvertisementData(BLEAdvertisementData());
  pAdvertising->setAdvertisementDataRaw(wake_adv_data, sizeof(wake_adv_data));

  Serial.println("Ready. Press button to trigger broadcast.");
}

void loop() {
  if (digitalRead(TRIGGER_PIN) == TRIGGER_ACTIVE_LEVEL) {
    delay(20); // 简单的去抖动
    if (digitalRead(TRIGGER_PIN) == TRIGGER_ACTIVE_LEVEL) {
      Serial.println("Button pressed! Starting broadcast...");
      
      // 开始广播
      pAdvertising->start();
      delay(1000); // 广播1秒钟
      
      // 停止广播
      pAdvertising->stop();
      
      Serial.println("Broadcast completed.");
      
      // 等待按钮释放
      while (digitalRead(TRIGGER_PIN) == TRIGGER_ACTIVE_LEVEL) {
        delay(10);
      }
    }
  }
  delay(10);
}