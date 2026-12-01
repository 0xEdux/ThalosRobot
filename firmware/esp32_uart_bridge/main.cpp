#include <Arduino.h>

namespace {
constexpr uint32_t kUsbBaudRate = 115200;
constexpr uint32_t kStmBaudRate = 115200;
constexpr int kStmRxPin = 16;  // STM32WBA55 PA2 (LPUART1_TX) -> ESP32 RX2.
constexpr int kUnusedTxPin = 17;  // Sin cable: esta prueba solo recibe del STM.
}

void setup() {
  Serial.setTxBufferSize(2048);
  Serial.begin(kUsbBaudRate, SERIAL_8N1);
  Serial2.setRxBufferSize(4096);
  Serial2.begin(kStmBaudRate, SERIAL_8N1, kStmRxPin, kUnusedTxPin);
}

void loop() {
  uint8_t buffer[128];
  size_t count = 0;
  while (count < sizeof(buffer) && Serial2.available() > 0) {
    const int value = Serial2.read();
    if (value < 0) break;
    buffer[count++] = static_cast<uint8_t>(value);
  }
  // Reenvio directo: sin parser termico, filtros, prefijos ni conversiones.
  if (count > 0) Serial.write(buffer, count);
}
