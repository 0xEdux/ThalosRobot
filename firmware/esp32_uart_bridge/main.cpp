#include <Arduino.h>

#if !CONFIG_IDF_TARGET_ESP32C6
#error "Este firmware es exclusivamente para ESP32-C6."
#endif

namespace {
constexpr uint32_t kBaudRate = 115200;
constexpr int kStmRxPin = 6;  // STM32 PB12 (USART1_TX) -> ESP32-C6 GPIO6.
constexpr int kUnusedTxPin = 7;  // Sin cable: el puente solo recibe del STM.
HardwareSerial StmSerial(1);  // UART1; GPIO16/17 quedan fuera del enlace al STM.
}

void setup() {
  // Serial es el USB Serial/JTAG nativo del conector ESP32C6.
  Serial.begin(kBaudRate);
  StmSerial.setRxBufferSize(4096);
  StmSerial.begin(kBaudRate, SERIAL_8N1, kStmRxPin, kUnusedTxPin);
}

void loop() {
  uint8_t buffer[128];
  size_t count = 0;
  while (count < sizeof(buffer) && StmSerial.available() > 0) {
    const int value = StmSerial.read();
    if (value < 0) break;
    buffer[count++] = static_cast<uint8_t>(value);
  }
  // Copia todos los bytes recibidos, sin interpretar ni agregar mensajes.
  if (count > 0) Serial.write(buffer, count);
}
