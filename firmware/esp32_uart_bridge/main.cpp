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
  // UART0 usa GPIO17 RX / GPIO16 TX, conectados al adaptador USB CH343.
  Serial0.begin(kBaudRate, SERIAL_8N1, 17, 16);
  StmSerial.setRxBufferSize(4096);
  StmSerial.begin(kBaudRate, SERIAL_8N1, kStmRxPin, kUnusedTxPin);
  Serial0.println("[ESP] Puente UART listo | STM RX GPIO6 | 115200 8N1 | USB CH343");
}

void loop() {
  static uint32_t lastHelloMs = 0;
  uint8_t buffer[128];
  size_t count = 0;
  while (count < sizeof(buffer) && StmSerial.available() > 0) {
    const int value = StmSerial.read();
    if (value < 0) break;
    buffer[count++] = static_cast<uint8_t>(value);
  }
  // Despues del aviso de inicio, reenvia los bytes del STM sin modificarlos.
  if (count > 0) Serial0.write(buffer, count);

  // Mensaje local de la ESP; millis() permite seguir recibiendo del STM.
  const uint32_t now = millis();
  if (now - lastHelloMs >= 1000U) {
    lastHelloMs = now;
    Serial0.println("[ESP] hola");
  }
}
