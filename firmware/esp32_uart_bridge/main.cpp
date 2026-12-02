#include <Arduino.h>

#if !CONFIG_IDF_TARGET_ESP32C6
#error "Este firmware es exclusivamente para ESP32-C6."
#endif

#ifndef THALOS_STM_RX_PIN
#define THALOS_STM_RX_PIN 6
#endif

#if THALOS_STM_RX_PIN == 17 && !ARDUINO_USB_CDC_ON_BOOT
#error "Para GPIO17 usa el entorno esp32c6_gpio17_usb y el conector USB ESP32C6."
#endif

namespace {
constexpr uint32_t kBaudRate = 115200;
constexpr int kStmRxPin = THALOS_STM_RX_PIN;  // Entrada desde STM32 PB12 (USART1_TX).
constexpr int kUnusedTxPin = 7;  // Sin cable: el puente solo recibe del STM.
HardwareSerial StmSerial(1);  // UART1 se enruta al GPIO seleccionado.
auto &Console = Serial;  // CH343 en la prueba GPIO6; USB nativo en la prueba GPIO17.
#if ARDUINO_USB_CDC_ON_BOOT
constexpr const char *kConsoleName = "nativo ESP32C6";
#else
constexpr const char *kConsoleName = "CH343";
#endif
}

void setup() {
#if ARDUINO_USB_CDC_ON_BOOT
  // USB Serial/JTAG usa GPIO12/13; UART0 no se inicia como consola.
  Console.begin(kBaudRate);
#else
  // UART0 usa GPIO17 RX / GPIO16 TX, conectados al adaptador USB CH343.
  Console.begin(kBaudRate, SERIAL_8N1, 17, 16);
#endif
  StmSerial.setRxBufferSize(4096);
  StmSerial.begin(kBaudRate, SERIAL_8N1, kStmRxPin, kUnusedTxPin);
  Console.printf("[ESP] Puente UART listo | STM RX GPIO%d | 115200 8N1 | USB %s\r\n",
                 kStmRxPin, kConsoleName);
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
  if (count > 0) Console.write(buffer, count);

  // Mensaje local de la ESP; millis() permite seguir recibiendo del STM.
  const uint32_t now = millis();
  if (now - lastHelloMs >= 1000U) {
    lastHelloMs = now;
    Console.println("[ESP] hola");
  }
}
