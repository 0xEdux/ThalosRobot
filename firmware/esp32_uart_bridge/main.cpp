#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <esp_random.h>
#include <sys/time.h>

#include "thalos_config.h"
#include "UartTransport.h"
#include "FirebaseSession.h"

#if !CONFIG_IDF_TARGET_ESP32C6
#error "Este firmware es exclusivamente para ESP32-C6."
#endif
#ifndef THALOS_STM_RX_PIN
#define THALOS_STM_RX_PIN 17
#endif
#if THALOS_STM_RX_PIN == 17 && !ARDUINO_USB_CDC_ON_BOOT
#error "GPIO17 requiere el entorno esp32c6_gpio17_usb y el USB ESP32C6."
#endif

namespace {
constexpr uint32_t kBaudRate = 115200;
constexpr int kStmRxPin = THALOS_STM_RX_PIN;
constexpr int kUnusedTxPin = 7;  // Este puente solo recibe del STM32.
constexpr uint32_t kQueuePackets = 64;
constexpr size_t kBatchPackets = 16;
constexpr uint32_t kPublishIntervalMs = 100;
constexpr uint32_t kHeartbeatIntervalMs = 10000;
constexpr int64_t kMinimumClockMs = 1700000000000LL;

HardwareSerial StmSerial(1);
auto& Console = Serial;
QueueHandle_t packets = nullptr;
thalos::UartChunkBuffer buffer;
char bootSession[17]{};
portMUX_TYPE statsMux = portMUX_INITIALIZER_UNLOCKED;

struct Statistics {
  uint32_t receivedBytes = 0;
  uint32_t publishedBytes = 0;
  uint32_t firebaseConfirmations = 0;
  uint32_t droppedBytes = 0;
  uint32_t uartErrors = 0;
  uint32_t lastSequence = 0;
  uint32_t lastRxMs = 0;
};
Statistics statistics;

Statistics readStatistics() {
  portENTER_CRITICAL(&statsMux);
  const Statistics snapshot = statistics;
  portEXIT_CRITICAL(&statsMux);
  return snapshot;
}

// LED RGB integrado (GPIO8): amarillo buscando WiFi, azul conectado y
// verde al confirmar un envio de datos o un latido en Firebase. Solo loop escribe al LED.
void updateStatusLed(uint32_t now) {
  static uint32_t lastUpdateMs = 0;
  static uint32_t lastFirebaseConfirmations = 0;
  static uint32_t lastSuccessPulseMs = 0;
  static bool successPulse = false;
  static uint8_t previousColor = 255;
  if (uint32_t(now - lastUpdateMs) < 20) return;
  lastUpdateMs = now;

  const uint32_t confirmations = readStatistics().firebaseConfirmations;
  if (confirmations != lastFirebaseConfirmations) {
    lastFirebaseConfirmations = confirmations;
    // Limita los destellos para que sigan siendo visibles con trafico continuo.
    if (uint32_t(now - lastSuccessPulseMs) >= 300) {
      lastSuccessPulseMs = now;
      successPulse = true;
    }
  }
  if (successPulse && uint32_t(now - lastSuccessPulseMs) >= 120) successPulse = false;

  uint8_t color = 0;  // Apagado entre destellos.
  if (WiFi.status() != WL_CONNECTED) {
    successPulse = false;
    if (now % 1000 < 120) color = 1;  // Amarillo: buscando red.
  } else if (successPulse) {
    color = 3;  // Verde: Firebase confirmo un envio.
  } else if (now % 1000 < 120) {
    color = 2;  // Azul: WiFi conectado.
  }
  if (color == previousColor) return;
  previousColor = color;
  constexpr uint8_t brightness = 24;
  rgbLedWrite(RGB_BUILTIN, color == 1 ? brightness : 0,
              color == 1 || color == 3 ? brightness : 0, color == 2 ? brightness : 0);
}

int64_t unixMilliseconds() {
  timeval value;
  gettimeofday(&value, nullptr);
  const int64_t ms = int64_t(value.tv_sec) * 1000 + value.tv_usec / 1000;
  return ms >= kMinimumClockMs ? ms : 0;
}

void flushUart() {
  if (!buffer.size()) return;
  thalos::UartPacket packet{};
  packet.size = static_cast<uint16_t>(buffer.size());
  packet.receivedAtMs = buffer.startedAt();
  memcpy(packet.bytes, buffer.data(), packet.size);
  portENTER_CRITICAL(&statsMux);
  packet.sequence = ++statistics.lastSequence;
  portEXIT_CRITICAL(&statsMux);
  if (!packets || xQueueSend(packets, &packet, 0) != pdTRUE) {
    portENTER_CRITICAL(&statsMux);
    statistics.droppedBytes += packet.size;
    portEXIT_CRITICAL(&statsMux);
  }
  // La falta de un monitor USB no debe detener la recepcion UART.
  if (Console) Console.write(packet.bytes, packet.size);
  buffer.clear();
}

void uploadTask(void*) {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(kWifiSsid, kWifiPassword);
  Console.println("[ESP] WiFi: conectando...");
  FirebaseSession session;
  WiFiClientSecure client;
  HTTPClient http;
  configureHttps(client, http);
  http.setReuse(true);
  thalos::UartPacket batch[kBatchPackets]{};
  size_t batchCount = 0;
  uint32_t lastAttempt = 0;
  uint32_t lastHeartbeat = 0;
  uint32_t heartbeatSequence = 0;
  bool heartbeatConfirmed = false;
  uint32_t lastWifiTry = millis();
  uint32_t lastLog = 0;
  uint32_t retryDelay = kPublishIntervalMs;
  bool wifiWasConnected = false;
  bool clockRequested = false;

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10));
    uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
      if (wifiWasConnected) {
        Console.println("[ESP] WiFi: sin conexion; UART sigue recibiendo.");
        http.end();
        client.stop();
      }
      wifiWasConnected = false;
      if (uint32_t(now - lastWifiTry) >= 15000) {
        lastWifiTry = now;
        WiFi.disconnect();
        WiFi.begin(kWifiSsid, kWifiPassword);
      }
      continue;
    }
    if (!wifiWasConnected) {
      wifiWasConnected = true;
      retryDelay = kPublishIntervalMs;
      Console.println("[ESP] WiFi: conectado.");
    }
    if (!clockRequested) {
      configTime(0, 0, "time.google.com", "pool.ntp.org", "time.cloudflare.com");
      clockRequested = true;
    }
    if (!unixMilliseconds()) {
      if (uint32_t(now - lastLog) >= 15000) {
        lastLog = now;
        Console.println("[ESP] Esperando hora para HTTPS; UART sigue recibiendo.");
      }
      continue;
    }
    if (uint32_t(now - lastAttempt) < retryDelay) continue;
    // Agrupa varios bloques en una peticion sin retirar el lote hasta confirmar el envio.
    if (batchCount == 0) {
      while (batchCount < kBatchPackets &&
             xQueueReceive(packets, &batch[batchCount], 0) == pdTRUE) ++batchCount;
    }
    const bool heartbeatDue = !heartbeatConfirmed || uint32_t(now - lastHeartbeat) >= kHeartbeatIntervalMs;
    if (batchCount == 0 && !heartbeatDue) continue;
    lastAttempt = now;
    if (session.needsAuthentication()) client.stop();
    if (!session.ready()) {
      retryDelay = min(uint32_t(30000), max(uint32_t(5000), retryDelay * 2));
      continue;
    }
    const Statistics snapshot = readStatistics();
    now = millis();
    const int64_t clock = unixMilliseconds();
    JsonDocument patch;
    auto status = patch["status"].to<JsonObject>();
    status["lastSeenAt"][".sv"] = "timestamp";
    status["firmware"] = "thalos-c6-uart-wifi/1.1";
    status["wifiRssiDbm"] = WiFi.RSSI();

    // Se envia tambien sin datos del STM32. El reloj de este latido solo avanza
    // al confirmarlo Firebase; los envios UART no posponen el siguiente latido.
    if (heartbeatDue) {
      auto heartbeat = patch["uart/heartbeat"].to<JsonObject>();
      heartbeat["session"] = bootSession;
      heartbeat["sequence"] = heartbeatSequence + 1;
      heartbeat["updatedAt"][".sv"] = "timestamp";
      heartbeat["message"] = "ESP32-C6 comunicada con Firebase";
    }

    uint32_t sendingBytes = 0;
    for (size_t i = 0; i < batchCount; ++i) {
      const auto& packet = batch[i];
      char encoded[257];
      thalos::encodeBase64(packet.bytes, packet.size, encoded, sizeof(encoded));
      const String path = String("uart/chunks/") + String(packet.sequence % thalos::kUartHistorySlots);
      auto chunk = patch[path].to<JsonObject>();
      chunk["session"] = bootSession;
      chunk["sequence"] = packet.sequence;
      chunk["encoding"] = "base64";
      chunk["data"] = String(encoded);
      chunk["byteLength"] = packet.size;
      chunk["receivedAt"] = clock - uint32_t(now - packet.receivedAtMs);
      sendingBytes += packet.size;
    }
    auto uart = patch["uart/status"].to<JsonObject>();
    uart["updatedAt"][".sv"] = "timestamp";
    uart["session"] = bootSession;
    uart["receivedBytes"] = snapshot.receivedBytes;
    uart["publishedBytes"] = snapshot.publishedBytes + sendingBytes;
    uart["droppedBytes"] = snapshot.droppedBytes;
    uart["uartErrors"] = snapshot.uartErrors;
    uart["lastSequence"] = snapshot.lastSequence;
    uart["queueDepth"] = uxQueueMessagesWaiting(packets);
    uart["lastReceivedAt"] = snapshot.receivedBytes
        ? clock - uint32_t(now - snapshot.lastRxMs) : int64_t(0);

    String payload;
    serializeJson(patch, payload);
    const String url = String(kFirebaseDatabaseUrl) + "/telemetry/devices/" + kDeviceId +
                       ".json?print=silent&auth=" + encodeQuery(session.idToken());
    if (!http.begin(client, url)) {
      retryDelay = 5000;
      continue;
    }
    http.addHeader("Content-Type", "application/json");
    const int code = http.PATCH(payload);
    if (code == HTTP_CODE_OK || code == HTTP_CODE_NO_CONTENT) {
      portENTER_CRITICAL(&statsMux);
      statistics.publishedBytes += sendingBytes;
      ++statistics.firebaseConfirmations;
      portEXIT_CRITICAL(&statsMux);
      batchCount = 0;
      const uint32_t confirmedAt = millis();
      if (heartbeatDue) {
        heartbeatConfirmed = true;
        lastHeartbeat = confirmedAt;
        ++heartbeatSequence;
        Console.printf("[ESP] Latido #%lu confirmado por Firebase | RX STM=%lu bytes | enviados=%lu bytes\r\n",
                       static_cast<unsigned long>(heartbeatSequence),
                       static_cast<unsigned long>(snapshot.receivedBytes),
                       static_cast<unsigned long>(snapshot.publishedBytes + sendingBytes));
      }
      retryDelay = kPublishIntervalMs;
      if (uint32_t(confirmedAt - lastLog) >= 5000) {
        lastLog = confirmedAt;
        Console.printf("[ESP] Firebase OK | enviados=%lu bytes | descartados=%lu | errores UART=%lu\r\n",
                       static_cast<unsigned long>(snapshot.publishedBytes + sendingBytes),
                       static_cast<unsigned long>(snapshot.droppedBytes),
                       static_cast<unsigned long>(snapshot.uartErrors));
      }
    } else {
      const String response = code > 0 ? http.getString() : String();
      if (code == 401 && (response.indexOf("expired") >= 0 || response.indexOf("Invalid auth") >= 0))
        session.expireToken();
      if (code == 401 && response.indexOf("Permission denied") >= 0) {
        Console.println("[ESP] Firebase: PERMISO DENEGADO. Publica las reglas actualizadas de uart/heartbeat y verifica el UID.");
      } else if (code < 0) {
        Console.printf("[ESP] Firebase: fallo de transporte (%d): %s\r\n", code, HTTPClient::errorToString(code).c_str());
      } else {
        Console.printf("[ESP] Firebase: envio pendiente (HTTP %d); revisar red/reglas.\r\n", code);
      }
      retryDelay = min(uint32_t(30000), max(uint32_t(1000), retryDelay * 2));
    }
    http.end();
  }
}
}  // namespace

void setup() {
  rgbLedWrite(RGB_BUILTIN, 0, 0, 0);
#if ARDUINO_USB_CDC_ON_BOOT
  Console.begin(kBaudRate);
#else
  Console.begin(kBaudRate, SERIAL_8N1, 17, 16);
#endif
  snprintf(bootSession, sizeof(bootSession), "%08lx%08lx",
           static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()));
  packets = xQueueCreate(kQueuePackets, sizeof(thalos::UartPacket));
  StmSerial.setRxBufferSize(8192);
  StmSerial.onReceiveError([](hardwareSerial_error_t) {
    portENTER_CRITICAL(&statsMux);
    ++statistics.uartErrors;
    portEXIT_CRITICAL(&statsMux);
  });
  StmSerial.begin(kBaudRate, SERIAL_8N1, kStmRxPin, kUnusedTxPin);
  Console.printf("[ESP] Puente UART -> WiFi listo | RX GPIO%d | 115200 8N1\r\n", kStmRxPin);
  if (!packets) {
    Console.println("[ESP] Error: memoria insuficiente para la cola WiFi.");
    return;
  }
  if (!kThalosConfigReady) {
    Console.println("[ESP] Compilacion de comprobacion: WiFi desactivado.");
    return;
  }
  // xTaskCreate tambien funciona en la C6, que tiene un unico nucleo principal.
  if (xTaskCreate(uploadTask, "uart-wifi", 16384, nullptr, 1, nullptr) != pdPASS)
    Console.println("[ESP] No se pudo iniciar la tarea WiFi; UART sigue por USB.");
}

void loop() {
  size_t read = 0;
  while (read < 2048 && StmSerial.available() > 0) {
    const int value = StmSerial.read();
    if (value < 0) break;
    const uint32_t now = millis();
    if (!buffer.append(static_cast<uint8_t>(value), now)) {
      flushUart();
      buffer.append(static_cast<uint8_t>(value), now);
    }
    portENTER_CRITICAL(&statsMux);
    ++statistics.receivedBytes;
    statistics.lastRxMs = now;
    portEXIT_CRITICAL(&statsMux);
    if (buffer.ready()) flushUart();
    ++read;
  }
  if (buffer.due(millis())) flushUart();
  static uint32_t lastHelloMs = 0;
  const uint32_t now = millis();
  updateStatusLed(now);
  if (uint32_t(now - lastHelloMs) >= 1000U) {
    lastHelloMs = now;
    Console.println("[ESP] hola");
  }
  delay(1);
}
