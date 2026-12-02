#pragma once

#include <stddef.h>
#include <stdint.h>

namespace thalos {
constexpr size_t kUartChunkBytes = 192;
constexpr uint32_t kUartFlushMs = 50;
constexpr size_t kUartHistorySlots = 128;

struct UartPacket {
  uint32_t sequence;
  uint32_t receivedAtMs;
  uint16_t size;
  uint8_t bytes[kUartChunkBytes];
};

// Conserva todos los bytes, incluso NUL, CR/LF y fragmentos UTF-8.
class UartChunkBuffer {
 public:
  bool append(uint8_t byte, uint32_t now) {
    if (used_ == kUartChunkBytes) return false;
    if (used_ == 0) startedAt_ = now;
    bytes_[used_++] = byte;
    return true;
  }
  bool ready() const {
    return used_ == kUartChunkBytes;
  }
  bool due(uint32_t now) const {
    return used_ > 0 && uint32_t(now - startedAt_) >= kUartFlushMs;
  }
  const uint8_t* data() const { return bytes_; }
  size_t size() const { return used_; }
  uint32_t startedAt() const { return startedAt_; }
  void clear() { used_ = 0; }
 private:
  uint8_t bytes_[kUartChunkBytes]{};
  size_t used_ = 0;
  uint32_t startedAt_ = 0;
};

inline size_t encodeBase64(const uint8_t* bytes, size_t size, char* output, size_t capacity) {
  static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const size_t encoded = ((size + 2) / 3) * 4;
  if (!output || capacity <= encoded || (size && !bytes)) return 0;
  size_t at = 0;
  for (size_t i = 0; i < size; i += 3) {
    const uint32_t a = bytes[i];
    const uint32_t b = i + 1 < size ? bytes[i + 1] : 0;
    const uint32_t c = i + 2 < size ? bytes[i + 2] : 0;
    const uint32_t value = (a << 16) | (b << 8) | c;
    output[at++] = alphabet[(value >> 18) & 63];
    output[at++] = alphabet[(value >> 12) & 63];
    output[at++] = i + 1 < size ? alphabet[(value >> 6) & 63] : '=';
    output[at++] = i + 2 < size ? alphabet[value & 63] : '=';
  }
  output[at] = '\0';
  return at;
}
}  // namespace thalos
