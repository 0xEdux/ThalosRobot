#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include "thalos_config.h"
#include "GoogleRoots.h"

String encodeQuery(const String& input) {
  const char hex[] = "0123456789ABCDEF";
  String output;
  output.reserve(input.length() * 3);
  for (size_t i = 0; i < input.length(); ++i) {
    const uint8_t c = static_cast<uint8_t>(input[i]);
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~') {
      output += char(c);
    } else {
      output += '%'; output += hex[c >> 4]; output += hex[c & 15];
    }
  }
  return output;
}

void configureHttps(WiFiClientSecure& client, HTTPClient& http) {
  client.setCACert(kGoogleRoots);
  client.setHandshakeTimeout(6);
  http.setConnectTimeout(5000);
  http.setTimeout(5000);
  // Las peticiones tienen un tiempo límite; cada reintento toma una muestra nueva.
  http.setReuse(false);
}

class FirebaseSession {
 public:
  bool needsAuthentication() const {
    return !idToken_.length() || uint32_t(millis() - obtainedAt_) >= validForMs_;
  }

  bool ready() {
    return !needsAuthentication() || signInOrRefresh();
  }

  const String& idToken() const { return idToken_; }

  void expireToken() { idToken_ = ""; }

 private:
  String idToken_;
  String refreshToken_;
  uint32_t obtainedAt_ = 0;
  uint32_t validForMs_ = 0;

  bool signInOrRefresh() {
    const bool refreshing = refreshToken_.length() > 0;
    const String url = refreshing
        ? String("https://securetoken.googleapis.com/v1/token?key=") + kFirebaseApiKey
        : String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=") + kFirebaseApiKey;
    String body;
    if (refreshing) {
      body = "grant_type=refresh_token&refresh_token=" + encodeQuery(refreshToken_);
    } else {
      JsonDocument credentials;
      credentials["email"] = kFirebaseEmail;
      credentials["password"] = kFirebasePassword;
      credentials["returnSecureToken"] = true;
      serializeJson(credentials, body);
    }
    WiFiClientSecure client;
    HTTPClient http;
    configureHttps(client, http);
    if (!http.begin(client, url)) return false;
    http.addHeader("Content-Type", refreshing ? "application/x-www-form-urlencoded" : "application/json");
    const int code = http.POST(body);
    // Nunca imprimir la URL de la petición, el cuerpo de respuesta, el correo, la contraseña ni los tokens.
    body = "";
    if (code != HTTP_CODE_OK) {
      Serial.printf("Firebase: acceso no completado (HTTP %d). Revisar cuenta, red y hora.\n", code);
      if (refreshing && code == HTTP_CODE_BAD_REQUEST) refreshToken_ = "";
      http.end();
      return false;
    }
    JsonDocument result;
    const auto error = deserializeJson(result, http.getString());
    http.end();
    if (error) {
      Serial.println("Firebase: respuesta de acceso incompleta.");
      return false;
    }
    const char* uid = result[refreshing ? "user_id" : "localId"] | "";
    const char* token = result[refreshing ? "id_token" : "idToken"] | "";
    const char* refresh = result[refreshing ? "refresh_token" : "refreshToken"] | "";
    const uint32_t seconds = String(result[refreshing ? "expires_in" : "expiresIn"] | "0").toInt();
    if (String(uid) != kFirebaseExpectedUid || !token[0] || !refresh[0] || seconds <= 60 || seconds > 86400) {
      Serial.println("Firebase: cuenta o respuesta inesperada. Verifica el UID configurado.");
      idToken_ = ""; refreshToken_ = "";
      return false;
    }
    idToken_ = token;
    refreshToken_ = refresh;
    obtainedAt_ = millis();
    validForMs_ = (seconds - 60) * 1000;
    Serial.println(refreshing ? "Firebase: sesion renovada." : "Firebase: cuenta de la ESP32 autenticada.");
    return true;
  }
};

