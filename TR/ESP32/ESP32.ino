#include <stdint.h>
#include <stdio.h>
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <stdlib.h>
#include "wifi_secrets.h"

// TR control link:
// Ubuntu --UDP/5000--> ESP32 --UART2/115200--> Mega 2560 RX1 (D19)
//
// Connect the MiniPC to this access point. Keep the IP and UDP port in sync
// with TR/Ubuntu26.04/ps2_wifi.py.
constexpr uint16_t UDP_PORT = 5000;
constexpr uint32_t CONTROL_TIMEOUT_MS = 300;
constexpr int UART_RX_PIN = 16; // Reserved; no Mega-to-ESP32 data is required.
constexpr int UART_TX_PIN = 17; // Connect to Mega RX1, digital pin 19.
constexpr uint32_t UART_BAUD = 115200;

const IPAddress AP_IP(192, 168, 1, 100);
const IPAddress AP_GATEWAY(192, 168, 1, 100);
const IPAddress AP_SUBNET(255, 255, 255, 0);

WiFiUDP udp;
char datagram[96];
uint32_t lastValidPacketMs = 0;
uint32_t lastStatusMs = 0;
bool haveControlPacket = false;
bool failsafeSent = false;
uint32_t acceptedPackets = 0;
uint32_t rejectedPackets = 0;

bool parseField(char *text, uint32_t maxValue, uint32_t &value) {
  if (text == nullptr || *text == '\0') {
    return false;
  }

  uint32_t parsed = 0;
  for (const char *p = text; *p != '\0'; ++p) {
    if (*p < '0' || *p > '9') {
      return false;
    }
    const uint8_t digit = static_cast<uint8_t>(*p - '0');
    if (parsed > (maxValue - digit) / 10U) {
      return false;
    }
    parsed = parsed * 10U + digit;
  }

  value = parsed;
  return true;
}

bool parseControlPacket(char *line, uint32_t fields[5]) {
  char *savePointer = nullptr;
  char *token = strtok_r(line, ",", &savePointer);

  for (uint8_t i = 0; i < 5; ++i) {
    const uint32_t maxValue = (i < 4) ? 255U : UINT32_MAX;
    if (token == nullptr || !parseField(token, maxValue, fields[i])) {
      return false;
    }
    token = strtok_r(nullptr, ",", &savePointer);
  }

  return token == nullptr;
}

void sendFailsafeStop() {
  static const char stopPacket[] = "128,128,128,128,0\n";
  Serial2.write(
      reinterpret_cast<const uint8_t *>(stopPacket),
      sizeof(stopPacket) - 1);
  failsafeSent = true;
  Serial.println("Failsafe stop forwarded to Mega.");
}

void receiveControlPacket() {
  const int packetSize = udp.parsePacket();
  if (packetSize <= 0) {
    return;
  }

  if (packetSize >= static_cast<int>(sizeof(datagram))) {
    while (udp.available() > 0) {
      udp.read();
    }
    ++rejectedPackets;
    return;
  }

  const int bytesRead = udp.read(
      reinterpret_cast<uint8_t *>(datagram),
      sizeof(datagram) - 1);
  if (bytesRead <= 0 || bytesRead != packetSize) {
    ++rejectedPackets;
    return;
  }
  datagram[bytesRead] = '\0';

  // Accept CR/LF from different terminal or controller implementations.
  int trimmedLength = bytesRead;
  while (trimmedLength > 0 &&
         (datagram[trimmedLength - 1] == '\n' ||
          datagram[trimmedLength - 1] == '\r')) {
    datagram[--trimmedLength] = '\0';
  }

  uint32_t fields[5] = {0, 0, 0, 0, 0};
  if (!parseControlPacket(datagram, fields)) {
    ++rejectedPackets;
    return;
  }

  char uartLine[48];
  const int lineLength = snprintf(
      uartLine,
      sizeof(uartLine),
      "%lu,%lu,%lu,%lu,%lu\n",
      static_cast<unsigned long>(fields[0]),
      static_cast<unsigned long>(fields[1]),
      static_cast<unsigned long>(fields[2]),
      static_cast<unsigned long>(fields[3]),
      static_cast<unsigned long>(fields[4]));

  if (lineLength <= 0 || lineLength >= static_cast<int>(sizeof(uartLine))) {
    ++rejectedPackets;
    return;
  }

  Serial2.write(
      reinterpret_cast<const uint8_t *>(uartLine),
      static_cast<size_t>(lineLength));
  lastValidPacketMs = millis();
  haveControlPacket = true;
  failsafeSent = false;
  ++acceptedPackets;
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  WiFi.mode(WIFI_AP);
  if (!WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET) ||
      !WiFi.softAP(TR_WIFI_SSID, TR_WIFI_PASSWORD)) {
    Serial.println("ERROR: could not start the TR Wi-Fi access point.");
    return;
  }

  if (udp.begin(UDP_PORT) != 1) {
    Serial.println("ERROR: could not bind the TR UDP control port.");
    return;
  }

  lastValidPacketMs = millis();
  lastStatusMs = millis();
  Serial.println();
  Serial.println("TR ESP32 UDP-to-UART bridge ready.");
  Serial.print("Wi-Fi: ");
  Serial.println(TR_WIFI_SSID);
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.softAPIP());
  Serial.print("UDP port: ");
  Serial.println(UDP_PORT);
  Serial.println("UART2 TX GPIO17 -> Mega RX1 D19 at 115200 baud.");
}

void loop() {
  receiveControlPacket();

  if (haveControlPacket &&
      !failsafeSent &&
      millis() - lastValidPacketMs > CONTROL_TIMEOUT_MS) {
    sendFailsafeStop();
  }

  if (millis() - lastStatusMs >= 5000) {
    lastStatusMs = millis();
    Serial.print("UDP accepted/rejected: ");
    Serial.print(acceptedPackets);
    Serial.print('/');
    Serial.println(rejectedPackets);
  }
}
