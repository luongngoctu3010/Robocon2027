#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// Connect to lab Wi-Fi router first (STA); fall back to a distinct AP if
// the router is absent (e.g. at competition venue) so SSIDs never collide.
#define TR_WIFI_SSID "FABLAB821823M"
#define TR_WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define TR_FALLBACK_AP_SSID "TR_ROBOCON2027"

// Ubuntu --UDP/5000--> ESP32 --GPIO17/UART2--> Mega RX2 (D17)
constexpr uint16_t UDP_PORT = 5000;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
constexpr uint32_t CONTROL_TIMEOUT_MS = 300;
constexpr uint32_t SERIAL_PRINT_INTERVAL_MS = 200;
constexpr uint32_t REJECT_PRINT_INTERVAL_MS = 500;
constexpr int UART_RX_PIN = 16;  // Reserved; no Mega-to-ESP32 data required.
constexpr int UART_TX_PIN = 17;  // Connect to Mega D17 (RX2).
constexpr uint32_t UART_BAUD = 115200;

const IPAddress ESP32_IP(192, 168, 1, 100);
const IPAddress STA_GATEWAY(192, 168, 1, 1);
const IPAddress NET_SUBNET(255, 255, 255, 0);

WiFiUDP udp;
char datagram[96];
uint32_t lastValidPacketMs = 0;
uint32_t lastStatusMs = 0;
uint32_t lastSerialPrintMs = 0;
uint32_t lastRejectPrintMs = 0;
uint32_t lastPrintedFields[5] = {0, 0, 0, 0, 0};
bool hasPrintedPacket = false;
bool bridgeReady = false;
bool usingStationMode = false;
bool haveControlPacket = false;
bool failsafeSent = false;
uint8_t lastStaDisconnectReason = 0;
uint32_t acceptedPackets = 0;
uint32_t rejectedPackets = 0;

bool parseUnsignedField(const char *text, uint32_t maxValue, uint32_t &value) {
  if (text == nullptr || *text == '\0') {
    return false;
  }

  uint32_t parsed = 0;
  for (const char *p = text; *p != '\0'; ++p) {
    if (*p < '0' || *p > '9') {
      return false;
    }

    const uint32_t digit = static_cast<uint32_t>(*p - '0');
    if (parsed > (maxValue - digit) / 10U) {
      return false;
    }
    parsed = parsed * 10U + digit;
  }

  value = parsed;
  return true;
}

void printControlFields(const uint32_t fields[5], bool force) {
  const uint32_t now = millis();
  const bool changed = !hasPrintedPacket ||
                       fields[0] != lastPrintedFields[0] ||
                       fields[1] != lastPrintedFields[1] ||
                       fields[2] != lastPrintedFields[2] ||
                       fields[3] != lastPrintedFields[3] ||
                       fields[4] != lastPrintedFields[4];
  const bool buttonChanged =
      !hasPrintedPacket || fields[4] != lastPrintedFields[4];
  const bool isNeutral = fields[0] == 127U && fields[1] == 127U &&
                         fields[2] == 127U && fields[3] == 127U;
  const bool wasNeutral = hasPrintedPacket &&
                          lastPrintedFields[0] == 127U &&
                          lastPrintedFields[1] == 127U &&
                          lastPrintedFields[2] == 127U &&
                          lastPrintedFields[3] == 127U;
  const bool intervalElapsed =
      (now - lastSerialPrintMs >= SERIAL_PRINT_INTERVAL_MS);

  // Print immediately on button changes or return to neutral; rate-limit
  // continuous stick sweeps so USB Serial never stalls UDP/UART forwarding.
  if (!force && !buttonChanged && !(isNeutral && !wasNeutral) &&
      !(changed && (now - lastSerialPrintMs >= 50U)) && !intervalElapsed) {
    return;
  }

  char serialLine[48];
  const int len = snprintf(
      serialLine, sizeof(serialLine), "(%lu,%lu,%lu,%lu,%lu)\n",
      static_cast<unsigned long>(fields[0]),
      static_cast<unsigned long>(fields[1]),
      static_cast<unsigned long>(fields[2]),
      static_cast<unsigned long>(fields[3]),
      static_cast<unsigned long>(fields[4]));
  if (len > 0 && len < static_cast<int>(sizeof(serialLine))) {
    Serial.write(reinterpret_cast<const uint8_t *>(serialLine),
                 static_cast<size_t>(len));
  }

  for (uint8_t i = 0; i < 5; ++i) {
    lastPrintedFields[i] = fields[i];
  }
  hasPrintedPacket = true;
  lastSerialPrintMs = now;
}

// Accept exactly LX,LY,RX,RY,BUTTONS. Reject empty/extra fields.
bool parseControlPacket(char *line, uint32_t fields[5]) {
  if (line == nullptr || *line == '\0') {
    return false;
  }

  char *fieldStart = line;
  for (uint8_t i = 0; i < 5; ++i) {
    char *comma = strchr(fieldStart, ',');
    if (i < 4) {
      if (comma == nullptr) {
        return false;
      }
      *comma = '\0';
    } else if (comma != nullptr) {
      return false;
    }

    const uint32_t maxValue = 255U;
    if (!parseUnsignedField(fieldStart, maxValue, fields[i])) {
      return false;
    }

    if (i < 4) {
      fieldStart = comma + 1;
    }
  }

  // Fifth field is a valve bitmask: upper 1/2, middle 8/16, lower 64/128.
  constexpr uint32_t ALLOWED_VALVE_MASK = 1U | 2U | 8U | 16U | 64U | 128U;
  if ((fields[4] & ~ALLOWED_VALVE_MASK) != 0U) {
    return false;
  }
  return true;
}

void sendFailsafeStop() {
  static const char stopPacket[] = "127,127,127,127,0\n";
  static const uint32_t stopFields[5] = {127U, 127U, 127U, 127U, 0U};
  Serial2.write(reinterpret_cast<const uint8_t *>(stopPacket),
                sizeof(stopPacket) - 1);
  Serial2.flush();
  failsafeSent = true;
  printControlFields(stopFields, true);
}

void receiveControlPacket() {
  for (uint8_t processed = 0; processed < 4; ++processed) {
    const int packetSize = udp.parsePacket();
    if (packetSize <= 0) {
      return;
    }

    if (packetSize >= static_cast<int>(sizeof(datagram))) {
      while (udp.available() > 0) {
        udp.read();
      }
      ++rejectedPackets;
      continue;
    }

    const int bytesRead = udp.read(reinterpret_cast<uint8_t *>(datagram),
                                   sizeof(datagram) - 1);
    if (bytesRead <= 0 || bytesRead != packetSize) {
      ++rejectedPackets;
      continue;
    }
    datagram[bytesRead] = '\0';

    int length = bytesRead;
    while (length > 0 &&
           (datagram[length - 1] == '\n' || datagram[length - 1] == '\r')) {
      datagram[--length] = '\0';
    }

    uint32_t fields[5] = {0, 0, 0, 0, 0};
    if (!parseControlPacket(datagram, fields)) {
      ++rejectedPackets;
      const uint32_t now = millis();
      if (now - lastRejectPrintMs >= REJECT_PRINT_INTERVAL_MS) {
        lastRejectPrintMs = now;
        Serial.println("[UDP REJECTED] Invalid packet format or range.");
      }
      continue;
    }

    char uartLine[48];
    const int lineLength = snprintf(
        uartLine, sizeof(uartLine), "%lu,%lu,%lu,%lu,%lu\n",
        static_cast<unsigned long>(fields[0]),
        static_cast<unsigned long>(fields[1]),
        static_cast<unsigned long>(fields[2]),
        static_cast<unsigned long>(fields[3]),
        static_cast<unsigned long>(fields[4]));

    if (lineLength <= 0 || lineLength >= static_cast<int>(sizeof(uartLine))) {
      ++rejectedPackets;
      continue;
    }

    Serial2.write(reinterpret_cast<const uint8_t *>(uartLine),
                  static_cast<size_t>(lineLength));
    printControlFields(fields, false);

    lastValidPacketMs = millis();
    haveControlPacket = true;
    failsafeSent = false;
    ++acceptedPackets;
  }
}

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    lastStaDisconnectReason = info.wifi_sta_disconnected.reason;
  }
}

bool startWiFiStation() {
  lastStaDisconnectReason = 0;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setMinSecurity(WIFI_AUTH_WPA_PSK);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);

  if (!WiFi.config(ESP32_IP, STA_GATEWAY, NET_SUBNET, STA_GATEWAY)) {
    Serial.println("WARNING: could not configure static STA IP.");
    return false;
  }

  Serial.print("Connecting to Wi-Fi ");
  Serial.print(TR_WIFI_SSID);
  WiFi.begin(TR_WIFI_SSID, TR_WIFI_PASSWORD);

  const uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED &&
         millis() - startMs < WIFI_CONNECT_TIMEOUT_MS) {
    delay(200);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    usingStationMode = true;
    Serial.print("Wi-Fi connected (STA): ");
    Serial.println(TR_WIFI_SSID);
    Serial.print("ESP32 IP: ");
    Serial.println(WiFi.localIP());
    return true;
  }

  Serial.print("Router STA failed (reason=");
  Serial.print(lastStaDisconnectReason);
  if (lastStaDisconnectReason != 0) {
    Serial.print(' ');
    Serial.print(WiFi.STA.disconnectReasonName(
        static_cast<wifi_err_reason_t>(lastStaDisconnectReason)));
  }
  Serial.println("); switching to dedicated ESP32 AP.");
  WiFi.disconnect(true);
  return false;
}

bool startFallbackAP() {
  usingStationMode = false;
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  if (!WiFi.softAPConfig(ESP32_IP, ESP32_IP, NET_SUBNET)) {
    Serial.println("ERROR: could not configure fallback TR Wi-Fi AP.");
    return false;
  }

  if (!WiFi.softAP(TR_FALLBACK_AP_SSID, TR_WIFI_PASSWORD)) {
    Serial.println("ERROR: could not start fallback TR Wi-Fi AP.");
    return false;
  }

  Serial.print("Wi-Fi AP ready. Connect laptop to SSID: ");
  Serial.println(TR_FALLBACK_AP_SSID);
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.softAPIP());
  return true;
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  WiFi.persistent(false);
  WiFi.onEvent(onWiFiEvent);
  Serial.println();

  if (!startWiFiStation() && !startFallbackAP()) {
    return;
  }

  if (udp.begin(UDP_PORT) != 1) {
    Serial.println("ERROR: could not bind the TR UDP control port.");
    if (!usingStationMode) {
      WiFi.softAPdisconnect(true);
    }
    return;
  }

  bridgeReady = true;
  lastValidPacketMs = millis();
  lastStatusMs = millis();

  Serial.println("TR ESP32 UDP-to-UART bridge ready.");
  Serial.print("UDP port: ");
  Serial.println(UDP_PORT);
  Serial.println("UART2 TX GPIO17 -> Mega RX2 D17 at 115200 baud.");
}

void loop() {
  if (!bridgeReady) {
    delay(100);
    return;
  }

  if (usingStationMode && WiFi.status() != WL_CONNECTED) {
    if (haveControlPacket && !failsafeSent) {
      sendFailsafeStop();
    }
    if (millis() - lastStatusMs >= 5000) {
      lastStatusMs = millis();
      Serial.println("Reconnecting to Wi-Fi...");
    }
    delay(50);
    return;
  }

  receiveControlPacket();

  if (haveControlPacket && !failsafeSent &&
      millis() - lastValidPacketMs > CONTROL_TIMEOUT_MS) {
    sendFailsafeStop();
  }

  if (millis() - lastStatusMs >= 5000) {
    lastStatusMs = millis();
    if (!haveControlPacket || failsafeSent) {
      Serial.print("Waiting UDP on ");
      if (usingStationMode) {
        Serial.print("STA [");
        Serial.print(TR_WIFI_SSID);
        Serial.print("] IP ");
        Serial.print(WiFi.localIP());
      } else {
        Serial.print("AP [");
        Serial.print(TR_FALLBACK_AP_SSID);
        Serial.print("] (pass: ");
        Serial.print(TR_WIFI_PASSWORD);
        Serial.print(") IP ");
        Serial.print(WiFi.softAPIP());
      }
      Serial.print(" (accepted/rejected=");
      Serial.print(acceptedPackets);
      Serial.print('/');
      Serial.print(rejectedPackets);
      Serial.println(')');
    }
  }
}
