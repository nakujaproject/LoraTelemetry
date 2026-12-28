#include <Arduino.h>

// XBee text transceiver, TX end (API mode without escapes, AP=1).
// Works with XBees that use the standard API frames (XR 868, 900HP, ...), but
// both ends of a link must use the same frequency band and network settings.
// Type a line in the serial monitor and press Enter to broadcast it.
// The baud rate is detected at startup. If the XBee is not in AP=1 it is
// switched until its next power cycle; nothing is saved to the XBee.

constexpr uint8_t LED_PIN = 2;          // Onboard LED, toggles on each received message
constexpr uint8_t XBEE_RX_PIN = 16;     // ESP32 RX2 <- XBee pin 2 (DOUT)
constexpr uint8_t XBEE_TX_PIN = 17;     // ESP32 TX2 -> XBee pin 3 (DIN)
constexpr uint32_t PC_BAUD = 115200;
constexpr uint32_t XBEE_BAUDS[] = {115200, 9600, 57600, 38400, 19200, 230400};  // Tried in order
constexpr size_t MAX_TEXT = 200;        // 900HP payload limit is 256 bytes
constexpr size_t MAX_FRAME = 300;
constexpr uint64_t DESTINATION = 0x000000000000FFFFULL;  // Broadcast

// API frame types
constexpr uint8_t AT_COMMAND = 0x08;
constexpr uint8_t TX_REQUEST = 0x10;
constexpr uint8_t AT_RESPONSE = 0x88;
constexpr uint8_t TX_STATUS = 0x8B;
constexpr uint8_t RX_PACKET = 0x90;

HardwareSerial &xbee = Serial2;

char txBuf[MAX_TEXT];
size_t txLen = 0;
uint8_t txFrameId = 0;

uint8_t frame[MAX_FRAME];  // Last complete frame, without delimiter/length/checksum
size_t frameLen = 0;

void sendFrame(const uint8_t *data, size_t len) {
  uint8_t sum = 0;
  for (size_t i = 0; i < len; i++) sum += data[i];
  xbee.write(0x7E);
  xbee.write(static_cast<uint8_t>(len >> 8));
  xbee.write(static_cast<uint8_t>(len & 0xFF));
  xbee.write(data, len);
  xbee.write(static_cast<uint8_t>(0xFF - sum));
}

// Feed waiting bytes to the parser. Returns true when `frame` holds a valid frame.
bool pollFrame() {
  static enum { START, LEN_HIGH, LEN_LOW, DATA, CHECKSUM } state = START;
  static size_t expected = 0;
  static uint8_t sum = 0;

  while (xbee.available()) {
    const uint8_t b = xbee.read();
    switch (state) {
      case START:
        if (b == 0x7E) state = LEN_HIGH;
        break;
      case LEN_HIGH:
        expected = static_cast<size_t>(b) << 8;
        state = LEN_LOW;
        break;
      case LEN_LOW:
        expected |= b;
        frameLen = 0;
        sum = 0;
        state = (expected == 0 || expected > MAX_FRAME) ? START : DATA;
        break;
      case DATA:
        frame[frameLen++] = b;
        sum += b;
        if (frameLen == expected) state = CHECKSUM;
        break;
      case CHECKSUM:
        state = START;
        if (static_cast<uint8_t>(sum + b) == 0xFF) return true;
        Serial.println("[bad checksum, frame dropped]");
        break;
    }
  }
  return false;
}

void redrawInput() {
  Serial.write(reinterpret_cast<const uint8_t *>(txBuf), txLen);
}

void handleFrame() {
  if (frame[0] == RX_PACKET && frameLen >= 12) {
    // type(1) source64(8) reserved(2) options(1) data...
    if (txLen > 0) Serial.println();  // Don't print over a half-typed line
    Serial.print("RX [");
    for (int i = 1; i <= 8; i++) Serial.printf("%02X", frame[i]);
    Serial.print("]> ");
    size_t end = frameLen;
    while (end > 12 && (frame[end - 1] == '\r' || frame[end - 1] == '\n')) end--;
    Serial.write(frame + 12, end - 12);
    Serial.println();
    redrawInput();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  } else if (frame[0] == TX_STATUS && frameLen >= 7 && frame[5] != 0) {
    // type(1) id(1) reserved(2) retries(1) delivery(1) discovery(1)
    if (txLen > 0) Serial.println();
    Serial.printf("[send #%u failed, status 0x%02X]\n", frame[1], frame[5]);
    redrawInput();
  }
}

bool querySetting(const char *command, uint64_t &value) {
  const uint8_t request[] = {AT_COMMAND, 0x01, static_cast<uint8_t>(command[0]),
                             static_cast<uint8_t>(command[1])};
  sendFrame(request, sizeof(request));
  const uint32_t start = millis();
  while (millis() - start < 500) {
    if (!pollFrame()) continue;
    if (frame[0] == AT_RESPONSE && frameLen >= 5 && frame[2] == request[2] &&
        frame[3] == request[3]) {
      value = 0;
      for (size_t i = 5; i < frameLen; i++) value = (value << 8) | frame[i];
      return frame[4] == 0;
    }
    handleFrame();  // A message arrived while we were waiting
  }
  return false;
}

// Wait for `expected` to arrive in the plain-text reply to an AT command.
bool waitFor(const char *expected, uint32_t timeoutMs) {
  const size_t len = strlen(expected);
  size_t matched = 0;
  const uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    if (!xbee.available()) continue;
    const char c = xbee.read();
    matched = (c == expected[matched]) ? matched + 1 : (c == expected[0] ? 1 : 0);
    if (matched == len) return true;
  }
  return false;
}

// Switch to AP=1 through command mode. Not saved (no ATWR).
bool enableApiMode() {
  delay(1100);  // Command mode needs 1 s of silence before and after "+++"
  while (xbee.available()) xbee.read();
  xbee.print("+++");
  if (!waitFor("OK\r", 1500)) return false;
  xbee.print("ATAP1\r");
  const bool ok = waitFor("OK\r", 500);
  xbee.print("ATCN\r");
  waitFor("OK\r", 500);
  delay(100);
  return ok;
}

bool findXBee() {
  uint64_t mode;
  for (const uint32_t baud : XBEE_BAUDS) {
    xbee.updateBaudRate(baud);
    delay(20);
    while (xbee.available()) xbee.read();
    bool found = querySetting("AP", mode) && mode == 1;
    if (!found && enableApiMode()) {
      Serial.println("Switched XBee to AP=1 (until it loses power)");
      found = querySetting("AP", mode) && mode == 1;
    }
    if (found) {
      Serial.printf("XBee OK at %u baud\n", static_cast<unsigned>(baud));
      return true;
    }
  }
  return false;
}

void checkXBee() {
  Serial.println("Looking for XBee (up to 20 s)...");
  if (!findXBee()) {
    Serial.println("XBee did NOT respond. Check power, seating and DIN/DOUT wiring.");
    return;
  }
  uint64_t value;
  for (const char *command : {"HV", "VR", "ID", "HP", "SH", "SL"}) {
    if (querySetting(command, value)) {
      Serial.printf("  %s = %llX\n", command, value);
    } else {
      Serial.printf("  %s = (no reply)\n", command);
    }
  }
}

void sendLine() {
  Serial.println();
  uint8_t request[14 + MAX_TEXT] = {TX_REQUEST};
  if (++txFrameId == 0) txFrameId = 1;  // ID 0 would disable the status reply
  request[1] = txFrameId;
  for (int i = 0; i < 8; i++) request[2 + i] = DESTINATION >> (56 - 8 * i);
  request[10] = 0xFF;  // Reserved, always FFFE
  request[11] = 0xFE;
  request[12] = 0;     // Broadcast radius: maximum
  request[13] = 0;     // Options: use the XBee's TO setting
  memcpy(request + 14, txBuf, txLen);
  sendFrame(request, 14 + txLen);

  Serial.printf("TX #%u> ", txFrameId);
  redrawInput();
  Serial.println();
  txLen = 0;
}

void handleKeyboard() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (txLen > 0) sendLine();
    } else if (c == '\b' || c == 0x7F) {
      if (txLen > 0) {
        txLen--;
        Serial.print("\b \b");
      }
    } else {
      txBuf[txLen++] = c;
      Serial.write(c);  // Echo, since the monitor doesn't show typed text
      if (txLen == MAX_TEXT) sendLine();
    }
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(PC_BAUD);
  xbee.setRxBufferSize(1024);  // Must be called before begin()
  xbee.begin(XBEE_BAUDS[0], SERIAL_8N1, XBEE_RX_PIN, XBEE_TX_PIN);

  checkXBee();
  Serial.println("Ready. Type a message and press Enter.");
}

void loop() {
  handleKeyboard();
  if (pollFrame()) handleFrame();
}
