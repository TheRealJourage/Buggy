// Listens on CAN, prints every frame, and sends id 0x321 once per second so the Nucleo has something to receive.
// Being an active node, the MCP2515 also ACKs the Nucleo's frames.
#include <SPI.h>
#include <mcp_can.h>

static const uint8_t PIN_CS = 10;
MCP_CAN can(PIN_CS);

static uint8_t speed = CAN_250KBPS;
static uint8_t counter = 0;

static void start() {
  while (can.begin(MCP_ANY, speed, MCP_16MHZ) != CAN_OK) {
    Serial.println(F("MCP2515 init failed, retry"));
    delay(1000);
  }
  can.setMode(MCP_NORMAL);
  Serial.print(F("CAN up, "));
  Serial.println(speed == CAN_250KBPS ? F("250 kbit/s") : F("500 kbit/s"));
}

void setup() {
  Serial.begin(115200);
  start();
  Serial.println(F("commands: 2 = 250 kbit/s, 5 = 500 kbit/s, e = error counters"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '2') { speed = CAN_250KBPS; start(); }
    else if (c == '5') { speed = CAN_500KBPS; start(); }
    else if (c == 'e') {
      Serial.print(F("TEC=")); Serial.print(can.errorCountTX());
      Serial.print(F(" REC=")); Serial.print(can.errorCountRX());
      Serial.print(F(" EFLG=0x")); Serial.println(can.getError(), HEX);
    }
  }

  if (can.checkReceive() == CAN_MSGAVAIL) {
    unsigned long id; uint8_t len; uint8_t d[8];
    can.readMsgBuf(&id, &len, d);
    Serial.print(F("RX id 0x")); Serial.print(id & 0x1FFFFFFF, HEX);
    Serial.print(F(" dlc ")); Serial.print(len); Serial.print(':');
    for (uint8_t i = 0; i < len; i++) { Serial.print(' '); if (d[i] < 16) Serial.print('0'); Serial.print(d[i], HEX); }
    Serial.println();
  }

  static unsigned long last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    uint8_t d[8] = {0x55, 0xAA, counter++, 0, 0, 0, 0, 0};
    uint8_t r = can.sendMsgBuf(0x321, 0, 8, d);
    if (r != CAN_OK) { Serial.print(F("TX failed, code ")); Serial.println(r); }
  }
}
