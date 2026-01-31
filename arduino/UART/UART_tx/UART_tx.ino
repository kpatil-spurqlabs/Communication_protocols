#include <Arduino.h>
/*
   Arduino Core Header
   Provides:
    - HardwareSerial (Serial, Serial1, etc.)
    - pinMode, digitalRead, millis
    - fixed-width integer types (uint8_t, uint32_t)

   Keep this include explicit for portability (PlatformIO, CLI builds).
*/

// ================== CONFIGURATION ==================

// Select which UART port to use.
// - Arduino Mega / Mega2560 : Serial1 (pins 18 TX, 19 RX)  ← RECOMMENDED
// - Arduino Uno / Nano      : Serial (pins 0 TX, 1 RX)     ⚠ conflicts with USB
#define UART_PORT Serial1

// UART baud rate.
// MUST match the baud rate configured on the Raspberry Pi side.
static const uint32_t BAUD = 115200;

// ================== PROTOCOL CONSTANTS ==================

// Start-of-frame markers.
// These bytes allow the receiver to resynchronize if data is lost or corrupted.
// 0xAA = 10101010, 0x55 = 01010101 → good alternating bit patterns.
static const uint8_t SOF1 = 0xAA;
static const uint8_t SOF2 = 0x55;

// Message type definitions.
// Extend this enum as your system grows.
// Each value must be UNIQUE and documented on both Arduino & Pi sides.
enum MsgType : uint8_t {
  MSG_PING   = 0x01, // Heartbeat / keepalive (no payload)
  MSG_IRSTAT = 0x20, // IR sensor state change (1-byte payload)
  MSG_DATA   = 0x30  // Generic data message (reserved for future use)
};

// ================== CRC8 GENERATOR ==================

/*
   CRC-8 calculation (polynomial 0x07)

   Purpose:
    - Detect corrupted UART packets
    - Prevent acting on invalid data

   This function updates the CRC incrementally.
   Both sender and receiver MUST use the same CRC algorithm.
*/
static uint8_t crc8_update(uint8_t crc, uint8_t data) {
  crc ^= data;  // XOR new data into CRC register

  // Process 8 bits (one byte)
  for (uint8_t i = 0; i < 8; i++) {
    // If MSB is set, shift and apply polynomial
    crc = (crc & 0x80)
          ? (uint8_t)((crc << 1) ^ 0x07)
          : (uint8_t)(crc << 1);
  }
  return crc;
}

// ================== PACKET TRANSMISSION ==================

/*
   sendPacket()

   Packet format (byte-level):
     [SOF1][SOF2][LEN][TYPE][PAYLOAD...][CRC]

   LEN  = number of bytes in (TYPE + PAYLOAD)
   CRC  = CRC8 over [LEN, TYPE, PAYLOAD...]

   Arguments:
    - type       : Message type identifier (enum MsgType)
    - payload    : Pointer to payload bytes (can be NULL)
    - payloadLen : Number of payload bytes

   NOTE:
    - SOF bytes are NOT included in CRC
    - Payload length max = 254 bytes
*/
void sendPacket(uint8_t type, const uint8_t* payload, uint8_t payloadLen) {
  // LEN counts TYPE (1 byte) + payload bytes
  uint8_t len = 1 + payloadLen;
  uint8_t crc = 0;

  // ----- CRC Calculation -----
  crc = crc8_update(crc, len);
  crc = crc8_update(crc, type);

  for (uint8_t i = 0; i < payloadLen; i++) {
    crc = crc8_update(crc, payload[i]);
  }

  // ----- UART Transmission -----
  // Start-of-frame markers
  UART_PORT.write(SOF1);
  UART_PORT.write(SOF2);

  // Packet header
  UART_PORT.write(len);
  UART_PORT.write(type);

  // Optional payload
  if (payloadLen > 0) {
    UART_PORT.write(payload, payloadLen);
  }

  // Final CRC byte
  UART_PORT.write(crc);
}

// ================== SETUP ==================

void setup() {
  // Initialize UART hardware
  UART_PORT.begin(BAUD);
     //Sensor pin configuration and other initalization.
}

// ================== MAIN LOOP ==================

void loop() {

  // -------- Example 1: Periodic Heartbeat(Ping) --------
  /*
     Sends a heartbeat packet every 1 second.
     Useful for:
      - Link monitoring
      - Watchdog logic on Raspberry Pi
      - Detecting Arduino resets
  */
  static uint32_t lastHeartbeat = 0;

  if (millis() - lastHeartbeat > 1000) {
    lastHeartbeat = millis();

    // MSG_PING has no payload
    sendPacket(MSG_PING, nullptr, 0);
  }

}
