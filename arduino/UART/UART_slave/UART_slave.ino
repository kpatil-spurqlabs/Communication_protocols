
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
  MSG_SENSORDATA = 0x20, // Sensor Readings (1-byte payload)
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

// ================== PACKET HANDLER (ACTION LOGIC) ==================

/*
   onPacketReceived()

   This function is called ONLY when:
    - A complete packet is received
    - CRC validation PASSES

   Arguments:
    - type    : Message type identifier
    - payload : Pointer to payload bytes
    - len     : Payload length (NOT including TYPE)

   This is where application-level behavior goes.
*/
void onPacketReceived(uint8_t type, const uint8_t* payload, uint8_t len) {
  switch (type) {

    case MSG_PING:
      Serial.println('Hi');
      break;

      /*
        case MSG_SENSORDATA:
        sendPacket(MSG_SENSORDATA, sensorData, 1);;

        default:
        /*
           Unknown or unsupported message type
           Safely ignored to maintain forward compatibility
      */
      break;
  }
}


// ================== UART PARSER STATE MACHINE ==================

/*
   processIncomingSerial()

   Non-blocking UART receive parser.

   Implements a byte-wise finite state machine that:
    - Searches for SOF markers
    - Reads packet length and type
    - Buffers payload
    - Verifies CRC
    - Dispatches valid packets

   This function MUST be called frequently from loop().
*/
void processIncomingSerial() {

  // Parser state variables (persist across calls)
  static uint8_t state = 0;     // Current parser state
  static uint8_t len = 0;       // Expected length (TYPE + PAYLOAD)
  static uint8_t type = 0;      // Message type
  static uint8_t payload[255]; // Payload buffer
  static uint8_t idx = 0;       // Payload index
  static uint8_t crcCalc = 0;   // Running CRC value

  // Process all available bytes without blocking
  while (UART_PORT.available() > 0) {
    uint8_t b = UART_PORT.read();

    switch (state) {

      case 0: // Waiting for SOF1
        if (b == SOF1) state = 1;
        break;

      case 1: // Waiting for SOF2
        if (b == SOF2) state = 2;
        else state = 0; // Restart sync if mismatch
        break;

      case 2: // Read LEN
        len = b;
        crcCalc = crc8_update(0, len);
        state = 3;
        break;

      case 3: // Read TYPE
        type = b;
        crcCalc = crc8_update(crcCalc, type);
        idx = 0;

        // Determine if payload exists
        if (len > 1) state = 4;
        else state = 5;
        break;

      case 4: // Read PAYLOAD
        payload[idx++] = b;
        crcCalc = crc8_update(crcCalc, b);

        if (idx >= (len - 1)) state = 5;
        break;

      case 5: // CRC CHECK
        if (b == crcCalc) {
          // Valid packet → dispatch
          onPacketReceived(type, payload, len - 1);
        }
        // Reset parser for next packet
        state = 0;
        break;
    }
  }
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
  processIncomingSerial();
}
