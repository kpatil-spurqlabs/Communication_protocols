#include <Arduino.h>
/*
   Arduino core header
   Provides:
    - HardwareSerial (Serial, Serial1, etc.)
    - pinMode, digitalWrite, analogWrite
    - millis(), fixed-width integer types

   Keep this include explicit for portability.
*/

// ================== CONFIGURATION ==================

// Select UART interface
// - Arduino Mega / Mega2560 : Serial1 (TX=18, RX=19)  ← RECOMMENDED
// - Arduino Uno / Nano      : Serial (TX=1, RX=0)     ⚠ Conflicts with USB
#define UART_PORT Serial1

// Baud rate for UART communication
// MUST match the Receiver UART baud rate
static const uint32_t BAUD = 115200;

//Other Global data definations and declarations.

// ================== PROTOCOL CONSTANTS ==================

// Start-Of-Frame markers
// Used to re-synchronize packet boundaries if bytes are lost
static const uint8_t SOF1 = 0xAA;
static const uint8_t SOF2 = 0x55;

// Message type identifiers
// These MUST be identical on the Raspberry Pi side
// Extend this enum when adding new commands
enum MsgType : uint8_t {
  MSG_PONG   = 0x02, // Acknowledgment / keep-alive response
  MSG_LED    = 0x10, // LED control command
  MSG_MOTOR  = 0x40  // Motor control command (example)
};

// ================== CRC8 GENERATOR ==================

/*
   CRC-8 calculation (polynomial 0x07)

   Purpose:
    - Detect corrupted UART packets
    - Ensure actions are only taken on valid data

   CRC is calculated over:
     LEN + TYPE + PAYLOAD bytes

   Sender and receiver MUST use the same algorithm.
*/
static uint8_t crc8_update(uint8_t crc, uint8_t data) {
  crc ^= data;
  for (uint8_t i = 0; i < 8; i++) {
    crc = (crc & 0x80)
          ? (uint8_t)((crc << 1) ^ 0x07)
          : (uint8_t)(crc << 1);
  }
  return crc;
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

    case MSG_PONG:
      /*
         Pong message received from Pi
         Typically used to confirm link is alive
         No action required here unless you want
         to implement timeout/watchdog logic.
      */
      break;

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
  // Configure hardware outputs
  // Initialize UART
  UART_PORT.begin(BAUD);

  /*
     NOTE:
     If Raspberry Pi opens the UART port,
     Arduino will NOT reset (unlike USB serial).
     This is ideal for command/control systems.
  */
}

// ================== MAIN LOOP ==================

void loop() {
  // Continuously process incoming UART data
  processIncomingSerial();

  /*
     loop() remains non-blocking
     Other tasks can be added here:
      - Sensor sampling
      - Control loops
      - Watchdog logic
  */
}
