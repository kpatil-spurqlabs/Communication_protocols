#include <Wire.h>

// ================== CONFIGURATION ==================
// Standard I2C address for the Arduino. 0x08 is common for testing.
constexpr uint8_t I2C_ADDR = 0x08;

// The Arduino Wire library has a hardware-defined buffer limit of 32 bytes.
// We set our payload to 24 so that [Register Address] + [SEQ] + [OP] + [LEN] + [Payload]
// always stays comfortably under that 32-byte limit to prevent data truncation.
constexpr uint8_t MAX_PAYLOAD = 24;
constexpr uint8_t CMD_FRAME_MAX = 3 + MAX_PAYLOAD; 

// ================== REGISTER MAP ==================
// This simulates a "Memory-Mapped" device (like a sensor or EEPROM).
// The Master writes a register address first, then reads or writes the data.
enum Reg : uint8_t {
    REG_WHOAMI    = 0x00, // Identify the device (returns 0xA5)
    REG_STATUS    = 0x01, // Check if the Arduino is busy or has a response ready
    REG_SENSOR16  = 0x02, // Read 2-byte sensor data
    REG_UPTIME32  = 0x04, // Read 4-byte system uptime
    REG_LED_CFG   = 0x10, // Control/Read the onboard LED state
    REG_PARAM8    = 0x11, // Example of a tunable parameter
    REG_CMD       = 0x20, // Write-only: The "Mailbox" to send a command
    REG_RESP      = 0x21  // Read-only: The "Mailbox" to get the command result
};

// Status bitmasks used in REG_STATUS
#define ST_BUSY     (1 << 0) // Arduino is currently calculating something
#define ST_RESP_RDY (1 << 1) // A command response is waiting in REG_RESP
#define ST_ERR      (1 << 2) // Something went wrong

// ================== GLOBAL STATE ==================
// 'volatile' is critical here because these variables are shared between 
// the main loop and the Interrupt Service Routines (ISRs: onReceive/onRequest).
volatile uint8_t regPtr = 0x00; // Stores which register the Master is looking at

// Command Mailbox: Data coming IN from Master
volatile bool cmdPending = false; 
uint8_t cmdBuf[CMD_FRAME_MAX];
uint8_t cmdLen = 0;

// Response Mailbox: Data going OUT to Master
uint8_t respBuf[CMD_FRAME_MAX];
uint8_t respLen = 0;
volatile bool respReady = false;
volatile bool isBusy = false;

// Simulated hardware data
uint16_t sensorValue = 1024;
uint8_t ledState = 0;

// ================== I2C HANDLERS (ISRs) ==================

/**
 * Called when the Master WRITES data to the Slave.
 * count: number of bytes sent by Master.
 */
void onReceive(int count) {
    if (count < 1) return;
    
    // The first byte sent in an I2C transaction is almost always the Register Pointer.
    regPtr = Wire.read(); 
    uint8_t bytesLeft = count - 1;

    // Handle incoming Command (Writing to the Mailbox)
    if (regPtr == REG_CMD && bytesLeft > 0) {
        cmdLen = 0;
        while (Wire.available() && cmdLen < CMD_FRAME_MAX) {
            cmdBuf[cmdLen++] = Wire.read();
        }
        cmdPending = true; // Signal the loop() that a command is ready to process
    } 
    // Handle Direct Register Write (Configuration)
    else if (regPtr == REG_LED_CFG && bytesLeft >= 1) {
        ledState = Wire.read();
        digitalWrite(LED_BUILTIN, ledState ? HIGH : LOW);
    }
    
    // Safety: Always flush any remaining bytes so the Wire buffer doesn't clog
    while (Wire.available()) Wire.read();
}

/**
 * Called when the Master READS data from the Slave.
 * This must be extremely fast to avoid I2C bus timeouts (Clock Stretching).
 */
void onRequest() {
    switch (regPtr) {
        case REG_WHOAMI:   
            Wire.write(0xA5); 
            break;
            
        case REG_STATUS: {
            uint8_t st = 0;
            if (isBusy) st |= ST_BUSY;
            if (respReady) st |= ST_RESP_RDY;
            Wire.write(st);
            break;
        }
        
        case REG_SENSOR16:
            // Send multi-byte data as a byte-array. Master must handle Little Endian.
            Wire.write((uint8_t*)&sensorValue, 2);
            break;
            
        case REG_UPTIME32: {
            uint32_t now = millis();
            Wire.write((uint8_t*)&now, 4);
            break;
        }
        
        case REG_LED_CFG:  
            Wire.write(ledState); 
            break;
            
        case REG_RESP:
            // Serve the result of the last processed command
            if (respReady) {
                Wire.write(respBuf, respLen);
                respReady = false; // Clear the flag so Master knows it's been consumed
            } else {
                Wire.write(0x00); // Send null if no response is ready
            }
            break;
            
        default:           
            Wire.write(0xFF); // Default error byte for unknown registers
            break;
    }
}

// ================== COMMAND LOGIC ==================

/**
 * Handles complex logic OUTSIDE of the I2C Interrupts.
 * This allows you to perform delays or heavy math without crashing the I2C bus.
 */
void processCommand() {
    if (!cmdPending) return; // Exit quickly if nothing to do
    
    isBusy = true; // Set flag so Master knows we are thinking

    // Parse the command frame: [SEQ][OPCODE][LEN][DATA...]
    uint8_t seq = cmdBuf[0];
    uint8_t op  = cmdBuf[1];
    uint8_t len = cmdBuf[2];
    uint8_t* payload = &cmdBuf[3];

    // Build the response frame header
    respBuf[0] = seq;  // Always echo the Sequence number so Master can track it
    respBuf[1] = 0x00; // Status OK (0x00)
    
    // Command Router
    if (op == 0x01) { // Example OP_PING
        respBuf[2] = 4; // Payload length
        memcpy(&respBuf[3], "PONG", 4);
        respLen = 7; // Total frame size (3 header + 4 payload)
    } else {
        respBuf[1] = 0x01; // Error: Unknown Opcode
        respBuf[2] = 0;
        respLen = 3;
    }

    respReady = true;  // Mark response as ready for Master to read
    cmdPending = false; // Command has been handled
    isBusy = false;    // No longer busy
}

// ================== STANDARD ARDUINO HOOKS ==================

void setup() {
    pinMode(LED_BUILTIN, OUTPUT);
    
    // Initialize I2C and register the interrupt callbacks
    Wire.begin(I2C_ADDR);
    Wire.onReceive(onReceive);
    Wire.onRequest(onRequest);
}

void loop() {
    // 1. Check for and process incoming mailbox commands
    processCommand();
    
    // 2. Telemetry: Update background data (sensors) every 100ms
    // We use non-blocking millis() instead of delay() to keep I2C responsive.
    static unsigned long lastUpdate = 0;
    if (millis() - lastUpdate > 100) {
        sensorValue = analogRead(A0);
        lastUpdate = millis();
    }
}
