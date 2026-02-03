import serial
import time

# Protocol Constants
SOF1 = 0xAA
SOF2 = 0x55

class MsgType:
    PING = 0x01
    PONG = 0x02
    LED  = 0x10
    IRSTAT = 0x20

def crc8_update(crc, data):
    crc ^= data
    for _ in range(8):
        if crc & 0x80:
            crc = ((crc << 1) ^ 0x07) & 0xFF
        else:
            crc = (crc << 1) & 0xFF
    return crc

class ArduinoInterface:
    def __init__(self, port='/dev/serial0', baud=115200):
        # /dev/serial0 usually points to the GPIO UART
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.rx_state = 0
        self.rx_len = 0
        self.rx_type = 0
        self.rx_payload = []
        self.rx_crc = 0

    def send_packet(self, msg_type, payload=[]):
        length = 1 + len(payload)
        crc = crc8_update(0, length)
        crc = crc8_update(crc, msg_type)
        for b in payload:
            crc = crc8_update(crc, b)
        
        packet = bytearray([SOF1, SOF2, length, msg_type] + payload + [crc])
        self.ser.write(packet)

    def update(self):
        """Call this in a loop to parse incoming data"""
        while self.ser.in_waiting > 0:
            b = ord(self.ser.read())
            
            if self.rx_state == 0:
                if b == SOF1: self.rx_state = 1
            elif self.rx_state == 1:
                if b == SOF2: self.rx_state = 2
                else: self.rx_state = 0
            elif self.rx_state == 2: # LEN
                self.rx_len = b
                self.rx_crc = crc8_update(0, b)
                self.rx_state = 3
            elif self.rx_state == 3: # TYPE
                self.rx_type = b
                self.rx_crc = crc8_update(self.rx_crc, b)
                self.rx_payload = []
                if self.rx_len > 1: self.rx_state = 4
                else: self.rx_state = 5
            elif self.rx_state == 4: # PAYLOAD
                self.rx_payload.append(b)
                self.rx_crc = crc8_update(self.rx_crc, b)
                if len(self.rx_payload) >= (self.rx_len - 1):
                    self.rx_state = 5
            elif self.rx_state == 5: # CRC
                if b == self.rx_crc:
                    self.on_packet(self.rx_type, self.rx_payload)
                self.rx_state = 0

    def on_packet(self, msg_type, payload):
        if msg_type == MsgType.PONG:
            print("Received: PONG")
        elif msg_type == MsgType.IRSTAT:
            print(f"IR Sensor Status: {payload[0]}")

# Example Usage
if __name__ == "__main__":
    link = ArduinoInterface()
    print("Starting UART Link...")
    
    try:
        while True:
            link.update()
            
            # Example: Send LED toggle every 2 seconds
            if int(time.time()) % 2 == 0:
                link.send_packet(MsgType.LED, [1])
            else:
                link.send_packet(MsgType.LED, [0])
                
            time.sleep(0.01) # Small sleep to prevent CPU hogging
    except KeyboardInterrupt:
        print("Closing Serial.")
        link.ser.close()