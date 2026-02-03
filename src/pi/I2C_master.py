import time
import struct
from smbus2 import SMBus, i2c_msg

class ArduinoHybridClient:
    def __init__(self, bus_num=1, addr=0x08):
        self.bus = SMBus(bus_num)
        self.addr = addr
        self.seq = 0

    def _read_bytes(self, reg, count):
        """Perform a Repeated Start Read."""
        write = i2c_msg.write(self.addr, [reg])
        read = i2c_msg.read(self.addr, count)
        self.bus.i2c_rdwr(write, read)
        return list(read)

    def read_u16(self, reg):
        data = self._read_bytes(reg, 2)
        return struct.unpack("<H", bytes(data))[0]

    def read_u32(self, reg):
        data = self._read_bytes(reg, 4)
        return struct.unpack("<I", bytes(data))[0]

    def write_reg_u8(self, reg, val):
        self.bus.write_i2c_block_data(self.addr, reg, [val & 0xFF])

    def get_status(self):
        return self._read_bytes(0x01, 1)[0]

    def send_command(self, op, payload=None, timeout=1.0):
        if payload is None: payload = []
        self.seq = (self.seq + 1) & 0xFF
        
        # Frame: [SEQ][OP][LEN][PAYLOAD]
        frame = [self.seq, op, len(payload)] + payload
        self.bus.write_i2c_block_data(self.addr, 0x20, frame)

        # Poll for response
        start_time = time.time()
        while time.time() - start_time < timeout:
            status = self.get_status()
            if status & 0x02: # ST_RESP_RDY
                # Read header (3 bytes) + possible payload
                resp = self._read_bytes(0x21, 3 + 24)
                r_seq, r_status, r_len = resp[0], resp[1], resp[2]
                
                if r_seq == self.seq:
                    return r_status, resp[3:3+r_len]
            
            time.sleep(0.01)
        raise TimeoutError("Arduino command timed out")

# ================== DEMO USAGE ==================
if __name__ == "__main__":
    client = ArduinoHybridClient()
    
    try:
        # 1. Simple Register Read
        uptime = client.read_u32(0x04)
        print(f"Arduino Uptime: {uptime} ms")

        # 2. Simple Register Write
        print("Toggling LED...")
        client.write_reg_u8(0x10, 1)
        
        # 3. Command/Response Mailbox
        print("Sending Ping Command...")
        status, data = client.send_command(0x01) # OP_PING
        print(f"Response: {bytes(data).decode()} (Status: {status})")

    except Exception as e:
        print(f"Error: {e}")
    finally:
        client.bus.close()