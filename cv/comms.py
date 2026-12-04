
# from gpiozero import DigitalInputDevice, DigitalOutputDevice
import serial

"""
# input pins
PIN_DIRECTION = 3
PIN_RESET = 4

# output pins
PIN_LEFT = 17
PIN_RIGHT = 27
PIN_CENTERED = 22
PIN_PLAYER = 23
PIN_SKIP = 24

inp_direction = DigitalInputDevice(PIN_DIRECTION) # 0 is clockwise, 1 is counterclockwise
inp_reset = DigitalInputDevice(PIN_RESET)

out_right = DigitalOutputDevice(PIN_RIGHT)
out_left = DigitalOutputDevice(PIN_LEFT)
out_center = DigitalOutputDevice(PIN_CENTERED)
out_player = DigitalOutputDevice(PIN_PLAYER)
out_skip = DigitalOutputDevice(PIN_SKIP)
"""


# rotation direction, same values as direction_t in drivers/direction.h
# (on the wire from the XMC it's one bit: 1 = cw, 0 = ccw)
DIRECTION_CCW = -1
DIRECTION_STOP = 0
DIRECTION_CW = 1

# values of the 2-bit move field sent to the XMC
MOVE_NONE = 0    # no target: keep scanning
MOVE_LEFT = 1
MOVE_RIGHT = 2
MOVE_CENTER = 3  # target centered: hold

# values of the 2-bit speed field sent to the XMC (turn speed toward a face)
SPEED_SLOW = 0
SPEED_FAST = 1


#uart
class xmc_link():
    def __init__(self):
        self.ser = serial.Serial(
            "/dev/ttyAMA0", 
            baudrate=115200, 
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_EVEN,
            stopbits=serial.STOPBITS_ONE,
            timeout=0)   # timeout=0: never blocks

        self.SYNC = 0b10 << 6
        self.SYNC_MASK = 0xC0 # first 2 bits of message
        self.direction = DIRECTION_CCW  # matches the XMC's default scan direction
        self.reset = 1
        self.enable = 0                 # camera off until the XMC starts a scan


    def uart_read_inputs(self):
        # read input
        data = self.ser.read(self.ser.in_waiting)

        for byte in data:
            if (byte & self.SYNC_MASK) == self.SYNC:
                self.reset = byte & 1
                self.direction = DIRECTION_CW if (byte >> 1) & 1 else DIRECTION_CCW
                self.enable = (byte >> 2) & 1

        return self.direction, self.reset, self.enable
        

    def uart_send_status(self, player : int, skip : int, move : int, speed : int):
        # move is one of the MOVE_* values; speed is SPEED_SLOW or SPEED_FAST
        byte = self.SYNC | player << 5 | skip << 4 | (move & 0b11) << 2 | (speed & 0b11)
        self.ser.write(bytes([byte]))



