"""Constants of the L6 CAN protocol (protocol table V2.3.2, 1 Mbit/s, standard 11-bit ids).

Every frame is addressed to the hand id and carries `[command, data...]`:
  * a 1-byte frame (command only) is a read request;
  * a 7-byte frame (command + 6 values) is a write.
Replies come back with the same command code in byte 0.
"""

BITRATE = 1_000_000

# Default CAN ids. The id can be changed in the hand (command 0xC3); these are the factory values.
HAND_ID = {"right": 0x27, "left": 0x28}

# Writes: 6 values, one per joint, 0-255.
CMD_POSITION = 0x01  # target position; a 1-byte read returns the current position
CMD_TORQUE = 0x02  # torque limit, larger = stronger
CMD_SPEED = 0x05  # speed, larger = faster
CMD_CLEAR_FAULT = 0x83  # 1 = clear the fault of that joint, 0 = leave it

# Reads: send the command byte alone.
CMD_TEMPERATURE = 0x33  # 6 temperatures
CMD_FAULT = 0x35  # 6 fault bytes, see FAULT_BITS
CMD_SERIAL = 0xC0  # factory serial number, ASCII, arrives in several frames
CMD_FIRMWARE = 0xC2  # firmware version: major, minor, patch

# Tactile arrays, one command per finger. The second byte selects the size of the reply:
# high nibble = rows, low nibble = columns; 0xC6 = the full 12 x 6 array.
TOUCH_CMDS = (0xB1, 0xB2, 0xB3, 0xB4, 0xB5)  # thumb, index, middle, ring, little
TOUCH_FULL_SIZE = 0xC6
TOUCH_ROWS, TOUCH_COLS = 12, 6

# 0xB6 is the palm array of other hand models. The L6 has no palm sensor, and after a few
# 0xB6 requests the L6 firmware stops answering until it is power-cycled. Never send it.
PALM_CMD_NEVER_SEND = 0xB6

N_JOINTS = 6
JOINT_NAMES = [
    "thumb flexion",
    "thumb abduction",
    "index flexion",
    "middle flexion",
    "ring flexion",
    "little flexion",
]
FINGER_NAMES = ["thumb", "index", "middle", "ring", "little"]

# Position convention: 255 = extended (open), 0 = fully flexed. For the thumb abduction
# joint, small values bring the thumb towards the index finger.
OPEN = [255] * N_JOINTS

# Bits of a fault byte (command 0x35).
FAULT_BITS = [
    (6, "MCU over-temperature"),
    (5, "motor over-temperature"),
    (4, "overload 2"),
    (3, "overload 1"),
    (2, "phase A over-current"),
    (1, "phase C over-current"),
    (0, "phase B over-current"),
]


def decode_fault(code: int) -> list:
    """Names of the faults set in one fault byte (empty list = no fault)."""
    return [name for bit, name in FAULT_BITS if code & (1 << bit)]
