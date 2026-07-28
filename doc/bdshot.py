

def bdshot_crc(value_12bit: int) -> int:
    """
    Calculates the 4-bit CRC for BDShot (Bidirectional DShot) protocol.
    
    The input is a 12-bit value consisting of:
    - 11 bits: throttle value (0-2047)
    - 1 bit: telemetry request bit (usually shifted into the 12th bit)
    
    This function replicates the C code:
    crc = value ^ (value >> 4) ^ (value >> 8)
    crc = ~crc
    return crc & 0x0F
    
    Returns the 4-bit CRC as an integer (0-15).


    C code equivalent:
    static uint8_t bdshot_crc(uint16_t value_12bit) {
        uint16_t crc = value_12bit ^ (value_12bit >> 4) ^ (value_12bit >> 8);
        crc = ~crc;
        return (uint8_t)(crc & 0x0F);
    }
    """
    crc = value_12bit ^ (value_12bit >> 4) ^ (value_12bit >> 8)
    crc = ~crc
    return crc & 0x0F

# def pack_bdshot_value(throttle: int, telemetry_request: bool = False) -> int:
#     """
#     Pack throttle (0-2047) and telemetry request bit into a 12-bit value.
    
#     Args:
#         throttle: Throttle value (0 to 2047)
#         telemetry_request: True if requesting telemetry, False otherwise
    
#     Returns:
#         12-bit integer (0 to 4095)
    
#     Raises:
#         ValueError if throttle is out of range
#     """
#     if not (0 <= throttle <= 2047):
#         raise ValueError("Throttle must be between 0 and 2047")
    
#     telem_bit = 1 if telemetry_request else 0
#     value_12bit = (telem_bit << 11) | throttle
#     return value_12bit

def pack_bdshot_value(throttle: int, telemetry_request: bool = False) -> int:
    """
    Pack throttle (0-2047) and telemetry request bit into a 12-bit value.
    
    Args:
        throttle: Throttle value (0 to 2047)
        telemetry_request: True if requesting telemetry, False otherwise
    
    Returns:
        12-bit integer (0 to 4095)
    
    Raises:
        ValueError if throttle is out of range
    """
    if not (0 <= throttle <= 2047):
        raise ValueError("Throttle must be between 0 and 2047")
    
    telem_bit = 1 if telemetry_request else 0
    value_12bit = (throttle << 1) | telem_bit
    return value_12bit

def unpack_bdshot_value(value_12bit: int) -> tuple[int, bool]:
    """
    Unpack a 12-bit BDShot value into throttle and telemetry request bit.
    
    Args:
        value_12bit: Integer between 0 and 4095 (only lower 12 bits used)
    
    Returns:
        (throttle: int, telemetry_request: bool)
    """
    value_12bit &= 0xFFF  # Mask to 12 bits
    telemetry_request = bool(value_12bit & 0x001)  # Bit 0
    throttle = (value_12bit >> 1) & 0x7FF  # Bits 1-11
    return throttle, telemetry_request

def print_bdshot_12bit(value_12bit: int, prefix: str = "12-bit value"):
    """
    Print the 12-bit value in multiple useful formats.
    """
    value_12bit &= 0xFFF  # Ensure only 12 bits
    throttle, telem = unpack_bdshot_value(value_12bit)
    crc = bdshot_crc(value_12bit)
    
    print(f"{prefix}:")
    print(f"  Decimal     : {value_12bit} (0-4095)")
    print(f"  Binary      : 0b{value_12bit:012b}")
    print(f"  Hex         : 0x{value_12bit:03X}")
    print(f"  Throttle    : {throttle} (0-2047)")
    print(f"  Telemetry   : {'Requested' if telem else 'Not requested'}")
    print(f"  CRC (4-bit) : {crc} (0x{crc:01X})")
    print(f"  Full frame  : {value_12bit:012b}{crc:04b} (16 bits sent)")

def decode_bdshot_16bit(frame_16bit: int) -> dict:
    """
    Decode a full 16-bit BDShot frame and validate its CRC.
    
    Args:
        frame_16bit: Integer representing the full 16-bit frame (0 to 65535)
                     Usually: [telemetry_bit][throttle_11bit][crc_4bit]
    
    Returns:
        Dictionary with decoded values and validation status.
    """
    frame_16bit &= 0xFFFF  # Mask to 16 bits
    
    value_12bit = (frame_16bit >> 4) & 0xFFF        # Extract bits 15:4 → 12-bit payload
    received_crc = frame_16bit & 0x0F                # Extract lower 4 bits → CRC
    
    calculated_crc = bdshot_crc(value_12bit)
    crc_valid = (received_crc == calculated_crc)
    
    throttle, telemetry_request = unpack_bdshot_value(value_12bit)
    
    return {
        "frame_16bit": frame_16bit,
        "value_12bit": value_12bit,
        "throttle": throttle,
        "telemetry_request": telemetry_request,
        "received_crc": received_crc,
        "calculated_crc": calculated_crc,
        "crc_valid": crc_valid,
        "full_binary": f"{frame_16bit:016b}"
    }

def print_bdshot_decode(frame_16bit: int):
    """Pretty-print the decoded 16-bit BDShot frame."""
    result = decode_bdshot_16bit(frame_16bit)
    
    print("BDShot 16-bit Frame Decode:")
    print(f"  Full frame (hex)     : 0x{result['frame_16bit']:04X}")
    print(f"  Full frame (bin)     : {result['full_binary']}")
    print(f"  12-bit payload (hex) : 0x{result['value_12bit']:03X}")
    print(f"  Throttle             : {result['throttle']} (0-2047)")
    print(f"  Telemetry request    : {'Yes' if result['telemetry_request'] else 'No'}")
    print(f"  Received CRC         : {result['received_crc']} (0x{result['received_crc']:X})")
    print(f"  Calculated CRC       : {result['calculated_crc']} (0x{result['calculated_crc']:X})")
    print(f"  CRC Valid            : {'✓ YES' if result['crc_valid'] else '✗ NO (corrupted!)'}")

# def bdshot_check_checksum(value: int) -> bool:
#     """
#     Checks the checksum of a 16-bit BDShot frame.
    
#     Returns True if the checksum is valid, False otherwise.
#     This replicates the C function by computing the XOR over nibbles and checking if the result & 0x0F == 0x0F.
#     """
#     return ((value ^ (value >> 4) ^ (value >> 8) ^ (value >> 12)) & 0x0F) == 0x0F


# def calculate_bdshot_checksum(value: int, telemetry_request: bool = False) -> int:
#     """
#     Calculates the 4-bit checksum for BDShot.
    
#     Packs the value (throttle/special command) and telemetry request into a 12-bit value,
#     then computes the inverted CRC.
#     """
#     if not (0 <= value <= 2047):
#         raise ValueError("Value must be between 0 and 2047")
#     value_12bit = (1 if telemetry_request else 0) << 11 | value
#     return (~(value_12bit ^ (value_12bit >> 4) ^ (value_12bit >> 8))) & 0x0F


# def prepare_bdshot_package(value: int, telemetry_request: bool = False) -> int:
#     """
#     Prepares a 16-bit BDShot package from an input value (0-2047).
    
#     Value can be 0-47 for special commands or 48-2047 for throttle.
#     Computes checksum and packs into 16-bit frame with correct bit positioning.
#     """
#     if not (0 <= value <= 2047):
#         raise ValueError("Value must be between 0 and 2047")
#     value_12bit = (1 if telemetry_request else 0) << 11 | value
#     checksum = calculate_bdshot_checksum(value, telemetry_request)
#     return (value_12bit << 4) | checksum

def bdshot_check_checksum(value: int) -> bool:
    """
    Checks the checksum of a 16-bit BDShot frame.
    
    Returns True if the checksum is valid, False otherwise.
    This replicates the C function by computing the XOR over nibbles and checking if the result & 0x0F == 0x0F.
    """
    return ((value ^ (value >> 4) ^ (value >> 8) ^ (value >> 12)) & 0x0F) == 0x0F


# def calculate_bdshot_checksum(value: int) -> int:
#     """
#     Calculates the 4-bit checksum for BDShot.
    
#     Assumes telemetry request is False, uses value directly as 11-bit throttle/special command (0-2047).
#     Computes the inverted CRC on the 12-bit value (with telemetry bit 0).
#     """
#     if not (0 <= value <= 2047):
#         return 0
#     value_12bit = value
#     return (~(value_12bit ^ (value_12bit >> 4) ^ (value_12bit >> 8))) & 0x0F

def calculate_bdshot_checksum(value: int) -> int:
    """
    Calculates the 4-bit CRC for BDShot (Bidirectional DShot) protocol.
    
    The input is a 12-bit value consisting of:
    - 11 bits: throttle value (0-2047)
    - 1 bit: telemetry request bit (usually shifted into the 12th bit)
    
    This function replicates the C code:
    crc = value ^ (value >> 4) ^ (value >> 8)
    crc = ~crc
    return crc & 0x0F
    
    Returns the 4-bit CRC as an integer (0-15).


    C code equivalent:
    static uint8_t bdshot_crc(uint16_t value_12bit) {
        uint16_t crc = value_12bit ^ (value_12bit >> 4) ^ (value_12bit >> 8);
        crc = ~crc;
        return (uint8_t)(crc & 0x0F);
    }
    """
    crc = value ^ (value >> 4) ^ (value >> 8)
    crc = ~crc
    return crc & 0x0F

def pack_telemetry_bit_to_value(value: int, telemetry_request: bool = False) -> int:
    """
    Pack value (0-2047) and telemetry request bit into a 12-bit value.
    
    Args:
        value: Throttle value (0 to 2047)
        telemetry_request: True if requesting telemetry, False otherwise
    
    Returns:
        12-bit integer (0 to 4095)
    
    Raises:
        ValueError if value is out of range
    """
    if not (0 <= value <= 2047):
        raise ValueError("Throttle value must be between 0 and 2047")
    
    telem_bit = 1 if telemetry_request else 0
    value_12bit = (value << 1) | telem_bit
    return value_12bit


def prepare_bdshot_package(value: int) -> int:
    """
    Prepares a 16-bit BDShot package from an input value (0-2047).
    
    Value can be 0-47 for special commands or 48-2047 for throttle.
    Assumes telemetry request is False (telemetry_bit = 0).
    Computes CRC and packs into 16-bit frame: [throttle_11bit][telemetry_bit][crc_4bit]
    
    Args:
        value: Input value (0-2047)
    
    Returns:
        16-bit integer ready for transmission (0-65535)
    """
    if not (0 <= value <= 2047):
        return 0
    
    # Pack throttle value (11 bits) and telemetry bit (0) into 12-bit value
    # New format: throttle value << 1 | telemetry_value_bit  → [throttle_value_11][telemetry_1]
    value_12bit = pack_telemetry_bit_to_value(value, 0)
    
    # Calculate 4-bit CRC over the 12-bit payload
    checksum = bdshot_crc(value_12bit)  # assuming bdshot_crc is the existing function
    
    # Combine: value_12bit shifted left by 4 bits, OR with checksum
    frame_16bit = (value_12bit << 4) | checksum
    
    return frame_16bit