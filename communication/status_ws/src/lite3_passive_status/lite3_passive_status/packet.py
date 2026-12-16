"""Conservative identification of the previously observed Lite3 status packet."""
import struct

def is_expected_status(data: bytes) -> bool:
    # Only identify the known framing; bytes inside the payload remain opaque.
    if len(data) != 220:
        return False
    msg_id, payload_len, header_flag = struct.unpack_from('<III', data, 0)
    return (msg_id, payload_len, header_flag) == (0x0901, 208, 1)
