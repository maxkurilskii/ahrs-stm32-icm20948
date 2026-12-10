from src.communication.com_protocol_codes import PROTOTOL_START_BYTE
from src.communication.crc16 import calculate_crc16


class ProtocolEncoder:
    """Builds binary UART frames according to the STM32 protocol."""
         
    @staticmethod
    def build_message(msg_code_val: int, data: bytes) -> bytes:
        """
        Build a UART frame containing the message code and payload.

        The resulting frame has the following format:
            [START][MSG_CODE][DATA_LEN][DATA][CRC_H][CRC_L]

        Args:
            msg_code: Protocol message identifier.
            data: Message payload.

        Returns:
            Encoded UART frame as bytes.
        """
        tx_frame = bytearray()
        tx_frame.extend([PROTOTOL_START_BYTE, 
                        msg_code_val, 
                        len(data),
                        *data])
        crc16_val = calculate_crc16(tx_frame)
        crc16_h = (crc16_val >> 8) & 0xFF
        crc16_l = crc16_val & 0xFF
        tx_frame.extend([crc16_h, crc16_l])
        return bytes(tx_frame)



def main():
    enc = ProtocolEncoder()
    pld = bytearray()
    req_id = 1
    control_cmd = 0x02 # handshake
    err_code = 0x00
    pld.extend(req_id.to_bytes(2, 'little'))
    pld.extend([control_cmd, err_code])

    import time
    reference_time_us = time.time_ns() // 10**3 # int object in the end
    pld.extend(reference_time_us.to_bytes(8, byteorder='little')) # cast to uint64 in little-endian
    
    raw_bytes = enc.build_message(0x09, bytes(pld))
    print(raw_bytes)
    print(raw_bytes.hex(' '))
if __name__ == "__main__":
    main()