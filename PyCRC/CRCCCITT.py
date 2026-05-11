"""Minimal CRC-CCITT implementation expected by PyVESC."""


class CRCCCITT:
    def __init__(self, init_value: int = 0):
        self.init_value = init_value & 0xFFFF

    def calculate(self, data: bytes) -> int:
        crc = self.init_value
        for byte in data:
            crc ^= byte << 8
            for _ in range(8):
                if crc & 0x8000:
                    crc = (crc << 1) ^ 0x1021
                else:
                    crc <<= 1
                crc &= 0xFFFF
        return crc
