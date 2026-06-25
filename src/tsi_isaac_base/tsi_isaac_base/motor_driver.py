"""
motor_driver.py
===============
Thin Python wrapper around the SMBus I2C API for the Quad-MD motor board
(address 0x26, vendor packing MSB->LSB for signed int16 on 0x07 and the
0x10..0x13 encoder-delta registers).

This module is bus-level only; it does not know about ROS.
"""

import smbus
import struct
import time
from typing import List

MOTOR_MODEL_ADDR = 0x26

# Registers
MOTOR_TYPE_REG        = 0x01
MOTOR_DEADZONE_REG    = 0x02
MOTOR_PLUSELINE_REG   = 0x03
MOTOR_PLUSEPHASE_REG  = 0x04
WHEEL_DIA_REG         = 0x05
PWM_CONTROL_REG       = 0x07
READ_TEN_M1_ENCODER_REG = 0x10   # 0x10..0x13


class MotorDriver:
    """
    Quad-MD driver for the Isaac Manual mobile base.

    - Configure Mode 1 parameters (520 motor)
    - Control via PWM_CONTROL_REG (0x07) using vendor MSB->LSB packing
    - Read real-time encoder delta via 0x10..0x13 (signed 16-bit, MSB->LSB)
    """

    def __init__(self, bus_id: int = 1, addr: int = MOTOR_MODEL_ADDR):
        self.bus = smbus.SMBus(bus_id)
        self.addr = addr

    # ---------- I2C ----------
    def _write(self, reg: int, data: List[int]) -> None:
        self.bus.write_i2c_block_data(self.addr, reg, data)

    def _read(self, reg: int, length: int) -> List[int]:
        return self.bus.read_i2c_block_data(self.addr, reg, length)

    @staticmethod
    def _float_to_bytes_le(f: float) -> List[int]:
        return list(struct.pack("<f", f))

    @staticmethod
    def _clamp(v: int, lo: int, hi: int) -> int:
        if v < lo:
            return lo
        if v > hi:
            return hi
        return v

    # ---------- Mode 1 config ----------
    def configure_mode1(self) -> None:
        # Mirrors vendor set_motor_parameter() for MOTOR_TYPE == 1
        self._write(MOTOR_TYPE_REG, [1]);                                        time.sleep(0.1)
        self._write(MOTOR_PLUSEPHASE_REG, [(30 >> 8) & 0xFF, 30 & 0xFF]);        time.sleep(0.1)
        self._write(MOTOR_PLUSELINE_REG,  [(11 >> 8) & 0xFF, 11 & 0xFF]);        time.sleep(0.1)
        self._write(WHEEL_DIA_REG,        self._float_to_bytes_le(97.00));      time.sleep(0.1)
        self._write(MOTOR_DEADZONE_REG,   [(1600 >> 8) & 0xFF, 1600 & 0xFF]);    time.sleep(0.1)

    # ---------- PWM control (vendor packing: MSB then LSB) ----------
    def control_pwm(self, m1: int, m2: int, m3: int, m4: int, limit: int = 2000) -> None:
        """Writes PWM command to 0x07. Vendor format: MSB then LSB per int16."""
        m1 = self._clamp(int(m1), -limit, limit)
        m2 = self._clamp(int(m2), -limit, limit)
        m3 = self._clamp(int(m3), -limit, limit)
        m4 = self._clamp(int(m4), -limit, limit)
        pwms = [
            (m1 >> 8) & 0xFF, m1 & 0xFF,
            (m2 >> 8) & 0xFF, m2 & 0xFF,
            (m3 >> 8) & 0xFF, m3 & 0xFF,
            (m4 >> 8) & 0xFF, m4 & 0xFF,
        ]
        self._write(PWM_CONTROL_REG, pwms)

    def stop(self) -> None:
        self.control_pwm(0, 0, 0, 0)

    # ---------- Encoder delta (vendor format: MSB then LSB) ----------
    def read_10_encoder(self) -> List[int]:
        """
        Reads real-time encoder delta from 0x10..0x13.
        Each motor: 2 bytes, MSB then LSB, signed 16-bit.
        """
        vals: List[int] = []
        for i in range(4):
            reg = READ_TEN_M1_ENCODER_REG + i
            b = self._read(reg, 2)
            v = (b[0] << 8) | b[1]
            if v & 0x8000:
                v -= 0x10000
            vals.append(v)
        return vals
