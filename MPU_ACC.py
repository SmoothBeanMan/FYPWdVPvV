# mpu6050.py
# Minimal MPU-6050 driver for Raspberry Pi 5
import time
from smbus2 import SMBus

class MPU6050:
    PWR_MGMT_1   = 0x6B
    SMPLRT_DIV   = 0x19
    CONFIG       = 0x1A
    GYRO_CONFIG  = 0x1B
    ACCEL_CONFIG = 0x1C
    INT_ENABLE   = 0x38
    ACCEL_XOUT_H = 0x3B
    TEMP_OUT_H   = 0x41
    GYRO_XOUT_H  = 0x43

    def __init__(self, bus=1, address=0x68, accel_range=2, gyro_range=250, dlpf=3, sample_rate_div=19):
        self.address = address
        self.bus = SMBus(bus)

        # Reset & wake
        self._write(self.PWR_MGMT_1, 0x80)
        time.sleep(0.1)
        self._write(self.PWR_MGMT_1, 0x01)

        # Config
        self._write(self.CONFIG, dlpf & 0x07)
        self._write(self.SMPLRT_DIV, sample_rate_div & 0xFF)

        self._set_gyro_range(gyro_range)
        self._set_accel_range(accel_range)

        self.accel_scale = {2:16384.0, 4:8192.0, 8:4096.0, 16:2048.0}[self.accel_range]
        self.gyro_scale  = {250:131.0, 500:65.5, 1000:32.8, 2000:16.4}[self.gyro_range]

        self.gyro_bias = (0.0, 0.0, 0.0)

    def close(self):
        self.bus.close()

    def _write(self, reg, val):
        self.bus.write_byte_data(self.address, reg, val)

    def _read_block(self, reg, length):
        return self.bus.read_i2c_block_data(self.address, reg, length)

    def _set_gyro_range(self, dps):
        mapping = {250:0, 500:1, 1000:2, 2000:3}
        bits = (mapping.get(dps, 0) & 0x03) << 3
        self._write(self.GYRO_CONFIG, bits)
        self.gyro_range = dps

    def _set_accel_range(self, g):
        mapping = {2:0, 4:1, 8:2, 16:3}
        bits = (mapping.get(g, 0) & 0x03) << 3
        self._write(self.ACCEL_CONFIG, bits)
        self.accel_range = g

    @staticmethod
    def _twos_complement(h, l):
        val = (h << 8) | l
        return val - 65536 if val & 0x8000 else val

    def read(self):
        data = self._read_block(self.ACCEL_XOUT_H, 14)
        ax = self._twos_complement(data[0], data[1]) / self.accel_scale
        ay = self._twos_complement(data[2], data[3]) / self.accel_scale
        az = self._twos_complement(data[4], data[5]) / self.accel_scale
        temp_c = self._twos_complement(data[6], data[7]) / 340.0 + 36.53
        gx = self._twos_complement(data[8], data[9])   / self.gyro_scale - self.gyro_bias[0]
        gy = self._twos_complement(data[10], data[11]) / self.gyro_scale - self.gyro_bias[1]
        gz = self._twos_complement(data[12], data[13]) / self.gyro_scale - self.gyro_bias[2]
        return {"accel": (ax, ay, az), "gyro": (gx, gy, gz), "temp_c": temp_c}

    def calibrate_gyro(self, samples=500, delay=0.002):
        sx = sy = sz = 0.0
        for _ in range(samples):
            gblk = self._read_block(self.GYRO_XOUT_H, 6)
            gx = self._twos_complement(gblk[0], gblk[1])
            gy = self._twos_complement(gblk[2], gblk[3])
            gz = self._twos_complement(gblk[4], gblk[5])
            sx += gx; sy += gy; sz += gz
            time.sleep(delay)
        self.gyro_bias = (sx/samples/self.gyro_scale,
                          sy/samples/self.gyro_scale,
                          sz/samples/self.gyro_scale)
        return self.gyro_bias
