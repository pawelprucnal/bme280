import time
from micropython import const

BME280_I2CADDR = const(0x76)
BME280_OSAMPLE_1 = const(1)
BME280_FILTER_off = const(0)

class BME280:
    def __init__(self, mode=BME280_OSAMPLE_1, address=BME280_I2CADDR, i2c=None):
        self.address = address
        self.i2c = i2c
        self.dig_T1 = self._read_u16le(0x88)
        self.dig_T2 = self._read_s16le(0x8A)
        self.dig_T3 = self._read_s16le(0x8C)
        self.dig_P1 = self._read_u16le(0x8E)
        self.dig_P2 = self._read_s16le(0x90)
        self.dig_P3 = self._read_s16le(0x92)
        self.dig_P4 = self._read_s16le(0x94)
        self.dig_P5 = self._read_s16le(0x96)
        self.dig_P6 = self._read_s16le(0x98)
        self.dig_P7 = self._read_s16le(0x9A)
        self.dig_P8 = self._read_s16le(0x9C)
        self.dig_P9 = self._read_s16le(0x9E)
        self.dig_H1 = self._read_u8(0xA1)
        self.dig_H2 = self._read_s16le(0xE1)
        self.dig_H3 = self._read_u8(0xE3)
        self.dig_H4 = (self._read_u8(0xE4) << 4) | (self._read_u8(0xE5) & 0x0F)
        self.dig_H5 = (self._read_u8(0xE6) << 4) | (self._read_u8(0xE5) >> 4)
        self.dig_H6 = self._read_s8(0xE7)
        self.i2c.writeto_mem(self.address, 0xF2, bytes([mode]))
        self.i2c.writeto_mem(self.address, 0xF4, bytes([mode << 5 | mode << 2 | 3]))
        self.t_fine = 0

    def _read_u8(self, reg):
        return self.i2c.readfrom_mem(self.address, reg, 1)[0]

    def _read_s8(self, reg):
        v = self._read_u8(reg)
        return v if v < 128 else v - 256

    def _read_u16le(self, reg):
        d = self.i2c.readfrom_mem(self.address, reg, 2)
        return d[0] | (d[1] << 8)

    def _read_s16le(self, reg):
        v = self._read_u16le(reg)
        return v if v < 32768 else v - 65536

    def read_compensated_data(self):
        d = self.i2c.readfrom_mem(self.address, 0xF7, 8)
        raw_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4)
        raw_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4)
        raw_h = (d[6] << 8) | d[7]

        var1 = ((((raw_t >> 3) - (self.dig_T1 << 1))) * self.dig_T2) >> 11
        var2 = (((((raw_t >> 4) - self.dig_T1) * ((raw_t >> 4) - self.dig_T1)) >> 12) * self.dig_T3) >> 14
        self.t_fine = var1 + var2
        temp = (self.t_fine * 5 + 128) >> 8

        var1 = self.t_fine - 128000
        var2 = var1 * var1 * self.dig_P6
        var2 = var2 + ((var1 * self.dig_P5) << 17)
        var2 = var2 + (self.dig_P4 << 35)
        var1 = ((var1 * var1 * self.dig_P3) >> 8) + ((var1 * self.dig_P2) << 12)
        var1 = (((1 << 47) + var1) * self.dig_P1) >> 33
        if var1 == 0: p = 0
        else:
            p = 1048576 - raw_p
            p = (((p << 31) - var2) * 3125) // var1
            var1 = (self.dig_P9 * (p >> 13) * (p >> 13)) >> 25
            var2 = (self.dig_P8 * p) >> 19
            p = ((p + var1 + var2) >> 8) + (self.dig_P7 << 4)

        h = self.t_fine - 76800
        h = (((((raw_h << 14) - (self.dig_H4 << 20) - (self.dig_H5 * h)) + 16384) >> 15) *
             (((((((h * self.dig_H6) >> 10) * (((h * self.dig_H3) >> 11) + 32768)) >> 10) + 2097152) *
               self.dig_H2 + 8192) >> 14))
        h = h - (((((h >> 15) * (h >> 15)) >> 7) * self.dig_H1) >> 4)
        h = 0 if h < 0 else h
        h = 419430400 if h > 419430400 else h
        hum = h >> 12

        return temp, p, hum