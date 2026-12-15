#!/usr/bin/env python3
"""NAU7802 load cell ADC -> ROS. Publishes raw signed 24-bit counts on /loadcell/raw (std_msgs/Int32).

No tare or scaling yet: watch the raw numbers first, then work out offset and scale.
Talks to /dev/i2c-N directly (standard library only, nothing to install).
Setup follows SparkFun's NAU7802 library defaults: internal LDO 3.3 V, gain 128, 80 samples/s.
"""

import fcntl
import os
import time

import rospy
from std_msgs.msg import Int32

# Registers
PU_CTRL = 0x00
CTRL1 = 0x01
CTRL2 = 0x02
ADCO_B2 = 0x12   # conversion result, 3 bytes MSB first (0x12, 0x13, 0x14)
ADC = 0x15
PGA_PWR = 0x1C
REVISION = 0x1F

# PU_CTRL bits
RR, PUD, PUA, PUR, CS, CR, AVDDS = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x80
# CTRL2 bits
CALS, CAL_ERR = 0x04, 0x08


I2C_SLAVE = 0x0703   # ioctl: set the address for following read()/write() on the bus file


class I2CDevice:
    """Minimal register access on one I2C address."""

    def __init__(self, device, address):
        self.fd = os.open(device, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, address)

    def read(self, reg, n=1):
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, n)

    def write(self, reg, value):
        os.write(self.fd, bytes([reg, value]))

    def close(self):
        os.close(self.fd)


def wait_for(condition, timeout, what):
    end = time.time() + timeout
    while not condition():
        if time.time() > end:
            raise RuntimeError("NAU7802: timed out waiting for " + what)
        time.sleep(0.001)


class NAU7802:
    def __init__(self, dev):
        self.dev = dev

    def read(self, reg):
        return self.dev.read(reg)[0]

    def write(self, reg, value):
        self.dev.write(reg, value)

    def begin(self):
        # Reset all registers, then power up digital + analog and wait for "power up ready"
        self.write(PU_CTRL, RR)
        time.sleep(0.001)
        self.write(PU_CTRL, PUD | PUA)
        wait_for(lambda: self.read(PU_CTRL) & PUR, 0.5, "power up")

        rev = self.read(REVISION) & 0x0F
        if rev != 0x0F:
            rospy.logwarn("NAU7802 revision id 0x%X (expected 0xF): is this the right chip?", rev)

        self.write(CTRL1, (0b100 << 3) | 0b111)                 # LDO 3.3 V, gain 128
        self.write(PU_CTRL, self.read(PU_CTRL) | AVDDS)         # use the internal LDO
        self.write(CTRL2, (self.read(CTRL2) & 0x8F) | (0b011 << 4))  # 80 samples/s
        self.write(ADC, self.read(ADC) | 0x30)                  # turn off CLK_CHP (per datasheet)
        self.write(PGA_PWR, self.read(PGA_PWR) | 0x80)          # enable decoupling cap on channel 2

        # Start conversions, then run the internal offset calibration
        self.write(PU_CTRL, self.read(PU_CTRL) | CS)
        self.write(CTRL2, self.read(CTRL2) | CALS)
        wait_for(lambda: not self.read(CTRL2) & CALS, 1.0, "calibration")
        if self.read(CTRL2) & CAL_ERR:
            raise RuntimeError("NAU7802: calibration error")

    def ready(self):
        return bool(self.read(PU_CTRL) & CR)

    def raw(self):
        b2, b1, b0 = self.dev.read(ADCO_B2, 3)
        value = (b2 << 16) | (b1 << 8) | b0
        return value - (1 << 24) if value & 0x800000 else value   # 24-bit two's complement


def main():
    rospy.init_node("nau7802_node")
    device = rospy.get_param("~device", "/dev/i2c-1")
    address = rospy.get_param("~address", 0x2A)
    pub = rospy.Publisher("raw", Int32, queue_size=10)

    dev = I2CDevice(device, address)
    try:
        adc = NAU7802(dev)
        adc.begin()
        rospy.loginfo("NAU7802 at 0x%02X on %s ready, publishing on %s",
                      address, device, rospy.resolve_name("raw"))
        while not rospy.is_shutdown():
            try:
                if adc.ready():
                    pub.publish(adc.raw())
                else:
                    time.sleep(0.002)   # 80 samples/s = one every 12.5 ms
            except OSError as e:
                rospy.logwarn_throttle(1.0, "NAU7802 I2C error: %s" % e)
                time.sleep(0.01)
    finally:
        dev.close()


if __name__ == "__main__":
    main()
