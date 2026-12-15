# Load Cell Ros Node

The load cell is read by a NAU7802 24-bit ADC on I2C bus 1 (`/dev/i2c-1`) at the fixed address 0x2A. To verify that the chip is detected in Ubuntu run:

```sudo i2cdetect -y -r 1```

This should print a chip address at 2a. Note that the i2c-tools ubuntu package is required for the above command.

The node uses only the Python standard library (it opens `/dev/i2c-1` directly), so nothing needs installing.

## Running

Build and launch:

```
$ cd loadcell_ws && catkin_make
$ source devel/setup.bash
$ roslaunch loadcell_nau7802 loadcell.launch
```

To verify the data is being published run:

```$ rostopic echo /loadcell/raw```

or check the rate (should be about 80 Hz):

```$ rostopic hz /loadcell/raw```

The values are raw signed ADC counts (gain 128, -8388608 to 8388607). They are not tared or scaled yet: press on the load cell and the number should move, and the sign shows which direction is compression.
