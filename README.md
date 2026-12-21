# TCS3448
TCS3448 driver designed for ESP32 systems, in case you another MCU family it should not be too much work to port.
In case somebody does this they can fork this or make a pull request, then I will add it as another branch.

Not every functionality is fully implemented, just the things I needed for my project.
For example the function TCS3448_init, TCS3448_start_measurement, TCS3448_kill_measurement and TCS3448_read_data don't use the FIFO buffer since it wasn't necessary for my application and I didn't have time to waste.
