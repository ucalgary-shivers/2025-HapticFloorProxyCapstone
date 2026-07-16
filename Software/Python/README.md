# Latency testing of the Centralized Haptic Control

The latency_test_hid.py code communicate with the ESP32-S3 by serial connection to the USB-otg port.

1. Flash the firmware 'motor_latency_prototype_hid' in PlatformIO to the ESP32-S3 USB-otg port.
2. power the PCB board with 24V
3. Install the requirement file for python code.
3. Connect the ESP32-S3 USB-otg port to computer, and run the latency_test_hid.py.

You should see the motor oscillating and the terminal display the latency: 

 Motor 1:
    RTT: min=  1.1ms avg=  1.3ms max=  1.9ms p50=  1.3ms p95=  1.4ms p99=  1.4ms n=843
    RTT.a: min=  1.1ms avg=  1.6ms max=  2.5ms p50=  1.5ms p95=  1.9ms p99=  2.2ms n=2000
    ESP: min=  261ms avg=  261ms max=  262ms p50=  261ms p95=  262ms p99=  262ms n=843

  PARAMS:  freq=5.00Hz  amp=1.50  control=1000Hz  print=20Hz

  [+] control+100Hz  [-] control-100Hz  [P] print+5Hz  [p] print-5Hz
  [r] reset stats  [q] quit