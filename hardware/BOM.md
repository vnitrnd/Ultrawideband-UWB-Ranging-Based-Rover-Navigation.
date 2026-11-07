# Bill of materials

Everything needed for **1 rover + 4 anchors**. Prices depend on where you buy.

| # | Component | Qty | Key specifications |
|---|---|---|---|
| 1 | ESP32-S3 + UWB board, MaUWB DW3000 (Makerfabs) | 5 | ESP32-S3 (2.4 GHz WiFi), Qorvo DW3000 UWB, channel 5, accuracy about ±10 cm, AT-command firmware on UART 115200, on-board SSD1306 OLED 128×64 (0x3C), USB-C |
| 2 | USB power for the anchors (power bank or 5 V adapter) | 4 | 5 V USB, at least 500 mA per board; anchors run continuously |
| 3 | Pole / tripod / stand for anchors | 4 | rigid, no metal near the antenna; the firmware assumes anchors at 135 cm (`ANCHOR_Z_CM`), all at the same height |
| 4 | 4WD skid-steer rover chassis | 1 | two left wheels share one driver channel, two right wheels the other |
| 5 | DC gear motors | 4 | run from the battery pack |
| 6 | Dual DC motor driver (L298N or TB6612FNG) | 1 | 2 channels, PWM 5 kHz, 8-bit duty |
| 7 | MPU6050 breakout (GY-521 type) | 1 | gyro + accelerometer, I2C 0x68 (AD0 low), 3.3 V; only the yaw gyro axis is used |
| 8 | Li-ion cells, 3.7 V | 4 | in series (4S, 12.6 V to 16.8 V) with a suitable charger |
| 9 | Buck converter XY-3606 (or similar) | 1 | input 9 to 36 V, output 5.2 V / 5 A with USB-A socket; feeds the board's USB port |
| 10 | WiFi router / access point | 1 | **2.4 GHz** (the ESP32-S3 does not use 5 GHz) |
| 11 | Operator device | 1 | any phone or PC with a modern browser |
| 12 | Switch, fuse, connectors, wires | – | main switch on the battery lead; fuse sized for the motors; common ground |
| 13 | 2 resistors (100 k, 20 k) and a 100 nF capacitor | 1 set | battery-voltage divider (GPIO 4) |
| 14 | Tape measure | 1 | for heights and for checking the map |
| 15 | 3D-printed enclosures (optional) | 5 | see `hardware/enclosure/` |
