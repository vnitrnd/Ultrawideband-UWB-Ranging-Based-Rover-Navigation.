# Pin map and wiring checklist (rover / tag board)

![Wiring diagram](wiring.png)

(`wiring.svg` is the same diagram as a vector file.)

## Pin map (all ESP32-S3 GPIO numbers)

| Signal | GPIO | What it connects to |
|---|---|---|
| UWB UART RX / TX | 18 / 17 | on the board: AT commands and `AT+RANGE` lines (115200 baud) |
| UWB module reset | 16 | on the board: kept HIGH by the sketch |
| OLED SDA / SCL | 39 / 38 | on the board: SSD1306 at I2C 0x3C |
| MPU6050 SDA / SCL | 41 / 42 | gyro/accelerometer at I2C 0x68 |
| MPU6050 AD0 | 40 | driven LOW by the code so the address is 0x68 |
| Left driver IN1 / IN2 / PWM | 5 / 6 / 7 | L298N: IN1 / IN2 / ENA, TB6612FNG: AIN1 / AIN2 / PWMA |
| Right driver IN1 / IN2 / PWM | 8 / 9 / 10 | L298N: IN3 / IN4 / ENB, TB6612FNG: BIN1 / BIN2 / PWMB |
| Battery voltage (ADC) | 4 | middle of a 100 k / 20 k divider, see below |

The anchors use only the on-board UWB UART, reset and OLED pins: they need **no wiring**, only USB power.

## Wiring checklist (rover)

1. **Motor driver:** wire the six signals above; join the driver's logic ground to the ESP32 ground; battery + goes to the driver's motor supply (VM / 12 V) **through the switch and fuse**.
   The two left wheels share one driver channel and the two right wheels share the other.
2. **MPU6050:** VCC to 3V3, GND to GND, SDA to GPIO 41, SCL to GPIO 42, AD0 to GPIO 40 (the code drives it LOW). Mount it flat, chip face up, firmly fixed, away from the motors.
3. **Power for the ESP32-S3 board:** battery pack to the buck converter's DC input; its USB-A output goes to the board's USB port (this board has no VIN pin). **Measure 5 V with a meter before plugging in.**
4. **Battery monitor** (so the page can show the charge): pack (+) to R1 = 100 k, R1 to R2 = 20 k, R2 to GND. GPIO 4 connects to the middle point; add 100 nF from the middle point to GND. Connect R1 to the pack **before** the buck converter. Never let the ADC pin see more than 3.3 V.
5. **Common ground:** battery −, buck converter GND, ESP32 GND, MPU6050 GND and driver GND are all joined.
6. **Anchors:** USB power only (power bank or 5 V adapter).

## Battery size in the code

The monitor is set for a pack of **4 Li-ion cells in series (4S, 12.6 to 16.8 V)**: `BATT_CELLS 4`, divider 100 k / 20 k (÷6, so 16.8 V gives 2.8 V at the pin).
For another pack size change `BATT_CELLS` (and check the divider keeps the pin below 3.3 V). If the percentage disagrees with a multimeter, trim `BATT_CAL`.

## Changing pins

Motor pins are the `M_L_IN1 … M_R_PWM` lines at the top of the ROVER section of the tag sketch; battery pin and divider values are `BATT_ADC_PIN`, `BATT_R_TOP_OHM`, `BATT_R_BOTTOM_OHM`. ADC1 pins (GPIO 1 to 4) are the only reliable choice for the battery reading while WiFi is on.
