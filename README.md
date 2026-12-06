# UWB Rover Navigation

A small four-wheel robot that knows where it is indoors and drives, in a straight line, to any point you click on a web page.
Four fixed **anchor** boards around the room measure their distance to the rover with **UWB** (ultra-wideband radio, accurate to about ±10 cm). The rover works out its position, checks its heading with a gyro, and drives to the point you choose. You control everything from a phone or laptop browser: no app, no internet.

<p align="center"><img src="images/photo-arena.jpg" width="50%"></p>

<p align="center"><img src="images/ui-drive.jpg" width="80%"></p>

## Demo


https://github.com/user-attachments/assets/4bf764b6-b0f0-4dce-bab4-6fbaf618586c


[Watch the demo video](https://github.com/vnitrnd/Ultrawideband-UWB-Ranging-Based-Rover-Navigation./releases/download/v1.0/Demo.Video.mp4)


## Contents
1. [What is in this repository](#what-is-in-this-repository)
2. [Step 1: Get the parts](#step-1-get-the-parts)
3. [Step 2: Download the code](#step-2-download-the-code)
4. [Step 3: Wire the rover](#step-3-wire-the-rover)
5. [Step 4: Put the software on the boards](#step-4-put-the-software-on-the-boards) (one-click or Arduino IDE)
6. [Step 5: Check that it works](#step-5-check-that-it-works)
7. [Step 6: Set up the room and drive](#step-6-set-up-the-room-and-drive)
8. [If something goes wrong](#if-something-goes-wrong)
9. [Good to know](#good-to-know)


* **Hardware:** 5 × ESP32-S3 + DW3000 UWB boards (1 rover "tag" + 4 anchors), MPU6050 gyro, motor driver, 4WD chassis.
* **Software:** two Arduino sketches (anchor and rover). The rover hosts the web page by itself.
* **You will need:** about 2 to 3 hours the first time, a computer, a USB data cable and basic soldering or jumper wires.

> New to this? Follow Steps 1 to 6 in order. Every step has a check at the end so you know it worked.

## What is in this repository

```
uwb-rover-navigation/
├── firmware/
│   ├── anchor/esp32s3_anchor_survey/            anchor program (same file for all 4 anchors)
│   └── rover_tag/esp32s3_rover_web_autodetect_IMU/   rover program (also serves the web page)
├── scripts/            install.sh (Linux/macOS) and install.bat (Windows): one-click install + upload
├── hardware/           wiring diagram, pin map, bill of materials, 3D-printable enclosure
├── docs/               User Manual (PDF + LaTeX source)
└── images/             pictures used in this page
```

---

## Step 1: Get the parts

Full list with specifications: [`hardware/BOM.md`](hardware/BOM.md). In short:

| Qty | Part |
|---|---|
| 5 | ESP32-S3 + UWB (DW3000) board, Makerfabs MaUWB (4 anchors + 1 rover) |
| 4 | USB power for the anchors (power bank or 5 V adapter) and a stand / tripod each |
| 1 | 4WD chassis with 4 DC gear motors |
| 1 | Motor driver, L298N or TB6612FNG |
| 1 | MPU6050 (GY-521) gyro board |
| 4 | Li-ion cells in series (4S), charger, switch, fuse |
| 1 | Buck converter (battery to 5 V, USB-A output) |
| 1 set | Resistors 100 k and 20 k, capacitor 100 nF (battery meter) |
| 1 | 2.4 GHz WiFi router, phone or laptop, tape measure |

**Safety:** lithium cells can start a fire if shorted or charged wrongly. Use a proper charger, add a fuse, and switch the battery off whenever you change wiring.

## Step 2: Download the code

**Option A: no tools needed**
1. On this GitHub page click the green **Code** button, then **Download ZIP**.
2. Unzip it somewhere easy to find, for example `Documents/uwb-rover-navigation`.

**Option B: with Git**
```bash
git clone https://github.com/<your-username>/<repo-name>.git
cd <repo-name>
```

✅ *Check:* you can see the folders `firmware`, `scripts`, `hardware` and `docs`.

## Step 3: Wire the rover

The four **anchors need no wiring**: each is just a board powered over USB. Only the **rover** is wired.

![Wiring diagram](hardware/wiring.png)

Pin map (ESP32-S3 GPIO numbers):

| Signal | GPIO | Connects to |
|---|---|---|
| Left driver IN1 / IN2 / PWM | 5 / 6 / 7 | L298N: IN1 / IN2 / ENA, TB6612: AIN1 / AIN2 / PWMA |
| Right driver IN1 / IN2 / PWM | 8 / 9 / 10 | L298N: IN3 / IN4 / ENB, TB6612: BIN1 / BIN2 / PWMB |
| MPU6050 SDA / SCL | 41 / 42 | gyro board |
| MPU6050 AD0 | 40 | gyro board (the code drives it low, address 0x68) |
| Battery voltage (ADC) | 4 | middle of the 100 k / 20 k divider |
| OLED, UWB chip | 39/38, 18/17/16 | already on the board: nothing to wire |

Do it in this order (details in [`hardware/PINOUT.md`](hardware/PINOUT.md)):
1. **Motor driver:** connect the six signal wires above. Left wheels share one channel, right wheels the other. Driver logic ground to the ESP32 ground.
2. **Gyro (MPU6050):** VCC to 3V3, GND to GND, SDA to GPIO 41, SCL to GPIO 42, AD0 to GPIO 40. Mount it **flat, chip face up**, firmly fixed, away from the motors.
3. **Power:** battery → switch + fuse → motor driver supply (VM). Battery → buck converter → its USB-A output → the board's USB port (this board has no VIN pin). **Measure 5 V at the buck output before plugging it in.**
4. **Battery meter:** pack (+) → 100 k → middle point → 20 k → GND; GPIO 4 to the middle point; 100 nF from the middle point to GND. Connect the 100 k to the pack **before** the buck converter.
5. **One common ground:** battery −, buck GND, ESP32 GND, gyro GND and driver GND are all joined.

✅ *Check:* before powering, wires follow the diagram; battery is still **off**; nothing touches the wheels.

## Step 4: Put the software on the boards

You will program **5 boards**: anchors A0, A1, A2, A3 (same program, a different number each) and the rover.
Plug **one board at a time** into your computer with a USB cable that carries data (some cables only charge).

### Option A: one click (recommended)

| Your computer | Do this |
|---|---|
| **Windows** | open the `scripts` folder and double-click **`install.bat`** |
| **Linux / macOS** | open a terminal in the repository folder and run `./scripts/install.sh` |

The script:
1. installs the tool `arduino-cli` if it is missing, then the ESP32 board support and all libraries (needs internet the first time);
2. asks for your **WiFi name and password** (2.4 GHz network); they are put into a temporary copy, never into the repository;
3. asks you to plug in **anchor A0**, then A1, A2, A3, then the **rover**, and compiles and uploads for each.

Other modes: `./scripts/install.sh tag` (only the rover), `./scripts/install.sh anchor 2` (only anchor A2), optional port name at the end (`COM5`, `/dev/ttyACM0`).
**Label each anchor A0 to A3 with tape** as you go.

If a step fails, use Option B (it is the same thing done by hand).

### Option B: Arduino IDE (manual)

**B1. Install the tools**
1. Install **Arduino IDE 2.x** from arduino.cc.
2. *File → Preferences → Additional boards manager URLs*: add
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. *Tools → Board → Boards Manager*: search **esp32** and install **esp32 by Espressif Systems**.
4. *Sketch → Include Library → Manage Libraries*: install these (search the exact name):

| Library | Version |
|---|---|
| ESP Async WebServer (by ESP32Async) | latest |
| Async TCP (by ESP32Async) | latest |
| ArduinoJson | 7.4.3 (any 7.x) |
| Adafruit GFX Library | 1.11.7 |
| Adafruit BusIO | 1.14.4 |
| Adafruit SSD1306 | 2.5.7 |

(WiFi, Wire, ESPmDNS, HTTPClient and Preferences come with the ESP32 package.)

**B2. Board settings** (*Tools* menu)
* **Board:** ESP32S3 Dev Module
* **Port:** the port of the connected board (appears when you plug it in)
* **USB CDC On Boot:** *Enabled*, if the Serial Monitor stays empty (only needed to read messages)

**B3. Upload the four anchors**
1. *File → Open…* and choose `firmware/anchor/esp32s3_anchor_survey/esp32s3_anchor_survey.ino`.
2. Edit these lines near the top:
   ```cpp
   #define ANCHOR_INDEX 0                 // 0, 1, 2 or 3: UNIQUE for every anchor
   const char *ssid     = "YOUR_WIFI_SSID";       // your 2.4 GHz WiFi name
   const char *password = "YOUR_WIFI_PASSWORD";
   ```
3. Click **Upload** (the → button). Wait for *Done uploading*.
4. Unplug, stick a label **A0** on the board.
5. Change `ANCHOR_INDEX` to 1, upload to the next board, label **A1**. Repeat for 2 (A2) and 3 (A3).

**B4. Upload the rover**
1. Open `firmware/rover_tag/esp32s3_rover_web_autodetect_IMU/esp32s3_rover_web_autodetect_IMU.ino`.
2. Edit the **same two WiFi lines** (same network as the anchors).
3. Check the two heights (the defaults are shown) and change them if your set-up differs:
   ```cpp
   const float ANCHOR_Z_CM   = 135.0f;   // anchor height above the floor (cm), all four at the same height
   const float TAG_HEIGHT_CM = 10.0f;    // height of the UWB board on the rover (cm)
   ```
4. Put the rover on the floor, **keep it still**, and click **Upload**.

**If the upload fails:** try another USB cable or port; hold the **BOOT** button, tap **RESET**, release BOOT, and upload again.

✅ *Check:* each upload ends with *Done uploading*. You have 4 labelled anchors and 1 rover.

## Step 5: Check that it works

1. **Anchors:** plug each into power (power bank or adapter). After about 15 seconds its screen shows its name (e.g. `A0`) and `Total: 2`.
2. **Rover:** switch the battery on and keep the rover **still for 2 seconds** (the gyro measures its zero then). The small screen shows `Starting`, `Configuring UWB`, `Connecting to WiFi`, then **IDLE**, an **IP address** (like `192.168.1.50`) and `Anchors not set` the first time.
3. On a phone or laptop on the **same WiFi**, open a browser and type `http://uwbtag.local`. You can also try with IP address (`http://192.168.1.__`). (if the former one does not work on any phone).

<p align="center"><img src="images/ui-start.jpg" width="80%"></p>

✅ *Check:* the page opens and says **Connected to Tag** in green.

*Optional, for debugging:* connect the rover to a computer and open the Serial Monitor at 115200 baud. Expected lines include `I2C scan SDA=39 SCL=38: 0x3C`, `I2C scan SDA=41 SCL=42: 0x68`, `MPU6050: FOUND at 0x68` and `WiFi connected. IP: 192.168.x.y`.

## Step 6: Set up the room and drive

Short version (the [User Manual](docs/UWB_Rover_User_Manual.pdf) has every detail, pictures and troubleshooting):

1. **Place the 4 anchors** at the corners of a rectangle (for example 6 m × 4 m), about the same height, antennas pointing inward, numbered **counter-clockwise: A0 bottom-left, A1 bottom-right, A2 top-right, A3 top-left**. Power them first.
2. **Calibrate:** press **Calibration** on the page. The anchors measure each other and the map appears by itself after 1 to 2 minutes. (The default heights are 135 cm for anchors and 10 cm for the rover; if yours differ, use **Manual** to enter them first, see the manual.)
3. **Check:** carry the rover by hand; the red dot must follow it and *Residual error* must be green or orange.
4. **Test the motors** once: **Setup & Test Drive** → Forward must go forward, Spin Left must turn counter-clockwise. Fix with the *Invert* / *Swap* boxes, then **Save Settings**.
5. **Drive:** click a point inside the blue outline on the map, press **Set Destination & Start**. The rover turns, drives there and shows **ARRIVED**.
6. **Stop any time** with the red **Abort** button or the battery switch.

<p align="center"><img src="images/ui-map.jpg" width="80%"></p>

<p align="center"><img src="images/ui-auto.jpg" width="80%"></p>

> **Safety:** the rover has no obstacle sensors. Keep 1 m of clear floor around it, stay next to it, keep a hand near **Abort**.

## If something goes wrong

| Problem | Try this |
|---|---|
| Upload fails or no port appears | Data USB cable; another port; hold BOOT, tap RESET, upload again |
| Rover screen says `WiFi NOT connected` | Wrong WiFi name/password in the sketch, or a 5 GHz-only network. The ESP32-S3 needs **2.4 GHz**. Re-upload with the right details |
| Page does not open | Phone must be on the same WiFi. Use the **IP number** from the rover screen, not the name |
| Map is empty / no distances | Power all four anchors first, wait 15 s, keep antennas clear of metal and people |
| Calibration fails ("not enough anchors") | Check every anchor shows its name; wait a minute and retry. Giving the five boards fixed IP addresses in the router (and typing them into `ANCHOR_IP_FALLBACK` in the rover sketch and `TAG_IP_FALLBACK` in the anchor sketch) makes it reliable |
| Position jumps / residual is red | Wrong heights, a moved anchor, or something blocking the radio. Fix, then press **Calibration** again |
| Rover goes backward or turns the wrong way | Test Drive panel: **Invert LEFT/RIGHT motor** and **Swap LEFT/RIGHT sides** |
| Board resets when the motors start | Weak 5 V supply: check the battery and buck converter |

More in the User Manual, section "If something does not work".

## Good to know

* The sketches in `firmware/` have **no WiFi details** in them (`YOUR_WIFI_SSID`). Never commit your real password to GitHub.
* All five boards use the same constant `UWB_TAG_COUNT 2`; do not change it on only one board.
* The anchor program does not need changing between anchors except `ANCHOR_INDEX`.
* After moving an anchor, press **Calibration** (or **Re-Survey Anchors** when the red warning appears).
* Optional 3D-printed enclosures: [`hardware/enclosure/`](hardware/enclosure/).
* Battery pack size is set in the code (`BATT_CELLS 4`); see [`hardware/PINOUT.md`](hardware/PINOUT.md) for another size.

## Documents
* [User Manual (PDF)](docs/UWB_Rover_User_Manual.pdf): first-time user guide: build, wiring, upload and operation, 27 pages
* Wiring and pin map: [`hardware/PINOUT.md`](hardware/PINOUT.md)
* Bill of materials: [`hardware/BOM.md`](hardware/BOM.md)

## Credits and licence
Add the team names, guide, institute and a licence file (for example MIT) here before publishing.
