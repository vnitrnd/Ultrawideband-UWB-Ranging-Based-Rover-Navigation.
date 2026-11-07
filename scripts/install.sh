#!/usr/bin/env bash
# One-command installer for the UWB rover (Linux / macOS / WSL / Git-Bash).
#
#   ./scripts/install.sh all               flash the rover tag, then anchors A0..A3 one by one
#   ./scripts/install.sh tag [PORT]        flash only the rover tag
#   ./scripts/install.sh anchor N [PORT]   flash only anchor N (0..3)
#
# Your WiFi name/password are asked for (or set them first:  WIFI_SSID="MyWiFi" WIFI_PASS="secret" ./scripts/install.sh all)
# The sketches in firmware/ are NOT changed: a temporary copy in scripts/build/ gets your WiFi data and the anchor number.
# First run needs internet (downloads arduino-cli, the ESP32 core and the libraries).
set -euo pipefail
cd "$(dirname "$0")"
FQBN="esp32:esp32:esp32s3"
TAG_SRC="../firmware/rover_tag/esp32s3_rover_web_autodetect_IMU/esp32s3_rover_web_autodetect_IMU.ino"
ANC_SRC="../firmware/anchor/esp32s3_anchor_survey/esp32s3_anchor_survey.ino"

need() { command -v "$1" >/dev/null 2>&1; }
if ! need arduino-cli; then
  echo ">> arduino-cli not found - installing into scripts/bin"
  mkdir -p bin
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR="$PWD/bin" sh
  export PATH="$PWD/bin:$PATH"
fi

echo ">> Installing ESP32 board package and libraries (first run only)"
arduino-cli config init --overwrite >/dev/null 2>&1 || true
arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install "ESP Async WebServer" "Async TCP" "ArduinoJson@7.4.3" \
  "Adafruit GFX Library@1.11.7" "Adafruit BusIO@1.14.4" "Adafruit SSD1306@2.5.7"

# ask for WiFi if not given
if [ -z "${WIFI_SSID:-}" ]; then
  read -r -p "WiFi name (2.4 GHz network the boards and your phone will use): " WIFI_SSID
  read -r -s -p "WiFi password: " WIFI_PASS; echo
fi

detect_port() { arduino-cli board list | awk 'NR>1 && $1 ~ /(tty|COM|cu\.)/ {print $1; exit}'; }

# prepare <source.ino> <name> [anchor_index]  ->  build/<name>/<name>.ino with WiFi and index filled in
prepare() {
  local src="$1" name="$2" idx="${3:-}" dir="build/$2"
  rm -rf "$dir"; mkdir -p "$dir"; cp "$src" "$dir/$name.ino"
  local ssid_esc pass_esc
  # 1) make the text safe inside a C string ( \ and " ),  2) make it safe as a sed replacement ( \ & | )
  ssid_esc=$(printf '%s' "$WIFI_SSID" | sed -e 's/\\/\\\\/g' -e 's/"/\\"/g' | sed -e 's/[\\&|]/\\&/g')
  pass_esc=$(printf '%s' "${WIFI_PASS:-}" | sed -e 's/\\/\\\\/g' -e 's/"/\\"/g' | sed -e 's/[\\&|]/\\&/g')
  sed -i.bak -E "s|^const char \*ssid *= *\"[^\"]*\"|const char *ssid = \"${ssid_esc}\"|" "$dir/$name.ino"
  sed -i.bak -E "s|^const char \*password *= *\"[^\"]*\"|const char *password = \"${pass_esc}\"|" "$dir/$name.ino"
  if [ -n "$idx" ]; then
    sed -i.bak -E "s|^#define ANCHOR_INDEX [0-9]+|#define ANCHOR_INDEX ${idx}|" "$dir/$name.ino"
  fi
  rm -f "$dir"/*.bak
}

flash() {  # flash <name> <port>
  local name="$1" port="${2:-}"
  [ -n "$port" ] || port="$(detect_port)"
  [ -n "$port" ] || { echo "!! No board found. Use a data USB cable; hold BOOT, tap RESET, release BOOT; then retry."; exit 1; }
  echo ">> Compiling $name"
  arduino-cli compile --fqbn "$FQBN" "build/$name"
  echo ">> Uploading to $port"
  arduino-cli upload -p "$port" --fqbn "$FQBN" "build/$name"
}

flash_tag()    { prepare "$TAG_SRC" esp32s3_rover_web_autodetect_IMU; flash esp32s3_rover_web_autodetect_IMU "${1:-}"; }
flash_anchor() { prepare "$ANC_SRC" esp32s3_anchor_survey "$1"; flash esp32s3_anchor_survey "${2:-}"; }

case "${1:-all}" in
  tag)    flash_tag "${2:-}" ;;
  anchor) [ -n "${2:-}" ] || { echo "usage: $0 anchor N [PORT]"; exit 1; }; flash_anchor "$2" "${3:-}" ;;
  all)
    for i in 0 1 2 3; do
      read -r -p "Plug in ANCHOR A$i (unplug the previous board) and press Enter... " _
      flash_anchor "$i"
      echo ">> Label this board A$i with tape."
    done
    read -r -p "Plug in the ROVER TAG board and press Enter... " _; flash_tag
    echo ">> Done. Power the anchors, then the rover, and open the IP address shown on the rover's screen in a browser." ;;
  *) echo "usage: $0 [all|tag|anchor N] [PORT]"; exit 1 ;;
esac
