@echo off
REM One-click installer for the UWB rover (Windows 10/11).
REM   Double-click for the guided mode, or:  install.bat all | tag [COMx] | anchor N [COMx]
REM Your WiFi name/password are asked for. The sketches in firmware\ are not changed: a temporary copy in scripts\build\ is patched.
REM First run needs internet.
setlocal enabledelayedexpansion
cd /d "%~dp0"
set FQBN=esp32:esp32:esp32s3
set TAG_SRC=..\firmware\rover_tag\esp32s3_rover_web_autodetect_IMU\esp32s3_rover_web_autodetect_IMU.ino
set ANC_SRC=..\firmware\anchor\esp32s3_anchor_survey\esp32s3_anchor_survey.ino

where arduino-cli >nul 2>nul
if errorlevel 1 (
  echo Installing arduino-cli with winget...
  winget install --id ArduinoSA.CLI -e --accept-package-agreements --accept-source-agreements
  echo If arduino-cli is still not found, close this window and run the file again.
  where arduino-cli >nul 2>nul || (pause & exit /b 1)
)

echo Installing ESP32 board package and libraries (first run only)...
arduino-cli config init --overwrite >nul 2>nul
arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install "ESP Async WebServer" "Async TCP" "ArduinoJson@7.4.3" "Adafruit GFX Library@1.11.7" "Adafruit BusIO@1.14.4" "Adafruit SSD1306@2.5.7"

if not defined WIFI_SSID (
  set /p WIFI_SSID=WiFi name (2.4 GHz network the boards and your phone will use): 
  set /p WIFI_PASS=WiFi password: 
)

set MODE=%1
if "%MODE%"=="" set MODE=all
if /i "%MODE%"=="tag"    ( call :flash_tag %2 & goto :end )
if /i "%MODE%"=="anchor" ( call :flash_anchor %2 %3 & goto :end )
if /i "%MODE%"=="all" (
  for %%i in (0 1 2 3) do (
    echo Plug in ANCHOR A%%i ^(unplug the previous board^), then
    pause
    call :flash_anchor %%i
    echo Label this board A%%i with tape.
  )
  echo Plug in the ROVER TAG board, then
  pause
  call :flash_tag
  goto :end
)
echo usage: install.bat [all^|tag^|anchor N] [PORT]
goto :end

:prepare
REM %1 = source .ino, %2 = name, %3 = anchor index (optional)
if exist "build\%2" rmdir /s /q "build\%2"
mkdir "build\%2"
copy /y "%~1" "build\%2\%2.ino" >nul
powershell -NoProfile -Command "$f='build\%2\%2.ino'; $s=$env:WIFI_SSID; $p=$env:WIFI_PASS; $c=Get-Content $f -Raw; $c=[regex]::Replace($c,'(?m)^const char \*ssid\s*=\s*\"[^\"]*\"',{ 'const char *ssid = \"'+$s+'\"' }); $c=[regex]::Replace($c,'(?m)^const char \*password\s*=\s*\"[^\"]*\"',{ 'const char *password = \"'+$p+'\"' }); Set-Content $f $c"
if not "%3"=="" powershell -NoProfile -Command "$f='build\%2\%2.ino'; (Get-Content $f) -replace '^#define ANCHOR_INDEX \d+','#define ANCHOR_INDEX %3' | Set-Content $f"
exit /b 0

:flash
REM %1 = name, %2 = port (optional)
set PORT=%2
if "%PORT%"=="" for /f "skip=1 tokens=1" %%p in ('arduino-cli board list') do if not defined PORT echo %%p| findstr /i "COM" >nul && set PORT=%%p
if "%PORT%"=="" ( echo No board found. Use a data USB cable, hold BOOT, tap RESET, then try again. & exit /b 1 )
arduino-cli compile --fqbn %FQBN% "build\%1" || exit /b 1
arduino-cli upload -p %PORT% --fqbn %FQBN% "build\%1" || exit /b 1
set PORT=
exit /b 0

:flash_tag
call :prepare %TAG_SRC% esp32s3_rover_web_autodetect_IMU
call :flash esp32s3_rover_web_autodetect_IMU %1
exit /b 0

:flash_anchor
call :prepare %ANC_SRC% esp32s3_anchor_survey %1
call :flash esp32s3_anchor_survey %2
exit /b 0

:end
echo Done. Power the anchors, then the rover, and open the IP address shown on the rover's screen in a browser.
pause
