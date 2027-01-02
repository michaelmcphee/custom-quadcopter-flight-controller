# Programs for the ESP32

| Folder | |
|---|---|
| `usb_test/` | Test of the bare Seeed XIAO ESP32-S3 module: memory, a 500 Hz log over USB, and Wi-Fi. `usb_test.ino` runs on the board, `check.py` on the PC |

All of it is our own code. The first flights use [Flix](https://github.com/okalachev/flix), which is not copied here.

## Set up once
Needs the [Arduino IDE](https://www.arduino.cc/en/software), because `arduino-cli` comes with it, and the normal Python environment of this repo. ESP32 support is a download of about 2.4 GB. Version 4.0.0 is the one Flix asks for. In PowerShell:

```powershell
Set-Alias arduino-cli "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
$esp32 = "https://espressif.github.io/arduino-esp32/package_esp32_index.json"
arduino-cli core update-index --additional-urls $esp32
arduino-cli core install esp32:esp32@4.0.0 --additional-urls $esp32
```

## Build, flash and check
Clip on the antenna first. Lay the module on something dry that is not metal, and use a USB-C cable that carries data. `arduino-cli board list` shows the port. Here it is COM5:

```powershell
$board = "esp32:esp32:XIAO_ESP32S3:USBMode=hwcdc,PSRAM=opi"
arduino-cli compile --fqbn $board firmware/usb_test
arduino-cli upload --fqbn $board -p COM5 firmware/usb_test
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe firmware/usb_test/check.py 1
```

The `1` is a name for the module. The table is also saved in `out/`.

- **The PC leaves its Wi-Fi for about 30 s** to join the board's own network, then goes back. `--no-wifi` leaves that part out.
- **No port:** hold the BOOT button while plugging in. Then try another cable, because many only charge.
- `USBMode=hwcdc` uses the USB port that is built into the chip. It can restart the chip for flashing, also when our program hangs.
