How to build PlatformIO based project
=====================================

The current Zephyr configuration disables learned stop gaps and automatic
stroke-end corrections for count testing. Set `CONFIG_GRMP_STROKE_TIMING=y`
in `zephyr/prj.conf` to restore them. While disabled, direction stops after a
fixed 1.1 seconds without a counted pulse; endpoint counts are not snapped.

Production builds disable application and MCUboot diagnostic logging. The
application still prints its BLE MAC address over RTT at startup. To enable
application diagnostics, set `CONFIG_GRMP_DEBUG_LOG=y` and `CONFIG_LOG=y` in
`zephyr/prj.conf`, then rebuild and flash.

1. [Install PlatformIO Core](https://docs.platformio.org/page/core.html)
2. Download [development platform with examples](https://github.com/platformio/platform-nordicnrf52/archive/develop.zip)
3. Extract ZIP archive
4. Run these commands:

```shell
# Change directory to example
$ cd platform-nordicnrf52/examples/zephyr-ble-beacon

# Build project
$ pio run

# Upload firmware
$ pio run --target upload

# Build specific environment
$ pio run -e nrf52_dk

# Upload firmware for the specific environment
$ pio run -e nrf52_dk --target upload

# Clean build files
$ pio run --target clean

$env:PATH = "$env:APPDATA\Python\Python313\Scripts;$env:USERPROFILE\.platformio\packages\tool-cmake\bin;$env:USERPROFILE\.platformio\packages\toolchain-gccarmnoneeabi\bin;$env:PATH"
$env:ZEPHYR_TOOLCHAIN_VARIANT="gnuarmemb"
$env:GNUARMEMB_TOOLCHAIN_PATH="$env:USERPROFILE\.platformio\packages\toolchain-gccarmnoneeabi"
Set-Location X:\zephyrws
& "$env:LOCALAPPDATA\Programs\Python\Python313\python.exe" -m west build -s X:\github\gelidusresearch\grmp\zephyr -b nrf52832_mdk --sysbuild -d X:\zephyrbuild\grmp

# JLINK Flashing
1. Launch JLINK
   "C:\Program Files\SEGGER\JLink\JLink.exe" -device nRF52832_xxAA -if SWD -speed 4000 -autoconnect 1
2. Flash MCUBoot bootloader
   J-Link>loadfile X:/zephyrbuild/grmp/mcuboot/zephyr/zephyr.hex
3. Flash Application
   J-Link>loadfile X:/zephyrbuild/grmp/zephyr/zephyr/zephyr.signed.hex

# JLINK RTT output
"C:\Program Files\SEGGER\JLink\JLinkRTTLogger.exe" -Device NRF52832_XXAA -if SWD -Speed 4000 -RTTChannel 0 rtt.log
```
