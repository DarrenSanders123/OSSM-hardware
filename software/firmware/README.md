## Requirements:
- PlatformIO
- ESP32 microcontroller

If you aren't sure what ESP board to select in PlatformIO, choose "ESP32 Dev Module" - it works on all ESP32 I have tested so far.

![ESP32 Architecture](https://github.com/KinkyMakers/OSSM-hardware/blob/master/PlatformIO%20ESP32%20code/OSSM_ESP32/OSSM%20ESP32%20Architecture.png)


## Logging

This project uses ESP32's [native logging library](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/log.html).


## Commands

**Upload and monitor**
```bash
pio run -t upload -t monitor
```

**Run Unit Test tests**
```bash
pio test -e test
```

## Developer Wi-Fi

A build joins a Wi-Fi network at boot without the setup portal when both
`WIFI_SSID` and `WIFI_PASSWORD` are defined (`src/services/wm.cpp`). Never put
the values in a tracked file such as `platformio.ini`: this repository is public
and its history is permanent (the `ossm-wifi-build-flag` rule in `.gitleaks.toml`
fails a pull request that does). Keep them in your shell and pass them in one of
two ways; `read` keeps the password out of your shell history.

Through `PLATFORMIO_BUILD_FLAGS`, which applies to every environment you build
while it is set:

```bash
read -r -p 'Wi-Fi network: ' OSSM_WIFI_SSID
read -r -s -p 'Wi-Fi password: ' OSSM_WIFI_PASSWORD; echo
export OSSM_WIFI_SSID OSSM_WIFI_PASSWORD
export PLATFORMIO_BUILD_FLAGS="-D WIFI_SSID=\\\"$OSSM_WIFI_SSID\\\" -D WIFI_PASSWORD=\\\"$OSSM_WIFI_PASSWORD\\\""
pio run -e development -t upload
unset PLATFORMIO_BUILD_FLAGS
```

Or through `platformio_override.ini` next to `platformio.ini`, which PlatformIO
loads when it exists (`extra_configs` in `platformio.ini`) and `.gitignore`
keeps out of Git:

```ini
[env:development-wifi]
extends = env:development
build_flags =
    ${env:development.build_flags}
    -D WIFI_SSID="\"${sysenv.OSSM_WIFI_SSID}\""
    -D WIFI_PASSWORD="\"${sysenv.OSSM_WIFI_PASSWORD}\""
```

Then build with `pio run -e development-wifi`. `compile_commands.json`
(`pio run -t compiledb`) records every build flag, these included, so it is
ignored as well; never force-add it.

## Other Documentation

- [Drawn patterns and offline replay](docs/drawn-patterns.md)
- [Git Branching Strategy](docs/Git Branching Strategy)
