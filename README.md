# spaceapi-map-full-pcb

Open-hardware full-PCB SpaceAPI status map with 83 WS2812B LEDs, onboard LDR brightness sensor, and an ESP32-C3 Super Mini.

- **Hardware license:** CERN-OHL-P-2.0 ([LICENSE.txt](LICENSE.txt))
- **Firmware:** Included in [`firmware/`](firmware/) (MIT / CC0, derived from [s3lph/spaceapi-led-map](https://git.kabelsalat.ch/s3lph/spaceapi-led-map))

## Firmware (`firmware/`)

PlatformIO project targeting the ESP32-C3 Super Mini (`esp32-c3-devkitm-1`, pinned to `espressif32@6.10.0`).

### Build & Flash
```bash
cd firmware
pio run -e esp32-c3-devkitm-1 -t upload
```

### Key Features & Fixes
- **ESP32-C3 Super Mini Wi-Fi fix:** Caps TX power to `8.5 dBm` (`WIFI_POWER_8_5dBm`, configurable via USB CLI `txpower`) and disables modem sleep so SoftAP and STA connections work reliably; config portal AP (`spaceapimap`, PSK `12345678`, `http://192.168.4.1`) runs non-blocking on channel 11.
- **Updated SpaceAPI endpoints:** Refreshed 10 moved/HTTPS SpaceAPI URLs in `firmware/src/spacemap.h`.
- **BOOT button (`GPIO9`) controls:**
  - **Short press:** Toggle Hotspot / Wi-Fi config portal (`spaceapimap`).
  - **Long press (≥ 3 s):** Persistently toggle **Demo mode** (stored in SPIFFS across reboots).
- **Demo mode & SPIFFS state caching:**
  - Saves the latest 83 SpaceAPI states to `SPIFFS:/last_states.bin` on every successful Wi-Fi or USB update.
  - In Demo mode, immediately restores and displays the cached map on boot—even offline, on a powerbank, or while the config portal is open.
  - When data is stale (> 2 hours without a fresh update, or > 15 s after cold boot from cache without a live update), the **Odenwilusenz LED (#4)** switches to a **disco** rainbow animation.
- **Automatic Wi-Fi connection order:**
  1. Saved Wi-Fi credentials (NVS).
  2. Optional passwordless fallback SSID (`fallback <ssid>`).
  3. **Random open (passwordless) 2.4 GHz Wi-Fi hunt** (`openwifi on|off`): shuffles nearby open APs via hardware RNG without overwriting saved credentials and verifies real `api.spaceapi.io` connectivity before keeping a connection.
  4. Non-blocking `spaceapimap` config portal.
- **LDR brightness dimming:** Never turns LEDs completely off in the dark—smoothly dims down to `brightness_min` (default `10`, bright default `25`).

### USB Serial CLI (`firmware/usb-ctl.py`)
Always-responsive serial CLI over USB (`/dev/ttyACM0`, 115200 baud), opened with `-hupcl` so it does not reset the ESP32-C3:

```bash
./firmware/usb-ctl.py                          # interactive CLI + live logs
./firmware/usb-ctl.py logs                     # stream live logs
./firmware/usb-ctl.py status                   # mode, Wi-Fi, portal, LDR, cache & map status
./firmware/usb-ctl.py scan                     # scan 2.4 GHz Wi-Fi networks
./firmware/usb-ctl.py wifi "SSID" "PASSWORD"   # save & connect Wi-Fi over USB
./firmware/usb-ctl.py fallback "OpenSSID"      # optional passwordless fallback SSID ("off" to disable)
./firmware/usb-ctl.py openwifi on              # toggle random open-Wi-Fi fallback ("on"|"off"|"try")
./firmware/usb-ctl.py demo on                  # persistently toggle Demo mode ("on"|"off")
./firmware/usb-ctl.py disco auto               # Odenwilusenz stale disco ("auto"|"on"|"off")
./firmware/usb-ctl.py txpower 8.5              # tune & persist Wi-Fi TX power (2..19.5 dBm)
./firmware/usb-ctl.py brightness 10 25         # min max [thresh_lower thresh_upper]
./firmware/usb-ctl.py ledtest                  # R -> G -> B LED test
./firmware/usb-ctl.py sync --loop 300          # fetch api.spaceapi.io on host & push states over USB
```
