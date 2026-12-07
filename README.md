# PC Notification Wrist Vibrator

A wristband that buzzes when the PC gets a notification. Windows toast → Python bridge → Bluetooth LE →
XIAO nRF52840 → DRV2605L → coin motor. Each notification plays **max strength, 0.5 s on / 0.1 s off, 2 times**.

<img width="1427" height="1903" alt="20261206_193511" src="https://github.com/user-attachments/assets/21ca58ad-f35c-4498-ae41-b17f14c4166e" />


```
3d-print/                         FreeCAD case + STL exports
PC-Notification-Wrist-Vibrators/  PlatformIO firmware for the XIAO nRF52840
pc/                               Windows notification bridge (Python)
```

## Wiring

| XIAO nRF52840 | DRV2605L |
|---|---|
| 3V3 | VIN |
| GND | GND |
| D4 (SDA) | SDA |
| D5 (SCL) | SCL |

DRV2605L OUT+ / OUT− → motor red / black. The LiPo goes to the BAT+/BAT− pads under the XIAO.

## Firmware

PlatformIO, board `seeed-xiao-afruitnrf52-nrf52840` (Adafruit/Bluefruit core, not mbed).

```powershell
cd PC-Notification-Wrist-Vibrators
pio run -t upload
pio device monitor
```

If upload can't find the port, double-tap the XIAO reset button to enter the bootloader and run upload again.

On boot the band gives one short tap, which shows the driver and motor work. Then it advertises as **WristBuzz**.

Serial test commands (115200 baud): `b` notification pattern · `t` short tap · `s` stop · `v` battery ·
`c` charge state · `i` status (DRV2605L found?, BLE state, battery, charge) · `h` help.

### Charge detect (pin interrupt)

The charger chip (BQ25101) pulls **P0.17 (`~CHG`, D23)** LOW while it is charging. The firmware sets it to
`INPUT_PULLUP` and attaches a `CHANGE` interrupt. The interrupt handler only records the time of the edge. Once
the pin has been quiet for 300 ms, `loop()` reads the pin plus the nRF52840's USB VBUS flag and works out the state:

| `~CHG` | USB | State | Buzz |
|---|---|---|---|
| LOW | present | charging | 1 short |
| HIGH | absent | on battery (unplugged) | 2 short |
| HIGH | present | charged (full) | 3 short |

It also times each charge (`c` prints it) and sends the state over BLE. No extra hardware is needed, and the
pull-up only draws current while USB is plugged in and charging.

### BLE protocol

| | UUID |
|---|---|
| Service | `7a1e0001-5c3b-4c8e-9f2a-6b1d2c3e4f50` |
| Buzz characteristic (write) | `7a1e0002-5c3b-4c8e-9f2a-6b1d2c3e4f50` |
| Charge characteristic (read / notify) | `7a1e0003-5c3b-4c8e-9f2a-6b1d2c3e4f50`: `0` on battery, `1` charging, `2` charged |
| Battery level | standard `0x180F` / `0x2A19` |

Bytes written to the buzz characteristic:

- `01`: notification pattern (2 × 0.5 s on / 0.1 s off at max)
- `00`: stop
- `02 cnt on off str`: custom pattern. `cnt` pulses (max 10), `on`/`off` in 10 ms units, strength `0..127`.
  For example, `02 02 0A 0A 7F` gives two 100 ms pulses.

You can test from a phone with **nRF Connect**: connect to WristBuzz, then write `01` to the buzz characteristic.

Settings are at the top of `src/main.cpp`: the pattern timing, `OD_CLAMP` (motor voltage; `0xFF` = supply-limited
max), and the BLE connection interval (100 ms with latency 4, so up to about 0.5 s from notification to buzz, in exchange for longer battery life).

## PC bridge

```powershell
cd pc
uv venv --python 3.12 .venv
uv pip install --python .venv\Scripts\python.exe -r requirements.txt
.venv\Scripts\python.exe notify_bridge.py --test
.venv\Scripts\python.exe notify_bridge.py
```

- `--test` connects, buzzes once, and exits.
- `--ignore "Visual Studio Code,Claude"` stops those apps from triggering a buzz.
- `--cooldown 2` is the minimum number of seconds between buzzes, so a burst of notifications doesn't stack up.

To test without waiting for a real notification, keep the bridge running and in a second terminal run:

```powershell
.venv\Scripts\python.exe mock_notification.py
.venv\Scripts\python.exe mock_notification.py --count 3 --interval 5
.venv\Scripts\python.exe mock_notification.py --count 3 --interval 0.5
```

The first gives one buzz. The second gives three buzzes, 5 s apart. The third is a burst: only the first one buzzes and the rest hit the cooldown.
`--title` / `--body` set the text. Mock toasts show up as "Windows PowerShell".

Windows must allow notification access: *Settings → Privacy & security → Notifications → Allow apps to access your notifications*.
If the band goes out of range or turns off, the bridge reconnects on its own.

To run it hidden at login, put a shortcut in `shell:startup` with this target:
`<repo>\pc\.venv\Scripts\pythonw.exe <repo>\pc\notify_bridge.py`

## Known limitations

- The buzz characteristic is open, so anyone nearby with a BLE app could make the band buzz. That's fine for a class demo.
- Only Windows toast notifications are seen, and only if the app actually shows a toast. Focus Assist / Do Not Disturb hides them.
