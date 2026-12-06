"""
PC side of the wrist notification buzzer.

Watches Windows toast notifications and, for each new one, tells the WristBuzz band
(XIAO nRF52840) over Bluetooth LE to play its pattern: max strength, 0.5 s on / 0.1 s off, x3.

    python notify_bridge.py              run the bridge (Ctrl+C to quit)
    python notify_bridge.py --test       connect, buzz once, exit
    python notify_bridge.py --ignore "Visual Studio Code,Claude"

Windows must allow notification access: Settings > Privacy & security > Notifications >
"Allow apps to access your notifications".
"""

import argparse
import asyncio
import sys
import time

from bleak import BleakClient, BleakScanner
from winrt.windows.ui.notifications import KnownNotificationBindings, NotificationKinds
from winrt.windows.ui.notifications.management import (
    UserNotificationListener,
    UserNotificationListenerAccessStatus,
)

SERVICE_UUID = "7a1e0001-5c3b-4c8e-9f2a-6b1d2c3e4f50"
BUZZ_UUID = "7a1e0002-5c3b-4c8e-9f2a-6b1d2c3e4f50"
BATTERY_UUID = "00002a19-0000-1000-8000-00805f9b34fb"
CMD_NOTIFY = b"\x01"

# One full pattern is 3*0.5 + 2*0.1 = 1.7 s, so don't send again sooner than that.
DEFAULT_COOLDOWN = 2.0


def log(msg: str) -> None:
    print(time.strftime("%H:%M:%S"), msg, flush=True)


# ------------------------------------------------------------------ BLE
class Band:
    """Keeps a BLE connection to the band open and reconnects when it drops."""

    def __init__(self, name: str, address: str | None):
        self.name = name
        self.address = address
        self.client: BleakClient | None = None
        self.connected = asyncio.Event()
        self._lost = asyncio.Event()

    def _match(self, dev, adv) -> bool:
        if self.address:
            return dev.address.upper() == self.address.upper()
        uuids = [u.lower() for u in (adv.service_uuids or [])]
        return SERVICE_UUID in uuids or (adv.local_name or dev.name) == self.name

    async def run(self) -> None:
        delay = 2
        while True:
            try:
                log(f"BLE: scanning for {self.address or self.name} ...")
                dev = await BleakScanner.find_device_by_filter(self._match, timeout=15)
                if dev is None:
                    log("BLE: band not found (is it powered and not connected elsewhere?)")
                    await asyncio.sleep(delay)
                    delay = min(delay * 2, 30)
                    continue

                self._lost.clear()
                client = BleakClient(dev, disconnected_callback=lambda _c: self._lost.set())
                await client.connect()
                self.client = client
                self.connected.set()
                delay = 2
                log(f"BLE: connected to {dev.name or self.name} [{dev.address}]")
                await self._log_battery()

                await self._lost.wait()
                log("BLE: disconnected, will reconnect")
            except Exception as e:  # BLE on Windows throws a lot of transient errors
                log(f"BLE: error: {e!r}")
                await asyncio.sleep(delay)
                delay = min(delay * 2, 30)
            finally:
                self.connected.clear()
                if self.client is not None:
                    try:
                        await self.client.disconnect()
                    except Exception:
                        pass
                    self.client = None

    async def _log_battery(self) -> None:
        try:
            pct = (await self.client.read_gatt_char(BATTERY_UUID))[0]
            log(f"BLE: band battery {pct}%")
        except Exception:
            pass

    async def buzz(self) -> bool:
        if not self.connected.is_set() or self.client is None:
            log("BLE: not connected, buzz skipped")
            return False
        try:
            await self.client.write_gatt_char(BUZZ_UUID, CMD_NOTIFY, response=True)
            return True
        except Exception as e:
            log(f"BLE: write failed: {e!r}")
            return False


# ------------------------------------------------------------------ notifications
def describe(n) -> tuple[str, str]:
    try:
        app = n.app_info.display_info.display_name
    except Exception:
        app = "?"
    title = ""
    try:
        binding = n.notification.visual.get_binding(KnownNotificationBindings.toast_generic)
        if binding:
            texts = [t.text for t in binding.get_text_elements()]
            title = texts[0] if texts else ""
    except Exception:
        pass
    return app, title


async def watch_notifications(band: Band, poll: float, cooldown: float, ignore: set[str]) -> None:
    listener = UserNotificationListener.current
    status = await listener.request_access_async()
    if status != UserNotificationListenerAccessStatus.ALLOWED:
        log("Notification access denied. Turn on Settings > Privacy & security > Notifications.")
        sys.exit(1)

    # Notifications already in Action Center at start-up don't buzz.
    seen = {n.id for n in await listener.get_notifications_async(NotificationKinds.TOAST)}
    log(f"Watching notifications ({len(seen)} already present, ignored)")
    last_buzz = 0.0

    while True:
        await asyncio.sleep(poll)
        try:
            current = list(await listener.get_notifications_async(NotificationKinds.TOAST))
        except Exception as e:
            log(f"Notification read failed: {e!r}")
            continue

        new = [n for n in current if n.id not in seen]
        seen = {n.id for n in current}  # forget dismissed ones
        wanted = []
        for n in new:
            app, title = describe(n)
            skip = app.lower() in ignore
            log(f"Notification: [{app}] {title}" + ("  (ignored app)" if skip else ""))
            if not skip:
                wanted.append(n)

        if wanted:
            now = time.monotonic()
            if now - last_buzz < cooldown:
                log("  still buzzing from the previous one, skipped")
            elif await band.buzz():
                last_buzz = now
                log("  -> buzz sent")


# ------------------------------------------------------------------ main
async def main() -> None:
    ap = argparse.ArgumentParser(description="Buzz the WristBuzz band on Windows notifications")
    ap.add_argument("--test", action="store_true", help="connect, buzz once, and exit")
    ap.add_argument("--name", default="WristBuzz", help="BLE name of the band")
    ap.add_argument("--address", help="BLE address of the band (skips name/UUID matching)")
    ap.add_argument("--poll", type=float, default=1.0, help="seconds between notification checks")
    ap.add_argument("--cooldown", type=float, default=DEFAULT_COOLDOWN,
                    help="minimum seconds between buzzes")
    ap.add_argument("--ignore", default="", help='comma-separated app names, e.g. "Claude,Visual Studio Code"')
    args = ap.parse_args()

    band = Band(args.name, args.address)
    ble_task = asyncio.create_task(band.run())

    if args.test:
        try:
            await asyncio.wait_for(band.connected.wait(), timeout=40)
        except asyncio.TimeoutError:
            log("Test failed: could not connect to the band")
            sys.exit(1)
        ok = await band.buzz()
        log("Test buzz sent: you should feel 3 x 0.5 s pulses" if ok else "Test buzz failed")
        await asyncio.sleep(4)
        ble_task.cancel()
        sys.exit(0 if ok else 1)

    ignore = {a.strip().lower() for a in args.ignore.split(",") if a.strip()}
    await watch_notifications(band, args.poll, args.cooldown, ignore)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
