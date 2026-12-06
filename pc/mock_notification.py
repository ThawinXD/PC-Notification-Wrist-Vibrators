"""
Pops up fake Windows toast notifications, to test the band without waiting for a real one.
Run notify_bridge.py in another terminal, then:

    python mock_notification.py                        one notification
    python mock_notification.py --count 3 --interval 5 three, 5 s apart (each should buzz)
    python mock_notification.py --count 3 --interval 0.5 a burst (cooldown: only the first buzzes)
    python mock_notification.py --title "Discord" --body "New message"

The toasts show up under "Windows PowerShell", because a script needs an existing app ID to
post toasts. Use  notify_bridge.py --ignore "Windows PowerShell"  if you want to mute them later.
"""

import argparse
import time
from xml.sax.saxutils import escape

from winrt.windows.data.xml.dom import XmlDocument
from winrt.windows.ui.notifications import ToastNotification, ToastNotificationManager

POWERSHELL_APP_ID = r"{1AC14E77-02E7-4E5D-B744-2EB1AE5198B7}\WindowsPowerShell\v1.0\powershell.exe"


def show(title: str, body: str) -> None:
    xml = XmlDocument()
    xml.load_xml(
        '<toast><visual><binding template="ToastGeneric">'
        f"<text>{escape(title)}</text><text>{escape(body)}</text>"
        "</binding></visual></toast>"
    )
    ToastNotificationManager.create_toast_notifier(POWERSHELL_APP_ID).show(ToastNotification(xml))


def main() -> None:
    ap = argparse.ArgumentParser(description="Show fake Windows notifications")
    ap.add_argument("--title", default="WristBuzz test")
    ap.add_argument("--body", default="Mock notification")
    ap.add_argument("--count", type=int, default=1)
    ap.add_argument("--interval", type=float, default=5.0, help="seconds between notifications")
    args = ap.parse_args()

    for i in range(args.count):
        body = args.body if args.count == 1 else f"{args.body} ({i + 1}/{args.count})"
        show(args.title, body)
        print(time.strftime("%H:%M:%S"), f"shown: {args.title} - {body}", flush=True)
        if i + 1 < args.count:
            time.sleep(args.interval)


if __name__ == "__main__":
    main()
