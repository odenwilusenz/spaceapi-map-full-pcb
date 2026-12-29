#!/usr/bin/env python3
"""USB CLI, live logs & SpaceAPI USB-sync helper for spaceapimap ESP32-C3 (/dev/ttyACM0).

Usage:
  ./usb-ctl.py                        Interactive terminal + live logs (Ctrl-C to exit)
  ./usb-ctl.py logs                   Stream live logs (Ctrl-C to exit)
  ./usb-ctl.py sync                   Fetch https://api.spaceapi.io/ and push states over USB
  ./usb-ctl.py sync --loop 300        Keep syncing SpaceAPI over USB every 300 s
  ./usb-ctl.py status                 Run a single command and print response
  ./usb-ctl.py scan                   Scan 2.4 GHz Wi-Fi networks
  ./usb-ctl.py wifi "SSID" "PASS"     Configure & connect Wi-Fi over USB
  ./usb-ctl.py wifi "OpenSSID"        Configure & connect passwordless Wi-Fi
  ./usb-ctl.py --port /dev/ttyACM1 ...
"""
import argparse
import json
import os
import re
import select
import sys
import termios
import time
import urllib.request


SPACEAPI_URL = "https://api.spaceapi.io/"


def open_serial(port: str, baud: int = 115200) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    # Disable HUPCL so closing the port does NOT reset the ESP32-C3
    attrs[2] = (termios.CS8 | termios.CREAD | termios.CLOCAL) & ~termios.HUPCL
    attrs[3] = 0
    baud_const = getattr(termios, f"B{baud}", termios.B115200)
    attrs[4] = baud_const
    attrs[5] = baud_const
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def drain(fd: int, duration: float = 0.15) -> bytes:
    end = time.monotonic() + duration
    out = b""
    while time.monotonic() < end:
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            try:
                chunk = os.read(fd, 4096)
                if chunk:
                    out += chunk
            except BlockingIOError:
                pass
    return out


def quote_arg(a: str) -> str:
    if any(ch.isspace() for ch in a) or a == "":
        escaped = a.replace('"', '\\"')
        return f'"{escaped}"'
    return a


def run_oneshot(fd: int, cmd_parts: list[str], wait_sec: float) -> None:
    drain(fd, 0.15)
    cmdline = " ".join(quote_arg(p) for p in cmd_parts) + "\n"
    os.write(fd, cmdline.encode("utf-8"))

    end = time.monotonic() + wait_sec
    last_rx = time.monotonic()
    buf = b""
    while time.monotonic() < end:
        r, _, _ = select.select([fd], [], [], 0.1)
        if r:
            try:
                chunk = os.read(fd, 4096)
                if chunk:
                    sys.stdout.buffer.write(chunk)
                    sys.stdout.buffer.flush()
                    buf += chunk
                    last_rx = time.monotonic()
            except BlockingIOError:
                pass
        else:
            if buf.endswith(b"> ") and (time.monotonic() - last_rx) > 0.25:
                break


def load_spacemap_urls() -> list[str]:
    script_dir = os.path.dirname(os.path.realpath(__file__))
    candidates = [
        os.path.join(script_dir, "src", "spacemap.h"),
        os.path.join(script_dir, "esp32", "src", "spacemap.h"),
    ]
    for header in candidates:
        if os.path.exists(header):
            with open(header, "r", encoding="utf-8") as f:
                return re.findall(r'"(https?://[^"]+)"', f.read())
    raise FileNotFoundError(f"Could not find spacemap.h in {candidates}")


def fetch_spaceapi_states(urls: list[str]) -> str:
    req = urllib.request.Request(
        SPACEAPI_URL,
        headers={"User-Agent": "spaceapimap-usb-sync (https://git.kabelsalat.ch/s3lph/spaceapi-led-map/)"},
    )
    with urllib.request.urlopen(req, timeout=20) as resp:
        entries = json.loads(resp.read().decode("utf-8"))

    by_url = {e.get("url"): e for e in entries if isinstance(e, dict) and e.get("url")}
    now = time.time()
    chars: list[str] = []
    for url in urls:
        entry = by_url.get(url)
        if not entry:
            chars.append(".")
            continue
        data = entry.get("data")
        state = data.get("state") if isinstance(data, dict) else None
        open_val = state.get("open") if isinstance(state, dict) else None
        if not isinstance(open_val, bool):
            chars.append("I")
            continue
        last_seen = entry.get("lastSeen")
        if isinstance(last_seen, (int, float)) and (now - last_seen) > 24 * 3600:
            chars.append("U")
        elif open_val:
            chars.append("O")
        else:
            chars.append("C")
    return "".join(chars)


def run_sync(fd: int, loop_sec: int, timeout: float) -> int:
    urls = load_spacemap_urls()
    while True:
        try:
            print(f"[{time.strftime('%H:%M:%S')}] Fetching {SPACEAPI_URL} for {len(urls)} spaces...", flush=True)
            state_str = fetch_spaceapi_states(urls)
            run_oneshot(fd, ["setstates", state_str], timeout)
        except Exception as exc:
            print(f"[{time.strftime('%H:%M:%S')}] Sync error: {exc}", file=sys.stderr, flush=True)
            if loop_sec <= 0:
                return 1
        if loop_sec <= 0:
            return 0
        try:
            time.sleep(loop_sec)
        except KeyboardInterrupt:
            print()
            return 0


def run_interactive(fd: int, logs_only: bool) -> None:
    if logs_only:
        print("Streaming live logs from ESP32-C3 (Ctrl-C to exit)...", file=sys.stderr)
    else:
        print("Connected to spaceapimap USB CLI (type 'help', Ctrl-C to exit)...", file=sys.stderr)
        os.write(fd, b"\n")

    stdin_fd = sys.stdin.fileno()
    is_tty = os.isatty(stdin_fd) and not logs_only
    old_tty = None
    if is_tty:
        old_tty = termios.tcgetattr(stdin_fd)
        new_tty = termios.tcgetattr(stdin_fd)
        new_tty[3] &= ~(termios.ICANON | termios.ECHO)
        termios.tcsetattr(stdin_fd, termios.TCSANOW, new_tty)

    try:
        while True:
            watch = [fd] if logs_only else [fd, stdin_fd]
            r, _, _ = select.select(watch, [], [], 0.2)
            if fd in r:
                try:
                    data = os.read(fd, 4096)
                    if data:
                        sys.stdout.buffer.write(data)
                        sys.stdout.buffer.flush()
                except BlockingIOError:
                    pass
            if not logs_only and stdin_fd in r:
                ch = os.read(stdin_fd, 64)
                if not ch:
                    break
                if b"\x03" in ch:  # Ctrl-C
                    break
                os.write(fd, ch)
    except KeyboardInterrupt:
        pass
    finally:
        if old_tty is not None:
            termios.tcsetattr(stdin_fd, termios.TCSANOW, old_tty)
        print()


def main() -> int:
    parser = argparse.ArgumentParser(description="Control spaceapimap ESP32-C3 over USB serial")
    parser.add_argument("--port", default="/dev/ttyACM0", help="Serial device (default: /dev/ttyACM0)")
    parser.add_argument("--timeout", type=float, default=20.0, help="One-shot command timeout in seconds")
    parser.add_argument("--loop", type=int, default=0, help="For 'sync': repeat interval in seconds (0 = once)")
    parser.add_argument("command", nargs=argparse.REMAINDER, help="Command to run (omit for interactive CLI)")
    args = parser.parse_args()

    try:
        fd = open_serial(args.port)
    except OSError as exc:
        print(f"Error opening {args.port}: {exc}", file=sys.stderr)
        return 1

    try:
        if not args.command:
            run_interactive(fd, logs_only=False)
        elif len(args.command) == 1 and args.command[0] == "logs":
            run_interactive(fd, logs_only=True)
        elif args.command[0] == "sync":
            loop_sec = args.loop
            if len(args.command) >= 3 and args.command[1] == "--loop":
                loop_sec = int(args.command[2])
            return run_sync(fd, loop_sec, args.timeout)
        else:
            run_oneshot(fd, args.command, args.timeout)
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
