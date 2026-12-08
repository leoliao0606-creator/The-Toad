#!/usr/bin/env python3
"""Interactive USB console and a small reusable Jetson serial client.

python3 -m pip install pyserial==3.5
python3 usb_control.py --list
python3 usb_control.py --port /dev/ttyACM0

Every connection begins with ESTOP; issue CLEARSTOP deliberately afterwards.
"""
import argparse
import math
from pathlib import Path
import sys
import threading
import time
from typing import Callable

local_packages = Path(__file__).resolve().parent / '.tools' / 'python'
if local_packages.is_dir():
    sys.path.insert(0, str(local_packages))


def encode_command(line: str) -> bytes:
    if not line or '\r' in line or '\n' in line:
        raise ValueError('Send exactly one nonempty command, without a newline.')
    if any(ord(c) < 32 or ord(c) > 126 for c in line):
        raise ValueError('Commands must contain printable ASCII.')
    if len(line) > 190:
        raise ValueError('Command exceeds the firmware line limit.')
    return (line + '\n').encode('ascii')


def targets_command(values, rates=None) -> str:
    """TARGETS line; None skips an axis. Optional rates (rad/s) feed forward."""
    values = tuple(values)
    rates = tuple(rates) if rates is not None else None
    if len(values) != 3 or (rates is not None and len(rates) != 3):
        raise ValueError('Exactly three targets (and rates, if given) are required.')
    if all(v is None for v in values):
        raise ValueError('At least one axis needs a target.')

    def field(x, skip):
        if skip:
            return '-'
        x = float(x)
        if not math.isfinite(x):
            raise ValueError('Targets and rates must be finite.')
        return format(x, '.7g')

    fields = [field(v, v is None) for v in values]
    if rates is not None:
        fields += [field(r or 0, v is None) for v, r in zip(values, rates)]
    return 'TARGETS ' + ' '.join(fields)


class MotorLink:
    """Send complete lines; read replies/events through on_line.

    Starts disabled via ESTOP and sends PING every 250 ms. The application must
    monitor ERR/EVENT FAULT replies; sending a command does not prove acceptance.
    Use a context manager so normal exit sends ESTOP. A crashed/disconnected
    client is handled by the firmware's 1 s timeout during normal motor control.
    """

    def __init__(self, port: str, on_line: Callable[[str], None] = print,
                 heartbeat: bool = True, serial_factory=None):
        if serial_factory is None:
            import serial
            serial_factory = serial.Serial
        self.on_line = on_line
        self.heartbeat = heartbeat
        self.failure = None
        self._write_lock = threading.Lock()
        self._stop = threading.Event()
        self.serial = serial_factory(port, 115200, timeout=0.02, write_timeout=0.2)
        self._worker = threading.Thread(target=self._run, daemon=True)
        # Finish/discard any partial board command from a previous connection
        # before sending ESTOP. Never purge unread fault/event responses.
        with self._write_lock:
            if self.serial.write(b'\n') != 1:
                self.serial.close()
                raise IOError('Could not synchronize the serial command boundary')
        self.send('ESTOP')
        self._worker.start()

    def send(self, line: str):
        data = encode_command(line)
        if self.failure is not None:
            raise RuntimeError('USB link failed') from self.failure
        with self._write_lock:
            written = self.serial.write(data)
            if written != len(data):
                raise IOError('Incomplete serial write')

    def targets(self, axis1: float, axis2: float, axis3: float):
        self.send(targets_command((axis1, axis2, axis3)))

    def _run(self):
        buffer = bytearray()
        next_ping = time.monotonic()
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                if self.heartbeat and now >= next_ping:
                    self.send('PING')
                    next_ping = now + 0.25
                buffer.extend(self.serial.read(max(1, min(self.serial.in_waiting, 2048))))
                while b'\n' in buffer:
                    raw, _, remaining = buffer.partition(b'\n')
                    buffer = bytearray(remaining)
                    line = raw.rstrip(b'\r').decode('ascii', errors='replace')
                    if line and line != 'PONG':
                        self.on_line(line)
                if len(buffer) > 4096:
                    raise IOError('Firmware response exceeded the receive limit')
        except Exception as exc:
            self.failure = exc
            # Let the application see the failure; the board watchdog then stops.
            self.on_line(f'LINK_ERROR {exc}')
            self._stop.set()

    def close(self):
        try:
            self.send('ESTOP')
            time.sleep(0.08)
        except Exception:
            pass
        self._stop.set()
        self._worker.join(timeout=0.5)
        self.serial.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='COM5 on Windows, /dev/ttyACM0 on Jetson')
    parser.add_argument('--list', action='store_true', help='List available serial ports')
    parser.add_argument('--no-heartbeat', action='store_true', help='For watchdog testing only')
    parser.add_argument('--gui', action='store_true', help='Launch the optional motor-control and stress-test window')
    args = parser.parse_args()
    if args.gui:
        from control_gui import launch_gui
        launch_gui(args.port or 'COM5')
        return
    try:
        import serial.tools.list_ports
    except ImportError:
        parser.error('Install pyserial first: python3 -m pip install pyserial==3.5')
    if args.list:
        for port in serial.tools.list_ports.comports():
            print(f'{port.device}: {port.description}')
        return
    if not args.port:
        parser.error('Choose --port or --list')
    print('Connected sessions start with ESTOP. Type CLEARSTOP, then HELP or STATUS.')
    print('PING runs automatically. Type QUIT or press Ctrl-C to disable and exit.')
    print('At > enter board commands only. Type QUIT before entering PowerShell commands.')
    with MotorLink(args.port, heartbeat=not args.no_heartbeat) as link:
        while link.failure is None:
            try:
                line = input('> ').strip()
                if line.upper() in ('QUIT', 'EXIT'):
                    break
                if line.startswith('&') or line.startswith('PS '):
                    print('This is the board console. Type QUIT first, then run that in PowerShell.')
                    continue
                if line:
                    link.send(line)
            except (EOFError, KeyboardInterrupt):
                break
            except ValueError as exc:
                print(exc)
    print('Disconnected; ESTOP sent if the link was available.')


if __name__ == '__main__':
    main()

