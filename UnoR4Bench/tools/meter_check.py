"""Interactive check of the SimpleFOC Mini outputs (temporary diagnostic).

Needs diag/meter_test.cpp on the R4:  python tools/pio_local.py run -e meter_test --target upload --upload-port COM3
Run:                                  python tools/meter_check.py [COM3]

UNPLUG THE MOTOR from M1/M2/M3 first. Meter on DC volts, black probe on the
Mini's power GND, red on each output. The script holds each pattern until you
have typed all three readings, then compares them with what was commanded.
"""
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'Stm32H7Driver' / '.tools' / 'python'))
import serial  # noqa: E402

PATTERNS = [(5, 10, 15), (15, 5, 10), (10, 15, 5)]
TOLERANCE_V = 1.0


def ask(label):
    while True:
        text = input(f'    {label} reads (V, or s to skip): ').strip().lower()
        if text in ('s', 'skip', ''):
            return None
        try:
            return float(text)
        except ValueError:
            print('    enter a number')


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else 'COM3'
    link = serial.Serial(port, 115200, timeout=1)
    time.sleep(0.5)
    link.reset_input_buffer()

    def send(cmd):
        reply = ''
        for _ in range(3):  # the first line after opening the port can arrive garbled
            link.reset_input_buffer()
            link.write((cmd + '\n').encode())
            reply = link.readline().decode(errors='replace').strip()
            if reply.startswith('OK'):
                return
            time.sleep(0.2)
        raise SystemExit(f'board replied {reply!r} to {cmd!r}: is diag/meter_test.cpp flashed?')

    link.write(b'\n\n')  # terminate any partial line left in the board's buffer
    time.sleep(0.2)
    link.reset_input_buffer()
    send('X')

    input('Motor unplugged from M1/M2/M3, meter on DC volts, black probe on Mini GND? Press Enter to start...')
    results = []
    try:
        for i, volts in enumerate(PATTERNS, 1):
            send('S {} {} {}'.format(*volts))
            print(f'\nPattern {i}: holding M1 {volts[0]} V, M2 {volts[1]} V, M3 {volts[2]} V')
            for name, want in zip(('M1', 'M2', 'M3'), volts):
                got = ask(f'{name} (expect {want} V)')
                results.append((i, name, want, got))
            send('X')
    finally:
        try:
            send('X')
        except Exception:
            pass
        link.close()

    print('\nSummary (expected -> measured):')
    bad = set()
    for i, name, want, got in results:
        if got is None:
            flag = 'skipped'
        elif abs(got - want) <= TOLERANCE_V:
            flag = 'ok'
        else:
            flag = 'WRONG'
            bad.add(name)
        print(f'  pattern {i} {name}: {want:>4} V -> {"-" if got is None else f"{got:.1f} V":>7}  {flag}')
    if not bad:
        print('All outputs follow their commands: the Mini and the R4->Mini wiring are good.')
    else:
        print(f'Outputs off target: {", ".join(sorted(bad))}. Near 0 V or 20 V = dead half-bridge or a floating IN pin; '
              'values showing on another terminal = crossed IN wires.')


if __name__ == '__main__':
    main()
