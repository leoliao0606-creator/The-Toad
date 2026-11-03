"""Run a timed drive test with no encoder or PID feedback."""
import argparse, queue, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from usb_control import MotorLink

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--volts', type=float, default=0.7)
parser.add_argument('--speed', type=float, help='Commanded mechanical rad/s, 0.5..2')
parser.add_argument('--log', type=Path, help='Write commands and replies to a new protocol log')
args = parser.parse_args()
if not 0.3 <= args.volts <= 1.5:
    parser.error('Excitation must be 0.3..1.5 V')
if args.speed is not None and not 0.5 <= args.speed <= 2.0:
    parser.error('Speed must be 0.5..2 rad/s')
events = queue.Queue()
log_file = args.log.open('x', encoding='utf-8') if args.log else None
def on_line(line):
    print(line, flush=True)
    if log_file:
        log_file.write(line + '\n')
        log_file.flush()
    events.put(line)
def wait(prefix, initial=False, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try: line = events.get(timeout=0.1)
        except queue.Empty: continue
        if line.startswith(prefix): return
        if line.startswith(('ERR ', 'LINK_ERROR ')) or (not initial and line.startswith('EVENT FAULT ')):
            raise RuntimeError(line)
    raise RuntimeError('Timed out waiting for ' + prefix)
with MotorLink('COM4', on_line=on_line) as link:
    wait('OK ESTOP', initial=True)
    for command, response in (('INFO', 'INFO THREE_AXIS_FOC '),
                              ('CLEARSTOP', 'OK CLEARSTOP'),
                              ('CONFIG 1 12 11', 'OK CONFIG 1'),
                              ('LIMIT 1 {} 0.5 0.7'.format(max(1.0, args.volts)), 'OK LIMIT 1'),
                              ('OPEN 1 {}'.format(args.volts) + (' ' + str(args.speed) if args.speed is not None else ''), 'OK OPEN 1 STARTED')):
        link.send(command)
        if log_file:
            log_file.write('SEND ' + command + '\n')
        wait(response)
    wait('EVENT OPEN 1 DONE', timeout=17)
if log_file:
    log_file.close()
