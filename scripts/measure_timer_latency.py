"""Measure screen -> Nano capture latency with an on-screen millisecond timer.

This laptop shows a full-screen timer: large digits for people, and between four
ArUco markers a row of black/white cells that encode the laptop time in ms
(20 bits + 4-bit check; every cell has a complement cell below it). The Nano
reads the capture card the same way realtime.py does (cv2 V4L2, MJPG 1920x1080
60 fps, default buffers, grab + retrieve, time.monotonic() after retrieve) and
keeps a 960x540 grayscale copy of the newest frames. A minimum-RTT ping over the
same SSH pipe gives the Nano - laptop monotonic clock offset.

    latency = Nano frame arrival (laptop clock) - laptop time encoded in that frame

Included: laptop drawing + compositor + panel scan-out (display latency is not
removed, so the result is an upper bound), camera exposure and processing, HDMI,
capture card, USB and MJPEG decode. A displayed image stays on screen for one
refresh (16.7 ms), so single frames scatter by about that much.

Nothing is installed on the Nano and no motor command is sent. Stop realtime.py
first: only one program can open the capture card.

    .venv/bin/python scripts/measure_timer_latency.py --self-test   # decoder check, no hardware
    .venv/bin/python scripts/measure_timer_latency.py               # camera pointed at this screen
"""
import argparse
import base64
import csv
import json
from pathlib import Path
import statistics
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

BITS = 20
CHECK_BITS = 4
CELLS = BITS + CHECK_BITS
MARKER_IDS = (0, 1, 2, 3)  # top-left, top-right, bottom-left, bottom-right

# Runs on the Nano with its Python 3.6; protocol: one JSON object per line.
NANO_AGENT = r'''
import base64, glob, json, os, sys, threading, time
import cv2
import numpy as np

def reply(obj):
    sys.stdout.write(json.dumps(obj) + "\n")
    sys.stdout.flush()

def resolve(device):
    if device != "auto":
        return int(device) if device.isdigit() else device
    for node in sorted(glob.glob("/sys/class/video4linux/video*")):
        try:
            ids = (open(node + "/device/../idVendor").read().strip() + ":" +
                   open(node + "/device/../idProduct").read().strip())
            index = open(node + "/index").read().strip()
        except (IOError, OSError):
            continue
        if ids == "2b89:5389" and index == "0":
            return "/dev/" + os.path.basename(node)
    raise RuntimeError("UGREEN 2b89:5389 image node not found")

class Grabber(threading.Thread):
    """Same read as realtime.read_timed: grab, retrieve, then the arrival time."""
    def __init__(self, capture):
        threading.Thread.__init__(self, daemon=True)
        self.capture = capture
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.packet = None
        self.error = None

    def run(self):
        sequence = 0
        try:
            while not self.stop.is_set():
                started = time.monotonic()
                if not self.capture.grab():
                    self.error = "grab failed"
                    break
                ok, image = self.capture.retrieve()
                arrived = time.monotonic()
                if not ok:
                    self.error = "retrieve failed"
                    break
                with self.condition:
                    self.packet = (sequence, arrived, image, (arrived - started) * 1000.)
                    self.condition.notify_all()
                sequence += 1
        except Exception as error:
            self.error = str(error)
        finally:
            with self.condition:
                self.condition.notify_all()

    def get(self, after, timeout):
        with self.condition:
            self.condition.wait_for(lambda: self.error or (self.packet and self.packet[0] > after), timeout)
            return self.packet if self.packet and self.packet[0] > after else None

capture = grabber = None
frames = []
for line in sys.stdin:
    request = json.loads(line)
    command = request["cmd"]
    try:
        if command == "clock":
            reply({"t": time.monotonic()})
        elif command == "open":
            device = resolve(request["device"])
            capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if not capture.isOpened():
                raise RuntimeError("cannot open {}".format(device))
            width, height = map(int, request["size"].split("x"))
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*request["fourcc"]))
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            capture.set(cv2.CAP_PROP_FPS, request["fps"])
            if request.get("buffers"):
                capture.set(cv2.CAP_PROP_BUFFERSIZE, request["buffers"])
            grabber = Grabber(capture)
            grabber.start()
            first = grabber.get(-1, 5.)
            if first is None:
                raise RuntimeError("no frame within 5 s ({})".format(grabber.error))
            fourcc = int(capture.get(cv2.CAP_PROP_FOURCC))
            reply({"ok": True, "device": str(device), "shape": list(first[2].shape),
                   "fourcc": "".join(chr((fourcc >> (8 * i)) & 255) for i in range(4)),
                   "fps": capture.get(cv2.CAP_PROP_FPS), "buffers": capture.get(cv2.CAP_PROP_BUFFERSIZE)})
        elif command == "record":
            frames = []
            last = grabber.packet[0] if grabber.packet else -1
            first_sequence = None
            read_ms = []
            deadline = time.monotonic() + request["seconds"]
            while time.monotonic() < deadline:
                packet = grabber.get(last, .5)
                if packet is None:
                    if grabber.error:
                        raise RuntimeError(grabber.error)
                    continue
                sequence, arrived, image, read_call_ms = packet
                last = sequence
                if first_sequence is None:
                    first_sequence = sequence
                # Keep the CPU cost far below the capture thread's MJPEG decode: nearest resize, green channel,
                # JPEG only after recording.
                small = cv2.resize(image, (request["width"], request["width"] * image.shape[0] // image.shape[1]),
                                   interpolation=cv2.INTER_NEAREST)[:, :, 1].copy()
                # A truncated MJPEG frame repeats its last decoded row to the bottom.
                changing = np.flatnonzero(np.any(small[1:] != small[:-1], axis=1))
                valid_rows = int(changing[-1]) + 2 if changing.size else 0
                frames.append({"seq": sequence, "arrived": arrived, "read_ms": read_call_ms,
                               "valid_rows": valid_rows, "rows": small.shape[0], "image": small})
                read_ms.append(read_call_ms)
            captured = (last - first_sequence + 1) if first_sequence is not None else 0
            reply({"ok": True, "kept": len(frames), "captured": captured,
                   "capture_fps": captured / float(request["seconds"])})
        elif command == "dump":
            for frame in frames:
                ok, jpeg = cv2.imencode(".jpg", frame.pop("image"), [cv2.IMWRITE_JPEG_QUALITY, 90])
                frame["jpeg"] = base64.b64encode(jpeg.tobytes()).decode("ascii")
                reply(frame)
            frames = []
            reply({"done": True})
        elif command == "quit":
            break
        else:
            raise RuntimeError("unknown command " + command)
    except Exception as error:
        reply({"ok": False, "error": str(error)})
if grabber is not None:
    grabber.stop.set()
    grabber.join(2.)
if capture is not None:
    capture.release()
'''


# ---------------------------------------------------------------- pattern

class Layout:
    """Screen geometry of markers and cells, in screen pixels."""
    def __init__(self, width, height):
        self.width, self.height = width, height
        self.margin = int(round(height * .04))
        self.marker = int(round(height * .17))
        m, s = self.margin, self.marker
        self.marker_origins = {0: (m, m), 1: (width - m - s, m), 2: (m, height - m - s), 3: (width - m - s, height - m - s)}
        # Reference black, reference white, then CELLS data cells, in one row between the top markers' bottom edge
        # and the digits; the complement row sits directly below.
        left, right = m, width - m
        self.cell_w = (right - left) / float(CELLS + 2)
        self.cell_h = int(round(height * .12))
        self.row_top = m + s + int(round(height * .05))
        self.cell_left = left

    def cell_rect(self, index, row):
        x0 = self.cell_left + index * self.cell_w
        y0 = self.row_top + row * self.cell_h
        return x0, y0, x0 + self.cell_w, y0 + self.cell_h

    def marker_corners(self, marker_id):
        x, y = self.marker_origins[marker_id]
        s = self.marker
        return np.float32([[x, y], [x + s, y], [x + s, y + s], [x, y + s]])  # ArUco order: TL, TR, BR, BL


def check_bits(value):
    return ((value * 2654435761) >> 28) & 0xF


def encode(value):
    value &= (1 << BITS) - 1
    word = (value << CHECK_BITS) | check_bits(value)
    return [(word >> (CELLS - 1 - i)) & 1 for i in range(CELLS)]


def decode_bits(bits):
    word = 0
    for bit in bits:
        word = (word << 1) | bit
    value, check = word >> CHECK_BITS, word & 0xF
    return value if check == check_bits(value) else None


class Renderer:
    def __init__(self, layout):
        self.layout = layout
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        base = np.full((layout.height, layout.width), 255, np.uint8)
        for marker_id in MARKER_IDS:
            image = cv2.aruco.generateImageMarker(dictionary, marker_id, layout.marker)
            x, y = layout.marker_origins[marker_id]
            base[y:y + layout.marker, x:x + layout.marker] = image
        for row in (0, 1):  # reference cells: black at index 0, white at index 1 in both rows
            x0, y0, x1, y1 = (int(round(v)) for v in layout.cell_rect(0, row))
            base[y0:y1, x0:x1] = 0
        cv2.putText(base, 'The Toad timer latency: keep all four corner squares in view. Esc stops.',
                    (layout.margin + layout.marker + 20, layout.height - layout.margin - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, .8, 80, 2, cv2.LINE_AA)
        self.base = base

    def draw(self, value):
        image = self.base.copy()
        layout = self.layout
        for i, bit in enumerate(encode(value)):
            for row, black in ((0, bit), (1, 1 - bit)):
                if black:
                    x0, y0, x1, y1 = (int(round(v)) for v in layout.cell_rect(i + 2, row))
                    image[y0:y1, x0:x1] = 0
        text = '{:.3f} s'.format(value / 1000.)
        scale = layout.height / 220.
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, scale, 6)
        y = layout.row_top + 2 * layout.cell_h + (layout.height - layout.margin - layout.marker
                                                  - layout.row_top - 2 * layout.cell_h + th) // 2
        cv2.putText(image, text, ((layout.width - tw) // 2, y), cv2.FONT_HERSHEY_DUPLEX, scale, 0, 6, cv2.LINE_AA)
        return image


# ---------------------------------------------------------------- decoder

class Decoder:
    def __init__(self, layout):
        self.layout = layout
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        self.homography = None
        # 5x5 sample points inside the central half of every cell, in screen pixels.
        offsets = np.linspace(.25, .75, 5)
        points = []
        for row in (0, 1):
            for index in range(CELLS + 2):
                x0, y0, x1, y1 = layout.cell_rect(index, row)
                for fy in offsets:
                    for fx in offsets:
                        points.append((x0 + fx * (x1 - x0), y0 + fy * (y1 - y0)))
        self.sample_points = np.float32(points).reshape(-1, 1, 2)

    def locate(self, gray):
        corners, ids, _ = self.detector.detectMarkers(gray)
        found = {}
        if ids is not None:
            for corner, marker_id in zip(corners, ids.ravel()):
                if int(marker_id) in MARKER_IDS:
                    found[int(marker_id)] = corner.reshape(4, 2)
        if len(found) >= 3:
            source = np.concatenate([self.layout.marker_corners(i) for i in sorted(found)])
            target = np.concatenate([found[i] for i in sorted(found)])
            homography, _ = cv2.findHomography(source, target)
            if homography is not None:
                self.homography = homography
        return len(found)

    def decode(self, gray):
        markers = self.locate(gray)
        result = {'markers': markers, 'value': None, 'reason': None, 'min_margin': None}
        if self.homography is None:
            result['reason'] = 'markers_not_found'
            return result
        mapped = cv2.perspectiveTransform(self.sample_points, self.homography).reshape(-1, 2)
        h, w = gray.shape
        if (mapped[:, 0].min() < 0 or mapped[:, 1].min() < 0 or mapped[:, 0].max() > w - 1 or mapped[:, 1].max() > h - 1):
            result['reason'] = 'cells_outside_frame'
            return result
        sampled = cv2.remap(gray.astype(np.float32), mapped[:, 0].reshape(-1, 1).copy(),
                            mapped[:, 1].reshape(-1, 1).copy(), cv2.INTER_LINEAR).reshape(2, CELLS + 2, 25).mean(axis=2)
        black, white = sampled[:, 0].mean(), sampled[:, 1].mean()
        contrast = white - black
        result['contrast'] = float(contrast)
        if contrast < 20:
            result['reason'] = 'low_contrast'
            return result
        top, bottom = sampled[0, 2:], sampled[1, 2:]
        margin = np.abs(top - bottom) / contrast
        result['min_margin'] = float(margin.min())
        if margin.min() < .35:
            result['reason'] = 'ambiguous_cell'  # display change or tearing during exposure
            return result
        value = decode_bits([int(t < b) for t, b in zip(top, bottom)])
        if value is None:
            result['reason'] = 'check_failed'
            return result
        result['value'] = value
        return result


# ---------------------------------------------------------------- Nano link

class Nano:
    def __init__(self, ssh_options):
        code = base64.b64encode(NANO_AGENT.encode()).decode('ascii')
        command = ['ssh'] + ssh_options + ['toad-nano',
                   "python3 -u -c 'import base64;exec(base64.b64decode(\"{}\").decode())'".format(code)]
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)

    def send(self, **request):
        self.process.stdin.write((json.dumps(request) + '\n').encode())
        self.process.stdin.flush()

    def receive(self):
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError('Nano agent exited (exit code {})'.format(self.process.poll()))
        return json.loads(line)

    def call(self, **request):
        self.send(**request)
        answer = self.receive()
        if answer.get('ok') is False:
            raise RuntimeError('Nano: ' + answer['error'])
        return answer

    def clock_offset(self, count=40):
        samples = []
        for _ in range(count):
            before = time.monotonic()
            remote = self.call(cmd='clock')['t']
            after = time.monotonic()
            samples.append({'rtt_ms': (after - before) * 1000., 'offset_s': remote - (before + after) / 2.})
        best = min(samples, key=lambda s: s['rtt_ms'])
        return best, samples

    def close(self):
        try:
            self.send(cmd='quit')
            self.process.stdin.close()
            self.process.wait(10)
        except Exception:
            self.process.kill()


def ssh_options(args):
    base = ['-F', str(Path.home() / '.ssh/toad_nano_config'), '-o', 'ConnectTimeout=5', '-o', 'BatchMode=yes']
    if subprocess.run(['ssh'] + base + ['toad-nano', 'true'], capture_output=True).returncode == 0:
        print('Connected to the Nano over IPv4 (192.168.120.32)')
        return base
    # ssh expands % in HostName, so the zone separator is written %%.
    linked = base + ['-o', 'HostName={}%%{}'.format(args.link_local, args.iface), '-o', 'HostKeyAlias=192.168.120.32']
    if subprocess.run(['ssh'] + linked + ['toad-nano', 'true'], capture_output=True).returncode != 0:
        raise SystemExit('The Nano does not answer on 192.168.120.32 or {}%{}'.format(args.link_local, args.iface))
    print('Connected to the Nano over the direct-cable IPv6 link-local address')
    return linked


# ---------------------------------------------------------------- reporting

def summary(values):
    values = sorted(values)
    if not values:
        return None
    pick = lambda q: values[min(len(values) - 1, int(q * len(values)))]
    return {'n': len(values), 'median_ms': statistics.median(values), 'p10_ms': pick(.1), 'p90_ms': pick(.9),
            'min_ms': values[0], 'max_ms': values[-1], 'mean_ms': statistics.fmean(values),
            'stdev_ms': statistics.pstdev(values)}


def annotate(gray, decoder, text, path):
    image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if decoder.homography is not None:
        points = cv2.perspectiveTransform(decoder.sample_points, decoder.homography).reshape(-1, 2)
        for x, y in points[::25]:
            cv2.circle(image, (int(x), int(y)), 3, (0, 0, 255), -1)
    cv2.putText(image, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 0, 255), 2, cv2.LINE_AA)
    cv2.imwrite(str(path), image)


def self_test(args):
    """Render values, warp them like a tilted camera view, blur, add noise, decode."""
    layout = Layout(*map(int, args.screen_size.split('x')))
    renderer, decoder = Renderer(layout), Decoder(layout)
    rng = np.random.default_rng(1)
    wrong = failed = 0
    trials = 200
    for trial in range(trials):
        value = int(rng.integers(0, 1 << BITS))
        screen = renderer.draw(value)
        w, h = 960, 540
        jitter = rng.uniform(-60, 60, (4, 2))
        source = np.float32([[0, 0], [layout.width, 0], [layout.width, layout.height], [0, layout.height]])
        target = np.float32([[80, 40], [880, 60], [860, 500], [100, 480]]) + jitter.astype(np.float32)
        frame = cv2.warpPerspective(screen, cv2.getPerspectiveTransform(source, target), (w, h), borderValue=40)
        frame = cv2.GaussianBlur(frame, (0, 0), 1.2)
        frame = np.clip(frame * .7 + 30 + rng.normal(0, 6, frame.shape), 0, 255).astype(np.uint8)
        decoder.homography = None
        result = decoder.decode(frame)
        if result['value'] is None:
            failed += 1
        elif result['value'] != value:
            wrong += 1
    # A blend of two consecutive values (exposure across a display change) must be rejected, not misread.
    blended_wrong = blended_rejected = 0
    for trial in range(100):
        value = int(rng.integers(0, (1 << BITS) - 20))
        a, b = renderer.draw(value).astype(np.float32), renderer.draw(value + 17).astype(np.float32)
        decoder.homography = None
        result = decoder.decode(((a + b) / 2).astype(np.uint8))
        if result['value'] is None:
            blended_rejected += 1
        elif result['value'] not in (value, value + 17):
            blended_wrong += 1
    print('self-test: {} warped frames, {} not decoded, {} decoded wrong; {} blended frames, {} rejected, {} wrong'
          .format(trials, failed, wrong, 100, blended_rejected, blended_wrong))
    return 0 if wrong == 0 and blended_wrong == 0 and failed <= trials // 20 else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', type=Path, help='New directory; default results/timer-latency-<UTC time>')
    parser.add_argument('--seconds', type=float, default=10.)
    parser.add_argument('--warmup', type=float, default=2., help='Timer shown this long before recording')
    parser.add_argument('--device', default='auto', help='Nano V4L2 node, or auto for UGREEN 2b89:5389')
    parser.add_argument('--size', default='1920x1080')
    parser.add_argument('--fps', type=float, default=60.)
    parser.add_argument('--fourcc', default='MJPG')
    parser.add_argument('--buffers', type=int, default=0, help='CAP_PROP_BUFFERSIZE; 0 keeps the driver default '
                        '(realtime.py default)')
    parser.add_argument('--frame-width', type=int, default=960, help='Width of the grayscale copy sent back')
    parser.add_argument('--screen-size', default='1920x1200', help='Drawing size of the full-screen timer')
    parser.add_argument('--window-pos', default='0,0', help='A point on the screen to use for the window')
    parser.add_argument('--link-local', default='fe80::9cad:f84b:6098:305e')
    parser.add_argument('--iface', default='enp0s31f6')
    parser.add_argument('--save-frames', action='store_true', help='Also save every received frame as JPEG')
    parser.add_argument('--self-test', action='store_true', help='Check the decoder on synthetic frames only')
    args = parser.parse_args()
    if args.self_test:
        return self_test(args)

    output = args.output or Path('results') / time.strftime('timer-latency-%Y%m%dT%H%M%SZ', time.gmtime())
    output.mkdir(parents=True, exist_ok=False)
    layout = Layout(*map(int, args.screen_size.split('x')))
    renderer, decoder = Renderer(layout), Decoder(layout)

    nano = Nano(ssh_options(args))
    try:
        opened = nano.call(cmd='open', device=args.device, size=args.size, fps=args.fps, fourcc=args.fourcc,
                           buffers=args.buffers)
        print('Nano capture: {device} {fourcc} {shape} reported {fps} fps, buffers {buffers}'.format(**opened))
        before, before_samples = nano.clock_offset()
        print('Clock offset before: RTT {:.2f} ms'.format(before['rtt_ms']))

        draws = {}
        state = {'recording': None, 'error': None}
        ready = threading.Event()

        def record():
            try:
                ready.wait()
                time.sleep(args.warmup)
                state['recording'] = nano.call(cmd='record', seconds=args.seconds, width=args.frame_width)
            except Exception as error:
                state['error'] = error

        worker = threading.Thread(target=record, daemon=True)
        worker.start()
        window = 'The Toad timer latency'
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        x, y = map(int, args.window_pos.split(','))
        cv2.moveWindow(window, x + 50, y + 50)
        cv2.waitKey(100)
        cv2.setWindowProperty(window, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
        t0 = time.monotonic()
        aborted = False
        while worker.is_alive():
            now = time.monotonic()
            value = int(round((now - t0) * 1000.))
            image = renderer.draw(value)
            before_show = time.monotonic()
            cv2.imshow(window, image)
            key = cv2.waitKey(1) & 255
            draws.setdefault(value, (now, before_show, time.monotonic()))
            ready.set()
            if key == 27:
                aborted = True
                break
        cv2.destroyAllWindows()
        for _ in range(5):
            cv2.waitKey(10)
        if aborted:
            raise SystemExit('Stopped with Esc')
        worker.join()
        if state['error']:
            raise state['error']
        recording = state['recording']
        after, after_samples = nano.clock_offset()
        print('Clock offset after: RTT {:.2f} ms, drift {:.3f} ms'.format(
            after['rtt_ms'], (after['offset_s'] - before['offset_s']) * 1000.))
        nano.send(cmd='dump')
        frames = []
        while True:
            item = nano.receive()
            if item.get('done'):
                break
            frames.append(item)
    finally:
        nano.close()

    offset = (before['offset_s'] + after['offset_s']) / 2.
    draw_ms = [(b - a) * 1000. for a, b, c in draws.values()]
    show_ms = [(c - b) * 1000. for a, b, c in draws.values()]
    rows, reasons = [], {}
    samples_dir = output / 'samples'
    samples_dir.mkdir()
    if args.save_frames:
        (output / 'frames').mkdir()
    saved_ok = saved_bad = 0
    for frame in frames:
        jpeg = base64.b64decode(frame['jpeg'])
        gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if args.save_frames:
            (output / 'frames' / '{:06d}.jpg'.format(frame['seq'])).write_bytes(jpeg)
        result = decoder.decode(gray)
        arrived_local = frame['arrived'] - offset
        row = {'seq': frame['seq'], 'arrived_local_s': arrived_local, 'read_ms': frame['read_ms'],
               'valid_rows': frame['valid_rows'], 'markers': result['markers'], 'value_ms': result['value'],
               'reason': result['reason'], 'min_margin': result['min_margin'], 'latency_ms': None}
        if frame['valid_rows'] < frame['rows'] - 2:
            row['reason'], row['value_ms'] = 'truncated_mjpeg', None
        elif result['value'] is not None:
            shown = t0 + result['value'] / 1000.
            latency = (arrived_local - shown) * 1000.
            if result['value'] not in draws or not -50. < latency < 3000.:
                row['reason'] = 'value_not_drawn' if result['value'] not in draws else 'implausible_latency'
                row['value_ms'] = None
            else:
                row['latency_ms'] = latency
        reasons[row['reason'] or 'ok'] = reasons.get(row['reason'] or 'ok', 0) + 1
        rows.append(row)
        good = row['latency_ms'] is not None
        if (good and saved_ok < 4 and len(rows) % 40 == 1) or (not good and saved_bad < 3):
            text = ('shown {:.3f} s  latency {:.1f} ms'.format(row['value_ms'] / 1000., row['latency_ms']) if good
                    else 'not used: {}'.format(row['reason']))
            annotate(gray, decoder, text, samples_dir / '{}_{:06d}.png'.format('ok' if good else 'bad', frame['seq']))
            saved_ok, saved_bad = saved_ok + good, saved_bad + (not good)

    latencies = [r['latency_ms'] for r in rows if r['latency_ms'] is not None]
    first = {}
    for r in rows:  # the first camera frame that shows a displayed value
        if r['latency_ms'] is not None and r['value_ms'] not in first:
            first[r['value_ms']] = r['latency_ms']
    report = {
        'what': 'laptop screen timer -> Nano capture arrival (realtime.py read path); display latency included',
        'nano_capture': opened, 'recording': recording, 'seconds': args.seconds,
        'clock': {'offset_s': offset, 'rtt_before_ms': before['rtt_ms'], 'rtt_after_ms': after['rtt_ms'],
                  'drift_ms': (after['offset_s'] - before['offset_s']) * 1000.},
        'buffers_requested': args.buffers, 'size': args.size,
        'frames_received': len(rows), 'outcomes': reasons,
        'latency_all_frames': summary(latencies),
        'latency_first_frame_per_value': summary(list(first.values())),
        'laptop_draw_to_imshow_ms_median': statistics.median(draw_ms) if draw_ms else None,
        'laptop_imshow_waitkey_ms_median': statistics.median(show_ms) if show_ms else None,
        'distinct_values_drawn': len(draws),
        'nano_read_call_ms_median': statistics.median([f['read_ms'] for f in frames]) if frames else None,
    }
    (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    (output / 'clock_samples.json').write_text(json.dumps({'before': before_samples, 'after': after_samples}) + '\n')
    with open(output / 'frames.csv', 'w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]) if rows else ['seq'])
        writer.writeheader()
        writer.writerows(rows)

    print('Frames received {}, captured {} ({:.1f} fps), outcomes {}'.format(
        len(rows), recording['captured'], recording['capture_fps'], reasons))
    stats = report['latency_all_frames']
    if stats:
        print('Latency screen -> Nano arrival: median {median_ms:.1f} ms, p10 {p10_ms:.1f}, p90 {p90_ms:.1f}, '
              'min {min_ms:.1f}, max {max_ms:.1f} (n {n})'.format(**stats))
    else:
        print('No frame could be decoded; look at {}'.format(samples_dir))
    print('Laptop draw -> imshow median {:.1f} ms (part of the number above)'.format(
        report['laptop_draw_to_imshow_ms_median'] or 0.))
    print('Report: {}'.format(output / 'report.json'))
    return 0 if stats else 1


if __name__ == '__main__':
    sys.exit(main())
