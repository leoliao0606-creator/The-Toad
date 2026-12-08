"""Replay a realtime record into the live page and check the full-chain pan view."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
import urllib.request

from playwright.sync_api import sync_playwright, expect

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--records', type=Path,
                        default=ROOT / 'results/nano-realtime-measurements/paced/paced-simulation-final.jsonl')
    parser.add_argument('--video', type=Path, default=ROOT.parent / 'test_footage_1/P1014364.MP4')
    parser.add_argument('--port', type=int, default=8879)
    parser.add_argument('--output', type=Path, default=ROOT / 'results/pan-preview-ui')
    parser.add_argument('--pan-path', default='velocity')
    parser.add_argument('--pan-smooth-ms', default='150')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    url = 'http://127.0.0.1:%d' % args.port
    command = [sys.executable, str(ROOT / 'deploy/jetson_nano/replay_preview.py'), '--records', str(args.records),
               '--port', str(args.port), '--linger', '8', '--pan-path', args.pan_path, '--pan-smooth-ms', args.pan_smooth_ms]
    if args.video.is_file():
        command += ['--video', str(args.video)]
    server = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    errors, shots = [], {}
    try:
        def latest():
            with urllib.request.urlopen(url + '/api/latest', timeout=2) as response:
                return json.load(response)['result']
        deadline = time.monotonic() + 30
        while True:
            try:
                if latest():
                    break
            except OSError:
                pass
            if time.monotonic() > deadline or server.poll() is not None:
                raise RuntimeError('Replay preview did not start: ' + (server.stdout.read() if server.poll() is not None else ''))
            time.sleep(.2)
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True, executable_path='/usr/bin/google-chrome')
            page = browser.new_page(viewport={'width': 1500, 'height': 1250})
            page.on('pageerror', lambda error: errors.append(str(error)))
            page.goto(url, wait_until='domcontentloaded')
            expect(page.locator('#seq')).not_to_have_text('—')
            assert 'RECORD REPLAY' in page.locator('#mode').inner_text()
            assert 'DRY-RUN' in page.locator('#banner').inner_text()
            page.wait_for_timeout(6000)  # let the history charts fill first
            deadline = time.monotonic() + 60
            while 'tracking' not in shots and time.monotonic() < deadline:
                pos, vel = page.locator('#pos-command').inner_text(), page.locator('#vel-command').inner_text()
                plotted = page.evaluate('samples.filter(p => p.vel !== null && !p.stop).length')
                if (pos.startswith('TARGET 1 ') and vel.startswith('TARGET 1 ') and vel != 'TARGET 1 0'
                        and plotted >= 10 and page.locator('#status').inner_text() == 'Tracking B1'):
                    path = args.output / 'pan-preview-tracking.png'
                    page.screenshot(path=str(path), full_page=True)
                    shots['tracking'] = {'path': str(path), 'position': page.locator('#pos-command').inner_text(),
                                         'velocity': page.locator('#vel-command').inner_text(),
                                         'active_badge': page.locator('.badge.active').inner_text()}
                page.wait_for_timeout(100)
            assert 'tracking' in shots, 'No frame with both path commands'
            finished = ''
            while not finished.startswith('{"published"'):  # recorded gaps can briefly show Stale mid-replay
                finished = server.stdout.readline()
                if not finished:
                    raise RuntimeError('Replay exited before publishing every frame')
            expect(page.locator('#status')).to_have_text('Stale', timeout=5000)
            assert page.locator('#yaw').inner_text() == '—' and page.locator('#speed').inner_text() == '—'
            assert page.locator('#pos-command').inner_text() == '—'
            path = args.output / 'pan-preview-stale.png'
            page.screenshot(path=str(path), full_page=True)
            shots['stale'] = {'path': str(path)}
            browser.close()
        assert not errors, errors
        server.communicate(timeout=30)
        report = {'records': str(args.records), 'video': str(args.video) if args.video.is_file() else None,
                  'javascript_errors': errors, 'screenshots': shots, 'replay_summary': json.loads(finished)}
        (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2))
    finally:
        if server.poll() is None:
            server.terminate()
            server.wait(timeout=5)


if __name__ == '__main__':
    main()
