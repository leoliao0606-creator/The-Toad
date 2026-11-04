"""Check the actual Nano paced-video inference preview and stale-result behavior."""
import argparse
import json
from pathlib import Path
import time
import urllib.error
import urllib.request
from playwright.sync_api import sync_playwright, expect, TimeoutError as PlaywrightTimeout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8878')
    parser.add_argument('--output', type=Path, default=Path('results/nano-live-ui'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    def state():
        with urllib.request.urlopen(args.url+'/api/latest', timeout=2) as response:
            return json.load(response)
    deadline = time.monotonic()+240
    while True:
        try:
            if state()['result']:
                break
        except (OSError, TimeoutError):
            pass
        if time.monotonic() > deadline:
            raise RuntimeError('Nano preview did not become ready')
        time.sleep(.3)
    errors = []
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True, executable_path='/usr/bin/google-chrome')
        page = browser.new_page(viewport={'width':1440,'height':1000})
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.goto(args.url, wait_until='domcontentloaded')
        try:
            page.wait_for_load_state('networkidle', timeout=3000)
        except PlaywrightTimeout:
            pass
        expect(page.locator('#seq')).not_to_have_text('—')
        assert 'PACED VIDEO SIMULATION' in page.locator('#mode').inner_text()
        assert 'yolo26s_640x384.engine' in page.locator('#model').inner_text()
        first = state()['result']
        assert first['simulation'] and first['selection_threshold'] == .5
        assert first['calibration']['focal_mm'] == 12
        assert first['calibration']['capture_match'] == 'unverified_photo_to_video_assumption'
        samples = [first]
        observed = None
        for _ in range(30):
            value = state()['result']
            samples.append(value)
            if value['fresh'] and value['angular_motion']['status'] == 'available':
                assert value['selected']['logical_target_id'] == 'B1'
                assert value['angular_motion']['approximate']
                observed = value
                page.screenshot(path=str(args.output/'nano-live-observed.png'), full_page=True)
                break
            page.wait_for_timeout(200)
        assert observed is not None, 'No observed approximate angular rate during this sample'
        page.wait_for_timeout(1500)
        later = state()['result']
        assert later['sequence'] > first['sequence']
        assert later['skipped_frames'] > 0
        samples.append(later)
        # The finite paced file exits and closes the HTTP server at EOF. Keep
        # the tab open to verify its independent client freshness watchdog.
        deadline = time.monotonic()+40
        while True:
            try:
                value = state()['result']
                samples.append(value)
            except (OSError, TimeoutError):
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Finite simulation did not finish')
            page.wait_for_timeout(400)
        expect(page.locator('#status')).to_have_text('Stale', timeout=5000)
        assert page.locator('#yaw').inner_text() == '—'
        assert page.locator('#speed').inner_text() == '—'
        page.screenshot(path=str(args.output/'nano-live-stale.png'), full_page=True)
        assert not errors, errors
        report = {'simulation': True, 'url': args.url, 'javascript_errors': errors,
            'first_sequence':first['sequence'], 'later_sequence':later['sequence'],
            'later_skipped_frames':later['skipped_frames'], 'observed_sample':observed,
            'last_sample':samples[-1],
            'checks':['actual standalone Nano TensorRT inference', 'one latest-frame slot and sequence skips',
                'explicit 12mm approximate photo binding', 'observed B1 and angular rate',
                'preview labels paced simulation', 'client removes numeric rate and speed after disconnect']}
        (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if not k.endswith('sample')},indent=2))
        browser.close()


if __name__ == '__main__':
    main()
