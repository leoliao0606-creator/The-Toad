"""Browser checks against the actual Nano viewer through the SSH tunnel."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import time
import urllib.request
from playwright.sync_api import sync_playwright,TimeoutError as PlaywrightTimeout


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8877')
    parser.add_argument('--output',type=Path,default=Path('results/nano-desktop-ui'))
    parser.add_argument('--saved-only',action='store_true',help='Exercise replay without allocating another GPU context')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    def state():
        with urllib.request.urlopen(args.url+'/api/state',timeout=15) as response:return json.load(response)
    errors=[]
    with sync_playwright() as p:
        browser=p.chromium.launch(headless=True,executable_path='/usr/bin/google-chrome')
        page=browser.new_page(viewport={'width':1920,'height':1080},device_scale_factor=1)
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto(args.url,wait_until='domcontentloaded')
        # This application deliberately keeps a long-poll open. Attempt the
        # standard idle wait, then use its explicit connected/frame DOM markers.
        try:page.wait_for_load_state('networkidle',timeout=4000)
        except PlaywrightTimeout:pass
        page.wait_for_function("document.getElementById('connection-label').textContent === 'Connected' && document.getElementById('frame-badge').textContent.startsWith('#')")
        assert page.locator('#mode-select').input_value()=='recorded'
        initial=state();assert initial['session']['total_frames']==690
        assert initial['session']['calibration']['focal_mm']==12
        assert initial['session']['backend_id']=='yolo26s_ball_botsort'
        def seek(index):
            page.locator('#frame-slider').evaluate("(el,v)=>{el.value=String(v);el.dispatchEvent(new Event('input',{bubbles:true}));el.dispatchEvent(new Event('change',{bubbles:true}));}",index)
            page.wait_for_function("document.getElementById('frame-badge').textContent === '#'+String(%d)"%index)
        seek(689)
        page.wait_for_function("document.getElementById('angular-readout').dataset.status === 'approximate'")
        saved=state();assert saved['frame']['frame_id']==689
        image_hash=hashlib.sha256(base64.b64decode(saved['image_base64'])).hexdigest()
        page.screenshot(path=str(args.output/'nano-saved-689.png'),full_page=True)
        seek(0)
        page.evaluate("""() => {
          window.__nanoReplayPaints = 0;
          const original = CanvasRenderingContext2D.prototype.drawImage;
          CanvasRenderingContext2D.prototype.drawImage = function(...args) {
            if (this.canvas.id === 'comparison-canvas') window.__nanoReplayPaints += 1;
            return original.apply(this,args);
          };
        }""")
        start=time.monotonic()
        page.locator('#play-button').click()
        page.wait_for_function("document.getElementById('play-label').textContent === 'Pause'")
        page.wait_for_timeout(2000)
        page.locator('#play-button').click()
        page.wait_for_function("document.getElementById('play-label').textContent === 'Play'")
        elapsed=time.monotonic()-start
        replay=state()
        paints=page.evaluate('window.__nanoReplayPaints')
        assert replay['frame']['frame_id']>=20
        assert replay['session']['mode']=='recorded'
        if args.saved_only:
            report={'url':args.url,'saved_frame_689_jpeg_sha256':image_hash,
                    'saved_replay_frames_advanced':replay['frame']['frame_id'],'saved_replay_wall_seconds':elapsed,
                    'saved_replay_source_frames_per_wall_second':replay['frame']['frame_id']/elapsed,
                    'browser_canvas_paints_during_replay':paints,'browser_canvas_paints_per_wall_second':paints/elapsed,
                    'javascript_errors':errors,'checks':['saved seek/play/pause','12mm saved calibration','approximate angular panel']}
            assert not errors,errors
            (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
            print(json.dumps(report,indent=2));browser.close();return
        # Switch to actual inference using the same visible controls as desktop.
        page.locator('#mode-select').select_option('inference')
        page.locator('#backend-select').select_option('yolo26s_ball_botsort')
        page.locator('#load-button').click()
        page.wait_for_function("document.getElementById('frame-badge').textContent === '#0' && document.getElementById('loading-overlay').hidden",timeout=120000)
        fresh=state();assert fresh['session']['mode']=='inference'
        assert fresh['session']['inference_width']==960
        assert fresh['session']['target_selection']['min_confidence']==.5
        assert fresh['session']['calibration']['focal_mm']==12
        for index in range(1,6):
            page.locator('#next-button').click()
            page.wait_for_function("document.getElementById('frame-badge').textContent === '#'+String(%d)"%index,timeout=30000)
        page.wait_for_function("document.getElementById('angular-readout').dataset.status === 'approximate'")
        live=state()
        assert live['frame']['angular_motion']['status']=='available'
        assert live['frame']['selected']['logical_target_id']=='B1'
        page.screenshot(path=str(args.output/'nano-inference-5.png'),full_page=True)
        # Reset remains an actual UI command and clears motion warmup.
        page.locator('#clear-target-button').click()
        page.wait_for_function("document.getElementById('motion-status').textContent === 'Warming up'")
        # Leave the UI on a useful, paused saved result; inference is selectable.
        page.locator('#mode-select').select_option('recorded')
        page.locator('#load-button').click()
        page.wait_for_function("document.getElementById('frame-badge').textContent === '#0' && document.getElementById('loading-overlay').hidden",timeout=120000)
        seek(689)
        assert not errors,errors
        report={'url':args.url,'saved_frame_689_jpeg_sha256':image_hash,
                'saved_replay_frames_advanced':replay['frame']['frame_id'],'saved_replay_wall_seconds':elapsed,
                'saved_replay_source_frames_per_wall_second':replay['frame']['frame_id']/elapsed,
                'browser_canvas_paints_during_replay':paints,'browser_canvas_paints_per_wall_second':paints/elapsed,
                'inference_frame':live['frame']['frame_id'],'inference_angular':live['frame']['angular_motion'],
                'selection':live['session']['target_selection'],'javascript_errors':errors,
                'checks':['same desktop interface','saved seek/play/pause','real TensorRT inference load/step',
                          'B1 threshold 0.50','12mm approximate calibration auto-loaded','angular overlay/panel',
                          'reset clears motion warmup','paused saved replay restored']}
        (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
        browser.close()


if __name__=='__main__':main()
