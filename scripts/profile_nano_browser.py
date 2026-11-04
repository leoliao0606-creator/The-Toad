"""Measure actual latest-frame HTTP/decode/paint and cross-clock host age bounds."""
import argparse,json,time,urllib.request
from pathlib import Path
from playwright.sync_api import sync_playwright,TimeoutError as PlaywrightTimeout


def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--url',default='http://127.0.0.1:8878');parser.add_argument('--seconds',type=float,default=15);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
 clocks=[]
 for _ in range(15):
  lo=time.monotonic()
  with urllib.request.urlopen(args.url+'/api/clock',timeout=5) as response:s=json.load(response)
  hi=time.monotonic();clocks.append({'rtt_ms':(hi-lo)*1000,'offset':s['server_monotonic_s']-(lo+hi)/2})
 best=min(clocks,key=lambda x:x['rtt_ms']);offset=best['offset']
 with sync_playwright() as p:
  browser=p.chromium.launch(headless=True,executable_path='/usr/bin/google-chrome');page=browser.new_page(viewport={'width':1440,'height':1000});errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
  page.goto(args.url,wait_until='domcontentloaded')
  try:page.wait_for_load_state('networkidle',timeout=1500)
  except PlaywrightTimeout:pass
  page.evaluate("""() => {
   window.__measure={requests:[],images:[],paints:[]};
   const fetchOriginal=window.fetch;window.fetch=async function(...args){const before=performance.now();const response=await fetchOriginal(...args);const clone=response.clone();const data=await clone.json();window.__measure.requests.push({before,after:performance.now(),sequence:data.result?.sequence,capture:data.result?.capture_monotonic_s,published:data.result?.preview_completed_monotonic_s,server:data.server_monotonic_s,server_wait_ms:data.server_wait_ms||0});return response;};
   const drawOriginal=CanvasRenderingContext2D.prototype.drawImage;
   CanvasRenderingContext2D.prototype.drawImage=function(...args){const started=performance.now();const value=drawOriginal.apply(this,args);if(this.canvas.id==='frame'){const request=window.__measure.requests.at(-1);requestAnimationFrame(()=>{window.__measure.paints.push({time:performance.now(),sequence:request?.sequence,capture:request?.capture,published:request?.published,request_before:request?.before,request_after:request?.after,draw_call_ms:performance.now()-started});});}return value;};
  }""")
  # The original JS may be CSP restricted; this callback is trusted Playwright
  # evaluation. Timing ends at requestAnimationFrame, not physical LCD scanout.
  origin=page.evaluate('performance.timeOrigin/1000')
  browser_clock=page.evaluate('performance.now()/1000')
  local_mid=time.monotonic();browser_to_local=local_mid-browser_clock
  page.wait_for_timeout(args.seconds*1000)
  raw=page.evaluate('window.__measure');page.screenshot(path=str(args.output/'browser.png'),full_page=True)
  for paint in raw['paints']:
   if paint['capture'] is not None:
    now=paint['time']/1000+browser_to_local+offset
    paint['host_read_to_animation_frame_ms']=(now-paint['capture'])*1000
    paint['preview_ready_to_animation_frame_ms']=(now-paint['published'])*1000
  report={'seconds':args.seconds,'paint_count':len(raw['paints']),'distinct_sequences':len(set(x['sequence'] for x in raw['paints'])),
   'distinct_frames_per_second':len(set(x['sequence'] for x in raw['paints']))/args.seconds,
   'clock_sync':best,'browser_to_local_measurement':'One evaluate response; includes its return time uncertainty',
   'scope':'HTTP via SSH tunnel and headless Chrome; rAF callback before physical display scanout; not the user browser or LCD latency',
   'javascript_errors':errors,'samples':raw}
  (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items() if k!='samples'},indent=2));browser.close()


if __name__=='__main__':main()
