"""Measure screen-submit -> Nano capture/result using the live capture probe.

Clock offset is estimated with minimum-RTT HTTP exchanges. Display/compositor,
exposure, camera, HDMI, USB and decode remain one combined upstream measurement.
No motor commands; the existing Nano inference/capture process stays running.
"""
import argparse
import base64
import json
from pathlib import Path
import time
import urllib.request
import cv2
import numpy as np


def fetch(url):
    with urllib.request.urlopen(url,timeout=15) as response:
        return json.load(response)


def sync(url, count=15):
    samples=[]
    for _ in range(count):
        before=time.monotonic(); remote=fetch(url+'/api/clock')['server_monotonic_s'];after=time.monotonic()
        samples.append({'rtt_ms':(after-before)*1000.,'offset_remote_minus_local_s':remote-(before+after)/2.})
    return min(samples,key=lambda s:s['rtt_ms']),samples


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8878')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--trials',type=int,default=20)
    parser.add_argument('--window-pos',default='0,134')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    if (args.output/'optical-report.json').exists():raise ValueError('Use a new output directory')
    initial,initial_samples=sync(args.url)
    print('Clock minimum RTT {:.2f}ms'.format(initial['rtt_ms']),flush=True)
    window='The Toad optical latency measurement'
    cv2.namedWindow(window,cv2.WINDOW_NORMAL)
    x,y=map(int,args.window_pos.split(','));cv2.moveWindow(window,x+50,y+50);cv2.waitKey(100)
    cv2.setWindowProperty(window,cv2.WND_PROP_FULLSCREEN,cv2.WINDOW_FULLSCREEN)
    def show(value,duration,kind):
        image=np.full((720,1280,3),value,np.uint8)
        before=time.monotonic();cv2.imshow(window,image);cv2.waitKey(1);after=time.monotonic()
        event={'state':value,'submitted_local_s':before,'gui_call_completed_local_s':after,'kind':kind}
        end=before+duration
        while time.monotonic()<end:
            if cv2.waitKey(10)&255==27:raise KeyboardInterrupt()
        return event
    events=[]
    try:
        events.append(show(0,2.5,'black_baseline'))
        events.append(show(255,2.5,'white_baseline'))
        value=255
        for i in range(args.trials):
            value=0 if value else 255;events.append(show(value,.9,'trial'))
        time.sleep(.5)
    finally:
        cv2.destroyWindow(window);cv2.waitKey(1)
    final,final_samples=sync(args.url)
    probe=fetch(args.url+'/api/capture-probe')
    (args.output/'probe.json').write_text(json.dumps(probe)+'\n')
    offset=(initial['offset_remote_minus_local_s']+final['offset_remote_minus_local_s'])/2.
    captured=probe['capture_samples']
    times=np.array([r['capture_monotonic_s'] for r in captured])
    grids=np.array([np.frombuffer(base64.b64decode(r['gray_base64']),np.uint8).reshape(45,80) for r in captured])
    def steady(event,next_event):
        lo=event['submitted_local_s']+offset+1.
        hi=next_event['submitted_local_s']+offset
        chosen=grids[(times>lo)&(times<hi)]
        if len(chosen)<5:raise ValueError('Insufficient baseline frames')
        return chosen.astype(np.float32).mean(axis=0)
    black=steady(events[0],events[1]);white=steady(events[1],events[2]);diff=white-black
    if float(diff.max())<30:raise ValueError('Flashing screen was not visible to GH5')
    mask=diff>float(diff.max())*.5
    b,w=float(black[mask].mean()),float(white[mask].mean());threshold=(b+w)/2.
    levels=grids[:,mask].mean(axis=1)
    result_by_sequence={r['sequence']:r for r in probe['result_samples']}
    trials=[]
    for event in events[2:]:
        submitted=event['submitted_local_s']+offset
        eligible=(times>=submitted)&(times<submitted+.9)
        hit=eligible & ((levels>threshold) if event['state'] else (levels<threshold))
        indices=np.flatnonzero(hit)
        arrival=None if len(indices)==0 else float(times[indices[0]])
        # First processed result whose actual source image shows the changed state.
        result=None
        for index in np.flatnonzero(eligible):
            if not hit[index]:continue
            source=captured[index]
            result=result_by_sequence.get(source['sequence'])
            if result is not None:break
        row=dict(event)
        row['submit_to_capture_ms']=None if arrival is None else (arrival-submitted)*1000.
        row['submit_to_processing_ms']=None if result is None else (result['processing_completed_monotonic_s']-submitted)*1000.
        row['submit_to_preview_ready_ms']=None if result is None else (result['preview_completed_monotonic_s']-submitted)*1000.
        row['first_processed_sequence']=None if result is None else result['sequence']
        trials.append(row)
    def stats(key):
        values=[r[key] for r in trials if r[key] is not None]
        return {'n':len(values),'missed':len(trials)-len(values),'median':float(np.median(values)),
            'p95':float(np.percentile(values,95)),'min':min(values),'max':max(values)} if values else {'n':0,'missed':len(trials)}
    report={'trial_count':len(trials),'upstream_screen_submit_to_capture_ms':stats('submit_to_capture_ms'),
        'screen_submit_to_processing_ms':stats('submit_to_processing_ms'),
        'screen_submit_to_preview_ready_ms':stats('submit_to_preview_ready_ms'),
        'clock_sync_before':initial,'clock_sync_after':final,
        'clock_offset_drift_ms':abs(initial['offset_remote_minus_local_s']-final['offset_remote_minus_local_s'])*1000.,
        'clock_error_bound_ms':max(initial['rtt_ms'],final['rtt_ms'])/2.,
        'roi_fraction':float(mask.mean()),'black_level':b,'white_level':w,
        'display_submission_scope':'Local monotonic timestamp immediately before imshow; includes display/compositor delay',
        'scope':'Live Nano inference remains running. Exposure, camera/HDMI, USB and capture decode cannot be separated by this optical test. Browser rendering is measured separately.',
        'events':events,'trials':trials,'clock_samples':initial_samples+final_samples}
    (args.output/'optical-report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ['events','trials','clock_samples']},indent=2))


if __name__=='__main__':main()
