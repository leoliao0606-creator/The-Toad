"""Direct-screen optical submit-to-processed-preview timing during live inference.

Uses the existing read-only preview; no second camera owner or GPU context.
The earliest consumed changed frame is not necessarily the earliest captured
changed frame. Display/compositor time is included; LCD scanout is unmeasured.
"""
import argparse,base64,json,threading,time,urllib.request
from collections import deque
from pathlib import Path
import cv2
import numpy as np
from measure_nano_optical_latency import sync


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8878');parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--trials',type=int,default=20);parser.add_argument('--window-pos',default='0,134')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    if (args.output/'report.json').exists():raise ValueError('Use a new output directory')
    before,_=sync(args.url);stop=threading.Event();samples=deque(maxlen=1200);errors=[]
    def read():
        after=-1
        while not stop.is_set():
            try:
                with urllib.request.urlopen(args.url+'/api/latest?after='+str(after),timeout=2) as response:packet=json.load(response)
                received=time.monotonic();row=packet['result']
                if not row or row['sequence']==after:continue
                after=row['sequence'];image=cv2.imdecode(np.frombuffer(base64.b64decode(packet['image_base64']),np.uint8),cv2.IMREAD_COLOR)
                gray=cv2.cvtColor(cv2.resize(image,(80,45),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY)
                samples.append({'row':row,'received_local_s':received,'decoded_local_s':time.monotonic(),'gray':gray})
            except OSError as error:
                errors.append(str(error))
                stop.wait(.1)
    thread=threading.Thread(target=read,daemon=True);thread.start()
    window='The Toad direct-screen latency test';events=[]
    cv2.namedWindow(window,cv2.WINDOW_NORMAL);x,y=map(int,args.window_pos.split(','));cv2.moveWindow(window,x+50,y+50);cv2.waitKey(100);cv2.setWindowProperty(window,cv2.WND_PROP_FULLSCREEN,cv2.WINDOW_FULLSCREEN)
    def flash(value,seconds,kind):
        image=np.full((720,1280,3),value,np.uint8);submitted=time.monotonic();cv2.imshow(window,image);cv2.waitKey(1);completed=time.monotonic()
        event={'state':value,'submitted_local_s':submitted,'gui_call_completed_local_s':completed,'kind':kind}
        end=submitted+seconds
        while time.monotonic()<end:
            if cv2.waitKey(10)&255==27:raise KeyboardInterrupt()
        return event
    try:
        events.append(flash(0,3.,'black_baseline'));events.append(flash(255,3.,'white_baseline'))
        value=255
        for _ in range(args.trials):
            value=0 if value else 255;events.append(flash(value,1.,'trial'))
        time.sleep(.6)
    finally:
        cv2.destroyWindow(window);cv2.waitKey(1);stop.set();thread.join(timeout=3)
    after,_=sync(args.url);offset=(before['offset_remote_minus_local_s']+after['offset_remote_minus_local_s'])/2.
    rows=list(samples)
    def baseline(event,next_event):
        selected=[r['gray'] for r in rows if event['submitted_local_s']+1.5<r['received_local_s']<next_event['submitted_local_s']]
        if len(selected)<3:raise ValueError('Insufficient baseline previews')
        return np.mean(selected,axis=0)
    black=baseline(events[0],events[1]);white=baseline(events[1],events[2]);delta=white-black
    if float(delta.max())<30:raise ValueError('Screen changes were not clearly received')
    mask=delta>float(delta.max())*.5;low=float(black[mask].mean());high=float(white[mask].mean());threshold=(low+high)/2.
    trials=[]
    for event in events[2:]:
        eligible=[r for r in rows if event['submitted_local_s']<=r['received_local_s']<event['submitted_local_s']+1.]
        hit=next((r for r in eligible if (float(r['gray'][mask].mean())>threshold)==bool(event['state'])),None)
        result=dict(event)
        if hit:
            row=hit['row'];t=event['submitted_local_s'];remote=t+offset
            result.update(sequence=row['sequence'],submit_to_consumed_source_read_ms=(row['capture_monotonic_s']-remote)*1000.,
                submit_to_processing_ms=(row['processing_completed_monotonic_s']-remote)*1000.,
                submit_to_preview_ready_ms=(row['preview_completed_monotonic_s']-remote)*1000.,
                submit_to_client_receive_ms=(hit['received_local_s']-t)*1000.,submit_to_client_decode_ms=(hit['decoded_local_s']-t)*1000.)
        trials.append(result)
    def stats(key):
        values=[r[key] for r in trials if key in r]
        return {'n':len(values),'missed':len(trials)-len(values),'p50':float(np.median(values)),'p95':float(np.percentile(values,95)),'min':min(values),'max':max(values)} if values else {'n':0}
    metrics={key:stats(key) for key in ['submit_to_consumed_source_read_ms','submit_to_processing_ms','submit_to_preview_ready_ms','submit_to_client_receive_ms','submit_to_client_decode_ms']}
    for name,gray in [('black',black),('white',white),('mask',mask.astype(np.uint8)*255)]:cv2.imwrite(str(args.output/(name+'.png')),cv2.resize(gray.astype(np.uint8),(800,450),interpolation=cv2.INTER_NEAREST))
    report={'metrics':metrics,'clock_before':before,'clock_after':after,'clock_half_rtt_bound_ms':max(before['rtt_ms'],after['rtt_ms'])/2.,'roi_fraction':float(mask.mean()),'black_level':low,'white_level':high,'errors':errors,'events':events,'trials':trials,
        'configuration':{'model':rows[-1]['row']['engine_name'],'detector_blur_sigma':rows[-1]['row'].get('detector_blur_sigma'),'threshold':rows[-1]['row']['selection_threshold']},
        'scope':'Screen submission to actual live Nano processed preview and local client receipt/decode. Includes stimulus display/compositor and camera/capture chain. Consumed source timestamps cannot isolate earliest camera arrival. Actual browser/LCD scanout not measured. Inspect saved baseline/mask images to confirm direct screen visibility.'}
    (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items() if k not in ['events','trials']},indent=2))


if __name__=='__main__':main()
