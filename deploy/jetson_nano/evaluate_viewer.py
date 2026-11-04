"""Record actual shared-viewer frames for desktop/Nano parity and saved replay."""
import argparse
import base64
import csv
import json
from pathlib import Path
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--implementation',choices=('desktop','nano'),default='nano')
    parser.add_argument('--root',type=Path,default=Path.cwd())
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--frames',type=int,default=690)
    parser.add_argument('--device',default='0')
    parser.add_argument('--video-name',default='P1014364.MP4')
    args=parser.parse_args()
    if args.implementation=='desktop':
        import torch
        torch.set_num_threads(4)
        from toad_vision.viewer_engine import ComparisonEngine
    else:
        from nano_desktop.viewer_engine import ComparisonEngine
    # Shared worker reports exception text to clients; retain its full traceback
    # in this evaluation log for legacy-library diagnostics.
    original_render=ComparisonEngine._render_frame
    def traced_render(self,index):
        try:return original_render(self,index)
        except Exception:
            import traceback
            traceback.print_exc()
            raise
    ComparisonEngine._render_frame=traced_render
    output=args.output.resolve(); output.mkdir(parents=True,exist_ok=True)
    if (output/'frames.jsonl').exists():
        raise ValueError('Preserve previous measurements; choose a new output directory')
    images=output/'comparison_frames'; images.mkdir(exist_ok=True)
    engine=ComparisonEngine(args.root,auto_load=False,display_width=960)
    started=time.monotonic()
    count=0; selected_count=0; angular_count=0
    try:
        video=next(v for v in engine.catalog['videos'] if v['name']==args.video_name)
        packet=engine.control({'action':'load','mode':'inference','video_id':video['id'],
                               'backend_id':'yolo26s_ball_botsort','device':args.device})
        while packet['session']['status']=='loading':
            packet=engine.snapshot(after=packet['revision'],timeout=1)
        if packet.get('error'):raise RuntimeError(packet['error'])
        target=min(args.frames,video['total_frames'])
        with open(str(output/'frames.jsonl'),'w') as records,open(str(output/'timings.csv'),'w',newline='') as times:
            writer=csv.DictWriter(times,fieldnames=['frame_id','backend_ms','processing_ms'])
            writer.writeheader()
            for index in range(target):
                if index:packet=engine.control({'action':'step','delta':1})
                if packet.get('error'):raise RuntimeError(packet['error'])
                row=packet['frame']
                if row['frame_id']!=index:raise RuntimeError('Noncontiguous frame publication')
                records.write(json.dumps(row,allow_nan=False)+'\n'); records.flush()
                writer.writerow(dict(frame_id=index,**{k:row['timings'].get(k) for k in ('backend_ms','processing_ms')}))
                (images/('%06d.jpg'%index)).write_bytes(base64.b64decode(packet['image_base64']))
                count+=1; selected_count+=row['selected'] is not None
                angular_count+=row['angular_motion']['status']=='available'
                if count%30==0:print('Processed {} / {}'.format(count,target),flush=True)
        session=packet['session']; private=engine._videos[video['id']]
        config=engine._config
        from hashlib import sha256
        value=sha256()
        with private['_path'].open('rb') as file:
            for block in iter(lambda:file.read(1024*1024),b''):value.update(block)
        source={'path':str(private['_path']),'sha256':value.hexdigest(),'width':video['width'],'height':video['height'],
                'avg_frame_rate':video['fps'],'frame_count':video['total_frames'],'focal_mm':video['focal_metadata_mm']}
        elapsed=time.monotonic()-started
        summary={'status':'complete','frames':count,'selected_frames':selected_count,'angular_frames':angular_count,
                 'wall_seconds':elapsed,'offline_fps':count/elapsed,'source':source,'config':config,
                 'backend_metadata':engine._backend.metadata,'calibration':session['calibration'],
                 'input_preprocessing':getattr(engine._capture,'info',None),
                 'scope':'Sequential shared viewer, decoder, inference, tracking, geometry, pair JPEG and saved artifacts; not camera latency'}
        (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        (output/'run.json').write_text(json.dumps({'status':'complete','source_video':str(private['_path']),
            'source':source,'config':config,'calibration':session['calibration'],
            'input_preprocessing':getattr(engine._capture,'info',None)},indent=2)+'\n')
        print(json.dumps({k:v for k,v in summary.items() if k not in ('config','source','calibration')},indent=2))
    finally:
        engine.close()


if __name__=='__main__':main()
