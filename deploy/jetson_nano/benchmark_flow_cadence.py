"""Experimental detector-every-other-frame + LK replay, never fake detections.

Flow-only frames contain advisory centers and no usable automatic angle. The
measured replay throughput is not detector FPS or physical camera latency.
"""
import argparse
import json
from pathlib import Path
import time
import cv2
import numpy as np
from flow_roi import FlowROI
from realtime import Processor, LivePhotoBinding, fit_frame, file_sha256


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine',required=True)
    parser.add_argument('--tracker-config',default='bytetrack_realtime.json')
    parser.add_argument('--video',required=True)
    parser.add_argument('--photo-profile',required=True,type=Path)
    parser.add_argument('--baseline-frames',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    if (args.output/'frames.jsonl').exists():
        parser.error('Preserve existing results; use a new output directory')
    cv2.setNumThreads(3)
    binding = LivePhotoBinding(json.loads(args.photo_profile.read_text()),12.,'center_crop',
        'offline_gh5_recording_fixed12mm',source_route='GH5 recording exact-pixel proxy; photo mapping unverified')
    baseline = {r['frame_id']:r for r in (json.loads(s) for s in args.baseline_frames.read_text().splitlines())}
    capture = cv2.VideoCapture(args.video)
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not capture.isOpened() or not np.isfinite(fps) or fps<=0:
        raise RuntimeError('Cannot open source with valid frame rate')
    processor = Processor(args.engine,args.tracker_config,roi=True,photo_binding=binding)
    flow = FlowROI()
    times,flow_times,errors = [],[],[]
    calls=steady_calls=advisories=angles=selected=0
    index=0
    try:
        processor.warmup()
        with (args.output/'frames.jsonl').open('x') as output:
            while True:
                tick=time.monotonic();ok,frame=capture.read()
                if not ok:
                    break
                timestamp=index*1000./fps
                proposal=None
                # A failed/expired seed cannot produce flow. Avoid resizing a
                # frame here only to resize it again in the detector fallback.
                if (index%2 and flow.points is not None and len(flow.points)>=6
                        and timestamp-flow.anchor_ms<=flow.max_age_ms):
                    image=fit_frame(frame,processor.engine.input_shape)
                    flow_tick=time.monotonic();proposal=flow.propose(image,timestamp)
                    flow_times.append((time.monotonic()-flow_tick)*1000.)
                if proposal is not None and proposal['accepted']:
                    center=[proposal['center_px'][0]*frame.shape[1]/image.shape[1],
                            proposal['center_px'][1]*frame.shape[0]/image.shape[0]]
                    row=dict(frame_id=index,timestamp_ms=timestamp,selected=None,target_found=False,
                        state='flow_advisory',source_size=[frame.shape[1],frame.shape[0]],
                        motion=processor.motion.update(timestamp,None,(frame.shape[1],frame.shape[0])),
                        angular_motion=dict(status='unavailable',reason='no_fresh_detector_observation',
                                            yaw_rate_rad_s=None,yaw_rate_deg_s=None),
                        flow_advisory=dict(center_px=center,points=proposal['points']),control_eligible=False)
                    advisories+=1
                    if baseline[index]['selected']:
                        errors.append(float(np.linalg.norm(np.asarray(center)-baseline[index]['selected']['center_px'])))
                else:
                    row,image=processor.process(frame,timestamp)
                    row.update(frame_id=index,flow_advisory=None)
                    calls+=1
                    steady_calls+=index>=10
                    if row['selected']:
                        selected+=1
                        box=[v*s for v,s in zip(row['selected']['bbox'],
                             (image.shape[1]/float(frame.shape[1]),image.shape[0]/float(frame.shape[0]))*2)]
                        flow.observe(image,timestamp,box)
                    else:
                        flow=FlowROI()
                    angles+=row['angular_motion']['status']=='available'
                output.write(json.dumps(row,allow_nan=False)+'\n');output.flush()
                times.append((time.monotonic()-tick)*1000.)
                index+=1
        tail=times[10:]
        steady_seconds=sum(tail)/1000.
        result=dict(frames=index,detector_calls=calls,flow_advisory_frames=advisories,
            selected_detector_frames=selected,angular_observed_frames=angles,
            all_frames_per_second=1000./float(np.mean(tail)),
            detector_call_fraction=calls/float(index),
            detector_calls_per_second_steady=steady_calls/steady_seconds,
            flow_proposal_ms_p50=float(np.median(flow_times)) if flow_times else None,
            flow_advisory_center_error_vs_full_detector_px_p50=float(np.median(errors)) if errors else None,
            flow_advisory_center_error_vs_full_detector_px_p95=float(np.percentile(errors,95)) if errors else None,
            engine_sha256=file_sha256(args.engine),video_sha256=file_sha256(args.video),
            baseline_frames_sha256=file_sha256(args.baseline_frames),
            note='Flow-only frames are advisory, selected=None and angle unavailable. No preview JPEG or camera. Center error is agreement with predictions, not labeled accuracy.')
        (args.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2),flush=True)
    finally:
        capture.release();processor.close()


if __name__=='__main__':
    main()
