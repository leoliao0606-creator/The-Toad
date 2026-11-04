"""Summarize a fixed tail of live telemetry without mixing startup or source modes."""
import argparse
from collections import deque
import json
from pathlib import Path
import numpy as np


def summarize(path,count=600):
    rows=deque(maxlen=count);meta=None;total=0;selected=0
    with path.open() as file:
        for line in file:
            try:row=json.loads(line)
            except ValueError:continue
            if row.get('type')=='metadata':meta=row
            if 'sequence' in row:
                total+=1;selected+=row['selected'] is not None;rows.append(row)
    frames=list(rows)
    if len(frames)<2:raise ValueError('Need at least 2 completed frame records')
    def stats(values):return {'p50':float(np.percentile(values,50)),'p95':float(np.percentile(values,95)),'mean':float(np.mean(values))}
    def delta(row):return row['capture_monotonic_s']+row['host_frame_age_ms']/1000.
    first,last=frames[0],frames[-1]
    result={'record_file':str(path),'metadata':meta,'processed_so_far':total,'selected_so_far':selected,'window_frames':len(frames),
        'window_sequence':[first['sequence'],last['sequence']],
        'processed_results_per_second':(len(frames)-1)/(delta(last)-delta(first)),
        'capture_receives_per_second':(last['sequence']-first['sequence'])/(last['capture_monotonic_s']-first['capture_monotonic_s']),
        'host_frame_age_at_processing_completion_ms':stats([r['host_frame_age_ms'] for r in frames]),
        'stages_ms':{key:stats([r['timings_ms'][key] for r in frames]) for key in last['timings_ms']},
        'selected_in_window':sum(r['selected'] is not None for r in frames),
        'window_raw_ball_score':stats([r['detector_diagnostics']['raw_max_ball_score'] for r in frames]) if 'detector_diagnostics' in last else None,
        'scope':'Physical capture and actual Nano inference; read call includes wait/decode, not separately USB latency; no browser/LCD scanout in processing timer'}
    for key in ('queue_wait_ms','capture_read_ms','capture_grab_ms','capture_decode_ms','preview_encode_publish_ms'):
        if key in last and last[key] is not None:result[key]=stats([r[key] for r in frames])
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--records',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--count',type=int,default=600);args=parser.parse_args()
    result=summarize(args.records,args.count);args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='metadata'},indent=2))


if __name__=='__main__':main()
