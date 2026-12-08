"""Compare Nano configurations against saved predictions, never labeled truth."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from compare_nano_candidates import compare, iou


def load(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def longest_run(flags):
    longest=current=0
    for flag in flags:
        current=current+1 if flag else 0
        longest=max(longest,current)
    return longest


def stats(values):
    return dict(count=len(values),p50=float(np.median(values)),p95=float(np.percentile(values,95)),
                mean=float(np.mean(values))) if values else None


def analyze(root,reference_path):
    reference=load(reference_path)
    baseline=load(root/'s-botsort-plain/frames.jsonl')
    report={}
    for directory in sorted(root.iterdir()):
        if not directory.is_dir() or not (directory/'summary.json').exists():
            continue
        summary=json.loads((directory/'summary.json').read_text())
        rows=load(directory/'frames.jsonl')
        coverage=compare(reference,rows)
        differences=[]
        for before,after in zip(baseline,rows):
            a,b=before['angular_motion'],after['angular_motion']
            if (a['status']=='available' and b['status']=='available' and before['selected']
                    and after['selected'] and iou(before['selected']['bbox'],after['selected']['bbox'])>=.5):
                differences.append(abs(a['yaw_rate_deg_s']-b['yaw_rate_deg_s']))
        ids=[r['selected']['track_id'] for r in rows if r['selected'] and r['selected']['track_id'] is not None]
        entry=dict(timing=summary,reference_prediction_agreement=coverage,
            angular_available_frames=sum(r['angular_motion']['status']=='available' for r in rows),
            angular_abs_difference_deg_s_vs_nano_s_botsort=stats(differences),
            longest_missing_reference_positive_run_frames=longest_run(
                a['selected'] is not None and b['selected'] is None for a,b in zip(reference,rows)),
            numeric_track_id_changes=sum(a!=b for a,b in zip(ids,ids[1:])),
            logical_target_ids=sorted(set(r['selected']['logical_target_id'] for r in rows if r['selected'])))
        flow=[r['optical_flow_roi'] for r in rows if 'optical_flow_roi' in r]
        if flow and 'flow_advisory_frames' not in summary:
            entry['flow_cost_ms']=dict(propose=stats([r['propose_ms'] for r in flow]),
                                      seed=stats([r['seed_ms'] for r in flow]))
        report[directory.name]=entry
    return dict(reference_sha256=hashlib.sha256(reference_path.read_bytes()).hexdigest(),
        angular_reference='Nano s-botsort-plain; same source-coordinate geometry/filter units',
        interpretation='Agreement with predictions, not labeled accuracy. Numeric ID changes are not physical identity changes. Offline throughput excludes preview/camera.',
        candidates=report)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--reference',type=Path,default=Path('results/desktop_parity_reference/frames.jsonl'))
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    report=analyze(args.root,args.reference)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    for name,entry in report['candidates'].items():
        timing=entry['timing'];agreement=entry['reference_prediction_agreement']
        speed=timing.get('steady_fps_after_first_10',timing.get('all_frames_per_second'))
        print(name,round(speed,2),'selected',agreement['candidate_selected_frames'],
              'retained',round(100*agreement['desktop_positive_fraction_retained'],1),
              'angles',entry['angular_available_frames'])


if __name__=='__main__':
    main()
