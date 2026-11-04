"""Compare candidate observations against saved desktop predictions, not labels."""
import argparse
import json
from pathlib import Path
import numpy as np


def iou(a, b):
    x1, y1, x2, y2 = a
    a1, b1, a2, b2 = b
    intersection = max(0., min(x2,a2)-max(x1,a1))*max(0., min(y2,b2)-max(y1,b1))
    union = (x2-x1)*(y2-y1)+(a2-a1)*(b2-b1)-intersection
    return intersection/union if union > 0 else 0.


def compare(reference, candidate):
    if len(reference) != len(candidate) or any(a['frame_id']!=b['frame_id'] for a,b in zip(reference,candidate)):
        raise ValueError('Comparison requires the same complete frame sequence')
    positives = sum(r['selected'] is not None for r in reference)
    both, missing, extra, overlaps = 0, [], [], []
    for a, b in zip(reference,candidate):
        if a['selected'] and b['selected']:
            # The candidate reads a resized proxy but reports its source pixels.
            width, height = b['source_size']
            scaled = [v*s for v,s in zip(b['selected']['bbox'],(3840./width,2160./height)*2)]
            overlaps.append(iou(a['selected']['bbox'], scaled))
            both += 1
        elif a['selected']:
            missing.append(a['frame_id'])
        elif b['selected']:
            extra.append(a['frame_id'])
    return {'frames': len(reference), 'desktop_selected_frames': positives,
        'candidate_selected_frames': sum(r['selected'] is not None for r in candidate),
        'desktop_positive_frames_retained': both, 'desktop_positive_fraction_retained': both/positives if positives else None,
        'desktop_positive_frames_with_iou_at_least_0_5': sum(v>=.5 for v in overlaps),
        'selected_presence_agreement': 1.-(len(missing)+len(extra))/len(reference),
        'common_selected_iou_p50': float(np.median(overlaps)) if overlaps else None,
        'common_selected_iou_p05': float(np.percentile(overlaps,5)) if overlaps else None,
        'missing_relative_to_desktop_frames': missing, 'extra_relative_to_desktop_frames': extra,
        'scope': 'Agreement with desktop predictions, not human-labeled accuracy; geometry normalized to original 3840x2160'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, default=Path('results/desktop_parity_reference/frames.jsonl'))
    parser.add_argument('--candidate', type=Path, nargs='+', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    reference = [json.loads(l) for l in args.reference.open()]
    result = {}
    for directory in args.candidate:
        candidate = [json.loads(l) for l in (directory/'frames.jsonl').open()]
        result[directory.name] = {'timing': json.loads((directory/'summary.json').read_text()),
                                  'comparison': compare(reference,candidate)}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    for name, entry in result.items():
        timing, quality = entry['timing'], entry['comparison']
        print('{}: {:.2f} steady offline FPS, {} selected, {:.1%} desktop positive frames retained'.format(
            name, timing['steady_fps_after_first_10'], quality['candidate_selected_frames'], quality['desktop_positive_fraction_retained']))


if __name__ == '__main__':
    main()
