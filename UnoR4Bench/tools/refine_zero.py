"""Refine the electrical zero under load (gravity sag biases the open-loop calibration).

Holds the motor closed-loop at --hold-deg from the zeroed rest position, steps the
electrical offset by --step-deg (electrical) either side of the saved value, and
records the mean drive voltage needed to hold. Torque per volt peaks at the true
offset, so the holding voltage is lowest there. Applies and saves the best.

    python tools/refine_zero.py --supply 20 --hold-deg 34
"""
import argparse
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import r4_bench as rb  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('--supply', type=float, default=20)
    ap.add_argument('--hold-deg', type=float, default=34)
    ap.add_argument('--step-deg', type=float, default=10)
    ap.add_argument('--span-deg', type=float, default=50)
    ap.add_argument('--settle', type=float, default=2.0)
    ap.add_argument('--no-save', action='store_true')
    a = ap.parse_args()

    link = rb.Link(a.port)
    try:
        vcap = a.supply / math.sqrt(3)
        for c in ('DISABLE', 'CLEAR', 'THERMAL 600 4', 'THERMAL RESET', f'SUPPLY {a.supply:g}', f'VLIMIT {vcap - 0.05:.3f}', 'VELLIMIT 2', 'MODE POS'):
            link.command(c, 'OK ' + c.split()[0])
        if link.status().get('calibrated') != '1':
            link.command('LOADCAL')
        z0 = float(link.command('EZERO', 'OK EZERO').split()[2])
        link.command('ZERO')
        link.command('ENABLE')
        hold = math.radians(a.hold_deg)
        link.command(f'TARGET {hold:.4f} 0.5', 'OK TARGET')
        time.sleep(abs(hold) / 0.5 + 1.5)

        def measure(offset_deg):
            z = z0 + math.radians(offset_deg)
            link.command(f'EZERO {z:.6f}', 'OK EZERO')
            time.sleep(a.settle * 0.5)
            link.capture = []
            link.send(f'STREAM 50 {int(a.settle * 500) + 300}')
            time.sleep(a.settle * 0.5 + 0.1)
            s, link.capture = link.capture, None
            if not s or not all(x['enabled'] for x in s):
                return None
            uq = sum(abs(x['uq']) for x in s) / len(s)
            err = math.degrees(sum(x['pos'] - x['target'] for x in s) / len(s))
            return uq, err

        results = {}
        base = measure(0)
        if base is None:
            raise rb.BenchError('no telemetry')
        results[0] = [base]
        print(f'Holding {a.hold_deg:g} deg; saved offset {math.degrees(z0):.1f} deg electrical')
        print(f'  offset    +0 deg el: drive {base[0]:5.2f} V, position error {base[1]:+6.2f} deg')
        for sign in (-1, 1):
            for k in range(1, int(a.span_deg // a.step_deg) + 1):
                off = sign * k * a.step_deg
                r = measure(off)
                if r is None:
                    raise rb.BenchError('motor stopped: ' + (link.log[-1] if link.log else '?'))
                results[off] = [r]
                print(f'  offset {off:+5.0f} deg el: drive {r[0]:5.2f} V, position error {r[1]:+6.2f} deg')
                if r[0] > 1.4 * base[0] or abs(r[1] - base[1]) > 5:
                    break  # clearly worse this way; stop before the load slips
            # walk back to the saved value before trying the other side
            for k in range(k - 1, -1, -1):
                link.command(f'EZERO {z0 + math.radians(sign * k * a.step_deg):.6f}', 'OK EZERO')
                time.sleep(0.4)
        avg = {off: sum(v[0] for v in rs) / len(rs) for off, rs in results.items()}
        best = min(avg, key=avg.get)
        # Parabolic fit through the best point and its neighbours for sub-step resolution.
        fine = best
        lo, hi = best - a.step_deg, best + a.step_deg
        if lo in avg and hi in avg:
            y0, y1, y2 = avg[lo], avg[best], avg[hi]
            den = y0 - 2 * y1 + y2
            if den > 0:
                fine = best + 0.5 * a.step_deg * (y0 - y2) / den
        z = z0 + math.radians(fine)
        link.command(f'EZERO {z:.6f}', 'OK EZERO')
        time.sleep(a.settle)
        print(f'Best offset {fine:+.1f} deg electrical from the saved value: drive {avg[best]:.2f} V '
              f'(was {avg.get(0, float("nan")):.2f} V at the saved value)')
        link.command('TARGET 0 0.5', 'OK TARGET')
        time.sleep(abs(hold) / 0.5 + 1.0)
        link.command('DISABLE')
        if not a.no_save:
            print(link.command('SAVECAL'))
    finally:
        link.close()


if __name__ == '__main__':
    main()
