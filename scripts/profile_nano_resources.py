"""Sample original Nano GPU load, CPU deltas and memory without extra packages.

GPU load is the driver's sampled busy fraction, not SM occupancy. This is not
nvidia-smi and does not attribute GPU activity to an individual process.
"""
import argparse
import json
from pathlib import Path
import time


def read_cpu():
    result = {}
    for line in Path('/proc/stat').read_text().splitlines():
        fields = line.split()
        if fields and fields[0].startswith('cpu'):
            values = list(map(int, fields[1:9]))
            result[fields[0]] = (sum(values), values[3] + values[4])
    return result


def memory():
    return {line.split(':')[0]: int(line.split()[1]) for line in
            Path('/proc/meminfo').read_text().splitlines() if ':' in line}


def read_int(path):
    try:
        return int(Path(path).read_text().strip())
    except (OSError, ValueError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--interval', type=float, default=.1)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.seconds <= 0 or args.interval <= 0:
        parser.error('Duration and interval must be positive')
    previous = read_cpu()
    start = time.monotonic()
    samples = []
    with args.output.open('x') as output:
        while time.monotonic() - start < args.seconds:
            time.sleep(args.interval)
            current = read_cpu()
            cpu = {}
            for key, (total, idle) in current.items():
                old_total, old_idle = previous[key]
                if total > old_total:
                    cpu[key] = 100. * (1. - (idle - old_idle) / float(total - old_total))
            previous = current
            mem = memory()
            load = read_int('/sys/devices/57000000.gpu/load')
            row = {'elapsed_s': time.monotonic() - start,
                   'gpu_busy_percent': load / 10. if load is not None else None,
                   'gpu_hz': read_int('/sys/devices/57000000.gpu/devfreq/57000000.gpu/cur_freq'),
                   'cpu_busy_percent': cpu, 'memory_available_kib': mem['MemAvailable'],
                   'swap_used_kib': mem['SwapTotal'] - mem['SwapFree']}
            samples.append(row)
            output.write(json.dumps(row) + '\n')
    gpu = [s['gpu_busy_percent'] for s in samples if s['gpu_busy_percent'] is not None]
    print(json.dumps({'samples': len(samples), 'elapsed_s': time.monotonic() - start,
        'gpu_busy_percent_mean': sum(gpu) / len(gpu) if gpu else None,
        'gpu_busy_percent_min': min(gpu) if gpu else None,
        'gpu_busy_percent_max': max(gpu) if gpu else None,
        'cpu_total_busy_percent_mean': sum(s['cpu_busy_percent']['cpu'] for s in samples) / len(samples),
        'memory_available_kib_last': samples[-1]['memory_available_kib'],
        'swap_used_kib_last': samples[-1]['swap_used_kib']}, indent=2))


if __name__ == '__main__':
    main()
