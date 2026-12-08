"""Name the copied run figures by when each run started, in Eastern time: YYMMDD_HHMM.png.

    python3 scripts/name_run_figures.py PNGS_DIR < nano_info.txt     (fetch_nano_runs.sh runs it)

fetch_nano_runs.sh copies the Nano's figures unchanged into PNGS_DIR/.by_run/ (so rsync can tell what it
has copied) and pipes in, from the Nano: its clock now, its boot time and the modification time of every run
record (epoch seconds). Each figure then gets a hard link PNGS_DIR/YYMMDD_HHMM.png, listed with its run in
PNGS_DIR/.names.tsv (figure, new name, how the time was found); names already given never change.

The run's start time comes from its record name gh5-live-<UTC stamp>Z:
  laptop    nano_live.sh stamps runs with the laptop's clock (TOAD_RUN_STAMP): the name is the real time.
            Recognised by a name far (over a day) from the record's Nano modification time.
  offset    the stamp is the Nano's own clock, which resets on every boot: for a run of the current boot the
            Nano-to-laptop offset now converts it.
  nanoclock a run of an earlier boot with the Nano's clock: the real time is unknown, so the name keeps the
            Nano's time and ends in _nanoclock.
Two runs in the same minute get -2, -3, ...
"""
import os
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

try:
    from zoneinfo import ZoneInfo
    EASTERN = ZoneInfo('America/New_York')
except ImportError:  # Python < 3.9: fixed EST
    EASTERN = timezone(timedelta(hours=-5), 'EST')

PREFIX, SUFFIX = 'gh5-live-', '.jsonl.accel.png'


def stamp_of(run_png):
    """UTC datetime of a figure name gh5-live-YYYYMMDDTHHMMSSZ.jsonl.accel.png, or None."""
    name = Path(run_png).name
    if not (name.startswith(PREFIX) and name.endswith(SUFFIX)):
        return None
    try:
        return datetime.strptime(name[len(PREFIX):-len(SUFFIX)], '%Y%m%dT%H%M%SZ').replace(tzinfo=timezone.utc)
    except ValueError:
        return None


def run_start(stamp, record_mtime, boot, nano_now, laptop_now):
    """(start time UTC, how): see the module docstring."""
    if record_mtime is not None and abs(stamp.timestamp() - record_mtime) > 86400:
        return stamp, 'laptop'
    if None not in (record_mtime, boot, nano_now, laptop_now) and record_mtime >= boot:
        return stamp + timedelta(seconds=laptop_now - nano_now), 'offset'
    return stamp, 'nanoclock'


def new_name(start, how, taken):
    base = start.astimezone(EASTERN).strftime('%y%m%d_%H%M') + ('_nanoclock' if how == 'nanoclock' else '')
    name, k = base + '.png', 2
    while name in taken:
        name, k = '{}-{}.png'.format(base, k), k + 1
    return name


def read_index(path):
    entries = {}
    if path.exists():
        for line in path.read_text().splitlines():
            parts = line.split('\t')
            if len(parts) >= 2:
                entries[parts[0]] = parts
    return entries


def read_nano_info(lines):
    """{'now': s, 'boot': s, 'mtimes': {record name: s}} from lines 'now N', 'boot B', 'mtime NAME S'."""
    info = {'now': None, 'boot': None, 'mtimes': {}}
    for line in lines:
        parts = line.split()
        try:
            if parts[0] in ('now', 'boot') and len(parts) == 2:
                info[parts[0]] = float(parts[1])
            elif parts[0] == 'mtime' and len(parts) == 3:
                info['mtimes'][os.path.basename(parts[1])] = float(parts[2])
        except (ValueError, IndexError):
            continue
    return info


def name_all(pngs, info, laptop_now):
    """Link every figure in pngs/.by_run under its time name; returns [(figure, new name, how)] added now."""
    pngs = Path(pngs)
    staged, index_path = pngs / '.by_run', pngs / '.names.tsv'
    entries = read_index(index_path)
    taken = set(e[1] for e in entries.values())
    added = []
    for figure in sorted(staged.glob(PREFIX + '*' + SUFFIX)):
        if figure.name not in entries:
            stamp = stamp_of(figure)
            if stamp is None:
                continue
            record = figure.name[:-len('.accel.png')]
            start, how = run_start(stamp, info['mtimes'].get(record), info['boot'], info['now'], laptop_now)
            name = new_name(start, how, taken)
            taken.add(name)
            entries[figure.name] = [figure.name, name, how]
            added.append((figure.name, name, how))
        target = pngs / entries[figure.name][1]
        if not (target.exists() and os.path.samefile(str(target), str(figure))):
            if target.exists():
                target.unlink()
            os.link(str(figure), str(target))  # a hard link: no second copy on disk
    index_path.write_text(''.join('\t'.join(e) + '\n' for e in sorted(entries.values(), key=lambda e: (e[1][:11], len(e[1]), e[1]))))
    return added


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    import time
    added = name_all(argv[0], read_nano_info(sys.stdin.read().splitlines()), time.time())
    for figure, name, how in added:
        print('  {} -> {}{}'.format(figure, name, '' if how != 'nanoclock' else '  (Nano clock: real time unknown)'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
