"""Read board/encoder diagnostics with all motor drivers disabled."""
import sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench

directory = Path('logs') / time.strftime('diagnostics-%Y%m%d-%H%M%S')
directory.mkdir(parents=True, exist_ok=False)
bench = Bench('COM4', 1, directory)
try:
    bench.command('STATUS', expected='STATUS 1 ')
    bench.command('DIAG 1', expected='OK DIAG 1')
    bench.command('STATUS 1', expected='STATUS 1 ')
finally:
    bench.close()
print('DIAGNOSTICS:', directory.resolve(), flush=True)
