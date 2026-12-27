"""Build the standalone ground PID and check the host fixtures."""
import csv
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent

def main():
    compiler = os.environ.get('CC', 'gcc')
    flags = ['-std=c99', '-O2', '-Wall', '-Wextra', '-Werror', '-I', str(ROOT/'src')]
    with tempfile.TemporaryDirectory() as tmp:
        for name in ('test_ground', 'faults', 'motor_matrix', 'ground_holdout'):
            exe = Path(tmp)/(name + ('.exe' if os.name=='nt' else ''))
            subprocess.run([compiler, *flags, ROOT/'tests'/(name+'.c'),
                            ROOT/'src'/'speed_tune.c', '-lm', '-o', exe], check=True)
            output = subprocess.check_output([exe], text=True)
            if name == 'test_ground':
                print(output.strip())
                continue
            rows = list(csv.DictReader(io.StringIO(output)))
            passed = sum(r['result']=='PASS' for r in rows)
            want = {'faults': (53,53), 'motor_matrix': (9,12), 'ground_holdout': (6,9)}
            if (passed,len(rows)) != want[name]:
                raise RuntimeError(f'{name} differs from reference')
            if name == 'motor_matrix':
                expected = (ROOT/'tests'/'ground_pid_matrix.csv').read_text('ascii')
                if expected != output:
                    raise RuntimeError('Standard matrix metrics changed')
            print(f'{name}: {passed}/{len(rows)}')
    subprocess.run([sys.executable, ROOT/'experiments'/'period.py'], check=True)

if __name__=='__main__':
    main()
