#!/usr/bin/env python3
"""Run the post-recording Silver pipeline in a fixed, safe order."""

import argparse
import subprocess
import sys
from pathlib import Path


def run_pipeline(run_dir: Path) -> int:
    script_dir = Path(__file__).resolve().parent
    log_path = run_dir / 'automation.log'
    stages = ('silver_pipeline.py', 'export_images.py')

    with log_path.open('w', encoding='utf-8') as log:
        for stage in stages:
            script = script_dir / stage
            log.write(f'--- running {stage} ---\n')
            log.flush()
            result = subprocess.run(
                [sys.executable, str(script), '--run-dir', str(run_dir)],
                cwd=str(run_dir),
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            )
            if result.returncode != 0:
                log.write(f'--- {stage} failed with code '
                          f'{result.returncode} ---\n')
                return result.returncode
            log.write(f'--- {stage} completed ---\n')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    args = parser.parse_args()
    run_dir = args.run_dir.expanduser().resolve()
    if not run_dir.is_dir():
        parser.error(f'Run directory does not exist: {run_dir}')
    return run_pipeline(run_dir)


if __name__ == '__main__':
    raise SystemExit(main())
