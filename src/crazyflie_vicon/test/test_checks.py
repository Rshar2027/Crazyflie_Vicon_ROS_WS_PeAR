"""Run the bench-logic check scripts under pytest, so `colcon test` covers them.

WHY A WRAPPER RATHER THAN PLAIN PYTEST FILES
--------------------------------------------
The three scripts in test/scripts/ were written as standalone programs: they
assert at module level, tally pass/fail, and end in sys.exit(). That shape is
deliberate -- you can run any one of them directly while debugging a rigid body
and read a report, without pytest in the way.

Importing such a file is how pytest would collect it, and the sys.exit() at the
end turns even a clean run into a collection error. So each is run as its own
process and judged by its exit code, which is exactly the contract the scripts
already implement. Their output is captured and shown on failure.

Run one directly while debugging:

    python3 src/crazyflie_vicon/test/scripts/check_flip_guard.py
"""

import os
import subprocess
import sys

import pytest

SCRIPTS = os.path.join(os.path.dirname(__file__), 'scripts')

CHECKS = [
    # (script, what it protects)
    ('check_frame_check.py',
     'rigid-body frame maths: yaw offset, origin fit, motor-mix sign'),
    ('check_flip_guard.py',
     'the orientation guard: flip-filter latching, quat_age, upright gate'),
    ('check_tilt_origin.py',
     'the tilt discriminator: template-vs-world separation and its data gate'),
]


@pytest.mark.parametrize('script,protects', CHECKS,
                         ids=[c[0] for c in CHECKS])
def test_check_script(script, protects):
    path = os.path.join(SCRIPTS, script)
    proc = subprocess.run(
        [sys.executable, path],
        capture_output=True, text=True, timeout=600)
    assert proc.returncode == 0, (
        f'{script} reported failures ({protects})\n'
        f'--- stdout ---\n{proc.stdout}\n--- stderr ---\n{proc.stderr}')
