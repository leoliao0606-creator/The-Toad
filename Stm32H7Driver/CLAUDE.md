# Agent instructions

Read RUNBOOK.md before touching the hardware: it has the rig state, the
commands, the debugging checklist and the next steps. PYTHON_API.md covers
the Python API.

- The rig is the three-axis Teensy 4.1 gimbal on **COM5**, 20 V supply.
- Run from this folder in PowerShell; Python is
  `$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe`.
- Only one program may own COM5. Every connection sends ESTOP.
- Connect with the rig at rest (0, 90, 45 deg): setup tells each axis that angle.
- Use bounded `TEST` commands (with `GUARD`) before open-ended `ENABLE`.
- Bring joints back to rest before disabling: released joints swing.
- Never clear an ESTOP a person triggered without being asked.
- After firmware changes: `.\build.ps1 -Flash` (Teensy 4.1 is the default
  board), then run the host tests.
