# Portability and target tracking evidence

Nine actual Linux CPU/CUDA jobs compare a matched-width YuNet baseline, two YuNet/SFace sessions, and six sports-ball runs. Each job retains full-precision summaries, raw stage timing, environment and source/model/config/code hashes. Original frame logs and video overlays remain local under `results/targets_2026-10-25/`.

`comparison.csv` summarizes observations. Appearance associations are algorithm hypotheses; recorded reacquisition events and T-to-P links do not establish true identity. Quality and physical sensor-to-output latency remain null. The ball class is COCO sports ball, used on basketball footage.

`browser_check.json` records a successful actual UI check of all seven candidates. `wheel_resolution.json` and the pip reports verify Python3.13 binary-dependency resolution for Windows x64, macOS ARM64 and macOS Intel. They are not execution tests on those operating systems. The configured CI matrix has not been run remotely here.
