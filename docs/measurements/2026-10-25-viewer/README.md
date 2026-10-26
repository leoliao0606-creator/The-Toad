# Comparison viewer validation

The actual browser check used the supplied GH5 II recordings and all four local backends, with host device access for CUDA and MediaPipe initialization. It passed transport, source-coordinate selection, coverage, tracking reset, and JavaScript error checks. The project regression suite passed 72 tests and dependency validation.

See `browser_check.json` for operations checked and `validation.json` for the tested code hashes. The continuous-recording check is recorded separately. These are functional validations, not labeled accuracy, camera calibration or physical latency measurements. Screenshots remain local in `results/viewer_review/`.
