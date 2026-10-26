# Dependency snapshots

Install the portable project from `pyproject.toml` using the root README. The CPU/YuNet demonstration does not require CUDA.

`platform/` preserves exact versions from specific measured environments. A snapshot records what was installed for reproducibility; it does not establish wheel compatibility with another OS, Python version, architecture, driver or accelerator.

`platform/linux-cuda128-py313.txt` is the original Debian 13 / Python 3.13 / NVIDIA CUDA 12.8 measurement environment. It contains Linux NVIDIA/Triton dependencies and must not be used as a general Windows/macOS installer. Configure optional acceleration for a new system using its PyTorch installation instructions.
