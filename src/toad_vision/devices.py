"""Portable optional PyTorch device selection with explicit timing boundaries."""

import importlib
from numbers import Integral


def normalize_device(requested) -> str:
    """Normalize one device choice without importing Torch or probing hardware."""
    if isinstance(requested, bool) or not isinstance(requested, (str, Integral)):
        raise ValueError("A device must be auto, cpu, mps, cuda, or a CUDA index")
    value = str(requested).strip().lower()
    if value in {"auto", "cpu", "mps"}:
        return value
    if value == "cuda":
        return "0"
    if value.startswith("cuda:"):
        value = value[5:]
    if value.isdecimal():
        return str(int(value))
    raise ValueError("A device must be auto, cpu, mps, cuda, or a CUDA index")


def _torch(module, *, optional=False):
    if module is not None:
        return module
    try:
        return importlib.import_module("torch")
    except ModuleNotFoundError as error:
        if error.name == "torch":
            if optional:
                return None
            raise RuntimeError("PyTorch is required for the requested accelerator") from error
        raise RuntimeError("Could not load PyTorch; repair the optional backend environment") from error
    except ImportError as error:
        raise RuntimeError("Could not load PyTorch; repair the optional backend environment") from error


def _cuda_count(torch) -> int:
    cuda = getattr(torch, "cuda", None)
    if cuda is None or not cuda.is_available():
        return 0
    return int(cuda.device_count())


def _mps_available(torch) -> bool:
    mps = getattr(getattr(torch, "backends", None), "mps", None)
    return mps is not None and bool(mps.is_available())


def available_devices(torch_module=None) -> dict:
    """Discover optional accelerators on demand, keeping CPU usable on failure.

    This describes runtime capability, not a measured model performance result.
    A missing or broken Torch installation is reported for the GUI; loading a
    YOLO backend still requires its optional dependencies, including on CPU.
    """
    choices = [
        {"value": "auto", "label": "Auto", "available": True, "reason": None},
        {"value": "cpu", "label": "CPU", "available": True, "reason": None},
    ]
    errors = []
    try:
        torch = _torch(torch_module, optional=True)
        if torch is None:
            errors.append("PyTorch is not installed; install the YOLO dependencies to check accelerators.")
    except Exception as error:
        torch = None
        errors.append(f"Could not check PyTorch devices: {error}")

    cuda_choices = []
    cuda_reason = "CUDA is unavailable in this PyTorch environment."
    mps_reason = "Apple GPU (MPS) is unavailable in this PyTorch environment."
    mps_available = False
    if torch is None:
        cuda_reason = mps_reason = "PyTorch is missing or could not be loaded."
    else:
        try:
            for index in range(_cuda_count(torch)):
                name = torch.cuda.get_device_name(index)
                cuda_choices.append({"value": str(index), "label": f"CUDA GPU {index} · {name}",
                                     "available": True, "reason": None})
        except Exception as error:
            cuda_choices = []
            cuda_reason = f"CUDA discovery failed: {error}"
            errors.append(cuda_reason)
        try:
            mps_available = _mps_available(torch)
        except Exception as error:
            mps_reason = f"MPS discovery failed: {error}"
            errors.append(mps_reason)
    choices.extend(cuda_choices or [{"value": "0", "label": "CUDA GPU", "available": False,
                                     "reason": cuda_reason}])
    choices.append({"value": "mps", "label": "Apple GPU (MPS)", "available": mps_available,
                    "reason": None if mps_available else mps_reason})
    return {"devices": choices, "error": " ".join(errors) or None}


def resolve_torch_device(requested="auto", torch_module=None) -> str:
    """Resolve auto to CUDA, then MPS, then CPU; validate explicit requests.

    CUDA resolves to one decimal index accepted by Ultralytics. An explicit
    accelerator request never silently becomes CPU. CPU does not import Torch.
    Auto without Torch provides a CPU capability decision; a YOLO adapter still
    requires its separately installed Torch/Ultralytics dependencies.
    """
    device = normalize_device(requested)
    if device == "cpu":
        return "cpu"
    torch = _torch(torch_module, optional=device == "auto")
    if torch is None:
        return "cpu"
    if device == "auto":
        if _cuda_count(torch) > 0:
            return "0"
        return "mps" if _mps_available(torch) else "cpu"
    if device == "mps":
        if not _mps_available(torch):
            raise RuntimeError("Requested MPS device is unavailable; use auto or cpu explicitly")
        return "mps"
    if int(device) >= _cuda_count(torch):
        raise RuntimeError(f"Requested CUDA device {device} is unavailable; use auto or cpu explicitly")
    return device


def synchronize_device(resolved, torch_module=None) -> None:
    """Wait for actual CUDA/MPS work before stopping a wall-time measurement."""
    device = normalize_device(resolved)
    if device == "auto":
        raise ValueError("Synchronization requires a resolved device, not auto")
    if device == "cpu":
        return
    torch = _torch(torch_module)
    if device == "mps":
        if not _mps_available(torch):
            raise RuntimeError("Requested MPS synchronization is unavailable")
        torch.mps.synchronize()
    else:
        if int(device) >= _cuda_count(torch):
            raise RuntimeError("Requested CUDA synchronization device is unavailable")
        torch.cuda.synchronize(int(device))
