"""Device behavior is testable without installing Torch or owning a GPU."""

import importlib
from types import SimpleNamespace

import pytest

from toad_vision import devices
from toad_vision.devices import resolve_torch_device, synchronize_device


def fake_torch(*, cuda=False, count=0, mps=False):
    calls = []
    return SimpleNamespace(
        cuda=SimpleNamespace(is_available=lambda: cuda, device_count=lambda: count,
                             get_device_name=lambda index: f"Test GPU {index}",
                             synchronize=lambda index: calls.append(("cuda", index))),
        backends=SimpleNamespace(mps=SimpleNamespace(is_available=lambda: mps)),
        mps=SimpleNamespace(synchronize=lambda: calls.append(("mps", None))),
        calls=calls,
    )


def test_cpu_never_imports_torch(monkeypatch):
    def reject_import(name):
        raise AssertionError(f"Unexpected import: {name}")

    monkeypatch.setattr(importlib, "import_module", reject_import)
    assert resolve_torch_device("cpu") == "cpu"
    synchronize_device("cpu")


def test_auto_without_torch_is_a_portable_cpu_baseline(monkeypatch):
    def absent(name):
        raise ModuleNotFoundError("No module named 'torch'", name="torch")

    monkeypatch.setattr(importlib, "import_module", absent)
    assert resolve_torch_device("auto") == "cpu"
    with pytest.raises(RuntimeError, match="PyTorch"):
        resolve_torch_device("mps")


def test_broken_torch_dependency_is_not_hidden_as_a_cpu_fallback(monkeypatch):
    def broken(name):
        raise ModuleNotFoundError("Missing Torch dependency", name="torch_dependency")

    monkeypatch.setattr(importlib, "import_module", broken)
    with pytest.raises(RuntimeError, match="load PyTorch"):
        resolve_torch_device("auto")


@pytest.mark.parametrize("cuda,count,mps,expected", [
    (True, 2, True, "0"), (False, 0, True, "mps"),
    (False, 0, False, "cpu"), (True, 0, False, "cpu"),
])
def test_auto_uses_available_accelerator_then_cpu(cuda, count, mps, expected):
    assert resolve_torch_device("auto", fake_torch(cuda=cuda, count=count, mps=mps)) == expected


@pytest.mark.parametrize("requested,expected", [(0, "0"), ("cuda", "0"), ("cuda:1", "1"), ("1", "1"), (" CPU ", "cpu")])
def test_explicit_device_aliases_have_one_resolved_representation(requested, expected):
    assert resolve_torch_device(requested, fake_torch(cuda=True, count=2)) == expected


@pytest.mark.parametrize("requested", ["cuda", "0", "cuda:0", "1"])
def test_explicit_cuda_does_not_silently_fall_back(requested):
    with pytest.raises(RuntimeError, match="CUDA"):
        resolve_torch_device(requested, fake_torch(mps=True))


def test_explicit_cuda_index_must_exist():
    with pytest.raises(RuntimeError, match="CUDA"):
        resolve_torch_device("2", fake_torch(cuda=True, count=2))


def test_explicit_mps_is_validated_independently_of_cuda():
    assert resolve_torch_device("mps", fake_torch(mps=True)) == "mps"
    with pytest.raises(RuntimeError, match="MPS"):
        resolve_torch_device("mps", fake_torch(cuda=True, count=1))


@pytest.mark.parametrize("requested", [True, None, [], "", "gpu", "cuda:-1", "-1", "mps:0"])
def test_invalid_requests_fail_before_loading_torch(requested):
    with pytest.raises(ValueError, match="device"):
        resolve_torch_device(requested, fake_torch())


def test_accelerator_work_is_synchronized_on_the_resolved_device():
    torch = fake_torch(cuda=True, count=2, mps=True)
    synchronize_device("1", torch)
    synchronize_device("mps", torch)
    synchronize_device("cpu", torch)
    assert torch.calls == [("cuda", 1), ("mps", None)]


def test_synchronization_refuses_an_unresolved_device():
    with pytest.raises(ValueError, match="resolved"):
        synchronize_device("auto", fake_torch())


def test_device_choices_name_each_cuda_device_and_expose_cpu_and_mps():
    result = devices.available_devices(fake_torch(cuda=True, count=2, mps=True))
    assert result["error"] is None
    choices = {item["value"]: item for item in result["devices"]}
    assert list(choices) == ["auto", "cpu", "0", "1", "mps"]
    assert all(item["available"] and item["reason"] is None for item in choices.values())
    assert "Test GPU 1" in choices["1"]["label"]


def test_device_choices_include_unavailable_accelerators_with_reasons():
    result = devices.available_devices(fake_torch())
    assert result["error"] is None
    choices = {item["value"]: item for item in result["devices"]}
    assert choices["cpu"]["available"] and choices["auto"]["available"]
    for accelerator in ("0", "mps"):
        assert not choices[accelerator]["available"]
        assert choices[accelerator]["reason"]


@pytest.mark.parametrize("failure", [
    ModuleNotFoundError("No module named 'torch'", name="torch"),
    ModuleNotFoundError("Missing Torch dependency", name="torch_dependency"),
    ImportError("Broken Torch installation"),
    OSError("Missing accelerator library"),
    RuntimeError("Broken accelerator runtime"),
])
def test_optional_device_discovery_keeps_cpu_usable_on_torch_failures(monkeypatch, failure):
    def broken(name):
        raise failure
    monkeypatch.setattr(importlib, "import_module", broken)
    result = devices.available_devices()
    assert result["error"]
    choices = {item["value"]: item for item in result["devices"]}
    assert choices["cpu"]["available"] and choices["auto"]["available"]
    assert not choices["0"]["available"] and not choices["mps"]["available"]


def test_broken_cuda_discovery_does_not_hide_usable_mps():
    torch = fake_torch(mps=True)
    def broken():
        raise RuntimeError("CUDA driver failed")
    torch.cuda.is_available = broken
    result = devices.available_devices(torch)
    choices = {item["value"]: item for item in result["devices"]}
    assert result["error"] and "CUDA" in result["error"]
    assert not choices["0"]["available"] and choices["mps"]["available"]


def test_normalization_is_public_and_does_not_probe_hardware(monkeypatch):
    def reject_import(name):
        raise AssertionError(f"Unexpected import: {name}")
    monkeypatch.setattr(importlib, "import_module", reject_import)
    assert devices.normalize_device("CUDA:01") == "1"
