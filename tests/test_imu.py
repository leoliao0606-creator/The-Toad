from pytest import approx, raises

from toad_imu import LeverArmCompensator, compensate_acceleration
from imu.imu_readings import compensate_acceleration as script_compensate


def test_imu_script_reexports_library_for_other_files():
    assert script_compensate((1.0, 2.0, 3.0), (0, 0, 0), (0, 0, 0)) == (
        1.0,
        2.0,
        3.0,
    )


def test_static_acceleration_remains_unchanged():
    assert compensate_acceleration(
        (1.0, 2.0, 3.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    ) == (1.0, 2.0, 3.0)


def test_lever_arm_removes_tangential_and_centripetal_acceleration():
    # A radial point, angular velocity and acceleration around the Z axis.
    reading = compensate_acceleration(
        (2.0, 3.0, 4.0),
        (0.0, 0.0, 2.0),
        (0.0, 0.0, 1.0),
        (1.0, 0.0, 0.0),
    )
    assert reading == approx((6.0, 2.0, 4.0))


def test_stateful_compensator_tracks_angular_acceleration():
    times = iter((10.0, 10.1))
    compensator = LeverArmCompensator(displacement=(0.0, 0.0, 0.0), clock=lambda: next(times))

    first = compensator.update((1.0, 2.0, 3.0), (1.0, 2.0, 3.0))
    second = compensator.update((1.0, 2.0, 3.0), (2.0, 4.0, 6.0))

    assert first.angular_acceleration == (0.0, 0.0, 0.0)
    assert second.dt == approx(0.1)
    assert second.angular_acceleration == approx((10.0, 20.0, 30.0))


def test_compensator_rejects_backwards_or_invalid_timestamps():
    compensator = LeverArmCompensator(clock=lambda: 1.0)
    compensator.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), timestamp=1.0)

    with raises(ValueError, match="backwards"):
        compensator.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), timestamp=0.5)


def test_invalid_vectors_are_rejected():
    with raises(ValueError, match="three"):
        compensate_acceleration((1.0, 2.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    with raises(ValueError, match="finite"):
        compensate_acceleration((float("nan"), 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
