import pytest

from homemy_gripper.calibrate import run_calibration
from homemy_gripper.cli import main
from homemy_gripper.force_model import ForceEstimator
from homemy_gripper.gripper import Gripper, GripperConfig, GripperError, GripState
from homemy_gripper.sim import SimClock, SimServo, SimWorld


def make(world=None, close_sign=-1, config_sign=None, estimator=None, **servo_kwargs):
    clock = SimClock()
    world = world or SimWorld()
    servo = SimServo(clock, world, close_sign=close_sign, **servo_kwargs)
    cfg = GripperConfig(close_sign=config_sign if config_sign is not None else close_sign)
    gripper = Gripper(servo, cfg, estimator=estimator, clock=clock)
    gripper.start()
    return gripper, servo, world, clock


@pytest.mark.parametrize("sign", [-1, 1])
def test_reference_finds_end_stop_and_opens(sign):
    gripper, servo, _, _ = make(close_sign=sign)
    st = gripper.reference()
    assert st.state == GripState.IDLE
    assert abs(gripper.encoder.stop_position - servo.stop_position) <= 5
    assert st.opening_mm == pytest.approx(85.0, abs=0.3)


def test_grasp_object_reports_width_and_force():
    gripper, servo, world, _ = make(SimWorld(object_width_mm=40.0, object_stiffness=200.0))
    gripper.reference()
    st = gripper.grasp(force_n=10.0)
    assert st.state == GripState.GRASPED
    assert st.stalled and not st.reached_goal
    assert st.opening_mm == pytest.approx(40.0, abs=0.5)
    assert st.force_n == pytest.approx(servo.true_force(), rel=0.25)     # uncalibrated target
    assert st.goal_current_ma <= gripper.config.hold_current_ma          # holds with low current


def test_hold_current_keeps_grip_thanks_to_self_locking():
    gripper, servo, _, clock = make(SimWorld(object_width_mm=30.0))
    gripper.reference()
    gripper.grasp(force_n=20.0)
    held = servo.true_force()
    for _ in range(200):
        clock.sleep(0.01)
    assert servo.true_force() == pytest.approx(held, rel=0.01)
    assert gripper.monitor().state == GripState.GRASPED


def test_empty_grasp():
    gripper, _, _, _ = make()
    gripper.reference()
    st = gripper.grasp(force_n=8.0)
    assert st.state == GripState.EMPTY
    assert st.reached_goal and not st.stalled and st.force_n is None


def test_lost_object_detected():
    gripper, _, world, clock = make(SimWorld(object_width_mm=50.0))
    gripper.reference()
    assert gripper.grasp(force_n=10.0).state == GripState.GRASPED
    world.object_width_mm = None
    for _ in range(300):
        clock.sleep(0.01)
    st = gripper.monitor()
    assert st.state == GripState.LOST
    assert gripper.open().state == GripState.IDLE


def test_hardware_error_and_overtemperature():
    gripper, servo, world, _ = make(SimWorld(object_width_mm=40.0))
    gripper.reference()
    gripper.grasp(force_n=10.0)
    world.temperature_c = 70
    st = gripper.monitor()
    assert st.state == GripState.ERROR and not servo.torque
    world.temperature_c = 35
    servo.hardware_error = 0x20
    assert gripper.monitor().state == GripState.ERROR
    with pytest.raises(GripperError):
        gripper.grasp(force_n=5.0)


def test_grasp_requires_reference():
    gripper, _, _, _ = make()
    with pytest.raises(GripperError):
        gripper.grasp(force_n=5.0)


def test_missing_end_stop_is_an_error():
    gripper, _, _, _ = make(SimWorld(stop_enabled=False))
    st = gripper.reference()
    assert st.state == GripState.ERROR and gripper.encoder is None


def test_wrong_close_sign_needs_the_human_check():
    # Software cannot tell the pads from the open end stop; the CLI therefore asks a
    # person to confirm "wide open" after referencing. This test documents the reason.
    gripper, servo, _, _ = make(close_sign=-1, config_sign=1)
    st = gripper.reference()
    assert st.state == GripState.IDLE and st.opening_mm == pytest.approx(85.0, abs=0.5)
    assert servo.s < 5.0                       # but the real fingers stand almost closed


def test_force_request_is_limited():
    gripper, _, _, _ = make(SimWorld(object_width_mm=40.0))
    gripper.reference()
    st = gripper.grasp(force_n=500.0)
    assert st.state == GripState.GRASPED
    assert "limited" in st.detail
    with pytest.raises(ValueError):
        gripper.grasp(force_n=-1.0)


def test_calibration_improves_accuracy():
    world = SimWorld(object_width_mm=60.0, object_stiffness=120.0)
    gripper, servo, _, _ = make(world)
    gripper.reference()
    cal = run_calibration(gripper, [150, 300, 500, 700, 900], lambda c, st: servo.true_force())
    gripper.estimator = ForceEstimator(calibration=cal)
    gripper.open()
    world.object_width_mm = 35.0
    st = gripper.grasp(force_n=15.0)
    assert st.force_calibrated
    assert st.force_n == pytest.approx(servo.true_force(), rel=0.05)
    assert servo.true_force() == pytest.approx(15.0, rel=0.08)


def test_cli_sim_runs(capsys):
    lines = []
    assert main(["sim", "--kraft", "12", "--objekt", "45"], print_fn=lines.append) == 0
    text = "\n".join(lines)
    assert "GEGRIFFEN" in text and "VERLOREN" in text and "LEER" in text


def test_cli_motion_needs_direction_and_confirmation():
    lines = []
    rc = main(["greifen", "--port", "/dev/null", "--kraft", "5"], input_fn=lambda _: "ja",
              print_fn=lines.append)
    assert rc == 2 and "richtung" in lines[-1]
    lines.clear()
    rc = main(["referenz", "--port", "/dev/null", "--richtung", "1"], input_fn=lambda _: "nein",
              print_fn=lines.append)
    assert rc == 1
