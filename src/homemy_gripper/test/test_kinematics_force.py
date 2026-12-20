import json

import pytest

from homemy_gripper.force_model import (STALL_MODEL_INPUT, STALL_MODEL_PHASE, Calibration,
                                        DriveParameters, ForceEstimator, model_current_for_force,
                                        model_force_per_finger)
from homemy_gripper.kinematics import (PULSES_PER_REV, S_STOP, TRAVEL, EncoderMap,
                                       finger_travel_from_nut, mechanical_advantage, nut_height)


# Values from hardware/gripper/85mm-xl330/README.md and Bilder/auslegung.json (Tr8x2)
def test_stroke_matches_design():
    stroke = nut_height(0.0) - nut_height(TRAVEL)
    assert stroke == pytest.approx(12.66, abs=0.01)
    assert stroke / 2.0 * PULSES_PER_REV == pytest.approx(25921, abs=3)
    assert (nut_height(TRAVEL) - nut_height(S_STOP)) / 2.0 == pytest.approx(0.48, abs=0.01)


@pytest.mark.parametrize("s", [-2.0, 0.0, 5.0, 20.0, 42.5, 45.5])
def test_nut_roundtrip(s):
    assert finger_travel_from_nut(nut_height(s)) == pytest.approx(s, abs=1e-6)


def test_mechanical_advantage_range():
    for s in (0.0, 10.0, 21.25, 30.0, 42.5):
        assert 0.28 < mechanical_advantage(s) < 0.32


@pytest.mark.parametrize("sign", [-1, 1])
def test_encoder_map_roundtrip(sign):
    enc = EncoderMap(stop_position=5000, close_sign=sign)
    assert enc.finger_travel(5000) == pytest.approx(S_STOP, abs=1e-3)
    for s in (0.0, 12.3, 40.0):
        assert enc.finger_travel(enc.position_for_finger_travel(s)) == pytest.approx(s, abs=0.01)
    closed, opened = enc.position_for_finger_travel(0.0), enc.position_for_finger_travel(TRAVEL)
    assert (closed - opened) * sign > 0


def test_encoder_map_rejects_bad_sign():
    with pytest.raises(ValueError):
        EncoderMap(0, 0)


@pytest.mark.parametrize("sensing", [STALL_MODEL_INPUT, STALL_MODEL_PHASE])
def test_model_inverse(sensing):
    drive = DriveParameters(current_sensing=sensing)
    for force in (2.0, 10.0, 25.0):
        current = model_current_for_force(force, 20.0, drive, quiescent_ma=20.0)
        assert model_force_per_finger(current, 20.0, drive, quiescent_ma=20.0) == pytest.approx(force)


def test_input_sensing_matches_phase_at_stall_current():
    phase = DriveParameters(current_sensing=STALL_MODEL_PHASE)
    inp = DriveParameters(current_sensing=STALL_MODEL_INPUT)
    full = model_force_per_finger(1470, 20.0, phase)
    assert model_force_per_finger(1470, 20.0, inp) == pytest.approx(full, rel=1e-6)
    # at partial current the supply-side reading means more force than a linear model
    assert model_force_per_finger(400, 20.0, inp) > 1.5 * model_force_per_finger(400, 20.0, phase)


def test_design_value_at_full_current_phase_model():
    # README: 40-44 N per finger at full current with the linear (phase) model
    drive = DriveParameters(current_sensing=STALL_MODEL_PHASE, screw_efficiency=0.463)
    assert 38.0 < model_force_per_finger(1470, 21.25, drive) < 46.0


def test_calibration_interpolates_and_scales(tmp_path):
    cal = Calibration(points=[(400, 8.0), (200, 4.0), (800, 15.0)], finger_travel=20.0)
    assert cal.points[0] == (200.0, 4.0)
    assert cal.force(300, 20.0) == pytest.approx(6.0)
    assert cal.force(1000, 20.0) == pytest.approx(18.5)        # linear extrapolation
    assert cal.current(cal.force(500, 20.0), 20.0) == pytest.approx(500)
    ratio = mechanical_advantage(5.0) / mechanical_advantage(20.0)
    assert cal.force(400, 5.0) == pytest.approx(8.0 * ratio)
    path = tmp_path / "cal.json"
    cal.save(path)
    assert json.loads(path.read_text())["finger_travel"] == 20.0
    assert Calibration.load(path).points == cal.points


def test_calibration_rejects_non_monotonic():
    with pytest.raises(ValueError):
        Calibration(points=[(200, 5.0), (400, 4.0)], finger_travel=20.0)
    with pytest.raises(ValueError):
        Calibration(points=[(200, 5.0)], finger_travel=20.0)


def test_estimator_prefers_calibration():
    cal = Calibration(points=[(200, 4.0), (400, 8.0)], finger_travel=20.0)
    assert ForceEstimator(calibration=cal).calibrated
    assert ForceEstimator(calibration=cal).force_per_finger(300, 20.0) == pytest.approx(6.0)
    assert not ForceEstimator().calibrated
