import pytest

from decision_making_package.decision_making_package.mpc_controller import (
    PredictionConfig,
    VehiclePredictionModel,
    VehicleState,
)


@pytest.mark.parametrize(
    ("acceleration", "expected"),
    [
        (0.0, (-33.4, 8.0)),
        (1.5, (-33.37, 8.3)),
        (-6.0, (-33.52, 6.8)),
    ],
    ids=["constant-speed", "acceleration", "braking"],
)
def test_step(acceleration, expected):
    model = VehiclePredictionModel()
    assert model.step(VehicleState(-35.0, 8.0), acceleration) == pytest.approx(
        expected
    )


def test_stop_and_hold_position():
    model = VehiclePredictionModel()

    stopped = model.step(VehicleState(-2.0, 1.0), -5.0)

    assert stopped == pytest.approx((-1.9, 0.0))
    assert model.step(stopped, 0.0) == stopped


def test_linear_prediction_keeps_negative_velocity_after_braking_through_zero():
    model = VehiclePredictionModel()

    state = model.step(VehicleState(-2.0, 0.5), -5.0)

    assert state == pytest.approx((-2.0, -0.5))
    assert model.step(state, 0.0) == pytest.approx((-2.1, -0.5))


def test_default_horizon_at_reference_speed():
    model = VehiclePredictionModel()

    initial = VehicleState(-35.0, model.config.reference_speed)
    trajectory = model.predict(initial, [0.0] * 25)

    assert len(trajectory) == 26
    assert trajectory[-1] == pytest.approx((5.0, 8.0))


def test_predict_uses_each_command_at_the_configured_period():
    config = PredictionConfig(control_period=0.5, prediction_steps=3)
    model = VehiclePredictionModel(config)
    initial = VehicleState(-5.0, 2.0)

    trajectory = model.predict(initial, iter([1.0, 0.0, -1.0]))

    assert trajectory[0] == initial
    assert trajectory[1] == pytest.approx((-3.875, 2.5))
    assert trajectory[2] == pytest.approx((-2.625, 2.5))
    assert trajectory[3] == pytest.approx((-1.5, 2.0))


@pytest.mark.parametrize("commands", [[], [0.0, 0.0]])
def test_predict_requires_one_input_per_step(commands):
    model = VehiclePredictionModel(PredictionConfig(prediction_steps=1))

    with pytest.raises(ValueError, match="one acceleration per prediction step"):
        model.predict(VehicleState(0.0, 0.0), commands)


def test_acceleration_limits_are_configurable_and_applied_explicitly():
    model = VehiclePredictionModel(
        PredictionConfig(min_acceleration=-3.0, max_acceleration=1.0)
    )

    assert model.clip_acceleration(-4.0) == -3.0
    assert model.clip_acceleration(2.0) == 1.0
    assert model.clip_acceleration(0.5) == 0.5
    assert model.step(VehicleState(0.0, 0.0), 2.0) == pytest.approx((0.04, 0.4))
