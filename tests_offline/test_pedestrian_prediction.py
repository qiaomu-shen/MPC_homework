"""Offline tests for the ROS-independent pedestrian trajectory predictor."""

import sys

import numpy as np
import pytest

from decision_making_package.decision_making_package.pedestrian_prediction import (
    DEFAULT_DT,
    DEFAULT_PREDICTION_STEPS,
    INTENTION_MAX,
    INTENTION_MIN,
    PedestrianPredictionConfig,
    PedestrianPredictionModel,
    PedestrianState,
    PedestrianTrajectory,
)


# --------------------------------------------------------------------------
# Kinematics and trajectory properties
# --------------------------------------------------------------------------


def test_stationary_pedestrian_remains_at_initial_position():
    model = PedestrianPredictionModel()
    initial = PedestrianState(
        position=(0.0, -7.0),
        velocity=(0.0, 0.0),
        intention=0.5,
        pedestrian_id="0",
    )

    trajectory = model.predict(initial)

    assert len(trajectory) == DEFAULT_PREDICTION_STEPS + 1
    assert trajectory.states[0] == initial
    for state in trajectory.states:
        assert state.position == (0.0, -7.0)
        assert state.velocity == (0.0, 0.0)


@pytest.mark.parametrize("vx", [1.4, -1.2], ids=["positive-x", "negative-x"])
def test_pure_x_constant_velocity_motion(vx):
    model = PedestrianPredictionModel()
    initial = PedestrianState(position=(2.0, -3.5), velocity=(vx, 0.0))

    trajectory = model.predict(initial)
    dt = model.config.dt

    for k, state in enumerate(trajectory.states):
        assert state.position == pytest.approx((2.0 + vx * k * dt, -3.5))
        assert state.velocity == pytest.approx((vx, 0.0))


@pytest.mark.parametrize(
    "vy", [1.51, -1.0], ids=["positive-y-crossing", "negative-y"]
)
def test_pure_y_constant_velocity_motion(vy):
    model = PedestrianPredictionModel()
    initial = PedestrianState(position=(0.0, -7.0), velocity=(0.0, vy))

    trajectory = model.predict(initial)
    dt = model.config.dt

    for k, state in enumerate(trajectory.states):
        assert state.position == pytest.approx((0.0, -7.0 + vy * k * dt))
        assert state.velocity == pytest.approx((0.0, vy))


@pytest.mark.parametrize(
    "velocity",
    [(1.2, 1.5), (-1.2, 1.5), (1.2, -1.5), (-1.2, -1.5)],
    ids=["q1-pos-pos", "q2-neg-pos", "q4-pos-neg", "q3-neg-neg"],
)
def test_combined_xy_motion_across_all_quadrants(velocity):
    model = PedestrianPredictionModel()
    initial = PedestrianState(position=(-1.0, -7.0), velocity=velocity)

    trajectory = model.predict(initial)
    dt = model.config.dt
    vx, vy = velocity

    for k, state in enumerate(trajectory.states):
        assert state.position == pytest.approx((-1.0 + vx * k * dt, -7.0 + vy * k * dt))
        assert state.velocity == pytest.approx((vx, vy))


def test_first_predicted_point_matches_analytic_step():
    model = PedestrianPredictionModel()
    initial = PedestrianState(position=(1.25, -7.0), velocity=(-0.4, 1.51))

    trajectory = model.predict(initial)

    expected_first_pos = (1.25 + (-0.4) * 0.2, -7.0 + 1.51 * 0.2)
    assert trajectory.timestamps[0] == 0.0
    assert trajectory.timestamps[1] == pytest.approx(0.2)
    assert trajectory.states[1].position == pytest.approx(expected_first_pos)
    assert trajectory.states[1].velocity == pytest.approx((-0.4, 1.51))
    assert trajectory.states[1] == model.step(initial)


def test_default_horizon_contains_n_plus_one_states_and_initial_state():
    model = PedestrianPredictionModel()
    initial = PedestrianState(
        position=(0.0, -7.0),
        velocity=(0.0, 1.51),
        intention=0.7,
        pedestrian_id="ped_0",
    )

    trajectory = model.predict(initial)

    assert isinstance(trajectory, PedestrianTrajectory)
    assert model.config.dt == DEFAULT_DT == 0.2
    assert model.config.prediction_steps == DEFAULT_PREDICTION_STEPS == 25
    assert model.config.horizon_seconds == pytest.approx(5.0)
    assert len(trajectory) == 26
    assert len(trajectory.states) == 26
    assert len(trajectory.positions) == 26
    assert len(trajectory.velocities) == 26
    assert len(trajectory.timestamps) == 26
    assert trajectory.horizon_steps == 25
    assert trajectory.horizon_seconds == pytest.approx(5.0)
    assert trajectory.states[0] == initial
    assert trajectory.timestamps[0] == 0.0
    assert trajectory.timestamps[-1] == pytest.approx(5.0)
    assert trajectory.positions[-1] == pytest.approx((0.0, -7.0 + 1.51 * 5.0))


@pytest.mark.parametrize(
    ("dt", "steps"),
    [(0.5, 4), (0.1, 10), (0.25, 1)],
    ids=["coarse-4-steps", "fine-10-steps", "single-step"],
)
def test_custom_dt_and_horizon_steps(dt, steps):
    config = PedestrianPredictionConfig(dt=dt, prediction_steps=steps)
    model = PedestrianPredictionModel(config)
    initial = PedestrianState(position=(3.0, -2.0), velocity=(-0.5, 1.2))

    trajectory = model.predict(initial)

    assert len(trajectory) == steps + 1
    assert trajectory.dt == dt
    assert trajectory.horizon_steps == steps
    assert trajectory.horizon_seconds == pytest.approx(dt * steps)
    assert trajectory.timestamps[-1] == pytest.approx(dt * steps)
    assert trajectory.positions[-1] == pytest.approx(
        (3.0 - 0.5 * dt * steps, -2.0 + 1.2 * dt * steps)
    )


def test_accepts_1d_numpy_array_inputs_and_exposes_component_properties():
    state = PedestrianState(
        position=np.array([1.5, -7.0]),
        velocity=np.array([-0.2, 1.51]),
        intention=np.float64(0.7),
    )

    assert state.position == (1.5, -7.0)
    assert state.velocity == (-0.2, 1.51)
    assert state.x == 1.5
    assert state.y == -7.0
    assert state.vx == -0.2
    assert state.vy == 1.51
    assert state.intention == pytest.approx(0.7)


# --------------------------------------------------------------------------
# Intention preservation and neutrality (uncalibrated simulation signal)
# --------------------------------------------------------------------------


@pytest.mark.parametrize("intention", [INTENTION_MIN, 0.05, 0.5, 0.67, 0.9, INTENTION_MAX])
def test_intention_and_id_are_preserved_verbatim_without_reinterpretation(intention):
    model = PedestrianPredictionModel()
    initial = PedestrianState(
        position=(0.0, -7.0),
        velocity=(0.0, 1.51),
        intention=intention,
        pedestrian_id="ped_1",
    )

    trajectory = model.predict(initial)

    assert trajectory.intention == intention
    assert trajectory.pedestrian_id == "ped_1"
    assert all(state.intention == intention for state in trajectory.states)
    assert all(state.pedestrian_id == "ped_1" for state in trajectory.states)


def test_different_intention_values_do_not_alter_kinematic_prediction():
    """Source code does not define a calibrated intention-to-motion mapping.

    Verify that kinematic trajectories remain neutral with respect to the raw
    ``intention`` value (e.g., official scenarios include crossing with low
    intention 0.05 and stopping with intention 1.0).
    """
    model = PedestrianPredictionModel()
    intentions = (0.0, 0.05, 0.1, 0.5, 0.67, 0.9, 1.0)
    trajectories = [
        model.predict(
            PedestrianState(
                position=(0.5, -7.0),
                velocity=(-0.3, 1.51),
                intention=value,
            )
        )
        for value in intentions
    ]

    reference = trajectories[0]
    for trajectory, expected_intention in zip(trajectories, intentions):
        assert trajectory.intention == expected_intention
        assert trajectory.positions == reference.positions
        assert trajectory.velocities == reference.velocities
        assert trajectory.timestamps == reference.timestamps


def test_module_is_ros_independent():
    assert "rclpy" not in sys.modules


# --------------------------------------------------------------------------
# Input validation
# --------------------------------------------------------------------------


@pytest.mark.parametrize("bad_value", [float("nan"), float("inf"), float("-inf")])
def test_rejects_nonfinite_position_and_velocity(bad_value):
    with pytest.raises(ValueError, match="finite"):
        PedestrianState(position=(bad_value, 0.0), velocity=(0.0, 1.0))
    with pytest.raises(ValueError, match="finite"):
        PedestrianState(position=(0.0, bad_value), velocity=(0.0, 1.0))
    with pytest.raises(ValueError, match="finite"):
        PedestrianState(position=(0.0, -7.0), velocity=(bad_value, 0.0))
    with pytest.raises(ValueError, match="finite"):
        PedestrianState(position=(0.0, -7.0), velocity=(0.0, bad_value))


@pytest.mark.parametrize("bad_intention", [float("nan"), float("inf"), float("-inf")])
def test_rejects_nonfinite_intention(bad_intention):
    with pytest.raises(ValueError, match="finite"):
        PedestrianState(
            position=(0.0, -7.0),
            velocity=(0.0, 1.5),
            intention=bad_intention,
        )


@pytest.mark.parametrize("bad_intention", [-0.001, -1.0, 1.001, 2.0])
def test_rejects_out_of_range_intention(bad_intention):
    with pytest.raises(ValueError, match="within"):
        PedestrianState(
            position=(0.0, -7.0),
            velocity=(0.0, 1.5),
            intention=bad_intention,
        )


@pytest.mark.parametrize("bad_intention", [True, False, "0.5", None])
def test_rejects_non_numeric_intention(bad_intention):
    with pytest.raises(ValueError, match="real number"):
        PedestrianState(
            position=(0.0, -7.0),
            velocity=(0.0, 1.5),
            intention=bad_intention,  # type: ignore[arg-type]
        )


@pytest.mark.parametrize(
    "bad_dt",
    [0.0, -0.2, -1.0, float("nan"), float("inf"), float("-inf"), True, "0.2"],
)
def test_rejects_invalid_dt(bad_dt):
    with pytest.raises(ValueError):
        PedestrianPredictionConfig(dt=bad_dt)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "bad_steps",
    [0, -1, -25, 2.5, 25.0, True, False, "25", None],
)
def test_rejects_invalid_prediction_steps(bad_steps):
    with pytest.raises(ValueError, match="positive integer"):
        PedestrianPredictionConfig(prediction_steps=bad_steps)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "bad_vector",
    [
        (),
        (1.0,),
        (1.0, 2.0, 3.0),
        1.0,
        None,
        "12",
        b"12",
        {0.0, 1.0},
        {"x": 0.0, "y": 1.0},
        [[1.0, 2.0], [3.0, 4.0]],
        np.zeros((2, 2)),
        np.zeros((2, 1)),
        np.zeros((1, 2)),
        np.array(1.0),
        (True, 0.0),
    ],
    ids=[
        "empty",
        "1d-len1",
        "3d-len3",
        "scalar",
        "none",
        "str-len2",
        "bytes-len2",
        "set-len2",
        "dict-len2",
        "nested-list-2x2",
        "ndarray-2x2",
        "ndarray-2x1",
        "ndarray-1x2",
        "ndarray-0d",
        "bool-component",
    ],
)
def test_rejects_invalid_position_and_velocity_dimensions(bad_vector):
    with pytest.raises(ValueError):
        PedestrianState(position=bad_vector, velocity=(0.0, 1.0))  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        PedestrianState(position=(0.0, -7.0), velocity=bad_vector)  # type: ignore[arg-type]


def test_rejects_invalid_pedestrian_id_and_model_inputs():
    with pytest.raises(ValueError, match="string"):
        PedestrianState(
            position=(0.0, -7.0),
            velocity=(0.0, 1.0),
            pedestrian_id=123,  # type: ignore[arg-type]
        )

    with pytest.raises(ValueError, match="PedestrianPredictionConfig"):
        PedestrianPredictionModel(config="invalid")  # type: ignore[arg-type]

    model = PedestrianPredictionModel()
    with pytest.raises(ValueError, match="PedestrianState"):
        model.step((0.0, -7.0))  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="PedestrianState"):
        model.predict((0.0, -7.0, 0.0, 1.0))  # type: ignore[arg-type]


def test_trajectory_validates_state_and_timestamp_consistency():
    state = PedestrianState(position=(0.0, -7.0), velocity=(0.0, 1.5))

    with pytest.raises(ValueError, match="at least one future state"):
        PedestrianTrajectory(
            pedestrian_id="0",
            intention=0.5,
            dt=0.2,
            timestamps=(0.0,),
            states=(state,),
        )

    with pytest.raises(ValueError, match="same length"):
        PedestrianTrajectory(
            pedestrian_id="0",
            intention=0.5,
            dt=0.2,
            timestamps=(0.0,),
            states=(state, state),
        )

