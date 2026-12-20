"""Offline tests for the CasADi-based speed MPC controller.

The suite covers the QP formulation (constraints, dynamic target speed and
previous-acceleration handling) plus closed-loop verification: six groups of
at-least-eight-second rolling-horizon runs and a 100-run random braking suite.
"""

import math

import numpy as np
import pytest

from decision_making_package.decision_making_package.mpc_controller import (
    PredictionConfig,
    VehiclePredictionModel,
)
from decision_making_package.decision_making_package.speed_mpc import (
    SpeedMPC,
    SpeedMPCSolution,
    SpeedMPCWeights,
)

ACCEL_TOL = 1e-3
SPEED_TOL = 1e-3
PREDICTED_SPEED_TOL = 1e-6


def run_closed_loop(
    mpc,
    initial_velocity,
    target,
    seconds=10.0,
    previous_acceleration=0.0,
):
    """Run the rolling-horizon controller.

    ``target`` is a scalar or a callable ``target(step_index) -> float``
    returning the reference speed at each control step. Returns the lists of
    simulated velocities and applied accelerations (no velocity clamping is
    applied, so the tests genuinely verify the non-negative-speed constraint).
    """
    dt = mpc.control_period
    steps = int(math.ceil(seconds / dt))
    velocity = float(initial_velocity)
    prev_acc = float(previous_acceleration)
    velocities = [velocity]
    accelerations = []
    for step in range(steps):
        reference = target(step) if callable(target) else float(target)
        solution = mpc.solve(velocity, reference, prev_acc)
        assert solution.success
        acceleration = solution.accelerations[0]
        accelerations.append(acceleration)
        velocity = velocity + dt * acceleration
        velocities.append(velocity)
        prev_acc = acceleration
    return velocities, accelerations


def assert_constraints_respected(mpc, velocities, accelerations):
    model = mpc.model
    a_min = model.config.min_acceleration
    a_max = model.config.max_acceleration
    assert all(a_min - ACCEL_TOL <= a <= a_max + ACCEL_TOL for a in accelerations)
    assert all(v >= -SPEED_TOL for v in velocities)


# --------------------------------------------------------------------------
# Formulation and unit tests
# --------------------------------------------------------------------------


def test_default_weights_match_specification():
    weights = SpeedMPCWeights()

    assert weights.speed == 1.0
    assert weights.acceleration == 0.1
    assert weights.jerk == 0.5


@pytest.mark.parametrize("field", ["speed", "acceleration", "jerk"])
def test_weights_reject_invalid_values(field):
    with pytest.raises(ValueError, match="must be finite and nonnegative"):
        SpeedMPCWeights(**{field: -0.5})


def test_preferred_solver_is_daqp():
    mpc = SpeedMPC()

    assert mpc.solver_name == "daqp"


def test_solution_shape_and_velocity_consistency():
    mpc = SpeedMPC()
    solution = mpc.solve(5.0, 8.0)

    assert isinstance(solution, SpeedMPCSolution)
    assert len(solution.accelerations) == mpc.horizon
    assert len(solution.velocities) == mpc.horizon + 1
    assert solution.velocities[0] == 5.0

    dt = mpc.control_period
    for k, acceleration in enumerate(solution.accelerations):
        assert solution.velocities[k + 1] == pytest.approx(
            solution.velocities[k] + dt * acceleration
        )


def test_acceleration_within_bounds_while_tracking():
    mpc = SpeedMPC()
    solution = mpc.solve(0.0, 8.0)

    model = mpc.model
    assert all(
        model.config.min_acceleration - ACCEL_TOL <= a
        <= model.config.max_acceleration + ACCEL_TOL
        for a in solution.accelerations
    )


def test_predicted_speed_nonnegative_when_braking_hard():
    mpc = SpeedMPC()
    solution = mpc.solve(8.0, 0.0)

    assert all(v >= -PREDICTED_SPEED_TOL for v in solution.velocities)


def test_reuses_vehicle_prediction_model_config():
    config = PredictionConfig(
        control_period=0.5,
        prediction_steps=4,
        min_acceleration=-3.0,
        max_acceleration=1.0,
    )
    model = VehiclePredictionModel(config)
    mpc = SpeedMPC(model)

    assert mpc.control_period == 0.5
    assert mpc.horizon == 4

    solution = mpc.solve(2.0, 5.0)
    assert len(solution.accelerations) == 4
    assert len(solution.velocities) == 5
    assert all(-3.0 - ACCEL_TOL <= a <= 1.0 + ACCEL_TOL for a in solution.accelerations)


def test_dynamic_target_speed_sequence_is_accepted():
    mpc = SpeedMPC()
    target = [8.0] * 10 + [2.0] * (mpc.horizon - 10)

    solution = mpc.solve(6.0, target)

    assert solution.success
    assert all(v >= -PREDICTED_SPEED_TOL for v in solution.velocities)


def test_target_speed_length_is_validated():
    mpc = SpeedMPC()

    with pytest.raises(ValueError, match="scalar or a sequence of length"):
        mpc.solve(5.0, [8.0] * (mpc.horizon - 1))


def test_previous_acceleration_influences_first_command():
    mpc = SpeedMPC()

    low = mpc.solve(6.0, 8.0, previous_acceleration=-6.0)
    high = mpc.solve(6.0, 8.0, previous_acceleration=1.5)

    # With identical state/target the only difference is the jerk anchor, so
    # the first command must respond to it.
    assert high.accelerations[0] > low.accelerations[0]


# --------------------------------------------------------------------------
# Single-step (prediction_steps=1) handling
# --------------------------------------------------------------------------


def _analytic_single_step(mpc, v0, vref, aprev):
    """Closed-form optimum for the one-step problem (unconstrained interior)."""
    model = mpc.model
    weights = mpc.weights
    dt = model.config.control_period

    optimal = (weights.jerk * aprev + weights.speed * dt * (vref - v0)) / (
        weights.acceleration + weights.jerk + weights.speed * dt**2
    )
    optimal = max(
        model.config.min_acceleration,
        min(optimal, model.config.max_acceleration),
    )
    optimal = max(optimal, -v0 / dt)  # predicted speed >= 0
    return optimal


@pytest.mark.parametrize(
    ("v0", "vref", "aprev"),
    [(0.0, 0.2, 0.0), (0.0, 0.2, 0.5), (2.0, 3.0, 0.2)],
)
def test_single_step_matches_analytic_solution(v0, vref, aprev):
    model = VehiclePredictionModel(PredictionConfig(prediction_steps=1))
    mpc = SpeedMPC(model)

    solution = mpc.solve(v0, vref, aprev)

    assert solution.success
    assert len(solution.accelerations) == 1
    assert len(solution.velocities) == 2
    assert solution.accelerations[0] == pytest.approx(
        _analytic_single_step(mpc, v0, vref, aprev)
    )
    assert solution.velocities[1] == pytest.approx(
        v0 + model.config.control_period * solution.accelerations[0]
    )


# --------------------------------------------------------------------------
# Input validation
# --------------------------------------------------------------------------


def test_rejects_negative_target_speed():
    mpc = SpeedMPC()

    with pytest.raises(ValueError, match="nonnegative"):
        mpc.solve(5.0, -1.0)


def test_rejects_negative_dynamic_target_entry():
    mpc = SpeedMPC()
    target = [8.0] * (mpc.horizon - 1) + [-0.1]

    with pytest.raises(ValueError, match="nonnegative"):
        mpc.solve(5.0, target)


def test_rejects_negative_current_velocity():
    mpc = SpeedMPC()

    with pytest.raises(ValueError, match="nonnegative"):
        mpc.solve(-1.0, 8.0)


def test_clamps_tiny_negative_current_velocity_to_zero():
    mpc = SpeedMPC()

    solution = mpc.solve(-1e-9, 0.0)

    assert solution.success
    assert solution.velocities[0] == 0.0
    assert solution.accelerations == pytest.approx(
        mpc.solve(0.0, 0.0).accelerations
    )


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
def test_rejects_nonfinite_current_velocity(value):
    mpc = SpeedMPC()

    with pytest.raises(ValueError, match="finite"):
        mpc.solve(value, 8.0)


@pytest.mark.parametrize("value", [float("nan"), float("inf")])
def test_rejects_nonfinite_target_speed(value):
    mpc = SpeedMPC()

    with pytest.raises(ValueError, match="finite"):
        mpc.solve(5.0, value)


# --------------------------------------------------------------------------
# Solver-failure safety
# --------------------------------------------------------------------------


class _FailingOpti:
    def set_value(self, *args, **kwargs):
        return None

    def solve(self):
        return _FailingSolution()


class _FailingSolution:
    def stats(self):
        return {"success": False}

    def value(self, expression):
        return [0.0]


def test_solver_failure_raises_instead_of_returning_invalid_control():
    mpc = SpeedMPC()
    mpc._opti = _FailingOpti()

    with pytest.raises(RuntimeError, match="did not converge"):
        mpc.solve(5.0, 8.0)


# --------------------------------------------------------------------------
# Six rolling-horizon closed-loop groups (at least eight seconds each)
# --------------------------------------------------------------------------


def test_closed_loop_accelerate_to_reference_speed():
    model = VehiclePredictionModel()
    mpc = SpeedMPC(model)
    velocities, accelerations = run_closed_loop(
        mpc, 0.0, model.config.reference_speed, seconds=10.0
    )

    assert_constraints_respected(mpc, velocities, accelerations)
    assert abs(velocities[-1] - model.config.reference_speed) < 0.15
    assert max(velocities) <= model.config.reference_speed + 0.5


def test_closed_loop_brake_to_stop():
    mpc = SpeedMPC()
    velocities, accelerations = run_closed_loop(mpc, 8.0, 0.0, seconds=10.0)

    assert_constraints_respected(mpc, velocities, accelerations)
    assert velocities[-1] < 0.05
    assert min(accelerations) < -1.0


def test_closed_loop_step_up_target():
    mpc = SpeedMPC()
    velocities, accelerations = run_closed_loop(mpc, 3.0, 8.0, seconds=10.0)

    assert_constraints_respected(mpc, velocities, accelerations)
    assert abs(velocities[-1] - 8.0) < 0.15


def test_closed_loop_ramp_down_dynamic_target():
    mpc = SpeedMPC()
    dt = mpc.control_period

    def target(step):
        return 8.0 - 6.0 * min(1.0, step * dt / 8.0)

    velocities, accelerations = run_closed_loop(mpc, 8.0, target, seconds=10.0)

    assert_constraints_respected(mpc, velocities, accelerations)
    assert abs(velocities[-1] - 2.0) < 0.25


def test_closed_loop_sinusoidal_dynamic_target():
    mpc = SpeedMPC()
    dt = mpc.control_period

    def target(step):
        return 5.0 + 2.0 * math.sin(2.0 * math.pi * step * dt / 12.0)

    velocities, accelerations = run_closed_loop(mpc, 5.0, target, seconds=10.0)
    final_step = int(math.ceil(10.0 / dt)) - 1

    assert_constraints_respected(mpc, velocities, accelerations)
    assert max(velocities) <= 8.0
    assert abs(velocities[-1] - target(final_step)) < 0.5


def test_closed_loop_low_speed_hold():
    mpc = SpeedMPC()
    velocities, accelerations = run_closed_loop(mpc, 0.0, 1.0, seconds=10.0)

    assert_constraints_respected(mpc, velocities, accelerations)
    assert abs(velocities[-1] - 1.0) < 0.1


@pytest.mark.parametrize("initial_velocity", [4.0, 7.0, 8.0, 10.0])
def test_closed_loop_converges_to_reference_speed(initial_velocity):
    mpc = SpeedMPC()
    velocities, accelerations = run_closed_loop(
        mpc, initial_velocity, 8.0, seconds=10.0
    )

    assert_constraints_respected(mpc, velocities, accelerations)
    assert abs(velocities[-1] - 8.0) < 0.15


# --------------------------------------------------------------------------
# Random braking suite
# --------------------------------------------------------------------------


def test_random_braking_suite():
    rng = np.random.default_rng(1234)
    mpc = SpeedMPC()
    model = mpc.model

    for _ in range(100):
        initial_velocity = float(rng.uniform(0.5, 15.0))
        previous_acceleration = float(
            rng.uniform(model.config.min_acceleration, model.config.max_acceleration)
        )

        velocities, accelerations = run_closed_loop(
            mpc,
            initial_velocity,
            0.0,
            seconds=8.0,
            previous_acceleration=previous_acceleration,
        )

        assert_constraints_respected(mpc, velocities, accelerations)
        assert velocities[-1] < 0.05
