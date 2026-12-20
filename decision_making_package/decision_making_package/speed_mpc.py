"""Model-predictive longitudinal speed controller solved with CasADi.

The controller reuses :class:`VehiclePredictionModel` for the vehicle
dynamics and tuning values. It formulates a convex quadratic program (QP)
over a receding horizon of piecewise-constant accelerations and solves it
with a conic QP solver, preferring DAQP.
"""

from dataclasses import dataclass
from math import isfinite
from typing import Optional, Sequence, Tuple, Union

import casadi as ca
import numpy as np

from decision_making_package.decision_making_package.mpc_controller import (
    VehiclePredictionModel,
    VehicleState,
)

# Solvers are tried in this order; the first one that can solve the warm-up
# problem is kept. DAQP is preferred as required.
_SOLVER_PREFERENCE = (
    "daqp",
    "osqp",
    "proxqp",
    "qpoases",
    "highs",
    "piqp",
    "qrqp",
)

# Velocities within this distance of zero (including tiny negative values
# caused by floating-point error) are treated as exactly zero.
_ZERO_VELOCITY_TOL = 1e-6


@dataclass(frozen=True)
class SpeedMPCWeights:
    """Quadratic cost weights for the speed controller.

    Over the prediction horizon the objective penalises the squared speed
    tracking error, the squared acceleration and the squared acceleration
    change (jerk).
    """

    speed: float = 1.0
    acceleration: float = 0.1
    jerk: float = 0.5

    def __post_init__(self) -> None:
        for name in ("speed", "acceleration", "jerk"):
            value = getattr(self, name)
            if not isfinite(value) or value < 0:
                raise ValueError(f"{name} weight must be finite and nonnegative")


@dataclass(frozen=True)
class SpeedMPCSolution:
    """Result of one :meth:`SpeedMPC.solve` call."""

    accelerations: Tuple[float, ...]
    velocities: Tuple[float, ...]
    cost: float
    solver: str
    success: bool = True


class SpeedMPC:
    """Receding-horizon speed controller reusing :class:`VehiclePredictionModel`.

    The predicted dynamics are the longitudinal velocity update
    ``v_{k+1} = v_k + dt * a_k`` used by :class:`VehiclePredictionModel.step`,
    with the control period, horizon length and acceleration bounds taken from
    the model configuration.
    """

    def __init__(
        self,
        model: Optional[VehiclePredictionModel] = None,
        weights: Optional[SpeedMPCWeights] = None,
        solver_preference: Optional[Sequence[str]] = None,
    ) -> None:
        self.model = model if model is not None else VehiclePredictionModel()
        self.weights = weights if weights is not None else SpeedMPCWeights()

        self.horizon: int = self.model.config.prediction_steps
        self.control_period: float = self.model.config.control_period

        self._opti: Optional[ca.Opti] = None
        self._a: Optional[ca.MX] = None
        self._p_v0: Optional[ca.MX] = None
        self._p_vref: Optional[ca.MX] = None
        self._p_aprev: Optional[ca.MX] = None
        self.solver_name: Optional[str] = None

        preference = tuple(solver_preference) if solver_preference else _SOLVER_PREFERENCE
        self._build(preference)

    # -- construction ---------------------------------------------------

    def _build(self, preference: Sequence[str]) -> None:
        """Build the symbolic QP and bind the first solver that can solve it."""
        config = self.model.config
        horizon = self.horizon
        dt = self.control_period
        weights = self.weights

        last_error: Optional[Exception] = None
        for solver in preference:
            try:
                opti = ca.Opti("conic")

                a = opti.variable(horizon)
                p_v0 = opti.parameter()
                p_vref = opti.parameter(horizon)
                p_aprev = opti.parameter()

                # Predicted velocity, mirroring VehiclePredictionModel.step.
                velocities = [p_v0]
                for k in range(horizon):
                    velocities.append(velocities[-1] + dt * a[k])

                for k in range(horizon):
                    opti.subject_to(config.min_acceleration <= a[k])
                    opti.subject_to(a[k] <= config.max_acceleration)
                    opti.subject_to(velocities[k + 1] >= 0.0)

                objective = weights.acceleration * ca.sumsqr(a)
                objective += weights.jerk * (a[0] - p_aprev) ** 2
                for k in range(1, horizon):
                    objective += weights.jerk * (a[k] - a[k - 1]) ** 2
                for k in range(horizon):
                    objective += weights.speed * (velocities[k + 1] - p_vref[k]) ** 2
                opti.minimize(objective)

                opti.solver(solver, {"error_on_fail": False})

                # Warm-up solve on the trivial (feasible) all-zero problem.
                opti.set_value(p_v0, 0.0)
                opti.set_value(p_aprev, 0.0)
                opti.set_value(p_vref, [0.0] * horizon)
                solution = opti.solve()
                if not bool(solution.stats().get("success", False)):
                    raise RuntimeError(f"{solver} failed on the warm-up problem")

                self._opti = opti
                self._a = a
                self._p_v0 = p_v0
                self._p_vref = p_vref
                self._p_aprev = p_aprev
                self.solver_name = solver
                return
            except Exception as exc:  # noqa: BLE001 - try the next solver
                last_error = exc

        raise RuntimeError(
            "no conic QP solver from "
            f"{list(preference)} could solve the speed-MPC problem "
            f"(last error: {last_error})"
        )

    # -- solving --------------------------------------------------------

    def solve(
        self,
        current_velocity: float,
        target_speed: Union[float, Sequence[float]],
        previous_acceleration: float = 0.0,
    ) -> SpeedMPCSolution:
        """Return the optimal command sequence for one planning step.

        ``target_speed`` is either a scalar kept constant over the horizon or
        a length-``horizon`` sequence of reference speeds (a dynamic target).

        ``previous_acceleration`` is the acceleration actually applied in the
        previous control step; it anchors the jerk penalty of the first
        command.
        """
        horizon = self.horizon
        target = self._coerce_target(target_speed)

        current_velocity = self._sanitize_current_velocity(current_velocity)
        if not isfinite(float(previous_acceleration)):
            raise ValueError("previous_acceleration must be finite")

        self._opti.set_value(self._p_v0, current_velocity)
        self._opti.set_value(self._p_aprev, float(previous_acceleration))
        self._opti.set_value(self._p_vref, target)

        solution = self._opti.solve()
        success = bool(solution.stats().get("success", False))
        if not success:
            raise RuntimeError("speed MPC solver did not converge")

        # ``solution.value`` can return a bare scalar for a one-element
        # decision vector; flatten it so iteration works for every horizon.
        accelerations = tuple(
            float(x) for x in np.asarray(solution.value(self._a)).ravel()
        )
        if not all(isfinite(a) for a in accelerations):
            raise RuntimeError("speed MPC solver returned non-finite accelerations")

        velocities = self._roll_forward(current_velocity, accelerations)
        cost = self._evaluate_cost(
            current_velocity, target, float(previous_acceleration),
            accelerations, velocities,
        )

        return SpeedMPCSolution(
            accelerations=accelerations,
            velocities=velocities,
            cost=cost,
            solver=self.solver_name,
            success=success,
        )

    def _sanitize_current_velocity(self, current_velocity: float) -> float:
        """Validate the measured speed and clamp float error near zero.

        A clearly negative speed is rejected; a value within floating-point
        noise of zero is treated as exactly zero.
        """
        value = float(current_velocity)
        if not isfinite(value):
            raise ValueError("current_velocity must be finite")
        if value < -_ZERO_VELOCITY_TOL:
            raise ValueError("current_velocity must be nonnegative")
        return 0.0 if value < 0.0 else value

    def _coerce_target(self, target_speed: Union[float, Sequence[float]]) -> Tuple[float, ...]:
        horizon = self.horizon
        if isinstance(target_speed, (int, float)):
            value = float(target_speed)
            if not isfinite(value):
                raise ValueError("target_speed must be finite")
            if value < 0.0:
                raise ValueError("target_speed must be nonnegative")
            return tuple([value] * horizon)

        values = tuple(float(x) for x in target_speed)
        if len(values) != horizon:
            raise ValueError(
                f"target_speed must be a scalar or a sequence of length {horizon}"
            )
        for value in values:
            if not isfinite(value):
                raise ValueError("target_speed entries must be finite")
            if value < 0.0:
                raise ValueError("target_speed entries must be nonnegative")
        return values

    def _roll_forward(
        self, initial_velocity: float, accelerations: Sequence[float]
    ) -> Tuple[float, ...]:
        velocities = [initial_velocity]
        velocity = initial_velocity
        for acceleration in accelerations:
            velocity = self.model.step(
                VehicleState(0.0, velocity), acceleration
            ).velocity
            velocities.append(velocity)
        return tuple(velocities)

    def _evaluate_cost(
        self,
        initial_velocity: float,
        target: Sequence[float],
        previous_acceleration: float,
        accelerations: Sequence[float],
        velocities: Sequence[float],
    ) -> float:
        weights = self.weights
        horizon = self.horizon

        cost = weights.acceleration * sum(a * a for a in accelerations)
        cost += weights.jerk * (accelerations[0] - previous_acceleration) ** 2
        for k in range(1, horizon):
            cost += weights.jerk * (accelerations[k] - accelerations[k - 1]) ** 2
        for k in range(horizon):
            error = velocities[k + 1] - target[k]
            cost += weights.speed * error * error
        return cost
