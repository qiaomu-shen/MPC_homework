"""ROS-independent prediction of longitudinal vehicle motion."""

from collections.abc import Iterable
from dataclasses import dataclass
from math import isfinite
from typing import NamedTuple


class VehicleState(NamedTuple):
    """Longitudinal position relative to the crossing (m) and velocity (m/s)."""

    position: float
    velocity: float


@dataclass(frozen=True)
class PredictionConfig:
    """Prediction timing and controller settings in SI units."""

    control_period: float = 0.2
    prediction_steps: int = 25
    reference_speed: float = 8.0
    min_acceleration: float = -6.0
    max_acceleration: float = 1.5

    def __post_init__(self) -> None:
        if not isfinite(self.control_period) or self.control_period <= 0:
            raise ValueError("control_period must be finite and positive")
        if type(self.prediction_steps) is not int or self.prediction_steps <= 0:
            raise ValueError("prediction_steps must be a positive integer")
        if not isfinite(self.reference_speed) or self.reference_speed < 0:
            raise ValueError("reference_speed must be finite and nonnegative")
        if not (
            isfinite(self.min_acceleration)
            and isfinite(self.max_acceleration)
            and self.min_acceleration <= self.max_acceleration
        ):
            raise ValueError("acceleration bounds must be finite and ordered")


@dataclass(frozen=True)
class VehiclePredictionModel:
    """Two-state linear prediction with piecewise constant acceleration.

    Positive velocity points along the road toward increasing x. Lateral
    motion is omitted. Reference speed and acceleration bounds are controller
    settings. Apply bounds explicitly when preparing control inputs.
    """

    config: PredictionConfig = PredictionConfig()

    def clip_acceleration(self, acceleration: float) -> float:
        """Return the command saturated to the configured acceleration bounds."""
        return max(
            self.config.min_acceleration,
            min(acceleration, self.config.max_acceleration),
        )

    def step(self, state: VehicleState, acceleration: float) -> VehicleState:
        """Advance one period with the supplied acceleration in m/s².

        Zero velocity with zero acceleration holds position. Continued
        braking through zero produces negative velocity in this linear model.
        The simulator instead clamps velocity before updating position.
        """
        dt = self.config.control_period
        return VehicleState(
            position=state.position + dt * state.velocity + 0.5 * dt**2 * acceleration,
            velocity=state.velocity + dt * acceleration,
        )

    def predict(
        self, initial_state: VehicleState, accelerations: Iterable[float]
    ) -> list[VehicleState]:
        """Return the initial state and one state per configured prediction step."""
        commands = tuple(accelerations)
        if len(commands) != self.config.prediction_steps:
            raise ValueError("provide one acceleration per prediction step")

        trajectory = [initial_state]
        for acceleration in commands:
            trajectory.append(self.step(trajectory[-1], acceleration))
        return trajectory
