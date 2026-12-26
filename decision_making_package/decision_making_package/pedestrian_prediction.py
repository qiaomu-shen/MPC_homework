"""ROS-independent constant-velocity prediction for 2D pedestrian motion.

Coordinate convention (matching the PTCE crossing simulation):
- Origin ``(0.0, 0.0)`` is at the pedestrian crossing center.
- ``+x`` points along the road in the vehicle travel direction (m).
- ``+y`` points upward across the road (m).

The simulation ``intention`` field is validated against the simulation range
``[0.0, 1.0]`` and preserved verbatim in inputs and predicted outputs. Based on
the simulation source code, ``intention`` is an uncalibrated exogenous signal
(scenario-scripted, random-walk, or keyboard-set) rather than a calibrated
crossing probability, so this baseline model does not alter kinematic motion
based on ``intention``.
"""

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from math import isfinite
from numbers import Real

INTENTION_MIN: float = 0.0
INTENTION_MAX: float = 1.0
DEFAULT_DT: float = 0.2
DEFAULT_PREDICTION_STEPS: int = 25


def _validate_finite_scalar(value: object, name: str) -> float:
    """Validate that ``value`` is a finite real scalar and return it as float."""
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{name} must be a real number")
    numeric = float(value)
    if not isfinite(numeric):
        raise ValueError(f"{name} must be finite")
    return numeric


def _validate_positive_finite_float(value: object, name: str) -> float:
    """Validate that ``value`` is a finite positive real number."""
    numeric = _validate_finite_scalar(value, name)
    if numeric <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return numeric


def _validate_positive_int(value: object, name: str) -> int:
    """Validate that ``value`` is strictly a positive Python ``int``."""
    if type(value) is not int or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _validate_vector2d(vector: object, name: str) -> tuple[float, float]:
    """Validate a 2D numeric vector and return it as a ``(x, y)`` float tuple."""
    if isinstance(vector, (str, bytes, bytearray, Mapping, set, frozenset)):
        raise ValueError(f"{name} must be an ordered 2D vector of length 2")

    ndim = getattr(vector, "ndim", None)
    if ndim is not None and ndim != 1:
        raise ValueError(
            f"{name} must be a 1D vector of length 2, got {ndim}D input"
        )

    if not isinstance(vector, Iterable):
        raise ValueError(f"{name} must be a 2D vector of length 2")

    items = tuple(vector)
    if len(items) != 2:
        raise ValueError(f"{name} must have length 2, got length {len(items)}")

    x = _validate_finite_scalar(items[0], f"{name}[0]")
    y = _validate_finite_scalar(items[1], f"{name}[1]")
    return (x, y)


def _validate_intention(value: object) -> float:
    """Validate that ``intention`` is finite and within ``[0.0, 1.0]``."""
    intention = _validate_finite_scalar(value, "intention")
    if not (INTENTION_MIN <= intention <= INTENTION_MAX):
        raise ValueError(
            f"intention must be within [{INTENTION_MIN}, {INTENTION_MAX}], "
            f"got {intention}"
        )
    return intention


def _validate_pedestrian_id(value: object) -> str:
    """Validate that ``pedestrian_id`` is a string."""
    if not isinstance(value, str):
        raise ValueError("pedestrian_id must be a string")
    return value


@dataclass(frozen=True)
class PedestrianPredictionConfig:
    """Configuration for discrete-time pedestrian trajectory prediction.

    Attributes:
        dt: Prediction time step in seconds (s). Must be finite and positive.
            Defaults to 0.2 s to match the vehicle prediction model.
        prediction_steps: Number of future prediction steps ``N`` (positive
            ``int``). Defaults to 25 (5.0 s horizon at ``dt = 0.2`` s).
    """

    dt: float = DEFAULT_DT
    prediction_steps: int = DEFAULT_PREDICTION_STEPS

    def __post_init__(self) -> None:
        validated_dt = _validate_positive_finite_float(self.dt, "dt")
        validated_steps = _validate_positive_int(
            self.prediction_steps, "prediction_steps"
        )
        object.__setattr__(self, "dt", validated_dt)
        object.__setattr__(self, "prediction_steps", validated_steps)

    @property
    def horizon_seconds(self) -> float:
        """Return total prediction horizon ``dt * prediction_steps`` in seconds (s)."""
        return self.dt * self.prediction_steps


@dataclass(frozen=True)
class PedestrianState:
    """2D pedestrian kinematic state together with raw simulation intention.

    Attributes:
        position: 2D position ``(x, y)`` in meters (m) relative to the crossing
            origin ``(0.0, 0.0)`` (+x along the road, +y upward across the road).
        velocity: 2D velocity ``(vx, vy)`` in meters per second (m/s).
        intention: Raw dimensionless intention signal in ``[0.0, 1.0]`` from the
            simulation interface. This field is uncalibrated and preserved
            without probabilistic reinterpretation.
        pedestrian_id: Pedestrian identifier string from
            ``PedestrianIntentionState.id``.
    """

    position: tuple[float, float]
    velocity: tuple[float, float]
    intention: float = 0.5
    pedestrian_id: str = "0"

    def __post_init__(self) -> None:
        validated_position = _validate_vector2d(self.position, "position")
        validated_velocity = _validate_vector2d(self.velocity, "velocity")
        validated_intention = _validate_intention(self.intention)
        validated_id = _validate_pedestrian_id(self.pedestrian_id)
        object.__setattr__(self, "position", validated_position)
        object.__setattr__(self, "velocity", validated_velocity)
        object.__setattr__(self, "intention", validated_intention)
        object.__setattr__(self, "pedestrian_id", validated_id)

    @property
    def x(self) -> float:
        """Longitudinal position ``x`` in meters (m)."""
        return self.position[0]

    @property
    def y(self) -> float:
        """Lateral position ``y`` in meters (m)."""
        return self.position[1]

    @property
    def vx(self) -> float:
        """Longitudinal velocity ``vx`` in meters per second (m/s)."""
        return self.velocity[0]

    @property
    def vy(self) -> float:
        """Lateral velocity ``vy`` in meters per second (m/s)."""
        return self.velocity[1]


@dataclass(frozen=True)
class PedestrianTrajectory:
    """Predicted 2D pedestrian trajectory over ``N + 1`` discrete time points.

    Attributes:
        pedestrian_id: Pedestrian identifier preserved from the initial state.
        intention: Raw uncalibrated intention signal in ``[0.0, 1.0]`` preserved
            verbatim from the initial state.
        dt: Prediction time step in seconds (s).
        timestamps: Relative prediction times ``(0.0, dt, ..., N * dt)`` in
            seconds (s), with length ``N + 1``.
        states: Sequence of ``N + 1`` ``PedestrianState`` entries where
            ``states[0]`` is the initial state and ``states[1:]`` are the ``N``
            future predicted states (positions in m, velocities in m/s).
    """

    pedestrian_id: str
    intention: float
    dt: float
    timestamps: tuple[float, ...]
    states: tuple[PedestrianState, ...]

    def __post_init__(self) -> None:
        validated_id = _validate_pedestrian_id(self.pedestrian_id)
        validated_intention = _validate_intention(self.intention)
        validated_dt = _validate_positive_finite_float(self.dt, "dt")

        if isinstance(self.states, (str, bytes, bytearray)) or not isinstance(
            self.states, Iterable
        ):
            raise ValueError("states must be a sequence of PedestrianState")
        validated_states = tuple(self.states)
        if len(validated_states) < 2:
            raise ValueError(
                "states must contain the initial state and at least one future state"
            )
        if not all(isinstance(s, PedestrianState) for s in validated_states):
            raise ValueError("all entries in states must be PedestrianState instances")

        if isinstance(self.timestamps, (str, bytes, bytearray)) or not isinstance(
            self.timestamps, Iterable
        ):
            raise ValueError("timestamps must be a sequence of finite numbers")
        validated_timestamps = tuple(
            _validate_finite_scalar(t, f"timestamps[{idx}]")
            for idx, t in enumerate(self.timestamps)
        )
        if len(validated_timestamps) != len(validated_states):
            raise ValueError("timestamps and states must have the same length")

        object.__setattr__(self, "pedestrian_id", validated_id)
        object.__setattr__(self, "intention", validated_intention)
        object.__setattr__(self, "dt", validated_dt)
        object.__setattr__(self, "timestamps", validated_timestamps)
        object.__setattr__(self, "states", validated_states)

    def __len__(self) -> int:
        """Return total number of trajectory states (``N + 1``)."""
        return len(self.states)

    @property
    def positions(self) -> tuple[tuple[float, float], ...]:
        """Predicted 2D positions ``(x, y)`` in meters (m), length ``N + 1``."""
        return tuple(state.position for state in self.states)

    @property
    def velocities(self) -> tuple[tuple[float, float], ...]:
        """Predicted 2D velocities ``(vx, vy)`` in meters per second (m/s), length ``N + 1``."""
        return tuple(state.velocity for state in self.states)

    @property
    def horizon_steps(self) -> int:
        """Number of predicted future steps ``N``."""
        return len(self.states) - 1

    @property
    def horizon_seconds(self) -> float:
        """Total prediction horizon duration ``N * dt`` in seconds (s)."""
        return self.dt * self.horizon_steps


@dataclass(frozen=True)
class PedestrianPredictionModel:
    """Constant-velocity 2D kinematic predictor for a single pedestrian.

    Discrete-time kinematic baseline with step size ``dt`` (s):
        ``position[k + 1] = position[k] + velocity[k] * dt``  (m)
        ``velocity[k + 1] = velocity[k]``                     (m/s)

    Assumptions and limitations:
        - Assumes constant velocity over the prediction horizon; abrupt stops,
          starts, or speed changes (such as pausing at the curb) introduce
          prediction error.
        - Preserves ``intention`` verbatim as an uncalibrated ``[0.0, 1.0]``
          simulation signal and does not infer future intent from it.
    """

    config: PedestrianPredictionConfig = PedestrianPredictionConfig()

    def __post_init__(self) -> None:
        if not isinstance(self.config, PedestrianPredictionConfig):
            raise ValueError("config must be a PedestrianPredictionConfig instance")

    def step(self, state: PedestrianState) -> PedestrianState:
        """Advance one prediction step ``config.dt`` under constant velocity.

        Args:
            state: Current ``PedestrianState`` (position in m, velocity in m/s,
                raw intention in ``[0.0, 1.0]``).

        Returns:
            Next ``PedestrianState`` after ``config.dt`` seconds with unchanged
            velocity, intention, and pedestrian ID.
        """
        if not isinstance(state, PedestrianState):
            raise ValueError("state must be a PedestrianState instance")

        dt = self.config.dt
        next_position = (
            state.position[0] + state.velocity[0] * dt,
            state.position[1] + state.velocity[1] * dt,
        )
        return PedestrianState(
            position=next_position,
            velocity=state.velocity,
            intention=state.intention,
            pedestrian_id=state.pedestrian_id,
        )

    def predict(self, initial_state: PedestrianState) -> PedestrianTrajectory:
        """Predict the pedestrian trajectory over the configured horizon.

        Args:
            initial_state: Current ``PedestrianState`` at relative time ``0.0`` s.

        Returns:
            ``PedestrianTrajectory`` with ``N + 1`` states (``initial_state``
            followed by ``N = config.prediction_steps`` future states), relative
            timestamps in seconds, and preserved ``intention`` and
            ``pedestrian_id``.
        """
        if not isinstance(initial_state, PedestrianState):
            raise ValueError("initial_state must be a PedestrianState instance")

        dt = self.config.dt
        steps = self.config.prediction_steps

        states: list[PedestrianState] = [initial_state]
        for _ in range(steps):
            states.append(self.step(states[-1]))

        timestamps = tuple(k * dt for k in range(steps + 1))
        return PedestrianTrajectory(
            pedestrian_id=initial_state.pedestrian_id,
            intention=initial_state.intention,
            dt=dt,
            timestamps=timestamps,
            states=tuple(states),
        )
