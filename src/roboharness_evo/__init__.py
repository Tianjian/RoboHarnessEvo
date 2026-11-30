"""roboharness-evo: capability contracts for robots that do not fully meet the task.

The harness this grew out of judges a *change*: it compares a run against a blessed baseline and
asks whether anything got worse. That question presumes the robot already satisfies the task.
Most cheap robots do not, and for them the first question is a different one:

    can this body do this task at all, and with which parameters?

This package answers that question before any change is judged, and refuses to judge a change
whose claims the body's sensors cannot support.
"""

from .body.capability import Obstacle, TaskSpec, TraverseTask, assess, assess_traverse
from .body.observability import Claim, SignalSpec, resolve_claim
from .body.probe import (
    GripperProbe,
    LookOffsetProbe,
    ProbeReport,
    ReachProbe,
    VisibilityProbe,
    run_probes,
)
from .body.profile import (
    ActuatorSpec,
    BodyProfile,
    CameraProfile,
    ReachSample,
    SensorSpec,
    load,
    save,
)
from .eval.distribution import DistributionVerdict, rate_verdict, wilson_interval
from .eval.threshold import Derived, Fixed, Rate, Threshold
from .eval.verdict import Verdict, combine
from .ledger import Finding, Ledger, Observation, compare

__version__ = "0.1.0"

__all__ = [
    "ActuatorSpec",
    "BodyProfile",
    "CameraProfile",
    "Claim",
    "Derived",
    "DistributionVerdict",
    "Finding",
    "Fixed",
    "GripperProbe",
    "Ledger",
    "LocomotionSpec",
    "LookOffsetProbe",
    "Observation",
    "Obstacle",
    "ProbeReport",
    "Rate",
    "ReachProbe",
    "ReachSample",
    "SensorSpec",
    "SignalSpec",
    "TaskSpec",
    "Threshold",
    "TraverseTask",
    "Verdict",
    "VisibilityProbe",
    "assess",
    "assess_traverse",
    "combine",
    "compare",
    "load",
    "rate_verdict",
    "resolve_claim",
    "run_probes",
    "save",
    "wilson_interval",
]
