"""Reserved per-joint MIT controller; no MIT command implementation yet."""

from ..arm import ArmController, StopSignal
from ..motion import JointTrajectory, MotionError

MIT_NOT_IMPLEMENTED = (
    "MITController is reserved for later optimization and is not implemented; "
    "use MoveJController. No MIT commands were sent."
)


class MITController(ArmController):
    """Keep the common contract without inheriting any MOVE J command path."""

    def run(
        self, trajectory: JointTrajectory, stop: StopSignal, *, allow_enable: bool = False
    ) -> tuple[float, ...]:
        raise MotionError(MIT_NOT_IMPLEMENTED)
