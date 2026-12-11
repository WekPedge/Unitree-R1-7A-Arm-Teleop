"""Leader-to-follower mapping for reaching the desk and recessed targets."""
import json
from dataclasses import dataclass

import yaml

from preview import FollowMap, HERE, Pose, SETTINGS, table_follow_settings
from close_reach import CloseReach


_limits = yaml.safe_load((HERE / "config/teleop_limits.yaml").read_text())["/**"]["ros__parameters"]
SOFT_LOWER = tuple(_limits["leader_lower_rad"])
SOFT_UPPER = tuple(_limits["leader_upper_rad"])


@dataclass(frozen=True)
class _TeleopPose(Pose):
    close_reach: CloseReach

    def targets(self, reverse):
        # The hardware bridge applies these bounds after reversing the mapped axes.
        nominal = tuple(max(lo, min(hi, q)) for q, lo, hi in
                        zip(super().targets(reverse), SOFT_LOWER, SOFT_UPPER, strict=True))
        return self.close_reach.correct(nominal)


class TableReachMap(FollowMap):
    def __init__(self, profile):
        if not SETTINGS.is_file():
            raise ValueError("缺少本机参考姿态，请运行 ./scripts/calibrate_controller_arm.sh --references")
        settings = json.loads(SETTINGS.read_text())["follow"]
        super().__init__(profile, table_follow_settings(settings))
        self.close_reach = CloseReach(HERE.parent / "urdf/urdf/R1-7a-DEX1-R-2.urdf", SOFT_LOWER, SOFT_UPPER)

    def apply(self, pose):
        mapped = super().apply(pose)
        return _TeleopPose(mapped.stamp, mapped.raw, mapped.angles, mapped.overrun, mapped.unwrapped,
                           self.close_reach)
