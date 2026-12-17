from enum import Enum


class MissionState(str, Enum):
    WAIT_READY = "WAIT_READY"
    SET_GUIDED = "SET_GUIDED"
    ARMING = "ARMING"
    TAKEOFF = "TAKEOFF"
    CLIMB = "CLIMB"
    REQUEST_PATH = "REQUEST_PATH"
    FOLLOW = "FOLLOW"
    SETTLE = "SETTLE"
    HOLD_REPLAN = "HOLD_REPLAN"
    LANDING = "LANDING"
    DONE = "DONE"
    FAILSAFE = "FAILSAFE"

    @property
    def airborne(self):
        return self in AIRBORNE


AIRBORNE = {
    MissionState.CLIMB,
    MissionState.REQUEST_PATH,
    MissionState.FOLLOW,
    MissionState.SETTLE,
    MissionState.HOLD_REPLAN,
}
