from enum import Enum


class WeldingState(Enum):
    OFF = "OFF"
    STARTING = "STARTING"
    ON = "ON"
    STOPPING = "STOPPING"
    FAULT = "FAULT"
