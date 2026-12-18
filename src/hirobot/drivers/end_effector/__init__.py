"""Hand drivers: dexterous hands commanded separately from the body.

A hand's finger joints are ordinary embodiment joints; an end-effector lists
them and names its driver (see :mod:`hirobot.devices.end_effector`). Vendor SDKs
are imported lazily on ``connect()``. Layout: ``hands/<SDK vendor>/<SDK or protocol>/``.
"""

from hirobot.drivers.end_effector.inspire.sdkpy import InspireSdkpyHand
from hirobot.drivers.end_effector.robotiq.urcap import RobotiqUrcapGripper
from hirobot.drivers.end_effector.sharpa.wave_sdk import SharpaWaveHand
from hirobot.drivers.end_effector.unitree.sdk2_handcmd import UnitreeDex3Hand
from hirobot.drivers.end_effector.unitree.sdk2_motorcmds import UnitreeMotorCmdsHand
from hirobot.drivers.end_effector.wuji.wuji_sdk import WujiHand

__all__ = ["UnitreeDex3Hand", "UnitreeMotorCmdsHand", "InspireSdkpyHand", "RobotiqUrcapGripper",
           "SharpaWaveHand", "WujiHand"]
