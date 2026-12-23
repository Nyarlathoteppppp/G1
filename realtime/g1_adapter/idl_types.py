"""Topic types by topic name, including two that the Python SDK lacks. Import only after the version guard.

Field order follows idl/ros2/Imu_.hpp and idl/hg/SportModeState_.hpp of unitree_sdk2. CycloneDDS resolves the
annotations in this module, so postponed evaluation must stay off here.
"""
from dataclasses import dataclass

import cyclonedds.idl as idl
import cyclonedds.idl.annotations as annotate
import cyclonedds.idl.types as t
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Quaternion_, Vector3_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import Header_
from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_, Response_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_, LowState_

from . import dds


@dataclass
@annotate.final
@annotate.autoid("sequential")
class Imu_(idl.IdlStruct, typename="sensor_msgs.msg.dds_.Imu_"):
    header: Header_
    orientation: Quaternion_
    orientation_covariance: t.array[t.float64, 9]
    angular_velocity: Vector3_
    angular_velocity_covariance: t.array[t.float64, 9]
    linear_acceleration: Vector3_
    linear_acceleration_covariance: t.array[t.float64, 9]


@dataclass
@annotate.final
@annotate.autoid("sequential")
class SportModeState_(idl.IdlStruct, typename="unitree_hg.msg.dds_.SportModeState_"):
    fsm_id: t.uint32
    fsm_mode: t.uint32
    task_id: t.uint32
    task_time: t.float32


TYPES = {
    dds.CLOUD: PointCloud2_,
    dds.IMU: Imu_,
    dds.LOW_STATE: LowState_,
    "rt/lowstate": LowState_,
    dds.SPORT_STATE: SportModeState_,
    dds.BATTERY: BmsState_,
    dds.SPORT_REQUEST: Request_,
    dds.SPORT_RESPONSE: Response_,
}
