from typing import List
import numpy as np
from .postypes.configuration import configuration
from .postypes.trajectory import trajectory
from .postypes.SixDPos import SixDPos
from .kinematics.direct.fw_kinematics import FwKinematics
from .kinematics.inverse.inverse_kinematics import InvKinematics
from .pathplanner.ptp.ptp import Ptp
from .pathplanner.lin.lin import Lin
from .pathplanner.circ.circ import Circ


class SdirCtrl:
    def get_pos_from_config(self, config: configuration) -> SixDPos:
        fw_kinematics = FwKinematics()
        new_pos = fw_kinematics.get_fw_kinematics(config)
        return new_pos

    def get_config_from_pos(self, pos: SixDPos) -> List[configuration]:
        inv_kinematics = InvKinematics()
        new_cfg = inv_kinematics.get_inv_kinematics(pos)
        return new_cfg

    # def move_robot_ptp(self, start, end) -> trajectory:
    #     if isinstance(start, configuration) and isinstance(end, configuration):
    #         ptp = Ptp()
    #         return ptp.get_ptp_trajectory(start, end)
    #     else:
    #         raise ValueError("Invalid argument types for move_robot_ptp")

    #that is initial update
    # def move_robot_ptp(self, start, end, sync: bool = False) -> trajectory:
    #     if isinstance(start, configuration) and isinstance(end, configuration):
    #         ptp = Ptp()
    #         return ptp.get_ptp_trajectory(start, end, sync=sync)
    #     else:
    #         raise ValueError("Invalid argument types for move_robot_ptp")

    def move_robot_ptp(self, start, end, sync: bool = False) -> trajectory:
        """
        Generate a point-to-point (PTP) trajectory between two joint configurations.

        :param start: start configuration
        :param end:   target configuration
        :param sync:  False → asynchronous motion (each joint independent)
                      True  → synchronous motion (all joints finish together)
        """
        if isinstance(start, configuration) and isinstance(end, configuration):
            ptp = Ptp(sync=sync)
            return ptp.get_ptp_trajectory(start, end)
        else:
            raise ValueError("Invalid argument types for move_robot_ptp")
   


    def move_robot_lin(self, start, end) -> trajectory:
        if isinstance(start, configuration) and isinstance(end, configuration):
            lin = Lin()
            return lin.get_lin_trajectory(start, end)
        else:
            raise ValueError("Invalid argument types for move_robot_lin")
        
    def move_robot_circ(self, start, via_pos: SixDPos, end) -> trajectory:
        """
        Circular interpolation:
          - start/end are joint configurations
          - via_pos is a TCP position (meters) in base frame, orientation ignored
          - orientation is constant and taken from start TCP pose
        """
        if isinstance(start, configuration) and isinstance(end, configuration) and isinstance(via_pos, SixDPos):
            circ = Circ()
            via_xyz = np.array(via_pos.get_position()[:3], dtype=float)
            return circ.get_circ_trajectory(start, via_xyz, end)
        else:
            raise ValueError("Invalid argument types for move_robot_circ")
