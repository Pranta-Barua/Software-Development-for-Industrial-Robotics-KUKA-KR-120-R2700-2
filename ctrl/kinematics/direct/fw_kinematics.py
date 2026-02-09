from ...postypes.SixDPos import SixDPos
from ...postypes.configuration import configuration
import numpy as np


class FwKinematics:

    def _build_transform(self, theta, d, a, alpha):
        
        ct = np.cos(theta)
        st = np.sin(theta)
        ca = np.cos(alpha)
        sa = np.sin(alpha)

        return np.array([
            [ct,   -st * ca,  st * sa, a * ct],
            [st,    ct * ca, -ct * sa, a * st],
            [0.0,        sa,      ca,      d],
            [0.0,       0.0,     0.0,    1.0]
        ], dtype=float)

    def get_fw_kinematics(self, cfg: configuration) -> SixDPos:
        theta1 = float(cfg[0]) #radians
        theta2 = float(cfg[1])
        theta3 = float(cfg[2])
        theta4 = float(cfg[3])
        theta5 = float(cfg[4])
        theta6 = float(cfg[5])

        #theta, d, a, alpha (meters & radians)
        dh = [
            (0.0, 0.0, 0.0, np.pi),        
            (theta1, -0.645, 0.330, np.pi/2),
            (theta2, 0.0, 1.150, 0.0),
            (theta3 - np.pi/2, 0.0, 0.115, np.pi/2),
            (theta4,-1.220, 0.0, -np.pi/2),
            (theta5, 0.0, 0.0, np.pi/2),
            (theta6 + np.pi, -0.215,  0.0, np.pi)
        ]

        # Calculating transformation matrix from Dh table
        T = np.eye(4, dtype=float)
        for th, d, a, al in dh:
            T = T @ self._build_transform(th, d, a, al)

        # T_filter after making low values to zero
        T_filter = T.copy()
        T_filter[np.abs(T_filter) < 1e-5] = 0.0
        R = T_filter[:3, :3]

        roll  = np.arctan2(R[2, 1], R[2, 2]) #(radians) 
        pitch = np.arctan2(R[2, 0], np.sqrt(R[2, 1] ** 2 + R[2, 2] ** 2)) 
        yaw   = np.arctan2(R[1, 0], R[0, 0])

        x, y, z = T_filter[0, 3], T_filter[1, 3], T_filter[2, 3] #(meters)

        print("T MATRIX(meter):")
        #print(T, "\n")
        print(T_filter, "\n")
    
        print("Position (m):")
        print(f"X = {x:.6f},  Y = {y:.6f},  Z = {z:.6f}\n")

        roll_deg  = np.degrees(roll)
        pitch_deg = np.degrees(pitch)
        yaw_deg   = np.degrees(yaw)

        print("Orientation (deg):")
        print(f"Roll(C)  = {roll_deg:.6f}, Pitch(B) = {pitch_deg:.6f}, Yaw(A) = {yaw_deg:.6f}  ")
        
        return SixDPos(x, y, z, yaw, pitch, roll)
