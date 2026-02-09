import math
from typing import List, Optional, Tuple

import numpy as np

from ...postypes.trajectory import trajectory
from ...postypes.configuration import configuration
from ...postypes.SixDPos import SixDPos
from ...kinematics.direct.fw_kinematics import FwKinematics
from ...kinematics.inverse.inverse_kinematics import InvKinematics


class Lin:
    """
    Cartesian linear movement (LIN):
      - Interpolate TCP position along a straight line (start -> end).
      - Orientation is CONSTANT and taken from the START TCP pose (A,B,C).
      - Time law s(t) uses trapezoidal velocity profile; if distance is too short,
        profile becomes triangular (no constant-velocity phase).

    Units:
      - Positions in meters (as used by your FK/IK). 
      - v_max in m/s, a_max in m/s^2.
      - T_ipo in seconds.
    """

    def __init__(
        self,
        v_max: float = 2.0,       # [m/s]
        a_max: float = 2.3,       # [m/s^2]
        T_ipo: float = 0.005,     # [s] interpolation interval
        debug: bool = False,
    ):
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.T_ipo = float(T_ipo)
        self.debug = bool(debug)

    # ------------------------------------------------------------------
    # Profile (trapezoidal / triangular) in path-length space
    # ------------------------------------------------------------------
    def _build_profile(self, s_ep: float) -> Tuple[float, float, float, float, bool]:
        """
        Returns: (t_b, t_v, t_e, v_used, is_triangular)

        t_b : accel time
        t_v : time braking starts
        t_e : end time
        v_used : actually reached max speed (<= self.v_max)
        """
        a = self.a_max
        v_des = self.v_max

        if s_ep <= 0.0:
            return 0.0, 0.0, 0.0, 0.0, True

        # distance needed to accelerate to v_des and then decelerate (symmetric)
        s_acc = 0.5 * (v_des * v_des) / a
        triangular = (2.0 * s_acc >= s_ep)

        if triangular:
            # peak speed is limited by distance
            v_used = math.sqrt(max(0.0, a * s_ep))
            t_b = v_used / a
            t_v = t_b
            t_e = 2.0 * t_b
        else:
            v_used = v_des
            t_b = v_used / a
            s_acc = 0.5 * a * t_b * t_b
            t_const = (s_ep - 2.0 * s_acc) / v_used
            t_v = t_b + t_const
            t_e = t_v + t_b

        # Quantize end time to interpolation grid so last sample hits the end
        T = self.T_ipo
        t_e_q = math.ceil(t_e / T) * T

        # Keep phase times within [0, t_e_q]
        # (We don't force tb/tv to grid; we sample on grid and use piecewise equations.)
        return t_b, t_v, t_e_q, v_used, triangular

    def _s_of_t(self, t: float, s_ep: float, t_b: float, t_v: float, t_e: float, v_used: float) -> float:
        """
        Piecewise s(t) for trapezoid/triangle, symmetric accel/decel.
        Always clamped to [0, s_ep].
        """
        a = self.a_max

        if t <= 0.0:
            return 0.0
        if t >= t_e:
            return s_ep

        # distance covered during accel
        s_b = 0.5 * a * t_b * t_b

        if t <= t_b:
            s = 0.5 * a * t * t
        elif t <= t_v:
            s = s_b + v_used * (t - t_b)
        else:
            # symmetric braking: s = s_ep - 1/2 a (t_e - t)^2
            dt = (t_e - t)
            s = s_ep - 0.5 * a * dt * dt

        # clamp for numerical safety
        return max(0.0, min(s_ep, s))

    # ------------------------------------------------------------------
    # IK solution selection for smoothness
    # ------------------------------------------------------------------
    @staticmethod
    def _pick_closest_solution(prev_cfg: Optional[configuration], sols: List[configuration]) -> configuration:
        if not sols:
            raise ValueError("No IK solutions to pick from.")

        if prev_cfg is None:
            return sols[0]

        prev = np.array(prev_cfg.get_configuration(), dtype=float)
        best = sols[0]
        best_d = float("inf")
        for s in sols:
            cur = np.array(s.get_configuration(), dtype=float)
            d = float(np.linalg.norm(cur - prev))
            if d < best_d:
                best_d = d
                best = s
        return best

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def get_lin_trajectory(self, start_cfg: configuration, end_cfg: configuration) -> trajectory:
        """
        Build LIN joint trajectory:
          start_cfg/end_cfg -> FK -> start/end TCP
          keep (A,B,C) from START TCP constant
          interpolate position with s(t) on a straight line
          do IK at each step and pick closest solution for continuity
        """
        traj = trajectory()

        fwk = FwKinematics()
        ik = InvKinematics()

        start_tcp = fwk.get_fw_kinematics(start_cfg)
        end_tcp = fwk.get_fw_kinematics(end_cfg)

        p0 = np.array(start_tcp.get_position(), dtype=float)
        p1 = np.array(end_tcp.get_position(), dtype=float)

        # Orientation constant = start orientation (A,B,C)
        A0, B0, C0 = float(p0[3]), float(p0[4]), float(p0[5])

        dp = p1[:3] - p0[:3]
        s_ep = float(np.linalg.norm(dp))

        if self.debug:
            print("\n[LIN] ===== Cartesian LIN planner =====")
            print(f"[LIN] start_tcp (m, rad): {p0.tolist()}")
            print(f"[LIN] end_tcp   (m, rad): {p1.tolist()}")
            print(f"[LIN] distance s_ep = {s_ep:.6f} m")
            print("[LIN] orientation constant = start (A,B,C)")

        # If no movement in position, just return end_cfg (or start_cfg). Keep simple.
        if s_ep < 1e-12:
            traj.add_configuration(start_cfg)
            return traj

        t_b, t_v, t_e, v_used, triangular = self._build_profile(s_ep)

        if self.debug:
            mode = "TRIANGULAR" if triangular else "TRAPEZOIDAL"
            print(f"[LIN] profile = {mode}")
            print(f"[LIN] a_max={self.a_max:.6f} m/s^2, v_used={v_used:.6f} m/s")
            print(f"[LIN] t_b={t_b:.6f} s, t_v={t_v:.6f} s, t_e={t_e:.6f} s, T_ipo={self.T_ipo:.6f} s")

        direction = dp / s_ep

        prev_cfg: Optional[configuration] = None
        # sample times on interpolation grid
        n_steps = int(round(t_e / self.T_ipo))
        for k in range(n_steps + 1):
            t = k * self.T_ipo
            s = self._s_of_t(t, s_ep, t_b, t_v, t_e, v_used)

            # Linear position interpolation on the line:
            pos_xyz = p0[:3] + direction * s

            pose = SixDPos(
                float(pos_xyz[0]),
                float(pos_xyz[1]),
                float(pos_xyz[2]),
                A0, B0, C0  # constant orientation = start
            )

            sols = ik.get_inv_kinematics(pose)
            if not sols:
                if self.debug:
                    print(f"[LIN] WARNING: no IK solution at step {k}/{n_steps}, t={t:.3f}s")
                continue

            chosen = self._pick_closest_solution(prev_cfg, sols)
            traj.add_configuration(chosen)
            prev_cfg = chosen

        if self.debug:
            print(f"[LIN] trajectory points = {len(traj.get_all_configuration())}")
            print("[LIN] ================================\n")

        return traj
