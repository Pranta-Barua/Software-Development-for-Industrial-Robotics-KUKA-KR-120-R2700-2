import math
from typing import List, Optional, Tuple

import numpy as np

from ...postypes.trajectory import trajectory
from ...postypes.configuration import configuration
from ...postypes.SixDPos import SixDPos
from ...kinematics.direct.fw_kinematics import FwKinematics
from ...kinematics.inverse.inverse_kinematics import InvKinematics


class Circ:
    """
    Cartesian circular movement (CIRC):
      - Circular arc through 3 points: start -> via -> end (positions only)
      - Orientation is CONSTANT and taken from the START TCP pose (A,B,C).
      - Time law s(t) uses trapezoidal velocity profile; if arc length too short,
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
        T_ipo: float = 0.005,     # [s]
        debug: bool = False,
    ):
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.T_ipo = float(T_ipo)
        self.debug = bool(debug)

    # ------------------------------------------------------------------
    # Trapezoidal / triangular profile in path-length space (arc-length s)
    # ------------------------------------------------------------------
    def _build_profile(self, s_ep: float) -> Tuple[float, float, float, float, bool]:
        """
        Returns: (t_b, t_v, t_e, v_used, is_triangular)

        t_b : accel time
        t_v : time braking starts (end of constant-velocity section)
        t_e : end time (quantized to T_ipo)
        v_used : actually reached max speed (<= v_max)
        """
        a = self.a_max
        v_des = self.v_max

        if s_ep <= 0.0:
            return 0.0, 0.0, 0.0, 0.0, True

        # distance needed to accelerate to v_des and then decelerate
        s_acc = 0.5 * (v_des * v_des) / a
        triangular = (2.0 * s_acc >= s_ep)

        if triangular:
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

        T = self.T_ipo
        t_e_q = math.ceil(t_e / T) * T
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

        s_b = 0.5 * a * t_b * t_b  # distance covered during accel

        if t <= t_b:
            s = 0.5 * a * t * t
        elif t <= t_v:
            s = s_b + v_used * (t - t_b)
        else:
            dt = (t_e - t)
            s = s_ep - 0.5 * a * dt * dt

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
    # Geometry: build local plane frame and circle through 3 points
    # ------------------------------------------------------------------
    @staticmethod
    def _normalize(v: np.ndarray) -> np.ndarray:
        n = float(np.linalg.norm(v))
        if n < 1e-12:
            raise ValueError("Cannot normalize near-zero vector.")
        return v / n

    @staticmethod
    def _angle_wrap_2pi(a: float) -> float:
        a = a % (2.0 * math.pi)
        if a < 0.0:
            a += 2.0 * math.pi
        return a

    def _circle_from_three_points_local_2d(self, A: np.ndarray, B: np.ndarray, C: np.ndarray):
        """
        A,B,C are 2D points (x,y). Returns (center (2,), radius).
        Uses circumcenter formula; assumes non-collinear.
        """
        Ax, Ay = float(A[0]), float(A[1])
        Bx, By = float(B[0]), float(B[1])
        Cx, Cy = float(C[0]), float(C[1])

        D = 2.0 * (Ax * (By - Cy) + Bx * (Cy - Ay) + Cx * (Ay - By))
        if abs(D) < 1e-12:
            raise ValueError("CIRC degenerate: points nearly collinear (no unique circle).")

        A2 = Ax * Ax + Ay * Ay
        B2 = Bx * Bx + By * By
        C2 = Cx * Cx + Cy * Cy

        Ux = (A2 * (By - Cy) + B2 * (Cy - Ay) + C2 * (Ay - By)) / D
        Uy = (A2 * (Cx - Bx) + B2 * (Ax - Cx) + C2 * (Bx - Ax)) / D

        center = np.array([Ux, Uy], dtype=float)
        radius = float(np.linalg.norm(center - np.array([Ax, Ay], dtype=float)))
        return center, radius

    def _choose_arc_direction(self, ang0: float, angh: float, ang1: float) -> float:
        """
        Returns signed total angle phi_total from start(ang0) to end(ang1)
        such that the path passes through via(angh).
          +phi_total: CCW
          -phi_total: CW
        """
        # CCW delta from start to end
        d01 = self._angle_wrap_2pi(ang1 - ang0)
        d0h = self._angle_wrap_2pi(angh - ang0)

        if d0h <= d01 + 1e-12:
            return +d01  # CCW passes via
        else:
            # CW is negative angle with magnitude (2pi - d01)
            return -(2.0 * math.pi - d01)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def get_circ_trajectory(self, start_cfg: configuration, via_xyz: np.ndarray, end_cfg: configuration) -> trajectory:
        """
        Build CIRC joint trajectory:
          start_cfg/end_cfg -> FK -> start/end TCP
          via_xyz provided as [x,y,z] in base frame (meters)
          keep (A,B,C) from START TCP constant
          interpolate along circular arc through (start, via, end)
          do IK at each step and pick closest solution for continuity
        """
        traj = trajectory()

        fwk = FwKinematics()
        ik = InvKinematics()

        start_tcp = fwk.get_fw_kinematics(start_cfg)
        end_tcp = fwk.get_fw_kinematics(end_cfg)

        p0 = np.array(start_tcp.get_position(), dtype=float)  # [x,y,z,A,B,C]
        p1 = np.array(end_tcp.get_position(), dtype=float)

        # constant orientation = start
        A0, B0, C0 = float(p0[3]), float(p0[4]), float(p0[5])

        P0 = p0[:3].copy()
        PH = np.array(via_xyz, dtype=float).reshape(3,)
        P1 = p1[:3].copy()

        v1 = P1 - P0
        v2 = PH - P0

        # plane normal
        n = np.cross(v1, v2)
        n_norm = float(np.linalg.norm(n))
        if n_norm < 1e-9:
            raise ValueError("CIRC degenerate: start/via/end nearly collinear.")

        xC = self._normalize(v1)
        zC = self._normalize(n)
        yC = self._normalize(np.cross(zC, xC))

        # rotation from local(C) to global(0): columns are basis vectors
        R0C = np.column_stack((xC, yC, zC))  # 3x3
        RC0 = R0C.T

        # transform points into local coordinates
        A_loc = RC0 @ (P0 - P0)  # = [0,0,0]
        B_loc = RC0 @ (P1 - P0)
        C_loc = RC0 @ (PH - P0)

        # enforce planar (numerical)
        A2 = A_loc[:2]
        B2 = B_loc[:2]
        C2 = C_loc[:2]

        center2, R = self._circle_from_three_points_local_2d(A2, B2, C2)

        # angles around center
        ang0 = math.atan2(float(A2[1] - center2[1]), float(A2[0] - center2[0]))
        angh = math.atan2(float(C2[1] - center2[1]), float(C2[0] - center2[0]))
        ang1 = math.atan2(float(B2[1] - center2[1]), float(B2[0] - center2[0]))

        phi_total = self._choose_arc_direction(ang0, angh, ang1)  # signed
        s_ep = abs(R * phi_total)

        if self.debug:
            print("\n[CIRC] ===== Circular planner =====")
            print(f"[CIRC] P0 = {P0.tolist()}")
            print(f"[CIRC] PH = {PH.tolist()}")
            print(f"[CIRC] P1 = {P1.tolist()}")
            print(f"[CIRC] center(local) = {center2.tolist()}, R = {R:.6f} m")
            print(f"[CIRC] ang0={ang0:.6f}, angh={angh:.6f}, ang1={ang1:.6f}")
            print(f"[CIRC] phi_total={phi_total:.6f} rad, arc length s_ep={s_ep:.6f} m")
            print("[CIRC] orientation constant = start (A,B,C)")

        if s_ep < 1e-12:
            traj.add_configuration(start_cfg)
            return traj

        t_b, t_v, t_e, v_used, triangular = self._build_profile(s_ep)
        if self.debug:
            mode = "TRIANGULAR" if triangular else "TRAPEZOIDAL"
            print(f"[CIRC] profile = {mode}")
            print(f"[CIRC] a_max={self.a_max:.6f} m/s^2, v_used={v_used:.6f} m/s")
            print(f"[CIRC] t_b={t_b:.6f} s, t_v={t_v:.6f} s, t_e={t_e:.6f} s, T_ipo={self.T_ipo:.6f} s")

        sign = 1.0 if phi_total >= 0.0 else -1.0

        prev_cfg: Optional[configuration] = None
        n_steps = int(round(t_e / self.T_ipo))

        for k in range(n_steps + 1):
            t = k * self.T_ipo
            s = self._s_of_t(t, s_ep, t_b, t_v, t_e, v_used)

            # angle progressed along arc (signed)
            phi = sign * (s / R)
            ang = ang0 + phi

            # local point on circle
            x = float(center2[0] + R * math.cos(ang))
            y = float(center2[1] + R * math.sin(ang))
            local_xyz = np.array([x, y, 0.0], dtype=float)

            # back to global
            global_xyz = P0 + (R0C @ local_xyz)

            pose = SixDPos(
                float(global_xyz[0]),
                float(global_xyz[1]),
                float(global_xyz[2]),
                A0, B0, C0  # constant orientation = start
            )

            sols = ik.get_inv_kinematics(pose)
            if not sols:
                if self.debug:
                    print(f"[CIRC] WARNING: no IK at step {k}/{n_steps}, t={t:.3f}s")
                continue

            chosen = self._pick_closest_solution(prev_cfg, sols)
            traj.add_configuration(chosen)
            prev_cfg = chosen

        if self.debug:
            print(f"[CIRC] trajectory points = {len(traj.get_all_configuration())}")
            print("[CIRC] ==============================\n")

        return traj
