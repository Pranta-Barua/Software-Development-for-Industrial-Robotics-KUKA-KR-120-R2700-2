import math
from typing import List

import numpy as np

from ...postypes.configuration import configuration
from ...postypes.SixDPos import SixDPos


class InvKinematics:
    """
    Closed-form inverse kinematics for KUKA KR 120 R2700-2.

    Input pose: SixDPos with [X, Y, Z, A, B, C]
        X, Y, Z : TCP position in meters (base frame)
        A, B, C : orientation in radians (extrinsic Z-Y-X)

    Orientation convention (extrinsic Z-Y-X):
        R = Rz(A) * Ry(B) * Rx(C)

    All joint angles are in radians in the public API.
    """

    def __init__(self):
        # Geometric IK parameters (in meters)
        self.l1 = 0.645
        self.m = 0.330
        self.l2 = 1.150
        self.n = 0.115
        self.l3 = 1.220
        self.d6 = 0.215

        # derived virtual link (same as in KukaInverseKinematics, but in meters)
        self.l4 = math.sqrt(self.l3 ** 2 + self.n ** 2)

        # Joint limits in degrees
        self.joint_limits_deg = [
            (-185.0, 185.0),   # A1
            (-140.0, -5.0),    # A2
            (-120.0, 168.0),   # A3
            (-350.0, 350.0),   # A4
            (-125.0, 125.0),   # A5
            (-350.0, 350.0),   # A6
        ]

    # ------------------------------------------------------------------
    # Basic helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _normalize_rad(a: float) -> float:
        """Normalize angle to [-π, π]."""
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    @staticmethod
    def _in_limit_deg(val_deg: float, lo: float, hi: float) -> bool:
        """Check if angle in degrees is within limits."""
        return lo <= val_deg <= hi

    @staticmethod
    def _norm_deg_pref_plus180(d: float) -> float:
        """Normalize degrees, preferring +180 over -180."""
        while d <= -180.0:
            d += 360.0
        while d > 180.0:
            d -= 360.0
        if abs(d + 180.0) < 1e-9:
            return 180.0
        if abs(d) < 1e-12:
            return 0.0
        return d

    # ------------------------------------------------------------------
    # RPY → rotation matrix (Z-Y-X extrinsic)
    # ------------------------------------------------------------------

    def rpy_to_rot(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
        """Convert roll-pitch-yaw (degrees) to rotation matrix."""
        r = math.radians(roll_deg)
        p = math.radians(pitch_deg)
        y = math.radians(yaw_deg)

        Rz = np.array([
            [math.cos(y), -math.sin(y), 0.0],
            [math.sin(y),  math.cos(y), 0.0],
            [0.0, 0.0, 1.0]
        ])

        Ry = np.array([
            [ math.cos(p), 0.0, math.sin(p)],
            [0.0, 1.0, 0.0],
            [-math.sin(p), 0.0, math.cos(p)]
        ])

        Rx = np.array([
            [1.0, 0.0, 0.0],
            [0.0, math.cos(r), -math.sin(r)],
            [0.0, math.sin(r),  math.cos(r)]
        ])

        return Rz @ Ry @ Rx

    # ------------------------------------------------------------------
    # DH transformation
    # ------------------------------------------------------------------

    @staticmethod
    def _dh_transformation_deg(theta_deg, d_mm, a_mm, alpha_deg):
        """DH transformation using degrees and mm."""
        th = math.radians(theta_deg)
        al = math.radians(alpha_deg)
        ct, st = math.cos(th), math.sin(th)
        ca, sa = math.cos(al), math.sin(al)

        return np.array([
            [ct, -st * ca,  st * sa, a_mm * ct],
            [st,  ct * ca, -ct * sa, a_mm * st],
            [0,        sa,       ca,     d_mm],
            [0,         0,        0,      1.0]
        ])

    # ------------------------------------------------------------------
    # Wrist center
    # ------------------------------------------------------------------

    def _compute_wrist_center(self, x: float, y: float, z: float, R_target: np.ndarray):
        """Compute wrist center from TCP pose."""
        a_vec = R_target[:, 2]  # TCP Z-axis
        wx = x - self.d6 * a_vec[0]
        wy = y - self.d6 * a_vec[1]
        wz = z - self.d6 * a_vec[2]
        return wx, wy, wz

    # ------------------------------------------------------------------
    # θ1, θ2, θ3  (new geometric solver in DEGREES, then converted to radians)
    # ------------------------------------------------------------------

    def solve_theta123(self, wx, wy, wz):
        """
        Geometric closed-form IK for A1, A2, A3 (in radians, return format),
        using the same logic as KukaInverseKinematics.solve().
        """

        def safe_acos_deg(x: float) -> float:
            return math.degrees(math.acos(max(-1.0, min(1.0, x))))

        def solve_betas(backward: bool):
            # Distances in the base plane and vertical
            r = math.hypot(wx, wy)           # distance in XY
            ab = (r + self.m) if backward else (r - self.m)
            bc = wz - self.l1

            p = math.hypot(ab, bc)

            beta1 = math.degrees(math.atan2(bc, ab))

            cos_b2 = (self.l2 ** 2 + p ** 2 - self.l4 ** 2) / (2 * self.l2 * p)
            beta2 = safe_acos_deg(cos_b2)

            cos_b3 = (self.l2 ** 2 + self.l4 ** 2 - p ** 2) / (2 * self.l2 * self.l4)
            beta3 = safe_acos_deg(cos_b3)

            beta4 = math.degrees(math.atan2(self.n, self.l3))
            beta5 = 180.0 - beta3

            return beta1, beta2, beta3, beta4, beta5

        # Base orientation for forward/backward solutions
        base = -math.degrees(math.atan2(wy, wx))
        theta1_forward = base
        theta1_backward = 180.0 + base

        main_solutions_deg = []

        # ------ Case: Forward, elbow up ------
        b1, b2, b3, b4, b5 = solve_betas(backward=False)
        t2 = -(b1 + b2)
        t3 = (b4 + b5)
        main_solutions_deg.append([theta1_forward, t2, t3])

        # ------ Case: Forward, elbow down ------
        b1, b2, b3, b4, b5 = solve_betas(backward=False)
        t2 = (b2 - b1)
        t3 = -(b5 - b4)
        main_solutions_deg.append([theta1_forward, t2, t3])

        # ------ Case: Backward, elbow up ------
        b1, b2, b3, b4, b5 = solve_betas(backward=True)
        t2 = -(180.0 - (b1 + b2))
        t3 = -(b5 - b4)
        main_solutions_deg.append([theta1_backward, t2, t3])

        # ------ Case: Backward, elbow down ------
        b1, b2, b3, b4, b5 = solve_betas(backward=True)
        t2 = -(180.0 - (b1 - b2))
        t3 = (b4 + b5)
        main_solutions_deg.append([theta1_backward, t2, t3])

        # Extra θ1 solutions near ±180°
        all_solutions_deg = main_solutions_deg.copy()
        for t1, t2, t3 in main_solutions_deg:
            if 175.0 <= t1 <= 185.0:
                all_solutions_deg.append([t1 - 360.0, t2, t3])
            elif -185.0 <= t1 <= -175.0:
                all_solutions_deg.append([t1 + 360.0, t2, t3])

        # Apply joint limits A1–A3 (in degrees)
        a1min, a1max = self.joint_limits_deg[0]
        a2min, a2max = self.joint_limits_deg[1]
        a3min, a3max = self.joint_limits_deg[2]

        valid_deg = []
        for t1, t2, t3 in all_solutions_deg:
            if (a1min <= t1 <= a1max and
                a2min <= t2 <= a2max and
                a3min <= t3 <= a3max):
                valid_deg.append((t1, t2, t3))

        # Convert to radians and normalize (this matches the original API)
        sols_rad = []
        for t1d, t2d, t3d in valid_deg:
            sols_rad.append((
                self._normalize_rad(math.radians(t1d)),
                self._normalize_rad(math.radians(t2d)),
                self._normalize_rad(math.radians(t3d)),
            ))

        return sols_rad

    # ------------------------------------------------------------------
    # θ4, θ5, θ6
    # ------------------------------------------------------------------

    def get_theta4_5_6(self, R_target, t1_deg, t2_deg, t3_deg, debug=False):
        """Solve wrist angles."""

        dh = [
            (0,            0,   0,   180),
            (t1_deg,     -645, 330,   90),
            (t2_deg,       0, 1150,    0),
            (t3_deg - 90,  0,  115,   90),
            (0,            0,   0,     0)
        ]

        T03 = np.eye(4, dtype=float)
        for (th, d, a, al) in dh:
            T03 = T03 @ self._dh_transformation_deg(th, d, a, al)

        R03 = T03[:3, :3]

        Ry_corr = np.array([
            [-1, 0, 0],
            [ 0, 1, 0],
            [ 0, 0,-1]
        ], dtype=float)

        R6_3 = R03.T @ R_target @ Ry_corr.T

        zero_tol = 1e-10
        one_tol  = 1e-8
        R6_3[np.abs(R6_3) < zero_tol] = 0.0
        close = np.abs(np.abs(R6_3) - 1.0) < one_tol
        R6_3[close] = np.sign(R6_3[close]) * 1.0

        if debug:
            print("\nSanitized R6_3:")
            print(R6_3)

        solutions = []

        sin_t5 = math.hypot(R6_3[0, 2], R6_3[1, 2])
        cos_t5 = R6_3[2, 2]

        # Singularity: θ5 ≈ 0
        if sin_t5 < 1e-6:
            theta5 = math.atan2(sin_t5, cos_t5)
            theta4 = 0.0
            theta6 = math.atan2(R6_3[1, 0], R6_3[0, 0])

            t4 = self._norm_deg_pref_plus180(math.degrees(theta4))
            t5 = self._norm_deg_pref_plus180(math.degrees(theta5))
            t6 = self._norm_deg_pref_plus180(math.degrees(theta6))

            if (self._in_limit_deg(t4, *self.joint_limits_deg[3]) and
                self._in_limit_deg(t5, *self.joint_limits_deg[4]) and
                self._in_limit_deg(t6, *self.joint_limits_deg[5])):
                solutions.append((t4, t5, t6))

            return solutions

        # Normal case
        for flip in [1, -1]:
            theta5 = math.atan2(flip * sin_t5, cos_t5)

            if theta5 >= 0:
                theta4_base = math.atan2(R6_3[1, 2], R6_3[0, 2])
                theta6_base = math.atan2(R6_3[2, 1], -R6_3[2, 0])
            else:
                theta4_base = math.atan2(-R6_3[1, 2], -R6_3[0, 2])
                theta6_base = math.atan2(-R6_3[2, 1], R6_3[2, 0])

            theta5_deg = math.degrees(theta5)

            theta4_variants = []
            theta6_variants = []

            for offset in [0, 360, -360, 720, -720]:
                t4 = math.degrees(theta4_base) + offset
                if self._in_limit_deg(t4, *self.joint_limits_deg[3]):
                    theta4_variants.append(t4)

                t6 = math.degrees(theta6_base) + offset
                if self._in_limit_deg(t6, *self.joint_limits_deg[5]):
                    theta6_variants.append(t6)

            for t4 in theta4_variants:
                for t6 in theta6_variants:
                    if (self._in_limit_deg(t4, *self.joint_limits_deg[3]) and
                        self._in_limit_deg(theta5_deg, *self.joint_limits_deg[4]) and
                        self._in_limit_deg(t6, *self.joint_limits_deg[5])):
                        solutions.append((t4, theta5_deg, t6))

        unique = []
        tol = 0.1
        for s in solutions:
            duplicate = False
            for u in unique:
                if (abs(u[0] - s[0]) < tol and
                    abs(u[1] - s[1]) < tol and
                    abs(u[2] - s[2]) < tol):
                    duplicate = True
                    break
            if not duplicate:
                unique.append(s)

        return unique

    # ------------------------------------------------------------------
    # Main IK solver
    # ------------------------------------------------------------------

    def get_inv_kinematics(self, pos: SixDPos, debug=False) -> List[configuration]:
        """
        Return all joint configurations for a given TCP pose.
        """
        x, y, z, A, B, C = pos.get_position()

        A_deg = math.degrees(A)
        B_deg = math.degrees(B)
        C_deg = math.degrees(C)

        # roll = C, pitch = B, yaw = A
        R_target = self.rpy_to_rot(C_deg, B_deg, A_deg)

        # --- Build and print homogeneous transform T ---
        T = np.eye(4, dtype=float)
        T[:3, :3] = R_target
        T[:3, 3] = [x, y, z]

        T_print = T.copy()
        T_print[np.abs(T_print) < 1e-5] = 0.0   # <<< kill tiny noise

        print("\n=====  Homogeneous Transform T (from pose) m =====")
        print(T_print)
        print("=================================================\n")
        # ------------------------------------------------

        wx, wy, wz = self._compute_wrist_center(x, y, z, R_target)
        sols123 = self.solve_theta123(wx, wy, wz)

        configs = []
        seen = set()

        for (t1r, t2r, t3r) in sols123:
            t1d = math.degrees(t1r)
            t2d = math.degrees(t2r)
            t3d = math.degrees(t3r)

            t1_candidates = [t1d]
            for offset in [360, -360]:
                t1_variant = t1d + offset
                if self._in_limit_deg(t1_variant, *self.joint_limits_deg[0]):
                    t1_candidates.append(t1_variant)

            for t1d_variant in t1_candidates:
                if not (self._in_limit_deg(t1d_variant, *self.joint_limits_deg[0]) and
                        self._in_limit_deg(t2d, *self.joint_limits_deg[1]) and
                        self._in_limit_deg(t3d, *self.joint_limits_deg[2])):
                    continue

                wrist = self.get_theta4_5_6(R_target, t1d_variant, t2d, t3d, debug)

                for (t4d, t5d, t6d) in wrist:
                    key = (round(t1d_variant, 6), round(t2d, 6), round(t3d, 6),
                           round(t4d, 6), round(t5d, 6), round(t6d, 6))
                    if key in seen:
                        continue
                    seen.add(key)

                    cfg = configuration([
                        math.radians(t1d_variant),
                        math.radians(t2d),
                        math.radians(t3d),
                        math.radians(t4d),
                        math.radians(t5d),
                        math.radians(t6d)
                    ])
                    configs.append(cfg)

        print("\n" + "=" * 80)
        print(f"INVERSE KINEMATICS: FOUND {len(configs)} SOLUTIONS")
        print("=" * 80)

        for idx, cfg in enumerate(configs, 1):
            t1 = math.degrees(cfg[0])
            t2 = math.degrees(cfg[1])
            t3 = math.degrees(cfg[2])
            t4 = math.degrees(cfg[3])
            t5 = math.degrees(cfg[4])
            t6 = math.degrees(cfg[5])

            print(
                f"{idx:2d}:  "
                f"θ1={t1:>8.4f}° ,  "
                f"θ2={t2:>8.4f}° ,  "
                f"θ3={t3:>8.4f}° ,  "
                f"θ4={t4:>8.4f}° ,  "
                f"θ5={t5:>8.4f}° ,  "
                f"θ6={t6:>8.4f}°"
            )

        print("=" * 80 + "\n")

        return configs
