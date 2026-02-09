import math
from ...postypes.trajectory import trajectory
from ...postypes.configuration import configuration


class Ptp:
    """
    Point-to-Point (PTP) path planner.
    """

    # Interpolation time
    T_IPO = 0.005

    # KUKA maximum velocities (deg/s)
    VEL_MAX_DEG = [120.0, 115.0, 120.0, 190.0, 180.0, 260.0]

    # KUKA constant acceleration (deg/s²)
    ACC_MAX_DEG = [500.0] * 6

    PRINT_SAMPLES = False

    def __init__(self, sync: bool = False):
        self.sync = sync

        # limits Conversion to radians
        self.vel_max = [math.radians(v) for v in self.VEL_MAX_DEG]
        self.acc_max = [math.radians(a) for a in self.ACC_MAX_DEG]


    # Round to nearest IPO 

    def _round_to_ipo(self, t: float) -> float:
        if t <= 0.0:
            return 0.0
        return round(t / self.T_IPO) * self.T_IPO


    # Continuous profile classification + time

    def _continuous_profile(self, s: float, v_m: float, b_m: float):
        if s <= 1e-12:
            return {"triangular": True, "v_m": 0.0, "t_b": 0.0, "t_v": 0.0, "t_e": 0.0}

        #  Trapezoidal profile:
        t_b = v_m / b_m
        # symmetric trapezoid:
        t_v = (s / v_m) - (v_m / b_m)

        if t_v <= 0.0:
            # Triangular
            v_peak = math.sqrt(s * b_m)
            t_b = v_peak / b_m
            t_v = 0.0
            t_e = 2.0 * t_b
            return {"triangular": True, "v_m": v_peak, "t_b": t_b, "t_v": t_v, "t_e": t_e}

        # Trapezoidal
        t_e = 2.0 * t_b + t_v
        return {"triangular": False, "v_m": v_m, "t_b": t_b, "t_v": t_v, "t_e": t_e}


    # IPO rounding for a trapezoid/triangle

    def _apply_ipo_rounding(self, s: float, v_m: float, b_m: float, prof: dict):
        if s <= 1e-12:
            return {"triangular": True, "v_m": 0.0, "t_b": 0.0, "t_v": 0.0, "t_e": 0.0}

        if prof["triangular"]:
            # Rounding acceleration time
            t_b_r = self._round_to_ipo(prof["t_b"])
            # Effective peak velocity
            v_eff = b_m * t_b_r
            t_v_r = 0.0
            t_e_r = 2.0 * t_b_r

            return {"triangular": True, "v_m": v_eff, "t_b": t_b_r, "t_v": t_v_r, "t_e": t_e_r}

        # Trapezoid
        # Round acceleration time
        t_b_r = self._round_to_ipo(prof["t_b"])
        # Calculate cruise velocity after rounding 
        v_eff = b_m * t_b_r

        # Moving tb if zero
        if v_eff <= 1e-12 and s > 1e-12:
            t_b_r = self.T_IPO
            v_eff = b_m * t_b_r

        # Compute continuous cruise time:
        # For symmetric trapezoid:
        t_v_cont = (s / v_eff) - (v_eff / b_m)

        # For negative
        if t_v_cont <= 0.0:
            v_peak = math.sqrt(s * b_m)
            t_b = v_peak / b_m
            t_b_r = self._round_to_ipo(t_b)
            v_eff = b_m * t_b_r
            return {"triangular": True, "v_m": v_eff, "t_b": t_b_r, "t_v": 0.0, "t_e": 2.0 * t_b_r}

        t_v_r = self._round_to_ipo(t_v_cont)
        if t_v_r < 0.0:
            t_v_r = 0.0

        t_e_r = 2.0 * t_b_r + t_v_r
        return {"triangular": False, "v_m": v_eff, "t_b": t_b_r, "t_v": t_v_r, "t_e": t_e_r}


    # Sync velocity computation

    def _compute_sync_velocity(self, s: float, b_m: float, t_e: float) -> float:
        if s <= 1e-12 or t_e <= 0.0:
            return 0.0
        A = 0.5 * b_m * t_e
        inside = A * A - s * b_m
        inside = max(inside, 0.0)
        v_sync = A - math.sqrt(inside)
        return max(v_sync, 0.0)


    def get_ptp_trajectory(self, start_cfg: configuration, end_cfg: configuration) -> trajectory:
        q_start = start_cfg.get_configuration()
        q_end = end_cfg.get_configuration()
        n = len(q_start)

        if n != len(q_end):
            raise ValueError("Start and end configurations must have same dimension")

        # Distances and direction
        s = [abs(q_end[i] - q_start[i]) for i in range(n)]
        direction = [1.0 if q_end[i] >= q_start[i] else -1.0 for i in range(n)]


        # Continuous ASYNC profiles:

        cont_profiles = []
        for i in range(n):
            prof = self._continuous_profile(s[i], self.vel_max[i], self.acc_max[i])
            cont_profiles.append(prof)
            print(
                f"Joint {i+1}: "
                f"{'TRI' if prof['triangular'] else 'TRAP'} | "
                f"v={prof['v_m']:.6f}, tb={prof['t_b']:.6f}, tv={prof['t_v']:.6f}, te={prof['t_e']:.6f}"
            )

        t_e_async_cont = max(p["t_e"] for p in cont_profiles)
        lead_idx = max(range(n), key=lambda j: cont_profiles[j]["t_e"]) if n > 0 else 0

        # If SYNC: compute reduced velocities for non-lead joints
        if self.sync:
            t_e_sync_cont = t_e_async_cont 
            for i in range(n):
                if i == lead_idx:
                    continue

                v_sync = self._compute_sync_velocity(s[i], self.acc_max[i], t_e_sync_cont)
                v_sync = min(v_sync, self.vel_max[i])

                prof = self._continuous_profile(s[i], v_sync, self.acc_max[i])
                cont_profiles[i] = prof
                print(
                    f"Joint {i+1}: v_sync={v_sync:.6f} => "
                    f"{'TRI' if prof['triangular'] else 'TRAP'} | "
                    f"tb={prof['t_b']:.6f}, tv={prof['t_v']:.6f}, te={prof['t_e']:.6f}"
                )
            print()


        # Apply IPO rounding of tb and tv (each joint)

        profiles = []
        for i in range(n):
            prof_r = self._apply_ipo_rounding(s[i], cont_profiles[i]["v_m"], self.acc_max[i], cont_profiles[i])
            profiles.append(prof_r)

            print(
                f"Joint {i+1}: "
                f"{'TRI' if prof_r['triangular'] else 'TRAP'} | "
                f"v_eff={prof_r['v_m']:.6f}, "
                f"tb*={prof_r['t_b']:.6f}, tv*={prof_r['t_v']:.6f}, te*={prof_r['t_e']:.6f}"
            )

        t_e_global = max(p["t_e"] for p in profiles)
        lead_idx_r = max(range(n), key=lambda j: profiles[j]["t_e"]) if n > 0 else 0

        print(f"\nRounded joint finish times: {[f'{p['t_e']:.6f}' for p in profiles]}")
        print(f"Rounded lead joint: {lead_idx_r+1} with te*={t_e_global:.6f}")

        t_e_global = math.ceil(t_e_global / self.T_IPO) * self.T_IPO
        n_steps = int(t_e_global / self.T_IPO)


  
        # Generate sample joint positions q(t)
        traj = trajectory()

        for k in range(n_steps + 1):
            t = k * self.T_IPO
            q_t = []

            if self.PRINT_SAMPLES:
                print(f"t={t:.4f}s")

            for i in range(n):
                pf = profiles[i]
                b = self.acc_max[i]
                v = pf["v_m"]
                tb = pf["t_b"]
                tv = pf["t_v"]
                te = pf["t_e"]
                s_total = s[i]

                # Piecewise s(t) for symmetric ramps
                if s_total <= 1e-12 or te <= 0.0:
                    s_t = 0.0
                else:
                    if t <= tb:
                        # accel
                        s_t = 0.5 * b * t * t
                    elif t <= tb + tv:
                        # cruise
                        s_acc = 0.5 * b * tb * tb
                        s_t = s_acc + v * (t - tb)
                    elif t <= te:
                        # decel (mirror)
                        # Remaining distance to go:
                        # During last tb seconds, distance removed is 0.5*b*(te-t)^2
                        s_t = s_total - 0.5 * b * (te - t) * (te - t)
                    else:
                        s_t = s_total

                q_val = q_start[i] + direction[i] * s_t
                q_t.append(q_val)

                if self.PRINT_SAMPLES:
                    print(f" J{i+1}: {q_val:.6f}")

            traj.add_configuration(configuration(q_t))
        return traj