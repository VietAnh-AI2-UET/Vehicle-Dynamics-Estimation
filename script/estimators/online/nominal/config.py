"""Every tunable value of online (a), with its default and its effect."""

from dataclasses import dataclass

from ..common.config import tunable


@dataclass
class NominalOnlineConfig:
    """Tuning of the online (a) EKF. Defaults are first guesses, checked on simulator data only."""

    v_min: float = tunable(
        5.0, "Learn only at or above this speed. Below it the model is unreliable and k, i_s, delta_off are held. "
        "Higher: safer, but less data at low speed where i_s is easiest to learn.", "m/s")
    ay_max: float = tunable(
        4.0, "Learn only while |a_y| is at or below this. Above it the tyres leave their linear range and k would "
        "fall for the wrong reason. Higher: more data, more bias from non-linear tyres.", "m/s²")
    ay_min_shape: float = tunable(
        0.5, "k and i_s learn only while |a_y| is at or above this; below it only delta_off learns. Straight road "
        "says almost nothing about k and i_s, but road bank and noise would still drag them. Higher: k and i_s "
        "safer, learn from less data.", "m/s²")
    yaw_bias_from_standstill: bool = tunable(
        True, "Average the yaw rate while standing still and subtract it as the gyro offset. Off: give the offset "
        "from M2, or it ends up in delta_off.")
    standstill_v: float = tunable(0.1, "Speed below which the car counts as standing still (for the gyro offset).", "m/s")
    k_tbar: float = tunable(
        0.0, "Torsion-bar stiffness. When > 0, the steering angle is corrected by the bar twist: "
        "angle − T_sens / k_tbar, because the angle sensor sits on the wheel side of the bar while the road "
        "wheels follow the column side. 0 = off. Matters when the driver holds the wheel (≈ −10 % on k in the "
        "simulator's lane_keep).", "Nm/rad")
    k_min: float = tunable(0.5, "Lowest allowed tyre-grip scale k. Stops a bad stretch of data from collapsing grip.")
    k_max: float = tunable(2.0, "Highest allowed tyre-grip scale k.")
    i_s_band: float = tunable(
        0.5, "i_s may move at most this fraction away from the measured i_s0 (0.5 = ±50 %). Lower: safer, but a "
        "wrong i_s0 can no longer be fully corrected.")
    delta_off_max: float = tunable(0.1, "Largest allowed steering-angle offset, either side.", "rad")
    use_ay: bool = tunable(
        False, "Also use lateral acceleration as a second measurement. Helps separate k from i_s, but a_y carries "
        "road bank and sensor offset that the model does not know about.")
    sigma_r: float = tunable(
        0.01, "Trust in the yaw-rate measurement (std). Lower: parameters react faster to yaw-rate error, and to "
        "noise and model error too.", "rad/s")
    sigma_ay: float = tunable(0.3, "Trust in the lateral-acceleration measurement (std), only with use_ay.", "m/s²")
    q_vy: float = tunable(
        0.05, "How much vy may wander away from the model per second (std per √s). Absorbs model error. Higher: "
        "error is blamed on the state, parameters learn slower.", "m/s/√s")
    q_r: float = tunable(0.02, "Same as q_vy for yaw rate.", "rad/s/√s")
    q_k: float = tunable(
        0.002, "How fast k may change by itself (std per √s). Higher: tracks change faster, noisier estimate.", "1/√s")
    q_i_s: float = tunable(0.02, "How fast i_s may change by itself (std per √s).", "1/√s")
    q_delta_off: float = tunable(0.0002, "How fast delta_off may change by itself (std per √s).", "rad/√s")
    p0_vy: float = tunable(0.5, "Starting uncertainty of vy (std), also used at each segment start.", "m/s")
    p0_r: float = tunable(0.05, "Starting uncertainty of r (std), also used at each segment start.", "rad/s")
    p0_k: float = tunable(0.3, "Starting uncertainty of k (std). Higher: the first data moves k more.")
    p0_i_s: float = tunable(0.15, "Starting uncertainty of i_s as a fraction of i_s0 (std).")
    p0_delta_off: float = tunable(0.03, "Starting uncertainty of delta_off (std).", "rad")
    conv_rel_std: float = tunable(
        0.02, "Summary only: k and i_s count as converged once std / value stays below this.")
    conv_std_delta_off: float = tunable(
        0.002, "Summary only: delta_off counts as converged once its std stays below this.", "rad")
