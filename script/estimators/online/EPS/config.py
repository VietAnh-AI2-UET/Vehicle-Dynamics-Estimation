"""Every tunable value of online (d), with its default and its effect."""

from dataclasses import dataclass

from ..common.config import tunable


@dataclass
class EpsOnlineConfig:
    """Tuning of the online (d) torque fit. Defaults are first guesses, checked on simulator data only."""

    t_max: float = tunable(
        10.0, "Largest torque the controller may command; normalises torque to u = T / t_max. Set per car. "
        "Changing it rescales K_lat and u_fr but not the fit quality.", "Nm")
    v_min: float = tunable(
        15.0, "Use a sample only at or above this speed. K_lat changes with speed, so mixing speeds blurs the "
        "fit. Lower: more data, blurrier line.", "m/s")
    t_sens_max: float = tunable(
        1.0, "Driver gate: drop a sample when |torsion-bar torque| is above this, because then the driver, not "
        "the command, explains the motion. Lower: cleaner data, fewer points.", "Nm")
    t_driver_max: float = tunable(
        1.0, "Driver gate: drop a sample when |ECU driver torque| is above this (only if the log has it).", "Nm")
    steer_rate_max: float = tunable(
        0.5, "Quasi-steady gate: drop a sample when the steering wheel turns faster than this. While it turns "
        "fast, column inertia, damping and delay dominate the torque, so u no longer maps to a_lat (the cloud "
        "becomes an ellipse). Lower: thinner cloud, fewer points.", "rad/s")
    lag: float = tunable(
        0.0, "Pair the torque from this long ago with today's lateral acceleration, to cover the delay from "
        "torque to cornering. Wrong value thickens the cloud and inflates u_fr.", "s")
    bucket_bounds: list = tunable(
        [-3.0, -1.5, -0.5, -0.3, 0.0, 0.3, 0.5, 1.5, 3.0],
        "Lateral-acceleration edges of the buckets (left/right × straight-ish/mild/medium/sharp). Samples outside "
        "the outer edges are dropped. Buckets stop straight driving from swamping the fit; the 1.5 edge stops one "
        "long steady curve from overwriting every sharp point. Every bucket must fill, so more buckets: later first "
        "fit.", "m/s²")
    bucket_max_points: int = tunable(
        4000, "Ring-buffer size per bucket; the oldest point is replaced. Too small and one long curve (a 60 s "
        "bend gives ~2200 points) replaces the whole bucket. Higher: steadier fit, slower to follow change.")
    bucket_min_points: int = tunable(
        100, "Each bucket needs at least this many points before a fit. Higher: safer fit, later first fit.")
    min_points_total: int = tunable(
        4000, "All buckets together need at least this many points before a fit (≈ 40 s of accepted data at "
        "100 Hz). Higher: safer fit, later first fit.")
    fit_period: float = tunable(1.0, "Refit at most this often. Lower: quicker updates, more CPU.", "s")
    friction_factor: float = tunable(
        1.5, "u_fr = this × spread of the cloud around the line (in u units). Higher: more friction feed-forward.")
    sanity_band: float = tunable(
        0.3, "Online K_lat and u_fr stay within ±this fraction of the offline values K_lat0, u_fr0.")
    u_scale: float = tunable(
        1.0, "u is multiplied by this before the TLS fit and divided back after. TLS assumes equal noise on both "
        "axes; raise it when u is much less noisy than a_lat (in their own units).")
