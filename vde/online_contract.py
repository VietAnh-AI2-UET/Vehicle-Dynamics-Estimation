"""Pure JSON-compatible packet codec; no file I/O, resampling or references.

All ego values are SI at CoG and steering is HANDWHEEL radians. Producers
retain original source_t/validity; an absent channel is absent, never zero.
The torque packet retains its own unit/sign/reference/availability declaration.
"""

from dataclasses import asdict

from .bias_feedback import FrameId, M2InputFrame
from .bias_removal import GateSample, Signal
from .driver_torque import TorqueDeclaration, TorqueFrame, TorqueInput
from .excitation_adapter import DeclaredLateralCorrection
from .excitation_gate import Correction
from .online_pipeline import OnlineFrame
from .state_pipeline import EgoSample


UNITS = dict(standstill="flag", v="m/s", r="rad/s", ax="m/s2", ay="m/s2", delta_sw="rad",
             v_fl="m/s", v_fr="m/s", v_rl="m/s", v_rr="m/s")
_FIELDS = {"schema", "frame_id", "m3_epoch", "t", "clock_id", "coordinate_contract",
           "units", "signals", "corrected_ay", "torque"}


def _signal(data):
    return None if data is None else Signal(**data)


def frame_from_dict(data):
    if (not isinstance(data, dict) or set(data) != _FIELDS or data.get("schema") != "VDE_MEMBER_B_INPUT_V1"
            or data.get("units") != UNITS or not isinstance(data["signals"], dict)
            or not set(data["signals"]).issubset(UNITS)):
        raise ValueError("declared Member B input schema and SI units required; reference fields are forbidden")
    if type(data["m3_epoch"]) is not int or data["m3_epoch"] < 0:
        raise ValueError("nonnegative integer M3 epoch required")
    fid = FrameId(**data["frame_id"])
    signals = {name: _signal(data["signals"].get(name)) for name in UNITS}
    gate = GateSample(data["t"], signals["standstill"], signals["v"], signals["r"],
                      tuple(signals["v_" + wheel] for wheel in ("fl", "fr", "rl", "rr")))
    raw = M2InputFrame(fid, data["t"], data["coordinate_contract"], gate, signals["ax"], signals["ay"])
    corrected = data["corrected_ay"]
    if corrected is not None:
        corrected = dict(corrected)
        corrected["frame_id"] = FrameId(**corrected["frame_id"])
        corrected["signal"] = _signal(corrected["signal"])
        corrected["correction"] = Correction(**corrected["correction"])
        corrected = DeclaredLateralCorrection(**corrected)
    torque = data["torque"]
    if torque is not None:
        torque = dict(torque)
        if set(torque) != {"t", "clock_id", "T_sens", "T_EPS", "T_aligning"}:
            raise ValueError("declared torque fields required; ECU/reference torque is not an input")
        for name in ("T_sens", "T_EPS", "T_aligning"):
            item = torque[name]
            if item is not None:
                declaration = item["declaration"]
                torque[name] = TorqueInput(_signal(item["signal"]),
                                           None if declaration is None else TorqueDeclaration(**declaration),
                                           item["available_t"])
        torque = TorqueFrame(**torque)
    return OnlineFrame(EgoSample(raw, signals["delta_sw"], data["m3_epoch"]), data["clock_id"], corrected, torque)


def frame_to_dict(frame):
    raw = frame.ego.raw
    signals = dict(standstill=raw.ego.standstill, v=raw.ego.v, r=raw.ego.r,
                   ax=raw.ax, ay=raw.ay, delta_sw=frame.ego.steering_wheel_angle)
    wheels = raw.ego.wheels if raw.ego.wheels is not None else (None,) * 4
    signals.update(zip(("v_fl", "v_fr", "v_rl", "v_rr"), wheels))
    return dict(schema="VDE_MEMBER_B_INPUT_V1", frame_id=asdict(raw.frame_id), m3_epoch=frame.ego.m3_epoch,
                t=raw.t, clock_id=frame.clock_id, coordinate_contract=raw.coordinate_contract, units=dict(UNITS),
                signals={name: asdict(signal) if signal is not None else None for name, signal in signals.items()},
                corrected_ay=asdict(frame.corrected_ay) if frame.corrected_ay is not None else None,
                torque=asdict(frame.torque) if frame.torque is not None else None)
