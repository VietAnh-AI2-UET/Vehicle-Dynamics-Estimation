"""Offline M9 scoring only. Never imported by vde or passed to its pipeline.

Reference provenance is a producer assertion to audit independently. Fixture
metrics are diagnostic and can never close integrated AC-09 acceptance.
"""

from math import isclose, isfinite, sqrt


def score_driver(outputs, references, manifest):
    if references is None or manifest is None:
        return dict(status="not_evaluable", reason="no_independent_reference", acceptance="not_evaluable")
    if (manifest.get("schema") != "VDE_DRIVER_REFERENCE_V1" or manifest.get("role") != "scoring_only"
            or manifest.get("source_kind") not in ("independent_plant_driver", "arithmetic_fixture")):
        raise ValueError("declared scoring-only reference provenance required")
    if len(outputs) < 2 or len(outputs) != len(references):
        raise ValueError("matching output/reference coverage required; no interpolation")
    events = manifest.get("events", [])
    if not events or events[0].get("state") is not False:
        raise ValueError("independent event schedule starting hands-off required")
    for i, event in enumerate(events):
        if (type(event.get("state")) is not bool or type(event.get("t")) not in (int, float)
                or not isfinite(event["t"]) or (i and event["t"] <= events[i - 1]["t"])
                or (i and event["state"] == events[i - 1]["state"])):
            raise ValueError("strict chronological ON/OFF events required")
    times, states, known, squared = [], [], [], []
    unknown_frames = 0
    event_index = 0
    for index, (output, reference) in enumerate(zip(outputs, references)):
        t = output["t"]
        if (output.get("schema") != "VDE_MEMBER_B_OUTPUT_V1" or type(t) not in (int, float)
                or not isfinite(t) or (times and not isclose(t-times[-1], .01, rel_tol=0., abs_tol=1e-9))
                or not isclose(t, reference["t"], rel_tol=0., abs_tol=1e-9)
                or output["clock_id"] != manifest["clock_id"]
                or output["frame_id"]["session_id"] != manifest["session_id"]):
            raise ValueError("reference/output time or identity mismatch")
        if t < events[0]["t"]:
            raise ValueError("event schedule does not cover the output")
        while event_index + 1 < len(events) and events[event_index + 1]["t"] <= t + 1e-12:
            event_index += 1
        if type(reference["hands_on_ref"]) is not bool or reference["hands_on_ref"] != events[event_index]["state"]:
            raise ValueError("reference state disagrees with independent events")
        value = reference["T_driver_ref"]
        if type(value) not in (int, float) or not isfinite(value):
            raise ValueError("finite independent torque reference required")
        driver = output["driver"]
        available = driver["valid"] is True and type(driver["hands_on"]) is bool
        if driver["valid"] is True:
            if type(driver["torque_nm"]) not in (int, float) or not isfinite(driver["torque_nm"]):
                raise ValueError("valid output torque must be finite")
            squared.append((driver["torque_nm"] - value) ** 2)
        if not available:
            unknown_frames += 1
        times.append(t)
        states.append(reference["hands_on_ref"])
        known.append(available)
    if events[-1]["t"] > times[-1]:
        raise ValueError("event schedule extends beyond scored output")
    if any(not isclose((event["t"] - times[0]) / .01,
                       round((event["t"] - times[0]) / .01), rel_tol=0., abs_tol=1e-7)
           for event in events):
        raise ValueError("events must align with the declared 10 ms scoring grid")
    off_duration = false_on_duration = unknown_duration = 0.
    for i in range(len(times) - 1):
        duration = times[i + 1] - times[i]
        if not known[i]:
            unknown_duration += duration
        if states[i] is False:
            off_duration += duration
            if known[i] and outputs[i]["driver"]["hands_on"] is True:
                false_on_duration += duration
    delays, missed, censored, preexisting = [], 0, 0, 0
    for index, event in enumerate(events):
        if event["state"] is False:
            continue
        start = event["t"]
        end = events[index + 1]["t"] if index + 1 < len(events) else times[-1]
        candidates = [i for i, t in enumerate(times) if start <= t < end]
        if not candidates:
            censored += 1
            continue
        first = candidates[0]
        preexisting += int(first > 0 and known[first - 1] and outputs[first - 1]["driver"]["hands_on"] is True)
        detection = next((times[i] - start for i in candidates
                          if known[i] and outputs[i]["driver"]["hands_on"] is True
                          and (i == 0 or not known[i - 1] or outputs[i - 1]["driver"]["hands_on"] is not True)), None)
        delays.append(detection)
        if detection is None:
            if end - start < .2 - 1e-12:
                censored += 1
            else:
                missed += 1
    rate = false_on_duration / off_duration if off_duration else None
    qualified = (manifest["source_kind"] == "independent_plant_driver" and off_duration > 0
                 and bool(delays) and censored == 0)
    passed = (qualified and missed == 0 and unknown_frames == 0
              and all(delay is not None and delay <= .2 + 1e-12 for delay in delays)
              and rate is not None and rate < .01 and not isclose(rate, .01, rel_tol=0., abs_tol=1e-12))
    return dict(status="scored", acceptance=("pass" if passed else "fail") if qualified else "not_evaluable",
                scope=manifest["source_kind"], delay_s=delays, missed_events=missed, censored_events=censored,
                preexisting_on_events=preexisting, false_on_duration_s=false_on_duration,
                reference_off_duration_s=off_duration, false_on_rate=rate, unknown_frames=unknown_frames,
                unknown_duration_s=unknown_duration, classified_coverage=1 - unknown_duration / (times[-1] - times[0]),
                torque_rmse_nm=sqrt(sum(squared) / len(squared)) if squared else None)
