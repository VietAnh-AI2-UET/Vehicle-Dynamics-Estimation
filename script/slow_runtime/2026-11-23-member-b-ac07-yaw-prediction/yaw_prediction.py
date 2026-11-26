"""Compare blind future-cycle yaw predictions before judging stiffness proposals."""

import argparse
from collections import Counter, defaultdict
import csv
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
CONFIRM = HERE.parent / '2026-11-23-member-b-ac07-nominal-confirm'
TRANSFER = HERE.parent / '2026-11-23-member-b-ac07-rho-transfer'
sys.path[:0] = [str(CONFIRM), str(TRANSFER)]
from capture_new import PREVIOUS, joint, paired, prior
from confirmation import read_decisions
from rho_transfer import harmonic_response


def tick(time):
    return round(time/prior.PERIOD)


def affine_cycle_bounds(t, protocol):
    origin = tick(protocol['steering_origin_s'])
    period = tick(protocol['period_s'])
    # All archived cycle starts are even 100 Hz ticks and carry new 50 Hz speed.
    assert origin % 2 == period % 2 == 0
    cycle = max(protocol['settling_cycles'], (tick(t)-origin)//period + 1)
    start = origin + cycle * period
    assert start > tick(t)
    return cycle, start, start + period


def models_from_trace(path, mode, kind, audits=None):
    rows = prior.table(path)
    out = []
    accepted = {} if audits is None else {r['t']: r for r in audits if r['mode'] == mode and r['action'] == 'confirmed'}
    for before, row in zip(rows, rows[1:]):
        t = float(row['t'])
        expected = 'nominal_triple' if audits is None else 'nominal_confirmed'
        if row[mode+'_updated'] != 'True' or row[mode+'_reason'] != expected:
            continue
        assert row['gate_open'] == row['state_qualified'] == row['upstream_M6_locked'] == 'True'
        assert row['m3_parameter_version'] == '0'
        if audits is not None:
            assert accepted[t]['proposal_t'] < accepted[t]['witness_start'] <= t
        anchor = float(row[mode+'_rho'])
        assert float(before[mode+'_rho']) == anchor

        def parameters(snapshot):
            return [float(snapshot[mode+'_'+key]) for key in ('Cf_m', 'Cr_m', 'K_us')]

        out.append(dict(kind=kind, t=t, oldest_support=float(row[mode+'_support_begin']),
                        held=parameters(before), candidate=parameters(row), rho=anchor,
                        packet_sha256=row['packet_sha256']))
    if audits is not None:
        assert len(out) == len(accepted)
    return out


def raw_support(source, ego, nominated):
    runtime = prior.read_json(source/'runtime.json')
    assert runtime['trace_sha256'] == prior.link.sha(source/'trace.csv')
    assert runtime['ego_sha256'] == prior.link.sha(ego)
    nominal = prior.NominalVehicleParameters(**runtime['nominal'])
    stamps = {r['t'] for r in nominated}
    attempts = [item for item in joint.base.read_fits(source) if item['window']['end_t'] in stamps]
    assert len(attempts) == len(stamps)
    packets = joint.base.load_sources(source, attempts, prior.table(source/'trace.csv'))
    for attempt in attempts:
        joint.base.validate_window(attempt['window'], packets, nominal)
    evidence = packets[min(stamps)]
    raw = [item.sample for item in prior.read_inputs(ego, evidence.frame_id.session_id, evidence.coordinate_contract)]
    return nominal, packets, raw


def observed_cycle(raw, start, end, frequencies, nominal, protocol):
    if end > len(raw):
        return None, 'incomplete_later_cycle'
    block = raw[start:end]
    t = np.asarray([r.raw.t for r in block])
    if not np.allclose(t, np.arange(start, end)*prior.PERIOD, atol=1e-9, rtol=0):
        return None, 'invalid_source_grid'
    yaw, steer, speed, earliest = [], [], [], t[0]
    c = joint.CONFIG
    for sample in block:
        now = sample.raw.t
        r, angle, v = sample.raw.ego.r, sample.steering_wheel_angle, sample.raw.ego.v
        if (not (r.valid and angle.valid and v.valid) or r.source_t != now or angle.source_t != now
                or not 0 <= now-v.source_t <= c.source_max_age_s + 1e-9 or v.value < c.min_speed_mps
                or abs(r.value) > c.max_wheel_yaw_radps or abs(angle.value/nominal.steering_ratio) > c.max_road_steer_rad):
            return None, 'invalid_raw_cycle'
        yaw.append(r.value)
        steer.append(angle.value/nominal.steering_ratio)
        speed.append(v.value)
        earliest = min(earliest, v.source_t)
    if np.ptp(speed) > c.max_speed_span_mps:
        return None, 'speed_not_quasi_constant'
    try:
        measured, amplitude = harmonic_response(yaw, steer, t-t[0], frequencies)
    except ValueError:
        return None, 'unresolved_cycle_tones'
    if np.min(amplitude) < protocol['min_road_steer_amplitude_rad'] or np.min(abs(measured)) < 1e-6:
        return None, 'unresolved_cycle_tones'
    return dict(measured=measured, amplitude=amplitude, earliest=earliest, t_end=t[-1],
                v_min=min(speed), v_max=max(speed)), 'ok'


def predicted_gain(parameters, rho, speed, nominal, frequencies):
    n = joint.base.with_rho(nominal, rho)
    a1, a0, b1, b0 = joint.base.bicycle_coefficients(parameters[:2], speed, n)
    s = 2j * np.pi * np.asarray(frequencies)
    return (b1*s + b0)/(s*s+a1*s+a0)


def predictive_errors(predicted, measured):
    ratio = predicted / measured
    complex_pct = 100 * abs(ratio-1)
    return dict(gain_error_pct=(100*(abs(ratio)-1)).tolist(), phase_error_deg=np.angle(ratio, deg=True).tolist(),
                complex_error_pct=complex_pct.tolist(), rms_complex_pct=float(np.sqrt(np.mean(complex_pct**2))))


def extract(seed, source, causal, confirmed, protocol):
    frozen = prior.read_json(causal/'sealed.json')
    assert prior.link.sha(causal/'trace.csv') == frozen['trace']
    nominated = models_from_trace(causal/'trace.csv', 'causal', 'nominal_proposal')
    if confirmed is not None:
        sealed = prior.read_json(confirmed/'sealed.json')
        assert sealed['causal_source'] == frozen['trace']
        assert sealed['trace'] == prior.link.sha(confirmed/'trace.csv')
        assert sealed['decisions'] == prior.link.sha(confirmed/'confirmation.jsonl.gz')
        nominated += models_from_trace(confirmed/'trace.csv', 'strict', 'released_confirmation',
                                      read_decisions(confirmed/'confirmation.jsonl.gz'))
    ego = Path(prior.read_json(source/'runtime.json')['dataset'])/'ac07_load300-ego.csv'
    nominal, packets, raw = raw_support(source, ego, nominated)
    seen, accepted, skips = {}, [], Counter()
    frequencies = protocol['frequencies_hz']
    for pair in nominated:
        t = pair['t']
        evidence = packets[t]
        assert evidence.m5.original_packet_sha256 == pair['packet_sha256']
        assert pair['rho'] == nominal.inertia_kgm2 / nominal.mass_kg
        cycle, start, end = affine_cycle_bounds(t, protocol)
        if cycle not in seen:
            seen[cycle] = observed_cycle(raw, start, end, frequencies, nominal, protocol)
        block, reason = seen[cycle]
        if block is None:
            skips[pair['kind'], reason] += 1
            continue
        speed = evidence.speed.value
        proof = evidence.sensors
        if (block['earliest'] <= t or not proof.valid_at(proof.binding, block['earliest'])
                or not proof.valid_at(proof.binding, block['t_end'])
                or max(abs(block['v_min']-speed), abs(block['v_max']-speed)) > joint.CONFIG.max_speed_span_mps):
            skips[pair['kind'], 'cycle_evidence_or_speed'] += 1
            continue
        held = predictive_errors(predicted_gain(pair['held'], pair['rho'], speed, nominal, frequencies), block['measured'])
        proposed = predictive_errors(predicted_gain(pair['candidate'], pair['rho'], speed, nominal, frequencies), block['measured'])
        accepted.append(dict(**pair, cycle=cycle, validation_source_t=[block['earliest'], block['t_end']],
                            frozen_speed_mps=speed, observed_gain=abs(block['measured']).tolist(),
                            observed_phase_deg=np.angle(block['measured'],deg=True).tolist(),
                            held_prediction=held, proposed_prediction=proposed,
                            improvement=held['rms_complex_pct']-proposed['rms_complex_pct']))
    return dict(seed=seed, eligible=accepted,
                skipped=[dict(kind=kind, reason=reason, count=n) for (kind,reason),n in sorted(skips.items())])


def label(result, event, band):
    truth = np.asarray(event['after'])
    out = []
    skipped = Counter()
    for row in result['eligible']:
        if min(row['oldest_support'], row['validation_source_t'][0]) < event['t']:
            skipped[row['kind']] += 1
            continue
        errors = 100 * (np.asarray([row['held'],row['candidate']])/truth-1)
        before, after = np.max(abs(errors),axis=1)<=band+1e-9
        transition = ('stable_safe' if after else 'stable_unsafe') if before==after else ('recovery' if after else 'harmful')
        out.append(dict(**row, safe=bool(after), transition=transition,
                        held_parameter_error_pct=errors[0].tolist(),
                        proposed_parameter_error_pct=errors[1].tolist(),
                        improves_abs_cr=bool(abs(errors[1,1]) < abs(errors[0,1]))))
    return dict(seed=result['seed'], rows=out,
                excluded_crossing_event=dict(skipped), skipped_frequency_blocks=result['skipped'])


def test_threshold(rows, threshold):
    buckets = defaultdict(list)
    counts = Counter()
    transitions = Counter()
    for row in rows:
        accept = row['improvement'] >= threshold
        safe = row['safe']
        buckets[safe, row['cycle']].append(accept if safe else not accept)
        counts[('safe_' if safe else 'unsafe_') + ('accepted' if accept else 'rejected')] += 1
        transitions[row['transition']+('_accepted' if accept else '_rejected')] += 1
    rates = [float(np.mean([np.mean(v) for (label, _),v in buckets.items() if label == target]))
             if any(label == target for label, _ in buckets) else None for target in (True,False)]
    return dict(counts=dict(counts), transitions=dict(transitions), safe_retention=rates[0],
                unsafe_rejection=rates[1], cycles=len({r['cycle'] for r in rows}),
                class_cycle_counts={str(t).lower():sum(label==t for label,_ in buckets) for t in (True,False)})


def train_threshold(development):
    scores = sorted({r['improvement'] for rows in development for r in rows})
    candidates = [scores[0]-1, *[(a+b)/2 for a,b in zip(scores,scores[1:])], scores[-1]+1, 0.]
    table = []
    for threshold in candidates:
        matches = [test_threshold(rows, threshold) for rows in development]
        safe, unsafe = [np.mean([m[key] for m in matches]) for key in ('safe_retention','unsafe_rejection')]
        table.append(dict(threshold=threshold, mean_balanced_accuracy=float((safe+unsafe)/2),
                          mean_safe_retention=float(safe), mean_unsafe_rejection=float(unsafe)))
    optimum = max(table,key=lambda x:(x['mean_balanced_accuracy'],x['mean_safe_retention'],-x['threshold']))
    return dict(selected=optimum, candidates=table)


def summary_row(result, criterion, protocol, kind):
    rows = [r for r in result['rows'] if r['kind']==kind]
    scores = test_threshold(rows, criterion)
    rates = (scores['safe_retention'], scores['unsafe_rejection'])
    agree = np.array([r['improvement']>0 for r in rows]) == [r['improves_abs_cr'] for r in rows]
    return dict(seed=result['seed'], kind=kind, n=len(rows), calibrated=scores,
                no_filter=test_threshold(rows,-np.inf), positive_improvement=test_threshold(rows,0.),
                sign_agrees_with_reduced_Cr_error=float(np.mean(agree)) if rows else None,
                passes=bool(None not in rates and rates[0]>=protocol['safe_retention_min']
                            and rates[1]>=protocol['unsafe_rejection_min']))


def write_feature_csv(output, labeled):
    with (output/'comparison.csv').open('x',encoding='utf-8',newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('seed','kind','t','validation_cycle','safe','transition','held_Cr_error_pct',
                         'proposed_Cr_error_pct','improvement_pp','held_complex_045','held_complex_110',
                         'held_complex_180','proposed_complex_045','proposed_complex_110','proposed_complex_180'))
        for result in labeled:
            for row in result['rows']:
                writer.writerow((result['seed'],row['kind'],row['t'],row['cycle'],row['safe'],row['transition'],
                                 row['held_parameter_error_pct'][1],row['proposed_parameter_error_pct'][1],
                                 row['improvement'],*row['held_prediction']['complex_error_pct'],
                                 *row['proposed_prediction']['complex_error_pct']))


def main(output):
    output.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    protocol = prior.read_json(HERE/'protocol.json')
    policy = protocol['plant_policy']
    arms = {}
    files = [Path(__file__),HERE/'protocol.json',TRANSFER/'rho_transfer.py',
             CONFIRM/'confirmation.py',joint.BASIS/'study.py']
    for seed in protocol['development_seeds']+protocol['held_out_seeds']:
        dev = seed in protocol['development_seeds']
        root = (PREVIOUS if dev else CONFIRM)/'run-verified'/f'seed-{seed}'/policy
        source, causal, confirmed = root/'source',root/'experimental',None if dev else root/'confirmed'
        arms[seed] = source,causal,confirmed
        files.extend((source/'runtime.json',source/'trace.csv',source/'packets.jsonl.gz',
                      source/'integral-fits.jsonl.gz',causal/'sealed.json',causal/'trace.csv'))
        if confirmed is not None:
            files.extend(confirmed/name for name in ('sealed.json','trace.csv','confirmation.jsonl.gz'))
    frozen = {str(p):prior.link.sha(p) for p in files}
    prior.write_json(output/'frozen.json',dict(protocol=protocol, hashes=frozen))
    with prior.estimation_guard():
        blind = {}
        for seed, (source,causal,confirmed) in arms.items():
            print('Blind raw prediction comparison',seed,flush=True)
            blind[seed] = extract(seed,source,causal,confirmed,protocol)
        prior.write_json(output/'blind-predictions.json',list(blind.values()))
    blind_hash = prior.link.sha(output/'blind-predictions.json')

    def score(seed):
        source = arms[seed][0]
        original = prior.read_json(source/'metrics.json')
        assert original['seed']==seed and original['policy']==policy
        assert original['runtime']['trace_sha256']==prior.link.sha(source/'trace.csv')
        return label(blind[seed],original['event'],10.)

    development = [score(seed) for seed in protocol['development_seeds']]
    threshold_fit = train_threshold([[r for r in item['rows'] if r['kind']=='nominal_proposal'] for item in development])
    prior.write_json(output/'trained-threshold.json',threshold_fit)
    rule_hash = prior.link.sha(output/'trained-threshold.json')
    threshold = threshold_fit['selected']['threshold']
    held_out = [score(seed) for seed in protocol['held_out_seeds']]
    result = [summary_row(item,threshold,protocol,'nominal_proposal') for item in held_out]
    audit = [summary_row(item,threshold,protocol,'released_confirmation') for item in held_out]
    assert prior.link.sha(output/'blind-predictions.json')==blind_hash
    assert prior.link.sha(output/'trained-threshold.json')==rule_hash
    assert all(prior.link.sha(Path(path))==digest for path,digest in frozen.items())
    assert snapshot==paired.workspace_snapshot()
    prior.write_json(output/'summary.json',dict(development=[
        summary_row(item,threshold,protocol,'nominal_proposal') for item in development],
        held_out=result, confirmation_audit=audit, supports_learner_change=all(item['passes'] for item in result),
        threshold=threshold, diagnostic_updates=0, UI_M6_locked=True,
        blind_prediction_sha256=blind_hash, frozen_threshold_sha256=rule_hash))
    labeled = development+held_out
    prior.write_json(output/'scored-candidates.json',labeled)
    write_feature_csv(output,labeled)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    main(parser.parse_args().output.resolve())
