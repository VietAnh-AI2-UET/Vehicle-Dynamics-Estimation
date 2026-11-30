"""Bias comparison, with explicit separation from the unchanged M3 outputs."""
import json

import numpy as np
import plotly.graph_objects as go
from dash import html
from plotly.subplots import make_subplots

from . import figures, simulation_view

CHANNELS = (('b_r', 'b_r_ref', 180 / np.pi, '°/s'),
            ('b_ax', 'b_ax_ref', 1., 'm/s²'), ('b_ay', 'b_ay_ref', 1., 'm/s²'))


def metrics(run, refs, key, ref, scale):
    values = run['research_biases']['values'][key]
    valid = np.isfinite(values)
    result = dict(coverage=100 * valid.mean(), rmse=None, common_rmse=None, baseline_rmse=None, common_n=0)
    if ref not in refs:
        return result
    matched = valid & np.isfinite(refs[ref])
    if matched.any():
        result['rmse'] = float(np.sqrt(np.mean((values[matched] - refs[ref][matched]) ** 2)) * scale)
    common = matched & np.isfinite(run[key])
    result['common_n'] = int(common.sum())
    if common.any():
        result['common_rmse'] = float(np.sqrt(np.mean((values[common] - refs[ref][common]) ** 2)) * scale)
        result['baseline_rmse'] = float(np.sqrt(np.mean((run[key][common] - refs[ref][common]) ** 2)) * scale)
    return result


def state_figures(run, refs):
    out = simulation_view.state_figures(run, refs)
    for i in (0, 1, 3):
        out[i].update_layout(title_text='M3 baseline: ' + out[i].layout.title.text)
    fig = make_subplots(rows=3, cols=1, shared_xaxes=True, vertical_spacing=.09)
    research = run['research_biases']
    for row, (key, ref, scale, unit) in enumerate(CHANNELS, 1):
        values = research['values'][key] * scale
        points = research['points'][key]
        std = np.array([np.sqrt(p.variance) * scale if p.variance is not None else np.nan for p in points])
        hover = [(p.quality, p.source_t, p.information_t, p.valid_until_t, p.reason,
                  p.updated, '; '.join(f'{k}={v}' for k, v in p.support), '; '.join(p.evidence)) for p in points]
        fig.add_trace(go.Scatter(x=run['t'], y=values - 2 * std, line=dict(width=0),
            hoverinfo='skip', showlegend=False, connectgaps=False), row=row, col=1)
        fig.add_trace(go.Scatter(x=run['t'], y=values + 2 * std, line=dict(width=0),
            fill='tonexty', fillcolor='rgba(67,198,193,.17)', name='Conditional ±2σ',
            hoverinfo='skip', showlegend=row == 1, connectgaps=False), row=row, col=1)
        fig.add_trace(go.Scatter(x=run['t'], y=values, name='Online bias research',
            line=dict(color='#43c6c1'), connectgaps=False, customdata=hover,
            hovertemplate='target=%{x:.3f}s<br>bias=%{y:.5f}<br>quality=%{customdata[0]}'
                '<br>source=%{customdata[1]}s; evidence t=%{customdata[2]}s'
                '<br>expires=%{customdata[3]}s; updated=%{customdata[5]}'
                '<br>%{customdata[4]}<br>support: %{customdata[6]}<br>%{customdata[7]}<extra></extra>',
            showlegend=row == 1), row=row, col=1)
        fig.add_trace(go.Scatter(x=run['t'], y=run[key] * scale, name='M3 baseline bias',
            line=dict(color='#b59cf6', dash='dot'), connectgaps=False, showlegend=row == 1), row=row, col=1)
        if ref in refs:
            fig.add_trace(go.Scatter(x=run['t'], y=refs[ref] * scale, name='GT / truth (scoring only)',
                line=dict(color='#ff9370', dash='dash'), connectgaps=False, showlegend=row == 1), row=row, col=1)
        prediction = np.array([p.quality == 'prediction' for p in points])
        fig.add_trace(go.Scatter(x=run['t'][prediction], y=values[prediction], name='Prediction',
            mode='markers', marker=dict(color='#e6b85c', size=2, opacity=.65), showlegend=row == 1), row=row, col=1)
        fig.update_yaxes(title_text=f'{key} ({unit})', row=row, col=1)
    fig.update_xaxes(title_text='Original target time (s); gaps = unavailable', row=3, col=1)
    fig.update_layout(**(figures._LOOK | dict(margin=dict(l=65, r=20, t=110, b=45),
        legend=dict(orientation='h', y=1.02, yanchor='bottom', font=dict(size=11)))),
        height=640, title=dict(text='Research biases · M3 baseline unchanged', y=.99, font=dict(size=14)))
    out[2] = fig
    return out


def _number(v):
    return f'{v:.5g}' if v is not None else '—'


def state_table(run, refs, tiers):
    research = run['research_biases']
    packet = research['last_packet']
    rows = []
    for key, ref, scale, unit in CHANNELS:
        p = research['points'][key][-1]
        m = metrics(run, refs, key, ref, scale)
        details = dict(frame_id=packet['frame_id'], m3_epoch=packet['m3_epoch'], clock_id=packet['clock_id'],
            support=p.support, evidence=p.evidence, acquisition=research['evidence'],
            uncertainty_scope=packet['uncertainty_scope'], applied_to_m3=False, learning_allowed=False,
            parameter_version=packet['parameter_version'], m6_locked=True, m6_updates=0)
        rows.append({'Parameter': key, 'Scope': 'Online research',
            'Estimate': _number(p.value * scale) if p.available else 'Unavailable',
            'Std (1σ)': _number(np.sqrt(p.variance) * scale) if p.available else '—', 'Unit': unit,
            'Quality': p.quality, 'Coverage %': f"{m['coverage']:.1f}", 'RMSE': _number(m['rmse']),
            **simulation_view.score(key, m['rmse'], unit, tiers.get(ref)),
            'Common RMSE': _number(m['common_rmse']), 'M3 common RMSE': _number(m['baseline_rmse']),
            'Common n': str(m['common_n']), 'Reference': tiers.get(ref, 'No reference'),
            'Target t': f"{packet['t']:.3f}", 'Source t': _number(p.source_t),
            'Information t': _number(p.information_t), 'Lease until': _number(p.valid_until_t),
            'Updated': str(p.updated), 'Reason': p.reason,
            'Evidence': html.Details([html.Summary('Contract / sources'),
                html.Pre(json.dumps(details, indent=2, ensure_ascii=False))])})
    for original in simulation_view.state_table(run, refs, tiers):
        row = dict.fromkeys(rows[0], '—')
        row.update(original)
        row['Scope'] = 'M3 baseline'
        rows.append(row)
    return rows


def notice(run, reference_notes=()):
    packet = run['research_biases']['last_packet']
    return ' '.join([
        f"Online bias comparison · IMU {run['profile'].imu_rate_hz} Hz · M6 LOCKED, 0 updates.",
        'Research b_r / b_ax / b_ay are NOT applied to M3: state, bank, grade and ay_corr remain M3 baseline outputs.',
        'Profile: reviewed M10 wheel law, track 1.6 m ±0.016 m, independent speed/wheel source noise, nominal Cf/Cr/Iz, bank-only IMU and grade-only AX projection.',
        'Unknown input/evidence stays unavailable. Hidden body roll or asymmetric wheel errors can still produce false bias.',
        'Bands are conditional ±2σ, not a validated 95% accuracy guarantee. Coverage includes whole-log warmup and predictions.',
        'RMSE uses exact GT timestamps; Common RMSE and M3 common RMSE use the same paired timestamps (Common n).',
        f"Current identity: {packet['frame_id']['session_id']}, sensor epoch {packet['frame_id']['sensor_epoch']}, M3 epoch {packet['m3_epoch']}, clock {packet['clock_id']}.",
        *reference_notes])
