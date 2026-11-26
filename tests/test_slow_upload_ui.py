import csv
from hashlib import sha256
from types import SimpleNamespace

import pytest
import numpy as np

from script.app.__main__ import create_app
from script.app.slow_upload_worker import verify_tilt
from script.sim.slow_inputs import write_companions
from script.app.online import _slow_figures, _slow_references, _slow_rows
from script.sim.writers import build_sim_truth
from script.sim.disturbance import Conditions
from script.sim.vehicle import State


def test_slow_scores_use_the_plant_at_the_estimate_timestamp():
    vehicle = SimpleNamespace(m=1650., Cf=80000., Cr=90000., lr=1.6, lf=1.2)
    t = np.arange(3.)
    states = [State(t=stamp, vx=15., vy=0.) for stamp in t]
    truth = build_sim_truth(states, [Conditions(), Conditions(Cf_scale=.9), Conditions(m_add=300)], vehicle)
    np.testing.assert_allclose(truth['Cf_m_ref'], [80000/1650, 72000/1650, 80000/1950])
    np.testing.assert_allclose(truth['Cr_m_ref'], [90000/1650, 90000/1650, 90000/1950])
    run = dict(t=t, gate=np.ones(3, dtype=bool), update_count=1, slow_uploaded=True,
               cf_m=truth['Cf_m_ref'], cr_m=truth['Cr_m_ref'], K_us=truth['K_us_ref'],
               sigma_cf=np.ones(3), sigma_cr=np.ones(3), first_applied_t=1., slow_gate_reasons={})
    static = dict(Cf0=80000, Cr0=90000, K_us=.00393)
    refs = _slow_references(run, truth, static, dict(m=1650))
    np.testing.assert_allclose(_slow_figures(run, refs)[1].data[1].y, truth['Cf_m_ref'])
    assert [row['Error %'] for row in _slow_rows(run, refs)[:3]] == ['0.0'] * 3
    assert _slow_references(run, {}, static, dict(m=1650)) == {}
    refs['Cf_m_ref'] = np.array([45., 44., np.nan])
    assert _slow_rows(run, refs)[0]['Tier'] == 'No reference'


def test_slow_tab_uses_uploads_and_native_plots():
    app = create_app()
    layout = app.server.test_client().get("/_dash-layout").data
    assert b"o-tilt-file" in layout
    assert b"c-plot-0" in layout and b"c-table" in layout
    assert b"c-slow-replay" not in layout and b"c-result-source" not in layout
    assert "/slow-replay" not in {rule.rule for rule in app.server.url_map.iter_rules()}


def test_generated_tilt_is_bound_to_ego_and_keeps_source_clock(tmp_path):
    ego = tmp_path / "test-ego.csv"
    ego.write_bytes(b"t,sensor\n0,1\n")
    states = [SimpleNamespace(t=i / 100) for i in range(5)]
    conditions = [SimpleNamespace(bank=.03) for _ in states]
    vehicle = SimpleNamespace(Cf=80000., Cr=90000., Iz=2800.)
    tilt, nominal = write_companions(ego, SimpleNamespace(seed=123), vehicle, states, conditions)
    with tilt.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 3
    assert [float(row["source_t"]) for row in rows] == [0., .02, .04]
    assert [float(row["arrive_t"]) for row in rows] == [.03, .05, .07]
    assert [float(row["valid_until_t"]) for row in rows] == [.06, .08, .10]
    verify_tilt(tilt, sha256(ego.read_bytes()).hexdigest())
    with pytest.raises(ValueError, match="không thuộc cùng lượt"):
        verify_tilt(tilt, "wrong-ego-hash")
    assert nominal.read_text(encoding="utf-8").splitlines()[1:] == ["Cf0,80000.0", "Cr0,90000.0", "Iz,2800.0"]
