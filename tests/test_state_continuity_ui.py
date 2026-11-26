"""Portable UI checks for the optional bounded-continuity runtime."""
import json

import pytest

from script.app import online
from script.app.simulation_online import run_simulation
from tests.test_online_runtime_release import portable, inputs
from vde.parameter_rls import CorneringRLS


@pytest.mark.parametrize('rate', (50, 100))
def test_continuity_UI_uses_live_runtime_and_preserves_lock(portable, monkeypatch, rate):
    def forbidden(*a, **kw): raise AssertionError('M6 must stay unconstructed')
    monkeypatch.setattr(CorneringRLS, '__init__', forbidden)
    out=online.run_online(**(inputs(portable)|dict(backend='continuous',imu_rate_hz=rate)))
    assert not out.error and [len(out.tabs[k].figures) for k in 'bce']==[4,4,3]
    assert '60 ms' in out.tabs['b'].notice and 'not independent evidence' in out.tabs['b'].notice
    assert 'M6 LOCKED' in out.tabs['c'].notice
    assert len(out.tabs['b'].rows)==11
    contract=out.tabs['b'].rows[0]['Contract'].children[1].children
    detail=json.loads(contract)
    assert detail['continuity']['monitor_is_independent_evidence'] is False
    assert detail['continuity']['max_prediction_s']==.06


def test_original_integrated_backend_remains_explicitly_available(portable):
    folder,nominal=portable
    old=run_simulation(folder/'portable-ego.csv',folder/'vehicle-measured.csv',nominal,'override',integrated=True)
    assert old['backend']=='integrated' and 'continuity' not in old['last_packet']
    assert old['last_packet']['bias_producer']['uncertainty_scope'].startswith('conditional_nominal')
