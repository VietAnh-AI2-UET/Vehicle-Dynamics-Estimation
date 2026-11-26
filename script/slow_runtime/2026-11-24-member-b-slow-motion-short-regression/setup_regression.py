"""Read pinned calibration and archives for the acceptance replay."""

from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
SHORT=HERE.parent/'2026-11-24-member-b-slow-motion-short-confirm'
sys.path.insert(0,str(SHORT))
from capture_short import configuration as confirmation_plans, paired, prior


def configuration():
    plan=prior.read_json(HERE/'protocol.json')
    m6=(HERE/plan['m6_archive']).resolve()
    motion=(HERE/plan['motion_archive']).resolve()
    file=(HERE/plan['calibration_file']).resolve()
    anchors={file:plan['calibration_sha256'],m6/'summary.json':plan['m6_summary_sha256'],
             m6/'all-estimates-sealed.json':plan['m6_seals_sha256'],
             motion/'all-traces-sealed.json':plan['motion_seals_sha256']}
    assert all(prior.link.sha(k)==v for k,v in anchors.items())
    return plan,m6,motion,file
