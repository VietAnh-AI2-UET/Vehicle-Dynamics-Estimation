"""Smoke test of the online evaluation on the simulator data (skipped when data/sim is absent, e.g. in CI)."""

from pathlib import Path

import pytest

from script.estimators.online.evaluate import run

SIM = Path("data/sim")


@pytest.mark.skipif(not (SIM / "lane_keep" / "lane_keep-ego.csv").exists(), reason="no simulator data")
def test_evaluation_runs_and_writes_report(tmp_path):
    written = run.run(SIM, tmp_path)
    names = {p.name for p in written}
    assert {"report.md", "nominal-scores.csv", "eps-results.csv", "nominal-main-trace.png", "eps-cloud.png"} <= names
    assert "## nominal-excitation" in (tmp_path / "report.md").read_text()
