"""Tests for the hybrid bench clock mapping. No device or network required."""
from pathlib import Path


def test_remote_minus_agent_sign_and_precision(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    from hybrid_evaluation_clock import estimate
    for offset in (-15_000_000, 25_000_000):
        samples = [(t - d, t + offset, t, t + d) for t, d in
                   [(100_000_000, 5_000_000), (110_000_000, 1_000_000), (120_000_000, 2_000_000)]]
        wall, steady, correction, error = estimate(samples)
        assert wall - correction == steady == 120_000
        assert error == 1000


def test_reject_ambiguous_or_discontinuous_measurement(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    from hybrid_evaluation_clock import estimate
    good = (100_000_000, 110_000_000, 1, 101_000_000)
    assert estimate([good]) is None
    assert estimate([good, good, (102_000_000, 115_000_000, 2, 103_000_000)]) is None
    assert estimate([(100_000_000, 110_000_000, 1, 110_000_000)] * 3) is None
    assert estimate([(100_000_000, 110_000_000, 1, 99_000_000)] * 3) is None
