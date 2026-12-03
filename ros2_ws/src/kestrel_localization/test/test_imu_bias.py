"""The gyro bias estimator converges to the true bias and only corrects once it has enough data."""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'scripts'))
from imu_bias_estimator import BiasEstimator  # noqa: E402, I100


def test_no_correction_before_enough_samples():
    est = BiasEstimator(min_samples=100)
    for _ in range(99):
        est.add_stationary(0.0, 0.0, 0.01)
    assert not est.ready
    assert est.correct(0.0, 0.0, 0.5) == (0.0, 0.0, 0.5)


def test_converges_to_bias_under_noise():
    rng = random.Random(0)
    est = BiasEstimator(min_samples=100)
    for _ in range(400):   # 4 s at 100 Hz, sigma 0.002 rad/s like the simulated IMU
        est.add_stationary(rng.gauss(0, 0.002), rng.gauss(0, 0.002), 0.0005 + rng.gauss(0, 0.002))
    assert abs(est.bias[2] - 0.0005) < 0.0002
    _, _, wz = est.correct(0.0, 0.0, 0.3005)
    assert abs(wz - 0.3) < 0.0002


def test_tracks_slow_bias_change():
    est = BiasEstimator(min_samples=10, window=200)
    for _ in range(1000):
        est.add_stationary(0.0, 0.0, 0.001)
    for _ in range(2000):
        est.add_stationary(0.0, 0.0, 0.003)   # warmed up: bias moved
    assert abs(est.bias[2] - 0.003) < 1e-4
