import numpy as np

from fusion.sim import add_noise, make_1d_truth


def test_constant_velocity_truth():
    t, x, v = make_1d_truth(10, 0.1, lambda t: 0.0, v0=2.0)
    assert np.allclose(v, 2.0)
    assert np.allclose(x, 2.0 * t)


def test_constant_acceleration_truth():
    t, x, v = make_1d_truth(5, 0.01, lambda t: 1.0)
    assert np.allclose(v, t)
    assert np.allclose(x, 0.5 * t**2)


def test_add_noise_is_reproducible():
    signal = np.zeros(1000)
    a = add_noise(signal, 2.0, seed=0)
    b = add_noise(signal, 2.0, seed=0)
    assert np.array_equal(a, b)
    assert abs(np.std(a) - 2.0) < 0.2
