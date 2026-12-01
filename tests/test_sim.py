import numpy as np
from fusion.sim import make_1d_truth, add_noise
def test_const_velocity():
    t, x, v = make_1d_truth(10,0.1, lambda t:0.0, v0=2.0)
    assert np.isclose(x[-1],2*t[-1])
    #ensures constant velocity is correct at final time step
def test_seed():
    noise1 = add_noise(np.zeros(100), 1, 45)
    noise2 = add_noise(np.zeros(100), 1, 45)
    noise3 = add_noise(np.zeros(100), 1, 46)
    assert np.array_equal(noise1, noise2)
    assert not np.array_equal(noise1, noise3)
