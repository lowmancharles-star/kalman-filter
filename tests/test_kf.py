import numpy as np
from fusion.kf import KalmanFilter
from fusion.sim import make_1d_truth, add_noise


def run_cv_filter(z, dt, sigma, q):
    F = np.array([[1, dt], [0, 1]])
    H = np.array([[1, 0]])
    Q = q * np.array([[dt**4 / 4, dt**3 / 2], [dt**3 / 2, dt**2]])
    R = np.array([[sigma**2]])
    kf = KalmanFilter(F, H, Q, R, np.array([[z[0]], [0.0]]), np.diag([sigma**2, 100.0]))
    est = np.zeros(len(z))
    for i in range(len(z)):
        if i > 0:
            kf.predict()
        kf.update(np.array([[z[i]]]))
        est[i] = kf.x[0, 0]
    return est, kf


def test_filter_beats_raw_measurements():
    dt, sigma = 0.1, 2.0
    t, x, v = make_1d_truth(30, dt, lambda t: 0.0, v0=2.0)
    z = add_noise(x, sigma, 1)
    est, kf = run_cv_filter(z, dt, sigma, q=0.01)
    # skip the first few seconds while the filter converges
    raw_rmse = np.sqrt(np.mean((z[50:] - x[50:]) ** 2))
    kf_rmse = np.sqrt(np.mean((est[50:] - x[50:]) ** 2))
    assert kf_rmse < 0.5 * raw_rmse
    assert np.isclose(kf.x[1, 0], 2.0, atol=0.3)


def test_covariance_stays_symmetric_positive_definite():
    z = add_noise(np.zeros(200), 1.0, 2)
    _, kf = run_cv_filter(z, 0.1, 1.0, q=0.1)
    assert np.allclose(kf.P, kf.P.T)
    assert np.all(np.linalg.eigvalsh(kf.P) > 0)
