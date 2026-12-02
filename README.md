# Kalman Filter from Scratch

A from-scratch implementation of the Kalman filter family for state estimation in robotics: no filtering libraries, just linear algebra.

## Goals

- [x] Linear Kalman Filter (predict / update) for a constant-velocity model
- [x] Simulated noisy sensor data and ground truth for evaluation
- [ ] Extended Kalman Filter (EKF) for nonlinear motion and measurement models
- [ ] Sensor fusion (e.g. IMU + GPS / wheel odometry)
- [ ] Unscented Kalman Filter (UKF)
- [ ] Visualizations of estimates vs. ground truth, with covariance ellipses
- [ ] Unit tests and error metrics (RMSE, NEES)

## Background

The Kalman filter estimates the state of a dynamic system from noisy measurements by alternating two steps:

1. **Predict**: propagate the state and its uncertainty forward with the motion model.
   `x̂⁻ = F x̂ + B u`, `P⁻ = F P Fᵀ + Q`
2. **Update**: correct the prediction using a new measurement.
   `K = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹`, `x̂ = x̂⁻ + K (z − H x̂⁻)`, `P = (I − K H) P⁻`

## 1D example

A constant-velocity filter tracking a vehicle that accelerates at 0.5 m/s² for 10 s and then cruises, with 2 m GNSS position noise:

![1D Kalman filter: position estimate and error vs. GNSS](figures/kf_1d.png)

## Running it

```bash
python -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
pytest
python scripts/m1_1d.py
```

## Status

🚧 Work in progress.
