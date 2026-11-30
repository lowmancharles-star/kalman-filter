# Kalman Filter from Scratch

A from-scratch implementation of the Kalman filter family for state estimation in robotics: no filtering libraries, just linear algebra.

## Goals

- [ ] Linear Kalman Filter (predict / update) for a constant-velocity model
- [ ] Simulated noisy sensor data and ground truth for evaluation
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

## Status

🚧 Work in progress.
