import numpy as np
import matplotlib.pyplot as plt
from fusion.sim import make_1d_truth, add_noise
from fusion.kf import KalmanFilter
dt = 0.1  # Time step
duration = 60.0  # Total duration
sigma_gnss = 2
q = 0.25
seed = 60
F = np.array([[1, dt], [0, 1]])  # State transition matrix
H = np.array([[1, 0]])  # Observation matrix
Q = np.array([[q*dt**4/4, q*dt**3/2], [q*dt**3/2, q*dt**2]])  # Process noise covariance
R = np.array([[sigma_gnss**2]])  # Measurement noise covariance
t, x_true, v_true = make_1d_truth(duration, dt, lambda t:0.5 if t <10 else 0.0, v0=2.0)
z = add_noise(x_true, sigma_gnss, seed)
x0 = np.array([[z[0]], [0]])  # Initial state estimate
p0 = np.diag([sigma_gnss**2, 100])  # Initial estimate covariance
kf = KalmanFilter(F, H, Q, R, x0, p0)
x_est = np.zeros((len(t), 2))  # Array to store estimated states
sigma_est = np.zeros((len(t), 2))  # Array to store estimated standard deviations
for i in range(len(t)):
    if i > 0:  # x0 is already the estimate at t[0], so only predict between measurements
        kf.predict()
    kf.update(np.array([[z[i]]]))
    x_est[i] = kf.x.flatten()
    sigma_est[i] = np.sqrt(np.diag(kf.P))
print(x_est[-1],x_true[-1])

fig, (ax1, ax2) = plt.subplots(2,1,sharex=True)
ax1.plot(t,z,'.',markersize=2,label='GNSS')
ax1.plot(t,x_true,label='Truth')
ax1.plot(t,x_est[:,0],label='KF')
ax1.set_title('Position: Truth vs. GNSS vs. KF')
ax1.set_ylabel('Position (m)')
ax1.legend()
err = x_est[:,0]-x_true
ax2.plot(t, z-x_true,'.',markersize=2,label='GNSS error')
ax2.plot(t, err,label='KF error')
ax2.fill_between(t, -2*sigma_est[:,0], 2*sigma_est[:,0], alpha=0.3, label='+/- 2 sigma')
ax2.set_title('Position Error: Estimate - Truth')
ax2.set_xlabel('Time (s)')
ax2.set_ylabel('Error (m)')
ax2.legend(loc='upper right')
fig.suptitle('1D Constant Velocity Kalman Filter Example')
plt.savefig('figures/kf_1d.png', dpi=150)
plt.show()
