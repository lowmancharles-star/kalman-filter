import numpy as np
def make_1d_truth(duration, dt, accel_profile, x0=0, v0=0):
    t = np.arange(0, duration, dt)
    v = np.zeros_like(t)
    x = np.zeros_like(t)
    #Create Arrays for position and velocity
    x[0] = x0
    v[0] = v0
    #Set initial conditions
    for i in range(1, len(t)):
        a = accel_profile(t[i-1])
        v[i] = v[i-1] + a * dt
        x[i] = x[i-1] + v[i-1] * dt + 0.5 * a * dt**2
    return t, x, v

def add_noise(signal, sigma, seed):
    rng = np.random.default_rng(seed)
    return signal + rng.normal(0, sigma, len(signal))

if __name__ == "__main__":
    t, x, v = make_1d_truth(10,0.1, lambda t:0.0, v0=2.0)
    #Get outputs from make_1d_truth
    noisy = add_noise(x, 2, 60)
    #Get outputs from add_noise, defines seed and noise level
    print(np.std(noisy - x))