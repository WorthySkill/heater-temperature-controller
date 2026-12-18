"""Simulate the Arduino control loop on the identified plant, and check stability."""
import numpy as np

KP, KI, TS = 1.0, 0.005, 0.1


def simulate(K, tau, dead, ambient, t0, setpoint, seconds, glitch=False, before=0.0):
    """The same arithmetic as HeaterControl.ino, with Kd = 0.

    glitch=True repeats the fault found in the logged run: every fifth sample read about 12.5 C,
    which gave the heater one 100 ms pulse. The final firmware removes it.
    before = heater duty just before the run starts (it still arrives during the dead time).
    """
    n, lag = int(seconds / TS), int(round(dead / TS))
    u, y = np.zeros(n), np.zeros(n)
    x, integral = t0 - ambient, 0.0
    for k in range(n):
        x += TS / tau * (K * (u[k - lag] if k >= lag else before) - x)
        y[k] = ambient + x
        e = setpoint(k * TS) - (12.5 if glitch and k % 5 == 0 else y[k])
        raw = KP * e + integral
        if e < -5:
            integral = max(0.0, integral - 0.2 * TS)
        elif e <= 5 and not (raw >= 100 and e > 0) and not (raw <= 0 and e < 0):
            integral = min(100.0, max(0.0, integral + KI * e * TS))
        u[k] = min(100.0, max(0.0, KP * e + integral))
    return np.arange(n) * TS, y, u


def routh(K, tau, dead, kp=KP, ki=KI):
    """Closed loop with the dead time as a first-order Pade term. Returns stability and poles."""
    a = [dead / 2 * tau, tau + dead / 2 - K * kp * dead / 2, 1 + K * (kp - ki * dead / 2), K * ki]
    return min(a) > 0 and a[1] * a[2] > a[0] * a[3], np.roots(a)


def largest_kp(K, tau, dead):
    kp = KP
    while routh(K, tau, dead, kp)[0]:
        kp += 0.01
    return kp


def step_metrics(t, y, at, start, target):
    s = t >= at
    t, y = t[s] - at, y[s]
    out = np.where(np.abs(y - target) > 0.5)[0]
    return {"overshoot_c": max(0.0, float(y.max() - target)), "settling_to_0.5c_s": float(t[min(out[-1] + 1, len(t) - 1)]) if len(out) else 0.0, "final_c": float(y[-300:].mean())}
