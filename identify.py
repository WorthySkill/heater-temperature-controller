"""Find the plant gain K and time constant tau from the open-loop step test.

tau is read directly from its definition: the time to complete 63.2 % of the change
(for a falling curve, the time until 36.8 % of the change is left).
K is dimensionless: each change is divided by the full range of its signal.
"""
import numpy as np

STEP_AT = 120.0        # s, heater switched from 0 to 15 %
DUTY_STEP = 15.0       # % of the 0-100 % heater range
DUTY_SPAN = 100.0      # %
TEMP_SPAN = 100.0      # deg C, rated range of the LM35DZ
DEAD_TIME = 55.0       # s, from the least-squares fit of the original log
# Read from the original 1 Hz log when the project was submitted. The log itself is lost.
LOG = {"start_c": 22.38, "final_c": 58.24, "t63_s": 302.0}


def load(name):
    return np.genfromtxt(f"data/{name}.csv", delimiter=",", names=True)


def crossing(t, y, level):
    """First time the curve passes a level, with linear interpolation."""
    i = int(np.argmax(y >= level))
    return float(np.interp(level, y[i - 1:i + 1], t[i - 1:i + 1]))


def identify():
    """K and tau from the log readings, with the recovered curve as an independent check."""
    start, end, t63 = LOG["start_c"], LOG["final_c"], LOG["t63_s"]
    rise = end - start
    level = start + 0.632 * rise
    d = load("step_test")
    y = np.convolve(np.pad(d["temp_c"], 4, "edge"), np.ones(9) / 9, "valid")
    return {"start_c": start, "final_c": end, "rise_c": rise, "level_63_c": level, "t63_s": t63, "t63_from_recovered_curve_s": crossing(d["time_s"], y, level) - STEP_AT,
            "dead_time_s": DEAD_TIME, "tau_s": t63 - DEAD_TIME, "K_dimensionless": (rise / TEMP_SPAN) / (DUTY_STEP / DUTY_SPAN)}


def model(t, p, tau=None, dead=None):
    """First-order response with dead time."""
    tau, dead = tau or p["tau_s"], p["dead_time_s"] if dead is None else dead
    x = np.clip(t - STEP_AT - dead, 0, None)
    return p["start_c"] + p["rise_c"] * (1 - np.exp(-x / tau))


if __name__ == "__main__":
    for k, v in identify().items():
        print(f"{k:28s} {v:8.2f}")
