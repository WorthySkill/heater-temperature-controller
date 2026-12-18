"""Run everything: python main.py   (writes results.json, figures/ and demo.gif)"""
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

import identify as I
import simulate as S

BLUE, ORANGE, GREY = "#1f4e79", "#d9601a", "#8a8f98"
SETPOINT = lambda t: 39.5 if t < 352 else 50.0
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.25})


def rms(a, b):
    return float(np.sqrt(np.mean((a - b) ** 2)))


def main():
    p = I.identify()
    K, tau, dead = p["K_dimensionless"], p["tau_s"], p["dead_time_s"]
    d, c, h = I.load("step_test"), I.load("closed_loop_temp"), I.load("closed_loop_heater")
    stable, poles = S.routh(K, tau, dead)
    limit = S.largest_kp(K, tau, dead)
    amb, T0 = p["start_c"], float(c["temp_c"][:5].mean())
    end = float(c["time_s"][-1])
    tg, yg, ug = S.simulate(K, tau, dead, amb, T0, SETPOINT, end, glitch=True, before=(T0 - amb) / K)
    # Prediction for the repaired firmware: start settled at 39.5 C, then the same setpoint step.
    tc, yc, uc = S.simulate(K, tau, dead, amb, 39.5, lambda t: 39.5 if t < 3000 else 50.0, 5000, before=(39.5 - amb) / K)
    clean = S.step_metrics(tc, yc, 3000, 39.5, 50.0)
    after = d["time_s"] > I.STEP_AT
    res = {"identification": {k: round(v, 2) for k, v in p.items()},
           "model_error_on_step_test_rms_c": round(rms(I.model(d["time_s"][after], p), d["temp_c"][after]), 2),
           "stability": {"stable": bool(stable), "poles": [f"{z.real:.4f}{z.imag:+.4f}j" for z in poles], "kp_limit": round(limit, 2), "gain_margin": round(limit / S.KP, 1)},
           "ziegler_nichols_pi": {"Kp": round(0.9 * tau / (K * dead), 2), "Ti_s": round(dead / 0.3, 0)},
           "gains_used": {"Kp": S.KP, "Ki": S.KI},
           "simulated_run_with_logged_glitch_rms_c": round(rms(np.interp(c["time_s"], tg, yg), c["temp_c"]), 2),
           "predicted_step_with_fixed_firmware": {k: round(v, 2) for k, v in clean.items()}}
    json.dump(res, open("results.json", "w"), indent=2)
    print(json.dumps(res, indent=2))

    fig, ax = plt.subplots(figsize=(9, 5))
    ax.plot(d["time_s"], d["temp_c"], color=BLUE, lw=2, label="Measured")
    ax.plot(d["time_s"], I.model(d["time_s"], p), "--", color=ORANGE, lw=1.8, label=f"Model: K = {K:.2f}, τ = {tau:.0f} s, dead time = {dead:.0f} s")
    x63 = I.STEP_AT + p["t63_s"]
    ax.plot([0, x63, x63], [p["level_63_c"]] * 2 + [20], ":", color=GREY)
    ax.plot(x63, p["level_63_c"], "o", color=ORANGE)
    ax.annotate(f"63.2 % of the rise\n{p['level_63_c']:.1f} °C, {p['t63_s']:.0f} s after the step", (x63, p["level_63_c"]), (x63 + 70, p["level_63_c"] - 9), arrowprops={"arrowstyle": "-", "color": GREY})
    ax.axvline(I.STEP_AT, color=GREY, lw=0.8)
    ax.text(I.STEP_AT + 8, 60, "heater 0 → 15 %", color=GREY)
    ax.set(xlabel="Time (s)", ylabel="Temperature (°C)", title="Open-loop step test", ylim=(20, 63), xlim=(0, 1390))
    ax.legend(loc="lower right")
    fig.tight_layout(); fig.savefig("figures/step_test.png", dpi=130); plt.close(fig)

    def closed(upto=None):
        fig, (a, b) = plt.subplots(2, 1, figsize=(9, 6), sharex=True, height_ratios=[2.3, 1])
        m = c["time_s"] <= (upto or 1e9); n = h["time_s"] <= (upto or 1e9)
        ts = np.arange(0, (upto or end) + 1)
        a.plot(ts, [SETPOINT(v) for v in ts], "--", color=ORANGE, label="Setpoint")
        a.plot(c["time_s"][m], c["temp_c"][m], color=BLUE, lw=2, label="Measured")
        if upto is None:
            a.plot(tg, yg, color=GREY, lw=1.4, label="Simulated, corrected model")
        a.set(ylabel="Temperature (°C)", ylim=(38, 51.5), title="Closed loop: cool to 39.5 °C, then step to 50 °C")
        a.legend(loc="lower right")
        b.plot(h["time_s"][n], h["heater_pct"][n], color=ORANGE, lw=1.8)
        b.set(ylabel="Heater (%)", xlabel="Time (s)", ylim=(-0.5, 13), xlim=(0, 1260))
        fig.tight_layout()
        return fig
    f = closed(); f.savefig("figures/closed_loop.png", dpi=130); plt.close(f)
    frames = []
    for u in list(range(20, int(end), 40)) + [end] * 12:
        f = closed(u); f.set_dpi(85); f.canvas.draw()
        frames.append(Image.fromarray(np.asarray(f.canvas.buffer_rgba())[..., :3].copy()).quantize(64, dither=Image.Dither.NONE)); plt.close(f)
    frames[0].save("demo.gif", save_all=True, append_images=frames[1:], duration=110, loop=0)


if __name__ == "__main__":
    main()
