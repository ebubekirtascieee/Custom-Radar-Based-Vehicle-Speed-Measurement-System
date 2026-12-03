"""Plot the Sionna path powers against Doppler (output of sionna_doppler_test.py --save).

    python sionna_doppler_test.py --save paths.npz
    python plot_doppler_paths.py paths.npz doppler_paths.png
"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

src, out = sys.argv[1], sys.argv[2]
d = np.load(src)
lam = 299792458.0 / float(d["fc"])
v = float(d["kmh"]) / 3.6
theta = np.radians(float(d["theta"]))

style = {  # kind -> (colour, label)
    "leakage": ("#3A3A3A", "TX→RX leakage"),
    "static": ("#9E9E9E", "Static clutter (road, buildings)"),
    "car": ("#C55A11", "Moving car (diffuse scattering)"),
}
fig, ax = plt.subplots(figsize=(7.2, 4.0), dpi=200)
floor = -130
for kind, (col, label) in style.items():
    m = d["kind"] == kind
    if m.any():
        ax.vlines(d["doppler"][m], floor, d["p_db"][m], color=col, lw=1.2, alpha=0.8)
        ax.scatter(d["doppler"][m], d["p_db"][m], s=10, color=col, label=label, zorder=3)

f_th = 2 * v * np.cos(theta) / lam
ax.axvline(f_th, color="#C55A11", ls="--", lw=1)
ax.annotate(f"2v·cosθ/λ = {f_th:.0f} Hz", (f_th, -35), xytext=(8, 0),
            textcoords="offset points", color="#C55A11", fontsize=9, va="center")

two = (d["kind"] == "car") & (d["doppler"] < 0.85 * f_th)
if two.any():
    ax.annotate("2-bounce\n(car ↔ road)", (np.median(d["doppler"][two]), d["p_db"][two].max()),
                xytext=(0, 18), textcoords="offset points", ha="center", fontsize=8, color="#C55A11")

ax.set_xlim(-60, 520)
ax.set_ylim(floor, -15)
ax.set_xlabel("Doppler shift (Hz)")
ax.set_ylabel("Path power (dB)")
ax.set_title(f"Sionna RT, {float(d['fc']) / 1e9:.2f} GHz monostatic radar, car at "
             f"{float(d['kmh']):.0f} km/h, θ = {float(d['theta']):.0f}°", fontsize=10)
ax.grid(alpha=0.3)
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
ax.legend(frameon=False, fontsize=9, loc="upper center")
fig.tight_layout()
fig.savefig(out)
print("wrote", out)
