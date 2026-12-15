"""Plot the one-day simulation:  python plot_day.py day.csv ../images/day_simulation.png"""
import sys

import matplotlib.pyplot as plt
import pandas as pd

src = sys.argv[1] if len(sys.argv) > 1 else "day.csv"
out = sys.argv[2] if len(sys.argv) > 2 else "day_simulation.png"
d = pd.read_csv(src)
d = d[(d.t_h >= 4) & (d.t_h <= 22)]

INK, MUTE, SUN, PANEL, RED, BLUE, GREEN = "#1f2933", "#7b8794", "#f0a500", "#2563eb", "#d62839", "#0ea5e9", "#16a34a"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#c3c9d0", "axes.labelcolor": INK,
                     "xtick.color": MUTE, "ytick.color": MUTE, "axes.spines.top": False,
                     "axes.spines.right": False})

fig, ax = plt.subplots(4, 1, figsize=(11, 11), sharex=True, gridspec_kw={"hspace": 0.32})


def shade(a, mask, color, label=None, alpha=0.12):
    """Shade the time ranges where mask is true."""
    t, m = d.t_h.values, mask.values
    start = None
    for i in range(len(m)):
        if m[i] and start is None:
            start = t[i]
        if (not m[i] or i == len(m) - 1) and start is not None:
            a.axvspan(start, t[i], color=color, alpha=alpha, lw=0, label=label)
            label, start = None, None


for a in ax:
    shade(a, d["mode"] == 1, "#64748b", None, 0.08)          # night
    shade(a, d["mode"] == 2, RED, None, 0.12)                # wind stow
    a.grid(alpha=0.25)

# 1 — angles
a = ax[0]
a.plot(d.t_h, d.sun_az, color=SUN, lw=2, label="sun azimuth")
a.plot(d.t_h, d.az_true, color=PANEL, lw=1.4, label="panel azimuth")
a.plot(d.t_h, 90 - d.sun_el, color=SUN, lw=2, ls="--", label="sun zenith")
a.plot(d.t_h, d.tilt, color=PANEL, lw=1.4, ls="--", label="panel tilt")
a.set_ylabel("angle (°)")
a.set_ylim(-5, 375)
a.set_title("Tracking: the panel follows the sun on both axes", loc="left", fontweight="bold", color=INK)
a.legend(ncol=4, loc="upper center", fontsize=9, frameon=False)
a.text(4.15, 160, "night:\nflat, facing east", color=MUTE, fontsize=9)
a.text(15.05, 120, "wind\nstow", color=RED, fontsize=9)

# 2 — power
a = ax[1]
a.fill_between(d.t_h, d.pv_fixed_w, d.pv_track_w, where=d.pv_track_w >= d.pv_fixed_w, color=GREEN, alpha=0.15, lw=0)
a.plot(d.t_h, d.pv_track_w, color=GREEN, lw=1.8, label="HelioSu (dual-axis)")
a.plot(d.t_h, d.pv_fixed_w, color=MUTE, lw=1.4, label="same panels fixed at 30° south")
a.set_ylabel("PV power (W)")
a.set_title("Power: more energy in the morning and evening", loc="left", fontweight="bold", color=INK)
a.annotate("cloud", (12.3, 140), (11.2, 60), color=MUTE, fontsize=9, arrowprops=dict(arrowstyle="->", color=MUTE))
a.legend(loc="upper left", fontsize=9, frameon=False)

# 3 — wind
a = ax[2]
a.plot(d.t_h, d.wind_gust, color=BLUE, lw=0.8, alpha=0.6, label="3-s gust")
a.plot(d.t_h, d.wind_mean, color=BLUE, lw=1.8, label="1-min mean")
a.axhline(14, color=RED, lw=1, ls="--")
a.axhline(9, color=GREEN, lw=1, ls=":")
a.text(16.2, 14.6, "stow ≥ 14 m/s", color=RED, fontsize=9)
a.text(16.2, 9.6, "release < 9 m/s for 15 min", color=GREEN, fontsize=9)
a.set_ylabel("wind (m/s)")
a.set_title("Safety: storm at 15:00 — flat in 25 s, back after 15 calm minutes", loc="left", fontweight="bold", color=INK)
a.legend(loc="upper left", fontsize=9, frameon=False, bbox_to_anchor=(0.13, 1.0))

# 4 — soil and battery
a = ax[3]
shade(a, d.pump == 1, BLUE, None, 0.25)
a.plot(d.t_h, d.vwc, color="#8b5e34", lw=1.8, label="soil moisture")
a.axhline(0.24, color=RED, lw=1, ls="--")
a.axhline(0.28, color=GREEN, lw=1, ls=":")
a.text(4.1, 0.2405, "pump on < 0.24", color=RED, fontsize=9, va="bottom")
a.text(4.1, 0.2805, "pump off ≥ 0.28", color=GREEN, fontsize=9, va="bottom")
a.set_ylabel("soil moisture (m³/m³)")
a.set_ylim(0.232, 0.29)
a.set_xlabel("local time (h) — 15 July, Davutpaşa campus, İstanbul")
a.set_title("Irrigation: the pump runs only when the soil is dry (blue = pump on)", loc="left", fontweight="bold", color=INK)
b = a.twinx()
b.plot(d.t_h, d.soc, color=INK, lw=1.2, alpha=0.7, label="battery SoC")
b.set_ylabel("battery (%)")
b.set_ylim(0, 105)
b.spines["right"].set_visible(True)
h1, l1 = a.get_legend_handles_labels()
h2, l2 = b.get_legend_handles_labels()
a.legend(h1 + h2, l1 + l2, loc="lower right", fontsize=9, frameon=False, bbox_to_anchor=(1.0, 0.1))
a.set_xticks(range(4, 23, 2))
a.set_xlim(4, 22)

fig.savefig(out, dpi=130, bbox_inches="tight")
print("saved", out)
