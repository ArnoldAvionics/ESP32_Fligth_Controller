"""Zeichnet die Simulationsergebnisse (host/log.csv) -> host/sim_result.png"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

src = sys.argv[1] if len(sys.argv) > 1 else "log.csv"
dst = sys.argv[2] if len(sys.argv) > 2 else "sim_result.png"
rows = list(csv.DictReader(open(src)))
col = {k: [float(r[k]) for r in rows] for k in rows[0]}
t = col["t"]

fig, ax = plt.subplots(4, 1, figsize=(11, 12), sharex=True)
fig.suptitle("ESP32-FC in der Simulation (5\"-Quad, 4S, Standard-PIDs)", fontsize=13)

ax[0].plot(t, col["rollSp"], "--", color="#1f77b4", lw=1, label="Roll Soll")
ax[0].plot(t, col["roll"], color="#1f77b4", lw=1.4, label="Roll Ist")
ax[0].plot(t, col["pitchSp"], "--", color="#d62728", lw=1, label="Pitch Soll")
ax[0].plot(t, col["pitch"], color="#d62728", lw=1.4, label="Pitch Ist")
ax[0].set_ylabel("Winkel [deg]")
ax[0].set_ylim(-60, 60)
ax[0].legend(loc="upper right", ncol=4, fontsize=8)
ax[0].set_title("Lage (Angle-Modus 4-13 s, Acro 13-18 s, Flip bei 16 s)", fontsize=10)

ax[1].plot(t, col["pSp"], "--", color="#1f77b4", lw=1, label="Roll-Rate Soll")
ax[1].plot(t, col["p"], color="#1f77b4", lw=1.2, label="Roll-Rate Ist")
ax[1].plot(t, col["rSp"], "--", color="#2ca02c", lw=1, label="Yaw-Rate Soll")
ax[1].plot(t, col["r"], color="#2ca02c", lw=1.2, label="Yaw-Rate Ist")
ax[1].set_ylabel("Drehrate [deg/s]")
ax[1].legend(loc="upper left", ncol=4, fontsize=8)
ax[1].set_title("Drehraten-Regelung", fontsize=10)

for i, c in enumerate(["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728"]):
    ax[2].plot(t, col[f"m{i+1}"], color=c, lw=0.9, label=f"M{i+1}")
ax[2].set_ylabel("ESC-Gas [0..1]")
ax[2].legend(loc="upper left", ncol=4, fontsize=8)
ax[2].set_title("Motoren", fontsize=10)

ax[3].plot(t, col["alt"], color="#444", lw=1.4, label="Hoehe")
ax[3].fill_between(t, 0, [a * 6 for a in col["armed"]], color="#2ca02c", alpha=0.12, label="armed")
ax[3].set_ylabel("Hoehe [m]")
ax[3].set_xlabel("Zeit [s]")
ax[3].legend(loc="upper left", fontsize=8)
ax[3].set_title("Arm bei 2 s, Start 2.5 s, Failsafe (Funk weg) bei 19 s -> Motoren aus nach 250 ms", fontsize=10)

for a in ax:
    a.grid(alpha=0.3)
    for x in (13, 18):
        a.axvline(x, color="#999", lw=0.6, ls=":")
plt.tight_layout()
plt.savefig(dst, dpi=110)
print("gespeichert:", dst)
