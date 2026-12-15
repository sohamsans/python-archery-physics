import os
import csv
import numpy as np
import matplotlib.pyplot as plt
from src.arrow import Arrow
from src.physics import PhysicsEngine, A_SOUND

XCP_CSV = r"c:\Users\ssoha\Downloads\arrow_mach_sweep_xcp_summary.csv"
OUT_DIR = r"C:\Users\ssoha\Downloads\paper_engineering_assets"
os.makedirs(OUT_DIR, exist_ok=True)

MACH_CD = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0])
BARE_CD = np.array([0.022, 0.022, 0.0227, 0.0213, 0.0191, 0.0213, 0.1250, 0.1060, 0.0940, 0.0752])
FLETCHED_CD = np.array([0.048, 0.048, 0.0508, 0.0615, 0.0501, 0.0499, 0.1103, 0.0689, 0.0776, 0.0865])

mach_xcp, bare_xcp, fletched_xcp = [], [], []
with open(XCP_CSV, newline="") as f:
    for row in csv.DictReader(f):
        mach_xcp.append(float(row["Mach"]))
        bare_xcp.append(float(row["Bare_xcp_m"]))
        fletched_xcp.append(float(row["Fletched_xcp_m"]))

mach_xcp = np.array(mach_xcp)
bare_xcp = np.interp(MACH_CD, mach_xcp, bare_xcp)
fletched_xcp = np.interp(MACH_CD, mach_xcp, fletched_xcp)

ANGLE_DEG = 45.0
XCG = 0.15  # Dominantly forward CG (16.3% of 0.9214 m), same for all cases

bare_arrow = Arrow(mass=0.024, length=0.9214, diameter=0.0055, cg_pos=XCG,
                   mach_grid=MACH_CD, cd_grid=BARE_CD, xcp_grid=bare_xcp)
fletched_arrow = Arrow(mass=0.024, length=0.9214, diameter=0.0055, cg_pos=XCG,
                       mach_grid=MACH_CD, cd_grid=FLETCHED_CD, xcp_grid=fletched_xcp)

results = {}
print(f"\n=== ALL-MACH TRAJECTORY SUMMARY (theta0={ANGLE_DEG} deg, xcg={XCG} m) ===")
print(f"{'M':>4} | {'Config':<8} | {'Range[m]':>9} | {'Apogee[m]':>9} | {'Time[s]':>7} | {'V_imp[m/s]':>10} | {'Min SM[m]':>9}")
print("-" * 72)

for m in MACH_CD:
    v0 = float(m * A_SOUND)
    for cfg, arrow in [("Bare", bare_arrow), ("Fletched", fletched_arrow)]:
        eng = PhysicsEngine(arrow)
        eng.simulate(v0=v0, angle_deg=ANGLE_DEG, dt=0.005)
        h = eng.history
        for k, vals in h.items():
            assert not np.isnan(np.asarray(vals)).any(), f"NaN in M={m} {cfg}.{k}"
        results[(round(float(m), 1), cfg)] = h
        v_imp = float(np.hypot(h["vx"][-1], h["vh"][-1]))
        print(f"{m:4.1f} | {cfg:<8} | {h['x'][-1]:9.2f} | {max(h['h']):9.2f} | {h['t'][-1]:7.2f} | {v_imp:10.2f} | {min(h['static_margin']):+9.4f}")

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.labelsize": 10,
    "legend.fontsize": 8.5,
})

clusters = [
    ("fig_trajectory_mach_0.1_0.3", [0.1, 0.2, 0.3], "Subsonic Low ($M = 0.1$ to $0.3$)"),
    ("fig_trajectory_mach_0.4_0.7", [0.4, 0.5, 0.6, 0.7], "Subsonic-Transonic ($M = 0.4$ to $0.7$)"),
    ("fig_trajectory_mach_0.8_1.0", [0.8, 0.9, 1.0], "Transonic-Sonic ($M = 0.8$ to $1.0$)"),
]
linestyles = ["-", "--", "-.", ":"]

for fname, m_list, subtitle in clusters:
    fig, ax = plt.subplots(figsize=(8.2, 4.4), dpi=300)
    for idx, m in enumerate(m_list):
        ls = linestyles[idx % len(linestyles)]
        hb = results[(m, "Bare")]
        hf = results[(m, "Fletched")]
        ax.plot(hb["x"], hb["h"], color="#1f77b4", linestyle=ls, lw=1.8, label=f"Bare $M={m:.1f}$")
        ax.plot(hf["x"], hf["h"], color="#d62728", linestyle=ls, lw=1.8, label=f"Fletched $M={m:.1f}$")
    ax.set_title(f"Bare vs. Fletched Trajectory — {subtitle} ($x_{{cg}}={XCG}$ m)")
    ax.set_xlabel("Downrange Distance $x$ (m)")
    ax.set_ylabel("Altitude $y$ (m)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(ncol=2, frameon=True, facecolor="white", framealpha=0.9)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, f"{fname}.pdf"))
    fig.savefig(os.path.join(OUT_DIR, f"{fname}.png"), dpi=300)
    plt.close(fig)
    print(f"Saved: {OUT_DIR}\\{fname}.pdf & .png")

    # Stability plot (Static Margin xcp(M) - xcg vs. Flight Time)
    sname = fname.replace("fig_trajectory_", "fig_stability_")
    fig_s, ax_s = plt.subplots(figsize=(8.2, 4.4), dpi=300)
    for idx, m in enumerate(m_list):
        ls = linestyles[idx % len(linestyles)]
        hb = results[(m, "Bare")]
        hf = results[(m, "Fletched")]
        ax_s.plot(hb["t"], hb["static_margin"], color="#1f77b4", linestyle=ls, lw=1.8, label=f"Bare $M={m:.1f}$")
        ax_s.plot(hf["t"], hf["static_margin"], color="#d62728", linestyle=ls, lw=1.8, label=f"Fletched $M={m:.1f}$")
    ax_s.axhline(0.0, color="gray", linestyle="--", lw=1.2, label="Neutral ($x_{cp} = x_{cg}$)")
    ax_s.set_title(f"Bare vs. Fletched Static Stability — {subtitle} ($\\theta_0=45^\\circ$, $x_{{cg}}={XCG}$ m)")
    ax_s.set_xlabel("Flight Time $t$ (s)")
    ax_s.set_ylabel("Static Margin $x_{cp}(M) - x_{cg}$ (m)")
    ax_s.grid(True, linestyle=":", alpha=0.6)
    ax_s.legend(ncol=2, frameon=True, facecolor="white", framealpha=0.9)
    fig_s.tight_layout()
    fig_s.savefig(os.path.join(OUT_DIR, f"{sname}.pdf"))
    fig_s.savefig(os.path.join(OUT_DIR, f"{sname}.png"), dpi=300)
    plt.close(fig_s)
    print(f"Saved: {OUT_DIR}\\{sname}.pdf & .png")
