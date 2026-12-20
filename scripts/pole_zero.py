"""폐루프 극점·영점 계산 및 그림 (L = 31 cm, d = 3.5 cm, 공은 두 모서리 위)
최종 게인: Kp 2.4, Ki 0.1, Kd 2.2, D항 속도 필터 va 0.15 (40 ms 주기)
D필터는 1차 지연 tau = T(1-va)/va 로 근사"""
import math, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})

g, R, r0, d, L = 981.0, 2.0, 1.6, 3.5, 31.0
Kb = g / (1 + (2/3) * (R/r0)**2) * (d/L) * math.pi/180     # 서보 1도당 cm/s^2
Kp, Ki, Kd, va, T = 2.4, 0.1, 2.2, 0.15, 0.04
tau = T * (1 - va) / va                                     # 속도 EMA를 1차 지연으로 근사

cases = {
    "PD (ideal)":            (np.roots([1, Kb*Kd, Kb*Kp]),               np.roots([Kd, Kp])),
    "PID (ideal)":           (np.roots([1, Kb*Kd, Kb*Kp, Kb*Ki]),        np.roots([Kd, Kp, Ki])),
    "PID + D filter (approx.)": (np.roots([tau, 1, Kb*(Kp*tau + Kd), Kb*(Kp + Ki*tau), Kb*Ki]), np.roots([Kd + Kp*tau, Kp + Ki*tau, Ki])),
}
fig, ax = plt.subplots(figsize=(7.5, 5.6))
th = np.linspace(np.pi/2, 3*np.pi/2, 80)
wn_t = 1.5
ax.plot(wn_t*np.cos(th), wn_t*np.sin(th), ":", c="0.55", lw=1)
ax.text(-1.55, 1.62, "target ωn = 1.5", fontsize=8, color="0.4")
ax.plot([0, -3], [0, 3.06], ":", c="0.55", lw=1); ax.plot([0, -3], [0, -3.06], ":", c="0.55", lw=1)
ax.text(-2.2, 2.4, "ζ = 0.7", fontsize=8, color="0.4")
style = {"PD (ideal)": ("C0", "^"), "PID (ideal)": ("C2", "s"), "PID + D filter (approx.)": ("C3", "o")}
for name, (p, z) in cases.items():
    c, _ = style[name]
    ax.scatter(p.real, p.imag, marker="x", s=90, lw=2, c=c, label=f"{name} poles", zorder=3)
    ax.scatter(z.real, z.imag, marker="o", s=70, facecolors="none", edgecolors=c, lw=1.5, label=f"{name} zeros", zorder=3)
ax.axvline(0, c="k", lw=0.8); ax.axhline(0, c="k", lw=0.8)
ax.set_xlim(-3, 0.4); ax.set_ylim(-2.6, 2.6); ax.set_aspect("equal")
ax.set_xlabel("Re(s)"); ax.set_ylabel("Im(s)")
ax.set_title(f"Closed-loop poles (×) and zeros (○)\nKb = {Kb:.3f}, Kp = {Kp}, Ki = {Ki}, Kd = {Kd}, va = {va}")
ax.legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=3)
fig.tight_layout(); fig.savefig("pole_zero.png", dpi=160)

print(f"Kb = {Kb:.3f}, tau = {tau:.3f} s")
for name, (p, z) in cases.items():
    print(name, "poles", np.round(p, 3), "zeros", np.round(z, 3))
p = cases["PD (ideal)"][0][0]; wn = abs(p); print("PD wn %.2f zeta %.2f" % (wn, -p.real/wn))
for name in ("PID (ideal)", "PID + D filter (approx.)"):
    p = cases[name][0]; c = p[np.argmax(abs(p.imag))]; wn = abs(c)
    print(name, "dominant wn %.2f zeta %.2f" % (wn, -c.real/wn))
print("Routh 안정 조건 Ki <", round(Kb*Kd*Kp, 2))
