"""실험 로그를 다시 분석해 media/pd_pid_response.png 를 만들고 구간별 수치를 출력한다.

사용법: python scripts/analyze_logs.py   (numpy, matplotlib 필요)

펌웨어는 센서 값(raw)이 2.5~29 cm를 벗어나면 공을 놓친 것으로 보고 직전 위치를 유지한다.
그래프에는 유효한 센서 값만 점으로 그리고, 센서가 공을 계속 놓치기 전까지만 표시한다.
"""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
D_MIN, D_MAX = 2.5, 29.0      # 펌웨어의 유효 측정 범위 [cm]
COLS = ("t_s", "setpoint", "raw", "pos", "tilt", "p", "i", "d")

plt.rcParams["font.family"] = ["Noto Sans CJK KR", "Noto Sans CJK JP", "Malgun Gothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def load(name):
    with open(ROOT / "data" / name, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    d = {k: np.array([float(r[k]) for r in rows]) for k in COLS}
    d["valid"] = (d["raw"] >= D_MIN) & (d["raw"] <= D_MAX)
    return d


def cut(d, t0, t1):
    m = (d["t_s"] >= t0) & (d["t_s"] <= t1)
    return {k: v[m] for k, v in d.items()}


def step_time(d):
    """목표가 19 cm로 바뀐 시각"""
    return d["t_s"][np.argmax(d["setpoint"] == 19.0)]


def report(label, d, t0, a, b):
    w = cut(d, t0 + a, t0 + b)
    print(f"{label:<22} {a:5.1f}~{b:4.1f} s  위치 {w['pos'].mean():5.2f} cm  "
          f"출력 {w['tilt'].min():5.1f}~{w['tilt'].max():4.1f} deg  "
          f"I항 {w['i'][0]:4.1f}→{w['i'][-1]:3.1f}  유효 측정 {100 * w['valid'].mean():3.0f}%")


pd_log, pid_log = load("logA_PD.csv"), load("logC_PID_15to19.csv")
t_pd, t_pid = step_time(pd_log), step_time(pid_log)

print("시간은 목표를 19 cm로 바꾼 순간이 0초")
report("PD  멈춤", pd_log, t_pd, 11.8, 15.2)
report("PID 멈춤", pid_log, t_pid, 2.0, 10.0)

fig, ax = plt.subplots(2, 2, figsize=(13, 7), sharex="col", sharey="row",
                       gridspec_kw={"height_ratios": [3, 2]})
panels = ((pd_log, t_pd, 15.2, "PD (Kp 2.4, Kd 2.2)"),
          (pid_log, t_pid, 12.7, "PID (Kp 2.4, Ki 0.1, Kd 2.2)"))
for c, (d, t0, end, title) in enumerate(panels):
    w = cut(d, t0 - 2, t0 + end)
    t, ok = w["t_s"] - t0, w["valid"]
    top, bot = ax[0, c], ax[1, c]
    for x in (top, bot):
        x.grid(alpha=0.3)
    top.plot(t[ok], w["raw"][ok], ".", ms=3, color="C1", label="유효한 센서 값")
    top.plot(t, w["pos"], color="C0", lw=1.8, label="제어에 쓴 위치 (필터 후)")
    top.plot(t, w["setpoint"], "k--", lw=1.2, label="목표")
    bot.plot(t, w["tilt"], color="C3", lw=1.5, label="출력 u (서보 각도)")
    bot.plot(t, w["i"], color="C2", lw=1.8, label="I항")
    top.set_title(title)
    bot.set_xlabel("목표 변경 후 시간 [s]")
ax[0, 0].set_ylim(13, 30)
ax[1, 0].set_ylim(-20, 20)
ax[0, 0].set_ylabel("센서로부터 거리 [cm]")
ax[1, 0].set_ylabel("서보 각도 [deg]")
ax[0, 1].legend(loc="upper left", fontsize=9)
ax[1, 1].legend(loc="lower left", fontsize=9, ncol=3)
fig.tight_layout()
fig.savefig(ROOT / "media" / "pd_pid_response.png", dpi=110)
