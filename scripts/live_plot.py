"""
볼앤빔 실시간 그래프 + CSV 기록 + 명령 입력

사용법:
    pip install pyserial matplotlib
    python live_plot.py COM3          (Windows) (COM 뒤의 숫자는 컴퓨터의 포트 번호마다 다름)
    python live_plot.py /dev/ttyACM0  (Linux)

- 아두이노 시리얼 모니터는 먼저 닫을 것 (포트는 한 프로그램만 사용 가능)
- 이 터미널에 명령 입력 후 Enter (예: m pid, kp 2.4, s 19, ?)
- 그래프 3단: ① 목표·공 위치·센서 값  ② PID 출력 u (서보 각도)  ③ P·I·D 항
- 실행할 때마다 log_YYYYmmdd_HHMMSS.csv 로 저장 (mode, gains 열 포함)
"""
import sys
import time
import threading
from collections import deque
from datetime import datetime

import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM3"
BAUD = 115200
WINDOW_S = 15.0           # 화면에 보이는 시간 [s]
NAN = float("nan")

ser = serial.Serial(PORT, BAUD, timeout=0.1)
time.sleep(2.0)           # 포트를 열면 Uno가 리셋되므로 대기

KEYS = ("t", "sp", "raw", "pos", "tilt", "p", "i", "d")
buf = {k: deque() for k in KEYS}
state = {"mode": "?", "gains": "?", "t0": None}
lock = threading.Lock()

log_name = datetime.now().strftime("log_%Y%m%d_%H%M%S.csv")
log = open(log_name, "w", buffering=1)
log.write("t_s,setpoint,raw,pos,tilt,p,i,d,mode,gains\n")


def reader():
    while True:
        try:
            line = ser.readline().decode(errors="ignore").strip()
        except serial.SerialException:
            break
        if not line:
            continue
        if line.startswith("#"):                     # 아두이노 설정 줄
            print(line)
            if "mode=" in line:
                state["mode"] = line.split("mode=")[1].split()[0]
            if "Kp=" in line:                        # 예: "Kp=2.40 Ki=0.10 Kd=2.20"
                f = dict(w.split("=") for w in line.split() if "=" in w)
                state["gains"] = f"Kp{f.get('Kp','?')}_Ki{f.get('Ki','?')}_Kd{f.get('Kd','?')}"
            continue
        parts = line.split(",")
        if len(parts) != 8 or not parts[0].isdigit():
            continue
        try:
            vals = [float(p) for p in parts]
        except ValueError:
            continue
        t_ms, sp, raw, pos, tilt, p, i, d = vals
        if state["t0"] is None:
            state["t0"] = t_ms
        t = (t_ms - state["t0"]) / 1000.0
        log.write(f"{t:.3f},{sp},{raw},{pos},{tilt},{p},{i},{d},{state['mode']},{state['gains']}\n")
        with lock:
            for k, v in zip(KEYS, (t, sp, raw, pos, tilt, p, i, d)):
                buf[k].append(v)
            while buf["t"] and t - buf["t"][0] > WINDOW_S:
                for k in KEYS:
                    buf[k].popleft()


def console():
    print("명령 입력 (예: 'm pid', 'kp 2.4', 's 19', '?'). 종료는 Ctrl+C")
    for cmd in sys.stdin:
        ser.write((cmd.strip() + "\n").encode())


threading.Thread(target=reader, daemon=True).start()
threading.Thread(target=console, daemon=True).start()

fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(10, 8))

l_raw, = ax1.plot([], [], color="0.75", lw=1, label="raw")
l_pos, = ax1.plot([], [], lw=2, label="pos (filtered)")
l_sp,  = ax1.plot([], [], "k--", lw=1.5, label="setpoint")
ax1.set_ylabel("distance from sensor [cm]")
ax1.set_ylim(0, 32)
ax1.legend(loc="upper right", fontsize=8)
ax1.grid(alpha=0.3)

l_tilt, = ax2.plot([], [], lw=1.8, color="C3", label="PID output u = P + I + D (tilt)")
ax2.axhline(0, color="k", lw=0.6)
ax2.set_ylabel("tilt [servo deg]")
ax2.set_ylim(-55, 55)
ax2.legend(loc="upper right", fontsize=8)
ax2.grid(alpha=0.3)

l_p, = ax3.plot([], [], lw=1.4, color="C0", label="P = Kp·e")
l_i, = ax3.plot([], [], lw=1.8, color="C2", label="I = Ki·∫e dt")
l_d, = ax3.plot([], [], lw=1.2, color="C1", label="D = −Kd·d(pos)/dt")
ax3.axhline(0, color="k", lw=0.6)
ax3.set_ylabel("term [servo deg]")
ax3.set_xlabel("time [s]")
ax3.set_ylim(-55, 55)
ax3.legend(loc="upper right", fontsize=8, ncol=3)
ax3.grid(alpha=0.3)
title = fig.suptitle("")


def update(_):
    with lock:
        t = list(buf["t"])
        data = {k: list(buf[k]) for k in KEYS[1:]}
    if not t:
        return
    l_raw.set_data(t, [v if v > 0 else NAN for v in data["raw"]])
    l_pos.set_data(t, data["pos"])
    l_sp.set_data(t, data["sp"])
    l_tilt.set_data(t, data["tilt"])
    l_p.set_data(t, data["p"])
    l_i.set_data(t, data["i"])
    l_d.set_data(t, data["d"])
    ax1.set_xlim(max(0, t[-1] - WINDOW_S), max(WINDOW_S, t[-1]))
    title.set_text(f"mode: {state['mode']}   {state['gains']}   logging -> {log_name}")


ani = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
try:
    plt.show()
finally:
    log.close()
    ser.close()
