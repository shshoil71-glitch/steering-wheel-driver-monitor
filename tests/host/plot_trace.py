"""trace.csv → docs/images/ppg_trace.png (ppg_monitor.c 판단 과정을 그림으로)"""
import csv, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

for f in font_manager.findSystemFonts():
    if "NotoSansCJK" in f or "NanumGothic" in f:
        font_manager.fontManager.addfont(f)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
        break
plt.rcParams["axes.unicode_minus"] = False

src = sys.argv[1] if len(sys.argv) > 1 else "trace.csv"
out = sys.argv[2] if len(sys.argv) > 2 else "../../docs/images/ppg_trace.png"
rows = list(csv.DictReader(open(src)))
t = [float(r["t"]) for r in rows]
ir = [int(r["ir"]) for r in rows]
dc = [float(r["dc"]) for r in rows]
s = [float(r["s"]) for r in rows]
thr = [float(r["thr"]) for r in rows]
st = [int(r["state"]) for r in rows]
bpm = [int(r["bpm"]) for r in rows]
beats = [int(r["beats"]) for r in rows]

names = ["NO_TOUCH", "SETTLING", "BAD_SIG", "NORMAL", "ABNORMAL"]
colors = ["#B0B7C0", "#E8C15A", "#E8913D", "#3FA36B", "#D64545"]

fig, ax = plt.subplots(3, 1, figsize=(11, 7.2), sharex=True,
                       gridspec_kw={"height_ratios": [2.2, 2.2, 0.9]})
a = ax[0]
a.plot(t, ir, lw=0.6, color="#4A6FA5", label="IR 원시값")
a.plot(t, dc, lw=1.6, color="#1E2A36", label="바탕 dc (1/64 이동평균)")
a.set_ylim(120000, 134000)
a.set_ylabel("IR")
a.legend(loc="lower left", fontsize=9)
a.set_title("ppg_monitor.c 판단 과정 (PC 시뮬레이션, 가상 PPG 100 Hz)", fontsize=12, loc="left")

a = ax[1]
a.plot(t, s, lw=0.7, color="#4A6FA5", label="맥박 성분 s = −LPF(IR − dc)")
a.plot(t, thr, lw=1, color="#D64545", ls="--", label="박동 기준 ±0.3·amp")
a.plot(t, [-v for v in thr], lw=1, color="#D64545", ls="--")
bt = [t[i] for i in range(1, len(t)) if beats[i] > beats[i - 1]]
a.plot(bt, [0] * len(bt), "v", ms=4, color="#1E2A36", label="박동 검출")
a.set_ylim(-2500, 2500)
a.set_ylabel("출렁임")
a.legend(loc="lower left", fontsize=9, ncol=3)

a = ax[2]
i0 = 0
for i in range(1, len(st) + 1):
    if i == len(st) or st[i] != st[i0]:
        a.axvspan(t[i0], t[i - 1] + 0.01, color=colors[st[i0]])
        if t[i - 1] - t[i0] > 1.2:
            a.text((t[i0] + t[i - 1]) / 2, 0.5, names[st[i0]], ha="center", va="center",
                   fontsize=8.5, color="white", weight="bold")
        i0 = i
a.set_yticks([])
a.set_ylabel("상태")
a.set_xlabel("시간 (초)")
for x, label in [(1, "손가락 올림"), (15, "움직임"), (25, "맥박 소실")]:
    for k in range(3):
        ax[k].axvline(x, color="#555", lw=0.8, ls=":")
    ax[0].text(x + 0.2, 133000, label, fontsize=9, va="top")
fig.tight_layout()
fig.savefig(out, dpi=130)
print("saved", out, "| 최종 bpm", max(bpm))
