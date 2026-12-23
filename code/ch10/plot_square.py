import csv
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = "NanumGothic"          # 한글 글꼴 (Ubuntu: sudo apt install fonts-nanum)
SQUARE_X = [0.12, 0.20, 0.20, 0.12, 0.12]
SQUARE_Y = [-0.04, -0.04, 0.04, 0.04, -0.04]


def load(path):
    """csv에서 손끝 경로를 읽어 x 목록, y 목록을 돌려준다."""
    with open(path, encoding="utf-8") as fp:
        rows = [[float(v) for v in r] for r in csv.reader(fp)]
    return [r[0] for r in rows], [r[1] for r in rows]


fig, axs = plt.subplots(1, 2, figsize=(9, 4.2))
for ax, mode, title in zip(axs, ["corner", "fine"], ["모서리 4점만 보냄", "1cm마다 점을 보냄"]):
    x, y = load(f"path_{mode}.csv")
    ax.plot(SQUARE_X, SQUARE_Y, "--", color="gray", label="목표 정사각형")
    ax.plot(x, y, color="tab:orange", lw=2, label="실제 손끝 경로")
    ax.set_aspect("equal")                           # x, y 눈금 간격을 같게 (정사각형이 찌그러지지 않게)
    ax.set_title(title)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(alpha=0.3)
axs[0].legend(fontsize=8)
plt.tight_layout()
plt.savefig("square.png", dpi=130)
print("square.png 저장")
