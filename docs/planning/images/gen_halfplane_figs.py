#!/usr/bin/env python3
"""生成《设计文档-ConstraintProjection-碰撞多边形避障》的半平面约束配图。

产出（写到本脚本所在目录）：
  halfplane_constraint.png    碰撞约束的非凸性与半平面松弛
  build_step_constraints.png  BuildStepConstraints 每步产出的半平面
  reachability_cap.png        ReachableHalfPlane 可达性上限
  project_xy_halfplanes.png   ProjectXyHalfPlanes 的循环投影

几何常量与 conf/pnc/planning/planning.pb.txt 及 truck_config 保持一致。
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly, Rectangle, FancyArrowPatch

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP"]
plt.rcParams["mathtext.fontset"] = "dejavusans"
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.size"] = 9

OUT = os.path.dirname(os.path.abspath(__file__))

# ---- 与配置一致的几何常量 ----
EGO_L, EGO_W = 7.975, 2.55        # truck_config tractor
LON_M, LAT_M = 5.0, 1.0           # constraint_config
OBS_L, OBS_W = 4.5, 2.0
EGO_HL = EGO_L / 2 + LON_M        # 8.9875
EGO_HW = EGO_W / 2 + LAT_M        # 2.275
C_HL = EGO_HL + OBS_L / 2         # 11.2375
C_HW = EGO_HW + OBS_W / 2         # 3.275
LANE_W, N_LANE = 3.75, 3
ROAD_HW = LANE_W * N_LANE / 2     # 5.625
BOUND = ROAD_HW - EGO_W / 2 - 0.2  # 4.15
A_LAT = 2.0                       # kLatAccelLimit
DT = 0.1

C_OBS, C_POLY, C_SAFE, C_BAD = "#e8890c", "#c0392b", "#1a9641", "#7f8c8d"
C_REF, C_Z = "#2c6fbb", "#8e44ad"


def poly_box(cx, cy, hl, hw):
    return np.array([[cx - hl, cy - hw], [cx + hl, cy - hw],
                     [cx + hl, cy + hw], [cx - hl, cy + hw]])


def sweep(hps, p, n_sweep):
    pts = [p.copy()]
    for _ in range(n_sweep):
        for n, b in hps:
            v = b - n @ p
            if v > 0:
                p = p + v * n
                pts.append(p.copy())
    return np.array(pts)


# =====================================================================
# 图 A：碰撞约束的非凸性 与 半平面松弛
# =====================================================================
def fig_constraint():
    fig, axes = plt.subplots(1, 2, figsize=(13.6, 5.4))

    # 八边形碰撞多边形（矩形 ⊕ 矩形，画成带切角的形状便于看清多条边）
    poly = np.array([[-4.0, -2.4], [-2.6, -3.2], [2.6, -3.2], [4.0, -2.4],
                     [4.0, 2.4], [2.6, 3.2], [-2.6, 3.2], [-4.0, 2.4]])

    # ---- (a) 补集 = 各边半平面之并 ----
    ax = axes[0]
    ax.add_patch(MPoly(poly, closed=True, fc=C_POLY, alpha=.18, ec=C_POLY,
                       lw=2, zorder=4))
    ax.text(0, 0, r"$\mathcal{C}$", color=C_POLY, ha="center", va="center",
            fontsize=15, weight="bold", zorder=5)
    n = len(poly)
    for j in range(n):
        a, b_ = poly[j], poly[(j + 1) % n]
        e = b_ - a
        nrm = np.array([e[1], -e[0]])
        nrm = nrm / np.linalg.norm(nrm)
        mid = (a + b_) / 2
        # 每条边的外侧半平面：画一条延长的边界线 + 外法线
        ext = np.array([-e[1], e[0]])
        ext = ext / np.linalg.norm(ext)
        L = 7.5
        ax.plot([mid[0] - ext[0] * L, mid[0] + ext[0] * L],
                [mid[1] - ext[1] * L, mid[1] + ext[1] * L],
                color=C_BAD, lw=.9, ls="--", alpha=.75, zorder=2)
        ax.add_patch(FancyArrowPatch(mid, mid + nrm * 1.15, arrowstyle="-|>",
                                     mutation_scale=10, color=C_BAD, lw=1.2,
                                     zorder=3, alpha=.9))
    ax.text(-8.4, 7.6,
            "凸集的补集 = 各边半平面之“并”：\n"
            r"     $x\notin\mathrm{int}(\mathcal{C})\ \Leftrightarrow\ "
            r"\exists j:\ n_j^\top x\geq b_j$"
            "\n\n非凸性完全体现在这个“并”上，\n每个分支（一个半平面）本身是凸的。",
            fontsize=10, va="top", color="#333")
    ax.set_xlim(-8.6, 8.6); ax.set_ylim(-8.0, 9.2); ax.set_aspect("equal")
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title("(a) 碰撞约束 $x\\notin\\mathrm{int}(\\mathcal{C})$ 的非凸结构",
                 fontsize=11)

    # ---- (b) 选定一支后的半平面投影 ----
    ax = axes[1]
    b_val = 3.2
    ax.add_patch(Rectangle((-8.6, b_val), 17.2, 9.2 - b_val, fc=C_SAFE,
                           alpha=.15, lw=0, zorder=0))
    ax.add_patch(MPoly(poly, closed=True, fc=C_POLY, alpha=.18, ec=C_POLY,
                       lw=2, zorder=4))
    ax.text(0, 0, r"$\mathcal{C}$", color=C_POLY, ha="center", va="center",
            fontsize=15, weight="bold", zorder=5)
    ax.axhline(b_val, color=C_SAFE, lw=2.6, zorder=5)
    ax.text(8.3, b_val + .4, r"$n^\top x=b$", color=C_SAFE, ha="right",
            fontsize=11)
    ax.text(8.3, b_val - .95, "不安全侧（含 $\\mathcal{C}$）", color=C_BAD,
            ha="right", fontsize=9)
    ax.text(-8.4, b_val + 2.2, "安全侧  $n^\\top x\\geq b$", color=C_SAFE,
            fontsize=10.5, weight="bold")
    ax.add_patch(FancyArrowPatch((-6.4, b_val), (-6.4, b_val + 1.5),
                                 arrowstyle="-|>", mutation_scale=13,
                                 color=C_SAFE, lw=2.2, zorder=5))
    ax.text(-6.15, b_val + .75, "$n$", color=C_SAFE, fontsize=12)
    ax.text(-8.4, -4.4, r"$b=\mathrm{SupportValue}(\mathcal{C},n)"
                        r"=\max_{v\in\mathcal{C}}n^\top v$",
            color=C_SAFE, fontsize=9.5)
    ax.text(-8.4, -6.0, "$z=p+\\max(0,\\ b-n^\\top p)\\,n$\n"
                        "$\\Rightarrow\\ n^\\top z=\\max(b,\\ n^\\top p)"
                        "\\geq b$  恒成立",
            color=C_Z, fontsize=10, va="top")

    for px, py, note in ((-2.4, -1.6, None), (1.8, 2.0, None),
                         (6.6, 5.6, "已满足 → 原地不动")):
        p = np.array([px, py])
        t = max(0.0, b_val - p[1])
        z = p + t * np.array([0.0, 1.0])
        ax.plot(*p, "o", color=C_REF, ms=7, zorder=6)
        if t > 0:
            ax.annotate("", xy=z, xytext=p, zorder=5,
                        arrowprops=dict(arrowstyle="-|>", color=C_Z, lw=1.8))
        ax.plot(*z, "*", color=C_Z, ms=16, zorder=7)
        if note:
            ax.text(px - .5, py, note, fontsize=8.5, color=C_Z,
                    va="center", ha="right")
    ax.text(-2.4, -2.35, "$p$", color=C_REF, fontsize=10.5, ha="center",
            va="top")
    ax.text(-2.4, b_val + .45, "$z$", color=C_Z, fontsize=10.5, ha="center")
    ax.text(-8.4, 8.8, "无论采样点 $p=\\hat{x}+\\lambda/\\sigma$ 落在哪里，\n"
                       "$z$ 的法向分量都被钉死在 $b$ 上。",
            fontsize=10, va="top", color="#1e7b36")
    ax.set_xlim(-8.6, 8.6); ax.set_ylim(-8.0, 9.2); ax.set_aspect("equal")
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title("(b) 决策选定一支后：精确的欧氏半平面投影", fontsize=11)

    fig.tight_layout()
    fig.savefig(f"{OUT}/halfplane_constraint.png", dpi=150,
                bbox_inches="tight", facecolor="w")
    plt.close(fig)


# =====================================================================
# 图 B：BuildStepConstraints 每步产出的半平面
# =====================================================================
def fig_build():
    fig = plt.figure(figsize=(14, 8.8))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.30, 1], hspace=.44, wspace=.22)
    ax = fig.add_subplot(gs[0, :])

    o1 = (16.0, -2.8)     # 右侧障碍物 -> 左绕
    o2 = (40.0, 2.5)      # 左侧障碍物 -> 右绕
    xlim, ylim = (-4, 60), (-9.6, 7.4)

    for kk in range(N_LANE + 1):
        y = -ROAD_HW + kk * LANE_W
        edge = kk in (0, N_LANE)
        ax.axhline(y, color="k" if edge else "#c8c8c8", lw=2 if edge else .9,
                   ls="-" if edge else "--", zorder=1)
    ax.text(59, ROAD_HW + .35, "路沿", ha="right", fontsize=9)
    ax.axhline(BOUND, color=C_SAFE, lw=1.6, ls="-.", zorder=3)
    ax.axhline(-BOUND, color=C_SAFE, lw=1.6, ls="-.", zorder=3)
    ax.text(-3.5, BOUND + .35, "路沿半平面（自车参考点可用区间 ±4.15m）",
            color=C_SAFE, fontsize=8.5)

    for (cx, cy), sign, lab in ((o1, +1, "障碍物1"), (o2, -1, "障碍物2")):
        w0, w1 = cx - C_HL - 3.0, cx + C_HL + 3.0
        ax.add_patch(Rectangle((w0, ylim[0]), w1 - w0, ylim[1] - ylim[0],
                               fc="#3498db", alpha=.07, zorder=0))
        for wx in (w0, w1):
            ax.plot([wx, wx], ylim, ":", color="#3498db", lw=1.1, zorder=1)
        ax.add_patch(MPoly(poly_box(cx, cy, C_HL, C_HW), closed=True, fc="none",
                           ec=C_POLY, lw=1.5, ls="--", zorder=2))
        ax.add_patch(MPoly(poly_box(cx, cy, OBS_L / 2, OBS_W / 2), closed=True,
                           fc=C_OBS, ec="k", lw=1, zorder=6))
        ax.text(cx, cy, lab, ha="center", va="center", fontsize=7.5, zorder=7,
                color="w", weight="bold")
        bb = cy + sign * C_HW
        ax.plot([cx - C_HL, cx + C_HL], [bb, bb], color=C_POLY, lw=3, zorder=5)
        ax.add_patch(FancyArrowPatch((cx - 7.0, bb), (cx - 7.0, bb + sign * 1.3),
                                     arrowstyle="-|>", mutation_scale=13,
                                     color=C_POLY, lw=1.8, zorder=6))
        ax.text(cx - 6.4, bb + sign * 1.85,
                "半平面  $n=%sn_{road}$\n$b$=SupportValue=%+.3f" % (
                    "+" if sign > 0 else "-", bb),
                color=C_POLY, fontsize=8, va="center")
        ax.text(cx - C_HL + 1.0, cy - sign * (C_HW + .55),
                r"碰撞多边形 $\mathcal{C}$", color=C_POLY, fontsize=7.5,
                ha="left", va="top" if sign > 0 else "bottom")

    ax.plot(xlim, [0, 0], "-", color=C_REF, lw=2, zorder=4)
    xs = np.arange(0, 58, 6.0)
    ax.plot(xs, np.zeros_like(xs), "o", color=C_REF, ms=4.5, zorder=5)
    ax.text(-3.5, .6, r"$X_{ref}$（EUDM 初值）", color=C_REF, fontsize=9)
    ax.text(28, -8.5,
            "浅蓝竖带 = 冲突窗口  SignedDistance$(\\mathcal{C},X_{ref}[i])<$"
            "kConflictRange$=3.0$m；窗口外不挂障碍物半平面\n"
            "（横向半平面本身不含纵向信息，纵向关系全靠这个窗口表达）",
            fontsize=8.8, color="#2471a3", va="center", ha="center")
    ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal")
    ax.set_xlabel("沿参考线方向 (m)"); ax.set_ylabel("横向 (m)")
    ax.set_title("(a) BuildStepConstraints：每步产出 2~4 条半平面，每候选只建一次",
                 fontsize=11)

    ax2 = fig.add_subplot(gs[1, 0])
    ax2.axhspan(0.475, BOUND, color=C_SAFE, alpha=.18, zorder=1)
    for yv, c, lab in ((0.475, C_POLY, r"障碍物1:  $l\geq0.475$"),
                       (BOUND, C_SAFE, r"路沿上:  $l\leq4.15$"),
                       (-BOUND, C_SAFE, r"路沿下:  $l\geq-4.15$")):
        ax2.axhline(yv, color=c, lw=2.2)
        ax2.text(.03, yv + .22, lab, color=c, fontsize=9,
                 transform=ax2.get_yaxis_transform())
    ax2.text(.55, 2.3, "可行区间\n= 三条半平面的交集", ha="center", va="center",
             fontsize=9.5, color="#1e7b36", weight="bold",
             transform=ax2.get_yaxis_transform())
    ax2.set_ylim(-5.6, 5.6); ax2.set_xticks([]); ax2.set_ylabel("横向 $l$ (m)")
    ax2.set_title("(b) 障碍物1 冲突窗口内某一步：障碍物与路沿在同一个交集里解",
                  fontsize=10)

    ax3 = fig.add_subplot(gs[1, 1])
    ax3.axhspan(-0.775, 0.475, color=C_BAD, alpha=.25, hatch="xx", zorder=1)
    ax3.axhline(0.475, color=C_POLY, lw=2.2)
    ax3.axhline(-0.775, color=C_POLY, lw=2.2)
    ax3.text(.03, 0.70, r"障碍物1 要求 $l\geq0.475$", color=C_POLY, fontsize=9,
             transform=ax3.get_yaxis_transform())
    ax3.text(.03, -1.30, r"障碍物2 要求 $l\leq-0.775$", color=C_POLY, fontsize=9,
             transform=ax3.get_yaxis_transform())
    ax3.text(.5, -0.15, "交集为空", ha="center", va="center", fontsize=11,
             color=C_POLY, weight="bold", transform=ax3.get_yaxis_transform())
    ax3.text(.5, 3.15, "→ DetermineObstaclePassDirection 写 direction=0\n"
                       "改挂纵向半平面 $n=-t_{road}$（“跟在后面”）\n"
                       "由 iLQR 用减速实现 —— 投影唯一的纵向手段",
             ha="center", va="center", fontsize=8.8, color="#1e7b36",
             transform=ax3.get_yaxis_transform())
    ax3.set_ylim(-5.6, 5.6); ax3.set_xticks([]); ax3.set_ylabel("横向 $l$ (m)")
    ax3.set_title("(c) 两个障碍物落在同一步：两侧夹死时的纵向兜底", fontsize=10)

    fig.savefig(f"{OUT}/build_step_constraints.png", dpi=150,
                bbox_inches="tight", facecolor="w")
    plt.close(fig)


# =====================================================================
# 图 C：ReachableHalfPlane 可达性上限
# =====================================================================
def fig_reach():
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 4.6))

    i = np.arange(0, 61)
    t = i * DT
    reach = 0.5 * A_LAT * t ** 2

    ax = axes[0]
    for b_full, c, lab in ((0.475, C_POLY, r"$b_{full}=0.475$（贴身绕行）"),
                           (1.20, "#8e44ad", r"$b_{full}=1.20$（大幅让行）")):
        ax.plot(i, np.minimum(b_full, reach), "-", color=c, lw=2.4, label=lab)
        ax.axhline(b_full, ls="--", color=c, lw=1.1, alpha=.6)
    ax.plot(i, reach, ":", color="#f39c12", lw=2,
            label=r"可达上限 $n^\top X_{ref}+\frac{1}{2}at^2$")
    ax.set_xlim(0, 30); ax.set_ylim(0, 1.45)
    ax.set_xlabel("时间步 $i$（$dt=0.1$s）"); ax.set_ylabel("要求的横向位置 (m)")
    ax.set_title("(a) 实际使用的 $b$ = min(支撑值, 可达上限)", fontsize=10.5)
    ax.grid(alpha=.3); ax.legend(fontsize=8.5, loc="lower right")
    ax.text(1, 1.25, "约束沿可达包络平滑爬升，\n到位后不再是限制",
            fontsize=8.8, color="#1e7b36", va="top")

    # (b) 可达包络在道路系里的样子
    ax = axes[1]
    v = 5.0
    s = v * t
    ax.fill_between(s, -reach, reach, color=C_SAFE, alpha=.16,
                    label=r"$x$ 相对 $X_{ref}$ 的可达范围 $\pm\frac{1}{2}at^2$")
    ax.plot(s, np.zeros_like(s), "-", color=C_REF, lw=2, label=r"$X_{ref}$")
    ax.axhline(0.475, color=C_POLY, lw=2, ls="--",
               label=r"障碍物半平面 $b_{full}$")
    ax.plot(s, np.minimum(0.475, reach), color=C_POLY, lw=2.6,
            label=r"实际约束边界")
    ax.plot([v * np.sqrt(2 * 0.475 / A_LAT)], [0.475], "o", color="k", ms=7,
            zorder=6)
    ax.annotate("约 0.69s / 3.4m 后与 $b_{full}$ 汇合",
                xy=(v * np.sqrt(2 * 0.475 / A_LAT), 0.475), xytext=(9, 1.15),
                fontsize=8.8, arrowprops=dict(arrowstyle="->", lw=1.2))
    ax.set_xlim(0, 30); ax.set_ylim(-1.6, 1.75)
    ax.set_xlabel("沿参考线方向 (m，取 $v=5$m/s)"); ax.set_ylabel("横向 (m)")
    ax.set_title("(b) 道路系中的可达包络：约束不会要求自车横向瞬移",
                 fontsize=10.5)
    ax.grid(alpha=.3); ax.legend(fontsize=8, loc="lower right")

    fig.tight_layout()
    fig.savefig(f"{OUT}/reachability_cap.png", dpi=150, bbox_inches="tight",
                facecolor="w")
    plt.close(fig)


# =====================================================================
# 图 D：ProjectXyHalfPlanes 的循环投影
# =====================================================================
def fig_project():
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.4))

    ax = axes[0]
    def unit(v):
        v = np.array(v, float); return v / np.linalg.norm(v)
    hps = [(unit([0.34, 1.0]), 0.95), (unit([-1.0, 0.28]), -2.05),
           (unit([0.0, -1.0]), -4.15)]
    xs = np.linspace(-1.2, 5.2, 400); ys = np.linspace(-2.2, 5.2, 400)
    XX, YY = np.meshgrid(xs, ys)
    feas = np.ones_like(XX, bool)
    for n, bq in hps:
        feas &= (n[0] * XX + n[1] * YY >= bq - 1e-12)
    ax.contourf(XX, YY, feas.astype(float), levels=[.5, 1.5], colors=[C_SAFE],
                alpha=.18, zorder=1)
    for n, bq in hps:
        if abs(n[1]) > 1e-6:
            ax.plot(xs, (bq - n[0] * xs) / n[1], color=C_POLY, lw=2, zorder=3)
        else:
            ax.axvline(bq / n[0], color=C_POLY, lw=2, zorder=3)
    p0 = np.array([4.3, -1.5])
    pts = sweep(hps, p0.copy(), 5)
    ax.plot(pts[:, 0], pts[:, 1], "o-", color=C_Z, lw=1.6, ms=5.5, zorder=5)
    for k in range(min(5, len(pts) - 1)):
        mid = (pts[k] + pts[k + 1]) / 2
        ax.text(mid[0] + .12, mid[1], f"{k+1}", color=C_Z, fontsize=8)
    ax.plot(*p0, "s", color="k", ms=9, zorder=6)
    ax.text(p0[0] - .1, p0[1] - .42, r"$p=\hat{x}+\lambda/\sigma$",
            fontsize=9.5, ha="center")
    ax.plot(*pts[-1], "*", color=C_SAFE, ms=19, zorder=6)
    ax.text(pts[-1][0] - .25, pts[-1][1] + .42, "$z$", color="#1e7b36",
            fontsize=12, weight="bold", ha="right")
    ax.text(-1.05, -0.75, "半平面投影 firmly nonexpansive，\n"
                          "其复合仍 nonexpansive、不动点集恰为交集\n"
                          "→ ADMM 收敛性得以保留\n"
                          "（落在交集内某点而非最近点，\n"
                          "  对 ADMM 不影响正确性）",
            fontsize=8.4, color="#1e7b36", va="top")
    ax.text(1.15, 3.0, "可行区间\n(交集)", color="#1e7b36", fontsize=10,
            weight="bold", ha="center")
    ax.set_xlim(-1.2, 5.2); ax.set_ylim(-2.2, 5.2); ax.set_aspect("equal")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.grid(alpha=.25)
    ax.set_title("(a) 交集非空：循环投影 (POCS) 数轮内落进交集\n"
                 "kMaxSweeps=8，典型 2~4 条半平面", fontsize=10.5)

    ax = axes[1]
    hps2 = [(np.array([0., 1.]), 0.475), (np.array([0., -1.]), 0.775)]
    pts = sweep(hps2, np.array([1.0, -1.4]), 8)
    ax.axhline(0.475, color=C_POLY, lw=2.2)
    ax.axhline(-0.775, color=C_POLY, lw=2.2)
    ax.axhspan(-0.775, 0.475, color=C_BAD, alpha=.22, hatch="xx", zorder=1)
    ax.plot(np.arange(len(pts)), pts[:, 1], "o-", color=C_Z, lw=1.6, ms=6,
            zorder=5)
    ax.text(.4, 0.62, r"障碍物1 要求 $l\geq0.475$", color=C_POLY, fontsize=9)
    ax.text(.4, -1.02, r"障碍物2 要求 $l\leq-0.775$", color=C_POLY, fontsize=9)
    ax.annotate("", xy=(13.4, 0.475), xytext=(13.4, -0.775),
                arrowprops=dict(arrowstyle="<->", color=C_POLY, lw=1.8))
    ax.text(13.1, -0.15, "残余违反量 1.25 m\n> kFeasTol=1e-3\n→ infeasible_steps++",
            fontsize=9, color=C_POLY, va="center", ha="right")
    ax.text(.4, 1.32, "迭代在两条线之间来回弹，8 轮扫完仍收不进去", fontsize=9.5,
            color=C_POLY)
    ax.set_xlim(-.5, 14.5); ax.set_ylim(-1.9, 1.75)
    ax.set_xlabel("半平面投影次序（每轮扫过全部半平面）")
    ax.set_ylabel("横向 $l$ (m)"); ax.grid(alpha=.25)
    ax.set_title("(b) 交集为空：如实上报不可行，不做折中", fontsize=10.5)

    fig.tight_layout()
    fig.savefig(f"{OUT}/project_xy_halfplanes.png", dpi=150,
                bbox_inches="tight", facecolor="w")
    plt.close(fig)


for f in (fig_constraint, fig_build, fig_reach, fig_project):
    f()
    print("ok", f.__name__)
print("out ->", OUT)
