#!/usr/bin/env python3
"""Headless re-analysis of the ECLAIR user-study logs bundled in Results/.

Ports the computations of Plots.ipynb (participants 1..11, as in the notebook):
learning curves (ECLAIR vs TAMER), success rate with a paired t-test, state
visit heatmaps and the number/type of human feedback per episode. Figures are
written to $ECLAIR_OUTPUT_DIR (default: a fresh temporary directory).
Prints `[demo] RESULT: PASS|FAIL`.
"""
import os
import pickle
import sys
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import seaborn as sns  # noqa: E402
from scipy.stats import ttest_rel  # noqa: E402

REPO = os.environ.get("ECLAIR_REPO", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PARTICIPANTS = range(1, 12)          # same selection as Plots.ipynb
NOTEBOOK_P_VALUE = 2.2108019978268417e-07  # output stored in Plots.ipynb cell 16


def load(method, name):
    out = []
    for pid in PARTICIPANTS:
        with open(os.path.join(REPO, "Results", method, f"participant_{pid}", name), "rb") as f:
            out.append(pickle.load(f))  # nosec B301 - trusted data shipped with the repo
    return out


def count_feedback(per_participant):
    return np.array([[len([e for e in ep if e != "None"]) for ep in p] for p in per_participant])


def main():
    out_dir = os.environ.get("ECLAIR_OUTPUT_DIR") or tempfile.mkdtemp(prefix="eclair_")
    os.makedirs(out_dir, exist_ok=True)
    ok = True

    # Learning curves
    gpt = np.array(load("GPT", "performance"))
    tamer = np.array(load("Evaluative", "performance"))
    x = np.arange(1, gpt.shape[1] + 1)
    print(f"[demo] participants: {len(PARTICIPANTS)}, episodes: {gpt.shape[1]}")
    print("[demo] performance (return per episode, expert = -9)")
    print("[demo]   episode  ECLAIR mean+-std   TAMER mean+-std")
    for i in range(gpt.shape[1]):
        print(f"[demo]   {i + 1:7d}  {gpt[:, i].mean():7.2f}+-{gpt[:, i].std():5.2f}"
              f"   {tamer[:, i].mean():7.2f}+-{tamer[:, i].std():5.2f}")
    fig, ax = plt.subplots(figsize=(6, 4))
    for data, label in ((gpt, "ECLAIR"), (tamer, "TAMER")):
        m, s = data.mean(0), data.std(0)
        ax.plot(x, m, label=label)
        ax.fill_between(x, m + s, m - s, alpha=0.2)
    ax.plot(x, np.full(len(x), -9), "g--", label="Expert")
    ax.set_xlabel("Episodes")
    ax.set_ylabel("Performance")
    ax.legend()
    ax.grid()
    fig.savefig(os.path.join(out_dir, "performance.png"), bbox_inches="tight")
    plt.close(fig)

    # Success rate + paired t-test
    s_e = np.array(load("GPT", "success"))
    s_t = np.array(load("Evaluative", "success"))
    _, p = ttest_rel(s_e.mean(axis=1), s_t.mean(axis=1))
    print(f"[demo] success rate ECLAIR {s_e.mean():.3f}+-{s_e.std():.3f}  TAMER {s_t.mean():.3f}+-{s_t.std():.3f}")
    print(f"[demo] paired t-test p = {p:.4e} (Plots.ipynb stored output: {NOTEBOOK_P_VALUE:.4e})")
    if not np.isclose(p, NOTEBOOK_P_VALUE, rtol=1e-6):
        print("[demo] p-value differs from the notebook output")
        ok = False
    fig, ax = plt.subplots(figsize=(2, 4))
    ax.bar([0, 1], [s_e.mean(), s_t.mean()], yerr=[s_e.std(), s_t.std()], capsize=3, alpha=0.7)
    ax.set_xticks([0, 1])
    ax.set_xticklabels(["ECLAIR", "TAMER"])
    ax.set_ylabel("Success rate")
    fig.savefig(os.path.join(out_dir, "success_performance.png"), bbox_inches="tight")
    plt.close(fig)

    # State-visit heatmaps (5x5 grid, without/with cube)
    fig, axes = plt.subplots(1, 2, figsize=(8, 4))
    for ax, method, label in zip(axes, ("GPT", "Evaluative"), ("ECLAIR", "TAMER")):
        st = np.mean(np.array(load(method, "states_heatmap")), axis=0)
        grid = st[:25].reshape((5, 5)) + st[25:].reshape((5, 5))
        print(f"[demo] {label} mean visits per episode-set: total {grid.sum():.1f}, cells visited {(grid > 0).sum()}/25")
        sns.heatmap(grid, annot=True, cmap="Blues", cbar=False, ax=ax)
        ax.set_title(f"{label} Heatmap")
    fig.savefig(os.path.join(out_dir, "heatmap.png"), bbox_inches="tight")
    plt.close(fig)

    # Feedback counts
    ev = count_feedback(load("GPT", "evaluative"))
    co = count_feedback(load("GPT", "corrective"))
    gu = count_feedback(load("GPT", "advice"))
    tam = count_feedback(load("Evaluative", "feedback"))
    tot = ev + co + gu
    print("[demo] feedback per episode (ECLAIR total = evaluative + corrective + guidance; TAMER evaluative)")
    print("[demo]   episode  ECLAIR  (eval/corr/guid)   TAMER")
    for i in range(tot.shape[1]):
        print(f"[demo]   {i + 1:7d}  {tot[:, i].mean():6.2f}  ({ev[:, i].mean():.2f}/{co[:, i].mean():.2f}/{gu[:, i].mean():.2f})"
              f"   {tam[:, i].mean():6.2f}")
    print(f"[demo] total feedback over all episodes: ECLAIR {tot.sum(1).mean():.1f}  TAMER {tam.sum(1).mean():.1f}")
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9, 4))
    a1.errorbar(x, tot.mean(0), yerr=tot.std(0), fmt="-o", label="ECLAIR")
    a1.errorbar(x, tam.mean(0), yerr=tam.std(0), fmt="-o", label="TAMER")
    a1.set_title("(a) Total number of Human Advice")
    a1.legend()
    for d, lab in ((ev, "Evaluative"), (co, "Corrective"), (gu, "Guidance")):
        a2.errorbar(x, d.mean(0), yerr=d.std(0), fmt="-o", label=lab)
    a2.set_title("(b) Advice Distribution in ECLAIR")
    a2.legend()
    for a in (a1, a2):
        a.set_xlabel("Episode")
        a.set_ylabel("Number of feedback")
        a.grid()
    fig.savefig(os.path.join(out_dir, "combined_plots.png"), bbox_inches="tight")
    plt.close(fig)

    figs = sorted(f for f in os.listdir(out_dir) if f.endswith(".png"))
    print(f"[demo] figures written to {out_dir}: {', '.join(figs)}")
    ok = ok and len(figs) == 4 and s_e.mean() > s_t.mean()
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
