#!/usr/bin/env python3
"""Unit check of ECLAIR's advice-shaping rule (src/*/qlearning.py), no learning loop.

One call of Q_learning.update / select_action per feedback type, compared with the
rule described in the paper: evaluative feedback moves w[u, x] towards the reward,
corrective feedback moves w[c, x] towards +1, guidance overrides the greedy action.
"""
import sys

import numpy as np

from evaluative.qlearning import Q_learning as TamerQ
from language.qlearning import Q_learning as EclairQ


def main():
    ok = True
    agent = EclairQ(alpha=0.1)
    agent.update(7, 2, "1", "None")
    ok &= np.isclose(agent.w[2, 7], 0.1)
    agent.update(7, 2, "-1", "3")
    ok &= np.isclose(agent.w[2, 7], 0.1 + 0.1 * (-1 - 0.1)) and np.isclose(agent.w[3, 7], 0.1)
    ok &= agent.select_action(7, "None") == 3       # greedy after correction
    ok &= agent.select_action(7, "5") == 5          # guidance overrides greedy action
    tamer = TamerQ(alpha=0.1)
    tamer.update(7, 1, 1)
    ok &= np.isclose(tamer.w[1, 7], 0.1) and tamer.select_action(7) == 1
    print(f"[shaping] ECLAIR w[:,7] = {np.round(agent.w[:, 7], 3).tolist()}  TAMER weights shape {tamer.w.shape}")
    print(f"[shaping] {'OK' if ok else 'MISMATCH'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
