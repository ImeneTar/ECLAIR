---
venue: IROS
year: 2024
repo: ImeneTar__ECLAIR
url: https://github.com/ImeneTar/ECLAIR
commit: 1aa2906
paper: Interactive Reinforcement Learning from Natural Language Feedback
languages: Python, Jupyter Notebook
ros: ROS 2 Foxy
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/check_shaping.py, docker/reanalyze_results.py
base_image: ros:foxy-ros-base-focal
gpu_required: "no"
data: bundled (Results/ user-study logs, 11 participants x 2 conditions)
demo: colcon build of both ROS 2 packages, one-step check of the shaping update rule, headless re-analysis of the bundled user-study logs (Plots.ipynb)
run_command: docker build -t osrr/imenetar__eclair:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=97 osrr/imenetar__eclair:demo
result: partial
result_detail: "Partial: the repo's own ECLAIR and TAMER Q-learning update steps run and match the paper's shaping rule; the bundled user-study logs re-analysed: success ECLAIR 0.898 vs TAMER 0.273, paired t-test p=2.2108e-07 (identical to Plots.ipynb), regenerated performance plot visually matches Images/performance.png. Not run: the live interactive loop (Anki Vector robot, paid OpenAI API, human participants) and the LLM-interpretation notebook"
fixes: dropped dead ROS snapshot apt source (403); colcon build in a fresh workspace instead of the committed src/build/install; headless port of Plots.ipynb
image_size: 1.12 GB
build_minutes: 1
work_minutes: 30
date: "2026-12-18"
---

## Summary
ECLAIR shapes a tabular Q-learning agent on an Anki Vector robot with spoken human feedback
that gpt-3.5-turbo turns into evaluative, corrective and guidance signals. Running it needs
the physical robot, the anki_vector SDK, a paid OpenAI key (Whisper + chat) and a live
participant giving feedback during online RL. So the method itself cannot be replicated here.
The repo ships the recorded user-study logs. The Docker demo builds the two ROS 2 packages,
unit-checks the shaping rule with single update calls (no learning loop), and re-runs the
paper's analysis (`Plots.ipynb`) on the logs. The numbers and figures are identical to the
notebook's stored outputs and `Images/`.

## Repository
- `src/language` (ECLAIR) and `src/evaluative` (TAMER baseline): ROS 2 Foxy ament_python
  packages with `app` (Flask UI + OpenAI), `rl` (Q-learning node), `robot` (Anki Vector at a
  hard-coded IP 192.168.8.107).
- `Results/GPT` and `Results/Evaluative`: pickled per-participant logs (participants 0..12;
  the notebook uses 1..11).
- `Plots.ipynb` (paper figures), `Test LLMs.ipynb` (LLM interpretation accuracy on
  `datasets/examples*.xlsx` in 5 languages; needs an OpenAI key, so it was not run).
- No pretrained artifact: the learned Q-weights are not saved, only the study logs.

## Steps
1. Read the README, the packages and the notebooks. Committed `__pycache__` files are cpython-38, so the target is ROS 2 Foxy / Ubuntu 20.04.
2. Wrote `docker/reanalyze_results.py`, a headless port of all `Plots.ipynb` computations:
   learning curves, success rate with a paired t-test, state-visit heatmaps and feedback counts.
   Figures go to `$ECLAIR_OUTPUT_DIR` or a tempfile directory. Wrote `docker/check_shaping.py`, which applies one
   evaluative, corrective and guidance step to `language.qlearning.Q_learning` and one
   step to the TAMER `evaluative.qlearning.Q_learning`, then compares the result with the rule in the paper.
3. First build failed. `ros:foxy-ros-base-focal` still lists `http://snapshots.ros.org/foxy/final/ubuntu`,
   which now returns `403 Forbidden` / `not signed`. Fix: remove `ros2-snapshots.list` before apt.
   colcon and rclpy are already in the image, and only `python3-pip` is installed from Ubuntu.
   Pinned pip packages: numpy 1.24.4, scipy 1.10.1, matplotlib 3.7.5, seaborn 0.13.2, pandas 2.0.3, openpyxl 3.1.5.
4. The build took under 1 minute (MAKEFLAGS=-j3, `colcon --parallel-workers 3`). The container ran with `--cpus=3`,
   `-e NVIDIA_VISIBLE_DEVICES=void` and `ROS_DOMAIN_ID=97`, as non-root user `eclair`. The demo passed on the first run.
5. Compared `performance.png` visually with the committed `Images/performance.png`. The curves and bands are identical.

## Result
```
[demo] executables:
language app / language rl / language robot / evaluative app / evaluative rl / evaluative robot
[shaping] ECLAIR w[:,7] = [0.0, 0.0, -0.01, 0.1, 0.0, 0.0]  TAMER weights shape (6, 50)
[shaping] OK
[demo] participants: 11, episodes: 8
[demo]   episode  ECLAIR mean+-std   TAMER mean+-std
[demo]         1   -15.64+- 6.92    -30.00+- 0.00
[demo]         5   -10.09+- 1.83    -28.64+- 4.31
[demo]         8    -9.45+- 0.89     -9.91+- 1.98
[demo] success rate ECLAIR 0.898+-0.303  TAMER 0.273+-0.445
[demo] paired t-test p = 2.2108e-07 (Plots.ipynb stored output: 2.2108e-07)
[demo] total feedback over all episodes: ECLAIR 78.8  TAMER 110.4
[demo] figures written to /out: combined_plots.png, heatmap.png, performance.png, success_performance.png
[demo] RESULT: PASS
```

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ImeneTar__ECLAIR.git
cd ImeneTar__ECLAIR
docker build --progress=plain -t osrr/imenetar__eclair:demo .
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -v "$PWD/out:/out" -e ECLAIR_OUTPUT_DIR=/out osrr/imenetar__eclair:demo
```

## Limitations / notes
- Agent proposed `not_replicable` (reclassified to `partial` by the reviewer, see below): the paper's method is online interactive RL. It needs an Anki Vector robot, a paid OpenAI
  API (Whisper transcription + gpt-3.5-turbo interpretation) and human participants, and it is RL training
  with no saved policy. None of these were used. The demo only re-analyses recorded data and checks the build and the update rule.
- `Test LLMs.ipynb` (the LLM interpretation accuracy, few-shot vs zero-shot, rewording, languages) needs
  an OpenAI key and was not run. The labelled `datasets/*.xlsx` are bundled.
- Observation: the performance plot in `Plots.ipynb` is titled "n=10", but the code averages participants 1..11 (11).
  Participants 0 and 12 are in `Results/` but are not used.
- `flask.py` creates `OpenAI()` at import time, so the module cannot be imported without `OPENAI_API_KEY`.
- No GPU was used. The host GPU was unavailable, and none is needed.

## Reviewer note (2026-12-18)
Reclassified not_replicable -> partial. Unlike uvms/LUCIDGames/umirobot (only plumbing ran), here `docker/check_shaping.py` imports the repo's own `language.qlearning.Q_learning` (ECLAIR) and `evaluative.qlearning.Q_learning` (TAMER) and applies their update steps for each feedback type against the paper's shaping rule (run.log: `[shaping] OK`), and the paper's user-study statistics are reproduced exactly from the shipped logs: run.log line 26 `paired t-test p = 2.2108e-07`, and Plots.ipynb stores 2.2108019978268417e-07 (grep-verified). Success 0.898 vs 0.273 (line 25). The live interactive learning loop (robot, OpenAI API, humans) and `Test LLMs.ipynb` were not run, so it is partial, not success. The "n=10" vs 11-participant observation is from the notebook code (participants 1..11).
