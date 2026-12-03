---
name: robot-learning-research
description: Guides research engineering for robot learning — reinforcement learning, imitation learning, interactive learning (DAgger, human-in-the-loop), digital twins, sim-to-real transfer and real-robot experiments — from experiment design and data collection to debugging training and reporting results. Use when building, training, debugging or evaluating RL or imitation-learning policies, designing simulation or digital-twin environments (MuJoCo, Isaac, Gazebo, PyBullet), collecting demonstrations or teleoperation data, measuring a sim-to-real gap, or planning robot experiments.
---

# Robot learning research

## Start every project with

- **The evaluation protocol, written before training.** Record the success
  metric, number of evaluation episodes, seeds, initial-state distribution,
  time limit, and what counts as success.
- **A trivial baseline**: scripted, heuristic, random or plain behaviour
  cloning. If the learned policy cannot beat it, stop and debug.
- **Everything versioned and logged with each run**: simulator and robot-model
  version, dataset hash, config, git commit, seed.

## Reinforcement learning

- **Check the environment before the agent.**
  - Step a random policy and a scripted one.
  - Verify observations, action scaling and limits, and reward range.
  - Check termination versus truncation, and the reset distribution.
- **Log every reward term separately.** Watch rollout videos early to catch
  reward hacking.
- **Run 3–5+ seeds per condition before making a claim.** Report the mean with
  an interval over seeds, plus per-seed curves when seeds are few.
- **When learning fails, debug in this order**, one change at a time:
  1. environment bugs
  2. observation and action normalisation
  3. reward scale
  4. learning rate and batch size
  5. the algorithm
- **Evaluate a deterministic policy on held-out initial conditions**, separate
  from training episodes.

## Imitation and interactive learning

- **Record how demonstrations were collected**: teleop device, operator, speed,
  quality, failure cases.
- **Split by demonstration or session, never by frame.**
- **Behaviour cloning compounds errors away from the demonstrations.** Measure
  performance from perturbed start states.
- **DAgger and human-in-the-loop learning.**
  - Log who controlled each step (expert or policy), the mixing schedule and
    the round.
  - Data collected under different policies is not exchangeable, so keep
    rounds separate when evaluating.
  - Confirm the expert can label the states the policy actually visits.
- **Report dataset size** as the number of demonstrations and total
  steps or hours.

## Simulation and digital twins

- **Validate a twin with numbers, not visuals.** Compare sim against real on
  measured quantities: trajectories, contacts, forces, sensor readings.
- **Measure the parameters that matter on hardware**: mass, friction, latency,
  sensor noise, actuator limits. Randomise the rest within documented ranges.
- **Model latency and control frequency explicitly.** Mismatches here are a
  leading cause of sim-to-real failure.
- **Report the sim-to-real gap** as the drop in the same metric under the same
  protocol.

## Real-robot experiments

- **Safety comes first.**
  - Set speed and force limits and workspace bounds.
  - Test the e-stop at the start of every session.
  - Add a watchdog that stops the robot on stale commands.
- **Hand hardware commands to the user** with the operator-commands skill.
- **Log raw sensor streams on one clock**, or with a measured offset between
  clocks. Record ground truth (mocap or similar) separately from the robot's
  own estimate.
- **Re-verify the pipeline every session**: rates, calibration, frames. A setup
  that worked yesterday is untested today.
- **Randomise or counterbalance trial order.** Record failures, human
  interventions and resets.

## Reporting

- **Splits and statistics**: experiment-analysis skill.
- **Plots and tables**: paper-figures skill.
- **Writing it up**: research-paper-writing skill.
- **Before any claim**: brutal-review skill.
