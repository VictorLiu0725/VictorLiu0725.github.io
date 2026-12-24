---
layout: post
title: "Why autonomous driving behavioral planning moved from FSMs and MPC to POMDPs"
date: 2026-12-24
tags: [autonomous-driving, planning, pomdp, robotics]
description: "Why finite state machines, continuous MPC, and standard MDPs break down in interactive highway traffic, and why exact POMDPs still cannot run at 20 Hz."
image: /assets/images/behavioral_planning_evolution_en.png
---

When you open the HKUST EUDM paper (*Lu Zhang et al., Efficient Uncertainty-aware Decision-making for Automated Driving Using Guided Branching, ICRA 2020*), Section IV drops you straight into the POMDP 7-tuple `⟨S, A, T, R, Z, O, γ⟩` and a complexity bound of `O(|A|^h |Z|^h)`. If you are reading these papers while trying to build a working planner, it is easy to lose track of why all that probability machinery is there in the first place.

This is the first post in a series walking through how behavioral planning evolved from rule tables to real-time closed-loop planners like MPDM, EUDM, and game-theoretic search. Before getting into tree pruning or code, it helps to trace the exact failure modes that forced planners from FSMs and MPC toward POMDPs.

## A highway moment where simple models struggle

Picture yourself in the middle lane of a three-lane highway. A slow truck sits ahead, so you want to change lanes left to pass. Twenty meters ahead in the left lane, a white SUV drifts slightly toward the lane marker with no turn signal on.

In half a second, you have to handle two things at once:

1. LiDAR and cameras give you a solid estimate of the SUV's position `(x, y)` and velocity `(v_x, v_y)`, but no sensor reads the driver's mind. Are they about to merge left, or did their hand just wander a few centimeters?
2. Your own maneuver changes what they do next. If you nudge forward and close the gap slightly, a cautious driver may lift off the throttle and let you in, while an aggressive driver may accelerate to shut the door.

Walking through the simpler engineering approaches in order shows where each one breaks down on a scene like this.

## Where FSMs and MPC hit a wall

### Finite state machines and hand-tuned rules

Early autonomous prototypes (such as DARPA Challenge entries) and many first-generation ADAS stacks relied on explicit rules:

> If the rear vehicle in the target lane is more than 25 m behind and closing at less than 3 m/s, switch to `LANE_CHANGE_LEFT`; otherwise stay in `LANE_KEEP`.

In sparse traffic, rule trees are predictable and easy to debug. In dense, interactive traffic, two problems show up fast:

- **Conflicting rules.** Once you have a slow car ahead, a fast car approaching in the left lane, and a merging car on the right, the logic balloons into hundreds of `if-else` branches. Tightening a threshold to fix one log often makes another scene oscillate between states or freeze.
- **Single-frame myopia.** An `if-else` gate checks whether a condition holds right now. It cannot easily express a two-step trade-off like "slow down for one second now, accept the small speed loss, and take a cleaner gap behind the fast car two seconds later."

To handle that trade-off, you stop hard-coding instant thresholds and start scoring multi-step cumulative return.

### Continuous optimal control (LQR, MPC, iLQR)

Engineers with a controls background usually ask a fair question here: LQR, MPC, and iLQR already optimize over a multi-step horizon, so why bring in MDPs at all?

Once a high-level maneuver is fixed (for example, "change lanes left now" and solve for smooth steering and acceleration), MPC and iLQR work well. At the behavioral level above trajectory generation, deterministic continuous optimization runs into two awkward fits:

- **Discrete homotopy branches.** Accelerating ahead of a neighbor, yielding behind them, or borrowing space on the right sit in separate topological regions of the solution space. Local gradient solvers tend to stay trapped inside whichever homotopy class the initial guess falls into.
- **Multi-modal risk.** If the white SUV has a 70% chance of staying straight and a 30% chance of cutting into your lane, folding two conflicting future realizations into one deterministic cost function usually produces an average trajectory that is awkward for both.

When you need discrete decisions, stochastic state evolution, and multi-step return in one model, the standard starting point is an MDP.

## Filling in the base: what an MDP gives you

A Markov Decision Process (MDP) puts three ideas together:

1. **The Markov property.** Where the system goes next depends only on the current state `s_t` and action `a_t`, not on the full history leading up to it:

```text
P(s_{t+1} | s_t, a_t, s_{t-1}, a_{t-1}, ..., s_0) = P(s_{t+1} | s_t, a_t)
```

2. **Decisions.** Unlike a passive Markov chain, an agent chooses an action `a_t` at each step to steer the evolution.
3. **Sequential rollouts.** Observe `s_t`, pick `a_t`, receive reward `r_t`, transition to `s_{t+1}`, and repeat.

Formally, an MDP is the 5-tuple `⟨S, A, T, R, γ⟩`:

- `S`: the state space, assumed fully observable.
- `A`: the action space.
- `T(s' | s, a)`: the transition probability to the next state `s'`. Outcomes can be stochastic, but once the step finishes you see the true state `s'` directly.
- `R(s, a)`: the step reward function.
- `γ ∈ (0, 1)`: the discount factor weighting near-term reward higher than distant, more uncertain reward.

A tiny two-step example shows why this fixes single-frame myopia. Suppose you are stuck behind a slow vehicle in state `s₀`, with `γ = 0.9`, comparing two plans:

- **Plan A (keep following):** Step 1 gives `+2`, Step 2 stays stuck behind the slow vehicle for `+2`. Total return = `2 + 0.9 × 2 = 3.8`.
- **Plan B (yield briefly, then overtake):** Step 1 slows down slightly to open a gap, taking only `+1`; Step 2 moves into the open lane and passes cleanly for `+10`. Total return = `1 + 0.9 × 10 = 10.0`.

A greedy one-step check sees `2 > 1` and follows forever. The MDP scores the full return and takes the small hit at Step 1 to unlock Step 2. (As a side note, standard LQR and MPC are simply continuous-state, deterministic special cases where you minimize cost instead of maximizing reward.)

## Why a stochastic MDP is still not enough

When I first worked through these papers, I got stuck on a subtle question: an MDP already has a stochastic transition model `T(s' | s, a)`. Why not keep the MDP, assign a 70%/30% probability to what the neighbor does next, and skip POMDPs entirely?

Historically, the math went through the same progression. Bellman's MDP came first in the 1950s for problems like inventory control where the true state was directly visible. POMDPs followed in the 1960s and 1970s (Åström 1965; Smallwood and Sondik 1973, cited as ref. `[1]` in the EUDM paper) for radar tracking and fault diagnosis where the true state is hidden behind noisy readings. If you feed a single raw observation `z_t` straight into an MDP, the Markov property breaks. The fix is to compress the history of actions and observations into a probability distribution over hidden states, called a **belief** `b_t(s)`. Over continuous belief space, the Markov property holds again, turning a POMDP into a Belief MDP at a steep computational cost.

In autonomous driving, teams did push FSM + stochastic MDP designs fairly hard between roughly 2007 and 2013. Once driving moved into dense merges, unsignalized intersections, and occluded crosswalks (Brechtel et al. 2014, Bai et al. 2015, Hubmann et al. 2018), relying only on `T(s' | s, a)` exposed two structural failures:

1. **No memory of the same driver across frames.** Suppose a merging car has a 50% chance of cutting in and a 50% chance of yielding. Putting that straight into `T` makes the planner treat each step like a fresh coin flip: 50/50 at second 1, and another independent 50/50 at second 2. It cannot accumulate evidence over three consecutive frames of deceleration to infer that this particular driver is yielding (or track the likelihood of a pedestrian hidden behind a parked delivery truck).
2. **No value for active probing.** Experienced human drivers routinely edge slightly toward a lane line to see whether the car in the next lane backs off. That nudge moves the car slightly and returns a cleaner observation `z_t` that clarifies the other driver's intent. When prediction is decoupled from planning or hidden intent is missing from the state, the planner cannot reason about why probing helps.

![Why stochastic MDP transitions cannot replace POMDP beliefs](/assets/images/mdp_vs_pomdp_belief_en.png)

Adding an observation space `Z` and an observation likelihood model `O` to the MDP 5-tuple gives the standard POMDP 7-tuple `⟨S, A, T, R, Z, O, γ⟩`:

| Symbol | Role | White-SUV highway example |
|---|---|---|
| `S` | State space | True world state = observable kinematics `(x, y, v_x, v_y)` + hidden driver intent (`LK`, `LCL`, `LCR`) |
| `A` | Action space | Ego vehicle maneuver or control choices |
| `T` | Transition model | How ego and surrounding vehicles evolve after an ego action |
| `R` | Reward function | Combined safety, progress, and comfort score |
| `Z` | Observation space | Sensor cues (position, lateral speed `v_y`, distance to lane line), without ground-truth intent |
| `O` | Observation model | `O(z | s', a)`: how likely we are to see steady leftward drift if the SUV actually intends `LCL` |
| `γ` | Discount factor | Weighting on future rewards |

Because the planner never observes the hidden intent directly, it tracks a belief distribution such as:

```text
b_0 = {LK: 70%, LCL: 25%, LCR: 5%}
```

After each step, it runs a Bayes update:

```text
b_t = τ(b_{t-1}, a_{t-1}, z_t)
```

On the road, that loop is straightforward: start with prior belief `b_{t-1}` (70% keep lane, 25% cut left), take action `a_{t-1}` (nudge closer), receive observation `z_t` (the SUV's lateral velocity increases and its tire touches the left line), and shift the belief to `b_t` (82% cut left, 15% keep lane). An exact online POMDP solver expands every future action, possible observation, and resulting belief into a belief tree starting from `b_0`, then backs up the expected values to pick the optimal policy.

## Why you still cannot run an exact POMDP in a 20 Hz loop

Plug small toy numbers into `O(|A|^h |Z|^h)` and the problem becomes obvious right away.

Even in a stripped-down setup:

- `|A| = 5` discrete ego actions per step,
- `|Z| = 5` discrete observations from surrounding traffic per step,
- `h = 8` lookahead steps (just 4 seconds at 0.5 s per step),

the belief tree already hits roughly 150 billion leaf branches:

```text
(5 × 5)^8 = 25^8 ≈ 1.5 × 10^11
```

Real urban traffic involves five to ten interacting agents with continuous positions, velocities, and observations, all inside a typical 50 ms (20 Hz) planning budget. That dual explosion is the Curse of Dimensionality and Curse of History cited across the POMDP literature.

In production vehicles and real-time research stacks, nobody brute-forces an exact POMDP online. POMDP gives you a clean mathematical reference model and upper bound. Practical planners from MPDM and EUDM to belief-space MCTS are really exercises in using driving priors to prune almost all of that tree while keeping the few high-risk branches that actually matter.

![Five stages of autonomous driving behavioral planning](/assets/images/behavioral_planning_evolution_en.png)

## What comes next

The progression from FSMs to MPC, MDPs, and POMDPs happens because interactive driving hits four requirements at the same time: multi-step trade-offs, discrete topological choices, hidden neighbor intent, and two-way interaction.

In Part 2, I will break down the University of Michigan's **MPDM** (Multipolicy Decision-Making): how each symbol of `⟨S, A, T, R, Z, O, γ⟩` maps to real simulation code, the four engineering compromises that collapse a `1.5 × 10^11` belief tree into two `for` loops (~40 closed-loop rollouts), and the two remaining blind spots that led directly to HKUST's EUDM.

---

*Notes & reference baseline: this series grew out of rebuilding MPDM and HKUST's EUDM in standalone C++17, Python, and MATLAB without ROS 1 or OOQP. The benchmark summary and closed-loop scenario captures are in [eudm-ros-free-behavior-planner](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) (demo replay on [YouTube](https://youtu.be/qjuxvYWMR1Y)).*
