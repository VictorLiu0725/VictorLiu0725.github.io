---
layout: post
title: "From POMDP 7-tuple to real-time MPDM: the 4 compromises that collapse 150B branches into two for-loops"
date: 2026-12-29
tags: [autonomous-driving, planning, pomdp, mpdm, robotics]
description: "How each symbol of the POMDP 7-tuple maps to real vehicle simulation code, the four compromises behind Michigan's MPDM, a full worked belief-tree calculation, and the two blind spots that led to EUDM."
image: /assets/images/pomdp_vs_mpdm_tree_en.png
---

In [Part 1](https://victorliu0725.github.io/2026/12/24/why-autonomous-driving-moved-from-fsm-and-mpc-to-pomdp/), we traced why interactive highway traffic pushes behavioral planners past finite state machines, deterministic MPC, and standard MDPs toward the POMDP 7-tuple `⟨S, A, T, R, Z, O, γ⟩`. We hit a hard scaling wall: even a toy belief tree grows as `O(|A|^h |Z|^h)`, which already reaches ~150 billion branches inside a 50 ms (20 Hz) planning budget.

Here we map each symbol in `⟨S, A, T, R, Z, O, γ⟩` to concrete C++ or Python modules, then trace the four compromises behind the University of Michigan's **MPDM** (Multipolicy Decision-Making) that flatten the belief tree into two nested `for` loops. After that, we work one small POMDP belief tree by hand to see what MPDM drops and why those two gaps led to HKUST's EUDM.

## Three reasons an exact POMDP stalls on a real car

Faster onboard CPUs alone will not get an exact POMDP to 20 Hz:

1. **Two exponential axes multiplied by neighbor count `N`.** Low-level controls are continuous acceleration `a` and steering angle `δ`. Even if you discretize roughly into 5 acceleration bins and 3 steering bins every 0.5 s (`|A| = 15`), looking ahead 4 s (`h = 8`) yields `15^8 ≈ 2.56 × 10^9` ego action sequences, almost all of them jerky swerves no human would ever drive. On the observation side, 5 nearby cars with 3 hidden intents each already give `3^5 = 243` joint intent states per step, and an exact tree branches and runs Bayes updates on every future observation `z_t`. Even online Monte Carlo POMDP solvers (POMCP, DESPOT, ABT) operating in low-level acceleration space often drop below 5 Hz (`> 200 ms/frame`) at busy urban intersections, as noted in Section II of the EUDM paper.
2. **No closed-form probability tables for `T` and `O`.** Standard POMDP formulations assume you can write down analytic distributions `T(s' | s, a)` and `O(z | s', a)`. On real roads, nobody has a clean closed-form formula for the probability that a neighbor taps the brake within 0.6 s after ego edges half a meter toward the lane line.
3. **Coarse discretization produces jerky commands.** Stepping every 0.5 s or 1.0 s creates abrupt jumps in acceleration and curvature. Shrinking the step to 0.05 s multiplies tree depth `h` by 10 and blows the compute budget all over again.

## Separate the modeling layer from the solver layer

Before mapping symbols to code, split the problem into two layers:

- **Modeling layer (`⟨S, A, T, R, Z, O, γ⟩`):** defines how the virtual driving world evolves.
- **Solver layer (initial belief `b₀` and lookahead depth `h` / horizon `t_h`):** decides how far ahead to search and how to pick the winning maneuver.

In 2015–2017, Ryan Eustice and Edwin Olson's group at the University of Michigan (Cunningham et al., ICRA 2015; Galceran et al., IJRR 2017) introduced **MPDM** around a simple observation: human drivers do not search "how many degrees of steering at `t = 0.5 s` and how much throttle at `t = 1.0 s`." They compare 3 to 5 semantic policies (keep lane, change lane left, change lane right, yield) and let low-level feedback controllers handle smooth longitudinal spacing and steering.

## 1-to-1 map: POMDP 7-tuple to MPDM vehicle code

Each symbol maps to a specific module in MPDM, with a clear trade-off:

| POMDP symbol | Math role | Raw physical driving meaning | MPDM engineering mapping | Trade-off / boundary |
|---|---|---|---|---|
| `S` | Full world state | All vehicle kinematics + all drivers' hidden intents | **Split state** `s = (s_obs, s_hid)`: observable `(x, y, v, ψ)` + road geometry, plus discrete neighbor intent tag `θ_i ∈ {LK, LCL, LCR}` | Assumes neighbors fit a small set of predefined semantic policies; misses erratic or illegal driving |
| `A` | Ego action space | Continuous controls `u = (a_lon, δ)` | **Compromise 1 (lift actions to policies):** replace raw controls with 3–5 closed-loop semantic policies (`LK`, `LCL`, `LCR`, `Yield`), each backed by IDM + Pure Pursuit | Shrinks continuous space to 3–5 smooth options, at the cost of restricting maneuvers to the policy library |
| `T(s' \| s, a)` | State transition | High-dimensional analytic `P(s_{t+1} \| s_t, a_t)` | **Compromise 2 (closed-loop simulator instead of formulas):** integrate `s_obs` forward via multi-agent IDM + Pure Pursuit; hold neighbor intent `θ_i` constant over the short horizon (`T_intent = I`) | Captures car-following and yielding interaction without analytic tables, but introduces sim model error and ignores mid-horizon mind changes |
| `R(s, a)` | Step reward | Abstract scalar return | Weighted multi-term score (often written as cost `J = -R`): collision/margin safety, speed progress, and lateral/longitudinal jerk comfort | Easy to tune and inspect; bad weight scaling can still trade safety margin for half a second of speed |
| `Z` | Observation space | Noisy perception/tracking output | Tracked neighbor kinematics `(x, y, v_x, v_y)`, lane offset, and gaps (no ground-truth `θ_i`) | Tracker lag, ID switches, or dropouts directly corrupt the belief filter |
| `O(z \| s', a)` | Observation likelihood | Exact `P(z_t \| s_t, a_{t-1})` | **Compromise 3 (front-end intent filter only):** at `t = 0`, compare recent neighbor history against each candidate policy (changepoint Bayesian filter or kinematic likelihood) to form `b₀(θ_i)` | Real observations update `b₀` at `t = 0`, while the 5–8 s forward rollout simulates zero future observations `z_{t+1...t+h}` |
| `γ` | Discount factor | `0 < γ < 1` for infinite-horizon convergence | **Finite-horizon cutoff (`t_h = 5–8 s`):** traffic beyond 8 s is too noisy to predict, so sum finite steps with `γ ≈ 1` or per-step weights | Cutting `t_h` too short can still drive into a dead end |

## Compromise 4: flattening the belief tree into two `for` loops

After building the closed-loop world model, MPDM makes its fourth compromise in the solver layer: flatten the deep POMDP belief tree down to **one branching layer at `t = 0`**.

### What gets flattened (and what does not)

"Flattening to 1 layer" is easy to misread as looking only 0.2 s ahead. Two different time scales are at work:

- **Decision-branching layers = 1:** pick one semantic ego policy at `t = 0 s`, keep it locked for the entire 6–8 s rollout, and spawn no future observation branches.
- **Physics integration steps = 30 (at `dt = 0.2 s` for 6 s):** inside every single branch, ego and all surrounding vehicles still interact step by step in closed loop for the full 6 s. Each branch is just a straight closed-loop rollout instead of a recursive tree.

To see the structural drop on the same 6-second ruler (`t = 0 s → 2 s → 4 s → 6 s`), take a small teaching setup: 3 ego policies `{LK, LCL, LCR}`, 1 white SUV ahead in the left lane with 2 hidden intents `{LK, LCL}` (`b₀ = {70% LK, 30% LCL}`), and 2 discrete observations `{z₁: stays centered, z₂: drifts left}`.

![Same 6-second horizon: exact POMDP belief tree vs MPDM 1-layer comb](/assets/images/pomdp_vs_mpdm_tree_en.png)

### Turning the right-hand comb into real code

Once mid-horizon branching is gone, recursive tree search disappears. The core planner becomes two nested `for` loops wrapping a 30-step closed-loop physics rollout, and every `(policy, world)` pair can run in parallel across CPU threads:

```python
# 1. At t = 0, enumerate or sample K joint neighbor-intent worlds from b_0
# Example: worlds = [(suv_LK, 0.70), (suv_LCL, 0.30)]
worlds = sample_or_enumerate_worlds(b_0)

best_score = -float("inf")
best_policy = None

# 2. Outer loop (flattened single layer): evaluate each locked ego policy
for ego_policy in [LK, LCL, LCR]:
    expected_score = 0.0

    # 3. Inner loop: roll out against each neighbor-intent "parallel world"
    for (npc_intents, prob) in worlds:
        sim_state = current_state_t0.copy()
        traj_score = 0.0

        # 4. Integrate 6 s in closed loop (30 steps x 0.2 s), no switches or Bayes updates
        for _ in range(30):
            u_ego = closed_loop_controller(sim_state.ego, ego_policy, sim_state)
            u_npc = closed_loop_controller(sim_state.npc, npc_intents, sim_state)
            sim_state = step_physics(sim_state, u_ego, u_npc, dt=0.2)
            traj_score += evaluate_step_reward(sim_state, u_ego)

        expected_score += prob * traj_score

    if expected_score > best_score:
        best_score = expected_score
        best_policy = ego_policy

return best_policy
```

The objective is a probability-weighted sum over the `K` worlds:

```text
π* = argmax_{π ∈ A}  Σ_{k=1..K}  P(ω^(k) | b₀) · R_sim(π, ω^(k))
```

Plug in one toy payoff table across those `3 × 2 = 6` rollouts:

| Locked ego policy (6 s) | World 1: SUV stays `LK` (`P = 0.7`) | World 2: SUV cuts `LCL` (`P = 0.3`) | Expected score `Σ P(ω) R` |
|---|---:|---:|---:|
| **`LK` (keep lane)** | `+50` (steady, slightly slow) | `+45` (SUV moves away, lane clears) | `0.7(50) + 0.3(45) = +48.5` (best) |
| **`LCL` (change left)** | `+90` (clean pass) | `-200` (simultaneous merge conflict) | `0.7(90) + 0.3(-200) = +3.0` |
| **`LCR` (change right)** | `+30` (slower lane) | `+30` | `0.7(30) + 0.3(30) = +30.0` |

Over an 8 s horizon, the tiny `5 × 5` exact POMDP from Part 1 reaches `~1.5 × 10^11` leaves. MPDM with 4 policies and 10 worlds runs 40 forward simulations.

Locking `LK` for 6 s inside the rollout does not lock the real car for 6 s. The planner executes only the first 50 ms, reads fresh sensor observations, updates `b₀`, and runs both loops again. Once the SUV centers itself and `P(LCL)` drops to `2%`, the expected score of `LCL` flips to `0.98(90) + 0.02(-200) = +84.2 > +48.5`, and ego starts the lane change on the next cycle.

## What MPDM gives up: one POMDP belief tree worked by hand

Working one exact POMDP belief tree by hand shows what MPDM leaves out. Papers often blur two separate belief-update loops together:

- **Real-world filter update:** the car moves forward 50 ms, sensors return one actual observation `z_real`, and `b_t` updates to `b_{t+1}`.
- **Hypothetical in-tree updates:** at `t = 0 s`, before the car moves, the solver branches inside the CPU ("if I pick action `a` and see `z₁` at `t = 2 s`, my belief becomes `b₁`; if I see `z₂`, it becomes `b₂`").

Keep the four actors straight:

- **Action `a`:** ego's choice (`Overtake`, `Yield`, or `Probe`).
- **Hidden state `s`:** the white SUV driver's true intent (`LK` or `LCL`), unseen by ego.
- **Observation `z`:** what ego's sensors measure about the SUV (`z₁`: centered; `z₂`: drifting left).
- **Belief `b`:** ego's probability distribution over the SUV's hidden intent.

### Setup (teaching numbers, `γ = 1`)

- Prior belief at `t = 0 s`: `b₀(LK) = 0.70`, `b₀(LCL) = 0.30`.
- Intent transition `T = I` over this 2 s window (the SUV does not flip intent mid-window).
- Observation likelihood `O(z | s')`:

| True SUV intent `s'` | `P(z₁: centered \| s')` | `P(z₂: drifts left \| s')` | Row sum |
|---|---:|---:|---:|
| True `LK` | `0.95` | `0.05` | `1.00` |
| True `LCL` | `0.20` | `0.80` | `1.00` |

- Single shared reward table `R(s, a)` (following the classic Kaelbling 1998 Tiger-style setup, ref. `[26]` in the EUDM paper, with 3 distinct ego actions):

| Ego action `a` | If SUV is `LK` | If SUV is `LCL` | Flow |
|---|---:|---:|---|
| **`Overtake`** | `+100` | `-200` | Terminal: act immediately and finish the maneuver |
| **`Yield`** | `+20` | `+20` | Terminal: give up the pass window safely |
| **`Probe`** | `-2` | `-2` | Non-terminal: pay `-2` time cost, wait 2 s, observe `z`, then choose `Overtake` or `Yield` from this same table |

Assume the passing window lasts 2 s, so ego may probe at most once before committing at `t = 2 s`.

### Step 1: score the two immediate terminal actions at `t = 0 s`

```text
Q(b₀, Overtake) = 0.70 × 100 + 0.30 × (-200) = 70 - 60 = +10.00
Q(b₀, Yield)    = +20.00
```

### Step 2: downward pass for `Probe` (Bayes belief updates)

Picking `Probe` incurs immediate reward `r₀ = -2.00`. Since `T = I`, Bayes' rule simplifies to `b'(s') = η · O(z | s') · b₀(s')`:

- **Branch `z₁` (SUV stays centered at `t = 2 s`):**
  - Joint `LK` and `z₁`: `0.70 × 0.95 = 0.665`
  - Joint `LCL` and `z₁`: `0.30 × 0.20 = 0.060`
  - Total probability of seeing `z₁`: `P(z₁) = 0.665 + 0.060 = 0.725`
  - Normalize to get posterior belief `b₁`:

```text
b₁(LK)  = 0.665 / 0.725 ≈ 0.9172 (91.72%)
b₁(LCL) = 0.060 / 0.725 ≈ 0.0828 (8.28%)
```

- **Branch `z₂` (SUV drifts left at `t = 2 s`):**
  - Joint `LK` and `z₂`: `0.70 × 0.05 = 0.035`
  - Joint `LCL` and `z₂`: `0.30 × 0.80 = 0.240`
  - Total probability of seeing `z₂`: `P(z₂) = 0.035 + 0.240 = 0.275` (check: `0.725 + 0.275 = 1.000`)
  - Normalize to get posterior belief `b₂`:

```text
b₂(LK)  = 0.035 / 0.275 ≈ 0.1273 (12.73%)
b₂(LCL) = 0.240 / 0.275 ≈ 0.8727 (87.27%)
```

### Step 3: upward pass at `t = 2 s` (pick the best terminal action at each leaf)

- **At node `b₁` (`91.72% LK / 8.28% LCL`):**
  - `Yield` gives `+20.00`.
  - `Overtake` gives `0.9172(100) + 0.0828(-200) = 91.72 - 16.55 = +75.17`.
  - Best value: `V(b₁) = +75.17` (`Overtake`).
- **At node `b₂` (`12.73% LK / 87.27% LCL`):**
  - `Yield` gives `+20.00`.
  - `Overtake` gives `0.1273(100) + 0.8727(-200) = 12.73 - 174.55 = -161.82`.
  - Best value: `V(b₂) = +20.00` (`Yield`).

### Step 4: back up to `t = 0 s`

```text
Q(b₀, Probe) = r₀ + P(z₁) · V(b₁) + P(z₂) · V(b₂)
             = (-2.00) + 0.725 × 75.17 + 0.275 × 20.00
             = -2.00 + 54.50 + 5.50
             = +58.00
```

`Probe` (`+58.00`) beats both `Overtake` (`+10.00`) and `Yield` (`+20.00`) by a wide margin. Paying `-2` now buys an informative observation that lifts the expected Step-2 value from `+20` to `+60`: `+40` in Value of Information, or `+38` net after the probe cost.

![Worked POMDP belief-tree example: downward Bayes vs upward backup](/assets/images/pomdp_belief_tree_handcalc_en.png)

Comparing all three planners shows where belief updates actually run:

| Planner family | Real-world cycle (`t = 0`) | Inside future rollout (`0 -> 6–8 s`) |
|---|---|---|
| **Exact POMDP** | Updates real belief `b_t` each cycle | Branches and updates hypothetical belief on every future observation (captures Value of Information, scales as `|Z|^h`) |
| **MPDM** | Updates real belief `b₀` each cycle | Zero observation branching and zero in-rollout belief updates (relies on 50 ms receding-horizon replanning) |
| **HKUST EUDM** | Updates real belief `b₀` each cycle | Drops exponential observation trees and uses CFB to branch only on high-risk neighbor combinations (plus lightweight in-sim belief updates in Sec. V.C, covered in Part 3) |

## Summary of the 4 compromises and the 2 gaps they leave

Moving from the POMDP 7-tuple to real-time MPDM took four cuts:

1. **Split state `S` into `(s_obs, s_hid)`:** separate measurable kinematics from discrete hidden driver intent.
2. **Lift actions `A` from controls `u` to closed-loop policies `π`:** let IDM + Pure Pursuit generate smooth tracks while search chooses among 3–5 semantic maneuvers.
3. **Replace analytic `T` with a multi-agent closed-loop simulator:** forward-integrate physical interaction instead of fitting massive transition tables.
4. **Freeze future observations `Z`:** compute `b₀` once at `t = 0` and lock the ego policy across one flat rollout layer.

Those four cuts make 20 Hz planning straightforward in pure C++17 on a laptop CPU, but they leave two blind spots in dense traffic (both noted in Section II of the HKUST EUDM paper):

- **Gap 1 (locked ego policy -> short-sighted merges):** because ego cannot switch policies mid-horizon, the planner cannot express "cruise straight for 2 s until the neighbor clears, then change lanes left at `t = 2 s`." It often waits until it is boxed behind a slow truck before reacting.
- **Gap 2 (blind prior sampling -> missed tail-risk cut-ins):** if you draw a small set of neighbor-intent worlds purely from the initial belief `b₀`, a 15% cut-in intent that would cause a hard collision can easily be missed when `b₀` is noisy or `K` is small.

![From exact POMDP to MPDM (4 compromises) and the two gaps EUDM solves](/assets/images/mpdm_to_eudm_bridge_en.png)

In Part 3, we look at HKUST's **EUDM**, which keeps MPDM's semantic policies and closed-loop rollouts and patches those two gaps with **DCP-Tree** (at most one maneuver switch per horizon, keeping branch count linear in `h`) and **Conditional Focused Branching (CFB)** (pre-screening each ego policy to branch only on neighbors that pose a real collision risk).

---

*While putting these notes together, I wrote standalone C++17, pure-NumPy Python, and 0-toolbox MATLAB closed-loop implementations of both planners without ROS 1 or external solvers. Architecture summaries, 6-scene closed-loop benchmarks (including 156-run stress tests with urban traffic lights, crosswalk pedestrians, and multi-world tail-mass accounting), and 1080p demo replays are in [bayesian-mpdm-behavior-planner](https://github.com/VictorLiu0725/bayesian-mpdm-behavior-planner) ([YouTube replay](https://youtu.be/M-TsAj308wU)) and [eudm-ros-free-behavior-planner](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) ([YouTube replay](https://youtu.be/tUSw9QE9BKo)).*
