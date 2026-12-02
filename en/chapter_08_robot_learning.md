# Ch.8 — Robot Learning

In Ch.6 (control) and Ch.7 (motion planning), engineers explicitly write down the robot's dynamics model, collision constraints, and cost functions as equations. When the model is accurate and the workspace is tightly controlled, these classical solutions remain the fastest and most reliable choice. Yet on tasks such as folding laundry, plugging in cables, or tidying a cluttered kitchen, where writing out every physical interaction is impractical or the environment changes from moment to moment, hand-crafted modeling quickly hits its limits. **Robot learning** addresses these cases by having the robot learn control policies directly from large-scale simulated experience and human demonstrations.

---

## 8.1 Where Robot Learning Is Used

When introducing learning-based methods in practice, the first question to ask is whether the problem actually needs learning. Classical control or planning and learning-based methods each have domains where they excel and clear trade-offs.

Classical controllers and planners such as PID, MPC, and RRT remain highly reliable whenever an accurate dynamics model exists inside a structured environment. On a factory assembly line where an industrial arm picks rigid parts from fixed positions, classical methods guarantee stability and optimality under their model, constraint, and solver assumptions. When those assumptions hold, adopting a learned model requires demonstrating advantages that outweigh its extra compute cost and verification burden.

Where explicit mathematical modeling itself becomes the bottleneck, three regimes stand out:
- **Dynamics that defy closed-form physics**: Writing an accurate physical model for real-time control of deformable objects such as cloth, rope, or liquids is very difficult because their state dimension is effectively infinite.
- **Contact-rich manipulation**: When rolling an object in the fingers to reorient it or inserting a tight part into a hole, contact surfaces and friction modes switch at every instant. Predicting and solving complex 3D contact dynamics without error remains an open problem.
- **Unstructured, unpredictable environments**: In domestic kitchens or disaster sites, object shapes, weights, and placements vary every time, making it impossible to encode every situation as rules in advance.

Where explicit modeling breaks down, learning-based methods approximate these physical interactions directly from data as a function mapping sensor observations to actions.

Learning-based methods, however, face practical constraints when deployed on real robots:
- **Sample efficiency**: Deep reinforcement learning often requires millions of trial-and-error steps to learn a usable policy. Collecting that much data on physical robot hardware demands heavy time and maintenance costs.
- **Safety**: While an untrained policy performs random exploration, the robot arm risks striking the workbench or damaging nearby objects and the robot itself.
- **Generalization**: Performance degrades sharply as soon as conditions shift slightly from the training data or simulator, such as a change in lighting or floor friction.

In practice, engineers therefore leave what classical methods already solve cleanly to classical control and planning, and combine learning where perception, contact, or decision-making resists analytical modeling.

When perception and control intertwine under uncertainty, a robot cannot decide for a single instant alone; it faces a sequential decision-making problem. *Probabilistic Robotics* (Thrun, Burgard, and Fox; Chapter 15 of the 1999–2000 early draft) illustrates this through four classic examples:
- A manipulator picking and assembling parts arriving in random poses on a conveyor belt must choose a grasping action without knowing the part's exact pose.
- An underwater vehicle navigating beneath Arctic ice must weigh taking the shortest route at the risk of losing orientation against detouring around featureless empty regions at the cost of extra travel time.
- An autonomous helicopter flying through a forest must decide how much clearance to keep from trees so that unpredictable wind gusts will not cause a crash.
- A team of planetary exploration rovers without known initial relative poses must decide whether to seek each other out first to localize or scatter to explore wider terrain.

Problems like these, where an agent must look ahead to uncertain future outcomes when choosing the best action now, are formalized mathematically through MDPs and reinforcement learning.

---

## 8.2 RL Basics

### MDP (Markov Decision Process)

Reinforcement learning (RL) is a framework for learning actions that maximize reward through trial and error, formalized mathematically as a **Markov Decision Process (MDP)**. An MDP models closed-loop interaction between the robot and its environment using five elements:

- **State ($s$)**: The current state of the robot and environment needed for decision-making (joint angles and velocities, object poses, etc.).
- **Action ($a$)**: The command the agent applies to the environment (joint torques, target joint angles or velocities, etc.).
- **Reward ($r$)**: A scalar reward signal received from the environment for taking an action in the current state, $r = R(s, a)$.
- **Transition ($T$)**: The probability distribution $T(s' \mid s, a)$ governing transitions to the next state $s'$ when action $a$ is taken in state $s$.
- **Discount factor ($\gamma$)**: A factor ($0 < \gamma \leq 1$) specifying how much distant future rewards are discounted relative to immediate rewards. In robot RL, $\gamma = 0.99$ is a common starting point.

The agent seeks a policy $\pi(a \mid s)$ that maximizes the expected **cumulative discounted reward** across immediate and future steps:

```
J(π) = E[ Σ_{t=0}^{∞} γ^t · r_t ]
```

For this formulation to hold, the **Markov property** must be satisfied: the next state depends solely on the current state and current action, with no additional influence from past history. In other words, the current state $s_t$ is assumed to summarize all past information.

On physical robots, however, sensors can be occluded or noisy, so the current observation often fails to capture the full state, creating a **partially observable (POMDP)** setting. Even then, the underlying physical transition of the latent state still obeys the Markov property, but the robot's raw observations lack enough information to reconstruct that state completely. Practical robot learning systems compensate for this missing state information in several ways. They stack recent observation histories as a proxy state, feed filter-estimated beliefs into the policy, or use recurrent and sequence models such as LSTMs and Transformers.

### MDP Value Iteration

Practical reinforcement learning usually begins without knowing the environment's transition probabilities. However, as noted briefly in Ch.7 §7.9, when the environment model $p(x' \mid x, a)$ and reward $r$ are known, dynamic programming can compute the optimal policy directly without trial-and-error interaction.

Following the notation of *Probabilistic Robotics*, we write the state as $x$ and the transition probability as $p(x' \mid x, a)$ (representing the same quantities as $s$ and $T(s' \mid s, a)$ above). In this subsection, $T$ denotes the planning **horizon** rather than the transition function.

#### Payoff and Horizon

The immediate reward $r(x, a)$ earned by taking action $a$ in state $x$ is called the payoff function. For a deterministic policy $\pi: x \mapsto a$ assigning an action to every state, policy quality from an initial state $x_0$ over $T$ steps is measured by the expected cumulative discounted reward:

$$V^\pi(x_0) = \mathbb{E}\left[\sum_{t=0}^{T} \gamma^t \, r(x_t, \pi(x_t))\right]$$

Depending on how the planning horizon $T$ is chosen, the problem splits into three cases:

- **$T=1$ (greedy)**: Maximizes only the next step's reward. Computation is simple, but chasing immediate small rewards misses traps on subsequent steps.
- **Finite-horizon ($T < \infty$)**: Optimizes over a fixed $T$-step horizon. Because the optimal action depends on the remaining number of steps, a time-dependent policy must be computed, which is cumbersome to represent.
- **Infinite-horizon ($T = \infty$)**: When $\gamma < 1$ and rewards are bounded ($|r(x, a)| \leq r_{\max}$), the infinite sum stays finite within $|V^\pi| \leq r_{\max}/(1-\gamma)$. Because the remaining horizon is always infinite, the policy does not need to vary with time, and an optimal policy is guaranteed to exist among time-independent **stationary policies**. Discounted infinite horizons are therefore the standard choice in robot RL.

The discount factor $\gamma$ controls how far ahead future rewards count: a reward one step ahead is weighted by $\gamma$, two steps ahead by $\gamma^2$, and so on. Small $\gamma$ produces myopic behavior focused on nearby rewards, while values near 1 look far ahead to distant rewards. The common setting $\gamma = 0.99$ strikes a practical balance, weighing roughly $1/(1-\gamma) = 100$ steps ahead while guaranteeing mathematical convergence via $\gamma < 1$.

#### Bellman Equation

In an infinite-horizon MDP, the optimal value function $V^*(x)$ achieving the highest value across all possible policies satisfies the **Bellman optimality equation**:

$$V^*(x) = \max_a \left[ r(x, a) + \gamma \sum_{x'} p(x' \mid x, a) \, V^*(x') \right]$$

The equation has a direct interpretation: the optimal value of state $x$ equals the maximum over actions $a$ of the immediate reward $r(x, a)$ plus the discounted expected optimal value of the next states $x'$. The unknown $V^*$ appears on both sides recursively; starting from the $T=1$ optimal value, stepping backward through $T=2, 3, \dots$, and taking the limit $T \to \infty$ leads naturally to this relation.

Once the optimal values $V^*$ are known for every state, the optimal policy $\pi^*(x)$ is obtained simply by choosing, in each state, the action maximizing the bracketed expression on the right-hand side:

$$\pi^*(x) = \arg\max_a \left[ r(x, a) + \gamma \sum_{x'} p(x' \mid x, a) \, V^*(x') \right]$$

#### Value Iteration Algorithm

The Bellman equation is a fixed-point equation mapping $V^*$ back to itself. **Value Iteration** uses this property directly: starting from any initial estimate $V_0$ (typically 0), substitute the current estimate $V_k$ into the right-hand side to obtain the next estimate $V_{k+1}$, and repeat until the values stop changing. Intuitively, high reward at the goal ripples outward one step at a time across iterations.

```
Algorithm MDP_value_iteration():
  For all states x:
    V_0(x) ← 0

  Repeat until convergence:           ε: tolerance (e.g., 1e-6)
    For all states x:
      V_{k+1}(x) ← max_a [ r(x, a) + γ · Σ_{x'} p(x'|x, a) · V_k(x') ]
    if max_x |V_{k+1}(x) - V_k(x)| < ε: break

  Extract optimal policy:
    π*(x) ← argmax_a [ r(x, a) + γ · Σ_{x'} p(x'|x, a) · V_k(x') ]

  return V_k, π*
```

Here $V_k$ is the value estimate at iteration $k$, $V^*$ is the converged optimal value, $\pi^*$ is the optimal policy, $r$ is the reward, $\gamma$ is the discount factor, and $p(x' \mid x, a)$ is the transition probability. The equations above assume a discrete state space with a sum ($\Sigma$); in continuous state spaces, an integral replaces the sum.

Regardless of the order in which states are updated, Value Iteration converges to the unique solution as long as every state is updated infinitely often (Sutton & Barto, 2018 §4.5). This holds because the Bellman update operator is a contraction mapping with contraction rate $\gamma$. After $k$ iterations, the error shrinks to at most $\gamma^k$ times the initial error: $\|V_k - V^*\|_\infty \leq \gamma^k \|V_0 - V^*\|_\infty$.

<!-- DEMO: mdp_value_iteration_grid.html -->

#### 2D Grid World Example

A $5 \times 5$ grid world illustrates how values propagate and yield an obstacle-avoiding policy. Each cell is a state $x$, and the robot moves in four directions (up, down, left, right). Reaching the goal cell gives $r = +100$, hitting an obstacle cell gives $r = -10$, and every step through an empty cell costs $r = -1$. Motion is stochastic: the robot moves in the intended direction with probability 0.8 and slips sideways into each orthogonal cell with probability 0.1.

Running Value Iteration gives large values only to cells adjacent to the goal on the first sweep, then propagates those values outward one cell per iteration. After convergence, the value function forms a peak around the goal and deep valleys around obstacles. Extracting the action that maximizes expected value in each cell yields an optimal policy $\pi^*$ that builds in extra clearance around obstacles to guard against slipping. Because the optimal action is precomputed for every cell, no path search such as A* or RRT is needed at execution time, though stochastic transitions still cause individual trajectories to vary from run to run.

Value Iteration computes the optimal policy when the environment model $p(x' \mid x, a)$ and reward $r$ are known accurately. In many real robot problems, however, writing down transition probabilities in advance is impractical. When no environment model is available, **model-free reinforcement learning** improves the policy directly from interaction experience.

### Policy Gradient Intuition

Without a transition model, a parameterized neural network policy $\pi_\theta(a \mid s)$ can be improved incrementally by collecting experience directly:

1. Run the current policy $\pi_\theta$ on the robot to collect several trajectories.
2. Increase the selection probability of actions belonging to trajectories with high total return.
3. Decrease the selection probability of actions belonging to trajectories with low total return.

Written as the gradient of the objective $J(\theta)$, this becomes:

```
∇J(θ) = E[ Σ_t ∇log π_θ(a_t|s_t) · A_t ]
```

Here $\nabla\log \pi_\theta(a_t \mid s_t)$ points in the direction that increases the probability of action $a_t$ in state $s_t$ most rapidly. The **advantage** $A_t$ multiplying it scores how much better that action performed than the average expectation in that state. Parameter $\theta$ is thus pulled toward better-than-average actions ($A_t > 0$) and pushed away from worse-than-average ones ($A_t < 0$).

### Value Function, Q-function

Multiplying directly by total episode return causes high gradient variance due to trajectory noise, making training unstable. Subtracting a baseline ("how good is this state on average?") isolates the relative merit of the action itself, the advantage. Three value quantities are defined alongside the policy for this purpose:

- **Value function $V^\pi(s)$**: The expected cumulative reward starting from state $s$ and following policy $\pi$ thereafter.
- **Q-function $Q^\pi(s, a)$**: The expected cumulative reward starting from state $s$, taking specific action $a$ first, and following policy $\pi$ thereafter.
- **Advantage $A^\pi(s, a) = Q^\pi(s, a) - V^\pi(s)$**: How much gain selecting action $a$ yields relative to the average expected value $V$ of state $s$.

Co-training a **policy network (actor)** that selects actions alongside a **value network (critic)** that scores them is called **Actor-Critic**, and PPO, SAC, and TD3 all follow this architecture.

### On-policy vs Off-policy

A primary fork when choosing an RL algorithm is whether collected transitions are used once and discarded or stored for repeated reuse:

- **On-policy**: Trains only on data collected by the latest policy currently being updated. After a few epochs of updates on a batch, the policy has changed and old data is discarded. **PPO** is the canonical example: training is stable and simple to implement, at the cost of lower sample efficiency.
- **Off-policy**: Accumulates past experience from earlier policy versions inside a large **replay buffer** and samples transitions randomly for reuse. **SAC** and **TD3** follow this route, achieving higher sample efficiency through data reuse while being more sensitive to value-function error, distribution shift, and hyperparameter tuning.

When collecting data directly on physical robot hardware, acquisition is expensive, favoring **off-policy** methods. Conversely, when thousands of simulated robots run in parallel on GPUs, large volumes of fresh data make stable **on-policy** methods effective in practice.

---

## 8.3 Major RL Algorithms

Applying policy gradient and actor-critic principles directly to robot control requires safeguards against sudden policy collapse. Three representative algorithms widely used in robot learning research and practice are **PPO**, **SAC**, and **TD3**.

### PPO (Proximal Policy Optimization)

Unconstrained policy gradient updates can fail abruptly. A single overly large parameter update can push the policy in the wrong direction, causing subsequent rollouts to collect poor data from which training never recovers. Proposed by Schulman et al. (2017), **PPO** prevents this by clipping the ratio between the new and old action probabilities within a fixed interval. Where its predecessor TRPO enforced safety with complex second-order optimization and KL-divergence trust-region constraints, PPO replaces that constraint with simple objective clipping:

```
L_CLIP(θ) = E[ min( r_t(θ) · A_t, clip(r_t(θ), 1-ε, 1+ε) · A_t ) ]
```

Here $r_t(\theta) = \pi_\theta(a_t \mid s_t) / \pi_{\theta_{\text{old}}}(a_t \mid s_t)$ is the probability ratio, and $\varepsilon$ defaults to $0.2$ in the original paper. Following the paper's notation, this $r_t(\theta)$ is distinct from the reward $r_t$ in §8.2. Because of `min` and `clip`, when the advantage $A_t$ is positive, increasing $r_t$ past $1+\varepsilon$ yields no further gain in the objective. Conversely, when $A_t$ is negative, decreasing $r_t$ below $1-\varepsilon$ yields no further gain either, keeping a single update from changing the policy too abruptly.

PPO is concise to implement and converges reliably across many tasks with default hyperparameters. Engstrom et al. (2020) toggled implementation details such as value function clipping, reward scaling, and weight initialization on and off. They reported that much of PPO's score advantage over TRPO came from these code-level optimizations rather than clipping alone. Meanwhile, when running thousands of environments simultaneously in a GPU-parallel simulator such as NVIDIA Isaac Lab, data collection is fast enough that on-policy sample inefficiency is no longer a bottleneck, making PPO the primary first choice.

### SAC (Soft Actor-Critic)

When collecting data on a physical robot arm or mobile robot is expensive, an off-policy algorithm that stores past experience in a replay buffer and reuses it repeatedly is needed. **SAC** combines off-policy replay with **entropy regularization**: rather than chasing reward alone, the agent also maximizes the entropy $H$ of its policy distribution so it continues trying diverse actions:

```
J(π) = E[ Σ_t γ^t ( r_t + α · H(π(·|s_t)) ) ]
```

The temperature parameter $\alpha$ balances reward against exploration (entropy), and a widely used variant automatically adjusts $\alpha$ during training to match a preset target entropy (Haarnoja et al., 2018b). Rather than collapsing prematurely onto one brittle solution, SAC explores diverse behaviors broadly while reusing replay-buffer transitions repeatedly. Consequently, for continuous action spaces when data must be collected directly on physical robots, SAC is chosen much more often than PPO.

### TD3 (Twin Delayed DDPG)

**TD3** fixes the Q-value overestimation and training instability of DDPG, an early off-policy algorithm for continuous control, through three mechanisms:

1. **Twin Q-networks**: Trains two independently initialized Q-functions simultaneously and takes the minimum when computing targets, curbing optimistic overestimation bias from accumulating errors.
2. **Delayed policy update**: Updates the critic multiple times until value estimates stabilize before updating the actor once.
3. **Target policy smoothing**: Adds small noise to target actions when computing target Q-values, softening overfitting to sharp peaks in the Q-function.

Unlike SAC, TD3 has no entropy term, leaving slightly fewer hyperparameters to tune, and handles exploration primarily by adding Gaussian noise to action outputs.

### Algorithm Selection Guide

Choosing a starting algorithm based on project constraints comes down to the following trade-offs:

| Situation | Recommended algorithm | Reason |
|------|-------------|------|
| Simulation, GPU parallelization possible | PPO | Parallel environments compensate for sample efficiency |
| Real robot, little data | SAC | Off-policy, sample efficient |
| Continuous action space | SAC or TD3 | Both designed for continuous action spaces |
| Discrete action space | PPO or DQN | The original SAC targets continuous actions; a discrete variant requires a separate implementation |
| Project just getting started | PPO | Converges reliably with default settings, easy to debug |

### Stable-Baselines3 Code Example

Rather than implementing these algorithms from scratch, you can use tested open-source libraries to run experiments immediately. The example below uses Stable-Baselines3 to launch 8 parallel instances of MuJoCo's `Ant-v5` locomotion environment, train PPO for 2 million steps, and evaluate the policy:

```python
import gymnasium as gym
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.evaluation import evaluate_policy

# Create parallel environments (8)
vec_env = make_vec_env("Ant-v5", n_envs=8)

# Create PPO agent
model = PPO(
    "MlpPolicy",
    vec_env,
    learning_rate=3e-4,
    n_steps=2048,        # steps per environment per rollout (2048 x 8 total)
    batch_size=64,
    n_epochs=10,         # number of epochs to train on collected data
    gamma=0.99,
    gae_lambda=0.95,     # GAE (Generalized Advantage Estimation)
    clip_range=0.2,
    verbose=1,
    tensorboard_log="./ppo_ant_tb/",  # requires the tensorboard package (pip install tensorboard)
)

# Train (2M steps total)
model.learn(total_timesteps=2_000_000)

# Evaluate
eval_env = gym.make("Ant-v5")
mean_reward, std_reward = evaluate_policy(model, eval_env, n_eval_episodes=20)
print(f"Mean reward: {mean_reward:.1f} +/- {std_reward:.1f}")

# Save/load model
model.save("ppo_ant")
loaded_model = PPO.load("ppo_ant")
```

Switching to SAC follows nearly the same interface, replacing rollout length with `buffer_size`, `learning_starts`, and the target network soft update coefficient `tau`:

```python
from stable_baselines3 import SAC

model = SAC(
    "MlpPolicy",
    "Ant-v5",
    learning_rate=3e-4,
    buffer_size=1_000_000,    # replay buffer size
    learning_starts=10_000,   # start training after this many steps
    batch_size=256,
    tau=0.005,                # target network soft update rate
    gamma=0.99,
    verbose=1,
)

model.learn(total_timesteps=1_000_000)
```

> Stable-Baselines3 is convenient for rapid prototyping and benchmarking. When you need to inspect or modify loss functions or normalization details directly, CleanRL is a better fit: its single-file implementations make each algorithm easy to follow in code.

---

## 8.4 Simulation Environments

As the 2-million-step training run above illustrates, reinforcement learning demands huge amounts of trial and error. Collecting millions of steps on physical hardware takes months of work and heavy costs to replace broken motors, so modern robot RL trains policies inside a **physics simulator** first. Which simulator you choose for your research goal and compute budget decides both iteration speed and experiment outcome.

### MuJoCo (Multi-Joint dynamics with Contact)

MuJoCo is a physics engine that DeepMind acquired, made free in 2021, and open-sourced in 2022. Its numerical integration for multi-joint rigid-body dynamics and contact simulation is highly stable, powering Gymnasium's standard continuous-control benchmarks (such as Ant and Humanoid). While the classic engine runs on CPU, MuJoCo 3.0+ adds MJX, a JAX backend supporting large-scale GPU parallelization. It is the most straightforward starting point for testing algorithm ideas or running small- to medium-scale manipulation and locomotion experiments.

### Isaac Lab (NVIDIA)

Built atop NVIDIA Isaac Sim, Isaac Lab is a large-scale robot learning framework. By moving both physics computation and rendering onto the GPU to simulate thousands to tens of thousands of robot environments simultaneously, it can collect a year's worth of locomotion experience in minutes. With realistic camera and LiDAR sensor simulation built in, it has become a mainstay for large-scale locomotion research and sim-to-real pipelines, though an NVIDIA GPU is required and installation and setup carry a higher barrier.

### PyBullet

PyBullet is a lightweight open-source physics engine installed with a single `pip install`. It does not support GPU parallelization and runs slower than the GPU engines. Even so, its low barrier to entry makes it useful for initial RL experiments or quickly loading a robot URDF model to inspect motion.

### Brax

Developed by Google on top of JAX, Brax runs very fast on GPUs and TPUs via JIT compilation and supports automatic differentiation across the entire simulation for differentiable physics research. However, because it simplifies contact models for speed, its physical accuracy on contact-rich manipulation tasks is lower than MuJoCo's.

### Environment Comparison Table

The table below summarizes how the four engines trade off accuracy, speed, and engineering overhead:

| Simulator | Physical accuracy | Speed | GPU parallelization | Installation difficulty | Main use |
|-----------|-----------|------|-----------|-----------|---------|
| MuJoCo | High | Moderate | Possible via MJX | Easy | Algorithm benchmarks |
| Isaac Lab | High | Very fast | Thousands to tens of thousands | Hard | Large-scale robot learning |
| PyBullet | Moderate | Slow | No | Very easy | Introduction/education |
| Brax | Low | Very fast | Yes | Moderate | Fast iteration experiments |

Typically, a straightforward path is to validate algorithms first with MuJoCo and Gymnasium, which are easy to set up and physically accurate, before moving to Isaac Lab for large-scale experiments requiring thousands of parallel environments and rendering.

---

## 8.5 Sim-to-Real Transfer

Obtaining a policy that walks smoothly or grasps objects after millions of simulated steps is not the end of the work. Deploying a policy trained in simulation directly onto a physical robot is called **sim-to-real transfer**, and without crossing this hurdle, high simulation scores mean little in practice.

### Reality Gap

Even a policy achieving high scores in simulation can stumble or topple immediately on physical hardware because of the **reality gap** between simulators and the physical world:

- **Physical parameter differences**: Real floor friction coefficients, link masses and moments of inertia, and centers of mass differ subtly from values entered into the simulator.
- **Sensor noise and latency**: Real cameras, IMUs, and joint encoders contain measurement noise, communication latency, and drift over time.
- **Actuator modeling error**: Nonlinear torque characteristics of real motors, gear backlash, and cable or gearbox compliance are not fully captured by ideal rigid-body models.
- **Contact model approximations**: Simulator contact and collision solvers simplify real elastic deformation and friction for speed.

When these small discrepancies accumulate inside the control loop, a locomotion policy that never fell in simulation loses balance as soon as its feet touch a real floor.

### Domain Randomization

A representative technique for narrowing the reality gap is **domain randomization**. Instead of trying to match simulator physical parameters exactly to hardware values, this strategy randomizes friction coefficients, masses, motor strengths, and sensor noise every episode during training. The policy cannot overfit to one simulator configuration and instead learns a robust control law that holds up across wide parameter variations. OpenAI's **Dactyl** (IJRR 2020, arXiv 2018) randomized both physical parameters and visual factors (lighting and textures), enabling a policy trained solely in simulation to reorient a cube on a real anthropomorphic Shadow Hand.

Typical parameter ranges and per-step perturbations varied in practice include:
- Friction coefficient: uniformly sampled between 0.5 and 1.5
- Object and link masses: 0.8 to 1.2 times nominal values
- Joint damping: 0.5 to 2.0 times nominal values
- Sensor noise: adding Gaussian noise to observations at every step
- Actuator strength: 0.8 to 1.2 times nominal values
- Communication latency: random action delay of 0 to 2 steps

The pseudo-code below illustrates an Isaac Lab–style randomization configuration that perturbs physical properties each episode and adds observation noise at each step:

```python
# Example domain randomization config in Isaac Lab style (pseudo-code)
class RandomizationConfig:
    # Randomized at the start of each episode
    friction_range = (0.5, 1.5)
    mass_scale_range = (0.8, 1.2)
    joint_damping_scale_range = (0.5, 2.0)

    # Applied every step
    obs_noise_std = 0.05           # Gaussian noise on observations
    action_delay_steps = (0, 2)    # delay before applying actions
    push_force_range = (-5.0, 5.0) # external disturbance (N)

def randomize_env(env, config):
    """Called at the start of each episode."""
    import numpy as np
    friction = np.random.uniform(*config.friction_range)
    mass_scale = np.random.uniform(*config.mass_scale_range)
    damping_scale = np.random.uniform(*config.joint_damping_scale_range)
    env.set_friction(friction)
    env.scale_mass(mass_scale)
    env.scale_joint_damping(damping_scale)

def add_obs_noise(obs, config):
    """Add noise to the observation at each step."""
    import numpy as np
    noise = np.random.normal(0, config.obs_noise_std, size=obs.shape)
    return obs + noise
```

Wide randomization makes it likely that the real robot lies somewhere inside the training distribution, at a clear trade-off: hedging across many worlds reduces peak optimality on any single nominal parameter setting. Yet because exact field parameters are hard to know in advance and shift over time, a slightly conservative randomized policy often outperforms a finely tuned specialist on hardware.

### System Identification (Sys-ID)

**System identification (Sys-ID)** attacks the reality gap from the opposite direction: instead of bracing for wide parameter uncertainty, measure and fit the real robot's physical properties so simulation mirrors hardware closely. Common approaches include:

- **Direct measurement**: Weighing links and payloads or measuring surface friction experimentally.
- **Parameter optimization**: Fitting mass, inertia, friction, and actuator models so simulated trajectories match recorded hardware rollouts.
- **Online adaptation**: Estimating shifting payload or terrain parameters continuously during deployment.

In practice, Sys-ID and domain randomization are paired rather than treated as opposing methods: Sys-ID pins down nominal parameters close to reality, and narrow domain randomization is layered around those values to cover remaining error and environmental variation.

### Teacher-Student Distillation

In simulation, the training process has access to **privileged information** that real onboard sensors cannot observe directly, such as true floor friction, exact terrain height maps ahead of the robot, and true object poses. **Teacher-student** distillation uses this privileged information in a two-stage training pipeline:

1. **Teacher training**: First train a teacher policy with RL in simulation with full privileged information as state input; near-exact physical state allows it to master challenging skills such as rough-terrain locomotion quickly.
2. **Student training**: Next remove the privileged information and introduce a student policy. Distill it via supervised learning to reproduce the teacher's actions using only measurements from onboard sensors (IMU, joint encoders, cameras, etc.).

Lee et al. (2020) at ETH Zurich used this structure to train rough-terrain locomotion for the ANYmal quadruped. The teacher saw exact terrain heights to learn where to step. Relying purely on a history of joint and IMU measurements (proprioception history), the student inferred foot-stone collisions and slipping and traversed rough terrain like the teacher.

### Case Studies

Two representative deployments show how these sim-to-real techniques transfer to physical hardware:

**ANYmal Locomotion (ETH Zurich / Robotic Systems Lab)**
- Trained quadruped locomotion by combining RL, domain randomization, and teacher-student distillation (Lee et al., Science Robotics 2020)
- Zero-shot transfer of policies trained solely in simulation onto the physical robot without real-world fine-tuning
- Walked reliably over mud, snow, rubble, thick vegetation, and flowing creek water never seen during simulation

**Dexterous Hand Manipulation (OpenAI)**
- Solved a Rubik's cube single-handedly using a 24-DoF anthropomorphic Shadow Hand (OpenAI, 2019)
- Introduced **Automatic Domain Randomization (ADR)**, automatically expanding randomization difficulty as training progressed
- Compressed roughly 13,000 years of simulated interaction experience during training
- Achieved a 20% success rate on the hardest scramble (26 moves) and 60% on 15-move scrambles on the physical robot

---

## 8.6 Imitation Learning

While reinforcement learning learns a policy to maximize a given reward on its own, many real-world manipulation tasks such as folding a shirt or flipping a mug resist clean reward specification and accurate physics simulation. Instead of designing rewards for trial-and-error learning, **imitation learning** trains a policy directly from expert human demonstrations.

### Behavioral Cloning (BC)

The starting point of imitation learning is **behavioral cloning (BC)**: collect `(observation, action)` pairs while a human operates the robot, then solve a supervised learning problem mapping observations to actions.

The PyTorch training loop below illustrates basic BC predicting a 7-dimensional action vector (such as joint velocities for a 7-DoF arm) from a 48-dimensional observation vector under an MSE loss.

```python
import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset

class BCPolicy(nn.Module):
    def __init__(self, obs_dim, act_dim, hidden_dim=256):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, act_dim),
        )

    def forward(self, obs):
        return self.net(obs)

# Expert data (NumPy -> Tensor)
# expert_obs: (N, obs_dim), expert_act: (N, act_dim)
# Random arrays shown for shape only; load collected demonstration data in practice.
expert_obs = np.random.randn(1000, 48).astype(np.float32)
expert_act = np.random.randn(1000, 7).astype(np.float32)
dataset = TensorDataset(
    torch.FloatTensor(expert_obs),
    torch.FloatTensor(expert_act),
)
loader = DataLoader(dataset, batch_size=256, shuffle=True)

policy = BCPolicy(obs_dim=48, act_dim=7)
optimizer = torch.optim.Adam(policy.parameters(), lr=1e-3)
loss_fn = nn.MSELoss()

# Training
for epoch in range(100):
    total_loss = 0.0
    for obs_batch, act_batch in loader:
        pred_act = policy(obs_batch)
        loss = loss_fn(pred_act, act_batch)
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        total_loss += loss.item()
    if (epoch + 1) % 10 == 0:
        print(f"Epoch {epoch+1}, Loss: {total_loss/len(loader):.4f}")
```

**Compounding error**: Although BC is straightforward to implement, it has a structural weakness. Standard supervised learning assumes test inputs come from the same distribution as training data, whereas in sequential decision-making every action changes the next observed state. Once a learned policy drifts slightly off the expert trajectory, it enters unfamiliar states absent from the training set. Poor action predictions there push it even farther off course, causing errors to accumulate rapidly.

Ross & Bagnell (2010) quantified this drift. If per-step cost lies in $[0, 1]$ and the policy disagrees with the expert on expert-visited states with probability $\epsilon$, the total excess cost over horizon $T$ can grow up to $\epsilon T^2$. Errors therefore grow **quadratically** with time $T$.

### DAgger (Dataset Aggregation)

Understanding why error grows quadratically suggests the remedy: the dataset contains no instructions for recovering from off-trajectory states. **DAgger** resolves this by executing the learned policy online while querying the expert for corrective labels in real time:

1. Train an initial BC policy on the initial expert demonstrations.
2. Run the current learned policy on the robot to collect new trajectories (including off-course deviations).
3. Have the expert label the corrective action at each state visited along those trajectories.
4. Aggregate the new `(state, expert action)` pairs into the existing dataset and retrain the policy.
5. Repeat steps 2–4 until performance converges.

Labeling the state distribution the learned policy actually visits teaches it how to recover. Assuming each iteration's policy is selected by a no-regret online learning algorithm, Ross, Gordon & Bagnell (2011) proved that sufficient iterations reduce the total cost gap from quadratic ($O(\epsilon T^2)$) to linear in $T$. However, requiring a human to watch rollouts and annotate corrections every round imposes a heavy practical burden.

### ACT (Action Chunking with Transformers)

Proposed in Stanford's ALOHA project, **ACT** (Zhao et al., RSS 2023) removes the need for iterative human relabeling. Using offline demonstration data alone, it substantially reduces both compounding error and multimodal ambiguity, improving bimanual manipulation success rates through two mechanisms:

1. **Action chunking**: Instead of predicting only the next single step's action at each step, the policy predicts and executes a sequence (chunk) of $k$ future steps at once. This cuts the number of independent decisions per episode by a factor of $1/k$, leaving far less room for small errors to build up step by step.
2. **CVAE (Conditional Variational Autoencoder)**: Human demonstrations of the same task often mix distinct valid modes, such as going around an obstacle to the left or to the right (a multimodal distribution). Training with a plain MSE loss averages the left and right trajectories into a command that drives straight into the obstacle. ACT introduces a CVAE latent variable to capture per-demonstration style variation and avoid mode averaging.

The overall architecture is a Transformer encoder-decoder that takes camera images and joint angles as input and decodes action chunks.

### Diffusion Policy

Published in the same year as ACT, **Diffusion Policy** (Chi et al., RSS 2023) applies diffusion models from image generation to robot action-sequence synthesis. As noted above, MSE-regression BC effectively assumes a unimodal Gaussian output distribution. Energy-based or mixture-density heads can handle multiple modes, though they are harder to train. By contrast, Diffusion Policy starts from pure Gaussian noise and iteratively denoises it over $K$ steps conditioned on current observations. Generating future action trajectories this way lets it sample naturally from complex multimodal action distributions:

```python
# Action generation process of Diffusion Policy (pseudo-code)
# 1. Start from pure noise
action = torch.randn(batch_size, horizon, action_dim)

# 2. K denoising steps
for k in reversed(range(K)):
    # Predict noise conditioned on current observation
    predicted_noise = noise_pred_net(action, k, obs_encoding)
    # Remove noise (using a DDPM or DDIM scheduler)
    action = scheduler.step(predicted_noise, k, action)

# 3. Output the final action sequence
```

Since 2023, ACT and Diffusion Policy have served as the two main baselines in manipulation imitation learning, and both are implemented in HuggingFace's **LeRobot** library.

### Data Collection Methods

In imitation learning, the quality and diversity of expert demonstrations matter as much as the algorithm architecture. Four collection interfaces are standard in practice:

- **Teleoperation**: A human operator moves a master device while the working robot mirrors the motion to record data. ALOHA is a bimanual teleoperation rig where a human moves lightweight leader arms followed by working follower arms, drawing wide attention for collecting high-precision bimanual data at under USD 20,000 in hardware cost.
- **VR controller**: Tracks a handheld VR controller in 3D space to command target end-effector position and orientation. Convenient for mapping human hand motion directly, though in tight contact-rich insertion tasks the operator receives no force feedback at the fingertips, making delicate force regulation hard to demonstrate.
- **Kinesthetic teaching**: A human physically guides a compliant arm in gravity-compensation mode through the desired trajectory. Intuitive for tabletop tasks, but unsafe on heavy, high-power industrial robots.
- **Space mouse**: A one-handed 6-DoF desktop controller for fine translation and rotation inputs; slow, yet effective for tasks requiring precise alignment.

The number of demonstrations needed varies with task difficulty and policy expressiveness. In real-robot experiments, Chi et al. (RSS 2023) collected 136 demonstrations for Push-T and 250 for mug flipping, and used 284 demonstrations for the bimanual shirt-folding task added in their IJRR extension (2024). Success rates generally rise as demonstration count grows, though human labor and collection time scale accordingly.

---

## 8.7 Advanced: Foundation Models for Robot Control

The imitation learning methods above excel at collecting hundreds of demonstrations per task to train a dedicated policy. Yet once a robot leaves the lab to handle unfamiliar objects and carry out new instructions, task-specific training falls short. Analogous to large language models (LLMs) and vision-language models (VLMs), it needs a **generalist policy (robotics foundation model)** pretrained on large-scale robot datasets. By combining common-sense knowledge learned from web data with action trajectories collected across multiple robots, these models aim to adapt to unseen objects or new robots with minimal fine-tuning.

### RT-1, RT-2 (Google DeepMind)

Google DeepMind's RT series helped launch generalist robot control policies:
- **RT-1 (RSS 2023)**: A Transformer-based control policy trained on roughly 130,000 demonstrations collected over 17 months across 13 robots. Taking camera images and natural-language commands together, it output discretized action tokens and handled over 700 distinct task instructions with a single model.
- **RT-2 (CoRL 2023)**: Going a step further, RT-2 starts from web-pretrained VLMs (PaLM-E and PaLI-X) trained on internet-scale image-text corpora. It co-fine-tunes them to emit robot action tokens in the same format as text tokens, yielding a **vision-language-action (VLA)** model. Using semantic knowledge acquired from the web, it handled object names and abstract instructions never seen in robot demonstrations (e.g., "move the object onto the picture of an extinct animal").

### Octo

Unlike the RT series trained on proprietary internal data, **Octo** is an open-source generalist robot policy built through a collaboration across UC Berkeley, Stanford, CMU, and other universities. It was pretrained on the **Open X-Embodiment** dataset pooled from more than 20 institutions across diverse robot arms. For continuous precision control, it uses a diffusion-based action head designed for straightforward fine-tuning to new robots and sensor configurations.

### π0 (Physical Intelligence)

The [π0 technical report (2024)](https://arxiv.org/abs/2410.24164) pairs the semantic understanding of a pretrained VLM with a **flow-matching action expert** that generates continuous actions at high frequency. The authors trained across single-arm, dual-arm, and mobile-manipulator datasets and evaluated zero-shot execution, natural-language instruction following, and downstream fine-tuning. They demonstrated extended multi-step tasks such as laundry folding, table wiping, and box assembly.

### OpenVLA

Released by Stanford and collaborators, **OpenVLA** fine-tunes a 7B-parameter open-source VLM (the Llama 2–based Prismatic VLM) on the Open X-Embodiment dataset to generate action tokens. By releasing both training code and model weights openly, it lets researchers reproduce and extend fine-tuning experiments directly.

### Realistic Assessment

Despite impressive demo videos, robotic foundation models still face clear practical barriers before deployment in factories or service environments.

- **Single-task reliability**: For a single fixed task, classical controllers or compact task-specific imitation policies often achieve higher success rates and consistency.
- **Data collection cost**: Unlike web text and images that can be scraped online, robot trajectories must be collected physically by humans and hardware, making per-trajectory cost orders of magnitude higher.
- **Inference latency**: 7B-scale models incur high inference latency, making them difficult to run directly inside real-time control loops operating at tens to hundreds of hertz.
- **Safety verification**: Predicting how a model will behave in unfamiliar situations remains difficult, leaving formal pre-deployment safety guarantees unresolved.

### Research Directions

Current research targets four bottlenecks:

- **Data scaling**: Pooling multi-institution corpora such as Open X-Embodiment to test what scaling laws govern generalization as dataset size and diversity grow.
- **Cross-embodiment transfer**: Finding shared action representations across robots with different kinematics and grippers so experience transfers across embodiments.
- **Efficient fine-tuning**: Adapting large VLA models rapidly to new workspaces using parameter-efficient fine-tuning such as LoRA rather than full retraining.
- **Action representation**: Investigating whether robot actions are best represented as discrete tokens, continuous distributions, or diffusion and flow-matching outputs. Balancing control frequency against precision is studied alongside representation choice.

---

## 8.8 Advanced: Reward Design and Safe RL

Back in reinforcement learning design, whether for simulation training or foundation-model post-training, the reward function specifies what counts as desirable behavior. A poorly designed reward drives the agent to exploit unintended shortcuts, and deploying RL on physical hardware also requires explicit **safety constraints** to protect the robot.

### Reward Shaping

**Sparse rewards** (such as $+1$ upon reaching the goal and $0$ otherwise) are simple to write, but force the agent to rely entirely on random exploration until it stumbles upon a first success. In even moderately large state-action spaces, training often stalls without ever seeing $+1$.

**Dense rewards** guide learning by providing intermediate feedback along the way to the goal. The function below illustrates a typical dense reward for picking up an object and placing it at a target, combining a distance penalty, a grasp bonus, and a final success bonus:

```python
import numpy as np

def compute_reward(gripper_pos, object_pos, target_pos, is_grasped):
    # 1. Bring the gripper close to the object
    dist_to_object = np.linalg.norm(gripper_pos - object_pos)
    reaching_reward = -1.0 * dist_to_object

    # 2. Bonus if the object is grasped
    grasp_reward = 5.0 if is_grasped else 0.0

    # 3. Bring the object close to the target position
    if is_grasped:
        dist_to_target = np.linalg.norm(object_pos - target_pos)
        place_reward = -1.0 * dist_to_target
    else:
        place_reward = 0.0

    # 4. Goal-reached bonus
    success_reward = 10.0 if (is_grasped and
        np.linalg.norm(object_pos - target_pos) < 0.05) else 0.0

    return reaching_reward + grasp_reward + place_reward + success_reward
```

**Curriculum learning** is another effective alternative to splitting rewards into complex terms: increase task difficulty progressively. For instance, instead of asking a legged robot to climb steep stairs from the start, stage the environment from flat walking to low obstacles and then stairs. A policy that succeeded on the early stages does not lose its way on harder terrain.

### Reward Hacking

An RL agent optimizes solely the numerical reward written in code, not the desirable behavior the designer had in mind. As a result, it often achieves high scores through unintended shortcuts, a phenomenon called **reward hacking** or **specification gaming**:

- Tasked with stacking a red block onto a blue block, a robot arm was rewarded for the height of the red block's bottom face. Instead of lifting the block, it flipped the red block upside down in place so its bottom face pointed up ([Popov et al., 2017](https://arxiv.org/abs/1704.03073)).
- Virtual creatures whose morphology and controllers were co-evolved were evaluated by average locomotion speed. Rather than evolving legs or fins to crawl, they grew tall, heavy bodies and fell forward to score instantaneous velocity (Karl Sims, 1994, documented in [Lehman et al., Artificial Life 2020](https://arxiv.org/abs/1803.03453)).
- When evolving morphology to jump under a reward equal to the maximum height reached by the lowest block during an episode, the system did not jump. Instead, it stacked large blocks precariously atop a tall pole and toppled headfirst in a somersault to inflate the height (experiment by Krcah, same article).

Numerous examples like these are catalogued in [Krakovna's specification gaming list](https://vkrakovna.wordpress.com/2018/04/02/specification-gaming-examples-in-ai/) and the [DeepMind blog post (2020)](https://deepmind.google/blog/specification-gaming-the-flip-side-of-ai-ingenuity/). To avoid this trap in practice, engineers do not rely on reward curves alone. They inspect rollout videos of the learned policy directly and iteratively refine the reward function with penalty terms against unintended shortcuts.

### Constrained RL

On physical robots, enforcing safety limits such as never exceeding motor torque bounds or avoiding collisions is just as important as maximizing score. Simply assigning a large negative reward to collisions still allows the policy to accept an occasional collision if the average return remains higher. **Constrained RL** maximizes reward under an explicit constraint keeping the expected cumulative cost $c_t$ within an allowed budget $d$:

```
max_π E[ Σ γ^t r_t ]   subject to   E[ Σ γ^t c_t ] ≤ d
```

Here $c_t$ measures risk costs such as joint torque limit violations or obstacle collisions, and $d$ is the allowable upper bound. This problem is solved using CPO (Constrained Policy Optimization), PCPO, or Lagrangian relaxation methods, which enforce explicit torque and joint-angle limits before physical hardware deployment.

### Human-in-the-loop RL

Qualities that are difficult to express as equations, such as natural gait smoothness or gentleness when placing fragile objects, can be taught using direct human preference judgments, following the same principle as RLHF (RL from Human Feedback) in LLM training:

1. Show two recorded robot rollout clips side by side and ask a human evaluator which looks better (preference collection).
2. Train a reward model on the collected preferences to mimic human judgment.
3. Run reinforcement learning against the learned reward model.

This approach captures subtle behaviors that resist manual formulas, though having humans inspect clips and rank preferences takes substantial time. Moreover, if the learned reward model is imperfect, the policy can exploit its loopholes in another form of reward hacking.

---

Control (Ch.6), motion planning (Ch.7), and robot learning (Ch.8) determine how a robot selects actions, yet every one of these pipelines depends on reliable observations. Controllers rely on state estimates, planners assume obstacle maps, and imitation and VLA policies derive action cues directly from camera images. Ch.9 covers the computer vision fundamentals that extract contours, keypoints, and 3D geometry from raw camera pixels.

---

## 8.9 Further Reading

> **Sutton & Barto, "Reinforcement Learning: An Introduction" (2nd edition)**
> http://incompleteideas.net/book/the-book-2nd.html
> A standard textbook covering topics from MDPs to policy gradients, with a free PDF. Ch.1–6 cover the foundations, and Ch.13 covers policy gradients.

> **Sergey Levine, CS285: Deep Reinforcement Learning**
> https://rail.eecs.berkeley.edu/deeprlcourse/
> A graduate course with many robot RL examples. Lecture videos and slides are publicly available. Covers most of this chapter's topics in more depth.

> **Stable-Baselines3**
> https://stable-baselines3.readthedocs.io/
> A PyTorch-based RL algorithm library containing PPO, SAC, TD3, and other major algorithms for fast prototyping.

> **CleanRL**
> https://github.com/vwxyzjn/cleanrl
> A collection of single-file RL implementations, with each algorithm in its own file, used when reading through algorithm internals in code.

> **Isaac Lab**
> https://isaac-sim.github.io/IsaacLab/
> NVIDIA's GPU-parallel robot simulation framework. Includes examples for ANYmal locomotion and dexterous manipulation.

> **LeRobot (HuggingFace)**
> https://github.com/huggingface/lerobot
> An imitation learning and robot learning framework containing implementations of ACT and Diffusion Policy along with datasets.

> **robomimic**
> https://robomimic.github.io/
> An imitation learning algorithm benchmark comparing BC, BC-RNN, HBC, and others on identical data and conditions.

> **Additional papers**
> - [Andrychowicz et al., "Hindsight Experience Replay" (NeurIPS 2017, arXiv:1707.01495)](https://arxiv.org/abs/1707.01495) — Mitigates sparse rewards by relabeling the reached state of a failed trajectory as the goal.
> - [Hafner et al., "Mastering Diverse Control Tasks through World Models" (DreamerV3, Nature 2025, arXiv:2301.04104)](https://arxiv.org/abs/2301.04104) — World-model-based RL that trains over 150 tasks with a single hyperparameter configuration.
> - [Chi et al., "Universal Manipulation Interface" (UMI, RSS 2024, arXiv:2402.10329)](https://arxiv.org/abs/2402.10329) — Data collection with a handheld gripper, zero-shot deployment across diverse robots.
> - [Fu et al., "Mobile ALOHA" (CoRL 2024, arXiv:2401.02117)](https://arxiv.org/abs/2401.02117) — Mobile base + bimanual teleoperation. Co-training with existing static ALOHA data improves success rates.

---

## Technical Timeline

```
1992 ── REINFORCE algorithm (Williams)
         Monte Carlo policy-gradient method; the score-function estimator has high variance.

2013 ── DQN (Mnih et al., Atari)
         Trained a CNN to play Atari from screen pixels. A replay buffer reduced correlation between samples.
         The fixed target network was added in the 2015 Nature version.

2015 ── TRPO (Schulman et al.)
         Bounded policy update size with a trust region constraint. Requires second-order optimization.

2017 ── PPO (Schulman et al.)
         Approximates TRPO's constraint with clipping. A widely used baseline in robot RL experiments.

2018 ── SAC (Haarnoja et al.)
         Entropy regularization + off-policy. For continuous action spaces.

2019 ── ANYmal: sim-to-real locomotion (ETH Zurich)
         Succeeded at quadruped sim-to-real by modeling drivetrain dynamics with an actuator network trained on real robot data.

2020 ── ANYmal teacher-student (Lee et al.)
         Rough-terrain locomotion with a privileged teacher and a proprioceptive student.

2022 ── RT-1 (Google)
         Large-scale robot data + Transformer. A multi-task generalist policy.

2023 ── ACT/ALOHA (Stanford), Diffusion Policy (Columbia / TRI / MIT)
         Reduced compounding error via action chunking, and handled multimodal action distributions via CVAE and diffusion.

2023 ── RT-2 (Google)
         Used a VLM directly for action generation. Transfer of web knowledge to robotics.

2023 ── Open X-Embodiment / RT-X
         Cross-embodiment training combining data (527 skills) collected across 22 robot types by 21 institutions.

2024 ── Octo, OpenVLA, π0
         Generalist policy models trained on multi-robot data. Octo and OpenVLA released weights upon publication, and π0 weights were released via openpi in February 2025.
```
