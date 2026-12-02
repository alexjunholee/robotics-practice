# Ch.12 — Vision-Language-Action (VLA) & Embodied AI

The vision foundation models in Ch.11 segment scenes, estimate depth, and align images with natural language so a robot can interpret its surroundings. Perception alone, however, cannot complete a physical task. **Vision-Language-Action (VLA)** models take camera images together with a natural-language command such as "pick up the red cup and place it on the table" and output physical actions directly. They sit within **embodied AI**, the broader field concerned with intelligence that interacts with the physical world through a body.

## 12.1 VLA Concepts

Earlier robotic software split visual perception, language understanding, and action generation into separate modules: finding object coordinates from camera images, parsing commands with a language parser, and computing motion in a separate planner and controller. A **VLA** model handles all three roles inside a single unified neural network:

```
Input: image + natural-language command ("pick up the red cup")
Output: robot action (joint angles, gripper commands, etc.)
```

Because **embodied AI** agents act and learn through a physical body in real space, the field never separates perception from action. It also treats the **sim-to-real gap**, the mismatch encountered when moving policies learned in simulation onto physical hardware, as a central problem. Classifying a cat in an image involves only pixels. Touching a cup with a robot arm immediately brings gravity, friction, and collision forces into play, multiplying the physical variables the policy must handle.

> **Further reading**
> - [Google DeepMind Robotics Blog](https://deepmind.google/blog/) — official blog posts on RT-1, RT-2, PaLM-E, and more

## 12.2 Key Models and Research

VLA research took off once large language and vision models were coupled with robot control. Google DeepMind's RT-1, RT-2, and PaLM-E showed that web-scale knowledge can transfer to physical tasks. Open-weight releases such as OpenVLA and Octo then gave individual labs a practical way to run and fine-tune generalist robot policies directly. The same paradigm also expanded beyond object manipulation to autonomous driving and long-horizon task planning, as seen in LINGO and SayCan.

### 12.2.1 RT-1, RT-2 (Google DeepMind)

**RT-1 (Robotics Transformer 1)** is a Transformer model that takes images and instructions as input and outputs robot actions directly as discrete action tokens. It was trained on roughly 130K robot demonstration episodes spanning more than 700 tasks. Its successor, **RT-2 (Robotics Transformer 2)**, starts from vision-language models (VLMs) pretrained on web-scale image-text corpora such as PaLI-X and PaLM-E. Jointly fine-tuning that backbone on robot demonstrations enables the VLM to emit action tokens directly. The original paper tested how well semantic knowledge learned from web data transfers to real robot tasks. It also included *robot chain-of-thought* experiments in which the model writes out an intermediate plan in text before issuing an action.

Drawing on knowledge learned from web data, RT-2 handled objects and abstract instructions unseen in the robot training set zero-shot. It could even carry out requests requiring common-sense reasoning, such as "pick up the object representing an extinct animal."

> **Further reading**
> - [Google DeepMind — RT-2 Demo Video](https://deepmind.google/blog/rt-2-new-model-translates-vision-and-language-into-action/) — footage and commentary on RT-2 in action
> - [Brohan et al., "RT-1: Robotics Transformer" (RSS 2023)](https://arxiv.org/abs/2212.06817) — original RT-1 paper
> - [Brohan et al., "RT-2: Vision-Language-Action Models" (CoRL 2023)](https://arxiv.org/abs/2307.15818) — original RT-2 paper

### 12.2.2 PaLM-E

**PaLM-E** is a 562B-parameter Embodied Multimodal Language Model that pairs the PaLM (540B) language model with the ViT-22B vision encoder. By also accepting continuous robot-state vectors as input, it handles diverse robotic tasks within a single model. The authors also reported **positive transfer**: co-training on robot demonstrations alongside web images and text outperformed training on robot data alone.

> **Further reading**
> - [Driess et al., "PaLM-E: An Embodied Multimodal Language Model" (2023)](https://arxiv.org/abs/2303.03378) — original PaLM-E paper

### 12.2.3 OpenVLA

While RT-2 and PaLM-E demonstrated the potential of large generalist models, their weights were not released, leaving outside researchers unable to run them directly. **OpenVLA** lowered that barrier by releasing both its training code and model weights. Any lab with sufficient GPU resources can download the model, fine-tune it for its own robot hardware, and deploy it. Built on a 7B-parameter Llama 2 backbone, OpenVLA was trained on 970K episodes from the large multi-robot Open X-Embodiment dataset.

The example below loads OpenVLA through the HuggingFace interface and infers a 7-DoF robot action from the current camera image and a natural-language instruction. The `unnorm_key` argument on the last line rescales the model's normalized action output back to the physical units of a specific dataset.

```python
# OpenVLA inference example (HuggingFace interface from the official README)
import torch
from transformers import AutoModelForVision2Seq, AutoProcessor

processor = AutoProcessor.from_pretrained("openvla/openvla-7b", trust_remote_code=True)
vla = AutoModelForVision2Seq.from_pretrained(
    "openvla/openvla-7b",
    torch_dtype=torch.bfloat16,
    low_cpu_mem_usage=True,
    trust_remote_code=True,
).to("cuda:0")

instruction = "pick up the blue block and place it on the red target"
prompt = f"In: What action should the robot take to {instruction}?\nOut:"
inputs = processor(prompt, current_image).to("cuda:0", dtype=torch.bfloat16)  # current_image: PIL.Image
# 7-DoF action; unnorm_key selects the training dataset normalization statistics (e.g., BridgeData V2)
action = vla.predict_action(**inputs, unnorm_key="bridge_orig", do_sample=False)
```

The **RT-X** initiative behind OpenVLA brought together 21 institutions worldwide to pool data from 22 distinct robot embodiments into the unified **Open X-Embodiment** dataset and train cross-embodiment generalist policies.

Another open-source policy built on this dataset is **Octo**, trained on 800K trajectories from Open X-Embodiment. Even its largest variant has 93M parameters, making it far lighter than OpenVLA. It is also designed for rapid fine-tuning to new sensor suites and action spaces.

> **Further reading**
> - [OpenVLA GitHub](https://github.com/openvla/openvla) — code and model weights released
> - [Kim et al., "OpenVLA" (2024)](https://arxiv.org/abs/2406.09246) — OpenVLA paper
> - [Open X-Embodiment Collaboration, "Open X-Embodiment" (ICRA 2024)](https://arxiv.org/abs/2310.08864) — RT-X dataset paper
> - [Octo GitHub](https://github.com/octo-models/octo) — lightweight open-source robot policy model

### 12.2.4 Navigation and Long-Horizon Planning

Embodied AI extends beyond tabletop manipulation to mobile navigation and multi-step long-horizon task planning.

In autonomous driving, Wayve's **LINGO** family is a prominent example of bringing language into driving. **LINGO-1** is an open-loop model that narrates the vehicle's decisions and surrounding scene in natural language. Going a step further, **LINGO-2** operates as a closed-loop model, taking language instructions and visual inputs to control steering and acceleration directly.

For long-horizon household planning, **SayCan** offered a classic and clean solution. Given an abstract request such as "make me coffee," an LLM readily proposes a logical sequence like "1. grab a cup, 2. go to the coffee machine, 3. press the button...". Yet the LLM does not know the physical context, such as whether the robot is 3 m away from the cup or standing right in front of it, and easily proposes infeasible steps. SayCan resolves this by multiplying two scores for each candidate action:

- **Affordance function**: the probability that the robot can successfully execute that action from its current physical state
- **LLM score**: linguistic plausibility estimating how much that action contributes toward the final goal

Multiplying the two scores ensures that SayCan selects only actions that are both needed for the goal and physically executable right now.

> **Further reading**
> - [Ahn et al., "Do As I Can, Not As I Say: Grounding Language in Robotic Affordances" (CoRL 2022)](https://arxiv.org/abs/2204.01691) — SayCan paper
> - [SayCan project page](https://say-can.github.io/) — includes demo videos

## 12.3 World Models

Whereas the VLA models above map observations directly to actions, another approach first simulates internally how the world will change if the robot takes a given action. A **world model** predicts the next state or future observations from the current state and an action. Rolling out candidate actions inside a world model before testing them on a physical robot greatly reduces the risk of moving or damaging expensive hardware. World models are therefore widely used to generate synthetic trajectories in model-based reinforcement learning (RL) and to screen unsafe actions before execution.

World models are also actively studied in autonomous driving. Wayve's **GAIA-1** generates future driving video conditioned on steering and speed actions. **DriveDreamer** incorporates road structure, combining HD maps and 3D bounding boxes with vehicle actions to produce realistic driving video, and can also alter weather or time of day via text prompts. Rather than operating over raw high-dimensional pixels, **MILE** jointly learns future-state prediction and a driving policy inside a compressed latent-space world model.

Mathematically, a world model is a nonlinear, high-dimensional extension of the state-space models used in control engineering. Replacing the matrices A and B in a linear state-space system `x_{t+1} = Ax_t + Bu_t` with deep neural networks and operating over a learned latent state instead of raw sensors gives the core structure:

```
z_{t+1} = f(z_t, a_t)     # Dynamics model (current state + action → next state)
o_t = g(z_t)              # Observation model (latent state → observation)
r_t = h(z_t, a_t)         # Reward model (reward prediction)
```

Here the dynamics model `f` predicts state transitions over time, while the observation model `g` and reward model `h` reconstruct the sensor image and expected reward at that state. With all three components in place, the robot can run thousands of simulated rollouts in latent space to choose the best action without touching the real environment.

> **Further reading**
> - [Hu et al., "GAIA-1: A Generative World Model for Autonomous Driving" (2023)](https://arxiv.org/abs/2309.17080) — Wayve's world model paper
> - [Wang et al., "DriveDreamer" (2023)](https://arxiv.org/abs/2309.09777) — driving-scenario generation paper
> - [Yannic Kilcher — World Models Explained](https://www.youtube.com/watch?v=dPsXxLyqpfs) — video explainer on world models

## 12.4 End-to-End vs Modular

A central architectural choice when designing a robotics or autonomous driving system is **end-to-end** versus **modular**: whether to bind perception, prediction, planning, and control into one large neural network or divide them into separate functional blocks.

An **end-to-end** architecture passes raw sensor inputs through a single neural network directly to action outputs such as steering or joint torques:

```
sensor input → [single neural network] → action output
```

This avoids information loss across hand-designed intermediate representations, such as bounding boxes or occupancy grids, and keeps the pipeline simple. In return, internal decision-making is hard to inspect, reducing interpretability, and training requires massive datasets to reach reliable performance. Early autonomous driving systems such as NVIDIA PilotNet and versions of Tesla FSD from v12 onward exemplify this branch. For FSD v12, Tesla's release notes stated a shift to a single end-to-end neural network for city driving.

Even within end-to-end autonomous driving, internal structures vary widely. **UniAD** (CVPR 2023 Best Paper) integrates detection, tracking, mapping, prediction, and planning modules inside one network and trains them jointly toward the final driving plan, while still exposing intermediate module outputs for external inspection. **VAD** (2023) compresses the scene into a vectorized geometric representation instead of a dense raster map to cut planning compute. **GenAD** (2024) uses a generative model to predict future trajectories for surrounding vehicles and the ego vehicle together.

A **modular** stack instead divides system responsibilities clearly, following traditional engineering design:

```
sensors → [perception] → [prediction] → [planning] → [control] → action
```

Each module can be developed, unit-tested, and debugged independently with transparent operation. However, passing only fixed interfaces (such as lists of object coordinates) between modules can discard fine visual cues and makes joint end-to-end optimization across the full system difficult. Open-source autonomous driving stacks such as **Apollo** and **Autoware** follow this modular design.

In practice, many deployed systems adopt a **hybrid** architecture rather than either extreme. One common pattern pairs deep learning or VFM models for perception with verified model-based optimization for planning and control. Another, as in UniAD, preserves explicit module boundaries inside an end-to-end differentiable network to balance both strengths.

> **Further reading**
> - [Hu et al., "Planning-oriented Autonomous Driving (UniAD)" (2023)](https://arxiv.org/abs/2212.10156) — CVPR 2023 Best Paper
> - [Jiang et al., "VAD" (2023)](https://arxiv.org/abs/2303.12077) — vectorization-based autonomous driving
> - [Tesla AI Day 2022 Presentation](https://www.youtube.com/watch?v=ODSJsviD_SU) — presentation explaining the pre-FSD v12 perception (occupancy network) and planning modules, for comparison with the modular and hybrid designs above

### End-to-End vs Modular: The 2026 Reality

Even with active academic demonstrations of end-to-end policies, deployed robotics and commercial systems continue to rely on modular or hybrid architectures for clear engineering reasons. Ultimately, the application domain and safety verification requirements determine which structure fits.

- **Debugging**: When a robot drops a cup on a table, a modular system lets engineers inspect intermediate outputs in sequence and narrow down the cause immediately, such as depth estimation drifting by 5 cm or grasp planning producing a flawed pose. In an end-to-end model, only the input image and final joint values are visible, so tracing the failure takes far longer.
- **Safety guarantees**: Modular architectures make it straightforward to insert explicit safety checks such as velocity limits and collision monitors between stages. When using an end-to-end model, a separate safety monitoring layer must be appended after the network output.
- **Partial updates**: To improve perception alone, a modular system allows swapping out only the perception module. In an end-to-end architecture, changes propagate through the entire behavior, so modifying part of the network can require retraining and revalidating the whole model from scratch.
- **Data efficiency**: Pure end-to-end training demands massive demonstration datasets, as seen in the roughly 130K episodes used for RT-1 and 970K for OpenVLA. Collecting real-robot demonstrations at that scale in a single lab requires heavy hardware and human-hour investment.

The Local/Global Module design in Ch.18 is likewise a hybrid configuration reflecting these practical constraints. It uses VFMs for semantic perception while placing real-time planning and control on explicit modules and safety checks to ensure stability. For end-to-end models to gain broader adoption in deployed systems, they must learn effectively from smaller datasets and prove debuggability and safety guarantees under the verification standards each application demands.

## 12.5 Spatial AI + VLA Integration

The **2-Module Architecture** makes the hybrid design philosophy from the previous section concrete in terms of timescales. VLA models excel at breaking long-horizon tasks such as "bring me coffee from the kitchen" into subgoals, but their inference is slow. Avoiding people or doorframes and maintaining balance, by contrast, require millisecond-level reactions. Linking two hierarchical modules that run at different frequencies bridges this gap.

In this two-module setup, each layer takes on a distinct role:

- **Local (Fast) Perception**: processes geometric quantities, such as depth, obstacles, and robot pose, at high rates (**10–100 Hz**), using classical geometric algorithms or lightweight onboard learned models to minimize latency.
- **Global (Heavy) Understanding**: processes high-level semantic information, such as object categories, spatial context, and task sequence, via VFM and VLA models running on a server or cloud backend (**1–10 Hz**).

In a navigation and manipulation scenario, the two layers coordinate as follows:

```
1. Local: real-time obstacle avoidance, odometry
2. Global: "find a cup in the kitchen and bring it to the table"
   - Recognize the cup with a VLM
   - Plan a route on the semantic map
3. Local receives Global's waypoints and carries out the actual motion
```

In this setup, the Global module handles heavy reasoning to set the overall strategy and waypoints, while the Local module follows those commands with real-time obstacle avoidance and safe trajectory tracking.

## 12.6 Sim-to-Real & Simulation Platforms

Whether a policy is a VLA or a modular stack, training it requires massive amounts of experience data. Running physical robots tens of thousands of times is slow, expensive, and risks damaging hardware through falls or collisions. Robotics workflows therefore rely on **sim-to-real** transfer, training policies thoroughly in a simulator before deploying them on hardware. A primary technique for narrowing this sim-to-real gap is **Domain Randomization**, which randomly perturbs textures, lighting, and physical parameters across training episodes. Details on target parameters and range-tuning strategies appear in §12.9 (see also §8.5).

The choice of simulation platform also depends clearly on the goal and nature of the research:

- **NVIDIA Isaac Sim/Lab**: uses GPU-accelerated physics simulation to run thousands of virtual environments in parallel for large-scale reinforcement learning. **Isaac Lab** provides an integrated framework built on top of it for robot learning research.
- **AI2-THOR** (Allen Institute): models detailed indoor household scenes such as kitchens and living rooms, well suited for manipulation tasks such as opening, picking, and moving objects.
- **Habitat** (Meta): trains high-speed navigation on large-scale 3D scans of real interiors (such as Matterport3D and Gibson) and benchmarks performance through the Habitat Challenge.
- **MuJoCo**: computes fast, numerically stable contact dynamics for multi-joint robots and has long served as a standard in robot-arm manipulation and quadruped/biped locomotion control. Acquired by DeepMind in 2021, it was open-sourced in 2022.

> **Further reading**
> - [NVIDIA Isaac Lab Documentation](https://isaac-sim.github.io/IsaacLab/) — a simulation framework for robot learning
> - [AI2-THOR Documentation](https://ai2thor.allenai.org/) — indoor-environment simulator
> - [Habitat Documentation](https://aihabitat.org/) — Meta's embodied AI platform
> - [Tobin et al., "Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World" (2017)](https://arxiv.org/abs/1703.06907) — original Domain Randomization paper

## 12.7 Advanced: Imitation Learning

Policy learning for VLAs and embodied control in simulation or on physical robots generally follows either **reinforcement learning (RL)** or **imitation learning (IL)**. These two paradigms differ sharply in how they collect data, design learning signals, and manage exploration risks on hardware.

Ch.8 (§8.6) covers the fundamentals of **Behavioral Cloning (BC)**, the compounding error caused by distribution shift, and the **DAgger** algorithm for correcting it. To reduce the burden of querying an expert at every step, practical studies often use human-in-the-loop variants such as **HG-DAgger** and **ThriftyDAgger**, where a human intervenes to correct the policy only when the robot enters a risky or uncertain state.

The table below compares the practical trade-offs between RL and IL across four criteria, though actual sample requirements and safety depend on the specific algorithm, simulator fidelity, and demonstration quality:

| Criterion | RL | IL |
|------|----|----|
| Sample efficiency | may require extensive environment interaction | depends on the number and diversity of expert demonstrations |
| Reward function | must be designed directly (reward engineering) | replaced by expert demonstrations |
| Safety | dangerous actions possible during exploration | imitates expert, so relatively safe |
| Sim-to-Real | reward function's sim-real gap is also a problem | using real demo data reduces the gap |

A major reason imitation learning is widely used in robotics is the **difficulty of reward engineering**. For example, if the reward for "grasp the cup" is simply the distance between gripper and cup, the robot can learn a shortcut policy that stops right beside the cup. Conversely, giving a reward only when the cup is lifted creates a sparse-reward problem with no learning signal until the robot succeeds by chance. Imitation learning bypasses this brittle reward design by using human demonstration trajectories directly as the training signal.

> **Further reading**
> - [Ross et al., "A Reduction of Imitation Learning and Structured Prediction to No-Regret Online Learning" (2011)](https://arxiv.org/abs/1011.0686) — original DAgger paper
> - [Florence et al., "Implicit Behavioral Cloning" (CoRL 2021)](https://arxiv.org/abs/2109.00137) — paper addressing BC's multi-modality limitations with energy-based models
> - Zare et al., "A Survey of Imitation Learning: Algorithms, Recent Developments, and Challenges" (IEEE Trans. Cybernetics, 2024) — a survey of IL

## 12.8 Advanced: Diffusion Policy

While imitation learning avoids manual reward design, simple supervised Behavioral Cloning breaks down when multiple valid actions exist. **Diffusion Policy** (Chi et al., RSS 2023) addresses this limitation and has become a standard tool in robot manipulation research. Like BC, it trains on expert demonstrations, but it replaces direct regression with a **denoising diffusion** process for representing and generating actions.

Standard BC predicts a single deterministic action `π_θ(s) → a` for a given state `s`. Yet real manipulation tasks frequently exhibit **multi-modality**, where several distinct actions are valid in the same situation, such as routing around a cup in the middle of a table either to the left or to the right. Trained with mean squared error (MSE) loss, deterministic BC outputs the arithmetic mean of the left and right paths and drives straight into the cup. Gaussian mixture models (GMMs) can represent multiple modes, but they require fixing the number of modes in advance.

Without pre-specifying a mode count, Diffusion Policy starts from random noise and progressively removes noise through denoising to capture complex multi-modal distributions directly:

```
1. Start from random noise a_T ~ N(0, I) (T = diffusion steps)
2. Denoise iteratively conditioned on the current observation s:
   a_{t-1} = denoise_θ(a_t, s, t)    for t = T, T-1, ..., 1
3. The final a_0 is the action trajectory to execute
```

The `a_0` produced here is not a single-step action, but an action trajectory `[a(0), a(1), ..., a(H)]` covering several future steps. The parenthesized index denotes execution time on the physical robot, distinct from the diffusion step subscript `t` in the pseudocode above. In physical robot control, the robot executes only the first few steps of the generated trajectory and replans from the latest observation. This receding-horizon loop keeps the controller reactive.

Generating an entire action sequence at once yields temporally smooth motion across steps. Training with a noise-prediction (denoising) loss, as in image diffusion models, is also stable. However, running 10–100 denoising passes at every inference step is heavy for control loops well above 100 Hz, so practical deployments use accelerated samplers such as DDIM or consistency distillation to cut step counts sharply.

Chi et al. reported an average improvement of 46.9% over prior baseline methods across 12 manipulation tasks from four benchmarks. This gain was measured under the specific task definitions, evaluation metrics, and baselines selected in that study.

> **Further reading**
> - [Chi et al., "Diffusion Policy: Visuomotor Policy Learning via Action Diffusion" (RSS 2023)](https://arxiv.org/abs/2303.04137) — original Diffusion Policy paper
> - [Diffusion Policy project page](https://diffusion-policy.cs.columbia.edu/) — code, demos, videos
> - [Ho et al., "Denoising Diffusion Probabilistic Models" (NeurIPS 2020)](https://arxiv.org/abs/2006.11239) — foundational diffusion-model paper

## 12.9 Advanced: Sim-to-Real Transfer

Even when a policy learned via Diffusion Policy or RL runs smoothly in simulation, deploying it on physical hardware often exposes unexpected errors and oscillation. Four main strategies are used in practice to narrow this sim-to-real gap:

**1. Domain Randomization (DR)**

If a simulator cannot replicate reality faithfully, Domain Randomization varies the simulated environment across episodes so the real world appears as one more sample within that distribution. Policy training perturbs both the physical parameters covered in Ch.8 (§8.5) and the visual factors from Ch.10 (§10.11):

- **Visual**: textures, lighting direction and intensity, camera pose and field of view, and backgrounds.
- **Physical**: friction coefficients, moments of inertia, link masses, and joint damping.
- **Dynamics**: actuator latency, sensor noise, and control period.

Choosing the randomization bounds requires balance: overly wide ranges make the policy overly conservative or prevent training from converging, whereas overly narrow ranges leave real physical properties outside the simulated support. In practice, engineers start with narrow bounds around nominal values measured on the physical robot and widen them gradually to tune the sweet spot.

**2. System Identification (SysID)**

Rather than randomizing broadly, SysID calibrates the simulator precisely to match the physical robot. Data are collected by running fixed trajectories on the real robot, and simulator parameters `φ` are optimized so simulated responses match real measurements:

```
1. Execute a specific trajectory on the real robot to collect data
2. Optimize the simulator's parameters φ:
   φ* = argmin_φ || f_sim(φ) - f_real ||^2
3. Train the policy in the calibrated simulator
```

While SysID calibrates parameters explicitly modeled in the simulator's physics engine, unmodeled effects outside that model, such as cable compliance or microscopic surface deformation during contact, still remain as a gap.

**3. Real-to-Sim-to-Real (R2S2R)**

Rather than treating SysID and policy training as a single-pass, one-way pipeline, R2S2R links them into an iterative feedback loop. Real failure cases and rollout logs from hardware deployment are fed back to refine the simulator across cycles. Whenever Domain Randomization is applied alongside R2S2R, record which parameters are perturbed and over what ranges at each stage to preserve reproducibility:

```
1. Collect a small amount of real data
2. Use the real data to calibrate the simulator (SysID) or model the discrepancy
3. Train a policy in the calibrated simulator
4. Apply the learned policy to the real robot
5. (Repeat) recalibrate the simulator with the real-world results
```

**4. Judging Whether Transfer Succeeded**

The most basic quantitative metric for evaluating deployment on a physical robot is **success rate**. Run the same task repeatedly under matched conditions in simulation and on hardware, then compare the two rates:

- **Sim success rate ≈ Real success rate**: indicates successful transfer if both rates are high and failure modes also resemble each other. If both are low, such as 20%, similar numbers mean little, so check absolute performance and trial counts together.
- **Sim >> Real**: signals a substantial remaining sim-to-real gap, calling for wider DR bounds or recalibrated SysID parameters.
- **Sim < Real**: usually indicates that simulator randomization or disturbances were configured more conservatively and harshly than the real environment.

For finer-grained evaluation, engineers also inspect how closely joint trajectories match simulation and how contact-force distributions during grasping diverge from simulated predictions.

While VLAs, imitation learning, and sim-to-real transfer connect visual-language instructions to physical actions, reliable manipulation and navigation still require 3D geometric perception. To avoid a cup and grasp its handle accurately, or traverse a large building without getting lost, a robot must recover 3D positions, surface geometry, and spatial structure beyond 2D image pixels. Ch.13 turns to the 3D vision representations that supply this spatial geometry, from point cloud basics to 3D Gaussian Splatting and 3D Scene Graphs.

> **Further reading**
> - [Tobin et al., "Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World" (2017)](https://arxiv.org/abs/1703.06907) — original DR paper
> - Muratore et al., "Robot Learning from Randomized Simulations: A Review" (Frontiers in Robotics and AI, 2022) — a systematic treatment of DR
> - [Hanna & Stone, "Grounded Action Transformation for Robot Learning in Simulation" (AAAI 2017)](https://ojs.aaai.org/index.php/AAAI/article/view/11044) — transfer methodology
> - [NVIDIA Isaac Lab Tutorials](https://isaac-sim.github.io/IsaacLab/) — hands-on DR/SysID pipelines

> **Additional papers (3D/spatial understanding + benchmarks)**
> - [Hong et al., "3D-LLM: Injecting the 3D World into Large Language Models" (NeurIPS 2023, arXiv:2307.12981)](https://arxiv.org/abs/2307.12981) — feeds 3D scenes into an LLM to train 3D captioning, QA, and navigation
> - [Chen et al., "SpatialVLM: Endowing Vision-Language Models with Spatial Reasoning" (CVPR 2024, arXiv:2401.12168)](https://arxiv.org/abs/2401.12168) — adds spatial reasoning about distance/size to VLMs
> - [Nasiriany et al., "RoboCasa: Large-Scale Simulation of Everyday Tasks for Generalist Robots" (RSS 2024, arXiv:2406.02523)](https://arxiv.org/abs/2406.02523) — 100 kitchen tasks, 150+ object categories. A household-robot benchmark
> - [Puig et al., "Habitat 3.0: A Co-Habitat for Humans, Avatars, and Robots" (ICLR 2024, arXiv:2310.13724)](https://arxiv.org/abs/2310.13724) — human-robot coexistence simulation. Social navigation, collaborative tasks

> **Technical Timeline: VLA & Embodied AI**
> - **~2015**: Task-specific imitation learning and single-object grasping research.
> - **2017–**: Sim-to-real transfer via Domain Randomization gains momentum alongside MuJoCo and PyBullet benchmarks.
> - **2021–**: Language-conditioned robot control: CLIPort (CoRL 2021) uses the vision-language model CLIP, and SayCan (CoRL 2022) uses an LLM.
> - **2022–**: Foundation-model robot policies emerge (RT-1, RT-2, PaLM-E), alongside the Open X-Embodiment dataset.
> - **2024–**: Open-weight and open-code VLAs (OpenVLA, Octo, π0) appear, alongside research on world-model planning, end-to-end autonomous driving (UniAD and VAD in 2023, GenAD in 2024), and modular or hybrid designs.
