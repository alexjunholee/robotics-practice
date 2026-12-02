# Ch.1 — Introduction: What Is Spatial AI?

## 1.1 Defining Spatial AI

When AI moves from classifying images on a screen to operating in the physical world on wheels or wings, it faces an entirely new set of questions. **Spatial AI** refers to artificial intelligence techniques that enable a machine to understand 3D space and move autonomously within it. Any machine carrying out tasks in 3D space must be able to answer four questions:

- "Where am I right now?" (Localization)
- "What does the surrounding environment look like?" (Mapping)
- "What is that object, and where is it?" (Object Detection & Localization)
- "How do I reach the destination?" (Navigation & Planning)

A typical image classification model finishes its job once it determines, "Is there a cat in this image?" Spatial AI has to go a step further and compute: "How many meters away is that cat, which way is it heading, and what path should I take to pass without colliding with it?"

Answering these questions requires technologies from several disciplines working together in a single pipeline. Computer vision extracts semantic and geometric information from camera images, while 3D vision estimates depth and processes point clouds (sets of 3D points). Simultaneous localization and mapping (SLAM) estimates the current pose while building a map of the surroundings. Deep learning learns patterns from data for recognition and prediction, and sensor fusion combines information from multiple sensors with different characteristics.

All of these techniques run into the same problem: uncertainty. In *Probabilistic Robotics* (§1.1), Thrun, Burgard, and Fox (2005) list five reasons robots cannot avoid it. First, the real environment is hard to predict and changes from moment to moment. Second, sensors are limited in range and resolution and always carry noise. Third, motors do not move exactly as commanded because of control noise and mechanical wear. Fourth, mathematical models of the robot and environment are always approximations of reality. Fifth, real-time constraints force algorithms to choose approximate solutions instead of exact optima. Probabilistic algorithms, from Bayes filters to modern SLAM, emerged specifically to handle this uncertainty directly (see Ch.3 §3.9–3.11, Ch.14 §14.16).

> **Further reading**
> - [Andrew Davison — From SLAM to Spatial AI (MIT Robotics)](https://www.youtube.com/watch?v=BRRtlR0C_CY) — Prof. Andrew Davison's MIT Robotics seminar talk explaining how SLAM is expanding toward Spatial AI.
> - [FutureMapping paper (arXiv:1803.11288)](https://arxiv.org/abs/1803.11288) — Davison's 2018 position paper arguing that SLAM will evolve into Spatial AI perception combining geometry and semantics, examining both its computational structure and the co-design of algorithms, processors, and sensors.
> - [Cyrill Stachniss — SLAM Course (2013)](https://www.youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_) — Prof. Cyrill Stachniss's graduate-level SLAM lectures from the University of Freiburg, systematically covering EKF-SLAM, FastSLAM, and graph SLAM.

## 1.2 Application Domains

The core questions Spatial AI asks are the same, but the sensors and algorithms that matter most vary widely with the robot's operating environment and mission. An autonomous vehicle driving in a city centers on long-range LiDAR and multi-sensor fusion. By contrast, an indoor service robot or an AR device relies more heavily on low-power cameras and visual-inertial odometry (VIO). The table below lists the central problems for each major application domain.

| Field | Example applications |
| --- | --- |
| Autonomous driving | Vehicle localization, obstacle detection, path planning |
| Service robots | Indoor navigation, object manipulation, human collaboration |
| Drones | Autonomous flight, 3D map generation, inspection/delivery |
| AR/VR | Spatial tracking, virtual object placement, hand tracking |
| Industrial automation | Logistics robots, quality inspection, assembly automation |

Because required precision and compute resources differ from one domain to another, even the same technique has to be redesigned to fit field conditions.

## 1.3 Why Robotics Is Hard

"With large-scale AI models advancing this fast, won't robotics problems all be solved before long?" That question comes up often in the field. Even as AI performance improves, robotics remains hard because robots move in the **physical world** outside the screen.

- **Irreversible physical consequences**: A minor bug in code that leads to a physical collision can destroy expensive hardware or injure someone. A broken sensor or an injured person cannot be undone with `Ctrl+Z`.
- **Slow experiment cycles**: A single experiment takes minutes to tens of minutes, because you have to update and upload the code, reset the workspace, ensure safety, run the trial, and visually inspect the outcome.
- **Harsh real-world data**: Real sensor streams are constantly degraded by backlighting, motion blur, drift, and dropped frames. Models that run cleanly on curated datasets frequently fail right away in the field.
- **Uncompromising real-time constraints**: Functions that must react immediately, such as obstacle avoidance, must be accurate and guaranteed to produce an answer within a fixed time budget.
- **Long-tail edge cases**: Even a rare edge case that occurs once in ten thousand trials leads straight to a collision or safety incident in the physical world.
- **The sim-to-real gap**: Friction coefficients, inertia, and sensor noise in a simulator are only approximations of reality. As small errors accumulate, a physical robot moves along a trajectory completely different from what was seen in simulation.

The contrast between conventional software engineering and robotics becomes clear side by side:

| General software | Robotics |
|---|---|
| Bug → log → fix → redeploy | Bug → crash → damage → repair → retry |
| Iteration in seconds | Iteration in minutes to tens of minutes |
| Structured inputs | Sensor data riddled with noise |
| 99% accuracy is excellent | 99.9999% may not be enough |
| Response lag → inconvenience | Response lag → accident |
| Same input → same output | Same code, different results depending on environment |

Granted, as AI models advance, object recognition accuracy improves and understanding of natural-language commands broadens. However, scaling up model size does not remove the constraints in the table's right column: slow experiment speed, sensor noise, real-time latency, and hardware damage risk. Ultimately, even a learned model only works in the field when integrated tightly with hardware design, sensor calibration, real-time software, and safety mechanisms.

### What Roboticists Do in the AI Era

In an era when AI writes code, summarizes papers, and even suggests experiment ideas, the roboticist's role becomes sharper rather than smaller. Even if tools generate the code, overall system responsibility and design judgment still belong to a human.

- **Problem definition**: AI excels at quickly solving a problem that has already been specified. However, deciding which problem needs solving in the first place, which sensor suite fits the environment, and what accuracy-versus-cost trade-off is acceptable for the application falls to someone who knows the field. (*The general framework for problem definition is covered in [Research Notes Ch.1](../../research-notes/guide.html#chapter-1) and [Research Notes Ch.2](../../research-notes/guide.html#chapter-2) (Korean only).*)
- **System integration**: Tying perception modules, control modules, the communication stack, and physical hardware together so they run as one coherent system. The engineer still has to design the interfaces between modules, time synchronization, and exception handling directly.
- **On-site inspection**: Whether a cable has come slightly loose, dust has settled on a camera lens, or a motor is overheating is hard to tell from a remote terminal screen alone. Someone still has to stand in front of the robot and inspect the hardware directly by sight and touch.
- **Judging reliability**: Even when a model reports "99% accuracy," the engineer must examine what denominator that number was computed against and what kinds of failures make up the remaining 1%. For a task where a single failure can cause human injury, 99% is nowhere near enough; for a task where the robot can simply retry in place after a failure, it may be sufficient. Ultimately, weighing the frequency and cost of failure to decide whether to deploy the system is a human decision.

## 1.4 Learning Sequence

The most common mistake when studying Spatial AI is jumping straight into the latest deep learning or vision-language-action (VLA) papers. If you run a modern pipeline without the fundamentals, you will not be able to tell whether an algorithm fails on a given scene because of an assumption in the math or a physical limit of the sensor. Build from the ground up in this order instead:

```
Mathematical foundations → Sensors → Computer vision basics → SLAM → Deep learning → VFM/VLA → Lab direction
```

Understanding the equations in a SLAM paper requires mathematical foundations in linear algebra, probability, and optimization, and tracing why an algorithm fails in the field requires knowing sensor characteristics. This sequence follows that causal order.

### Staged Learning Path

Adjust the pace to match your background, though it is much faster in the long run not to skip earlier stages altogether.

**Entry stage — learning the tools**

First learn the basic tools used in research and development so you can read existing code, run it, and interpret its outputs on your own.

1. **Reading C++ code** — Even if you cannot write it fluently from scratch at first, being able to follow code structure and edit the necessary parts is enough.
2. **Python basics** — Used mainly for deep learning training scripts, data preprocessing, and visualization, and the easiest language for collaborating with AI agents.
3. **Linear algebra and probability/statistics refresh** — Reorganize undergraduate concepts around robot coordinate transformations and state estimation problems (see Ch.3).
4. **ROS2 basics** — Learn topics, services, actions, and launch file structure, which form the core of the standard robot framework used in labs.
5. **Git usage** — Most lab codebases are managed with Git, so learn the `branch`, `merge`, and `rebase` workflow.

For these tools to stick, you need hands-on practice running code. At the entry stage, build familiarity with the three exercises below:
- Build an image processing pipeline in OpenCV (read → filter → feature extraction → visualization)
- Write a simple ROS2 node (publisher/subscriber)
- Calibrate a camera using a chessboard pattern

**Intermediate stage — practicing the core techniques**

Once the basic tools feel familiar, run core Spatial AI algorithms yourself, analyze what drives performance, and read papers alongside your experiments.

1. **Deep learning basics (PyTorch)** — Because most research code is released in PyTorch, you should be able to work with tensor operations, automatic differentiation, training loops, and model composition.
2. **Object Detection (YOLO family)** — Start with bounding boxes. Then learn standard concepts such as non-maximum suppression (NMS), which keeps one box among overlapping candidates, and mean average precision (mAP), which averages AP across classes.
3. **Understanding Visual SLAM (ORB-SLAM3)** — Run a representative feature-based SLAM system yourself and trace its internal code flow.
4. **Point cloud processing (Open3D)** — Practice filtering, registration, and visualization to build a feel for handling 3D point data.
5. **Understanding and using Vision Foundation Models (VFMs: DINOv2, SAM)** — Examine how large-scale pretrained models change hand-crafted feature methods and classical perception pipelines.

To connect theory and open-source code to real data, try the following benchmarks and evaluation tasks:
- Run benchmark experiments on the KITTI dataset
- Fine-tune YOLOv8 on a dataset you collected yourself
- Run ORB-SLAM3 and analyze the trajectory
- Evaluate SLAM accuracy on the TUM RGB-D dataset

**Advanced stage — first steps as a researcher**

Once you can work with the core techniques, move beyond running someone else's code and go through the full research cycle yourself: reading papers, forming hypotheses, running experiments, and writing up results.

1. **Reading and implementing papers** — Read at least 1–2 papers per week consistently, and for key papers download the public code to inspect the internal implementation.
2. **Experimenting with new ideas** — Observe where existing methods break down, formulate a hypothesis about the cause, and design experiments to improve them.
3. **Benchmark evaluation** — Learn the standard evaluation protocols and metrics accepted in the field so performance comparisons are fair.

At the advanced stage, focus on building reproducibility and validation skills that hold up outside your own lab:
- Analyze a recent paper's code and reproduce its results
- Test your own idea experimentally and compare it quantitatively
- Write a paper aiming for a conference workshop submission

> **Further reading**
> - [Missing Semester of Your CS Education (MIT)](https://missing.csail.mit.edu/) — An MIT course teaching practical tools used directly in research, such as Git, the shell, and debugging.
> - [ROS2 official tutorials](https://docs.ros.org/en/jazzy/Tutorials.html) — Official learning material based on ROS2 Jazzy LTS.
> - [Andrej Karpathy — Neural Networks: Zero to Hero](https://www.youtube.com/playlist?list=PLAqhIrjkxbuWI23v9cThsA9GvCAUhRvKZ) — A lecture series that teaches neural networks by implementing them from scratch.

## 1.5 Prerequisite Checklist

Check your readiness before starting research or a project, though you do not need every item mastered from the outset. Items are split into **Required** skills needed immediately to read lab code and run it on a server, and **Recommended** foundations you can build alongside later chapters.

**Required**:
- [ ] Ability to read C++
  - Much of a lab's core software (SLAM, real-time control, ROS packages) is written in C++. Modifying open-source projects like ORB-SLAM3 or LOAM for your own setup requires reading C++ code and understanding its structure.
- [ ] Basic Linux commands (cd, ls, cp, mv, grep)
  - Most lab development environments and GPU servers run on Ubuntu. Connecting to a remote server over SSH to run experiments and search through logs requires comfort in the terminal.
- [ ] Basic Git usage (clone, commit, push, pull)
  - Experiment version control, downloading paper codebases, and sharing code with teammates all happen through Git. Using `clone` to pull and run a GitHub repository is part of daily work.

**Recommended**:
- [ ] Python basics (functions, classes, modules)
  - Because AI agents generate Python code well, typing everything from scratch is becoming less common, yet you still need to read the logic of generated code and spot mistakes.
- [ ] Basic NumPy usage
  - Matrix operations, broadcasting, and indexing come up constantly whenever you preprocess sensor data and transform coordinates.
- [ ] Linear algebra basics (matrix operations, eigenvalues)
  - 3D coordinate transformations, camera projection models, and nonlinear optimization are all written in the language of linear algebra. To grasp what an equation means, you need to understand how matrices transform space geometrically (see Ch.3).
- [ ] Probability/statistics basics (normal distribution, Bayes' theorem)
  - Sensor noise modeling, state estimation, and filtering are all framed in probability. Expressing "how much should I trust the sensor measurement that just arrived?" in equations requires probabilistic concepts.
- [ ] Calculus basics (partial derivatives, chain rule)
  - Gradient descent, Jacobians (matrices of partial derivatives), and optimization algorithms rely on differentiation. Both backpropagation in deep learning and bundle adjustment in SLAM compute solutions through derivatives.

> **Further reading**
> - [3Blue1Brown — Essence of Linear Algebra](https://www.youtube.com/playlist?list=PLZHQObOWTQDPD3MizzM2xVFitgF8hE_ab) — Videos that visualize linear algebra geometrically, helpful for building spatial intuition before working through equations.
> - [3Blue1Brown — Essence of Calculus](https://www.youtube.com/playlist?list=PLZHQObOWTQDMsr9K-rj53DwVRMYO3t5Yr) — Videos that explain core calculus concepts visually, showing intuitively where the chain rule and partial derivatives are used.
> - [Python for Data Analysis (Wes McKinney)](https://wesmckinney.com/book/) — A book covering data analysis tools such as NumPy and Pandas, available to read free online.

> **Technical Timeline: the Spatial AI field as a whole**
> - **~2005**: Classical robotics — Kalman filters and EKF-SLAM built on precise mathematical models dominated. It was a geometry-centered era in which features were also hand-crafted.
> - **2007–2015**: The rise of real-time Visual SLAM — MonoSLAM (2007), PTAM (2007), and ORB-SLAM (2015) appeared in succession, making real-time localization and mapping possible with a single camera.
> - **2012–2018**: The spread of deep learning — AlexNet (2012), ResNet (CVPR 2016), and Faster R-CNN (2015) sharply raised visual recognition performance, and learned modules began entering Spatial AI pipelines.
> - **2020–2023**: The foundation model era — Large-scale pretrained models such as CLIP (2021), SAM (2023), and DINOv2 (arXiv 2023, TMLR 2024) emerged. As a result, many tasks that previously required collecting data, labeling, and training a new model for each environment can now be handled zero-shot, without additional training.
> - **2024–**: End-to-end systems and embodied AI — VLA models and world models actively seek to unify perception, planning, and control in a single model, while work combining 3D Gaussian Splatting with SLAM representations is growing rapidly. In deployed robotic systems, however, teams still carefully compare end-to-end and modular architectures in terms of safety, latency, and verifiability.
> - **Recent direction**: Ongoing work applies foundation models to robot perception, including open-vocabulary SLAM for finding objects outside predefined vocabularies and VFM-based scene understanding. Hybrid systems that combine classical geometry with learned modules are also advancing in parallel.

> **Interactive materials**: Interactive exercises for the key concepts in this document are available [here](https://alexjunholee.github.io/robotics-practice/).

---

Before moving into theory and equations, start with a robot's first point of contact with the physical world: its sensors. Knowing how cameras, LiDAR, inertial measurement units (IMUs), and GNSS turn their surroundings into data, and where each introduces error, is essential for understanding the design intent behind the mathematical tools and algorithms that follow.
