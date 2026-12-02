# Ch.15 — Robot Frameworks

Sensor processing, localization, planning, and motor control covered in earlier chapters do not run in isolation on a physical robot. Camera and LiDAR drivers read incoming data while a SLAM node estimates the current pose, a planner updates the trajectory, and a controller sends commands to the motors. Running such distinct modules concurrently and exchanging data between them requires underlying infrastructure for thread management, message serialization, and coordinate frame transforms. A robot framework bundles this common plumbing so teams do not have to rebuild it from scratch for every project.

## 15.1 ROS (Robot Operating System)

ROS is an open-source framework that has become the de facto standard for robotics software development. Despite "Operating System" in its name, it is middleware running atop an operating system such as Linux rather than a standalone OS. It bundles inter-process communication, package management, and build tools. Its standardized communication protocols and message formats also allow developers to build components like camera drivers or path planners as independent nodes and snap them together like Lego blocks.

### 15.1.1 ROS1 vs ROS2

When starting a new project or inheriting an existing lab codebase, the first step is to check the differences between ROS1 and ROS2. ROS2 was redesigned from the ground up to resolve ROS1's single-master architecture and communication constraints. The key differences between the two generations are summarized below.

| Feature | ROS1 | ROS2 |
| --- | --- | --- |
| First public release | 2010 (ROS 1.0 Box Turtle; development began 2007) | 2017 (Ardent Apalone) |
| Communication | Custom (TCPROS) | Data Distribution Service (DDS)-based |
| Real-time | Not designed for real-time | Designed with real-time execution in mind (requires separate real-time kernel and DDS configuration) |
| Security | None | SROS2 |
| Multi-robot | Difficult | Easy |
| Master | Required (roscore) | Not required |
| Python | 2/3 | 3 only |

When choosing a distribution, weigh both the OS version and the support window. As of October 2026, the latest Long-Term Support (LTS) release is ROS2 Lyrical Luth, launched in May 2026 on Ubuntu 26.04 and supported until May 2031. However, if external packages needed in your lab do not yet support Lyrical, Jazzy LTS (Ubuntu 24.04) is a safer choice. Many projects also stay on Humble because of Ubuntu 22.04 environments or legacy package constraints.

Whichever distribution you pick, check first which ROS distributions and Ubuntu versions your robot drivers and core packages support to avoid dependency conflicts later. Cross-check each distribution's end-of-life (EOL) date as well to guard against losing upstream support.

Official support for ROS1 Noetic, the final ROS1 distribution, ended in May 2025. New projects should therefore start on ROS2, and major stacks such as Nav2 and MoveIt 2 are developed exclusively for ROS2. If an unavoidable legacy ROS1 package remains, verify that the exact ROS1, ROS2, and Ubuntu combination is compatible before considering `ros1_bridge`.

If you are new to ROS2 or migrating an existing ROS1 codebase, the official documentation and lectures below serve as practical starting points.

> **Further reading**
> - [ROS2 Official Tutorials](https://docs.ros.org/en/jazzy/Tutorials.html) — Official step-by-step guide for ROS2 Jazzy LTS; if you are new to ROS2, start with "Beginner: CLI tools".
> - [The Construct YouTube Channel](https://www.youtube.com/@TheConstruct) — YouTube channel for ROS education.
> - [ROS1 to ROS2 Migration Guide](https://docs.ros.org/en/jazzy/How-To-Guides/Migrating-from-ROS1.html) — Official guide for porting existing ROS1 codebases.

### 15.1.2 Core Concepts

ROS breaks a robot system into small functional modules that communicate according to fixed conventions. Understanding that communication model starts with five core concepts: nodes, topics, services, actions, and parameters.

A **Node** is the smallest functional unit participating in the ROS communication graph. Each single-purpose module, such as a sensor driver, state estimator, or controller, runs as a node. In ROS1, one node effectively corresponded 1-to-1 to one OS process, whereas ROS2 lets multiple nodes run as components inside a single process to reduce communication overhead.

A **Topic** is a communication channel using the publisher/subscriber pattern to exchange asynchronous message streams. It fits periodic, continuous data such as sensor streams or velocity commands. A publisher sends messages to a topic without tracking who is listening, and a subscriber specifies only the topic name it wants to receive. A minimal Python (`rclpy`) publisher node that sends a string message every 0.5 seconds looks like this:

```python
# ROS2 Publisher example
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MinimalPublisher(Node):
    def __init__(self):
        super().__init__('minimal_publisher')
        self.publisher_ = self.create_publisher(String, 'topic', 10)
        self.timer = self.create_timer(0.5, self.timer_callback)

    def timer_callback(self):
        msg = String()
        msg.data = 'Hello, World!'
        self.publisher_.publish(msg)
```

In this code, `create_publisher` registers the message type (`String`), topic name (`'topic'`), and queue size (`10`), while `create_timer` calls `timer_callback` every 0.5 seconds to publish the message.

By contrast, a **Service** handles one-shot request/response operations that do not require a continuous stream, such as changing a configuration or querying the current state. Note that ROS2 client APIs use asynchronous calls by default. Blocking synchronously for a service response inside a callback running on the executor thread stalls that callback so the response can never be processed, causing a deadlock.

Tasks that take significant time to complete, such as navigating to a goal pose or reaching out to grasp an object, use an **Action**. An action is an asynchronous, goal-oriented interface that returns periodic progress feedback while running and supports cancellation mid-execution.

Choosing among the three communication patterns depends on the nature of the data. Continuous streams like camera images flow over a Topic. One-shot request-and-response queries such as "report the current battery level" belong on a Service. Multi-second tasks such as "navigate to that location" that need progress feedback or cancellation are implemented as an Action.

Finally, a **Parameter** is a key-value store attached to a node for injecting configuration values from outside or updating them at runtime. Exposing values you tune frequently, such as controller gains or sensor rates, as parameters speeds up experimentation because you do not need to recompile the code.

Because ROS2 runs over DDS, publishers and subscribers each declare a **Quality of Service (QoS)** profile. Two settings are especially common. `reliability` (`RELIABLE` vs. `BEST_EFFORT`) determines whether lost packets are retransmitted. `durability` (`TRANSIENT_LOCAL` vs. `VOLATILE`) determines whether late-joining subscribers receive previously published samples.

> **⚠ Generated-code check**: When prompting an AI coding agent for ROS2 code, specify the sensor topic's QoS profile. When reviewing generated code, verify that the subscriber's `reliability` and `durability` settings are compatible with the publisher's. If QoS policies are incompatible, no connection is established and no messages are exchanged, surfacing as an `incompatible QoS` event. Compatibility does not require an exact match. A `RELIABLE` publisher connects to both `RELIABLE` and `BEST_EFFORT` subscribers, whereas a `BEST_EFFORT` publisher connects only to a `BEST_EFFORT` subscriber. Likewise, a `TRANSIENT_LOCAL` publisher connects to both durability types, whereas a `VOLATILE` publisher connects only to a `VOLATILE` subscriber.

Details of the communication model and official examples are available in the concepts documentation below.

> **Further reading**
> - [ROS2 Concepts — Understanding nodes, topics, services, actions](https://docs.ros.org/en/humble/Concepts.html) — Official concepts documentation.

### 15.1.3 Tools

When a node does not behave as expected, or before deploying a new algorithm onto a physical robot, inspect the system visually first. Verifying that sensor data arrives properly, topic connections are intact, and coordinate frames align cuts debugging time substantially. ROS2 provides built-in visualization and diagnostic tools for this workflow:

- **`rviz` / `rviz2`**: The standard 3D visualizer for overlaying sensor point clouds, camera images, TF coordinate axes, and planned paths in 3D space. It is often the first window opened to verify algorithm outputs visually.
- **`rqt`**: A Qt-based suite of GUI plugins, including `rqt_graph` for inspecting the node-and-topic connectivity graph at a glance and `rqt_plot` for displaying numeric topic values as live time-series plots.
- **`rosbag` / `ros2 bag`**: Records topic sensor streams directly to files and replays them later. It is essential for bringing rare field bugs back to the lab bench and testing an algorithm repeatedly against identical inputs.

Recording and replaying take just two commands:

```bash
# Record a ROS2 bag
ros2 bag record -a -o my_bag

# Replay
ros2 bag play my_bag
```

The `-a` flag records every active topic; selecting only the topics you need saves substantial disk space.

Another core tool in robotics systems is **`tf2` (Transform Library)**. A physical robot carries multiple coordinate frames at once: a camera frame, a LiDAR frame, a body-centered base frame (`base_link`), and a fixed world frame. Answering a query such as "Where is an obstacle seen by the camera relative to the robot base?" requires tracking time-varying transforms across these frames. `tf2` stores the relationships among frames as an SE(3) transform tree and lets you look up transforms at a chosen timestamp. The Python node below periodically looks up the transform converting coordinates from `camera_link` to `base_link`:

```python
# tf2 listener example
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, LookupException, ExtrapolationException

class TfDemo(Node):
    def __init__(self):
        super().__init__('tf_demo')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Look up inside a timer so the listener has time to fill the buffer
        self.create_timer(0.1, self.lookup)

    def lookup(self):
        try:
            # Look up the transform from camera_link coordinates to base_link coordinates
            t = self.tf_buffer.lookup_transform('base_link', 'camera_link', rclpy.time.Time())
        except (LookupException, ExtrapolationException) as e:
            self.get_logger().warn(f'tf not ready: {e}')
```

`TransformListener` cannot resolve transforms until it finishes populating its buffer from the TF topics (`/tf` and `/tf_static`) in the background. Querying inside a timer callback and catching `LookupException` and `ExtrapolationException` keeps the node safe.

> **Further reading**
> - [ROS2 tf2 Tutorials](https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Tf2-Main.html) — Official coordinate-transform tutorial.
> - [ros2 bag CLI documentation](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html) — Official guide for recording and replaying bags.

### 15.1.4 Key Packages

One strength of the ROS ecosystem is its mature set of standard messages and shared conversion packages. When building image, point-cloud, and navigation pipelines, nearly every project relies on the core packages below.

| Package | Purpose |
| --- | --- |
| sensor_msgs | Sensor message types |
| geometry_msgs | Geometry messages (Pose, Twist, etc.) |
| cv_bridge | OpenCV ↔︎ ROS image conversion |
| image_transport | Compressed image transport |
| pcl_ros | PCL ↔︎ ROS point cloud |
| nav2 | Navigation stack (ROS2) |

Designing your module inputs and outputs around the standard message types from these packages lets you swap in another open-source algorithm or simulator later with minimal adapter code.

> **Further reading**
> - [Nav2 Documentation](https://docs.nav2.org/) — Official documentation for the ROS2 navigation stack.
> - [ROS2 Package Index](https://index.ros.org/packages/) — Searchable index of ROS2 packages.

## 15.2 Simulation

Even with communication and visualization tools in place, deploying new code straight onto a physical robot is risky. A single misconfigured control gain can damage hardware or injure bystanders, and experiments like reinforcement learning (RL) that require thousands or tens of thousands of trials cannot practically be run on physical robots. Teams therefore verify operating ranges and failure conditions in simulation and generate large numbers of episodes before hardware experiments. In embodied AI in particular, **sim-to-real transfer** has become a central research direction: policies are trained in virtual environments such as NVIDIA Isaac Sim, AI2-THOR, and Habitat, then deployed onto physical robots.

### 15.2.1 Gazebo

Gazebo is an open-source physics simulator long paired with ROS, and downloaded robot packages commonly bundle Gazebo demos and robot models. Gazebo uses two XML formats side by side to describe worlds and robots. **Unified Robot Description Format (URDF)** defines a robot's links, joints, visual geometry, and collision shapes. **Simulation Description Format (SDF)** describes the surrounding environment, including lighting, terrain, objects, and physics properties.

When choosing a version, keep the generational transition in mind. Legacy Gazebo Classic (Gazebo 11) reached official EOL on January 31, 2025. For new ROS2 projects, the standard choice is Gazebo Sim (formerly Ignition), which offers a modular architecture and extensibility.

The minimal URDF example below defines a single base link (`base_link`) with both a visible geometry (`visual`) and a bounding box used for physics collision (`collision`):

```xml
<!-- URDF example -->
<robot name="my_robot">
  <link name="base_link">
    <visual>
      <geometry>
        <box size="0.5 0.3 0.1"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <box size="0.5 0.3 0.1"/>
      </geometry>
    </collision>
  </link>
</robot>
```

In a full robot model, you also add inertia tensors (`<inertial>`) and sensor plugins, keeping detailed meshes in `visual` while placing simple geometric primitives in `collision` to preserve simulation speed.

> **Further reading**
> - [Gazebo Sim Official Tutorials](https://gazebosim.org/docs) — Official documentation for Gazebo Sim (formerly Ignition).
> - [URDF Tutorial (ROS2)](https://docs.ros.org/en/humble/Tutorials/Intermediate/URDF/URDF-Main.html) — Fundamentals of URDF robot modeling.

### 15.2.2 NVIDIA Isaac Sim

When photorealistic rendering and GPU-parallel physics simulation are needed, **NVIDIA Isaac Sim** is a common choice. Combining RTX ray-traced rendering with the PhysX 5 physics engine, it accurately simulates visually demanding navigation environments and contact-rich manipulation physics. It also integrates directly with ROS2. In embodied AI research, teams frequently use it to vary lighting, textures, and object layouts via domain randomization to generate large-scale synthetic datasets for sim-to-real training.

A heavy RTX simulator is not the right fit for every study, however. The better choice depends on whether the task centers on indoor interaction, thousands of frames per second for fast visual training, or precise contact dynamics. The table below compares major simulators used across embodied AI and robotics research:

| Simulator | Primary use | Features |
| --- | --- | --- |
| NVIDIA Isaac Sim | General purpose (Manipulation, Navigation) | RTX rendering, PhysX 5, large-scale synthetic data |
| AI2-THOR | Indoor navigation, object interaction | 120+ indoor scenes, realistic interaction |
| Habitat (Meta) | Visual navigation, embodied QA | Ultra-fast rendering (thousands of FPS), large-scale training |
| iGibson | Indoor robot tasks | Physically-based rendering, home environments |
| MuJoCo | Robot control, RL | Accurate contact dynamics, fast simulation |

AI2-THOR and iGibson are lightweight choices for rapid experiments on semantic interaction in indoor home environments. For workloads requiring high-speed, large-scale episode generation, Habitat and MuJoCo fit better. Isaac Sim works best when you want high-fidelity rendering combined with ROS2 and synthetic data pipelines in one stack.

> **Further reading**
> - [NVIDIA Isaac Sim Official Documentation](https://docs.isaacsim.omniverse.nvidia.com/latest/index.html) — From installation to advanced simulation workflows.
> - [AI2-THOR Documentation](https://ai2thor.allenai.org/ithor/documentation) — Indoor interactive simulator for embodied AI.
> - [Habitat Documentation](https://aihabitat.org/docs/habitat2/) — Meta's high-speed embodied AI platform.

### 15.2.3 CARLA

CARLA is a widely used open-source simulator built specifically for autonomous driving research. It provides urban road networks with pedestrian and vehicle traffic and makes it straightforward to vary weather and time-of-day conditions such as rain, fog, and night. It simulates camera, LiDAR, and radar sensors simultaneously and provides an official ROS bridge. As a result, it is well suited to testing the full autonomous driving pipeline from perception to planning and control on virtual roads.

> **Further reading**
> - [CARLA Documentation](https://carla.readthedocs.io/) — Official documentation and Python API reference.
> - [CARLA Simulator YouTube](https://www.youtube.com/channel/UC1llP9ekCwt8nEJzMJBQekg) — Official demo videos showcasing simulator capabilities.

## 15.3 Other Frameworks

Beyond general-purpose ROS2 and simulators, teams also use frameworks and libraries targeting specific domains or computation layers.

**Isaac ROS** is a collection of GPU-accelerated ROS2 packages optimized for NVIDIA GPUs and Jetson embedded boards. Teams use it for hardware acceleration on workloads that strain CPU-only real-time budgets, including deep neural network (DNN) inference, visual SLAM, and 3D perception pipelines. **Autoware** is a full open-source autonomous driving software stack integrating perception, planning, and control, with its main `Autoware.Universe` release running on ROS2.

Outside ROS, several core libraries appear regularly when implementing the algorithms themselves. **OpenCV** for image processing and **Open3D** for 3D point clouds and meshes are the two mainstays in vision. When implementing state estimation or coordinate transforms directly in C++, **Eigen** paired with **Sophus** is the standard combination. Eigen provides general-purpose linear algebra for matrices and vectors. Sophus builds on top of Eigen to implement Lie-group operations (`exp`, `log`, and transform composition) for the rotation group `SO(3)` and rigid-motion group `SE(3)`.

> **Further reading**
> - [OpenCV Tutorials](https://docs.opencv.org/4.x/d9/df8/tutorial_root.html) — Computer vision tutorials from basics to advanced topics.
> - [Open3D Documentation](https://www.open3d.org/docs/release/) — Official documentation for 3D data processing.
> - [Eigen Getting Started](https://libeigen.gitlab.io/eigen/docs-nightly/GettingStarted.html) — Introduction to the C++ linear algebra library.

## 15.4 Advanced: System Design

Choosing individual algorithms and frameworks matters, but so does the architecture that binds them into a safe real-time system. Moving from a lab prototype to a robot operating in the field requires designing latency budgets, behavior trees, safety mechanisms, and deployment procedures together.

### 15.4.1 Latency Budgeting

Latency budgeting sets an end-to-end response deadline for the full pipeline and allocates a latency budget to each stage. For example, if an autonomous driving pipeline has an end-to-end deadline of 100 ms, that budget might be split into target allocations such as sensor input (10 ms) → perception (50 ms) → planning (30 ms) → control (10 ms). These per-stage numbers serve as design targets rather than hard caps. Unless the architecture enforces strict per-stage deadlines, an overrun in one stage can be absorbed by slack in another so that the overall deadline is still met.

By contrast, when stages run in parallel as a pipeline, overall system throughput is governed by the execution rate of the bottleneck stage rather than the sum of stage times. Profiling tools such as ROS2 callback timing, `ros2 topic delay`, and `ros2_tracing` should therefore be used continuously to measure which nodes drive latency and bottlenecks.

### 15.4.2 Behavior Tree

As robot mission logic grows more complex, simple finite state machines (FSMs) become hard to maintain because transitions between states can grow quadratically with the number of states. A **Behavior Tree (BT)** tames this complexity by organizing behaviors into a tree of Sequence, Fallback, Action, and Condition nodes. A major advantage is that subtrees can be detached, tested, and reused like independent modules. In the ROS2 ecosystem, `BehaviorTree.CPP` and Nav2 adopt BT-based behavior design as the standard approach.

### 15.4.3 Safety and Failsafe

Robots operating in the physical world require multi-layered safety mechanisms to guard against software bugs and dropped communications. Specifically, a **watchdog timer**, a hardware **emergency stop (E-stop)**, and a **software safety layer** should operate as overlapping layers. The watchdog timer transitions the robot to a safe stop if the heartbeat signal ceases for a set timeout, while the hardware E-stop cuts power physically regardless of software state. The software safety layer enforces speed and workspace limits and checks for collisions in advance.

In practice, engineers follow the rule of building a safety wrapper before testing any new algorithm and running experiments strictly inside that safety envelope. In personal care robotics, teams also consult the international standard ISO 13482, which covers these safety requirements.

### 15.4.4 Deployment and Field Testing

Before deploying robot code to the field, teams step through layered validation checks. First, automate `colcon build` and unit tests through CI/CD pipelines and Docker image builds. Next, replay sensor logs recorded earlier with `ros2 bag` to confirm that new code introduces no regressions on past runs. **Hardware-in-the-Loop (HIL)** testing is also useful, placing physical controllers or sensors into a closed loop while simulating the rest of the plant in real time. When moving to outdoor or field testing, expand the test scope in stages from controlled environments through semi-controlled testbeds to real-world environments. During runs, record not only `rosbag` streams but also system logs such as `journalctl` and sensor health metrics so failures can be traced afterward.

> **Further reading**
> - [BehaviorTree.CPP Documentation](https://www.behaviortree.dev/) — Behavior tree design patterns and tutorials.
> - [Nav2 Documentation](https://docs.nav2.org/) — Real-world example of a BehaviorTree.CPP-based ROS2 architecture.

## Technical Timeline: Robot Frameworks

```
2007 ─── ROS development begins (Stanford → Willow Garage; 1.0 released in 2010)
  │
2012 ─── Gazebo Classic becomes an independent project
  │
2017 ─── First ROS2 release
  │       DDS-based communication, design for real-time execution, security (SROS2) added
  │
2019 ─── NVIDIA Isaac Sim announced (at GTC 2019 alongside Isaac SDK)
  │       Omniverse-based edition with RTX rendering begins in 2021 (2021.1)
  │
2019 ─── Habitat released (Facebook AI Research et al., ICCV 2019; AI2-THOR released in 2017)
  │
2022 ─── ROS2 Humble LTS released (May 2022, supported until May 2027)
  │
2024 ─── NVIDIA Isaac Lab 1.0 released (with Isaac Sim 4.0, successor to Orbit)
  │       Robot learning framework running on top of Isaac Sim
  │
2025 ─── NVIDIA Isaac GR00T N1 released (GTC March 2025)
  │       Open VLA foundation model for humanoids, trained on real robot trajectories, human video, and synthetic data
  │
2025 ─── ROS1 Noetic EOL (May 2025)
  │
2026 ─── ROS2 Lyrical Luth LTS released (May 2026)
```

Even with the right frameworks, simulators, and safety architecture in place, mismatched CUDA, Python, ROS, and system library versions quickly break a stack. Isolating dependencies per project and reproducing the same runtime environment across workstations and onboard robot computers requires dedicated environment tooling (see Ch.16).
