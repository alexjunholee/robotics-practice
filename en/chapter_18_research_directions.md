# Ch.18 — Lab Research Directions

Our lab divides a Spatial AI system into two modules with distinct roles, placing geometric algorithms and deep learning models according to each module's constraints. The architecture splits into an onboard Local Module on the robot and a Global Module running on an external server.

```
┌──────────────────────────────────────────────────────────────┐
│                     Spatial AI System                        │
├──────────────────────────────────────────────────────────────┤
│  ┌───────────────────────┐   ┌─────────────────────────────┐ │
│  │   Local Module        │   │      Global Module          │ │
│  │   (lightweight,       │←→ │   (heavy, server/cloud)     │ │
│  │    on-board)          │   │                             │ │
│  │ • Real-time Geometry  │   │ • VFM-based Understanding   │ │
│  │ • Odometry            │   │ • Semantic Scene Graph      │ │
│  │ • Local Obstacle      │   │ • Long-term Memory          │ │
│  │ • Control-Budget Rate │   │ • Task-Budget Rate          │ │
│  └───────────────────────┘   └─────────────────────────────┘ │
└──────────────────────────────────────────────────────────────┘
```

### Why the System Uses Two Modules

A single onboard computer cannot take on every perception and reasoning task within a robot's weight, power, and response-time limits. A server-class NVIDIA A100 GPU alone reaches a maximum TDP of 250 W on the PCIe 40GB model, 300 W on the PCIe 80GB model, and 400 W on the SXM version, making it hardware for rack-mounted servers. Battery-powered mobile robots typically carry embedded boards such as the Jetson Orin instead (15–60 W for the AGX Orin 64GB module). Within that power and compute budget, running large models like DINOv2 or SAM in real time is rarely practical.

Timing constraints split along the same line. Avoiding an obstacle directly ahead requires a decision within tens of milliseconds, so it has to run onboard. Deeply interpreting what objects are and what they mean can take several hundred milliseconds or more without compromising safety, so it can sit on a larger model across the network. Dividing the work this way lets the Global Module determine what an object is and its state, such as a "broken glass," using vision foundation models (VFMs) or vision-language-action (VLA) models. The Local Module then combines that semantic output with its real-time geometric map to drive finer-grained actions.

## 18.1 Local Module: Lightweight Geometry

The Local Module runs directly on the robot and handles the real-time geometric perception needed for safe motion.

### 18.1.1 Goals

The Local Module is responsible for three core functions:

- **Odometry**: Estimate the robot's ego-motion (*"Where am I right now?"*).
- **Obstacle detection**: Sense immediate hazards in the path (*"Something is right in front; steer clear!"*).
- **Local mapping**: Maintain a geometric map of the immediate surroundings (*"Here is what the space within 3 m looks like."*).

As an example, consider a child darting in front of a delivery robot in an apartment hallway. The Local Module spots the obstacle with a depth sensor, estimates the robot's pose through odometry, and computes an avoidance path within the deadline derived from control and safety analysis. In that urgent phase, it does not check whether the obstacle ahead is a "child" or a "box," judging only collision risk and space to avoid it. Semantic interpretation is left to the Global Module on a separate cycle.

### 18.1.2 Characteristics

The Local Module's update rate and latency deadline are strictly set by the robot's maximum speed, braking distance, control bandwidth, and sensor output period. Its power ceiling depends on the embedded board, power mode, and thermal design. During development, mean FPS alone is not enough: worst-case latency, jitter, and deadline misses must all be measured directly on the target onboard hardware.

### 18.1.3 Tech Stack

To meet onboard constraints while maintaining real-time performance, the Local Module pairs classical geometric algorithms with lightweight deep learning models.

**Classical methods**:
- ORB-SLAM3: Feature-based visual SLAM supporting monocular, stereo, and RGB-D cameras, with optional inertial measurement unit (IMU) fusion for pose estimation (see Ch.9, Ch.14).
- VINS-Mono: Visual-inertial odometry fusing camera frames with IMU measurements (see Ch.14).
- FAST-LIO2: LiDAR-inertial odometry fusing LiDAR scans with IMU data for high-rate odometry (see Ch.2, Ch.14).

**Lightweight learning models**:
- Lightweight depth estimation: Compact predictors built on MobileNet-family backbones (see Ch.10).
- Compressed segmentation models: Smaller models trained with knowledge distillation (see Ch.10, Ch.11).
- TensorRT optimization: A toolkit for optimizing computation graphs, kernels, and numerical precision for NVIDIA GPUs.

**Edge deployment**: Deploying a trained neural network onto a Jetson board typically involves converting the model through ONNX into a TensorRT engine.

```bash
# TensorRT optimization example
trtexec --onnx=model.onnx --saveEngine=model.trt --fp16 --memPoolSize=workspace:4096
```

> TensorRT compiles a trained model into an inference engine dedicated to NVIDIA GPUs. Enabling `--fp16` can cut memory footprint and latency noticeably. However, both the speedup and any shift in task metrics depend heavily on the model structure, input resolution, batch size, power mode, and software version. Measure end-to-end latency and validation accuracy on the target Jetson before deciding whether to enable it.

### 18.1.4 Example Implementation

The conceptual code below shows how the onboard pipeline splits sensor rates across an update cycle:

```python
# Local Module conceptual code
class LocalModule:
    def __init__(self):
        self.odometry = FastLIO2()
        self.obstacle_detector = LightweightObstacleNet()  # TensorRT

    def process(self, sensor_data):
        # 1. Odometry update (IMU input, 100 Hz)
        pose = self.odometry.update(sensor_data.imu, sensor_data.lidar)

        # 2. Obstacle detection (camera input, 30 Hz)
        obstacles = self.obstacle_detector(sensor_data.image)

        # 3. Send keyframe to the Global Module
        if self.is_keyframe(pose):
            self.send_to_global(sensor_data, pose)

        return pose, obstacles
```

Suppose `process()` runs at each fixed control tick. Because IMU readings arrive at 100 Hz (100 times per second) and camera images at 30 Hz, each sensor callback updates a buffer with its latest measurement, and every tick pulls from those buffers. On each tick, the module computes the current pose with odometry and checks for obstacles ahead with the obstacle detector, while forwarding only selected keyframes to the Global Module rather than every frame. Streaming all raw frames would quickly saturate the wireless bandwidth.

## 18.2 Global Module: VFM-based Understanding

Running on a server or in the cloud with ample compute resources, the Global Module interprets what objects are in the scene and how they relate to one another.

### 18.2.1 Goals

Beyond a plain point-cloud map, the Global Module maintains a semantic map that the robot can use for task reasoning.

- **Global map understanding**: Capture spatial layout and room function (*"This is the kitchen; that is the living room."*).
- **Semantic scene graph**: Represent topological and semantic relationships among objects (*"The cup is on the table."*).
- **Long-term memory**: Track environmental changes over time (*"Yesterday there was no chair here; today there is."*).

For instance, when a home service robot patrols a house daily to record room layouts and object placements, its Global Module keeps a semantic map continuously up to date. That map tracks details such as a sofa, TV, and table in the living room, and a refrigerator and sink in the kitchen. When a user says, *"Bring the remote from the living room table,"* the Global Module looks up the remote's 3D coordinates in the scene graph and sends a waypoint down to the Local Module.

### 18.2.2 Characteristics

Vision foundation models such as DINOv2 and SAM2 come in multiple variants with different parameter counts. For example, DINOv2 spans from roughly 21M parameters in ViT-S/14 to about 1.1B parameters in ViT-g/14. The Global Module's server specifications and update period depend on the chosen variant, input resolution, numerical precision, number of concurrent scenes, and acceptable response latency. Background mapping tasks do not tie directly into the Local Module's real-time control deadline. By contrast, paths that handle natural-language interaction or reflect sudden environmental changes affect perceived responsiveness, so they receive a separate latency budget.

### 18.2.3 Tech Stack

The Global Module pairs vision foundation models with 3D scene representations and language-model reasoning in a single pipeline.

**Vision Foundation Models** (see Ch.11):
- DINOv2: Dense feature extraction; divides an image into a patch grid and extracts a high-dimensional feature vector per patch (requiring interpolation or upsampling for pixel-level use).
- SAM2: Promptable image and video segmentation, tracking target masks across images and video from point, box, or mask prompts.
- GroundingDINO: Text-prompted object detection; given a query like *"red cup"*, it localizes the object's bounding box in the image.

**3D Understanding** (see Ch.11, Ch.13):
- Gaussian Splatting with semantic features: Combines fast 3D scene reconstruction with semantic embedding channels.
- 3D Scene Graph construction: Organizes object locations and relationships in space as a graph structure.
- 3D lifting of VFM features: Maps 2D image-plane semantic features into 3D spatial coordinates.

**Language Integration** (see Ch.11, Ch.12):
- CLIP features for open-vocabulary search: Makes even previously unseen object categories searchable by natural-language text.
- Large language models (LLMs) for scene reasoning: Infer higher-level context, such as what a room is used for.
- VLAs for action planning: Connect visual and language context to action plans, such as the arm trajectory needed to pick up a cup.

### 18.2.4 Example Implementation

When a keyframe from the Local Module arrives at the server, the Global Module updates the semantic map and scene graph as shown below:

```python
# Global Module conceptual code
class GlobalModule:
    def __init__(self):
        self.dinov2 = load_dinov2()
        self.sam = load_sam2()
        self.scene_graph = SemanticSceneGraph()
        self.gaussian_map = GaussianSplatMap()

    def process_keyframe(self, image, depth, pose):
        # 1. Extract VFM features
        features = self.dinov2.extract(image)

        # 2. Promptable segmentation (text-vocabulary prompts come from GroundingDINO/CLIP)
        masks = self.sam.segment(image, prompts=self.get_prompts())

        # 3. Update the 3D Scene Graph
        self.scene_graph.update(masks, depth, pose, features)

        # 4. Update the Gaussian Map
        self.gaussian_map.add_keyframe(image, depth, pose, features)

    def query(self, text_prompt):
        # "Where is the red cup?" -> return location
        return self.scene_graph.find(text_prompt)
```

Whenever a new keyframe arrives from the Local Module, `process_keyframe()` runs. DINOv2 extracts dense visual features, SAM2 separates per-object masks, and those results are combined with depth and pose information to accumulate in both the 3D scene graph and the Gaussian map. Later, when a user asks, *"Where is the red cup?"*, `query()` searches the accumulated scene graph and returns the object's coordinates. Because the Local Module already handles immediate collision avoidance, this heavier inference pipeline can take around a second without compromising overall system safety.

## 18.3 Cooperation Between the Two Modules

The two modules run independently on separate hardware at different update rates, exchanging summarized information only when needed so they operate as a single coordinated system.

### 18.3.1 Local → Global

When sending data from the robot up to the server, the Local Module transmits only selected bundles rather than streaming every sensor reading, conserving communication bandwidth.

**What is transmitted**:
- Keyframe images and point clouds
- Onboard local pose estimates
- Sensor metadata such as timestamps

**Keyframe selection criteria**:
- Motion thresholds: for example, sending a keyframe after moving 1 m or rotating 30 degrees
- Scene-change detection: such as entering a new room where the background shifts substantially
- Information gain (feature count, coverage): when the frame fills in gaps in the existing map

### 18.3.2 Global → Local

In the opposite direction, from the server down to the robot, the Global Module sends only the summarized information needed immediately for path following and task execution.

**What is transmitted**:
- Prior maps (cropped to the needed region), such as fixed obstacle layouts near the kitchen
- Semantic annotations (object locations and classes, such as *"table here, chair there"*)
- Navigation waypoints along the route to the destination

The sequence below traces how a single natural-language command passes through the Global Module's interpretation into physical motion by the Local Module:

```
1. User: "Go to the kitchen and bring the cup"

2. Global:
   - Understand the command via vision-language model (VLM)
   - Look up kitchen, cup locations in the Scene Graph
   - Plan the path

3. Global -> Local:
   - Waypoints: [current -> hallway -> kitchen -> in front of cup]
   - Local map of the kitchen area
   - Expected location of the cup

4. Local:
   - Follow the waypoints
   - Real-time obstacle avoidance
   - Precision approach near the cup
```

Communication dropouts also require an explicit fallback. If Wi-Fi drops while the robot is working in an underground parking garage, it cannot freeze in place and must survive on the Local Module alone. Running onboard, it keeps estimating its pose through odometry, avoids obstacles, and continues toward the last received waypoint. Once Wi-Fi returns, it sends the accumulated keyframes and observations to the Global Module in a batch and receives an updated global plan. **Graceful degradation** means preserving core safety functions while stepping capabilities down when external links or higher-level functions fail. For robots deployed in the field, this design is essential.

### 18.3.3 Communication and Synchronization

Communication protocols and synchronization strategies also vary with the physical environment in which the two modules operate.

**Communication methods**:
- ROS2 DDS: Low-latency messaging inside the same building or local network
- WebSocket: Connections to a remote or cloud server
- 5G/Wi-Fi: Mobile robots operating across wide outdoor spaces

**Synchronization strategy**: Sending keyframes instead of continuous video streams cuts bandwidth usage. Receiving Global Module responses asynchronously keeps the Local control loop from stalling while waiting on server inference. Caching map information for frequently visited areas on the robot also avoids repeatedly transferring the same data.

## 18.4 Example Research Topics

On top of this two-module architecture, our lab's concrete research topics fall into three areas: Local Module, Global Module, and Integration. Each topic lists its prerequisite chapters so you can look up the relevant background directly.

### Local Module Research

1. **Lighter SLAM**
    - Neural-network-based lightweight visual odometry (VO): Complement or replace classical geometric VO with a learned model that still runs in real time on a Jetson.
    - Event camera utilization: Leverage low-power, microsecond-responsive sensors for robust SLAM in dark or fast-rotating environments.
    - Hardware acceleration (FPGA): Accelerate repetitive SLAM compute bottlenecks in dedicated hardware pipelines.
    - Prerequisites: Ch.9 (camera models) and Ch.14 (visual odometry, SLAM) are essential; Ch.3 (optimization) is recommended.
2. **Efficient obstacle recognition**
    - Depth-only obstacle detection: Detect obstacles quickly and reliably from depth alone without lighting-sensitive RGB images.
    - Temporal consistency: Suppress frame-by-frame flickering so detections remain stable for reliable avoidance.
    - Uncertainty-aware detection: Incorporate predictive uncertainty about whether an object ahead is actually an obstacle into the avoidance cost function.
    - Prerequisites: Ch.10 (depth estimation, object detection) is essential; Ch.3 (coordinate transforms) is also important.
3. **Sensor fusion optimization**
    - Lightweight tight coupling: Tie IMU, camera, and LiDAR measurements tightly into a single optimization graph while staying within real-time compute limits.
    - Coping with sensor dropout: Keep state estimation running reliably even if one sensor is occluded or fails mid-run.
    - Prerequisites: Ch.2 (sensors), Ch.14 (visual odometry), and Ch.3 (optimization) are all required.

### Global Module Research

1. **3D extension of VFMs**
    - DINOv2 features in 3D: Register dense features extracted from 2D images onto 3D spatial representations.
    - Semantic Gaussian Splatting: Pair fast 3D reconstruction with per-object semantic information and open-vocabulary query capabilities.
    - 3D scene understanding: Infer both the geometric layout of a space and the semantic meaning of each object within it.
    - Prerequisites: Ch.10 (depth), Ch.13 (3D representation), and Ch.11 (VFM) are required; Ch.9 (camera models) provides the geometric base.
2. **VLA integration**
    - Open-vocabulary manipulation: Control a robot arm from free-form commands outside fixed categories, such as *"pick up that red thing."*
    - Language-guided navigation: Navigate complex spaces by following everyday natural-language instructions.
    - Context-aware behavior: Translate language and scene context into concrete control constraints, such as slowing down when a child is nearby.
    - Prerequisites: Ch.11 (VFM usage) and Ch.12 (VLA) are required; Ch.10 (detection) is also helpful.
3. **Scalability**
    - Large-scale consistent mapping: Represent an entire apartment complex or campus, beyond a single room, in one consistent map.
    - Map compression and updates: Efficiently compress and update multi-gigabyte maps.
    - Multi-robot map sharing and merging: Enable multiple robots to share and merge the maps they collect.
    - Prerequisites: Ch.14 (SLAM), Ch.3 (optimization), and Ch.11 (VFM) are required.

### Integration Research

1. **Efficient communication**
    - Transmission scheduling: Decide what to send and when under limited wireless bandwidth. Sending every frame clogs the link, whereas sending keyframes too sparsely leaves the Global map behind physical changes.
    - Degradation prioritization: Define policies that prioritize which data and functions to shed first when 5G drops or Wi-Fi slows down.
    - Prerequisites: Ch.14 (SLAM, keyframe selection) and an understanding of the Local/Global modules.
2. **Fallback strategies**
    - Local-only autonomous navigation and graceful degradation on disconnect (see the communication loss scenario in Section 18.3.2).
    - Prerequisites: Because this requires understanding how the full system fits together, read Ch.3–14 first.
3. **Consistency maintenance**
    - Spatiotemporal synchronization: Resolve which map to trust and synchronize maps offset in time and space, such as when the Local Module sees empty space directly on LiDAR while the Global Module reports a chair from past memory.
    - Balanced map updates: Suppress spurious semantic label changes, such as *"chair"* suddenly switching to *"table,"* while still updating the map promptly when an object is actually removed.
    - Prerequisites: Ch.3 (optimization) and Ch.14 (SLAM, map management) are required.

## 18.5 Questions That Separate Motivation from Novelty

Once you pick a topic from the Local, Global, or Integration tracks above and carry out the research, the next step is turning that work into a first paper. At that stage, motivation and novelty are the two concepts most often conflated. Motivation explains why a problem needs to be solved, while novelty explains what was changed in prior methods and how. A persuasive paper keeps the two distinct while connecting them into a single thread: starting from the motivation for why the proposed module is necessary, and leading directly to the novelty of why it must take that particular form.

Setting three representative papers side by side shows specifically how problem framing and architectural contribution separate and connect.

### Case 1 — ORB-SLAM2 (Mur-Artal & Tardós 2017)

- **Motivation**: Extend the map-reuse, loop-closing, and relocalization capabilities of monocular ORB-SLAM to stereo cameras and RGB-D sensors.
- **Direct extension**: The easiest compromise is to maintain a separate SLAM pipeline for each input modality.
- **Paper's design**: All three modalities share the same tracking, local-mapping, and loop-closing backbone built around ORB features. Stereo cameras obtain depth from left-right disparity matching, whereas RGB-D cameras convert measured depth into a virtual right-image coordinate so it matches the stereo observation format. With that unification in place, bundle adjustment optimizes stereo observations and depthless monocular observations jointly within a single formulation to recover an accurate metric-scale trajectory.
- **Design principle**: Keep the shared system architecture intact while isolating modality-specific differences inside observation construction and bundle-adjustment residuals.

The primary source is [*ORB-SLAM2: An Open-Source SLAM System for Monocular, Stereo and RGB-D Cameras*](https://doi.org/10.1109/TRO.2017.2705103). The earlier 2015 ORB-SLAM paper covered only monocular input; integrating all three sensor modalities into one system began with ORB-SLAM2.

### Case 2 — 3D Gaussian Splatting (Kerbl et al. 2023)

- **Motivation**: NeRF produces high visual quality, but rendering is too slow for real-time interactive use.
- **Direct extension**: Keep NeRF's volumetric rendering framework and layer on acceleration tricks, such as sparse sampling, pruning, or distillation.
- **Paper's design**: Identify ray-marching spatial traversal itself as the true bottleneck and replace the implicit neural network with explicit 3D Gaussian primitives. Design the representation and optimization together so each primitive can be rasterized at high speed directly on the GPU.
- **Design principle**: Trace the speed bottleneck to the underlying spatial data structure and rendering paradigm rather than local sampling efficiency.

### Case 3 — DUSt3R (Wang et al. 2024)

- **Motivation**: Traditional Structure-from-Motion (SfM) pipelines require pre-calibrated camera intrinsics, and small errors in feature extraction, matching, or triangulation easily cascade and break later stages.
- **Direct extension**: Keep the multi-stage pipeline and swap out only a single piece, such as matching or triangulation, for a neural network.
- **Paper's design**: Wang et al. changed the output representation itself. Given only two views, DUSt3R predicts a 3D pointmap in a shared coordinate frame in one shot, storing the 3D coordinates corresponding to each pixel. Camera intrinsics and pixel correspondences are recovered afterward from the predicted pointmap rather than supplied as inputs up front.
- **Design principle**: DUSt3R's core novelty lies in reformulating the multi-stage SfM pipeline as unified pointmap regression.

### The Design Question Shared by the Three Papers

ORB-SLAM2, 3D Gaussian Splatting, and DUSt3R address different problems across different eras. Yet each pushes through the question of why its design must take that particular form, answering by redesigning the interface, spatial representation, or output format rather than adding minor tricks.

For a fuller treatment of framing motivation and method in a paper, see [*Research Notes* Ch.23 — Introduction](../../research-notes/guide.html#chapter-23) and [Ch.25 — Method](../../research-notes/guide.html#chapter-25).
