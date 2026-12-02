# Ch.21 — Appendix

Turn straight to the section you need whenever research or engineering hits a snag.

- **Glossary (A)**: unfamiliar acronyms and concepts
- **FAQ (B)**: starter questions
- **Troubleshooting (C)**: broken builds and CUDA errors
- **Checklists (D)**: setup verification
- **First-Week Guide (E)**: onboarding steps

For the lab's active research directions, see Ch.18.

## A. Glossary

Robotics and Spatial AI papers are packed with acronyms and specialized terms. Use the tables and definitions below whenever an expression in a paper or seminar needs a quick refresher.

### A.1 Abbreviations

The table below gathers the abbreviations that appear most often across papers, codebases, and lab discussions.

| Abbr. | Expansion | Description |
| --- | --- | --- |
| SLAM | Simultaneous Localization and Mapping | Jointly estimating pose and building a map of an unknown environment |
| VO | Visual Odometry | Estimating camera motion from consecutive image frames |
| VIO | Visual-Inertial Odometry | Motion estimation fusing camera frames with IMU measurements |
| LIO | LiDAR-Inertial Odometry | Motion estimation fusing LiDAR scans with IMU measurements |
| IMU | Inertial Measurement Unit | Sensor package measuring linear acceleration and angular velocity |
| DoF | Degrees of Freedom | Number of independent parameters defining a system's pose or motion |
| SE(3) | Special Euclidean Group (3D) | Mathematical group representing 3D rigid-body transformations |
| SO(3) | Special Orthogonal Group (3D) | Mathematical group representing 3D rotations |
| FoV | Field of View | Angular extent of the scene observable by a sensor |
| ToF | Time of Flight | Distance-measurement technique based on light travel time |
| CNN | Convolutional Neural Network | Deep neural architecture built around spatial convolutions |
| ViT | Vision Transformer | Transformer architecture applied directly to image patches |
| VFM | Vision Foundation Model | Large-scale pretrained vision model transferable across tasks |
| VLA | Vision-Language-Action | Multimodal model mapping vision and language directly to robot actions |
| VLM | Vision-Language Model | Multimodal model reasoning jointly over images and text |
| LLM | Large Language Model | Large-scale transformer model trained on text |
| mAP | mean Average Precision | Standard object-detection metric averaged across classes |
| ICP | Iterative Closest Point | Iterative algorithm for aligning two 3D point clouds |
| NDT | Normal Distributions Transform | Point cloud registration using voxelized Gaussian distributions |
| NeRF | Neural Radiance Fields | Implicit 3D scene representation rendered via volume ray marching |
| 3DGS | 3D Gaussian Splatting | Explicit 3D scene representation using rasterized 3D Gaussians |
| BEV | Bird's Eye View | Top-down spatial representation projected onto the ground plane |
| TSDF | Truncated Signed Distance Function | Volumetric 3D surface representation storing signed distances near surfaces |
| BA | Bundle Adjustment | Joint nonlinear optimization of camera poses and 3D landmarks |
| PGO | Pose Graph Optimization | Global optimization over relative pose constraints between keyframes |
| DDS | Data Distribution Service | Publish-subscribe communication middleware underlying ROS2 |
| ONNX | Open Neural Network Exchange | Portable intermediate format for exchanging neural network models |
| TRT | TensorRT | NVIDIA's inference engine for optimizing and deploying models on GPUs |
| ATE | Absolute Trajectory Error | Global trajectory accuracy metric comparing estimated and true poses |
| RPE | Relative Pose Error | Local drift metric comparing relative motion over fixed intervals |

### A.2 Terms

Beyond abbreviations, the concepts below carry specific geometric or learning meanings that are easy to blur on a first read.

**Keyframe**: A representative frame selected as a reference for tracking and mapping. Processing every incoming frame is computationally prohibitive, so SLAM systems retain only frames where the camera has moved enough or the scene has changed meaningfully.

**Loop Closure**: Correcting accumulated drift by recognizing a previously visited place. When the robot realizes it has returned to a known spot, it aligns the current map with the earlier visit and distributes the accumulated error across the trajectory.

**Drift**: The gradual accumulation of small estimation errors over time or distance. Suppose you walk 100 m at a 1 m stride with 1 cm of error per step. If every error points in the same direction, you end up 100 cm off target. Even when errors are uncorrelated across steps, total drift grows with the square root of the step count, leaving roughly 10 cm of error.

**Reprojection Error**: The pixel distance between where a known 3D point is predicted to project onto an image plane and where it is actually observed. Minimizing reprojection error is the objective behind bundle adjustment.

**Feature Descriptor**: A numerical vector summarizing the local appearance around a keypoint. Comparing descriptor distances lets algorithms match the same physical 3D point across two images.

**Homography**: A 2D projective transformation relating two views of the same planar surface. It aligns, for instance, two photos of a tabletop or building facade taken from different angles.

**Essential Matrix**: The matrix encoding the epipolar geometry between two calibrated cameras, carrying 5 DoF (3 for relative rotation and 2 for translation direction up to scale).

**Fundamental Matrix**: The matrix encoding the epipolar geometry between two uncalibrated cameras directly in pixel coordinates, carrying 7 DoF.

**Epipole**: The image point where one camera's optical center projects onto the other camera's image plane.

**Zero-shot**: Performing a new task without task-specific training examples. For example, a model responds directly to *"cat"* even though *"cat"* never appeared in fine-tuning labels.

**Few-shot**: A learning or inference approach that adapts a model to a new task from only a handful of examples.

**Fine-tuning**: Adapting a pretrained model to a specific downstream task or dataset by continuing training with your own data.

**Domain Adaptation**: Bridging a distribution shift between a source domain and a target domain, such as transferring a policy trained in simulation to a physical environment.

**Sim-to-Real**: Transferring perception models or control policies learned in a physics simulator onto physical robot hardware. [Zhao et al. (2020)](https://arxiv.org/abs/2009.13303) survey Domain Randomization and Domain Adaptation as the core methodologies for Sim-to-Real.

**Gaussian Splatting**: A technique that represents a 3D scene as a collection of many 3D Gaussians (primitives). It renders much faster than NeRF-based methods, and because it uses explicit particles, cutting out or editing parts of the scene is also easier.

**Factor Graph**: A bipartite graph modeling constraints between state variables to be estimated and sensor measurements. Most nonlinear optimization problems in modern SLAM are formulated and solved in this graph form.

**Knowledge Distillation**: A model-compression technique that speeds up inference with minimal performance loss by training a compact student model to mimic the outputs or intermediate representations of a larger teacher model.

## B. Frequently Asked Questions (FAQ)

These questions come up repeatedly when students start out in a Spatial AI or robotics lab.

**Q: Should I learn Python or C++ first?**

A: Start with whichever language the lab codebase you need to run uses first. C++ dominates SLAM, ROS packages, and real-time control loops, so you will need enough fluency to read, build, and modify existing lab code. Python drives most deep-learning training scripts, data preprocessing pipelines, and visualization. AI coding agents can accelerate writing in either language, but you still need to read existing code and verify what it actually does.

**Q: Can I do research without a GPU?**

A: Small prototypes and classical geometry experiments run fine on a CPU, though training deep-learning models almost always demands a GPU. When you do not have a local GPU, start with the free tier of Google Colab or your lab's shared server; Colab's free GPUs are plenty for tasks like fine-tuning YOLO.

**Q: Should I learn ROS1 or ROS2?**

A: If you are starting from scratch, go straight to ROS2. Official support for ROS1 reached end-of-life (EOL) in 2025. The main exception is when a legacy package or hardware driver your project depends on exists only in ROS1. In that case, learn what you need for ROS1 first; picking up ROS2 afterward is straightforward because core concepts such as nodes, topics, and services stay the same.

**Q: Where do I find papers?**

A: Start with [arXiv](https://arxiv.org/) for free preprints and [Google Scholar](https://scholar.google.com/) for citation tracking and literature search. When you also want public code, look for the repository link inside the paper or check [Hugging Face Papers](https://huggingface.co/papers/trending). Papers With Code, which long aggregated code and benchmark links, shut down in 2025. To browse proceedings by conference, [CVF Open Access](https://openaccess.thecvf.com/) and [IEEE Xplore](https://ieeexplore.ieee.org/) are reliable starting points.

**Q: Where should I start to study SLAM?**

A: Work through Cyrill Stachniss's [YouTube SLAM lectures](https://www.youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_) alongside reading the ORB-SLAM3 codebase. Going through Ch.9 (camera models) and Ch.14 (SLAM basics) of this guide beforehand makes the lectures much easier to follow.

**Q: How do I find research ideas?**

A: Read the Limitations and Future Work sections of recent conference papers closely. Starting from bottlenecks the authors themselves flag or leave as future work often leads straight to a concrete research problem.

Bridging two subfields that have not yet been cleanly connected is another productive angle. Even so, before jumping straight into implementation when an idea strikes, search thoroughly to check whether prior work already covers that combination. Several papers on *"3D Gaussian Splatting + Semantic SLAM"* already exist, and Ch.18 of this guide also discusses Gaussian maps carrying semantic features. Only after mapping out what has already been done can you target the gap that remains open.

**Q: Which GPU should I buy?**

A: Before comparing model names or spec sheets, run your target model under your intended training or inference setup. First measure whether the model weights, optimizer state, activations, and batch size actually fit in VRAM. After VRAM capacity, weigh precision support, memory bandwidth, power draw, framework compatibility, and an actual benchmark on your workload. The tables below group candidates by memory tier rather than ranking them for purchase.

**Personal (desktop)**

| VRAM | Example cards | Role to evaluate | Check before buying |
|------|---------------|------------------|---------------------|
| 8GB | RTX 4060, RTX 5060 Ti 8GB | Training small CNNs, inference with a limited batch size | Peak memory of the intended model; VFM fine-tuning may not fit |
| 12GB | RTX 3060 12GB, RTX 4070 | Mid-sized inference and training experiments | Generation-specific runtime and used-card condition |
| 16GB | RTX 5060 Ti 16GB, RTX 4070 Ti Super | Larger batches, VFM inference, mid-scale training | Model-specific activation and optimizer memory |
| 24GB | RTX 3090, RTX 4090 | Training that fits within 24GB, 3DGS and VLA experiments | Power, cooling, used warranty, and runtime differences between the 3090 and 4090 |
| 32GB | RTX 5090 | Local experiments that exceed 24GB | Power, case, PSU, and software support |

**Server/lab (data center)**

| GPU memory | Card | Characteristics | Official specifications |
|------------|------|-----------------|-------------------------|
| 16/32GB | V100 SXM2 | First-generation Tensor Cores; no TF32 or BF16 | [V100 datasheet](https://images.nvidia.com/content/technologies/volta/pdf/tesla-volta-v100-datasheet.pdf) |
| 24GB | A10 | PCIe inference and graphics family | [A10 datasheet](https://www.nvidia.com/content/dam/en-zz/Solutions/Data-Center/a10/pdf/a10-datasheet.pdf) |
| 40/80GB | A100 | TF32, BF16, MIG, PCIe/SXM variants | [A100 specifications](https://www.nvidia.com/en-us/data-center/a100/) |
| 80GB | H100 SXM | Hopper, Transformer Engine, NVLink | [H100 specifications](https://www.nvidia.com/en-us/data-center/h100/) |
| 141GB | H200 SXM | 141GB HBM3e and 4.8TB/s memory bandwidth | [H200 specifications](https://www.nvidia.com/en-us/data-center/h200/) |
| 180GB | B200 | Blackwell and 180GB HBM3e; delivered in server configurations | [DGX B200 specifications](https://www.nvidia.com/en-us/data-center/dgx-b200/) |

When reading GPU spec sheets, check which precisions are supported across FP32, TF32, BF16, FP16, and FP8. Also distinguish CUDA core and Tensor Core configurations, dense versus structured-sparsity figures, and PCIe versus SXM form factors. Even when theoretical peak TFLOPS match on paper, actual training time depends heavily on memory bandwidth, kernel efficiency, batch size, and data loading speed. Speedups and memory savings from `torch.amp` vary by model and hardware as well. Before deciding, run a short benchmark on each candidate with the exact same repository, batch size, and precision.

**Notes**:
- For GPUs sold in both 8GB and 16GB variants (such as the RTX 5060 Ti), estimate the peak VRAM of your model and batch beforehand; an 8GB card quickly becomes restrictive for local VFM experiments.
- If you are considering an AMD GPU, confirm ROCm support across every framework and library you rely on; CUDA-only dependencies add non-trivial porting work.
- When your lab already provides A100 or H100 nodes, a personal desktop GPU is mainly useful for interactive debugging and prototyping. Check server capacity and queue availability before spending your budget.
- A used RTX 3090 offers an economical 24GB option, though pricing, warranty, and thermal wear vary widely; verify rated power draw along with your PSU and case clearance.
- Cloud GPU and Colab pricing, assigned hardware, and usage quotas shift frequently. Before buying hardware or committing to a long-term plan, benchmark your real workload on a rented GPU, and confirm current rates and quotas directly on the provider page.

**Q: How many papers should I read per day?**

A: There is no fixed daily quota; adjust reading depth to match your purpose. When starting out, work carefully through even one paper per week using Keshav's three-pass method from §20.4.

Over time, reading just the abstract becomes enough to judge what kind of paper it is and how closely it connects to your work. How deeply you read also depends on context: preparing for a lab seminar requires a different level of detail than dissecting a baseline to modify its code for your own research.

**Q: I am not good at coding — can I still do research?**

A: Coding agents like Claude and Copilot can rapidly scaffold tasks such as *"write a KITTI dataset loader"* or *"add wandb logging to this training loop,"* cutting down boilerplate typing. Still, you must inspect every line they produce.

Reviewing generated code requires domain judgment. An agent may miss why a DataLoader bottlenecks with `num_workers=0`, why training loss collapses to NaN, or where a coordinate convention is inverted inside SLAM code (see Ch.14). Always run the code on known inputs and cross-check it against trusted reference implementations before accepting it.

Reading well-engineered open-source codebases such as ORB-SLAM3, Ultralytics, and HuggingFace Transformers also pays off. Tracing why each module is structured the way it is naturally sharpens your eye for code review.

**Q: How do I prepare a conference presentation?**

A: Conference talks generally fall into oral presentations and poster presentations. Because session lengths, poster board dimensions, and presentation languages vary by conference, always follow the venue's official presenter guidelines first.

- **Poster**: A0 portrait is a common format, though check first whether the conference specifies its own size and orientation. Favor large figures and crisp visual takeaways over dense paragraphs so passersby can grasp the problem and main result in seconds, and rehearse your walk-through with labmates beforehand.
- **Oral**: Fifteen to twenty minutes is a typical slot, though verify your session's exact time limit and plan around it. Size your slide deck to that budget, keep one clear message per slide, and prepare backup demo videos or appendix slides for likely Q&A points.
- **For both**: Confirm the presentation language early, then rehearse from a written script while focusing on pacing, clarity, and timing rather than word-for-word memorization.

**Q: Reading English papers is too hard — what do I do?**

A: It gets noticeably easier once domain familiarity builds up alongside reading mileage. A few practical habits speed up that curve:

- **Map the structure first**: Many empirical papers follow Introduction → Related Work → Method → Experiments → Conclusion. Still, contributions can also center on problem formulation, datasets, evaluation protocols, or analysis. Scan the title and section headings first to see the paper's real outline.
- **Learn recurring phrasing early**: Phrases such as *"ablation study"*, *"state-of-the-art"*, and *"we empirically show"* recur in paper after paper. Cataloging them carefully across your first few papers noticeably cuts down unfamiliar phrasing later on.
- **Use translation tools without guilt**: Leaning on DeepL or Google Translate for tricky sentences is completely fine; just avoid reading *only* the translation if you want your English fluency to grow. Follow a loop of *"original English → check translation → reread the original."*
- **Highlight as you read**: Marking key claims in your PDF reader makes revisiting papers weeks later effortless. Use whichever viewer feels comfortable, such as Adobe Acrobat or Zotero's built-in reader.

## C. Troubleshooting Guide

When running experiment code, environment setup and dependency conflicts block progress more often than the algorithm itself. Below are symptom-by-symptom fixes for the Ubuntu system commands, CUDA/PyTorch, ROS2, Docker, OpenCV, and C++ build errors most commonly encountered in the lab.

### C.0 Ubuntu System Commands

**Frequently used apt commands**

These core commands cover installing packages and recovering from broken dependencies on Ubuntu.

```bash
sudo apt update                  # refresh the package list
sudo apt upgrade                 # upgrade installed packages
sudo apt install <package>       # install a package
sudo apt remove <package>        # remove a package (keep config files)
sudo apt purge <package>         # fully remove package + config files
sudo apt autoremove              # remove unused dependencies
apt list --installed             # list installed packages
apt search <keyword>             # search for a package
sudo apt --fix-broken install    # recover from broken dependencies
```

Reference: [Jinyong Jeong's blog](https://jinyongjeong.github.io/2016/06/07/Ubuntu_apt_get_commend/).

**SSH key setup (server access without a password)**

Generate your public key (`~/.ssh/id_ed25519.pub`) using the steps in Ch.16 §16.4.2. Register it with your GitHub account to push over SSH remotes (`git@github.com:...`) without entering a password. Repositories cloned over HTTPS authenticate with a personal access token or a credential helper instead. Reference: [Jinyong Jeong's blog](https://jinyongjeong.github.io/2016/06/02/SSH_keygen_setting/).

**CPU performance mode setup (for experiments)**

In SLAM and deep-learning benchmarks, aggressive CPU frequency scaling can introduce erratic latency spikes. Switch the governor to `performance` during timed runs:

```bash
# Check the current CPU governor
cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor

# Switch to performance mode (all cores)
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor

# Persistent setting (survives reboot)
sudo apt install cpufrequtils
echo 'GOVERNOR="performance"' | sudo tee /etc/default/cpufrequtils
sudo systemctl restart cpufrequtils
```

On laptops, performance mode drains the battery quickly, so enable it only when plugged into AC power. Reference: [Jinyong Jeong's blog](https://jinyongjeong.github.io/2020/02/04/Ubuntu_cpu_freq_change/).

### C.1 CUDA / PyTorch

Out-of-memory errors and CUDA version mismatches are among the first errors you hit in deep-learning experiments.

**Problem**: `CUDA out of memory`

**Solution**: Lower the batch size first, clear the cache, and then combine gradient accumulation with mixed precision (`torch.autocast`):

```python
import torch

# 1. Reduce batch size (try this first)
batch_size = 16  # → 8 or 4

# 2. Clear memory
torch.cuda.empty_cache()

# 3. Gradient accumulation + AMP
accumulation_steps = 4
num_batches = len(dataloader)
scaler = torch.amp.GradScaler("cuda")
optimizer.zero_grad()

for i, (inputs, labels) in enumerate(dataloader):
    group_start = (i // accumulation_steps) * accumulation_steps
    group_size = min(accumulation_steps, num_batches - group_start)

    with torch.autocast(device_type="cuda", dtype=torch.float16):
        output = model(inputs)
        loss = criterion(output, labels) / group_size

    scaler.scale(loss).backward()

    is_update_step = ((i + 1) % accumulation_steps == 0) or ((i + 1) == num_batches)
    if is_update_step:
        scaler.step(optimizer)
        scaler.update()
        optimizer.zero_grad()
```

Memory savings and speedups from AMP depend on the model, GPU generation, and specific operators used, so check both peak VRAM and numerical stability with the exact same batch and model.

**Problem**: `CUDA version mismatch` (mostly when building CUDA extensions yourself)

**Solution**: Check both the system `nvcc` version and the CUDA runtime version recognized by PyTorch.

```bash
# Check the installed CUDA version
nvcc --version

# Check the CUDA version PyTorch sees
python -c "import torch; print(torch.version.cuda)"

# The two values may differ, and that is normal. The wheel bundles its own CUDA
# runtime, so if the driver supports that runtime, leave the install alone.
# The exception is building CUDA extensions yourself: then the major versions of
# nvcc and torch.version.cuda must match, and only then should you reinstall.
pip install torch --index-url https://download.pytorch.org/whl/cu126
```

**Problem**: `RuntimeError: CUDA error: device-side assert triggered`

**Solution**: This error typically happens when a class index or tensor index falls out of range. Switching briefly to CPU often surfaces a clearer traceback. Alternatively, set `CUDA_LAUNCH_BLOCKING=1` to force synchronous kernel execution on the GPU so the stack trace points directly to the offending operation:

```bash
CUDA_LAUNCH_BLOCKING=1 python train.py
```

### C.2 ROS

In ROS2, missing workspace environment variables or mismatched communication settings between nodes often cause data streams to drop silently.

**Problem**: `Package not found`

**Solution**: First check whether you have sourced `setup.bash` from the built workspace in your current shell.

```bash
# Check that the workspace is sourced
source ~/ros2_ws/install/setup.bash

# Check that the package is installed
ros2 pkg list | grep package_name

# Add sourcing to .bashrc (so you do not do it manually every time)
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
```

**Problem**: `TF tree not connected`

**Solution**: Visualize the TF tree to locate the disconnected link, and publish a static transform if a fixed transform is missing.

```bash
# Check the TF tree
ros2 run tf2_tools view_frames

# Add a static transform (example); omitted pose arguments default to 0
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id camera_link
```

**Problem**: `Topic not published` / data is not coming in

**Solution**: Check whether the topic is active and receiving messages, then inspect for QoS mismatches, a frequent cause in ROS2.

```bash
# List currently active topics
ros2 topic list

# Check data on a specific topic
ros2 topic echo /camera/image_raw --once

# Check for QoS mismatches (common in ROS2)
ros2 topic info /camera/image_raw -v
```

### C.3 Docker

Container permissions, GUI forwarding, and GPU passthrough are the main hurdles when running Docker on a lab machine.

**Problem**: `Permission denied`

**Solution**: Add the current user to the `docker` group and start a new login session.

```bash
# Add the user to the docker group
sudo usermod -aG docker $USER
# Log out and log back in
```

**Problem**: GUI programs do not run

**Solution**: Forward the host's X11 socket and `DISPLAY` environment variable into the container so GUI windows can open.

```bash
# X11 forwarding
xhost +local:docker
docker run -it --env DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix ...
```

**Problem**: GPU not detected inside Docker

**Solution**: Install `nvidia-container-toolkit` and register it with the Docker runtime following Ch.16 §16.3.3, then pass `--gpus all` when launching the container.

### C.4 OpenCV

OpenCV often breaks at runtime or build time due to missing GUI backends in pip wheels or path conflicts with ROS's `cv_bridge`.

**Problem**: `cv2.imshow() not working`

**Solution**: If the headless package (which omits GUI backends) is installed, remove it and install the standard package.

```bash
# Remove the headless OpenCV build and reinstall
pip uninstall opencv-python-headless
pip install opencv-python
```

**Problem**: OpenCV conflicts with ROS's cv_bridge

**Solution**: Running `colcon build` while a conda or venv Python environment is active can mix up the OpenCV and Python paths `cv_bridge` resolves. Specify the system Python executable explicitly when building:

```bash
# When ROS's cv_bridge references the system OpenCV,
# it can conflict with OpenCV in a conda/venv environment.
# Fix: specify the Python path explicitly when building the ROS workspace.

colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### C.5 Build/compile

When compiling C++ SLAM codebases from source, version mismatches in system-wide libraries such as OpenCV or Eigen frequently stop the build.

**Problem**: ORB-SLAM3 build error (OpenCV version conflict)

**Solution**: Align the OpenCV version in `CMakeLists.txt` with OpenCV 4.x, and use the prerequisite script inside the Pangolin repository when building Pangolin.

```bash
# Some APIs changed in OpenCV 4.x
# Check the OpenCV version in CMakeLists.txt:
#   find_package(OpenCV 4 REQUIRED)

# On Pangolin build errors: install dependencies with the script in the repository
# (libpython2.7-dev is no longer available on Ubuntu 24.04+)
git clone --recursive https://github.com/stevenlovegrove/Pangolin.git
cd Pangolin
./scripts/install_prerequisites.sh recommended
cmake -B build
cmake --build build
```

**Problem**: Eigen version errors

**Solution**: Check the installed Eigen3 version on the system, and install the official development package if it is missing.

```bash
# Check the system Eigen version
pkg-config --modversion eigen3

# Install the Eigen development package provided by the repository
sudo apt-get install libeigen3-dev
```

## D. Checklist: Things to Confirm Before Starting Research

After setting up a new server or research workstation, work through these four checklists before starting real experiments so nothing essential is missing.

### D.1 Environment setup

- [ ] Ubuntu installed: match the ROS2 distribution you plan to use (see Ch.15 §15.1.1 and Ch.16 §16.2.1)
- [ ] NVIDIA driver installed (verify with `nvidia-smi`)
- [ ] CUDA toolkit installed (verify with `nvcc --version`)
- [ ] cuDNN installed (verify a system install via `cudnn_version.h`)
  - Note: `torch.backends.cudnn.version()` reports the cuDNN version bundled with PyTorch.
- [ ] Conda or venv environment configured
- [ ] PyTorch GPU execution verified (`torch.cuda.is_available()`)
- [ ] ROS2 installed if needed: Humble on Ubuntu 22.04, Jazzy on 24.04, Lyrical on Ubuntu 26.04
- [ ] Git identity configured (`git config --global user.name/email`)
- [ ] Docker installed (optional, though strongly recommended for reproducibility)
- [ ] VS Code and core extensions installed (Python, Remote-SSH, Jupyter)

### D.2 Foundational knowledge

- [ ] Python fundamentals (classes, decorators, list comprehensions)
- [ ] NumPy array operations (broadcasting, indexing, reshaping)
- [ ] OpenCV image processing (reading, geometric transforms, filtering, keypoints)
- [ ] Linear algebra essentials (matrix multiplication, eigendecomposition, SVD)
- [ ] Probability and statistics essentials (Bayes' theorem, Gaussian distributions, MLE/MAP)

### D.3 Research tools

- **Paper-reading tools** (note templates and citation workflows): [Research Notes Ch.15](../../research-notes/guide.html#chapter-15) *(Korean only)*
- **Manuscript-writing tools**: [Research Notes Part 2](../../research-notes/guide.html#chapter-16) *(Korean only)*
- **Conference preparation**: [Research Notes Ch.34](../../research-notes/guide.html#chapter-34) *(Korean only)*
- **Tools and learning paths tailored to Spatial AI**: Sections 20.4 and 20.7 of this guide

### D.4 Dataset preparation

- [ ] Download the dataset required for your task
- [ ] Inspect the data layout (image dimensions, depth scale and units, coordinate conventions)
- [ ] Implement a clean `Dataset`/`DataLoader` pipeline in PyTorch
- [ ] Write quick visualization utilities to sanity-check inputs and labels

## E. First-Week Survival Guide

In your first week in a lab, you do not need to understand every paper or run a complete experiment pipeline. Your real goal is to get your accounts and compute environment working and locate the codebase, datasets, and documentation you will work with. The Day 1–7 schedule below is a typical example, so adjust the order flexibly around account provisioning, hardware access, and your lab's onboarding routine.

### Day 1–2: Build the environment

Focus the first two days on connecting to the lab infrastructure and getting your core development tools in place.

```
[ ] Get a lab server account (ask the admin)
[ ] Confirm SSH access to the server
[ ] Configure VS Code Remote-SSH
[ ] Create a conda environment on the server
[ ] Confirm PyTorch + CUDA work
[ ] Join the lab's GitHub organization
[ ] Join the Slack/Discord channel
```

> **Tip**: When you get stuck on server setup, avoid spending days wrestling with it alone; share the command you ran, what you expected, and the actual output with a senior lab member. Giving them those details narrows down the problem much faster.

### Day 3–4: Get to know the existing code

Once the environment is ready, download and run the codebase and data your lab actively uses.

```
[ ] Clone the lab's existing code/project repositories
[ ] Read the README (if any)
[ ] Try building and running the existing code
[ ] Download datasets and configure paths
[ ] Run a simple demo
```

> **Tip**: Someone else's code rarely runs cleanly on the first try. Rather than panicking, check environment variables, data paths, and package version differences first, and search the official documentation and GitHub issues using the error message.

### Day 5: Start reading papers

Once you have seen the code run, start reading the papers behind it. [Grad Notes Ch.4](../../grad-notes/guide.html#chapter-4) covers how to ask for a first paper recommendation and talk productively with labmates. For finding your research footing during the first week, see [Grad Notes Ch.7](../../grad-notes/guide.html#chapter-7) *(Korean only)*.

> **Tip**: Not understanding a paper on the first try is completely normal. In week one, you do not need to prove every equation; coming away able to answer *"What problem is this paper trying to solve?"* is enough.

### Day 6–7: Get the research direction

Wrapping up the first week means grasping the lab's bigger picture. Read Ch.18 on research directions, and organize your lab's recent papers and active projects by theme. Marking where they overlap with senior lab members' topics also clarifies at a glance whom to ask about what.

### Things you do not need to do in the first week

To avoid burning out under unrealistic expectations early on, keep in mind what you do not need to force yourself to accomplish in week one.

- Understand every equation in a paper: that fluency comes naturally as background knowledge builds.
- Track every latest research trend: rather than skimming everything at once, start from your own topic and broaden gradually.
- Write all code from scratch: start by running existing code and modifying small parts.
- Configure a GPU server completely on your own: if the lab already has verified environment files, containers, or setup instructions, start from there.
- Present a finished research idea: learn the context of the problems and tools the lab works on first.

### Mindset for survival

Attitudes and work habits for handling early-stage uncertainty and trial and error are covered at length in the *Grad Notes* chapters below *(linked chapters are Korean only)*:

- *Not knowing at first is expected* → [Grad Notes Ch.13 — The Weight of Autonomy](../../grad-notes/guide.html#chapter-13), §13.2
- *"It does not work" is not a report; share your prediction, what you tried, and what happened* → [Grad Notes Ch.10 — One Question per Email](../../grad-notes/guide.html#chapter-10), §10.3
- *Keep records clean enough for your future self to reconstruct the experiment* → [Grad Notes Ch.8 — Using Time](../../grad-notes/guide.html#chapter-8), §8.5
- *Start from a small, working code path* → [Grad Notes Ch.11 — The Tool Trap](../../grad-notes/guide.html#chapter-11), §11.1
- *Measure yourself against your own past work, not a peer's current position* → [Grad Notes Ch.14 — The Comparison Trap](../../grad-notes/guide.html#chapter-14), §14.3
