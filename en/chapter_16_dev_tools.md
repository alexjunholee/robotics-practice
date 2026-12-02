# Ch.16 — Development Environment & Tools

Robotics software is unusually sensitive to exact version combinations of CUDA, Python, ROS, and system libraries. Trying to run code from a single paper often ends up touching system-wide libraries and breaking an existing ROS workspace. Before running experiments, settle on a language and OS stack and set up tools that isolate each project so the environment reproduces on another machine.

## 16.1 Programming Languages

Even with AI coding agents writing much of the boilerplate and scripts, reading and understanding code directly remains essential. Cloning another researcher's repository to trace its structure, checking agent-generated code for subtle bugs, and deciding where to fix a stalled robot still fall to the engineer. Robotics workflows split the stack: C++ for the performance-critical core, and Python for experiments and training pipelines.

### 16.1.1 C++

Latency-sensitive modules such as real-time control loops, ROS nodes, SLAM, and high-rate sensor processing are written in C++. Core open-source packages common in robotics labs, including ORB-SLAM3, LOAM, and VINS-Mono, are mostly C++ as well. Even without building them from scratch, you still need to read their structure and modify them (see Ch.1 §1.5).

C++ runs fast and gives direct control over memory, which suits real-time systems. At the same time, its syntax is demanding, compile-and-debug cycles take longer, and pointer mistakes easily cause memory errors. Modern C++ (C++17/20) has become standard in recent open-source robotics codebases, replacing old C-style raw pointers with smart pointers, range-based loops, and lambda expressions. Readability and safety have improved noticeably as a result. The three constructs that show up most often in code are:

```cpp
// Smart pointer
auto ptr = std::make_shared<MyClass>();

// Range-based for
for (const auto& item : container) { ... }

// Lambda
auto func = [&](int x) { return x * 2; };
```

`std::make_shared` manages object lifetimes automatically to reduce memory leaks. Range-based loops with `const auto&` avoid unnecessary copies, while lambdas pass concise callbacks or sorting criteria. Refer to the resources below to build fluency in modern C++ syntax and safe design patterns.

> **Further reading**
> - [C++ Core Guidelines](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines) — Modern C++ coding guidelines maintained by Bjarne Stroustrup and Herb Sutter.
> - [The Cherno - C++ Playlist](https://www.youtube.com/playlist?list=PLlrATfBNZ98dudnM48yfGUldqGD0S4FFb) — Video series covering C++ from basics to advanced topics.
> - [Modernes C++](https://www.modernescpp.com/index.php) — Blog offering a systematic treatment of C++17, C++20, and C++23 features.

> **⚠ Target-environment check**: When asking a coding agent for C++ code, state whether the target is x86 or Jetson (ARM) and whether cross-compilation is used. Verify that every generated dependency and build flag supports that target architecture.

### 16.1.2 Python

While C++ handles real-time computation and control on the robot, Python handles rapid prototyping, deep-learning training and inference, data analysis, and visualization. It is especially productive for writing PyTorch training scripts and data-preprocessing pipelines. It also pairs well with coding agents for drafting code quickly, provided you can check tensor shapes and execution outputs directly and spot data-loading bottlenecks.

Across robotics and vision projects, the core packages installed almost every time cover numerical computing, image and 3D processing, and deep learning:

```bash
pip install numpy scipy matplotlib
pip install opencv-python open3d
pip install torch torchvision
pip install transformers  # HuggingFace
```

The syntax itself is concise, and learning Python idioms such as generators, decorators, and vectorized operations keeps research code much cleaner.

> **Further reading**
> - [Real Python](https://realpython.com/) — Structured tutorials covering Python from fundamentals to advanced patterns.
> - [Fireship - Python in 100 Seconds](https://www.youtube.com/watch?v=x7X9w_GIm1s) — Quick overview of Python.

## 16.2 Development Environment Setup

Once the languages are chosen, the next step is installing the operating system, GPU drivers, and package environments. In robotics development, getting these low-level versions to work together accounts for half the troubleshooting time.

### 16.2.1 Ubuntu

Ubuntu is the primary supported operating system for ROS and provides the richest documentation and troubleshooting coverage for NVIDIA drivers, CUDA, and cuDNN. Partial workflows can run on macOS or Windows via Docker or virtual machines. However, connecting cleanly to physical robots and sensor drivers requires standardizing on the Ubuntu LTS release paired with your target ROS2 distribution:

- Ubuntu 22.04 LTS (ROS2 Humble)
- Ubuntu 24.04 LTS (ROS2 Jazzy)
- Ubuntu 26.04 LTS (ROS2 Lyrical, released May 2026)

On a fresh Ubuntu machine, start by installing compilers, build tools, Python environment packages, and terminal utilities:

```bash
# Basic tools
sudo apt update && sudo apt upgrade -y
sudo apt install -y build-essential cmake git curl wget

# Python-related
sudo apt install -y python3-pip python3-venv

# Development tools
sudo apt install -y vim tmux htop
```

If you connect to remote servers often, learn `tmux` and `htop` early for a big payoff in efficiency. `tmux` splits panes and keeps sessions alive across disconnects, while `htop` lets you monitor resource usage.

> **Further reading**
> - [The Missing Semester of Your CS Education (MIT)](https://missing.csail.mit.edu/) — Practical course covering shell scripting, Vim, `tmux`, Git, and everyday developer tools rarely taught in standard CS classes.
> - [Fireship - Linux in 100 Seconds](https://www.youtube.com/watch?v=rrB13utjYV4) — Rapid conceptual overview of Linux.

### 16.2.2 CUDA / cuDNN

GPU acceleration is essential for training deep-learning models. Beginners often assume the host CUDA version must match PyTorch's CUDA version identically. What actually matters is whether the installed NVIDIA GPU driver supports the CUDA runtime bundled inside PyTorch. First, check the current machine's driver and CUDA toolkit status:

```bash
nvidia-smi          # GPU status
nvcc --version      # CUDA version
```

Match your CUDA and cuDNN versions against the official compatibility table of the PyTorch or TensorFlow release you plan to run.

> **Further reading**
> - [PyTorch - Previous Versions](https://pytorch.org/get-started/previous-versions/) — Compatibility matrix for matching PyTorch releases with CUDA versions. Check before installing.
> - [NVIDIA CUDA Toolkit Documentation](https://docs.nvidia.com/cuda/) — Official NVIDIA CUDA documentation.

**NVIDIA driver install troubleshooting**

When installing NVIDIA drivers on a fresh Ubuntu machine, the most frequent failure is a conflict with `nouveau`, the default open-source kernel driver. Blacklist `nouveau`, rebuild the initramfs, and install the driver via `apt`:

```bash
# Disable nouveau
sudo bash -c "echo blacklist nouveau > /etc/modprobe.d/blacklist-nvidia-nouveau.conf"
sudo bash -c "echo options nouveau modeset=0 >> /etc/modprobe.d/blacklist-nvidia-nouveau.conf"
sudo update-initramfs -u
sudo reboot

# Install the driver (recommended: use apt)
sudo apt install nvidia-driver-535  # adjust the version to your GPU
sudo reboot
```

After rebooting, run `nvidia-smi` to verify that the GPU model name and driver version appear normally.

```bash
# Verify
nvidia-smi
```

If the GPU still is not detected, check two things. First, run `sudo dkms status` to verify that the kernel module built and installed cleanly, and `lsmod | grep nvidia` to confirm it is loaded in the kernel. Second, if UEFI Secure Boot is enabled, the kernel blocks unsigned modules. Enroll a Machine Owner Key (MOK), switch to a distribution-signed driver package, or disable Secure Boot in BIOS. For an installation walkthrough, see [Jinyong Jeong's blog](https://jinyongjeong.github.io/2016/11/22/ubuntu_graphic_driver_install/).

**CUDA/cuDNN version compatibility**

Official PyTorch wheels bundle their own CUDA runtime libraries, so they do not need to match the host's standalone CUDA toolkit (`nvcc`). However, if the NVIDIA driver is older than PyTorch's CUDA runtime, `import torch` succeeds while `torch.cuda.is_available()` returns `False` or errors on the first GPU call. Check compatibility in this order:

```bash
# 1. Check the GPU
nvidia-smi  # The "CUDA Version" in the top right is the "max version supported by the driver"

# 2. Check the installed CUDA toolkit
nvcc --version

# 3. Check which CUDA PyTorch is using
python -c "import torch; print(torch.version.cuda)"

# Compare: max version supported by driver (1) >= PyTorch CUDA runtime (3)
# Official combinations: https://pytorch.org/get-started/locally/
```

As long as the number in the top right of `nvidia-smi` is at least `torch.version.cuda`, wheel-based training code runs normally. You only need to worry about `nvcc` when compiling C++/CUDA extensions directly or building from source. For a full walkthrough of CUDA setup, see [Jinyong Jeong's blog](https://jinyongjeong.github.io/2016/09/19/cuda_setting/).

**Building OpenCV + CUDA from source**

Prebuilt OpenCV packages from `apt` (`python3-opencv`) and `pip` (`opencv-python`) omit CUDA support for broad compatibility. Workflows that require GPU-accelerated vision, such as OpenCV's DNN module or CUDA optical flow, must compile OpenCV together with `opencv_contrib` from source:

```bash
# Install dependencies
sudo apt install -y build-essential cmake git libgtk2.0-dev pkg-config \
    libavcodec-dev libavformat-dev libswscale-dev \
    libtbb-dev libjpeg-dev libpng-dev \
    python3-dev python3-numpy   # required for BUILD_opencv_python3=ON. Check the Python 3 entry in the cmake summary

# OpenCV + contrib source
git clone https://github.com/opencv/opencv.git
git clone https://github.com/opencv/opencv_contrib.git

# Build (enable CUDA)
cd opencv && mkdir build && cd build
# Adjust CUDA_ARCH_BIN to your GPU (RTX 3090=8.6, RTX 4090=8.9). A comment cannot follow a line continuation (\)
cmake -D CMAKE_BUILD_TYPE=Release \
      -D CMAKE_INSTALL_PREFIX=/usr/local \
      -D OPENCV_EXTRA_MODULES_PATH=../../opencv_contrib/modules \
      -D WITH_CUDA=ON \
      -D CUDA_ARCH_BIN="8.6" \
      -D WITH_CUDNN=ON \
      -D OPENCV_DNN_CUDA=ON \
      -D BUILD_opencv_python3=ON \
      ..
make -j$(nproc)
sudo make install
```

Set `CUDA_ARCH_BIN` carefully to match your GPU's compute capability; an incorrect architecture flag can compile cleanly yet produce degraded performance or runtime kernel errors. Consult [NVIDIA GPU Compute Capability](https://developer.nvidia.com/cuda/gpus) before building.

In ROS environments, `pip`-installed OpenCV and `apt`-installed `cv_bridge` frequently collide over shared library versions (see Ch.21 Appendix C.4). Compiling CUDA OpenCV directly onto the host complicates system paths even further, so isolating custom builds inside a Docker container (§16.3) keeps the host environment clean and safe.

For a detailed build guide, see [Dark Programmer — building OpenCV + CUDA from source](https://darkpgmr.tistory.com/184).

### 16.2.3 Environment Management

Different projects routinely demand incompatible Python interpreters and library versions. Installing packages with global `pip` quickly creates "dependency hell," where fixing a library for project A breaks project B. Isolating each project inside a dedicated virtual environment prevents those collisions.

When you need different Python versions per project or want to bundle non-Python binary dependencies cleanly, **Conda** is convenient:

```bash
# Install Miniconda
wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash Miniconda3-latest-Linux-x86_64.sh
# If you allowed conda init at the end of installation, reopen your shell so conda activate works

# Create an environment
conda create -n myenv python=3.10
conda activate myenv

# Install packages
# PyTorch stopped publishing to the pytorch Anaconda channel as of 2.6. Use the pip index inside the conda environment
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu126
```

If you only want lightweight package-list isolation without installing extra tools, **`venv`** in Python's standard library is enough:

```bash
python3 -m venv myenv
source myenv/bin/activate
pip install -r requirements.txt
```

For example, an older SLAM codebase may require Python 3.8 while a newer Transformer model requires Python 3.10. Switching between `conda activate slam_env` and `conda activate transformer_env` lets you run both projects concurrently without conflicts.

> **Further reading**
> - [Conda Documentation - Managing Environments](https://docs.conda.io/projects/conda/en/latest/user-guide/tasks/manage-environments.html) — Official guide to managing Conda environments.
> - [Python venv Documentation](https://docs.python.org/3/library/venv.html) — Official Python virtual environment reference.

## 16.3 Docker

While virtual environments prevent Python package conflicts, Docker goes a layer deeper and isolates the Linux system libraries, ROS distribution, and CUDA version underneath.

### 16.3.1 Why Docker?

Conda and `venv` isolate Python packages, yet they cannot prevent conflicts across host OS `apt` packages, Ubuntu system libraries, C++ build tools, ROS, or the CUDA runtime. Docker packages the OS user space, system libraries, and runtime configuration into a single image. Any teammate or lab server running that image reproduces the same execution environment directly, which also makes archiving a paper's codebase straightforward.

### 16.3.2 Basic Usage

The commands and example below use CUDA 12.1 on Ubuntu 22.04 (`nvidia/cuda:12.1.0-devel-ubuntu22.04`). To target a different CUDA or Ubuntu version, swap the image tag.

```bash
# Pull an image
docker pull nvidia/cuda:12.1.0-devel-ubuntu22.04

# Run a container
docker run -it --rm \
    --gpus all \
    -v $(pwd):/workspace \
    nvidia/cuda:12.1.0-devel-ubuntu22.04 bash

# Build a Dockerfile
docker build -t my_image .
```

In `docker run`, `--rm` deletes the container automatically when you exit the shell so leftovers do not accumulate. The `-v` volume mount connects your current host directory to `/workspace` inside the container in real time. Rather than reinstalling packages manually every time you start a container, write the setup steps into a `Dockerfile` and bake them into an image.

**Example Dockerfile**:

```dockerfile
FROM nvidia/cuda:12.1.0-devel-ubuntu22.04

RUN apt-get update && apt-get install -y \
    python3-pip git

COPY requirements.txt /tmp/
RUN pip3 install -r /tmp/requirements.txt

WORKDIR /workspace
```

Encoding the build steps in a `Dockerfile` lets you restore the exact same environment with a single `docker build` even when moving to a new server months later.

> **Further reading**
> - [Docker official Getting Started Guide](https://docs.docker.com/get-started/) — Best starting point for understanding containers, images, and bind mounts.
> - [NetworkChuck - Docker Tutorial](https://www.youtube.com/watch?v=eGz9DS-aIeY) — Accessible introductory video on Docker concepts.
> - [Fireship - Docker in 100 Seconds](https://www.youtube.com/watch?v=Gjnup-PuquQ) — Quick overview of how Docker containers work.

### 16.3.3 NVIDIA Container Toolkit

Because standard Docker containers run in isolation, they cannot access host GPUs directly. To run CUDA and PyTorch inside a container, install `nvidia-container-toolkit` on the host and register GPU support with the Docker daemon. Since Docker 19.03, containers request GPU access with the `--gpus all` flag instead of the older `--runtime=nvidia` option.

```bash
# Install nvidia-container-toolkit (Ubuntu 22.04/24.04)
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | \
    sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit

# Register the NVIDIA runtime with the Docker daemon
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker

# Test
docker run --rm --gpus all nvidia/cuda:12.4.1-base-ubuntu22.04 nvidia-smi
```

When the final test command prints the same `nvidia-smi` table as the host, the container is ready to use the GPU.

### 16.3.4 Practical Recipe: ROS2 + GPU + GUI + Sensors

Robotics development containers often need GPU access for deep-learning training, GUI output for RViz and Gazebo windows, and physical sensor access for USB cameras or LiDAR all at once. The recipe below adapts [turlucode/ros-docker-gui](https://github.com/turlucode/ros-docker-gui) for `nvidia-container-toolkit` and ROS2 Humble using the Ubuntu 22.04-based `osrf/ros:humble-desktop` image. To use another ROS2 distribution such as Jazzy, update the image tag together with every package name and path containing `humble`.

**Step 1: Prepare X11 forwarding (host)**

Grant local X11 display access on the host before starting GUI tools inside the container:

```bash
# Run once on the host
sudo apt-get install -y xauth
xhost +local:docker
```

`xhost +local:docker` adds an access rule permitting local connections. Because `xhost` controls access at the host level, enabling it opens the X server to all local connections, including any Docker container. When you need to restrict access to a specific container, use `xauth` cookie-based authentication instead.

**Step 2: Run script**

Once X11 is ready, write a launch script that attaches the GPU, GUI sockets, USB devices, and ROS2 workspace volume together:

```bash
#!/bin/bash
# run_ros2_docker.sh — full setup for GPU + GUI + USB sensors

docker run --rm -it \
    --gpus all \
    --privileged \
    --net=host \
    --ipc=host \
    -e DISPLAY=$DISPLAY \
    -e QT_X11_NO_MITSHM=1 \
    -e ROS_DOMAIN_ID=42 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v $HOME/.Xauthority:/root/.Xauthority:ro \
    -v /dev:/dev \
    -v $HOME/ros2_ws:/root/ros2_ws \
    --name ros2_dev \
    osrf/ros:humble-desktop \
    bash
```

Each flag serves a clear role:

| Flag | Role |
|--------|------|
| `--gpus all` | GPU passthrough (nvidia-container-toolkit) |
| `--privileged` | Full access to USB/serial devices. In production, map individually with `--device` |
| `--net=host` | Share host network to simplify DDS multicast setup. Optional, depending on the communication setup |
| `--ipc=host` | Shared memory. Required by GUI tools like RViz |
| `-e QT_X11_NO_MITSHM=1` | Workaround used when RViz and similar tools exit because of MIT-SHM compatibility problems |
| `-e ROS_DOMAIN_ID=42` | Isolates from other ROS2 systems on the same network. Separate domain IDs when multiple systems share a network |
| `-v /dev:/dev` | Sensor USB may be plugged in at any time, so mount all of /dev. Pairs with `--privileged` |
| `-v .Xauthority` | X11 authentication. Required to avoid `cannot open display` errors when skipping the Step 1 xhost setup |

For production deployment, tighten security and isolation by replacing `--privileged` and the full `/dev` bind mount with explicit device flags such as `--device=/dev/ttyUSB0`.

**Step 3: Save the container after work**

Because Step 2 passes `--rm`, Docker deletes the container the moment you exit its shell, discarding any changes made inside it. To keep newly installed packages, either snapshot the running container with `docker commit` from a second host terminal or omit `--rm` when launching:

```bash
# If you installed packages or did other work inside the container, commit it
docker commit ros2_dev my_ros2_workspace:v1

# Next time, run from the saved image
# In run_ros2_docker.sh just change the image name
```

**Managing it with a Dockerfile** (recommended over `docker commit`):

While `docker commit` works as a stopgap, writing the installation steps into a `Dockerfile` from the start is much cleaner when sharing with a team or revisiting the environment months later.

```dockerfile
FROM osrf/ros:humble-desktop

# Basic tools
RUN apt-get update && apt-get install -y \
    python3-pip git wget curl vim \
    ros-humble-rviz2 \
    ros-humble-rqt* \
    && rm -rf /var/lib/apt/lists/*

# Python packages
RUN pip3 install torch torchvision numpy opencv-python-headless

# ROS2 workspace
RUN mkdir -p /root/ros2_ws/src
WORKDIR /root/ros2_ws

# If there are packages that need source build, put them here
# RUN cd src && git clone https://github.com/...
# RUN . /opt/ros/humble/setup.sh && colcon build

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
```

Although an image saved with `docker commit` keeps its layer history, no human-readable specification records which exact commands and options installed each package, making it hard to recreate or modify selectively later. A `Dockerfile` turns the environment itself into documentation.

> **Further reading**
> - [turlucode/ros-docker-gui](https://github.com/turlucode/ros-docker-gui) — Reference repository for ROS + NVIDIA + GUI Docker setups; its current README gives examples for ROS 1 Noetic and ROS 2 Jazzy.
> - [NVIDIA Container Toolkit Documentation](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/index.html) — Official NVIDIA Container Toolkit installation guide.
> - [OSRF Docker Images](https://hub.docker.com/r/osrf/ros) — Official ROS Docker images (`humble-desktop` includes GUI packages).

> **Docker requirements check**: When asking a coding agent for a setup, state up front whether you need ROS2, GPU acceleration, USB sensors, and GUI visualization together. Snippets generated in isolation often conflict in their permission and network flags. Check whether the final `docker run` command requires `QT_X11_NO_MITSHM`, `ROS_DOMAIN_ID`, and `--device` mappings.

## 16.4 Remote Management: Git, SSH, File Transfer

Robotics experiments rarely stay on a single laptop. Model training runs on a lab GPU server, control code deploys onto an onboard robot PC, and modified code has to be shared across teammates. Git, SSH, file-transfer utilities, and Tailscale hold that distributed workflow together.

### 16.4.1 Git/GitHub

#### 16.4.1.1 Basic Workflow

Git records code change history and snapshots at the time of each experiment. Logging the commit hash alongside an experiment's results lets you trace which change caused a sudden performance drop days later and roll back to an earlier state. The daily workflow runs through cloning, checking status and diffs, staging and committing, and pushing:

```bash
# Clone a repository
git clone https://github.com/user/repo.git

# Check changes
git status
git diff

# Commit
git add .
git commit -m "feat: add new feature"

# Push
git push origin main
```

Before staging everything with `git add .`, get into the habit of checking `git status` and `git diff` so large data files or temporary artifacts do not slip into the commit.

> **Further reading**
> - [GitHub's Git Handbook](https://docs.github.com/en/get-started/using-git/about-git) — Official guide introducing Git's core model and workflows.
> - [The Missing Semester - Version Control (Git)](https://missing.csail.mit.edu/2020/version-control/) — MIT lecture explaining Git's internal DAG data model.

#### 16.4.1.2 Branching Strategy

When experimenting alone, a single `main` branch may get you by, but once multiple people edit the same repository, branches are necessary to keep individual experiments from colliding with the stable version.

Large software releases sometimes use **Git Flow**, which assigns strict branch roles across release cycles: `main` for stable releases, `develop` for integrating the next release, `feature/*` for new features, and `hotfix/*` for urgent fixes.

For lab projects and fast experimental cycles, **GitHub Flow** is much lighter and more practical. Keep a working `main` branch, cut a `feature-branch` for each new experiment or feature, and merge back into `main` through a Pull Request (PR) with code review. Following even simple GitHub Flow narrows conflict scope and keeps the intent of each change distinct (see §16.4.1.3 for the PR workflow).

#### 16.4.1.3 Collaboration

When several people develop a codebase together, changes go through a **Pull Request (PR)** rather than overwriting `main` directly. Fork the repository or create a new branch, commit your changes, open a PR for peer review, and merge once review finishes.

Following a consistent commit message convention makes it easy to scan the history later and tell what kind of work each commit holds. The widely used **Conventional Commits** format looks like this:

```
feat: new feature
fix: bug fix
docs: documentation change
refactor: refactoring
test: add/modify tests
chore: build/config changes
```

Standardizing short prefixes such as `feat:` and `fix:` makes compiling release notes or tracking down when a specific bug fix landed noticeably faster.

> **Further reading**
> - [Conventional Commits Specification](https://www.conventionalcommits.org/) — Official specification for structured commit messages.

### 16.4.2 SSH

SSH is the standard entry point into lab GPU servers and onboard robot computers. Using public-key authentication rather than typing a password every time makes login convenient and blocks brute-force attacks. Generate a key and register it on the server with the commands below, and when needed use `-L` to forward a server's Jupyter or TensorBoard port to your local browser:

```bash
# Generate keys (once, the first time)
ssh-keygen -t ed25519

# Register the public key on the server
ssh-copy-id user@server_ip

# Connect
ssh user@server_ip

# Port forwarding (view the server's Jupyter/TensorBoard locally)
ssh -L 8888:localhost:8888 user@server_ip
```

Defining host aliases in `~/.ssh/config` eliminates repeated typing of IP addresses and usernames:

```
Host lab-server
    HostName 192.168.1.100
    User junholee
    IdentityFile ~/.ssh/id_ed25519
```

Once configured, `ssh lab-server` connects directly, and tools such as VS Code Remote-SSH automatically pick up the same host definition.

### 16.4.3 SCP & rsync

Moving model weights, logs, and datasets between laptops and GPU servers relies on `scp` and `rsync`.

Use **SCP** for quick, one-off copies of individual files or small directories:

```bash
# Local → server
scp model.pth user@server:/home/user/weights/

# Server → local
scp user@server:/home/user/results/log.txt ./

# Directory copy
scp -r dataset/ user@server:/data/
```

For datasets spanning tens of gigabytes or repeated syncs, use **rsync**:

```bash
# Local → server (transfer only changes, show progress)
rsync -avz --progress dataset/ user@server:/data/dataset/

# Server → local
rsync -avz user@server:/home/user/results/ ./results/

# Mirror deleted files as well
rsync -avz --delete source/ user@server:/data/source/
```

Whereas `scp` recopies every file from scratch, `rsync` skips files already present on the destination and sends only compressed (`-z`) diffs, saving substantial time and network bandwidth.

### 16.4.4 Tailscale

When a lab server sits behind a router or institutional firewall (NAT), you cannot SSH into it directly from home or a cafe. **Tailscale** is a WireGuard-based mesh VPN. Install it and sign in on both the server and your laptop, and the two machines connect directly over persistent private IPs without router port forwarding:

```bash
# Install (on both server and local)
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up

# Check status — list of connected devices and IPs
tailscale status

# Then SSH to the Tailscale IP
ssh user@100.x.y.z
```

You can then reach the lab GPU server at the same IP from a cafe, home, or campus, and enabling Tailscale SSH lets you manage access through Tailscale account authentication without distributing separate SSH keys.

For servers you connect to regularly, registering the Tailscale IP as an alias in `~/.ssh/config` lets you connect with a single `ssh lab-gpu` command:

```
Host lab-gpu
    HostName 100.x.y.z
    User junholee
```

> **Further reading**
> - [Tailscale official docs](https://tailscale.com/docs) — From installation to ACL configuration.
> - [The Missing Semester - Remote Machines](https://missing.csail.mit.edu/2020/command-line/#remote-machines) — Practical coverage of SSH, port forwarding, and `tmux` for remote sessions.

## 16.5 Experiment Management

When running deep-learning experiments repeatedly on a remote server, sooner or later you end up asking, "What learning rate and batch size produced yesterday's best model?" Recording settings by hand in a spreadsheet or personal notes starts missing details once you pass ten runs. You need a tool that automatically logs experiment configs, loss curves, and model checkpoints together.

### 16.5.1 Weights & Biases (wandb)

**Weights & Biases (wandb)** logs training metrics, hyperparameters, and system resource usage to a cloud dashboard in real time and makes runs easy to share with teammates via a single link. Adding just a few initialization, logging, and finish calls around your training script records the full run history on the web interface:

```python
import wandb

# Initialize
wandb.init(project="my-project", config={
    "learning_rate": 0.001,
    "epochs": 100
})

# Logging
for epoch in range(wandb.config.epochs):
    loss = train_one_epoch()
    wandb.log({"loss": loss, "epoch": epoch})

# Finish
wandb.finish()
```

It is especially handy in team projects when overlaying curves from runs launched by different people on a single plot.

> **Further reading**
> - [Weights & Biases official docs and Quickstart](https://docs.coreweave.com/products/wandb/quickstart) — Quickstart guide to wandb; log your first experiment in five minutes.
> - [Weights & Biases YouTube](https://www.youtube.com/@CoreWeaveYT) — Usage tutorials and MLOps talks. The former official W&B channel URL (youtube.com/c/weights-biases) now redirects to the CoreWeave channel.

### 16.5.2 MLflow

In secure environments or internal air-gapped networks where uploading training logs or model weights to an external cloud service is not allowed, **MLflow** serves as an open-source alternative you can host on your own server. Inside a `with mlflow.start_run():` block, it saves parameters, metrics, and PyTorch model artifacts locally or to an internal tracking server:

```python
import mlflow

mlflow.set_experiment("my-experiment")

with mlflow.start_run():
    mlflow.log_param("lr", 0.001)
    mlflow.log_metric("accuracy", 0.95)
    mlflow.pytorch.log_model(model, "model")
```

### 16.5.3 TensorBoard

If you want to inspect training curves and sample images locally without creating an external account or running a tracking server, **TensorBoard** is the simplest choice. Built into PyTorch via `torch.utils.tensorboard`, it lets you write scalars and images to a log directory with `SummaryWriter`:

```python
from torch.utils.tensorboard import SummaryWriter

writer = SummaryWriter("runs/experiment1")
writer.add_scalar("Loss/train", loss, epoch)
writer.add_image("Sample", image, epoch)
writer.close()
```

While logs are written, launch the `tensorboard` web UI from another terminal or in the background:

```bash
tensorboard --logdir runs
```

For quick single runs or local debugging, TensorBoard alone is enough; once you start running dozens of hyperparameter sweeps or sharing results frequently across a team, moving to wandb or MLflow is a natural progression.

> **Further reading**
> - [PyTorch TensorBoard Tutorial](https://docs.pytorch.org/tutorials/recipes/recipes/tensorboard_with_pytorch.html) — Official guide to logging PyTorch training runs to TensorBoard.
> - [MLflow Documentation](https://mlflow.org/docs/latest/index.html) — Official MLflow tracking and model registry reference.

## 16.6 Code Formatting

As code accumulates and collaborators join, "does it read consistently and resist breaking?" matters as much as "how does it work?" Adding an automated formatter, a linter, and minimal unit tests early on cuts maintenance overhead substantially.

### 16.6.1 Linting & Formatting

When teammates use different indentation, quote, or line-wrapping styles, code reviews waste time arguing over formatting instead of the algorithm itself. Adopting an automated formatter removes that friction, and even on solo research projects it makes revisiting your own code months later much easier. In Python, teams commonly pair `ruff` for fast linting and Black-compatible formatting with `mypy` for static type checking. C++ projects typically rely on `clang-format`.

**Python**:

```bash
# Ruff (fast linter, Black-compatible formatter)
pip install ruff
ruff check .
ruff format .

# Black (formatter)
pip install black
black .

# Type checking
pip install mypy
mypy .
```

**C++**:

```bash
# clang-format
clang-format -i src/*.cpp
```

Committing configuration files (`pyproject.toml` or `.clang-format`) at the repository root lets your editor format code automatically on save so you never have to think about style manually.

### 16.6.2 Testing

Because research code gets rewritten constantly, it is tempting to skip writing tests altogether. Yet even a few lightweight checks create a safety net when refactoring or adding features. Verifying that a model's forward pass outputs the expected tensor shape, or that a data-preprocessing function returns the right value on boundary inputs, is already enough to start. In Python, `pytest` is the standard choice, while C++ and ROS2 packages commonly use `gtest`.

**Python (pytest)**:

```python
# tests/test_module.py
def test_addition():
    assert 1 + 1 == 2

def test_function():
    result = my_function(input)
    assert result == expected
```

Keep test files under `tests/` and run all checks with one command:

```bash
pytest tests/ -v
```

**C++ (gtest)**:

```cpp
#include <gtest/gtest.h>

TEST(MyTest, BasicTest) {
    EXPECT_EQ(1 + 1, 2);
}
```

Especially in systems coupled to physical hardware like robotics software, verifying pure logic with unit tests before running in simulation or field tests cuts debugging time substantially.

> **Further reading**
> - [Real Python - Python Testing with pytest](https://realpython.com/pytest-python-testing/) — Detailed tutorial on writing and structuring tests with `pytest`.
> - [Fireship YouTube](https://www.youtube.com/@Fireship) — Fast conceptual overviews of developer tooling via the "100 Seconds" series.
> - [Jinyong Jeong's blog — robot software development culture](https://jinyongjeong.github.io/2025/02/14/developmen_culture/) — Building code review, CI/CD, and style-guide practices in a robotics team.
> - [Jinyong Jeong's blog — robot development and test code](https://jinyongjeong.github.io/2025/02/19/test_code/) — Six reasons automated tests are essential in robot software.

## Technical Timeline

```
2005 ─── Git created (Linus Torvalds)
  │
2008 ─── GitHub launched
  │
2012 ─── Conda (Anaconda) introduced
  │
2013 ─── Docker released
  │       Container images simplify reproducing user-space dependencies
  │
2015 ─── TensorBoard (released with TensorFlow)
  │
2016 ─── nvidia-docker released (1.0 GA in January 2017)
  │       Enables GPU access inside Docker containers
  │
2018 ─── Weights & Biases launched
  │       Moves experiment tracking, visualization, and team collaboration to the cloud
  │
2022 ─── GitHub Copilot released (June 2022 GA; technical preview in 2021)
  │       AI coding assistant suggesting code inside the editor
  │
2022 ─── Ruff released (August 2022; Black released in 2018)
          Python linter written in Rust
```

Once the execution environment and collaboration pipeline are in place, the next requirement is datasets and benchmarks that govern algorithm performance and enable fair comparison across studies (see Ch.17).
