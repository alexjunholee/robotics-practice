# Ch.20 — Further Reading

Once you are comfortable with the basic tools and environment, the next step is to build deeper background knowledge and follow current research. The textbooks, online courses, YouTube channels, landmark papers, and GitHub repositories below cover a lot of ground. Rather than reading straight through, check the staged learning path in Section 20.7 first and pick the resources that match your current level.

## 20.1 Textbooks

Rather than reading a textbook straight through from page one, treat it as a reference to pull off the shelf whenever you get stuck during research or implementation.

### Computer Vision

**Multiple View Geometry in Computer Vision** (Hartley & Zisserman)
The standard mathematical reference on multi-view geometry, covering camera models, epipolar geometry, and 3D reconstruction in depth. Because it is long and mathematically dense, you can pick just the chapters you need rather than reading it straight through.
- Link: [Cambridge University Press](https://www.cambridge.org/core/books/multiple-view-geometry-in-computer-vision/0B6F289C78B2B23F596CAA76D3D43F7A)
- Selected chapter PDFs on the authors' page: https://www.robots.ox.ac.uk/~vgg/hzbook/

**Computer Vision: Algorithms and Applications** (Szeliski)
A broad computer vision textbook; the 2022 second edition adds chapters on deep-learning-based vision.
- Free PDF: https://szeliski.org/Book/

### Robotics

**Probabilistic Robotics** (Thrun, Burgard, Fox)
The classic standard textbook on probabilistic robotics. It walks step by step through the probabilistic formulation of Kalman filters, particle filters, and SLAM. If you plan to work seriously on SLAM, it is essential reading. No official free PDF is provided.
- Link: [MIT Press](https://mitpress.mit.edu/9780262201629/probabilistic-robotics/)

**State Estimation for Robotics** (Tim Barfoot)
An advanced textbook that digs deeper into state estimation theory. It covers mathematically demanding topics such as Lie groups and factor graphs, with an accessible exposition that is easy to follow.
- Free PDF: https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf

### Deep Learning

**Deep Learning** (Goodfellow, Bengio, Courville)
The classic textbook on the mathematical and theoretical foundations of deep learning.
- Free online (HTML, chapter by chapter): https://www.deeplearningbook.org/

**Dive into Deep Learning** (d2l.ai)
A free, interactive textbook built around learning through runnable code, with PyTorch, TensorFlow, and JAX editions.
- Link: https://d2l.ai/

### Math supplements

**Introduction to Linear Algebra** (Gilbert Strang)
A classic text that builds geometric and intuitive fluency in linear algebra, especially effective when paired with the accompanying MIT OpenCourseWare lectures.
- Link: https://math.mit.edu/~gs/linearalgebra/ila6/indexila6.html

**Convex Optimization** (Boyd & Vandenberghe)
The standard textbook on optimization theory, providing a solid foundation for understanding the optimization formulations in SLAM and control.
- Free PDF: https://web.stanford.edu/~boyd/cvxbook/

## 20.2 Online Courses

If textbook equations feel hard to follow at first, or if you prefer learning through hands-on code first, pairing a book with a well-structured university lecture series speeds things up considerably.

### Computer Vision

**CS231n: Convolutional Neural Networks for Visual Recognition** (Stanford)
A foundational course on deep-learning-based computer vision, with both lecture videos and course notes available for free.
- Lectures: https://www.youtube.com/playlist?list=PL3FW7Lu3i5JvHM8ljYj-zLfQRF3EO8sYv
- Notes: https://cs231n.github.io/

**CS231A: Computer Vision, From 3D Reconstruction to Recognition** (Stanford)
A course focused on 3D vision, well suited for building a grasp of geometric computer vision.
- Materials: https://web.stanford.edu/class/cs231a/

### SLAM

**Cyrill Stachniss SLAM Course** (YouTube)
Recorded lectures from the University of Freiburg's Robot Mapping course (Winter 2013/14), connecting everything from Bayes filters to graph-based SLAM in a single thread.
- YouTube: https://www.youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_

**Multiple View Geometry** (TUM, Prof. Daniel Cremers)
A YouTube lecture series covering multi-view geometry in depth without sacrificing mathematical rigor.
- YouTube: https://www.youtube.com/playlist?list=PLTBdjV_4f-EJn6udZ34tht9EVIW7lbeo4

**SLAM introduction (Korean)**
- Study materials maintained by the SLAM KR community, a Korean group of SLAM researchers.

### ROS

**ROS2 official tutorials**
The link below opens the Humble documentation. If you use another distribution such as Jazzy or Lyrical, select it from the version dropdown at the top of the page.
- Link: https://docs.ros.org/en/humble/Tutorials.html (Humble)

**The Construct** (online platform)
A dedicated online ROS learning platform for practicing directly in the browser, with some introductory courses available for free.
- Link: https://www.theconstruct.ai/

### Deep learning fundamentals

**CS229: Machine Learning** (Stanford, Andrew Ng)
An introductory course for building a solid grounding in machine learning fundamentals before moving on to deep learning.
- YouTube: https://www.youtube.com/playlist?list=PLoROMvodv4rMiGQp3WXShtMGgzqpfVfbU

**Neural Networks: Zero to Hero** (Andrej Karpathy)
A series on learning the principles of neural networks by implementing them from scratch without relying on libraries.
- YouTube: https://www.youtube.com/playlist?list=PLAqhIrjkxbuWI23v9cThsA9GvCAUhRvKZ

## 20.3 Recommended YouTube Channels

When a textbook or a full semester-long course feels too heavy, these YouTube channels explain individual concepts cleanly in 10–30 minute videos.

| Channel | Topic | Notes |
| --- | --- | --- |
| Cyrill Stachniss | SLAM, Robotics | Explains core SLAM and robotics concepts step by step at a course pace |
| First Principles of Computer Vision (Shree Nayar) | Computer Vision | Explains CV fundamentals clearly concept by concept, from image formation to reconstruction |
| Andrej Karpathy | Deep Learning, AI | Former Tesla AI Director; explains neural nets by building them from scratch |
| Yannic Kilcher | Paper reviews | Walks through major ML/AI papers one by one, explaining context and equations |
| Two Minute Papers | AI research trends | Quick overviews of recent research results in short videos |
| 3Blue1Brown | Math visualization | Visualizes linear algebra and calculus; helpful when math gets in the way |
| Computerphile | CS broadly | Accessible introductions to a wide range of computer science principles |
| sentdex | Python, ML | Code-centric Python tutorials on ML and robotics |
| The Coding Train | Algorithm visualization | Live-codes algorithms while showing intuitive visuals |

Direct links to each channel:
- Cyrill Stachniss: https://www.youtube.com/@CyrillStachniss
- First Principles of Computer Vision: https://www.youtube.com/@firstprinciplesofcomputerv3258
- Andrej Karpathy: https://www.youtube.com/@AndrejKarpathy
- Yannic Kilcher: https://www.youtube.com/@YannicKilcher
- Two Minute Papers: https://www.youtube.com/@TwoMinutePapers
- 3Blue1Brown: https://www.youtube.com/@3blue1brown
- Computerphile: https://www.youtube.com/@Computerphile
- sentdex: https://www.youtube.com/@sentdex
- The Coding Train: https://www.youtube.com/@TheCodingTrain

## 20.4 Reading Papers

### How to read them

Reading a paper word for word from the first line to the last wears you down quickly. For practical reading methods, see [*Research Notes* Ch.6–15 — Reading](../../research-notes/guide.html#chapter-6) *(Korean only)*. It covers how to choose papers, Keshav's three-pass method, the 5 Cs, the reviewer's perspective, and the CCC lens.

### Must-read paper list

To understand how the field developed, start with the representative papers that marked turning points in each branch rather than chasing only the newest preprints. The list below collects key milestones spanning classical SLAM, deep learning, object detection, foundation models, and recent 3D and robotics work.

**Classical CV/SLAM**:
- ORB-SLAM: Mur-Artal et al., 2015 — [arXiv:1502.00956](https://arxiv.org/abs/1502.00956)
- LOAM: Zhang & Singh, 2014 — [RSS 2014](https://publications.ri.cmu.edu/storage/publications/pub_files/2014/7/Ji_LidarMapping_RSS2014_v8.pdf)
- VINS-Mono: Qin et al., 2018 — [arXiv:1708.03852](https://arxiv.org/abs/1708.03852)

**Deep Learning fundamentals**:
- ResNet: He et al., CVPR 2016 — [arXiv:1512.03385](https://arxiv.org/abs/1512.03385)
- Transformer (Attention Is All You Need): Vaswani et al., 2017 — [arXiv:1706.03762](https://arxiv.org/abs/1706.03762)
- ViT: Dosovitskiy et al., ICLR 2021 — [arXiv:2010.11929](https://arxiv.org/abs/2010.11929)

**Object Detection**:
- Faster R-CNN: Ren et al., 2015 — [arXiv:1506.01497](https://arxiv.org/abs/1506.01497)
- YOLO (original): Redmon et al., CVPR 2016 — [arXiv:1506.02640](https://arxiv.org/abs/1506.02640)
- DETR: Carion et al., 2020 — [arXiv:2005.12872](https://arxiv.org/abs/2005.12872)

**Foundation Models**:
- CLIP: Radford et al., 2021 — [arXiv:2103.00020](https://arxiv.org/abs/2103.00020)
- SAM (Segment Anything): Kirillov et al., 2023 — [arXiv:2304.02643](https://arxiv.org/abs/2304.02643)
- DINOv2: Oquab et al., TMLR 2024 — [arXiv:2304.07193](https://arxiv.org/abs/2304.07193)

**Recent trends**:
- RT-2: Brohan et al., CoRL 2023 — [arXiv:2307.15818](https://arxiv.org/abs/2307.15818)
- 3D Gaussian Splatting: Kerbl et al., SIGGRAPH 2023 — [arXiv:2308.04079](https://arxiv.org/abs/2308.04079)
- Depth Anything: Yang et al., 2024 — [arXiv:2401.10891](https://arxiv.org/abs/2401.10891)

> For literature search, rely on [Google Scholar](https://scholar.google.com/), [Semantic Scholar](https://www.semanticscholar.org/), and [arXiv](https://arxiv.org/). Papers With Code, which previously paired benchmark leaderboards with repository links, shut down in 2025; its domain now redirects to Hugging Face.

### Paper-writing tools

When you reach the stage of writing a paper yourself, everything from typesetting equations and tables to polishing English phrasing takes time. Getting familiar with the tools below cuts down the effort of drafting and revising.

> **Further reading**
> - [Overleaf](https://www.overleaf.com/) — Collaborative online LaTeX editor
> - [Mathpix](https://mathpix.com/) — Converts screenshots of equations into LaTeX
> - [Detexify](https://detexify.kirelabs.org/classify.html) — Lets you sketch a symbol by hand to look up its LaTeX command
> - [Tables Generator](https://www.tablesgenerator.com/) — Visual editor for generating LaTeX and HTML tables
> - [QuillBot](https://quillbot.com/) — English paraphrasing tool for adjusting tone or wording
> - [Ludwig](https://ludwig.guru/) — English phrase search engine for checking how native writers use an expression in context
> - [DL Monitor (deeplearn.org)](https://deeplearn.org/) — Aggregates new deep learning papers from major venues and arXiv

## 20.5 Major Conferences

When deciding where to submit after reading the literature, first understand each venue's profile and review process. See the *Conferences by field* tables in [*Research Notes* Ch.34 — Conference Preparation](../../research-notes/guide.html#chapter-34) *(Korean only)* for profiles of major venues in computer vision, robotics, and autonomous driving. The same chapter also covers how to prepare your presentation.

## 20.6 Useful GitHub Repositories

Implementation details are often hard to grasp from a paper alone. Inspecting the code structure and configuration files of well-tested open-source repositories lets you see quickly how theory translates into a working system.

### SLAM

```
# ORB-SLAM3 — reference for Visual(-Inertial) SLAM
https://github.com/UZ-SLAMLab/ORB_SLAM3

# VINS-Fusion — supports monocular+IMU, stereo, and stereo+IMU
https://github.com/HKUST-Aerial-Robotics/VINS-Fusion

# LIO-SAM — LiDAR-Inertial SLAM (factor graph based)
https://github.com/TixiaoShan/LIO-SAM

# FAST-LIO2 — fast LiDAR-Inertial Odometry
https://github.com/hku-mars/FAST_LIO

# RTAB-Map — RGB-D SLAM, supports large-scale environments
https://github.com/introlab/rtabmap

# SplaTAM — SLAM based on 3D Gaussian Splatting
https://github.com/spla-tam/SplaTAM
```

### Deep Learning

```
# Ultralytics YOLO — detection framework supporting YOLOv8/YOLO11 and more
https://github.com/ultralytics/ultralytics

# HuggingFace Transformers — NLP/Vision model hub
https://github.com/huggingface/transformers

# OpenMMLab — comprehensive framework for Detection, Segmentation, 3D, etc.
https://github.com/open-mmlab

# PyTorch Lightning — structuring training code
https://github.com/Lightning-AI/pytorch-lightning

# timm (PyTorch Image Models) — collection of pretrained Vision models
https://github.com/huggingface/pytorch-image-models
```

### 3D Vision

```
# Open3D — point cloud and mesh processing
https://github.com/isl-org/Open3D

# 3D Gaussian Splatting — original implementation
https://github.com/graphdeco-inria/gaussian-splatting

# NeRF Studio — unified framework for NeRF/3DGS
https://github.com/nerfstudio-project/nerfstudio

# Depth Anything V2 — general-purpose depth estimation
https://github.com/DepthAnything/Depth-Anything-V2

# COLMAP — Structure from Motion pipeline
https://github.com/colmap/colmap
```

### VFM/VLA

```
# Segment Anything (SAM) — Meta's general-purpose segmentation
https://github.com/facebookresearch/segment-anything

# SAM 2 — extended to video
https://github.com/facebookresearch/sam2

# DINOv2 — Self-supervised vision features
https://github.com/facebookresearch/dinov2

# Grounded-SAM — find objects by text + segmentation
https://github.com/IDEA-Research/Grounded-Segment-Anything

# OpenVLA — open-source Vision-Language-Action model
https://github.com/openvla/openvla
```

### ROS / robot development

```
# ROS2 official repository
https://github.com/ros2

# Nav2 — ROS2 navigation stack
https://github.com/ros-navigation/navigation2

# MoveIt2 — motion planning for robot arms
https://github.com/moveit/moveit2

# micro-ROS — ROS for microcontrollers
https://github.com/micro-ROS
```

### Useful Awesome lists

```
# Awesome SLAM — comprehensive SLAM resources
https://github.com/SilenceOverflow/Awesome-SLAM

# Awesome Robotics — comprehensive robotics resources
https://github.com/kiloreux/awesome-robotics

# Awesome 3D Gaussian Splatting — 3DGS papers and code
https://github.com/MrNeRF/awesome-3D-gaussian-splatting
```

## 20.7 Recommended Learning Path

Building on the sequence outlined in Section 1.4, the learning path splits into beginner, intermediate, and advanced stages. Each stage lays out a goal, recommended resources, hands-on exercises, and a milestone for moving to the next stage.

### Beginner stage (1-3 months)

**Goal**: Learn the basic tools and mathematical language well enough to run and modify example code on your own.

Start by working steadily through the six foundational topics below.

| Topic | What to learn | Recommended resources |
| --- | --- | --- |
| Python fluency | Syntax, classes, file I/O | [Jump to Python](https://wikidocs.net/book/1) (free, Korean) |
| NumPy, OpenCV basics | Array operations, reading and processing images | [OpenCV official tutorials](https://docs.opencv.org/4.x/d6/d00/tutorial_py_root.html) |
| Linear algebra review | Matrices, eigenvalues, SVD | [3Blue1Brown: Essence of Linear Algebra](https://www.youtube.com/playlist?list=PLZHQObOWTQDPD3MizzM2xVFitgF8hE_ab) |
| Probability/statistics review | Bayes' rule, Gaussians | [StatQuest](https://www.youtube.com/@statquest) |
| ROS2 basics | Nodes, topics, services | [ROS2 official tutorials](https://docs.ros.org/en/humble/Tutorials.html) |
| Git usage | Commit, branch, pull request workflows | [Git introduction](https://nulab.com/ko/learn/software-development/git-tutorial/) (Korean) |

Practicing the exercises below alongside the fundamentals helps the concepts stick much faster:
- Practice basic OpenCV image processing (grayscale conversion, edge detection, keypoint extraction).
- Write a minimal ROS2 publisher/subscriber pair.
- Calibrate a camera yourself (see Ch.9).
- Read Ch.3 and Ch.9 to understand how coordinate transformations connect to camera models.

**Milestone**: Once you can load an image in Python, extract keypoints, and visualize feature matches between two frames, you are ready to move on from the beginner stage.

### Intermediate stage (3-6 months)

**Goal**: Understand the structure of key papers and algorithms, and build public implementations from source to reproduce them on benchmark datasets.

Once past the beginner stage, move on to the core deep learning, 3D, and SLAM topics in the table below.

| Topic | What to learn | Recommended resources |
| --- | --- | --- |
| Deep learning basics (PyTorch) | CNNs, training loops, backpropagation | [CS231n](https://www.youtube.com/playlist?list=PL3FW7Lu3i5JvHM8ljYj-zLfQRF3EO8sYv) + [PyTorch official tutorials](https://docs.pytorch.org/tutorials/) |
| Object Detection | YOLO, Faster R-CNN | [Ultralytics docs](https://docs.ultralytics.com/) + Ch.10 |
| Understanding Visual SLAM | ORB-SLAM3 pipeline analysis | [Cyrill Stachniss SLAM lectures](https://www.youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_) + Ch.14 |
| Point cloud processing | Using Open3D | [Open3D docs (Tutorial index)](https://www.open3d.org/docs/release/) + Ch.13 |
| Depth Estimation | Monocular depth estimation | Ch.10 + [Depth Anything code](https://github.com/DepthAnything/Depth-Anything-V2) |

Try the following exercises to verify theory in code:
- Explore the KITTI dataset via the [KITTI homepage](https://www.cvlibs.net/datasets/kitti/).
- Fine-tune YOLOv8 on a custom dataset.
- Build and run ORB-SLAM3, then evaluate it on the TUM RGB-D dataset.
- Compute Absolute Trajectory Error (ATE) and Relative Pose Error (RPE) yourself on a TUM RGB-D sequence.
- Read Ch.9–14 to solidify the theoretical background in perception and geometry.

**Milestone**: Once you can build ORB-SLAM3 from source, run it on a benchmark sequence, and evaluate its trajectory against ground truth, you have cleared the intermediate stage.

### Advanced stage (6 months+)

**Goal**: Identify limitations in existing work, propose new ideas, and validate them through controlled experiments.

In the advanced stage, you learn recent foundation models and 3D reconstruction methods while entering the full research cycle.

| Topic | What to learn | Recommended resources |
| --- | --- | --- |
| VFMs in depth (extending the intermediate-stage item from Section 1.4) | DINOv2, SAM, CLIP | Ch.10–11 + the original papers |
| Advanced 3D reconstruction | NeRF, 3D Gaussian Splatting | [NeRF Studio](https://github.com/nerfstudio-project/nerfstudio) + Ch.13 |
| Reading and implementing papers | Dissecting recent papers and codebases | [Hugging Face Papers](https://huggingface.co/papers/trending) + [Yannic Kilcher's channel](https://www.youtube.com/@YannicKilcher) — see [*Research Notes* Ch.6–15 — Reading](../../research-notes/guide.html#chapter-6) |
| Experimenting with new ideas | Hypothesis formulation, experimental design | Lab seminars and conference workshops — see [*Research Notes* Ch.1–5 — Starting](../../research-notes/guide.html#chapter-1) |
| Benchmark evaluation | Fair quantitative comparison | Standard subfield benchmarks (KITTI, ScanNet, Replica, etc.) — for interpreting results, see [*Research Notes* Ch.26 — Results and Discussion](../../research-notes/guide.html#chapter-26) |

Aim for the exercises below to transition into active research:
- Clone recent paper repositories from GitHub, trace the code, and inspect hyperparameters yourself.
- Test your own improvement ideas — verify how results change when you modify a specific module or loss function.
- Attempt writing a paper — see [*Research Notes* Part 2 — Writing](../../research-notes/guide.html#chapter-16).
- Revisit Ch.10–13 to see where current research trends intersect with your topic.

**Milestone**: Design an experiment that modifies or improves an existing paper's method, compare it quantitatively, and complete a draft aimed at a conference workshop submission.

### Learning order summary

The diagram below condenses the three stages into a quick-reference progression:

```
Beginner (1-3 months)            Intermediate (3-6 months)          Advanced (6 months+)
─────────────                   ─────────────                    ─────────────
Python + NumPy                  PyTorch + CNN                    VFM (DINOv2, SAM)
OpenCV basics                   YOLO fine-tuning                 3DGS / NeRF
Linear algebra/prob review      ORB-SLAM3 analysis               Paper implementation
ROS2 basics                     KITTI/TUM benchmarks             Idea experimentation
Git usage                       Point clouds (Open3D)            Paper writing
                                Depth Estimation
     ↓                                ↓                                ↓
 "can run code"                "can read and reproduce papers"   "can experiment with new ideas"
```

## 20.8 Research Skills

*Graduate level.* Once you enter full-scale research, reading and writing papers, designing experiments, giving conference talks, and participating in peer review matter as much as writing code. For paper writing and conference activities in depth, see [*Research Notes*](../../research-notes/guide.html). For long-term strategies on managing a PhD, turn to [*Grad Notes*](../../grad-notes/guide.html) *(both Korean only)*.

### 20.8.0 Researcher Mindset

Just as important as your technical stack is an attitude that lets you sustain research over the long run without burning out. When setting your direction early on, the chapters from the companion guides below offer useful starting points:

- Research direction, sustainable ways of working, and tools → [*Grad Notes* Ch.16 — Conditions Under Which Research Becomes a Life](../../grad-notes/guide.html#chapter-16), §16.5
- Navigating graduate life where you must set your own criteria, and treating it as a long game → [*Grad Notes* Ch.13 — The Weight of Autonomy](../../grad-notes/guide.html#chapter-13), §13.1
- Steady growth and the trap of comparing your pace with the person next to you → [*Grad Notes* Ch.14 — The Comparison Trap](../../grad-notes/guide.html#chapter-14), §14.3
- Writing a paper with no reason to reject → [*Research Notes* Ch.16 — Before You Write](../../research-notes/guide.html#chapter-16), §16.1

### 20.8.1 Writing a Paper

The standard paper structure follows Abstract → Introduction → Related Work → Method → Experiments → Conclusion. See [*Research Notes* Part 2 — Writing](../../research-notes/guide.html#chapter-16) for how that overall structure works. For weaving problem definition, prior limitations, approach, and contributions into an introduction, read [Ch.23 — Introduction](../../research-notes/guide.html#chapter-23).

### 20.8.2 Experimental Design and Ablation

In SLAM and computer vision, a strong core idea alone rarely convinces reviewers. It has to be backed by ablation studies that isolate each component's effect, controlled variables, and repeated trials. Competing models must be evaluated on the exact same dataset, split, and hardware; copying baseline numbers straight from another paper invalidates fair comparison whenever runtime environments and preprocessing differ.

### 20.8.3 Conference Presentations

See [*Research Notes* Ch.34 — Conference Preparation](../../research-notes/guide.html#chapter-34) for slide organization by talk length and strategies for 5-minute and 20-minute talks. For tips on the first 30 seconds when approaching other researchers at a venue, turn to [Ch.35](../../research-notes/guide.html#chapter-35).

### 20.8.4 Reviewing a Paper — Peer Review

Learning to critique other people's papers constructively also trains you to make your own papers stronger. Check [*Research Notes* Ch.10 — Reading as a Reviewer](../../research-notes/guide.html#chapter-10) for reading from a reviewer's perspective and writing feedback. For writing logical rebuttals to reviewer comments, see [Ch.32 — Revision and Rebuttal](../../research-notes/guide.html#chapter-32).

### 20.8.5 Tools

Common tools for writing papers, managing references, and creating figures are grouped by purpose below.

- LaTeX: Overleaf or a local environment (`texlive` + VS Code)
- References: Annotate original papers directly in a PDF reader, and manage bibliography entries systematically with Zotero + Better BibTeX. Always verify AI-generated summaries, related-work comparisons, and draft BibTeX entries against the original paper and DOI metadata.
- Pipeline figures: TikZ (precise vector diagrams), draw.io (quick architecture diagrams), Inkscape (SVG editing)
- Tables: `booktabs` (`\toprule`, `\midrule`, `\bottomrule`)
- Algorithms: `algorithm2e`
- Equations: Keep a separate notation table to unify symbol notation across the entire paper

For keeping mathematical notation consistent and integrating equations naturally into sentence flow, see [*Research Notes* Ch.30 — Writing Equations, Theorems, and Proofs](../../research-notes/guide.html#chapter-30).

Classic essays and talks that distill the core principles of reading and writing papers are also worth consulting:

> **Further reading**
> - [How to Write a Great Research Paper (Simon Peyton Jones, Microsoft Research)](https://www.microsoft.com/en-us/research/academic-program/write-great-research-paper/) — A classic talk on structuring clear, persuasive papers
> - [How to Read a Paper (S. Keshav)](http://ccr.sigcomm.org/online/files/p83-keshavA.pdf) — The three-pass reading method
> - [Tips for Writing Technical Papers (Jennifer Widom, Stanford)](https://cs.stanford.edu/people/widom/paper-writing.html) — Concise, practical advice for technical manuscripts
