# Ch.13 — 3D Vision


The vision foundation models and vision-language-action policies in Ch.11 and Ch.12 extract semantics and actions mainly from 2D images and language. In physical environments, however, a robot needs the 3D shape and metric distance of its surroundings to grasp an object accurately during manipulation or avoid obstacles during SLAM and navigation. A single 2D photograph cannot directly measure the exact distance to an object or the geometry behind it. **3D vision** processes point clouds, detects objects in 3D, and reconstructs entire spaces from multi-view observations to build geometric and semantic 3D representations that robots can act on.

## 13.1 Point Cloud Basics

A 2D camera image is regular data whose pixels sit neatly on a row-and-column grid. By contrast, a **point cloud** output by a LiDAR or depth camera is a set of points scattered irregularly through 3D space. Unlike an image, where adjacent pixels can be found directly by indexing `(u+1, v)`, a point cloud carries no geometric meaning in the storage order of its points. Handling the data therefore requires a different approach.

Each point holds at least its 3D spatial coordinates `(x, y, z)`, along with optional attributes such as color (RGB), laser reflectance (intensity), or a surface normal vector depending on the sensor.

### 13.1.1 Data Structures and Formats

In memory, a point cloud is typically represented as a 2D array in which each row packs the attributes of a single point:

```
Point: [x, y, z, r, g, b, intensity, ...]
Point Cloud: N × D matrix (N points, D-dimensional attributes)
```

From a linear-algebra perspective, a point cloud is an `N × D` matrix, where `N` is the number of points (from tens of thousands to millions) and `D` is the attribute dimension per point. When rotating and translating an entire point cloud between robot coordinate frames, each attribute transforms differently according to its physical meaning. The position coordinates `(x, y, z)` are converted to homogeneous coordinates by appending `1` and multiplied by a `4 × 4` rigid transformation matrix to apply rotation and translation together. Intrinsic attributes such as color or reflectance remain unchanged across coordinate frames. Surface normal vectors, which represent direction only, are multiplied by the rotation matrix alone without translation.

When saving to disk, several standard formats are used depending on the tool ecosystem and purpose:

| Format | Characteristics |
|---|---|
| PCD | PCL standard, ASCII/Binary |
| PLY | General-purpose, also supports meshes |
| LAS/LAZ | Geospatial standard, LAZ is compressed |
| XYZ | Simple text, coordinates only |
| BIN | Used by KITTI and others, binary |

> **Further reading**
> - [Open3D Documentation](https://www.open3d.org/docs/release/) — point cloud library for Python and C++.
> - [PCL (Point Cloud Library) Tutorials](https://pcl.readthedocs.io/projects/tutorials/en/latest/) — long-standing C++ point cloud library.

### 13.1.2 Libraries

Rather than implementing point cloud processing from scratch, it is far more efficient to use proven open-source libraries. In robotics, PCL and Open3D are the two most widely used options.

**PCL (Point Cloud Library)** is the most comprehensive C++-based 3D processing library, deeply integrated with the ROS ecosystem and offering a broad range of classical geometry algorithms for filtering, plane segmentation, and registration.

```cpp
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
pcl::io::loadPCDFile<pcl::PointXYZ>("cloud.pcd", *cloud);
```

**Open3D** provides both Python and C++ APIs, offers straightforward 3D visualization, and interoperates directly with deep-learning ecosystems such as NumPy and PyTorch.

```python
import numpy as np
import open3d as o3d

# Load point cloud
pcd = o3d.io.read_point_cloud("cloud.pcd")

# Visualize
o3d.visualization.draw_geometries([pcd])

# Convert to NumPy
points = np.asarray(pcd.points)  # (N, 3)
```

Thanks to its Python bindings, Open3D is much easier for rapid prototyping of algorithms. On the other hand, C++ ROS pipelines with strict real-time constraints frequently rely on PCL, so starting with Open3D and expanding to PCL when needed is a natural progression.

> **Further reading**
> - [Open3D Getting Started](https://www.open3d.org/docs/release/getting_started.html) — introduction to handling point clouds in Python.
> - [PCL Tutorials — Basic Usage](https://pcl.readthedocs.io/projects/tutorials/en/latest/#basic-usage) — C++-based point cloud processing.
> - [Open3D YouTube Channel](https://www.youtube.com/channel/UCRJBlASPfPBtPXJSPffJV-w) — visualization and processing tutorials.

## 13.2 Point Cloud Processing

Raw point clouds straight from a sensor are rarely fed directly into perception or mapping. They become usable 3D data only after three steps: **filtering** out noise and excess points, **normal estimation** to compute local surface orientation, and **registration** to align scans from different viewpoints into a single coordinate frame.

### 13.2.1 Filtering

Raw point clouds contain stray points floating in midair caused by sensor measurement noise, and their spatial density is uneven: dense near the sensor and sparse farther away. Leaving them unfiltered slows down subsequent registration and segmentation and degrades accuracy, so filtering comes first in the pipeline.

The most common technique for evening out point density is **Voxel Grid Downsampling**. It partitions 3D space into a regular grid of cubic voxels and merges all points inside each cell into their centroid, reducing point count while preserving overall geometry and uniform spacing.

```python
# Open3D
voxel_pcd = pcd.voxel_down_sample(voxel_size=0.05)  # 5cm grid
```

To remove noise-induced outliers, **Statistical Outlier Removal** computes each point's mean distance to its nearest neighbors and discards isolated points that fall far outside the global mean and standard deviation.

```python
# Outlier removal
cl, ind = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
filtered_pcd = pcd.select_by_index(ind)
```

Similarly, **Radius Outlier Removal** filters out isolated points that have fewer than a specified number of neighbors within a sphere of given radius.

> **Further reading**
> - [Open3D — Point Cloud Filtering Tutorial](https://www.open3d.org/docs/release/tutorial/geometry/pointcloud.html) — examples of voxel downsampling and outlier removal.
> - [PCL — Filtering Tutorial](https://pcl.readthedocs.io/projects/tutorials/en/latest/passthrough.html) — PCL-based filtering.

### 13.2.2 Normal Estimation

Once a point cloud is filtered, estimating the local surface orientation, or **normal vector**, at each point enables richer geometric reasoning. Surface normals are essential inputs for 3D surface reconstruction and graphics shading. Unlike plain point-to-point ICP, which uses point coordinates alone, point-to-plane ICP registration also relies on normals to exploit planar structure. Comparing whether neighboring normals align or turn sharply further reveals whether a point lies on a smooth plane or along an edge or boundary.

```python
# Normal estimation
pcd.estimate_normals(
    search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30)
)
```

Under the hood, Open3D gathers up to 30 neighboring points within a 0.1 m radius around each query point, as in the code above, and forms their position covariance matrix. When points lie locally on a small plane, variance is large along the plane and smallest perpendicular to the surface. The eigenvector corresponding to the smallest eigenvalue is therefore adopted directly as the surface normal. This follows the same principle used in Principal Component Analysis (PCA) to find the axis of minimum variance.

### 13.2.3 Registration

Consecutive frames scanned while a robot moves, or partial point clouds captured from multiple viewpoints, initially sit in separate coordinate frames. Combining them into one consistent 3D model requires **registration**, which finds the relative rotation and translation that align two point clouds cleanly.

The classic workhorse is **ICP (Iterative Closest Point)**. When two point clouds already lie reasonably close together, ICP repeats a cycle of pairing nearest points and applying the transform that reduces their distances until convergence:

1. Find the closest point pairs between source and target clouds.
2. Solve for the transformation (least squares).
3. Apply the transformation.
4. Repeat until alignment converges.

```python
# Point-to-Point ICP
reg = o3d.pipelines.registration.registration_icp(
    source, target, max_correspondence_distance=0.05,
    estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint()
)
transformation = reg.transformation
```

Once correspondences are fixed at each iteration, ICP finds the rotation matrix `R` and translation vector `t` that minimize the sum of squared Euclidean distances between paired points. Point-to-point ICP solves this directly in closed form without iterative search by using Singular Value Decomposition (SVD).

In practice, you choose among several registration variants depending on scene geometry and accuracy requirements:

- **Point-to-Plane ICP**: minimizes perpendicular distance from each point to the tangent plane of the opposing surface rather than point-to-point distance, yielding much faster convergence in indoor or road scenes rich in planar surfaces.
- **GICP (Generalized ICP)**: models each point together with the covariance distribution of its local neighbors, improving robustness to noise.
- **NDT (Normal Distributions Transform)**: partitions 3D space into grid cells and approximates the point distribution in each cell as a normal distribution. It then finds the transform that best aligns source points with those probability distributions.
- **Feature-based Registration**: if two point clouds start too far apart, ICP falls into a wrong local minimum. In that case, local geometric descriptors such as FPFH or SHOT are extracted and matched first, RANSAC computes a coarse initial alignment (global registration), and ICP refines the result at the end.

> **Further reading**
> - [Open3D — ICP Registration Tutorial](https://www.open3d.org/docs/release/tutorial/pipelines/icp_registration.html) — hands-on ICP code.
> - [Open3D — Global Registration (RANSAC + Feature)](https://www.open3d.org/docs/release/tutorial/pipelines/global_registration.html) — feature-based registration.
> - [Cyrill Stachniss — ICP & Point Cloud Registration](https://www.youtube.com/watch?v=dhzLQfDBx2Q) — intuitive explanation of the ICP algorithm.

> **Exercise**: [Step-by-step 2D ICP visualization](https://alexjunholee.github.io/robotics-practice/app.html#icp_steps) | [3D ICP](https://alexjunholee.github.io/robotics-practice/app.html#icp_3d)
> Inspect ICP registering two point clouds iteration by iteration, and compare convergence in 2D and 3D environments.

## 13.3 3D Object Detection

From a filtered and registered point cloud, a robot or autonomous vehicle must determine the exact position, size, and orientation of surrounding objects as **3D bounding boxes**. Unlike 2D box detection, 3D detection must also predict depth, height, and orientation angles (such as yaw), so how to feed and process an irregular set of points in a neural network is the central design challenge. Existing approaches fall into three main branches: processing raw points directly, discretizing space onto a grid, or fusing point clouds with camera imagery.

### 13.3.1 Point-based Methods

Standard convolutional neural networks (CNNs) require pixels on a regular grid so filters can slide across them. Early 3D deep learning work therefore converted point clouds into 3D voxel grids or 2D depth images before feeding them into a network. **PointNet (2017)** broke with that convention by introducing an architecture that takes raw point sets directly as input.

The core mathematical requirement PointNet had to satisfy is **permutation invariance**: the network output must stay identical regardless of how the points are ordered in the input file. PointNet applies the same MLP `h` independently to each point to extract features and then aggregates all point features via **max pooling**, a symmetric operation unaffected by input order. Written as `f({x1, ..., xn}) = g(MAX(h(x1), ..., h(xn)))`, the resulting vector serves as a global feature summarizing the entire point set.

Because pooling all points at once loses fine local geometry, **PointNet++ (2017)** stacks hierarchical **Set Abstraction** blocks to learn local patterns step by step. This mirrors how a CNN expands its receptive field from small regions to larger ones.

```python
# PointNet++ conceptual structure
# 1. Sampling: pick centers via FPS
# 2. Grouping: gather neighbors via ball query
# 3. PointNet: extract features in each group
```

First, Farthest Point Sampling (FPS) selects center points that cover the space evenly. A ball query then gathers neighbors within a radius around each center, and a mini-PointNet extracts local features in each local region.

### 13.3.2 Voxel-based Methods

Running FPS and neighbor search on hundreds of thousands of points in outdoor LiDAR scans is computationally heavy. For autonomous-driving 3D object detection, **voxel-based** methods therefore divide space into a regular 3D grid to regain the speed of convolutions:

- **VoxelNet (2018)**: partitions the point cloud into a 3D voxel grid, summarizes the points inside each voxel via Voxel Feature Encoding (VFE), and detects objects through a 3D CNN.
- **SECOND (Sparsely Embedded Convolutional Detection)**: most 3D voxels in an outdoor point cloud are empty. SECOND exploits that sparsity with **Sparse Convolution**, which computes only on occupied voxels. It runs far faster than VoxelNet and became a baseline for subsequent 3D detectors.
- **PointPillars (2019)**: removes costly 3D convolutions altogether to maximize real-time speed. Instead of slicing height, it partitions 3D space into vertical columns ("pillars"), compresses the points inside each pillar into a single feature vector, and arranges those vectors into a top-down 2D image. A lightweight 2D CNN then processes that image quickly.

### 13.3.3 Multi-modal Methods

Autonomous vehicles and robots commonly carry both LiDAR and cameras. Cameras capture distant traffic light colors, lane markings, and fine object textures clearly, yet lack direct metric depth. LiDAR, by contrast, measures accurate 3D coordinates regardless of lighting, yet becomes sparse at long range and cannot distinguish texture. Multi-modal detectors bring features from both sensors into a unified representation space so they complement each other:

- **BEVFusion**: projects both camera image features and LiDAR point cloud features onto a unified **Bird's Eye View (BEV)** plane. Because both sensor streams meet in the same planar coordinate frame, fusion is natural and feeds directly into downstream planning modules.
- **TransFusion**: builds on a Transformer architecture, generating initial object queries from LiDAR features first. It then fuses them with image features via cross-attention to refine object locations.

> **Further reading**
> - [Qi et al., "PointNet: Deep Learning on Point Sets" (2017)](https://arxiv.org/abs/1612.00593) — the starting point of 3D deep learning.
> - [Lang et al., "PointPillars" (2019)](https://arxiv.org/abs/1812.05784) — real-time 3D detection.
> - [Liu et al., "BEVFusion" (ICRA 2023)](https://arxiv.org/abs/2205.13542) — fuses camera and LiDAR features in BEV.
> - [MMDetection3D GitHub](https://github.com/open-mmlab/mmdetection3d) — unified 3D object detection framework.

> **Exercise**: [BEV Projection Visualization](https://alexjunholee.github.io/robotics-practice/app.html#bev_projection)
> Interactively inspect the process of converting a camera image into BEV, and grasp the principle of BEV-based 3D detection.

## 13.4 3D Reconstruction

Beyond detecting individual objects with bounding boxes, reconstructing the continuous 3D geometry of an entire room or building lets a robot use the model directly for collision-free path planning and environmental mapping. Classical pipelines recover 3D structure from multi-view 2D photographs or continuous RGB-D depth streams.

### 13.4.1 Structure from Motion (SfM)

**Structure from Motion (SfM)** simultaneously infers the **camera poses (position and orientation)** and the **3D structure** of a scene from a set of 2D photographs taken from different viewpoints. It is used both to build 3D models from smartphone photos walked around a building and as the standard first step to obtain accurate calibrated camera poses for NeRF and 3D Gaussian Splatting (§13.5).

SfM typically proceeds in four stages:

1. Extract local keypoints such as SIFT in each image and match correspondences across photos.
2. Select a geometrically well-conditioned initial two-view pair and triangulate the first 3D points.
3. Incrementally register the remaining cameras and expand the 3D point cloud.
4. Refine the entire structure with **Bundle Adjustment (BA)** to correct accumulated drift.

This final **bundle adjustment** step determines overall precision. It treats all camera poses and all 3D point coordinates as joint variables and minimizes the **reprojection error**, the discrepancy between each 3D point projected back onto a camera image and its originally observed pixel coordinates. This nonlinear least-squares problem is typically solved with the Levenberg-Marquardt algorithm, and as the number of images and points grows, the optimization can span tens of thousands to hundreds of thousands of variables.

In practice, **COLMAP** provides a widely used public reference implementation with both GUI and CLI interfaces, alongside **OpenMVG** designed as a modular library. Below is a basic COLMAP CLI sequence that runs feature extraction, matching, and sparse 3D reconstruction from an image directory:

```bash
# Using COLMAP
colmap feature_extractor --database_path db.db --image_path ./images
colmap exhaustive_matcher --database_path db.db
mkdir -p sparse
colmap mapper --database_path db.db --image_path ./images --output_path ./sparse
```

> **Further reading**
> - [COLMAP Documentation](https://colmap.github.io/) — widely used public SfM/MVS reference implementation.
> - [Daniel Cremers — Multiple View Geometry (TUM)](https://www.youtube.com/playlist?list=PLTBdjV_4f-EJn6udZ34tht9EVIW7lbeo4) — core lectures on multiple view geometry.
> - [Schönberger & Frahm, "Structure-from-Motion Revisited" (2016)](https://openaccess.thecvf.com/content_cvpr_2016/papers/Schonberger_Structure-From-Motion_Revisited_CVPR_2016_paper.pdf) — the COLMAP paper.

### 13.4.2 Multi-View Stereo (MVS)

SfM outputs camera poses alongside a sparse point cloud of keypoints. **Multi-View Stereo (MVS)** fills in that skeletal outline with a dense, gap-free surface point cloud. Because SfM has already fixed the camera poses for each photograph, MVS uses epipolar geometry constraints to find dense pixel-wise correspondences and produce a dense 3D point cloud. This `SfM → MVS → Mesh generation` sequence forms the standard image-based 3D reconstruction pipeline, implemented in tools such as COLMAP's dense reconstruction mode and **OpenMVS**.

More recently, learning-based approaches bypass this multi-stage geometric pipeline altogether. Models such as **DUSt3R** and **MASt3R** regress dense 3D structure and precise correspondences directly from image pairs without known camera intrinsics or extrinsics.

> **Further reading**
> - [Wang et al., "DUSt3R: Geometric 3D Vision Made Easy" (CVPR 2024, arXiv:2312.14132)](https://arxiv.org/abs/2312.14132) — reconstructs dense 3D from image pairs without camera intrinsics or extrinsics.
> - [Leroy et al., "Grounding Image Matching in 3D with MASt3R" (ECCV 2024, arXiv:2406.09756)](https://arxiv.org/abs/2406.09756) — adds local feature matching to DUSt3R to produce both 3D reconstruction and precise correspondences.

### 13.4.3 Volumetric Reconstruction

When depth sensors such as RGB-D cameras or LiDAR already provide per-frame depth, image matching is unnecessary. **Volumetric reconstruction** partitions space into a 3D voxel grid and accumulates depth directly, offering a faster and cleaner pipeline. At its core is the **Truncated Signed Distance Function (TSDF)**.

A TSDF stores at each voxel the **signed distance** to the nearest object surface: positive outside the surface (free space facing the camera) and negative inside the object. Values beyond a fixed distance from the surface are truncated to save computation and memory. As a robot moves, accumulating weighted averages of depth frames from multiple viewpoints into the same voxel grid cancels out sensor noise. Extracting the zero-crossing surface where the sign flips from positive to negative with the **Marching Cubes** algorithm produces a smooth triangle mesh.

```python
# Open3D TSDF Integration
volume = o3d.pipelines.integration.ScalableTSDFVolume(
    voxel_length=0.01,
    sdf_trunc=0.04,
    color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8
)

for i, (color, depth, pose) in enumerate(frames):
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        color, depth, depth_trunc=4.0, convert_rgb_to_intensity=False)
    volume.integrate(rgbd, intrinsic, np.linalg.inv(pose))

mesh = volume.extract_triangle_mesh()
```

> **Further reading**
> - [Open3D — TSDF Integration Tutorial](https://www.open3d.org/docs/release/tutorial/pipelines/rgbd_integration.html) — hands-on TSDF code.
> - [Curless & Levoy, "A Volumetric Method for Building Complex Models from Range Images" (1996)](https://graphics.stanford.edu/papers/volrange/volrange.pdf) — the original TSDF paper (a classic, but still worth reading).

## 13.5 Neural Rendering

Point clouds and triangle meshes capture geometry cleanly, yet struggle to render subtle reflections on metal, transparent glass, or thin structures such as leaves and wires photorealistically. **Neural rendering** replaces fixed triangle vertices with neural networks or learnable 3D primitives and learns how light and color interact with camera viewpoint to reproduce those effects. Beyond synthesizing novel views, it is also paired with SLAM so a moving robot can build photorealistic maps in real time.

### 13.5.1 NeRF (Neural Radiance Fields)

**NeRF** models an entire 3D scene as a single continuous neural network function:

```
F: (x, y, z, θ, φ) → (r, g, b, σ)
- Position (x, y, z) and viewing direction (θ, φ)
- Outputs color (r, g, b) and density (σ)
```

Feeding 3D coordinates `(x, y, z)` and viewing direction `(θ, φ)` into a multilayer perceptron (MLP) outputs view-dependent color `(r, g, b)` and volume density `σ`, indicating how much light is occluded at that point. To render a pixel, NeRF casts a camera ray through the scene and integrates color and density along the ray via volume rendering. Once trained, it synthesizes realistic images from unseen camera positions and angles (**novel view synthesis**).

Although NeRF reproduces complex optical effects such as reflection and translucency, early models suffered from clear bottlenecks. Because every pixel required sampling many points along a ray and evaluating an MLP at each sample, training and rendering were slow, and dynamic scenes were hard to model. Follow-up variants addressed these limits:

- **Instant-NGP**: cut training time to a few minutes with multiresolution hash encoding.
- **Mip-NeRF**: eliminated aliasing and blur with conical ray tracing.
- **Block-NeRF**: partitioned large spaces such as city blocks for training.

> **Further reading**
> - [Mildenhall et al., "NeRF: Representing Scenes as Neural Radiance Fields" (ECCV 2020)](https://arxiv.org/abs/2003.08934) — the original NeRF paper.
> - [NeRFStudio Documentation](https://docs.nerf.studio/) — unified framework for NeRF experiments.
> - [Yannic Kilcher — NeRF Explained](https://www.youtube.com/watch?v=CRlN-cYFxTk) — intuitive explanation of NeRF's representation.
> - [Jon Barron — Understanding and Extending Neural Radiance Fields](https://www.youtube.com/watch?v=HfJpQCBTqZs) — MIT Vision & Graphics Seminar talk by a NeRF co-author.

### 13.5.2 3D Gaussian Splatting (3DGS)

Early NeRF models achieved high image quality at the cost of slow rendering, taking several seconds or more per frame. **3D Gaussian Splatting (3DGS)** removes that bottleneck, reaching real-time rendering at 30+ FPS at 1080p resolution in the original paper. That speed opened the door to online 3D mapping and SLAM.

Rather than hiding a scene inside implicit neural weights, 3DGS adopts an explicit representation that places millions of **semi-transparent 3D ellipsoids (3D Gaussians)** directly in space. Each Gaussian stores four attributes:

- **Position (mean)**: center coordinates in 3D space.
- **Covariance**: shape, scale, and orientation of the ellipsoid.
- **Color (Spherical Harmonics)**: spherical harmonic coefficients capturing view-dependent color.
- **Opacity**: degree to which the Gaussian transmits or blocks light.

Eigenvalue decomposition of the `3 × 3` covariance matrix reveals its geometry directly: the three eigenvectors define the ellipsoid's orthogonal principal axes, and the radius along each axis is proportional to the square root of the corresponding eigenvalue. During training, 3DGS continuously tunes each Gaussian's position, size, color, and opacity to fit the scene. In parallel, it adapts the total Gaussian count by splitting or cloning Gaussians where fine detail is needed and pruning unnecessary ones.

Instead of sampling points along rays as in NeRF, rendering projects the 3D Gaussians onto the camera image plane and composites them via **rasterization (splatting)**, which yields that real-time speed. Training is fast as well: on the original paper's Mip-NeRF360 benchmark, 7K iterations finish in roughly 6 minutes and full-quality 30K iterations take about 42 minutes. Because the primitives sit explicitly in 3D space, editing operations such as deleting or moving specific objects are also straightforward.

```python
# 3DGS basic idea (pseudo-code)
# Each Gaussian: position, covariance, color, opacity
# Rendering: project to camera view to generate the image
```

In robotics, this fast representation has been coupled with SLAM into **3DGS + SLAM** systems. Note, however, that the 30+ FPS figure applies only when *drawing* an already-trained static 3DGS map. Running the full SLAM loop while tracking camera pose every frame and mapping new Gaussians yields much lower throughput. For example, the MonoGS paper reports roughly 3 fps for the full system.

Representative 3DGS-based SLAM systems include:

- **SplaTAM (CVPR 2024)**: dense RGB-D SLAM built on 3DGS that alternates between tracking (camera pose estimation) and mapping (adding and updating Gaussians). The paper reports up to 2× improvement over prior methods in pose estimation accuracy, map reconstruction, and novel view synthesis quality.
- **MonoGS (CVPR 2024)**: runs 3DGS-based SLAM from a monocular RGB camera alone without a depth sensor, while also supporting RGB-D input when needed.
- **Gaussian-SLAM (arXiv 2023 preprint)**: partitions RGB-D input into multiple sub-maps to reduce memory usage and drift across larger spaces.

Such photorealistic 3D maps extend beyond robot navigation to digital twins and AR/VR content creation.

> **Further reading**
> - [Kerbl et al., "3D Gaussian Splatting for Real-Time Radiance Field Rendering" (SIGGRAPH 2023)](https://arxiv.org/abs/2308.04079) — the original 3DGS paper.
> - [Huang et al., "2D Gaussian Splatting for Geometrically Accurate Radiance Fields" (SIGGRAPH 2024, arXiv:2403.17888)](https://arxiv.org/abs/2403.17888) — improves surface reconstruction quality with 2D Gaussians.
> - [Keetha et al., "SplaTAM: Splat, Track & Map 3D Gaussians for Dense RGB-D SLAM" (CVPR 2024)](https://arxiv.org/abs/2312.02126) — representative 3DGS + SLAM system.
> - [Matsuki et al., "Gaussian Splatting SLAM" (CVPR 2024)](https://arxiv.org/abs/2312.06741) — the MonoGS paper.
> - [NeRFStudio Documentation](https://docs.nerf.studio/) — unified framework for NeRF/3DGS experiments.
> - [3DGS Original Implementation (GitHub)](https://github.com/graphdeco-inria/gaussian-splatting) — official code.

> **Exercise**: [3D Gaussian Splatting Visualization](https://alexjunholee.github.io/robotics-practice/app.html#gaussian_splatting)
> Manipulate the position, covariance, and color of 3D Gaussians to interactively understand the splatting rendering process.

## 13.6 Advanced: Neural Implicit Representations

Although NeRF and 3DGS render realistic scenes, robotics imposes an additional requirement: extracting crisp **object surfaces** from NeRF's volume density field or scattered 3D Gaussians is difficult. For a robot gripper to grasp an object accurately without colliding with it, a smooth, watertight surface boundary is essential. Neural implicit representations based on a **Signed Distance Function (SDF)** model this boundary directly with a neural network.

An **SDF** is a continuous function that takes any 3D point `x` and returns the signed distance to the nearest object surface:

```
f(x) > 0  : outside the surface
f(x) < 0  : inside the surface
f(x) = 0  : on the surface (zero level set)
```

The zero level set where `f(x) = 0` defines the clean object surface. Moreover, for a valid Euclidean distance function, moving a unit step perpendicular to the surface must change the distance by exactly `1`. At every differentiable point, the gradient magnitude therefore equals `1`, a geometric property known as the **Eikonal equation**:

```
||∇f(x)|| = 1
```

When training a neural SDF, this property is enforced as a regularization penalty, the **Eikonal loss**, so that the network behaves like a valid distance function rather than an arbitrary scalar field:

```
L_eikonal = E_x[ (||∇f_θ(x)|| - 1)^2 ]
```

Learning SDFs with deep networks developed across two main generations. Early work such as **DeepSDF (2019)** used a decoder-only MLP without a separate encoder, compressing each object's shape into a compact latent vector `z` and optimizing `z` at test time with decoder weights fixed:

```
f_θ(z, x) → SDF value
```

However, DeepSDF required ground-truth 3D SDF values for training. By contrast, **NeuS (2021)** and **VolSDF (2021)** convert SDF values into NeRF-style volume density so that an SDF can be trained through volume rendering from ordinary 2D photographs alone without 3D shape ground truth.

**NeuS** applies a sigmoid-based transformation `Φ_s` to the SDF along a ray `r(t) = o + t·d` to obtain density `ρ(t)`:

```
density ρ(t) = max(-dΦ_s(f(r(t)))/dt, 0) / Φ_s(f(r(t))),   r(t) = o + t·d is a point along the ray
```

Here `s` is a learnable parameter controlling the steepness of `Φ_s`. Its reciprocal `1/s` corresponds to the standard deviation of the derivative distribution (S-density), so as `s` increases during training, density concentrates sharply near the surface `f(x) = 0`. **VolSDF** takes a similar approach by applying the cumulative distribution function (CDF) of a Laplace distribution with scale parameter `β` to the SDF. As `β` shrinks, density concentrates tightly onto the surface boundary:

```
σ(x) = (1/β) · Ψ_β(-f(x))
```

Once neural SDF training finishes from 2D images alone, 3D space is divided into a grid and sign changes of `f(x)` are located across grid vertices. The **Marching Cubes** algorithm then interpolates those crossings to extract a clean triangle mesh surface.

The table below compares the main neural 3D representations:

| Representation | Pros | Cons | Examples |
|---|---|---|---|
| NeRF (density) | High rendering quality | Surface extraction is hard | Instant-NGP |
| SDF (neural) | Clean surfaces | Hard to train | NeuS, VolSDF |
| 3DGS (explicit) | Real-time rendering | High memory usage | Gaussian Splatting |
| Occupancy | Simple via binary classification | Limited surface detail | ConvONet |

> **Further reading**
> - [Wang et al., "NeuS: Learning Neural Implicit Surfaces by Volume Rendering" (NeurIPS 2021)](https://arxiv.org/abs/2106.10689) — the original NeuS paper.
> - [Yariv et al., "Volume Rendering of Neural Implicit Surfaces" (NeurIPS 2021)](https://arxiv.org/abs/2106.12052) — the VolSDF paper.
> - [Park et al., "DeepSDF: Learning Continuous Signed Distance Functions for Shape Representation" (CVPR 2019)](https://arxiv.org/abs/1901.05103) — the original DeepSDF paper.
> - [Mescheder et al., "Occupancy Networks" (CVPR 2019)](https://arxiv.org/abs/1812.03828) — an early reference for occupancy-based approaches.

## 13.7 Advanced: Differentiable Rendering

NeRF, 3DGS, and NeuS all reconstruct 3D structure from dozens of 2D photos without 3D ground-truth geometry. This works because **the rendering process itself is differentiable**: the pipeline synthesizes an image from a hypothesized 3D scene representation, measures pixel differences against the real camera photograph, and backpropagates gradients into the 3D scene parameters. Estimating a 3D scene by synthesizing images to match observations is known as the **analysis-by-synthesis** paradigm.

The NeRF and NeuS family builds differentiable rendering around the classical **Volume Rendering Equation**. Along a ray `r(t) = o + td` cast from camera origin `o` in pixel direction `d`, the final pixel color integrates color and density from the near bound `t_n` to the far bound `t_f`:

```
C(r) = ∫_{t_n}^{t_f} T(t) · σ(t) · c(t) dt

where T(t) = exp( -∫_{t_n}^{t} σ(s) ds )
```

Each symbol has a direct physical meaning. Here `t_n` and `t_f` mark the near and far integration bounds along the ray, while `σ(t)` is the volume density (in units of inverse length) measuring how much light is stopped or reflected at position `t`. The term `c(t)` gives the RGB color at that point, and `T(t)` denotes the **accumulated transmittance**, the probability that the ray travels from `t_n` to `t` without being blocked by intervening media or surfaces. For a point to contribute to the final pixel color, space in front of it must be transparent so light reaches it (`T(t)`), matter must be present at that point (`σ(t)`), and that matter contributes its color (`c(t)`).

Because a computer cannot evaluate the continuous integral directly, **ray marching** approximates it by discretizing the ray into `N` discrete samples:

```
C(r) ≈ Σ_i T_i · α_i · c_i
where α_i = 1 - exp(-σ_i · δ_i),  T_i = Π_{j<i} (1 - α_j)
```

Here `δ_i = t_{i+1} - t_i` is the spacing between adjacent sample points, and `α_i` is the probability that light terminates within that small interval. Because the sum uses only additions, multiplications, and exponentials, it is naturally differentiable.

Meanwhile, **3DGS** replaces heavy ray marching with **rasterization**, projecting each Gaussian onto the image plane and compositing them in depth order. The pixel color compositing formula `C(p)` has the same algebraic form as volume rendering:

```
C(p) = Σ_i c_i · α_i · Π_{j<i} (1 - α_j)
```

Rather than calling a neural network at every sample along empty rays, 3DGS sorts visible Gaussians by depth and splits the image into small tiles. The GPU then runs alpha blending in parallel across each tile, achieving real-time rendering speeds.

To optimize a traditional triangle mesh directly from image error instead of neural densities or Gaussians, **differentiable rasterization** libraries are used. Representative libraries include Meta's **PyTorch3D** for differentiable mesh and point cloud rendering, NVIDIA's high-speed CUDA rasterizer **nvdiffrast**, and NVIDIA **Kaolin** for general 3D deep learning.

Across any 3D representation, an **analysis-by-synthesis pipeline** optimizes the 3D scene from 2D image comparisons alone through a five-step loop:

```
1. Set up a hypothesized 3D scene (NeRF, 3DGS, mesh, etc.)
2. Render that scene from the camera viewpoint → predicted image
3. Compare with the observed image → compute loss
4. Backpropagate the loss to update 3D scene parameters
5. Iterate
```

This loop also serves directly as the core engine of **SLAM**. When a new camera frame arrives, rendering the current map and comparing it against the camera image allows both pose and map to be optimized via gradients. Adjusting the camera pose to reduce image error performs **tracking**, while adjusting map parameters performs **mapping**.

```
[new frame] → [render current map] → [compare render vs. real]
                                      ↓
                              [update pose (tracking)]
                              [update map (mapping)]
```

Early neural implicit SLAM systems such as **iMAP** and **NICE-SLAM** pioneered this architecture. Later **3DGS-SLAM** systems (such as SplaTAM and MonoGS) advanced it further: thanks to much faster rasterization, they compute rendering loss over far more pixels while keeping per-frame processing time comparable or shorter.

> **Further reading**
> - [Tewari et al., "Advances in Neural Rendering" (EUROGRAPHICS 2022 STAR)](https://arxiv.org/abs/2111.05849) — survey of differentiable rendering.
> - [Ravi et al., "Accelerating 3D Deep Learning with PyTorch3D" (2020)](https://arxiv.org/abs/2007.08501) — the PyTorch3D paper.
> - [Laine et al., "Modular Primitives for High-Performance Differentiable Rendering" (2020)](https://arxiv.org/abs/2011.03277) — the nvdiffrast paper.

## 13.8 Advanced: 3D Scene Graph

Point clouds, voxels, meshes, NeRF, SDFs, and 3DGS all reconstruct the geometric shape and appearance of physical space in 3D. However, if a robot is instructed to `"bring me the red cup in the kitchen"`, a plain point cloud or mesh map cannot interpret the command. The robot must structurally determine which region is the "kitchen," which object is the "red cup," and whether that cup sits "on" a table inside the kitchen, capturing **hierarchical semantics and relations**. A **3D scene graph** is a high-level 3D map representation that organizes objects and places in space as **nodes** and links them with spatial and semantic **edges**:

- **Nodes**: spatial entities of different scales arranged in a hierarchy (`building → floor → room → object`), each carrying a 3D center coordinate, bounding box, and semantic label.
- **Edges**: relations connecting nodes, such as `"on"`, `"in"`, `"near"`, or `"support"`.

Representing the interior of a real building as a 3D scene graph forms a tree-and-graph hierarchy like the following:

```
[Building]
  └── [Floor 1]
        ├── [Kitchen]
        │     ├── [Table]  ──(on)──  [Red Cup]
        │     ├── [Sink]
        │     └── [Chair]
        └── [Living Room]
              ├── [Sofa]
              └── [TV]
```

A representative system that incrementally builds such a 3D scene graph in real time while a robot navigates is **Hydra**, developed at MIT. Hydra lifts sensor inputs into a hierarchical graph through a four-stage pipeline:

1. Combine TSDF reconstruction and semantic segmentation to build a metric-semantic mesh.
2. Extract individual object nodes from the mesh and establish adjacency relations.
3. Analyze the connectivity of traversable free space (free-space clustering) to partition space into rooms.
4. Link object, place, room, and building nodes into a hierarchical structure.

Whereas Hydra builds its graph from a fixed, pre-trained class list, **ConceptGraphs** combines a vision foundation model from Ch.11 (CLIP) with an LLM to build an **open-vocabulary 3D scene graph**. As a result, objects absent from a fixed training class list can still be located through free-form natural-language queries such as `"red cup"`.

```
1. Segment object candidates from RGB-D frames via class-agnostic segmentation
2. Extract object embeddings with CLIP features
3. Merge identical objects in 3D space (multi-view association)
4. Infer inter-object relations with an LLM
5. Build the scene graph
```

3D vision representations have evolved from raw coordinate sets to relational graphs. Comparing the level of reasoning each supports makes clear why 3D scene graphs are needed:

| Representation | Can execute "bring me the red cup in the kitchen"? | Reason |
|---|---|---|
| Point Cloud | No | No semantic information |
| Semantic Map | Partial | Can find "cup" but struggles with the relation "in the kitchen" |
| 3D Scene Graph | Yes | Expresses objects, relations, and hierarchy together |

Task-planning and natural-language navigation systems widely adopt 3D scene graphs as an intermediate representation linking coarse 3D geometric maps with high-level LLM reasoning.

Point clouds, TSDFs, 3DGS, SDFs, and 3D scene graphs all reconstruct 3D geometry and semantics from static scenes or collected data. As a robot moves through an unfamiliar environment, however, it must track its current position and orientation continuously to prevent drift while building this 3D map in real time. **SLAM and odometry**, which solve localization and mapping simultaneously during motion, are covered in Ch.14.

> **Further reading**
> - [Hughes et al., "Hydra: A Real-time Spatial Perception System for 3D Scene Graph Construction and Optimization" (RSS 2022)](https://arxiv.org/abs/2201.13360) — the original Hydra paper.
> - [Gu et al., "ConceptGraphs: Open-Vocabulary 3D Scene Graphs for Perception and Planning" (2023)](https://arxiv.org/abs/2309.16650) — the ConceptGraphs paper.
> - [Rosinol et al., "3D Dynamic Scene Graphs: Actionable Spatial Perception with Places, Objects, and Humans" (RSS 2020)](https://arxiv.org/abs/2002.06289) — introduces the Dynamic Scene Graph concept.
> - [Armeni et al., "3D Scene Graph: A Structure for Unified Semantics, 3D Space, and Camera" (ICCV 2019)](https://arxiv.org/abs/1910.02527) — early work on 3D scene graphs.

> **Technical Timeline: 3D Vision**
> - ~2010: ICP registration (1992), TSDF-based volumetric reconstruction (1996).
> - 2010~: Release of Microsoft Kinect (2010). PCL released (Rusu & Cousins, ICRA 2011). KinectFusion (2011) demonstrated real-time RGB-D 3D reconstruction using TSDF and ICP.
> - 2017~: PointNet and PointNet++ fed raw points directly into neural networks. LiDAR 3D object detection followed with VoxelNet (2018) and PointPillars (2019).
> - 2020~: NeRF introduced photorealistic novel view synthesis from multiple photographs, followed by Mip-NeRF (2021) and Instant-NGP (2022).
> - 2023~: 3D Gaussian Splatting demonstrated real-time rendering with explicit Gaussian primitives. BEVFusion (ICRA 2023) fused camera and LiDAR features in BEV.
> - 2024~: SLAM systems using 3DGS maps appeared: SplaTAM and MonoGS at CVPR 2024, and Gaussian-SLAM as an arXiv 2023 preprint.
> - Tools: NeRFStudio lets practitioners compare NeRF and 3DGS representations and rendering speeds side by side on the same data.
