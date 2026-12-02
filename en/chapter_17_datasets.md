# Ch.17 — Datasets & Benchmarks

A robotics algorithm's generalization performance and fair comparisons ultimately depend on the dataset. Its sensor suite, weather and lighting conditions, train/validation splits, and annotation conventions determine where a trained model works and which competing methods it can be fairly compared against. Collecting real-robot logs and labeling them by hand, however, takes substantial cost and time. Teams therefore often pretrain on simulator-generated synthetic data, then fine-tune on a small real-world dataset to bridge the sim-to-real gap. Common approaches include generating images with domain randomization in NVIDIA Isaac Sim or rendering large-scale 3D scanned scenes in Habitat.

## 17.1 Autonomous Driving / Robotics Datasets

Autonomous vehicles on outdoor roads and service robots or drones operating indoors differ markedly in their sensor suites and evaluation tasks. Choosing a public benchmark that fits a given research goal starts with checking which sensor combinations and environmental conditions each dataset captures.

### 17.1.1 KITTI / KITTI-360

Released in 2012, **KITTI** has long served as a common comparison benchmark in autonomous driving and 3D vision. It collects driving sequences with stereo cameras, a 3D LiDAR (Velodyne HDL-64E), and GPS plus an inertial measurement unit (IMU), and provides both 2D and 3D labels. The benchmark evaluates core tasks side by side: stereo depth estimation, optical flow, visual odometry (VO) / SLAM, 3D object detection, and semantic segmentation. Among these, VO, SLAM, and stereo depth estimation papers still routinely rely on KITTI as a baseline for direct comparison against prior work. Its successor, KITTI-360, expands the forward-facing view to a full 360-degree field of view for broader scene understanding research.

> **Further reading**
> - [KITTI Benchmark official site](https://www.cvlibs.net/datasets/kitti/) — Dataset downloads and task-specific leaderboards.
> - [KITTI-360 site](https://www.cvlibs.net/datasets/kitti-360/) — Expanded 360-degree successor to KITTI.
> - [Dark Programmer — Using KITTI Data (LiDAR-camera transforms)](https://darkpgmr.tistory.com/190) — Practical walkthrough of coordinate transforms and LiDAR-to-camera projection on KITTI.

### 17.1.2 nuScenes

Whereas KITTI centers on forward-facing cameras and LiDAR, **nuScenes** adopts a full 360-degree multi-sensor suite around the vehicle. Released in 2019 by Motional (formerly nuTonomy), it uses 6 cameras covering all sides, 5 Radars, and 1 LiDAR to capture 1,000 scenes (40K keyframes) across challenging conditions including night and rain. Its dense annotations span 23 object classes with object attributes and visibility, making it a standard evaluation set for 3D object detection and Bird's Eye View (BEV) perception. Models are evaluated using standard mAP alongside the dedicated nuScenes Detection Score (NDS), which aggregates velocity, orientation, and attribute errors.

> **Further reading**
> - [nuScenes devkit Documentation](https://www.nuscenes.org/nuscenes) — Official guide covering dataset layout, devkit APIs, and tutorial notebooks.
> - [nuScenes devkit GitHub](https://github.com/nutonomy/nuscenes-devkit) — Python devkit source code and usage examples.

### 17.1.3 Waymo Open Dataset

Released in 2019 by Waymo (an Alphabet subsidiary), the **Waymo Open Dataset** stands out for its large annotation scale. The dataset spans 1,150 scenes of 20 seconds each across urban, suburban, and nighttime environments, with 12M LiDAR labels and 12M camera labels. Researchers rely on it to train and evaluate large-scale 3D perception and motion prediction models, while an annual challenge compares recent methods.

> **Further reading**
> - [Waymo Open Dataset official site](https://waymo.com/open/) — Dataset downloads and annual challenge details.
> - [Waymo Open Dataset GitHub](https://github.com/waymo-research/waymo-open-dataset) — Official evaluation tools and starter code.

### 17.1.4 Datasets for RGB-D SLAM and VIO / VINS

For platforms smaller and faster than autonomous cars, such as indoor robots or drones, dedicated benchmarks are needed. **TUM RGB-D** pairs indoor RGB-D camera sequences with accurate ground-truth trajectories measured by a motion-capture system, making it a standard benchmark for evaluating Visual SLAM. By contrast, **EuRoC MAV** records stereo imagery and IMU data from a drone flying inside indoor industrial spaces. Its sequences are grouped by difficulty, serving as a reference dataset for evaluating visual-inertial odometry (VIO) and VINS.

> **Further reading**
> - [TUM RGB-D Benchmark](https://cvg.cit.tum.de/data/datasets/rgbd-dataset) — Standard RGB-D SLAM sequences and trajectory evaluation tools.
> - [EuRoC MAV Dataset](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets) — Standard VIO evaluation dataset.

## 17.2 Computer Vision Datasets

Robotics-specific datasets alone are rarely enough to train large-scale visual representations from scratch. As a result, robotics perception modules commonly start by borrowing pretrained weights and evaluation criteria from large computer vision datasets.

### 17.2.1 ImageNet

**ImageNet** is a major image classification benchmark containing 1.2M training images across 1,000 classes. After AlexNet sharply reduced the top-5 error rate at the 2012 ImageNet classification challenge (ILSVRC), ImageNet-pretrained weights became the default initialization for most vision models. In robotics as well, camera-based perception backbones commonly start from an ImageNet-pretrained model and fine-tune on domain-specific data.

### 17.2.2 COCO

When a task moves beyond whole-image classification to locate and outline individual objects in a scene, **COCO** serves as the standard benchmark. The dataset spans 330K images and 1.5M object instances across 80 object categories. Using dense annotations such as bounding boxes and segmentation masks, it evaluates object detection, instance segmentation, keypoint detection, and captioning together.

When reading papers, pay close attention to how evaluation metrics are computed. The benchmark's primary metric, **COCO mAP**, does not fix a single threshold for Intersection over Union (IoU), which measures the overlap ratio between predicted and ground-truth regions. Instead, it computes AP at 10 thresholds from 0.50 to 0.95 in 0.05 increments and averages the results. Compared with the earlier PASCAL VOC convention, which computed AP at a single IoU of 0.5, this metric evaluates bounding-box localization accuracy far more strictly.

### 17.2.3 ScanNet / NYU Depth V2

Robots operating indoors, such as home and service platforms, need to interpret 3D depth and object layout beyond 2D images. **ScanNet** provides 1,513 RGB-D scan sequences covering 707 indoor spaces along with camera poses, reconstructed 3D meshes, and 3D semantic segmentation labels. That combination makes it a primary benchmark for 3D scene understanding research. For frame-level depth prediction rather than full 3D mesh reconstruction, **NYU Depth V2** is commonly cited instead. It offers 407K RGB-D frames across 464 indoor scenes and serves as a standard reference when comparing monocular or indoor depth estimation models.

> **Further reading**
> - [COCO Dataset](https://cocodataset.org/) — Official site, dataset downloads, and evaluation scripts.
> - [ScanNet Benchmark](http://www.scan-net.org/) — 3D scene understanding dataset and leaderboard.

## 17.3 How to Use Datasets

Even after choosing and downloading a suitable benchmark, you rarely feed it straight into a training loop. Directory layouts, label formats, and coordinate-frame conventions differ from dataset to dataset.

### 17.3.1 Download and Format Understanding

Before writing data loader code, inspect the directory layout and label format in the official documentation. For 3D bounding boxes and point cloud labels in particular, reference coordinate frames differ across datasets, varying between camera and LiDAR frames as well as y-up and z-up axes. Assuming even a single axis direction incorrectly can flip an object onto its side or place it in the wrong location.

As a concrete example, the **KITTI Object Detection** split places sensor directories, calibration files, and label directories side by side:

```
kitti/
├── training/
│   ├── image_2/       # Left RGB images
│   ├── velodyne/      # LiDAR point clouds (.bin)
│   ├── calib/         # Calibration files
│   └── label_2/       # 2D/3D annotations
└── testing/
    └── ...
```

Each line in `label_2/` represents one object, storing its class, occlusion level, 2D box, 3D dimensions, center location, and rotation angle across space-separated columns. Basic Python code to parse the required 2D and 3D fields looks like this:

```python
# KITTI label format: type truncated occluded alpha bbox(4) dimensions(3) location(3) rotation_y
with open('label.txt', 'r') as f:
    for line in f:
        parts = line.strip().split()
        obj_type = parts[0]
        bbox = [float(x) for x in parts[4:8]]  # left, top, right, bottom
        dimensions = [float(x) for x in parts[8:11]]  # height, width, length
        location = [float(x) for x in parts[11:14]]  # x, y, z
```

You also need to confirm finer conventions in the documentation, such as `dimensions` following the order `(height, width, length)` and `location` marking the object's bottom center in the camera coordinate frame. Checking these details upfront keeps subsequent 3D projection calculations accurate.

> **Further reading**
> - [KITTI Benchmark official site - Object Detection DevKit](https://www.cvlibs.net/datasets/kitti/eval_object.php?obj_benchmark=3d) — Label format specification and official evaluation code.
> - [nuScenes devkit Tutorial Notebooks](https://github.com/nutonomy/nuscenes-devkit/tree/master/python-sdk/tutorials) — Interactive notebooks introducing the nuScenes schema.

### 17.3.2 DataLoader Implementation

Once the data format is clear, the next step is writing a loader that feeds the training loop continuously without leaving the GPU idle. In PyTorch, the `Dataset` class handles reading and preprocessing a single sample from disk, while `DataLoader` groups samples into batches and prefetches them in background processes. Overall training throughput depends heavily on how expensive the decoding and augmentation operations inside `__getitem__` are and how `num_workers` is set.

```python
from torch.utils.data import Dataset, DataLoader

class MyDataset(Dataset):
    def __init__(self, root_dir, transform=None):
        self.root_dir = root_dir
        self.transform = transform
        self.samples = self._load_samples()

    def _load_samples(self):
        # Load file list
        return list_of_samples

    def __len__(self):
        return len(self.samples)

    def __getitem__(self, idx):
        sample = self.samples[idx]
        image = load_image(sample['image_path'])
        label = sample['label']

        if self.transform:
            image = self.transform(image)

        return image, label

# Usage
dataset = MyDataset(root_dir='./data')
dataloader = DataLoader(dataset, batch_size=32, shuffle=True, num_workers=4)
```

In a custom dataset where image dimensions vary or point clouds have different numbers of points per sample, pass a custom `collate_fn` to `DataLoader` to define how samples are combined into a batch.

> **Further reading**
> - [PyTorch Data Loading Tutorial](https://docs.pytorch.org/tutorials/beginner/data_loading_tutorial.html) — Official guide to building custom `Dataset` classes.
> - [PyTorch documentation — torch.utils.data](https://docs.pytorch.org/docs/stable/data.html) — Reference for `DataLoader` batching, samplers, `num_workers`, and `collate_fn`.

## 17.4 Collecting Your Own Data

Public benchmarks often fall short of capturing a custom robot's sensor mounting or specialized operating environments, such as dark warehouses, unstructured farms, or specific factory lines. When you need to collect your own data, designing synchronization, calibration, and labeling together before pressing record ensures that the logged data will actually be usable later.

### 17.4.1 Sensor Synchronization

Multi-sensor fusion rests on the assumption that the camera, LiDAR, and IMU observe the world at the same instant. When timestamps drift even slightly, positional errors grow quickly at high speed. For example, on a vehicle moving at 30 m/s (108 km/h), even a 10 ms offset between camera and LiDAR timestamps shifts the apparent position of the same object by roughly 30 cm.

The most reliable solution is **hardware synchronization**, which aligns physical capture timing with electrical signals. An external trigger fires the camera shutter and LiDAR scan together, or a GPS receiver's Pulse Per Second (PPS) signal synchronizes the clocks of all sensor boards. The fallback for mixing lower-cost sensors without hardware triggers is **software synchronization**. It pairs messages by their closest timestamps or interpolates IMU and pose values along the time axis to match a reference timestamp.

In ROS, the `message_filters` package handles this timestamp alignment. It matches messages using the `stamp` field in each message header, or falls back to arrival time for headerless messages when `allow_headerless` is enabled. The code below gives an example of approximately synchronizing image and point cloud topics within a maximum tolerance of 0.1 seconds (`slop=0.1`) before passing them to a callback:

```python
import message_filters

# Approximate Time Synchronizer
image_sub = message_filters.Subscriber(self, Image, '/camera/image')
lidar_sub = message_filters.Subscriber(self, PointCloud2, '/lidar/points')

sync = message_filters.ApproximateTimeSynchronizer(
    [image_sub, lidar_sub], queue_size=10, slop=0.1
)
sync.registerCallback(self.callback)
```

Setting `slop` too large pairs misaligned frames during rapid rotation, while setting it too small prevents the callback from firing at all; choose a value based on sensor rates and robot speed.

### 17.4.2 Calibration

Once timestamps are aligned, the next step is calibrating lens distortion and the spatial poses between sensors. If calibration errors remain, a pedestrian detected in the camera image and the corresponding LiDAR point cloud will fail to align, degrading sensor fusion performance.

To calibrate camera intrinsics, capture a checkerboard pattern from multiple angles and estimate a single camera's focal length, principal point, and lens distortion with OpenCV's `calibrateCamera`. Mathematically, these intrinsic parameters are summarized in a 3×3 camera matrix K.

Estimating the relative position and rotation (extrinsics) between different sensors requires different tools depending on the sensor pair. For camera-LiDAR extrinsics, target-based methods align a checkerboard plane observed simultaneously by both sensors. Alternatively, target-less methods automatically match edges or features in natural scenes without a dedicated target. For camera-IMU calibration, Kalibr serves as the standard tool.

How you write the estimated extrinsic matrix depends on the calculation. When substituting it into the camera projection equation, use the 3×4 block form [R|t]. For direct 3D coordinate transformations between sensors, append a [0 0 0 1] row at the bottom to form a 4×4 homogeneous transformation matrix.

> **Further reading**
> - [OpenCV Camera Calibration Tutorial](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html) — Checkerboard-based intrinsic calibration walkthrough.
> - [Kalibr GitHub](https://github.com/ethz-asl/kalibr) — Standard tool for camera-IMU calibration.

### 17.4.3 Labeling Tools

After synchronization and calibration produce raw sensor logs, the next step is adding ground-truth annotations. Manual labeling is both the biggest bottleneck in time and labor and a key factor governing model quality. Since the Segment Anything Model (SAM) was released in 2023, semi-automatic labeling has spread widely: with SAM acting as an assistant engine inside the tool, annotators only click a few points or boxes to generate contour masks automatically.

Tools commonly chosen depending on the task and team size include:

- **CVAT (Computer Vision Annotation Tool)**: An open-source, web-based tool that can be self-hosted for free and is commonly used for image and video annotation, supporting 2D tasks such as bounding boxes, polygons, and points.
- **Labelbox**: A cloud-based platform that provides team collaboration workflows for splitting and reviewing labels alongside 3D annotation tools.
- **SUSTechPOINTS / KITTI-360 labeling tool**: Specialized 3D labelers that speed up drawing 3D bounding boxes on LiDAR point clouds.

To reduce manual labeling overhead more fundamentally, teams also generate labels automatically with synthetic data. Rendering scenes in simulators such as NVIDIA Isaac Sim or AI2-THOR outputs exact 2D/3D boxes, segmentation masks, and depth maps alongside each frame. Applying domain randomization, which varies textures, lighting, and backgrounds randomly during generation, helps bridge much of the sim-to-real gap. For instance, Tobin et al. (2017) showed that an object detector trained solely on such simulated images transfers to a real robot.

This cuts down on collecting real data and labeling by hand. However, it shifts the cost to building simulation environments, running large-scale rendering, and auditing the physical plausibility of the generated data.

> **Further reading**
> - [CVAT Documentation](https://docs.cvat.ai/) — Official documentation for the open-source CVAT annotator.
> - [Roboflow](https://roboflow.com/) — Integrated platform for annotation, augmentation, and training dataset management.
> - [NVIDIA Isaac Sim - Synthetic Data Generation](https://docs.isaacsim.omniverse.nvidia.com/latest/replicator_tutorials/index.html) — Guide to generating labeled synthetic datasets in Isaac Sim.

---

Selecting a benchmark that fits your research goal, verifying coordinate frames and label conventions, and designing synchronization, calibration, and labeling together for custom collection are all prerequisites before running a training loop. Once the development environment and dataset pipeline are in place, the remaining task is fixing code and diagnosing runtime failures on a physical robot. Concrete procedures for handing a robot's live state and logs to an AI coding agent for troubleshooting follow in Ch.19.

## Technical Timeline

```
2009 ─── ImageNet released
  │       Large-scale image database organized on the WordNet hierarchy (CVPR 2009)
  │
2012 ─── KITTI released / AlexNet wins ImageNet
  │
2014 ─── COCO released
  │
2017 ─── ScanNet released
  │
2019 ─── nuScenes and Waymo Open Dataset released
  │
2021 ─── Omniverse-based NVIDIA Isaac Sim released (2021.1)
  │
2023 ─── SA-1B and Open X-Embodiment released
  │       SA-1B (for training SAM, ~1.1 billion masks)
  │       Open X-Embodiment (unified robot manipulation data)
  │
2024 ─── DROID released (RSS 2024)
          76k Franka manipulation demonstration trajectories (350 hours), collected across 564 scenes
```
