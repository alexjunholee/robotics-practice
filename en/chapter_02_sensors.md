# Ch.2 — Sensors

In Ch.1, we saw that physical-world uncertainty stems from multiple sources, and sensors serve as the first gateway through which a robot measures its surroundings. Different sensors measure light, radio waves, or inertial forces, and each relies on a distinct physical principle with its own error pattern. Choosing an appropriate sensor suite and designing algorithms that tolerate real-world noise both start with understanding how each device works.

When a SLAM pipeline loses tracking in the field, that same foundation guides diagnosis. Engineers must determine whether the failure began with camera rolling-shutter distortion, a low-reflectance LiDAR surface, or uncalibrated IMU bias drift. Sensor characteristics determine both the data stream and the failure modes that every downstream estimation algorithm receives.

## 2.1 Camera

Cameras capture color and fine visual texture at the highest spatial resolution. Yet a single standard camera projects a 3D scene onto a 2D plane without directly reporting range, and image quality degrades under extreme speeds or sudden lighting changes. Robotics divides cameras into four main branches (monocular, stereo, RGB-D, and event cameras) based on how they recover depth and respond to light and time.

### 2.1.1 Monocular Camera

A monocular camera is the simplest visual sensor, using a single lens and image sensor to project a 3D scene onto a 2D pixel grid. Because it captures rich color and texture at low cost and weight, it is a workhorse for visual SLAM, object detection, and semantic scene understanding.

However, a single image from a monocular camera lacks **depth** information because all 3D points along a viewing ray project onto the same pixel on the image plane. This produces **scale ambiguity**: a small toy car right in front of the lens and a real car parked down the road can occupy the exact same size on screen. Recovering 3D distance from a monocular camera alone therefore requires learned monocular depth estimation models or Structure from Motion (SfM), which reconstructs geometry by combining images across multiple viewpoints as the camera moves.

When selecting a monocular camera in practice, pay close attention to **shutter type** alongside resolution, frame rate, and field of view (FoV). Unlike a global shutter that exposes every pixel simultaneously, many low-cost cameras use a rolling shutter that exposes rows sequentially from top to bottom with a slight time offset. That offset goes unnoticed when the robot moves slowly. During rapid rotation or vibration on a drone or fast vehicle, however, vertical poles skew diagonally and visual SLAM alignment accuracy drops sharply.

The main trade-offs and practical specifications of a monocular camera are as follows.

**Pros**:
- Inexpensive, compact, and lightweight
- Rich color and texture detail
- High spatial resolution compared with other range sensors

**Cons**:
- Cannot measure absolute depth from a single image
- Scale ambiguity: real-world metric size cannot be determined without external references (such as an IMU, wheel encoders, or known object sizes)

**Key specifications**:
- Resolution: 720p, 1080p, 4K, etc.
- Frame rate: 30 fps, 60 fps, 120 fps, etc.
- Field of View (FoV): standard narrow FoV to wide-angle (fisheye)
- Shutter type: global shutter or rolling shutter

Representative cameras commonly used depending on application and budget include:

```
Typical camera sensors:
- Webcams: Logitech C920, C930e
- Industrial: FLIR (Point Grey), Basler, Allied Vision
- Embedded: Raspberry Pi Camera, OAK-D
```

To use monocular camera images for 3D geometric computation, you must first calibrate lens distortion and focal length numerically. The resources below cover everything from the pinhole camera model to hands-on calibration.

> **Further reading**
> - [First Principles of Computer Vision — Camera Calibration / Uncalibrated Stereo](https://www.youtube.com/playlist?list=PL2zRqk16wsdoCCLpou-dGo7QQNks1Ppzo) — Columbia University Prof. Shree Nayar's lectures covering the pinhole camera model, intrinsic/extrinsic calibration, and stereo geometry.
> - [OpenCV Camera Calibration Tutorial](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html) — Hands-on guide to calibrating camera intrinsics and lens distortion.

### 2.1.2 Stereo Camera

Just as human eyes perceive depth, a stereo camera places two lenses side by side at a fixed separation (**baseline**) and computes depth via triangulation. By capturing left and right images simultaneously and measuring how far the same object shifts horizontally along the x-axis (**disparity**), the camera recovers distance. Epipolar geometry is used to find matching point pairs efficiently across the left and right views.

In the standard parallel stereo configuration, depth is given by a simple proportionality relation:

```
Depth (Z) = (focal_length × baseline) / disparity
```

- **Disparity**: the difference in x-coordinate of the same 3D point between the left and right images
- **Baseline**: the physical distance between the optical centers of the two cameras

The intuition behind this equation is straightforward. As an object gets closer to the camera, its horizontal shift (disparity) between the left and right views grows; as it moves farther away, disparity approaches zero. Widening the baseline keeps disparity large enough to measure reliably on distant objects, extending accurate range estimation farther out. Conversely, a narrow baseline lets pixel errors drown out small disparities at long range, degrading depth resolution rapidly.

A stereo camera is a passive sensor that relies on ambient light rather than emitting infrared beams. Unlike the structured-light or ToF cameras covered next, it therefore produces stable depth outdoors even in bright sunlight. However, stereo matching must identify corresponding points between left and right images, so on textureless white walls or transparent glass, matching fails and depth drops out or spikes. High-resolution dense stereo matching is also computationally demanding.

**Pros**:
- Passive sensor (requires no active light emitter)
- Works reliably in bright outdoor environments
- Captures color appearance and metric depth from a single system

**Cons**:
- Stereo matching fails on textureless or transparent surfaces (white walls, glass)
- High computational cost for finding left-right correspondences
- Effective range and depth precision are tied to baseline size

Representative commercial stereo cameras differ in their design emphasis:
- Intel RealSense D435/D455: pairs left and right IR cameras with an active IR pattern projector to assist matching on bland indoor walls
- ZED 2: wide baseline suited to longer-range depth estimation
- OAK-D: integrates a dedicated neural inference chip onboard the camera

> **Further reading**
> - [Cyrill Stachniss — Stereo Normal Case (5 Minutes with Cyrill)](https://www.youtube.com/watch?v=OpiqzVkwNz4) — Five-minute explanation of the geometry behind parallel (normal-case) stereo cameras.
> - [Stanford CS231A — Epipolar Geometry and Stereo](https://web.stanford.edu/class/cs231a/) — Stanford's computer vision lecture notes covering epipolar geometry and stereo matching.

> **Exercise**: [Stereo Disparity visualization](https://alexjunholee.github.io/robotics-practice/app.html#stereo_disparity)
> Experiment with computing disparity from a stereo image pair and observe how baseline and focal length affect depth estimation accuracy.

### 2.1.3 RGB-D Camera

When passive stereo struggles on textureless indoor walls, emitting light directly from the sensor offers a practical alternative. An RGB-D camera outputs a standard color image alongside a per-pixel depth map directly from the sensor, sparing the host processor from running dense stereo matching from scratch. Because it yields 3D point clouds immediately without manual stereo calibration or matching code, it is the most common starting point for tabletop manipulation and indoor SLAM prototyping.

Still, RGB-D sensors achieve direct depth through active infrared illumination, and understanding *how* they emit and decode that light explains why they struggle outdoors or interfere when multiple units face the same scene. Three main designs dominate commercial hardware:

**ToF (Time of Flight) method**:
- Emits modulated infrared light and infers distance from the round-trip travel time or phase shift of the reflected signal
- Pros: works even on textureless walls; fast real-time depth output
- Cons: ambient sunlight saturates the IR receiver; glossy or specular surfaces cause multipath errors
- Examples: Microsoft Azure Kinect, PMD Pico Flexx

**Structured light method**:
- Projects a known IR dot or stripe pattern onto the scene and computes depth from how surfaces deform that pattern
- Pros: high short-range accuracy at relatively low hardware cost
- Cons: outdoor sunlight washes out the projected pattern; overlapping patterns from multiple sensors interfere with each other
- Examples: Orbbec Astra

**Active IR stereo method**:
- Uses stereo triangulation between left and right infrared cameras as its core principle, supplemented in a hybrid design by an IR projector that casts a random dot pattern for matching even on textureless white walls. In bright outdoor sunlight, even when the IR pattern washes out, it can still fall back to operating like standard stereo using ambient light alone.
- Examples: Intel RealSense D400 series

The table below summarizes the practical trade-offs between the two pure active-sensing mechanisms, ToF and structured light:

| Characteristic | ToF | Structured Light |
|------|-----|------------------|
| Outdoor use | Limited | Difficult |
| Accuracy | Medium | High |
| Range (example units) | 0.25–5.46 m (Azure Kinect, mode-dependent) | 0.6–8 m (Orbbec Astra) |
| Multi-sensor | Possible with synchronization (staggered exposures); interference otherwise | Interference occurs |

To get an Intel RealSense camera streaming on Ubuntu 22.04, install the official SDK following the steps below:

**Installing the RealSense driver (Ubuntu 22.04)**

```bash
# Install the Intel RealSense SDK
sudo mkdir -p /etc/apt/keyrings
curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | gpg --dearmor | sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null
echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo `lsb_release -cs` main" | \
    sudo tee /etc/apt/sources.list.d/librealsense.list
sudo apt-get update
sudo apt-get install -y librealsense2-dkms librealsense2-utils librealsense2-dev

# Test
realsense-viewer
```

Once RGB and depth streams appear properly in `realsense-viewer`, install the ROS2 wrapper package to receive data as ROS2 topics:

```bash
sudo apt install ros-humble-realsense2-camera
ros2 launch realsense2_camera rs_launch.py
```

(Reference: [Jinyong Jeong's blog](https://jinyongjeong.github.io/2020/06/20/Realsense-Ubuntu-driver-%EC%84%A4%EC%B9%98/))

For a deeper look at how RGB-D cameras operate internally and how to reconstruct 3D indoor scenes from captured depth streams, the resources below are helpful.

> **Further reading**
> - [Intel RealSense — Depth Cameras D415 & D435](https://www.youtube.com/watch?v=A4Kjvosvx5I) — Intel's overview of how its D415 and D435 depth cameras operate.
> - [Open3D RGB-D Reconstruction Tutorial](https://www.open3d.org/docs/release/tutorial/pipelines/rgbd_integration.html) — Hands-on tutorial for fusing RGB-D streams into 3D meshes and point clouds.

### 2.1.4 Event Camera

Conventional frame cameras capture every pixel simultaneously at fixed intervals (such as 30 or 60 Hz), whether the scene changes or not. As a result, they continuously output redundant data for static backgrounds while still suffering from motion blur during agile drone maneuvers. Extreme lighting contrasts, such as emerging from a dark tunnel into bright daylight, also blow out highlights or crush shadows.

An **event camera** reverses this frame-based paradigm. Instead of polling the entire array periodically, each pixel independently monitors log-intensity brightness changes and fires asynchronously **the moment** a change crosses a threshold. With microsecond timing precision, even rapid motion traces crisp, blur-free event trajectories. For projects targeting agile flight or extreme high-dynamic-range (HDR) scenes, the Gallego et al. survey (TPAMI 2022) and the `rpg_dvs_ros` driver listed below provide a practical starting point.

Rather than a 2D array of RGB intensities, the sensor outputs a continuous stream of 4-tuples:

```
(x, y, timestamp, polarity)
- x, y: pixel coordinates
- timestamp: time in microseconds
- polarity: brighter (+1) or darker (-1)
```

**Pros**:
- Microsecond-level temporal resolution
- Very high dynamic range (140 dB vs. roughly 60 dB for a typical frame camera)
- Low power consumption and ultra-low latency
- Immune to conventional frame-exposure motion blur

**Cons**:
- Produces no output when both the camera and scene are static under constant illumination
- Incompatible with standard frame-based computer vision algorithms without conversion or specialized architectures
- Relatively expensive compared with mainstream CMOS cameras

**Representative products**:
- Prophesee: high-resolution event sensors
- iniVation: DAVIS (combines asynchronous event pixels with standard APS frames on one chip)
- Samsung: DVS (Dynamic Vision Sensor)

> **Further reading**
> - [Davide Scaramuzza — Event Cameras: a New Way of Sensing (ICCP 2024 Keynote)](https://www.youtube.com/watch?v=0wGBpgIrd9M) — Overview keynote by Prof. Scaramuzza, a pioneer in event-based robotics.
> - [Gallego et al. — Event-based Vision: A Survey (TPAMI 2022)](https://arxiv.org/abs/1904.08405) — Comprehensive survey of event-camera physics, representations, and algorithms.
> - [rpg_dvs_ros — Event Camera ROS driver](https://github.com/uzh-rpg/rpg_dvs_ros) — Open-source ROS package for interfacing with event cameras.

## 2.2 LiDAR

Cameras offer strong color and texture representation, but consistently extracting accurate metric distances to objects tens of meters away in dark nights or deep shadows is difficult. **LiDAR** (Light Detection and Ranging) gives up color information and instead emits laser pulses directly, timing their return to measure precise 3D points.

A 3D LiDAR outputs a point cloud of tens of thousands to millions of laser returns every second. Maximum range and measurement noise are not fixed constants: they depend on the sensor model, surface reflectivity, beam incidence angle, atmospheric conditions, strong sunlight, and return mode. Some long-range automotive LiDARs reliably measure beyond 100 m under specified reflectivity conditions. Because laser wavelengths are short, LiDAR achieves much finer angular resolution than radio-wave radar and measures accurately over much longer distances than ToF or structured-light RGB-D cameras. That combination of high angular resolution and long range is LiDAR's defining strength.

### 2.2.1 2D LiDAR vs. 3D LiDAR

LiDAR sensors are divided into 2D and 3D depending on the dimensionality they scan. The choice depends on whether a robot only needs to avoid obstacles on a flat indoor floor or reconstruct outdoor terrain and buildings in full 3D:

**2D LiDAR**:
- Sweeps a single horizontal plane (360° or sector scan)
- Use cases: indoor mobile robot navigation, 2D occupancy grid mapping, short-range obstacle avoidance
- Examples: SICK TiM, Hokuyo URG, RPLIDAR

**3D LiDAR**:
- Stacks multiple vertical laser layers or scans with a dedicated pattern to produce a 3D point cloud
- Use cases: autonomous driving, large-scale 3D mapping, rough-terrain outdoor navigation
- Examples: Velodyne VLP-16 / VLP-32C / HDL-64E, Ouster OS1, Hesai

The resources below are good starting points for algorithms and open-source libraries that localize and build maps from LiDAR data.

> **Further reading**
> - [Cyrill Stachniss — LiDAR-based SLAM](https://www.youtube.com/watch?v=vrdlk2p9AZI) — ITSC 2020 SLAM Workshop keynote introducing LiDAR-based SLAM that combines geometry and semantic information.
> - [PCL (Point Cloud Library) official tutorials](https://pcl.readthedocs.io/projects/tutorials/en/latest/) — Widely used open-source library tutorials for point cloud processing.

### 2.2.2 Spinning vs. Solid-State

Beyond dimensionality, how a LiDAR steers its laser beams shapes both mechanical reliability and point-cloud geometry:

**Spinning (mechanical)**:
- Internal laser emitters and receivers rotate continuously
- Delivers a full 360° horizontal field of view
- Cons: moving parts add bulk, cost, and long-term wear
- Examples: Velodyne, Ouster

**Solid-State**:
- Steers beams without rotating the entire sensor assembly: flash designs have no moving parts, MEMS designs oscillate only a micro-mirror, and Livox's non-repetitive scan rotates compact internal prisms
- Narrower field of view (typically under 120°)
- Pros: higher durability and stronger path toward low-cost mass production
- Examples: Livox (non-repetitive scan pattern), Innoviz

That scan-pattern difference directly affects SLAM software choices. Spinning LiDARs produce uniform 360° scan rings at fixed elevation angles, and classic methods such as LOAM and LeGO-LOAM rely on that ring structure to extract edge and planar features. Applying their code directly to a non-repetitive petal-shaped solid-state scan (such as Livox) breaks feature extraction and requires modifying the pipeline from the front end onward. By contrast, FAST-LIO2 skips separate feature extraction and registers raw points directly to the map, handling both spinning and non-repetitive LiDARs without code changes.

### 2.2.3 Key specifications

When comparing LiDAR datasheets for a robot platform, five parameters determine whether the sensor matches the environment's scale, density, and occlusion geometry:

| Specification | Description |
| --- | --- |
| Channels | Number of vertical layers (16, 32, 64, 128) |
| Range | Maximum measurement distance (50–300 m) |
| Points/sec | Points per second (300K to several million; 128-channel units exceed 2M) |
| Accuracy | Measurement accuracy (±2 cm to ±5 cm) |
| FoV | Horizontal/vertical field of view |

For instance, more channels give denser vertical resolution so small distant obstacles capture multiple hits, at the cost of higher point-cloud processing compute. The resources below examine the non-repetitive scan patterns and specification trade-offs from §2.2.2–§2.2.3 alongside a LiDAR-inertial odometry pipeline that registers raw points without separate feature extraction.

> **Further reading**
> - [Livox technical documents](https://www.livoxtech.com/downloads) — Technical notes explaining non-repetitive scanning geometry and point accumulation over time.
> - [Xu et al. — FAST-LIO2 (T-RO 2022)](https://arxiv.org/abs/2107.06829) — LiDAR-inertial odometry that replaces feature extraction with direct registration using an ikd-Tree, supporting both spinning and solid-state LiDARs.

## 2.3 IMU (Inertial Measurement Unit)

An **inertial measurement unit (IMU)** measures a robot's linear acceleration and angular velocity from internal inertial forces, typically at hundreds to thousands of hertz. Cameras and LiDARs run far slower (10–60 Hz) and suffer from motion blur or scan distortion during rapid turns. In visual-inertial odometry (VIO) and LiDAR-inertial odometry (LIO), the IMU bridges those gaps between frames.

Because an IMU senses only internal inertia rather than external landmarks, small errors accumulate as **drift**. When a VIO or LIO trajectory bends or diverges over time, checking whether IMU bias is properly compensated and what performance a given sensor grade can support comes down to its internal components and error characteristics.

### 2.3.1 Components

A standard 6-axis IMU combines an accelerometer and a gyroscope; 9-axis modules add a magnetometer:

**Accelerometer**:
- Measures 3-axis linear acceleration ($\text{m/s}^2$)
- Gravity is always reflected in the output: an accelerometer measures specific force ($a - g$), meaning linear acceleration minus the downward gravitational vector $g$. A sensor resting flat on a table therefore reads roughly $9.81\,\text{m/s}^2$ upward rather than zero, so recovering true linear motion acceleration requires estimating orientation and compensating for gravity accurately

**Gyroscope**:
- Measures 3-axis angular velocity (rad/s or deg/s)
- Tracks how fast the sensor body rotates around each axis

**Magnetometer** (included on some IMUs):
- Measures the 3-axis local magnetic field
- Can provide an absolute heading reference relative to magnetic north
- Easily distorted indoors or near motors, steel frames, and power cables

### 2.3.2 Key error characteristics

Sensor fusion filters and optimization-based SLAM do not trust raw IMU measurements directly. Instead, they track bias and noise inside the state vector and noise model, compensating for them in real time so integration drift does not grow unchecked:

**Bias**:
- Nonzero offset output even when the sensor is completely stationary
- Biases also wander slowly over time, a property called **bias instability** and specified by the floor of the Allan deviation curve. Temperature-driven thermal drift is handled separately with a calibration curve

**Noise**:
- High-frequency random measurement fluctuations
- Noise density and random walk coefficients are quantified via Allan variance analysis

**Integration drift**:

Integrating angular velocity once to obtain orientation change accumulates gyroscope noise and bias directly as orientation drift. Double-integrating acceleration to obtain position compounds errors much faster: accelerometer noise, bias, and scale-factor errors accumulate alongside residual gravity errors left by imperfect orientation estimates, causing position error to grow rapidly over time. How fast errors grow depends on sensor grade, motion profile, temperature shifts, and initial alignment accuracy, yet integrating a low-cost MEMS IMU alone still diverges within seconds to tens of seconds. Long-duration localization therefore requires fusing the IMU with external observations such as cameras, LiDAR, or GNSS to bound drift periodically.

IMU grades do not follow a single standardized price ladder. Instead, they are grouped by bias stability, noise density, scale-factor error, thermal calibration, vibration tolerance, and aerospace or defense certification requirements. Consumer MEMS chips in smartphones and drones prioritize small footprint and low power. Moving up to industrial, tactical, and navigation-grade units preserves bias stability over far longer intervals and maintains calibration across wider temperature ranges. When comparing specific models such as the `VN-100`, `MTi`, `KVH 1750`, and `HG1700`, look past marketing labels: convert current datasheet specifications into identical units and weigh them alongside empirical Allan variance measurements.

The resources below provide systematic coverage of IMU physics, error modeling, and attitude-estimation filter implementations.

> **Further reading**
> - [Probabilistic Robotics, Ch.5–6 — Robot Motion / Robot Perception (Thrun, Burgard, Fox)](http://probabilistic-robotics.org/) — Classic reference on probabilistic motion models (Ch.5) and sensor measurement models (Ch.6). It omits IMU error models (bias, random walk, Allan variance), which are covered in Titterton & Weston.
> - [Titterton & Weston — Strapdown Inertial Navigation Technology](https://doi.org/10.1049/PBRA017E) — Authoritative textbook on inertial sensor physics, error equations, and strapdown navigation.
> - [Allan Variance — IMU noise analysis guide (Vectornav)](https://www.vectornav.com/resources/inertial-navigation-primer/specifications--and--error-budgets/specs-imucal) — Practical guide to extracting IMU noise and bias-instability parameters via Allan variance.
> - [Jinyong Jeong's blog — IMU Filter (AHRS)](https://jinyongjeong.github.io/2020/01/10/IMU_filter/) — Overview of Attitude and Heading Reference System (AHRS) filters such as Madgwick and their ROS packages.

---

## 2.4 GNSS / GPS

**GNSS (Global Navigation Satellite System)** determines global position by timing radio signals broadcast from satellites. GPS is the U.S. constellation, while GNSS serves as the umbrella term encompassing GPS, GLONASS (Russia), Galileo (Europe), BeiDou (China), and regional constellations.

VIO and LIO estimate a robot's pose relative to its starting frame, so global drift accumulates over kilometers. GNSS anchors outdoor vehicles and drones in an Earth-fixed coordinate frame (latitude, longitude, and altitude) to bound long-term drift. High-precision **RTK-GPS** measurements also serve widely as trajectory ground truth when building academic datasets.

Under open sky, a standalone receiver without correction typically yields meter-class accuracy. Applying differential corrections from a surveyed base station brings error below 1 m or down to centimeter levels, depending on conditions. In dense urban canyons, however, **multipath errors** arise when satellite signals bounce off building facades and arrive late. Under such conditions, even RTK receivers can lose integer carrier-phase ambiguity fix and fall back to multi-meter errors, which is why urban autonomous vehicles pair GNSS with LiDAR and camera SLAM.

When citing GNSS accuracy in papers or reports, a single headline number is rarely comparable on its own. Fair comparison requires reporting the error metric (CEP, RMS, or 95%), horizontal versus vertical component, baseline distance to the base station, correction link, and RTK `fix` state.

**RTK-GPS principle**:
- A surveyed, stationary base station measures local satellite signal errors and broadcasts correction data
- The moving rover applies those carrier-phase corrections in real time to eliminate common atmospheric and clock errors
- Requires a continuous real-time correction link via radio modem or internet (such as NTRIP)

**Limitations**:
- Unavailable indoors and in tunnels; severely degraded in dense urban canyons or under thick tree canopy
- Vulnerable to multipath errors when signals bounce off buildings or the ground
- Vertical (altitude) accuracy is consistently worse than horizontal (latitude/longitude) accuracy because satellites are visible only in the upper hemisphere above the horizon

The resources below provide deeper coverage of global localization and the distinction between code-based and carrier-phase GNSS.

> **Further reading**
> - [Cyrill Stachniss — Robot Localization Overview](https://www.youtube.com/watch?v=8VJ-A9OlhAE) — Broad overview of robot localization principles across global and local sensors.
> - [u-blox — RTK and GNSS corrections](https://www.u-blox.com/en/technologies/rtk-real-time-kinematic) — Practical primer contrasting code-based GNSS ranging with carrier-phase RTK and correction services.

## 2.5 Other sensors

Beyond cameras, LiDAR, IMUs, and GNSS, several complementary modalities provide critical redundancy when primary optical or satellite sensors degrade.

**Radar**

Visible-light cameras and infrared LiDARs lose range rapidly when fog, heavy rain, dust, or snow scatters light. **Radar** uses longer-wavelength millimeter-wave radio signals that penetrate adverse weather and harsh glare far more reliably, making it a dependable backup on autonomous vehicles and field robots.

Still, radar comes with clear trade-offs. Its coarser angular resolution makes fine object shapes harder to distinguish than with LiDAR, and very heavy rain causes signal attenuation. Ground clutter from metal guardrails, multipath reflections, and water pooling on the radome also degrade returns. Hardware pricing varies widely by antenna channel count, bandwidth, imaging capability, and automotive qualification, so system designers compare current quotes for the target configuration.

**FMCW (Frequency Modulated Continuous Wave) Radar**:
- Sweeps the transmitted frequency continuously over time and measures both the beat frequency and Doppler shift of the echo to recover range and radial velocity simultaneously in a single chirp
- Output: range-Doppler map (a 2D grid of distance vs. radial velocity) and range-azimuth map
- 77 GHz is the standard band for automotive radar

**Applications in robotics**:
- Autonomous driving: forward collision warning and adaptive cruise control (ACC)
- Radar odometry: estimating vehicle motion from radar scans alone in smoke, fog, or snow
- Radar SLAM: building maps and localizing using scanning or imaging radar

**Representative products**: Texas Instruments AWR1843, Continental ARS548, Navtech CTS350-X (spinning radar)

Comparing the three core perception modalities side by side clarifies why production autonomous vehicles combine all three rather than relying on a single sensor:

| Characteristic | Camera | LiDAR | Radar |
|------|--------|-------|-------|
| Resolution | Very high | High | Low |
| Range measurement | Not possible (monocular) | Accurate | Possible |
| Velocity measurement | Not possible | Not possible for ToF units (FMCW LiDAR: possible via Doppler) | Possible (Doppler) |
| Adverse weather | Weak | Weak (rain, fog) | Robust |
| Price | Cheap | Expensive | Medium |
| Nighttime | Weak (needs illumination) | Possible | Possible |

**Ultrasonic**:

While optical cameras and LiDAR can miss transparent glass doors or glossy black surfaces, acoustic ultrasonic sensors are largely unaffected by surface material or color.
- Detects close-range obstacles (roughly 0.2–5 m) via acoustic echo timing
- Very low cost, allowing dense arrays around a robot's perimeter
- Widely used for parking assistance and low-speed proximity safety bumpers

**Wheel encoder**:

On wheeled ground robots, motor-shaft wheel encoders are the most fundamental proprioceptive sensor.
- Counts wheel shaft ticks to measure rotation angle and revolutions
- Multiplies wheel radius and axle track to accumulate travel distance and heading (dead reckoning)
- Prone to severe accumulated error whenever wheels slip on wet floors, slopes, or sudden acceleration

The resources below cover probabilistic range sensor modeling, radar odometry, and multimodal datasets.

> **Further reading**
> - [Probabilistic Robotics, Ch.6 — Robot Perception (Thrun, Burgard, Fox)](http://probabilistic-robotics.org/) — Thorough treatment of probabilistic measurement models across ultrasonic, laser, and feature-based sensors.
> - [Giseop Kim's blog — ICRA 2021 Radar in Robotics Workshop summary](https://gisbi-kim.github.io/blog/2021/05/31/icra21-radar-ws.html) — Summary of research trends and challenges in robotics radar.
> - [Giseop Kim's blog — Radar Odometry Results on MulRan dataset](https://gisbi-kim.github.io/blog/2021/05/30/yeti-radar-odom-mulran1.html) — Trajectory evaluation of Yeti radar odometry (Cen2018 and Cen2019 methods) on MulRan urban sequences.
> - [Kim et al., "MulRan: Multimodal Range Dataset for Urban Place Recognition" (ICRA 2020)](https://sites.google.com/view/mulran-pr/home) — Urban multimodal dataset combining LiDAR, spinning radar, and GPS.

## 2.6 Sensor Fusion

No single sensor handles every environmental condition. Cameras struggle in darkness or on blank walls, LiDAR degrades in heavy rain or fog, IMUs accumulate integration drift within seconds, and GNSS loses signal in urban canyons or tunnels. **Sensor fusion** combines sensors with complementary weaknesses so that when one modality fails, others fill the gap. Actual autonomous vehicles therefore mount multiple sensors from cameras, LiDAR, radar, IMUs, and GNSS tailored to their operating environment.

The table below compares the strengths and weaknesses of the primary modalities side by side:

| Sensor | Pros | Cons |
| --- | --- | --- |
| Camera | Rich information, cheap | Lighting-dependent, no depth |
| LiDAR | Accurate 3D, lighting-independent | Expensive, sparse |
| IMU | High frequency, lighting-independent | Drift |
| GPS | Global position | Outdoor only, low frequency |

Depending on which stage of the pipeline combines the streams, fusion architectures fall into three tiers:
- **Early Fusion**: combines raw sensor data directly at the input stage, preserving fine cross-modal correlations at the cost of tight spatiotemporal synchronization and higher compute.
- **Mid-Level Fusion**: extracts meaningful features from each sensor first and merges intermediate representations; widely used in deep multimodal perception models.
- **Late Fusion**: runs independent perception or estimation pipelines per sensor and combines their outputs at the final decision stage, keeping modules decoupled and easy to debug while discarding raw cross-sensor cues.

Three sensor pairings see widespread use in robotics:
- Camera + IMU → **VIO**: pairs the camera's accurate viewpoint estimation with the IMU's high-rate rotation and scale cues
- LiDAR + IMU → **LIO**: uses the IMU to deskew LiDAR motion distortion during rapid maneuvers and initialize scan registration
- Camera + LiDAR + IMU → **Multimodal SLAM**: maintains stability in extreme conditions such as textureless tunnels or strong outdoor glare where any single modality struggles

Mathematically combining sensors that differ in physics, units, and update rate requires expressing how trustworthy each measurement is in a unified probabilistic language (see §2.7).

> **Further reading**
> - [State Estimation for Robotics (Tim Barfoot) — free PDF](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf) — Textbook on robot state estimation covering Kalman filters, batch optimization, and 3D rotation/pose representations; freely released by the author.
> - [Cyrill Stachniss — Kalman Filter & EKF](https://www.youtube.com/watch?v=E-6paM_Iwfc) — Lecture explaining the Kalman filter and extended Kalman filter (EKF).
> - [Qin et al. — VINS-Mono (TRO 2018)](https://arxiv.org/abs/1708.03852) — Monocular visual-inertial odometry system combining camera and IMU streams, covering initialization, optimization-based estimation, and loop closure.

---

## 2.7 Advanced: Probabilistic Measurement Models

On a real robot, taking sensor readings at face value as ground truth quickly breaks a filter. A laser beam can hit a passing pedestrian's leg and return a shorter range than expected, or be absorbed by a dark glass window and return no reading at all. Bayes filters, SLAM, and particle-filter localization methods such as Monte Carlo Localization (MCL) therefore avoid treating sensor readings as absolute facts. Instead, they use a **measurement model** $p(z_t \mid x_t, m)$ to ask: "If the robot really stood at pose $x_t$ in map $m$, how likely is it that the incoming measurement $z_t$ would be observed?"

### 2.7.1 The Distribution a Sensor Produces

Aim a laser rangefinder at the exact same wall from the exact same pose a hundred times, and you will get a distribution of slightly different readings rather than one fixed number. Incidence angle, surface reflectance, a pedestrian briefly crossing the beam, and multipath bounces each leave a distinct statistical footprint. The per-beam likelihood $p(z_t^k \mid x_t, m)$ captures that spread, where $z_t^k$ is the $k$-th beam's range reading at time $t$, $x_t$ is the robot's pose, and $m$ is the map.

A single LiDAR or sonar scan contains tens to hundreds of beams. Computing the full joint distribution over all beams simultaneously is intractable, so *Probabilistic Robotics* (PR §6.1, Eq. 6.2) introduces a **conditional independence assumption**. Given the robot pose $x_t$ and map $m$, noise on individual beams is treated as independent, reducing the full-scan likelihood to a product over beams:

$$p(z_t \mid x_t, m) = \prod_{k=1}^{K} p(z_t^k \mid x_t, m)$$

In practice, conditional independence is only an approximation. Neighboring beams hitting the same flat wall share systematic errors; ignoring that correlation causes the product to double-count evidence and peak too sharply around a single pose, a pitfall revisited in §2.7.4 and §2.7.8.

The structure of the map $m$ also dictates how measurements are evaluated. Maps generally take one of two forms: a **feature-based map** stores a list of discrete landmarks indexed by ID, whereas a **location-based map** stores occupancy probabilities over grid cells indexed by spatial coordinate.

Four major families of measurement models build on those two map representations:
- Beam model: a four-component mixture approximating physical causes of a range reading. Location-based map.
- Likelihood field: scores endpoints by distance to the nearest obstacle. Location-based map.
- Correlation-based (map matching): normalized correlation between a local scan grid and the global map.
- Feature-based (landmark model): extracted features modeled as (range, bearing, signature). Feature-based map.

### 2.7.2 Beam Model — Four-Component Mixture

A single Gaussian centered on the true distance cannot explain real rangefinder data. Beyond small jitter around a mapped wall, beams occasionally bounce off unmapped pedestrians, fail to return a reflection at all, or produce erratic spikes. To capture all four behaviors cleanly, [Thrun et al. 2005](http://probabilistic-robotics.org/) (PR §6.3.1) models each beam reading as a weighted mixture of four distinct distributions.

The dominant component is **hit**, representing a genuine return from the mapped obstacle at predicted range $z_t^{k*}$. Small range jitter is modeled by a Gaussian with variance $\sigma_{\text{hit}}^2$, truncated to the sensor's valid interval $[0, z_{\max}]$ and renormalized by $\eta$ so the density integrates to one:

$$p_{\text{hit}}(z_t^k \mid x_t, m) = \eta\, \mathcal{N}(z_t^k;\, z_t^{k*},\, \sigma_{\text{hit}}^2), \quad 0 \le z_t^k \le z_{\max}$$

**short (unexpected nearby obstacle)**: A person walking past or an unmapped chair intercepts the beam before it reaches the mapped wall, so the reading is always shorter than $z_t^{k*}$ and lies in $[0, z_t^{k*}]$. Because closer unmapped objects are more likely to block a ray before farther ones do, PR models this with a truncated exponential decay parameterized by $\lambda_{\text{short}}$:

$$p_{\text{short}}(z_t^k \mid x_t, m) = \eta\, \lambda_{\text{short}}\, e^{-\lambda_{\text{short}} z_t^k}, \quad 0 \le z_t^k \le z_t^{k*}$$

**max (maximum-range failure)**: Black matte surfaces, specular mirror angles, or fog can swallow the laser return completely, causing the sensor firmware to output $z_{\max}$. This behavior concentrates probability mass directly at $z_{\max}$ as an indicator (point mass):

$$p_{\text{max}}(z_t^k \mid x_t, m) = \mathbf{1}[z_t^k = z_{\max}]$$

**rand (unexplained noise)**: Crosstalk between ultrasonic transducers, multipath reflections, or phantom returns yield readings with no predictable pattern across $[0, z_{\max}]$, modeled as a uniform distribution:

$$p_{\text{rand}}(z_t^k \mid x_t, m) = \frac{1}{z_{\max}}$$

Combining these four hypotheses gives the complete per-beam likelihood as a convex weighted mixture (PR Eq. 6.13):

$$p(z_t^k \mid x_t, m) = \begin{pmatrix} z_{\text{hit}} \\ z_{\text{short}} \\ z_{\text{max}} \\ z_{\text{rand}} \end{pmatrix}^T \cdot \begin{pmatrix} p_{\text{hit}}(z_t^k \mid x_t, m) \\ p_{\text{short}}(z_t^k \mid x_t, m) \\ p_{\text{max}}(z_t^k \mid x_t, m) \\ p_{\text{rand}}(z_t^k \mid x_t, m) \end{pmatrix}$$

Here the mixture weights must sum to one: $z_{\text{hit}} + z_{\text{short}} + z_{\text{max}} + z_{\text{rand}} = 1$.

To evaluate $p_{\text{hit}}$ and $p_{\text{short}}$, we first need the expected noiseless range $z_t^{k*}$ given pose $x_t$ and map $m$. That value is computed via **ray casting**: stepping outward along the $k$-th beam's ray from pose $x_t$ until it intersects the first occupied cell in the map; that distance is $z_t^{k*}$.

Putting ray casting and the four-component mixture together yields the classic full-scan likelihood algorithm:

**Algorithm: beam_range_finder_model** (adapted from PR Table 6.1)

```
Input:  z_t = {z_t^1, ..., z_t^K}, x_t, m
Output: p(z_t | x_t, m)

1. q ← 1
2. for k = 1 to K do:
3.     z_t^{k*} ← ray_cast(x_t, k, m)   // predicted range
4.     p ← z_hit  * p_hit(z_t^k | z_t^{k*}, σ_hit)
             + z_short * p_short(z_t^k | z_t^{k*}, λ_short)
             + z_max   * p_max(z_t^k | z_max)
             + z_rand  * p_rand(z_t^k | z_max)
5.     q ← q * p
6. return q
```

While conceptually faithful to sensor physics, this model has to run `ray_cast` for every beam and leaves six intrinsic parameters that depend on the hardware and environment.

### 2.7.3 Beam Model — EM Parameter Learning

Whenever you change the sensor model, swap from an empty warehouse to a crowded hallway, or remount the scanner, the balance of `hit`, `short`, `max`, and `rand` events, as well as $\sigma_{\text{hit}}$ and $\lambda_{\text{short}}$, shifts. Hand-tuned parameters tailored to one room tend to misfire somewhere else.

PR §6.3.2 learns the six intrinsic parameters ($z_{\text{hit}}, z_{\text{short}}, z_{\text{max}}, z_{\text{rand}}, \sigma_{\text{hit}}, \lambda_{\text{short}}$) from data via maximum likelihood using the **Expectation-Maximization (EM)** algorithm. The training set consists of paired measurements $\{(z_t^k, z_t^{k*})\}$ recorded while driving through a known map. EM is needed because the logged data records only the measured range $z^i$, not *which* of the four physical causes generated it. Introducing a latent correspondence variable $c_i \in \{\text{hit, short, max, rand}\}$ lets the algorithm alternate between inferring component responsibilities and updating parameters.

**E-step**: Holding the current parameters fixed, compute each measurement's posterior responsibility, the probability that component $c_i$ generated $z^i$ (PR Eq. 6.28–6.29):

$$e_{\text{hit}}^i = \frac{z_{\text{hit}} \cdot p_{\text{hit}}(z^i \mid z^{i*})}{p(z^i \mid z^{i*})}, \quad e_{\text{short}}^i = \frac{z_{\text{short}} \cdot p_{\text{short}}(z^i \mid z^{i*})}{p(z^i \mid z^{i*})}, \quad \dots$$

**M-step**: Using those soft assignments as weights, re-estimate the parameters to maximize expected log-likelihood (PR Eq. 6.30–6.32). Both $\sigma_{\text{hit}}^2$ and $\lambda_{\text{short}}$ admit clean closed-form updates:

$$\sigma_{\text{hit}}^2 = \frac{\sum_i e_{\text{hit}}^i (z^i - z^{i*})^2}{\sum_i e_{\text{hit}}^i}, \qquad \lambda_{\text{short}} = \frac{\sum_i e_{\text{short}}^i}{\sum_i e_{\text{short}}^i \cdot z^i}$$

The four mixture weights $z_{\text{hit}}, z_{\text{short}}, z_{\text{max}}, z_{\text{rand}}$ are updated as the average responsibility assigned to each component across the dataset.

Iterating these two steps until convergence gives the parameter-learning procedure below:

**Algorithm: learn_intrinsic_parameters** (condensed from PR Table 6.2)

```
Input:  {(z^i, z^{i*})} — (measured, predicted) pairs
Output: z_hit, z_short, z_max, z_rand, σ_hit, λ_short

Initialize: set σ_hit and λ_short to sensible initial values and mixture weights uniformly
            (PR notes that σ_hit and λ_short require good initialization)
repeat until convergence:
    // E-step
    for each i:
        e_hit^i, e_short^i, e_max^i, e_rand^i ← posterior(z^i, z^{i*}, params)
    // M-step
    z_hit  ← mean(e_hit^i);   z_short ← mean(e_short^i)
    z_max  ← mean(e_max^i);   z_rand  ← mean(e_rand^i)
    σ_hit² ← weighted variance of (z^i - z^{i*}) by e_hit^i
    λ_short ← sum(e_short^i) / sum(e_short^i * z^i)
return params
```

Keep in mind that EM fits the specific sensor, map, and crowd conditions present in the training log. Although AMCL, the standard 2D localization package in the ROS ecosystem, exposes `sigma_hit`, `lambda_short`, and the mixture weights as configurable parameters, its defaults are practical starting points rather than universal constants. Deploying in a different environment requires re-estimating or tuning them on collected data.

### 2.7.4 Beam Model — Practical Considerations

Evaluating the beam model in MCL requires ray casting every beam from every particle's pose, a cost that scales as (number of particles) × (number of beams) on every scan update. Three adjustments help keep runtime tractable and prevent statistical overconfidence:

- **Beam subsampling**: Evaluating a uniformly spaced subset of beams cuts runtime proportionally while reducing redundant correlation between adjacent rays, though the chosen stride should be validated against scan density, corridor geometry, and particle count.
- **Exponentiation correction ($p^{\alpha}$)**: Because neighboring beams are not truly independent, multiplying hundreds of per-beam likelihoods can concentrate probability mass too aggressively around one pose. Tempering the scan likelihood as $p(z_t \mid x_t, m)^{\alpha}$ with $0 < \alpha < 1$ dampens each beam's vote and prevents particle collapse; $\alpha$ is tuned empirically or via cross-validation.
- **Precomputed range table**: For static maps, ray-cast distances can be precomputed across discretized `(cell, angle)` combinations and stored in a lookup table, turning runtime ray casting into an $O(1)$ memory fetch. Although memory consumption grows rapidly for large, high-resolution maps, this caching trick makes beam-model MCL fast enough for real-time operation; see Ch.3 §3.11.3 for particle-filter implementation details.

### 2.7.5 Likelihood Field

Even with subsampling or lookup tables, the beam model suffers from two deeper structural drawbacks. First, ray casting is expensive to compute on the fly. Second, shifting the robot pose $x_t$ by a tiny amount can cause a ray to graze past a doorway corner and suddenly hit a wall ten meters farther back. That jump creates sharp discontinuities in $z_t^{k*}$ and therefore in $p(z_t \mid x_t, m)$, stalling gradient-based scan matchers and hill-climbing optimizers.

The **likelihood field** avoids both issues by abandoning ray casting altogether. Instead of tracing a ray through the map, it takes each measured range $z_t^k$ and projects its endpoint directly into global map coordinates. It then scores the Euclidean distance $\text{dist}$ from that endpoint to the nearest occupied cell in $m$. Because distance to the nearest obstacle varies smoothly across space, the resulting likelihood surface becomes smooth and differentiable almost everywhere.

Given robot pose $(x, y, \theta)^T$, the global coordinates of the $k$-th beam's endpoint are computed by rigid-body transformation (PR Eq. 6.33):

$$\begin{pmatrix} x_{z_t^k} \\ y_{z_t^k} \end{pmatrix} = \begin{pmatrix} x \\ y \end{pmatrix} + \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix} \begin{pmatrix} x_{k,\text{sens}} \\ y_{k,\text{sens}} \end{pmatrix} + z_t^k \begin{pmatrix} \cos(\theta + \theta_{k,\text{sens}}) \\ \sin(\theta + \theta_{k,\text{sens}}) \end{pmatrix}$$

Here $(x_{k,\text{sens}}, y_{k,\text{sens}})$ denotes the sensor's mounting offset in the robot body frame, and $\theta_{k,\text{sens}}$ is the $k$-th beam's angle relative to the robot's heading direction.

Once the endpoint is in map coordinates, the likelihood field drops the `short` and `max` components. Here $\text{dist}$ is the Euclidean distance from the beam endpoint to the nearest occupied cell, and each beam's likelihood simplifies to a zero-mean Gaussian over $\text{dist}$ plus a uniform background term (PR Eq. 6.34–6.35):

$$p(z_t^k \mid x_t, m) = z_{\text{hit}} \cdot \mathcal{N}(\text{dist};\, 0,\, \sigma_{\text{hit}}^2) + z_{\text{rand}} \cdot \frac{1}{z_{\max}}$$

Max-range readings ($z_t^k = z_{\max}$) are skipped entirely because projecting a non-return ray to $z_{\max}$ carries no geometric information about obstacle boundaries.

With a precomputed distance table, evaluating the full scan requires only coordinate transforms and array lookups:

**Algorithm: likelihood_field_range_finder_model** (adapted from PR Table 6.3)

```
Input:  z_t = {z_t^1, ..., z_t^K}, x_t = (x, y, θ)^T, m
Output: p(z_t | x_t, m)

1. q ← 1
2. for each k do:
3.     if z_t^k == z_max: continue   // skip max-range readings
4.     // transform beam endpoint to global coordinates
5.     x_ep ← x + x_{k,sens}·cos(θ) - y_{k,sens}·sin(θ) + z_t^k · cos(θ + θ_{k,sens})
6.     y_ep ← y + y_{k,sens}·cos(θ) + x_{k,sens}·sin(θ) + z_t^k · sin(θ + θ_{k,sens})
7.     // distance to nearest obstacle (lookup from precomputed distance transform table)
8.     dist ← nearest_obstacle_distance(x_ep, y_ep, m)
9.     q ← q * (z_hit · N(dist; 0, σ_hit²) + z_rand / z_max)
10. return q
```

For any static map, the distance transform table can be precomputed once (matching the positive half of a Signed Distance Field, SDF) so every $\text{dist}$ query runs in $O(1)$ time. Combined with spatial smoothness, that speed makes the likelihood field ideal for gradient-based scan matching.

That simplicity comes with clear trade-offs. Because the likelihood field has no `short` component, it does not explicitly explain dynamic obstacles. Moreover, because it checks only the endpoint rather than the ray path leading to it, a beam passing straight through an occupied wall incurs zero penalty, letting the model effectively "see through walls" while also ignoring map uncertainty.

Even so, speed and pose continuity make the likelihood field the default choice in 2D LiDAR indoor navigation packages like AMCL. In 3D LiDAR and RGB-D pipelines, iterative point-cloud registration methods such as ICP and NDT have largely taken over that scan-matching role; see Ch.13 §13.2.3 for registration algorithms and Ch.14 §14.7 for localization filters.

### 2.7.6 Correlation-Based Model (Map Matching)

The correlation-based model is the most heuristic of the four families. Rather than scoring individual beams, it rasterizes recent scans into a small local grid $m_{\text{local}}$ and compares its occupancy values against the global map $m$ at candidate pose $x_t$ using the Pearson normalized correlation coefficient $\rho$. PR §6.5 clips negative correlations at zero to form a pseudo-likelihood:

$$p(m_{\text{local}} \mid x_t, m) = \max\{\rho(m_{\text{local}}, m \mid x_t),\ 0\}$$

Computing $\rho$ across overlapping grid cells is fast and easy to implement, which suits coarse loop-closure search. Its limitation is purely theoretical: $\rho$ is simply normalized and clipped below zero rather than derived from sensor physics. It therefore does not produce a valid probability density and is best treated as a fast similarity score rather than a calibrated Bayesian likelihood.

### 2.7.7 Feature-Based Measurement — Landmark Model

Instead of processing hundreds of raw laser returns or millions of pixels, the **landmark model** extracts compact features $f(z_t)$ such as corners, line intersections, or visual keypoints and matches them against a feature-based map. Inference over a handful of landmarks is far cheaper computationally and avoids dense grid storage.

Feature extraction depends on the sensor modality, connecting back to §2.1.1 on visual texture and §2.6 on VIO and visual SLAM. Range scans yield line segments, corners, or local distance minima, whereas cameras yield edges, corners, or SIFT and ORB descriptors. Each detected landmark observation is represented as a triple $(r, \phi, s)$: range $r$, bearing $\phi$, and an optional signature $s$ (such as an ID, color, or descriptor).

Suppose the $j$-th landmark in the map sits at $(m_{j,x}, m_{j,y})$ with signature $s_j$. When the robot stands at pose $x_t = (x, y, \theta)^T$, geometry dictates the predicted range and bearing, and PR Eq. 6.41 models the noisy measurement as that prediction corrupted by independent zero-mean Gaussian noise $\varepsilon_{\sigma^2}$ with variance $\sigma^2$ on each channel:

$$\begin{pmatrix} r_t^i \\ \phi_t^i \\ s_t^i \end{pmatrix} = \begin{pmatrix} \sqrt{(m_{j,x} - x)^2 + (m_{j,y} - y)^2} \\ \operatorname{atan2}(m_{j,y} - y,\, m_{j,x} - x) - \theta \\ s_j \end{pmatrix} + \begin{pmatrix} \varepsilon_{\sigma_r^2} \\ \varepsilon_{\sigma_\phi^2} \\ \varepsilon_{\sigma_s^2} \end{pmatrix}$$

Adding Gaussian noise $\varepsilon_{\sigma_\phi^2}$ directly to the bearing can wrap awkwardly near $\pm\pi$; practical implementations normalize angular residuals into $[-\pi, \pi]$ or use circular distributions such as the von Mises distribution.

When the correspondence $c_t^i = j$ (indicating that the $i$-th feature corresponds to the $j$-th landmark) is known, the observation likelihood simplifies to the product of three one-dimensional Gaussians:

**Algorithm: landmark_model_known_correspondence** (adapted from PR Table 6.4)

```
Input:  f_t^i = (r_t^i, φ_t^i, s_t^i)^T, correspondence c_t^i = j,
        x_t = (x, y, θ)^T, m
Output: p(f_t^i | c_t^i = j, x_t, m)

1. j ← c_t^i
2. r̂ ← sqrt((m_{j,x} - x)² + (m_{j,y} - y)²)
3. φ̂ ← atan2(m_{j,y} - y, m_{j,x} - x) - θ
4. q ← prob(r_t^i - r̂, σ_r²)
       * prob(φ_t^i - φ̂, σ_φ²)
       * prob(s_t^i - s_j, σ_s²)
5. return q
   // prob(a, σ²) = N(a; 0, σ²) — zero-mean Gaussian density
```

Under conditional independence across detected features (PR Eq. 6.40), the full-scan likelihood is again the product $\prod_i$ over all matched landmarks.

**Reverse direction — pose sampling** (condensed from PR Table 6.5): the same geometric relation can also run backward to sample candidate robot poses from a single landmark observation. Because one $(r, \phi)$ pair supplies only two scalar constraints in a 3-DoF planar pose space $(x, y, \theta)$, one degree of freedom remains free as an angle $\hat{\gamma} \sim U(0, 2\pi)$. Compatible positions form a circle of radius $r$ around the landmark in the 2D $(x, y)$ plane, and as $\theta$ varies with $\hat{\gamma}$ in 3D $(x, y, \theta)$ pose space, those poses unfold into a spiral. Under range and bearing noise, that circle smears into an annular "donut" of plausible robot positions, explaining geometrically why observing a single landmark alone cannot uniquely localize a robot without additional landmarks or motion constraints.

<!-- DEMO: landmark_donut.html -->

Visual SLAM uses the same residual structure when it minimizes pixel reprojection error $\| \pi(K[R|t]\, X_w) - u \|^2_\Sigma$: predict an observation from the current pose and 3D point, then compare it against the measured pixel. That structural parallel does not make pixel reprojection and range-bearing sensing identical models, however. In visual SLAM, ORB or SIFT descriptors typically drive discrete data association rather than entering the likelihood as a continuous Gaussian signature term.

Fiducial tags like AprilTag or ArUco sharply cut correspondence ambiguity by encoding explicit marker IDs. Even so, localization pipelines must still guard against missed detections and misread IDs caused by motion blur or poor lighting.

### 2.7.8 Practical Summary: Choosing a Model

Comparing the four measurement model families side by side highlights the trade-offs between physical fidelity, runtime speed, and smoothness. Exact performance always depends on sensor rate, map resolution, and implementation:

| Model | Accuracy | Speed | Differentiable | Primary use |
|------|--------|-----------|------------|-----------|
| Beam model | High | Slow (ray casting) | Low (discontinuous) | MCL high-fidelity, diagnostics |
| Likelihood field | Medium | Fast (DT lookup) | High | AMCL default, gradient matching |
| Correlation-based | Low | Very fast | Low | Loop closure detection |
| Landmark model | High (feature-dependent) | Fast (low-dimensional) | High | Visual SLAM, fiducial |

Across all dense scan models, overconfidence remains a common failure mode. When conditional independence breaks down across correlated adjacent rays, $p(z_t \mid x_t, m)$ spikes too sharply around a single pose hypothesis. Tempering the likelihood as $p(z_t \mid x_t, m)^{\alpha}$ ($\alpha < 1$), as noted in §2.7.4, softens each scan's weight, and beam subsampling reduces correlation further. Modeling spatial correlation explicitly or adopting robust loss functions are complementary fixes, while $\alpha$ should always be tuned on validation data rather than treated as a universal constant.

### 2.7.9 Measurement Models in Modern Systems

These classical measurement models continue to operate in modern robotics software stacks. Scan matchers and visual SLAM systems share the core principle of minimizing residuals between predicted and observed measurements, while adapting objective functions and map representations to each application.

In the [Nav2 AMCL documentation](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/others/configuring_amcl/) for ROS2's standard 2D localization package, the `laser_model_type` setting selects among `beam`, `likelihood_field`, and `likelihood_field_prob`, defaulting to `likelihood_field`. It also provides the `max_beams` parameter for the beam subsampling discussed earlier, along with `beam_skip_*` options in `likelihood_field_prob` mode to skip dynamic-obstacle beams that do not match the vast majority of particles.

Other LiDAR systems choose matching objectives tailored to their map representations. Cartographer pairs correlative scan matching on probability grids with nonlinear optimization, while `hdl_localization` registers 3D point clouds via Normal Distributions Transform (`NDT_OMP` or `NDT_CUDA`). Neither implements a likelihood-field distance transform directly, though NDT's Gaussian voxel approximation plays a functionally analogous role as a smooth 3D field.

The range-bearing model (PR Eq. 6.41), camera reprojection residuals, and dense bundle adjustment in deep-learning systems such as DROID-SLAM share the same backbone: each predicts sensor observations from pose and scene structure to form residuals. They differ mainly in observation space, data association, noise assumptions, and optimization variables.

These measurement models also return as core building blocks in later chapters. In Ch.14 §14.7.6, `beam_range_finder_model` or the likelihood field plugs directly into `measurement_model` inside the MCL pseudocode. In §14.7B, occupancy grid mapping uses `inverse_sensor_model` in the opposite direction to update cell occupancy probabilities from sensor measurements.

---

That completes the physics and probabilistic measurement models for cameras, LiDAR, IMUs, GNSS, and radar. When bringing up a sensor in the field for the first time, however, hardware connection problems often appear before code or math issues.

> **⚠ Sensor connection check**: When a sensor stops publishing data, check physical cables, IP/subnet settings, power rails, and USB bandwidth alongside software drivers. System tools like `dmesg`, `lsusb`, and `ping` quickly reveal whether the fault lies at the hardware or driver layer.

> **Technical Timeline: sensor technology**
> - **~2010**: 2D LiDAR and standard frame cameras anchored most mobile-robot research, while real-time stereo range remained constrained by onboard compute.
> - **2010s**: RGB-D cameras such as Kinect (2010) and compact multi-beam 3D LiDARs became widespread, while camera–IMU VIO entered robotics and AR products.
> - **Late 2010s to early 2020s**: Non-repetitive prism scanners, MEMS mirrors, and flash architectures appeared under the umbrella of `solid-state LiDAR`, alongside growing research in event cameras and automotive imaging radar. Price and performance varied widely across tiers.
> - **2020s**: Spinning and solid-state LiDARs are chosen according to field of view, range, resolution, motion distortion, and cost, while event cameras and Doppler radar serve high-speed, HDR, and adverse-weather regimes.
> - **Design implication**: Changing a sensor's scan pattern or timestamp layout alters core assumptions in motion deskewing, extrinsic calibration, and data association. Always inspect actual sampling geometry and noise statistics when switching sensors.

Cameras, LiDAR, IMUs, GNSS, and radar capture the physical world through different signals and produce distinct error distributions. Transforming beam endpoints from the robot frame to the global frame already relies on rotation matrices, while modeling sensor noise and error propagation builds on Gaussian distributions, expectations, and gradient-based optimization. Ch.3 covers the mathematical foundations behind those operations: linear algebra and Lie groups ($SO(3), SE(3)$) for 3D rotations and transformations, probability and Bayesian estimation for uncertainty, and calculus and optimization for solving estimation problems.
