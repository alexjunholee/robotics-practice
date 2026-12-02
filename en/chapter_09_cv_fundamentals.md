# Ch.9 — Computer Vision Fundamentals

Cameras give robots their richest view of the world, yet an image straight from the sensor is just a massive grid of numbers. Computer vision extracts information a robot can use directly from this raw pixel array: contours, keypoints, camera motion, and 3D geometry. Today, deep learning models are widely used for perception. Still, when SLAM suddenly loses tracking or a robot arm misses an object, basic image processing and camera geometry are what tell preprocessing noise apart from lens distortion or mismatched correspondences.

---

## 9.1 Image Processing

Raw images captured by a camera contain sensor thermal noise, lighting variations, and unwanted background texture. Suppressing noise through filtering and cleaning up contours and regions with edge detection and morphological operations makes it much easier to tell whether a downstream pipeline failure stems from input preprocessing or from limits of the algorithm itself.

### 9.1.1 Introduction to OpenCV

OpenCV (Open Source Computer Vision Library) is a de facto standard open-source library in robotics and computer vision. Its core operations are implemented in fast C++, with solid Python bindings, and it covers practical tasks from image I/O and filtering to feature extraction, camera calibration, and geometric computation.

First, install both the base package and the extra modules (`contrib`) with `pip`:

```bash
pip install opencv-python opencv-contrib-python
```

The snippet below illustrates the minimal OpenCV workflow for loading an image from disk, converting it to grayscale, and displaying it in a window:

```python
import cv2
import numpy as np

# Read an image
img = cv2.imread('image.jpg')

# Convert to grayscale
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

# Display the image
cv2.imshow('Image', img)
cv2.waitKey(0)
cv2.destroyAllWindows()
```

OpenCV stores color channels in BGR order rather than RGB. Passing an image directly to a library that expects RGB, such as Matplotlib or a deep learning framework, swaps blue and red. Convert the channel order first with `cv2.cvtColor(img, cv2.COLOR_BGR2RGB)` before passing the image along.

> **Further reading**
> - [OpenCV official tutorials](https://docs.opencv.org/4.x/d9/df8/tutorial_root.html) — Well-organized Python and C++ walkthroughs across core vision modules.
> - [First Principles of Computer Vision](https://www.youtube.com/channel/UCf0WB91t8Ky6AuYcQV0CcLw) — Columbia University Prof. Shree Nayar's channel, explaining image-processing principles intuitively.
> - [Szeliski, "Computer Vision: Algorithms and Applications"](https://szeliski.org/Book/) — Free PDF of the standard computer vision reference textbook.
> - [Stanford CS131 — Computer Vision: Foundations and Applications](http://vision.stanford.edu/teaching/cs131_fall1415/schedule.html) — More introductory than CS231n; a practical starting point if you want to build up from image processing.

### 9.1.2 Filtering

Image filtering suppresses unwanted noise while preserving meaningful signal. Because operations that measure pixel intensity changes, such as edge detection and segmentation, are sensitive even to small high-frequency noise, images are first smoothed with a blur filter before those operations run.

OpenCV offers linear Gaussian smoothing for general noise reduction and nonlinear median filtering, which is particularly effective against salt-and-pepper noise without washing out sharp boundaries:

```python
# Gaussian Blur
blurred = cv2.GaussianBlur(img, (5, 5), 0)

# Median Blur (effective for noise removal)
median = cv2.medianBlur(img, 5)
```

After suppressing noise, the next step is extracting edges where brightness changes abruptly. The Sobel operator computes horizontal and vertical intensity gradients separately. The Canny detector then applies non-maximum suppression and hysteresis thresholding to those gradients to extract crisp, 1-pixel-wide contours:

```python
# Canny Edge Detection
edges = cv2.Canny(gray, threshold1=50, threshold2=150)

# Sobel Operator
sobel_x = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
sobel_y = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3)
```

Edge maps highlight object contours and sharp illumination transitions, yet Canny output depends heavily on `threshold1` and `threshold2`. Raising the thresholds too high breaks faint boundaries, while setting them too low picks up background texture as edges. Adjust both values on real camera frames to balance missed contours against residual noise.

> **Further reading**
> - [First Principles of Computer Vision — Edge Detection](https://www.youtube.com/playlist?list=PL2zRqk16wsdoCCLpouGuRbcJFBVVJlvgr) — Visual explanation of the mathematics behind edge detection.
> - [OpenCV filtering tutorial](https://docs.opencv.org/4.x/d4/d13/tutorial_py_filtering.html) — Hands-on code examples for smoothing kernels.

> **Exercise**: [Canny Edge Detection](https://alexjunholee.github.io/robotics-practice/app.html#canny_edge)
> Adjust the Canny edge detector's thresholds in real time and observe how the extracted contours respond.

> **Exercise**: [Convolution Visualization](https://alexjunholee.github.io/robotics-practice/app.html#convolution)
> Apply different convolution kernels to an image to build intuition for how linear spatial filtering works.

### 9.1.3 Morphology

After thresholding or segmentation produces a binary mask, isolated white specks in the background and small black holes inside objects often remain. Morphological operations sweep a small structuring element (`kernel`) across the binary mask to remove noise and bridge broken regions. Two primitives, erosion and dilation, and two compound filters built from them, opening and closing, form the core operations:

```python
kernel = np.ones((5, 5), np.uint8)

# Erosion
eroded = cv2.erode(binary_img, kernel, iterations=1)

# Dilation
dilated = cv2.dilate(binary_img, kernel, iterations=1)

# Opening (erosion -> dilation): removes noise
opening = cv2.morphologyEx(binary_img, cv2.MORPH_OPEN, kernel)

# Closing (dilation -> erosion): fills holes
closing = cv2.morphologyEx(binary_img, cv2.MORPH_CLOSE, kernel)
```

Applying erosion or dilation alone shrinks or expands the entire object, so practical pipelines pair them in sequence. Opening applies erosion followed by dilation, stripping away small foreground specks and thin protrusions while preserving the approximate size of larger objects. Closing reverses the order, applying dilation first to fill small holes and narrow gaps inside a region and then erosion to restore its outer boundary size.

> **Further reading**
> - [OpenCV Morphological Operations](https://docs.opencv.org/4.x/d9/d61/tutorial_py_morphological_ops.html) — Illustrated guide to erosion, dilation, opening, and closing.
> - [First Principles of Computer Vision — Binary Image Processing](https://www.youtube.com/watch?v=IcBzsP-fvPo) — Principles of binary region analysis and morphology.

---

## 9.2 Camera Model

Whereas filtering and morphological operations refine pixels on the 2D image plane, understanding 3D space requires modeling how 3D points project onto 2D image coordinates. Whether for SLAM or 3D reconstruction, a robot must first establish a camera model: the mathematical rules that map a 3D point onto a pixel.

### 9.2.1 Pinhole Model

The **pinhole model** is an idealized camera model without a lens that projects 3D points onto a 2D image plane through a tiny aperture. When light from a 3D point `(X, Y, Z)` passes through the pinhole onto the image plane, dividing by the depth `Z` under perspective projection yields normalized coordinates `(X/Z, Y/Z)`. Multiplying by the focal length and adding the image-origin offset then produces the pixel coordinates `(u, v)`:

```
[u]   [f_x  0   c_x] [X/Z]
[v] = [0   f_y  c_y] [Y/Z]
[1]   [0    0    1 ] [ 1 ]
```

Here `(X, Y, Z)` is a 3D point in the camera coordinate frame centered at the camera. The parameters in this projection equation split into two groups, reflecting the camera's internal properties and its pose in space:

- **Intrinsic Parameters**: grouped into the 3×3 matrix `K` and determined by the lens and sensor. `f_x` and `f_y` are the focal lengths in pixel units. `c_x` and `c_y` mark the principal point where the optical axis meets the image plane, which can differ from the exact image center due to sensor assembly tolerances.
- **Extrinsic Parameters**: represented as the pair `[R|t]` of a 3×3 rotation matrix `R` and a 3×1 translation vector `t`. It defines the rigid-body transform from the world coordinate frame to the camera coordinate frame (World -> Camera).

In short, `[R|t]` specifies where in the world the camera sits and which way it faces, while `K` determines how its lens and sensor gather light onto the pixel grid. Applying both transforms together with perspective division maps any 3D point accurately to a 2D pixel location.

> **Further reading**
> - [Stanford CS231A — Camera Models](https://web.stanford.edu/class/cs231a/) — Core lecture notes on geometric computer vision.
> - [First Principles of CV — Camera and Imaging](https://www.youtube.com/playlist?list=PL2zRqk16wsdoYzrWStQ2SQHXXS2K6ofd4) — Step-by-step progression from ideal pinholes to physical lenses.
> - [Szeliski Ch.2 — Image Formation](https://szeliski.org/Book/) — Mathematical foundations of image projection.
> - [Jinyong Jeong blog — Camera Models and Distortion (Perspective, Fisheye, Omni)](https://jinyongjeong.github.io/2020/06/15/Camera_and_distortion_model/) — Detailed comparison of Perspective, Equidistant, and Omni camera models.
> - [Jinyong Jeong blog — OpenCV Camera model notes](https://jinyongjeong.github.io/2020/06/19/SLAM-Opencv-Camera-model-%EC%A0%95%EB%A6%AC/) — Notes on OpenCV's pinhole and fisheye implementations.

> **Exercise**: [Camera Projection](https://alexjunholee.github.io/robotics-practice/app.html#camera_projection)
> Interactively adjust intrinsic and extrinsic parameters to see how a 3D point projects onto a 2D image plane.

### 9.2.2 Distortion Models

Real cameras do not behave like ideal pinholes; instead of a tiny aperture, they contain multiple glass lens elements. As light refracts through curved glass elements, especially in wide-angle or fisheye optics, straight lines in the physical world bow into curves toward the edges of the image. Feeding distorted images into a pure pinhole pipeline skews SLAM trajectories and warps reconstructed 3D maps.

Lens distortion is commonly decomposed into two geometric effects:

- **Radial distortion**: grows stronger with distance from the image center and is modeled by coefficients `k1, k2, k3`. When `k1 < 0`, straight lines bow outward in **barrel distortion**, a pattern common in wide-angle lenses. When `k1 > 0`, they pinch inward in **pincushion distortion**.
- **Tangential distortion**: arises when the lens assembly is not perfectly parallel to the sensor plane and is modeled by `p1, p2`. Although usually smaller than radial distortion, it is estimated and corrected alongside it in low-cost modules with loose mechanical alignment tolerances.

Correcting distortion in OpenCV takes only a few lines of code, though the choice of API strongly affects speed in real-time robot pipelines. Calling `cv2.undistort()` recomputes the polynomial warp on every frame. When camera parameters are fixed, precomputing a remap table once at initialization and reusing pixels with `cv2.remap()` saves substantial CPU time:

```python
# Simple correction (computed per frame - slow)
undistorted = cv2.undistort(distorted, K, dist_coeffs)

# Precompute correction maps and reuse (a common SLAM pipeline pattern)
map1, map2 = cv2.initUndistortRectifyMap(K, dist_coeffs, None, K, (w, h), cv2.CV_32FC1)
undistorted = cv2.remap(distorted, map1, map2, cv2.INTER_LINEAR)
```

**Fisheye lenses**, whose field of view approaches 180 degrees, cannot be well approximated by a standard low-order radial-tangential pinhole model. Fisheye models express image-plane distance using the light's incidence angle θ rather than a straight-line tangent; for instance, the equidistant model follows `r = f·θ`. OpenCV provides a dedicated `cv2.fisheye` module for this family, and choosing a model comes down to comparing the lens's actual projection behavior and held-out reprojection residuals.

(See: [Dark Programmer — Camera distortion correction](https://darkpgmr.tistory.com/31), [Jinyong Jeong blog — Camera Models and Distortion](https://jinyongjeong.github.io/2020/06/15/Camera_and_distortion_model/))

> **Further reading**
> - [OpenCV Camera Calibration and 3D Reconstruction](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) — Reference documentation with the exact distortion model equations.
> - [First Principles of CV — Lens Related Issues](https://www.youtube.com/watch?v=hzOeqCb2Fg4) — Physical intuition for optical aberrations and lens distortion.

> **Exercise**: [Lens Distortion Visualization](https://alexjunholee.github.io/robotics-practice/app.html#lens_distortion)
> Vary radial and tangential distortion coefficients interactively and observe how the image grid deforms.

### 9.2.3 Calibration

Even with a camera model and distortion equations in place, 3D calculations cannot proceed without knowing the actual values of `K` and the distortion coefficients for the camera on the bench. Calibration estimates these unknown intrinsic and extrinsic parameters from captured images. If those parameters are off, downstream SLAM, stereo depth estimation, and hand-eye calibration (estimating the transform between a robot hand and camera) all degrade in sequence.

**Camera calibration** estimates these parameters by observing a checkerboard of known grid size from diverse viewpoints, collecting dozens or hundreds of 3D-to-2D corner correspondences, and optimizing the parameters to minimize reprojection error:

```python
# Detect checkerboard corners
ret, corners = cv2.findChessboardCorners(gray, (9, 6), None)

# Refine corners
corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

# Calibration
ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(
    object_points, image_points, gray.shape[::-1], None, None
)
```

From these 3D-2D pairs, the solver jointly estimates three parameter groups:

1. **Intrinsic parameters (`f_x, f_y, c_x, c_y`)**: focal length and principal point. Recalibrate whenever focus, zoom, resolution, cropping, operating temperature, or mechanical mounting changes.
2. **Distortion coefficients (`k1, k2, p1, p2, k3`)**: coefficients approximating lens and assembly distortion under the chosen projection model.
3. **Extrinsic parameters (`R, t`)**: the camera pose relative to the checkerboard coordinate frame at each view. Although produced as an intermediate byproduct of single-camera calibration, these poses are used directly in workflows such as hand-eye calibration.

Judge a calibration dataset by parameter observability rather than raw image count. Instead of taking dozens of shots from a similar angle, cover both the image center and all four corners with the target while varying distance and multi-axis tilt so that distortion coefficients and focal length do not couple.

The exact number of views needed depends on parameter uncertainty, numerical conditioning, and corner-detection quality. Because the expected range of reprojection error also varies with resolution, lens model, target, and corner detector, set acceptance criteria separately for each camera. During validation, inspect per-image residuals, spatial error across the frame, and held-out view error rather than relying on a single global RMS number. Before discarding a high-residual frame, inspect it for motion blur, glare, or corner misdetection, and compare parameter stability and held-out error before and after exclusion.

(See: [Dark Programmer — Camera calibration](https://darkpgmr.tistory.com/32))

When calibrating multiple cameras or a coupled camera and inertial measurement unit (IMU) rig rather than a single camera, the ROS-based **Kalibr** tool is a standard choice. Although it also supports checkerboards and circle grids, Kalibr recommends AprilGrid (a grid of AprilTags) for stable tracking. It jointly estimates spatial extrinsics between sensors along with fine time offsets between the camera and IMU.

> **Further reading**
> - [OpenCV camera calibration tutorial](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html) — Step-by-step checkerboard calibration walkthrough.
> - [Kalibr official Wiki](https://github.com/ethz-asl/kalibr/wiki) — Documentation for the widely used camera-IMU calibration suite.
> - [Zhang, "A Flexible New Technique for Camera Calibration" (2000)](https://www.microsoft.com/en-us/research/publication/a-flexible-new-technique-for-camera-calibration/) — Planar-target calibration paper behind OpenCV's implementation.
> - [Tangram Vision Blog](https://www.tangramvision.com/blog) — Practical engineering articles on camera calibration and multi-sensor fusion.

---

## 9.3 Features

Once a single camera's 3D-to-2D projection is modeled, a moving robot must link consecutive images together. To compute camera motion in SLAM or Visual Odometry, the system must determine which pixel in the next frame corresponds to the same physical 3D point. Distinctive points selected across the image are **keypoints**, and the numerical vectors summarizing their surrounding intensity patches for comparison are **descriptors**.

### 9.3.1 Keypoint Detection

A keypoint detector needs to find the same corners or patterns repeatedly even when the image rotates or the camera moves closer and farther, changing object scale:

- **Harris Corner**: a classical detector that finds corners where intensity changes sharply in all directions. It is computationally heavier and sensitive to scale changes.
- **FAST (Features from Accelerated Segment Test)**: checks only a few pixels on a circular ring around each candidate pixel to test whether it is a corner, making it very fast for real-time systems. However, it is not scale-invariant.
- **ORB (Oriented FAST and Rotated BRIEF)**: pairs a FAST detector with orientation estimation and a rotated BRIEF descriptor. Because it is patent-free and achieves strong real-time performance, it is widely used in real-time SLAM systems such as the ORB-SLAM family.
- **SIFT (Scale-Invariant Feature Transform)**: uses image pyramids and orientation histograms to achieve strong scale and rotation invariance with high repeatability, at the cost of higher computational expense. Lowe first introduced it at ICCV 1999 and consolidated it in an IJCV 2004 paper, and both SURF and ORB use SIFT as their comparison baseline. Although patent US6711293 once restricted commercial use, it expired in March 2020, and SIFT moved into OpenCV's main module starting with OpenCV 4.4.0.
- **SuperPoint (deep learning)**: a neural network approach trained via self-supervised learning to extract both keypoints and descriptors together. It achieves high repeatability and accuracy, though it requires GPU resources to run in real time.

> **Further reading**
> - [Lowe, "Distinctive Image Features from Scale-Invariant Keypoints" (2004)](https://www.cs.ubc.ca/~lowe/papers/ijcv04.pdf) — The original SIFT paper.
> - [Rublee et al., "ORB: An efficient alternative to SIFT or SURF" (2011)](https://ieeexplore.ieee.org/document/6126544) — The original ORB paper.
> - [First Principles of CV — Feature Detection](https://www.youtube.com/playlist?list=PL2zRqk16wsdqXEMpHrc4Qnb5rA1Cylrhx) — Visual explanation of keypoint detection principles.
> - [DeTone et al., "SuperPoint: Self-Supervised Interest Point Detection and Description" (2018)](https://arxiv.org/abs/1712.07629) — Self-supervised keypoint detection and description paper.
> - [Dark Programmer — Image keypoint extraction methods](https://darkpgmr.tistory.com/131) — Comparative overview of SIFT, HOG, Haar, Ferns, LBP, MCT, and related descriptors.

### 9.3.2 Descriptor

Whereas a keypoint specifies *where* in the image to pay attention, a **descriptor** encodes *what* the surrounding region looks like as a numerical vector. Finding the same physical point across two images ultimately comes down to comparing distances between these vectors.

- **BRIEF (Binary Robust Independent Elementary Features)**: a binary descriptor that packs pairwise intensity comparisons around a keypoint into a bit string of `0`s and `1`s. It matches very quickly via Hamming distance, though it lacks rotation invariance because it does not align patch orientation.
- **ORB Descriptor**: incorporates the keypoint's dominant orientation into BRIEF to form a 256-bit binary vector.

The main reason binary descriptors are widely used in embedded robotics is matching speed. Because the distance between two vectors is computed via bitwise XOR operations (Hamming distance) rather than floating-point Euclidean distance, matching is much faster than with floating-point descriptors such as SIFT. On resource-constrained onboard computers, that difference determines the frame rate of the entire pipeline.

- **SuperGlue (deep learning)**: uses a Graph Neural Network to reason jointly over the keypoints of both images, holding up well on repetitive patterns and low-texture surfaces. A lighter successor, LightGlue, has also been introduced (see §9.8 for details).

> **Further reading**
> - [Sarlin et al., "SuperGlue: Learning Feature Matching with Graph Neural Networks" (2020)](https://arxiv.org/abs/1911.11763) — The original SuperGlue paper.

### 9.3.3 Feature Matching

Real images contain many similar-looking corners, so pairing descriptors solely by nearest neighbor lets numerous false matches slip in. When `tracking lost` occurs in SLAM, displaying the raw matches makes it immediately clear whether tracking broke because too few correspondences existed or because false matches threw off the pose.

The example below extracts ORB features from two images, matches them with Brute-Force matching, and filters ambiguous matches with Lowe's ratio test:

```python
# Extract ORB keypoints and descriptors
orb = cv2.ORB_create()
kp1, des1 = orb.detectAndCompute(img1, None)
kp2, des2 = orb.detectAndCompute(img2, None)

# BFMatcher (Brute-Force)
bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
matches = bf.match(des1, des2)

# Ratio Test (Lowe's ratio)
bf = cv2.BFMatcher(cv2.NORM_HAMMING)
matches = bf.knnMatch(des1, des2, k=2)
good = [p[0] for p in matches if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]
```

The idea behind Lowe's ratio test is straightforward. When `knnMatch(..., k=2)` returns the two closest candidates, a ratio between the best and second-best distances above the threshold points to an ambiguous match on repetitive textures, so discard the pair. Lowe's original 2004 paper rejected matches with a ratio above `0.8`, whereas the code above uses a slightly stricter `0.75`; in practice, tune this threshold between `0.6` and `0.8` based on the data.

> **Further reading**
> - [OpenCV Feature Matching](https://docs.opencv.org/4.x/dc/dc3/tutorial_py_matcher.html) — Code examples for `BFMatcher`, `FLANN`, and the ratio test.
> - [Computerphile — SIFT Features](https://www.youtube.com/watch?v=ram-jbLJjFg) — Intuitive walkthrough of feature extraction and matching.

> **Exercise**: [Feature Matching](https://alexjunholee.github.io/robotics-practice/app.html#feature_matching)
> Test feature matching between two views interactively and observe how Lowe's ratio test filters ambiguous correspondences.

---

## 9.4 Epipolar Geometry

Once reliable 2D correspondence pairs are established between two frames, they can be used to recover how the camera moved between viewpoints and where each point lies in 3D space. **Epipolar geometry** describes the geometric constraints linking two camera viewpoints. It forms the backbone of Visual Odometry and Structure from Motion (SfM), which jointly estimates 3D structure and camera poses from multiple images. Solving the equations relies on SVD and eigendecomposition.

### 9.4.1 Essential Matrix (E)

The 3D point corresponding to a pixel `x1` in the first camera image lies somewhere along the ray extending from that camera's center. Projecting this ray into the second camera image forms a line (the epipolar line), and the matching point `x2` in the second image must lie on that line. For a calibrated camera pair, the 3×3 **essential matrix (`E`)** summarizes this coplanarity condition using the relative rotation `R` and translation `t`:

```
x2^T E x1 = 0
```

- `x1`, `x2`: image coordinates normalized by the intrinsic parameters `K`
- `E = [t]_× R`: product of the skew-symmetric matrix of `t` and the rotation `R`
- `R`, `t`: rotation and translation taking a point from camera 1's coordinate frame to camera 2's coordinate frame (`X2 = R X1 + t`)

Estimating `E` uses the 5-point algorithm from at least five correspondence pairs, always paired with RANSAC in practice to reject outliers. Decomposing `E` into `R` and `t` yields four candidate pairs, and choosing the pair whose triangulated points lie in front of both cameras (positive depth) determines the relative rotation and translation direction. However, because a monocular camera yields only the direction of `t` rather than its metric distance, monocular Visual Odometry requires an external scale cue to recover absolute units.

> **Exercise**: [Epipolar Geometry Visualization](https://alexjunholee.github.io/robotics-practice/app.html#epipolar)
> Explore epipolar lines and epipoles across two viewpoints interactively to build geometric intuition for the essential and fundamental matrices.

### 9.4.2 Fundamental Matrix (F)

If the camera intrinsic matrix `K` is unknown, pixel coordinates `p1` and `p2` must be used directly instead of normalized coordinates `x1` and `x2`. In that case, the **fundamental matrix (`F`)** encodes the epipolar constraint between an uncalibrated camera pair:

```
p2^T F p1 = 0
```

- `p1`, `p2`: pixel coordinates
- `F = K2^(-T) E K1^(-1)`

`F` is typically estimated linearly using the 8-point algorithm with eight or more correspondence pairs, and because the matrix has seven degrees of freedom, the minimal 7-point algorithm (`cv2.FM_7POINT`) is also used. Since `F` applies directly to pixel coordinates while `E` applies to coordinates normalized by `K`, use `E` once the cameras are calibrated and `F` when working with images from an uncalibrated camera.

### 9.4.3 Triangulation

Once the relative pose `[R|t]` is recovered and the spatial relationship between the two cameras is fixed, 3D coordinates can be computed back from matched 2D pixel pairs. **Triangulation** recovers each 3D point by finding where the viewing rays from the two viewpoints intersect (or pass closest to each other in 3D space).

```python
# OpenCV triangulation
points_4d = cv2.triangulatePoints(P1, P2, pts1, pts2)
points_3d = points_4d[:3] / points_4d[3]  # Homogeneous -> Cartesian
```

`cv2.triangulatePoints` returns homogeneous coordinates, so dividing by the last element `points_4d[3]` converts them into standard 3D Cartesian coordinates (`points_3d`). Setting the **baseline**, or the distance between the two cameras, involves a clear trade-off. If the baseline is too narrow, the two rays intersect almost in parallel and a few pixels of error cause large depth spikes. If it is too wide, the large viewpoint difference makes it hard to find the same keypoints in both images.

> **Further reading**
> - [Stanford CS231A — Epipolar Geometry](https://web.stanford.edu/class/cs231a/) — Lecture notes with clear derivations of `E`, `F`, and triangulation.
> - [Hartley & Zisserman, "Multiple View Geometry in Computer Vision"](https://www.robots.ox.ac.uk/~vgg/hzbook/) — Textbook on multi-view geometry.
> - [First Principles of CV — Stereo Vision](https://www.youtube.com/playlist?list=PL2zRqk16wsdoYzrWStQ2SQHXXS2K6ofd4) — Visual walkthrough of stereo and epipolar geometry.
> - [Dark Programmer — Image Geometry series (7 parts: coordinate frames to Epipolar)](https://darkpgmr.tistory.com/77) — A systematic Korean-language series spanning coordinate frames, homogeneous coordinates, 2D/3D transforms, homography, imaging, and epipolar geometry.

> **Exercise**: [Homography Visualization](https://alexjunholee.github.io/robotics-practice/app.html#homography)
> Manipulate a planar homography interactively and see how four point correspondences determine a projective transformation.

---

## 9.5 Optical Flow

Feature matching pairs sparse keypoints across two images even when the viewpoint changes noticeably. By contrast, **optical flow** directly tracks where pixel intensity patterns move from the previous frame in a short-interval video stream without extracting and comparing descriptors every time. It is frequently used for frame-to-frame tracking in visual odometry and for detecting moving objects.

### 9.5.1 Lucas-Kanade Method

The **Lucas-Kanade** method is a classic **sparse optical flow** algorithm that tracks only selected keypoints. It solves for motion under two assumptions: **brightness constancy**, meaning a physical point keeps the same intensity over a short interval, and **small motion**, meaning inter-frame displacement is small enough for a local Taylor approximation to hold.

```python
# Compute optical flow
p1, status, err = cv2.calcOpticalFlowPyrLK(
    prev_gray, curr_gray, p0, None, **lk_params
)
```

In `calcOpticalFlowPyrLK`, `Pyr` stands for **image pyramid**. Even when fast camera rotation produces displacements of dozens of pixels, the motion shrinks to only a few pixels in coarse downsampled pyramid layers. Estimating rough displacement at coarse layers and refining downward to high-resolution layers keeps the small-motion assumption valid even for large displacements.

### 9.5.2 Dense Optical Flow

When a 2D displacement vector field is needed for every pixel in the frame rather than just selected corners, **dense optical flow** is used. It helps separate moving objects from the background across the scene or analyze dense pixel-level motion patterns. Classical Farneback polynomial expansion and the deep-learning model RAFT are representative methods.

```python
# Farneback dense flow
flow = cv2.calcOpticalFlowFarneback(prev_gray, curr_gray, None, 0.5, 3, 15, 3, 5, 1.2, 0)
```

In learned dense optical flow research, **RAFT (Recurrent All-Pairs Field Transforms)** frequently serves as a core comparison baseline. Its 2020 paper introduced an architecture that iteratively updates an all-pairs correlation volume across all pixel pairs, reporting lower optical-flow estimation errors than prior methods on the KITTI and Sintel benchmarks.

> **Further reading**
> - [First Principles of CV — Optical Flow](https://www.youtube.com/playlist?list=PL2zRqk16wsdp8KbDfHKvPYNGF2L-zQASc) — Mathematical derivations of optical flow.
> - [Teed & Deng, "RAFT: Recurrent All-Pairs Field Transforms for Optical Flow" (2020)](https://arxiv.org/abs/2003.12039) — The original RAFT paper.
> - [Huang et al., "FlowFormer: A Transformer Architecture for Optical Flow" (ECCV 2022, arXiv:2203.16194)](https://arxiv.org/abs/2203.16194) — Transformer-based dense optical flow.
> - [OpenCV Optical Flow tutorial](https://docs.opencv.org/4.x/d4/dee/tutorial_optical_flow.html) — Complete code examples for Lucas-Kanade and Farneback.

> **Exercise**: [Optical Flow Visualization](https://alexjunholee.github.io/robotics-practice/app.html#optical_flow)
> Compare sparse Lucas-Kanade and dense optical flow interactively and inspect how pixel motion vectors are estimated.

---

## 9.6 Advanced: PnP Problem

While epipolar geometry recovers relative pose and 3D points from two 2D images from scratch, the problem changes once a 3D map already exists. Re-solving from 2D-2D pairs on every incoming frame lets scale drift. Linking previously triangulated 3D map points directly to 2D pixels in the current frame instead yields the camera's absolute position and orientation at once. **Perspective-n-Point (PnP)** is the problem of estimating camera pose (rotation `R` and translation `t`) from these 3D-2D correspondences. Frame-by-frame camera tracking in SLAM and marker-based localization in augmented reality (AR) both rely on this operation as a core engine.

Given `n` 3D-2D correspondences `{(X_i, x_i)}` and known camera intrinsics `K`, PnP solves for the extrinsics `[R|t]` satisfying the perspective projection equation:

$$x_i = K [R | t] X_i$$

Here `x_i` and `X_i` are homogeneous coordinates, and by the nature of the projection equation the two sides match up to an overall scale factor. Depending on the number of correspondences and noise level, two solvers are mainly used:

- **P3P (3-Point Problem)**: a minimal solver requiring just 3 correspondences. Geometrically, 3 points yield up to four candidate solutions, so a 4th point is tested to select the correct one. Because its minimal sample size is small, it pairs well with rejecting outliers inside a RANSAC loop.
- **EPnP (Efficient PnP)**: expresses the `n` 3D points as weighted sums of 4 virtual control points, estimates the control points' coordinates in the camera frame first, and recovers the full pose in `O(n)` time. It is particularly fast when dozens or hundreds of correspondences are available. In the original paper's experiments, EPnP was more accurate than other non-iterative solvers (AD, Clamped DLT) and much faster than the iterative solver (LHM) with only a small accuracy gap. Adding a Gauss-Newton refinement step (`EPnP+GN`) nearly eliminates that remaining gap.

OpenCV exposes both non-iterative solvers and RANSAC-wrapped robust pose estimation through `cv2.solvePnP()` and `cv2.solvePnPRansac()`:

```python
import cv2
import numpy as np

# 3D world coordinates (n x 3)
object_points = np.array([...], dtype=np.float64)
# Corresponding 2D image coordinates (n x 2)
image_points = np.array([...], dtype=np.float64)
# Camera intrinsics
camera_matrix = np.array([[fx, 0, cx],
                          [0, fy, cy],
                          [0,  0,  1]], dtype=np.float64)
dist_coeffs = np.zeros(4)

# EPnP: a non-iterative closed-form solver, so no initial guess is needed
success, rvec, tvec = cv2.solvePnP(
    object_points, image_points, camera_matrix, dist_coeffs,
    flags=cv2.SOLVEPNP_EPNP
)

# RANSAC version - essential when outliers are present
success, rvec, tvec, inliers = cv2.solvePnPRansac(
    object_points, image_points, camera_matrix, dist_coeffs,
    iterationsCount=1000, reprojectionError=3.0
)
```

In a typical Visual SLAM pipeline, PnP sits inside the per-frame tracking loop:
1. Triangulate 3D map points from earlier keyframes.
2. Project those 3D map points into the incoming frame using the predicted camera motion.
3. Match the projected points against newly detected 2D keypoints.
4. Solve PnP over the resulting 3D-2D correspondences to recover the current frame's pose.

Tracking in ORB-SLAM3 largely follows this structure, with an architectural distinction across sensor modes. In monocular mode, creating new map points via keyframe triangulation is handled mainly by the Local Mapping thread. In stereo and RGB-D modes, where depth is immediately available, Tracking can instantiate nearby 3D points whenever a new keyframe is inserted.

#### Practical Tips for solvePnP

`cv2.solvePnP()` returns `rvec` not as a 3×3 rotation matrix, but as a **Rodrigues vector** (axis-angle representation) whose direction is the rotation axis and whose norm is the rotation angle. This is identical to the `so(3)` axis-angle representation in Ch.3 §3.5.2–3.5.3, and `cv2.Rodrigues()` performs the exp/log map conversion directly. Because the returned `(R, tvec)` transforms world coordinates into camera coordinates, invert it to obtain the camera's position in world space:

```python
# rvec -> rotation matrix
R, _ = cv2.Rodrigues(rvec)

# Camera position in world coordinates
camera_position = -R.T @ tvec
```

Keep three practical details in mind when calling `solvePnP`:
- **Coordinate direction**: `solvePnP` returns the world-to-camera transform `(R, tvec)`. To plot the camera's trajectory in the world frame, invert it via `-R.T @ tvec` to recover world coordinates.
- **Minimum points and outliers**: `solvePnP` typically requires at least 4 correspondences. P3P likewise needs a 4th point to disambiguate among up to four candidate solutions. The default `SOLVEPNP_ITERATIVE` solver initializes via DLT, which requires at least 6 points when the 3D points are non-coplanar. In practice, more correspondences improve stability against noise, and whenever mismatched keypoints may be present, use `cv2.solvePnPRansac()` to filter outliers.
- **Solver flags**: pick the solver suited to the problem: `cv2.SOLVEPNP_ITERATIVE` (default, Levenberg-Marquardt (LM) refinement), `cv2.SOLVEPNP_P3P` (using 4 points), or `cv2.SOLVEPNP_EPNP` (fast and stable for large point sets).

(See: [Dark Programmer — solvePnP usage and Rodrigues representation](https://darkpgmr.tistory.com/99))

> **Further reading**
> - [Lepetit et al., "EPnP: An Accurate O(n) Solution to the PnP Problem" (2009)](https://doi.org/10.1007/s11263-008-0152-6) — The original EPnP paper.
> - [OpenCV solvePnP documentation](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html) — Explanation of the various PnP solver flags.
> - [Multiple View Geometry — Ch. 7](https://www.robots.ox.ac.uk/~vgg/hzbook/) — Mathematical background of the PnP problem.

---

## 9.7 Advanced: RANSAC Variants

Essential Matrix, Fundamental Matrix, and PnP estimation are all highly sensitive to mismatched keypoints (outliers). Even after Lowe's ratio test, repetitive textures or dynamic objects leave false pairs behind. Least-squares estimators can skew the camera pose sharply from just one or two such outliers, making RANSAC-family robust estimation mandatory (see Ch.3 §3.7.3 for the base algorithm and comparison table). OpenCV bundles modern RANSAC improvements together under the **USAC** framework.

- **Lo-RANSAC (Locally Optimized RANSAC)**: whenever a random minimal sample yields a promising model, it does not stop immediately; instead, it re-optimizes the model locally using all inliers collected by that model. However, in scenes with a very high inlier ratio, this local optimization step can account for a substantial fraction of the total runtime (Lebeda, Matas, Chum, BMVC 2012).
- **PROSAC (Progressive Sample Consensus)**: instead of sampling all correspondences with equal probability, it prioritizes pairs with higher descriptor matching scores. When reliable matches cluster near the top, PROSAC finds a good model quickly within the first few iterations.
- **MAGSAC++ (Marginalizing Sample Consensus)**: classical RANSAC requires fixing a hard cutoff for the noise scale `σ`, such as counting points within 1 pixel of reprojection error as inliers, making it sensitive to threshold tuning. MAGSAC++ avoids fixing `σ` to a single value by marginalizing over multiple `σ` values up to an upper bound, reducing tuning overhead. OpenCV integrates it under the `USAC_MAGSAC` flag.

Switching from classical RANSAC to MAGSAC++ in OpenCV requires changing only the `method` argument in `findFundamentalMat()` or `findHomography()`:

```python
import cv2

# Use MAGSAC++ for fundamental matrix estimation
F, mask = cv2.findFundamentalMat(
    pts1, pts2,
    method=cv2.USAC_MAGSAC,
    ransacReprojThreshold=1.0,
    confidence=0.999,
    maxIters=10000
)

# The same applies to homography estimation
H, mask = cv2.findHomography(
    src_pts, dst_pts,
    method=cv2.USAC_MAGSAC,
    ransacReprojThreshold=3.0
)
```

When tuning these calls in a real pipeline, keep the exact meaning of each parameter in mind:
- **Iteration count and `confidence`**: setting `confidence=0.999` does not mean the final selected model has a 99.9% probability of being physically true. Instead, under the given inlier ratio, it computes the iteration budget so there is a 99.9% chance of drawing at least one outlier-free minimal sample. Because the required number of iterations follows `N = log(1−p)/log(1−w^s)` (`w`: inlier ratio, `s`: minimal sample size), `N` grows sharply as false matches reduce `w`.
- **Threshold initialization**: although MAGSAC++ reduces sensitivity to `ransacReprojThreshold`, it still requires a sensible upper-bound starting value. Treat `1.0` and `3.0` above as initial defaults to validate against your camera's resolution and pixel noise.
- **Empirical selection**: whether PROSAC or MAGSAC++ wins on speed versus accuracy depends on match-score reliability, outlier fraction, and implementation details, so benchmark both under the same data and runtime budget.

> **Further reading**
> - [Barath et al., "MAGSAC++, a Fast, Reliable and Accurate Robust Estimator" (2020)](https://arxiv.org/abs/1912.05909) — The original MAGSAC++ paper.
> - [OpenCV USAC documentation](https://docs.opencv.org/4.x/de/d3e/tutorial_usac.html) — OpenCV's universal RANSAC framework.
> - [Chum & Matas, "Matching with PROSAC" (2005)](https://doi.org/10.1109/CVPR.2005.221) — The original PROSAC paper.

---

## 9.8 Advanced: Learning-Based Feature Matching

Hand-crafted features such as ORB and SIFT are fast and interpretable, yet matching breaks down quickly on featureless white walls, corridors lined with identical tiles, or scenes with drastic day-to-night lighting shifts. Since SuperPoint appeared in 2018, neural network approaches that learn keypoint extraction and matching directly from data have been filling that gap.

Learned correspondence pipelines have evolved from extracting and comparing individual keypoints separately toward examining the context of both images together:

```
SuperPoint (2018) -> SuperGlue (2020) -> LightGlue (2023)
  [keypoint detection+description]    [graph neural network matching]     [lightweight matching]
```

- **SuperPoint**: trains a joint keypoint detector and descriptor via self-supervised learning. It applies synthetic perspective warps (**homographic adaptation**) to images and inverts them to generate pseudo ground truth, achieving higher repeatability than several classical methods under its paper's evaluation conditions.
- **SuperGlue**: models the keypoints of both images as a graph and matches them with an attention mechanism. It alternates intra-image self-attention (examining spatial relationships within each image) and cross-image cross-attention (exchanging correspondence cues across both images) before solving optimal assignment via the Sinkhorn algorithm. In the original paper's evaluation, it achieved higher pose estimation accuracy than prior nearest-neighbor and learned outlier-rejection baselines, though runtime and memory scale with input feature count and hardware.
- **LightGlue**: a lighter successor to SuperGlue tailored for real-time applications. Using adaptive depth, it exits easy image pairs at shallower layers via **adaptive early stopping** and routes harder pairs through deeper layers. At the same time, **point pruning** drops unmatchable points partway through. In the original paper's evaluation, it maintained comparable accuracy to SuperGlue with lower latency, though the actual speedup depends on hardware and configuration.
- **LoFTR (Detector-Free Local Feature Matching)**: eliminates keypoint detection altogether, using a Transformer in a coarse-to-fine pipeline to establish dense matches across the entire image. Its main strength is extracting correspondences even on low-texture surfaces where keypoints are hard to detect, at the cost of slower inference and higher GPU memory consumption.

Choosing between classical and learned matchers on a robot platform depends on compute budget and scene difficulty:

| Item | ORB/SIFT | SuperPoint+LightGlue | LoFTR |
|------|----------|---------------------|-------|
| Speed (CPU) | fast | slow | very slow |
| Speed (GPU) | not applicable | moderate | slow |
| Texture-poor regions | fails | moderate | strong |
| Repetitive patterns | weak | strong | strong |
| GPU dependence | none | high | very high |
| Real-time robot use | easy | conditionally feasible | difficult |

The `kornia` example below pairs a `KeyNetAffNetHardNet` extractor with `LightGlueMatcher`, passing both local descriptors and keypoint geometry (`lafs`) to establish matches across an image pair:

```python
import torch
import kornia
from kornia.feature import LightGlueMatcher, KeyNetAffNetHardNet

# Build the extractor and matcher
extractor = KeyNetAffNetHardNet(num_features=2048).eval()
matcher = LightGlueMatcher("keynet_affnet_hardnet").eval()

# Move to GPU
device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
extractor = extractor.to(device)
matcher = matcher.to(device)

# Load images (kornia format: B x C x H x W, 0-1 range; KeyNet takes 1-channel grayscale input)
img0 = kornia.io.load_image(path0, kornia.io.ImageLoadType.GRAY32).unsqueeze(0).to(device)
img1 = kornia.io.load_image(path1, kornia.io.ImageLoadType.GRAY32).unsqueeze(0).to(device)

# Feature extraction
with torch.no_grad():
    lafs0, resp0, desc0 = extractor(img0)   # (lafs, responses, descriptors) tuple
    lafs1, resp1, desc1 = extractor(img1)

    # Matching: LightGlue takes keypoint geometry (lafs) along with the descriptors
    dists, match_idxs = matcher(desc0[0], desc1[0], lafs0, lafs1)
```

When an onboard GPU is available, the LightGlue family (such as SuperPoint+LightGlue or KeyNetAffNetHardNet+LightGlue above) is a strong candidate. It is especially useful in challenging scenes where classical features break down and matching robustness is essential. Under strict CPU-only, latency, or power constraints, classical features such as ORB remain the most reliable baseline. Ultimately, choose by profiling accuracy, inference latency, and memory usage together on target data.

Techniques from pixel filtering through epipolar geometry, PnP, RANSAC, and learned matching extract geometric information such as points, lines, and camera poses from images. Yet to grasp objects and navigate around obstacles in the physical world, a robot needs semantics as well as edge locations. It has to tell whether an object is a mug or a person, and which pixels belong to drivable floor. Deep-learning methods for reading object categories, locations, pixel regions, and monocular depth from images are covered in Ch.10.

> **Further reading**
> - [DeTone et al., "SuperPoint: Self-Supervised Interest Point Detection and Description" (2018)](https://arxiv.org/abs/1712.07629) — The original SuperPoint paper.
> - [Lindenberger et al., "LightGlue: Local Feature Matching at Light Speed" (2023)](https://arxiv.org/abs/2306.13643) — The original LightGlue paper.
> - [Sun et al., "LoFTR: Detector-Free Local Feature Matching with Transformers" (2021)](https://arxiv.org/abs/2104.00680) — The original LoFTR paper.

---

> **Technical Timeline: Computer Vision Fundamentals (Classical Methods)**
> - **~2004**: era of classical features. Hand-crafted features such as Harris Corner (1988) and SIFT (1999/2004) dominate; mathematically principled, though computationally heavy.
> - **2006~2011**: lightweighting for real-time use. SURF (2006), FAST (2006), BRIEF (2010), and ORB (2011) appear, with ORB proposed as a patent-free alternative to SIFT and SURF.
> - **2015~2019**: learned local features. SuperPoint (2018) introduces self-supervised joint keypoint detection and description.
> - **2020~**: combining geometry and learning. Learned matchers such as SuperGlue (2020), detector-free matchers such as LoFTR (2021), and lightweight learned matchers such as LightGlue (2023) appear, while SLAM and VO back-ends still rely on classical geometry.
