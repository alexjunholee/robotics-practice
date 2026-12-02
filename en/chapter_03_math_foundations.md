# Ch.3 — Mathematical Foundations

In Ch.2, we saw how cameras, LiDAR, and IMUs convert the physical world into digital measurements. Yet raw pixels, point clouds, and acceleration time series do not directly answer what a robot needs immediately: where it is and which way it is facing. Mathematics is the language that binds these readings into a single consistent coordinate frame, handles uncertainty, and extracts an optimal estimate.

In Spatial AI and SLAM papers, phrases like "optimized on SE(3)" or "derived the Jacobian and solved with Gauss-Newton" appear without explanation. Recently, frameworks such as PyTorch and JAX have brought differentiable programming and automatic differentiation to the field, computing gradients across complex pipelines without hand derivation. This shift has accelerated end-to-end learned SLAM alongside differentiable rendering methods like NeRF and 3D Gaussian Splatting. Even so, interpreting what automatic differentiation computes and diagnosing why an optimization fails to converge still require the underlying principles of linear algebra, geometry, probability, and optimization.

Linear algebra, 3D geometry, probability, statistics, and optimization form the backbone of spatial representation and numerical solvers. On top of that foundation, Lie groups, factor graphs, robust estimation, information theory, and Bayes, Kalman, and particle filters drive modern SLAM and state-estimation engines. The coordinate transformations, Jacobians, and $SE(3)$ tools developed here carry straight into Ch.4 (Kinematics & Mechatronics) when connecting manipulator joints to end-effectors.

## 3.1 Linear Algebra

Linear algebra is the common language across Spatial AI and robotics. From 3D coordinate transformations and camera projection models to linear approximations in nonlinear optimization and deep-learning operations, everything is expressed in terms of vectors and matrices.

### 3.1.1 Vectors and Matrices

For a robot to understand space, it must first represent physical quantities that carry both magnitude and direction (such as position, velocity, and force) as ordered bundles of numbers. This bundle is a **vector**, written by convention in robotics as a column vector:

```
v = [v_x, v_y, v_z]^T  (column vector)
```

For example, saying "the robot stands at $(3, 2, 1)$ in the world frame" expresses that position as a 3D column vector.

A **matrix** represents a linear transformation that maps or deforms one vector into another. To handle multiple sensor readings or systems of equations together, four basic operations recur constantly:

- **Addition and subtraction**: add or subtract corresponding elements to compute vector translations or differences.
- **Multiplication**: take inner products between rows of the left matrix and columns of the right matrix to compose two transformations into one.
- **Transpose ($A^T$)**: swaps rows and columns; for rotation matrices, the transpose equals the inverse, cutting computation significantly.
- **Inverse ($A^{-1}$)**: satisfies $AA^{-1} = I$ and undoes a linear transformation.

Projecting a 3D point onto a 2D camera image plane, or transforming a coordinate frame attached to one robot link into another frame, reduces to chains of such matrix products. The references below help build geometric intuition for matrices as spatial transformations rather than mere arithmetic rules.

> **Further reading**
> - [3Blue1Brown — Essence of Linear Algebra](https://www.youtube.com/playlist?list=PLZHQObOWTQDPD3MizzM2xVFitgF8hE_ab) — Visualizes matrix multiplication and eigenvalues geometrically, framing linear algebra as spatial transformations rather than arithmetic rules.
> - [Introduction to Applied Linear Algebra (Boyd & Vandenberghe) — free PDF](https://web.stanford.edu/~boyd/vmls/) — An applied linear algebra textbook by Boyd (Stanford) and Vandenberghe (UCLA), focused on practical examples with Julia and Python companion materials.
> - [Dark Programmer — Linear Algebra series (6 posts: basic formulas to PCA)](https://darkpgmr.tistory.com/103) — Summarizes core concepts including inverses, eigenvalues, SVD, linear systems, and PCA (in Korean).
> - [Dark Programmer — Vector and Matrix Calculus](https://darkpgmr.tistory.com/141) — Summarizes vector and matrix differentiation rules needed for computing Jacobians (in Korean).

### 3.1.2 Eigenvalue Decomposition

Multiplying a vector by a square matrix $A$ usually changes both its length and its direction. For certain special directions determined by the matrix, however, the direction stays unchanged and only the length scales by a factor $\lambda$. Finding these invariant directions and scaling factors is **eigenvalue decomposition**:

```
Av = λv
```

Here $v$ is an **eigenvector** and $\lambda$ is its corresponding **eigenvalue**. This decomposition serves as a core tool when analyzing data distributions or covariance matrices and when assessing system stability.

In particular, it applies directly to 3D point clouds from LiDAR or RGB-D cameras. Running Principal Component Analysis (PCA) on a point cloud yields covariance-matrix eigenvectors pointing along the principal axes of greatest spread and eigenvalues giving the variance along each axis. Comparing the ratios of the three eigenvalues reveals whether a point cloud forms a flat plane, a thin line, or a spherical cluster. In the planar case, the surface normal corresponds directly to the eigenvector paired with the smallest eigenvalue, along the thinnest spread.

> **Further reading**
> - [3Blue1Brown — Eigenvectors and Eigenvalues](https://www.youtube.com/watch?v=PFDu9oVAE-g) — Visualizes the geometric meaning of eigenvectors and eigenvalues (Essence of Linear Algebra, Ch. 14).
> - [MIT 18.06 Linear Algebra — Gilbert Strang (YouTube)](https://www.youtube.com/playlist?list=PLE7DDD91010BC51F8) — MIT 18.06 open lectures covering linear algebra in depth, including eigenvalue decomposition.

> **Exercise**: [PCA 3D · Dimensionality Reduction](https://alexjunholee.github.io/robotics-practice/app.html#pca_3d)
> Manipulate how the covariance matrix eigenvectors become the principal axes of a 3D distribution, and simultaneously visualize dimensionality reduction onto the PC1·PC2 plane (3D→2D) and the PC1 axis (2D→1D).

### 3.1.3 Singular Value Decomposition (SVD)

Eigenvalue decomposition applies only to square matrices ($n \times n$) with matching input and output dimensions. In robotics, however, rectangular matrices ($m \times n$) appear far more often, such as when solving for a small set of unknowns from thousands of sensor measurements. **Singular Value Decomposition (SVD)** overcomes this limit by factoring any rectangular matrix into three geometric operations: an orthogonal rotation/reflection ($V^T$), an axis-wise scaling ($\Sigma$), and another orthogonal rotation/reflection ($U$).

```
A = UΣV^T
```

Here $U$ is an $m \times m$ orthogonal matrix (left singular vectors), $\Sigma$ is an $m \times n$ matrix with non-negative singular values on the diagonal, and $V$ is an $n \times n$ orthogonal matrix (right singular vectors).

Because SVD exists for every matrix (even singular or rectangular) and is numerically very stable, it underlies nearly every linear problem in robotics. Beyond solving least-squares problems in overdetermined systems (with more equations than unknowns), it plays a central role in low-rank matrix approximation and computing the fundamental matrix between two camera views. In the 8-point algorithm, for example, SVD is used both to extract the linear solution from eight or more point correspondences and to enforce the geometric rank-2 constraint on the resulting matrix. Similarly, recovering the closed-form optimal rotation between two point clouds in registration finishes in a single SVD.

> **Further reading**
> - [Steve Brunton — Singular Value Decomposition (YouTube)](https://www.youtube.com/watch?v=nbBvuuNVfco) — Lecture by Steve Brunton (University of Washington) explaining the mathematical structure of SVD.
> - [Introduction to Linear Algebra, 6th ed. (Gilbert Strang, 2023)](https://math.mit.edu/~gs/linearalgebra/ila6/indexila6.html) — Textbook for MIT 18.06, covering SVD in a dedicated chapter.

## 3.2 3D Geometry

The basic operations of linear algebra apply directly when describing positions and orientations in the 3D physical space where a robot moves. Because the robot body, camera, LiDAR, and IMU each move with different positions and orientations, they need a shared geometric language for exchanging poses without ambiguity.

### 3.2.1 Coordinate Frames

A real robot system never operates in a single reference coordinate frame; instead, multiple frames coexist. A single platform often tracks a global **World Frame ($W$)** alongside a **Body Frame ($B$)** attached to the robot base. Sensors add their own axes, including a **Camera Frame ($C$)** at the optical center and an **IMU Frame ($I$)** for the inertial sensor.

When a camera observes an object in front of it at $(0, 0, 2)$, those numbers are expressed only in the camera frame ($C$). Before a robot arm can reach out to grasp the object or place it on a map, those coordinates must be transformed accurately into the robot body frame ($B$) or world frame ($W$). Aligning these disparate sensor axes requires extrinsic calibration to measure the relative offsets and orientations among the sensors mounted on the robot body.

In coordinate-transformation notation, keeping track of direction is essential. For instance, transforming a point $p_C$ measured in the camera frame into $p_W$ in the world frame is written as:

```
p_W = T_WC × p_C
```

Here $T_{WC}$ is the $4 \times 4$ transformation matrix that maps points from the Camera frame to the World frame (and simultaneously represents the Camera pose as seen from the World frame). Remembering from the subscript order that $C$ on the right transforms into $W$ on the left reduces mistakes when reading complex coordinate chains.

> **Further reading**
> - [State Estimation for Robotics, Ch.6 — Primer on Three-Dimensional Geometry (Tim Barfoot) — free PDF](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf) — Covers coordinate frames, rotations, and transformations from a state-estimation perspective.
> - [Stanford CS231A — Camera Models](https://web.stanford.edu/class/cs231a/) — Covers camera coordinate frames and perspective projection models in Stanford's computer vision course.

### 3.2.2 Rotation Representations

In 3D, translation requires only three numbers $(x, y, z)$ that combine cleanly by simple addition. Although 3D rotation also has 3 degrees of freedom, no three-parameter representation can cover all orientations smoothly without singularities. Because of this fundamental difficulty, robotics switches among four representations depending on the task: rotation matrices, Euler angles, quaternions, and axis-angle vectors.

- **Rotation Matrix ($R$)**: A $3 \times 3$ orthogonal matrix satisfying $R^T = R^{-1}$ and $\det(R) = 1$. It uses 9 numbers subject to 6 constraints, leaving 3 true degrees of freedom. It multiplies vectors directly and composes cleanly, though its constraints are cumbersome if used directly as optimization variables.
- **Euler Angles**: Split rotation into three angles: Roll ($\phi$), Pitch ($\theta$), and Yaw ($\psi$). While easiest for humans to read, when Pitch reaches $\pm 90^\circ$ two rotation axes align and one degree of freedom disappears (**Gimbal Lock**). Moreover, because changing the rotation order (ZYX, XYZ, etc.) yields completely different rotations, conventions must match strictly.
- **Quaternion ($q = [w, x, y, z]$, $\|q\| = 1$)**: Represents 3-DoF rotation with 4 parameters. Because rotations correspond to points on a unit hypersphere, quaternions have no Gimbal Lock and support clean spherical linear interpolation (Slerp) along the shortest path between two orientations.
- **Axis-Angle**: Packs a unit rotation axis $\hat{n}$ and rotation angle $\theta$ into 3 parameters ($\theta\hat{n}$), converting directly to a rotation matrix via Rodrigues' formula (§3.5).

Software ecosystems also differ in their preferred representations: ROS standardizes on quaternions in pose messages, OpenCV exchanges rotations as Rodrigues (axis-angle) vectors, and optimization libraries such as Ceres and GTSAM support Lie-group representations. Whenever bridging libraries, check the quaternion component ordering (`wxyz` vs. `xyzw`), Euler rotation order, and unit-length normalization.

> **Further reading**
> - [3Blue1Brown — Quaternions and 3D Rotation](https://www.youtube.com/watch?v=zjMuIxRvygQ) — Visualizes the geometric meaning of quaternions and 3D rotation interactively.
> - [State Estimation for Robotics, Ch.6 — Primer on Three-Dimensional Geometry (Tim Barfoot)](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf) — Covers rotation representations and conversions between them.
> - [Sola — Quaternion Kinematics for the Error-State Kalman Filter (Tech Report)](https://arxiv.org/abs/1711.02508) — Technical report detailing the mathematical foundations of quaternion-based error-state Kalman filters for VIO/INS.
> - [3D Rotation Converter](https://www.andre-gaschler.com/rotationconverter/) — Online tool for checking conversions among quaternions, Euler angles, and rotation matrices.

> **Exercise**: [Rotation Representations and Gimbal Lock](https://alexjunholee.github.io/robotics-practice/app.html#rotation_gimbal) | [6DoF Pose Visualization](https://alexjunholee.github.io/robotics-practice/app.html#xyzrpy_6dof)
> Manipulate and compare Euler-angle Gimbal Lock and quaternion rotation directly, and interactively explore a 6-DoF pose (x, y, z, roll, pitch, yaw).

### 3.2.3 Homogeneous Coordinates

In ordinary 3D coordinates, applying both rotation $R$ and translation $t$ mixes matrix multiplication and vector addition as $p' = Rp + t$. That works for a single transform, but expressions grow messy when chaining six manipulator joints (as in Ch.4) or transformations across multiple cameras. Appending a trailing `1` to form a 4D vector in **homogeneous coordinates** unifies rotation and translation into a single $4 \times 4$ matrix product:

```
[X, Y, Z, 1]^T  (3D point)

T = | R   t |   (4×4 transformation matrix)
    | 0   1 |
```

Now rigid transformation reduces to a single matrix product $p' = Tp$. Chains across multiple coordinate frames multiply directly into one combined matrix $T$, making homogeneous coordinates the standard format for both robot kinematic chains and SLAM pose graphs.

### 3.2.4 SE(3) and SO(3)

Mathematics classifies homogeneous transformation matrices into two groups. All 3D rigid transformations (rotation and translation, 6 DoF) form the **Special Euclidean Group SE(3)**, whereas pure 3D rotations (3 DoF) form the **Special Orthogonal Group SO(3)**.

However, $SE(3)$ and $SO(3)$ are not flat Euclidean spaces; they are smoothly curved manifolds that also form **Lie groups**. Adding gradients directly to matrix entries as in ordinary optimization immediately breaks the orthogonality ($R^T R = I$) and determinant ($\det R = 1$) constraints. To handle this, modern robotics computes unconstrained updates in the flat tangent space at each point, the **Lie algebra** ($\mathfrak{se}(3), \mathfrak{so}(3)$), and maps the update back onto $SE(3)$ or $SO(3)$ via the exponential map. This mechanism is key to Pose Graph Optimization in SLAM and is derived from the ground up in §3.5.

> **Further reading**
> - [State Estimation for Robotics, Ch.7 — Matrix Lie Groups (Tim Barfoot) — free PDF](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf) — Explains SE(3), SO(3), and Lie groups/algebras from a robotics state-estimation viewpoint.
> - [Sola — A Micro Lie Theory for State Estimation in Robotics (arXiv:1812.01537)](https://arxiv.org/abs/1812.01537) — Concise, practical paper summarizing only the Lie-group theory needed for robotics state estimation.

## 3.3 Probability & Statistics

If the geometry of §3.2 is an ideal ruler measuring space without error, a real robot always reads the world with a blurry one. As seen in Ch.2, camera images suffer from blur and quantization noise, LiDAR range measurements fluctuate with surface reflectance, and IMUs accumulate integration drift over time. Probability and statistics allow us to describe a measurement not as an exact single number like "$3.0\,\text{m}$" but together with its uncertainty, such as "$3.0\,\text{m} \pm 0.05\,\text{m}$ (95% confidence interval)". State estimation in robotics is ultimately the process of propagating this probability distribution over time and narrowing it whenever new observations arrive.

### 3.3.1 Gaussian Distribution

The **Gaussian (normal) distribution** is the first tool reached for when modeling continuous sensor noise and pose uncertainty. Its univariate probability density function forms a symmetric bell curve centered at the mean $\mu$:

```
p(x) = (1 / √(2πσ²)) × exp(-(x-μ)²/(2σ²))
```

When multiple coupled variables are involved, such as a robot's position or multi-axis sensor errors, this generalizes to the **multivariate Gaussian**:

```
p(x) = N(μ, Σ)
```

Here $\mu$ is the mean vector collecting expected values, and $\Sigma$ is the covariance matrix storing each variable's variance and cross-correlations.

The Gaussian became the de facto standard in robotics for both theoretical and practical reasons. By the central limit theorem, summing many small independent error sources naturally approaches a Gaussian distribution. Furthermore, a Gaussian remains Gaussian under linear transformations, and multiplying two Gaussian densities and normalizing still yields a Gaussian. Because the distribution keeps its closed-form shape through mean and covariance alone, the Kalman filter (§3.10) can run in real time.

> **Further reading**
> - [3Blue1Brown — But what is the Central Limit Theorem?](https://www.youtube.com/watch?v=zeJD6dqJ5lo) — Explains the central limit theorem visually and shows why Gaussians appear across so many domains.
> - [Kalman Filter — How it works, in pictures](https://www.bzarg.com/p/how-a-kalman-filter-works-in-pictures/) — Visual explanation of Kalman filtering, helpful for building intuition before the equations.

> **Exercise**: [Kalman Filter](https://alexjunholee.github.io/robotics-practice/app.html#kalman_filter)
> Interactively manipulate the Kalman filter's predict-update cycle and observe Gaussian-based state estimation in action.

**Mahalanobis Distance**

When dealing with multivariate distributions, the ruler for measuring distance must change as well. Ordinary Euclidean distance measures $x, y, z$ with the same scale in every direction, whereas real sensors have markedly different precision across axes. For example, GPS exhibits much larger vertical altitude error than horizontal error, and a stereo camera's uncertainty stretches far more along the depth direction than laterally.

The **Mahalanobis distance** rescales distance according to this directional uncertainty by weighting with the inverse covariance $\Sigma^{-1}$:

```
d_M = sqrt((x - μ)^T Σ^{-1} (x - μ))
```

When $\Sigma$ is the identity matrix, this reduces to Euclidean distance, and when $\Sigma$ is diagonal, it measures each axis in units of standard deviation. For a general $\Sigma$ with correlations, it rescales distance along the principal axes of the covariance ellipsoid.

In SLAM, this distance serves as the core metric for data association. When deciding whether a new observation came from an existing landmark, a candidate that looks close in Euclidean distance may still be rejected as a mismatch if it deviates along a tightly constrained axis and produces a large Mahalanobis distance.

(See: [Dark Programmer — Mean, Standard Deviation, Variance, and Mahalanobis Distance](https://darkpgmr.tistory.com/41))

### 3.3.2 Bayes' Rule

While the Gaussian distribution describes the shape of uncertainty, **Bayes' rule** specifies how to revise an existing belief whenever a new sensor reading arrives. It computes the posterior probability of a hidden cause $A$ after observing evidence $B$:

```
P(A|B) = P(B|A) × P(A) / P(B)
```

In robotics state estimation, the cause $A$ is the robot's state $x_t$ and the evidence $B$ is the sequence of sensor measurements $z_{1:t}$ collected so far. Combining the prior prediction up to $t-1$ with the new measurement $z_t$ yields the state update:

```
P(x_t | z_{1:t}) ∝ P(z_t | x_t) × P(x_t | z_{1:t-1})
```

- **$P(z_t | x_t)$ (Measurement Model)**: the likelihood asking how probable the reading $z_t$ is if the robot is truly at $x_t$.
- **$P(x_t | z_{1:t-1})$ (Prior)**: the predicted probability of the current state using only information available before $z_t$.

Each time new sensor data arrives, multiplying the prior by the measurement likelihood updates the posterior. The Kalman filter (§3.10) and particle filter (§3.11) differ only in representation and approximation, while both implement this same Bayesian update. Formulating this update recursively along the time axis gives the Bayes filter in §3.9.

> **Further reading**
> - [3Blue1Brown — Bayes' Theorem](https://www.youtube.com/watch?v=HZGCoVF3YvM) — Visual introduction to Bayes' theorem.
> - [Probabilistic Robotics (Thrun, Burgard, Fox)](http://probabilistic-robotics.org/) — Textbook formulating Bayes filters, Kalman filters, particle filters, and SLAM in a unified probabilistic framework.
> - [Giseop Kim's blog — Bayesian Filtering series (2 posts)](https://gisbi-kim.github.io/blog/2021/03/09/bayesfiltering-1.html) — Explains Bayesian filtering leading into the Kalman filter (in Korean).

### 3.3.3 MLE and MAP

Often we need a single most plausible **point estimate** $x^*$ rather than tracking the full probability distribution. Depending on whether prior belief is included, this splits into MLE and MAP.

**Maximum Likelihood Estimation (MLE)** selects the $x$ that maximizes only the probability of the observed data $z$:

```
x* = argmax P(z | x)
```

By contrast, **Maximum A Posteriori (MAP)** estimation builds on Bayes' rule by multiplying the measurement likelihood with a prior $P(x)$ to maximize the full posterior:

```
x* = argmax P(x | z) = argmax P(z | x) × P(x)
```

In SLAM terms, MLE asks which pose best fits the current camera or LiDAR observation alone, whereas MAP combines those observations with prior belief about the previous pose and motion. Practical SLAM systems almost universally adopt MAP estimation because priors anchor the solution when sensors are briefly occluded or noisy.

Taking the negative logarithm ($-\log$) of the objective converts multiplication into addition. Under Gaussian observation noise with known covariance, maximizing the MAP posterior becomes minimizing a sum of covariance-weighted squared observation errors plus a regularization term from the prior. With a Gaussian prior, this added term takes the exact form of L2 regularization; weight decay in deep-learning training can likewise be interpreted as MAP estimation under a Gaussian prior. Multiplying odometry likelihoods, landmark observation likelihoods, and an initial state prior in this way forms the foundation of the factor graph in §3.6.

(See: [Dark Programmer — Bayes' Rule, ML and MAP, and Image Processing](https://darkpgmr.tistory.com/62))

> **Further reading**
> - [Probabilistic Robotics, Ch.2 — Recursive State Estimation (Thrun)](http://probabilistic-robotics.org/) — Explains the relationships among MLE, MAP, and recursive Bayes filtering in robotics.
> - [StatQuest — Maximum Likelihood, clearly explained](https://www.youtube.com/watch?v=XepXtl9YKwc) — Josh Starmer's example-driven explanation of MLE.

## 3.4 Optimization Basics

As seen in §3.3.3, taking the negative logarithm turns MAP estimation directly into minimizing a cost function. SLAM bundle adjustment, camera calibration, and neural-network training differ in surface appearance, yet all of them are optimization problems that drive an objective function down to a minimum. Keeping the roles of the residual, Jacobian, and update step distinct makes it easier to diagnose whether a failure to converge stems from the model equations, initialization, or solver settings.

### 3.4.1 Least Squares

Repeated measurements from noisy sensors often produce an overdetermined system with far more equations than unknowns. Because real-world noise prevents any solution from satisfying $Ax = b$ exactly, the most natural compromise is to minimize the sum of squared residuals $Ax - b$, known as **least squares**:

```
x* = argmin ||Ax - b||²
```

Squared error is smooth and differentiable everywhere and penalizes large errors more heavily; under Gaussian noise, the least-squares solution coincides with the MLE solution. Differentiating the objective with respect to $x$ and setting the derivative to zero yields the normal equation $A^T A x = A^T b$. Whenever $A$ has full column rank, inverting $A^T A$ gives the closed-form solution in one step:

**Normal equation solution (when `A` has full column rank):**

```
x* = (A^T A)^(-1) A^T b
```

One caveat applies: if the measurements are degenerate or variables are redundant so that $A^T A$ becomes singular (rank-deficient), the inverse does not exist and the solution is no longer unique. In that case, we use SVD (§3.1.3). Factoring `A = U Σ V^T` to build the Moore–Penrose pseudo-inverse `A^+ = V Σ^+ U^T` yields the minimum-norm solution `x = A^+ b` without perturbing directions with zero singular values.

(See: [Dark Programmer — Understanding Least Squares and Various Uses](https://darkpgmr.tistory.com/56))

> **Further reading**
> - [Cyrill Stachniss — Least Squares for Robotics](https://www.youtube.com/watch?v=r2cyMQ5NB1o) — Concrete walkthrough of applying least squares to robotics problems.
> - [Giseop Kim's blog — SLAM back-end series (3 posts)](https://gisbi-kim.github.io/blog/2021/03/04/slambackend-1.html) — Introduces SLAM back-ends starting from "SLAM is solving Ax=b" through factor graphs.
> - [Giseop Kim's blog — Iterative Optimization, Part 1](https://web.archive.org/web/20240819154205/https://gisbi-kim.github.io/blog/2021/03/16/leastsquare-1.html) — Intuitive walkthrough of nonlinear optimization (in Korean).

### 3.4.2 Gradient Descent

A linear model $Ax = b$ yields its answer in one normal-equation solve, whereas camera perspective projection, robot kinematics with trigonometric functions, and 3D rotations are all nonlinear. When no closed-form solution exists for a nonlinear objective $f(x)$, the most basic iterative method is **gradient descent**, which takes steps of size $\alpha$ opposite to the local gradient:

```
x_{k+1} = x_k - α × ∇f(x_k)
```

Here $\alpha$ is the learning rate and $\nabla f$ is the gradient at the current point. While stochastic variants such as SGD and Adam dominate deep-learning training, plain gradient descent struggles on nonlinear least-squares problems in robotics. Choosing $\alpha$ in narrow, elongated valleys is difficult, and iterates oscillate side to side with slow convergence. SLAM and calibration therefore standardize on Gauss-Newton and Levenberg-Marquardt (LM), which incorporate second-order curvature information.

To see how they work, keep the three derivative objects distinct:

- **Gradient ($\nabla f$)**: an $n \times 1$ column vector collecting the first partial derivatives of a scalar function $f: \mathbb{R}^n \to \mathbb{R}$, pointing in the direction of steepest ascent.
- **Jacobian ($J$)**: an $m \times n$ matrix generalizing the gradient to a vector-valued function $f: \mathbb{R}^n \to \mathbb{R}^m$, whose $(i, j)$ entry is the partial derivative of the $i$-th output with respect to the $j$-th input.
- **Hessian ($H$)**: an $n \times n$ symmetric matrix of second partial derivatives of a scalar function $f$, encoding local curvature for Newton-style updates.

For a least-squares cost $C(x) = \frac{1}{2}\|r(x)\|^2$, the Jacobian $J$ of the residual $r$ directly supplies both the gradient and an approximate Hessian:

```
For cost function C(x) = (1/2)||r(x)||²:
  Gradient:  ∇C = J^T r           (J is the Jacobian of r)
  Hessian:   H ≈ J^T J            (Gauss-Newton approximation: drop the second-derivative term)
  Update:    δx = -(J^T J)^{-1} J^T r
```

The exact Hessian includes a second-derivative residual term ($r \cdot \nabla^2 r$) that is expensive to compute. Near an optimum where the residual $r$ itself becomes small, that second-order term shrinks as well, so the approximation $H \approx J^T J$ tracks the true curvature accurately in practice.

(See: [Dark Programmer — Gradient, Jacobian, Hessian, Laplacian](https://darkpgmr.tistory.com/132))

### 3.4.3 Gauss-Newton

Instead of solving a nonlinear least-squares problem in one shot, **Gauss-Newton** repeatedly linearizes the residual vector $r(x)$ via a first-order Taylor expansion around the current estimate $x_k$ and solves the resulting linear least-squares subproblem (§3.4.1). Substituting the approximate Hessian yields the step $\Delta x$ at each iteration:

```
(J^T J) Δx = -J^T r
x_{k+1} = x_k + Δx
```

Here $J$ is the Jacobian evaluated at the current estimate and $r$ is the residual vector. While gradient descent relies on the slope alone and guesses a step size, Gauss-Newton uses the curvature stored in $J^T J$ to compute both direction and step size toward the quadratic minimum at once. As a result, even SLAM problems with thousands to tens of thousands of variables converge within just a few iterations when initialized near the solution.

### 3.4.4 Levenberg-Marquardt (LM)

Gauss-Newton has a clear vulnerability: when a poor initialization makes the linear approximation inaccurate, or when $J^T J$ is nearly singular, the computed step $\Delta x$ can become huge and cause the cost to diverge. The **Levenberg-Marquardt (LM)** algorithm stabilizes this by adding a damping term $\lambda I$ to the normal equation diagonal:

```
(J^T J + λI) Δx = -J^T r
```

Here $\lambda$ is a damping factor that adjusts step size and direction dynamically. As $\lambda$ approaches 0, LM recovers pure Gauss-Newton for fast convergence; when $\lambda$ becomes large, $\Delta x \approx -\frac{1}{\lambda} J^T r$, reducing to small, cautious gradient-descent steps guaranteed to go downhill.

In practice, LM checks whether each trial step actually lowers the cost and updates $\lambda$ accordingly. When the cost decreases, the linear model is trustworthy, so the solver reduces $\lambda$ to accelerate toward Gauss-Newton; when the cost increases, it rejects the step and raises $\lambda$ to take a shorter, safer step. Thanks to this trust-region strategy, LM tolerates weaker initializations while converging quickly, making it the default solver across modern SLAM optimization libraries such as Ceres Solver, g2o, and GTSAM.

(See: [Dark Programmer — Summary of Function Optimization Methods (LM, etc.)](https://darkpgmr.tistory.com/142))

> **Further reading**
> - [Cyrill Stachniss — Graph-based SLAM with Gauss-Newton Optimization](https://www.youtube.com/watch?v=hRyL5KwFLAE) — Freiburg lecture (2009–2010) explaining graph-based SLAM optimization with Gauss-Newton.
> - [State Estimation for Robotics, Ch.4 — Nonlinear Non-Gaussian Estimation (Tim Barfoot) — free PDF](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf) — Covers nonlinear estimation and optimization from a state-estimation perspective.
> - [Ceres Solver Tutorial](http://ceres-solver.org/tutorial.html) — Tutorial for Google's nonlinear least-squares library showing how to use LM in code.
> - [Dark Programmer — Intuitive Understanding of Optimization Methods](https://darkpgmr.tistory.com/149) — Geometric intuition for gradient descent, Newton's method, and LM (in Korean).
> - [Giseop Kim's blog — Five recommended resources for SLAM back-end study](https://gisbi-kim.github.io/blog/2021/10/03/slam-textbooks.html) — Recommended readings on error-state KF, factor graphs, and bundle adjustment (in Korean).
> - [Derivative Calculator](https://www.derivative-calculator.net/) — Interactive symbolic differentiation tool useful for checking hand-derived Jacobians.

## 3.5 Advanced: Lie Group and Lie Algebra

Building on the tools above, §3.5–3.11 examine the core mathematical engines of modern SLAM and state estimation. If you want to move straight to robot kinematics in Ch.4, skimming the key ideas in §3.5.1–3.5.4 is enough for now; return to the rest when studying SLAM and VIO.

One of the most frequent obstacles in robotics optimization is how to differentiate and update rotations. **Lie groups** and **Lie algebras** provide the mathematical framework that links rotations and rigid-body transformations cleanly to differentiation and optimization, appearing throughout SLAM back-ends, visual-inertial odometry, and bundle adjustment.

### 3.5.1 Why We Need Lie Groups

Plugging the rotation representations of §3.2 directly into Gauss-Newton or LM from §3.4 immediately runs into trouble:

- **Rotation matrix $R$**: Uses 9 parameters for 3 DoF and must satisfy strict constraints ($R^T R = I$ and $\det(R) = 1$). Adding an unconstrained update $\Delta R$ directly to matrix entries produces a distorted transform that is no longer a valid rotation.
- **Quaternion $q$**: Carries 4 parameters subject to unit length ($\|q\| = 1$), forcing re-normalization after every step and accumulating numerical distortion.
- **Euler angles**: Suffer from gimbal lock singularities and wrap-around discontinuities across the $2\pi$ boundary.

The root issue is that rotations lie on a curved manifold rather than a flat Euclidean space ($\mathbb{R}^n$), whereas Gauss-Newton and LM assume unconstrained Euclidean addition and subtraction. Lie group theory bridges this gap by attaching a flat tangent space, the **Lie algebra**, at the current point on the curved surface (such as rotation matrix $R$). An unconstrained increment $\delta\xi$ is computed in that tangent space as if it were Euclidean, and the **exponential map** sends the result back onto the curved manifold.

> **Background: What is a group?**
> In mathematics, a **group** is a set paired with an operation that satisfies four axioms: closure, associativity, existence of an identity element, and existence of inverses.
>
> For example, all invertible $n \times n$ matrices form the general linear group $GL(n)$ under matrix multiplication, and restricting to $\det = 1$ gives the special linear group $SL(n)$. Orthogonal matrices preserving vector lengths and inner products form the orthogonal group $O(n)$, while keeping only $\det = 1$ to exclude mirror reflections ($\det = -1$) yields the **special orthogonal group $SO(n)$**. Multiplying two reflection matrices gives $\det = (-1)(-1) = 1$ and leaves the set, so matrices with $\det = -1$ do not form a group on their own.

### 3.5.2 SO(3): The 3D Rotation Group

The group $SO(3)$ of all 3D rotations is defined as:

```
SO(3) = { R in R^{3x3} | R^T R = I, det(R) = 1 }
```

$SO(3)$ satisfies all four group axioms under matrix multiplication: the product $R_1 R_2$ of two rotations remains in $SO(3)$, the identity matrix $I$ is the identity element, and orthogonality makes the inverse equal to the transpose $R^T (= R^{-1})$. Multiplication is associative, though not commutative in general ($R_1 R_2 \neq R_2 R_1$).

**Lie algebra $\mathfrak{so}(3)$:**

The tangent space of infinitesimal rotations near the identity $I$ is the Lie algebra $\mathfrak{so}(3)$, a 3D vector space of $3 \times 3$ skew-symmetric matrices. The **hat operator** `[.]x` maps a 3D vector $w$ to its skew-symmetric matrix:

```
w = [w1, w2, w3]^T  (in R^3)

        [  0   -w3   w2 ]
[w]x =  [  w3   0   -w1 ]   in so(3)
        [ -w2   w1   0  ]
```

Multiplying another vector $v$ by this matrix reproduces the cross product: `[w]x v = w x v`. The inverse mapping from a skew-symmetric matrix back to $w$ is the **vee operator** `(.)v`. Physically, an element $w \in \mathfrak{so}(3)$ encodes a rotation axis in its direction and a rotation angle in its magnitude $\|w\|$, carrying the same information as the axis-angle representation in §3.2.2.

### 3.5.3 Exponential Map and Logarithmic Map

**Exponential map**: `so(3) -> SO(3)`

The exponential map sends a small rotation vector in the tangent space $\mathfrak{so}(3)$ to a rotation matrix on $SO(3)$. This mapping is not an arbitrary definition; it follows directly from the differential equation of continuous-time rotation.

Consider a rotation matrix $R(t)$ varying smoothly with time $t$ starting from $R(0) = I$. Because $R(t)$ remains in $SO(3)$ at every instant, `R(t) R(t)^T = I` holds identically. Differentiating both sides with respect to time $t$ gives:

```
d/dt (R R^T) = R_dot R^T + R R_dot^T = 0
→  R_dot R^T = -(R_dot R^T)^T
```

The right-hand side shows that `R_dot R^T` flips sign under transposition and is therefore skew-symmetric, so it can be written as the hat matrix `[w(t)]x` of some 3D angular velocity vector $w(t)$:

```
R_dot(t) R^T(t) = [w(t)]x
→  R_dot(t) = [w(t)]x R(t)
```

When angular velocity $w$ is constant, the solution to this linear matrix differential equation is the matrix exponential:

```
R(t) = exp([w]x * t) = sum_{n=0}^{inf} ([w]x * t)^n / n!
```

Evaluating at unit time $t=1$, `exp([w]x)` is the rotation matrix about axis $w$ by $\|w\|$ radians. Because a computer cannot sum an infinite series, setting $\theta = \|w\|$ and using `[w]x^3 = -theta^2 [w]x` regroups the terms into sine and cosine Taylor series, yielding **Rodrigues' formula** in closed form:

```
exp([w]x) = I + (sin(theta) / theta) [w]x + ((1 - cos(theta)) / theta^2) [w]x^2
```

When the rotation angle $\theta$ is very close to 0 ($|\theta| < \varepsilon$), numerical division by zero is avoided using $\sin(\theta)/\theta \approx 1$ and $(1 - \cos(\theta))/\theta^2 \approx 1/2$:

```
exp([w]x) ≈ I + [w]x + (1/2)[w]x^2   (second-order approximation)
```

When inverting this map, note that the vector $w$ producing a given rotation matrix $R$ is not unique: adding any integer multiple $2\pi k$ along the same axis yields the identical matrix $R$.

**Logarithmic map**: `SO(3) -> so(3)`

The logarithmic map inverts the exponential map, recovering the axis-angle vector $w$ from a given rotation matrix $R$:

```
theta = arccos((tr(R) - 1) / 2)
[w]x = (theta / (2 sin(theta))) (R - R^T)
```

In practice, implementations branch to Taylor approximations near $\theta \approx 0$ (identity rotation) and extract the axis from diagonal entries near $\theta \approx \pi$ ($180^\circ$ rotation) where $\sin(\theta) \to 0$ causes sign ambiguity.

In short, the Lie algebra is the flat tangent space touching the manifold at a reference point (usually the identity $I$). Infinitesimal rotation increments $\delta w$ add and subtract like ordinary vectors in $\mathbb{R}^3$, and multiplying the current rotation by `exp([dw]x)` updates the orientation while staying strictly on the manifold.

### 3.5.4 SE(3): The 3D Rigid-Body Transformation Group

A robot's pose combines translation with rotation. **SE(3)** is the rigid-body transformation group pairing both inside a $4 \times 4$ homogeneous matrix:

```
SE(3) = { T = [ R  t ] | R in SO(3), t in R^3 }
              [ 0  1 ]
```

$SE(3)$ also forms a group under matrix multiplication $T_1 T_2$, with the $4 \times 4$ identity matrix as the identity element and $T^{-1} = \begin{bmatrix} R^T & -R^T t \\ 0 & 1 \end{bmatrix}$ as the inverse.

**Lie algebra $\mathfrak{se}(3)$:**

Because $SE(3)$ has 6 DoF, its Lie algebra $\mathfrak{se}(3)$ is a 6D vector space whose element $\xi$ is written as a **twist** vector stacking a linear part $\rho$ and an angular part $w$:

```
xi = [rho; w] in R^6     (rho in R^3: translation part, w in R^3: rotation part)
```

The hat operator maps this 6D vector into a $4 \times 4$ matrix. Because some references use the ordering $[w; \rho]$ instead of $[\rho; w]$, always verify the vector layout of the library you use.

```
        [ [w]x  rho ]
xi^ =   [  0     0  ]   in se(3)    (4x4 matrix)
```

**Exponential map**: `se(3) -> SE(3)`

Taking the matrix exponential from `se(3)` to `SE(3)` reveals the coupling between rotation and translation. $SE(3)$ is not an independent direct product $SO(3) \times \mathbb{R}^3$. When a robot translates forward while rotating (screw motion), its translation direction curves along with the rotation, turning the translation block $t$ into $J\rho$ instead of $\rho$ alone:

```
exp(xi^) = [ exp([w]x)   J rho ]   in SE(3)
           [    0           1   ]
```

Here the $3 \times 3$ matrix $J$ multiplying $\rho$ is the left Jacobian of $SO(3)$:

```
J = I + ((1 - cos(theta)) / theta^2) [w]x + ((theta - sin(theta)) / theta^3) [w]x^2
```

Thus all 6 degrees of freedom of a pose (3 rotation + 3 translation) are parameterized by an unconstrained vector $\xi \in \mathbb{R}^6$. Solving an optimization step in flat $\mathbb{R}^6$ and lifting the result back onto $SE(3)$ via the exponential map is why Lie groups form the standard foundation of modern SLAM optimization.

> **Exercise**: [SE(3) Pose Composition](https://alexjunholee.github.io/robotics-practice/app.html#pose_composition_3d)
> Manipulate the composition of SE(3) transformations in 3D and see how combined rotation-and-translation rigid-body transformations chain together.

### 3.5.5 Perturbation Model and Jacobian

To optimize a pose $T$ with Gauss-Newton or LM, we need the Jacobian measuring how an error function $e(T)$ changes under a small perturbation of $T$. Because additive updates like $T + \delta T$ leave $SE(3)$, we apply a small tangent increment `d_xi` via the exponential map and **multiply** it onto the current pose, using one of two conventions:

**Left perturbation (global frame):**
```
T' = exp(d_xi^) * T
```

**Right perturbation (body frame):**
```
T' = T * exp(d_xi^)
```

Physically, a left perturbation nudges and rotates the pose along the world (global) frame axes, whereas a right perturbation moves it along the robot's body frame axes. Either convention yields the same result as long as it is used consistently, though libraries differ: Barfoot's textbook mainly uses left perturbations, while Sophus's Ceres helper Jacobian `Dx_this_mul_exp_x_at_0` follows right perturbations (`T·exp(x)`).

**Computing the Jacobian:**

Under the left perturbation convention, the perturbation Jacobian of an error function $e(T)$ is defined by the limit:

```
de/d(d_xi) = lim_{d_xi->0}  (e(exp(d_xi^) * T) - e(T)) / d_xi     (for left perturbation)
```

This Jacobian always has 6 columns matching the degrees of freedom (error dimension $\times 6$). Instead of Euclidean addition `x <- x + dx`, updates on $SE(3)$ proceed in two steps:

1. Solve the Gauss-Newton system in the tangent space $\mathbb{R}^6$ for the increment vector `d_xi`: `d_xi = -(J^T J)^{-1} J^T e`.
2. Lift the increment via the exponential map and update the pose by group multiplication: `T <- exp(d_xi^) * T`.

Following this procedure keeps $T$ strictly inside $SE(3)$ at every iteration without extra orthogonalization or normalization steps. Libraries such as g2o, GTSAM, and Ceres (`Manifold`, formerly `LocalParameterization`) all use this tangent-space perturbation mechanism internally: GTSAM's `Pose3` includes `Pose3::Expmap()` and `Pose3::Logmap()`, while Ceres 2.1+ defines local parameterizations through the `Manifold` interface.

### 3.5.6 Adjoint Representation

Robots carry multiple sensors. When a velocity (twist $\xi_b$) measured in a camera or IMU frame must be expressed in the body or world frame ($\xi_a$), it cannot be rotated as a standalone vector because linear and angular velocities are coupled. Transforming twists across coordinate frames requires the $6 \times 6$ **Adjoint matrix** $Ad_T$:

```
Ad_T = [ R    [t]x R ]   in R^{6x6}
       [ 0      R    ]
```

Given the transformation $T_{ab}$ between the two frames, the twist transforms linearly as:

```
xi_a = Ad_{T_ab} * xi_b
```

The matrix blocks show this coupling directly: the angular part rotates purely by $R$, while the linear part gains the lever-arm term `[t]x R` capturing how angular velocity induces linear velocity across a spatial offset. Raw angular velocity and specific force measured by an IMU are 3D free vectors rotated by $R$ alone. By contrast, VIO systems propagating full 6-DoF velocities and error covariances across extrinsics rely on this Adjoint matrix.

### 3.5.7 Use in Practice

In practice, you rarely implement these formulas by hand; production robotics relies on Lie-group libraries with tested numerical edge-case handling.

In C++, **Sophus** (written by Hauke Strasdat) is the most widely adopted library, providing $SO(3)$, $SE(3)$, exponential/logarithmic maps, and Adjoint operations at the core of systems such as ORB-SLAM3. By contrast, systems like Kimera use `Pose3` and `Rot3` in GTSAM. Below is basic Sophus usage applying a small left perturbation to an $SE(3)$ pose and recovering the twist via `log()`:

```cpp
#include <sophus/se3.hpp>

// Initialize an SE(3) pose (identity transformation)
Sophus::SE3d T_world_body;

// se(3) perturbation (6-vector): [translation; rotation]
Sophus::SE3d::Tangent delta;
delta << 0.01, 0.0, 0.0, 0.0, 0.0, 0.001;  // small x-translation + small z-rotation

// Left perturbation update
T_world_body = Sophus::SE3d::exp(delta) * T_world_body;

// Log map: SE(3) -> se(3)
Sophus::SE3d::Tangent xi = T_world_body.log();
```

For prototyping differentiable robotics pipelines in Python and JAX, **Jaxlie** (written by Brent Yi) integrates cleanly with JAX automatic differentiation so research prototypes avoid hand-derived Jacobians:

```python
import jaxlie
import jax.numpy as jnp

T = jaxlie.SE3.identity()
delta = jnp.array([0.01, 0.0, 0.0, 0.0, 0.0, 0.001])
T_updated = jaxlie.SE3.exp(delta) @ T
```

In addition, **GTSAM** embeds $SE(3)$ directly inside `gtsam::Pose3`, handling tangent-space perturbations and updates automatically during factor graph optimization without separate boilerplate.

> **Further reading**
> - [State Estimation for Robotics, Ch.7-8 (Barfoot)](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf) — Covers Lie groups from a robotics state-estimation viewpoint; Ch.8 applies them to pose estimation.
> - [A micro Lie theory for state estimation in robotics (Sola et al., arXiv:1812.01537)](https://arxiv.org/abs/1812.01537) — Concise summary of the Lie theory needed for state estimation.
> - [TUM Multiple View Geometry, Ch.2 — Rigid Body Motion](https://cvg.cit.tum.de/teaching/online/mvg) — Lectures by Daniel Cremers visually explaining SO(3) and SE(3).
> - [Sophus GitHub](https://github.com/strasdat/Sophus) — C++ Lie-group library; reading the headers clarifies the exact conventions.
> - [Jinyong Jeong's blog — SE(3) and SO(3) transformation](https://jinyongjeong.github.io/2016/06/07/se3_so3_transformation/) — Systematic walkthrough of SE(3) and SO(3) starting from GL(3) and O(3) (in Korean).
> - [T-Robotics: Lie Group Formulation for Robot Mechanics](http://t-robotics.blogspot.com/2015/07/lie-group-formulation-for-robot.html) — Summarizes Lie-group formulations for robot mechanics (in Korean).

## 3.6 Advanced: Factor Graph

Section 3.5 showed how to update a single pose $T \in SE(3)$ on a manifold. Real SLAM, however, must estimate hundreds to tens of thousands of poses and landmarks at once, all coupled by wheel odometry, camera feature reprojection, IMU integration, and loop closures. A **factor graph** is the standard back-end framework in modern SLAM that organizes this large probabilistic optimization problem into a sparse graph for fast solving.

### 3.6.1 What Is a Factor Graph

A factor graph is a bipartite graph alternating between two types of nodes:

- **Variable nodes**: the unknown states to be estimated, such as robot poses ($x_1, x_2, \ldots$) and 3D landmark positions ($l_1, l_2, \ldots$).
- **Factor nodes**: probabilistic constraints or sensor measurements connecting subsets of variables, where each factor defines a local error term (cost function) over the variables it touches.

From a probabilistic viewpoint, the joint posterior over all variables factorizes cleanly into a product of all local factor functions:

```
p(X | Z) proportional to  prod_i  f_i(X_i)
```

where $X_i$ denotes the small subset of variables directly connected to factor $f_i$. As seen in §3.3.3, taking the negative logarithm in MAP estimation turns this product into a sum, immediately yielding a weighted nonlinear least-squares problem:

```
X* = argmin_X  sum_i  ||e_i(X_i)||^2_{Sigma_i}
```

Here $e_i$ is the residual function comparing predicted and measured values, and $\Sigma_i$ is the measurement covariance of that sensor. In effect, this minimizes the sum of squared Mahalanobis distances (§3.3.1) across all factors.

### 3.6.2 Expressing SLAM as a Factor Graph

Common factors used when assembling a SLAM graph include:

| Factor | Role |
|---|---|
| Prior factor | Encodes prior information on the initial pose (for example, anchoring the start at the origin). |
| Odometry factor | Relative transformation between consecutive poses from wheel odometry or similar sensors. |
| Landmark observation factor | Measurement observing a landmark from a pose, such as reprojection error. |
| Loop closure factor | Added when revisiting a previously seen place; key to correcting drift across the whole trajectory. |
| IMU preintegration factor | Summarizes high-rate IMU measurements between two keyframes into a single factor. |

Connecting these factors along a trajectory produces a sparse graph like the following:

```
 [prior]---x1---[odom]---x2---[odom]---x3
                  |                      |
              [landmark]            [landmark]
                  |                      |
                  l1                     l2

            x3 ---[loop closure]--- x1
```

As the robot moves forward, odometry and landmark observation factors attach sequentially and error gradually accumulates. When pose $x_3$ recognizes the previously visited location $x_1$ and adds a `loop closure` factor, the entire graph pulls tight like a spring network and corrects accumulated drift all at once. Once each factor holds its measurement and noise model (covariance), a Gauss-Newton or LM solver optimizes the entire graph jointly.

### 3.6.3 Solving: Variable Elimination and the Bayes Tree

Optimizing a factor graph requires repeatedly solving the linear normal equation `H d = -b` (where $H$ is the approximate Hessian and $b$ is the gradient). With tens of thousands of robot poses and landmarks, treating $H$ as a dense matrix would take $O(n^3)$ time per inversion and make real-time operation impossible. Fortunately, because each factor connects only the few variables it touches, most entries of $H$ are `0` (sparse). Exploiting this sparsity relies on three mechanisms:

- **Variable elimination**: Solving the system by eliminating variables one by one, which corresponds exactly to sparse Cholesky factorization in linear algebra. Turning zeros into non-zeros during elimination is called **fill-in**; the elimination order determines how much fill-in occurs and governs overall runtime.
- **Variable ordering**: To minimize fill-in, sparsely connected variables should be eliminated first. Ordering heuristics such as COLAMD (Column Approximate Minimum Degree) are standard in practice.
- **Bayes tree**: Proposed by Kaess et al. (WAFR 2010) and forming the core data structure of iSAM2 (Kaess et al., IJRR 2012), the Bayes tree converts the Bayes net produced by variable elimination into a tree. When a new sensor measurement appends a factor at the end of the graph, only the affected subtree needs re-elimination rather than resolving the entire graph from scratch.

Even in real-time SLAM where new factors attach every frame, incremental updates reuse prior computation to maintain millisecond-level response times. This additive sparse structure of the information matrix also connects directly to the information filter in §3.10.

> **Further reading**
> - [Factor Graphs and GTSAM (Dellaert & Kaess)](https://gtsam.org/tutorials/intro.html) — Official GTSAM tutorial explaining how factor graphs are used in SLAM.
> - [Factor Graphs for Robot Perception (Dellaert & Kaess, 2017)](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.pdf) — Monograph-length review published in Foundations and Trends in Robotics.
> - [CMU 16-833 Lecture Notes](https://www.cs.cmu.edu/~kaess/teaching/16833/) — Michael Kaess's SLAM lectures covering factor graphs and iSAM2 in depth.

> **Exercise**: [Factor Graph Visualization](https://alexjunholee.github.io/robotics-practice/app.html#factor_graph_viz)
> Construct variable nodes and factor nodes directly and observe how graph structure affects optimization.

### 3.6.4 Implementing Pose Graph Optimization with Ceres Solver

While GTSAM comes with prebuilt SLAM blocks, Google's **Ceres Solver** is a general-purpose nonlinear least-squares solver. In Ceres you write the SLAM factor classes yourself, which in return lets you inspect and control every detail from residual computation to automatic differentiation and manifold handling at the code level. The excerpt below is taken from Ceres' official `pose_graph_3d` example ([pose_graph_3d_error_term.h](https://github.com/ceres-solver/ceres-solver/blob/master/examples/slam/pose_graph_3d/pose_graph_3d_error_term.h)). It omits the `Create()` factory function and member variable declarations, so it does not compile standalone.

**Defining the Error Term:**

Given a measured relative transformation `t_ab_measured` between two poses $a$ and $b$ (positions `p_a`, `p_b` and orientations `q_a`, `q_b`), define a residual function measuring how far the current estimates deviate from the measurement:

```cpp
class PoseGraph3dErrorTerm {
 public:
  PoseGraph3dErrorTerm(Pose3d t_ab_measured,
                       Eigen::Matrix<double, 6, 6> sqrt_information)
      : t_ab_measured_(std::move(t_ab_measured)),
        sqrt_information_(std::move(sqrt_information)) {}

  template <typename T>
  bool operator()(const T* const p_a_ptr, const T* const q_a_ptr,
                  const T* const p_b_ptr, const T* const q_b_ptr,
                  T* residuals_ptr) const {
    // Wrap raw parameter pointers with Eigen types
    Eigen::Map<const Eigen::Matrix<T, 3, 1>> p_a(p_a_ptr);
    Eigen::Map<const Eigen::Quaternion<T>> q_a(q_a_ptr);
    Eigen::Map<const Eigen::Matrix<T, 3, 1>> p_b(p_b_ptr);
    Eigen::Map<const Eigen::Quaternion<T>> q_b(q_b_ptr);

    // Compute the estimated relative transformation
    Eigen::Quaternion<T> q_a_inverse = q_a.conjugate();
    Eigen::Quaternion<T> q_ab_estimated = q_a_inverse * q_b;
    Eigen::Matrix<T, 3, 1> p_ab_estimated = q_a_inverse * (p_b - p_a);

    // Difference from the measurement
    Eigen::Quaternion<T> delta_q =
        t_ab_measured_.q.cast<T>() * q_ab_estimated.conjugate();

    // residual = [position_error; orientation_error]
    Eigen::Map<Eigen::Matrix<T, 6, 1>> residuals(residuals_ptr);
    residuals.block<3,1>(0,0) = p_ab_estimated - t_ab_measured_.p.cast<T>();
    residuals.block<3,1>(3,0) = T(2.0) * delta_q.vec();

    // Apply the information matrix (inverse of covariance)
    residuals.applyOnTheLeft(sqrt_information_.cast<T>());
    return true;
  }
};
```

Four implementation details stand out in this code:

- **`template <typename T>`**: Ceres invokes this operator with `T=double` when evaluating residuals and with dual numbers `T=Jet<double>` when automatic differentiation (AutoDiff) needs Jacobians.
- **`sqrt_information`**: To normalize errors by uncertainty, compute the Cholesky factor (`information.llt().matrixL()`) of the inverse covariance (information matrix) and left-multiply the residual; then $\|r\|^2$ minimized by the solver equals the squared Mahalanobis distance.
- **`AutoDiffCostFunction` dimensions**: `<PoseGraph3dErrorTerm, 6, 3, 4, 3, 4>` specifies a 6D output residual and input parameter blocks `pos_a` (3), `quat_a` (4), `pos_b` (3), and `quat_b` (4).
- **`SetManifold`**: Because a quaternion stores 4 parameters for 3 degrees of freedom, attaching `EigenQuaternionManifold` (`LocalParameterization` in older APIs) constrains updates to the tangent space from §3.5.

**Building the Problem:**

With the error term defined, iterate over all edge constraints (`constraints`) to register residual blocks and the quaternion manifold in `ceres::Problem`. Without fixing the first pose, the entire graph can float freely in space (gauge freedom), so `SetParameterBlockConstant` anchors the reference pose:

```cpp
ceres::Problem problem;
ceres::LossFunction* loss_function = nullptr;  // HuberLoss etc. if robust loss is needed
ceres::Manifold* quaternion_manifold = new ceres::EigenQuaternionManifold;

for (const auto& constraint : constraints) {
    ceres::CostFunction* cost_function =
        PoseGraph3dErrorTerm::Create(constraint.t_be, sqrt_information);
    problem.AddResidualBlock(cost_function, loss_function,
                              pose_begin.p.data(), pose_begin.q.coeffs().data(),
                              pose_end.p.data(), pose_end.q.coeffs().data());
    problem.SetManifold(pose_begin.q.coeffs().data(), quaternion_manifold);
    problem.SetManifold(pose_end.q.coeffs().data(), quaternion_manifold);
}

// Fix the first pose (remove gauge freedom)
problem.SetParameterBlockConstant(poses.begin()->second.p.data());
problem.SetParameterBlockConstant(poses.begin()->second.q.coeffs().data());
```

**Solving:**

Finally, select a sparse linear solver option (`SPARSE_NORMAL_CHOLESKY`) and call `ceres::Solve`:

```cpp
ceres::Solver::Options options;
options.max_num_iterations = 200;
options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
ceres::Solver::Summary summary;
ceres::Solve(options, &problem, &summary);
```

`SPARSE_NORMAL_CHOLESKY` suits sparsely connected pose-graph problems. By contrast, in bundle adjustment where 3D point variable blocks can be eliminated first via the Schur complement, `SPARSE_SCHUR` is much faster. The table below summarizes when to choose GTSAM vs. Ceres in real projects:

**GTSAM vs. Ceres comparison**

| | GTSAM | Ceres |
|---|---|---|
| Character | SLAM-specialized | General-purpose nonlinear least squares |
| Built-ins | Predefined factors such as `BetweenFactor` and `PriorFactor` | No built-in SLAM factors; user defines cost functions |
| Incremental optimization | Incremental solving via iSAM2 | No built-in incremental solver like iSAM2 |
| Manifold | Built-in Lie-group support | Configured manually via `LocalParameterization` / `Manifold` |
| Best suited for | Building SLAM systems | Custom structures, large-scale BA |

> **Further reading**
> - [Official Ceres Solver pose_graph_3d example](https://ceres-solver.googlesource.com/ceres-solver/+/master/examples/slam/pose_graph_3d/) — Complete version of the code above.
> - [Ceres Solver Tutorial](http://ceres-solver.org/tutorial.html) — Explains AutoDiff and Manifold concepts.
> - [Jinyong Jeong's blog — Ceres Solver Tutorial](https://jinyongjeong.github.io/2023/07/22/Ceres_tutorial/) — Ceres Solver slides and GitHub hands-on code for nonlinear optimization beginners (in Korean).

## 3.7 Advanced: Robust Estimation

Least squares and factor graphs so far assume sensor errors follow a clean Gaussian distribution. In real environments, however, robots inevitably encounter completely mismatched keypoints (false matches), moving pedestrians or vehicles, and transient sensor glitches. Even a single **outlier** lying far outside normal bounds severely distorts squared-error optimization. **Robust estimation** prevents such corrupted measurements from ruining the overall estimate.

### 3.7.1 Why It's Needed

Standard least squares minimizes the squared residual $\rho(r) = r^2$. Because both the cost ($r^2$) and its gradient ($2r$) grow rapidly with error, one extreme outlier pulls the solution much harder than a hundred honest measurements.

In practical SLAM deployments, this fragility leads to severe failures:
- A single false loop closure caused by similar-looking corridors can warp an entire room map.
- A handful of mismatched visual features can ruin bundle adjustment convergence.
- Keypoints tracked on moving people or cars violate the static-background assumption and corrupt the trajectory.

### 3.7.2 M-Estimator

The first defense against outliers replaces the quadratic loss $\rho(r) = r^2$ with an **M-estimator** loss function whose growth flattens or levels off once residuals exceed a threshold:

| M-Estimator | rho(r) | Characteristics |
|---|---|---|
| L2 (standard) | r^2 | Vulnerable to outliers |
| Huber | r^2 (abs(r) <= k), 2k*abs(r) - k^2 (abs(r) > k) | L2 for small residuals, L1 for large residuals; widely supported across solvers |
| Cauchy | c^2 * log(1 + (r/c)^2) | Suppresses outliers more strongly than Huber |
| Geman-McClure | r^2 / (1 + r^2) | Effectively ignores extreme outliers |

In practice, Huber loss often serves as a safe default, preserving Gaussian precision for small errors while capping the influence of large errors at a linear slope. When the outlier fraction is very high or outliers are extreme, Cauchy or Geman-McClure can suppress their gradient all the way toward zero. Threshold parameters $k$ and $c$ should be tuned to the expected residual statistics of clean inliers (such as the standard deviation of pixel reprojection error).

Code integration is straightforward: in Ceres Solver, pass `new ceres::HuberLoss(k)` or `new ceres::CauchyLoss(c)` as the second argument to `AddResidualBlock`, while in GTSAM you wrap the noise model with `gtsam::noiseModel::mEstimator::Huber`.

> **Exercise**: [M-Estimator comparison](https://alexjunholee.github.io/robotics-practice/app.html#m_estimator)
> Interactively compare how cost functions such as L2, Huber, Cauchy, and Geman-McClure respond to outliers.

### 3.7.3 RANSAC and Variants

While an M-estimator is a continuous defense that downweights large residuals during optimization, **RANSAC (Random Sample Consensus)** is a combinatorial algorithm that cleanly separates **inliers** from **outliers** and fits the model using clean data alone. In particular, when no initial estimate is available or outliers make up nearly half of the data, RANSAC survives far better than M-estimators.

**Basic RANSAC algorithm:**
1. Randomly draw the minimal number of samples required to determine the model, such as 2 points for a line or 4 point pairs for a homography.
2. Fit a candidate model from that minimal sample.
3. Measure errors across the full dataset and count the inliers falling within a tolerance threshold.
4. Repeat steps 1–3 for a fixed number of trials and keep the model supported by the most inliers.
5. Finally, re-fit the selected model accurately using all of its inliers.

Basic RANSAC is simple and effective, though random sampling requires more iterations when outlier rates are high and results depend sensitively on the inlier threshold. Several variants are widely used in practice to address this:

| Variant | Core idea | Trade-off |
|---|---|---|
| RANSAC (basic) | Random minimal samples across iterations | Simple and easy to implement, but sensitive to threshold and iteration count |
| PROSAC | Prioritizes high-scoring matches first | Converges faster, though it relies on the quality of prior matching scores |
| Lo-RANSAC | Adds local optimization when a new best model is found | Higher accuracy; 2–3x faster in the original paper due to needing fewer samples |
| MAGSAC++ | Marginalizes over noise scale sigma with soft inlier/outlier weighting | Nearly parameter-free, with higher compute cost |

In OpenCV, calling `cv::findHomography` or `cv::findFundamentalMat` with the `cv::USAC_MAGSAC` flag gives immediate access to MAGSAC++.

> **Further reading**
> - [State Estimation for Robotics, Ch.5 — Biases, Correspondences, and Outliers (Barfoot)](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf) — Practical chapter covering biases, data association, and outliers.
> - [Hartley & Zisserman, Ch.4 — Estimation: 2D Projective Transforms](https://www.robots.ox.ac.uk/~vgg/hzbook/) — Textbook exposition of RANSAC (originally proposed by Fischler & Bolles, 1981) and robust estimation theory.
> - [Dark Programmer — Understanding RANSAC and Its Use in Image Processing](https://darkpgmr.tistory.com/61) — Explains RANSAC mechanics, threshold selection, and iteration count calculation (in Korean).
> - [Jinyong Jeong's blog — Jacobian Computation in Bundle Adjustment](https://jinyongjeong.github.io/2020/03/01/Jacobian_of_BA/) — Derives BA reprojection-error Jacobians with Lie algebra and quaternions, including handwritten derivations (in Korean).

> **Exercise**: [RANSAC Visualization](https://alexjunholee.github.io/robotics-practice/app.html#ransac)
> Step through how RANSAC classifies inliers and outliers and fits a model on data containing outliers.

## 3.8 Advanced: Information Theory Basics

The techniques so far solve the passive problem of estimating the current state from given sensor data. Active SLAM and autonomous exploration ask, "Where should the robot move and look next to reduce its uncertainty as quickly as possible?" **Information theory** quantifies uncertainty and compares the value of information.

First, **Shannon entropy** measures the uncertainty of a random variable $X$, i.e., the average amount of surprise:

```
H(X) = -sum  p(x) log p(x)
```

Sharply concentrated distributions have low entropy, whereas spread-out, uncertain distributions have high entropy. For a Gaussian distribution, a larger covariance determinant (volume of the uncertainty ellipsoid) corresponds to higher entropy.

To measure how different two probability distributions $p$ and $q$ are, we use **Kullback-Leibler (KL) divergence**:

```
D_KL(p || q) = sum  p(x) log(p(x) / q(x))
```

Because KL divergence is asymmetric ($D_{KL}(p\|q) \neq D_{KL}(q\|p)$), it is not a strict distance metric, yet it has a clear interpretation as the amount of information lost when approximating true distribution $p$ with $q$. It also appears frequently in variational inference and policy constraints in reinforcement learning.

The concept used most directly in Active SLAM is **mutual information**, which measures how much observing another variable $Y$ reduces uncertainty about a target variable $X$:

```
I(X; Y) = H(X) - H(X|Y)
```

Since $H(X)$ is the uncertainty before observation and $H(X|Y)$ is the remaining uncertainty afterward, their difference $I(X; Y)$ equals the net information about $X$ gained from observing $Y$.

The action-selection problem in Active SLAM can be formulated directly with this equation. Letting $Z_a$ be the expected observation for candidate action $a$ and $X$ be the map and robot state, the optimal action $a^*$ maximizing expected information gain is chosen as:

```
a* = argmax_a  I(X; Z_a)  =  argmax_a  [ H(Z_a) - H(Z_a | X) ]
```

In other words, trajectories that illuminate unexplored, uncertain regions of the map or revisit prior landmarks for loop closures that shrink overall trajectory variance naturally receive higher scores.

> **Further reading**
> - [Elements of Information Theory (Cover & Thomas)](https://onlinelibrary.wiley.com/doi/book/10.1002/047174882X) — Standard textbook on information theory.
> - Placed et al., "A Survey on Active Simultaneous Localization and Mapping: State of the Art and New Frontiers" (IEEE T-RO 2023) — Survey detailing how information theory is used in Active SLAM.

> **Technical Timeline: robotics math and optimization**
> - **~2005**: State estimation centered on Kalman filters (EKF). Linear approximation suited small-scale problems, but covariance update costs grew with the number of landmarks and limited large-scale real-time SLAM.
> - **2006~2015**: Factor-graph optimization (iSAM, g2o, GTSAM) emerged. Exploiting sparse matrix structure enabled efficient solving of large-scale SLAM problems, establishing Lie groups and Lie algebras as standard tools across the community.
> - **2016~2019**: Sliding-window and incremental optimization became standard backbones for real-time VIO and LiDAR odometry, while open-source nonlinear least-squares libraries such as Ceres Solver spread widely across academia and industry.
> - **2020~**: The era of differentiable programming. Automatic differentiation in PyTorch and JAX opened the path to end-to-end optimization. Differentiable rendering methods such as NeRF (ECCV 2020) and 3D Gaussian Splatting (SIGGRAPH 2023) replaced hand-derived Jacobians with auto-diff, alongside differentiable optimization libraries such as Meta's Theseus.

---

## 3.9 Advanced: Bayes Filter

Source: Thrun, Burgard, Fox (2005) *Probabilistic Robotics*, Ch.2 (Recursive State Estimation).

The factor graph in §3.6 holds onto the entire history of poses and landmarks and optimizes them jointly, an approach called smoothing. By contrast, the **Bayes filter** performs recursive filtering. It marginalizes out past states step by step and updates only the current belief of where the robot is right now in real time. Applying Bayes' rule (§3.3.2) recursively along the time axis yields this filter.

### 3.9.1 State and the Markov Assumption

The **state** $x_t$ collects all variables summarizing the condition of the robot and its environment at time $t$. $x_t$ is called a **complete state** when knowing it alone suffices to predict the future $x_{t+1}$, without inspecting earlier trajectories ($x_{0:t-1}$), past measurements ($z_{1:t}$), or past controls ($u_{1:t}$). In that case, the system satisfies the **Markov property**:

$$p(x_{t+1} \mid x_t,\, x_{0:t-1},\, z_{1:t},\, u_{1:t+1}) = p(x_{t+1} \mid x_t,\, u_{t+1})$$

Under this assumption, $x_t$ acts as a sufficient statistic for the entire past history.

In robotics, state variables fall into several categories. Along the time axis, states can be dynamic (robot pose, velocity) or static (wall geometry, landmark coordinates); by value type, they can be continuous (3D pose), discrete (door open/closed, sensor failure flags), or hybrid combinations of both. In practice, a truly complete state is unattainable, so deployed filters operate on an approximation. Violations of the Markov assumption typically stem from unmodeled friction or kinematics, calibration errors, and discretization approximations.

### 3.9.2 Environment Interaction: Measurements and Controls

A robot interacts with its environment through two distinct streams of data:

- **Measurement data** $z_t$: sensory observations delivered by the environment to the robot (such as LiDAR range scans or camera images); readings arriving during $(t-1, t]$ provide information about the environment and reduce state uncertainty.
- **Control data** $u_t$: motion commands applied by the robot onto the environment (such as wheel velocity commands or steering inputs); because real motion suffers from noise such as wheel slip, predicting state evolution under control typically increases uncertainty.

Sequences accumulated from time $t_1$ to $t_2$ are written as:

$$z_{t_1:t_2} = z_{t_1},\, z_{t_1+1},\, \ldots,\, z_{t_2} \qquad u_{t_1:t_2} = u_{t_1},\, \ldots,\, u_{t_2}$$

**Odometry is treated as control data.** Although wheel encoders are physically sensors, they measure incremental state change ("how far the robot moved from its previous state") rather than environmental structure, so probabilistic models treat them as $u_t$. Even a do-nothing command (`do_nothing`) counts as a control input in *Probabilistic Robotics* (PR) to keep the equations consistent, since the state can still evolve through dynamics or environmental changes while stationary.

### 3.9.3 Defining Belief

Because the true state $x_t$ cannot be observed directly, the robot maintains an internal posterior probability distribution over it from all measurements $z_{1:t}$ and controls $u_{1:t}$, called its **belief**:

$$\text{bel}(x_t) = p(x_t \mid z_{1:t},\, u_{1:t})$$

To separate one cycle into two steps, the **predicted belief** computed after applying control $u_t$ but before incorporating the new measurement $z_t$ is written with an overbar ($\overline{\text{bel}}$):

$$\overline{\text{bel}}(x_t) = p(x_t \mid z_{1:t-1},\, u_{1:t})$$

Updating $\overline{\text{bel}}(x_t)$ with $z_t$ to obtain $\text{bel}(x_t)$ is the **correction** (or **measurement update**) step. As noted in PR §2.3.4, even a GPS receiver outputs a noisy measurement rather than the true pose itself, so the robot's belief always remains a probability distribution inferred from measurements.

### 3.9.4 Generative Laws: Motion Model and Measurement Model

The complete-state (Markov) assumption implies two conditional independence laws governing how states evolve and generate observations:

$$p(x_t \mid x_{0:t-1},\, z_{1:t-1},\, u_{1:t}) = p(x_t \mid x_{t-1},\, u_t) \quad \text{(motion model)}$$

$$p(z_t \mid x_{0:t},\, z_{1:t-1},\, u_{1:t}) = p(z_t \mid x_t) \quad \text{(measurement model)}$$

Because $x_{t-1}$ summarizes all earlier history, the next state depends only on $x_{t-1}$ and the latest control $u_t$, while the current measurement $z_t$ depends only on the current state $x_t$. Under time-invariance, these models simplify to $p(x' \mid u, x)$ and $p(z \mid x)$. Together with an initial state prior $p(x_0)$, they form a **complete generative model** structured as a Hidden Markov Model (HMM) or Dynamic Bayes Network (DBN).

### 3.9.5 The General Bayes Filter

The **general Bayes filter** recursively tracks a dynamic state by alternating a **prediction** step (integrating the motion model forward) and a **correction** step (multiplying by the measurement likelihood):

$$\overline{\text{bel}}(x_t) = \int p(x_t \mid u_t,\, x_{t-1})\, \text{bel}(x_{t-1})\, dx_{t-1} \tag{prediction}$$

$$\text{bel}(x_t) = \eta\, p(z_t \mid x_t)\, \overline{\text{bel}}(x_t) \tag{correction}$$

Here $\eta$ is the normalization constant ensuring the total probability integrates to 1, playing the role of $1/P(B)$ in Bayes' rule (§3.3.2). Expressed in algorithmic pseudocode:

```
# Algorithm Bayes_filter (Table 2.1, adapted)
# Input:  bel(x_{t-1}), u_t, z_t
# Output: bel(x_t)

for all x_t do
    # prediction: integrate over x_{t-1} via the motion model
    bel_bar(x_t) = ∫ p(x_t | u_t, x_{t-1}) · bel(x_{t-1}) dx_{t-1}

    # correction: weight by measurement model and normalize
    bel(x_t) = η · p(z_t | x_t) · bel_bar(x_t)
endfor
return bel(x_t)
```

In discrete state spaces, the prediction integral becomes a summation. Every recursion begins from an initial belief $\text{bel}(x_0)$, initialized as a point mass if the starting pose is known exactly or as a uniform distribution if unknown. Because the general integral evaluates in closed form only for tiny discrete spaces or special distributions, practical implementations restrict the distribution to a Gaussian (§3.10 Kalman filters) or approximate the integral with random samples (§3.11 particle filters).

### 3.9.6 Door Estimation: A Worked Example

To see how the abstract equations operate in practice, trace a hand calculation for a robot facing a two-state door (`open` or `closed`), where the integral reduces to a two-term sum.

**Model setup:**

- Measurement model: $p(\text{sense\_open} \mid \text{is\_open}) = 0.6$, $p(\text{sense\_open} \mid \text{is\_closed}) = 0.2$
- Motion model `push`: if already open stays open (probability 1); if closed opens with probability 0.8 (stays closed with probability 0.2)
- Motion model `do_nothing`: deterministic identity leaving the state unchanged
- Initial belief: $\text{bel}(X_0 = \text{open}) = \text{bel}(X_0 = \text{closed}) = 0.5$

**Step 1: $u_1$ = `do_nothing` (apply control)**

Because `do_nothing` causes no state transition, the predicted belief equals the initial belief: $\overline{\text{bel}}(X_1) = (0.5,\; 0.5)$.

**Step 2: $z_1$ = `sense_open` (incorporate measurement)**

The sensor reports `sense_open`. Multiply each predicted belief by its measurement likelihood:

$$\overline{\text{bel}}(X_1 = \text{open}) = 0.5, \quad p(\text{sense\_open} \mid \text{open}) = 0.6$$
$$\overline{\text{bel}}(X_1 = \text{closed}) = 0.5, \quad p(\text{sense\_open} \mid \text{closed}) = 0.2$$

The unnormalized posterior is $(0.6 \times 0.5,\; 0.2 \times 0.5) = (0.30,\; 0.10)$, and multiplying by $\eta = 1/(0.30 + 0.10) = 2.5$ yields:

$$\text{bel}(X_1 = \text{open}) = 0.75, \quad \text{bel}(X_1 = \text{closed}) = 0.25$$

**Step 3: $u_2$ = `push` (apply control)**

The robot pushes the door. The prediction step sums both pathways into each state ("already open + closed and pushed open"):

$$\overline{\text{bel}}(X_2 = \text{open}) = 1 \cdot 0.75 + 0.8 \cdot 0.25 = 0.95$$
$$\overline{\text{bel}}(X_2 = \text{closed}) = 0 \cdot 0.75 + 0.2 \cdot 0.25 = 0.05$$

**Step 4: $z_2$ = `sense_open` (incorporate measurement)**

After pushing, a second `sense_open` reading arrives. Multiplying $(0.95,\; 0.05)$ by the likelihoods gives $(0.6 \times 0.95,\; 0.2 \times 0.05) = (0.570,\; 0.010)$, and normalizing with $\eta = 1/0.580 \approx 1.724$ gives:

$$\text{bel}(X_2 = \text{open}) \approx 0.983, \quad \text{bel}(X_2 = \text{closed}) \approx 0.017$$

| Step | $\text{bel(open)}$ | $\text{bel(closed)}$ |
|------|:-----------------:|:-------------------:|
| Initial | 0.500 | 0.500 |
| After $z_1$ | 0.750 | 0.250 |
| After $u_2$ | 0.950 | 0.050 |
| After $z_2$ | 0.983 | 0.017 |

Even with an imperfect sensor (60% true positive vs. 20% false positive) and a nondeterministic push action, belief converges rapidly onto the true state across a few control–measurement cycles. Whether $0.983$ is safe enough for a robot to drive through depends on application risk thresholds such as collision cost.

### 3.9.7 Mathematical Derivation

Both update equations of §3.9.5 follow directly from Bayes' rule, the law of total probability, and the Markov (complete-state) assumption.

**Correction step derivation:**

Applying Bayes' rule to $\text{bel}(x_t) = p(x_t \mid z_{1:t},\, u_{1:t})$ isolates the latest measurement $z_t$:
$$p(x_t \mid z_{1:t},\, u_{1:t}) = \eta\, p(z_t \mid x_t,\, z_{1:t-1},\, u_{1:t})\, p(x_t \mid z_{1:t-1},\, u_{1:t})$$

Under the complete-state assumption, once $x_t$ is known past measurements and controls carry no extra information, so $p(z_t \mid x_t,\, z_{1:t-1},\, u_{1:t}) = p(z_t \mid x_t)$. The second factor is $\overline{\text{bel}}(x_t)$ by definition, yielding the correction step:
$$\text{bel}(x_t) = \eta\, p(z_t \mid x_t)\, \overline{\text{bel}}(x_t)$$

**Prediction step derivation:**

Expanding $\overline{\text{bel}}(x_t) = p(x_t \mid z_{1:t-1},\, u_{1:t})$ over the previous state $x_{t-1}$ via the law of total probability gives:
$$\overline{\text{bel}}(x_t) = \int p(x_t \mid x_{t-1},\, z_{1:t-1},\, u_{1:t})\, p(x_{t-1} \mid z_{1:t-1},\, u_{1:t})\, dx_{t-1}$$

Under the complete-state assumption, the first factor simplifies to $p(x_t \mid x_{t-1},\, u_t)$. In the second factor, the future control $u_t$ cannot influence the earlier state $x_{t-1}$ and drops out, leaving $\text{bel}(x_{t-1})$:
$$\overline{\text{bel}}(x_t) = \int p(x_t \mid u_t,\, x_{t-1})\, \text{bel}(x_{t-1})\, dx_{t-1}$$

Note that the entire derivation rests on the Markov assumption. If an important variable (such as persistent wheel bias or unmodeled dynamics) is missing from the state vector and breaks the Markov property, the derived filter equations themselves introduce bias.

> **Further reading**
> - [Thrun, Burgard, Fox — Probabilistic Robotics (2005)](http://probabilistic-robotics.org/) — Ch.2 is the primary source for this section, presenting the algorithm, examples, and full derivation.
> - [Cyrill Stachniss — Bayes Filter Lecture (YouTube)](https://www.youtube.com/watch?v=0lKHFJpaZvE) — Cyrill Stachniss's Bayes filter lecture (2020).

---

## 3.10 Advanced: Gaussian Filters (KF, EKF, IF)

Source: Thrun, Burgard, Fox (2005) *Probabilistic Robotics*, Ch.3 (Gaussian Filters).

While the Bayes filter of §3.9 accommodates arbitrary distributions, its continuous integrals rarely evaluate in closed form. **Gaussian filters** overcome this by restricting belief at every time step to a multivariate Gaussian $\mathcal{N}(\mu_t, \Sigma_t)$. The Kalman filter (KF), extended Kalman filter (EKF), and information filter (IF) all live within this family, preserving the exact prediction–correction structure of §3.9 while replacing general integrals with matrix algebra.

### 3.10.1 Kalman Filter

#### Linear Gaussian System Assumptions

For the Bayes recursion to preserve Gaussianity exactly at every step, the system must satisfy three **linear-Gaussian assumptions**:

**State transition (motion model):**
$$x_t = A_t x_{t-1} + B_t u_t + \varepsilon_t, \quad \varepsilon_t \sim \mathcal{N}(0, R_t)$$

Here $A_t$ is the $n \times n$ state-transition matrix, $B_t$ is the $n \times m$ control-input matrix, and $R_t$ is the process-noise covariance.

**Measurement model:**
$$z_t = C_t x_t + \delta_t, \quad \delta_t \sim \mathcal{N}(0, Q_t)$$

Here $C_t$ is the $k \times n$ measurement matrix and $Q_t$ is the measurement-noise covariance.

**Initial belief:**
$$\text{bel}(x_0) = \mathcal{N}(\mu_0, \Sigma_0)$$

Under these three conditions, both transition and observation densities are Gaussian:
$$p(x_t \mid u_t, x_{t-1}) = \mathcal{N}(x_t;\; A_t x_{t-1} + B_t u_t,\; R_t)$$
$$p(z_t \mid x_t) = \mathcal{N}(z_t;\; C_t x_t,\; Q_t)$$

and by Gaussian closure, $\text{bel}(x_t)$ remains strictly Gaussian forever.

#### Kalman Filter Algorithm

Because a Gaussian is completely specified by its mean and covariance $(\mu_t, \Sigma_t)$, the Kalman filter executes one full Bayes recursion in just five matrix equations: two lines for prediction and three for measurement correction.

```
# Algorithm Kalman_filter (Table 3.1, adapted)
# Input:  μ_{t-1}, Σ_{t-1}, u_t, z_t
# Output: μ_t, Σ_t

# --- prediction ---
1: μ̄_t = A_t μ_{t-1} + B_t u_t          # state prediction: apply motion model
2: Σ̄_t = A_t Σ_{t-1} A_t^T + R_t        # covariance prediction: uncertainty grows

# --- correction ---
3: K_t  = Σ̄_t C_t^T (C_t Σ̄_t C_t^T + Q_t)^{-1}   # Kalman gain
4: μ_t  = μ̄_t + K_t (z_t - C_t μ̄_t)    # correct mean using innovation
5: Σ_t  = (I - K_t C_t) Σ̄_t             # covariance shrinks

return μ_t, Σ_t
```

Lines 1–2 propagate the prior through the motion model, expanding covariance via $R_t$. Lines 3–5 fuse the incoming measurement $z_t$ to contract covariance and shift the mean:
- **Kalman gain $K_t$**: Acts as the optimal weighting factor between prediction and observation. High measurement noise $Q_t$ shrinks $K_t$ so the filter discounts noisy sensors, whereas large prediction uncertainty $\bar\Sigma_t$ increases $K_t$ so the filter leans more heavily on the new measurement.
- **Innovation $z_t - C_t \bar\mu_t$**: The difference between the sensor value expected from the predicted state and the actual measurement. If this difference is zero, the prediction matched exactly and the mean does not move. Meanwhile, the actual measurement $z_t$ does not enter line 5's covariance update at all; knowing how accurately each sensor measures suffices to compute how fast uncertainty shrinks, independent of the measurement value itself.

#### 1D KF Illustration: How Information Combines

Tracking a robot's 1D position across one cycle illustrates the geometry behind these five equations:

- **Prior $\text{bel}(x_{t-1})$**: Starts as a relatively narrow Gaussian representing confidence from the previous step.
- **After prediction**: Applying motion and adding process noise ($\bar\Sigma_t = A_t \Sigma_{t-1} A_t^T + R_t$) shifts and flattens the Gaussian.
- **Measurement $z_t$**: Arrives as a separate Gaussian centered on the sensor reading, with width governed by $Q_t$.
- **After correction**: Multiplying the predicted and measurement Gaussians yields a posterior curve narrower than *either* input alone, with its mean at their precision-weighted average.
- As the robot continues moving and sensing, motion repeatedly widens variance while measurements repeatedly narrow it.

In this way, state estimation follows the rhythm of prediction spreading uncertainty and correction narrowing it as information arrives. This intuition carries over directly to the EKF (§3.10.2), the particle filter (§3.11.3), and EKF localization in Ch.14 §14.7.3.

<!-- DEMO: kalman_1d_illustration.html -->

#### Mathematical Derivation of the KF (Key Steps)

The five Kalman filter equations are the exact closed-form evaluation of the Bayes filter integrals (§3.9.5) under linear-Gaussian assumptions:

**Part 1 (Prediction).** In the prediction integral, the combined exponent $L_t$ is quadratic in both $x_{t-1}$ and $x_t$. Completing the square to isolate the terms quadratic in $x_{t-1}$ allows the integral over $x_{t-1}$ to evaluate to a constant absorbed into $\eta$. Reading off the linear and quadratic coefficients in the remaining $x_t$ exponent directly recovers $\bar\mu_t = A_t \mu_{t-1} + B_t u_t$ and $\bar\Sigma_t = A_t \Sigma_{t-1} A_t^T + R_t$.

**Part 2 (Measurement update).** In the correction step, multiplying two Gaussians gives $\text{bel}(x_t) \propto \exp\{-J_t\}$, where differentiating $J_t$ yields the posterior precision $\Sigma_t^{-1} = C_t^T Q_t^{-1} C_t + \bar\Sigma_t^{-1}$. Inverting an $n \times n$ matrix directly scales poorly in high-dimensional states, so applying the **matrix inversion lemma** (Woodbury identity) rewrites the gain as:
$$K_t = \bar\Sigma_t C_t^T (C_t \bar\Sigma_t C_t^T + Q_t)^{-1}$$
which requires inverting only a $k \times k$ matrix in measurement space, saving substantial compute whenever $k \ll n$.

**Complexity:** Each cycle runs in $O(k^{2.8} + n^2)$ operations, where $k$ is the measurement dimension and $n$ is the state dimension.

Note that the EKF (§3.10.2) is derived by the exact same completing-the-square decomposition and Woodbury identity, only with linearization added. Moreover, the algebraic structure of adding $C_t^T Q_t^{-1} C_t$ to $\Sigma_t^{-1}$ is essentially the same as adding a measurement factor to the Gauss-Newton normal equations in §3.6.

### 3.10.2 Extended Kalman Filter (EKF)

#### Extension to Nonlinear Systems

Physical robots rarely obey linear equations. Driving a wheeled robot while turning by an angle $\theta$ introduces $\cos\theta$ and $\sin\theta$, and LiDAR and cameras project Cartesian coordinates into range-bearing or pixel coordinates. Both the motion model $g$ and the measurement model $h$ therefore become nonlinear functions:

$$x_t = g(u_t, x_{t-1}) + \varepsilon_t, \quad \varepsilon_t \sim \mathcal{N}(0, R_t)$$
$$z_t = h(x_t) + \delta_t, \quad \delta_t \sim \mathcal{N}(0, Q_t)$$

Passing a Gaussian through a nonlinear function generally produces a skewed, non-Gaussian distribution. The **extended Kalman filter (EKF)** keeps the distribution Gaussian by taking a **first-order Taylor expansion** around the current mean, linearizing $g$ around $\mu_{t-1}$ and $h$ around $\bar\mu_t$:

$$g(u_t, x_{t-1}) \approx g(u_t, \mu_{t-1}) + G_t (x_{t-1} - \mu_{t-1})$$

$$G_t := \frac{\partial g(u_t, x_{t-1})}{\partial x_{t-1}}\bigg|_{\mu_{t-1}} \quad (n \times n \text{ Jacobian})$$

$$h(x_t) \approx h(\bar\mu_t) + H_t (x_t - \bar\mu_t)$$

$$H_t := \frac{\partial h(x_t)}{\partial x_t}\bigg|_{\bar\mu_t} \quad (k \times n \text{ Jacobian})$$

The accuracy of this first-order tangent-plane approximation depends on two factors: curvature and uncertainty spread. The more strongly $g$ and $h$ curve, and the larger the current belief variance, the wider the gap between the tangent plane and the true surface. Accordingly, the EKF works most reliably when tracking regions with relatively small uncertainty.

#### EKF Algorithm

Once $g$ and $h$ are linearized locally, turning the KF into the EKF simply substitutes the nonlinear functions into the mean updates and their Jacobians $G_t, H_t$ into the covariance updates:

```
# Algorithm Extended_Kalman_filter (Table 3.3, adapted)
# Input:  μ_{t-1}, Σ_{t-1}, u_t, z_t
# Output: μ_t, Σ_t

# --- prediction ---
1: μ̄_t = g(u_t, μ_{t-1})                         # nonlinear motion model
2: Σ̄_t = G_t Σ_{t-1} G_t^T + R_t                  # covariance propagated through Jacobian

# --- correction ---
3: K_t  = Σ̄_t H_t^T (H_t Σ̄_t H_t^T + Q_t)^{-1}  # Kalman gain (H_t substituted in)
4: μ_t  = μ̄_t + K_t (z_t - h(μ̄_t))               # nonlinear predicted measurement
5: Σ_t  = (I - K_t H_t) Σ̄_t

return μ_t, Σ_t
```

Comparing line by line against §3.10.1, only the two mean predictions switch from linear products to nonlinear evaluations: line 1 replaces $A_t \mu_{t-1} + B_t u_t$ with $g(u_t, \mu_{t-1})$, and line 4 replaces $C_t \bar\mu_t$ with $h(\bar\mu_t)$. Covariance updates and gain computation simply swap $A_t \to G_t$ and $C_t \to H_t$.

#### Derivation Summary and Practical Comparison

Following the exact same quadratic-splitting and inversion-lemma recipe as §3.10.1 on the Taylor-linearized models yields:
$$\bar\mu_t = g(u_t, \mu_{t-1}), \quad \bar\Sigma_t = G_t \Sigma_{t-1} G_t^T + R_t$$
$$\mu_t = \bar\mu_t + K_t (z_t - h(\bar\mu_t)), \quad \Sigma_t = (I - K_t H_t) \bar\Sigma_t, \quad K_t = \bar\Sigma_t H_t^T (H_t \bar\Sigma_t H_t^T + Q_t)^{-1}$$

The EKF has long been a mainstay of SLAM and IMU fusion, and still sees active deployment in MSCKF-based VIO on resource-constrained drones and mobile devices. When nonlinearity is strong, several variants are widely used in practice to go beyond first-order linearization:

- **UKF (Unscented KF):** Propagates a deterministic cloud of sigma points through the true nonlinear functions, capturing higher-order moments without needing hand-derived Jacobians.
- **IEKF (Iterated EKF):** Re-linearizes $h$ iteratively around the updated estimate, reducing linearization error when measurements are strongly nonlinear.
- **LIEKF (Left-Invariant EKF):** For states living on $SO(3)$ or $SE(3)$, linearizes errors directly as invariant errors on the Lie group (§3.5), preserving consistency even when orientation uncertainty is large.

Both EKF localization (§14.7.3) and IEKF/MSCKF pipelines in Ch.14 build directly on this five-line algorithmic skeleton. Once you identify $g$, $h$, and their Jacobians $G_t, H_t$, the sensor-fusion code in Ch.14 reads cleanly on top of this backbone. By contrast, IMU preintegration in §14.10 belongs to factor-graph optimization rather than filtering, compressing IMU readings between keyframes into a single factor.

### 3.10.3 Information Filter (IF)

#### Canonical Form: $(\Omega, \xi)$

Both the KF and EKF parameterize a Gaussian by its moments, $(\mu, \Sigma)$ (moments parameterization). The **information filter (IF)** represents the exact same Gaussian distribution in the opposite coordinate system (canonical parameterization), using the **information matrix** $\Omega$ (the inverse covariance) and the **information vector** $\xi$:

$$\Omega = \Sigma^{-1}, \quad \xi = \Sigma^{-1} \mu$$

Converting back to moments simply inverts $\Omega$: $\Sigma = \Omega^{-1}$ and $\mu = \Omega^{-1} \xi$.

In canonical coordinates, the negative log-likelihood of the Gaussian becomes a clean quadratic form in the state $x$:

$$p(x) = \eta \exp\!\left\{-\tfrac{1}{2} x^T \Omega x + x^T \xi\right\}$$

$$-\log p(x) = \mathrm{const} + \tfrac{1}{2} x^T \Omega x - x^T \xi$$

Setting the derivative to zero locates the mean at $\Omega x = \xi$, or $x = \Omega^{-1} \xi = \mu$, matching the exact algebraic structure of the Gauss-Newton normal equation $H \delta x = -b$ ($H = J^T J$, $b = J^T r$) in §3.4.3. Whereas complete ignorance (a uniform distribution) is awkward to represent in covariance form ($\Sigma = \infty$), in information form it is simply $\Omega = 0$.

#### Information Filter Algorithm

As the mathematical dual of the Kalman filter, the information filter swaps which step is easy: where the KF's prediction step was simple addition, the IF's **measurement update is purely additive**, while prediction incurs matrix inversions:

```
# Algorithm Information_filter (Table 3.4, adapted)
# Input:  ξ_{t-1}, Ω_{t-1}, u_t, z_t
# Output: ξ_t, Ω_t

# --- prediction (requires two matrix inversions) ---
1: Ω̄_t = (A_t Ω_{t-1}^{-1} A_t^T + R_t)^{-1}
2: ξ̄_t = Ω̄_t (A_t Ω_{t-1}^{-1} ξ_{t-1} + B_t u_t)

# --- correction (simple addition!) ---
3: Ω_t  = C_t^T Q_t^{-1} C_t + Ω̄_t       # one measurement = one term added to Ω
4: ξ_t  = C_t^T Q_t^{-1} z_t + ξ̄_t       # one measurement = one term added to ξ

return ξ_t, Ω_t
```

This creates a clean computational duality between the two Gaussian representations:

| Step | KF | IF |
|------|:---:|:---:|
| Prediction | $O(n^2)$ additive | $O(n^{2.8})$, two inversions |
| Measurement update | $O(k^{2.8})$, inversion needed | $O(n^2)$ additive |

Here $k$ is the measurement dimension and $n$ is the state dimension. Whenever a sensor observes only a small subset of variables (making $C_t$ sparse), the IF measurement update touches only those corresponding entries.

#### EIF (Extended Information Filter)

As in the EKF, for nonlinear systems we introduce motion and measurement Jacobians $G_t, H_t$ and substitute $A_t \to G_t$ and $C_t \to H_t$ (with nonlinear models $g, h$) to obtain the **extended information filter (EIF)** (PR Table 3.5):

```
# Algorithm Extended_Information_filter (key changes only)
# prediction  (μ_{t-1} = Ω_{t-1}^{-1} ξ_{t-1})
Ω̄_t = (G_t Ω_{t-1}^{-1} G_t^T + R_t)^{-1}
ξ̄_t = Ω̄_t · g(u_t, μ_{t-1})       # replaces linear IF's A_t μ_{t-1}+B_t u_t

# correction
Ω_t  = H_t^T Q_t^{-1} H_t + Ω̄_t
ξ_t  = H_t^T Q_t^{-1} z_t + ξ̄_t - H_t^T Q_t^{-1} h(μ̄_t) + H_t^T Q_t^{-1} H_t μ̄_t
```

#### Additivity and the SLAM Connection

Because each measurement update $\Omega_t = \bar\Omega_t + C_t^T Q_t^{-1} C_t$ simply adds a symmetric term to $\Omega$, independent observations from multiple sensors or robots fuse cleanly by summation: $\Omega_{\text{total}} = \sum_i \Omega_i$ and $\xi_{\text{total}} = \sum_i \xi_i$.

This exact additivity reappears in the factor graphs of §3.6: each factor contributes one $H^T Q^{-1} H$ block to the information matrix and one $H^T Q^{-1} z$ term to the right-hand side. Because each SLAM factor links only a handful of poses or landmarks, most columns of $H$ are zero, leaving the accumulated information matrix $\Omega$ sparse. Preserving that sparsity during Cholesky factorization then depends on choosing a low-fill-in variable elimination order (§3.6.3). Systems such as EIF-SLAM and SEIF (Sparse Extended Information Filter) directly exploit this sparse additive structure, whose historical development we revisit in Ch.14 §14.16.

> **Further reading**
> - [Thrun, Burgard, Fox — Probabilistic Robotics (2005)](http://probabilistic-robotics.org/) — Ch.3 is the primary reference, presenting KF, EKF, and IF derivations side by side.
> - [Cyrill Stachniss Channel — EKF Localization (Nived Chebrolu)](https://www.youtube.com/watch?v=PiCC-SxWlH8) — Lecture on EKF localization.
> - [Welch & Bishop — An Introduction to the Kalman Filter (2006)](https://web.archive.org/web/20250111082128/https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf) — Classic introductory monograph balancing derivation and intuition.

---

## 3.11 Advanced: Nonparametric Filters

Source: Thrun, Burgard, Fox (2005) *Probabilistic Robotics*, Ch.4 (Nonparametric Filters).

The Gaussian filters in §3.10 gain speed by compressing even complex beliefs into a single pair of numbers $(\mu, \Sigma)$, yet that single-peak assumption imposes clear limits. For example, when a robot cannot tell which of two identical hallways it is in, the probability distribution splits into two modes. In such **multi-modal** cases, or under strong nonlinearities that bend the distribution into a banana shape, approximating with a single Gaussian introduces large errors.

To go beyond fixed parametric shapes, **nonparametric filters** partition space finely or scatter random samples to represent arbitrary distributions directly. Although computationally heavier, they excel under large uncertainty such as global localization or the kidnapped-robot problem.

### 3.11.1 Histogram Filter / Discrete Bayes Filter

#### Finite State Spaces: Integral Becomes Summation

When the continuous Bayes filter integral of §3.9.5 cannot be evaluated analytically, the most direct approach is to discretize the state space into $K$ distinct states $\{x_1, x_2, \ldots, x_K\}$. The prediction integral then turns into a finite summation over prior states:

$$\bar p_{k,t} = \sum_i p(x_k \mid u_t, x_i)\, p_{i,t-1} \quad \text{(prediction)}$$
$$p_{k,t} = \eta\, p(z_t \mid x_k)\, \bar p_{k,t} \quad \text{(correction)}$$

Written in algorithmic form, the **discrete Bayes filter** matches the loop of the door-estimation example in §3.9.6:

```
# Algorithm Discrete_Bayes_filter (Table 4.1, adapted)
# Input:  {p_{k,t-1}}, u_t, z_t
# Output: {p_{k,t}}

for all k do
    # prediction: sum transitions from all prior states to x_k
    p̄_{k,t} = Σ_i p(X_t = x_k | u_t, X_{t-1} = x_i) · p_{i,t-1}

    # correction: weight by measurement likelihood
    p_{k,t} = η · p(z_t | X_t = x_k) · p̄_{k,t}
endfor
return {p_{k,t}}
```

This matches the forward algorithm for Hidden Markov Models (HMMs) in speech recognition, and remains the cleanest solution when a state is intrinsically discrete (such as door status or semantic class).

#### Continuous State: Histogram Filter

To apply the same discrete machinery to a continuous state space, partition the domain into a finite grid of regions $\{\mathbf{x}_{k,t}\}$ and approximate the belief as piecewise uniform inside each cell:

$$p(x_t) = \frac{p_{k,t}}{|\mathbf{x}_{k,t}|} \quad x_t \in \mathbf{x}_{k,t}$$

Evaluating the motion and measurement models at a single representative point (such as the cell centroid $\hat x_{k,t}$) gives:

$$p(z_t \mid \mathbf{x}_{k,t}) \approx p(z_t \mid \hat x_{k,t})$$
$$p(\mathbf{x}_{k,t} \mid u_t, \mathbf{x}_{i,t-1}) \approx \eta\,|\mathbf{x}_{k,t}|\, p(\hat x_{k,t} \mid u_t, \hat x_{i,t-1})$$

When every cell shares the same volume, $|\mathbf{x}_{k,t}|$ is absorbed into the normalization constant $\eta$, yielding the **histogram filter**.

**Limitations:** Although higher grid resolution improves accuracy, histogram filters hit the curse of dimensionality. Dividing each axis into 100 bins requires only $10^4$ cells on a 2D plane, whereas a 6-DoF space with 3D position and orientation demands $100^6 = 10^{12}$ cells, far beyond memory limits.

Two techniques mitigate this cost: dynamic partitioning (density trees) and selective updating. Density trees group empty low-probability regions into coarse cells and subdivide high-probability regions finely, while selective updating refreshes only cells with non-negligible probability. PR §4.1.3 notes that selective updating keeps grid decomposition practical in three or more dimensions. In addition, occupancy grid mapping in Ch.14 §14.7B divides space into a grid and runs the binary Bayes filter of §3.11.2 independently on each cell.

### 3.11.2 Binary Bayes Filter (Log-Odds Form)

#### Binary Estimation of a Static State

Many mapping problems estimate a static binary variable that does not change over time, such as whether a grid cell contains a wall or obstacle. Because the state does not evolve on its own, the prediction step integrating a motion model disappears, leaving only repeated measurement updates.

Carrying raw posterior probabilities $p(x \mid z_{1:t})$ directly and updating them by multiplication soon runs into numerical trouble: repeatedly multiplying probabilities pushed near $0.0001$ or $0.9999$ risks floating-point underflow and requires clamping to $[0, 1]$. Switching to **log-odds** coordinates removes both problems at once:

$$l(x) := \log \frac{p(x)}{1 - p(x)} \in (-\infty, +\infty)$$

Because log-odds maps $(0, 1)$ onto the entire real line $(-\infty, +\infty)$, values do not collapse near 0 or 1, and multiplicative Bayesian updates become simple additions:

$$l_t = l_{t-1} + \log\frac{p(x \mid z_t)}{1 - p(x \mid z_t)} - l_0$$

where $l_0 = \log\frac{p(x)}{1-p(x)}$ is the prior log-odds, subtracted so the prior already present in the previous belief is not counted twice. Whenever an actual probability is needed, it is recovered via the sigmoid inverse: $\text{bel}_t(x) = 1 - \dfrac{1}{1 + \exp(l_t)}$.

```
# Algorithm Binary_Bayes_filter (Table 4.2, adapted)
# Input:  l_{t-1}, z_t
# Output: l_t
# (static state assumed: no prediction step)

1: l_t = l_{t-1}
         + log( p(x|z_t) / (1 - p(x|z_t)) )   # incorporate measurement via inverse sensor model
         - log( p(x) / (1 - p(x)) )            # subtract prior (avoid double-counting)
return l_t
```

#### Inverse Sensor Model

Notice that this update uses the **inverse sensor model** $p(x \mid z)$ (mapping from observation back to state) rather than the forward measurement model $p(z \mid x)$. In practice, the inverse model is often far easier to construct. As illustrated in PR §4.1.4, estimating the probability $p(\text{open} \mid z)$ that a door is open given a camera image $z$ is much easier than modeling the full pixel distribution $p(z \mid \text{open})$. The binary Bayes filter takes this inverse sensor model and updates directly by addition, providing the core log-odds update applied per cell in occupancy grid mapping (Ch.14).

### 3.11.3 Particle Filter

#### Principle of Nonparametric Representation

Because histogram filters fill the entire space uniformly with grid cells, higher dimensions waste computation tracking empty regions where nothing happens. The **particle filter** avoids this by discarding the fixed grid and approximating the distribution with $M$ random samples (**particles**) concentrated where probability is high:

$$\mathcal{X}_t = \{x_t^{[1]},\, x_t^{[2]},\, \ldots,\, x_t^{[M]}\}$$

Each particle represents a single hypothesis ("the robot might be here right now"). Particles cluster densely where posterior probability is high and leave empty regions uncovered, capturing multi-modal or skewed heavy-tailed distributions without a Gaussian restriction.

#### Particle Filter Algorithm: Sampling, Weighting, Resampling

Each iteration of the particle filter advances the particle cloud through three stages: propagating particles via the motion model (**sampling**), scoring each particle against the observation (**weighting**), and duplicating high-scoring particles while pruning unlikely ones (**resampling**):

```
# Algorithm Particle_filter (Table 4.3, adapted)
# Input:  X_{t-1}, u_t, z_t
# Output: X_t (M particles)

X̄_t = X_t = ∅
for m = 1 to M do
    # Step 1: sampling — propagate each particle through the motion model
    x_t^[m] ~ p(x_t | u_t, x_{t-1}^[m])

    # Step 2: weighting — compute importance weight via measurement likelihood
    w_t^[m] = p(z_t | x_t^[m])

    X̄_t = X̄_t ∪ {x_t^[m], w_t^[m]}
endfor

for m = 1 to M do
    # Step 3: resampling — draw M new particles proportional to weights
    draw i with probability ∝ w_t^[i] from X̄_t
    add x_t^[i] to X_t
endfor
return X_t
```

In Step 1 (**Sampling**), each previous particle is propagated with the control input $u_t$ and motion noise via the motion model to sample a next-position candidate (prediction). In Step 2 (**Weighting**), each particle hypothesis is scored against the incoming sensor measurement $z_t$ by assigning the measurement likelihood $w_t^{[m]} = p(z_t \mid x_t^{[m]})$ (correction). Finally, in Step 3 (**Resampling**), promising particles with higher weights are duplicated more often while unlikely ones are pruned, keeping the total particle count $M$ fixed while concentrating samples around likely hypotheses. As the particle count grows ($M \to \infty$), the particle cloud converges to the exact Bayesian posterior $p(x_t \mid z_{1:t}, u_{1:t})$.

#### Importance Sampling Intuition

Why does multiplying by $p(z_t \mid x_t^{[m]})$ turn samples from the motion model into samples from the posterior? The answer comes from **importance sampling**. When sampling directly from a target distribution $f$ is intractable, we draw samples from an easier **proposal distribution** $g$ instead and reweight each sample by the ratio $w = f/g$:

$$w^{[m]} = \frac{f(x^{[m]})}{g(x^{[m]})}$$

Under this correction, the weighted empirical distribution converges to $f$ over any measurable (Borel) region $A$:
$$\left[\sum_{m=1}^M w^{[m]}\right]^{-1} \sum_{m=1}^M \mathbf{1}(x^{[m]} \in A)\, w^{[m]} \;\longrightarrow\; \int_A f(x)\, dx$$

at a Monte Carlo rate of $O(1/\sqrt{M})$, with a smaller constant whenever the proposal $g$ closely resembles the target $f$.

In the particle filter, Step 1 draws particles from the motion-model proposal $p(x_t \mid u_t, x_{t-1})$, giving $\overline{\text{bel}}(x_t)$ before seeing $z_t$. The target is the full posterior $\text{bel}(x_t) = \eta\, p(z_t \mid x_t)\, \overline{\text{bel}}(x_t)$. Taking the ratio $f/g$ cancels $\overline{\text{bel}}(x_t)$ and leaves only the missing likelihood factor $p(z_t \mid x_t^{[m]})$, explaining the Step 2 weight formula.

#### Convergence and Implementation

In the rigorous derivation, each particle represents an entire state sequence $x_{0:t}^{[m]}$ rather than a single instant $x_t^{[m]}$. Factorizing the target sequence posterior via two applications of Bayes' rule and the Markov property, and comparing it against the inductively factorized motion proposal, cancels all past terms so that the importance ratio collapses to $\eta\, p(z_t \mid x_t^{[m]})$. Because a weighted sample set matches the true posterior only in the $M \to \infty$ limit, practical implementations with finite $M$ require Step 3 (resampling). Without resampling, repeated weighting collapses probability mass onto one or two particles while the rest carry dead weight, a failure mode called **weight degeneracy**. Finite-$M$ resampling also introduces its own structural pitfalls, detailed in §3.11.4.

<!-- DEMO: particle_filter_1d.html -->

### 3.11.4 Four Sources of Error in Particle Filters

Because a particle filter approximates continuous densities with random sampling and a finite particle count, it introduces four unavoidable structural sources of error (PR §4.2.4). When a deployed particle filter (such as ROS AMCL) suddenly loses track or collapses onto a single point, one of these four causes is usually responsible.

#### (1) Systematic Bias from Finite $M$

Consider the extreme case $M = 1$: a single particle's weight always normalizes to $w/w = 1$, causing the filter to ignore measurements completely. Even for larger finite $M$, normalizing weights confines them to an $(M-1)$-dimensional simplex, injecting systematic bias that underestimates posterior variance; this bias shrinks as $M$ grows, at linear computational cost.

#### (2) Sample Impoverishment from Resampling

In a static state ($x_t = x_{t-1}$) with zero transition noise, particles never move on their own. Repeating resampling step after step eliminates distinct particles through pure sampling variance, known as **sample impoverishment**, until every particle collapses onto a single identical copy.

To prevent this collapse, skip resampling while the robot is stationary, or resample adaptively only when weight variance exceeds a threshold, accumulating weights multiplicatively between resamples:

$$w_t^{[m]} = \begin{cases} 1 & \text{(immediately after resampling)} \\ p(z_t \mid x_t^{[m]})\, w_{t-1}^{[m]} & \text{(when not resampling)} \end{cases}$$

#### (3) Proposal-Target Divergence

When sensors are far more accurate than odometry, the true posterior (target) becomes razor-thin while the motion-predicted particles (proposal) scatter widely, causing sampling efficiency to collapse. With an ideal noiseless range sensor, $p(z \mid x)$ concentrates on a low-dimensional curve and assigns nearly every particle weight $\approx 0$.

Practical mitigations include deliberately inflating the sensor noise covariance during weighting (trading slight precision for stability) or designing a measurement-aware proposal that steers sampling toward high-likelihood regions.

#### (4) Particle Deprivation

In high-dimensional state spaces, finite sampling may leave zero particles near the true state, and random resampling always carries a small risk of deleting the last surviving particle in the right mode. Once lost, the filter cannot recover on its own.

To guard against deprivation, inject a small fraction of **random particles** drawn from a global prior (or measurement-supported region) at each cycle; this introduces slight posterior bias in exchange for preventing complete tracking failure.

#### Low-Variance Sampler

Finally, in practical implementations of Step 3 resampling, a **low-variance (systematic) sampler** is used as the standard instead of naive random draws. It draws only a single random number and steps around the roulette wheel at uniform intervals of $1/M$ to select particles:

```
# Algorithm Low_variance_sampler (Table 4.4, adapted)
# Input:  X̄_t (weighted particles), W_t (weight array)
# Output: X̄_t (resampled particles)

r = rand(0, M^{-1})    # single uniform random number in [0, 1/M)
c = w_t^[1]             # cumulative weight
i = 1
X̄_t = ∅
for m = 1 to M do
    u = r + (m-1) · M^{-1}   # advance at regular intervals
    while u > c do
        i = i + 1
        c = c + w_t^[i]       # accumulate weight
    endwhile
    add x_t^[i] to X̄_t       # select particle at this position
endfor
return X̄_t
```

This approach offers two major advantages. First, when all particles share equal weight ($w^{[m]} = 1/M$), the output set remains identical to the input set, so steps without measurements do not needlessly reduce particle diversity. Second, whereas independent sampling with binary search takes $O(M \log M)$ time, a single pass through the cumulative weight array runs in $O(M)$ time. In Ch.14 §14.7.7–14.7.8, augmented MCL and mixture MCL address these error sources to handle even the kidnapped-robot problem.

> **Further reading**
> - [Thrun, Burgard, Fox — Probabilistic Robotics (2005)](http://probabilistic-robotics.org/) — Ch.4 is the primary source, covering histogram, binary Bayes, and particle filters in full.
> - [Arulampalam et al. — A Tutorial on Particle Filters (IEEE Trans. Signal Processing 2002)](https://ieeexplore.ieee.org/document/978374) — Standard tutorial on sequential Monte Carlo methods and particle filter variants.
> - [Thrun — Particle Filters in Robotics (UAI 2002)](https://arxiv.org/abs/1301.0607) — Concise paper linking particle filters to Rao-Blackwellized particle filters and FastSLAM.
> - [ROS AMCL package](https://wiki.ros.org/amcl) — Production localization package implementing the theory of §3.11.3–3.11.4, including KLD-sampling MCL and augmented MCL (`recovery_alpha_slow`/`fast`).

---

Linear algebra and 3D geometry describe poses and transformations in space, while probability, optimization, Lie groups, factor graphs, and Bayes filters estimate states from uncertain sensor data. In **Ch.4 (Kinematics & Mechatronics)**, the homogeneous transformation matrices, $SE(3)$, and Jacobians developed here apply directly to robot arms and joint mechanisms to map motor rotation angles to 3D end-effector positions and velocities.
