# Ch.5 — Rigid Body Dynamics

Kinematics in Ch. 4 covers the geometric mapping between joint angles and end-effector poses. Yet extending an arm to lift a heavy payload, tracking fast trajectories, or balancing on two legs takes more than positions and orientations. Physical motion control requires computing how mass, inertia, gravity, and external contact forces combine to produce accelerations and joint torques.

---

## 5.1 Why Study Dynamics

Where kinematics asks *where* a robot moves, dynamics asks *what forces* produce that motion. For slow industrial manipulators, kinematics alone can take you surprisingly far: when joint speeds stay low, inertial and Coriolis forces are negligible, and a basic PID loop can absorb what little remains.

Once motion speeds up or the robot exchanges forces with its environment, a dynamics model becomes essential to design and control:

- **High-speed manipulation**: Shortening industrial cycle times means accelerating joints rapidly. High speeds amplify inertial, centrifugal, and Coriolis forces; ignoring them widens tracking error and can saturate the actuators.
- **Legged robots**: Walking and running on two legs or four require regulating ground contact forces to keep the torso balanced. Because contact forces are force variables, locomotion control cannot be formulated without dynamics.
- **Simulation**: At every simulation step, a physics engine solves forward dynamics from the current state and applied torques to find each joint's acceleration, then integrates forward to the next state.
- **Optimal control**: Planning trajectories that minimize energy consumption or travel time requires the dynamics model directly as a physical constraint.
- **Collision and contact handling**: Tasks like grasping, pushing, or throwing objects depend on how forces transfer across making and breaking contacts.

For a broader view of why dynamics matters in robotics, start with the references below.

> **Further reading**
> - Featherstone, *Rigid Body Dynamics Algorithms*, Chapter 1 — a concise account of why dynamics is needed.
> - Russ Tedrake, *Underactuated Robotics* Ch.1 (https://underactuated.csail.mit.edu/) — illustrates with examples why dynamics models are used in control.

---

## 5.2 Newton-Euler Formulation

### Basic Principles

The motion of a rigid body in 3D space splits into translation of its center of mass and rotation about that center. The Newton-Euler formulation applies force balance to translation and torque balance to rotation to derive the equations of motion.

First, translational motion accelerating along a straight line follows Newton's familiar second law directly.

**Translational motion:**
```
F = ma
```
The net force `F` acting on the body equals its mass `m` times the linear acceleration `a` of its center of mass (CoM).

Rotational motion requires extra care because inertia depends on body shape and axis direction, and in 3D the rotation axis itself changes orientation in space, producing an additional moment-of-inertia rate term. In a body-fixed coordinate frame, the rotational equation of motion is written as:

**Rotational motion:**
```
τ = Iα + ω × (Iω)
```
The net torque `τ` equals the inertia tensor `I` times the angular acceleration `α`, plus the gyroscopic term `ω × (Iω)`. In planar 2D motion, the angular velocity vector `ω` and angular momentum vector `Iω` remain aligned with the axis perpendicular to the plane, so `ω × (Iω)` vanishes and the equation reduces to `τ = Iα`. In 3D, however, the rotation axis shifts continually, keeping the gyroscopic term active. Omitting `ω × (Iω)` in a simulator or controller causes a precessing top or a fast-swinging robot arm to behave unphysically.

### Recursive Newton-Euler Algorithm (RNEA)

Extending from a single rigid body to an `n`-link serial manipulator, computing the motor torques `τ` required to achieve desired joint positions `q`, velocities `q̇`, and accelerations `q̈` is the **inverse dynamics** problem. The Recursive Newton-Euler Algorithm (RNEA) solves inverse dynamics in `O(n)` time proportional to the link count `n`, completing the computation in two sweeps:

1. **Forward pass (base → end-effector):** Starting from the fixed base, propagate velocities and accelerations outward link by link. Each link's velocity equals its parent's velocity plus the rotational or linear motion added by its own joint, and accelerations propagate in the same way.
2. **Backward pass (end-effector → base):** Sweeping back from the tip to the base, sum the forces and torques on each link. With every link's velocity and acceleration known, evaluate the net wrench needed from the Newton-Euler balance, add the reaction wrenches from downstream child links, and extract the torque required at parent joint `i`.

This recursive structure is chosen for computational cost. Evaluating a single rigid body takes `O(1)` work, so sweeping forward and backward through `n` links takes `O(n)` time overall. By contrast, expanding the Lagrangian equations directly to assemble and differentiate the inertia matrix `M(q)` scales as `O(n^3)` or worse. On an industrial arm with 6 degrees of freedom (DOF), the difference looks small. On a humanoid with roughly 30 joints, however, the gap between `O(n)` and `O(n^3)` grows dozens of times larger and determines whether the controller meets a 1 kHz loop rate.

The RNEA pseudocode below shows the exact quantities exchanged between the two passes. In the forward pass, the algorithm sweeps outward to the tip to compute each link's motion and required net force `f[i]`. In the backward pass, it sweeps back to extract the joint torque `τ[i]` projected onto the joint axis and pass forces back to the parent link:

```
RNEA(model, q, q̇, q̈):
    # Forward pass: i = 1, 2, ..., n
    for i = 1 to n:
        v[i] = v[i-1] + S[i] * q̇[i]        # add velocity along joint axis
        a[i] = a[i-1] + S[i] * q̈[i] + v[i] × (S[i] * q̇[i])
        f[i] = I[i] * a[i] + v[i] × (I[i] * v[i])  # Newton-Euler

    # Backward pass: i = n, n-1, ..., 1
    for i = n downto 1:
        τ[i] = S[i]^T * f[i]               # extract joint torque
        f[parent(i)] += f[i]                # propagate to parent link

    return τ
```

Here `S[i]` is the motion subspace matrix of joint `i` (specifying the joint axis direction), `v[i]` is the spatial velocity of link `i`, and `I[i]` is its spatial inertia, following Featherstone's spatial vector convention (covered in detail in §5.7).

### Real Code: Pinocchio

Implementing per-link coordinate transforms and inertia-tensor rotations by hand is error-prone and slow, so practitioners rely on established libraries that parse URDF models and execute RNEA directly. The following example uses Pinocchio, a C++/Python rigid-body dynamics library, to compute inverse dynamics and gravity compensation torques:

```python
import pinocchio as pin
import numpy as np

# Load model from URDF
model = pin.buildModelFromUrdf("robot.urdf")
data = model.createData()

# Set current state
q = pin.randomConfiguration(model)     # joint positions
v = np.random.randn(model.nv)          # joint velocities
a = np.random.randn(model.nv)          # joint accelerations

# RNEA: (q, v, a) → τ
tau = pin.rnea(model, data, q, v, a)
print("Joint torques:", tau)

# Compute gravity torques only (v=0, a=0)
tau_g = pin.rnea(model, data, q, np.zeros(model.nv), np.zeros(model.nv))
print("Gravity compensation torques:", tau_g)
```

Why does zeroing `v` and `a` yield gravity torques? Internally, RNEA initializes the base acceleration to `a[0] = -g`, a detail omitted from the simplified pseudocode above. Accelerating the base upward at `g` produces the exact inertial forces of a downward gravitational field. Commanding `tau_g` alone holds the arm stationary against gravity in mid-air so it yields lightly to a gentle push by hand. That makes gravity compensation one of the first controllers implemented when bringing up real hardware.

The same inverse dynamics calculation is available via `MultibodyPlant` in Drake, a control and optimization framework suited to combining dynamics with trajectory optimization or contact simulation:

```python
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.parsing import Parser
from pydrake.multibody.tree import MultibodyForces
import numpy as np

plant = MultibodyPlant(time_step=0.0)
Parser(plant).AddModels("robot.urdf")
plant.Finalize()

context = plant.CreateDefaultContext()

q = np.random.randn(plant.num_positions())
v = np.random.randn(plant.num_velocities())
vdot = np.random.randn(plant.num_velocities())

plant.SetPositions(context, q)
plant.SetVelocities(context, v)

# Inverse dynamics: vdot → τ
tau = plant.CalcInverseDynamics(context, vdot, MultibodyForces(plant))
```

Both Pinocchio and Drake run recursive algorithms internally to compute torques quickly.

> **Further reading**
> - Featherstone, *Rigid Body Dynamics Algorithms*, Chapter 5 — the original description of RNEA
> - Pinocchio documentation (https://github.com/stack-of-tasks/pinocchio) — the easiest library for trying RNEA in practice
> - Luh, Walker, Paul (1980), "On-Line Computational Scheme for Mechanical Manipulators" — the original RNEA paper

While Newton-Euler recursion excels at fast numerical evaluation, internal reaction and constraint forces remain woven into the equations, making system-wide structure and energy properties hard to see at a glance. Formulating the entire system as a single matrix equation for controller design and stability analysis calls for Lagrangian mechanics.

---

## 5.3 Lagrangian Mechanics

### What Is a Lagrangian

Instead of tracking force and moment vectors link by link, Lagrangian mechanics derives the equations of motion from the difference between total kinetic energy `T` and total potential energy `V`. This difference defines the **Lagrangian** `L`:

```
L(q, q̇) = T(q, q̇) - V(q)
```

Applying the **Euler-Lagrange equation** to each generalized coordinate `q_i` yields the system's equations of motion:

```
d/dt (∂L/∂q̇_i) - ∂L/∂q_i = τ_i
```

A key advantage of this formulation is the freedom to choose generalized coordinates. In the Newton-Euler formulation, each link requires a coordinate frame and explicit elimination of joint constraint forces. In Lagrangian mechanics, choosing joint angles as generalized coordinates builds the geometric constraints directly into the coordinates, so internal constraint forces drop out automatically. That elimination holds only for open kinematic chains with holonomic constraints and independent generalized coordinates; nonholonomic constraints (such as a wheel rolling without slipping) and closed kinematic chains still retain Lagrange multiplier terms.

### Manipulator Equation

Expanding the Euler-Lagrange equations for an `n`-DOF serial manipulator and grouping terms by acceleration, velocity, and position gives the canonical manipulator equation:

```
M(q)q̈ + C(q, q̇)q̇ + g(q) = τ
```

Each term has a clear physical role:

- **M(q)**: the `n×n` symmetric, positive-definite mass/inertia matrix. Because `M(q)` depends on configuration `q`, extending an arm increases its effective inertia while folding it in reduces it.
- **C(q, q̇)q̇**: Coriolis and centrifugal forces arising from inertial coupling when multiple joints move simultaneously. Negligible during slow motion, these terms grow quadratically with speed.
- **g(q)**: the gravity torque vector required at each joint to hold the robot stationary against gravity.
- **τ**: the applied joint torque vector produced by the actuators (with joint friction typically modeled separately and added on).

Controller design in Ch. 6, trajectory optimization in Ch. 7, and simulator integration loops all start from this equation.

### 2-Link Planar Arm Example

The 2-link planar arm is the classic testbed for dynamics: working through it once by hand reveals how `M(q)`, `C(q, q̇)`, and `g(q)` arise in the general `n`-DOF case.

Assume each link's mass is concentrated at its tip (point mass) and define the parameters:
- Link lengths: `l_1`, `l_2`
- Link masses: `m_1`, `m_2`
- Joint angles: `q_1`, `q_2` (measured relative to the horizontal and the previous link, respectively)
- Gravity: `g` (pointing downward)

From forward kinematics, the tip position of link 1 is:
```
x_1 = l_1 cos(q_1)
y_1 = l_1 sin(q_1)
```

And the tip position of link 2 is:
```
x_2 = l_1 cos(q_1) + l_2 cos(q_1 + q_2)
y_2 = l_1 sin(q_1) + l_2 sin(q_1 + q_2)
```

Differentiating each position with respect to time to get `v_1` and `v_2`, then substituting into `T = (1/2)m_1 v_1^2 + (1/2)m_2 v_2^2`, yields:

**Kinetic energy T:**
```
T = (1/2)(m_1 + m_2) l_1^2 q̇_1^2
  + (1/2) m_2 l_2^2 (q̇_1 + q̇_2)^2
  + m_2 l_1 l_2 cos(q_2) q̇_1 (q̇_1 + q̇_2)
```

Summing the gravitational potential energy `m_i g y_i` of both point masses gives:

**Potential energy V:**
```
V = m_1 g l_1 sin(q_1) + m_2 g [l_1 sin(q_1) + l_2 sin(q_1 + q_2)]
```

Applying the Euler-Lagrange equation and collecting coefficients of `q̈`, `q̇`, and `g` separates the dynamics into the standard manipulator matrices.

**M(q) matrix:**

```
M(q) = [ (m_1+m_2)l_1^2 + m_2 l_2^2 + 2 m_2 l_1 l_2 cos(q_2)    m_2 l_2^2 + m_2 l_1 l_2 cos(q_2) ]
        [ m_2 l_2^2 + m_2 l_1 l_2 cos(q_2)                          m_2 l_2^2                          ]
```

The first diagonal entry, `M_{11}`, shows how the effective inertia felt by the base joint varies with the second joint angle `q_2`. Base inertia reaches its maximum when the arm is fully extended (`q_2 = 0`, `cos(q_2) = 1`), and its minimum when the arm is folded back (`q_2 = π`, `cos(q_2) = -1`). The effect mirrors a figure skater pulling their arms in to lower rotational inertia and spin faster.

Next, grouping the squared-velocity and cross-velocity terms yields the Coriolis and centrifugal matrix `C(q, q̇)`.

**C(q, q̇) matrix:**

```
C(q, q̇) = [ -m_2 l_1 l_2 sin(q_2) q̇_2    -m_2 l_1 l_2 sin(q_2)(q̇_1 + q̇_2) ]
            [  m_2 l_1 l_2 sin(q_2) q̇_1     0                                     ]
```

In general `n`-DOF derivations, `C(q, q̇)` is systematically constructed from `M(q)` via Christoffel symbols of the first kind. For a 2-link arm, however, it is faster to read the velocity-product terms directly off the Euler-Lagrange expansion.

Finally, taking the partial derivatives of the potential energy `V` with respect to each joint angle gives the gravity vector `g(q)`.

**g(q) vector:**

```
g(q) = [ (m_1 + m_2) g l_1 cos(q_1) + m_2 g l_2 cos(q_1 + q_2) ]
        [ m_2 g l_2 cos(q_1 + q_2)                                 ]
```

Once a robot has more than three degrees of freedom, differentiating and expanding trigonometric expressions by hand quickly becomes tedious. Symbolic computation provides a reliable sanity check. The SymPy script below assembles kinetic energy `T` and potential energy `V` from the 2-link arm's positions and velocities and simplifies the trigonometric terms to verify the hand-derived equations above:

```python
import sympy as sp

q1, q2, dq1, dq2, ddq1, ddq2 = sp.symbols('q1 q2 dq1 dq2 ddq1 ddq2')
m1, m2, l1, l2, g = sp.symbols('m1 m2 l1 l2 g', positive=True)

# Positions
x1 = l1 * sp.cos(q1)
y1 = l1 * sp.sin(q1)
x2 = x1 + l2 * sp.cos(q1 + q2)
y2 = y1 + l2 * sp.sin(q1 + q2)

# Velocities (chain rule)
vx1 = sp.diff(x1, q1) * dq1
vy1 = sp.diff(y1, q1) * dq1
vx2 = sp.diff(x2, q1) * dq1 + sp.diff(x2, q2) * dq2
vy2 = sp.diff(y2, q1) * dq1 + sp.diff(y2, q2) * dq2

# Kinetic energy
T = sp.Rational(1,2)*m1*(vx1**2 + vy1**2) + sp.Rational(1,2)*m2*(vx2**2 + vy2**2)
T = sp.trigsimp(sp.expand(T))

# Potential energy
V = m1*g*y1 + m2*g*y2

# Lagrangian
L = T - V

# Euler-Lagrange equations
# d/dt(∂L/∂q̇_i) - ∂L/∂q_i = τ_i
# d/dt here must account for time derivatives of q1, q2, so substitutions are required.
# For a clean extraction of M, C, g, consult a textbook.

print("T =", T)
print("V =", V)
```

Once SymPy runs `trigsimp`, the expanded trigonometric terms collapse cleanly into the compact `T` and `V` expressions derived above.

> **Further reading**
> - Murray, Li, Sastry, *A Mathematical Introduction to Robotic Manipulation*, Ch. 4 (https://www.cds.caltech.edu/~murray/mlswiki/) — treats Lagrangian mechanics rigorously in a robotics context. Free PDF available.
> - Spong, Hutchinson, Vidyasagar, *Robot Modeling and Control*, 2nd ed. (2020), Ch. 6 "Dynamics" — explains the Euler-Lagrange and Newton-Euler formulations at an undergraduate level
> - Craig, *Introduction to Robotics*, Ch. 6 — contains a detailed 2-link arm example

---

## 5.4 Newton-Euler vs. Lagrangian

Both formulations express the exact same physical laws and arrive at identical equations of motion. Where they diverge is how you derive those equations, what physical quantities they surface, and how fast they run as the number of joints grows:

| Item | Newton-Euler (RNEA) | Lagrangian |
|------|-------------------|---------|
| Perspective | force/torque (force-based) | energy (energy-based) |
| Computational complexity | O(n) | O(n^3) (when computing the M matrix directly) |
| Derivation difficulty | recursive, same pattern as n grows | partial derivatives explode as n grows |
| Physical intuition | forces/torques on each link are directly visible | energy conservation/transformation is visible |
| Primary use | real-time control, simulation | model derivation, energy-based analysis, Lyapunov stability |
| Constraint forces | explicitly computable | automatically eliminated when using generalized coordinates |

In practice, neither approach replaces the other; robotics engineers split analytical derivation and numerical evaluation across the two methods:

1. **Model derivation**: Use Lagrangian mechanics to understand the analytical structure of the manipulator equation (`M`, `C`, `g`).
2. **Numerical computation**: Evaluate dynamics in real time using recursive Newton-Euler algorithms (RNEA or ABA).
3. **Controller design**: Formulate computed-torque or passivity-based controllers around the structural properties of `M(q)` and `C(q, q̇)`.
4. **Code implementation**: Call libraries such as Pinocchio or Drake, which run RNEA and ABA under the hood.

> **Further reading**
> - Featherstone, *Rigid Body Dynamics Algorithms*, Ch. 3 — a clear account of the relationship between the two formulations
> - Siciliano et al., *Robotics: Modelling, Planning and Control*, Ch. 7 — a comparative example deriving the dynamics of the same robot with both methods

---

## 5.5 Forward Dynamics vs. Inverse Dynamics

Every rigid-body dynamics computation runs in one of two directions, depending on whether you are controlling a physical robot or stepping a simulator:

**Inverse Dynamics:**
```
Given: q, q̇, q̈
Find: τ
```
Inverse dynamics asks: *what motor torques must we apply to follow a desired trajectory?* It sits at the core of model-based controllers such as computed torque control.

**Forward Dynamics:**
```
Given: q, q̇, τ
Find: q̈
```
Forward dynamics asks the opposite question: *given the current torques, how will the robot accelerate?* Physics simulators solve this problem at every integration time step.

Algebraically, forward dynamics means isolating `q̈` in the manipulator equation:

```
q̈ = M(q)^{-1} [τ - C(q, q̇)q̇ - g(q)]
```

There is a catch, however: assembling the `n×n` inertia matrix `M(q)` explicitly and computing its inverse (or Cholesky decomposition) costs `O(n^3)` operations, which is why simulation slows down sharply as the number of joints grows.

### Articulated Body Algorithm (ABA)

Featherstone's **ABA**, proposed in 1983, removes this bottleneck by solving forward dynamics in `O(n)` time as well. Each link is treated together with its entire downstream subtree as a single composite articulated body. Sweeping backward from the tips to the base recursively accumulates each subtree's effective inertia and bias force. A final forward sweep from the base to the tips then recovers the joint accelerations `q̈` directly without ever assembling or inverting `M(q)`.

```
ABA(model, q, q̇, τ):
    # Pass 1 (forward): propagate velocities
    for i = 1 to n:
        v[i] = v[parent(i)] + S[i] * q̇[i]
        c[i] = v[i] × (S[i] * q̇[i])  # Coriolis acceleration

    # Pass 2 (backward): compute articulated body inertia
    for i = n downto 1:
        I_A[i] = I[i]  # spatial inertia
        p_A[i] = v[i] × (I[i] * v[i]) - f_ext[i]  # bias force
        # accumulate contributions from child links (omitted)
        # compute intermediate joint acceleration values

    # Pass 3 (forward): propagate accelerations
    for i = 1 to n:
        q̈[i] = ...  # computed using articulated body inertia
        a[i] = a[parent(i)] + S[i] * q̈[i] + c[i]

    return q̈
```

In Pass 2, projecting and eliminating child-link inertias along each joint axis involves intricate sign and coordinate-transform bookkeeping where subtle bugs easily slip into hand-written code. In practice, it is safer to rely on verified libraries such as Pinocchio or Drake, which also include SIMD and cache optimizations.

### Role in Simulators

Major physics simulators solve forward dynamics internally with different strategies. MuJoCo uses its own forward-dynamics algorithm that solves contact constraints together inside a single convex optimization solver and applies sparse factorization tailored to branching kinematic trees. Drake's `MultibodyPlant` computes accelerations based on ABA while handling contact with separate solvers such as time-stepping or hydroelastic formulations. Bullet (PyBullet) also uses Featherstone's ABA and resolves contact with a sequential impulse solver.

In Pinocchio, forward dynamics is a single call to `pin.aba`. The example below passes a random torque `tau` to `aba` to compute joint accelerations `qdd`, then feeds `qdd` back into `rnea` to check that the original torque `tau` is recovered:

```python
# Pinocchio: forward dynamics (ABA)
import pinocchio as pin
import numpy as np

model = pin.buildModelFromUrdf("robot.urdf")
data = model.createData()

q = pin.randomConfiguration(model)
v = np.random.randn(model.nv)
tau = np.random.randn(model.nv)

# ABA: (q, v, τ) → q̈
qdd = pin.aba(model, data, q, v, tau)
print("Joint accelerations:", qdd)

# Verify: recompute with RNEA
tau_check = pin.rnea(model, data, q, v, qdd)
print("Torque error:", np.linalg.norm(tau - tau_check))  # ≈ 0
```

Running this check drives the torque error norm to zero within floating-point precision, because mathematically `RNEA(q, v, ABA(q, v, τ)) ≈ τ`: RNEA and ABA are exact inverses.

> **Further reading**
> - Featherstone, *Rigid Body Dynamics Algorithms*, Ch. 7 — the original description of ABA
> - MuJoCo documentation: Computation (https://mujoco.readthedocs.io/en/latest/computation/) — describes MuJoCo's dynamics pipeline
> - Drake MultibodyPlant tutorial (https://drake.mit.edu/doxygen_cxx/classdrake_1_1multibody_1_1_multibody_plant.html) — the dynamics computation API in Drake

---

## 5.6 Contact Dynamics

Free-space robot motion evolves according to smooth ordinary differential equations (ODEs). The moment a robot hand or foot touches an external object, however, a unilateral non-penetration inequality constraint takes effect, and contact making and breaking introduce sudden discontinuities in both velocity and force.

### Rigid Contact vs. Compliant Contact

Contact models fall into two broad families depending on whether they treat bodies as perfectly hard or slightly deformable:

**Rigid contact:**
- Enforces a strict non-penetration constraint so colliding geometries cannot overlap.
- Recovers normal contact forces as Lagrange multipliers associated with that constraint.
- Impact and separation introduce sharp discontinuities that are numerically challenging. The underlying inequality requires that zero distance implies positive force and positive distance implies zero force. Solving these complementarity conditions calls for a Linear Complementarity Problem (LCP) or Nonlinear Complementarity Problem (NCP) formulation, such as the Stewart-Trinkle time-stepping LCP family.

**Compliant contact:**
- Places a virtual spring-damper at the contact interface, generating a restoring force proportional to penetration depth and indentation velocity.
- Because the contact force becomes a smooth function, numerical integration is stable and implementation is straightforward.
- Raising spring stiffness approaches rigid behavior, at the cost of a stiff ODE that forces smaller integration time steps.
- MuJoCo's default contact formulation falls into this family.

### Coulomb Friction Model

Contact almost always brings friction along with it. The classical baseline is Coulomb friction, which distinguishes sticking from sliding using a single coefficient `μ`:

```
|f_t| ≤ μ f_n          (static friction)
|f_t| = μ f_n, f_t ∥ -v_t  (sliding friction)
```

Here `f_t` is the tangential friction force, `f_n` is the normal force, `μ` is the friction coefficient, and `v_t` is the tangential relative slip velocity.

Despite its simplicity, Coulomb friction introduces three thorny numerical and theoretical issues:

- Switching from static sticking to kinetic sliding creates a sharp discontinuity in friction force.
- In 3D, the feasible friction region `|f_t| ≤ μ f_n` forms a nonlinear circular friction cone. Approximating it as a faceted friction pyramid keeps constraints linear for fast LP/QP solvers, at the cost of directional inaccuracy.
- Under certain geometric and inertial configurations, rigid contact paired with Coulomb friction can have no solution or multiple solutions. This phenomenon is known as the **Painlevé paradox**.

### Why Contact-Rich Manipulation Is Hard

In real tasks such as in-hand manipulation or peg-in-hole assembly, contacts make and break continuously. Modes switch constantly between contact/no-contact and stick/slip, while each mode obeys different governing equations and the switching times cannot be predicted in advance. Impacts at the instant of contact also cause discontinuous jumps in velocity. Because true friction coefficients and surface compliance are hard to measure accurately, the sim-to-real gap widens.

Adding multiple contact points compounds this challenge with a combinatorial explosion. As active contact and stick/slip combinations multiply exponentially across contacts, planning and control become far harder. The exact number of modes depends on the chosen friction model and tangential discretization.

### Why Contact Handling Differs Across Simulators

Because exact rigid contact with 3D friction is computationally expensive and non-smooth, each physics simulator adopts a different numerical approximation trading off accuracy, speed, and solver stability:

- **MuJoCo**: combines compliant soft contact with a convex optimization solver, permitting small interpenetrations as part of the soft-contact model in exchange for fast and numerically smooth solutions. This numerical stability is one reason it is widely used in large-scale reinforcement learning (RL) research.
- **Drake**: provides both compliant point contact (via its TAMSI and SAP discrete solvers) and hydroelastic contact, which integrates pressure across overlapping contact patches for higher physical fidelity at greater compute cost.
- **Bullet (PyBullet)**: originates from games and real-time graphics and relies on velocity-level LCP with a sequential impulse solver. While optimized for speed, its contact accuracy varies strongly with solver settings and task geometry, so benchmark it directly against MuJoCo or Drake on the target task.
- **DART**: implements LCP-based rigid contact with strong academic rigor, though with a smaller ecosystem than MuJoCo or Drake.

When choosing a simulator, weigh the physical fidelity of its contact model, differentiability (gradient support), parallel throughput, and cases validated on real hardware. The code below steps a MuJoCo simulation once and reads the position, normal, and penetration depth of every active contact:

```python
# Accessing contact information in MuJoCo
import mujoco
import numpy as np

model = mujoco.MjModel.from_xml_path("scene.xml")
data = mujoco.MjData(model)

mujoco.mj_step(model, data)

# Number of contacts
n_contacts = data.ncon
print(f"Number of contacts: {n_contacts}")

# Information about each contact
for i in range(n_contacts):
    contact = data.contact[i]
    print(f"Contact {i}:")
    print(f"  Position: {contact.pos}")
    print(f"  Normal: {contact.frame[:3]}")  # contact normal
    print(f"  Signed distance (negative means penetration): {contact.dist}")
    print(f"  Geom pair: ({contact.geom1}, {contact.geom2})")
```

A negative `contact.dist` indicates that the two geometries are interpenetrating by that amount and generating a restoring contact force.

> **Further reading**
> - Stewart, "Rigid-Body Dynamics with Friction and Impact", SIAM Review 2000 — the mathematical foundation of contact dynamics
> - Todorov, "Convex and analytically-invertible dynamics with contacts and constraints", ICRA 2014 — the paper behind MuJoCo's contact model
> - [Todorov et al., "MuJoCo: A Physics Engine for Model-Based Control" (IROS 2012)](https://ieeexplore.ieee.org/document/6386109) — the original paper describing MuJoCo's convex contact formulation and velocity stepping.
> - Drake's contact model documentation (https://drake.mit.edu/doxygen_cxx/group__hydroelastic__user__guide.html) — describes hydroelastic contact
> - Russ Tedrake, *Underactuated Robotics*, Ch. "Contact" (https://underactuated.csail.mit.edu/) — an introduction to contact dynamics

The RNEA and ABA pseudocode in §5.2 and §5.5 used symbols such as `S[i]`, `v[i]`, `f[i]`, and `I[i]` without derivation. Seeing how Pinocchio and Drake implement these equations internally requires Featherstone's 6D spatial vector algebra.

---

## 5.7 Advanced: Featherstone Algorithms and Spatial Algebra

When implementing 3D rigid-body dynamics from scratch, translation and rotation look closely parallel. The equations for force `F` and linear velocity `v` mirror those for moment `n` and angular velocity `ω`, yet shifting the reference point introduces cross-product terms that quickly bloat the code. Featherstone's spatial vector algebra packs 3D translation and 3D rotation into unified 6D vectors so rigid-body algorithms reduce to compact matrix operations.

### Spatial Vectors (6D Vectors)

A rigid body moving in 3D space has 3 translational and 3 rotational degrees of freedom (6 DOF in total). Spatial algebra bundles these into two kinds of 6D spatial vectors: motion vectors and force vectors.

**Motion vector (spatial velocity, twist):**
```
v = [ω; v_O]
```
The top three entries store the body's angular velocity `ω`; the bottom three store the linear velocity `v_O` of the body point momentarily passing through reference point `O`.

**Force vector (spatial force, wrench):**
```
f = [n_O; f]
```
The top three entries store the moment `n_O` about reference point `O`; the bottom three store the linear force `f`.

The component ordering of `[ω; v_O]` and `[n_O; f]` is chosen so that their inner product equals instantaneous mechanical power `P`:
```
P = f^T v = n_O · ω + f · v_O
```

Spatial vectors live in dual vector spaces specifically so that this coordinate-invariant power pairing holds everywhere.

### Spatial Inertia

To map 6D spatial acceleration to 6D spatial force in a single step, the `6×6` spatial inertia matrix packages mass `m`, center-of-mass offset `c`, and rotational inertia `I_cm` into one block matrix:

```
I_sp = [ I_cm + m·[c]×[c]×^T    m·[c]× ]
       [ m·[c]×^T                 m·1    ]
```

Here `[c]×` denotes the skew-symmetric cross-product matrix of the vector `c` from reference point `O` to the CoM.

With this `6×6` representation, composite-body and frame-change operations simplify into basic matrix algebra. To combine multiple rigid bodies expressed in the same frame and reference point, their composite spatial inertia is simply the sum `I_composite = I_1 + I_2 + ...`. Shifting a spatial inertia to another frame likewise reduces to a symmetry-preserving congruence transform `I_B = X^T I_A X`.

### Spatial Vector Form of RNEA and ABA

With 6D motion and force vectors defined, the pseudocode in §5.2 and §5.5 becomes exact rather than schematic. The joint motion subspace `S[i]` encodes the joint type: `[e_z; 0]` for a revolute joint along `z`, and `[0; e_z]` for a prismatic joint along `z`. Meanwhile, `v[i]` and `f[i]` carry full 6D twists and wrenches.

With 6D spatial vectors, switching between revolute and prismatic joints only changes the `S[i]` vector, leaving the rest of the algorithm unchanged. This structure is why Pinocchio and Drake handle dozens of joint types with a single unified codebase.

### Accessing Spatial Quantities in Pinocchio

Pinocchio's API directly returns the spatial velocity of each joint frame, the joint-space inertia matrix `M(q)` assembled via the Composite Rigid Body Algorithm (CRBA), and the centroidal momentum matrix `A_g` (covered in §5.8):

```python
import pinocchio as pin
import numpy as np

model = pin.buildModelFromUrdf("robot.urdf")
data = model.createData()

q = pin.randomConfiguration(model)
v = np.random.randn(model.nv)

# Forward kinematics + velocity computation
pin.forwardKinematics(model, data, q, v)

# Spatial velocity of each frame
for i in range(model.njoints):
    # Spatial velocity in the world frame
    v_world = pin.getVelocity(model, data, i, pin.ReferenceFrame.WORLD)
    print(f"Joint {i} spatial velocity (world): {v_world}")

# Composite Rigid Body Algorithm (CRBA): compute M(q)
M = pin.crba(model, data, q)
print("Mass matrix M(q):\n", data.M)

# Centroidal momentum matrix
pin.computeCentroidalMap(model, data, q)
Ag = data.Ag  # 6 x nv matrix
# h = Ag @ v is the centroidal momentum (linear + angular)
```

For real-time control loops running at 1 kHz or faster, Pinocchio provides a mirror Eigen-based C++ API that avoids Python interpreter overhead while keeping nearly identical function signatures:

```cpp
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/parsers/urdf.hpp>

pinocchio::Model model;
pinocchio::urdf::buildModel("robot.urdf", model);
pinocchio::Data data(model);

Eigen::VectorXd q = pinocchio::randomConfiguration(model);
Eigen::VectorXd v = Eigen::VectorXd::Random(model.nv);
Eigen::VectorXd tau = Eigen::VectorXd::Random(model.nv);

// Inverse dynamics (RNEA)
Eigen::VectorXd tau_id = pinocchio::rnea(model, data, q, v, Eigen::VectorXd::Zero(model.nv));

// Forward dynamics (ABA)
Eigen::VectorXd qdd = pinocchio::aba(model, data, q, v, tau);
```

> **Further reading**
> - Featherstone, *Rigid Body Dynamics Algorithms*, Ch. 2 — the original description of spatial vector algebra.
> - Featherstone, "A Beginner's Guide to 6-D Vectors" (IEEE Robotics & Automation Magazine, 2010) — a more accessible introduction than the textbook
> - Pinocchio GitHub (https://github.com/stack-of-tasks/pinocchio) — the source code itself is a good implementation example of spatial algebra

---

## 5.8 Advanced: Floating Base Systems

Unlike a fixed-base manipulator bolted to the floor, a legged robot, aerial drone, or underwater vehicle has a base that translates and rotates freely in 3D space. Such a system is called a **floating-base** robot, and adding the base's 6 DOF to the state vector reshapes the dynamics.

### Configuration of a Floating Base

For a fixed-base robot with `n` joints, the configuration vector is simply the joint angle vector `q ∈ R^n`. For a floating-base robot, the configuration combines base pose and internal joint angles:

```
q = [q_base; q_joints]
```

Here `q_base` belongs to `SE(3)`, combining 3D position (3 coordinates) with orientation (3 Euler angles or a 4-element unit quaternion). Choosing a singularity-free unit quaternion makes the configuration dimension `nq` differ from the velocity dimension `nv`, giving `nq = nv + 1`. Because `q` and `v` do not live in the same Euclidean vector space, naive addition such as `q += v*dt` breaks the unit-quaternion norm; integration and differencing must preserve the Lie group structure via `pin.integrate(model, q, v*dt)`.

### Underactuated Systems

Most floating-base robots are **underactuated**, meaning they have fewer independent control inputs than degrees of freedom. A legged robot has no thrusters bolted to its pelvis, so it can only accelerate its torso by pushing against the ground with its feet. Similarly, a standard quadrotor must control 6-DOF pose using only 4 rotor thrusts. That does not mean every floating-base system is underactuated. A spacecraft with 6-axis thrusters or an omnidirectional multirotor is fully actuated. A legged robot with sufficient multi-limb contacts satisfying friction constraints can also control all 6 base DOFs. Ultimately, controllability depends on both the number of independent inputs and the active contacts.

Partitioning the manipulator equation into base rows (`b`) and joint rows (`j`) makes this structure explicit:

```
[ M_bb  M_bj ] [ a_base  ]   [ C_b ]   [ g_b ]   [  0  ]   [ J_{c,b}^T ]
[ M_jb  M_jj ] [ q̈_joints] + [ C_j ] + [ g_j ] = [ τ_j ] + [ J_{c,j}^T ] λ
```

The `0` in the top block of the torque vector reflects the hard physical constraint that no motor acts directly on the base. Here `λ` is the `k`-dimensional contact force vector, while `J_{c,b}` (`k×6`) and `J_{c,j}` (`k×n`) partition the full contact Jacobian `J_c` (`k×(6+n)`) into base and joint columns. Only contact forces and gravity can accelerate the base.

This is why legged locomotion is much harder to control than fixed-base manipulation. On a bolted arm, you command joint torques directly toward a target. On a quadruped or humanoid, you must synthesize joint torques `τ_j` that generate physically valid ground contact forces `λ` to steer the unactuated base without slipping or tipping.

### Centroidal Dynamics

Optimizing over the full `(6+n)`-DOF whole-body dynamics at every step is computationally too expensive. Legged-robot controllers therefore rely on **centroidal dynamics**, which aggregates the linear and angular momentum of all links at the system's CoM:

**Linear momentum:**
```
p = m v_CoM = Σ m_i v_i
```

**Angular momentum about CoM:**
```
L = Σ_i [ (r_i - r_CoM) × (m_i v_i) + I_i ω_i ]
```

Summing the Newton-Euler equations over the entire system cancels all internal joint torques and reaction forces, leaving only gravity and external contact forces to govern the rate of change of total momentum:

**Time derivative of centroidal momentum:**
```
ṗ = m g + Σ f_contact
L̇ = Σ (r_contact - r_CoM) × f_contact
```

These equations govern robot balance. When standing still, static stability requires the vertical projection of the CoM to remain inside the support polygon. While walking, the Zero-Moment Point (ZMP), defined as the center of pressure on the contact surface, must stay inside that polygon so the foot does not tip. Generalizing both criteria to 3D dynamic locomotion reduces balance to regulating the centroidal momenta `p` and `L` along a target trajectory.

Centroidal dynamics thus compresses the `(6+n)`-dimensional whole-body dynamics into a 6D space (3 linear and 3 angular momentum components) capturing what directly governs balance and locomotion. Locomotion controllers therefore plan a desired momentum trajectory and compatible contact forces in this 6D space first, then map them down to whole-body joint torques.

In Pinocchio, initializing a model with `pin.JointModelFreeFlyer()` lets you evaluate centroidal momentum `h`, the `6 × nv` centroidal momentum matrix `A_g(q)`, and the CoM position and velocity directly:

```python
# Computing centroidal dynamics in Pinocchio
import pinocchio as pin
import numpy as np

model = pin.buildModelFromUrdf("humanoid.urdf", pin.JointModelFreeFlyer())
data = model.createData()

q = pin.randomConfiguration(model)
v = np.random.randn(model.nv)

# Centroidal momentum
pin.computeCentroidalMomentum(model, data, q, v)
h = data.hg  # 6D centroidal momentum; Pinocchio orders it [linear; angular]
print("Angular momentum:", h.angular)
print("Linear momentum:", h.linear)

# Centroidal momentum matrix: h = A_g(q) * v
pin.computeCentroidalMap(model, data, q)
Ag = data.Ag  # 6 x nv
h_check = Ag @ v
print("Centroidal momentum (via Ag):", h_check)

# CoM position and velocity
pin.centerOfMass(model, data, q, v)
print("CoM position:", data.com[0])
print("CoM velocity:", data.vcom[0])
```

### Structure of Centroidal-Dynamics-Based Locomotion Control

In practical legged-robot controllers, contact scheduling, centroidal dynamics, and whole-body dynamics operate in a hierarchical pipeline:

```
[Contact Schedule] → [Centroidal Trajectory Optimization] → [Whole-Body Control] → [Joint Torques]

Stage 1: Decide which foot touches the ground and when (gait pattern)
Stage 2: Plan CoM trajectory + contact forces consistent with centroidal dynamics
Stage 3: Compute torques that meet the centroidal target while satisfying joint-level constraints
Stage 4: Command torques to the motors
```

Stage 3 of this pipeline, whole-body control, is covered alongside QP-based controller design in Ch. 6 (§6.7).

> **Further reading**
> - Orin et al., "Centroidal Dynamics of a Humanoid Robot", Autonomous Robots 2013 — an analysis of centroidal dynamics for humanoids
> - Wensing et al., "Optimization-Based Control for Dynamic Legged Robots", IEEE T-RO 2024 (arXiv 2022) — a survey of locomotion control
> - Russ Tedrake, *Underactuated Robotics*, Ch. "Walking" (https://underactuated.csail.mit.edu/) — the relationship between underactuated systems and walking
> - Carpentier, Mansard, "Pinocchio: fast forward and inverse dynamics for poly-articulated systems" (https://github.com/stack-of-tasks/pinocchio) — Pinocchio's centroidal dynamics implementation

---

## 5.9 Further Reading

The best entry point depends on your mathematical background and goals:

**Undergraduate introduction to dynamics:**

> - Spong, Hutchinson, Vidyasagar, *Robot Modeling and Control* — an accessible undergraduate text with a thorough step-by-step derivation of the manipulator equation.
> - Craig, *Introduction to Robotics: Mechanics and Control* — takes a practical engineering perspective, though lighter on mathematical rigor.

**Graduate-level mathematical foundations and algorithms:**

> - Murray, Li, Sastry, *A Mathematical Introduction to Robotic Manipulation* (https://www.cds.caltech.edu/~murray/mlswiki/) — develops dynamics rigorously via Lie groups and Lie algebras. Free PDF available, though steep as a first text.
> - Featherstone, *Rigid Body Dynamics Algorithms* — a graduate-level reference systematically covering spatial vector algebra, RNEA, ABA, and the composite rigid body algorithm.

**Unifying dynamics with control and optimization:**

> - Russ Tedrake, *Underactuated Robotics* (https://underactuated.csail.mit.edu/) — connects rigid-body dynamics directly to trajectory optimization and feedback control, with free lecture videos on MIT OCW.

**Core libraries and simulators:**

> - Pinocchio (https://github.com/stack-of-tasks/pinocchio) — fast C++/Python rigid-body dynamics supporting RNEA, ABA, CRBA, centroidal dynamics, analytical derivatives, and autodiff via CasADi and CppAD (Pinocchio 3.x).
> - Drake (https://drake.mit.edu/) — an integrated simulation, optimization, and control framework built around `MultibodyPlant` and a rich mathematical programming interface suited to trajectory optimization.
> - MuJoCo (https://mujoco.org/) — a fast physics engine maintained by DeepMind and widely adopted for contact-rich robot learning.
> - PyBullet (https://pybullet.org/) — the Python interface to Bullet Physics. Easy to install and teach with, though contact fidelity and speed depend heavily on articulated-body tuning, contact parameters, and time step, requiring task-specific benchmarking.

---

## Technical Timeline

```
1687 ── Newton's laws of motion (Principia Mathematica)
1788 ── Lagrange's analytical mechanics (Mécanique Analytique)
1965 ── Uicker analyzes spatial linkage dynamics using 4×4 matrices (Northwestern PhD thesis)
1980 ── Luh, Walker, Paul's recursive Newton-Euler algorithm (RNEA, O(n))
1983 ── Featherstone's Articulated Body Algorithm (ABA, O(n) forward dynamics)
1987 ── Featherstone, *Robot Dynamics Algorithms* (Kluwer) — consolidates dynamics algorithms using spatial vectors
2000 ── Stewart's mathematical treatment of rigid contact dynamics (SIAM Review)
2001 ── ODE (Open Dynamics Engine) — early open-source physics engine
2012 ── MuJoCo released (Todorov, Erez, Tassa)
2015 ── Pinocchio 1.0 released (LAAS-CNRS)
2016 ── Bullet Physics 2.x → PyBullet interface
2021 ── DeepMind acquires MuJoCo and makes it free (source released May 2022 under Apache 2.0)
2022 ── Drake 1.0 (MIT → Toyota Research Institute)
2022 ── MuJoCo 2.3 released (the implicitfast integrator was added in 2.3.3 in March 2023; the elliptic friction cone was available earlier)
2023 ── MuJoCo 3.0: MJX (JAX backend for GPU parallelism)
2024 ── Pinocchio 3.0 stable release: CasADi and CppAD autodiff support
```

---

## Summary

1. The manipulator equation `M(q)q̈ + C(q,q̇)q̇ + g(q) = τ` is the standard template for rigid-body dynamics.
2. RNEA solves inverse dynamics (finding `τ`) and ABA solves forward dynamics (finding `q̈`), both in `O(n)` time.
3. Contact introduces inequality constraints and discontinuities that sharply increase simulation and control difficulty, so the contact model and simulator must be evaluated together for the target task.
4. For floating-base systems, centroidal dynamics compresses full-body motion into 6D momentum equations driven solely by gravity and contact forces.
5. In practice, use verified libraries such as Pinocchio or Drake, while checking what coordinate frames, gravity conventions, and contact assumptions each API uses.

Dynamics models compute how forces and torques govern robot motion, yet real systems constantly face unmodeled friction, payload weight changes, and unexpected disturbances. Control theory, which uses sensor feedback to compensate for this uncertainty and maintain desired states and forces, follows in Ch. 6.
