# Ch.6 — Control Theory

Ch. 5 established how applied torques accelerate a robot's joints and body, and how to compute the torques required to produce a desired motion. Real robots, however, do not move as cleanly as textbook equations: unmodeled joint friction, changing payload masses, unexpected disturbances, and sensor noise intervene at every instant. Feeding torques computed once from a dynamics model in open loop cannot hold a reference trajectory reliably. Instead, a feedback loop (control) must read sensor measurements and continuously reduce the error against the target.

Control starts with single-loop PID tracking, then moves to state-space representations and LQR for coupled multivariable systems. MPC incorporates physical constraints such as torque limits and obstacles directly into the optimization, while impedance and admittance control regulate physical contact and whole-body control (WBC) coordinates multi-contact motion. Finally, Lyapunov stability along with adaptive and robust control provide mathematical safety guarantees for the closed loop.

---

## 6.1 Where Control Is Used

Once the perception module estimates the state of the environment and the robot from sensors such as cameras and inertial measurement units (IMUs), the control module uses those estimates to compute actuator commands. Those commands drive the system safely and accurately to a target state. Poorly computed commands can make the robot oscillate violently around its target or diverge and collide with surrounding equipment. In real robotic systems, a controller performs three core tasks:

- **Accurate position tracking**: Sending large currents without feedback causes joints to overshoot the target angle due to inertia, oscillate, or stop in the wrong place. The controller checks the error between measured position and target at every tick and adjusts commands for smooth convergence.
- **Disturbance rejection**: On real hardware, unmodeled variations such as slippery floors, sudden wind gusts, and heavier-than-expected payloads occur constantly. Closing a feedback loop between sensors and actuators detects the resulting error and compensates immediately.
- **Safe contact**: Robots sharing space with people or handling fragile objects must limit the contact forces applied to the environment as well as hit geometric positions accurately.

Formalizing these requirements and analyzing stability naturally brings matrix algebra, eigenvalues, and differential equations into play as the core language of control theory. Practical controller design starts with the simplest and still most widely used method in the field: PID control.

---

## 6.2 PID Control

Minorsky formalized Proportional-Integral-Derivative (PID) control mathematically in 1922 while analyzing automatic ship steering. Over a century later, it remains a mainstay of industrial practice. Because its equations are intuitive and each term has a clear role, it is usually the first method taught in control theory.

### Basic Structure

At time `t`, define the error `e(t) = r(t) - y(t)` as the difference between the target reference `r(t)` and the measured output `y(t)`. A PID controller sums the current value, past accumulation, and future rate-of-change trend of this error to compute the control input `u(t)`:

```
u(t) = Kp * e(t) + Ki * integral(e(τ)dτ, 0, t) + Kd * de(t)/dt
```

Each term plays a distinct role, and raising or lowering its gain changes the system's response markedly:

- **P (Proportional)**: computes a control input proportional to the current error. Raising `Kp` speeds up the response, but pushing it too high invites overshoot and oscillation. On a plant without a free integrator (`1/s`), proportional control alone leaves a non-zero steady-state error under a step command, because the corrective input shrinks right alongside the error near the target. Even when a plant includes a free integrator, as when force integrates to velocity and position on a frictionless pure inertia, a step command only reaches zero steady-state error in the absence of steady loads. Constant disturbances such as gravity still leave the steady-state offset needed to counter them.
- **I (Integral)**: adds an input proportional to the accumulated past error. Even a tiny persistent offset grows the integral over time and raises the control command. The I term is therefore essential for eliminating steady-state error, especially when lifting a robot arm against constant disturbances like gravity or static friction. The catch is **integrator wind-up**: if the actuator saturates while the error stays large, the integral keeps accumulating and causes massive overshoot once the system finally reaches the target. Real implementations always include **anti-windup** logic that freezes or backs out the integral whenever the output saturates.
- **D (Derivative)**: provides braking proportional to the rate of change of the error. When the system approaches the target rapidly and the error shrinks quickly, the D term acts like a brake in the opposite direction to curb overshoot. However, differentiation amplifies high-frequency components, namely sensor noise. Because physical encoders and force sensors always carry noise, a low-pass filter precedes the D term in practice. When noise is severe, loops often drop the D term altogether to run PI control.

### Python Implementation

Translating the textbook equation directly into code immediately runs into discrete-time integration error, derivative noise amplification, and integrator wind-up. The `PIDController` class below implements trapezoidal integration, a low-pass filter on the D term, and clamping-based anti-windup, followed by an example driving a 1-DOF mass to target position `1.0` at `1 kHz`.

```python
class PIDController:
    """Discrete-time PID controller. Includes anti-windup."""

    def __init__(self, kp: float, ki: float, kd: float, dt: float,
                 output_limit: tuple[float, float] = (-float('inf'), float('inf')),
                 d_filter_coeff: float = 0.1):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.output_limit = output_limit
        self.d_filter_coeff = d_filter_coeff  # Low-pass filter coefficient for the D term

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_d_filtered = 0.0

    def compute(self, error: float) -> float:
        # Proportional
        p_term = self.kp * error

        # Integral (trapezoidal integration)
        self.integral += 0.5 * (error + self.prev_error) * self.dt
        i_term = self.ki * self.integral

        # Derivative (with low-pass filter)
        d_raw = (error - self.prev_error) / self.dt
        d_filtered = (self.d_filter_coeff * d_raw
                      + (1.0 - self.d_filter_coeff) * self.prev_d_filtered)
        d_term = self.kd * d_filtered

        # Control output
        output = p_term + i_term + d_term

        # Output saturation + anti-windup (clamping)
        lo, hi = self.output_limit
        if output > hi:
            output = hi
            # Anti-windup: back out the integral on saturation
            self.integral -= 0.5 * (error + self.prev_error) * self.dt
        elif output < lo:
            output = lo
            self.integral -= 0.5 * (error + self.prev_error) * self.dt

        self.prev_error = error
        self.prev_d_filtered = d_filtered
        return output


# Usage example: 1-DOF position control
import numpy as np

dt = 0.001  # 1 kHz control period
pid = PIDController(kp=100.0, ki=10.0, kd=5.0, dt=dt,
                    output_limit=(-50.0, 50.0))

position = 0.0
velocity = 0.0
mass = 1.0
target = 1.0

positions = []
for step in range(5000):
    error = target - position
    force = pid.compute(error)

    # Simple second-order position dynamics: F = ma, with damping
    acceleration = (force - 0.5 * velocity) / mass
    velocity += acceleration * dt
    position += velocity * dt
    positions.append(position)
```

### Tuning Methods

Although a PID controller has a simple structure, its performance varies widely depending on how `Kp`, `Ki`, and `Kd` are chosen. Two tuning procedures are standard in practice.

In the classical **Ziegler-Nichols method**, set `Ki = 0` and `Kd = 0` and raise `Kp` gradually until the system enters sustained, undamped oscillation. Measure the critical gain `Ku` and oscillation period `Tu` at that threshold, then substitute them into the gain formulas:

```
PID:  Kp = 0.6 * Ku,  Ki = 2 * Kp / Tu,  Kd = Kp * Tu / 8
PI:   Kp = 0.45 * Ku,  Ki = 1.2 * Kp / Tu
P:    Kp = 0.5 * Ku
```

Because Ziegler-Nichols rules emphasize disturbance rejection, they produce aggressive responses with significant overshoot and should serve only as a starting point to refine against observed waveforms. Moreover, driving a physical robot arm into sustained oscillation carries a high risk of hardware damage, so practitioners more commonly follow an **empirical tuning** sequence:

1. Start safely with `Ki` and `Kd` set to zero.
2. Raise `Kp` gradually until the response is reasonably fast without sustained oscillation.
3. If steady-state error persists near the target, add `Ki` slowly while verifying anti-windup behavior.
4. If overshoot is large, add `Kd` incrementally while tuning the low-pass filter cutoff to prevent sensor-noise chatter.

Whenever a dynamics model is available, find a safe initial gain range in simulation first, then transfer to the physical robot for fine-tuning.

### Limits of PID

Despite its convenience, PID has clear structural limits that push robotics engineers toward higher-dimensional controllers:

- **Single-input, single-output (SISO) design**: Running independent PID loops on each joint degrades performance on dynamically coupled systems like a 6-axis arm. When joint 1 moves rapidly, centrifugal and Coriolis forces act directly as disturbances on joint 2.
- **Linearity assumption**: PID is a linear controller, whereas rigid-body robot dynamics are nonlinear with configuration-dependent inertia. Gains tuned around one operating point respond differently when the arm extends fully or picks up a heavy object.
- **No native constraint handling**: Physical constraints such as torque limits, joint range limits, and velocity caps cannot be embedded inside the PID law. They must be patched externally via output saturation or anti-windup.
- **Reactive without prediction**: PID reacts only to present error, past accumulated error, and instantaneous rate of change without anticipating upcoming trajectory changes or dynamics. Fast, accurate trajectory tracking requires adding an inverse-dynamics feedforward term.

In industrial manipulators with weak inter-joint coupling or high gear ratios that suppress dynamic coupling, PID variants remain widely used for joint servos. Moving to high-speed multi-axis control, or to strongly coupled systems such as an inverted pendulum or a legged robot, requires stepping beyond input-output loops. The controller needs a state-space representation that models the entire internal state simultaneously.

---

## 6.3 State-Space Representation

Classical PID determines its input solely from the error between target and output. By contrast, the **state-space representation**, the starting point of modern control theory, bundles every key internal variable into a single vector and models their evolution directly.

### Basic Form

A continuous-time linear time-invariant (LTI) system takes the first-order matrix form:

```
x_dot(t) = A * x(t) + B * u(t)    (state equation)
y(t)     = C * x(t) + D * u(t)    (output equation)
```

- `x(t)`: state vector (`n × 1`), the minimal set of internal variables needed to determine future system behavior.
- `u(t)`: input vector (`m × 1`), control inputs such as motor torque or voltage.
- `y(t)`: output vector (`p × 1`), values actually measured by sensors such as encoders or an IMU.
- `A`: system matrix (`n × n`), governing how the state evolves on its own with no external input.
- `B`: input matrix (`n × m`), representing how control inputs affect each state derivative.
- `C`: output matrix (`p × n`), mapping internal states to measurable outputs.
- `D`: feedthrough matrix (`p × m`), capturing direct, un-delayed transmission from input to output (zero in most physical systems with inertia).

Consider a 1-DOF mass-spring-damper (`m * x_ddot + c * x_dot + k * x = F`). Choosing `x1 = position` and `x2 = velocity` as the state vector puts the state-space matrices into the form below. Here `m` is mass, `c` is the damping coefficient, `k` is the spring constant, and `F` is the external force. Mass `m` shares its symbol with the input dimension `m` above, so context distinguishes them:

```
A = [[0, 1], [-k/m, -c/m]]
B = [[0], [1/m]]
C = [[1, 0]]   (position measured only)
D = [[0]]
```

### Relationship to Transfer Functions

Taking the Laplace transform links the state-space equations directly to the classical transfer function `G(s) = C * (sI - A)^(-1) * B + D`. Transfer functions are convenient when examining frequency response or stability margins in SISO systems. For MIMO robot control with multiple coupled inputs and outputs, however, the state-space representation is far more natural because the coupling appears directly in the matrix entries.

### Controllability

Before designing a controller, a basic question is whether the available actuators can drive every state variable as desired. A system is **controllable** if a finite-time control input exists to move it from any initial state to any target state, which is tested by the rank of the controllability matrix:

```
C_ctrl = [B, A*B, A^2*B, ..., A^(n-1)*B]
```

In an `n`-dimensional system, `rank(C_ctrl) = n` means complete controllability. If `rank(C_ctrl) < n`, there exists a subspace of states that no control input can reach, regardless of magnitude. In problems that only require stabilizing the system, such as infinite-horizon LQR, a solution still exists under the weaker condition of **stabilizability**, meaning any uncontrollable modes decay naturally on their own.

### Observability

The dual question applies to sensing. Often not every state variable can be measured directly, as when an encoder gives position without velocity or a sensor measures cart position without pendulum angle. If the initial state `x(0)` can still be uniquely inferred from the recorded output `y(t)`, the system is **observable**, tested via the observability matrix:

```
O = [C; C*A; C*A^2; ...; C*A^(n-1)]
```

Full rank (`rank(O) = n`) guarantees that a state estimator such as a Luenberger observer or Kalman filter converges to the true internal state.

### Why Move from PID to State-Space

Even on a 2-DOF robot arm, rotating one joint rapidly imposes centrifugal and Coriolis forces on the other. Independent joint PID loops treat this coupling purely as an unknown disturbance for the integral term to chase after the fact, causing sluggish or oscillatory responses. State-space methods write the entire system, including all joint positions and velocities, into a single model and compute the input vector `u` across every state simultaneously. LQR and MPC both operate within this framework.

The script below linearizes a cart-pole (inverted pendulum) around its upright equilibrium `theta ≈ 0` and uses the `python-control` library to check controllability, observability, and open-loop eigenvalues:

```python
import numpy as np
import control  # pip install control

# Inverted pendulum state-space model
# State: [x, x_dot, theta, theta_dot]
# x: cart position, theta: pendulum angle (from vertical)
M = 1.0    # Cart mass (kg)
m = 0.1    # Pendulum mass (kg)
l = 0.5    # Pendulum length (m)
g = 9.81   # Gravity (m/s^2)

# Linearized state-space matrices (around theta ≈ 0)
A = np.array([
    [0, 1, 0, 0],
    [0, 0, -m * g / M, 0],
    [0, 0, 0, 1],
    [0, 0, (M + m) * g / (M * l), 0]
])
B = np.array([[0], [1 / M], [0], [-1 / (M * l)]])
C = np.array([[1, 0, 0, 0],
              [0, 0, 1, 0]])  # Measure cart position and pendulum angle
D = np.zeros((2, 1))

# Check controllability
ctrb_matrix = control.ctrb(A, B)
print(f"Controllability matrix rank: {np.linalg.matrix_rank(ctrb_matrix)}")  # 4 = controllable

# Check observability
obsv_matrix = control.obsv(A, C)
print(f"Observability matrix rank: {np.linalg.matrix_rank(obsv_matrix)}")  # 4 = observable

# System poles (eigenvalues of A)
eigenvalues = np.linalg.eigvals(A)
print(f"System poles: {eigenvalues}")
# If there is a pole with positive real part → unstable system (the inverted pendulum is such a case)
```

In the output, both `ctrb` and `obsv` have rank 4, satisfying controllability and observability. Yet one eigenvalue of the system matrix `A` has a positive real part because the open-loop pendulum falls as soon as it is released. LQR provides a systematic way to compute a state-feedback gain `K` that balances this unstable pendulum while trading off cart position error against actuator effort.

---

## 6.4 LQR (Linear-Quadratic Regulator)

With state feedback `u(t) = -K * x(t)`, one option is **pole placement**: manually assigning the eigenvalues of the closed-loop matrix `(A - BK)` to compute `K`. Once the state exceeds about four variables, however, guessing where to place those poles for both fast response and low effort becomes impractical. LQR instead defines a quadratic cost function that weights state error alongside control input energy, then solves a Riccati equation to obtain the optimal feedback gain `K` automatically.

### Cost Function

LQR seeks the control sequence `u(t)` that minimizes an infinite-horizon quadratic cost balancing regulation error against control effort:

```
J = integral_0^inf (x(t)^T * Q * x(t) + u(t)^T * R * u(t)) dt
```

- `Q` (`n × n`, positive semi-definite): state-error penalty, encoding how strongly deviations of each state variable from zero are penalized.
- `R` (`m × m`, positive definite): input-effort penalty, encoding how costly it is to expend actuator energy.

Weighting `Q` more heavily drives the state to zero faster at the cost of larger actuator spikes; weighting `R` more heavily saves control effort with gentler, slower convergence. Rather than guessing closed-loop pole locations, engineers adjust the relative ratio of `Q` and `R` to balance precision against energy savings.

### Tuning Q and R

A reliable starting heuristic (Bryson's rule) initializes `Q` and `R` as diagonal matrices using the inverse square of each variable's maximum acceptable deviation, normalizing mismatched units such as meters, radians, and Newtons:

```
Q_ii = 1 / (maximum allowable value of x_i)^2
R_jj = 1 / (maximum allowable value of u_j)^2
```

For the cart-pole, bounding cart travel within `0.5 m`, pendulum tilt within `0.1 rad`, and force within `20 N` gives:

```
Q = diag(1/0.5^2, 0, 1/0.1^2, 0) = diag(4, 0, 100, 0)
R = [1/20^2] = [0.0025]
```

Treat Bryson's rule as an initial baseline, then refine the weights against closed-loop simulations.

### Algebraic Riccati Equation (ARE)

Because the dynamics are linear and the cost is quadratic over an infinite horizon, the optimal control law turns out to be constant linear state feedback `u(t) = -K * x(t)`. The gain `K` is computed from the unique positive semi-definite solution `P` of the continuous-time Algebraic Riccati Equation:

```
A^T * P + P * A - P * B * R^(-1) * B^T * P + Q = 0
```

From `P`, the optimal gain and control law are determined as follows:

Optimal state-feedback gain: `K = R^(-1) * B^T * P`

Control law: `u(t) = -K * x(t)`

In theory, suppose `(A, B)` is stabilizable, `(Q^(1/2), A)` is detectable, and `R` is positive definite. Then the ARE has a unique solution, and every eigenvalue of the closed-loop matrix `(A - BK)` has a strictly negative real part. That guarantees asymptotic stability mathematically.

### Python Implementation

Applying `scipy.linalg.solve_continuous_are` to our linearized cart-pole computes `K`, shifts the unstable open-loop pole into the left half-plane, and stabilizes a 10-degree initial tilt back to upright:

```python
import numpy as np
from scipy.linalg import solve_continuous_are

# Use the inverted pendulum model from the previous section
M, m, l, g = 1.0, 0.1, 0.5, 9.81

A = np.array([
    [0, 1, 0, 0],
    [0, 0, -m * g / M, 0],
    [0, 0, 0, 1],
    [0, 0, (M + m) * g / (M * l), 0]
])
B = np.array([[0], [1 / M], [0], [-1 / (M * l)]])

# Cost function weights
Q = np.diag([4.0, 0.0, 100.0, 0.0])  # Position, velocity, angle, angular velocity
R = np.array([[0.0025]])

# Solve the ARE
P = solve_continuous_are(A, B, Q, R)

# Compute the optimal gain
K = np.linalg.inv(R) @ B.T @ P
print(f"LQR gain K: {K}")

# Check closed-loop poles
A_cl = A - B @ K
eigenvalues_cl = np.linalg.eigvals(A_cl)
print(f"Closed-loop poles: {eigenvalues_cl}")
# All real parts are negative → stable


def simulate_lqr(A, B, K, x0, dt=0.001, t_final=5.0):
    """Closed-loop LQR simulation (Euler integration)."""
    n_steps = int(t_final / dt)
    n = A.shape[0]
    x_history = np.zeros((n_steps, n))
    u_history = np.zeros((n_steps, 1))

    x = x0.copy()
    for i in range(n_steps):
        u = -K @ x
        x_history[i] = x.flatten()
        u_history[i] = u.flatten()
        x_dot = A @ x + B @ u
        x = x + x_dot * dt

    return x_history, u_history


# Initial condition: pendulum tilted 10 degrees
x0 = np.array([[0.0], [0.0], [np.radians(10)], [0.0]])
x_hist, u_hist = simulate_lqr(A, B, K, x0)

# Success if x_hist[:, 2] converges to 0
print(f"Final pendulum angle: {np.degrees(x_hist[-1, 2]):.4f} deg")
```

### Limits of LQR

LQR solves unconstrained linear stabilization cleanly, yet four limitations push modern robots beyond it:

- **Local linearity assumption**: Nonlinear systems must be linearized around an equilibrium or nominal trajectory; far from that point, performance degrades rapidly.
- **No explicit constraints**: Torque ceilings, joint stops, and obstacle boundaries cannot be enforced inside standard LQR. If actuators saturate, both optimality and the stability guarantee break down.
- **Full-state feedback required**: Computing `u = -Kx` requires every component of `x` at each tick. Unmeasured states must be reconstructed by an observer such as a Kalman filter, and combining LQR with a Kalman filter yields LQG.
- **Regulation around the origin**: Standard LQR drives the state to zero; tracking a time-varying reference trajectory requires transforming into error coordinates or linearizing around the trajectory to extend it into tracking LQR.

In particular, the inability to include physical constraints directly inside the control law is a major bottleneck in robotics. A legged robot must satisfy its ZMP constraint before stepping, and a manipulator must stay within torque limits. Enforcing these limits directly requires an optimization-based controller that treats constraints as first-class elements of the formulation: MPC.

---

## 6.5 MPC (Model Predictive Control)

**MPC** computes an optimal sequence of control inputs in real time over a finite future horizon starting from the current state at every control tick. Whereas LQR precomputes a closed-form infinite-horizon solution offline, MPC solves an optimization problem online. That lets inequality constraints such as torque limits and obstacle avoidance enter the problem formulation directly. This flexibility has made MPC a standard control method for legged robots, drones, and autonomous vehicles.

### Basic Concept

At each discrete time step `k`, MPC runs a five-step receding-horizon loop:

1. Measure or estimate the current state `x(k)`.
2. Roll the dynamics model forward `N` steps into the future.
3. Solve for the optimal control sequence `{u(k), u(k+1), ..., u(k+N-1)}` minimizing the cost function subject to state and input constraints.
4. Apply only the first command `u(k)` to the actuators and discard the rest of the plan.
5. Advance one step, acquire the new state `x(k+1)`, and repeat from step 1.

Because the entire optimization is re-solved at every cycle using fresh measurements, this **receding horizon** strategy turns open-loop trajectory optimization into closed-loop feedback capable of rejecting disturbances and model error.

### Why MPC Is Useful in Robotics

MPC addresses each of the major blind spots in PID and standard LQR:

- **Native constraint handling**: Torque limits, joint range limits, velocity bounds, friction cones, and obstacle avoidance enter directly as inequality constraints. Basic PID and LQR cannot represent these bounds directly and require workarounds such as output saturation clamping, reference governors, or constrained-LQR extensions.
- **Nonlinear models**: Extending to Nonlinear MPC (NMPC) embeds the full nonlinear dynamics model directly in the prediction without linear approximation.
- **Proactive lookahead**: Instead of reacting after error accumulates, MPC anticipates upcoming transitions, for instance a legged robot shifting its center of mass (CoM) *before* lifting a foot for the next step.
- **Multi-objective trade-offs**: Competing priorities such as tracking accuracy and energy consumption combine as weighted terms in a single cost function, separated cleanly from hard safety and hardware constraints.

### Linear MPC vs Nonlinear MPC

Depending on how the dynamics are modeled, MPC takes one of two forms:

- **Linear MPC**: combines a linear discrete-time model (`x(k+1) = A*x(k) + B*u(k)`), a quadratic cost, and linear inequality constraints so that each tick solves a convex Quadratic Program (QP). Any feasible convex QP avoids local-minimum traps and yields a global optimum. Actual solve time still depends on problem size, matrix sparsity, solver implementation, and hardware.
- **Nonlinear MPC**: keeps nonlinear dynamics or nonlinear obstacle constraints directly, turning the problem into a non-convex Nonlinear Program (NLP) that is harder to solve and yields local optima.

In practice, choose Linear MPC when the dynamics are mildly nonlinear around a trajectory or when update rates must be very high. Turn to NMPC when strong nonlinearities, such as flips or rapid attitude changes, dominate and the control rate allows more compute time.

### Real-Time Issues

The price of online optimization is compute time: every solve must finish inside the control budget. Running MPC synchronously inside a `1 kHz` loop leaves less than `1 ms` for state acquisition, problem setup, and QP/NLP convergence. Consequently, many robotic stacks run MPC as an outer planner at `50–200 Hz` feeding reference trajectories or contact forces to a faster inner tracking loop.

Popular solvers for real-time deployment include:

For Linear MPC (QPs and SQP subproblems):
- **OSQP** (https://osqp.org/): operator-splitting ADMM solver tailored to sparse QPs; widely used for Linear MPC.
- **qpOASES**: active-set solver with warm-starting, well suited to solving sequences of similar QPs across consecutive ticks.
- **ECOS/Clarabel**: interior-point solvers supporting second-order cone programming (SOCP) constraints (such as exact 3D friction cones) alongside linear and quadratic constraints.

For Nonlinear MPC (NLPs):
- **CasADi** + **IPOPT**: standard research and prototyping toolchain combining automatic differentiation (AD) for Jacobians and Hessians with a general-purpose interior-point NLP solver.
- **acados** (https://docs.acados.org/): builds on CasADi models and generates tailored C code for real-time embedded execution.
- **FORCESPRO, SNOPT**: high-performance commercial solvers also used in industrial and autonomous-driving production systems.

A synchronous solve taking `5 ms` caps the loop at `200 Hz` on paper. In practice, the time budget must also absorb sensor preprocessing, communication latency, and OS jitter. Overall timing design changes depending on whether the stack uses asynchronous solves or a separate inner loop.

### Linear MPC Python Example

To implement Linear MPC in code, the entire prediction horizon is assembled into a single sparse QP matrix. First, stack all states `[x(0), ..., x(N)]` and inputs `[u(0), ..., u(N-1)]` into the decision vector `z`. The dynamics `x(k+1) = Ax(k) + Bu(k)` then become sparse equality constraints (`A_eq * z = l_eq`), while state and input limits become simple box bounds (`A_ineq`). The example below assembles this QP for a 1-axis double integrator with a 2D state (position, velocity) and a 1D acceleration input, then solves it with `osqp` to extract the first optimal input and predicted trajectory:

```python
import numpy as np
from scipy import sparse
import osqp

def linear_mpc(A, B, Q, R, Q_f, x0, N, x_min, x_max, u_min, u_max):
    """
    Linear MPC: convert to QP and solve with OSQP.

    A, B: discrete-time system matrices
    Q: state cost (stage)
    R: input cost
    Q_f: terminal cost
    x0: current state
    N: prediction horizon
    x_min, x_max: state constraints
    u_min, u_max: input constraints
    """
    n = A.shape[0]  # State dimension
    m = B.shape[1]  # Input dimension

    # Decision variable: z = [x(0), x(1), ..., x(N), u(0), ..., u(N-1)]
    n_var = (N + 1) * n + N * m

    # --- Cost function matrices (P, q) ---
    # min 0.5 * z^T P z + q^T z
    P_blocks = [sparse.kron(sparse.eye(N), Q)]      # x(0) ~ x(N-1)
    P_blocks.append(Q_f)                              # x(N) terminal cost
    P_blocks.append(sparse.kron(sparse.eye(N), R))   # u(0) ~ u(N-1)
    P = sparse.block_diag(P_blocks, format='csc')
    q = np.zeros(n_var)

    # --- Equality constraints: dynamics ---
    # x(k+1) = A*x(k) + B*u(k)
    # → A*x(k) + B*u(k) - x(k+1) = 0
    Ax_eq = sparse.kron(sparse.eye(N + 1), -sparse.eye(n), format='lil')  # format that allows slice assignment
    # Fill A into the sub-diagonal blocks
    for i in range(N):
        row_start = (i + 1) * n
        col_start = i * n
        Ax_eq[row_start:row_start + n, col_start:col_start + n] = A

    Bu_eq = sparse.lil_matrix(((N + 1) * n, N * m))
    for i in range(N):
        Bu_eq[(i + 1) * n:(i + 2) * n, i * m:(i + 1) * m] = B
    Bu_eq = sparse.csc_matrix(Bu_eq)

    A_eq = sparse.hstack([Ax_eq, Bu_eq], format='csc')
    l_eq = np.zeros((N + 1) * n)
    l_eq[:n] = -x0.flatten()  # Initial condition
    u_eq = l_eq.copy()

    # --- Inequality constraints: state and input bounds ---
    A_ineq = sparse.eye(n_var, format='csc')
    l_ineq = np.concatenate([
        np.tile(x_min, N + 1),
        np.tile(u_min, N)
    ])
    u_ineq = np.concatenate([
        np.tile(x_max, N + 1),
        np.tile(u_max, N)
    ])

    # --- Combine all constraints ---
    A_total = sparse.vstack([A_eq, A_ineq], format='csc')
    l_total = np.concatenate([l_eq, l_ineq])
    u_total = np.concatenate([u_eq, u_ineq])

    # --- Solve with OSQP ---
    solver = osqp.OSQP()
    solver.setup(P, q, A_total, l_total, u_total,
                 warm_starting=True, verbose=False,
                 eps_abs=1e-6, eps_rel=1e-6)
    result = solver.solve()

    if result.info.status != 'solved':
        print(f"MPC solve failed: {result.info.status}")
        return None, None

    # Return the first input u(0) and predicted state trajectory
    u_opt = result.x[(N + 1) * n:(N + 1) * n + m]
    x_pred = result.x[:(N + 1) * n].reshape(N + 1, n)
    return u_opt, x_pred


# Usage example: 1-axis double integrator (2D state: position, velocity)
dt = 0.1
A_d = np.array([[1, dt], [0, 1]])   # Discrete time
B_d = np.array([[0.5 * dt**2], [dt]])
n, m_ctrl = 2, 1

Q_mpc = sparse.diags([10.0, 1.0])
R_mpc = sparse.diags([0.1])
Q_f_mpc = sparse.diags([100.0, 10.0])  # Make terminal cost large

x0 = np.array([5.0, 0.0])  # Initial position 5 m, velocity 0
N_horizon = 20

x_min_val = np.array([-10.0, -5.0])
x_max_val = np.array([10.0, 5.0])
u_min_val = np.array([-1.0])   # Acceleration limit
u_max_val = np.array([1.0])

u_opt, x_pred = linear_mpc(
    A_d, B_d,
    Q_mpc, R_mpc, Q_f_mpc,
    x0, N_horizon,
    x_min_val, x_max_val,
    u_min_val, u_max_val
)
print(f"Optimal control input: {u_opt}")
print(f"Predicted trajectory (position): {x_pred[:5, 0]}")
```

### Industry Cases

- **Boston Dynamics Atlas**: According to Boston Dynamics' published technical blog post "Picking Up Momentum" (January 2023, https://bostondynamics.com/blog/picking-up-momentum/), MPC sits at the core of the Atlas control architecture. For demanding tasks such as picking up a heavy tool bag, jumping onto a scaffold, and throwing it, the controller integrated whole-body joint motion and link momenta directly inside the MPC model. It also included object interaction forces to generate trajectories in real time.

PID, LQR, and MPC focus primarily on driving states such as position or velocity to target values. When a robot makes physical contact with a rigid desk, a person, or a fragile object and exchanges forces, insisting purely on position puts excessive impact forces on the object or the robot itself. Handling physical contact smoothly requires impedance and admittance control, which regulate the relationship between force and motion together.

---

## 6.6 Impedance/Admittance Control

When a robot moves through free space, tracking position accurately is enough. The moment its end-effector touches a rigid surface, physical interaction with the environment governs whether the task succeeds.

### Position Control vs Force Control vs Impedance Control

Physical interaction highlights a sharp contrast among three control paradigms:

- **Position Control**: drives tracking error to zero. That works well in free space or against soft materials, but against a stiff surface any tiny position error explodes into large contact forces (`(environment stiffness) × (position error)`). Suppose a robot reaches for a cup on a table whose modeled height is off by just `1 mm`. Pure position control pushes hard toward that target `1 mm` below the surface and produces a huge impact force.
- **Force Control**: regulates a desired contact force instead of position, which is essential for polishing or assembly tasks. In free space with zero reaction force, however, pure force control accelerates uncontrollably, and on contact it remains sensitive to force-sensor noise.
- **Impedance Control**: rather than insisting on position or force alone, impedance control shapes the dynamic relationship between position deviation and force so the robot behaves like a programmable virtual spring-damper. In free space it tracks the desired pose like a position controller; on contact, force yields gently in proportion to deflection instead of resisting rigidly.

### Virtual Spring-Damper Model

In impedance control, formulated by Hogan (1985), the robot end-effector is designed to follow a user-specified virtual mass-spring-damper relation:

```
F = M_d * (x_ddot_d - x_ddot) + D_d * (x_dot_d - x_dot) + K_d * (x_d - x)
```

Because acceleration feedback and virtual inertia `M_d` are difficult to match cleanly in practice, implementations often omit the inertia term and use the spring-damper form:

```
F = K_d * (x_d - x) + D_d * (x_dot_d - x_dot)
```

- `K_d`: virtual stiffness. Raising this value tightens position tracking at the cost of larger contact forces on impact.
- `D_d`: virtual damping. This viscous term opposes velocity and suppresses oscillation.
- `M_d`: virtual inertia. Altering the robot's apparent mass requires accurate inverse-dynamics compensation; omitting this term leaves the robot's physical inertia unchanged.

Thus, adjusting `K_d` and `D_d` alone changes how the same robot handles very different tasks:
- Grasping a fragile glass: low `K_d` for gentle contact, appropriate `D_d` to damp oscillation.
- Tightening a bolt: high `K_d` so the tool engages firmly and accurately.
- Physical human-robot collaboration: very low `K_d` for compliance so brushing against a person causes no injury.

Suppose a 1-DOF robot targets `0.15 m` while a stiff wall (`k = 10,000 N/m`) sits at `0.10 m`. The simulation below shows how impedance control avoids excessive force and stabilizes smoothly in front of the wall:

```python
import numpy as np

class ImpedanceController:
    """Cartesian-space impedance controller (1-DOF simplified)."""

    def __init__(self, k_d: float, d_d: float, m_d: float = 0.0):
        self.k_d = k_d   # Virtual stiffness (N/m)
        self.d_d = d_d   # Virtual damping (N*s/m)
        self.m_d = m_d   # Virtual inertia (kg)

    def compute_force(self, x_d, x, x_dot_d, x_dot,
                      x_ddot_d=0.0, x_ddot=0.0) -> float:
        """Compute force according to the target impedance relation."""
        f = (self.k_d * (x_d - x)
             + self.d_d * (x_dot_d - x_dot)
             + self.m_d * (x_ddot_d - x_ddot))
        return f


# Simulation: robot approaches a wall and makes contact
dt = 0.001
controller = ImpedanceController(k_d=500.0, d_d=50.0)

# Robot + environment
robot_mass = 2.0
position = 0.0
velocity = 0.0
target_position = 0.15  # Target position
wall_position = 0.10    # Wall position (closer than the target)
wall_stiffness = 10000.0  # Wall stiffness

positions = []
forces = []
contact_forces = []

for step in range(10000):
    # Environment contact force
    if position > wall_position:
        f_env = -wall_stiffness * (position - wall_position)
    else:
        f_env = 0.0

    # Impedance control output
    f_ctrl = controller.compute_force(
        x_d=target_position, x=position,
        x_dot_d=0.0, x_dot=velocity
    )

    # Dynamics
    acceleration = (f_ctrl + f_env) / robot_mass
    velocity += acceleration * dt
    position += velocity * dt

    positions.append(position)
    forces.append(f_ctrl)
    contact_forces.append(-f_env)

# Result: position stabilizes near wall_position
# At steady state 500*(0.15-x) = 10000*(x-0.10), so x ≈ 0.1024 m, contact force ≈ 24 N
print(f"Final position: {positions[-1]:.4f} m (wall: {wall_position} m)")
print(f"Final contact force: {contact_forces[-1]:.2f} N")
# Pure position control pushing to target_position (0.15 m) would have hit the wall with 10000 N/m * 0.05 m = 500 N
```

As the simulation shows, pure position control would have pushed into the wall with 500 N of force. Impedance control (`k_d = 500 N/m`) instead stops slightly inside the wall surface at `0.1024 m` and keeps the contact force around 24 N.

### Admittance Control

A close counterpart in practice with the opposite signal flow is **admittance control**. Whereas impedance control takes a position deviation and outputs a force or joint torque command, admittance control measures external contact force with a force sensor, feeds it through a virtual impedance model, and outputs a modified position or velocity command:

```
x_d_new = x_d + (1 / K_d) * F_ext      # stiffness term: force -> position offset
x_dot_d = (1 / D_d) * F_ext             # damping term: force -> desired velocity (not the force derivative)
```

Why distinguish the two? Most commercial industrial arms ship with a tightly closed inner high-stiffness position loop and expose only position or velocity interfaces rather than torque commands. On such robots, mounting a wrist force/torque (F/T) sensor to measure `F_ext` and shifting the target position accordingly via admittance control is the practical solution. By contrast, torque-controlled research manipulators such as the Franka Emika Panda accept external joint-torque commands directly. They can therefore run impedance control directly without a wrist force sensor, or with joint-torque sensors alone.

So far, the focus has been on controlling the single end-effector of a robot arm. A 30-DOF humanoid or quadruped, however, must balance on its feet while opening a door with its hand. Coordinating multiple objectives and multi-contact constraints across the entire body requires whole-body control.

---

## 6.7 Advanced: Whole-Body Control

Humanoids and quadrupeds have dozens of joints and must manage multiple contact points with the ground and objects through their feet and hands while keeping their center of mass balanced. Independent joint PID loops cannot satisfy these complex physical constraints and balance requirements. Robots therefore treat the entire body as a single system and compute all joint torques together via **whole-body control (WBC)**.

### Task-Space vs Joint-Space

Understanding whole-body control starts with the difference between the coordinate spaces in which control is specified:

- **Joint-space control**: regulates joint angles `q` directly. The structure is simple. Yet achieving task goals such as moving a fingertip above a cup or shifting the center of mass over the left foot requires solving inverse kinematics (IK) upstream to obtain a joint trajectory first.
- **Task-space control**: defines targets and errors directly in task coordinates such as Cartesian end-effector pose or center-of-mass position. The goal is intuitive to specify, and the controller internally maps it into joint torques using the robot's dynamics and Jacobian.

### Operational Space Control (Khatib, 1987)

The theoretical foundation for task-space control comes from Khatib's Operational Space Framework. Adding external end-effector forces `F_ext` to the joint-space dynamics derived in Ch. 5 gives:

```
M(q) * q_ddot + C(q, q_dot) * q_dot + g(q) = tau + J^T * F_ext
```

Here `M(q)`, `C(q, q_dot)`, `g(q)`, and `tau` are the inertia matrix, Coriolis/centrifugal matrix, gravity torque, and joint torque from Ch. 5 §5.3. Although `C(q, q_dot)` shares a symbol with the state-space output matrix `C` in §6.3, the two matrices are completely unrelated. `J` is the end-effector Jacobian, and `F_ext` is the external force applied at the end-effector.

Projecting this equation through the Jacobian `J` into task-space coordinates `x` yields task-space dynamics with the same structure:

```
Lambda(q) * x_ddot + mu(q, q_dot) * x_dot + p(q) = F + F_ext
```

Here `Lambda = (J * M^(-1) * J^T)^(-1)` is the **operational space inertia matrix** felt at the end-effector. To realize a desired task-space acceleration `x_ddot_d`, joint torques are computed in inverse-dynamics form as:

```
tau = J^T * Lambda * (x_ddot_d - J_dot * q_dot) + C * q_dot + g(q)
```

Setting `x_ddot_d` with the impedance law from §6.6 makes the end-effector behave in task space as a virtual spring-damper with the chosen stiffness and damping.

### QP-Based Whole-Body Control

When the degrees of freedom match without inequality constraints, Khatib's equation gives a closed-form solution directly. On legged robots with torque limits, non-slip friction bounds on the feet, and multiple simultaneous tasks, however, analytical inversion alone is insufficient. Modern WBC therefore solves a QP at every control tick, typically `500 Hz–1 kHz`. That optimization finds the optimal joint accelerations, contact forces, and torques that satisfy all constraints together:

```
minimize    || J_task * q_ddot + J_task_dot * q_dot - x_ddot_d ||^2  (task tracking)
subject to  M(q)*q_ddot + h(q,q_dot) = S^T*tau + J_c^T*F_c  (dynamics)
            F_c ∈ friction cone                   (contact force constraint)
            tau_min ≤ tau ≤ tau_max               (torque limits)
```

Here `J_task` is the task Jacobian for the tracked target (hand position, CoM, etc.), and `J_c` is the contact Jacobian. `F_c` denotes the contact forces at each contact point, while `S` is the actuator selection matrix selecting actuated joints and zeroing out unactuated floating-base DOFs.

**Multi-task priority**: During walking, tasks such as reaching with the right hand, keeping the torso balanced, and staying clear of joint limits often conflict. Controllers therefore enforce a clear hierarchy aligned with physical safety:

1. Highest priority: physical contact constraints (stance feet must not slip or lift) and joint limits.
2. High priority: balance (CoM and upper-body posture regulation).
3. Medium priority: end-effector trajectory tracking.
4. Low priority: null-space regularization keeping elbows and torso in a natural nominal posture using remaining DOFs.

Strict priorities can be enforced via null-space projections or sequential hierarchical QPs solved top-down; alternatively, soft priorities combine all objectives into a single weighted QP for simpler implementation and faster solves.

### Contact-Consistent Control

For a legged robot's stance feet to push reliably without slipping or tipping, the QP restricts every contact wrench `F_c` to physically realizable bounds:

- **Unilateral contact**: feet can push into the ground, never pull (`F_z >= 0`).
- **Friction cone**: tangential shear cannot exceed normal force scaled by friction (`sqrt(F_x^2 + F_y^2) <= mu * F_z`).
- **ZMP/Center of Pressure (CoP) constraint**: the center of pressure must stay inside the foot's support polygon to avoid rolling onto an edge.

Because the Euclidean friction cone `sqrt(F_x^2 + F_y^2) <= mu * F_z` is a quadratic second-order cone rather than linear, standard QP solvers cannot handle it directly. In practice, WBC approximates the cone with a 4- or 8-sided polyhedron (`n_edges = 8` below) to express it as linear inequalities `A_cone * F <= 0`. The function below builds that linearized constraint matrix for friction coefficient `mu`:

```python
import numpy as np

def linearized_friction_cone(mu, n_edges=8):
    """
    Polyhedral approximation of the friction cone.
    Returns: constraint matrix in the form A_cone * F <= 0.
    F = [fx, fy, fz]^T
    """
    A_rows = []
    for i in range(n_edges):
        theta = 2 * np.pi * i / n_edges
        # mu * fz >= cos(theta)*fx + sin(theta)*fy
        # → cos(theta)*fx + sin(theta)*fy - mu*fz <= 0
        row = [np.cos(theta), np.sin(theta), -mu]
        A_rows.append(row)
    # fz >= 0 → -fz <= 0
    A_rows.append([0, 0, -1])
    return np.array(A_rows)

# Friction coefficient 0.7, octagonal approximation
A_friction = linearized_friction_cone(mu=0.7)
print(f"Friction cone constraint matrix shape: {A_friction.shape}")
# (9, 3) → 9 linear inequalities approximate the 3D friction cone
```

Combining those 8 tangential inequalities and 1 normal-force inequality into a single `(9, 3)` matrix allows any QP solver to compute non-slipping contact forces in real time.

Even when PID, LQR, MPC, impedance control, and WBC generate the right motions and contact forces, engineers still need a mathematical guarantee that the closed loop will never diverge before powering on hardware. Stability analysis and uncertainty handling provide that final safeguard.

---

## 6.8 Advanced: Lyapunov Stability and Adaptive Control

Succeeding across a handful of simulated initial conditions does not guarantee the robot will stay upright under untested states or disturbances. **Lyapunov stability theory** provides the formal tools to prove closed-loop stability rigorously, especially for nonlinear systems.

### Lyapunov Stability

Consider an autonomous nonlinear system `x_dot = f(x)` with an equilibrium at the origin (`f(0) = 0`). Proposed by Lyapunov in 1892, **Lyapunov's direct method** determines stability without solving the differential equations directly by constructing a scalar "virtual energy" function `V(x)`. The origin is Lyapunov stable if `V(x)` satisfies three conditions:

1. `V(0) = 0`
2. `V(x) > 0` for all `x != 0` (positive definite)
3. `V_dot(x) = dV/dx * f(x) <= 0` (non-increasing over time)

Going a step further, if `V_dot(x) < 0` strictly for all `x != 0`, the equilibrium is **asymptotically stable**: every trajectory starting near the equilibrium converges to the origin over time.

The physical intuition comes from mechanical energy: if a system has non-negative energy that only dissipates over time due to friction or damping, it must eventually settle at its lowest-energy equilibrium. Because no universal formula generates `V(x)` for arbitrary systems, engineers choose candidates case by case. Total mechanical energy (kinetic plus potential) works naturally as a first candidate for mechanical systems. Likewise, for the closed-loop LQR system in §6.4, the quadratic form `V(x) = x^T * P * x` built from the ARE solution `P` proves stability.

### Adaptive Control

When a robot arm lifts a box of unknown weight or joint reducer friction drifts with temperature and wear, fixed dynamics parameters limit tracking precision. **Adaptive control** embeds an online parameter estimator inside the controller so unknown parameters are estimated and compensated simultaneously while the robot moves.

Rigid-body manipulator dynamics are linear in the unknown inertial and friction parameters `theta` (link masses, moments of inertia, friction coefficients), allowing a known kinematic **regressor matrix** `Y` to be factored out:

```
M(q)*q_ddot + C(q,q_dot)*q_dot + g(q) = Y(q, q_dot, q_ddot) * theta
```

A classic adaptive control law using this form (Slotine–Li, 1987) is:

```
tau = Y * theta_hat - K_d * s
theta_hat_dot = -Gamma * Y^T * s
```

Here `s = q̃_dot + Λ*q̃` (`q̃ = q - q_d`) is a sliding tracking variable combining position and velocity errors. `theta_hat` is the current parameter estimate, and `Gamma` is a positive-definite adaptation gain matrix regulating the estimation rate. In the original Slotine–Li (1987) formulation, `Y` is evaluated using a reference velocity `q_dot_r = q_dot_d - Λ*q̃` and its time derivative instead of noisy measured acceleration `q_ddot`. This avoids measuring joint accelerations directly on hardware.

Choosing the composite Lyapunov candidate `V = 0.5*s^T*M*s + 0.5*theta_tilde^T*Gamma^(-1)*theta_tilde` and using the skew-symmetry property (`M_dot - 2C`) establishes `V_dot <= 0`, proving that tracking error `q̃` converges to zero. However, zero tracking error does not guarantee that `theta_hat` converges to the true physical parameters `theta`; accurate parameter identification requires the reference trajectory to satisfy **persistent excitation**, containing sufficiently rich frequencies and motion.

### Robust Control

Unlike adaptive control, which estimates parameters online, **robust control** designs a fixed controller able to withstand worst-case uncertainties and disturbances whenever their upper **bounds** are known in advance:

- **H-infinity control**: limits worst-case performance degradation by bounding the induced `L2` gain from disturbance energy to control error energy below a set level $\gamma$. This bounds the amplification ratio rather than absolute error: if disturbance energy increases, the error bound scales proportionally. Solving the underlying Riccati inequalities or linear matrix inequalities (LMIs) defends against worst-case disturbances, which can make nominal responses somewhat conservative.
- **Sliding Mode Control (SMC)**: drives the system state onto a predefined sliding surface in finite time and slides it along that surface to the origin. While highly robust to model uncertainty and disturbances, high-frequency sign switching near the surface causes **chattering** that stresses actuators, typically mitigated in practice with a smooth boundary layer or higher-order sliding modes.

### When to Use, When Not to Use

Selection criteria across controllers based on model accuracy and operating requirements are summarized below:

| Situation | Recommended | Not recommended |
|------|------|--------|
| Accurate model, sufficiently linear | LQR, MPC | Adaptive control (overdesign) |
| Large parameter uncertainty | Adaptive control | Relying on PID alone |
| Known uncertainty bound | Robust control (H-inf) | Adaptive control (unnecessary) |
| Safety certification required | Lyapunov-based proofs | "It worked in simulation so OK" |
| Rapid prototyping | PID + feedforward | H-infinity from the start |

Choosing among adaptive control, sliding mode, MPC, and PID depends on the structure of model uncertainty and the level of mathematical guarantee the task requires. In safety-certified systems such as collaborative robots working near people or autonomous vehicles, listing successful simulation runs is not enough; rigorous analysis such as Lyapunov stability proofs must back up the design. Functional safety standards mandate hazard analysis, safety integrity levels, and verification and validation (V&V) evidence rather than a single proof technique. Formal stability results therefore serve as core supporting evidence in the overall safety case.

---

## 6.9 Further Reading

> **Åström & Murray, "Feedback Systems: An Introduction for Scientists and Engineers"**
> https://fbswiki.org/
> Free PDF. An introductory text that connects PID, state-space methods, and frequency response.

> **Steve Brunton, "Control Bootcamp" (YouTube)**
> https://www.youtube.com/playlist?list=PLMrJAkhIeNNR20Mz-VpzgfQs5zrYi085m
> Explains state-space, controllability, observability, and LQR in videos of 5–30 minutes each. Useful for building intuition before reading textbook derivations.

> **Slotine & Li, "Applied Nonlinear Control"**
> A textbook covering nonlinear control, Lyapunov stability, and adaptive control. Useful for going deeper into the material in §6.8.

> **Russ Tedrake, "Underactuated Robotics" (MIT OCW)**
> https://underactuated.csail.mit.edu/
> Free online textbook and lectures. Covers MPC, trajectory optimization, and the connection between control and planning. Also the theoretical background of the Drake library.

> **python-control library**
> https://python-control.readthedocs.io/
> A Python library for analyzing and designing control systems, similar in functionality to MATLAB's Control System Toolbox. Supports Bode plots, root locus, and state-space analysis.

> **CasADi**
> https://web.casadi.org/
> A framework connecting automatic differentiation to NLP solvers such as IPOPT and SNOPT. Offers Python, MATLAB, and C++ interfaces.

> **OSQP (Operator Splitting Quadratic Program)**
> https://osqp.org/
> A QP solver deployable to embedded systems via code generation. Implemented in C with bindings for Python, MATLAB, and Julia.

> **Key papers**
> - [Hogan, "Impedance Control: An Approach to Manipulation: Part I—Theory" (ASME JDSMC 107(1), 1985)](https://doi.org/10.1115/1.3140702) — the original paper on impedance control (Part I of a three-part series).
> - [Khatib, "A Unified Approach for Motion and Force Control of Robot Manipulators: The Operational Space Formulation" (IEEE JRA 1987)](https://doi.org/10.1109/JRA.1987.1087068) — the original paper on Operational Space Control (IEEE JRA 3(1):43–53).
> - [Khazoom et al., "Tailoring Solution Accuracy for Fast Whole-Body Model Predictive Control of Legged Robots" (RA-L 2024, arXiv:2407.10789)](https://arxiv.org/abs/2407.10789) — solves a single SQP iteration's QP subproblem to low accuracy via ADMM (OSQP) to run whole-body NMPC in real time; executed at 90 Hz (dt=25 ms) on the MIT Humanoid hardware.

---

## Technical Timeline

```
1922 ── PID control formalized from automatic ship steering stability analysis (Minorsky)
1960 ── State-space theory (Kalman)
1960 ── LQR (Kalman)
1981 ── H-infinity optimal sensitivity problem formulated (Zames)
1985 ── Impedance Control concept (Hogan)
1987 ── Operational Space Control (Khatib)
1989 ── State-space solution to H-infinity control (Doyle, Glover, Khargonekar, Francis)
2002 ── Explicit MPC (Bemporad et al.): fast-sampling MPC via offline piecewise-linear control laws
2010 ── Fast online MPC (Wang & Boyd): structure-exploiting online QP reaching 200 Hz on the paper's benchmark
2023 ── Boston Dynamics Atlas: public technical description of MPC covering whole-body motion and object forces
```

---

Every controller in this chapter assumes that a target state or reference trajectory `r(t)` is already given. In a real task, however, the robot must first decide which path reaches a cup on a cluttered desk without hitting obstacles and how to generate a smooth reference trajectory within torque and velocity limits. Motion planning and trajectory optimization, which solve that upstream problem, follow in Ch. 7.
