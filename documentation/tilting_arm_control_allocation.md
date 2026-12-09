# Tilting-arm drone: actuator effectiveness and control allocation

Analysis date: 2026-10-25. Local source revision:
`06cc133f04ffeb0ff090850f3dc1fe9ac7ade74c`.
Yaw-control configuration section added: 2026-11-01, against the same source revision.

This document describes the implementation in this checkout, especially
`ActuatorEffectivenessTiltRotors.cpp/.hpp`. The equations below distinguish
the geometric model from the commands actually produced by the code.
The comparison uses the local `ActuatorEffectivenessTiltrotorVTOL` and checks
its main architecture against PX4 upstream. Local shared rotor/allocation code
also contains modifications, including a physical-coefficient mode.

## 1. Main idea and terminology

**The custom implementation solves for two virtual thrust components per rotor,
then converts each pair into a motor magnitude and a servo angle.** This makes
the geometric allocation matrix constant even while the rotors tilt.

Here, *effectiveness* means the forces and torques produced by an actuator
variable. It does not mean motor energy efficiency. The effectiveness source
builds the forward model; a separate allocation algorithm approximately inverts
that model.

For example, four tilting rotors give eight virtual variables and six requested
body-axis controls. Whether all six can be controlled depends on geometry,
matrix rank, actuator limits, and the commands supplied by the controllers.

## 2. Coordinates, rotor axes, and parameters

All vectors below are expressed in the vehicle body frame: **X forward, Y right,
Z down**. Rotor position is relative to the center of gravity. Thus an upward
thrust direction is `(0, 0, -1)`.

For rotor index `i`, `RotorGeometry` in the custom header stores:

| Symbol | C++ member | Parameters | Meaning |
| --- | --- | --- | --- |
| $\mathbf r_i$ | `position` | `CA_ROTORi_PX/PY/PZ` | Fixed rotor position, metres |
| $\mathbf a_i$ | `thrust_axis` | `CA_ROTORi_AX/AY/AZ` | Thrust direction at zero tilt |
| $\mathbf h_i$ | `tilt_axis` | `CA_SV_TLi_AX/AY/AZ` | Axis about which the arm/rotor tilts |
| $C_i$ | `thrust_coef` | `CA_ROTORi_CT`, or `PCT` with method 3 | Thrust coefficient |
| $K_i$ | `moment_ratio` | `CA_ROTORi_KM`, or `PKM` with method 3 | Reaction-torque ratio/coefficient |
| $\theta_{i,\min},\theta_{i,\max}$ | `tilt_min_angle`, `tilt_max_angle` | `CA_SV_TLi_MINA/MAXA` | Angles corresponding to servo endpoints |

Replace `i` by the zero-based index, for example `CA_SV_TL0_AY`.
Angles are configured in degrees and converted to radians in `updateParams()`.

There are **two different rotation axes to distinguish**:

- The propeller spins about its shaft; the thrust vector follows that shaft,
  with the configured direction/sign convention. The reaction-torque sign is
  encoded in `KM` (or `PKM`), documented as positive for CCW and negative for CW.
- The arm tilts about `tilt_axis`. This is the hinge direction, expressed in
  body coordinates. Its sign defines positive tilt by the right-hand rule.

`computeEffectivenessMatrix()` normalizes both input vectors and requires:

$$
\|\mathbf a_i\|=\|\mathbf h_i\|=1,
\qquad \mathbf h_i\cdot\mathbf a_i=0.
$$

The implementation rejects zero-length axes and rejects a normalized dot
product with absolute value greater than `FLT_EPSILON` (about $1.19\times10^{-7}$).
Rejected rotors keep their reserved actuator slots, with zero matrix columns.
A near-zero thrust coefficient also leaves zero columns.

Define the second direction in the rotor's tilt plane as:

$$
\mathbf b_i=\mathbf h_i\times\mathbf a_i.
$$

Rodrigues' rotation formula gives the thrust direction at angle $\theta_i$:

$$
\begin{aligned}
\mathbf d_i(\theta_i)
&=R(\mathbf h_i,\theta_i)\mathbf a_i\\
&=\mathbf a_i\cos\theta_i
 +(\mathbf h_i\times\mathbf a_i)\sin\theta_i
 +\mathbf h_i(\mathbf h_i\cdot\mathbf a_i)(1-\cos\theta_i)\\
&=\mathbf a_i\cos\theta_i+\mathbf b_i\sin\theta_i.
\end{aligned}
$$

The last equality explains the orthogonality requirement and the two-column
construction in the code. This is exact for the assumed geometry, without a
small-angle approximation.

For example, if $\mathbf a=(0,0,-1)$ and $\mathbf h=(0,1,0)$:

$$
\mathbf b=(-1,0,0),\qquad
\mathbf d(\theta)=(-\sin\theta,0,-\cos\theta).
$$

Positive tilt therefore points backwards in this custom convention. Reversing
the hinge vector reverses the positive tilt direction. This matters when
comparing with the stock `TowardsFront` convention.

The model keeps $\mathbf r_i$ fixed. It does not model rotor-center movement
around an offset hinge, moving mass/center of gravity, servo dynamics, or rotor
gyroscopic torques.

## 3. Force, torque, and the effectiveness matrix

### 3.1 Rotor model

Let $\lambda_i\geq0$ denote the scalar rotor effort used by the forward model.
In the legacy allocation path this is a thrust-like allocation variable. It
must not automatically be interpreted as PWM, RPM, or angular speed squared.

For the legacy `CT/KM` coefficient convention:

$$
\begin{aligned}
\mathbf F_i &= C_i\lambda_i\mathbf d_i(\theta_i),\\
\boldsymbol\tau_i
 &=\mathbf r_i\times\mathbf F_i
   -C_i K_i\lambda_i\mathbf d_i(\theta_i).
\end{aligned}
$$

The two torque contributions are the moment of thrust about the center of
gravity and the propeller's reaction torque. The minus sign is the one used
in the source code.

For method 3, the matrix instead uses physical coefficients:

$$
C_i=\mathrm{PCT}_i,\quad Q_i=\mathrm{PKM}_i,\quad
\mathbf F_i=C_i\lambda_i\mathbf d_i,\quad
\boldsymbol\tau_i=\mathbf r_i\times\mathbf F_i-Q_i\lambda_i\mathbf d_i.
$$

Its intended physical variable is $\lambda_i=n_i^2$, where $n_i$ is speed in
**krpm**, not rad/s. `PCT` has units N/(krpm)$^2$ and `PKM` has units
N m/(krpm)$^2$. Section 8 explains why the current method-3 output conversion
does not preserve the custom tilt model.

### 3.2 Virtual variables

Introduce:

$$
c_i=\lambda_i\cos\theta_i,\qquad
s_i=\lambda_i\sin\theta_i.
$$

Define $\gamma_i=C_iK_i$ in legacy mode, or $\gamma_i=Q_i$ in physical mode.
The two effectiveness columns belonging to rotor $i$ are:

$$
\mathbf B_{c_i}=
\begin{bmatrix}
C_i(\mathbf r_i\times\mathbf a_i)-\gamma_i\mathbf a_i\\
C_i\mathbf a_i
\end{bmatrix},\qquad
\mathbf B_{s_i}=
\begin{bmatrix}
C_i(\mathbf r_i\times\mathbf b_i)-\gamma_i\mathbf b_i\\
C_i\mathbf b_i
\end{bmatrix}.
$$

The requested wrench and virtual actuator vectors are ordered as:

$$
\mathbf w=
\begin{bmatrix}\tau_x&\tau_y&\tau_z&F_x&F_y&F_z\end{bmatrix}^{T},
\qquad
\mathbf z=
\begin{bmatrix}c_0&\cdots&c_{N-1}&s_0&\cdots&s_{N-1}\end{bmatrix}^{T}.
$$

Then:

$$
\boxed{\mathbf w=B\mathbf z},\qquad
B=\begin{bmatrix}
\mathbf B_{c_0}&\cdots&\mathbf B_{c_{N-1}}&
\mathbf B_{s_0}&\cdots&\mathbf B_{s_{N-1}}
\end{bmatrix}.
$$

The active block is $6\times2N$; storage in the base class is $6\times16$.
All geometry and coefficients in these columns are constant between
configuration changes. Neither measured nor commanded tilt angles are needed
to rebuild $B$ every control iteration.

### 3.3 Corresponding C++ structure

`computeEffectivenessMatrix()` constructs:

```cpp
thrust_cost = ct * thrust_axis;                 // C_i a_i
thrust_sint = ct * tilt_axis.cross(thrust_axis); // C_i b_i
moment_cost = position.cross(thrust_cost) - gamma * thrust_axis;
moment_sint = position.cross(thrust_sint) - gamma * tilt_axis.cross(thrust_axis);
```

It writes rows 0..2 as moments and rows 3..5 as forces. With starting offset
`j`, the cosine column is `j + i` and the sine column is `j + N + i`.

`addActuators()` registers the first $N$ slots as `MOTORS` and the next $N$
as `SERVOS`. **During allocation these slots hold virtual components**, rather
than motor magnitudes and servo positions. `updateSetpoint()` changes their
meaning after the linear allocation step.

## 4. Real-time allocation

### 4.1 Source and algorithm selection

These are separate parameters:

| Parameter | Value | Selected behavior |
| --- | --- | --- |
| `CA_AIRFRAME` | `16` | Custom `ActuatorEffectivenessTiltRotors` geometry |
| `CA_AIRFRAME` | `3` | PX4 `ActuatorEffectivenessTiltrotorVTOL` geometry |
| `CA_METHOD` | `2` | Automatic algorithm selection by effectiveness source |
| `CA_METHOD` | `0` | Pseudoinverse with subsequent output clipping |
| `CA_METHOD` | `1` | Sequential desaturation |
| `CA_METHOD` | `3` | Locally added physical-coefficient pseudoinverse |

The custom class inherits one allocation matrix and requests ordinary
`PSEUDO_INVERSE` when the method is automatic. It requests RPY normalization.
The included tilting-rotor airframe scripts select airframe 16 and do not
explicitly override `CA_METHOD`; parameter defaults or saved settings determine
the active method on an actual vehicle.

### 4.2 Allocation equation and normalization

Ignoring PX4 scaling, trims, and limits, pseudoinverse allocation is:

$$
\mathbf z^*=B^+\mathbf w_{sp}.
$$

For an achievable request this selects a minimum-Euclidean-norm virtual
solution. Otherwise it gives a least-squares solution. It is not an electrical
power optimization. For example,
$\|\mathbf z\|^2=\sum_i(c_i^2+s_i^2)=\sum_i\lambda_i^2$.

In the ordinary PX4 pseudoinverse implementation, the actual equation is:

$$
M=\operatorname{normalize}(B^+),\qquad
\boxed{\mathbf z^*=\mathbf z_{trim}
 +M(\mathbf w_{sp}-\mathbf w_{trim})}.
$$

`matrix::geninv()` computes the inverse. `updateControlAllocationMatrixScale()`
and `normalizeControlAllocationMatrix()` scale its columns for normalized
controller commands and zero small elements. Roll/pitch share a scale, yaw has
its own scale, and the three thrust columns share a scale in the normalization
routine. Consequently, ordinary controller setpoints are not automatically
torques in N m and forces in N. With the custom source, configuration trim and
linearization vectors start at zero.

The inverse is cached. `setEffectivenessMatrix()` marks it for recomputation;
`updatePseudoInverse()` recomputes it once when needed. The per-cycle work is
mainly a matrix-vector multiplication plus the per-rotor conversions below.

### 4.3 Recovering motor and servo commands

The ideal inverse of the virtual-variable transformation is:

$$
\lambda_i=\sqrt{c_i^2+s_i^2},\qquad
\theta_i=\operatorname{atan2}(s_i,c_i).
$$

However, the **current implementation** in `updateSetpoint()` does this:

```cpp
float tct = actuator_sp(id_mot);  // c_i
float tst = actuator_sp(id_sv);   // s_i
float rotor_sp = hypotf(tst, tct);
float tilt = atan2f(tst, tct + 0.05f);
float sv_sp = math::lerp(-1.f, 1.f,
    (tilt - tilt_min_angle) / (tilt_max_angle - tilt_min_angle));
actuator_sp(id_mot) = rotor_sp;
actuator_sp(id_sv) = sv_sp;
```

Equivalently:

$$
u_{motor,i}=\sqrt{c_i^2+s_i^2},\qquad
\hat\theta_i=\operatorname{atan2}(s_i,c_i+0.05),
$$

$$
u_{servo,i}=-1+
2\frac{\hat\theta_i-\theta_{i,\min}}
        {\theta_{i,\max}-\theta_{i,\min}}.
$$

For symmetric $[-90^\circ,+90^\circ]$ limits,
$u_{servo,i}=\hat\theta_i/(\pi/2)$.

The `+0.05` biases tilt toward zero for positive $c_i$, especially at low
effort. It also means the recovered commands do not exactly reconstruct the
allocated virtual vector, even before saturation. For $c=0.4,s=0.2$, the motor
magnitude is 0.447214; ideal tilt is $26.5651^\circ$, whereas the implementation
commands $23.9625^\circ$. The source does not explain the tuning rationale.

There is no additional square root from rotor effort to motor speed in this
custom `updateSetpoint()`. Downstream motor output processing may apply
`THR_MDL_FAC`; see `FunctionMotors::updateValues()`. Although the legacy `CT`
parameter description mentions a squared motor signal, the allocation matrix
is linear in its virtual variables. Identifying a variable with physical RPM
requires a consistent model through allocation and output processing.

### 4.4 Execution order and update rates

```mermaid
flowchart TD
    A[Controllers publish torque and thrust setpoints] --> B[ControlAllocator::Run]
    B --> C[Update matrix if requested]
    C --> D[allocate: cached pseudoinverse times requested wrench]
    D --> E[Virtual components c and s for each rotor]
    E --> F[TiltRotors::updateSetpoint: magnitude and biased atan2]
    F --> G[Handle stopped motors]
    G --> H[Optional output slew limits and final clipping]
    H --> I[Publish actuator_motors and actuator_servos]
```

`init()` registers a callback on `vehicle_torque_setpoint`.
`Run()` allocates when a new torque setpoint arrives and uses the latest stored
thrust setpoint. A thrust update alone does not set `do_update` in this checkout.
There is no fixed allocation frequency in the tilt class; the controller's
publication rate and work queue scheduling determine it. The constrained
`dt` range of 0.2..20 ms is for time-dependent processing, not a frequency promise.

For the custom source, `getEffectivenessMatrix()` returns false on
`NO_EXTERNAL_UPDATE`. It rebuilds on external configuration or motor-activation
updates. The generic allocator rate-limits ordinary matrix-update requests to
one per 100 ms, but **allocation continues on each new torque setpoint**.
Neither this rate limit nor a constant matrix prevents per-cycle tilt commands.

Final outputs normally have motor bounds $[0,1]$ and servo bounds $[-1,1]$.
Reversible-motor configuration can change motor bounds, but the custom recovery
always produces a nonnegative magnitude. Output function mapping then routes
`actuator_motors` and `actuator_servos` to the configured hardware/simulator.

## 5. Difference from PX4 TiltrotorVTOL

| Aspect | Custom `ActuatorEffectivenessTiltRotors` | PX4 `ActuatorEffectivenessTiltrotorVTOL` |
| --- | --- | --- |
| Airframe ID in this checkout | 16 | 3 |
| Main model | Two virtual thrust components per rotor | Motor thrust at a commanded collective tilt, plus tilt-servo torque columns |
| How tilt is chosen | Derived separately for each rotor from allocation | Collective tilt supplied by the VTOL controller; allocation can add differential tilt for yaw |
| Hinge representation | Full body-frame vector `CA_SV_TLi_AX/AY/AZ` | Tilt-plane azimuth `CA_SV_TLi_TD` and endpoint angles |
| Rotor-to-servo association | Rotor `i` is paired directly with servo `i` | `CA_ROTORi_TILT` maps each rotor to a tilt servo; sharing is possible |
| Matrices | One, containing cosine and sine virtual variables | Two: motors/tilts, and fixed-wing control surfaces |
| Automatic method | Pseudoinverse | Sequential desaturation for motors/tilts; pseudoinverse for surfaces |
| Translational allocation | Uses all three geometric force rows, subject to rank | Deliberately disables 3D motor thrust allocation; thrust is represented as a scalar in the Z row |
| Geometry updates during tilt | Matrix stays constant | Rotor axes/motor moment columns are updated with collective tilt |
| Flight phase behavior | No custom transition logic | Hover, forward-flight and transition logic; untiltable motors can stop in forward flight |
| Special handling | Magnitude and angle recovery | Collective tilt/thrust, spool-up handling, flaps/spoilers, custom yaw saturation reporting |

The stock-style class uses three helpers: `ActuatorEffectivenessRotors`,
`ActuatorEffectivenessTilts`, and `ActuatorEffectivenessControlSurfaces`.
The custom class constructs both virtual columns itself; it does not delegate
its tilt geometry to `ActuatorEffectivenessTilts`.

### 5.1 Stock rotor orientation and scalar thrust

Let $q\in[-1,1]$ be the stock normalized collective tilt and $\psi_i$ its tilt
direction/azimuth. The helper computes:

$$
\theta_i=\theta_{i,\min}
 +\frac{q+1}{2}(\theta_{i,\max}-\theta_{i,\min}),
$$

$$
\mathbf d_i^{VTOL}=
R_z(\psi_i)R_y(-\theta_i)
\begin{bmatrix}0\\0\\-1\end{bmatrix}
=\begin{bmatrix}
\sin\theta_i\cos\psi_i\\
\sin\theta_i\sin\psi_i\\
-\cos\theta_i
\end{bmatrix}.
$$

Thus `TowardsFront` ($\psi=0$) gives positive X thrust at positive tilt.
The corresponding right-hand hinge direction is
$(\sin\psi,-\cos\psi,0)$, which is $(0,-1,0)$ for forward tilt.

Motor moment columns are computed using these axes. However,
`enableThreeDimensionalThrust(false)` explicitly replaces the motor force rows
with:

$$
B_{F_x,i}=0,\qquad B_{F_y,i}=0,\qquad B_{F_z,i}=-C_i.
$$

This Z row represents commanded thrust magnitude, rather than the actual
vertical force of the tilted motor. The rotor's full geometric direction is
still used when computing moments.

### 5.2 Stock tilt commands and flight phases

The VTOL controller publishes `tiltrotor_extra_controls` with collective tilt
and collective thrust. `updateSetpoint()` maps collective tilt from $[0,1]$
to $[-1,1]$ and adds it to the forward-tilting servo outputs.

`ActuatorEffectivenessTilts::updateTorqueSign()` gives configured tilt servos
yaw-effectiveness signs based on position and tilt direction. Tilt columns have
zero thrust entries. Pitch tilt control is explicitly disabled by this VTOL
class. When tilt yaw control is present, differential-thrust yaw columns are
disabled. These servo columns are a simplified torque-control model, rather
than the custom two-component force decomposition.

Collective tilt changes larger than 0.01 mark the matrix for updating, subject
to the generic update rate limit. During configuration updates the matrix is
first built in the minimum/hover tilt position to establish normalization,
then refreshed using the current collective command. Forward-transition matrix
tilt is limited; back-transition assumes vertical motors in the matrix to
avoid a thrust spike. Forward flight directly applies the collective thrust
command to motor outputs. Normal tilt processing also checks motor spool-up.

Both implementations operate from a model and commands here; neither uses
measured servo-angle feedback in the paths described above.

## 6. Concrete geometries in this repository

The X configuration in
[`14002_tilt_rotor_x`](../ROMFS/px4fmu_common/init.d/airframes/14002_tilt_rotor_x)
and
[`14102_gz_tilt_rotor_x`](../ROMFS/px4fmu_common/init.d-posix/airframes/14102_gz_tilt_rotor_x)
uses the following values. All nominal thrust axes are $(0,0,-1)$; positions
are metres and the listed hinge vectors are normalized by the code.

| Rotor | $(r_x,r_y,r_z)$ | Configured hinge vector | $K_i$ |
| --- | --- | --- | --- |
| 0 | $(0.12,0.12,0)$ | $(1,1,0)$ | $+0.05$ |
| 1 | $(-0.12,-0.12,0)$ | $(-1,-1,0)$ | $+0.05$ |
| 2 | $(0.12,-0.12,0)$ | $(1,-1,0)$ | $-0.05$ |
| 3 | $(-0.12,0.12,0)$ | $(-1,1,0)$ | $-0.05$ |

For rotor 0, for example:

$$
\mathbf h_0=\frac{1}{\sqrt2}(1,1,0),\quad
\mathbf b_0=\frac{1}{\sqrt2}(-1,1,0),\quad
\mathbf d_0(\theta)=
\begin{bmatrix}-\sin\theta/\sqrt2\\\sin\theta/\sqrt2\\-\cos\theta\end{bmatrix}.
$$

The resulting raw $6\times8$ matrix has rank **6** for the scripted geometry
and coefficients. This establishes unconstrained geometric authority, rather
than feasibility of every simultaneous force/torque request.

The H configuration in
[`14101_gz_tilt_rotor_h`](../ROMFS/px4fmu_common/init.d-posix/airframes/14101_gz_tilt_rotor_h)
instead uses hinge vectors parallel to $\pm Y$. Its rotors tilt in XZ planes,
so the entire $F_y$ row is zero; its raw matrix has rank **5**. It cannot
generate direct body-Y force through these actuators.

These scripts specify defaults, not the vehicle's current saved parameters.
The ability to request lateral force also depends on upstream controllers:
adding this effectiveness source alone does not make the multicopter position
and attitude controllers generate an arbitrary six-axis wrench.

## 7. Making yaw use tilt-servo angles

**For the custom airframe (`CA_AIRFRAME=16`), there is currently no parameter
that selects servo-only yaw.** The stock TiltrotorVTOL has such a selection,
but its parameters do not activate the same behavior in the custom class.
This section documents the existing settings and a possible custom-code change;
no firmware or airframe parameters were changed when adding this section.

### 7.1 Why both motor effort and tilt can currently generate yaw

From the matrix in section 3, the yaw contribution of rotor $i$ is:

$$
\tau_{z,i}=g_{c_i}c_i+g_{s_i}s_i,
$$

$$
g_{c_i}=C_i(\mathbf r_i\times\mathbf a_i)_z-\gamma_i a_{i,z},
\qquad
g_{s_i}=C_i(\mathbf r_i\times\mathbf b_i)_z-\gamma_i b_{i,z}.
$$

For the included airframes, $\mathbf a_i=(0,0,-1)$ and the hinge axes are
horizontal. Consequently:

$$
\boxed{g_{c_i}=\gamma_i},\qquad
\boxed{g_{s_i}=C_i(r_{i,x}b_{i,y}-r_{i,y}b_{i,x})}.
$$

In legacy mode $\gamma_i=C_iK_i$. The first term supplies yaw by varying the
effort of opposite-spin propellers. The second supplies yaw by tilting thrust
to create a moment about the center of gravity. With both rows populated, the
pseudoinverse can use both mechanisms; it has no built-in preference for servos.
Changing a yaw-controller gain or `CA_METHOD` does not select the yaw mechanism.

Servo yaw requires a nonzero yaw lever arm
$r_{i,x}b_{i,y}-r_{i,y}b_{i,x}$ and enough independent, available tilt motion.
Tilting thrust directly toward or away from the center of gravity produces no
yaw moment from thrust. The rotor positions and hinge vectors must therefore
provide yaw authority before any selection can work.

### 7.2 Existing parameter selection in stock TiltrotorVTOL

This applies to an already configured **stock TiltrotorVTOL airframe
(`CA_AIRFRAME=3`)**. It is not a reason to change the custom drone's airframe ID.

1. Configure `CA_SV_TL_COUNT` for the physical tilt servos.
2. Assign each tilting rotor using `CA_ROTORi_TILT`: value `1` selects tilt
   servo index 0, value `2` selects index 1, and so on. Independent yaw motion
   needs independently driven servos with a useful yaw lever arm.
3. Set `CA_SV_TLi_CT=1` (**Yaw**) for the servos that should control yaw.
   Value `3` also makes `hasYawControl()` true, but this VTOL class disables
   tilt pitch control; use value `1` when the desired function is yaw.
4. Configure `CA_SV_TLi_TD`, `MINA/MAXA`, and output mapping to match the actual
   tilt direction and motion range. There must be usable travel for both yaw
   directions around the operating collective tilt.

For example, the yaw-related assignments for two independently tilting motors
are the following PX4 shell commands. These are a partial configuration, not a
complete airframe definition:

```sh
param set CA_SV_TL_COUNT 2
param set CA_ROTOR0_TILT 1
param set CA_ROTOR1_TILT 2
param set CA_SV_TL0_CT 1
param set CA_SV_TL1_CT 1
```

The code then follows this path:

```cpp
// ActuatorEffectivenessTiltrotorVTOL::getEffectivenessMatrix()
_mc_rotors.enableYawByDifferentialThrust(!_tilts.hasYawControl());
```

When `hasYawControl()` is true, `ActuatorEffectivenessRotors` sets the motor
yaw-row entries to zero. `ActuatorEffectivenessTilts` supplies the servo yaw
entries, with signs derived from position and tilt direction. Its sign check
requires lateral distance greater than 0.01 m in the tilt-plane coordinates.
`hasYawControl()` itself only checks the configured control modes, so an
unassigned or ineffective yaw-enabled servo can disable modeled motor yaw
without supplying useful replacement authority.

This is the selection exposed as **Use for control: Yaw** in PX4's
[tilt-servo configuration guide](https://docs.px4.io/main/en/config/actuators#tilt-servos-for-yaw-pitch-control).
The automatic motor-yaw suppression is visible in the
[upstream TiltrotorVTOL source](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTiltrotorVTOL.cpp).
Motor outputs can still change for thrust, roll, pitch, and coupled demands;
this selection removes their direct yaw contribution from the allocation model.

### 7.3 Equivalent allocation policy for the custom TiltRotors class

The custom class does not call `hasYawControl()` or
`enableYawByDifferentialThrust()`, and does not read `CA_SV_TLi_CT`.
The included custom airframe scripts even set those control selectors to `0`;
their tilt columns remain active because this class builds them directly.

To reserve the modeled yaw channel for the sine/tilt components, a possible
code change is to suppress the yaw entry of each cosine column while retaining
its sine-column yaw entry:

$$
\boxed{\widetilde B_{2,i}=0,\qquad
\widetilde B_{2,N+i}=B_{2,N+i}},\quad i=0,\ldots,N-1.
$$

For a matrix starting at `actuator_start_index`, the illustrative statement
below would go **after the existing inner loop has filled both columns** in
`ActuatorEffectivenessTiltRotors::computeEffectivenessMatrix()`:

```cpp
// Proposed allocation policy; not present in the current firmware.
// Keep the paired sine column's yaw entry unchanged.
effectiveness(ActuatorEffectiveness::YAW, i + actuator_start_index) = 0.f;
```

A configurable implementation would need a dedicated parameter/flag, passed
to matrix construction, and a configuration update when it changes. The current
class has neither this switch nor the statement above. The policy removes
direct yaw authority from the cosine columns for every rotor; it does not add
authority to geometries whose sine columns cannot generate yaw.

This is an **allocation approximation**, similar to stock motor-yaw suppression:
real propeller reaction torques remain. Differential motor effort needed for
other axes can still create unmodeled yaw, and coupled constraints can change
cosine components indirectly. Keep identified `KM` values available for a
physical forward model and assess the resulting coupling before treating this
as a complete control solution. The existing physical-mode and status-reporting
limitations in section 8 also remain relevant.

Setting all `CA_ROTORi_KM=0` is a parameter-only way to obtain
$g_{c_i}=0$ for the included vertical nominal thrust axes. However, it also
removes modeled reaction torque from **all axes in both column sets**. It is a
way to compare a simplified model, not a yaw-preference setting or a statement
that the real reaction torque is zero. It does not guarantee zero cosine-column
yaw for a general nonvertical nominal axis, and method 3 reads `PKM` instead.

### 7.4 Expected behavior on the included X geometry

For the X geometry in section 6, every sine column has the same positive
thrust-induced yaw coefficient:

$$
g_{s_i}=C\ell,\qquad \ell=0.12\sqrt2\ \mathrm{m}.
$$

Under the proposed yaw policy, an ideal symmetric hover-plus-yaw solution
with upward force magnitude $W$ is:

$$
c_i=c=\frac{W}{4C},\qquad
s_i=s=\frac{\tau_{z,sp}}{4C\ell},\qquad
\theta_i=\operatorname{atan2}(s,c),\qquad
\lambda_i=\sqrt{c^2+s^2}.
$$

These are geometric model quantities before controller normalization, the
implemented angle bias, and output limits. In this symmetric example the four
tilts have the same sign in their configured hinge conventions, their horizontal
forces cancel, and their yaw moments add. Motor magnitudes remain equal but
increase together with $|s|$ to maintain vertical lift. Actual joint/output
directions must match the configured hinge vectors.

Thus **yaw from servo angles does not require motors to stay at a constant
speed**. Even in this ideal case, holding the original motor magnitudes while
tilting would reduce vertical lift. If a stronger requirement is to constrain
individual motor speeds or their differences, the allocator must enforce that
requirement explicitly in effort/angle coordinates. A constant-effort constraint
is $c_i^2+s_i^2=\bar\lambda_i^2$; it is not imposed by the current pseudoinverse.

## 8. Implementation details that change the ideal behavior

These observations follow from the current source, rather than from the ideal
two-component derivation.

1. **Limits are applied after the unconstrained solve.** The ordinary
   pseudoinverse does not enforce the per-rotor feasible set during allocation:

   $$
   c_i^2+s_i^2\leq\lambda_{i,\max}^2,\qquad
   \theta_{i,\min}\leq\operatorname{atan2}(s_i,c_i)
   \leq\theta_{i,\max}.
   $$

   For $\pm90^\circ$ limits, $c_i\geq0$ is also required. Final motor/servo
   clipping changes the achieved wrench without another allocation pass.
   Selecting sequential desaturation applies box-limit logic to the virtual
   slots; that still does not enforce this coupled feasible set.

2. **The angle bias changes the model.** `atan2(s, c + 0.05)` and
   `hypot(s, c)` are not an exact inverse pair. At zero effort the commanded
   angle is zero. The code does not preserve the last angle at low thrust.

3. **One motor and one servo are assumed per rotor.** The custom class ignores
   `CA_ROTORi_TILT`, `CA_SV_TL_COUNT`, `CA_SV_TLi_TD`, and `CA_SV_TLi_CT` when
   forming its pairs. Those parameters appear in the airframe scripts, but
   do not determine pairing or enable/disable tilt control in this class.
   The `CT` suffix on a tilt parameter is a control-mode selector, distinct
   from a rotor's thrust coefficient. `CA_ROTORi_TY/TZ` are also not read by
   this implementation.

4. **The advertised rotor capacity and parameter capacity differ.** The custom
   class allows eight rotors and the matrix stores sixteen variables, but
   `module.yaml` generates only four tilt-servo parameter sets. More than four
   fully configured tilting rotors therefore needs additional parameter support.

5. **Angle endpoint validation is absent here.** Recovery divides by
   $\theta_{i,\max}-\theta_{i,\min}$ without checking for equal endpoints.
   The linear servo mapping assumes endpoint calibration matches the physical
   angle relation. It does not account for nonlinear linkages.

6. **Allocation-status reconstruction uses the wrong variable representation
   for this model.** The base `getAllocatedControl()` multiplies the current
   actuator vector by $B$ (with trims/scales). At that point the custom
   `updateSetpoint()` has replaced $(c_i,s_i)$ with motor magnitude and normalized
   servo position. The custom class does not override the unallocated-control
   reporting hook. Consequently, its reported residual is not a geometric
   reconstruction of the achieved wrench and can affect anti-windup feedback.
   A consistent reconstruction would first recover actual angle from the final
   servo command and form $c_i=\lambda_i\cos\theta_i$,
   $s_i=\lambda_i\sin\theta_i$, using a consistent motor-effort model.

7. **Generic motor-failure removal handles only one of the two columns.**
   `ControlAllocator::update_effectiveness_matrix_if_needed()` zeroes the
   failed motor's registered column $\mathbf B_{c_i}$. It does not also zero
   the paired servo/virtual column $\mathbf B_{s_i}$. Stopped-motor handling
   later disables the motor output, while the linear model can still allocate
   authority through that sine column. Removing a failed rotor's authority
   requires accounting for both virtual columns.

8. **Method 3 is not a consistent drop-in allocation path for this custom
   representation in the current code.** The matrix does select `PCT/PKM`, but
   `ControlAllocationPhysicsAccuratePseudoInverse::allocate()` treats every
   virtual slot as an independent nonnegative motor-speed-squared variable.
   It converts each slot to a normalized speed command before calling the
   custom `updateSetpoint()`:

   $$
   u_j=\operatorname{clip}\left(
   \frac{\sqrt{\max(z_j,0)}-n_{j,\min}}
        {n_{j,\max}-n_{j,\min}},\ u_{j,\min},u_{j,\max}\right).
   $$

   In the tilt model, $s_i$ must be allowed to be negative; clamping and
   separately taking square roots destroys that information and the pairing.
   Normalized-to-physical request scaling in that allocator also assumes
   independent motor bounds, rather than per-rotor coupled bounds. There is
   no special treatment for the sine/servo slots. A consistent physical path
   would retain the signed virtual variables until recovering
   $\lambda_i=\sqrt{c_i^2+s_i^2}$, then compute speed
   $n_i=\sqrt{\lambda_i}$ and normalize the single motor command. The angle
   should be recovered from the original signed pair. This is a description
   of the required variable consistency, not an implemented change.

## 9. Code navigation

Line numbers refer to the local revision above and may move after edits.

| Source | Relevant entry points / responsibilities |
| --- | --- |
| [`ActuatorEffectivenessTiltRotors.hpp`](../src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTiltRotors.hpp) | `RotorGeometry` at line 65; automatic method and normalization at 85; state and parameter handles |
| [`ActuatorEffectivenessTiltRotors.cpp`](../src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTiltRotors.cpp) | Constructor at 53; coefficient selection/parameter loading at 104/114; actuator registration at 168; two-column model at 188; update gate at 282; command recovery at 292 |
| [`ControlAllocator.cpp`](../src/modules/control_allocator/ControlAllocator.cpp) | Callback registration at 106; method selection at 175; source selection at 246; runtime loop at 343; allocation/postprocessing at 476; matrix updates at 519; status at 681; publication at 760 |
| [`ActuatorEffectiveness.hpp`](../src/lib/control_allocation/actuator_effectiveness/ActuatorEffectiveness.hpp) | Axis ordering, allocation-method enum, matrix dimensions, configuration and virtual hooks |
| [`ControlAllocation.cpp`](../src/lib/control_allocation/control_allocation/ControlAllocation.cpp) | Matrix/trim storage at 55; clipping at 108; slew limiting at 141 |
| [`ControlAllocation.hpp`](../src/lib/control_allocation/control_allocation/ControlAllocation.hpp) | `getAllocatedControl()` at 148; forward reconstruction used for status |
| [`ControlAllocationPseudoInverse.cpp`](../src/lib/control_allocation/control_allocation/ControlAllocationPseudoInverse.cpp) | Cached pseudoinverse at 64; normalization at 85/155; linear solve at 214 |
| [`ControlAllocationSequentialDesaturation.cpp`](../src/lib/control_allocation/control_allocation/ControlAllocationSequentialDesaturation.cpp) | Air-mode-dependent mixing and desaturation at 45 onward |
| [`ControlAllocationPhysicsAccuratePseudoInverse.cpp`](../src/lib/control_allocation/control_allocation/ControlAllocationPhysicsAccuratePseudoInverse.cpp) | RPM conversion, physical request scaling, raw inverse, and per-slot speed normalization |
| [`ActuatorEffectivenessTiltrotorVTOL.hpp`](../src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTiltrotorVTOL.hpp) | Two matrices at 64; automatic methods at 66; rotor, surface, and tilt helpers |
| [`ActuatorEffectivenessTiltrotorVTOL.cpp`](../src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTiltrotorVTOL.cpp) | Matrix composition at 65; collective tilt/thrust at 154; flight-phase logic at 243; custom yaw residual at 264 |
| [`ActuatorEffectivenessRotors.cpp`](../src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessRotors.cpp) | Ordinary rotor columns at 234; scalar-thrust special case at 304; collective orientation at 319/345 |
| [`ActuatorEffectivenessTilts.cpp`](../src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTilts.cpp) | Stock servo parameters at 42; servo columns at 87; torque signs at 96 |
| [`module.yaml`](../src/modules/control_allocator/module.yaml) | Airframe/method enums; geometry parameters; four tilt parameter sets; actuator UI metadata |
| [`vtol_att_control/tiltrotor.cpp`](../src/modules/vtol_att_control/tiltrotor.cpp) | Publication of collective tilt/thrust in `tiltrotor_extra_controls` at 414 |
| [`FunctionMotors.hpp`](../src/lib/mixer_module/functions/FunctionMotors.hpp) | Downstream thrust-model conversion in `updateValues()` at 81 |

## 10. Verification and upstream references

For both included Gazebo configurations, a standalone numerical check rebuilt
the raw matrix from the scripted positions, axes, and legacy coefficients.
For 100 randomly selected rotor efforts and tilt angles per geometry,
$B\mathbf z$ matched the direct Rodrigues force/torque calculation to a maximum
absolute difference of $3.56\times10^{-15}$. Numerical ranks were 5 for H and
6 for X. This verifies the derivation and scripted geometry, rather than the
biased command conversion or aircraft performance. No flight/SITL validation
was performed as part of this documentation task.

PX4 documents the separation between controllers, control allocation, and
output mapping in its
[control allocation guide](https://docs.px4.io/main/en/concept/control_allocation).
The stock architecture described above is also present in the upstream
[TiltrotorVTOL implementation](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTiltrotorVTOL.cpp)
and its
[header](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessTiltrotorVTOL.hpp).
Those `main` links can change; the equations and implementation observations
in this document refer primarily to the recorded local revision.
