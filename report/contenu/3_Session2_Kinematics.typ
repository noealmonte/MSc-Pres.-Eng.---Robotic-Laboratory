#import "../template_victor_francey.typ": question

= Session 2 IA: Forward Kinematics & Tool Center Point (TCP)

The objective of Session 2 (Sections 2.1--2.2) is to understand the Meca500's internal forward kinematics and Cartesian pose convention via the MecaPortal web interface, derive a symbolic forward kinematics model in Python using `SymPy`, and verify that our model matches the robot controller across seven reference joint configurations.

== Internal Forward Kinematics (Section 2.1)

#question[
  What are the six elements of the joint-space array $Theta$ and the six elements of the Cartesian-space array $""^B X$?
]

- *Joint-space vector* $Theta$: contains the six revolute joint motor angles in degrees,
  $ Theta = [theta_1, theta_2, theta_3, theta_4, theta_5, theta_6]^T. $
- *Cartesian-space pose vector* $""^B X$: describes the position and orientation of the end-effector reference frame (`FRF` by default, or `TRF` once a tool offset is applied) with respect to the Base Reference Frame (`BRF`, coincident with `WRF` by default) #cite(<ref:Meca500-prog-manual>):
  $ ""^B X = [x, y, z, alpha, beta, gamma]^T, $
  where $(x, y, z)$ are the Cartesian coordinates in millimeters and $(alpha, beta, gamma)$ are the orientation angles in degrees expressed in Mecademic's mobile $X Y Z$ Euler-angle convention.

The seven joint configurations prescribed in the laboratory handout were commanded through the MecaPortal web interface; the resulting controller poses $""^B X_("web")$ are reported alongside the symbolic model predictions in @tab:fk-comparison.

== Symbolic Forward Kinematics with SymPy (Section 2.2)

=== Coordinate Frame Assignment & Kinematic Chain

According to the Mecademic specifications @ref:Meca500-prog-manual @ref:Meca500-user-manual, the Meca500 r4 link lengths are $l_0 = 135 "mm"$, $l_2 = 135 "mm"$, $l_3 = 38 "mm"$, $l_4 = 120 "mm"$, and $l_6 = 70 "mm"$. Following the *Simple Frame Placement* approach @ref:robotics-slides-fk, all intermediate frames ${0}, dots, {6}$ and ${T_("fig")}$ are initially assigned parallel to the base frame ${B}$ at the zero posture $Theta = [0, 0, 0, 0, 0, 0]^T$ ($+X$ forward, $+Y$ left, $+Z$ upward).

In contrast, Mecademic defines the official Flange Reference Frame (`FRF`, origin at the center of the flange face) with $+Z_("FRF")$ pointing outward along joint 6 ($+X_("BRF")$), $+Y_("FRF") parallel +Y_("BRF")$, and $+X_("FRF")$ pointing downward ($-Z_("BRF")$) @ref:Meca500-prog-manual. To align the end of the simple kinematic chain with the manufacturer `FRF`, a constant final rotation $""^(T_("fig")) T_("FRF") = R_y(pi / 2)$ is post-multiplied:

$
  ""^B T_("FRF")(Theta) = ""^B T_0 dot ""^0 T_1 dot ""^1 T_2 dot ""^2 T_3 dot ""^3 T_4 dot ""^4 T_5 dot ""^5 T_6 dot ""^6 T_(T_("fig")) dot ""^(T_("fig")) T_("FRF").
$

#figure(
  kind: image,
  block(
    width: 100%,
    inset: 14pt,
    fill: luma(248),
    stroke: (paint: luma(150), thickness: 0.8pt, dash: "dashed"),
    radius: 4pt,
  )[
    #align(center)[
      #text(size: 9pt, style: "italic", fill: luma(80))[
        *Placeholder* — Insert frame assignment diagram here: `report/figures/meca500_frames_session2.png` \
        Recommended content: Meca500 side view at $Theta = 0$ showing link lengths ($l_0, l_2, l_3, l_4, l_6$), joint axes ($theta_1$--$theta_6$), `BRF`, intermediate frames ${0}$--${6}$, and `FRF` ($+Z_("FRF")$ outward, $+X_("FRF")$ downward).
      ]
    ]
  ],
  caption: [Coordinate frame assignment on the Mecademic Meca500 at $Theta = [0, 0, 0, 0, 0, 0]^T$ (`BRF`, intermediate frames, and official `FRF`).]
) <fig:meca500-frames>

@tab:session2-frames summarizes all coordinate frames and elementary homogeneous transformations used in the Session 2 model (implemented in `build_symbolic_fk_simple()` in `src/ForwardKinematics.py`).

#figure(
  kind: table,
  caption: [Summary of coordinate frames and elementary transformations for the Meca500 forward kinematics (Simple Frame Placement aligned to Mecademic `FRF`).],
  {
    set text(size: 8.5pt)
    table(
      columns: (0.8fr, 1.5fr, 1.8fr, 1.7fr),
      align: (center, left, left, center),
      stroke: 0.5pt + luma(170),
      inset: 5pt,
      table.header([*Frame*], [*Origin Location*], [*Orientation at $Theta = 0$*], [*Transform $""^(i-1) T_i$*]),
      [${B}$ (`BRF`)], [Bottom center of base], [$+X$ forward, $+Y$ left, $+Z$ up], [Reference],
      [${0}$], [Joint 1--2 intersection], [Parallel to ${B}$], [$D_z(l_0)$],
      [${1}$], [Joint 1--2 intersection], [Parallel to ${B}$], [$R_z(theta_1)$],
      [${2}$], [Joint 1--2 intersection], [Parallel to ${B}$], [$R_y(theta_2)$],
      [${3}$], [Joint 3 axis (elbow)], [Parallel to ${B}$], [$D_z(l_2) R_y(theta_3)$],
      [${4}$], [Wrist center (joints 4--5--6)], [Parallel to ${B}$], [$D_z(l_3) D_x(l_4) R_x(theta_4)$],
      [${5}$], [Wrist center], [Parallel to ${B}$], [$R_y(theta_5)$],
      [${6}$], [Wrist center], [Parallel to ${B}$], [$R_x(theta_6)$],
      [${T_("fig")}$], [Flange face center (`FCP`)], [Parallel to ${B}$], [$D_x(l_6)$],
      [`FRF`], [Flange face center (`FCP`)], [$+X$ down, $+Y$ left, $+Z$ outward], [$R_y(pi / 2)$],
    )
  }
) <tab:session2-frames>

To cross-check the derivation, we also implemented the Modified (Craig) Denavit--Hartenberg model from the lecture notes @ref:robotics-slides-fk (`build_symbolic_fk_dh()` in `src/ForwardKinematics.py`, appending $D_z(l_6) R_z(pi)$ to align with `FRF`). Symbolic simplification in `notebooks/Session2_ForwardKinematics.ipynb` confirms that both formulations yield the exact same $4 times 4$ matrix (`sp.simplify(T_simple - T_dh) == sp.zeros(4, 4)`).

The core symbolic chain assembly from `src/ForwardKinematics.py` is shown below:

```python
# Excerpt from src/ForwardKinematics.py (build_symbolic_fk_simple)
transforms = {
    "T_B_0": Dz(l_0),
    "T_0_1": Rz(theta_1),
    "T_1_2": Ry(theta_2),
    "T_2_3": Dz(l_2) * Ry(theta_3),
    "T_3_4": Dz(l_3) * Dx(l_4) * Rx(theta_4),
    "T_4_5": Ry(theta_5),
    "T_5_6": Rx(theta_6),
    "T_6_T": Dx(l_6),
    "T_T_FRF": Ry(sp.pi / 2),  # Align simple end-frame with Mecademic FRF
}
T_total = sp.eye(4)
for mat in transforms.values():
    T_total = T_total * mat
```

=== Orientation Representation & Euler Angle Extraction

#question(title: "Hint")[
  Which orientation representation must you use to get the same values as the Meca500 web interface?
]

To match the Meca500 web interface, the orientation must be extracted using *intrinsic (mobile) $X Y Z$ Euler angles* $(alpha, beta, gamma)$ (also denoted $X Y' Z''$ or $R_x R_y R_z$) @ref:Meca500-prog-manual. By duality, this sequence is mathematically equivalent to *extrinsic (fixed) $Z Y X$ angles* @ref:robotics-slides-fk and corresponds to the post-multiplied rotation matrix:

$
  R = R_x(alpha) R_y(beta) R_z(gamma) = mat(
    c_beta c_gamma, -c_beta s_gamma, s_beta;
    s_alpha s_beta c_gamma + c_alpha s_gamma, -s_alpha s_beta s_gamma + c_alpha c_gamma, -s_alpha c_beta;
    -c_alpha s_beta c_gamma + s_alpha s_gamma, c_alpha s_beta s_gamma + s_alpha c_gamma, c_alpha c_beta
  ),
$
where $c_phi = cos phi$ and $s_phi = sin phi$.

This choice is confirmed both by the Mecademic Programming Manual (Section 1.1.4) @ref:Meca500-prog-manual and experimentally by the configuration $Theta = [90 degree, 0, 0, 0, 0, 0]^T$: rotating the base by $+90 degree$ about $Z_("BRF")$ yields $R = R_z(90 degree) R_y(90 degree)$, which matches $R_x(-90 degree) R_y(0 degree) R_z(90 degree)$ (mobile $X Y Z$), whereas fixed $X Y Z$ ($R_z(90 degree) R_y(0 degree) R_x(-90 degree)$) gives a different matrix.

Given the numerical rotation block $R = [r_(i j)]$ of $""^B T_("FRF")$, the angles are extracted in the ranges $-180 degree <= alpha, gamma <= 180 degree$ and $-90 degree <= beta <= 90 degree$ via:

$
  beta = arcsin(r_(13)), quad
  alpha = op("atan2")(-r_(23), r_(33)), quad
  gamma = op("atan2")(-r_(12), r_(11)) quad ("for" abs(cos beta) > 0).
$

When $abs(beta) = 90 degree$ ($abs(cos beta) approx 0$, *gimbal lock*), only the coupled combination $alpha plus.minus gamma$ is uniquely defined. Following the Mecademic Programming Manual @ref:Meca500-prog-manual, our extractor sets $alpha = 0 degree$ and computes $gamma = op("atan2")(r_(21), r_(22))$ (implemented in `rot_to_mecademic_euler()` in `src/ForwardKinematics.py`):

```python
# Excerpt from src/ForwardKinematics.py (rot_to_mecademic_euler)
r13 = float(np.clip(R[0, 2], -1.0, 1.0))
beta = np.arcsin(r13)
if np.abs(np.cos(beta)) > tol:
    alpha = np.arctan2(-R[1, 2], R[2, 2])
    gamma = np.arctan2(-R[0, 1], R[0, 0])
else:  # Gimbal lock (|beta| == 90 deg)
    alpha = 0.0
    gamma = np.arctan2(R[1, 0], R[1, 1])
angles_deg = np.rad2deg([alpha, beta, gamma])
```

=== Validation Against the Meca500 Controller

#question[
  Compute the seven poses with your SymPy model and compare them to the Meca500 controller values. Are they identical? Explain any discrepancies.
]

@tab:fk-comparison compares the MecaPortal readings $""^B X_("web")$ with the poses computed by `Meca500Kinematics` (`src/ForwardKinematics.py`, evaluated in `notebooks/Session2_ForwardKinematics.ipynb`).

#figure(
  kind: table,
  caption: [Comparison between Meca500 web interface poses and the SymPy forward kinematics model across the seven Session 2 test configurations (differing Euler-angle representations highlighted in light red).],
  {
    set text(size: 8.5pt)
    let pill(body) = box(
      fill: luma(240),
      inset: (x: 3pt, y: 0pt),
      outset: (y: 3pt),
      radius: 2pt,
      text(font: "DejaVu Sans Mono", size: 0.85em, body),
    )
    let diff(val) = box(
      fill: rgb("#ffcdd2"),
      inset: (x: 1.5pt, y: 0pt),
      outset: (y: 1.5pt),
      radius: 2pt,
      text(fill: rgb("#b71c1c"), weight: "bold", str(val)),
    )
    let pose(vals, hi: ()) = pill({
      "["
      for (i, v) in vals.enumerate() {
        if i > 0 { ", " }
        if i in hi { diff(v) } else { str(v) }
      }
      "]"
    })
    table(
      columns: (1.2fr, 1.8fr, 1.8fr),
      align: (center, center, center),
      stroke: 0.5pt + luma(170),
      inset: 5pt,
      table.header(
        [*Joints $Theta$ \[deg\]*],
        [*MecaPortal $""^B X_("web")$ \[mm | deg\]*],
        [*SymPy $""^B X_("SymPy")$ \[mm | deg\]*],
      ),
      [`[0, 0, 0, 0, 0, 0]`], pose((190, 0, 308, 0, 90, 0)), pose((190, 0, 308, 0, 90, 0)),
      [`[90, 0, 0, 0, 0, 0]`], pose((0, 190, 308, -90, 0, 90)), pose((0, 190, 308, -90, 0, 90)),
      [`[0, 0, -90, 0, 0, 0]`], pose((-38, 0, 460, 0, 0, 0)), pose((-38, 0, 460, 0, 0, 0)),
      [`[0, 90, -90, 0, 0, 0]`], pose((325, 0, 173, 0, 90, 0)), pose((325, 0, 173, 0, 90, 0)),
      [`[0, 0, 0, 90, 0, 0]`], pose((190, 0, 308, 90, 90, 0), hi: (3, 5)), pose((190, 0, 308, 0, 90, 90), hi: (3, 5)),
      [`[0, 0, 0, 0, 90, 0]`], pose((120, 0, 238, -180, 0, 180), hi: (3,)), pose((120, 0, 238, 180, 0, 180), hi: (3,)),
      [`[0, 0, 0, 0, 0, 90]`], pose((190, 0, 308, 90, 90, 0), hi: (3, 5)), pose((190, 0, 308, 0, 90, 90), hi: (3, 5)),
    )
  }
) <tab:fk-comparison>

*Analysis of results and apparent discrepancies:*
All seven Cartesian positions match identically, and the physical 3D orientations are identical across all configurations. The apparent differences in Euler angles on three rows are purely reparesentational:

+ *Gimbal lock at $beta = +90 degree$* (`[0, 0, 0, 90, 0, 0]` and `[0, 0, 0, 0, 0, 90]`): When $beta = 90 degree$, the mobile $Z''$ axis becomes collinear with the initial $X$ axis, so
  $ R_x(alpha) R_y(90 degree) R_z(gamma) = R_x(alpha + gamma) R_y(90 degree). $
  Any pair satisfying $alpha + gamma = 90 degree$ represents the exact same physical rotation. While MecaPortal resolves this ambiguity with $gamma = 0 degree$ (`[90, 90, 0]`), our extractor follows the manual convention $alpha = 0 degree$ (`[0, 90, 90]`); both yield the identical rotation matrix. Notably, rotating $theta_4 = 90 degree$ or $theta_6 = 90 degree$ produces the same pose because $theta_5 = 0 degree$ places the robot in a *mechanical wrist singularity* where joints 4 and 6 are collinear @ref:Meca500-prog-manual.
+ *Angle branch-cut periodicity* (`[0, 0, 0, 0, 90, 0]`): MecaPortal reports $alpha = -180 degree$ whereas SymPy normalizes the branch cut to $alpha = +180 degree$; since $-180 degree equiv +180 degree space (op("mod") 360 degree)$, both describe the same orientation.

=== Key Learnings (Sections 2.1--2.2)

- *End-effector frame alignment*: Matching a real robot controller requires reproducing not only link lengths and joint axes, but also the manufacturer's terminal frame definition (`FRF`, via $R_y(pi / 2)$) and exact Euler sequence (mobile $X Y Z$).
- *Validation in $"SE"(3)$ vs. Euler angles*: Comparing $4 times 4$ homogeneous matrices removes false discrepancies caused by Euler-angle singularities (gimbal lock) and $plus.minus 180 degree$ branch cuts.
- *Modeling equivalence*: Simple frame placement and Modified (Craig) D--H parameters produce symbolically identical kinematics, with simple frame placement offering faster geometric intuition for manual frame assignment.

== Tool Offset & Laser TCP Calibration (Section 2.3)

Mounting the $90 degree$ laser pointer bracket (`mecaLaserGripper_90deg_dwg1`, `docs/LaserTool.pdf`) onto the Meca500 flange introduces a constant rigid-body transformation $""^("FRF") T_("TCP")$ between the Flange Reference Frame (`FRF`) and the laser Tool Reference Frame (`TRF` / `TCP`).

=== Derivation of $""^("FRF") T_("TCP")$ from the Mechanical Drawing

#question(title: "Hint")[
  Derive the transformation matrix $""^F T_("TCP")$ describing the pose of the TCP relative to the robot's flange.
]

From the technical drawing (`docs/LaserTool.pdf`, ISO first-angle projection) and the physical mounting on the Meca500:

- *Translation offset*: The bracket features two symmetric parallel milled flats separated by a total thickness of $13.7 "mm"$. One flat bolts flush against the flange face ($z_("FRF") = 0$), and the TCP origin lies on the laser barrel centerline at the center of the four M3 mounting holes (half-thickness along $+Z_("FRF")$):
  $
    x_t = 0 "mm", quad y_t = 0 "mm", quad z_t = frac(13.7, 2) = 6.85 "mm".
  $
- *Orientation offset*: Following the RGB $= X Y Z$ triad drawn on `docs/LaserTool.pdf`, $+X_("TCP")$ (red) points outward perpendicular to the flat face toward the M3 screw heads ($+X_("TCP") = +Z_("FRF")$), and $+Y_("TCP")$ (green) points downward along $+X_("FRF")$ at $Theta = 0$. Completing the right-handed frame yields $+Z_("TCP") = hat(X)_("TCP") times hat(Y)_("TCP") = (+hat(Z)_("FRF")) times (+hat(X)_("FRF")) = +hat(Y)_("FRF") = +hat(Y)_("BRF")$ (the laser points to the observer's right when facing the robot flange, i.e., along $+Y_("BRF")$).

Stacking the basis vectors $(+X_("TCP"), +Y_("TCP"), +Z_("TCP"))$ expressed in `FRF` gives the constant homogeneous transformation:
$
  ""^("FRF") T_("TCP") = mat(
    0, 1, 0, 0;
    0, 0, 1, 0;
    1, 0, 0, 6.85;
    0, 0, 0, 1
  ).
$

Extracting Mecademic's mobile $X Y Z$ Euler angles ($R = R_x(alpha_t) R_y(beta_t) R_z(gamma_t)$) from the rotation block gives $(alpha_t, beta_t, gamma_t) = (-90 degree, 0 degree, -90 degree)$, which corresponds directly to the controller command:
$
  op("SetTrf")(0, 0, 6.85, -90, 0, -90).
$

=== Web Interface Configuration & Wrist Reorientation (Section 2.3.1)

#question(title: "Hint")[
  At the nominal zero joint positions, the laser tool is not pointing down. What wrist joint angles are necessary to point the laser tool down towards the table?
]

At $Theta = [0, 0, 0, 0, 0, 0]^T$ (with $theta_1 = theta_2 = theta_3 = 0 degree$ kept fixed), the laser beam $+Z_("TCP")$ points horizontally along $+Y_("BRF")$ (to the observer's right when facing the flange). Because $theta_5 = 0 degree$, joints 4 and 6 are collinear along $+X_("BRF")$. By the right-hand rule around $+X_("BRF")$, a negative rotation of $-90 degree$ brings $+Y_("BRF")$ onto $-Z_("BRF")$ (straight down toward the table):

- *Simplest single-joint wrist solutions*:
  - $Theta = [0, 0, 0, 0, 0, -90 degree]^T$ (rotating only $theta_6 = -90 degree$), or
  - $Theta = [0, 0, 0, -90 degree, 0, 0]^T$ (rotating only $theta_4 = -90 degree$).
- *General wrist family (with $theta_5 = 0 degree$)*: any combination satisfying $theta_4 + theta_6 = -90 degree$ within the joint limits ($abs(theta_4) <= 170 degree$).

#question(title: "Hint")[
  What is the Cartesian pose reported by the robot web interface at the nominal joint zero positions after setting the TCP offset?
]

After applying `SetTrf(0, 0, 6.85, -90, 0, -90)` in MecaPortal (or `meca.setToolOffset([0, 0, 6.85], [-90, 0, -90])` in Python), the robot web interface reports the following Cartesian pose at $Theta = [0, 0, 0, 0, 0, 0]^T$:
$
  ""^B X_("web, TCP")(0) = [196.85, 0, 308, -90, 0, 0]^T quad ["mm" | degree].
$

=== Symbolic Forward Kinematics Including TCP (Section 2.3.2)

To keep the forward kinematics model fully parametric in `SymPy`, a final symbolic transformation matrix parameterized by $(x_t, y_t, z_t, alpha_t, beta_t, gamma_t)$ was appended to the kinematic chain in `src/ForwardKinematics.py` (`build_symbolic_trf()` and `build_symbolic_fk_with_trf()`):

$
  ""^("FRF") T_("TCP")(x_t, y_t, z_t, alpha_t, beta_t, gamma_t) = D_x(x_t) D_y(y_t) D_z(z_t) R_x(alpha_t) R_y(beta_t) R_z(gamma_t),
$
$
  ""^B T_("TCP") = ""^B T_("FRF")(Theta) dot ""^("FRF") T_("TCP")(x_t, y_t, z_t, alpha_t, beta_t, gamma_t).
$

```python
# Excerpt from src/ForwardKinematics.py (build_symbolic_trf & build_symbolic_fk_with_trf)
def build_symbolic_trf() -> sp.Matrix:
    return Dx(x_t) * Dy(y_t) * Dz(z_t) * Rx(alpha_t) * Ry(beta_t) * Rz(gamma_t)

def build_symbolic_fk_with_trf(method: str = "simple"):
    _, T_b_frf = build_symbolic_fk_simple(align_to_frf=True)
    T_frf_tcp = build_symbolic_trf()
    return T_b_frf, T_frf_tcp, T_b_frf * T_frf_tcp
```

#question(title: "Hints")[
  What is the Cartesian pose $""^B X$ reported by your forward kinematics at $Theta = [0, 0, 0, 0, 0, 0]^T$ after setting the TCP offset? Are these values identical to the Meca500 web interface? If not, explain why.
]

Substituting the laser tool offset $(0, 0, 6.85 "mm", -90 degree, 0 degree, -90 degree)$ into `Meca500Kinematics.forward_pose_with_trf()` (`src/ForwardKinematics.py`, evaluated in `notebooks/Session2_ForwardKinematics.ipynb`) yields:

$
  ""^B R_("TCP")(0) = R_y(90 degree) dot ""^("FRF") R_("TCP") = mat(1, 0, 0; 0, 0, 1; 0, -1, 0) = R_x(-90 degree),
$
$
  ""^B p_("TCP")(0) = vec(190, 0, 308) + R_y(90 degree) vec(0, 0, 6.85) = vec(196.85, 0, 308) "mm".
$

@tab:tcp-comparison compares the symbolic model against the MecaPortal web interface at $Theta = [0, 0, 0, 0, 0, 0]^T$, and also lists the downward-pointing wrist configuration $Theta = [0, 0, 0, 0, 0, -90 degree]^T$.

#figure(
  kind: table,
  caption: [Laser TCP Cartesian pose $""^B X_("TCP")$ with `SetTrf(0, 0, 6.85, -90, 0, -90)`: comparison between the symbolic `SymPy` model and MecaPortal.],
  {
    set text(size: 8.5pt)
    table(
      columns: (1.25fr, 1.35fr, 1.6fr, 1.6fr),
      align: (center, center, center, center),
      stroke: 0.5pt + luma(170),
      inset: 5pt,
      table.header(
        [*Joints $Theta$ \[deg\]*],
        [*Laser Dir. $+Z_("TCP")$ in `BRF`*],
        [*SymPy $""^B X_("TCP")$ \[mm | deg\]*],
        [*MecaPortal $""^B X_("web")$ \[mm | deg\]*],
      ),
      [`[0, 0, 0, 0, 0, 0]`], [`[0, 1, 0]` ($+Y_("BRF")$)], [`[196.85, 0, 308, -90, 0, 0]`], [`[196.85, 0, 308, -90, 0, 0]`],
      [`[0, 0, 0, 0, 0, -90]`], [`[0, 0, -1]` (down)], [`[196.85, 0, 308, 180, 0, 0]`], [---],
    )
  }
) <tab:tcp-comparison>

*Comparison with MecaPortal:*
At $Theta = [0, 0, 0, 0, 0, 0]^T$, all six pose components match identically (`[196.85, 0, 308, -90, 0, 0]`, zero error in both position and orientation). Because the pitch angle is $beta = 0 degree$---well away from the $beta = plus.minus 90 degree$ gimbal-lock singularity encountered in Section 2.2---the mobile $X Y Z$ Euler angles are uniquely defined and agree directly without any representational ambiguity. This confirms both our geometric reading of `docs/LaserTool.pdf` ($z_t = 6.85 "mm"$) and the symbolic transformation $""^("FRF") T_("TCP")$ implemented in `src/ForwardKinematics.py`. At the downward-pointing posture $[0, 0, 0, 0, 0, -90 degree]$, the TCP origin stays at $[196.85, 0, 308] "mm"$ because $(x_t, y_t) = (0, 0)$ lies directly on the joint 6 axis, and $+180 degree equiv -180 degree space (op("mod") 360 degree)$.

=== Key Learnings (Section 2.3)

- *Mechanical drawing interpretation*: Careful inspection of `LaserTool.pdf` showed that $13.7 "mm"$ is the full thickness between the two symmetric mounting flats, placing the TCP origin at $z_t = 6.85 "mm"$ from the flange face rather than $13.7 "mm"$.
- *Symbolic modularity*: Parameterizing $""^("FRF") T_("TCP")$ symbolically in `SymPy` lets the same kinematics pipeline adapt immediately to any physical mounting orientation around the 4-bolt flange pattern or future Session 3 offsets (such as the $264 "mm"$ laser working distance).
- *Wrist singularity awareness*: At $theta_5 = 0 degree$, joints 4 and 6 are collinear, giving an infinite family of wrist solutions $theta_4 + theta_6 = -90 degree$ to point the laser vertically downward without displacing the TCP origin.


= Session 2: Forward kinematics Flo

== Point 2.1: Internal forward kinematics

#question[
  What are the six elements of the joint space array?
]

The six elements of the joint space array are:
$ Theta = [theta_1, theta_2, theta_3, theta_4, theta_5, theta_6]^T $

#question[What are the six elements of the cartesian space ?]
The six elements of the cartesian space array $thin""^B X$ are:

$ ""^B X= [x, y, z, alpha, beta, gamma]^T $

#question[Using the web interface to the Meca500, find the forward kinematics for the following joint values:]

The forward kinematics of the following joint value has been determined using the Meca500 web interface.
#figure(
table(
  columns: (1fr, 1fr),
  align: left + horizon,
  stroke: 0.5pt + luma(200),
  inset: 8pt,
  [*Joint values [°]*], [*$""^B X$ [mm | °]*],
  [$[0 quad 0 quad 0 quad 0 quad 0 quad 0]$], [$[190 quad 0 quad 308 quad 0 quad 90 quad 0]$],
  [$[90 quad 0 quad 0 quad 0 quad 0 quad 0]$], [$[0 quad 190 quad 308 quad -90 quad 0 quad 90]$],
  [$[0 quad 0 quad -90 quad 0 quad 0 quad 0]$], [$[-38 quad 0 quad 460 quad 0 quad 0 quad 0]$],
  [$[0 quad 90 quad -90 quad 0 quad 0 quad 0]$], [$[325 quad 0 quad 173 quad 0 quad 90 quad 0]$],
  [$[0 quad 0 quad 0 quad 90 quad 0 quad 0]$], [$[190 quad 0 quad 308 quad 90 quad 90 quad 0]$],
  [$[0 quad 0 quad 0 quad 0 quad 90 quad 0]$], [$[120 quad 0 quad 238 quad -180 quad 0 quad 180]$],
  [$[0 quad 0 quad 0 quad 0 quad 0 quad 90]$], [$[190 quad 0 quad 308 quad 90 quad 90 quad 0]$],
  ),
  caption: [TCP pose for certain joint values (forward kinematics).]
) <tab:forward-kinematics-webInterface>



