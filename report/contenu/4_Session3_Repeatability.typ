= Session 3: Repeatability Evaluation (ISO 9283)

== Experimental Setup & Metrology Chain
The objective of Session 3 is to evaluate the positioning repeatability and path-following behavior of the Mecademic Meca500 robot (advertised repeatability of $5 "µm"$) using an optical planar measurement system. The robot carries the $90 degree$ laser pointer calibrated in Session 2 (`SetTrf(0, 0, 6.85, -90, 0, -90)`), whose nominal working distance is $d = 264 "mm"$ along the tool axis $+Z_T$.

The laser spot is projected directly onto the bare CMOS sensor of an SVS-Vistek `exo183MU3` camera:
- *Sensor*: Sony IMX183CLK monochrome CMOS, resolution $5496 times 3672 "px"$.
- *Pixel pitch & active area*: $2.4 times 2.4 "µm"$ per pixel, yielding a sensor area of $13.19 times 8.81 "mm"$.
- *Acquisition architecture*: A gRPC vision server (`192.168.0.25`, live stream at `http://192.168.0.25:8080`) detects the laser spot centroid in both pixel coordinates $(u, v)$ and metric sensor coordinates $(x, y)$ in millimeters, accessed from Python via the `roboticslab` wheel and `src/MPECamClient.py` (robot IP `192.168.0.101`).

Two camera mounting locations on the optical breadboard allow testing the robot in two contrasting kinematic regimes: a compact *folded* posture ${F}$ and a cantilevered *stretched* posture ${S}$.

== Methodology & ISO 9283 Statistical Formulation
*Absolute accuracy* measures how closely the robot reaches a commanded Cartesian pose, whereas *repeatability* (precision) measures the robot's ability to return to the same physical location over repeated commands. Typical serial industrial robots exhibit repeatability roughly an order of magnitude better than their absolute accuracy.

Following ISO 9283 simplified to the 2D camera sensor plane, let $(x_i, y_i)$ ($i = 1, dots, N$) denote the measured laser centroid coordinates relative to the initial reference pose. The sample barycenter $(bar(x), bar(y))$ is:
$
  bar(x) = 1/N sum_(i=1)^N x_i, quad bar(y) = 1/N sum_(i=1)^N y_i
$
With radial deviations $l_i = sqrt((x_i - bar(x))^2 + (y_i - bar(y))^2)$, mean distance $bar(l) = 1/N sum_(i=1)^N l_i$, and sample standard deviation $S_l = sqrt(1/(N-1) sum_(i=1)^N (l_i - bar(l))^2)$, the ISO 9283 positioning repeatability metric is:
$
  R_p = bar(l) + 3 S_l
$
To capture directional anisotropy in the camera plane, we also construct the $95%$ confidence error ellipse from the sample covariance matrix $bold(Sigma)$:
$
  bold(Sigma) = 1/(N-1) sum_(i=1)^N mat(
    (x_i - bar(x))^2, (x_i - bar(x))(y_i - bar(y));
    (x_i - bar(x))(y_i - bar(y)), (y_i - bar(y))^2
  )
$
For a 2-DOF chi-squared distribution at $95%$ confidence ($chi^2_(2, 0.95) = 5.991$, $sqrt(chi^2_(2, 0.95)) approx 2.4477$), the semi-major axis $a$, semi-minor axis $b$, and orientation angle $phi$ are determined by the eigenvalues $lambda_1 >= lambda_2$ and principal eigenvector $bold(v)_1$ of $bold(Sigma)$ (`src/PlotEllipse.py`):
$
  a = 2.4477 sqrt(lambda_1), quad b = 2.4477 sqrt(lambda_2), quad phi = op("atan2")(v_(1,y), v_(1,x))
$

== Task 1: Calibration & Target Pose Derivation
The known camera sensor poses relative to the robot base frame ${B}$ (position in $"mm"$, mobile $X Y Z$ Euler angles in degrees) are:
$
  ""^B X_F &= [189.43, 180.00, 49.62, -112.20, 9.67, 93.91] \
  ""^B X_S &= [158.10, -2.54, 52.89, 100.93, 12.94, -92.48]
$
Evaluating the corresponding rotation matrices $R_x(alpha) R_y(beta) R_z(gamma)$ confirms the frame convention illustrated in the lab setup: for both ${F}$ and ${S}$, $+X$ points downward toward the baseplate, $+Y$ lies horizontally in the sensor plane, and $+Z$ points *into* the camera sensor (away from the laser). Consequently, aligning the tool frame ${T}$ so that the laser beam ($+Z_T$) strikes the sensor origin perpendicularly at the $264 "mm"$ working distance with parallel $X Y$ planes requires a pure translation of $-264 "mm"$ along the camera $Z$-axis with no relative rotation:
$
  ""^B_(T_F) T = ""^B_F T dot op("Trans")(0, 0, -264), quad ""^B_(T_S) T = ""^B_S T dot op("Trans")(0, 0, -264)
$
Similarly, the *away* poses ${A^-}$ (unidirectional test, $-20 "mm"$ along $X_T$) and ${A^+}$ (second bidirectional via point, $+20 "mm"$ along $X_T$) are obtained by post-multiplication in the tool frame:
$
  ""^B_(A^-) T = ""^B_T T dot op("Trans")(-20, 0, 0), quad ""^B_(A^+) T = ""^B_T T dot op("Trans")(+20, 0, 0)
$

#figure(
  table(
    columns: (auto, auto, auto, auto, auto, auto, auto),
    inset: 6pt,
    align: (left, right, right, right, right, right, right),
    table.header([*Pose*], [$X$ [mm]], [$Y$ [mm]], [$Z$ [mm]], [$alpha$ [°]], [$beta$ [°]], [$gamma$ [°]]),
    [Camera ${F}$], [189.430], [180.000], [49.620], [-112.200], [9.670], [93.910],
    [*Tool ${T_F}$ (center)*], [*145.085*], [*-60.957*], [*147.953*], [*-112.200*], [*9.670*], [*93.910*],
    [Away ${A_F^-}$ ($-20 "mm" X_T$)], [146.429], [-53.630], [166.514], [-112.200], [9.670], [93.910],
    [Away ${A_F^+}$ ($+20 "mm" X_T$)], [143.741], [-68.284], [129.392], [-112.200], [9.670], [93.910],
    table.hline(),
    [Camera ${S}$], [158.100], [-2.540], [52.890], [100.930], [12.940], [-92.480],
    [*Tool ${T_S}$ (center)*], [*98.982*], [*250.088*], [*101.676*], [*100.930*], [*12.940*], [*-92.480*],
    [Away ${A_S^-}$ ($-20 "mm" X_T$)], [99.826], [246.490], [121.331], [100.930], [12.940], [-92.480],
    [Away ${A_S^+}$ ($+20 "mm" X_T$)], [98.139], [253.687], [82.020], [100.930], [12.940], [-92.480],
  ),
  caption: [Computed tool and away poses for the folded (${F}$) and stretched (${S}$) configurations (`notebooks/Session3_Repeatability.ipynb`).],
) <tab:s3-poses>

All poses in @tab:s3-poses were verified numerically against the Session 2 kinematic model (`src/ForwardKinematics.py`, TRF `[0, 0, 6.85, -90, 0, -90]`) to confirm reachability within joint limits and collision-free height clearance above the baseplate ($Z >= 82.0 "mm"$). The radial distance from Joint 2 $(0, 0, 135) "mm"$ is $157.9 "mm"$ for ${T_F}$ (folded-in) versus $271.0 "mm"$ for ${T_S}$ (stretched-out).

_Lab data to insert after Task 1 execution:_
- Camera images captured at ${T_F}$ and ${T_S}$ with the laser activated.
- Four image-corner tool poses found by TRF jogging (velocity $0.05%$, increment $0.001 "mm"$).

== Task 2: Unidirectional Repeatability
Using `src/Repeatability.py`, the robot is initialized with the Session 2 TRF, moved to the target pose (${T_F}$ or ${T_S}$), and allowed to settle for $1.2 "s"$ ($>= 1 "s"$ to account for mechanical damping and camera frame latency) before recording the reference laser centroid. The robot then executes $N >= 50$ linear in-plane cycles (`MoveLin` with `SetBlending(0)`) between the away pose ${A^-}$ ($-20 "mm"$ along $X_T$) and the target pose, logging `(u, v, x, y, timestamp, SN)` to `data/session3/` after each settling period. At least 5 cycles are recorded on video for submission.

_Lab results & analysis to insert after Task 2 execution:_
- Central laser coordinates $(x_0, y_0)$ on the camera sensor for ${F}$ and ${S}$.
- Error ellipse plots (`report/figures/s3_unidirectional_*.png`) and summary metrics ($R_p$, semi-axes $a, b$, orientation $phi$).
- Assessment against the manufacturer's $5 "µm"$ repeatability specification and comparison between folded (${F}$) and stretched (${S}$) structural stiffness.

== Task 3: Bidirectional Repeatability
To evaluate direction-dependent errors (gearbox backlash, joint compliance, and hysteresis), a second away pose ${A^+}$ ($+20 "mm"$ along $X_T$) is added to the test sequence. Over $N >= 25$ full cycles ($50$ target measurements total), each cycle alternates between approaching the target from ${A^-}$ and approaching from ${A^+}$, recording the approach direction alongside each centroid measurement.

_Lab results & analysis to insert after Task 3 execution:_
- Error ellipse plots (`report/figures/s3_bidirectional_*.png`) distinguishing $-X$ and $+X$ approaches.
- Quantitative comparison of unidirectional vs. bidirectional dispersion (cluster separation along the approach axis) for both ${F}$ and ${S}$.

== Task 4: Path Following, Velocity & Corner Blending
With Python disconnected from the robot controller and MecaPortal driving the arm, a closed rectangular `MoveLin` trajectory is executed through the four image-corner poses calibrated in Task 1. Simultaneously, the Python camera client records the continuous laser trajectory via `startTrajRecord()` / `endTrajRecord()` (maximum duration $30 "s"$) while sweeping corner blending (`SetBlending(0)` vs. `SetBlending(100)`) and Cartesian linear velocity (e.g., $2 "mm/s"$ vs. higher velocities).

_Lab results & analysis to insert after Task 4 execution:_
- Overlaid trajectory plot (`report/figures/s3_trajectories.png`) with a clear legend specifying velocity and blending settings.
- Discussion of corner rounding under high blending, dynamic path lag/overshoot at higher Cartesian speeds, and multi-pass repeatability.
