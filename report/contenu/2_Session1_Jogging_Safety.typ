= Session 1 - Meca500
== Product information
=== General informations
The robot used for this laboratory work is the Meca500 from Mecademic. According to the product brochure @ref:Meca500-brochure, it is the world's smallest, most compact, and most precise six-axis industrial robot arm. It achieves a repeatability of 5 µm, integrates its controller directly into the base, and is half the size of comparable models on the market. Energy efficiency is another notable advantage: consuming only 30 W, it requires roughly 5 times less power than the ABB IRb 1010 (the smallest ABB 6-arms robot). During testing, the Meca500 also stood out for being remarkably quiet compared to other robots previously used.

Furthermore, the Meca500 is highly versatile and straightforward to integrate and assemble. It can be mounted in any orientation and fitted with a wide range of end-of-arm tooling. Examples listed in the brochure @ref:Meca500-brochure include:
- Electric parallel grippers
- Dry adhesion grippers
- Pneumatic modules

=== Applications
Based on these specifications and the applications outlined on the Mecademic website @ref:mecademic_applications, the robot is well suited for industrial tasks such as:
- Micro-assembly of medical devices
- Automated precision finishing processes
- Handling of biological samples for testing
- Optical system alignment

As specified in @ref:Meca500-brochure, the robot has a rated payload of 0.5 kg, though under specific conditions it can handle up to 1 kg, depending on the acceleration.

@fig:application and @fig:application2 show two additional applications that can be used across several domains, including aerospace, photonics, biotechnology, and pharmaceuticals.

#grid(
  columns: (1fr, 1fr),
  gutter: 1.5em,
  align: center + horizon,
  [
    #figure(
      image("Figures/application.jpg", width: 70%),
      caption: [Use of the Meca500 to carraying pieces from a vibrating bowl. @ref:application1],
    ) <fig:application>
  ],
  [
    #figure(
      image("Figures/application2.jpg", width: 100%),
      caption: [Use of the Meca500 with a rotating carrousel. @ref:application2],
    ) <fig:application2>
  ],
)

=== Emergency-stop button
@fig:robot-views shows the emergency-stop button, located on the front face of the PS200 power module. When the emergency-stop button is pressed during a movement, the power is cut to the motors and the brakes will be automatically applied to the joints 1,2 and 3. To get the robot rady for a motion after an emergency stop, the following procedure needs to be conducted:
+ Release the ermergency-stop button
+ Press the reset button
+ Activate the robot
+ Home the robot

== Joints and degrees of freedom
The Meca500 has six revolute joints, illustrated in @fig:joints, with their measured ranges of motion summarized in @tab:range-motion-joint. This architecture provides six degrees of freedom: three translational degrees of freedom to position the Tool Center Point (TCP) in space (X, Y, and Z), and three rotational degrees of freedom (roll, pitch, and yaw) to control its orientation around all three axes. As a result, the end-effector can be oriented along the X, Y, and Z directions, as well as in any intermediate orientation, provided the pose remains within the robot's workspace and joint limits (and avoids singularities and collisions).

#grid(
  columns: (1fr, 1fr),
  gutter: 1.5em,
  align: center + horizon,
  [
    #figure(
      image("Figures/joints.png", width: 93%),
      caption: [View of the Mecademic Meca500 robotic arm with the joints.],
    ) <fig:joints>
  ],
  [
    #figure(
      table(
        columns: 3,
        align: center,
        stroke: 0.5pt,
        [*Joint*], [*Min*], [*Max*],
        [$theta_1$], [$-175 degree$], [$175 degree$],
        [$theta_2$], [$-70 degree$], [$90 degree$],
        [$theta_3$], [$-135 degree$], [$70 degree$],
        [$theta_4$], [$-170 degree$], [$170 degree$],
        [$theta_5$], [$-115 degree$], [$115 degree$],
        [$theta_6$], [$-720 degree$], [$720 degree$],
      ),
      caption: [Ranges of motion of each joint],
    ) <tab:range-motion-joint>
  ],
)

== Workspace

Relative to the world frame, the maximum distances the TCP can reach along each axis is shown in the @tab:tcp-max-reach.

#figure(
  table(
    columns: 4,
    align: center,
    stroke: 0.5pt,
    [*Axis*], [*Measured (mm)*], [*Theoretical (mm)*], [*Difference (mm)*],
    [X], [329.2652], [330.9], [-1.6],
    [Y], [329.2652], [330.9], [-1.6],
    [Z], [464.4371], [465.9], [-1.5],
  ),
  caption: [Measured versus theoretical maximum TCP reach relative to the world frame.],
) <tab:tcp-max-reach>

These measurements confirm the workspace dimensions given in the manufacturer's drawings (@fig:meca500-dimensions). The schematic defines a wrist-center reach boundary of R260 (with link lengths of 135 mm from the base to joint 2, 135 mm from joint 2 to joint 3, and offsets of 38 mm and 120 mm to the wrist center) plus a 70 mm offset from the wrist center to the flange. This yields a theoretical horizontal reach at the flange of $135 + sqrt(38^2 + 120^2) + 70 approx 330.9 "mm"$ (matching the 330 mm nominal specification) and a maximum vertical height of $135 + 135 + sqrt(38^2 + 120^2) + 70 approx 465.9 "mm"$. The slight difference of about 1.4 to 1.6 mm between the measured values and these geometric limits is negligible and consistent with approaching the arm's full-extension singularity and joint limits.

#grid(
  columns: (1.15fr, 1fr),
  gutter: 1.5em,
  align: center + horizon,
  [
    #figure(
      image("Figures/meca500_dimensions.png", width: 100%),
      caption: [Official side-view dimensions and wrist-center boundary (R260) of the Meca500, in mm @ref:Meca500-user-manual.],
    ) <fig:meca500-dimensions>
  ],
  [
    #figure(
      image("Figures/meca500_workspace.png", width: 100%),
      caption: [3D visualization of the Meca500 reach envelope, showing the narrow rear dead zone caused by $theta_1 in [-175 degree, 175 degree]$.],
    ) <fig:meca500-workspace>
  ],
)

As illustrated in @fig:meca500-workspace, the outer envelope is nearly spherical, with a narrow vertical gap behind the robot caused by the $theta_1 in [-175 degree, 175 degree]$ joint limit (a $10 degree$ dead zone) and a small unreachable zone around the base. Note, however, that these outer boundaries describe the flange position alone: the actual Cartesian workspace is a six-dimensional volume that depends on the Tool Reference Frame (TRF), wrist orientation, singularities, and mechanical joint limits.


== Robot control methods
The Meca500 robot can be controlled using two main methods:
- The robot's built-in web interface (MecaPortal)
- Python scripting via the official `mecademicpy` library

=== Built-in web interface (MecaPortal)
MecaPortal is an HTML5/WebGL web interface hosted directly on the robot's controller, accessible from a standard web browser (default IP address `192.168.0.100`) without installing any software or requiring an internet connection. It acts as the equivalent of a traditional teach pendant and is well suited for getting started quickly, testing poses, and writing simple sequences.

As illustrated in @fig:web-interface, the interface is organized into three main areas alongside the top menu bar (used for connection management, activation, homing, and recovery):
- *Left zone (jogging panel):* allows manual jogging either in Cartesian space (World or Tool Reference Frame) or joint by joint.
- *Center zone (code editor):* dedicated to writing, saving, and running robot programs with syntax highlighting and auto-completion.
- *Right zone (3D view and event log):* displays the live 3D model and current pose of the robot, along with feedback messages, state changes, and any errors.

#figure(
  image("Figures/mecaportal_interface.jpg", width: 100%),
  caption: [Overview of the MecaPortal web interface, showing the jogging panel (left), code editor (center), and 3D view and log panel (right).],
) <fig:web-interface>

Every interaction in MecaPortal translates into Mecademic's native TCP/IP text commands. @lst:mecaportal-code shows an example sequence written in the code editor to set the joint speed, move in joint space, and perform a Cartesian approach and linear move.

#figure(
  align(left)[
    ```text
    // Set joint velocity to 50% of the maximum speed
    SetJointVel(50)

    // Move in joint space (home / stow poses)
    MoveJoints(0, 0, 0, 0, 0, 0)
    MoveJoints(0, -60, 60, 0, 0, 0)

    // Move in Cartesian space
    MovePose(185, -80, 195, 0, 90, 0)
    MoveLin(185, -80, 150, 0, 90, 0)
    ```
  ],
  caption: [Example motion sequence written in the MecaPortal code editor.],
) <lst:mecaportal-code>

=== Python scripting (`Meca500` and `roboticslab`)
For automated measurements and repeatability experiments, the Meca500 is controlled from Python 3.12 in an environment managed with `uv` (`pyproject.toml`, using `matplotlib`, `ipykernel` for cell-by-cell execution, and the local `roboticslab` wheel). Rather than relying on Mecademic's official `mecademicpy` package, the laboratory uses a custom `Meca500` wrapper (`Meca500.py`) built strictly on Python's standard library (`socket`, `threading`, and `time`). It connects directly to the robot's native TCP/IP command server on port `10000`, sends null-terminated (`\0`) ASCII commands (such as `ActivateRobot`, `Home`, `SetJointVel`, `MoveJoints`, `MovePose`, `MoveLin`, `SetTRF`, and `SetCheckpoint`), and runs a background daemon thread (`_tcp_listener`) to parse responses and synchronize motions through event flags (for example, `[2000]` for activation, `[2002]` for homing, `[2004]` for deactivation, `[3012]` for end of block, and `[3030]` for checkpoints).

In parallel, the `roboticslab` package provides the gRPC client infrastructure used by `MPECamClient.py` (class `SVS`) to connect to the SVS camera server (`192.168.0.25`) and acquire laser-point coordinates or trajectories, while `PlotEllipse.py` fits and plots the 95% confidence error ellipse (`chiSquareValue = 2.4477`) from the measured covariance matrix. @lst:python-import shows the initialization cell from `Repeatability.py`, which loads `Meca500`, `SVS`, and `plotEllipse` and initializes both devices.

#figure(
  align(left)[
    ```python
    import sys
    from pathlib import Path
    import roboticslab

    framework_path = Path(next(iter(roboticslab.__path__)))
    if str(framework_path) not in sys.path:
        sys.path.insert(0, str(framework_path))
        from Meca.Meca500 import Meca500

    from Meca.MPECamClient import SVS
    from Meca.PlotEllipse import plotEllipse

    robotIP = "192.168.0.100"
    meca = Meca500(ipAddress=robotIP)
    camera = SVS(robotIP=robotIP)

    meca.activate()
    meca.home()
    ```
  ],
  caption: [Initialization block from `Repeatability.py` loading the robot wrapper, SVS camera client, and ellipse plotting helper.],
) <lst:python-import>

To illustrate how the robot is moved using this custom class, @lst:python-move shows a motion sequence adapted from `Meca500Test.py`: setting joint speed and blending, executing joint-space moves, reading back the joint angles and Cartesian pose, moving to a Cartesian pose, applying a tool offset, performing a linear motion, and cleanly deactivating and disconnecting.

#figure(
  align(left)[
    ```python
    from Meca500 import Meca500

    # Connect to the robot and initialize it
    meca = Meca500(ipAddress="192.168.0.100")
    meca.activate()
    meca.home()

    # Configure joint speed [%] and disable blending
    meca.setJointVelocity(velocity=5)
    meca.setBlending(0)

    # Joint-space motion and state readout
    meca.moveJoints(theta=[0, 0, 0, 0, 0, 0])
    meca.waitIdle()
    print(meca.getJoints())
    print(meca.getPose())

    meca.moveJoints(theta=[45, 0, 0, 0, 0, 0])
    meca.moveJoints(theta=[45, 30, 30, 0, 30, 0])
    meca.moveJoints(theta=[0, 0, 0, 0, 0, 0])
    meca.waitIdle()

    # Joint-space move to a Cartesian pose, tool offset, and linear move
    meca.moveJointsToPose(position=[120, 0, 200], orientation=[-180, 0, 180])
    meca.waitIdle()
    meca.setToolOffset(position=[0, 0, 10], orientation=[0, 0, 0])
    meca.setCartesianLinearVelocity(velocity=10)
    meca.moveCartesian(position=[120, 0, 200], orientation=[-180, 0, 180])
    meca.waitIdle()

    # Deactivate and disconnect safely
    meca.deactivate()
    meca.disconnect()
    ```
  ],
  caption: [Example motion sequence using the laboratory's `Meca500` Python wrapper (adapted from `Meca500Test.py`).],
) <lst:python-move>




= Session 1: Safety, Jogging & Python Socket Interface

== Safety Procedures & Emergency Stop
Prior to commissioning the manipulator, the physical and software emergency stop (E-stop) mechanisms were tested.

#figure(
  caption: [Summary of Safety Interlocks and Operational Boundaries],
  table(
    columns: (1.5fr, 3fr),
    align: (left, left),
    table.header([*Element*], [*Description / Operational Behavior*]),
    [E-Stop Button], [Immediate power cutoff to joint servomotors, engaging mechanical brakes.],
    [Software Limits],
    [Enforced joint angle boundaries ($theta_i^("min") <= theta_i <= theta_i^("max")$) preventing mechanical collisions.],

    [Collision Detection],
    [Torque/current thresholds triggering automatic safe stop upon unexpected physical resistance.],
  ),
)

== Joint Jogging vs. Cartesian Jogging
The robot motion was tested using both joint-space commands (`moveJoints`) and Cartesian-space commands (`moveLin`, `movePose`):
- *Joint Jogging*: Directly drives individual revolute joints $theta_1$ through $theta_6$. Non-linear tool tip trajectory, but immune to internal kinematic singularities.
- *Cartesian Jogging*: Computes continuous inverse kinematics to move the end-effector along linear paths or maintain fixed orientations relative to the world reference frame ${W}$.

== Python Socket Communication
A dedicated Python socket wrapper (`Meca500.py`) connects to the robot controller via port 10000.

```python
from Meca500 import Meca500

# Connect to robot controller
meca = Meca500(ipAddress="192.168.0.100")
meca.activate()
meca.home()

# Set joint velocity limit (safety baseline: 5%)
meca.setJointVelocity(velocity=5)
meca.setBlending(0)

# Query current state
joints = meca.getJoints()
pose = meca.getPose()
print(f"Joints: {joints}, Pose: {pose}")
```
