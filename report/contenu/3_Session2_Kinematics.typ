#import "../template_victor_francey.typ": question

= Session 2 IA: Forward Kinematics & Tool Center Point (TCP)

== Coordinate Frame Definitions
To establish the geometric relationship between the robot base frame ${B}$ and the end-effector tool frame ${T}$, coordinate frames are assigned according to the standard robotics convention.

$
  0 T_6 = A_1(theta_1) dot A_2(theta_2) dot A_3(theta_3) dot A_4(theta_4) dot A_5(theta_5) dot A_6(theta_6)
$

== Symbolic Kinematics with SymPy
Symbolic derivation was implemented in Python using the `sympy` library. Homogeneous transformation matrices $T_i^(i-1)$ are constructed symbolically as functions of the joint angles $theta_i$.

== Tool Center Point (TCP) Calibration
The laser tool mounted on the flange introduces a linear offset along the $Z_6$ axis:

$
  6 T_("TCP") = mat(
    1, 0, 0, 0;
    0, 1, 0, 0;
    0, 0, 1, d_z;
    0, 0, 0, 1
  )
$

Where $d_z = 264 "mm"$ according to the mechanical drawing (`LaserTool.pdf`).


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



