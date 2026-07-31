# Robodog: Quadruped Control using Arduino

Robotics has been a huge area of interest of mine so I decided to take on the 
task of building basic, naive quadruped control using foundational concepts.  
This project is a from-scratch C++ control stack for a Petoi Bittle (8-DOF quadruped) 
running on an Arduino Uno + PCA9685 servo driver.  Why not use the dedicated NyBoard v1.0?? Well I broke it 
but have millions are Arduino Unos laying around.  My goal is an end-to-end robotics
project: low-level controls first, then locomotion, with an eventual
move to a Raspberry Pi / Jetson compute layer for perception and autonomous
navigation. This document covers how I approached implementing the controls layer

## Hardware

Uno (ATmega328P) as the controller, ideal for real-time servo control
PCA9685 16-channel PWM/servo driver over I2C to generates all servo signals 
8x Petoi P1S servos. Operating range 6.0-8.4 V; driven at 7.4 V. Idle ~200 mA, stall ~1.5 A each.
Bench supply for servo power (V+ terminal on the PCA9685), separate from the Uno's USB power
BerryIMU v3 (LSM6DSL accel/gyro + LIS3MDL mag + BMP388), used for closing the balance loop

Leg geometry: two equal segments, L1 = L2 = 46 mm (pivot point to pivot point)

## Software architecture

PlatformIO project. Logic lives in lib/ modules; each src/*.cpp is a build
target selected via build_src_filter in platformio.ini. 

ServoDriver is the only code that knows about the PCA9685. It converts a
servo-space angle (0-270) to a microsecond pulse and writes it. Everything
above thinks in degrees.

Leg owns two channels (hip, knee), per-joint calibration (zero offset +
direction), motion (blocking and non-blocking), and joint-limit clamping.

Kinematics is just some raw IK math with no Arduino.h dependency

Config.h holds every tunable constant: channels, calibration, limits,
geometry, motion resolution

Build targets currently include the robot demo, an interactive calibration
tool, a pose cycler, and an IK test, and more!

## The project

Alright, lets dive into the project.

1. Bring-up: one servo, then one leg

Verified the toolchain (blink), then drove a single servo through the PCA9685,
then a full leg (hip + knee). The first real abstraction was getting the
ServoDriver to hide pulse-width math behind setServoAngle(channel, degrees).

A key early fix: motion that commanded a joint straight to a target snapped
violently because the move wasn't interpolated. The Leg gained position
tracking (it remembers the last angle it commanded, since the P1S gives no
feedback) and a moveTo that steps from current to target in small increments.
This established the rule that governs all motion: never command a large
instantaneous jump; always interpolate through intermediate positions at a
controlled rate. The servo has no speed control of its own, so smoothness is
entirely the software's responsibility.

2. Calibration

Two coordinate ideas had to be separated:


Zero offset is a hardware fact: the raw servo angle (0-270) that
corresponds to a joint's logical zero (the chosen neutral reference). It is
set once, physically, per joint.
Direction (+1 / -1) flips the sense of positive rotation so positive
logical angle means the same intuitive thing on every leg, regardless of how
the servo is mounted. Left and right legs are mirror images, so they have
opposite direction signs.


Each leg needs its own offset and direction because no two servos mount
identically and the legs are mirrored. An interactive serial calibration tool
was built for this: it jogs a selected joint in raw servo space (bypassing
the logical layer, since the offset is the thing being discovered), and prints
the captured neutral value to paste into Config. It selects joints by name
(FL/FR/RL/RR hip/knee) from the Config channel map, so it never commands an
empty channel and the channels need not be contiguous.

Convention chosen: legs are named by position (front/rear, left/right), the
knee bends backward (away from the walking direction), +x is forward, +y is
down. Logical zero is a precise, repeatable physical reference so all four legs
can be made genuinely consistent; an imprecise zero becomes a constant bias on
every command and makes the dog stand crooked.

3. Predefined poses and coordinated motion

Poses (stand, sit, etc.) are logical-angle targets layered on top of
calibration; they are kept as plain data, not their own module, because a table
of angles has no behavior worth encapsulating. (A pose module earns its place
only when there's pose logic like sequencing or blending.)

Moving four legs required solving simultaneity, which the original blocking
moveTo could not do: it ran one leg to completion before the next started.
The fix was to split motion into set-target and step-toward:


setTarget(hip, knee, steps) stores the goal and a per-joint increment
(each joint divides its own travel by the same step count), returns
immediately, moves nothing.
update() advances one increment and reports arrival.
A coordinator sets every leg's target, then nudges all legs one step per
round with a single delay per round.


Because every leg shares the same step count and is nudged before each delay,
all joints on all legs advance in lockstep and arrive together. This gives
simultaneity at two levels (within a leg, and across legs) and is the exact
primitive the gait engine will reuse.

4. Inverse kinematics

The conceptual jump from "move joints" to "place the foot." IK takes a desired
foot position (x, y) and returns the joint angles that put it there, which is
the natural way to describe walking (feet trace paths in space).

The leg forms a triangle: hip, knee, foot, with sides L1, L2, and D (hip to
foot). The derivation:

D     = sqrt(x^2 + y^2)                                   (hip-to-foot distance)
knee_interior = acos( (L1^2 + L2^2 - D^2) / (2*L1*L2) )   (law of cosines)
knee  = 180 - knee_interior                               (bend from straight)
base  = atan2(x, y)                                       (aim leg at foot)
offset= acos( (L1^2 + D^2 - L2^2) / (2*L1*D) )            (law of cosines)
hip   = base +/- offset                                   (sign by knee convention)

Both joint angles come from the same law of cosines on the same triangle,
solving for different corners. Two sign decisions (the hip offset sign and the
knee bend sign) are confirmed on the bench rather than derived, because they
depend on mounting and convention; they are isolated as named constants in the
Kinematics module so a wrong sign is a one-line flip, not a rewrite.

Practical guards make it robust: clamp the acos argument to [-1, 1] against
floating-point overshoot, and clamp D to the reachable range
[|L1-L2|, L1+L2] with a reachable flag so an out-of-range target degrades
gracefully instead of producing NaN angles.

Kinematics has no hardware dependency, so it can be unit-tested on a PC.

5. Testing IK on hardware

A dedicated IK test target drives all legs through known foot positions whose
poses are predictable (straight down, forward, back, tucked), which doubles as
the bench check for the sign conventions. IK angles are fed into the
coordinated setTarget/update motion, so the sign conventions stay isolated
in Kinematics until verified, rather than being baked into the Leg prematurely.

Two coordinate systems are in play and must be kept distinct:


Joint space: angles. (0, 0) is the calibrated neutral pose.
Foot space: millimeters. (0, 80) is the foot 0 mm forward, 80 mm below
the hip.


"Straight down" in foot space is not (0, 0); that would be the foot at the
hip (fully folded). It is (0, ~80): most of the way extended (out of 92 mm
max) so the leg hangs nearly straight with a slight knee bend. Full extension
(92 mm) is avoided because it is a singularity and leaves no knee bend to work
with.

This testing surfaced two real issues:


Joint limits were too tight. A tucked foot position (0, 50) needs ~114
degrees of knee bend, but the limit was 60, so the knee clamped and the pose
silently failed to form. Fix: split the single shared joint limit into
separate hip and knee ranges (the knee needs far more bend than the hip needs
swing) and set them to the real measured mechanical range, found by jogging
each joint to its bind point in the calibration tool.
Clamping was silent. A clamped joint means the foot is not where it was
commanded, which is dangerous in a gait (it throws off balance with no
error). The Leg now sets a clamped_ flag whenever a command hits a limit,
exposed via wasClamped(), and the IK test prints a warning naming any leg
that clamped.


Next: foot trajectory (the basis for all gaits)

Every gait, walk, trot/jog, and hop, is the same machinery: a foot trajectory
plus timing offsets between the legs. The trajectory is the next module.

Concept

A foot trajectory is a closed loop the foot traces, parameterized by phase
(a value 0 to 1 that cycles). Given a phase, it returns a foot (x, y). It has
two segments:


Stance (phase 0 to the duty fraction): foot on the ground, moving
backward (-x) at constant height. This pushes the body forward as the body
rides over the planted foot. A straight line along the ground.
Swing (the rest of the cycle): foot lifts, arcs forward through the air,
and returns to the start of stance. The return stroke. An arch (parabola or
half-sine is plenty to start).


Parameters (to live in Config)


Stride length: front-to-back foot travel during stance (step size).
Step height: how high the foot lifts during swing.
Ground height: the foot's y depth during stance (how tall the dog
stands).
Duty factor: fraction of the cycle spent in stance vs swing. Walks use a
high duty (foot down most of the time, more stable); faster gaits lower it.


How it becomes a gait

Each tick, a leg: takes the global clock phase, adds its own phase offset,
wraps to 0-1, calls footTrajectory(phase), runs IK on the result, and
commands the angles via setTarget/update. Four legs with four different
offsets is a gait:


Walk: legs out of phase (offsets ~0, 0.25, 0.5, 0.75), one foot swinging
at a time, three always planted. Statically stable, cannot fall even if
paused. Build this first.
Trot / jog: diagonal pairs move together (two phase groups offset by
0.5). Faster, only two feet down, so it is dynamically stable and needs the
IMU correction to not tip. Build after the walk.
Hop in place: zero stride length, all four legs in phase, compress then
extend together. Simplest motion-wise, hardest on the hardware (impact,
current spikes).


Design decisions for the trajectory module


Lives in its own hardware-free module (e.g. lib/Gait/), pure math like
Kinematics, so it is unit-testable on a PC.
Flat stance: foot moves along a constant-y horizontal line during stance,
correct for a level floor and much simpler than following a contour.
Parabolic or half-sine swing: smooth lift and touchdown, easy to reason
about. Fancier curves (cycloid, Bezier) can come later for softer landings.


Build order from here


Foot trajectory generator for one leg.
Single-leg trajectory test: watch one foot trace the loop in the air.
Four-leg walk with phase offsets (statically stable).
Trot/jog.
Hop.
Close the balance loop with the BerryIMU.


Each step reuses the previous one. The trajectory plus IK plus the coordinated
motion primitive already built are the whole foundation; the gaits are timing
on top.

Longer-term direction

The Uno walks the legs. Perception and autonomous navigation (the eventual
goal of navigating indoors with monocular vision) belong on a compute layer
(Raspberry Pi / Jetson) that runs perception and planning and feeds high-level
velocity or foot-placement commands down to the Uno over serial. The gait
engine is being designed to accept an external command input from the start, so
that seam is painless later. Learned locomotion (RL in simulation) is a
possible future project but is not on the critical path for flat indoor
walking; classical gait plus IMU balance is sufficient there.

References and further reading

Matched to the build order. Read the IK material now, the trajectory material
before writing the trajectory module, and the gait-planning overview when
moving from one leg to four.

Inverse kinematics (two-link planar)


Alan Zucconi, "Inverse Kinematics in 2D" -
https://www.alanzucconi.com/2018/05/02/ik-2d-1/
Best match for the approach used here: law of cosines for the triangle's
internal angles, then conversion to the joint angles you actually command,
with the segment angle handled via arctangent. Explicitly notes that the sign
of each angle is arbitrary and depends on how the joint moves, which is the
bench-confirmed sign issue in this project.
Manuel Morteo, "Inverse Kinematics of Two Link Planar Arm (Geometric
Approach)" -
https://medium.com/@manuelmort/inverse-kinematics-of-two-link-planar-arm-geometric-approach-5f3ffdfde16d
Works the same triangle and is explicit about the two solutions (elbow-up /
elbow-down, i.e. knee forward / back); the +/- choice in the second joint
angle selects between them.
Robot Academy, "Inverse Kinematics for a 2-Joint Robot Arm Using
Geometry" -
https://robotacademy.net.au/lesson/inverse-kinematics-for-a-2-joint-robot-arm-using-geometry/
Most concise statement of why two solutions exist: cosine is symmetric about
zero, so knowing cos(joint) gives a positive and a negative angle, and you
choose one.
UNLV, "2-Link Kinematics of Planar Robotic Arm" -
https://www.daslhub.org/unlv/wiki/doku.php?id=2_link_kinematics
Clean step-by-step from the cosine rule into working code; good for
cross-checking signs.
hankyukim, "Understanding Analytical Inverse Kinematics" -
https://www.hankyukim.com/analytical-inverse-kinematics/
Tidy modern summary of the same analytical method.


Frame caveat: these are written for arms reaching to points, not legs standing
on the ground. Their "elbow up/down" maps to "knee forward/back," and they
usually use y-up where this project uses y-down. The math is identical; only
the frame interpretation differs.

Foot trajectory and gait


MDPI, "Leg Trajectory Planning for Quadruped Robots with High-Speed Trot
Gait" - https://www.mdpi.com/2076-3417/9/7/1508
Most directly useful. Gives the actual trajectory formulas: stance-phase
X-direction as uniform velocity related to stride, stance time, and desired
speed; swing and stance designed separately. Also explains why touchdown
shape matters (position-only control causes a rigid impact at touchdown).
ResearchGate, "Quadruped Robots Gait Planning and Kinematic Analysis" -
https://www.researchgate.net/publication/386248230_Quadruped_Robots_Gait_Planning_and_Kinematic_Analysis
Overview using cycloidal foot trajectories for walk and trot; good for
understanding swing-path-shape choices.
Wiley/IET, "Body trajectory optimisation of walking gait for a quadruped
robot" - https://ietresearch.onlinelibrary.wiley.com/doi/full/10.1049/csy2.12094
States the phase-offset principle cleanly: different phase shifts between
legs produce different gaits, with the oscillation phase-shifted as it
transmits from leg to leg. This is the offsets (0, 0.25, 0.5, 0.75) idea for
the walk.


Skip for now: four-bar-mechanism, CPG (central pattern generator), and
impedance-control material in several of these papers is well beyond an
open-loop Uno gait. CPG in particular (oscillator-based gait generation) is
elegant but more than is needed to get walking; note that it exists, but do
not start there.