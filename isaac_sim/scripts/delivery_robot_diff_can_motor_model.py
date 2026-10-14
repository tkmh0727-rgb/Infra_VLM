"""
cmd_vel -> wheel velocity mapping for the Delivery Robot in Isaac Sim.

History:
1. First version literally copied the real robot's cmd_vel_to_diff_can_node.py
   raw formula (left=clamp(lin-ang,-1,1), right=clamp(lin+ang,-1,1), then decode
   normalized value * (CALIBRATION_MAX_LINEAR_MPS/WHEEL_RADIUS) to get wheel omega).
2. Reverted to that raw formula on user feedback that it "felt" more responsive
   for teleop diagonal driving (keeps the real robot's inner-wheel-reversal
   skid-steer quirk on sharp turns).
3. THIS version: switched back to proper physical-unit differential-drive
   kinematics, because live SLAM testing showed the raw formula is NOT metrically
   accurate in either channel once reinterpreted as real wheel speeds:
     - angular.z=X actually produced ~2.567x rotation (measured: cmd -1.0 rad/s ->
       actual -2.57 rad/s), because the raw formula's normalized left/right output
       has no wheelDistance term, so decoding it via a single linear-derived scale
       overcounts rotation.
     - linear.x=X actually produced only 0.8x the commanded speed for pure-forward
       motion, because "decoded" only reaches MAX_LINEAR (0.8) at full forward
       command, not the 1.0 the decode scale assumes -- a unit mismatch.
   Neither bug is fixable while keeping the raw lin+/-ang mixing, because once
   linear and angular are summed into one normalized number there is no way to
   recover them with two different, physically-correct scale factors. Standard
   kinematics (below) has no such ambiguity and is exact for both channels.
   Trade-off: loses the raw formula's inner-wheel-reversal feel on sharp combined
   turns. Chosen because SLAM map accuracy is the current priority (this script
   is used for autonomous/planned driving, not manual teleop feel).

CALIBRATION_MAX_LINEAR_MPS / MAX_LINEAR / MAX_ANGULAR are the real robot's
confirmed operating limits (user-verified).

4. ANGULAR_SLIP_COMPENSATION added 2026-08-31: in-place/turning rotation in this
   sim loses most of its commanded angular velocity to skid-steer scrub friction
   (all 4 wheels must slide sideways against the ground to pivot the chassis,
   unlike straight-line driving where wheels roll freely with no scrub). Measured
   via /odom_gt with angular.z=MAX_ANGULAR commanded: wheels reached the correct
   clamped target omega, but actual chassis yaw rate was only ~0.08-0.11 rad/s
   against a 0.2 rad/s target (confirmed independent of maxForce/damping/friction/
   solver-iteration tuning -- this is real scrub slip, not a controller bug).
   This gain scales only the angular->wheel-speed contribution so the commanded
   angular.z (what Nav2 thinks it's asking for) maps to the actual achieved
   chassis yaw rate. Does not affect linear.x, which was already accurate.
"""

import omni.graph.core as og

MAX_LINEAR = 0.8
MAX_ANGULAR = 0.2
ANGULAR_SLIP_COMPENSATION = 2.56

WHEEL_RADIUS = 0.214967
WHEEL_DISTANCE = 0.6232

TWIST_NODE = "/World/Delivery_Robot/Graphs/CmdVel/ros2_subscribe_twist"
ARTICULATION_NODE = "/World/Delivery_Robot/Graphs/CmdVel/articulation_controller"


def clamp(val, lo, hi):
    return max(min(val, hi), lo)


def setup(db):
    pass


def compute(db):
    linear_vec = og.Controller.get(og.Controller.attribute(f"{TWIST_NODE}.outputs:linearVelocity"))
    angular_vec = og.Controller.get(og.Controller.attribute(f"{TWIST_NODE}.outputs:angularVelocity"))
    linear = clamp(float(linear_vec[0]), -MAX_LINEAR, MAX_LINEAR)
    angular = clamp(float(angular_vec[2]), -MAX_ANGULAR, MAX_ANGULAR)
    angular_compensated = angular * ANGULAR_SLIP_COMPENSATION

    left_mps = linear - angular_compensated * WHEEL_DISTANCE / 2.0
    right_mps = linear + angular_compensated * WHEEL_DISTANCE / 2.0

    left_omega = left_mps / WHEEL_RADIUS
    right_omega = right_mps / WHEEL_RADIUS

    vel_attr = og.Controller.attribute(f"{ARTICULATION_NODE}.inputs:velocityCommand")
    og.Controller.set(vel_attr, [left_omega, right_omega, left_omega, right_omega])

    return True
