"""Run an isolated Gazebo caster-contact check using Create 3 geometry.

Builds a one-robot Gazebo world from the stock Create 3 description, with the
base link's mass properties replaced by the modified TurtleBot 4 CAD values
(high camera mast). Runs one of four modes:

- default: velocity check through the stock DiffDrive plugin
- --torque-pulse: open-loop equal-torque pulse to check the effort interface
- --smc or --pi: closed-loop wheel-torque speed control at 100 Hz

ROS 2 talks to Gazebo through ros_gz_bridge. Pose feedback provides speed,
pitch, pitch rate, and caster clearance. Torque commands go to the
ApplyJointForce plugin on each wheel joint. Results are written as CSVs in
--output. See the README for the full set of commands.
"""

import argparse
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from xml.etree import ElementTree as ET

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contacts
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage

from controllers import SMC_BOUNDARY_LAYER, pi_control, smc_control
from model import GAZEBO_ROLLING_RESISTANCE, LiftedCasterPlant, Plant
from straight_line import HOLD_TIME, RAMP_TIME, reference


# Create 3 geometry from the stock URDF, plus modified-robot CAD values.
# The CAD export is in pounds and inches; convert to kg and m.
CASTER_RADIUS = 0.01  # m
CASTER_CENTER = (0.125, 0.0, 0.0139)  # m in the stock model frame
AXLE_Z = 0.0402  # m in the stock model frame, before suspension travel
CAD_MASS = 12.099 * 0.45359237  # kg, whole robot
CAD_COM = tuple(inches * 0.0254 for inches in (0.921, 0.012, 11.611))  # m from the axle center
# kg m^2, whole-robot moments of inertia about axes through the axle center
CAD_AXLE_INERTIA = tuple(value * 0.45359237 * 0.0254**2
                         for value in (5870.794, 5865.398, 218.979))
SETTLE_TIME = 3.0  # s of simulation time to let the robot settle on its contacts
PULSE_TORQUE = 0.04  # N m per wheel
PULSE_DURATION = 0.50  # seconds of simulation time
PULSE_START = 0.25  # zero-command baseline before the pulse
PULSE_TEST_DURATION = 2.0  # s
WHEEL_JOINTS = ("left_wheel_joint", "right_wheel_joint")
SUSPENSION_JOINTS = ("wheel_drop_left_joint", "wheel_drop_right_joint")
CONTROL_PERIOD = 0.01  # s of simulation time
CASTER_LIFT_CLEARANCE = 0.00001  # m, tolerance above the floor for the mode switch
SMC_SWITCHING_GAIN = 0.45  # m/s^2, initial Gazebo tuning value
PI_KP = 0.90  # N m per (m/s), for each wheel
PI_KI = 2.50  # N m per m, for each wheel
BRAKE_DELAY = 2.0  # s after the constant-speed hold begins
BRAKE_DURATION = 0.5  # s
BRAKE_TORQUE = -0.025  # N m per wheel, added after the actuator clamp


def effort_topic(joint):
    """Gazebo topic that sets the torque on one wheel joint."""
    return f"/model/create3/joint/{joint}/cmd_force"


def chassis_properties(com_forward):
    """Remove the separately simulated parts from the CAD mass properties.

    Gazebo simulates the wheels, suspension drop links, and caster as separate
    links, so their mass and inertia are subtracted from the whole-robot CAD
    values. Returns (mass, COM, principal inertias) for base_link, with the COM
    relative to the axle center and inertias about that COM. com_forward
    overrides the whole-robot forward COM offset for sensitivity sweeps.
    """
    # Wheel/drop centers share the nominal axle. Treat the caster as a sphere.
    radius, width, half_track = 0.03575, 0.015, 0.233 / 2
    # Solid-disk wheels (0.2 kg), cube drop links (0.05 kg), solid-sphere caster (0.01 kg).
    wheel_axial = 0.2 * radius**2 / 2
    wheel_transverse = 0.2 * (3 * radius**2 + width**2) / 12
    drop_inertia = 0.05 * 0.05**2 / 6
    caster_inertia = 0.4 * 0.01 * CASTER_RADIUS**2
    separate = []
    for side in (-1, 1):
        center = (0.0, side * half_track, 0.0)
        separate.extend(((0.2, center, (wheel_transverse, wheel_axial, wheel_transverse)),
                         (0.05, center, (drop_inertia,) * 3)))
    separate.append((0.01, (CASTER_CENTER[0], 0.0, CASTER_CENTER[2] - AXLE_Z),
                     (caster_inertia,) * 3))
    mass = CAD_MASS - sum(part_mass for part_mass, _, _ in separate)
    total_center = (com_forward, *CAD_COM[1:])
    center = tuple((CAD_MASS * total_center[i]
                    - sum(part_mass * pos[i] for part_mass, pos, _ in separate)) / mass
                   for i in range(3))

    def shift(part_mass, offset, axis):
        # Parallel-axis term m * (squared distance from the given axis).
        return part_mass * sum(value**2 for i, value in enumerate(offset) if i != axis)

    # Move the CAD axle inertia to the whole-robot COM, then back to the axle at
    # the (possibly overridden) COM. Subtract each separate part about the axle,
    # then move the remainder to the base-link COM. The CAD central inertias
    # stay fixed when sweeping the COM offset.
    inertia = tuple(CAD_AXLE_INERTIA[i] - shift(CAD_MASS, CAD_COM, i)
                    + shift(CAD_MASS, total_center, i)
                    - sum(moment[i] + shift(part_mass, pos, i)
                          for part_mass, pos, moment in separate)
                    - shift(mass, center, i) for i in range(3))
    return mass, center, inertia


def build_world(directory, com_forward, use_effort, gui=False):
    """Write the test world SDF into directory and return its path.

    The stock Create 3 URDF is expanded with xacro, converted to SDF, stripped
    to the chassis, wheels, suspension, and caster, and given the CAD-based
    base-link inertia. A contact sensor is added on the caster and a pose
    publisher on the model. use_effort selects torque-controlled wheels
    (ApplyJointForce) or the velocity-controlled DiffDrive plugin.
    """
    prefix = Path(subprocess.check_output(
        ["ros2", "pkg", "prefix", "irobot_create_description"], text=True
    ).strip())
    description = prefix / "share/irobot_create_description"
    urdf = directory / "create3.urdf"
    with urdf.open("w") as stream:
        subprocess.run(["xacro", str(description / "urdf/create3.urdf.xacro"),
                        "gazebo:=ignition"], stdout=stream, check=True)
    model = ET.fromstring(subprocess.check_output(["gz", "sdf", "-p", str(urdf)])).find("model")
    # Retain the stock drive suspension and contact geometry. The base lumps
    # the chassis and payload.
    keep = {"base_link", "front_caster_link", "left_wheel", "right_wheel",
            "wheel_drop_left", "wheel_drop_right"}
    for element in list(model):
        if (element.tag == "plugin"
            or element.tag == "link" and element.get("name") not in keep
            or element.tag == "joint" and element.findtext("child") not in keep
            or element.tag == "frame"):
            model.remove(element)
    for link in model.findall("link"):
        for element in list(link):
            if element.tag in {"sensor", "plugin"} or (element.tag == "visual" and not gui):
                link.remove(element)
        if gui:
            for uri in link.findall("visual/geometry/mesh/uri"):
                for scheme in ("package://", "model://"):
                    root = f"{scheme}irobot_create_description/"
                    if uri.text.startswith(root):
                        uri.text = str(description / uri.text.removeprefix(root))
                        break
    # Replace the stock base-link inertia with the CAD-based chassis values.
    base = model.find("link[@name='base_link']/inertial")
    mass, (x, y, z), (ixx, iyy, izz) = chassis_properties(com_forward)
    base.find("mass").text = str(mass)
    base.find("pose").text = f"{x} {y} {AXLE_Z + z} 0 0 0"
    for key, value in {"ixx": ixx, "iyy": iyy, "izz": izz,
                       "ixy": 0, "ixz": 0, "iyz": 0}.items():
        base.find(f"inertia/{key}").text = str(value)
    caster = model.find("link[@name='front_caster_link']")
    sensor = ET.SubElement(caster, "sensor", name="caster_contact", type="contact")
    contact = ET.SubElement(sensor, "contact")
    ET.SubElement(contact, "collision").text = caster.find("collision").get("name")
    ET.SubElement(contact, "topic").text = "/caster_contacts"
    # Spawn 3 mm above the floor so the robot settles onto its contacts.
    model.insert(0, ET.fromstring("<pose>0 0 0.003 0 0 0</pose>"))
    if use_effort:
        for joint in WHEEL_JOINTS:
            plugin = ET.SubElement(model, "plugin", filename="gz-sim-apply-joint-force-system",
                                   name="gz::sim::systems::ApplyJointForce")
            ET.SubElement(plugin, "joint_name").text = joint
        model.append(ET.fromstring('''
          <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
            <joint_name>left_wheel_joint</joint_name><joint_name>right_wheel_joint</joint_name>
            <joint_name>wheel_drop_left_joint</joint_name><joint_name>wheel_drop_right_joint</joint_name>
            <topic>/pulse_joint_states</topic>
          </plugin>'''))
    else:
        model.append(ET.fromstring('''
      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
        <wheel_separation>0.233</wheel_separation><wheel_radius>0.03575</wheel_radius>
        <topic>/cmd_vel</topic><odom_topic>/test_odom</odom_topic><odom_publish_frequency>100</odom_publish_frequency>
      </plugin>'''))
    model.append(ET.fromstring('''
      <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_model_pose>true</publish_model_pose><publish_link_pose>false</publish_link_pose>
        <use_pose_vector_msg>true</use_pose_vector_msg><topic>/caster_test_pose</topic>
        <update_frequency>250</update_frequency>
      </plugin>'''))
    # Flat-floor world with 2 ms physics steps; the GUI elements are added only with --gui.
    sdf = ET.fromstring('''<sdf version="1.9"><world name="caster_test">
      <physics name="test" type="ignored"><max_step_size>0.002</max_step_size>
        <real_time_factor>0.8</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
      <model name="floor"><static>true</static><link name="floor_link">
        <collision name="floor_collision"><geometry><plane><normal>0 0 1</normal>
          <size>20 20</size></plane></geometry></collision>
      </link></model></world></sdf>''')
    world = sdf.find("world")
    world.append(model)
    if gui:
        world.extend(ET.fromstring('''<elements>
          <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
          <light name="sun" type="directional">
            <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.2 -1</direction>
          </light>
          <gui>
            <plugin filename="MinimalScene" name="3D View">
              <gz-gui>
                <property type="bool" key="showTitleBar">false</property>
                <property type="string" key="state">docked</property>
              </gz-gui>
              <engine>ogre2</engine>
              <ambient_light>0.6 0.6 0.6</ambient_light>
              <camera_pose>0.65 -1.55 0.48 0 0.26 1.5708</camera_pose>
            </plugin>
            <plugin filename="GzSceneManager" name="Scene Manager">
              <gz-gui>
                <property type="string" key="state">floating</property>
                <property type="bool" key="showTitleBar">false</property>
                <property type="bool" key="resizable">false</property>
                <property type="double" key="width">5</property>
                <property type="double" key="height">5</property>
              </gz-gui>
            </plugin>
            <plugin filename="InteractiveViewControl" name="View Control">
              <gz-gui>
                <property type="string" key="state">floating</property>
                <property type="bool" key="showTitleBar">false</property>
                <property type="bool" key="resizable">false</property>
                <property type="double" key="width">5</property>
                <property type="double" key="height">5</property>
              </gz-gui>
            </plugin>
            <plugin filename="WorldControl" name="World Control">
              <gz-gui>
                <property type="string" key="state">floating</property>
                <property type="bool" key="showTitleBar">false</property>
                <property type="bool" key="resizable">false</property>
                <property type="double" key="height">72</property>
                <anchors target="3D View">
                  <line own="left" target="left"/>
                  <line own="top" target="top"/>
                </anchors>
              </gz-gui>
              <play_pause>true</play_pause>
              <start_paused>true</start_paused>
              <use_event>true</use_event>
            </plugin>
          </gui>
        </elements>'''))
        world.find("model[@name='floor']/link").append(ET.fromstring('''
          <visual name="floor_visual">
            <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
            <material><ambient>0.45 0.47 0.50 1</ambient><diffuse>0.65 0.67 0.70 1</diffuse></material>
          </visual>'''))
    world_path = directory / "caster_test.sdf"
    ET.ElementTree(sdf).write(world_path, encoding="unicode")
    return world_path


def stamp_seconds(stamp):
    """Convert a ROS time stamp to seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def controller_plant(com_forward, settled_pitch, plant_type=Plant, *, rolling_resistance=0.0):
    """Build the controller model from the same CAD values used in Gazebo.

    The chassis COM is rotated into the settled-pitch frame, so pitch is
    measured from the pose that Gazebo settles into. k and c are the assumed
    support values from the standalone model.
    """
    mass, (x, _, z), (_, iyy, _) = chassis_properties(com_forward)
    sine, cosine = math.sin(settled_pitch), math.cos(settled_pitch)
    # forward_mass adds the reflected wheel inertia 2 * (0.2 r^2 / 2) / r^2 = 0.2 kg.
    # pitch_inertia moves the chassis inertia to the axle (parallel-axis theorem).
    return plant_type(forward_mass=CAD_MASS + 0.2, chassis_mass=mass,
                 com_height=z * cosine - x * sine, com_forward=x * cosine + z * sine,
                 pitch_inertia=iyy + mass * (x*x + z*z), wheel_radius=0.03575,
                 pitch_stiffness=40.0, pitch_damping=9.0, rolling_resistance=rolling_resistance)


def record(torque_pulse, controller, com_forward, sim, gui, *,
           switching_gain, boundary_layer, brake_torque, ramp_time, duration,
           caster_aware, rolling_resistance):
    """Run the ROS node until the experiment ends and return the recorded data.

    The /clock callback drives control: time zero is set after settling, and
    the controller then runs every CONTROL_PERIOD of simulation time. The pose
    callback estimates speed, pitch, pitch rate, and caster clearance. The
    returned tuple depends on the mode, and main() passes it to the matching
    summarize function.
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("caster_check")
    use_effort = torque_pulse or controller is not None
    commands = ([node.create_publisher(Float64, effort_topic(joint), 10) for joint in WHEEL_JOINTS]
                if use_effort else [node.create_publisher(Twist, "/cmd_vel", 10)])
    contacts, poses, speeds = [], [], []
    torque_commands, wheel_speeds, base_poses = [], [], []
    suspension = []
    pose_frames = set()
    clock = 0.0
    start = None
    tracking_rows = []
    caster_modes = []
    plant = None
    lifted_plant = None
    trim_pitch = 0.0
    next_update = 0.0
    pose_previous = None
    estimate = None
    integral = 0.0
    last_update = None
    brake_start = ramp_time + BRAKE_DELAY

    def on_clock(msg):
        """Advance simulation time and publish the next wheel command."""
        nonlocal clock, start, plant, lifted_plant, trim_pitch, next_update, integral, last_update
        clock = stamp_seconds(msg.clock)
        # Wait for settling and live feedback before defining time zero and pitch trim.
        if (start is None and clock >= SETTLE_TIME and poses
                and (controller is None or estimate is not None)
                and all(command.get_subscription_count() for command in commands)):
            start = clock
            if controller is not None:
                # Pitch is measured relative to this settled pose (phi = 0).
                trim_pitch = estimate[2]
                plant = controller_plant(com_forward, trim_pitch, rolling_resistance=rolling_resistance)
                if caster_aware:
                    lifted_plant = controller_plant(
                        com_forward, trim_pitch, LiftedCasterPlant, rolling_resistance=rolling_resistance,
                    )
        if start is not None:
            elapsed = clock - start
            if torque_pulse:
                torque = PULSE_TORQUE if PULSE_START <= elapsed < PULSE_START + PULSE_DURATION else 0.0
                for command in commands:
                    command.publish(Float64(data=torque))
                torque_commands.append((elapsed, torque, torque))
            elif controller is not None:
                if elapsed + 1e-9 < next_update:
                    return
                # Schedule from simulation time so a delayed clock message does not shift the grid.
                next_update = (math.floor((elapsed + 1e-9) / CONTROL_PERIOD) + 1) * CONTROL_PERIOD
                pose_time, speed, absolute_pitch, pitch_rate, clearance = estimate
                if clock - pose_time > 0.1:
                    raise RuntimeError("Gazebo pose feedback became stale during the controller run")
                pitch = absolute_pitch - trim_pitch
                desired, acceleration = reference(elapsed, ramp_time=ramp_time)
                if controller == "smc":
                    # Pitch-aware SMC: the live pitch and pitch rate enter the model terms.
                    # Switch on geometric clearance using the same pose sample as the pitch estimate.
                    use_lifted = caster_aware and clearance > CASTER_LIFT_CLEARANCE
                    caster_modes.append((elapsed, int(use_lifted)))
                    torque, limited = smc_control(
                        lifted_plant if use_lifted else plant,
                        (0.0, speed, pitch, pitch_rate), desired, acceleration,
                        switching_gain=switching_gain, boundary_layer=boundary_layer,
                    )
                else:
                    period = 0.0 if last_update is None else elapsed - last_update
                    torque, limited, integral = pi_control(
                        plant, speed, desired, acceleration, integral, period, kp=PI_KP, ki=PI_KI,
                    )
                last_update = elapsed
                # The braking pulse represents an external load applied after controller saturation.
                disturbance = (
                    brake_torque if brake_start <= elapsed + 1e-9 < brake_start + BRAKE_DURATION else 0.0
                )
                for command in commands:
                    command.publish(Float64(data=torque + disturbance))
                tracking_rows.append((elapsed, desired, speed, math.degrees(pitch), pitch_rate,
                                      torque, int(limited), disturbance, torque + disturbance))
            else:
                twist = Twist()
                twist.linear.x = reference(elapsed, ramp_time=ramp_time)[0]
                commands[0].publish(twist)

    def on_pose(msg):
        """Estimate caster clearance, speed, pitch, and pitch rate from the model pose."""
        nonlocal pose_previous, estimate
        for transform in msg.transforms:
            pose_frames.add(transform.child_frame_id)
            # Rotate the fixed caster center (0.125, 0, 0.0139) from the
            # model frame to world coordinates, then subtract the sphere radius.
            q = transform.transform.rotation
            vertical_offset = (CASTER_CENTER[0] * 2 * (q.x * q.z - q.w * q.y)
                               + CASTER_CENTER[2] * (1 - 2 * (q.x * q.x + q.y * q.y)))
            clearance = transform.transform.translation.z + vertical_offset - CASTER_RADIUS
            stamp = stamp_seconds(transform.header.stamp)
            poses.append((stamp, clearance))
            if use_effort:
                # Standard quaternion-to-Euler conversions for yaw and pitch.
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
                pos = transform.transform.translation
                base_poses.append((stamp, pos.x, pos.y, yaw))
                if controller is not None:
                    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
                    # Project the nominal axle point into world coordinates.
                    x = pos.x + AXLE_Z * 2 * (q.x * q.z + q.w * q.y)
                    y = pos.y + AXLE_Z * 2 * (q.y * q.z - q.w * q.x)
                    if pose_previous is not None and stamp > pose_previous[0]:
                        old_stamp, old_x, old_y, old_pitch = pose_previous
                        dt = stamp - old_stamp
                        # Finite-difference axle speed, projected onto the heading.
                        speed = ((x - old_x) * math.cos(yaw) + (y - old_y) * math.sin(yaw)) / dt
                        rate = (pitch - old_pitch) / dt
                        if estimate is not None:
                            # A 35 ms time constant smooths the pose derivatives across varying sample intervals.
                            gain = -math.expm1(-dt / 0.035)
                            speed = estimate[1] + gain * (speed - estimate[1])
                            rate = estimate[3] + gain * (rate - estimate[3])
                        estimate = (stamp, speed, pitch, rate, clearance)
                    pose_previous = (stamp, x, y, pitch)

    def on_contact(msg):
        # Record the time of every message that reports caster-floor contact.
        if msg.contacts:
            contacts.append(stamp_seconds(msg.header.stamp))

    node.create_subscription(Clock, "/clock", on_clock, 50)
    node.create_subscription(Contacts, "/caster_contacts", on_contact, 100)
    node.create_subscription(TFMessage, "/caster_test_pose", on_pose, 100)
    if use_effort:
        def on_joints(msg):
            # Log wheel speeds and suspension extension (in mm).
            stamp = stamp_seconds(msg.header.stamp)
            velocity = dict(zip(msg.name, msg.velocity))
            if all(joint in velocity for joint in WHEEL_JOINTS):
                wheel_speeds.append((stamp, *(velocity[joint] for joint in WHEEL_JOINTS)))
            position = dict(zip(msg.name, msg.position))
            if all(joint in position for joint in SUSPENSION_JOINTS):
                suspension.append((stamp, *(1000 * position[joint] for joint in SUSPENSION_JOINTS)))

        node.create_subscription(JointState, "/pulse_joint_states", on_joints, 100)
    else:
        node.create_subscription(Odometry, "/test_odom", lambda msg: speeds.append(
            (stamp_seconds(msg.header.stamp), msg.twist.twist.linear.x)), 50)
    try:
        # Abort if the simulation clock stalls; in GUI mode the timer starts once Play is pressed.
        wall_budget = max(60.0, 4 * duration)
        deadline = None if gui else time.monotonic() + wall_budget
        while start is None or clock < start + duration + 0.1:
            if sim.poll() is not None:
                raise RuntimeError("Gazebo exited before the experiment completed. See gazebo.log.")
            if deadline is None and clock > 0:
                deadline = time.monotonic() + wall_budget
            if deadline is not None and time.monotonic() > deadline:
                raise RuntimeError("Gazebo clock did not complete the experiment")
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        # Always leave the wheels unpowered.
        if use_effort:
            for command in commands:
                command.publish(Float64(data=0.0))
        node.destroy_node()
        rclpy.shutdown()
    if not poses:
        print(f"No poses received; contact count: {len(contacts)}; pose frames: {pose_frames}")
    if torque_pulse:
        return start, contacts, poses, torque_commands, wheel_speeds, base_poses
    if controller is not None:
        return start, contacts, poses, tracking_rows, suspension, caster_modes
    return start, contacts, poses, speeds


def summarize_pulse(output, start, contacts, poses, commands, wheels, base):
    """Save the torque-pulse data and check that the effort interface works.

    The check requires forward motion, both wheels spinning, little yaw, and
    torque commands that turn on and off as scheduled.
    """
    end = start + PULSE_TEST_DURATION
    pulse_end = start + PULSE_START + PULSE_DURATION
    pose_samples = [row for row in base if start <= row[0] <= end]
    wheel_samples = [row for row in wheels if start <= row[0] <= end]
    contact_times = sorted({t for t in contacts if start <= t <= end})
    if not pose_samples or not wheel_samples:
        raise RuntimeError("Missing Gazebo base pose or wheel velocity feedback")
    baseline = min(pose_samples, key=lambda row: abs(row[0] - (start + PULSE_START)))
    at_pulse_end = min(pose_samples, key=lambda row: abs(row[0] - pulse_end))
    _, x0, y0, yaw0 = baseline
    _, x1, y1, _ = at_pulse_end
    forward = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)
    max_yaw = max(abs(math.remainder(yaw - yaw0, 2 * math.pi)) for _, _, _, yaw in pose_samples)
    near_end = [row for row in wheel_samples if pulse_end - 0.05 <= row[0] <= pulse_end]
    if not near_end:
        raise RuntimeError("Missing wheel velocity feedback during the pulse")
    left = sum(row[1] for row in near_end) / len(near_end)
    right = sum(row[2] for row in near_end) / len(near_end)
    max_clearance = max(gap for t, gap in poses if start <= t <= end)
    contact_intervals = [start, *contact_times, end]
    contact_gap = max(b - a for a, b in zip(contact_intervals, contact_intervals[1:]))
    for name, columns, series in (
        ("torque_commands", ("time_s", "left_Nm", "right_Nm"), commands),
        ("wheel_speeds", ("time_s", "left_rad_s", "right_rad_s"),
         ((t - start, l, r) for t, l, r in wheel_samples)),
        ("base_pose", ("time_s", "world_x_m", "world_y_m", "yaw_rad"),
         ((t - start, x, y, yaw) for t, x, y, yaw in pose_samples)),
        ("clearance", ("time_s", "clearance_m"),
         ((t - start, gap) for t, gap in poses if start <= t <= end)),
        ("contacts", ("time_s",), ((t - start,) for t in contact_times)),
    ):
        with (output / f"{name}.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(series)
    print(f"Forward displacement during pulse: {forward * 1e3:.2f} mm")
    print(f"Wheel speeds near pulse end: left {left:.3f}, right {right:.3f} rad/s")
    print(f"Maximum yaw change: {math.degrees(max_yaw):.3f} deg")
    print(f"Caster contact messages: {len(contact_times)}; max gap {contact_gap:.3f} s; "
          f"peak clearance {max_clearance * 1e3:.3f} mm")
    if (left <= 0.1 or right <= 0.1 or forward <= 0.002 or max_yaw > math.radians(3)
            or not any(l == r == PULSE_TORQUE for _, l, r in commands)
            or not any(t >= PULSE_START + PULSE_DURATION and l == r == 0.0 for t, l, r in commands)):
        raise RuntimeError("Torque-pulse response failed the straight-line actuator check")


def summarize(output, start, contacts, poses, speeds, *, duration):
    """Save the velocity-mode run and report caster clearance and contact gaps."""
    end = start + duration
    samples = [(t, gap) for t, gap in poses if start <= t <= end]
    if len(samples) < 100 or samples[-1][0] - samples[0][0] < duration - 0.1:
        raise RuntimeError(f"Caster pose stream had insufficient coverage ({len(samples)} samples)")
    peak_speed = max(abs(v) for t, v in speeds if start <= t <= end)
    if not 0.15 <= peak_speed <= 0.22:
        raise RuntimeError(f"Speed command check failed: peak odometry speed {peak_speed:.3f} m/s")
    times = sorted({t for t in contacts if start <= t <= end})
    intervals = [start, *times, end]
    max_gap = max(b - a for a, b in zip(intervals, intervals[1:]))
    above = [(t - start, gap) for t, gap in samples if gap > 0.0005]
    minimum = min(gap for _, gap in samples)
    maximum = max(gap for _, gap in samples)
    print(f"Peak odometry speed: {peak_speed:.3f} m/s")
    print(f"Caster ground-contact messages: {len(times)}; longest gap: {max_gap:.4f} s")
    print(f"Caster bottom clearance: {minimum * 1e3:.3f} to {maximum * 1e3:.3f} mm")
    print(f"Samples above 0.5 mm: {len(above)} of {len(samples)}")
    if above:
        print(f"First and last clearance above threshold: {above[0][0]:.3f}, {above[-1][0]:.3f} s")
    for name, columns, series in (
        ("clearance", ("time_s", "clearance_m"), ((t - start, gap) for t, gap in samples)),
        ("contacts", ("time_s",), ((t - start,) for t in times)),
        ("speed", ("time_s", "speed_m_s"), ((t - start, v) for t, v in speeds if start <= t <= end)),
    ):
        with (output / f"{name}.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(series)


def summarize_tracking(output, start, contacts, poses, rows, suspension, caster_modes, *, duration):
    """Save a closed-loop SMC or PI run and print its tracking summary.

    tracking.csv is the file used by compare_controllers.py and
    compare_rolling_resistance.py.
    """
    end = start + duration
    contact_times = sorted({t for t in contacts if start <= t <= end})
    intervals = [start, *contact_times, end]
    contact_gap = max(b - a for a, b in zip(intervals, intervals[1:]))
    clearance = [(t - start, gap) for t, gap in poses if start <= t <= end]
    for name, fields, samples in (
        ("tracking", ("time_s", "reference_m_s", "speed_m_s", "pitch_deg",
                      "pitch_rate_rad_s", "torque_per_wheel_Nm", "torque_limited",
                      "disturbance_per_wheel_Nm", "net_torque_per_wheel_Nm"), rows),
        ("clearance", ("time_s", "clearance_m"), clearance),
        ("contacts", ("time_s",), ((t - start,) for t in contact_times)),
        ("suspension", ("time_s", "left_extension_mm", "right_extension_mm"),
         ((t - start, left, right) for t, left, right in suspension if t <= end)),
        ("caster_model", ("time_s", "lifted_model_active"), caster_modes),
    ):
        with (output / f"{name}.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(fields)
            writer.writerows(samples)
    if len(rows) < 0.95 * duration / CONTROL_PERIOD or not clearance:
        raise RuntimeError("Insufficient feedback coverage for the controller run")
    rms = math.sqrt(sum((row[2] - row[1])**2 for row in rows) / len(rows))
    print(f"RMS speed error: {rms:.4f} m/s; peak speed: {max(row[2] for row in rows):.3f} m/s; "
          f"final speed: {rows[-1][2]:.3f} m/s")
    print(f"Peak absolute pitch: {max(abs(row[3]) for row in rows):.6g} deg")
    print(f"Peak per-wheel torque: {max(abs(row[5]) for row in rows):.4f} N m; "
          f"limited commands: {sum(row[6] for row in rows)}")
    print(f"Caster contact messages: {len(contact_times)}; longest gap: {contact_gap:.3f} s; "
          f"peak clearance: {max(gap for _, gap in clearance) * 1e3:.3f} mm")


def main():
    """Validate options, build the world, start Gazebo and the bridge, and run."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--com-forward", type=float, default=CAD_COM[0],
                        help="override the whole-robot COM offset forward of the axle, in meters")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--ramp-time", type=float, metavar="SECONDS",
                        help="duration of each speed ramp in seconds (default: 3)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--torque-pulse", action="store_true",
                      help="use direct wheel effort and run a short equal-torque pulse")
    mode.add_argument("--smc", action="store_true",
                      help="run the speed ramp with closed-loop sliding-mode wheel torque")
    mode.add_argument("--pi", action="store_true",
                      help="run the speed ramp with closed-loop PI wheel torque")
    parser.add_argument("--smc-switching-gain", type=float, metavar="GAIN",
                        help="override the Gazebo SMC switching gain in m/s^2")
    parser.add_argument("--smc-boundary-layer", type=float, metavar="WIDTH",
                        help="override the Gazebo SMC boundary-layer width in m/s")
    parser.add_argument("--smc-caster-aware", action="store_true",
                        help="switch the SMC to a caster-up model during measured lift")
    parser.add_argument("--smc-rolling-resistance", type=float, nargs="?",
                        const=GAZEBO_ROLLING_RESISTANCE, metavar="NEWTONS",
                        help=f"compensate for rolling resistance (flag alone uses {GAZEBO_ROLLING_RESISTANCE:g} N)")
    parser.add_argument("--brake-disturbance", action="store_true",
                        help="add a brief braking torque during the hold")
    parser.add_argument("--brake-torque", type=float, metavar="MAGNITUDE",
                        help="override the braking disturbance magnitude in N m per wheel")
    parser.add_argument("--gui", action="store_true",
                        help="show Gazebo and wait for Play before starting the run")
    args = parser.parse_args()
    # Reject options that do not apply to the selected mode, or values that are not finite.
    if not math.isfinite(args.com_forward):
        parser.error("COM offset must be finite")
    ramp_time = RAMP_TIME
    if args.ramp_time is not None:
        if args.torque_pulse:
            parser.error("--ramp-time applies to speed profiles, not --torque-pulse")
        if not math.isfinite(args.ramp_time) or args.ramp_time <= 0:
            parser.error("ramp time must be finite and positive")
        ramp_time = args.ramp_time
    duration = PULSE_TEST_DURATION if args.torque_pulse else 2 * ramp_time + HOLD_TIME + 3.0
    controller = "smc" if args.smc else "pi" if args.pi else None
    if args.smc_caster_aware and not args.smc:
        parser.error("--smc-caster-aware requires --smc")
    rolling_resistance = 0.0
    if args.smc_rolling_resistance is not None:
        if not args.smc:
            parser.error("--smc-rolling-resistance requires --smc")
        rolling_resistance = args.smc_rolling_resistance
        if not math.isfinite(rolling_resistance) or rolling_resistance < 0:
            parser.error("SMC rolling resistance must be finite and nonnegative")
    switching_gain = SMC_SWITCHING_GAIN
    if args.smc_switching_gain is not None:
        if not args.smc:
            parser.error("--smc-switching-gain requires --smc")
        switching_gain = args.smc_switching_gain
        if not math.isfinite(switching_gain) or switching_gain <= 0:
            parser.error("SMC switching gain must be finite and positive")
    boundary_layer = SMC_BOUNDARY_LAYER
    if args.smc_boundary_layer is not None:
        if not args.smc:
            parser.error("--smc-boundary-layer requires --smc")
        boundary_layer = args.smc_boundary_layer
        if not math.isfinite(boundary_layer) or boundary_layer <= 0:
            parser.error("SMC boundary-layer width must be finite and positive")
    if args.brake_disturbance and controller is None:
        parser.error("--brake-disturbance requires --smc or --pi")
    brake_torque = BRAKE_TORQUE if args.brake_disturbance else 0.0
    if args.brake_torque is not None:
        if not args.brake_disturbance:
            parser.error("--brake-torque requires --brake-disturbance")
        if not math.isfinite(args.brake_torque) or args.brake_torque <= 0:
            parser.error("braking torque magnitude must be finite and positive")
        brake_torque = -args.brake_torque
    args.output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as temp, (args.output / "gazebo.log").open("w") as log:
        # Isolate Gazebo topics from other experiments on the same Docker network.
        env = {**os.environ, "GZ_PARTITION": f"advcon_caster_test_{Path(temp).name}"}
        use_effort = args.torque_pulse or controller is not None
        world = build_world(Path(temp), args.com_forward, use_effort, args.gui)
        sim_flags = [] if args.gui else ["-s", "-r"]
        sim = subprocess.Popen(["gz", "sim", *sim_flags, "-v", "3", str(world)],
                               stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        # State and clock travel from Gazebo to ROS, while wheel effort travels the other way.
        # In bridge syntax, "[" means Gazebo to ROS and "]" means ROS to Gazebo.
        topics = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                  "/caster_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
                  "/caster_test_pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"]
        if use_effort:
            topics.extend(f"{effort_topic(joint)}@std_msgs/msg/Float64]gz.msgs.Double"
                          for joint in WHEEL_JOINTS)
            topics.append("/pulse_joint_states@sensor_msgs/msg/JointState[gz.msgs.Model")
        else:
            topics.extend(("/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                           "/test_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry"))
        bridge = subprocess.Popen(["ros2", "run", "ros_gz_bridge", "parameter_bridge", *topics],
            stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            if args.gui:
                print("Gazebo starts paused. Press Play in the viewer to begin.", flush=True)
            data = record(args.torque_pulse, controller, args.com_forward, sim, args.gui,
                          switching_gain=switching_gain, boundary_layer=boundary_layer,
                          brake_torque=brake_torque, ramp_time=ramp_time, duration=duration,
                          caster_aware=args.smc_caster_aware, rolling_resistance=rolling_resistance)
            if controller is not None:
                summarize_tracking(args.output, *data, duration=duration)
            elif args.torque_pulse:
                summarize_pulse(args.output, *data)
            else:
                summarize(args.output, *data, duration=duration)
            if args.gui:
                print(f"Run saved to {args.output}. Press Ctrl+C to close Gazebo.", flush=True)
                sim.wait()
        except KeyboardInterrupt:
            pass
        finally:
            # Stop the bridge and Gazebo process groups, escalating to SIGKILL if needed.
            for process in (bridge, sim):
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()


if __name__ == "__main__":
    main()
