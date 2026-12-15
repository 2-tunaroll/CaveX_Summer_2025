#!/usr/bin/env python3
"""MuJoCo stand-in for the CaveX hardware.

Plays the part of the Dynamixel driver: takes the controller's
/desired_joint_states as servo position targets, simulates the robot on a flat
floor, and publishes /joint_states. The effort field uses the same units as the
real driver: Present Load as a fraction of max torque (-1..1).

The model is built from the URDF at startup, so there is no separate MJCF to
keep in sync. The URDF only gives MuJoCo the links, joints, meshes and
inertias. This script adds a floating base, a floor, the servos (position
actuators with a torque limit) and which geoms are allowed to collide.

Servo overload shutdown: if a joint stays at or above overload_threshold
(fraction of stall torque) for overload_time seconds, that servo goes limp, like
a Dynamixel overload error. It stays off until ~reboot_servos is called.

For Lichtblick: the simulated body pose is published as TF
(world_frame -> actual/base_link), so the actual/ model walks with the sim.
~foot_force_markers draws the ground reaction force at each foot.

  roslaunch cavex cavex.launch hardware:=false mujoco:=true

Needs the MuJoCo Python bindings. The container runs Python 3.8, so pin a
version that still has 3.8 wheels:  pip3 install mujoco==3.2.3
"""

import os
import re
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
import mujoco
import mujoco.viewer

LEGS = ["AR", "BR", "CR", "CL", "BL", "AL"]


def build_model(urdf_path, mesh_dir, coxa_stall, leg_stall, load_per_rad,
                no_load_speed, armature, damping, spawn_height, total_mass=0.0):
    """URDF -> MuJoCo model with floor, free base and torque-limited servos."""
    with open(urdf_path) as f:
        urdf = f.read()

    # MuJoCo doesn't know package://. Point it at the mesh folder and keep the
    # visual meshes for the viewer. Keep all bodies (fusestatic off) so each
    # <leg>_tip stays its own body.
    # The meshes are already decimated (scripts/decimate_meshes.py). MuJoCo
    # can't read the coloured .dae visuals, so use the matching .STL instead.
    urdf = re.sub(r"package://cavex/meshes/([^\"']+?)\.dae", r"\1.STL", urdf)
    urdf = re.sub(r"package://cavex/meshes/", "", urdf)
    compiler = ('<mujoco><compiler meshdir="%s" strippath="false" discardvisual="false" '
                'fusestatic="false" balanceinertia="true"/></mujoco>' % mesh_dir)
    urdf = re.sub(r"(<robot[^>]*>)", r"\1" + compiler, urdf, count=1)
    # Name the geoms so MuJoCo doesn't warn about duplicate '' names.
    count = iter(range(1000))
    urdf = re.sub(r"<(visual|collision)>",
                  lambda m: '<%s name="%s%d">' % (m.group(1), m.group(1), next(count)), urdf)

    # Round-trip through MJCF so the parts URDF can't express can be added.
    with tempfile.TemporaryDirectory() as tmp:
        mjcf_path = os.path.join(tmp, "cavex.xml")
        mujoco.mj_saveLastXML(mjcf_path, mujoco.MjModel.from_xml_string(urdf))
        root = ET.parse(mjcf_path).getroot()

    root.find("compiler").set("meshdir", mesh_dir)
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.set("timestep", "0.001")
    option.set("integrator", "implicitfast")

    # Floating base: base_link is an empty (massless) link, so lift the chassis
    # up to the world and give it the free joint instead.
    world = root.find("worldbody")
    base_link = world.find("body[@name='base_link']")
    chassis = base_link.find("body[@name='cavex_chassis_1']")
    world.remove(base_link)
    world.append(chassis)
    chassis.set("pos", "0 0 %g" % spawn_height)
    chassis.insert(0, ET.Element("freejoint", name="base_free"))
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05",
                  contype="0", conaffinity="1", friction="1.0 0.005 0.0001")
    # No shadows: they draw every triangle a second time.
    ET.SubElement(world, "light", pos="0 0 2", dir="0 0 -1", directional="true",
                  castshadow="false")

    # Visual meshes (group 1) are drawn but never collide. The URDF's collision
    # geoms (boxes for coxa/femur/tibia, meshes for chassis/tips) go in hidden
    # group 3 (press 3 in the viewer to show them). Only the feet and the
    # chassis touch the floor; the leg boxes would rub against each other.
    for geom in root.iter("geom"):
        if geom.get("name") == "floor" or geom.get("group") == "1":
            continue
        geom.set("group", "3")
        mesh = geom.get("mesh", "")
        touches_floor = mesh.endswith("_tip") or mesh.startswith("cavex_chassis")
        geom.set("contype", "1" if touches_floor else "0")
        geom.set("conaffinity", "0")

    # Servos: gearbox inertia (armature) + a little damping on each joint,
    # and a position actuator capped at stall torque. A Dynamixel's P loop sets
    # PWM duty (= load fraction) from the position error, so its stiffness in
    # Nm/rad is load_per_rad * stall. Back-EMF takes away stall/no_load_speed
    # of torque per rad/s, which is the actuator's damping.
    actuators = ET.SubElement(root, "actuator")
    joint_names = []
    for joint in root.iter("joint"):
        name = joint.get("name")
        if joint.get("type", "hinge") != "hinge" or not name:
            continue
        joint.set("armature", str(armature))
        joint.set("damping", str(damping))
        stall = coxa_stall if "coxa" in name else leg_stall
        ET.SubElement(actuators, "position", name=name, joint=name,
                      kp=str(load_per_rad * stall), kv=str(stall / no_load_speed),
                      ctrlrange=joint.get("range"),
                      forcerange="%g %g" % (-stall, stall))
        joint_names.append(name)

    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))

    # The CAD masses are known to be off. If the real mass is given, scale every
    # body (and its inertia) by the same factor so the distribution is kept.
    cad_mass = float(np.sum(model.body_mass))
    if total_mass > 0.0:
        scale = total_mass / cad_mass
        model.body_mass[:] *= scale
        model.body_inertia[:] *= scale
    return model, joint_names, cad_mass


def foot_forces(model, data, tip_body_ids):
    """World-frame force the floor applies to each foot (N)."""
    forces = {leg: np.zeros(3) for leg in tip_body_ids}
    wrench = np.zeros(6)
    for i in range(data.ncon):
        contact = data.contact[i]
        b1 = model.geom_bodyid[contact.geom1]
        b2 = model.geom_bodyid[contact.geom2]
        for leg, body in tip_body_ids.items():
            if body not in (b1, b2):
                continue
            mujoco.mj_contactForce(model, data, i, wrench)
            # Contact frame rows are the axes; the force acts on geom2.
            f = contact.frame.reshape(3, 3).T @ wrench[:3]
            forces[leg] += f if body == b2 else -f
    return forces


def main():
    import rospy
    from sensor_msgs.msg import JointState
    import tf2_ros
    from geometry_msgs.msg import Point, TransformStamped, Vector3Stamped
    from std_srvs.srv import Empty, EmptyResponse
    from visualization_msgs.msg import Marker, MarkerArray

    rospy.init_node("mujoco_sim")
    p = lambda name, default: rospy.get_param("~" + name, default)

    # Effective stall torques. The e-Manual gives 1.8 Nm (2XC430-W250) and
    # 1.9 Nm (XC430-W240) at 12 V; on the 3S LiPo with gearbox losses the real
    # servos give much less, so both are derated by the same ~0.74.
    coxa_stall = p("coxa_stall_torque", 1.3)   # 2XC430-W250
    leg_stall = p("leg_stall_torque", 1.4)     # XC430-W240
    # Servo stiffness as load fraction per rad of position error. Fitted from
    # the hardware stand segments (0001-0006, 14/12/26): 3.96 +- 0.15, which
    # matches the default Position P Gain of 640. Was kp=20 Nm/rad (10.5/rad),
    # 2.7x too stiff: the sim tracked 3-4x better than the robot.
    load_per_rad = p("load_per_rad", 3.9)
    # XC430-W240 no-load speed: 70 rpm at 12 V, ~6.8 rad/s at 11.1 V.
    no_load_speed = p("no_load_speed", 6.8)
    overload_threshold = p("overload_threshold", 1.0)  # fraction of stall
    overload_time = p("overload_time", 1.0)            # seconds above threshold
    rate_hz = p("rate", 100.0)
    # Sim world frame in TF. The floor sits at z=0 of this frame and the
    # simulated base is published as actual/base_link under it.
    world_frame = p("world_frame", "odom_ideal")
    force_scale = p("force_arrow_scale", 0.01)  # arrow length in m per N

    model, joint_names, cad_mass = build_model(
        p("urdf_file", ""), p("mesh_dir", ""),
        coxa_stall, leg_stall, load_per_rad, no_load_speed,
        armature=p("armature", 0.005), damping=p("damping", 0.05),
        spawn_height=p("spawn_height", 0.05),
        total_mass=p("total_mass", 0.0))
    data = mujoco.MjData(model)
    rospy.loginfo("MuJoCo: CAD mass %.3f kg, simulated mass %.3f kg",
                  cad_mass, float(np.sum(model.body_mass)))

    n = len(joint_names)
    qpos_adr = [model.jnt_qposadr[model.joint(j).id] for j in joint_names]
    dof_adr = [model.jnt_dofadr[model.joint(j).id] for j in joint_names]
    stall = np.array([coxa_stall if "coxa" in j else leg_stall for j in joint_names])
    tip_ids = {leg: model.body(leg + "_tip").id for leg in LEGS}
    foot_ids = {leg: model.body(leg + "_foot").id for leg in LEGS}
    leg_joints = {leg: [i for i, j in enumerate(joint_names) if j.startswith(leg)]
                  for leg in LEGS}
    # The free joint is on the chassis, which sits rotated from base_link by
    # its spawn orientation. Undo that to get base_link's pose.
    chassis_id = model.body("cavex_chassis_1").id
    chassis_offset_inv = np.zeros(4)
    mujoco.mju_negQuat(chassis_offset_inv, model.body_quat[chassis_id])

    # Hold the spawn pose until the controller sends something.
    mujoco.mj_forward(model, data)
    data.ctrl[:] = np.clip(data.qpos[qpos_adr], *model.actuator_ctrlrange.T)
    index = {j: i for i, j in enumerate(joint_names)}

    def on_desired(msg):
        for name, pos in zip(msg.name, msg.position):
            if name in index:
                data.ctrl[index[name]] = pos

    overloaded_for = np.zeros(n)
    shut_down = np.zeros(n, dtype=bool)

    def reboot(_):
        model.actuator_forcerange[:, 0] = -stall
        model.actuator_forcerange[:, 1] = stall
        shut_down[:] = False
        overloaded_for[:] = 0.0
        rospy.logwarn("MuJoCo: all servos rebooted")
        return EmptyResponse()

    rospy.Subscriber("/desired_joint_states", JointState, on_desired, queue_size=1)
    rospy.Service("~reboot_servos", Empty, reboot)
    js_pub = rospy.Publisher("/joint_states", JointState, queue_size=10)
    foot_pubs = {leg: rospy.Publisher("~foot_force/" + leg, Vector3Stamped, queue_size=10)
                 for leg in LEGS}
    marker_pub = rospy.Publisher("~foot_force_markers", MarkerArray, queue_size=1)
    tf_pub = tf2_ros.TransformBroadcaster()
    base_quat = np.zeros(4)
    loop_count = 0

    viewer = None
    if p("viewer", True):
        viewer = mujoco.viewer.launch_passive(model, data)

    steps = max(1, int(round(1.0 / rate_hz / model.opt.timestep)))
    period = steps * model.opt.timestep
    next_wake = time.monotonic()

    while not rospy.is_shutdown() and (viewer is None or viewer.is_running()):
        for _ in range(steps):
            mujoco.mj_step(model, data)

        # Overload shutdown, judged once per publish period.
        load = data.actuator_force / stall
        over = (np.abs(load) >= overload_threshold - 1e-6) & ~shut_down
        overloaded_for = np.where(over, overloaded_for + period, 0.0)
        for i in np.flatnonzero(overloaded_for >= overload_time):
            shut_down[i] = True
            model.actuator_forcerange[i] = 0.0
            rospy.logerr("MuJoCo: %s OVERLOAD shutdown (load %.2f for %.2f s)",
                         joint_names[i], load[i], overloaded_for[i])
            overloaded_for[i] = 0.0

        stamp = rospy.Time.now()
        js = JointState()
        js.header.stamp = stamp
        js.name = joint_names
        js.position = data.qpos[qpos_adr].tolist()
        js.velocity = data.qvel[dof_adr].tolist()
        js.effort = load.tolist()
        js_pub.publish(js)

        # Simulated body pose -> TF, so the actual/ model in Lichtblick moves
        # with the sim (its legs already follow /joint_states).
        mujoco.mju_mulQuat(base_quat, data.xquat[chassis_id], chassis_offset_inv)
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = world_frame
        tf.child_frame_id = "actual/base_link"
        t = tf.transform.translation
        t.x, t.y, t.z = data.xpos[chassis_id]
        r = tf.transform.rotation
        r.w, r.x, r.y, r.z = base_quat
        tf_pub.sendTransform(tf)

        forces = foot_forces(model, data, tip_ids)
        for leg, f in forces.items():
            msg = Vector3Stamped()
            msg.header.stamp = stamp
            msg.header.frame_id = world_frame
            msg.vector.x, msg.vector.y, msg.vector.z = f
            foot_pubs[leg].publish(msg)

        # Foot force arrows at 25 Hz. Colour goes green -> red with the
        # highest servo load on that leg; purple if a servo on it shut down.
        loop_count += 1
        if loop_count % max(1, int(rate_hz / 25)) == 0:
            markers = MarkerArray()
            for k, leg in enumerate(LEGS):
                m = Marker()
                m.header.stamp = stamp
                m.header.frame_id = world_frame
                m.ns, m.id, m.type = "foot_force", k, Marker.ARROW
                start = data.xpos[foot_ids[leg]]
                end = start + forces[leg] * force_scale
                m.points = [Point(*start), Point(*end)]
                m.scale.x, m.scale.y, m.scale.z = 0.006, 0.012, 0.012
                peak = min(1.0, float(np.max(np.abs(load[leg_joints[leg]]))))
                if shut_down[leg_joints[leg]].any():
                    m.color.r, m.color.g, m.color.b = 0.6, 0.0, 1.0
                else:
                    m.color.r, m.color.g, m.color.b = peak, 1.0 - peak, 0.0
                m.color.a = 1.0
                markers.markers.append(m)
            marker_pub.publish(markers)

        if viewer is not None:
            viewer.sync()

        # Run in real time; if the sim falls behind, don't try to catch up.
        next_wake += period
        delay = next_wake - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_wake = time.monotonic()


if __name__ == "__main__":
    main()
