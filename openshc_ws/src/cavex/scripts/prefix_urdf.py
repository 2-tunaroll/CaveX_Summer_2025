#!/usr/bin/env python3
"""Print the CaveX URDF with every link name prefixed.

robot_state_publisher in Noetic no longer supports tf_prefix, so to show two
copies of the same robot in one TF tree each copy needs its own link names
(ideal/AR_coxa_link, actual/AR_coxa_link, ...). Joint names are left alone so
both copies still match the joint names in /joint_states and /desired_joint_states.

With --plain the visuals lose their colour: the coloured .dae meshes are swapped
for the matching .STL files (STL carries no colour) and <material> tags are
dropped, so the viewer draws the model in its default/layer colour. Used to tell
the ideal copy apart from the coloured actual copy.

Usage: prefix_urdf.py <file.urdf|file.xacro> <prefix> [--plain]
"""
import sys

import xacro


def prefix_links(doc, prefix):
    """Rename every URDF link in the minidom document `doc` to prefix + name."""
    # Link definitions: <link name="AR_coxa_link">
    for link in doc.getElementsByTagName("link"):
        link.setAttribute("name", prefix + link.getAttribute("name"))

    # Link references inside joints: <parent link="..."/> and <child link="..."/>
    for tag in ("parent", "child"):
        for ref in doc.getElementsByTagName(tag):
            ref.setAttribute("link", prefix + ref.getAttribute("link"))


def strip_colour(doc):
    """Make every visual uncoloured: .dae -> .STL meshes, no <material>."""
    for visual in doc.getElementsByTagName("visual"):
        for mesh in visual.getElementsByTagName("mesh"):
            fn = mesh.getAttribute("filename")
            if fn.lower().endswith(".dae"):
                mesh.setAttribute("filename", fn[:-4] + ".STL")
        for mat in list(visual.getElementsByTagName("material")):
            mat.parentNode.removeChild(mat)
    # Top-level named materials are only referenced from visuals; drop them too.
    robot = doc.documentElement
    for mat in [n for n in robot.childNodes if getattr(n, "tagName", None) == "material"]:
        robot.removeChild(mat)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--plain"]
    xacro_path, prefix = args[0], args[1]
    doc = xacro.process_file(xacro_path)
    prefix_links(doc, prefix)
    if "--plain" in sys.argv[1:]:
        strip_colour(doc)
    print(doc.toxml())
