#!/usr/bin/env python3
"""Print the CaveX URDF with every link name prefixed.

robot_state_publisher in Noetic no longer supports tf_prefix, so to show two
copies of the same robot in one TF tree each copy needs its own link names
(ideal/AR_coxa_link, actual/AR_coxa_link, ...). Joint names are left alone so
both copies still match the joint names in /joint_states and /desired_joint_states.

Usage: prefix_urdf.py <file.urdf|file.xacro> <prefix>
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


if __name__ == "__main__":
    xacro_path, prefix = sys.argv[1], sys.argv[2]
    doc = xacro.process_file(xacro_path)
    prefix_links(doc, prefix)
    print(doc.toxml())
