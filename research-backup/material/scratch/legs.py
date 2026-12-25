import xml.etree.ElementTree as ET, sys
for f in ["/home/user/ref/unitreerobotics/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf", "/home/user/ref/unitreerobotics/unitree_ros/robots/g1_description/g1_29dof.urdf", "/home/user/ref/unitreerobotics/unitree_ros/robots/g1_description/g1_29dof_mode_16.urdf"]:
    print(f.split("/")[-1])
    for e in ET.parse(f).getroot().findall("joint"):
        n = e.get("name")
        if (("left_" in n and any(k in n for k in ("hip", "knee", "ankle"))) or "waist" in n) and e.get("type") != "fixed" or "torso" in n or "mid360" in n:
            o = e.find("origin"); a = e.find("axis"); print("  ", n, e.get("type"), e.find("parent").get("link"), "->", e.find("child").get("link"), o.get("xyz"), "|", o.get("rpy"), "|", a.get("xyz") if a is not None else "")
