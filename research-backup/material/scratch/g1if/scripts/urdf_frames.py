"""List sensor/head/waist joints of every G1 URDF variant and group identical ones."""
import sys, glob, os, collections
import xml.etree.ElementTree as ET
root = sys.argv[1]
keys = ("mid360", "d435", "d455", "head", "imu", "logo", "waist", "pelvis", "torso", "neck", "camera", "lidar", "livox", "support", "constraint", "contour", "backpack")
groups = collections.defaultdict(list)
for f in sorted(glob.glob(os.path.join(root, "*.urdf"))):
    t = ET.parse(f).getroot()
    for j in t.findall("joint"):
        n, c, p = j.get("name"), j.find("child").get("link"), j.find("parent").get("link")
        if any(k in n.lower() or k in c.lower() for k in keys):
            o = j.find("origin")
            xyz = o.get("xyz") if o is not None else "0 0 0"
            rpy = o.get("rpy") if o is not None else "0 0 0"
            lim = j.find("limit")
            l = "" if lim is None else f" lim[{lim.get('lower')},{lim.get('upper')}] eff {lim.get('effort')} vel {lim.get('velocity')}"
            groups[(n, j.get("type"), p, c, xyz, rpy, l)].append(os.path.basename(f)[:-5])
for k, v in sorted(groups.items()):
    print(f"{k[0]} [{k[1]}] {k[2]} -> {k[3]}\n    xyz={k[4]}  rpy={k[5]}{k[6]}\n    in: {', '.join(v)}")
