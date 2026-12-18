import xml.etree.ElementTree as ET, sys
src, dst, dz = sys.argv[1], sys.argv[2], float(sys.argv[3])
tree = ET.parse(src); root = tree.getroot()
base = root.find("worldbody/body[@name='base_link']")
def shift(el, attr="pos"):
    x, y, z = map(float, el.get(attr, "0 0 0").split())
    el.set(attr, f"{x:g} {y:g} {z - dz:g}")
for el in base:
    if el.tag in ("body", "geom", "site", "inertial", "camera", "light"):
        shift(el)
tree.write(dst, encoding="unicode")
