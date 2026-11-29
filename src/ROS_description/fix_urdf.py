import os, re, shutil
import xml.etree.ElementTree as ET
import numpy as np

PKG = os.path.dirname(os.path.abspath(__file__))
XACRO = os.path.join(PKG, 'urdf', 'ROS.xacro')
MESH_DIR = os.path.join(PKG, 'meshes')
RVIZ = os.path.join(PKG, 'config', 'display.rviz')
WHEEL_JOINTS = ['left_wheel_joint', 'right_wheel_joint']

shutil.copy(XACRO, XACRO + '.bak')
text = open(XACRO).read()
for prefix, uri in re.findall(r'xmlns:(\w+)="([^"]+)"', text):
    ET.register_namespace(prefix, uri)
tree = ET.parse(XACRO)
robot = tree.getroot()

def vec(s):
    return np.array([float(x) for x in s.split()])

def fmt(v):
    return ' '.join('%.6f' % x for x in v)

def read_stl(path):
    data = open(path, 'rb').read()
    n = int(np.frombuffer(data[80:84], dtype='<u4')[0])
    if len(data) == 84 + 50 * n:
        dt = np.dtype([('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('a', '<u2')])
        arr = np.frombuffer(data, dtype=dt, count=n, offset=84)['v']
        return arr.reshape(-1, 3).astype(float)
    txt = data.decode('ascii', 'ignore')
    return np.array([[float(x) for x in m] for m in
                     re.findall(r'vertex\s+(\S+)\s+(\S+)\s+(\S+)', txt)])

links = {l.get('name'): l for l in robot.findall('link')}
joints = {j.get('name'): j for j in robot.findall('joint')}

def mesh_bounds(link):
    mesh = link.find('visual/geometry/mesh')
    if mesh is None:
        return None
    path = os.path.join(MESH_DIR, os.path.basename(mesh.get('filename')))
    pts = read_stl(path) * vec(mesh.get('scale', '1 1 1'))
    return pts.min(axis=0), pts.max(axis=0)

def world_J(name):
    o = links[name].find('visual/origin')
    return -vec(o.get('xyz')) if o is not None else np.zeros(3)

# ---- 1. fix wheel pivots ----
for jn in WHEEL_JOINTS:
    j = joints.get(jn)
    if j is None:
        print('joint not found:', jn)
        continue
    parent = j.find('parent').get('link')
    child = j.find('child').get('link')
    lo, hi = mesh_bounds(links[child])
    center = (lo + hi) / 2.0
    size = hi - lo
    J_old = world_J(child)
    J_parent = world_J(parent)
    old = j.find('origin').get('xyz')
    j.find('origin').set('xyz', fmt(center - J_parent))
    for tag in ('visual', 'collision'):
        o = links[child].find(tag + '/origin')
        if o is not None:
            o.set('xyz', fmt(-center))
    io = links[child].find('inertial/origin')
    if io is not None:
        io.set('xyz', fmt(vec(io.get('xyz')) - (center - J_old)))
    thin = ['x', 'y', 'z'][int(np.argmin(size))]
    print('%s: origin %s -> %s' % (jn, old, fmt(center - J_parent)))
    print('   axis in file: %s | wheel is thinnest along: %s' % (j.find('axis').get('xyz'), thin))

# ---- 2. add base_footprint on the ground ----
zmin = min(b[0][2] for b in (mesh_bounds(l) for l in links.values()) if b is not None)
h = -zmin
if 'base_footprint' not in links:
    fp = ET.Element('link', name='base_footprint')
    jt = ET.Element('joint', name='base_footprint_joint', type='fixed')
    ET.SubElement(jt, 'origin', xyz='0 0 %.6f' % h, rpy='0 0 0')
    ET.SubElement(jt, 'parent', link='base_footprint')
    ET.SubElement(jt, 'child', link='base_link')
    idx = list(robot).index(links['base_link'])
    robot.insert(idx, fp)
    robot.insert(idx + 1, jt)
    print('base_footprint added, base_link is %.4f m above the ground' % h)

ET.indent(tree, space='  ')
tree.write(XACRO, encoding='utf-8', xml_declaration=True)

# ---- 3. RViz fixed frame ----
if os.path.exists(RVIZ):
    s = open(RVIZ).read()
    s = re.sub(r'(Fixed Frame:\s*)base_link\b', r'\1base_footprint', s)
    open(RVIZ, 'w').write(s)
    print('RViz fixed frame set to base_footprint')

print('Done. Backup saved as ROS.xacro.bak')
