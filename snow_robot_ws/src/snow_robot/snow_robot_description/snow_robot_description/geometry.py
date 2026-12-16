"""Fixed sensor geometry shared by processing nodes and the URDF publisher."""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

IDENTITY = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))

def vector(values):
    result = tuple(float(v) for v in values)
    if len(result) != 3 or not all(math.isfinite(v) for v in result):
        raise ValueError('Expected three finite coordinates')
    return result

def matvec(matrix, values):
    return tuple(sum(a*b for a, b in zip(row, values)) for row in matrix)

def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2],
            a[0]*b[1]-a[1]*b[0])

def rotation_rpy(rpy):
    r, p, y = vector(rpy)
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                             math.sin(p), math.cos(y), math.sin(y))
    return ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
            (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
            (-sp, cp*sr, cp*cr))

@dataclass(frozen=True)
class FixedTransform:
    translation: tuple = (0., 0., 0.)
    rotation: tuple = IDENTITY

    def then(self, child):
        moved = matvec(self.rotation, child.translation)
        rotation = tuple(tuple(sum(self.rotation[i][k]*child.rotation[k][j]
                                   for k in range(3)) for j in range(3))
                         for i in range(3))
        return FixedTransform(tuple(a+b for a, b in zip(self.translation, moved)),
                              rotation)

def fixed_transform(path, parent, child):
    """Return child pose in parent; reject disconnected or moving joints."""
    doc = ET.parse(path).getroot()
    links = {link.attrib['name'] for link in doc.findall('link')}
    if parent not in links or child not in links:
        raise ValueError('Unknown frame: %s or %s' % (parent, child))
    joints = {}
    for joint in doc.findall('joint'):
        name = joint.find('child').attrib['link']
        if name in joints:
            raise ValueError('Multiple parents for frame '+name)
        joints[name] = joint
    chain, seen, current = [], set(), child
    while current != parent:
        if current in seen or current not in joints:
            raise ValueError('No fixed chain from %s to %s' % (parent, child))
        seen.add(current)
        joint = joints[current]
        if joint.attrib['type'] != 'fixed':
            raise ValueError('Sensor chain contains a moving joint')
        origin = joint.find('origin')
        xyz = vector((origin.attrib.get('xyz', '0 0 0') if origin is not None
                      else '0 0 0').split())
        rpy = vector((origin.attrib.get('rpy', '0 0 0') if origin is not None
                      else '0 0 0').split())
        chain.append(FixedTransform(xyz, rotation_rpy(rpy)))
        current = joint.find('parent').attrib['link']
    result = FixedTransform()
    for transform in reversed(chain):
        result = result.then(transform)
    return result
