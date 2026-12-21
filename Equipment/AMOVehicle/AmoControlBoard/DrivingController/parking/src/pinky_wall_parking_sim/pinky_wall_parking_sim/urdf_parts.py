"""src/pinky_wall_parking_sim/pinky_wall_parking_sim/urdf_parts.py - 핑키 URDF -> SDF 조각

역할: URDF 원점 -> 변환 행렬 (matrix, origin_of), 행렬 -> SDF pose (sdf_pose), 핑키 link 모양 모으기
      (pinky_links), SDF 모양 추가 (add_geometry). 세워 둔 핑키 모형을 만들 때 씀. (scene_world.py 에서
      나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import xml.etree.ElementTree as ET  # SDF, URDF (XML)

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 변환 행렬
from scipy.spatial.transform import Rotation  # rpy <-> 행렬


def matrix(xyz, rpy):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()  # URDF rpy = 고정축 x, y, z
    m[:3, 3] = xyz
    return m


def origin_of(element):
    o = element.find('origin') if element is not None else None
    xyz = [
        float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()
    ]
    rpy = [
        float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()
    ]
    return matrix(xyz, rpy)


def sdf_pose(m):
    rpy = Rotation.from_matrix(m[:3, :3]).as_euler('xyz')
    return ' '.join(f'{v:.6f}' for v in (*m[:3, 3], *rpy))


# ==================================================================================
# 핑키 URDF -> 링크별 (이름, base_footprint 기준 변환, visual / collision 목록)
# ==================================================================================
def pinky_links(urdf_xml, root='base_footprint'):
    """모든 관절을 각도 0 으로 두고 root 기준 링크 변환을 구함. 반환: [(이름, 4x4, link 요소)]."""
    robot = ET.fromstring(urdf_xml)
    links = {link.get('name'): link for link in robot.findall('link')}
    children = {}
    for joint in robot.findall('joint'):
        children.setdefault(joint.find('parent').get('link'), []).append(
            (joint.find('child').get('link'), origin_of(joint))
        )
    out, stack = [], [(root, np.eye(4))]
    while stack:
        name, m = stack.pop()
        out.append((name, m, links[name]))
        stack += [(child, m @ o) for child, o in children.get(name, [])]
    return out


def add_geometry(parent, tag, element):
    """URDF visual / collision -> SDF visual / collision (mesh, box, cylinder,
    sphere).
    """
    geom = element.find('geometry')[0]
    node = ET.SubElement(parent, tag, name=f'{tag}_{len(parent.findall(tag))}')
    ET.SubElement(node, 'pose').text = sdf_pose(origin_of(element))
    shape = ET.SubElement(ET.SubElement(node, 'geometry'), geom.tag)
    if geom.tag == 'mesh':
        ET.SubElement(shape, 'uri').text = geom.get('filename')
        ET.SubElement(shape, 'scale').text = geom.get('scale', '1 1 1')
    elif geom.tag == 'box':
        ET.SubElement(shape, 'size').text = geom.get('size')
    elif geom.tag == 'cylinder':
        ET.SubElement(shape, 'radius').text = geom.get('radius')
        ET.SubElement(shape, 'length').text = geom.get('length')
    elif geom.tag == 'sphere':
        ET.SubElement(shape, 'radius').text = geom.get('radius')
