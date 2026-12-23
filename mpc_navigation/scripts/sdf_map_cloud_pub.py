#!/usr/bin/env python3
"""
Lightweight SDF static geometry -> PointCloud2 publisher for 3D navigation testing.
Samples boxes, cylinders, and the arena floor from an SDF world file and publishes
a latched (TRANSIENT_LOCAL) PointCloud2 in map frame (default: /map_builder/global_map).
"""
import math
import struct
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


def parse_pose(elem):
    if elem is None or not elem.text:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    vals = [float(x) for x in elem.text.strip().split()]
    while len(vals) < 6:
        vals.append(0.0)
    return tuple(vals[:6])


def rpy_to_mat(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def compose_pose(p1, p2):
    x1, y1, z1, r1, p_1, y_1 = p1
    x2, y2, z2, r2, p_2, y_2 = p2
    R1 = rpy_to_mat(r1, p_1, y_1)
    R2 = rpy_to_mat(r2, p_2, y_2)
    tx = R1[0][0] * x2 + R1[0][1] * y2 + R1[0][2] * z2 + x1
    ty = R1[1][0] * x2 + R1[1][1] * y2 + R1[1][2] * z2 + y1
    tz = R1[2][0] * x2 + R1[2][1] * y2 + R1[2][2] * z2 + z1
    R = tuple(
        tuple(R1[i][0] * R2[0][j] + R1[i][1] * R2[1][j] + R1[i][2] * R2[2][j] for j in range(3))
        for i in range(3)
    )
    return (tx, ty, tz, R)


def apply_tf(tf_mat, x, y, z):
    tx, ty, tz, R = tf_mat
    return (
        R[0][0] * x + R[0][1] * y + R[0][2] * z + tx,
        R[1][0] * x + R[1][1] * y + R[1][2] * z + ty,
        R[2][0] * x + R[2][1] * y + R[2][2] * z + tz,
    )


def frange_inclusive(lo, hi, step):
    n = max(1, int(math.ceil((hi - lo) / max(1e-4, step))))
    return [lo + (hi - lo) * i / n for i in range(n + 1)]


def sample_box(sx, sy, sz, tf_mat, spacing):
    """Returns (top_pts, side_and_bottom_pts) so top walkable surfaces are never culled by adjacent seams."""
    hx, hy, hz = 0.5 * sx, 0.5 * sy, 0.5 * sz
    xs = frange_inclusive(-hx, hx, spacing)
    ys = frange_inclusive(-hy, hy, spacing)
    zs = frange_inclusive(-hz, hz, spacing)
    top_pts = []
    other_pts = []
    # Top face (+hz) & bottom face (-hz)
    for x in xs:
        for y in ys:
            top_pts.append(apply_tf(tf_mat, x, y, hz))
            bot = apply_tf(tf_mat, x, y, -hz)
            # Only keep bottom faces that are genuinely elevated overhangs (not sitting on ground z=0)
            if bot[2] > 0.15:
                other_pts.append(bot)
    # X side faces
    for y in ys:
        for z in zs[1:-1]:
            other_pts.append(apply_tf(tf_mat, hx, y, z))
            other_pts.append(apply_tf(tf_mat, -hx, y, z))
    # Y side faces
    for x in xs[1:-1]:
        for z in zs[1:-1]:
            other_pts.append(apply_tf(tf_mat, x, hy, z))
            other_pts.append(apply_tf(tf_mat, x, -hy, z))
    return top_pts, other_pts


def sample_cylinder(radius, length, tf_mat, spacing, out_pts):
    hl = 0.5 * length
    zs = frange_inclusive(-hl, hl, spacing)
    n_ang = max(12, int(math.ceil(2.0 * math.pi * radius / max(1e-4, spacing))))
    for k in range(n_ang):
        ang = 2.0 * math.pi * k / n_ang
        cx, cy = radius * math.cos(ang), radius * math.sin(ang)
        for z in zs:
            out_pts.append(apply_tf(tf_mat, cx, cy, z))
    # Top cap
    n_r = max(1, int(math.ceil(radius / max(1e-4, spacing))))
    for ir in range(1, n_r + 1):
        r = radius * ir / n_r
        na = max(8, int(math.ceil(2.0 * math.pi * r / max(1e-4, spacing))))
        for k in range(na):
            ang = 2.0 * math.pi * k / na
            out_pts.append(apply_tf(tf_mat, r * math.cos(ang), r * math.sin(ang), hl))


def point_inside_box(px, py, pz, box_entry, eps=0.015):
    sx, sy, sz, (tx, ty, tz, R) = box_entry
    dx, dy, dz = px - tx, py - ty, pz - tz
    # Transform world point into box local frame via R^T
    lx = R[0][0] * dx + R[1][0] * dy + R[2][0] * dz
    ly = R[0][1] * dx + R[1][1] * dy + R[2][1] * dz
    lz = R[0][2] * dx + R[1][2] * dy + R[2][2] * dz
    return (abs(lx) < 0.5 * sx - eps) and (abs(ly) < 0.5 * sy - eps) and (abs(lz) < 0.5 * sz - eps)


def sample_sdf_static_world(sdf_path, spacing=0.14):
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    world = root.find('world')
    if world is None:
        return []

    boxes = []
    cylinders = []
    for model in world.findall('model'):
        static_el = model.find('static')
        is_static = static_el is not None and static_el.text and static_el.text.strip().lower() in ('true', '1')
        if not is_static:
            continue
        m_pose = parse_pose(model.find('pose'))
        Rm = rpy_to_mat(m_pose[3], m_pose[4], m_pose[5])
        for link in model.findall('link'):
            l_pose = parse_pose(link.find('pose'))
            for col in link.findall('collision'):
                geom = col.find('geometry')
                if geom is None or geom.find('plane') is not None:
                    continue
                c_pose = parse_pose(col.find('pose'))
                lc_tf = compose_pose(l_pose, c_pose)
                tx = Rm[0][0] * lc_tf[0] + Rm[0][1] * lc_tf[1] + Rm[0][2] * lc_tf[2] + m_pose[0]
                ty = Rm[1][0] * lc_tf[0] + Rm[1][1] * lc_tf[1] + Rm[1][2] * lc_tf[2] + m_pose[1]
                tz = Rm[2][0] * lc_tf[0] + Rm[2][1] * lc_tf[1] + Rm[2][2] * lc_tf[2] + m_pose[2]
                R_tot = tuple(
                    tuple(Rm[i][0] * lc_tf[3][0][j] + Rm[i][1] * lc_tf[3][1][j] + Rm[i][2] * lc_tf[3][2][j] for j in range(3))
                    for i in range(3)
                )
                tf_mat = (tx, ty, tz, R_tot)

                box = geom.find('box')
                if box is not None and box.find('size') is not None:
                    sx, sy, sz = [float(v) for v in box.find('size').text.strip().split()[:3]]
                    boxes.append((sx, sy, sz, tf_mat))
                    continue
                cyl = geom.find('cylinder')
                if cyl is not None:
                    r = float(cyl.find('radius').text.strip())
                    l = float(cyl.find('length').text.strip())
                    cylinders.append((r, l, tf_mat))

    pts = []
    # Sample boxes while filtering out underground points (z < -0.01) and buried interior seam faces
    for bi, box_entry in enumerate(boxes):
        sx, sy, sz, tf_mat = box_entry
        top_pts, other_pts = sample_box(sx, sy, sz, tf_mat, spacing)
        for px, py, pz in top_pts:
            if pz < -0.01:
                continue
            buried = False
            for bj, other_box in enumerate(boxes):
                if bj == bi:
                    continue
                if point_inside_box(px, py, pz, other_box, eps=0.02):
                    buried = True
                    break
            if not buried:
                pts.append((px, py, pz))
        for px, py, pz in other_pts:
            if pz < 0.02:
                continue
            buried = False
            for bj, other_box in enumerate(boxes):
                if bj == bi:
                    continue
                # Slightly generous tolerance (-0.04m) to cleanly cull vertical seam faces where ramps meet decks
                if point_inside_box(px, py, pz, other_box, eps=-0.04):
                    buried = True
                    break
            if not buried:
                pts.append((px, py, pz))

    for r, l, tf_mat in cylinders:
        raw = []
        sample_cylinder(r, l, tf_mat, spacing, raw)
        for px, py, pz in raw:
            if pz >= -0.01:
                pts.append((px, py, pz))

    # Sample exposed ground floor (z = 0.0) ONLY where no solid block covers the ground
    if pts:
        min_x = min(p[0] for p in pts)
        max_x = max(p[0] for p in pts)
        min_y = min(p[1] for p in pts)
        max_y = max(p[1] for p in pts)
        floor_step = min(spacing, 0.09)
        for x in frange_inclusive(min_x, max_x, floor_step):
            for y in frange_inclusive(min_y, max_y, floor_step):
                covered = False
                for box_entry in boxes:
                    if point_inside_box(x, y, 0.03, box_entry, eps=-0.03):
                        covered = True
                        break
                if not covered:
                    pts.append((x, y, 0.0))
    return pts


class SdfMapCloudPublisher(Node):
    def __init__(self):
        super().__init__('sdf_map_cloud_pub')
        self.declare_parameter('world_file', '')
        self.declare_parameter('topic', '/map_builder/global_map')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('spacing', 0.14)

        world_file = self.get_parameter('world_file').get_parameter_value().string_value
        topic = self.get_parameter('topic').get_parameter_value().string_value
        frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        spacing = self.get_parameter('spacing').get_parameter_value().double_value

        if not world_file:
            self.get_logger().error('world_file parameter is empty.')
            return

        pts = sample_sdf_static_world(world_file, spacing)
        self.get_logger().info(f'Sampled {len(pts)} static 3D map points from {world_file} -> {topic}')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(PointCloud2, topic, qos)
        self.msg = self._build_cloud(pts, frame_id)
        self.pub.publish(self.msg)
        # Re-publish periodically at low rate (0.2 Hz) as an extra safety net for late non-latched subscribers
        self.timer = self.create_timer(5.0, self._republish)

    def _build_cloud(self, pts, frame_id):
        msg = PointCloud2()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 1
        msg.width = len(pts)
        msg.is_dense = True
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(pts)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        buf = bytearray(12 * len(pts))
        pack = struct.pack_into
        for i, (x, y, z) in enumerate(pts):
            pack('<fff', buf, i * 12, x, y, z)
        msg.data = bytes(buf)
        return msg

    def _republish(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main():
    rclpy.init()
    node = SdfMapCloudPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
