"""Publish the registered print for RViz."""
from io import BytesIO
import math
from pathlib import Path

from PIL import Image, ImageChops
import yaml
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray, UVCoordinate


def build_markers(directory):
    with (directory / 'print_board.yaml').open() as stream:
        registration = yaml.safe_load(stream)
    resolution = registration['resolution']
    ox, oy, yaw = registration['origin']
    with Image.open(directory / 'print_board.png') as source:
        board = source.convert('RGB')
    width, height = board.size

    # The print is painted on black. Only the ink belongs over the SLAM map.
    red, green, blue = board.split()
    brightness = ImageChops.lighter(ImageChops.lighter(red, green), blue)
    board.putalpha(brightness.point(lambda value: 0 if value < 24 else 255))
    png = BytesIO()
    board.save(png, format='PNG')

    def marker(namespace, index, kind):
        result = Marker(ns=namespace, id=index, type=kind)
        result.header.frame_id = 'map'
        result.pose.position = Point(x=ox, y=oy, z=0.002)
        result.pose.orientation.z = math.sin(yaw / 2)
        result.pose.orientation.w = math.cos(yaw / 2)
        result.scale.x = result.scale.y = result.scale.z = 1.0
        return result

    paint = marker('print_board', 0, Marker.TRIANGLE_LIST)
    # Global alpha enables texture blending in Jazzy RViz. Black texels carry zero alpha.
    paint.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.94)
    paint.texture_resource = 'embedded://amode_final_print.png'
    paint.texture.format = 'png'
    paint.texture.data = png.getvalue()
    # Texture v=0 is the image top; occupancy y=0 is the board bottom.
    for u, v in ((0, 1), (1, 1), (1, 0), (0, 1), (1, 0), (0, 0)):
        paint.points.append(Point(x=u * width * resolution, y=(1 - v) * height * resolution))
        paint.uv_coordinates.append(UVCoordinate(u=float(u), v=float(v)))

    return MarkerArray(markers=[paint])


def main():
    markers = build_markers(Path(__file__).resolve().parent)
    rclpy.init()
    node = Node('final_print_markings')
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = node.create_publisher(MarkerArray, '/final_print_markings', qos)
        publisher.publish(markers)
        node.get_logger().info('Published registered G-3 print on /final_print_markings')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
