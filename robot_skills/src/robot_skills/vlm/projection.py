"""
Where a 3D box is in a camera image: the box of an entity's shape (furniture, an object without a picture of its own),
for the VLM's views (LLM_PLANNING_DISCUSSION.md 37i). Pure geometry, no ROS: the robot part gives the corners in the
camera's optical frame (x right, y down, z forward) and the camera's intrinsics.
"""

from collections import namedtuple

from .views import Box

#: A pinhole camera: focal lengths and principal point in pixels (the K matrix of sensor_msgs/CameraInfo), image size
Camera = namedtuple("Camera", ["fx", "fy", "cx", "cy", "width", "height"])

#: Corners nearer than this in front of the camera (metres) cannot be projected reliably
MIN_DEPTH = 0.1
#: A box of which less than this part is inside the image is "mostly out of view": not shown as a subject
MIN_VISIBLE_PART = 0.5


def camera_from_info(camera_info):
    """
    The Camera of a sensor_msgs/CameraInfo (its K matrix and size).

    >>> from types import SimpleNamespace
    >>> camera_from_info(SimpleNamespace(K=[500, 0, 320, 0, 500, 240, 0, 0, 1], width=640, height=480))
    Camera(fx=500, fy=500, cx=320, cy=240, width=640, height=480)
    """
    k = camera_info.K
    return Camera(k[0], k[4], k[2], k[5], camera_info.width, camera_info.height)


def box_corners(x_min, x_max, y_min, y_max, z_min, z_max):
    """
    The 8 corners of an axis-aligned 3D box.

    >>> len(box_corners(0, 1, 0, 2, 0, 3)), box_corners(0, 1, 0, 2, 0, 3)[-1]
    (8, (1, 2, 3))
    """
    return [(x, y, z) for x in (x_min, x_max) for y in (y_min, y_max) for z in (z_min, z_max)]


def project_box(corners, camera):
    """
    The box in the image that holds a 3D box seen by the camera, or None when it cannot be shown as a subject: a corner
    behind or too close to the camera (the projection would be wrong), or most of it outside the image.

    Example: a cabinet 0.6 m wide and 1.8 m high, 2 m in front of a 640 x 480 camera with focal length 500 ->
        Box(x_min=245, y_min=15, x_max=395, y_max=465)

    >>> camera = Camera(500, 500, 320, 240, 640, 480)
    >>> project_box(box_corners(-0.3, 0.3, -0.9, 0.9, 2.0, 2.4), camera)
    Box(x_min=245, y_min=15, x_max=395, y_max=465)
    >>> project_box(box_corners(-0.3, 0.3, -0.9, 0.9, -1.0, 2.0), camera) is None  # partly behind the camera
    True
    >>> project_box(box_corners(2.0, 3.0, -0.5, 0.5, 2.0, 2.5), camera) is None  # mostly right of the image
    True

    :param corners: the box's corners in the camera's optical frame (x right, y down, z forward), metres
    :param camera: Camera
    :return: views.Box clipped to the image, or None
    """
    if not corners or any(z < MIN_DEPTH for _, _, z in corners):
        return None
    us = [camera.fx * x / z + camera.cx for x, _, z in corners]
    vs = [camera.fy * y / z + camera.cy for _, y, z in corners]
    full = (min(us), min(vs), max(us), max(vs))
    clipped = (max(0.0, full[0]), max(0.0, full[1]), min(float(camera.width), full[2]),
               min(float(camera.height), full[3]))  # fmt: skip
    full_area = (full[2] - full[0]) * (full[3] - full[1])
    clipped_area = max(0.0, clipped[2] - clipped[0]) * max(0.0, clipped[3] - clipped[1])
    if full_area <= 0 or clipped_area < MIN_VISIBLE_PART * full_area:
        return None
    return Box(*(int(round(v)) for v in clipped))
