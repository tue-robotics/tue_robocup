"""
Where a 3D box is in a camera image: the box of an entity's shape (furniture, an object without a picture of its own),
for the VLM's views (LLM_PLANNING_DISCUSSION.md 37i). The projection is ROS's image_geometry.PinholeCameraModel; this
module adds the box's corners and when a box can be shown as a subject.
"""

from image_geometry import PinholeCameraModel

from .views import region

#: Corners nearer than this in front of the camera (metres) cannot be projected reliably
MIN_DEPTH = 0.1
#: A box of which less than this part is inside the image is "mostly out of view": not shown as a subject
MIN_VISIBLE_PART = 0.5


def box_corners(x_min, x_max, y_min, y_max, z_min, z_max):
    """
    The 8 corners of an axis-aligned 3D box.

    >>> len(box_corners(0, 1, 0, 2, 0, 3)), box_corners(0, 1, 0, 2, 0, 3)[-1]
    (8, (1, 2, 3))
    """
    return [(x, y, z) for x in (x_min, x_max) for y in (y_min, y_max) for z in (z_min, z_max)]


def project_box(corners, camera_info):
    """
    The region in the image that holds a 3D box seen by the camera, or None when it cannot be shown as a subject: a
    corner behind or too close to the camera (the projection would be wrong), most of it outside the image, or nothing
    left of it in whole pixels.

    Example: a cabinet 0.6 m wide and 1.8 m high, 2 m in front of a 640 x 480 camera with focal length 500 -> the
    region at (245, 15), 150 x 450

    >>> from sensor_msgs.msg import CameraInfo
    >>> camera = CameraInfo(width=640, height=480, P=[500, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0])
    >>> r = project_box(box_corners(-0.3, 0.3, -0.9, 0.9, 2.0, 2.4), camera)
    >>> r.x_offset, r.y_offset, r.width, r.height
    (245, 15, 150, 450)
    >>> project_box(box_corners(-0.3, 0.3, -0.9, 0.9, -1.0, 2.0), camera) is None  # partly behind the camera
    True
    >>> project_box(box_corners(2.0, 3.0, -0.5, 0.5, 2.0, 2.5), camera) is None  # mostly right of the image
    True

    :param corners: the box's corners in the camera's optical frame (x right, y down, z forward), metres
    :param camera_info: sensor_msgs/CameraInfo of the image (its P matrix projects onto the rectified image)
    :return: sensor_msgs/RegionOfInterest inside the image, or None
    """
    if not corners or any(z < MIN_DEPTH for _, _, z in corners):
        return None
    camera = PinholeCameraModel()
    camera.fromCameraInfo(camera_info)
    us, vs = zip(*(camera.project3dToPixel(corner) for corner in corners))
    full = (min(us), min(vs), max(us), max(vs))
    clipped = (max(0.0, full[0]), max(0.0, full[1]), min(float(camera_info.width), full[2]),
               min(float(camera_info.height), full[3]))  # fmt: skip
    full_area = (full[2] - full[0]) * (full[3] - full[1])
    clipped_area = max(0.0, clipped[2] - clipped[0]) * max(0.0, clipped[3] - clipped[1])
    if full_area <= 0 or clipped_area < MIN_VISIBLE_PART * full_area:
        return None
    shown = region(*clipped)
    return shown if shown.width and shown.height else None
