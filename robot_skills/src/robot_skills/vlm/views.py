"""
The picture a VLM is shown of a camera image: the subject cut out, with its surroundings, marked in the whole image, or
the whole image (LLM_PLANNING_DISCUSSION.md 37j).

Cutting out helps a model with small subjects; the surroundings help with what is relative to them (a door in its frame,
a person on a chair); marking keeps the whole image while the answer stays about one subject. Which view fits a use is
measured (the photo evaluation), not assumed. Small pictures are enlarged, so that the model's image encoder spends
more of its patches on the subject; a picture is never made smaller.
"""

from collections import namedtuple

import cv2

#: A box in an image, in pixels: x to the right, y down, from the minimum up to (not including) the maximum
Box = namedtuple("Box", ["x_min", "y_min", "x_max", "y_max"])

#: The subject's box with a small margin
CROP = "crop"
#: The subject's box made twice as wide and high, around the same centre
CONTEXT = "context"
#: The whole image, with the subject's box drawn on it
MARKED = "marked"
#: The whole image, no subject
WHOLE = "whole"
VIEWS = (CROP, CONTEXT, MARKED, WHOLE)

#: The colour of the box of the marked view (BGR): cyan, which no attribute's list has, so it is not taken for the
#: subject's colour
MARK_COLOUR = (255, 255, 0)
MARK_NAME = "cyan"

#: A margin around a crop, as a part of the box's size, and at least this many pixels
CROP_MARGIN = 0.1
CROP_MARGIN_PIXELS = 8
#: How much larger the context view is than the box
CONTEXT_SCALE = 2.0
#: The longest side a shown picture gets at least, in pixels (a smaller one is enlarged)
MIN_LONG_SIDE = 448
JPEG_QUALITY = 90

#: One picture for a model: the encoded image, and where in it the subject is, as a sentence for the prompt (None for
#: the whole view)
Picture = namedtuple("Picture", ["jpeg", "where"])


def make_picture(image, view, box=None, subject="the subject", min_long_side=MIN_LONG_SIDE):
    """
    The picture of one view of a camera image, encoded as JPEG, with a sentence that tells the model where the subject
    is.

    Example: make_picture(frame, CONTEXT, Box(200, 180, 240, 260), "the person") ->
        Picture(jpeg=b"\\xff\\xd8...", where="The person is in the middle of the picture.")

    :param image: the camera image, a numpy array of height x width x 3 (BGR, as cv_bridge and cv2 give it)
    :param view: CROP, CONTEXT, MARKED or WHOLE
    :param box: the subject's Box in the image; None when the image already shows only the subject (an ED measurement
        image), which allows CROP (the whole image then) and WHOLE
    :param subject: what the subject is, as the prompt names it, e.g. "the person", "the cabinet"
    :param min_long_side: a picture whose longest side is shorter is enlarged to this (0: never)
    :return: Picture
    :raises ValueError: for an unknown view, an empty image or box, or CONTEXT / MARKED without a box
    """
    if view not in VIEWS:
        raise ValueError("Unknown view {!r}; the views are {}".format(view, ", ".join(VIEWS)))
    if image is None or image.ndim != 3 or image.shape[0] == 0 or image.shape[1] == 0:
        raise ValueError("A view needs a colour image (height x width x 3)")
    if box is None and view in (CONTEXT, MARKED):
        raise ValueError("The {} view needs the subject's box".format(view))
    if box is not None:
        box = clip_box(box, image.shape[1], image.shape[0])

    if view == WHOLE:
        picture, where = image, None
    elif box is None:  # the image is the subject
        picture, where = image, "The picture shows {}.".format(subject)
    elif view == CROP:
        picture = cut(image, grow_box(box, CROP_MARGIN, CROP_MARGIN_PIXELS, image.shape[1], image.shape[0]))
        where = "The picture shows {}.".format(subject)
    elif view == CONTEXT:
        picture = cut(image, scale_box(box, CONTEXT_SCALE, image.shape[1], image.shape[0]))
        where = "{} is in the middle of the picture.".format(_capitalised(subject))
    else:  # MARKED
        picture = image.copy()
        thickness = max(2, int(round(0.005 * max(image.shape[:2]))))
        cv2.rectangle(picture, (box.x_min, box.y_min), (box.x_max - 1, box.y_max - 1), MARK_COLOUR, thickness)
        where = "{} is inside the {} box.".format(_capitalised(subject), MARK_NAME)
    return Picture(encode_jpeg(enlarge(picture, min_long_side)), where)


def clip_box(box, width, height):
    """
    The part of a box inside an image of this size, with whole pixels.

    >>> clip_box(Box(-10, 5.6, 700, 30), 640, 480)
    Box(x_min=0, y_min=6, x_max=640, y_max=30)

    :raises ValueError: when nothing of the box is inside the image
    """
    x_min, x_max = max(0, int(round(box.x_min))), min(width, int(round(box.x_max)))
    y_min, y_max = max(0, int(round(box.y_min))), min(height, int(round(box.y_max)))
    if x_max <= x_min or y_max <= y_min:
        raise ValueError("The box {} is not inside the image ({} x {})".format(tuple(box), width, height))
    return Box(x_min, y_min, x_max, y_max)


def grow_box(box, margin, min_pixels, width, height):
    """
    A box with a margin on every side (a part of its width or height, at least min_pixels), clipped to the image.

    >>> grow_box(Box(100, 100, 200, 140), 0.1, 8, 640, 480)
    Box(x_min=90, y_min=92, x_max=210, y_max=148)
    """
    dx = max(min_pixels, margin * (box.x_max - box.x_min))
    dy = max(min_pixels, margin * (box.y_max - box.y_min))
    return clip_box(Box(box.x_min - dx, box.y_min - dy, box.x_max + dx, box.y_max + dy), width, height)


def scale_box(box, scale, width, height):
    """
    A box made `scale` times as wide and high around the same centre, clipped to the image.

    >>> scale_box(Box(100, 100, 200, 140), 2.0, 640, 480)
    Box(x_min=50, y_min=80, x_max=250, y_max=160)
    """
    cx, cy = (box.x_min + box.x_max) / 2.0, (box.y_min + box.y_max) / 2.0
    half_w, half_h = scale * (box.x_max - box.x_min) / 2.0, scale * (box.y_max - box.y_min) / 2.0
    return clip_box(Box(cx - half_w, cy - half_h, cx + half_w, cy + half_h), width, height)


def cut(image, box):
    """The part of the image inside the box (a copy)"""
    return image[box.y_min : box.y_max, box.x_min : box.x_max].copy()


def enlarge(image, min_long_side):
    """The image enlarged (bicubic) so that its longest side is min_long_side; an image as long or longer as it is"""
    long_side = max(image.shape[:2])
    if not min_long_side or long_side >= min_long_side:
        return image
    factor = float(min_long_side) / long_side
    size = (max(1, int(round(image.shape[1] * factor))), max(1, int(round(image.shape[0] * factor))))
    return cv2.resize(image, size, interpolation=cv2.INTER_CUBIC)


def encode_jpeg(image):
    """The image as JPEG bytes, as llm_client takes images"""
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise ValueError("The image could not be encoded as JPEG")
    return encoded.tobytes()


def _capitalised(text):
    return text[:1].upper() + text[1:]
