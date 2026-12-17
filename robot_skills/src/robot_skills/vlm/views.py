"""
The picture a VLM is shown of a camera image (LLM_PLANNING_DISCUSSION.md 37j). The subject's place in the image is a
sensor_msgs/RegionOfInterest, as everywhere in the robot's perception.

The views; which one fits a use is measured with the photo evaluation (vlm-evaluation.md), not assumed. The numbers
are describe's accuracy and check's balanced accuracy on our photos at the robot's resolution, for the robot's model
(Qwen3.5-4B) and Claude, measured 2026-12-03 with check asking statements. The rerun with questions (P4f area 11,
2026-12-12) gave the 4B describe 0.87 with CROP and check 0.95-0.96 in every view (vlm-evaluation.md):

- CROP: the subject's region with a small margin. The model's image encoder spends its patches on the subject:
  describe's view, the best for describe (describe 0.83, check 0.95; Claude 0.97, 0.99).
- CONTEXT: the subject's region made larger around the same centre, so the model also sees what is around it (a door
  in its frame, a person on a chair): check's view for one subject (describe 0.75, check 0.95; Claude 0.97, 1.00).
- MARKED: the whole image with a box drawn around the subject: everything stays visible, the answer is about one
  subject (describe 0.75, check 0.94; Claude 0.97, 0.98).
- WHOLE: the whole image, no subject: for a question about the scene, "is there a cup on the table?" (check 0.90;
  Claude 0.99).

A cut that reaches past the image is padded black, so the subject stays where the sentence says. A small picture is
enlarged, never made smaller. The margins, sizes, colours and sentences are the robot's configuration
(config.VlmConfig, from the bringup).
"""

from collections import namedtuple

import cv2
from llm_client import render_prompt
from sensor_msgs.msg import RegionOfInterest

CROP = "crop"
CONTEXT = "context"
MARKED = "marked"
WHOLE = "whole"
VIEWS = (CROP, CONTEXT, MARKED, WHOLE)
#: The views that show a subject, so have a sentence that says where it is
SUBJECT_VIEWS = (CROP, CONTEXT, MARKED)

#: How CROP and CONTEXT cut the image around the subject's region: (how many times as wide and high, at least how
#: many pixels more on every side), from the configuration
_CUTS = {
    CROP: lambda config: (1 + 2 * config.crop_margin, config.crop_margin_pixels),
    CONTEXT: lambda config: (config.context_scale, 0),
}

#: One picture for a model: the encoded image, and where in it the subject is, as a sentence for the prompt (None for
#: the whole view)
Picture = namedtuple("Picture", ["jpeg", "where"])


def region(x_min, y_min, x_max, y_max):
    """
    The RegionOfInterest between two corners, in whole pixels (x to the right, y down; the maximum not included).

    >>> r = region(10.4, 20, 50, 60.6); (r.x_offset, r.y_offset, r.width, r.height)
    (10, 20, 40, 41)
    """
    x_min, y_min, x_max, y_max = (int(round(v)) for v in (x_min, y_min, x_max, y_max))
    return RegionOfInterest(x_offset=x_min, y_offset=y_min, width=max(0, x_max - x_min), height=max(0, y_max - y_min))


def make_picture(config, image, view, subject_region=None, subject=None):
    """
    The picture of one view of a camera image, encoded as JPEG, with a sentence that tells the model where the subject
    is.

    Example: make_picture(config, frame, CONTEXT, region(200, 180, 240, 260), "the person") ->
        Picture(jpeg=b"\\\\xff\\\\xd8...", where="The person is in the middle of the picture.")

    :param config: config.VlmConfig: the margins, the sentences, the picture size and quality
    :param image: the camera image, a numpy array of height x width x 3 (BGR, as cv_bridge and cv2 give it)
    :param view: CROP, CONTEXT, MARKED or WHOLE
    :param subject_region: the subject's RegionOfInterest in the image; None when the image already shows only the
        subject (an ED measurement image), which allows CROP (the whole image then) and WHOLE
    :param subject: what the subject is, as the prompt names it, e.g. "the person", "the cabinet"; needed for every view
        but WHOLE
    :return: Picture
    :raises ValueError: for an unknown view, an empty image, a region outside the image, CONTEXT / MARKED without a
        region, or a view of a subject without its name
    """
    if view not in VIEWS:
        raise ValueError("Unknown view {!r}; the views are {}".format(view, ", ".join(VIEWS)))
    if image is None or image.ndim != 3 or image.shape[0] == 0 or image.shape[1] == 0:
        raise ValueError("A view needs a colour image (height x width x 3)")
    if subject_region is None and view in (CONTEXT, MARKED):
        raise ValueError("The {} view needs the subject's region".format(view))
    if view != WHOLE and not subject:
        raise ValueError("The {} view needs the subject's name".format(view))
    if subject_region is not None:
        subject_region = clip_region(subject_region, image.shape[1], image.shape[0])

    if view == WHOLE or subject_region is None:
        picture = image
    elif view == MARKED:
        picture = _marked(image, subject_region, config.mark_colour)
    else:
        picture = cut_around(image, subject_region, *_CUTS[view](config))
    where = None
    if view != WHOLE:
        values = {"subject": subject, "Subject": subject[:1].upper() + subject[1:], "mark_name": config.mark_name}
        where = render_prompt(config.where[CROP if subject_region is None else view], values)
    return Picture(encode_jpeg(enlarge(picture, config.min_long_side), config.jpeg_quality), where)


def too_small(config, image, subject_region=None):
    """
    Why the subject is too small for the model to see anything, or None when it is large enough
    (config.min_subject_side, the shorter side of its region or of the image that is the subject).

    >>> from types import SimpleNamespace
    >>> import numpy as np
    >>> too_small(SimpleNamespace(min_subject_side=16), np.zeros((480, 640, 3)), region(10, 10, 20, 90))
    'the subject is 10 pixels across, less than 16'
    """
    side = min(subject_region.width, subject_region.height) if subject_region else min(image.shape[:2])
    if side < config.min_subject_side:
        return "the subject is {} pixels across, less than {}".format(side, config.min_subject_side)
    return None


def clip_region(subject_region, width, height):
    """
    The part of a region inside an image of this size.

    >>> r = clip_region(region(600, 5, 700, 30), 640, 480); (r.x_offset, r.y_offset, r.width, r.height)
    (600, 5, 40, 25)

    :raises ValueError: when nothing of the region is inside the image
    """
    x_min, y_min = subject_region.x_offset, subject_region.y_offset
    x_max, y_max = min(width, x_min + subject_region.width), min(height, y_min + subject_region.height)
    clipped = region(max(0, x_min), max(0, y_min), x_max, y_max)
    if clipped.width == 0 or clipped.height == 0:
        raise ValueError("The region {} is not inside the image ({} x {})".format(
            (x_min, y_min, subject_region.width, subject_region.height), width, height))  # fmt: skip
    return clipped


def cut_around(image, subject_region, scale, min_margin):
    """
    The part of the image around a region: `scale` times as wide and high, at least `min_margin` pixels more on every
    side, around the same centre; padded black where it reaches past the image, so that the region stays in the middle.

    >>> import numpy as np
    >>> cut_around(np.zeros((480, 640, 3), np.uint8), region(0, 100, 80, 300), 2.0, 0).shape  # at the left edge
    (400, 160, 3)
    """
    centre_x = subject_region.x_offset + subject_region.width / 2.0
    centre_y = subject_region.y_offset + subject_region.height / 2.0
    half_w = max(scale * subject_region.width / 2.0, subject_region.width / 2.0 + min_margin)
    half_h = max(scale * subject_region.height / 2.0, subject_region.height / 2.0 + min_margin)
    x_min, x_max = int(round(centre_x - half_w)), int(round(centre_x + half_w))
    y_min, y_max = int(round(centre_y - half_h)), int(round(centre_y + half_h))
    height, width = image.shape[:2]
    inside = image[max(0, y_min) : min(height, y_max), max(0, x_min) : min(width, x_max)]
    return cv2.copyMakeBorder(inside, max(0, -y_min), max(0, y_max - height), max(0, -x_min), max(0, x_max - width),
                              cv2.BORDER_CONSTANT, value=0)  # fmt: skip


def enlarge(image, min_long_side):
    """The image enlarged (bicubic) so that its longest side is min_long_side; an image as long or longer as it is"""
    long_side = max(image.shape[:2])
    if not min_long_side or long_side >= min_long_side:
        return image
    factor = float(min_long_side) / long_side
    size = (max(1, int(round(image.shape[1] * factor))), max(1, int(round(image.shape[0] * factor))))
    return cv2.resize(image, size, interpolation=cv2.INTER_CUBIC)


def encode_jpeg(image, quality):
    """The image as JPEG bytes of this quality (0-100), as llm_client takes images"""
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("The image could not be encoded as JPEG")
    return encoded.tobytes()


def _marked(image, subject_region, colour):
    """The whole image with a box in this colour (BGR) around the region"""
    marked = image.copy()
    thickness = max(2, int(round(0.005 * max(image.shape[:2]))))
    x_min, y_min = subject_region.x_offset, subject_region.y_offset
    x_max, y_max = x_min + subject_region.width - 1, y_min + subject_region.height - 1
    cv2.rectangle(marked, (x_min, y_min), (x_max, y_max), colour, thickness)
    return marked
