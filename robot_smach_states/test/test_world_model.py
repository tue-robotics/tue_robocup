import unittest
import PyKDL as kdl
import rospy

from ed_sensor_integration_msgs.srv import UpdateResponse
from ed.entity import Entity
from ed.shape import RightPrism, Shape
from ed.volume import BoxVolume

from robot_skills import Mockbot
from robot_skills.classification_result import ClassificationResult
from robot_smach_states.world_model.world_model import SegmentObjects, look_at_segmentation_area
import robot_smach_states.util.designators as ds


# noinspection PyAbstractClass
class MockDesignator(ds.EntityByIdDesignator):
    def resolve(self):
        return Entity(
            identifier="foo",
            object_type=None,
            frame_id="map",
            pose=kdl.Frame(),
            shape=None,
            volumes={"on_top_of": BoxVolume(
                kdl.Vector(-1.0, -1.0, -1.0),
                kdl.Vector(1.0, 1.0, 1.0),
            )},
            super_types=[],
            last_update_time=rospy.Time(),
        )


class TestSegmentObjects(unittest.TestCase):
    def setUp(self):
        self.robot = Mockbot()
        self.storage_designator = ds.VariableDesignator([], resolve_type=[ClassificationResult])

    def test_non_writeable(self):
        """
        Check for non-writeable designator
        """
        with self.assertRaises(TypeError):
            SegmentObjects(
                robot=self.robot,
                segmented_entity_ids_designator=self.storage_designator,
                entity_to_inspect_designator=MockDesignator(self.robot, "foo"),
            )

    def test_happy_flow_no_object(self):
        """
        Check happy flow: no objects
        """
        state = SegmentObjects(
            robot=self.robot,
            segmented_entity_ids_designator=self.storage_designator.writeable,
            entity_to_inspect_designator=MockDesignator(self.robot, "foo"),
        )
        self.assertEqual(state.execute(), "done", "SegmentObjects did not return 'done'")

    def test_happy_flow_with_objects(self):
        """
        Check happy flow: return object and check if it has been written
        """
        def _update_kinect(*args, **kwargs):
            return UpdateResponse(new_ids=["foobar"])
        self.robot.ed.update_kinect = _update_kinect

        # _entities is a copy; get_entity reads the dynamic entities
        self.robot.ed._dynamic_entities["foobar"] = Entity(
            identifier="foobar",
            object_type="bar",
            frame_id="map",
            pose=kdl.Frame(),
            shape=None,
            volumes={},
            super_types=[],
            last_update_time=rospy.Time(),
            existence_probability=0.42,
        )

        state = SegmentObjects(
            robot=self.robot,
            segmented_entity_ids_designator=self.storage_designator.writeable,
            entity_to_inspect_designator=MockDesignator(self.robot, "foo"),
        )
        self.assertEqual(state.execute(), "done", "SegmentObjects did not return 'done'")
        self.assertEqual(self.storage_designator._current[0].uuid, "foobar")
        self.assertAlmostEqual(self.storage_designator._current[0].probability, 0.42)

    def test_a_segmentation_that_fails_is_done_without_objects(self):
        """Pinned before area 10: every Inspect user relies on 'done' and an empty list when ED could not segment"""
        self.robot.ed.update_kinect = lambda *args, **kwargs: UpdateResponse(error_msg="Could not get image")
        self.storage_designator.writeable.write([ClassificationResult("old", "apple", 1.0, {})])
        state = SegmentObjects(
            robot=self.robot,
            segmented_entity_ids_designator=self.storage_designator.writeable,
            entity_to_inspect_designator=MockDesignator(self.robot, "foo"),
        )
        self.assertEqual("done", state.execute())
        self.assertEqual([], self.storage_designator.resolve())

    def test_what_failed_in_the_perception_is_written_when_asked(self):
        failure = ds.VariableDesignator("old", resolve_type=str)
        state = SegmentObjects(
            robot=self.robot,
            segmented_entity_ids_designator=self.storage_designator.writeable,
            entity_to_inspect_designator=MockDesignator(self.robot, "foo"),
            perception_failure_designator=failure.writeable,
        )
        self.robot.ed.update_kinect = lambda *args, **kwargs: UpdateResponse(
            error_msg="Could not get image", error_code=UpdateResponse.PERCEPTION_FAILED
        )
        self.assertEqual("done", state.execute())
        self.assertEqual("Could not get image", failure.resolve())
        self.robot.ed.update_kinect = lambda *args, **kwargs: UpdateResponse()
        state.execute()
        self.assertEqual("", failure.resolve())  # it looked

    def test_a_request_error_is_no_perception_failure(self):
        failure = ds.VariableDesignator("old", resolve_type=str)
        state = SegmentObjects(
            robot=self.robot,
            segmented_entity_ids_designator=self.storage_designator.writeable,
            entity_to_inspect_designator=MockDesignator(self.robot, "foo"),
            perception_failure_designator=failure.writeable,
        )
        self.robot.ed.update_kinect = lambda *args, **kwargs: UpdateResponse(
            error_msg="No area 'on_top_of' for entity 'foo'.", error_code=UpdateResponse.INVALID_REQUEST
        )
        self.assertEqual("done", state.execute())
        self.assertEqual("", failure.resolve())

    @unittest.skip("test_overwrite: is not (yet) implemented correctly in SegmentObjects")
    def test_overwrite(self):
        """
        Checks if a writeable designator is actually cleared if nothing new is there
        """
        storage_designator = self.storage_designator.writeable
        storage_designator._current = [None]
        state = SegmentObjects(
            robot=self.robot,
            segmented_entity_ids_designator=storage_designator,
            entity_to_inspect_designator=MockDesignator(self.robot, "foo"),
        )
        self.assertEqual(state.execute(), "done", "SegmentObjects did not return 'done'")
        self.assertEqual(
            len(storage_designator._current),
            0,
            "Writeable designator was not written to empty when nothing was detected"
        )


class TestLookAtSegmentationArea(unittest.TestCase):
    """How look_at_segmentation_area aims the head (pinned before P4f reuses it for the facts)"""

    def setUp(self):
        self.robot = Mockbot()
        shelf = BoxVolume(kdl.Vector(0.2, -0.4, 0.8), kdl.Vector(0.6, 0.4, 1.2))
        pose = kdl.Frame(kdl.Rotation.RPY(0, 0, 1.5708), kdl.Vector(2, 1, 0))  # turned a quarter to the left
        hull = [kdl.Vector(-0.3, -0.2, 0), kdl.Vector(0.3, -0.2, 0), kdl.Vector(0.3, 0.2, 0)]
        self.cabinet = Entity("cabinet", "cabinet", "map", pose, RightPrism(hull, 0.0, 1.5), {"shelf": shelf}, [],
                              rospy.Time(5))

    def looked_at(self):
        """Where the head was last aimed: [x, y, z], the frame, and the call's keyword arguments"""
        (point,), kwargs = self.robot.head.look_at_point.call_args
        xyz = [round(v, 3) for v in (point.vector.x(), point.vector.y(), point.vector.z())]
        return xyz, point.header.frame_id, kwargs

    def test_a_volume_is_looked_at_in_the_middle_of_its_bottom(self):
        look_at_segmentation_area(self.robot, self.cabinet, "shelf")
        self.assertEqual(([2.0, 1.4, 0.8], "map", {"timeout": 0}), self.looked_at())
        self.robot.head.wait_for_motion_done.assert_called_once_with()

    def test_without_a_volume_the_top_above_the_entity_origin(self):
        look_at_segmentation_area(self.robot, self.cabinet)
        self.assertEqual(([2.0, 1.0, 1.5], "map", {"timeout": 0}), self.looked_at())
        self.robot.head.wait_for_motion_done.assert_called_once_with()

    def test_an_unknown_volume_is_the_top(self):
        look_at_segmentation_area(self.robot, self.cabinet, "drawer")
        self.assertEqual([2.0, 1.0, 1.5], self.looked_at()[0])

    def test_any_height_of_the_entity(self):
        look_at_segmentation_area(self.robot, self.cabinet, height=0.5)  # the facts: the middle (P4f)
        self.assertEqual([2.0, 1.0, 0.75], self.looked_at()[0])

    def test_an_entity_without_a_shape_is_looked_at_at_its_origin(self):
        room = Entity("kitchen", "room", "map", kdl.Frame(kdl.Vector(5, 3, 0)), Shape(), {}, [], rospy.Time(5))
        look_at_segmentation_area(self.robot, room)  # it raised NotImplementedError on the empty shape
        self.assertEqual([5.0, 3.0, 0.0], self.looked_at()[0])


if __name__ == '__main__':
    unittest.main()
