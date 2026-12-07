#!/usr/bin/env python3
"""Add the table and the object to the MoveIt planning scene.

Mirrors the static Gazebo world (worlds/pick_place.sdf) as collision objects so
MoveIt plans around them. Geometry comes from config/scene.yaml. Uses the
/apply_planning_scene service, so it waits until move_group is up and the
objects are guaranteed to be applied (no topic race).
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive


def make_pose(xyz):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in xyz)
    p.orientation.w = 1.0
    return p


class SceneLoader(Node):
    def __init__(self):
        super().__init__('add_planning_scene')
        for name, default in [
            ('frame_id', 'world'),
            ('table.size', [0.6, 0.8, 0.04]),
            ('table.position', [0.55, 0.0, -0.02]),
            ('object.id', 'pick_cylinder'),
            ('object.radius', 0.025),
            ('object.height', 0.10),
            ('object.position', [0.5, 0.0, 0.052]),
        ]:
            self.declare_parameter(name, default)
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def p(self, name):
        return self.get_parameter(name).value

    def build_scene(self):
        frame = self.p('frame_id')

        table = CollisionObject()
        table.header.frame_id = frame
        table.id = 'table'
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in self.p('table.size')])
        table.pose = make_pose(self.p('table.position'))
        table.primitives.append(box)
        table.primitive_poses.append(make_pose([0, 0, 0]))
        table.operation = CollisionObject.ADD

        obj = CollisionObject()
        obj.header.frame_id = frame
        obj.id = self.p('object.id')
        # SolidPrimitive CYLINDER dimensions: [height, radius]
        cyl = SolidPrimitive(type=SolidPrimitive.CYLINDER,
                             dimensions=[float(self.p('object.height')), float(self.p('object.radius'))])
        obj.pose = make_pose(self.p('object.position'))  # read back by pick_place_node
        obj.primitives.append(cyl)
        obj.primitive_poses.append(make_pose([0, 0, 0]))
        obj.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [table, obj]
        for oid, rgba in [('table', (0.55, 0.35, 0.18, 1.0)), (obj.id, (0.8, 0.1, 0.1, 1.0))]:
            c = ObjectColor(id=oid)
            c.color.r, c.color.g, c.color.b, c.color.a = rgba
            scene.object_colors.append(c)
        return scene

    def run(self):
        self.get_logger().info('Waiting for /apply_planning_scene (move_group)...')
        while not self.client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('...still waiting for move_group')
        future = self.client.call_async(ApplyPlanningScene.Request(scene=self.build_scene()))
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        ok = future.result() is not None and future.result().success
        if ok:
            self.get_logger().info('Planning scene updated: table, %s' % self.p('object.id'))
        else:
            self.get_logger().error('Failed to apply planning scene')
        return ok


def main():
    rclpy.init()
    node = SceneLoader()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
