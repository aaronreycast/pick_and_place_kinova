#!/usr/bin/env python3
"""Add the table and the object to the MoveIt planning scene.

Mirrors the static Gazebo world (worlds/pick_place.sdf) as collision objects so
MoveIt plans around them. Geometry comes from config/scene.yaml. Uses the
/apply_planning_scene service, so it waits until move_group is up and the
objects are guaranteed to be applied (no topic race).

The object's x/y are read from Gazebo (`gz model -m <id> -p`) once it has settled,
because the DetachableJoint holds the object for the first seconds after the
robot spawns and can drag it off its nominal position (docs/dev_log.md #19).
"""
import re
import subprocess
import time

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
            ('object.shape', 'cylinder'),          # 'cylinder' (radius, height) or 'box' (size)
            ('object.radius', 0.025),
            ('object.height', 0.10),
            ('object.size', [0.05, 0.05, 0.07]),
            ('object.position', [0.5, 0.0, 0.052]),
            ('object.use_gazebo_pose', True),
        ]:
            self.declare_parameter(name, default)
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def p(self, name):
        return self.get_parameter(name).value

    def gazebo_xyz_rpy(self):
        """Object pose in the Gazebo world, or None."""
        try:
            out = subprocess.run(['gz', 'model', '-m', self.p('object.id'), '-p'],
                                 capture_output=True, text=True, timeout=5.0).stdout
        except (OSError, subprocess.TimeoutExpired):
            return None
        rows = re.findall(r'\[\s*(-?[\d.e+-]+)\s+(-?[\d.e+-]+)\s+(-?[\d.e+-]+)\s*\]', out)
        if len(rows) < 2:
            return None
        return [float(v) for v in rows[0]], [float(v) for v in rows[1]]

    def object_position(self):
        """Nominal position from scene.yaml, with x/y replaced by the settled Gazebo pose."""
        pos = [float(v) for v in self.p('object.position')]
        if not self.p('object.use_gazebo_pose'):
            return pos
        prev, deadline = None, time.time() + 15.0
        while time.time() < deadline:
            pose = self.gazebo_xyz_rpy()
            if pose is not None:
                xyz, rpy = pose
                if prev is not None and max(abs(a - b) for a, b in zip(xyz, prev)) < 0.0005:
                    if max(abs(rpy[0]), abs(rpy[1])) > 0.1:
                        self.get_logger().warn('Object is tilted in Gazebo (rpy %s)' % rpy)
                    self.get_logger().info(
                        'Object in Gazebo at (%.4f, %.4f), nominal (%.4f, %.4f): offset %.1f mm'
                        % (xyz[0], xyz[1], pos[0], pos[1],
                           1000 * ((xyz[0] - pos[0]) ** 2 + (xyz[1] - pos[1]) ** 2) ** 0.5))
                    pos[0], pos[1] = xyz[0], xyz[1]  # world frames share x/y; z stays nominal
                    return pos
                prev = xyz
            time.sleep(0.5)
        self.get_logger().warn('Could not read a settled object pose from Gazebo; using scene.yaml')
        return pos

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
        if self.p('object.shape') == 'box':
            shape = SolidPrimitive(type=SolidPrimitive.BOX,
                                   dimensions=[float(v) for v in self.p('object.size')])
        else:  # SolidPrimitive CYLINDER dimensions: [height, radius]
            shape = SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                   dimensions=[float(self.p('object.height')), float(self.p('object.radius'))])
        obj.pose = make_pose(self.object_position())  # read back by pick_place_node
        obj.primitives.append(shape)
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
