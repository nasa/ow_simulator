#!/usr/bin/env python3

# The Notices and Disclaimers for Ocean Worlds Autonomy Testbed for Exploration
# Research and Simulation can be found in README.md in the root directory of
# this repository.

"""Broadcasts the world -> base_link transform using the lander's pose in Gazebo.

Only needed when the lander is not frozen in place (freeze_base_link is false).
When it is frozen, robot_state_publisher provides this transform instead.
"""

import rospy
import tf2_ros
from gazebo_msgs.msg import LinkStates
from geometry_msgs.msg import TransformStamped

LINK_NAME = 'lander::base_link'
PARENT_FRAME = 'world'
CHILD_FRAME = 'base_link'

class BaseLinkTfPublisher:

  def __init__(self):
    self._period = rospy.Duration(1.0 / rospy.get_param('~publish_frequency',
                                                        50.0))
    self._last_stamp = rospy.Time(0)
    self._broadcaster = tf2_ros.TransformBroadcaster()
    self._subscriber = rospy.Subscriber('/gazebo/link_states', LinkStates,
                                        self._on_link_states, queue_size=1)

  def _on_link_states(self, msg):
    # link_states is published every physics step, which is faster than needed
    now = rospy.Time.now()
    if self._last_stamp <= now < self._last_stamp + self._period:
      return
    try:
      pose = msg.pose[msg.name.index(LINK_NAME)]
    except ValueError:
      return # lander has not been spawned yet
    self._last_stamp = now

    transform = TransformStamped()
    transform.header.stamp = now
    transform.header.frame_id = PARENT_FRAME
    transform.child_frame_id = CHILD_FRAME
    transform.transform.translation.x = pose.position.x
    transform.transform.translation.y = pose.position.y
    transform.transform.translation.z = pose.position.z
    transform.transform.rotation = pose.orientation
    self._broadcaster.sendTransform(transform)

if __name__ == '__main__':
  rospy.init_node('base_link_tf_publisher')
  publisher = BaseLinkTfPublisher()
  rospy.spin()
