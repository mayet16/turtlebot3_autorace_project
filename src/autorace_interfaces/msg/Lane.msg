# Lane seen by the camera, in the robot frame (header.frame_id = base_footprint:
# x forward, y left, metres). Published by the lane detector (classic, Part I) and
# later by the learned detector (Part II), so the controller works with both.

std_msgs/Header header

uint8 NONE = 0       # no line found
uint8 LEFT = 1       # only the yellow (left) line
uint8 RIGHT = 2      # only the white (right) line
uint8 BOTH = 3
uint8 status

float32 confidence   # 0..1

# Lane centre at the robot (x = 0), extrapolated from the nearest visible part of the lane
float32 lateral_offset   # m, > 0: the lane centre is to the LEFT of the robot
float32 heading_error    # rad, lane direction relative to the robot x axis, > 0: lane turns left
float32 curvature        # 1/m, > 0: the lane bends left
float32 lane_width       # m, measured when both lines are seen, NaN otherwise

geometry_msgs/Point[] centre   # centre path, from near to far
geometry_msgs/Point[] left     # yellow line points
geometry_msgs/Point[] right    # white line points
