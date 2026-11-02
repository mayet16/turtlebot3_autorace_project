# What the mission manager asks the lane follower to do (autorace_missions, T08.1).
# The follower uses the latest command; with no command for `command_timeout` s it goes back
# to plain lane following, so the lane follower still works without the mission manager.

std_msgs/Header header

uint8 FOLLOW = 0     # follow the lane, at most speed_limit
uint8 STOP = 1       # stand still (lane memory is kept)
uint8 EXTERNAL = 2   # drive with the mission's own velocity (topic control/mission_cmd)
uint8 mode

float32 speed_limit  # m/s, used in FOLLOW; <= 0: no extra limit (v_max)
float32 min_speed    # m/s, used in FOLLOW: drive at least this fast where the curve allows
#                      (e.g. to cross the stop line in time); 0: normal speed rules
uint8 ANY_LINE = 0   # line: lane centre from both lines (normal)
uint8 YELLOW_LINE = 1  # follow only the yellow (left) line, e.g. the left branch of a fork
uint8 WHITE_LINE = 2   # follow only the white (right) line, e.g. the right branch
uint8 line           # used in FOLLOW
string source        # mission that sent it (for the log)
