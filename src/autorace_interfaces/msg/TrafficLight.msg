# Traffic light seen in one camera image (autorace_missions, T08.2). header = image header.
std_msgs/Header header

string colour        # red, yellow, green, or '' (no light seen)

# lamp bounding box in the image (px)
int32 x
int32 y
int32 width
int32 height

float32 distance     # m from the camera, from the lamp height (0: unknown)
float32 bearing      # rad, > 0 = to the left of the camera axis
