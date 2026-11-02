# One traffic sign seen in a camera image (autorace_missions, T08.1).

string name          # intersection, left, right, noentry, construction, parking, stop, tunnel
float32 score        # 0..1, match quality (1 = perfect)

# bounding box of the sign plate in the image (px)
int32 x
int32 y
int32 width
int32 height

float32 distance     # m from the camera, from the plate size and the focal length (0: unknown)
float32 bearing      # rad, direction of the sign, > 0 = to the left of the camera axis
