"""P2.4: lane detector node with the U-Net masks (Part II), otherwise the Part I node unchanged.

Camera image -> ROI crop (bottom half) -> U-Net (ONNX) -> class scores warped into the Part I
bird's-eye view -> white / yellow masks -> Part I line walker, lane centre and /lane message.
Same topics, parameters and node name (lane_detector) as the Part I node, so config/real.yaml
and the lane follower work as before; started by the launch files with detector:=dl.

Extra parameters:
  model_file  ONNX file of export_onnx.py (its .json next to it)
  threads     CPU threads of the network (0 = library default)
  backend     auto (onnxruntime if installed, else opencv), onnxruntime or opencv
"""
import os

from autorace_dl.segmenter import Segmenter
from autorace_lane.lane_detector_node import LaneDetectorNode
import rclpy
from rclpy.executors import ExternalShutdownException

DEFAULT_MODEL = os.path.expanduser('~/autorace_ws/models/lane_unet_512x192.onnx')


class LaneDetectorDlNode(LaneDetectorNode):

    def __init__(self):
        super().__init__()
        self.declare_parameters('', [('model_file', DEFAULT_MODEL), ('threads', 8),
                                     ('backend', 'auto')])
        self.segmenter = Segmenter(self.p('model_file'), self.p('threads'), self.p('backend'))
        info = self.segmenter.info
        self.get_logger().info(
            f'U-Net {info["encoder"]} {info["size"][0]}x{info["size"][1]} '
            f'(validation mean IoU {info["val"]["mean_iou"]:.3f}), crop from '
            f'{info["crop_top"]:.2f} of the height, {self.segmenter.backend}, '
            f'{self.p("model_file")}')

    def line_masks(self, top, image):
        return self.segmenter.top_masks(image, self.birdseye)


def main():
    rclpy.init()
    node = LaneDetectorDlNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
