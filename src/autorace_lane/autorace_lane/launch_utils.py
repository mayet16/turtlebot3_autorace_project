"""Shared pieces of the launch files."""
import os

from ament_index_python.packages import get_package_share_directory

PROFILES = ['sim_pi_cam_rect', 'sim_burger_cam', 'real']


def profile_parameters(cfg):
    """Parameter files and values of a camera profile (launch configurations cfg)."""
    share = get_package_share_directory('autorace_lane')
    params = [os.path.join(share, 'config', cfg['profile'] + '.yaml'), {
        # lab camera at 640x480 since 9 Nov (800x600 bags: calibration_file:= the 800x600 file)
        'calibration_file': cfg['calibration_file'] or os.path.join(
            share, 'config', 'calibration', 'tb3_camera_640x480.yaml')}]
    if cfg['profile'] == 'sim_burger_cam':
        params.append({'preset_file': os.path.join(
            get_package_share_directory('autorace_sim'), 'config', 'cameras.yaml')})
    return params
