"""Validate the exact requested profiles with the SDK before starting the driver."""
import json
from math import isfinite
from pathlib import Path
from runpy import run_path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, SetParameter
from launch_ros.descriptions import ComposableNode

from atd_sensors import probe
from atd_sensors.profile import DEFAULT_PATH, OVERRIDE_ARGUMENTS, driver_arguments, load, mode, with_overrides


EMITTER_PARAMETER = 'depth_module.emitter_enabled'


def start_camera(context):
    values = {key: LaunchConfiguration(key).perform(context) for key in ('serial', *OVERRIDE_ARGUMENTS)}
    request = LaunchConfiguration('emitter_enabled').perform(context)
    split = request == 'alternating'
    target = LaunchConfiguration('target_container').perform(context)
    share = Path(get_package_share_directory('realsense2_camera'))
    if split:
        if not target or not (share / 'atd-emitter-split-v1').is_file():
            raise ValueError('交互発光には ATD 対応ドライバーと component container が必要です。atd dev --build で更新してください')
        for stream in ('enable_infra1', 'enable_infra2', 'enable_depth'):
            if values[stream] == 'false':
                raise ValueError('交互発光には左右 IR と Depth が必要です')
            values[stream] = 'true'
        common = values['infra_profile'] or values['depth_profile'] or '640x480x60'
        for key in ('infra_profile', 'depth_profile'):
            values[key] = values[key] or common
    settings = with_overrides(load(LaunchConfiguration('config').perform(context)), values)
    if split and mode(settings['streams']['infra1']) != mode(settings['streams']['depth']):
        raise ValueError('交互発光では左右 IR と Depth の解像度・FPS を揃えてください')
    if not any(value['enabled'] for value in settings['streams'].values()):
        return [LogInfo(msg='D455: all streams OFF; camera driver is not started')]
    period = float(LaunchConfiguration('diagnostics_period').perform(context))
    if not isfinite(period) or period < 0:
        raise ValueError('diagnostics_period must be a finite non-negative number of seconds')
    settings = probe.validate(settings)
    source = share / 'launch/rs_launch.py'
    checked = driver_arguments(settings)
    checked['diagnostics_period'] = str(period)
    emitter = int(request == 'true' or split)
    if target:
        # rs_launch.py sets additional camera parameters, including exposure and HDR.
        # Keep the defaults from the installed driver for settings ATD does not override.
        defaults = run_path(str(source))['configurable_parameters']
        parameters = {}
        for parameter in defaults:
            name = parameter['name']
            value = checked.get(name, parameter['default'])
            # The driver uses a bare empty default for tf_prefix. YAML would turn it into None.
            parameters[name] = yaml.safe_load(value) if value != '' else ''
        parameters[EMITTER_PARAMETER] = emitter
        parameters['depth_module.emitter_on_off'] = split
        if split:
            parameters.update(atd_emitter_split=True, enable_sync=False)
            parameters['depth_module.emitter_always_on'] = False
            parameters['depth_module.hdr_enabled'] = False
        camera = ComposableNode(package='realsense2_camera', plugin='realsense2_camera::RealSenseNodeFactory',
                                name=checked['camera_name'], namespace=checked['camera_namespace'],
                                parameters=[parameters], extra_arguments=[{'use_intra_process_comms': True}])
        nodes = [camera]
        mode_name = LaunchConfiguration('calibration_mode').perform(context)
        if mode_name:
            reference = probe.reference(settings, mode_name == 'stereo_rgb_calib')
            nodes.append(ComposableNode(package='atd_sensors', plugin='atd_sensors::CalibrationPreview',
                name='atd_calibration_preview', parameters=[{'mode': mode_name,
                    'reference_json': 'json:' + json.dumps(reference, separators=(',', ':'))}], extra_arguments=[{'use_intra_process_comms': True}]))
        return [GroupAction(scoped=True, forwarding=False, actions=[
            LoadComposableNodes(target_container=target, composable_node_descriptions=nodes)])]
    # Do not inherit unpublished driver overrides such as config_file/json_file_path.
    # They could replace the exact stream configuration validated above.
    # The driver declares the emitter as an SDK sensor option, outside rs_launch.py's arguments.
    return [GroupAction(scoped=True, forwarding=False, actions=[
        SetParameter(name=EMITTER_PARAMETER, value=emitter),
        SetParameter(name='depth_module.emitter_on_off', value=False),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(source)), launch_arguments=checked.items()),
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(DEFAULT_PATH)),
        DeclareLaunchArgument('serial', default_value=''),
        DeclareLaunchArgument('target_container', default_value=''),
        DeclareLaunchArgument('calibration_mode', default_value='', choices=['', 'stereo_calib', 'stereo_rgb_calib']),
        DeclareLaunchArgument('diagnostics_period', default_value='1.0'),
        DeclareLaunchArgument('emitter_enabled', default_value='false', choices=['true', 'false', 'alternating']),
        *(DeclareLaunchArgument(key, default_value='') for key in OVERRIDE_ARGUMENTS),
        OpaqueFunction(function=start_camera),
    ])
