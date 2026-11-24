"""Isolated BIEVR sessions: one backend, original sensor bag, no flight nodes."""
import datetime
import hashlib
import json
from pathlib import Path
import uuid
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from .bievr_core import UPSTREAM_REF, imu_lidar_transform, validate_timing_mode


def description(mode):
    share=Path(get_package_share_directory('mid360_slam_test'))
    def setup(context):
        def arg(name): return LaunchConfiguration(name).perform(context)
        config=Path(arg('config')).expanduser().resolve()
        c=yaml.safe_load(config.read_text())['/**']['ros__parameters']
        validate_timing_mode(mode,c.get('lio_sim_instantaneous_scan',False))
        if mode=='hardware' and (c.get('use_sim_time') or not c.get('mounting_confirmed')):
            raise ValueError('hardware requires use_sim_time=false and verified mounting/units')
        if not c.get('lio_extrinsics_confirmed'):
            raise ValueError('T_IMU_LIDAR must be confirmed; zeros are placeholders, not measured mounting pitch')
        extrinsic=imu_lidar_transform(c['lio_T_imu_lidar_translation_m'],c['lio_T_imu_lidar_rotation_rpy_deg'])
        external=Path(get_package_share_directory('bievr_lio_ros2'))
        receipt=json.loads((external/'mid360_source_manifest.json').read_text())
        if receipt['upstream_commit']!=UPSTREAM_REF:
            raise ValueError('BIEVR source commit differs from tested interface; use scripts/build_bievr_backend.sh')
        output=Path(arg('output_dir')).expanduser().resolve();output.mkdir(parents=True,exist_ok=False)
        (output/'configuration.yaml').write_text(config.read_text())
        sensor=dict(topics=dict(pointcloud='/bievr_test/lidar',imu='/bievr_test/imu'),
            calibration=dict(translation=extrinsic[:3,3].tolist(),rotation=extrinsic[:3,:3].reshape(-1).tolist()),
            lidar=dict(min_range_m=.001,max_range_m=c['maximum_range_m']+.01))
        (output/'bievr_sensor.yaml').write_text(yaml.safe_dump(sensor,sort_keys=False))
        params_path=Path(arg('params')).expanduser().resolve()
        params=yaml.safe_load(params_path.read_text())
        params.setdefault('debug',{})['trajectory_path']=str(output/'bievr_trajectory.tum')
        # Frames are part of the adapter contract, not arbitrary relabeling.
        params.setdefault('map',{})['frame']='bievr_odom'
        params.setdefault('imu',{})['frame']='bievr_imu'
        (output/'bievr_params.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
        source=Path(__file__).resolve().parent
        manifest=dict(upstream_commit=UPSTREAM_REF,backend='BIEVR-LIO',mode=mode,
            utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),external_build=receipt,
            python_sha256={str(p.relative_to(source)):hashlib.sha256(p.read_bytes()).hexdigest() for p in source.glob('*.py')})
        (output/'code_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        print('BIEVR test session: '+str(output),flush=True)
        common=[str(config),dict(mode=mode,use_sim_time=mode in ('replay','simulation'),output_dir=str(output))]
        actions=[]
        specifications=[('mid360_slam_test','bievr_input_bridge',{}),
            ('bievr_lio_ros2','process_topics',dict(name='bievr_lio_topics_node',
                arguments=['--sensor_config_file',str(output/'bievr_sensor.yaml'),
                           '--params_file',str(output/'bievr_params.yaml')])),
            ('mid360_slam_test','bievr_output_adapter',{}),
            ('mid360_slam_test','test_evaluator',{}),('mid360_slam_test','test_monitor',{}),
            ('mid360_slam_test','follow_view',{}),('mid360_slam_test','bievr_recorder',{})]
        for package,executable,kwargs in specifications:
            node=Node(package=package,executable=executable,parameters=common,output='screen',
                      sigterm_timeout='30',sigkill_timeout='10',**kwargs)
            actions.append(RegisterEventHandler(OnProcessExit(target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason=executable+' exited'))])))
            actions.append(node)
        if arg('rviz')=='true':
            actions.append(Node(package='rviz2',executable='rviz2',
                arguments=['-d',str(share/'config/follow_view.rviz')],
                parameters=[dict(use_sim_time=mode in ('replay','simulation'))],output='screen'))
        return actions
    default=str(Path.cwd()/'reports/slam_test'/('bievr_'+mode+'_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]))
    return LaunchDescription([
        DeclareLaunchArgument('config',default_value=str(share/'config'/f'bievr_{mode}.yaml')),
        DeclareLaunchArgument('params',default_value=str(share/'config/bievr_params.yaml')),
        DeclareLaunchArgument('output_dir',default_value=default),
        DeclareLaunchArgument('rviz',default_value='false',choices=['true','false']),
        OpaqueFunction(function=setup)])
