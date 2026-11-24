import numpy as np
import pytest
from mid360_slam_test.bievr_core import offsets_ns,imu_lidar_transform,lidar_pose_and_velocity
from mid360_slam_test.geometry import pose
from mid360_slam_test.evaluation import Evaluation


@pytest.mark.parametrize('encoding,values',[
    ('relative_nanoseconds',[0,10000000,100000000]),
    ('relative_seconds',[0,.01,.1]),
    ('absolute_nanoseconds',[10000000000,10010000000,10100000000]),
    ('absolute_seconds',[10.,10.01,10.1])])
def test_point_times_explicit_units(encoding,values):
    assert offsets_ns(values,encoding,10000000000).tolist()==[0,10000000,100000000]


@pytest.mark.parametrize('values,encoding',[
    ([0,0],'relative_nanoseconds'),([float('nan'),2],'relative_seconds'),
    ([-1,10],'relative_nanoseconds'),([0,.3],'relative_seconds'),
    ([1000,2000],'absolute_nanoseconds'),([0,1],'guess')])
def test_missing_wrong_units_and_fabricated_times_refused(values,encoding):
    with pytest.raises(ValueError): offsets_ns(values,encoding,10000000000)


def test_internal_extrinsic_and_lever_arm_are_not_mount_pitch():
    ext=imu_lidar_transform([.1,0,0],[0,0,0])
    local,velocity=lidar_pose_and_velocity(pose([1,2,3]),ext,[0,0,0],[0,0,2])
    assert local[:3,3]==pytest.approx([1.1,2,3])
    assert velocity==pytest.approx([0,.2,0])


def test_loop_stage_unavailable_is_not_tested():
    engine=Evaluation();engine.index=len(engine.specs)-1
    engine.receive(dict(valid=False,loop_closure_supported=False),0.)
    assert not engine.view(0.)['can_start']
    engine.tick(0.)
    assert engine.results[-1]['status']=='NOT TESTED'
    assert engine.results[-1]['reason']=='backend_does_not_support_loop_closure'


def test_gazebo_simultaneous_scan_exception_is_explicit():
    assert offsets_ns([0,0,0],'relative_nanoseconds',10000000000,
                      allow_instantaneous=True).tolist()==[0,0,0]
    with pytest.raises(ValueError):
        offsets_ns([0,0,0],'relative_nanoseconds',10000000000)
    with pytest.raises(ValueError):
        offsets_ns([100,100],'relative_nanoseconds',10000000000,allow_instantaneous=True)


def test_gazebo_float_field_enum_is_not_ROS_uint32():
    from mid360_slam_test.bievr_core import gazebo_pointfield_datatype
    assert gazebo_pointfield_datatype(6)==7  # GZ FLOAT32 -> ROS FLOAT32
    assert gazebo_pointfield_datatype(7)==8  # GZ FLOAT64 -> ROS FLOAT64
    with pytest.raises(ValueError): gazebo_pointfield_datatype(8)


@pytest.mark.parametrize('mode',['hardware','replay'])
def test_simulator_zero_timing_cannot_be_enabled_in_other_modes(mode):
    from mid360_slam_test.bievr_core import validate_timing_mode
    with pytest.raises(ValueError): validate_timing_mode(mode,True)
    validate_timing_mode(mode,False)
