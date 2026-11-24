"""Explicit timing/extrinsic conversions for the pinned BIEVR-LIO interface."""
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import pose, transform

UPSTREAM_REF = '2306022e341e98ce84244f92ba7d26f047b41dbc'


def gazebo_pointfield_datatype(value):
    """Gazebo enum starts INT8=0; sensor_msgs/PointField starts INT8=1."""
    if value not in range(8):
        raise ValueError('unsupported Gazebo point datatype')
    return value+1


def validate_timing_mode(mode, instantaneous):
    if instantaneous and mode != 'simulation':
        raise ValueError('instantaneous scan exception is simulation-only')


def offsets_ns(values, encoding, base_ns, max_span_s=.2, *, allow_instantaneous=False):
    values = np.asarray(values)
    if not values.size or not np.all(np.isfinite(values)):
        raise ValueError('missing_or_invalid_point_times')
    if encoding == 'relative_nanoseconds':
        out = values.astype(float)
    elif encoding == 'relative_seconds':
        out = values.astype(float)*1e9
    elif encoding == 'absolute_nanoseconds':
        out = values.astype(float)-float(base_ns)
    elif encoding == 'absolute_seconds':
        out = (values.astype(float)-base_ns*1e-9)*1e9
    else:
        raise ValueError('explicit_point_time_encoding_required')
    # Do not infer units or fabricate firing times from scan frequency/order.
    instantaneous = allow_instantaneous and np.all(out == 0)
    if np.min(out) < 0 or np.max(out) > max_span_s*1e9 or (np.ptp(out) <= 0 and not instantaneous):
        raise ValueError('point_times_outside_scan_or_wrong_encoding')
    return np.rint(out).astype(np.uint32)


def imu_lidar_transform(translation, rpy_deg):
    t, r = np.asarray(translation, float), np.asarray(rpy_deg, float)
    if t.shape != (3,) or r.shape != (3,) or not np.all(np.isfinite(np.r_[t,r])):
        raise ValueError('finite_T_IMU_LIDAR_required')
    return pose(t, Rotation.from_euler('xyz', r, degrees=True).as_quat())


def lidar_pose_and_velocity(world_imu, t_imu_lidar, velocity_imu_body, gyro_imu):
    velocity, gyro = np.asarray(velocity_imu_body,float), np.asarray(gyro_imu,float)
    if velocity.shape != (3,) or gyro.shape != (3,) or not np.all(np.isfinite(np.r_[velocity,gyro])):
        raise ValueError('invalid_backend_twist')
    world_lidar = world_imu@t_imu_lidar
    # v_L = v_I + omega x lever arm, expressed in world coordinates.
    world_velocity = world_imu[:3,:3]@(velocity+np.cross(gyro,t_imu_lidar[:3,3]))
    return world_lidar, world_velocity
