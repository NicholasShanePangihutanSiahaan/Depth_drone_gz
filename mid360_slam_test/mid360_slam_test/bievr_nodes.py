"""Passive sensor bridge and guarded output adapter; no flight interface."""
from collections import deque
from copy import deepcopy
import json
import math
import time
import numpy as np
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import PointCloud2, PointField, Imu
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from rosidl_runtime_py.utilities import get_message
from rclpy.time import Time
from mid360_test.nodes import xyz, stamp_s, sensor_qos, json_message, run
from mid360_test.core.integration import ImuIntegrator
from mid360_test.core.recording import atomic_json
from .nodes import SlamNode, vector, fill_pose, latched
from .self_filter import BodySphere
from .geometry import inverse, transform, unpack, pose, pack, angle
from .bievr_core import UPSTREAM_REF, offsets_ns, imu_lidar_transform, lidar_pose_and_velocity, validate_timing_mode

PARAMS = dict(lio_extrinsics_confirmed=False, lio_T_imu_lidar_translation_m=[0.,0.,0.],
    lio_T_imu_lidar_rotation_rpy_deg=[0.,0.,0.], lio_pc2_time_field='timestamp',
    lio_pc2_time_encoding='absolute_nanoseconds', lio_max_scan_span_s=.2,
    lio_backend_node='bievr_lio_topics_node', lio_backend_frame='bievr_odom',
    lio_backend_imu_frame='bievr_imu', lio_sim_instantaneous_scan=False)


def stamp_ns(header):
    return int(header.stamp.sec)*1000000000+int(header.stamp.nanosec)


def values(msg, name):
    rows = point_cloud2.read_points(msg, field_names=(name,), skip_nans=False)
    return (rows[name].reshape(-1) if getattr(getattr(rows,'dtype',None),'names',None)
            else np.asarray(list(rows)).reshape(-1))


class LioNode(SlamNode):
    def __init__(self, name):
        super().__init__(name)
        for key,value in PARAMS.items():
            self.c[key] = self.declare_parameter(key,value).value
        self.extrinsic = imu_lidar_transform(self.c['lio_T_imu_lidar_translation_m'],
                                             self.c['lio_T_imu_lidar_rotation_rpy_deg'])
        if not self.c['lio_extrinsics_confirmed']:
            raise ValueError('confirm T_IMU_LIDAR; mounting pitch is not the internal extrinsic')
        if not 0 < self.c['lio_max_scan_span_s'] <= .2:
            raise ValueError('BIEVR uint32 t input supports scan offsets up to 0.2 seconds')
        validate_timing_mode(self.c['mode'],self.c['lio_sim_instantaneous_scan'])

    def guard_update(self):
        super().guard_update()
        names = self.get_node_names()
        duplicated = [n for n in ('bievr_input_bridge','bievr_output_adapter','bievr_lio_topics_node') if names.count(n)>1]
        incompatible = [n for n in ('lidar_imu_estimator','cloud_preprocessor') if n in names]
        if duplicated or incompatible:
            self.guard_reason = ';'.join(filter(None,[self.guard_reason,
                'conflicting_backend_nodes:'+','.join(duplicated+incompatible)]))
        for topic in ('/bievr_test/lidar','/bievr_test/imu'):
            endpoints=self.get_publishers_info_by_topic(topic)
            if len(endpoints)>1 or any(e.node_name!='bievr_input_bridge' for e in endpoints):
                self.guard_reason=';'.join(filter(None,[self.guard_reason,
                    'unapproved_internal_publisher:'+topic]))


class InputBridge(LioNode):
    def __init__(self):
        super().__init__('bievr_input_bridge')
        self.sphere = BodySphere(self.c['lidar_mount_pitch_down_deg'],self.c['drone_center_a_cm'],
            self.c['drone_center_b_cm'],self.c['body_sphere_radius_cm'],self.c['body_sphere_filter_enabled'],
            center_mode=self.c['body_sphere_center_mode'],center_lidar_cm=self.c['body_sphere_center_lidar_cm'])
        self.integrator = ImuIntegrator(self.c['acceleration_unit'],self.c['calibration_seconds'],
            self.c['calibration_min_samples'],self.c['imu_max_dt_s'],
            self.c['calibration_gyro_limit_rad_s'],self.c['calibration_accel_std_m_s2'])
        self.cloud_pub = self.create_publisher(PointCloud2,'/bievr_test/lidar',sensor_qos(5))
        self.imu_pub = self.create_publisher(Imu,'/bievr_test/imu',sensor_qos(400))
        self.raw_pub = self.create_publisher(PointCloud2,'/lidar_test/points',sensor_qos(2))
        self.preview_pub = self.create_publisher(PointCloud2,'/bievr_test/input_points',sensor_qos(2))
        self.health_pub = self.create_publisher(String,'/bievr_test/input_health',latched())
        self.stats_pub = self.create_publisher(String,'/slam_test/preprocessing',10)
        self.imu_receipt = self.cloud_receipt = None
        self.imu_stamp = self.cloud_stamp = None
        self.frames = deque(maxlen=32)
        self.fatal = ''; self.last_error = 'waiting_for_sensors'
        self.counts = dict(cloud_received=0,cloud_forwarded=0,cloud_rejected=0,imu_forwarded=0)
        self.create_subscription(get_message(self.c['cloud_type']),self.c['cloud_topic'],self.cloud,sensor_qos(5))
        self.create_subscription(Imu,self.c['imu_topic'],self.imu,sensor_qos(400))
        self.create_timer(.1,self.health,clock=self.wall_clock)
        atomic_json(self.directory/'bievr_input_configuration.json',dict(
            upstream_commit=UPSTREAM_REF,sphere=self.sphere.metadata(),
            time_encoding=self.c['lio_pc2_time_encoding'],extrinsic_T_IMU_LIDAR=self.extrinsic.tolist()))

    def imu(self,msg):
        if not self.accepts(self.c['imu_topic']): return
        if msg.header.frame_id != self.c['expected_imu_frame']:
            self.fatal='unexpected_imu_frame'; return
        gyro=np.array([msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z])
        acc=np.array([msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z])
        result=self.integrator.update(stamp_s(msg.header.stamp),gyro,acc)
        if result['state']=='INVALID': self.fatal=result['reason']; return
        self.imu_receipt=time.monotonic(); self.imu_stamp=stamp_ns(msg.header)
        # Do not seed the upstream bias initializer with motion from before the
        # verified stationary calibration window. Original IMU is still bagged.
        if result['state']!='ESTIMATING': return
        out=deepcopy(msg)
        scale=9.80665 if self.c['acceleration_unit']=='g' else 1.
        vector(out.linear_acceleration,acc*scale)
        out.linear_acceleration_covariance=[float(v)*scale**2 for v in msg.linear_acceleration_covariance]
        # Livox orientation identity is a placeholder; no orientation measurement.
        out.orientation_covariance[0]=-1.
        self.imu_pub.publish(out); self.counts['imu_forwarded']+=1

    def cloud(self,msg):
        started=time.monotonic(); self.counts['cloud_received']+=1
        if not self.accepts(self.c['cloud_topic']):
            self.last_error=self.guard_reason or 'source_not_ready'; return
        self.cloud_receipt=started
        if msg.header.frame_id != self.c['expected_frame']:
            self.fatal='unexpected_cloud_frame'; return
        try:
            base=stamp_ns(msg.header)
            if base<=0 or (self.cloud_stamp is not None and base<=self.cloud_stamp):
                self.fatal='cloud_timestamp_order_or_reset'
                raise ValueError('cloud_timestamp_order_or_reset')
            if self.c['timestamps_synchronized']:
                age=self.get_clock().now().nanoseconds*1e-9-base*1e-9
                if not 0 <= age <= self.c['cloud_timeout_s']:
                    raise ValueError('synchronized_source_cloud_age_invalid')
            self.cloud_stamp=base
            if self.c['cloud_type']=='sensor_msgs/msg/PointCloud2':
                points,tags=xyz(msg)
                fields={f.name:f for f in msg.fields}
                field=self.c['lio_pc2_time_field']
                if field not in fields: raise ValueError('per_point_time_field_missing:'+field)
                timing=values(msg,field)
                intensity=values(msg,'intensity') if 'intensity' in fields else np.zeros(len(points))
                encoding=self.c['lio_pc2_time_encoding']
                self.raw_pub.publish(msg)  # Exact original bytes remain in raw recorder too.
            else:
                if msg.point_num!=len(msg.points) or abs(int(msg.timebase)-base)>1000:
                    raise ValueError('CustomMsg_timebase_or_count_mismatch')
                points=np.array([[p.x,p.y,p.z] for p in msg.points],float).reshape(-1,3)
                timing=np.array([p.offset_time for p in msg.points]); encoding='relative_nanoseconds'
                intensity=np.array([p.reflectivity for p in msg.points],float)
                tags=np.array([p.tag for p in msg.points])
                self.raw_pub.publish(point_cloud2.create_cloud_xyz32(msg.header,points.tolist()))
            keep=np.all(np.isfinite(points),axis=1)&np.isfinite(intensity)
            ranges=np.linalg.norm(points,axis=1)
            keep&=(ranges>=self.c['minimum_range_m'])&(ranges<=self.c['maximum_range_m'])&(ranges>0)
            if tags is not None and self.c['reject_tag_mask']:
                keep&=(tags.astype(np.uint8)&self.c['reject_tag_mask'])==0
            keep&=~self.sphere.inside(points)
            if keep.sum()<self.c['min_points']: raise ValueError('insufficient_points_after_filter')
            times=offsets_ns(timing[keep],encoding,base,self.c['lio_max_scan_span_s'],
                             allow_instantaneous=self.c['lio_sim_instantaneous_scan'])
            selected=points[keep]
            if self.fatal or self.integrator.state!='ESTIMATING':
                self.last_error=self.fatal or self.integrator.reason; return
            if self.imu_stamp is None or abs(self.imu_stamp-base)>max(.5,self.c['lio_max_scan_span_s'])*1e9:
                raise ValueError('imu_cloud_clock_mismatch')
            fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1)
                    for i,n in enumerate(('x','y','z','intensity'))]
            fields.append(PointField(name='t',offset=16,datatype=PointField.UINT32,count=1))
            rows=list(zip(selected[:,0].tolist(),selected[:,1].tolist(),selected[:,2].tolist(),
                          intensity[keep].astype(float).tolist(),times.tolist()))
            self.cloud_pub.publish(point_cloud2.create_cloud(msg.header,fields,rows))
            self.preview_pub.publish(point_cloud2.create_cloud_xyz32(msg.header,selected.tolist()))
            self.frames.append(dict(start_ns=base,end_ns=base+int(times.max()),
                input_receipt_monotonic_ns=int(started*1e9)))
            self.counts['cloud_forwarded']+=1; self.last_error=''
            detail=dict(stamp=base*1e-9,raw_points=len(points),selected_points=int(keep.sum()),
                sphere_filter=self.sphere.metadata(),processing_ms=(time.monotonic()-started)*1000.,
                per_point_times_preserved=True,canonical_time='t_uint32_nanoseconds_relative_to_header',
                source_encoding=encoding,deskewed=False)
            detail['simultaneous_gazebo_snapshot']=self.c['lio_sim_instantaneous_scan']
            self.stats_pub.publish(json_message(detail))
            self.health()
        except (ValueError,TypeError,KeyError,IndexError) as exc:
            self.counts['cloud_rejected']+=1; self.last_error=str(exc)
            self.get_logger().error('BIEVR input rejected: '+str(exc))
            self.health()

    def health(self):
        now=time.monotonic()
        reason=self.guard_reason or self.fatal or self.last_error
        if self.imu_receipt is None or now-self.imu_receipt>self.c['imu_receipt_timeout_s']:
            reason=reason or 'imu_stale_or_missing'
        if self.cloud_receipt is None or now-self.cloud_receipt>self.c['cloud_timeout_s']:
            reason=reason or 'cloud_stale_or_missing'
        if self.integrator.state!='ESTIMATING': reason=reason or self.integrator.reason
        state=dict(valid=not bool(reason),reason=reason,frames=list(self.frames),counts=self.counts,
                   raw_recording_unchanged=True)
        self.health_pub.publish(json_message(state))
        atomic_json(self.directory/'bievr_input_status.json',state)


class OutputAdapter(LioNode):
    def __init__(self):
        super().__init__('bievr_output_adapter')
        self.pairs={}; self.inputs={}; self.health_receipt=None
        self.input_valid=False; self.reason='waiting_for_backend'
        self.last_stamp=None; self.last_pose=None; self.receipt=None; self.travel=0.
        self.fatal=''; self.paths=deque(maxlen=20000)
        self.status_pub=self.create_publisher(String,'/slam_test/estimator_status',10)
        self.local_pub=self.create_publisher(Odometry,'/slam_test/odometry_local',10)
        self.pose_pub=self.create_publisher(PoseStamped,'/slam_test/pose_map',10)
        self.points_pub=self.create_publisher(PointCloud2,'/slam_test/points',sensor_qos(2))
        self.registered_pub=self.create_publisher(PointCloud2,'/slam_test/registered_points',sensor_qos(2))
        self.path_pub=self.create_publisher(PathMsg,'/slam_test/path_local',latched())
        self.tf=TransformBroadcaster(self)
        self.create_subscription(String,'/bievr_test/input_health',self.input_health,latched())
        self.create_subscription(Odometry,'/bievr_lio/odom',self.odometry,sensor_qos(5))
        self.create_subscription(PointCloud2,'/bievr_lio/points/registered',self.registered,sensor_qos(5))
        self.create_timer(.1,self.watchdog,clock=self.wall_clock)

    def input_health(self,msg):
        data=json.loads(msg.data)
        self.health_receipt=time.monotonic();self.input_valid=data.get('valid',False)
        self.reason=data.get('reason','input_not_ready')
        self.inputs={int(f['end_ns']):dict(f) for f in data.get('frames',[])}
        self.match()

    def authorized(self,topic):
        endpoints=self.get_publishers_info_by_topic(topic)
        return (len(endpoints)==1 and endpoints[0].node_name==self.c['lio_backend_node'])

    def store(self,kind,msg,topic):
        if not self.authorized(topic):
            self.fatal='unapproved_or_duplicate_backend_publisher'; return
        key=stamp_ns(msg.header)
        self.pairs.setdefault(key,{})[kind]=(msg,time.monotonic())
        while len(self.pairs)>32: del self.pairs[min(self.pairs)]
        self.match()

    def odometry(self,msg): self.store('odom',msg,'/bievr_lio/odom')
    def registered(self,msg): self.store('cloud',msg,'/bievr_lio/points/registered')

    def match(self):
        if self.guard_reason or self.fatal or not self.input_valid: return
        if self.health_receipt is None or time.monotonic()-self.health_receipt>self.c['estimator_timeout_s']:
            return
        for key,pair in list(sorted(self.pairs.items())):
            if 'odom' not in pair or 'cloud' not in pair or key not in self.inputs: continue
            if self.last_stamp is not None and key<=self.last_stamp:
                del self.pairs[key];continue
            msg,received=pair['odom'];cloud,cloud_received=pair['cloud']
            if time.monotonic()-min(received,cloud_received)>self.c['estimator_timeout_s']: continue
            try:
                if msg.header.frame_id!=self.c['lio_backend_frame'] or cloud.header.frame_id!=msg.header.frame_id or msg.child_frame_id!=self.c['lio_backend_imu_frame']:
                    raise ValueError('unexpected_backend_frames')
                p,q=msg.pose.pose.position,msg.pose.pose.orientation
                imu_pose=pose([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
                v,w=msg.twist.twist.linear,msg.twist.twist.angular
                local,velocity=lidar_pose_and_velocity(imu_pose,self.extrinsic,[v.x,v.y,v.z],[w.x,w.y,w.z])
                registered,_=xyz(cloud)
                if len(registered)<self.c['min_points'] or not np.all(np.isfinite(registered)):
                    raise ValueError('empty_or_invalid_registered_cloud')
                if self.last_stamp is not None:
                    dt=(key-self.last_stamp)*1e-9
                    distance=float(np.linalg.norm(local[:3,3]-self.last_pose[:3,3]))
                    if dt>self.c['max_scan_gap_s'] or distance/dt>self.c['max_speed_mps'] or angle(inverse(self.last_pose)@local)>self.c['max_rotation_step_deg']:
                        raise ValueError('backend_pose_gap_or_jump_restart_required')
                    self.travel+=distance
                stamp=msg.header.stamp
                header=Header(stamp=stamp,frame_id='slam_odom')
                # Registered cloud is deskewed to scan end in world coordinates.
                # Re-express at the physical LiDAR pose at that SAME end timestamp.
                self.points_pub.publish(point_cloud2.create_cloud_xyz32(
                    Header(stamp=stamp,frame_id=self.c['expected_frame']),transform(inverse(local),registered).tolist()))
                self.registered_pub.publish(point_cloud2.create_cloud_xyz32(header,registered.tolist()))
                out=Odometry(header=header,child_frame_id='slam_lidar')
                fill_pose(out.pose.pose,local);vector(out.twist.twist.linear,local[:3,:3].T@velocity)
                for i in range(0,36,7): out.pose.covariance[i]=out.twist.covariance[i]=-1.
                self.local_pub.publish(out)
                pose_msg=PoseStamped(header=header);fill_pose(pose_msg.pose,local);self.pose_pub.publish(pose_msg)
                self.paths.append(pose_msg);self.path_pub.publish(PathMsg(header=header,poses=list(self.paths)))
                transforms=[]
                for child,matrix in [('bievr_odom',np.eye(4)),('slam_lidar',local),('slam_map',np.eye(4))]:
                    tf=TransformStamped(header=header,child_frame_id=child)
                    vector(tf.transform.translation,matrix[:3,3]);quat=Rotation.from_matrix(matrix[:3,:3]).as_quat()
                    tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w=map(float,quat)
                    transforms.append(tf)
                self.tf.sendTransform(transforms)
                self.last_stamp,self.last_pose,self.receipt=key,local,time.monotonic()
                state=dict(stamp=key*1e-9,valid=True,tracking='TRACKING',reason='bievr_matched_outputs_quality_not_exposed',
                    local=pack(local),mapped=pack(local),velocity_mps=velocity.tolist(),travel_m=self.travel,
                    keyframes=None,loops_accepted=0,loop_events=[],reset_counter=0,covariance_available=False,
                    quality=dict(backend_registration_quality_available=False),backend='BIEVR-LIO',
                    loop_closure_supported=False,deskewed=True,processing_ms=None,queue_ms=None,
                    source_to_result_receipt_ms=(time.monotonic()*1e9-self.inputs[key]['input_receipt_monotonic_ns'])*1e-6,
                    sensor_stamp_latency_measured=False,
                    backend_pair_wait_ms=(time.monotonic()-min(received,cloud_received))*1000.,
                    pose_reference='LiDAR_origin_from_T_WORLD_IMU_times_T_IMU_LIDAR',mode=self.c['mode'])
                self.status_pub.publish(json_message(state));atomic_json(self.directory/'bievr_output_status.json',state)
                del self.pairs[key]
            except (ValueError,TypeError,KeyError) as exc:
                self.fatal=str(exc)

    def watchdog(self):
        now=time.monotonic();reason=self.guard_reason or self.fatal
        if not reason and (self.health_receipt is None or now-self.health_receipt>self.c['estimator_timeout_s'] or not self.input_valid):
            reason=self.reason or 'input_health_stale_or_missing'
        if not reason and (self.receipt is None or now-self.receipt>self.c['estimator_timeout_s']):
            reason='backend_odometry_or_registered_cloud_stale'
        if reason:
            if self.receipt is not None:
                self.fatal=self.fatal or reason+'_restart_required'
                reason=self.fatal
            self.status_pub.publish(json_message(dict(valid=False,tracking='LOST' if self.fatal else 'INITIALIZING',
                reason=reason,local=None,mapped=None,velocity_mps=None,backend='BIEVR-LIO',loop_closure_supported=False)))


def input_main(args=None): run(InputBridge,args)
def output_main(args=None): run(OutputAdapter,args)


from .nodes import SlamRecorder


class BievrRecorder(SlamRecorder):
    def __init__(self):
        super().__init__()
        import rosbag2_py
        for topic,kind in [('/bievr_test/lidar','sensor_msgs/msg/PointCloud2'),
            ('/bievr_test/imu','sensor_msgs/msg/Imu'),('/bievr_test/input_health','std_msgs/msg/String'),
            ('/bievr_lio/odom','nav_msgs/msg/Odometry'),
            ('/bievr_lio/points/registered','sensor_msgs/msg/PointCloud2')]:
            self.writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=kind,serialization_format='cdr'))
            with self.lock:
                self.received_by_topic[topic]=self.written_by_topic[topic]=0
            self.create_subscription(get_message(kind),topic,lambda data,t=topic:self.receive(t,data),
                                     latched() if kind=='std_msgs/msg/String' else sensor_qos(100),raw=True)


def recorder_main(args=None): run(BievrRecorder,args)
