#!/usr/bin/env python3
"""Bounded headless Gazebo validation. Reference odometry never enters LIO.

Gazebo GPU LiDAR is an instantaneous regular ray grid, not a Livox firing model.
Only the simulation configuration permits its zero per-point time offsets.
"""
import argparse
from collections import deque
import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.clock import Clock as RosClock, ClockType
from sensor_msgs.msg import PointCloud2,PointField,Imu
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import Header,String
from rosgraph_msgs.msg import Clock
from gz.transport13 import Node as GzNode, NodeOptions
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.clock_pb2 import Clock as GzClock
from gz.msgs10.odometry_pb2 import Odometry as GzOdometry
from gz.msgs10.twist_pb2 import Twist
from ament_index_python.packages import get_package_share_directory
from mid360_test.nodes import sensor_qos,xyz,stamp_s
from mid360_slam_test.geometry import pose,inverse,transform,unpack,pack,angle
from mid360_slam_test.bievr_core import gazebo_pointfield_datatype


def ns(stamp): return int(stamp.sec)*1000000000+int(stamp.nsec)


def statistics(values):
    a=np.asarray(values,float)
    return dict(count=len(a),p50=float(np.percentile(a,50)),p95=float(np.percentile(a,95)),maximum=float(a.max())) if len(a) else dict(count=0,p50=None,p95=None,maximum=None)


# All commanded motion is to a simulator-only Gazebo transport topic.
# Lengths/yaws are checked against independent actual Gazebo odometry, not commands.
PHASES=[('stationary',8.,[0,0,0],[0,0,0]),
 ('forward',5.,[.2,0,0],[0,0,0]),('stop_forward',2.,[0,0,0],[0,0,0]),
 ('backward',5.,[-.2,0,0],[0,0,0]),('stop_backward',2.,[0,0,0],[0,0,0]),
 ('left',3.,[0,.2,0],[0,0,0]),('right',3.,[0,-.2,0],[0,0,0]),
 ('up',2.,[0,0,.15],[0,0,0]),('down',2.,[0,0,-.15],[0,0,0]),
 ('rotation_360',20.,[0,0,0],[0,0,math.pi/10]),('stop_rotation',2.,[0,0,0],[0,0,0]),
 ('pitch',2.,[0,0,0],[0,.15,0]),('pitch_return',2.,[0,0,0],[0,-.15,0]),
 ('final_stationary',4.,[0,0,0],[0,0,0])]


class Fixture:
    def __init__(self,output,phases):
        self.node=rclpy.create_node('gazebo_lio_fixture')
        self.node.set_parameters([Parameter('use_sim_time',Parameter.Type.BOOL,True)])
        self.cloud=self.node.create_publisher(PointCloud2,'/sim/livox/lidar',sensor_qos(5))
        self.imu=self.node.create_publisher(Imu,'/sim/livox/imu',sensor_qos(400))
        self.clock_pub=self.node.create_publisher(Clock,'/clock',10)
        self.reference_pub=self.node.create_publisher(Odometry,'/simulation/reference_odom',sensor_qos(20))
        options=NodeOptions();options.partition=os.environ['GZ_PARTITION']
        self.gz=GzNode(options);self.cmd=self.gz.advertise('/lio/cmd_vel',Twist)
        self.queue=deque(maxlen=5000);self.lock=threading.Lock()
        self.clock=None;self.start=None;self.phases=phases
        self.reference=deque(maxlen=10000);self.alignment=None
        self.records=[];self.statuses=[];self.quality_errors=[]
        self.counts=dict(lidar=0,imu=0,reference=0,clock=0)
        self.output=output;self.reference_file=(output/'reference.jsonl').open('w',buffering=1)
        self.error_file=(output/'accuracy.jsonl').open('w',buffering=1)
        self.node.create_subscription(String,'/slam_test/estimator_status',self.status,50)
        self.node.create_subscription(String,'/slam_test/follow_status',self.follow_status,10)
        self.follow_valid=0;self.follow_invalid=0
        self.last_follow_width=None;self.suppressed_clouds=0
        self.node.create_subscription(PointCloud2,'/slam_test/follow_points',
            lambda m:setattr(self,'last_follow_width',m.width),sensor_qos(2))
        self.gz.subscribe(PointCloudPacked,'/lio/lidar/points',lambda m:self.enqueue('lidar',m))
        self.gz.subscribe(IMU,'/lio/imu',lambda m:self.enqueue('imu',m))
        self.gz.subscribe(GzClock,'/clock',lambda m:self.enqueue('clock',m))
        self.gz.subscribe(GzOdometry,'/lio/reference',lambda m:self.enqueue('reference',m))
        # Clock transport must run before ROS simulation time has its first tick.
        self.wall_clock=RosClock(clock_type=ClockType.STEADY_TIME)
        self.node.create_timer(.005,self.drain,clock=self.wall_clock)
        self.mount=pose([.16*math.sin(math.radians(20)),0,.16*math.cos(math.radians(20))],
                        Rotation.from_euler('y',20,degrees=True).as_quat())

    def enqueue(self,kind,msg):
        with self.lock:self.queue.append((kind,msg))

    def phase(self,elapsed):
        end=0.
        for item in self.phases:
            end+=item[1]
            if elapsed<end:return item
        return ('complete',0.,[0,0,0],[0,0,0])

    def drain(self):
        with self.lock:
            rows=list(self.queue);self.queue.clear()
        for kind,msg in rows:
            self.counts[kind]+=1
            if kind=='clock':
                self.clock=ns(msg.sim)*1e-9
                clock=Clock();clock.clock.sec=msg.sim.sec;clock.clock.nanosec=msg.sim.nsec
                self.clock_pub.publish(clock)
                if self.start is None:self.start=self.clock
                stage=self.phase(self.clock-self.start)
                command=Twist()
                command.linear.x,command.linear.y,command.linear.z=map(float,stage[2])
                command.angular.x,command.angular.y,command.angular.z=map(float,stage[3])
                self.cmd.publish(command)
                continue
            header=Header(frame_id='livox_frame')
            header.stamp.sec=msg.header.stamp.sec;header.stamp.nanosec=msg.header.stamp.nsec
            if kind=='imu':
                imu=Imu(header=header)
                # Orientation truth is intentionally not provided to the estimator.
                imu.orientation_covariance[0]=-1.
                for target,source in [(imu.angular_velocity,msg.angular_velocity),
                                      (imu.linear_acceleration,msg.linear_acceleration)]:
                    target.x,target.y,target.z=source.x,source.y,source.z
                self.imu.publish(imu)
                if self.counts['imu']==1:
                    (self.output/'first_imu.json').write_text(json.dumps(dict(acceleration_m_s2=[imu.linear_acceleration.x,imu.linear_acceleration.y,imu.linear_acceleration.z],gyro_rad_s=[imu.angular_velocity.x,imu.angular_velocity.y,imu.angular_velocity.z]),indent=2)+'\n')
            elif kind=='lidar':
                if self.clock is not None and self.phase(self.clock-(self.start or 0))[0]=='software_dropout':
                    self.suppressed_clouds+=1
                    continue  # Deliberate ROS injection, never a physical disconnect.
                raw=PointCloud2(header=header,height=msg.height,width=msg.width,
                    point_step=msg.point_step,row_step=msg.row_step,is_bigendian=msg.is_bigendian,
                    data=msg.data,is_dense=msg.is_dense)
                raw.fields=[PointField(name=f.name,offset=f.offset,datatype=gazebo_pointfield_datatype(f.datatype),count=f.count) for f in msg.field]
                points,_=xyz(raw)
                # Every ray in this Gazebo snapshot shares the capture timestamp.
                # t=0 is explicit, not a made-up sequence based on point ordering.
                fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(('x','y','z','intensity'))]
                fields.append(PointField(name='t',offset=16,datatype=PointField.UINT32,count=1))
                self.cloud.publish(point_cloud2.create_cloud(header,fields,
                    [(*map(float,p),1.,0) for p in points]))
            else:
                p,q=msg.pose.position,msg.pose.orientation
                body=pose([p.x,p.y,p.z],[q.x,q.y,q.z,q.w]);sensor=body@self.mount
                stamp=ns(msg.header.stamp)*1e-9
                self.reference.append((stamp,sensor))
                self.reference_file.write(json.dumps(dict(stamp=stamp,sensor=pack(sensor),body=pack(body)))+'\n')
                ref=Odometry();ref.header=header;ref.header.frame_id='gazebo_world';ref.child_frame_id='reference_lidar'
                ref.pose.pose.position.x,ref.pose.pose.position.y,ref.pose.pose.position.z=map(float,sensor[:3,3])
                quat=Rotation.from_matrix(sensor[:3,:3]).as_quat()
                ref.pose.pose.orientation.x,ref.pose.pose.orientation.y,ref.pose.pose.orientation.z,ref.pose.pose.orientation.w=map(float,quat)
                self.reference_pub.publish(ref)

    def follow_status(self,msg):
        if json.loads(msg.data).get('valid'):self.follow_valid+=1
        else:self.follow_invalid+=1

    def status(self,msg):
        s=json.loads(msg.data);self.statuses.append(s)
        if not s.get('valid') or not self.reference:return
        stamp=float(s['stamp']);ref_stamp,ref=min(self.reference,key=lambda r:abs(r[0]-stamp))
        if abs(ref_stamp-stamp)>.03:return
        estimated=unpack(s['local'])
        if self.alignment is None:
            # Only initial yaw + translation alignment, never roll/pitch correction.
            yaw=Rotation.from_matrix(ref[:3,:3]).as_euler('xyz')[2]-Rotation.from_matrix(estimated[:3,:3]).as_euler('xyz')[2]
            self.alignment=pose(quaternion=Rotation.from_euler('z',yaw).as_quat())
            self.alignment[:3,3]=ref[:3,3]-self.alignment[:3,:3]@estimated[:3,3]
        aligned=self.alignment@estimated
        delta=inverse(ref)@aligned
        phase=self.phase(stamp-(self.start or 0))[0]
        record=dict(stamp=stamp,phase=phase,position_error_m=float(np.linalg.norm(delta[:3,3])),
            angle_error_deg=angle(delta),reference_age_s=abs(ref_stamp-stamp),
            reference_position=ref[:3,3].tolist(),estimated_position=aligned[:3,3].tolist(),
            speed_est_mps=float(np.linalg.norm(s['velocity_mps'])))
        self.records.append(record);self.error_file.write(json.dumps(record)+'\n')

    def close(self):
        self.cmd.publish(Twist())
        self.reference_file.close();self.error_file.close();self.node.destroy_node()


def reference_coverage(rows, phases, start):
    """Prevent a non-moving simulator from passing every trajectory phase."""
    coverage={};begin=start
    for name,duration,linear,angular in phases:
        selected=[r for r in rows if begin<=r['stamp']<begin+duration]
        begin+=duration
        data=dict(samples=len(selected),passed=len(selected)>=3)
        if len(selected)>=3:
            positions=np.array([r['body']['position'] for r in selected])
            rotations=Rotation.from_quat([r['body']['quaternion'] for r in selected])
            velocity=np.array(linear,float)
            if np.linalg.norm(velocity)>0:
                projected=float((positions[-1]-positions[0])@(velocity/np.linalg.norm(velocity)))
                required=.7*np.linalg.norm(velocity)*duration
                data.update(projected_motion_m=projected,minimum_motion_m=float(required),passed=projected>=required)
            if name=='rotation_360':
                yaw=np.unwrap(rotations.as_euler('xyz')[:,2])
                actual=float(np.degrees(yaw[-1]-yaw[0]))
                data.update(actual_turn_deg=actual,passed=abs(actual-360.)<=10.)
            if name=='pitch':
                actual=float(np.degrees((rotations[0].inv()*rotations[-1]).magnitude()))
                data.update(actual_pitch_motion_deg=actual,passed=actual>=12.)
        data['passed']=bool(data['passed'])
        coverage[name]=data
    return coverage


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--stationary-only',action='store_true')
    parser.add_argument('--dropout-test',action='store_true')
    parser.add_argument('--wall-timeout',type=float,default=360.)
    parser.add_argument('--position-limit-m',type=float,default=.15)
    parser.add_argument('--angle-limit-deg',type=float,default=3.)
    args=parser.parse_args();out=args.output.expanduser().resolve();out.mkdir(parents=True,exist_ok=False)
    share=Path(get_package_share_directory('mid360_slam_test'))
    # A fresh partition and ROS domain keep old mission/simulator loops isolated.
    env=dict(os.environ,GZ_PARTITION='bievr_bench_'+uuid.uuid4().hex[:10],ROS_DOMAIN_ID='197',
        ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(out/'ros_logs'),PYTHONNOUSERSITE='1',
        QT_QPA_PLATFORM='offscreen',LIBGL_ALWAYS_SOFTWARE='1',EGL_PLATFORM='surfaceless',
        GZ_HOMEDIR=str(out/'gz_home'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    env.pop('DISPLAY',None);env.pop('WAYLAND_DISPLAY',None)
    os.environ.update({k:env[k] for k in ('GZ_PARTITION','ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','ROS_LOG_DIR')})
    processes=[];files=[];fixture=None;executor=None
    result=dict(status='NOT TESTED',scope='headless_Gazebo_simulation_only',hardware_status='NOT TESTED',
        simulation_limits=['regular instantaneous ray grid, not Livox nonrepetitive rolling acquisition',
                           'no real Jetson thermal, driver, network or physical calibration validation'],
        timestamp_model='all Gazebo rays captured simultaneously; t=0; simulation-only exception',
        acceptance=dict(position_error_m=args.position_limit_m,angle_error_deg=args.angle_limit_deg,
            rationale='bench regression gates: 3x 5cm map pixels and 3 degrees; not flight safety limits'),
        ground_truth_role='audit only, never a localization input',gui_started=False)
    started=time.monotonic()
    def launch(command,name):
        f=(out/(name+'.log')).open('w');files.append(f)
        p=subprocess.Popen(command,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((name,p));return p
    try:
        # CLI -s means server-only. No GUI process or RViz is launched.
        launch(['gz','sim','-s','-r','--headless-rendering','-v','3',str(share/'config/bievr_validation.sdf')],'gazebo')
        phases=[('stationary',15.,[0,0,0],[0,0,0])] if args.stationary_only else list(PHASES)
        if args.dropout_test:phases.append(('software_dropout',4.,[0,0,0],[0,0,0]))
        rclpy.init();fixture=Fixture(out,phases)
        executor=SingleThreadedExecutor();executor.add_node(fixture.node)
        launch(['ros2','launch','mid360_slam_test','bievr_simulation_test.launch.py',
                'rviz:=false','output_dir:='+str(out/'session')],'lio')
        deadline=started+args.wall_timeout
        duration=sum(p[1] for p in fixture.phases)
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.01)
            for name,p in processes:
                if p.poll() is not None:raise RuntimeError(name+' exited; inspect '+name+'.log')
            if fixture.start is not None and fixture.clock-fixture.start>=duration:
                break
        else: raise RuntimeError('wall timeout: insufficient Gazebo time or sensor data')
        for name in ('bievr_lio_topics_node','bievr_input_bridge','bievr_output_adapter'):
            subscriptions=[t for t,_ in fixture.node.get_subscriber_names_and_types_by_node(name,'/')]
            if any('reference' in t or 'ground_truth' in t for t in subscriptions):
                raise RuntimeError('reference leakage into '+name)
        (out/'fixture_snapshot.json').write_text(json.dumps(dict(
            sensor_counts=fixture.counts,simulation_start_s=fixture.start,
            suppressed_clouds=fixture.suppressed_clouds,last_follow_width=fixture.last_follow_width,
            last_estimator_status=fixture.statuses[-1] if fixture.statuses else None,
            follow_valid_messages=fixture.follow_valid,follow_invalid_messages=fixture.follow_invalid),indent=2)+'\n')
        errors=fixture.records
        result.update(sensor_counts=fixture.counts,paired_estimates=len(errors),
            position_error_m=statistics([r['position_error_m'] for r in errors]),
            angle_error_deg=statistics([r['angle_error_deg'] for r in errors]),
            follow_valid_messages=fixture.follow_valid,follow_invalid_messages=fixture.follow_invalid,
            invalid_estimator_reasons=sorted(set(s.get('reason','') for s in fixture.statuses if not s.get('valid'))),
            phases={p[0]:dict(samples=sum(r['phase']==p[0] for r in errors),
                position_error_m=statistics([r['position_error_m'] for r in errors if r['phase']==p[0]]),
                angle_error_deg=statistics([r['angle_error_deg'] for r in errors if r['phase']==p[0]])) for p in fixture.phases})
        reference_rows=[json.loads(line) for line in (out/'reference.jsonl').read_text().splitlines()]
        coverage=reference_coverage(reference_rows,fixture.phases,fixture.start or 0.)
        result['actual_reference_motion']=coverage
        enough=bool(errors) and all(v['samples']>=3 for name,v in result['phases'].items() if name!='software_dropout') and all(v['passed'] for v in coverage.values())
        good=enough and result['position_error_m']['maximum']<=args.position_limit_m and result['angle_error_deg']['maximum']<=args.angle_limit_deg and fixture.follow_valid>0
        if args.dropout_test:
            dropout_passed=bool(fixture.statuses and not fixture.statuses[-1].get('valid')
                and fixture.last_follow_width==0 and fixture.suppressed_clouds>0)
            result['software_dropout']=dict(status='PASS' if dropout_passed else 'FAIL',
                suppressed_clouds=fixture.suppressed_clouds,last_follow_width=fixture.last_follow_width,
                last_estimator_reason=fixture.statuses[-1].get('reason') if fixture.statuses else None,
                scope='ROS publication withheld only; no physical sensor disconnection')
            good=good and dropout_passed
        result['pipeline_callback_to_result_wall_ms']=statistics([s['source_to_result_receipt_ms'] for s in fixture.statuses
            if s.get('valid') and s.get('source_to_result_receipt_ms') is not None])
        result['simulation_start_s']=fixture.start
        result['status']='PASS' if good else 'FAIL'
        if not enough:result['reason']='missing_estimates_in_one_or_more_phases'
    except Exception as exc:
        result.update(status='FAIL',reason=str(exc))
    finally:
        if fixture:
            if executor:executor.remove_node(fixture.node)
            fixture.close()
        if executor:executor.shutdown()
        if rclpy.ok():rclpy.shutdown()
        for name,p in reversed(processes):
            if p.poll() is None:
                # Let ROS launch shut down each node and close the bag once.
                if name=='lio':p.send_signal(signal.SIGINT)
                else:os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=10)
        for f in files:f.close()
        recorder=out/'session/recorder_status.json'
        if recorder.exists():
            result['recorder']=json.loads(recorder.read_text())
            if not result['recorder'].get('closed') or result['recorder'].get('dropped_by_recorder',0)>0 or result['recorder'].get('status')=='FAIL':
                result.update(status='FAIL',reason='recording_failed_or_incomplete')
        else:
            result.update(status='FAIL',reason=result.get('reason','recorder_report_missing'))
        result['elapsed_wall_s']=time.monotonic()-started
        result['utc']=datetime.datetime.now(datetime.timezone.utc).isoformat()
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2))
    raise SystemExit(0 if result['status']=='PASS' else 1)


if __name__=='__main__':main()
