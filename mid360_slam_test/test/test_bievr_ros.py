"""ROS adapter tests use a fake backend explicitly; algorithm tested in Gazebo."""
import json
import time
import numpy as np
import pytest
rclpy=pytest.importorskip('rclpy')
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu,PointCloud2,PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header,String
from nav_msgs.msg import Odometry
from mid360_test.nodes import sensor_qos,xyz
from mid360_slam_test.nodes import latched
from mid360_slam_test.bievr_nodes import InputBridge,OutputAdapter,values


def spin(e,seconds=.06):
    until=time.monotonic()+seconds
    while time.monotonic()<until: e.spin_once(timeout_sec=.005)


def test_bridges_real_point_times_SI_conversion_end_stamp_and_dropout(tmp_path):
    rclpy.init(args=['--ros-args','-p','mode:=replay','-p','use_sim_time:=false',
        '-p','output_dir:='+str(tmp_path),'-p','cloud_type:=sensor_msgs/msg/PointCloud2',
        '-p','lio_extrinsics_confirmed:=true','-p','calibration_seconds:=0.1',
        '-p','calibration_min_samples:=5','-p','body_sphere_filter_enabled:=false',
        '-p','estimator_timeout_s:=0.8'])
    e=SingleThreadedExecutor();nodes=[];fixture=None
    try:
        bridge,adapter=InputBridge(),OutputAdapter();nodes=[bridge,adapter]
        fixture=rclpy.create_node('bievr_lio_topics_node')
        for n in nodes+[fixture]:e.add_node(n)
        raw=fixture.create_publisher(PointCloud2,'/livox/lidar',sensor_qos())
        imus=fixture.create_publisher(Imu,'/livox/imu',sensor_qos())
        odom=fixture.create_publisher(Odometry,'/bievr_lio/odom',10)
        registered=fixture.create_publisher(PointCloud2,'/bievr_lio/points/registered',10)
        converted=[];si=[];status=[]
        fixture.create_subscription(PointCloud2,'/bievr_test/lidar',converted.append,sensor_qos())
        fixture.create_subscription(Imu,'/bievr_test/imu',si.append,sensor_qos())
        fixture.create_subscription(String,'/slam_test/estimator_status',lambda m:status.append(json.loads(m.data)),10)
        spin(e,.4)
        for i in range(22):
            msg=Imu();msg.header.frame_id='livox_frame'
            msg.header.stamp.sec=100;msg.header.stamp.nanosec=i*10000000
            msg.linear_acceleration.z=1.;imus.publish(msg);spin(e,.008)
        points=np.random.default_rng(41).uniform([1.,-2.,-.3],[3.,2.,2.],(150,3))
        fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(('x','y','z','intensity'))]
        fields.append(PointField(name='timestamp',offset=16,datatype=PointField.FLOAT64,count=1))
        header=Header(frame_id='livox_frame');header.stamp.sec=100;header.stamp.nanosec=200000000
        times=100200000000+np.arange(150)*100000
        cloud=point_cloud2.create_cloud(header,fields,[(*p,1.,float(t)) for p,t in zip(points,times)])
        original=bytes(cloud.data);raw.publish(cloud);spin(e,.15)
        assert converted and bytes(cloud.data)==original
        assert values(converted[-1],'t')==pytest.approx(np.arange(150)*100000)
        assert si[-1].linear_acceleration.z==pytest.approx(9.80665)
        # Backend odometry stamps scan END, not raw header/start.
        out=Odometry();out.header.frame_id='bievr_odom';out.child_frame_id='bievr_imu'
        out.header.stamp.sec=100;out.header.stamp.nanosec=214900000
        out.pose.pose.orientation.w=1.;out.pose.pose.position.x=1.
        cloud_world=point_cloud2.create_cloud_xyz32(out.header,(points+[1.,0,0]).tolist())
        registered.publish(cloud_world);odom.publish(out);spin(e,.15)
        good=[s for s in status if s.get('valid')]
        assert good and good[-1]['local']['position']==pytest.approx([1.,0,0])
        assert good[-1]['stamp']==pytest.approx(100.2149)
        assert not good[-1]['loop_closure_supported']
        assert not good[-1]['quality']['backend_registration_quality_available']
        spin(e,1.1)
        assert status[-1]['valid'] is False
        assert 'stale' in status[-1]['reason']
    finally:
        for n in nodes+([fixture] if fixture else []):e.remove_node(n);n.destroy_node()
        e.shutdown();rclpy.shutdown()
