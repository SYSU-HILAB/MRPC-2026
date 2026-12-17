#!/usr/bin/env python3
"""Replay a frozen original-planner polynomial through the original trajectory server."""
import json
from pathlib import Path
import rospy
from quadrotor_msgs.msg import PolynomialTrajectory
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped,Point
from visualization_msgs.msg import Marker

rospy.init_node('course_reference_replay')
record=json.loads(Path(rospy.get_param('~reference_file')).read_text())
start=float(rospy.get_param('~start_time',5.0))
lockstep=bool(rospy.get_param('~assessment_lockstep',False))
publisher=rospy.Publisher('/trajectory_generator_node/trajectory',PolynomialTrajectory,queue_size=1,latch=True)
path_publishers={name:rospy.Publisher('/trajectory_generator_node/'+name,RosPath,queue_size=1,latch=True)
                 for name in ('astar_path','waypoint_path')}
visual=rospy.Publisher('/trajectory_generator_node/vis_trajectory',Marker,queue_size=1,latch=True)
message=PolynomialTrajectory()
for key,value in record['trajectory'].items():
    if key!='header':setattr(message,key,value)
message.header.frame_id='world';message.header.stamp=rospy.Time.from_sec(start)
message.action=PolynomialTrajectory.ACTION_ADD;message.trajectory_id=1
while not rospy.is_shutdown() and ((not lockstep and rospy.Time.now().to_sec()<1) or publisher.get_num_connections()<1):
    rospy.rostime.wallsleep(.02)
publisher.publish(message)
for name in path_publishers:
    path=RosPath();path.header.frame_id='world'
    for xyz in record[name]:
        point=PoseStamped();point.header=path.header;point.pose.orientation.w=1
        point.pose.position.x,point.pose.position.y,point.pose.position.z=xyz;path.poses.append(point)
    path_publishers[name].publish(path)
marker=Marker();marker.header.frame_id='world';marker.ns='frozen_reference';marker.id=0
marker.type=Marker.LINE_STRIP;marker.action=Marker.ADD;marker.pose.orientation.w=1
marker.scale.x=.055;marker.color.b=1;marker.color.g=.35;marker.color.a=1
for segment in range(message.num_segment):
    for sample in range(101):
        u=sample/100
        xyz=[sum(getattr(message,'coef_'+axis)[segment*6+j]*u**j for j in range(6)) for axis in 'xyz']
        marker.points.append(Point(*xyz))
visual.publish(marker)
rospy.loginfo('Frozen trajectory sent; original traj_server will start at %.3f s',start)
rospy.spin()
