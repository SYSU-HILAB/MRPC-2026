#!/usr/bin/env python3
"""Publish the versioned course obstacle geometry through the existing map topics."""
import json
from pathlib import Path
import numpy as np
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker,MarkerArray


def points_from_spec(spec):
    resolution = float(spec['resolution'])
    cells = set()
    for box in spec['boxes']:
        lo, hi = np.rint(np.array(box)/resolution).astype(int)
        for x in range(lo[0], hi[0]):
            for y in range(lo[1], hi[1]):
                for z in range(lo[2], hi[2]):
                    cells.add((x,y,z))
    if not cells:
        raise ValueError('fixed course map must contain obstacles')
    return ((np.array(sorted(cells), dtype=np.float64)+.5)*resolution).astype(np.float32)


if __name__ == '__main__':
    rospy.init_node('random_complex')
    spec = json.loads(Path(rospy.get_param('~map_file')).read_text())
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='world'), points_from_spec(spec))
    ground = point_cloud2.create_cloud_xyz32(Header(frame_id='world'), [])
    publishers = [rospy.Publisher('~global_map', PointCloud2, queue_size=1, latch=True),
                  rospy.Publisher('~global_ground', PointCloud2, queue_size=1, latch=True)]
    endpoints=rospy.Publisher('~endpoints',MarkerArray,queue_size=1,latch=True)
    marks=MarkerArray()
    for i,key in enumerate(('start','goal')):
        for text in (False,True):
            m=Marker();m.header.frame_id='world';m.id=2*i+int(text);m.ns='task'
            m.type=Marker.TEXT_VIEW_FACING if text else Marker.SPHERE
            m.action=Marker.ADD;m.pose.orientation.w=1
            m.pose.position.x,m.pose.position.y,m.pose.position.z=spec[key]
            if text:m.pose.position.z+=.7
            m.scale.x=m.scale.y=m.scale.z=.4;m.color.a=1
            m.color.r=.9 if i else .05;m.color.g=.1 if i else .55;m.color.b=.1
            m.text=key.upper();marks.markers.append(m)
    rate = rospy.Rate(3)
    while not rospy.is_shutdown():
        cloud.header.stamp = ground.header.stamp = rospy.Time.now()
        publishers[0].publish(cloud)
        publishers[1].publish(ground)
        endpoints.publish(marks)
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            break
