#!/usr/bin/env python
import sys
import rospy
import math
import tf
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist


class AiboPeopleFollower(object):
    
    def __init__(self):
        
        
        self.ctrl_c = False
        rospy.on_shutdown(self.shutdownhook)
        
        self.follower_model_name = "aiboERS7"
    
        self.aibo_vel = rospy.Publisher(self.follower_model_name+'/cmd_vel', Twist,queue_size=1)
       
        self.people_pose = self.check_people_tracking_ready()
        rospy.Subscriber("/people_tracker/pose", PoseStamped, self.people_tracker_pose_callback)
        
            
    def check_people_tracking_ready(self):
        
        people_tracker_data = None
        rospy.logdebug("Waiting for /camera/depth/points to be READY...")
        while people_tracker_data is None and not rospy.is_shutdown():
            
            # Start Searching person
            rospy.loginfo("Searching Person...")
            self.move_aibo(linear=0.0, angular=0.2)
            
            try:
                people_tracker_data = rospy.wait_for_message("/people_tracker/pose", PoseStamped, timeout=2.0)
                rospy.logdebug("Current /people_tracker/pose READY=>")
    
            except:
                rospy.logerr("Current /people_tracker/pose not ready yet, retrying for getting people_tracker_data")
                
        return people_tracker_data.pose
                
    def shutdownhook(self):
            print "shutdown time! Stop the robot"
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.aibo_vel.publish(cmd)
            self.ctrl_c = True
            
            
    def people_tracker_pose_callback(self,data):
        """
        std_msgs/Header header
          uint32 seq
          time stamp
          string frame_id
        geometry_msgs/Pose pose
          geometry_msgs/Point position
            float64 x
            float64 y
            float64 z
          geometry_msgs/Quaternion orientation
            float64 x
            float64 y
            float64 z
            float64 w
        """
        self.people_pose = data.pose
            
    def start_follow_people_loop(self):
        
        rate = rospy.Rate(10.0)
        
        while not self.ctrl_c:
            
            if self.people_pose:
                trans_0 = self.people_pose.position.x
                trans_1 = self.people_pose.position.y
                
                rospy.loginfo("Translation PeoplePosition = ["+str(trans_0)+","+str(trans_1)+"]")
                
                angular = 4 * math.atan2(trans_1, trans_0)
                linear = 0.5 * math.sqrt(trans_0 ** 2 + trans_1 ** 2)
                
        
                # We now clear the self.people_pose so that only when we detect we move
                self.people_pose = None
    
            else:
                
                # We set the searching mode
                rospy.loginfo("Searching Person...")
                angular = 0.1
                linear = 0.0
            
            
            self.move_aibo(linear, angular)   
    
            rate.sleep()
            
            
    def move_aibo(self, linear, angular):
        
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.aibo_vel.publish(cmd)
            


if __name__ == '__main__':
    rospy.init_node('people_listener_aibo')
    aibofollower = AiboPeopleFollower()
    aibofollower.start_follow_people_loop()
    
