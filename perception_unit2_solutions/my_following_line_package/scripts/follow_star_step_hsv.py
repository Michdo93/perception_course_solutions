#!/usr/bin/env python
import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from move_robot import MoveKobuki

class StarFollower(object):

    def __init__(self, star_colour, color_range_delta=20):
    
        self._color_range_delta = color_range_delta
        self._star_colour = star_colour

        # name : [R,G,B] 
        self.star_colour_db = {
                            "green":[33,231,24],
                            "red":[212,13,13],
                            "blue":[23,83,220],
                            "yellow":[227,254,44],
                            "black":[49,59,65],
                                }
        self.create_HSV_star_colour_db()

        self.bridge_object = CvBridge()
        self.image_sub = rospy.Subscriber("/camera/rgb/image_raw",Image,self.camera_callback)
        self.movekobuki_object = MoveKobuki()

    def update_star_color(self, new_color):
        self._star_colour = new_color

    def create_HSV_star_colour_db(self):

        self.star_HSV_colour_db = {}

        for key, value in self.star_colour_db.items():
            B = value[2]
            G = value[1]
            R = value[0]

            rgb_color = np.uint8([[[B,G,R ]]])
            hsv_color = cv2.cvtColor(rgb_color,cv2.COLOR_BGR2HSV)
            hsv_color_clean = [0,0,0]
            hsv_color_clean[0] = hsv_color[0][0][0]
            hsv_color_clean[1] = hsv_color[0][0][1]
            hsv_color_clean[2] = hsv_color[0][0][2]
            print( hsv_color_clean )
            self.star_HSV_colour_db[key] = hsv_color_clean
 
        print(self.star_HSV_colour_db)

    def generate_upper_lower(self, color_hsv_array):        

        lower = np.array([
                        max(color_hsv_array[0]- self._color_range_delta,0),
                        max(color_hsv_array[1]- self._color_range_delta,0),
                        max(color_hsv_array[2]- self._color_range_delta,0)
                        ])
        
        upper = np.array([
                        min(color_hsv_array[0]+ self._color_range_delta,255),
                        min(color_hsv_array[1]+ self._color_range_delta,255),
                        min(color_hsv_array[2]+ self._color_range_delta,255)
                        ])
        
        print("upper="+str(upper))
        print("lower="+str(lower))
        
        return upper, lower

    def camera_callback(self,data):
        
        try:
            # We select bgr8 because its the OpneCV encoding by default
            cv_image = self.bridge_object.imgmsg_to_cv2(data, desired_encoding="bgr8")
        except CvBridgeError as e:
            print(e)
            
        height, width, channels = cv_image.shape
        # Noetic integer conversion
        height = int(height)
        width = int(width)
        channels = int(channels)
        descentre = 0
        rows_to_watch = 200

        aux1 = int(((height)/2)+descentre)
        aux2 = int((height)/2+(descentre+rows_to_watch))

        crop_img = cv_image[aux1:aux2][1:width]
        
        # Convert from RGB to HSV
        hsv = cv2.cvtColor(crop_img, cv2.COLOR_BGR2HSV)
        
        # Define the Yellow Colour in HSV Range
        if self._star_colour in self.star_HSV_colour_db:
            color_hsv_array = self.star_HSV_colour_db[self._star_colour]
            upper_hsv_color , lower_hsv_color = self.generate_upper_lower(color_hsv_array)

            # Threshold the HSV image to get only yellow colors
            mask = cv2.inRange(hsv, lower_hsv_color, upper_hsv_color)
            
            # Calculate centroid of the blob of binary image using ImageMoments
            m = cv2.moments(mask, False)
            try:
                cx, cy = m['m10']/m['m00'], m['m01']/m['m00']
            except ZeroDivisionError:
                cy, cx = height/2, width/2
            
            
            # Bitwise-AND mask and original image
            res = cv2.bitwise_and(crop_img,crop_img, mask= mask)
            
            # Draw the centroid in the resultut image
            # cv2.circle(img, center, radius, color[, thickness[, lineType[, shift]]]) 
            cv2.circle(res,(int(cx), int(cy)), 10,(0,0,255),-1)

            cv2.imshow("Original", cv_image)
            cv2.imshow("HSV", hsv)
            cv2.imshow("MASK", mask)
            cv2.imshow("RES", res)
            
            cv2.waitKey(1)
            
            
            error_x = cx - width / 2
            twist_object = Twist()
            twist_object.linear.x = 0.2
            twist_object.angular.z = -error_x / 100
            rospy.loginfo("ANGULAR VALUE SENT===>"+str(twist_object.angular.z))
            # Make it start turning
            self.movekobuki_object.move_robot(twist_object)
        else:
            print("Colour not in database=="+str(self._star_colour))
        
    def clean_up(self):
        self.movekobuki_object.clean_class()
        cv2.destroyAllWindows()
        
        

def main():
    rospy.init_node('star_following_node', anonymous=True)
    
    
    star_follower_object = StarFollower(star_colour="red", color_range_delta=20)
   
    rate = rospy.Rate(5)
    ctrl_c = False
    def shutdownhook():
        # works better than the rospy.is_shut_down()
        star_follower_object.clean_up()
        rospy.loginfo("shutdown time!")
        ctrl_c = True
    
    rospy.on_shutdown(shutdownhook)
    
    while not ctrl_c:
        rate.sleep()

    
    
if __name__ == '__main__':
    main()
