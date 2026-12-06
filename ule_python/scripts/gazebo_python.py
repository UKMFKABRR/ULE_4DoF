#!/usr/bin/env python
# license removed for brevity
import rospy
from std_msgs.msg import Float64
import math

def talker():
    pub = rospy.Publisher('/ule_assembly_controller/Rev1_position_controller/command', Float64, queue_size=10)
    rospy.init_node('ule_talker', anonymous=True)
    rate = rospy.Rate(10) # 10hz
    i = 0
    pi=22/7
    while not rospy.is_shutdown():
        #position = angle1*(pi/180)
        position = math.sin(i)
        #position = 0              #reset to origin
        rospy.loginfo(position)
        pub.publish(position)
        rate.sleep()
        i -= 0.01

if __name__ == '__main__':
    try:
        talker()
    except rospy.ROSInterruptException:
        pass
