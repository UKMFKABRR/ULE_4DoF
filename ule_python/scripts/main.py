#!/usr/bin/env python
# license removed for brevity
import rospy
from std_msgs.msg import Float64
import math
import cv2
import mediapipe as mp
import numpy as np
mp_drawing = mp.solutions.drawing_utils
mp_pose = mp.solutions.pose

cap = cv2.VideoCapture(0)

## Setup mediapipe instance
with mp_pose.Pose(min_detection_confidence=0.5, min_tracking_confidence=0.5) as pose:
    while cap.isOpened():
        ret, frame = cap.read()

        # Recolor image to RGB
        image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image.flags.writeable = False

        # Make detection
        results = pose.process(image)

        # Recolor back to BGR
        image.flags.writeable = True
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)


        def calculate_angle(a, b, c):
            a = np.array(a)  # First
            b = np.array(b)  # Mid
            c = np.array(c)  # End

            radians = np.arctan2(c[1] - b[1], c[0] - b[0]) - np.arctan2(a[1] - b[1], a[0] - b[0])
            angle1 = np.abs(radians * 180.0 / np.pi)

            if angle1 > 180.0:
               angle1 = 360 - angle1


            return angle1

            angle2 = np.abs(radians * 180.0 / np.pi)

            if angle2 > 180.0:
                angle2 = 360 - angle2

            return angle2

            angle3 = np.abs(radians * 180.0 / np.pi)

            if angle3 > 180.0:
                angle3 = 360 - angle3

            return angle3

            # Extract landmarks
        try:
            landmarks = results.pose_landmarks.landmark

            # Get coordinates
            shoulder = [landmarks[mp_pose.PoseLandmark.LEFT_SHOULDER.value].x,
                        landmarks[mp_pose.PoseLandmark.LEFT_SHOULDER.value].y]
            elbow = [landmarks[mp_pose.PoseLandmark.LEFT_ELBOW.value].x,
                     landmarks[mp_pose.PoseLandmark.LEFT_ELBOW.value].y]
            wrist = [landmarks[mp_pose.PoseLandmark.LEFT_WRIST.value].x,
                     landmarks[mp_pose.PoseLandmark.LEFT_WRIST.value].y]
            hip = [landmarks[mp_pose.PoseLandmark.LEFT_HIP.value].x,
                   landmarks[mp_pose.PoseLandmark.LEFT_HIP.value].y]
            pinky = [landmarks[mp_pose.PoseLandmark.LEFT_PINKY.value].x,
                   landmarks[mp_pose.PoseLandmark.LEFT_PINKY.value].y]

            # Calculate angle ELBOW
            angle1 = calculate_angle(shoulder,elbow,wrist)
            angle1 = round(angle1)
            # Calculate angle SHOULDER
            angle2 = calculate_angle(elbow, shoulder, hip)
            angle2 = round(angle2)
            # Calculate angle WRIST
            angle3 = 180 - calculate_angle(pinky, wrist, elbow)
            angle3 = round(angle3)
            
            # Visualize angle ELBOW
            cv2.putText(image, str(angle1),
                        tuple(np.multiply(elbow, [640, 480]).astype(int)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA
                        )
            # Visualize angle SHOULDER
            cv2.putText(image, str(angle2),
                        tuple(np.multiply(shoulder, [640, 480]).astype(int)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA
                        )
            # Visualize angle WRIST
            cv2.putText(image, str(angle3),
                        tuple(np.multiply(wrist, [640, 480]).astype(int)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA
                        )
       
            
            pub1 = rospy.Publisher('/ule_assembly_controller/Rev1_position_controller/command', Float64, queue_size=10)
            pub2 = rospy.Publisher('/ule_assembly_controller/Rev3_position_controller/command', Float64, queue_size=10)
            pub3 = rospy.Publisher('/ule_assembly_controller/Rev4_position_controller/command', Float64, queue_size=10)
            rospy.init_node('ule_talker', anonymous=True)
            rate = rospy.Rate(10) # 10hz
            pi=22/7
            #while not rospy.is_shutdown():
            position1=-(angle2-20)*(pi/180)
            rospy.loginfo(position1)
            rospy.loginfo(angle2)
            pub1.publish(position1)
            position2=(angle1-90)*(pi/180)
            rospy.loginfo(position2)
            rospy.loginfo(angle1)
            pub2.publish(position2)
            position3=angle3*(pi/180)
            rospy.loginfo(position3)
            rospy.loginfo(angle3)
            pub3.publish(position3)
            rate.sleep()
                
               
        except:
            pass
        # Render detections
        mp_drawing.draw_landmarks(image, results.pose_landmarks, mp_pose.POSE_CONNECTIONS,
                                  mp_drawing.DrawingSpec(color=(245, 117, 66), thickness=2, circle_radius=2),
                                  mp_drawing.DrawingSpec(color=(245, 66, 230), thickness=2, circle_radius=2)
                                  )

        cv2.imshow('Mediapipe Feed', image)

        if cv2.waitKey(10) & 0xFF == ord('q'):
            break




        
cap.release()
cv2.destroyAllWindows()

