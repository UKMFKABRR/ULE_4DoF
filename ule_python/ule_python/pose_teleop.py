"""Drive the exoskeleton from a webcam with MediaPipe Pose (port of main.py).

The left shoulder, elbow and wrist angles are measured from the camera image
and sent as joint targets to the joint_commander node:

    Rev1 (shoulder) <- shoulder angle (elbow-shoulder-hip) - 20 deg, sign flipped
    Rev3 (elbow)    <- elbow angle (shoulder-elbow-wrist) - 90 deg
    Rev4 (wrist)    <- 180 deg - angle (pinky-wrist-elbow)

Changes from the ROS1 script: the publishers and node are created once
(not on every frame), the camera runs on a ROS timer, targets are smoothed,
and the joint_commander clamps them to the joint limits.

Needs:  pip install mediapipe opencv-python
    ros2 run ule_python pose_teleop
    ros2 run ule_python pose_teleop --ros-args -p camera_index:=1 -p side:=right
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ule_python.pose_math import LowPassFilter, angles_to_joint_targets, body_angles
from ule_python.targets import TARGET_TOPIC, make_target_msg


class PoseTeleop(Node):

    def __init__(self):
        super().__init__('pose_teleop')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('side', 'left')
        self.declare_parameter('rate', 30.0)
        self.declare_parameter('smoothing', 0.3)     # 1.0 = no smoothing
        self.declare_parameter('show_window', True)
        self.declare_parameter('min_visibility', 0.5)

        try:
            import cv2
            import mediapipe as mp
        except ImportError as exc:
            raise SystemExit(
                f'pose_teleop needs OpenCV and MediaPipe ({exc}). '
                'Install them with: pip install mediapipe opencv-python')
        self.cv2 = cv2
        self.mp_pose = mp.solutions.pose
        self.mp_drawing = mp.solutions.drawing_utils

        side = self.get_parameter('side').value.upper()
        if side not in ('LEFT', 'RIGHT'):
            raise SystemExit('side must be "left" or "right"')
        lm = self.mp_pose.PoseLandmark
        self.ids = {part: getattr(lm, f'{side}_{part}').value
                    for part in ('SHOULDER', 'ELBOW', 'WRIST', 'HIP', 'PINKY')}

        self.show_window = bool(self.get_parameter('show_window').value)
        self.min_visibility = float(self.get_parameter('min_visibility').value)
        self.filter = LowPassFilter(float(self.get_parameter('smoothing').value))

        index = int(self.get_parameter('camera_index').value)
        self.cap = cv2.VideoCapture(index)
        if not self.cap.isOpened():
            raise SystemExit(f'Could not open camera {index}')
        self.pose = self.mp_pose.Pose(min_detection_confidence=0.5, min_tracking_confidence=0.5)

        self.pub = self.create_publisher(JointState, TARGET_TOPIC, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.on_timer)
        self.get_logger().info(f'Tracking the {side.lower()} arm from camera {index}')

    def on_timer(self):
        cv2 = self.cv2
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Camera frame not received', throttle_duration_sec=2.0)
            return

        image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image.flags.writeable = False
        results = self.pose.process(image)
        image.flags.writeable = True
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

        if results.pose_landmarks:
            landmarks = results.pose_landmarks.landmark
            visible = all(landmarks[i].visibility >= self.min_visibility
                          for i in self.ids.values())
            if visible:
                pts = {part: (landmarks[i].x, landmarks[i].y) for part, i in self.ids.items()}
                elbow, shoulder, wrist = body_angles(
                    pts['SHOULDER'], pts['ELBOW'], pts['WRIST'], pts['HIP'], pts['PINKY'])
                targets = self.filter(angles_to_joint_targets(elbow, shoulder, wrist))
                self.pub.publish(make_target_msg(self, targets))

                if self.show_window:
                    h, w = image.shape[:2]
                    for part, value in (('ELBOW', elbow), ('SHOULDER', shoulder),
                                        ('WRIST', wrist)):
                        x, y = pts[part]
                        cv2.putText(image, str(round(value)), (int(x * w), int(y * h)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2,
                                    cv2.LINE_AA)

            if self.show_window:
                self.mp_drawing.draw_landmarks(
                    image, results.pose_landmarks, self.mp_pose.POSE_CONNECTIONS,
                    self.mp_drawing.DrawingSpec(color=(245, 117, 66), thickness=2,
                                                circle_radius=2),
                    self.mp_drawing.DrawingSpec(color=(245, 66, 230), thickness=2,
                                                circle_radius=2))

        if self.show_window:
            cv2.imshow('ULE pose tracking (q to quit)', image)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                raise KeyboardInterrupt

    def destroy_node(self):
        self.cap.release()
        self.pose.close()
        if self.show_window:
            self.cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PoseTeleop()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
