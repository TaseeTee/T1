import json
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import String


class Markers(Node):
    def __init__(self):
        super().__init__("course_markers")
        cv2.setNumThreads(1)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create") else cv2.aruco.DetectorParameters()
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters) if hasattr(cv2.aruco, "ArucoDetector") else None
        self.result = self.create_publisher(String, "/aruco/detections", 10)
        for camera in ("camera", "camera_left", "camera_right", "camera_chin", "camera_rearDown"):
            self.create_subscription(Image, "/" + camera + "/image_raw", self.detect, QoSProfile(depth=1))

    def detect(self, msg):
        if msg.encoding != "rgb8" or not msg.width or not msg.height:
            return
        if msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step:
            return
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        pixels = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        gray = cv2.cvtColor(pixels, cv2.COLOR_RGB2GRAY)
        if self.detector is not None:
            _, ids, _ = self.detector.detectMarkers(gray)
        else:
            _, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        if ids is not None:
            self.result.publish(String(data=json.dumps({"ids": sorted(set(ids.flatten().tolist()))})))


if __name__ == "__main__":
    rclpy.init()
    rclpy.spin(Markers())
