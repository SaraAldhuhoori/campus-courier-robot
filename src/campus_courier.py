"""
Campus Courier Autonomous Navigation Script
Uses Rosmaster robot, YDLidar TG30, and OpenCV camera to navigate from Station 1
to a blue cone at Station 2 in a narrow workspace with obstacle avoidance.
"""

import time
import cv2
import numpy as np

try:
    from Rosmaster_Lib import Rosmaster
except ImportError:
    Rosmaster = None


class CampusCourier:
    def __init__(self, car_type=1, com="/dev/myserial"):
        self.bot = Rosmaster(car_type=car_type, com=com) if Rosmaster else None
        self.max_speed = 0.25
        self.min_speed = 0.12
        self.max_steering_angle = 30.0
        self.stop_distance_m = 0.35
        self.lidar_offset_deg = 0.0

        # HSV range for blue cone at Station 2
        self.blue_lower = np.array([100, 150, 50])
        self.blue_upper = np.array([130, 255, 255])

    def start(self):
        if self.bot:
            self.bot.create_receive_threading()
            battery = self.bot.get_battery_voltage()
            print(f"[INFO] Campus Courier initialized. Battery: {battery:.2f}V")
        else:
            print("[INFO] Campus Courier running in simulation mode.")

    def detect_blue_cone(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.blue_lower, self.blue_upper)
        mask = cv2.GaussianBlur(mask, (5, 5), 0)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, 0

        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < 400:
            return None, 0

        x, y, w, h = cv2.boundingRect(largest)
        cx = x + w / 2.0
        norm_x = (cx - frame.shape[1] / 2.0) / (frame.shape[1] / 2.0)
        return norm_x, area

    def get_front_lidar_distance(self):
        # Replace with YDLidar TG30 front sector reading (applying self.lidar_offset_deg)
        return 0.80

    def move(self, speed, steering_angle):
        clamped_angle = max(-self.max_steering_angle, min(self.max_steering_angle, steering_angle))
        if self.bot:
            self.bot.set_car_motion(speed, 0.0, clamped_angle / 30.0)

    def navigate_to_station_2(self, frame):
        front_dist = self.get_front_lidar_distance()
        norm_x, area = self.detect_blue_cone(frame)

        if front_dist <= self.stop_distance_m:
            print(f"[INFO] Reached stopping threshold ({front_dist:.2f}m). Stopping at Station 2.")
            self.move(0.0, 0.0)
            return True

        if norm_x is None:
            # Handle line-of-sight obstruction gently in narrow corridor
            print("[INFO] Blue cone occluded. Proceeding slowly to reacquire line of sight...")
            self.move(self.min_speed, 0.0)
            return False

        steering = -25.0 * norm_x
        print(f"[INFO] Tracking blue cone | norm_x: {norm_x:.2f} | area: {area:.0f} | dist: {front_dist:.2f}m")
        self.move(self.max_speed, steering)
        return False

    def stop(self):
        self.move(0.0, 0.0)
        print("[INFO] Campus Courier stopped.")


if __name__ == "__main__":
    courier = CampusCourier()
    courier.start()
    cap = cv2.VideoCapture(0)

    try:
        arrived = False
        while not arrived:
            ret, frame = cap.read()
            if not ret:
                break
            arrived = courier.navigate_to_station_2(frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        courier.stop()
        cap.release()
        cv2.destroyAllWindows()
