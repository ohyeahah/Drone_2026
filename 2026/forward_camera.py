import cv2
import numpy as np

# 장애물 크기 비율 (가로 80 : 높이 50 = 1.6)
OBSTACLE_ASPECT_RATIO = 80 / 50
ASPECT_TOLERANCE = 0.5
MIN_RECT_AREA = 800
APPROX_EPSILON = 0.04

FRAME_WIDTH = 960
FRAME_HEIGHT = 720


class ForwardCameraProcessor:
    """전방 카메라 프레임을 처리하여 직사각형 장애물을 검출합니다."""

    def __init__(self, frame_width=FRAME_WIDTH, frame_height=FRAME_HEIGHT):
        self.frame_width = frame_width
        self.frame_height = frame_height
        self.target_point = None       # 장애물 중심 (px, py)
        self.obstacle_detected = False

    def process_frame(self, frame):
        """프레임에서 80×50 비율 사각형 장애물을 검출합니다."""
        if frame is None:
            return

        show_frame = frame.copy()

        # 전방 카메라는 RGB 변환된 상태로 들어옴
        if len(frame.shape) == 3 and frame.shape[2] == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        else:
            gray = frame

        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 30, 100)

        # 엣지 확장으로 끊긴 선 연결
        kernel = np.ones((3, 3), np.uint8)
        edges = cv2.dilate(edges, kernel, iterations=1)

        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_rect = None
        best_area = 0

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < MIN_RECT_AREA:
                continue

            epsilon = APPROX_EPSILON * cv2.arcLength(cnt, True)
            approx = cv2.approxPolyDP(cnt, epsilon, True)

            if len(approx) == 4:
                x, y, w, h = cv2.boundingRect(approx)
                if h == 0:
                    continue
                aspect = w / h
                if abs(aspect - OBSTACLE_ASPECT_RATIO) < ASPECT_TOLERANCE:
                    if area > best_area:
                        best_area = area
                        best_rect = approx

        if best_rect is not None:
            M = cv2.moments(best_rect)
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                self.target_point = (cx, cy)
                self.obstacle_detected = True
                cv2.drawContours(show_frame, [best_rect], -1, (0, 255, 0), 3)
                cv2.circle(show_frame, (cx, cy), 8, (0, 0, 255), -1)
                dx, dy = self.get_pixel_error()
                cv2.putText(show_frame, f"Obstacle dx:{dx} dy:{dy}",
                            (cx + 10, cy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            else:
                self._clear_detection()
        else:
            self._clear_detection()

        # 프레임 중심 십자선
        fc_x, fc_y = self.frame_width // 2, self.frame_height // 2
        cv2.drawMarker(show_frame, (fc_x, fc_y), (255, 0, 0), cv2.MARKER_CROSS, 40, 2)

        status = "DETECTED" if self.obstacle_detected else "SEARCHING"
        cv2.putText(show_frame, f"[FORWARD] {status}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        cv2.imshow("ForwardCamera", show_frame)
        cv2.waitKey(1)

    def _clear_detection(self):
        self.target_point = None
        self.obstacle_detected = False

    def get_pixel_error(self):
        """프레임 중심 대비 장애물 중심의 픽셀 오차 (dx, dy) 반환.
        dx 양수=오른쪽, dy 양수=아래쪽."""
        if self.target_point is None:
            return None
        dx = self.target_point[0] - self.frame_width // 2
        dy = self.target_point[1] - self.frame_height // 2
        return dx, dy

    def reset(self):
        self._clear_detection()
