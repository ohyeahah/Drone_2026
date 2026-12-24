from simple_pid import PID
import time


class ForwardObstaclePID:
    """전방 카메라 기반 장애물 통과를 위한 PID 제어기.

    픽셀 오차를 입력받아 드론의 좌우(roll)와 상하(throttle)를 제어합니다.
    전후(pitch)는 호출부에서 forward_speed로 직접 지정합니다.
    """

    # 좌우 정렬 (roll): 픽셀 오차 → RC roll 명령
    LATERAL_KP = 0.05
    LATERAL_KI = 0.003
    LATERAL_KD = 0.015

    # 상하 정렬 (throttle): 픽셀 오차 → RC throttle 명령
    VERTICAL_KP = 0.05
    VERTICAL_KI = 0.003
    VERTICAL_KD = 0.015

    OUTPUT_LIMITS = (-25, 25)
    ALIGNED_THRESHOLD = 25   # 정렬 판정 픽셀 오차

    def __init__(self, drone):
        self.drone = drone
        self.pid_lateral = PID(
            self.LATERAL_KP, self.LATERAL_KI, self.LATERAL_KD,
            setpoint=0, output_limits=self.OUTPUT_LIMITS
        )
        self.pid_vertical = PID(
            self.VERTICAL_KP, self.VERTICAL_KI, self.VERTICAL_KD,
            setpoint=0, output_limits=self.OUTPUT_LIMITS
        )
        self._last_time = None

    def compute_dt(self):
        if self._last_time is None:
            self._last_time = time.time()
            return 0.05
        now = time.time()
        dt = now - self._last_time
        self._last_time = now
        return dt if dt > 0 else 0.05

    def init_dt(self):
        self._last_time = None

    def align(self, dx, dy, forward_speed=0, dt=0.05):
        """장애물 중심과의 픽셀 오차로 드론 정렬.

        dx: 수평 오차 (양수=오른쪽)
        dy: 수직 오차 (양수=아래)
        forward_speed: 전진 RC 값 (0=정지, 양수=전진)
        """
        roll = int(self.pid_lateral(dx, dt))
        # dy 양수(아래)이면 throttle 음수(하강)가 되면 안 되므로 부호 반전
        throttle = int(-self.pid_vertical(dy, dt))
        self.drone.send_rc_control(roll, int(forward_speed), throttle, 0)

    def is_aligned(self, dx, dy):
        return abs(dx) < self.ALIGNED_THRESHOLD and abs(dy) < self.ALIGNED_THRESHOLD

    def reset(self):
        self.pid_lateral.reset()
        self.pid_vertical.reset()
        self._last_time = None
