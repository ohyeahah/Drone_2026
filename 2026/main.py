from telloController import TelloController
import time
import cv2
import numpy as np
from camera_calibration.camera_tranceform import CameraTransform
from pid_controller import DronePIDController
from forward_camera import ForwardCameraProcessor
from forward_pid_controller import ForwardObstaclePID
import math

tello = TelloController()
cam = CameraTransform("camera_calibration/camera_params.yaml")

WHITE_THRESHOLD = 250
WHITE_THRESHOLD_CONT = 150
ELLIPSIS_AREA_RATIO_RANGE = (0.6, 1.4)
ELLIPSIS_ASPECT_RATIO_THRESHOLD = 1.35
ELLIPSIS_SIZE_THRESHOLD = 50

TARGET_ERROR_THRESHOLD = 0.15   # 목표 오차 임계값 (cm)
TARGET_ERROR_THRESHOLD_CONT = 0.025  # 컨투어 모드에서의 목표 오차 임계값 (cm)

COUNTOUR_HEIGHT = 50

HOLD_TIME = 0.6

target_point = None

tracking_mode = "init"  # "ellipse" or "contour"

# 전방 카메라 장애물 탐지용 전역 프로세서
forward_proc = ForwardCameraProcessor()


def forward_frame_callback(frame):
    """전방 카메라 프레임 콜백: 장애물(80×50 사각형)을 검출합니다."""
    forward_proc.process_frame(frame)

def ellipse_aspect_ratio(ellipse):
    """타원의 장축과 단축 비율을 계산합니다."""
    major_axis = max(ellipse[1][0], ellipse[1][1])
    minor_axis = min(ellipse[1][0], ellipse[1][1])
    return major_axis / minor_axis if minor_axis > 0 else 0

def frame_callback(frame):
    """프레임 콜백 함수, 드론의 카메라 영상 처리 및 타겟 추적을 수행합니다."""
    target = None

    white_threshold = WHITE_THRESHOLD
    if tracking_mode == "contour":
        white_threshold = WHITE_THRESHOLD_CONT
    if frame is None:
        return

    gray = frame[:, :, 0]
    _, binary_frame = cv2.threshold(gray, white_threshold, 255, cv2.THRESH_BINARY)
    
    show_frame = np.copy(frame)

    contours, _ = cv2.findContours(binary_frame, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    eclipses = []

    if tracking_mode == "ellipse":
        # 타원 검출 및 타원에 가까운 것만 남기기
        for cnt in contours:
            if len(cnt) >= 5:
                ellipse = cv2.fitEllipse(cnt)
                contour_area = cv2.contourArea(cnt)
                ellipse_area = np.pi * (ellipse[1][0]/2) * (ellipse[1][1]/2)
                area_ratio = contour_area / ellipse_area if ellipse_area > 0 else 0
                # 타원의 면적 비율과 장축/단축 비율을 기준으로 필터링
                # 타원의 면적 비율이 ELLIPSIS_AREA_RATIO_RANGE 범위 내에 있고,
                # 타원의 장축/단축 비율이 ELLIPSIS_ASPECT_RATIO_THRESHOLD 이하이며,
                # 컨투어 면적이 ELLIPSIS_SIZE_THRESHOLD 이상인 경우에만 타원으로 간주
                if ELLIPSIS_AREA_RATIO_RANGE[0] < area_ratio < ELLIPSIS_AREA_RATIO_RANGE[1] and \
                        ellipse_aspect_ratio(ellipse) < ELLIPSIS_ASPECT_RATIO_THRESHOLD and \
                        contour_area > ELLIPSIS_SIZE_THRESHOLD:
                    eclipses.append(ellipse)

        global target_point
        target = None
        target_point = None
        if eclipses:
            target = max(eclipses, key=lambda e: e[1][0] * e[1][1])  # 가장 큰 타원을 목표로 설정
    elif tracking_mode == "contour":
        target = max(contours, key=cv2.contourArea, default=None)


    if target is not None:
        if tracking_mode == "ellipse":
            target_point = (int(target[0][0]), int(target[0][1]))
        elif tracking_mode == "contour":
            M = cv2.moments(target)
            if M["m00"] != 0:
                target_point = (int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"]))

        if target_point is not None:
            cv2.circle(show_frame, target_point, 5, (0, 0, 255), -1)

    # 타원과 컨투어를 그리기
    for ellipse in eclipses:
        cv2.ellipse(show_frame, ellipse, (0, 255, 0), 2)
    cv2.drawContours(show_frame, contours, -1, (255, 0, 0), 1)

    cv2.putText(show_frame, f"{tracking_mode}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    #cv2.imshow("show_frame", show_frame)

def main():
    global target_point, tracking_mode
    tello.start(motor_on=False)
    tello.set_video_bitrate(tello.BITRATE_1MBPS)
    tello.set_video_fps(tello.FPS_30)
    tello.set_video_resolution(tello.RESOLUTION_480P)
    tello.setUpVideo(show_video=True, camera_direction=TelloController.CAMERA_DOWNWARD, frame_callback=frame_callback)
    tello.printInfo()
    while not tello.can_read_frame():
        time.sleep(0.1)
    print("드론 연결 성공")
    tello.set_speed(50)
    if not tello.can_flight():
        return
    
    start_time = time.time()
    
    tello.takeoff()
    print("이륙 완료")
    
    height = tello.get_height()
    print(f"현재 높이: {height}cm")
    tello.go_xyz_speed(0, 0, 40, 70)  # hover
    print("호버링 완료")
    time.sleep(1.2)

    height = tello.get_height()
    print(f"현재 높이: {height}cm")
    tello.go_xyz_speed(80, -15, 30, 90)  # waypoint 1
    print("waypoint 1 도달")
    time.sleep(0.5)

    height = tello.get_height()
    print(f"현재 높이: {height}cm")
    tello.go_xyz_speed(150, 0, -70, 90) # waypoint 2
    print("waypoint 2 도달")

    tello.rotate_clockwise(90)
    print("90도 회전 완료")
    time.sleep(0.5)

    height = tello.get_height()
    print(f"현재 높이: {height}cm")
    tello.go_xyz_speed(80, -28, 70, 90) # waypoint 3
    print("waypoint 3 도달")

    # ── 전방 카메라로 전환 ──────────────────────────────────────
    print("전방 카메라로 전환 중...")
    forward_proc.reset()
    tello.set_frame_callback(forward_frame_callback)
    tello.set_video_direction(TelloController.CAMERA_FORWARD)
    time.sleep(1.5)  # 카메라 전환 안정화 대기

    # ── 장애물 탐지 & 정렬 & 통과 ──────────────────────────────
    fwd_pid = ForwardObstaclePID(tello)
    fwd_pid.init_dt()

    APPROACH_SPEED = 15          # 탐색/정렬 중 전진 RC 값
    PASS_SPEED = 50              # 통과 시 전진 RC 값
    PASS_DURATION = 2.5          # 장애물 통과에 걸리는 시간(초) — 조정 필요
    ALIGN_HOLD_COUNT = 8         # 정렬 판정 연속 프레임 수
    OBSTACLE_TIMEOUT = 25.0      # 장애물 탐지 타임아웃(초)

    obstacle_phase = "approach"  # approach → align → pass → done
    align_count = 0
    phase_start = time.time()
    obstacle_found_once = False

    print("장애물 탐색 시작 (전방 카메라)")

    while obstacle_phase != "done":
        dt = fwd_pid.compute_dt()

        if time.time() - phase_start > OBSTACLE_TIMEOUT:
            print("장애물 탐지 타임아웃 — 전진 계속")
            tello.send_rc_control(0, 0, 0, 0)
            obstacle_phase = "done"
            break

        if obstacle_phase == "approach":
            if forward_proc.obstacle_detected:
                obstacle_found_once = True
                obstacle_phase = "align"
                align_count = 0
                fwd_pid.init_dt()
                print("장애물 감지 — 정렬 시작")
            else:
                # 장애물 미감지 시 천천히 전진
                tello.send_rc_control(0, APPROACH_SPEED, 0, 0)

        elif obstacle_phase == "align":
            if forward_proc.obstacle_detected:
                err = forward_proc.get_pixel_error()
                if err is not None:
                    dx, dy = err
                    if fwd_pid.is_aligned(dx, dy):
                        align_count += 1
                        fwd_pid.align(dx, dy, forward_speed=0, dt=dt)
                        print(f"정렬 중 ({align_count}/{ALIGN_HOLD_COUNT}) dx={dx} dy={dy}")
                        if align_count >= ALIGN_HOLD_COUNT:
                            obstacle_phase = "pass"
                            phase_start = time.time()
                            fwd_pid.reset()
                            print("정렬 완료 — 장애물 통과 시작")
                    else:
                        align_count = 0
                        # 정렬하면서 천천히 접근
                        fwd_pid.align(dx, dy, forward_speed=APPROACH_SPEED, dt=dt)
                        print(f"정렬 조정 중 dx={dx} dy={dy}")
            else:
                # 정렬 중 장애물을 잃은 경우 다시 탐색
                obstacle_phase = "approach"
                align_count = 0
                print("장애물 소실 — 재탐색")

        elif obstacle_phase == "pass":
            elapsed_pass = time.time() - phase_start
            if elapsed_pass < PASS_DURATION:
                # 통과 중: 전방 카메라가 있으면 정렬 유지하며 전진, 없으면 직진
                if forward_proc.obstacle_detected:
                    err = forward_proc.get_pixel_error()
                    if err is not None:
                        dx, dy = err
                        fwd_pid.align(dx, dy, forward_speed=PASS_SPEED, dt=dt)
                else:
                    tello.send_rc_control(0, PASS_SPEED, 0, 0)
            else:
                tello.send_rc_control(0, 0, 0, 0)
                obstacle_phase = "done"
                print("장애물 통과 완료")

        time.sleep(0.05)

    tello.send_rc_control(0, 0, 0, 0)
    time.sleep(0.3)

    # ── 나머지 거리 이동 (총 142cm 중 통과 이후 잔여분) ──────────
    # PASS_SPEED(50) × PASS_DURATION(2.5s) ≈ 125cm 이동
    # 잔여 약 17cm를 추가로 전진 (실제 환경에 맞게 조정)
    REMAINING_DIST = 17
    print(f"잔여 거리 {REMAINING_DIST}cm 이동")
    tello.go_xyz_speed(REMAINING_DIST, 0, 0, 50)
    print("waypoint 4 도달")

    fly_time = time.time()
    print(f" 비행 시간: {fly_time - start_time:.2f}초")

    # ── 하향 카메라로 재전환 ────────────────────────────────────
    print("하향 카메라로 전환 중...")
    tello.set_frame_callback(frame_callback)
    tello.set_video_direction(TelloController.CAMERA_DOWNWARD)
    time.sleep(1.5)  # 카메라 전환 안정화 대기
    print("하향 카메라 전환 완료 — 착지 시작")

    # 착륙
    print("착륙진행")
    print(f"현재 높이: {height}cm")
    holdtime = HOLD_TIME
    tracking_mode = "ellipse"
    current_holdtime = holdtime
    pid = DronePIDController(tello)
    pid.init_dt()

    while tracking_mode != "land":
        height = tello.get_height()
        height = max(height, 20)
        if height <= COUNTOUR_HEIGHT:
            tracking_mode = "contour"
        print(f"현재 높이: {height}cm")
        if target_point is not None:
            u, v = target_point
            X, Y = cam.uv_to_cm(u, v, height, undistort=True)
            dt = pid.compute_dt()
            if dt == 0:
                time.sleep(0.01)
                continue
            error = math.sqrt(X**2 + Y**2) / height
            if error > (TARGET_ERROR_THRESHOLD if tracking_mode != "contour" else TARGET_ERROR_THRESHOLD_CONT):
                # 목표 위치가 너무 멀면 PID 제어
                current_holdtime = holdtime
                print(f"목표 위치: ({X:.2f}, {Y:.2f}) cm, 오차: {error:.2f}")
                pid.control_position(X, Y, dt=dt)
            else:
                # 목표 위치에 도달하면 holdtime 카운트다운
                current_holdtime -= dt
                print(f"목표 위치 도달, holdtime: {current_holdtime:.2f}초")
            if current_holdtime <= 0:
                # holdtime이 0 이하가 되면 드론 하강
                print("목표 위치 도달, 하강 시작")
                if tracking_mode != "contour":
                    tello.go_xyz_speed(0, 0, -50, 50)
                    pid.reset()
                    pid.init_dt()
                else:
                    tello.land()
                    pid.reset()
                    pid.init_dt()
                    tracking_mode = "land"
        else:
            time.sleep(0.001)
            continue
        
        time.sleep(0.1)

    land_time = time.time()
    
    print(f"비행 시간: {fly_time - start_time:.2f}초")
    print(f"착륙까지 걸린 시간: {land_time - start_time:.2f}초")


    time.sleep(3.0)

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("프로그램 종료")
    except Exception as e:
        print(f"오류 발생: {e}")
    finally:
        try:
            tello.land()
        except:
            pass
        tello.__del__()
        print("드론 연결 해제")