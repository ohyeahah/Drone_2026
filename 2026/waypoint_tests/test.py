from djitellopy import Tello
import time

tello = Tello()
tello.connect()
print(f"배터리: {tello.get_battery()}% | 온도: {tello.get_temperature()}도")

if tello.get_battery() < 20:
    print("배터리 부족! 충전이 필요합니다.")
    exit()

tello.takeoff()
time.sleep(5)
tello.move_up(40)
time.sleep(2)

# 이륙 후 로그 잠깐 확인 (5초)
print(f"고도: {tello.get_height()}cm | "
        f"배터리: {tello.get_battery()}% | "
        f"피치: {tello.get_pitch()} | "
        f"롤: {tello.get_roll()} | "
        f"요: {tello.get_yaw()}")

tello.rotate_counter_clockwise(5)
time.sleep(1)

tello.move_forward(160)
time.sleep(1)

tello.rotate_counter_clockwise(5)
time.sleep(1)

tello.move_down(20)
time.sleep(1)

tello.move_forward(60)
time.sleep(1)

tello.rotate_clockwise(100)
time.sleep(1)

tello.move_forward(50)
time.sleep(1)

tello.move_up(20)
time.sleep(1)

tello.move_forward(170)
time.sleep(1)

tello.move_down(50)
tello.land()