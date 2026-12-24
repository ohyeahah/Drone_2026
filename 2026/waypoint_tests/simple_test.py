from djitellopy import Tello
import time

tello = Tello()
tello.connect()
print(f"배터리: {tello.get_battery()}% | 온도: {tello.get_temperature()}도")

if tello.get_battery() < 20:
    print("배터리 부족! 충전이 필요합니다.")
    exit()

# 1단계 이륙 (안정적인 2단계 이륙)
tello.takeoff()
time.sleep(5)
tello.move_up(40)   # 130cm 높이까지 추가 상승
time.sleep(2)

tello.rotate_counter_clockwise(10)

tello.move_forward(150)
time.sleep(1)
tello.move_down(20)
time.sleep(1)

tello.rotate_clockwise(50)

time.sleep(1)

tello.land()