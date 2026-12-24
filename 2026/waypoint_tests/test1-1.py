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
tello.move_up(70)   # 130cm 높이까지 추가 상승
time.sleep(2)


# 직진 476cm
tello.move_forward(130)
time.sleep(1)
tello.move_down(50)
tello.move_forward(130)
# 오른쪽 90도 후 1m
tello.rotate_clockwise(90)
tello.move_forward(50)
tello.move_up(50)
tello.move_forward(175)


# 착륙
tello.move_down(60)
time.sleep(1)
tello.land()
print("완료!")