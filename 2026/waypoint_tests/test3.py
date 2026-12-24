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

tello.rotate_counter_clockwise(8)

tello.move_forward(200)
time.sleep(1)

tello.rotate_clockwise(55)
time.sleep(1)
tello.move_down(40)
tello.move_forward(65)
time.sleep(1)

tello.rotate_clockwise(50)
time.sleep(1)
tello.move_up(77)
time.sleep(1)
tello.move_forward(200)
time.sleep(1)

tello.move_down(60)
time.sleep(1)
tello.land()
print("완료!")