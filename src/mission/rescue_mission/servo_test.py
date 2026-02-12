import time
from board import SCL, SDA
import busio
from adafruit_pca9685 import PCA9685
from adafruit_motor import servo

# I2C 설정
i2c_bus = busio.I2C(SCL, SDA)

# PCA9685 초기화
pca = PCA9685(i2c_bus)
pca.frequency = 50  # 서보모터는 보통 50Hz

# 서보 객체 생성 (채널 0에 연결된 경우)
my_servo = servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)

# 예: 0도 → 90도 → 180도
my_servo.angle = 0
time.sleep(1)
my_servo.angle = 90
time.sleep(1)
my_servo.angle = 180
time.sleep(1)

# PWM 출력 중단 (정지)
pca.channels[0].duty_cycle = 0
# 또는: pca.deinit()

