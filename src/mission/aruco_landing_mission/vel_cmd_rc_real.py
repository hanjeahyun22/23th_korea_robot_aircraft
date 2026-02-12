import numpy as np
import logging
from pymavlink import mavutil

USB = '/dev/ttyUSB0'

class MulticopterController:
    def __init__(self, master, kp=1.0, ki=0.0, kd=0.0):
        self.master = master               # ← 외부에서 받은 master 보관
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = np.zeros(4)
        self.previous_error = np.zeros(4)
    
    def pid_control(self, error, dt, axis):
        self.integral[axis] += error * dt
        derivative = (error - self.previous_error[axis]) / dt
        output = self.kp * error + self.ki * self.integral[axis] + self.kd * derivative
        self.previous_error[axis] = error
        return output
    
    def velocity_yaw_to_rc(self, vx, vy, vz, yaw, dt):

        # 기본적인 물리 파라미터
        max_rc = 2000
        min_rc = 1000
        mid_rc = 1515
        max_velocity = 30  # 최대 속도
        max_yaw_rate = 30  # 최대 yaw 각속도
        
        target_vx = 0
        target_vy = 0
        target_vz = 0
        target_yaw = 0
        
        # 오차 계산
        vx_error = target_vx - vx
        vy_error = target_vy - vy
        vz_error = target_vz - vz
        yaw_error = target_yaw - yaw


        rc_roll = self.pid_control(vy_error, dt, 0) + mid_rc
        rc_pitch = self.pid_control(vx_error, dt, 1) + mid_rc
        rc_throttle = self.pid_control(vz_error, dt, 2) + mid_rc
        rc_yaw = self.pid_control(yaw_error, dt, 3) + mid_rc
        
        # RC 값 계산
        rc_roll = np.clip(rc_roll, min_rc, max_rc)
        rc_pitch = np.clip(rc_pitch, min_rc, max_rc)
        rc_throttle = np.clip(rc_throttle, min_rc, max_rc)
        rc_yaw = np.clip(rc_yaw, min_rc, max_rc)
        
        return int(rc_roll), int(rc_pitch), int(rc_throttle), int(rc_yaw)

    def send_rc_channels(self, x_value, y_value, z_value, yaw_value):
        IGNORE = 65535
        self.master.mav.rc_channels_override_send(
            self.master.target_system,
            self.master.target_component,
            int(x_value),
            int(y_value),
            int(z_value),
            int(yaw_value),
            IGNORE, IGNORE, IGNORE, IGNORE,
            *(IGNORE for _ in range(10))
        )

# MAVLink 연결 초기화
# master = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
master = mavutil.mavlink_connection(USB, baud=57600)
master.wait_heartbeat()


def send_rc_channels(master, x, y, z, yaw):
    IGNORE = 65535
    master.mav.rc_channels_override_send(  # ← 여기 master 그대로 써야 해
        master.target_system,
        master.target_component,
        int(x),
        int(y),
        int(z),
        int(yaw),
        IGNORE, IGNORE, IGNORE, IGNORE,
        *(IGNORE for _ in range(10))
    )




if __name__ == "__main__":

    controller = MulticopterController(kp=1.2, ki=0.1, kd=0.01)

    vx = 500  # 입력 x축 속도
    vy = 100  # 입력 y축 속도
    vz = 0 # 입력 z축 속도
    yaw = 0  # 입력 yaw 각도
    dt = 0.1  # 시간 간격

    rc_values = controller.velocity_yaw_to_rc(vx, vy, vz, yaw, dt)
    print(rc_values)


