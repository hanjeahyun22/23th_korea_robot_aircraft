import numpy as np
import cv2
import cv2.aruco as aruco
import math

def euler_from_quaternion(x, y, z, w):
    """
    Convert a quaternion into euler angles (roll, pitch, yaw)
    roll is rotation around x in radians (counterclockwise)
    pitch is rotation around y in radians (counterclockwise)
    yaw is rotation around z in radians (counterclockwise)
    """
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch_y = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = math.atan2(t3, t4)

    return roll_x, pitch_y, yaw_z  # in radians


# Aruco results of position
class Aruco_Res():
    covariance_x = 0.7 #origin : 1
    covariance_z = 0.3 #origin : 1

    # aruco marker translation info. estimation states
    stat_transform_translation_x = 0
    stat_transform_translation_y = 0
    stat_transform_translation_z = 0

    # aruco marker rotation info. estimation states
    stat_transform_rotation_x = 0
    stat_transform_rotation_y = 0
    stat_transform_rotation_z = 0
    stat_transform_rotation_w = 0

    # aruco marker rotation info. sensing
    transform_translation_x = 0
    transform_translation_y = 0
    transform_translation_z = 0

    # aruco marker rotation info. sensing
    transform_rotation_x = 0
    transform_rotation_y = 0
    transform_rotation_z = 0
    transform_rotation_w = 0

    # transform_translation_dif 
    stat_transform_translation_x_dif = 0
    stat_transform_translation_y_dif = 0
    stat_transform_translation_z_dif = 0

    # transform_rotation_dif 
    stat_transform_rotation_x_dif = 0
    stat_transform_rotation_y_dif = 0
    stat_transform_rotation_z_dif = 0
    stat_transform_rotation_w_dif = 0

    # Define initial value 
    # xt : estimation (14*1)
    # zt : sensing (7*1)
    # error xt (14*1)
    # error zt (7*1)
    H = np.empty([7, 14], dtype=float)
    A = np.empty([14, 14], dtype=float)
    xt = np.empty([14, 1], dtype=float)
    Pt = np.eye(14, dtype=float)
    zt = np.empty([7, 1], dtype=float)
    omegat = covariance_x * np.eye(14, dtype=float)
    vt = covariance_z * np.eye(7, dtype=float)
    x_pre = np.empty([14, 1], dtype=float) # x_(k-1)
    P_pre = np.eye(14, dtype=float) # P_(k-1)

    def __init__(self):
        pass

    def Predict(self):
        self.x_pre = np.dot(self.A, self.xt)
        self.P_pre = np.dot(self.A, np.dot(self.Pt, self.A.transpose())) + self.omegat

    def Update(self):
        Mat1 = np.dot(self.H, np.dot(self.P_pre, self.H.transpose())) + self.vt
        Kk = np.dot(self.P_pre, np.dot(self.H.transpose(), np.linalg.inv(Mat1)))
        self.xt = self.x_pre + np.dot(Kk, (self.zt - np.dot(self.H, self.x_pre)))
        Mat2 = np.eye(14) - np.dot(Kk, self.H)
        self.Pt = np.dot(Mat2, np.dot(self.P_pre, Mat2.transpose())) \
                  + np.dot(Kk, np.dot(self.vt, Kk.transpose()))

    def Kalman_Filter(self, epochh, fps, translation_x, translation_y, translation_z, rotation_x, rotation_y, rotation_z, rotation_w):
        # Use Kalman filtering to estimate position/measurement updates 
        # Construct H matrix
        H_left = np.eye(7, dtype=float)
        H_right = np.zeros([7, 7], dtype=float)
        self.H = np.hstack((H_left, H_right))

        # construct A matrix
        A_eye = np.eye(7, dtype=float)
        A_dtime = (1 / fps)*np.eye(7, dtype=float)
        A_up = np.hstack((A_eye, A_dtime))
        A_zeros = np.zeros([7, 7], dtype=float)
        A_down = np.hstack((A_zeros, A_eye))
        self.A = np.vstack((A_up, A_down))

        # Set transform_translation, rotation
        self.transform_translation_x = translation_x
        self.transform_translation_y = translation_y
        self.transform_translation_z = translation_z
        self.transform_rotation_x = rotation_x
        self.transform_rotation_y = rotation_y
        self.transform_rotation_z = rotation_z
        self.transform_rotation_w = rotation_w

        if (epochh == 1):
            # epoch = 1, only for initial value
            self.xt = np.array([[self.transform_translation_x], [self.transform_translation_y],[self.transform_translation_z],
                       [self.transform_rotation_x], [self.transform_rotation_y], [self.transform_rotation_z],
                       [self.transform_rotation_w], [0], [0], [0], [0], [0], [0], [0]])
            self.Predict()
            # assign/write

            self.stat_transform_translation_x = self.x_pre[0, 0]
            self.stat_transform_translation_y = self.x_pre[1, 0]
            self.stat_transform_translation_z = self.x_pre[2, 0]
            self.stat_transform_rotation_x = self.x_pre[3, 0]
            self.stat_transform_rotation_y = self.x_pre[4, 0]
            self.stat_transform_rotation_z = self.x_pre[5, 0]
            self.stat_transform_rotation_w = self.x_pre[6, 0]
            self.stat_transform_translation_x_dif = self.x_pre[7, 0]
            self.stat_transform_translation_y_dif = self.x_pre[8, 0]
            self.stat_transform_translation_z_dif = self.x_pre[9, 0]
            self.stat_transform_rotation_x_dif = self.x_pre[10, 0]
            self.stat_transform_rotation_y_dif = self.x_pre[11, 0]
            self.stat_transform_rotation_z_dif = self.x_pre[12, 0]
            self.stat_transform_rotation_w_dif = self.x_pre[13, 0]
            return 0
        
        else:
            self.xt = np.array([[self.stat_transform_translation_x], [self.stat_transform_translation_y], [self.stat_transform_translation_z],
                                [self.stat_transform_rotation_x], [self.stat_transform_rotation_y], [self.stat_transform_rotation_z],
                                [self.stat_transform_rotation_w],  [self.stat_transform_translation_x_dif], [self.stat_transform_translation_y_dif],
                                [self.stat_transform_translation_z_dif], [self.stat_transform_rotation_x_dif], [self.stat_transform_rotation_y_dif],
                                [self.stat_transform_rotation_z_dif], [self.stat_transform_rotation_w_dif]])

            self.zt = np.array([[self.transform_translation_x, self.transform_translation_y,
                                 self.transform_translation_z, self.transform_rotation_x, self.transform_rotation_y,
                                 self.transform_rotation_z, self.transform_rotation_w]]).transpose()
            self.Predict()
            self.Update()

            # Save the result
            self.stat_transform_translation_x = self.xt[0, 0]
            self.stat_transform_translation_y = self.xt[1, 0]
            self.stat_transform_translation_z = self.xt[2, 0]
            self.stat_transform_rotation_x = self.xt[3, 0]
            self.stat_transform_rotation_y = self.xt[4, 0]
            self.stat_transform_rotation_z = self.xt[5, 0]
            self.stat_transform_rotation_w = self.xt[6, 0]
            self.stat_transform_translation_x_dif = self.xt[7, 0]
            self.stat_transform_translation_y_dif = self.xt[8, 0]
            self.stat_transform_translation_z_dif = self.xt[9, 0]
            self.stat_transform_rotation_x_dif = self.xt[10, 0]
            self.stat_transform_rotation_y_dif = self.xt[11, 0]
            self.stat_transform_rotation_z_dif = self.xt[12, 0]
            self.stat_transform_rotation_w_dif = self.xt[13, 0]
        
        return self.stat_transform_translation_x, self.stat_transform_translation_y, self.stat_transform_translation_z
