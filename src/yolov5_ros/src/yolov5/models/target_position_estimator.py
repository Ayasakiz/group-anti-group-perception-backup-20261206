import numpy as np
import tf.transformations as tf_trans

class TargetPositionEstimator:
    def __init__(self):
        # 1. 相机内参（替换为实际标定值）
        self.fx = 725.266    # 焦距x（像素）
        self.fy = 724.460    # 焦距y（像素）
        self.cx = 631.344   # 主点x（图像中心）
        self.cy = 343.0   # 主点y（图像中心）
        
        # 2. 图像分辨率（与相机输出一致）
        self.image_width = 1280
        self.image_height = 720
        
        # 3. 目标实际尺寸（使用宽度，例如：检测车辆，宽度1.8米）
        self.target_width = 0.18 # 单位：米（根据实际目标调整）

    def pixel_to_camera_coords(self, u, v, target_pixel_width):
        """
        步骤1：将像素坐标转换为相机坐标系（X:右, Y:下, Z:前）
        u, v: 目标中心像素坐标
        target_pixel_width: 目标在图像中的像素宽度（x2 - x1）
        """
        if target_pixel_width == 0:
            return (0.0, 0.0, 0.0)
        
        # 关键修改：使用宽度估算深度Z（基于目标实际宽度和像素宽度）
        Z = (self.target_width * self.fx) / target_pixel_width
        
        # 计算相机坐标系下的X和Y
        X = (u - self.cx) * Z / self.fx
        Y = (v - self.cy) * Z / self.fy
        
        return (X, Y, Z)

    def camera_to_gimbal_coords(self, camera_X, camera_Y, camera_Z, gimbal_yaw, gimbal_pitch):
        """
        步骤2：将相机坐标系转换为云台坐标系（考虑云台旋转）
        gimbal_yaw: 云台偏航角（度）
        gimbal_pitch: 云台俯仰角（度）
        """
        # 将角度转换为弧度
        yaw_rad = np.radians(gimbal_yaw)
        pitch_rad = np.radians(gimbal_pitch)
        
        # 构建旋转矩阵（yaw -> pitch 顺序）
        R_yaw = np.array([
            [np.cos(yaw_rad), -np.sin(yaw_rad), 0],
            [np.sin(yaw_rad),  np.cos(yaw_rad), 0],
            [0,               0,              1]
        ])
        R_pitch = np.array([
            [np.cos(pitch_rad), 0, np.sin(pitch_rad)],
            [0,                 1, 0],
            [-np.sin(pitch_rad),0, np.cos(pitch_rad)]
        ])
        R = R_yaw @ R_pitch  # 复合旋转矩阵
        
        # 相机坐标系下的点
        camera_point = np.array([camera_X, camera_Y, camera_Z])
        
        # 转换到云台坐标系
        gimbal_point = R @ camera_point
        
        return (gimbal_point[0], gimbal_point[1], gimbal_point[2])

    def get_relative_position(self, target_center, target_bbox, gimbal_attitude):
        """
        主函数：获取目标相对于云台的三维位置
        target_center: 目标中心像素坐标 (u, v)
        target_bbox: 目标边界框 (x1, y1, x2, y2)
        gimbal_attitude: 云台姿态 (yaw, pitch, roll)
        """
        # 解析输入
        u, v = target_center
        x1, y1, x2, y2 = target_bbox
        gimbal_yaw, gimbal_pitch, _ = gimbal_attitude
        
        # 关键修改：计算目标像素宽度（x2 - x1）
        target_pixel_width = x2 - x1
        
        # 步骤1：像素坐标 → 相机坐标系
        cam_X, cam_Y, cam_Z = self.pixel_to_camera_coords(u, v, target_pixel_width)
        
        # 步骤2：相机坐标系 → 云台坐标系
        gimbal_X, gimbal_Y, gimbal_Z = self.camera_to_gimbal_coords(
            cam_X, cam_Y, cam_Z, gimbal_yaw, gimbal_pitch
        )
        
        return (gimbal_X, gimbal_Y, gimbal_Z)
