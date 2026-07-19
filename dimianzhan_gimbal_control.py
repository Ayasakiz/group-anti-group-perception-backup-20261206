#!/usr/bin/env python3
import rospy
import serial
import struct
import time
import sys
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty

# ================= 配置区域 =================
SERIAL_PORT = '/dev/ttyUSB0'  # 请确认你的串口号
BAUD_RATE = 115200
# ===========================================

class GimbalController:
    # --- 这里完全保留你原来的串口操作和组包逻辑 ---
    def __init__(self, port, baud):
        self.ser = None
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            rospy.loginfo(f"成功打开串口: {port}")
        except Exception as e:
            rospy.logerr(f"无法打开串口 {port}: {e}")
            sys.exit(1)

        self.yaw_velocity = 0
        self.pitch_velocity = 0
        self.initialize_gimbal()

    def calculate_checksum(self, data):
        return sum(data) & 0xFF

    def send_packet(self, data_bytes):
        if self.ser and self.ser.is_open:
            self.ser.write(data_bytes)

    def initialize_gimbal(self):
        rospy.loginfo("正在初始化云台状态...")
        self.send_cmd_simple(0x27)
        time.sleep(0.1)
        self.send_cmd_simple(0x29)
        time.sleep(0.1)
        self.send_cmd_simple(0x0E)
        time.sleep(0.1)
        rospy.loginfo("云台初始化完成 (电机开, 跟随关, 跟踪停)")

    def send_cmd_simple(self, cmd_code):
        header = [0xEB, 0x90]
        payload = [header[0], header[1], cmd_code] + [0x00] * 12
        checksum = self.calculate_checksum(payload)
        payload.append(checksum)
        self.send_packet(bytes(payload))

    def build_speed_packet(self, yaw_speed, pitch_speed):
        header = [0xEB, 0x90]
        cmd = 0x24
        yaw_speed = max(min(int(yaw_speed), 3000), -3000)
        pitch_speed = max(min(int(pitch_speed), 3000), -3000)
        yaw_bytes = struct.pack('<h', yaw_speed)
        pitch_bytes = struct.pack('<h', pitch_speed)
        payload = [
            header[0], header[1], cmd,
            yaw_bytes[0], yaw_bytes[1],
            pitch_bytes[0], pitch_bytes[1],
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        ]
        checksum = self.calculate_checksum(payload)
        payload.append(checksum)
        return bytes(payload)

    def build_angle_packet(self, yaw_angle, pitch_angle):
        header = [0xEB, 0x90]
        cmd = 0x26
        yaw_val = int(yaw_angle * 100)
        pitch_val = int(pitch_angle * 100)
        yaw_bytes = struct.pack('<h', yaw_val)
        pitch_bytes = struct.pack('<h', pitch_val)
        payload = [
            header[0], header[1], cmd,
            yaw_bytes[0], yaw_bytes[1],
            pitch_bytes[0], pitch_bytes[1],
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        ]
        checksum = self.calculate_checksum(payload)
        payload.append(checksum)
        return bytes(payload)

    def update_movement(self):
        packet = self.build_speed_packet(self.yaw_velocity, self.pitch_velocity)
        self.send_packet(packet)

    def home(self):
        rospy.loginfo(">>> 执行归中 (0x26 Angle 0,0) <<<")
        packet = self.build_angle_packet(0.0, 0.0)
        for _ in range(5):
            self.send_packet(packet)
            time.sleep(0.02)
        self.yaw_velocity = 0
        self.pitch_velocity = 0

# ================= ROS 节点逻辑 =================
controller = None

def vel_callback(msg):
    """接收地面站发来的 Twist 速度指令"""
    global controller
    if controller:
        # 记录接收指令前的状态 (是不是正在转)
        was_moving = (controller.yaw_velocity != 0 or controller.pitch_velocity != 0)
        
        # 更新最新速度
        controller.yaw_velocity = msg.angular.z
        controller.pitch_velocity = msg.angular.y
        
        # 记录接收指令后的状态
        is_moving = (controller.yaw_velocity != 0 or controller.pitch_velocity != 0)
        
        # 【核心修复】：如果检测到从“转动”变成了“停止”（说明你松手了）
        # 立刻向云台连发 3 次速度为 0 的刹车包，确保它停下，然后不再发
        if was_moving and not is_moving:
            for _ in range(3):
                controller.update_movement()
                time.sleep(0.01)

def home_callback(msg):
    """接收地面站发来的归中指令"""
    global controller
    if controller:
        # 确保归中时，先把速度变量清零，防止定时器捣乱
        controller.yaw_velocity = 0
        controller.pitch_velocity = 0
        controller.home()

def timer_callback(event):
    """50Hz 定时器：恢复原来的逻辑，只在有速度时才发送"""
    global controller
    if controller and (controller.yaw_velocity != 0 or controller.pitch_velocity != 0):
        controller.update_movement()

def main():
    global controller
    rospy.init_node('gimbal_serial_driver')
    
    controller = GimbalController(SERIAL_PORT, BAUD_RATE)
    
    # 订阅话题
    rospy.Subscriber('/gimbal/cmd_vel', Twist, vel_callback)
    rospy.Subscriber('/gimbal/home', Empty, home_callback)
    
    # 设置 50Hz 定时发送 (0.02秒)
    rospy.Timer(rospy.Duration(0.02), timer_callback)
    
    rospy.loginfo("吊舱串口驱动节点已启动，等待地面站指令...")
    rospy.spin() # 保持节点运行

    if controller.ser:
        controller.ser.close()

if __name__ == "__main__":
    main()
