#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty
from pynput import keyboard

# ================= 配置区域 =================
# 速度设置 (与你原本的设定保持一致)
DEFAULT_SPEED = 150.0
SPEED_STEP = 50.0
# ===========================================


class GimbalTeleop:
    def __init__(self):
        # 初始化 ROS 节点
        rospy.init_node('gimbal_keyboard_teleop', anonymous=True)

        # 定义发布者，对应驱动代码里订阅的两个话题
        self.vel_pub = rospy.Publisher('/gimbal/cmd_vel', Twist, queue_size=10)
        self.home_pub = rospy.Publisher('/gimbal/home', Empty, queue_size=1)

        self.current_speed = DEFAULT_SPEED
        self.current_yaw_vel = 0.0
        self.current_pitch_vel = 0.0

        rospy.loginfo("-" * 50)
        rospy.loginfo("吊舱键盘控制节点已启动！")
        rospy.loginfo("控制键: ↑ ↓ ← →")
        rospy.loginfo("归中: 空格键")
        rospy.loginfo("加速/减速: + / -")
        rospy.loginfo("退出: Esc")
        rospy.loginfo("-" * 50)

    def change_speed(self, delta):
        """处理加减速逻辑"""
        self.current_speed += delta
        if self.current_speed < 10.0:
            self.current_speed = 10.0
        if self.current_speed > 3000.0:
            self.current_speed = 3000.0
        rospy.loginfo(f"当前速度档位: {self.current_speed / 10.0} 度/秒")

    def publish_velocity(self):
        """组装 Twist 消息并发布"""
        twist = Twist()
        # 对应驱动代码中的解析: controller.yaw_velocity = msg.angular.z
        twist.angular.z = self.current_yaw_vel
        # 对应驱动代码中的解析: controller.pitch_velocity = msg.angular.y
        twist.angular.y = self.current_pitch_vel
        self.vel_pub.publish(twist)

    def on_press(self, key):
        """按键按下事件"""
        try:
            if key == keyboard.Key.left:
                self.current_yaw_vel = -self.current_speed
                self.publish_velocity()
            elif key == keyboard.Key.right:
                self.current_yaw_vel = self.current_speed
                self.publish_velocity()
            elif key == keyboard.Key.up:
                self.current_pitch_vel = self.current_speed
                self.publish_velocity()
            elif key == keyboard.Key.down:
                self.current_pitch_vel = -self.current_speed
                self.publish_velocity()
            elif key == keyboard.Key.space:
                rospy.loginfo("发送归中指令 -> /gimbal/home")
                self.home_pub.publish(Empty())
            elif hasattr(key, 'char'):
                if key.char == '+':
                    self.change_speed(SPEED_STEP)
                elif key.char == '-':
                    self.change_speed(-SPEED_STEP)
        except Exception as e:
            pass

    def on_release(self, key):
        """按键松开事件：松开即发 0 速度，触发底层的刹车机制"""
        if key in [keyboard.Key.up, keyboard.Key.down]:
            self.current_pitch_vel = 0.0
            self.publish_velocity()
        elif key in [keyboard.Key.left, keyboard.Key.right]:
            self.current_yaw_vel = 0.0
            self.publish_velocity()
        elif key == keyboard.Key.esc:
            rospy.loginfo("退出键盘控制节点")
            return False  # 停止 pynput 监听器

    def run(self):
        # 启动 pynput 的键盘监听 (会阻塞在这里直到按下 Esc)
        with keyboard.Listener(on_press=self.on_press, on_release=self.on_release) as listener:
            listener.join()


if __name__ == '__main__':
    try:
        teleop = GimbalTeleop()
        teleop.run()
    except rospy.ROSInterruptException:
        pass
