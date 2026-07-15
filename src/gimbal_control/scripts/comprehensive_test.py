#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
云台跟踪系统 - 完整测试套件
"""

import rospy
from geometry_msgs.msg import Quaternion
import math
import sys

class TestTargetError:
    def __init__(self):
        rospy.init_node('test_target_error')
        self.pub = rospy.Publisher('/gimbal/target_error', Quaternion, queue_size=10)
        self.rate = rospy.Rate(10)
        
    def test_circular_motion(self):
        """测试1: 圆周运动"""
        rospy.loginfo("测试1: 圆周运动")
        t = 0.0
        for i in range(100):
            error = Quaternion()
            error.x = 50 * math.sin(t)
            error.y = 50 * math.cos(t)
            error.z = 2
            error.w = 0
            
            self.pub.publish(error)
            rospy.loginfo("Circular: x=%.1f, y=%.1f", error.x, error.y)
            
            t += 0.1
            self.rate.sleep()
    
    def test_horizontal_sweep(self):
        """测试2: 水平扫描"""
        rospy.loginfo("测试2: 水平扫描")
        for i in range(100):
            error = Quaternion()
            error.x = 50 * math.sin(i * 0.1)
            error.y = 0
            error.z = 2
            error.w = 0
            
            self.pub.publish(error)
            rospy.loginfo("H-Sweep: x=%.1f, y=%.1f", error.x, error.y)
            
            self.rate.sleep()
    
    def test_vertical_sweep(self):
        """测试3: 垂直扫描"""
        rospy.loginfo("测试3: 垂直扫描")
        for i in range(100):
            error = Quaternion()
            error.x = 0
            error.y = 50 * math.sin(i * 0.1)
            error.z = 2
            error.w = 0
            
            self.pub.publish(error)
            rospy.loginfo("V-Sweep: x=%.1f, y=%.1f", error.x, error.y)
            
            self.rate.sleep()
    
    def test_static_offset(self):
        """测试4: 静止偏差"""
        rospy.loginfo("测试4: 静止偏差(10, -5)")
        error = Quaternion()
        error.x = 10.0
        error.y = -5.0
        error.z = 2
        error.w = 0
        
        for i in range(50):
            self.pub.publish(error)
            rospy.loginfo("Static: x=%.1f, y=%.1f", error.x, error.y)
            self.rate.sleep()

def main():
    try:
        tester = TestTargetError()
        
        print("\n云台跟踪系统 - 测试模式选择")
        print("1. 圆周运动")
        print("2. 水平扫描")
        print("3. 垂直扫描")
        print("4. 静止偏差")
        print("5. 运行所有测试")
        
        if len(sys.argv) > 1:
            choice = sys.argv[1]
        else:
            choice = input("\n请选择 (1-5): ")
        
        if choice == '1':
            tester.test_circular_motion()
        elif choice == '2':
            tester.test_horizontal_sweep()
        elif choice == '3':
            tester.test_vertical_sweep()
        elif choice == '4':
            tester.test_static_offset()
        elif choice == '5':
            tester.test_circular_motion()
            rospy.sleep(2)
            tester.test_horizontal_sweep()
            rospy.sleep(2)
            tester.test_vertical_sweep()
            rospy.sleep(2)
            tester.test_static_offset()
        else:
            print("无效选择")
            return
        
        rospy.loginfo("测试完成")
        
    except rospy.ROSInterruptException:
        print("测试中断")

if __name__ == '__main__':
    main()
