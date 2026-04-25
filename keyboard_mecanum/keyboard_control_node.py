#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
长按式键控小车节点 - 支持麦轮横移
按住按键持续移动，松开即停止
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32
import sys
import termios
import tty
import select

# 控制说明
msg = """
=====================================
麦轮小车键控系统 (长按模式)
=====================================
移动控制:
   q    w    e
   a    s    d
   z    x    c

基础移动 (WASD):
w    : 前进
a    : 左横移
s    : 后退
d    : 右横移

斜向移动 (45度):
q    : 左前斜移
e    : 右前斜移
z    : 左后斜移
c    : 右后斜移

原地旋转:
u    : 左转
i    : 右转

舵机S1控制:
j    : S1 向左转 (-60°)
k    : S1 回中位 (0°)
l    : S1 向右转 (+60°)

速度调整:
r/f  : 增加/降低整体速度 10%
t/g  : 增加/降低线速度 10%
y/h  : 增加/降低角速度 10%

停止:
空格键 或 x : 停止
CTRL-C : 退出程序

=====================================
"""

# 移动按键映射 (x, y, theta)
# x: 前后, y: 左右横移, theta: 旋转
moveBindings = {
    'w': (1, 0, 0),       # 前进
    's': (-1, 0, 0),      # 后退
    'a': (0, 1, 0),       # 左横移
    'd': (0, -1, 0),      # 右横移
    'q': (1, 1, 0),       # 左前斜 (45度)
    'e': (1, -1, 0),      # 右前斜 (45度)
    'z': (-1, 1, 0),      # 左后斜 (45度)
    'c': (-1, -1, 0),     # 右后斜 (45度)
    'u': (0, 0, 1),       # 左转
    'i': (0, 0, -1),      # 右转
    # 大写支持
    'W': (1, 0, 0),
    'S': (-1, 0, 0),
    'A': (0, 1, 0),
    'D': (0, -1, 0),
    'Q': (1, 1, 0),
    'E': (1, -1, 0),
    'Z': (-1, 1, 0),
    'C': (-1, -1, 0),
    'U': (0, 0, 1),
    'I': (0, 0, -1),
}

# 速度调整按键映射
speedBindings = {
    'r': (1.1, 1.1),      # 增加整体速度
    'f': (0.9, 0.9),      # 降低整体速度
    't': (1.1, 1),        # 增加线速度
    'g': (0.9, 1),        # 降低线速度
    'y': (1, 1.1),        # 增加角速度
    'h': (1, 0.9),        # 降低角速度
    'R': (1.1, 1.1),
    'F': (0.9, 0.9),
    'T': (1.1, 1),
    'G': (0.9, 1),
    'Y': (1, 1.1),
    'H': (1, 0.9),
}

# 舵机控制按键映射 (角度)
servoBindings = {
    'j': -60,  # S1向左 60度
    'k': 40,    # S1中位
    'l': 80,   # S1向右 60度
    'J': -60,
    'K': 0,
    'L': 60,
}


class KeyboardControlNode(Node):
    def __init__(self):
        super().__init__('keyboard_mecanum_control')
        
        # 创建发布者
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.servo_s1_pub = self.create_publisher(Int32, 'servo_s1', 10)
        
        # 声明参数
        self.declare_parameter('linear_speed_limit', 5.0)
        self.declare_parameter('angular_speed_limit', 20.0)
        self.declare_parameter('keyboard_poll_timeout', 0.02)
        self.declare_parameter('key_hold_timeout', 0.06)
        
        # 获取参数
        self.linear_speed_limit = self.get_parameter('linear_speed_limit').value
        self.angular_speed_limit = self.get_parameter('angular_speed_limit').value
        self.keyboard_poll_timeout = self.get_parameter('keyboard_poll_timeout').value
        self.key_hold_timeout = self.get_parameter('key_hold_timeout').value
        
        # 初始速度
        self.speed = 2.0
        self.turn = 5.0

        # 合法化输入参数，避免错误参数导致行为异常
        if self.keyboard_poll_timeout <= 0.0:
            self.keyboard_poll_timeout = 0.02
        if self.key_hold_timeout < self.keyboard_poll_timeout:
            self.key_hold_timeout = self.keyboard_poll_timeout

        # 按键保持时间：避免键盘自动重复和轮询间隙导致速度抖动
        self.last_motion_key_time = self.get_clock().now()
        
        # 保存终端设置
        self.settings = termios.tcgetattr(sys.stdin)
        
        self.get_logger().info('麦轮键控节点已启动 (长按模式)')
        
    def getKey(self, timeout=0.1):
        """获取按键输入"""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            key = sys.stdin.read(1)
            # 清空已缓冲的重复输入，仅保留最新按键，降低松手后拖尾
            while True:
                rlist, _, _ = select.select([sys.stdin], [], [], 0)
                if not rlist:
                    break
                key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    
    def vels(self):
        """返回当前速度信息"""
        return f"当前速度:\t线速度 {self.speed:.2f}\t角速度 {self.turn:.2f}"
    
    def run(self):
        """主循环"""
        try:
            print(msg)
            print(self.vels())
            
            # 当前移动状态
            x = 0
            y = 0
            th = 0
            
            while rclpy.ok():
                key = self.getKey(timeout=self.keyboard_poll_timeout)
                now = self.get_clock().now()
                
                # 处理移动按键
                if key in moveBindings.keys():
                    x = moveBindings[key][0]
                    y = moveBindings[key][1]
                    th = moveBindings[key][2]
                    self.last_motion_key_time = now
                    
                # 处理速度调整按键
                elif key in speedBindings.keys():
                    self.speed = self.speed * speedBindings[key][0]
                    self.turn = self.turn * speedBindings[key][1]
                    
                    # 限制最大速度
                    if self.speed > self.linear_speed_limit:
                        self.speed = self.linear_speed_limit
                        print("线速度已达上限!")
                    if self.turn > self.angular_speed_limit:
                        self.turn = self.angular_speed_limit
                        print("角速度已达上限!")
                    
                    print(self.vels())
                
                # 处理舵机控制按键
                elif key in servoBindings.keys():
                    servo_msg = Int32()
                    servo_msg.data = servoBindings[key]
                    self.servo_s1_pub.publish(servo_msg)
                    self.get_logger().info(f'舵机S1转到: {servoBindings[key]}°')
                
                # 处理停止按键
                elif key == ' ' or key == 'x' or key == 'X':
                    x = 0
                    y = 0
                    th = 0
                
                # 退出
                elif key == '\x03':  # Ctrl+C
                    break
                
                # 没有读到新按键时，短时间保持最近一次运动指令，减少抖动
                elif key == '':
                    elapsed = (now - self.last_motion_key_time).nanoseconds / 1e9
                    if elapsed > self.key_hold_timeout:
                        x = 0
                        y = 0
                        th = 0
                
                # 发布速度消息
                twist = Twist()
                twist.linear.x = self.speed * x
                twist.linear.y = self.speed * y  # 麦轮横移
                twist.linear.z = 0.0
                twist.angular.x = 0.0
                twist.angular.y = 0.0
                twist.angular.z = self.turn * th
                self.cmd_vel_pub.publish(twist)
                
        except Exception as e:
            self.get_logger().error(f'发生错误: {e}')
        finally:
            # 停止小车
            twist = Twist()
            self.cmd_vel_pub.publish(twist)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardControlNode()
    
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


