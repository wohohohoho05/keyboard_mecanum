#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
长按式键控小车节点 - 支持麦轮横移 (改进版)
改进点：
1. 速度平滑（Slew Rate Limiting）- 缓解启动/停止顿挫感
2. 启动/停止分离的加速度限制
3. 零速死区处理
4. 速度状态持久化（松键后保持当前速度直到超时）
5. 更完善的异常处理和日志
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
麦轮小车键控系统 (长按平滑模式)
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
moveBindings = {
    'w': (1, 0, 0),       # 前进
    's': (-1, 0, 0),      # 后退
    'a': (0, 1, 0),       # 左横移
    'd': (0, -1, 0),      # 右横移
    'q': (1, 1, 0),       # 左前斜
    'e': (1, -1, 0),      # 右前斜
    'z': (-1, 1, 0),      # 左后斜
    'c': (-1, -1, 0),     # 右后斜
    'u': (0, 0, 1),       # 左转
    'i': (0, 0, -1),      # 右转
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
    'r': (1.1, 1.1),
    'f': (0.9, 0.9),
    't': (1.1, 1),
    'g': (0.9, 1),
    'y': (1, 1.1),
    'h': (1, 0.9),
    'R': (1.1, 1.1),
    'F': (0.9, 0.9),
    'T': (1.1, 1),
    'G': (0.9, 1),
    'Y': (1, 1.1),
    'H': (1, 0.9),
}

# 舵机控制按键映射
servoBindings = {
    'j': -60,
    'k': 40,
    'l': 80,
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

        # ========== 声明参数 ==========
        self.declare_parameter('linear_speed_limit', 5.0)
        self.declare_parameter('angular_speed_limit', 20.0)
        self.declare_parameter('linear_accel_limit', 5.0)   # 启动加速度 m/s²
        self.declare_parameter('linear_decel_limit', 8.0)   # 停止减速度 m/s²（更小更柔和）
        self.declare_parameter('angular_accel_limit', 20.0) # 旋转加速度 rad/s²
        self.declare_parameter('angular_decel_limit', 40.0)  # 旋转减速度 rad/s²
        self.declare_parameter('control_rate', 50.0)        # 控制频率 Hz
        self.declare_parameter('zero_speed_deadband', 0.005) # 零速死区
        self.declare_parameter('key_timeout', 0.15)         # 按键超时时间 s（松键后多久开始减速）

        # ========== 获取参数 ==========
        self.linear_speed_limit = self.get_parameter('linear_speed_limit').value
        self.angular_speed_limit = self.get_parameter('angular_speed_limit').value
        self.linear_accel_limit = self.get_parameter('linear_accel_limit').value
        self.linear_decel_limit = self.get_parameter('linear_decel_limit').value
        self.angular_accel_limit = self.get_parameter('angular_accel_limit').value
        self.angular_decel_limit = self.get_parameter('angular_decel_limit').value
        self.control_rate = self.get_parameter('control_rate').value
        self.dt = 1.0 / self.control_rate
        self.zero_deadband = self.get_parameter('zero_speed_deadband').value
        self.key_timeout = self.get_parameter('key_timeout').value

        # ========== 速度状态 ==========
        self.speed = 2.0           # 目标线速度倍率
        self.turn = 12.0            # 目标角速度倍率

        # 当前实际速度（平滑后的）
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_vth = 0.0

        # 目标速度
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_vth = 0.0

        # 按键超时计时
        self.last_key_time = 0.0

        # 保存终端设置
        self.settings = termios.tcgetattr(sys.stdin)

        self.get_logger().info('麦轮键控节点已启动 (长按平滑模式)')
        self.get_logger().info(f'控制频率: {self.control_rate}Hz, 启动加速度: {self.linear_accel_limit}m/s², '
                              f'停止减速度: {self.linear_decel_limit}m/s²')

    def getKey(self, timeout=None):
        """获取按键输入"""
        if timeout is None:
            timeout = self.dt
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def smooth_speed(self, current, target, accel_limit, decel_limit):
        """
        速度平滑：根据加速/减速方向使用不同的限制

        Args:
            current: 当前速度
            target: 目标速度
            accel_limit: 加速时的最大加速度 (m/s² 或 rad/s²)
            decel_limit: 减速时的最大减速度 (通常更小，停止更柔和)
        """
        delta = target - current

        if abs(delta) < self.zero_deadband:
            return target  # 已接近目标，直接到位

        # 判断是加速还是减速
        # 加速：速度绝对值增大；减速：速度绝对值减小或反向
        is_accelerating = (current >= 0 and delta > 0) or (current <= 0 and delta < 0)
        # 或者：同向时目标绝对值更大为加速
        if current * target >= 0:  # 同向
            is_accelerating = abs(target) > abs(current)
        else:  # 反向，一定是先减速到0再加速
            is_accelerating = False

        limit = accel_limit if is_accelerating else decel_limit
        max_delta = limit * self.dt

        if abs(delta) > max_delta:
            delta = max_delta if delta > 0 else -max_delta

        new_speed = current + delta

        # 零速死区：接近0时直接归零，防止无限逼近
        if target == 0.0 and abs(new_speed) < self.zero_deadband:
            return 0.0

        return new_speed

    def update_target_speed(self, key):
        """根据按键更新目标速度"""
        # 移动按键
        if key in moveBindings.keys():
            self.target_vx = self.speed * moveBindings[key][0]
            self.target_vy = self.speed * moveBindings[key][1]
            self.target_vth = self.turn * moveBindings[key][2]
            self.last_key_time = self.get_clock().now().nanoseconds / 1e9
            return True

        # 速度调整按键
        elif key in speedBindings.keys():
            self.speed = self.speed * speedBindings[key][0]
            self.turn = self.turn * speedBindings[key][1]

            # 限制最大速度
            self.speed = min(self.speed, self.linear_speed_limit)
            self.turn = min(self.turn, self.angular_speed_limit)

            # 更新当前目标（保持方向）
            if self.target_vx != 0:
                self.target_vx = self.speed * (1 if self.target_vx > 0 else -1)
            if self.target_vy != 0:
                self.target_vy = self.speed * (1 if self.target_vy > 0 else -1)
            if self.target_vth != 0:
                self.target_vth = self.turn * (1 if self.target_vth > 0 else -1)

            print(self.vels())
            return True

        # 舵机控制
        elif key in servoBindings.keys():
            servo_msg = Int32()
            servo_msg.data = servoBindings[key]
            self.servo_s1_pub.publish(servo_msg)
            self.get_logger().info(f'舵机S1转到: {servoBindings[key]}°')
            return True

        # 停止按键
        elif key == ' ' or key == 'x' or key == 'X':
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_vth = 0.0
            return True

        # 退出
        elif key == '\x03':  # Ctrl+C
            return False

        return True  # 其他按键忽略

    def check_timeout(self):
        """检查按键超时，超时后设置目标速度为0"""
        current_time = self.get_clock().now().nanoseconds / 1e9
        if current_time - self.last_key_time > self.key_timeout:
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_vth = 0.0

    def publish_velocity(self):
        """发布当前速度"""
        twist = Twist()
        twist.linear.x = self.current_vx
        twist.linear.y = self.current_vy
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = self.current_vth
        self.cmd_vel_pub.publish(twist)

    def vels(self):
        """返回当前速度信息"""
        return (f"目标速度: 线速度 {self.speed:.2f} 角速度 {self.turn:.2f} | "
                f"实际: vx={self.current_vx:.3f} vy={self.current_vy:.3f} vth={self.current_vth:.3f}")

    def run(self):
        """主循环"""
        try:
            print(msg)
            print(self.vels())

            while rclpy.ok():
                # 1. 获取按键
                key = self.getKey(timeout=self.dt)

                # 2. 处理按键输入
                if not self.update_target_speed(key):
                    break

                # 3. 检查超时（松键后开始减速）
                self.check_timeout()

                # 4. 速度平滑（核心改进）
                self.current_vx = self.smooth_speed(
                    self.current_vx, self.target_vx,
                    self.linear_accel_limit, self.linear_decel_limit
                )
                self.current_vy = self.smooth_speed(
                    self.current_vy, self.target_vy,
                    self.linear_accel_limit, self.linear_decel_limit
                )
                self.current_vth = self.smooth_speed(
                    self.current_vth, self.target_vth,
                    self.angular_accel_limit, self.angular_decel_limit
                )

                # 5. 发布速度
                self.publish_velocity()

        except Exception as e:
            self.get_logger().error(f'发生错误: {e}')
        finally:
            # 优雅停止：确保速度归零
            self.get_logger().info('正在停止小车...')
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_vth = 0.0

            # 持续发布直到完全停止
            stop_start_time = self.get_clock().now().nanoseconds / 1e9
            while rclpy.ok():
                self.current_vx = self.smooth_speed(
                    self.current_vx, 0.0,
                    self.linear_accel_limit, self.linear_decel_limit
                )
                self.current_vy = self.smooth_speed(
                    self.current_vy, 0.0,
                    self.linear_accel_limit, self.linear_decel_limit
                )
                self.current_vth = self.smooth_speed(
                    self.current_vth, 0.0,
                    self.angular_accel_limit, self.angular_decel_limit
                )
                self.publish_velocity()

                # 完全停止后退出
                if (abs(self.current_vx) < self.zero_deadband and
                    abs(self.current_vy) < self.zero_deadband and
                    abs(self.current_vth) < self.zero_deadband):
                    break

                # 超时保护（5秒）
                if (self.get_clock().now().nanoseconds / 1e9 - stop_start_time) > 5.0:
                    self.get_logger().warn('停止超时，强制归零')
                    twist = Twist()
                    self.cmd_vel_pub.publish(twist)
                    break

                # 小延时
                import time
                time.sleep(self.dt)

            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            self.get_logger().info('小车已停止')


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

