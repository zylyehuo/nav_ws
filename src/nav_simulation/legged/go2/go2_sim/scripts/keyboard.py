#!/usr/bin/env python3
# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
import tkinter as tk
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


def main():
    rclpy.init()
    node = Node('go2_keyboard')
    pub = node.create_publisher(Twist, 'cmd_vel', 10)
    window = tk.Tk()
    window.title('Go2 键盘控制')
    window.geometry('460x220')
    keys = set()
    tk.Label(
        window,
        text=('点击此窗口后按住按键\n' 'W/S：前后  A/D：左右  Q/E：转向\n' '空格：停止；松键或失去焦点即停止\n' '录包建图时使用；导航前关闭此窗口'),
        font=('Sans', 14),
        pady=20,
    ).pack()

    def press(e):
        if e.keysym == 'space':
            keys.clear()
        else:
            keys.add(e.keysym.lower())

    def release(e):
        keys.discard(e.keysym.lower())

    def blur(e):
        keys.clear()
        pub.publish(Twist())

    def tick():
        msg = Twist()
        msg.linear.x = 0.45 * (('w' in keys) - ('s' in keys))
        msg.linear.y = 0.25 * (('a' in keys) - ('d' in keys))
        msg.angular.z = 0.6 * (('q' in keys) - ('e' in keys))
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0)
        window.after(50, tick)

    window.bind('<KeyPress>', press)
    window.bind('<KeyRelease>', release)
    window.bind('<FocusOut>', blur)
    try:
        tick()
        window.mainloop()
    finally:
        pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
