"""Desktop task settings and exclusive manual control."""
import json
import math
import tkinter as tk
from tkinter import ttk
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Panel(Node):
    def __init__(self):
        super().__init__('inspection_panel')
        self.window = tk.Tk()
        self.window.title('近岸 AUV · 巡检控制')
        self.window.geometry('540x670+20+100')
        self.settings = self.create_publisher(Float64MultiArray, '/auv/goal_settings', 10)
        self.command = self.create_publisher(String, '/auv/task_command', 10)
        self.manual = self.create_publisher(Twist, '/auv/manual_cmd', 10)
        self.water = self.create_publisher(Float64MultiArray, '/auv/attenuation', 10)
        self.status_text = tk.StringVar(value='等待艇体反馈')
        self.applied_depth = 4.
        self.task_depth = None
        self.depth_text = tk.StringVar(value='当前深度等待反馈，已应用目标深度 4.00 m')
        self.values = []
        frame = ttk.Frame(self.window, padding=15)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='在 RViz 点 2D Goal Pose 并拖出艏向', font=('', 13)).pack(anchor='w', pady=8)
        for label, value in [('目标深度 m（1.2–7，向下为正）',4.),('终点横滚 °（±12）',0.),('终点俯仰 °（±12）',0.)]:
            row = ttk.Frame(frame)
            row.pack(fill='x', pady=4)
            ttk.Label(row, text=label).pack(side='left')
            variable = tk.DoubleVar(value=value)
            ttk.Entry(row, textvariable=variable, width=9).pack(side='right')
            self.values.append(variable)
        ttk.Button(frame, text='应用深度与姿态，然后到 RViz 选目标', command=self.apply).pack(fill='x', pady=8)
        buttons = ttk.Frame(frame)
        buttons.pack(fill='x')
        ttk.Button(buttons, text='取消并保持', command=lambda:self.send('cancel')).pack(side='left', expand=True, fill='x')
        ttk.Button(buttons, text='自主返航', command=lambda:self.send('home')).pack(side='left', expand=True, fill='x')
        ttk.Label(frame, textvariable=self.status_text, wraplength=470).pack(anchor='w', pady=15)
        ttk.Label(frame, textvariable=self.depth_text,wraplength=510).pack(anchor='w', pady=5)
        ttk.Label(frame, text='水质衰减系数 RGB，单位 m⁻¹').pack(anchor='w')
        water_row = ttk.Frame(frame)
        water_row.pack(fill='x')
        self.coefficients = [tk.DoubleVar(value=v) for v in [.45,.20,.12]]
        for v in self.coefficients:
            ttk.Entry(water_row, textvariable=v, width=10).pack(side='left', padx=3)
        ttk.Button(water_row,text='应用水质',command=self.apply_water).pack(side='left')
        presets = ttk.Frame(frame)
        presets.pack(fill='x',pady=5)
        ttk.Button(presets,text='一般水质（仿真参考）',command=lambda:self.preset([.22,.10,.065])).pack(side='left')
        ttk.Button(presets,text='浑水演示（默认）',command=lambda:self.preset([.45,.20,.12])).pack(side='left')
        ttk.Button(frame,text='进入手动模式（先取消当前任务）',command=lambda:self.send('manual')).pack(fill='x',pady=10)
        manual_row = ttk.Frame(frame)
        manual_row.pack()
        for label, x, y, yaw in [('前进',.2,0,0),('后退',-.2,0,0),('左移',0,.2,0),('右移',0,-.2,0),('左转',0,0,.25),('右转',0,0,-.25)]:
            button = ttk.Button(manual_row,text=label,width=6)
            button.pack(side='left')
            button.bind('<ButtonPress-1>',lambda event,x=x,y=y,yaw=yaw:self.drive(x,y,yaw))
            button.bind('<ButtonRelease-1>',lambda event:self.drive(0,0,0))
        ttk.Label(frame,text='按住运动按钮，松开停止。导航任务与手动模式互斥。',wraplength=470).pack(pady=8)
        self.manual_command = Twist()
        self.create_subscription(String,'/auv/mission_status',self.status,10)
        self.create_subscription(Odometry,'/odom',self.depth_status,10)
        self.create_subscription(Float64MultiArray,'/auv/goal_settings',self.applied_settings,10)
        self.window.protocol('WM_DELETE_WINDOW',self.close)
        self.window.after(50,self.poll)

    def apply(self):
        try:
            values = [v.get() for v in self.values]
            if not (1.2 <= values[0] <= 7 and abs(values[1]) <= 12 and abs(values[2]) <= 12):
                self.status_text.set('深度范围 1.2–7 m，横滚、俯仰范围 ±12°')
                return
            self.settings.publish(Float64MultiArray(data=values))
            self.applied_depth = values[0]
        except (ValueError,tk.TclError):
            self.status_text.set('请输入有效数字')

    def preset(self, coefficients):
        for variable,value in zip(self.coefficients,coefficients):
            variable.set(value)
        self.apply_water()

    def applied_settings(self, msg):
        if len(msg.data) == 3:
            self.applied_depth = msg.data[0]
            for variable,value in zip(self.values,msg.data):
                variable.set(value)

    def depth_status(self, msg):
        self.depth_text.set(f'当前实际深度 {-msg.pose.pose.position.z:.2f} m，已应用目标深度 {self.applied_depth:.2f} m'+(f'，当前任务终点 {self.task_depth:.2f} m' if self.task_depth is not None else ''))

    def apply_water(self):
        try:
            self.water.publish(Float64MultiArray(data=[v.get() for v in self.coefficients]))
        except (ValueError,tk.TclError):
            self.status_text.set('请输入有效系数')

    def send(self, command):
        self.drive(0,0,0)
        self.command.publish(String(data=command))

    def drive(self,x,y,yaw):
        self.manual_command = Twist()
        self.manual_command.linear.x=float(x)
        self.manual_command.linear.y=float(y)
        self.manual_command.angular.z=float(yaw)
        self.manual.publish(self.manual_command)

    def status(self,msg):
        data=json.loads(msg.data)
        errors=data.get('errors',{})
        target=data.get('target')
        self.task_depth=target[2] if target else None
        error_text = ''
        if errors:
            attitude = ' / '.join(f'{math.degrees(v):.2f}' for v in errors['attitude'])
            error_text = f"\n平面误差 {errors['xy']:.3f} m，深度误差 {errors['depth']:.3f} m\n横滚 / 俯仰 / 艏向误差 {attitude} °"
        self.status_text.set(data['state']+'\n'+data['detail']+error_text)

    def poll(self):
        if rclpy.ok():
            for _ in range(8):
                rclpy.spin_once(self,timeout_sec=0)
            self.manual.publish(self.manual_command)
            self.window.after(50,self.poll)

    def close(self):
        self.send('hold')
        self.window.destroy()


def main():
    rclpy.init()
    node=Panel()
    try:
        node.window.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()
