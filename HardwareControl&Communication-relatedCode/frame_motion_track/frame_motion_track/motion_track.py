#!/usr/bin/python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node       
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import Int32
import math
from geometry_msgs.msg import PointStamped
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Pose, Twist, Vector3
from nav_msgs.msg import Odometry
import tf2_ros
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
import csv
import numpy as np
import time
import subprocess 
import threading


class motion_track(Node):
    def __init__(self,name):            # 实例构造方法
        super().__init__(name)
        self.callback_count = 0    # 回调次数记录
        # print(self.callback_count)
        print('motion_track_node') # 初始化北斗数据解析节点
        print("台架运动控制节点启动") 

        # 控制消息发布
        self.cmd_vel_pub = self.create_publisher(Twist,'/cmd_vel',1)
        # 订阅车的位姿
        self.fix_sub = self.create_subscription(Float64MultiArray,"/gps",  self.callback,1)# 订阅来自gps解析的内容
        # 订阅跟踪品种序号
        self.var_number_sub = self.create_subscription(Int32,"/var_number",  self.var_number_callback,1)

        # 订阅顺序采集信号
        self.order_sub = self.create_subscription(Int32,"/order_signal",  self.order_signal_callback,1)

        # 紧急停车
        self.emgstop_sub = self.create_subscription(Int32,"/emgstop",  self.emgstop_callback,1)
        # 发布里程计
        self.publisher = self.create_publisher(Odometry, 'odom', 1)

        self.point = self.create_publisher(PointStamped, 'point', 1)
        # self.timer = self.create_timer(0.1, self.callback)
        self.odom_frame_id = 'map'
        self.child_frame_id = 'base_link'
        self.odom_broadcaster = TransformBroadcaster(self)
        # 初始化里程计变量
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        # 品种信息列表
        self.var_x = []
        self.var_y = []
        self.i = 0
        # 跟踪品种序号
        self.number_var = None
        # 顺序采集信号
        self.order_signal = 0
        # 采集
        self.recording_process = None 
        # 是否第一次开始采集多光谱
        self.first_capture = False

        csv_file_path = "/home/lxq/youcaicaiji_ws/src/Breed Positioning number.csv"
        with open(csv_file_path) as csvfile:
            csv_reader = csv.reader(csvfile)  # 使用csv.reader读取csvfile中的文件
            for row in csv_reader:            # 将csv 文件中的数据保存到data中
                # onePoint = np.zeros(2)
                x = (float(row[1]))
                y = (float(row[2]))
                self.var_x.append(x)
                self.var_y.append(y)
        print("品种采集点x值:",self.var_x)
        print("品种采集点y值:",self.var_y)
            

    def run(self):           # 实例方法，用于保持节点不退出  实例方法的定义格式：def 方法名(self [, 形参列表])： 函数体
        rclpy.spin()         # 回旋函数，保证Subscriber不中断

    def callback(self,msg):
        #坐标转化           
        cx = msg.data[0]
        cy = msg.data[1]
        # print(cx,cy)
        # ctrack = msg.data[2]
        track = 53.2 
        self.cur_yaw = 90-track
        self.cur_x = cx*math.cos(self.cur_yaw)+cy*math.sin(self.cur_yaw)
        self.cur_y = -cx*math.sin(self.cur_yaw)+cy*math.cos(self.cur_yaw)
        print(self.cur_x,self.cur_y)

        point = PointStamped()
        point.header.frame_id = 'map'
        point.point.x = self.cur_x
        point.point.y = self.cur_y
        point.point.z = 0.0
        self.point.publish(point)

        # 发布TransformStamped消息
        odom_trans = TransformStamped()
        odom_trans.header.stamp = self.get_clock().now().to_msg()
        odom_trans.header.frame_id = self.odom_frame_id
        odom_trans.child_frame_id = self.child_frame_id
        odom_trans.transform.translation.x = self.cur_x
        odom_trans.transform.translation.y = self.cur_y
        odom_trans.transform.rotation.w = math.cos(self.cur_yaw / 2)
        odom_trans.transform.rotation.z = math.sin(self.cur_yaw / 2)
        self.odom_broadcaster.sendTransform(odom_trans)

        # 发布Odometry消息
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = self.odom_frame_id
        odom_msg.child_frame_id = self.child_frame_id
        odom_msg.pose.pose.position.x = self.cur_x
        odom_msg.pose.pose.position.y = self.cur_y
        odom_msg.pose.pose.orientation.w = math.cos(self.cur_yaw / 2)
        odom_msg.pose.pose.orientation.z = math.sin(self.cur_yaw / 2)
        self.publisher.publish(odom_msg)
        
        # for i in self.var_x:
        #     for j in self.var_y:
        #         point = PointStamped()
        #         point.header.frame_id = 'map'
        #         point.point.x = self.var_x[i]
        #         point.point.y = self.var_y[j]
        #         point.point.z = 0
        #         self.point.publish(point)
        #手动采集
        self.cmd_vel_msg = Twist()
        if self.order_signal == 0 :
            if self.number_var is not None:
                print("2222222")
                index = self.number_var
                dx = float(self.cur_x - self.var_x[index])
                if dx > 0.1:
                    self.cmd_vel_msg.linear.x = float(2)
                elif dx < -0.1:
                    self.cmd_vel_msg.linear.x = float(1)
                else :
                    self.cmd_vel_msg.linear.x = float(0)

                dy = float(self.cur_y - self.var_y[index])
                if dy > 0.1:
                    self.cmd_vel_msg.linear.y = float(1)
                elif dy < -0.1:
                    self.cmd_vel_msg.linear.y = float(2)
                else :
                    self.cmd_vel_msg.linear.y = float(0)
                self.cmd_vel_pub.publish(self.cmd_vel_msg)
                if -0.1<dx<0.1 and -0.1<dy<0.1:
                    self.callback_count = 0
                    self.number_var = None
#1往右2往左
#1往后2往前
        #自动采集
        # self.cmd_vel_msg = Twist()
        if self.order_signal == 1 :
            if self.i < len(self.var_x):
                print(self.i)
                dx = float(self.cur_x - self.var_x[self.i])
                if dx > 0.1:
                    self.cmd_vel_msg.linear.x = float(2)
                elif dx < -0.1:
                    self.cmd_vel_msg.linear.x = float(1)
                else :
                    self.cmd_vel_msg.linear.x = float(0)

                dy = float(self.cur_y - self.var_y[self.i])
                if dy > 0.1:
                    self.cmd_vel_msg.linear.y = float(1)
                elif dy < -0.1:
                    self.cmd_vel_msg.linear.y = float(2)
                else :
                    self.cmd_vel_msg.linear.y = float(0)
                self.cmd_vel_pub.publish(self.cmd_vel_msg)
                if -0.1<dx<0.1 and -0.1<dy<0.1 :
                    print ("开始采集 : %s" % time.ctime())
                    time.sleep( 5 )
                    if self.first_capture:  # 如果是第一次采集  
                        self.run_commands_first_time()  
                        self.first_capture = False  # 修改状态，后续不再执行这些命令  
                    else:  
                        self.run_command_capture()
                    # 启动采集
                    self.start_recording() 
                    time.sleep( 30 )
                    print ("停止采集 : %s" % time.ctime())
                    self.i += 1 
                
            if self.i == len(self.var_x) - 1:
               self.order_signal == 0   

    def run_commands_first_time(self):  
        # 执行第一次采集所需的命令  
        subprocess.run(["gphoto2", "--auto-detect"], check=True)  
        subprocess.run(["pkill", "-f", "gphoto2"], check=True)  
        subprocess.run(["gphoto2", "--capture-image"], check=True) 
        
    def run_command_capture(self):  
        # 后续采集只运行 capture_image 命令 
        subprocess.run(["gphoto2", "--auto-detect"], check=True)  
        subprocess.run(["pkill", "-f", "gphoto2"], check=True)   
        subprocess.run(["gphoto2", "--capture-image"], check=True)

    def start_recording(self): 
         
        if self.recording_process is None:  # 确保未开始其他录制  
            output_path = '/media/jdy/youcai/youcai_lxq/'  # 只设置存储的路径，不包含文件名  
            self.recording_file_base = f"{self.var_x:.2f}_{self.var_y:.2f}".replace('.', '_')  # 用下划线替代点  
            
             
            self.recording_process = subprocess.Popen(  
                ['ros2', 'bag', 'record', '-o', f"{output_path}/{self.recording_file_base}",'/livox/lidar', '/livox/color_lidar', '/camera/color/image_raw','/hikrobot_camera/rgb' ]  # 动态生成文件名  '/hikrobot_camera/rgb' 
            ) 
            # self.capture_image() 
            timer = threading.Timer(7, self.stop_recording)  
            timer.start()
            
    # def capture_image(self):  
    #     try:  
    #         subprocess.Popen(['gphoto2', '--capture-image'])  # 执行拍照命令  
    #     except Exception as e:  
    #         print(f"捕获图像时出错: {e}")  # 输出错误信息  
    
    def stop_recording(self):  
        if self.recording_process is not None:  
            self.recording_process.terminate()  # 终止录制  
            self.recording_process = None  

    
    def var_number_callback(self,msg):
        self.number_var = msg.data
        
    def order_signal_callback(self,msg):
        self.order_signal = msg.data
        # self.i = 0
    def emgstop_callback(self,msg):
        self.number_var = None
        self.order_signal = 0
        number_stop = msg.data
        print(number_stop)
        self.cmd_vel_msg_stop = Twist()
        self.cmd_vel_msg_stop.linear.x = float(0)
        self.cmd_vel_msg_stop.linear.x = float(0)
        self.cmd_vel_pub.publish(self.cmd_vel_msg_stop)

def main(args=None):
    rclpy.init(args=args)
    node = motion_track('motion_track')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
