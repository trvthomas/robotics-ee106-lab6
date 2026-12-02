#!/usr/bin/env python3

from math import pi, sqrt, atan2, cos, sin
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Pose2D
from tf_transformations import euler_from_quaternion
import time
import threading

class Controller:
    def __init__(self, P=5.0, D=2.0, set_point=0):
        self.Kp = P
        self.Kd = D
        self.set_point = set_point # reference (desired value)
        self.previous_error = 0

    def update(self, current_value):
        error = self.set_point-current_value
        
        if error > pi:
            error -= 2 * pi
            print(f"                     {error}                       ")
        elif error < -pi:
            error += 2 * pi
            print(f"                     {error}                       ")
        P_term = self.Kp * error
        D_term =self.Kd * (error -self.previous_error)
        self.previous_error = error
        return P_term + D_term

    def setPoint(self, set_point):
        self.set_point = set_point
        self.previous_error = 0

    def setPD(self, P=0.0, D=0.0):
        self.Kp = P
        self.Kd = D

class Turtlebot(Node):
    def __init__(self):
        super().__init__("turtlebot_move")
        self.get_logger().info("Press Ctrl + C to terminate")
        self.vel_pub = self.create_publisher(Twist, "cmd_vel_unstamped", 10)


        # subscribe to odometry
        self.pose = Pose2D()
        self.linear_vel = 0.0
        self.logging_counter = 0
        self.trajectory = list()
        self.odom_sub = self.create_subscription( Odometry, "odom", self.odom_callback, 10)

    def run(self):
        waypoints = [[0.5, 0], [0.5, -0.5], [1, -0.5], [1, 0], [1, 0.5],\
                      [1.5, 0.5], [1.5, 0], [1.5, -0.5], [1, -0.5], [1, 0],\
                      [1, 0.5], [0.5, 0.5], [0.5, 0], [0, 0], [0, 0]]
        for i in range(len(waypoints)-1):
            self.move_to_point(waypoints[i], waypoints[i+1])

    def move_to_point(self, current_waypoint, next_waypoint):
        time_to_waypoint = 5
        controller1 = Controller()
        # generate polynomial trajectory and move to current_waypoint
        # next_waypoint is to help determine the velocity to pass current_waypoint
        # first, get the start velocity self.linear_vel, then break that up into x and y components based off self.pose.theta
        v_start = self.linear_vel
        x_v_start = v_start * cos(self.pose.theta)
        y_v_start = v_start * sin(self.pose.theta)
        # Next, set the magnitude of the end velocity to be (next_waypoint-current_waipont)/T and then use the angle of (next_waypoint-current_waipont) to set the x and y components of the end velocity
        v_end_x = (next_waypoint[0]-current_waypoint[0]) / time_to_waypoint
        v_end_y = (next_waypoint[1]-current_waypoint[1]) / time_to_waypoint
        
        # Now that you have all the information, use the polynomial_time_scaling_3rd_order() funtion to calculate the coefficients for the polynomial for bot the x and y components
        a_x = self.polynomial_time_scaling_3rd_order(self.pose.x, x_v_start, current_waypoint[0], v_end_x, time_to_waypoint)
        a_y = self.polynomial_time_scaling_3rd_order(self.pose.y, y_v_start, current_waypoint[1], v_end_y, time_to_waypoint)
        
        # at each time step, use the coefficients to calculate v_x and v_y, then use the magnitute of this velocity (sqrt(v_x^2+v_y^2)) as the linear velocity and
        # set the setpoint of the pd controller to be atan2(v_y, v_x) and get the angular velocity from the pd controller
        for i in range(0, (time_to_waypoint * 10)):
            t = i / 10
 
            x_v = float((a_x[2] + 2 * a_x[1] * t + 3 * a_x[0] * (t**2)).item())
            y_v = float((a_y[2] + 2 * a_y[1] * t + 3 * a_y[0] * (t**2)).item())
            
            controller1.setPoint(atan2(y_v, x_v))
            
            vel_twist = Twist()
            
            vel_twist.linear.x = (sqrt((x_v**2)+(y_v**2)))
            vel_twist.angular.z = controller1.update(self.pose.theta)

            self.get_logger().info(f"-------angle difference{atan2(y_v, x_v) - self.pose.theta}-------{sqrt( ((self.pose.x-current_waypoint[0])**2) + ((self.pose.y-current_waypoint[1])**2) )}----------------{current_waypoint}------------")

            self.vel_pub.publish(vel_twist)
            time.sleep(0.6)

        pass


    def polynomial_time_scaling_3rd_order(self, p_start, v_start, p_end, v_end, T):
        # input: p,v: position and velocity of start/end point
        Matrix_X = np.array([
            [p_start],  
            [p_end],
            [v_start],
            [v_end]
        ])

        Matrix_T = np.array([
            [0, 0, 0, 1],
            [T**3, T**2, T, 1],
            [0, 0, 1, 0],
            [3 *(T**2), 2* T, 1, 0]
        ])

            
        #        T: the desired time to complete this segment of trajectory (in second)
        # output: the coefficients of this polynomial

        A = np.linalg.inv(Matrix_T) @ Matrix_X
        return A

    def odom_callback(self, msg):
        # get pose = (x, y, theta) from odometry topic 
        quarternion = [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,\
                    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]
        (roll, pitch, yaw) = euler_from_quaternion(quarternion)
        self.pose.theta = yaw
        self.pose.x = msg.pose.pose.position.x
        self.pose.y = msg.pose.pose.position.y
        self.linear_vel = msg.twist.twist.linear.x

        # logging once every 100 times (Gazebo runs at 1000Hz; we save it at 10Hz)
        self.logging_counter += 1
        if self.logging_counter == 100:
            self.logging_counter = 0
            self.trajectory.append([self.pose.x, self.pose.y])  # save trajectory
            self.get_logger().info("odom: x=" + str(self.pose.x) +\
                ";  y=" + str(self.pose.y) + ";  theta=" + str(yaw))


def main(args = None):
    rclpy.init(args=args)
    
    # Create the publisher node
    turtlebot_node = Turtlebot()
    
    # Spin so that the node is busy processing
    # while no exceptions are encountered and ROS
    # is executing
    # For this lab - spin rclpy on separate thread
    thread = threading.Thread(target=rclpy.spin, args=(turtlebot_node,), daemon=True)
    thread.start()
    
    # Allow time for other nodes to start
    time.sleep(5)
    
    try:
        turtlebot_node.run()
    except KeyboardInterrupt:
        pass
    finally:
        # save trajectory into csv file
        np.savetxt('trajectory.csv', np.array(turtlebot_node.trajectory), fmt='%f', delimiter=',')
    
        # Destroy the node explicitly
        turtlebot_node.destroy_node()
    
        # Shut down this context
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()