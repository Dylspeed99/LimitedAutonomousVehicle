import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
import curses
from tf2_ros import Buffer, TransformListener
import threading
from rclpy.duration import Duration
from std_msgs.msg import Float64MultiArray, Float64, Bool
from tf_transformations import euler_from_quaternion
import math

stdscr = curses.initscr()
finished = False



class positionSubscriber(Node):
    def __init__(self):
        super().__init__('Position_subscriber')
        print('Subscribing to robot position...')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.timer = self.create_timer(0.05, self.lookup_robot_transform)
        self.positionPublisher = self.create_publisher(Float64MultiArray, 'position', 1)
        self.orientationPublisher = self.create_publisher(Float64, 'yaw', 1)
        self.endSubscriber = self.create_subscription(Bool,'exploration_status', self.status_callback, qos_profile_sensor_data)
    
    def lookup_robot_transform(self):
        try:
            transform = self.buffer.lookup_transform(
                'map', # start frame -> the origin
                'base_footprint', # where the robot is at
                rclpy.time.Time()
            )
            xpos = transform.transform.translation.x
            ypos = transform.transform.translation.y
            q = transform.transform.rotation
            quat = [q.x, q.y, q.z, q.w]
            _, _, yaw = euler_from_quaternion(quat)
            Yaw = Float64()
            Yaw.data = yaw
            stdscr.refresh()
            stdscr.addstr(1, 1, 'X position: ' + str(xpos) +'         ')
            stdscr.addstr(2, 1, 'Y position: ' + str(ypos)+'         ')
            stdscr.addstr(3, 1, 'Yaw: ' + str(yaw) + '    ')
            coords = Float64MultiArray()
            coords.data = [xpos, ypos]
            self.positionPublisher.publish(coords)
            self.orientationPublisher.publish(Yaw)
        
        except Exception:
            stdscr.clear()
            stdscr.addstr(1 , 1,"Couldn't find coords")
    
    def status_callback(self, msg):
        global finished
        finished = msg.data

def main(args=None):
    rclpy.init(args=args)
    node = positionSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        curses.endwin()
        print('Caught Ctrl+C, ending...')
    except finished == True:
        curses.endwin()
        print('Exploration finished!')
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()
