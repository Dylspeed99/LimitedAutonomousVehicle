import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import threading
import curses
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Int64
from std_msgs.msg import Bool
from std_msgs.msg import Int64MultiArray
from irobot_create_msgs.msg import HazardDetectionVector
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose
from std_msgs.msg import Float64MultiArray, Float64
import math
import numpy as np
import matplotlib.pyplot as plt
import PIL.Image
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

callback = False
global index
index = 0
targetIndex = 0
yaw = 0.0

def start_http_server():
    server_address = ('0.0.0.0', 8000)
    httpd = ThreadingHTTPServer(server_address, SimpleHTTPRequestHandler)
    httpd.serve_forever()

thread2 = threading.Thread(target=start_http_server, daemon=True)
thread2.start()

def orientation_callback(msg):
    global yaw
    yaw = msg.data

def index_callback(msg):
    global index
    global targetIndex
    index = msg.data[0]
    targetIndex = msg.data[1]




def grid_callback(msg):
    global height
    global width
    global mapArray
    global pil_img
    global callback
    global xpos
    global ypos
    global yaw

    width = msg.info.width
    height = msg.info.height
    mapArray = np.array(msg.data, dtype=np.int8)
    
    mapArray[index] = 50

    mapArray[index+width*3] = 50
    mapArray[index+width*3+1] = 50
    mapArray[index+width*2+2] = 50
    mapArray[index+width+3] = 50
    mapArray[index+3] = 50
    mapArray[index-width+3] = 50
    mapArray[index-width*2+2] = 50
    mapArray[index-width*3+1] = 50
    mapArray[index-width*3] = 50
    mapArray[index-width*3-1] = 50
    mapArray[index-width*2-2] = 50
    mapArray[index-width-3] = 50
    mapArray[index-3] = 50
    mapArray[index+width-3] = 50
    mapArray[index+width*2-2] = 50
    mapArray[index+width*3-1] = 50

    mapArray[targetIndex] = 51
    mapArray[targetIndex+2] = 51
    mapArray[targetIndex-2] = 51
    mapArray[targetIndex+width+2] = 51
    mapArray[targetIndex+width-2] = 51
    mapArray[targetIndex-width+2] = 51
    mapArray[targetIndex-width-2] = 51
    mapArray[targetIndex+width*2] = 51
    mapArray[targetIndex-width*2] = 51
    mapArray[targetIndex+width*2+1] = 51
    mapArray[targetIndex-width*2-1] = 51
    mapArray[targetIndex+width*2-1] = 51
    mapArray[targetIndex-width*2+1] = 51
    
    indexArray = [index+width*3, index+width*3+1, index+width*2+2, index+width+3, index+3, index-width+3, index-width*2+2, index-width*3+1, index-width*3, index-width*3-1, index-width*2-2, index-width-3, index-3, index+width-3, index+width*2-2, 
    index+width*3-1]

    pi = math.pi
    if yaw > 0:
        center = (16 - round(yaw/pi * 8)) % 16
        
    else:
        yaw = abs(yaw)
        center = (round(yaw/pi * 8)) % 16
        
    center = (center+4) % 16
    right = (center + 1) % 16
    left = (center - 1) % 16

    mapArray[indexArray[center]] = 100
    mapArray[indexArray[right]] = 100
    mapArray[indexArray[left]] = 100



    map_2d = mapArray.reshape((height,width))
    

    img = np.full((height, width), 127, dtype=np.uint8)
    img[map_2d == 0] = 255
    img[map_2d == 50] = 150
    img[map_2d == 51] = 51
    img[map_2d == 100] = 0
    pil_img = PIL.Image.fromarray(img, mode='L')
    
    pil_img = pil_img.transpose(PIL.Image.FLIP_TOP_BOTTOM)
    pil_img.save('occupancy_map.png')
    
    


def main(args=None):
    rclpy.init(args=args)
    node = Node('image')
    mapSubscriber = node.create_subscription(OccupancyGrid, 'map', grid_callback, qos_profile_sensor_data)
    positionSubscriber = node.create_subscription(Int64MultiArray, 'index', index_callback, qos_profile_sensor_data)
    orientationSubscriber = node.create_subscription(Float64, 'yaw', orientation_callback, qos_profile_sensor_data)

    thread = threading.Thread(target=rclpy.spin, args=(node, ), daemon=True)
    thread.start()

    
    while rclpy.ok():
        try:
            a=1
            '''
            stdscr.refresh()
            stdscr.addstr(1,1, f'Index: {index}     ')
            '''
            print(targetIndex)
            
            

        
        except KeyboardInterrupt:
            print('Caught Ctrl+C, ending...')


            rclpy.shutdown()
            
            break
            

if __name__ == '__main__':
    main()
