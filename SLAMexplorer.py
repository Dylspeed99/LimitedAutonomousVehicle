import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import threading
import curses
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Int64, Float64
from std_msgs.msg import Bool
from std_msgs.msg import Int64MultiArray, Float64MultiArray
from irobot_create_msgs.msg import HazardDetectionVector
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose
import redis

r = redis.Redis(host='localhost', port=6379, db=0)

dataPoint = 0
hit = False
leftHit = False
leftVal = 100.0
rightVal = 100.0
closeval = 100.0
middleval = 100.0
edgeval = 100.0
backval = 100.0
rightback = 100.0
leftback = 100.0
trigger = -1
backtrigger = -1
occupied = 0
free = 0
unknown = 0
cellCount = 0
origin = Pose()
angle_diff = 0.0
diff_occupied = 0.0
rightCloser = False
finished = False


stdscr = curses.initscr()

def hazard_callback(msg):
    global hit
    global leftHit
    hit = False
    bump_frames = ['bump_left', 'bump_front_left','bump_front_center','bump_front_right', 'bump_right']
    left_frames = ['bump_left', 'bump_front_left','bump_front_center']
    for detection in msg.detections:
        if detection.type == detection.BUMP:
            if detection.header.frame_id in bump_frames:
                hit = True
                if detection.header.frame_id in left_frames:
                    leftHit = True
                else:
                    leftHit = False
            else:
                hit = False
        else:
            hit = False

def scan_callback(msg):
    global closeval
    global middleval
    global edgeval
    global backval
    global dataPoint
    global trigger
    global backtrigger
    closeval = 100.0
    backval = 100.0
    middleval = 100.0
    edgeval = 100.0
    dataPoint = 0
    trigger = -1
    backtrigger = -1
    for range in msg.ranges:
        dataPoint +=1
        if range <= closeval:
            if dataPoint <= 810 or dataPoint >= 2430:
                closeval = range
                trigger = dataPoint - 1
        
        if range <= middleval:
            if dataPoint <= 610 or dataPoint >= 2630:
                middleval = range
        
        if range <= edgeval:
            if 610 < dataPoint < 810 or 2430 <dataPoint < 2630:
                edgeval = range


        if range <= backval:
            if 810 < dataPoint < 2430:
                backval = range
                backtrigger = dataPoint - 1


def direction_callback(msg):
    global rightCloser
    global rightVal
    global leftVal
    global rightback
    global leftback
    i=0
    rightVal = 100.0
    leftVal = 100.0
    rightback = 100.0
    leftback = 100.0
    for range in msg.ranges:
        i +=1
        if i <= 810:
            if range <= leftVal:
                leftVal = range
        elif i >= 2430:
            if range <= rightVal:
                rightVal = range
        elif 810 < i <= 1620:
            if range <= leftback:
                leftback = range
        elif 1620 < i < 2430:
            if range <= rightback:
                rightback = range


    if rightVal <= leftVal:
        rightCloser = True
    elif leftVal <= rightVal:
        rightCloser = False

def grid_callback(msg):
    global origin
    global occupied
    global free
    global unknown
    global cellCount

    occupied = 0
    free = 0
    unknown = 0
    cellCount = 0
    origin = msg.info.origin

    for value in msg.data:
        cellCount +=1
        if value == 0:
            free +=1
        elif value == 100:
            occupied +=1
        elif value == -1:
            unknown +=1

def orientation_callback(msg):
    global angle_diff
    global diff_occupied
    angle_diff = msg.data[0]
    diff_occupied = msg.data[1]

def end_callback(msg):
    global finished
    finished = msg.data

def main(args=None):
    rclpy.init(args=args)
    
    print('Connecting to LiDAR...')
    node = Node('SLAM')
    scan_subscription = node.create_subscription(LaserScan, 'scan', scan_callback, qos_profile_sensor_data)
    drivePublisher = node.create_publisher(Twist, "/cmd_vel", 1)
    bumpSubscriber = node.create_subscription(HazardDetectionVector, 'hazard_detection', hazard_callback, qos_profile_sensor_data)
    directionSubscriber = node.create_subscription(LaserScan, 'scan', direction_callback, qos_profile_sensor_data)
    mapSubscriber = node.create_subscription(OccupancyGrid, 'map', grid_callback, qos_profile_sensor_data)
    orientationSubscriber = node.create_subscription(Float64MultiArray, 'adjust_course', orientation_callback, qos_profile_sensor_data)
    endSubscriber = node.create_subscription(Bool, 'exploration_status', end_callback, qos_profile_sensor_data)

    thread = threading.Thread(target=rclpy.spin, args=(node, ), daemon=True)
    thread.start()
    speed = 0.0
    turn = 0.0
    rate = node.create_rate(20, node.get_clock())
    message = ''


    while rclpy.ok():
        try:
            
            driveInstructions = Twist()
            override = Twist()
            if hit == True:
                speed = -0.25
                if leftHit:
                    turn = -1.0
                else:
                    turn = 1.0               
                driveInstructions.linear.x = speed
                driveInstructions.angular.z = turn
            
            elif closeval <= 0.5:
                if middleval <= 0.5 or edgeval <= 0.25:    
                    speed = 0.0
                    driveInstructions.linear.x = speed
                        

                    if trigger <= 810:
                        turn = -0.1
                    elif trigger >= 2430:
                        turn = 0.1
                    
                    message = 'Avoiding obstacle...                    '  


                    if rightVal < 0.5 and leftVal < 0.5:
                        if rightVal < 0.25 and leftVal <0.25:
                            if rightCloser:
                                while leftVal <= 0.25:
                                    override.angular.z = 0.1
                                    turn = 0.1
                                    drivePublisher.publish(override)
                                    stdscr.refresh()
                                    stdscr.addstr(1,1, 'Middleval: ' + str(middleval) +' Edgeval: ' + str(edgeval) + '    ')
                                    stdscr.addstr(2,1, 'Rightval: ' + str(rightVal) + '    ')
                                    stdscr.addstr(3,1, 'Leftval: ' + str(leftVal) + '    ')
                                    stdscr.addstr(4,1, f'Rightback: {rightback}      ')
                                    stdscr.addstr(5,1, f'Leftback: {leftback}      ')
                                    stdscr.addstr(6,1, 'Linear Speed: ' + str(speed) +'     ')
                                    stdscr.addstr(7,1, 'Turning Speed: ' + str(turn) + '     ')
                                    stdscr.addstr(8,1, 'Hit something: ' + str(hit)+'   ')
                                    stdscr.addstr(9, 1, f'Angle difference: {angle_diff}        ')
                                    stdscr.addstr(10,1, 'Both Sides Close Override          ')
                                    r.set('speed', speed)
                                    r.set('turn', turn)
                                    r.set('angle_diff', angle_diff)
                                    
                                    
                                    
                                
                                    
                            else:
                                while rightVal <= 0.25:
                                    override.angular.z = -0.1
                                    turn = -0.1
                                    drivePublisher.publish(override)
                                    stdscr.refresh()
                                    stdscr.addstr(1,1, 'Middleval: ' + str(middleval) +' Edgeval: ' + str(edgeval) + '    ')
                                    stdscr.addstr(2,1, 'Rightval: ' + str(rightVal) + '    ')
                                    stdscr.addstr(3,1, 'Leftval: ' + str(leftVal) + '    ')
                                    stdscr.addstr(4,1, f'Rightback: {rightback}      ')
                                    stdscr.addstr(5,1, f'Leftback: {leftback}      ')
                                    stdscr.addstr(6,1, 'Linear Speed: ' + str(speed) +'     ')
                                    stdscr.addstr(7,1, 'Turning Speed: ' + str(turn) + '     ')
                                    stdscr.addstr(8,1, 'Hit something: ' + str(hit)+'   ')
                                    stdscr.addstr(9, 1, f'Angle difference: {angle_diff}        ')
                                    stdscr.addstr(10,1, 'Both Sides Close Override          ')
                                    r.set('speed', speed)
                                    r.set('turn', turn)
                                    r.set('angle_diff', angle_diff)

                                    
                                
                        elif rightVal < 0.25:
                            turn = 0.1
                        elif leftVal < 0.25:
                            turn = -0.1
                            
                        else:
                            speed = 0.15
                            turn = 0.0
                            
                else:
                    speed = 0.15
                    turn = 0.0
                    message = 'Heading to target...               '          
                    
                driveInstructions.linear.x = speed
                driveInstructions.angular.z = turn
            
            elif abs(angle_diff) > 0.348:  #20 degrees off course
                if abs(angle_diff) > 2.5:
                    while abs(angle_diff) > 0.348:
                        if angle_diff > 0.0:
                            override.linear.x = 0.0
                            override.angular.z = 0.1
                            speed = 0.0
                            turn = 0.1
                        else:
                            override.linear.x = 0.0
                            override.angular.z = -0.1
                            speed = 0.0
                            turn = -0.1
                        drivePublisher.publish(override)
                        stdscr.refresh()
                        stdscr.addstr(1,1, 'Middleval: ' + str(middleval) +' Edgeval: ' + str(edgeval) + '    ')
                        stdscr.addstr(2,1, 'Rightval: ' + str(rightVal) + '    ')
                        stdscr.addstr(3,1, 'Leftval: ' + str(leftVal) + '    ')
                        stdscr.addstr(4,1, f'Rightback: {rightback}      ')
                        stdscr.addstr(5,1, f'Leftback: {leftback}      ')
                        stdscr.addstr(6,1, 'Linear Speed: ' + str(speed) +'     ')
                        stdscr.addstr(7,1, 'Turning Speed: ' + str(turn) + '     ')
                        stdscr.addstr(8,1, 'Hit something: ' + str(hit)+'   ')
                        stdscr.addstr(9, 1, f'Angle difference: {angle_diff}        ')
                        stdscr.addstr(10,1, 'Angle way too high override         ')
                        r.set('speed', speed)
                        r.set('turn', turn)
                        r.set('angle_diff', angle_diff)

                if leftVal < 0.75 and angle_diff > 0.0:
                    speed = 0.15
                    turn = 0.0
                
                elif rightVal < 0.75 and angle_diff < 0.0:
                    speed = 0.15
                    turn = 0.0

                else:
                    speed = 0.0
                    #if you turning back into something go straight
                    #else keep turning it should fix it
                    while abs(angle_diff) > 0.348:
                        if leftVal < 0.5 or rightVal < 0.5:
                            break   
                        if angle_diff > 0.348:
                            if rightback < 0.75:
                                if closeval <0.5:
                                    override.linear.x = 0.0
                                    override.angular.z = -0.1
                                else:
                                    override.linear.x = 0.15
                                    override.angular.z = 0.0
                            else:
                                override.angular.z = 0.1
                                override.linear.x = 0.0
                        else:
                            if leftback < 0.75:
                                if closeval <0.5:
                                    override.linear.x = 0.0
                                    override.angular.z = 0.1
                                else:
                                    override.linear.x = 0.15
                                    override.angular.z = 0.0
                            else:
                                override.angular.z = -0.1
                                override.linear.x = 0.0

                        drivePublisher.publish(override)
                        stdscr.refresh()
                        stdscr.addstr(1,1, 'Middleval: ' + str(middleval) +' Edgeval: ' + str(edgeval) + '    ')
                        stdscr.addstr(2,1, 'Rightval: ' + str(rightVal) + '    ')
                        stdscr.addstr(3,1, 'Leftval: ' + str(leftVal) + '    ')
                        stdscr.addstr(4,1, f'Rightback: {rightback}      ')
                        stdscr.addstr(5,1, f'Leftback: {leftback}      ')
                        stdscr.addstr(6,1, 'Linear Speed: ' + str(speed) +'     ')
                        stdscr.addstr(7,1, 'Turning Speed: ' + str(turn) + '     ')
                        stdscr.addstr(8,1, 'Hit something: ' + str(hit)+'   ')
                        stdscr.addstr(9, 1, f'Angle difference: {angle_diff}        ')
                        stdscr.addstr(10,1, 'Angle too high override         ')
                        r.set('speed', speed)
                        r.set('turn', turn)
                        r.set('angle_diff', angle_diff)

                    
                driveInstructions.linear.x = speed
                driveInstructions.angular.z = turn
                drivePublisher.publish(driveInstructions)

            else:
                speed = 0.15
                turn = 0.0
                driveInstructions.linear.x = speed
                driveInstructions.angular.z = turn
                message = 'Heading to target...                       '
            
                    
            
            drivePublisher.publish(driveInstructions)
            stdscr.refresh()
            stdscr.addstr(1,1, 'Middleval: ' + str(middleval) +' Edgeval: ' + str(edgeval) + '    ')
            stdscr.addstr(2,1, 'Rightval: ' + str(rightVal) + '    ')
            stdscr.addstr(3,1, 'Leftval: ' + str(leftVal) + '    ')
            stdscr.addstr(4,1, f'Rightback: {rightback}      ')
            stdscr.addstr(5,1, f'Leftback: {leftback}      ')
            stdscr.addstr(6,1, 'Linear Speed: ' + str(speed) +'     ')
            stdscr.addstr(7,1, 'Turning Speed: ' + str(turn) + '     ')
            stdscr.addstr(8,1, 'Hit something: ' + str(hit)+'   ')
            stdscr.addstr(9, 1, f'Angle difference: {angle_diff}        ')
            stdscr.addstr(10, 1, message)
            
            r.set('speed', speed)
            r.set('turn', turn)
            r.set('angle_diff', angle_diff)

            if finished == True:
                curses.endwin()
                print(closeval)
                print(dataPoint)
                print('Exploration Complete!')
                rclpy.shutdown()
                break
            rate.sleep()
            
            
        except KeyboardInterrupt:
            
            curses.endwin()
            print(closeval)
            print(dataPoint)
            rclpy.shutdown()
            print('Caught Ctrl+C, ending...')
            break
        

if __name__ == '__main__':
    main()

