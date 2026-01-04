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
import redis

targetCorner = Float64MultiArray()
targetCorner.data = [0.0, 0.0]

r = redis.Redis(host='localhost', port=6379, db=0)

r.delete('user_command')
r.delete('target_x')
r.delete('target_y')

overrideString = ''
userOverride = False
userPinOverride = False
maxdist1 = 0    
maxdist2 = 0
maxdist3 = 0
maxdist4 = 0
occupied = 0
resolution = 1.0
free = 0
unknown = 0
cellCount = 0
origin = Pose()
position = Float64MultiArray()
width = 0
height = 0
q1 = 0
q2 = 0
q3 = 0
q4 = 0
q1complete = False
q2complete = False
q3complete = False
q4complete = False
mostUnexplored = ''
quadrants = [q1, q2, q3, q4]
c1 = Float64MultiArray()
c2 = Float64MultiArray()
c3 = Float64MultiArray()
c4 = Float64MultiArray()

currentIndex = 0
targetIndex = 0

minCoords = Float64MultiArray()

mindist = 100
xdist2 = 0
ydist2 = 0
dist2 = 100

corners = [c1, c2, c3, c4]
xpos = 0
ypos = 0
yaw = 0
centerX = 0.0
centerY = 0.0
o1 = o2 = o3 = o4 = 0

userOverride = False
userPinOverride = False

def position_callback(msg):
    global resolution
    global xpos
    global ypos
    global position
    position = msg
    xpos = position.data[0]
    ypos = position.data[1]

def orientation_callback(msg):
    global yaw
    yaw = msg.data
    

def grid_callback(msg):
    global origin
    global occupied
    global free
    global unknown
    global cellCount
    global width
    global height
    global q1
    global q2
    global q3
    global q4
    global resolution
    global xpos
    global ypos
    global centerX
    global centerY
    global maxdist1
    global maxdist2
    global maxdist3
    global maxdist4
    global o1, o2, o3, o4
    global mindist
    global xdist2
    global ydist2
    global dist2
    global currentIndex
    global targetIndex
    global targetCorner

    o1 = o2 = o3 = o4 = 0
    centerX = 0.0
    centerY = 0.0
    width = msg.info.width
    height = msg.info.height    
    resolution = msg.info.resolution
    occupied = 0
    free = 0
    unknown = 0
    cellCount = 0
    q1 = 0
    q2 = 0
    q3 = 0
    q4 = 0
    origin = msg.info.origin
    x = 0
    y = 0
    xdist = 0
    ydist = 0
    dist = 0
    maxdist1 = 0
    maxdist2 = 0
    maxdist3 = 0
    maxdist4 = 0
    mindist = 0
    xdist2 = 0
    ydist2 = 0
    dist2 = 100


    '''mapArray = np.array(msg.data, dtype=np.int8)
    map_2d = mapArray.reshape((height,width))

    img = np.full((height, width), 127, dtype=np.uint8)
    img[map_2d == 0] = 255
    img[map_2d == 100] = 0
    pil_img = PIL.Image.fromarray(img, mode='L')
    pil_img.show()
    #pil_img.save('occupancy_map.png')'''

    


    for value in msg.data:
        if value == 0:
            free +=1

    for value in msg.data:
        x_index = cellCount % width #column
        y_index = cellCount // width #row
        x = origin.position.x + (x_index+0.5)*resolution
        y = origin.position.y + (y_index+0.5)*resolution
        centerX = origin.position.x + ((width*resolution) / 2.0)
        centerY = origin.position.y + ((height*resolution) / 2.0)
        xdist = abs(centerX - x)
        ydist = abs(centerY - y)
        dist = math.sqrt(xdist*xdist + ydist*ydist)
        xdist2 = xpos - x
        ydist2 = ypos - y
        dist2 = math.sqrt(xdist2*xdist2 + ydist2*ydist2)

        if value == 100:
            occupied +=1
            
            if dist2 <= mindist:
                mindist = dist2
                minCoords.data = [x, y]

            if y >= centerY:
                if x >= centerX:
                    o1 += 1
                    if dist > maxdist1:
                        maxdist1 = dist
                        c1.data = [x, y]
                        
                else:
                    o2 += 1
                    if dist > maxdist2:
                        maxdist2 = dist
                        c2.data = [x, y]
                        
            else:
                if x <= centerX:
                    o3 += 1
                    if dist > maxdist3:
                        maxdist3 = dist
                        c3.data = [x, y]
                        
                else:
                    o4 += 1
                    if dist > maxdist4:
                        maxdist4 = dist
                        c4.data = [x, y]
        cellCount +=1
                        
    cellCount = 0

    for value in msg.data: 
        x_index = cellCount % width #column
        y_index = cellCount // width #row
        x = origin.position.x + (x_index+0.5)*resolution
        y = origin.position.y + (y_index+0.5)*resolution
        centerX = origin.position.x + width*resolution/2
        centerY = origin.position.y + height*resolution/2
        xdist = abs(centerX - x)
        ydist = abs(centerY - y)
        dist = math.sqrt(xdist*xdist + ydist*ydist)      
        
        if value == -1:
            unknown +=1
            if y_index > height/2:
                if x_index > width/2:
                    if dist <= maxdist1:
                        q1 += 1
                elif x_index < width/2:
                    if dist <= maxdist2:
                        q2 += 1
            elif y_index < height/2:
                if x_index < width/2:
                    if dist <= maxdist3:
                        q3 += 1
                elif x_index > width/2:
                    if dist <= maxdist4:
                        q4 += 1
        cellCount += 1
    
    col = int((xpos - origin.position.x) / resolution)
    row = int((ypos - origin.position.y) / resolution)

    currentIndex = row * width + col

    


def main(args=None):
    global q1
    global q2
    global q3
    global q4
    xdiff = 100
    ydiff = 100
    rclpy.init(args=args)
    node = Node('map')
    mapSubscriber = node.create_subscription(OccupancyGrid, 'map', grid_callback, qos_profile_sensor_data)
    positionSubscriber = node.create_subscription(Float64MultiArray, 'position', position_callback, qos_profile_sensor_data)
    stdscr = curses.initscr()
    orientationSubscriber = node.create_subscription(Float64, 'yaw', orientation_callback, qos_profile_sensor_data)
    anglePublisher = node.create_publisher(Float64MultiArray, 'adjust_course', 1)
    endPublisher = node.create_publisher(Bool, 'exploration_status', 1)
    indexPublisher = node.create_publisher(Int64MultiArray, 'index', 1)
    thread = threading.Thread(target=rclpy.spin, args=(node, ), daemon=True)
    thread.start()
    distance = 100
    cornerName = ''
    mostUnexplored = ''
    q1complete = False
    q2complete = False
    q3complete = False
    q4complete = False
    AngleDifference = Float64MultiArray()
    AngleDifference.data = [0.0, 0.0]
    targetCorner = Float64MultiArray()
    targetCorner.data = [0.0, 0.0]
    c1.data = [0.0, 0.0]
    c2.data = [0.0, 0.0]
    c3.data = [0.0, 0.0]
    c4.data = [0.0, 0.0]
    minCoords.data = [0.0, 0.0]
    previous = 0
    prevArray = [0,0,0,0]
    unexArray = [0,0,0,0]
    cdArray = [100.0, 100.0, 100.0, 100.0]
    userOverride = False
    userPinOverride = False
    unexplored1 = 0
    unexplored2 = 0
    unexplored3 = 0
    unexplored4 = 0
    State = Bool()
    Index = Int64MultiArray()
    overrideString = ''
    pinComplete = False

    finished = False
    ctrlC = False
    while rclpy.ok():
        try:
            
            quadrants = [q1, q2, q3, q4]

            if q1complete == True:
                if q1 - 1000 > unexplored1 and q1 != 0:
                    q1complete = False
                else:
                    q1 = 0
            if q2complete == True:
                if q2 - 1000 > unexplored2 and q2 != 0:
                    q2complete = False
                else:
                    q2 = 0
            if q3complete == True:
                if q3 - 1000 > unexplored3 and q3 != 0:
                    q3complete = False
                else:
                    q3 = 0
            if q4complete == True:
                if q4 - 1000 > unexplored4 and q4 != 0:
                    q4complete = False
                else:
                    q4 = 0

            distance = 100


            
            i = 1
            unexploredCount = 0
            for quadrant in quadrants:
                unexArray[i-1] = quadrant
                if quadrant > unexploredCount:
                    unexploredCount = quadrant
                    mostUnexplored = 'q' + str(i)
                i +=1
            
            value = r.get('user_command')
            overrideString = value.decode('utf-8') if value else None
            r.delete('user_command')

            xval = r.get('target_x')
            targetX = float(xval.decode('utf-8')) if xval else None
            r.delete('target_x')

            yval = r.get('target_y')
            targetY = float(yval.decode('utf-8')) if yval else None
            r.delete('target_y')

            if targetX != None and targetY != None:
                targetCorner.data[0] = targetX
                targetCorner.data[1] = targetY
                cornerName = 'User pin'
                userPinOverride = True
        
            
            if userPinOverride == False:
                if overrideString == '1':
                    targetCorner.data = c1.data
                    cornerName = 'q1'
                    mostUnexplored = cornerName
                    userOverride = True
                    q1complete = False
                elif overrideString == '2':
                    targetCorner.data = c2.data
                    cornerName = 'q2'
                    mostUnexplored = cornerName
                    userOverride = True
                    q2complete = False
                elif overrideString == '3':
                    targetCorner.data = c3.data
                    cornerName = 'q3'
                    mostUnexplored = cornerName
                    userOverride = True
                    q3complete = False
                elif overrideString == '4':
                    targetCorner.data = c4.data
                    cornerName = 'q4'
                    mostUnexplored = cornerName
                    userOverride = True
                    q4complete = False


            if userOverride == False and userPinOverride == False:                
                if mostUnexplored == 'q1' and q1complete == False:
                    targetCorner.data = c1.data
                    cornerName = 'q1'
                elif mostUnexplored == 'q2' and q2complete == False:
                    targetCorner.data = c2.data
                    cornerName = 'q2'
                elif mostUnexplored == 'q3' and q3complete == False:
                    targetCorner.data = c3.data
                    cornerName = 'q3'
                elif mostUnexplored == 'q4' and q4complete == False:
                    targetCorner.data = c4.data
                    cornerName = 'q4'
                elif q1complete and q2complete and q3complete and q4complete:
                    targetCorner.data[0] = centerX
                    targetCorner.data[1] = centerY
                    cornerName = 'exploration complete'
            

            
            
            xdiff = targetCorner.data[0] - xpos
            ydiff = targetCorner.data[1] - ypos
            distance = math.sqrt(xdiff*xdiff + ydiff*ydiff)

            xc1 = c1.data[0] - xpos
            yc1 = c1.data[1] - ypos
            d1 = math.sqrt(xc1*xc1 + yc1*yc1)

            xc2 = c2.data[0] - xpos
            yc2 = c2.data[1] - ypos
            d2 = math.sqrt(xc2*xc2 + yc2*yc2)

            xc3 = c3.data[0] - xpos
            yc3 = c3.data[1] - ypos
            d3 = math.sqrt(xc3*xc3 + yc3*yc3)

            xc4 = c4.data[0] - xpos
            yc4 = c4.data[1] - ypos
            d4 = math.sqrt(xc4*xc4 + yc4*yc4)

            cdArray = [d1, d2, d3, d4]
            
            if userOverride == False and userPinOverride == False:
                if distance < 3.00 and previous - unexploredCount == 0 and unexploredCount !=0:
                    if cornerName == 'q1':
                        q1complete = True
                        unexplored1 = unexploredCount
                    elif cornerName == 'q2':
                        q2complete = True
                        unexplored2 = unexploredCount
                    elif cornerName == 'q3':
                        q3complete = True
                        unexplored3 = unexploredCount
                    elif cornerName == 'q4':
                        q4complete = True
                        unexplored4 = unexploredCount
            elif userOverride == True:
                if distance < 3.00:
                    if cornerName == 'q1' and q1 != 0:
                        q1complete = True
                        unexplored1 = unexploredCount
                        userOverride = False
                    elif cornerName == 'q2' and q2 != 0:
                        q2complete = True
                        unexplored2 = unexploredCount
                        userOverride = False
                    elif cornerName == 'q3' and q3 != 0:
                        q3complete = True
                        unexplored3 = unexploredCount
                        userOverride = False
                    elif cornerName == 'q4' and q4 != 0:
                        q4complete = True
                        unexplored4 = unexploredCount
                        userOverride = False
            elif userPinOverride == True:
                if distance < 0.25:
                    userPinOverride = False

            k = 0
            for dist in cdArray:
                if dist < 3.00 and prevArray[k] - unexArray[k] == 0 and unexArray[k] != 0:
                    if k == 0 and q1complete == False:
                        q1complete = True
                        unexplored1 = unexArray[k]
                        userOverride = False
                    elif k == 1 and q2complete == False:
                        q2complete = True
                        unexplored2 = unexArray[k]
                        userOverride = False
                    elif k == 2 and q3complete == False:
                        q3complete = True
                        unexplored3 = unexArray[k]
                        userOverride = False
                    elif k == 3 and q4complete == False:
                        q4complete = True
                        unexplored4 = unexArray[k]
                        userOverride = False
                k += 1

            desired_yaw = math.atan2(ydiff, xdiff)
            angle_diff = desired_yaw - yaw
            angle_diff = math.atan2(math.sin(angle_diff), math.cos(angle_diff))

            occupied_yaw = math.atan2(xdist2, ydist2)
            diff_occupied = occupied_yaw - yaw
            diff_occupied = math.atan2(math.sin(diff_occupied), math.cos(diff_occupied))


            AngleDifference.data[0] = angle_diff
            AngleDifference.data[1] = diff_occupied
            anglePublisher.publish(AngleDifference)
            
            stdscr.refresh()
            stdscr.addstr(1,1, 'Free: ' + str(free)+'    Current index: '+str(currentIndex)+'   ')
            stdscr.addstr(2,1, 'Occupied: ' + str(occupied)+'    ')
            stdscr.addstr(3,1, 'Unknown: ' + str(unknown)+'    ')
            stdscr.addstr(4,1, 'CellCount: ' + str(cellCount)+'    ')
            stdscr.addstr(5,1, f'Origin: ({origin.position.x}, {origin.position.y})      ')
            stdscr.addstr(6, 1, f'q1: {q1} u1: {unexplored1}          ')
            stdscr.addstr(7, 1, f'q2: {q2} u2: {unexplored2}          ')
            stdscr.addstr(8, 1, f'q3: {q3} u3: {unexplored3}          ')
            stdscr.addstr(9, 1, f'q4: {q4} u4: {unexplored4}          ')
            stdscr.addstr(10,1, f'Current Position: ({xpos}, {ypos})    ')
            stdscr.addstr(11,1, f'C1: ({c1.data[0]}, {c1.data[1]})    ')
            stdscr.addstr(12,1, f'C2: ({c2.data[0]}, {c2.data[1]})    ')
            stdscr.addstr(13,1, f'C3: ({c3.data[0]}, {c3.data[1]})    ')
            stdscr.addstr(14,1, f'C4: ({c4.data[0]}, {c4.data[1]})    ')
            stdscr.addstr(15,1, 'Target Corner: '+ cornerName + f'     Distance to robot: {distance}')
            stdscr.addstr(16, 1, f'Target Corner: ({targetCorner.data[0]}, {targetCorner.data[1]})')
            stdscr.addstr(17,1, f'Desired Yaw: {desired_yaw} Angle to robot: {angle_diff}' + '        ')
            stdscr.addstr(18,1, f'Closest Occupied: ({minCoords.data[0]}, {minCoords.data[1]})    ')
            stdscr.addstr(19,1, f'Occupied Yaw: {occupied_yaw} Angle to robot: {diff_occupied}' + '        ')
            stdscr.addstr(20, 1, f'Unexplored Count: {unexploredCount}     ')
            stdscr.addstr(21, 1, f'Center: ({centerX}, {centerY})      ')
            stdscr.addstr(22, 1, f'Completion Status: {q1complete}, {q2complete}, {q3complete}, {q4complete}   ')
            r.mset({
                'free': free,'occupied': occupied, 'unknown': unknown,
                'originx': origin.position.x, 'originy': origin.position.y,
                'q1': q1, 'q2': q2, 'q3': q3, 'q4': q4,
                'xpos': xpos, 'ypos': ypos,
                'c1x': c1.data[0], 'c1y': c1.data[1],
                'c2x': c2.data[0], 'c2y': c2.data[1],
                'c3x': c3.data[0], 'c3y': c3.data[1],
                'c4x': c4.data[0], 'c4y': c4.data[1],
                'targetCorner': cornerName, 'distance': distance,
                'targetCornerX': targetCorner.data[0], 'targetCornerY': targetCorner.data[1],
                'q1complete': str(q1complete), 
                'q2complete': str(q2complete), 
                'q3complete': str(q3complete), 
                'q4complete': str(q4complete),
                'resolution': resolution,
                'width': width,
                'height': height
                })
            

            tcol = int((targetCorner.data[0] - origin.position.x) / resolution)
            trow = int((targetCorner.data[1] - origin.position.y) / resolution)
            targetIndex = trow * width + tcol

            j = 0
            for quadrant in quadrants:
                prevArray[j] = quadrant
                j +=1
            previous = unexploredCount
            Index.data = [currentIndex, targetIndex]
            
            indexPublisher.publish(Index)
            
            if q1complete and q2complete and q3complete and q4complete and distance < 0.5:
                finished = True
                State.data = finished
                endPublisher.publish(State)
                break
            
            
            
            
            
        except KeyboardInterrupt:
            print('Caught Ctrl+C, ending...')
            ctrlC = True
            finished = True
            State.data = finished
            endPublisher.publish(State)
            curses.endwin()
            rclpy.shutdown()
            
            break
    
    if ctrlC == True:
        print('user interrupt')
    
    else:
        finished = True
        State.data = finished
        endPublisher.publish(State)
        curses.endwin()
        rclpy.shutdown()

        print('Exploration complete!')
    

if __name__ == '__main__':
    main()
