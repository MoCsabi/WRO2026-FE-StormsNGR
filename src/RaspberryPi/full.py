#! /usr/bin/python
'''The main python file, it contains the code for both robot runs and helper functions'''
from dataclasses import dataclass
import dataclasses
import json
from math import acos, asin, atan2, cos, degrees, pi, atan, ceil, copysign, floor, sin, sqrt, tan
import os
import multiprocessing as mp
import random
import threading
from time import sleep, time

import numpy as np
from log import *
from utilities import func_thread
from sys import argv

import cv2
from picamera2 import Picamera2

run_type = None
#full_wro.service

def assignArgs(args: list) -> None:
    global run_type
    for i in args:
        match i:
            case "-obs":
                run_type = "Obstacle"
            case "-ope":
                run_type = "Open"
            case "-tst":
                run_type = "Test"
            case "-2nd":
                run_type = "2nd day"
            case "-repeat":
                run_type = "Repeat"
            case _:
                log.error(f"System argument {i} is not recognized")
                log.save_logs_to_file()
                log.save_temp_logs_to_file()
             

if len(argv) > 1:
    assignArgs(argv[1:])
    with open(directory / "args.txt","w") as file:
        for i in argv[1:]:
            file.write(i+"\n")
else:
    with open(directory / "args.txt","r") as file:
        args = file.readlines()
        args = [i.replace("\n","") for i in args]
    assignArgs(args)


TURNTARGET_INNER=0
TURNTARGET_INNER_OBS=1
TURNTARGET_MIDDLE=2
TURNTARGET_OUTER_OBS=3
TURNTARGET_OUTER=4

DETECTION_TURN_RADIUS_RIGHT=10
'''How many cm to turn in detection_careful manouver 1 (forward 70° arc)'''
DETECTION_TURN_RADIUS_LEFT=12
DETECTION_BACKWARDS_TURN_RADIUS_RIGHT=20
'''How many cm to turn in detection_optimized manouver 2 (backward arc)'''
DETECTION_BACKWARDS_TURN_RADIUS_LEFT=20
class OneArcDists():
    FAST_RIGHT=15
    FAST_LEFT=19
    DEFAULT_RIGHT=15
    DEFAULT_LEFT=15
    SLOW_RIGHT=6
    SLOW_LEFT=9

laneWallDists=[20, 40, 50, 60, 80]
'''Indexed by lane (left/right). 0:left,..,4:right'''
def angularToXy(angle:int, distance:int):
    '''Helper method to convert angular (angle distance) coordinates into x and y coordinates'''
    x=distance*sin(angle/180*pi)
    y=distance*cos(angle/180*pi)
    return x,y

def XyToAngular(x:int,y:int)->tuple[float,float]:
    '''Helper method to convert x and y coordinates into angle and distance'''
    #if x==0: return 0, y
    #if y==0: return ((-pi/2, -x) if x <0 else (pi/2, x))
    angle=atan2(x,y)
    distance=sqrt(pow(x,2)+pow(y,2))
    angle=angle/pi*180
    return angle,distance
OBJECT_EMPTY=-100
@dataclass
class Object:
    '''Dataclass representing a detected object'''
    objStart:tuple[float,float]=(OBJECT_EMPTY,OBJECT_EMPTY)
    '''The leftmost point of the object'''
    objEnd:tuple[float,float]=(OBJECT_EMPTY,OBJECT_EMPTY)
    '''The rightmost point of the object'''
    relToAbsX:int=-1
    relToAbsY:int=-1
    angle:float=-1
    height:int=10
    ground_level:int=0
    '''The rotation of the object (relative to the walls)'''
    def getCenter(self)->tuple[int,int]:
        '''Getter method of 'center' property
        
        Returns the center of the detected object (average of objStart and objEnd)'''
        return ((self.objStart[0]+self.objEnd[0])/2,(self.objStart[1]+self.objEnd[1])/2)
    center=property(getCenter,None,None)
    '''Returns the center of the detected object (average of objStart and objEnd)'''
    def isEmpty(self)->bool:
        '''Getter method of 'empty' property
        
        True if object was not found'''
        if self.objStart[0]==OBJECT_EMPTY: log.warn(f"EMPTY OBJ {self.center, self.objStart, self.objEnd}")
        return True if self.objStart[0]==OBJECT_EMPTY else False
    empty=property(isEmpty,None,None)
    '''True if object was not found'''
    
    def toAbsolute(self):
        '''Returns this object converted to absolute position'''
        objStartAbs=[self.objStart[0]+self.relToAbsX,self.objStart[1]+self.relToAbsY]
        objEndAbs=[self.objEnd[0]+self.relToAbsX,self.objEnd[1]+self.relToAbsY]
        return Object(objStartAbs,objEndAbs, height=self.height, angle=self.angle, ground_level=self.ground_level)
    def toRelAngle(self):
        relStartAngle,startDist=XyToAngular(*self.objStart)
        relEndAngle,endDist=XyToAngular(*self.objEnd)
        relStartAngle-=self.angle
        relEndAngle-=self.angle
        return Object(angularToXy(relStartAngle,startDist),angularToXy(relEndAngle,endDist),angle=0, height=self.height, ground_level=self.ground_level)
    def toRelative(self):
        '''Returns this object converted to relative position'''
        objStartRel=[self.objStart[0]-self.relToAbsX,self.objStart[1]-self.relToAbsY]
        objEndRel=[self.objEnd[0]-self.relToAbsX,self.objEnd[1]-self.relToAbsY]
        return Object(objStartRel,objEndRel, height=self.height, angle=self.angle, ground_level=self.ground_level)

CAMERA_ANGLE_OFFSET=0 #how much (degrees) the camera is rotated to the left relative to the robot
HORIZONTAL_FOV_RIGHT=58.1 #58.1
HORIZONTAL_FOV_LEFT=53.1
VERTICAL_FOV=45.49
CAMERA_VERTICAL_TILT=10 #10.76
cameraPos=(0,-4,19.5)
C_GREEN=1
'''Constant for the color Green. Used for obstacle color detection and storing.'''
C_RED=2
'''Constant for the color Red. Used for obstacle color detection and storing.'''
C_NONE=0
RMG_BORDER=50 #red-green
WHITE_BORDER=40 #65
FILTER_RATIO_BORDER=0.4
FILTER_RATIO_SMALL_BORDER=0.2
CAMERA_SENSOR_CENTER=310
ANALYSE_NTH_PIXELS=4
'''Analyse every this many pixel'''

def mapPointToCam(point:tuple[int,int,int])-> tuple:
    log.debug("mapPointToCam %s %s %s"%point)
    x_diff_angle=(degrees(atan((point[0])/(point[1]-cameraPos[1])))+CAMERA_ANGLE_OFFSET)
    px=CAMERA_SENSOR_CENTER+x_diff_angle*(640/(HORIZONTAL_FOV_LEFT if x_diff_angle<0 else HORIZONTAL_FOV_RIGHT))
    py=240-(degrees(atan((point[2]-cameraPos[2])/(point[1]-cameraPos[1])))+CAMERA_VERTICAL_TILT)*(480/VERTICAL_FOV)
    if px<0: px=0
    if px>=640: px=639
    if py<0: py=0
    if py>=480: py=479
    return (round(px),round(py))
@dataclass
class CamInstruction:
    instruction:str
    object:Object
    not_modified_sign:bool
    modified_sign:bool
    
main_pipe,cam_pipe = mp.Pipe()
def encompassObj(obj:Object)->tuple[int,int,int,int]:
    z0=obj.ground_level
    z1=obj.height+obj.ground_level
    x0=obj.objStart[0]
    x1=obj.objEnd[0]
    y0=obj.getCenter()[1]
    y1=y0+5
    return findEncompassingRect([
        #BOTTOM SQUARE - top view
        mapPointToCam( (x0,y0,z0) ), #bl
        mapPointToCam( (x1,y0,z0) ), #br
        mapPointToCam( (x0,y1,z0) ), #tl
        mapPointToCam( (x1,y1,z0) ), #tr
        #TOP SQUARE - top view
        mapPointToCam( (x0,y0,z1) ), #bl
        mapPointToCam( (x1,y0,z1) ), #br
        mapPointToCam( (x0,y1,z1) ), #tl
        mapPointToCam( (x1,y1,z1) ), #tr
    ])
def findEncompassingRect(points:list[tuple[int,int]])->tuple[int,int,int,int]:
    left=10000
    right=-1
    top=10000
    bot=-1
    for p in points:
        if p[0]<left: left=p[0]
        if p[0]>right: right=p[0]
        if p[1]<top: top=p[1]
        if p[1]>bot: bot=p[1]
    return (left,right,top,bot)
cam_found_modified_sign:bool=False
photo_id=0
def camLog(ptr, points:tuple[int,int,int,int], rmg):
    global photo_id
    data = {
        "name": f"snapshot{ptr}.png",
        "points": ((points[0],points[2]),(points[1],points[3])),
        "rmg": rmg,
        "id": ptr,
        "time": time()
    }
    photo_id+=1

    jdata = json.dumps(data)

    with open(directory / "logs/img.stormslogtemp","w") as f:
        f.write(jdata)
        f.flush()
            
    with open(directory / "logs/img.stormslog","a") as f:
        f.write(jdata)
        f.write("\n")
        f.flush()
    
def camCropAvg(rect,img):
    imgCut = img[rect[2]:rect[3],rect[0]:rect[1]]
    #filter out whiteand black
    return cv2.mean(imgCut)
def respond(pipe,color,found_modified,log_data):
    pipe.send((color,found_modified,log_data))
WHITE_MASK=50 #65
GREEN_MASK=50
RED_MASK=120
def filterBW(rect,img,col)->float:
    global wcrop_id
    imgCut = img[rect[2]:rect[3],rect[0]:rect[1]]
    # imgCut=img
    white_mask=cv2.bitwise_not(cv2.inRange(imgCut,(WHITE_MASK,0,0),(255,255,255)))
    green_mask=cv2.bitwise_not(cv2.inRange(imgCut,(0,0,0),(255,GREEN_MASK,255)))
    red_mask=cv2.bitwise_not(cv2.inRange(imgCut,(0,0,0),(255,255,RED_MASK)))
    combined_mask=(cv2.bitwise_and((green_mask if col==C_GREEN else red_mask),white_mask))
    cv2.imwrite(f"whitemaskwcrop_{wcrop_id}.png",cv2.bitwise_and(imgCut,imgCut,mask=combined_mask))
    wcrop_id+=1
    return float(cv2.countNonZero(combined_mask))/((rect[1]-rect[0])*(rect[3]-rect[2]))
W_CROP_BORDER=5
def crop(rect,img): return img[rect[2]:rect[3],rect[0]:rect[1]]

def wFilter(rect,img):
    imgCut=crop(rect,img)
    white_mask=wMask(imgCut)
    return float(cv2.countNonZero(white_mask))/((rect[1]-rect[0])*(rect[3]-rect[2]))
wcrop_id=0
def wMask(imgCut):
    global wcrop_id
    white_mask=cv2.bitwise_not(cv2.inRange(imgCut,(WHITE_MASK,0,0),(255,255,255)))
    cv2.imwrite(f"whitemaskwcrop_{wcrop_id}.png",cv2.bitwise_and(imgCut,imgCut,mask=white_mask))
    wcrop_id+=1
    return white_mask
def filterWCrop(rect,img):
    global wcrop_id
    ext_rect=(
        max(0,rect[0]-W_CROP_BORDER),
        min(639,rect[1]+W_CROP_BORDER),
        rect[2],
        rect[3]
    )
    imgCut = img[ext_rect[2]:ext_rect[3],ext_rect[0]:ext_rect[1]]

    return cv2.mean(imgCut,mask=wMask(imgCut))
def camProcess(pipe) -> None:
    global cam_found_modified_sign
    cam = Picamera2()
    mode = cam.sensor_modes[1]
    log.debug(cam.sensor_modes)
    config = cam.create_preview_configuration(sensor={'output_size': mode['size'], 'bit_depth':
    mode['bit_depth']})
    cam.configure(config)

    open(directory / "logs/img.stormslog","w").close()

    cam.start()
    cam.set_controls({
        "AeEnable": False,
        "ExposureTime": 8000,   # microseconds
        "AnalogueGain": 8.0,
        "AwbEnable":False,
        "ColourGains":(2,2)
    })
    # cam.set_controls({
    #     "AeEnable": True,
    #     "AwbEnable": True
    # })
    ptr=0
    while True:
        instr:CamInstruction = pipe.recv()
        if instr.instruction == "close":
            cam.close()
            break
        ptr+=1
        cam.capture_file("logs/imgs/snapshot%s.png"%ptr)
        img = cv2.imread("logs/imgs/snapshot%s.png"%ptr)
        if instr.instruction=="small": #undetected, can only be small or nothing
            obj=instr.object
            rect=encompassObj(obj)
            filtered_ratio_s=wFilter(rect,img)
            # color=camCropAvg(rect,img)
            if (filtered_ratio_s<FILTER_RATIO_SMALL_BORDER or instr.not_modified_sign) and not instr.modified_sign:
                respond(pipe,C_NONE,False,("small not found", f"filter ratio {filtered_ratio_s}"))
                camLog(ptr,rect,filtered_ratio_s)
            else:
                color=filterWCrop(rect,img)
                rmg=color[2]-color[1] #BGR
                respond(pipe,C_GREEN if rmg>RMG_BORDER else C_RED,True,("looking for small only",color,"small found",f"override ? {instr.modified_sign}, filter ratio {filtered_ratio_s}")) #flipped
                camLog(ptr,rect,filtered_ratio_s)
        else: #small big or normal
            if instr.not_modified_sign:
                obj=instr.object
                rect=encompassObj(obj)
                color=filterWCrop(rect,img)
                rmg=color[2]-color[1] #BGR
                respond(pipe,C_RED if rmg>RMG_BORDER else C_GREEN,False,("for sure normal found",rmg,rect,obj))
                camLog(ptr,rect,rmg)
            else: #still looking #SR
                obj_s=dataclasses.replace(instr.object, height=5)
                obj_n=instr.object
                obj_l=dataclasses.replace(instr.object, height=15)
                
                rect_s=encompassObj(obj_s)
                color_s=filterWCrop(rect_s,img)
                rmg_s=color_s[2]-color_s[1]
                c_small=C_RED if rmg_s>RMG_BORDER else C_GREEN
                
                rect_n=encompassObj(obj_n)
                rect_n=(rect_n[0],rect_n[1],rect_n[2],rect_s[2])
                #filtered_ratio=0.6
                filtered_ratio=filterBW(rect_n,img,c_small)
                # color_n=camCropAvg(rect_n,img)
                # rmg_n=color_n[2]-color_n[1]
                if filtered_ratio<FILTER_RATIO_BORDER or instr.modified_sign: #IF NOT CONTINUING COLOR
                    #small found!
                    camLog(ptr,rect_n,filtered_ratio)
                    respond(pipe,3-c_small,True,("small found",rmg_s,filtered_ratio,f"override? {instr.modified_sign}")) #flipped color
                    continue
                #is at least normal size
                rect_l=encompassObj(obj_l)
                rect_l=(rect_l[0],rect_l[1],rect_l[2],rect_n[2])
                # color_l=camCropAvg(rect_l,img)
                # rmg_l=color_l[2]-color_l[1]
                #filtered_ratio=0.6
                filtered_ratio=filterBW(rect_l,img,c_small)
                if filtered_ratio<FILTER_RATIO_BORDER or instr.not_modified_sign: #IF NOT CONTINUING COLOR
                    #normal found
                    camLog(ptr,rect_l,filtered_ratio)
                    respond(pipe,c_small,False,("normal found",rmg_s,filtered_ratio,f"override? {instr.modified_sign}"))
                else:
                    #LARGE found
                    camLog(ptr,rect_l,filtered_ratio)
                    cam_found_modified_sign=True
                    respond(pipe, 3-c_small, True, ("large found",rmg_s,filtered_ratio,f"override? {instr.modified_sign}")) #flipped color

camP = mp.Process(target=camProcess, args=(cam_pipe,))
os.environ["LIBCAMERA_LOG_LEVELS"] = "*:3"
camP.start()
def closeCam():
    main_pipe.send(CamInstruction("close",None,None,None))
    camP.join()
def detectObjectColor(obj:Object, small_only:bool=False, override:bool=None)->int:
    global found_modified_sign, detected_first_sign
    '''Checks the color of the object using the RaspberryPi camera by communicating with the other core
    small_only: true if lidar didnt detect anything, can be small or nothing
    '''
    log.debug("entering detect object color...")
    if obj.empty: return C_RED
    if small_only and found_modified_sign:
        log.warn("illegal state!")
        return C_NONE
    t0=time.time()
    log.debug("detecting object color...")
    instr =CamInstruction("small" if small_only else "normal", obj.toRelAngle(), not_modified_sign=((override is False) or found_modified_sign or not detected_first_sign), modified_sign=(override is True))
    main_pipe.send(instr)
    
    rec=main_pipe.recv()
    log.debug(f"received: {rec}")
    color,found_modified,log_data=rec
    if not found_modified_sign and found_modified:
        log.debug("FOUND MODIFIED SIGN")
        found_modified_sign=True
        beep_twice_parallel()
    detected_first_sign=True
    #log.debug("topleft %s br %s imgtl %s imgbr %s"%(topLeft,botRight,imgTopLeft,imgBotRight))
    log.debug(f"cam process returned color {color} (1:GREEN, 2:RED, 0:NONE) data {log_data} found? {found_modified}")
    log.debug("dtime: %s"%(time.time()-t0))
    return color
from LedAndKey import *
from ESP32_Service import packetCount
from ESP32_Service import *
import LidarService
from LidarService import *
from Buzzer import *
import time
# distSensor=VL53L1X()
# '''Laser distance sensor behind the robot'''

TICKS_PER_CM=40.2
'''Convert internal ticks to CM. (Motor rotation is measured in ticks by the ESP)'''

direction:int=1
'''Stores the detected randomized direction during obstacle challenge. 
1: robot turns right
-1: robot turns left'''


wIntegral=0
'''Wall distance following integral variable'''
wLastError=0
'''Wall distance following last error variable for derivative'''
wkP=1
'''Wall distance following proportional constant'''
wkI=0.1
'''Wall distance following integral constant'''
wkD=0.5
'''Wall distance following derivative constant'''
wallTarget=50
'''Wall distance following target distance in centimeters'''
pilotHeadingTarget:int=0
'''Target robot direction'''
lastHeading=0
'''Last heading direction recorded'''
heading0=0
'''0 heading offset'''

lastTOFDist=0

SGYRO_LIMITED=30
'''Limited sMode gyro steer turning'''
SGYRO_NORMAL=50
'''Normal sMode gyro steer turning'''

PILOT_NONE=0
'''Robot piloting mode, no piloting'''
PILOT_FOLLOW_LEFT=1
'''Robot piloting mode, follow left wall at wallTarget'''
PILOT_FOLLOW_RIGHT=2
'''Robot piloting mode, follow right wall at walltarget'''

pilotMode:int=0
'''Current pilot mode'''

def setPilotMode(pilotModeIn:int, param:int=10000):
    '''Set pilotMode and wallTarget if needed'''
    global pilotMode
    global wallTarget
    pilotMode=pilotModeIn
    if pilotModeIn==PILOT_FOLLOW_LEFT or pilotModeIn==PILOT_FOLLOW_RIGHT: wallTarget=param

def go(headingTarget:int, backwards=False, speed_override:int=None, steerMode:int=SMODE_GYRO):
    '''Starts the robot with given parameters

    speed_override: speed of the robot measured in ticks/second. (0-3000) If None, tempo is used<br>
    headingTarget: Target direction in degrees (-90 - 90)<br>
    pilotMode: If left at default value no piloting, otherwise set given pilotmode (PILOT_FOLLOW_LEFT, PILOT_FOLLOW_RIGHT)<br>
    wallDistance: Only relevant if pilotMode is not PILOT_NONE, sets target wall distance for wall following'''
    global pilotHeadingTarget
    log.debug("go with speed_override: %s headingT: %s "%(speed_override,headingTarget))
    #reset wall following integral variable to ensure no previous buildup is kept
    if speed_override!=None: setTargetSpeed(speed_override)
    else: setTargetSpeed(tempo if not backwards else -tempo)
    pilotHeadingTarget=headingTarget
    setHeadingTarget(headingTarget)
    
    setSteerMode(steerMode)
    if not backwards:
        setVMode(VMODE_FORWARD)
    else:
        setVMode(VMODE_BACKWARD)
    log.debug("go over")

def goUnreg(power:int,headingTarget:int):
    '''Starts the motors without PID speed control, instead using constant power

    power: The constant power (-100 - 100)<br>
    headingTarget: Target direction in degrees (-90 - 90)'''
    global pilotHeadingTarget
    setUnregulatedPower(power)
    pilotHeadingTarget=headingTarget
    setHeadingTarget(headingTarget)
    setSteerMode(SMODE_GYRO)
    setVMode(VMODE_UNREGULATED)



def isInsideRect(botLeft,topRight,point):
    '''Checks whether given point (x,y) is inside rectangle defined by point bottom left (x,y) and top right (x,y)'''
    return point[0]>=botLeft[0] and point[0]<=topRight[0] and point[1]>=botLeft[1] and point[1]<=topRight[1]

WARNING_DZ_TOLERANCE=5
'''Lidar deadzone tolerance, robot won't signal an error message if angle is within tolerance of deadzone'''
def readLidar(degree)->int:
    '''Returns the lidar distance at the given angle from the stored array of angles. Also avoids the lidar deadzone'''
    global lidarDOI
    degree*=-1 #lidar is upside down
    degree+=LIDAR_ANGLE_OFFSET #lidar is not perfectly straight
    degree=(degree+3600)%360
    
    if degree>180:
        degree-=360
    originalDegree=degree
    if degree<LIDAR_DEADZONE_START-WARNING_DZ_TOLERANCE or degree>LIDAR_DEADZONE_END+WARNING_DZ_TOLERANCE:
        log.warning("lidar danger zone! req. degree: %s, heading: %s" % (degree,getHeading()))
    if degree<LIDAR_DEADZONE_START:
        degree=LIDAR_DEADZONE_START
    if degree>LIDAR_DEADZONE_END:
        degree=LIDAR_DEADZONE_END
    distance=DISTANCE_MAP[((int(degree-90)+360*100))%360]
    if degree!=originalDegree:
        
        corrDistance=cos(abs(degree-originalDegree)/180*pi)*distance
        log.debug("dz corrected og degree %s corrected degree %s calc angle %s og dist %s corrDist %s"%(originalDegree, degree, abs(degree-originalDegree), distance, corrDistance))
        distance=corrDistance
    lidarDOI.append(degree)
    return distance

def readAbsLidar(degree)->int:
    '''Returns the lidar distance at the given absolute angle (not relative to the robot)'''
    # log.info("h%s"%getHeading())
    return readLidar((degree-getHeading()))

LUNA_TO_LIDAR=9
def readLuna(no_log=False)->int:
    if not no_log: lidarDOI.append(0)
    return SerialCommunicationService.lunaDist+LUNA_TO_LIDAR
def waitLuna(dist:float, decreasing:bool=True, alarm=True):
    log.debug(f"waitLuna dist: {dist}, decreasing? {decreasing}")
    condition=False
    actual_dist:int
    if ((decreasing and readLuna()<=dist) or (not decreasing) and readLuna()>=dist):
            if alarm:
                beep_parallel()
                log.warning(f"waitLuna already over req. dist! req. dist: {dist}, dist: {readLuna()}")
            else:
                log.info(f"waitLuna already over req. dist! req. dist: {dist}, dist: {readLuna()}")
            return
    while not condition:
        actual_dist=readLuna()
        if decreasing:
            condition=actual_dist<=dist
        else:
            condition=actual_dist>=dist
        sleep(0.005)
    log.debug(f"waitLuna out, target: {dist}, actual: {actual_dist}")

def getAbsX(outer=True)->int:
    '''Returns the robot distance from the left wall'''
    if direction==(1 if outer else -1):
        return readAbsLidar(-90)
    else:
        return 100-readAbsLidar(90)

def getAbsY(back=False)->int:
    '''Returns the robot distance from the back (behind the robot) wall'''
    # return 300-readAbsLidar(0)
    if back: return readLidarBehind()
    else: return 300-readAbsLidar(0)

def findNearestPointAbs(botLeft:tuple,topRight:tuple,back=True,returnRelative:bool=False):
    '''Finds the nearest point inside defined rectangle (bottom left and top right) relative to the bottom left corner of the section'''
    point= findNearestPoint( (botLeft[0]-getAbsX(), botLeft[1]-getAbsY(back)), (topRight[0]-getAbsX(), topRight[1]-getAbsY(back)))
    if point[1]!=-1:
        if returnRelative:
            return point
        else:
            return (point[0]+getAbsX() , point[1]+getAbsY(back))
    else:
        return (-1,-1)
    
def findNearestPoint(botLeft:tuple,topRight:tuple):
    '''Returns the nearest point inside defined rectangle (bottom left and top right) relative to the lidar'''
    global lidarRects
    lidarRects.append((botLeft,topRight))
    topLeftAngular=XyToAngular(botLeft[0],topRight[1])
    botLeftAngular=XyToAngular(botLeft[0],botLeft[1])
    topRightAngular=XyToAngular(topRight[0],topRight[1])
    botRightAngular=XyToAngular(topRight[0],botLeft[1])
    startAngle=min(topLeftAngular[0],botLeftAngular[0])
    endAngle=max(botRightAngular[0],topRightAngular[0])
    nearestPoint=(1000000,10000000)
    for i in range(floor(startAngle),ceil(endAngle)):
        distance=readAbsLidar(i)
        x,y=angularToXy(i,distance)
        if isInsideRect(botLeft,topRight,(x,y)) and y<nearestPoint[1]: nearestPoint=(x,y)
    if nearestPoint[1]==10000000: nearestPoint=(-1,-1)
    return nearestPoint

FNO_TOLERANCE_CM=10 #how far (vertically) two points have to be to be considered different objects

def findNearestObject(botLeft:tuple,topRight:tuple):
    '''Finds the nearest point inside defined rectangle (bottom left and top right) relative to the lidar
    
    Returns: object leftmost point(x,y), rightmost point (x,y), startAngle, endAngle, startDistance, endDistance'''
    global lidarRects
    
    log.debug("fno %s %s"%(botLeft,topRight))
    lidarRects.append((botLeft,topRight))
    topLeftAngular=XyToAngular(botLeft[0],topRight[1])
    botLeftAngular=XyToAngular(botLeft[0],botLeft[1])
    topRightAngular=XyToAngular(topRight[0],topRight[1])
    botRightAngular=XyToAngular(topRight[0],botLeft[1])
    startAngle=min(topLeftAngular[0],botLeftAngular[0],topRightAngular[0],botRightAngular[0])
    endAngle=max(botRightAngular[0],topRightAngular[0],botLeftAngular[0],topLeftAngular[0])
    nearestPoint=(1000000,10000000)
    rightmostPoint=(-1,-1)
    for i in range(floor(startAngle),ceil(endAngle)):
        distance=readAbsLidar(i)
        x,y=angularToXy(i,distance)
        if y<nearestPoint[1]-FNO_TOLERANCE_CM and isInsideRect(botLeft,topRight,(x,y)): 
            nearestPoint=(x,y)
            log.debug(f"found nearest point {nearestPoint}")
    rightmostPoint=(nearestPoint[0]+5,nearestPoint[1])
    if nearestPoint[0]==1000000: nearestPoint=(OBJECT_EMPTY,OBJECT_EMPTY)
    log.debug(f"final nearestpoint: {nearestPoint}")
    return Object(nearestPoint,rightmostPoint,angle=getHeading(), height=10)

def findNearestObjectAbs(botLeft:tuple,topRight:tuple, back:bool=True, outer:bool=True, overrideAbsX=None, overrideAbsY=None):
    '''Finds the nearest object inside defined rectangle (bottom left and top right) relative to the bottom left corner of the section
    '''
    log.debug(f"fnoA: overrideX: {overrideAbsX}, overrideY: {overrideAbsY}")
    absX=getAbsX(outer) if overrideAbsX==None else overrideAbsX
    absY=getAbsY(back) if overrideAbsY==None else overrideAbsY
    log.debug(f"absY {absY}")
    obj= findNearestObject( (botLeft[0]-absX, botLeft[1]-absY), (topRight[0]-absX, topRight[1]-absY))
    obj.relToAbsX=absX
    obj.relToAbsY=absY
    log.debug(f"found abs {obj.toAbsolute().center}")
    
    return obj
# LIDAR_TOF_DIST=21
# '''Distance between ultrasonic sensor and lidar'''
# TOFactive=True
# @func_thread()
# def tofLoop():
#     while True:
#         if TOFactive:
#             updTOF()
#         sleep(0.1)
# # def updTOF():
# #     '''Update stored laser time-of-flight sensor reading'''
# #     global lastTOFDist
# #     # t0=time.time()
# #     dist=distSensor.get_distance()/10+LIDAR_TOF_DIST
# #     if dist<200: lastTOFDist=dist
# #     # log.info('dtime: %s'%(time.time()-t0))

def readLidarBehind()->float:
    '''Returns last stored lidar sensor reading at 180° degrees'''
    global lidarDOI
    mxi=90+LIDAR_ANGLE_OFFSET
    mx=DISTANCE_MAP[mxi]
    if mx<20:
        for i in range(85,96):
            if DISTANCE_MAP[i]>mx:
                mx=DISTANCE_MAP[i]
                mxi=i
    lidarDOI.append(mxi+90)
    return mx

def waitLidarBehind(cm,decreasing=True):
    '''Wait until lidar sensor detects distance smaller (or larger) than cm behind the robot'''
    log.info("waitLB cm %s decreasing? %s 0: %s"%(cm,decreasing,readLidarBehind()))
    condition=True
    sleep(0.1)
    while condition:
        dist=readLidarBehind()
        if decreasing: condition=(cm<dist)
        else: condition=(cm>dist)
        sleep(0.01)
    log.info("waitTof out at %s"%readLidarBehind())

def waitAbsLidar(angle:int, cm:float, precision=None, decreasing=True, alarm=True):
    '''Waits until lidar at given angle measures smaller (or larger, based on *decreasing*) distance'''
    condition=True
    log.debug("waitabslidar angle %s cm %s decreasing %s"%(angle, cm, decreasing))
    sleep(0.1)
    lastDist=readAbsLidar(angle)
    if angle!=0: precision=None
    if ((decreasing and readAbsLidar(angle)<=cm) or (not decreasing) and readAbsLidar(angle)>=cm) and alarm:
        beep_parallel()
        log.warning("waitAbsLidar over req. distance! req. dist.: %s, current dist.: %s looking angle %s" % (cm,readAbsLidar(angle),angle))
        return
    while condition:
        distance=readAbsLidar(angle)
        if decreasing:
            condition=distance>=(cm if precision==None else cm+precision)
        else:
            condition=distance<=(cm if precision==None else cm-precision)
        
        if abs(distance-lastDist)>10:
            beep_parallel()
            log.error("waitAbsLidar jump over 10 cm! before: %s , after %s, looking in %s" % (lastDist, distance,angle))
        lastDist=distance
        sleep(0.01)
    
    if precision!=None:
        log.debug("distance remaining when switching to waitcm: %s"%readAbsLidar(angle))
        waitCM(distance-cm)
    log.debug("waitAbsLidar over, degree: %s, target cm: %s, actual cm: %s"%(angle,cm,readAbsLidar(angle)))
    return lastDist
def waitCM(cm:float):
    waitTick(cm*TICKS_PER_CM)
def waitTick(tick:int):
    if tick==0:
        log.debug("waitTick with 0 out")
        return
    '''Waits until robot has traveled given centimeters.'''
    sleep(0.01)
    p0=getMotorPos()
    c0=packetCount
    t0=time.time()
    t00=time.time()
    log.debug(f"waittick tick {tick}")
    if tick>0:
        while getMotorPos()<=(p0+tick):
            
            sleep(0.01)
    else:
        while getMotorPos()>=(p0+tick): 
            sleep(0.01)
    
    log.debug("waitTick finished, pos: %s count: %s avg count/sec: %s"%(getMotorPos(),packetCount,((packetCount-c0)/(time.time()-t0))))
globalTick0:int
def waitToAbsCM(cm, direction=0):
    '''direction: 1: forward, -1: backward, 0: (default) either'''
    dTick:float=(cm*TICKS_PER_CM)-(getMotorPos()-globalTick0)
    if direction==0:
        waitTick(dTick)
    elif direction==1:
        waitTick(max(dTick,0))
    elif direction==-1:
        waitTick(min(dTick,0))
    else:
        log.warn(f"invalid direction in waitToAbsCM: {direction}")
def setGlobalCM0():
    global globalTick0
    globalTick0=getMotorPos()
def getGlobalTick():
    return getMotorPos()-globalTick0
def getGlobalCM():
    return getGlobalTick()/TICKS_PER_CM
def getHeading():
    '''Returns last heading value'''
    return (getRawHeading()/10)-heading0

def angleDiff(angle1,angle2)->int:
    '''Returns the shortest distance between two angles'''
    diff=((angle1-angle2)+3600)%360
    if diff>180:
        diff=diff-360
    return diff
WAIT_FOR_HEADING_TOLERANCE:int=2
'''The robot will consider itself at the correct angle if actual angle is only off by this much'''
def waitForHeading(target=None, tolerance=None, turnDir=0):
    '''Waits until robot faces pilotHeadingTarget (variable) angle
    tolerance: Customizable tolerance, default is the constant WAIT_FOR_HEADING_TOLERANCE (2)
    direction: 1: robot is turning right, -1: robot is turning left, 0: any direction
    '''
    if target==None: target=pilotHeadingTarget
    if tolerance==None: tolerance=WAIT_FOR_HEADING_TOLERANCE
    log.debug("waiting for heading %s tolerance: %s turnDir: %s"%(pilotHeadingTarget,tolerance,turnDir))
    if turnDir==0:
        while abs(angleDiff(getHeading(),target))>tolerance:
            sleep(0.01)
    else:
        while angleDiff(getHeading(),target)*turnDir*-1>=tolerance:
            # log.debug("ad %s h %s"%(angleDiff(getHeading(),pilotHeadingTarget),getHeading()))
            sleep(0.01)
    log.debug("wait for heading done at %s"%getHeading())

def stop(precharge:bool=True, wait:bool=True):
    '''Stops the robot
    breakForce: If given, default breaking (counter-driving) force is overridden
    wait: Whether the program should wait until the robot has stopped before resuming'''
    global actSpeed
    global targetSpeed
    force=BRAKEFORCE_F if targetSpeed>=0 else BRAKEFORCE_B
    log.debug(f"stop force: {force}, speed: {targetSpeed}")
    if precharge:
        setBrakeForce(BRAKEFORCE_PRECHARGE)
        setVMode(VMODE_BRAKE)
        sleep(0.1)
    setBrakeForce(force)
    if not precharge: setVMode(VMODE_BRAKE)
    
    if wait:
        while getVMode()!=VMODE_STOP: sleep(0.01)
        
        # sleep(0.1)
    actSpeed=0
    targetSpeed=0
    
    log.debug("stop done")


def setHeadingTarget(target:int):
    '''Communicates with the ESP what the target angle is'''
    sendCommand(CMD_SET_TARGET_YAW,int((target+heading0)*10))
targetSpeed:int=0
'''Target speed used for raspberry pi side acceleration and deceleration'''

tempo:int=0
'''Defines the general speed of the robot. Stopping does not set this to 0'''

accelerationForwardAcc=3500 #5000
'''Acceleration constant, in tick/second^2'''
accelerationForwardDecc=3999
accelerationBackwardAcc=4000 #5000
accelerationBackwardDecc=4001
actSpeed:int=0
'''Actual speed in tick/second, used for raspberry pi side acceleration and deceleration'''

def setTargetSpeed(tSpeed:int):
    '''Sets the raspberry pi side target speed'''
    global targetSpeed
    targetSpeed=tSpeed
    # setSpeed(tSpeed)

def setTempo(t:int):
    global tempo
    log.debug(f"setting tempo: {t}")
    tempo=t
    setTargetSpeed(t)
lidarRevT0=time.time()

@func_thread()
def pilotLoop():
    '''Loop responsible for logging information and wall following'''
    global wIntegral
    global wLastError
    global actSpeed
    global lidarRevT0
    t0=time.time()
    while True:
        if time.time()-t0>0.02:
            log.warn("log thread took too long %s"%(time.time()-t0))
        t0=time.time()
        if LidarService.newLidarDataFlag:
            LidarService.newLidarDataFlag=False
            logLidar()
            if time.time()-lidarRevT0>0.3:
                log.error("Lidar took too long! %s"%(time.time()-lidarRevT0))
                beep_twice_parallel()
            lidarRevT0=time.time()
        if len(log.logs)>0:
            log.save_logs_to_file()
            log.save_temp_logs_to_file()
        if not in_initloop:
            displayData(data=readLuna())
        
        # print(getHeading())
        # print("d: "+str(readAbsLidar(getHeading())))
        # updBehindCM()
        if pilotMode==PILOT_NONE:
            pass
        elif pilotMode==PILOT_FOLLOW_LEFT:
            pilotDistFromWall=readAbsLidar(pilotHeadingTarget-90)
            # print(pilotDistFromWall)
            error=(pilotDistFromWall-wallTarget)
            wIntegral+=error
            correction=-1*(error*wkP+wIntegral*wkI+(error-wLastError)*wkD)
            # display_data(error)
            if correction<-45: correction=-45
            if correction>20: correction=20
            # print(correction)
            setHeadingTarget(pilotHeadingTarget+correction)
            # sendCommand(CMD_SET_TARGET_YAW,int((pilotDir-correction+yaw0)*10))
            wLastError=error
        if TM.switches[7]:
            displayString("EXIT")
            log.critical("__EXIT__")
            GPIO.cleanup()
            closeCam()
            os._exit(1)
        sleep(0.01)

lidarLogJSON={"Data":[],"T":-1,"DOI":[],"Rect":[]}
'''Dictionary storing logging data'''
lidarDOI=[]
'''Lidar Degrees Of Interest, degrees that were inspected by readLidar, waitAbsLidar or in any other way'''
lidarRects=[]
'''Rectangles that were checked for the nearest point by findNearestPoint'''
pixyObjects=[]
'''Objects detected by the pixy camera'''

labels = []




def logLidar():
    '''Logging function, logs in a file the lidar distance map, gyro, degrees of interest, checked rectangles, pixy camera objects, camera cutoff lines'''
    global lidarDOI
    global lidarRects
    global pixyObjects
    if pixyObjects==[]: pixyObjects="Null"

    _dist_map=list(DISTANCE_MAP)
    _dist_map[270+LIDAR_ANGLE_OFFSET]=readLuna(no_log=True)
    lidarLogJSON["h0"]=heading0
    lidarLogJSON["heading"]=getHeading()
    lidarLogJSON["Data"]=_dist_map[LIDAR_ANGLE_OFFSET:]+_dist_map[:LIDAR_ANGLE_OFFSET]
    lidarLogJSON["T"]=time.time()
    lidarLogJSON["DOI"]=lidarDOI
    lidarLogJSON["Rect"]=lidarRects
    lidarLogJSON["cutoffLeft"]=0
    lidarLogJSON["cutoffRight"]=0
    lidarLogJSON["cutoffTop"]=0
    lidarLogJSON["cutoffBot"]=0
    lidarLogJSON["pixyObjects"]=pixyObjects
    lidarLogJSON["labels"] = labels
    lidarRects=[]
    lidarDOI=[]
    pixyObjects=[]
    t0=time.time()
    dumped=json.dumps(lidarLogJSON)
    if time.time()-t0>0.1:
        log.error("JSON DUMP over %s"%(time.time()-t0))
    t0=time.time()
    log.lidar(dumped)
    if time.time()-t0>0.1:
        log.error("Dump over, elapsed %s"%(time.time()-t0))
        beep_parallel()

def add_label(var_name: str):
    ...

def checkAngle(angle:int)->bool:
    '''DEPRECATED Old function used to determine wether there is a wall at given angle'''
    dir=1
    if angle>180: dir=-1
    x=readLidar(90*dir)
    # x=readLidar(90)

    l=readLidar(angle)
    alpha=(90-angle*dir+36000)%360
    correctC=x/cos(alpha/180*pi)
    actualC=readLidar(angle)
    # print(actualC)
    # print(correctC)
    return actualC>correctC+10

def checkSide(side)->int:
    '''Old function used to determine wether there is a wall on a side'''
    corrects=0
    dir=copysign(1,side)
    for i in range(0,80):
        if dir==1:
            if checkAngle(i):
                corrects+=1
        else:
            if checkAngle(360-i):
                # print(360-i)
                corrects+=1
            # print("found at "+str(i))
    return corrects
testVar="TEST"



def openChallengeRun():
    '''The open challenge robot run code'''
    global heading0
    global pilotHeadingTarget
    global direction
    global defaultSpeed
    global testVar
    initLoop(open=True)
    middle = True
    t00=time.time()
    setTempo(defaultTurnSpeed)
    if readAbsLidar(90) < 15:
        log.info("wall from right")
        direction = DIRECTION_RIGHT
        middle = False
    elif readAbsLidar(270) < 15:
        log.info("wall from left")
        direction = DIRECTION_LEFT
        middle = False

    if not middle:
        log.info("targeting middle")
        go(-30*direction)
        waitAbsLidar(-90*direction,35)
        arc(0)
        # waitCM(53)
        go(0)
    else:
        go(0)
    if middle:
        waitLuna(120)
        right=readAbsLidar(90)
        front=readAbsLidar(0)
        left=readAbsLidar(-90)
        rightWall=findNearestPoint((right-10,front-50),(right+10,front-20))
        leftWall=findNearestPoint((-left-10,front-40),(-left+10,front-10))
        if leftWall[0]!=-1:
            direction=DIRECTION_RIGHT
        else:
            direction=DIRECTION_LEFT
    log.info("setting dir to %s"%direction)
    for i in range(12):
        setTempo(defaultSpeed)
        if i!=0:
            sleep(0.5)
        waitLuna(130,alarm=False)
        setTempo(defaultTurnSpeed)
        if direction==DIRECTION_RIGHT:
            waitLuna(43)
        else:
            waitLuna(48)
        arc(90*direction)
        heading0+=90*direction
        go(0)
    waitLuna(180)
    t0=time.time()
    stop()
    closeCam()
    log.critical("TIME: %s"%(time.time()-t00))

def openZeroLidar():
    '''NOT TESTED'''
    middle = True
    t00=time.time()
    setTempo(defaultTurnSpeed)
    if readAbsLidar(90) < 15:
        log.info("wall from right")
        direction = DIRECTION_RIGHT
        middle = False
    elif readAbsLidar(270) < 15:
        log.info("wall from left")
        direction = DIRECTION_LEFT
        middle = False

    if not middle:
        log.info("targeting middle")
        go(-25*direction)
        # waitAbsLidar(-90*direction,30)
        waitCM(33)
        go(0)
    else:
        target0=max(0,readAbsLidar(0)-48)
        log.debug(f"taregt0 {target0}")

        setTempo(defaultTurnSpeed)
        go(0)
    setGlobalCM0()
    if middle:
        waitToAbsCM(target0-20)
        right=readAbsLidar(90)
        front=readAbsLidar(0)
        left=readAbsLidar(-90)
        rightWall=findNearestPoint((right-10,front-50),(right+10,front-20))
        leftWall=findNearestPoint((-left-10,front-40),(-left+10,front-10))
        if leftWall[0]!=-1:
            direction=DIRECTION_RIGHT
        else:
            direction=DIRECTION_LEFT
    log.info("setting dir to %s"%direction)
    offset=0
    for i in range(12):
        
        log.debug("i %s"%i)
        if i!=0:
            setGlobalCM0()
            setTempo(defaultSpeed)
            waitToAbsCM(90)
            setTempo(defaultTurnSpeed)
            if direction==DIRECTION_RIGHT:
                # waitAbsLidar(0,48)
                waitToAbsCM(200+offset)
            else:
                # waitAbsLidar(0,54.5)
                waitToAbsCM(197+offset)
        else:
            waitToAbsCM(target0)
        offset=30-readAbsLidar((-90)*direction)
        log.info(f"offset {offset}")
        arc(90*direction)
        heading0+=90*direction
        go(0)
    go(0)
    waitCM(50)
    t0=time.time()
    while(time.time()-t0<2):
        stop() #ABS
        sleep(0.02)
    closeCam()
    log.critical("TIME: %s"%(time.time()-t00))

lane:float=0
'''Current lane variable'''
MIDDLE_LANE=0
'''Middle lane'''
LANE_LEFT=-1
'''Left lane'''
LANE_RIGHT=1
'''Right lane'''
LANE_LEFT_OBS=-0.5
'''Lane of traffic signs (left)'''
LANE_RIGHT_OBS=0.5
'''Lane of traffic signs (right)'''

DETECTION=2
'''Turncorner to detect obstacles'''

OUTER_LANE=-1
'''Variable used to improve code readabilty'''

INNER_LANE=1
'''Variable used to improve code readabilty'''

INNER_OBS_LANE=0.5

OUTER_OBS_LANE=-0.5

DIRECTION_RIGHT=1
'''Right direction, the robot turns right at the corners'''
DIRECTION_LEFT=-1
'''Left direction, the robot turns left at the corners'''

parkSide=-1
PARKSIDE_EARLY=0
'''Parking space is at the start of the section'''
PARKSIDE_LATE=1
'''Parking space is at the end of the section'''

SETLANE_MINIMUM=3
ARC_OFFSET_CM_LONG=1
ARC_OFFSET_CM_SHORT=-3 #during a short arc go this much less
SETLANE_SHORT=10
SETLANE_SHORT_OFFSET=-6
SETLANE_REGULAR=25
SETLANE_REGULAR_OFFSET=-10
SETLANE_SHORTEST_OFFSET=-2
'''How many centimeters the robot gets closer to the wall while turning its steering wheel. Approximation.'''

REAR_AXLE_TO_LIDAR_CM=13.5
REAR_AXLE_CENTER_TURNING_RADIUS=39/2

defaultSpeed=3200
'''The default speed, most functions use this by default'''
defaultTurnSpeed=1500
fastSpeed=2000
trickManouverSpeed=1200
safeSpeed=3000
'''Slower speed'''
slowTurnSpeed=1500
fastTurnSpeed=4000

def setLane(wallDirection, targetDistance, profile:int=1, turnCorrection=0, already_arc=False, slow_down=False, override_dir=None, blind_cm=None, start_slow=False):
    '''Internal function, moves the robot to targetDistance from the wall
    wallDirection: -1/1 Which wall to move relative to (inner or outer)
    targetDistance: How close to the wall the robot should go
    is_small: Which preset to use'''
    log.info(f"setlane walldir {wallDirection}, profile {profile}, turncorr {turnCorrection}, alreadyarc {already_arc}, slow down {slow_down}, override dir {override_dir}, blindcm {blind_cm}")
    d0=readAbsLidar(90*wallDirection)
    log.debug("delta d0 %s"%(abs(targetDistance-d0)))
    '''1: moving towards, -1: moving away'''
    setlane_dir:int=copysign(1,d0-targetDistance)
    if override_dir!=None: setlane_dir=override_dir
    
    corr_dir_right:bool=wallDirection*setlane_dir==-1 #left means arcing left at the end
    if start_slow: setTempo(slowTurnSpeed)
    if profile==1:
        angle=30
        if corr_dir_right:
            log.debug("CDR")
            correctionY=1.4 #positive means more outer, negative means closer to INNER wall
        else: #left
            correctionY=2.1
        percent=75
    elif profile==2:
        angle=50
        if corr_dir_right:
            correctionY=4.5
        else: #left
            correctionY=1.7
        percent=100
    elif profile==3:
        angle=55
        if corr_dir_right:
            correctionY=6
        else: #left
            correctionY=3.3
        percent=100
    else:
        log.critical(f"invalid setlane profile! {profile}")
    
    angle*=wallDirection*setlane_dir
    correctionY*=setlane_dir*-1
    if not already_arc:
        if not override_dir:
            if abs(d0-targetDistance)<SETLANE_MINIMUM:
                go(0)
                return
        arc(angle,blocking=False, percent=percent)
    else:
        setHeadingTarget(angle)
    setGlobalCM0()
    angle_reached:bool=False
    if setlane_dir==1: #moving closer
        while (blind_cm!=None and getGlobalCM()<blind_cm) or readAbsLidar(90*wallDirection)+correctionY>targetDistance: #lazy eval
            #log.debug(f"blindcm: {blind_cm}, globa_cm: {getGlobalCM()}")
            if copysign(getHeading(),angle)>=abs(angle) and not angle_reached:
                angle_reached=True
                setArccancel()
                go(angle)
            sleep(0.01)
    elif setlane_dir==-1: #moving away
        while (blind_cm!=None and getGlobalCM()<blind_cm) or (readAbsLidar(90*wallDirection)+correctionY<targetDistance): #lazy eval
            #log.debug(f"blindcm: {blind_cm}, globa_cm: {getGlobalCM()}")
            if copysign(getHeading(),angle)>=abs(angle) and not angle_reached:
                angle_reached=True
                setArccancel()
                go(angle)
            sleep(0.01)
    if getSMode()==SMODE_ARC:
        setArccancel()
        log.debug("setlane arc not over! arccancel!")
    log.debug(f"setlane over global cm {getGlobalCM()}")
    log.debug("angle %s dist1 %s corr %s"%(angle,readAbsLidar(90*wallDirection)-targetDistance,correctionY))
    # go(defaultSpeed,0)
    if slow_down: setTempo(defaultTurnSpeed)
    arc(0+turnCorrection,percent=percent)
def laneToDistlane(lane:float)->int:
    dLane=lane*2+2
    if dLane>2: dLane-=1
    return dLane
targetLeftWallDist=-1
FORCE_INSIDE_WALL=-1
FORCE_OUTSIDE_WALL=1
'''Current (target) distance of the robot's (LiDAR) distance from the left wall. Set by switchlane'''
def switchLane(newLane:int, forceWallDir:int=None, turnCorrection:int=0, already_arc:bool=False, slow_down_to_turn=False, blind_cm:int=0, start_slow=False):
    '''Switches the lane to the given new lane
    newLane: One of the constants (LANE_LEFT, LANE_RIGHT, LANE_MIDDLE)
    forceWallDir: 1 to force outside wall -1 to force inside wall'''
    global lane,targetLeftWallDist
    #insidewall actually left wall
    log.info("switching lane to %s from %s ,forcewalldir %s parkpos %s"%(newLane,lane,forceWallDir,parkPos))
    if newLane==lane:
        log.info("switchlane to same lane")
        go(0)
        return
    else:
        targetDist=laneWallDists[int(newLane*2+2)]
        targetLeftWallDist=targetDist
        preferred_wall_dir=copysign(1,newLane-lane)

        setlane_wall_dir= preferred_wall_dir if forceWallDir==None else forceWallDir*(-direction)
        is_moving_closer=setlane_wall_dir==preferred_wall_dir
        if setlane_wall_dir!=-1: targetDist=100-targetDist #not left wall
        setLane(setlane_wall_dir,targetDist,abs(laneToDistlane(newLane)-laneToDistlane(lane)), turnCorrection, already_arc, slow_down_to_turn, override_dir=1 if is_moving_closer else -1, blind_cm=blind_cm, start_slow=start_slow)
        lane=newLane
            
        log.info("switchlane done (at: %s from opposite wall)"%(readAbsLidar(0)))
def _get_leftwalldist(dir):
    return (readAbsLidar(-90) if dir==DIRECTION_LEFT else 100-readAbsLidar(90))

def correctWallDist(finish_by=130, slow_down_cm=0, override_dir=None, back:bool=False):
    wallDirection=direction*copysign(1,lane)
    if override_dir is not None:
        wallDirection=override_dir
    
    log.debug(f"corrWallDist walldir: {wallDirection}, finish by: {finish_by}")
    log.debug(f"avaialble dist: {readAbsLidar(0)-finish_by}")
    d0=_get_leftwalldist(wallDirection)
    if abs(d0-targetLeftWallDist)<2.5:
        log.debug(f"Already fine, not correcting {d0} {targetLeftWallDist}")
        go(0)
        return
    else:
        angle=10
    f0=readAbsLidar(0)
    log.debug("d0 %s front: %s"%(d0,f0))
    setSGyroLimits(SGYRO_LIMITED)
    if d0>targetLeftWallDist:
        go(-angle)
        while (_get_leftwalldist(wallDirection)>=targetLeftWallDist) and (((not back) and readAbsLidar(0)>finish_by) or (back and 300-readLidarBehind()>finish_by)): sleep(0.01) 
    else:
        go(angle)
        while (_get_leftwalldist(wallDirection)<=targetLeftWallDist) and (((not back) and readAbsLidar(0)>finish_by) or (back and 300-readLidarBehind()>finish_by)): sleep(0.01)
    go(0)
    waitForHeading()
    setSGyroLimits(SGYRO_NORMAL)
    log.debug("correctWallDist finished, target %s actual %s frontdist %s"%(targetLeftWallDist,_get_leftwalldist(wallDirection),readAbsLidar(0)))
LATENCY_RIGHT=130 #160 at slower speeds (not 4000)
LATENCY_LEFT=135 #160 at slower speeds (not 4000)
def arc(toDegree, backwards=False, speed_override=None, percent=100, degTolerance=10, steep=False, blocking=True):
    '''Turns the steering wheel to a percentage then goes until target degree is reached
    toDegree: Target degree
    speed: Speed of the robot, default is the variable defaultSpeed
    percent: How much should the steering wheel turn in percentage. Default is 100'''
    global pilotHeadingTarget
    turnDir=0
    log.debug("arc toDegree %s w speed %s turning percent %s"%(toDegree,speed_override,percent))
    setSteerMode(SMODE_NONE)
    if toDegree>getHeading():
        if not backwards:
            setGyroLatencyMillis(LATENCY_RIGHT)
        else:
            setGyroLatencyMillis(LATENCY_LEFT)
        steer(percent if not backwards else -percent)
        turnDir=1
    else:

        steer(-percent if not backwards else percent)
        if not backwards:
            setGyroLatencyMillis(LATENCY_LEFT)
        else:
            setGyroLatencyMillis(LATENCY_RIGHT)
        turnDir=-1
    if steep:
        sleep(0.2)
    if speed_override!=None: setTargetSpeed(speed)
    else: setTargetSpeed(tempo if not backwards else -tempo)
    
    pilotHeadingTarget=toDegree
    setHeadingTarget(toDegree)
    setArcDir(turnDir)
    log.debug("s %s"%getSMode())
    setSteerMode(SMODE_ARC)
    log.debug("s %s"%getSMode())
    setVMode(-1 if backwards else 1)
    if blocking:
        while getSMode()!=SMODE_ARC: sleep(0.01)
        log.debug("arc blocking smode arc")
        while getSMode()==SMODE_ARC: sleep(0.01)
        log.debug("arc blocking smode _not_ arc")
    # waitForHeading(tolerance=degTolerance,turnDir=turnDir)
    # setSteerMode(SMODE_GYRO)
    # waitForHeading(tolerance=3,turnDir=turnDir)
    log.info("arc over at %s (blocking? %s)"%(getHeading(),blocking))

def toAbsLane(relLane):
    '''Convert LANE_LEFT, LANE_RIGHT to OUTER_LANE, INNER_LANE'''
    return relLane*direction
TURNCORNER_PROFILE_FAST=0
TURNCORNER_PROFILE_DETECTION=1
TURNCORNER_PROFILE_CAREFUL=2
def turnCorner(target, turnCorrection=0, detection_careful=False, cheat_arc=False, profile=TURNCORNER_PROFILE_DETECTION):
    '''Turns the robot in the corner, to the specified TURNTARGET. \n
    turnCorrection: End angle correction, "how many extra degrees to turn towards the inner wall" \n
    detection_careful: If true performs a classic turn with backing up. With true, target's only values are the two OBS lanes!
    profile: Only effects optimized turns!'''
    global heading0, targetLeftWallDist, lane
    log.info(f"turncorner target {target}, turnCorrection: {turnCorrection}, back_up?: {detection_careful}")
    if detection_careful:
        absLane=toAbsLane(lane)
        if absLane==OUTER_LANE or absLane==OUTER_OBS_LANE:
            turn_radius=DETECTION_TURN_RADIUS_LEFT if direction==DIRECTION_LEFT else DETECTION_TURN_RADIUS_RIGHT
            target_turn_dist=(40+turn_radius) if target==TURNTARGET_OUTER_OBS else (60+turn_radius)
            waitLuna(target_turn_dist+BRAKE_DIST_CORNER, alarm=False)
            setTempo(defaultTurnSpeed)
            waitLuna(target_turn_dist)
            arc(80*direction)
            stop()
            arc(90*direction,backwards=True)
        else: #inner, inner_obs
            if absLane==INNER_LANE:
                waitLuna(95,alarm=False)
                setTempo(defaultTurnSpeed)
                waitAbsLidar(0,90,alarm=False)
                go(-20*direction)
                waitAbsLidar(0,70,alarm=False)
                go(0)
            turn_radius=DETECTION_BACKWARDS_TURN_RADIUS_LEFT if direction==DIRECTION_LEFT else DETECTION_BACKWARDS_TURN_RADIUS_RIGHT
            target_turn_dist=(40-turn_radius) if target==TURNTARGET_OUTER_OBS else (60-turn_radius)
            target_turn_dist=max(target_turn_dist,25)
            waitLuna(target_turn_dist)
            stop()
            arc(90*direction, backwards=True,steep=True)
        waitLidarBehind(42)
        stop()
        sleep(0.1)
    else:
        if profile==TURNCORNER_PROFILE_FAST:
            turn_targetspeed=fastTurnSpeed
            if direction==DIRECTION_RIGHT: turn_arcdist=OneArcDists.FAST_RIGHT
            else: turn_arcdist=OneArcDists.FAST_LEFT
        elif profile==TURNCORNER_PROFILE_DETECTION:
            turn_targetspeed=defaultTurnSpeed
            if direction==DIRECTION_RIGHT: turn_arcdist=OneArcDists.DEFAULT_RIGHT
            else: turn_arcdist=OneArcDists.DEFAULT_LEFT
        else: #TURNCORNER_PROFILE_CAREFUL
            turn_targetspeed=slowTurnSpeed
            if direction==DIRECTION_RIGHT: turn_arcdist=OneArcDists.SLOW_RIGHT
            else: turn_arcdist=OneArcDists.SLOW_LEFT
        target_turn_dist=laneWallDists[4-int(target)]+turn_arcdist
        waitLuna(target_turn_dist+BRAKE_DIST_CORNER,alarm=False)
        setTempo(turn_targetspeed)
        waitEnsureDist(target_turn_dist, 4)
        traffipax()

        if not cheat_arc:
            arc((90+turnCorrection)*direction)
        else:

            arc((90+turnCorrection)*direction, blocking=False)
            waitForHeading(90*direction)
    lane=turnTargetToLane(target)
    targetLeftWallDist=laneWallDists[int(lane*2 + 2)]
    log.debug(f"set leftwalldist {targetLeftWallDist}")
    heading0+=90*direction
    log.info("Turncorner over")

def calcLaneFromObs(signColumn, signColor, wide_avoid=False):
    log.debug(f"calcLaneFromObs signColumn {signColumn}, signColor {signColor}")
    if wide_avoid: return LANE_LEFT if signColor==C_GREEN else LANE_RIGHT
    if signColor==C_GREEN:
        return LANE_LEFT if signColumn==-1 else LANE_LEFT_OBS
    elif signColor==C_RED:
        return LANE_RIGHT if signColumn==1 else LANE_RIGHT_OBS
    else:
        log.warn(f"Illegal obs code: column: {signColumn}, color: {signColor}")
def calcLaneFromStoredObs(sign): return calcLaneFromObs(copysign(1,sign), abs(sign))
def laneToTurnTarget(lane):
    return lane*(-direction)*2 + 2
def turnTargetToLane(turnTarget):
    return (turnTarget-2)/2*(-direction)
lastHeadingLock=threading.Lock()

#This function gets called 100 times a second
def accelerate():
    '''Pi side acceleration'''
    global actSpeed
    # # updHeading()
    
    if actSpeed!=targetSpeed:
        if targetSpeed>0: acc=accelerationForwardAcc if actSpeed<targetSpeed else accelerationForwardDecc
        else: acc=accelerationBackwardAcc if actSpeed<targetSpeed else accelerationBackwardDecc
        if actSpeed>targetSpeed: actSpeed=(max(actSpeed-acc/100,targetSpeed))
        elif actSpeed<targetSpeed: actSpeed=(min(actSpeed+acc/100,targetSpeed))
        log.info(f"setting speed {actSpeed} actual: {getSpeed()} with acc: {acc}")
        setSpeed(actSpeed)
    # pass
SerialCommunicationService.accelFunc=accelerate
LidarService.getMotorPosLidar=getMotorPos
RUN: bool = False
'''Used for starting the robot run'''

@func_thread()
def checkForInputLoop():
    '''Function to detect input and act accordingly'''
    global RUN
    global outLoop
    while True:
        inputted = input()
        match inputted:
            case "run":
                RUN = True
            case "exit":
                displayString("EXIT")
                GPIO.cleanup()
                log.critical("__EXIT__")
                os._exit(1)
            case "test":
                if not outLoop:
                    outLoop = True
                else:
                    outLoop = False
                
            case text if text.startswith("exec "):
                try:
                    exec(text[5:])
                except Exception as e: log.error(e)

def checkAngleFromWall()->int:
    '''Calculates the robots angle relative to the wall'''
    a=readLidar(90)
    c=readLidar(60)
    beta=30/180*pi
    #cosine theorem: a^2=b^2+c^2-2*b*c*cos(alpha)
    b=sqrt(a**2+c**2-2*a*c*cos(beta))
    #law of sines: a/sin(alpha)=b/sin(beta)
    alpha=asin(sin(beta)*a/b)
    gamma=pi-alpha-beta
    return gamma*180/pi

def checkLidarDeadzone()->tuple[int,int]:
    '''Checks the lidar deadzone's limits'''
    leftLimit=0
    rightLimit=0
    for i in range(180):
        # log.info("%s %s %s"%(i,DISTANCE_MAP[(i-90+3600)%360],DISTANCE_MAP[(-i-90+3600)%360]))
        if DISTANCE_MAP[(i-90+3600)%360]<7 and rightLimit==0:
            rightLimit=-i
        if DISTANCE_MAP[(-i-90+3600)%360]<7 and leftLimit==0:
            leftLimit=i
    return (leftLimit,rightLimit)



#Startup display mode constants
DISPLAY_LIDAR=0
DISPLAY_LK=1
DISPLAY_ENC0=2
DISPLAY_ENC1=3
DISPLAY_IMU=4
DISPLAY_BH=5
DISPLAY_LIDAR_DZ=6
DISPLAY_ANGLE_FROM_WALL=7
DISPLAY_LUNA=8


SERVO_MAX=10150 #right 9750
SERVO_MIN=4450 #left 229 4250
SERVO_CENT=6500 #6600
SERVO_CORRECTED_MAX=SERVO_MAX-(50) #right
SERVO_CORRECTED_MIN=SERVO_MIN+(50) #left

#ARC RIGHT and ARC LEFT diameter (rear axle center-rear axle center)=36 cm

EMERGENCY_START_PIN=4

def correctHeading(side):

    angle1=30*side
    angle2=120*side
    l1=readLidar(angle1)
    l2=readLidar(angle2)
    alpha=atan(l1/l2)/pi*180

    # alpha=atan((l1-l2*cos(abs(angle2-angle1)/180*pi))/l2*sin(abs(angle2-angle1)/180*pi))/pi*180

    corr=90*side-(angle1-alpha)
    log.debug("corr: %s alpha %s"%(corr,alpha))
    return corr
cam:Picamera2
in_initloop:bool=False
BRAKEFORCE_PRECHARGE:int=30
BRAKEFORCE_F:int=45
BRAKEFORCE_B:int=65
def initLoop(open=False):
    '''Displays debug information and waits until a button is pressed
    open: Set to true to display open challenge relevant information'''
    global heading0
    global direction
    global outLoop
    global parkPos
    global parkSide
    global cam, defaultSpeed, slowSpeed, superSlowSpeed, defaultTurnSpeed, camP, in_initloop, fastSpeed, trickManouverSpeed, slowerSpeed, safeSpeed, slowTurnSpeed, fastTurnSpeed
    in_initloop=True
    if open:
        defaultSpeed=6000
        defaultTurnSpeed=4000
    else: #obstacle
        OneArcDists #reference, set one arc dists here
        slowTurnSpeed=1500 #careful
        defaultTurnSpeed=2500 #detection
        fastTurnSpeed=4000 #optimized
        fastSpeed=4000
        defaultSpeed=3000 #switch speed
        safeSpeed=3000
        slowSpeed=1500
        superSlowSpeed=600
        trickManouverSpeed=1200
    beep()
    dispMode=DISPLAY_LIDAR
    displayData(10101010)
    log.info("10101010")
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(EMERGENCY_START_PIN,GPIO.IN,pull_up_down=GPIO.PUD_DOWN)
    checkForInputLoop()
    outLoop = False
    
    
    SerialCommunicationService.startReading()
    setGyroError(-2) #-14 or -4
    setGyroLatencyMillis(240) #always overwritten!
    getRawHeading()
    setServoMin(SERVO_CORRECTED_MIN) #SERVO SAFE LIMIT
    setServoMax(SERVO_CORRECTED_MAX) #SERVO SAFE LIMIT
    setServoCent(SERVO_CENT)

    setForwardPWMLimit(4095)
    setBackwardPWMLimit(4095)

    setHandbrakeP(00) #200

    if open:
        setGyroPID(2,0.02,10)
    else:
        setGyroPID(2,0.02,10)
    setSpeedcontrolPID(4,0.05,4)
    setSGyroLimits(SGYRO_NORMAL)
    log.info("SET")
    sleep(0.2)
    rh=getRawHeading()
    log.info("rawheading %s"%rh)
    heading0=rh/10
    
    pilotLoop()

    s,e=checkLidarDeadzone()
    log.debug(f"checklidardeadzone s (left): {s} e (right): {e}")
    if s<LIDAR_DEADZONE_END or e>LIDAR_DEADZONE_START:
        beep_long_parallel()
        log.error(f"DEADZONE WRONG, reported: s {s} e {e}, required: s {LIDAR_DEADZONE_END}, e {LIDAR_DEADZONE_START}")
    
    last_qyro = getHeading()
    pressed:bool=False
    while not pressed:
        sleep(0.5)
        parkPos=-1
        heading0=getRawHeading()/10
        if TM.switches[0] or RUN or (GPIO.input(EMERGENCY_START_PIN)==GPIO.LOW):
            setLeds("11111111")
            sleep(1)
            pressed=True
        setLed(0, last_qyro != heading0)
        last_qyro = heading0
        objPos:tuple=(-2,-2)
        color:int=None
        if dispMode==DISPLAY_LIDAR: #display lidar distance at angle 0
            displayData("L.",(readLidar(0)+readLidarBehind()+2.5))
        elif dispMode==DISPLAY_ENC0: #display left motor encoder
            displayData("E0.",getLPos())
        elif dispMode==DISPLAY_ENC1: #display right motor encoder
            displayData("E1.",getRPos())
        elif dispMode==DISPLAY_IMU: #display gyroscope
            displayData("I.",getRawHeading())
        elif dispMode==DISPLAY_LK: #turns on every led to check led&key
            displayString("88888888")
            setLeds("11111111")
        elif dispMode==DISPLAY_BH: #displays laser distance sensor
            displayData("B.",readLidarBehind())
            # displayData("B.",-1)
        elif dispMode==DISPLAY_LIDAR_DZ: #displays lidar deadzone limits
            limits=checkLidarDeadzone()
            displayString("D.%s  %s"%(limits[0],limits[1]))
        elif dispMode==DISPLAY_ANGLE_FROM_WALL:
            displayData("A.",checkAngleFromWall())
        elif dispMode==DISPLAY_LUNA:
            displayData("L.",readLuna())
        if TM.switches[1]: #switch display mode
            displayString("--------")
            sleep(0.2)
            dispMode=(dispMode+1)%9
        if TM.switches[7]:
            displayString("EXIT")
            log.critical("__EXIT__")
            GPIO.cleanup()
            closeCam()
            os._exit(1)
        left=readAbsLidar(-90)
        right=readAbsLidar(90)
        if right<20 and left>20:
            direction=DIRECTION_LEFT
            setLed(6,True)
            setLed(7,False)
        else:
            direction=DIRECTION_RIGHT
            setLed(7,True)
            setLed(6,False)
    log.info("Initloop over")
    in_initloop=False
    return color, objPos

trafficSignMatrix = [
    [0,0,0],
    [0,0,0],
    [0,0,0],
    [0,0,0]
]
'''For storing the detected traffic signs'''

section = 0
'''Current section'''
class Gears():
    SLOW=0
    FAST=1

def findFirst(section):
    '''Returns the color (and column, signed) of the first traffic sign in the section'''
    colorPos=0
    log.info("ff section: %s"%trafficSignMatrix[section%4])
    for i in range(3):
        if trafficSignMatrix[section%4][i]!=0:
            log.info("findfirst %s i %s"%(trafficSignMatrix[section%4][i] ,i))
            return trafficSignMatrix[section%4][i],i

def findLast(section):
    '''Returns the color and position (from last) of the last traffic sign in the section'''
    colorPos=0
    for i in range(3):
        if trafficSignMatrix[section%4][2-i]!=0: return trafficSignMatrix[section%4][2-i],i

def findLastInLap():
    log.info("find last in lap, matrix: %s"%trafficSignMatrix)
    if trafficSignMatrix[0][0]!=0 or trafficSignMatrix[0][1]!=0:
        return findFirst(0)
    else:
        return findLast(3)
dontReverse = False
'''Used for optimization'''
def turnAround():
    '''180° turn around a red traffic sign'''
    # global dontReverse

    global heading0
    global doDetection
    global lane
    doDetection=False
    if lane==LANE_RIGHT: #always the case
        arc(-90,speed=safeSpeed)
        idealDistance=40+leftLaneOffset
        if readAbsLidar(-90)>idealDistance:
            waitAbsLidar(-90,idealDistance)
        else:
            stop()
            go(-90, backwards=True)
            waitAbsLidar(-90,idealDistance+5,decreasing=False)
            stop()
            go(-90)
            waitAbsLidar(-90,idealDistance)
        arc(-180,speed=safeSpeed)
        heading0-=180

parkPos=0
'''The position of the parking space (always 0, meaning the starting section)'''
doDetection=True
'''Set to false if all traffic signs are detected'''

BRAKE_DIST_CORNER=70
'''How many cm we need to slow down to turning speed'''

def reverseMatrix():
    '''Reverses the trafficSignMatrix when turning around. Also sets the parking space position accordingly'''
    global trafficSignMatrix
    global parkPos, parkSide
    parkPos=(4-parkPos)%4
    parkSide=1-parkSide
    trafficSignMatrix[1],trafficSignMatrix[3]=trafficSignMatrix[3],trafficSignMatrix[1]
    for i in range(len(trafficSignMatrix)):
        trafficSignMatrix[i].reverse()
        for j in range(len(trafficSignMatrix[i])):
            trafficSignMatrix[i][j]*=-1
rightLaneOffset, leftLaneOffset=0,0
'''Lane offsets for when there is a parking space next to the robot'''
startTime=-1
'''T0, when the robot starts'''
finalSection=12
'''Final section variable, if the robot turns around is decreased by 1'''

def investigateObjectColor(ObjPos:Object,back=True,useLED=True, goBack=50)->int:
    global lane
    # signColor=GREEN
    signColor=detectObjectColor(ObjPos)
    log.debug("COC signcolor=%s"%signColor)
    log.debug("signObj %s %s"%(ObjPos.center[0],ObjPos.center[1]))
    # ox,oy=ObjPos.center
    # log.debug("COC ox,oy=%s %s"%(ox,oy))
    # # ox-=getAbsX()
    # # oy-=getAbsY(back=back)
    # oy+=6
    # distance=sqrt(ox**2+oy**2)
    # angle=atan(ox/oy)*180/pi
    # log.info("obj found %s dist %s angle %s rel x %s y %s"%(ObjPos,distance,angle,ox,oy))
    # go(defaultSpeed,angle)
    # # pixy.set_lamp(1,1)
    # waitCM(distance-30)
    # stop()
    # lane=0
    # # signColor = checkColor()
    
    # # pixy.set_lamp(0,0)
    # go(-defaultSpeed,0)

    # waitCM(-goBack)
    # stop()
    return signColor
def isInParkingSection()->bool:
    return section%4==parkPos%4 and parkPos!=-1
slowSpeed=500
superSlowSpeed=350

def setOffsets():
    global rightLaneOffset, leftLaneOffset
    if isInParkingSection():
        if direction==DIRECTION_LEFT:
            rightLaneOffset=20
            leftLaneOffset=0
        elif direction==DIRECTION_RIGHT:
            rightLaneOffset=0
            leftLaneOffset=20
    else:
        rightLaneOffset=0
        leftLaneOffset=0
    log.debug("setoffsets section %s l %s r %s"%(section, leftLaneOffset, rightLaneOffset))
def getFirstTurnTarget(actSection):
    actSection%=4
    f_obs, i=findFirst(actSection)
    f_lane=calcLaneFromStoredObs(f_obs)
    l_obs=trafficSignMatrix[actSection%4][2]
    if i==0 and (abs(l_obs)==abs(f_obs)): #two obstacles of same color
        log.debug(f"f_obs: {f_obs} l_obs: {l_obs}")
        if abs(calcLaneFromStoredObs(l_obs))>abs(f_lane): #last obs is "more outer" from middle_lane
            f_lane=calcLaneFromStoredObs(l_obs)
    return laneToTurnTarget(f_lane)
def getLastObjLane(actSection):
    '''Returns the last (and possibly only) lane we need to switch to in actSection'''
    return calcLaneFromStoredObs(findLast(actSection)[0])
def isChangelane(actSection):
    '''Returns true if the robot needs to change lanes in the middle of actSection'''
    return abs(findFirst(actSection%4)[0])!=abs(findLast(actSection%4)[0])

def waitEnsureDist(target_dist, allowed_deviation=0, backup_cm=None):
    '''Ensures robot is target_dist cm away from front wall. Only straight and forward\nallowed_deviation: How many cm to allow (without backing up)'''
    if abs(getHeading())>10:
        log.error("waitEnsureDist called when not looking forward!")
        beep_parallel()
    actual_dist=readLuna()
    log.info(f"EnsureDist: target: {target_dist}, allowed deviation: {allowed_deviation}, actual dist: {actual_dist}")
    if actual_dist<target_dist-allowed_deviation: #need to backup
        log.warn(f"EnsureDist: too close to wall! target: {target_dist}, actual: {actual_dist}")
        stop()
        go(0, backwards=True)
        if backup_cm!=None: target_dist=readLuna()+backup_cm
        waitLuna(target_dist,decreasing=False)
        stop()
        go(0)
    waitLuna(target_dist)
    log.info("EnsureDist over")

def waitEnsureDistBehind(target_dist, allowed_deviation=0, backup_cm=None):
    '''Ensures robot is target_dist cm away from front wall. Only straight and forward\nallowed_deviation: How many cm to allow (without backing up)'''
    actual_dist=readLidarBehind()
    log.info(f"EnsureDist: target: {target_dist}, allowed deviation: {allowed_deviation}, actual dist: {actual_dist}")
    if actual_dist>target_dist+allowed_deviation: #need to backup
        log.warn(f"EnsureDist: too close to wall! target: {target_dist}, actual: {actual_dist}")
        stop()
        go(0, backwards=True)
        if backup_cm!=None: target_dist=readLidarBehind()-backup_cm
        waitLidarBehind(target_dist,decreasing=True)
        stop()
        go(0)
    waitLidarBehind(target_dist,decreasing=False)
    log.info("EnsureDist over")

REAR_LEFT_X=15
REAR_LEFT_Y=8
def parkingManouver(firstSignColor):
    global direction, heading0
    if firstSignColor==(C_GREEN if direction==DIRECTION_LEFT else C_RED): #has to avoid first one
        turnCorner(target= TURNTARGET_INNER) #avoid first one, to inner lane
        waitLidarBehind(105,decreasing=False)
        switchLane(LANE_RIGHT_OBS if direction==DIRECTION_LEFT else LANE_LEFT_OBS, forceWallDir=FORCE_INSIDE_WALL, blind_cm=15) #outer obs
        stop()
        go(0, backwards=True)
        if direction==DIRECTION_RIGHT: waitLuna(195,decreasing=False)
        else: waitLuna(135,decreasing=False)
        stop()
    else: #does not have to avoid or there isnt one
        prof=TURNCORNER_PROFILE_FAST if direction==DIRECTION_LEFT else TURNCORNER_PROFILE_DETECTION
        turnCorner(target=TURNTARGET_OUTER_OBS, profile=prof) #outer obs
        if direction==DIRECTION_RIGHT: 
            if readLidarBehind()>90:
                setTempo(defaultSpeed)
                stop()
                go(0, backwards=True)
                waitLidarBehind(90,decreasing=True)
                stop()
                go(0)
            waitLidarBehind(90,decreasing=False)
        else:
            waitLuna(165)
    setTempo(slowSpeed)
    go(0)

    if direction==DIRECTION_RIGHT:
        waitLuna(184) #BAD
    else: waitLuna(134)
    
    arc(90*direction)
    if direction==DIRECTION_LEFT: heading0-=180 #the robot parkink is 0°

    #UNIFIED PARKING
    direction=DIRECTION_RIGHT
    waitLuna(50) #forward
    stop()

    go(90, backwards=True)
    waitLuna(53,decreasing=False) #backing up
    setTempo(superSlowSpeed)
    arc(0, backwards=True, blocking=False)
    tooClose=False
    while(getSMode()!=SMODE_ARC): sleep(0.01)
    while (getSMode()==SMODE_ARC and not tooClose):
        if getHeading()<20:
            alpha=getHeading()
            l=readLidarBehind() 
            wallDist=cos(alpha/(360)*2*pi)*l #straight distance from the wall
            beta=atan(REAR_LEFT_Y/REAR_LEFT_X)
            l2=wallDist/cos((alpha+beta)/360*(2*pi))
            c=sqrt(REAR_LEFT_X**2+REAR_LEFT_Y**2)
            dist=l2-c
            if dist<2:
                tooClose=True
                log.warn("Emergency stopping park arc! dist %s l %s wallDist %s beta %s l2 %s c %s"%(dist,l,wallDist,beta,l2,c))
        sleep(0.01)
    if tooClose: #emergency stopped
        setArccancel()
        beep_twice_parallel()
        log.warn("Emergency stopped park arc!")
    log.debug("park arc done")
    stop()
    go(0)
    log.debug("parking go")
    waitAbsLidar(0, 13) #may not be straight so must use lidar
    stop()
    if abs(getHeading())>3:
        log.warn("Not straight! correcting")
        setGyroPID(5,0.02,10)
        go(0,backwards=True)
        waitLuna(18,decreasing=False)
        stop()
    log.debug("park done")

def findFirstObsInNextSection(has_parking=False, scan_last_row=True):
    waitLuna(125,alarm=False)
    setTempo(defaultTurnSpeed)
    waitAbsLidar(0,100)
    sleep(0.03) #wait so lidar has fresh data for every angle
    signColumn=0
    signRow=-1
    top_right_y=265 if has_parking else 280
    if direction==DIRECTION_RIGHT:
        signObj=findNearestObjectAbs((80, 225), (175, top_right_y), back=False, overrideAbsX=targetLeftWallDist)
        if signObj.empty and scan_last_row: signObj=findNearestObjectAbs((175, 225), (220, top_right_y), back=False, overrideAbsX=targetLeftWallDist)
        if signObj.empty: return 0,-1#SR?
        sx, sy=signObj.toAbsolute().center
        log.debug(f"first obstacle sx: {sx} sy: {sy}")
        signColumn=-1 if sy>253 else 1
        signRow=0 if sx<125 else (1 if sx<175 else 2)
    else: #left
        signObj=findNearestObjectAbs((-75, 225), (20, top_right_y), back=False, overrideAbsX=targetLeftWallDist)
        if signObj.empty and scan_last_row: signObj=findNearestObjectAbs((-120, 225), (-75, top_right_y), back=False, overrideAbsX=targetLeftWallDist)
        if signObj.empty: return 0,-1#SR?
        sx, sy=signObj.toAbsolute().center
        signColumn=-1 if sy<247 else 1
        signRow=0 if sx>-25 else (1 if sx>-75 else 2)
    log.debug(f"findFirstObsInNextSection: col: {signColumn} row: {signRow}")
    return signColumn,signRow

found_modified_sign=False
detected_first_sign=False
def mockObjectAt(col,row,height=10):
    return mockObject((50+col*10,100+row*50),height)
def detectMockSigns(row:int, override:bool=False, outer=True)->tuple[int,int,Object]:
    right_c=C_NONE
    left_c=C_NONE
    leftObj=mockObjectAt(-1,row,5)
    rightObj=mockObjectAt(1,row,5)
    left_c=detectObjectColor(leftObj,small_only=True)
    signColor=C_NONE
    signColumn=0
    signObj=None
    if left_c!=C_NONE:
        signObj=leftObj
        signColor=left_c
        signColumn=-1
    else:
        right_c=detectObjectColor(rightObj,small_only=True)
    if right_c!=C_NONE:
        signObj=rightObj
        signColor=right_c
        signColumn=1

    return signColor,signColumn
def obstacleChallengeRun(skip_initloop=False):
    global direction, startTime, parkPos, parkSide, rightLaneOffset, leftLaneOffset, lane, trafficSignMatrix, section, defaultSpeed, defaultTurnSpeed, targetLeftWallDist, in_initloop,detected_first_sign,found_modified_sign
    log.info("Obstacle challenge run started")
    if not skip_initloop: initLoop(open=False)


    # #TEMPORARY TEST
    # lane=LANE_RIGHT
    # direction=DIRECTION_RIGHT
    # setTempo(slowSpeed)
    # defaultSpeed=defaultSpeed
    # defaultTurnSpeed=slowSpeed
    # targetLeftWallDist=80
    # trafficSignMatrix= [
    #     [0,0,RED],
    #     [-GREEN,0,RED],
    #     [RED, 0, -GREEN],
    #     [-RED, 0, -GREEN]
    # ]
    # #TEMPORARY TEST

    log.info("Obs initloop over")
    parkPos=0 #Always in starting section
    parkSide=PARKSIDE_EARLY if direction==DIRECTION_RIGHT else PARKSIDE_LATE
    startTime=time.time()
    log.info("Initloop over, direction %s"%direction)
    section=0
    log.section=section
    optimizedFrom=5
    ##PARK OUT
    setTempo(superSlowSpeed)
    if direction==DIRECTION_LEFT:
        arc(-55,steep=True)
        signObject=findNearestObject((-45,5),(-5,30))
        if not signObject.empty:
            stop()
            signObject=findNearestObject((-45,5),(-5,30))
            signColor=detectObjectColor(signObject)
            trafficSignMatrix[0][2]=-signColor #always on the left
        if signObject.empty or signColor==C_RED:
            setTempo(slowSpeed)
            arc(0,steep=True, percent=60)
            setTempo(defaultSpeed)
            lane=LANE_RIGHT_OBS
            targetLeftWallDist=60
            go(0)
        else:
            setTempo(slowSpeed)
            arc(-90,steep=True)
            waitLuna(29.5)
            arc(0,steep=True)
            setTempo(defaultSpeed)
            lane=LANE_LEFT
            targetLeftWallDist=20

    elif direction==DIRECTION_RIGHT:
        arc(35,steep=True)
        stop(precharge=False)
        signObj:Object=findNearestObject((10,5),(40,80))
        if not signObj.empty:
            signColor=detectObjectColor(signObj)
            row=2 if signObj.center[1]>50 else 1
            trafficSignMatrix[0][row]=signColor #always on the right
        else:
            signColor=0
        if signColor==C_GREEN or signObj.empty:
            setTempo(defaultSpeed)
            go(42)
            waitCM(25)
            arc(0)
            lane=LANE_LEFT_OBS
            targetLeftWallDist=40
            go(defaultSpeed,0)
        elif signColor==C_RED:
            setTempo(defaultSpeed)
            arc(90,steep=True)
            go(90)
            waitLuna(40)
            arc(0)
            lane=LANE_RIGHT
            targetLeftWallDist=80
            go(0)
    ##DETECTION
    for i in range(1,4): #repeat, changed 4->12
        if tempo<=defaultSpeed: setTempo(defaultSpeed)
        go(0)
        section=i
        log.section = section
        
        signColumn, signRow=findFirstObsInNextSection()
        if signRow==0:
            turn_target=TURNTARGET_INNER_OBS if (signColumn*direction==1) else TURNTARGET_OUTER_OBS
            if(not found_modified_sign): turn_target=4-turn_target #flip it
            turnCorner(target=turn_target, detection_careful=True)
            signColor,signColumn,signRow=findNearestOrMock((20,80),(80,120),signColumn,signRow)
            trafficSignMatrix[section%4][signRow]=signColumn*signColor #store
            # setTempo(defaultSpeed)
            if lane==calcLaneFromObs(signColumn,signColor):
                correctWallDist(200,override_dir=-direction,back=True) #always outer, correct because detection turncorner is not precise
            else:
                switchLane(calcLaneFromObs(signColumn, signColor), forceWallDir=FORCE_OUTSIDE_WALL)
            
            waitLidarBehind(100,decreasing=False)
            mock_detected=False
            if not found_modified_sign:
                stop()
            else:
                waitLidarBehind(110,decreasing=False)
            # signColor,signColumn,signRow=findNearestOrMock((20,180),(80,220),signColumn,signRow)
            signObj = findNearestObjectAbs((20,180),(80,220),back=True, overrideAbsX=targetLeftWallDist) #first check detection
            sx, sy = signObj.toAbsolute().center
            signColumn = -1 if sx < 50 else 1
            signRow = 2
            if signObj.empty and not found_modified_sign:
                color,column=detectMockSigns(2)
                if color!=C_NONE:
                    signColor=color
                    signColumn=column
                    mock_detected=True
            if not signObj.empty or mock_detected: #there is an obstacle in row 3 (or detected a small one)
                if not mock_detected:
                    signObj=mockObjectAt(signColumn,signRow)
                    signColor=detectObjectColor(signObj)

                log.debug(f"found obstacle: row {signRow}, column {signColumn} mocked? {mock_detected}")
                trafficSignMatrix[section%4][signRow] = signColor * signColumn
                targetLane=calcLaneFromObs(signColumn, signColor)
                if copysign(1,lane)==copysign(1,targetLane) and abs(lane)>=abs(targetLane): #if already in correct lane dont move closer to the middle
                    setTempo(defaultSpeed)
                    go(0)
                    waitLidarBehind(130)
                    correctWallDist()
                else:
                    switchLane(targetLane, blind_cm=15)
                #DONE with second switchlane or correctWallDist
            else:
                setTempo(defaultSpeed)
                waitLidarBehind(130)
                correctWallDist()
        elif signRow==1 or (signRow==2 and (found_modified_sign or not detected_first_sign)): #SURP , but no changes
            turn_careful= lane==LANE_RIGHT*direction and signRow==1
            turnCorner(target=TURNTARGET_INNER_OBS if (signColumn*direction==1) else TURNTARGET_OUTER_OBS, detection_careful=False, profile=TURNCORNER_PROFILE_CAREFUL if turn_careful else TURNCORNER_PROFILE_DETECTION) #optimized turncorner
            #take picture from here
            # if signRow==1: waitLidarBehind(105,decreasing=False) #TODO fine-tune
            if signRow==1: waitEnsureDistBehind(100,15,10)
            else: waitLidarBehind(125,decreasing=False)
            signColor,signColumn,signRow=findNearestOrMock((20,130), (80, 225),signColumn,signRow)
            trafficSignMatrix[section%4][signRow]=signColumn*signColor #store
            newLane=calcLaneFromObs(signColumn, signColor)
            setTempo(defaultSpeed)
            switchLane(newLane,start_slow=turn_careful)
        elif signRow==2 and detected_first_sign and not found_modified_sign: #possible undetected first obs, not first, not detected
            turn_careful= lane==LANE_RIGHT*direction and signRow==1
            turnCorner(target=TURNTARGET_INNER_OBS,detection_careful=True)
            color,column=detectMockSigns(0)
            if color!=C_NONE:
                trafficSignMatrix[section%4][signRow]=signColumn*signColor #store
                #avoid if found
                if lane==calcLaneFromObs(column,color):
                    correctWallDist(200,override_dir=-direction,back=True) #always outer, correct because detection turncorner is not precise
                else:
                    switchLane(calcLaneFromObs(column,color),FORCE_OUTSIDE_WALL,blind_cm=10)
            #exact behaviour as if third sign was detected without surp rule
            go(0)
            waitLidarBehind(100,decreasing=False)
            if not found_modified_sign:
                stop()
            signColor,signColumn,signRow=findNearestOrMock((20,170), (80, 225),signColumn,signRow)
            trafficSignMatrix[section%4][signRow]=signColumn*signColor #store
            targetLane=calcLaneFromObs(signColumn, signColor)
            setTempo(defaultSpeed)
            if copysign(1,lane)==copysign(1,targetLane) and abs(lane)>=abs(targetLane): #if already in correct lane dont move closer to the middle
                setTempo(defaultSpeed)
                go(0)
                waitLidarBehind(130)
                correctWallDist()
            else:
                switchLane(targetLane, blind_cm=15)
        elif signRow==-1: #SURP #check everything...
            turnCorner(TURNTARGET_INNER_OBS,detection_careful=True)
            signColor,signColumn=detectMockSigns(0)
            signRow=0
            if signColor==C_NONE:
                go(0)
                waitLidarBehind(90,decreasing=False)
                stop()
                signColor,signColumn=detectMockSigns(1)
                signRow=1
            if signColor==C_NONE:
                go(0)
                waitLidarBehind(125,decreasing=False)
                stop()
                signColor,signColumn=detectMockSigns(2)
                signRow=2
            trafficSignMatrix[section%4][signRow]=signColumn*signColor
            if lane==calcLaneFromObs(signColumn,signColor):
                correctWallDist(130, override_dir=-direction) #correct inprecise detection turncorner
            else:
                switchLane(calcLaneFromObs(signColumn,signColor),(FORCE_OUTSIDE_WALL if signRow<2 else None),blind_cm=10)
            
            
    ##EARLY DETECT
    
    go(0)
    section+=1
    log.section = section
    
    signColumn, signRow=findFirstObsInNextSection(has_parking=True, scan_last_row=False)
    log.debug(f"early detect first ob: {signColumn,signRow}")
    if signRow==0: #obstacle in first lane
        turn_target=TURNTARGET_INNER_OBS if (signColumn*direction==1) else TURNTARGET_OUTER_OBS
        if not found_modified_sign: turn_target=4-turn_target #flip it
        turnCorner(target=turn_target, detection_careful=True)
        setTempo(defaultSpeed)
        signColor,signColumn,signRow=findNearestOrMock((30,80),(70,120),signColumn,signRow,override=(True if not found_modified_sign else None))
        trafficSignMatrix[section%4][signRow]=signColumn*signColor #store
        if lane==calcLaneFromObs(signColumn,signColor):
            correctWallDist(200,override_dir=-direction,back=True) #always outer, correct because detection turncorner is not precise
        else:
            switchLane(turnTargetToLane(getFirstTurnTarget(section)), forceWallDir=FORCE_OUTSIDE_WALL)
        log.debug(f"early detect ischangelane: {isChangelane(section)}")
        if isChangelane(section%4): #first and last traffic sign of section are of different colors
            waitLidarBehind(106,decreasing=False)
            switchLane(getLastObjLane(section), forceWallDir=FORCE_INSIDE_WALL,blind_cm=15) #always in parking section
        else:
            setTempo(fastSpeed)
            waitLidarBehind(100, decreasing=False)
            correctWallDist() #Inner wall
    elif signRow==1 and direction==DIRECTION_LEFT:
        turn_careful= lane==LANE_RIGHT*direction and signRow==1
        turnCorner(target=TURNTARGET_INNER_OBS if (signColumn*direction==1) else TURNTARGET_OUTER_OBS, detection_careful=False, profile=TURNCORNER_PROFILE_CAREFUL if turn_careful else TURNCORNER_PROFILE_DETECTION) #optimized turncorner
        #take picture from here
        waitLidarBehind(110,decreasing=False)
        signColor,signColumn,signRow=findNearestOrMock((30,130), (70, 225),signColumn,signRow, override=(True if not found_modified_sign else None))
        trafficSignMatrix[section%4][signRow]=signColumn*signColor #store
        setTempo(defaultSpeed)
        switchLane(calcLaneFromObs(signColumn, signColor), forceWallDir=FORCE_INSIDE_WALL, blind_cm=15)
    elif not found_modified_sign and (trafficSignMatrix[section%4][2]!=0 or signRow==-1): #didnt find anything or there isnt a middle one (there is a last one)
        #the modified sign IS here!
        turnCorner(TURNTARGET_INNER_OBS,detection_careful=True)
        signRow=0
        signColor,signColumn=detectMockSigns(0)
        if signColor==C_NONE:
            go(0)
            waitLidarBehind(90,decreasing=False)
            stop()
            signRow=1
            signColor,signColumn=detectMockSigns(1, override=True) #there is a chance we already detected this, but then we already messed up^
        trafficSignMatrix[section%4][signRow]=signColumn*signColor #store
        
        if lane==calcLaneFromObs(signColumn,signColor):
            correctWallDist(130,override_dir=-direction) #outer, correct inprecise turncorner
        else:
            switchLane(calcLaneFromObs(signColumn,signColor),FORCE_OUTSIDE_WALL)
        
        if isChangelane(section%4): #first and last traffic sign of section are of different colors
            waitLidarBehind(106,decreasing=False)
            switchLane(getLastObjLane(section), forceWallDir=FORCE_INSIDE_WALL,blind_cm=15) #always in parking section
        else:
            setTempo(fastSpeed)
            waitLidarBehind(100, decreasing=False)
            correctWallDist() #Inner wall
    elif getFirstTurnTarget(section)==TURNTARGET_INNER:
        turn_careful= lane==LANE_RIGHT*direction and signRow==1
        turnCorner(target=TURNTARGET_INNER_OBS, detection_careful=False, profile=TURNCORNER_PROFILE_CAREFUL if turn_careful else TURNCORNER_PROFILE_DETECTION) #optimized turncorner
        waitLidarBehind(110,decreasing=False)
        switchLane(LANE_RIGHT*direction,forceWallDir=FORCE_INSIDE_WALL,blind_cm=15) #switch to inner
    else:
        optimizedFrom=4
    ##OPTIMIZED
    for i in range(optimizedFrom,12):
        section=i
        
        log.section = section
        cheat=False
        turnCorr=0
        if toAbsLane(lane)==INNER_LANE and isChangelane(section):
            log.debug("CHEAT")
            target=getFirstTurnTarget(section)
            if target==TURNTARGET_OUTER or target==TURNTARGET_OUTER_OBS:
                turnCorr=70 #not actual, will be overriden
                cheat=True
            else:
                turnCorr=-20
        # # TEMPORARY TURNOFF
        # turnCorr=0
        # cheat=False
        # # TEMPORARY TURNOFF

        ##TODO: first turncorner might not need to be so strict, going slower
        turnCorner(target=getFirstTurnTarget(section), turnCorrection=turnCorr, cheat_arc=cheat, profile=TURNCORNER_PROFILE_FAST)
        cheat=False
        next_target=getFirstTurnTarget(section+1)
        if isChangelane(section): #first and last traffic sign of section are of different colors
            if not cheat and turnCorr==0: waitLidarBehind(100,decreasing=False) #not straight!
            setTempo(defaultSpeed)
            switchLane(getLastObjLane(section), forceWallDir=FORCE_INSIDE_WALL if isInParkingSection() else None, already_arc=cheat, slow_down_to_turn=(next_target==TURNTARGET_INNER), blind_cm=15)
        else:
            setTempo(fastSpeed)
            waitLidarBehind(100, decreasing=False)
            hazardous_turn=(next_target==TURNTARGET_INNER)
            correctWallDist()
    ##PARKING
    section+=1
    log.section=section
    parkingManouver(abs(trafficSignMatrix[0][0])) #Avoid obstacle if needed then park
    log.info(f"FINISHED WITH TIME {time.time()-startTime}")
    in_initloop=True
    displayData("T.",time.time()-startTime)
    sleep(5)
            

ARC_OFFSET_CM_20=6
def befPark():
    
    park()
def park():
    pass
    #PRECISION PARKING
    # while readAbsLidar(-90*direction)>10.5:
    #     setSteerMode(SMODE_NONE)
    #     steer(-100)
    #     sleep(0.3)
    #     setTargetSpeed(-superSlowSpeed)
    #     setVMode(VMODE_BACKWARD)
    #     waitCM(-1.5)
    #     stop()
    #     arc(0 if direction==DIRECTION_RIGHT else 180, -superSlowSpeed,steep=True)
    #     stop()
    #     # steer(100)
    #     # sleep(0.3)
    #     # setTargetSpeed(-superSlowSpeed)
    #     # setVMode(VMODE_BACKWARD)
    #     # waitCM(-3)
    #     # stop()
    #     setSteerMode(SMODE_NONE)
    #     steer(0)
    #     sleep(0.3)
    #     go(superSlowSpeed,0 if direction==DIRECTION_RIGHT else 180)
    #     waitAbsLidar(0 if direction==DIRECTION_RIGHT else 180,12.5)
    #     stop()

def testAdvancedStrategyInner():
    global direction
    initLoop(open=False)
    direction=DIRECTION_LEFT
    switchLane(LANE_LEFT,insideWall=False)
    setTargetSpeed(slowSpeed)
    waitAbsLidar(0,110)
    signObj=findNearestObjectAbs((-60,220),(10,280), back=False)
    sx, sy = signObj.toAbsolute().center
    signColumn = -1 if sy < 250 else 1
    signRow = 0 if sx > -20 else 1
    if signObj.empty:
        turnCorner(INNER_LANE)
        waitLidarBehind(100,decreasing=False)
        #letárolni!
        stop()
        signObj=findNearestObjectAbs((30,180),(70,220),back=False)
        sx, sy = signObj.toAbsolute().center
        col=detectObjectColor(signObj)
        switchLane(LANE_LEFT if col==C_GREEN else LANE_RIGHT, insideWall=False)
    else: #there is something

        if signRow==0:
            col=detectObjectColor(signObj)
            go(defaultSpeed,0)
            turnCorner(target=INNER_LANE if (col==C_GREEN and direction==DIRECTION_LEFT) else OUTER_LANE, turnCorrection=10 if (lane==LANE_LEFT) else -10)

            #last row detection
            waitLidarBehind(100,decreasing=False)
            #letárolni!
            stop()
            signObj=findNearestObjectAbs((30,180),(70,220),back=False)
            #lekezelni ha nincs
            sx, sy = signObj.toAbsolute().center
            col=detectObjectColor(signObj)
            switchLane(LANE_LEFT if col==C_GREEN else LANE_RIGHT, insideWall=True)
        elif signRow==1:
            defaultSpeed=slowSpeed
            #slow turn!!
            turnCorner(INNER_OBS_LANE if signColumn==1 else OUTER_OBS_LANE)
            signObj=findNearestObjectAbs((20,130),(80,170),back=True)
            col=detectObjectColor(signObj)
            switchLane(LANE_LEFT if col==C_GREEN else LANE_RIGHT, insideWall=True)

            stop()
            pass

    
    stop()
def testAdvancedStrategyOuter():
    global direction, defaultSpeed
    initLoop(open=False)
    direction=DIRECTION_LEFT
    switchLane(LANE_RIGHT,insideWall=False)
    waitAbsLidar(0,100)
    signObj=findNearestObjectAbs((-60,220),(10,280),back=False)
    sx, sy = signObj.toAbsolute().center
    signColumn = -1 if sy < 250 else 1
    signRow = 0 if sx > -20 else 1
    if(signObj.empty):
        turnCorner(INNER_LANE) #maybe need turncorrection
        waitAbsLidar(0,100) #not stopping, could be out-of-frame
        signObj=findNearestObjectAbs((30,180),(70,220),back=False)
        if(signObj.empty):
            stop()
        else:
            #letárolni!^^
            sx, sy = signObj.toAbsolute().center
            col=detectObjectColor(signObj)
            switchLane(LANE_LEFT if col==C_GREEN else LANE_RIGHT, insideWall=True)
    else:
        log.debug(f"found in {signColumn} {signRow}, target: {INNER_OBS_LANE if signColumn==-1 else OUTER_OBS_LANE}")
        defaultSpeed=slowSpeed
        turnCorner(target=INNER_OBS_LANE if signColumn==-1 else OUTER_OBS_LANE)
        if signRow==1:
            waitLidarBehind(80,decreasing=False)
        signObj=findNearestObjectAbs((20,90),(80,170),back=True)
        col=detectObjectColor(signObj)
        target_lane=LANE_LEFT if col==C_GREEN else LANE_RIGHT
        switchLane(target_lane, insideWall=False, turnCorrection=-15*target_lane)
        if signRow==0:
            signObj=findNearestObjectAbs((30,180),(70,220),back=False)
            if(not signObj.empty):
                #problem...
                col=detectObjectColor(signObj)
                if(col==C_GREEN and lane==LANE_LEFT or col==C_RED and lane==LANE_RIGHT):
                    correctWallDist(-direction)
                else:
                    switchLane(LANE_LEFT if col==C_GREEN else LANE_RIGHT,insideWall=True)
                # stop()
                # go(-defaultSpeed,0)
                # waitAbsLidar(0,192,decreasing=False)
                # stop()
                # go(defaultSpeed,0)
                # waitLidarBehind(108,decreasing=False)
                # signObj=findNearestObjectAbs((30,180),(70,220),back=False)
                # col=detectObjectColor(signObj)
                # switchLane(LANE_LEFT if col==GREEN else LANE_RIGHT, insideWall=True)
            else:
                correctWallDist(-direction)


    stop()
def traffipax():
    _speed=getSpeed()
    log.debug(f"traffipax pi side: {actSpeed}, actual: {getSpeed()}")
    if _speed>targetSpeed*1.1:
        log.warn(f"Traffipax: Actual speed over! target: {targetSpeed}, speed: {_speed}")
        beep_parallel()
    if actSpeed>targetSpeed:
        log.warn(f"Traffipax: Pi side target speed over! target: {targetSpeed}, speed: {actSpeed}")
        beep_parallel()
def testHalfCircle(dir=1):
    go(3000)
    arc(180*dir,steep=True)
    stop()

def mockObject(center:tuple[float,float], height:int, startHeight:int=0, back:bool=True, outer:bool=True, is_relative:bool=False)->Object:
    if not is_relative:
        absX=getAbsX(outer=outer)
        absY=getAbsY(back=back)
    else:
        absX=0
        absY=0
    log.debug(f"mockObject absX: {absX}, absY {absY} absCenter {center} back {back}")
    obj=Object(
        (center[0]-2.5, center[1]-2.5),
        (center[0]+2.5, center[1]-2.5),
        height=height,
        ground_level=startHeight,
        relToAbsX=absX,
        relToAbsY=absY,
        angle=getHeading()
    )
    return obj if is_relative else obj.toRelative()
def findNearestOrMock(bl,tr,mockCol,mockRow, override:bool=True):
    signObj=findNearestObjectAbs(bl,tr)
    if signObj.empty:
        if found_modified_sign:
            log.debug("findormock: not found, modified already found, retunning")
            return C_NONE,0,-1
        signObj=mockObject(((50+10*mockCol),(100+50*mockRow)),5)
        log.debug(f"is mocked object enmpty? {signObj.empty}, mockobject: {signObj.center}")
        signColor=detectObjectColor(signObj,small_only=True, override=True)
        signColumn=mockCol
    else:
        signObj=mockObject(((50+10*mockCol),(100+50*mockRow)),10)
        log.debug(f"mock anyway {signObj.empty}, mockobject: {signObj.center}")
        signColor=detectObjectColor(signObj,small_only=False)
        signColumn=mockCol
        # sx,sy=signObj.toAbsolute().center
        # signColumn=-1 if sx<50 else 1
        # signColor=detectObjectColor(signObj,override=override)
    return signColor,signColumn,mockRow
def testRun():
    '''Test run used for testing'''
    global pilotHeadingTarget
    global trafficSignMatrix
    global heading0
    global parkPos, parkSide, section, lane
    global leftLaneOffset, rightLaneOffset,defaultSpeed,direction,targetLeftWallDist, CAMERA_ANGLE_OFFSET, defaultTurnSpeed, fastSpeed, detected_first_sign, found_modified_sign
    initLoop(open=False)
    direction=DIRECTION_RIGHT
    detected_first_sign=True
    setTempo(defaultSpeed)
    go(0,steerMode=SMODE_NONE)
    waitCM(150)
    stop()
    
def repeatObsRun():
    global heading0
    initial=True
    while True:
        obstacleChallengeRun(skip_initloop=not initial)
        initial=False
        setTempo(0)
        setSteerMode(SMODE_NONE)
        steer(0)
        setVMode(VMODE_STOP)
        while not TM.switches[0]: sleep(0.1)
        heading0=getRawHeading()/10

match run_type:
    case "2nd day":
        secondday()
    case "Obstacle":
        obstacleChallengeRun()
    case "Open":
        openChallengeRun()
    case "Test":
        testRun()
    case "Repeat":
        repeatObsRun()
    case _:
        log.error(f"run_type arguement not assigned -- {run_type}")
        log.save_logs_to_file()
        log.save_temp_logs_to_file()


stop()
#END
closeCam()
sleep(1)
log.critical("__EXIT__program end")
os._exit(1)