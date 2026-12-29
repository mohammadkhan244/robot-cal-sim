import arm
import spatialmath as sm
robot = arm.hand('Fetch',"qz",0.01,0.05)
# Fetch can be swapped with other robot arms include Panda, KinoveGen3, UR5, UR3
# if 'qz' brings up an error then try 'qr' or you can define a custom ready pose using sm
# qz, and qr are usually predefined poses by the robot models.

# below I used the spatial maths library to define target pose
robot.run(sm.SE3.Trans(0.75,0.8,0.9)*sm.SE3.RPY(0.2,0.6,0.5))