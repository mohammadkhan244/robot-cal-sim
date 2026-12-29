
# based on these - https://usmanbiu.medium.com/robot-arm-module-using-python-robotics-toolbox-c7186d46c15d

import numpy as np

import roboticstoolbox as rtb

import spatialmath as sm
from swift import Swift # swift is lightweight browswer sim
import math
import spatialgeometry as sg
from typing import Tuple
import time

class hand():
    def __init__(self, arm_model,initial_pose, threshold, time_step):
        self.arm_model = arm_model
        self.initial_pose = initial_pose
        self.threshold = threshold
        self.time_step = time_step
        self.arrived = False
        self.miu = 2  #set diagonal value for admittance matrix. 

    def run(self, target_pose):
        env = Swift()
        env.launch(realtime=True)

        # adding end effector axes to viz env
        ee_axes=sg.Axes(0.1)
        goal_axes=sg.Axes(0.1)
        env.add(ee_axes)
        env.add(goal_axes)

         # this section gets the robot model, it is set when initializing the hand class. 
        # the getattr method is used to feed in the robot model think of the first line like"rtb.models.Panda()"
         # This will make more sense when we use the code.
        model = getattr(rtb.models,self.arm_model)
        arm = model()

        initial_pose=getattr(arm, self.initial_pose)
        arm.q = initial_pose

        # adding the robot arm to our visualization environment
        env.add(arm)

        # compting the forward kinematics of the end-effector's initial pose 
        # (using .A to get a numpy array instead of an SE3 object)
        X = arm.fkine(arm.q).A

        Xt = target_pose.A

        ee_axes.T = X
        goal_axes.T = Xt

        env.step(0)

        time.sleep(3)

        while not self.arrived:
            X = arm.fkine(arm.q).A
            ee_axes.T = X
            E = self.angle_axis(X, Xt)
            self.arrived = True if np.sum(np.abs(E)) < self.threshold else False

            J = arm.jacob0(arm.q)

            if J.shape[1] == 6:
                Qd = J.T @ E
            else:
                Qd = np.linalg.pinv(J) @ E

            # Pad zeros for joints not covered by the Jacobian (e.g. mobile base)
            if len(Qd) < arm.n:
                Qd = np.concatenate([Qd, np.zeros(arm.n - len(Qd))])

            arm.qd = Qd
            
            env.step(self.time_step)

    def angle_axis(self , T:np.ndarray, Td: np.ndarray) -> np.ndarray:
        """
        Returns the error vector between T and Td in angle-axis form.
    
        :param T: The current pose
        :param Td: The desired pose
        :returns e: the error vector between T and Td
        """
        e = np.empty(6)
    
        # calculates the the position error by taking the difference between the x,y,z 
        # axis of the current and target pose of the end effector. Note that T and Td are 4x4 matrices
        e[:3]=Td[:3,-1] - T[:3,-1]

        # this extracts the rotational par of the transformation matrix of the desired and current pose 
        # this is followed by a matrix multiplication
        R = Td[:3,:3] @ T[:3,:3].T

        # the code below is a representaion of 
        #      (r32 - r23)
        # li = (r13 - r31)
        #      (r21 - r12)
        li = np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])

        # If li is a zero vector (or very close to it)
        if np.linalg.norm(li) < 1e-6:

            if np.trace(R)>0:
                a = np.zeros((3,))
            else:
                a = np.pi/2 * (np.diag(R)+1)
        else:
            ln = np.linalg.norm(li)
            a = math.atan2(ln, np.trace(R)-1)* li/ln
        e[3:] = a

        return e
      
