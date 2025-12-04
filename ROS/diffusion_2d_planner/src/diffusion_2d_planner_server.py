#!/usr/bin/env python

from __future__ import print_function

import numpy as np
import rospy
import matplotlib.pyplot as plt
import torch, pickle, os
import rospkg
from nav_msgs.msg import Path


pkg_path = rospkg.RosPack().get_path('diffusion_2d_planner')


DIFFUSER_PATH = os.path.join(pkg_path, 'src/diffusion')
MODEL_PATH = os.path.join(DIFFUSER_PATH, "model/model_logg_epoch_5_batch_71999.pth")

# Edit the path so the module can read from the Diffusion planner library
import sys
    # caution: path[0] is reserved for script path (or '' in REPL)
sys.path.insert(2, DIFFUSER_PATH)

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from diffusion_2d_planner.srv import planner, plannerResponse

from diffusion.model import diffusion_planner

device = "cuda" if torch.cuda.is_available() else "cpu"

# Debug options
from PIL import Image

from converter import CoordinateConverter
#torch.set_printoptions(profile="full")


class diffusion_2d_planner_server:
    def __init__(self):
        rospy.init_node('diffusion_2d_planner_server')
        s = rospy.Service('diffusion_2d_planner', planner, 
                          self.handle_diffusion_2d_planner)
        
        # subscriber for fetching map data
        self.map_sub_ = rospy.Subscriber('/move_base/global_costmap/costmap', OccupancyGrid, self.map_callback)
        self.ros_map_loaded_ = False

        self.path_pub_ = rospy.Publisher('/neural_a_star_planner/path', Path, queue_size=1)

        print("Loading diffuser weights")
        self.diffuser_planner = diffusion_planner(device = device)
        self.diffuser_planner.load_weight(MODEL_PATH)

        print("Ready to generate path.")
        rospy.spin()

    def handle_diffusion_2d_planner(self, req):
        print("Generating path")
        start_pose = req.start
        goal_pose = req.goal
        path_steps = req.path_steps
        # default value for path steps
        if path_steps == 0:
            path_steps = 36 #52
        # map data can be access in the self.ros_map variable 
        # check nav_msgs/OccupancyGrid Message for data structure
        if self.ros_map_loaded_:
            map_image = self.ros_map.data
          
        self.map_width = self.ros_map.info.width
        self.map_height = self.ros_map.info.height

        # resolution take 4 decimal places for computation efficiency
        self.resolution = np.around(self.ros_map.info.resolution, decimals=4)
        print("map size: ", self.map_width, self.map_height)
        print("map resolution: ", self.resolution)


        tool = CoordinateConverter(self.ros_map.info)
        print("conversion tool made")
        print(start_pose.header.frame_id)

        map_array = np.asarray(self.ros_map.data).reshape((self.map_height, self.map_width, 1))
        map_array = np.repeat(map_array, 3, axis=2)

        if np.max(map_array) > 1:
            map_array = map_array/255
        thres = 0.99
        map_array[map_array<thres] = 0
        # print(map_array.shape)


        print("start and goal ",start_pose, goal_pose)
        



        start_array = np.asarray([start_pose.pose.position.x, start_pose.pose.position.y]).reshape(1,2)
        goal_array = np.asarray([goal_pose.pose.position.x, goal_pose.pose.position.y]).reshape(1,2)

        # map_copy += start_maps[0][0].numpy()
        #map_copy += goal_maps[0][0].numpy()
        print("Network input constructed")
        print("device used is ", device)

        path_np = self.diffuser_planner.plan(map_img=map_array, start=start_array, goal=goal_array, path_steps=path_steps)

        print("Diffusion planning successful")

        

        # -------------------------------------------------------------------
        # example of how to construct the path and pass it out as service response 
        print("Path generated")
        resp = plannerResponse()

        resp.success = True
        # this example currently just outputs a path that a straight line from 
        # start to goal
        
        resp.path.append(start_pose)
        # Construct the path using the sequence produced
        pose_arr = tool.path_np_to_pose(path_np, start_pose)
        for item in pose_arr:
            resp.path.append(item)
        resp.path.append(goal_pose)

        Path_msg = Path()
        Path_msg.header.frame_id = "map"
        Path_msg.poses = resp.path
        self.path_pub_.publish(Path_msg)
        return resp
    
    def map_callback(self, map_grid):
        self.ros_map_loaded = True
        self.ros_map = map_grid

if __name__ == "__main__":

    planner_server = diffusion_2d_planner_server()
