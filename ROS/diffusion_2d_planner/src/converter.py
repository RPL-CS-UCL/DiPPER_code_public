import numpy as np
import torch
from geometry_msgs.msg import PoseStamped, Quaternion
from tf.transformations import *

class CoordinateConverter:
    def __init__(self, map_info):
        self.map_width = map_info.width
        self.map_height = map_info.height

        self.resolution = np.around(map_info.resolution, decimals=4)
    
        self.origin_x = map_info.origin.position.x
        self.origin_y = map_info.origin.position.y
        self.origin_z = map_info.origin.position.z

    def construct_map_arrary(self, map_data):
        return

    
    def pos_to_index(self, pos):
        # Transform the actual value by origin
        pos_x = pos.pose.position.x - self.origin_x
        pos_y = pos.pose.position.y - self.origin_y

        # map to grid index
        x = self.map_height - 1 - self.ros_coordinate_pixel(pos_y)
        y = self.ros_coordinate_pixel(pos_x)
        return [x, y]


    def ros_coordinate_pixel(self, coordinate):
        #TODO make resolution a parameter read from the map
        return int(np.floor(coordinate / self.resolution))

    
    def index_to_ros_coordinate(self, index):
        return index * self.resolution


    def index_to_position(self, index_pair):
        #map_size = 100
        assert index_pair.shape[0] == 2
        pos = PoseStamped()
        pos.header.frame_id = "map"
        #quat_tf = [0, 0, 0, 1]
        quat_tf = quaternion_from_euler(0, 0, 0)
        quat_msg = Quaternion(quat_tf[0], quat_tf[1], quat_tf[2], quat_tf[3])
        #print(quat_msg)
        pos.pose.orientation = quat_msg
        pos.pose.position.x = index_pair[0]
        pos.pose.position.y = index_pair[1]
        #print(pos.pose.position.x)
        return pos

    
    def path_np_to_pose(self, path_np, start_pose):
        pre_pos = start_pose
        result = []
        for i in range(path_np.shape[0]):
            index_pair = path_np[i,:]
            pose = self.index_to_position(index_pair)
            #pose.pose.orientation = pre_pos.pose.orientation
            # pre_pos = pose
            result.append(pose)
        
        return result
