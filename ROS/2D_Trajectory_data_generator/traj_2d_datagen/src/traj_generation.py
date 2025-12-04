#!/usr/bin/python3
import os
import time

from traj_2d_datagen.srv import map_gen, traj_gen, traj_genResponse
from nav_msgs.srv import GetPlan, GetPlanRequest, GetMap, GetMapResponse
from nav_msgs.msg import Path
from std_srvs.srv import Empty, EmptyResponse
import rospy
import rospkg
# import zarr
import tf
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from PIL import Image

class Traj_gen:
    def __init__(self):
        rospack = rospkg.RosPack()
        pkgpath = rospack.get_path("traj_2d_datagen")

        unique_folder_name = "data_" + time.strftime("%Y%m%d-%H%M%S") + "/"
        self.datapath = pkgpath + "/data/" + unique_folder_name
        os.mkdir(self.datapath)
        self.episode_end = 0
        self.episode_ends = []
        self.maze_id = 0
        self.traj_id = 0
        self.start_pos = PoseStamped()
        self.goal_pos = PoseStamped()
        self.start_pos.header.frame_id = "map"
        self.goal_pos.header.frame_id = "map"
        self.visualise = False

        # rospy.Subscriber("/move_base/global_costmap/costmap", OccupancyGrid, self.save_map)

        self.traj_viz_pub = rospy.Publisher("/move_base/TrajectoryPlannerROS/global_plan", Path, queue_size=10)

        rospy.wait_for_service('/move_base/GlobalPlanner/make_plan')
        self.gen_plan_srv = rospy.ServiceProxy('/move_base/GlobalPlanner/make_plan', GetPlan)

        rospy.wait_for_service('/static_map')
        self.fetch_map_srv = rospy.ServiceProxy('/static_map', GetMap)

        rospy.wait_for_service('map_gen')
        self.gen_map_srv = rospy.ServiceProxy('/map_gen', map_gen)

    def randomise_position(self):
        # Randomise start position
        pos = PoseStamped()
        pos.header.frame_id = "map"
        pos.pose.position.x = np.random.uniform(-5., 5.)
        pos.pose.position.y = np.random.uniform(-5., 5.)
        start_theta = np.random.uniform(-np.pi, np.pi)
        quat = tf.transformations.quaternion_from_euler(
                   0., 0., start_theta)
        pos.pose.orientation.x = quat[0]
        pos.pose.orientation.y = quat[1]
        pos.pose.orientation.z = quat[2]
        pos.pose.orientation.w = quat[3]
        return pos
    
    def gen_valid_pose(self):
        rand_pose = self.randomise_position()
        # generate until pose is valid:
        while not (self.check_occupied(rand_pose.pose.position)):
            rand_pose = self.randomise_position()
        return rand_pose
    
        
    def check_occupied(self, position):
        x_pos_map =  (position.x + 5.)//self.map_res
        y_pos_map =  (position.y + 5.)//self.map_res
        width_map = self.map_info.width
        idx = int(y_pos_map*width_map + x_pos_map)
        if (self.ros_map[idx] <= self.map_free_thres):
            return True
        else:
            return False


    def get_plan(self):
        req = GetPlanRequest()
        req.start = self.gen_valid_pose()
        req.goal = self.gen_valid_pose()
        req.tolerance = 0.5
        resp = self.gen_plan_srv(req)
        return resp.plan

    def handle_traj_gen_srv(self, req):
        num_map = req.num_map.data
        num_traj = req.num_traj.data
        traj = Path()
        for self.maze_id in range(num_map):
            self.gen_new_map()
            if self.visualise:
                rospy.sleep(0.05)
            self.save_map()
            for self.traj_id in range(num_traj):
                while len(traj.poses) < 1:
                    traj = self.get_plan()
                self.traj_viz_pub.publish(traj)
                # self.episode_end += len(traj.poses)
                # self.episode_ends.append(self.episode_end)
                self.save_traj(traj)
                # self.save_zarr()
                traj = Path()
                if self.visualise:
                    rospy.sleep(0.1)

        # self.save_episode_ends()
        return traj_genResponse(True)
    
    def gen_new_map(self):
        return self.gen_map_srv().success
    
    def save_map(self):
        map_resp = self.fetch_map_srv()
        map_update = map_resp.map
        self.map_info = map_update.info
        self.ros_map = map_update.data
        self.map_free_thres = 0.196*255
        self.map_res = self.map_info.resolution
        self.map = np.asarray(map_update.data).astype(np.uint8)
        self.map = np.reshape(self.map, (map_update.info.height, map_update.info.width))
        self.img = Image.fromarray(self.map)
        image_name = "maze_occu_" + str(self.maze_id)
        self.img.save(self.datapath + image_name + ".png")

    def handle_save_map_srv(self, req):
        self.save_map()
        return EmptyResponse()

    def save_traj(self, traj):
        traj_np = self.convert_path_np(traj.poses)
        f_name = "maze_" + str(self.maze_id) + "_traj_" + str(self.traj_id) \
            + ".npy"
        f_path = self.datapath + f_name
        np.save(f_path, traj_np)


    def convert_path_np(self, path):
        path_np = np.array([])
        for pose in path:
            step_np = np.array([pose.pose.position.x,  pose.pose.position.y]).T
            if (path_np.size == 0):
                path_np = step_np
            else:
                path_np = np.c_[path_np, step_np]
    
        return path_np
    
    def save_episode_ends(self):
        f_name = "episode_ends.npy"
        f_path = self.datapath + f_name
        np.save(f_path, self.episode_ends)

    # def init_zarr(self):
    #     self.store = zarr.DirectoryStore(self.datapath + '2d_traj_dataset.zarr')
    #     root = zarr.group(store=self.store, overwrite=True)
    #     data = root.create_group('data')
    #     meta = root.create_group('meta')
    #     meta.create_dataset('episode_ends', data=self.episode_ends)
    #     data.create_dataset('img', data=self.map)
    #     data.create_dataset('state', data=self.traj_np)

    # def save_zarr(self):
    #     self.store.
    #     return None
    
if __name__ == "__main__":
    rospy.init_node('traj_generator_node')

    traj_generator = Traj_gen()
    s1 = rospy.Service('traj_gen', traj_gen, traj_generator.handle_traj_gen_srv)
    s2 = rospy.Service('save_map', Empty, traj_generator.handle_save_map_srv)
    rospy.spin()
