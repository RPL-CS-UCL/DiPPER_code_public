#!/usr/bin/python3

from PIL import Image
import random
import numpy as np
import rospy
import rospkg
import yaml
from traj_2d_datagen.srv import map_gen, map_genResponse
from nav_msgs.srv import LoadMap

global GRAPH_SIZE, CELL_THICKNESS, WALL_THICKNESS
global map_id

## Maze generation parameters. Change as desired.
GRAPH_SIZE = 9 #40
CELL_THICKNESS = 10
WALL_THICKNESS = 1
map_id = 0

map_width = GRAPH_SIZE * (CELL_THICKNESS + WALL_THICKNESS) + WALL_THICKNESS
out_min_size = 100
padding = out_min_size - map_width

## Map meta data parameters 
if padding > 0:
    pixel_centre_x = out_min_size/2 # centre in pixel
    pixel_centre_y = out_min_size/2 # centre in pixel
else:
    pixel_centre_x = map_width/2 # centre in pixel
    pixel_centre_y = map_width/2 # centre in pixel

pixel_width = 0.10 #0.02 # 1 cm/pixel
map_meta_data = dict.fromkeys(["image", "resolution", "origin", 
                        "occupied_thresh", "free_thresh", 
                        "negate"],[])
map_meta_data["resolution"] = pixel_width
map_meta_data["origin"] = [-pixel_centre_x*pixel_width, -pixel_centre_y*pixel_width, 0.0]
map_meta_data["occupied_thresh"] = 0.65
map_meta_data["free_thresh"] = 0.196
map_meta_data["negate"] = 0


## Somewhat naive implementation, as it doesn't do rank balancing,
## but this could easily be replaced with something more efficient.
class DisjointSet:
    def __init__(self, nodes):
        self.node_mapping = {}
        for i,val in enumerate(nodes):
            n = self.DSNode(val, i)
            self.node_mapping[val] = n

    def find(self, node):
        return self.find_node(node).parent

    def find_node(self, node):
        if type(self.node_mapping[node].parent) is int:
            return self.node_mapping[node]
        else:
            parent_node = self.find_node(self.node_mapping[node].parent.val)
            self.node_mapping[node].parent = parent_node
            return parent_node

    def union(self, node1, node2):
        parent1 = self.find_node(node1)
        parent2 = self.find_node(node2)
        if parent1.parent != parent2.parent:
            parent1.parent = parent2

    class DSNode:
        def __init__(self, val, parent):
            self.val = val
            self.parent = parent

## Maze generation using Kruskal's Algorithm
class maze_gen:
    def __init__(self):
        self.nodes = [(i,j) for j in range(GRAPH_SIZE) for i in range(GRAPH_SIZE)]
        self.neighbors = lambda n : [(n[0]+dx,n[1]+dy) for dx,dy in ((-1,0),(1,0),(0,-1),(0,1))
                            if n[0]+dx >= 0 and n[0]+dx < GRAPH_SIZE and n[1]+dy >= 0 and n[1]+dy < GRAPH_SIZE]


    def gen_random_maze(self):
        self.edges = [(node, nbor) for node in self.nodes for nbor in self.neighbors(node)]
        self.maze = []
        self.ds = DisjointSet(self.nodes)

        while len(self.maze) < len(self.nodes)-1:
            edge = self.edges.pop(random.randint(0, len(self.edges)-1))
            if self.ds.find(edge[0]) != self.ds.find(edge[1]):
                self.ds.union(edge[0], edge[1])
                self.maze.append(edge)

        ## Now convert to an image
        img = np.zeros((GRAPH_SIZE * (CELL_THICKNESS + WALL_THICKNESS) + WALL_THICKNESS,
                        GRAPH_SIZE * (CELL_THICKNESS + WALL_THICKNESS) + WALL_THICKNESS),dtype=np.uint8)

        for edge in self.maze:
            min_x = WALL_THICKNESS+min(edge[0][0],edge[1][0])*(CELL_THICKNESS + WALL_THICKNESS)
            max_x = WALL_THICKNESS+max(edge[0][0],edge[1][0])*(CELL_THICKNESS + WALL_THICKNESS)
            min_y = WALL_THICKNESS+min(edge[0][1],edge[1][1])*(CELL_THICKNESS + WALL_THICKNESS)
            max_y = WALL_THICKNESS+max(edge[0][1],edge[1][1])*(CELL_THICKNESS + WALL_THICKNESS)
            img[min_x:max_x+CELL_THICKNESS,min_y:max_y+CELL_THICKNESS] = 255
        
        if padding > 0:
            # apply padding
            pad_l = padding//2
            pad_r = padding - pad_l
            pad_dim = [[pad_l, pad_r],[pad_l, pad_r]]
            img = np.pad(img, pad_dim, constant_values=255)

        self.im = Image.fromarray(img)

    def handle_map_gen(self, req):
        global map_id
        self.gen_random_maze()
        # get package path
        rospack = rospkg.RosPack()
        pkgpath = rospack.get_path("traj_2d_datagen")
        datapath = pkgpath + "/data/map_ros/"
        file_name = "maze_" + str(map_id)
        self.save_maze(datapath, file_name)
        map_id += 1
        change_map = rospy.ServiceProxy('change_map', LoadMap)
        change_map(datapath + file_name + ".yaml")

        return map_genResponse(True)

    def save_maze(self, path, image_name):
        rospy.loginfo("Saving map")
        self.im.save(path + image_name + ".png")

        map_meta_data["image"] = image_name + ".png"
        meta_file_name = image_name + ".yaml"
        file_path = path + meta_file_name
        with open(file_path, 'w') as outfile:
            yaml.safe_dump(map_meta_data, outfile, sort_keys=False, default_flow_style=False)

if __name__ == "__main__":
    rospy.init_node('maze_generator_node')

    maze_generator = maze_gen()
    s = rospy.Service('map_gen', map_gen, maze_generator.handle_map_gen)
    rospy.spin()

    # # get package path
    # rospack = rospkg.RosPack()
    # pkgpath = rospack.get_path("traj_2d_datagen")
    # datapath = pkgpath + "/data/"

    # for map_id in range(10):
    #     maze_generator.gen_random_maze()
    #     file_name = "maze" + str(map_id)
    #     maze_generator.save_maze(datapath, file_name)