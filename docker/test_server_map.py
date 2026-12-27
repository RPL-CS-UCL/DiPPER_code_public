"""What image does the ROS server give to the network? CPU only, no ROS and no weights needed.

Runs the authors' handle_diffusion_2d_planner() with stand-ins for the ROS modules. The map message has the
values that costmap_2d publishes on /move_base/global_costmap/costmap (0-98, 99 inscribed, 100 wall, -1 unknown).
With --fixed the division by 255 is replaced by 100 in a copy of the source (suggested fix).
"""
import argparse
import contextlib
import io
import runpy
import sys
import tempfile
import types
from pathlib import Path

import numpy as np

import mazes
from test_variants import costmap

SOURCE = mazes.REPO / "ROS/diffusion_2d_planner/src/diffusion_2d_planner_server.py"


class Message:
    """Accepts any attribute, like an empty ROS message."""

    def __init__(self, *args):
        self.poses, self.path = [], []

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        value = Message()
        setattr(self, name, value)
        return value


def load_server(fixed):
    def module(name, **values):
        sys.modules[name] = types.ModuleType(name)
        sys.modules[name].__dict__.update(values)

    module("rospy")
    module("rospkg", RosPack=lambda: types.SimpleNamespace(get_path=lambda _: str(SOURCE.parent.parent)))
    for name in ("nav_msgs", "geometry_msgs", "diffusion_2d_planner", "tf", "matplotlib"):
        module(name)
    module("matplotlib.pyplot")
    module("nav_msgs.msg", Path=Message, OccupancyGrid=Message)
    module("geometry_msgs.msg", PoseStamped=Message, Quaternion=Message)
    module("diffusion_2d_planner.srv", planner=Message, plannerResponse=Message)
    module("tf.transformations", quaternion_from_euler=lambda *_: (0.0, 0.0, 0.0, 1.0))
    sys.path.insert(0, str(SOURCE.parent))
    text = SOURCE.read_text()
    if fixed:
        assert text.count("map_array = map_array/255") == 1
        text = text.replace("map_array = map_array/255", "map_array = map_array/100")
    with tempfile.TemporaryDirectory() as folder:
        copy = Path(folder) / "server.py"
        copy.write_text(text)
        return runpy.run_path(str(copy))["diffusion_2d_planner_server"]


class Recorder:
    def plan(self, map_img, start, goal, path_steps):
        self.image, self.steps = map_img, path_steps
        return np.zeros((path_steps, 2))


def call(server_class, data, path_steps=0):
    node = object.__new__(server_class)     # without __init__, which needs a ROS master
    node.ros_map_loaded_, node.diffuser_planner = False, Recorder()
    node.path_pub_ = types.SimpleNamespace(publish=lambda _: None)
    grid = Message()
    grid.data = tuple(int(v) for v in data.ravel())
    grid.info.height, grid.info.width = data.shape
    grid.info.resolution = 0.1
    node.map_callback(grid)
    request = Message()
    request.path_steps = path_steps         # 0 is what the C++ plugin sends: it never sets this field
    for pose in (request.start, request.goal):
        pose.pose.position.x = pose.pose.position.y = 0.0
    with contextlib.redirect_stdout(io.StringIO()):     # hide the messages of the node
        node.handle_diffusion_2d_planner(request)
    return node.diffuser_planner


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fixed", action="store_true")
    args = parser.parse_args()
    server_class = load_server(args.fixed)
    maze = mazes.make_maze(mazes.load_generator(), 100000)
    published = costmap(maze)
    unknown = published.copy()
    unknown[:20] = -1
    # costmap_2d's internal scale (getCharMap): 254 wall, 253 inscribed; never sent as a message
    internal = np.where(published == 100, 254, np.where(published == 99, 253, published * 2))
    for name, data, occupied in (("costmap topic, 0-100", published, 99),
                                 ("the same with unknown cells (-1)", unknown, 99),
                                 ("map_server topic, 0 or 100", maze.astype(int), 99),
                                 ("internal scale, 0-254 (never sent)", internal, 253)):
        seen = call(server_class, data)
        print(f"[server] {name}: {(data >= occupied).sum()} occupied cells (at least {occupied}) in the message, "
              f"{(seen.image[:, :, 0] > 0).sum()} non-zero cells for the network, "
              f"waypoints {seen.steps}")


if __name__ == "__main__":
    main()
