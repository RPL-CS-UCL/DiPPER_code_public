# 2D_Trajectory_data_generator

## Usage:
Once the ROS package is built, launch the datagen pipeline with:
```
roslaunch traj_2d_datagen data_gen_full.launch
```

and generate the required amount of dataset by running:
```
rosservice call traj_gen [num_of_maps] [num_of_traj_per_map]
```
the generated datasets will appear in the "data" subfolder of this package.