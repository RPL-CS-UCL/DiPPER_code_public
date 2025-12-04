# DiPPER_code_public
This repo contain the example data generation, training and deployment code for the ICRA 2024 paper "DiPPeR: Diffusion-based 2D Path Planner applied on Legged Robots"

## Data generation
The data generation is structured as a ROS1 package, containing a randomised Maze map generator and a randomised 2D trajectory generator [here](./ROS/2D_Trajectory_data_generator/traj_2d_datagen/README.md)

alternatively a pre-generated dataset can be found on Huggingface [here](https://huggingface.co/datasets/jianwei-liu93/DiPPeR-Diffusion_2D_planner_training_dataset_example)

## Training and inference
The training script is in the form of a [jupyter notebook](./diffusion_policy_2D_planner_training_example_FiLM_goal_condition.ipynb)

A pretrained version of the Diffusion based 2D planner model can be found on Huggingface [here](https://huggingface.co/jianwei-liu93/DiPPeR-Diffusion_2D_planner_model)

## Deployment
A example deployment module us currently provided as ROS1 Navigation global planner plugin which can be found [here](./ROS/diffusion_2d_planner/), once built and sourced, the planner can be integrated by setting the "base_global_planner" config for the navigation stack:
```
base_global_planner: global_planner/Diffusion2DPlanner
```