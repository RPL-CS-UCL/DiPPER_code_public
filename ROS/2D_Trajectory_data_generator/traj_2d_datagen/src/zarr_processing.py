   

import zarr
import numpy as np
from PIL import Image
import cv2


#number of images 
num_mazes = 1

#number of trajectories 
num_trajectories = 1

#total number of data 
num_all = num_mazes * num_trajectories



# Create a new Zarr file for the image arrays
zarr_file = zarr.open('maps_1_traj.zarr', mode='w')

# Create a new Zarr group for images
new_group = zarr_file.create_group('diffusion_data')




######################### Trajectory Processing ##############################



#place holder 
trajectories_zarr = []
trajectories_lengths = []
map_lengths = [[] for _ in range(num_mazes)]
total_t = np.array([]).reshape(2,0)
# Iterate through image file paths



for maze in range(num_mazes):
    for traj in range(num_trajectories):

        trajectory_path = f'./maze_{maze}_traj_{traj}.npy'  

        #Load trajectory data
        trajectory = np.load(trajectory_path)
        print(traj)
        print(trajectory.shape)
        total_t = np.hstack([total_t, trajectory])
        
        
        trajectory_length = trajectory.shape[1]
        trajectories_lengths.append(trajectory_length)
        map_lengths[maze].append(trajectory_length)


map_lengths = np.sum(np.array(map_lengths),axis=1)

length_stacked = np.stack(trajectories_lengths)
trajectories_length = np.sum(length_stacked)

pass_data = np.float32(np.transpose(total_t))

new_group['action'] =pass_data 
print(f'Shape of trajectories: {pass_data.shape} | Type: {pass_data.dtype} ')


############################# Image Processing ###############################


#place holder 
padded_zarr = []
counter = 0 



for maze in range(num_mazes):


    # Convert the image to a numpy array
    image_path = f'maze_occu_{maze}.png'


    img_array = cv2.imread(image_path)
    im = np.array(img_array,dtype=np.float32)

    #horizon of each maze 
    num_of_repetitions = map_lengths[counter]

    for steps in range(num_of_repetitions):

        padded_zarr.append(im)

    counter = counter +1 
    

images_zarr = np.stack(padded_zarr)
new_group['mazes'] = images_zarr
print(f'Images Shape: {images_zarr.shape} | Type: {images_zarr.dtype} ')


###################################  Episode Data ##############################

episodes_zarr = []

z_prev = 0 
for i in length_stacked:
    z_current = i
    z_next = z_current + z_prev
    episodes_zarr.append(z_next)
    z_prev = z_next


episodes_zarr = np.array(episodes_zarr)
print(episodes_zarr)
new_group['episode_ends'] = episodes_zarr
print(f'Episode End  Shape: {episodes_zarr.shape} | Adds up to {episodes_zarr[-1]} | Type: {episodes_zarr.dtype} ')







# # Close the Zarr file
# zarr_file.close()
