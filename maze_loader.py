"""Load the big maze from maze.mat."""
from scipy.io import loadmat

def load_maze(path):
    """Return the map stored in a Level 5 MAT-file, in the format in common.py.

    MAT-files store values column by column; return them as a list of rows.
    """

    # loading the main file
    data = loadmat(path)

    #getting the key that has the map, it shouldnt start with an underscore
    data_key = ""
    for key in data:
        if not key[0] == "_":
            data_key = key
    
    #looping through each row and column to copy the map numpy array into a list, then returning it
    maze = data[data_key]
    maze_list = []
    for row in maze:
        new_row = []
        for cell in row:
            new_row.append(int(cell))
        maze_list.append(new_row)
    return maze_list
