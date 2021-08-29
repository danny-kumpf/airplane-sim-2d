import numpy as np


def rotmat(axis, angle):
    pass


def rotmat_2d(theta):
    # Returns a matrix R such that [x, y].dot(R) = [x', y'], where x' and y' are the
    # coords of the vector x, rotated by theta counter-clockwise about the origin [0, 0]
    # (right now is the transpose of whats above)
    return np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])


def cross_2d(a, b):
    return a[0] * b[1] - a[1] * b[0]


def dot_2d(a, b):
    return a[0] * b[0] + a[1] * b[1]


def real_coords_to_disp_coords(coords, camera_pos, screen_size_m, ppm):
    """In input "coords", the center of the screen is 0,0 with x increasing
    rightward and y increasing upward. In Pygame's display, the upper left
    corner is 0,0 with x increasing rightward and y increasing downward.

    Vectorized for N input coordinates, but only one camera pos for now.

    Args:
        coords (2xN ndarray)
        camera_pos (2x1)
        screen_size_m (2x1)
        ppm (1x1)
    """
    if np.shape(coords) == (2,):
        coords = np.vstack(coords)
    x = ppm * (coords[0, :] - camera_pos[0] + screen_size_m[0] / 2)
    y = ppm * (screen_size_m[1] / 2 - coords[1, :] + camera_pos[1])
    return np.vstack((x, y)).transpose().tolist()
