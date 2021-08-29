import numpy as np
import helpers
import pygame


class Grid:
    def __init__(self, camera_position, grid_spacing, screen_size_m, color):
        self.n_gridlines = 1 + np.ceil(np.divide(screen_size_m, grid_spacing)).astype(
            int
        )
        self.max_gridlines = 10
        self.color = color
        self.spacing = grid_spacing
        self.x_ticks = []
        self.y_ticks = []
        self.coords = []
        self.update_coords(camera_position, screen_size_m)

    def update_coords(self, camera_position, screem_size_m):
        """self.coords (list of len-2 list of 2x1 ndarray)"""
        self._update_tick_positions(camera_position, screem_size_m)

        hwx = 1.1 * screem_size_m[0] / 2
        hwy = 1.1 * screem_size_m[1] / 2
        grid_coords = []
        for x in self.x_ticks:
            grid_coords.append(
                [[x, camera_position[1] - hwy], [x, camera_position[1] + hwy]]
            )
        for y in self.y_ticks:
            grid_coords.append(
                [[camera_position[0] - hwx, y], [camera_position[0] + hwx, y]]
            )
        self.coords = grid_coords

    def draw(self, pygame_screen, camera_pos, screen_size_m, ppm):
        for line in self.coords:
            p0 = helpers.real_coords_to_disp_coords(
                np.vstack(np.array(line[0])), camera_pos, screen_size_m, ppm
            )
            p1 = helpers.real_coords_to_disp_coords(
                np.vstack(np.array(line[1])), camera_pos, screen_size_m, ppm
            )
            pygame.draw.line(pygame_screen, self.color, p0[0], p1[0])

    def _update_tick_positions(self, camera_position, screen_size_m):
        """All input and output units are REAL coordinates, not pixels."""

        self.n_gridlines = 1 + np.ceil(np.divide(screen_size_m, self.spacing)).astype(
            int
        )
        grid_x_offsets = np.linspace(
            0, int(self.n_gridlines[0] * self.spacing[0]), int(self.n_gridlines[0]) + 1
        )
        grid_y_offsets = np.linspace(
            0, int(self.n_gridlines[1] * self.spacing[1]), int(self.n_gridlines[1]) + 1
        )
        first_gridline = (
            np.floor(np.divide((camera_position - screen_size_m / 2), self.spacing))
            * self.spacing
        )
        self.x_ticks = first_gridline[0] + grid_x_offsets
        self.y_ticks = first_gridline[1] + grid_y_offsets
