import pygame
import helpers
import numpy as np
import os


class ElevatorNeedle(pygame.sprite.Sprite):
    def __init__(self):
        pygame.sprite.Sprite.__init__(self)  # call Sprite intializer
        self.image = pygame.image.load(r"sprites\thrust_indic.png")
        self.rect = self.image.get_rect()
        # screen = pygame.display.get_surface()
        # self.area = screen.get_rect()
        self.rect.topleft = (155, 415)  # (155.0, 455)

    def update(self, m_pos, offset):
        new_top = m_pos[1] + offset
        if new_top > 545:
            new_top = 545
        elif new_top < 285:
            new_top = 285
        self.rect.topleft = (self.rect.topleft[0], new_top)


class Ground(pygame.sprite.Sprite):
    def __init__(self):
        pygame.sprite.Sprite.__init__(self)  # call Sprite intializer
        self.image = pygame.image.load(r"sprites\ground.png")
        self.rect = self.image.get_rect()
        screen = pygame.display.get_surface()
        self.screen_rect = screen.get_rect()
        self.y = 0  # meters
        self.grass_height = 0.5
        self.GRASS_CLR = (11, 102, 35)
        self.DIRT_CLR = (89, 60, 31)

        #
        self.grass_coords = np.array([])
        self.dirt_coords = np.array([])
        self.is_visible = False

    def update(self, cam_pos, screen_size_m, ppm):
        self.is_visible = cam_pos[1] - screen_size_m[1] / 2 < 0
        if self.is_visible:
            self.rect.topleft = (0, ppm * (cam_pos[1] + screen_size_m[1] / 2))

            hwidth = screen_size_m / 2
            x1 = cam_pos[0] - hwidth[0]
            x2 = cam_pos[0] + hwidth[0]
            self.grass_coords = np.array(
                [
                    np.array([x1, self.y - self.grass_height]),
                    np.array([x2, self.y - self.grass_height]),
                    np.array([x2, self.y]),
                    np.array([x1, self.y]),
                ]
            ).transpose()

            y1 = cam_pos[1] - hwidth[1]
            self.dirt_coords = np.array(
                [
                    np.array([x1, y1]),
                    np.array([x2, y1]),
                    np.array([x2, self.y - self.grass_height]),
                    np.array([x1, self.y - self.grass_height]),
                ]
            ).transpose()

    def draw(self, pygame_screen, camera_pos, screen_size_m, ppm):
        if self.is_visible:

            disp_grass_coords = helpers.real_coords_to_disp_coords(
                self.grass_coords, camera_pos, screen_size_m, ppm
            )
            disp_dirt_coords = helpers.real_coords_to_disp_coords(
                self.dirt_coords, camera_pos, screen_size_m, ppm
            )

            pygame.draw.polygon(pygame_screen, self.GRASS_CLR, disp_grass_coords)
            pygame.draw.polygon(pygame_screen, self.DIRT_CLR, disp_dirt_coords)
