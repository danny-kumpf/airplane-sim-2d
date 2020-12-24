import pygame
import numpy as np
import sys
import time
import Grid
import Airplane
import os
import random
import SpriteClasses

if __name__ == '__main__':
    # set some constants
    PPM_0 = 2954.2  # nominal pixels per meter for 1920x1080, 24"-diagonal screen.
    SCREEN_SIZE_PX = np.vstack(np.array([1200, 800]))  # in real units
    FPS = 240  # cap the FPS
    BKGD_CLR = (255, 255, 255)  # white
    GRID_CLR = (0, 0, 0)  # black

    # Start pygame
    pygame.init()
    screen = pygame.display.set_mode([int(x) for x in SCREEN_SIZE_PX])

    # These change as we zoom
    ppm = PPM_0/100
    screen_size_m = SCREEN_SIZE_PX / PPM_0

    # units of cam_pos are meters, not pixels
    cam_pos = np.vstack(np.array([0.0, 0.0]))

    # Create the grid
    grid_spacing = np.vstack(np.array([4, 4]))  # in real units
    grid = Grid.Grid(cam_pos, grid_spacing, screen_size_m, GRID_CLR)

    # Create an airplane and some other objects
    A = Airplane.Airplane()
    speedometer = pygame.image.load(r'sprites\angle_display.png')
    needle = SpriteClasses.ElevatorNeedle()
    ground = SpriteClasses.Ground()

    zoom_screen_size_m = np.vstack(np.array([12, 8]))
    zoom_screen_ppm = 300.0/9.0
    zoom_screen_size_px = [int(x) for x in zoom_screen_size_m*zoom_screen_ppm]
    zoom_screen = pygame.Surface(zoom_screen_size_px)
    zoom_screen_topleft = [20, 20]

    # Pygame loop n stuff


    clock = pygame.time.Clock()
    font = pygame.font.Font(None, 36)
    text = font.render("FPS: %.1f" % FPS, 1, (10, 10, 10))
    textpos = text.get_rect(centerx=screen.get_width() / 2)
    hud_pos = (100, 300)
    needle_topleft = [0.0, 545.0]#[155.0, 545.0]
    elapsed = 1/FPS
    i = 0
    last_pic = None
    clock.tick(144)
    hold_click = False
    gear_deployed = False
    m_needle_offset = 0
    while not A.is_crashed:
        i += 1

        # Scroll wheel zoom changes pixels per meter
        for event in pygame.event.get():
            if event.type == pygame.QUIT: sys.exit()
            if event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 4:
                    ppm *= 1.05
                elif event.button == 5:
                    ppm *= 0.95
                elif event.button == 1:
                    # left click
                    m_pos = pygame.mouse.get_pos()
                    if needle.rect.collidepoint(m_pos):
                        hold_click = True
                        m_needle_offset = needle.rect.topleft[1] - m_pos[1]
            elif event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1:
                    hold_click = False
            elif event.type == pygame.KEYDOWN:
                if event.key == 103:
                    A.gear_deployed = not(A.gear_deployed)


        keys = pygame.key.get_pressed()
        if keys[pygame.K_LEFT] and not keys[pygame.K_RIGHT]:
            A.T = max(0, A.T - 10)

        elif keys[pygame.K_RIGHT] and not keys[pygame.K_LEFT]:
            A.T = min(A.m*9.80566/3, A.T + 10)
        else:
            pass

        if keys[pygame.K_UP] and not keys[pygame.K_DOWN]:
            A.tail_angle = min(15*2*np.pi/360, A.tail_angle+0.005)
        elif keys[pygame.K_DOWN] and not keys[pygame.K_UP]:
            A.tail_angle = max(-15*2*np.pi/360, A.tail_angle-0.005)
        else:
            pass

        A.tail_angle = np.pi / 180 * (20 - 40.0 / 260.0 * (needle.rect.topleft[1] - 285))

        cam_pos = A.x_cm
        screen_size_m = SCREEN_SIZE_PX / ppm

        # update objects
        grid.update_coords(cam_pos, screen_size_m)
        A.recalculate_state(elapsed)
        ground.update(cam_pos, screen_size_m, ppm)

        if hold_click:
            needle.update(pygame.mouse.get_pos(), m_needle_offset)

        # Update the screen (and secondary zoom screen)
        screen.fill(BKGD_CLR)
        zoom_screen.fill(BKGD_CLR)

        grid.draw(screen, cam_pos, screen_size_m, ppm)

        if ground.is_visible:
            #screen.blit(ground.image, ground.rect)
            ground.draw(screen, cam_pos, screen_size_m, ppm)

        A.draw(screen, cam_pos, screen_size_m, ppm)

        # draw onto the zoom screen
        grid.draw(zoom_screen, cam_pos, zoom_screen_size_m, zoom_screen_ppm)
        A.draw(zoom_screen, cam_pos, zoom_screen_size_m, zoom_screen_ppm)
        if ground.is_visible:
            ground.draw(zoom_screen, cam_pos, zoom_screen_size_m, zoom_screen_ppm)
        pygame.draw.rect(zoom_screen, GRID_CLR, pygame.Rect([0, 0], zoom_screen_size_px), 5)

        clock.tick(144)
        current_fps = clock.get_fps()
        elapsed = 0.0001 if current_fps==0 else 1/current_fps

        text = font.render("FPS: %.1f, T=%.2f" % (current_fps, A.T), 1, (10, 10, 10))
        screen.blit(text, textpos)
        screen.blit(speedometer, hud_pos)
        screen.blit(needle.image, needle.rect)
        screen.blit(zoom_screen, zoom_screen_topleft)




        # pic_dir = r'D:\Pics\collection\tasteful'
        # pictures = os.listdir(pic_dir)
        # r = random.randint(0, len(pictures)-1)
        # pic = pygame.image.load(os.path.join(pic_dir, pictures[r]))
        # pic.set_alpha(125)
        # if i%5==0 or last_pic is None:
        #     screen.blit(pic, (0,0))
        #     last_pic = pic
        # else:
        #     screen.blit(last_pic, (0,0))


        pygame.display.update()

    # Handle the display after landing/crashing. No more physics or object updates,
    # but otherwise things are pretty much the same. Probably a better way to do this.
    # (definitely there is. Literally just stop looping and change the text)

    # Update the screen
    screen.fill(BKGD_CLR)
    zoom_screen.fill(BKGD_CLR)

    grid.draw(screen, cam_pos, screen_size_m, ppm)
    A.draw(screen, cam_pos, screen_size_m, ppm)
    if ground.is_visible:
        ground.draw(screen, cam_pos, screen_size_m, ppm)
        #screen.blit(ground.image, ground.rect)

    # draw onto the zoom screen
    grid.draw(zoom_screen, cam_pos, zoom_screen_size_m, zoom_screen_ppm)
    A.draw(zoom_screen, cam_pos, zoom_screen_size_m, zoom_screen_ppm)
    if ground.is_visible:
        ground.draw(zoom_screen, cam_pos, zoom_screen_size_m, zoom_screen_ppm)
    pygame.draw.rect(zoom_screen, GRID_CLR, pygame.Rect([0, 0], zoom_screen_size_px), 5)

    clock.tick(144)
    current_fps = clock.get_fps()
    elapsed = 0.0001 if current_fps == 0 else 1 / current_fps

    text = font.render('Landing speed: %.3f' % A.v_cm[1], 1, (10, 10, 10))
    screen.blit(text, textpos)
    screen.blit(speedometer, hud_pos)
    screen.blit(needle.image, needle.rect)
    screen.blit(zoom_screen, zoom_screen_topleft)

    # # Display a reward pic?
    # if np.abs(A.v_cm[1]) < 0.5:
    #     pic_dir = r'D:\Pics\collection\tasteful'
    #     pictures = os.listdir(pic_dir)
    #     r = random.randint(0, len(pictures)-1)
    #     pic = pygame.image.load(os.path.join(pic_dir, pictures[r]))
    #     pic.set_alpha(125)
    #
    #     pic_rect = pic.get_rect()
    #     pic_topleft = [(SCREEN_SIZE_PX[0] - pic_rect.width)/2, (SCREEN_SIZE_PX[1] - pic_rect.height)/2]
    #     screen.blit(pic, pic_topleft)

    pygame.display.update()

    while True:
        # Scroll wheel zoom changes pixels per meter
        for event in pygame.event.get():
            if event.type == pygame.QUIT: sys.exit()




