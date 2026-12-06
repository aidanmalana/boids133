import random

import pygame
from pygame.math import Vector2

from boids.boid import Boid
from boids.constants import *


def main():
    # Required error check:
    # password = input("What is the password? ").lower().strip()
    # while password != "password":
    #     print(f"\n{password} was not the password.") 
    #     password = input("Please try again: ").lower().strip()
    # print("\nThank you for playing! Press D for debug mode, or Spacebar to make the boids follow the mouse!")

    # pygame setup
    _ = pygame.init()
    screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
    SCREEN_SIZE = pygame.display.get_window_size()
    clock = pygame.time.Clock()
    flock: list[Boid] = []
    followMouse = False
    debug = False
    dt = 0
    running = True
    random.seed(clock.get_rawtime())

    for i in range(NUM_BOIDS):
        flock.append(
            Boid(
                Vector2(
                    random.randrange(0, SCREEN_SIZE[0]),
                    random.randrange(0, SCREEN_SIZE[1]),
                ),
                Vector2(random.randrange(-1, 1) or 1, random.randrange(-1, 1) or 1).normalize() * MAX_SPEED,
            )
        )

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    followMouse = not followMouse
                    _ = pygame.mouse.set_visible(not followMouse)
                if event.key == pygame.K_d:
                    debug = not debug
        _ = screen.fill("black")

        for boid in flock:
            boid.updateNeighbors(flock, NEIGHBOR_DISTANCE)
            boid.update(screen.get_size(), dt, followMouse)
            boid.draw(screen, debug)

        if debug:
            _ = pygame.draw.circle(screen, "green", flock[0].position, NEIGHBOR_DISTANCE, 5)
            _ = pygame.draw.rect(screen, "red", pygame.Rect(MARGIN,MARGIN, SCREEN_SIZE[0] - 2 * MARGIN, SCREEN_SIZE[1] - 2 * MARGIN), 2)
        
        if followMouse:
            _ = pygame.draw.circle(screen, "red", pygame.mouse.get_pos(), 16)


        pygame.display.flip()

        dt = clock.tick(60) / 1000  # limits FPS to 60

    pygame.quit()


if __name__ == "__main__":
    main()
