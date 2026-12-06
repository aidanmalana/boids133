from re import M
import pygame
from pygame.math import Vector2

from boids.constants import *


class Boid:
    """A bird, a fish, a sheep, a boid."""

    rulePriority = (4, 3, 5, 1, 2)
    # 1: Repulsion
    # 2: Alignment
    # 3: Centering
    # 4: Mouse Attraction
    # 5: Wall Repulsion

    def __init__(self, pos: Vector2, velo: Vector2) -> None:
        self.position: Vector2 = pos
        self.velocity: Vector2 = velo
        self.netAcceleration: Vector2 = Vector2(0, 0)
        self.accMag: float = 0
        self.activeRule = 1
        self.accel1: Vector2 = Vector2(0, 0)  # for calculations
        self.accel2: Vector2 = Vector2(0, 0)  # for calculations
        self.accel3: Vector2 = Vector2(0, 0)  # for calculations
        self.accelMouse: Vector2 = Vector2(0, 0)  # for calculations
        self.accelTurn: Vector2 = Vector2(0, 0)  # for calculations
        self.neighbors: list[Boid] = []
        self.nearestNeighbor: float = NEIGHBOR_DISTANCE

    def _collisionAvoidance(self, strength: float):
        """Avoids colliding with other boids."""
        self.accel1.update(0, 0)
        for boid in self.neighbors:
            if not boid is self:
                if self.position.distance_to(boid.position) < 8:
                    self.accel1 += 2 * (self.position - boid.position).normalize() / (
                        NEIGHBOR_DISTANCE - (self.position - boid.position).length()
                    )
                else:
                    self.accel1 += (self.position - boid.position).normalize() / (
                        NEIGHBOR_DISTANCE - (self.position - boid.position).length()
                    )
        if self.accel1.length() > 1:
            self.accel1 = self.accel1.normalize()
        self.accel1 *= strength

    def _velocityMatching(self, strength: float):
        """Aims to match the direction of the surrounding boids."""
        self.accel2.update(0, 0)
        for boid in self.neighbors:
            if not boid is self:
                self.accel2 += boid.velocity.normalize()
        self.accel2 /= len(self.neighbors) - 1 or 1  # avoid divide by 0
        if self.accel2.length() > 1:
            self.accel2 = self.accel2.normalize()
        self.accel2 *= strength

    def _flockCentering(self, strength: float):
        """Makes a boid want to be near the center of the flock.
        Properly implemented, flock centering should allow simulated flocks
        to bifurcate. Currently, this is not implemented."""
        self.accel3.update(0, 0)
        if len(self.neighbors) - 1 > 0:
            # Calculate average position of neighbors
            for boid in self.neighbors:
                if not boid is self:
                    self.accel3 += boid.position
            self.accel3 /= len(self.neighbors) - 1  # avoid divide by 0
            # Get a vector from the boid's current position to the desired position
            self.accel3 = self.accel3 - self.position
            if self.accel3.length() > 1:
                self.accel3 = self.accel3.normalize()
            self.accel3 *= strength

    def _followMouse(self, strength: float):
        self.accelMouse = (
            (pygame.mouse.get_pos() - self.position)
            / (pygame.mouse.get_pos() - self.position).length()
        ).normalize() * strength

    def _wallAvoidance(self, screen_size: tuple[int, int], strength: float):
        if self.position.x < MARGIN or self.position.x > screen_size[0] - MARGIN or self.position.y < MARGIN or self.position.y > screen_size[1] - MARGIN:
            self.accelTurn = ((screen_size[0] / 2, screen_size[1] / 2) - self.position).normalize()
            self.accelTurn *= strength
        else:
            self.accelTurn.update(0)

    def update(self, screen_size: tuple[int, int], dt: float, followMouse: bool):
        if self.nearestNeighbor < 24:
            self._wallAvoidance(screen_size, 0.5)
            self._collisionAvoidance(0.8)
            self._velocityMatching(0.8)
            self._flockCentering(0.2)
            if followMouse:
                self._followMouse(0.4)
        elif ((screen_size[0] / 2, screen_size[1] / 2) - self.position).length() > screen_size[0] / 2:
            self._wallAvoidance(screen_size, 0.6)
            self._collisionAvoidance(0.8)
            self._velocityMatching(0.7)
            self._flockCentering(0.4)
            if followMouse:
                self._followMouse(0.4)
        else:
            self._wallAvoidance(screen_size, 0.8)
            self._collisionAvoidance(0.8)
            self._velocityMatching(0.7)
            self._flockCentering(0.4)
            if followMouse:
                self._followMouse(0.4)

        # Simple weighted average:
        # self.netAcceleration = self.accel1
        # self.netAcceleration += self.accel2
        # self.netAcceleration += self.accel3
        # if followMouse:
        #     self.netAcceleration += self.accel4
        #     self.netAcceleration /= 4
        # else:
        #     self.netAcceleration /= 3

        # Prioritized acceleration allocation
        self.netAcceleration.update(0)
        self.accMag = 0
        self.activeRule = 0
        while self.accMag < MAX_ACCEL and self.activeRule < 5:
            tmpAccel: Vector2 = Vector2(0)
            match Boid.rulePriority[self.activeRule]:
                case 1:
                    tmpAccel = self.accel1
                case 2:
                    tmpAccel = self.accel2
                case 3:
                    tmpAccel = self.accel3
                case 4:
                    if followMouse:
                        tmpAccel = self.accelMouse
                case 5:
                    tmpAccel = self.accelTurn
                case _:
                    pass
            if self.accMag + tmpAccel.length() * MAX_ACCEL <= MAX_ACCEL:
                self.accMag += tmpAccel.length() * MAX_ACCEL
                self.netAcceleration += tmpAccel * MAX_ACCEL
            else:
                self.netAcceleration += (MAX_ACCEL- self.accMag) * tmpAccel.normalize()
            self.activeRule += 1

        self.velocity += self.netAcceleration * dt
        if self.velocity.length() > MAX_SPEED:
            self.velocity = self.velocity.normalize() * MAX_SPEED

        # Turn from edge
        # This doesn't account for corners. Implement center based acceleration
        # import math

        # if self.position.x < MARGIN or self.position.x > screen_size[0] - MARGIN:
        #     y_dir = math.copysign(1, self.velocity.y)
        #     side = 1 if self.position.x >= (screen_size[0] / 2) else -1
        #     self.velocity.rotate_ip(15 * y_dir * side)

        # if self.position.y < MARGIN or self.position.y > screen_size[1] - MARGIN:
        #     x_dir = -math.copysign(1, self.velocity.x)
        #     side = 1 if self.position.y >= (screen_size[1] / 2) else -1
        #     self.velocity.rotate_ip(15 * x_dir * side)
        self.position += self.velocity * dt

        # loop across screen
        # self.position += self.velocity * dt
        # if self.position.x > screen_size[0]:
        #     self.position.update(0, self.position.y)
        # if self.position.x < 0:
        #     self.position.update(screen_size[0], self.position.y)
        # if self.position.y > screen_size[1]:
        #     self.position.update(self.position.x, 0)
        # if self.position.y < 0:
        #     self.position.update(self.position.x, screen_size[1])

    def updateNeighbors(self, flock: list[Boid], radius: int):
        self.neighbors.clear()
        for boid in flock:
            if boid.position.distance_to(self.position) < radius:
                self.nearestNeighbor = min(self.nearestNeighbor, boid.position.distance_to(self.position))
                self.neighbors.append(boid)

    def draw(self, screen: pygame.Surface, debug):
        if debug:
            _ = pygame.draw.circle(screen, "green", self.position, 4)
            _ = pygame.draw.line(
                screen,
                "red",
                self.position,
                self.position + self.velocity.normalize() * 16,
                2,
            )
        else:
            _ = pygame.draw.polygon(
                screen,
                "green",
                [
                    self.position + self.velocity.normalize() * BOID_SIZE * 3,
                    self.position + self.velocity.normalize().rotate(90) * BOID_SIZE,
                    self.position + self.velocity.normalize().rotate(-90) * BOID_SIZE,
                ],
            )
