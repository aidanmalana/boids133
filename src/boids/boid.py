from pygame.math import Vector2

class Boid:
    """A bird, a fish, a sheep, a boid."""

    flock = []

    def __init__(self) -> None:
        self.velocity = Vector2(0, 0)
        self.netAcceleration = Vector2(0, 0)
    
    def collisionAvoidance(self) -> Vector2:
        """Avoids colliding with other boids."""
        pass

    def velocityMatching(self) -> Vector2:
        pass

    def flockCentering(self) -> Vector2:
        """Makes a boid want to be near the center of the flock.
        Properly implemented, flock centering should allow simulated flocks
        to bifurcate."""
        pass