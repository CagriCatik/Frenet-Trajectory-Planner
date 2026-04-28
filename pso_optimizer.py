import numpy as np
import logging

logger = logging.getLogger("frenet_planner.pso")

class Particle:
    def __init__(self, bounds):
        self.position = np.array([np.random.uniform(b[0], b[1]) for b in bounds])
        self.velocity = np.zeros_like(self.position)
        self.best_position = np.copy(self.position)
        self.best_cost = float('inf')
        self.cost = float('inf')

class PSOOptimizer:
    def __init__(self, objective_func, bounds, num_particles=20, max_iter=30):
        self.objective_func = objective_func
        self.bounds = bounds
        self.num_particles = num_particles
        self.max_iter = max_iter
        
        self.swarm = [Particle(bounds) for _ in range(num_particles)]
        self.global_best_position = None
        self.global_best_cost = float('inf')
        
        # PSO Parameters
        self.w = 0.5  # Inertia weight
        self.c1 = 1.5 # Cognitive parameter
        self.c2 = 1.5 # Social parameter

    def optimize(self):
        logger.debug(f"Starting PSO with {self.num_particles} particles, {self.max_iter} iterations")
        for i in range(self.max_iter):
            for particle in self.swarm:
                # Calculate cost
                particle.cost = self.objective_func(particle.position)
                
                # Update personal best
                if particle.cost < particle.best_cost:
                    particle.best_cost = particle.cost
                    particle.best_position = np.copy(particle.position)
                
                # Update global best
                if particle.cost < self.global_best_cost:
                    self.global_best_cost = particle.cost
                    self.global_best_position = np.copy(particle.position)
            
            if i % 5 == 0 or i == self.max_iter - 1:
                logger.info(f"PSO Iteration {i:2d}/{self.max_iter}: Best Cost = {self.global_best_cost:.4f}")

            # Update velocities and positions
            for particle in self.swarm:
                r1, r2 = np.random.rand(len(self.bounds)), np.random.rand(len(self.bounds))
                
                particle.velocity = (self.w * particle.velocity + 
                                   self.c1 * r1 * (particle.best_position - particle.position) + 
                                   self.c2 * r2 * (self.global_best_position - particle.position))
                
                particle.position += particle.velocity
                
                # Boundary constraints
                for j in range(len(self.bounds)):
                    if particle.position[j] < self.bounds[j][0]:
                        particle.position[j] = self.bounds[j][0]
                        particle.velocity[j] = 0
                    elif particle.position[j] > self.bounds[j][1]:
                        particle.position[j] = self.bounds[j][1]
                        particle.velocity[j] = 0
        
        return self.global_best_position, self.global_best_cost
