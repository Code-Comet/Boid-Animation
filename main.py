import pygame, random, math, time
pygame.init()

W, H = 1600, 900
screen = pygame.display.set_mode((W, H))
clock  = pygame.time.Clock()

NUM_BOIDS         = 500
NEIGHBOR_RADIUS   = 70.0
SEPARATION_RADIUS = 28.0
MAX_SPEED         = 165.0
MAX_FORCE         = 150.0

WEIGHT_SEP   = 1.4
WEIGHT_ALIGN = 0.9
WEIGHT_COH   = 0.75

EDGE_WRAP = True
PREDATOR = False


class Boid:
    __slots__ = ("x","y","vx","vy")
    def __init__(self):
        self.x = random.uniform(0, W)
        self.y = random.uniform(0, H)
        angle = random.random() * math.tau
        speed = random.uniform(40, 120)
        self.vx = math.cos(angle)*speed
        self.vy = math.sin(angle)*speed

    def update(self, dt, boids):
        sum_vx = sum_vy = 0.0
        sum_px = sum_py = 0.0
        count = 0
        sep_x = sep_y = 0.0

        for b in boids:
            if b is self: continue
            dx = b.x - self.x
            dy = b.y - self.y
            dist2 = dx*dx + dy*dy
            if dist2 > NEIGHBOR_RADIUS*NEIGHBOR_RADIUS:
                continue
            dist = math.sqrt(dist2)
            count += 1
            sum_vx += b.vx
            sum_vy += b.vy
            sum_px += b.x
            sum_py += b.y
            if dist < SEPARATION_RADIUS and dist > 0:
                push = (SEPARATION_RADIUS - dist) / SEPARATION_RADIUS
                sep_x -= (dx / dist) * push
                sep_y -= (dy / dist) * push

        steer_x = steer_y = 0.0

        if count > 0:
            inv = 1.0 / count

            align_vx = sum_vx * inv
            align_vy = sum_vy * inv
            mag = math.hypot(align_vx, align_vy) + 1e-6
            align_vx = (align_vx / mag) * MAX_SPEED - self.vx
            align_vy = (align_vy / mag) * MAX_SPEED - self.vy

            cx = sum_px * inv
            cy = sum_py * inv
            coh_vx = (cx - self.x)
            coh_vy = (cy - self.y)
            magc = math.hypot(coh_vx, coh_vy) + 1e-6
            coh_vx = (coh_vx / magc) * MAX_SPEED - self.vx
            coh_vy = (coh_vy / magc) * MAX_SPEED - self.vy

            mags = math.hypot(sep_x, sep_y) + 1e-6
            if mags > 0:
                sep_x = (sep_x / mags) * MAX_SPEED - self.vx
                sep_y = (sep_y / mags) * MAX_SPEED - self.vy

            steer_x = WEIGHT_SEP*sep_x + WEIGHT_ALIGN*align_vx + WEIGHT_COH*coh_vx
            steer_y = WEIGHT_SEP*sep_y + WEIGHT_ALIGN*align_vy + WEIGHT_COH*coh_vy

        smag = math.hypot(steer_x, steer_y)
        if smag > MAX_FORCE:
            scale = MAX_FORCE / smag
            steer_x *= scale
            steer_y *= scale

        self.vx += steer_x * dt
        self.vy += steer_y * dt

        spd = math.hypot(self.vx, self.vy)
        if spd > MAX_SPEED:
            s = MAX_SPEED / spd
            self.vx *= s
            self.vy *= s

        self.x += self.vx * dt
        self.y += self.vy * dt

        if EDGE_WRAP:
            if self.x < 0: self.x += W
            if self.x > W: self.x -= W
            if self.y < 0: self.y += H
            if self.y > H: self.y -= H
        else:
            if self.x < 0 or self.x > W: self.vx = -self.vx
            if self.y < 0 or self.y > H: self.vy = -self.vy

    def draw(self, surf):
        ang = math.atan2(self.vy, self.vx)
        size = 7
        p1 = (self.x + math.cos(ang)*size, self.y + math.sin(ang)*size)
        p2 = (self.x + math.cos(ang+2.5)*size*0.6, self.y + math.sin(ang+2.5)*size*0.6)
        p3 = (self.x + math.cos(ang-2.5)*size*0.6, self.y + math.sin(ang-2.5)*size*0.6)
        color = (130, 210, 255)
        pygame.draw.polygon(surf, color, (p1,p2,p3))

boids = [Boid() for _ in range(NUM_BOIDS)]
font = pygame.font.SysFont(None, 20)
running = True
start = time.time()

while running:
    dt = clock.tick(60) / 1000.0
    for e in pygame.event.get():
        if e.type == pygame.QUIT:
            running = False
        elif e.type == pygame.KEYDOWN:
            if e.key == pygame.K_r:
                boids = [Boid() for _ in range(NUM_BOIDS)]
            if e.key == pygame.K_w:
                EDGE_WRAP = not EDGE_WRAP

    for b in boids:
        b.update(dt, boids)

    screen.fill((15,18,28))
    for b in boids:
        b.draw(screen)

    hud = [
        f"boids: {len(boids)}",
        "r: reset  w: toggle wrap",
        "peer pressure simulator™"
    ]
    for i, t in enumerate(hud):
        img = font.render(t, True, (180,190,200))
        screen.blit(img, (10, 10 + i*18))

    pygame.display.flip()

pygame.quit()
