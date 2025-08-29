import pygame
import sys

# 초기 설정
WIDTH, HEIGHT = 800, 600
WHITE = (255, 255, 255)
LINE_COLOR = (0, 0, 0)
CAR_COLOR = (0, 100, 255)

pygame.init()
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("🛣️ 라인 추종 시뮬레이터")
clock = pygame.time.Clock()

# 자동차 설정
car = pygame.Rect(100, 300, 40, 20)
speed = 2
direction = 0  # -1: 위, 0: 정면, 1: 아래

def draw_road():
    screen.fill(WHITE)
    pygame.draw.line(screen, LINE_COLOR, (0, HEIGHT//2), (WIDTH, HEIGHT//2), 5)

def move_car():
    global direction
    keys = pygame.key.get_pressed()
    if keys[pygame.K_UP]:
        direction = -1
    elif keys[pygame.K_DOWN]:
        direction = 1
    else:
        direction = 0

    car.centerx += speed
    car.centery += direction * speed

while True:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            pygame.quit()
            sys.exit()

    move_car()
    draw_road()
    pygame.draw.rect(screen, CAR_COLOR, car)
    pygame.display.flip()
    clock.tick(60)
