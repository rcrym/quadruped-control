import pygame

pygame.init()
pygame.joystick.init()

js = pygame.joystick.Joystick(0)
js.init()

while True:
    pygame.event.pump()
    x_axis = js.get_axis(0)  # Left stick X
    y_axis = js.get_axis(1)  # Left stick Y
