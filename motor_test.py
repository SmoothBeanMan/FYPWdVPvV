
import lgpio
import time

DIR = 6
STEP = 13
EN = 5

h = lgpio.gpiochip_open(0)

lgpio.gpio_claim_output(h, DIR)
lgpio.gpio_claim_output(h, STEP)
lgpio.gpio_claim_output(h, EN)

lgpio.gpio_write(h, EN, 0)

def step_motor(steps, direction, delay):
    lgpio.gpio_write(h, DIR, direction)
    delay = 1/delay
    for _ in range(steps):
        lgpio.gpio_write(h, STEP, 1)
        time.sleep(delay)
        lgpio.gpio_write(h, STEP, 0)
        time.sleep(delay)

for i in range(1):
    print("Spinning CW...")
    step_motor(200000, 1, 80000)  # CW

    time.sleep(1)

    print("Spinning CCW...")
    step_motor(2000, 0, 40000)  # CCW

    time.sleep(1)
