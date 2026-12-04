#!/usr/bin/env python3
"""
PhilUp eye LED tester (NeoPixels on GPIO 18).
Type a number and press Enter to switch pattern. q = quit.

Needs:  python3 -m pip install --user adafruit-circuitpython-neopixel
Run:    sudo python3 led_test.py
"""
import threading
import time

import board
import neopixel

NUM_PIXELS = 14          # two 7-LED eyes (indexes 0-13)
pixels = neopixel.NeoPixel(board.D18, NUM_PIXELS, brightness=0.5,
                           auto_write=False)

cyan = (0, 255, 255)
green = (0, 255, 10)
yellow = (255, 120, 0)
red = (255, 0, 10)
off = (0, 0, 0)

lefteye = [0, 1, 2, 3, 6]
righteye = [7, 8, 9, 12, 13]
outer1 = [1, 2, 3, 4, 5, 6]
outer2 = [8, 9, 10, 11, 12, 13]

changed = threading.Event()   # set when a new pattern is chosen


def wait(seconds):
    """Sleep, but return True right away if the pattern was changed."""
    return changed.wait(seconds)


def colorwheel(pos):
    pos &= 255
    if pos < 85:
        return (255 - pos * 3, pos * 3, 0)
    if pos < 170:
        pos -= 85
        return (0, 255 - pos * 3, pos * 3)
    pos -= 170
    return (pos * 3, 0, 255 - pos * 3)


def rainbow():
    while True:
        for j in range(255):
            for i in range(NUM_PIXELS):
                pixels[i] = colorwheel((i * 256 // NUM_PIXELS) + j)
            pixels.show()
            if wait(0.01):
                return


def blink_eyes(color, delay):
    while True:
        pixels.fill(off)
        for i in lefteye + righteye:
            pixels[i] = color
        pixels.show()
        if wait(delay):
            return
        pixels.fill(off)
        pixels.show()
        if wait(0.75):
            return


def searching():
    blink_eyes(cyan, 4)


def lowbattery():
    blink_eyes(yellow, 4)


def ramp():
    pixels.fill(green)
    pixels.show()
    wait(None)


def fade_buffer(fade_amount):
    for i in range(NUM_PIXELS):
        r, g, b = pixels[i]
        pixels[i] = (r * fade_amount // 255,
                     g * fade_amount // 255,
                     b * fade_amount // 255)


def lost():
    pixels.fill(off)
    while True:
        for i in range(6):
            fade_buffer(70)
            pixels[outer1[i]] = red
            pixels[outer2[i]] = red
            pixels.show()
            if wait(0.09):
                return


def all_off():
    pixels.fill(off)
    pixels.show()
    wait(None)


MENU = {
    "1": ("Party mode (rainbow)", rainbow),
    "2": ("Searching (cyan blink)", searching),
    "3": ("Ramp (solid green)", ramp),
    "4": ("Low battery (yellow blink)", lowbattery),
    "5": ("Lost (red spin)", lost),
    "0": ("Off", all_off),
}
current = all_off


def animate():
    while True:
        changed.clear()
        current()


def main():
    global current
    threading.Thread(target=animate, daemon=True).start()
    for key, (name, _) in MENU.items():
        print(f"  {key}  {name}")
    try:
        while True:
            choice = input("\nPattern number (q = quit): ").strip().lower()
            if choice == "q":
                break
            if choice in MENU:
                current = MENU[choice][1]
                changed.set()
                print(f"-> {MENU[choice][0]}")
            else:
                print("Pick 1-5 or 0.")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        current = all_off
        changed.set()
        time.sleep(0.1)
        pixels.fill(off)
        pixels.show()


if __name__ == "__main__":
    main()
