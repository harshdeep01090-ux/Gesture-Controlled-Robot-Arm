"""Watches your hands with the webcam and sends commands to the arm.

Thumbs up makes the robot ready. The window lists all gestures.
Space: stop. Q, Esc or the window's X: quit.
Pictures stay in memory. Nothing is saved or sent, only command words and hand movement.
"""
import argparse
import ctypes
import socket
import sys
import time
from pathlib import Path

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import BaseOptions, vision

from arm_link import ArmLink
from gestures import BENT, FINGERS, INDEX_TIP, THUMB_TIP, GestureReader, Hand, separate
from steering import HandSteering, hand_position

MODEL = Path(__file__).with_name('hand_landmarker.task')
WINDOW = 'Finger control'
ONE_AT_A_TIME = 47701    # this port is held while the program runs
WIDTH, PANEL = 960, 216  # pixels: the picture's width in the window, and the height of the list
BONES = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10),
         (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (17, 18),
         (18, 19), (19, 20), (0, 17)]
WHITE, GREY, GREEN, ORANGE, RED = ((255, 255, 255), (170, 170, 170), (90, 220, 90),
                                   (30, 140, 255), (70, 70, 255))
# Pose, and how the list shows it
ONE_HAND = (('thumb', 'Thumbs up: robot ready'), ('open', 'Open palm: home'),
            ('index', 'Index finger up: save as A'), ('two', 'Index + middle up: save as B'),
            ('pinch', 'Pinch and move: steer'), ('fist', 'Fist: stop'))
BOTH_HANDS = (('both open', 'Both palms open: do the task'),
              ('both index', 'Both index fingers: open gripper'),
              ('both two', 'Both index + middle: close gripper'))
NAMES = {'ready': 'ROBOT READY', 'home': 'HOME', 'save_a': 'SAVE AS A', 'save_b': 'SAVE AS B',
         'steer': 'STEER', 'release': 'LET GO', 'stop': 'STOP', 'task': 'DO THE TASK',
         'open': 'OPEN GRIPPER', 'close': 'CLOSE GRIPPER'}


def make_tracker():
    return vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_buffer=MODEL.read_bytes()),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.6,
        min_tracking_confidence=0.6))


def open_camera(number):
    for backend in (cv2.CAP_DSHOW, cv2.CAP_ANY):
        camera = cv2.VideoCapture(number, backend)
        if camera.isOpened():
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if camera.read()[0]:
                return camera
        camera.release()
    return None


def track(tracker, frame, ms):
    """The hands in the picture, at most two."""
    rgb = np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    found = tracker.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ms)
    return separate([Hand([(p.x, p.y, p.z) for p in solid], [(p.x, p.y) for p in points])
                     for solid, points in zip(found.hand_world_landmarks, found.hand_landmarks)])


def text(view, words, place, color=WHITE, size=0.6):
    # Dark copies around the letters keep them readable. OpenCV 5 widens thicker letters,
    # so a thick outline would not line up.
    x, y = place
    for dx, dy, ink in ((-1, -1, (0, 0, 0)), (1, -1, (0, 0, 0)), (-1, 1, (0, 0, 0)),
                        (1, 1, (0, 0, 0)), (0, 0, color)):
        cv2.putText(view, words, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, size, ink, 1,
                    cv2.LINE_AA)


def draw_hand(view, hand, steers):
    height, width = view.shape[:2]
    dots = [(int(x * width), int(y * height)) for x, y in hand.points]
    for a, b in BONES:
        cv2.line(view, dots[a], dots[b], GREY, 2, cv2.LINE_AA)
    for name, (_, _, tip) in FINGERS.items():
        cv2.circle(view, dots[tip], 9, ORANGE if hand.bend[name] > BENT else GREEN, -1, cv2.LINE_AA)
    cv2.circle(view, dots[THUMB_TIP], 9, GREEN, -1, cv2.LINE_AA)
    if steers:
        cv2.line(view, dots[THUMB_TIP], dots[INDEX_TIP], ORANGE, 7, cv2.LINE_AA)


def movement(move):
    """Says in words how far the arm should go."""
    x, y, z = (round(100 * v) for v in move)
    return '   '.join((f'{"right" if y >= 0 else "left"} {abs(y)}',
                       f'{"up" if z >= 0 else "down"} {abs(z)}',
                       f'{"forward" if x >= 0 else "back"} {abs(x)} cm'))


def draw(frame, hands, reader, link, move, message, message_color, now):
    """The whole window: the picture with the hands, and the list of gestures below."""
    height = frame.shape[0] * WIDTH // frame.shape[1]
    view = np.full((height + PANEL, WIDTH, 3), 32, np.uint8)
    picture = view[:height]
    cv2.resize(frame, (WIDTH, height), dst=picture)
    for hand in hands:
        draw_hand(picture, hand, reader.steering and hand is reader.hand)

    if link.connected:
        arm = link.status.get('arm', '?').replace('_', ' ')
        text(view, f'Arm: {arm}   Gripper: {link.status.get("gripper", "?")}', (16, 34), size=0.8)
    else:
        text(view, 'Arm not connected. Run Start Arm.bat', (16, 34), RED, 0.8)
    if message:
        text(view, message, (16, 84), message_color, 1.2)

    coming = reader.progress(now)
    if reader.steering:
        hint = f'Steering: {movement(move)}'
    elif coming:
        hint = f'{NAMES[coming[0]].capitalize()}: keep holding'
        cv2.rectangle(view, (0, height - 8), (int(WIDTH * coming[1]), height), GREEN, -1)
    elif not hands:
        hint = ('Very dark picture. Is the camera cover open?' if frame.mean() < 20
                else 'Show your hand to the camera')
    elif not reader.ready:
        hint = 'Thumbs up to make the robot ready'
    else:
        hint = ''
    text(view, hint, (16, height - 24), size=0.8)

    text(view, 'ROBOT READY' if reader.ready else 'NOT READY', (16, height + 30),
         GREEN if reader.ready else RED, 0.7)
    text(view, 'Space: stop   Q: quit', (WIDTH - 240, height + 30), GREY, 0.6)
    for x, rows in ((16, ONE_HAND), (430, BOTH_HANDS)):
        for i, (pose, words) in enumerate(rows):
            shown = pose == reader.pose or (pose == 'pinch' and reader.steering)
            works = reader.ready or pose in ('thumb', 'fist')
            text(view, words, (x, height + 62 + 27 * i),
                 ORANGE if shown else WHITE if works else (110, 110, 110), 0.65)
    return view


def place_window():
    """Opens the window on the right half of the screen. It can be moved, resized and minimised."""
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    try:
        width, height = (ctypes.windll.user32.GetSystemMetrics(i) for i in (0, 1))
    except AttributeError:  # not Windows
        return
    cv2.resizeWindow(WINDOW, width // 2 - 20, height - 120)
    cv2.moveWindow(WINDOW, width // 2, 0)


def window_open():
    try:
        return cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) >= 1
    except cv2.error:
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=0, help='camera number, if you have several')
    parser.add_argument('--numbers', action='store_true',
                        help='print the finger angles, to see why a gesture is not recognised')
    args = parser.parse_args()
    only = socket.socket()
    try:
        only.bind(('127.0.0.1', ONE_AT_A_TIME))
    except OSError:
        sys.exit('Finger control is already open.')
    if not MODEL.exists():
        sys.exit('The hand model is missing. Run setup.ps1 first.')
    print('Opening the camera...')
    camera = open_camera(args.camera)
    if camera is None:
        sys.exit('Cannot use the camera. Close other apps that use it, and check '
                 'Windows Settings > Privacy & security > Camera.')
    link, reader, steering = ArmLink(), GestureReader(), HandSteering()
    message, message_color, message_until = '', WHITE, 0.0
    began, last_ms, misses, printed = time.monotonic(), -1, 0, 0.0
    move = (0.0, 0.0, 0.0)
    place_window()
    try:
        with make_tracker() as tracker:
            while True:
                good, frame = camera.read()
                now = time.monotonic()
                if not good:
                    misses += 1
                    if misses > 30:
                        sys.exit('The camera stopped sending pictures.')
                    time.sleep(0.03)
                    continue
                misses = 0
                last_ms = max(last_ms + 1, int((now - began) * 1000))
                frame = cv2.flip(frame, 1)  # like a mirror
                hands = track(tracker, frame, last_ms)
                command = reader.update(hands, now)

                # Look for the window's X before drawing again, as drawing would open a new window
                key = cv2.waitKey(1) & 0xFF
                if key in (ord('q'), 27) or not window_open():
                    break
                if key == ord(' '):
                    command = 'stop'
                if command:
                    # Ready only matters here, the arm need not know
                    sent = command == 'ready' or link.send(command)
                    message = NAMES[command] if sent else f'{NAMES[command]}: not sent'
                    message_color = GREEN if sent else RED
                    message_until = now + 1.5
                    print(message, flush=True)
                    if command == 'steer':
                        steering.start()
                if reader.steering and reader.hand in hands:
                    height, width = frame.shape[:2]
                    spot = hand_position(reader.hand.points, reader.hand.solid, width, height)
                    move = steering.offset(spot, width, now)
                    link.send('offset {:.4f} {:.4f} {:.4f}'.format(*move))
                if args.numbers and hands and (command or now - printed > 0.2):
                    printed = now
                    for hand in hands:
                        print(f'{now - began:6.1f} s', *(f'{k} {v:4.0f}' for k, v in hand.bend.items()),
                              f'thumb {hand.rise:5.2f} pinch {hand.gap:.2f} {reader.pose}',
                              movement(move) if reader.steering else '', command or '', flush=True)
                cv2.imshow(WINDOW, draw(frame, hands, reader, link, move,
                                        message if now < message_until else '', message_color, now))
    except KeyboardInterrupt:
        pass
    finally:
        if reader.steering:
            link.send('release')
        camera.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
