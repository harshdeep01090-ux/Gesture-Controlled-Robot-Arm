"""Turns hand positions into commands. No camera or ROS here, so it is easy to change and test.

Thumbs up makes the robot ready. Until then only the fist works.
One hand:
  closed fist               ->  stop    (always works)
  thumbs up                 ->  ready   (gestures count from now on)
  open palm                 ->  home
  only index finger up      ->  save_a  (this spot becomes A)
  index and middle up       ->  save_b  (this spot becomes B)
  pinch thumb and index     ->  steer   (the arm follows the hand), let go -> release
Both hands, showing the same:
  open palms                ->  task    (fetch the block and carry it by itself)
  index fingers up          ->  open    (gripper)
  index and middle up       ->  close   (gripper)
Each gesture is held for a moment and gives its command once.
"""
import numpy as np

# MediaPipe's point numbers: knuckle, middle joint, fingertip
FINGERS = {'index': (5, 6, 8), 'middle': (9, 10, 12), 'ring': (13, 14, 16), 'pinky': (17, 18, 20)}
WRIST, THUMB_TIP, INDEX_TIP, MIDDLE_KNUCKLE = 0, 4, 8, 9

BENT = 70        # degrees: a finger counts as bent above this
PINKY_BENT = 50  # degrees: the pinky often bends less
STRAIGHT = 50    # degrees: a finger counts as up below this
FLAT = 46        # degrees: every finger of one open palm
STILL_FLAT = 48  # degrees: an open palm stays open below this, so that it does not flicker
RESTING = 62     # degrees: every finger of a resting hand. Both hands like this count as open
THUMB_UP = 0.30      # thumb tip above the rest of the hand, in palm lengths: up above this
THUMB_DOWN = 0.15    # and no longer up below this
PINCH = 0.30         # thumb tip to index fingertip, in palm lengths: a pinch below this
PINCH_END = 0.50     # and over above this
CURLED = 130     # degrees: an index finger bent this far is curled in, not pinching
LOOSE = 118      # degrees: in a pinch, middle and ring finger are bent less than this
LOOSE_END = 132  # and more than this ends the pinch
GRACE = 0.2      # seconds a pose may be lost without starting again
GRACE_PINCH = 0.3

# What each pose does and how many seconds to hold it
POSES = {
    'fist': ('stop', 0.15), 'thumb': ('ready', 0.5), 'pinch': ('steer', 0.15),
    'open': ('home', 1.0), 'index': ('save_a', 1.0), 'two': ('save_b', 1.0),
    'both open': ('task', 0.8), 'both index': ('open', 0.6), 'both two': ('close', 0.6)}
HOLD_OPEN_AFTER_PINCH = 2.5  # the hand opens to let go, which should not send the arm home


class Hand:
    """One hand. solid: its 21 points in metres. points: the same in the picture, 0 to 1."""

    def __init__(self, solid, points):
        self.solid, self.points = np.asarray(solid, dtype=float), np.asarray(points, dtype=float)
        self.bend = bends(self.solid)
        self.rise = thumb_rise(self.solid)
        self.gap = pinch_gap(self.solid)
        self.place = self.points[[0, 5, 9, 13, 17]].mean(axis=0)
        self.size = float(np.linalg.norm(self.points[MIDDLE_KNUCKLE] - self.points[WRIST]))


def bends(points):
    """How far each finger is bent, in degrees: 0 is in line with the palm. points: 21 x 3."""
    points = np.asarray(points, dtype=float)
    result = {}
    for name, (knuckle, middle, tip) in FINGERS.items():
        palm = points[knuckle] - points[WRIST]
        finger = points[tip] - points[middle]
        size = np.linalg.norm(palm) * np.linalg.norm(finger)
        cosine = palm @ finger / size if size > 0 else 1.0
        result[name] = float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))
    return result


def thumb_rise(points):
    """How far the thumb tip is above all finger points, in palm lengths. Negative is below."""
    points = np.asarray(points, dtype=float)
    palm = np.linalg.norm(points[MIDDLE_KNUCKLE] - points[WRIST])
    # MediaPipe's y axis points down, so the highest point has the smallest y
    return float((points[5:, 1].min() - points[THUMB_TIP, 1]) / palm) if palm > 0 else 0.0


def pinch_gap(points):
    """Distance from the thumb tip to the index fingertip, in palm lengths."""
    points = np.asarray(points, dtype=float)
    palm = np.linalg.norm(points[MIDDLE_KNUCKLE] - points[WRIST])
    return float(np.linalg.norm(points[THUMB_TIP] - points[INDEX_TIP]) / palm) if palm > 0 else 1.0


def pose_of(hand, was=None):
    """Names one hand's pose: pinch, thumb, fist, open, loose, index, two, or None."""
    bend = hand.bend
    others = max(bend['middle'], bend['ring'])
    if (hand.gap < PINCH_END and others < LOOSE_END if was == 'pinch' else
            hand.gap < PINCH and others < LOOSE and STRAIGHT < bend['index'] < CURLED):
        return 'pinch'
    if bend['index'] > BENT and bend['middle'] > BENT and bend['ring'] > BENT:
        # Two limits, so that a thumb near the limit does not flicker between ready and stop
        return 'thumb' if hand.rise > (THUMB_DOWN if was == 'thumb' else THUMB_UP) else 'fist'
    if max(bend.values()) < RESTING:
        flat = STILL_FLAT if was == 'open' else FLAT
        return 'open' if max(bend.values()) < flat else 'loose'
    if bend['index'] < STRAIGHT and bend['ring'] > BENT and bend['pinky'] > PINKY_BENT:
        if bend['middle'] > BENT:
            return 'index'
        if bend['middle'] < STRAIGHT:
            return 'two'
    return None


def separate(hands):
    """Drops a second hand that is really the first one, found twice."""
    if len(hands) == 2:
        apart = np.linalg.norm(hands[0].place - hands[1].place)
        if apart < 0.8 * max(hands[0].size, hands[1].size):
            return hands[:1]
    return hands


class GestureReader:
    """Gives each command once per gesture."""

    def __init__(self):
        self.ready = False
        self.pose = None
        self.since = self.seen = 0.0
        self.given = False       # True once the pose now shown has given its command
        self.steering = False
        self.hand = None         # the hand that steers
        self.after_pinch = False

    def read(self, hands):
        if self.steering:
            # A second hand in the picture must not take over
            near = min(hands, key=lambda h: np.linalg.norm(h.place - self.hand.place), default=None)
            if near is None:
                return None
            self.hand = near
            return pose_of(near, 'pinch')
        poses = [pose_of(h, self.pose) for h in hands]
        if 'fist' in poses:
            return 'fist'
        if len(poses) == 2:
            poses = ['open' if p == 'loose' else p for p in poses]
            same = poses[0] if poses[0] == poses[1] else None
            return f'both {same}' if same in ('open', 'index', 'two') else None
        return poses[0] if poses and poses[0] != 'loose' else None

    def hold(self):
        """Seconds the pose must last."""
        if self.pose == 'open' and self.after_pinch:
            return HOLD_OPEN_AFTER_PINCH
        return POSES[self.pose][1]

    def progress(self, now):
        """The command that is coming and how far it is, 0 to 1. None if there is none."""
        if self.pose is None or self.given or self.steering or self.pose in ('fist', 'pinch'):
            return None
        if self.ready == (self.pose == 'thumb'):
            return None
        return POSES[self.pose][0], min((now - self.since) / self.hold(), 1.0)

    def update(self, hands, now):
        """hands: the Hands in this picture. now: seconds. Returns a command or None."""
        pose = self.read(hands)
        if self.steering:
            if pose == 'pinch':
                self.seen = now
            elif now - self.seen > GRACE_PINCH:
                self.steering, self.pose, self.after_pinch = False, None, True
                return 'release'
            return None
        if pose == self.pose:
            self.seen = now
        elif pose == 'fist' or self.pose is None or now - self.seen > GRACE:
            self.pose, self.since, self.seen, self.given = pose, now, now, False
        if self.pose is None or self.pose != pose or self.given or now - self.since < self.hold():
            return None
        if not self.ready and self.pose not in ('thumb', 'fist'):
            return None
        self.given = True
        if self.pose == 'thumb':
            if self.ready:
                return None
            self.ready = True
        if self.pose == 'pinch':
            self.steering, self.hand = True, hands[0]
        else:
            self.after_pinch = False
        return POSES[self.pose][0]
