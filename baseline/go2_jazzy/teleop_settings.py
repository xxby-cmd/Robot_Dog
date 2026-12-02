"""Finite, user-selected walking speeds without application range limits."""
import json
import math
from pathlib import Path

DEFAULTS = {'forward': 0.15, 'reverse': 0.12, 'turn': 0.25}
CONFIG = Path.home() / '.config' / 'robotdog' / 'teleop.json'
ASSIST_CONFIG = CONFIG.with_name('straight-assist.json')
DEMO_SPEEDS = {'forward': 0.12, 'reverse': 0.10, 'turn': 0.25}


def load_assist(path=ASSIST_CONFIG):
    path = Path(path)
    if not path.exists():
        return True
    value = json.loads(path.read_text(encoding='utf-8'))['enabled']
    if not isinstance(value, bool):
        raise ValueError('方向保持开关无效')
    return value


def save_assist(enabled, path=ASSIST_CONFIG):
    if not isinstance(enabled, bool):
        raise ValueError('方向保持开关无效')
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = path.with_name(path.name + '.new')
    stage.write_text(json.dumps({'enabled': enabled}), encoding='utf-8')
    stage.replace(path)


class StraightAssist:
    """Feedback correction for manual straight lines, never for Nav2 paths."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.origin = None
        self.direction = 0
        self.blocked = False
        self.state = 'idle'

    def apply(self, vector, pose, enabled=True, max_turn=.25):
        # Explicit steering and non-planar commands retain the exact user input.
        straight = (vector[0] != 0 and all(v == 0 for v in vector[1:]))
        if not enabled or not straight:
            self.reset()
            return vector
        direction = 1 if vector[0] > 0 else -1
        if self.direction and self.direction != direction:
            self.reset()
        if pose is None or not all(math.isfinite(v) for v in pose):
            # Pure walking may have no odometry. Preserve that original mode;
            # after a feedback-guided line loses odometry, require release.
            if self.origin is None and not self.blocked:
                self.state = 'unavailable'
                return vector
            self.blocked = True
        if self.blocked:
            self.state = 'feedback_lost'
            return (0.,) * 6
        if self.origin is None:
            self.origin = tuple(pose)
            self.direction = direction
        x, y, heading = self.origin
        error = math.atan2(math.sin(heading-pose[2]), math.cos(heading-pose[2]))
        lateral = -math.sin(heading)*(pose[0]-x) + math.cos(heading)*(pose[1]-y)
        correction = 1.5*error - .8*direction*lateral
        correction = max(-max_turn, min(max_turn, correction))
        self.state = 'active'
        return (vector[0], 0., 0., 0., 0., correction)


def validate(values):
    result = {}
    for key in DEFAULTS:
        value = values[key]
        if isinstance(value, bool):
            raise ValueError('速度必须是数字')
        value = float(value)
        if not math.isfinite(value):
            raise ValueError('速度必须是有限数字')
        result[key] = value
    return result


def load(path=CONFIG):
    path = Path(path)
    if not path.exists():
        return dict(DEFAULTS)
    return validate(json.loads(path.read_text(encoding='utf-8')))


def save(values, path=CONFIG):
    values = validate(values)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = path.with_name(path.name + '.new')
    stage.write_text(json.dumps(values, indent=2), encoding='utf-8')
    stage.replace(path)
    return values


def command(action, values):
    if action == 'forward':
        return values['forward'], 0.0
    if action == 'reverse':
        return -values['reverse'], 0.0
    if action == 'left':
        return 0.0, values['turn']
    if action == 'right':
        return 0.0, -values['turn']
    raise ValueError('Unknown walking action')
