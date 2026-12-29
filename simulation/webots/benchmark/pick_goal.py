"""Select and confirm a floor position in the live Webots viewport."""
import math
from pathlib import Path
import tempfile
import time

from PIL import Image

CENTER = (7.5, 7.5)
CAMERA_Z = 26.
CAMERA_FOV = 1.11
TOP_ROTATION = [-.577350269, .577350269, .577350269, 2.094395102]
TOP_VIEW = (*CENTER, CAMERA_Z), TOP_ROTATION, CAMERA_FOV
HIDDEN = [-20., -20., .012]
CONFIRM_RADIUS = .22


def project_floor(u, v, aspect, view=TOP_VIEW):
    """Intersect the Webots perspective camera ray with the map floor."""
    origin, rotation, fov = view
    ax, ay, az, angle = rotation
    span = 2. * math.tan(fov / 2.)
    x, y, z = (1., (.5-u) * span * min(1., aspect), (.5-v) * span / max(1., aspect))
    cosine, sine = math.cos(angle), math.sin(angle)
    along = (ax*x + ay*y + az*z) * (1. - cosine)
    ray_x = x*cosine + (ay*z - az*y)*sine + ax*along
    ray_y = y*cosine + (az*x - ax*z)*sine + ay*along
    ray_z = z*cosine + (ax*y - ay*x)*sine + az*along
    if ray_z >= -1.e-6:
        return None
    scale = -origin[2] / ray_z
    return [origin[0] + scale*ray_x, origin[1] + scale*ray_y]


class MapPicker:
    def __init__(self, robot, step, map_origin=(0., 0.), map_size=(15., 15.)):
        self.robot = robot
        self.mouse = robot.getMouse()
        self.keys = robot.getKeyboard()
        self.step = step
        self.keys.enable(step)
        self.camera = robot.getFromDef('FOLLOW_VIEW')
        self.camera_position = self.camera.getField('position')
        self.camera_rotation = self.camera.getField('orientation')
        self.camera_fov = self.camera.getField('fieldOfView')
        self.map_origin = map_origin
        self.map_size = map_size
        self.top_pose = (self.camera_position.getSFVec3f(), self.camera_rotation.getSFRotation(),
                         self.camera_fov.getSFFloat())
        self.target_pin = robot.getFromDef('SELECTED_GOAL').getField('translation')
        self.car_pin = robot.getFromDef('CAR_INDICATOR').getField('translation')
        self.cursor_pin = robot.getFromDef('PICK_CURSOR').getField('translation')
        self.previous = set()
        self.pressed = False
        self.pointer_uv = None
        self.pending_click = None
        self.clicked_point = None
        self.keyboard_point = None
        self.point = None
        self.busy = False
        self.cursor_position = HIDDEN
        self.aspect = None
        self.capture_at = 0.
        self.last_label = None
        self.capture_dir = tempfile.TemporaryDirectory(prefix='roscar-pick-')
        self.capture_file = Path(self.capture_dir.name) / 'viewport.jpg'
        self.top_view()
        self.mouse.enable(self.step)

    def top_view(self):
        position, rotation, fov = self.top_pose
        self.camera_position.setSFVec3f(position)
        self.camera_rotation.setSFRotation(rotation)
        self.camera_fov.setSFFloat(fov)
        self.view = self.top_pose
        self.view_at = 0.
        self.aspect = None
        self.capture_at = 0.
        self.capture_file.unlink(missing_ok=True)
        self.clear_selection()

    def clear_selection(self):
        self.pointer_uv = None
        self.pending_click = None
        self.clicked_point = None
        self.keyboard_point = None
        self.point = None
        self.show_cursor(HIDDEN)

    def show_cursor(self, position):
        if position != self.cursor_position:
            self.cursor_pin.setSFVec3f(position)
            self.cursor_position = position

    def refresh_aspect(self):
        if self.aspect is None and self.capture_file.is_file():
            try:
                with Image.open(self.capture_file) as image:
                    width, height = image.size
                self.aspect = width / height
                self.capture_file.unlink()
                print(f'Webots map view calibrated ({width} x {height})', flush=True)
            except (OSError, ZeroDivisionError):
                pass
        if self.aspect is None and time.monotonic() >= self.capture_at:
            self.robot.exportImage(str(self.capture_file), 50)
            self.capture_at = time.monotonic() + .4

    def floor_point(self, uv):
        if self.aspect is None or uv is None:
            return None
        point = project_floor(*uv, self.aspect, self.view)
        if point is None:
            return None
        inside = all(origin <= value < origin + size
                     for value, origin, size in zip(point, self.map_origin, self.map_size))
        return point if inside else None

    def confirm(self, point):
        self.clear_selection()
        print(f'Webots confirmed goal ({point[0]:.3f}, {point[1]:.3f})', flush=True)
        return point, False

    def poll(self, car_x, car_y):
        pressed = set()
        while (key := self.keys.getKey()) >= 0:
            pressed.add(key & self.keys.KEY)
        new = pressed - self.previous
        self.previous = pressed
        # Webots also exposes Qt's Escape key with its high bits masked out.
        if new & {0, 27, ord('C'), ord('c')}:
            self.clear_selection()
            print('Webots navigation cancel requested', flush=True)
            return None, True
        if ord('R') in new or ord('r') in new:
            self.top_view()
        mouse = self.mouse.getState()
        click = mouse.left and not self.pressed
        self.pressed = mouse.left
        if self.busy:
            return None, False

        self.refresh_aspect()
        if click or time.monotonic() >= self.view_at:
            view = (self.camera_position.getSFVec3f(), self.camera_rotation.getSFRotation(),
                    self.camera_fov.getSFFloat())
            if view != self.view:
                self.clicked_point = None
            self.view = view
            self.view_at = time.monotonic() + .15
        uv = mouse.u, mouse.v
        valid_uv = all(0. <= coordinate <= 1. for coordinate in uv) and uv != (0., 0.)
        if valid_uv:
            if click or uv != self.pointer_uv:
                self.keyboard_point = None
            self.pointer_uv = uv
            if click:
                self.pending_click = uv
        else:
            self.pointer_uv = None

        self.point = self.keyboard_point or self.floor_point(self.pointer_uv)
        if self.pending_click is not None and self.aspect is not None:
            clicked = self.floor_point(self.pending_click)
            self.pending_click = None
            if clicked is None:
                self.clicked_point = None
            elif self.clicked_point is not None and math.dist(clicked, self.clicked_point) <= CONFIRM_RADIUS:
                return self.confirm(clicked)
            else:
                self.clicked_point = clicked
                print(f'Webots goal candidate ({clicked[0]:.3f}, {clicked[1]:.3f})', flush=True)

        dx = .25 * ((self.keys.RIGHT in new) - (self.keys.LEFT in new))
        dy = .25 * ((self.keys.UP in new) - (self.keys.DOWN in new))
        if dx or dy:
            x, y = self.point or (car_x, car_y)
            self.keyboard_point = self.point = [x + dx, y + dy]

        # Qt Return and keypad Enter may arrive as their masked key codes 4/5.
        if new & {4, 5, 10, 13, ord('S'), ord('s')}:
            if self.point is not None:
                return self.confirm(self.point)
        self.show_cursor([*self.point, .018] if self.point is not None else HIDDEN)
        return None, False

    def update(self, status, target, car_x, car_y, state):
        self.target_pin.setSFVec3f([*target, .013] if target is not None else HIDDEN)
        self.car_pin.setSFVec3f([car_x, car_y, .009])
        busy = state != 0
        if busy and not self.busy:
            self.clear_selection()
        self.busy = busy
        if not busy and self.point is not None:
            x, y = self.point
            near_click = self.clicked_point is not None and math.dist(self.point, self.clicked_point) <= CONFIRM_RADIUS
            action = 'Click again to drive' if near_click else 'Click to select'
            label = f'({x:.2f}, {y:.2f}) m  {action}'
        else:
            label = status
        if label != self.last_label:
            self.last_label = label
            self.robot.setLabel(0, label, .026, .032, .050, 0x193343, 0., 'Arial')
            self.robot.setLabel(1, 'Click twice at the same spot to drive   C: Stop / cancel   R: Full map',
                                .026, .089, .036, 0x193343, 0., 'Arial')
