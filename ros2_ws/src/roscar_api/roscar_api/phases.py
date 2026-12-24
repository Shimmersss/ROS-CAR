"""Brief transition announcements. Selection and motion remain independent."""
import subprocess
import time

OWNER_TEXT = {
    'ready': '等待主人认领', 'claimed': '已认领主人', 'lost': '主人丢失，等待返回',
    'returned': '主人已返回', 'expired': '主人未返回，可重新认领', 'released': '已解除认领',
}

FALL_TEXT = {1: '疑似跌倒，请查看', 2: '检测到跌倒，请查看'}


class FallTransitions:
    """Alert on rising aggregate stages; invalid frames/ID changes cannot re-arm speech."""
    def __init__(self, recovery_s=2.):
        self.stage = 0
        self.clear_since = None
        self.recovery_s = recovery_s

    def update(self, valid, stage, now=None):
        now = time.monotonic() if now is None else now
        if not valid or stage not in (0, 1, 2):
            self.clear_since = None
            return None
        if stage == 0:
            if self.clear_since is None:
                self.clear_since = now
            if now-self.clear_since >= self.recovery_s:
                self.stage = 0
            return None
        self.clear_since = None
        if stage > self.stage:
            self.stage = stage
            return FALL_TEXT[stage]
        return None


class PhaseTransitions:
    def __init__(self, owner_loss_delay_s=.5):
        self.owner_key = None
        self.control_key = None
        self.follow_started = False
        self.owner_loss_delay_s = owner_loss_delay_s
        self.owner_lost_at = None
        self.owner_loss_reported = False

    def owner(self, state, event, sequence, now=None):
        now = time.monotonic() if now is None else now
        key = state, event, sequence
        if state == 'LOST' and event == 'lost':
            if key != self.owner_key:
                self.owner_key = key
                self.owner_lost_at = now
            if (not self.owner_loss_reported and self.owner_lost_at is not None
                    and now-self.owner_lost_at >= self.owner_loss_delay_s):
                self.owner_loss_reported = True
                return OWNER_TEXT[event]
            return None
        if key == self.owner_key:
            return None
        self.owner_key = key
        self.owner_lost_at = None
        report_return = self.owner_loss_reported
        self.owner_loss_reported = False
        if event == 'returned' and not report_return:
            return None
        return OWNER_TEXT.get(event)

    def control(self, state):
        key = state.get('command_mode'), state.get('authority_state')
        if key == self.control_key:
            return None
        previous, self.control_key = self.control_key, key
        mode, authority = key
        if authority == 'ESTOP':
            self.follow_started = False
            return '已紧急制动'
        reset = {'estop_reset_disarmed': '急停已解除', 'fault_reset_disarmed': '故障已复位'}
        if authority == 'DISARMED' and state.get('authority_reason') in reset:
            self.follow_started = False
            return reset[state['authority_reason']]
        if authority == 'FAULT':
            if not str(state.get('last_fault', '')).startswith('target_'):
                return '跟随暂停，请检查' if mode == 'FOLLOW' else None
            return None  # Owner loss already has a single announcement.
        if mode == 'FOLLOW' and authority == 'ARMED_FOLLOW' and not self.follow_started:
            self.follow_started = True
            return '开始跟随'
        if mode == 'IDLE':
            # A fresh camera guard starts in FOLLOW/DISARMED; only a follow that was armed pauses.
            started, self.follow_started = self.follow_started, False
            if previous and previous[0] == 'FOLLOW' and started:
                return '跟随已暂停'
        return None


# On-demand runtime (/robot/state). The guard-driven control announcements above keep
# FOLLOW start/pause and ESTOP; these cover navigation, gamepad takeover and failed switches.
RUNTIME_MODULE = {'NAVIGATION': 'NAVIGATION', 'FOLLOW': 'PERCEPTION'}
RUNTIME_LOADING = {'NAVIGATION': '正在加载导航，请稍候', 'FOLLOW': '正在加载跟随，请稍候'}
RUNTIME_READY = {'NAVIGATION': '导航已就绪', 'ROS_CONTROL': '手柄已接管'}
RUNTIME_FAILED = {'NAVIGATION': '导航启动失败', 'FOLLOW': '跟随启动失败', 'ROS_CONTROL': '手柄接管失败'}
RUNTIME_STOP_AFTER = ('NAVIGATION', 'ROS_CONTROL')


def failure_reason(detail, estop=False):
    detail = str(detail).lower()
    if 'obstacle_in_stopping_envelope' in detail:
        return '周围太近，请移到空旷处'
    if 'explicit reset required' in detail:  # guard latched in ESTOP or FAULT
        return '请先解除急停' if estop else '请先复位故障'
    if 'estop' in detail:
        return '请先解除急停'
    if 'owner_claim' in detail:
        return '请站到车正前方'
    if 'module' in detail or 'adapter' in detail:
        return '模块没有启动'
    if 'guard' in detail:
        return '运动保护异常'
    return '请检查'


def map_save_text(result):
    """Outcome of a gamepad map save (/gamepad/map_save)."""
    if result.get('ok') is True:
        return '地图已保存'
    if result.get('message') == 'unavailable':
        return '没有在建图，无法保存'
    return '地图保存失败'


def _robot_stopping():
    # BindsTo + After stops the guard before the core receives SIGTERM.
    # ActiveState can still be active while the core's stop job is waiting.
    unit = 'roscar-robot.service'
    try:
        jobs = subprocess.run(
            ['systemctl', '--user', 'list-jobs', '--no-legend', '--no-pager', '--plain', unit],
            capture_output=True, text=True, timeout=.5, check=True)
    except (OSError, subprocess.SubprocessError, UnicodeError):
        return False
    for line in jobs.stdout.splitlines():
        fields = line.split()
        if (len(fields) >= 4 and fields[1] == unit and fields[2] in ('stop', 'restart')
                and fields[3] in ('waiting', 'running')):
            return True
    return False


class RuntimeTransitions:
    """One announcement per runtime switch outcome; observation only, never motion."""
    def __init__(self):
        self.key = None
        self.generation = None
        self.target = None    # mode started (STARTING) in the current generation
        self.active = None    # last mode that reached ACTIVE
        self.reported = False

    def update(self, state, *, estop=False):
        mode, phase = state.get('mode'), state.get('phase')
        detail, generation = str(state.get('detail') or ''), state.get('generation')
        key = generation, mode, phase, detail
        if key == self.key:
            return None
        self.key = key
        if generation != self.generation:
            self.generation, self.target, self.reported = generation, None, False
        if phase == 'ERROR':
            self.active = None
            if self.reported:
                return None
            self.reported = True
            if detail == 'guard_lost_or_conflict' and _robot_stopping():
                return None
            return '运动保护异常，已停车，请检查'
        if phase == 'MAPPING':
            self.active = None
            return '正在启动新建图，请保持小车静止'
        if phase == 'IDLE' and detail.startswith('mapping_') and not estop:
            self.active = None
            return '建图已就绪，等待手柄接管' if detail == 'mapping_ok' else '建图启动失败'
        if phase == 'RELOCALIZING':
            self.active = None
            return '正在重新定位，请保持小车静止'
        if phase == 'IDLE' and detail.startswith('relocalization_') and not estop:
            self.active = None
            if detail == 'relocalization_required':
                return '还没有定位，请先在网页上指定位置'
            return ('定位成功，等待导航授权' if detail == 'relocalization_ok'
                    else '定位失败，请检查地图和小车位置')
        if phase == 'STARTING':
            if self.target == mode:
                return None
            self.target = mode
            if mode in RUNTIME_MODULE and state.get('module') != RUNTIME_MODULE[mode]:
                return RUNTIME_LOADING[mode]
            return None
        if phase == 'ACTIVE':
            if self.reported:
                return None
            self.reported = True
            self.active = mode
            return RUNTIME_READY.get(mode)
        if phase != 'IDLE' or mode != 'IDLE':
            return None
        if self.target is not None:
            # A failed start is cleaned up to IDLE first; the reason lands in detail just after.
            if self.reported or not detail or self.target not in RUNTIME_FAILED:
                return None
            self.reported = True
            self.active = None
            return RUNTIME_FAILED[self.target] + '，' + failure_reason(detail, estop)
        previous, self.active = self.active, None
        if previous in RUNTIME_STOP_AFTER and not estop:
            return '已停车'
        return None
