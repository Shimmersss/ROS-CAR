'use strict';
const $ = (id) => document.getElementById(id),
  all = (s) => [...document.querySelectorAll(s)];
const icon = (name) => '<svg><use href="/icons.svg#' + name + '"/></svg>';
all('[data-i]').forEach((e) => (e.outerHTML = icon(e.dataset.i)));
const text = (id, t) => {
  if ($(id).textContent !== String(t)) $(id).textContent = t;
};
const num = (v, n = 2) => (Number.isFinite(v) ? v.toFixed(n) : '—');
const now = () => new Date().toLocaleTimeString('zh-CN', { hour12: false });
const col = { teal: '#4ae1c4', blue: '#67adff', orange: '#ffb960', red: '#ff8276', muted: '#859ab7' };
const layers = [
  ['grid', '坐标网格', '#647a95'],
  ['origin', '地图原点', '#a7b9d1'],
  ['/global_costmap/costmap', '全局代价地图', '#ffc769'],
  ['/local_costmap/costmap', '局部代价地图', '#f97d6b'],
  ['/scan', '实时雷达', '#63d9ed'],
  ['/plan', '全局路径', col.blue],
  ['/received_global_plan', '控制器收到的路径', '#f18de2'],
  ['/transformed_global_plan', '转换后的参考路径', '#9caeff'],
  ['/local_plan', '局部规划路径', col.teal],
  ['/lookahead_collision_arc', '碰撞检查弧线', col.orange],
  ['trail', '实际行驶轨迹', '#b399fc'],
  ['places', '常用地点', '#ffc868'],
];
const navigationLayers = new Set(
  layers.map((l) => l[0]).filter((k) => !k.startsWith('/global') && k !== '/received_global_plan'),
);
const mappingLayers = new Set([...navigationLayers].filter(k => !k.includes('costmap') && k !== 'origin'));
let enabled = navigationLayers;
function selectLayers(mapping) {
  const next = mapping ? mappingLayers : navigationLayers;
  if (enabled === next) return;
  enabled = next;
  for (const input of all('#layerbox input')) input.checked = enabled.has(layers[input.value][0]);
}
const scene = $('scene'),
  graph = $('graph');
let state = { data: {}, grids: {} },
  grids = {},
  map = null,
  mode = 'pan',
  follow = false,
  autoFit = true;
let localView = false,
  preferMap = false;
let cx = 0,
  cy = 0,
  z = 30,
  width = 0,
  height = 0,
  drag = null,
  mouse = null,
  points = [],
  places = [],
  samples = [],
  records = [],
  last = {},
  stamp = 0,
  graphX;
const lines = [
  ['/navigation/cmd_vel_raw', '规划请求', col.orange],
  ['/cmd_vel', '最终指令', col.blue],
  ['/odom', '实测', col.teal],
];
const reasons = {
  idle: '待机',
  operator_stop: '操作员停车',
  operator_cancel: '已取消导航',
  goal_reached: '已到达目标',
  goal_received: '已接收目标',
  waiting_for_goal: '等待选点',
  waiting_for_clear_path: '路径被阻挡，等待重规划',
  backing_off: '车身贴近障碍，正在慢慢退开',
  no_room_to_back_off: '车身贴近障碍但退不开，请清开周围或手动挪车',
  waiting_for_inputs: '数据晚到，恢复后自动继续',
  lio_pose_jump: '雷达定位跑偏',
  lio_nonplanar_pose: '雷达定位的高度或倾角异常',
  localization_jumped: '定位位置跳变，请重新定位',
  navigating: '正在导航',
  goal_retry: '重新规划中',
  goal_failed: '目标执行失败',
  goal_rejected: '目标被拒绝',
  request_timestamp: '速度指令时间戳异常',
  obstacle_in_stopping_envelope: '障碍进入制动范围',
  scan_stale: '雷达数据过期',
  stale_scan: '雷达数据过期',
  localization_lost: '定位丢失',
  relocalization_ok: '定位成功，等待导航授权',
  relocalization_required: '尚未定位成功，请先重新定位',
  relocalizing_from_last_pose: '正在从上次的位置自动定位，请保持静止。成功后核对车位，再授权一次',
  guard_reset_required: '请先复位故障或急停（LB+A）',
  not_in_navigation: '当前模式不能定位，请先停车',
  relocalization_in_progress: '正在重新定位，请稍候',
  operator_pose_not_received: '车端未收到指定位置，未开始定位，请重试',
  registration_not_confirmed: '点云配准没有确认该位置，请核对位置和朝向',
  navigation_not_ready: '导航模块启动超时，请重试',
  localization_inputs_missing: '缺少雷达或里程计数据',
  global_search_timeout: '定位超时',
  global_match_failed: '定位程序异常退出，请查看车端日志',
  ambiguous_global_match: '有多处相似位置，请用「定位」指定位置',
  weak_global_match: '与地图匹配不足，请用「定位」指定位置',
  vehicle_or_authority_changed: '定位期间车辆移动或状态改变',
  stationary_disarmed_required: '车辆未保持静止且未授权',
  not_stationary: '车辆未保持静止且未授权',
  module_exited: '导航模块已退出',
  cancelled_by_stop_request: '被停车指令中断',
  cancelled_by_estop: '被急停中断',
  cancelled_by_voice_stop: '被语音停车中断',
  cancelled_by_control_stopped: '被运动保护停车中断',
  cancelled_by_module_exited: '导航模块已退出，定位中断',
  cancelled_by_guard_lost_or_conflict: '运动保护异常，定位中断',
  ok: '正常',
  ready: '就绪',
};
function translate(s) {
  return reasons[s] || reasons[s?.split(':')[0]] || s || '等待数据';
}
const modes = {
  IDLE: '待机',
  NAVIGATION: '导航',
  FOLLOW: '跟随',
  ROS_CONTROL: '手动控制',
  PERCEPTION: '感知',
  RELATIVE: '相对运动',
  STANDBY: '待机',
};
function event(key, msg, tone = '') {
  if (last[key] === msg) return;
  last[key] = msg;
  records.unshift({ time: now(), msg, tone });
  records.length = Math.min(100, records.length);
  const row = document.createElement('div');
  row.className = 'row';
  row.innerHTML = '<code></code><i></i><span></span>';
  row.children[0].textContent = records[0].time;
  row.children[1].className = tone;
  row.children[2].textContent = msg;
  $('events').prepend(row);
  if ($('events').childElementCount > 100) $('events').lastChild.remove();
}
function mappingWarning(lio, car) {
  if (lio?.ok === false) {
    const p = lio.fault_pose;
    const cause = lio.fault === 'lio_nonplanar_pose' && p
      ? `横滚 ${num(p.roll_deg, 1)}°，俯仰 ${num(p.pitch_deg, 1)}°，倾角上限 ${num(p.max_tilt_deg, 1)}°，高度 ${num(p.z_m)} m`
      : translate(lio.fault || lio.reason || '定位异常');
    return {
      title: lio.fault ? '建图定位故障 · 请停车' : '建图定位暂不可用',
      body: cause + (lio.fault ? '。请先另存进度，放平车辆后重新建图。' : '。等待定位恢复。'),
      tone: lio.fault ? 'danger' : 'warn',
    };
  }
  if (!car) return { title: '等待建图定位', body: '暂无有效车位，地图仅供参考。', tone: 'warn' };
  return null;
}
function status() {
  const d = state.data,
    r = d['/robot/state'] || {},
    g = d['/control/state'] || {},
    n = d['/navigation/state'] || {},
    lio = d['/navigation/lio_state'];
  const warning = r.mapping && mappingWarning(lio, state.car);
  const on = state.connected,
    idle = r.phase === 'IDLE' && r.module !== 'NAVIGATION',
    auth = g.authority_state;
  const armed = auth?.startsWith('ARMED'),
    fault = ['FAULT', 'ESTOP'].includes(auth) || n.fault;
  const reason = g.obstacle_waiting || g.holding || ['FAULT', 'ESTOP'].includes(auth) ? g.reason : n.reason || g.reason;
  const authText =
    { DISARMED: '未授权', ESTOP: '急停锁存', FAULT: '故障锁存' }[auth] ||
    (armed ? '已授权' : auth || '状态未知');
  const run = r.mapping ? '建图' : modes[r.mode] || r.mode || '未知';
  $('link').classList.toggle('online', !!on);
  $('link').querySelector('b').textContent = on ? '小车在线' : '连接中断';
  text('addr', state.addr || '');
  text('run', run);
  text('auth', authText);
  $('auth').className = armed || fault ? 'warn' : '';
  text('v', num(d['/odom']?.[0]));
  text('w', num(d['/odom']?.[1]));
  text('power', num(d['/PowerVoltage']) + ' V');
  let title = translate(reason),
    body = n.active ? '剩余距离 ' + num(n.distance_remaining) + ' m' : '当前没有活动目标',
    tone = '';
  if (!on) {
    title = '等待车端连接';
    body = '实时数据已清空，正在自动重连。';
    tone = 'warn';
  } else if (!r.mode || !auth) {
    title = '状态数据不完整';
    body = '等待整车和控制状态更新。';
    tone = 'warn';
  } else if (fault) {
    title = auth === 'ESTOP' ? '紧急停车' : '检测到故障';
    body = translate(reason) + ' · ' + reason;
    tone = 'danger';
  } else if (g.obstacle_waiting) {
    title = '遇障停车等待';
    body = translate(g.reason) + ' · ' + g.reason;
    tone = 'warn';
  } else if (armed && (g.holding || n.reason === 'waiting_for_inputs')) {
    title = '暂停，等数据恢复';
    body = '恢复后自动继续，不用复位' + (g.holding ? ' · ' + g.holding : '');
    tone = 'warn';
  } else if (r.phase === 'ERROR') {
    title = '模块异常';
    body = r.detail || '查看整车状态';
    tone = 'danger';
  } else if (state.writable && !state.linked) {
    title = '控制通道未连接 · 正在重连';
    body = '现在不能定位、授权或选点。' + (map ? '' : '还不知道车端选了哪张地图，暂不显示。');
    tone = 'warn';
  } else if (r.phase === 'RELOCALIZING') {
    title = '正在重新定位';
    body = '请保持车辆静止，约需 1–2 分钟。期间停车会中断定位。';
    tone = 'warn';
  } else if (r.localization_required && !r.mapping && (r.localization_error || r.module === 'NAVIGATION')) {
    title = '尚未定位成功 · 不能授权导航';
    body = r.localization_error ? '上次定位失败：' + translate(r.localization_error) : '请先定位。';
    if (r.last_pose) body += ' 点「导航授权」会从上次的位置自动定位。';
    tone = 'warn';
  } else if (idle) {
    title = '车辆待机';
    body = !r.localization_required ? '导航模块未启动，地图仅供选点预览。' : r.last_pose ?
      '尚未定位。点「导航授权」或按 LB+Y，会从上次的位置自动定位。' : '尚未定位。请用「定位」指定车的位置，不用先开导航。';
  } else if (warning) {
    ({ title, body, tone } = warning);
  } else if (r.mapping) {
    title = map?.source === '/mapping/merged_map' ? '正在续建 · 已对齐旧图' : '正在建图';
    body = !map ? '等待实时栅格地图。' :
      '实时栅格 ' + map.w + ' × ' + map.h + ' · ' + (d['/scan']?.length || 0) + ' 个雷达点';
  } else if (lio?.ok === false) {
    title = '定位数据不可用';
    body = translate(lio.reason) + (!lio.fault ? '' : r.auto_relocalize && r.last_pose && r.mode !== 'ROS_CONTROL' ?
      '。车停稳后会自动重新定位，之后需要再授权。' : '。请停车后重新定位。');
    tone = 'warn';
  } else if (state.relative) {
    title = '相对定位 · 未匹配全局地图';
    body = '雷达位置以本次启动为基准，不能用于全局选点导航。';
    tone = 'warn';
  } else if (n.active) {
    tone = n.allow_motion ? 'good' : 'warn';
    body = (n.allow_motion ? '导航允许输出' : '导航暂停输出') + ' · 剩余 ' + num(n.distance_remaining) + ' m';
  } else if (!d['/navigation/state']) {
    title = run + ' · ' + translate(g.reason);
    body = '暂无导航任务数据';
  }
  text('why', title);
  text('explain', body);
  $('reason').className = tone;
  const plan = d['/plan'],
    scan = state.relativeScan || d['/scan'];
  let nearest = Infinity;
  if (scan && (state.relative || state.car)) {
    const [x, y, a] = state.relative || state.car;
    for (const [px, py] of scan) {
      const range = Math.hypot(px - x, py - y);
      if ((px - x) * Math.cos(a) + (py - y) * Math.sin(a) >= range * Math.cos(Math.PI / 6))
        nearest = Math.min(nearest, range);
    }
  }
  const steps = [
    [
      'Satellite',
      '定位',
      state.relative
        ? '相对定位'
        : state.car
          ? '已定位'
          : lio?.ok === false
            ? '定位异常'
            : idle
              ? '未启动'
              : '等待位姿',
      !!state.car,
    ],
    [
      'Radar',
      '激光雷达',
      Number.isFinite(nearest)
        ? '前方 ' + num(nearest) + ' m'
        : scan
          ? scan.length + ' 个回波'
          : idle
            ? '未启动'
            : warning ? '等待定位投影' : '无新扫描',
      !!scan?.length,
    ],
    [
      'Route',
      '全局规划',
      plan?.length ? plan.length + ' 个路径点' : n.active ? '等待路径' : '无目标',
      !!plan?.length,
    ],
    [
      'Flag',
      '局部控制',
      d['/navigation/cmd_vel_raw']
        ? num(d['/navigation/cmd_vel_raw'][0]) + ' m/s'
        : n.active
          ? '等待指令'
          : '未运行',
      !!d['/navigation/cmd_vel_raw'],
    ],
    [
      'ShieldCheck',
      '运动保护',
      fault
        ? authText
        : g.obstacle_waiting
          ? '障碍等待'
          : g.holding
          ? '等数据恢复'
          : armed
            ? '已授权'
            : auth === 'DISARMED'
              ? '未授权'
              : '未知',
      armed,
    ],
  ];
  if (!$('steps').childElementCount)
    $('steps').innerHTML = steps
      .map(
        ([i, label]) =>
          '<div class="row">' +
          icon(i) +
          label +
          '<span class="spacer"></span><span class="val"></span></div>',
      )
      .join('');
  all('#steps .val').forEach((el, i) => {
    el.textContent = steps[i][2];
    el.className = 'val ' + (steps[i][3] ? 'ok' : i === 4 && fault ? 'warn' : '');
  });
  if (on || last.link)
    event('link', on ? '已连接 Jetson · ' + state.addr : '车端连接中断', on ? 'ok' : 'warn');
  if (on && r.mode) event('mode', '整车模式 · ' + run);
  if (on && auth) event('auth', '运动保护 · ' + authText, armed || fault ? 'warn' : '');
  if (on && reason) event('decision', title, tone === 'danger' ? 'warn' : tone);
  if (on && n.active && plan?.length) event('plan', '全局路径更新 · ' + plan.length + ' 点');
  if (on && n.last_failure) event('failure', '导航失败 · ' + n.last_failure, 'warn');
  text(
    'footstatus',
    localView
      ? 'odom · 实时雷达与相对车位'
      : map
        ? map.w + ' × ' + map.h + ' 栅格　 ' + num(map.r) + ' m / 格　 ' + map.source
        : '暂无可用地图',
  );
  text('viewname', localView ? '局部雷达' : warning ? '建图 · 车位不可用' : r.mapping ? '实时建图' : '全局地图');
  $('switchview').hidden = !state.relative || !state.grids['/map'];
  text('switchview', localView ? '看地图' : '看雷达');
  text('maptype', localView ? 'odom' : warning && map ? '仅供参考' : r.mapping && map ? 'SLAM' : !map ? '暂无地图' : map.id.startsWith('jetson-') ? '车端已选' : map.id === 'saved' ? '已保存' : '实时');
  text(
    'age',
    state.errors?.length
      ? '解析异常 ' + state.errors.join(', ')
      : on
        ? '最近接收 ' + new Date(stamp).toLocaleTimeString('zh-CN', { hour12: false })
        : '等待数据',
  );
  $('follow').disabled = !state.car;
  if (!state.car) follow = false;
  if ($('raw').open)
    $('topicdump').textContent = JSON.stringify(
      {
        全局车位: state.relative ? null : state.car,
        相对车位: state.relative,
        图层: Object.keys(state.grids),
        ...Object.fromEntries(
          Object.entries(d).map(([k, v]) => [k, Array.isArray(v) && v.length > 5 ? v.length + ' 点' : v]),
        ),
        解析异常: state.errors,
      },
      null,
      2,
    );
}
function setup(canvas) {
  const w = canvas.clientWidth,
    h = canvas.clientHeight,
    dpr = Math.min(devicePixelRatio, 2);
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const c = canvas.getContext('2d');
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, w, h);
  return c;
}
function gridAt(g, x, y) {
  const [u, v, a] = g.origin,
    dx = x - u,
    dy = y - v;
  const i = Math.floor((dx * Math.cos(a) + dy * Math.sin(a)) / g.r),
    j = Math.floor((-dx * Math.sin(a) + dy * Math.cos(a)) / g.r);
  return i >= 0 && i < g.w && j >= 0 && j < g.h ? g.cells[j * g.w + i] : -1;
}
function makeGrid(g, id, key) {
  const cells = Int8Array.from(atob(g.data), (x) => x.charCodeAt(0)),
    pic = document.createElement('canvas');
  pic.width = g.w;
  pic.height = g.h;
  const ctx = pic.getContext('2d'),
    im = ctx.createImageData(g.w, g.h);
  let left = g.w,
    right = 0,
    top = g.h,
    bottom = 0;
  for (let i = 0; i < cells.length; i++) {
    const v = cells[i];
    if (v < 0) continue;
    const x = i % g.w,
      y = Math.floor(i / g.w);
    left = Math.min(left, x);
    right = Math.max(right, x + 1);
    top = Math.min(top, y);
    bottom = Math.max(bottom, y + 1);
    let rgba =
      key === '/map'
        ? v >= 65
          ? [168, 203, 227, 255]
          : [49, 75, 94, 242]
        : v >= 99
          ? [255, 134, 96, 135]
          : [255, 166, 60, Math.round(v * 0.85)];
    im.data.set(rgba, i * 4);
  }
  ctx.putImageData(im, 0, 0);
  if (right <= left) {
    left = top = 0;
    right = g.w;
    bottom = g.h;
  }
  const [x, y, a] = g.origin,
    u = ((left + right) * g.r) / 2,
    v = ((top + bottom) * g.r) / 2;
  return {
    ...g,
    data: null,
    id,
    cells,
    pic,
    center: [x + u * Math.cos(a) - v * Math.sin(a), y + u * Math.sin(a) + v * Math.cos(a)],
    size: [(right - left) * g.r, (bottom - top) * g.r],
  };
}
function fit() {
  if (localView && state.relative) {
    [cx, cy] = state.relative;
    z = Math.min(width, height) / 8;
    autoFit = true;
    follow = false;
    return;
  }
  if (!map) return;
  follow = false;
  autoFit = true;
  [cx, cy] = map.center;
  const a = map.origin[2],
    c = Math.abs(Math.cos(a)),
    s = Math.abs(Math.sin(a)),
    [w, h] = map.size;
  z = Math.max(0.5, Math.min((width - 95) / (w * c + h * s), (height - 138) / (w * s + h * c)));
  cy += 11 / z;
  cx += 10 / z;
}
const project = ([x, y]) => [(x - cx) * z + width / 2, (cy - y) * z + height / 2];
const world = ([x, y]) => [cx + (x - width / 2) / z, cy - (y - height / 2) / z];
function path(c, pts, color, lw, dash = []) {
  if (!pts?.length) return;
  c.beginPath();
  c.setLineDash(dash);
  c.strokeStyle = color;
  c.lineWidth = lw;
  c.lineJoin = 'round';
  c.lineCap = 'round';
  pts.forEach((p, i) => {
    const [x, y] = project(p);
    if (i) c.lineTo(x, y);
    else c.moveTo(x, y);
  });
  c.stroke();
  c.setLineDash([]);
}
function pin(c, p, color, label) {
  const [x, y] = project(p);
  c.save();
  c.translate(x, y);
  c.fillStyle = color;
  c.strokeStyle = '#0b151f';
  c.lineWidth = 1.6;
  c.beginPath();
  c.moveTo(0, 0);
  c.bezierCurveTo(-3, -6, -11, -11, -11, -18);
  c.arc(0, -18, 11, Math.PI, 2 * Math.PI);
  c.bezierCurveTo(11, -11, 3, -6, 0, 0);
  c.fill();
  c.stroke();
  c.fillStyle = '#0e1722';
  c.beginPath();
  c.arc(0, -18, 4, 0, 7);
  c.fill();
  if (label) {
    c.font = '12px sans-serif';
    c.textAlign = 'center';
    c.lineWidth = 4;
    c.strokeText(label, 0, -35);
    c.fillStyle = 'white';
    c.fillText(label, 0, -35);
  }
  c.restore();
}
function draw() {
  width = scene.clientWidth;
  height = scene.clientHeight;
  if (!width || !height) return;
  const c = setup(scene);
  if (autoFit) fit();
  if (follow && state.car) {
    [cx, cy] = state.car;
  }
  $('follow').classList.toggle('selected', follow);
  const spacing = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100].find((s) => s * z >= 47) || 100;
  if (enabled.has('grid')) {
    for (const step of [spacing / 4, spacing]) {
      c.beginPath();
      c.lineWidth = 1;
      c.strokeStyle = step === spacing ? '#213041' : '#152232';
      const [ax, ay] = project([0, 0]),
        d = step * z;
      for (let x = ax % d; x < width; x += d) {
        c.moveTo(Math.round(x) + 0.5, 0);
        c.lineTo(Math.round(x) + 0.5, height);
      }
      for (let y = ay % d; y < height; y += d) {
        c.moveTo(0, Math.round(y) + 0.5);
        c.lineTo(width, Math.round(y) + 0.5);
      }
      c.stroke();
    }
  }
  for (const key of ['/map', '/global_costmap/costmap', '/local_costmap/costmap']) {
    if (localView) break;
    const g = grids[key];
    if (!g || (key != '/map' && !enabled.has(key))) continue;
    c.save();
    c.translate(...project(g.origin));
    c.rotate(-g.origin[2]);
    c.scale(z * g.r, -z * g.r);
    c.imageSmoothingEnabled = false;
    c.drawImage(g.pic, 0, 0);
    c.restore();
  }
  if (map && enabled.has('origin')) {
    const [x, y] = project([0, 0]);
    c.save();
    c.translate(x, y);
    c.lineWidth = 1.4;
    for (const [dx, dy, color] of [
      [21, 0, '#ff9786'],
      [0, -21, col.teal],
    ]) {
      c.beginPath();
      c.moveTo(0, 0);
      c.lineTo(dx, dy);
      c.strokeStyle = color;
      c.stroke();
    }
    c.fillStyle = '#fff';
    c.beginPath();
    c.arc(0, 0, 3, 0, 7);
    c.fill();
    c.font = '11px sans-serif';
    c.lineWidth = 3;
    c.strokeStyle = '#182c3c';
    c.strokeText('原点', -13, 17);
    c.fillText('原点', -13, 17);
    c.restore();
  }
  const d = state.data;
  for (const [k, , color] of layers) {
    if (!enabled.has(k) || (localView && !['/scan', 'trail'].includes(k))) continue;
    if (k === 'trail') path(c, state.trail, color, 2, [5, 4]);
    if (k === '/scan') {
      c.fillStyle = color;
      for (const p of d[k] || []) {
        const [x, y] = project(p);
        c.fillRect(x - 1.5, y - 1.5, 3, 3);
      }
    }
    if (k.includes('plan') || k.includes('arc')) {
      const global = k === '/plan';
      if (global) path(c, d[k], '#11243c', 8);
      path(
        c,
        d[k],
        color,
        global ? 4 : 3,
        k === '/transformed_global_plan' ? [7, 5] : k.includes('arc') ? [3, 4] : [],
      );
    }
  }
  if (enabled.has('places')) places.forEach((p) => pin(c, p.xy, col.orange, p.name));
  if (!localView && d['/navigation/state']?.active && d['/navigation/active_goal'])
    pin(c, d['/navigation/active_goal'], col.blue, '当前目标');
  if (state.car) {
    c.save();
    c.translate(...project(state.car));
    c.rotate(-state.car[2]);
    c.beginPath();
    c.arc(0, 0, 19, 0, Math.PI * 2);
    c.fillStyle = '#083434a8';
    c.fill();
    c.strokeStyle = '#4ae1c47a';
    c.lineWidth = 1.3;
    c.stroke();
    c.fillStyle = '#49f6d7';
    c.shadowBlur = 12;
    c.shadowColor = '#34ffcc';
    c.lineWidth = 2;
    c.strokeStyle = '#102d36';
    c.beginPath();
    c.moveTo(15, 0);
    c.lineTo(-10, -10);
    c.lineTo(-5, 0);
    c.lineTo(-10, 10);
    c.closePath();
    c.fill();
    c.stroke();
    c.restore();
  }
  if (mode === 'measure' && points.length) {
    path(c, points, col.orange, 2, [6, 4]);
    for (const p of points) {
      c.beginPath();
      c.arc(...project(p), 5, 0, 7);
      c.fillStyle = col.orange;
      c.fill();
    }
  } else if (mode === 'pose' && points.length) {
    const [p, q] = points,
      [x, y] = project(p),
      heading = q ? Math.atan2(q[1] - p[1], q[0] - p[0]) : null;
    c.save();
    c.translate(x, y);
    c.strokeStyle = col.orange;
    c.fillStyle = '#f5a52433';
    c.lineWidth = 2;
    c.beginPath();
    c.arc(0, 0, 16, 0, 7);
    c.fill();
    c.stroke();
    if (heading !== null) {
      c.rotate(-heading);
      c.beginPath();
      c.moveTo(0, 0);
      c.lineTo(38, 0);
      c.moveTo(38, 0);
      c.lineTo(28, -7);
      c.moveTo(38, 0);
      c.lineTo(28, 7);
      c.lineWidth = 3;
      c.stroke();
    }
    c.restore();
  } else if (points.length) pin(c, points[0], col.teal, '预览点');
  const compassX = width - 35,
    compassY = 91;
  c.save();
  c.translate(compassX, compassY);
  c.fillStyle = '#afc2d6';
  c.font = 'bold 11px Menlo,monospace';
  c.textAlign = 'center';
  c.fillText('+Y', 0, -12);
  c.beginPath();
  c.moveTo(0, -6);
  c.lineTo(7, 12);
  c.lineTo(0, 8);
  c.lineTo(-7, 12);
  c.closePath();
  c.fill();
  c.restore();
  $('scale').style.width = spacing * z + 'px';
  text('scale', spacing + ' m');
}
function zoom(k, p = [width / 2, height / 2]) {
  const anchor = world(p);
  autoFit = follow = false;
  z = Math.max(2, Math.min(550, z * k));
  const after = world(p);
  cx += anchor[0] - after[0];
  cy += anchor[1] - after[1];
  draw();
}
function pickInfo() {
  $('pick').hidden = !points.length;
  if (!points.length) return;
  const [a, b] = points,
    measure = mode === 'measure',
    cell = map ? gridAt(map, ...a) : -1;
  $('locateHere').hidden = true;
  if (mode === 'pose') {
    const heading = b ? Math.atan2(b[1] - a[1], b[0] - a[0]) : null;
    text('picktitle', '初始位姿');
    text('point', 'X ' + num(a[0]) + '   Y ' + num(a[1]) + ' m' +
      (b ? '   朝向 ' + Math.round((heading * 180) / Math.PI) + '°' : ''));
    const where = window.canLocate?.();
    text('valid', !b ? '按住拖向车头方向后松开' : cell < 0 ? '地图外或未知区域' : cell >= 65 ? '该位置为障碍物' :
      where || '车端会用点云配准核验，偏差过大会失败');
    $('savebar').hidden = $('go').hidden = true;
    $('locateHere').hidden = !b || cell < 0 || cell >= 65 || !!where;
    return;
  }
  const obstacle = ['/local_costmap/costmap', '/global_costmap/costmap'].some(
    (k) => grids[k] && gridAt(grids[k], ...a) >= 99,
  );
  text(
    'picktitle',
    measure
      ? b
        ? '直线距离 ' + num(Math.hypot(a[0] - b[0], a[1] - b[1])) + ' m'
        : '测距起点'
      : '目标点预览',
  );
  text('point', 'X ' + num(a[0]) + '   Y ' + num(a[1]) + ' m');
  text(
    'valid',
    measure
      ? b
        ? '再次点击开始新测量'
        : '请点击第二个位置'
      : cell < 0
        ? '地图外或未知区域'
        : cell >= 65
          ? '该位置为障碍物'
          : obstacle
            ? '实时障碍占用'
            : window.navigateBlock?.() || '空闲栅格 · 尚未验证路径',
  );
  $('savebar').hidden = measure || cell < 0 || cell >= 65 || obstacle;
  $('go').hidden = $('savebar').hidden || !window.canNavigate?.();
}
function tool(k) {
  if (localView && (k === 'pin' || k === 'pose')) return;
  mode = k;
  points = [];
  pickInfo();
  $('name').value = '';
  $('layerbox').hidden = true;
  scene.style.cursor = k === 'pan' ? 'grab' : 'crosshair';
  all('[data-mode]').forEach((b) => b.classList.toggle('selected', b.dataset.mode === k));
  $('hint').hidden = k === 'pan';
  text('hint', k === 'pin' ? '单击预览目标 · 不会发车' : k === 'pose' ? '在车所在处按下 · 拖向车头方向后松开' : '依次选取两点 · 直线测距');
  draw();
}
all('[data-mode]').forEach((b) => (b.onclick = () => tool(b.dataset.mode)));
$('clear').onclick = () => tool('pan');
$('layers').onclick = () => {
  $('layerbox').hidden = !$('layerbox').hidden;
};
$('layerbox').innerHTML = layers
  .map(
    ([key, name, color], i) =>
      '<label><i class="dot" style="color:' +
      color +
      '"></i>' +
      name +
      '<input type="checkbox" value="' +
      i +
      '" ' +
      (enabled.has(key) ? 'checked' : '') +
      '></label>',
  )
  .join('');
$('layerbox').onchange = (e) => {
  const k = layers[e.target.value][0];
  if (e.target.checked) enabled.add(k);
  else enabled.delete(k);
  draw();
};
$('expand').onclick = () => {
  document.body.classList.toggle('full');
  $('expand').innerHTML = icon(document.body.classList.contains('full') ? 'Minimize' : 'Maximize');
  draw();
};
$('fit').onclick = () => {
  fit();
  draw();
};
$('follow').onclick = () => {
  autoFit = false;
  follow = !follow;
  draw();
};
$('zoomIn').onclick = () => zoom(1.4);
$('zoomOut').onclick = () => zoom(1 / 1.4);
const pos = (e) => {
  const r = scene.getBoundingClientRect();
  return [e.clientX - r.left, e.clientY - r.top];
};
scene.onwheel = (e) => {
  e.preventDefault();
  zoom(Math.exp(-Math.sign(e.deltaY) * 0.17), pos(e));
};
scene.onpointerdown = (e) => {
  if (e.button !== 0) return;
  $('layerbox').hidden = true;
  scene.setPointerCapture(e.pointerId);
  drag = { p: pos(e), cx, cy };
  if (mode === 'pose' && map && !localView) {
    drag.pose = world(drag.p);
    points = [drag.pose];
    pickInfo();
    draw();
    return;
  }
  if (mode === 'pin' && points.length) {
    const [x, y] = project(points[0]);
    drag.pin = Math.hypot(drag.p[0] - x, drag.p[1] - y + 14) < 18;
  }
  scene.style.cursor = 'grabbing';
};
scene.onpointermove = (e) => {
  mouse = pos(e);
  if (drag?.pose) {
    if (Math.hypot(mouse[0] - drag.p[0], mouse[1] - drag.p[1]) > 12) {
      drag.moved = true;
      points = [drag.pose, world(mouse)];
    } else points = [drag.pose];
    pickInfo();
    draw();
  } else if (drag) {
    const dx = mouse[0] - drag.p[0],
      dy = mouse[1] - drag.p[1];
    if (drag.moved || Math.hypot(dx, dy) > 4) {
      if (drag.pin) {
        drag.moved = true;
        points = [world(mouse)];
        pickInfo();
        draw();
        return;
      }
      drag.moved = true;
      autoFit = follow = false;
      cx = drag.cx - dx / z;
      cy = drag.cy + dy / z;
      draw();
    }
  }
  const [x, y] = world(mouse);
  text('xy', 'X ' + num(x) + '   Y ' + num(y) + ' m');
};
scene.onpointerup = (e) => {
  if (drag?.pose) {
    drag = null;
    scene.style.cursor = 'crosshair';
    return;
  }
  if (drag && !drag.moved && (map || (localView && mode === 'measure'))) {
    if (mode === 'pan') tool('pin');
    const p = world(pos(e));
    points = mode === 'measure' && points.length === 1 ? [points[0], p] : [p];
    pickInfo();
    draw();
  }
  drag = null;
  scene.style.cursor = mode === 'pan' ? 'grab' : 'crosshair';
};
scene.onpointercancel = () => {
  drag = null;
};
scene.onpointerleave = () => text('xy', 'X  —   Y  —');
document.onkeydown = (e) => {
  if (e.target.matches('input,select') || $('raw').open || e.metaKey || e.ctrlKey || e.altKey) return;
  const k = e.key.toLowerCase();
  if (k === 'escape') {
    tool('pan');
    if (document.body.classList.contains('full')) $('expand').click();
  }
  if (['h', 'p', 'm', 'l'].includes(k)) tool({ h: 'pan', p: 'pin', m: 'measure', l: 'pose' }[k]);
  if (k === '0') $('fit').click();
  if (k === 'f') $('expand').click();
};
function tab(id) {
  all('[data-tab]').forEach((b) => b.classList.toggle('active', id === b.dataset.tab));
  $('events').hidden = id !== 'events';
  $('places').hidden = id !== 'places';
}
all('[data-tab]').forEach((b) => (b.onclick = () => tab(b.dataset.tab)));
const storage = () =>
  'roscar:' +
  state.addr +
  ':' +
  (state.data['/robot/state']?.mapping ? 'mapping:' + state.data['/robot/state'].generation : 'navigation:'+ (state.control?.selected || map.source)) +
  ':' +
  map.w +
  ',' +
  map.h +
  ',' +
  [map.r, ...map.origin].map((v) => num(v, 4)).join(',');
function showPlaces() {
  const list = $('places');
  list.replaceChildren();
  if (!places.length) list.innerHTML = '<p>使用地图上的「选点」保存常用地点。<br>地点仅保存在此浏览器。</p>';
  places.forEach((p, i) => {
    const row = document.createElement('div');
    row.className = 'row';
    row.innerHTML =
      '<button>' +
      icon('MapPin') +
      '</button><span class="spacer"></span><button title="删除">' +
      icon('Trash2') +
      '</button>';
    row.firstChild.append(document.createTextNode(p.name));
    row.firstChild.title = p.xy.map((n) => num(n)).join(', ');
    row.firstChild.onclick = () => {
      tool('pin');
      points = [p.xy];
      [cx, cy] = p.xy;
      follow = autoFit = false;
      pickInfo();
      draw();
    };
    row.lastChild.onclick = () => {
      places.splice(i, 1);
      storePlaces();
    };
    list.append(row);
  });
}
function storePlaces() {
  localStorage.setItem(storage(), JSON.stringify(places));
  showPlaces();
  draw();
}
$('save').onclick = () => {
  if (!map || !points.length || $('savebar').hidden) return;
  places.push({ name: $('name').value.trim() || '地点 ' + (places.length + 1), xy: points[0] });
  storePlaces();
  tool('pan');
  tab('places');
};
$('name').onkeydown = (e) => {
  if (e.key === 'Enter' && !e.isComposing) $('save').click();
};
$('download').onclick = () => {
  const events = !$('events').hidden;
  const a = document.createElement('a');
  a.href = URL.createObjectURL(
    new Blob([JSON.stringify(events ? records : places, null, 2)], { type: 'application/json' }),
  );
  a.download = events ? 'roscar-events.json' : 'roscar-places.json';
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 500);
};
$('details').onclick = () => {
  $('raw').showModal();
  status();
};
$('close').onclick = () => $('raw').close();
$('legend').innerHTML = lines
  .map(([k, n, color]) => '<span><i style="background:' + color + '"></i>' + n + '</span>')
  .join('');
function plot() {
  if (!graph.clientWidth) return;
  const c = setup(graph),
    w = graph.clientWidth,
    h = graph.clientHeight,
    period = +$('period').value;
  const t = Date.now(),
    view = samples.filter((a) => a[0] > t - period * 1000);
  const max = Math.max(
    0.1,
    Math.ceil(Math.max(0, ...view.flatMap((a) => a.slice(1).map((v) => Math.abs(v) || 0))) * 10) / 10,
  );
  const x = (a) => 49 + (w - 63) * (1 + (a - t) / (1000 * period)),
    y = (v) => 10 + (h - 35) * (0.5 - v / (2 * max));
  c.textAlign = 'left';
  c.lineWidth = 1;
  c.font = '11px Menlo, monospace';
  c.fillStyle = col.muted;
  c.strokeStyle = '#293646';
  for (const v of [-max, 0, max]) {
    c.beginPath();
    c.moveTo(49, y(v));
    c.lineTo(w - 14, y(v));
    c.stroke();
    c.fillText(v === 0 ? '0' : num(v, 1), 4, y(v) + 4);
  }
  c.textAlign = 'center';
  const ticks = w < 500 ? 3 : 6;
  for (let i = 0; i <= ticks; i++) {
    const s = period * (1 - i / ticks),
      px = x(t - s * 1000);
    c.fillText(i === ticks ? '现在' : '-' + Math.round(s) + 's', px, h - 4);
    c.beginPath();
    c.moveTo(px, 10);
    c.lineTo(px, h - 25);
    c.stroke();
  }
  lines.forEach(([, name, color], i) => {
    c.beginPath();
    c.lineWidth = i === 1 ? 3 : 1.7;
    c.strokeStyle = color;
    let prev = 0,
      tail;
    for (const a of view) {
      const v = a[i + 1];
      if (!Number.isFinite(v)) {
        prev = 0;
        continue;
      }
      tail = [x(a[0]), y(v)];
      if (a[0] - prev < 900) c.lineTo(...tail);
      else c.moveTo(...tail);
      prev = a[0];
    }
    c.stroke();
    if (tail && t - prev < 900) {
      c.beginPath();
      c.fillStyle = color;
      c.arc(...tail, 3.2, 0, 7);
      c.fill();
    }
  });
  if (graphX && view.length) {
    const a = view.reduce((a, b) => (Math.abs(x(b[0]) - graphX) < Math.abs(x(a[0]) - graphX) ? b : a));
    const left = Math.min(w - 152, Math.max(0, x(a[0]) - 75));
    c.fillStyle = '#223044';
    c.fillRect(left, 1, 150, Math.min(81, h - 1));
    c.textAlign = 'left';
    c.fillStyle = '#dfeaff';
    c.fillText(new Date(a[0]).toLocaleTimeString('zh-CN') + '  m/s', left + 10, 15);
    lines.forEach(([, n, color], i) => {
      c.fillStyle = color;
      c.fillText(n + '  ' + num(a[i + 1], 3), left + 10, 31 + i * 15);
    });
  }
}
graph.onpointermove = (e) => {
  graphX = e.offsetX;
  plot();
};
graph.onpointerleave = () => {
  graphX = null;
  plot();
};
$('period').onchange = plot;
$('switchview').onclick = () => {
  preferMap = localView;
};
async function poll() {
  try {
    const res = await fetch('/state', { signal: AbortSignal.timeout(1700) });
    if (!res.ok) throw Error();
    const next = await res.json();
    stamp = Date.now() - (next.rx_ms || 0);
    if (next.data['/robot/state']?.mapping !== state.data['/robot/state']?.mapping ||
        next.data['/robot/state']?.generation !== state.data['/robot/state']?.generation) grids = {};
    state = next;
    selectLayers(state.data['/robot/state']?.mapping);
    for (const key in grids) if (!state.grids[key]) delete grids[key];
    for (const [k, id] of Object.entries(state.grids)) {
      if (grids[k]?.id === id) continue;
      const resp = await fetch('/grid/' + id, { signal: AbortSignal.timeout(1300) });
      if (resp.ok) grids[k] = makeGrid(await resp.json(), id, k);
      else if (resp.status !== 404 || k !== '/map') delete grids[k];
    }
  } catch {
    state = { addr: state.addr, connected: false, data: {}, grids: {} };
    for (const k in grids) if (grids[k].id !== 'saved') delete grids[k];
  }
  if (!state.relative) preferMap = false;
  const relative = !!state.relative && !preferMap && !(state.data['/robot/state']?.mapping && grids['/map']);
  if (relative) {
    state.car = state.relative;
    state.trail = state.relativeTrail;
    state.data['/scan'] = state.relativeScan;
  }
  if (localView !== relative) {
    localView = relative;
    drag = null;
    autoFit = true;
    follow = false;
    tool('pan');
    document.querySelector('[data-mode="pin"]').disabled = localView;
    document.querySelector('[data-mode="pose"]').disabled = localView;
  }
  const next = localView ? null : grids['/map'];
  if (next?.source !== map?.source || next?.r !== map?.r || next?.origin.join() !== map?.origin.join()) {
    map = next;
    autoFit = true;
    points = [];
    places = map ? JSON.parse(localStorage.getItem(storage()) || '[]') : [];
    showPlaces();
    if (map) event('map', map.id.startsWith('jetson-') ? '已选地图 · '+map.source : map.id === 'saved' ? '已加载本地地图副本' : '已接收实时地图', 'ok');
  } else map = next;
  if (!map && !localView) {
    places = [];
    points = [];
    showPlaces();
  }
  if (state.car)
    text(
      'frame',
      (localView ? '相对  ' : '车位  ') +
        num(state.car[0]) +
        ', ' +
        num(state.car[1]) +
        ' m  ·  ' +
        Math.round((state.car[2] * 180) / Math.PI) +
        '°' +
        (state.car_delay > 1.2 ? '  ·  延迟 ' + state.car_delay + ' 秒' : ''),
    );
  else text('frame', 'map');
  samples.push([Date.now(), ...lines.map(([k]) => state.data[k]?.[0])]);
  samples = samples.filter((a) => a[0] > Date.now() - 61000);
  status();
  window.updatePanel?.();
  pickInfo();
  draw();
  plot();
}
async function tick() {
  try {
    await poll();
  } finally {
    setTimeout(tick, document.hidden ? 1200 : 240);
  }
}
text('clock', now());
setInterval(() => text('clock', now()), 1000);
new ResizeObserver(() => {
  draw();
  plot();
}).observe(document.querySelector('main'));
window.onresize = () => {
  draw();
  plot();
};
tick();
