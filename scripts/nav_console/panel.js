'use strict';
const client = crypto.randomUUID(),
  drawer = $('drawer');
const actions = {
  manual: ['手动接管', 'LB + START'],
  follow: ['跟随', 'LB + X'],
  navigate: ['导航授权', 'LB + Y'],
  gear: ['导航换挡', 'LB + RB'],
  locate: ['全局重定位', 'LB + ←'],
  new: ['新建地图', 'LB + →'],
  save: ['保存建图', 'LB + ↑ / ↓'],
  reset: ['复位锁存', 'LB + A'],
  cancel: ['取消目标', '保留导航'],
  idle: ['退出模块', 'IDLE'],
  recover: ['扫描故障复位', '仅扫描恢复后'],
};
const el = (tag, label = '', cls = '') => {
  const e = document.createElement(tag);
  e.textContent = label;
  e.className = cls;
  return e;
};
function openPanel(id, name) {
  for (const node of drawer.querySelectorAll('section')) node.hidden = node.id !== id;
  text('heading', name);
  if (!drawer.open) drawer.showModal();
  drawer.scrollTop = 0;
  updatePanel();
}
$('dismiss').onclick = () => drawer.close();
$('pad').onclick = () => openPanel('controlPanel', '手柄控制');
$('routes').onclick = () => openPanel('decisionPanel', '路径与决策');
const aliases = JSON.parse(localStorage.getItem('roscar:map-alias') || '{}');
let entries = [];
function thumbnail(c, g) {
  c.width = 1100;
  c.height = 440;
  const ctx = c.getContext('2d'),
    k = Math.min(1040 / g.w, 400 / g.h);
  ctx.translate((1100 - g.w * k) / 2, (440 + g.h * k) / 2);
  ctx.scale(k, -k);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(g.pic, 0, 0);
}
function catalog() {
  const filter = $('search').value.trim().toLowerCase(),
    list = $('catalog');
  list.replaceChildren();
  for (const item of [...entries].sort((a, b) => Number(b.vehicle) - Number(a.vehicle))) {
    const { key, w, h, r, pcd, grid, default: preferred } = item;
    const name = aliases[key] || item.name;
    if (!(name + ' ' + item.name).toLowerCase().includes(filter)) continue;
    const card = el('div', '', 'mapcard'),
      pic = el('canvas'),
      row = el('div', '', 'row');
    const info =
      (item.vehicle ? '车端 · ' : '本机 · ') +
      w +
      ' × ' +
      h +
      ' · ' +
      num(r) +
      ' m/格' +
      (pcd ? ' · 含点云' : '') +
      (preferred ? ' · 默认副本' : '');
    thumbnail(pic, grid);
    const inspect = el('button', '预览'),
      rename = el('button', '别名'),
      download = el('a', '导出栅格 ↓');
    download.href = '/export/' + encodeURIComponent(key);
    download.download = item.name.split('/').pop() + '.zip';
    inspect.onclick = pic.onclick = () => {
      list.hidden = true;
      $('inspect').hidden = false;
      thumbnail($('preview'), grid);
      text('mapinfo', item.name + '　' + info + '　原点 ' + grid.origin.map((x) => num(x)).join(', '));
    };
    rename.onclick = () => {
      const value = prompt('地图别名，留空恢复原名', aliases[key] || '');
      if (value === null) return;
      aliases[key] = value.trim().slice(0, 42);
      localStorage.setItem('roscar:map-alias', JSON.stringify(aliases));
      catalog();
    };
    row.append(inspect, rename, download);
    if (item.vehicle && pcd) {
      const button = el('button', '设为导航地图');
      button.dataset.mapKey = key;
      button.disabled = true;
      button.onclick = () => request('selectMap', { key, name: item.name, previous: state.control.selected });
      row.append(button);
      const resume = el('button', '断点续建');
      resume.dataset.resumeKey = key;
      resume.onclick = () => request('resumeMap', { key, name: item.name });
      row.append(resume);
    }
    card.append(pic, el('strong', name), el('p', info), row);
    list.append(card);
  }
  updateSelection();
  text('count', list.childElementCount + ' / ' + entries.length + ' 张');
}
$('back').onclick = () => {
  $('inspect').hidden = true;
  $('catalog').hidden = false;
};
$('search').oninput = () => {
  $('back').click();
  catalog();
};
$('library').onclick = () => loadMaps(false);
$('syncMaps').onclick = () => loadMaps(true);
async function loadMaps(refresh) {
  openPanel('mapsPanel', '地图管理');
  $('back').click();
  try {
    $('syncMaps').disabled = true;
    text('mapstatus', refresh ? '正在读取车端… ' : '');
    const { items, enabled, error } = await (await fetch(refresh ? '/maps?refresh' : '/maps')).json();
    $('syncMaps').hidden = !enabled;
    text('mapstatus', error ? error + ' · ' : '');
    entries = await Promise.all(
      items.map(async (item) => {
        const json = await (await fetch('/preview/' + encodeURIComponent(item.key))).json();
        return { ...item, grid: makeGrid(json, item.key, '/map') };
      }),
    );
    catalog();
  } catch {
    text('count', '读取失败');
  } finally {
    $('syncMaps').disabled = false;
  }
}
const routes = [
  ['/plan', '全局路径'],
  ['/received_global_plan', '控制器接收'],
  ['/transformed_global_plan', '局部参考'],
  ['/local_plan', '局部轨迹'],
  ['/lookahead_collision_arc', '碰撞检查弧线'],
  ['trail', '实际轨迹'],
];
function lengthOf(pts) {
  return pts.reduce(
    (total, p, i) => (i ? total + Math.hypot(p[0] - pts[i - 1][0], p[1] - pts[i - 1][1]) : 0),
    0,
  );
}
const indicators = routes.map(([k, label]) => {
  const color = layers.find((l) => l[0] === k)[2],
    chip = el('button'),
    bar = el('i'),
    name = el('span');
  bar.style.background = color;
  chip.append(bar, name);
  chip.onclick = () => $('routes').click();
  $('routebar').append(chip);
  const row = el('label', '', 'row route'),
    value = el('span'),
    check = el('input');
  check.type = 'checkbox';
  check.onchange = () => {
    const original = $('layerbox').querySelectorAll('input')[layers.findIndex((l) => l[0] === k)];
    if (original.checked !== check.checked) original.click();
  };
  row.append(
    check,
    bar.cloneNode(),
    el('span', label),
    el('code', k === 'trail' ? '位姿采样' : k),
    el('span', '', 'spacer'),
    value,
  );
  $('routeList').append(row);
  return () => {
    const a = k === 'trail' ? state.trail : state.data[k],
      n = a?.length || 0;
    check.checked = enabled.has(k);
    chip.hidden = !n || !check.checked || mode !== 'pan' || (localView && k !== 'trail');
    const dist = n ? num(lengthOf(a), 1) + ' m' : '';
    name.textContent = label + ' ' + dist;
    value.textContent = n ? n + ' 点 · ' + dist : '暂无数据';
    value.className = n ? 'ok' : '';
  };
});
let noticeTimer;
function notifyUser(msg, bad = false) {
  event('web', msg, bad ? 'warn' : 'ok');
  text('notice', msg);
  $('notice').hidden = false;
  if (drawer.open) text('advice', msg);
  if (drawer.open && !$('mapsPanel').hidden) text('mapstatus', msg + ' · ');
  clearTimeout(noticeTimer);
  noticeTimer = setTimeout(() => ($('notice').hidden = true), 4500);
}
for (const [action, [name, key]] of Object.entries(actions)) {
  const b = el('button', name);
  b.dataset.action = action;
  b.disabled = true;
  b.append(el('small', key));
  $('actions').append(b);
}
const liveControl = () => !!(state.control?.ticket && state.connected && Date.now() - stamp < 500);
const owner = () =>
  lease &&
  liveControl() &&
  state.control.owner === client &&
  state.data['/robot/state']?.mode === 'ROS_CONTROL' &&
  state.data['/robot/state'].generation === lease.generation &&
  state.data['/control/state']?.authority_epoch === lease.epoch;
// Returns a reason the goal cannot be sent now, or '' when it can.
window.navigateBlock = () => {
  const r = state.data['/robot/state'] || {},
    n = state.data['/navigation/state'] || {};
  return !state.writable ? '只读模式，不能发车' : !liveControl() ? '等待控制连接' :
    r.module !== 'NAVIGATION' ? '导航未启动，请先定位' : r.mapping ? '建图中不能导航' :
    r.localization_required || !state.car ? '尚未定位成功，请先定位' :
    r.mode !== 'NAVIGATION' || state.data['/control/state']?.authority_state !== 'ARMED_MANUAL' ? '未授权导航，请按 LB+Y' :
    n.active ? '已有导航任务，请先停车' : !n.ready ? '导航未就绪' :
    localView || map?.source !== '/map' || map.id !== state.grids['/map'] ? '正在等待车端实时地图' : '';
};
window.canNavigate = () => !window.navigateBlock();
// Returns a reason the pose cannot be sent now, or '' when it can.
window.canLocate = () => {
  const r = state.data['/robot/state'] || {},
    g = state.data['/control/state'] || {};
  return !state.writable ? '只读模式' : !liveControl() ? '等待控制连接' : localView || !map ? '请切到地图视图' : r.mapping ? '建图中不能重定位' :
    map.source !== '/map' && map.source !== state.control?.selected ? '请显示车端已选导航地图' :
    state.control?.pending ? '车辆正在切换' : g.authority_state === 'ESTOP' ? '请先复位急停' : '';
};
let lastResult,
  press = null,
  sending = false,
  sequence = 0;
function updateSelection() {
  const ready = state.data['/robot/state']?.mapping && state.control?.canResume;
  for (const b of all('[data-resume-key]')) {
    const reason = !liveControl() ? '等待控制连接' : !ready ? '先在旧图覆盖处新建图，等待续建服务' :
      map?.source === '/mapping/merged_map' ? '本轮已合并，请另存新图' :
      state.control.pending ? '正在处理请求' :
      state.data['/control/state']?.authority_state !== 'DISARMED' ? '请先停车撤权' :
      !state.car || !map ? '等待实时地图和定位' : '';
    b.disabled = !!reason;
    b.title = reason || '保持静止，将本轮地图与这张旧图对齐';
  }
  const selected = state.control?.selected;
  text('selection', selected ? '当前选择 · ' + selected : '车端选择未读取');
  for (const b of all('[data-map-key]')) {
    const item = entries.find((e) => e.key === b.dataset.mapKey);
    const current = item?.name === selected;
    b.disabled = current || !liveControl() || !state.control?.canSelect;
    b.textContent = current ? '当前已选' : '设为导航地图';
    b.classList.toggle('current', current);
  }
}
function updatePanel() {
  if (drawer.open && !$('mapsPanel').hidden) updateSelection();
  const d = state.data,
    r = d['/robot/state'] || {},
    g = d['/control/state'] || {},
    n = d['/navigation/state'] || {},
    gear = d['/navigation/speed_gear'];
  const active = liveControl(),
    c = state.control || {};
  text('permission', active ? '控制已连接' : state.writable ? '控制断开' : '只读模式');
  text('rights', state.writable ? '实车控制 · 以车端回报为准' : '仅本地预览 · 不发送运动指令');
  text(
    'distance',
    Number.isFinite(n.distance_remaining)
      ? '剩余 ' + num(n.distance_remaining) + ' m'
      : d['/plan']?.length
        ? '路径 ' + num(lengthOf(d['/plan'])) + ' m'
        : '',
  );
  for (const refresh of indicators) refresh();
  const blocked = {
    manual: !!c.owner,
    manualGear: !owner() || !!press || !c.allowHigh,
    save: !r.mapping,
    cancel: !n.active && !n.fault,
    reset: !['FAULT', 'ESTOP'].includes(g.authority_state),
    gear: !gear || !c.gears || gear.epoch !== r.authority_epoch,
    recover: g.authority_state !== 'FAULT',
    navigate: !!r.mapping || (!!r.localization_required && !r.last_pose),
  };
  for (const b of all('[data-action]')) {
    const a = b.dataset.action;
    b.disabled = ['stop', 'estop'].includes(a)
      ? !state.writable
      : !active || c.pending || !!blocked[a] || !!(c.owner && a !== 'manualGear');
  }
  paintKeys();
  text(
    'situation',
    (active ? '控制通道已连接' : '只读 · 操作未启用') +
      '　' +
      $('run').textContent +
      ' / ' +
      $('auth').textContent +
      '　导航档位 ' +
      (gear ? gear.gear + ' 档 · ' + num(gear.speed_mps) + ' m/s' : '未启用') +
      '　手动 ' +
      (c.high ? '高速' : '低速'),
  );
  if (!state.writable)
    text('advice', '未开启实车控制。停车对应 B，急停对应 BACK。网页依赖网络，不能代替现场急停。');
  if (lastResult === undefined && c.ticket) lastResult = c.last?.result || null;
  if (c.last && lastResult !== c.last.result) {
    lastResult = c.last.result;
    if (c.last.detail !== 'stopped')
      notifyUser((c.last.ok ? '已完成 · ' : '提示 · ') + translate(c.last.detail), !c.last.ok);
  }
  if (press && !owner()) releaseStick();
  if (drawer.open && !$('decisionPanel').hidden) {
    const speed = (k) => num(d[k]?.[0], 3) + ' m/s';
    text(
      'decision',
      $('why').textContent +
        ' · ' +
        $('explain').textContent +
        '　规划 ' +
        speed('/navigation/cmd_vel_raw') +
        ' → 最终 ' +
        speed('/cmd_vel') +
        ' → 实测 ' +
        speed('/odom') +
        '　保护原因 ' +
        translate(g.reason) +
        '　最近失败 ' +
        (n.last_failure || '无'),
    );
    $('history').replaceChildren(...records.slice(0, 8).map((rec) => el('div', rec.time + '　' + rec.msg)));
  }
}
window.updatePanel = updatePanel;
const context = () => ({
  generation: state.data['/robot/state']?.generation,
  epoch: state.data['/control/state']?.authority_epoch,
});
async function send(action, extra = {}, ctx = context(), boundTicket = null) {
  const stop = action === 'stop' || action === 'estop',
    moving = ['drive', 'pulse', 'release'].includes(action);
  const current = sequence;
  try {
    const ticket =
      stop || action === 'release' || action === 'leave'
        ? null
        : boundTicket || (await (await fetch('/ticket', { signal: AbortSignal.timeout(200) })).json()).ticket;
    if (!stop && action !== 'release' && action !== 'leave' && (!ticket || current !== sequence))
      throw Error('操作已失效');
    if (action === 'drive' && (!press || document.hidden || !drawer.open || !owner())) return;
    const resp = await fetch('/command', {
      method: 'POST',
      headers: { 'X-Console': '1', 'Content-Type': 'application/json' },
      body: JSON.stringify({ action, client, ticket, ...ctx, ...extra }),
      signal: AbortSignal.timeout(1000),
    });
    if (!resp.ok) throw Error('控制不可用');
    const result = await resp.json();
    if (!result.ok) throw Error(result.detail);
    if (action === 'selectMap' || action === 'leave') return;
    if (action === 'manual' && current === sequence) {
      seeking = true;
      pump();
      setTimeout(() => {
        if (current === sequence && seeking) {
          seeking = false;
          paintKeys();
        }
      }, 60000);
    }
    if (!moving) notifyUser(action === 'resumeMap' ? '正在匹配旧地图，请保持静止' :
      '请求已转交，等待车端状态 · ' + (actions[action]?.[0] || action));
  } catch (e) {
    if (current !== sequence) return;
    if (moving) leave('input');
    notifyUser('请求未确认 · ' + e.message + '，请核对车端状态', true);
  }
}
const review = $('review');
$('decline').onclick = () => review.close();
let expiry;
review.onclose = () => {
  clearTimeout(expiry);
  $('accept').onclick = null;
};
function request(action, extra = {}) {
  if (['stop', 'estop'].includes(action)) {
    if (review.open) review.close();
    lease = null;
    seeking = false;
    resetStick();
    send(action);
    return;
  }
  const ctx = context();
  const label =
    action === 'resumeMap' ? '对齐并续建 ' + extra.name + '，保留原件，保存时另存新图' : action === 'selectMap'
      ? '选择 ' + extra.name + ' 作为导航地图，下次定位加载'
      : action === 'goal'
        ? '导航至 (' + num(extra.x) + ', ' + num(extra.y) + ') m'
        : action === 'locateAt'
          ? '按位姿 (' + num(extra.x) + ', ' + num(extra.y) + ') m、朝向 ' +
            Math.round((extra.yaw * 180) / Math.PI) + '° 重定位，车需静止'
        : actions[action]?.[0] || '切换手动档';
  const warning = ['manual', 'follow', 'navigate', 'goal', 'gear', 'manualGear'].includes(action)
    ? '可能授权或引起实车运动。确认净空并准备现场急停。'
    : '将更改车端状态。';
  text('intent', label + '？');
  text('warning', warning + ' 15 秒内有效。');
  const seq = sequence;
  $('accept').onclick = () => {
    review.close();
    if (
      seq !== sequence ||
      !liveControl() ||
      document.hidden ||
      ctx.generation !== context().generation ||
      ctx.epoch !== context().epoch
    ) {
      notifyUser('状态已变化，请重新确认', true);
      return;
    }
    send(action, extra, ctx);
  };
  review.showModal();
  expiry = setTimeout(() => review.close(), 15000);
}
for (const b of all('[data-action]')) b.onclick = () => request(b.dataset.action);
$('go').onclick = () => {
  if (window.canNavigate() && points.length === 1)
    request('goal', { x: points[0][0], y: points[0][1], grid: map.id });
};
$('locateHere').onclick = () => {
  if (mode !== 'pose' || points.length !== 2 || window.canLocate()) return;
  const [a, b] = points;
  request('locateAt', { x: a[0], y: a[1], yaw: Math.atan2(b[1] - a[1], b[0] - a[0]), grid: map.id });
};
const directions = all('[data-dir]');
const keys = new Set();
const bindings = {
  KeyW: 'up',
  ArrowUp: 'up',
  KeyS: 'down',
  ArrowDown: 'down',
  KeyA: 'left',
  ArrowLeft: 'left',
  KeyD: 'right',
  ArrowRight: 'right',
};
let lease = null,
  seeking = false,
  releasing = false,
  lastTicket = null,
  lastDisplay = 0;
function paintKeys() {
  for (const b of directions) {
    b.disabled = !owner() || review.open;
    b.classList.toggle('pressed', !!press && b.dataset.dir === press.dir);
  }
  text(
    'manualinfo',
    press
      ? '按住行驶 · ' + press.label
      : owner()
        ? '已接管 · 松开归零'
        : seeking
          ? '等待接管回执'
          : '请先手动接管',
  );
}
function resetStick() {
  sequence++;
  keys.clear();
  press = null;
  paintKeys();
}
async function releaseStick() {
  if (!press) return;
  const ctx = lease;
  resetStick();
  if (!ctx) return;
  releasing = true;
  try {
    await send('release', {}, ctx);
  } finally {
    releasing = false;
  }
}
function inputReady() {
  return (
    owner() &&
    !releasing &&
    drawer.open &&
    !$('controlPanel').hidden &&
    !review.open &&
    !document.hidden &&
    document.hasFocus()
  );
}
function drive(id, y, x) {
  const dir = y + ',' + x;
  const label = directions.find((b) => b.dataset.dir === dir).lastChild.textContent;
  press = { id, steer: x, throttle: y * 0.7, dir, label };
  paintKeys();
  pump();
}
for (const b of directions) {
  b.oncontextmenu = (e) => e.preventDefault();
  b.onpointerdown = (e) => {
    if (!inputReady() || press || e.button !== 0 || !e.isPrimary) return;
    e.preventDefault();
    b.setPointerCapture(e.pointerId);
    drive(e.pointerId, ...b.dataset.dir.split(',').map(Number));
  };
  b.onpointermove = (e) => {
    if (e.pointerId !== press?.id) return;
    const r = b.getBoundingClientRect();
    if (
      !(e.buttons & 1) ||
      e.clientX < r.left ||
      e.clientX > r.right ||
      e.clientY < r.top ||
      e.clientY > r.bottom
    )
      releaseStick();
  };
  b.onlostpointercapture =
    b.onpointercancel =
    b.onpointerup =
      (e) => {
        if (press?.id === e.pointerId) releaseStick();
      };
}
function keyboard() {
  const held = new Set([...keys].map((k) => bindings[k]));
  const y = Number(held.has('up')) - Number(held.has('down'));
  const x = Number(held.has('left')) - Number(held.has('right'));
  if (!y) {
    if (press) releaseStick();
    return;
  }
  drive('keyboard', y, x);
}
window.addEventListener('keydown', (e) => {
  if (!inputReady() || e.target.matches('input,textarea,select,[contenteditable]')) return;
  if (e.code === 'Space') {
    e.preventDefault();
    keys.clear();
    releaseStick();
    return;
  }
  if (!(e.code in bindings) || e.altKey || e.ctrlKey || e.metaKey) return;
  e.preventDefault();
  if (e.repeat || (press && press.id !== 'keyboard')) return;
  keys.add(e.code);
  keyboard();
});
window.addEventListener('keyup', (e) => {
  if (!keys.delete(e.code) || press?.id !== 'keyboard') return;
  if (!inputReady()) releaseStick();
  else keyboard();
});
function leave(cause) {
  if (review.open) review.close();
  const ctx = lease;
  seeking = false;
  lease = null;
  resetStick();
  if (ctx) send('leave', { cause }, ctx);
}
drawer.onclose = () => leave('close');
window.addEventListener('blur', () => leave('blur'));
window.addEventListener('pagehide', () => leave('hidden'));
document.addEventListener('visibilitychange', () => {
  if (document.hidden) leave('hidden');
});

// Read the relay's bound session independently of the slower map and telemetry polling.
async function pump() {
  if (
    sending ||
    releasing ||
    (!seeking && !lease) ||
    document.hidden ||
    !drawer.open ||
    $('controlPanel').hidden
  )
    return;
  const seq = sequence;
  sending = true;
  try {
    const t = await (await fetch('/ticket', { signal: AbortSignal.timeout(150) })).json();
    if (seq !== sequence) return;
    if (!t.ticket || t.owner !== client || !t.manualContext) {
      if (lease) leave('input');
      return;
    }
    if (lease && (lease.generation !== t.manualContext.generation || lease.epoch !== t.manualContext.epoch)) {
      leave('input');
      return;
    }
    if (!lease || owner()) lastDisplay = performance.now();
    if (performance.now() - lastDisplay > 800) {
      leave('display');
      return;
    }
    lease = t.manualContext;
    seeking = false;
    if (t.ticket === lastTicket) return;
    lastTicket = t.ticket;
    if (press && !inputReady()) {
      releaseStick();
      return;
    }
    await send(
      press ? 'drive' : 'pulse',
      press ? { throttle: press.throttle, steer: press.steer } : {},
      lease,
      t.ticket,
    );
  } catch (e) {
    if (seq === sequence && lease) leave('input');
  } finally {
    sending = false;
  }
}
setInterval(pump, 45);
