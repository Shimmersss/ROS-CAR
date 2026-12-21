'use strict';
const $ = (id) => document.getElementById(id);
const put = (id, t) => ($(id).textContent = t);
const get = async (path) => {
  const r = await fetch(path, { signal: AbortSignal.timeout(3000) });
  if (!r.ok) throw Error();
  return r.json();
};
const names = {
  idle: '准备就绪',
  starting: '正在连接车端',
  recording: '● 采集中',
  finishing: '正在保存录包',
  copying: '正在传回电脑',
  analyzing: '正在分析',
  done: '分析完成',
  recover: '需要恢复采集',
  error: '未完成',
};
let task = null,
  busy = false,
  version = '';
async function show() {
  const n = $('history').value;
  $('result').hidden = true;
  if (!n) {
    put('diagnosis', '还没有记录。完成采集后，结果会显示在这里。');
    return;
  }
  const d = await get('/' + n + '/summary');
  if (n !== $('history').value) return;
  const stops = d.stops.filter((s) => s.valid && Number.isFinite(s.residual_m));
  const bs = stops.filter((s) => s.steady_straight && Number.isFinite(s.b_to_stop_m));
  put(
    'diagnosis',
    (d.synthetic ? '合成数据 · ' : '') +
      d.duration +
      ' 秒 · ' +
      (!d.counts['/odom']
        ? '未收到轮速，无法分析'
        : d.peak === 0
          ? '全程静止，没有制动或转弯样本'
          : !stops.length && !d.arcs.length
            ? '未检测到有效制动或稳定转弯'
            : '轮速峰值 ' + (d.peak ?? 0).toFixed(2) + ' m/s'),
  );
  put(
    'brake',
    stops.length ? (100 * Math.max(...stops.map((s) => s.residual_m))).toFixed(1) + ' cm' : '未测到',
  );
  const groups = [0.1, 0.3, 0.5].map((v) => {
    const group = stops.filter((s) => s.steady_straight && Math.abs(s.approach_mps - v) <= v * 0.1);
    const max = group.length ? '，最大 ' + (100 * Math.max(...group.map((s) => s.residual_m))).toFixed(1) + ' cm' : '';
    return v.toFixed(2) + ' m/s ' + group.length + ' 次' + max;
  });
  put('samples', stops.length + ' 次有效停车');
  for (const side of ['left', 'right']) {
    const a = d.arcs
      .filter((s) => s.side === side)
      .map((s) => s.wheel_radius_m)
      .sort((x, y) => x - y);
    const i = Math.floor(a.length / 2);
    put(side, a.length ? ((a[i] + a[Math.floor((a.length - 1) / 2)]) / 2).toFixed(2) + ' m' : '未测到');
    put(side[0] + 'c', a.length + ' 段稳定转弯');
  }
  put(
    'buttons',
    '直线前进归零后余移（含松杆） · ' + groups.join(' / ') + '。' + (bs.length
      ? 'B 键直线制动 ' + bs.length + ' 次，分速度统计见报告。'
      : d.counts['/joy']
        ? '无匹配的 B 键记录，不影响余移统计。'
        : '未录到实体手柄输入，无法测量 B 键到停车的距离。'),
  );
  put(
    'counts',
    '轮速 ' +
      (d.counts['/odom'] || 0) +
      ' 帧　定位 ' +
      (d.counts['/navigation/lio_odom'] || 0) +
      ' 帧　雷达 ' +
      (d.counts['/scan'] || 0) +
      ' 帧',
  );
  $('plot').src = '/' + n + '/trajectory.png';
  $('report').href = '/' + n + '/README.md';
  $('json').href = '/' + n + '/report.json';
  $('result').hidden = false;
}
$('history').onchange = () => show().catch(() => put('diagnosis', '结果读取失败'));
async function refresh() {
  const t = await get('/status');
  if (busy) return;
  task = t;
  const end = ['recording', 'recover'].includes(t.phase),
    can = end || ['idle', 'done', 'error'].includes(t.phase);
  put('phase', names[t.phase]);
  put('resultTitle', end || !can ? '上次采集结果' : '采集结果');
  put('clock', [Math.floor(t.elapsed / 60), t.elapsed % 60].map((v) => String(v).padStart(2, '0')).join(':'));
  $('action').disabled = !can;
  $('action').classList.toggle('end', end);
  put(
    'action',
    !can
      ? '请稍候…'
      : end
        ? t.phase === 'recover'
          ? '结束并重试取回'
          : '结束并分析'
        : t.phase === 'done'
          ? '再次采集'
          : '开始采集',
  );
  put(
    'hint',
    t.detail ||
      (t.phase === 'recording'
        ? '采集已启动。关闭页面不会停止录制。'
        : can
          ? '点击开始后，等待页面显示「采集中」。'
          : '正在处理，不必重复点击。'),
  );
  const key = t.phase + t.name;
  if (version !== key) {
    const list = await get('/history');
    $('history').replaceChildren(
      ...list.map(
        (s) =>
          new Option(
            s.slice(8, 12) +
              '-' +
              s.slice(12, 14) +
              '-' +
              s.slice(14, 16) +
              '  ' +
              s.slice(17, 19) +
              ':' +
              s.slice(19, 21) +
              ':' +
              s.slice(21, 23),
            s,
          ),
      ),
    );
    $('history').hidden = !list.length;
    await show();
    version = key;
  }
}
$('action').onclick = async () => {
  if (!task || busy) return;
  busy = true;
  $('action').disabled = true;
  const action = ['recording', 'recover'].includes(task.phase) ? 'finish' : 'start';
  try {
    const r = await fetch('/record', {
      method: 'POST',
      headers: { 'X-Calibration': '1', 'Content-Type': 'application/json' },
      body: JSON.stringify({ name: task.name, action }),
      signal: AbortSignal.timeout(4000),
    });
    if (!r.ok) throw Error();
  } catch {
    put('hint', '操作未确认，正在重新查询…');
  } finally {
    busy = false;
    await refresh();
  }
};
async function tick() {
  try {
    await refresh();
  } catch {
    put('phase', '本机服务连接中断');
    $('action').disabled = true;
  }
  try {
    const l = await get('/live');
    put(
      'live',
      Number.isFinite(l.speed)
        ? '当前轮速 ' +
            l.speed.toFixed(2) +
            ' m/s　·　' +
            (l.auth?.startsWith('ARMED')
              ? '车辆已授权'
              : l.auth === 'DISARMED'
                ? '未授权'
                : l.auth || '授权未知') +
            '　·　定位 ' +
            (l.lio ? '在线' : '未就绪') +
            '　·　雷达 ' +
            (l.scan ? '在线' : '暂无显示')
        : '暂无实时轮速 · 请检查车端连接',
    );
  } catch {
    put('live', '实时状态不可用');
  }
  setTimeout(tick, 800);
}
tick();
