'use strict';
const data = JSON.parse(document.getElementById('replay-data').textContent);
const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (text != null) n.textContent = text;
  return n;
};
const btn = (text, fn, title) => {
  const b = el('button', '', text);
  b.type = 'button';
  b.onclick = fn;
  if (title) b.title = title;
  return b;
};
const pad = (v) => String(v).padStart(2, '0');
function clock(ms, precise = false) {
  ms = Math.max(0, Math.round(ms));
  const s = Math.floor(ms / 1000);
  return (
    pad(Math.floor(s / 60)) +
    ':' +
    pad(s % 60) +
    (precise ? '.' + String(ms % 1000).padStart(3, '0') : '')
  );
}
const seconds = (ms) => (ms / 1000).toFixed(3).replace(/\.?0+$/, '') + ' s';
const happened = (ms, t) => ms != null && ms <= t;
const palette = ['#0f6cbd', '#167361', '#774baa', '#ad415a'];
const fleet = data.cars.map((car, i) => {
  const digits = /^fork-0*(\d+)$/.exec(car.id);
  return {
    car,
    label: digits ? pad(digits[1]) + ' 号车' : car.id,
    color: palette[i % palette.length]
  };
});
const carsById = new Map(fleet.map((c) => [c.car.id, c]));
const ordersById = new Map(data.orders.map((o) => [o.id, o]));
const nameOf = (id) => carsById.get(id)?.label || id || '待分配';
const stops = [...data.stops]
  .filter((s) => !s.beforeStart)
  .sort((a, b) => a.startMs - b.startMs || a.vehicle.localeCompare(b.vehicle));
const byDuration = [...stops].sort(
  (a, b) => b.endMs - b.startMs - (a.endMs - a.startMs) || a.startMs - b.startMs
);
const waitAt = (id, t) => data.stops.find((s) => s.vehicle === id && s.startMs <= t && t < s.endMs);
const blockEvents = new Map();
const standbyEvents = new Map(fleet.map((c) => [c.car.id, []]));
for (const e of data.events) {
  if (e.kind === 'blocked' || e.kind === 'resumed') {
    if (!blockEvents.has(e.task)) blockEvents.set(e.task, []);
    blockEvents.get(e.task).push(e);
  }
  if (e.kind === 'standby') standbyEvents.get(e.vehicle).push(e);
}
function reasonAt(id, t) {
  const e = blockEvents.get(id)?.findLast((e) => e.timeMs <= t);
  return e?.kind === 'blocked' ? e.reason : null;
}
function jobAt(id, t) {
  return data.orders.find(
    (o) => o.car === id && happened(o.assigned, t) && !happened(o.cleared, t)
  );
}
function status(o, t) {
  if (t < o.release) return '未到单';
  if (happened(o.cleared, t)) return '已离站';
  if (happened(o.delivered, t)) return '已卸货';
  if (reasonAt(o.id, t)) return '受阻';
  if (happened(o.picked, t)) return '载货执行';
  return happened(o.assigned, t) ? '取货中' : '待派单';
}
const kinds = { drive: '行驶', turn: '转向', wait: '停车', pickup: '装载', dropoff: '卸载' };
const standbyLabels = {
  returning: '回泊',
  yielding: '让行',
  waiting_for_standby: '待分配泊位',
  return_blocked: '回泊受阻',
  parked: '已停靠'
};
function standbyName(node) {
  return (data.standbyPoints[node] === 'charge' ? '充电点 ' : '停车点 ') + node;
}
const state = {
  t: 0,
  tab: 'fleet',
  car: fleet[0]?.car.id,
  order: null,
  stop: null,
  playing: false,
  speed: 1,
  follow: false,
  panelKey: ''
};
const map = new RoadMap($('map'), data, (id) => selectCar(id, true));
const areaContext = document.createElement('canvas').getContext('2d', { willReadFrequently: true });
map.onCameraInput = () => follow(false);
function follow(value) {
  state.follow = Boolean(value && state.car);
  $('follow').setAttribute('aria-pressed', String(state.follow));
}
function carStates(t) {
  return fleet.map((c) => {
    const pose = map.pose(c.car, t),
      job = jobAt(c.car.id, t),
      stopped = waitAt(c.car.id, t),
      standby = standbyEvents.get(c.car.id).findLast((e) => e.timeMs <= t);
    let activity = job ? '等待' : '待命';
    if (pose.step) activity = kinds[pose.step.kind];
    if (stopped) activity = stopped.beforeStart ? '等待出发' : '停车';
    if (!job && standby?.standbyStatus) activity = standbyLabels[standby.standbyStatus];
    const waiting = stopped || !pose.step || pose.step.kind === 'wait';
    return {
      ...c,
      pose,
      job,
      stopped,
      standby,
      activity,
      reason: job ? (waiting ? reasonAt(job.id, t) : null) : standby?.standbyReason,
      loaded: job && happened(job.picked, t) && !happened(job.delivered, t)
    };
  });
}
function carLocation(car) {
  return car.pose.node || car.pose.step.src + ' → ' + car.pose.step.dst;
}
function pallet(o, t) {
  if (t < o.release) return '尚未到单';
  if (happened(o.delivered, t)) return '放货位 ' + o.dropoff;
  if (!happened(o.picked, t)) return '取货位 ' + o.pickup;
  const c = carsById.get(o.car);
  return nameOf(o.car) + ' · ' + carLocation({ pose: map.pose(c.car, t) });
}
function describe(reason) {
  if (!reason) return '该等待区间未记录具体占用方';
  const [kind, ...parts] = (reason.resource || '').split(':');
  const resource =
    ({ edge: '路段 ', node: '节点 ', station: '工位 ' }[kind] || '') +
    parts.join(':').replace('>', ' → ');
  if (reason.owner) {
    const car = nameOf(reason.owner);
    if (reason.reason === 'dead_end_occupied')
      return '在巷外等待 ' + car + ' 完全驶离单口巷道 · ' + resource;
    if (reason.reason === 'oncoming_no_turn_lane')
      return '等待对向车辆 ' + car + ' 驶离禁原地旋转通道 · ' + resource;
    if (reason.reason === 'would_lock_aisle')
      return '待 ' + car + ' 驶离' + resource + '，避免堵死通道';
    if (reason.from_ms != null)
      return (
        '等待 ' +
        car +
        ' 通过' +
        resource +
        '的重叠子段（' +
        clock(reason.from_ms, true) +
        ' – ' +
        clock(reason.until, true) +
        '）'
      );
    return '等待 ' + car + '释放' + resource;
  }
  const labels = {
    no_directed_route: '暂无可达路线',
    no_station_exit: '工位出口不可用',
    no_aisle_exit: '暂无完整的驶离巷道路线',
    no_standby_point: '暂无可用且可到达的待命点',
    temporarily_closed: '资源临时关闭',
    waiting_for_lower_cost_route: '等待更低代价的路线'
  };
  return (labels[reason.reason] || reason.reason) + (resource ? ' · ' + resource : '');
}
function fitFleet() {
  follow(false);
  map.fit(map.state.cars.flatMap(viewPoints), 20, 14);
}
function viewPoints(c) {
  return c.preview.tip ? [c.pose.p, c.preview.tip] : [c.pose.p];
}
function fitStop(s) {
  const t = state.t,
    why = reasonAt(s.task, recordTime(s, t));
  const pts = [
    map.points[s.node],
    map.pose(carsById.get(s.vehicle).car, t).p,
    ...map.resourcePoints(why?.resource)
  ];
  const peer = carsById.get(why?.owner);
  if (peer) pts.push(map.pose(peer.car, t).p);
  map.fit(pts, 25, 15);
}
function selectStop(s, focus = true) {
  if (!s) return;
  pause();
  follow(false);
  state.tab = 'stops';
  state.stop = s;
  state.car = s.vehicle;
  state.order = s.task;
  seek(s.startMs);
  if (focus) fitStop(s);
  revealSelectedRow();
}
function revealSelectedRow() {
  const list = $('list'),
    row = list.querySelector('[aria-pressed="true"]');
  if (row) {
    const item = row.getBoundingClientRect(),
      box = list.getBoundingClientRect();
    if (item.top < box.top) list.scrollTop += item.top - box.top;
    else if (item.bottom > box.bottom) list.scrollTop += item.bottom - box.bottom;
  }
}
function selectCar(id, focus) {
  state.tab = 'fleet';
  state.car = id;
  state.stop = null;
  state.order = null;
  render();
  if (focus) map.fit(viewPoints(map.state.cars.find((c) => c.car.id === id)), 16, 9);
}
function selectOrder(o) {
  pause();
  follow(false);
  state.tab = 'orders';
  state.stop = null;
  state.order = o.id;
  render();
  const pts = [map.points[o.pickup], map.points[o.dropoff]];
  if (state.car) pts.push(map.pose(carsById.get(state.car).car, state.t).p);
  map.fit(pts, 22, 13);
}
function switchTab(tab) {
  state.tab = tab;
  state.panelKey = '';
  if (tab === 'stops' && byDuration.length) {
    selectStop(state.stop || byDuration[0]);
    return;
  }
  if (tab === 'fleet' && !state.car) state.car = fleet[0]?.car.id;
  if (tab === 'orders' && !state.order)
    state.order = jobAt(state.car, state.t)?.id || data.orders[0]?.id;
  render();
}
function pairList(items) {
  const dl = el('dl', 'pairs');
  for (const [k, v] of items) dl.append(el('dt', '', k), el('dd', '', v));
  return dl;
}
function row(label, id, end, active, action, extra = '') {
  const b = btn('', action);
  b.className = 'row';
  b.setAttribute('aria-pressed', String(active));
  const c = carsById.get(id);
  if (c) {
    const dot = el('i', 'dot');
    dot.style.setProperty('--car', c.color);
    b.append(dot);
  }
  b.append(el('span', 'rname', label));
  if (extra) b.append(el('span', 'rid', extra));
  b.append(el('span', 'rend', end));
  return b;
}
function title(text, suffix) {
  const h = el('h3', '', text);
  if (suffix) h.append(el('small', '', suffix));
  return h;
}
function recordTime(s, t) {
  return Math.min(s.endMs - 1, Math.max(t, s.startMs));
}
function recordDetail(s) {
  const t = recordTime(s, state.t),
    why = reasonAt(s.task, t),
    o = ordersById.get(s.task);
  const jump = el('div', 'jumps');
  function showMapOnPhone() {
    if (matchMedia('(max-width: 680px)').matches) $('mapStage').scrollIntoView({ block: 'center' });
  }
  jump.append(
    btn('定位停车', () => {
      selectStop(s);
      showMapOnPhone();
    })
  );
  jump.append(
    btn('回看前 5 秒', () => {
      pause();
      follow(false);
      seek(Math.max(0, s.startMs - 5000));
      fitStop(s);
      showMapOnPhone();
      togglePlay();
    })
  );
  if (why?.owner && carsById.has(why.owner))
    jump.append(
      btn('查看占用车', () => {
        pause();
        seek(recordTime(s, state.t));
        selectCar(why.owner, true);
      })
    );
  return [
    title(nameOf(s.vehicle) + ' · ' + s.task, seconds(s.endMs - s.startMs)),
    el('div', 'reason', describe(why)),
    pairList([
      ['停车区间', clock(s.startMs, true) + ' – ' + clock(s.endMs, true)],
      ['停车节点', s.node],
      ['当时托盘', o.pallet + ' · ' + pallet(o, t)]
    ]),
    jump
  ];
}
function orderDetail(o, t) {
  if (!o) return [el('p', 'empty', '本次回放暂无订单')];
  const jumps = el('div', 'jumps');
  for (const [text, ms] of [
    ['到单', o.release],
    ['取货', o.picked],
    ['卸货', o.delivered],
    ['离站', o.cleared]
  ]) {
    const b = btn(
      text,
      () => {
        pause();
        seek(ms);
      },
      ms == null ? '当前记录内尚未发生' : clock(ms, true)
    );
    b.disabled = ms == null || ms > data.end;
    jumps.append(b);
  }
  const out = [
    title(o.id + ' · ' + o.pallet, status(o, t)),
    pairList([
      ['取货', o.pickupBin === o.pickup ? o.pickup : o.pickupBin + ' · ' + o.pickup],
      ['放货', o.dropoffBin === o.dropoff ? o.dropoff : o.dropoffBin + ' · ' + o.dropoff],
      ['托盘位置', pallet(o, t)]
    ])
  ];
  const why = reasonAt(o.id, t);
  if (status(o, t) === '受阻') out.push(el('div', 'reason', describe(why)));
  out.push(jumps);
  return out;
}
function buildPanel(cars) {
  const t = state.t,
    tab = state.tab;
  for (const b of document.querySelectorAll('[data-tab]'))
    b.setAttribute('aria-pressed', String(b.dataset.tab === tab));
  $('sort').hidden = tab !== 'stops';
  const list = $('list'),
    detail = $('detail'),
    top = list.scrollTop;
  let rows = [],
    info = [];
  if (tab === 'stops') {
    $('listTitle').textContent = '途中停车记录';
    const sorted = $('sort').value === 'duration' ? byDuration : stops;
    rows = sorted.map((s) =>
      row(
        nameOf(s.vehicle),
        s.vehicle,
        seconds(s.endMs - s.startMs),
        state.stop === s,
        () => selectStop(s),
        s.task + ' · ' + clock(s.startMs)
      )
    );
    info = state.stop ? recordDetail(state.stop) : [el('p', 'empty', '回放区间内没有途中停车')];
  } else if (tab === 'fleet') {
    $('listTitle').textContent = '当前车辆状态';
    rows = cars.map((c) =>
      row(
        c.label,
        c.car.id,
        c.activity,
        state.car === c.car.id,
        () => selectCar(c.car.id, true),
        c.job?.id || c.standby?.standbyNode || '空车'
      )
    );
    const c = cars.find((c) => c.car.id === state.car);
    if (c) {
      const items = [
        ['当前位置', carLocation(c)],
        ['执行任务', c.job?.id || '无'],
        ['托盘', c.loaded ? c.job.pallet : '空载']
      ];
      const target = c.standby?.standbyNode;
      if (target) items.push(['待命点', standbyName(target)]);
      info = [title(c.label, c.activity), pairList(items)];
      if (c.reason || c.stopped) info.push(el('div', 'reason', describe(c.reason)));
      if (c.job) {
        const j = el('div', 'jumps');
        j.append(btn('查看任务', () => selectOrder(c.job)));
        info.push(j);
      } else if (target && c.pose.node !== target) {
        const j = el('div', 'jumps');
        j.append(
          btn('定位待命点', () => {
            follow(false);
            map.fit([map.points[target]], 12, 8);
          })
        );
        info.push(j);
      }
    } else info = [el('p', 'muted', '选择车辆查看当前位置')];
  } else {
    $('listTitle').textContent = '搬运任务';
    rows = data.orders.map((o) =>
      row(
        o.id,
        happened(o.assigned, t) ? o.car : null,
        status(o, t),
        o.id === state.order,
        () => selectOrder(o),
        happened(o.assigned, t) ? nameOf(o.car) : ''
      )
    );
    info = orderDetail(ordersById.get(state.order), t);
  }
  list.replaceChildren(...rows);
  list.scrollTop = top;
  detail.replaceChildren(...info);
}
function drawTicks() {
  const end = data.end || 1,
    ticks = $('ticks');
  const steps = [1000, 2000, 5000, 10000, 15000, 30000, 60000, 120000, 300000, 600000, 1800000];
  const width = ticks.clientWidth,
    count = Math.max(2, Math.min(8, Math.floor(width / 80)));
  const tick = steps.find((v) => end / v <= count) || Math.ceil(end / count);
  const marks = [0];
  for (let ms = tick; ms < end && ((end - ms) / end) * width >= 58; ms += tick) marks.push(ms);
  if (data.end) marks.push(end);
  ticks.replaceChildren();
  for (const ms of marks) {
    const span = el('span', '', clock(ms));
    span.style.left = (ms / end) * 100 + '%';
    ticks.append(span);
  }
}
function makeTimeline() {
  const end = data.end || 1;
  new ResizeObserver(drawTicks).observe($('trackArea'));
  fleet.forEach((c) => {
    const b = btn(c.label, () => selectCar(c.car.id, true));
    $('laneLabels').append(b);
    const lane = el('div', 'lane');
    lane.dataset.car = c.car.id;
    lane.style.setProperty('--car', c.color);
    const rail = el('div', 'rail');
    function add(kind, from, to) {
      const l = Math.min(end, from),
        r = Math.min(end, to);
      if (r <= l) return;
      const s = el('i', 'seg ' + kind);
      s.style.left = (l / end) * 100 + '%';
      s.style.width = ((r - l) / end) * 100 + '%';
      if (kind === 'wait') {
        s.dataset.start = from;
        s.title = c.label + ' · 停车 ' + seconds(to - from) + ' · ' + clock(from, true);
      }
      rail.append(s);
    }
    for (const a of c.car.actions)
      if (a.kind !== 'wait')
        add(
          a.standby && a.kind === 'drive'
            ? 'return'
            : { pickup: 'service', dropoff: 'service' }[a.kind] || a.kind,
          a.start,
          a.end
        );
    for (const s of data.stops)
      if (s.vehicle === c.car.id) add(s.beforeStart ? 'prestart' : 'wait', s.startMs, s.endMs);
    lane.append(rail);
    $('lanes').append(lane);
  });
}
function render() {
  const t = state.t,
    cars = carStates(t),
    horizon = $('horizon').value;
  const showSweep = $('sweep').getAttribute('aria-pressed') === 'true';
  const showReservation = $('reservation').getAttribute('aria-pressed') === 'true';
  if (state.tab === 'orders') {
    const o = ordersById.get(state.order);
    state.car = o && happened(o.assigned, t) ? o.car : null;
    if (!state.car) follow(false);
  }
  $('follow').disabled = !state.car;
  const selected = cars.find((c) => c.car.id === state.car);
  for (const c of cars) {
    const segments = upcomingMotion(c.car, c.job, t, horizon, data.end, c.standby?.standbyNode);
    c.preview = buildPreview(map, segments, showSweep, showReservation && c === selected);
  }
  const job = state.tab === 'orders' ? ordersById.get(state.order) : selected?.job;
  const why = state.tab === 'orders' && job ? reasonAt(job.id, t) : selected?.reason;
  map.state = {
    cars,
    t,
    selected: state.car,
    owner: why?.owner,
    resource: why?.resource,
    job
  };
  $('laterKey').hidden = horizon === 'issued';
  $('sweepKey').hidden = !showSweep;
  const moving = cars.filter((c) => c.pose.step?.kind === 'drive').length;
  const waiting = cars.filter(
    (c) => c.stopped || ['等待', '回泊受阻', '待分配泊位'].includes(c.activity)
  ).length;
  const parked = cars.filter((c) => c.standby?.standbyStatus === 'parked').length;
  $('mapStatus').textContent =
    data.map +
    ' · ' +
    moving +
    ' 行驶 · ' +
    waiting +
    ' 等待' +
    (Object.keys(data.standbyPoints).length ? ' · ' + parked + ' 停靠' : '');
  const part = selected?.preview.parts[0];
  $('areaReadout').textContent = showSweep && selected ? sweepReadout(selected, part, t) : '';
  if (state.follow && selected) {
    const [x, y] = map.screen(selected.pose.p);
    if (x < map.w * 0.27 || x > map.w * 0.73 || y < map.h * 0.25 || y > map.h * 0.75) {
      [map.cx, map.cy] = selected.pose.p;
      map.dirty = true;
    }
  }
  map.draw();
  $('clock').textContent = clock(t, true);
  $('inspectClock').textContent = clock(t, true);
  $('scrub').value = Math.round(t);
  $('scrub').setAttribute('aria-valuetext', clock(t, true));
  $('cursor').style.left = (data.end ? (t / data.end) * 100 : 0) + '%';
  $('prev').disabled = !stops.some((s) => s.startMs < t);
  $('next').disabled = !stops.some((s) => s.startMs > t);
  for (const l of $('lanes').children) l.classList.toggle('sel', l.dataset.car === state.car);
  const record = state.stop;
  const key = JSON.stringify([
    state.tab,
    state.car,
    state.order,
    record?.startMs,
    $('sort').value,
    cars.map((c) => [
      c.pose.step?.start,
      c.pose.node,
      c.activity,
      c.job?.id,
      c.loaded,
      c.stopped?.startMs,
      c.standby?.timeMs
    ]),
    data.orders.map((o) => status(o, t)),
    why,
    record && reasonAt(record.task, recordTime(record, t))
  ]);
  if (key !== state.panelKey) {
    state.panelKey = key;
    buildPanel(cars);
  }
}
function sweepReadout(car, part, t) {
  if (!part) return car.label + ' · 前方暂无移动';
  const { action, from, geometry } = part;
  const route = action.kind === 'turn' ? '转向 ' + action.src : action.src + ' → ' + action.dst;
  const phase = from > t ? '下一段 ' : '当前段 ';
  return (
    car.label +
    ' · ' +
    phase +
    route +
    ' · 扫掠约 ' +
    sweepArea(areaContext, geometry).toFixed(1) +
    ' m²'
  );
}
function seek(ms) {
  state.t = Math.max(0, Math.min(data.end, Math.round(ms)));
  render();
}
let frame = 0;
function pause() {
  state.playing = false;
  cancelAnimationFrame(frame);
  $('play').replaceChildren(el('span', '', '▶'), document.createTextNode(' 播放'));
  $('play').setAttribute('aria-label', '播放');
}
function togglePlay() {
  if (state.playing) {
    pause();
    return;
  }
  if (!data.end) return;
  if (state.t >= data.end) seek(0);
  state.playing = true;
  let lastTime = performance.now(),
    playhead = state.t;
  $('play').replaceChildren(el('span', '', 'Ⅱ'), document.createTextNode(' 暂停'));
  $('play').setAttribute('aria-label', '暂停');
  function tick(now) {
    playhead += (now - lastTime) * state.speed;
    lastTime = now;
    seek(playhead);
    if (state.t >= data.end) pause();
    else frame = requestAnimationFrame(tick);
  }
  frame = requestAnimationFrame(tick);
}
for (const b of document.querySelectorAll('[data-tab]')) b.onclick = () => switchTab(b.dataset.tab);
$('sort').onchange = () => {
  render();
  revealSelectedRow();
};
$('horizon').onchange = render;
$('nodeNames').onclick = () => {
  map.showNodeNames = !map.showNodeNames;
  $('nodeNames').setAttribute('aria-pressed', String(map.showNodeNames));
  map.dirty = true;
  map.draw();
};
for (const id of ['sweep', 'reservation']) {
  $(id).onclick = () => {
    $(id).setAttribute('aria-pressed', String($(id).getAttribute('aria-pressed') !== 'true'));
    render();
  };
}
$('follow').onclick = () => {
  follow(!state.follow);
  if (state.follow && state.car)
    map.fit(viewPoints(map.state.cars.find((c) => c.car.id === state.car)), 16, 9);
};
$('fitFleet').onclick = fitFleet;
$('fitMap').onclick = () => {
  follow(false);
  map.fit(Object.values(map.points));
};
$('zoomIn').onclick = () => map.zoom(1.5);
$('zoomOut').onclick = () => map.zoom(1 / 1.5);
$('speed').onchange = (e) => {
  state.speed = Number(e.target.value);
};
$('play').onclick = togglePlay;
$('prev').onclick = () => selectStop(stops.findLast((s) => s.startMs < state.t));
$('next').onclick = () => selectStop(stops.find((s) => s.startMs > state.t));
function seekFleet(t) {
  pause();
  follow(false);
  state.stop = null;
  state.tab = 'fleet';
  state.order = null;
  state.car ??= fleet[0]?.car.id;
  seek(t);
  fitFleet();
}
$('rewind').onclick = () => seekFleet(0);
$('toEnd').onclick = () => seekFleet(data.end);
$('scrub').max = data.end;
$('scrub').oninput = (e) => {
  pause();
  seek(Number(e.target.value));
};
let dragging = false;
function trackSeek(e) {
  const rect = $('lanes').getBoundingClientRect();
  const marker = e.target.closest('.seg.wait');
  const t = marker
      ? Number(marker.dataset.start)
      : Math.round(((e.clientX - rect.left) / rect.width) * data.end),
    wait = waitAt(state.car, t);
  state.stop = wait && !wait.beforeStart ? wait : null;
  state.tab = state.stop ? 'stops' : 'fleet';
  state.order = state.stop?.task;
  seek(t);
}
$('lanes').onpointerdown = (e) => {
  const lane = e.target.closest('.lane');
  if (!lane) return;
  pause();
  follow(false);
  state.car = lane.dataset.car;
  state.tab = 'fleet';
  state.stop = null;
  dragging = true;
  $('lanes').setPointerCapture(e.pointerId);
  trackSeek(e);
};
$('lanes').onpointermove = (e) => {
  if (dragging) trackSeek(e);
};
$('lanes').onpointerup = () => {
  dragging = false;
  if (state.stop) {
    fitStop(state.stop);
    revealSelectedRow();
  }
};
$('lanes').onpointercancel = () => {
  dragging = false;
};
$('help').onclick = () => {
  pause();
  $('guide').showModal();
};
$('closeHelp').onclick = () => $('guide').close();
document.addEventListener('keydown', (e) => {
  if ($('guide').open || e.altKey || e.ctrlKey || e.metaKey || e.target.tagName === 'SELECT')
    return;
  if (e.code === 'Space' && e.target.tagName !== 'BUTTON') {
    e.preventDefault();
    togglePlay();
  }
  if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
    e.preventDefault();
    pause();
    seek(state.t + (e.key === 'ArrowLeft' ? -1 : 1) * (e.shiftKey ? 10000 : 1000));
  }
  if (e.key === 'Home' || e.key === 'End') {
    e.preventDefault();
    pause();
    seek(e.key === 'Home' ? 0 : data.end);
  }
});
document.addEventListener('visibilitychange', () => {
  if (document.hidden) pause();
});
$('scene').textContent =
  data.map + '  /  ' + fleet.length + ' 台叉车  /  ' + data.orders.length + ' 个搬运任务';
$('durationStat').textContent = clock(data.end);
$('stopsStat').append(String(data.metrics.stopCount), el('small', '', '次'));
$('waitStat').append((data.metrics.travelWaitMs / 1000).toFixed(3), el('small', '', '车秒'));
$('stopCount').textContent = stops.length;
$('carCount').textContent = fleet.length;
$('jobCount').textContent = data.orders.length;
$('timeEnd').textContent = '/ ' + clock(data.end, true);
$('play').disabled = data.end === 0;
for (const c of fleet) {
  const b = btn('', () => selectCar(c.car.id, true));
  b.style.setProperty('--car', c.color);
  b.append(el('i', 'dot'), c.label);
  $('fleetKey').append(b);
}
makeTimeline();
$('returnKey').hidden = !data.cars.some((c) =>
  c.actions.some((a) => a.standby && a.kind === 'drive')
);
if (data.stops.some((s) => s.beforeStart)) $('prestartKey').hidden = false;
render();
fitFleet();
