/* The map is drawn in metres. The quiet base layer is cached between camera changes. */
const overlaps = (a, b) => a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;

function appendArrow(path, [x, y], heading, size) {
  const dx = Math.cos(heading) * size,
    dy = Math.sin(heading) * size;
  path.moveTo(x - dx - dy * 0.6, y - dy + dx * 0.6);
  path.lineTo(x, y);
  path.lineTo(x - dx + dy * 0.6, y - dy - dx * 0.6);
}

class RoadMap {
  constructor(canvas, data, pickCar) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.base = document.createElement('canvas');
    this.points = data.nodes;
    this.standbyPoints = data.standbyPoints;
    this.showNodeNames = false;
    const types = new Set(data.stations);
    this.nodeLabels = [
      ...Object.keys(this.standbyPoints),
      ...Object.keys(this.points).filter((name) => !types.has(name) && !this.standbyPoints[name]),
      ...data.stations.filter((name) => !this.standbyPoints[name])
    ];
    this.bodySize = data.bodySize;
    this.envelopes = data.envelopes.map(([first, ...rest]) => {
      const path = new Path2D();
      path.moveTo(...first);
      for (const p of rest) path.lineTo(...p);
      path.closePath();
      return path;
    });
    this.hatches = new Map();
    this.edges = new Map();
    this.roads = new Path2D();
    this.stations = new Path2D();
    this.directionMarks = [];
    this.dirty = true;
    this.cx = this.cy = 0;
    this.scale = 10;
    for (const [from, to, bx, by, cx, cy, reverse] of data.edges) {
      const [a, d] = [data.nodes[from], data.nodes[to]];
      const e = { a, d, b: [bx, by], c: [cx, cy], reverse };
      this.edges.set(from + '>' + to, e);
      this.roads.moveTo(...a);
      this.roads.bezierCurveTo(bx, by, cx, cy, ...d);
      // Opposite directions on a shared centerline land at different positions.
      const point = this.curve(e, 0.68),
        tangent = this.tangent(e, 0.68);
      this.directionMarks.push({
        point,
        heading: Math.atan2(tangent[1], tangent[0]),
        span: Math.hypot(d[0] - a[0], d[1] - a[1])
      });
    }
    for (const name of data.stations) {
      const [x, y] = this.points[name];
      this.stations.moveTo(x + 0.24, y);
      this.stations.arc(x, y, 0.24, 0, 2 * Math.PI);
    }
    this.resize();
    new ResizeObserver(() => {
      this.resize();
      this.draw();
    }).observe(canvas);
    canvas.addEventListener(
      'wheel',
      (e) => {
        e.preventDefault();
        this.onCameraInput?.();
        const r = canvas.getBoundingClientRect();
        this.zoom(Math.exp(-Math.sign(e.deltaY) * 0.17), e.clientX - r.left, e.clientY - r.top);
      },
      { passive: false }
    );
    let drag;
    canvas.onpointerdown = (e) => {
      if (e.button !== 0) return;
      canvas.setPointerCapture(e.pointerId);
      drag = { x: e.clientX, y: e.clientY, cx: this.cx, cy: this.cy, moved: false };
    };
    canvas.onpointermove = (e) => {
      if (!drag) return;
      const dx = e.clientX - drag.x,
        dy = e.clientY - drag.y;
      if (Math.hypot(dx, dy) > 3) drag.moved = true;
      if (drag.moved) {
        this.onCameraInput?.();
        this.fitView = null;
        this.cx = drag.cx - dx / this.scale;
        this.cy = drag.cy + dy / this.scale;
        this.dirty = true;
        this.draw();
      }
    };
    canvas.onpointerup = (e) => {
      if (drag && !drag.moved) {
        const r = canvas.getBoundingClientRect(),
          x = e.clientX - r.left,
          y = e.clientY - r.top;
        const hit = [...(this.hits || [])]
          .reverse()
          .find((b) => x >= b.x && x <= b.x + b.w && y >= b.y && y <= b.y + b.h);
        if (hit) pickCar(hit.id);
      }
      drag = null;
    };
    canvas.onpointercancel = () => {
      drag = null;
    };
  }
  resize() {
    const w = this.canvas.clientWidth,
      h = this.canvas.clientHeight;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    if (this.w === w && this.h === h && this.ratio === ratio) return;
    this.w = w;
    this.h = h;
    this.ratio = ratio;
    for (const el of [this.canvas, this.base]) {
      el.width = Math.round(w * ratio);
      el.height = Math.round(h * ratio);
    }
    this.dirty = true;
    if (this.fitView) this.fit(...this.fitView);
  }
  fit(points, minWidth = 12, minHeight = 8) {
    if (!points.length) points = Object.values(this.points);
    if (!points.length) return;
    this.fitView = [points, minWidth, minHeight];
    let l = Infinity,
      r = -Infinity,
      b = Infinity,
      t = -Infinity;
    for (const [x, y] of points) {
      l = Math.min(l, x);
      r = Math.max(r, x);
      b = Math.min(b, y);
      t = Math.max(t, y);
    }
    this.cx = (l + r) / 2;
    const topPadding = 37,
      bottomPadding = 62;
    this.scale = Math.max(
      0.25,
      Math.min(
        (this.w - 96) / Math.max(minWidth, r - l),
        (this.h - topPadding - bottomPadding) / Math.max(minHeight, t - b),
        85
      )
    );
    this.cy = (b + t) / 2 + (topPadding - bottomPadding) / (2 * this.scale);
    this.dirty = true;
    this.draw();
  }
  zoom(factor, x = this.w / 2, y = this.h / 2) {
    this.fitView = null;
    const old = this.scale;
    this.scale = Math.max(0.3, Math.min(110, old * factor));
    this.cx += (x - this.w / 2) * (1 / old - 1 / this.scale);
    this.cy -= (y - this.h / 2) * (1 / old - 1 / this.scale);
    this.dirty = true;
    this.draw();
  }
  screen([x, y]) {
    return [(x - this.cx) * this.scale + this.w / 2, (this.cy - y) * this.scale + this.h / 2];
  }
  world(ctx) {
    const z = this.scale * this.ratio;
    ctx.setTransform(
      z,
      0,
      0,
      -z,
      (this.w / 2 - this.cx * this.scale) * this.ratio,
      (this.h / 2 + this.cy * this.scale) * this.ratio
    );
  }
  curve(e, t) {
    const u = 1 - t;
    return [0, 1].map(
      (i) =>
        u * u * u * e.a[i] + 3 * u * u * t * e.b[i] + 3 * u * t * t * e.c[i] + t * t * t * e.d[i]
    );
  }
  tangent(e, t) {
    const u = 1 - t;
    return [0, 1].map(
      (k) => u * u * (e.b[k] - e.a[k]) + 2 * u * t * (e.c[k] - e.b[k]) + t * t * (e.d[k] - e.c[k])
    );
  }
  angleBetween(from, to) {
    const tau = 2 * Math.PI;
    return ((((to - from + Math.PI) % tau) + tau) % tau) - Math.PI;
  }
  tangentHeading(e, t) {
    const [dx, dy] = this.tangent(e, t);
    if (dx || dy) return Math.atan2(dy, dx);
    return Math.atan2(e.d[1] - e.a[1], e.d[0] - e.a[0]);
  }
  edgeLength(e) {
    if (!e.lengths) {
      let old = e.a,
        sum = 0;
      e.lengths = [0];
      for (let i = 1; i <= 32; i++) {
        const p = this.curve(e, i / 32);
        sum += Math.hypot(p[0] - old[0], p[1] - old[1]);
        e.lengths.push(sum);
        old = p;
      }
    }
    return e.lengths[32];
  }
  onEdge(action, fraction) {
    const e = this.edges.get(action.src + '>' + action.dst);
    const goal = Math.max(0, Math.min(1, fraction)) * this.edgeLength(e);
    let i = 1;
    while (i < 32 && e.lengths[i] < goal) i++;
    const t = (i - 1 + (goal - e.lengths[i - 1]) / (e.lengths[i] - e.lengths[i - 1] || 1)) / 32;
    const reverse = e.reverse ? Math.PI : 0;
    e.entry ??= this.tangentHeading(e, 0) + reverse;
    e.exit ??= this.tangentHeading(e, 1) + reverse;
    const travelHeading = this.tangentHeading(e, t);
    const correction = (1 - fraction) * this.angleBetween(e.entry, action.heading)
      + fraction * this.angleBetween(e.exit, action.end_heading);
    return { p: this.curve(e, t), heading: travelHeading + reverse + correction, travelHeading };
  }
  pose(car, t) {
    const a = car.actions;
    let lo = 0,
      hi = a.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (a[mid].start <= t) lo = mid + 1;
      else hi = mid;
    }
    if (!lo)
      return { p: this.points[car.start], heading: car.heading, node: car.start, step: null };
    const s = a[lo - 1];
    if (t >= s.end)
      return { p: this.points[s.dst], heading: s.end_heading, node: s.dst, step: null };
    return this.actionPose(s, t);
  }
  turnAngle(s) {
    // The simulator resolves exactly half a turn in the negative direction.
    return this.angleBetween(s.heading, s.end_heading);
  }
  distanceFraction(s, elapsed) {
    if (!s.timing?.length) return elapsed;
    let t0 = 0, d0 = 0;
    for (const [t1, d1] of s.timing) {
      if (elapsed <= t1) return d0 + ((elapsed - t0) / (t1 - t0)) * (d1 - d0);
      t0 = t1;
      d0 = d1;
    }
    return d0 + ((elapsed - t0) / (1 - t0)) * (1 - d0);
  }
  actionPose(s, t) {
    const f = (t - s.start) / (s.end - s.start);
    if (s.kind === 'drive')
      return { ...this.onEdge(s, this.distanceFraction(s, f)), node: null, step: s };
    return {
      p: this.points[s.src],
      heading: s.heading + this.turnAngle(s) * f,
      node: s.src,
      step: s
    };
  }
  sampleMotion(action, from, to) {
    const fraction = (to - from) / (action.end - action.start);
    let steps;
    if (action.kind === 'turn') {
      steps = Math.ceil((Math.abs(this.turnAngle(action)) * fraction) / (Math.PI / 36));
    } else {
      const edge = this.edges.get(action.src + '>' + action.dst),
        length = this.edgeLength(edge);
      const chord = Math.hypot(edge.d[0] - edge.a[0], edge.d[1] - edge.a[1]);
      const start = this.distanceFraction(action, (from - action.start) / (action.end - action.start));
      const end = this.distanceFraction(action, (to - action.start) / (action.end - action.start));
      const angularSteps = Math.ceil(Math.abs(this.turnAngle(action)) * (end - start) / (Math.PI / 36));
      steps = length - chord < 1e-8 ? Math.max(1, angularSteps)
        : Math.max(4, angularSteps, Math.ceil((length * (end - start)) / 0.15));
      return Array.from({ length: steps + 1 }, (_, i) =>
        this.onEdge(action, start + ((end - start) * i) / steps)
      );
    }
    steps = Math.max(1, steps);
    return Array.from({ length: steps + 1 }, (_, i) =>
      this.actionPose(action, from + ((to - from) * i) / steps)
    );
  }
  paintBase() {
    const g = this.base.getContext('2d');
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.fillStyle = '#f7f9fb';
    g.fillRect(0, 0, this.base.width, this.base.height);
    this.world(g);
    const z = this.scale;
    g.lineCap = 'round';
    g.lineJoin = 'round';
    g.lineWidth = 1 / z;
    g.strokeStyle = '#98a5b4ad';
    g.stroke(this.roads);
    this.paintDirections(g);
    g.fillStyle = '#fdfdfd';
    g.fill(this.stations);
    g.strokeStyle = '#677687bb';
    g.lineWidth = 0.7 / z;
    g.stroke(this.stations);
    if (this.showNodeNames) this.paintNodeNames(g);
    const m = [0.2, 0.5, 1, 2, 5, 10, 20, 50, 100].filter((v) => v * z <= 70).pop() || 0.2;
    document.getElementById('scaleLabel').textContent = m + ' m';
    document.getElementById('scaleBar').style.width = m * z + 'px';
    this.dirty = false;
  }
  paintDirections(g) {
    const z = this.scale,
      path = new Path2D();
    for (const { point, heading, span } of this.directionMarks) {
      if (span * z < 9) continue;
      const [x, y] = this.screen(point);
      if (x < 0 || x > this.w || y < 0 || y > this.h) continue;
      appendArrow(path, point, heading, 3.4 / z);
    }
    g.strokeStyle = '#667e94b0';
    g.lineWidth = 1 / z;
    g.stroke(path);
  }
  paintNodeNames(g) {
    g.setTransform(this.ratio, 0, 0, this.ratio, 0, 0);
    g.font = '10px Consolas, monospace';
    g.textAlign = 'left';
    g.textBaseline = 'middle';
    const occupied = [
      { x: 0, y: 0, w: 195, h: 37 },
      { x: this.w - 46, y: 0, w: 46, h: 77 },
      { x: 0, y: this.h - 34, w: 76, h: 34 },
      { x: this.w - 350, y: this.h - 52, w: 350, h: 52 }
    ];
    for (const name of this.nodeLabels) {
      const [x, y] = this.screen(this.points[name]);
      if (x < 3 || x > this.w - 3 || y < 10 || y > this.h - 4) continue;
      const w = Math.ceil(g.measureText(name).width) + 6,
        h = 13;
      const left = [x + 4, x - w - 4].find(
        (k) =>
          k >= 1 && k + w < this.w && !occupied.some((r) => overlaps(r, { x: k, y: y - h, w, h }))
      );
      if (left === undefined) continue;
      g.fillStyle = '#f7f9fbef';
      g.fillRect(left, y - h, w, h);
      g.fillStyle = this.standbyPoints[name] ? '#167361' : '#3c5066';
      g.fillText(name, left + 3, y - h / 2);
      g.fillRect(x - 1, y - 1, 2, 2);
      occupied.push({ x: left, y: y - h, w, h });
    }
  }
  paintReservation(g, car) {
    const color = car.color;
    if (!this.hatches.has(color)) {
      const tile = document.createElement('canvas');
      tile.width = tile.height = 8;
      const pattern = tile.getContext('2d');
      pattern.strokeStyle = color + '65';
      pattern.beginPath();
      pattern.moveTo(0, 8);
      pattern.lineTo(8, 0);
      pattern.stroke();
      this.hatches.set(color, g.createPattern(tile, 'repeat'));
    }
    g.save();
    g.clip(car.preview.reserved);
    g.setTransform(this.ratio, 0, 0, this.ratio, 0, 0);
    g.fillStyle = this.hatches.get(color);
    g.fillRect(0, 0, this.w, this.h);
    g.restore();
  }
  drawPreviews(g, cars, selected) {
    const z = this.scale;
    for (const c of cars) {
      g.fillStyle = c.color;
      for (const [index, part] of c.preview.parts.entries()) {
        if (!part.geometry) continue;
        g.globalAlpha = c.car.id === selected && index === 0 ? 0.31 : part.issued ? 0.2 : 0.13;
        g.fill(part.geometry.sweep);
      }
    }
    g.globalAlpha = 1;
    const focus = cars.find((c) => c.car.id === selected && c.preview.hasReservation);
    if (focus) this.paintReservation(g, focus);
    for (const c of cars) {
      const { solid, later, tip } = c.preview;
      g.strokeStyle = c.color;
      g.globalAlpha = c.car.id === selected ? 1 : 0.8;
      g.lineWidth = (c.car.id === selected ? 2.5 : 1.9) / z;
      g.lineCap = 'round';
      g.lineJoin = 'round';
      g.stroke(solid);
      g.setLineDash([5 / z, 4 / z]);
      g.stroke(later);
      g.setLineDash([]);
      for (const { arrow, start, end, geometry } of c.preview.parts) {
        if (!arrow || Math.hypot(end.p[0] - start.p[0], end.p[1] - start.p[1]) * z < 10) continue;
        const arrowPath = new Path2D();
        appendArrow(arrowPath, arrow.p, arrow.travelHeading, 5 / z);
        g.stroke(arrowPath);
        if (geometry) {
          const [x, y] = end.p,
            heading = end.travelHeading;
          const dx = (Math.sin(heading) * this.bodySize[1]) / 2,
            dy = (Math.cos(heading) * this.bodySize[1]) / 2;
          g.beginPath();
          g.moveTo(x - dx, y + dy);
          g.lineTo(x + dx, y - dy);
          g.lineWidth = 1 / z;
          g.strokeStyle = '#ffffffe8';
          g.stroke();
          g.strokeStyle = c.color;
          g.lineWidth = (c.car.id === selected ? 2.5 : 1.9) / z;
        }
      }
      if (tip) {
        g.beginPath();
        g.arc(...tip, 3.1 / z, 0, 2 * Math.PI);
        g.fillStyle = c.color;
        g.fill();
        g.lineWidth = 0.9 / z;
        g.strokeStyle = '#fff';
        g.stroke();
      }
    }
    g.globalAlpha = 1;
  }
  resourcePoints(resource) {
    if (!resource) return [];
    const pos = resource.indexOf(':'),
      kind = resource.slice(0, pos),
      name = resource.slice(pos + 1);
    if (kind === 'edge') {
      const e = this.edges.get(name);
      return e ? [e.a, e.d] : [];
    }
    return this.points[name] ? [this.points[name]] : [];
  }
  draw() {
    if (!this.state || !this.w || !this.h) return;
    if (this.dirty) this.paintBase();
    const g = this.ctx,
      { cars, selected, owner, resource, job } = this.state;
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.drawImage(this.base, 0, 0);
    this.world(g);
    this.drawPreviews(g, cars, selected);
    let resourceAnchor;
    if (resource) {
      const points = this.resourcePoints(resource);
      if (points.length) {
        g.beginPath();
        if (points.length === 1) {
          resourceAnchor = points[0];
          g.arc(...resourceAnchor, 1.2, 0, Math.PI * 2);
        } else {
          const e = this.edges.get(resource.slice(5));
          resourceAnchor = this.curve(e, 0.5);
          g.moveTo(...e.a);
          g.bezierCurveTo(...e.b, ...e.c, ...e.d);
        }
        g.strokeStyle = '#b67312';
        g.lineWidth = 3 / this.scale;
        g.setLineDash([5 / this.scale, 3 / this.scale]);
        g.stroke();
        g.setLineDash([]);
      }
    }
    g.setTransform(this.ratio, 0, 0, this.ratio, 0, 0);
    const reserved = [
      { x: 0, y: 0, w: 190, h: 40 },
      { x: this.w - 43, y: 0, w: 43, h: 75 }
    ];
    this.hits = [];
    const markers = Object.entries(this.standbyPoints).map(([node, kind]) => [
      node,
      kind === 'charge' ? '充' : '停',
      '#167361'
    ]);
    if (job) markers.push([job.pickup, '取', '#263850'], [job.dropoff, '放', '#263850']);
    const target = cars.find((c) => c.car.id === selected)?.standby?.standbyNode;
    for (const [node, label, ink] of markers) {
      const [x, y] = this.screen(this.points[node]);
      if (x < 0 || x > this.w || y < 0 || y > this.h) continue;
      g.fillStyle = '#fff';
      g.strokeStyle = ink;
      g.lineWidth = node === target ? 2.2 : 1;
      g.beginPath();
      g.roundRect(x - 9, y - 9, 18, 18, 3);
      g.fill();
      g.stroke();
      g.font = 'bold 11px "Microsoft YaHei",sans-serif';
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      g.fillStyle = ink;
      g.fillText(label, x, y);
      reserved.push({ x: x - 10, y: y - 10, w: 20, h: 20 });
    }
    const visible = cars
      .map((c) => ({ ...c, xy: this.screen(c.pose.p) }))
      .filter(
        (c) => c.xy[0] >= -5 && c.xy[0] <= this.w + 5 && c.xy[1] >= -5 && c.xy[1] <= this.h + 5
      );
    const [length, width] = this.bodySize;
    for (const c of visible) {
      const [x, y] = c.xy,
        id = c.car.id,
        l = length * this.scale,
        w = width * this.scale;
      this.drawForklift(g, c, l, w, id === selected);
      const radius = Math.max(8, Math.hypot(l, w) / 2) + 2;
      const hit = { x: x - radius, y: y - radius, w: radius * 2, h: radius * 2, id };
      reserved.push(hit);
      this.hits.push(hit);
    }
    visible.sort((a, b) => Number(b.car.id === selected) - Number(a.car.id === selected));
    const labels = visible.map((c) => {
      const roles = [];
      if (c.car.id === owner) roles.push('占用方');
      if (c.stopped) roles.push(c.activity);
      if (c.standby?.standbyStatus) roles.push(c.activity);
      return { xy: c.xy, label: [c.label, ...roles].join(' · '), color: c.color, id: c.car.id };
    });
    if (resourceAnchor) {
      const [x, y] = this.screen(resourceAnchor);
      if (x >= 0 && x <= this.w && y >= 0 && y <= this.h) {
        const [kind, name] = resource.split(':');
        const prefix = { node: '节点', station: '工位', edge: '路段' }[kind];
        labels.push({
          xy: [x, y],
          label: prefix + ' ' + name.replace('>', ' → '),
          color: '#9c5f10'
        });
      }
    }
    for (const {
      xy: [x, y],
      label,
      color,
      id
    } of labels) {
      const gap = Math.max(14, Math.min(26, this.scale + 7));
      g.font = '600 12px "Microsoft YaHei",sans-serif';
      const w = Math.ceil(g.measureText(label).width) + 13,
        h = 21;
      const options = [
        [gap, -h - gap / 2],
        [-w - gap, -h - gap / 2],
        [gap, gap / 2],
        [-w - gap, gap / 2],
        [-w / 2, -h - gap - 15],
        [-w / 2, gap + 15],
        [gap, -2 * h - gap],
        [-w - gap, -2 * h - gap]
      ];
      const rects = options.map(([dx, dy]) => ({
        x: Math.max(3, Math.min(this.w - w - 3, x + dx)),
        y: Math.max(3, Math.min(this.h - h - 3, y + dy)),
        w,
        h
      }));
      const b = rects.find((a) => !reserved.some((r) => overlaps(a, r))) || (id && rects[0]);
      if (!b) continue;
      const anchorX = Math.max(b.x, Math.min(b.x + w, x)),
        anchorY = Math.max(b.y, Math.min(b.y + h, y));
      g.beginPath();
      g.moveTo(x, y);
      g.lineTo(anchorX, anchorY);
      g.lineWidth = 1;
      g.strokeStyle = color;
      g.stroke();
      g.fillStyle = '#fffffff5';
      g.beginPath();
      g.roundRect(b.x, b.y, w, h, 4);
      g.fill();
      g.strokeStyle = color;
      g.stroke();
      g.fillStyle = color;
      g.textAlign = 'left';
      g.textBaseline = 'middle';
      g.fillText(label, b.x + 6, b.y + h / 2);
      reserved.push(b);
      if (id) this.hits.push({ ...b, id });
    }
  }
  drawForklift(g, car, l, w, selected) {
    g.save();
    g.translate(...car.xy);
    g.rotate(-car.pose.heading);
    g.fillStyle = car.color;
    g.strokeStyle = car.stopped ? '#ac6817' : selected ? '#162533' : '#fff';
    g.lineWidth = selected || car.stopped ? 1.5 : 0.8;
    g.beginPath();
    g.roundRect(-l / 2, -w * 0.43, l * 0.72, w * 0.86, w * 0.19);
    g.fill();
    g.stroke();
    g.fillStyle = '#253442';
    for (const axle of [-0.35, 0.07]) {
      for (const side of [-0.5, 0.32]) g.fillRect(l * axle, w * side, l * 0.13, w * 0.18);
    }
    g.fillStyle = '#dbe7ef';
    g.fillRect(-l * 0.22, -w * 0.29, l * 0.31, w * 0.58);
    g.fillStyle = '#364a5a';
    g.fillRect(l * 0.14, -w * 0.41, l * 0.09, w * 0.82);
    if (car.loaded) {
      g.fillStyle = '#f0bf65';
      g.fillRect(l * 0.25, -w * 0.37, l * 0.25, w * 0.74);
      g.fillStyle = '#9b6526';
    }
    for (const y of [-0.26, 0.14]) g.fillRect(l * 0.22, w * y, l * 0.28, w * 0.12);
    g.restore();
  }
}
