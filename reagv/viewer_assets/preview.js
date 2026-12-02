// Action batches are immutable once issued. Later decisions are visible only in replay mode.
function upcomingMotion(car, job, t, horizon, observedEnd, standbyNode) {
  const issuedUntil = car.commitments.findLast(([issued]) => issued <= t)?.[1] ?? t;
  const limit = horizon === 'issued' ? issuedUntil : t + Number(horizon);
  const segments = [];
  for (const [index, action] of car.actions.entries()) {
    if (action.end <= t) continue;
    if (action.start >= limit) break;
    const issued = action.start < issuedUntil;
    const matchesGoal = job ? action.job === job.id : standbyNode && action.standby === standbyNode;
    if (!issued && !matchesGoal) break;
    const from = Math.max(t, action.start);
    const to = Math.min(action.end, limit, issued ? issuedUntil : observedEnd);
    if (from < to && (action.kind === 'drive' || action.kind === 'turn')) {
      segments.push({ action, from, to, issued, envelope: car.reservations[index] });
    }
  }
  return segments;
}

function bodyCorners({ p: [x, y], heading }, [length, width]) {
  const c = Math.cos(heading),
    s = Math.sin(heading);
  const dx = (c * length) / 2,
    dy = (s * length) / 2;
  const wx = (-s * width) / 2,
    wy = (c * width) / 2;
  return [
    [x + dx + wx, y + dy + wy],
    [x - dx + wx, y - dy + wy],
    [x - dx - wx, y - dy - wy],
    [x + dx - wx, y + dy - wy]
  ];
}

// Connect consecutive body poses. Convex strips have consistent winding so overlaps fill once.
function addStrip(path, first, second) {
  const points = [...first, ...second].sort(([x, y], [u, v]) => x - u || y - v);
  function chain(sequence) {
    const side = [];
    for (const p of sequence) {
      while (side.length >= 2) {
        const a = side[side.length - 2],
          b = side[side.length - 1];
        if ((b[0] - a[0]) * (p[1] - a[1]) > (b[1] - a[1]) * (p[0] - a[0])) break;
        side.pop();
      }
      side.push(p);
    }
    side.pop();
    return side;
  }
  const hull = chain(points).concat(chain(points.reverse()));
  path.moveTo(...hull[0]);
  for (let i = 1; i < hull.length; i++) path.lineTo(...hull[i]);
  path.closePath();
}

function segmentSweep(poses, bodySize) {
  const sweep = new Path2D();
  const bounds = { left: Infinity, right: -Infinity, top: Infinity, bottom: -Infinity };
  let previous;
  for (const pose of poses) {
    const corners = bodyCorners(pose, bodySize);
    for (const [x, y] of corners) {
      bounds.left = Math.min(bounds.left, x);
      bounds.right = Math.max(bounds.right, x);
      bounds.top = Math.min(bounds.top, y);
      bounds.bottom = Math.max(bounds.bottom, y);
    }
    if (previous) addStrip(sweep, previous, corners);
    previous = corners;
  }
  return { sweep, bounds };
}

function buildPreview(map, segments, withSweep, withReservation = false) {
  const reserved = new Path2D();
  const solid = new Path2D(),
    later = new Path2D(),
    parts = [];
  let tip = null;
  let hasReservation = false;
  for (const { action, from, to, issued, envelope } of segments) {
    const poses = map.sampleMotion(action, from, to);
    const start = poses[0],
      end = poses.at(-1);
    const part = { action, from, start, end, issued, geometry: null, arrow: null };
    if (action.kind === 'drive') {
      const path = issued ? solid : later;
      path.moveTo(...start.p);
      for (let i = 1; i < poses.length; i++) path.lineTo(...poses[i].p);
      tip = end.p;
      part.arrow = map.actionPose(action, (from + to) / 2);
    }
    if (withReservation && issued) {
      reserved.addPath(map.envelopes[envelope]);
      hasReservation = true;
    }
    if (withSweep) part.geometry = segmentSweep(poses, map.bodySize);
    parts.push(part);
  }
  return { solid, later, parts, tip, reserved, hasReservation };
}

// Measure one action's sweep in map coordinates.
function sweepArea(ctx, { sweep, bounds }) {
  const { left, right, top, bottom } = bounds;
  if (left === Infinity) return 0;
  const density = Math.min(32, 900 / Math.max(right - left, bottom - top));
  const w = Math.ceil((right - left) * density) + 2,
    h = Math.ceil((bottom - top) * density) + 2;
  if (ctx.canvas.width !== w) ctx.canvas.width = w;
  if (ctx.canvas.height !== h) ctx.canvas.height = h;
  ctx.resetTransform();
  ctx.clearRect(0, 0, w, h);
  ctx.setTransform(density, 0, 0, density, 1 - left * density, 1 - top * density);
  ctx.fill(sweep);
  const pixels = ctx.getImageData(0, 0, w, h).data;
  let coverage = 0;
  for (let i = 3; i < pixels.length; i += 4) coverage += pixels[i];
  return coverage / (255 * density * density);
}
