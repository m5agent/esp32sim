// A point on a panel view rotated clockwise by `rotate` degrees (0, 90, 180, 270), whose canvas
// is width x height, back in the panel's own coordinates: the controller never sees the rotation.
window.panelPoint = function (x, y, width, height, rotate) {
  switch (rotate) {
    case 90: return { x: y, y: width - 1 - x };
    case 180: return { x: width - 1 - x, y: height - 1 - y };
    case 270: return { x: height - 1 - y, y: x };
    default: return { x, y };
  }
};

// Coalesce moves independently by pointer and flush each before its release.
window.installTouchInput = function (canvas, send, { intervalMs = 40, trace = null, rotation = () => 0, contactLimit = () => 1 } = {}) {
  const active = new Map();
  let sequence = 0;
  const now = () => performance.timeOrigin + performance.now();
  const sample = (e) => {
    const r = canvas.getBoundingClientRect();
    const x = Math.max(0, Math.min(canvas.width - 1, Math.round((e.clientX - r.left) * canvas.width / r.width)));
    const y = Math.max(0, Math.min(canvas.height - 1, Math.round((e.clientY - r.top) * canvas.height / r.height)));
    return { ...window.panelPoint(x, y, canvas.width, canvas.height, rotation()), id: ++sequence, event: e.type, arrivalMs: now() };
  };
  const publish = (contact, point, down) => {
    contact.last = performance.now();
    contact.point = point;
    const timing = trace ? { ...point, down: down ? 1 : 0, sentMs: now() } : undefined;
    if (timing) trace({ stage: 'page-send', ...timing });
    const message = { t: 'touch', x: point.x, y: point.y, down: down ? 1 : 0 };
    if (contact.indexed) { message.t = 'touch-contact'; message.slot = contact.slot; }
    send(JSON.stringify(message), timing);
  };
  const flush = (contact) => {
    if (contact.timer !== null) clearTimeout(contact.timer);
    contact.timer = null;
    if (contact.pending) {
      const point = contact.pending;
      contact.pending = null;
      publish(contact, point, true);
    }
  };
  canvas.addEventListener('pointerdown', (e) => {
    if (active.has(e.pointerId)) return;
    const limit = contactLimit() === 5 ? 5 : 1;
    const used = new Set([...active.values()].map(contact => contact.slot));
    let slot = 0;
    while (used.has(slot)) slot++;
    if (slot >= limit) return;
    const contact = { slot, indexed: limit === 5, pending: null, timer: null };
    canvas.setPointerCapture(e.pointerId);
    active.set(e.pointerId, contact);
    publish(contact, sample(e), true);
  });
  canvas.addEventListener('pointermove', (e) => {
    const contact = active.get(e.pointerId);
    if (!contact) return;
    contact.pending = sample(e);
    if (trace) trace({ stage: 'page-arrival', ...contact.pending });
    const interval = contact.indexed ? Math.max(8, intervalMs || 8) : intervalMs;
    const remaining = interval - (performance.now() - contact.last);
    if (remaining <= 0) flush(contact);
    else if (contact.timer === null) contact.timer = setTimeout(() => flush(contact), remaining);
  });
  const release = (pointerId, event) => {
    const contact = active.get(pointerId);
    if (!contact) return;
    active.delete(pointerId);
    if (event) flush(contact);
    else {
      if (contact.timer !== null) clearTimeout(contact.timer);
      contact.timer = null;
      contact.pending = null;
    }
    const point = event ? sample(event) : { ...contact.point, id: ++sequence, event: 'reset', arrivalMs: now() };
    publish(contact, point, false);
    if (canvas.hasPointerCapture?.(pointerId)) canvas.releasePointerCapture(pointerId);
  };
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    canvas.addEventListener(type, e => release(e.pointerId, e));
  }
  return () => { for (const pointerId of active.keys()) release(pointerId); };
};
