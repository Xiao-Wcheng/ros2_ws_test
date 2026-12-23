// The horizontal and vertical plot axes are +X and +Y of the pose frame.
// Scan returns have already been transformed to the configured base frame.
function drawRadar(canvas, scan, pose, grid, range, dark=false) {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!(w > 0 && h > 0)) return;
  const ratio = Math.min(window.devicePixelRatio || 1, Math.sqrt(5400000/(w*h)), 4096/Math.max(w,h));
  const pw = Math.round(w * ratio), ph = Math.round(h * ratio);
  if (canvas.width !== pw) canvas.width = pw;
  if (canvas.height !== ph) canvas.height = ph;
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const small = h < 225 || w < 320, cx = w / 2, cy = h / 2;
  const color = dark ? {
    base:'#1a2023', idle:'#87bbb126', grid:'#98c9c333', minor:'#98c9c314',
    halo:'#0e1619d9', track:'#39dea4', beam:'#51ccff',
    body:'#ffa04e33', edge:'#ffad5e', arrow:'#ffb15f',
    plate:'#12191beb', ruler:'#d5e8e7'
  } : {
    base:'#eef4fb', idle:'#628ab333', grid:'#7295bb38', minor:'#7295bb17',
    halo:'#ffffffe6', track:'#008563', beam:'#0967d7',
    body:'#ff962e2e', edge:'#d67418', arrow:'#f47b12',
    plate:'#ffffffeb', ruler:'#385473'
  };
  const maps = drawRadar.maps || (drawRadar.maps = new WeakMap());
  ctx.save();
  ctx.setTransform(pw / w, 0, 0, ph / h, 0, 0);
  ctx.fillStyle = color.base;
  ctx.fillRect(0, 0, w, h);

  const finite = Number.isFinite;
  const valid = p => p && finite(p[0]) && finite(p[1]);
  const located = pose && pose.fresh !== false && pose.frame &&
    finite(pose.x) && finite(pose.y) && finite(pose.yaw);
  const scanned = scan && scan.fresh !== false && scan.frame &&
    Array.isArray(scan.points) && scan.points.some(valid);
  const pixels = h / (2 * range);
  if ((!located && !scanned) || !finite(pixels) || pixels <= 0) {
    // Decorative, not metric. Leave the centre clear for the waiting message.
    // No footprint, direction, scale, scan marks or motion without a source.
    maps.delete(canvas);
    const radius = .46 * Math.min(w, h);
    ctx.beginPath();
    for (const f of [.34, .56, .78, 1]) {
      ctx.moveTo(cx + radius*f, cy);
      ctx.arc(cx, cy, radius*f, 0, Math.PI*2);
    }
    const pad = Math.min(cx, small ? 77 : 107);
    ctx.moveTo(0, cy); ctx.lineTo(cx-pad, cy);
    ctx.moveTo(cx+pad, cy); ctx.lineTo(w, cy);
    ctx.moveTo(cx, 0); ctx.lineTo(cx, cy-19);
    ctx.moveTo(cx, cy+19); ctx.lineTo(cx, h);
    ctx.strokeStyle = color.idle;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.restore();
    return;
  }
  const x = located ? pose.x : 0, y = located ? pose.y : 0;
  const yaw = located ? pose.yaw : 0;
  const screenX = v => cx + (v - x) * pixels;
  const screenY = v => cy - (v - y) * pixels;

  // OccupancyGrid row zero begins at local y=0. Keep its original order in
  // the bitmap and reflect the image once when projecting onto canvas.
  if (located && grid && grid.fresh !== false && grid.frame === pose.frame &&
      Number.isInteger(grid.width) && Number.isInteger(grid.height) &&
      grid.width > 0 && grid.height > 0 && grid.width*grid.height <= 4000000 &&
      finite(grid.resolution) && grid.resolution > 0 &&
      valid(grid.origin) && finite(grid.origin[2]) && grid.data?.length === grid.width * grid.height) {
    const {width, height, seq, data, origin, resolution} = grid;
    let tile = maps.get(canvas);
    if (!tile || tile.bitmap.width !== width || tile.bitmap.height !== height) {
      const bitmap = document.createElement('canvas');
      bitmap.width = width;
      bitmap.height = height;
      const paint = bitmap.getContext('2d');
      tile = {bitmap, paint, im:paint.createImageData(width, height)};
      maps.set(canvas, tile);
    }
    if (seq == null || tile.seq !== seq || tile.frame !== grid.frame || tile.dark !== dark) {
      const {paint, im} = tile;
      const free = dark ? [32,54,79] : [252,254,255];
      const occupied = dark ? [155,178,202] : [55,77,100];
      for (let i = 0; i < data.length; i++) {
        const cell = data[i];
        if (!finite(cell) || cell < 0 || cell > 100) {
          im.data[4*i+3] = 0; // Unknown cells must clear any previous walls.
          continue;
        }
        const p = cell / 100;
        im.data[4*i] = free[0] + (occupied[0]-free[0])*p;
        im.data[4*i+1] = free[1] + (occupied[1]-free[1])*p;
        im.data[4*i+2] = free[2] + (occupied[2]-free[2])*p;
        im.data[4*i+3] = 255;
      }
      paint.putImageData(im, 0, 0);
      tile.seq = seq; tile.frame = grid.frame; tile.dark = dark;
    }
    ctx.save();
    ctx.translate(screenX(origin[0]), screenY(origin[1]));
    ctx.rotate(-origin[2]);
    ctx.scale(pixels * resolution, -pixels * resolution);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(tile.bitmap, 0, 0);
    ctx.restore();
  } else {
    maps.delete(canvas);
  }

  // World-aligned metric grid and ruler. Their spacing changes with zoom.
  const target = (small ? 32 : 55) / pixels;
  const unit = 10 ** Math.floor(Math.log10(target));
  const step = unit * (target <= unit ? 1 : target <= 2*unit ? 2 : target <= 5*unit ? 5 : 10);
  const gap = step * pixels;
  const snap = v => (Math.floor(v * ratio) + .5) / ratio;
  function gridLines(offset, stroke) {
    ctx.beginPath();
    for (let sx = (cx - x % step * pixels + offset) % gap; sx < w; sx += gap) {
      ctx.moveTo(snap(sx), 0); ctx.lineTo(snap(sx), h);
    }
    for (let sy = (cy + y % step * pixels + offset) % gap; sy < h; sy += gap) {
      ctx.moveTo(0, snap(sy)); ctx.lineTo(w, snap(sy));
    }
    ctx.strokeStyle = stroke;
    ctx.lineWidth = Math.max(.65, 1 / ratio);
    ctx.stroke();
  }
  if (!small) gridLines(gap/2, color.minor);
  gridLines(0, color.grid);
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  if (located && Array.isArray(pose.path)) {
    ctx.beginPath();
    let contiguous = false;
    for (const point of pose.path) {
      if (!valid(point)) { contiguous = false; continue; }
      const px = screenX(point[0]), py = screenY(point[1]);
      if (contiguous) ctx.lineTo(px, py);
      else ctx.moveTo(px, py);
      contiguous = true;
    }
    ctx.strokeStyle = color.halo;
    ctx.lineWidth = small ? 3.5 : 5;
    ctx.stroke();
    ctx.strokeStyle = color.track;
    ctx.lineWidth = small ? 1.8 : 2.8;
    ctx.stroke();
  }

  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(-yaw);
  // robot_bringup/config/real_robot.yaml footprint in base_footprint metres.
  const bounds = [-.3379*pixels, -.3325*pixels, (.3379+.7557)*pixels, .665*pixels];
  ctx.fillStyle = color.body;
  ctx.fillRect(...bounds);
  ctx.strokeStyle = color.edge;
  ctx.lineWidth = small ? 1.2 : 1.7;
  ctx.strokeRect(...bounds);
  // Emphasise the four corners without extending the footprint.
  if (!small && bounds[3]>30) {
    const corner = Math.min(11, bounds[3]*.19);
    ctx.beginPath();
    for (const i of [0,1]) for (const j of [0,1]) {
      const a = bounds[0]+i*bounds[2], b = bounds[1]+j*bounds[3];
      ctx.moveTo(a+(1-2*i)*corner,b);
      ctx.lineTo(a,b);
      ctx.lineTo(a,b+(1-2*j)*corner);
    }
    ctx.lineWidth = 3;
    ctx.stroke();
  }
  const r = small ? 6 : 8;
  ctx.beginPath();
  ctx.moveTo(1.5*r, 0);
  ctx.lineTo(-r, -.95*r);
  ctx.lineTo(-.55*r, 0);
  ctx.lineTo(-r, .95*r);
  ctx.closePath();
  ctx.fillStyle = color.arrow;
  ctx.fill();
  ctx.strokeStyle = color.halo;
  ctx.lineWidth = 1.4;
  ctx.stroke();

  if (scanned) {
    ctx.beginPath();
    const radius = small ? 1.3 : 1.95, far = Math.hypot(cx,cy)+radius;
    for (const point of scan.points) {
      if (!valid(point)) continue;
      const px = point[0] * pixels, py = -point[1] * pixels;
      if (Math.abs(px) > far || Math.abs(py) > far) continue;
      ctx.moveTo(px + radius, py);
      ctx.arc(px, py, radius, 0, Math.PI * 2);
    }
    ctx.fillStyle = color.beam;
    ctx.fill();
  }
  ctx.restore();

  // Keep the orientation key clear of the model inset at bottom right.
  const pad = small ? 9 : 16, base = h-pad, axis = small ? 12 : 18;
  const tx = w-pad-axis-18, ty = small ? base : pad+axis+16;
  function plate(x,y,width,height) {
    ctx.fillStyle=color.plate;
    if (!ctx.roundRect) return ctx.fillRect(x,y,width,height);
    ctx.beginPath(); ctx.roundRect(x,y,width,height,5); ctx.fill();
  }
  plate(pad-6,base-23,gap+12,29);
  plate(tx-11,ty-axis-17,axis+34,axis+25);
  ctx.strokeStyle = color.ruler;
  ctx.fillStyle = color.ruler;
  ctx.font = '600 ' + (small ? '10px' : '12px') + ' ui-monospace,monospace';
  ctx.textBaseline = 'bottom';
  ctx.textAlign = 'left';
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  ctx.moveTo(pad, base-4);
  ctx.lineTo(pad, base);
  ctx.lineTo(pad+gap, base);
  ctx.lineTo(pad+gap, base-4);
  ctx.moveTo(pad+gap/2,base);
  ctx.lineTo(pad+gap/2,base-3);
  ctx.stroke();
  ctx.textAlign = 'center';
  ctx.fillText(Number(step.toPrecision(3)) + ' m', pad+gap/2, base-5);
  ctx.textAlign = 'left';
  ctx.beginPath();
  ctx.moveTo(tx, ty-axis);
  ctx.lineTo(tx, ty);
  ctx.lineTo(tx+axis, ty);
  ctx.stroke();
  ctx.fillText('+X', tx+axis+2, ty+3);
  ctx.fillText('+Y', tx-7, ty-axis-2);
  ctx.restore();
}
