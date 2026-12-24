// Software renderer for the fixed frame, six arm joints and six chassis joints.
// Poses map local millimetres to screen pixels. Greater depth is closer.
function cadRaster(dataset) {
  function buffer(){
    const canvas=document.createElement('canvas');
    return {canvas,g:canvas.getContext('2d')};
  }
  const orbit=buffer(),wrist=buffer();

  function read(encoded, signed) {
    const bytes = atob(encoded);
    const result = new Float32Array(bytes.length / 2);
    for (let i = 0; i < result.length; i++) {
      const n = bytes.charCodeAt(i * 2) | (bytes.charCodeAt(i * 2 + 1) << 8);
      result[i] = signed ? ((n << 16) >> 16) * 0.1 : n * 3;
    }
    return result;
  }

  function palette(hex, dark) {
    const c = parseInt(hex.slice(1), 16);
    const rgb = [c >> 16, (c >> 8) & 255, c & 255];
    const bytes = new Uint8ClampedArray(1024);
    for (let i = 0; i < 256; i++) {
      const shine = Math.max(0, i - 175);
      const diffuse = Math.min(1.04, i / 184) * (dark ? 1.02 : .97);
      for (let k = 0; k < 3; k++) {
        const fill = (dark ? 7 : 4) + (k - 1) * Math.max(0, 1 - diffuse) * 9;
        bytes[i * 4 + k] = rgb[k] * diffuse + fill + shine * .57;
      }
      bytes[i * 4 + 3] = 255;
    }
    return new Uint32Array(bytes.buffer);
  }

  // Smooth curved faces within one material, keeping steep edges faceted.
  const parts = dataset.map(([group, color, xyz, ijk, kind]) => {
    const p = read(xyz, true), f = read(ijk, false);
    const normal = new Float32Array(p.length);
    const face = new Float32Array(f.length);
    for (let i = 0; i < f.length; i += 3) {
      const a = f[i], b = f[i + 1], c = f[i + 2];
      const u = p[b]-p[a], v = p[b+1]-p[a+1], w = p[b+2]-p[a+2];
      const x = p[c]-p[a], y = p[c+1]-p[a+1], z = p[c+2]-p[a+2];
      const nx = v*z - w*y, ny = w*x - u*z, nz = u*y - v*x;
      const len = Math.sqrt(nx*nx + ny*ny + nz*nz) || 1;
      const weight = 1 / Math.sqrt(len);
      for (let j = i; j < i + 3; j++) {
        normal[f[j]] += nx * weight;
        normal[f[j]+1] += ny * weight;
        normal[f[j]+2] += nz * weight;
      }
      face[i] = nx / len;
      face[i+1] = ny / len;
      face[i+2] = nz / len;
    }
    for (let i = 0; i < p.length; i += 3) {
      const len = Math.hypot(normal[i], normal[i+1], normal[i+2]) || 1;
      for (let j = i; j < i + 3; j++) normal[j] /= len;
    }
    const smooth = new Uint8Array(f.length);
    for (let i = 0; i < f.length; i += 3) {
      for (let j = i; j < i + 3; j++) {
        const k = f[j];
        smooth[j] = face[i]*normal[k] + face[i+1]*normal[k+1] + face[i+2]*normal[k+2] > .92;
      }
    }
    return {group, kind, p, f, normal, face, smooth, v: new Float32Array(p.length),
            lighting: new Float32Array(p.length), colors: [palette(color, false), palette(color, true)]};
  });

  function shade(n, i, m, scale) {
    const x = n[i], y = n[i+1], z = n[i+2];
    const nz = (x*m[8] + y*m[9] + z*m[10]) * scale;
    const sign = nz < 0 ? -scale : scale;
    const nx = (x*m[0] + y*m[1] + z*m[2]) * sign;
    const ny = (x*m[4] + y*m[5] + z*m[6]) * sign;
    const facing = Math.abs(nz);
    const key = Math.max(0, -.44*nx - .70*ny + .56*facing);
    const fill = Math.max(0, .85*nx - .45*ny + .27*facing);
    let h = Math.max(0, -.249*nx - .396*ny + .884*facing);
    h *= h; h *= h; h *= h; h *= h; h *= h;
    // A broad frontal fill keeps the vertical panels and the tool legible
    // against the light workstation background as the camera orbits.
    return Math.min(255, 89 + 80*key + 28*fill + 24*facing + 43*h + 11*(1-facing));
  }

  // Prime only the depth buffer. Transparent CAD pixels then reveal the steel
  // already painted by drawSlab. Coordinates and depth are in raster pixels.
  function crossingDepth(depth,width,height,{x,y,z,r,view},sample){
    if(!(r>0)||!view||![x,y,z].every(Number.isFinite))return;
    const m=view.map((v,i)=>i<12?v*sample:v);
    const radius=r*Math.hypot(m[0],m[1],m[2]);
    for(const axis of [0,1]){
      const level=axis===0?z-r:z+r; // Lower X, upper Y.
      const center=i=>m[i]*x+m[i+1]*y+m[i+2]*level+m[i+3];
      // Scan along the dominant projected axis to visit just the bar's strip.
      const horizontal=Math.abs(m[axis])>=Math.abs(m[axis+4]);
      const a=horizontal?0:4,b=4-a;
      const length=Math.hypot(m[axis],m[axis+4]);
      if(length<1e-9)continue;
      const u=m[axis+a]/length,v=m[axis+b]/length,slope=m[axis+8]/length;
      const cu=center(a)-.5,cv=center(b)-.5,cz=center(8);
      const span=radius/Math.abs(u),stretch=Math.hypot(1,slope);
      const major=horizontal?width:height,minor=horizontal?height:width;
      for(let i=0;i<major;i++){
        const di=i-cu,mid=cv+di*v/u;
        const lo=Math.max(0,Math.ceil(mid-span)),hi=Math.min(minor-1,Math.floor(mid+span));
        for(let j=lo;j<=hi;j++){
          const dj=j-cv,along=di*u+dj*v,across=dj*u-di*v;
          // At fixed screen XY the front root of the ray/cylinder quadratic
          // is the axis depth plus a foreshortened circular cross section.
          const front=cz+slope*along+stretch*Math.sqrt(Math.max(0,radius*radius-across*across));
          const k=horizontal?j*width+i:i*width+j;
          if(front>depth[k])depth[k]=front;
        }
      }
    }
  }

  function drawCAD(ctx, width, height, matrices, dark, antialias=true, options={}) {
    if (width < 1 || height < 1) return;
    const {focal,guides}=options;
    const buf=focal?wrist:orbit,{canvas,g}=buf;
    const outWidth=width,outHeight=height;
    // Supersample the CAD layer, not the labels or grid. Cap temporary color/depth buffers.
    const sample=antialias&&!focal?Math.min(2,Math.sqrt(6400000/(width*height)),4096/Math.max(width,height)):1;
    if(sample>1.1){
      width=Math.round(width*sample);height=Math.round(height*sample);
      matrices=matrices.map(m=>m?.map((v,i)=>i<12?v*sample:v));
    }
    if (!buf.image || canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
      buf.image = g.createImageData(width, height);
      buf.pixels = new Uint32Array(buf.image.data.buffer);
      buf.depth = new Float32Array(width * height);
    }
    const {image,pixels,depth}=buf;
    pixels.fill(0);
    depth.fill(-Infinity);
    if(options.steel&&!focal)crossingDepth(depth,width,height,options.steel,sample>1.1?sample:1);
    for (const part of parts) {
      const {group, p, f, normal, face, smooth, v, lighting, colors} = part;
      const m = matrices[group], lut = colors[dark ? 1 : 0];
      if(!m || (part.kind==='guide'&&(!guides||focal))) continue;
      const scale = 1 / (Math.hypot(m[0], m[1], m[2]) || 1);
      for (let j = 0; j < p.length; j += 3) {
        const x = p[j], y = p[j+1], z = p[j+2];
        // Sample pixel centers using integer scanlines.
        v[j] = x*m[0] + y*m[1] + z*m[2] + m[3] - .5;
        v[j+1] = x*m[4] + y*m[5] + z*m[6] + m[7] - .5;
        v[j+2] = x*m[8] + y*m[9] + z*m[10] + m[11];
        if(focal){
          // Inverse optical depth is affine in projected coordinates.
          if(v[j+2]<=5){v[j+2]=0;continue}
          const inv=1/v[j+2];
          v[j]=(v[j]+.5)*focal*inv+(width-1)/2;
          v[j+1]=(v[j+1]+.5)*focal*inv+(height-1)/2;
          v[j+2]=inv;
        }
        lighting[j] = shade(normal, j, m, scale);
      }
      for (let i = 0; i < f.length; i += 3) {
        let ia = i, ib = i+1, ic = i+2, swap;
        if(focal&&(!v[f[ia]+2]||!v[f[ib]+2]||!v[f[ic]+2]))continue;
        if (v[f[ia]+1] > v[f[ib]+1]) { swap = ia; ia = ib; ib = swap; }
        if (v[f[ib]+1] > v[f[ic]+1]) { swap = ib; ib = ic; ic = swap; }
        if (v[f[ia]+1] > v[f[ib]+1]) { swap = ia; ia = ib; ib = swap; }
        const a = f[ia], b = f[ib], c = f[ic];
        const ax = v[a], ay = v[a+1], az = v[a+2];
        const bx = v[b], by = v[b+1], cx = v[c], cy = v[c+1];
        const y0 = Math.max(0, Math.ceil(ay)), y1 = Math.min(height, Math.ceil(cy));
        if (y0 >= y1 || Math.max(ax,bx,cx) < 0 || Math.min(ax,bx,cx) >= width) continue;
        const ux = bx-ax, uy = by-ay, vx = cx-ax, vy = cy-ay;
        const det = ux*vy - vx*uy;
        if (Math.abs(det) < 1e-7) continue;
        const l = shade(face, i, m, scale);
        const la = smooth[ia] ? lighting[a] : l;
        const lb = smooth[ib] ? lighting[b] : l;
        const lc = smooth[ic] ? lighting[c] : l;
        const dz = ((v[b+2]-az)*vy - (v[c+2]-az)*uy) / det;
        const dl = ((lb-la)*vy - (lc-la)*uy) / det;
        const sAC = vx / vy, sAB = uy ? ux / uy : 0, sBC = cy > by ? (cx-bx)/(cy-by) : 0;
        for (let y = y0; y < y1; y++) {
          const left = ax + (y-ay)*sAC;
          const right = y < by ? ax + (y-ay)*sAB : bx + (y-by)*sBC;
          const x0 = Math.max(0, Math.ceil(Math.min(left, right)));
          const x1 = Math.min(width, Math.ceil(Math.max(left, right)));
          if (x0 >= x1) continue;
          const t = (y-ay)/vy;
          let z = az + t*(v[c+2]-az) + dz*(x0-left);
          let light = la + t*(lc-la) + dl*(x0-left);
          for (let k = y*width+x0, end = y*width+x1; k < end; k++, z += dz, light += dl) {
            if (z <= depth[k]) continue;
            pixels[k] = lut[light | 0];
            depth[k] = z;
          }
        }
      }
    }
    g.putImageData(image, 0, 0);
    ctx.save();
    ctx.imageSmoothingEnabled=true;
    ctx.imageSmoothingQuality='high';
    ctx.drawImage(canvas,0,0,outWidth,outHeight);
    ctx.restore();
  };
  // Query the last rendered wrist depth without touching orbit or RGB data.
  drawCAD.wristDepth=(x,y)=>{
    const inv=wrist.depth?.[Math.floor(y)*wrist.canvas.width+Math.floor(x)];
    return inv>0?1/inv:Infinity;
  };
  // Keep the entire assembly in view at the initial zoom, even when joints move.
  drawCAD.fit=function(matrices,left,right,top,bottom){
    let xMin=0,xMax=0,yMin=0,yMax=0;
    for(const {p,group} of parts){
      const m=matrices[group];
      if(!m)continue;
      for(let j=0;j<p.length;j+=3){
        const x=p[j],y=p[j+1],z=p[j+2];
        const u=m[0]*x+m[1]*y+m[2]*z+m[3],v=m[4]*x+m[5]*y+m[6]*z+m[7];
        xMin=Math.min(xMin,u);xMax=Math.max(xMax,u);yMin=Math.min(yMin,v);yMax=Math.max(yMax,v);
      }
    }
    return Math.min(left/Math.max(1,-xMin),right/Math.max(1,xMax),top/Math.max(1,-yMin),bottom/Math.max(1,yMax));
  };
  return drawCAD;
}
