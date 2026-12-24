// A single 0.8 mm strand, in mm relative to the rods' contact point.
// The two passes sit diagonally across the upper Y bar and below the X bar.
// This is a geometric approximation of a machine tie, not a wire dynamics model.
const wireRadius=.4;
function bindingWire(diameter,progress=1){
  if(!Number.isFinite(progress)||progress<=0)return [];
  const r=diameter/2,R=r+wireRadius+.08,spacing=1,rt=Math.SQRT2;
  const bend=Math.asin(spacing/(rt*R)),path=[];
  const arc=(start,end,offset,upper)=>{
    const steps=Math.ceil(Math.abs(end-start)*8);
    for(let i=0;i<=steps;i++){
      const t=start+(end-start)*i/steps;
      const u=R*Math.sin(t),v=r+R*Math.cos(t);
      path.push(upper?[u,u-rt*offset,v]:[u+rt*offset,u,-v]);
    }
  };
  // Smooth the transition between the two perpendicular cylinder axes.
  function side(sign,top,bottom){
    for(let i=1;i<12;i++){
      const t=sign>0?i/12:1-i/12,f=t*t*(3-2*t);
      path.push([sign*R+rt*bottom*f,sign*R-rt*top*(1-f),r-diameter*t]);
    }
  }
  const half=Math.PI/2;
  for(const offset of [1,0]){
    const top=spacing*offset,under=top-spacing/2;
    arc(offset?bend:0,half,top,true);
    side(1,top,under);
    arc(half,-half,under,false);
    side(-1,top-spacing,under);
    arc(-half,offset?0:-bend,top-spacing,true);
    if(offset)path.pop(); // Shared point at the crown.
  }
  // Feed by travelled length so the bend and straight sections advance equally.
  const feed=Math.min(1,progress/.72);
  if(feed<1){
    const lengths=path.map(([x,y,z],i)=>i?Math.hypot(x-path[i-1][0],y-path[i-1][1],z-path[i-1][2]):0);
    let left=feed*lengths.reduce((a,b)=>a+b,0);
    for(let i=1;i<path.length;i++){
      if(left<lengths[i]){
        path[i]=path[i].map((v,k)=>path[i-1][k]+(v-path[i-1][k])*left/lengths[i]);
        path.length=i+1;break;
      }
      left-=lengths[i];
    }
    return path;
  }
  // The cutter leaves two short, unequal ends on the twisted stem.
  const close=Math.min(1,(progress-.72)/.28);
  const base=path[0][2];
  for(const sign of [1,-1]){
    for(let i=1;i<=Math.ceil(close*48);i++){
      const t=Math.min(close,i/48),turn=Math.max(0,(t-.18)/.82),tip=Math.max(0,(t-.9)*10);
      const a=4*Math.PI*turn-Math.PI/4;
      const radius=sign*(.45+.55*Math.max(0,1-t/.18)+.65*tip);
      const p=[radius*Math.cos(a)+.2*t*t,radius*Math.sin(a),base+5.6*t+.32*sign*tip];
      if(sign>0)path.unshift(p);else path.push(p);
    }
  }
  return path;
}

// Reuse one tile of fine aggregate. The texture coordinates follow the slab,
// so a pan, a wrist translation and an orbit all reveal the same marks.
let concreteTile;
function makeConcrete(hash){
  const tile=document.createElement('canvas');
  tile.width=tile.height=512;
  const ctx=tile.getContext('2d'),image=ctx.createImageData(512,512);
  // Periodic value noise at four grain sizes, with occasional darker pores.
  function grain(x,y,n){
    const i=Math.floor(x/n),j=Math.floor(y/n),mask=512/n-1;
    const u=x/n-i,v=y/n-j;
    const value=(a,b)=>((hash(a&mask,b&mask)>>>16)/65536-.5);
    return (1-v)*((1-u)*value(i,j)+u*value(i+1,j))
          +v*((1-u)*value(i,j+1)+u*value(i+1,j+1));
  }
  for(let y=0;y<512;y++)for(let x=0;x<512;x++){
    const seed=hash(x,y)>>>0,i=(y*512+x)*4;
    const t=grain(x,y,64)*21+grain(x,y,16)*19+grain(x,y,4)*27+grain(x,y,1)*36;
    const intensity=t-(seed%113<3?42:0);
    image.data[i]=image.data[i+1]=image.data[i+2]=intensity<0?28:255;
    image.data[i+3]=Math.abs(intensity)*(intensity<0?1.55:3.3);
  }
  ctx.putImageData(image,0,0);
  return {tile,pixels:new Uint32Array(image.data.buffer)};
}

// Project the same finite, millimetre-scale work surface into the orbit and wrist views.
// The wrist image contains physical geometry only. UI themes never alter its colours.
function drawSlab(ctx, scene, project, dark, camera) {
  const {x0,y0,z,length,pitch,diameter,results}=scene;
  const {width:w,height:h}=ctx.canvas;
  if(!(w>0&&h>0&&length>0&&pitch>0&&diameter>0))return;
  // z is the contact plane. Keep 25 mm clear below the lower bar.
  const x1=x0+length,y1=y0+length,r=diameter/2,floor=z-diameter-(scene.clearance??25);
  const dim=dark&&!camera, near=camera?5:0, infrared=camera&&scene.infrared===true;
  // Projection is affine before the perspective divide. Recover that transform
  // at a visible corner so even bars whose endpoints straddle depth 0 can be clipped.
  let X=x0,Y=y0,Z=z;
  if(camera){
    let depth=near;
    for(const x of [x0,x1])for(const y of [y0,y1])for(const level of [floor,z+2*diameter]){
      const d=project(x,y,level)[2];
      if(d>depth){depth=d;X=x;Y=y;Z=level}
    }
    if(depth<=near)return;
  }
  const hom=(x,y,level)=>{
    const [u,v,d=1]=project(x,y,level);
    return camera?[u*d,v*d,d]:[u,v,1];
  };
  const p=hom(X,Y,Z);
  const delta=q=>q.map((v,i)=>v-p[i]);
  const a=delta(hom(X+1,Y,Z)),b=delta(hom(X,Y+1,Z)),c=delta(hom(X,Y,Z+1));
  function at(x,y,level){
    x-=X;y-=Y;level-=Z;
    return [p[0]+a[0]*x+b[0]*y+c[0]*level,
            p[1]+a[1]*x+b[1]*y+c[1]*level,
            p[2]+a[2]*x+b[2]*y+c[2]*level];
  }
  const mix=(u,v,t)=>[u[0]+(v[0]-u[0])*t,u[1]+(v[1]-u[1])*t,u[2]+(v[2]-u[2])*t];
  const planes=[v=>v[2]-near,v=>v[0],v=>w*v[2]-v[0],v=>v[1],v=>h*v[2]-v[1]];
  function plate(level,colour){
    let poly=[at(x0,y0,level),at(x1,y0,level),at(x1,y1,level),at(x0,y1,level)];
    for(const plane of planes){
      const pass=[];
      let u=poly[poly.length-1],du=plane(u);
      for(const v of poly){
        const dv=plane(v);
        if((du<0)!==(dv<0))pass.push(mix(u,v,du/(du-dv)));
        if(dv>=0)pass.push(v);
        u=v;du=dv;
      }
      if(pass.length<3)return;
      poly=pass;
    }
    ctx.beginPath();
    const [x,y,d]=poly[0];
    ctx.moveTo(x/d,y/d);
    for(let i=1;i<poly.length;i++){
      const [u,v,t]=poly[i];
      ctx.lineTo(u/t,v/t);
    }
    ctx.closePath();ctx.fillStyle=colour;ctx.fill();
  }
  function clip(u,v,margin){
    let lo=0,hi=1;
    for(let i=0;i<planes.length;i++){
      const pad=i?margin:0,du=planes[i](u)+pad,dv=planes[i](v)+pad;
      if(du<0&&dv<0)return;
      if(du<0)lo=Math.max(lo,du/(du-dv));
      if(dv<0)hi=Math.min(hi,du/(du-dv));
      if(hi<=lo)return;
    }
    return [lo,hi];
  }
  // A projected cylinder narrows with depth. Compute the transverse image
  // scale from the normal of the plane through the lens and the steel axis.
  function rod(list,u,v,radius,index){
    const tx=v[0]*u[2]-u[0]*v[2],ty=v[1]*u[2]-u[1]*v[2],len=Math.hypot(tx,ty);
    if(len<1e-8)return;
    const nx=-ty/len,ny=tx/len,offset=(v[0]*u[1]-v[1]*u[0])/len;
    const normal=d=>nx*d[0]+ny*d[1]-offset*d[2];
    const size=radius*Math.hypot(normal(a),normal(b),normal(c));
    const span=clip(u,v,size);
    if(!span)return;
    const [lo,hi]=span,start=mix(u,v,lo),end=mix(u,v,hi);
    list.push({u,v,lo,hi,nx,ny,size,index,x:start[0]/start[2],y:start[1]/start[2],
      ex:end[0]/end[2],ey:end[1]/end[2],r0:size/start[2],r1:size/end[2]});
  }
  // Batch the steel's diffuse and reflection bands across each layer.
  function band(lines,left,right,colour){
    if(!lines.length)return;
    ctx.beginPath();
    for(const {x,y,ex,ey,nx,ny,r0,r1} of lines){
      ctx.moveTo(x+left*nx*r0,y+left*ny*r0);
      ctx.lineTo(ex+left*nx*r1,ey+left*ny*r1);
      ctx.lineTo(ex+right*nx*r1,ey+right*ny*r1);
      ctx.lineTo(x+right*nx*r0,y+right*ny*r0);
      ctx.closePath();
    }
    ctx.fillStyle=colour;ctx.fill();
  }
  // Sweep the rib over the visible half of each cylinder, anchored to the
  // physical bar, before perspective division. The crest is at nominal radius.
  // Profile and pitch are visual approximations, independent of the wheel model.
  function ribs(lines,vertical){
    const axis=vertical?b:a,across=vertical?a:b;
    const spacing=.75*diameter;
    for(const {u,v,lo,hi,nx,ny,size,index,r0,r1} of lines){
      const radius=Math.max(r0,r1);
      if(radius<1.12)continue;
      const anchor=Math.abs(u[2])>Math.abs(v[2])?u:v;
      const offset=(nx*anchor[0]+ny*anchor[1])/anchor[2];
      const normal=d=>(nx*d[0]+ny*d[1]-offset*d[2])*r/size;
      const side=normal(across),up=normal(c);
      // Pick the radial direction facing the lens. Each rod has a constant
      // viewing plane even under perspective, so its section can be reused.
      let front=-up,lift=side;
      if(camera?front*across[2]+lift*c[2]>0:lift<0){front=-front;lift=-lift}
      const phase=(hash(index+10,vertical?1:2)&255)*spacing/256;
      const start=Math.max(0,Math.floor((lo*length-phase)/spacing));
      const stop=Math.min(length-r,hi*length+r);
      const detail=radius>6,steps=detail?14:4;
      const samples=[];
      for(let i=start;i*spacing+phase<=stop;i++){
        const t=(i*spacing+phase)/length;
        if(t*length<r)continue;
        const center=mix(u,v,t),d=center[2];
        if(d<=near||size/d<1.12)continue;
        const px=(axis[0]-axis[2]*center[0]/d)/d,py=(axis[1]-axis[2]*center[1]/d)/d;
        if(Math.hypot(px,py)*spacing>=1.25)samples.push(center);
      }
      if(!samples.length)continue;
      function section(shift,profile){
        const points=[];
        for(let i=0;i<=steps;i++){
          const t=(i/steps-.5)*2.99,s=Math.sin(t),h=Math.cos(t);
          const radial=side*s+front*h,height=up*s+lift*h;
          const width=.57+.43*h;
          const along=r*((vertical?1:-1)*radial/Math.sqrt(3)+shift*width);
          const R=r*profile;
          points.push(axis.map((x,k)=>x*along+R*(across[k]*radial+c[k]*height)));
        }
        return points;
      }
      function flank(first,last,colour){
        const ring=first.concat(last.slice().reverse());
        ctx.beginPath();
        for(const [x,y,d] of samples){
          if(camera&&d<=near+r*1.3)continue;
          for(let i=0;i<ring.length;i++){
            const delta=ring[i],depth=d+delta[2];
            const px=(x+delta[0])/depth,py=(y+delta[1])/depth;
            if(i===0)ctx.moveTo(px,py);else ctx.lineTo(px,py);
          }
          ctx.closePath();
        }
        ctx.fillStyle=colour;ctx.fill();
      }
      const crest=section(-.10,1),edge=section(.105,1);
      flank(section(-.21,.9),section(.29,.9),'rgba(10,15,22,.66)');
      flank(section(-.22,.9),edge,'rgba(159,169,179,.71)');
      if(detail){
        flank(crest,edge,'rgba(99,110,121,.88)');
        flank(crest,section(-.055,1),'rgba(220,228,234,.83)');
        flank(edge,section(.21,.9),'rgba(28,35,41,.8)');
      }
    }
  }
  // Oxide tints the flanks as well as the underlying steel.
  function finishSteel(lines,vertical){
    if(!ctx.createRadialGradient)return;
    for(const {u,v,lo,hi,nx,ny,size,index,r0,r1} of lines){
      if(Math.max(r0,r1)<1.2)continue;
      const id=2*index+Number(vertical);
      for(let i=Math.floor(lo*length/48);i<hi*length/48;i++){
        const seed=hash(i,id+73)>>>0;
        if((seed&7)>2)continue;
        const t=(i+.18+.64*((seed>>>8)&255)/255)*48/length;
        const [px,py,d]=mix(u,v,t);
        if(d<=near||t>1)continue;
        const radius=size/d,side=((seed>>>16)&255)/180-.7;
        ctx.save();
        ctx.transform(ny*radius,-nx*radius,nx*radius,ny*radius,
                      px/d+nx*side*radius,py/d+ny*side*radius);
        const shade=ctx.createRadialGradient(0,0,0,0,0,1);
        shade.addColorStop(0,'rgba(156,72,29,.75)');
        shade.addColorStop(.5,'rgba(129,60,28,.51)');
        shade.addColorStop(1,'rgba(104,50,31,0)');
        ctx.fillStyle=shade;
        ctx.save();ctx.scale(1.7+(seed>>>30),.85);
        ctx.fillRect(-1,-1,2,2);ctx.restore();
        for(let k=0;k<14;k++){
          const q=hash(seed,k);
          ctx.fillStyle=k%2?'rgba(193,97,40,.45)':'rgba(73,43,32,.45)';
          ctx.fillRect((q&255)/54-2.25,((q>>>8)&255)/210-.63,.08+(q>>>30)*.105,.11);
        }
        ctx.restore();
      }
    }
  }
  function surfaceTexture(){
    if(!ctx.createPattern)return;
    const {tile,pixels}=concreteTile??=makeConcrete(hash);
    const o=at(x0,y0,floor);
    ctx.save();ctx.clip();
    ctx.globalAlpha=dim ? .43 : .81;
    if(!camera){
      const texture=ctx.createPattern(tile,'repeat');
      texture.setTransform(new DOMMatrix([a[0],a[1],b[0],b[1],o[0],o[1]]));
      ctx.fillStyle=texture;ctx.fillRect(0,0,w,h);
    }else{
      // Inverse homography of the floor for perspective RGB. This only shades
      // the background. Neither texture coordinates nor depth leave the camera.
      const cross=(l,m)=>[l[1]*m[2]-l[2]*m[1],l[2]*m[0]-l[0]*m[2],l[0]*m[1]-l[1]*m[0]];
      const U=cross(b,o),V=cross(o,a),D=cross(a,b);
      const layer=document.createElement('canvas');layer.width=w;layer.height=h;
      const target=layer.getContext('2d'),out=target.createImageData(w,h);
      const dest=new Uint32Array(out.data.buffer);
      for(let y=0,j=0;y<h;y++){
        let u=U[1]*(y+.5)+U[2]+U[0]*.5,v=V[1]*(y+.5)+V[2]+V[0]*.5,d=D[1]*(y+.5)+D[2]+D[0]*.5;
        for(let x=0;x<w;x++,u+=U[0],v+=V[0],d+=D[0]){
          dest[j++]=pixels[((v/d&511)<<9)+(u/d&511)];
        }
      }
      target.putImageData(out,0,0);ctx.drawImage(layer,0,0);
    }
    ctx.restore();
  }
  // Both IR eyes project the same deterministic surface features. Their sizes
  // are in mm with a small sensor footprint to avoid unresolved points.
  const focal=infrared?Math.hypot(a[0]-w/2*a[2],b[0]-w/2*b[2],c[0]-w/2*c[2]):0;
  function dot(px,py,d,mm){
    if(d<=near)return;
    const side=Math.max(1.15,mm*focal/d);
    ctx.fillRect(px/d-side/2,py/d-side/2,side,side);
  }
  function hash(x,y){
    const seed=Math.imul(x,73856093)^Math.imul(y,19349663);
    return Math.imul(seed^(seed>>>16),0x45d9f3b);
  }
  function steelDots(bars,vertical){
    const spacing=3;
    ctx.fillStyle='#ffffff';
    for(const {lo,hi,index} of bars){
      const start=Math.floor(lo*length/spacing),end=Math.ceil(hi*length/spacing);
      for(let i=start;i<end;i++){
        // Seed by physical bar and distance, independent of eye and clipping.
        const seed=hash(i,2*index+(vertical?1:0));
        const along=spacing*(i+(seed&255)/256);
        if(along>length)continue;
        const side=(((seed>>>8)&255)/127.5-1)*r*.57;
        const across=index*pitch+side;
        const level=z+(vertical?r:-r)+Math.sqrt(r*r-side*side);
        const point=vertical?at(x0+across,y0+along,level):at(x0+along,y0+across,level);
        dot(...point,1.3+(seed>>>30)*.34);
      }
    }
  }
  // A fixed hash anchors the aggregate to the slab while the robot moves.
  function aggregate(){
    const spacing=infrared?6:camera?12:32;
    ctx.fillStyle=infrared?'#ededed':dim?'rgba(210,221,224,.12)':'rgba(69,80,85,.13)';
    for(let y=y0;y<=y1-spacing;y+=spacing){
      const u=at(x0,y,floor),v=at(x1,y,floor),span=clip(u,v,0);
      if(!span)continue;
      const last=Math.min(x1-spacing,x0+length*span[1]);
      for(let x=x0+spacing*Math.floor(length*span[0]/spacing);x<=last;x+=spacing){
        const seed=hash(x,y);
        const [px,py,d]=at(x+(seed&255)*spacing/256,y+((seed>>>8)&255)*spacing/256,floor);
        if(d<=near)continue;
        if(infrared){dot(px,py,d,1.5+(seed>>>30)*.52);continue}
        const size=.6+(seed>>>30)*.45;
        ctx.fillRect(px/d,py/d,size,size*.69);
      }
    }
  }
  function guide(){
    const x=scene.highlightX;
    if(infrared||!Number.isFinite(x)||x<x0||x>x1)return;
    const line=[];
    rod(line,at(x,y0,z+r),at(x,y1,z+r),r);
    band(line,-3,3,'rgba(0,138,255,.23)');
    band(line,-1.55,1.55,'#0068f2');
    band(line,-.8,.8,'#12d9ff');
    band(line,-.4,.05,'#e2ffff');
  }
  ctx.save();
  if(scene.overlayOnly){guide();ctx.restore();return}
  const concrete=ctx.createLinearGradient(0,0,w,h);
  concrete.addColorStop(0,infrared?'#838383':dim?'#49545a':'#eeeae2');
  concrete.addColorStop(1,infrared?'#727272':dim?'#333e46':'#cececc');
  plate(floor-18,dim?'#212c33':'#8c969e');
  plate(floor,concrete);
  if(!infrared)surfaceTexture();
  aggregate();
  const seams=[],shadows=[],bottom=[],top=[];
  for(let i=1000;i<length;i+=1000){
    rod(seams,at(x0+i,y0,floor),at(x0+i,y1,floor),1);
    rod(seams,at(x0,y0+i,floor),at(x1,y0+i,floor),1);
  }
  band(seams,-1,1,dim?'#414d54':'#bcc3c7');
  for(let i=0;i<=Math.floor(length/pitch);i++){
    const x=x0+i*pitch,y=y0+i*pitch;
    rod(shadows,at(x0,y-3,floor),at(x1,y-3,floor),r);
    rod(shadows,at(x+4,y0,floor),at(x+4,y1,floor),r);
    rod(bottom,at(x0,y,z-r),at(x1,y,z-r),r,i);
    rod(top,at(x,y0,z+r),at(x,y1,z+r),r,i);
  }
  band(shadows,-2.2,2.2,'rgba(26,37,49,.07)');
  band(shadows,-1.35,1.35,'rgba(17,25,34,.10)');
  for(const bars of [bottom,top]){
    if(!bars.length)continue;
    band(bars,-1,1,dim?'#182329':'#2a3036');
    ctx.save();ctx.clip();
    band(bars,-.88,.71,dim?'#56646b':'#414b52');
    band(bars,-.8,.35,dim?'#7f8e96':'#5a666f');
    band(bars,-.68,-.28,dim?'#b2c3ca':'#79838b');
    if(!infrared){
      for(const bar of bars){
        const {x,y,nx,ny,r0,r1}=bar;
        if(r0<2||Math.abs(r0-r1)>.12*r0)continue;
        const dx=nx*r0,dy=ny*r0,shade=ctx.createLinearGradient(x-dx,y-dy,x+dx,y+dy);
        const stops=[[0,'#222932'],[.09,'#50565f'],[.21,'#8c959d'],[.27,'#b1b6bb'],
          [.35,'#878f97'],[.56,'#515962'],[.85,'#2c3139'],[.95,'#393d41'],[1,'#171e25']];
        for(const [t,color] of stops)shade.addColorStop(t,color);
        band([bar],-.915,.915,shade);
      }
    }
    ribs(bars,bars===top);
    if(infrared)steelDots(bars,bars===top);
    else finishSteel(bars,bars===top);
    ctx.restore();
  }
  let finished;
  function wire(key,progress=1){
    const [x,y]=key.split(',').map(Number);
    if(!(x>=x0&&x<=x1&&y>=y0&&y<=y1))return;
    const center=at(x,y,z);
    if(planes.some((plane,i)=>{
      const bias=i?0:near;
      const padding=(diameter+9)*Math.hypot(plane(a)+bias,plane(b)+bias,plane(c)+bias);
      return plane(center)<-padding;
    }))return;
    const path=progress===1?(finished??=bindingWire(diameter)):bindingWire(diameter,progress);
    const lines=[];
    // The two image gradients define the line of sight through each sample.
    // Test the forward ray against both cylinders to hide the back of the wrap.
    function blocked(u,v,du,dv){
      return u*du+v*dv<0 && (u*dv-v*du)**2<r*r*(du*du+dv*dv);
    }
    for(let i=1;i<path.length;i++){
      const [px,py,pz]=mix(path[i-1],path[i],.5);
      const [u,v,d]=at(x+px,y+py,z+pz);
      if(d<=near)continue;
      const row=q=>[q[0]*d-q[2]*u,q[1]*d-q[2]*v];
      const A=row(a),B=row(b),C=row(c);
      const det=(l,m)=>l[1]*m[0]-l[0]*m[1];
      let dx=det(B,C),dy=det(C,A),dz=det(A,B);
      if(camera?dx*a[2]+dy*b[2]+dz*c[2]>0:dz<0){dx=-dx;dy=-dy;dz=-dz}
      if(blocked(px,pz-r,dx,dz)||blocked(py,pz+r,dy,dz))continue;
      const proj=([i,j,k])=>at(x+i,y+j,z+k);
      const n=lines.length;
      rod(lines,proj(path[i-1]),proj(path[i]),wireRadius);
      if(lines.length>n){
        const line=lines[n];
        line.depth=camera?-d:dx*px+dy*py+dz*pz;
        line.strand=pz<diameter+wireRadius?0:Math.sign(dx*px+dy*py)||1;
      }
    }
    // A subpixel wire only needs its diffuse colour. In close-up, layer the
    // metal reflections back to front, so the two strands alternate at the twist.
    if(!lines.some(l=>l.r0>.8)){band(lines,-1,1,'#ccd3d7');return}
    const runs=[];
    let prev,run;
    for(const l of lines){
      if(l.strand!==prev?.strand||Math.hypot(l.x-prev.ex,l.y-prev.ey)>.01||Math.abs(l.r0-run.radius)>.03*run.radius){
        run={pieces:[],sum:0,radius:l.r0};runs.push(run);
      }
      run.pieces.push(l);run.sum+=l.depth;prev=l;
    }
    runs.sort((a,b)=>a.sum/a.pieces.length-b.sum/b.pieces.length);
    ctx.lineJoin=ctx.lineCap='round';
    for(const {pieces} of runs){
      const radius=pieces.reduce((sum,l)=>sum+l.r0+l.r1,0)/(2*pieces.length);
      for(const [width,offset,color] of [[2,0,'#414c55'],[1.64,.13,'#909ea7'],[.99,.38,'#ced6dc'],[.36,.45,'#edf1f3']]){
        ctx.strokeStyle=color;ctx.lineWidth=radius*width;ctx.beginPath();
        for(const l of pieces){
          const s=-radius*offset*(l.nx*.43+l.ny*.8);
          if(l===pieces[0])ctx.moveTo(l.x+s*l.nx,l.y+s*l.ny);
          ctx.lineTo(l.ex+s*l.nx,l.ey+s*l.ny);
        }
        ctx.stroke();
      }
    }
  }
  for(const key in results)if(results[key]==='done')wire(key);
  const job=scene.tying;
  if(typeof job?.key==='string'&&job.progress>0&&results?.[job.key]!=='done')wire(job.key,job.progress);
  guide();
  ctx.restore();
}
