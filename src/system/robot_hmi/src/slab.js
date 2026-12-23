// Project the same finite, millimetre-scale work surface into the orbit and wrist views.
// The wrist image contains physical geometry only. UI themes never alter its colours.
function drawSlab(ctx, scene, project, dark, camera) {
  const {x0,y0,z,length,pitch,diameter,results}=scene;
  const {width:w,height:h}=ctx.canvas;
  if(!(w>0&&h>0&&length>0&&pitch>0&&diameter>0))return;
  const x1=x0+length,y1=y0+length,r=diameter/2,floor=z-20;
  const dim=dark&&!camera, near=camera?5:0;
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
  function rod(list,u,v,radius){
    const tx=v[0]*u[2]-u[0]*v[2],ty=v[1]*u[2]-u[1]*v[2],len=Math.hypot(tx,ty);
    if(len<1e-8)return;
    const nx=-ty/len,ny=tx/len,offset=(v[0]*u[1]-v[1]*u[0])/len;
    const normal=d=>nx*d[0]+ny*d[1]-offset*d[2];
    const size=radius*Math.hypot(normal(a),normal(b),normal(c));
    const span=clip(u,v,size);
    if(!span)return;
    const [lo,hi]=span,start=mix(u,v,lo),end=mix(u,v,hi);
    list.push({u,v,lo,hi,nx,ny,size,x:start[0]/start[2],y:start[1]/start[2],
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
  function ribs(lines){
    const spacing=2*diameter;
    ctx.beginPath();
    for(const {u,v,lo,hi,nx,ny,size,r0,r1} of lines){
      if(Math.max(r0,r1)<1.9)continue;
      const step=spacing/length;
      for(let i=Math.ceil(lo/step);i<=Math.floor(hi/step);i++){
        const t=i*step,d=u[2]+t*(v[2]-u[2]),radius=size/d;
        if(radius<1.9)continue;
        const x=(u[0]+t*(v[0]-u[0]))/d,y=(u[1]+t*(v[1]-u[1]))/d;
        const dx=(nx*.83+ny*.46)*radius,dy=(ny*.83-nx*.46)*radius;
        const width=Math.max(.7,.27*radius);
        ctx.moveTo(x-dx,y-dy);ctx.lineTo(x+dx,y+dy);
        ctx.lineTo(x+dx+ny*width,y+dy-nx*width);
        ctx.lineTo(x-dx+ny*width,y-dy-nx*width);ctx.closePath();
      }
    }
    ctx.fillStyle=dim?'#9caeba':'#89949a';ctx.fill();
  }
  // A fixed hash anchors the aggregate to the slab while the robot moves.
  function aggregate(){
    const spacing=camera?12:32;
    ctx.fillStyle=dim?'rgba(210,221,224,.12)':'rgba(69,80,85,.13)';
    for(let y=y0;y<=y1-spacing;y+=spacing){
      const u=at(x0,y,floor),v=at(x1,y,floor),span=clip(u,v,0);
      if(!span)continue;
      const last=Math.min(x1-spacing,x0+length*span[1]);
      for(let x=x0+spacing*Math.floor(length*span[0]/spacing);x<=last;x+=spacing){
        let seed=Math.imul(x,73856093)^Math.imul(y,19349663);
        seed=Math.imul(seed^(seed>>>16),0x45d9f3b);
        const [px,py,d]=at(x+(seed&255)*spacing/256,y+((seed>>>8)&255)*spacing/256,floor);
        if(d<=near)continue;
        const size=.6+(seed>>>30)*.45;
        ctx.fillRect(px/d,py/d,size,size*.69);
      }
    }
  }
  function guide(){
    const x=scene.highlightX;
    if(!Number.isFinite(x)||x<x0||x>x1)return;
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
  concrete.addColorStop(0,dim?'#49545a':'#dce0e2');
  concrete.addColorStop(1,dim?'#333e46':'#c9cfd3');
  plate(floor-18,dim?'#212c33':'#8c969e');
  plate(floor,concrete);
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
    rod(bottom,at(x0,y,z-r),at(x1,y,z-r),r);
    rod(top,at(x,y0,z+r),at(x,y1,z+r),r);
  }
  band(shadows,-2.2,2.2,'rgba(26,37,49,.07)');
  band(shadows,-1.35,1.35,'rgba(17,25,34,.10)');
  for(const bars of [bottom,top]){
    band(bars,-1,1,dim?'#182329':'#2a3036');
    band(bars,-.88,.71,dim?'#56646b':'#414b52');
    band(bars,-.8,.35,dim?'#7f8e96':'#5a666f');
    band(bars,-.68,-.28,dim?'#b2c3ca':'#79838b');
    ribs(bars);
  }
  const ties=[];
  for(const key in results){
    if(results[key]!=='done')continue;
    const [x,y]=key.split(',').map(Number);
    if(!(x>=x0&&x<=x1&&y>=y0&&y<=y1))continue;
    const high=z+diameter+1;
    for(const side of [-1,1]){
      rod(ties,at(x-11,y-11*side,z),at(x-4,y-4*side,high),1);
      rod(ties,at(x-4,y-4*side,high),at(x+4,y+4*side,high),1);
      rod(ties,at(x+4,y+4*side,high),at(x+11,y+11*side,z),1);
    }
  }
  band(ties,-1.4,1.4,'#46372b');
  band(ties,-.72,.54,'#d2a069');
  guide();
  ctx.restore();
}
