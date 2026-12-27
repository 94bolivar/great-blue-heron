import {pieceChords,segmentSegment} from './field-clear20.mjs';
import {pieceLength} from './field-launch20.mjs';

const {abs,hypot,max,min,sqrt}=Math;
const EPS=1e-8, TIME_ERROR=1e-6, PHASES=8;
const AXES=[[1,0,0],[0,1,0],[0,0,1]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const plus=(a,b,t)=>[a[0]+t*b[0],a[1]+t*b[1],a[2]+t*b[2]];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const unit=a=>{const d=hypot(...a);return d>EPS?a.map(x=>x/d):null;};
const clamp=t=>max(0,min(1,t));
const equal=(a,b)=>a&&b&&a.length===b.length&&a.every((x,i)=>x===b[i]);
const samePoint=(a,b)=>hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2])<=EPS;

export function jointPieceRadii(row,size){
  if(row.pieceRadii)return row.pieceRadii;
  const {pieces,site}=row,radii=new Float64Array(pieces.length).fill(size.stock.tube);
  if(!site)return radii;
  for(let i=1;i<pieces.length;i++){
    const a=pieces[i-1].b,b=pieces[i].a;
    if(samePoint(a,site.near)&&samePoint(b,site.far))return radii.fill(size.extension.tube,i);
    if(samePoint(a,site.far)&&samePoint(b,site.near))return radii.fill(size.extension.tube,0,i);
  }
  throw new Error(`${row.wire}: splice does not join the recorded route pieces`);
}

function mould(site,parts){
  return parts?.find(p=>p.id===site.part&&(!site.nearTerminal||equal(p.near,site.nearTerminal))&&
    (!site.farTerminal||equal(p.far,site.farTerminal)));
}

export function barrelRadial(x){
  return unit(cross(x,AXES.reduce((p,q)=>abs(dot(p,x))<abs(dot(q,x))?p:q)));
}

function cylinder(s,a,b,axialPad,radialPad,basis,tolerance){
  const axis=unit(sub(b,a)),aa=plus(a,axis,-axialPad),bb=plus(b,axis,axialPad);
  // The sealed-crimp mould has a cardinal cylinder axis and inherits its
  // isotropic tolerance box. For moulds exporting only the pad magnitudes,
  // the circumscribed circle is the conservative radial cross-section.
  const [,u,v]=basis;
  const cap={axis,lo:dot(aa,axis),hi:dot(bb,axis),u,v,tolerance,radius:s.radius+(tolerance?0:radialPad)};
  return {a:aa,b:bb,r:s.radius+radialPad,cap};
}

export function barrelShape(site,part){
  const x=unit(sub(site.far,site.near));
  if(!x||!part?.barrel)throw new Error('no splice barrel mould');
  const z=site.rollAxis?unit(plus(site.rollAxis,x,-dot(site.rollAxis,x))):barrelRadial(x);
  const y=cross(z,x),basis=[x,y,z];
  const offset=part.nearOffset,rot=q=>[
    x[0]*q[0]+y[0]*q[1]+z[0]*q[2],x[1]*q[0]+y[1]*q[1]+z[1]*q[2],x[2]*q[0]+y[2]*q[1]+z[2]*q[2],
  ];
  const origin=plus(site.near,rot(offset),-1),world=q=>plus(origin,rot(q),1);
  const {barrel,axialTol,radialTol}=part;
  const isotropic=part.id==='sealed-crimp-class'&&abs(radialTol-Math.SQRT2*axialTol)<EPS;
  return cylinder(barrel,world(barrel.a),world(barrel.b),axialTol,radialTol,basis,isotropic?axialTol:0);
}

function spliceSpans(spans,row,parts,append){
  const {a,b,r,cap}=barrelShape(row.site,mould(row.site,parts)),first=spans.length;
  append(spans,...a,...b,r,null,cap);
  for(let j=first;j<spans.length;j++)spans[j].kind='barrel';
}

export function barrelBounds({a,b,cap}){
  const {axis,u,v,tolerance,radius}=cap,lo=[],hi=[];
  for(let k=0;k<3;k++){
    const pad=radius*sqrt(max(0,1-axis[k]*axis[k]))+tolerance*(abs(u[k])+abs(v[k]));
    lo[k]=min(a[k],b[k])-pad;hi[k]=max(a[k],b[k])+pad;
  }
  return [...lo,...hi];
}

export function barrelClearsWire(route,stock,extension,shape){
  const {site,pieces}=route;
  const split=pieces.findIndex((p,i)=>i>0&&samePoint(p.a,site.far)&&samePoint(pieces[i-1].b,site.near));
  if(split<1)return false;
  const [x,y,z]=shape.a,[X,Y,Z]=shape.b,hardware={x,y,z,dx:X-x,dy:Y-y,dz:Z-z,cap:shape.cap,r:shape.r};
  const bounds=barrelBounds(shape);
  for(const [i,piece] of pieces.entries()){
    // Only the two actual barrel exit straights get the terminal-plane
    // exception. A loop-back elsewhere in either span still hits its barrel.
    if(i===split-1||i===split)continue;
    const tube=i<split?stock.tube:extension.tube,line=pieceChords([piece]);
    for(let k=0;k<line.length;k+=7){
      const x=line[k],y=line[k+1],z=line[k+2],X=line[k+3],Y=line[k+4],Z=line[k+5],r=tube+line[k+6];
      if(bounds[0]-max(x,X)>=r||min(x,X)-bounds[3]>=r||bounds[1]-max(y,Y)>=r||min(y,Y)-bounds[4]>=r||
         bounds[2]-max(z,Z)>=r||min(z,Z)-bounds[5]>=r)continue;
      const dx=X-x,dy=Y-y,dz=Z-z;
      if(jointHardwareContact(hardware,{x,y,z,dx,dy,dz,d2:dx*dx+dy*dy+dz*dz,r}))return false;
    }
  }
  return true;
}

function motion(piece,witness){
  const indices=witness.translating_piece_indices,first=indices[0],last=indices.at(-1);
  const payout=witness.payout_straight_index,forward=payout>last,full=witness.payout,half=full*.5;
  // Mirrors _MovingLinks._motion in submitted (possibly reversed) order.
  if(first<=piece&&piece<=last)return [half,half];
  if(piece===payout)return forward?[half,full]:[full,half];
  if(forward?piece>payout:piece<payout)return [full,full];
  if(piece===first-1)return [0,half];
  if(piece===last+1)return [half,0];
  return null;
}

export function payoutSelfClear(row,tube,gap){
  const witness=row.loop;
  if(!witness)return true;
  const pieces=row.pieces,axis=witness.axis,required=2*tube+gap,cutoff=12*Math.PI*tube;
  let prefix=0,withdrawn=0;
  const table=pieces.map((p,i)=>{
    const [va,vb]=motion(i,witness)??[0,0],len=pieceLength(p);
    const last=va===vb?len:hypot(...sub(plus(p.b,axis,vb),plus(p.a,axis,va)));
    const clips=pieceChords([p],1),lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];
    for(let j=0;j<clips.length;j+=7)for(let k=0;k<3;k++){
      const a=clips[j+k],b=clips[j+3+k],d=clips[j+6],v0=va*axis[k],v1=vb*axis[k];
      lo[k]=min(lo[k],min(a,b,a+v0,a+v1,b+v0,b+v1)-d);
      hi[k]=max(hi[k],max(a,b,a+v0,a+v1,b+v0,b+v1)+d);
    }
    const q={va,vb,len,last,start:prefix,endStart:withdrawn,clips,lo,hi};
    prefix+=len;withdrawn+=last;return q;
  });
  function at(q,t){
    const {clips,va,vb}=q;
    if(!va&&!vb)return clips;
    const moved=new Float64Array(clips.length),parts=clips.length/7;
    for(let i=0;i<parts;i++){
      const j=i*7,a=t*(va+(vb-va)*i/parts),b=t*(va+(vb-va)*(i+1)/parts);
      for(let k=0;k<3;k++){
        moved[j+k]=clips[j+k]+axis[k]*a;moved[j+3+k]=clips[j+3+k]+axis[k]*b;
      }
      moved[j+6]=clips[j+6];
    }
    return moved;
  }
  function separated(a,b,A,B,t,dt,s0,s1,speed){
    const di=(a.len+(a.last-a.len)*t)*7/A.length,dj=(b.len+(b.last-b.len)*t)*7/B.length;
    const stations=s0+(s1-s0)*t,stationError=(abs(s1-s0)+abs(a.last-a.len)+abs(b.last-b.len))*dt;
    const limit=required+speed*dt;
    for(let i=0;i<A.length;i+=7){
      const xx=min(A[i],A[i+3]),X=max(A[i],A[i+3]),yy=min(A[i+1],A[i+4]),Y=max(A[i+1],A[i+4]),
        zz=min(A[i+2],A[i+5]),Z=max(A[i+2],A[i+5]),run=stations-di*i/7;
      for(let j=0;j<B.length;j+=7){
        const nonlocal=cutoff-stationError-run-dj*j/7;
        if(nonlocal>dj)continue;
        const r=limit+A[i+6]+B[j+6];
        if(min(B[j],B[j+3])-X>=r||xx-max(B[j],B[j+3])>=r||
           min(B[j+1],B[j+4])-Y>=r||yy-max(B[j+1],B[j+4])>=r||
           min(B[j+2],B[j+5])-Z>=r||zz-max(B[j+2],B[j+5])>=r)continue;
        if(segmentSegment(A[i],A[i+1],A[i+2],A[i+3],A[i+4],A[i+5],B,B,j,j+3,di,dj,nonlocal)<r*r-EPS)return false;
      }
    }
    return true;
  }
  for(const [i,a] of table.entries())for(let j=i+1;j<table.length;j++){
    const b=table[j],s0=b.start-a.start,s1=b.endStart-a.endStart;
    if(max(s0+b.len,s1+b.last)<cutoff||
       a.va===a.vb&&a.va===b.va&&b.va===b.vb&&abs(s0-s1)<EPS||
       a.lo.some((q,k)=>q-b.hi[k]>=required||b.lo[k]-a.hi[k]>=required))continue;
    const speed=max(abs(a.va-b.va),abs(a.va-b.vb),abs(a.vb-b.va),abs(a.vb-b.vb)),pending=[[0,1]];
    let checked=0;
    while(pending.length){
      const [lo,hi]=pending.pop(),t=(lo+hi)*.5,dt=(hi-lo)*.5;
      if(separated(a,b,at(a,t),at(b,t),t,dt,s0,s1,speed))continue;
      if(dt*(speed+abs(s1-s0)+abs(a.last-a.len)+abs(b.last-b.len))<TIME_ERROR||++checked>96)return false;
      pending.push([lo,t],[t,hi]);
    }
  }
  return true;
}
function sweepSpans(spans,s,p,witness,velocity,append){
  let [a,b]=velocity;
  if(a!==b){
    const x=p.b[0]-p.a[0],y=p.b[1]-p.a[1],z=p.b[2]-p.a[2],d2=x*x+y*y+z*z;
    const t=clamp(((s.x-p.a[0])*x+(s.y-p.a[1])*y+(s.z-p.a[2])*z)/d2),u=clamp(t+(s.dx*x+s.dy*y+s.dz*z)/d2);
    const d=b-a;
    b=a+d*u;a+=d*t;
  }
  const axis=witness.axis,[x,y,z]=axis;
  s.motionGroup=witness.id;
  for(let phase=0;phase<PHASES;phase++){
    const t=(phase+.5)/PHASES,lo=a*t,hi=b*t,first=spans.length;
    const r=s.r+max(abs(a),abs(b))/(2*PHASES);
    append(spans,s.x+x*lo,s.y+y*lo,s.z+z*lo,s.x+s.dx+x*hi,s.y+s.dy+y*hi,s.z+s.dz+z*hi,r);
    const n=spans.length-first,d=(b-a)/n;
    for(let i=0;i<n;i++){
      const q=spans[first+i];
      q.kind='tube';q.motionGroup=witness.id;
      q.sweep={axis,phase,a:a+d*i,b:a+d*(i+1),radius:s.r};
    }
  }
}

export function augmentJointSpans(spans,row,size,parts,field,wire,append){
  const witness=row.loop;
  if(witness){
    const n=spans.length,pieces=row.pieces,velocity=pieces.map((_,i)=>motion(i,witness));
    if(n&&Number.isInteger(spans[0].pieceIndex)){
      for(let i=0;i<n;i++){
        const s=spans[i],j=s.pieceIndex;
        if(velocity[j])sweepSpans(spans,s,pieces[j],witness,velocity[j],append);
      }
    }else{
      // Untagged consumers can still supply a whole-path trace: replay the
      // exact per-piece chord subdivision to associate nominal and swept clips.
      const radii=jointPieceRadii(row,size),clips=[];
      let j=0;
      for(let i=0;i<pieces.length;i++){
        clips.length=0;
        const q=pieceChords([pieces[i]]);
        for(let k=0;k<q.length;k+=7)append(clips,q[k],q[k+1],q[k+2],q[k+3],q[k+4],q[k+5],radii[i]+q[k+6]);
        for(const s of clips){
          if(velocity[i]){
            if(j<n)spans[j].motionGroup=witness.id;
            sweepSpans(spans,s,pieces[i],witness,velocity[i],append);
          }
          j++;
        }
      }
      if(j!==n)throw new Error(`${row.wire}: clipped loop spans require pieceIndex`);
    }
  }
  if(row.site)spliceSpans(spans,row,parts??field.meta.splices[wire],append);
}

function atTime(s,t,rpad=0){
  const m=s.sweep;
  if(!m)return s;
  const dt=t-(m.phase+.5)/PHASES,[x,y,z]=m.axis,a=dt*m.a,d=dt*(m.b-m.a);
  const dx=s.dx+x*d,dy=s.dy+y*d,dz=s.dz+z*d;
  return {...s,x:s.x+x*a,y:s.y+y*a,z:s.z+z*a,dx,dy,dz,d2:dx*dx+dy*dy+dz*dz,r:m.radius+rpad};
}

function distance2(a,b){
  const ux=a.dx,uy=a.dy,uz=a.dz,vx=b.dx,vy=b.dy,vz=b.dz;
  const x=a.x-b.x,y=a.y-b.y,z=a.z-b.z;
  const A=a.d2,B=ux*vx+uy*vy+uz*vz,C=b.d2,D=ux*x+uy*y+uz*z,E=vx*x+vy*y+vz*z;
  let s=0,t=0;
  if(A<EPS*EPS)t=C<EPS*EPS?0:clamp(E/C);
  else if(C<EPS*EPS)s=clamp(-D/A);
  else{
    const det=A*C-B*B;
    s=det>A*C*EPS*EPS?clamp((B*E-C*D)/det):clamp(-D/A);
    t=(B*s+E)/C;
    if(t<0){t=0;s=clamp(-D/A);}else if(t>1){t=1;s=clamp((B-D)/A);}
  }
  const dx=x+s*ux-t*vx,dy=y+s*uy-t*vy,dz=z+s*uz-t*vz;
  return dx*dx+dy*dy+dz*dz;
}

function relativeSpeed(a,b){
  if(!b)return max(abs(a.a),abs(a.b));
  const [x,y,z]=a.axis,[u,v,w]=b.axis;
  if(x===u&&y===v&&z===w)return max(abs(a.a-b.a),abs(a.a-b.b),abs(a.b-b.a),abs(a.b-b.b));
  return max(hypot(a.a*x-b.a*u,a.a*y-b.a*v,a.a*z-b.a*w),hypot(a.a*x-b.b*u,a.a*y-b.b*v,a.a*z-b.b*w),
    hypot(a.b*x-b.a*u,a.b*y-b.a*v,a.b*z-b.a*w),hypot(a.b*x-b.b*u,a.b*y-b.b*v,a.b*z-b.b*w));
}

function movingContact(a,b,gap){
  const m=a.sweep??b.sweep,speed=relativeSpeed(m,a.sweep&&b.sweep?b.sweep:null);
  const required=(a.sweep?.radius??a.r)+(b.sweep?.radius??b.r)+gap;
  function search(lo,hi){
    const t=(lo+hi)/2,p=atTime(a,t),q=atTime(b,t),d2=distance2(p,q);
    if(d2<(required-EPS)**2)return {a:p,b:q,gap};
    const pad=speed*(hi-lo)*.5;
    if(d2>=(required+pad-EPS)**2)return null;
    if(pad<=TIME_ERROR){
      if(a.sweep)p.r+=pad;else q.r+=pad;
      return {a:p,b:q,gap};
    }
    return search(lo,t)??search(t,hi);
  }
  return search(m.phase/PHASES,(m.phase+1)/PHASES);
}

function extent(cap,n){
  return cap.radius*sqrt(max(0,1-dot(cap.axis,n)**2))+
    cap.tolerance*(abs(dot(cap.u,n))+abs(dot(cap.v,n)));
}
function separatedCaps(a,b){
  const x=a.x-b.x,y=a.y-b.y,z=a.z-b.z;
  const {cap:c}=a,{cap:d}=b;
  const separated=n=>{
    const start=x*n[0]+y*n[1]+z*n[2],stepA=a.dx*n[0]+a.dy*n[1]+a.dz*n[2],stepB=b.dx*n[0]+b.dy*n[1]+b.dz*n[2];
    const reach=extent(c,n)+extent(d,n)+EPS;
    return start+min(0,stepA)-max(0,stepB)>reach||start+max(0,stepA)-min(0,stepB)<-reach;
  };
  if(separated(c.axis)||separated(d.axis)||separated(c.u)||separated(c.v)||separated(d.u)||separated(d.v))return true;
  const n=unit(cross(c.axis,d.axis));
  return !!n&&separated(n);
}

// null: not a jointly realized pair. Number: gap for the original pair.
// A normalized moving pair carries actual world chord positions for heat/scoring.
export function jointContactFactors(a,b,gap){
  if(a.cap||b.cap)return a.cap&&b.cap&&separatedCaps(a,b)?null:0;
  const p=a.sweep,q=b.sweep;
  if(!p&&!q)return a.groups&&b.groups&&a.groups.some(id=>b.groups.includes(id))?0:gap;
  if(p&&q){
    if(a.motionGroup!==b.motionGroup||p.phase!==q.phase)return null;
  }else if(a.motionGroup===b.motionGroup){
    // Nominal-to-nominal still runs above. A moving member cannot be in its
    // nominal pose during another member's stroke of the very same gland.
    return null;
  }
  return movingContact(a,b,gap);
}

function signedProduct(a,b){return a>0&&b>0?hypot(a,b):max(a,b);}
function cylinderDistance(c,x,y,z){
  const {axis,lo,hi,u,v,tolerance,radius}=c.cap;
  const station=x*axis[0]+y*axis[1]+z*axis[2];
  x-=c.x;y-=c.y;z-=c.z;
  const i=abs(x*u[0]+y*u[1]+z*u[2])-tolerance,j=abs(x*v[0]+y*v[1]+z*v[2])-tolerance;
  return signedProduct(signedProduct(i,j)-radius,max(lo-station,station-hi));
}

function nearestCylinder(c,tube){
  const {x,y,z,dx,dy,dz,d2}=tube,len=sqrt(d2);
  const at=t=>cylinderDistance(c,x+t*dx,y+t*dy,z+t*dz);
  let lo=0,hi=1;
  // Cylinders with a tolerance box are convex. Their signed distance along
  // a chord is convex also; the residual interval bounds any missed dip.
  while((hi-lo)*len>TIME_ERROR){
    const l=(2*lo+hi)/3,h=(lo+2*hi)/3;
    if(at(l)<at(h))hi=h;else lo=l;
  }
  const t=(lo+hi)/2;
  return {x:x+t*dx,y:y+t*dy,z:z+t*dz,d:at(t),error:(hi-lo)*len*.5};
}

// undefined leaves the generic capsule result in place (including hardware
// pairs); null certifies a separated tube/cylinder pair.
export function jointHardwareContact(a,b){
  if(!a.cap&&!b.cap||a.cap&&b.cap)return undefined;
  const c=a.cap?a:b,tube=a.cap?b:a,m=tube.sweep;
  const near=q=>{
    const {x,y,z,d,error}=nearestCylinder(c,q);
    const depth=q.r-d+error;
    return depth>EPS?{x,y,z,depth}:null;
  };
  if(!m)return near(tube);
  const speed=max(abs(m.a),abs(m.b));
  function search(lo,hi){
    const q=atTime(tube,(lo+hi)/2),{x,y,z,d,error}=nearestCylinder(c,q);
    const depth=q.r-d+error,pad=speed*(hi-lo)*.5;
    if(depth>EPS)return {x,y,z,depth};
    if(depth+pad<=EPS)return null;
    if(pad<=TIME_ERROR)return {x,y,z,depth:depth+pad};
    return search(lo,(lo+hi)/2)??search((lo+hi)/2,hi);
  }
  return search(m.phase/PHASES,(m.phase+1)/PHASES);
}
