const EPS=1e-8, BIN=12, mask=1023;
const {min,max,sqrt,hypot,floor,ceil,abs}=Math;
const key=(x,y,z)=>((x&mask)<<20)|((y&mask)<<10)|(z&mask);
const clamp=t=>min(1,max(0,t));
const gap=(p,a,b)=>max(a-p,p-b,0);

const EMPTY=[];
const far=(b,i,p,x0,y0,z0,x1,y1,z1)=>b[i]-x1>p||x0-b[i+3]>p||b[i+1]-y1>p||y0-b[i+4]>p||b[i+2]-z1>p||z0-b[i+5]>p;

export function pieceChords(pieces,pitch=3){
  const out=[];
  for(const p of pieces){
    const {a,b,n,u,r,phi}=p;
    if(!r){out.push(...a,...b,0);continue;}
    const steps=max(1,ceil(abs(phi)*r/pitch)),step=phi/steps,pad=r*step*step/8;
    let x=a[0],y=a[1],z=a[2];
    for(let j=1;j<=steps;j++){
      const s=r*Math.sin(step*j),c=r*(1-Math.cos(step*j));
      const q=j===steps?b:[a[0]+u[0]*s+n[0]*c,a[1]+u[1]*s+n[1]*c,a[2]+u[2]*s+n[2]*c];
      out.push(x,y,z,...q,pad);x=q[0];y=q[1];z=q[2];
    }
  }
  return Float64Array.from(out);
}

export function spanGap(first,last,clearance){
  const a=pieceChords(first),b=pieceChords(last),tail=b.subarray(3);
  for(let i=0;i<a.length;i+=7){
    const x=min(a[i],a[i+3]),X=max(a[i],a[i+3]),y=min(a[i+1],a[i+4]),Y=max(a[i+1],a[i+4]),
      z=min(a[i+2],a[i+5]),Z=max(a[i+2],a[i+5]),tube=clearance+a[i+6];
    for(let j=0;j<b.length;j+=7){
      const r=tube+b[j+6];
      if(min(b[j],b[j+3])-X>=r||x-max(b[j],b[j+3])>=r||
         min(b[j+1],b[j+4])-Y>=r||y-max(b[j+1],b[j+4])>=r||
         min(b[j+2],b[j+5])-Z>=r||z-max(b[j+2],b[j+5])>=r)continue;
      if(segmentSegment(a[i],a[i+1],a[i+2],a[i+3],a[i+4],a[i+5],b,tail,j)<r*r-EPS)return false;
    }
  }
  return true;
}

export class WireClearance {
  constructor(w,metadata){
    this.w=w;this.meta=metadata;this.bins=new Map();this.mark=new Uint32Array(w.nr);
    this.cuts=new Float64Array(8);this.block=new Uint32Array(w.n);this.stamp=0;
    this.blockRow=-1;this.prefixPermissions=null;this.permissions=metadata.permissions.map(r=>new Set(r));
    this.knownLead=false;this.ignoreFans=false;this.fanViews=[];
    this.jointBlock=null;this.jointSpliceCost=null;this.splicePrice=0;this.changedActors=null;
    this.barrelFits=null;this.ownSplice=null;
    this.usbNut=w.p.key.indexOf('usb:panel-nut-tool-zone');
    this.routeIndex=new Map(w.p.byWire.map((id,j)=>[id,j]));this.wire=Int16Array.from(w.p.wire,id=>this.routeIndex.get(id));
    this.sync();
  }
  sync(){
    const w=this.w,B=this.bins,fans=w.leads;B.clear();
    fans?.evaluate?.();
    this.fanBoxes=fans?.boxes(true)??EMPTY;
    this.fanViews.length=0;
    for(const [f,{world}] of (fans?.families??EMPTY).entries())if(world.variant&&(!fans.usable||fans.usable[f]))this.fanViews.push(world);
    this.fanAabbs=this.fanViews.length?EMPTY:this.fanBoxes;
    const ids=this.meta.obstacles;
    for(let n=0;n<ids.length+w.p.nstub;n++){
      const j=n<ids.length?ids[n]:w.ns+n-ids.length,s=j-w.ns;
      if(!w.active[j]||!w.allow[j])continue;
      const o=j*3,extra=s<0?0:(s<w.nl?w.cert.tube[s]:w.rr[s])+this.meta.gap;
      const Lo=w.gl,Hi=w.gh;
      const x0=floor((Lo[o]-extra)/BIN),y0=floor((Lo[o+1]-extra)/BIN),z0=floor((Lo[o+2]-extra)/BIN),
        x1=floor((Hi[o]+extra)/BIN),y1=floor((Hi[o+1]+extra)/BIN),z1=floor((Hi[o+2]+extra)/BIN);
      for(let x=x0;x<=x1;x++)for(let y=y0;y<=y1;y++)for(let z=z0;z<=z1;z++){
        const m=key(x,y,z);let b=B.get(m);if(b===undefined)B.set(m,b=[]);b.push(j);
      }
    }
  }
  segment(wire,r,ax,ay,az,bx,by,bz,skip=-1,splice=false){
    const w=this.w,B=this.bins,L=w.gl,H=w.gh,basis=this.permissions[wire],stamp=++this.stamp;
    const x0=min(ax,bx),x1=max(ax,bx),y0=min(ay,by),y1=max(ay,by),z0=min(az,bz),z1=max(az,bz);
    const xx0=floor((x0-r)/BIN),xx1=floor((x1+r)/BIN),yy0=floor((y0-r)/BIN),yy1=floor((y1+r)/BIN),zz0=floor((z0-r)/BIN),zz1=floor((z1+r)/BIN);
    const rr=r*r;
    for(let i=xx0;i<=xx1;i++)for(let j=yy0;j<=yy1;j++)for(let k=zz0;k<=zz1;k++){
      const bucket=B.get(key(i,j,k));if(!bucket)continue;
      for(const row of bucket){
        if(this.mark[row]===stamp)continue;this.mark[row]=stamp;
        if(this.changedActors&&!this.changedActors[w.ro[row]])continue;
        const o=3*row;
        if(row>=w.ns){const s=row-w.ns;if(this.wire[s]===wire)continue;
          const R=r+(s<w.nl?w.cert.tube[s]:w.rr[s])+this.meta.gap;
          if(L[o]-x1>=R||x0-H[o]>=R||L[o+1]-y1>=R||y0-H[o+1]>=R||L[o+2]-z1>=R||z0-H[o+2]>=R)continue;
          if(segmentSegment(ax,ay,az,bx,by,bz,w.pt,w.tip,3*s)>=R*R-EPS)continue;
        }else{
          if(!splice&&(basis.has(row)||this.prefixPermissions?.has(row))||
             skip>=0&&!splice&&row===this.usbNut&&w.ro[row]===w.p.landOwner[skip]||
             skip>=0&&!splice&&w.behind(skip,row)&&
             (w.ro[row]===w.p.landOwner[skip]||w.p.options[skip][w.assign[skip]][13].includes(row)))continue;
          if(L[o]-x1>=r||x0-H[o]>=r||L[o+1]-y1>=r||y0-H[o+1]>=r||L[o+2]-z1>=r||z0-H[o+2]>=r)continue;
          const axis=w.ax[row];
          if(axis>=0){ if(this.cylinder(row,ax,ay,az,bx,by,bz,r))continue; }
          else if(this.box(ax,ay,az,bx,by,bz,L,H,o,rr))continue;
        }
        this.blockRow=row;this.block[w.ro[row]]++;return false;
      }
    }
    if(this.jointBlock?.(wire,r,ax,ay,az,bx,by,bz))return false;
    return this.ignoreFans||!(this.fanViews.length||this.fanAabbs.length)||
      this.fanSegment(wire,r,ax,ay,az,bx,by,bz,x0,y0,z0,x1,y1,z1);
  }
  fanBlock(owner){
    this.blockRow=-1;
    if(owner>=0)this.block[owner]++;
    return false;
  }
  fanSegment(wire,r,ax,ay,az,bx,by,bz,x0,y0,z0,x1,y1,z1){
    if(this.ignoreFans)return true;
    const gap=this.meta.gap,wide=r+gap,rr=r*r;
    // A fan footprint only prunes candidates. Its swept tube AABBs can
    // contain considerable empty space, especially around a quarter bend.
    for(const a of this.fanViews){
      if(far(a.footprint,0,wide,x0,y0,z0,x1,y1,z1))continue;
      const v=a.variant,b=a.bounds;
      for(let j=0;j<v.wire.length;j++){
        const h=v.hardware[j],k=6*j;
        if(v.wire[j]===wire&&(!h||this.knownLead)||far(b,k,h?r:wide,x0,y0,z0,x1,y1,z1))continue;
        if(h){
          if(!this.box(ax,ay,az,bx,by,bz,b,a.highs,k,rr))return this.fanBlock(a.owner);
        }else{
          const lines=this.w.leads.chordsFor(a,j),radius=wide+a.radii[j];
          for(let i=v.offsets[j];i<v.offsets[j+1];i+=7){
            const R=radius+lines[i+6];
            if(segmentSegment(ax,ay,az,bx,by,bz,lines,lines,i,i+3)<R*R-EPS)return this.fanBlock(a.owner);
          }
        }
      }
    }
    for(const b of this.fanAabbs){
      const h=b[1],p=h?r:wide;
      if(b[0]===wire&&(!h||this.knownLead)||far(b,2,p,x0,y0,z0,x1,y1,z1))continue;
      if(!this.box(ax,ay,az,bx,by,bz,b,b,2,p*p,3))return this.fanBlock(b[8]??-1);
    }
    return true;
  }
  fanLeg(wire,r,{a,b}){
    const [x,y,z]=a,[X,Y,Z]=b;
    return this.fanSegment(wire,r,x,y,z,X,Y,Z,min(x,X),min(y,Y),min(z,Z),max(x,X),max(y,Y),max(z,Z));
  }
  continuationGap(pieces,head,tail,tube){
    if(!head&&!tail)return true;
    const n=pieces.length,right=n-tail,stations=new Float64Array(n+1),chords=new Array(n);
    const nonlocal=12*Math.PI*tube,radius=2*tube+this.meta.gap;
    for(let i=0;i<n;i++){
      const {a,b,r,phi}=pieces[i];
      stations[i+1]=stations[i]+(r?r*abs(phi):hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2]));
    }
    // Check cross-join self clearance, not the adjacent material at the join.
    // Clip chord pairs by the same along-wire locality threshold as native.
    for(let i=0;i<right;i++)for(let j=max(i+1,i<head?head:right);j<n;j++){
      if(stations[j+1]-stations[i]<nonlocal)continue;
      const a=chords[i]??=pieceChords([pieces[i]]),b=chords[j]??=pieceChords([pieces[j]]);
      const di=(stations[i+1]-stations[i])*7/a.length,dj=(stations[j+1]-stations[j])*7/b.length;
      for(let u=0;u<a.length;u+=7)for(let v=0;v<b.length;v+=7){
        const required=nonlocal-(stations[j]+dj*(v/7)-stations[i]-di*(u/7));
        if(required>dj)continue;
        const r=radius+a[u+6]+b[v+6];
        if(segmentSegment(a[u],a[u+1],a[u+2],a[u+3],a[u+4],a[u+5],b,b,v,v+3,di,dj,required)<r*r-EPS)return false;
      }
    }
    return true;
  }
  piece(wire,r,p,stub=-1){
    const {a,b,n,u,phi}=p,R=p.r;
    if(R===undefined)return this.segment(wire,r,...a,...b,stub);
    const steps=max(1,ceil(abs(phi)*R/3)),chords=phi/steps;
    const point=t=>{
      const x=R*Math.sin(t),y=R*(1-Math.cos(t));
      return [a[0]+u[0]*x+n[0]*y,a[1]+u[1]*x+n[1]*y,a[2]+u[2]*x+n[2]*y];
    };
    // Subdivide only a refused chord. Its arc still has the full tube radius;
    // a tighter sagitta bound avoids false hits on near-parallel exits.
    const clear=(lo,hi,A,B,budget)=>{
      const gap=hi-lo;
      if(this.segment(wire,r+R*gap*gap/8,...A,...B))return true;
      if(!budget)return false;
      if(!this.segment(wire,r,...A,...A)||!this.segment(wire,r,...B,...B))return false;
      const mid=(lo+hi)*.5,M=point(mid);
      return clear(lo,mid,A,M,budget-1)&&clear(mid,hi,M,B,budget-1);
    };
    let previous=a;
    for(let i=1;i<=steps;i++){
      const theta=i*chords,next=i===steps?b:point(theta);
      if(!clear(theta-chords,theta,previous,next,3))return false;
      previous=next;
    }
    return true;
  }
  run(wire,r,lines,ox=0,oy=0,oz=0,stub=-1,splice=false){
    for(let i=0;i<lines.length;i+=7){
      if(!this.segment(wire,r+lines[i+6],ox+lines[i],oy+lines[i+1],oz+lines[i+2],
                       ox+lines[i+3],oy+lines[i+4],oz+lines[i+5],i===0&&lines[i+6]===0?stub:-1,splice))return false;
    }
    return true;
  }
  box(ax,ay,az,bx,by,bz,L,H,k,rr,highOffset=0){
    const x0=min(ax,bx),x1=max(ax,bx),y0=min(ay,by),y1=max(ay,by),z0=min(az,bz),z1=max(az,bz),h=k+highOffset;
    const near=max(L[k]-x1,x0-H[h],0)**2+max(L[k+1]-y1,y0-H[h+1],0)**2+max(L[k+2]-z1,z0-H[h+2],0)**2;
    if(near>=rr-EPS)return true;
    const dx=bx-ax,dy=by-ay,dz=bz-az;
    if((dx===0)+(dy===0)+(dz===0)>=2)return false;
    const T=this.cuts;T[0]=0;T[1]=1;let n=2;
    if(dx){const a=(L[k]-ax)/dx,b=(H[h]-ax)/dx;if(a>0&&a<1)T[n++]=a;if(b>0&&b<1)T[n++]=b;}
    if(dy){const a=(L[k+1]-ay)/dy,b=(H[h+1]-ay)/dy;if(a>0&&a<1)T[n++]=a;if(b>0&&b<1)T[n++]=b;}
    if(dz){const a=(L[k+2]-az)/dz,b=(H[h+2]-az)/dz;if(a>0&&a<1)T[n++]=a;if(b>0&&b<1)T[n++]=b;}
    for(let i=1;i<n;i++){const q=T[i];let j=i;while(j>0&&T[j-1]>q){T[j]=T[j-1];j--;}T[j]=q;}
    for(let i=1;i<n;i++){
      const u=T[i-1],v=T[i],t=(u+v)/2,X=ax+t*dx,Y=ay+t*dy,Z=az+t*dz;
      let D=0,N=0;
      if(X<L[k]||X>H[h]){D+=dx*dx;N+=dx*(ax-(X<L[k]?L[k]:H[h]));}
      if(Y<L[k+1]||Y>H[h+1]){D+=dy*dy;N+=dy*(ay-(Y<L[k+1]?L[k+1]:H[h+1]));}
      if(Z<L[k+2]||Z>H[h+2]){D+=dz*dz;N+=dz*(az-(Z<L[k+2]?L[k+2]:H[h+2]));}
      if(!D)return false;
      const g=min(v,max(u,-N/D));
      if(gap(ax+g*dx,L[k],H[h])**2+gap(ay+g*dy,L[k+1],H[h+1])**2+gap(az+g*dz,L[k+2],H[h+2])**2<rr-EPS)return false;
    }
    return true;
  }
  cylinder(row,ax,ay,az,bx,by,bz,r){
    const w=this.w,j=3*row,k=w.ax[row],L=w.lo,H=w.hi,G=w.gl;
    const dx=bx-ax,dy=by-ay,dz=bz-az;
    const tx=(L[j]+H[j])/2,ty=(L[j+1]+H[j+1])/2,tz=(L[j+2]+H[j+2])/2;
    const pad=hypot(L[j]-G[j],L[j+1]-G[j+1],L[j+2]-G[j+2]),rad=w.r[row]+pad;
    const low=L[j+k]-pad,high=H[j+k]+pad;
    function at(t){
      const x=ax+t*dx,y=ay+t*dy,z=az+t*dz;
      const along=k===0?x:k===1?y:z,radial=k===0?hypot(y-ty,z-tz):k===1?hypot(x-tx,z-tz):hypot(x-tx,y-ty);
      return hypot(gap(along,low,high),max(0,radial-rad));
    }
    let a=0,b=1;
    for(let k=0;k<10;k++){const l=(2*a+b)/3,h=(a+2*b)/3;if(at(l)<at(h))b=h;else a=l;}
    return at((a+b)/2)-hypot(dx,dy,dz)*(b-a)/2>=r-EPS;
  }
  spliceSpace(wire,p,axis,part){
    const [x,y,z]=p,[a,b,c]=axis,len=part.separation??part.length,rad=part.radius,t=part.axialPad;
    const nearOffset=part.nearOffset?.[0]??-len*.5;
    const lo=part.barrel?min(part.barrel.a[0],part.barrel.b[0])-nearOffset-t:-t;
    const hi=part.barrel?max(part.barrel.a[0],part.barrel.b[0])-nearOffset+t:len+t;
    this.splicePrice=Infinity;
    if(!this.cylinderSpace(wire,x,y,z,a,b,c,lo,hi,rad))return false;
    const far=[x+a*len,y+b*len,z+c*len],site={part:part.id,near:p,far,axis};
    if(this.barrelFits&&!this.barrelFits(site,part))return false;
    this.splicePrice=this.jointSpliceCost?.(wire,site,part)??0;
    return Number.isFinite(this.splicePrice);
  }
  cylinderSpace(wire,x,y,z,a,b,c,low,high,r){
    const rx=r*sqrt(max(0,1-a*a)),ry=r*sqrt(max(0,1-b*b)),rz=r*sqrt(max(0,1-c*c));
    const X0=x+min(a*low,a*high)-rx,X1=x+max(a*low,a*high)+rx;
    const Y0=y+min(b*low,b*high)-ry,Y1=y+max(b*low,b*high)+ry;
    const Z0=z+min(c*low,c*high)-rz,Z1=z+max(c*low,c*high)+rz;
    const axial=x*a+y*b+z*c,amin=axial+low,amax=axial+high;
    const w=this.w,L=w.gl,H=w.gh,B=this.bins,stamp=++this.stamp;
    for(let J=floor(X0/BIN);J<=floor(X1/BIN);J++)
      for(let K=floor(Y0/BIN);K<=floor(Y1/BIN);K++)
        for(let M=floor(Z0/BIN);M<=floor(Z1/BIN);M++){
          const rows=B.get(key(J,K,M));if(!rows)continue;
          for(const row of rows){
            if(this.mark[row]===stamp)continue;this.mark[row]=stamp;
            if(this.changedActors&&!this.changedActors[w.ro[row]])continue;
            const s=row-w.ns;if(s>=0&&this.wire[s]===wire)continue;
            const j=3*row,padding=s<0?0:s<w.nl?w.cert.tube[s]:w.rr[s];
            if(L[j]>X1+padding+EPS||H[j]<X0-padding-EPS||L[j+1]>Y1+padding+EPS||H[j+1]<Y0-padding-EPS||
               L[j+2]>Z1+padding+EPS||H[j+2]<Z0-padding-EPS)continue;
            // The oriented end faces can separate objects whose world AABBs overlap.
            const h=3*s;
            const from=s<0?(a>=0?L[j]:H[j])*a+(b>=0?L[j+1]:H[j+1])*b+(c>=0?L[j+2]:H[j+2])*c
              : w.pt[h]*a+w.pt[h+1]*b+w.pt[h+2]*c;
            const to=s<0?(a>=0?H[j]:L[j])*a+(b>=0?H[j+1]:L[j+1])*b+(c>=0?H[j+2]:L[j+2])*c
              : w.tip[h]*a+w.tip[h+1]*b+w.tip[h+2]*c;
            if(min(from,to)-padding>amax+EPS||max(from,to)+padding<amin-EPS)continue;
            // The AABB and axial plane are only broad phases. A foreign
            // straight can miss the circular wall even when both overlap.
            if(s>=0){
              const ax=w.pt[h]-x,ay=w.pt[h+1]-y,az=w.pt[h+2]-z;
              const dx=w.tip[h]-w.pt[h],dy=w.tip[h+1]-w.pt[h+1],dz=w.tip[h+2]-w.pt[h+2];
              const station=a*ax+b*ay+c*az,slope=a*dx+b*dy+c*dz,speed=hypot(dx,dy,dz);
              const distance=t=>{
                const u=ax+t*dx,v=ay+t*dy,w=az+t*dz,q=station+t*slope;
                return hypot(gap(q,low,high),max(0,hypot(u-q*a,v-q*b,w-q*c)-r));
              };
              let left=0,right=1;
              for(let k=0;k<18;k++){
                const p=(2*left+right)/3,q=(left+2*right)/3;
                if(distance(p)<distance(q))right=q;else left=p;
              }
              if(distance((left+right)/2)-speed*(right-left)/2>=padding-EPS)continue;
            }else{
              // Box support on the radial plane can certify extra corner
              // clearance without admitting uncertain intersections.
              const mx=(L[j]+H[j])/2-x,my=(L[j+1]+H[j+1])/2-y,mz=(L[j+2]+H[j+2])/2-z;
              const t=mx*a+my*b+mz*c,u=mx-t*a,v=my-t*b,w=mz-t*c,dist=hypot(u,v,w);
              if(dist>EPS&&(dist-r)*dist>
                 (abs(u)*(H[j]-L[j])+abs(v)*(H[j+1]-L[j+1])+abs(w)*(H[j+2]-L[j+2]))/2+EPS)continue;
            }
            this.blockRow=row;this.block[w.ro[row]]++;return false;
          }
        }
    if(this.ignoreFans)return true;
    for(const a of this.fanViews){
      if(far(a.footprint,0,EPS,X0,Y0,Z0,X1,Y1,Z1))continue;
      for(let i=0;i<a.variant.wire.length;i++)
        if(!far(a.bounds,6*i,EPS,X0,Y0,Z0,X1,Y1,Z1))return this.fanBlock(a.owner);
    }
    for(const b of this.fanAabbs)if(!far(b,2,EPS,X0,Y0,Z0,X1,Y1,Z1))return this.fanBlock(b[8]??-1);
    return true;
  }
}

export function segmentSegment(ax,ay,az,bx,by,bz,C,D,j,k=j,di=0,dj=0,required=0){
  const ux=bx-ax,uy=by-ay,uz=bz-az,vx=D[k]-C[j],vy=D[k+1]-C[j+1],vz=D[k+2]-C[j+2];
  const wx=ax-C[j],wy=ay-C[j+1],wz=az-C[j+2];
  const a=ux*ux+uy*uy+uz*uz,b=ux*vx+uy*vy+uz*vz,c=vx*vx+vy*vy+vz*vz,d=ux*wx+uy*wy+uz*wz,e=vx*wx+vy*wy+vz*wz;
  let s=0,t=0;
  if(a<EPS)t=c<EPS?0:clamp(e/c);
  else if(c<EPS)s=clamp(-d/a);
  else{
    const det=a*c-b*b;s=det>EPS?clamp((b*e-c*d)/det):0;t=(b*s+e)/c;
    if(t<0){t=0;s=clamp(-d/a);}else if(t>1){t=1;s=clamp((b-d)/a);}
  }
  if(dj*t-di*s<required){
    if(!di)t=max(t,required/dj);
    else if(!dj)s=min(s,-required/di);
    else{
      const slope=di/dj,start=required/dj;
      const x=ux-slope*vx,y=uy-slope*vy,z=uz-slope*vz,den=x*x+y*y+z*z;
      const lo=max(0,-required/di),hi=min(1,(dj-required)/di);
      s=den>EPS?min(hi,max(lo,-(x*(wx-start*vx)+y*(wy-start*vy)+z*(wz-start*vz))/den)):lo;
      t=start+slope*s;
    }
  }
  return (wx+ux*s-vx*t)**2+(wy+uy*s-vy*t)**2+(wz+uz*s-vz*t)**2;
}
