const EPS=1e-8, BIN=12, mask=1023;
const {min,max,sqrt,hypot,floor,ceil,abs}=Math;
const key=(x,y,z)=>((x&mask)<<20)|((y&mask)<<10)|(z&mask);
const clamp=t=>min(1,max(0,t));
const gap=(p,a,b)=>max(a-p,p-b,0);
const d2=(x,y,z,L,H,j)=>gap(x,L[j],H[j])**2+gap(y,L[j+1],H[j+1])**2+gap(z,L[j+2],H[j+2])**2;

export function pieceChords(pieces){
  const out=[];
  for(const p of pieces){
    const {a,b,n,u,r,phi}=p;
    if(!r){out.push(...a,...b,0);continue;}
    const steps=max(1,ceil(abs(phi)*r/3)),step=phi/steps,pad=r*step*step/8;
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
  for(let i=0;i<a.length;i+=7)for(let j=0;j<b.length;j+=7){
    const r=clearance+a[i+6]+b[j+6];
    if(segmentSegment(a[i],a[i+1],a[i+2],a[i+3],a[i+4],a[i+5],b,tail,j)<r*r-EPS)return false;
  }
  return true;
}

export class WireClearance {
  constructor(w,metadata){
    this.w=w;this.meta=metadata;this.bins=new Map();this.mark=new Uint32Array(w.nr);
    this.cuts=new Float64Array(8);this.block=new Uint32Array(w.n);this.stamp=0;
    this.blockRow=-1;this.spliceRoll=-1;this.prefixPermissions=null;this.permissions=metadata.permissions.map(r=>new Set(r));
    this.usbNut=w.p.key.indexOf('usb:panel-nut-tool-zone');
    this.routeIndex=new Map(w.p.byWire.map((id,j)=>[id,j]));this.wire=Int16Array.from(w.p.wire,id=>this.routeIndex.get(id));
    this.sync();
  }
  sync(){
    const w=this.w,B=this.bins;B.clear();
    const ids=this.meta.obstacles;
    for(let n=0;n<ids.length+w.p.nstub;n++){
      const j=n<ids.length?ids[n]:w.ns+n-ids.length;
      if(!w.active[j])continue;
      const o=j*3,s=j-w.ns,extra=s<0?0:(s<w.nl?w.cert.tube[s]:w.rr[s])+this.meta.gap;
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
    return true;
  }
  run(wire,r,lines,ox=0,oy=0,oz=0,stub=-1,splice=false){
    for(let i=0;i<lines.length;i+=7){
      if(!this.segment(wire,r+lines[i+6],ox+lines[i],oy+lines[i+1],oz+lines[i+2],
                       ox+lines[i+3],oy+lines[i+4],oz+lines[i+5],i===0&&lines[i+6]===0?stub:-1,splice))return false;
    }
    return true;
  }
  box(ax,ay,az,bx,by,bz,L,H,k,rr){
    const x0=min(ax,bx),x1=max(ax,bx),y0=min(ay,by),y1=max(ay,by),z0=min(az,bz),z1=max(az,bz);
    const near=max(L[k]-x1,x0-H[k],0)**2+max(L[k+1]-y1,y0-H[k+1],0)**2+max(L[k+2]-z1,z0-H[k+2],0)**2;
    if(near>=rr-EPS)return true;
    const dx=bx-ax,dy=by-ay,dz=bz-az;
    if((dx===0)+(dy===0)+(dz===0)>=2)return false;
    const T=this.cuts;T[0]=0;T[1]=1;let n=2;
    if(dx){const a=(L[k]-ax)/dx,b=(H[k]-ax)/dx;if(a>0&&a<1)T[n++]=a;if(b>0&&b<1)T[n++]=b;}
    if(dy){const a=(L[k+1]-ay)/dy,b=(H[k+1]-ay)/dy;if(a>0&&a<1)T[n++]=a;if(b>0&&b<1)T[n++]=b;}
    if(dz){const a=(L[k+2]-az)/dz,b=(H[k+2]-az)/dz;if(a>0&&a<1)T[n++]=a;if(b>0&&b<1)T[n++]=b;}
    for(let i=1;i<n;i++){const q=T[i];let j=i;while(j>0&&T[j-1]>q){T[j]=T[j-1];j--;}T[j]=q;}
    for(let i=1;i<n;i++){
      const u=T[i-1],v=T[i],t=(u+v)/2,X=ax+t*dx,Y=ay+t*dy,Z=az+t*dz;
      let D=0,N=0;
      if(X<L[k]||X>H[k]){D+=dx*dx;N+=dx*(ax-(X<L[k]?L[k]:H[k]));}
      if(Y<L[k+1]||Y>H[k+1]){D+=dy*dy;N+=dy*(ay-(Y<L[k+1]?L[k+1]:H[k+1]));}
      if(Z<L[k+2]||Z>H[k+2]){D+=dz*dz;N+=dz*(az-(Z<L[k+2]?L[k+2]:H[k+2]));}
      if(!D)return false;
      const g=min(v,max(u,-N/D));if(d2(ax+g*dx,ay+g*dy,az+g*dz,L,H,k)<rr-EPS)return false;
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
    const [x,y,z]=p,[a,b,c]=axis,len=part.length,rad=part.radius,t=part.axialPad;
    if(!this.cylinderSpace(wire,x,y,z,a,b,c,-t,len+t,rad))return false;
    if(!part.access){this.spliceRoll=-1;return true;}
    const [loc,low,high,tube]=part.access,h=len*.5+loc,X=x+a*h,Y=y+b*h,Z=z+c*h;
    const attempt=roll=>{
      const k=roll%3,sign=roll<3?1:-1;
      if(abs(axis[k])>=EPS||!this.cylinderSpace(wire,X,Y,Z,k===0?sign:0,k===1?sign:0,k===2?sign:0,low,high,tube))return false;
      this.spliceRoll=roll;return true;
    };
    const preferred=part.preferredRoll;
    if(preferred!==undefined&&attempt(preferred))return true;
    for(let k=0;k<3;k++)for(const roll of [k,k+3])if(roll!==preferred&&attempt(roll))return true;
    return false;
  }
  cylinderSpace(wire,x,y,z,a,b,c,low,high,r){
    const X0=x+min(a*low,a*high)-r*(1-abs(a)),X1=x+max(a*low,a*high)+r*(1-abs(a));
    const Y0=y+min(b*low,b*high)-r*(1-abs(b)),Y1=y+max(b*low,b*high)+r*(1-abs(b));
    const Z0=z+min(c*low,c*high)-r*(1-abs(c)),Z1=z+max(c*low,c*high)+r*(1-abs(c));
    const w=this.w,L=w.gl,H=w.gh,B=this.bins,stamp=++this.stamp;
    for(let J=floor(X0/BIN);J<=floor(X1/BIN);J++)
      for(let K=floor(Y0/BIN);K<=floor(Y1/BIN);K++)
        for(let M=floor(Z0/BIN);M<=floor(Z1/BIN);M++){
          const rows=B.get(key(J,K,M));if(!rows)continue;
          for(const row of rows){
            if(this.mark[row]===stamp)continue;this.mark[row]=stamp;
            const s=row-w.ns;if(s>=0&&this.wire[s]===wire)continue;
            const j=3*row,padding=s<0?0:s<w.nl?w.cert.tube[s]:w.rr[s];
            if(L[j]>X1+padding+EPS||H[j]<X0-padding-EPS||L[j+1]>Y1+padding+EPS||H[j+1]<Y0-padding-EPS||
               L[j+2]>Z1+padding+EPS||H[j+2]<Z0-padding-EPS)continue;
            this.blockRow=row;this.block[w.ro[row]]++;return false;
          }
        }
    return true;
  }
}

function segmentSegment(ax,ay,az,bx,by,bz,C,D,j){
  const ux=bx-ax,uy=by-ay,uz=bz-az,vx=D[j]-C[j],vy=D[j+1]-C[j+1],vz=D[j+2]-C[j+2];
  const wx=ax-C[j],wy=ay-C[j+1],wz=az-C[j+2];
  const a=ux*ux+uy*uy+uz*uz,b=ux*vx+uy*vy+uz*vz,c=vx*vx+vy*vy+vz*vz,d=ux*wx+uy*wy+uz*wz,e=vx*wx+vy*wy+vz*wz;
  let s=0,t=0;
  if(a<EPS)t=c<EPS?0:clamp(e/c);
  else if(c<EPS)s=clamp(-d/a);
  else{
    const det=a*c-b*b;s=det>EPS?clamp((b*e-c*d)/det):0;t=(b*s+e)/c;
    if(t<0){t=0;s=clamp(-d/a);}else if(t>1){t=1;s=clamp((b-d)/a);}
  }
  return (wx+ux*s-vx*t)**2+(wy+uy*s-vy*t)**2+(wz+uz*s-vz*t)**2;
}
