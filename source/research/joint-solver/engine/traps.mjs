import {Buffer} from 'node:buffer';
const EPS=1e-8, abs=Math.abs, max=Math.max, min=Math.min, sq=Math.sqrt;
const offsets=[-.875,-.75,-.625,-.5,-.375,-.25,-.125,0,.125,.25,.5,.75,1];
const encode=a=>Buffer.from(a.buffer).toString('base64');
const decode=s=>{const b=Buffer.from(s,'base64');return new Uint16Array(b.buffer,b.byteOffset,b.byteLength/2);};

export function compileTraps(p){
  const t=p.traps,n=p.nstub,ns=p.nsolid;let count=0;
  for(const q of t.ports){q[5]=decode(q[5]);count+=q[5].length;}
  const pairs=new Uint16Array(count*2),actors=new Int16Array(count*2),args=new Float64Array(count*2),walls=new Uint8Array(count);
  const meta=new Array(n),end=new Int16Array(n),kind=t.kinds,actor=new Int16Array(p.part.length).fill(-1);
  for(let j=0;j<p.actor.length;j++)for(const k of p.depend[p.actor[j]])actor[k]=j;
  const size=max(...t.sizes.map(q=>q[0]+q[1]));
  let j=0;
  for(const q of t.ports){const [s,f,,,,obs]=q;meta[s]=q;end[s]=f;
    for(const b of obs){const a=ns+s,k=2*j;
      pairs[k]=a;pairs[k+1]=b;actors[k]=actor[p.rowOwner[a]];actors[k+1]=actor[p.rowOwner[b]];
      args[k]=size;args[k+1]=1;walls[j]=p.rowOwner[b]===p.case?1:0;j++;
    }
  }
  p.wallControl=p.wallControl.map(([id,v])=>[id,v.filter(e=>e[0]!==3)]);
  const controls=new Map(p.wallControl);j=0;
  for(const q of t.ports)for(const b of q[5]){const m=t.wall[b];if(m>=0)for(const id of q[4]){let group=controls.get(id);if(!group)controls.set(id,group=[]);group.push([3,j,m]);}j++;}
  p.wallControl=[...controls];p.pairs[3]=encode(pairs);p.pairActor[3]=encode(actors);p.params[3]=encode(args);p.caseMask[3]=encode(walls);p.pairCount[3]=count;
  p.sweepGroups[3]='';t.meta=meta;t.end=end;t.kind=Uint8Array.from(kind);
}

export class Traps {
  constructor(w){
    this.w=w;this.t=w.p.traps;this.n=w.p.nstub;
    const n=this.n;this.start=new Float64Array(3*n);this.axis=new Int8Array(n);this.sign=new Int8Array(n);
    this.run=new Float64Array(n);this.dist=new Float64Array(n);this.r=new Float64Array(n);this.tube=new Float64Array(n);this.splice=new Float64Array(n);
    this.axes=new Int8Array(n*2);this.err=new Float64Array(n);this.mate=this.t.end;this.valid=new Uint8Array(n);
  }
  update(mask){
    const w=this.w,t=this.t,ns=w.ns,D=w.dir,pt=w.pt,T=w.tip,ms=w.pose,F=w.wbasis;
    for(const q of t.ports){const [s,f,j,g]=q,o=s*3,fo=f*3,a=j*2,b=a+1;
      if(mask&&!mask[w.ro[ns+s]]&&!mask[w.ro[ns+f]]&&(g<0||!mask[g]))continue;
      const [scheduled,minRelief,admitted]=t.wires[j];
      const oa=t.choices[a][w.assign[a]],ob=t.choices[b][w.assign[b]];
      const lead=oa[0]>=0?oa[0]:ob[0],other=oa[0]>=0?ob:oa;
      const direct=lead>=0&&other[1].includes(lead)&&admitted.includes(lead);
      const splice=lead>=0&&other[1].includes(scheduled)&&minRelief!==null;
      const special=s===a?oa[0]:s===b?ob[0]:-1;
      const sizes=t.sizes,ss=sizes[scheduled],ds=sizes[lead>=0?lead:scheduled];
      let radius=ss[0],bend=ss[1];
      if(special>=0||direct&&!splice||direct&&g>=0){radius=ds[0];bend=ds[1];}
      else if(direct){radius=min(radius,ds[0]);bend=min(bend,ds[1]);}
      this.r[s]=bend;this.tube[s]=radius;this.splice[s]=splice?minRelief:Infinity;
      let axis=-1;
      for(let k=0;k<3;k++)if(abs(D[o+k])===1.){axis=k;break;}
      if(axis<0){this.valid[s]=0;continue;}
      let sign=D[o+axis],start=T;
      if(g>=0){const normal=F[9*ms[g*4]+3*axis+2];if(abs(normal)!==1.){this.valid[s]=0;continue;}
        if(sign*normal<0){start=pt;sign=-sign;}}
      this.valid[s]=1;this.axis[s]=axis;this.sign[s]=sign;this.aux(s,axis,sign,start,o,pt,fo);
    }
  }
  aux(s,k,sign,p,o,f,q){
    const a=(k+1)%3,b=(k+2)%3;this.axes[2*s]=a;this.axes[2*s+1]=b;
    this.start[o]=p[o];this.start[o+1]=p[o+1];this.start[o+2]=p[o+2];
    this.dist[s]=Math.hypot(f[q]-p[o],f[q+1]-p[o+1],f[q+2]-p[o+2]);this.run[s]=sign*(f[q+k]-p[o+k]);
    this.err[s]=err(max(1.,this.r[s],this.tube[s],abs(p[o]),abs(p[o+1]),abs(p[o+2]),abs(f[q]),abs(f[q+1]),abs(f[q+2])));
  }
  compulsory(s,station,r,e){
    const route=r*Math.asin(station/r)+e;if(this.splice[s]<=route)return false;
    const f=this.run[s];if(f < -e||f>station)return true;
    return this.dist[s]>r*Math.asin(min(station,max(0.,f+e))/r)+e;
  }
  permitted(s,b){
    const w=this.w;
    if(s>=w.nl)return false;
    const attached=w.ro[b]===w.p.landOwner[s]&&w.p.kind[b]!=='external_keepout'&&w.p.kind[b]!=='bundle_lane';
    const v=w.p.options[s][w.assign[s]][13],bound=v.includes(b);
    if(attached||bound){const k=this.axis[s],sign=this.sign[s],j=b*3+k;
      const nominal=attached||w.p.kind[b]==='lug'||w.p.roles[w.ro[b]]==='dt_contact';
      if(sign*((sign>0?(nominal?w.hi:w.gh)[j]:(nominal?w.lo:w.gl)[j])-w.pt[3*s+k])<=0)return true;}
    return false;
  }
  // A witness covers the whole transverse reach disk at a compulsory plane.
  // Each candidate plane uses native tube rounding and the active lead profile.
  hit(s,b){
    const w=this.w,t=this.t,o=3*s,j=3*b;
    if(!this.valid[s]||!w.active[b]||!w.active[w.ns+s])return false;
    const p=this.start,L=w.gl,H=w.gh,r=this.r[s],tube=this.tube[s],k=this.axis[s],sign=this.sign[s];
    const a=this.axes[2*s],c=this.axes[2*s+1],x=p[o+a],y=p[o+c],z=p[o+k];
    const near=sign*((sign>0?L:H)[j+k]-z),end=sign*((sign>0?H:L)[j+k]-z);
    if(near>=r+tube||end<=-tube||x<L[j+a]-r-tube||x>H[j+a]+r+tube||y<L[j+c]-r-tube||y>H[j+c]+r+tube)return false;
    if(this.permitted(s,b))return false;
    if(t.kind[b]===2){
      const d=w.ax[b];if(d<0||d===k||w.ro[b]===w.p.landOwner[s]||w.ro[b]===w.p.landOwner[this.mate[s]])return false;
      const side=3-k-d,ro=w.r[b],lower=w.lo,upper=w.hi;
      const normal0=lower[j+d],normal1=upper[j+d],mid=(lower[j+k]+upper[j+k])*.5,ct=(lower[j+side]+upper[j+side])*.5;
      const pad=L[j+k]===lower[j+k]?0:lower[j+k]-L[j+k],sidePad=lower[j+side]-L[j+side];
      const middle=sign*(mid-z),front=middle-ro-pad;
      const e=max(this.err[s],err(max(1,ro,abs(normal0),abs(normal1),abs(mid),abs(ct),pad,sidePad))),re=r-e;
      for(let i=0;i<9;i++){
        const at=i<6?front-(-.5+.25*i)*tube:middle-(8-i)*pad,advance=at+e;
        if(at<=e||advance>=re||!this.compulsory(s,advance,re,e))continue;
        const lateral=reach(re,advance)+e,v=p[o+d];if(v-lateral<normal0+e||v+lateral>normal1-e)continue;
        const along=max(0,abs(z+sign*at-mid)-pad+e),across=max(0,abs(p[o+side]-ct)+lateral-sidePad+e);
        if(max(0,Math.hypot(along,across)-ro)-tube+e<0)return true;
      }
      return false;
    }
    const depth=min(x-L[j+a],H[j+a]-x,y-L[j+c],H[j+c]-y);
    if(near>EPS&&near<r-EPS&&depth>=0&&depth+tube-reach(r,near)>EPS&&this.compulsory(s,near+EPS,r,EPS))return true;
    const gap=depth>=0?0:Math.hypot(max(0,L[j+a]-x,x-H[j+a]),max(0,L[j+c]-y,y-H[j+c]));
    const e=max(this.err[s],err(max(1,abs(L[j]),abs(L[j+1]),abs(L[j+2]),abs(H[j]),abs(H[j+1]),abs(H[j+2])))),re=r-e;
    const thick=H[j+k]-L[j+k];
    for(const f of offsets){const shift=tube*f,at=near+shift,advance=at+e;
      if(shift>thick||at<=e||advance>=re)continue;
      const lateral=reach(re,advance)+e,across=depth>=0?max(0,lateral-depth):lateral+gap;
      if(Math.hypot(max(0,-shift)+e,across)-tube+e<0&&this.compulsory(s,advance,re,e))return true;
    }
    return false;
  }
  // Learned groups are witnesses, not blacklists: recompute each cross-section
  // and require every transverse slice to remain covered in the current pose.
  union(s,obs){
    const w=this.w,o=3*s,P=this.start,k=this.axis[s],u=this.axes[2*s],v=this.axes[2*s+1],sign=this.sign[s],R=this.r[s],tube=this.tube[s],L=w.gl,H=w.gh;
    if(!this.valid[s]||!w.active[w.ns+s])return false;
    const eligible=[];
    for(const b of obs){
      const j=3*b;
      if(!w.active[b]||!w.allow[b]||this.t.kind[b]!==1||
         L[j]-P[o]>R+tube||P[o]-H[j]>R+tube||L[j+1]-P[o+1]>R+tube||P[o+1]-H[j+1]>R+tube||
         L[j+2]-P[o+2]>R+tube||P[o+2]-H[j+2]>R+tube||this.permitted(s,b))continue;
      const mount=this.t.wall[b];if(mount>=0&&this.t.meta[s][4].some(owner=>w.pose[4*owner]===mount))continue;
      eligible.push(3*b);
    }
    if(eligible.length<2)return false;
    for(const b of eligible){
      const face=sign*((sign>0?L:H)[b+k]-P[o+k]);
      for(let n=1;n<=3;n++){
        const t=face-.25*tube*n;
        if(t<=EPS||t>=R-EPS||!this.compulsory(s,t+EPS,R,EPS))continue;
        const x=P[o+k]+sign*t,r=reach(R,t)+EPS,ul=P[o+u]-r,uh=P[o+u]+r,vl=P[o+v]-r,vh=P[o+v]+r;
        const rect=[],cuts=[ul,uh];
        for(const q of eligible){
          if(max(L[q+k]-x,x-H[q+k],0)+EPS>=tube||L[q+u]>=uh||H[q+u]<=ul||L[q+v]>=vh||H[q+v]<=vl)continue;
          const a=L[q+u]+EPS,b=H[q+u]-EPS;
          rect.push([a,b,L[q+v]+EPS,H[q+v]-EPS]);
          if(a>ul&&a<uh)cuts.push(a);if(b>ul&&b<uh)cuts.push(b);
        }
        if(rect.length<2)continue;
        cuts.sort((a,b)=>a-b);rect.sort((a,b)=>a[2]-b[2]);
        let full=true;
        for(let i=1;i<cuts.length;i++){
          const a=cuts[i-1],b=cuts[i];if(a===b)continue;
          let until=vl;
          for(const [left,right,lo,hi] of rect){
            if(left>a||right<b)continue;
            if(lo>until)break;
            until=max(until,hi);if(until>=vh)break;
          }
          if(until<vh){full=false;break;}
        }
        if(full)return true;
      }
    }
    return false;
  }
  paint(raster,s,b,mover,weight){
    if(!this.valid[s]||this.permitted(s,b))return;
    const w=this.w,t=this.t,P=this.start,o=s*3,j=b*3,k=this.axis[s],sign=this.sign[s],R=this.r[s],tube=this.tube[s],Q=raster.bounds;
    const L=w.gl,H=w.gh,fix=raster.az,cy=t.kind[b]===2?w.ax[b]:-1;
    if(cy===k)return;
    const front=(sign>0?L:H)[j+k]-P[o+k];
    for(let from=0;from<R;from+=2.5){
      const to=min(from+2.5,R),lateral=reach(R,to),inset=lateral>tube?lateral-tube:(lateral-tube)*Math.SQRT1_2;
      for(let a=0;a<3;a++){
        const n=cy>=0?a===cy?lateral+L[j+a]-w.lo[j+a]:max(0,inset)+.30*w.r[b]:inset;
        Q[a]=L[j+a]-P[o+a]+n;Q[a+3]=H[j+a]-P[o+a]-n;
      }
      Q[k]=front-(sign>0?to:-from);Q[k+3]=front-(sign>0?from:-to);
      if(Q[fix]<EPS&&Q[fix+3]>-EPS&&Q[raster.ax]<Q[raster.ax+3]&&Q[raster.ay]<Q[raster.ay+3])raster.paint(Q,weight,mover);
    }
  }
}
const reach=(r,t)=>t*t/(r+sq(r*r-t*t));
const err=q=>max(EPS,2**(Math.floor(Math.log2(q))-42));
