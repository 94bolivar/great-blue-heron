import {EPS,GRID} from './world.mjs';
const pos=x=>Math.max(0,x),abs=Math.abs;
export const KINDS=6;

export function possibleInZ(w){
  const p=w.p,n=w.n,nr=w.nr,done=new Uint8Array(n),flat=new Uint8Array(n);
  const lo=new Float64Array(nr),hi=new Float64Array(nr),radius=new Float64Array(nr);
  lo.fill(-Infinity);hi.fill(Infinity);
  function fixedZ(k){
    if(done[k])return flat[k];done[k]=1;
    if(p.hand[k]||p.stud.length&&p.stud[0].p[0]===k)return 0;
    const pos=p.positions[k],m=pos?.[0],f=9*k;
    if(!pos)return flat[k]=p.frames[k]?1:0;
    if(Math.abs(w.fm[f+6])>EPS||Math.abs(w.fm[f+7])>EPS||Math.abs(w.fm[f+8])<1-EPS)return 0;
    if(p.opts[k].some(o=>o[0]!==m))return 0;
    const owner=w.parent[m];return flat[k]=owner<0||fixedZ(owner)?1:0;
  }
  for(let i=0;i<n;i++)fixedZ(i);
  for(let j=0;j<w.ns;j++)if(flat[w.ro[j]]&&!w.isSweep[j]){lo[j]=w.gl[j*3+2];hi[j]=w.gh[j*3+2];}
  const sweepSeen=new Uint8Array(w.ns);
  for(const q of p.battery)for(const b of q.sweep){const j=b[0];if(!sweepSeen[j]){lo[j]=Infinity;hi[j]=-Infinity;sweepSeen[j]=1;}
    lo[j]=Math.min(lo[j],b[3]);hi[j]=Math.max(hi[j],b[6]);}
  for(const [actor,groups] of [[p.fiveActor,p.five],[p.boardActor,p.board]])if(actor>=0&&flat[actor]){
    const at=w.xyz[actor*3+2],sign=w.fm[actor*9+8];
    for(const q of groups)for(const b of q.sweep){const j=b[0],a=at+sign*b[3],z=at+sign*b[6];if(!sweepSeen[j]){lo[j]=Infinity;hi[j]=-Infinity;sweepSeen[j]=1;}
      lo[j]=Math.min(lo[j],a,z);hi[j]=Math.max(hi[j],a,z);}
  }
  for(let j=0;j<p.nstub;j++){
    const k=w.ns+j;let maximum=w.rr[j];
    if(j<w.nl){
      if(flat[p.landOwner[j]]){
        const id=p.landOwner[j],at=w.xyz[id*3+2],sign=w.fm[id*9+8];lo[k]=Infinity;hi[k]=-Infinity;
        for(const o of p.options[j]){const a=at+sign*o[4],b=a+sign*o[7]*o[8];lo[k]=Math.min(lo[k],a,b);hi[k]=Math.max(hi[k],a,b);maximum=Math.max(maximum,o[9]);}
      }else for(const o of p.options[j])maximum=Math.max(maximum,o[9]);
    }else if(flat[w.ro[k]]){lo[k]=w.lo[3*k+2];hi[k]=w.hi[3*k+2];}
    radius[k]=maximum;
  }
  if(w.liftModel)for(let j=0;j<nr;j++)hi[j]+=3.;
  return w.pair.map((pairs,k)=>{
    const q=new Uint8Array(pairs.length/2),arg=w.args[k];
    for(let j=0;j<q.length;j++){
      const a=pairs[2*j],b=pairs[2*j+1];let r=Infinity;
      if(k===0)r=Math.max(arg[3*j],arg[3*j+1],0);
      else if(k===1)r=radius[a]+arg[4*j+1];
      else if(k===2)r=radius[a]+radius[b]+arg[j];
      else if(k===3)r=arg[2*j];
      q[j]=k>=4||lo[a]-hi[b]<=r+EPS&&lo[b]-hi[a]<=r+EPS;
    }
    return q;
  });
}

export class Plan {
  constructor(w,id){
    this.id=id;this.w=w;const p=w.p;
    this.parts=new Uint8Array(w.n);for(const k of p.depend[id])this.parts[k]=1;
    this.row=Uint8Array.from(w.ro,k=>this.parts[k]&&(!p.hand[k]||!p.hand[k][1]));
    this.all=[];this.cross=[];
    const perNeighbour=Array.from({length:w.n},()=>Array.from({length:KINDS},()=>[]));
    for(let k=0;k<KINDS;k++){
      const pair=w.pair[k],inc=[],delta=[],conditional=new Set();
      if(p.wallControl)for(const [owner,rows] of p.wallControl)if(this.parts[owner])for(const [kind,i] of rows)if(kind===k)conditional.add(i);
      for(let i=0;i<pair.length/2;i++){
        if(w.staticZ&&!w.staticZ[k][i])continue;
        const a=pair[2*i],b=pair[2*i+1],a0=this.row[a],b0=k===4?0:this.row[b];
        if(a0||b0||k===3&&this.row[w.ns+w.cert.mate[a-w.ns]]||conditional.has(i))inc.push(i);
        if(a0!==b0){
          const signed=a0?i+1:-(i+1);
          delta.push(signed);
          perNeighbour[k===4?w.p.case:w.ro[a0?b:a]][k].push(signed);
        }
      }
      this.all.push(Uint32Array.from(inc));this.cross.push(Int32Array.from(delta));
    }
    const ports=[];
    for(let i=0;i<w.nl;i+=2){const a=this.row[w.ns+i],b=this.row[w.ns+i+1];if(a!==b)ports.push(a?i:i+1);}
    this.ports=Int16Array.from(ports);
    this.isBoard=p.mount[p.positions[id]?.[0]]?.[2]==='board';
    this.isPlate=p.mount[p.positions[id]?.[0]]?.[2]==='plate';
    this.changes=Uint8Array.from(p.depend[id]);
    this.neighbours=[];
    for(let j=0;j<perNeighbour.length;j++){
      const groups=perNeighbour[j],n=groups.reduce((s,c,k)=>s+c.length*(k===3?20:k===5?4:k<3?3:1),0);
      if(n)this.neighbours.push({owner:j,cross:groups.map(a=>Int32Array.from(a)),slot:new Uint32Array(4*n),
        weight:new Float64Array(n),motion:-1,loads:-1,used:0});
    }
    this.cache=null;
  }
}

// Difference rectangles make a translation map linear in touched neighbours
// plus grid cells. Only the scalar scorer can certify the selected pose.
export class Raster {
  constructor(w){
    this.w=w;this.diff=new Float64Array(480*400);this.tail=new Float64Array(400);this.bounds=new Float64Array(6);
    this.output=new Float64Array(3);this.maps=0;this.plates=0;this.milliseconds=0;this.plateMilliseconds=0;this.localMaps=0;this.cells=0;
    this.capture=null;this.cacheHits=0;this.cacheBuckets=0;this.cachedMaps=0;
  }
  put(a,b,c,d,w){
    let i=Math.floor((a+this.refU+EPS-this.u)/this.step)+1,k=Math.ceil((b+this.refU-EPS-this.u)/this.step);
    let j=Math.floor((c+this.refV+EPS-this.v)/this.step)+1,l=Math.ceil((d+this.refV-EPS-this.v)/this.step);
    if(i<0)i=0;if(j<0)j=0;if(k>this.nu)k=this.nu;if(l>this.nv)l=this.nv;
    if(i>=k||j>=l)return;
    const s=this.stride,B=this.diff;
    const a0=i*s+j,a1=k*s+l,a2=i*s+l,a3=k*s+j,A=this.capture;
    B[a0]+=w;B[a1]+=w;B[a2]-=w;B[a3]-=w;
    if(A){const j=A.used++,k=4*j;A.slot[k]=a0;A.slot[k+1]=a1;A.slot[k+2]=a2;A.slot[k+3]=a3;A.weight[j]=w;}
  }
  paint(q,weight,sign){
    const j=this.ax,k=this.ay,s=this.sx*sign,t=this.sy*sign;
    this.put(s>0?q[j]:-q[j+3],s>0?q[j+3]:-q[j],t>0?q[k]:-q[k+3],t>0?q[k+3]:-q[k],weight);
  }
  paintBanded(q,weight,sign,r,cyl){
    const j=this.ax,k=this.ay,s=this.sx*sign,t=this.sy*sign;
    const l=q[j]+cyl,h=q[j+3]-cyl,d=q[k]+cyl,e=q[k+3]-cyl;
    if(r<=.4){const u=.8*r;this.put(s>0?l-u:-h-u,s>0?h+u:-l+u,t>0?d-r:-e-r,t>0?e+r:-d+r,weight);return;}
    const u=.8*r,v=.6*r;
    const x=s>0?l:-h,y=s>0?h:-l,A=t>0?d:-e,B=t>0?e:-d;
    this.put(x-u,y+u,A-r,B+r,weight);
    this.put(x-r,x-u,A-v,B+v,weight);
    this.put(y+u,y+r,A-v,B+v,weight);
  }
  geometry(plan,hard){
    const w=this.w,lo=w.lo,hi=w.hi,L=w.gl,H=w.gh,A=w.active,Q=this.bounds,fix=this.az;
    const step=this.step, spanU=(this.nu-1)*step,spanV=(this.nv-1)*step;
    const absU=this.u-this.refU,absV=this.v-this.refV;
    for(let kind=0;kind<KINDS;kind++){
      const terms=plan.cross[kind],pair=w.pair[kind],arg=w.args[kind],wt=w.wt[kind],enabled=w.enabled[kind],walls=w.case[kind];
      for(let n=0;n<terms.length;n++){
        const it=terms[n],s=it>0?1:-1,j=it*s-1;if(!enabled[j]||w.blocked?.[kind][j])continue;
        const a=pair[j*2],b=pair[j*2+1],x=3*a,y=3*b;if(!A[a]||!A[b])continue;
        const rx=x+fix,ry=y+fix;let r=0,cyl=0;
        const weight=wt[j]+(hard&&walls[j]?10000:0);
        if(kind===0){
          const plain=arg[j*3],grown=w.skipTwoGap&&arg[j*3+1]===2?-1000:arg[j*3+1],wide=grown>-999;
          r=wide?grown:plain;
          if(L[rx]-H[ry]>=Math.max(r,plain)||L[ry]-H[rx]>=Math.max(r,plain))continue;
          const low=wide?L:lo,high=wide?H:hi;
          if(w.ax[a]===fix&&(w.ax[b]<0||w.ax[b]===fix))cyl+=w.r[a];if(w.ax[b]===fix&&(w.ax[a]<0||w.ax[a]===fix))cyl+=w.r[b];
          for(let k=0;k<3;k++){
            const aa=x+k,bb=y+k,ex=wide?pos(plain-r-(lo[aa]-low[aa]+high[aa]-hi[aa]+lo[bb]-low[bb]+high[bb]-hi[bb])*.5):0;
            Q[k]=low[bb]-high[aa]-ex;Q[k+3]=high[bb]-low[aa]+ex;
          }
        }else if(kind===1){
          const wire=a-w.ns,k=4*j;r=w.rr[wire]+arg[k+1];
          if(L[rx]-H[ry]>=r||L[ry]-H[rx]>=r||arg[k]&&w.behind(wire,b)||arg[k+2]&&w.laneAllowed(wire,b))continue;
          for(let h=0;h<3;h++){Q[h]=L[y+h]-hi[x+h];Q[h+3]=H[y+h]-lo[x+h]}
          if(w.ax[b]===fix)cyl=w.r[b];
        }else if(kind===2){
          r=w.rr[a-w.ns]+w.rr[b-w.ns]+arg[j];if(lo[rx]-hi[ry]>=r||lo[ry]-hi[rx]>=r)continue;
          for(let h=0;h<3;h++){Q[h]=lo[y+h]-hi[x+h];Q[h+3]=hi[y+h]-lo[x+h]}
        }else if(kind===3){
          w.cert.paint(this,a-w.ns,b,s,wt[j]*2);
          continue;
        }else if(kind===4){
          const i=3*j,k=arg[i],v=arg[i+1],at=arg[i+2];if(k===fix)continue;
          Q.fill(-Infinity,0,3);Q.fill(Infinity,3);
          if(v>0)Q[k]=at-hi[x+k];else Q[k+3]=-at-lo[x+k];
          this.paint(Q,weight,s);continue;
        }else {
          for(let h=0;h<2;h++)if(h!==fix){
            Q.fill(-Infinity,0,3);Q.fill(Infinity,3);Q[h+3]=lo[y+h]-lo[x+h];this.paint(Q,weight,s);
            Q[h+3]=Infinity;Q[h]=hi[y+h]-hi[x+h];this.paint(Q,weight,s);
          }
          continue;
        }
        if(Q[fix]>=r-EPS||Q[fix+3]<=-r+EPS)continue;
        const away=Math.max(0,Q[fix],-Q[fix+3]);r=Math.sqrt(Math.max(0,r*r-away*away))+cyl;
        const jx=this.ax,jy=this.ay,sx=this.sx*s,sy=this.sy*s;
        if((sx>0?Q[jx]:-Q[jx+3])-r>=absU+spanU||(sx>0?Q[jx+3]:-Q[jx])+r<=absU||
           (sy>0?Q[jy]:-Q[jy+3])-r>=absV+spanV||(sy>0?Q[jy+3]:-Q[jy])+r<=absV)continue;
        this.paintBanded(Q,weight,s,r,cyl);
      }
    }
  }
  cachedGeometry(plan,hard,token,n){
    const w=this.w;let state=plan.cache;const scratch=this.diff;
    if(!state)state=plan.cache={diff:new Float64Array(scratch.length),generation:-1,token:-1,shape:-1};
    let shape=0;for(const id of plan.changes)shape=Math.max(shape,w.motionRev[id]);
    const fresh=state.generation!==w.mapGeneration||state.token!==token||state.shape!==shape||
      state.refU!==this.refU||state.refV!==this.refV||state.u!==this.u||state.v!==this.v||
      state.nu!==this.nu||state.nv!==this.nv||state.step!==this.step||state.hard!==hard;
    if(fresh){
      state.generation=w.mapGeneration;state.token=token;state.shape=shape;state.refU=this.refU;state.refV=this.refV;
      state.u=this.u;state.v=this.v;state.nu=this.nu;state.nv=this.nv;state.step=this.step;state.hard=hard;
      state.diff.fill(0,0,n);state.view=state.diff.subarray(0,n);
    }
    this.diff=state.diff;this.cachedMaps++;
    for(const bucket of plan.neighbours){
      const id=bucket.owner,revision=w.motionRev[id],loads=w.loadRev[id];
      if(!fresh&&bucket.motion===revision&&bucket.loads===loads){this.cacheHits++;continue;}
      if(!fresh){
        const a=bucket.slot,b=bucket.weight,d=this.diff;
        for(let j=0;j<bucket.used;j++){
          const k=4*j,value=b[j];d[a[k]]-=value;d[a[k+1]]-=value;d[a[k+2]]+=value;d[a[k+3]]+=value;
        }
      }
      bucket.motion=revision;bucket.loads=loads;bucket.used=0;this.capture=bucket;
      this.geometry(bucket,hard);this.capture=null;this.cacheBuckets++;
    }
    this.diff=scratch;scratch.set(state.view,0);
  }
  disk(u0,v0,rr,weight){
    if(!Number.isFinite(rr))return;
    const B=this.diff,s=this.stride,nu=this.nu,nv=this.nv,p=this.step,u=this.u,v=this.v;
    for(let i=0;i<nu;i++){
      const dx=u+i*p-u0, rest=rr-dx*dx,j=i*s;
      B[j]+=weight;B[j+s]-=weight;
      if(rest>=0){
        const dv=Math.sqrt(rest),a=Math.max(0,Math.ceil((v0-dv-v-EPS)/p)),b=Math.min(nv,Math.floor((v0+dv-v+EPS)/p)+1);
        if(a<b){B[j+a]-=weight;B[j+s+a]+=weight;B[j+b]+=weight;B[j+s+b]-=weight;}
      }
    }
  }
  leadFields(plan){
    const w=this.w,p=w.p,fix=this.az,ax=this.ax,ay=this.ay,dt=w.tip;
    for(const j of p.factory){
      const a=2*j,b=a+1,ra=w.ns+a,rb=ra+1;
      if(plan.row[ra]===plan.row[rb]||!w.allow[ra]||!w.allow[rb])continue;
      const i=3*(plan.row[ra]?a:b),z=3*(plan.row[ra]?b:a);
      const cap=Math.min(w.cap[a],w.cap[b])-w.stock[a]-w.stock[b]-w.rel[a]-w.rel[b];
      const d0=dt[i+ax]-dt[z+ax],d1=dt[i+ay]-dt[z+ay],d2=dt[i+fix]-dt[z+fix];
      this.disk(this.refU-this.sx*d0,this.refV-this.sy*d1,cap>0?cap*cap-d2*d2:-1,this.factoryWeight??6);
    }
    const g=p.batteryParams;
    if(g&&p.batteryActor<0&&w.onPart[g[2]]){
      const j=g[0]*3,k=g[1]*3,port=plan.row[w.ns+g[1]],gland=plan.parts[g[2]];
      if(port===gland)return;
      const m=w.pose[4*g[2]]*3, d=w.link,A=w.linkDir,a=w.mountOrigin;
      const cap=g[4]-w.pre[g[1]]-w.rel[g[1]]-((d[j]-a[m])*A[j]+(d[j+1]-a[m+1])*A[j+1]+(d[j+2]-a[m+2])*A[j+2]);
      const dir=port?1:-1,s0=dt[k+ax]-d[j+ax],s1=dt[k+ay]-d[j+ay],s2=dt[k+fix]-d[j+fix];
      this.disk(this.refU-dir*this.sx*s0,this.refV-dir*this.sy*s1,cap>0?cap*cap-s2*s2:-1,this.batteryWeight??12);
    }
  }
  fanFields(plan){
    const w=this.w,lead=w.leads;
    if(!lead||!this.fanObstacles)return;
    const Q=this.bounds,fix=this.az,obstacles=this.fanObstacles,boxes=lead.boxes();
    const padWire=this.fanGap;
    for(let i=0;i<boxes.length;i++){
      const b=boxes[i],[wire,hardware]=b,owner=b[8],moves=plan.parts[owner],perm=this.fanPermissions[wire];
      for(let j=0;j<obstacles.length+w.p.nstub;j++){
        const row=j<obstacles.length?obstacles[j]:w.ns+j-obstacles.length;
        if(!w.active[row]||!w.allow[row]||plan.parts[w.ro[row]]===moves||w.ro[row]===owner)continue;
        const stub=row-w.ns;
        if(stub>=0&&this.fanRowWire[stub]===wire||stub<0&&!hardware&&perm.includes(row))continue;
        const at=3*row,L=w.gl,H=w.gh,r=stub<0?0:w.rr[stub]+(hardware?0:padWire);
        for(let k=0;k<3;k++){
          Q[k]=moves?L[at+k]-b[5+k]:b[2+k]-H[at+k];
          Q[k+3]=moves?H[at+k]-b[2+k]:b[5+k]-L[at+k];
        }
        if(Q[fix]>=r-EPS||Q[fix+3]<=-r+EPS)continue;
        this.paintBanded(Q,hardware?.33:.23,1,r,0);
      }
      // A selected lead bundle moves with its host, like a service reserve.
      if(!moves)continue;
      for(const q of boxes){
        if(plan.parts[q[8]]||q[0]===wire)continue;
        for(let k=0;k<3;k++){Q[k]=q[2+k]-b[5+k];Q[k+3]=q[5+k]-b[2+k];}
        const r=hardware||q[1]?0:padWire;
        if(Q[fix]>=r-EPS||Q[fix+3]<=-r+EPS)continue;
        this.paintBanded(Q,.33,1,r,0);
      }
    }
  }
  measure(plan,mount,ax,ay,sx,sy,refU,refV,loU,loV,hiU,hiV,pitch,rng,hard=true,local=false,token=-1){
    const w=this.w, time=performance.now();
    this.entry(plan,mount,ax,ay,sx,sy,refU,refV,loU,loV,hiU,hiV,pitch,rng,hard,token);
    const dt=performance.now()-time;
    this.maps++;this.milliseconds+=dt;
    if(local)this.localMaps++;
    else if(mount>=0&&w.p.mount[mount][2]==='plate'){this.plates++;this.plateMilliseconds+=dt;}
    return this.output;
  }
  entry(plan,mount,ax,ay,sx,sy,refU,refV,loU,loV,hiU,hiV,pitch,rng,hard,token){
    this.ax=ax;this.ay=ay;this.az=3-ax-ay;this.sx=sx;this.sy=sy;this.refU=refU;this.refV=refV;
    if(loU>hiU+EPS||loV>hiV+EPS){this.output[2]=Infinity;return;}
    const w=this.w,step=this.step=pitch,u=this.u=Math.min(hiU,Math.ceil((loU-EPS)/pitch)*pitch),v=this.v=Math.min(hiV,Math.ceil((loV-EPS)/pitch)*pitch);
    const nu=this.nu=Math.max(1,Math.floor((hiU-u+EPS)/pitch)+1),nv=this.nv=Math.max(1,Math.floor((hiV-v+EPS)/pitch)+1),s=this.stride=nv+1;
    this.cells+=nu*nv;
    const bank=this.diff,tail=this.tail;if((nu+1)*s>bank.length||s>tail.length)throw new RangeError('placement map exceeds allocated domain');
    const capacity=(nu+1)*s;tail.fill(0,0,s);
    if(token>=0)this.cachedGeometry(plan,hard,token,capacity);
    else{bank.fill(0,0,capacity);this.geometry(plan,hard);}
    this.leadFields(plan);this.fanFields(plan);
    let targetU=0,targetV=0;
    for(let i=0;i<plan.ports.length;i++){
      const k=plan.ports[i],a=3*k,b=3*(k^1);
      targetU+=refU+sx*(w.tip[b+ax]-w.tip[a+ax]);targetV+=refV+sy*(w.tip[b+ay]-w.tip[a+ay]);
    }
    if(plan.ports.length){targetU/=plan.ports.length;targetV/=plan.ports.length;}else{targetU=refU;targetV=refV;}
    targetU=Math.min(hiU,Math.max(loU,targetU));targetV=Math.min(hiV,Math.max(loV,targetV));
    let xu=refU,xv=refV,best=Infinity,nearest=Infinity,tie=0;
    for(let a=0;a<nu;a++){
      let prefix=0;const row=a*s,hold=u+a*step,du=hold-targetU;
      for(let b=0;b<nv;b++){
        prefix+=bank[row+b];const weight=tail[b]+=prefix;
        if(weight>best+EPS)continue;
        const y=v+b*step,dv=y-targetV,dist=du*du+dv*dv;
        if(weight<best-EPS||dist<nearest-EPS){best=weight;nearest=dist;xu=hold;xv=y;tie=1;}
        else if(dist<=nearest+EPS){if(rng.int(++tie)===0){xu=hold;xv=y;}}
      }
    }
    this.output[0]=xu;this.output[1]=xv;this.output[2]=best;
  }
}
