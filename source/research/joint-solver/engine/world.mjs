export const EPS=1e-6, GRID=2.54;
export const FLAGS={wg:1,fan:2,turn:4,loop:8,toolGnd:16,toolHv:32,toolBranch:64,toolConverters:128,toolRail:256,toolPcb:512,toolLvd:1024,toolOther:2048,pull:4096,stroke:8192,gland:16384,inflate:32768,spreader:65536,halfSpreader:131072};
export const TOOLS=Object.entries(FLAGS).filter(([k])=>k.startsWith('tool')).reduce((a,[,v])=>a|v,0);
export function typed(C,bytes){const b=Buffer.from(bytes,'base64');return new C(b.buffer,b.byteOffset,b.byteLength/C.BYTES_PER_ELEMENT)}
const f64=(a)=>Float64Array.from(a), u8=(a)=>Uint8Array.from(a), i16=(a)=>Int16Array.from(a);
const diag=Math.SQRT1_2;
const toolByOwner={gnd:FLAGS.toolGnd,hv:FLAGS.toolHv,'branch-block':FLAGS.toolBranch,wg:FLAGS.toolConverters,nine:FLAGS.toolConverters,five:FLAGS.toolConverters,'main-rail':FLAGS.toolRail,'main-holder':FLAGS.toolRail,pcb:FLAGS.toolPcb,lvd:FLAGS.toolLvd};
const access=new Set(['switch_reach','dt_hand','dt_withdrawal','restraint','usb_access','battery_access','battery_release','strap_access','breather_exposure']);
const pull=new Set(['cover_remove','carrier_open','blade_pull']);
export function maskFor(p,i){if(i>=p.nsolid)return 0;const id=p.part[p.rowOwner[i]],key=p.key[i],[loop,kind,role]=p.rowClass[i];let m=0;
  if(id==='wg'&&/:(base-spreader|raised-body-fallback)(:|$)/.test(key))m|=FLAGS.wg;
  if(id==='wg'&&/:base-spreader(:|$)/.test(key))m|=FLAGS.spreader;
  if(id==='wg'&&/:fan-(inlet|outlet)(:|$)/.test(key))m|=FLAGS.fan;
  if(kind==='tool'||/tool-zone|driver-zone/.test(key))m|=toolByOwner[id]??FLAGS.toolOther;
  if(pull.has(kind)||/:(cover-remove|cover-pull|fuse-pull|carrier-open|blade-pull)/.test(key))m|=FLAGS.pull;
  if(key.includes(':sweep:')||key.includes(':during:'))m|=FLAGS.stroke;
  if((role.startsWith('gland_')||role.startsWith('dt_'))&&(access.has(kind)||/hand|exit-zone|handoff/.test(key)))m|=FLAGS.gland;
  return m;
}
const sq=t=>t*t;
const hypot=(a,b,c=0)=>Math.sqrt(a*a+b*b+c*c);
const clamp=(v,a,b)=>Math.min(b,Math.max(a,v));
const pos=t=>Math.max(0,t);

import {Traps} from './traps.mjs';
export class World {
  constructor(p){
    this.p=p;this.n=p.part.length;this.ns=p.nsolid;this.nr=this.ns+p.nstub;this.nl=p.ids.length;
    this.pose=new Float64Array(this.n*4);this.pose.fill(-1);
    this.assign=new Int16Array(this.nl);this.slots=new Int16Array(p.slots);this.fan=new Float64Array(2);
    this.leadVariants=new Int16Array(p.partFans?.length??0).fill(-1);
    this.fm=new Float64Array(9*this.n);this.xyz=new Float64Array(3*this.n);this.done=new Uint8Array(this.n);
    const n3=this.nr*3;
    this.lo=new Float64Array(n3);this.hi=new Float64Array(n3);this.gl=new Float64Array(n3);this.gh=new Float64Array(n3);
    this.pt=new Float64Array(3*p.nstub);this.tip=new Float64Array(3*p.nstub);this.dir=new Float64Array(3*p.nstub);this.ld=new Float64Array(n3);
    this.link=new Float64Array(3*p.byWire.length);this.linkDir=new Float64Array(this.link.length);
    this.ax=new Int8Array(this.nr);this.ax.fill(-1);this.r=new Float64Array(this.nr);
    this.rr=new Float64Array(p.nstub);this.rel=new Float64Array(p.nstub);this.pre=new Float64Array(p.nstub);
    this.stock=new Float64Array(this.nl);this.cap=new Float64Array(this.nl);
    this.active=new Uint8Array(this.nr);this.allow=new Uint8Array(this.nr);this.allow.fill(1);
    this.solid=f64(p.solids.flat());this.isSweep=new Uint8Array(this.ns);for(const r of p.sweep)this.isSweep[r]=1;
    this.mountOrigin=f64(p.mount.flatMap(m=>m[3]));this.mountBasis=f64(p.mount.flatMap(m=>m[4]));
    this.localOrigin=f64(p.offset.flat());this.ro=i16(p.rowOwner);this.tm=f64(p.turns);
    this.parent=i16(p.mount.map(m=>m[1]));this.wbasis=this.mountBasis.slice();for(const [k,b] of p.wallBasis)this.wbasis.set(b,k*9);
    this.pair=p.pairs.map(b=>typed(Uint16Array,b));this.pairActor=p.pairActor.map(b=>typed(Int16Array,b));
    this.blocked=p.wallControl?p.pairCount.map(n=>new Uint8Array(n)):null;
    this.prevBearing=p.wallControl?new Int16Array(this.n).fill(-1):null;
    this.exterior=p.exterior?new Map(p.exterior.map(([id,m,t,b])=>[(id*p.mount.length+m)*4+t,b])):null;
    this.args=p.params.map(b=>typed(Float64Array,b));this.case=p.caseMask.map(b=>typed(Uint8Array,b));
    this.advisory=p.advisory.map(b=>typed(Uint8Array,b));
    this.rowMask=Uint32Array.from({length:this.nr},(_,i)=>maskFor(p,i));
    this.masks=p.pairCount.map(n=>new Uint32Array(n));this.enabled=p.pairCount.map(n=>new Uint8Array(n));
    this.gf=p.pairCount.map(n=>new Uint8Array(n));this.wt=p.pairCount.map(n=>new Float64Array(n));
    this.onPart=new Uint8Array(this.n);this.partsAt=Array.from({length:this.n},()=>[]);
    for(let i=0;i<this.nl;i++)this.partsAt[p.landOwner[i]].push(i);
    for(let k=0;k<6;k++){
      const pa=this.pair[k], a=this.args[k], masks=this.masks[k];
      for(let j=0;j<masks.length;j++){
        const x=pa[2*j],y=pa[2*j+1];let flags=this.rowMask[x]|(k===4?0:this.rowMask[y]);
        if(k===3)flags|=FLAGS.turn;
        if(k===0&&((p.rowClass[x]?.[0]&&p.kind[y]!=='route_sweep'&&['reserve','bundle_lane','external_keepout'].includes(p.kind[y]))||
                    (p.rowClass[y]?.[0]&&p.kind[x]!=='route_sweep'&&['reserve','bundle_lane','external_keepout'].includes(p.kind[x]))))flags|=FLAGS.loop;
        masks[j]=flags;this.wt[k][j]=k===0?a[3*j+2]:1;
      }
    }
    const t=p.turnSpace;
    this.trBi=new Uint8Array(t.ports.length);this.trEight=new Uint8Array(t.ports.length);this.trAway=new Uint8Array(t.ports.length);
    this.trBase=new Float64Array(t.ports.length*3);this.trDir=new Float64Array(this.trBase.length);
    this.trL=new Float64Array(t.ports.length*96);this.trH=new Float64Array(this.trL.length);
    this.trAim=new Float64Array(this.trBase.length);this.trObs=typed(Uint16Array,t.obstacles);
    this.trapped=new Uint8Array(t.ports.length);this.trSide=new Float64Array(8*3);
    this.turnRoll=new Int8Array(t.ports.length);this.turnLoad=new Int32Array(t.ports.length*8);
    this.trFlag=new Uint8Array(this.ns);this.partsTurn=new Float64Array(this.n);
    this.counts=new Int32Array(10);this.tmpCount=new Int32Array(10);
    this.motionRev=new Uint32Array(this.n);this.loadRev=new Uint32Array(this.n);this.revision=0;this.mapGeneration=0;
    this.liftModel=!!p.liftModel;
    if(this.liftModel){
      this.raised=new Uint8Array(this.n);this.support=Array.from({length:this.n},()=>[]);
      for(let j=0;j<this.ns;j++)if(p.kind[j]==='body'||p.key[j]?.endsWith(':board'))this.support[this.ro[j]].push(j);
    }
    this.workMat=new Float64Array(9); this.flag=0; this.level=false; this.removed=-1;
    this.stud=p.studInit;this.cert=new Traps(this);
    this.load(p.positions,p.exits,p.fan[3],p.batteryInit,p.fiveInit,p.boardInit);
  }
  load(poses,exits,fan,bat,five,board=this.p.boardInit??0){const r=this.pose;r.fill(-1);for(let k=0;k<poses.length;k++)if(poses[k])r.set(poses[k],k*4);
    this.assign.set(exits);this.fan.set(fan);this.bat=bat;this.five=five;this.board=board;
    this.makeSlots();this.update();
  }
  makeSlots(){this.slots.fill(-1);for(let j=0;j<this.nl;j++)this.slots[this.p.options[j][this.assign[j]][1]]=j}
  config(flag,removed=-1,level=false){
    this.mapGeneration++;
    this.flag=flag;this.skipTwoGap=!!(flag&FLAGS.inflate);this.removed=removed;this.level=level;
    const s=this.p.spreader;
    if(s){const idx=12*s[0],original=this.p.solids[s[0]];for(let j=0;j<6;j++)this.solid[idx+j]=flag&FLAGS.halfSpreader?s[j+1]:original[j];}
    this.onPart.fill(level?0:1);if(level)for(const i of this.p.skeleton)this.onPart[i]=1;
    if(removed>=0)for(const i of this.p.depend[removed])this.onPart[i]=0;
    for(let i=0;i<this.nr;i++)this.allow[i]=this.onPart[this.ro[i]];
    if(this.p.variant==='g')for(let i=0;i<this.ns;i++)if(this.p.rowClass[i][0])this.allow[i]=0;
    for(let k=0;k<6;k++){
      let mask=this.masks[k], pair=this.pair[k], en=this.enabled[k];const q=flag&~FLAGS.inflate;
      for(let i=0;i<en.length;i++){
        const a=pair[2*i],b=pair[2*i+1];
        en[i]=(!this.staticZ||this.staticZ[k][i])&&!(mask[i]&q)&&this.allow[a]&&(k===4||this.allow[b])&&(k!==3||this.allow[this.ns+this.cert.mate[a-this.ns]]);
      }
    }
  }
  setGroup(kind,n){const p=this.p,group=p[kind][n];if(kind==='battery')this.bat=n;else this.five=n;
    for(const r of group.p){const j=r[0]*4;this.pose[j]=r[1];this.pose[j+1]=r[2];this.pose[j+2]=r[3];this.pose[j+3]=r[4]}
    for(const [k,s] of group.s)this.assign[k]=s;
  }
  setPlate(kind,n,m,t,u,v){const p=this.p,g=p[kind][n],start=t*9;this[kind]=n;
    const a=p.turns[start],b=p.turns[start+1],c=p.turns[start+3],d=p.turns[start+4];
    for(const r of g.p){
      const j=r[0]*4;this.pose[j]=r[1];
      if(r[1]===m){this.pose[j+1]=(r[2]+t)&3;this.pose[j+2]=u+a*r[3]+b*r[4];this.pose[j+3]=v+c*r[3]+d*r[4];}
      else{this.pose[j+1]=r[2];this.pose[j+2]=r[3];this.pose[j+3]=r[4];}
    }
    for(const [k,s] of g.s)this.assign[k]=s;
  }
  followFan(){const [fan,wg]=this.p.fan;if(fan<0)return;const a=fan*4,b=wg*4,t=this.pose[b+1]*9,T=this.tm;
    this.pose[a]=this.pose[b];this.pose[a+1]=this.pose[b+1];this.pose[a+2]=this.pose[b+2]+T[t]*this.fan[0]+T[t+1]*this.fan[1];
    this.pose[a+3]=this.pose[b+3]+T[t+3]*this.fan[0]+T[t+4]*this.fan[1];}
  frame(id){
    if(this.done[id])return;const p=this.p, mo=this.mountOrigin, mb=this.mountBasis, o=this.xyz, f=this.fm, r=this.pose;
    const q=id*4,s=id*3,h=id*9; const d=p.hand[id];
    if(d){const j=d[0]*4,m=r[j];const org=m*3,bs=m*9;
      if(d[1]){for(let a=0;a<3;a++)o[s+a]=d[1][a];for(let a=0;a<9;a++)f[h+a]=this.wbasis[bs+a]}
      else {const off=d[2],u=off[0]+r[j+2],v=off[1]+r[j+3],w=off[2];
        for(let a=0;a<3;a++){const k=bs+3*a;o[s+a]=mo[org+a]+mb[k]*u+mb[k+1]*v+mb[k+2]*w;for(let b=0;b<3;b++)f[h+3*a+b]=mb[k+b]}}
    } else if(r[q]<0){const b=p.frames[id];if(b){o.set(b[0],s);f.set(b[1],h)}}
    else {const m=r[q],ms=m*3,mj=m*9,t=r[q+1]*9,parent=this.parent[m],P=parent*9,Q=parent*3;
      if(parent>=0)this.frame(parent);
      const off=this.localOrigin, x=off[s]+r[q+2], y=off[s+1]+r[q+3], z=off[s+2],T=this.tm;
      for(let a=0;a<3;a++){
        const M=mj+3*a,I=h+3*a,F=P+3*a; let b0=mb[M],b1=mb[M+1],b2=mb[M+2],root=mo[ms+a];
        if(parent>=0){const c=f[F],d=f[F+1],e=f[F+2];
          b0=c*mb[mj]+d*mb[mj+3]+e*mb[mj+6];b1=c*mb[mj+1]+d*mb[mj+4]+e*mb[mj+7];b2=c*mb[mj+2]+d*mb[mj+5]+e*mb[mj+8];
          root=o[Q+a]+c*mo[ms]+d*mo[ms+1]+e*mo[ms+2];
        }
        o[s+a]=root+b0*x+b1*y+b2*z;
        f[I]=b0*T[t]+b1*T[t+3]+b2*T[t+6];f[I+1]=b0*T[t+1]+b1*T[t+4]+b2*T[t+7];f[I+2]=b0*T[t+2]+b1*T[t+5]+b2*T[t+8];
      }
    }
    this.done[id]=1;
  }
  box(row,id,s,b,grow){
    const p=this.xyz, f=this.fm, j=row*3, q=id*3, m=id*9;
    let axis=-1,total=-1;const ca=grow?b[s+9]:-1;
    for(let h=0;h<3;h++){
      const a=f[m+3*h],c=f[m+3*h+1],d=f[m+3*h+2],org=p[q+h];
      let low=org+a*b[s+(a>=0?0:3)]+c*b[s+(c>=0?1:4)]+d*b[s+(d>=0?2:5)];
      let high=org+a*b[s+(a>=0?3:0)]+c*b[s+(c>=0?4:1)]+d*b[s+(d>=0?5:2)];
      this.lo[j+h]=low;this.hi[j+h]=high;
      const r=grow?Math.abs(a)*b[s+6]+Math.abs(c)*b[s+7]+Math.abs(d)*b[s+8]:0;
      this.gl[j+h]=low-r;this.gh[j+h]=high+r;
      if(ca>=0&&Math.abs(f[m+3*h+ca])>total){axis=h;total=Math.abs(f[m+3*h+ca]);}
    }
    this.ax[row]=axis;this.r[row]=grow?b[s+10]:0;
  }
  straight(row,owner,d,local,rel,radius){
    const p=this.xyz,f=this.fm,q=owner*3,z=owner*9,a=row*3,k=3*(row+this.ns);
    for(let h=0;h<3;h++){
      const m=z+3*h,F=f[m],G=f[m+1],H=f[m+2];
      const at=p[q+h]+F*d[local]+G*d[local+1]+H*d[local+2];
      const unit=F*d[local+3]+G*d[local+4]+H*d[local+5];
      const dir=rel<0?unit+p[q+h]-at:unit;const tip=rel<0?unit+p[q+h]:at+rel*dir;
      this.pt[a+h]=at;this.tip[a+h]=tip;this.dir[a+h]=dir;
      this.gl[k+h]=this.lo[k+h]=Math.min(at,tip);this.gh[k+h]=this.hi[k+h]=Math.max(at,tip);
    }
    if(rel<0){const n=hypot(this.dir[a],this.dir[a+1],this.dir[a+2]);for(let h=0;h<3;h++)this.dir[a+h]/=n}
    this.rel[row]=rel;this.rr[row]=radius;this.active[row+this.ns]=1;
  }
  liftFromSpreader(mask){
    const p=this.p,s=p.spreader[0],wg=p.fan[1],fan=p.fan[0],body=this.support,r=this.pose,raised=this.raised;
    if(!mask){raised.fill(0);this.box(s,wg,12*s,this.solid,true);}
    const i=3*s,loX=this.lo[i],loY=this.lo[i+1],hiX=this.hi[i],hiY=this.hi[i+1];
    for(let id=0;id<this.n;id++){
      if(mask&&!mask[id])continue;raised[id]=0;
      if(id===wg||id===fan||r[4*id]<0||p.mount[r[4*id]][0]!=='plate')continue;
      for(const j of body[id]){
        this.box(j,id,12*j,this.solid,true);const k=3*j;
        if(this.lo[k]<hiX-EPS&&this.hi[k]>loX+EPS&&this.lo[k+1]<hiY-EPS&&this.hi[k+1]>loY+EPS){raised[id]=1;break;}
      }
    }
    for(let id=0;id<this.n;id++){
      if(mask&&!mask[id])continue;
      let own=id,m=r[4*id];while(m>=0&&this.parent[m]>=0){own=this.parent[m];m=r[4*own];}
      if(raised[own]&&(!mask||mask[own]))this.xyz[3*id+2]+=3;
    }
  }
  update(mask){
    const p=this.p;
    if(this.liftModel&&mask?.[p.fan[1]])mask=null;
    if(mask){for(let i=0;i<this.n;i++)this.done[i]=1-mask[i];}
    else{this.done.fill(0);this.active.fill(0);}
    for(let i=0;i<this.n;i++)if(!this.done[i])this.frame(i);
    if(this.liftModel)this.liftFromSpreader(mask);
    if(this.blocked)for(const [id,rows] of p.wallControl){
      if(mask&&!mask[id])continue;
      const old=this.prevBearing[id],now=this.pose[id*4];if(old===now)continue;
      for(const [kind,index,m] of rows){if(old===m)this.blocked[kind][index]--;if(now===m)this.blocked[kind][index]++;}
      this.prevBearing[id]=now;
    }
    for(let j=0;j<this.ns;j++){
      const k=this.ro[j];if(mask&&!mask[k])continue;
      if(this.isSweep[j])this.active[j]=0;
      else{this.box(j,k,12*j,this.solid,true);this.active[j]=1-this.solid[12*j+11];}
    }
    if(p.battery.length&&(!mask||mask[p.batteryActor]))for(const b of p.battery[this.bat].sweep){const row=b[0],j=row*3;this.active[row]=1;
      for(let k=0;k<3;k++){this.gl[j+k]=this.lo[j+k]=b[k+1];this.gh[j+k]=this.hi[j+k]=b[k+4]}}
    if(p.five.length&&(!mask||mask[p.fiveActor]))for(const b of p.five[this.five].sweep){this.box(b[0],p.fiveActor,1,b,false);this.active[b[0]]=1;}
    if(p.board?.length&&(!mask||mask[p.boardActor]))for(const b of p.board[this.board].sweep){this.box(b[0],p.boardActor,1,b,false);this.active[b[0]]=1;}
    if(this.exterior)for(let id=0;id<this.n;id++){
      if(mask&&!mask[id])continue;const m=this.pose[id*4];if(m<0)continue;
      const group=this.exterior.get((id*p.mount.length+m)*4+this.pose[id*4+1]);
      if(group)for(const b of group){this.box(b[0],id,1,b,false);this.active[b[0]]=1;}
    }
    for(let j=0;j<this.nl;j++){
      const owner=p.landOwner[j];if(mask&&!mask[owner])continue;
      const c=p.options[j][this.assign[j]];
      this.straight(j,owner,c,2,c[8],c[9]);this.pre[j]=c[10];this.stock[j]=c[11];this.cap[j]=c[12]??Infinity;
      for(const k of c[13])if(this.ro[k]===owner)this.active[k]=1;
    }
    if(this.stud>=0)for(const j of p.stud[this.stud].rows)this.active[j]=1;
    for(const s of p.passages)if(!mask||mask[s[1]])this.straight(s[0],s[1],s,2,-1,s[8]);
    for(const s of p.via){const row=s[0]*3,id=s[1];if(mask&&!mask[id])continue;const fo=id*9,po=id*3,f=this.fm;let dot=0;
      for(let h=0;h<3;h++){const m=fo+3*h,a=f[m],b=f[m+1],c=f[m+2];
        dot+=(a*s[5]+b*s[6]+c*s[7])*c;
        this.link[row+h]=this.xyz[po+h]+a*s[2]+b*s[3]+c*s[4];this.linkDir[row+h]=c;}
      for(let h=0;h<3;h++)this.link[row+h]+=this.linkDir[row+h]*s[dot>=0?9:8];
    }
    for(const lane of p.lanes){const row=lane[0],id=this.ro[row];if(mask&&!mask[id])continue;const j=row*3,f=id*9;
      for(let h=0;h<3;h++){const loc=f+3*h;this.ld[j+h]=this.fm[loc]*lane[1]+this.fm[loc+1]*lane[2]+this.fm[loc+2]*lane[3]}}
    for(const [a,b] of p.shadows)this.active[a]=this.active[b];
    this.cert.update(mask);
  }
  close(a,b,r,lo,hi){return lo[a+2]-hi[b+2]<r&&lo[b+2]-hi[a+2]<r&&lo[a]-hi[b]<r&&lo[b]-hi[a]<r&&lo[a+1]-hi[b+1]<r&&lo[b+1]-hi[a+1]<r}
  sep(a,b,lo,hi){
    let ar=a*3,br=b*3;
    const d0=Math.max(lo[ar]-hi[br],lo[br]-hi[ar]);const d1=Math.max(lo[ar+1]-hi[br+1],lo[br+1]-hi[ar+1]);const d2=Math.max(lo[ar+2]-hi[br+2],lo[br+2]-hi[ar+2]);
    const d=Math.max(d0,d1,d2);let g=d>0?hypot(pos(d0),pos(d1),pos(d2)):d;
    if(g>=7)return g;
    let ax=this.ax[a],bx=this.ax[b],ra=this.r[a],rb=this.r[b];
    if(bx>=0&&ax<0){const old=ar;ar=br;br=old;ax=bx;bx=-1;ra=rb;rb=0}
    if(ax<0||(bx>=0&&ax!==bx))return g;
    let rad=0;
    for(let h=0;h<3;h++)if(h!==ax){const x=(lo[ar+h]+hi[ar+h])*.5,y=(lo[br+h]+hi[br+h])*.5;
      const z=pos(Math.abs(x-y)-pos(x-lo[ar+h]-ra)-(hi[br+h]-y)+rb);rad+=z*z;}
    rad=Math.sqrt(rad)-ra-rb;
    const depth=ax===0?d0:ax===1?d1:d2;
    return rad>0||depth>0?hypot(pos(rad),pos(depth)):Math.max(rad,depth);
  }
  laneAllowed(j,b){const l=3*b,h=3*j,ld=this.ld,dir=this.dir;
    if(Math.abs(ld[l]*dir[h]+ld[l+1]*dir[h+1]+ld[l+2]*dir[h+2])<1-EPS)return false;
    for(let i=0;i<3;i++)if(Math.abs(ld[l+i])<1-EPS&&Math.min(this.pt[h+i]-this.lo[l+i],this.hi[l+i]-this.pt[h+i])<this.rr[j])return false;
    return true;
  }
  behind(j,b){const l=3*b,h=3*j,dir=this.dir,pt=this.pt;
    return ((dir[h]>0?this.hi[l]:this.lo[l])-pt[h])*dir[h]+((dir[h+1]>0?this.hi[l+1]:this.lo[l+1])-pt[h+1])*dir[h+1]+((dir[h+2]>0?this.hi[l+2]:this.lo[l+2])-pt[h+2])*dir[h+2]<=EPS;
  }
  hit(k,i){
    const pair=this.pair[k],a=pair[i*2],b=pair[i*2+1];
    if(!this.active[a]||!this.active[b]||this.blocked?.[k][i])return false;
    const lo=this.lo,hi=this.hi,L=this.gl,H=this.gh,aa=3*a,bb=3*b,t=this.args[k];
    if(k===0){if(!this.close(aa,bb,5.01,L,H))return false;
      return t[3*i]-this.sep(a,b,lo,hi)>EPS||(!this.skipTwoGap||t[3*i+1]!==2)&&t[3*i+1]-this.sep(a,b,L,H)>EPS;}
    if(k===1){const j=a-this.ns,r=this.rr[j]+t[4*i+1];if(!this.close(aa,bb,r,L,H))return false;
      if(t[4*i]&&this.behind(j,b)||t[4*i+2]&&this.laneAllowed(j,b))return false;
      const x=Math.max(L[bb]-hi[aa],lo[aa]-H[bb]),y=Math.max(L[bb+1]-hi[aa+1],lo[aa+1]-H[bb+1]),z=Math.max(L[bb+2]-hi[aa+2],lo[aa+2]-H[bb+2]);
      let g=hypot(pos(x),pos(y),pos(z));const axis=this.ax[b];
      if(g<r&&axis>=0){let r2=0;const rd=this.r[b];for(let h=0;h<3;h++)if(h!==axis){const c=(L[bb+h]+H[bb+h])*.5;const s=pos(Math.max(lo[aa+h]-c,c-hi[aa+h])-(H[bb+h]-c)+rd);r2+=s*s}
        g=hypot(pos(Math.sqrt(r2)-rd),pos(axis===0?x:axis===1?y:z));}
      return r-g-EPS>0;
    }
    if(k===2){const r=this.rr[a-this.ns]+this.rr[b-this.ns]+t[i]-EPS;if(!this.close(aa,bb,r,lo,hi))return false;
      return r>hypot(pos(Math.max(lo[bb]-hi[aa],lo[aa]-hi[bb])),pos(Math.max(lo[bb+1]-hi[aa+1],lo[aa+1]-hi[bb+1])),pos(Math.max(lo[bb+2]-hi[aa+2],lo[aa+2]-hi[bb+2])));}
    if(k===3)return this.cert.hit(a-this.ns,b);
    if(k===4){const o=3*i,h=aa+t[o],s=t[o+1];return (s>0?hi[h]:-lo[h])-t[o+2]-EPS>EPS/2}
    return pos(Math.max(lo[bb]-lo[aa],hi[aa]-hi[bb])-EPS)+pos(Math.max(lo[bb+1]-lo[aa+1],hi[aa+1]-hi[bb+1])-EPS)>EPS/2;
  }
  batteryLength(){const d=this.p.batteryParams;if(!d||this.p.batteryActor>=0)return 0;
    const [j,k,g,r]=d,a=j*3,b=k*3,m=this.pose[4*g]*3,w=this.mountOrigin,L=this.link,A=this.linkDir,T=this.tip,D=this.dir;
    const dx=T[b]-L[a],dy=T[b+1]-L[a+1],dz=T[b+2]-L[a+2];
    const chord=hypot(dx,dy,dz),forward=dx*A[a]+dy*A[a+1]+dz*A[a+2],arrive=-(dx*D[b]+dy*D[b+1]+dz*D[b+2]);
    const h=-(A[a]*D[b]+A[a+1]*D[b+1]+A[a+2]*D[b+2]);
    let n=Math.max(chord,r*Math.acos(clamp(h,-1,1)));
    if(Math.abs(h-1)<=EPS)n=turnBound(chord,forward,r,0);
    else if(Math.abs(h)<=EPS)n=turnBound(turnBound(chord,forward,r,Math.PI/2),arrive,r,Math.PI/2);
    return (L[a]-w[m])*A[a]+(L[a+1]-w[m+1])*A[a+1]+(L[a+2]-w[m+2])*A[a+2]+this.rel[k]+this.pre[k]+n;
  }
  batteryBad(){const d=this.p.batteryParams;return d&&this.onPart[d[2]]&&this.batteryLength()>d[4]+EPS?1:0}
  factoryBad(j){const a=2*j,b=a+1,k=3*a,l=3*b;
    return this.allow[this.ns+a]&&this.allow[this.ns+b]&&hypot(this.tip[k]-this.tip[l],this.tip[k+1]-this.tip[l+1],this.tip[k+2]-this.tip[l+2])+this.rel[a]+this.rel[b]>
      Math.min(this.cap[a],this.cap[b])-this.stock[a]-this.stock[b]+EPS;
  }
  turns(countOnly=false){
    const p=this.p,t=p.turnSpace,n=t.ports.length,U=this.trDir,P=this.trBase,T=this.trAim,S=this.trSide,B=this.trBi,E=this.trEight,W=this.trAway,lo=this.trL,hi=this.trH;
    const ts=this.trapped,block=this.partsTurn;ts.fill(0);block.fill(0);E.fill(0);B.fill(0);W.fill(0);
    if(this.flag&FLAGS.turn){this.tmpCount[8]=this.tmpCount[9]=0;return 0}
    const G=this.gl,H=this.gh;
    for(let j=0;j<n;j++){
      const stub=t.ports[j],k=3*j,s=3*stub,r=t.radius[j]; let from=this.tip,dir=this.dir,l=s,rad=this.rr[stub],req=this.rel[stub]>EPS;
      if(t.battery&&j===n-1){from=this.link;dir=this.linkDir;l=3*t.battery[0];rad*=2;req=true;}
      if(!t.internal[j]||!this.active[this.ns+stub]||!this.allow[this.ns+stub]||!req||r<=EPS)continue;
      const target=t.target[j],a=target>=0?this.link:this.tip,d=3*(target>=0?target:t.partner[j]);
      let run=0;for(let z=0;z<3;z++){U[k+z]=dir[l+z];P[k+z]=from[l+z];T[k+z]=a[d+z]-from[l+z];run+=T[k+z]*U[k+z]}
      let length=0;for(let z=0;z<3;z++){T[k+z]-=run*U[k+z];length+=sq(T[k+z]);}
      if(run>0&&Math.sqrt(length)<=run)continue;
      B[j]=1;
      const X=U[k],Y=U[k+1],Z=U[k+2];let ref=0;
      if(Math.abs(Y)<Math.abs(X))ref=1;if(Math.abs(Z)<Math.abs(U[k+ref]))ref=2;
      let dx=ref===0?0:ref===1?-Z:Y,dy=ref===0?Z:ref===1?0:-X,dz=ref===0?-Y:ref===1?X:0;
      const len=hypot(dx,dy,dz);dx/=len;dy/=len;dz/=len;
      const ax=Y*dz-Z*dy,ay=Z*dx-X*dz,az=X*dy-Y*dx;
      S[0]=dx;S[1]=dy;S[2]=dz;S[3]=ax;S[4]=ay;S[5]=az;
      for(let z=0;z<3;z++){S[6+z]=-S[z];S[9+z]=-S[3+z];S[12+z]=diag*(S[z]+S[3+z]);S[15+z]=diag*(S[z]-S[3+z]);S[18+z]=diag*(-S[z]+S[3+z]);S[21+z]=-S[12+z];}
      let want=0;
      for(let roll=0;roll<8;roll++){
        const si=3*roll,o=j*96+12*roll;
        const toward=S[si]*T[k]+S[si+1]*T[k+1]+S[si+2]*T[k+2];
        if(toward>(t.battery&&j===n-1?.5*Math.sqrt(length):0)+EPS)want|=1<<roll;
        for(let h=0;h<3;h++){
          const front=r*U[k+h],side=r*S[si+h],origin=P[k+h];
          for(let i=0;i<4;i++){
            const a=front*t.forward[i],b=front*t.forward[i+1],c=side*t.side[i],d=side*t.side[i+1],j=o+i*3+h;
            lo[j]=origin+Math.min(a,b)+Math.min(c,d)-rad;hi[j]=origin+Math.max(a,b)+Math.max(c,d)+rad;
          }
        }
      }
      W[j]=want;
      for(let h=0;h<3;h++){const drift=r*U[k+h],reach=Math.sqrt(pos(1-U[k+h]*U[k+h]))*r+rad;
        T[k+h]=P[k+h]+Math.min(drift,0)-reach;P[k+h]+=Math.max(drift,0)+reach;}
    }
    const list=this.trObs;
    for(let i=0;i<list.length;i+=2){const j=list[i],b=list[i+1];if(!B[j]||E[j]===255||!this.active[b]||!this.allow[b])continue;
      if(this.flag&&this.rowMask[b]&this.flag)continue;
      const a=3*j,k=3*b;
      if(T[a]>=H[k]||P[a]<=G[k]||T[a+1]>=H[k+1]||P[a+1]<=G[k+1]||T[a+2]>=H[k+2]||P[a+2]<=G[k+2])continue;
      let occ=E[j];for(let s=0;s<8;s++)if(!(occ&(1<<s))){const o=j*96+12*s;
        for(let h=o;h<o+12;h+=3){if(lo[h]<H[k]-EPS&&hi[h]>G[k]+EPS&&lo[h+1]<H[k+1]-EPS&&hi[h+1]>G[k+1]+EPS&&lo[h+2]<H[k+2]-EPS&&hi[h+2]>G[k+2]+EPS){occ|=1<<s;break}}
      }E[j]=occ;
    }
    let count=0,away=0;
    for(let j=0;j<n;j++)if(B[j]){
      const wanted=W[j],obs=E[j],tr=obs===255||t.battery&&j===n-1&&wanted&&(wanted&~obs)===0;
      if(tr){ts[j]=1;count++;block[this.ro[this.ns+t.ports[j]]]+=2}
      else if(wanted&&(wanted&~obs)===0)away++;
    }
    if(!countOnly&&count)this.selectTurns();
    this.tmpCount[8]=count;this.tmpCount[9]=away;return count;
  }
  turnMask(j,b){
    let mask=0;const k=3*b,L=this.gl,H=this.gh,lo=this.trL,hi=this.trH;
    for(let s=0,o=96*j;s<8;s++,o+=12)for(let x=o;x<o+12;x+=3){
      if(lo[x]<H[k]-EPS&&hi[x]>L[k]+EPS&&lo[x+1]<H[k+1]-EPS&&hi[x+1]>L[k+1]+EPS&&lo[x+2]<H[k+2]-EPS&&hi[x+2]>L[k+2]+EPS){mask|=1<<s;break;}
    }
    return mask;
  }
  selectTurns(){
    const n=this.trObs,h=this.turnLoad,t=this.trapped,p=this.p,hits=this.partsTurn;
    this.turnRoll.fill(-1);h.fill(0);
    for(let i=0;i<n.length;i+=2){
      const j=n[i],b=n[i+1];if(!t[j]||!this.active[b]||!this.allow[b]||this.flag&this.rowMask[b])continue;
      const contact=this.turnMask(j,b);if(!contact)continue;const owner=this.ro[b];
      const factor=owner===p.case?12:1;
      for(let r=0;r<8;r++)if(contact&(1<<r))h[8*j+r]+=factor;
    }
    for(let j=0;j<t.length;j++)if(t[j]){
      let score=Infinity,which=-1;
      const want=p.turnSpace.battery&&j===t.length-1?this.trAway[j]:0;
      for(let r=0;r<8;r++)if((!want||want&(1<<r))&&h[8*j+r]<score){score=h[8*j+r];which=r;}
      this.turnRoll[j]=which;
    }
    for(let i=0;i<n.length;i+=2){
      const j=n[i],b=n[i+1],r=this.turnRoll[j];if(r<0||!this.active[b]||!this.allow[b]||this.flag&this.rowMask[b])continue;
      if(this.turnMask(j,b)&(1<<r))hits[this.ro[b]]+=1;
    }
  }
  full(forceTurns=false){
    const c=this.counts;c.fill(0);let total=0,weight=0;
    for(let k=0;k<6;k++){
      const en=this.enabled[k],gf=this.gf[k],wt=this.wt[k],advice=this.advisory[k];
      for(let i=0;i<en.length;i++){const h=en[i]&&this.hit(k,i);gf[i]=h;if(h){if(!advice?.[i])c[k]++;weight+=wt[i]}}
      total+=c[k];
    }
    c[6]=this.batteryBad();weight+=12*c[6];
    for(const j of this.p.factory)c[7]+=this.factoryBad(j)?1:0;
    weight+=6*c[7];total+=c[6]+c[7];
    if(forceTurns||total===0){this.turns();c[8]=this.tmpCount[8];c[9]=this.tmpCount[9];weight+=2*c[8]+.12*c[9];}
    this.weight=weight;this.fixedCount=total;return total+c[8];
  }
}
function turnBound(chord,advance,r,angle){const s=2*r,c=r*angle,h=advance/s+.5*Math.sin(angle),short=s*Math.asin(clamp(h,0,1)),low=Math.max(chord,c);return h<1&&(h<0||low>short-c+EPS)?Math.max(low,Math.PI*s-short-c):low;}
