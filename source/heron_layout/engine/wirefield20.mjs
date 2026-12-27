import {HeadingField} from './field-graph20.mjs';
import {WireClearance,pieceChords} from './field-clear20.mjs';
import {pieceLength,straight} from './field-launch20.mjs';
const EPS=1e-7,{min,max,hypot}=Math;
const xyz=(d,i)=>[d[3*i],d[3*i+1],d[3*i+2]];
const rev=v=>[-v[0],-v[1],-v[2]];
const add=(a,b,t=1)=>[a[0]+b[0]*t,a[1]+b[1]*t,a[2]+b[2]*t];
const separate=(a,b)=>hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
const length=p=>p.reduce((n,q)=>n+pieceLength(q),0);
const sum=p=>p.reduce((n,q)=>n+q.mm,0);
const intersects=(a,b,pad=0)=>a[0]<=b[3]+pad&&a[3]>=b[0]-pad&&a[1]<=b[4]+pad&&a[4]>=b[1]-pad&&a[2]<=b[5]+pad&&a[5]>=b[2]-pad;
const bbox=(a,b,pad=0)=>[min(a[0],b[0])-pad,min(a[1],b[1])-pad,min(a[2],b[2])-pad,max(a[0],b[0])+pad,max(a[1],b[1])+pad,max(a[2],b[2])+pad];

export class WireField {
  constructor(w,meta,{work=15000}={}){
    this.w=w;this.meta=meta;this.clear=new WireClearance(w,meta);this.graph=new HeadingField(this.clear,meta.turn);
    const p=w.p;this.n=p.byWire.length;this.work=work;this.results=new Array(this.n);
    this.segments=Array.from({length:this.n},()=>[]);const ids=new Map(p.byWire.map((id,j)=>[id,j]));
    for(const q of p.passages)this.segments[ids.get(p.wire[q[0]])].push(q[0]);
    const low=[Infinity,Infinity,Infinity],high=[-Infinity,-Infinity,-Infinity];
    for(const r of meta.free)for(let d=0;d<3;d++){low[d]=min(low[d],r[d]);high[d]=max(high[d],r[d+3]);}
    this.inner=[...low,...high];this.ribbon=new Float64Array(6);this.profile=meta.profiles;
    this.measured={calls:0,ms:0,visits:0};this.actorCredit=new Float64Array(w.n);this.signature=new Float64Array(w.nr*6);this.active=w.active.slice();
  }
  port(s){
    const w=this.w;return {at:xyz(w.pt,s),anchor:xyz(w.pt,s),axis:xyz(w.dir,s),relief:w.rel[s],stub:s};
  }
  section(a,b,profile,j,opts){
    const c=this.inner;
    for(let d=0;d<3;d++){
      this.ribbon[d]=min(c[d],a.at[d]-12,b.at[d]-12);this.ribbon[d+3]=max(c[d+3],a.at[d]+12,b.at[d]+12);
    }
    return this.graph.connect(j,a,b,profile,this.ribbon,{work:this.work,...opts});
  }
  sizes(j){
    const w=this.w,t=w.p.traps,a=j*2,b=a+1,[scheduled,shortest,allowed]=t.wires[j],oa=t.choices[a][w.assign[a]],ob=t.choices[b][w.assign[b]];
    const s=oa[0]>=0?a:ob[0]>=0?b:-1,lead=s===a?oa[0]:s===b?ob[0]:-1,mate=s===a?ob:oa;
    const direct=s<0||allowed.includes(lead)&&mate[1].includes(lead);
    const make=k=>({tube:t.sizes[k][0],bend:t.sizes[k][1],profile:k});
    return {a,b,s,mate,scheduled,stock:make(s<0?scheduled:lead),extension:make(scheduled),direct,canSplice:s>=0&&shortest!==null&&mate[1].includes(scheduled)};
  }
  transform(owner,p,translation=true){
    const w=this.w,x=w.xyz,ix=3*owner,f=w.fm,k=9*owner,o=translation?1:0;
    return [o*x[ix]+f[k]*p[0]+f[k+1]*p[1]+f[k+2]*p[2],o*x[ix+1]+f[k+3]*p[0]+f[k+4]*p[1]+f[k+5]*p[2],o*x[ix+2]+f[k+6]*p[0]+f[k+7]*p[1]+f[k+8]*p[2]];
  }
  fromLocal(owner,q){
    const p=(x,translation=true)=>owner<0?x:this.transform(owner,x,translation);
    if(q.tag==='line')return straight(p(q.a),p(q.b));
    const center=p(q.center),radial=p(q.radial,false),u=p(q.tangent,false);
    const a=add(center,radial,q.radius),b=add(add(center,radial,q.radius*Math.cos(q.sweep)),u,q.radius*Math.sin(q.sweep));
    return {a,b,u,n:rev(radial),r:q.radius,phi:q.sweep};
  }
  prefixPermissions(owner){
    const w=this.w,mount=w.pose[4*owner],permit=new Set();
    for(const [row,bearing] of w.p.walls)if(bearing===mount)permit.add(row);
    for(const s of this.meta.obstacles)if(w.ro[s]===owner)permit.add(s);
    return permit;
  }
  batteryPinned(j,ends,profile){
    const w=this.w,battery=this.meta.batteryUnfused,row=this.meta.batteryPinned?.[w.bat],group=w.p.battery[w.bat];
    if(battery?.wire!==j||row?.kind!=='native-choice'||!group)return null;
    if(group.p.some(([i,m,t,u,v])=>{const k=4*i,q=w.pose;return q[k]!==m||q[k+1]!==t||Math.abs(q[k+2]-u)>EPS||Math.abs(q[k+3]-v)>EPS;})||
       group.s.some(([i,s])=>w.assign[i]!==s))return null;
    const pieces=row.positive.map(p=>this.fromLocal(-1,p));this.clear.prefixPermissions=this.prefixPermissions(battery.owner);
    try {if(!this.graph.terminalCheck(j,profile.tube,pieces,...ends))return null;}
    finally {this.clear.prefixPermissions=null;}
    return {mm:length(pieces),pieces,splices:0,expanded:0};
  }
  loopPlan(j,sides,profile){
    const row=this.meta.loop[j],owner=row.owner,permit=this.prefixPermissions(owner),end=row.reverse?0:1,from=sides[end^1],to=sides[end];
    if(row.kind!=='catalogue'||!row.variants.length)return null;
    const w=this.w,passage=this.meta.passes[j][0],center=this.transform(owner,passage.center),axis=this.transform(owner,passage.axis,false);
    const variants=row.variants.map(r=>({r,entry:{at:this.transform(owner,r.entry),axis:this.transform(owner,r.axis,false),relief:0}}));
    variants.sort((a,b)=>separate(a.entry.at,from.at)-separate(b.entry.at,from.at));
    let external=null;
    this.clear.prefixPermissions=permit;
    try {
      for(const x of row.tails){
        if(Math.abs(x.after-to.relief)>EPS||separate(this.transform(owner,x.point),to.at)>EPS||separate(this.transform(owner,x.origin),center)>EPS)continue;
        const pieces=x.pieces.map(p=>this.fromLocal(owner,p));
        if(this.graph.terminalCheck(j,profile.tube,pieces,{},to)){external={mm:length(pieces),pieces,expanded:0};break;}
      }
    } finally {this.clear.prefixPermissions=null;}
    if(!external){
      const tip=add(center,axis,passage.after),head=straight(center,tip);
      const path=this.section({at:tip,axis,relief:0},to,profile,j);
      if(path)external={mm:path.mm+pieceLength(head),pieces:[head,...path.pieces],expanded:path.expanded};
    }
    if(!external)return null;
    for(const {r,entry} of variants.slice(0,8)){
      const fixed=r.pieces.map(p=>this.fromLocal(owner,p));
      if(separate(fixed[0].a,entry.at)>EPS||separate(fixed.at(-1).b,external.pieces[0].a)>EPS)continue;
      this.clear.prefixPermissions=permit;
      let ok;
      try {ok=this.graph.terminalCheck(j,profile.tube,fixed,{},{});}
      finally {this.clear.prefixPermissions=null;}
      if(!ok)continue;
      const state=this.section(from,entry,profile,j,{work:Math.min(this.work,6000)});
      if(state)return {mm:state.mm+length(fixed)+external.mm,pieces:[...state.pieces,...fixed,...external.pieces],
        splices:0,expanded:state.expanded+external.expanded};
    }
    return null;
  }
  regular(j,ends,profile,stock){
    const w=this.w,stages=this.segments[j];
    if(!stages.length)return this.section(ends[0],ends[1],profile,j,{stock});
    if(this.meta.reverse?.[j])ends=ends.toReversed();
    let at=ends[0],mm=0,expanded=0;const pieces=[];
    for(let h=0;h<=stages.length;h++){
      const s=stages[h],a=s===undefined?null:xyz(w.pt,s),b=s===undefined?null:xyz(w.tip,s),d=s===undefined?null:xyz(w.dir,s);
      const target=s===undefined?ends[1]:{at:a,axis:rev(d),relief:0};
      let cap=stock-mm;
      const bat=this.meta.batteryUnfused;
      if(bat?.wire===j&&bat.segmentCap!==null&&
         ((s===undefined&&w.p.landOwner[target.stub]===bat.holder)||(h===0&&w.p.landOwner[at.stub]===bat.holder))){
        const via=this.meta.passes[j][0],relief=s===undefined?via.after:via.before;
        cap=min(cap,bat.segmentCap-relief);
      }
      const route=this.section(at,target,profile,j,{stock:cap});
      if(!route)return null;
      mm+=route.mm;expanded+=route.expanded??0;pieces.push(...route.pieces);
      if(s!==undefined){const pce=straight(a,b);mm+=pieceLength(pce);pieces.push(pce);at={at:b,axis:d,relief:0};}
    }
    return mm<=stock+EPS?{mm,pieces,expanded,splices:0}:null;
  }
  route(j){
    const w=this.w,p=w.p,began=performance.now(),s=this.sizes(j),profile=s.stock;
    const ends=[this.port(s.a),this.port(s.b)];let found=null;
    this.clear.block.fill(0);
    const stock=s.s<0?Infinity:w.cap[s.s],direct=stock-w.stock[s.a]-w.stock[s.b]-(this.meta.stockAllowance?.[j]??0);
    if(this.meta.loop[j]?.kind!=='none'&&this.meta.loop[j])found=this.loopPlan(j,ends,profile);
    else if(s.direct)found=this.batteryPinned(j,ends,profile)??this.regular(j,ends,profile,direct);
    if(s.canSplice){
      const owner=p.landOwner[s.s],mount=w.pose[4*owner];
      let preferredRoll;
      if(p.mount[mount]?.[2]==='wall'){
        for(let k=0;k<3;k++){
          const n=w.fm[9*owner+3*k+2];
          if(Math.abs(n)>1-EPS){preferredRoll=k+(n<0?3:0);break;}
        }
      }
      const splice=(this.meta.splices[j]??[]).filter(x=>(!x.profiles||x.profiles.includes(profile.profile))&&
        (x.factory===undefined||x.factory===s.s%2)).map(x=>({...x,stock:stock-w.stock[s.s]-x.onStock-(this.meta.spliceAllowance?.[j]??0),preferredRoll}));
      const usable=splice.filter(x=>x.stock>=x.before+ends[s.s===s.a?0:1].relief-EPS);
      if(usable.length){
        const [a,b]=s.s===s.a?ends:ends.toReversed(),cap=max(...usable.map(x=>x.stock-x.before));
        if(!found||found.mm>hypot(a.at[0]-b.at[0],a.at[1]-b.at[1],a.at[2]-b.at[2])+60){
          const alternative=this.section(a,b,profile,j,{stock:cap,splice:usable,extension:s.extension});
          if(alternative&&(!found||alternative.mm+60<found.mm))found=alternative;
        }
      }
    }
    const ms=performance.now()-began;this.measured.calls++;this.measured.ms+=ms;this.measured.visits+=found?.expanded??0;
    const src=ends[0].at,dst=ends[1].at,box=bbox(src,dst,profile.bend+12),blocks=[];
    for(let i=0;i<w.n;i++)if(this.clear.block[i])blocks.push([i,this.clear.block[i]]);
    blocks.sort((a,b)=>b[1]-a[1]);
    let trace=null;
    if(found){trace=pieceChords(found.pieces);for(let i=0;i<trace.length;i+=7)for(let d=0;d<3;d++){
      box[d]=min(box[d],trace[i+d]-profile.tube-trace[i+6],trace[i+3+d]-profile.tube-trace[i+6]);
      box[d+3]=max(box[d+3],trace[i+d]+profile.tube+trace[i+6],trace[i+3+d]+profile.tube+trace[i+6]);}}
    return {wire:p.byWire[j],found:!!found,mm:found?.mm??Infinity,splices:found?.splices??0,blockers:blocks.slice(0,8),box,ms,expanded:found?.expanded??0,
      site:found?.site,pieces:found?.pieces,trace};
  }
  all(){this.clear.sync();for(let j=0;j<this.n;j++)this.results[j]=this.route(j);this.syncGeometry();return this.score();}
  syncGeometry(){
    const w=this.w;for(let j=0;j<w.nr;j++){
      const i=3*j,k=6*j;for(let d=0;d<3;d++){this.signature[k+d]=w.gl[i+d];this.signature[k+d+3]=w.gh[i+d];}
    }
    this.active.set(w.active);
  }
  update(parts){
    const w=this.w,region=[],changed=parts instanceof Uint8Array?parts:Uint8Array.from(parts);
    this.clear.sync();
    for(let j=0;j<w.nr;j++){
      const id=w.ro[j];if(!changed[id]||!w.active[j]&&!this.active[j])continue;
      const k=6*j,i=3*j;
      region.push([min(this.signature[k],w.gl[i]),min(this.signature[k+1],w.gl[i+1]),min(this.signature[k+2],w.gl[i+2]),
                   max(this.signature[k+3],w.gh[i]),max(this.signature[k+4],w.gh[i+1]),max(this.signature[k+5],w.gh[i+2])]);
    }
    let evaluated=0,next=this.results.slice();
    for(let j=0;j<this.n;j++){
      const r=this.results[j],a=w.p.landOwner[2*j],b=w.p.landOwner[2*j+1];
      if(changed[a]||changed[b]||!r||region.some(q=>intersects(r.box,q,5))||!r.found&&r.blockers.some(([id])=>changed[id])){
        next[j]=this.route(j);evaluated++;
      }
    }
    return {...this.score(next),evaluated,results:next};
  }
  accept(trial){this.results=trial.results;this.syncGeometry();}
  score(rows=this.results){
    let missing=0,length=0,splices=0;const credit=this.actorCredit;credit.fill(0);
    for(const r of rows){if(!r.found){missing++;for(let j=0;j<r.blockers.length;j++)credit[r.blockers[j][0]]+=(8-j)/8;}
      else {length+=r.mm;splices+=r.splices;}}
    return {missing,length,splices,total:length+60*splices};
  }
}
