import {Solver} from './solver.mjs';
import {EPS,GRID} from './world.mjs';
import {LaunchLibrary} from './launch-library.mjs';
import {WireQuality} from './quality20.mjs';
import {WireField} from './wirefield20.mjs';
import {WallStock} from './wall-stock.mjs';
import {WallStrip} from './wall-strip.mjs';
import {FuseCorridor} from './fuse-corridor.mjs';
import {LeadFans} from './lead-fans.mjs';
import {Congestion} from './congestion.mjs';
import {LaunchCrowding} from './launch-crowding.mjs';
import {acceptAdmission,admissionState,betterCold,qualifyCurrent,searchAdmission} from './joint-admission.mjs';

const localSnapshot=w=>({pose:w.pose.slice(),assign:w.assign.slice(),fan:w.fan.slice(),leadVariants:w.leadVariants.slice()});
const save=(s,d)=>{const w=s.w;d.pose.set(w.pose);d.assign.set(w.assign);d.fan.set(w.fan);d.leadVariants.set(w.leadVariants);d.bat=w.bat;d.five=w.five;d.stud=w.stud;d.board=s.board;};
const cut=(x,a,b)=>Math.max(a,Math.min(b,x));
const LEN=[.25,1,2,4,8,16,32];
function betterRoute(a,b){
  if(a.missing!==b.missing)return a.missing<b.missing;
  const w=(a.overlap-b.overlap)-.4*(a.clear_fans-b.clear_fans)-.1*(a.priority_fans-b.priority_fans);
  return w<-EPS||Math.abs(w)<=EPS&&a.total<b.total-EPS;
}

export class FastSolver extends Solver {
  constructor(p,field=p.field??null){
    super(p,p.boardSeeds);const w=this.w;
    this.softWires=p.softStock??[];
    this.stockObstacles=this.softWires.length?Uint16Array.from(p.kind.flatMap((kind,j)=>
      (['body','board','flange','fastener','lug','reserve','mount_seat'].includes(kind)&&j<p.nsource)?[j]:[])):null;
    this.rolls=new LaunchLibrary(w,new Set(p.byWire));
    this.rolls.forModel(p);
    // The launcher is a soft comparator. Exact screen evaluation is performed by Python.
    w.turns=(countOnly)=>{
      const s=this.rolls.score(!countOnly),n=this.rolls.dead;
      w.partsTurn.set(this.rolls.credit);w.tmpCount[8]=n;w.tmpCount[9]=s;return n;
    };
    this.cadence=4;this.learned=[];this.rules=[];this.learnCount=0;this.swapPlans=new Map();
    this.quality=new WireQuality(w);this.field=field?new WireField(w,field):null;
    this.pending=localSnapshot(w);
    this.wallStock=this.field?new WallStock(this.field,this.softWires):null;
    this.fuse=this.idx['five-inline-fuse'];
    this.strip=this.field?new WallStrip(this,this.fuse):null;
    this.fuseCorridor=this.field?new FuseCorridor(this):null;
    if(this.field)this.field.fuseCorridor=this.fuseCorridor;
    this.leads=p.partFans?.length?new LeadFans(w,field):null;w.leads=this.leads;
    this.wgFan=p.requireWgFan?p.partFans?.findIndex(f=>p.part[f.owner]==='wg')??-1:-1;
    if(p.requireWgFan&&this.wgFan<0)throw new Error('required WG fan catalogue is missing');
    this.fanFamily=new Int16Array(w.n).fill(-1);
    for(const [family,data] of (p.partFans??[]).entries()){
      this.fanFamily[data.owner]=family;
      for(const variant of data.variants)for(const [stub] of variant.picks)this.fixed[stub]=1;
    }
    this.leadPenalty=0;this.leadCredit=new Float64Array(w.n);
    this.suspendedWeights=w.wt.map(weights=>new Float64Array(weights.length));
    if(this.leads){
      this.map.fanObstacles=field.obstacles;this.map.fanPermissions=field.permissions;this.map.fanGap=field.gap;
      const index=new Map(p.byWire.map((id,j)=>[id,j]));
      this.map.fanRowWire=Int16Array.from(p.wire,id=>index.get(id)??-1);
    }
    this.congestion=this.field?new Congestion(this.field):null;
    this.launchCrowding=this.field?new LaunchCrowding(this.field):null;
    this.congestionCredit=new Float64Array(w.n);
    this.lateBase=localSnapshot(w);
    this.launchPressure=new Float64Array(w.n);
    this.studMove=this.studPart<0?null:this.studIndices??this.plan[this.studPart].all;
    this.portOrders=this.w.partsAt.map(m=>Int16Array.from(m.filter(j=>!this.fixed[j]&&p.options[j].length>1)));
  }
  initialise(seed,flag,removed,layer){
    this.w.leadVariants.fill(-1);
    super.initialise(seed,flag,removed,layer);
    if(this.leads)for(let i=0;i<this.w.leadVariants.length;i++){
      this.leads.select(i,32,true);
      if(!this.leads.install(i))throw new Error(`cannot assign a lead fan to ${this.p.part[this.p.partFans[i].owner]}`);
      this.w.update(this.plan[this.p.partFans[i].owner].parts);
    }
    this.countSync(false);this.syncLead();
    this.launchPressure.fill(0);this.congestionCredit.fill(0);
    if(this.strip&&removed===this.fuse)this.strip.select(this.r,true);
    this.learnCount=this.unionCount(this.pairCount);
  }
  leadCosts(){
    const q=this.leads?.evaluate()??{penalty:0,clear:0,priority:0};
    if(this.wgFan>=0){
      const i=this.wgFan,owner=this.p.partFans[i].owner,hits=this.leads.ownHits[i];
      if(hits){q.penalty+=2+Math.min(6,hits);q.credit[owner]+=2+hits;}
    }
    return q;
  }
  requireClearWg(){
    if(this.wgFan<0)return true;
    const [ordinal]=this.leads.clearCompatible(this.wgFan,1);
    if(ordinal===undefined)return false;
    this.w.leadVariants[this.wgFan]=ordinal;
    return true;
  }
  syncLead(q=this.leadCosts()){
    this.leadPenalty=q.penalty;
    if(q.credit)this.leadCredit.set(q.credit);
  }
  reselectFans(ref){
    if(!this.leads)return true;
    const w=this.w;
    for(let i=0;i<w.leadVariants.length;i++){
      const owner=this.p.partFans[i].owner,k=4*owner;
      if(w.pose[k]===ref.pose[k]&&w.pose[k+1]===ref.pose[k+1]&&w.pose[k+2]===ref.pose[k+2]&&w.pose[k+3]===ref.pose[k+3])continue;
      this.leads.select(i,32,false);
      if(!this.leads.install(i))return false;
      w.update(this.plan[owner].parts);
    }
    return true;
  }
  alternateFan(owner){
    const i=this.fanFamily[owner],w=this.w;
    if(i<0)return false;
    const n=this.p.partFans[i].variants.length,previous=w.leadVariants[i],next=this.r.int(n);
    if(n<2||next===previous)return false;
    w.leadVariants[i]=next;
    if(this.leads.install(i))return true;
    w.leadVariants[i]=previous;
    return false;
  }
  placement(){
    const q=super.placement(),pairs=this.leads?.branchPairs();
    if(pairs)q.branch_pairs=pairs;
    return q;
  }
  leadHints(){
    const result={};
    for(let i=0;i<this.w.leadVariants.length;i++){
      const f=this.p.partFans[i],v=f.variants[this.w.leadVariants[i]];
      if(v)result[this.p.part[f.owner]]=v.index;
    }
    return result;
  }
  setLearned(rules){
    const p=this.p,seen=new Set();this.learned=[];this.rules=rules;
    for(const [name,...keys] of rules){
      const s=name[0]==='@'?p.wire.indexOf(name.slice(1),p.ids.length):p.ids.indexOf(name);
      if(s<0||!p.traps.meta[s])continue;
      const scope=p.traps.meta[s][5],rows=keys.map(k=>p.key.indexOf(k));
      if(!rows.every(k=>k>=0&&scope.includes(k)))continue;
      const key=s+':'+rows.toSorted((a,b)=>a-b).join(',');if(seen.has(key))continue;seen.add(key);
      this.learned.push([s,rows]);
    }
    this.learned.sort((a,b)=>a[0]-b[0]);
  }
  fillCharges(){
    super.fillCharges();
    if(this.strip&&this.w.removed===this.fuse){
      this.strip.charge(this.charge,this.root);
      for(let k=0;k<this.launchPressure.length;k++)if(this.root[k]>=0)this.charge[this.root[k]]+=this.launchPressure[k];
    }
    if(this.leads){
      const credit=this.leadCredit;
      for(let k=0;k<credit.length;k++)if(this.root[k]>=0)this.charge[this.root[k]]+=Math.min(3,.8*credit[k]);
    }
    if(!this.learnCount)return;
    const w=this.w,p=this.p;
    for(const [s,obs] of this.learned)if(!this.traps[s]&&w.cert.union(s,obs)){
      const id=this.root[w.ro[w.ns+s]];if(id>=0)this.charge[id]+=7;
      for(const b of obs){const other=this.root[w.ro[b]];if(other>=0&&other!==id)this.charge[other]+=4/obs.length;}
    }
  }
  unionCount(raw){
    if(raw>18||!this.learned.length)return 0;
    const c=this.w.cert;let n=0,last=-1;
    for(const [s,obs] of this.learned)if(s!==last&&!this.trialTraps[s]&&c.union(s,obs)){n++;last=s;}
    return n;
  }
  quant(m){return this.p.mount[m][2]==='board'?GRID:.25;}
  finePose(id){
    const {p,w,r}=this,k=4*id,m=w.pose[k],turn=w.pose[k+1];
    if(id===p.batteryActor||id===this.studPart||id===p.fan[0]||this.quant(m)!==.25)return false;
    const variant=id===this.boardPart?this.board:-1;
    const opt=this.options(id,variant).find(a=>a[0]===m&&a[1]===turn);
    if(!opt)return false;
    this.domain(id,opt);
    const bounds=this.local,axis=r.int(2),amount=(r.int(4)+1)*.25*(r.int(2)?1:-1);
    const u=w.pose[k+2]+(axis?0:amount),v=w.pose[k+3]+(axis?amount:0);
    if(u<bounds[0]||u>bounds[2]||v<bounds[1]||v>bounds[3]||!this.legal(m,u,v))return false;
    this.move(id,variant,m,turn,u,v);
    return true;
  }
  quickPose(id,j){
    const w=this.w,p=this.p,r=this.r,k=id*4,q=w.pose;
    if(id===p.batteryActor){const n=p.battery.length,a=r.int(n);if(a===w.bat)return false;w.setGroup('battery',a);return true;}
    if(id===this.studPart){
      const a=r.int(p.stud.length);if(a===w.stud)return false;const s=p.stud[a];
      if(s.slots.some(t=>w.slots[t]>=0))return false;w.stud=a;q.set(s.p.slice(1),s.p[0]*4);return true;
    }
    const fan=id===p.fan[0],z=this.local;
    if(fan){
      this.fanDomain();if(z[0]>z[2]||z[1]>z[3])return false;
      const d=LEN[r.int(5)]*r.uni(),u=cut(w.fan[0]+(r.uni()-.5)*2*d,z[0],z[2]),v=cut(w.fan[1]+(r.uni()-.5)*2*d,z[1],z[3]);
      this.move(id,-1,0,0,u,v);return true;
    }
    const variant=id===this.boardPart?(r.uni()<.14?r.int(this.boards.length):this.board):-1;
    const opts=this.options(id,variant);if(!opts.length)return false;
    let o=opts.find(a=>a[0]===q[k]&&a[1]===q[k+1]),jump=r.uni()<(.16+(this.stalls>64?.10:0));
    if(!o||jump&&r.uni()<.60)o=opts[r.int(opts.length)];
    const m=o[0],t=o[1];this.domain(id,o);if(z[0]>z[2]||z[1]>z[3])return false;
    const grid=this.quant(m),d=LEN[r.int(j<600?LEN.length:LEN.length-1)];
    const a=jump||m!==q[k]?z[0]+r.uni()*(z[2]-z[0]):q[k+2]+(r.uni()-.5)*2*d,
      b=jump||m!==q[k]?z[1]+r.uni()*(z[3]-z[1]):q[k+3]+(r.uni()-.5)*2*d;
    const u=cut(Math.round(a/grid)*grid,z[0],z[2]),v=cut(Math.round(b/grid)*grid,z[1],z[3]);
    if(!this.legal(m,u,v)||m===q[k]&&t===q[k+1]&&u===q[k+2]&&v===q[k+3]&&(id!==this.boardPart||variant===this.board))return false;
    this.move(id,variant,m,t,u,v);return true;
  }
  quickExit(id){
    const w=this.w,p=this.p,r=this.r;
    const l=this.portOrders[id];if(!l.length)return false;
    const j=l[r.int(l.length)],opts=p.options[j],s=r.int(opts.length),o=opts[s],prev=opts[w.assign[j]];
    if(s===w.assign[j]||p.node[j]!==null&&o[14]!==p.node[j]||w.stud>=0&&p.stud[w.stud].slots.includes(o[1]))return false;
    const a=w.slots[o[1]];
    if(a>=0&&a!==j){
      if(this.fixed[a]||p.node[a]!==null||p.landOwner[a]!==id)return false;
      const k=p.options[a].findIndex(v=>v[1]===prev[1]);
      if(k<0)return false;w.assign[a]=k;
    }
    w.assign[j]=s;return true;
  }
  stockHint(count){
    if(!this.softWires.length)return 0;
    const w=this.w,p=this.p;
    let cost=0;
    for(const wire of this.softWires){
      const a=2*wire,b=a+1;
      if(w.removed===this.fuse&&(p.landOwner[a]===this.fuse||p.landOwner[b]===this.fuse))continue;
      const i=3*a,j=3*b,x=w.tip[j]-w.tip[i],y=w.tip[j+1]-w.tip[i+1],z=w.tip[j+2]-w.tip[i+2],
        d=Math.hypot(x,y,z),stock=Math.min(p.options[a][w.assign[a]][15]??Infinity,p.options[b][w.assign[b]][15]??Infinity)-w.stock[a]-w.stock[b];
      const theta=(k,s)=>Math.acos(cut(s*(x*w.dir[k]+y*w.dir[k+1]+z*w.dir[k+2])/Math.max(d,EPS),-1,1)),
        angle=theta(i,1)+theta(j,-1),used=d+w.rel[a]+w.rel[b]+.50*w.cert.r[a]*angle;
      const wall=this.wallStock?.cost(wire,used,count);
      if(wall!==undefined){cost+=wall;continue;}
      if(used<=stock+EPS)continue;
      cost+=5+.025*(used-stock);
      if(count>18)continue;
      const row=this.spliceBay(w,i,x,y,z,p.landOwner[a],p.landOwner[b]);
      if(!row)cost+=2;
    }
    return cost;
  }
  spliceBay(w,i,x,y,z,ownerA,ownerB){
    const dx=Math.abs(x),dy=Math.abs(y),dz=Math.abs(z),axis=dx>=dy&&dx>=dz?0:dy>=dz?1:2;
    const a=axis===0?21:4,b=axis===1?21:4,c=axis===2?21:4;
    for(let n=1;n<=3;n++){
      const f=.20*n,s=w.tip[i]+x*f,t=w.tip[i+1]+y*f,u=w.tip[i+2]+z*f;
      let open=true;
      for(const row of this.stockObstacles){
        if(!w.active[row]||!w.allow[row]||w.ro[row]===ownerA||w.ro[row]===ownerB)continue;
        const k=3*row;if(w.gl[k]<s+a&&w.gh[k]>s-a&&w.gl[k+1]<t+b&&w.gh[k+1]>t-b&&w.gl[k+2]<u+c&&w.gh[k+2]>u-c){open=false;break;}
      }
      if(open)return true;
    }
    return false;
  }
  searchHint(count){
    const strip=this.strip&&this.w.removed===this.fuse?this.strip.cost():0;
    const shared=this.launchCrowding&&count<=12?this.launchCrowding.cost():0;
    return this.stockHint(count)+4*strip+3*shared;
  }
  consider(terms){
    if(!this.reselectFans(this.ref))return;
    this.delta(terms,false);const [raw,turn,score,wall,away]=this.local,k=this.bestKey;
    const fan=this.leadCosts(),old=this.pairCount+this.bat+this.factory+this.learnCount,next=this.unionCount(raw);
    const count=raw+next;
    let value=score+.35*(this.searchHint(raw)-this.stockBase)+4*(next-this.learnCount)+fan.penalty-this.leadPenalty;
    if(wall>this.hardMiss)value+=10000*(wall-this.hardMiss);
    else if(wall<this.hardMiss)value-=10*(this.hardMiss-wall);
    if(!old){if(count)return;value+=2*(turn-this.turnCount)+.12*(away-this.away);}
    else if(!count)value-=1000;
    if(value<k[0]-EPS||value<=k[0]+EPS&&count<k[1]){k[0]=value;k[1]=count;k[2]=turn;save(this,this.trial);}
  }
  quickStep(j){
    if(this.strip&&this.w.removed===this.fuse&&j%120===0)this.strip.select(this.r);
    this.stockBase=this.searchHint(this.pairCount+this.bat+this.factory);
    if(j%this.cadence===0){
      const ok=super.step(j);if(ok){this.learnCount=this.unionCount(this.pairCount);this.syncLead();}
      return ok;
    }
    if(j%37===0&&this.pairCount>0&&this.swapStep(j))return true;
    const w=this.w,r=this.r,id=this.choose(j),plan=this.plan[id],moved=id===this.studPart?this.studParts:plan.parts;
    save(this,this.ref);
    const old=this.pairCount+this.bat+this.factory+this.learnCount,oldWall=this.hardMiss;
    if(!((r.uni()<.12&&this.alternateFan(id))||(r.uni()<.23&&this.quickExit(id))||this.quickPose(id,j)))return false;
    w.makeSlots();w.update(moved);
    if(!this.reselectFans(this.ref)){
      this.basedOn(this.ref);w.update(moved);return false;
    }
    const n=id===this.studPart?this.studMove:plan.all;
    this.delta(n,false);const [raw,turn,score,wall,away]=this.local;
    const fan=this.leadCosts(),next=this.unionCount(raw),count=raw+next;
    let gain=score+.35*(this.searchHint(raw)-this.stockBase)+4*(next-this.learnCount)+fan.penalty-this.leadPenalty;
    if(wall>oldWall)gain+=10000*(wall-oldWall);
    else if(wall<oldWall)gain-=10*(oldWall-wall);
    if(!old){if(count)gain=Infinity;else gain+=3*(turn-this.turnCount)+.22*(away-this.away);}
    else if(!count)gain-=1000;
    const same=old===count&&Math.abs(gain)<=EPS;
    if(gain<-EPS||gain<=EPS&&count<old||same&&r.uni()<.045||old>0&&wall<=oldWall&&gain<=3&&r.uni()<.015){
      this.delta(n,true);this.learnCount=next;this.syncLead(fan);
      const rev=++w.revision;for(let i=0;i<moved.length;i++)if(moved[i])w.motionRev[i]=rev;
      return true;
    }
    this.basedOn(this.ref);w.makeSlots();w.update(moved);this.skip[id]=j+3;if(j%5===0)this.escape();
    return false;
  }
  swapStep(j){
    const w=this.w,p=this.p,r=this.r,A=this.choose(j);
    if(!this.plan[A]?.isPlate||A===this.studPart||A===p.fan[0])return false;
    const avail=this.actors[r.int(this.actorCount)],B=avail===A?this.actors[r.int(this.actorCount)]:avail;
    if(B===A||!this.plan[B]?.isPlate||B===this.studPart||B===p.fan[0])return false;
    const qa=4*A,qb=4*B,q=w.pose,variantA=A===this.boardPart?this.board:-1,variantB=B===this.boardPart?this.board:-1;
    const a=this.options(A,variantA).find(o=>o[0]===q[qa]&&o[1]===q[qa+1]),b=this.options(B,variantB).find(o=>o[0]===q[qb]&&o[1]===q[qb+1]);
    if(!a||!b||a[0]!==b[0])return false;
    save(this,this.ref);this.domain(A,a);const ua=cut(q[qb+2],this.local[0],this.local[2]),va=cut(q[qb+3],this.local[1],this.local[3]);
    this.domain(B,b);const ub=cut(q[qa+2],this.local[0],this.local[2]),vb=cut(q[qa+3],this.local[1],this.local[3]);
    if(!this.legal(a[0],ua,va)||!this.legal(b[0],ub,vb))return false;
    const key=Math.min(A,B)*w.n+Math.max(A,B);
    let plan=this.swapPlans.get(key);
    if(!plan){
      plan={parts:Uint8Array.from(this.plan[A].parts,(x,i)=>x|this.plan[B].parts[i]),terms:this.combineTerms(this.plan[A].all,this.plan[B].all)};
      if(this.swapPlans.size>=24)this.swapPlans.delete(this.swapPlans.keys().next().value);
      this.swapPlans.set(key,plan);
    }
    this.move(A,variantA,a[0],a[1],ua,va);this.move(B,variantB,b[0],b[1],ub,vb);w.update(plan.parts);
    if(!this.reselectFans(this.ref)){this.basedOn(this.ref);w.update(plan.parts);return false;}
    this.delta(plan.terms,false);const [raw,,score,wall]=this.local,next=this.unionCount(raw),fan=this.leadCosts();
    const gain=score+.35*(this.searchHint(raw)-this.stockBase)+4*(next-this.learnCount)+fan.penalty-this.leadPenalty;
    if(wall<=this.hardMiss&&gain<(this.pairCount>10&&r.uni()<.08?3:-EPS)){
      this.delta(plan.terms,true);this.learnCount=next;this.syncLead(fan);
      const revision=++w.revision;for(let i=0;i<plan.parts.length;i++)if(plan.parts[i])w.motionRev[i]=revision;
      return true;
    }
    this.basedOn(this.ref);w.update(plan.parts);return false;
  }
  fieldActor(){
    const w=this.w,r=this.r,p=this.p,q=this.field;
    if(r.uni()<.22)return this.actors[r.int(this.actorCount)];
    const a=this.charge;a.fill(0);
    for(let i=0;i<w.n;i++)if(this.root[i]>=0)a[this.root[i]]+=q.actorCredit[i]+this.congestionCredit[i];
    for(let j=0;j<q.results.length;j++)if(!q.results[j].found){
      const x=this.root[p.landOwner[2*j]],y=this.root[p.landOwner[2*j+1]];
      if(x>=0)a[x]+=2.2;if(y>=0&&y!==x)a[y]+=2.2;
    }
    let total=0;
    for(let j=0;j<this.actorCount;j++)total+=(a[this.actors[j]]+.2)**1.5;
    let at=r.uni()*total;
    for(let j=0;j<this.actorCount;j++){const id=this.actors[j];at-=(a[id]+.2)**1.5;if(at<=0)return id;}
    return this.actors[this.actorCount-1];
  }
  async improveRestored(seed,moves,gate){
    if(!Number.isInteger(moves)||moves<0)throw new RangeError('invalid improvement budget');
    this.r.seed(seed);this.skip.fill(0);this.launchPressure.fill(0);this.congestionCredit.fill(0);
    this.countSync(false);this.learnCount=this.unionCount(this.pairCount);this.syncLead();
    this.field.all();
    if(!moves){
      const initial=this.routeScore(this.congestion.run(this.field.results,{rounds:0,maxReroutes:0}));
      return {initial,current:initial,accepted:0,evaluated:0,proposals:0};
    }
    const group=this.congestion.run(this.field.results,{rounds:3,maxReroutes:18});
    const initial=this.routeScore(group);
    this.useNegotiation(group);
    const improved=await this.polishField(seed,0,moves,initial,gate,!!this.fuseCorridor.current());
    return {...improved,proposals:moves};
  }
  async polishField(seed,first,limit,initial,onZero,requireFuse=true){
    const w=this.w,r=this.r,base=this.best,pending=this.pending,f=this.field;
    const width=Math.max(38,Math.ceil((limit-first)/18));
    const strict=this.p.admissionV2?admissionState(this,5):null;
    let current=initial,gates=0,accepted=0,evaluated=0,rank=-Infinity,mask=null;
    save(this,base);
    for(let j=first+1;j<=limit;j++){
      const id=this.fieldActor(),plan=this.plan[id],moved=id===this.studPart?this.studParts:plan.parts;
      if(strict&&r.uni()<.62&&this.finePose(id)||(r.uni()<.35&&this.alternateFan(id))||
         (r.uni()<.45&&this.quickExit(id))||this.quickPose(id,j)){
        w.makeSlots();w.update(moved);
        if(!this.reselectFans(base)){this.basedOn(base);w.update(moved);continue;}
        this.delta(id===this.studPart?this.studMove:plan.all,false,false);
        if(this.local[0]<=this.pairCount+this.bat+this.factory&&!this.unionCount(this.local[0])){
          const q=4*id,dist=Math.hypot(w.pose[q+2]-base.pose[q+2],w.pose[q+3]-base.pose[q+3]);
          const credit=this.charge[id],quality=this.quality.cost().total,fan=this.leadCosts();
          const want=8*credit+Math.min(10,dist*.5)-.001*quality-2*this.launchCrowding.cost()+r.uni()*7+
            4*(fan.clear-current.clear_fans)+1.2*(fan.priority-current.priority_fans);
          if(want>rank){rank=want;mask=moved;save(this,pending);}
        }
        this.basedOn(base);w.makeSlots();w.update(moved);
      }
      if(!mask||((j-first)%width!==0&&j!==limit))continue;
      this.basedOn(pending);w.makeSlots();w.update();
      if(strict){
        if(strict.tries<strict.limit){
          const q=await qualifyCurrent(this,strict,seed,j,onZero,'field');
          if(q?.bank&&betterCold(q.bank.stats,this.strongAdmission.bank.stats)){
            this.strongAdmission=q;acceptAdmission(this,q);current=this.routeScore(q.bank);
            save(this,base);this.countSync(false);this.learnCount=this.unionCount(this.pairCount);accepted++;
          }
        }
        this.basedOn(base);w.makeSlots();w.update();f.clear.sync();rank=-Infinity;mask=null;
        continue;
      }
      const seat=this.fuseCorridor.current();
      if((seat||!requireFuse)&&this.requireClearWg()){
        const next=f.update(mask);evaluated+=next.evaluated;
        const negotiation=next.missing<=current.missing?this.congestion.run(next.results,{rounds:3,maxReroutes:18}):null;
        const score=negotiation?this.routeScore(negotiation):null;
        if(score&&betterRoute(score,current)){
          gates++;
          const verdict=await onZero(seed,j,this.placement(),score,'field');
          if(verdict.learn?.length)this.setLearned([...this.rules,...verdict.learn]);
          if(verdict.admitted){
            current=score;this.useNegotiation(negotiation);save(this,base);this.countSync(false);
            this.learnCount=this.unionCount(this.pairCount);requireFuse ||= !!seat;accepted++;
          }
        }
      }
      this.basedOn(base);w.makeSlots();w.update();f.score();rank=-Infinity;mask=null;
    }
    if(strict)return {current,initial,gates:strict.gates,accepted,evaluated:strict.tries};
    const final=this.congestion.run(f.results,{rounds:30,maxReroutes:160});
    const score=this.routeScore(final);
    if(betterRoute(score,current)){current=score;this.useNegotiation(final);}
    return {current,initial,gates,accepted,evaluated};
  }
  async polish(seed,first,limit,initial,onZero){
    const w=this.w,r=this.r,p=this.p,base=this.best,pending=this.pending;
    let current=initial,next=null,gates=0,accepted=0;
    const width=Math.max(45,Math.ceil((limit-first)/4));
    save(this,base);
    for(let j=first+1;j<=limit;j++){
      const id=this.actors[r.int(this.actorCount)],plan=this.plan[id],moved=id===this.studPart?this.studParts:plan.parts;
      if((r.uni()<.33&&this.quickExit(id))||this.quickPose(id,j)){
        w.makeSlots();w.update(moved);const terms=id===this.studPart?this.studMove:plan.all;
        this.delta(terms,false,false);
        if(this.local[0]===0&&!this.unionCount(0)){
          const cost=this.quality.cost();
          if(cost.total<(next??current).total-1){next=cost;save(this,pending);}
        }
        this.basedOn(base);w.makeSlots();w.update(moved);
      }
      if(!next||((j-first)%width!==0&&j!==limit))continue;
      this.basedOn(pending);w.makeSlots();w.update();gates++;
      const verdict=await onZero(seed,j,this.placement(),next,'improve');
      if(verdict.learn?.length)this.setLearned([...this.rules,...verdict.learn]);
      if(verdict.admitted){
        current=next;save(this,base);this.countSync(false);this.learnCount=this.unionCount(this.pairCount);accepted++;
      } else {this.basedOn(base);w.makeSlots();w.update();}
      next=null;
    }
    return {current,initial,gates,accepted};
  }
  routeScore(negotiation) {
    const {missing,pairs,overlap,length,total,rounds,reroutes}=negotiation.stats;
    const {clear:clear_fans,priority:priority_fans}=this.leadCosts();
    return {missing,pairs,overlap,length,total,rounds,reroutes,clear_fans,priority_fans};
  }
  useNegotiation(result) {
    const w=this.w,credit=this.congestionCredit;
    this.field.accept({results:result.rows});this.field.score();
    credit.set(result.actorCredit);
    for(const {at,weight} of result.weightedHotspot.slice(0,5)){
      for(let j=0;j<this.actorCount;j++){
        const id=this.actors[j],k=3*id;
        const d=Math.hypot(w.xyz[k]-at[0],w.xyz[k+1]-at[1],w.xyz[k+2]-at[2]);
        if(d<60)credit[id]+=.7*weight/(1+d/12);
      }
    }
  }
  rememberCorridorPressure(q) {
    if(!q)return;
    for(let i=0;i<q.length;i++)this.launchPressure[i]=Math.max(this.launchPressure[i]*.65,Math.min(6,q[i]));
  }
  async lateFuse(seed,proposal,onZero,counters){
    const w=this.w,id=this.fuse,plan=this.plan[id],base=this.lateBase;
    save(this,base);
    // Seating temporarily enables the fuse rows. Failed seat queries must not
    // erase the conflict pressure accumulated in the fuse-free layout.
    for(let k=0;k<w.wt.length;k++)this.suspendedWeights[k].set(w.wt[k]);
    this.configure(0,-1,false);
    if(this.p.admissionV2){
      const q=await searchAdmission(this,seed,proposal,onZero,counters);
      if(q.bank){
        this.strongAdmission=q;acceptAdmission(this,q);this.countSync(false);
        this.learnCount=this.unionCount(this.pairCount);
        return {seated:true,score:this.routeScore(q.bank),screened:q.stage.gates};
      }
      this.resumeFuseSearch(base,id);
      return {seated:false,screened:q.stage.gates};
    }
    const candidates=this.fuseCorridor.ranked(Infinity);
    counters.seats+=candidates.length;
    if(!candidates.length){
      counters.noSeat++;
      this.rememberCorridorPressure(this.fuseCorridor.credit);
    }
    let screened=0,best=null;
    const admittedSeats=[], tiers=[[],[],[]];
    for(const {pose} of candidates){
      this.move(id,-1,...pose);w.update(plan.parts);
      this.delta(plan.all,false,false);
      const fixed=this.local[0];
      if(fixed<=2&&!this.unionCount(fixed))tiers[fixed].push(pose);
    }
    // Do not spend the exact-screen quota on shorter wires at seats with
    // known physical hits while zero-conflict seats remain untested.
    seatLoop: for(const tier of tiers)for(const pose of tier){
      this.move(id,-1,...pose);w.update(plan.parts);
      if(!this.requireClearWg())continue;
      counters.fixedCompatible++;
      screened++;
      const verdict=await onZero(seed,proposal,this.placement(),null,'find');
      if(verdict.learn?.length)this.setLearned([...this.rules,...verdict.learn]);
      if(verdict.admitted)admittedSeats.push(pose);
      if(screened>=6||admittedSeats.length>=3)break seatLoop;
    }
    for(const pose of admittedSeats){
      this.move(id,-1,...pose);w.update(plan.parts);
      if(!this.requireClearWg())continue;
      let rows;
      if(!best){this.field.all();rows=this.field.results;}
      else rows=this.field.update(plan.parts).results;
      const ranked=this.congestion.run(rows,{rounds:3,maxReroutes:18});
      const score=this.routeScore(ranked);
      if(!best||betterRoute(score,best.score))best={pose,score,ranked};
    }
    if(best){
      this.move(id,-1,...best.pose);w.update(plan.parts);this.requireClearWg();this.countSync(false);
      this.learnCount=this.unionCount(this.pairCount);this.useNegotiation(best.ranked);
      return {seated:true,score:best.score,screened};
    }
    this.resumeFuseSearch(base,id);
    return {seated:false,screened};
  }
  resumeFuseSearch(base,id){
    const w=this.w;
    this.basedOn(base);this.configure(0,id,false);
    for(let k=0;k<w.wt.length;k++)w.wt[k].set(this.suspendedWeights[k]);
    this.learnCount=this.unionCount(this.pairCount);this.syncLead();
    this.strip.select(this.r,true);
  }
  async qualifyRestored(seed,wireMoves,onZero){
    this.strongAdmission=null;this.r.seed(seed);this.skip.fill(0);
    this.countSync(false);this.learnCount=this.unionCount(this.pairCount);this.syncLead();
    const corridors={noSeat:0,seats:0,fixedCompatible:0,batches:1};
    let q=await qualifyCurrent(this,admissionState(this,4),seed,0,onZero,'import');
    if(!q?.bank)q=await searchAdmission(this,seed,0,onZero,corridors,'import');
    if(!q?.bank)return {fixed:this.pairCount,admitted:null,corridors,proposals:0,changes:0,maps:0};
    this.strongAdmission=q;acceptAdmission(this,q);this.countSync(false);this.learnCount=this.unionCount(this.pairCount);
    const initial=this.routeScore(q.bank);
    const polish=wireMoves?await this.polishField(seed,0,wireMoves,initial,onZero):{current:initial,accepted:0};
    return {fixed:this.pairCount,admitted:{first:0,...polish},corridors,hvHint:this.strongAdmission.strong.fuse,
      proposals:wireMoves,changes:polish.accepted,maps:0};
  }
  async runCurrent(seed,cap,onZero,cadence=4,wireMoves){
    if(!Number.isInteger(cap)||cap<1||!Number.isInteger(cadence)||cadence<1||
       wireMoves!==undefined&&(!Number.isInteger(wireMoves)||wireMoves<0))throw new RangeError('invalid proposal budget');
    this.cadence=cadence;this.strongAdmission=null;
    const began=performance.now(),startMaps=this.map.maps,stage=Math.floor(cap*.22);
    const deferred=this.field?this.fuse:-1;
    this.initialise(seed,0,deferred,true);
    let best=Infinity,bestTurn=Infinity,at=0,last=0,changes=0,restarts=0,gates=0,batches=0,proposal=0,full=false,admitted=null,lastGate=-100;
    const corridors={noSeat:0,seats:0,fixedCompatible:0,batches:0};
    save(this,this.best);
    let bestStrip=this.strip?.index;
    for(;proposal<=cap;proposal++){
      if(proposal===stage){
        this.basedOn(this.best);if(this.strip)this.strip.index=bestStrip;
        this.configure(0,deferred,false);this.learnCount=this.unionCount(this.pairCount);this.syncLead();
        full=true;best=Infinity;last=proposal;
      }
      const fixed=this.pairCount+this.bat+this.factory+this.learnCount,t=this.turnCount;
      if(fixed<best||fixed===best&&t<bestTurn){
        best=fixed;bestTurn=t;at=last=proposal;save(this,this.best);bestStrip=this.strip?.index;
      }
      if(full&&fixed<=2&&!this.learnCount&&proposal-lastGate>=140&&changes&&onZero&&batches<10){
        lastGate=proposal;batches++;corridors.batches=batches;
        const checked=this.fuseCorridor?await this.lateFuse(seed,proposal,onZero,corridors):null;
        const verdict=checked?null:await onZero(seed,proposal,this.placement(),null,'find');
        gates+=checked?.screened??1;
        if(verdict?.learn?.length)this.setLearned([...this.rules,...verdict.learn]);
        if(checked?.seated||verdict?.admitted){
          const last=wireMoves===undefined?cap:proposal+wireMoves;
          if(last===proposal){
            const final=this.strongAdmission?.bank??(this.congestion?this.congestion.run(this.field.results,{rounds:30,maxReroutes:160}):null);
            save(this,this.best);admitted={first:proposal,current:final?this.routeScore(final):null};break;
          }
          const cost=checked?.score??this.quality.cost();
          const result=this.field?await this.polishField(seed,proposal,last,cost,onZero):await this.polish(seed,proposal,last,cost,onZero);
          admitted={first:proposal,...result};proposal=last;break;
        }
      }
      if(proposal===cap)break;
      if(full&&proposal-last>=750&&best>8&&cap-proposal>850){
        restarts++;last=proposal;this.initialise((seed+restarts*0x91e10da5)>>>0,0,deferred,false);
      }
      if(this.quickStep(proposal+1))changes++;
      if(full&&proposal-last>210&&proposal%160===0&&fixed>best+1){
        this.basedOn(this.best);if(this.strip)this.strip.index=bestStrip;
        this.w.update();this.w.mapGeneration++;this.countSync(false);this.learnCount=this.unionCount(this.pairCount);this.syncLead();
      }
    }
    this.basedOn(this.best);this.configure(0,-1,false);
    const check=this.pairCount+this.bat+this.factory+this.unionCount(this.pairCount)+Number(!!this.fuseCorridor&&!admitted);
    const hvHint=admitted&&this.fuseCorridor?(this.strongAdmission?.strong.fuse??this.fuseCorridor.current()?.witness):null;
    return {seed,up:this.p.up,fixed:check,turns:check?null:this.turnCount,at,changes,restarts,gates,proposals:proposal,
      ms:performance.now()-began,maps:this.map.maps-startMaps,top:this.topConflicts(),softStock:this.stockHint(check),admitted,corridors,hvHint};
  }
}

