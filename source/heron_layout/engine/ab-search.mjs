import {Solver} from './solver.mjs';
import {EPS,GRID} from './world.mjs';
import {LaunchLibrary} from './launch-library.mjs';
import {WireQuality} from './quality20.mjs';
import {WireField} from './wirefield20.mjs';
import {WallStock} from './wall-stock.mjs';

const save=(s,d)=>{const w=s.w;d.pose.set(w.pose);d.assign.set(w.assign);d.fan.set(w.fan);d.bat=w.bat;d.five=w.five;d.stud=w.stud;d.board=s.board;};
const cut=(x,a,b)=>Math.max(a,Math.min(b,x));
const LEN=[.25,1,2,4,8,16,32];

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
    this.pending={pose:w.pose.slice(),assign:w.assign.slice(),fan:w.fan.slice()};
    this.wallStock=this.field?new WallStock(this.field,this.softWires):null;
    this.studMove=this.studPart<0?null:this.studIndices??this.plan[this.studPart].all;
    this.portOrders=this.w.partsAt.map(m=>Int16Array.from(m.filter(j=>!this.fixed[j]&&p.options[j].length>1)));
  }
  initialise(seed,flag,removed,layer){
    super.initialise(seed,flag,removed,layer);
    this.learnCount=this.unionCount(this.pairCount);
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
    super.fillCharges();if(!this.learnCount)return;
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
      const a=2*wire,b=a+1,i=3*a,j=3*b,x=w.tip[j]-w.tip[i],y=w.tip[j+1]-w.tip[i+1],z=w.tip[j+2]-w.tip[i+2],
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
  consider(terms){
    this.delta(terms,false);const [raw,turn,score,wall,away]=this.local,k=this.bestKey;
    const old=this.pairCount+this.bat+this.factory+this.learnCount,next=this.unionCount(raw),count=raw+next;
    let value=score+.35*(this.stockHint(raw)-this.stockBase)+4*(next-this.learnCount);
    if(wall>this.hardMiss)value+=10000*(wall-this.hardMiss);
    else if(wall<this.hardMiss)value-=10*(this.hardMiss-wall);
    if(!old){if(count)return;value+=2*(turn-this.turnCount)+.12*(away-this.away);}
    else if(!count)value-=1000;
    if(value<k[0]-EPS||value<=k[0]+EPS&&count<k[1]){k[0]=value;k[1]=count;k[2]=turn;save(this,this.trial);}
  }
  quickStep(j){
    this.stockBase=this.stockHint(this.pairCount+this.bat+this.factory);
    if(j%this.cadence===0){const ok=super.step(j);if(ok)this.learnCount=this.unionCount(this.pairCount);return ok;}
    if(j%37===0&&this.pairCount>0&&this.swapStep(j))return true;
    const w=this.w,r=this.r,id=this.choose(j),plan=this.plan[id],moved=id===this.studPart?this.studParts:plan.parts;
    save(this,this.ref);
    const old=this.pairCount+this.bat+this.factory+this.learnCount,oldWall=this.hardMiss;
    if(!((r.uni()<.23&&this.quickExit(id))||this.quickPose(id,j)))return false;
    w.makeSlots();w.update(moved);
    const n=id===this.studPart?this.studMove:plan.all;
    this.delta(n,false);const [raw,turn,score,wall,away]=this.local;
    const next=this.unionCount(raw),count=raw+next;
    let gain=score+.35*(this.stockHint(raw)-this.stockBase)+4*(next-this.learnCount);
    if(wall>oldWall)gain+=10000*(wall-oldWall);
    else if(wall<oldWall)gain-=10*(oldWall-wall);
    if(!old){if(count)gain=Infinity;else gain+=3*(turn-this.turnCount)+.22*(away-this.away);}
    else if(!count)gain-=1000;
    const same=old===count&&Math.abs(gain)<=EPS;
    if(gain<-EPS||gain<=EPS&&count<old||same&&r.uni()<.045||old>0&&wall<=oldWall&&gain<=3&&r.uni()<.015){
      this.delta(n,true);this.learnCount=next;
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
    this.delta(plan.terms,false);const [raw,,score,wall]=this.local,next=this.unionCount(raw),gain=score+.35*(this.stockHint(raw)-this.stockBase)+4*(next-this.learnCount);
    if(wall<=this.hardMiss&&gain<(this.pairCount>10&&r.uni()<.08?3:-EPS)){
      this.delta(plan.terms,true);this.learnCount=next;
      const revision=++w.revision;for(let i=0;i<plan.parts.length;i++)if(plan.parts[i])w.motionRev[i]=revision;
      return true;
    }
    this.basedOn(this.ref);w.update(plan.parts);return false;
  }
  fieldActor(){
    const w=this.w,r=this.r,p=this.p,q=this.field;
    if(r.uni()<.22)return this.actors[r.int(this.actorCount)];
    const a=this.charge;a.fill(0);
    for(let i=0;i<w.n;i++)if(this.root[i]>=0)a[this.root[i]]+=q.actorCredit[i];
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
  async polishField(seed,first,limit,initial,onZero){
    const w=this.w,r=this.r,base=this.best,pending=this.pending,f=this.field;
    const width=Math.max(38,Math.ceil((limit-first)/18));
    let current=initial,gates=0,accepted=0,evaluated=0,rank=-Infinity,mask=null;
    save(this,base);
    for(let j=first+1;j<=limit;j++){
      const id=this.fieldActor(),plan=this.plan[id],moved=id===this.studPart?this.studParts:plan.parts;
      if((r.uni()<.45&&this.quickExit(id))||this.quickPose(id,j)){
        w.makeSlots();w.update(moved);
        this.delta(id===this.studPart?this.studMove:plan.all,false,false);
        if(this.local[0]===0&&!this.unionCount(0)){
          const q=4*id,dist=Math.hypot(w.pose[q+2]-base.pose[q+2],w.pose[q+3]-base.pose[q+3]);
          const credit=this.charge[id],quality=this.quality.cost().total;
          const want=8*credit+Math.min(10,dist*.5)-.001*quality+r.uni()*7;
          if(want>rank){rank=want;mask=moved;save(this,pending);}
        }
        this.basedOn(base);w.makeSlots();w.update(moved);
      }
      if(!mask||((j-first)%width!==0&&j!==limit))continue;
      this.basedOn(pending);w.makeSlots();w.update();
      const next=f.update(mask);evaluated+=next.evaluated;
      if(next.missing<current.missing||next.missing===current.missing&&next.total<current.total-1e-8){
        gates++;
        const score={missing:next.missing,length:next.length,splices:next.splices,total:next.total};
        const verdict=await onZero(seed,j,this.placement(),score,'field');
        if(verdict.learn?.length)this.setLearned([...this.rules,...verdict.learn]);
        if(verdict.admitted){
          current=score;f.accept(next);save(this,base);this.countSync(false);this.learnCount=this.unionCount(this.pairCount);accepted++;
        }
      }
      this.basedOn(base);w.makeSlots();w.update();f.score();rank=-Infinity;mask=null;
    }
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
  async runCurrent(seed,cap,onZero,cadence=4,wireMoves){
    if(!Number.isInteger(cap)||cap<1||!Number.isInteger(cadence)||cadence<1||
       wireMoves!==undefined&&(!Number.isInteger(wireMoves)||wireMoves<0))throw new RangeError('invalid proposal budget');
    this.cadence=cadence;
    const began=performance.now(),startMaps=this.map.maps,stage=Math.floor(cap*.22);
    this.initialise(seed,0,-1,true);
    let best=Infinity,bestTurn=Infinity,at=0,last=0,changes=0,restarts=0,zeros=0,proposal=0,full=false,admitted=null,lastGate=-100;
    save(this,this.best);
    for(;proposal<=cap;proposal++){
      if(proposal===stage){this.basedOn(this.best);this.configure(0,-1,false);this.learnCount=this.unionCount(this.pairCount);full=true;best=Infinity;last=proposal;}
      const fixed=this.pairCount+this.bat+this.factory+this.learnCount,t=this.turnCount;
      if(fixed<best||fixed===best&&t<bestTurn){best=fixed;bestTurn=t;at=last=proposal;save(this,this.best);}
      if(full&&fixed===0&&proposal-lastGate>=35&&changes&&onZero){
        lastGate=proposal;zeros++;
        const cost=this.field?this.field.all():this.quality.cost(),verdict=await onZero(seed,proposal,this.placement(),cost,'find');
        if(verdict.learn?.length){this.setLearned([...this.rules,...verdict.learn]);this.learnCount=this.unionCount(this.pairCount);}
        if(verdict.admitted){
          const last=wireMoves===undefined?cap:proposal+wireMoves;
          const result=this.field?await this.polishField(seed,proposal,last,cost,onZero):await this.polish(seed,proposal,last,cost,onZero);
          admitted={first:proposal,...result};proposal=last;break;
        }
      }
      if(proposal===cap)break;
      if(full&&proposal-last>=750&&best>8&&cap-proposal>850){
        restarts++;last=proposal;this.initialise((seed+restarts*0x91e10da5)>>>0,0,-1,false);
      }
      if(this.quickStep(proposal+1))changes++;
      if(full&&proposal-last>210&&proposal%160===0&&fixed>best+1){
        this.basedOn(this.best);this.w.update();this.w.mapGeneration++;this.countSync(false);this.learnCount=this.unionCount(this.pairCount);
      }
    }
    this.basedOn(this.best);this.w.update();this.countSync(false);
    const check=this.pairCount+this.bat+this.factory+this.unionCount(this.pairCount);
    return {seed,up:this.p.up,fixed:check,turns:check?null:this.turnCount,at,changes,restarts,zeros,proposals:proposal,
      ms:performance.now()-began,maps:this.map.maps-startMaps,top:this.topConflicts(),softStock:this.stockHint(check),admitted};
  }
}

