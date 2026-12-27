import {World,EPS,GRID,FLAGS} from './world.mjs';
import {Raster,Plan,KINDS,possibleInZ} from './maps.mjs';
export class Random {
  constructor(seed){this.seed(seed)}
  seed(seed){this.s=(seed^0x3dcacd2d)>>>0;if(!this.s)this.s=0x9e3779b9}
  next(){let a=this.s;a^=a<<13;a^=a>>>17;a^=a<<5;return this.s=a>>>0}
  uni(){return this.next()/4294967296}
  int(n){return Math.floor(this.uni()*n)}
}
const clip=(x,a,b)=>Math.min(b,Math.max(a,x));
const count=(xs)=>xs.reduce((n,x)=>n+x,0);
function snapshot(w){return {pose:w.pose.slice(),assign:w.assign.slice(),fan:w.fan.slice(),leadVariants:w.leadVariants.slice(),bat:w.bat,five:w.five,stud:w.stud,board:-1}}
function save(w,to,board){to.pose.set(w.pose);to.assign.set(w.assign);to.fan.set(w.fan);to.leadVariants.set(w.leadVariants);to.bat=w.bat;to.five=w.five;to.stud=w.stud;to.board=board;}
function restore(w,from){w.pose.set(from.pose);w.assign.set(from.assign);w.fan.set(from.fan);w.leadVariants.set(from.leadVariants);w.bat=from.bat;w.five=from.five;w.stud=from.stud;w.board=from.board;}
const equalSel=(a,b)=>a[0]===b[0]&&a[1]===b[1]&&a[2]===b[2];

export class Solver {
  constructor(p,rawBoard){
    this.w=new World(p);this.p=p;this.r=new Random(0);this.map=new Raster(this.w);
    this.w.staticZ=possibleInZ(this.w);
    this.idx={};for(let j=0;j<p.part.length;j++)this.idx[p.part[j]]=j;
    const mountIndex=new Map(p.mount.map((v,n)=>[v[0],n])),landIndex=new Map(p.ids.map((v,n)=>[v,n]));
    this.boardPart=this.idx.pcb??-1;this.nativeBoard=!!p.board?.length;this.boards=this.nativeBoard?p.board:[];this.unlockedSeeds=[];
    for(const raw of this.nativeBoard?[]:rawBoard??[]){
      const q={p:[],s:[]};for(const [id,v] of Object.entries(raw.p)){if(id!=='pcb')q.p.push([this.idx[id],mountIndex.get(v[0]),v[1],v[2],v[3]]);}
      let legal=true;
      for(const [id,s] of Object.entries(raw.s)){const row=landIndex.get(id);if(row===undefined)continue;
        const j=p.options[row].findIndex(a=>equalSel(a[0],s));if(j<0){legal=false;break}q.s.push([row,j]);}
      if(legal)(p.board===undefined?this.boards:this.unlockedSeeds).push(q);
    }
    const n=this.w.n;
    this.boardRetained=new Uint8Array(n);if(this.boards.length)for(const j of p.depend[this.boardPart])if(j!==this.boardPart)this.boardRetained[j]=1;
    this.baseActors=Int16Array.from(p.actor.filter(j=>!this.boardRetained[j]));this.plan=[];
    for(const actor of this.baseActors)this.plan[actor]=new Plan(this.w,actor);
    this.actors=new Int16Array(n);this.actorCount=0;
    this.root=new Int16Array(n);this.root.fill(-1);
    for(const id of this.baseActors)for(const own of p.depend[id])this.root[own]=id;
    for(const id of this.baseActors)this.root[id]=id;
    if(p.stud.length){this.studPart=p.stud[0].p[0];this.hvPart=this.idx.hv;}
    else{this.studPart=-1;this.hvPart=-1;}
    this.charge=new Float64Array(n);this.skip=new Int32Array(n);
    this.bad=p.pairCount.map(x=>new Uint32Array(x));
    if(this.w.liftModel)this.allTerms=p.pairCount.map(n=>Uint32Array.from({length:n},(_,i)=>i));
    this.badIndex=p.pairCount.map(x=>new Int32Array(x));this.numBad=new Int32Array(KINDS);
    this.fixed=new Uint8Array(this.w.nl);for(const j of p.fixed)this.fixed[j]=1;
    if(this.boards.length)for(const b of this.boards)for(const [j] of b.s)this.fixed[j]=1;
    this.optPerm=new Int16Array(128);
    this.ref=snapshot(this.w);this.trial=snapshot(this.w);this.best=snapshot(this.w);this.origin=snapshot(this.w);
    this.bestKey=new Float64Array(3);this.local=new Float64Array(5);this.mapArgs=new Float64Array(5);
    this.batteryWeight=12.;this.factoryWeight=6.;this.stalls=0;this.board=-1;this.layer=true;
    this.studIndices=p.stud.length?this.combineTerms(this.plan[this.studPart]?.all,this.plan[this.hvPart]?.all):null;
    this.studParts=p.stud.length?Uint8Array.from(this.plan[this.studPart].parts,(a,i)=>a|this.plan[this.hvPart].parts[i]):null;
    this.pairRoot=this.w.pairActor.map(a=>Int16Array.from(a,j=>j<0?-1:this.root[p.actor[j]]));
    this.turnCount=0;this.away=0;this.hardMiss=0;
    this.traps=new Int16Array(this.w.p.nstub);this.trialTraps=this.traps.slice();this.trapWall=this.traps.slice();this.trialTrapWall=this.traps.slice();
  }
  combineTerms(a,b){if(!a)return b;if(!b)return a;return a.map((t,k)=>Uint32Array.from([...new Set([...t,...b[k]])].sort((a,b)=>a-b)));}
  setBoard(which){
    const w=this.w,q=this.boards[which];this.board=which;
    if(this.nativeBoard){const i=this.boardPart*4,p=w.pose;w.setPlate('board',which,p[i],p[i+1],p[i+2],p[i+3]);return;}
    for(const r of q.p){const t=4*r[0];w.pose[t]=r[1];w.pose[t+1]=r[2];w.pose[t+2]=r[3];w.pose[t+3]=r[4];}
    for(const r of q.s)w.assign[r[0]]=r[1];
  }
  basedOn(s){restore(this.w,s);this.board=s.board;if(this.w.leadVariants.length)this.w.makeSlots();}
  countSync(refresh){
    const w=this.w;w.full(refresh);this.numBad.fill(0);this.pairCount=0;this.hardMiss=0;
    this.traps.fill(0);this.trapWall.fill(0);
    for(let k=0;k<KINDS;k++){
      const hit=w.gf[k],idx=this.badIndex[k],bad=this.bad[k],advice=w.advisory[k];idx.fill(-1);
      for(let i=0;i<hit.length;i++)if(hit[i]){
        idx[i]=this.numBad[k];bad[this.numBad[k]++]=i;
        if(advice?.[i])continue;
        if(k===3){const s=w.pair[k][2*i]-w.ns;if(!this.traps[s]++)this.pairCount++;
          if(w.case[k][i]&&!this.trapWall[s]++)this.hardMiss++;}
        else{this.pairCount++;if(w.case[k][i])this.hardMiss++;}
      }
    }
    this.trialTraps.set(this.traps);this.trialTrapWall.set(this.trapWall);
    this.bat=w.counts[6];this.factory=w.counts[7];this.turnCount=w.counts[8];this.away=w.counts[9];
  }
  initialise(seed,flag,removed,layer){
    const w=this.w,p=this.p,r=this.r;r.seed(seed);this.skip.fill(0);this.stalls=0;this.batteryWeight=12;this.factoryWeight=6;this.flag=flag;
    this.layer=layer;w.load(p.positions,p.exits,p.fan[3],p.batteryInit,p.fiveInit);w.stud=p.studInit;this.board=-1;
    if(p.battery.length)w.setGroup('battery',r.int(p.battery.length));
    if(this.boards.length)this.setBoard(r.int(this.boards.length));
    const boardSeed=this.unlockedSeeds.length?this.unlockedSeeds[r.int(this.unlockedSeeds.length)]:null;
    if(boardSeed){
      for(const v of boardSeed.p){const j=4*v[0];w.pose[j]=v[1];w.pose[j+1]=v[2];w.pose[j+2]=v[3];w.pose[j+3]=v[4];}
      for(const [j,s] of boardSeed.s)w.assign[j]=s;
    }
    for(const id of this.baseActors){
      if(id===p.batteryActor||id===this.studPart||id===p.fan[0]||boardSeed&&id!==this.boardPart&&this.plan[this.boardPart].parts[id])continue;
      const variant=id===p.fiveActor?r.int(p.five.length):id===this.boardPart?this.board:-1;
      const opts=this.options(id,variant);const option=opts[r.int(opts.length)];
      this.domain(id,option);const [loU,loV,hiU,hiV]=this.local;
      const grid=p.mount[option[0]][2]==='board'?GRID:1;
      const u=clip(Math.round((loU+r.uni()*(hiU-loU))/grid)*grid,loU,hiU);
      const v=clip(Math.round((loV+r.uni()*(hiV-loV))/grid)*grid,loV,hiV);
      this.move(id,variant,option[0],option[1],u,v);
    }
    w.makeSlots();w.update();this.configure(flag,removed,layer);
  }
  configure(flag,removed,layer){this.w.config(flag,removed,layer);const w=this.w;
    for(let k=0;k<KINDS;k++){const wt=this.w.wt[k];if(k===0){for(let i=0;i<wt.length;i++)wt[i]=this.w.args[k][3*i+2]}else wt.fill(1);}
    this.actorCount=0;
    for(const actor of this.baseActors)if(w.onPart[actor])this.actors[this.actorCount++]=actor;
    w.update();this.countSync(false);
  }
  options(id,variant){
    const p=this.p;
    if(id===p.fiveActor)return p.five[variant].opts;
    if(id===this.boardPart&&this.nativeBoard)return p.board[variant].opts;
    if(id===p.fan[1]&&p.spreaderOpts){
      if(this.flag&FLAGS.halfSpreader)return p.spreaderOpts[0];
      if(this.flag&(FLAGS.spreader|FLAGS.wg))return p.spreaderOpts[1];
    }
    return p.opts[id];
  }
  domain(id,opt){
    const w=this.w,p=this.p,out=this.local,m=opt[0],turn=opt[1],k=9*turn;
    let l=opt[2],b=opt[3],h=opt[4],t=opt[5];
    if(id===p.fan[1]){
      const choices=p.opts[p.fan[0]];let fan;
      for(let i=0;i<choices.length;i++)if(choices[i][0]===m&&choices[i][1]===turn){fan=choices[i];break;}
      if(fan){const x=w.tm[k]*w.fan[0]+w.tm[k+1]*w.fan[1],y=w.tm[k+3]*w.fan[0]+w.tm[k+4]*w.fan[1];
        l=Math.max(l,fan[2]-x);b=Math.max(b,fan[3]-y);h=Math.min(h,fan[4]-x);t=Math.min(t,fan[5]-y);}
    }
    out[0]=l;out[1]=b;out[2]=h;out[3]=t;
  }
  fanDomain(){
    const p=this.p,w=this.w,a=p.fan[1]*4,out=this.local,T=w.tm,turn=w.pose[a+1]*9,u=w.pose[a+2],v=w.pose[a+3];
    const m=w.pose[a],t=w.pose[a+1];let f;for(const g of p.opts[p.fan[0]])if(g[0]===m&&g[1]===t){f=g;break;}
    const c=f[2]-u,d=f[3]-v,e=f[4]-u,g=f[5]-v;
    const xx=T[turn]*c+T[turn+3]*d,yy=T[turn+1]*c+T[turn+4]*d;
    const zz=T[turn]*e+T[turn+3]*g,tt=T[turn+1]*e+T[turn+4]*g;
    out[0]=Math.max(p.fan[2][0],Math.min(xx,zz));out[1]=Math.max(p.fan[2][1],Math.min(yy,tt));
    out[2]=Math.min(p.fan[2][2],Math.max(xx,zz));out[3]=Math.min(p.fan[2][3],Math.max(yy,tt));
  }
  move(id,variant,m,t,u,v){const w=this.w,p=this.p,k=4*id;
    if(id===p.fan[0]){w.fan[0]=u;w.fan[1]=v;w.followFan();return}
    if(id===p.fiveActor){w.setPlate('five',variant,m,t,u,v);return;}
    if(id===this.boardPart&&this.nativeBoard){this.board=variant;w.setPlate('board',variant,m,t,u,v);return;}
    if(id===this.boardPart&&this.boards.length&&variant!==this.board)this.setBoard(variant);
    w.pose[k]=m;w.pose[k+1]=t;w.pose[k+2]=u;w.pose[k+3]=v;
    if(id===p.fan[1])w.followFan();
  }
  legal(m,u,v){const path=this.p.mount[m][5];if(!path||path.length<3)return true;let positive=false,negative=false;
    for(let k=0;k<path.length;k++){
      const a=path[k],b=path[(k+1)%path.length];const q=(b[0]-a[0])*(v-a[1])-(b[1]-a[1])*(u-a[0]);
      if(q>EPS)positive=true;else if(q<-EPS)negative=true;if(positive&&negative)return false;
    }return true;}
  axes(m,fan){
    const w=this.w,p=this.p,q=this.mapArgs,owner=w.parent[m];let start=9*m;const bm=w.mountBasis;
    let ax=-1,ay=-1,sx=0,sy=0;
    if(fan){const id=p.fan[1];for(let i=0;i<3;i++){
      const a=w.fm[9*id+3*i],b=w.fm[9*id+3*i+1];if(Math.abs(a)>.999999){ax=i;sx=Math.sign(a)}if(Math.abs(b)>.999999){ay=i;sy=Math.sign(b)}}}
    else for(let i=0;i<3;i++){
      let a=bm[start+3*i],b=bm[start+3*i+1];
      if(owner>=0){const k=9*owner+3*i,F=w.fm[k],G=w.fm[k+1],H=w.fm[k+2];
        a=F*bm[start]+G*bm[start+3]+H*bm[start+6]; b=F*bm[start+1]+G*bm[start+4]+H*bm[start+7];}
      if(Math.abs(a)>.999999){ax=i;sx=Math.sign(a)}if(Math.abs(b)>.999999){ay=i;sy=Math.sign(b)}
    }
    q[0]=ax;q[1]=ay;q[2]=sx;q[3]=sy;
  }
  updateBad(kind,j,newHit){
    const w=this.w,index=this.badIndex[kind],bad=this.bad[kind];
    if(newHit){const n=this.numBad[kind]++;index[j]=n;bad[n]=j;}
    else{const n=--this.numBad[kind],i=index[j],last=bad[n];bad[i]=last;index[last]=i;index[j]=-1;}
    w.gf[kind][j]=newHit;
  }
  delta(terms,track,launch=true){
    const w=this.w,out=this.local;let count=this.pairCount,score=0,wall=this.hardMiss;
    const traps=this.trialTraps,walls=this.trialTrapWall;traps.set(this.traps);walls.set(this.trapWall);
    if(w.liftModel&&terms===this.plan[this.p.fan[1]].all)terms=this.allTerms;
    for(let k=0;k<KINDS;k++){
      const idx=terms[k],was=w.gf[k],en=w.enabled[k],wt=w.wt[k],hard=w.case[k],advice=w.advisory[k];
      for(let j=0;j<idx.length;j++){
        const i=idx[j];if(!en[i])continue;const now=w.hit(k,i)?1:0;
        const c=now-was[i];if(!c)continue;
        if(k===3){const s=w.pair[k][2*i]-w.ns;traps[s]+=c;walls[s]+=c*hard[i];}
        else{score+=c*wt[i];if(!advice?.[i]){count+=c;wall+=c*hard[i];}}
        if(track)this.updateBad(k,i,now);
      }
    }
    for(let s=0;s<traps.length;s++){
      const c=Number(traps[s]>0)-Number(this.traps[s]>0);
      count+=c;score+=4*c+.18*(traps[s]-this.traps[s]);wall+=Number(walls[s]>0)-Number(this.trapWall[s]>0);
    }
    if(track){this.traps.set(traps);this.trapWall.set(walls);this.pairCount=count;this.hardMiss=wall;}
    const bat=w.batteryBad();let factory=0;
    for(const j of w.p.factory)if(w.factoryBad(j))factory++;
    count+=bat+factory;score+=(bat-this.bat)*this.batteryWeight+(factory-this.factory)*this.factoryWeight;
    let turn=0;
    if(count===0&&launch){turn=w.turns(true);}
    if(track){this.bat=bat;this.factory=factory;this.turnCount=turn;this.away=count===0?w.tmpCount[9]:0;}
    out[0]=count;out[1]=turn;out[2]=score;out[3]=wall;out[4]=count===0?w.tmpCount[9]:0;
  }
  consider(terms){
    const w=this.w;this.delta(terms,false);
    const out=this.local,k=this.bestKey;
    const wall=out[3],count=out[0],score=out[2];
    let value=score;
    if(wall>this.hardMiss)value+=10000*(wall-this.hardMiss);
    else if(wall<this.hardMiss)value-=10*(this.hardMiss-wall);
    if(this.pairCount+this.bat+this.factory===0){
      if(count)return;
      value+=2*(out[1]-this.turnCount)+.12*(out[4]-this.away);
    }else if(count===0)value-=1000;
    if(value<k[0]-EPS||value<=k[0]+EPS&&count<k[1]){k[0]=value;k[1]=count;k[2]=out[1];save(w,this.trial,this.board);}
  }
  fillCharges(){
    const w=this.w,p=this.p,load=this.charge;load.fill(0);
    for(let k=0;k<KINDS;k++){
      const ends=this.pairRoot[k],f=this.bad[k],wt=w.wt[k];
      for(let j=0;j<this.numBad[k];j++){
        const n=f[j],a=ends[2*n],b=ends[2*n+1],value=wt[n]+(w.case[k][n]?2:0);
        if(a>=0)load[a]+=value;if(b>=0&&b!==a)load[b]+=value;
      }
    }
    if(this.bat){const t=p.batteryParams[2],a=this.idx['main-rail'];load[t]+=this.batteryWeight;if(a!==undefined)load[a]+=this.batteryWeight;}
    for(const j of p.factory)if(w.factoryBad(j)){
      const a=this.root[p.landOwner[2*j]],b=this.root[p.landOwner[2*j+1]];
      if(a>=0)load[a]+=this.factoryWeight;if(b>=0&&b!==a)load[b]+=this.factoryWeight;
    }
    if(this.turnCount){w.turns(false);for(let j=0;j<w.n;j++){const a=this.root[j];if(a>=0)load[a]+=w.partsTurn[j];}}
  }
  choose(step){const r=this.r;if(r.uni()<.1)return this.actors[r.int(this.actorCount)];
    this.fillCharges();let id=-1,cost=-1,ties=0;const w=this.w;
    for(let i=0;i<this.actorCount;i++){
      const j=this.actors[i],v=this.charge[j]*(this.skip[j]>step?.20:1);
      if(v>cost+EPS){cost=v;id=j;ties=1;}else if(v>=cost-EPS&&r.int(++ties)===0)id=j;
    }
    return id;
  }
  tryOption(plan,id,variant,o,micro){
    const w=this.w,p=this.p,key=id*4,ref=this.ref.pose;
    this.basedOn(this.ref);
    let mount=o[0],turn=o[1],u,v,fan=id===p.fan[0],g=5;
    if(fan){this.fanDomain();u=this.ref.fan[0];v=this.ref.fan[1];}
    else {this.domain(id,o);u=clip(ref[key+2],this.local[0],this.local[2]);v=clip(ref[key+3],this.local[1],this.local[3]);}
    let loU=this.local[0],loV=this.local[1],hiU=this.local[2],hiV=this.local[3];
    if(loU>hiU+EPS||loV>hiV+EPS)return;
    if(!fan&&p.mount[mount][2]==='board')g=GRID;
    else if(micro){if(!fan&&(ref[key]!==mount||ref[key+1]!==turn))return;g=.1;
      loU=Math.max(loU,u-2);loV=Math.max(loV,v-2);hiU=Math.min(hiU,u+2);hiV=Math.min(hiV,v+2);}
    this.move(id,variant,mount,turn,u,v);w.update(plan.parts);this.axes(mount,fan);const q=this.mapArgs;
    if(q[0]<0||q[1]<0)return;
    const oldVariant=id===p.fiveActor?this.ref.five:id===this.boardPart?this.ref.board:-1;
    const cached=!micro&&!fan&&mount===ref[key]&&turn===ref[key+1]&&variant===oldVariant;
    const token=cached?(mount*4+turn)*1024+variant+1:-1;
    const best=this.map.measure(plan,mount,q[0],q[1],q[2],q[3],u,v,loU,loV,hiU,hiV,g,this.r,true,micro,w.liftModel?-1:token);
    if(!Number.isFinite(best[2])||!fan&&!this.legal(mount,best[0],best[1]))return;
    this.move(id,variant,mount,turn,best[0],best[1]);w.update(plan.parts);this.consider(plan.all);
  }
  variantMoves(plan,id,step){
    const w=this.w,p=this.p,r=this.r,ref=this.ref;
    if(id===p.batteryActor){
      const choices=p.battery.length, j=this.r.int(choices),n=this.pairCount<9?Math.min(8,choices):4;
      for(let k=0;k<n;k++){
        const a=(j+k)%choices;if(a===ref.bat)continue;this.basedOn(ref);w.setGroup('battery',a);w.update(plan.parts);this.consider(plan.all);}
      return;
    }
    if(id===this.studPart){
      const n=p.stud.length,start=r.int(n);
      w.makeSlots();
      for(let i=0;i<n;i++){
        const a=(start+i)%n;if(a===ref.stud)continue;const q=p.stud[a],j=q.p[0]*4;
        if(q.slots.some(t=>w.slots[t]>=0))continue;
        this.basedOn(ref);w.stud=a;for(let k=0;k<4;k++)w.pose[j+k]=q.p[k+1];w.update(this.studParts);this.consider(this.studIndices??plan.all);}
      return;
    }
    if(id===p.fan[0]){
      const q=p.opts[id];const key=p.fan[1]*4,mesh=ref.pose[key];
      let o=q[0];for(const a of q)if(a[0]===mesh&&a[1]===ref.pose[key+1]){o=a;break;}
      this.tryOption(plan,id,-1,o,step%3===0);return;
    }
    let variant=id===p.fiveActor?ref.five:id===this.boardPart?ref.board:-1;
    const n=id===p.fiveActor?p.five.length:id===this.boardPart?this.boards.length:0;
    const micro=this.pairCount+this.bat+this.factory<=8&&step%5===0;
    let opts=this.options(id,variant);
    const m=opts.length,start=r.int(m),k=4*id;
    let current=-1;
    for(let i=0;i<m;i++)if(opts[i][0]===ref.pose[k]&&opts[i][1]===ref.pose[k+1]){current=i;break;}
    if(current>=0)this.tryOption(plan,id,variant,opts[current],micro);
    if(this.bestKey[1]===0&&this.bestKey[2]===0)return;
    const limit=current<0||step%11===0?m:step%3===0?1:0;
    let tested=0;
    for(let i=0;i<m&&tested<limit;i++){
      const j=(start+i)%m;if(j===current)continue;
      this.tryOption(plan,id,variant,opts[j],micro);tested++;
      if(this.bestKey[1]===0&&this.bestKey[2]===0)return;
    }
    if(n&&step%5===0){
      variant=r.int(n);if(variant===(id===p.fiveActor?ref.five:ref.board))return;
      opts=this.options(id,variant);
      for(let i=0;i<opts.length;i++){this.tryOption(plan,id,variant,opts[i],false);if(this.bestKey[1]===0&&this.bestKey[2]===0)return;}
    }
  }
  refine(plan,id){
    const w=this.w,p=this.p,k=4*id;this.basedOn(this.trial);w.update(plan.parts);
    const m=w.pose[k],t=w.pose[k+1],u=w.pose[k+2],v=w.pose[k+3];
    if(m<0||p.mount[m][2]!=='plate'||id===p.fan[0])return;
    const variant=id===p.fiveActor?w.five:id===this.boardPart?this.board:-1;
    let o=null;for(const row of this.options(id,variant))if(row[0]===m&&row[1]===t){o=row;break;}
    if(!o)return;
    this.domain(id,o);const q=this.local;this.axes(m,false);const a=this.mapArgs;
    if(a[0]<0||a[1]<0)return;
    const best=this.map.measure(plan,m,a[0],a[1],a[2],a[3],u,v,Math.max(q[0],u-5),Math.max(q[1],v-5),Math.min(q[2],u+5),Math.min(q[3],v+5),1,this.r,true,true);
    if(Number.isFinite(best[2])&&this.legal(m,best[0],best[1])){
      this.move(id,variant,m,t,best[0],best[1]);w.update(plan.parts);this.consider(plan.all);
    }
  }
  exitMoves(plan,id,cap){
    const w=this.w,p=this.p,r=this.r,ref=this.ref;const ns=w.ns;
    this.basedOn(ref);w.makeSlots();let candidate=-1,best=-1;
    const common=this.w.partsAt[id];
    for(let h=0;h<common.length;h++){
      const j=common[h];if(this.fixed[j]||p.options[j].length<2)continue;
      let n=0;const rj=ns+j;
      for(let k=1;k<=3;k++){
        const pair=w.pair[k],bad=this.bad[k],m=this.numBad[k];
        for(let i=0;i<m;i++){const n0=2*bad[i];if(pair[n0]===rj||pair[n0+1]===rj)n++;}
      }
      if(n>best||n===best&&r.int(2)===0){candidate=j;best=n;}
    }
    if(candidate<0)return;
    const j=candidate,opts=p.options[j],chosen=ref.assign[j],ownSlot=opts[chosen][1],start=r.int(opts.length);
    let tried=0;
    for(let n=0;n<opts.length&&tried<cap;n++){
      if(this.bestKey[1]===0&&this.bestKey[2]===0)return;
      const a=(start+n)%opts.length,o=opts[a];if(a===chosen||p.node[j]!==null&&o[14]!==p.node[j])continue;
      let replacement=-1,other=w.slots[o[1]];
      if(w.stud>=0&&p.stud[w.stud].slots.includes(o[1]))continue;
      if(other===j)other=-1;
      if(other>=0){if(this.fixed[other]||p.node[other]!==null)continue;
        for(let k=0;k<p.options[other].length;k++)if(p.options[other][k][1]===ownSlot){replacement=k;break;}
        if(replacement<0)continue;
      }
      this.basedOn(ref);w.assign[j]=a;if(other>=0)w.assign[other]=replacement;
      w.update(plan.parts);this.consider(plan.all);tried++;
    }
  }
  escape(){
    this.stalls++;const w=this.w,rev=++w.revision;
    if(this.stalls%80===0)w.mapGeneration++;
    for(let k=0;k<KINDS;k++){
      const bad=this.bad[k],wt=w.wt[k],base=w.args[0],pairs=w.pair[k];
      for(let a=0;a<this.numBad[k];a++){
        const j=bad[a],r=pairs[2*j],s=pairs[2*j+1];wt[j]+=k===0?base[3*j+2]:1;
        w.loadRev[w.ro[r]]=rev;w.loadRev[k===4?w.p.case:w.ro[s]]=rev;
      }
      if(this.stalls%80===0)for(let i=0;i<wt.length;i++)wt[i]=.93*wt[i]+.07*(k===0?base[3*i+2]:1);
    }
    if(this.bat)this.batteryWeight+=2.;
    if(this.factory)this.factoryWeight+=.4;
    if(this.stalls%80===0){this.batteryWeight=.93*this.batteryWeight+.07*12;this.factoryWeight=.90*this.factoryWeight+.1*6;}
  }
  step(j){
    const w=this.w,id=this.choose(j),plan=this.plan[id];
    this.map.factoryWeight=this.factoryWeight;this.map.batteryWeight=this.batteryWeight;
    save(w,this.ref,this.board);const count0=this.pairCount+this.bat+this.factory,turn0=this.turnCount;
    this.bestKey[0]=(j%7===0?EPS:0);this.bestKey[1]=count0;this.bestKey[2]=turn0;
    save(w,this.trial,this.board);
    if(j%4===0&&id!==this.studPart)this.exitMoves(plan,id,5);
    if(this.bestKey[0]>=-EPS||this.bestKey[1]>2)this.variantMoves(plan,id,j);
    if(this.bestKey[0]>=-EPS&&j%4!==0&&id!==this.studPart)this.exitMoves(plan,id,this.pairCount<15?20:4);
    const moved=id===this.studPart?this.studParts:plan.parts;
    if(this.bestKey[0]<-EPS||this.bestKey[0]<=EPS&&this.bestKey[1]<count0){
      if(plan.isPlate&&j%3===0)this.refine(plan,id);
      this.basedOn(this.trial);w.makeSlots();w.update(moved);this.delta(id===this.studPart?(this.studIndices??plan.all):plan.all,true);
      const rev=++w.revision;for(let i=0;i<moved.length;i++)if(moved[i])w.motionRev[i]=rev;
      return true;
    }
    this.basedOn(this.ref);w.makeSlots();w.update(moved);this.skip[id]=j+7;this.escape();return false;
  }
  run(seed,maxMoves,flag=0,removed=-1,layers=true,certifiedTurns=false){
    const w=this.w;let j=0,best=Infinity,at=0,turn=Infinity,wall=Infinity,changes=0,firstAt=-1,first=null;
    const began=performance.now(),m0=this.map.maps,p0=this.map.plates,t0=this.map.plateMilliseconds,l0=this.map.localMaps;
    const cacheHit=this.map.cacheHits,cacheUpdate=this.map.cacheBuckets,cachedMaps=this.map.cachedMaps;
    this.initialise(seed,flag,removed,layers);
    if(layers){
      let fixed=this.pairCount+this.bat+this.factory,tr=this.turnCount;
      save(w,this.best,this.board);
      const cap=Math.floor(maxMoves*.44);for(;j<cap&&(this.pairCount+this.bat+this.factory||this.turnCount);j++){
        if(this.step(j+1))changes++;
        const n=this.pairCount+this.bat+this.factory;
        if(n<fixed||n===fixed&&this.turnCount<tr){fixed=n;tr=this.turnCount;save(w,this.best,this.board);}
      }
      this.basedOn(this.best);this.layer=false;this.configure(flag,removed,false);
    }
    const initial=this.pairCount+this.bat+this.factory+this.turnCount;
    for(;j<=maxMoves;j++){
      const fixed=this.pairCount+this.bat+this.factory,t=this.turnCount,hard=this.hardMiss;
      if(fixed<best||fixed===best&&(t<turn||t===turn&&hard<wall)){
        best=fixed;turn=t;wall=hard;at=j;save(w,this.best,this.board);
      }
      if(!fixed&&certifiedTurns&&firstAt<0){firstAt=j;first=this.placement();}
      if(!fixed&&(!t||certifiedTurns&&j-firstAt>=160)||j===maxMoves)break;
      if(this.step(j+1))changes++;
      if(j-at>220&&j%125===0){this.basedOn(this.best);w.update();w.mapGeneration++;this.countSync(false);}
    }
    const ms=performance.now()-began;
    this.basedOn(this.best);w.update();const check=w.full(!best);
    const top=this.topConflicts();
    return {seed,up:this.p.up,initial,fixed:best,turns:turn,check,at,moves:j,changes,ms,maps:this.map.maps-m0,plates:this.map.plates-p0,
      plateMs:this.map.plateMilliseconds-t0,localMaps:this.map.localMaps-l0,cacheHits:this.map.cacheHits-cacheHit,
      cacheUpdates:this.map.cacheBuckets-cacheUpdate,cachedMaps:this.map.cachedMaps-cachedMaps,top,turnBlockers:!best&&turn?this.turnBlockers():[],
      firstAt,first:at!==firstAt?first:null,placement:!best&&(certifiedTurns||!turn&&!check)?this.placement():null};
  }
  turnBlockers(){
    const w=this.w,p=this.p,found=new Map(),n=w.trObs;
    for(let i=0;i<n.length;i+=2){
      const j=n[i],b=n[i+1],r=p.turnSpace.ports[j];if(!w.trapped[j]||!w.active[b]||!w.allow[b]||w.flag&w.rowMask[b])continue;
      const mask=w.turnMask(j,b);
      if(!mask)continue;
      const name=p.ids[r]??p.wire[r],key=`${name}/${p.part[w.ro[b]]}`;
      const old=found.get(key);if(old)old[3]|=mask;else found.set(key,[name,p.part[w.ro[b]],p.key[b],mask]);
    }
    return [...found.values()].sort((a,b)=>b[3]-a[3]).slice(0,20);
  }
  topConflicts(){const w=this.w,results=[];
    for(let k=0;k<KINDS;k++)for(let j=0;j<w.gf[k].length;j++)if(w.gf[k][j]&&!w.advisory[k]?.[j]){
      const a=w.pair[k][2*j],b=w.pair[k][2*j+1],p=w.p;
      results.push([k,p.part[w.ro[a]],p.part[w.ro[b]],p.key[a]??p.wire[a-w.ns],p.key[b]??p.wire[b-w.ns],w.masks[k][j],w.wt[k][j]]);
    }
    return results.sort((a,b)=>b[6]-a[6]).slice(0,7);
  }
  placement(){
    const w=this.w,p=this.p,poses={},assignments={};
    for(let i=0;i<p.part.length;i++){
      const a=4*i,m=w.pose[a];if(m<0)continue;
      poses[p.part[i]]={mount_id:w.liftModel&&w.raised[i]?'plate-raised-3':p.mount[m][0],turn:w.pose[a+1],u_mm:w.pose[a+2],v_mm:w.pose[a+3]};
    }
    for(let i=0;i<p.ids.length;i++){
      const [terminal_id,exit_option_id,slot]=p.options[i][w.assign[i]][0];assignments[p.ids[i]]={terminal_id,exit_option_id,slot};
    }
    const extra=w.stud>=0?{...p.extras,...p.stud[w.stud].s}:p.extras;
    for(const [k,[terminal_id,exit_option_id,slot]] of Object.entries(extra))assignments[k]={terminal_id,exit_option_id,slot};
    return {up_side:p.up,poses,assignments,branch_pairs:p.branches};
  }
}
