import {Random} from './solver.mjs';
import {EPS,GRID} from './world.mjs';

const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
const rank=(a,b)=>b.score-a.score||a.tie-b.tie;
const samePair=(a,b)=>a[0]===b[0]&&a[1]===b[1];
const option=(w,s,o=w.assign[s])=>w.p.options[s][o];
const add=(scores,k,amount)=>{if(k>=0&&k<scores.length)scores[k]+=amount;};

function priorities(solver,{pairs,pairList,weightedHotspot=[],actorCredit,rows}){
  const {w,p,field}=solver,wire=new Float64Array(p.byWire.length),part=new Float64Array(w.n);
  for(const {a,b,overlap=1} of pairList??(Array.isArray(pairs)?pairs:[])){
    const charge=2+Math.log1p(overlap);add(wire,a,charge);add(wire,b,charge);
  }
  for(let j=0;j<wire.length;j++){
    const row=rows[j];
    if(!row?.found){
      wire[j]+=24+(row?.missingWeight??1);
      for(const [i,[id]] of (row?.blockers??[]).entries())add(part,id,8/(i+1));
    }
    const charge=wire[j];if(!charge)continue;
    const a=p.landOwner[2*j],b=p.landOwner[2*j+1];
    add(part,a,charge);if(b!==a)add(part,b,charge);
    for(const s of field.segments[j])if(w.ro[w.ns+s]!==a&&w.ro[w.ns+s]!==b)add(part,w.ro[w.ns+s],.5*charge);
  }
  const heat=new Float64Array(w.n),hottest=weightedHotspot.slice(0,8),peak=hottest[0]?.weight||1;
  for(let i=0;i<w.n;i++){
    const k=3*i;
    for(const {at,weight} of hottest){
      const d=Math.hypot(at[0]-w.xyz[k],at[1]-w.xyz[k+1],at[2]-w.xyz[k+2]);
      heat[i]=Math.max(heat[i],8*(weight/peak)/(1+d/30));
    }
    part[i]+=heat[i]+3*Math.log1p(actorCredit?.[i]??0);
  }
  return {wire,part};
}

function *barMoves(solver,stub,random){
  const {w,p,fixed}=solver,choices=p.options[stub],current=option(w,stub),held=current[1],owner=p.landOwner[stub];
  const reserved=p.stud[w.stud]?.slots??[],categories=new Map();
  for(let i=0;i<choices.length;i++){
    const q=choices[i];
    if(i===w.assign[stub]||q[14]!==current[14]||reserved.includes(q[1]))continue;
    const occupant=w.slots[q[1]],swaps=occupant>=0&&occupant!==stub;
    const sameSide=q[5]*current[5]+q[6]*current[6]+q[7]*current[7]>0;
    const kind=q[1]===held?'bar-side':swaps?'bar-swap':sameSide?'bar-terminal':'bar-other-side';
    const distance=Math.hypot(q[2]-current[2],q[3]-current[3],q[4]-current[4]);
    let group=categories.get(kind);if(!group)categories.set(kind,group=[]);
    const base=[[stub,i]],score=-Math.abs(8-distance);
    if(!swaps){group.push({kind,picks:base,score,tie:random.next()});continue;}
    if(fixed[occupant]||p.landOwner[occupant]!==owner)continue;
    const old=option(w,occupant);
    for(const [k,candidate] of p.options[occupant].entries()){
      if(candidate[1]!==held||candidate[14]!==old[14])continue;
      group.push({kind,picks:[...base,[occupant,k]],score:score+(candidate[0][1]===old[0][1]?0:-2),tie:random.next()});
    }
  }
  const groups=[...categories.values()];
  for(const group of groups)group.sort(rank);
  for(let depth=0;groups.some(group=>depth<group.length);depth++){
    for(const group of groups)if(depth<group.length)yield group[depth];
  }
}

function *studMoves({p,w},random){
  const origin=p.stud[w.stud];
  if(!origin)return;
  const choices=[],a=3*origin.p[1],x=w.mountOrigin;
  for(const [stud,entry] of p.stud.entries()){
    if(stud===w.stud||entry.slots.some(s=>w.slots[s]>=0))continue;
    const b=3*entry.p[1],distance=Math.hypot(x[a]-x[b],x[a+1]-x[b+1],x[a+2]-x[b+2]);
    choices.push({kind:'sense-stud',stud,score:-distance,tie:random.next()});
  }
  yield*choices.sort(rank);
}

function branchChange(solver,family,ordinal){
  const {w,p,leads}=solver,f=leads.families[family],v=f.variants[ordinal];
  if(!v.branches||!v.unique)return null;
  const nodes=[],inputs=new Set(),outputs=new Set(),picks=new Map(v.picks);
  const branches={...p.branches};let changed=false;
  for(const [id,pair] of Object.entries(v.branches)){
    const old=p.branches[id];if(!old||inputs.has(pair[0])||outputs.has(pair[1]))return null;
    const s=p.node.findIndex((node,i)=>node===old[1]&&p.landOwner[i]===f.owner);
    if(s<0||!picks.has(s)||option(w,s,picks.get(s))[14]!==pair[1])return null;
    inputs.add(pair[0]);outputs.add(pair[1]);nodes.push([s,pair[1]]);branches[id]=pair;
    changed ||= !samePair(old,pair);
  }
  if(!changed)return null;
  const changedNodes=new Map(nodes);
  for(const [s,o] of v.picks){
    if(p.fixed.includes(s)&&o!==w.assign[s]||option(w,s,o)[14]!==(changedNodes.get(s)??option(w,s)[14]))return null;
  }
  for(const s of w.partsAt[f.owner])if(p.node[s]!==null&&!changedNodes.has(s))return null;
  return {kind:'branch-permutation',picks:v.picks,branches,nodes,family,ordinal};
}

function *branchMoves(solver,family,wire,random){
  const variants=solver.leads.families[family].variants,permutations=new Map();
  for(const [ordinal,v] of variants.entries()){
    if(!v.branches)continue;
    const key=JSON.stringify(v.branches);if(permutations.has(key))continue;
    const change=branchChange(solver,family,ordinal);if(!change)continue;
    let score=0,count=0;
    for(const [stub,o] of change.picks)if(o!==solver.w.assign[stub]){score+=wire[stub>>1];count++;}
    // Prefer moves that help the hot branches without disturbing the other outputs.
    permutations.set(key,{...change,score:score/(count||1)-.25*count,tie:random.next()});
  }
  yield*[...permutations.values()].sort(rank);
}

function *poseMoves(solver,id,rng){
  const {w,p}=solver,k=4*id,m=w.pose[k],turn=w.pose[k+1],fan=id===p.fan[0];
  if(m<0||id===p.batteryActor||id===solver.studPart)return;
  const variant=id===p.fiveActor?w.five:id===solver.boardPart?solver.board:-1;
  const u0=fan?w.fan[0]:w.pose[k+2],v0=fan?w.fan[1]:w.pose[k+3];
  if(fan)solver.fanDomain();
  else{
    const option=solver.options(id,variant).find(o=>o[0]===m&&o[1]===turn);
    if(!option)return;
    solver.domain(id,option);
  }
  const [loU,loV,hiU,hiV]=solver.local;
  if(loU>hiU||loV>hiV)return;
  const grid=!fan&&p.mount[m][2]==='board'?GRID:0;
  const directions=[[1,0],[0,1],[-1,0],[0,-1],[1,1],[-1,1],[-1,-1],[1,-1]];
  const first=rng.int(4),diagonal=rng.int(4),seen=new Set();
  for(const scale of grid?[grid,2*grid]:[1,2.5,4])for(let i=0;i<directions.length;i++){
    const [du,dv]=directions[i<4?(i+first)%4:4+(i+diagonal)%4];
    let u=u0+scale*du,v=v0+scale*dv;
    if(grid){u=Math.round(u/grid)*grid;v=Math.round(v/grid)*grid;}
    u=clamp(u,loU,hiU);v=clamp(v,loV,hiV);
    if(Math.abs(u-u0)<=EPS&&Math.abs(v-v0)<=EPS||!fan&&!solver.legal(m,u,v))continue;
    const key=`${u}:${v}`;if(seen.has(key))continue;seen.add(key);
    yield {kind:'pose-shift',pose:[id,variant,m,turn,u,v]};
  }
}

function snapshot(solver){
  const {w,p}=solver;
  return {pose:w.pose.slice(),assign:w.assign.slice(),fan:w.fan.slice(),variants:w.leadVariants.slice(),
    raised:w.raised?.slice(),stud:w.stud,board:w.board,solverBoard:solver.board,bat:w.bat,five:w.five,
    branches:p.branches,node:p.node};
}

function restore(solver,before){
  const {w,p}=solver;
  w.pose.set(before.pose);w.assign.set(before.assign);w.fan.set(before.fan);w.leadVariants.set(before.variants);
  w.stud=before.stud;w.board=before.board;solver.board=before.solverBoard;w.bat=before.bat;w.five=before.five;
  p.branches=before.branches;p.node=before.node;
}

function legalAssignments(w){
  const {p}=w,held=w.slots,reserved=p.stud[w.stud]?.slots??[];held.fill(-1);
  for(const slot of reserved)held[slot]=-2;
  for(let s=0;s<w.nl;s++){
    const o=option(w,s),slot=o[1],node=p.node[s];
    if(held[slot]!==-1||node!==null&&o[14]!==node)return false;
    held[slot]=s;
  }
  for(const slot of reserved)held[slot]=-1;
  return true;
}

function affectedWires(solver,before,move,priority){
  const {w,p,field,leads}=solver,affected=new Uint8Array(w.n),moved=new Uint8Array(w.n),wires=new Uint8Array(p.byWire.length);
  for(let i=0;i<w.n;i++){
    const k=4*i;
    if(w.pose[k]===before.pose[k]&&w.pose[k+1]===before.pose[k+1]&&w.pose[k+2]===before.pose[k+2]&&
       w.pose[k+3]===before.pose[k+3]&&w.raised?.[i]===before.raised?.[i])continue;
    moved[i]=1;for(const j of p.depend[i])moved[j]=1;
  }
  affected.set(moved);
  for(let s=0;s<w.nl;s++)if(w.assign[s]!==before.assign[s]){affected[p.landOwner[s]]=1;wires[s>>1]=1;}
  if(w.stud!==before.stud){
    for(const stud of [p.stud[before.stud],p.stud[w.stud]])if(stud)for(const row of stud.rows)affected[w.ro[row]]=1;
  }
  if(move.family!==undefined){
    const f=leads.families[move.family];affected[f.owner]=1;
    for(const variant of [f.variants[before.variants[move.family]],f.variants[move.ordinal]])if(variant){
      for(const wire of variant.wire)wires[wire]=1;
    }
  }
  for(let j=0;j<wires.length;j++)if(moved[p.landOwner[2*j]]||moved[p.landOwner[2*j+1]]||moved[field.meta.loop?.[j]?.owner]||
      field.segments[j].some(s=>moved[w.ro[w.ns+s]]))wires[j]=1;
  return {affected,wires:Array.from(wires.keys()).filter(j=>wires[j]).sort((a,b)=>priority[b]-priority[a]||a-b)};
}

function applyMove(solver,move,priority){
  const {w,p}=solver,before=snapshot(solver);
  if(move.pose)solver.move(...move.pose);
  if(move.stud!==undefined){
    const {p:[id,m,t,u,v]}=p.stud[move.stud];
    w.stud=move.stud;w.pose.set([m,t,u,v],id*4);
  }
  for(const [s,o] of move.picks??[])w.assign[s]=o;
  if(move.branches){
    p.branches=move.branches;p.node=p.node.slice();
    for(const [s,node] of move.nodes)p.node[s]=node;
  }
  if(!legalAssignments(w)){
    restore(solver,before);w.makeSlots();return null;
  }
  if(move.family!==undefined)w.leadVariants[move.family]=move.ordinal;
  // Stud hardware switches conditional rows on both owners; a full refresh keeps
  // those rows and dependent factory profiles in step with the staged placement.
  w.update();
  const change=affectedWires(solver,before,move,priority);
  let pending=true;
  return {...change,undo(){
    if(!pending)return;
    pending=false;restore(solver,before);w.makeSlots();w.update();
    solver.field.clear.sync();
  },accept(){pending=false;}};
}

function sources(solver,state,seed,allowPose){
  const {p,w,leads}=solver,rng=new Random(seed),{wire,part}=priorities(solver,state);
  const choices=[],add=(classId,score,items)=>choices.push({classId,score,tie:rng.next(),items});
  for(const owner of [solver.idx.gnd,solver.idx.hv])if(owner!==undefined&&w.onPart[owner]){
    for(const s of w.partsAt[owner])if(!solver.fixed[s]&&p.options[s].length>1){
      add('bar',wire[s>>1]+.22*part[owner],barMoves(solver,s,new Random(rng.next())));
    }
  }
  if(solver.studPart>=0&&w.onPart[solver.studPart]){
    add('stud',part[solver.studPart]+.16*(part[solver.hvPart]??0),studMoves(solver,new Random(rng.next())));
  }
  for(const [family,{owner,variants}] of (leads?.families??[]).entries())if(w.onPart[owner]&&variants.some(v=>v.branches)){
    add('branch',.38*part[owner],branchMoves(solver,family,wire,new Random(rng.next())));
  }
  if(allowPose)for(const id of solver.baseActors){
    if(!w.onPart[id])continue;
    // A retained child scores its catalogue owner, not an independently movable part.
    let score=part[id];
    for(const dep of p.depend[id])if(dep!==id)score=Math.max(score,.9*part[dep]);
    add('pose',.85*score,poseMoves(solver,id,new Random(rng.next())));
  }
  return {choices,wire};
}

const moveKey=({kind,picks,stud,pose})=>`${kind}:${picks?JSON.stringify(picks.toSorted((a,b)=>a[0]-b[0])):stud??JSON.stringify(pose)}`;

// Rank local shifts around the actors blocking nearly clear fan envelopes.
export function fanOpeningMoves(solver,state,owner,seed,{width=24,limit=12}={}){
  const {p,w,leads}=solver,{wire}=priorities(solver,state);
  const family=leads?.families.findIndex(q=>p.part[q.owner]===owner);
  if(family===undefined||family<0)return [];
  const held=w.leadVariants.slice(),origin=w.pose.slice(),rng=new Random(seed),fan=leads.families[family],coarse=[];
  const compatible=v=>!v.branches&&v.picks.every(([s,o])=>w.assign[s]===o);
  try{
    for(const [ordinal,v] of fan.variants.entries()){
      if(!compatible(v))continue;
      w.leadVariants[family]=ordinal;
      const q=leads.evaluate();
      const actors=[...q.credit].map((credit,j)=>({credit,j})).filter(a=>a.credit>0&&a.j!==fan.owner);
      coarse.push({ordinal,hard:leads.ownHits[family],score:q.score,actors,size:v.size});
    }
    w.leadVariants.set(held);
    coarse.sort((a,b)=>a.hard-b.hard||a.score-b.score||a.size-b.size||a.ordinal-b.ordinal);
    const near=coarse.slice(0,width),proper=new Set(solver.baseActors),actors=new Set([fan.owner]),proposals=[];
    for(const q of near)for(const {j} of q.actors)if(proper.has(j))actors.add(j);
    for(const j of actors)for(const move of poseMoves(solver,j,new Random(rng.next()))){
      const stage=applyMove(solver,move,wire);
      if(!stage)continue;
      try{
        for(const q of near){
          w.leadVariants[family]=q.ordinal;leads.evaluate();
          if(!leads.usable[family])continue;
          const [id,,m,t,u,v]=move.pose,k=4*id;
          const distance=Math.hypot(u-origin[k+2],v-origin[k+3]);
          proposals.push({move:{...move,family,ordinal:q.ordinal},size:q.size,distance,
            order:proposals.length,actor:p.part[id],mount:p.mount[m][0],turn:t,u,v});
          break;
        }
      }finally{stage.undo();}
    }
    proposals.sort((a,b)=>a.distance-b.distance||a.size-b.size||a.order-b.order);
    return proposals.slice(0,limit).map(({move,actor,mount,turn,u,v})=>({kind:'fan-opening',actor,mount,turn,u,v,
      family,ordinal:move.ordinal,apply:()=>applyMove(solver,move,wire)}));
  }finally{w.leadVariants.set(held);solver.field.clear.sync();}
}

// A landing sweep prices the whole free/swappable option set of the chosen
// wire, not merely the first nearby screw. A reciprocal swap is one proposal.
export function jointLandingBatch(solver,state,seed,excluded=[],targetWire){
  const {p,w,fixed}=solver,{wire}=priorities(solver,state),random=new Random(seed);
  const candidates=new Map();
  for(const owner of [solver.idx.gnd,solver.idx.hv])if(owner!==undefined&&w.onPart[owner]){
    for(const stub of w.partsAt[owner])if(!fixed[stub]&&p.options[stub].length>1){
      const j=stub>>1;
      if(excluded.includes(j)||(targetWire===undefined?wire[j]<=0:j!==targetWire))continue;
      let group=candidates.get(j);if(!group)candidates.set(j,group=[]);
      group.push(stub);
    }
  }
  const j=[...candidates.keys()].sort((a,b)=>Number(state.rows[a].found)-Number(state.rows[b].found)||wire[b]-wire[a]||a-b)[0];
  if(j===undefined)return null;
  const picks=[...candidates.get(j)].flatMap(s=>[...barMoves(solver,s,random)]);
  const seen=new Set(),moves=[];
  for(const move of picks){
    const key=moveKey(move);if(seen.has(key))continue;seen.add(key);
    moves.push({kind:move.kind,stubs:move.picks.map(([s])=>s),apply:()=>applyMove(solver,move,wire)});
  }
  return {wire:j,moves};
}

/** Stage only; placement approval and the route comparison belong to the caller. */
export function *jointMoveCandidates(solver,state,seed,{limit=24,allowPose=true,getState}={}){
  const seen=new Set(),spent={bar:0,stud:0,branch:0,pose:0};let revision=0,emitted=0;
  const corridor=solver.fuseCorridor;
  if(allowPose&&limit&&corridor&&!state.rows[corridor.wire]?.found){
    const {id,wire:fuseWire}=corridor,{wire}=priorities(solver,state);
    const seats=corridor.placementSeats();
    const tried=[];
    for(const {pose} of seats){
      if(emitted>=Math.min(6,limit)||(getState?.()??state).rows[fuseWire]?.found)break;
      if(tried.some(p=>p[0]===pose[0]&&p[1]===pose[1]&&Math.hypot(p[2]-pose[2],p[3]-pose[3])<10))continue;
      const move={kind:'fuse-corridor',pose:[id,-1,...pose]};
      seen.add(moveKey(move));tried.push(pose);emitted++;
      yield {kind:move.kind,apply:()=>applyMove(solver,move,wire)};
    }
  }
  const merit=s=>s.score-.55*spent[s.classId];
  let {choices,wire}=sources(solver,getState?.()??state,seed,allowPose);
  for(;emitted<Math.min(32,limit)&&choices.length;){
    choices.sort((a,b)=>merit(b)-merit(a)||a.tie-b.tie);
    const source=choices[0],{value,done}=source.items.next();
    if(done){choices.shift();continue;}
    const key=moveKey(value);if(seen.has(key))continue;
    seen.add(key);source.score-=8+Math.max(0,source.score)*.25;spent[source.classId]+=8;emitted++;
    const priority=wire;let retained=false;
    yield {kind:value.kind,apply(){
      const change=applyMove(solver,value,priority);
      if(!change)return null;
      retained=true;
      return {...change,undo(){change.undo();retained=false;}};
    }};
    if(retained)({choices,wire}=sources(solver,getState?.()??state,(seed+ ++revision)>>>0,allowPose));
  }
}
