import { jointLandingBatch } from './joint-moves.mjs';
import { quartetDepartures } from './admission-exits.mjs';

const WG=['hv-wg','wg-block','wg-input-return','wg-output-return'];
const SEAT_VISITS=24, DEEP_LANDINGS=36, CONTINUATION_TRIALS=24;
const unresolved=(p,j)=>({wire:p.byWire[j],found:false,blockers:[],mm:Infinity});
export function betterCold(a,b){
  return !b||((a.missing-b.missing)||(a.pairs-b.pairs)||(a.overlap-b.overlap)||(a.total-b.total))<0;
}

function landingPortfolio(solver,scheduler,j){
  return jointLandingBatch(solver,scheduler,0,[],j)?.moves??[];
}

function setLandings(solver,picks){
  const w=solver.w;w.assign.set(picks);w.makeSlots();w.update();
}

function coldRows(solver,pinned,seed){
  const f=solver.field,w=solver.w;
  f.clear.sync();
  const rows=w.p.byWire.map((_,j)=>pinned[j]?.found?pinned[j]:f.route(j));
  if(rows.filter(q=>!q.found).length>1)f.seedUnresolvedLoops(rows,3,seed);
  let missing=rows.filter(q=>!q.found).length;
  if(missing===2){
    const old=f.work;f.work=Math.max(f.work,30000);
    try{
      for(const [j,q] of rows.entries())if(!q.found){
        rows[j]=f.route(j);
        if(rows[j].found&&--missing===1)break;
      }
    }finally{f.work=old;}
  }
  if(missing>1)return null;
  return solver.congestion.run(rows,{joint:true,rounds:0,maxReroutes:0,fixed:[f.meta.batteryUnfused.wire]});
}

function fuseAndQuartet(solver,selected,ordinal,stage){
  const {w,field:f,leads}=solver,{fuse,wg,indices,empty}=stage;
  const chosen=w.leadVariants.slice(),prevFirst=f.fanFirst;
  w.leadVariants.fill(-1);w.leadVariants[wg]=ordinal;
  f.fanFirst=leads.families[wg].owner;
  f.clear.sync();
  try{
    const carry=f.fusePinned(fuse,f.sizes(fuse),null);
    if(!carry)return null;
    const rows=empty.slice();rows[fuse]={...carry,found:true,wire:w.p.byWire[fuse]};
    // Every selected quartet member must extend from its bank launch. The
    // first continuation is priced against the fitted fuse, the rest against
    // the fuse and already extended family members.
    for(const order of [indices,indices.toReversed()]){
      const paths=solver.congestion.seedMovedRoutes({rows:rows.slice(),dirty:order},[],[],order.length,true);
      if(!paths||order.some(j=>!paths[j].found||!f.validRelief(j,paths[j])))continue;
      const check=solver.congestion.run(paths,{joint:true,rounds:0,maxReroutes:0});
      if(check.stats.pairs)continue;
      chosen[wg]=ordinal;
      const v=leads.families[wg].variants[ordinal];
      return {paths,strong:{fuse:selected.witness,wg:{index:v.index,wires:WG.slice()},departure_disk:true}};
    }
    return null;
  }finally{f.fanFirst=prevFirst;w.leadVariants.set(chosen);f.clear.sync();}
}

export function admissionState(solver,limit=CONTINUATION_TRIALS){
  const {p,w}=solver,fuse=solver.fuseCorridor.wire,wg=solver.wgFan;
  if(wg<0)throw new Error('the fuse/WG admission requires the WG catalogue');
  const indices=WG.map(id=>p.byWire.indexOf(id));
  if(indices.some(j=>j<0))throw new Error('WG quartet does not bind the real schedule');
  const empty=p.byWire.map((_,j)=>unresolved(p,j));
  const fixed={rows:empty.map(row=>({...row,found:true})),pairList:[],actorCredit:new Float64Array(w.n)};
  return {fuse,wg,indices,empty,fixed,tries:0,gates:0,limit};
}

export async function qualifyCurrent(solver,stage,seed,proposal,onZero,phase='find'){
  const {w,field:f,leads}=solver,{wg}=stage,previous=w.leadVariants[wg];
  const selected=solver.fuseCorridor.current();
  if(!selected)return null;
  const clear=leads.clearCompatible(wg),blocked=new Set();
  if(!clear.length)return {rejected:true,blocked};
  let checked=false;
  const loops=[...f.loopPicks];
  try{
    for(const ordinal of clear){
      const trap=quartetDepartures(solver,wg,ordinal);
      if(trap){blocked.add(trap.wire);continue;}
      if(stage.tries>=stage.limit)break;
      if(!checked){
        stage.gates++;
        const verdict=await onZero(seed,proposal,solver.placement(),null,phase);
        if(verdict.learn?.length)solver.setLearned([...solver.rules,...verdict.learn]);
        if(!verdict.admitted)return {rejected:true,blocked};
        checked=true;
      }
      stage.tries++;
      const fit=fuseAndQuartet(solver,selected,ordinal,stage);
      if(!fit)continue;
      f.loopPicks.clear();
      const bank=coldRows(solver,fit.paths,seed);
      if(bank)return {...fit,bank,loopPicks:[...f.loopPicks]};
    }
    return {rejected:true,blocked};
  }finally{
    // Candidate bank geometry carries its own loop selection, independent of
    // the searcher's prior incidental choice.
    f.loopPicks.clear();for(const [id,k] of loops)f.loopPicks.set(id,k);
    if(w.leadVariants[wg]!==previous){
      // The selected ordinal belongs to the returned fit; callers restore it
      // explicitly when committing a qualified placement.
      w.leadVariants[wg]=previous;f.clear.sync();
    }
  }
}

export async function searchAdmission(solver,seed,proposal,onZero,counters,phase='find'){
  const {w,p,field:f}=solver,stage=admissionState(solver),owner=solver.fuse;
  const basePose=Array.from(w.pose.subarray(owner*4,owner*4+4)),basePicks=w.assign.slice(),fans=w.leadVariants.slice();
  const ranks=[],seen=new Set();
  // Scan every legal wall seat once for each free or reciprocally swappable
  // fuse stud. A corridor at one stud does not qualify a different stud.
  for(const change of [null,...landingPortfolio(solver,stage.fixed,stage.fuse)]){
    const moved=change?.apply();if(change&&!moved)continue;
    try{
      const picks=w.assign.slice();
      for(const row of solver.fuseCorridor.placementSeats())ranks.push({...row,picks});
    }finally{moved?.undo();}
  }
  counters.seats+=ranks.length;
  if(!ranks.length){counters.noSeat++;return {stage};}
  ranks.sort((a,b)=>a.fixed-b.fixed||a.score-b.score||a.shift-b.shift);
  let visited=0;const byStrip=new Map();
  const target=stage.indices.slice();
  for(const id of ['hv-nine','lvd-hv']){
    const j=p.byWire.indexOf(id);if(j>=0)target.push(j);
  }
  function restore(pose,picks){
    w.leadVariants.set(fans);solver.move(owner,-1,...pose);setLandings(solver,picks);
  }
  try{
    for(const {pose,picks} of ranks){
      if(visited>=SEAT_VISITS||stage.tries>=stage.limit)break;
      const k=`${pose[0]}:${pose[1]}:${Math.floor(pose[2]/16)}:${Math.floor(pose[3]/8)}:${picks[2*stage.fuse]}`;
      if((byStrip.get(k)??0)>=2)continue;
      byStrip.set(k,(byStrip.get(k)??0)+1);visited++;
      const queue=[{picks,depth:0}];let deep=0;
      for(let at=0;at<queue.length&&stage.tries<stage.limit;at++){
        const node=queue[at],sig=`${pose}:${node.picks.join(',')}`;
        if(seen.has(sig))continue;
        seen.add(sig);restore(pose,node.picks);
        const q=await qualifyCurrent(solver,stage,seed,proposal,onZero,phase);
        counters.fixedCompatible++;
        if(q?.bank){
          const ordinal=solver.leads.families[stage.wg].variants.findIndex(v=>v.index===q.strong.wg.index);
          return {...q,pose,picks:w.assign.slice(),ordinal,stage};
        }
        if(node.depth>=2||node.depth&&deep>=DEEP_LANDINGS)continue;
        const wanted=[...new Set([...(q?.blocked??[])].map(id=>p.byWire.indexOf(id)).filter(j=>j>=0).concat(target))];
        for(const j of wanted){
          for(const option of landingPortfolio(solver,stage.fixed,j)){
            const move=option.apply();if(!move)continue;
            queue.push({picks:w.assign.slice(),depth:node.depth+1});move.undo();
            if(node.depth&&++deep>=DEEP_LANDINGS)break;
          }
          if(node.depth&&deep>=DEEP_LANDINGS)break;
        }
      }
    }
    return {stage};
  }finally{restore(basePose,basePicks);f.clear.sync();}
}

export function acceptAdmission(solver,q){
  const {w,field:f}=solver;
  if(q.pose){solver.move(solver.fuse,-1,...q.pose);setLandings(solver,q.picks);}
  const wg=solver.wgFan,i=q.ordinal??solver.leads.families[wg].variants.findIndex(v=>v.index===q.strong.wg.index);
  if(i<0)throw new Error('qualified WG catalogue index vanished');
  w.leadVariants[wg]=i;
  f.loopPicks.clear();for(const [id,k] of q.loopPicks)f.loopPicks.set(id,k);
  f.clear.sync();
  solver.useNegotiation(q.bank);
}
