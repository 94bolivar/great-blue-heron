import {spawn} from 'node:child_process';
import {createInterface} from 'node:readline';
import {createHash} from 'node:crypto';
import {readFileSync,renameSync,writeFileSync} from 'node:fs';
import {dirname,isAbsolute,relative,resolve} from 'node:path';
import {fileURLToPath} from 'node:url';
import {parseArgs} from 'node:util';
import {restorePlacement} from './restore-placement.mjs';
import {decodeGuidedDraft,decodeNativeSeeds,encodeJoint} from './joint-codec.mjs';
import {jointLandingBatch,jointMoveCandidates} from './heron_layout/engine/joint-moves.mjs';
import {jointFanTrials,selectJointFan} from './heron_layout/engine/joint-fan-trials.mjs';
import {seedReferenceLoops} from './heron_layout/engine/joint-loops.mjs';

const ROOT=dirname(fileURLToPath(import.meta.url));
const read=path=>JSON.parse(readFileSync(path,'utf8'));
const sha=path=>createHash('sha256').update(readFileSync(path)).digest('hex');
const note=(event,details)=>console.log(JSON.stringify({event,...details}));
const passing=(a,b)=>a.missing<b.missing||a.missing===b.missing&&
  (a.pairs<b.pairs||a.pairs===b.pairs&&(a.overlap<b.overlap-1e-8||
    Math.abs(a.overlap-b.overlap)<=1e-8&&a.total<b.total-1e-8));

function count(s,label,hi){
  if(!/^\d+$/.test(s)||Number(s)>hi)throw new RangeError(`invalid ${label} budget: ${s}`);
  return Number(s);
}
function save(path,value){
  const temp=`${path}.tmp`;
  writeFileSync(temp,JSON.stringify(value)+'\n');renameSync(temp,path);
}
function approval(){
  const child=spawn(process.env.HERON_PYTHON??'python',['-B',resolve(ROOT,'joint-gate.py')],{
    cwd:ROOT,stdio:['pipe','pipe','inherit'],env:{...process.env,OPENBLAS_NUM_THREADS:'1'},
  });
  const lines=createInterface({input:child.stdout,crlfDelay:Infinity}),out=lines[Symbol.asyncIterator]();
  let issue=null;child.on('error',error=>{issue=error;lines.close();});
  child.stdin.on('error',error=>{issue=error;lines.close();});
  return {
    async check(value){
      if(issue)throw issue;
      child.stdin.write(JSON.stringify(value)+'\n');
      const {done,value:line}=await out.next();
      if(done)throw issue??new Error('native placement gate closed before responding');
      const verdict=JSON.parse(line);
      if(typeof verdict.permitted!=='boolean')throw new Error('native placement gate returned no decision');
      return verdict;
    },
    close(){child.stdin.end();lines.close();},
  };
}

const {values,positionals}=parseArgs({allowPositionals:true,options:{
  proofs:{type:'string'},warm:{type:'boolean'},resume:{type:'string'},rounds:{type:'string',default:'150'},
  reroutes:{type:'string',default:'1800'},seed:{type:'string',default:'320033'},
  moves:{type:'string',default:'0'},launches:{type:'string',default:'8'},out:{type:'string',default:'joint-candidate.json'},
  'landing-wires':{type:'string',default:'0'},'landing-search':{type:'string',default:'4'},
  'deep-work':{type:'string',default:'60000'},'fan-trials':{type:'string',default:'0'},
  search:{type:'string',default:'price'},checkpoint:{type:'string',default:'0'},
  'bank-moves':{type:'string',default:'0'},'wg-first':{type:'string'},'cold-out':{type:'string'},
  'loop-sweep':{type:'string'},'loop-trials':{type:'string',default:'12'},'move-first':{type:'boolean'},
  'only-assess':{type:'boolean'},pins:{type:'string',default:''},
}});
if(positionals.length!==2||values.warm&&!values.proofs||values.warm&&values.resume){
  throw new Error('usage: joint-run.mjs TEMPLATE PLACEMENT [--proofs FILE] [--warm | --resume DRAFT] [--moves N] [--rounds N] [--out FILE]');
}
const [template,source]=positionals,seed=count(values.seed,'seed',0xffffffff);
const rounds=count(values.rounds,'rounds',300),reroutes=count(values.reroutes,'reroutes',5000),moves=count(values.moves,'moves',32);
const launchTrials=count(values.launches,'gland seed alternatives',40),deepWork=count(values['deep-work'],'cold recovery field',100000);
const landingWires=count(values['landing-wires'],'landing wire',12),landingSearch=count(values['landing-search'],'landing search',20);
const fanTrials=count(values['fan-trials'],'lead-fan trial',16),checkpoint=count(values.checkpoint,'checkpoint interval',100);
const {search}=values,bankMoves=count(values['bank-moves'],'route-bank search',100000);
const loopTrialCount=values['loop-sweep']?count(values['loop-trials'],'gland variant search',64):0;
if(!['price','core','local'].includes(search))throw new Error(`unknown joint search: ${search}`);
function output(file){
  const path=resolve(ROOT,file),where=relative(ROOT,path);
  if(!where||where.startsWith('..')||isAbsolute(where))throw new Error('output must stay in joint scratch');
  return path;
}
const target=output(values.out),coldOutput=values['cold-out']?output(values['cold-out']):null;
const begin=performance.now(),p=read(template),origin=read(source),resumed=values.resume?read(values.resume):null;
const jobPlacement=resumed?.placement??origin,solver=restorePlacement(p,jobPlacement),f=solver.field;
solver.jointPlacement=jobPlacement;
for(const [family,k] of resumed?.fan_hints??[])selectJointFan(solver,family,k);
let wg=null;
if(values['wg-first']!==undefined){
  const family=p.guide.partFans.findIndex(q=>p.guide.part[q.owner]==='wg');
  if(family<0)throw new Error('no WG catalogue');
  const {owner,variants}=solver.leads.families[family];
  const choices=solver.leads.clearCompatible(family);
  const requested=values['wg-first'];
  const selected=solver.w.leadVariants[family];
  const ordinal=requested==='auto'?(choices.includes(selected)?selected:choices[0]):
    choices.find(k=>variants[k].index===count(requested,'WG fan index',100000));
  if(ordinal===undefined)throw new Error(`WG fan ${requested} is not clear on this placement`);
  const index=variants[ordinal].index;
  solver.w.leadVariants.fill(-1);
  if(!selectJointFan(solver,family,ordinal))throw new Error(`cannot select clear WG fan ${index}`);
  f.fanFirst=owner;
  wg={family,index,choices:choices.map(k=>variants[k].index),
    members:[...new Set([...variants[ordinal].launches.keys()].map(s=>s>>1))].sort((a,b)=>a-b)};
}
const native=values.proofs?read(values.proofs):null,proofs=native?.proofs??native;
const battery=f.meta.batteryUnfused?.wire,pins=values.pins.split(',').filter(Boolean);
const explicit=pins.map(w=>{
  const j=p.guide.byWire.indexOf(w);
  if(j<0)throw new Error(`unknown pinned wire: ${w}`);
  return j;
});
const locked=[...new Set([...(Number.isInteger(battery)?[battery]:[]),...explicit])];
if(native?.native?.placement_sha256&&native.native.placement_sha256!==sha(source))throw new Error('proof digest does not bind the supplied placement');
if(proofs)seedReferenceLoops(f,native,{warmGroupShapes:!!values.warm||resumed?.provenance?.mode==='independent-native-warm-start'});
let rows;
if(resumed){
  rows=decodeGuidedDraft(solver,resumed);
  for(const [j,row] of rows.entries())if(!row?.found)rows[j]=search==='local'?
    {wire:p.guide.byWire[j],found:false,blockers:[]}:f.route(j);
}else if(values.warm){
  const warm=decodeNativeSeeds(solver,proofs,{onlyFixed:false});
  if(!Array.isArray(warm)||warm.length!==p.guide.byWire.length)throw new Error('warm rows do not bind the full schedule');
  if(warm.some(q=>!q?.found)){f.all();rows=f.results.map((q,j)=>warm[j]??q);}else rows=warm;
}else{
  f.all();rows=f.results.slice();
  f.seedUnresolvedLoops(rows,launchTrials,seed);
  if(proofs&&locked.length){
    const pinned=decodeNativeSeeds(solver,proofs,{onlyFixed:true});
    for(const j of locked)if(pinned[j]?.found)rows[j]=pinned[j];
  }
}
const invalid=rows.map((row,j)=>row?.found&&(!f.validRelief(j,row)||!f.validSplice(j,row)||!f.validPayout(j,row))?j:-1).filter(j=>j>=0);
if(invalid.some(j=>locked.includes(j)))throw new Error(`native fixed path failed port, splice or payout model: ${invalid.filter(j=>locked.includes(j)).map(j=>p.guide.byWire[j]).join(', ')}`);
if(invalid.length||!values.warm&&deepWork>f.work&&rows.some(q=>!q?.found)){
  const work=f.work;
  f.work=Math.max(work,deepWork);
  try{
    const redo=new Set(invalid);
    for(const [j,row] of rows.entries())if(redo.has(j)||!row?.found)rows[j]=f.route(j);
  }finally{f.work=work;}
}
if(locked.some(j=>!rows[j]?.found))throw new Error(`fixed path absent: ${locked.filter(j=>!rows[j]?.found).map(j=>p.guide.byWire[j]).join(', ')}`);
const started=performance.now(), provenance={source_sha256:sha(source),template_sha256:sha(template),
  seed,mode:resumed?.provenance?.mode??(values.warm?'independent-native-warm-start':'fresh-field'),
  search,budgets:{rounds,reroutes,moves,landingWires,landingSearch,launchTrials,deepWork,fanTrials,checkpoint,bankMoves,
    loop:values['loop-sweep']??null,loopTrials:loopTrialCount,wg:wg?.index??null,moveFirst:!!values['move-first']},
  locked:locked.map(j=>p.guide.byWire[j]),resumed_sha256:values.resume?sha(values.resume):null,
  native_input_sha256:values.proofs?sha(values.proofs):resumed?.provenance?.native_input_sha256??null};
note('initial',{...provenance,found:rows.filter(q=>q?.found).length,wire_count:rows.length,
  missing:rows.flatMap((q,j)=>q?.found?[]:[p.guide.byWire[j]]),
  wg:wg?{index:wg.index,choices:wg.choices,members:wg.members.map(j=>({wire:p.guide.byWire[j],
    state:rows[j]?.fan?'fan':rows[j]?.found?'independent':'missing'}))}:null,
  loop_picks:[...f.loopPicks],rechecked_invalid:invalid.map(j=>p.guide.byWire[j]),seconds:(started-begin)/1000});
const staged=values['move-first']?0:fanTrials||loopTrialCount||landingWires&&landingSearch?(moves ? .45 : .25):(moves ? .65 : 1);
const firstRounds=Math.floor(rounds*staged),firstReroutes=Math.floor(reroutes*staged);
const hints=()=>[...solver.w.leadVariants].flatMap((k,i)=>k>=0&&f.visibleFan(i)===k?[[i,k]]:[]);
if(coldOutput){
  const initial=solver.congestion.run(rows,{joint:true,rounds:0,maxReroutes:0,fixed:locked});
  const draft=encodeJoint(solver,initial.rows,initial.stats);
  save(coldOutput,{...draft,provenance,loop_picks:[...f.loopPicks],fan_hints:hints(),price_history:[]});
  note('cold',{file:coldOutput,pairs:initial.stats.pairs,missing:initial.stats.missing,encoded:Object.keys(draft.routes).length});
}
let recorded=Infinity,missingAt=Infinity;
const onBest=checkpoint?(routes,stats,cells)=>{
  if(stats.missing>missingAt||stats.missing===missingAt&&stats.pairs&&recorded-stats.pairs<checkpoint)return;
  recorded=stats.pairs;missingAt=stats.missing;
  const price_history=[...cells].flatMap(([k,v])=>v.history>1e-8?[[k,v.history]]:[]).sort((a,b)=>a[0]-b[0]);
  const missing=stats.missing?`.missing-${stats.missing}`:'';
  const draft=encodeJoint(solver,routes,stats),snapshot=`${target}${missing}.pairs-${String(stats.pairs).padStart(3,'0')}.json`;
  save(snapshot,{...draft,provenance,loop_picks:[...f.loopPicks],fan_hints:hints(),price_history});
  note('checkpoint',{file:snapshot,pairs:stats.pairs,missing:stats.missing,reroutes:stats.reroutes,encoded:Object.keys(draft.routes).length,
    seconds:(performance.now()-begin)/1000});
}:undefined;
let result=solver.congestion.run(rows,{joint:true,search,rounds:values['only-assess']?0:firstRounds,maxReroutes:firstReroutes,
  seed,fixed:locked,history:resumed?.price_history,onBest,bankMoves:staged===1&&!values['only-assess']?bankMoves:0});
let roundsLeft=rounds-result.stats.rounds,reroutesLeft=reroutes-result.stats.reroutes;
note('negotiated',{...result.stats,seconds:(performance.now()-started)/1000,hotspots:result.weightedHotspot.slice(0,10),
  worst:result.pairList.slice().sort((a,b)=>b.overlap-a.overlap).slice(0,12)});
function store(){
  const witness=encodeJoint(solver,result.rows,result.stats);
  save(target,{...witness,provenance,loop_picks:[...f.loopPicks],fan_hints:hints(),price_history:[...result.history].sort((a,b)=>a[0]-b[0])});
  return witness;
}
let witness=store();
if(!values['only-assess']&&staged<1&&result.stats.missing+result.stats.pairs){
  const gate=moves||landingWires&&landingSearch?approval():null;
  let kept=0,tried=0;
  const pending=()=>roundsLeft>0&&reroutesLeft>0&&result.stats.missing+result.stats.pairs;
  async function trialMove(proposal,landing){
    const before=new Map(f.loopPicks),fanBefore=wg?solver.w.leadVariants[wg.family]:-1,change=proposal.apply();
    if(!change)return false;
    let keep=false;
    try{
      if(locked.some(j=>change.wires.includes(j))||
         [...f.fixedLoopTails.keys()].some(j=>change.affected[f.meta.loop[j].owner]))return false;
      if(wg){
        const clear=solver.leads.clearCompatible(wg.family);
        if(!clear.length)return false;
        if(!clear.includes(solver.w.leadVariants[wg.family]))solver.w.leadVariants[wg.family]=clear[0];
      }
      const placement=solver.placement(),verdict=await gate.check(placement);
      if(!verdict.permitted){note('move_rejected',{move:proposal.kind,verdict});return false;}
      const stage=f.jointImpacts(change,result.rows,locked);
      if(!stage)return false;
      const next=solver.congestion.seedMovedRoutes(stage,locked,result.history,reroutesLeft);
      if(!next)return false;
      reroutesLeft-=stage.dirty.length;tried++;
      const trial=solver.congestion.run(next,{joint:true,rounds:Math.min(roundsLeft,landing?2:12),
        maxReroutes:Math.min(reroutesLeft,landing?4:44),seed:(seed+tried)>>>0,
        fixed:locked,restarts:1,history:result.history});
      roundsLeft-=trial.stats.rounds;reroutesLeft-=trial.stats.reroutes;
      if(!passing(trial.stats,result.stats)){
        note('move_no_gain',{move:proposal.kind,tried,reseeded:stage.dirty.length,missing:trial.stats.missing,pairs:trial.stats.pairs});
        return false;
      }
      result=trial;keep=true;kept++;change.accept();solver.jointPlacement=placement;witness=store();
      note('move_kept',{move:proposal.kind,kept,reseeded:stage.dirty.length,score:result.stats});
      return true;
    }finally{
      if(!keep){
        change.undo();f.loopPicks.clear();for(const [id,k] of before)f.loopPicks.set(id,k);
        if(wg)solver.w.leadVariants[wg.family]=fanBefore;
        f.clear.sync();
      }
    }
  }
  try{
    if(loopTrialCount){
      const group=f.loopUnits().find(q=>q.id===values['loop-sweep']);
      if(!group)throw new Error(`unknown gland group ${values['loop-sweep']}`);
      const wires=group.members,prior=f.loopPicks.get(group.id)??0,variants=group.variants.filter(k=>k!==prior);
      const offset=seed%Math.max(1,variants.length),order=[...variants.slice(offset),...variants.slice(0,offset)];
      note('loop_sweep',{gland:group.id,choices:variants.length,search:Math.min(loopTrialCount,variants.length)});
      for(const variant of order.slice(0,loopTrialCount)){
        if(!pending()||wires.length>reroutesLeft)break;
        const previous=f.loopPicks.get(group.id);
        f.loopPicks.set(group.id,variant);
        let keep=false;
        try{
          const stage={rows:result.rows.slice(),dirty:wires};
          const next=solver.congestion.seedMovedRoutes(stage,locked,result.history,reroutesLeft);
          reroutesLeft-=wires.length;
          if(!next)continue;
          const trial=solver.congestion.run(next,{joint:true,rounds:0,maxReroutes:0,seed,fixed:locked,history:result.history});
          if(!passing(trial.stats,result.stats))continue;
          result=trial;keep=true;witness=store();
          note('loop_kept',{gland:group.id,variant,score:result.stats,
            missing:wires.filter(j=>!next[j].found).map(j=>p.guide.byWire[j])});
        }finally{
          if(!keep){
            if(previous===undefined)f.loopPicks.delete(group.id);
            else f.loopPicks.set(group.id,previous);
          }
        }
      }
    }
    if(fanTrials){
      const choices=jointFanTrials(solver,result);
      note('fan_sweep',{clear:choices.length,search:Math.min(fanTrials,choices.length)});
      for(const {family,ordinal,wires,preferred} of choices.slice(0,fanTrials)){
        if(!pending()||wires.length>reroutesLeft)break;
        if(wires.some(j=>locked.includes(j)))continue;
        const undo=selectJointFan(solver,family,ordinal);
        if(!undo)continue;
        const prior=new Map(f.loopPicks);
        let keep=false;
        try{
          const stage={rows:result.rows.slice(),dirty:wires};
          const next=solver.congestion.seedMovedRoutes(stage,locked,result.history,reroutesLeft,!preferred);
          reroutesLeft-=wires.length;
          if(!next||!preferred&&wires.some(j=>!next[j].found)){
            note('fan_refused',{family,ordinal,missing:wires.filter(j=>!next?.[j]?.found).map(j=>p.guide.byWire[j])});continue;
          }
          const trial=solver.congestion.run(next,{joint:true,rounds:0,maxReroutes:0,seed,fixed:locked,history:result.history});
          if(!passing(trial.stats,result.stats)){
            note('fan_no_gain',{family,ordinal,pairs:trial.stats.pairs});continue;
          }
          result=trial;keep=true;witness=store();
          note('fan_kept',{family,ordinal,wires:wires.map(j=>p.guide.byWire[j]),score:result.stats});
        }finally{
          if(!keep){
            undo();f.loopPicks.clear();for(const [id,k] of prior)f.loopPicks.set(id,k);
          }
        }
      }
    }
    const used=[];
    for(let i=0;i<landingWires&&landingSearch&&pending();i++){
      const batch=jointLandingBatch(solver,result,(seed+i)>>>0,used);if(!batch)break;
      used.push(batch.wire);
      const price=solver.congestion.landingPrices(result.rows,locked,result.history),rank=[];
      for(const proposal of batch.moves){
        const change=proposal.apply();if(!change)continue;
        try{
          const cost=price(proposal.stubs);
          if(Number.isFinite(cost))rank.push({proposal,cost});
        }finally{change.undo();}
      }
      rank.sort((a,b)=>a.cost-b.cost);
      note('landing_sweep',{wire:p.guide.byWire[batch.wire],generated:batch.moves.length,priced:rank.length,
        search:Math.min(landingSearch,rank.length)});
      let searched=0;
      for(const {proposal} of rank){
        if(!pending()||searched>=landingSearch)break;
        const before=tried;
        if(await trialMove(proposal,true))break;
        searched+=tried-before;
      }
    }
    for(const proposal of jointMoveCandidates(solver,result,seed,{limit:moves,allowPose:true,getState:()=>result})){
      if(!pending())break;
      await trialMove(proposal,proposal.kind==='fuse-corridor');
    }
  }finally{gate?.close();}
  if(roundsLeft>0&&reroutesLeft>0&&result.stats.missing+result.stats.pairs){
    const last=solver.congestion.run(result.rows,{joint:true,search,rounds:roundsLeft,maxReroutes:reroutesLeft,
      seed:seed^0x91e10da5,fixed:locked,history:result.history,restarts:1,onBest,bankMoves});
    if(passing(last.stats,result.stats)){result=last;witness=store();}
  }
}
note('result',{file:target,missing:result.stats.missing,pairs:result.stats.pairs,overlap:result.stats.overlap,
  encoded:Object.keys(witness.routes).length,issues:witness.issues??[]});
