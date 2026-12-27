import {createHash} from 'node:crypto';
import {appendFileSync,readFileSync} from 'node:fs';
import {join} from 'node:path';
import {pathToFileURL} from 'node:url';
const base=join(process.env.TEMP,'heron-anneal','r32-joint-solver');
const load=(name)=>import(pathToFileURL(join(base,name)).href);
const {restorePlacement}=await load('restore-placement.mjs');
const {selectJointFan}=await load('heron_layout/engine/joint-fan-trials.mjs');
const {encodeJoint}=await load('joint-codec.mjs');
const [template,source,out,bound='120',mode='strict-guide']=process.argv.slice(2);
const read=p=>JSON.parse(readFileSync(p,'utf8'));
const p=read(template),placement=read(source),s=restorePlacement(p,placement),f=s.field;
s.jointPlacement=placement;
const family=p.guide.partFans.findIndex(q=>p.guide.part[q.owner]==='wg');
const members=['hv-wg','wg-block','wg-input-return','wg-output-return'].map(c=>p.guide.byWire.indexOf(c));
if(family<0||members.some(j=>j<0))throw new Error('WG schedule missing');
s.w.leadVariants.fill(-1);
const cells=s.leads.families[family];
if(mode==='exact-native-prefixes'){
  const digest=createHash('sha256').update(readFileSync(source)).digest('hex');
  if(digest!==p.nativeWgProposalPrefixProof?.placement)throw new Error('native prefix proof does not bind this placement');
  // Native geometry already proved these prefix shapes. The guide's broader
  // screening boxes are only a proposal heuristic; full routes still need
  // independent native clearance proof and are never published by this job.
  const original=s.leads.check;
  const certified=new Set(cells.variants);
  s.leads.check=function(row,...args){
    if(row.owner===cells.owner&&certified.has(row.variant))return;
    return original.call(this,row,...args);
  };
}else if(mode!=='strict-guide')throw new Error(`unknown mode ${mode}`);
const usable=s.leads.clearCompatible(family);
f.fanFirst=cells.owner;
console.log('guide WG members',members,'admitted',usable.length);
const begin=performance.now();
for(const [j,k] of usable.slice(0,Number(bound)).entries()){
  const undo=selectJointFan(s,family,k);
  if(!undo)continue;
  try{
    const rows=p.guide.byWire.map(wire=>({wire,found:false,mm:Infinity,blockers:[]}));
    for(const cid of members)rows[cid]=f.route(cid,null,true);
    const count=members.filter(j=>rows[j].found).length;
    const solved=s.congestion.run(rows,{rounds:count===4?12:0,maxReroutes:count===4?16:0});
    console.log('guide WG',j,cells.variants[k].index,'found',count,'pairs',solved.stats.pairs,
                'guide fan',members.filter(i=>solved.rows[i]?.fan).length,'s',(performance.now()-begin)/1000);
    if(count===4)appendFileSync(out,JSON.stringify({...encodeJoint(s,solved.rows,solved.stats),wgOrdinal:cells.variants[k].index})+'\n');
  }finally{undo();}
}
