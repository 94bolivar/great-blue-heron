import {createHash} from 'node:crypto';
import {readFileSync,renameSync,writeFileSync} from 'node:fs';
import {basename,dirname,isAbsolute,relative,resolve} from 'node:path';
import {fileURLToPath} from 'node:url';
import {parseArgs} from 'node:util';
import {decodeGuidedDraft,encodeJoint} from './joint-codec.mjs';
import {restorePlacement} from './restore-placement.mjs';

const root=dirname(fileURLToPath(import.meta.url));
const {values,positionals}=parseArgs({allowPositionals:true,options:{
  seed:{type:'string',default:'330701'},moves:{type:'string',default:'30000'},out:{type:'string',default:'cold-mix.json'},
}});
const [template,...paths]=positionals;
const seed=Number(values.seed),moves=Number(values.moves),job=resolve(root,values.out),where=relative(root,job);
if(!template||paths.length<2||paths.length>24||!Number.isSafeInteger(seed)||seed<0||seed>0xffffffff||
   !Number.isSafeInteger(moves)||moves<18||moves>100000||!where||where.startsWith('..')||isAbsolute(where)||!job.endsWith('.json')){
  throw new Error('usage: joint-mix.mjs TEMPLATE DRAFT DRAFT [...] --out FILE [--seed N] [--moves N]');
}
const read=path=>{
  const bytes=readFileSync(path);
  return [JSON.parse(bytes),createHash('sha256').update(bytes).digest('hex')];
};
const [problem,template_sha256]=read(template),inputs=paths.map(path=>read(path)),base=inputs[0][0];
const solver=restorePlacement(problem,base.placement),field=solver.field;
solver.jointPlacement=base.placement;
const placement=JSON.stringify(base.placement),banks=[];
for(const [draft] of inputs){
  if(draft.provenance?.mode!=='fresh-field'||draft.provenance.native_input_sha256!==null||
     JSON.stringify(draft.placement)!==placement){
    throw new Error('route ensemble requires sidecar-free cold drafts for an identical placement');
  }
  field.loopPicks.clear();
  const rows=decodeGuidedDraft(solver,draft);
  banks.push({rows,picks:new Map(field.loopPicks)});
}
const locked=[field.meta.batteryUnfused.wire];
const result=solver.congestion.mix(banks,{fixed:locked,seed,moves});
field.loopPicks.clear();for(const [id,k] of result.picks)field.loopPicks.set(id,k);
const witness=encodeJoint(solver,result.rows,result.stats),provenance={
  source_sha256:base.provenance.source_sha256,template_sha256,mode:'fresh-field',native_input_sha256:null,
  action:'cold-route-ensemble',seed,moves,inputs:inputs.map(([,digest],j)=>[basename(paths[j]),digest]),
};
const tmp=`${job}.tmp`;
writeFileSync(tmp,JSON.stringify({...witness,provenance,loop_picks:[...field.loopPicks],fan_hints:base.fan_hints??[]})+'\n');renameSync(tmp,job);
console.log(JSON.stringify({file:job,encoded:Object.keys(witness.routes).length,...result.stats,issues:witness.issues}));
