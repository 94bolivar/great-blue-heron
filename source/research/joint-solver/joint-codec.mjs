import {pieceChords} from './heron_layout/engine/field-clear20.mjs';
import {barrelRadial} from './heron_layout/engine/joint-occupancy.mjs';
import {directions,pieceLength,reversePath} from './heron_layout/engine/field-launch20.mjs';

// This is the native representation tolerance, not a clearance allowance.
const EPS=1e-8;
const add=(a,b,t=1)=>[a[0]+t*b[0],a[1]+t*b[1],a[2]+t*b[2]];
const sub=(a,b)=>add(a,b,-1);
const neg=a=>[-a[0],-a[1],-a[2]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);
const vector=a=>Array.isArray(a)&&a.length===3&&a.every(Number.isFinite);
const near=(a,b)=>norm(sub(a,b))<=EPS;
const unit=a=>vector(a)&&Math.abs(norm(a)-1)<=EPS;
const normalize=a=>{const n=norm(a);return n>EPS?a.map(x=>x/n):null;};
const proper=b=>Array.isArray(b)&&b.length===3&&b.every(unit)&&Math.abs(dot(b[0],b[1]))<=EPS&&near(cross(b[0],b[1]),b[2]);
const rotate=(c,v)=>[c[0][0]*v[0]+c[1][0]*v[1]+c[2][0]*v[2],
  c[0][1]*v[0]+c[1][1]*v[1]+c[2][1]*v[2],c[0][2]*v[0]+c[1][2]*v[1]+c[2][2]*v[2]];
const identifier=s=>typeof s==='string'&&s.length>0;
const selection=s=>Array.isArray(s)&&s.length===3&&identifier(s[0])&&identifier(s[1])&&Number.isSafeInteger(s[2])&&s[2]>=0;
const sameSelection=(a,b)=>selection(a)&&selection(b)&&a.every((v,k)=>v===b[k]);
const ref=(instance_id,[terminal_id,option_id,slot])=>({instance_id,terminal_id,option_id,slot});
const sameRef=(a,b)=>!!a&&a.instance_id===b.instance_id&&a.terminal_id===b.terminal_id&&a.option_id===b.option_id&&a.slot===b.slot;
const placementOf=solver=>solver.jointPlacement??solver.placement();

class Unbound extends Error {}
function need(ok,reason){if(!ok)throw new Unbound(reason);}

function ends(solver,placement,j){
  const {p,w,field}=solver;
  return [2*j,2*j+1].map(k=>{
    const s=placement.assignments[p.ids[k]],owner=p.part[p.landOwner[k]];
    const pick=s&&[s.terminal_id,s.exit_option_id,s.slot];
    need(identifier(owner)&&sameSelection(pick,p.options[k]?.[w.assign[k]]?.[0]),`landing ${p.ids[k]} is not bound to the placement`);
    return {...field.port(k),ref:ref(owner,pick)};
  });
}

function piece(p,i){
  need(vector(p?.a)&&vector(p.b),`piece ${i} has no finite endpoints`);
  const {a,b,n,u,r,phi}=p;
  if(r===undefined){
    need(n===undefined&&u===undefined&&phi===undefined&&norm(sub(b,a))>EPS,`piece ${i} is not a positive line`);
    return {a,b};
  }
  need(Number.isFinite(r)&&r>0&&Number.isFinite(phi)&&phi!==0&&Number.isFinite(r*phi)&&
    unit(n)&&unit(u)&&Math.abs(dot(n,u))<=EPS,`piece ${i} has invalid arc parameters`);
  const sweep=Math.abs(phi),quarter=Math.PI/2;
  // Tangent construction may round a mathematical quarter turn upward.
  // Snap only when the reconstructed endpoint moves well under the join tolerance.
  const angle=sweep>quarter&&(sweep-quarter)*Math.max(1,r)<=EPS*.25?quarter:sweep;
  const curve={a,b,n,u:phi<0?neg(u):u,r,phi:angle};
  // Use the same circle reconstruction as the guided reader.
  const at=add(a,n,r*(1-Math.cos(curve.phi)));
  need(near(add(at,curve.u,r*Math.sin(curve.phi)),b),`piece ${i} arc does not reach its endpoint`);
  return curve;
}

function nativePiece(field,p,i){
  need(p?.tag==='line'||p?.tag==='arc',`native piece ${i} is not a line or arc`);
  if(p.tag==='line')return piece({a:p.a_mm,b:p.b_mm},i);
  need(vector(p.centre_mm)&&unit(p.radial0)&&unit(p.tangent0)&&p.radius_mm>0&&p.sweep_rad>0,
    `native piece ${i} has invalid arc parameters`);
  return piece(field.fromLocal(-1,{tag:'arc',center:p.centre_mm,radial:p.radial0,tangent:p.tangent0,
    radius:p.radius_mm,sweep:p.sweep_rad}),i);
}

const lineAxis=p=>p.r===undefined?normalize(sub(p.b,p.a)):null;
function facing(p,d){const a=lineAxis(p);return a!==null&&near(a,d);}
function traversal(pieces,ports){
  const first=pieces[0],last=pieces.at(-1);
  return [0,1].filter(j=>near(first.a,ports[j].at)&&near(last.b,ports[j^1].at)&&
    facing(first,ports[j].axis)&&facing(last,neg(ports[j^1].axis)));
}
function joins(pieces,split=-1){
  for(let i=1;i<pieces.length;i++)if(i!==split)need(near(pieces[i-1].b,pieces[i].a),`pieces are disconnected before index ${i}`);
}

function mould(solver,j,site,factory){
  const c=(solver.field.meta.splices[j]??[]).find(q=>q.id===site.part&&q.factory===factory&&
    sameSelection(q.near,site.nearTerminal)&&sameSelection(q.far,site.farTerminal));
  need(c,'splice is not bound to an exported mould and its selected terminals');
  need(proper(c.basis)&&vector(c.origin)&&vector(c.nearOffset)&&vector(c.farOffset),'splice mould has no native frame');
  return c;
}

function splicePose(cid,c,site,exitAxis){
  const id=`splice:${cid}`;
  need(vector(site.near)&&vector(site.far)&&unit(exitAxis),'splice has invalid endpoints or barrel axis');
  const nativeBasis=site.basis,nativeOrigin=site.origin_mm;
  if(nativeBasis!=null||nativeOrigin!=null)need(proper(nativeBasis)&&vector(nativeOrigin),'splice has an invalid saved native pose');
  const savedAxis=nativeBasis&&rotate(nativeBasis,c.basis[0]);
  const heading=Number.isInteger(site.heading)?directions[site.heading]:undefined;
  if(site.heading!=null)need(heading&&near(heading,exitAxis),'splice heading disagrees with the wire exits');
  if(savedAxis)need(near(savedAxis,exitAxis),'splice barrel axis disagrees with its native pose');
  const axis=site.axis??savedAxis??heading??exitAxis;
  need(unit(axis)&&near(axis,exitAxis),'splice axis disagrees with the wire exits');
  const savedRoll=nativeBasis&&rotate(nativeBasis,c.basis[2]);
  const roll=site.rollAxis??savedRoll??barrelRadial(axis);
  need(unit(roll)&&Math.abs(dot(axis,roll))<=EPS,'splice radial axis disagrees with the barrel');
  if(savedRoll)need(near(savedRoll,roll),'splice radial axis disagrees with its saved native frame');

  const frame=[axis,cross(roll,axis),roll];
  // B is the exported barrel frame inside the part. Its inverse is its
  // transpose; c.origin is the barrel-frame origin, not the part origin.
  const projected=[0,1,2].map(k=>rotate(frame,[c.basis[0][k],c.basis[1][k],c.basis[2][k]]));
  const origin=sub(sub(site.near,rotate(frame,c.nearOffset)),rotate(projected,c.origin));
  need(proper(projected),'splice produces an invalid part basis');
  if(nativeBasis)need(projected.every((q,k)=>near(q,nativeBasis[k]))&&near(origin,nativeOrigin),'splice mould transform disagrees with its native pose');
  const basis=nativeBasis??projected,origin_mm=nativeOrigin??origin;
  const at=offset=>add(origin_mm,rotate(basis,add(c.origin,rotate(c.basis,offset))));
  need(near(at(c.nearOffset),site.near)&&near(at(c.farOffset),site.far),'splice mould does not map both wire exits');
  return {id,conductor_id:cid,part_id:c.id,origin_mm,basis,near:site.near,far:site.far,
    nearTerminal:ref(id,c.near),farTerminal:ref(id,c.far),axis,rollAxis:roll};
}

function spliceSplit(pieces,site){
  need(vector(site.near)&&vector(site.far),'splice has no finite wire exits');
  let split=-1;
  for(let i=1;i<pieces.length;i++){
    if(!near(pieces[i-1].b,site.near)||!near(pieces[i].a,site.far))continue;
    need(split<0,'splice split is ambiguous');
    split=i;
  }
  need(split>0,'splice does not join the submitted spans');
  const axis=lineAxis(pieces[split-1]);
  need(axis&&facing(pieces[split],axis),'splice wire exits have incompatible axes');
  return {split,axis};
}

function guidedLoop(meta,witness,pieces,flipped){
  if(!meta||meta.kind==='none'){
    need(!witness,'wire has an unscheduled loop witness');
    return null;
  }
  need(witness?.id===meta.id,'wire is missing its scheduled loop witness');
  const {id,translating_piece_indices:group,payout_straight_index:payout}=witness;
  need(Array.isArray(group)&&group.length===3&&group.every(Number.isInteger)&&Number.isInteger(payout),
    'loop has invalid submitted piece indices');
  const [a,b,c]=group;
  need(a>0&&b===a+1&&c===a+2&&c+1<pieces.length&&payout===(flipped?a-1:c+1)&&
    pieces[a].r!==undefined&&pieces[c].r!==undefined&&[a-1,b,c+1].every(i=>pieces[i].r===undefined),
    'loop indices do not name the folded leg and payout straight');
  return {id,translating_piece_indices:group,payout_straight_index:payout};
}

export function encodeJoint(solver,rows,stats){
  const placement=placementOf(solver),routes={},issues=[];
  for(const [j,wire] of solver.p.byWire.entries()){
    const row=rows[j];
    try{
      need(row?.found&&Array.isArray(row.pieces)&&row.pieces.length,'no complete route');
      need(row.wire===wire,'row does not match its schedule index');
      const ports=ends(solver,placement,j),path=row.pieces.map(piece);
      const side=traversal(path,ports);
      need(side.length===1,'route endpoints do not bind the selected placement terminals');
      let [start]=side,pieces=path,splice=null,loop=null;
      const meta=solver.field.meta.loop[j];
      if(row.site){
        need(!row.loop&&(!meta||meta.kind==='none'),'a splice cannot carry a service loop');
        const size=solver.field.sizes(j),factory=size.s-2*j,reversed=start!==factory;
        need(size.canSplice&&(factory===0||factory===1),'splice has no selected factory lead');
        if(reversed){pieces=reversePath(path);start=factory;}
        const c=mould(solver,j,row.site,factory),{split,axis}=spliceSplit(pieces,row.site);
        joins(pieces,split);
        if(row.pieceRadii)checkRadii(row.pieceRadii,pieces.length,size,split,reversed);
        splice={...splicePose(wire,c,row.site,axis),split};
      }else{
        need(!row.splices,'wire lacks hardware for its reported splice');
        joins(pieces);
        if(row.pieceRadii)checkRadii(row.pieceRadii,pieces.length,solver.field.sizes(j),pieces.length,false);
        loop=guidedLoop(meta,row.loop,pieces,(start===1)!==Boolean(meta?.reverse));
      }
      Object.defineProperty(routes,wire,{value:{start:ports[start].ref,end:ports[start^1].ref,pieces,splice,loop},enumerable:true});
    }catch(error){
      if(!(error instanceof Unbound))throw error;
      issues.push({wire,reason:error.message});
    }
  }
  return {schema:'guided-joint/1',placement,routes,issues,stats};
}

function checkRadii(radii,n,size,split,reversed){
  need(radii.length===n,'piece radii do not cover the submitted path');
  for(let i=0;i<n;i++){
    const radius=(i<split?size.stock:size.extension).tube;
    need(Math.abs(radii[reversed?n-1-i:i]-radius)<=EPS,`piece ${i} radius disagrees with its stock profile`);
  }
}

function routeBox(trace,r){
  const box=[Infinity,Infinity,Infinity,-Infinity,-Infinity,-Infinity];
  for(let i=0;i<trace.length;i+=7)for(let k=0;k<3;k++){
    const width=r+trace[i+6];
    box[k]=Math.min(box[k],trace[i+k]-width,trace[i+3+k]-width);
    box[3+k]=Math.max(box[3+k],trace[i+k]+width,trace[i+3+k]+width);
  }
  return box;
}

function nativeVariant(field,j,meta,loop,pieces){
  const variant=field.loopPicks.get(meta.id),reference=field.referenceLoopChoices.get(meta.id);
  const shape=reference&&variant===reference.variant?reference.members.get(j)?.pieces:
    meta.variants[variant]?.pieces.map(p=>field.fromLocal(meta.owner,p));
  if(!shape||shape.length!==5)return undefined;
  const i=loop.translating_piece_indices[0],group=pieces.slice(i,i+3);
  const ordered=meta.reverse?reversePath(group):group;
  return ordered.every((p,k)=>{
    const q=shape[k+1];
    return near(p.a,q.a)&&near(p.b,q.b)&&(p.r===undefined?q.r===undefined:
      Math.abs(p.r-q.r)<=EPS&&Math.abs(p.phi-q.phi)<=EPS&&near(p.n,q.n)&&near(p.u,q.u));
  })?variant:undefined;
}

function decodeSeed(solver,placement,j,wire,[route,hardware],provenance){
  const {field}=solver,meta=field.meta.loop[j],ports=ends(solver,placement,j),size=field.sizes(j);
  const spans=route?.spans;
  need(route?.conductor_id===wire&&Array.isArray(spans)&&spans.length===(hardware?2:1)&&
    spans.every(s=>Array.isArray(s.pieces)&&s.pieces.length),'native proof has wrong conductor or span count');
  const first=spans[0],last=spans.at(-1);
  const side=ports.findIndex((p,k)=>sameRef(first.a,p.ref)&&sameRef(last.b,ports[k^1].ref));
  need(side>=0,'native terminal refs do not match the selected placement');
  let pieces=spans.flatMap(span=>span.pieces.map((p,i)=>nativePiece(field,p,i)));
  need(traversal(pieces,ports).includes(side),'native shape does not reach the selected terminals');
  const witnesses=route.loop_witnesses;
  need(Array.isArray(witnesses)&&Array.isArray(route.splice_ids),'native route is missing its witness metadata');
  let site,loop,pieceRadii,extra=0;
  if(hardware){
    const id=`splice:${wire}`,factory=size.s-2*j;
    need(size.canSplice&&(factory===0||factory===1)&&route.splice_ids.length===1&&route.splice_ids[0]===id&&
      hardware.id===id&&hardware.conductor_id===wire&&identifier(hardware.part_id)&&!witnesses.length&&
      (!meta||meta.kind==='none'),'native splice owner, stock, or loop does not bind');
    const forward=side===factory,stock=spans[forward?0:1],extension=spans[forward?1:0];
    const nearRef=forward?stock.b:stock.a,farRef=forward?extension.a:extension.b;
    if(!forward)pieces=reversePath(pieces);
    const split=stock.pieces.length;
    site={part:hardware.part_id,near:pieces[split-1].b,far:pieces[split].a,
      nearTerminal:[nearRef?.terminal_id,nearRef?.option_id,nearRef?.slot],
      farTerminal:[farRef?.terminal_id,farRef?.option_id,farRef?.slot],basis:hardware.basis,origin_mm:hardware.origin_mm};
    const c=mould(solver,j,site,factory);
    need(sameRef(nearRef,ref(id,c.near))&&sameRef(farRef,ref(id,c.far))&&
      stock.profile_id===c.nearProfile&&extension.profile_id===c.farProfile&&vector(site.origin_mm)&&proper(site.basis),
      'native splice terminals, profiles, or pose do not bind');
    site.axis=rotate(site.basis,c.basis[0]);
    site.rollAxis=rotate(site.basis,c.basis[2]);
    const seam=spliceSplit(pieces,site);
    need(seam.split===split,'native splice split disagrees with its spans');
    splicePose(wire,c,site,seam.axis);
    joins(pieces,split);
    pieceRadii=new Float64Array(pieces.length).fill(size.stock.tube,0,split).fill(size.extension.tube,split);
    extra=norm(sub(site.far,site.near));
  }else{
    need(size.direct&&!route.splice_ids.length&&witnesses.length<2,'native direct route has unsupported stock or witnesses');
    if(side)pieces=reversePath(pieces);
    joins(pieces);
    const witness=witnesses[0];
    if(witness){
      need(witness.loop?.span_index===0&&meta?.id===witness.loop.id&&Number.isFinite(witness.payout_mm)&&
        Math.abs(witness.payout_mm-meta.payout)<=EPS&&unit(witness.axis)&&Array.isArray(witness.translating_piece_indices),
        'native loop witness does not bind the scheduled loop');
      const passage=field.meta.passes[j][0];
      need(passage&&near(witness.axis,field.transform(meta.owner,passage.axis,false)),
        'native loop withdrawal axis disagrees with the placed gland');
      const indices=witness.translating_piece_indices,payout=witness.payout_straight_index;
      const index=k=>side?pieces.length-1-k:k;
      loop={id:meta.id,owner:meta.owner,axis:witness.axis,payout:witness.payout_mm,
        translating_piece_indices:side?indices.map(index).reverse():indices,
        payout_straight_index:index(payout),provenance,nativeWitness:witness};
      guidedLoop(meta,loop,pieces,meta.reverse);
      loop.approach_straight_index=meta.reverse?loop.translating_piece_indices.at(-1)+1:loop.translating_piece_indices[0]-1;
      loop.variant=nativeVariant(field,j,meta,loop,pieces);
    }else guidedLoop(meta,null,pieces,false);
  }
  const trace=pieceChords(pieces),mm=pieces.reduce((n,p)=>n+pieceLength(p),extra),battery=field.meta.batteryUnfused?.wire;
  return {wire,found:true,mm,pieces,site,pieceRadii,loop,splices:hardware?1:0,trace,
    box:routeBox(trace,hardware?Math.max(size.stock.tube,size.extension.tube):size.stock.tube),
    blockers:[],missingWeight:0,provenance,fixed:j===battery?provenance:undefined};
}

export function decodeGuidedDraft(solver,draft){
  const placement=placementOf(solver),f=solver.field;
  need(draft?.schema==='guided-joint/1'&&JSON.stringify(draft.placement)===JSON.stringify(placement),
    'guided draft placement differs from the resumed placement');
  for(const [id,k] of draft.loop_picks??[])f.loopPicks.set(id,k);
  const groups=new Map();
  const out=solver.p.byWire.map((wire,j)=>{
    const raw=draft.routes?.[wire],meta=f.meta.loop[j],size=f.sizes(j),ports=ends(solver,placement,j);
    if(!raw)return undefined;
    const source=ports.findIndex((p,k)=>sameRef(p.ref,raw.start)&&sameRef(ports[k^1].ref,raw.end));
    let pieces=raw.pieces.map(piece);
    need(source>=0&&traversal(pieces,ports).includes(source),`${wire}: resumed endpoints do not bind`);
    let site,loop,pieceRadii,extra=0;
    if(raw.splice){
      const h=raw.splice,factory=size.s-2*j;
      need(factory===source&&size.canSplice,`${wire}: resumed splice is not factory-first`);
      site={part:h.part_id,near:h.near,far:h.far,axis:h.axis,rollAxis:h.rollAxis,basis:h.basis,origin_mm:h.origin_mm,
        nearTerminal:[h.nearTerminal?.terminal_id,h.nearTerminal?.option_id,h.nearTerminal?.slot],
        farTerminal:[h.farTerminal?.terminal_id,h.farTerminal?.option_id,h.farTerminal?.slot]};
      const c=mould(solver,j,site,factory),seam=spliceSplit(pieces,site);
      need(h.split===seam.split,`${wire}: resumed splice index differs from the geometric split`);
      splicePose(wire,c,site,seam.axis);
      joins(pieces,seam.split);
      extra=norm(sub(site.far,site.near));
      pieceRadii=new Float64Array(pieces.length).fill(size.stock.tube,0,seam.split).fill(size.extension.tube,seam.split);
    }else{
      if(source)pieces=reversePath(pieces);
      joins(pieces);
      if(raw.loop){
        const w=raw.loop,k=i=>source?pieces.length-1-i:i;
        need(meta?.id===w.id&&Array.isArray(w.translating_piece_indices),`${wire}: resumed loop is not scheduled`);
        const indices=w.translating_piece_indices.map(k),axis=f.transform(meta.owner,f.meta.passes[j][0].axis,false);
        if(source)indices.reverse();
        loop={id:meta.id,owner:meta.owner,axis,payout:meta.payout,translating_piece_indices:indices,
          payout_straight_index:k(w.payout_straight_index),
          approach_straight_index:meta.reverse?indices.at(-1)+1:indices[0]-1};
        guidedLoop(meta,loop,pieces,meta.reverse);
        let members=groups.get(meta.id);
        if(!members){members=[];groups.set(meta.id,members);}
        members.push({j,meta,loop,pieces});
      }else guidedLoop(meta,null,pieces,false);
    }
    const trace=pieceChords(pieces),mm=pieces.reduce((n,p)=>n+pieceLength(p),extra);
    return {wire,found:true,mm,pieces,trace,splices:site?1:0,site,loop,pieceRadii,blockers:[],missingWeight:0,
      box:routeBox(trace,site?Math.max(size.stock.tube,size.extension.tube):size.stock.tube)};
  });
  for(const [id,members] of groups){
    const previous=f.loopPicks.get(id),unit=f.loopUnits().find(q=>q.id===id);
    const options=[previous,...(unit?.variants??[])].filter(k=>k!==undefined);
    const k=options.find(k=>{
      f.loopPicks.set(id,k);
      return members.every(q=>nativeVariant(f,q.j,q.meta,q.loop,q.pieces)===k);
    });
    need(k!==undefined,`${id}: resumed members do not share a single frozen loop shape`);
    for(const q of members)q.loop.variant=k;
  }
  return out;
}

export function decodeNativeSeeds(solver,proofMap,{onlyFixed=true}={}){
  const placement=placementOf(solver),proofs=proofMap?.proofs??proofMap;
  const battery=solver.field.meta.batteryUnfused?.wire;
  return solver.p.byWire.map((wire,j)=>{
    if(onlyFixed&&j!==battery)return undefined;
    const pair=proofs instanceof Map?proofs.get(wire):Object.hasOwn(proofs??{},wire)?proofs[wire]:undefined;
    if(pair==null)return undefined;
    const provenance={kind:'native-reference',status:'independently-certified',
      baseline:proofMap?.baseline_sha256,index:proofMap?.index};
    try{
      need(Array.isArray(pair)&&pair.length===2,'expected an independent route and optional splice pose');
      if(j===battery)need(pair[1]===null,'fixed battery route cannot have a splice');
      return decodeSeed(solver,placement,j,wire,pair,provenance);
    }catch(error){
      if(!(error instanceof Unbound))throw error;
      throw new Error(`${wire}: ${error.message}`);
    }
  });
}
