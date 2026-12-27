import {pieceLength,reversePath,straight} from './field-launch20.mjs';

const EPS=1e-7;
const diff=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const add=(a,b,t)=>[a[0]+b[0]*t,a[1]+b[1]*t,a[2]+b[2]*t];
const neg=v=>[-v[0],-v[1],-v[2]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const AXES=[[1,0,0],[0,1,0],[0,0,1]];
export const near=(a,b)=>!!a&&!!b&&Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2])<=EPS;

export function pieceAxis(p,end=false){
  if(p.r===undefined){
    const d=diff(p.b,p.a),size=pieceLength(p);
    return d.map(x=>x/size);
  }
  const sign=Math.sign(p.phi);
  return end?p.u.map((x,i)=>sign*(x*Math.cos(p.phi)+p.n[i]*Math.sin(p.phi))):p.u.map(x=>sign*x);
}

export function passageStraight(piece,center,axis,before,after){
  if(piece.r!==undefined||!near(pieceAxis(piece),axis))return false;
  const offset=dot(diff(center,piece.a),axis);
  return offset+EPS>=before&&pieceLength(piece)-offset+EPS>=after&&near(add(piece.a,axis,offset),center);
}

export function terminalFits(piece,port,start){
  return piece.r===undefined&&pieceLength(piece)+EPS>=port.relief&&
    near(start?piece.a:piece.b,port.at)&&near(pieceAxis(piece),start?port.axis:neg(port.axis));
}

export function loopCatalogue(rows){
  const groups=new Map();
  for(const [j,row] of (rows??[]).entries()){
    if(row?.kind!=='catalogue')continue;
    let group=groups.get(row.id);
    if(!group){
      group={id:row.id,owner:row.owner,members:[],variants:Object.freeze(row.variants.map((_,i)=>i))};
      groups.set(row.id,group);
    }
    if(row.owner!==group.owner||row.variants.length!==group.variants.length){
      throw new Error(`inconsistent gland catalogue for ${row.id}`);
    }
    group.members.push(j);
  }
  for(const group of groups.values())Object.freeze(group.members);
  return groups;
}

export function submitLoop(head,nose,fixed,exterior,loop,reversed){
  const pieces=[...head,...nose],entry=fixed[0],last=pieces.at(-1);
  if(last&&(!near(last.b,entry.a)||!near(pieceAxis(last,true),pieceAxis(entry))))return null;
  if(last&&last.r===undefined)pieces[pieces.length-1]=straight(last.a,entry.b);
  else pieces.push(entry);
  const approach=pieces.length-1;
  pieces.push(...fixed.slice(1,-1));
  const payout=pieces.length,moving=fixed.length-2;
  pieces.push(straight(fixed.at(-1).a,exterior[0].b),...exterior.slice(1));
  const index=i=>reversed?pieces.length-1-i:i;
  const translating=Array.from({length:moving},(_,i)=>index(approach+i+1));
  if(reversed)translating.reverse();
  return {pieces:reversed?reversePath(pieces):pieces,loop:{...loop,translating_piece_indices:translating,
    payout_straight_index:index(payout),approach_straight_index:index(approach)}};
}

function nativePiece(field,p){
  return field.fromLocal(-1,p.tag==='line'?{tag:'line',a:p.a_mm,b:p.b_mm}:
    {tag:'arc',center:p.centre_mm,radial:p.radial0,tangent:p.tangent0,radius:p.radius_mm,sweep:p.sweep_rad});
}

function samePiece(a,b){
  return near(a.a,b.a)&&near(a.b,b.b)&&(a.r===undefined?b.r===undefined:
    b.r!==undefined&&Math.abs(a.r-b.r)<=EPS&&Math.abs(a.phi-b.phi)<=EPS&&near(a.n,b.n)&&near(a.u,b.u));
}

function referenceMember(field,j,sidecar){
  const row=field.meta.loop[j],wire=field.w.p.byWire[j],route=sidecar.proofs?.[wire]?.[0];
  const span=route?.spans?.[0],witness=route?.loop_witnesses?.find(w=>w.loop.id===row.id);
  if(route?.conductor_id!==wire||route.spans?.length!==1||witness?.loop.span_index!==0||
     Math.abs(witness.payout_mm-row.payout)>EPS)return null;
  let moving=witness.translating_piece_indices,payout=witness.payout_straight_index;
  if(!moving?.length||moving.some((k,i)=>k!==moving[0]+i))return null;
  const backwards=payout===moving[0]-1;
  const native=span.pieces.map(p=>nativePiece(field,p)),pieces=backwards?reversePath(native):native;
  if(backwards){payout=pieces.length-1-payout;moving=moving.map(i=>pieces.length-1-i).reverse();}
  const approach=pieces[moving[0]-1],outer=pieces[payout];
  if(!approach||!outer||payout!==moving.at(-1)+1||!row.variants.length)return null;
  const axis=field.transform(row.owner,row.variants[0].axis,false),via=field.meta.passes[j][0];
  const center=field.transform(row.owner,via.center),port=field.port(2*j+(row.reverse?0:1));
  if(!near(axis,witness.axis)||!passageStraight(outer,center,axis,via.before,via.after)||
     approach.r!==undefined||!near(pieceAxis(approach),neg(axis)))return null;
  const first=pieces[moving[0]],face=field.transform(row.owner,row.variants[0].entry);
  const entry=add(first.a,axis,dot(diff(face,first.a),axis));
  // The reference nose is never imported. Retain only the portion of the leg
  // from the reserve face to the bends, and the exterior continuation.
  const fixed=[straight(entry,first.a),...pieces.slice(moving[0],payout),straight(outer.a,center)];
  const tail=[straight(center,outer.b),...pieces.slice(payout+1)];
  if(!terminalFits(tail.at(-1),port,false))return null;
  return {axis,entry:{at:entry,axis,relief:0},pieces:fixed,tail,after:port.relief};
}

export function referenceFrame(field,owner){
  return [field.transform(owner,[0,0,0]),...AXES.map(v=>field.transform(owner,v,false))];
}

// Only the selected gland members are imported from the exact sidecar; no
// interior approach or no-loop conductor is replayed. The optional native
// shape is atomic, separate from the frozen catalogue, and reference-only.
export function seedReferenceLoops(field,sidecar,{warmGroupShapes=false}={}){
  const provenance={kind:'native-reference',baseline:sidecar.baseline_sha256,index:sidecar.index};
  for(const group of field.loopGroups.values()){
    const rows=group.members.map(j=>referenceMember(field,j,sidecar));
    if(rows.some(p=>!p))continue;
    group.members.forEach((j,i)=>field.fixedLoopTails.set(j,{pieces:rows[i].tail,after:rows[i].after,provenance}));
    const choice=group.variants.find(k=>group.members.every((j,i)=>{
      const native=rows[i].pieces,meta=field.meta.loop[j];
      const exported=meta.variants[k].pieces;
      return exported.length===native.length&&exported.every((p,h)=>samePiece(field.fromLocal(meta.owner,p),native[h]));
    }));
    if(choice!==undefined){field.loopPicks.set(group.id,choice);continue;}
    if(warmGroupShapes){
      const variant=group.variants.length;
      field.referenceLoopChoices.set(group.id,{variant,provenance,frame:referenceFrame(field,group.owner),
        members:new Map(group.members.map((j,i)=>[j,rows[i]]))});
      field.loopPicks.set(group.id,variant);
    }
  }
}
