import {pieceLength,straight} from './field-launch20.mjs';
import {pieceChords,spanGap} from './field-clear20.mjs';

const EPS=1e-7,{hypot}=Math;
const add=(a,b,d=1)=>[a[0]+b[0]*d,a[1]+b[1]*d,a[2]+b[2]*d];
const sub=(a,b)=>add(a,b,-1);
const norm=a=>hypot(...a);
const same=(a,b)=>a.every((x,i)=>x===b[i]);

// Move the barrel without re-laying the rest of the route. Translation
// consumes real factory stock and preserves the two crimp exit straights.
export function* jointCrimpMoves(field,row,j,{limit=10}={}){
  if(!row?.site)return;
  const current=row.site,size=field.sizes(j),w=field.w,pieces=row.pieces;
  const c=field.meta.splices[j].find(q=>q.id===current.part&&same(q.near,current.nearTerminal)&&same(q.far,current.farTerminal));
  if(!c)return;
  const split=pieces.findIndex((p,k)=>k>0&&norm(sub(p.a,current.far))<EPS&&norm(sub(pieces[k-1].b,current.near))<EPS);
  if(split<1||pieces[split-1].r!==undefined||pieces[split].r!==undefined)return;
  const displacement=sub(current.far,current.near),axis=displacement.map(x=>x/norm(displacement));
  const before=pieceLength(pieces[split-1]),after=pieceLength(pieces[split]);
  const used=pieces.slice(0,split).reduce((n,p)=>n+pieceLength(p),0),stock=w.cap[size.s]-w.stock[size.s]-c.onStock-(field.meta.spliceAllowance?.[j]??0);
  const ends=[field.port(size.s),field.port(size.s^1)];
  let emitted=0;
  for(const station of [3,-3,6,-6,10,-10,15,-15,22,-22]){
    if(before+station<c.before-EPS||after-station<c.after-EPS||used+station>stock+EPS)continue;
    const near=add(current.near,axis,station),far=add(current.far,axis,station);
    const a=straight(pieces[split-1].a,near),b=straight(far,pieces[split].b);
    const clear=field.clear,ignore=clear.ignoreFans,pc=clear.jointSpliceCost,block=clear.jointBlock;
    clear.ignoreFans=true;clear.jointSpliceCost=null;clear.jointBlock=null;
    let fits;
    try{fits=clear.spliceSpace(j,near,axis,c)&&field.graph.terminalCheck(j,size.stock.tube,[a],split===1?ends[0]:{},{})&&
          field.graph.terminalCheck(j,size.extension.tube,[b],{},split===pieces.length-1?ends[1]:{});}
    finally{clear.ignoreFans=ignore;clear.jointSpliceCost=pc;clear.jointBlock=block;}
    if(!fits)continue;
    const path=pieces.slice();path[split-1]=a;path[split]=b;
    if(!spanGap(path.slice(0,split),path.slice(split),size.stock.tube+size.extension.tube+field.meta.gap))continue;
    const site={part:current.part,near,far,axis,rollAxis:current.rollAxis,nearTerminal:current.nearTerminal,farTerminal:current.farTerminal};
    yield {...row,pieces:path,trace:pieceChords(path),site,score:undefined};
    if(++emitted>=limit)return;
  }
}
