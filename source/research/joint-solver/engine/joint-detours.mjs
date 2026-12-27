import {directPaths,pieceLength,straight} from './field-launch20.mjs';
import {pieceChords} from './field-clear20.mjs';
import {jointPieceRadii} from './joint-occupancy.mjs';

const EPS=1e-7, {hypot,sqrt,max,min}=Math;
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const add=(a,b,t=1)=>a.map((x,k)=>x+b[k]*t);
const sub=(a,b)=>a.map((x,k)=>x-b[k]);
const norm=a=>hypot(...a);
const unit=a=>a.map(x=>x/norm(a));
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const world=[[1,0,0],[0,1,0],[0,0,1]];
const near=(a,b)=>norm(sub(a,b))<=EPS;

function extensionFrom(pieces,site){
  for(let k=1;k<pieces.length;k++){
    const a=pieces[k-1].b,b=pieces[k].a;
    if(near(a,site.near)&&near(b,site.far))return [k,pieces.length];
    if(near(a,site.far)&&near(b,site.near))return [0,k];
  }
  return [0,0];
}

// Keep real terminal reliefs, stocked prefixes and translating loop pieces
// unchanged. Only a clear, exact tangent replacement of an internal straight
// joins the bank; the lattice and Python still judge all resulting contacts.
export function* jointDetours(field,row,j,hotspot,{limit=5}={}){
  if(!row?.found||row.loop||!hotspot?.length)return;
  const {pieces,site}=row,size=field.sizes(j),w=field.w,radii=jointPieceRadii(row,size);
  const [lo,hi]=site?extensionFrom(pieces,site):[0,pieces.length];
  const bend=(site?size.extension.bend:size.stock.bend)+1e-6;
  const budget=!site&&size.s>=0?w.cap[size.s]-w.stock[size.a]-w.stock[size.b]-(field.meta.stockAllowance?.[j]??0):Infinity;
  const lengths=pieces.map(pieceLength),proposals=[];
  for(let k=max(1,lo);k<min(hi,pieces.length-1);k++){
    const p=pieces[k],len=lengths[k];
    if(p.r!==undefined||len<22)continue;
    const u=unit(sub(p.b,p.a));
    for(const q of hotspot){
      const station=dot(sub(q,p.a),u),dist=norm(sub(q,add(p.a,u,station)));
      if(station>6&&station<len-6&&dist<16)proposals.push({p,k,u,station,dist,len});
    }
  }
  proposals.sort((a,b)=>a.dist-b.dist||b.len-a.len||a.k-b.k);
  let made=0;const done=new Set();
  for(const {p,k,u,station,len} of proposals){
    if(done.has(k))continue;
    done.add(k);
    const r=radii[k],basis=world.slice().sort((a,b)=>Math.abs(dot(a,u))-Math.abs(dot(b,u)))[0];
    const x=unit(add(basis,u,-dot(basis,u))),y=cross(u,x),reverse=u.map(v=>-v);
    for(const height of [4,8,12]){
      const run=2*sqrt(max(0,bend*height-height*height*.25))+.002;
      if(station<run+2||len-station<run+2)continue;
      const first=add(p.a,u,station-run-1),last=add(p.a,u,station+run+1);
      for(const n of [x,y,x.map(v=>-v),y.map(v=>-v)]){
        const a=add(add(first,u,run),n,height),b=add(add(last,u,-run),n,height);
        const port=(at,axis)=>({at,axis,relief:.001});
        const head=directPaths(port(first,u),port(a,reverse),bend,field.meta.turn)[0];
        const tail=directPaths(port(b,u),port(last,reverse),bend,field.meta.turn)[0];
        if(!head||!tail)continue;
        const middle=[...head,straight(a,b),...tail];
        const mm=row.mm+middle.reduce((s,q)=>s+pieceLength(q),0)-norm(sub(last,first));
        if(mm>budget+EPS)continue;
        const old=field.clear.ignoreFans;
        field.clear.ignoreFans=true;
        let clear;
        try{clear=field.clear.run(j,r,pieceChords(middle));}finally{field.clear.ignoreFans=old;}
        if(!clear)continue;
        const replacement=[straight(p.a,first),...middle,straight(last,p.b)],out=[...pieces.slice(0,k),...replacement,...pieces.slice(k+1)];
        const pieceRadii=new Float64Array(out.length);
        pieceRadii.set(radii.subarray(0,k),0);pieceRadii.fill(r,k,k+replacement.length);
        pieceRadii.set(radii.subarray(k+1),k+replacement.length);
        yield {...row,mm,pieces:out,pieceRadii,trace:pieceChords(out),score:undefined};
        if(++made>=limit)return;
      }
    }
  }
}
