import {filletPoints,pieceLength} from './field-launch20.mjs';
import {pieceChords,spanGap} from './field-clear20.mjs';
import {jointPieceRadii} from './joint-occupancy.mjs';
import {pieceAxis} from './joint-loops.mjs';

const {abs,hypot,min,max,tan}=Math,EPS=1e-7;
const axes=[[1,0,0],[0,1,0],[0,0,1]];
const add=(a,b,t=1)=>[a[0]+b[0]*t,a[1]+b[1]*t,a[2]+b[2]*t];
const sub=(a,b)=>add(a,b,-1);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const distance=(a,b)=>hypot(...sub(a,b));
const norm=a=>hypot(...a);
const sum=pieces=>pieces.reduce((n,p)=>n+pieceLength(p),0);
const near=(a,b)=>distance(a,b)<EPS;

function splitAt(pieces,site){
  if(!site)return -1;
  return pieces.findIndex((p,i)=>i>0&&near(p.a,site.far)&&near(pieces[i-1].b,site.near));
}

// Take a tangent window of up to three existing corners. Both ends of its
// replacement have their original tangent, so no other route pieces move.
export function* repairCurves(field,row,j,hotspots,{limit=9}={}){
  if(!row?.found||row.loop||field.segments[j].length||!hotspots?.length)return;
  const size=field.sizes(j),w=field.w,old=row.pieces,radii=jointPieceRadii(row,size),split=splitAt(old,row.site);
  if(row.site&&split<=0)return;
  const limits=row.site?[[split,old.length,size.extension,Infinity]]:[[0,old.length,size.stock,size.s<0?Infinity:
    w.cap[size.s]-w.stock[size.a]-w.stock[size.b]-(field.meta.stockAllowance?.[j]??0)]];
  let made=0;
  for(const [begin,end,profile,stock] of limits){
    const turns=[];
    for(let i=begin;i<end;i++){
      const p=old[i];if(p.r===undefined)continue;
      const point=add(p.a,p.u,p.r*tan(abs(p.phi)/2)),middle=add(add(p.a,p.u,p.r*Math.sin(p.phi*.5)),p.n,p.r*(1-Math.cos(p.phi*.5)));
      const gap=min(...hotspots.map(h=>min(distance(h,p.a),distance(h,p.b),distance(h,middle))));
      turns.push({i,point,gap});
    }
    const ranked=turns.map((q,k)=>({...q,k})).filter(q=>q.gap<=30).sort((a,b)=>a.gap-b.gap||a.i-b.i);
    for(const {k,point} of ranked.slice(0,4)){
      const lo=max(0,k-1),hi=min(turns.length-1,k+1),a=lo>0?turns[lo-1].i+1:begin,b=hi+1<turns.length?turns[hi+1].i:end;
      const head=old[a],tail=old[b-1];
      if(head.r!==undefined||tail.r!==undefined||b-a<3)continue;
      const from=head.a,to=tail.b,u=pieceAxis(head),v=pieceAxis(tail,true).map(x=>-x);
      const left=field.port(near(from,field.port(size.a).at)?size.a:size.b);
      const right=field.port(near(to,field.port(size.a).at)?size.a:size.b);
      const first=near(from,left.at)?left:{at:from,axis:u,relief:.002};
      const last=near(to,right.at)?right:{at:to,axis:v,relief:.002};
      if(row.site&&a===split){
        const c=field.meta.splices[j].find(q=>q.id===row.site.part);
        first.relief=c?.after??first.relief;
      }
      const pts=[from,...turns.slice(lo,hi+1).map(q=>q.point),to],index=k-lo+1;
      const r=profile.bend+1e-6,oldLength=sum(old.slice(a,b));
      const raw=index===1?[u]:index===pts.length-2?[v]:axes;
      if(index===1&&index===pts.length-2)continue;
      const nearby=hotspots.reduce((best,q)=>distance(best,point)<=distance(q,point)?best:q);
      const direction=sub(point,nearby),priority=raw.flatMap(axis=>[axis,axis.map(x=>-x)]).sort((a,b)=>dot(direction,b)-dot(direction,a));
      for(const delta of [3,6,9,14])for(const axis of priority){
        pts[index]=add(point,axis,delta);
        const middle=filletPoints(pts,first,last,r,field.meta.turn);
        if(!middle)continue;
        const mm=row.mm+sum(middle)-oldLength;
        if(mm>stock+EPS)continue;
        const clear=field.clear,ignore=clear.ignoreFans;
        clear.ignoreFans=true;
        let permitted;
        try{permitted=field.graph.terminalCheck(j,profile.tube,middle,first,last);}
        finally{clear.ignoreFans=ignore;}
        if(!permitted)continue;
        const pieces=[...old.slice(0,a),...middle,...old.slice(b)];
        if(row.site&&!spanGap(pieces.slice(0,split),pieces.slice(split),size.stock.tube+size.extension.tube+field.meta.gap))continue;
        if(!field.clear.continuationGap(pieces,a,pieces.length-a-middle.length,profile.tube))continue;
        const pieceRadii=new Float64Array(pieces.length);
        pieceRadii.set(radii.subarray(0,a));pieceRadii.fill(profile.tube,a,a+middle.length);pieceRadii.set(radii.subarray(b),a+middle.length);
        yield {...row,pieces,pieceRadii,mm,trace:pieceChords(pieces),score:undefined};
        if(++made>=limit)return;
      }
    }
  }
}
