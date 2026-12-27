import {pieceChords,spanGap} from './field-clear20.mjs';
import {pieceLength,straight} from './field-launch20.mjs';
import {jointPieceRadii} from './joint-occupancy.mjs';
import {pieceAxis} from './joint-loops.mjs';

const EPS=1e-7,{min,max,hypot}=Math;
const add=(a,b,t)=>[a[0]+b[0]*t,a[1]+b[1]*t,a[2]+b[2]*t];
const delta=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const norm=v=>hypot(...v);
const near=(a,b)=>norm(delta(a,b))<EPS;
const sum=pieces=>pieces.reduce((n,p)=>n+pieceLength(p),0);
function distance(line,point){
  let dist=Infinity;
  for(let i=0;i<line.length;i+=7){
    const x=point[0]-line[i],y=point[1]-line[i+1],z=point[2]-line[i+2];
    const dx=line[i+3]-line[i],dy=line[i+4]-line[i+1],dz=line[i+5]-line[i+2],d2=dx*dx+dy*dy+dz*dz;
    const s=d2>EPS?min(1,max(0,(x*dx+y*dy+z*dz)/d2)):0;
    dist=min(dist,hypot(x-s*dx,y-s*dy,z-s*dz));
  }
  return dist;
}

// The full solve can exhaust its budget escaping both terminal pockets. A
// local solve reuses valid external segments and searches only the actual
// congested span between two existing straight tangents.
export function* jointWindowRepair(field,row,j,hot,price,{limit=2,work=1300}={}){
  if(!row?.found||!row.loop&&field.segments[j].length||!hot.length)return;
  const old=row.pieces,size=field.sizes(j),radii=jointPieceRadii(row,size),w=field.w,loop=row.loop;
  const split=row.site?old.findIndex((p,i)=>i>0&&near(p.a,row.site.far)&&near(old[i-1].b,row.site.near)):-1;
  if(row.site&&split<=0)return;
  const spans=loop?(loop.approach_straight_index<loop.payout_straight_index?
    [[0,loop.approach_straight_index,size.stock]]:[[loop.approach_straight_index+1,old.length,size.stock]]):
    split<0?[[0,old.length,size.stock]]:[[split,old.length,size.extension]];
  const cap=split<0&&size.s>=0?w.cap[size.s]-w.stock[size.a]-w.stock[size.b]-(field.meta.stockAllowance?.[j]??0):Infinity;
  const tried=new Set();let checks=0;
  for(const [lo,hi,profile] of spans){
    const clips=old.map(p=>pieceChords([p]));
    for(const at of hot){
      let k=-1,d=Infinity;
      for(let i=lo+1;i<hi-1;i++){
        const q=distance(clips[i],at);if(q<d){k=i;d=q;}
      }
      if(k<0||d>22)continue;
      for(const reach of [Math.max(profile.bend,20),2*profile.bend+10]){
        let a=k,b=k,head=0,tail=0;
        while(a>lo+1&&(head<reach||old[a].r!==undefined)){a--;head+=pieceLength(old[a]);}
        while(b<hi-2&&(tail<reach||old[b].r!==undefined)){b++;tail+=pieceLength(old[b]);}
        if(a>=b||old[a].r!==undefined||old[b].r!==undefined||tried.has(`${a}:${b}`))continue;
        tried.add(`${a}:${b}`);
        const h=old[a],t=old[b],u=pieceAxis(h),v=pieceAxis(t,true),from=add(h.a,u,pieceLength(h)*.25),to=add(t.a,v,pieceLength(t)*.75);
        const retainedHead=straight(h.a,from),retainedTail=straight(to,t.b);
        const before=sum(old.slice(a,b+1))-pieceLength(retainedHead)-pieceLength(retainedTail);
        if(before<profile.bend)continue;
        const bounds=[Infinity,Infinity,Infinity,-Infinity,-Infinity,-Infinity],pad=max(28,1.65*profile.bend);
        for(const p of [from,to,...old.slice(a,b+1).map(q=>q.b)])for(let k=0;k<3;k++){
          bounds[k]=max(field.inner[k],min(bounds[k],p[k]-pad));
          bounds[k+3]=min(field.inner[k+3],max(bounds[k+3],p[k]+pad));
        }
        const start={at:from,axis:u,relief:.002},end={at:to,axis:v.map(x=>-x),relief:.002};
        const clear=field.clear,ignore=clear.ignoreFans;
        clear.ignoreFans=true;
        let repaired;
        try{repaired=field.graph.connect(j,start,end,profile,bounds,{price,priceFallback:false,stock:before+cap-row.mm,work});}
        finally{clear.ignoreFans=ignore;}
        checks++;
        if(repaired){
          const pieces=[...old.slice(0,a),retainedHead,...repaired.pieces,retainedTail,...old.slice(b+1)];
          if((split<0||spanGap(pieces.slice(0,split),pieces.slice(split),size.stock.tube+size.extension.tube+field.meta.gap))&&
             field.clear.continuationGap(pieces,a+1,pieces.length-a-1-repaired.pieces.length,profile.tube)){
            const pieceRadii=new Float64Array(pieces.length),first=a+1,last=first+repaired.pieces.length;
            pieceRadii.set(radii.subarray(0,first));pieceRadii.fill(profile.tube,first,last);pieceRadii.set(radii.subarray(b),last);
            const offset=pieces.length-old.length,relocate=i=>i>b?i+offset:i;
            const witness=loop?{...loop,translating_piece_indices:loop.translating_piece_indices.map(relocate),
              payout_straight_index:relocate(loop.payout_straight_index),
              approach_straight_index:relocate(loop.approach_straight_index)}:undefined;
            yield {...row,pieces,pieceRadii,loop:witness,mm:row.mm-before+repaired.mm,trace:pieceChords(pieces),score:undefined};
          }
        }
        if(checks>=limit)return;
      }
    }
  }
}
