import {pieceChords} from './field-clear20.mjs';
import {augmentJointSpans,jointContactFactors,jointHardwareContact,jointPieceRadii} from './joint-occupancy.mjs';
import {jointDetours} from './joint-detours.mjs';
import {repairCurves} from './joint-curve-repair.mjs';
import {jointCrimpMoves} from './joint-crimp-moves.mjs';
import {jointWindowRepair} from './joint-window-repair.mjs';
import {minimizeBank} from './joint-bank.mjs';

const PITCH=6, HALF=PITCH/2, HALO=HALF*Math.sqrt(3), RADIX=131072, EPS=1e-8;
const {abs,ceil,floor,hypot,max,min,sqrt}=Math;
const clamp=t=>min(1,max(0,t));
const cell=x=>floor(x/PITCH+.5);
// Balanced digits keep signed world coordinates distinct without string keys.
const key=(x,y,z)=>(x*RADIX+y)*RADIX+z;
const at=(x,y,z)=>key(cell(x),cell(y),cell(z));
function digits(k){
  const xy=Math.round(k/RADIX),x=Math.round(xy/RADIX);
  return [x,xy-x*RADIX,k-xy*RADIX];
}

function box(s,pad,visit){
  const x=s.x+s.dx,y=s.y+s.dy,z=s.z+s.dz;
  const loX=cell(min(s.x,x)-pad),hiX=cell(max(s.x,x)+pad);
  const loY=cell(min(s.y,y)-pad),hiY=cell(max(s.y,y)+pad);
  const loZ=cell(min(s.z,z)-pad),hiZ=cell(max(s.z,z)+pad);
  for(let i=loX;i<=hiX;i++)for(let j=loY;j<=hiY;j++){
    const k0=key(i,j,0);
    for(let k=loZ;k<=hiZ;k++)visit(k0+k,i*PITCH,j*PITCH,k*PITCH);
  }
}

function append(spans,ax,ay,az,bx,by,bz,r,groups=null,cap=null){
  const dx=bx-ax,dy=by-ay,dz=bz-az,n=max(1,ceil(hypot(dx,dy,dz)/PITCH));
  const x=dx/n,y=dy/n,z=dz/n,d2=x*x+y*y+z*z;
  for(let i=0;i<n;i++)spans.push({x:ax+i*x,y:ay+i*y,z:az+i*z,dx:x,dy:y,dz:z,d2,r,groups,cap,seen:0});
}

function clippedBox(a,d,w,row){
  if(w.ax[row]>=0||!w.active[row]||!w.allow[row])return null;
  const at=3*row;
  let lo=0,hi=1;
  for(let k=0;k<3;k++){
    const x=w.lo[at+k],y=w.hi[at+k];
    if(abs(d[k])<EPS){
      if(a[k]<x-EPS||a[k]>y+EPS)return null;
    }else{
      const u=(x-a[k])/d[k],v=(y-a[k])/d[k];
      lo=max(lo,min(u,v));hi=min(hi,max(u,v));
    }
  }
  return lo+EPS<hi?[lo,hi]:null;
}
function jacketIntervals(field,j,piece){
  if(piece.r)return [];
  const passes=field.meta.passes?.[j]??[],intervals=[],w=field.w,a=piece.a,b=piece.b,d=b.map((x,k)=>x-a[k]);
  const mm=hypot(...d);
  if(mm<=EPS)return intervals;
  for(const pass of passes)if(pass.jackets?.length){
    const axis=field.transform(pass.owner,pass.axis,false),centre=field.transform(pass.owner,pass.center);
    const forward=(d[0]*axis[0]+d[1]*axis[1]+d[2]*axis[2])/mm;
    if(abs(abs(forward)-1)>EPS)continue;
    const q=centre.map((x,k)=>x-a[k]),station=(q[0]*axis[0]+q[1]*axis[1]+q[2]*axis[2])*forward;
    const before=forward>0?pass.before:pass.after,after=forward>0?pass.after:pass.before;
    if(station<before-EPS||mm-station<after-EPS||hypot(...q.map((x,k)=>x-d[k]*station/mm))>EPS)continue;
    for(const [group,rows] of pass.jackets)for(const row of rows){
      const u=clippedBox(a,d,w,row);
      if(u)intervals.push([u[0],u[1],group]);
    }
  }
  return intervals;
}
function appendPiece(spans,piece,r,groups,intervals){
  if(intervals.length){
    const {a,b}=piece,cuts=[...new Set([0,1,...intervals.flatMap(([lo,hi])=>[lo,hi])])].sort((x,y)=>x-y);
    const at=t=>a.map((x,k)=>x+(b[k]-x)*t);
    for(let i=1;i<cuts.length;i++){
      const lo=cuts[i-1],hi=cuts[i],tags=intervals.flatMap(([s,t,g])=>s<=lo&&hi<=t?[g]:[]);
      append(spans,...at(lo),...at(hi),r,tags.length?tags:null);
    }
  }else{
    const line=pieceChords([piece]);
    for(let i=0;i<line.length;i+=7)append(spans,line[i],line[i+1],line[i+2],line[i+3],line[i+4],line[i+5],r+line[i+6],groups);
  }
}
function footprint(row,size,parts,field,wire,joint){
  const site=row.site,spans=[];
  if(joint){
    const radii=row.pieceRadii??jointPieceRadii(row,size);
    for(const [i,p] of row.pieces.entries()){
      const before=spans.length;
      appendPiece(spans,p,radii?.[i]??size.stock.tube,row.pieceGroups?.[i]??null,
        !site&&field.meta.passes?.[wire]?.some(q=>q.jackets?.length)?jacketIntervals(field,wire,p):[]);
      for(let k=before;k<spans.length;k++){spans[k].kind='tube';spans[k].pieceIndex=i;}
    }
  }else if(row.pieceRadii){
    // A native reference may be oriented opposite to the factory lead.
    for(let j=0;j<row.pieces.length;j++)appendPiece(spans,row.pieces[j],row.pieceRadii[j],row.pieceGroups?.[j],[]);
  }else if(!site&&field.meta.passes?.[wire]?.some(q=>q.jackets?.length)){
    for(const piece of row.pieces)appendPiece(spans,piece,size.stock.tube,null,jacketIntervals(field,wire,piece));
  }else{
    const line=row.trace??pieceChords(row.pieces);
    let radius=size.stock.tube;
    for(let i=0;i<line.length;i+=7){
      if(site&&abs(line[i]-site.far[0])<EPS&&abs(line[i+1]-site.far[1])<EPS&&abs(line[i+2]-site.far[2])<EPS)radius=size.extension.tube;
      append(spans,line[i],line[i+1],line[i+2],line[i+3],line[i+4],line[i+5],radius+line[i+6]);
    }
  }
  if(joint){
    augmentJointSpans(spans,row,size,parts,field,wire,append);
  }else if(site){
    const a=site.near,b=site.far,part=parts?.find(p=>p.id===site.part);
    const r=part?.radius??part?.barrel?.radius??max(size.stock.tube,size.extension.tube);
    const d=hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2]),t=d>EPS?(part?.axialPad??0)/d:0;
    const x=(b[0]-a[0])*t,y=(b[1]-a[1])*t,z=(b[2]-a[2])*t;
    append(spans,a[0]-x,a[1]-y,a[2]-z,b[0]+x,b[1]+y,b[2]+z,r);
  }
  return spans;
}

function pastCap(c,b){
  const [x,y,z]=c.axis,start=x*b.x+y*b.y+z*b.z,finish=start+x*b.dx+y*b.dy+z*b.dz;
  return min(start,finish)-b.r>=c.hi||max(start,finish)+b.r<=c.lo;
}
function contact(a,b,gap,cells,joint=false){
  if(joint&&(a.sweep||b.sweep||a.cap||b.cap)){
    const r=a.r+b.r+gap;
    if(min(a.x,a.x+a.dx)-max(b.x,b.x+b.dx)>=r||min(b.x,b.x+b.dx)-max(a.x,a.x+a.dx)>=r||
       min(a.y,a.y+a.dy)-max(b.y,b.y+b.dy)>=r||min(b.y,b.y+b.dy)-max(a.y,a.y+a.dy)>=r||
       min(a.z,a.z+a.dz)-max(b.z,b.z+b.dz)>=r||min(b.z,b.z+b.dz)-max(a.z,a.z+a.dz)>=r)return;
  }
  const rule=joint?jointContactFactors(a,b,gap):undefined;
  if(rule===null)return;
  if(typeof rule==='object'){a=rule.a??a;b=rule.b??b;}
  if(a.cap&&pastCap(a.cap,b)||b.cap&&pastCap(b.cap,a))return;
  const ux=a.dx,uy=a.dy,uz=a.dz,vx=b.dx,vy=b.dy,vz=b.dz;
  const wx=a.x-b.x,wy=a.y-b.y,wz=a.z-b.z;
  const A=a.d2,B=ux*vx+uy*vy+uz*vz,C=b.d2,D=ux*wx+uy*wy+uz*wz,E=vx*wx+vy*wy+vz*wz;
  let s=0,t=0;
  if(A<EPS)t=C<EPS?0:clamp(E/C);
  else if(C<EPS)s=clamp(-D/A);
  else{
    const det=A*C-B*B;
    if(det>EPS)s=clamp((B*E-C*D)/det);
    else{
      // Use the middle of a parallel overlap rather than repeatedly charging its first endpoint.
      const u=-D/A,v=(B-D)/A;
      s=.5*(clamp(min(u,v))+clamp(max(u,v)));
    }
    t=(B*s+E)/C;
    if(t<0){t=0;s=clamp(-D/A);}else if(t>1){t=1;s=clamp((B-D)/A);}
  }
  const dx=wx+ux*s-vx*t,dy=wy+uy*s-vy*t,dz=wz+uz*s-vz*t;
  const shared=a.groups&&b.groups&&a.groups.some(id=>b.groups.includes(id));
  const separation=typeof rule==='number'?rule:rule?.gap??(shared||a.cap||b.cap?0:gap);
  const d2=dx*dx+dy*dy+dz*dz,r=a.r+b.r+separation;
  if(d2>=(r-EPS)*(r-EPS))return;
  const exact=joint?jointHardwareContact(a,b):undefined;
  if(exact===null)return;
  const k=exact?at(exact.x,exact.y,exact.z):
    at((a.x+b.x+ux*s+vx*t)*.5,(a.y+b.y+uy*s+vy*t)*.5,(a.z+b.z+uz*s+vz*t)*.5);
  // Max per pair/cell keeps repeated short arc chords from inflating the score.
  const weight=(exact?.depth??r-sqrt(d2))*((a.cap?min(a.r,4):a.r)+(b.cap?min(b.r,4):b.r));
  if(weight>(cells.get(k)??0))cells.set(k,weight);
}

class Lattice {
  constructor(n,gap,radius,joint,field){
    this.gap=gap;this.joint=joint;this.reach=ceil(radius*2)*.5+gap+HALO;
    this.bins=new Map();this.cells=new Map();this.clock=0;this.contactScratch=new Map();
    this.traces=new Array(n);this.pairs=Array.from({length:n},()=>new Map());
    this.present=1;this.priced=false;
    this.touched=new Float64Array(n);this.track=false;
    this.protected=new Set();this.activeWire=-1;this.field=field;
    this.price=(joint?this.edgePrice:this.coarsePrice).bind(this);
  }
  coarsePrice(line,radius,ox=0,oy=0,oz=0){
    const band=ceil(radius*2),reach=band*.5+this.gap+HALO;
    let total=0;
    for(let i=0;i<line.length;i+=7){
      const x=line[i]+ox,y=line[i+1]+oy,z=line[i+2]+oz;
      const dx=line[i+3]-line[i],dy=line[i+4]-line[i+1],dz=line[i+5]-line[i+2];
      const mm=sqrt(dx*dx+dy*dy+dz*dz),n=ceil(mm/HALF);
      if(!n)continue;
      const step=mm/n;
      for(let j=0;j<n;j++){
        const t=(j+.5)/n,q=this.cells.get(at(x+dx*t,y+dy*t,z+dz*t));
        if(!q)continue;
        let present=q.cost[band];
        if(present===undefined){
          present=0;
          for(const p of q.wires.values())present+=max(0,reach-p.distance)*p.weight/HALO;
          q.cost[band]=present;
        }
        total+=step*(this.present*present+q.history);
        if(this.track&&(j&3)===0)for(const [wire,p] of q.wires)if(p.distance<reach)
          this.touched[wire]+=step*max(0,reach-p.distance)*p.weight;
      }
    }
    return total*(.5+radius*.5);
  }
  contactCost(wire,depth){
    // Even a barely intersecting tube pays the fixed present charge. At
    // round ten that charge is 16 * 11.5 = 184 mm before depth or history.
    const rate=this.protected.has(wire)?this.present+250:this.present;
    return rate*(16+2*sqrt(depth));
  }
  cellHistory(s){
    const len=sqrt(s.d2),steps=ceil(len/HALF);
    if(!steps)return 0;
    let sum=0;
    for(let j=0;j<steps;j++){
      const t=(j+.5)/steps;
      sum+=this.cells.get(at(s.x+t*s.dx,s.y+t*s.dy,s.z+t*s.dz))?.history??0;
    }
    return len*sum/steps;
  }
  congestionCost(spans,allContacts){
    let cost=0;
    for(const [wire,cells] of allContacts)if(cells.size){
      let depth=0;for(const n of cells.values())depth+=n;
      cost+=this.contactCost(wire,depth);
      if(this.track)this.touched[wire]+=1+depth;
    }
    for(const s of spans)if(!s.sweep)cost+=this.cellHistory(s);
    return cost;
  }
  edgePrice(line,radius,ox=0,oy=0,oz=0){
    const spans=[],wire=this.activeWire,field=this.field;
    const bundled=field.meta.passes[wire]?.some(p=>p.jackets.length);
    for(let i=0;i<line.length;i+=7){
      const x=line[i]+ox,y=line[i+1]+oy,z=line[i+2]+oz,dx=line[i+3]-line[i],dy=line[i+4]-line[i+1],dz=line[i+5]-line[i+2];
      if(bundled&&!line[i+6]){
        const p={a:[x,y,z],b:[x+dx,y+dy,z+dz]},intervals=jacketIntervals(field,wire,p);
        if(intervals.length){
          const first=spans.length;
          appendPiece(spans,p,radius,null,intervals);
          for(let j=first;j<spans.length;j++){spans[j].kind='tube';spans[j].wire=wire;}
          continue;
        }
      }
      spans.push({x,y,z,dx,dy,dz,d2:dx*dx+dy*dy+dz*dz,r:radius+line[i+6],kind:'tube',wire});
    }
    return this.congestionCost(spans,this.contacts({spans}));
  }
  contacts(trace){
    const {spans}=trace,bins=this.bins,gap=this.gap,contacts=new Map(),scratch=this.contactScratch;
    for(const s of spans){
      const seen=++this.clock;
      box(s,s.r+gap*.5,k=>{
        const bin=bins.get(k);if(!bin)return;
        for(const b of bin){
          if(b.seen===seen||s.wire===b.wire)continue;
          b.seen=seen;
          const cells=contacts.get(b.wire);
          if(cells)contact(s,b,gap,cells,this.joint);
          else{
            scratch.clear();contact(s,b,gap,scratch,this.joint);
            if(scratch.size)contacts.set(b.wire,new Map(scratch));
          }
        }
      });
    }
    return contacts;
  }
  add(j,trace){
    const {spans}=trace;
    for(const [other,cells] of this.contacts(trace))if(cells.size){
      let overlap=0;for(const w of cells.values())overlap+=w;
      const pair={a:min(j,other),b:max(j,other),cells,overlap};
      this.pairs[j].set(other,pair);this.pairs[other].set(j,pair);
    }
    this.index(j,spans);
    this.traces[j]=trace;
    if(this.priced)this.occupy(j,trace);
  }
  index(id,spans){
    const bins=this.bins,gap=this.gap;
    for(const s of spans){
      s.wire=id;
      box(s,s.r+gap*.5,k=>{
        let bin=bins.get(k);if(!bin){bin=new Set();bins.set(k,bin);}bin.add(s);
      });
    }
  }
  enablePrices(){
    this.priced=true;
    for(let j=0;j<this.traces.length;j++)if(this.traces[j])this.occupy(j,this.traces[j]);
  }
  occupy(j,trace){
    const pressure=trace.pressure??=this.pressure(trace.spans);
    for(const [k,p] of pressure){
      let q=this.cells.get(k);
      if(!q){q={wires:new Map(),cost:[],history:0};this.cells.set(k,q);}
      q.wires.set(j,p);q.cost.length=0;
    }
  }
  pressure(spans){
    const pressure=new Map();
    for(const s of spans){
      // Prices need only a sampled guide; pair classification above checks
      // every synchronized payout interval.
      if(s.sweep&&s.sweep.phase!==0&&s.sweep.phase!==3&&s.sweep.phase!==7)continue;
      const reach=this.reach+s.r,reach2=reach*reach,weight=max(1,s.r);
      box(s,reach,(k,x,y,z)=>{
        const dx=x-s.x,dy=y-s.y,dz=z-s.z;
        const t=s.d2>EPS?clamp((dx*s.dx+dy*s.dy+dz*s.dz)/s.d2):0;
        const d2=(dx-s.dx*t)**2+(dy-s.dy*t)**2+(dz-s.dz*t)**2;
        if(d2>=reach2)return;
        const distance=sqrt(d2)-s.r,p=pressure.get(k);
        if(!p||distance<p.distance||distance===p.distance&&weight>p.weight)pressure.set(k,{distance,weight});
      });
    }
    return pressure;
  }
  remove(j){
    const trace=this.traces[j];
    if(!trace)return null;
    this.traces[j]=undefined;
    for(const k of this.pairs[j].keys())this.pairs[k].delete(j);
    this.pairs[j].clear();
    const {spans,pressure}=trace;
    for(const s of spans)box(s,s.r+this.gap*.5,k=>{
      const bin=this.bins.get(k);bin.delete(s);if(!bin.size)this.bins.delete(k);
    });
    if(pressure)for(const k of pressure.keys()){
      const q=this.cells.get(k);q.wires.delete(j);q.cost.length=0;
      if(!q.wires.size&&!q.history)this.cells.delete(k);
    }
    return trace;
  }
  blocks(wire,r,x,y,z,X,Y,Z){
    const spans=[],piece={a:[x,y,z],b:[X,Y,Z]};
    if(this.field?.meta.passes[wire]?.some(p=>p.jackets.length)){
      const intervals=jacketIntervals(this.field,wire,piece);
      if(intervals.length){
        appendPiece(spans,piece,r,null,intervals);
        return spans.some(s=>this.blocksSpan(wire,{...s,kind:'tube'}));
      }
    }
    return this.blocksSpan(wire,{x,y,z,dx:X-x,dy:Y-y,dz:Z-z,r,kind:'tube',d2:(X-x)**2+(Y-y)**2+(Z-z)**2});
  }
  blocksSpan(wire,probe){
    const hit=new Map(),seen=++this.clock;
    box(probe,probe.r+this.gap*.5,k=>{
      if(hit.size)return;
      const bin=this.bins.get(k);if(!bin)return;
      for(const s of bin){
        if(s.wire===wire||s.seen===seen)continue;
        s.seen=seen;
        contact(probe,s,this.gap,hit,this.joint);
        if(hit.size){this.touched[s.wire]+=1;break;}
      }
    });
    return hit.size!==0;
  }
  hardwarePrice(wire,site,part,field,hard){
    const spans=[];
    augmentJointSpans(spans,{site,pieces:[]},field.sizes(wire),[part],field,wire,append);
    for(const s of spans){
      s.wire=wire;
      if(hard&&this.blocksSpan(wire,s))return Infinity;
    }
    return this.congestionCost(spans,this.contacts({spans}));
  }
  *conflicts(){
    for(let j=0;j<this.pairs.length;j++)for(const [other,pair] of this.pairs[j])if(j<other)yield pair;
  }
  remember(round){
    this.present=1+(this.joint?1.05:.55)*round;
    for(const pair of this.conflicts())for(const [k,w] of pair.cells){
      let cell=this.cells.get(k);
      if(!cell){cell={wires:new Map(),cost:[],history:0};this.cells.set(k,cell);}
      cell.history+=this.joint?(.8+.1*sqrt(w))/(1+cell.history*.04):(.16+.02*round)*sqrt(w);
    }
  }
}

function objective(rows,lattice){
  let missing=0,pairs=0,overlap=0,length=0,splices=0;
  for(const row of rows)if(row.found){length+=row.mm;splices+=row.splices??0;}else missing++;
  for(const pair of lattice.conflicts()){pairs++;overlap+=pair.overlap;}
  return {missing,pairs,overlap,length,total:length+60*splices};
}
function better(a,b){
  return (a.missing-b.missing||
    (abs(a.overlap-b.overlap)>EPS?a.overlap-b.overlap:0)||a.total-b.total)<-EPS;
}
function betterJoint(a,b){
  return (a.missing-b.missing||a.pairs-b.pairs||
    (abs(a.overlap-b.overlap)>EPS?a.overlap-b.overlap:0)||a.total-b.total)<-EPS;
}
// A re-materialized path is not an alternative, but sub-millimetre changes
// must remain distinct: they can decide physical clearance.
const routeKey=row=>JSON.stringify([row.pieces.map(({a,b,r,n,u,phi})=>[a,b,r,n,u,phi]),row.site?.rollAxis]);
const savedHistory=lattice=>new Map([...lattice.cells].flatMap(([k,v])=>v.history>EPS?[[k,v.history]]:[]));

function routeBank(groups,trace,field,seed,budget){
  let total=0;
  const bank=groups.map(group=>group.map(row=>({row,id:total++,cost:row.found?row.mm+60*(row.splices??0):0})));
  const data=new Float32Array(total*total),lattice=new Lattice(total,field.meta.gap??.25,0,true,field);
  for(const [j,group] of bank.entries()){
    const index=[];
    for(const entry of group){
      if(!entry.row.found)continue;
      const t=trace(entry.row,j);
      for(const [other,cells] of lattice.contacts(t))if(cells.size){
        let depth=0;for(const value of cells.values())depth+=value;
        data[entry.id*total+other]=data[other*total+entry.id]=depth;
      }
      index.push([entry.id,t.spans]);
    }
    for(const [id,spans] of index)lattice.index(id,spans);
  }
  return {...minimizeBank(bank,{stride:total,data},seed,budget),total};
}

function diagnostics(field,rows,pairs){
  const w=field.w,owner=w.p.landOwner,actorCredit=new Float64Array(w.n);
  const hot=new Map(),pairList=[],charge=new Float64Array(rows.length);
  for(const p of pairs){
    const {a,b,overlap,cells}=p;
    pairList.push({a,b,wires:[rows[a].wire,rows[b].wire],overlap,cells:cells.size});
    for(const [k,weight] of cells)hot.set(k,(hot.get(k)??0)+weight);
    charge[a]+=.5*overlap;charge[b]+=.5*overlap;
  }
  for(let j=0;j<rows.length;j++){
    if(!rows[j].found){
      for(const [i,[actor]] of (rows[j].blockers??[]).entries())actorCredit[actor]+=(8-i)/8;
    }else if(charge[j]){
      const actors=new Set([owner[2*j],owner[2*j+1]]);
      for(const stub of field.segments?.[j]??[])actors.add(w.ro[w.ns+stub]);
      const credit=charge[j]/actors.size;
      for(const i of actors)actorCredit[i]+=credit;
    }
  }
  pairList.sort((a,b)=>a.a-b.a||a.b-b.b);
  const weightedHotspot=[...hot].sort((a,b)=>b[1]-a[1]||a[0]-b[0]).map(([k,weight])=>({at:digits(k).map(i=>i*PITCH),weight}));
  return {weightedHotspot,actorCredit,pairList};
}

export class Congestion {
  constructor(field){this.field=field;}
  pricedScene(rows,fixed,history,absent=new Set()){
    const field=this.field,lattice=new Lattice(rows.length,field.meta.gap??.25,0,true,field);
    const trace=(row,j)=>({spans:footprint(row,field.sizes(j),field.meta.splices[j],field,j,true),pressure:null});
    for(const [j,row] of rows.entries())if(row.found&&!absent.has(j))lattice.add(j,trace(row,j));
    for(const j of fixed)lattice.protected.add(j);
    for(const [k,value] of history??[])lattice.cells.set(k,{wires:new Map(),cost:[],history:value});
    lattice.present=11.5;
    return {lattice,trace};
  }
  landingPrices(rows,fixed,history){
    const field=this.field,{lattice}=this.pricedScene(rows,fixed,history),line=new Float64Array(7);
    return stubs=>{
      const changed=[...new Set(stubs.map(s=>s>>1))];
      if(changed.some(j=>lattice.protected.has(j)))return Infinity;
      const previous=changed.map(j=>lattice.remove(j));
      let cost=0;
      try{
        for(const j of changed){
          const a=field.port(2*j),b=field.port(2*j+1),size=field.sizes(j);
          cost+=hypot(a.at[0]-b.at[0],a.at[1]-b.at[1],a.at[2]-b.at[2]);
          lattice.activeWire=j;
          for(const [side,port] of [a,b].entries()){
            const r=rows[j].site&&2*j+side!==size.s?size.extension.tube:size.stock.tube;
            for(let k=0;k<3;k++){
              line[k]=port.at[k];
              line[k+3]=port.at[k]+port.axis[k]*port.relief;
            }
            cost+=lattice.price(line,r);
          }
        }
      }finally{
        lattice.activeWire=-1;
        for(const [i,j] of changed.entries())if(previous[i])lattice.add(j,previous[i]);
      }
      return cost;
    };
  }
  mix(banks,{fixed=[],seed=0,moves=24000,combinations=18}={}){
    const field=this.field,{meta}=field,locked=new Set(fixed);
    const first=banks[0],choices=first.rows.map((_,j)=>new Map());
    for(const {rows} of banks)for(const [j,row] of rows.entries()){
      if(!row?.found||locked.has(j)&&row!==first.rows[j]||!field.validRelief(j,row)||
         !field.validSplice(j,row)||!field.validPayout(j,row))continue;
      choices[j].set(routeKey(row),row);
    }
    const units=field.loopUnits(),portal=new Map();
    for(const {id,members} of units){
      const all=members.map(j=>new Set([...choices[j].values()].map(q=>q.loop?.variant)));
      portal.set(id,[...all[0]].filter(x=>x!==undefined&&all.every(a=>a.has(x))).sort((a,b)=>a-b));
    }
    const phase=[],seen=new Set();
    const add=picks=>{
      const key=units.map(({id})=>picks.get(id)??0).join(',');
      if(seen.has(key)||phase.length>=combinations)return;
      seen.add(key);phase.push(new Map(picks));
    };
    for(const {picks} of banks)add(picks);
    const cross=(i,picks)=>{
      if(phase.length>=combinations)return;
      if(i===units.length){add(picks);return;}
      const id=units[i].id;
      for(const k of portal.get(id)){
        picks.set(id,k);cross(i+1,picks);
        if(phase.length>=combinations)break;
      }
    };
    cross(0,new Map());
    const trace=(row,j)=>({spans:footprint(row,field.sizes(j),meta.splices[j],field,j,true),pressure:null});
    let selected=null,tried=0,total=0,steps=0;
    for(const picks of phase){
      const groups=choices.map((q,j)=>{
        const group=meta.loop[j],variant=group?.kind==='catalogue'?(picks.get(group.id)??0):null;
        const found=[...q.values()].filter(row=>variant===null||row.loop?.variant===variant);
        return found.length?found:[{wire:field.w.p.byWire[j],found:false,mm:Infinity,blockers:[]}];
      });
      if(fixed.some(j=>!groups[j][0].found))continue;
      const candidate=routeBank(groups,trace,field,(seed+tried)>>>0,Math.max(1,Math.floor(moves/phase.length)));
      tried++;steps+=candidate.steps;total=Math.max(total,candidate.total);
      const {lattice}=this.pricedScene(candidate.rows,fixed);
      const score=objective(candidate.rows,lattice);
      if(!selected||betterJoint(score,selected.stats)){
        selected={rows:candidate.rows,stats:score,picks,pairList:[...lattice.conflicts()]};
      }
      if(!score.missing&&!score.pairs)break;
    }
    if(!selected)throw new Error('cold banks could not bind a fixed route');
    return {...selected,stats:{...selected.stats,combinations:tried,maxChoiceCount:total,bankSteps:steps}};
  }
  seedMovedRoutes(stage,fixed,history,budget,bankOnly=false){
    if(stage.dirty.length>budget)return null;
    const field=this.field,{rows,dirty}=stage,{lattice,trace}=this.pricedScene(rows,fixed,history,new Set(dirty));
    try{
      for(const j of dirty){
        field.jointWork=4200;field.jointPriceFallback=true;lattice.activeWire=j;
        field.clear.jointSpliceCost=(wire,site,part)=>lattice.hardwarePrice(wire,site,part,field,false);
        const row=rows[j]=field.route(j,lattice.price,bankOnly);
        if(row.found)lattice.add(j,trace(row,j));
      }
    }finally{
      field.jointWork=undefined;field.jointPriceFallback=false;field.clear.jointSpliceCost=null;lattice.activeWire=-1;
    }
    return rows;
  }
  run(baseRows,options={}){
    if(options.joint)return options.search==='core'?this.negotiateCore(baseRows,options):this.negotiate(baseRows,options);
    const {rounds=30,maxReroutes=150}=options;
    const field=this.field,rows=baseRows.slice(),sizes=rows.map((_,j)=>field.sizes(j)),parts=field.meta.splices;
    let radius=0;
    for(const s of sizes)radius=max(radius,s.stock.tube,s.extension.tube);
    for(const list of parts??[])for(const p of list)radius=max(radius,p.radius??p.barrel?.radius??0);
    const lattice=new Lattice(rows.length,field.meta.gap??0,radius),limit=floor(maxReroutes),roundLimit=min(30,floor(rounds));
    const trace=(row,j)=>({spans:footprint(row,sizes[j],parts?.[j],field,j),pressure:null});
    for(let j=0;j<rows.length;j++)if(rows[j].found)lattice.add(j,trace(rows[j],j));
    const base=objective(rows,lattice);
    let best=base,bestRows=baseRows,bestPairs=[...lattice.conflicts()],bestRound=0,completed=0,reroutes=0,misses=0;
    const attempted=new Uint8Array(rows.length);
    for(let round=1;round<=roundLimit&&reroutes<limit;round++){
      const ranked=[];
      for(let j=0;j<rows.length;j++)if(lattice.pairs[j].size){
        let impact=0;for(const pair of lattice.pairs[j].values())impact+=pair.overlap;
        ranked.push({j,impact:impact/(1+attempted[j])});
      }
      if(!ranked.length)break;
      if(round===1)lattice.enablePrices();
      ranked.sort((a,b)=>b.impact-a.impact||a.j-b.j);
      completed=round;lattice.remember(round);
      const quota=Math.max(1,floor((limit-reroutes)/(roundLimit-round+1)));
      const roundStop=Math.min(limit,reroutes+quota);
      for(const {j} of ranked){
        if(reroutes>=roundStop)break;
        if(!lattice.pairs[j].size)continue;
        const previous=lattice.remove(j);
        const next=field.route(j,lattice.price);reroutes++;attempted[j]++;
        if(!next?.found){
          misses++;lattice.add(j,previous);
          continue;
        }
        rows[j]=next;lattice.add(j,trace(next,j));
        const score=objective(rows,lattice);
        if(better(score,best)){
          best=score;bestRows=rows.slice();bestPairs=[...lattice.conflicts()];bestRound=round;
        }
      }
    }
    const stats={...best,base,rounds:completed,reroutes,misses,bestRound};
    return {rows:bestRows,stats,...diagnostics(field,bestRows,bestPairs)};
  }

  negotiateCore(baseRows,{rounds=80,maxReroutes=160,seed=0,fixed=[],history,onBest}={}){
    const field=this.field,rows=baseRows.slice(),n=rows.length,locked=new Set(fixed);
    const full=this.pricedScene(rows,fixed,history);
    const {lattice,trace}=this.pricedScene(rows,fixed,history,new Set(rows.keys()));
    const base=objective(rows,full.lattice),core=new Set(),attempted=new Uint16Array(n);
    const bank=rows.map((row,j)=>row.found?trace(row,j):null);
    const difficulty=rows.map((_,j)=>{
      const p=field.sizes(j);
      return 10+p.stock.bend+5*(!!p.canSplice)+7*Number(field.meta.loop[j]?.kind==='catalogue');
    });
    let s=seed>>>0,reroutes=0,misses=0,ejections=0,windowFound=0,maxCore=0,completed=0;
    const random=()=>{s=(Math.imul(s,1664525)+1013904223)>>>0;return s/4294967296;};
    const fits=t=>![...lattice.contacts(t).values()].some(q=>q.size);
    const add=(j,row,t)=>{
      rows[j]=row;bank[j]=t;lattice.add(j,t);core.add(j);lattice.protected.add(j);
      maxCore=max(maxCore,core.size);
    };
    const remove=j=>{core.delete(j);lattice.protected.delete(j);return lattice.remove(j);};
    const phase=rows.map((_,j)=>({j,priority:difficulty[j]*(.80+.4*random())/(1+full.lattice.pairs[j].size)}))
      .sort((a,b)=>b.priority-a.priority||a.j-b.j);
    for(const j of locked)add(j,rows[j],bank[j]);
    for(const {j} of phase)if(!core.has(j)&&bank[j]&&fits(bank[j]))add(j,rows[j],bank[j]);

    let best=base,bestRows=baseRows.slice(),bestPairs=[...full.lattice.conflicts()],bestRound=0;
    const snapshot=round=>{
      const seen=objective(rows,full.lattice);
      if(betterJoint(seen,best)){
        best=seen;bestRows=rows.slice();bestPairs=[...full.lattice.conflicts()];bestRound=round;
        onBest?.(bestRows,{...best,base,rounds:round,reroutes,misses,maxCore,ejections},full.lattice.cells);
      }
    };
    const caps=()=>({jointBlock:field.clear.jointBlock,jointSpliceCost:field.clear.jointSpliceCost});
    const seek=j=>{
      const q=rows[j],t=bank[j];
      if(t&&fits(t))return [q,t];
      if(reroutes>=maxReroutes)return null;
      reroutes++;attempted[j]++;lattice.touched.fill(0);
      const held=caps(),hits=[];
      if(t)for(const cells of lattice.contacts(t).values())for(const entry of cells)hits.push(entry);
      const points=hits.sort((a,b)=>b[1]-a[1]).slice(0,6).map(([k])=>digits(k).map(x=>x*PITCH));
      field.jointWork=q.found?5500:12000;field.jointPriceFallback=false;
      lattice.activeWire=j;lattice.track=true;
      field.clear.jointBlock=(...args)=>lattice.blocks(...args);
      field.clear.jointSpliceCost=(wire,site,part)=>lattice.hardwarePrice(wire,site,part,field,true);
      try{
        for(const local of [
          jointDetours(field,q,j,points,{limit:4}),
          repairCurves(field,q,j,points,{limit:8}),
          jointCrimpMoves(field,q,j,{limit:10}),
          jointWindowRepair(field,q,j,points,lattice.price,{limit:1}),
        ])for(const row of local){
          if(!field.validSplice(j,row)||!field.validPayout(j,row))continue;
          const clips=trace(row,j);
          if(fits(clips)){windowFound++;return [row,clips];}
        }
        let result=field.route(j,lattice.price);
        if(result.found){
          const clips=trace(result,j);
          if(fits(clips))return [result,clips];
        }
        // Hard feasibility matters here; the priced search may exhaust its
        // budget before reaching a legal starting basin in the other phase.
        if(attempted[j]===1||attempted[j]%4===0){
          result=field.route(j);
          if(result.found){
            const clips=trace(result,j);
            if(fits(clips))return [result,clips];
          }
        }
        misses++;
        return null;
      }finally{
        field.clear.jointBlock=held.jointBlock;field.clear.jointSpliceCost=held.jointSpliceCost;
        field.jointWork=undefined;field.jointPriceFallback=false;lattice.activeWire=-1;lattice.track=false;
      }
    };
    for(let round=1;round<=rounds&&reroutes<maxReroutes&&core.size<n;round++){
      completed=round;
      const pending=phase.filter(({j})=>!core.has(j)).map(({j,priority})=>({j,priority:(difficulty[j]+priority)*(1+.25*random())/(1+attempted[j])}))
        .sort((a,b)=>b.priority-a.priority||a.j-b.j);
      for(const {j} of pending){
        if(core.has(j)||reroutes>=maxReroutes)continue;
        let answer=seek(j),evicted=-1;
        if(!answer){
          const t=bank[j],blocked=t?lattice.contacts(t):new Map(),candidates=[];
          for(const k of core)if(!locked.has(k)){
            const cells=blocked.get(k);let depth=0;
            for(const value of cells?.values()??[])depth+=value;
            const charge=(cells?.size?24+depth:0)+lattice.touched[k]*.2;
            if(charge>0)candidates.push({k,merit:charge/Math.sqrt(difficulty[k])});
          }
          candidates.sort((a,b)=>b.merit-a.merit||a.k-b.k);
          for(const {k} of candidates.slice(0,round%3===0?2:1)){
            if(reroutes>=maxReroutes)break;
            const clips=remove(k);
            answer=seek(j);
            if(answer){evicted=k;ejections++;break;}
            add(k,rows[k],clips);
          }
        }
        if(answer){
          const old=rows[j];
          add(j,...answer);
          if(old!==rows[j]){
            full.lattice.remove(j);full.lattice.add(j,trace(rows[j],j));
          }
          snapshot(round);
        }
        if(core.size===n)break;
        if(evicted>=0)attempted[evicted]=min(65535,attempted[evicted]+1);
      }
      if(best.pairs===0&&best.missing===0)break;
      full.lattice.remember(round);
    }
    const stats={...best,base,rounds:completed,reroutes,misses,bestRound,maxCore,ejections,windowFound};
    const remembered=savedHistory(full.lattice);
    return {rows:bestRows,stats,loopPicks:new Map(field.loopPicks),history:remembered,...diagnostics(field,bestRows,bestPairs)};
  }

  negotiate(baseRows,{rounds=150,maxReroutes=1800,seed=0,fixed=[],restarts=3,history,onBest,bankMoves=0,search}={}){
    const field=this.field,w=field.w,parts=field.meta.splices,localOnly=search==='local';
    const n=baseRows.length,rows=baseRows.slice(),locked=new Set(fixed);
    const groups=localOnly?[]:field.loopUnits?.()??[],units=[];
    for(const q of groups){
      const members=Array.from(q.members);
      const variants=Array.isArray(q.variants)?q.variants:Array.from({length:q.variants},(_,i)=>i);
      const u={id:q.id,wires:members,variants,index:units.length};
      units.push(u);
    }
    // A change to a loop shape is atomic. An individual approach to an
    // already-selected loop shape can be rerouted without ripping its mates.
    for(let j=0;j<n;j++){
      const u={id:null,wires:[j],variants:[],index:units.length};
      units.push(u);
    }
    const picks=field.loopPicks??new Map();field.loopPicks=picks;
    let radius=0;
    for(let j=0;j<n;j++){
      const s=field.sizes(j);radius=max(radius,s.stock.tube,s.extension.tube);
      for(const p of parts?.[j]??[])radius=max(radius,p.radius??p.barrel?.radius??0);
    }
    const lattice=new Lattice(n,field.meta.gap??.25,radius,true,field);
    const trace=(row,j)=>({spans:footprint(row,field.sizes(j),parts?.[j],field,j,true),pressure:null});
    for(let j=0;j<n;j++)if(rows[j].found)lattice.add(j,trace(rows[j],j));
    for(const j of locked)lattice.protected.add(j);
    for(const [k,value] of history??[]){
      let cell=lattice.cells.get(k);
      if(!cell){cell={wires:new Map(),cost:[],history:0};lattice.cells.set(k,cell);}
      cell.history=.75*value;
    }
    const base=objective(rows,lattice),attempted=new Uint16Array(units.length),strikes=new Uint8Array(n),lockedUntil=new Uint16Array(n);
    const banks=rows.map((row,j)=>row?.found?[{row,trace:lattice.traces[j],key:routeKey(row)}]:[]);
    let best=base,bestRows=rows.slice(),bestPairs=[...lattice.conflicts()],bestPicks=new Map(picks);
    let s=seed>>>0,completed=0,reroutes=0,misses=0,retained=0,protectionTrials=0,bestRound=0,partnerTrials=0,lastImprove=0,restarted=0,localKept=0;
    let windowTrials=0,windowFound=0;
    const cap=Math.min(300,Math.max(0,floor(rounds))),budget=Math.max(0,floor(maxReroutes));
    const rng=()=>{s=(Math.imul(s,1664525)+1013904223)>>>0;return s/4294967296;};
    const saveBest=round=>{
      const next=objective(rows,lattice);
      if(!betterJoint(next,best))return;
      best=next;bestRows=rows.slice();bestPairs=[...lattice.conflicts()];bestPicks=new Map(picks);bestRound=lastImprove=round;
      onBest?.(bestRows,{...best,base,rounds:round,reroutes,misses,retained,partnerTrials,protectionTrials,localKept},lattice.cells);
    };
    const mutable=u=>u.wires.every(j=>!lattice.protected.has(j));
    const groupId=u=>u.id===null?undefined:picks.get(u.id);
    const setPick=(u,k)=>{if(u.id!==null){if(k===undefined)picks.delete(u.id);else picks.set(u.id,k);}};
    const scoreUnit=u=>{
      let score=0;
      for(const j of u.wires){
        if(!rows[j].found)score+=300;
        for(const p of lattice.pairs[j].values())score+=10+sqrt(p.overlap);
      }
      return u.id===null?score:score/Math.sqrt(u.wires.length);
    };
    const blockUnit=u=>{
      let bestNeighbor=null,priority=0;
      for(const other of units)if(other!==u&&other.id===null&&mutable(other)&&!other.wires.some(j=>u.wires.includes(j))){
        let score=0;
        for(const j of other.wires){
          score+=lattice.touched[j]*.01;
          for(const k of u.wires){
            const pair=lattice.pairs[j].get(k);if(pair)score+=10+sqrt(pair.overlap);
          }
        }
        if(score>priority){bestNeighbor=other;priority=score;}
      }
      return bestNeighbor;
    };
    const chooseVariant=(u,previous,alternate)=>{
      if(!u.variants.length)return previous;
      if(!alternate&&previous!==undefined)return previous;
      const options=u.variants.filter(v=>v!==previous);
      return options.length?options[floor(rng()*options.length)]:previous??u.variants[0];
    };
    const keepOption=(j,row,prepared)=>{
      const key=routeKey(row),bank=banks[j],known=bank.find(q=>q.key===key);
      if(known)return known;
      const candidate={row,key,trace:prepared??trace(row,j)};
      bank.push(candidate);
      if(bank.length>16)bank.shift();
      return candidate;
    };
    const bestOption=(j,candidate,extra=[])=>{
      let found=null,bestCost=Infinity;
      const group=field.meta.loop[j],variant=group?.kind==='catalogue'?(picks.get(group.id)??0):null;
      const pool=new Set([...(candidate?[candidate]:[]),...extra,...banks[j]]);
      for(const entry of pool){
        if(variant!==null&&entry.row.loop?.variant!==variant)continue;
        const bare=entry.row.mm+60*(entry.row.splices??0);
        if(bare>=bestCost-EPS)continue;
        const contacts=lattice.contacts(entry.trace);
        const cost=bare+lattice.congestionCost(entry.trace.spans,contacts);
        if(cost<bestCost-EPS){found={...entry,cost};bestCost=cost;}
      }
      return found;
    };
    const attempt=(taken,steered,hard)=>{
      const all=taken.flatMap(u=>u.wires);
      if(reroutes+all.length>budget)return -1;
      const hot=new Map();
      for(const j of all){
        const cells=[];
        for(const pair of lattice.pairs[j].values())for(const q of pair.cells)cells.push(q);
        hot.set(j,cells.sort((a,b)=>b[1]-a[1]).slice(0,4).map(([k])=>digits(k).map(x=>x*PITCH)));
      }
      const saved=all.map(j=>[j,rows[j],lattice.remove(j)]);
      const variants=taken.map(groupId);
      lattice.track=true;
      lattice.touched.fill(0);
      let ok=true;
      try{
        for(const [i,u] of taken.entries()){
          setPick(u,chooseVariant(u,variants[i],steered));
          for(const j of u.wires){
            // Shared gland passages and sleeve permissions remain governed by
            // the actual field mask; the hard optional probe is for free runs.
            const shared=field.meta.passes?.[j]?.some(q=>q.jackets?.length);
            field.clear.jointBlock=hard&&!shared?(...p)=>lattice.blocks(...p):null;
            field.clear.jointSpliceCost=(wire,site,part)=>lattice.hardwarePrice(wire,site,part,field,hard);
            field.jointWork=rows[j].found?4200:12000;
            field.jointPriceFallback=!rows[j].found;
            const local=[];
            const q=rows[j],points=hot.get(j);
            lattice.activeWire=j;
            if(u.id===null&&q.found&&points.length){
              for(const variants of [
                jointDetours(field,q,j,points,{limit:3}),
                repairCurves(field,q,j,points,{limit:7}),
                jointCrimpMoves(field,q,j,{limit:18}),
              ])for(const row of variants)if(field.validSplice(j,row))local.push({row,trace:trace(row,j)});
            }
            const next=localOnly?null:field.route(j,lattice.price);reroutes++;
            const candidate=next?.found?keepOption(j,next):null;
            if(!localOnly&&!candidate)misses++;
            if(u.id===null&&q.found&&points.length&&(q.loop||!field.segments[j].length)&&
               (!candidate||q.loop&&(candidate.row===q||(next.score??next.mm)-next.mm>100))){
              windowTrials++;
              for(const row of jointWindowRepair(field,q,j,points,lattice.price,localOnly?{limit:2,work:900}:{limit:1})){
                if(!field.validSplice(j,row)||!field.validPayout(j,row))continue;
                local.push({row,trace:trace(row,j)});windowFound++;
              }
            }
            const current=q.found?keepOption(j,q):null;
            const selected=bestOption(j,candidate,[...local,...(current?[current]:[])]);
            if(!selected){ok=false;break;}
            if(selected.row===q){
              retained++;
              strikes[j]=Math.min(255,strikes[j]+1);
            }else{
              strikes[j]=0;
              if(local.some(q=>q.row===selected.row))localKept++;
              keepOption(j,selected.row,selected.trace);
            }
            rows[j]=selected.row;lattice.add(j,selected.trace);
          }
          if(!ok)break;
        }
      }catch(error){ok=false;throw error;
      }finally{
        field.jointWork=undefined;field.jointPriceFallback=false;
        field.clear.jointBlock=null;field.clear.jointSpliceCost=null;lattice.track=false;lattice.activeWire=-1;
        if(!ok){
          for(const j of all)lattice.remove(j);
          for(const [j,row,t] of saved){rows[j]=row;if(t)lattice.add(j,t);}
          for(const [i,u] of taken.entries())setPick(u,variants[i]);
        }
      }
      return ok?Number(saved.some(([j,row])=>rows[j]!==row)):-1;
    };
    const restoreBest=()=>{
      for(let j=0;j<n;j++)lattice.remove(j);
      picks.clear();for(const [k,v] of bestPicks)picks.set(k,v);
      for(let j=0;j<n;j++){
        rows[j]=bestRows[j];if(rows[j].found)lattice.add(j,trace(rows[j],j));
      }
    };

    for(let round=1;round<=cap&&reroutes<budget;round++){
      for(let j=0;j<n;j++)if(lockedUntil[j]&&lockedUntil[j]<=round){
        lockedUntil[j]=0;lattice.protected.delete(j);
      }
      let ranked=units.filter(mutable).map(u=>({u,raw:scoreUnit(u),tie:rng()})).filter(q=>q.raw>0);
      if(!ranked.length){if(lockedUntil.some(Boolean))continue;break;}
      completed=round;lattice.remember(round);
      if(round-lastImprove>24&&restarted<restarts){
        restoreBest();attempted.fill(0);lastImprove=round;restarted++;
        ranked=units.filter(mutable).map(u=>({u,raw:scoreUnit(u),tie:rng()})).filter(q=>q.raw>0);
      }
      ranked.sort((a,b)=>(b.raw/(1+.16*attempted[b.u.index])*(1+.4*b.tie))-
        (a.raw/(1+.16*attempted[a.u.index])*(1+.4*a.tie))||a.u.index-b.u.index);
      const stop=Math.min(budget,reroutes+Math.max(2,ceil((budget-reroutes)/(cap-round+1))));
      let progressed=false;
      for(const {u} of ranked){
        if(reroutes>=stop)break;
        if(!mutable(u)||!scoreUnit(u))continue;
        const tries=attempted[u.index]++;
        const hard=round%4===0&&best.missing+best.pairs<22;
        const steer=u.variants.length>1;
        if(steer&&tries%3!==2){progressed=true;continue;}
        const b=reroutes,ok=attempt([u],steer,hard);
        progressed ||= reroutes>b;
        if(ok>0){saveBest(round);continue;}
        const partner=blockUnit(u);
        if(partner&&u.id===null&&rows[u.wires[0]].found&&strikes[u.wires[0]]>=2&&banks[u.wires[0]].length<=2){
          const j=u.wires[0];lattice.protected.add(j);lockedUntil[j]=round+6;protectionTrials++;
          if(attempt([partner],false,false)>0)saveBest(round);
        }else if(partner&&reroutes+u.wires.length+partner.wires.length<=budget){
          partnerTrials++;
          if(attempt([u,partner],steer||round%3===0,false)>0){
            progressed=true;saveBest(round);
          }
        }
      }
      if(!progressed||best.missing===0&&best.pairs===0)break;
    }
    picks.clear();for(const [id,v] of bestPicks)picks.set(id,v);
    let bankSteps=0,bankChoices=0;
    if(bankMoves&&!best.missing&&best.pairs){
      const grouped=bestRows.map((row,j)=>{
        const group=field.meta.loop[j],variant=picks.get(group?.id)??0,key=routeKey(row);
        return [row,...(locked.has(j)?[]:banks[j].filter(q=>q.key!==key&&
          (group?.kind!=='catalogue'||q.row.loop?.variant===variant)).map(q=>q.row))];
      });
      const selected=routeBank(grouped,trace,field,seed^0x34d15aad,bankMoves);
      bankSteps=selected.steps;bankChoices=selected.total;
      const witness=this.pricedScene(selected.rows,fixed);
      const score=objective(selected.rows,witness.lattice);
      if(betterJoint(score,best)){
        best=score;bestRows=selected.rows;bestPairs=[...witness.lattice.conflicts()];
        onBest?.(bestRows,{...best,base,rounds:completed,reroutes,misses,bankSteps,bankChoices},lattice.cells);
      }
    }
    const stats={...best,base,rounds:completed,reroutes,misses,retained,bestRound,restarted,partnerTrials,protectionTrials,localKept,windowTrials,windowFound,
      bankSteps,bankChoices};
    const remembered=savedHistory(lattice);
    return {rows:bestRows,stats,loopPicks:new Map(bestPicks),history:remembered,...diagnostics(field,bestRows,bestPairs)};
  }
}
