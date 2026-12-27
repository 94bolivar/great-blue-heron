import {directions,launches,directPaths,connectionTemplates,makeArc,pieceLength,motions,straight,reversePath} from './field-launch20.mjs';
import {pieceChords,spanGap} from './field-clear20.mjs';
const EPS=1e-7, RADIUS_CUSHION=1e-6, SPLICE_COST=60;
const {ceil,floor,hypot,min,max,abs}=Math;
const delta=(p,a,b,c)=>[p[0]+a,p[1]+b,p[2]+c];
const move=(p,d,g)=>delta(p,d[0]*g,d[1]*g,d[2]*g);
const sum=p=>p.reduce((n,x)=>n+pieceLength(x),0);
const recenter=(p,o)=>({...p,a:delta(p.a,...o),b:delta(p.b,...o)});
const pathPrice=(price,pieces,radius)=>price(pieceChords(pieces),radius,0,0,0);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const unit=v=>{const d=hypot(...v);return d>EPS?v.map(x=>x/d):null;};
function linePrice(price,line,r,ax,ay,az,bx,by,bz){
  line[0]=ax;line[1]=ay;line[2]=az;line[3]=bx;line[4]=by;line[5]=bz;
  return price(line,r,0,0,0);
}
function spliceIndex(pieces,site){
  return pieces.findIndex((p,i)=>i>0&&p.a.every((x,j)=>abs(x-site.far[j])<EPS)&&
    pieces[i-1].b.every((x,j)=>abs(x-site.near[j])<EPS));
}

export function latticePitch(bend,target=5.4){
  const r=bend+RADIUS_CUSHION;
  const first=max(1,ceil(r/6)),last=max(first,floor(r/4));
  return r/min(last,max(first,Math.round(r/target)));
}

class Grid {
  constructor(anchor,bounds,pitch){
    this.pitch=pitch;this.base=new Float64Array(3);this.dims=new Uint16Array(3);
    for(let j=0;j<3;j++){
      const a=floor((bounds[j]-anchor[j])/pitch),b=ceil((bounds[j+3]-anchor[j])/pitch);
      this.base[j]=anchor[j]+pitch*a;this.dims[j]=b-a+1;
    }
    this.Y=this.dims[1];this.Z=this.dims[2];this.YZ=this.Y*this.Z;this.nodes=6*this.dims[0]*this.YZ;
  }
  snap(p){return p.map((x,j)=>floor((x-this.base[j])/this.pitch+.5));}
  where(i){return Array.from(this.base,(x,j)=>x+this.pitch*i[j]);}
  key(h,i){const [x,y,z]=i;if(x<0||y<0||z<0||x>=this.dims[0]||y>=this.Y||z>=this.Z)return -1;return 6*(x*this.YZ+y*this.Z+z)+h;}
  node(n){const q=floor(n/6);return [floor(q/this.YZ),floor(q/this.Z)%this.Y,q%this.Z];}
}

class Queue {
  constructor(n=65536){this.states=new Int32Array(n);this.keys=new Float64Array(n);this.n=0;this.key=0;}
  push(state,key){
    if(this.n===this.states.length){const ids=new Int32Array(this.n*2),keys=new Float64Array(this.n*2);ids.set(this.states);keys.set(this.keys);this.states=ids;this.keys=keys;}
    const v=this.states,f=this.keys;let j=this.n++;
    while(j>0){const k=(j-1)>>1;if(f[k]<=key)break;v[j]=v[k];f[j]=f[k];j=k;}
    v[j]=state;f[j]=key;
  }
  pop(){
    const v=this.states,f=this.keys,q=v[0],end=--this.n,carry=v[end],priority=f[end];this.key=f[0];let j=0;
    for(let k=1;k<end;k=2*j+1){if(k+1<end&&f[k+1]<f[k])k++;if(f[k]>=priority)break;f[j]=f[k];v[j]=v[k];j=k;}
    f[j]=priority;v[j]=carry;return q;
  }
}

// Keep both resources before any finite stock limit; after the splice, only
// score can affect future relaxations. Retired labels remain as backpointers.
class PricedLabels {
  constructor(queue,stockStates){
    this.q=queue;this.stockStates=stockStates;this.head=new Map();this.rows=[];
  }
  dominated(state,mm,cost){
    const useStock=state<this.stockStates,rows=this.rows;
    for(let j=this.head.get(state)??-1;j>=0;j=rows[j].next){
      const r=rows[j];
      if(r.cost<=cost+EPS&&(!useStock||r.mm<=mm))return true;
    }
    return false;
  }
  add(state,mm,cost,key,parent,edge,splice=-1){
    if(this.dominated(state,mm,cost))return;
    const rows=this.rows,useStock=state<this.stockStates,id=rows.length;
    let first=this.head.get(state)??-1,prev=-1;
    for(let j=first;j>=0;){
      const r=rows[j],next=r.next;
      if(cost<=r.cost+EPS&&(!useStock||mm<=r.mm)){
        r.live=false;
        if(prev<0)first=next;else rows[prev].next=next;
      }else prev=j;
      j=next;
    }
    rows.push({state,mm,cost,parent,edge,splice,next:first,live:true});
    this.head.set(state,id);this.q.push(id,key);
  }
}

const common=new Map();
function templates(bend,pitch,turn,compact){
  const r=bend+RADIUS_CUSHION,k=`${r}:${pitch}:${turn}:${compact}`;
  if(common.has(k))return common.get(k);
  const table=Array.from({length:6},()=>[]);
  for(const m of motions(r,pitch,turn,compact))table[m.from].push({...m,line:pieceChords(m.pieces),
    startsArc:m.pieces[0].r!==undefined,endsArc:m.pieces.at(-1).r!==undefined});
  common.set(k,table);return table;
}

// The second layer is reachable only via an actual checked crimp, before
// factory stock is exhausted. Price is an additive, nonnegative surcharge
// on swept chords, not a contribution to stock or terminal relief.
export class HeadingField {
  constructor(clear,turn=Math.PI/2){
    this.clear=clear;this.turn=turn;this.q=new Queue();this.clock=0;this.size=0;
  }
  capacity(n){
    if(this.size>=n)return;
    this.size=n;this.stamp=new Uint32Array(n);this.cost=new Float64Array(n);
    this.parent=new Int32Array(n);this.edge=new Int8Array(n);this.sp=new Int8Array(n);
  }
  terminalCheck(wire,r,pieces,a,b){
    for(let j=0;j<pieces.length;j++){
      const p=pieces[j],stub=(j===0?a.stub:undefined)??(j===pieces.length-1?b.stub:undefined)??-1;
      if(!this.clear.piece(wire,r,p,stub))return false;
    }
    return true;
  }
  connect(wire,a,b,profile,bounds,{stock=Infinity,splice=[],extension=profile,work=18000,spliceCost=SPLICE_COST,analytic=true,price,priceFallback=true}={}){
    let best=Infinity,bestMm=Infinity,bestPieces=null;
    if(!splice.length)for(const p of directPaths(a,b,profile.bend,this.turn)){
      const mm=sum(p);
      if(mm<best&&mm<=stock+EPS&&this.terminalCheck(wire,profile.tube,p,a,b)){
        const score=price?mm+pathPrice(price,p,profile.tube):mm;
        if(score<best||!bestPieces){best=score;bestMm=mm;bestPieces=p;}
      }
    }
    const chord=hypot(a.at[0]-b.at[0],a.at[1]-b.at[1],a.at[2]-b.at[2]);
    if(best<=chord+EPS||!splice.length&&chord>stock+EPS){
      if(!bestPieces)return null;
      const route={mm:bestMm,pieces:bestPieces,splices:0,expanded:0};
      if(price)route.score=best;
      return route;
    }
    let initialSplice=null;
    if(splice.length&&analytic){
      initialSplice=this.shortSplice(wire,a,b,profile,bounds,splice,extension,price,spliceCost,priceFallback);
      if(initialSplice)best=initialSplice.score??initialSplice.mm+spliceCost;
    }else if(analytic&&chord<=stock){
      const z0=max(a.at[2],b.at[2]),z1=bounds[5],levels=[z0+profile.bend,z0+2*profile.bend,z1-profile.tube-1];
      const seen=new Set(levels);for(const row of this.clear.meta.obstacles){
        const h=this.clear.w.gh[3*row+2]+profile.tube+1;if(h>z0&&h<z1&&!seen.has(h)){seen.add(h);levels.push(h);}
      }
      levels.sort((a,b)=>b-a);let tested=0;
      for(const path of connectionTemplates(a,b,profile.bend,this.turn,levels.slice(0,8))){
        const mm=sum(path);if(mm<=stock+EPS&&mm<best-EPS&&this.terminalCheck(wire,profile.tube,path,a,b)){
          const score=price?mm+pathPrice(price,path,profile.tube):mm;
          if(score<best-EPS||!bestPieces){
            best=score;bestMm=mm;bestPieces=path;
            if(price?score<=chord+EPS:mm<chord*1.12)break;
          }
        }
        if(++tested>=(price?100:380))break;
      }
    }
    const analyticScore=best;
    const fallback=()=>{
      if(initialSplice)return initialSplice;
      if(bestPieces){
        const route={mm:bestMm,pieces:bestPieces,splices:0,expanded:0};
        if(price)route.score=analyticScore;
        return route;
      }
      // A bounded priced search can spend its budget avoiding congestion
      // without reaching a valid terminal. Retry for physical reachability.
      if(!price||!priceFallback||!work&&(!splice.length||!analytic))return null;
      const route=this.connect(wire,a,b,profile,bounds,{stock,splice,extension,work,spliceCost,analytic});
      if(!route)return null;
      const {site,pieces}=route;
      if(!site)route.score=route.mm+pathPrice(price,pieces,profile.tube);
      else{
        const i=spliceIndex(pieces,site),part=splice.find(c=>c.id===site.part);
        route.score=route.mm+spliceCost+pathPrice(price,pieces.slice(0,i),profile.tube)
          +linePrice(price,new Float64Array(7),part.radius,...site.near,...site.far)
          +pathPrice(price,pieces.slice(i),extension.tube);
      }
      return route;
    };
    if(!work)return fallback();
    const front=new Grid(a.anchor??a.at,bounds,latticePitch(profile.bend));
    const first=this.searchGrid(wire,a,b,profile,front,stock,splice,extension,work,spliceCost,price,best);
    if(!price&&first)return first;
    if(!price&&(initialSplice||bestPieces))return fallback();
    const bound=first?.score??best;
    // Ordinary paths can search backward; mixed factory stock must keep its
    // physical orientation even when the extension fixes the grid phase.
    const bend=splice.length?extension.bend:profile.bend;
    const other=new Grid(b.anchor??b.at,bounds,latticePitch(bend));
    const retry=splice.length?this.searchGrid(wire,a,b,profile,other,stock,splice,extension,work,spliceCost,price,bound)
      :this.searchGrid(wire,b,a,profile,other,stock,splice,extension,work,spliceCost,price,bound);
    if(retry&&!splice.length)retry.pieces=reversePath(retry.pieces);
    const exact=retry??first;
    if(price&&work>=3200&&(!exact||exact.score-exact.mm-(exact.splices??0)*spliceCost>160)){
      // Price both wide-end portfolios too when the cheaper lattice search
      // has found no route, or only one that still pays for a true conflict.
      const compact=new Grid(b.anchor??b.at,bounds,latticePitch(bend,4.6));
      const wide=this.searchGrid(wire,a,b,profile,compact,stock,splice,extension,
        Math.ceil(work*.5),spliceCost,price,exact?.score??best,true,1,true);
      if(wide)return wide;
    }
    if(exact)return exact;
    if(!price&&work>=5000){
      const compact=new Grid(b.anchor??b.at,bounds,latticePitch(bend,4.6));
      const last=this.searchGrid(wire,a,b,profile,compact,stock,splice,extension,work*2,spliceCost,price,best,true,1.35);
      if(last)return last;
      const wide=this.searchGrid(wire,a,b,profile,compact,stock,splice,extension,work*2,spliceCost,price,best,true,1.35,true);
      if(wide)return wide;
    }
    return fallback();
  }
  searchGrid(wire,a,b,profile,grid,stock,splice,extension,work,spliceCost,price,best,compact=false,bias=1,compound=false){
    const pitch=grid.pitch,T=templates(profile.bend,pitch,this.turn,compact),U=splice.length?templates(extension.bend,pitch,this.turn,compact):T;
    const stockBound=Number.isFinite(stock)||splice.some(c=>Number.isFinite(c.stock));
    const S=launches(a,grid,profile.bend,ps=>this.terminalCheck(wire,profile.tube,ps,a,{}),false,compact,
      price&&((ps)=>pathPrice(price,ps,profile.tube)),stockBound,compound);
    if(!S.length)return null;
    const targetTube=splice.length?extension.tube:profile.tube,targetBend=splice.length?extension.bend:profile.bend;
    const E=launches(b,grid,targetBend,ps=>this.terminalCheck(wire,targetTube,ps,{},b),true,compact,
      price&&((ps)=>pathPrice(price,ps,targetTube)),!splice.length&&stockBound,compound);
    if(!E.length)return null;
    // At the same point and tangent, a wire that has just ended in an arc
    // cannot immediately start another. Retain this bit in both layers so
    // a cheaper arc-ending label cannot prune the feasible straight label.
    const Q=this.q;Q.n=0;const N=grid.nodes,plane=N*2,end=new Map(),start=new Map();
    for(const q of E){
      let group=end.get(q.id);if(!group)end.set(q.id,group=[]);
      group.push(q);
    }
    const labels=price?new PricedLabels(Q,stockBound?plane:0):null;
    const spliceLine=price&&splice.length?new Float64Array(7):null;
    const edgeCosts=price?new Map():null;
    if(!labels)this.capacity(plane*(splice.length?2:1));
    const clock=labels?0:++this.clock,G=this.cost,seen=this.stamp,back=this.parent,edge=this.edge,crimp=this.sp;
    const base=grid.base,Y=grid.Y,Z=grid.Z,YZ=grid.YZ,DX=grid.dims[0];
    const b0=b.at[0],b1=b.at[1],b2=b.at[2];
    for(const [i,l] of S.entries()){
      const state=l.id+(l.pieces.at(-1).r===undefined?0:N);
      if(l.mm>stock+EPS||!labels&&seen[state]===clock&&G[state]<=l.mm)continue;
      const [j,k,m]=grid.node(l.id),d=hypot(base[0]+pitch*j-b0,base[1]+pitch*k-b1,base[2]+pitch*m-b2);
      if(!splice.length&&l.mm+d>stock+EPS)continue;
      if(labels){
        if(l.cost+d<best-EPS)labels.add(state,l.mm,l.cost,l.cost+d,-1,-1,i);
      }else{
        start.set(state,l);seen[state]=clock;G[state]=l.mm;back[state]=-1;edge[state]=-1;Q.push(state,l.mm+d*bias);
      }
    }
    let expanded=0,stop=-1,terminal=null,built=null,finishMm=0;
    while(Q.n&&expanded<work){
      const id=Q.pop(),label=labels?.rows[id];
      if(label&&!label.live)continue;
      const s=label?label.state:id,g=label?label.cost:G[s],mm=label?label.mm:g;
      const layer=s>=plane?1:0,fromArc=s%plane>=N,n=s%N,h=n%6,v=floor(n/6),iz=v%Z,iy=floor(v/Z)%Y,ix=floor(v/YZ);
      const x=base[0]+pitch*ix,y=base[1]+pitch*iy,z=base[2]+pitch*iz;
      const dPoint=hypot(x-b0,y-b1,z-b2),lower=g+dPoint;
      if(!labels&&Q.key>g+dPoint*bias+EPS)continue;
      if(lower>=best-EPS){if(bias===1)break;continue;}
      if(!splice.length||layer){
        for(const out of end.get(n)??[]){
          const score=g+out.cost;
          if(score<best-EPS&&(!fromArc||out.pieces[0].r===undefined)&&(layer||mm+out.mm<=stock+EPS)){
            // A crimp route still needs the whole-prefix/whole-suffix clearance
            // check. Do not let a failed candidate prune other priced terminals.
            const candidate=layer?this.unroll(id,out,start,S,grid,T,U,splice,labels):null;
            if(!candidate||this.spliceGap(wire,candidate,profile,extension)){
              best=score;stop=id;terminal=out;finishMm=mm+out.mm;built=candidate;
              if(bias!==1)break;
            }
          }
        }
      }
      if(bias!==1&&stop>=0)break;
      expanded++;
      const radius=layer?extension.tube:profile.tube,table=layer?U:T,turns=table[h];
      for(let step=0;step<turns.length;step++){
        const t=turns[step],d=t.delta,i=ix+d[0],j=iy+d[1],k=iz+d[2];
        if(fromArc&&t.startsArc||i<0||i>=DX||j<0||j>=Y||k<0||k>=Z)continue;
        const next=layer*plane+(t.endsArc?N:0)+6*(YZ*i+Z*j+k)+t.to,c=g+t.mm,used=labels?mm+t.mm:c;
        if(c>=best||!layer&&used>stock+EPS||(!labels&&seen[next]===clock&&G[next]<=c+EPS))continue;
        const dEnd=hypot(base[0]+pitch*i-b0,base[1]+pitch*j-b1,base[2]+pitch*k-b2),lower=c+dEnd;
        if(lower>=best-EPS||!splice.length&&(labels?used+dEnd:lower)>stock+EPS)continue;
        if(labels&&labels.dominated(next,used,c))continue;
        if(labels){
          // Stock-Pareto labels at the same location see identical swept
          // geometry and congestion for a transition, despite different costs.
          const motion=(layer*N+n)*64+step;
          let extra=edgeCosts?.get(motion);
          if(extra===undefined){
            extra=this.clear.run(wire,radius,t.line,x,y,z)?price(t.line,radius,x,y,z):Infinity;
            edgeCosts?.set(motion,extra);
          }
          const cost=c+extra,key=cost+dEnd;
          if(key<best-EPS)labels.add(next,used,cost,key,id,step);
        }else if(this.clear.run(wire,radius,t.line,x,y,z)){
          seen[next]=clock;G[next]=c;back[next]=s;edge[next]=step;Q.push(next,c+dEnd*bias);
        }
      }
      if(layer||splice.length===0)continue;
      const d=directions[h];
      for(let j=0;j<splice.length;j++){
        const c=splice[j],separation=c.separation??c.length,span=ceil((c.before+separation+c.after)/pitch),sz=span*pitch;
        if(mm+c.before>c.stock+EPS)continue;
        const i=ix+span*d[0],k=iy+span*d[1],m=iz+span*d[2];
        if(i<0||i>=DX||k<0||k>=Y||m<0||m>=Z)continue;
        const next=plane+6*(YZ*i+Z*k+m)+h,total=g+sz+spliceCost;
        if(total>=best||(!labels&&seen[next]===clock&&G[next]<=total+EPS))continue;
        if(labels&&labels.dominated(next,mm+sz,total))continue;
        const near=[x+c.before*d[0],y+c.before*d[1],z+c.before*d[2]],far=move(near,d,separation),tail=[x+sz*d[0],y+sz*d[1],z+sz*d[2]];
        if(!this.clear.segment(wire,profile.tube,x,y,z,...near)||!this.clear.spliceSpace(wire,near,d,c)||
           !this.clear.segment(wire,extension.tube,...far,...tail))continue;
        const dEnd=hypot(tail[0]-b0,tail[1]-b1,tail[2]-b2);
        if(labels){
          const cost=total+linePrice(price,spliceLine,profile.tube,x,y,z,...near)
            +(this.clear.jointSpliceCost?this.clear.splicePrice:linePrice(price,spliceLine,c.radius,...near,...far))
            +linePrice(price,spliceLine,extension.tube,...far,...tail);
          const key=cost+dEnd;
          if(key<best-EPS)labels.add(next,mm+sz,cost,key,id,-2,j);
        }else{
          seen[next]=clock;G[next]=total;back[next]=s;edge[next]=-2;crimp[next]=j;
          Q.push(next,total+dEnd*bias);
        }
      }
    }
    if(stop<0)return null;
    const route=built??this.unroll(stop,terminal,start,S,grid,T,U,splice,labels);
    const {pieces,site}=route,splices=site?1:0;
    const result={mm:labels?finishMm:best-splices*spliceCost,pieces,splices,expanded,site};
    if(labels)result.score=best;
    return result;
  }
  unroll(stop,out,start,launch,grid,T,U,splice,labels){
    const N=grid.nodes,rows=labels?.rows,back=this.parent,edges=this.edge;
    let at=stop,site=null;const chunks=[out.pieces];
    for(;;){
      const l=rows?.[at],p=l?l.parent:back[at],s=l?l.state:at;
      if(p<0){chunks.push((l?launch[l.splice]:start.get(s)).pieces);break;}
      const prev=rows?rows[p].state:p,idx=prev%N,h=idx%6,origin=grid.where(grid.node(idx));
      const edge=l?l.edge:edges[at];
      if(edge===-2){
        const c=splice[l?l.splice:this.sp[at]],d=directions[h],near=move(origin,d,c.before),far=move(near,d,c.separation??c.length);
        site={near,far,heading:h,part:c.id,nearTerminal:c.near,farTerminal:c.far};
        chunks.push([straight(origin,near),straight(far,grid.where(grid.node(s%N)))]);
      }else{
        const row=(prev>=2*N?U:T)[h][edge];
        chunks.push(row.pieces.map(p=>recenter(p,origin)));
      }
      at=p;
    }
    return {pieces:chunks.reverse().flat(),site};
  }
  spliceGap(wire,route,profile,extension){
    const {pieces,site}=route,i=spliceIndex(pieces,site);
    return i>0&&spanGap(pieces.slice(0,i),pieces.slice(i),profile.tube+extension.tube+this.clear.meta.gap)&&
      (!this.clear.ownSplice||this.clear.ownSplice(wire,route,profile,extension));
  }
  shortSplice(wire,a,b,profile,bounds,options,extension,price,spliceCost,priceFallback){
    const candidates=[],line=price?new Float64Array(7):null,u=unit(a.axis);
    const aim=unit(b.at.map((x,k)=>x-a.at[k]))??u,R=profile.bend+RADIUS_CUSHION;
    const radials=[];
    for(const n of [aim,...directions,[1,1,1],[1,1,-1],[-1,-1,1],[-1,-1,-1],[1,-1,1],[-1,1,-1]]){
      const d=dot(n,u),v=unit(n.map((x,k)=>x-d*u[k]));
      if(v&&!radials.some(q=>dot(q,v)>1-EPS))radials.push(v);
    }
    const add=(c,prefix,d,used)=>{
      if(used>c.stock+EPS||!this.terminalCheck(wire,profile.tube,prefix,a,{}))return;
      const separation=c.separation??c.length,near=prefix.at(-1).b,far=move(near,d,separation);
      const relief=move(far,d,c.after);
      if(!this.clear.spliceSpace(wire,near,d,c)||!this.clear.segment(wire,extension.tube,...far,...relief))return;
      const surcharge=price?spliceCost+pathPrice(price,prefix,profile.tube)+
        (this.clear.jointSpliceCost?this.clear.splicePrice:linePrice(price,line,c.radius,...near,...far)):0;
      const lower=used+separation+surcharge+hypot(far[0]-b.at[0],far[1]-b.at[1],far[2]-b.at[2]);
      const preference=extension.bend*max(0,-dot(d,aim));
      candidates.push({used,c,prefix,near,far,d,surcharge,lower,rank:lower+preference});
    };
    const launch=(c,stock,minimum,angles,normals,fractions)=>{
      const limit=min(this.turn,Math.PI/2,stock/R);
      for(const scale of angles){
        const theta=limit*scale;
        if(theta<=EPS)continue;
        const spare=max(0,stock-R*theta),cos=Math.cos(theta),sin=Math.sin(theta);
        for(const n of normals){
          const d=u.map((x,k)=>x*cos+n[k]*sin);
          for(const f of fractions){
            const before=f*spare,after=f<0?0:spare-before,lead=max(0,before);
            const at=move(a.at,u,a.relief+lead),arc=makeArc(at,u,n,R,theta);
            const near=move(arc.b,d,c.before+after);
            add(c,[straight(a.at,at),arc,straight(arc.b,near)],d,minimum+lead+R*theta+after);
          }
        }
      }
    };
    for(const c of options){
      const minimum=a.relief+c.before,stock=c.stock-minimum;
      if(stock<-EPS)continue;
      for(const extra of [0,.24,.59,1]){
        const mm=minimum+max(0,stock)*extra;
        add(c,[straight(a.at,move(a.at,u,mm))],u,mm);
      }
      launch(c,stock,minimum,[1,.75,.45,.3333333333,.1333333333],radials,[-1,0,.6]);
    }
    if(!candidates.length){
      // A short factory lead can reach only one oblique barrel pocket.
      // Refine the full radial circle and the stock-limited bend boundary.
      const v=unit(directions.find(axis=>abs(dot(axis,u))<.7).map((x,k,axis)=>x-u[k]*dot(axis,u)));
      const n=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];
      const dense=Array.from({length:24},(_,i)=>v.map((x,k)=>x*Math.cos(i*Math.PI/12)+n[k]*Math.sin(i*Math.PI/12)));
      for(const c of options){
        const minimum=a.relief+c.before,stock=c.stock-minimum;
        if(stock>=0)launch(c,stock,minimum,[1,.99,.95,.9,.82,.67,.5],dense,[-1,0,.25,.5,.75]);
      }
    }
    candidates.sort((a,b)=>a.rank-b.rank);let best=null;
    // Preserve distinct exit headings rather than spending the whole quota on
    // fractional changes at the same socket.
    const chosen=[],rest=[];
    for(const q of candidates){
      if(chosen.some(p=>dot(p.d,q.d)>.985&&hypot(...p.near.map((x,k)=>x-q.near[k]))<8))rest.push(q);
      else chosen.push(q);
    }
    for(const [idx,v] of [...chosen,...rest].slice(0,16).entries()){
      if(best&&v.lower>=(best.score??best.mm)-EPS)continue;
      const {c,near,far,d,prefix}=v;
      const a={at:far,axis:d,relief:c.after};
      const route=this.connect(wire,a,b,extension,bounds,{work:idx<(price?2:6)?(price?1200:5500):0,price,priceFallback});
      if(route){
        const separation=c.separation??c.length,mm=v.used+separation+route.mm;
        const score=price?v.used+separation+v.surcharge+route.score:mm;
        const draft={mm,pieces:[...prefix,...route.pieces],splices:1,expanded:route.expanded,
          site:{near,far,axis:d,part:c.id,nearTerminal:c.near,farTerminal:c.far}};
        if((!best||score<(best.score??best.mm))&&this.spliceGap(wire,draft,profile,extension)){
          best=draft;
          if(price)best.score=score;
        }
      }
    }
    return best;
  }
}
