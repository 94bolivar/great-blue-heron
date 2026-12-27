import {directions,launches,directPaths,connectionTemplates,makeArc,pieceLength,motions,straight} from './field-launch20.mjs';
import {pieceChords,spanGap} from './field-clear20.mjs';
const PITCH=6, EPS=1e-7, SPLICE_COST=60;
const {ceil,floor,hypot,min,max,abs}=Math;
const delta=(p,a,b,c)=>[p[0]+a,p[1]+b,p[2]+c];
const move=(p,d,g)=>delta(p,d[0]*g,d[1]*g,d[2]*g);
const sum=p=>p.reduce((n,x)=>n+pieceLength(x),0);
const recenter=(p,o)=>({...p,a:delta(p.a,...o),b:delta(p.b,...o)});

class Grid {
  constructor(anchor,bounds){
    this.base=new Float64Array(3);this.dims=new Uint16Array(3);
    for(let j=0;j<3;j++){
      const a=floor((bounds[j]-anchor[j])/PITCH),b=ceil((bounds[j+3]-anchor[j])/PITCH);
      this.base[j]=anchor[j]+PITCH*a;this.dims[j]=b-a+1;
    }
    this.Y=this.dims[1];this.Z=this.dims[2];this.YZ=this.Y*this.Z;this.nodes=6*this.dims[0]*this.YZ;
  }
  snap(p){return p.map((x,j)=>floor((x-this.base[j])/PITCH+.5));}
  where(i){return Array.from(this.base,(x,j)=>x+PITCH*i[j]);}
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

const common=new Map();
function templates(radius,turn){
  const R=ceil(radius/PITCH)*PITCH,k=R+':'+turn;if(common.has(k))return common.get(k);
  const table=Array.from({length:6},()=>[]);
  for(const m of motions(R,PITCH,turn))table[m.from].push({...m,line:pieceChords(m.pieces)});
  common.set(k,table);return table;
}

// Labels are shortest discovered lengths on a directed lattice. The heap
// relaxes only reachable headings; the second layer is reachable only via
// an actual checked crimp, before the factory stock is exhausted.
export class HeadingField {
  constructor(clear,turn=Math.PI/2){
    this.clear=clear;this.turn=turn;this.q=new Queue();this.clock=0;this.size=0;
  }
  capacity(n){
    if(this.size>=n)return;
    this.size=n;this.stamp=new Uint32Array(n);this.cost=new Float64Array(n);
    this.parent=new Int32Array(n);this.edge=new Int8Array(n);this.sp=new Int8Array(n);this.roll=new Int8Array(n);
  }
  terminalCheck(wire,r,pieces,a,b){
    for(let j=0;j<pieces.length;j++){
      const p=pieces[j],stub=(j===0?a.stub:undefined)??(j===pieces.length-1?b.stub:undefined)??-1;
      if(!this.clear.run(wire,r,pieceChords([p]),0,0,0,stub))return false;
    }
    return true;
  }
  connect(wire,a,b,profile,bounds,{stock=Infinity,splice=[],extension=profile,work=18000,spliceCost=SPLICE_COST,analytic=true}={}){
    let best=Infinity,bestPieces=null;
    if(!splice.length)for(const p of directPaths(a,b,profile.bend,this.turn)){
      const c=sum(p);if(c<best&&c<=stock+EPS&&this.terminalCheck(wire,profile.tube,p,a,b)){best=c;bestPieces=p;}
    }
    const chord=hypot(a.at[0]-b.at[0],a.at[1]-b.at[1],a.at[2]-b.at[2]);
    if(best<=chord+EPS||!splice.length&&chord>stock+EPS)return bestPieces?{mm:best,pieces:bestPieces,splices:0,expanded:0}:null;
    let initialSplice=null;
    if(splice.length&&analytic){
      initialSplice=this.shortSplice(wire,a,b,profile,bounds,splice,extension);
      if(initialSplice)best=initialSplice.mm+spliceCost;
    }else if(analytic&&chord<=stock){
      const z0=max(a.at[2],b.at[2]),z1=bounds[5],levels=[z0+profile.bend,z0+2*profile.bend,z1-profile.tube-1];
      const seen=new Set(levels);for(const row of this.clear.meta.obstacles){
        const h=this.clear.w.gh[3*row+2]+profile.tube+1;if(h>z0&&h<z1&&!seen.has(h)){seen.add(h);levels.push(h);}
      }
      levels.sort((a,b)=>b-a);let tested=0;
      for(const path of connectionTemplates(a,b,profile.bend,this.turn,levels.slice(0,8))){
        const mm=sum(path);if(mm<=stock+EPS&&mm<best-EPS&&this.terminalCheck(wire,profile.tube,path,a,b)){
          best=mm;bestPieces=path;if(mm<chord*1.12)break;
        }
        if(++tested>=380)break;
      }
    }
    const fallback=()=>initialSplice??(bestPieces?{mm:best,pieces:bestPieces,splices:0,expanded:0}:null);
    if(!work)return fallback();
    const grid=new Grid(a.anchor??a.at,bounds),T=templates(profile.bend,this.turn),U=splice.length?templates(extension.bend,this.turn):T;
    const S=launches(a,grid,profile.bend,ps=>this.terminalCheck(wire,profile.tube,ps,a,{}));
    if(!S.length)return fallback();
    const targetTube=splice.length?extension.tube:profile.tube,targetBend=splice.length?extension.bend:profile.bend;
    const E=launches(b,grid,targetBend,ps=>this.terminalCheck(wire,targetTube,ps,{},b),true);
    if(!E.length)return fallback();
    const Q=this.q;Q.n=0;const N=grid.nodes,end=new Map(E.map(q=>[q.id,q])),start=new Map(S.map(q=>[q.id,q]));
    this.capacity(N*(splice.length?2:1));const clock=++this.clock,G=this.cost,seen=this.stamp,back=this.parent,edge=this.edge,crimp=this.sp;
    const base=grid.base,Y=grid.Y,Z=grid.Z,YZ=grid.YZ,DX=grid.dims[0];
    const b0=b.at[0],b1=b.at[1],b2=b.at[2];
    for(const l of S){
      if(l.mm>stock+EPS||seen[l.id]===clock&&G[l.id]<=l.mm)continue;
      const [j,k,m]=grid.node(l.id),d=hypot(base[0]+PITCH*j-b0,base[1]+PITCH*k-b1,base[2]+PITCH*m-b2);
      if(!splice.length&&l.mm+d>stock+EPS)continue;
      seen[l.id]=clock;G[l.id]=l.mm;back[l.id]=-1;edge[l.id]=-1;Q.push(l.id,l.mm+d);
    }
    let expanded=0,stop=-1;
    while(Q.n&&expanded<work){
      const s=Q.pop(),g=G[s],layer=s>=N?1:0,n=s-layer*N,h=n%6,v=floor(n/6),iz=v%Z,iy=floor(v/Z)%Y,ix=floor(v/YZ);
      const x=base[0]+PITCH*ix,y=base[1]+PITCH*iy,z=base[2]+PITCH*iz;
      const lower=g+hypot(x-b0,y-b1,z-b2);
      if(Q.key>lower+EPS)continue;if(lower>=best-EPS)break;
      if(!splice.length||layer){const out=end.get(n);
        if(out&&g+out.mm<best&&(!splice.length?g+out.mm<=stock+EPS:true)){best=g+out.mm;stop=s;}}
      expanded++;
      const radius=layer?extension.tube:profile.tube,table=layer?U:T,turns=table[h];
      for(let step=0;step<turns.length;step++){
        const t=turns[step],d=t.delta,i=ix+d[0],j=iy+d[1],k=iz+d[2];
        if(i<0||i>=DX||j<0||j>=Y||k<0||k>=Z)continue;
        const next=layer*N+6*(YZ*i+Z*j+k)+t.to,c=g+t.mm;
        if(c>=best||!layer&&c>stock+EPS||seen[next]===clock&&G[next]<=c+EPS)continue;
        const score=c+hypot(base[0]+PITCH*i-b0,base[1]+PITCH*j-b1,base[2]+PITCH*k-b2);
        if(score>=best-EPS||!splice.length&&score>stock+EPS)continue;
        if(!this.clear.run(wire,radius,t.line,x,y,z))continue;
        seen[next]=clock;G[next]=c;back[next]=s;edge[next]=step;Q.push(next,score);
      }
      if(layer||splice.length===0)continue;
      const d=directions[h];
      for(let j=0;j<splice.length;j++){
        const c=splice[j],span=ceil((c.before+c.length+c.after)/PITCH),sz=span*PITCH;
        if(g+c.before>c.stock+EPS)continue;
        const i=ix+span*d[0],k=iy+span*d[1],m=iz+span*d[2];
        if(i<0||i>=DX||k<0||k>=Y||m<0||m>=Z)continue;
        const next=N+6*(YZ*i+Z*k+m)+h,total=g+sz+spliceCost;
        if(total>=best||seen[next]===clock&&G[next]<=total+EPS)continue;
        const near=[x+c.before*d[0],y+c.before*d[1],z+c.before*d[2]],far=move(near,d,c.length),tail=[x+sz*d[0],y+sz*d[1],z+sz*d[2]];
        if(!this.clear.segment(wire,profile.tube,x,y,z,...near)||!this.clear.spliceSpace(wire,near,d,c)||
           !this.clear.segment(wire,extension.tube,...far,...tail))continue;
        seen[next]=clock;G[next]=total;back[next]=s;edge[next]=-2;crimp[next]=j;this.roll[next]=this.clear.spliceRoll;
        Q.push(next,total+hypot(tail[0]-b0,tail[1]-b1,tail[2]-b2));
      }
    }
    if(stop<0)return fallback();
    let at=stop,splices=0,site=null;const chunks=[end.get(stop%N).pieces];
    while(back[at]>=0){
      const p=back[at],idx=p%N,h=idx%6,origin=grid.where(grid.node(idx));
      if(edge[at]===-2){
        const c=splice[crimp[at]],d=directions[h],near=move(origin,d,c.before),far=move(near,d,c.length);
        site={near,far,heading:h,roll:this.roll[at],part:c.id,nearTerminal:c.near,farTerminal:c.far};splices++;
        chunks.push([straight(origin,near),straight(far,grid.where(grid.node(at%N)))]);
      }else{
        const row=(p>=N?U:T)[h][edge[at]];
        chunks.push(row.pieces.map(p=>recenter(p,origin)));
      }
      at=p;
    }
    chunks.push(start.get(at).pieces);
    const pieces=chunks.reverse().flat();
    if(site){
      const index=pieces.findIndex((p,i)=>i>0&&p.a.every((x,j)=>abs(x-site.far[j])<EPS)&&
        pieces[i-1].b.every((x,j)=>abs(x-site.near[j])<EPS));
      if(index<0||!spanGap(pieces.slice(0,index),pieces.slice(index),profile.tube+extension.tube+this.clear.meta.gap))return fallback();
    }
    return {mm:best-splices*spliceCost,pieces,splices,expanded,site};
  }
  shortSplice(wire,a,b,profile,bounds,options,extension){
    const h0=directions.findIndex(v=>v.every((x,i)=>Math.abs(x-a.axis[i])<EPS));if(h0<0)return null;
    const candidates=[];
    for(const c of options)for(let h=0;h<6;h++){
      const d=directions[h],same=h===h0;
      if(h===(h0+3)%6)continue;
      const arcCost=same?0:Math.PI/2*profile.bend,slack=c.stock-a.relief-c.before-arcCost;
      if(slack<=EPS)continue;
      for(const extra of [0,.125,.33,.56,.81,.99]){
        const gap=slack*extra,bridge=same?gap:Math.min(gap,6),head=a.relief+gap-bridge;
        const p=move(a.at,a.axis,head),arc=same?null:makeArc(p,a.axis,d,profile.bend,Math.PI/2);
        const shoulder=arc?arc.b:p,near=move(shoulder,d,c.before+bridge);
        const prefix=arc?[straight(a.at,p),arc,straight(shoulder,near)]:[straight(a.at,near)];
        const used=sum(prefix),far=move(near,d,c.length);
        if(used>c.stock||!this.terminalCheck(wire,profile.tube,prefix,a,{})||!this.clear.spliceSpace(wire,near,d,c))continue;
        candidates.push({used,c,prefix,near,far,h,roll:this.clear.spliceRoll,
          lower:used+c.length+hypot(far[0]-b.at[0],far[1]-b.at[1],far[2]-b.at[2])});
      }
    }
    candidates.sort((a,b)=>a.lower-b.lower);let best=null;
    for(const [idx,v] of candidates.slice(0,10).entries()){
      if(best&&v.lower>=best.mm-EPS)break;
      const {c,near,far,h,roll,prefix}=v,d=directions[h];
      const a={at:far,axis:d,relief:c.after};
      const route=this.connect(wire,a,b,extension,bounds,{work:idx<2?2500:0});
      if(route&&spanGap(prefix,route.pieces,profile.tube+extension.tube+this.clear.meta.gap)){
        const mm=v.used+c.length+route.mm;
        if(!best||mm<best.mm)best={mm,pieces:[...prefix,...route.pieces],splices:1,expanded:route.expanded,
          site:{near,far,heading:h,roll,part:c.id,nearTerminal:c.near,farTerminal:c.far}};
      }
    }
    return best;
  }
}
