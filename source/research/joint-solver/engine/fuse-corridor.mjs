import {WireClearance,pieceChords} from './field-clear20.mjs';
import {connectionTemplates,directions,directPaths,makeArc,pieceLength,straight} from './field-launch20.mjs';

const EPS=1e-7,BIN=12,STEP=2,MIN_STOCK=24,MAX_STOCK=27,LEAD_OUT=6;
const {abs,cos,floor,hypot,max,min,sin,sqrt}=Math;
const WORLD=directions.slice(0,3),ORIGIN=[0,0,0];
const CLOCK=[0,25,-25,45,-45,90,-90,135,-135,180].map(a=>a*Math.PI/180);
const TURN=[45,60,30,75,90,15].map(a=>a*Math.PI/180);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const plus=(a,b,t=1)=>[a[0]+t*b[0],a[1]+t*b[1],a[2]+t*b[2]];
const scale=(a,t)=>[t*a[0],t*a[1],t*a[2]];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>hypot(a[0],a[1],a[2]);
const unit=(a,n=norm(a))=>scale(a,1/n);
const chord=(a,b)=>hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
const xyz=(a,k)=>[a[k],a[k+1],a[k+2]];
const length=pieces=>pieces.reduce((n,p)=>n+pieceLength(p),0);
const key=(x,y,z)=>((x&1023)<<20)|((y&1023)<<10)|(z&1023);

function radial(axis,preferred){
  const n=plus(preferred,axis,-dot(axis,preferred)),d=norm(n);
  if(d>EPS)return unit(n,d);
  const x=abs(axis[2])<.9?WORLD[2]:WORLD[0];
  return unit(plus(x,axis,-dot(x,axis)));
}
function clocks(axis,inward){
  const a=radial(axis,inward),b=cross(axis,a);
  return CLOCK.map(t=>plus(scale(a,cos(t)),b,sin(t)));
}
function translate(piece,at){
  return {...piece,a:plus(piece.a,at),b:plus(piece.b,at)};
}

// A box is wholly contained when cells sharing its transverse extent cover
// a continuous interval on one axis. This also covers the case's seam cells.
function enclosed(cells,x,y,z,X,Y,Z){
  for(const c of cells)if(c[0]<=x+EPS&&c[1]<=y+EPS&&c[2]<=z+EPS&&c[3]>=X-EPS&&c[4]>=Y-EPS&&c[5]>=Z-EPS)return true;
  for(let d=0;d<3;d++){
    const a=d===0?x:d===1?y:z,b=d===0?X:d===1?Y:Z;
    let e=a;
    for(;;){
      let next=e;
      for(const c of cells)if(c[d]<=e+EPS&&c[d+3]>next&&
        (d===0||c[0]<=x+EPS&&c[3]>=X-EPS)&&(d===1||c[1]<=y+EPS&&c[4]>=Y-EPS)&&
        (d===2||c[2]<=z+EPS&&c[5]>=Z-EPS))next=c[d+3];
      if(next>=b-EPS)return true;
      if(next===e)break;
      e=next;
    }
  }
  return false;
}
function shape(shape,axis,frame,tol,mid){
  const map=q=>plus(plus(plus(mid,frame[0],q[0]),frame[1],q[1]),frame[2],q[2]);
  const a=map(shape.a),b=map(shape.b),axes=[...WORLD,...frame],bounds=new Float64Array(12);
  for(let k=0;k<axes.length;k++){
    const q=axes[k],x=dot(q,a),y=dot(q,b),s=dot(axis,q);
    const r=shape.radius*sqrt(max(0,1-s*s))+tol[0]*abs(dot(frame[0],q))+
      tol[1]*abs(dot(frame[1],q))+tol[2]*abs(dot(frame[2],q));
    bounds[k]=min(x,y)-r;bounds[k+6]=max(x,y)+r;
  }
  return {axes,bounds};
}

export class FuseCorridor {
  constructor(solver){
    this.solver=solver;
    const {w,field}=solver,p=w.p;
    this.w=w;this.field=field;this.meta=field.meta;
    this.id=p.part.indexOf('five-inline-fuse');this.wire=p.byWire.indexOf('hv-five');this.wireID=p.byWire[this.wire];
    this.offset=4*this.id;this.parts=solver.plan[this.id].parts;
    this.clear=new WireClearance(w,this.meta);
    const rows=[...this.meta.obstacles];for(let s=0;s<p.nstub;s++)rows.push(w.ns+s);
    this.fixed=Uint16Array.from(rows.filter(r=>!this.parts[w.ro[r]]));
    this.moving=Uint16Array.from(rows.filter(r=>this.parts[w.ro[r]]));
    this.reference=new Float64Array(this.moving.length*18);
    this.touched=new Map();this.templates=new Map();this.credit=new Float64Array(w.n);this.strips=[];
  }
  seats(){
    const out=[],{id,solver,w:{p}}=this;
    const opts=solver.options(id,-1).slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
    for(const opt of opts){
      const [m,t,u0,v0,u1,v1]=opt;if(p.mount[m][2]!=='wall')continue;
      for(let v=max(16,Math.ceil((v0-EPS)/STEP)*STEP);v<=min(52,v1+EPS);v+=STEP)
        for(let u=Math.ceil((u0-EPS)/STEP)*STEP;u<=u1+EPS;u+=STEP)
          if(solver.legal(m,u,v))out.push([m,t,u===0?0:u,v]);
    }
    return out;
  }
  current(){
    return this.witnesses().next().value??null;
  }
  *witnesses(){
    const {w,clear,offset}=this;
    clear.block.fill(0);
    if(!w.onPart[this.id]||w.p.mount[w.pose[offset]]?.[2]!=='wall'){
      this.credit.fill(0);return;
    }
    this.index(this.fixed);this.index(this.moving,false);
    const pose=Array.from(w.pose.subarray(offset,offset+4)),ctx=this.context();
    if(!ctx)return;
    for(const q of this.candidates(pose,ctx)){
      this.credit.set(clear.block);
      yield q;
    }
    this.credit.set(clear.block);
  }
  ranked(limit=8){
    const {w,solver,id,offset,clear}=this,original=w.pose.slice(offset,offset+4);
    const results=[];this.strips=[];clear.block.fill(0);
    try{
      const seats=this.seats();
      if(!w.onPart[id])return results;
      this.index(this.fixed);
      let first=0;
      while(first<seats.length){
        const [m,t]=seats[first];let end=first+1;
        while(end<seats.length&&seats[end][0]===m&&seats[end][1]===t)end++;
        solver.move(id,-1,...seats[first]);w.update(this.parts);
        const ctx=this.context();
        if(ctx){
          let u0=Infinity,u1=-Infinity;
          const v0=seats[first][3],v1=seats[end-1][3];
          for(let k=first;k<end;k++){u0=min(u0,seats[k][2]);u1=max(u1,seats[k][2]);}
          const U=seats[first][2],V=seats[first][3],i=9*m,mb=w.mountBasis;
          const du=[mb[i],mb[i+3],mb[i+6]],dv=[mb[i+1],mb[i+4],mb[i+7]];
          const lo=du.map((a,d)=>min(a*(u0-U),a*(u1-U))+min(dv[d]*(v0-V),dv[d]*(v1-V)));
          const hi=du.map((a,d)=>max(a*(u0-U),a*(u1-U))+max(dv[d]*(v0-V),dv[d]*(v1-V)));
          // A fixed wall orientation only translates the fuse rows. Keep
          // their swept bucket membership and narrow against each seat's bounds.
          this.capture();this.index(this.moving,false,lo,hi);
          let strip;
          for(let k=first;k<end;k++){
            const pose=seats[k],u=pose[2],v=pose[3];
            if(strip?.v!==v){strip={mount:m,turn:t,v,tried:0,witnessed:0,best:null,runs:[]};this.strips.push(strip);}
            strip.tried++;
            this.shift(du,dv,u-U,v-V,ctx);
            const row=this.probe(pose,ctx);
            if(!row)continue;
            results.push(row);strip.witnessed++;strip.best=strip.best===null?row.score:min(strip.best,row.score);
            const run=strip.runs.at(-1);
            if(run&&run[1]+STEP===u)run[1]=u;else strip.runs.push([u,u]);
          }
          this.unindexMoving();
        }
        first=end;
      }
      results.sort((a,b)=>a.score-b.score);
      return results.slice(0,limit);
    }finally{
      w.pose.set(original,offset);w.update(this.parts);
      this.credit.set(clear.block);
    }
  }
  placementSeats(){
    const {w,solver,id,offset}=this,plan=solver.plan[id],start=Array.from(w.pose.subarray(offset,offset+4));
    const seats=this.ranked(Infinity),admitted=[];
    try{
      for(const {pose,score} of seats){
        solver.move(id,-1,...pose);w.update(plan.parts);
        solver.delta(plan.all,false,false);
        const fixed=solver.local[0];
        if(fixed>2||solver.unionCount(fixed))continue;
        const shift=pose[0]===start[0]?Math.hypot(pose[2]-start[2],pose[3]-start[3]):40;
        admitted.push({pose,score,shift,fixed});
      }
    }finally{solver.move(id,-1,...start);w.update(plan.parts);}
    return admitted.sort((a,b)=>a.fixed-b.fixed||a.score+.4*a.shift-b.score-.4*b.shift);
  }
  rowPad(row){
    const w=this.w,s=row-w.ns;
    return s<0?0:(s<w.nl?w.cert.tube[s]:w.rr[s])+this.meta.gap;
  }
  index(rows,reset=true,low=ORIGIN,high=ORIGIN){
    const {w,clear:{bins},touched}=this;
    if(reset){bins.clear();touched.clear();}
    for(const row of rows){
      if(!w.active[row]||!w.allow[row])continue;
      const k=3*row,r=this.rowPad(row),L=w.gl,H=w.gh;
      const x0=floor((L[k]+low[0]-r)/BIN),x1=floor((H[k]+high[0]+r)/BIN);
      const y0=floor((L[k+1]+low[1]-r)/BIN),y1=floor((H[k+1]+high[1]+r)/BIN);
      const z0=floor((L[k+2]+low[2]-r)/BIN),z1=floor((H[k+2]+high[2]+r)/BIN);
      for(let x=x0;x<=x1;x++)for(let y=y0;y<=y1;y++)for(let z=z0;z<=z1;z++){
        const bin=key(x,y,z);let bucket=bins.get(bin);
        if(!reset&&!touched.has(bin))touched.set(bin,bucket?.length??0);
        if(!bucket)bins.set(bin,bucket=[]);
        bucket.push(row);
      }
    }
  }
  unindexMoving(){
    const B=this.clear.bins;
    for(const [k,n] of this.touched)if(n)B.get(k).length=n;else B.delete(k);
    this.touched.clear();
  }
  capture(){
    const {w,reference}=this;
    let i=0;
    for(const row of this.moving){
      const k=3*row;
      for(const a of [w.lo,w.hi,w.gl,w.gh]){reference.set(a.subarray(k,k+3),i);i+=3;}
      const s=k-3*w.ns;
      if(s>=0){reference.set(w.pt.subarray(s,s+3),i);reference.set(w.tip.subarray(s,s+3),i+3);}
      i+=6;
    }
  }
  shift(du,dv,u,v,ctx){
    const {w,reference}=this,x=du[0]*u+dv[0]*v,y=du[1]*u+dv[1]*v,z=du[2]*u+dv[2]*v;
    let i=0;const {lo,hi,gl,gh,pt,tip}=w;
    for(const row of this.moving){
      const k=3*row,l=k+1,h=k+2,s=k-3*w.ns;
      lo[k]=reference[i]+x;lo[l]=reference[i+1]+y;lo[h]=reference[i+2]+z;
      hi[k]=reference[i+3]+x;hi[l]=reference[i+4]+y;hi[h]=reference[i+5]+z;
      gl[k]=reference[i+6]+x;gl[l]=reference[i+7]+y;gl[h]=reference[i+8]+z;
      gh[k]=reference[i+9]+x;gh[l]=reference[i+10]+y;gh[h]=reference[i+11]+z;
      if(s>=0){
        pt[s]=reference[i+12]+x;pt[s+1]=reference[i+13]+y;pt[s+2]=reference[i+14]+z;
        tip[s]=reference[i+15]+x;tip[s+1]=reference[i+16]+y;tip[s+2]=reference[i+17]+z;
      }
      i+=18;
    }
    const k=3*ctx.a.stub;
    ctx.a.at[0]=pt[k];ctx.a.at[1]=pt[k+1];ctx.a.at[2]=pt[k+2];
  }
  context(){
    const {w,field,id,wire,meta}=this,s=field.sizes(wire);
    if(s.s<0||w.p.landOwner[s.s]!==id)return null;
    const a=field.port(s.s),b=field.port(s.s^1),i=9*id;
    const inward=[w.fm[i+2],w.fm[i+5],w.fm[i+8]],stock=w.cap[s.s]-w.stock[s.s];
    const direct=s.direct?stock-w.stock[b.stub]-meta.stockAllowance[wire]:-Infinity;
    const stamp=[w.pose[this.offset],w.pose[this.offset+1],w.assign[a.stub],a.relief,stock,s.stock.profile,s.extension.profile].join(':');
    let recipes=s.canSplice?this.templates.get(stamp):[];
    if(!recipes){
      recipes=[];
      const visited=new Set();
      for(const c of meta.splices[wire]){
        if(c.factory!==s.s%2||abs(c.nearWire[0]-s.stock.tube)>EPS||abs(c.nearWire[1]-s.stock.bend)>EPS||
          abs(c.farWire[0]-s.extension.tube)>EPS||abs(c.farWire[1]-s.extension.bend)>EPS)continue;
        const limit=stock-c.onStock-meta.spliceAllowance[wire];
        const lo=max(MIN_STOCK,a.relief+c.before),hi=min(MAX_STOCK,limit);
        if(hi<lo-EPS)continue;
        // The exported sealed crimp adds independent tolerance on its three axes.
        if(c.barrel?.tag!=='cylinder'||c.accessShape&&c.accessShape.tag!=='cylinder'||abs(c.axialTol-2.5)>EPS||
           abs(c.radialTol-Math.SQRT2*2.5)>EPS||abs(c.length-42)>EPS||abs(c.nominalRadius-4)>EPS)continue;
        // The export offers either electrical orientation of the same cylinder.
        const geometry=JSON.stringify([c.barrel.radius,[c.barrel.a,c.barrel.b].sort(),
          c.accessShape,lo,hi,limit,c.separation,c.after]);
        if(visited.has(geometry))continue;visited.add(geometry);
        recipes.push(this.recipes(a,s.stock.bend,c,inward,lo,hi,limit));
      }
      this.templates.set(stamp,recipes);
    }
    return {a,b,s,inward,direct,recipes,htip:plus(b.at,b.axis,b.relief)};
  }
  recipes(a,R,c,inward,lo,hi,limit){
    const out=[],u=a.axis,head=plus(ORIGIN,u,a.relief),tol=[c.axialTol,2.5,2.5];
    const append=(pieces,mm,axis)=>{
      const near=pieces.at(-1).b,far=plus(near,axis,c.separation),mid=plus(near,axis,c.separation/2);
      const extension=straight(far,plus(far,axis,c.after));
      const rolls=c.accessShape?clocks(axis,inward):[radial(axis,inward)];
      const ways=rolls.map(roll=>{
        const frame=[axis,cross(roll,axis),roll];
        return {roll,barrel:shape(c.barrel,axis,frame,tol,mid),
          access:c.accessShape?shape(c.accessShape,roll,frame,tol,mid):null};
      });
      out.push({pieces,lines:pieceChords(pieces.length===1?pieces:pieces.slice(1)),mm,axis,near,far,extension,ways});
    };
    for(const f of hi-lo>EPS?[0,1,.33,.67]:[0]){
      const mm=lo+f*(hi-lo);append([straight(ORIGIN,plus(ORIGIN,u,mm))],mm,u);
    }
    const maxTurn=min(this.meta.turn,(hi-a.relief-c.before)/R);
    if(maxTurn>EPS)for(const fraction of [.14,.34,.65,1]){
      const theta=fraction*maxTurn;
      for(const n of clocks(u,inward)){
        const bend=makeArc(head,u,n,R,theta),axis=plus(scale(u,cos(theta)),n,sin(theta));
        const near=plus(bend.b,axis,hi-a.relief-R*theta);
        append([straight(ORIGIN,head),bend,straight(bend.b,near)],hi,axis);
      }
    }
    return {c,limit,out};
  }
  line(tube,a,b,stub=-1,splice=false){
    return enclosed(this.meta.free,min(a[0],b[0])-tube,min(a[1],b[1])-tube,min(a[2],b[2])-tube,
      max(a[0],b[0])+tube,max(a[1],b[1])+tube,max(a[2],b[2])+tube)&&
      this.clear.segment(this.wire,tube,...a,...b,stub,splice);
  }
  run(tube,chords,at,stub=-1,splice=false){
    const [x,y,z]=at,cells=this.meta.free;
    for(let i=0;i<chords.length;i+=7){
      const a=x+chords[i],b=y+chords[i+1],c=z+chords[i+2];
      const A=x+chords[i+3],B=y+chords[i+4],C=z+chords[i+5],r=tube+chords[i+6];
      if(!enclosed(cells,min(a,A)-r,min(b,B)-r,min(c,C)-r,max(a,A)+r,max(b,B)+r,max(c,C)+r)||
         !this.clear.segment(this.wire,r,a,b,c,A,B,C,i===0&&!chords[i+6]?stub:-1,splice))return false;
    }
    return true;
  }
  shaped(volume,at,body){
    const {w,clear,wire}=this,{axes,bounds:b}=volume;
    const x0=b[0]+at[0],y0=b[1]+at[1],z0=b[2]+at[2],x1=b[6]+at[0],y1=b[7]+at[1],z1=b[8]+at[2];
    if(!enclosed(this.meta.free,x0,y0,z0,x1,y1,z1))return false;
    const stamp=++clear.stamp;
    for(let x=floor(x0/BIN);x<=floor(x1/BIN);x++)for(let y=floor(y0/BIN);y<=floor(y1/BIN);y++)
      for(let z=floor(z0/BIN);z<=floor(z1/BIN);z++){
        const rows=clear.bins.get(key(x,y,z));if(!rows)continue;
        for(const row of rows){
          if(clear.mark[row]===stamp)continue;clear.mark[row]=stamp;
          const s=row-w.ns;
          if(s>=0&&clear.wire[s]===wire)continue;
          // Only the enclosure's mount seats have the native nominal-body
          // exception. The tool and its tolerance never get that exception.
          const nominal=body&&w.p.kind[row]==='mount_seat'&&w.ro[row]===w.p.case;
          const L=nominal?w.lo:w.gl,H=nominal?w.hi:w.gh,k=3*row,pad=this.rowPad(row);
          if(L[k]-pad>x1+EPS||L[k+1]-pad>y1+EPS||L[k+2]-pad>z1+EPS||
             H[k]+pad<x0-EPS||H[k+1]+pad<y0-EPS||H[k+2]+pad<z0-EPS)continue;
          let separate=false;
          for(let a=0;a<axes.length;a++){
            const q=axes[a],shift=dot(at,q),low=b[a]+shift,high=b[a+6]+shift;
            let A=0,B=0;
            if(s>=0){
              const j=3*s,pa=w.pt[j]*q[0]+w.pt[j+1]*q[1]+w.pt[j+2]*q[2],pb=w.tip[j]*q[0]+w.tip[j+1]*q[1]+w.tip[j+2]*q[2];
              A=min(pa,pb)-pad;B=max(pa,pb)+pad;
            }else if(w.ax[row]>=0){
              const axis=w.ax[row],rad=w.r[row]*sqrt(max(0,1-q[axis]*q[axis]));
              A=-rad;B=rad;
              for(let d=0;d<3;d++){
                const v=q[d],l=w.lo[k+d],h=w.hi[k+d],mid=(l+h)*.5,tol=abs(v)*(l-L[k+d]);
                A+=(d===axis?(v>=0?l:h):mid)*v-tol;B+=(d===axis?(v>=0?h:l):mid)*v+tol;
              }
            }else for(let d=0;d<3;d++){
              const v=q[d];A+=(v>=0?L:H)[k+d]*v;B+=(v>=0?H:L)[k+d]*v;
            }
            if(A>high+EPS||B<low-EPS){separate=true;break;}
          }
          if(!separate){clear.block[w.ro[row]]++;clear.blockRow=row;return false;}
        }
      }
    return true;
  }
  direct(ctx){
    const {a,b,s,direct,htip}=ctx;
    if(a.relief+b.relief+chord(plus(a.at,a.axis,a.relief),htip)>direct+EPS)return null;
    const {tube,bend}=s.stock,turn=this.meta.turn;
    const check=pieces=>{
      const mm=length(pieces);if(mm>direct+EPS)return null;
      for(let j=0;j<pieces.length;j++)if(!this.run(tube,pieceChords([pieces[j]]),ORIGIN,
        j===0?a.stub:j===pieces.length-1?b.stub:-1))return null;
      return {score:mm,witness:{wire:this.wireID,kind:'direct',pieces:pieces.map(piece=>translate(piece,ORIGIN)),stockMm:mm,limitMm:direct}};
    };
    for(const pieces of directPaths(a,b,bend,turn)){const row=check(pieces);if(row)return row;}
    let tested=0;
    for(const pieces of connectionTemplates(a,b,bend,turn)){
      const row=check(pieces);if(row)return row;
      if(++tested===32)break;
    }
    return null;
  }
  launch(at,axis,target,inward,profile){
    const aim=plus(target,at,-1),toward=radial(axis,aim),down=norm(aim);
    if(down<EPS)return null;
    const side=cross(axis,toward),up=radial(axis,inward);
    // Heading changes are tried toward the actual selected HV relief, then
    // around that plane so a nearby rail or reserve cannot monopolize it.
    const ways=[toward,up,plus(scale(toward,Math.SQRT1_2),side,Math.SQRT1_2),
      plus(scale(toward,Math.SQRT1_2),side,-Math.SQRT1_2),radial(axis,WORLD[2]),side,scale(side,-1)];
    for(const theta of TURN){
      if(theta>this.meta.turn+EPS)continue;
      const C=cos(theta),S=sin(theta);
      for(const n of ways){
        const heading=plus(scale(axis,C),n,S);
        if(dot(heading,aim)<=EPS)continue;
        const arc=makeArc(at,axis,n,profile.bend,theta),end=plus(arc.b,heading,LEAD_OUT);
        if(chord(end,target)>=down-EPS)continue;
        if(!this.run(profile.tube,pieceChords([arc]),ORIGIN,-1,true)||!this.line(profile.tube,arc.b,end,-1,true))continue;
        return [arc,straight(arc.b,end)];
      }
    }
    return null;
  }
  probe(pose,ctx){
    return this.candidates(pose,ctx).next().value??null;
  }
  *candidates(pose,ctx){
    const {a,b,s,htip}=ctx,source=plus(a.at,a.axis,a.relief);
    if(!this.line(s.stock.tube,a.at,source,a.stub))return;
    const whole=this.direct(ctx);
    if(whole)yield {pose,...whole};
    if(!ctx.recipes.length||!this.line(s.extension.tube,b.at,htip,b.stub))return;
    for(const {c,limit,out} of ctx.recipes)for(const p of out){
      if(!this.run(s.stock.tube,p.lines,a.at,p.pieces.length===1?a.stub:-1))continue;
      const start=plus(p.extension.a,a.at),end=plus(p.extension.b,a.at);
      if(!this.line(s.extension.tube,start,end,-1,true))continue;
      let fit;
      for(const way of p.ways){
        if(this.shaped(way.barrel,a.at,true)&&(!way.access||this.shaped(way.access,a.at,false))){fit=way;break;}
      }
      if(!fit)continue;
      const launch=this.launch(end,p.axis,htip,ctx.inward,s.extension);
      if(!launch)continue;
      const prefix=p.pieces.map(piece=>translate(piece,a.at)),extension=[straight(start,end)];
      const score=p.mm+c.separation+c.after+length(launch)+chord(launch.at(-1).b,htip)+b.relief;
      const site={near:plus(p.near,a.at),far:start,axis:p.axis,rollAxis:fit.roll,part:c.id,nearTerminal:c.near,farTerminal:c.far};
      yield {pose,score,witness:{wire:this.wireID,kind:'splice',site,prefix,extension,launch,hvRelief:straight(b.at,htip),stockMm:p.mm,limitMm:limit}};
    }
  }
}
