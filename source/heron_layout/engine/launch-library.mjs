import {EPS} from './world.mjs';

const EXTERNAL=new Set(['battery','battery_adapter','strap_button','dt8_box','dt6_box','dt8_harness','dt6_harness','dt_contact','dt_wedge','dt_cavity_plug']);
const RUNS=[0,10,20,35];
const C=Float64Array.from({length:8},(_,j)=>Math.cos(j*Math.PI/4));
const S=Float64Array.from({length:8},(_,j)=>Math.sin(j*Math.PI/4));
const ADV=Float64Array.from({length:7},(_,j)=>Math.sin(j*Math.PI/12));
const SIDE=Float64Array.from({length:7},(_,j)=>1-Math.cos(j*Math.PI/12));

class Port {
  constructor(w,stub,radius,obstacles,passage=-1,partner=stub^1){
    this.stub=stub;this.radius=radius;this.owner=w.ro[w.ns+stub];this.obstacles=obstacles;this.passage=passage;this.partner=partner;
    this.near=new Float64Array(obstacles.length/2*6);this.nearOwner=new Uint16Array(obstacles.length/2);this.dead=false;
  }
  gather(w,x,y,z,dx,dy,dz,r){
    const L=w.gl,H=w.gh,near=this.near,owner=this.nearOwner,tube=r+EPS,tail=this.current?10:0,
      forward=Math.max(60,35+this.radius+tail);
    const rx=(this.radius+tail)*Math.sqrt(Math.max(0,1-dx*dx))+tube,ry=(this.radius+tail)*Math.sqrt(Math.max(0,1-dy*dy))+tube,rz=(this.radius+tail)*Math.sqrt(Math.max(0,1-dz*dz))+tube;
    const lx=x+Math.min(0,forward*dx)-rx,hx=x+Math.max(0,forward*dx)+rx,
      ly=y+Math.min(0,forward*dy)-ry,hy=y+Math.max(0,forward*dy)+ry,
      lz=z+Math.min(0,forward*dz)-rz,hz=z+Math.max(0,forward*dz)+rz;
    let n=0;
    for(let i=0;i<this.obstacles.length;i+=2){
      const b=this.obstacles[i],j=3*b;
      if(!w.active[b]||!w.allow[b]||this.controls&&w.blocked[1][this.controls[i/2]]||
        L[j]>=hx||H[j]<=lx||L[j+1]>=hy||H[j+1]<=ly||L[j+2]>=hz||H[j+2]<=lz)continue;
      if(this.obstacles[i+1]&&w.behind(this.stub,b))continue;
      owner[n/6]=w.ro[b];near[n++]=L[j]-tube;near[n++]=L[j+1]-tube;near[n++]=L[j+2]-tube;
      near[n++]=H[j]+tube;near[n++]=H[j+1]+tube;near[n++]=H[j+2]+tube;
    }
    this.n=n;
  }
  ray(x,y,z,a,b,c){
    const q=this.near;let first=1,block=-1;
    const ax=Math.abs(a)>EPS,bx=Math.abs(b)>EPS,cx=Math.abs(c)>EPS;
    const ia=ax?1/a:0,ib=bx?1/b:0,ic=cx?1/c:0;
    for(let i=0;i<this.n;i+=6){
      if(!ax&&(x<=q[i]||x>=q[i+3])||!bx&&(y<=q[i+1]||y>=q[i+4])||!cx&&(z<=q[i+2]||z>=q[i+5]))continue;
      let l=0,h=first;
      if(ax){const u=(q[i]-x)*ia,v=(q[i+3]-x)*ia;l=Math.max(l,Math.min(u,v));h=Math.min(h,Math.max(u,v));if(l>=h)continue;}
      if(bx){const u=(q[i+1]-y)*ib,v=(q[i+4]-y)*ib;l=Math.max(l,Math.min(u,v));h=Math.min(h,Math.max(u,v));if(l>=h)continue;}
      if(cx){const u=(q[i+2]-z)*ic,v=(q[i+5]-z)*ic;l=Math.max(l,Math.min(u,v));h=Math.min(h,Math.max(u,v));if(l>=h)continue;}
      first=l;block=this.nearOwner[i/6];if(!l)break;
    }
    this.block=block;return first;
  }
  measure(w,credit){
    this.dead=false;
    const j=this.stub,passage=this.passage>=0;if(!w.active[w.ns+j]||!w.allow[w.ns+j]||!passage&&!this.inboard&&w.rel[j]<=EPS)return 0;
    const k=3*(passage?this.passage:j),pt=passage?w.link:w.tip,dir=passage?w.linkDir:w.dir;
    let x=pt[k],y=pt[k+1],z=pt[k+2],dx=dir[k],dy=dir[k+1],dz=dir[k+2];const R=this.radius;
    if(this.inboard){
      const m=w.pose[4*this.owner]*9,b=w.mountBasis;
      if(dx*b[m+2]+dy*b[m+5]+dz*b[m+8]<0){x=w.pt[k];y=w.pt[k+1];z=w.pt[k+2];dx=-dx;dy=-dy;dz=-dz;}
    }
    const aims=(this.target??-1)<0?w.tip:w.link,q=3*((this.target??-1)<0?this.partner:this.target);
    const tx=aims[q]-x,ty=aims[q+1]-y,tz=aims[q+2]-z,forward=dx*tx+dy*ty+dz*tz;
    const chord=Math.hypot(tx,ty,tz),straightToward=forward>.7*chord;
    this.gather(w,x,y,z,dx,dy,dz,w.rr[j]);
    if(!this.n)return 0;
    const straight=this.ray(x,y,z,60*dx,60*dy,60*dz);
    let best=straightToward?straight:Math.min(straight,.4),block=this.block,
      free=straight===1&&(!this.current||straightToward)?1:0,helpful=straight===1&&straightToward?1:0;
    let ref=Math.abs(dx)<=Math.abs(dy)?0:1;if(Math.abs(dz)<Math.abs(ref===0?dx:dy))ref=2;
    let a=ref===0?0:ref===1?-dz:dy,b=ref===0?dz:ref===1?0:-dx,c=ref===0?-dy:ref===1?dx:0;
    const inv=1/Math.hypot(a,b,c);a*=inv;b*=inv;c*=inv;
    const u=dy*c-dz*b,v=dz*a-dx*c,t=dx*b-dy*a;
    for(const run of RUNS){
      if(60*straight+EPS<run)continue;
      const ex=x+run*dx,ey=y+run*dy,ez=z+run*dz;
      for(let roll=0;roll<8;roll++){
        const ax=C[roll]*a+S[roll]*u,ay=C[roll]*b+S[roll]*v,az=C[roll]*c+S[roll]*t;
        const toward=ax*tx+ay*ty+az*tz>0;
        for(let n=1;n<=6;n++){
          const p=R*ADV[n-1],s=R*SIDE[n-1],ap=R*(ADV[n]-ADV[n-1]),as=R*(SIDE[n]-SIDE[n-1]);
          const reach=this.ray(ex+p*dx+s*ax,ey+p*dy+s*ay,ez+p*dz+s*az,ap*dx+as*ax,ap*dy+as*ay,ap*dz+as*az);
          if(reach<1){
            const ratio=(n-1+reach)/(n<=3?3:6)*(toward?1:.5);
            if(ratio>best){best=ratio;block=this.block;}
            break;
          }
          if((n===3||n===6)&&(!this.restrict||toward)){
            if(this.current){
              const angle=n*Math.PI/12,A=10*Math.cos(angle),B=10*Math.sin(angle);
              if(this.ray(ex+R*ADV[n]*dx+R*SIDE[n]*ax,ey+R*ADV[n]*dy+R*SIDE[n]*ay,ez+R*ADV[n]*dz+R*SIDE[n]*az,
                  A*dx+B*ax,A*dy+B*ay,A*dz+B*az)!==1)continue;
            }
            free++;if(toward)helpful++;
          }
        }
      }
    }
    if(free){return helpful ? .12/(1+helpful) : .7;}
    this.dead=true;if(credit){credit[this.owner]+=2;if(block>=0)credit[block]+=1;}
    return 1.2+(1-best);
  }
}

export class LaunchLibrary {
  constructor(w,wires){
    const t=w.p.turnSpace,p=w.p,terms=w.pair[1],obstacles=Array.from({length:p.nstub},()=>[]);
    for(let i=0;i<terms.length;i+=2){const j=terms[i]-w.ns;if(p.kind[terms[i+1]]!=='bundle_lane')obstacles[j].push(terms[i+1],w.args[1][i*2]?1:0);}
    this.ports=[];
    for(let i=0;i<w.nl;i++)if(!EXTERNAL.has(p.roles[w.ro[w.ns+i]])&&wires.has(p.wire[i])&&t.radius[i]>EPS){
      this.ports.push(new Port(w,i,t.radius[i],new Uint16Array(obstacles[i])));
    }
    for(const [wire,owner] of p.via)if(p.roles[owner]==='gland_bat'&&wires.has(p.byWire[wire])){
      const passed=p.passages.find(([j,id])=>id===owner&&p.wire[j]===p.byWire[wire]);
      if(!passed)continue;
      const [j]=passed,inside=2*wire+(EXTERNAL.has(p.roles[w.ro[w.ns+2*wire]])?1:0);
      this.ports.push(new Port(w,j,t.radius[inside],new Uint16Array(obstacles[j]),wire,inside));
    }
    this.w=w;this.calls=0;this.credit=new Float64Array(w.n);
  }
  forModel(p){
    const w=this.w,t=p.turnSpace,ports=Array.from({length:t.ports.length},()=>[]),
      control=Array.from({length:t.ports.length},()=>[]);
    for(let i=0;i<w.trObs.length;i+=2){
      const j=w.trObs[i],b=w.trObs[i+1],k=t.allowed[i/2];ports[j].push(b,w.args[1][4*k]?1:0);control[j].push(k);
    }
    const inboard=new Set(t.inboard);
    this.ports=t.ports.flatMap((stub,j)=>{
      if(!t.internal[j])return [];
      const p=new Port(w,stub,t.radius[j],Uint16Array.from(ports[j]),-1,t.partner[j]);
      p.current=true;p.inboard=inboard.has(stub);p.controls=Uint32Array.from(control[j]);p.target=t.target[j];p.restrict=t.toward[j];return [p];
    });
    return this;
  }
  score(credit=false){
    const out=credit?this.credit:null;if(out)out.fill(0);
    let score=0,dead=0;for(const p of this.ports){score+=p.measure(this.w,out);if(p.dead)dead++;}
    this.dead=dead;this.calls++;return score;
  }
}
