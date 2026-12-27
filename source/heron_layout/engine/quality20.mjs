const clamp=x=>Math.min(1,Math.max(-1,x));
const hypot=Math.hypot,abs=Math.abs;
export class WireQuality {
  constructor(w){
    this.w=w;this.cells=new Map();this.via=Array.from({length:w.p.byWire.length},()=>[]);
    const index=new Map(w.p.byWire.map((id,j)=>[id,j]));
    for(const p of w.p.passages)this.via[index.get(w.p.wire[p[0]])].push(p[0]);
  }
  cost(){
    const w=this.w,p=w.p,c=w.cert,T=w.tip,D=w.dir,P=w.pt,sites=this.cells;sites.clear();
    let length=0,turn=0,splices=0,crowding=0;
    const add=(p,i)=>{const k=((512+Math.floor(p[i]/20))<<20)|((512+Math.floor(p[i+1]/20))<<10)|(512+Math.floor(p[i+2]/20));
      const n=sites.get(k)??0;sites.set(k,n+1);return n;};
    const path=this.via;
    for(let j=0;j<p.byWire.length;j++){
      const a=2*j,b=a+1,A=3*a,B=3*b;
      const x=T[B]-T[A],y=T[B+1]-T[A+1],z=T[B+2]-T[A+2];
      let d=hypot(x,y,z),bends=angle(A,x,y,z,D,c.r[a])+angle(B,-x,-y,-z,D,c.r[b]);
      if(path[j].length){
        const first=3*path[j][0],last=3*path[j][path[j].length-1];
        const forwards=separation(T,A,P,first)+separation(T,B,T,last)<separation(T,A,T,last)+separation(T,B,P,first);
        const a0=forwards?P:T,i=forwards?first:last,b0=forwards?T:P,k=forwards?last:first;
        d=separation(T,A,a0,i)+separation(T,B,b0,k);
        for(let n=0;n<path[j].length;n++){
          const v=3*path[j][n];d+=separation(P,v,T,v);
          if(n>0)d+=separation(T,3*path[j][n-1],P,v);
        }
        bends=angle(A,a0[i]-T[A],a0[i+1]-T[A+1],a0[i+2]-T[A+2],D,c.r[a])+
              angle(B,b0[k]-T[B],b0[k+1]-T[B+1],b0[k+2]-T[B+2],D,c.r[b]);
      }
      const oa=p.traps.choices[a][w.assign[a]],ob=p.traps.choices[b][w.assign[b]],lead=oa[0]>=0?oa[0]:ob[0],mate=oa[0]>=0?ob:oa;
      const [scheduled,splice,admitted]=p.traps.wires[j];
      const direct=lead>=0&&mate[1].includes(lead)&&admitted.includes(lead);
      const mm=d+w.rel[a]+w.rel[b]+w.pre[a]+w.pre[b],od=c.tube[a]+c.tube[b];
      const used=d+w.rel[a]+w.rel[b]+w.stock[a]+w.stock[b]+bends,cap=Math.min(w.cap[a],w.cap[b]);
      const needsSplice=lead>=0&&splice!==null&&mate[1].includes(scheduled)&&(!direct||used>cap+1e-8);
      if(needsSplice)splices++;
      length+=od*mm;turn+=od*bends;crowding+=add(T,A)+add(T,B);
    }
    return {length,turn,splices,crowding,total:length+turn+60*splices+8*crowding};
  }
}
function angle(i,x,y,z,d,r){const n=hypot(x,y,z);return n<1e-8?0:.5*r*Math.acos(clamp((x*d[i]+y*d[i+1]+z*d[i+2])/n));}
function separation(a,j,b,k){return hypot(a[j]-b[k],a[j+1]-b[k+1],a[j+2]-b[k+2]);}
