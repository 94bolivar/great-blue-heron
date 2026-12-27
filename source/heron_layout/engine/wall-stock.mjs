const EPS=1e-7;
const {abs,min,max,hypot}=Math;
const gap=(at,lo,hi)=>max(lo-at,at-hi,0);

// A straight stock prefix, splice barrel, crimper, and extension relief.
// This is a soft guide: other stock shapes and rolls are left to the field and router.
export class WallStock {
  constructor(field,wires){
    this.field=field;
    const p=field.w.p;
    this.wires=new Set(wires.filter(j=>[2*j,2*j+1].some(s=>
      p.opts[p.landOwner[s]].some(o=>p.mount[o[0]][2]==='wall'))));
    this.at=new Float64Array(3);
    this.access=new Float64Array(3);
  }
  cost(j,used,count){
    if(!this.wires.has(j))return;
    const {w,meta}=this.field,{s,stock,extension,direct,canSplice}=this.field.sizes(j),p=w.p;
    if(s<0||p.mount[w.pose[4*p.landOwner[s]]]?.[2]!=='wall')return;
    const other=s^1,i=3*s,far=3*other;
    if(direct&&used<=w.cap[s]-w.stock[s]-w.stock[other]-meta.stockAllowance[j]+EPS)return 0;
    const weight=5+.01*used;
    if(count>18||!canSplice)return weight;
    const d=w.dir,k=abs(d[i])>.999999?0:abs(d[i+1])>.999999?1:abs(d[i+2])>.999999?2:-1;
    if(k<0)return weight;
    const sign=d[i+k],at=this.at,access=this.access;
    const frame=9*p.landOwner[s];
    let inner=-1,inward=0;
    for(let a=0;a<3;a++){
      const n=w.fm[frame+3*a+2];
      if(abs(n)>.999999){inner=a;inward=n;break;}
    }
    let best=Infinity;
    for(const part of meta.splices[j]){
      if(part.factory!==s%2)continue;
      const base=w.rel[s]+part.before,slack=w.cap[s]-w.stock[s]-part.onStock-meta.spliceAllowance[j]-base;
      if(slack<0)continue;
      for(const t of [0,.5,.99]){
        const near=base+t*slack,centre=near-part.nearOffset[0],span=near+part.separation;
        for(let a=0;a<3;a++)at[a]=w.pt[i+a];
        const barrel=part.barrel,b0=min(barrel.a[0],barrel.b[0]),b1=max(barrel.a[0],barrel.b[0]);
        if(!this.open(j,at,k,sign,0,near,stock.tube,s)||
           !this.open(j,at,k,sign,centre+b0-part.axialPad,centre+b1+part.axialPad,part.radius)||
           !this.open(j,at,k,sign,span,span+part.after,extension.tube))continue;
        if(part.access){
          const [position,lo,hi,radius]=part.access;
          access.set(at);access[k]+=sign*(centre+position);
          let roll=inner>=0&&inner!==k&&this.open(j,access,inner,inward,lo,hi,radius);
          for(let a=0;!roll&&a<3;a++)if(a!==k){
            roll=this.open(j,access,a,1,lo,hi,radius)||this.open(j,access,a,-1,lo,hi,radius);
          }
          if(!roll)continue;
        }
        at[k]+=sign*(span+part.after);
        const dx=w.tip[far]-at[0],dy=w.tip[far+1]-at[1],dz=w.tip[far+2]-at[2];
        best=min(best,span+part.after+hypot(dx,dy,dz));
      }
    }
    return best<Infinity?5+.01*best:weight+6;
  }
  open(j,at,k,sign,lo,hi,r,stub=-1){
    const {w,meta,clear}=this.field,p=w.p;
    const a=at[k]+min(lo*sign,hi*sign),b=at[k]+max(lo*sign,hi*sign),v=(k+1)%3,z=(k+2)%3;
    const own=stub<0?-1:p.landOwner[stub],option=stub<0?null:p.options[stub][w.assign[stub]][13];
    for(let i=0;i<meta.obstacles.length+p.nstub;i++){
      const row=i<meta.obstacles.length?meta.obstacles[i]:w.ns+i-meta.obstacles.length;
      if(!w.active[row]||!w.allow[row])continue;
      const s=row-w.ns;
      if(s>=0&&clear.wire[s]===j)continue;
      const pad=s<0?0:(s<w.nl?w.cert.tube[s]:w.rr[s])+meta.gap;
      const h=3*row,L=w.gl,H=w.gh;
      if(L[h+k]>=b+pad-EPS||H[h+k]<=a-pad+EPS||
         hypot(gap(at[v],L[h+v],H[h+v]),gap(at[z],L[h+z],H[h+z]))>=r+pad-EPS)continue;
      if(s<0&&stub>=0&&(clear.permissions[j].has(row)||
         (w.ro[row]===own||option.includes(row))&&w.behind(stub,row)))continue;
      return false;
    }
    return true;
  }
}
