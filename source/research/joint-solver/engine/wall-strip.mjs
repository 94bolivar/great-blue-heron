const EPS=1e-7;
const lowHeight=16,highHeight=52;

// A provisional route-only paint strip, not a new clearance rule.  A successful
// variant must still replace it with the actual fuse, crimp and launches.
export class WallStrip {
  constructor(solver,fuse){
    this.w=solver.w;
    this.index=-1;this.blocks=new Uint16Array(this.w.n);this.era=0;
    this.credit=new Uint16Array(this.w.n);
    const {p}=solver,anchors=[];
    for(const [mount,turn,lo,bot,hi,top] of p.opts[fuse]){
      const start=Math.ceil(lo/8)*8,end=Math.floor(hi/8)*8;
      for(let v=Math.ceil(Math.max(lowHeight,bot)/8)*8;v<=Math.min(highHeight,top)+EPS;v+=8){
        for(let u=start;u<=end+EPS;u+=8){
          if(!solver.legal(mount,u,v))continue;
          const [,owner,,origin,basis]=p.mount[mount];
          if((owner>=0&&p.roles[owner]!=='enclosure')||turn!==0)throw new Error('wall strip expects cardinal R32 clip frames');
          const a=[u-104,v-7,5],b=[u+26,v+13,35],box=[];
          for(let j=0;j<3;j++){
            let l=origin[j],h=l;
            for(let k=0;k<3;k++){
              const x=basis[3*j+k]*a[k],y=basis[3*j+k]*b[k];
              l+=Math.min(x,y);h+=Math.max(x,y);
            }
            box[j]=l;box[j+3]=h;
          }
          anchors.push({mount,turn,u,v,box});
        }
      }
    }
    if(!anchors.length)throw new Error('R32 has no wall strip anchors');
    this.anchors=anchors;
    this.rows=Uint16Array.from(solver.field.meta.obstacles.filter(row=>this.w.ro[row]!==fuse));
  }
  cost(index=this.index,collect=false){
    if(index<0)return 0;
    const w=this.w,{box}=this.anchors[index],seen=this.blocks;
    if(++this.era===65535){seen.fill(0);this.era=1;}
    const era=this.era,credit=this.credit;
    let count=0;
    if(collect)credit.fill(0);
    for(const row of this.rows){
      const a=3*row,owner=w.ro[row];
      if(seen[owner]===era||!w.active[row]||!w.allow[row])continue;
      if(w.gl[a]>=box[3]-EPS||w.gh[a]<=box[0]+EPS||w.gl[a+1]>=box[4]-EPS||w.gh[a+1]<=box[1]+EPS||
         w.gl[a+2]>=box[5]-EPS||w.gh[a+2]<=box[2]+EPS)continue;
      seen[owner]=era;
      if(collect)credit[owner]++;
      count++;
    }
    return count;
  }
  select(r,refresh=false){
    if(!refresh&&this.index>=0&&!this.cost())return;
    const n=this.anchors.length,start=r.int(n);
    let best=Infinity,bestAt=start;
    for(let i=0;i<n;i++){
      const j=(start+i)%n,count=this.cost(j);
      if(count<best){best=count;bestAt=j;if(!count)break;}
    }
    this.index=bestAt;
  }
  charge(actors,root){
    const hits=this.cost(this.index,true);
    if(hits)for(let j=0;j<this.credit.length;j++)if(this.credit[j]&&root[j]>=0)actors[root[j]]+=2.5;
  }
}
