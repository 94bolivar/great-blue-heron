const WG=['hv-wg','wg-block','wg-input-return','wg-output-return'];
const LVD=['bat-lvd','lvd-hv','lvd-gnd'];
const EPS=1e-7;

// A launch-field proxy, not a reserved volume in the product layout. It prices
// shared turning room and leaves individual and joint clearance to the routers.
export class LaunchCrowding {
  constructor(field){
    this.w=field.w;
    const p=this.w.p;
    const collect=(ids,owner)=>ids.flatMap(id=>{
      const j=p.byWire.indexOf(id);
      if(j<0)return [];
      const s=p.part[p.landOwner[2*j]]===owner?2*j:2*j+1;
      return p.part[p.landOwner[s]]===owner?[[j,s]]:[];
    });
    this.wg=collect(WG,'wg');this.lvd=collect(LVD,'lvd');
    this.boxes=new Float64Array((this.wg.length+this.lvd.length)*6);
    this.radii=new Float64Array(this.wg.length+this.lvd.length);
  }
  envelope(j,s,i){
    const w=this.w,a=3*s,t=w.p.traps,lead=t.choices[s][w.assign[s]][0];
    const r=t.sizes[lead<0?t.wires[j][0]:lead][1];
    if(!w.active[w.ns+s]||!w.allow[w.ns+s]||r<=EPS){this.radii[i]=0;return;}
    this.radii[i]=r;
    for(let k=0;k<3;k++){
      const p=w.tip[a+k],d=w.dir[a+k],along=d*2*r,across=r*Math.sqrt(Math.max(0,1-d*d));
      this.boxes[6*i+k]=p+Math.min(0,along)-across;
      this.boxes[6*i+k+3]=p+Math.max(0,along)+across;
    }
  }
  cost(){
    const group=this.wg.length,boxes=this.boxes,r=this.radii;
    let row=0,total=0;
    for(const [j,s] of this.wg)this.envelope(j,s,row++);
    for(const [j,s] of this.lvd)this.envelope(j,s,row++);
    for(let i=0;i<group;i++)if(r[i]>0){
      const a=6*i;
      for(let j=group;j<row;j++)if(r[j]>0){
        const b=6*j;
        let shared=1;
        for(let k=0;k<3;k++){
          const width=Math.min(boxes[a+3+k],boxes[b+3+k])-Math.max(boxes[a+k],boxes[b+k]);
          if(width<=0){shared=0;break;}
          shared*=Math.min(1,width/(r[i]+r[j]));
        }
        total+=shared;
      }
    }
    return total;
  }
}
