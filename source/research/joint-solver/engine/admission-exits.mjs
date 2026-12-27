import {pieceLength} from './field-launch20.mjs';

const EPS=1e-7,PITCH=1;
const {abs,ceil,cos,max,min,sin,sqrt}=Math;
const AFFECTED=new Set(['hv','gnd','lvd','branch-block']);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];

function minimumProfile(size){
  const {stock,extension,direct,canSplice}=size;
  if(!canSplice)return direct?stock:null;
  return {tube:min(stock.tube,extension.tube),bend:min(stock.bend,extension.bend)};
}

function coversAxis(part,r){
  // splice_data only exports opposed terminal headings. The exits must
  // also be coaxial, and the padded barrel must contain the virtual tube
  // (including the wire gap) over the entire segment between them.
  const {nearOffset:a,farOffset:b,barrel,axialTol}=part;
  if(!a||!b||!barrel||!(b[0]>a[0]+EPS))return false;
  const {a:c,b:d,radius}=barrel;
  return abs(a[1]-b[1])<=EPS&&abs(a[2]-b[2])<=EPS&&
    abs(c[1]-d[1])<=EPS&&abs(c[2]-d[2])<=EPS&&
    Math.hypot(a[1]-c[1],a[2]-c[2])+r+2*EPS<=radius&&
    min(c[0],d[0])-axialTol+r+EPS<=a[0]&&max(c[0],d[0])+axialTol-r-EPS>=b[0];
}

function canBridgeSplices(field,wire,size,profile){
  if(!size.canSplice)return true;
  let eligible=false;
  for(const part of field.meta.splices[wire]){
    if(part.factory!==undefined&&part.factory!==size.s%2||
      part.profiles&&!part.profiles.includes(size.stock.profile))continue;
    eligible=true;
    if(!coversAxis(part,profile.tube+field.meta.gap))return false;
  }
  return eligible;
}

function departure(wire,port,target,{tube,bend}){
  const {axis,at,relief}=port;
  const end=(target.at[0]-at[0])*axis[0]+(target.at[1]-at[1])*axis[1]+(target.at[2]-at[2])*axis[2];
  return {wire,at,axis,relief,tube,bend,end,forward:-dot(target.axis,axis)};
}

function againstPiece(piece,blocker,tube,exits,gap){
  const {a,b,r,phi,u,n}=piece;
  const steps=max(1,ceil(pieceLength(piece)/PITCH));
  for(let i=0;i<=steps;i++){
    let x,y,z;
    if(i===0){[x,y,z]=a;}
    else if(i===steps){[x,y,z]=b;}
    else if(r){
      const angle=phi*(i/steps),t=r*sin(angle),s=r*(1-cos(angle));
      x=a[0]+u[0]*t+n[0]*s;y=a[1]+u[1]*t+n[1]*s;z=a[2]+u[2]*t+n[2]*s;
    }else{
      const t=i/steps;
      x=a[0]+(b[0]-a[0])*t;y=a[1]+(b[1]-a[1])*t;z=a[2]+(b[2]-a[2])*t;
    }
    for(const d of exits){
      if(d.wire===blocker)continue;
      const dx=x-d.at[0],dy=y-d.at[1],dz=z-d.at[2],[ux,uy,uz]=d.axis;
      const along=dx*ux+dy*uy+dz*uz;
      if(along<0||along>=d.relief+d.bend-EPS)continue;
      const run=max(0,along-d.relief),normal=sqrt(d.bend*d.bend-run*run);
      // A shallower endpoint can terminate without crossing this plane if
      // its incoming heading is still reachable before the plane.
      if(run>0&&d.end<along+EPS&&d.forward>=normal/d.bend-EPS)continue;
      // Before a quarter turn, curvature <= 1/R bounds lateral travel by
      // R - sqrt(R² - run²). One true centreline sample must cover that disk.
      const remaining=d.tube+tube+gap-EPS-run*run/(d.bend+normal);
      if(remaining<=0)continue;
      const distance2=(dx-along*ux)**2+(dy-along*uy)**2+(dz-along*uz)**2;
      if(distance2<remaining*remaining)return {wire:d.wire,blocker,along,depth:sqrt(distance2)-remaining};
    }
  }
  return null;
}

// `ordinal` indexes the WG family's variants (not the catalogue `index`).
// The world must reflect the variant's picks. It need not be selected or
// marked usable: this is a rejection witness, never a route certificate.
export function quartetDepartures(solver,family,ordinal){
  const {w,field}=solver,p=w.p,entry=p.partFans?.[family],variant=entry?.variants[ordinal];
  if(!field||!variant||p.part[entry.owner]!=='wg'||variant.launches.length!==4||
    !variant.picks.every(([stub,option])=>w.assign[stub]===option))return null;
  const wgExits=[],otherExits=[],members=new Set();
  const prefixTubes=variant.launches.map(launch=>{
    const {wire,stub,site}=launch,size=field.sizes(wire);
    members.add(wire);
    const profile=site?size.extension:minimumProfile(size);
    if(profile&&(site?size.canSplice&&size.s===stub:canBridgeSplices(field,wire,size,profile))){
      wgExits.push(departure(wire,field.port(stub^1),field.fanPort(stub,launch),profile));
    }
    return site?launch.source.tube:min(launch.source.tube,profile?.tube??launch.source.tube);
  });
  for(let wire=0;wire<p.byWire.length;wire++){
    const a=2*wire,b=a+1;
    if(members.has(wire)||!AFFECTED.has(p.part[p.landOwner[a]])&&!AFFECTED.has(p.part[p.landOwner[b]]))continue;
    const size=field.sizes(wire),profile=minimumProfile(size);
    if(!profile||!canBridgeSplices(field,wire,size,profile))continue;
    const first=field.port(a),last=field.port(b);
    otherExits.push(departure(wire,first,last,profile),departure(wire,last,first,profile));
  }
  const hit=(launch,pieces,tube,departures)=>{
    for(const piece of pieces){
      const trap=againstPiece(field.fromLocal(entry.owner,piece),launch.wire,tube,departures,field.meta.gap);
      if(trap)return {wire:p.byWire[trap.wire],blocker:p.byWire[trap.blocker],along:trap.along,depth:trap.depth};
    }
    return null;
  };
  // Prefer the internal quartet proof if both classes refuse the variant.
  for(const departures of [wgExits,otherExits]){
    if(!departures.length)continue;
    for(const [i,launch] of variant.launches.entries()){
      const trap=hit(launch,launch.prefix,prefixTubes[i],departures)??
        hit(launch,launch.out,launch.extension.tube,departures);
      if(trap)return trap;
    }
  }
  return null;
}
