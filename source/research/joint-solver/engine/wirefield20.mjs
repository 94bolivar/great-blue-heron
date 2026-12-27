import {HeadingField} from './field-graph20.mjs';
import {WireClearance,pieceChords,spanGap} from './field-clear20.mjs';
import {directions,pieceLength,straight,reversePath} from './field-launch20.mjs';
import {augmentJointSpans,barrelBounds,barrelClearsWire,barrelShape,jointPieceRadii,payoutSelfClear} from './joint-occupancy.mjs';
import {loopCatalogue,near,passageStraight,pieceAxis,referenceFrame,submitLoop,terminalFits} from './joint-loops.mjs';
const EPS=1e-7,{min,max,hypot}=Math;
const xyz=(d,i)=>[d[3*i],d[3*i+1],d[3*i+2]];
const rev=v=>[-v[0],-v[1],-v[2]];
const add=(a,b,t=1)=>[a[0]+b[0]*t,a[1]+b[1]*t,a[2]+b[2]*t];
const dotDepth=(a,b,axis)=>(a[0]-b[0])*axis[0]+(a[1]-b[1])*axis[1]+(a[2]-b[2])*axis[2];
const separate=(a,b)=>hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
const length=p=>p.reduce((n,q)=>n+pieceLength(q),0);
const EMPTY=[];
const sameProfile=(a,b)=>Math.abs(a.tube-b.tube)<=EPS&&Math.abs(a.bend-b.bend)<=EPS;
const sameTerminal=(a,b)=>a.every((q,k)=>q===b[k]);
const sameBox=(a,b)=>a===b||a?.length===b?.length&&a.every((x,i)=>x===b[i]);
const pricePath=(price,pieces,r)=>price&&pieces.length?price(pieceChords(pieces),r,0,0,0):0;
const intersects=(a,b,pad=0)=>a[0]<=b[3]+pad&&a[3]>=b[0]-pad&&a[1]<=b[4]+pad&&a[4]>=b[1]-pad&&a[2]<=b[5]+pad&&a[5]>=b[2]-pad;
const bbox=(a,b,pad=0)=>[min(a[0],b[0])-pad,min(a[1],b[1])-pad,min(a[2],b[2])-pad,max(a[0],b[0])+pad,max(a[1],b[1])+pad,max(a[2],b[2])+pad];

function enclosingCells(cells){
  const order=[0,1,2].map(k=>cells.toSorted((a,b)=>a[k]-b[k])),pad=1e-8;
  return box=>{
    for(let k=0;k<3;k++){
      const a=(k+1)%3,b=(k+2)%3;
      let edge=box[k];
      for(const f of order[k]){
        if(f[k]+pad>edge)break;
        if(f[k+3]-pad<=edge||f[a]+pad>box[a]||f[b]+pad>box[b]||
           f[a+3]-pad<box[a+3]||f[b+3]-pad<box[b+3])continue;
        edge=f[k+3]-pad;
        if(edge>=box[k+3])return true;
      }
    }
    return false;
  };
}

export class WireField {
  constructor(w,meta,{work=15000}={}){
    // The native terminal proof compares straight lengths on decoded world
    // coordinates. Never depend on a rounded equality at either barrel end.
    const splices=meta.splices.map(rows=>rows.map(c=>({...c,before:c.before+1e-6,after:c.after+1e-6})));
    this.w=w;this.meta={...meta,splices};this.clear=new WireClearance(w,this.meta);this.graph=new HeadingField(this.clear,meta.turn);
    this.encloses=enclosingCells(meta.barrelFree);
    this.validBarrel=(site,part)=>this.encloses(barrelBounds(barrelShape(site,part)));
    this.clear.barrelFits=this.validBarrel;
    this.clear.ownSplice=(wire,route,stock,extension)=>this.ownsSplice(wire,route,stock,extension);
    const p=w.p;this.n=p.byWire.length;this.work=work;this.results=new Array(this.n);
    this.segments=Array.from({length:this.n},()=>[]);const ids=new Map(p.byWire.map((id,j)=>[id,j]));
    for(const q of p.passages)this.segments[ids.get(p.wire[q[0]])].push(q[0]);
    const low=[Infinity,Infinity,Infinity],high=[-Infinity,-Infinity,-Infinity];
    for(const r of meta.free)for(let d=0;d<3;d++){low[d]=min(low[d],r[d]);high[d]=max(high[d],r[d+3]);}
    this.inner=[...low,...high];this.ribbon=new Float64Array(6);this.profile=meta.profiles;
    this.measured={calls:0,ms:0,visits:0};this.actorCredit=new Float64Array(w.n);this.signature=new Float64Array(w.nr*6);this.active=w.active.slice();
    this.fanBoxes=EMPTY;this.fanVariants=w.leadVariants?.slice();this.fansChanged=new Uint8Array(w.n);
    this.spliceLaunchBank=new Map();
    this.loopGroups=loopCatalogue(meta.loop);this.loopPicks=new Map();this.fixedLoopTails=new Map();
    this.referenceLoopChoices=new Map();
  }
  port(s){
    const w=this.w,at=xyz(w.pt,s);
    return {at,anchor:at,axis:xyz(w.dir,s),relief:w.rel[s],stub:s};
  }
  validRelief(j,row){
    if(!row?.found)return false;
    const a=this.port(2*j),b=this.port(2*j+1),pieces=row.pieces;
    const head=pieces[0],tail=pieces.at(-1),first=pieceLength(head),last=pieceLength(tail);
    if(pieces.length===1&&first<a.relief+b.relief)return false;
    const binds=(x,y)=>first>=x.relief&&last>=y.relief&&terminalFits(head,x,true)&&terminalFits(tail,y,false);
    return binds(a,b)||binds(b,a);
  }
  section(a,b,profile,j,opts){
    // Newly constructed tangent stations need a numeric cushion so decoded
    // lengths do not round below exact relief. Leave supplied fixed spans alone.
    if(a.stub!==undefined)a={...a,relief:a.relief+1e-6};
    if(b.stub!==undefined)b={...b,relief:b.relief+1e-6};
    const c=this.inner;
    for(let d=0;d<3;d++){
      this.ribbon[d]=min(c[d],a.at[d]-12,b.at[d]-12);this.ribbon[d+3]=max(c[d+3],a.at[d]+12,b.at[d]+12);
    }
    if(opts?.price)return this.graph.connect(j,a,b,profile,this.ribbon,
      {...opts,work:Math.min(opts.work??this.work,this.jointWork??3500),priceFallback:this.jointPriceFallback??false});
    return this.graph.connect(j,a,b,profile,this.ribbon,{work:this.work,...opts});
  }
  sizes(j){
    const w=this.w,t=w.p.traps,a=j*2,b=a+1,[scheduled,shortest,allowed]=t.wires[j],oa=t.choices[a][w.assign[a]],ob=t.choices[b][w.assign[b]];
    const s=oa[0]>=0?a:ob[0]>=0?b:-1,lead=s===a?oa[0]:s===b?ob[0]:-1,mate=s===a?ob:oa;
    const direct=s<0||allowed.includes(lead)&&mate[1].includes(lead);
    const make=k=>({tube:t.sizes[k][0],bend:t.sizes[k][1],profile:k});
    return {a,b,s,mate,scheduled,stock:make(s<0?scheduled:lead),extension:make(scheduled),direct,canSplice:s>=0&&shortest!==null&&mate[1].includes(scheduled)};
  }
  transform(owner,p,translation=true){
    const w=this.w,x=w.xyz,ix=3*owner,f=w.fm,k=9*owner,o=translation?1:0;
    return [o*x[ix]+f[k]*p[0]+f[k+1]*p[1]+f[k+2]*p[2],o*x[ix+1]+f[k+3]*p[0]+f[k+4]*p[1]+f[k+5]*p[2],o*x[ix+2]+f[k+6]*p[0]+f[k+7]*p[1]+f[k+8]*p[2]];
  }
  fromLocal(owner,q){
    const p=(x,translation=true)=>owner<0?x:this.transform(owner,x,translation);
    if(q.tag==='line')return straight(p(q.a),p(q.b));
    const center=p(q.center),radial=p(q.radial,false),u=p(q.tangent,false);
    const a=add(center,radial,q.radius),b=add(add(center,radial,q.radius*Math.cos(q.sweep)),u,q.radius*Math.sin(q.sweep));
    return {a,b,u,n:rev(radial),r:q.radius,phi:q.sweep};
  }
  fanPort(s,lead){
    if(!lead)return this.port(s);
    const owner=this.w.p.landOwner[s],at=this.transform(owner,lead.point);
    return {at,anchor:at,axis:this.transform(owner,lead.axis,false),relief:lead.relief};
  }
  fanPieces(j,s,pieces,profile,out=false){
    const owner=this.w.p.landOwner[s],world=pieces.map(p=>this.fromLocal(owner,p));
    if(world.some(p=>p.r&&(p.r+EPS<profile.bend||Math.abs(p.phi)>this.meta.turn+EPS)))return null;
    this.clear.knownLead=true;
    try{return this.graph.terminalCheck(j,profile.tube,world,out?{}:this.port(s),{})?world:null;}
    finally{this.clear.knownLead=false;}
  }
  fanSite(s,site){
    const owner=this.w.p.landOwner[s];
    return {...site,near:this.transform(owner,site.near),far:this.transform(owner,site.far),
      axis:this.transform(owner,site.axis,false),rollAxis:site.rollAxis&&this.transform(owner,site.rollAxis,false)};
  }
  loopUnits(){
    return Array.from(this.loopGroups.values(),({id,members,variants})=>{
      const reference=this.referenceLoopChoices.get(id);
      return {id,members,variants:reference?[...variants,reference.variant]:variants};
    });
  }
  passagePermissions(passage){
    const {owner,locknuts,lanes,jackets}=passage,w=this.w,mount=w.pose[4*owner],permit=new Set([...locknuts,...lanes]);
    for(const [,rows] of jackets)for(const row of rows)permit.add(row);
    for(const row of passage.walls.find(([bearing])=>bearing===mount)?.[1]??EMPTY)permit.add(row);
    for(const row of this.meta.obstacles){
      const kind=w.p.kind[row];
      if(w.ro[row]===owner&&kind!=='reserve'&&kind!=='external_keepout'&&kind!=='bundle_lane')permit.add(row);
    }
    return permit;
  }
  checkPassage(j,tube,pieces,from,to,passage,crossing){
    const permit=this.passagePermissions(passage),last=pieces.length-1;
    for(let i=0;i<=last;i++){
      this.clear.prefixPermissions=i===crossing?permit:null;
      try {
        if(!this.graph.terminalCheck(j,tube,[pieces[i]],i===0?from:{},i===last?to:{}))return false;
      } finally {this.clear.prefixPermissions=null;}
    }
    return true;
  }
  groupMatches(group,travelling=-1){
    const w=this.w,q=w.pose;
    return !!group&&group.p.every(([i,m,t,u,v])=>{
      const k=4*i;return q[k]===m&&(i===travelling||q[k+1]===t&&Math.abs(q[k+2]-u)<=EPS&&Math.abs(q[k+3]-v)<=EPS);
    })&&group.s.every(([i,s])=>w.assign[i]===s);
  }
  batteryPinned(j,ends,profile,stock,price){
    const w=this.w,battery=this.meta.batteryUnfused,row=this.meta.batteryPinned?.[w.bat];
    if((battery?.wire!==j&&battery?.returnWire!==j)||row?.kind!=='native-choice'||!this.groupMatches(w.p.battery[w.bat]))return null;
    const positive=j===battery.wire,via=this.meta.passes[j][0],center=this.transform(via.owner,via.center),axis=this.transform(via.owner,via.axis,false);
    let pieces=(positive?row.positive:row.returnPrefix).map(p=>this.fromLocal(-1,p));
    const side=terminalFits(pieces[0],ends[0],true)?0:terminalFits(pieces[0],ends[1],true)?1:-1;
    if(side<0||positive&&!terminalFits(pieces.at(-1),ends[side^1],false))return null;
    const crossing=pieces.findIndex(p=>passageStraight(p,center,axis,via.before,via.after)||
      passageStraight(p,center,rev(axis),via.after,via.before));
    if(crossing<0||!this.checkPassage(j,profile.tube,pieces,ends[side],positive?ends[side^1]:{},via,crossing))return null;
    const mm=length(pieces);
    if(mm>stock+EPS)return null;
    const fixed=pricePath(price,pieces,profile.tube);
    if(positive)return {mm,score:mm+fixed,pieces:side?reversePath(pieces):pieces,splices:0,expanded:0};
    const last=pieces.at(-1),start={at:last.b,axis:pieceAxis(last,true),relief:.002};
    const tail=this.section(start,ends[side^1],profile,j,{price,stock:stock-mm});
    if(!tail)return null;
    pieces=[...pieces,...tail.pieces];
    if(!this.clear.continuationGap(pieces,pieces.length-tail.pieces.length,0,profile.tube))return null;
    return {mm:mm+tail.mm,score:mm+fixed+(tail.score??tail.mm),pieces:side?reversePath(pieces):pieces,
      splices:0,expanded:tail.expanded??0};
  }
  nativeLoopStart(j,from,profile){
    const w=this.w,owner=w.p.boardActor,held=this.meta.loopStarts?.[w.board]?.[j];
    if(!held||from.stub!==2*j+held.side||!this.groupMatches(w.p.board[w.board],owner))return null;
    const pieces=held.pieces.map(p=>this.fromLocal(owner,p));
    if(!terminalFits(pieces[0],from,true)||pieces.some(p=>p.r!==undefined&&
       (p.r+EPS<profile.bend||Math.abs(p.phi)>this.meta.turn+EPS))||
       !this.graph.terminalCheck(j,profile.tube,pieces,from,{}))return null;
    const last=pieces.at(-1);
    return {at:last.b,axis:pieceAxis(last,true),relief:.002,pieces};
  }
  loopExterior(j,row,to,profile,center,axis,passage,stock){
    const held=this.fixedLoopTails.get(j);
    if(held&&Math.abs(held.after-to.relief)<=EPS&&near(held.pieces[0].a,center)&&terminalFits(held.pieces.at(-1),to,false))
      return {pieces:held.pieces,expanded:0,provenance:held.provenance};
    for(const {after,point,origin,pieces} of row.tails){
      if(Math.abs(after-to.relief)>EPS||!near(this.transform(row.owner,point),to.at)||
         !near(this.transform(row.owner,origin),center))continue;
      const tail=pieces.map(p=>this.fromLocal(row.owner,p));
      if(terminalFits(tail.at(-1),to,false))return {pieces:tail,expanded:0};
    }
    // Off-catalogue placements can still supply an exterior continuation;
    // do not let congestion or an interior variant change that geometry.
    const tip=add(center,axis,passage.after);
    const tail=this.section({at:tip,axis,relief:0},to,profile,j,{stock:stock-passage.after});
    if(!tail?.pieces.length||!near(pieceAxis(tail.pieces[0]),axis))return null;
    const first=tail.pieces[0],pieces=first.r===undefined?[straight(center,first.b),...tail.pieces.slice(1)]:
      [straight(center,tip),...tail.pieces];
    return {pieces,expanded:tail.expanded??0};
  }
  loopPlan(j,sides,profile,price,stock=Infinity){
    const row=this.meta.loop[j];
    if(row.kind!=='catalogue'||!row.variants.length)return null;
    const {id,owner,reverse,payout}=row,end=reverse?0:1,from=sides[end^1],to=sides[end];
    const variant=this.loopPicks.get(id)??0,reference=this.referenceLoopChoices.get(id);
    const passage=this.meta.passes[j][0],center=this.transform(owner,passage.center),axis=this.transform(owner,passage.axis,false);
    const exported=row.variants[variant],warm=variant===reference?.variant&&referenceFrame(this,owner).every((p,i)=>near(p,reference.frame[i]))?
      reference.members.get(j):null;
    if(!exported&&!warm)return null;
    const entry=warm?.entry??{at:this.transform(owner,exported.entry),axis:this.transform(owner,exported.axis,false),relief:0};
    const fixed=warm?.pieces??exported.pieces.map(p=>this.fromLocal(owner,p));
    const exterior=this.loopExterior(j,row,to,profile,center,axis,passage,stock),tail=exterior?.pieces;
    if(!tail||!near(fixed.at(-1).b,center)||!near(tail[0].a,center)||
       !passageStraight(tail[0],center,axis,0,passage.after))return null;
    const through=straight(fixed.at(-1).a,tail[0].b);
    if(!passageStraight(through,center,axis,passage.before+payout/2,passage.after))return null;
    const rigid=[...fixed.slice(0,-1),through,...tail.slice(1)],fixedMm=length(rigid);
    if(fixedMm>stock+EPS||rigid.some(p=>p.r!==undefined&&(p.r+EPS<profile.bend||Math.abs(p.phi)>this.meta.turn+EPS))||
       !this.checkPassage(j,profile.tube,rigid,{},to,passage,fixed.length-1))return null;
    const fixedScore=pricePath(price,rigid,profile.tube);
    const witness={id,owner,variant,axis,payout,...(warm?{provenance:reference.provenance}:{})};
    let best=null;
    for(let start=this.nativeLoopStart(j,from,profile)??from;start;start=start===from?null:from){
      const head=start.pieces??EMPTY,headMm=length(head),headScore=pricePath(price,head,profile.tube);
      for(let step=0;step<6;step++){
        const shift=step*(profile.tube+this.meta.gap);
        const at=step?add(entry.at,axis,shift):entry.at;
        if(step&&dotDepth(center,at,axis)<profile.bend+profile.tube)break;
        const leg=step?straight(at,entry.at):null;
        if(leg&&!this.graph.terminalCheck(j,profile.tube,[leg],{},{}))continue;
        const base=headMm+headScore+fixedMm+fixedScore+shift+(leg?pricePath(price,[leg],profile.tube):0);
        if(best&&base+separate(start.at,at)>=best.score-EPS)continue;
        const work=price&&this.jointWork?Math.ceil(this.jointWork/(step===0?2:10)):undefined;
        const state=this.section(start,{...entry,at},profile,j,{price,stock:stock-fixedMm-headMm-shift,...(work?{work}:{})});
        if(!state)continue;
        const folded=leg?[straight(at,fixed[0].b),...fixed.slice(1)]:fixed;
        const submitted=submitLoop(head,state.pieces,folded,tail,witness,reverse);
        if(!submitted)continue;
        const mm=length(submitted.pieces);
        const {approach_straight_index:a,payout_straight_index:b}=submitted.loop,last=submitted.pieces.length-1;
        if(mm>stock+EPS||!this.clear.continuationGap(submitted.pieces,reverse?last-b:a,reverse?last-a:last-b,profile.tube)||
           !payoutSelfClear(submitted,profile.tube,this.meta.gap))continue;
        const candidate={...submitted,mm,score:base+(state.score??state.mm),
          splices:0,expanded:(state.expanded??0)+exterior.expanded,fixed:exterior.provenance};
        if(!price)return candidate;
        if(!best||candidate.score<best.score-EPS)best=candidate;
      }
    }
    return best;
  }
  regular(j,ends,profile,stock,price){
    const w=this.w,stages=this.segments[j];
    if(!stages.length)return this.section(ends[0],ends[1],profile,j,{stock,price});
    if(this.meta.reverse?.[j])ends=ends.toReversed();
    let at=ends[0],mm=0,cost=0,expanded=0;const pieces=[];
    for(let h=0;h<=stages.length;h++){
      const s=stages[h],a=s===undefined?null:xyz(w.pt,s),b=s===undefined?null:xyz(w.tip,s),d=s===undefined?null:xyz(w.dir,s);
      const target=s===undefined?ends[1]:{at:a,axis:rev(d),relief:0};
      let cap=stock-mm;
      const bat=this.meta.batteryUnfused;
      if(bat?.wire===j&&bat.segmentCap!==null&&
         ((s===undefined&&w.p.landOwner[target.stub]===bat.holder)||(h===0&&w.p.landOwner[at.stub]===bat.holder))){
        const via=this.meta.passes[j][0],relief=s===undefined?via.after:via.before;
        cap=min(cap,bat.segmentCap-relief);
      }
      const route=this.section(at,target,profile,j,{stock:cap,price});
      if(!route)return null;
      mm+=route.mm;cost+=route.score??route.mm;expanded+=route.expanded??0;pieces.push(...route.pieces);
      if(s!==undefined){
        const pce=straight(a,b),leg=pieceLength(pce);
        if(this.clear.fanBoxes.length&&!this.clear.fanLeg(j,profile.tube,pce))return null;
        mm+=leg;cost+=leg+pricePath(price,[pce],profile.tube);pieces.push(pce);at={at:b,axis:d,relief:0};
      }
    }
    return mm<=stock+EPS?{mm,score:cost,pieces,expanded,splices:0}:null;
  }
  ownsSplice(wire,route,stock,extension){
    const site=route.site;
    if(!site)return true;
    const part=this.meta.splices[wire].find(c=>c.id===site.part&&sameTerminal(c.near,site.nearTerminal)&&sameTerminal(c.far,site.farTerminal));
    if(!part)return false;
    const shape=barrelShape(site,part);
    return this.encloses(barrelBounds(shape))&&barrelClearsWire(route,stock,extension,shape);
  }
  validPayout(j,row){
    return !row?.loop||payoutSelfClear(row,this.sizes(j).stock.tube,this.meta.gap);
  }
  validSplice(j,row){
    if(!row?.site)return true;
    const s=this.sizes(j);
    return this.ownsSplice(j,row,s.stock,s.extension);
  }

  spliceRoute(j,s,ends,stock,price,found){
    const w=this.w,profile=s.stock;
    const source=s.s%2,a=ends[source],b=ends[source^1],usable=[];
    for(const x of this.meta.splices[j]??EMPTY){
      if(x.profiles&&!x.profiles.includes(profile.profile)||x.factory!==undefined&&x.factory!==source)continue;
      const remaining=stock-w.stock[s.s]-x.onStock-(this.meta.spliceAllowance?.[j]??0);
      if(remaining>=x.before+a.relief-EPS)usable.push({...x,stock:remaining});
    }
    if(usable.length&&(!found||(found.score??found.mm)>separate(a.at,b.at)+60)){
      const cap=max(...usable.map(x=>x.stock-x.before));
      const alternative=this.section(a,b,profile,j,{stock:cap,splice:usable,extension:s.extension,price});
      if(alternative&&(!found||(alternative.score??alternative.mm+60)<(found.score??found.mm)))return alternative;
    }
    return found;
  }
  catalogueSplice(j,s,ends,stock,price){
    const w=this.w,bank=w.leads,source=s.s,side=source%2,family=bank?.stubFamily[source];
    if(!(family>=0))return null;
    const key=`${source}:${w.assign[source]}`;
    let catalogue=this.spliceLaunchBank.get(key);
    if(!catalogue){
      catalogue=[];const seen=new Set();
      for(const variant of bank.families[family].variants){
        const lead=variant.launches.get(source);
        if(!lead?.site||!variant.picks.some(([stub,option])=>stub===source&&option===w.assign[source]))continue;
        const id=JSON.stringify([lead.prefix,lead.site]);
        if(!seen.has(id)){seen.add(id);catalogue.push(lead);}
      }
      this.spliceLaunchBank.set(key,catalogue);
    }
    const parts=this.meta.splices[j]??EMPTY,goal=ends[side^1],drafts=[];
    const allowance=this.meta.spliceAllowance?.[j]??0;
    for(const lead of catalogue){
      if(!sameProfile(lead.source,s.stock)||!sameProfile(lead.extension,s.extension))continue;
      const c=parts.find(c=>c.id===lead.site.part&&c.factory===side&&
        sameTerminal(c.near,lead.site.nearTerminal)&&sameTerminal(c.far,lead.site.farTerminal));
      if(!c||lead.stockMm+w.stock[source]+c.onStock+allowance>stock+EPS)continue;
      const site=this.fanSite(source,lead.site);
      if(!this.clear.spliceSpace(j,site.near,site.axis,c))continue;
      const barrelCost=price?(this.clear.jointSpliceCost?this.clear.splicePrice:pricePath(price,[straight(site.near,site.far)],c.radius)):0;
      const head=this.fanPieces(j,source,lead.prefix,s.stock),out=this.fanPieces(j,source,lead.out,s.extension,true);
      if(!head||!out)continue;
      const port=this.fanPort(source,lead),base=lead.stockMm+c.length+length(out);
      const surcharge=price?60+barrelCost+pricePath(price,head,s.stock.tube)+pricePath(price,out,s.extension.tube):0;
      drafts.push({head,out,site,port,base,surcharge,estimate:base+surcharge+separate(port.at,goal.at)});
    }
    drafts.sort((a,b)=>a.estimate-b.estimate);
    let best=null;
    for(const q of drafts.slice(0,6)){
      if(best&&q.estimate>=(best.score??best.mm)-EPS)break;
      const route=this.section(q.port,goal,s.extension,j,{price,work:price?1200:8000});
      if(!route)continue;
      const tail=[...q.out,...route.pieces],mm=q.base+route.mm;
      if(!spanGap(q.head,tail,s.stock.tube+s.extension.tube+this.meta.gap))continue;
      const score=price?q.base+q.surcharge+(route.score??route.mm):undefined;
      if(best&&(score??mm)>=(best.score??best.mm)-EPS)continue;
      const pieces=[...q.head,...tail];
      if(!this.ownsSplice(j,{pieces,site:q.site},s.stock,s.extension))continue;
      const pieceRadii=new Float64Array(pieces.length).fill(s.stock.tube,0,q.head.length);
      pieceRadii.fill(s.extension.tube,q.head.length);
      best={mm,score,pieces,pieceRadii,splices:1,site:q.site,expanded:route.expanded};
    }
    return best;
  }
  fanRoute(j,s,ends,leads,stock,direct,price){
    const w=this.w,ids=[s.a,s.b],factory=s.s<0?-1:s.s%2;
    const loop=this.meta.loop[j],hasLoop=loop&&loop.kind!=='none',passes=this.segments[j].length;
    // A pinned nose may feed the moving loop, but a pinned exterior tail
    // is not a native-admissible launch and cannot translate with it.
    if(hasLoop&&leads[loop.reverse?0:1])return null;
    const pre=leads.findIndex(l=>l?.site);
    const partOptions=this.meta.splices[j]??EMPTY;
    const canSplice=s.canSplice&&!hasLoop&&!passes;
    const known=(i,profile)=>leads[i]?this.fanPieces(j,ids[i],leads[i].prefix,profile):EMPTY;
    if(pre>=0){
      // Native launch spans are factory -> crimp -> free end even when
      // the factory landing is the second endpoint of the conductor.
      const lead=leads[pre],other=pre^1,profile=s.stock,extension=s.extension;
      if(!canSplice||pre!==factory||leads[other]?.site||
         !sameProfile(lead.source,profile)||!sameProfile(lead.extension,extension))return null;
      const local=lead.site,part=partOptions.find(x=>x.id===local.part&&(x.factory===undefined||x.factory===pre)&&
        sameTerminal(local.nearTerminal,x.near)&&sameTerminal(local.farTerminal,x.far));
      const allowance=this.meta.spliceAllowance?.[j]??0;
      if(!part||lead.stockMm+w.stock[s.s]+part.onStock+allowance>stock+EPS)return null;
      const site=this.fanSite(s.s,local),barrel=straight(site.near,site.far);
      if(!this.clear.spliceSpace(j,site.near,site.axis,part))return null;
      const barrelCost=price?(this.clear.jointSpliceCost?this.clear.splicePrice:pricePath(price,[barrel],part.radius)):0;
      const front=known(pre,profile),out=this.fanPieces(j,ids[pre],lead.out,extension,true),target=known(other,extension);
      if(!front||!out||!target)return null;
      const route=this.section(ends[pre],ends[other],extension,j,{price});
      if(!route)return null;
      const tail=[...out,...route.pieces,...reversePath(target)];
      if(!this.clear.continuationGap(tail,out.length,target.length,extension.tube)||
         !spanGap(front,tail,profile.tube+extension.tube+this.meta.gap))return null;
      const mm=lead.stockMm+pieceLength(barrel)+length(out)+route.mm+(leads[other]?.stockMm??0);
      const score=price?(route.score??route.mm)+mm-route.mm+60+pricePath(price,front,profile.tube)+
        pricePath(price,out,extension.tube)+pricePath(price,target,extension.tube)+barrelCost:undefined;
      const pieces=[...front,...tail];
      if(!this.ownsSplice(j,{pieces,site},profile,extension))return null;
      const pieceRadii=new Float64Array(pieces.length).fill(profile.tube,0,front.length);
      pieceRadii.fill(extension.tube,front.length);
      return {mm,score,pieces,pieceRadii,splices:1,site,expanded:route.expanded};
    }
    let found=null;
    if(s.direct){
      const reversed=hasLoop?loop.reverse:passes&&this.meta.reverse?.[j],first=reversed?1:0,last=first^1,profile=s.stock;
      const limit=direct-(leads[0]?.stockMm??0)-(leads[1]?.stockMm??0);
      if(limit>=-EPS&&(!leads[factory]||sameProfile(leads[factory].source,profile))){
        const head=known(first,profile),tail=known(last,profile);
        if(head&&tail){
          const route=hasLoop?this.loopPlan(j,ends,profile,price,limit):this.regular(j,ends,profile,limit,price);
          if(route)found=hasLoop&&reversed?this.joinFan(route,tail,head,profile,profile,price):
            this.joinFan(route,head,tail,profile,profile,price);
        }
      }
    }
    if(canSplice&&(!leads[factory]||sameProfile(leads[factory].source,s.stock))){
      const head=known(factory,s.stock),target=known(factory^1,s.extension);
      if(head&&target){
        // A catalogue nose without a barrel uses stock, but does not exhaust
        // the option to place a crimp after its last fixed piece.
        const remaining=stock-(leads[factory]?.stockMm??0);
        const route=this.spliceRoute(j,s,ends,remaining,price,null);
        if(route?.site){
          const {near,far}=route.site;
          const i=route.pieces.findIndex((p,k)=>k>0&&separate(p.a,far)<=EPS&&separate(route.pieces[k-1].b,near)<=EPS);
          if(i>0){
            const alt=this.joinFan(route,head,target,s.stock,s.extension,price,i);
            if(alt){
              const at=head.length+i,prefix=alt.pieces.slice(0,at),tail=alt.pieces.slice(at);
              if(this.clear.continuationGap(prefix,head.length,0,s.stock.tube)&&
                 spanGap(prefix,tail,s.stock.tube+s.extension.tube+this.meta.gap)&&
                 this.ownsSplice(j,alt,s.stock,s.extension)&&
                 (!found||(alt.score??alt.mm+60)<(found.score??found.mm)))found=alt;
            }
          }
        }
      }
    }
    return found;
  }
  joinFan(route,head,tail,stock,extension,price,spliceAt=-1){
    const extra=length(head)+length(tail),mm=route.mm+extra;
    const score=price?(route.score??route.mm)+extra+pricePath(price,head,stock.tube)+pricePath(price,tail,extension.tube):
      route.score===undefined?undefined:route.score+extra;
    const pieces=[...head,...route.pieces,...reversePath(tail)];
    let pieceRadii;
    if(spliceAt>=0){
      const i=head.length+spliceAt;
      if(!this.clear.continuationGap(pieces.slice(i),0,tail.length,extension.tube))return null;
      pieceRadii=new Float64Array(pieces.length).fill(stock.tube,0,i);
      pieceRadii.fill(extension.tube,i);
    }else if(!this.clear.continuationGap(pieces,head.length,tail.length,stock.tube))return null;
    let loop=route.loop;
    if(loop&&head.length){
      const offset=head.length;
      loop={...loop,translating_piece_indices:loop.translating_piece_indices.map(i=>i+offset),
        payout_straight_index:loop.payout_straight_index+offset,approach_straight_index:loop.approach_straight_index+offset};
    }
    return {...route,mm,score,pieces,pieceRadii,loop};
  }
  fusePinned(j,s,price){
    const corridor=this.fuseCorridor,parts=this.meta.splices[j],source=s.s;
    if(corridor?.wire!==j||source<0)return null;
    const target=this.port(source^1),stock=s.stock,extension=s.extension;
    let best=null,tried=0;
    for(const {witness:q} of corridor.witnesses()){
      if(q.kind==='direct'){
        const pieces=source===s.a?q.pieces:reversePath(q.pieces),mm=q.stockMm;
        if(this.graph.terminalCheck(j,stock.tube,pieces,this.port(s.a),this.port(s.b))){
          best={pieces,mm,splices:0,score:price?mm+pricePath(price,pieces,stock.tube):undefined};
          if(!price)return best;
        }
        continue;
      }
      if(++tried>12)break;
      const site=q.site,part=parts.find(c=>c.id===site.part&&c.factory===source%2&&
        sameTerminal(c.near,site.nearTerminal)&&sameTerminal(c.far,site.farTerminal));
      if(!part||!this.clear.spliceSpace(j,site.near,site.axis,part))continue;
      const barrelCost=price?(this.clear.jointSpliceCost?this.clear.splicePrice:
        pricePath(price,[straight(site.near,site.far)],part.radius)):0;
      if(!this.graph.terminalCheck(j,stock.tube,q.prefix,this.port(source),{}))continue;
      for(const lead of [q.extension,[...q.extension,...q.launch]]){
        if(!this.graph.terminalCheck(j,extension.tube,lead,{},{}))continue;
        const tip=lead.at(-1),out=this.section({at:tip.b,axis:pieceAxis(tip,true),relief:.002},target,extension,j,
          {price,work:price?1100:3200});
        if(!out)continue;
        const tail=[...lead,...out.pieces],pieces=[...q.prefix,...tail];
        if(!this.clear.continuationGap(tail,lead.length,0,extension.tube)||
           !spanGap(q.prefix,tail,stock.tube+extension.tube+this.meta.gap))continue;
        const mm=q.stockMm+part.separation+length(lead)+out.mm;
        const score=price?mm+60+barrelCost+((out.score??out.mm)-out.mm)+pricePath(price,q.prefix,stock.tube)+
          pricePath(price,lead,extension.tube):undefined;
        if(best&&(score??mm)>=(best.score??best.mm))continue;
        const candidate={pieces,mm,score,site,splices:1,expanded:out.expanded};
        if(!this.ownsSplice(j,candidate,stock,extension))continue;
        candidate.pieceRadii=new Float64Array(pieces.length).fill(stock.tube,0,q.prefix.length);
        candidate.pieceRadii.fill(extension.tube,q.prefix.length);
        best=candidate;
        if(!price)return best;
      }
    }
    return best;
  }
  route(j,price=null,bankOnly=false){
    const w=this.w,p=w.p,began=performance.now(),s=this.sizes(j),profile=s.stock;
    const a=w.leads?.getLaunch(s.a),b=w.leads?.getLaunch(s.b);
    let ends=[this.port(s.a),this.port(s.b)],found=null,fan=false;
    this.clear.block.fill(0);
    const stock=s.s<0?Infinity:w.cap[s.s],direct=stock-w.stock[s.a]-w.stock[s.b]-(this.meta.stockAllowance?.[j]??0);
    const prefer=this.fanFirst!==undefined&&(a?.owner===this.fanFirst||b?.owner===this.fanFirst);
    if(prefer){
      const ports=[this.fanPort(s.a,a),this.fanPort(s.b,b)];
      found=this.fanRoute(j,s,ports,[a,b],stock,direct,price);
      if(found?.loop&&!payoutSelfClear(found,profile.tube,this.meta.gap))found=null;
      if(found){ends=ports;fan=true;}
    }
    // Ordinary probes do not reserve optional fan space. A requested fan is
    // tried first, but a failed extension must not hide an independent way.
    if(!found&&!bankOnly){
      this.clear.ignoreFans=true;
      try{
        if(s.direct){
          if(this.meta.loop[j]?.kind==='catalogue')found=this.loopPlan(j,ends,profile,price,direct);
          else if(!this.meta.loop[j]||this.meta.loop[j].kind==='none')
            found=this.batteryPinned(j,ends,profile,direct,price)??this.regular(j,ends,profile,direct,price);
        }
        if(s.canSplice&&!this.segments[j].length&&this.meta.loop[j]?.kind!=='catalogue'){
          if(!found)found=this.fusePinned(j,s,price);
          if(!found||price)found=this.spliceRoute(j,s,ends,stock,price,found);
          found??=this.catalogueSplice(j,s,ends,stock,price);
        }
      }finally{this.clear.ignoreFans=false;}
    }
    if(!found&&!prefer&&(a||b)){
      ends=[this.fanPort(s.a,a),this.fanPort(s.b,b)];
      found=this.fanRoute(j,s,ends,[a,b],stock,direct,price);
      if(found?.loop&&!payoutSelfClear(found,profile.tube,this.meta.gap))found=null;
      fan=!!found;
    }
    const ms=performance.now()-began;this.measured.calls++;this.measured.ms+=ms;this.measured.visits+=found?.expanded??0;
    const src=ends[0].at,dst=ends[1].at,box=bbox(src,dst,profile.bend+12),blocks=[];
    for(let i=0;i<w.n;i++)if(this.clear.block[i])blocks.push([i,this.clear.block[i]]);
    blocks.sort((a,b)=>b[1]-a[1]);
    let trace=null;
    if(found){
      trace=pieceChords(found.pieces);
      const tube=found.pieceRadii?max(profile.tube,s.extension.tube):profile.tube;
      for(let i=0;i<trace.length;i+=7)for(let d=0;d<3;d++){
        box[d]=min(box[d],trace[i+d]-tube-trace[i+6],trace[i+3+d]-tube-trace[i+6]);
        box[d+3]=max(box[d+3],trace[i+d]+tube+trace[i+6],trace[i+3+d]+tube+trace[i+6]);
      }
    }
    if(a||b)for(const q of this.clear.fanBoxes)if(q[0]===j)for(let d=0;d<3;d++){
      box[d]=min(box[d],q[d+2]);box[d+3]=max(box[d+3],q[d+5]);
    }
    return {wire:p.byWire[j],found:!!found,mm:found?.mm??Infinity,score:found?.score,splices:found?.splices??0,blockers:blocks.slice(0,8),box,ms,expanded:found?.expanded??0,
      missingWeight:found?0:1+0.5*profile.tube+(stock<=130?1.5:0),site:found?.site,pieces:found?.pieces,pieceRadii:found?.pieceRadii,
      loop:found?.loop,fixed:found?.fixed,trace,fan};
  }
  all(){this.clear.sync();for(let j=0;j<this.n;j++)this.results[j]=this.route(j);this.syncGeometry();return this.score();}
  seedUnresolvedLoops(rows,trials,seed){
    if(!trials)return;
    for(const {id,members,variants} of this.loopUnits()){
      const unresolved=members.filter(j=>!rows[j].found);
      if(!unresolved.length)continue;
      const prior=this.loopPicks.get(id);
      let best=prior,bestRows=members.map(j=>rows[j]),missing=unresolved.length,length=Infinity;
      const score=(a,b)=>Number(rows[a].found)-Number(rows[b].found)||a-b;
      const order=members.slice().sort(score),phases=variants.filter(k=>k!==(prior??0));
      let state=(seed^members[0])>>>0;
      for(let t=0;t<Math.min(trials,phases.length)&&missing;t++){
        state=(Math.imul(state,1664525)+1013904223)>>>0;
        const k=t+(state%(phases.length-t)),variant=phases[k];phases[k]=phases[t];phases[t]=variant;
        this.loopPicks.set(id,variant);
        const tested=new Map();
        let absent=0,mm=0;
        for(const j of order){
          const row=this.route(j);
          tested.set(j,row);
          if(row.found)mm+=row.mm;
          else if(++absent>missing)break;
        }
        if(tested.size===members.length&&(absent<missing||absent===missing&&mm<length)){
          missing=absent;length=mm;best=variant;bestRows=members.map(j=>tested.get(j));
        }
      }
      if(best===undefined)this.loopPicks.delete(id);
      else this.loopPicks.set(id,best);
      for(const [k,j] of members.entries())rows[j]=bestRows[k];
    }
  }
  visibleFan(f){const w=this.w;return w.leads?.usable?.[f]?w.leadVariants[f]:-1;}
  syncGeometry(){
    const w=this.w;for(let j=0;j<w.nr;j++){
      const i=3*j,k=6*j;for(let d=0;d<3;d++){this.signature[k+d]=w.gl[i+d];this.signature[k+d+3]=w.gh[i+d];}
    }
    this.active.set(w.active);
    this.fanBoxes=this.clear.fanBoxes;
    if(this.fanVariants)for(let f=0;f<this.fanVariants.length;f++)
      this.fanVariants[f]=this.visibleFan(f);
  }
  jointImpacts(change,rows,fixed){
    const c=this.clear,affected=change.affected,forced=new Set(change.wires);
    c.sync();
    const next=rows.slice(),dirty=[];
    c.changedActors=affected;c.ignoreFans=true;
    try{
      for(let j=0;j<this.n;j++){
        const row=rows[j],size=this.sizes(j),ends=[this.port(size.a),this.port(size.b)];
        if(!row.found&&!forced.has(j)&&!row.blockers.some(([id])=>affected[id]))continue;
        const forward=row.found&&terminalFits(row.pieces[0],ends[0],true)&&terminalFits(row.pieces.at(-1),ends[1],false);
        const backward=row.found&&terminalFits(row.pieces[0],ends[1],true)&&terminalFits(row.pieces.at(-1),ends[0],false);
        const inside=row.found&&(forward||backward)&&!forced.has(j)&&this.jointPartsClear(j,row,size,forward?ends:ends.toReversed());
        if(inside)continue;
        if(fixed.includes(j))return null;
        dirty.push(j);
      }
    }finally{c.changedActors=null;c.ignoreFans=false;}
    return {rows:next,dirty};
  }
  jointPartsClear(j,row,size,ends){
    const c=this.clear,spans=[],radii=jointPieceRadii(row,size),pieces=row.pieces;
    const append=(out,x,y,z,X,Y,Z,r)=>{
      out.push({x,y,z,dx:X-x,dy:Y-y,dz:Z-z,r});
    };
    for(const [i,piece] of pieces.entries()){
      const tube=radii[i],stub=i===0?ends[0].stub:i===pieces.length-1?ends[1].stub:-1;
      const chord=pieceChords([piece]);
      if(!c.run(j,tube,chord,0,0,0,stub))return false;
      if(row.loop)for(let k=0;k<chord.length;k+=7){
        append(spans,...chord.subarray(k,k+6),tube+chord[k+6]);
        spans.at(-1).pieceIndex=i;
      }
    }
    if(row.loop){
      const n=spans.length;
      augmentJointSpans(spans,row,size,null,this,j,append);
      for(let k=n;k<spans.length;k++){
        const s=spans[k];
        if(!c.segment(j,s.r,s.x,s.y,s.z,s.x+s.dx,s.y+s.dy,s.z+s.dz))return false;
      }
    }
    if(row.site){
      const s=row.site,part=this.meta.splices[j].find(q=>q.id===s.part&&sameTerminal(s.nearTerminal,q.near)&&sameTerminal(s.farTerminal,q.far));
      if(!part||!c.spliceSpace(j,s.near,s.axis??directions[s.heading],part))return false;
    }
    return true;
  }

  update(parts){
    const w=this.w,region=[],changed=parts instanceof Uint8Array?parts:Uint8Array.from(parts),fansChanged=this.fansChanged;
    this.clear.sync();
    fansChanged.fill(0);
    if(this.fanVariants)for(let f=0;f<this.fanVariants.length;f++)
      if(this.fanVariants[f]!==this.visibleFan(f))fansChanged[w.p.partFans[f].owner]=1;
    const before=this.fanBoxes,after=this.clear.fanBoxes,changedVariant=fansChanged.includes(1);
    const dirtyFanBox=q=>q&&(q[8]===undefined?changedVariant:changed[q[8]]||fansChanged[q[8]]);
    for(let j=0;j<max(before.length,after.length);j++){
      const a=before[j],b=after[j];
      if(!sameBox(a,b)||dirtyFanBox(a)||dirtyFanBox(b)){
        if(a)region.push(a.slice(2,8));if(b)region.push(b.slice(2,8));
      }
    }
    for(let j=0;j<w.nr;j++){
      const id=w.ro[j];if(!changed[id]||!w.active[j]&&!this.active[j])continue;
      const k=6*j,i=3*j;
      region.push([min(this.signature[k],w.gl[i]),min(this.signature[k+1],w.gl[i+1]),min(this.signature[k+2],w.gl[i+2]),
                   max(this.signature[k+3],w.gh[i]),max(this.signature[k+4],w.gh[i+1]),max(this.signature[k+5],w.gh[i+2])]);
    }
    let evaluated=0,next=this.results.slice();
    for(let j=0;j<this.n;j++){
      const r=this.results[j],a=w.p.landOwner[2*j],b=w.p.landOwner[2*j+1];
      const passageMoved=this.segments[j].some(stub=>changed[w.ro[w.ns+stub]]);
      if(changed[a]||changed[b]||fansChanged[a]||fansChanged[b]||passageMoved||!r||
         region.some(q=>intersects(r.box,q,max(5,this.meta.gap)))||!r.found&&r.blockers.some(([id])=>changed[id]||fansChanged[id])){
        next[j]=this.route(j);evaluated++;
      }
    }
    return {...this.score(next),evaluated,results:next};
  }
  accept(trial){this.results=trial.results;if(this.w.leads)this.clear.sync();this.syncGeometry();}
  score(rows=this.results){
    let missing=0,weighted=0,length=0,splices=0;const credit=this.actorCredit;credit.fill(0);
    for(const r of rows){if(!r.found){missing++;weighted+=r.missingWeight;for(let j=0;j<r.blockers.length;j++)credit[r.blockers[j][0]]+=(8-j)/8;}
      else {length+=r.mm;splices+=r.splices;}}
    // Total is routed length plus a 60 mm-equivalent penalty per splice.
    return {missing,weighted,length,splices,total:length+60*splices};
  }
}
