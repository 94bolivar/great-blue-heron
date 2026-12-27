import {WireClearance, pieceChords} from './field-clear20.mjs';
import {EPS, FLAGS, TOOLS} from './world.mjs';

const {max, min, sqrt} = Math;
const BOX = 6, CHORD = 7, TOP = 32;
const SHADOW = TOOLS | FLAGS.pull | FLAGS.stroke | FLAGS.gland;
const clamp = x => max(0, min(1, x));

function nearBox(a,b,h,j,r) {
  return b[j+2]-a[5]<=r&&a[2]-h[j+2]<=r&&b[j]-a[3]<=r&&a[0]-h[j]<=r&&b[j+1]-a[4]<=r&&a[1]-h[j+1]<=r;
}

function separation(a, i, b, h, j = 0, d = 3) {
  const x = max(b[j] - a[i+3], a[i] - h[j+d]);
  const y = max(b[j+1] - a[i+4], a[i+1] - h[j+d+1]);
  const z = max(b[j+2] - a[i+5], a[i+2] - h[j+d+2]);
  return x<=0 && y<=0 && z<=0 ? max(x, y, z) : sqrt(max(0,x)**2+max(0,y)**2+max(0,z)**2);
}

function boxAt(src, i, basis, k, origin, o, dest, j, pad = 0) {
  for (let d = 0; d < 3; d++) {
    const m = k+3*d, a = basis[m], b = basis[m+1], c = basis[m+2], p = origin[o+d];
    dest[j+d] = p+a*src[i+(a>=0?0:3)]+b*src[i+(b>=0?1:4)]+c*src[i+(c>=0?2:5)]-pad;
    dest[j+d+3] = p+a*src[i+(a>=0?3:0)]+b*src[i+(b>=0?4:1)]+c*src[i+(c>=0?5:2)]+pad;
  }
}

function chordAt(src, i, basis, k, origin, o, dest) {
  for (let d = 0; d < 3; d++) {
    const m = k+3*d, a = basis[m], b = basis[m+1], c = basis[m+2], p = origin[o+d];
    dest[i+d] = p+a*src[i]+b*src[i+1]+c*src[i+2];
    dest[i+3+d] = p+a*src[i+3]+b*src[i+4]+c*src[i+5];
  }
  dest[i+6] = src[i+6];
}

function localChords(p) {
  if (p.tag === 'line') return pieceChords([{a:p.a,b:p.b}]);
  const a = p.center.map((x,d) => x+p.radius*p.radial[d]);
  const b = p.center.map((x,d) => x+p.radius*(p.radial[d]*Math.cos(p.sweep)+p.tangent[d]*Math.sin(p.sweep)));
  return pieceChords([{a,b,n:p.radial.map(x=>-x),u:p.tangent,r:p.radius,phi:p.sweep}]);
}

function chordGap(a, i, b, j) {
  const ux=a[i+3]-a[i], uy=a[i+4]-a[i+1], uz=a[i+5]-a[i+2];
  const vx=b[j+3]-b[j], vy=b[j+4]-b[j+1], vz=b[j+5]-b[j+2];
  const x=a[i]-b[j], y=a[i+1]-b[j+1], z=a[i+2]-b[j+2];
  const U=ux*ux+uy*uy+uz*uz, V=vx*vx+vy*vy+vz*vz, C=ux*vx+uy*vy+uz*vz;
  const D=ux*x+uy*y+uz*z, E=vx*x+vy*y+vz*z;
  let s=0, t=0;
  if (!U) t=V?clamp(E/V):0;
  else if (!V) s=clamp(-D/U);
  else {
    // Squared cross product does not cancel for nearly parallel chords.
    const nx=uy*vz-uz*vy, ny=uz*vx-ux*vz, nz=ux*vy-uy*vx;
    const det=nx*nx+ny*ny+nz*nz;
    s=det?clamp((nx*(vy*z-vz*y)+ny*(vz*x-vx*z)+nz*(vx*y-vy*x))/det):0;
    t=(C*s+E)/V;
    if (t<0) {t=0;s=clamp(-D/U);}
    else if (t>1) {t=1;s=clamp((C-D)/U);}
  }
  return (x+ux*s-vx*t)**2+(y+uy*s-vy*t)**2+(z+uz*s-vz*t)**2;
}

function tubeHit(a, i, hi, b, j, hj, gap) {
  for (; i<hi; i+=CHORD) for (let k=j; k<hj; k+=CHORD) {
    const r=gap+a[i+6]+b[k+6];
    if (chordGap(a,i,b,k)<=r*r) return true;
  }
  return false;
}

function compile(p, owner, entry, ordinal) {
  const launches = new Map(entry.launches.map(q=>[q.stub,{...q,owner}]));
  const byWire = new Map(entry.launches.map(q=>[q.wire,q]));
  const local = new Float64Array(entry.boxes.length*BOX), chords = [], offsets = [0];
  const wire = new Uint16Array(entry.boxes.length), hardware = new Uint8Array(wire.length);
  const stub = new Int16Array(wire.length).fill(-1), radius = new Float64Array(wire.length);
  const piece = new Uint16Array(p.byWire.length);
  for (let i=0;i<wire.length;i++) {
    const q=entry.boxes[i], id=q[0];wire[i]=id;hardware[i]=q[1];
    for (let d=0;d<BOX;d++) local[i*BOX+d]=q[2+d];
    if (!hardware[i]) {
      const a=byWire.get(id), k=piece[id]++, prefix=k<a.prefix.length;
      const packed=localChords(prefix?a.prefix[k]:a.out[k-a.prefix.length]);
      chords.push(...packed);
      radius[i]=(prefix?a.source:a.extension).tube;
      if (!a.site) stub[i]=a.stub;
    }
    offsets.push(chords.length);
  }
  const slots=entry.picks.map(([s,o])=>p.options[s][o][1]);
  const b=entry.footprint, x=b[3]-b[0], y=b[4]-b[1], z=b[5]-b[2];
  return {index:entry.index??ordinal, footprint:b, size:Math.cbrt(x*y*z), branches:entry.branches,
          picks:entry.picks, slots, unique:new Set(slots).size===slots.length,
          launches, local, chords:Float64Array.from(chords), offsets:Uint32Array.from(offsets), wire, hardware, stub, radius};
}

function worldFan(boxes, chords) {
  const bounds = new Float64Array(BOX*boxes);
  return {variant:null, owner:-1, frame:new Float64Array(12), bounds, highs:bounds.subarray(3),
          footprint:new Float64Array(BOX), chords:new Float64Array(chords), radii:new Float64Array(boxes), ready:new Uint8Array(boxes)};
}

function result(credit = null) {return {hard:0,score:0,credit};}
function hit(q, a, b, depth, hard = true) {
  const n=(hard?1:.18)*(1+.25*min(4,max(0,-depth)));
  if (hard) q.hard++;
  q.score+=n;
  if (q.credit) {
    q.credit[a]+=n;
    if (b!==a) q.credit[b]+=n;
  }
}

export class LeadFans {
  constructor(w, meta) {
    this.w=w;this.meta=meta;this.gap=meta.gap;
    const p=w.p, nw=p.byWire.length;
    this.stubFamily=new Int16Array(w.nl).fill(-1);
    let maxBoxes=0, maxChords=0, maxTube=0;
    this.families=(p.partFans??[]).map((entry,f)=>{
      const variants=entry.variants.map((v,i)=>compile(p,entry.owner,v,i));
      const members=variants[0]?.picks??[];
      for (const [s] of members) this.stubFamily[s]=f;
      let boxes=0, chords=0;
      const envelope=new Float64Array([Infinity,Infinity,Infinity,-Infinity,-Infinity,-Infinity]);
      for (const v of variants) {
        boxes=max(boxes,v.wire.length);chords=max(chords,v.chords.length);
        for (let d=0;d<3;d++) {envelope[d]=min(envelope[d],v.footprint[d]);envelope[d+3]=max(envelope[d+3],v.footprint[d+3]);}
      }
      maxBoxes=max(maxBoxes,boxes);maxChords=max(maxChords,chords);
      return {owner:entry.owner, variants, envelope, world:worldFan(boxes,chords)};
    });
    for (const [tube] of p.traps.sizes) maxTube=max(maxTube,tube);
    this.maxTube=maxTube;
    this.trial=worldFan(maxBoxes,maxChords);this.foot=new Float64Array(BOX);this.envelope=new Float64Array(BOX);
    this.near=new Uint16Array(w.ns+w.p.nstub);
    this.wireMarks=new Float64Array(nw*nw);this.stamp=0;
    const ids=new Map(p.byWire.map((x,i)=>[x,i]));
    this.stubWire=Uint16Array.from(p.wire,x=>ids.get(x));
    this.stubs=new Float64Array(CHORD*p.nstub);
    this.stubBounds=new Float64Array(BOX*p.nstub);this.stubHead=this.stubBounds.subarray(3);
    this.permitted=new Uint8Array(nw*w.ns);
    const layers=new Uint8Array(w.ns);
    for (const j of meta.obstacles) layers[j]=1;
    for (let j=p.nsource;j<w.ns;j++) if (!layers[j] && (w.rowMask[j]&SHADOW)) layers[j]=2;
    this.layers=layers;
    this.rows=Uint16Array.from(layers.keys()).filter(j=>layers[j]);
    meta.permissions.forEach((rows,j)=>{for (const r of rows) this.permitted[j*w.ns+r]=1;});
    this.clear=new WireClearance(w,meta);
    this.cells=Float64Array.from(meta.free.flat());
    this.inner=new Float64Array([Infinity,Infinity,Infinity,-Infinity,-Infinity,-Infinity]);
    for (let i=0;i<this.cells.length;i+=BOX) for (let d=0;d<3;d++) {
      this.inner[d]=min(this.inner[d],this.cells[i+d]);this.inner[d+3]=max(this.inner[d+3],this.cells[i+d+3]);
    }
    this.cellOrder=[0,1,2].map(d=>Uint16Array.from(meta.free.keys()).sort((a,b)=>this.cells[a*BOX+d]-this.cells[b*BOX+d]));
    this.held=new Uint8Array(p.slots);this.overrides=new Int16Array(w.nl).fill(-1);
    this.shortlist=new Int16Array(TOP);this.coarseScores=new Float64Array(TOP);
    this.metrics=result(new Float64Array(w.n));this.trialMetrics=result();
    this.usable=new Uint8Array(this.families.length);
    this.ownHits=new Uint16Array(this.families.length);
    this.familyClash=new Uint8Array(this.families.length);
  }

  chosen(f) {return this.families[f].variants[this.w.leadVariants[f]]??null;}

  slotHolds(f) {
    const w=this.w,p=w.p,h=this.held;h.fill(0);
    if (w.stud>=0) for (const slot of p.stud[w.stud].slots) h[slot]=1;
    for (let s=0;s<w.nl;s++) if (this.stubFamily[s]!==f) {
      const slot=p.options[s][w.assign[s]][1];
      if (h[slot]) return false;
      h[slot]=1;
    }
    return true;
  }

  fitsSlots(v) {
    if (!v.unique) return false;
    for (const slot of v.slots) if (this.held[slot]) return false;
    return true;
  }

  install(f) {
    const v=this.chosen(f);if (!v) return false;
    if (!this.slotHolds(f)||!this.fitsSlots(v)) return false;
    for (const [s,o] of v.picks) this.w.assign[s]=o;
    this.w.makeSlots();
    return true;
  }

  branchPairs() {
    let pairs=null;
    for (let f=0;f<this.families.length;f++) {
      const selected=this.chosen(f)?.branches;
      if (selected) Object.assign(pairs??={...this.w.p.branches},selected);
    }
    return pairs;
  }

  getLaunch(stub) {
    const f=this.stubFamily[stub];
    return f>=0&&this.usable[f] ? this.chosen(f)?.launches.get(stub)??null : null;
  }

  option(s, overrides) {
    const w=this.w, i=overrides?overrides[s]:-1;
    return w.p.traps.choices[s][i>=0?i:w.assign[s]];
  }

  passiveRadius(s, overrides) {
    const p=this.w.p.traps, own=this.option(s,overrides), [lead]=this.option(s^1,overrides);
    const [scheduled,,admitted]=p.wires[s>>1];
    return own[0]<0 && lead>=0 && own[1].includes(lead) && admitted.includes(lead)
      ? max(p.sizes[scheduled][0],p.sizes[lead][0]) : 0;
  }

  syncWorld(v, owner, out, overrides = null) {
    const w=this.w, f=w.fm, x=w.xyz, k=owner*9, o=owner*3;
    let changed=out.variant!==v||out.owner!==owner, extra=0;
    for (let d=0;d<9;d++) {changed ||= out.frame[d]!==f[k+d];out.frame[d]=f[k+d];}
    for (let d=0;d<3;d++) {changed ||= out.frame[9+d]!==x[o+d];out.frame[9+d]=x[o+d];}
    for (let j=0;j<v.wire.length;j++) {
      const r=v.radius[j], s=v.stub[j], tube=s>=0?max(r,this.passiveRadius(s,overrides)):r;
      changed ||= out.radii[j]!==tube;out.radii[j]=tube;extra=max(extra,tube-r);
    }
    if (!changed) return;
    out.variant=v;out.owner=owner;out.ready.fill(0);
    boxAt(v.footprint,0,f,k,x,o,out.footprint,0,extra);
    for (let j=0;j<v.wire.length;j++) boxAt(v.local,j*BOX,f,k,x,o,out.bounds,j*BOX,out.radii[j]-v.radius[j]);
  }

  syncSelected(except=-1, overrides = null) {
    let active=0;
    for (let f=0;f<this.families.length;f++) {
      const q=this.families[f], v=this.chosen(f);
      if (f===except||!v||!this.w.onPart[q.owner]) {q.world.variant=null;continue;}
      this.syncWorld(v,q.owner,q.world,overrides);active++;
    }
    return active;
  }

  syncStubs(overrides = null) {
    const w=this.w, p=w.p.traps, points=this.stubs, boxes=this.stubBounds;
    for (let s=0;s<w.p.nstub;s++) {
      if (!w.active[w.ns+s]||!w.allow[w.ns+s]) continue;
      let r=w.rr[s];
      if (s<w.nl) {
        if (!overrides) r=w.cert.tube[s];
        else {
          const own=this.option(s,overrides), mate=this.option(s^1,overrides);
          const a=s%2?mate:own, b=s%2?own:mate, lead=a[0]>=0?a[0]:b[0];
          const [scheduled,splice,admitted]=p.wires[s>>1];
          const direct=lead>=0&&admitted.includes(lead)&&(own[0]>=0?mate:own)[1].includes(lead);
          const source=lead<0?p.sizes[scheduled][0]:p.sizes[lead][0], extension=p.sizes[scheduled][0];
          r=own[0]>=0||direct&&splice===null?source:direct?min(source,extension):extension;
        }
      }
      const j=s*CHORD,k=s*BOX,i=s*3;
      for (let d=0;d<3;d++) {
        const a=w.pt[i+d], b=w.tip[i+d];points[j+d]=a;points[j+3+d]=b;
        boxes[k+d]=min(a,b)-r;boxes[k+3+d]=max(a,b)+r;
      }
      points[j+6]=r;
    }
  }

  chordsFor(a,j) {
    if (!a.ready[j]) {
      const w=this.w,v=a.variant,o=a.owner;
      for (let i=v.offsets[j];i<v.offsets[j+1];i+=CHORD) chordAt(v.chords,i,w.fm,9*o,w.xyz,3*o,a.chords);
      a.ready[j]=1;
    }
    return a.chords;
  }

  gather(foot, owner, pad) {
    const w=this.w, near=this.near;let n=0;
    // The rigid catalogue already certified its own physical rows, not work-phase proxies.
    for (const j of this.rows) if (w.active[j]&&w.allow[j] && (w.ro[j]!==owner||this.layers[j]===2) &&
        nearBox(foot,w.gl,w.gh,3*j,pad)) near[n++]=j;
    for (let s=0;s<w.p.nstub;s++) {
      const j=w.ns+s;
      if (!w.active[j]||!w.allow[j]) continue;
      const f=this.stubFamily[s];
      if (f>=0&&this.families[f].owner===owner) continue;
      if (nearBox(foot,this.stubBounds,this.stubHead,BOX*s,pad+this.gap)) near[n++]=j;
    }
    return n;
  }

  // Footprints choose the shortlist, never alone decide a hard contact.
  coarse(foot, n, owner) {
    const w=this.w;let score=0;
    for (let i=0;i<n;i++) {
      const j=this.near[i], k=j-w.ns;
      const d=k>=0?separation(foot,0,this.stubBounds,this.stubHead,k*BOX,0)-this.gap
                  :separation(foot,0,w.gl,w.gh,3*j,0);
      if (d<=0) score+=(this.layers[j]===2?.1:k>=0?.55:1)*(1+.15*min(10,-d));
    }
    for (const {world:b} of this.families) if (b.variant&&b.owner!==owner) {
      const d=separation(foot,0,b.footprint,b.footprint)-this.gap;
      if (d<=0) score+=1+.15*min(10,-d);
    }
    for (let d=0;d<3;d++) score+=max(0,this.inner[d]-foot[d],foot[d+3]-this.inner[d+3]);
    return score;
  }

  enclosed(box, i) {
    const C=this.cells,pad=1e-8;
    // A rim and main cell may jointly cover one axis, but neither may have a transverse hole.
    for (let d=0;d<3;d++) {
      const a=(d+1)%3,b=(d+2)%3, end=box[i+d+3];let covered=box[i+d];
      for (const cell of this.cellOrder[d]) {
        const j=cell*BOX, lo=C[j+d]+pad, hi=C[j+d+3]-pad;
        if (lo>covered) break;
        if (hi<=covered||C[j+a]+pad>box[i+a]||C[j+b]+pad>box[i+b]||C[j+a+3]-pad<box[i+a+3]||C[j+b+3]-pad<box[i+b+3]) continue;
        if (hi>=end) return true;
        covered=hi;
      }
    }
    return false;
  }

  wireBox(a,j, lo,hi,k,row=-1) {
    const v=a.variant, c=this.chordsFor(a,j);
    for (let i=v.offsets[j];i<v.offsets[j+1];i+=CHORD) {
      const r=a.radii[j]+c[i+6];
      if (row>=0 && this.w.ax[row]>=0) {
        if (!this.clear.cylinder(row,c[i],c[i+1],c[i+2],c[i+3],c[i+4],c[i+5],r)) return true;
      } else if (!this.clear.box(c[i],c[i+1],c[i+2],c[i+3],c[i+4],c[i+5],lo,hi,k,r*r)) return true;
    }
    return false;
  }

  hardwareGap(box, i, row, broad) {
    const w=this.w,k=w.ax[row],j=3*row;
    if (k<0) return broad;
    let radial=0;
    for (let d=0;d<3;d++) if (d!==k) {
      const m=j+d,c=(w.lo[m]+w.hi[m])*.5,p=w.lo[m]-w.gl[m];
      radial+=max(0,box[i+d]-c-p,c-box[i+d+3]-p)**2;
    }
    return max(broad,sqrt(radial)-w.r[row]);
  }

  againstRow(a,row,q) {
    const w=this.w, v=a.variant, b=a.bounds, s=row-w.ns, stamp=++this.stamp, marks=this.wireMarks;
    const o=w.ro[row], shadow=this.layers[row]===2&&!(q.requireTools&&(w.rowMask[row]&TOOLS));
    for (let j=0;j<v.wire.length;j++) {
      const id=v.wire[j], h=v.hardware[j], at=j*BOX;
      if (marks[id]===stamp) continue;
      let d;
      if (s>=0) {
        if (this.stubWire[s]===id) continue;
        const k=s*CHORD, r=this.stubs[k+6];
        d=separation(b,at,this.stubBounds,this.stubHead,s*BOX,0)-(h?0:this.gap);
        if (d>EPS) continue;
        if (h) {
          const c=this.stubs;
          if (this.clear.box(c[k],c[k+1],c[k+2],c[k+3],c[k+4],c[k+5],b,a.highs,at,r*r)) continue;
        } else if (!tubeHit(this.chordsFor(a,j),v.offsets[j],v.offsets[j+1],this.stubs,k,k+CHORD,a.radii[j]+this.gap)) continue;
      } else {
        if (!h&&this.permitted[id*w.ns+row]) continue;
        d=separation(b,at,w.gl,w.gh,row*3,0);
        if (d>EPS) continue;
        if (h ? this.hardwareGap(b,at,row,d)>EPS : !this.wireBox(a,j,w.gl,w.gh,row*3,row)) continue;
      }
      marks[id]=stamp;hit(q,a.owner,o,d,!shadow);
    }
  }

  againstFan(a,b,q) {
    const base=separation(a.footprint,0,b.footprint,b.footprint);
    if (base>this.gap+EPS) return;
    const x=a.variant,y=b.variant, stamp=++this.stamp, nw=this.w.p.byWire.length, marks=this.wireMarks;
    for (let i=0;i<x.wire.length;i++) for (let j=0;j<y.wire.length;j++) {
      const at=i*BOX, bt=j*BOX, h=x.hardware[i], k=y.hardware[j], key=x.wire[i]*nw+y.wire[j];
      if (marks[key]===stamp) continue;
      const gap=h||k?0:this.gap, d=separation(a.bounds,at,b.bounds,b.highs,bt,0)-gap;
      if (d>EPS) continue;
      if (h&&!k&&!this.wireBox(b,j,a.bounds,a.highs,at)) continue;
      if (k&&!h&&!this.wireBox(a,i,b.bounds,b.highs,bt)) continue;
      if (!h&&!k&&!tubeHit(this.chordsFor(a,i),x.offsets[i],x.offsets[i+1],this.chordsFor(b,j),y.offsets[j],y.offsets[j+1],a.radii[i]+b.radii[j]+gap)) continue;
      marks[key]=stamp;hit(q,a.owner,b.owner,d);
    }
  }

  check(a,n,q) {
    const stamp=++this.stamp, v=a.variant;
    for (let j=0;j<v.wire.length;j++) {
      const id=v.wire[j];
      if (v.hardware[j]&&this.wireMarks[id]!==stamp&&!this.enclosed(a.bounds,j*BOX)) {
        this.wireMarks[id]=stamp;hit(q,a.owner,this.w.p.case,0);
      }
    }
    for (let i=0;i<n;i++) this.againstRow(a,this.near[i],q);
  }

  // Qualify the actual assignment against every catalogue entry, independent
  // of the coarse shortlist or any other optional fan selected for routing.
  clearCompatible(f,limit=Infinity) {
    const {owner,variants}=this.families[f],w=this.w,a=this.trial,q=this.trialMetrics,clear=[];
    this.syncStubs();
    q.requireTools=true;
    try{
      for(let i=0;i<variants.length;i++){
        const v=variants[i];
        if(!v.picks.every(([s,o])=>w.assign[s]===o))continue;
        this.syncWorld(v,owner,a);
        q.hard=0;q.score=0;
        this.check(a,this.gather(a.footprint,owner,EPS),q);
        if(!q.hard){
          clear.push(i);
          if(clear.length>=limit)break;
        }
      }
    }finally{q.requireTools=false;}
    return clear;
  }

  select(f, top=TOP, preferTight=false) {
    const family=this.families[f],{owner,variants}=family,w=this.w;
    const limit=min(TOP,max(1,Math.floor(top)),variants.length), ranks=this.coarseScores, ids=this.shortlist;
    if (!limit||!this.slotHolds(f)) {
      w.leadVariants[f]=-1;
      return {variant:-1,index:-1,hard:Infinity,score:Infinity};
    }
    this.syncSelected(f);this.syncStubs();
    boxAt(family.envelope,0,w.fm,9*owner,w.xyz,3*owner,this.envelope,0,this.maxTube);
    const n=this.gather(this.envelope,owner,EPS);
    let length=0;
    for (let i=0;i<variants.length;i++) {
      const v=variants[i];if (!this.fitsSlots(v)) continue;
      boxAt(v.footprint,0,w.fm,9*owner,w.xyz,3*owner,this.foot,0);
      const rank=this.coarse(this.foot,n,owner)+(preferTight?.08*v.size:0);
      let j=min(length,limit-1);
      if (length===limit&&rank>=ranks[j]) continue;
      while (j>0&&rank<ranks[j-1]) {ranks[j]=ranks[j-1];ids[j]=ids[j-1];j--;}
      ranks[j]=rank;ids[j]=i;length=min(limit,length+1);
    }
    const a=this.trial, q=this.trialMetrics;
    let variant=-1,index=-1,hard=Infinity,score=Infinity,size=Infinity;
    for (let i=0;i<length;i++) {
      const ordinal=ids[i],v=variants[ordinal];
      for (const [s,o] of v.picks) this.overrides[s]=o;
      this.syncStubs(this.overrides);
      this.syncSelected(f,this.overrides);this.syncWorld(v,owner,a,this.overrides);
      q.hard=0;q.score=0;
      this.check(a,this.gather(a.footprint,owner,EPS),q);
      for (const {world:b} of this.families) if (b.variant) this.againstFan(a,b,q);
      for (const [s] of v.picks) this.overrides[s]=-1;
      if (q.hard<hard||q.hard===hard&&(q.score<score||q.score===score&&(preferTight&&v.size<size||(!preferTight||v.size===size)&&ordinal<variant))) {
        variant=ordinal;index=v.index;hard=q.hard;score=q.score;size=v.size;
      }
    }
    w.leadVariants[f]=variant;
    return {variant,index,hard,score};
  }

  evaluate() {
    const q=this.metrics,usable=this.usable,own=this.ownHits,clashes=this.familyClash;
    q.hard=0;q.score=0;q.credit.fill(0);q.clear=0;q.priority=0;q.penalty=0;
    usable.fill(0);own.fill(0);clashes.fill(0);
    if (!this.syncSelected()) return q;
    this.syncStubs();
    let active=0,clear=0;
    for (let f=0;f<this.families.length;f++) {
      const a=this.families[f].world;if (!a.variant) continue;
      active|=1<<f;let before=q.hard;
      this.check(a,this.gather(a.footprint,a.owner,EPS),q);
      own[f]=q.hard-before;if(!own[f])clear|=1<<f;
      for (let j=0;j<f;j++) {
        const b=this.families[j].world;if (!b.variant) continue;
        before=q.hard;this.againstFan(a,b,q);
        if(q.hard>before){clashes[f]|=1<<j;clashes[j]|=1<<f;}
      }
    }
    // Four choices: take a largest compatible subset, favor WG and LVD on ties.
    let best=0,quality=-1;
    for(let set=clear;;set=(set-1)&clear){
      let n=0,priority=0,ok=true;
      for(let f=0;f<this.families.length;f++)if(set&(1<<f)){
        if(set&clashes[f]){ok=false;break;}
        n++;priority+=f===0?2:f===1?1:0;
      }
      if(ok&&4*n+priority>quality){best=set;quality=4*n+priority;q.clear=n;q.priority=priority;}
      if(!set)break;
    }
    for(let f=0;f<this.families.length;f++)if(active&(1<<f)){
      if(best&(1<<f))usable[f]=1;
      else q.penalty+=(f===0?2.35:f===1?2.20:2)+.16*Math.min(5,own[f]);
    }
    return q;
  }

  boxes(usableOnly=false) {
    this.syncSelected();const out=[];
    for (let f=0;f<this.families.length;f++) {
      const a=this.families[f].world;
      if(!a.variant||usableOnly&&!this.usable[f])continue;
      const v=a.variant,b=a.bounds;
      for (let i=0;i<v.wire.length;i++) {
        const j=i*BOX;out.push([v.wire[i],v.hardware[i],b[j],b[j+1],b[j+2],b[j+3],b[j+4],b[j+5],a.owner]);
      }
    }
    return out;
  }
}
