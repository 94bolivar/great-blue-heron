const EPS = 1e-8;
const SHORT = 1e-3;
const END = SHORT / 2;
const QUARTER = Math.PI / 2;
const ZERO = [0, 0, 0];

export const directions = [
  [1, 0, 0], [0, 1, 0], [0, 0, 1], [-1, 0, 0], [0, -1, 0], [0, 0, -1],
];

const norm = ([x, y, z]) => Math.hypot(x, y, z);
const scale = ([x, y, z], k) => [x * k, y * k, z * k];
const add = ([x, y, z], [a, b, c]) => [x + a, y + b, z + c];
const sub = ([x, y, z], [a, b, c]) => [x - a, y - b, z - c];
const dot = ([x, y, z], [a, b, c]) => x * a + y * b + z * c;
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
const shifted = ([x, y, z], [a, b, c], k) => [x + a * k, y + b * k, z + c * k];
const opposite = h => (h + 3) % 6;
const normalized = axis => scale(axis, 1 / norm(axis));
const turnSin = phi => Math.abs(phi) === QUARTER ? Math.sign(phi) : Math.sin(phi);
const turnCos = phi => Math.abs(phi) === QUARTER ? 0 : Math.cos(phi);
const versine = phi => Math.abs(phi) === QUARTER ? 1 : 2 * Math.sin(phi / 2) ** 2;

function pointsAlong(delta, axis) {
  const length = dot(delta, axis);
  return length > EPS && norm(cross(delta, axis)) <= EPS * length;
}

export function straight(a, b) {
  return {a, b};
}

// n points into the circle and u is the tangent for increasing sweep angle.
export function makeArc(at, u, n, R, phi) {
  if(Math.abs(Math.abs(phi)-QUARTER)<=4*Number.EPSILON)phi=Math.sign(phi)*QUARTER;
  const s = R * turnSin(phi), k = R * versine(phi);
  const b = [at[0] + u[0] * s + n[0] * k,
    at[1] + u[1] * s + n[1] * k,
    at[2] + u[2] * s + n[2] * k];
  return {a: at, b, n, u, r: R, phi};
}

export function pieceLength(piece) {
  const {a, b} = piece;
  return piece.r === undefined
    ? Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2])
    : piece.r * Math.abs(piece.phi);
}

function pathLength(pieces) {
  let mm = 0;
  for (const piece of pieces) mm += pieceLength(piece);
  return mm;
}

export function reversePath(pieces) {
  const path = [];
  for (let i = pieces.length - 1; i >= 0; i--) {
    const {a, b, n, u, r, phi} = pieces[i];
    if (r === undefined) {
      path.push(straight(b, a));
    } else {
      const s = turnSin(phi), c = turnCos(phi);
      path.push({a: b, b: a, n: shifted(scale(n, c), u, -s),
        u: shifted(scale(u, -c), n, -s), r, phi});
    }
  }
  return path;
}

function withBend(start, end, u, n, radius, phi, before) {
  const arc = makeArc(shifted(start, u, before), u, n, radius, phi);
  return [straight(start, arc.a), arc, straight(arc.b, end)];
}

function withBridge(start, end, u, n, radius, phi, before, bridge, returning = false) {
  const s = turnSin(phi), c = turnCos(phi);
  const middle = shifted(scale(u, c), n, s);
  const inward = shifted(scale(u, returning ? -s : s), n, returning ? c : -c);
  const first = makeArc(shifted(start, u, before), u, n, radius, phi);
  const last = makeArc(shifted(first.b, middle, bridge), middle, inward, radius, phi);
  return [straight(start, first.a), first, straight(first.b, last.a), last, straight(last.b, end)];
}

// Fill an offset between paths traveling in the same direction. The bridge
// between the two opposite bends has the tangent of the first bend's exit.
function* lateralPaths(start, end, u, n, width, along, radius, maxTurn, preferWide) {
  const head = Math.max(END, start.relief), tail = Math.max(END, end.relief);
  const room = along - head - tail;
  if (room <= 0 || maxTurn <= EPS) return;
  const limit = Math.min(maxTurn, QUARTER), minBridge = SHORT + EPS;
  // Solve width = 2R(1-cos(phi)) + minBridge*sin(phi) for the largest bend.
  const bendLimit = width >= 2 * radius * versine(limit) + minBridge * turnSin(limit)
    ? limit
    : 2 * Math.atan(width / (minBridge + Math.sqrt(minBridge ** 2 + width * (4 * radius - width))));
  if (bendLimit <= EPS) return;
  // With t=tan(phi/2), the forward run is width/(2t) + (2R-width/2)*t.
  const run = phi => width * turnCos(phi) / turnSin(phi) + 2 * radius * Math.tan(phi / 2);
  if (run(bendLimit) > room + EPS) return;
  const minBend = 2 * Math.atan(width / (room + Math.sqrt(Math.max(0, room ** 2 - width * (4 * radius - width)))));
  const angles = [.99 * bendLimit, .89 * bendLimit, .70 * bendLimit, .50 * bendLimit,
    bendLimit, (minBend + bendLimit) / 2, minBend];
  if (!preferWide) angles.sort((a, b) => a - b);
  let lastAngle = 0;
  for (const phi of angles) {
    if (phi <= EPS || phi < minBend - EPS || phi > bendLimit || Math.abs(phi - lastAngle) <= EPS) continue;
    const bridge = (width - 2 * radius * versine(phi)) / turnSin(phi);
    const surplus = room - run(phi);
    if (bridge < SHORT || surplus < -EPS) continue;
    lastAngle = phi;
    if (surplus <= EPS) {
      yield withBridge(start.at, end.at, u, n, radius, phi, head, bridge);
    } else {
      for (const split of [.5, .05, .95]) {
        yield withBridge(start.at, end.at, u, n, radius, phi, head + split * surplus, bridge);
      }
    }
  }
}

function* directCandidates(start, end, radius, maxTurn, preferWide = false) {
  const u = start.axis, v = scale(end.axis, -1);
  const gap = sub(end.at, start.at);
  const cosine = dot(u, v), normal = cross(u, v), sine = norm(normal);
  if (sine <= EPS) {
    const along = dot(gap, u), lateral = shifted(gap, u, -along), width = norm(lateral);
    if (cosine > 0) {
      if (width <= EPS && pointsAlong(gap, u) && pointsAlong(gap, v)) {
        if (along + EPS >= start.relief + end.relief) yield [straight(start.at, end.at)];
      } else if (width > 0) {
        yield* lateralPaths(start, end, u, scale(lateral, 1 / width), width, along, radius, maxTurn, preferWide);
      }
    } else if (maxTurn >= QUARTER && width >= 2 * radius + SHORT) {
      const side = scale(lateral, 1 / width);
      const head = Math.max(END, start.relief, along + Math.max(END, end.relief));
      for (const extra of [SHORT, .25 * radius, .5 * radius, .75 * radius, radius, 1.5 * radius]) {
        yield withBridge(start.at, end.at, u, side, radius, QUARTER, head + extra, width - 2 * radius, true);
      }
    }
    return;
  }
  const phi = Math.atan2(sine, cosine);
  if (phi > maxTurn || Math.abs(dot(gap, normal)) > EPS * sine) return;
  const n = normalized(cross(normal, u));
  const after = (dot(gap, n) - radius * versine(phi)) / sine;
  const before = dot(gap, u) - radius * turnSin(phi) - after * cosine;
  if (before + EPS >= Math.max(END, start.relief) && after + EPS >= Math.max(END, end.relief)) {
    const path = withBend(start.at, end.at, u, n, radius, phi, before);
    if (pointsAlong(sub(end.at, path[1].b), v)) yield path;
  }
}

// Both terminal axes point outward; travel arrives opposite end.axis.
export function directPaths(start, end, radius, maxTurn = QUARTER) {
  return [...directCandidates({...start, axis: normalized(start.axis)},
    {...end, axis: normalized(end.axis)}, radius, maxTurn)];
}

export function filletPoints(points,start,end,radius,maxTurn){
  const kept=[];
  for(const p of points){
    if(kept.length&&norm(sub(p,kept.at(-1)))<EPS)continue;
    if(kept.length>1){
      const a=sub(kept.at(-1),kept.at(-2)),b=sub(p,kept.at(-1));
      if(norm(cross(a,b))<EPS&&dot(a,b)>0)kept.pop();
    }
    kept.push(p);
  }
  if(kept.length<2)return null;
  const lanes=kept.slice(1).map((p,j)=>{const d=sub(p,kept[j]),n=norm(d);return [scale(d,1/n),n];});
  if(norm(sub(lanes[0][0],start.axis))>EPS||norm(add(lanes.at(-1)[0],end.axis))>EPS)return null;
  if(lanes.length===1)return lanes[0][1]>=start.relief+end.relief?[straight(start.at,end.at)]:null;
  const bends=[];let previous=start.relief;
  for(let i=0;i<lanes.length-1;i++){
    const [u,len]=lanes[i],v=lanes[i+1][0],n=cross(u,v),angle=Math.atan2(norm(n),dot(u,v));
    if(angle<=EPS||angle>maxTurn+EPS)return null;
    const trim=radius*Math.tan(angle/2);
    if(len<previous+trim+SHORT)return null;
    bends.push([u,normalized(cross(n,u)),trim,angle]);previous=trim;
  }
  if(lanes.at(-1)[1]<previous+end.relief+SHORT)return null;
  let at=kept[0];const path=[];
  for(let i=0;i<bends.length;i++){
    const [u,n,t,phi]=bends[i],a=shifted(kept[i+1],u,-t),arc=makeArc(a,u,n,radius,phi);
    path.push(straight(at,a),arc);at=arc.b;
  }
  path.push(straight(at,kept.at(-1)));return path;
}

const ORDERS=[[0,1,2],[0,2,1],[1,0,2],[1,2,0],[2,0,1],[2,1,0]];

export function* connectionTemplates(start,end,radius,maxTurn,levels=[]){
  const a=start.at,b=end.at,mid=shifted(a,sub(b,a),.5);
  const runs=[SHORT,3,6,12,18,30,42],distance=norm(sub(b,a)),scales=[];
  for(const i of runs)for(const j of runs)scales.push([i,j]);
  scales.sort((x,y)=>x[0]+x[1]-y[0]-y[1]);
  if(distance>4*radius)scales.push([distance*.25,0.01],[0.01,distance*.25],[distance*.25,distance*.25]);
  const seen=new Set();
  function* emit(pts){
    const path=filletPoints(pts,start,end,radius,maxTurn);
    if(!path)return;
    const key=pts.map(p=>p.join(',')).join(';');
    if(!seen.has(key)){seen.add(key);yield path;}
  }
  for(const [x,y] of scales) {
    const p=shifted(a,start.axis,start.relief+radius+x),q=shifted(b,end.axis,end.relief+radius+y);
    yield* emit([a,p,q,b]);
    for(const order of ORDERS){
      const v=p.slice(),pts=[a,p];
      for(const k of order)if(Math.abs(v[k]-q[k])>EPS){v[k]=q[k];pts.push(v.slice());}
      yield* emit([...pts,b]);
    }
  }
  const backs=[SHORT,6,15];
  for(const q of levels){
    if(Math.abs(q-mid[2])<EPS)continue;
    for(const x of backs)for(const y of backs){
      const p=shifted(a,start.axis,start.relief+radius+x),r=shifted(b,end.axis,end.relief+radius+y);
      const f=[p[0],p[1],q],g=[r[0],r[1],q];
      yield* emit([a,p,f,g,r,b]);
      for(const v of [[f[0],g[1],q],[g[0],f[1],q]])yield* emit([a,p,f,v,g,r,b]);
      for(const k of [.25,.5,.75]){
        const h=[(1-k)*p[0]+k*r[0],(1-k)*p[1]+k*r[1],q];
        yield* emit([a,p,h,r,b]);
      }
    }
  }
}

function offPlaneElbow(u,v,normal,r,pitch,limit){
  const middle=normalized(add(add(u,v),normal)),angle=Math.acos(dot(u,middle));
  if(angle>limit)return null;
  const n1=normalized(shifted(middle,u,-dot(u,middle)));
  const n2=normalized(shifted(v,middle,-dot(v,middle)));
  const first=makeArc(ZERO,u,n1,r,angle);
  const second=makeArc(first.b,middle,n2,r,angle);
  const transverse=dot(second.b,normal);
  const bridge=(Math.ceil((transverse-EPS)/pitch)*pitch-transverse)/dot(middle,normal);
  const b=shifted(second.b,middle,bridge);
  const before=Math.max(0,Math.ceil((dot(b,u)-EPS)/pitch)*pitch-dot(b,u));
  const after=Math.max(0,Math.ceil((dot(b,v)-EPS)/pitch)*pitch-dot(b,v));
  const at=scale(u,before),a0=makeArc(at,u,n1,r,angle);
  const a1=makeArc(shifted(a0.b,middle,bridge),middle,n2,r,angle);
  const path=[];
  if(before>EPS)path.push(straight(ZERO,at));
  path.push(a0);
  if(bridge>EPS)path.push(straight(a0.b,a1.a));
  path.push(a1);
  if(after>EPS)path.push(straight(a1.b,shifted(a1.b,v,after)));
  return path;
}

function rotatePieces(pieces,rotate){
  const out=[];let a=ZERO;
  for(const p of pieces){
    const b=rotate(p.b);
    out.push(p.r===undefined?straight(a,b):{a,b,u:rotate(p.u),n:rotate(p.n),r:p.r,phi:p.phi});
    a=b;
  }
  return out;
}

export function motions(r, pitch, maxTurn = QUARTER, compact = false) {
  // Mixed stock/extension searches can share one pitch. Fit the exact
  // bend into its axial cells with tangent straight spacers, not a wider bend.
  const pad = Math.max(0, Math.ceil((r - EPS) / pitch) * pitch - r);
  let jog,diagonal;
  for(let cells=2;cells<=7&&(!jog||compact&&!diagonal);cells++){
    const start={at:ZERO,axis:directions[0],relief:0},end={at:[cells*pitch,pitch,0],axis:directions[3],relief:0};
    if(!jog)jog=directCandidates(start,end,r,maxTurn,true).next().value;
    if(compact&&!diagonal){
      end.at[2]=pitch;
      diagonal=directCandidates(start,end,r,maxTurn,true).next().value;
    }
  }
  const transitions = [];
  function motion(from, to, pieces) {
    const delta = pieces[pieces.length - 1].b.map(x => Math.round(x / pitch) || 0);
    transitions.push({from, to, delta, pieces, mm: pathLength(pieces)});
  }
  for (let h = 0; h < directions.length; h++) {
    const axis = directions[h];
    motion(h, h, [straight(ZERO, scale(axis, pitch))]);
    for (let j = 0; j < directions.length; j++) {
      const side = directions[j];
      if (dot(axis, side) !== 0) continue;
      if (maxTurn >= QUARTER) {
        const at=pad>EPS?scale(axis,pad):ZERO;
        const arc = makeArc(at, axis, side, r, QUARTER);
        const after=straight(arc.b, shifted(arc.b, side, pitch+pad));
        motion(h, j, pad>EPS?[straight(ZERO,at),arc,after]:[arc,after]);
        // A compact quarter turn must also be possible next to a wall.
        if(compact)motion(h, j, pad>EPS?[straight(ZERO,at),arc,straight(arc.b,shifted(arc.b,side,pad))]:[arc]);
      }
      if(jog)motion(h,h,rotatePieces(jog,([x,y])=>shifted(scale(axis,x),side,y)));
      if(compact){
        const n=cross(axis,side);
        for(const sign of [1,-1]){
          const path=offPlaneElbow(axis,side,scale(n,sign),r,pitch,maxTurn);
          if(path)motion(h,j,path);
        }
      }
    }
    if(diagonal)for(const l of [1,-1])for(const m of [1,-1]){
      const u=directions[(h%3+1)%3],v=directions[(h%3+2)%3];
      motion(h,h,rotatePieces(diagonal,([x,y,z])=>shifted(shifted(scale(axis,x),u,l*y),v,m*z)));
    }
  }
  return transitions;
}

function corner(port, out, radius, run) {
  const u = port.axis, c = dot(u, out), normal = cross(u, out);
  const angle = Math.atan2(norm(normal), c);
  if (!(angle > EPS && angle <= QUARTER)) return null;
  const bend = makeArc(shifted(port.at, u, port.relief + run), u,
    normalized(cross(normal, u)), radius, angle);
  return {pieces: [straight(port.at, bend.a), bend], tip: {at: bend.b, axis: out, relief: SHORT}};
}

const LANES = [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]];
const BENT_DEPTHS = [SHORT, 4, 9, 16, 25, 36];
const SPLIT_DEPTHS = [SHORT, 5, 12, 22, 34];
const MAX_LAUNCHES = 40;

export function launches(port,grid,radius,clear,reverse=false,wide=false,price=null,finiteStock=false,compound=false){
  const start = {...port, axis: normalized(port.axis)};
  const found = new Map(),targets = new Map(),alignedDepths=[SHORT,grid.pitch/2,8,14,22,32,42,56];
  if(wide)alignedDepths.push(72,88);
  const lanes=wide?[...LANES,[1,1],[1,-1],[-1,1],[-1,-1],[2,0],[-2,0],[0,2],[0,-2]]:LANES;
  const budget=wide?64:MAX_LAUNCHES;
  const orient=pieces=>reverse?reversePath(pieces):pieces;
  const dominates=(records,mm,cost)=>records?.some(({row})=>row.cost<=cost+EPS&&(!finiteStock||row.mm<=mm+EPS));

  function lands(h, tip, prefix, depths) {
    if (prefix.length && !clear(orient(prefix))) return;
    const heading = reverse ? opposite(h) : h;
    const axis = directions[h], endAxis = directions[opposite(h)];
    const along = h % 3, orth1 = (along + 1) % 3, orth2 = (along + 2) % 3;
    const prefixMm = pathLength(prefix), seen = new Set();
    for (const ahead of depths) {
      const center = grid.snap(shifted(tip.at, axis, tip.relief + ahead));
      for (const [x, y] of lanes) {
        const index = [...center];
        index[orth1] += x;
        index[orth2] += y;
        const id = grid.key(heading, index);
        if (id < 0 || seen.has(id)) continue;
        seen.add(id);
        let target = targets.get(id);
        if (!target) {
          targets.set(id, target = {at: grid.where(index), axis: endAxis, relief: 0});
        }
        if ((target.at[along] - tip.at[along]) * axis[along] + EPS < tip.relief) continue;
        let best=found.get(id);
        const lower=prefixMm+norm(sub(target.at,tip.at));
        if(price?dominates(best,lower,lower):best&&best[0].row.mm<=lower+EPS)continue;
        for(const tail of directCandidates(tip,target,radius,QUARTER)){
          const mm=prefixMm+pathLength(tail);
          if(price?dominates(best,mm,mm):best&&mm+EPS>=best[0].row.mm)continue;
          const pieces=orient(prefix.length?[...prefix,...tail]:tail);
          if(!clear(pieces))continue;
          const cost=price?mm+price(pieces):mm;
          if(!Number.isFinite(cost)||price&&dominates(best,mm,cost))continue;
          const band=ahead<15?0:ahead<32?1:2,launch={row:{id,mm,cost,pieces},h,band};
          if(price&&finiteStock){
            best=(best??[]).filter(({row})=>!(cost<=row.cost+EPS&&mm<=row.mm+EPS));
            best.push(launch);
          }else best=[launch];
          found.set(id,best);
          // Unpriced S cases are generated in order of physical length.
          if(!price)break;
        }
      }
    }
  }

  for (let h = 0; h < directions.length; h++) {
    const axis = directions[h], facing = dot(start.axis, axis);
    if (facing < 0) continue;
    if (norm(cross(start.axis, axis)) <= EPS) {
      lands(h, start, [], alignedDepths);
      continue;
    }
    for (const run of wide?[SHORT,2,6,12,22,34,48,62]:[SHORT,2,6,12,22,34]) {
      const bend = corner(start, axis, radius, run);
      if (bend) lands(h, bend.tip, bend.pieces, BENT_DEPTHS);
    }
  }

  // A compound launch can climb or slide out of a terminal pocket where a
  // single planar bend is blocked, while retaining the same axial landing.
  if(compound||found.size<(wide?12:4)){
    for (let h = 0; h < directions.length; h++) {
      const axis = directions[h], span = cross(start.axis, axis);
      const size = norm(span);
      if (size <= EPS || dot(start.axis, axis) < -.5) continue;
      const normal = scale(span, 1 / size), shoulder = add(start.axis, axis);
      for (const roll of [.6, -.6, 1.25, -1.25, 0]) {
        const middle = normalized(shifted(shoulder, normal, roll));
        for (const run of [SHORT, 4, 10]) {
          const first = corner(start, middle, radius, run);
          if (!first || !clear(orient(first.pieces))) continue;
          for (const bridge of [SHORT, 5]) {
            const second = corner(first.tip, axis, radius, bridge);
            if (second) lands(h, second.tip, [...first.pieces, ...second.pieces], SPLIT_DEPTHS);
          }
        }
        if (!compound&&found.size>=16)break;
      }
    }
  }

  if(compound){
    // The throat may require a shallow sideways shoulder before any
    // elevation change. Sample distinct first-bend planes, then attach the
    // last arc to every reachable grid heading.
    for(const offset of directions){
      if(Math.abs(dot(start.axis,offset))>EPS)continue;
      for(const slope of [.41421356,.57735027,1]){
        const middle=normalized(shifted(start.axis,offset,slope));
        for(const run of [SHORT,4,10,18]){
          const first=corner(start,middle,radius,run);
          if(!first||!clear(orient(first.pieces)))continue;
          for(const [h,axis] of directions.entries()){
            if(dot(axis,middle)<-EPS)continue;
            for(const bridge of [SHORT,6,16,30]){
              const second=corner(first.tip,axis,radius,bridge);
              if(second)lands(h,second.tip,[...first.pieces,...second.pieces],SPLIT_DEPTHS);
            }
          }
        }
      }
    }
  }

  const byCost=(a,b)=>a.cost-b.cost||a.mm-b.mm||a.id-b.id;
  const ranked=[...found.values()].flat().sort((a,b)=>byCost(a.row,b.row));
  if(price)return ranked.map(hit=>hit.row);
  if (ranked.length <= budget) return ranked.map(hit => hit.row);
  const groups = Array.from({length: directions.length * 3}, () => []);
  for (const {row, h, band} of ranked) groups[band * directions.length + h].push(row);
  const selected = [];
  for (let rank = 0; selected.length < budget; rank++) {
    for (const group of groups) {
      if (rank < group.length) selected.push(group[rank]);
      if (selected.length === budget) break;
    }
  }
  return selected.sort(byCost);
}
