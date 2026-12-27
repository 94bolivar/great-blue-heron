const matches=(variant,w)=>variant.picks.every(([s,o])=>w.assign[s]===o)&&
  (!variant.branches||Object.entries(variant.branches).every(([id,a])=>a.every((x,i)=>x===w.p.branches[id]?.[i])));

export function jointFanTrials(solver,result){
  const {w,field}=solver,bank=w.leads;
  if(!bank)return [];
  const used=w.leadVariants,previous=used.slice(),choices=[];
  const hits=new Float64Array(result.rows.length);
  for(const {a,b,overlap} of result.pairList){hits[a]+=8+Math.sqrt(overlap);hits[b]+=8+Math.sqrt(overlap);}
  for(const [j,row] of result.rows.entries())if(!row.found)hits[j]+=64;
  try{
    for(const [family,f] of bank.families.entries()){
      for(const [ordinal,v] of f.variants.entries()){
        if(ordinal===previous[family]||!matches(v,w))continue;
        used[family]=ordinal;
        bank.evaluate();
        if(!bank.usable[family])continue;
        const wires=[...new Set([...v.launches.keys()].map(s=>s>>1))];
        if(!wires.length)continue;
        const pressure=wires.reduce((total,j)=>total+hits[j],0);
        const preferred=f.owner===field.fanFirst;
        if(preferred||pressure>0)choices.push({family,ordinal,wires,pressure,size:v.size,preferred});
      }
      used[family]=previous[family];
    }
  }finally{used.set(previous);field.clear.sync();}
  const ordered=[],groups=new Map();
  choices.sort((a,b)=>b.preferred-a.preferred||b.pressure-a.pressure||a.size-b.size||a.ordinal-b.ordinal);
  for(const choice of choices){
    if(choice.preferred){ordered.push(choice);continue;}
    let group=groups.get(choice.family);if(!group)groups.set(choice.family,group=[]);
    group.push(choice);
  }
  for(let i=0;ordered.length<choices.length;i++)for(const q of groups.values())if(i<q.length)ordered.push(q[i]);
  return ordered;
}

export function selectJointFan(solver,family,ordinal){
  const {w,field}=solver,bank=w.leads,v=bank?.families[family]?.variants[ordinal];
  if(!v||!matches(v,w))return null;
  const old=w.leadVariants[family];w.leadVariants[family]=ordinal;field.clear.sync();
  const undo=()=>{w.leadVariants[family]=old;field.clear.sync();};
  if(!bank.usable[family]){undo();return null;}
  return undo;
}
