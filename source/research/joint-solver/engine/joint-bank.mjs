const EPS=1e-8;
const better=(a,b)=>a.pairs<b.pairs||a.pairs===b.pairs&&(a.overlap<b.overlap-EPS||
  Math.abs(a.overlap-b.overlap)<=EPS&&a.length<b.length-EPS);

function exactBank(groups,weights,budget){
  const n=groups.length,domains=new Uint32Array(n*(n+1)),root=domains.subarray(0,n);
  const exclude=new Uint32Array(weights.stride*n),ids=groups.map(g=>g.map(q=>q.id));
  const count=x=>{
    let n=0;for(;x;x&=x-1)n++;
    return n;
  };
  const bit=x=>31-Math.clz32(x);
  const queue=new Int16Array(n);
  for(const [j,g] of ids.entries()){
    root[j]=(1<<g.length)-1;
    for(const id of g)for(const [k,h] of ids.entries())if(k!==j){
      let mask=0;
      for(const [i,other] of h.entries())if(weights.data[id*weights.stride+other]>0)mask|=1<<i;
      exclude[id*n+k]=mask;
    }
  }
  function propagate(level,head,end){
    while(head<end){
      const j=queue[head++],id=ids[j][bit(domains[level+j])],offset=id*n;
      for(let k=0;k<n;k++){
        const slot=level+k,old=domains[slot],next=old&~exclude[offset+k];
        if(next===old)continue;
        if(!next)return false;
        domains[slot]=next;
        if(!(next&(next-1)))queue[end++]=k;
      }
    }
    return true;
  }
  let units=0;
  for(const [j,d] of root.entries())if(!(d&(d-1)))queue[units++]=j;
  if(!propagate(0,0,units))return {rows:null,steps:0};
  let steps=0;
  function walk(level){
    if(steps++>=budget)return null;
    let j=-1,size=Infinity;
    for(let k=0;k<n;k++){
      const d=domains[level+k];
      if(d&(d-1)){
        const options=count(d);
        if(options<size){size=options;j=k;}
      }
    }
    if(j<0)return groups.map((g,k)=>g[bit(domains[level+k])].row);
    for(let choices=domains[level+j];choices&&steps<budget;choices&=choices-1){
      const next=level+n;domains.copyWithin(next,level,next);
      domains[next+j]=choices&-choices;queue[0]=j;
      if(propagate(next,0,1)){
        const result=walk(next);if(result)return result;
      }
    }
    return null;
  }
  const rows=walk(0);
  return {rows,steps};
}

// Each conductor keeps its actual placement and selected gland variant. A
// search move changes only the geometry ordinal in that conductor's bank.
export function minimizeBank(groups,weights,seed,budget){
  const exact=exactBank(groups,weights,Math.floor(budget*.35));
  if(exact.rows)return exact;
  budget-=exact.steps;
  const n=groups.length,stride=weights.stride,data=weights.data;
  const initial=groups.map(g=>g[0]),selection=initial.slice(),local=selection.map(()=>0);
  const affected=new Int32Array(n),counts=new Int16Array(n),last=new Int32Array(n);
  let bestRows=selection.slice(),state=seed>>>0,steps=0;
  const rng=()=>{state=(Math.imul(state,1664525)+1013904223)>>>0;return state/4294967296;};
  const weight=(a,b)=>data[a.id*stride+b.id];
  const cost=(q,j,base=null)=>{
    let c=0,d=0;
    for(let k=0;k<n;k++)if(k!==j){
      const w=weight(q,selection[k]);if(w>0){c++;d+=w;}
      if(base){const v=weight(base,selection[k]);if(v>0){c--;d-=v;}}
    }
    return {pairs:c,overlap:d,length:q.cost-(base?.cost??0)};
  };
  const measure=()=>{
    counts.fill(0);
    let pairs=0,overlap=0,length=0;
    for(let j=0;j<n;j++){
      length+=selection[j].cost;
      for(let k=0;k<j;k++){
        const w=weight(selection[j],selection[k]);
        if(w>0){pairs++;overlap+=w;counts[j]++;counts[k]++;}
      }
    }
    return {pairs,overlap,length};
  };
  let current=measure(),best=current,lastBest=0;
  for(;steps<budget&&best.pairs;steps++){
    let length=0;
    for(let j=0;j<n;j++)if(counts[j]&&groups[j].length>1)affected[length++]=j;
    if(!length)break;
    if(steps-lastBest>Math.max(100,n*9)){
      for(let j=0;j<n;j++){
        const g=groups[j],winner=bestRows[j];
        selection[j]=g.length>1&&rng()<.17?g[Math.floor(rng()*g.length)]:winner;
        local[j]=g.indexOf(selection[j]);
      }
      current=measure();last.fill(0);lastBest=steps;
      continue;
    }
    let j=affected[Math.floor(rng()*length)];
    for(let k=0;k<2;k++){
      const x=affected[Math.floor(rng()*length)];
      if(counts[x]>counts[j]+(last[x]>last[j]?1:0))j=x;
    }
    const old=selection[j],g=groups[j],start=Math.floor(rng()*g.length);
    let chosen=-1,score=null;
    for(let c=0;c<g.length;c++){
      const k=(start+c)%g.length;if(k===local[j])continue;
      const q=cost(g[k],j,old),next={pairs:current.pairs+q.pairs,overlap:current.overlap+q.overlap,length:current.length+q.length};
      if(last[j]===g[k].id+1&&!better(next,best)&&rng()<.75)continue;
      if(!score||better(next,score)){chosen=k;score=next;}
    }
    if(chosen<0||!better(score,current)&&score.pairs>current.pairs+1&&rng()<.96)continue;
    const next=g[chosen];
    for(let k=0;k<n;k++)if(k!==j){
      const delta=Number(weight(next,selection[k])>0)-Number(weight(old,selection[k])>0);
      counts[k]+=delta;counts[j]+=delta;
    }
    last[j]=old.id+1;selection[j]=next;local[j]=chosen;current=score;
    if(better(current,best)){best=current;bestRows=selection.slice();lastBest=steps;}
  }
  return {rows:bestRows.map(q=>q.row),steps:steps+exact.steps};
}
