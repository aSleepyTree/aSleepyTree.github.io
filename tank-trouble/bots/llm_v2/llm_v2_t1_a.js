const PI = Math.PI, TAU = 2 * PI, H = 1 / 30, N = 21, FAR = 1e6;
const clamp = (v, l, h) => Math.max(l, Math.min(h, v));
const wrap = a => a - TAU * Math.floor((a + PI) / TAU);
const approach = (a, b, d) => a + clamp(b - a, -d, d);
const sq = a => a * a;

function arena(m) {
  const C = m.cols, R = m.rows, S = m.cellSize, W = C*S, Y = R*S;
  const t = m.wallThickness || 5, g = Array.from({length:C*R}, () => []);
  const ci = x => clamp(Math.floor(x/S),0,C-1);
  const ri = y => clamp(Math.floor(y/S),0,R-1);
  const cell = (x,y) => ci(x)+C*ri(y);
  const seen = new Set();
  function rect(l,u,r,b) {
    if (!Number.isFinite(l+u+r+b)) return;
    const key = [l,u,r,b].join(',');
    if (seen.has(key)) return;
    seen.add(key);
    const w = [l,u,r,b];
    for(let j=ri(u-20);j<=ri(b+20);j++)
      for(let i=ci(l-20);i<=ci(r+20);i++) g[i+j*C].push(w);
  }
  function line(x,y,X,Y) {
    rect(Math.min(x,X)-t/2,Math.min(y,Y)-t/2,
         Math.max(x,X)+t/2,Math.max(y,Y)+t/2);
  }
  for(const w of (Array.isArray(m.walls)?m.walls:[])) {
    if(!w) continue;
    if(Number.isFinite(w.x1)) line(w.x1,w.y1,w.x2,w.y2);
    else if(w.from && w.to) line(w.from.x,w.from.y,w.to.x,w.to.y);
    else if(w.a && w.b) line(w.a.x,w.a.y,w.b.x,w.b.y);
    else if(Array.isArray(w)) line(...w);
    else if(Number.isFinite(w.minX)) rect(w.minX,w.minY,w.maxX,w.maxY);
    else rect(w.x,w.y,w.x+(w.width??w.w),w.y+(w.height??w.h));
  }
  if(!seen.size && m.cells) for(let j=0;j<R;j++) for(let i=0;i<C;i++) {
    const row=m.cells[j], v=Array.isArray(row)?row[i]:m.cells[j*C+i];
    const w=v?.walls??v;
    if(!w) continue;
    const x=i*S,y=j*S;
    if(w.top||w.north||w.n) line(x,y,x+S,y);
    if(w.bottom||w.south||w.s) line(x,y+S,x+S,y+S);
    if(w.left||w.west||w.w) line(x,y,x,y+S);
    if(w.right||w.east||w.e) line(x+S,y,x+S,y+S);
  }
  line(0,0,W,0); line(0,Y,W,Y); line(0,0,0,Y); line(W,0,W,Y);

  function blocked(x,y,r) {
    const a=g[cell(x,y)];
    for(let k=0;k<a.length;k++){
      const w=a[k], dx=Math.max(w[0]-x,0,x-w[2]), dy=Math.max(w[1]-y,0,y-w[3]);
      if(dx*dx+dy*dy<r*r) return true;
    }
    return false;
  }

  // Grid traversal with expanded-AABB bullet contacts.
  function ray(x,y,dx,dy,len,r,out) {
    let i=ci(x),j=ri(y), best=len,n=0;
    const ix=Math.abs(dx)>1e-9?1/dx:0, iy=Math.abs(dy)>1e-9?1/dy:0;
    let tx=ix?((i+(dx>0))*S-x)*ix:FAR, ty=iy?((j+(dy>0))*S-y)*iy:FAR;
    while(i>=0&&i<C&&j>=0&&j<R){
      const a=g[i+j*C];
      for(let k=0;k<a.length;k++){
        const w=a[k], l=w[0]-r,u=w[1]-r,h=w[2]+r,b=w[3]+r;
        if((!ix&&(x<l||x>h))||(!iy&&(y<u||y>b))) continue;
        const ax=ix?((dx>0?l:h)-x)*ix:-FAR, bx=ix?((dx>0?h:l)-x)*ix:FAR;
        const ay=iy?((dy>0?u:b)-y)*iy:-FAR, by=iy?((dy>0?b:u)-y)*iy:FAR;
        const d=Math.max(ax,ay);
        if(d>=-1e-6 && d<=best && d<=Math.min(bx,by)){
          best=Math.max(0,d); n=Math.abs(ax-ay)<1e-6?3:ax>ay?1:2;
        }
      }
      if(best<=Math.min(tx,ty)) break;
      if(tx<ty){i+=dx>0?1:-1;tx+=S*Math.abs(ix);}
      else {j+=dy>0?1:-1;ty+=S*Math.abs(iy);}
    }
    out[0]=best;out[1]=n;
  }
  const adj=g.map(()=>[]);
  for(let k=0;k<g.length;k++){
    const i=k%C,j=(k/C)|0,x=(i+.5)*S,y=(j+.5)*S;
    for(const [a,b] of [[1,0],[0,1]]) if(i+a<C&&j+b<R&&!blocked(x+a*S/2,y+b*S/2,13)){
      const z=k+a+b*C;adj[k].push(z);adj[z].push(k);
    }
  }
  return {cell,blocked,ray,adj,C,S};
}

export default {
  id:'llm_v2_t1_a', name:'LLM Bot (llm_v2_t1_a)', author:'model',
  create(){
    let map,last=-1,goal=-1,next,aim=0,serial=0,oldV=0,oldO=0,acc=0,spin=0;
    const hit=[0,0], threats=[], paths=[], enemy=[];
    function move(p,th,tu,h){
      const target=th>0?145:th<0?-100:0;
      p.v=approach(p.v,target,(p.v*target<=0||Math.abs(target)<Math.abs(p.v)?540:450)*h);
      p.o=approach(p.o,tu*3.4,24*h);p.a+=p.o*h;
      const x=p.x+p.v*h*Math.cos(p.a),y=p.y+p.v*h*Math.sin(p.a);
      if(!map.blocked(x,y,13)){p.x=x;p.y=y;return 0;}
      if(!map.blocked(x,p.y,13))p.x=x;
      else if(!map.blocked(p.x,y,13))p.y=y;
      p.v*=.45;return 1;
    }
    function trace(x,y,dx,dy,speed,life,r,safe,out){
      out.length=0;
      let time=0;
      for(let k=0;k<48&&time<life-.00001;k++){
        map.ray(x,y,dx,dy,(life-time)*speed,r,hit);
        const end=time+hit[0]/speed;
        if(end>=safe)out.push(x,y,dx*speed,dy*speed,time,end,Math.max(time,safe));
        x+=dx*hit[0];y+=dy*hit[0];time=end;
        if(!hit[1])break;
        if(hit[1]&1)dx=-dx;if(hit[1]&2)dy=-dy;
        x+=dx*.002;y+=dy*.002;safe=0;
      }
    }
    // Exact minimum relative distance on the common time interval.
    function gap(s,k,x,y,vx,vy,t,end){
      const lo=Math.max(t,s[k+6]),hi=Math.min(end,s[k+5]);
      if(lo>hi)return FAR;
      const u=s[k+2]-vx,v=s[k+3]-vy;
      const a=s[k]+s[k+2]*(lo-s[k+4])-x-vx*(lo-t);
      const b=s[k+1]+s[k+3]*(lo-s[k+4])-y-vy*(lo-t);
      const d=clamp(-(a*u+b*v)/(u*u+v*v+1e-9),0,hi-lo);
      return sq(a+u*d)+sq(b+v*d);
    }
    const shot=[],probe=[],pool=[];
    return {decide(state){
      const s=state.self,e=state.enemy;
      if(!map||state.tick<=last){
        map=arena(state.maze);goal=-1;aim=s.angle;serial=0;oldV=e.speed;oldO=e.omega;acc=spin=0;
      }
      last=state.tick;
      const dt=state.dt||1/60;
      acc=.72*acc+.28*clamp((e.speed-oldV)/dt,-540,450);
      spin=.72*spin+.28*clamp((e.omega-oldO)/dt,-24,24);
      oldV=e.speed;oldO=e.omega;
      const seed=q=>({x:q.x,y:q.y,a:q.angle,v:q.speed||0,o:q.omega||0});
      for(let m=0;m<3;m++){
        const a=enemy[m]??=new Float64Array(52),p=seed(e);
        a[0]=p.x;a[1]=p.y;
        for(let j=1;j<=25;j++){
          const v=m===1?0:clamp(e.speed+acc*Math.min(j*.05,.32),-100,145);
          const o=m===2?0:clamp(e.omega+spin*Math.min(j*.05,.18),-3.4,3.4);
          p.v=approach(p.v,v,(m===1?540:450)*.05);p.a+=approach(p.o,o,1.2)*.05;p.o=approach(p.o,o,1.2);
          const x=p.x+.05*p.v*Math.cos(p.a),y=p.y+.05*p.v*Math.sin(p.a);
          if(!map.blocked(x,y,13)){p.x=x;p.y=y;}else p.v=0;
          a[2*j]=p.x;a[2*j+1]=p.y;
        }
      }
      function test(a,out,full){
        const dx=Math.cos(a),dy=Math.sin(a),x=s.x+18*dx,y=s.y+18*dy;
        map.ray(s.x,s.y,dx,dy,18,3.5,hit);
        if(hit[1]||map.blocked(x,y,3.5)){out.length=0;return -100;}
        trace(x,y,dx,dy,380,full?4.2:1.25,3.5,.12,out);
        let score=0;
        for(let m=0;m<3;m++){
          const p=enemy[m];let best=0;
          for(let k=0;k<out.length&&k<21;k+=7){
            const lo=Math.floor(out[k+4]*20),hi=Math.min(25,Math.ceil(out[k+5]*20));
            const safe=out[k+6];out[k+6]=out[k+4];
            for(let j=lo;j<hi;j++){
              const i=2*j,d=gap(out,k,p[i],p[i+1],20*(p[i+2]-p[i]),20*(p[i+3]-p[i+1]),j*.05,(j+1)*.05);
              best=Math.max(best,(1-j*.014)/(1+d/240));
            }
            out[k+6]=safe;
          }
          score+=best*(m===0?.52:m===1?(serial%2?.33:.2):(serial%2?.15:.28));
        }
        return score;
      }
      const dist=Math.hypot(e.x-s.x,e.y-s.y),j=2*clamp(Math.round(dist/19),1,25);
      const lead=Math.atan2(enemy[0][j+1]-s.y,enemy[0][j]-s.x);
      let best=-Infinity,ang=lead;
      for(let i=0;i<12;i++){
        const a=i===0?aim:i===1?lead:i===2?s.angle:i<6?aim+[0,0,0,-.038,.038,(serial%2?1:-1)*.09][i]:
          lead+TAU*((state.tick*6+i)*.61803398875%1);
        const q=test(a,probe,false)-.022*Math.abs(wrap(a-s.angle));
        if(q>best){best=q;ang=a;}
      }
      aim=ang;
      const can=e.alive!==false&&(s.canShoot??(s.shootCooldown<=0&&s.activeBullets<8));
      const fire=can&&test(s.angle,shot,true)>(s.activeBullets>=6?.56:.29);
      threats.length=0;
      for(const b of state.bullets){
        const speed=Math.hypot(b.vx,b.vy);if(speed<1)continue;
        const a=pool[threats.length]??=([]);
        trace(b.x,b.y,b.vx/speed,b.vy/speed,speed,Math.min(N*H,b.remainingLife??4.2),b.radius??3.5,
          b.owner===s.id&&!b.bounces&&!b.canHitSelf?Math.max(0,.12-b.age):0,a);
        threats.push(a);
      }
      const ec=map.cell(e.x,e.y),sc=map.cell(s.x,s.y);
      if(ec!==goal){
        goal=ec;next=new Int16Array(map.adj.length).fill(-1);next[ec]=ec;
        const q=[ec];for(let i=0;i<q.length;i++)for(const n of map.adj[q[i]])if(next[n]<0){next[n]=q[i];q.push(n);}
      }
      const n=next[sc],cx=n<0||sc===ec?e.x:(n%map.C+.5)*map.S,cy=n<0||sc===ec?e.y:(((n/map.C)|0)+.5)*map.S;
      const steer=p=>clamp(4*wrap(aim-p.a)-.42*p.o,-1,1);
      let value=-Infinity,F=0,T=0,B=false;
      for(let f=-1;f<=1;f++)for(let u=-1;u<=2;u++){
        const p=seed(s),turn=u===2?steer(p):u;
        let cost=0,risk=0,own=FAR;
        for(let i=0;i<N;i++){
          const x=p.x,y=p.y,t=i*H;
          cost+=move(p,f,u===2?steer(p):u,H)*.09;
          const vx=(p.x-x)/H,vy=(p.y-y)/H;
          for(let h=0;h<threats.length+(fire?1:0);h++){
            const a=h===threats.length?shot:threats[h];
            for(let k=0;k<a.length&&a[k+4]<=t+H;k+=7){
              if(a[k+5]<t)continue;
              const d=gap(a,k,x,y,vx,vy,t,t+H);
              if(h===threats.length)own=Math.min(own,d);
              else if(d<1600)risk=Math.max(risk,(d<324?300+(324-d)*.08:18*(1600-d)/1276))*(1);
              if(h<threats.length&&d<324)cost+=(1-t)*9;
            }
          }
          if(i===5||i===12)cost+=Math.abs(wrap(aim-p.a))*(best>.2?2:.45);
        }
        if(fire)for(let k=0;k<shot.length;k+=7)
          own=Math.min(own,gap(shot,k,p.x,p.y,0,0,N*H,4.2));
        const shoot=fire&&own>sq(21);
        const pursuit=(Math.hypot(cx-s.x,cy-s.y)-Math.hypot(cx-p.x,cy-p.y))*(dist<95?-.033:best>.32?.009:.047);
        const v=pursuit-cost-risk+(shoot?7:0)-.25*Math.abs(wrap(aim-p.a))+.002*Math.abs(p.v);
        if(v>value){value=v;F=f;T=turn;B=shoot;}
      }
      if(B)serial++;
      return {forward:F>0,backward:F<0,turnLeft:T<-.01,turnRight:T>.01,turn:T,shoot:B};
    }};
  }
};