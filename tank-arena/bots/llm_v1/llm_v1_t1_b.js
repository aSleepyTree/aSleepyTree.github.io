const PI = Math.PI, TAU = 2 * PI, TURN = 3.3, V = 245;
const clamp = (x, l, h) => x < l ? l : x > h ? h : x;
function wrap(x) {
  x %= TAU;
  return x > PI ? x - TAU : x < -PI ? x + TAU : x;
}
const idle = () => ({ forward: false, backward: false, turn: 0, shoot: false });

export default {
  id: 'llm_v1_t1_b',
  name: 'LLM Bot (llm_v1_t1_b)',
  author: 'anonymous-llm',
  create() {
    let maze, grid, gx, gy, nc, nr, half, stamp = 0, normal = 0;
    let xmin, ymin, xmax, ymax;
    const bin = 64;
    let lastTick = -2, oldX, oldY, oldA, activity = 0, spin = 0;
    let aim = 0, escapeA = 0, escapeG = 0, escapeTick = -100;
    let shotTick = -200, shotAngle = 0, path = [], pathTick = -200;

    function build(m) {
      maze = m;
      half = m.wallThickness * 0.5;
      xmin = ymin = Infinity;
      xmax = ymax = -Infinity;
      const walls = m.walls.map((w, i) => {
        const l = Math.min(w.x1, w.x2), r = Math.max(w.x1, w.x2);
        const t = Math.min(w.y1, w.y2), b = Math.max(w.y1, w.y2);
        xmin = Math.min(xmin, l); xmax = Math.max(xmax, r);
        ymin = Math.min(ymin, t); ymax = Math.max(ymax, b);
        return { l,r,t,b, bl:l-half-3.5, br:r+half+3.5,
          bt:t-half-3.5, bb:b+half+3.5, i, tag:0 };
      });
      if (!walls.length) { xmin = ymin = 0; xmax = ymax = 1024; }
      gx = xmin-bin; gy = ymin-bin;
      nc = Math.ceil((xmax-gx)/bin)+2; nr = Math.ceil((ymax-gy)/bin)+2;
      grid = Array.from({length:nc*nr}, () => []);
      for (const w of walls) {
        const p = half+21;
        for (let y = clamp(Math.floor((w.t-p-gy)/bin),0,nr-1); y <= clamp(Math.floor((w.b+p-gy)/bin),0,nr-1); ++y)
          for (let x = clamp(Math.floor((w.l-p-gx)/bin),0,nc-1); x <= clamp(Math.floor((w.r+p-gx)/bin),0,nc-1); ++x)
            grid[y*nc+x].push(w);
      }
    }

    // Nearest entering face of any expanded wall; axis of reflection in normal.
    function cast(x,y,u,v,limit,extra=0) {
      let c = clamp(Math.floor((x-gx)/bin),0,nc-1), r = clamp(Math.floor((y-gy)/bin),0,nr-1);
      const sx = u>=0?1:-1, sy = v>=0?1:-1;
      const ix = Math.abs(u)>1e-12?1/u:sx*1e25, iy = Math.abs(v)>1e-12?1/v:sy*1e25;
      let tx = (gx+(c+(sx>0?1:0))*bin-x)*ix, ty = (gy+(r+(sy>0?1:0))*bin-y)*iy;
      const jx = bin*Math.abs(ix), jy = bin*Math.abs(iy);
      let best = limit, n = 0, index = 1e9;
      const tag = ++stamp;
      while (c>=0 && c<nc && r>=0 && r<nr) {
        const list = grid[r*nc+c];
        for (let k=0;k<list.length;++k) {
          const w = list[k];
          if (w.tag===tag) continue;
          w.tag=tag;
          const ax = ((sx>0?w.bl-extra:w.br+extra)-x)*ix;
          const ay = ((sy>0?w.bt-extra:w.bb+extra)-y)*iy;
          const a = ax>ay?ax:ay;
          if (a<=1e-7 || a>best || (a===best && w.i>=index)) continue;
          if (((sx>0?w.br+extra:w.bl-extra)-x)*ix<a ||
              ((sy>0?w.bb+extra:w.bt-extra)-y)*iy<a) continue;
          best=a; n=ax>=ay?1:2; index=w.i;
        }
        if (best<=Math.min(tx,ty)) break;
        if (tx<ty) {tx+=jx;c+=sx;} else {ty+=jy;r+=sy;}
      }
      normal=n;
      return best;
    }
    function resolve(p,x,y) {
      const rad = half+13, rr = rad*rad;
      for(let pass=0;pass<3;++pass) {
        const ls=grid[clamp(Math.floor((x-gx)/bin),0,nc-1)+nc*clamp(Math.floor((y-gy)/bin),0,nr-1)];
        let change=false;
        for(let i=0;i<ls.length;++i) {
          const w=ls[i];
          const dx=x-clamp(x,w.l,w.r), dy=y-clamp(y,w.t,w.b);
          const d=dx*dx+dy*dy;
          if (d<rr-1e-8) {
            change=true;
            if(d>1e-12) { const f=rad/Math.sqrt(d)-1; x+=dx*f; y+=dy*f; }
            else if(w.t===w.b) y+=rad; else x+=rad;
          }
        }
        if(!change)break;
      }
      p.x=x; p.y=y;
    }

    const H = 32, DT = 0.05;
    const hazards = Array.from({length:H},()=>[]);
    const trial = Array.from({length:H},()=>[]);
    const predX=new Float64Array(49), predY=new Float64Array(49);
    let me, foe, tick, mobile, targetDistance;
    function forecast() {
      const e=foe;
      let a=e.angle, speed=e.vx*Math.cos(a)+e.vy*Math.sin(a);
      const p={x:e.x,y:e.y};
      predX[0]=p.x; predY[0]=p.y;
      for(let j=1;j<predX.length;++j) {
        a+=spin*0.1*Math.max(0,1-j/8);
        const dx=Math.cos(a)*speed*.05, dy=Math.sin(a)*speed*.05;
        resolve(p,p.x+dx,p.y+dy);
        resolve(p,p.x+dx,p.y+dy);
        predX[j]=p.x;predY[j]=p.y;
      }
      mobile = Math.min(1,activity/85) * Math.min(1,Math.abs(speed)/65);
    }

    let rayTime=8, rayBank=0, rayGap=100, returnTime=9;
    function kernel(d) {
      const q=d/205;
      return 1/(1+q*q);
    }
    function shotValue(ox,oy,a,delay,maxD) {
      let u=Math.cos(a), v=Math.sin(a);
      const muzzle=cast(ox,oy,u,v,20,-1)<19?7.8:20;
      let x=ox+muzzle*u,y=oy+muzzle*v, s=0;
      let best=0, bt=9, bn=0, bg=999, danger=0, rt=9;
      const ex=foe.x, ey=foe.y;
      const wm=.77*mobile, wb=.18*mobile;
      for(let n=0;n<9 && s<maxD-0.01;++n) {
        const len=cast(x,y,u,v,maxD-s), axis=normal;
        if(n && s<260) {
          const l=clamp((ox-x)*u+(oy-y)*v,0,len);
          const dx=x+l*u-ox,dy=y+l*v-oy;
          const dd=dx*dx+dy*dy;
          if(dd<27*27) {
            const t=(s+l)/V;
            if(dd<19*19) rt=Math.min(rt,t);
            danger=Math.max(danger,clamp((28-Math.sqrt(dd))/11,0,1)*clamp((1.09-t)/.81,0,1));
          }
        }
        const lx=ex-x,ly=ey-y;
        const l0=clamp(lx*u+ly*v,0,len);
        const dx=lx-l0*u, dy=ly-l0*v, d0=dx*dx+dy*dy;
        let t0=(s+l0)/V;
        if(d0<1100 || (mobile>.01 && d0<(52+135*(t0+delay+.16))**2)) {
          let k0=kernel(d0), k1=k0, k2=k0, d1=d0,d2=d0, t1=t0;
          if(mobile>.01) {
            let l=l0;
            for(let it=0;it<2;++it) {
              const f=clamp(((s+l)/V+delay)*10,0,47.99), j=f|0, h=f-j;
              const px=predX[j]+h*(predX[j+1]-predX[j])-x;
              const py=predY[j]+h*(predY[j+1]-predY[j])-y;
              l=clamp(px*u+py*v,0,len);
              d1=(px-l*u)**2+(py-l*v)**2;
            }
            t1=(s+l)/V; k1=kernel(d1);
            const f=Math.min(4.5,(t0+delay)*5.3), j=f|0, h=f-j;
            const px=predX[j]+h*(predX[j+1]-predX[j])-x, py=predY[j]+h*(predY[j+1]-predY[j])-y;
            const ll=clamp(px*u+py*v,0,len);
            d2=(px-ll*u)**2+(py-ll*v)**2;
            k2=kernel(d2);
          }
          const t=k1*wm>k0*(1-wm-wb)?t1:t0;
          const value=(k0*(1-wm-wb)+k1*wm+k2*wb)/(1+.64*t+.105*t*t+.065*n);
          if(value>best) {best=value;bt=t;bn=n;bg=Math.sqrt(Math.min(d0,d1,d2));}
        }
        s+=len;
        if(!axis || (!mobile && best>1/(1+.64*s/V) && s>265))break;
        x+=u*(len-.00025); y+=v*(len-.00025);
        if(axis===1)u=-u;else v=-v;
      }
      rayTime=bt;rayBank=bn;rayGap=bg;returnTime=rt;
      if(rt<.235 && rt<bt+.035) return 0;
      if(rt<bt+.02 && rt<.52) best*=.14;
      return best*(1-danger*(rt>bt+.15?.26:.69))/(1+.47*delay);
    }

    // Sample reflected bullet paths once, shared by all candidate tank motions.
    function addFlight(arr,x,y,u,v,speed,start,life,safe,bounced,virtual,count=H) {
      let left=cast(x,y,u,v,1500), axis=normal;
      for(let k=0;k<count;++k) {
        const end=(k+1)*DT;
        if(end<=start+1e-8)continue;
        const from=Math.max(start,k*DT), until=Math.min(end,start+life);
        if(until<=from)break;
        const x0=x,y0=y;
        let rem=(until-from)*speed;
        for(let j=0;rem>1e-7 && j<6;++j) {
          if(rem<left || !axis) {
            x+=u*rem; y+=v*rem; left-=rem;rem=0;
          } else {
            x+=u*(left-.00025);y+=v*(left-.00025);
            rem-=left; bounced=true;
            if(axis===1)u=-u;else v=-v;
            left=cast(x,y,u,v,1500);axis=normal;
          }
        }
        if(until-start<safe && !bounced)continue;
        const range=46+end*136;
        if(Math.abs(x-me.x)>range || Math.abs(y-me.y)>range)continue;
        arr[k].push({x:x0,y:y0,dx:x-x0,dy:y-y0,virtual});
      }
    }

    function plan(s,h) {
      me=s.self;foe=s.enemy;tick=s.tick;
      if(!me.alive)return idle();
      if(!maze || maze!==s.maze || tick<=lastTick) build(s.maze);
      if(lastTick<0 || tick<=lastTick) {
        aim=me.angle; escapeTick=shotTick=pathTick=-200;path=[];
        oldX=foe.x;oldY=foe.y;oldA=foe.angle;activity=spin=0;
      }
      lastTick=tick;
      activity=.71*activity+.29*Math.min(140,60*Math.hypot(foe.x-oldX,foe.y-oldY));
      spin=.78*spin+.22*clamp(wrap(foe.angle-oldA)*60,-3.3,3.3);
      oldA=foe.angle;oldX=foe.x;oldY=foe.y;

      const A=me.angle, X=me.x, Y=me.y, ex=foe.x,ey=foe.y;
      targetDistance=Math.hypot(ex-X,ey-Y);
      const direct=Math.atan2(ey-Y,ex-X);
      const los=cast(X,Y,Math.cos(direct),Math.sin(direct),targetDistance)>=targetDistance-.1;
      let ready=me.shootCooldown<=1/60+.000001 && me.activeBullets<5;
      let bestA=aim, quality=-1, hitTime=9, banks=0;
      if(foe.alive) {
        forecast();
        const reach=clamp(targetDistance*1.6+410,490,1070);
        const test=a=>{
          a=wrap(a);
          const delay=Math.max(Math.abs(wrap(a-A))/TURN,me.shootCooldown);
          let val=shotValue(X,Y,a,delay,reach);
          if(tick-shotTick<52 && me.activeBullets && rayTime>.58) {
            const d=Math.abs(wrap(a-shotAngle));
            val*=1-.14*clamp(1-d/.14,0,1);
          }
          if(val>quality) {quality=val;bestA=a;hitTime=rayTime;banks=rayBank;}
        };
        test(aim);test(A);test(direct);
        for(const d of [-.052,.052,-.018,.018]) test(aim+d);
        let lt=Math.max(0,(targetDistance-20)/V)+Math.abs(wrap(direct-A))/TURN;
        for(let z=0;z<3;++z) {
          const j=clamp(Math.round(lt*10),0,48);
          const a=Math.atan2(predY[j]-Y,predX[j]-X);test(a);
          lt=Math.max(0,(Math.hypot(predY[j]-Y,predX[j]-X)-20)/V)+Math.abs(wrap(a-A))/TURN;
        }
        const full=tick%4===0 || tick===0;
        const num=full?144:32;
        const off=(tick%7)*.007+direct;
        for(let j=0;j<num;++j)test(off+j*TAU/num);
        let center=bestA;
        for(const d of [-.033,.033,-.013,.013])test(center+d);
        center=bestA;test(center-.005);test(center+.005);
        aim=bestA;
      }

      let wx=X,wy=Y;
      if(foe.alive) {
        if(tick-pathTick>=7 || path.length===0) {
          pathTick=tick;
          const pts=h.findMazePath(maze,X,Y,ex,ey);
          const cw=(xmax-xmin)/maze.cols,ch=(ymax-ymin)/maze.rows;
          const center=(x,y)=>({x:xmin+(Math.floor((x-xmin)/cw)+.5)*cw,
            y:ymin+(Math.floor((y-ymin)/ch)+.5)*ch});
          path=[center(X,Y),...pts.slice(0,-1),center(ex,ey),{x:ex,y:ey}];
        }
        let first=path[0],found=false;
        for(let i=path.length-1;i>=0;--i) {
          const p=path[i], dx=p.x-X,dy=p.y-Y,d=Math.hypot(dx,dy);
          if(d<5)continue;
          if(cast(X,Y,dx/d,dy/d,d,10.2)>=d-.05) {wx=p.x;wy=p.y;found=true;break;}
        }
        if(!found) {
          if(Math.hypot(first.x-X,first.y-Y)<14 && path.length>1)first=path[1];
          wx=first.x;wy=first.y;
        }
      }
      const nav=Math.atan2(wy-Y,wx-X);
      let goal=nav,gear=1, gate=1.04;
      const capacity=me.activeBullets;
      let fighting=foe.alive && quality>(los?.125:.155) &&
        (capacity<5 || (los && targetDistance<200));
      if(!los && banks && hitTime>1.05 && capacity>=3 && targetDistance>155) fighting=false;
      if(fighting) {
        goal=aim;gear=0;gate=PI+1;
        const closing=Math.cos(wrap(goal-nav));
        const faces=Math.abs(wrap(foe.angle-direct-PI));
        if(los) {
          if(targetDistance<108 && faces<1.15 && Math.cos(goal-direct)>.55)gear=-1;
          else if(targetDistance>172 && closing>.68) gear=1;
          else if(targetDistance>105 && faces>1.35 && closing>.68) gear=1;
        } else if(targetDistance>128 && closing>.76) gear=1;
        if(Math.abs(wrap(goal-A))>.56 && gear===1)gear=0;
      } else if(foe.alive) {
        if(Math.abs(wrap(nav-A))>2.33) {goal=wrap(nav+PI);gear=-1;gate=1.14;}
      } else {goal=A;gear=0;gate=4;}

      for(let k=0;k<H;++k)hazards[k].length=0;
      let eCount=0,young=10;
      for(const b of s.bullets) {
        if(b.owner===foe.id) {eCount++;young=Math.min(young,b.age);}
        if(Math.abs(b.x-X)>660 || Math.abs(b.y-Y)>660)continue;
        const speed=Math.hypot(b.vx,b.vy);
        if(speed<1)continue;
        addFlight(hazards,b.x,b.y,b.vx/speed,b.vy/speed,speed,0,b.remainingLife,
          b.owner===me.id?.14-b.age:0,b.bounces>0,false);
      }
      if(foe.alive && eCount<5 && targetDistance<265) {
        const dir=wrap(direct+PI), err=Math.abs(wrap(dir-foe.angle)), cd=Math.max(0,.16-young);
        const pretend=(angle,wait,duration)=>{
          const u=Math.cos(angle),v=Math.sin(angle);
          const mx=ex+foe.vx*Math.min(wait,.07),my=ey+foe.vy*Math.min(wait,.07);
          const m=cast(mx,my,u,v,20,-1)<19?7.8:20;
          addFlight(hazards,mx+u*m,my+v*m,u,v,V,wait,duration,0,false,true,22);
        };
        pretend(foe.angle,cd,.93);
        if(los && err<1.22 && err>.025)pretend(dir,Math.max(cd,err/3.3)+.034,.93);
      }

      const p={x:X,y:Y};
      // Risk is dominated by the earliest predicted collision. The continuous
      // shoulder outside the collision radius gives clearance for discretization.
      function roll(arr,heading,g,threshold,N,cut=99,h2=heading,g2=g) {
        let x=X,y=Y,a=A,peak=0,sum=0;
        for(let k=0;k<N;++k) {
          if(k===cut){heading=h2;g=g2;threshold=4;}
          const d=wrap(heading-a),da=clamp(d,-TURN*DT,TURN*DT);
          const aa=a+da*.65;a+=da;
          let nx=x,ny=y;
          if(g && Math.abs(d-da)<threshold) {
            const dist=(g>0?135:-95)*DT;
            resolve(p,x+Math.cos(aa)*dist,y+Math.sin(aa)*dist);
            nx=p.x;ny=p.y;
          }
          const ls=arr[k];
          for(let i=0;i<ls.length;++i) {
            const b=ls[i],dx=x-b.x,dy=y-b.y;
            if(Math.abs(dx)>54 || Math.abs(dy)>54)continue;
            const rx=nx-x-b.dx,ry=ny-y-b.dy;
            const f=clamp(-(dx*rx+dy*ry)/(rx*rx+ry*ry+1e-10),0,1);
            const ds=(dx+rx*f)**2+(dy+ry*f)**2;
            if(ds>32*32)continue;
            const gap=Math.sqrt(ds),t=(k+f)*DT;
            const sc=b.virtual ?
              (48*clamp((28-gap)/12,0,1)**2)/(1+3.1*t)**2 :
              ((gap<17.75?820+12*(17.75-gap):0)+
              58*clamp((32-gap)/14.25,0,1)**2)/(1+2.35*t)**2;
            peak=Math.max(peak,sc);sum+=sc;
          }
          x=nx;y=ny;
        }
        return peak+sum*.023;
      }

      let useA=goal,useG=gear,useGate=gate;
      let risk=roll(hazards,goal,gear,gate,H);
      if(risk>1.25) {
        let best=risk, pure=risk;
        const initial=Math.abs(wrap(goal-A));
        function price(a,g,th) {
          const miss=Math.abs(wrap(a-goal));
          let cost=(fighting && ready?3.8:1.55)*Math.min(miss,1.7)+
            (g!==gear?1.08:0)+(th<1?.24:0);
          if(g && foe.alive && !fighting)
            cost+=1.4*(1-Math.cos(a-nav)*(g>0?1:-1));
          if(fighting && ready && initial<.12 && miss>.18)cost+=1.1;
          if(tick-escapeTick<5 && g===escapeG) cost-=.45*clamp(1-Math.abs(wrap(a-escapeA))/.7,0,1);
          return Math.max(.03,cost);
        }
        function tryPath(a,g,th) {
          const cost=price(a,g,th);
          if(cost>=best)return;
          const r=roll(hazards,a,g,th,H);
          if(r+cost<best){best=r+cost;pure=r;useA=a;useG=g;useGate=th;}
        }
        for(const g of [0,1,-1]) {
          tryPath(goal,g,4);tryPath(A,g,4);
          if(tick-escapeTick<8)tryPath(escapeA,g,4);
        }
        for(let i=0;i<24;++i) {
          const a=A+(i+1)*TAU/24;
          tryPath(a,1,4);tryPath(a,-1,4);
          if((i&1)===0)tryPath(a,1,.48);
        }
        if(pure>40) {
          const ba=useA,bg=useG;
          for(const a of [goal,ba,A,A+.64,A-.64,A+1.55,A-1.55])
            for(const g of [1,-1]) {
              const cost=price(a,g,4)+.6;
              for(const next of [0,-g,bg]) {
                const r=roll(hazards,a,g,4,H,9,next===bg?ba:a,next);
                if(r+cost<best) {best=r+cost;useA=a;useG=g;useGate=4;}
              }
            }
        }
        if(useG!==gear || Math.abs(wrap(useA-goal))>.05) {
          escapeA=useA;escapeG=useG;escapeTick=tick;
        }
      }
      const delta=clamp(wrap(useA-A),-.055,.055),actual=A+delta;
      let drive=Math.abs(wrap(useA-actual))<useGate?useG:0;
      let shoot=false;
      if(ready && foe.alive) {
        const u=Math.cos(actual),v=Math.sin(actual);
        const step=drive>0?2.25:drive<0?-95/60:0;
        resolve(p,X+step*u,Y+step*v);
        const ox=p.x,oy=p.y;
        const val=shotValue(ox,oy,actual,0,clamp(targetDistance*1.6+400,500,1050));
        const delay=rayTime,bank=rayBank;
        let threshold=[.108,.127,.159,.197,.257][Math.min(4,capacity)];
        if(targetDistance<115)threshold*=.72;
        if(tick-shotTick<27 && Math.abs(wrap(actual-shotAngle))<.06 && delay>.75)
          threshold+=.056;
        if(val>threshold && rayGap<19.4 &&
           (val>quality*.76 || Math.abs(wrap(actual-aim))<.055 || delay<.28)) {
          const m=cast(ox,oy,u,v,20,-1)<19?7.8:20;
          for(let k=0;k<16;++k)trial[k].length=0;
          addFlight(trial,ox+m*u,oy+m*v,u,v,V,0,.8,.14,false,false,16);
          const certain=delay<.30 && bank===0 && rayGap<10 && val>.54;
          const n=certain?Math.min(16,Math.ceil((delay+.065)/DT)):16;
          shoot=roll(trial,useA,useG,useGate,n)<85;
        }
      }
      if(shoot){shotTick=tick;shotAngle=actual;}
      return {forward:drive>0,backward:drive<0,turn:delta/.055,shoot};
    }
    return {decide(state,helpers){return plan(state,helpers);}};
  },
};