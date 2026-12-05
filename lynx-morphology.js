// VENDORED from MuJoCode
//   file   source-ui/lynx-morphology.js
//   commit 30b27ae41768a7b1c7680f41682a204deb8d97b5 (branch lynx-tubes-cf70-20261205: tube look cf70-astar, clamps massless, 2026-12-05)
// Browser port of LynxRobotics-v2 lynx2.morph build_xml (constructor + JointInline/Orthogonal +
// BSplineTubeWithClamps), parity-tested in MuJoCode by scripts/test-lynx-morphology.py and here by
// tools/check_parity.py. ONE local change, marked "MorphBench site": a tube reads l{k}_dual_point_distance
// before the global dual_point_distance, because the site's graph editor edits it per link. Configs
// without per-link keys (every LynxRobotics-v2 / MorphBench YAML) build exactly as upstream.
// Browser port of LynxRobotics-v2 constructor + JointInline/Orthogonal + BSplineTubeWithClamps.
// Scene, base and end-effector XML are retained separately from the source model.
// Tube look cf70-astar (2026-12-05, hardware/lynx-tubes/SPEC.md, = scripts/lynx_tube_style.py): a straight tube is the
// official carbon-fibre tube (r 0.035), a bent one the printed A* tube (r 0.034925); tube_radiuses and tube_colors are
// not used. Each tube end is a visual cylinder over the end segment plus the official clamp visual (lynx_clamp70_visual)
// where the printed clamp_0226 mesh was. Collision radius stays 1.2 x the visual radius; no contact.
// Mass: every tube visual cylinder 1e-6 kg, the clamp mesh 0 (per-body tube mass as before).
export function lynxTubeStraight(c,j){const end=c[`l${j}_end_point_pos`]??[0,0,.36],t=((Number(c[`l${j}_end_point_theta`]??0)%360)+360)%360;return Math.abs(end[0])<1e-9&&Math.abs(end[1])<1e-9&&(t<1e-9||t>360-1e-9);}
export function buildLynxChain(c, meshName='lynx_clamp70_visual') {
 const n=Number(c.num_joints);if(!Number.isInteger(n)||n<1||n>6)throw Error('Lynx supports 1–6 joints');
 const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a),unit=a=>mul(a,1/norm(a));
 const qm=(a,b)=>[a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
 const qr=(q,v)=>qm(qm(q,[0,...v]),[q[0],-q[1],-q[2],-q[3]]).slice(1),qa=(a,t)=>[Math.cos(t/2),...mul(a,Math.sin(t/2))],rad=x=>Number(x)*Math.PI/180,I=[1,0,0,0];
 const directionQuat=v=>Math.abs(v[2])>.9999?(v[2]>0?I:[0,1,0,0]):qa(unit([-v[1],v[0],0]),Math.acos(Math.max(-1,Math.min(1,v[2]))));
 const esc=s=>String(s).replaceAll('&','&amp;').replaceAll('"','&quot;').replaceAll('<','&lt;');
 const attrs=a=>Object.entries(a).filter(([,v])=>v!==undefined).map(([k,v])=>`${k}="${esc(Array.isArray(v)?v.join(' '):v)}"`).join(' ');
 let xml='',close=0,actuators='';const tag=(t,a)=>{xml+=`<${t} ${attrs(a)}/>`;},body=a=>{xml+=`<body ${attrs(a)}>`;close++;};
 const geom=a=>tag('geom',{type:'cylinder',group:1,contype:0,conaffinity:0,mass:1e-6,rgba:[0,0,0,1],...a});
 let pos=[0,0,.019],quat=I;
 const flags=Array.isArray(c.genotype_joints)?c.genotype_joints:Array.from({length:5},(_,i)=>Number(i<Number(c.genotype_joints)));
 const contact={solimp:c.solimp,solref:c.solref,margin:c.margin};
 for(let j=1;j<=n;j++){
  const inline=j===1||!!flags[j-2],type=j<=2?'massive':j<=4?'standard':'lite',cls=n===3&&j>1?'lite':type;
  let [l0,r0,l1,r1,l2,r2]=cls==='massive'?[.036,.058,.128,.062,.013,.062]:cls==='standard'?[.029,.04,.092,.042,.008,.042]:[.029,.04,.096,.042,.008,.042];
  const defaults=cls==='massive'?[10,.1,50,200,.5]:cls==='standard'?[2,.1,15,75,.3]:[1,.05,5,20,.2],motor={};
  ['armature','damping','frictionloss','max_torque','mass'].forEach((k,i)=>motor[k]=c[`motor_${cls}_${k}`]??defaults[i]);motor.kp=c[`motor_${cls}_kp`]??800;motor.kd=c[`motor_${cls}_kd`]??75;
  const angle=Number(c.rotation_angles?.[j-1]??0);if(!Number.isFinite(angle)||Math.abs(angle)>180)throw Error('Joint rotation must be between −180° and 180°');
  const rx=qa([1,0,0],Math.PI/2),twist=qa([0,0,1],rad(angle)),q=inline?qm(rx,twist):qm(twist,rx),name='joint'+j;
  if(!inline){[l0,l2]=[l2,l0];[r0,r2]=[r2,r0];}
  const pivot=[0,0,l0+(inline?l1/2:r1)];
  body({name:name+'_fixed',pos,quat});geom({size:[r0,l0/2],pos:[0,0,l0/2],rgba:inline?[.3,.3,.3,1]:[0,0,0,1]});
  if(!inline){geom({size:[r0,r1/2],pos:[0,0,l0+r1/2]});geom({name:'lynxg1_'+name,size:[r1,l1/2],pos:pivot,quat:q,mass:motor.mass});}
  body({name,pos:[0,0,0],quat:I});tag('joint',{name:name+'_joint',...(inline?{}:{type:'hinge'}),pos:pivot,axis:inline?[0,0,-1]:qr(q,[0,0,-1]),armature:motor.armature,damping:motor.damping,frictionloss:motor.frictionloss});
  if(inline){geom({name:'lynxg1_'+name,size:[r1,l1/2],pos:pivot,mass:motor.mass});geom({size:[r2,r1/2],pos:add(pivot,qr(q,[0,0,r1/2])),quat:q});}
  geom({name:'lynxg2_'+name,size:[r2,l2/2],pos:add(pivot,qr(q,[0,0,(inline?r1:l1/2)+l2/2])),quat:q,rgba:inline?[0,0,0,1]:[.3,.3,.3,1]});
  // Source orthogonal collision geoms intentionally use MJCF defaults, unlike inline ones.
  geom({name:name+'_collision_geom',size:[r1*1.1,l1/2*1.1],pos:pivot,...(inline?contact:{quat:q}),contype:2,conaffinity:7,rgba:[1,0,0,c.collision_alpha??.3]});
  actuators+=`<position ${attrs({name:'//unnamed_actuator_'+(j-1),joint:name+'_joint',kp:motor.kp,kv:motor.kd,ctrlrange:[-3.1415926,3.1415926],forcerange:[-motor.max_torque,motor.max_torque]})}/>`;
  pos=add(pivot,qr(q,[0,0,(inline?r1:l1/2)+l2]));quat=q;
  if(j<n&&c.genotype_tube?.[j-1]){
   const end=c[`l${j}_end_point_pos`]??[0,0,.36],theta=rad(c[`l${j}_end_point_theta`]??0),d=Math.max(1e-6,c[`l${j}_dual_point_distance`]??c.dual_point_distance??.15)/* MorphBench site: per-link handle distance */,mount=c.clamp_length??.045,count=c.num_segments??100,straight=lynxTubeStraight(c,j),radius=straight?.035:.034925,material=straight?'lynx_tube_cf':'lynx_tube_print';
   if(!end.every(Number.isFinite)||!(radius>0)||!Number.isInteger(count)||count<2||count>200)throw Error('Invalid Lynx tube geometry');
   const t=[0,Math.sin(theta),Math.cos(theta)],p0=[0,0,0],p1=[0,0,d],p3=sub(sub(end,[0,0,mount]),mul(t,mount)),p2=sub(p3,mul(t,d));
   const points=Array.from({length:count+1},(_,k)=>{const u=Math.min(k/count,1-1e-10),v=1-u,b=[v*v*v,3*u*v*v,3*u*u*v,u*u*u];return [0,1,2].map(a=>[p0,p1,p2,p3].reduce((s,p,i)=>s+(Math.abs(b[i])>1e-10?p[a]*b[i]:0),0));});
   const first=sub(points[1],points[0]),startOffset=norm(first)>1e-6?mul(unit(first),mount-norm(first)):[0,0,0];
   if(j===1&&c.joint2_rotation_angle)quat=qm(qa(qr(quat,[0,0,1]),rad(c.joint2_rotation_angle)),quat);
   body({name:'tube'+j,pos,quat});
   for(let k=0;k<count;k++){
    const delta=sub(points[k+1],points[k]),len=norm(delta),dir=len>1e-6?unit(delta):[0,0,1],sq=directionQuat(dir),last=k===count-1,first=k===0,length=first||last?mount:len;
    const center=first?add(points[k],mul(dir,length/2)):last?add(add(points[k],startOffset),mul(dir,length/2)):mul(add(add(points[k],startOffset),add(points[k+1],startOffset)),.5);
    const label=`lynx_tube${j}_seg_${k}`;
    const common={name:label+'_visual',pos:center,quat:sq,material,mass:1e-6,contype:0,conaffinity:0};
    tag('geom',{...common,type:'cylinder',size:[radius,length/2]});
    if(first||last)tag('geom',{...common,name:label+'_clamp',type:'mesh',mesh:meshName,material:'lynx_metal',mass:0,pos:add(center,qr(sq,[0,0,(last?1:-1)*length/2])),quat:last?qm(sq,qa([1,0,0],Math.PI)):sq});
    tag('geom',{type:'cylinder',name:label+'_collision',size:[radius*1.2,length/2],pos:center,quat:sq,rgba:[1,0,0,c.collision_alpha??.3],mass:0,contype:1<<(j+1),conaffinity:0x7fffffff^(1<<(j+1)),group:2,...contact});
    if(last){pos=add(add(points[k],startOffset),mul(dir,length));quat=sq;}
   }
  }
 }
 return {prefix:xml,suffix:'</body>'.repeat(close),endPosition:pos,endQuaternion:quat,actuators};
}
