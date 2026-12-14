/* Pulse 3D exercise renderer.
   Poses come from the same 2D pose data as the flat guide (hip, torso angle, hand and foot targets).
   The rigged model is posed by aiming each limb bone at the joint positions solved with two-bone IK,
   then two still images (start and finish) are rendered. */
import * as THREE from 'three';
import {GLTFLoader} from './lib/GLTFLoader.js';

const FL=142; // 2D y of the ankle on the floor
let CURLSIGN=-1,YAW=null;
export function setCurlSign(v){CURLSIGN=v}
let R3=null;

async function setup(modelUrl){
  if(R3)return R3;
  const renderer=new THREE.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:true});
  renderer.outputColorSpace=THREE.SRGBColorSpace;renderer.toneMapping=THREE.ACESFilmicToneMapping;renderer.toneMappingExposure=1.05;
  renderer.setPixelRatio(1);
  const scene=new THREE.Scene();
  scene.add(new THREE.HemisphereLight(0xfff4ea,0x2a2a38,1.5));
  const key=new THREE.DirectionalLight(0xffffff,2.6);key.position.set(-4,5,3);scene.add(key);
  const rim=new THREE.DirectionalLight(0x9fd8ff,1.4);rim.position.set(3,3,-4);scene.add(rim);
  const gltf=await new GLTFLoader().loadAsync(modelUrl);
  const inner=gltf.scene,pivot=new THREE.Group();pivot.add(inner);scene.add(pivot);
  const HU={uMM:{value:null},uHi:{value:new Array(16).fill(0)},uHiOn:{value:0}};
  try{const mm=await new THREE.TextureLoader().loadAsync(modelUrl.replace(/[^/]*$/,'')+'musclemap.png');mm.flipY=false;mm.colorSpace=THREE.NoColorSpace;mm.magFilter=mm.minFilter=THREE.NearestFilter;mm.generateMipmaps=false;HU.uMM.value=mm}catch(e){}
  inner.traverse(o=>{if(o.isMesh){o.frustumCulled=false;const m=o.material;m.metalnessMap=null;m.metalness=.05;m.roughness=.62;
    if(HU.uMM.value){m.onBeforeCompile=sh=>{Object.assign(sh.uniforms,HU);
      sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nuniform sampler2D uMM;uniform float uHi[16];uniform float uHiOn;')
      .replace('#include <map_fragment>',`#include <map_fragment>
      if(uHiOn>.5){float id=floor(texture2D(uMM,vMapUv).r*255.+.5);float h=0.;for(int i=1;i<16;i++){if(abs(id-float(i))<.5)h=uHi[i];}
        float g=dot(diffuseColor.rgb,vec3(.3,.59,.11));vec3 grey=vec3(.09+g*.2);
        if(h>1.5)diffuseColor.rgb=vec3(1.,.36,.02)*(.85+g*.2);
        else if(h>.5)diffuseColor.rgb=vec3(.9,.012,.03)*(.85+g*.2);
        else diffuseColor.rgb=grey;}`)}}
    m.needsUpdate=true}});
  const B={};inner.traverse(o=>{if(o.isBone)B[o.name.replace(/_\d+$/,'')]=o});
  const rest=new Map();inner.traverse(o=>{if(o.isBone)rest.set(o,o.quaternion.clone())});
  inner.updateMatrixWorld(true);
  const wp=n=>new THREE.Vector3().setFromMatrixPosition(B[n].matrixWorld);
  const hipC=wp('DEF-thighL').add(wp('DEF-thighR')).multiplyScalar(.5);
  const shC=wp('DEF-upper_armL').add(wp('DEF-upper_armR')).multiplyScalar(.5);
  const L={th:wp('DEF-thighL').distanceTo(wp('DEF-shinL')),sh:wp('DEF-shinL').distanceTo(wp('DEF-footL')),
    ua:wp('DEF-upper_armL').distanceTo(wp('DEF-forearmL')),fa:wp('DEF-forearmL').distanceTo(wp('DEF-handL'))+.075,ankle:wp('DEF-footL').y};
  const s=(L.th+L.sh)/58;
  const props=new THREE.Group();scene.add(props);
  R3={HU,renderer,scene,pivot,inner,B,rest,hipC,torso0:shC.clone().sub(hipC).normalize(),L,s,props};
  return R3;
}
/* 2D design space -> world. Side view: 2D x -> world Z (forward), 2D y (down) -> world Y. Front view: 2D x -> world X. */
function to3(p,front){const {s,L}=R3;const Y=(FL-p[1])*s+L.ankle;return front?new THREE.Vector3((p[0]-100)*s,Y,0):new THREE.Vector3(0,Y,(p[0]-100)*s)}
function to2(v,front){const {s,L}=R3;return[(front?v.x:v.z)/s+100,FL-(v.y-L.ankle)/s]}
const _q=new THREE.Quaternion(),_q2=new THREE.Quaternion(),_v=new THREE.Vector3(),_v2=new THREE.Vector3();
function aim(bone,child,dir){
  bone.updateWorldMatrix(true,false);child.updateWorldMatrix(false,false);
  const a=_v.setFromMatrixPosition(bone.matrixWorld),b=_v2.setFromMatrixPosition(child.matrixWorld);
  const cur=b.sub(a).normalize(),d=dir.clone().normalize();
  if(cur.dot(d)<-.15){/* near-opposite: swing through the side so the limb never twists */
    const mid=new THREE.Vector3(a.x>=0?1:-1,0,0);const q1=new THREE.Quaternion().setFromUnitVectors(cur,mid);_q.setFromUnitVectors(mid,d).multiply(q1)}
  else _q.setFromUnitVectors(cur,d);
  const wq=bone.getWorldQuaternion(new THREE.Quaternion());
  const nw=_q.multiply(wq);
  const pq=bone.parent.getWorldQuaternion(_q2);
  bone.quaternion.copy(pq.invert().multiply(nw));
  bone.updateWorldMatrix(false,true);
}
const _HX=new THREE.Vector3(-1,0,0);
/* Elbow hinge: the real bend axis when the elbow is bent; for a straight arm the upper arm rolls outward as it rises,
   so overhead the biceps face forward like a real hang or press. */
function armHinge(de,dg,side,tu){
  const u=de.clone().normalize(),f=dg.clone().normalize(),c=new THREE.Vector3().crossVectors(u,f),cl=c.length();
  const e=tu?u.dot(tu):u.y,th=Math.PI*.5*Math.min(1,Math.max(0,(e-.2)/.7))*(side==='R'?ROLLS:-ROLLS);
  const d=_HX.clone();d.addScaledVector(u,-d.dot(u)).normalize().applyAxisAngle(u,th);
  if(cl<.1)return d;c.normalize();
  /* turn smoothly from the straight-arm roll to the real bend axis as the elbow bends */
  const w=Math.min(1,(cl-.1)/.45),sw=w*w*(3-2*w),ang=Math.atan2(new THREE.Vector3().crossVectors(d,c).dot(u),d.dot(c));
  return d.applyAxisAngle(u,ang*sw);
}
let ROLLS=-1;export function setRoll(v){ROLLS=v}
function aimH(bone,dir,H){
  const HX=H||_HX;const z=dir.clone().normalize().negate(),x=HX.clone().addScaledVector(z,-HX.dot(z));
  if(x.lengthSq()<1e-4)x.set(0,0,1).addScaledVector(z,-z.z);x.normalize();const y=new THREE.Vector3().crossVectors(z,x);
  const wq=new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(x,y,z));
  bone.parent.updateWorldMatrix(true,false);const pq=bone.parent.getWorldQuaternion(new THREE.Quaternion());
  bone.quaternion.copy(pq.invert().multiply(wq));bone.updateWorldMatrix(false,true);
}
function pose(mo,P,sg,gik,props){
  const {B,rest,pivot,inner,hipC,torso0,L,s}=R3,front=!!mo.front,pk=mo.pk||{};
  for(const [b,q] of rest)b.quaternion.copy(q);
  inner.position.copy(hipC).multiplyScalar(-1);
  const H3=to3(P.H,front);pivot.position.copy(H3);
  if(front)pivot.quaternion.identity();
  else{const t=P.t*Math.PI/180;pivot.quaternion.setFromUnitVectors(torso0,new THREE.Vector3(0,Math.sin(t),Math.cos(t)))}
  pivot.updateMatrixWorld(true);
  const wp=n=>new THREE.Vector3().setFromMatrixPosition(B[n].matrixWorld);
  const dir3=(a,b)=>front?new THREE.Vector3(b[0]-a[0],a[1]-b[1],0):new THREE.Vector3(0,a[1]-b[1],b[0]-a[0]);
  const J={};
  if(!front){
    for(const [side,tk,kk] of [['R','A','k'],['L','A2','k2']]){
      const hip=to2(wp('DEF-thigh'+side)),tgt=P[tk]||P.A;
      const [K,An]=gik(hip,tgt,L.th/s,L.sh/s,pk[kk]||pk.k||'f',kk+'3',sg);
      const dk=dir3(hip,K),da=dir3(K,An);
      if(props&&props.includes('stance')){/* feet a bit wider: tilt the whole leg out to its own side */
        const sd=Math.sign(wp('DEF-thigh'+side).x-(wp('DEF-thighR').x+wp('DEF-thighL').x)/2)||1,q=new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0,0,1),.13*sd);
        if(Math.sign(new THREE.Vector3(0,-1,0).applyQuaternion(q).x)!==sd)q.setFromAxisAngle(new THREE.Vector3(0,0,1),-.13*sd);dk.applyQuaternion(q);da.applyQuaternion(q)}
      if(mo.lh){/* legs out in front: fixed knee hinge so the legs never roll */
        const h=new THREE.Vector3(mo.lh,0,0).applyQuaternion(pivot.quaternion);
        for(const n of ['DEF-thigh'+side,'DEF-thigh'+side+'001'])aimH(B[n],dk,h);for(const n of ['DEF-shin'+side,'DEF-shin'+side+'001'])aimH(B[n],da,h)}
      else{      aim(B['DEF-thigh'+side],B['DEF-thigh'+side+'001'],dk);aim(B['DEF-thigh'+side+'001'],B['DEF-shin'+side],dk);
      aim(B['DEF-shin'+side],B['DEF-shin'+side+'001'],da);aim(B['DEF-shin'+side+'001'],B['DEF-foot'+side],da);}
      const fv=(side==='L'&&P.fa2!==undefined)?P.fa2:(P.fa||0);
      if(mo.frel||(mo.frel2&&side==='L')){/* foot angle relative to the shin: 0 = right angle at the ankle, positive = toes pointed */
        const sz=da.z,sy=da.y,l=Math.hypot(sz,sy)||1,a=-sy/l,b=sz/l,th=fv*Math.PI/180;aim(B['DEF-foot'+side],B['DEF-toe'+side],new THREE.Vector3(0,-a*Math.sin(th)+b*Math.cos(th),a*Math.cos(th)+b*Math.sin(th)))}
      else{const fa=(fv-30)*Math.PI/180;aim(B['DEF-foot'+side],B['DEF-toe'+side],new THREE.Vector3(0,Math.sin(fa),Math.cos(fa)))}
      J[tk]=wp('DEF-foot'+side);if(B['DEF-toe'+side])J['T'+tk]=wp('DEF-toe'+side);
    }
  }
  const arms=front?[['L','W','er',1],['R','W2','el',-1]]:[['R','W','e',0],['L','W2','e2',0]];
  for(const [side,tk,ek,mir] of arms){
    const S=to2(wp('DEF-upper_arm'+side),front);let tgt=P[tk]||P.W;
    if(front){const S0=[P.H[0]+13,P.H[1]-34],w=P.W,k=(L.ua+L.fa)/s/39;const v=[(w[0]-S0[0])*k*(mir||1),(w[1]-S0[1])*k];tgt=[S[0]+v[0],S[1]+v[1]]}
    const [E,G]=gik(S,tgt,L.ua/s,L.fa/s,front?(mir>0?'f':'b'):(pk[ek]||pk.e||'d'),ek+'3',sg);
    const de=dir3(S,E),dg=dir3(E,G);
    if(front){aim(B['DEF-upper_arm'+side],B['DEF-upper_arm'+side+'001'],de);aim(B['DEF-upper_arm'+side+'001'],B['DEF-forearm'+side],de);
      aim(B['DEF-forearm'+side],B['DEF-forearm'+side+'001'],dg);aim(B['DEF-forearm'+side+'001'],B['DEF-hand'+side],dg)}
    else{/* side view: the elbow hinge stays on the body's left-right axis, so the arm never rolls or twists */
      if(props&&(props.includes('wide')||props.includes('wide2')||props.includes('narrow'))){/* grip width: tilt the whole arm out (wide) or in (narrow) around the body's long axis */
        const ax=dir3([0,0],[1,0]).normalize(),c=(wp('DEF-upper_armR').x+wp('DEF-upper_armL').x)/2,sx=wp('DEF-upper_arm'+side).x-c,sd=Math.sign(sx);
        const sh=props.includes('narrow')?-(Math.abs(sx)-.06):props.includes('wide2')?.22:.14,lim=props.includes('wide2')?.97:.8;
        const v=dir3(S,G),vp=v.clone().addScaledVector(ax,-v.dot(ax)),a=Math.asin(Math.min(lim,(Math.abs(sh)/s)/Math.max(1e-6,vp.length())));
        const want=sd*Math.sign(sh),q=new THREE.Quaternion().setFromAxisAngle(ax,a);if(Math.sign(v.clone().applyQuaternion(q).x-v.x)!==want)q.setFromAxisAngle(ax,-a);de.applyQuaternion(q);dg.applyQuaternion(q)}
      if(mo.flare){/* deep bottom: swing the elbow out to the side around the shoulder-hand line, hand stays put */
        const v=dir3(S,G),n=v.clone().normalize(),fold=Math.max(0,1-v.length()/((L.ua+L.fa)/s)),b=Math.min(1.35,fold*mo.flare);
        const c=(wp('DEF-upper_armR').x+wp('DEF-upper_armL').x)/2,sd=Math.sign(wp('DEF-upper_arm'+side).x-c);
        const q=new THREE.Quaternion().setFromAxisAngle(n,b);if(Math.sign(de.clone().applyQuaternion(q).x-de.x)!==sd)q.setFromAxisAngle(n,-b);de.applyQuaternion(q);dg.applyQuaternion(q)}
      if(props&&props.includes('tog')){/* both hands on one handle: swing the whole arm in toward the middle, any body angle */
        const c=(wp('DEF-upper_armR').x+wp('DEF-upper_armL').x)/2,sx=wp('DEF-upper_arm'+side).x-c,v=dir3(S,G),n=new THREE.Vector3(1,0,0).cross(v).normalize();
        const a=Math.asin(Math.min(.95,((Math.abs(sx)-.05)/s)/Math.max(1e-6,v.length())));const q=new THREE.Quaternion().setFromAxisAngle(n,a);
        if(Math.sign(v.clone().applyQuaternion(q).x)!==-Math.sign(sx))q.setFromAxisAngle(n,-a);de.applyQuaternion(q);dg.applyQuaternion(q)}
      if(props&&props.includes('elbout')){/* hands stay put, elbows swing out to the sides of the body */
        const n=dir3(S,G).clone().applyQuaternion(new THREE.Quaternion()).normalize(),v=de.clone().add(dg),nn=v.clone().normalize(),c=(wp('DEF-upper_armR').x+wp('DEF-upper_armL').x)/2,sd=Math.sign(wp('DEF-upper_arm'+side).x-c);
        const q=new THREE.Quaternion().setFromAxisAngle(nn,.55);if(Math.sign(de.clone().applyQuaternion(q).x-de.x)!==sd)q.setFromAxisAngle(nn,-.55);de.applyQuaternion(q);dg.applyQuaternion(q)}
      let h=armHinge(de,dg,side,torso0.clone().applyQuaternion(pivot.quaternion));
      if(mo.flat){/* hands planted: the elbow always folds the same way, so keep the bend axis even when the arm is straight */
        const c=new THREE.Vector3().crossVectors(de.clone().normalize(),dg.clone().normalize());if(c.lengthSq()>1e-8)h=c.normalize()}
      for(const n of ['DEF-upper_arm'+side,'DEF-upper_arm'+side+'001'])aimH(B[n],de,h);for(const n of ['DEF-forearm'+side,'DEF-forearm'+side+'001'])aimH(B[n],dg,h)}
    if(mo.flat&&!front){/* hands flat on the floor: fingers point away from the feet, palm down */
      const fz=mo.fz||Math.sign(G[0]-P.H[0])||1;
      aim(B['DEF-hand'+side],B['ORG-palm02'+side],new THREE.Vector3(0,-.03,fz));
      const h=B['DEF-hand'+side];h.updateWorldMatrix(true,true);const ax=wp('ORG-palm02'+side).sub(wp('DEF-hand'+side)).normalize();
      const k=wp('ORG-palm04'+side).sub(wp('ORG-palm01'+side)),n=new THREE.Vector3().crossVectors(ax,k).multiplyScalar(side==='R'?1:-1);n.addScaledVector(ax,-n.dot(ax)).normalize();
      const T=new THREE.Vector3(0,-1,0);T.addScaledVector(ax,-T.dot(ax)).normalize();const ang=Math.atan2(new THREE.Vector3().crossVectors(n,T).dot(ax),n.dot(T));
      if(Math.abs(ang)>.05){const tw=B['DEF-forearm'+side+'001'];const rot=(b,a,v)=>{b.updateWorldMatrix(true,false);const r=new THREE.Quaternion().setFromAxisAngle(v,a);const wq=b.getWorldQuaternion(new THREE.Quaternion());const pq=b.parent.getWorldQuaternion(new THREE.Quaternion());b.quaternion.copy(pq.invert().multiply(r.multiply(wq)));b.updateWorldMatrix(false,true)};
        if(tw){const fa=dg.clone().normalize();rot(tw,ang*.5,fa)}aim(h,B['ORG-palm02'+side],new THREE.Vector3(0,-.03,fz));
        h.updateWorldMatrix(true,true);const ax2=wp('ORG-palm02'+side).sub(wp('DEF-hand'+side)).normalize(),k2=wp('ORG-palm04'+side).sub(wp('ORG-palm01'+side)),n2=new THREE.Vector3().crossVectors(ax2,k2).multiplyScalar(side==='R'?1:-1);
        n2.addScaledVector(ax2,-n2.dot(ax2)).normalize();const T2=new THREE.Vector3(0,-1,0);T2.addScaledVector(ax2,-T2.dot(ax2)).normalize();rot(h,Math.atan2(new THREE.Vector3().crossVectors(n2,T2).dot(ax2),n2.dot(T2)),ax2)}}
    else aim(B['DEF-hand'+side],B['ORG-palm02'+side],dg);
    J[tk]=to3(G,front).setX(front?to3(G,front).x:wp('DEF-hand'+side).x);J['E'+tk]=wp('DEF-forearm'+side);
  }
  if(P.hd&&!front){const ax=new THREE.Vector3(1,0,0);for(const n of ['DEF-spine004','DEF-spine005']){const b=B[n];if(!b)continue;
    b.updateWorldMatrix(true,false);const wq=b.getWorldQuaternion(new THREE.Quaternion());const r=new THREE.Quaternion().setFromAxisAngle(ax,-P.hd*.5*Math.PI/180);
    const pq=b.parent.getWorldQuaternion(new THREE.Quaternion());b.quaternion.copy(pq.invert().multiply(r.multiply(wq)));b.updateWorldMatrix(false,true)}}
  if(mo.palm==='in'&&!front)for(const side of ['R','L']){/* palms facing the body, thumbs up (running) */
    const h=B['DEF-hand'+side];h.updateWorldMatrix(true,true);const ax=wp('ORG-palm02'+side).sub(wp('DEF-hand'+side)).normalize();
    const k=wp('ORG-palm04'+side).sub(wp('ORG-palm01'+side));k.addScaledVector(ax,-k.dot(ax)).normalize();
    const T=new THREE.Vector3(0,-1,0);T.addScaledVector(ax,-T.dot(ax));if(T.lengthSq()<1e-4)continue;T.normalize();
    const ang=Math.atan2(new THREE.Vector3().crossVectors(k,T).dot(ax),k.dot(T));
    const rot=(b,a)=>{b.updateWorldMatrix(true,false);const r=new THREE.Quaternion().setFromAxisAngle(ax,a);const wq=b.getWorldQuaternion(new THREE.Quaternion());const pq=b.parent.getWorldQuaternion(new THREE.Quaternion());b.quaternion.copy(pq.invert().multiply(r.multiply(wq)));b.updateWorldMatrix(false,true)};
    const tw=B['DEF-forearm'+side+'001'];if(tw){rot(tw,ang*.6);rot(h,ang*.4)}else rot(h,ang)}
  const barGrip=!front&&props&&props.some(t=>/^(bar|pbar|lbar)(@W)?(:|$)/.test(t));
  if(barGrip)for(const side of ['R','L']){/* turn each hand so its knuckles line up with the bar */
    const h=B['DEF-hand'+side];h.updateWorldMatrix(true,true);const ax=wp('ORG-palm02'+side).sub(wp('DEF-hand'+side)).normalize();
    const k=wp('ORG-palm04'+side).sub(wp('ORG-palm01'+side));k.addScaledVector(ax,-k.dot(ax)).normalize();
    const X=new THREE.Vector3(1,0,0);X.addScaledVector(ax,-X.dot(ax));if(X.lengthSq()>1e-4){X.normalize();if(k.dot(X)<0)X.negate();
      let ang=Math.atan2(new THREE.Vector3().crossVectors(k,X).dot(ax),k.dot(X));
      if(mo.sup){ang+=Math.PI;if(ang>Math.PI)ang-=2*Math.PI}
      const tw=B['DEF-forearm'+side+'001'],rot=(b,a)=>{b.updateWorldMatrix(true,false);const r=new THREE.Quaternion().setFromAxisAngle(ax,a);const wq=b.getWorldQuaternion(new THREE.Quaternion());const pq=b.parent.getWorldQuaternion(new THREE.Quaternion());b.quaternion.copy(pq.invert().multiply(r.multiply(wq)));b.updateWorldMatrix(false,true)};
      if(mo.sup&&tw){rot(tw,ang*.6);rot(h,ang*.4)}else rot(h,ang)}}
  const curl=mo.grip!==undefined?mo.grip:1;
  if(curl>0)for(const side of ['R','L']){
    const ax=wp('ORG-palm04'+side).sub(wp('ORG-palm01'+side)).normalize();if(side==='L')ax.negate();
    for(const f of ['f_index','f_middle','f_ring','f_pinky'])for(const k of ['01','02','03']){const b=B['DEF-'+f+k+side];if(!b)continue;
      b.updateWorldMatrix(true,false);const wq=b.getWorldQuaternion(new THREE.Quaternion());const r=new THREE.Quaternion().setFromAxisAngle(ax,CURLSIGN*curl*(k==='01'?1.25:1.35));
      const pq=b.parent.getWorldQuaternion(new THREE.Quaternion());b.quaternion.copy(pq.invert().multiply(r.multiply(wq)));b.updateWorldMatrix(false,true)}
    for(const k of ['02','03']){const b=B['DEF-thumb'+k+side];if(!b)continue;b.updateWorldMatrix(true,false);const wq=b.getWorldQuaternion(new THREE.Quaternion());const r=new THREE.Quaternion().setFromAxisAngle(ax,CURLSIGN*curl*.6);const pq=b.parent.getWorldQuaternion(new THREE.Quaternion());b.quaternion.copy(pq.invert().multiply(r.multiply(wq)));b.updateWorldMatrix(false,true)}
  }
  if(barGrip){const fist=sd=>{const v=new THREE.Vector3();let n=0;for(const f of ['f_middle','f_ring'])for(const k of ['01','02','03']){const b=B['DEF-'+f+k+sd];if(b){v.add(wp('DEF-'+f+k+sd));n++}}return v.multiplyScalar(1/n)};
    J.fR=fist('R');J.fL=fist('L');J.grip=J.fR.clone().add(J.fL).multiplyScalar(.5)}
  J.S=wp('DEF-upper_armR').add(wp('DEF-upper_armL')).multiplyScalar(.5);
  J.H=wp('DEF-thighR').add(wp('DEF-thighL')).multiplyScalar(.5);
  J.head=wp('DEF-spine006');J.up=new THREE.Vector3(0,1,0).applyQuaternion(pivot.quaternion);
  J.fwd=new THREE.Vector3(0,0,1).applyQuaternion(pivot.quaternion);
  return J;
}
/* Equipment as simple 3D shapes, from the same prop tokens as the flat guide */
const MAT={eq:new THREE.MeshStandardMaterial({color:0x6c6c78,roughness:.6}),pc:new THREE.MeshStandardMaterial({color:0xff8a3d,roughness:.45,metalness:.2}),
  dark:new THREE.MeshStandardMaterial({color:0x34343c,roughness:.8}),band:new THREE.MeshStandardMaterial({color:0x3fe3cf,roughness:.5}),
  bag:new THREE.MeshStandardMaterial({color:0xb0394e,roughness:.7}),steel:new THREE.MeshStandardMaterial({color:0xb9bcc6,roughness:.3,metalness:.8}),
  floor:new THREE.MeshStandardMaterial({color:0x2b2b33,roughness:1})};
function cyl(r,len,mat){return new THREE.Mesh(new THREE.CylinderGeometry(r,r,len,24),mat)}
function rod(a,b,r,mat){const m=cyl(r,a.distanceTo(b),mat);m.position.copy(a).add(b).multiplyScalar(.5);m.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),b.clone().sub(a).normalize());return m}
function box(x0,x1,y0,y1,z0,z1,mat){const m=new THREE.Mesh(new THREE.BoxGeometry(Math.abs(x1-x0),Math.abs(y1-y0),Math.abs(z1-z0)),mat);m.position.set((x0+x1)/2,(y0+y1)/2,(z0+z1)/2);return m}
function buildProps(mo,P,props,J,nofloor){
  const G=R3.props,{s}=R3,front=!!mo.front;G.traverse(o=>{if(o.isMesh)o.geometry.dispose()});G.clear();
  const p3=(x,y)=>to3([x,y],front),Y=y=>p3(0,y).y,Z=x=>p3(x,0).z;
  if(!mo.nofloor&&!nofloor){if(!MAT.fl){const c=document.createElement('canvas');c.width=c.height=256;const x=c.getContext('2d'),g=x.createRadialGradient(128,128,10,128,128,128);g.addColorStop(0,'rgba(70,70,84,1)');g.addColorStop(.6,'rgba(52,52,62,.85)');g.addColorStop(1,'rgba(40,40,48,0)');x.fillStyle=g;x.fillRect(0,0,256,256);const t=new THREE.CanvasTexture(c);t.colorSpace=THREE.SRGBColorSpace;MAT.fl=new THREE.MeshBasicMaterial({map:t,transparent:true,depthWrite:false})}
    const f=new THREE.Mesh(new THREE.CircleGeometry(1.25,48),MAT.fl);f.rotation.x=-Math.PI/2;f.position.set(0,0,J.H.z);f.userData.skip=1;G.add(f)}
  const hands=(P.W2&&!front&&props.some(t=>/^(db|kb)@W$/.test(t))&&P.W2[1]>P.W[1]-60&&Math.hypot(P.W2[0]-P.W[0],P.W2[1]-P.W[1])>10?[J.W]:[J.W,J.W2]).filter(Boolean);
  for(const tok of props){
    const m=tok.match(/^(\w+)(?:@(\w+))?(?::([\d.,-]+))?$/);if(!m)continue;
    const n=m[1],a=(m[3]||'').split(',').map(Number),at=m[2];
    const pos=at==='Sn'?J.S.clone().addScaledVector(J.fwd,-.045).addScaledVector(J.up,.075):at==='Sb'?J.S.clone().addScaledVector(J.fwd,-.09).addScaledVector(J.up,.03):at==='H'?J.H.clone().addScaledVector(J.up,.12):null;
    if(n==='bar'){const c=pos||(J.grip?J.grip.clone().setX(0):hands[0].clone().add(hands[1]||hands[0]).multiplyScalar(.5));if(front)c.copy(hands[0]);
      const ax=new THREE.Vector3(1,0,0);const g=new THREE.Group();g.add(rod(c.clone().addScaledVector(ax,-.95),c.clone().addScaledVector(ax,.95),.016,MAT.steel));
      for(const sx of[-1,1]){const p=cyl(.2,.05,MAT.pc);p.position.copy(c).addScaledVector(ax,sx*.72);p.rotation.z=Math.PI/2;g.add(p)}G.add(g)}
    else if(n==='lbar'){const h0=J.fR||hands[0],h1=J.fL||hands[1];if(h1){const m=h0.clone().add(h1).multiplyScalar(.5),d=new THREE.Vector3(Math.sign(h1.x-h0.x)||1,0,0);G.add(rod(new THREE.Vector3(h0.x,m.y,m.z).addScaledVector(d,-.22),new THREE.Vector3(h1.x,m.y,m.z).addScaledVector(d,.22),.014,MAT.steel))}}
    else if(n==='dbh'){const c=hands[0].clone().add(hands[1]||hands[0]).multiplyScalar(.5).add(new THREE.Vector3(0,.04,0));const ax=new THREE.Vector3(1,0,0);G.add(rod(c.clone().addScaledVector(ax,-.14),c.clone().addScaledVector(ax,.14),.017,MAT.steel));for(const sx of[-1,1]){const p=cyl(.065,.07,MAT.pc);p.position.copy(c).addScaledVector(ax,sx*.12);p.rotation.z=Math.PI/2;G.add(p)}}
    else if(n==='kb1'){const c=hands[0].clone().add(hands[1]||hands[0]).multiplyScalar(.5);const b=new THREE.Mesh(new THREE.SphereGeometry(.088,24,16),MAT.pc);b.position.copy(c).add(new THREE.Vector3(0,-.12,0));G.add(b);const t=new THREE.Mesh(new THREE.TorusGeometry(.055,.014,8,20,Math.PI),MAT.pc);t.position.copy(c).add(new THREE.Vector3(0,-.07,0));G.add(t)}
    else if(n==='db1'){const c=hands[0].clone().add(hands[1]||hands[0]).multiplyScalar(.5);const ax=new THREE.Vector3(0,1,0);G.add(rod(c.clone().addScaledVector(ax,-.1),c.clone().addScaledVector(ax,.1),.017,MAT.steel));for(const sy of[-1,1]){const p=cyl(.06,.06,MAT.pc);p.position.copy(c).addScaledVector(ax,sy*.1);G.add(p)}}
    else if(n==='db'||n==='kb'||n==='handle'){
      const list=at==='W1'?[J.W]:(front||!at||at==='W')?hands:[pos];
      for(const h of list){if(!h)continue;
        if(n==='db'){let ax;if(front)ax=new THREE.Vector3(0,0,1);else if(props.includes('hammer')){const E=h===J.W2?J.EW2:J.EW;const fd=E?h.clone().sub(E).normalize():new THREE.Vector3(0,-1,0);ax=fd.clone().cross(new THREE.Vector3(1,0,0)).normalize();if(ax.z<0)ax.negate()}else{const e=Math.min(1,Math.max(0,(h.y-(J.H.y-.05))/.3)),k=e*e*(3-2*e);ax=new THREE.Vector3(k,0,1-k).normalize()}G.add(rod(h.clone().addScaledVector(ax,-.12),h.clone().addScaledVector(ax,.12),.017,MAT.steel));for(const sx of[-1,1]){const p=cyl(.055,.07,MAT.pc);p.position.copy(h).addScaledVector(ax,sx*.1);p.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),ax);G.add(p)}}
        else if(n==='kb'){const b=new THREE.Mesh(new THREE.SphereGeometry(.1,24,16),MAT.pc);b.position.copy(h).add(new THREE.Vector3(0,-.12,0));G.add(b);const t=new THREE.Mesh(new THREE.TorusGeometry(.055,.014,8,20,Math.PI),MAT.pc);t.position.copy(h).add(new THREE.Vector3(0,-.07,0));t.rotation.y=Math.PI/2;G.add(t)}
        else{const hh=a.length>1?p3(a[0],a[1]).setX(h.x):h;G.add(rod(hh.clone().add(new THREE.Vector3(-.07,0,0)),hh.clone().add(new THREE.Vector3(.07,0,0)),.02,MAT.pc))}
      }}
    else if(n==='cable'||n==='band'){const an=p3(a[0],a[1]);for(const h of hands){if(!h)continue;const e=an.clone();if(!front)e.x=h.x;else{const c=J.H.x,d=Math.abs(an.x-c)||.08,sd=Math.sign(h.x-c)||1;e.x=c+(n==='cable'?-sd:sd)*d}G.add(rod(h,e,n==='band'?.008:.005,n==='band'?MAT.band:MAT.steel))}
      if(n==='cable'){const pu=new THREE.Mesh(new THREE.SphereGeometry(.035,12,8),MAT.eq);pu.position.copy(an);G.add(pu);if(front){const p2=pu.clone();p2.position.x=2*J.H.x-an.x;G.add(p2)}}}
    else if(n==='bench'||n==='seat'){const w=n==='bench'?.16:.2;G.add(box(-w,w,Y(a[1])-.06,Y(a[1]),Z(a[0]),Z(a[2]),MAT.dark));for(const z of (n==='bench'?[Z(a[0])+.06,Z(a[2])-.06]:[(Z(a[0])+Z(a[2]))/2]))G.add(box(-.03,.03,0,Y(a[1])-.06,z-.03,z+.03,MAT.eq))}
    else if(n==='dbars'){for(const h of hands){G.add(rod(new THREE.Vector3(h.x,Y(a[1]),Z(a[0])-.15),new THREE.Vector3(h.x,Y(a[1]),Z(a[2])+.15),.02,MAT.steel))}}
    else if(n==='pbar'){const y=J.grip?J.grip.y:Y(a[1]),z=J.grip?J.grip.z:Z(100);G.add(rod(new THREE.Vector3(-.7,y,z),new THREE.Vector3(.7,y,z),.016,MAT.steel))}
    else if(n==='table'){G.add(box(-.45,.45,Y(a[1])-.035,Y(a[1]),Z(a[0]),Z(a[2]),MAT.dark));for(const x of[-.4,.4])for(const z of[Z(a[0])+.02,Z(a[2])-.06])G.add(box(x-.02,x+.02,0,Y(a[1])-.035,z,z+.04,MAT.eq))}
    else if(n==='rower'){/* seat under the hips, foot stretcher, flywheel housing and chain to the handle */
      const sy=Math.max(.1,J.H.y-.09);G.add(box(-.15,.15,.05,sy,J.H.z-.14,J.H.z+.14,MAT.dark));
      if(J.A&&J.TA){/* foot plate flat against the soles */const a0=J.A2&&J.TA2?J.A.clone().add(J.A2).multiplyScalar(.5):J.A,t0=J.A2&&J.TA2?J.TA.clone().add(J.TA2).multiplyScalar(.5):J.TA;
        const d=t0.clone().sub(a0).normalize(),n=new THREE.Vector3(1,0,0).cross(d).normalize();if(n.z<0)n.negate();
        const fp=new THREE.Mesh(new THREE.BoxGeometry(.36,.3,.025),MAT.eq);fp.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(1,0,0),d,n));
        fp.position.copy(a0.clone().lerp(t0,.45)).addScaledVector(n,.06);G.add(fp);G.add(box(-.04,.04,.04,fp.position.y,fp.position.z-.03,fp.position.z+.03,MAT.eq))}
      const wz=Z(a[0]||168),wy=Y(a[1]||118);const fw=cyl(.2,.22,MAT.dark);fw.rotation.z=Math.PI/2;fw.position.set(0,wy,wz);G.add(fw);G.add(box(-.06,.06,.05,wy,wz-.04,wz+.04,MAT.eq));
      const h0=hands[0],h1=hands[1]||hands[0],hc=h0.clone().add(h1).multiplyScalar(.5);G.add(rod(new THREE.Vector3(-.24,hc.y,hc.z),new THREE.Vector3(.24,hc.y,hc.z),.016,MAT.pc));G.add(rod(hc,new THREE.Vector3(0,wy,wz),.006,MAT.steel))}
    else if(n==='ellip'){/* elliptical: base, a pad under each foot, a column and long handle arms */
      G.add(box(-.2,.2,0,.06,Z(60),Z(152),MAT.dark));G.add(box(-.07,.07,0,Y(66),Z(146),Z(156),MAT.eq));G.add(box(-.16,.16,Y(70),Y(62),Z(144),Z(158),MAT.dark));
      for(const f of [J.A,J.A2]){if(!f)continue;G.add(box(f.x-.07,f.x+.07,Math.max(.06,f.y-R3.L.ankle-.03),Math.max(.09,f.y-R3.L.ankle),f.z-.06,f.z+.2,MAT.eq))}
      for(const h of hands){if(!h)continue;G.add(rod(h,new THREE.Vector3(h.x,Y(118),Z(150)),.018,MAT.steel))}}
    else if(n==='rail'||n==='tread'){G.add(box(-.18,.18,0,.05,Z(n==='rail'?a[0]:54),Z(n==='rail'?a[2]:150),MAT.dark))}
    else if(n==='door'){G.add(box(-.45,-.38,0,2.1,Z(a[0]),Z(a[0])+.08,MAT.eq));G.add(box(.38,.45,0,2.1,Z(a[0]),Z(a[0])+.08,MAT.eq))}
    else if(n==='mill'){const f=P.mc?((Math.atan2(P.mc[1],P.mc[0])/(2*Math.PI))%1+1)%1:0;
      for(let j=-2;j<=4;j++){const top=123.4-j*13+f*13;let x0=102+j*22-f*22,x1=x0+22;x0=Math.max(x0,74);x1=Math.min(x1,138);if(x1-x0<.5||top>141.5)continue;
        {const la=R3.L.ankle;G.add(box(-.26,.26,Math.max(0,Y(top+13)-la),Y(top)-la,Z(x0),Z(x1),MAT.dark))}}
      G.add(box(-.3,.3,0,Y(128),Z(138),Z(146),MAT.eq));
      for(const sx of[-1,1]){G.add(rod(new THREE.Vector3(sx*.3,Y(128),Z(142)),new THREE.Vector3(sx*.3,Y(80),Z(142)),.018,MAT.steel));G.add(rod(new THREE.Vector3(sx*.3,Y(80),Z(142)),new THREE.Vector3(sx*.3,Y(82),Z(118)),.018,MAT.steel))}}
    else if(n==='wall'){G.add(box(-.5,.5,0,2.1,Z(a[0])-.06,Z(a[0]),MAT.eq))}
    else if(n==='step'){G.add(box(-.3,.3,0,Y(a[1]),Z(a[0]),Z(a[2]),MAT.dark))}
    else if(n==='bag'){const b=cyl(.17,1.05,MAT.bag);b.position.set(0,Y(57),Z(146));G.add(b);G.add(rod(new THREE.Vector3(0,Y(22),Z(146)),new THREE.Vector3(0,Y(0),Z(146)),.006,MAT.steel))}
    else if(n==='pedal'){const t=new THREE.Mesh(new THREE.TorusGeometry(12*s,.012,8,32),MAT.eq);t.position.set(0,Y(a[1]),Z(a[0]));t.rotation.y=Math.PI/2;G.add(t);G.add(box(-.03,.03,0,Y(a[1]),Z(a[0])-.02,Z(a[0])+.02,MAT.eq))}
    else if(n==='platform'){/* sled plate parallel to the back rest */const A=J.A,th=-(P.t-90)*Math.PI/180;const pl=box(-.25,.25,-.25,.25,-.015,.015,MAT.eq);pl.rotation.x=th;pl.position.copy(A).addScaledVector(new THREE.Vector3(0,-Math.sin(th),Math.cos(th)),.075);G.add(pl)}
    else if(n==='backrest'){const a1=J.H.clone().addScaledVector(J.fwd,-.14).addScaledVector(J.up,-.08),a2=J.S.clone().addScaledVector(J.fwd,-.14).addScaledVector(J.up,.12);const r=rod(a1,a2,.1,MAT.dark);r.scale.set(2.2,1,.6);G.add(r)}
    else if(n==='rope'){const h=hands,th=J.ropeA!==undefined?J.ropeA:(J.H.y>R3.hipC.y+.05?Math.PI:0);const c=J.H.clone().addScaledVector(J.up,.32),R=1.28;
      const apex=c.clone().add(new THREE.Vector3(0,Math.cos(th)*R,Math.sin(th)*R*.55));if(apex.y<.01)apex.y=.01;
      const mid=k=>h[k].clone().lerp(apex,.55).add(new THREE.Vector3(h[k].x*.6,0,0));
      const crv=new THREE.CatmullRomCurve3([h[0],mid(0),apex,mid(1)||mid(0),h[1]||h[0]]);G.add(new THREE.Mesh(new THREE.TubeGeometry(crv,40,.006,6),MAT.band))}
  }
}
function _unused(J){
  const {B}=R3,b=new THREE.Box3();
  for(const k in B){if(/^DEF-/.test(k))b.expandByPoint(new THREE.Vector3().setFromMatrixPosition(B[k].matrixWorld))}
  b.expandByPoint(J.head.clone().addScaledVector(J.up,.16));
  R3.props.updateMatrixWorld(true);
  R3.props.traverse(o=>{if(o.isMesh&&!o.userData.skip){o.geometry.computeBoundingBox();const bb=o.geometry.boundingBox.clone().applyMatrix4(o.matrixWorld);bb.min.x=Math.max(bb.min.x,-.5);bb.max.x=Math.min(bb.max.x,.5);b.union(bb)}});
  return b.expandByScalar(.08);
}
/* Render start and finish from a 3/4 side angle, same scale for both. Returns two PNG data URLs. */
function pts(J){
  const {B}=R3,p=[];
  for(const k in B){if(/^DEF-/.test(k))p.push(new THREE.Vector3().setFromMatrixPosition(B[k].matrixWorld))}
  p.push(J.head.clone().addScaledVector(J.up,.16));
  R3.props.updateMatrixWorld(true);
  R3.props.traverse(o=>{if(o.isMesh&&!o.userData.skip){o.geometry.computeBoundingBox();const b=o.geometry.boundingBox;for(const x of[b.min.x,b.max.x])for(const y of[b.min.y,b.max.y])for(const z of[b.min.z,b.max.z])p.push(new THREE.Vector3(x,y,z).applyMatrix4(o.matrixWorld))}});
  return p;
}
export async function renderGuide3D(modelUrl,mo,A,Bp,props,sg,gik){
  await setup(modelUrl);
  const front=!!mo.front;
  {const a={fixed:{},probe:[]},b={fixed:{},probe:[]};pose(mo,A,a,gik);pose(mo,Bp,b,gik);sg={fixed:{},probe:[]};for(const x of a.probe){const y=b.probe.find(q=>q.key===x.key);sg.fixed[x.key]=(y&&y.d<x.d)?y.sign:x.sign}}
  const yaw=(YAW!==null?YAW:(front?20:62))*Math.PI/180,pitch=10*Math.PI/180;
  const dir=new THREE.Vector3(front?Math.sin(yaw):-Math.sin(yaw),Math.sin(pitch),Math.cos(yaw)).normalize();
  const cam=new THREE.OrthographicCamera(-1,1,1,-1,.1,60);cam.position.copy(dir).multiplyScalar(20);cam.lookAt(0,0,0);cam.updateMatrixWorld();
  const inv=cam.matrixWorldInverse,shots=[];
  for(const P of [A,Bp]){const J=pose(mo,P,sg,gik,props);buildProps(mo,P,props,J);
    const b=new THREE.Box3();for(const p of pts(J))b.expandByPoint(p.clone().applyMatrix4(inv));shots.push({P,b})}
  let span=0;for(const s of shots){const z=s.b.getSize(new THREE.Vector3());span=Math.max(span,z.x,z.y)}
  span+=.25;const out=[],px=560;
  for(const sh of shots){
    const J=pose(mo,sh.P,sg,gik,props);buildProps(mo,sh.P,props,J);
    const c=sh.b.getCenter(new THREE.Vector3()),h=span/2;
    cam.left=c.x-h;cam.right=c.x+h;cam.top=c.y+h;cam.bottom=c.y-h;cam.updateProjectionMatrix();
    R3.renderer.setSize(px,px,false);R3.renderer.setClearColor(0x000000,0);
    R3.renderer.render(R3.scene,cam);out.push(R3.renderer.domElement.toDataURL('image/png'));
  }
  return out;
}

/* Loop timing: holds at start and finish for lifts, smooth sine for cyclic cardio, keyframes for multi-step moves, circles for pedalling */
export function timeline(mo,gpose){
  const ease=x=>x<.5?2*x*x:1-((-2*x+2)**2)/2;
  const front=!!mo.front,A=mo.A,Bp=mo.B,K=mo.K||null;const T=mo.period||(mo.loop==='sine'?1.0:3.2);
  return function poseAt(t){
    if(mo.cycle){const ph=t/T*2*Math.PI,c=mo.cycle.c,rr=mo.cycle.r;const P=Object.assign({},A);P.A=[c[0]+rr*Math.cos(ph),c[1]+rr*Math.sin(ph)];P.A2=[c[0]-rr*Math.cos(ph),c[1]-rr*Math.sin(ph)];return{P}}
    if(mo.rope){const ph=(t/T)%1,th=ph*2*Math.PI;const e=(1-Math.cos(th))/2;return{P:gpose(A,Bp,e,front),ropeA:th}}
    if(K&&mo.Ks){const n=K.length,u=((t/T)%n+n)%n,i=Math.floor(u),f=u-i,q=[K[(i-1+n)%n],K[i],K[(i+1)%n],K[(i+2)%n]];
      const cr=(a,b,c,d)=>.5*((2*b)+(-a+c)*f+(2*a-5*b+4*c-d)*f*f+(-a+3*b-3*c+d)*f*f*f);const o={};
      for(const k in q[1]){const v=q.map(x=>x[k]);o[k]=Array.isArray(v[1])?v[1].map((_,j)=>cr(v[0][j],v[1][j],v[2][j],v[3][j])):cr(...v)}return{P:o}}
    if(K&&mo.Kg){const g=mo.Kg,n=g.length,u=((t/T)%n+n)%n,i=Math.floor(u),f=u-i,hold=.15,e=f<hold?0:ease((f-hold)/(1-hold)),keys=g[i],m=keys.length-1,sv=e*m,j=Math.min(m-1,Math.floor(sv));return{P:gpose(K[keys[j]],K[keys[j+1]],sv-j,front)}}
    if(K){const n=K.length,u=(t/T)%n,i=Math.floor(u),f=u-i,hold=.18,e=f<hold?0:ease((f-hold)/(1-hold));return{P:gpose(K[i],K[(i+1)%n],e,front)}}
    const u=(t/T)%1;
    if(mo.loop==='sine')return{P:gpose(A,Bp,(1-Math.cos(u*2*Math.PI))/2,front)};
    let e;if(u<.12)e=0;else if(u<.45)e=ease((u-.12)/.33);else if(u<.6)e=1;else e=1-ease((u-.6)/.4);
    return{P:gpose(A,Bp,e,front)};
  }

}
/* Live viewer: the model loops through the exercise; drag to orbit, pinch to zoom. */
export async function startViewer(host,modelUrl,mo,props,gik,gpose,opts={}){
  await setup(modelUrl);
  const front=!!mo.front,A=mo.A,Bp=mo.B,K=mo.K||null;
  const sg={fixed:{},probe:[]};{const a={fixed:{},probe:[]},b={fixed:{},probe:[]};pose(mo,A,a,gik,props);pose(mo,Bp,b,gik,props);for(const x of a.probe){const y=b.probe.find(q=>q.key===x.key);sg.fixed[x.key]=(y&&y.d<x.d)?y.sign:x.sign}}
  /* frame the whole movement */
  const box=new THREE.Box3();for(const P of (K||[A,Bp])){const J=pose(mo,P,sg,gik,props);buildProps(mo,P,props,J);for(const p of pts(J))box.expandByPoint(p)}
  const target=box.getCenter(new THREE.Vector3()),rad=box.getSize(new THREE.Vector3()).length()/2;
  const cam=new THREE.PerspectiveCamera(30,1,.05,60);
  let az=(front?20:62)*Math.PI/180,el=12*Math.PI/180,zoom=1;
  /* fit every corner of the movement's box into the starting view, with room for the body's surface around the joints */
  box.expandByScalar(.09);const fitD=()=>{const dir=new THREE.Vector3((front?Math.sin(az):-Math.sin(az))*Math.cos(el),Math.sin(el),Math.cos(az)*Math.cos(el)).normalize(),
      rt=new THREE.Vector3().crossVectors(new THREE.Vector3(0,1,0),dir).normalize(),up=new THREE.Vector3().crossVectors(dir,rt),tn=Math.tan(15*Math.PI/180)/1.03;let d=0;
    for(const x of[box.min.x,box.max.x])for(const y of[box.min.y,box.max.y])for(const z of[box.min.z,box.max.z]){const v=new THREE.Vector3(x,y,z).sub(target),f=v.dot(dir);
      d=Math.max(d,f+Math.abs(v.dot(rt))/tn,f+Math.abs(v.dot(up))/tn)}return d};
  const baseD=fitD();
  const r=R3.renderer,cv=r.domElement;host.innerHTML='';host.appendChild(cv);cv.style.cssText='display:block;width:100%;height:100%;touch-action:none';
  const size=()=>{const w=host.clientWidth||320,h=host.clientHeight||w;r.setPixelRatio(Math.min(2,window.devicePixelRatio||1));r.setSize(w,h,false);cam.aspect=w/h;cam.updateProjectionMatrix()};size();
  const ro=new ResizeObserver(size);ro.observe(host);
  const place=()=>{const d=baseD*zoom;cam.position.set(target.x+(front?Math.sin(az):-Math.sin(az))*Math.cos(el)*d,target.y+Math.sin(el)*d,target.z+Math.cos(az)*Math.cos(el)*d);cam.lookAt(target)};
  const pts2=new Map();let lastD=0;
  cv.onpointerdown=e=>{cv.setPointerCapture(e.pointerId);pts2.set(e.pointerId,[e.clientX,e.clientY]);if(pts2.size===2){const [p,q]=[...pts2.values()];lastD=Math.hypot(p[0]-q[0],p[1]-q[1])}};
  cv.onpointermove=e=>{if(!pts2.has(e.pointerId))return;const o=pts2.get(e.pointerId);
    if(pts2.size===1){az+=(front?-1:1)*(e.clientX-o[0])*.01;el=Math.max(-.15,Math.min(1.2,el+(e.clientY-o[1])*.008))}
    pts2.set(e.pointerId,[e.clientX,e.clientY]);
    if(pts2.size===2){const [p,q]=[...pts2.values()],d=Math.hypot(p[0]-q[0],p[1]-q[1]);if(lastD)zoom=Math.max(.45,Math.min(2.2,zoom*lastD/d));lastD=d}};
  cv.onpointerup=cv.onpointercancel=e=>{pts2.delete(e.pointerId);lastD=0};
  cv.onwheel=e=>{e.preventDefault();zoom=Math.max(.45,Math.min(2.2,zoom*(e.deltaY>0?1.1:.9)))};
  const poseAt=timeline(mo,gpose),T=mo.period||(mo.loop==='sine'?1.0:3.2);
  let raf=0,run=true,paused=false,t0=performance.now(),tp=0,last=0;
  const frame=now=>{raf=requestAnimationFrame(frame);if(document.hidden)return;if(now-last<30)return;last=now;
    if(!paused)tp=Math.max(0,(now-t0)/1000);else t0=now-tp*1000;
    const {P,ropeA}=poseAt(tp);const J=pose(mo,P,sg,gik,props);if(ropeA!==undefined)J.ropeA=ropeA;buildProps(mo,P,props,J);place();r.setClearColor(0x000000,0);r.render(R3.scene,cam)};
  raf=requestAnimationFrame(frame);
  return{stop(){cancelAnimationFrame(raf);ro.disconnect();cv.onpointerdown=cv.onpointermove=cv.onpointerup=cv.onpointercancel=cv.onwheel=null},
    pause(v){paused=v===undefined?!paused:v;return paused},reset(){az=(front?20:62)*Math.PI/180;el=12*Math.PI/180;zoom=1}};
}

export async function renderSequence(modelUrl,mo,props,gik,gpose,n){
  await setup(modelUrl);const front=!!mo.front;
  const sg={fixed:{},probe:[]};{const a={fixed:{},probe:[]},b={fixed:{},probe:[]};pose(mo,mo.A,a,gik,props);pose(mo,mo.B,b,gik,props);for(const x of a.probe){const y=b.probe.find(q=>q.key===x.key);sg.fixed[x.key]=(y&&y.d<x.d)?y.sign:x.sign}}
  const poseAt=timeline(mo,gpose),T=(mo.period||(mo.loop==="sine"?1.0:3.2))*(mo.Kg?mo.Kg.length:mo.K?mo.K.length:1);
  const yaw=(front?20:62)*Math.PI/180,dir=new THREE.Vector3(front?Math.sin(yaw):-Math.sin(yaw),Math.sin(.17),Math.cos(yaw)).normalize();
  const cam=new THREE.OrthographicCamera(-1,1,1,-1,.1,60);cam.position.copy(dir).multiplyScalar(20);cam.lookAt(0,0,0);cam.updateMatrixWorld();
  const frames=[];const box=new THREE.Box3();
  for(let i=0;i<n;i++){const {P,ropeA}=poseAt(T*i/n);const J=pose(mo,P,sg,gik,props);if(ropeA!==undefined)J.ropeA=ropeA;buildProps(mo,P,props,J);for(const p of pts(J))box.expandByPoint(p.clone().applyMatrix4(cam.matrixWorldInverse));frames.push(P)}
  const c=box.getCenter(new THREE.Vector3()),z=box.getSize(new THREE.Vector3()),h=Math.max(z.x,z.y)/2+.1;
  cam.left=c.x-h;cam.right=c.x+h;cam.top=c.y+h;cam.bottom=c.y-h;cam.updateProjectionMatrix();
  const out=[];R3.renderer.setSize(220,220,false);
  for(let i=0;i<n;i++){const {P,ropeA}=poseAt(T*i/n);const J=pose(mo,P,sg,gik,props);if(ropeA!==undefined)J.ropeA=ropeA;buildProps(mo,P,props,J);R3.renderer.setClearColor(0x000000,0);R3.renderer.render(R3.scene,cam);out.push(R3.renderer.domElement.toDataURL('image/png'))}
  return out;
}

/* Muscle map: the same model in its rest pose, front and back, with the trained muscle groups painted red. */
const MID={chest:[1],shoulders:[2],triceps:[3],biceps:[4],forearms:[5],abs:[6],obliques:[7],traps:[8],lats:[9],upperback:[9,8],lowerback:[11],glutes:[12],quads:[13],hamstrings:[14],calves:[15]};
export async function renderMuscles(modelUrl,main,also){
  await setup(modelUrl);const {HU,renderer:r,pivot,inner,rest,props,scene,B}=R3;if(!HU.uMM.value)throw new Error('no map');
  const saved=new Map();for(const [b] of rest){saved.set(b,b.quaternion.clone());b.quaternion.copy(rest.get(b))}
  const pq=pivot.quaternion.clone(),pp=pivot.position.clone(),ip=inner.position.clone();pivot.quaternion.identity();pivot.position.set(0,0,0);inner.position.set(0,0,0);props.visible=false;
  const hi=new Array(16).fill(0);for(const m of also)for(const i of MID[m]||[])hi[i]=2;for(const m of main)for(const i of MID[m]||[])hi[i]=1;
  HU.uHi.value=hi;HU.uHiOn.value=1;
  const cl=new THREE.DirectionalLight(0xffffff,1.6);scene.add(cl);
  const W=260,H=440;r.setPixelRatio(1);r.setSize(W,H,false);
  const cam=new THREE.OrthographicCamera(-.6,.6,.6*H/W,-.6*H/W,.1,30);
  inner.updateMatrixWorld(true);const out=[];
  for(const yaw of [0,Math.PI]){cam.position.set(Math.sin(yaw)*8,.99,Math.cos(yaw)*8);cam.lookAt(0,.99,0);cl.position.copy(cam.position).add(new THREE.Vector3(-2,3,0));
    r.setClearColor(0x000000,0);r.render(scene,cam);out.push(r.domElement.toDataURL('image/png'))}
  scene.remove(cl);HU.uHiOn.value=0;props.visible=true;pivot.quaternion.copy(pq);pivot.position.copy(pp);inner.position.copy(ip);for(const [b,q] of saved)b.quaternion.copy(q);
  return out;
}
