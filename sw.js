// Network first, so new versions arrive as soon as you're online; everything (incl. the 3D model) is cached so the app works offline.
const CACHE='pulse-v42';
const FILES=['./','index.html','manifest.json','icon-192.png','icon-512.png','guide3d.js','lib/three.module.js','lib/GLTFLoader.js','lib/BufferGeometryUtils.js','body.glb','musclemap.png'];
self.addEventListener('install',e=>{self.skipWaiting();e.waitUntil(caches.open(CACHE).then(c=>c.addAll(FILES)))});
self.addEventListener('activate',e=>e.waitUntil(caches.keys().then(k=>Promise.all(k.filter(n=>n!==CACHE).map(n=>caches.delete(n)))).then(()=>self.clients.claim())));
self.addEventListener('fetch',e=>{
  const u=new URL(e.request.url);
  if(e.request.method!=='GET'||u.origin!==location.origin)return;
  if(/\/(body\.glb|musclemap\.png|lib\/.+\.js)$/.test(u.pathname)){/* big files that rarely change: cache first */
    e.respondWith(caches.match(e.request,{ignoreSearch:true}).then(r=>r||fetch(e.request).then(r=>{if(r.ok){const c=r.clone();caches.open(CACHE).then(x=>x.put(e.request,c))}return r})));return}
  e.respondWith(fetch(e.request).then(r=>{if(r.ok){const c=r.clone();caches.open(CACHE).then(x=>x.put(e.request,c))}return r}).catch(()=>caches.match(e.request,{ignoreSearch:true}).then(r=>r||caches.match('index.html'))));
});
