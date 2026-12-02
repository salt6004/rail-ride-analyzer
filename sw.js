// オフラインでも開けるようにする。保存した版をすぐ返し、裏で新しい版を取ってきて次回から使う
const CACHE = 'rra-v1.4.0';
const FILES = ['./', './index.html', './style.css', './core.js', './app.js', './manifest.webmanifest', './icons/icon-192.png', './icons/icon-512.png', './icons/apple-touch-icon.png'];
self.addEventListener('install', e => { e.waitUntil(caches.open(CACHE).then(c => c.addAll(FILES.map(f => new Request(f, { cache: 'reload' })))).then(() => self.skipWaiting())); });
self.addEventListener('activate', e => {
  // 同じ github.io のほかのアプリのキャッシュは消さない
  e.waitUntil(caches.keys().then(keys => Promise.all(keys.filter(k => k.startsWith('rra-') && k !== CACHE).map(k => caches.delete(k)))).then(() => self.clients.claim()));
});
self.addEventListener('fetch', e => {
  const req = e.request;
  if (req.method !== 'GET' || new URL(req.url).origin !== location.origin) return;
  e.respondWith(caches.open(CACHE).then(async cache => {
    const hit = await cache.match(req, { ignoreSearch: true });
    const net = fetch(req).then(res => { if (res.ok) cache.put(req, res.clone()); return res; });
    if (hit) { e.waitUntil(net.catch(() => {})); return hit; }
    try { return await net; }
    catch (err) { if (req.mode === 'navigate') { const idx = await cache.match('./index.html'); if (idx) return idx; } throw err; }
  }));
});
