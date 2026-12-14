/* LoopBack service worker — caches the app shell so the installed app opens
 * instantly and works offline. Map tiles, routing and elevation requests are
 * cross-origin and always go to the network. */

// Bump this AND version.json with every deploy that changes shell files —
// installed clients refresh their cache when the new worker activates, and
// version.json is what the running app compares itself against.
const CACHE = "loopback-v1.5.10";
const SHELL = [
  "./",
  "./index.html",
  "./styles.css",
  "./app.js",
  "./manifest.webmanifest",
  "./vendor/leaflet.css",
  "./vendor/leaflet.js",
  "./vendor/images/marker-icon.png",
  "./vendor/images/marker-icon-2x.png",
  "./vendor/images/marker-shadow.png",
  "./icons/icon-192.png",
  "./icons/icon-512.png",
];

self.addEventListener("install", (e) => {
  e.waitUntil(
    caches
      .open(CACHE)
      .then((c) =>
        // cache: "no-cache" revalidates with the server — without it, addAll
        // can fill the NEW cache with OLD files out of the browser's HTTP
        // cache (GitHub Pages serves max-age=600), silently undoing updates.
        Promise.all(SHELL.map((u) => c.add(new Request(u, { cache: "no-cache" }))))
      )
      .then(() => self.skipWaiting())
  );
});

self.addEventListener("activate", (e) => {
  e.waitUntil(
    caches.keys()
      .then((keys) => Promise.all(keys.filter((k) => k !== CACHE).map((k) => caches.delete(k))))
      .then(() => self.clients.claim())
  );
});

self.addEventListener("fetch", (e) => {
  const url = new URL(e.request.url);
  if (e.request.method !== "GET" || url.origin !== location.origin) return;
  // version.json is the update beacon — it must always come from the network,
  // never from any cache, or the app could not detect that it is stale.
  if (url.pathname.endsWith("/version.json")) return;
  e.respondWith(
    caches.match(e.request, { ignoreSearch: true }).then(
      (hit) =>
        hit ||
        fetch(e.request).then((res) => {
          // Only cache good responses — a 404/500 cached here would be served
          // offline forever.
          if (res.ok) {
            const copy = res.clone();
            caches.open(CACHE).then((c) => c.put(e.request, copy));
          }
          return res;
        })
    )
  );
});
