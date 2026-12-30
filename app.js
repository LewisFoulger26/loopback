/* LoopBack — round-trip run planner.
 *
 * Loop generation, default (OSRM, no key): place a circle of waypoints whose
 * circumference matches the target distance, snap them to the road network,
 * then iteratively rescale the circle until the routed distance lands within
 * tolerance. Candidate loops passing through user-placed "avoid" markers are
 * penalised and re-rolled.
 *
 * With an OpenRouteService key (Settings): uses the foot-walking profile's
 * native round_trip generator with hard avoid_polygons around avoid markers.
 */

"use strict";

// Primary router: FOSSGIS's public OSRM with a true foot profile — routes on
// public footpaths, bridleways, towpaths and park paths as well as streets.
// The OSRM demo server (car network only) is the fallback if it's down.
const OSRM_BASES = [
  { url: "https://routing.openstreetmap.de/routed-foot/route/v1/foot/", name: "OSM walking network" },
  { url: "https://router.project-osrm.org/route/v1/foot/", name: "OSRM (roads only)" },
];
let osrmProviderName = OSRM_BASES[0].name;
// Preferred router: FOSSGIS's public Valhalla — pedestrian costing with HARD
// exclusion of school grounds (polygons) and avoid markers (locations), no key.
const VALHALLA_URL = "https://valhalla1.openstreetmap.de/route";
const ORS_BASE = "https://api.openrouteservice.org/v2/directions/foot-walking/geojson";
const AVOID_RADIUS_M = 45; // a loop passing this close to an avoid marker counts as a hit

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

let map, startMarker, routeLine, rejoinLine, userMarker, accuracyCircle;
let start = null;          // {lat, lng}
let route = null;          // {distance, coords, cumDist, steps, provider}
let avoidPoints = [];      // [{pos: {lat,lng}, marker}]
let avoidMode = false;
let watchId = null;
let simTimer = null;
let voiceOn = true;
let nav = null;            // {idx, preAnnounced, rejoin, offRouteSince, ...}
let orsKey = localStorage.getItem("loopback-ors-key") || "";
let units = localStorage.getItem("loopback-units") || "metric"; // metric | imperial
let turnMarker = null;     // dot on the map at the next manoeuvre
let navTimer = null;       // updates the elapsed-time display each second
let wakeLock = null;       // keeps the phone screen on during a run
let pendingRun = null;     // stats awaiting Save/Discard on the summary panel
let viewedRunLine = null;  // polyline of a saved run being viewed
let viewedRunId = null;
let lastFix = null;        // previous accepted GPS fix, for glitch filtering
let poorGpsWarned = false;
let schoolZones = { key: null, polys: [] }; // cached off-limits-grounds polygons
let zoneLayer = null;      // red no-entry shading for those polygons
let priorityZones = [];    // zones a candidate crossed — force-excluded on retry
let chosenVoice = null;    // best available en-GB speech voice

const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------------------
// Geometry helpers
// ---------------------------------------------------------------------------

const R_EARTH = 6371000;
const toRad = (d) => (d * Math.PI) / 180;
const toDeg = (r) => (r * 180) / Math.PI;

function haversine(a, b) {
  const dLat = toRad(b.lat - a.lat);
  const dLng = toRad(b.lng - a.lng);
  const s =
    Math.sin(dLat / 2) ** 2 +
    Math.cos(toRad(a.lat)) * Math.cos(toRad(b.lat)) * Math.sin(dLng / 2) ** 2;
  return 2 * R_EARTH * Math.asin(Math.sqrt(s));
}

// Point reached by travelling `dist` metres from `p` on bearing `deg`.
function destinationPoint(p, deg, dist) {
  const br = toRad(deg);
  const dr = dist / R_EARTH;
  const lat1 = toRad(p.lat);
  const lng1 = toRad(p.lng);
  const lat2 = Math.asin(
    Math.sin(lat1) * Math.cos(dr) + Math.cos(lat1) * Math.sin(dr) * Math.cos(br)
  );
  const lng2 =
    lng1 +
    Math.atan2(
      Math.sin(br) * Math.sin(dr) * Math.cos(lat1),
      Math.cos(dr) - Math.sin(lat1) * Math.sin(lat2)
    );
  return { lat: toDeg(lat2), lng: toDeg(lng2) };
}

// Distance from point p to segment a-b, using a local flat approximation
// (fine at running scales).
function pointToSegment(p, a, b) {
  const kx = Math.cos(toRad(p.lat)) * 111320; // metres per degree of longitude
  const ky = 110540;                          // metres per degree of latitude
  const ax = (a.lng - p.lng) * kx, ay = (a.lat - p.lat) * ky;
  const bx = (b.lng - p.lng) * kx, by = (b.lat - p.lat) * ky;
  const dx = bx - ax, dy = by - ay;
  const lenSq = dx * dx + dy * dy;
  let t = lenSq ? -(ax * dx + ay * dy) / lenSq : 0;
  t = Math.max(0, Math.min(1, t));
  const cx = ax + t * dx, cy = ay + t * dy;
  return { dist: Math.hypot(cx, cy), t };
}

// Nearest point on a polyline: distance off it + distance along it.
function locateOnCoords(p, coords, cumDist, win) {
  let best = { dist: Infinity, along: 0 };
  for (let i = 0; i < coords.length - 1; i++) {
    if (win && (cumDist[i + 1] < win.min || cumDist[i] > win.max)) continue;
    const seg = pointToSegment(p, coords[i], coords[i + 1]);
    if (seg.dist < best.dist) {
      const segLen = cumDist[i + 1] - cumDist[i];
      best = { dist: seg.dist, along: cumDist[i] + seg.t * segLen };
    }
  }
  return best;
}

const locateOnRoute = (p) => locateOnCoords(p, route.coords, route.cumDist);

// Progress-aware localisation for a run in progress. A loop starts and ends
// at the same spot, so a whole-route nearest match could snap a runner who
// has just set off to the FINAL metres of the route — progress leapt to 100%
// and the run announced completion instantly. Only the stretch near the
// runner's known progress is searched; it widens ahead if they're genuinely
// not on it (shortcut, GPS wobble), but never jumps to the far side.
function locateProgress(p) {
  const from = nav?.maxAlong || 0;
  const base = { min: from - 300, max: from + 800 };
  let hit = locateOnCoords(p, route.coords, route.cumDist, base);
  if (hit.dist > 150) {
    const wider = locateOnCoords(p, route.coords, route.cumDist, {
      min: from - 300,
      max: from + 2500,
    });
    if (wider.dist < hit.dist - 40) hit = wider;
  }
  return hit;
}

function pointAtAlong(along) {
  const { coords, cumDist } = route;
  if (along <= 0) return coords[0];
  if (along >= cumDist.at(-1)) return coords.at(-1);
  let i = 1;
  while (cumDist[i] < along) i++;
  const t = (along - cumDist[i - 1]) / (cumDist[i] - cumDist[i - 1] || 1);
  return {
    lat: coords[i - 1].lat + (coords[i].lat - coords[i - 1].lat) * t,
    lng: coords[i - 1].lng + (coords[i].lng - coords[i - 1].lng) * t,
  };
}

function buildCumDist(coords) {
  const cumDist = [0];
  for (let i = 1; i < coords.length; i++) {
    cumDist.push(cumDist[i - 1] + haversine(coords[i - 1], coords[i]));
  }
  return cumDist;
}

// ---------------------------------------------------------------------------
// Formatting
// ---------------------------------------------------------------------------

const MILE = 1609.344;
const YARD = 0.9144;

// Large distances: "5.13 km" or "3.19 mi" depending on the units setting.
function fmtKm(m) {
  return units === "imperial" ? (m / MILE).toFixed(2) + " mi" : (m / 1000).toFixed(2) + " km";
}

function fmtKmShort(m) {
  return units === "imperial" ? (m / MILE).toFixed(1) + " mi" : (m / 1000).toFixed(1) + " km";
}

// Turn countdowns, rounded like a sat-nav: 50s when far, 10s when close.
function fmtMetres(m) {
  if (units === "imperial") {
    const yd = m / YARD;
    if (yd >= 900) return (m / MILE).toFixed(1) + " mi";
    if (yd >= 100) return Math.round(yd / 50) * 50 + " yd";
    return Math.max(10, Math.round(yd / 10) * 10) + " yd";
  }
  if (m >= 950) return (m / 1000).toFixed(1) + " km";
  if (m >= 100) return Math.round(m / 50) * 50 + " m";
  return Math.max(10, Math.round(m / 10) * 10) + " m";
}

function spokenTurnDist(m) {
  return fmtMetres(m)
    .replace(" yd", " yards").replace(" mi", " miles")
    .replace(" m", " metres").replace(" km", " kilometres");
}

const lowerFirst = (s) => s.charAt(0).toLowerCase() + s.slice(1);

function fmtElapsed(sec) {
  sec = Math.max(0, Math.round(sec));
  const h = Math.floor(sec / 3600);
  const m = Math.floor((sec % 3600) / 60);
  const s = sec % 60;
  return h
    ? `${h}:${String(m).padStart(2, "0")}:${String(s).padStart(2, "0")}`
    : `${m}:${String(s).padStart(2, "0")}`;
}

function fmtPace(distanceM, elapsedS) {
  if (distanceM < 100) return "—";
  const unitM = units === "imperial" ? MILE : 1000;
  return fmtElapsed(elapsedS / (distanceM / unitM)) + (units === "imperial" ? " /mi" : " /km");
}

function fmtDate(iso) {
  const d = new Date(iso);
  const p = (n) => String(n).padStart(2, "0");
  return `${p(d.getDate())}/${p(d.getMonth() + 1)}/${d.getFullYear()} ${p(d.getHours())}:${p(d.getMinutes())}`;
}

// ---------------------------------------------------------------------------
// Saved runs (localStorage)
// ---------------------------------------------------------------------------

const RUNS_KEY = "loopback-runs";

function loadRuns() {
  try {
    return JSON.parse(localStorage.getItem(RUNS_KEY)) || [];
  } catch {
    return [];
  }
}

function persistRuns(runs) {
  localStorage.setItem(RUNS_KEY, JSON.stringify(runs.slice(0, 100)));
  updateRunsBadge();
}

function updateRunsBadge() {
  const n = loadRuns().length;
  const badge = $("runs-count");
  badge.hidden = n === 0;
  badge.textContent = n;
}

// Arrow rotation (degrees clockwise from straight-ahead) per OSRM modifier.
const MODIFIER_ROT = {
  straight: 0, "slight left": -45, left: -90, "sharp left": -135,
  uturn: 180, "sharp right": 135, right: 90, "slight right": 45,
};

// {rot} rotates the arrow; {sym} swaps it for a symbol (roundabout, finish).
function osrmGlyph(step) {
  const t = step.maneuver.type;
  if (t === "roundabout" || t === "rotary") return { sym: "⟳" };
  if (t === "arrive") return { sym: "🏁" };
  if (t === "depart") return { rot: 0 };
  return { rot: MODIFIER_ROT[step.maneuver.modifier] ?? 0 };
}

// ORS instruction type codes → glyphs.
const ORS_GLYPH = {
  0: { rot: -90 }, 1: { rot: 90 }, 2: { rot: -135 }, 3: { rot: 135 },
  4: { rot: -45 }, 5: { rot: 45 }, 6: { rot: 0 }, 7: { sym: "⟳" },
  8: { sym: "⟳" }, 9: { rot: 180 }, 10: { sym: "🏁" }, 11: { rot: 0 },
  12: { rot: -45 }, 13: { rot: 45 },
};

const MODIFIER_TEXT = {
  "sharp left": "sharp left", left: "left", "slight left": "slightly left",
  "sharp right": "sharp right", right: "right", "slight right": "slightly right",
  straight: "straight on", uturn: "around (U-turn)",
};

function stepInstruction(step) {
  const name = step.name ? ` onto ${step.name}` : "";
  const mod = MODIFIER_TEXT[step.maneuver.modifier] || "";
  switch (step.maneuver.type) {
    case "depart":
      return step.name ? `Head off along ${step.name}` : "Head off";
    case "arrive":
      return "You have arrived back at your start point";
    case "roundabout":
    case "rotary": {
      const exit = step.maneuver.exit;
      return exit
        ? `At the roundabout, take exit ${exit}${name}`
        : `Go around the roundabout${name}`;
    }
    case "continue":
    case "new name":
      return mod && mod !== "straight on" ? `Bear ${mod}${name}` : `Continue${name}`;
    case "merge":
      return `Merge ${mod}${name}`;
    case "fork":
      return `At the fork, keep ${mod}${name}`;
    case "end of road":
      return `At the end of the road, turn ${mod}${name}`;
    default:
      if (mod === "around (U-turn)") return `Turn around${name}`;
      if (mod === "straight on") return `Go straight on${name}`;
      return mod ? `Turn ${mod}${name}` : `Continue${name}`;
  }
}

// ---------------------------------------------------------------------------
// Routing providers
// ---------------------------------------------------------------------------

async function fetchRoute(points) {
  const coords = points.map((p) => `${p.lng.toFixed(6)},${p.lat.toFixed(6)}`).join(";");
  const query = "?overview=full&geometries=geojson&steps=true&continue_straight=true";
  let lastError = null;
  for (const base of OSRM_BASES) {
    try {
      const res = await fetch(`${base.url}${coords}${query}`, { signal: AbortSignal.timeout(12000) });
      if (!res.ok) throw new Error(`Routing server error (${res.status})`);
      const data = await res.json();
      if (data.code !== "Ok" || !data.routes?.length) {
        throw new Error("No route found here — try a different start point");
      }
      osrmProviderName = base.name;
      return data.routes[0];
    } catch (err) {
      lastError = err;
    }
  }
  throw lastError;
}

// Fraction of the route on numbered main roads (A-roads weighted fully,
// B-roads at 40%) — used to prefer quieter loops.
function busyWeight(refOrName) {
  if (/(^|[^A-Za-z0-9])A\d+/.test(refOrName)) return 1;
  if (/(^|[^A-Za-z0-9])B\d+/.test(refOrName)) return 0.4;
  return 0;
}

function parseRoute(osrmRoute) {
  const coords = osrmRoute.geometry.coordinates.map(([lng, lat]) => ({ lat, lng }));
  const cumDist = buildCumDist(coords);
  const steps = [];
  let busyM = 0;
  // Steps arrive in route order, so match each manoeuvre to the geometry by
  // scanning forward from the previous one — a loop that revisits a street
  // would otherwise pin a step to the wrong pass.
  let searchFrom = 0;
  const alongOf = (loc) => {
    let bestJ = searchFrom, bestD = Infinity;
    for (let j = searchFrom; j < coords.length; j++) {
      const d = haversine(loc, coords[j]);
      if (d < bestD) { bestD = d; bestJ = j; }
      if (d < 1) break;
    }
    searchFrom = bestJ;
    return cumDist[bestJ];
  };
  for (const leg of osrmRoute.legs) {
    for (const s of leg.steps) {
      busyM += busyWeight(`${s.ref || ""} ${s.name || ""}`) * (s.distance || 0);
    }
    for (const s of leg.steps) {
      // Intermediate waypoint "arrive"/"depart" pairs are artefacts of the
      // loop's shaping points, not real turns — drop them.
      if (s.maneuver.type === "arrive" && leg !== osrmRoute.legs.at(-1)) continue;
      if (s.maneuver.type === "depart" && leg !== osrmRoute.legs[0]) continue;
      const loc = { lat: s.maneuver.location[1], lng: s.maneuver.location[0] };
      steps.push({
        loc,
        along: alongOf(loc),
        instruction: stepInstruction(s),
        type: s.maneuver.type,
        ...osrmGlyph(s),
      });
    }
  }
  return {
    distance: osrmRoute.distance, coords, cumDist, steps,
    busyFrac: osrmRoute.distance ? busyM / osrmRoute.distance : 0,
    provider: osrmProviderName,
  };
}

// Total ascent in metres, from the free Open-Meteo elevation API (no key).
async function fetchAscent(coords) {
  const n = Math.min(80, coords.length);
  const idxs = Array.from({ length: n }, (_, i) =>
    Math.floor((i * (coords.length - 1)) / (n - 1))
  );
  const lats = idxs.map((i) => coords[i].lat.toFixed(5)).join(",");
  const lngs = idxs.map((i) => coords[i].lng.toFixed(5)).join(",");
  const res = await fetch(
    `https://api.open-meteo.com/v1/elevation?latitude=${lats}&longitude=${lngs}`,
    { signal: AbortSignal.timeout(6000) }
  );
  if (!res.ok) throw new Error("elevation unavailable");
  const e = (await res.json()).elevation;
  // light smoothing, then sum the positive deltas
  const sm = e.map((v, i) =>
    i > 0 && i < e.length - 1 ? (e[i - 1] + v + e[i + 1]) / 3 : v
  );
  let ascent = 0;
  for (let i = 1; i < sm.length; i++) {
    const d = sm[i] - sm[i - 1];
    if (d > 0.5) ascent += d;
  }
  return Math.round(ascent);
}

// --- Valhalla (primary, no key) --------------------------------------------

function decodePolyline6(str) {
  let index = 0, lat = 0, lng = 0;
  const coords = [];
  while (index < str.length) {
    let b, shift = 0, result = 0;
    do { b = str.charCodeAt(index++) - 63; result |= (b & 0x1f) << shift; shift += 5; } while (b >= 0x20);
    lat += result & 1 ? ~(result >> 1) : result >> 1;
    shift = 0; result = 0;
    do { b = str.charCodeAt(index++) - 63; result |= (b & 0x1f) << shift; shift += 5; } while (b >= 0x20);
    lng += result & 1 ? ~(result >> 1) : result >> 1;
    coords.push({ lat: lat / 1e6, lng: lng / 1e6 });
  }
  return coords;
}

// Valhalla manoeuvre type codes → arrow glyphs.
const VALHALLA_GLYPH = {
  9: { rot: 45 }, 10: { rot: 90 }, 11: { rot: 135 }, 12: { rot: 180 },
  13: { rot: 180 }, 14: { rot: -135 }, 15: { rot: -90 }, 16: { rot: -45 },
  18: { rot: 45 }, 19: { rot: -45 }, 20: { rot: 45 }, 21: { rot: -45 },
  23: { rot: 45 }, 24: { rot: -45 }, 26: { sym: "⟳" }, 27: { sym: "⟳" },
};

function valhallaBody(points) {
  const locations = points.map((p, i) => ({
    lat: p.lat,
    lon: p.lng,
    type: i === 0 || i === points.length - 1 ? "break" : "through",
  }));
  const body = {
    locations,
    costing: "pedestrian",
    directions_options: { units: "kilometers", language: "en-GB" },
  };
  // Hard-exclude school grounds (as bounding boxes, nearest 20 to keep the
  // request within server limits) and the user's avoid markers.
  if (schoolZones.polys.length || priorityZones.length) {
    const origin = points[0];
    const sorted = [...schoolZones.polys].sort((a, b) => {
      const ca = { lat: (a.bb.minLat + a.bb.maxLat) / 2, lng: (a.bb.minLng + a.bb.maxLng) / 2 };
      const cb = { lat: (b.bb.minLat + b.bb.maxLat) / 2, lng: (b.bb.minLng + b.bb.maxLng) / 2 };
      return haversine(origin, ca) - haversine(origin, cb);
    });
    // Zones a previous candidate actually crossed jump the queue.
    const chosen = [...new Set([...priorityZones, ...sorted])].slice(0, 20);
    body.exclude_polygons = chosen.map(({ bb }) => [
      [bb.minLng, bb.minLat], [bb.maxLng, bb.minLat],
      [bb.maxLng, bb.maxLat], [bb.minLng, bb.maxLat],
      [bb.minLng, bb.minLat],
    ]);
  }
  if (avoidPoints.length) {
    body.exclude_locations = avoidPoints.slice(0, 40).map(({ pos }) => ({ lat: pos.lat, lon: pos.lng }));
  }
  return body;
}

function parseValhallaRoute(data) {
  const trip = data.trip;
  const coords = [];
  const rawSteps = [];
  let busyM = 0;
  for (const leg of trip.legs) {
    let legCoords = decodePolyline6(leg.shape);
    const offset = coords.length > 0 ? coords.length - 1 : 0;
    if (coords.length > 0) legCoords = legCoords.slice(1); // legs share the joint point
    for (const m of leg.maneuvers || []) {
      rawSteps.push({ m, coordIdx: offset + m.begin_shape_index });
    }
    coords.push(...legCoords);
  }
  const cumDist = buildCumDist(coords);
  const steps = [];
  for (let k = 0; k < rawSteps.length; k++) {
    const { m, coordIdx } = rawSteps[k];
    const arriveType = [4, 5, 6].includes(m.type);
    const departType = [1, 2, 3].includes(m.type);
    if (arriveType && k !== rawSteps.length - 1) continue; // waypoint artefacts
    if (departType && k !== 0) continue;
    busyM += busyWeight((m.street_names || []).join(" ")) * (m.length || 0) * 1000;
    const idx = Math.min(coordIdx, coords.length - 1);
    let instruction = (m.instruction || "Continue").replace(/\.$/, "");
    if (arriveType) instruction = "You have arrived back at your start point";
    steps.push({
      loc: coords[idx],
      along: cumDist[idx],
      instruction,
      type: arriveType ? "arrive" : "",
      ...(arriveType ? { sym: "🏁" } : VALHALLA_GLYPH[m.type] || { rot: 0 }),
    });
  }
  const distance = trip.summary.length * 1000;
  return {
    distance, coords, cumDist, steps,
    busyFrac: distance ? busyM / distance : 0,
    provider: "Valhalla walking · hard avoid",
  };
}

// One route call, best engine first: Valhalla (hard exclusions) → OSRM walking
// network → OSRM demo roads.
async function routeBetween(points) {
  try {
    const res = await fetch(VALHALLA_URL, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(valhallaBody(points)),
      signal: AbortSignal.timeout(12000),
    });
    if (res.ok) {
      const data = await res.json();
      if (data.trip?.legs?.length) return parseValhallaRoute(data);
    }
  } catch {
    // Valhalla down or refused — fall back to OSRM
  }
  return parseRoute(await fetchRoute(points));
}

// --- OpenRouteService (optional, key required) -----------------------------

function avoidMultiPolygon() {
  const d = 0.0005; // ~50 m square around each avoid marker
  const rings = avoidPoints.map(({ pos }) => [[
    [pos.lng - d, pos.lat - d], [pos.lng + d, pos.lat - d],
    [pos.lng + d, pos.lat + d], [pos.lng - d, pos.lat + d],
    [pos.lng - d, pos.lat - d],
  ]]);
  // School grounds are hard-excluded on the ORS path too.
  for (const { bb } of schoolZones.polys.slice(0, 20)) {
    rings.push([[
      [bb.minLng, bb.minLat], [bb.maxLng, bb.minLat],
      [bb.maxLng, bb.maxLat], [bb.minLng, bb.maxLat],
      [bb.minLng, bb.minLat],
    ]]);
  }
  return { type: "MultiPolygon", coordinates: rings };
}

async function orsRoundTrip(origin, targetM, seed) {
  const body = {
    coordinates: [[origin.lng, origin.lat]],
    instructions: true,
    options: { round_trip: { length: targetM, points: 4, seed } },
  };
  if (avoidPoints.length || schoolZones.polys.length) {
    body.options.avoid_polygons = avoidMultiPolygon();
  }
  const res = await fetch(ORS_BASE, {
    method: "POST",
    headers: { Authorization: orsKey, "Content-Type": "application/json" },
    body: JSON.stringify(body),
    signal: AbortSignal.timeout(15000),
  });
  if (res.status === 401 || res.status === 403) {
    throw new Error("OpenRouteService rejected the API key — check it in Settings");
  }
  if (!res.ok) throw new Error(`OpenRouteService error (${res.status})`);
  const data = await res.json();
  const feat = data.features?.[0];
  if (!feat) throw new Error("OpenRouteService returned no route here");
  return feat;
}

function parseOrsRoute(feat) {
  const coords = feat.geometry.coordinates.map(([lng, lat]) => ({ lat, lng }));
  const cumDist = buildCumDist(coords);
  const steps = [];
  let busyM = 0;
  for (const seg of feat.properties.segments) {
    for (const s of seg.steps) {
      busyM += busyWeight(s.name || "") * (s.distance || 0);
      const loc = coords[s.way_points[0]];
      steps.push({
        loc,
        along: cumDist[s.way_points[0]],
        instruction:
          s.type === 10 ? "You have arrived back at your start point" : s.instruction,
        type: s.type === 10 ? "arrive" : "",
        ...(ORS_GLYPH[s.type] || { rot: 0 }),
      });
    }
  }
  const distance = feat.properties.summary.distance;
  return {
    distance, coords, cumDist, steps,
    busyFrac: distance ? busyM / distance : 0,
    provider: "OpenRouteService (walking)",
  };
}

// ---------------------------------------------------------------------------
// Loop generation
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// School-grounds avoidance (built in, no key): fetch school/college/nursery
// boundary polygons from the free Overpass API and penalise candidate loops
// that cut through them.
// ---------------------------------------------------------------------------

async function fetchSchoolZones(centre, radiusM) {
  const key = `${centre.lat.toFixed(3)},${centre.lng.toFixed(3)},${Math.round(radiusM)}`;
  if (schoolZones.key === key) return schoolZones.polys;
  // Off-limits grounds rarely change: a stored result keeps avoidance working
  // for the runner's usual area even when every Overpass server is busy.
  try {
    const stored = JSON.parse(localStorage.getItem("loopback-zones2-" + key));
    if (stored && Date.now() - stored.t < 30 * 86400000) {
      schoolZones = { key, polys: stored.polys };
      return stored.polys;
    }
  } catch {
    // corrupt or missing — fetch fresh
  }
  const around = `(around:${Math.round(radiusM)},${centre.lat.toFixed(5)},${centre.lng.toFixed(5)})`;
  const offLimits = `["amenity"~"^(school|kindergarten|college|prison)$"]`;
  const q =
    `[out:json][timeout:10];(` +
    `way${offLimits}${around};relation${offLimits}${around};` +
    `way["landuse"="military"]${around};relation["landuse"="military"]${around};` +
    `);out geom;`;
  const mirrors = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
  ];
  let data = null;
  for (const mirror of mirrors) {
    try {
      const res = await fetch(mirror, {
        method: "POST",
        headers: { "Content-Type": "application/x-www-form-urlencoded" },
        body: "data=" + encodeURIComponent(q),
        signal: AbortSignal.timeout(8000),
      });
      if (!res.ok) continue;
      const parsed = await res.json();
      // An overloaded server can answer 200 with no elements and a "remark"
      // explaining the server-side timeout — that's a failure, not an empty area.
      if (parsed.remark && !parsed.elements?.length) continue;
      data = parsed;
      break;
    } catch {
      // try the next mirror
    }
  }
  if (!data) throw new Error("overpass unavailable");
  const polys = [];
  const addRing = (geom) => {
    if (!geom || geom.length < 3) return;
    const ring = geom.map((g) => ({ lat: g.lat, lng: g.lon }));
    let bb = { minLat: 90, maxLat: -90, minLng: 180, maxLng: -180 };
    for (const p of ring) {
      bb.minLat = Math.min(bb.minLat, p.lat); bb.maxLat = Math.max(bb.maxLat, p.lat);
      bb.minLng = Math.min(bb.minLng, p.lng); bb.maxLng = Math.max(bb.maxLng, p.lng);
    }
    polys.push({ ring, bb });
  };
  for (const el of data.elements) {
    if (el.type === "way") addRing(el.geometry);
    if (el.type === "relation" && el.members) {
      for (const m of el.members) if (m.role === "outer") addRing(m.geometry);
    }
  }
  schoolZones = { key, polys };
  try {
    localStorage.setItem("loopback-zones2-" + key, JSON.stringify({ t: Date.now(), polys }));
  } catch {
    // storage full — fine, it's only a cache
  }
  return polys;
}

// Shade the no-entry grounds on the map so runners can see what's being
// dodged and why a loop bends where it does.
const ZONE_MIN_ZOOM = 13; // zoomed further out, the shading is just clutter

function updateZoneVisibility() {
  if (!zoneLayer || !map) return;
  if (map.getZoom() >= ZONE_MIN_ZOOM) {
    if (!map.hasLayer(zoneLayer)) zoneLayer.addTo(map);
  } else if (map.hasLayer(zoneLayer)) {
    map.removeLayer(zoneLayer);
  }
}

function drawZones() {
  if (!map) return;
  if (zoneLayer) map.removeLayer(zoneLayer);
  zoneLayer = L.layerGroup(
    schoolZones.polys.map(({ ring }) =>
      L.polygon(ring, {
        color: "#dc2626", weight: 1, dashArray: "4 4",
        fillColor: "#ef4444", fillOpacity: 0.08,
      }).bindTooltip("No entry — routes avoid this automatically", { sticky: true })
    )
  );
  updateZoneVisibility();
}

function pointInRing(p, ring) {
  let inside = false;
  for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) {
    const a = ring[i], b = ring[j];
    if (
      (a.lng > p.lng) !== (b.lng > p.lng) &&
      p.lat < ((b.lat - a.lat) * (p.lng - a.lng)) / (b.lng - a.lng) + a.lat
    ) {
      inside = !inside;
    }
  }
  return inside;
}

function crossesSchoolGrounds(coords, polys) {
  if (!polys.length) return false;
  for (let i = 0; i < coords.length; i += 2) {
    const p = coords[i];
    for (const { ring, bb } of polys) {
      if (p.lat < bb.minLat || p.lat > bb.maxLat || p.lng < bb.minLng || p.lng > bb.maxLng) continue;
      if (pointInRing(p, ring)) return true;
    }
  }
  return false;
}

function countAvoidHits(coords) {
  let hits = 0;
  for (const { pos } of avoidPoints) {
    for (let i = 0; i < coords.length - 1; i++) {
      if (pointToSegment(pos, coords[i], coords[i + 1]).dist < AVOID_RADIUS_M) {
        hits++;
        break;
      }
    }
  }
  return hits;
}

async function osrmLoop(origin, targetM, tolerance, bearing) {
  let radius = targetM / (2 * Math.PI);
  let best = null;

  for (let attempt = 0; attempt < 6; attempt++) {
    const centre = destinationPoint(origin, bearing, radius);
    const backBearing = (bearing + 180) % 360;
    // Three shaping waypoints spread around the circle from the start's position.
    const waypoints = [90, 180, 270].map((offset) =>
      destinationPoint(centre, (backBearing + offset) % 360, radius)
    );

    let parsed;
    try {
      parsed = await routeBetween([origin, ...waypoints, origin]);
    } catch (err) {
      if (attempt === 0) throw err; // no route at all from here
      break;
    }
    const err = Math.abs(parsed.distance - targetM) / targetM;
    const hits = countAvoidHits(parsed.coords);
    const score = err + hits * 10; // any avoid hit outweighs distance accuracy
    if (!best || score < best.score) best = { parsed, err, hits, score };
    if (err <= tolerance && hits === 0) break;
    if (hits > 0) break; // this direction clips an avoided road — re-roll bearing

    // Rescale the circle towards the target, damped and clamped so road-network
    // quirks don't make it oscillate.
    let factor = targetM / parsed.distance;
    factor = Math.max(0.55, Math.min(1.8, 1 + (factor - 1) * 0.8));
    radius *= factor;
  }

  if (!best) throw new Error("Could not build a loop from here");
  return best;
}

// How line-like a candidate is: a genuine loop's length is well over twice
// its farthest point from the start (a circle scores ≈ 0.64), while a
// degenerate out-and-back — what sparse road networks produce when every
// waypoint snaps onto the same long road — scores ≈ 1.
function lineRatio(coords, origin, distance) {
  if (!distance || coords.length < 2) return 0;
  let maxD = 0;
  const stride = Math.max(1, Math.floor(coords.length / 200));
  for (let i = 0; i < coords.length; i += stride) {
    const d = haversine(coords[i], origin);
    if (d > maxD) maxD = d;
  }
  return (2 * maxD) / distance;
}

// Gather candidate loops, then pick the winner on a combined score:
// distance accuracy first, then avoid-marker hits, quiet roads, loop shape
// (out-and-back lines are heavily penalised), and the terrain preference
// (flat/hilly) using real elevation data.
async function generateLoopRoute(origin, targetM, tolerance) {
  const terrain = $("terrain").value; // flat | any | hilly
  const candidates = [];
  let lastError = null;

  // School grounds come first so candidate search keeps looking for a loop
  // that stays out of them. Degrades silently if Overpass is busy.
  let zones = [];
  try {
    zones = await fetchSchoolZones(origin, targetM / 2 + 600);
  } catch {
    zones = [];
  }
  drawZones();

  if (orsKey) {
    const firstSeed = Math.floor(Math.random() * 1000);
    for (let i = 0; i < 4; i++) {
      try {
        const parsed = parseOrsRoute(await orsRoundTrip(origin, targetM, firstSeed + i * 37));
        const err = Math.abs(parsed.distance - targetM) / targetM;
        const school = crossesSchoolGrounds(parsed.coords, zones);
        const lin = lineRatio(parsed.coords, origin, parsed.distance);
        const endGap = haversine(parsed.coords.at(-1), origin);
        candidates.push({ parsed, err, hits: 0, school, lin, endGap });
        if (err <= tolerance && !school && lin < 0.85 && terrain === "any") break;
      } catch (err) {
        lastError = err;
      }
    }
  } else {
    const first = Math.random() * 360;
    const nBearings = avoidPoints.length ? 6 : 3;
    for (let i = 0; i < nBearings; i++) {
      const bearing = (first + (360 / nBearings) * i) % 360;
      try {
        const result = await osrmLoop(origin, targetM, tolerance, bearing);
        result.school = crossesSchoolGrounds(result.parsed.coords, zones);
        result.lin = lineRatio(result.parsed.coords, origin, result.parsed.distance);
        result.endGap = haversine(result.parsed.coords.at(-1), origin);
        candidates.push(result);
        // With no terrain preference, a clean quiet in-tolerance LOOP is
        // good enough — stop searching. A line or an open-ended route is not.
        if (terrain === "any" && result.err <= tolerance && result.hits === 0 &&
            !result.school && result.parsed.busyFrac < 0.1 &&
            result.lin < 0.85 && result.endGap < 200) break;
      } catch (err) {
        lastError = err;
      }
    }
  }

  if (!candidates.length) throw lastError || new Error("Could not build a loop from here");

  // Elevation is a rate-limited free service: with no terrain preference only
  // the winner needs it (for display); with a preference, every candidate does.
  if (terrain !== "any") {
    for (const c of candidates) {
      try {
        c.ascent = await fetchAscent(c.parsed.coords);
      } catch {
        c.ascent = null; // service busy — terrain scoring just no-ops
      }
    }
  }

  for (const c of candidates) {
    let score =
      (c.err <= tolerance ? c.err * 0.5 : 1 + c.err * 2) +
      (c.hits || 0) * 10 +
      (c.school ? 5 : 0) +
      // Out-and-back line rather than a loop: ~0 for anything loop-shaped,
      // ~7.5 for a pure line, so any real loop among the candidates wins.
      (c.lin > 0.85 ? (c.lin - 0.85) * 50 : 0) +
      // Route that never makes it back to the start at all.
      ((c.endGap || 0) > 250 ? 20 : 0) +
      (c.parsed.busyFrac || 0) * 0.3;
    if (c.ascent != null && terrain !== "any") {
      const perKm = Math.min(40, c.ascent / (c.parsed.distance / 1000));
      score += terrain === "flat" ? perKm * 0.012 : -perKm * 0.012;
    }
    c.score = score;
  }
  candidates.sort((a, b) => a.score - b.score);

  let winner = candidates[0];

  // Belt and braces: if the best loop still clips a no-entry zone (fallback
  // router, or a zone outside the exclusion cap), force that exact zone into
  // the exclusions and re-roll once.
  if (winner.school && zones.length && !orsKey) {
    priorityZones = zones.filter((z) => crossesSchoolGrounds(winner.parsed.coords, [z]));
    try {
      const retry = await osrmLoop(origin, targetM, tolerance, Math.random() * 360);
      retry.school = crossesSchoolGrounds(retry.parsed.coords, zones);
      retry.lin = lineRatio(retry.parsed.coords, origin, retry.parsed.distance);
      retry.endGap = haversine(retry.parsed.coords.at(-1), origin);
      if (!retry.school && retry.err <= tolerance && retry.hits === 0 && retry.lin < 0.88) {
        winner = retry;
      }
    } catch {
      // keep the flagged winner — the summary still warns
    }
    priorityZones = [];
  }

  if (winner.ascent === undefined) {
    try {
      winner.ascent = await fetchAscent(winner.parsed.coords);
    } catch {
      winner.ascent = null;
    }
  }
  winner.terrainSkipped = terrain !== "any" && candidates.every((c) => c.ascent == null);
  return winner;
}

// ---------------------------------------------------------------------------
// UI
// ---------------------------------------------------------------------------

function toast(msg, ms = 3500) {
  const el = $("toast");
  el.textContent = msg;
  el.hidden = false;
  clearTimeout(el._t);
  el._t = setTimeout(() => (el.hidden = true), ms);
}

// Prefer the natural neural voices (Google UK English on Android, enhanced
// voices on iOS) over the robotic default.
function pickVoice() {
  if (!("speechSynthesis" in window)) return;
  const voices = speechSynthesis.getVoices();
  if (!voices.length) return;
  const gb = voices.filter((v) => /^en[-_]GB/i.test(v.lang));
  chosenVoice =
    gb.find((v) => /Google UK English Female/i.test(v.name)) ||
    gb.find((v) => /Google UK English/i.test(v.name)) ||
    gb.find((v) => /natural|neural|enhanced|premium/i.test(v.name)) ||
    gb.find((v) => !/eSpeak/i.test(v.name)) ||
    voices.find((v) => /Google US English/i.test(v.name)) ||
    null;
}

function speak(text) {
  if (!voiceOn || !("speechSynthesis" in window)) return;
  speechSynthesis.cancel();
  const u = new SpeechSynthesisUtterance(text);
  u.lang = "en-GB";
  u.rate = 1.0;
  if (!chosenVoice) pickVoice();
  if (chosenVoice) u.voice = chosenVoice;
  speechSynthesis.speak(u);
}

function setStart(latlng) {
  start = { lat: latlng.lat, lng: latlng.lng };
  if (!startMarker) {
    startMarker = L.marker(start, { title: "Start / finish" }).addTo(map);
  } else {
    startMarker.setLatLng(start);
  }
  $("btn-generate").disabled = false;
  $("hint").textContent = "Start point set. Choose a distance and generate your loop.";
  clearRoute();
}

function addAvoidPoint(latlng) {
  const pos = { lat: latlng.lat, lng: latlng.lng };
  const marker = L.circleMarker(pos, {
    radius: 9, color: "#b91c1c", weight: 2, fillColor: "#ef4444", fillOpacity: 0.75,
  }).addTo(map);
  marker.bindTooltip("Avoided — tap to remove", { direction: "top" });
  const entry = { pos, marker };
  marker.on("click", () => {
    map.removeLayer(marker);
    avoidPoints = avoidPoints.filter((e) => e !== entry);
    updateAvoidHint();
  });
  avoidPoints.push(entry);
  updateAvoidHint();
}

function updateAvoidHint() {
  if (avoidMode) {
    $("hint").textContent = avoidPoints.length
      ? `${avoidPoints.length} road${avoidPoints.length > 1 ? "s" : ""} marked to avoid. Regenerate to apply. Tap a marker to remove it.`
      : "Avoid mode: tap any road you don't want the route to use.";
  }
}

function clearRoute() {
  if (routeLine) { map.removeLayer(routeLine); routeLine = null; }
  route = null;
  $("btn-variation").disabled = true;
  $("btn-start").disabled = true;
  $("route-summary").hidden = true;
}

function drawRoute() {
  if (routeLine) map.removeLayer(routeLine);
  routeLine = L.polyline(route.coords, {
    color: "#4f46e5", weight: 5, opacity: 0.85,
  }).addTo(map);
  map.fitBounds(routeLine.getBounds(), { padding: [40, 40] });
}

async function onGenerate() {
  if (!start) return;
  const targetM = parseFloat($("distance").value) * (units === "imperial" ? MILE : 1000);
  const tolerance = parseFloat($("tolerance").value);
  if (!(targetM > 0)) { toast("Enter a distance first"); return; }

  const btn = $("btn-generate");
  btn.disabled = true;
  btn.innerHTML = '<span class="btn-icon">…</span>Working';
  try {
    const { parsed, err, hits, ascent, terrainSkipped, school, lin, endGap } = await generateLoopRoute(start, targetM, tolerance);
    route = parsed;
    route.ascent = ascent ?? null;
    drawRoute();
    const summary = $("route-summary");
    summary.hidden = false;
    const bits = [`<strong>${fmtKm(route.distance)}</strong> loop`];
    bits.push(
      err <= tolerance
        ? `within ±${Math.round(tolerance * 100)}% ✅`
        : `${Math.round(err * 100)}% off target — closest found; try another or widen the tolerance`
    );
    if (route.ascent != null) bits.push(`↗ ${route.ascent} m climb`);
    if (terrainSkipped) bits.push("⚠ elevation service busy — terrain preference skipped");
    if (route.busyFrac >= 0.1) bits.push(`⚠ ${Math.round(route.busyFrac * 100)}% on main roads`);
    else bits.push("quiet roads ✅");
    if (lin > 0.88) bits.push("⚠ few road choices here — this route is mostly out-and-back");
    if ((endGap || 0) > 250) bits.push(`⚠ ends ${fmtMetres(endGap)} from your start — the roads here couldn't close the loop`);
    if (school) bits.push("⚠ crosses private land — try another loop");
    if (hits > 0) bits.push(`⚠ couldn't fully dodge ${hits} avoided road${hits > 1 ? "s" : ""}`);
    else if (avoidPoints.length) bits.push("avoided roads dodged ✅");
    bits.push(`<span class="provider">via ${route.provider}</span>`);
    summary.innerHTML = bits.join(" · ");
    $("btn-variation").disabled = false;
    $("btn-start").disabled = false;
  } catch (err) {
    toast(err.message || "Route generation failed — try again");
  } finally {
    btn.disabled = false;
    btn.innerHTML = '<span class="btn-icon">✦</span>Generate route';
  }
}

// ---------------------------------------------------------------------------
// Live navigation
// ---------------------------------------------------------------------------

function updateUserMarker(pos, accuracy) {
  if (!userMarker) {
    userMarker = L.circleMarker(pos, {
      radius: 8, color: "#fff", weight: 2, fillColor: "#4f46e5", fillOpacity: 1,
    }).addTo(map);
    accuracyCircle = L.circle(pos, {
      radius: accuracy || 0, color: "#4f46e5", weight: 1, opacity: 0.3,
      fillOpacity: 0.08,
    }).addTo(map);
  } else {
    userMarker.setLatLng(pos);
    accuracyCircle.setLatLng(pos);
    accuracyCircle.setRadius(accuracy || 0);
  }
}

function applyGlyph(svgId, symId, step) {
  const svg = $(svgId), sym = $(symId);
  if (step.sym) {
    svg.setAttribute("hidden", "");
    sym.hidden = false;
    sym.textContent = step.sym;
  } else {
    svg.removeAttribute("hidden");
    sym.hidden = true;
    svg.style.transform = `rotate(${step.rot || 0}deg)`;
  }
}

// The at-a-glance turn display: big direction arrow, countdown (amber when the
// corner is close), a "then" preview when another turn follows within 250 m,
// and a dot on the map at the junction itself.
function setTurnUI(step, dText, steps, idx, near = false) {
  $("nav-instruction").textContent = step.instruction;
  const dEl = $("nav-distance");
  dEl.textContent = dText;
  dEl.classList.toggle("near", near);
  applyGlyph("nav-arrow-svg", "nav-arrow-sym", step);

  const next = steps[idx + 1];
  const closeNext = !!next && step.along != null && next.along != null &&
    next.along - step.along < 250;
  $("nav-then").hidden = !closeNext;
  if (closeNext) applyGlyph("nav-then-svg", "nav-then-sym", next);

  if (!turnMarker) {
    turnMarker = L.circleMarker(step.loc, {
      radius: 7, color: "#4f46e5", weight: 3, fillColor: "#fff", fillOpacity: 1,
    }).addTo(map);
  } else {
    turnMarker.setLatLng(step.loc);
  }
}

// Advance through a guidance step list; returns "finished" when its last step
// (an "arrive") has been announced.
function advanceSteps(guide, pos, announcePrefix = "") {
  while (guide.idx < guide.steps.length) {
    const step = guide.steps[guide.idx];
    const d = haversine(pos, step.loc);

    if (d > 45) {
      setTurnUI(step, fmtMetres(d), guide.steps, guide.idx, d < 100);
      if (!guide.preAnnounced && d < 160) {
        speak(`${announcePrefix}In ${spokenTurnDist(d)}, ${lowerFirst(step.instruction)}`);
        guide.preAnnounced = true;
      }
      return "ongoing";
    }

    speak(step.instruction);
    setTurnUI(step, "Now", guide.steps, guide.idx, true);
    guide.idx++;
    guide.preAnnounced = false;
    if (step.type === "arrive" || guide.idx >= guide.steps.length) return "finished";
    return "ongoing";
  }
  return "finished";
}

async function requestRejoin(pos, along) {
  if (nav.rejoinFetching) return;
  const now = Date.now();
  if (now - (nav.lastRejoinFetch || 0) < 30000) return;
  nav.rejoinFetching = true;
  nav.lastRejoinFetch = now;
  try {
    const target = pointAtAlong(Math.min(route.distance - 1, along + 150));
    const parsed = await routeBetween([pos, target]);
    // Swap the connector's "arrive" for a rejoin message.
    const last = parsed.steps.at(-1);
    if (last) { last.instruction = "Rejoin your loop"; last.type = ""; }
    if (nav.rejoin?.line) map.removeLayer(nav.rejoin.line);
    nav.rejoin = {
      steps: parsed.steps, idx: 0, preAnnounced: false,
      line: L.polyline(parsed.coords, {
        color: "#f59e0b", weight: 5, opacity: 0.9, dashArray: "8 8",
      }).addTo(map),
    };
    speak("Rerouting. " + (parsed.steps[0]?.instruction || "Follow the orange line back to your loop."));
  } catch {
    // Server hiccup — the 30 s cooldown will let us retry.
  } finally {
    nav.rejoinFetching = false;
  }
}

function clearRejoin(announce) {
  if (!nav?.rejoin) return;
  if (nav.rejoin.line) map.removeLayer(nav.rejoin.line);
  nav.rejoin = null;
  if (announce) speak("Back on route.");
}

// Filter real-world GPS noise before it reaches the guidance: ignore fixes too
// vague to steer by, and skip a single implausible teleport (accept it if the
// next fix agrees — then it was real).
function acceptFix(pos, accuracy) {
  const now = Date.now();
  if (accuracy && accuracy > 60) {
    if (!poorGpsWarned) {
      toast("GPS accuracy is poor — guidance may lag until the signal improves");
      poorGpsWarned = true;
    }
    return false;
  }
  if (lastFix) {
    const dt = (now - lastFix.t) / 1000;
    const d = haversine(pos, lastFix.pos);
    if (dt < 5 && d > Math.max(120, (accuracy || 10) * 3) && d / Math.max(dt, 0.5) > 15) {
      if (!lastFix.suspect) {
        lastFix.suspect = true; // one-off glitch — hold position this tick
        return false;
      }
    }
  }
  lastFix = { pos, t: now, accuracy };
  return true;
}

function onPositionUpdate(pos, accuracy) {
  updateUserMarker(pos, accuracy);
  if (!nav || !route) return;
  map.panTo(pos, { animate: true });

  // Progress along the loop
  const onRoute = locateProgress(pos);
  const done = onRoute.along;
  nav.maxAlong = Math.max(nav.maxAlong || 0, done);
  announceKmSplit();
  const remaining = Math.max(0, route.distance - done);
  $("nav-done").textContent = fmtKm(done) + " done";
  $("nav-remaining").textContent = fmtKm(remaining) + " to go";
  $("nav-progress-fill").style.width =
    Math.min(100, (done / route.distance) * 100) + "%";

  // Off-route handling (ignore poor GPS fixes)
  const offRoute = onRoute.dist > Math.max(50, (accuracy || 0) * 1.5);
  $("nav-offroute").hidden = !offRoute;

  if (offRoute) {
    if (!nav.offRouteSince) nav.offRouteSince = Date.now();
    // Give the runner a moment to correct themselves, then fetch a way back.
    if (nav.rejoin || Date.now() - nav.offRouteSince > 8000 || onRoute.dist > 120) {
      if (!nav.rejoin) requestRejoin(pos, onRoute.along);
      if (nav.rejoin) advanceSteps(nav.rejoin, pos, "");
    }
    return;
  }

  nav.offRouteSince = null;
  if (nav.rejoin) {
    clearRejoin(true);
    // Resume the main guidance at the first turn ahead of where we rejoined.
    const ahead = route.steps.findIndex((s) => s.along > onRoute.along + 10);
    nav.idx = ahead === -1 ? route.steps.length - 1 : ahead;
    nav.preAnnounced = false;
  }

  // Auto-advance past turns the runner has already taken — a GPS gap or a wide
  // corner can leave the guidance pointing at a junction that's behind them.
  while (
    nav.idx < route.steps.length - 1 &&
    route.steps[nav.idx].along != null &&
    onRoute.along - route.steps[nav.idx].along > 60
  ) {
    nav.idx++;
    nav.preAnnounced = false;
  }

  // Belt and braces for the same start-equals-finish trap: the closing
  // "arrive" step cannot become current until most of the loop is covered.
  const lastIdx = route.steps.length - 1;
  if (nav.idx >= lastIdx && lastIdx > 0 && nav.maxAlong < route.distance * 0.6) {
    nav.idx = lastIdx - 1;
  }

  if (advanceSteps(nav, pos) === "finished") finishRun();
}

async function acquireWakeLock() {
  try {
    if ("wakeLock" in navigator) wakeLock = await navigator.wakeLock.request("screen");
  } catch {
    // Not supported or denied — the run still works, the screen just may dim.
  }
}

function releaseWakeLock() {
  wakeLock?.release?.();
  wakeLock = null;
}

function announceKmSplit() {
  const unitM = units === "imperial" ? MILE : 1000;
  const unitName = units === "imperial" ? "mile" : "kilometre";
  const n = Math.floor(nav.maxAlong / unitM);
  if (n <= (nav.lastKmAnnounced || 0)) return;
  nav.lastKmAnnounced = n;
  const elapsedS = (Date.now() - nav.startedAt) / 1000;
  const paceS = Math.round(elapsedS / (nav.maxAlong / unitM));
  const m = Math.floor(paceS / 60), s = paceS % 60;
  speak(`${n} ${unitName}${n > 1 ? "s" : ""} done. Average pace ${m} minutes ${s ? s : ""} per ${unitName}.`);
}

function startRun() {
  if (!route) return;
  nav = {
    steps: route.steps, idx: 0, preAnnounced: false, rejoin: null,
    offRouteSince: null, startedAt: Date.now(), maxAlong: 0, usedSim: false,
    lastKmAnnounced: 0,
  };
  acquireWakeLock();
  $("plan-panel").hidden = true;
  $("summary-panel").hidden = true;
  $("nav-panel").hidden = false;
  $("nav-time").textContent = "0:00";
  navTimer = setInterval(() => {
    if (nav) $("nav-time").textContent = fmtElapsed((Date.now() - nav.startedAt) / 1000);
  }, 1000);
  if (route.steps[0]) setTurnUI(route.steps[0], "—", route.steps, 0);
  const spokenDist = fmtKm(route.distance).replace(" km", " kilometre").replace(" mi", " mile");
  speak(`Starting your ${spokenDist} loop. ${route.steps[0]?.instruction || "Head off"}.`);

  lastFix = null;
  poorGpsWarned = false;
  if ("geolocation" in navigator) {
    watchId = navigator.geolocation.watchPosition(
      (p) => {
        const pos = { lat: p.coords.latitude, lng: p.coords.longitude };
        if (acceptFix(pos, p.coords.accuracy)) {
          onPositionUpdate(pos, p.coords.accuracy);
          poorGpsWarned = false;
        }
      },
      (err) => toast(`GPS problem: ${err.message}. You can use 🧪 Simulate to preview.`),
      { enableHighAccuracy: true, maximumAge: 1000, timeout: 15000 }
    );
  } else {
    toast("No GPS available — use 🧪 Simulate to preview the guidance.");
  }
}

function finishRun() {
  speak("Loop complete. Nice work — you are back where you started.");
  endRun(true);
}

// Tear down tracking; show the summary card if the run covered any distance,
// otherwise drop straight back to planning.
function endRun(completed) {
  if (!nav) return;
  const elapsedS = (Date.now() - nav.startedAt) / 1000;
  const distanceM = completed ? route.distance : nav.maxAlong || 0;
  const usedSim = nav.usedSim;

  if (watchId !== null) { navigator.geolocation.clearWatch(watchId); watchId = null; }
  if (simTimer) { clearInterval(simTimer); simTimer = null; $("btn-simulate").innerHTML = '<span class="btn-icon">🧪</span>Simulate'; }
  if (navTimer) { clearInterval(navTimer); navTimer = null; }
  releaseWakeLock();
  if (turnMarker) { map.removeLayer(turnMarker); turnMarker = null; }
  clearRejoin(false);
  nav = null;
  $("nav-panel").hidden = true;
  if (!completed) speechSynthesis?.cancel();

  if (distanceM < 50) {
    $("plan-panel").hidden = false;
    return;
  }

  pendingRun = {
    date: new Date().toISOString(),
    distanceM: Math.round(distanceM),
    elapsedS: Math.round(elapsedS),
    completed,
    sim: usedSim,
    climbM: route.ascent ?? null,
    coords: route.coords.map((c) => [
      Math.round(c.lat * 1e5) / 1e5,
      Math.round(c.lng * 1e5) / 1e5,
    ]),
  };
  $("summary-title").textContent = completed ? "🏁 Loop complete" : "Run ended";
  $("sum-dist").textContent = fmtKm(distanceM);
  $("sum-time").textContent = fmtElapsed(elapsedS);
  $("sum-pace").textContent = fmtPace(distanceM, elapsedS);
  $("sum-climb").textContent = route.ascent != null ? `${route.ascent} m` : "—";
  $("summary-panel").hidden = false;
}

function closeSummary(save) {
  if (save && pendingRun) {
    const runs = loadRuns();
    runs.unshift({ id: crypto.randomUUID(), ...pendingRun });
    persistRuns(runs);
    toast("Run saved 💾");
  }
  pendingRun = null;
  $("summary-panel").hidden = true;
  $("plan-panel").hidden = false;
}

// Simulated run — moves a phantom runner along the route so the guidance can be
// previewed without leaving the house.
function toggleSimulation() {
  if (simTimer) {
    clearInterval(simTimer);
    simTimer = null;
    $("btn-simulate").innerHTML = '<span class="btn-icon">🧪</span>Simulate';
    return;
  }
  if (watchId !== null) { navigator.geolocation.clearWatch(watchId); watchId = null; }
  if (nav) nav.usedSim = true;
  let along = 0;
  const speed = 30; // m per tick — brisk, so previews are quick
  $("btn-simulate").innerHTML = '<span class="btn-icon">⏸</span>Pause';
  simTimer = setInterval(() => {
    if (!nav) { clearInterval(simTimer); simTimer = null; return; }
    along += speed;
    if (along >= route.cumDist.at(-1)) {
      onPositionUpdate(route.coords.at(-1), 5);
      if (simTimer) { clearInterval(simTimer); simTimer = null; }
      return;
    }
    onPositionUpdate(pointAtAlong(along), 5);
  }, 700);
}

// ---------------------------------------------------------------------------
// Wiring
// ---------------------------------------------------------------------------

function locateMe() {
  if (!("geolocation" in navigator)) {
    toast("Geolocation is not available in this browser");
    return;
  }
  const btn = $("btn-locate");
  btn.innerHTML = '<span class="btn-icon">📍</span>Locating…';
  navigator.geolocation.getCurrentPosition(
    (p) => {
      const pos = { lat: p.coords.latitude, lng: p.coords.longitude };
      map.setView(pos, 15);
      setStart(pos);
      btn.innerHTML = '<span class="btn-icon">📍</span>My location';
    },
    (err) => {
      toast(`Could not get your location: ${err.message}. Tap the map instead.`);
      btn.innerHTML = '<span class="btn-icon">📍</span>My location';
    },
    { enableHighAccuracy: true, timeout: 12000 }
  );
}

// ---------------------------------------------------------------------------
// Saved runs UI
// ---------------------------------------------------------------------------

// GPX export with timestamps spread along the track by distance, so imports
// into Strava/Garmin carry the run's real duration and pace.
function runToGpx(run) {
  const coords = run.coords.map(([lat, lng]) => ({ lat, lng }));
  const cum = buildCumDist(coords);
  // Partial runs stored the whole planned loop — trim to the distance covered.
  let end = cum.findIndex((d) => d > run.distanceM);
  if (end === -1) end = coords.length;
  const used = coords.slice(0, Math.max(2, end));
  const usedCum = cum.slice(0, Math.max(2, end));
  const totalLen = usedCum.at(-1) || 1;
  const startT = new Date(run.date).getTime() - run.elapsedS * 1000;
  const pts = used
    .map((c, i) => {
      const t = new Date(startT + run.elapsedS * 1000 * (usedCum[i] / totalLen));
      return `      <trkpt lat="${c.lat}" lon="${c.lng}"><time>${t.toISOString()}</time></trkpt>`;
    })
    .join("\n");
  return `<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="LoopBack" xmlns="http://www.topografix.com/GPX/1/1">
  <trk>
    <name>LoopBack run ${fmtDate(run.date)}</name>
    <trkseg>
${pts}
    </trkseg>
  </trk>
</gpx>`;
}

function downloadRunGpx(run) {
  const blob = new Blob([runToGpx(run)], { type: "application/gpx+xml" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = `loopback-${run.date.slice(0, 10)}-${(run.distanceM / 1000).toFixed(1)}km.gpx`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 5000);
}

// Records & totals shown at the top of My runs; simulated runs are excluded.
function renderRunStats(runs) {
  const real = runs.filter((r) => !r.sim);
  const now = new Date();
  const monday = new Date(now);
  monday.setHours(0, 0, 0, 0);
  monday.setDate(now.getDate() - ((now.getDay() + 6) % 7));
  const weekM = real
    .filter((r) => new Date(r.date) >= monday)
    .reduce((s, r) => s + r.distanceM, 0);
  const totalM = real.reduce((s, r) => s + r.distanceM, 0);
  const eligible = real.filter((r) => r.distanceM >= 1000);
  const best = eligible.length
    ? eligible.reduce((a, b) => (a.elapsedS / a.distanceM < b.elapsedS / b.distanceM ? a : b))
    : null;
  const longest = real.length ? Math.max(...real.map((r) => r.distanceM)) : 0;
  $("stat-week").textContent = fmtKmShort(weekM);
  $("stat-total").textContent = fmtKmShort(totalM);
  $("stat-best").textContent = best ? fmtPace(best.distanceM, best.elapsedS).replace(/ \/(km|mi)/, "") : "—";
  $("stat-longest").textContent = longest ? fmtKm(longest) : "—";
}

function clearViewedRun() {
  if (viewedRunLine) { map.removeLayer(viewedRunLine); viewedRunLine = null; }
  viewedRunId = null;
}

function viewRun(run) {
  if (viewedRunId === run.id) { clearViewedRun(); renderRuns(); return; }
  clearViewedRun();
  viewedRunLine = L.polyline(run.coords, {
    color: "#7c3aed", weight: 5, opacity: 0.85, dashArray: "1 8",
    lineCap: "round",
  }).addTo(map);
  map.fitBounds(viewedRunLine.getBounds(), { padding: [40, 40] });
  viewedRunId = run.id;
  renderRuns();
}

function deleteRun(run) {
  if (!confirm(`Delete this run? ${fmtKm(run.distanceM)} on ${fmtDate(run.date)}`)) return;
  if (viewedRunId === run.id) clearViewedRun();
  persistRuns(loadRuns().filter((r) => r.id !== run.id));
  renderRuns();
  toast("Run deleted");
}

function renderRuns() {
  const list = $("runs-list");
  const runs = loadRuns();
  renderRunStats(runs);
  list.innerHTML = "";
  if (!runs.length) {
    list.innerHTML = '<div class="runs-empty">No runs saved yet — finish a loop and hit 💾 Save run.</div>';
    return;
  }
  for (const run of runs) {
    const item = document.createElement("div");
    item.className = "run-item";

    const meta = document.createElement("div");
    meta.className = "run-meta";
    meta.innerHTML =
      `<strong>${fmtKm(run.distanceM)}</strong> · ${fmtElapsed(run.elapsedS)} · ${fmtPace(run.distanceM, run.elapsedS)}` +
      (run.climbM != null ? ` · ↗${run.climbM} m` : "") +
      (run.completed ? "" : " · partial") +
      (run.sim ? '<span class="sim-tag">sim</span>' : "") +
      `<br><span class="run-date">${fmtDate(run.date)}</span>`;

    const actions = document.createElement("div");
    actions.className = "run-actions";

    const view = document.createElement("button");
    view.className = "icon-btn" + (viewedRunId === run.id ? " viewing" : "");
    view.title = viewedRunId === run.id ? "Hide route" : "View route on map";
    view.textContent = "👁";
    view.addEventListener("click", () => viewRun(run));

    const gpx = document.createElement("button");
    gpx.className = "icon-btn";
    gpx.title = "Download GPX (for Strava, Garmin, etc.)";
    gpx.textContent = "⬇";
    gpx.addEventListener("click", () => downloadRunGpx(run));

    const del = document.createElement("button");
    del.className = "icon-btn danger";
    del.title = "Delete run";
    del.textContent = "🗑";
    del.addEventListener("click", () => deleteRun(run));

    actions.append(view, gpx, del);
    item.append(meta, actions);
    list.appendChild(item);
  }
}

function openRuns() {
  renderRuns();
  $("plan-panel").hidden = true;
  $("runs-panel").hidden = false;
}

function closeRuns() {
  clearViewedRun();
  $("runs-panel").hidden = true;
  $("plan-panel").hidden = false;
}

// ---------------------------------------------------------------------------
// In-app feedback
// ---------------------------------------------------------------------------

const APP_VERSION = "1.5.11";

// Newest first. Shown once per device after an update (not to new installs).
const CHANGELOG = [
  { version: "1.5.11", notes: [
    "Fixed runs announcing \"loop complete\" the moment they started — because a loop begins and ends at the same spot, guidance could mistake your start position for the finish line. It now tracks your progress round the loop properly.",
    "Fixed routes in areas with few roads coming out as a straight there-and-back line instead of a loop (reported on a 7 km route in Dubai). The generator now spots line-shaped routes, hunts other directions for a proper loop, and warns you when the roads genuinely can't close one.",
  ] },
  { version: "1.5.10", notes: ["Fixed updates sometimes re-installing the old version instead of the new one — the likely culprit when a fix 'didn't arrive' on your phone."] },
  { version: "1.5.9", notes: ["The app now checks for updates whenever you open it, and asks you to update before you carry on — so nobody is stuck on an old version without knowing."] },
  { version: "1.5.8", notes: ["You'll now see a card like this one after each update, so you know what's changed."] },
  { version: "1.5.7", notes: ["Fixed: the run panel sat half off the screen on phones when a run started."] },
  { version: "1.5.6", notes: [
    "The app now offers a tap-to-reload prompt when an update is ready, instead of waiting for your next visit.",
    "Fixed a caching issue that could leave a broken file stuck offline.",
  ] },
];

const SEEN_VER_KEY = "loopback-seen-version";

// ---------------------------------------------------------------------------
// Update check — version.json is fetched straight from the network (the
// service worker deliberately never caches it), so an installed app always
// finds out when it is stale, even when every other file comes from cache.
// ---------------------------------------------------------------------------

let lastUpdateCheck = 0;
let reloadingForUpdate = false; // makes controllerchange reload instead of toast

function newerVersion(a, b) {
  const pa = String(a).split(".").map(Number);
  const pb = String(b).split(".").map(Number);
  for (let i = 0; i < 3; i++) {
    const d = (pa[i] || 0) - (pb[i] || 0);
    if (d) return d > 0;
  }
  return false;
}

async function checkForUpdate() {
  if (nav) return; // never interrupt a run — the next check catches it
  if (!$("update-overlay").hidden) return;
  if (Date.now() - lastUpdateCheck < 5 * 60 * 1000) return;
  lastUpdateCheck = Date.now();
  let live;
  try {
    const res = await fetch("./version.json?t=" + Date.now(), {
      cache: "no-store",
      signal: AbortSignal.timeout(6000),
    });
    if (!res.ok) return;
    live = (await res.json()).version;
  } catch {
    return; // offline or flaky connection — the app must keep working
  }
  if (!live || !newerVersion(live, APP_VERSION)) return;
  $("update-version").textContent = `v${live} is out — you're on v${APP_VERSION}.`;
  $("update-overlay").hidden = false;
  // Start pulling the new service worker down in the background already.
  try { (await navigator.serviceWorker?.getRegistration())?.update(); } catch {}
}

async function applyUpdate() {
  const btn = $("btn-update-now");
  btn.disabled = true;
  btn.textContent = "Updating…";
  reloadingForUpdate = true;
  let installing = false;
  try {
    const reg = await navigator.serviceWorker?.getRegistration();
    if (reg) {
      await reg.update(); // new worker activates → controllerchange reloads
      installing = !!(reg.installing || reg.waiting);
    }
  } catch {}
  // If nothing is installing, the new worker is either already in control or
  // there is no service worker at all — a plain reload gets the new shell.
  // Otherwise leave the install up to 12s before forcing the reload anyway.
  setTimeout(() => location.reload(), installing ? 12000 : 800);
}

function maybeShowWhatsNew() {
  let seen = null;
  let existingUser = false;
  try {
    seen = localStorage.getItem(SEEN_VER_KEY);
    for (let i = 0; i < localStorage.length; i++) {
      if (localStorage.key(i).startsWith("loopback-")) { existingUser = true; break; }
    }
    localStorage.setItem(SEEN_VER_KEY, APP_VERSION);
  } catch { return; }
  if (seen === APP_VERSION) return;
  if (!seen && !existingUser) return; // brand-new install — nothing to catch up on

  // Everything newer than what they last saw, capped so it stays a card.
  let entries = [];
  for (const e of CHANGELOG) {
    if (e.version === seen) break;
    entries.push(e);
  }
  entries = entries.slice(0, 3);
  if (!entries.length) return;

  $("whatsnew-title").textContent =
    entries.length === 1 ? `What's new in v${entries[0].version}` : "What's new";
  const list = $("whatsnew-list");
  list.innerHTML = "";
  for (const e of entries) {
    if (entries.length > 1) {
      const ver = document.createElement("li");
      ver.className = "wn-ver";
      ver.textContent = `v${e.version}`;
      list.appendChild(ver);
    }
    for (const note of e.notes) {
      const li = document.createElement("li");
      li.textContent = note;
      list.appendChild(li);
    }
  }
  $("whatsnew").hidden = false;
}
// assembled at runtime to dodge naive address scrapers on the public repo
const FEEDBACK_ADDR = ["lewisfoulger", "gmail.com"].join("@");

function feedbackBody() {
  const what = $("fb-what").value.trim();
  const name = $("fb-name").value.trim();
  const where = $("fb-where").value.trim();
  let startLine = "Run start: none this session";
  if (route) {
    const s = route.coords[0];
    startLine =
      `Run start: ${s.lat.toFixed(5)}, ${s.lng.toFixed(5)} ` +
      `(https://www.openstreetmap.org/?mlat=${s.lat.toFixed(5)}&mlon=${s.lng.toFixed(5)}#map=15/${s.lat.toFixed(5)}/${s.lng.toFixed(5)})`;
  }
  return (
    `${what || "(no description)"}\n\n` +
    `From: ${name || "not given"}\n` +
    `Where: ${where || "not given"}\n\n` +
    `--- auto details ---\n` +
    `Version: v${APP_VERSION}\n` +
    `Device: ${navigator.userAgent}\n` +
    `Screen: ${window.screen.width}x${window.screen.height}\n` +
    `Units: ${units}\n` +
    (route ? `Last route: ${fmtKm(route.distance)} via ${route.provider}\n` : "Last route: none\n") +
    startLine
  );
}

function feedbackEmailUrl() {
  const name = $("fb-name").value.trim();
  const subject = name ? `LoopBack feedback from ${name}` : "LoopBack feedback";
  return (
    `mailto:${FEEDBACK_ADDR}?subject=${encodeURIComponent(subject)}` +
    `&body=${encodeURIComponent(feedbackBody())}`
  );
}

// Fill the "where" box with a readable place name from the run's start point,
// so most testers only have to type the problem itself.
async function prefillWhere() {
  if (!route || $("fb-where").value.trim()) return;
  try {
    const s = route.coords[0];
    const res = await fetch(
      `https://nominatim.openstreetmap.org/reverse?format=jsonv2&lat=${s.lat.toFixed(5)}&lon=${s.lng.toFixed(5)}&zoom=14`,
      { signal: AbortSignal.timeout(5000) }
    );
    if (!res.ok) return;
    const a = (await res.json()).address || {};
    const place = [a.suburb || a.village || a.town || a.city_district, a.city || a.county]
      .filter(Boolean).join(", ");
    if (place && !$("fb-where").value.trim()) $("fb-where").value = place;
  } catch {
    // no name, no bother — the coords still go in the email
  }
}

function feedbackIssueUrl() {
  const what = $("fb-what").value.trim();
  const title = what ? what.slice(0, 60) + (what.length > 60 ? "…" : "") : "LoopBack feedback";
  return (
    `https://github.com/LewisFoulger26/loopback/issues/new` +
    `?title=${encodeURIComponent(title)}&body=${encodeURIComponent(feedbackBody())}`
  );
}

function openFeedback() {
  $("plan-panel").hidden = true;
  $("help-panel").hidden = true;
  $("feedback-panel").hidden = false;
  $("fb-name").value = localStorage.getItem("loopback-name") || "";
  $("fb-device").textContent =
    `Sends with: v${APP_VERSION}, your phone model, app settings` +
    (route ? " and your route's start point" : "") +
    " — nothing else.";
  prefillWhere();
}

function closeFeedback() {
  $("feedback-panel").hidden = true;
  $("plan-panel").hidden = false;
}

function toggleAvoidMode() {
  avoidMode = !avoidMode;
  $("btn-avoid").setAttribute("aria-pressed", String(avoidMode));
  if (avoidMode) {
    updateAvoidHint();
  } else {
    $("hint").textContent = start
      ? "Start point set. Choose a distance and generate your loop."
      : "Tap the map to set your start point, or use My location.";
  }
}

function init() {
  map = L.map("map", { zoomControl: false }).setView([53.5, -2.0], 6); // UK
  L.control.zoom({ position: "bottomright" }).addTo(map);
  L.tileLayer("https://tile.openstreetmap.org/{z}/{x}/{y}.png", {
    maxZoom: 19,
    // OSM's tile policy requires knowing which site is asking — send the
    // origin (and nothing more) despite the app's global no-referrer policy.
    referrerPolicy: "strict-origin",
    crossOrigin: "anonymous",
    attribution: '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors',
  }).addTo(map);

  map.on("zoomend", updateZoneVisibility);
  map.on("click", (e) => {
    if (nav) return;
    if (avoidMode) addAvoidPoint(e.latlng);
    else setStart(e.latlng);
  });

  $("units").value = units;
  $("distance-unit").textContent = units === "imperial" ? "mi" : "km";
  $("units").addEventListener("change", (e) => {
    const old = units;
    units = e.target.value;
    localStorage.setItem("loopback-units", units);
    // Convert the distance field so the target stays the same length.
    const dist = $("distance");
    const val = parseFloat(dist.value);
    if (val && old !== units) {
      dist.value = (units === "imperial" ? (val * 1000) / MILE : (val * MILE) / 1000).toFixed(1);
    }
    $("distance-unit").textContent = units === "imperial" ? "mi" : "km";
    if (!$("runs-panel").hidden) renderRuns();
    toast(units === "imperial" ? "Miles and yards it is 🇬🇧" : "Kilometres and metres it is");
  });

  $("ors-key").value = orsKey;
  $("ors-key").addEventListener("change", (e) => {
    orsKey = e.target.value.trim();
    localStorage.setItem("loopback-ors-key", orsKey);
    toast(orsKey ? "OpenRouteService key saved — walking profile enabled" : "Key removed — using OSRM");
  });

  $("btn-locate").addEventListener("click", locateMe);
  $("btn-avoid").addEventListener("click", toggleAvoidMode);
  $("btn-generate").addEventListener("click", onGenerate);
  $("btn-variation").addEventListener("click", onGenerate);
  $("btn-start").addEventListener("click", startRun);
  $("btn-stop").addEventListener("click", () => endRun(false));
  $("btn-simulate").addEventListener("click", toggleSimulation);
  $("btn-save-run").addEventListener("click", () => closeSummary(true));
  $("btn-discard-run").addEventListener("click", () => closeSummary(false));
  $("btn-runs").addEventListener("click", openRuns);
  $("btn-runs-back").addEventListener("click", closeRuns);
  $("btn-help").addEventListener("click", () => {
    $("plan-panel").hidden = true;
    $("help-panel").hidden = false;
  });
  $("btn-help-back").addEventListener("click", () => {
    $("help-panel").hidden = true;
    $("plan-panel").hidden = false;
  });
  $("link-feedback").addEventListener("click", (e) => { e.preventDefault(); openFeedback(); });
  $("btn-feedback").addEventListener("click", openFeedback);
  $("btn-fb-back").addEventListener("click", closeFeedback);
  $("fb-name").addEventListener("change", (e) => {
    localStorage.setItem("loopback-name", e.target.value.trim());
  });
  $("btn-fb-email").addEventListener("click", () => {
    window.location.href = feedbackEmailUrl();
    toast("Opening your email app — just press send 📧");
  });
  $("btn-fb-github").addEventListener("click", () => {
    window.open(feedbackIssueUrl(), "_blank", "noopener");
  });
  $("btn-whatsnew-ok").addEventListener("click", () => { $("whatsnew").hidden = true; });
  maybeShowWhatsNew();
  $("btn-update-now").addEventListener("click", applyUpdate);
  // Check on open, whenever the app comes back to the foreground (the
  // reopened-from-the-app-switcher case that left phones on stale versions),
  // and every 15 minutes while it stays open. Offline checks fail silently.
  checkForUpdate();
  document.addEventListener("visibilitychange", () => {
    if (document.visibilityState === "visible") checkForUpdate();
  });
  setInterval(checkForUpdate, 15 * 60 * 1000);
  $("btn-collapse").addEventListener("click", () => {
    const collapsed = $("plan-panel").classList.toggle("collapsed");
    $("btn-collapse").textContent = collapsed ? "▴" : "▾";
    $("btn-collapse").title = collapsed ? "Expand the panel" : "Collapse the panel to see the map";
  });
  // Wake locks are released when the tab is backgrounded — take it back when
  // the runner returns to the app mid-run.
  document.addEventListener("visibilitychange", () => {
    if (nav && document.visibilityState === "visible") {
      acquireWakeLock();
      lastFix = null; // the jump since backgrounding is legitimate, not a glitch
    }
  });
  if ("speechSynthesis" in window) {
    pickVoice();
    speechSynthesis.onvoiceschanged = pickVoice;
  }
  updateRunsBadge();
  $("btn-mute").addEventListener("click", () => {
    voiceOn = !voiceOn;
    if (!voiceOn) speechSynthesis?.cancel();
    $("btn-mute").innerHTML = voiceOn
      ? '<span class="btn-icon">🔊</span>Voice'
      : '<span class="btn-icon">🔇</span>Muted';
  });

  if ("serviceWorker" in navigator) {
    navigator.serviceWorker.register("./sw.js", { updateViaCache: "none" }).catch(() => {
      // e.g. file:// or an unsupported browser — the app still works online
    });
    // When a newly deployed worker takes over, the page on screen is still the
    // old version. Offer the reload rather than forcing it, so a run or a
    // planned route in progress is never thrown away.
    let hadController = !!navigator.serviceWorker.controller;
    navigator.serviceWorker.addEventListener("controllerchange", () => {
      if (reloadingForUpdate) {
        location.reload(); // the Update now button is waiting on this
        return;
      }
      if (!hadController) {
        hadController = true; // first ever install, nothing stale on screen
        return;
      }
      const el = $("toast");
      toast("LoopBack has updated — tap here to reload", 60000);
      el.style.cursor = "pointer";
      el.addEventListener("click", () => location.reload(), { once: true });
    });
  }
}

init();
