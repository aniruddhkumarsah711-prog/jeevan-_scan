/* Connects the existing dashboard + simulator to drone_server.py.
   Loaded after the page's own script, so it can reuse its variables and functions. */
(() => {
  const token = new URLSearchParams(location.search).get("token") || "";
  if (typeof step !== "function") { alert("3D library did not load; live link not started."); return; }

  let t = null, online = false, lastSeq = 0, pinKey = "", siteKey = "", site = null, demo = false;
  // Keep the on-screen route, remove the invented targets and obstacles.
  let home, route;
  let area = null;                          // [north, east] metres from launch, chosen with Search Area
  function lanes(north, east) {             // 6 m apart: a little less than the thermal picture is wide at 12 m
    const n = Math.ceil(east / 6), points = [];
    for (let i = 0; i < n; i++) {
      const e = +((i + 0.5) * east / n).toFixed(1), ends = [{ n: 3, e }, { n: north, e }];
      points.push(...(i % 2 ? ends.reverse() : ends));
    }
    return points;
  }
  function adopt() {
    home = scenario.home;
    route = scenario.waypoints.slice(1, -1).map(p => ({ n: -(p.z - home.z), e: p.x - home.x }));
    scenario = { ...scenario, name: "LIVE DRONE LINK", targets: [], obstacles: [] };
    resetSim();
    dronePos = { x: home.x, y: 0.9, z: home.z };
    pinKey = siteKey = "";
    if (area) route = lanes(...area);
  }
  adopt();

  async function chooseArea() {
    const text = prompt("Area to search from the launch point, in metres: north x east (for example 40 x 30)", "40 x 30");
    if (text === null) return;
    const [north, east] = text.split(/[x×, ]+/).filter(Boolean).map(Number);
    if (!(north >= 6 && east >= 6)) return say("Give two numbers of 6 or more, like 40 x 30", false);
    if (Math.hypot(north, east) > 100 || lanes(north, east).length > 50) return say("Too big: stay within 100 m of launch", false);
    if (t && t.armed) return say("Land the drone first", false);
    area = [north, east];
    route = lanes(north, east);
    if (t && t.payload_simulated) await send("preview", { waypoints: route });
    say(`Area ${north} x ${east} m set (${route.length / 2} lines). Press Start SAR Flight.`, true);
  }

  // The page's labels promise more than the program does; say what is really there.
  $("st-gps").textContent = "2.GPS";
  $("vis-xray").textContent = "X-Ray (visual only)";
  $("tab-json").textContent = "Findings JSON";

  const bar = document.createElement("div");
  bar.style.cssText = "position:fixed;left:50%;bottom:6px;transform:translateX(-50%);z-index:999;background:#0f172a;border:1px solid #38bdf8;border-radius:8px;padding:6px 8px;display:flex;flex-wrap:wrap;gap:6px;align-items:center;font:11px monospace;color:#e2e8f0;max-width:96vw";
  bar.innerHTML = '<b id="lk-status">CONNECTING</b>' +
    [["motors_on","Motors On"],["motors_off","Motors Off"],["pause","Pause"],["resume","Resume"],["deploy_pod","Deploy Pod"],["stop_pod","Stop Pod"],["scan","Scan"],["retract_pod","Retract Pod"],["rth","Return Home"],["land","LAND"]]
      .concat([["area","Search Area"],["report","Victim Report"]]).map(([c, l]) => `<button class="btn" data-cmd="${c}" style="background:${c === "land" ? "#dc2626" : "#1e293b"};color:#fff;border:0;border-radius:4px;padding:4px 8px">${l}</button>`).join("") +
    '<span id="lk-reply"></span>';
  document.body.appendChild(bar);

  const crew = document.createElement("div");
  crew.style.cssText = "position:fixed;right:6px;bottom:52px;z-index:999;background:#450a0a;border:1px solid #f87171;border-radius:8px;padding:6px 8px;max-height:30vh;overflow:auto;font:11px monospace;color:#fecaca;max-width:46vw;display:none";
  document.body.appendChild(crew);
  function gps(d) {             // real drone only: launch point [lat, lon, altitude]
    const o = t.origin;
    return o ? [(o[0] + d.n / 111320).toFixed(6), (o[1] + d.e / (111320 * Math.cos(o[0] * Math.PI / 180))).toFixed(6)] : ["", ""];
  }
  function drawCrew() {
    const list = t.unchecked;
    crew.style.display = list.length ? "block" : "none";
    crew.textContent = "";
    [`NEEDS A CREW (${list.length}) - unconfirmed`, ...list.map((u, i) =>
      `C-${String(i + 1).padStart(2, "0")}: ${t.origin ? gps(u).join(", ") : `N${u.n} E${u.e} m from launch`} - ${u.why}`)]
      .forEach(line => { crew.appendChild(document.createElement("div")).textContent = line; });
  }

  function say(msg, ok) {
    $("lk-reply").textContent = msg;
    $("lk-reply").style.color = ok ? "#6ee7b7" : "#fca5a5";
    $("status-msg").textContent = msg;
    log(msg, ok ? "text-emerald-300" : "text-red-300");
  }

  async function send(cmd, args) {
    say(`> ${cmd} …`, true);
    try {
      const r = await fetch("/api/command", { method: "POST", signal: AbortSignal.timeout(46000),
        headers: { "Content-Type": "application/json", "X-Token": token }, body: JSON.stringify({ cmd, args }) });
      const j = await r.json();
      say(`${cmd}: ${j.message}`, j.ok);
      return j.ok;
    } catch (e) { say(`${cmd}: NO REPLY - check the drone before retrying`, false); }
  }

  bar.addEventListener("click", e => { const c = e.target.dataset.cmd; if (c === "report") return report(); if (c === "area") return chooseArea();
    if (c && (c !== "motors_on" || confirm("Motors will spin. Is everyone clear of the propellers?"))) send(c); });

  // Reset, Clear Session and scenario change: the drone program must forget the flight too.
  async function clearFlight(b) {
    if (!await send("reset")) return;                  // refused while flying
    if (b.id !== "btn-reset") b.onclick();             // the page's own action
    adopt();
    if (t && t.payload_simulated) await send("preview", { waypoints: route });     // new map and people
    say(b.id === "btn-clear-session" ? "Session cleared" : "Reset done. New site ready: press Start SAR Flight.", true);
  }

  function report() {
    if (!t || !(t.detections.length || t.unchecked.length)) return say("Nothing to report yet", false);
    const rows = [["id", "priority", "finding", "north_m", "east_m", "latitude", "longitude", "temp_c", "breaths_per_min", "confidence_pct", "simulated"]];
    t.detections.forEach(d => {
      rows.push([d.id, d.priority, d.verdict, d.n, d.e, ...gps(d), d.temp_c || "", d.rpm, d.confidence_pct, d.simulated]);
    });
    t.unchecked.forEach((u, i) => rows.push([`C-${String(i + 1).padStart(2, "0")}`, "NOT_CHECKED", u.why, u.n, u.e, ...gps(u), "", "", "", t.payload_simulated]));
    const a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([rows.map(r => r.map(v => `"${v}"`).join(",")).join("\n")], { type: "text/csv" }));
    a.download = "victim_report.csv"; a.click(); URL.revokeObjectURL(a.href);
  }

  // Take over the page's own buttons (capture phase runs before their handlers).
  const practice = { "btn-speed": "speed", "btn-net-loss": "net_loss", "btn-triple-loss": "triple_loss", "btn-restore": "restore" };
  document.addEventListener("click", e => {
    const b = e.target.closest && e.target.closest("button");
    if (!b) return;
    let run = null;
    if (b.id === "btn-sample") demo = true;                  // page shows its example numbers
    if (b.id === "btn-flight-start" || b.id === "btn-clear-session") demo = false;
    if (b.id === "btn-flight-start") run = () => confirm("Take off and fly the search route? Confirm the area is clear and the RC pilot is ready.") && send("start", { waypoints: route });
    else if (b.id === "btn-flight-rth") run = () => send("rth");
    else if (b.id === "btn-play") run = () => send(t && t.state === "PAUSED" ? "resume" : "pause");
    else if (practice[b.id]) run = async () => {
      if (await send(practice[b.id]) && b.id === "btn-speed") b.textContent = b.textContent === "1x" ? "2x" : "1x";
    };
    else if (["btn-reset", "btn-scn-plane", "btn-scn-collapse", "btn-clear-session"].includes(b.id)) run = () => clearFlight(b);
    if (run) { e.stopPropagation(); run(); }
  }, true);

  // 3D view follows telemetry instead of the built-in fake flight.
  const simStep = step;
  step = dt => {
    if (!t) return;
    // glide between position reports instead of jumping
    const goal = { x: home.x + t.e, y: t.alt + 0.9, z: home.z - t.n };
    const dx = goal.x - dronePos.x, dz = goal.z - dronePos.z;
    const k = Math.hypot(dx, dz) > 15 ? 1 : Math.min(1, dt * 9);
    if (Math.hypot(dx, dz) > 0.3) droneYaw = Math.atan2(-dx, -dz);
    dronePos = { x: dronePos.x + dx * k, y: dronePos.y + (goal.y - dronePos.y) * k, z: dronePos.z + dz * k };
    missionState = "LIVE_" + t.state;       // unknown to the sim's state machine
    rotorsActive = t.armed;
    podTargetDrop = t.pod_drop_m;
    running = true; networkLost = false; tripleLost = true;   // stop sim failsafes
    battery = Math.max(1, t.battery);
    if (t.state !== "PATH_RTH") pushCrumb();      // keep the line the drone is following back
    simStep(dt);
    battery = t.battery; tripleLost = false; networkLost = !online; activeTarget = lastInspected = null;
  };

  const simUI = updateUI;
  updateUI = () => {
    if (!t) return;
    simUI();
    const state = online ? t.state : "STALE";
    $("hud-state").textContent = state;
    $("flight-phase").textContent = state;
    $("hud-link").textContent = online && !(t.alert || "").startsWith("NETWORK") && t.state !== "PATH_RTH" ? "OK" : "LOST";
    $("alert-banner").classList.toggle("hidden", !t.alert);
    if (t.alert) $("alert-text").textContent = t.alert;
    $("hud-pod").textContent = t.pod_drop_m > 0 ? `${t.pod_drop_m.toFixed(1)}m` : "STOWED";
    $("flight-progress").textContent = t.waypoints ? `${Math.round(100 * t.waypoint / t.waypoints)}%` : "0%";
    $("mv-total").textContent = t.detections.length;
    $("btn-play").textContent = t.state === "PAUSED" ? "Resume" : "Pause";
    const last = t.detections[t.detections.length - 1];
    $("f-name").textContent = last ? `${last.id} ${last.priority}: ${last.rpm ? last.rpm + " breaths/min" : "no breathing found"}` : "Searching";
    $("f-note").textContent = last ? `${last.verdict}. Needs human check` : "No detections yet";
    const s = last || { thermal: 0, rgb: 0, radar: 0, confidence_pct: 0 };
    [["th", s.thermal, 35], ["rgb", s.rgb, 25], ["uwb", s.radar, 40]].forEach(([k, v, max]) => {
      $("b-" + k).style.width = `${100 * v / max}%`; $("v-" + k).textContent = `${v}/${max}`;
    });
    $("f-total").textContent = `${s.confidence_pct}%`;
  };

  const rgbImg = new Image(), webcam = document.createElement("canvas");
  let webcamReady = false;                 // draw the last finished picture, never a half-loaded one
  rgbImg.onload = () => { webcam.width = rgbImg.width; webcam.height = rgbImg.height; webcam.getContext("2d").drawImage(rgbImg, 0, 0); webcamReady = true; };

  // Practice camera: looks straight down on the simulated site (RGB lens 67 degrees, north up).
  function paintCamera(x, w, h) {
    x.fillStyle = "#050a14"; x.fillRect(0, 0, w, h);
    x.save();
    x.beginPath(); x.rect((w - Math.min(w, h / 0.75)) / 2, (h - Math.min(h, 0.75 * w)) / 2, Math.min(w, h / 0.75), Math.min(h, 0.75 * w)); x.clip();
    x.fillStyle = "#5b5146"; x.fillRect(0, 0, w, h);
    const s = t.site, alt = Math.max(2, t.alt), wide = 2 * alt * Math.tan(33.5 * Math.PI / 180);
    const pw = Math.min(w, h / 0.75), ph = 0.75 * pw, k = pw / wide;       // the sensor picture is 4:3
    const at = (n, e) => [w / 2 + (e - t.e) * k, h / 2 - (n - t.n) * k];
    for (let n = Math.floor((t.n - wide) / 2) * 2; n < t.n + wide; n += 2)        // rubble marks, so movement shows
      for (let e = Math.floor((t.e - wide) / 2) * 2; e < t.e + wide; e += 2) {
        const r = Math.abs(Math.sin(n * 12.9 + e * 78.2)), [px, py] = at(n + r, e + (r * 7) % 1);
        x.fillStyle = r > 0.5 ? "#6d6357" : "#463e35"; x.fillRect(px, py, (0.3 + r) * k, 0.3 * k);
      }
    const dot = (px, py, r, color) => { x.fillStyle = color; x.beginPath(); x.arc(px, py, r, 0, 2 * Math.PI); x.fill(); };
    (s ? s.objects : []).forEach(o => {
      const [px, py] = at(o.n, o.e);
      if (o.kind === "debris") dot(px, py, 0.8 * k, "#8a8076");
      else if (o.kind === "fire") { dot(px, py, 0.8 * k, "#ea580c"); dot(px, py, 0.4 * k, "#fde047"); }
      else { x.save(); x.translate(px, py); x.rotate((o.heading || 0) * Math.PI / 180);
             x.fillStyle = "#2563eb"; x.fillRect(-0.25 * k, -0.3 * k, 0.5 * k, 0.7 * k);
             x.fillStyle = "#1f2937"; x.fillRect(-0.2 * k, 0.4 * k, 0.4 * k, 0.55 * k);
             dot(0, -0.5 * k, 0.22 * k, "#e0ac7e"); x.restore(); }
    });
    (s ? s.boxes : []).forEach(([n, e, half]) => { const [px, py] = at(n + half, e - half); x.fillStyle = "#94a3b8"; x.fillRect(px, py, 2 * half * k, 2 * half * k); });
    if (t.armed) t.people.forEach(([u, v]) => {     // the detector reports from the drone's nose, the picture is north up
      const c = Math.cos(t.yaw * Math.PI / 180), q = Math.sin(t.yaw * Math.PI / 180), fwd = (0.5 - v) * wide * 0.75, right = (u - 0.5) * wide;
      const [px, py] = at(t.n + fwd * c - right * q, t.e + fwd * q + right * c);
      x.strokeStyle = "#34d399"; x.lineWidth = 2; x.strokeRect(px - 0.6 * k, py - 1 * k, 1.2 * k, 2.2 * k); });
    x.restore();
    x.fillStyle = "#e2e8f0"; x.font = "10px monospace"; x.fillText(`SIMULATED CAMERA  ${t.alt.toFixed(0)} m`, 6, 12);
  }
  const panel = (c, text) => {
    const x = c.getContext("2d");
    x.fillStyle = "#050a14"; x.fillRect(0, 0, c.width, c.height);
    x.fillStyle = "#94a3b8"; x.font = "10px monospace"; if (text) x.fillText(text, 8, 12);
    return x;
  };
  const heat = document.createElement("canvas");
  function paintThermal(img) {
    if (!img) return;
    heat.width = img[0].length; heat.height = img.length;
    const x = heat.getContext("2d"), px = x.createImageData(heat.width, heat.height);
    img.flat().forEach((v, i) => px.data.set(v > 60 ? [255, 255, 255, 255] : v >= 28 ? [249, 115, 22, 255]
      : [20 + (v - 18) * 6, 6, 60 + (v - 18) * 5, 255], 4 * i));
    x.putImageData(px, 0, 0);
  }
  function drawSensors() {
    const th = panel(thC, t && t.thermal ? "" : "NO THERMAL FEED");
    if (t && t.thermal) th.drawImage(heat, 0, 0, thC.width, thC.height);
    if (t && t.rgb) { const x = panel(rgbC, ""); if (webcamReady) x.drawImage(webcam, 0, 0, rgbC.width, rgbC.height); }
    else if (t && t.payload_simulated) paintCamera(rgbC.getContext("2d"), rgbC.width, rgbC.height);
    else panel(rgbC, "NO CAMERA FEED");
    const traces = t && t.radar || [], listening = t && t.pod_drop_m > 0;
    const u = panel(uwbC, traces.length ? (listening ? "pod scan" : "last pod scan") : listening ? "pod down - waiting for scan" : "NO RADAR SCAN YET");
    traces.forEach((trace, k) => {           // one line per distance band that has a signal
      const row = uwbC.height / traces.length, mid = row * (k + 0.5);
      u.strokeStyle = ["#22d3ee", "#facc15", "#f472b6", "#a3e635"][k % 4]; u.beginPath();
      trace.forEach((v, i) => u.lineTo(i * uwbC.width / 200, mid - v * row / 16));
      u.stroke();
    });
    const rates = t && t.breathing || [];
    $("uwb-status").textContent = rates.length > 1 ? `${rates.length} BREATHING` : rates.length ? "BREATHING" : traces.length ? "SCAN DATA" : "WAITING";
    $("uwb-rpm").textContent = `BPM: ${rates.length ? rates.join(" + ") : "--"}`;
  }

  // 3D view: the practice site as solid buildings; with real hardware, what the LiDAR mapped.
  const mapped = new THREE.Group(), blocks = new Map();
  const blockGeo = new THREE.BoxGeometry(1, 1, 1), blockMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8 });
  scene.add(mapped);
  function drawBuildings(list) {          // [key, x, z, width, height]
    const keys = new Set(list.map(b => b[0]));
    blocks.forEach((m, key) => { if (!keys.has(key)) { mapped.remove(m); blocks.delete(key); } });
    list.forEach(([key, x, z, w, h]) => {
      let m = blocks.get(key);
      if (!m) { m = new THREE.Mesh(blockGeo, blockMat); blocks.set(key, m); mapped.add(m); }
      m.scale.set(w, h, w); m.position.set(x, h / 2, z);
    });
  }

  // Practice people, fire and debris, drawn by the page's own world builder.
  function showSite(s) {
    const key = JSON.stringify(s && s.objects);
    if (key === siteKey) return;
    siteKey = key;
    scenario.targets = (s ? s.objects : []).map((o, i) => ({
      id: `SIM-${i + 1}`, name: o.kind, label: o.kind, x: home.x + o.e, z: home.z - o.n,
      humanY: 0.25, surfaceY: 0.2, depthM: 0, tempC: Math.round(o.temp), rpm: Math.round(o.rpm), turn: -(o.heading || 0) * Math.PI / 180,
      hasBreathing: o.kind === "person", rgbVisible: o.kind === "person", priority: "P2" }));
    buildWorld();                          // also clears the pins, so redraw them
    humanMeshes.forEach(m => m.g.rotation.y = m.t.turn || 0);
    pinKey = "";
  }

  const simPanels = drawPanels;
  drawPanels = () => {
    simPanels();
    drawSensors();
    // people on the small LiDAR map panel (same projection as the page uses)
    const cy = Math.cos(mapRot.yaw), sy = Math.sin(mapRot.yaw), cp = Math.cos(mapRot.pitch), sp = Math.sin(mapRot.pitch);
    const sc = Math.min(mapC.width, mapC.height) / 48;
    scenario.targets.filter(p => p.hasBreathing).forEach(p => {
      mapX.fillStyle = "#fde047"; mapX.beginPath();
      mapX.arc(mapC.width / 2 + (p.x * cy - p.z * sy) * sc, mapC.height * 0.62 + (p.x * sy + p.z * cy) * sp * sc, 3, 0, Math.PI * 2);
      mapX.fill();
    });
  };

  const simDash = renderDashboard;
  renderDashboard = () => {
    if (demo) { const was = simLaunchedOnce; simLaunchedOnce = false; simDash(); simLaunchedOnce = was; $("load-note").textContent = "DEMO DATA - not from the drone"; return; }
    Object.keys(dashData).forEach(k => delete dashData[k]);
    if (t && online) {
      if (t.connected) dashData["Hardware Monitor"] = dashData["Flight Controller"] = { live: true };
      if (t.healthy) dashData["GPS Navigation"] = { live: true };
      const n = t.detections.length, count = p => t.detections.filter(d => d.priority === p).length;
      dashData["Victim Register"] = { total_records: n, possible_candidates: n, high_priority_reviews: t.detections.filter(d => d.confidence_pct >= 75).length };
      dashData["Dispatch Report"] = { total_dispatch_records: n, priority_summary: { P1: count("P1"), P2: count("P2"), P3: count("P3") } };
      dashData["Emergency Manager"] = { emergency_management: { alert_level: t.battery <= 30 ? "HIGH" : n ? "MODERATE" : "NORMAL", system_status: t.state, communication_status: "LINK OK" } };
    }
    const was = simLaunchedOnce;
    simLaunchedOnce = false;                 // skip the sim's own dashboard sync
    simDash();
    simLaunchedOnce = was;
    $("load-note").textContent = online ? `LIVE: ${t.backend}${t.payload_simulated ? " (simulated payload)" : ""}` : "LINK LOST";
  };

  // Browsers slow a hidden tab's timers to as little as once a minute, which looked like a lost link.
  // A worker's timer keeps running.
  const ticker = new Worker(URL.createObjectURL(new Blob(["onmessage = e => setTimeout(() => postMessage(0), e.data)"])));
  ticker.onmessage = () => poll();
  let lastReply = Date.now();

  let shownSite = false;
  async function poll() {
    try {
      const r = await fetch("/api/state", { headers: { "X-Token": token }, signal: AbortSignal.timeout(5000) });
      if (!r.ok) throw new Error(r.status === 401 ? "BAD TOKEN" : "SERVER ERROR");
      t = await r.json();
      online = true;
      lastReply = Date.now();
      const newest = t.events.length ? t.events[t.events.length - 1].seq : 0;
      if (newest < lastSeq) lastSeq = 0;                       // server was restarted
      showSite(t.site);
      if (!shownSite) {                      // first load: show a site before take-off
        shownSite = true;
        if (t.payload_simulated && t.state === "IDLE" && !t.site.objects.length) send("preview", { waypoints: route });
      }
      drawCrew();
      const key = t.detections.map(d => d.id + d.n + d.e).join();
      if (key !== pinKey) { pinKey = key; pinGroup.clear(); pins = {}; }
      paintThermal(t.thermal);
      site = t.site;
      const solid = site
        ? site.boxes.map(([n, e, half, h]) => [`${n},${e}`, home.x + e, home.z - n, 2 * half, h])
        : t.map.map(([n, e, h]) => [`${n},${e}`, home.x + e, home.z - n, 0.95, h]);
      drawBuildings(solid);
      if (t.rgb) rgbImg.src = "data:image/jpeg;base64," + t.rgb; else webcamReady = false;
      scenario.obstacles = solid.map(([, x, z, w, h]) => ({ x, z, w, d: w, h }));
      discovered = Object.fromEntries(t.detections.map(d => [d.id, {
        id: d.id, label: "human_alive", temp_c: d.temp_c, priority: d.priority, confidence_pct: d.confidence_pct,
        rpm: d.rpm, depth_m: 0, name: d.id, pod_deployed: true, human_probability: { P1: "HIGH", P2: "MEDIUM", P3: "LOW" }[d.priority], dispatch_status: "NO_DISPATCH",
        coords: { x: +(home.x + d.e).toFixed(1), y: 0.2, z: +(home.z - d.n).toFixed(1) } }]));
      Object.values(discovered).forEach(d => addPin({ id: d.id, priority: d.priority, x: d.coords.x, z: d.coords.z, surfaceY: d.coords.y }));
      t.events.filter(ev => ev.seq > lastSeq).forEach(ev => {
        lastSeq = ev.seq;
        log(`[DRONE] ${ev.text}`, ev.level === "info" ? "text-cyan-300" : "text-amber-300");
      });
      $("lk-status").textContent = `${t.backend} ${t.state} ${t.battery.toFixed(0)}% · ${t.searched_m2} m² searched`;
      $("lk-status").style.color = "#6ee7b7";
    } catch (e) {
      if (e.message === "BAD TOKEN" || Date.now() - lastReply > 3000) {      // one slow reply is not a lost link
        online = false;
        $("lk-status").textContent = e.message === "BAD TOKEN" ? "BAD TOKEN - use the printed URL" : "LINK LOST";
        $("lk-status").style.color = "#fca5a5";
      }
    }
    ticker.postMessage(100);
  }
  poll();
})();
