// DH8D toolbar panel: load planning, aircraft state, doors and ground equipment, data link logon, options, sound.
// It talks to the aircraft only through L:DH8D_M_* variables (native/src/dh8d/efb/efb_menu.cpp):
//   command  L:DH8D_M_ARG, L:DH8D_M_ARG2, then L:DH8D_M_CMD; the aircraft answers with L:DH8D_M_ACK + 1. One command at a time.
//   status   L:DH8D_M_<name>, weights in kg.   Text (logon code, flight number, SimBrief ID): 3 characters of 7 bit per command.
// The logon code is sent to the aircraft and forgotten here: it is not stored, shown or logged by this panel.
(function () {
  "use strict";
  if (window.Element && !Element.prototype.closest) Element.prototype.closest = function (sel) {
    var e = this, m = Element.prototype.matches || Element.prototype.webkitMatchesSelector;
    while (e && e.nodeType === 1) { if (m.call(e, sel)) return e; e = e.parentElement; }
    return null;
  };
  var P = "L:DH8D_M_";
  function get(n) { try { return Number(SimVar.GetSimVarValue(P + n, "number")) || 0; } catch (e) { return 0; } }
  function put(n, v) { try { SimVar.SetSimVarValue(P + n, "number", v); } catch (e) { } }
  function $(id) { return document.getElementById(id); }
  function esc(s) { return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/"/g, "&quot;"); }

  // ---- commands
  var C = { PAX: 1, CARGO: 2, FUEL: 3, PRESET: 4, LOAD: 5, BOARD: 6, DEBOARD: 7, REFUEL: 8, STATE: 10, STATE_X: 11, DOOR: 12, GPU: 13, CHOCKS: 14, TUG: 15, STEER: 16, COVERS: 17,
            TEXT: 20, DL: 21, OFP: 22, OFP_LOAD: 23, OFP_PERF: 24, UPLINK: 25, OFP_NOW: 26, OPT: 30, SLOT_LOAD: 31, SLOT_SAVE: 32, IMPORT: 33 };
  var queue = [], wait = null;
  function cmd(c, a, b) {
    a = Number(a) || 0; b = Number(b) || 0;
    // a slider sends only its last value (an older one that still waits is replaced); text parts are never replaced
    if (c !== C.TEXT && c !== C.TUG && c !== C.PRESET) for (var i = 0; i < queue.length; i++) if (queue[i][0] === c && queue[i][2] === b) { queue[i][1] = a; return; }
    queue.push([c, a, b]);
  }
  function pump() {
    var now = Date.now();
    if (wait) { if (get("ACK") !== wait.ack) wait = null; else if (now - wait.t > 3000) { wait = null; queue = []; toast("The aircraft did not answer"); } else return; }
    if (!queue.length || !S.READY) return;
    var q = queue.shift(); wait = { ack: get("ACK"), t: now };
    put("ARG", q[1]); put("ARG2", q[2]); put("CMD", q[0]);
  }
  function sendText(target, s) {
    s = String(s).replace(/[^\x20-\x7e]/g, "").slice(0, 40);
    var n = Math.max(1, Math.ceil(s.length / 3));
    for (var i = 0; i < n; i++) {
      var v = 0; for (var k = 0; k < 3; k++) v = v * 128 + (i * 3 + k < s.length ? s.charCodeAt(i * 3 + k) : 0);
      cmd(C.TEXT, v, i + (i === n - 1 ? 64 : 0) + target * 256);
    }
  }

  // ---- status
  var KEYS = ["READY", "PAX", "CARGO", "FUEL", "ZFW", "TOW", "LW", "CG_T", "CG_MIN", "TRIM", "WARN", "L_ZFW", "L_TOW", "L_FUEL", "L_PAX", "L_CG", "BRD", "BRDP", "REFU", "TGT", "JOB", "JOBP", "CAN",
              "DOORS", "GPU", "CHK", "TUGS", "TUGV", "TUGD", "GSX", "GSX_B", "GSX_D", "GSX_R", "GSX_P", "LINK", "UNREAD", "FLT_A", "FLT_B", "SBID", "OFP", "ORIG", "DEST", "O_BLK", "O_PAX", "O_ETE", "UPL", "ENG", "PARKED", "GPU_DC", "GPU_AC", "SL_USED", "SL_CAN", "SL_POS", "SL_SAVE", "COV", "FPS", "RTE"];
  var N_SLOT = 6, N_NAME = 4, SN = [];
  var N_OPT = 28, S = { READY: 0 }, O = [];
  function unpack(v) { var r = ""; v = Math.round(v); for (var k = 0; k < 4; k++) { var d = v % 37; v = Math.floor(v / 37); if (d) r = (d < 11 ? String(d - 1) : String.fromCharCode(54 + d)) + r; } return r; }
  function name7(v) { var r = ""; v = Math.round(v); for (var k = 0; k < 7; k++) { var d = v % 128; v = Math.floor(v / 128); if (d > 31) r = String.fromCharCode(d) + r; } return r; }
  function bit(m, k) { return Math.floor(m / Math.pow(2, k)) % 2 === 1; }
  var LB = 2.20462262;
  function lb() { return O[0] > 0.5; }
  function wt(kg) { var s = String(Math.round(lb() ? kg * LB : kg)); return s.replace(/\B(?=(\d{3})+(?!\d))/g, ",") + (lb() ? " lb" : " kg"); }
  function set(id, t) { var e = $(id); if (e && e.textContent !== t) e.textContent = t; }
  function cls(e, c, on) { if (typeof e === "string") e = $(e); if (e) e.classList.toggle(c, !!on); }
  function state(id, t, c) { var e = $(id); if (!e) return; set(id, t); var k = "state" + (c ? " " + c : ""); if (e.className !== k) e.className = k; }

  // ---- building blocks
  var FIELD = {}, SLIDER = {}, OPTS = [];
  function row(l, small, r, c) { return '<div class="row ' + (c || "") + '"><div class="l">' + l + (small ? "<small>" + small + "</small>" : "") + '</div><div class="r">' + r + "</div></div>"; }
  function btn(act, t, c, id) { return '<button class="btn ' + (c || "") + '" data-act="' + act + '"' + (id ? ' id="' + id + '"' : "") + ">" + t + "</button>"; }
  function card(t, body, id) { return '<div class="card"' + (id ? ' id="' + id + '"' : "") + "><h3>" + t + "</h3>" + body + "</div>"; }
  function slider(id, label, small, max, step, read, fmt, send) {
    SLIDER[id] = { max: max, step: step, read: read, fmt: fmt, send: send, hold: 0, v: 0 };
    return row(label, small, btn("-" + id, "&#8722;", "pm") + '<div class="track" data-sl="' + id + '"><i></i><em></em></div>' + btn("+" + id, "+", "pm") + '<div class="val" id="v_' + id + '"></div>', "fold");
  }
  function seg(i, label, small, names) {
    OPTS.push(i); var b = "";
    for (var k = 0; k < names.length; k++) b += '<button data-opt="' + i + '" data-v="' + k + '">' + names[k] + "</button>";
    return row(label, small, '<div class="seg" id="o_' + i + '">' + b + "</div>", "fold");
  }
  function sw(i, label, small, inv) { return '<div class="row" id="o_' + i + '" data-sw="' + i + '"' + (inv ? ' data-inv="1"' : "") + '><div class="l">' + label + (small ? "<small>" + small + "</small>" : "") + '</div><div class="r"><div class="sw"><i></i></div></div></div>'; }
  function field(id, label, small, max, target, secret) {
    FIELD[id] = { target: target, secret: secret, max: max };
    return row(label, small, '<input id="' + id + '" type="' + (secret ? ["pass", "word"].join("") : "text") + '" maxlength="' + max + '" autocomplete="off" spellcheck="false" placeholder="Click, then type or paste"/>' +
      (secret ? btn("show:" + id, "Show") : "") + btn("save:" + id, "Save", "go"), "fold");
  }

  var STATES = [["Cold &amp; dark", "Everything off, doors shut, chocks in place."], ["Turnaround (APU)", "APU running and powering the aircraft."], ["Ready for taxi", "Both engines running, systems set for taxi."], ["Ready for takeoff", "Set up for takeoff."]];
  var DOORS = ["Passenger door with stairs, front left", "Passenger door, rear left", "Baggage door, rear", "Baggage door, front", "Emergency exit, front right", "Service door, rear right", "Baggage door inside, front",
               "Nose compartment, left upper", "Nose compartment, left lower", "Nose compartment, right upper", "Nose compartment, right lower"];
  var LINKS = [["Off", ""], ["Logon code missing", "warn"], ["On", "ok"], ["On line", "ok"], ["Connected to a station", "ok"], ["No answer from the network", "bad"]];
  var GS = ["", "Can be called", "Not available here", "Skipped", "Requested", "In progress", "Finished"];

  function build() {
    $("p_load").innerHTML =
      card("Planned load",
        slider("pax", "Passengers", "", 78, 1, function () { return S.PAX; }, function (v) { return Math.round(v) + " of 78"; }, function (v) { cmd(C.PAX, v); }) +
        slider("cargo", "Baggage and cargo", "", 1760, 20, function () { return S.CARGO; }, wt, function (v) { cmd(C.CARGO, v); }) +
        slider("fuel", "Fuel", "", 5318, 50, function () { return S.FUEL; }, wt, function (v) { cmd(C.FUEL, v); }) +
        row("Fill the seats", "", '<div class="seg"><button data-act="pre:0">Empty</button><button data-act="pre:1">25 %</button><button data-act="pre:2">50 %</button><button data-act="pre:3">75 %</button><button data-act="pre:4">Full</button></div>', "fold")) +
      '<div class="note warn hidden" id="lwarn"></div>' +
      card("Load the aircraft",
        row("Passengers and baggage", '<span id="brd_t"></span>', btn("board", "Board", "go", "b_board") + btn("deboard", "Deboard", "", "b_deboard")) + '<div class="bar" id="brd_b"><i></i></div>' +
        row("Fuel", '<span id="ref_t"></span>', btn("refuel", "Refuel", "", "b_refuel")) +
        row("Everything at once", "Passengers, baggage and fuel without waiting.", btn("arm:loadnow", "Load now", "", "b_loadnow"))) +
      card("On board now", row("Passengers", "", '<span class="state" id="n_pax"></span>') + row("Fuel", "", '<span class="state" id="n_fuel"></span>') + row("Zero fuel weight", "", '<span class="state" id="n_zfw"></span>') +
        row("Weight", "", '<span class="state" id="n_tow"></span>') + row("Centre of gravity", "", '<span class="state" id="n_cg"></span>'));

    var ASK = '<div class="row"><div class="l">Covers and ties on in Cold &amp; Dark:</div><div class="r"><div class="seg"><button data-opt="27" data-v="1">YES</button><button data-opt="27" data-v="0">NO</button></div></div></div>';
    var st = ""; STATES.forEach(function (x, k) { st += row(x[0], x[1], btn("arm:state:" + k, "Apply", "", "b_st" + k)) + (k ? "" : ASK); });
    var sl = ""; for (var q = 0; q < N_SLOT; q++) sl += row('<span id="sl_n' + q + '"></span>', '<span id="sl_t' + q + '"></span>', btn("arm:slload:" + q, "Load", "go", "b_sll" + q) + btn("arm:slsave:" + q, "Save", "", "b_sls" + q), "fold");
    var dr = ""; DOORS.forEach(function (x, k) { dr += '<div class="row" id="dr_' + k + '" data-door="' + k + '"><div class="l">' + x + '</div><div class="r"><div class="sw"><i></i></div></div></div>'; });
    $("p_ac").innerHTML =
      '<div class="note warn hidden" id="parked">Doors, ground equipment and aircraft states work on the ground, stopped.</div>' +
      card("Set up the aircraft", '<div id="job" class="hidden">' + row('<span id="job_t"></span>', "", btn("statex", "Cancel", "stop")) + '<div class="bar" id="job_b"><i></i></div></div>' + st) +
      card("My states", sl + '<div class="hint">A state holds the whole aircraft as it was saved. Names and the saved position are set on the tablet: Ground Services &amp; Panel States, Aircraft state.</div>') +
      card("Ground services", row("Boarding", "", '<span class="state" id="g_b"></span>') + row("Deboarding", "", '<span class="state" id="g_d"></span>') + row("Refuelling", "", '<span class="state" id="g_r"></span>') +
        row("Pushback", "", '<span class="state" id="g_p"></span>') + '<div class="hint" id="g_hint"></div>') +
      card("Ground equipment", '<div class="row" id="gpudc" data-tg="gpudc"><div class="l">DC ground power</div><div class="r"><div class="sw"><i></i></div></div></div><div class="row" id="gpuac" data-tg="gpuac"><div class="l">AC ground power</div><div class="r"><div class="sw"><i></i></div></div></div>' +
        '<div class="row" id="chk" data-tg="chk"><div class="l">Wheel chocks</div><div class="r"><div class="sw"><i></i></div></div></div>' +
        '<div class="row" id="cov" data-tg="cov"><div class="l">Covers<small>Engine intakes with propeller ties, pitot probes and stall vanes. Take them off before the start.</small></div><div class="r"><div class="sw"><i></i></div></div></div>' + ASK) +
      card("Pushback without an add-on", row("Tug", '<span id="tug_t"></span>', btn("tug:1", "Connect", "", "b_tug") + btn("tug:2", "Push back", "go", "b_push") + btn("tug:3", "Pull forward", "", "b_pull") + btn("tug:4", "Stop", "stop", "b_stop"), "fold") +
        row("Steering", "Tail to the left or right.", '<div class="seg" id="steer"><button data-act="steer:-1">Left</button><button data-act="steer:-0.5">Half left</button><button data-act="steer:0">Straight</button><button data-act="steer:0.5">Half right</button><button data-act="steer:1">Right</button></div>', "fold")) +
      card("Doors", dr);

    $("p_dl").innerHTML =
      card("Hoppie data link",
        row("Status", "", '<span class="state" id="d_link"></span>') +
        field("f_logon", "Logon code", "From your Hoppie registration e-mail. Paste with Ctrl+V. Saving an empty field deletes the code.", 40, 1, true) +
        row("Data link", "", '<div class="sw" id="d_on" data-tg="dl"><i></i></div>') +
        row("Messages not read", "Read and answer them in the FMS or on the tablet.", '<span class="state" id="d_unread"></span>')) +
      card("Flight", field("f_flt", "Flight number", '<span id="d_flt"></span>', 8, 2, false)) +
      card("SimBrief", field("f_sb", "Pilot ID or user name", '<span id="d_sb"></span>', 40, 3, true) +
        row("Flight plan", '<span id="d_ofp"></span>', btn("ofp", "Get flight plan", "go"), "fold") +
        row("Load the aircraft", "Passengers, baggage and fuel of the flight plan, at once.", btn("ofpnow", "Load payload and fuel", "go", "b_ofpn"), "fold") +
        row("Use it", "", btn("ofpload", "Plan only", "", "b_ofpl") + btn("ofpperf", "Performance", "", "b_ofpp")) +
        row("Send to the FMS", "", btn("upl:1", "FMS 1", "", "b_up1") + btn("upl:2", "FMS 2", "", "b_up2") + btn("upl:0", "Both", "", "b_up0")), "sb_card") +
      card("Route from Sim",
        row("Simulator route", '<span id="d_rte"></span>', btn("rteimp", "Import Route", "go")) +
        row("Send to the FMS", "The planner route has no fuel, weights, winds, or alternate.",
          '<span id="rte_sync">' + btn("upl:0", "Send the route to the FMS", "", "b_rte0") + "</span>" +
          '<span id="rte_split">' + btn("upl:1", "Route to FMS 1", "", "b_rte1") + btn("upl:2", "Route to FMS 2", "", "b_rte2") + "</span>"), "rte_card");

    var SY = ["Off", "From captain", "From first officer"];
    $("p_opt").innerHTML =
      card("Units and weights", seg(0, "Weights", "", ["kg", "lb"]) + seg(1, "Altimeter setting", "", ["hPa", "inHg"]) + seg(18, "Weight variant", "Certified weights of the aircraft.", ["Basic", "Interm.", "High", "Enh. high", "Low"]) +
        slider("paxkg", "Passenger mass", "With carry-on bags.", 110, 1, function () { return O[19]; }, wt, function (v) { cmd(C.OPT, Math.max(60, v), 19); }) +
        slider("bagkg", "Checked bags per passenger", "", 30, 1, function () { return O[20]; }, wt, function (v) { cmd(C.OPT, v, 20); })) +
      card("Displays and FMS", seg(2, "Flight director", "", ["Two bars", "One symbol"]) + sw(10, "Copy the route between FMS 1 and 2", "Off: each FMS keeps its own route.") + sw(26, "APU on the fuel page", "Adds the APU to page FUEL 5/5 of the FMS.") + seg(7, "Same altimeter setting", "", SY) + seg(8, "Same minimums", "", SY) + seg(9, "Same display brightness", "", SY)) +
      card("Cockpit", sw(3, "Steep approach switch", "Adds the switch beside the landing flap selector.") + sw(22, "MTOP key", "Off: a blank plate on the engine control panel, as on most aircraft.") + seg(4, "Registration plate", "", ["By registration", "Label", "Engraved"]) + sw(5, "Airspeed limitations placard", "", 1) + sw(6, "Speed card", "", 1) +
        sw(11, "Captain's yoke", "", 1) + sw(12, "First officer's yoke", "", 1) + sw(24, "Yoke clipboards", "", 1) + seg(25, "Yoke hub covers", "", ["Silver", "Black"]) + seg(13, "Wear on the yokes", "", ["Off", "Light", "Strong"])) +
      card("Exterior", seg(23, "Landing and taxi lights", "", ["LED", "Halogen"])) +
      card("Realism", seg(14, "Random failures", "", ["Off", "Low", "Medium", "High"]) +
        row("When the aircraft loads", "Applied at the next load.", '<div class="seg" id="o_21"><button data-opt="21" data-v="-1">As the sim</button><button data-opt="21" data-v="0">Cold &amp; dark</button><button data-opt="21" data-v="1">Turnaround</button><button data-opt="21" data-v="2">Taxi</button></div>', "fold") +
        row("One of my states instead", '<span id="d21"></span>', '<div class="seg" id="o_21s">' + [1, 2, 3, 4, 5, 6].map(function (n) { return '<button data-opt="21" data-v="' + (99 + n) + '" id="d21_' + n + '">' + n + "</button>"; }).join("") + "</div>", "fold"));
    OPTS.push(21);

    function vol(id, i, l, s) { return slider(id, l, s, 100, 5, function () { return O[i]; }, function (v) { return Math.round(v) + " %"; }, function (v) { cmd(C.OPT, v, i); }); }
    $("p_snd").innerHTML = card("Volume", vol("vall", 15, "All sounds of the aircraft", "") + vol("veng", 16, "Engines and propellers", "") + vol("venv", 17, "Cockpit surroundings", "Fans, wind, rain.")) +
      '<div class="hint">The simulator\'s own volume settings apply on top of these.</div>';
  }

  // ---- show
  function bar(id, on, f) { var e = $(id); if (!e) return; cls(e, "hidden", !on); e.firstChild.style.width = Math.round(Math.max(0, Math.min(1, f)) * 100) + "%"; }
  function show() {
    var on = S.READY > 0.5;
    cls("offline", "hidden", on); set("conn", on ? (unpack(S.FLT_A) + unpack(S.FLT_B) || "Connected") : "Waiting for the aircraft"); cls("conn", "ok", on);
    PAGES.forEach(function (p) { $("p_" + p).style.opacity = on ? 1 : 0.4; $("p_" + p).style.pointerEvents = on ? "auto" : "none"; });
    if (!on) return;
    set("k_zfw", wt(S.ZFW)); set("k_tow", wt(S.TOW)); set("k_cg", S.CG_T.toFixed(1) + " %"); set("k_trim", S.TRIM.toFixed(1) + " NU");
    for (var id in SLIDER) { var s = SLIDER[id]; if (!s.drag && Date.now() > s.hold) draw(id, s.read()); }
    var w = [], W = S.WARN | 0;
    if (W & 1) w.push("zero fuel weight too high"); if (W & 2) w.push("takeoff weight too high"); if (W & 4) w.push("landing weight too high"); if (W & 8) w.push("centre of gravity outside the limits"); if (W & 16) w.push("baggage hold overloaded");
    cls("lwarn", "hidden", !w.length); if (w.length) { var t = w.join(", "); set("lwarn", t.charAt(0).toUpperCase() + t.slice(1) + "."); }
    set("brd_t", S.BRD ? (S.BRD > 0 && S.BRD !== 2 ? "Boarding " : "Deboarding ") + Math.round(S.BRDP * 100) + " %" : S.GSX_B === 5 ? "Boarding by the ground services" : S.GSX_D === 5 ? "Deboarding by the ground services" : ""); bar("brd_b", S.BRD, S.BRDP);
    set("ref_t", S.REFU ? "Refuelling to " + wt(S.TGT) + ", " + wt(S.L_FUEL) + " on board" : wt(S.L_FUEL) + " on board"); cls("b_refuel", "dis", S.REFU > 0.5);
    set("n_pax", String(Math.round(S.L_PAX))); set("n_fuel", wt(S.L_FUEL)); set("n_zfw", wt(S.L_ZFW)); set("n_tow", wt(S.L_TOW)); set("n_cg", S.L_CG.toFixed(1) + " % MAC");
    // aircraft
    cls("parked", "hidden", S.PARKED > 0.5);
    for (var k = 0; k < 4; k++) cls("b_st" + k, "dis", !((S.CAN >> k) & 1) || S.JOB > 0);
    cls("job", "hidden", !(S.JOB > 0)); if (S.JOB > 0) { var own = S.JOB >= 100; if (own) set("job_t", "Loading: " + (SN[S.JOB - 100] || "")); else $("job_t").innerHTML = "Preparing: " + STATES[Math.min(3, S.JOB - 1)][0]; cls(document.querySelector('[data-act="statex"]'), "hidden", own); bar("job_b", 1, S.JOBP); }
    for (k = 0; k < N_SLOT; k++) {
      var used = bit(S.SL_USED, k); set("sl_n" + k, used ? SN[k] : "Slot " + (k + 1)); set("sl_t" + k, !used ? "Empty" : bit(S.SL_POS, k) ? "Moves the aircraft to the saved position" : "Without position");
      cls("b_sll" + k, "dis", !bit(S.SL_CAN, k)); cls("b_sls" + k, "dis", S.SL_SAVE < 0.5); cls("d21_" + (k + 1), "dis", !used); cls("d21_" + (k + 1), "on", Math.round(O[21]) === 100 + k);
    }
    set("d21", O[21] >= 100 ? SN[Math.round(O[21]) - 100] || "" : "None chosen");
    for (k = 0; k < DOORS.length; k++) cls("dr_" + k, "on", (S.DOORS >> k) & 1);
    cls("gpudc", "on", S.GPU_DC > 0.5); cls("gpuac", "on", S.GPU_AC > 0.5); cls("chk", "on", S.CHK > 0.5); cls("cov", "on", S.COV > 0.5);
    [["g_b", S.GSX_B], ["g_d", S.GSX_D], ["g_r", S.GSX_R], ["g_p", S.GSX_P]].forEach(function (g) { var v = S.GSX ? Math.round(g[1]) : 0; state(g[0], S.GSX ? GS[v] || "\u2013" : "\u2013", v === 5 ? "ok" : v === 4 ? "warn" : ""); });
    set("g_hint", S.GSX ? "Call the services in their own menu. Doors, passengers, baggage and fuel follow them." : "No ground services add-on is running. The tablet and this panel load the aircraft on their own.");
    set("tug_t", S.TUGS > 1.5 ? "Moving, " + Math.abs(S.TUGV).toFixed(1) + " kt" : S.TUGS > 0.5 ? "Connected" : S.GSX_P === 5 ? "Pushback by the ground services" : "Not connected");
    var tug = S.TUGS > 0.5; set("b_tug", tug ? "Disconnect" : "Connect"); $("b_tug").setAttribute("data-act", tug ? "tug:0" : "tug:1");
    cls("b_push", "dis", !tug || S.TUGS > 1.5); cls("b_pull", "dis", !tug || S.TUGS > 1.5); cls("b_stop", "dis", S.TUGS < 1.5);
    each($("steer").children, function (b) { b.classList.toggle("on", tug && Math.abs(+b.getAttribute("data-act").slice(6) - S.TUGD) < 0.05); });
    // data link
    var L = LINKS[Math.round(S.LINK)] || LINKS[0]; state("d_link", L[0], L[1]); cls("d_on", "on", S.LINK > 0.5); state("d_unread", String(Math.round(S.UNREAD)), S.UNREAD > 0 ? "ok" : "");
    var f = unpack(S.FLT_A) + unpack(S.FLT_B); set("d_flt", f ? "Now: " + f : "Not set. 2 to 8 letters and digits.");
    var simPlan = Math.round(S.FPS) === 0;
    cls("sb_card", "hidden", simPlan);
    cls("rte_card", "hidden", !simPlan);
    var rte = S.RTE > 0.5, ro = unpack(S.ORIG), rd = unpack(S.DEST);
    set("d_rte", rte && ro && rd ? ro + " to " + rd : "Import the route from the flight planner.");
    cls("rte_sync", "hidden", !(O[10] > 0.5));
    cls("rte_split", "hidden", O[10] > 0.5);
    ["b_rte0", "b_rte1", "b_rte2"].forEach(function (b) { cls(b, "dis", !rte); });
    set("d_sb", S.SBID ? "Saved." : "Not set.");
    var ofp = Math.round(S.OFP), h = Math.floor(S.O_ETE / 3600), m = Math.round((S.O_ETE % 3600) / 60);
    set("d_ofp", ofp === 1 ? "Loading\u2026" : ofp === 2 ? unpack(S.ORIG) + " to " + unpack(S.DEST) + ", " + Math.round(S.O_PAX) + " passengers, block fuel " + wt(S.O_BLK) + (S.O_ETE ? ", " + h + " h " + (m < 10 ? "0" : "") + m : "") : ofp === 3 ? "Could not be loaded. Check the ID and the connection." : "None loaded.");
    ["b_ofpn", "b_ofpl", "b_ofpp", "b_up0", "b_up1", "b_up2"].forEach(function (b) { cls(b, "dis", ofp !== 2); });
    // options
    OPTS.forEach(function (i) { var g = $("o_" + i); if (g) each(g.children, function (b) { b.classList.toggle("on", +b.getAttribute("data-v") === Math.round(O[i])); }); });
    each(document.querySelectorAll('[data-opt="27"]'), function (b) { b.classList.toggle("on", +b.getAttribute("data-v") === (O[27] > 0.5 ? 1 : 0)); });
    each(document.querySelectorAll("[data-sw]"), function (e) { var v = O[+e.getAttribute("data-sw")] > 0.5; e.classList.toggle("on", e.getAttribute("data-inv") ? !v : v); });
  }
  function each(l, fn) { for (var i = 0; i < l.length; i++) fn(l[i]); }
  function draw(id, v) {
    var s = SLIDER[id], t = document.querySelector('[data-sl="' + id + '"]'); s.v = v;
    var p = Math.max(0, Math.min(1, v / s.max)) * 100 + "%"; t.children[0].style.width = p; t.children[1].style.left = p; set("v_" + id, s.fmt(v));
  }
  function move(id, v, done) {
    var s = SLIDER[id]; v = Math.max(0, Math.min(s.max, Math.round(v / s.step) * s.step)); if (id === "paxkg") v = Math.max(60, v);
    if (v > s.max - s.step / 2) v = s.max;
    draw(id, v); s.hold = Date.now() + 900; if (done || Date.now() - (s.sent || 0) > 250) { s.sent = Date.now(); s.send(v); }
  }

  // ---- input
  var tT = 0; function toast(t) { var e = $("toast"); if (!e) return; e.textContent = t; cls(e, "hidden", false); clearTimeout(tT); tT = setTimeout(function () { cls(e, "hidden", true); }, 2600); }
  var armed = null, aT = 0;
  function disarm() { if (armed) { armed.classList.remove("arm"); armed.textContent = armed.getAttribute("data-was"); armed = null; } clearTimeout(aT); }
  function act(a, b) {
    var q = a.split(":");
    if (q[0] === "arm") {                               // second click within 4 s confirms
      if (armed !== b) { disarm(); armed = b; b.setAttribute("data-was", b.textContent); b.textContent = "Confirm"; b.classList.add("arm"); aT = setTimeout(disarm, 4000); return; }
      disarm(); q.shift();
    }
    switch (q[0]) {
      case "pre": cmd(C.PRESET, q[1]); break;
      case "board": cmd(C.BOARD); break;
      case "deboard": cmd(C.DEBOARD); break;
      case "refuel": cmd(C.REFUEL); break;
      case "loadnow": cmd(C.LOAD); break;
      case "state": cmd(C.STATE, q[1]); break;
      case "statex": cmd(C.STATE_X); break;
      case "slload": cmd(C.SLOT_LOAD, q[1]); break;
      case "slsave": cmd(C.SLOT_SAVE, q[1]); break;
      case "tug": cmd(C.TUG, 0, q[1]); break;
      case "steer": cmd(C.STEER, q[1]); break;
      case "ofp": cmd(C.OFP); break;
      case "ofpnow":
        if (S.PARKED < 0.5) { toast("Loading works on the ground, stopped"); break; }
        if (S.BRD) { toast("Boarding is running: wait for it or stop it first"); break; }
        cmd(C.OFP_NOW); toast("Loading " + Math.round(S.O_PAX) + " passengers and " + wt(S.O_BLK) + " of fuel"); break;
      case "ofpload": cmd(C.OFP_LOAD); toast("Plan only: nothing loaded into the aircraft yet"); break;
      case "ofpperf": cmd(C.OFP_PERF); toast("Performance page filled in"); break;
      case "upl": cmd(C.UPLINK, q[1]); break;
      case "rteimp": cmd(C.IMPORT); break;
      case "show": var i = $(q[1]), hid = i.type === "password"; i.type = hid ? "text" : "password"; b.textContent = hid ? "Hide" : "Show"; break;
      case "save": save(q[1]); break;
      default:
        var s = SLIDER[a.slice(1)]; if (s) move(a.slice(1), s.v + (a.charAt(0) === "+" ? s.step : -s.step), true);
    }
  }
  function save(id) {
    var f = FIELD[id], e = $(id), v = e.value.replace(/\s+/g, "");
    if (f.target === 2) { v = v.toUpperCase(); if (!/^[A-Z0-9]{2,8}$/.test(v)) { toast("2 to 8 letters and digits"); return; } }
    if (f.target === 1 && v && v.length < 4) { toast("The logon code is too short"); return; }
    if (!S.READY) return;
    sendText(f.target, v); e.value = ""; if (f.secret) { e.type = "password"; var s = document.querySelector('[data-act="show:' + id + '"]'); if (s) s.textContent = "Show"; }
    e.blur(); toast(v ? "Saved in the aircraft" : "Deleted");
  }
  function wire() {
    var app = $("app"), drag = null;
    app.addEventListener("click", function (ev) {
      var t = ev.target, b = t.closest("[data-tab]"); if (b) { tab(b.getAttribute("data-tab")); return; }
      b = t.closest("[data-act]"); if (b) { act(b.getAttribute("data-act"), b); return; }
      b = t.closest("[data-opt]"); if (b) { var i = +b.getAttribute("data-opt"); O[i] = +b.getAttribute("data-v"); cmd(C.OPT, O[i], i); quiet(); show(); return; }
      b = t.closest("[data-sw]"); if (b) { var k = +b.getAttribute("data-sw"); O[k] = O[k] > 0.5 ? 0 : 1; cmd(C.OPT, O[k], k); quiet(); show(); return; }
      b = t.closest("[data-door]"); if (b) { var d = +b.getAttribute("data-door"); cmd(C.DOOR, (S.DOORS >> d) & 1 ? 0 : 1, d); return; }
      b = t.closest("[data-tg]"); if (b) { var g = b.getAttribute("data-tg"); if (g === "gpudc") cmd(C.GPU, S.GPU_DC > 0.5 ? 0 : 1, 1); else if (g === "gpuac") cmd(C.GPU, S.GPU_AC > 0.5 ? 0 : 1, 2); else if (g === "chk") cmd(C.CHOCKS, S.CHK > 0.5 ? 0 : 1); else if (g === "cov") cmd(C.COVERS, S.COV > 0.5 ? 0 : 1); else cmd(C.DL, S.LINK > 0.5 ? 0 : 1); }
    });
    function at(ev) { var t = drag.el, r = t.getBoundingClientRect(); return (ev.clientX - r.left) / (r.width || 1) * SLIDER[drag.id].max; }
    app.addEventListener("mousedown", function (ev) { var t = ev.target.closest("[data-sl]"); if (!t || ev.button) return; drag = { el: t, id: t.getAttribute("data-sl") }; SLIDER[drag.id].drag = true; move(drag.id, at(ev), false); ev.preventDefault(); });
    document.addEventListener("mousemove", function (ev) { if (drag) move(drag.id, at(ev), false); });
    function up() { if (!drag) return; var s = SLIDER[drag.id]; s.drag = false; move(drag.id, s.v, true); drag = null; }
    document.addEventListener("mouseup", up); app.addEventListener("mouseleave", up);
    // typing: the simulator must not take the keys while a field is active
    each(app.querySelectorAll("input"), function (e) {
      e.addEventListener("focus", function () { try { Coherent.trigger("FOCUS_INPUT_FIELD", e.id, "", "", "", false); } catch (x) { } });
      e.addEventListener("blur", function () { try { Coherent.trigger("UNFOCUS_INPUT_FIELD", e.id); } catch (x) { } });
      e.addEventListener("keydown", function (ev) { var k = ev.key || ev.keyCode; if (k === "Enter" || k === 13) save(e.id); else if (k === "Escape" || k === 27) e.blur(); ev.stopPropagation(); });
    });
    var off = function () { var a = document.activeElement; if (a && a.tagName === "INPUT") a.blur(); };
    app.addEventListener("mouseleave", off); window.addEventListener("blur", off);
  }
  var snT = 0, mute = 0; function quiet() { mute = Date.now() + 600; }   // keep a just chosen option until the aircraft confirms it

  // ---- tabs, size, start
  var PAGES = ["load", "ac", "dl", "opt", "snd"], KEY = "DH8D_MENU_TAB";
  function tab(t) {
    if (PAGES.indexOf(t) < 0) t = "load"; disarm();
    PAGES.forEach(function (p) { cls("p_" + p, "on", p === t); }); each($("tabs").children, function (b) { b.classList.toggle("on", b.getAttribute("data-tab") === t); });
    try { if (typeof SetStoredData === "function") SetStoredData(KEY, t); } catch (e) { }
  }
  var pr = null, last = 0;
  function probe(v) { var p = document.createElement("div"); p.style.cssText = "position:absolute;left:-10px;top:0;width:1px;visibility:hidden;pointer-events:none;height:calc(var(" + v + ") * (1000px / 1080))"; document.body.appendChild(p); return p; }
  function size() {                                     // --u = the simulator's interface size
    if (!pr) pr = [probe("--screenHeight"), probe("--unscaledScreenHeight")];
    var h = pr[0].offsetHeight, hu = pr[1].offsetHeight, u = h > 100 && hu > 100 ? Math.max(.6, Math.min(3, h / hu)) : 1, app = $("app");
    if (Math.abs(u - last) > .004) { last = u; app.style.setProperty("--u", u.toFixed(3) + "px"); }
    cls(app, "narrow", app.clientWidth > 0 && app.clientWidth < 620 * u);
  }
  var started = false;
  function start() {
    if (started) return; if (!$("app") || !$("p_load") || typeof SimVar === "undefined") { setTimeout(start, 200); return; }
    started = true; build(); wire();
    var t = null; try { if (typeof GetStoredData === "function") t = GetStoredData(KEY); } catch (e) { } tab(t || "load");
    var poll = function () {
      try {
        KEYS.forEach(function (k) { S[k] = get(k); }); if (Date.now() > mute) for (var i = 0; i < N_OPT; i++) O[i] = get("O" + i);
        if (Date.now() - snT > 1000) { snT = Date.now(); for (var s = 0; s < N_SLOT; s++) { var nm = ""; for (var p = 0; p < N_NAME; p++) nm += name7(get("SN" + s + "_" + p)); SN[s] = nm; } }
        size(); show();
      } catch (e) { console.error("DH8D menu: " + e); }
    };
    poll(); setInterval(poll, 200); setInterval(pump, 50);
  }
  var Base = window.TemplateElement || window.UIElement || HTMLElement;
  class DH8DMenu extends Base { connectedCallback() { if (super.connectedCallback) { try { super.connectedCallback(); } catch (e) { } } setTimeout(start, 0); } }
  if (!window.customElements.get("ingamepanel-dh8dmenu")) window.customElements.define("ingamepanel-dh8dmenu", DH8DMenu);
  if (typeof checkAutoload === "function") { try { checkAutoload(); } catch (e) { } }
})();
