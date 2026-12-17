/*
 * fake_g2.js - a software stand-in for a G2 (g2core) motion controller.
 *
 * LOCAL TEST ADDITION, not part of upstream FabMo-Engine.
 *
 * Set the engine's serial port to "fake" (control_port_windows / _linux / _osx
 * in engine.json) and g2.js will talk to this module instead of a USB serial
 * port. It speaks enough of the g2core line-mode JSON protocol for the engine
 * to start, the dashboard to unlock, and jobs, jogs, holds and quits to run:
 *
 *   - every line (JSON or G-code) gets one {"r":{...},"f":[1,status,bytes]}
 *   - "!" feedhold, "~" resume, "%" flush (in hold), Ctrl-D kill, Ctrl-X reset
 *   - G0/G1/G2/G3/G4 moves are timed and interpolated, status reports stream
 *   - G20/G21, G90/G91, G54-G59, G10 L2/L20, G92, G28.3, G38.x, M0/M2/M30,
 *     M3/M4/M5, M100 ({json})
 *   - {jgvx:..} velocity jog with the firmware's 500 ms watchdog
 *
 * Nothing here is physically accurate: there is no acceleration planning,
 * inputs never change, probes never touch, homing just zeroes the axes.
 */
"use strict";

var events = require("events");
var util = require("util");

var AXES = ["x", "y", "z", "a", "b", "c"];
var LINEAR = { x: true, y: true, z: true };
var TICK_MS = 20;
var DEFAULT_REPORT_MS = 100;
var RAPID_MM_PER_MIN = 7620; // 300 in/min, the default profile's xfr
var JOG_WATCHDOG_MS = 500;
var PLANNER_SLOTS = 32; // defer G-code acks past this many queued blocks
var HOLD_DECEL_MS = 150;

// Fast-forward: machine time runs this many times faster than the wall clock, so a
// long file can be checked in seconds. FAKE_G2_SPEED sets it at start; the control
// panel changes it while running. 1 is real time. Jogging always runs in real time.
var MAX_SPEED = 500;
function clampSpeed(v) {
    v = Number(v);
    return v >= 1 ? Math.min(v, MAX_SPEED) : 1;
}
var SPEED = clampSpeed(process.env.FAKE_G2_SPEED);

// Set FAKE_G2_TRACE to a file path to log every line in and out.
var TRACE = process.env.FAKE_G2_TRACE || null;
var TRACE_T0 = Date.now();
function trace(dir, s) {
    if (!TRACE) return;
    var t = String(Date.now() - TRACE_T0).padStart(8);
    try {
        require("fs").appendFileSync(TRACE, t + " " + dir + " " + JSON.stringify(s) + "\n");
    } catch (e) {
        /* ignore */
    }
}

var STAT = { READY: 1, ALARM: 2, STOP: 3, END: 4, RUNNING: 5, HOLDING: 6, PROBE: 7, HOMING: 9 };

var SR_FIELDS = [
    "posx", "posy", "posz", "posa", "posb", "posc", "vel", "stat", "hold", "line", "coor", "unit",
    "spc", "in1", "in2", "in3", "in4", "in5", "in6", "in7", "in8", "in9", "in10", "in11", "in12",
    "in15", "out1", "out2", "out3", "out4", "out5", "out6", "out7", "out8", "out9", "out10",
    "out11", "out12", "fro", "feed", "momo",
];

function isFakePath(p) {
    return typeof p === "string" && /^fake/i.test(p.trim());
}

function round(v, places) {
    var m = Math.pow(10, places);
    return Math.round(v * m) / m;
}

// ---------------------------------------------------------------------------
// The board: one per process, so its position survives a reconnect.
// ---------------------------------------------------------------------------
function FakeBoard() {
    this.port = null;
    this.config = {};
    this.mpo = { x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 }; // mm / degrees
    this.offsets = {}; // coordinate system 1..6 -> {axis: mm}
    for (var cs = 1; cs <= 6; cs++) {
        this.offsets[cs] = { x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 };
    }
    this.g92 = { x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 };
    this.io = {};
    for (var i = 1; i <= 15; i++) {
        this.io["in" + i] = 0;
        this.io["out" + i] = 0;
    }
    this.srFields = SR_FIELDS.slice();
    this._lastReported = {};
    this._timer = null;
    this._lastReportAt = 0;
    this.reset();
}

// Volatile state, as after a power-up or Ctrl-X.
FakeBoard.prototype.reset = function () {
    this.stat = STAT.READY;
    this.hold = 0;
    this.unit = this.config.gun === 1 ? 1 : 0; // 0 inches, 1 mm
    this.absolute = true;
    this.coor = this.config.gco || 1;
    this.feed = 0;
    this.fro = 1;
    this.momo = 0;
    this.line = 0;
    this.vel = 0;
    this.spc = 0;
    this.planner = []; // queued G-code blocks
    this.pendingAcks = []; // G-code acks held back while the planner is full
    this.move = null; // block being executed
    this.jog = null; // velocity jog state
    this._holdTimer = null;
    this._hadWork = false; // executed anything since the last stop
    this._hadMotion = false; // some of that work moved
};

FakeBoard.prototype.attach = function (port) {
    this.port = port;
    if (!this._timer) {
        this._timer = setInterval(this._tick.bind(this), TICK_MS);
        if (this._timer.unref) {
            this._timer.unref();
        }
    }
};

FakeBoard.prototype.detach = function (port) {
    if (this.port === port) {
        this.port = null;
    }
};

FakeBoard.prototype._send = function (obj) {
    if (this.port) {
        this.port._deliver(JSON.stringify(obj) + "\n");
    }
};

FakeBoard.prototype._respond = function (r, line, status) {
    this._send({ r: r, f: [1, status || 0, (line || "").length + 1] });
};

// --- units and coordinates -------------------------------------------------

FakeBoard.prototype.toMM = function (axis, v) {
    return LINEAR[axis] && this.unit === 0 ? v * 25.4 : v;
};

FakeBoard.prototype.fromMM = function (axis, v) {
    return LINEAR[axis] && this.unit === 0 ? v / 25.4 : v;
};

FakeBoard.prototype.workPos = function (axis) {
    var mm = this.mpo[axis] - this.offsets[this.coor][axis] - this.g92[axis];
    return this.fromMM(axis, mm);
};

// Machine position (mm) that puts the work coordinate of `axis` at `v` (current units).
FakeBoard.prototype.machineFor = function (axis, v) {
    return this.toMM(axis, v) + this.offsets[this.coor][axis] + this.g92[axis];
};

// --- status reports --------------------------------------------------------

FakeBoard.prototype.statusValue = function (key) {
    var m = /^pos([xyzabc])$/.exec(key);
    if (m) {
        return round(this.workPos(m[1]), 4);
    }
    switch (key) {
        case "stat":
            return this.stat;
        case "hold":
            return this.hold;
        case "vel":
            return round(this.vel, 3);
        case "line":
            return this.line;
        case "coor":
            return this.coor;
        case "unit":
            return this.unit;
        case "spc":
            return this.spc;
        case "fro":
            return this.fro;
        case "feed":
            return round(this.feed, 3);
        case "momo":
            return this.momo;
    }
    if (key in this.io) {
        return this.io[key];
    }
    return 0;
};

FakeBoard.prototype.fullReport = function () {
    var sr = {};
    for (var i = 0; i < this.srFields.length; i++) {
        sr[this.srFields[i]] = this.statusValue(this.srFields[i]);
    }
    this._lastReported = Object.assign({}, sr);
    return sr;
};

// Send an unsolicited {"sr":...} with only the fields that changed.
FakeBoard.prototype.report = function (forceStat) {
    var sr = {};
    var any = false;
    if (forceStat) {
        sr.stat = this.stat;
        this._lastReported.stat = this.stat;
        any = true;
    }
    for (var i = 0; i < this.srFields.length; i++) {
        var k = this.srFields[i];
        var v = this.statusValue(k);
        if (this._lastReported[k] !== v) {
            sr[k] = v;
            this._lastReported[k] = v;
            any = true;
        }
    }
    this._lastReportAt = Date.now();
    if (any) {
        this._send({ sr: sr });
    }
};

FakeBoard.prototype.setStat = function (stat) {
    if (this.stat !== stat) {
        this.stat = stat;
        this.report();
    }
};

// --- input from the host ---------------------------------------------------

FakeBoard.prototype.controlChar = function (c) {
    switch (c) {
        case "!":
            return this.feedhold();
        case "~":
            return this.cycleStart();
        case "\x04":
            return this.kill();
        case "\x18":
            return this.softReset();
    }
};

FakeBoard.prototype.line_in = function (raw) {
    var line = raw.replace(/\r/g, "").trim();
    if (line === "") {
        return; // blank lines get no response
    }
    if (line === "%") {
        return this.flush();
    }
    if (line[0] === "{") {
        return this.json(line);
    }
    this.queueGcode(line);
};

// g2core accepts relaxed JSON: t/f for true/false.
function parseRelaxedJson(s) {
    var fixed = s.replace(/(:\s*)t(\s*[},])/g, "$1true$2").replace(/(:\s*)f(\s*[},])/g, "$1false$2");
    // Unquoted keys, as in {out4:1}
    fixed = fixed.replace(/([{,]\s*)([A-Za-z_][A-Za-z0-9_]*)(\s*:)/g, '$1"$2"$3');
    return JSON.parse(fixed);
}

FakeBoard.prototype.json = function (line) {
    var obj;
    try {
        obj = parseRelaxedJson(line);
    } catch (e) {
        return this._respond({}, line, 108); // JSON syntax error
    }
    var r = {};
    var jogTouched = false;
    var keys = Object.keys(obj);
    for (var i = 0; i < keys.length; i++) {
        var k = keys[i];
        var v = obj[k];
        if (/^jgv[xyzabc]$/.test(k)) {
            this.setJog(k[3], Number(v) || 0);
            jogTouched = true;
            r[k] = Number(v) || 0;
            continue;
        }
        r[k] = this.jsonKey(k, v, line);
    }
    if (jogTouched) {
        this.jogUpdated();
    }
    this._respond(r, line, 0);
};

// Handle one JSON key; return the value to echo back.
FakeBoard.prototype.jsonKey = function (k, v, line) {
    var m;
    if (k === "sr") {
        if (v && typeof v === "object") {
            var fields = Object.keys(v).filter(function (f) {
                return v[f];
            });
            if (fields.length) {
                this.srFields = fields;
            }
        }
        return this.fullReport();
    }
    if (k === "stat") {
        return this.stat;
    }
    if (k === "clear" || k === "clr") {
        if (this.stat === STAT.ALARM) {
            this.stat = STAT.STOP;
        }
        return null;
    }
    if (k === "gc") {
        if (typeof v === "string") {
            this.queueGcode(v, true);
        }
        return v;
    }
    if (k === "gun") {
        if (v !== null) {
            this.config.gun = v ? 1 : 0;
            this.unit = this.config.gun;
        }
        return this.config.gun || 0;
    }
    if (k === "fro" && v !== null) {
        this.fro = Number(v) || 1;
        return this.fro;
    }
    if (/^(out|in)\d+$/.test(k)) {
        if (v !== null && k.indexOf("out") === 0) {
            this.io[k] = Number(v) ? 1 : 0;
            setImmediate(this.report.bind(this));
        }
        return this.io[k] || 0;
    }
    if ((m = /^g5([4-9])([xyzabc])$/.exec(k))) {
        var cs = Number(m[1]) - 3;
        if (v !== null) {
            this.offsets[cs][m[2]] = this.toMM(m[2], Number(v));
        }
        return round(this.fromMM(m[2], this.offsets[cs][m[2]]), 5);
    }
    if ((m = /^g5([4-9])$/.exec(k))) {
        var cs2 = Number(m[1]) - 3;
        var group = {};
        AXES.forEach(function (a) {
            group[a] = round(this.fromMM(a, this.offsets[cs2][a]), 5);
        }, this);
        return group;
    }
    if (k === "mpo") {
        var mpo = {};
        AXES.forEach(function (a) {
            mpo[a] = round(this.mpo[a], 5);
        }, this);
        return mpo;
    }
    if ((m = /^mpo([xyzabc])$/.exec(k))) {
        return round(this.mpo[m[1]], 5);
    }
    if (k === "pos") {
        var pos = {};
        AXES.forEach(function (a) {
            pos[a] = round(this.workPos(a), 5);
        }, this);
        return pos;
    }
    if ((m = /^pos([xyzabc])$/.exec(k))) {
        return round(this.workPos(m[1]), 5);
    }
    switch (k) {
        case "fb":
            return 101.57;
        case "fv":
            return 0.99;
        case "fbs":
            return "v101.57.68-fake";
        case "fbc":
            return "settings_fake_g2.h";
        case "hp":
            return 3;
        case "hv":
            return 0;
        case "id":
            return "FAKE-G2";
        case "qr":
            return PLANNER_SLOTS - this.planner.length;
        case "prb":
            return { e: 0, x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 };
    }
    // Generic config value: store on write, echo on read.
    if (v !== null && v !== undefined) {
        this.config[k] = v;
        if (k === "gco") {
            this.coor = Number(v) || 1;
        }
        return v;
    }
    return k in this.config ? this.config[k] : 0;
};

// --- G-code planner --------------------------------------------------------

FakeBoard.prototype.queueGcode = function (line, fromJson) {
    var block = parseBlock(line);
    this.planner.push(block);
    if (fromJson) {
        // the JSON line itself is acknowledged by json(); start right after that
        setImmediate(this._kick.bind(this));
        return;
    }
    if (this.planner.length > PLANNER_SLOTS) {
        this.pendingAcks.push(line);
    } else {
        this._respond({}, line, 0);
    }
    // g2core plans a move the moment it takes it in, so a {stat:null} sent right
    // after the ack already answers 5. The OpenSBP runtime relies on that.
    this._kick();
};

FakeBoard.prototype._kick = function () {
    if (this.port && this.port._booted && !this.move && !this.jog && this.stat !== STAT.HOLDING) {
        this._advancePlanner(true);
    }
};

FakeBoard.prototype._releaseAcks = function () {
    while (this.pendingAcks.length && this.planner.length <= PLANNER_SLOTS) {
        this._respond({}, this.pendingAcks.shift(), 0);
    }
};

function parseBlock(line) {
    var block = { raw: line, words: [], json: null };
    // M100 ({...}) carries JSON in its comment
    var jm = /\(\s*(\{.*\})\s*\)/.exec(line);
    if (jm) {
        block.json = jm[1];
    }
    var code = line.replace(/\([^)]*\)/g, " ").replace(/;.*$/, "").toUpperCase();
    var re = /([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))/g;
    var m;
    while ((m = re.exec(code))) {
        block.words.push([m[1], parseFloat(m[2])]);
    }
    return block;
}

function wordValues(block, letter) {
    var out = [];
    block.words.forEach(function (w) {
        if (w[0] === letter) {
            out.push(w[1]);
        }
    });
    return out;
}

function firstWord(block, letter) {
    for (var i = 0; i < block.words.length; i++) {
        if (block.words[i][0] === letter) {
            return block.words[i][1];
        }
    }
    return undefined;
}

// Execute queued blocks until one takes time (a move or dwell) or the queue empties.
FakeBoard.prototype._advancePlanner = function (noDrain) {
    while (!this.move && !this.jog && this.planner.length && this.stat !== STAT.HOLDING) {
        var block = this.planner.shift();
        this._releaseAcks();
        this._hadWork = true;
        var n = firstWord(block, "N");
        if (n !== undefined) {
            this.line = n;
        }
        var ended = this.execute(block);
        if (ended) {
            return;
        }
    }
    if (noDrain) {
        return; // the end-of-queue report waits for the next tick
    }
    if (!this.move && !this.planner.length && !this.jog) {
        this.vel = 0;
        if (this._hadWork) {
            var moved = this._hadMotion;
            this._hadWork = false;
            this._hadMotion = false;
            if (moved && (this.stat === STAT.RUNNING || this.stat === STAT.PROBE || this.stat === STAT.HOMING)) {
                this.setStat(STAT.STOP);
            } else {
                // Setup-only blocks (G28.3, G10, G90...) leave the state alone, but g2core
                // still reports it when they finish. The engine waits on that report.
                this.report(true);
            }
        }
    }
};

// Run one block. Returns true if the program ended (M2/M30).
FakeBoard.prototype.execute = function (block) {
    var self = this;
    var gs = wordValues(block, "G");
    var ms = wordValues(block, "M");
    var target = null;
    var motion = null;
    var nonModal = null;

    if (firstWord(block, "F") !== undefined) {
        this.feed = firstWord(block, "F");
    }
    gs.forEach(function (g) {
        switch (g) {
            case 0:
            case 1:
            case 2:
            case 3:
                self.momo = g;
                break;
            case 20:
                self.unit = 0;
                break;
            case 21:
                self.unit = 1;
                break;
            case 90:
                self.absolute = true;
                break;
            case 91:
                self.absolute = false;
                break;
            case 54:
            case 55:
            case 56:
            case 57:
            case 58:
            case 59:
                self.coor = g - 53;
                break;
            case 92.1:
                self.g92 = { x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 };
                break;
            case 4:
            case 10:
            case 28.2:
            case 28.3:
            case 38.2:
            case 38.3:
            case 92:
                nonModal = g;
                break;
        }
    });
    if (block.json) {
        try {
            var obj = parseRelaxedJson(block.json);
            Object.keys(obj).forEach(function (k) {
                self.jsonKey(k, obj[k]);
            });
        } catch (e) {
            /* ignore malformed M100 payloads */
        }
    }
    ms.forEach(function (m) {
        switch (m) {
            case 3:
            case 4:
                self.io.out1 = 1;
                self.spc = m === 3 ? 1 : 2;
                break;
            case 5:
                self.io.out1 = 0;
                self.spc = 0;
                break;
        }
    });

    var axisWords = {};
    var hasAxis = false;
    AXES.forEach(function (a) {
        var v = firstWord(block, a.toUpperCase());
        if (v !== undefined) {
            axisWords[a] = v;
            hasAxis = true;
        }
    });

    if (nonModal === 4) {
        var p = firstWord(block, "P") || 0;
        this.move = { type: "dwell", t: 0, duration: p * 1000 };
        this._hadMotion = true;
        this.setStat(STAT.RUNNING);
        return false;
    }
    if (nonModal === 10) {
        var L = firstWord(block, "L");
        var P = firstWord(block, "P") || this.coor;
        var cs = P === 0 ? this.coor : P;
        if (this.offsets[cs]) {
            Object.keys(axisWords).forEach(function (a) {
                if (L === 2) {
                    self.offsets[cs][a] = self.toMM(a, axisWords[a]);
                } else if (L === 20) {
                    self.offsets[cs][a] = self.mpo[a] - self.g92[a] - self.toMM(a, axisWords[a]);
                }
            });
        }
    } else if (nonModal === 28.3) {
        Object.keys(axisWords).forEach(function (a) {
            self.mpo[a] = self.toMM(a, axisWords[a]);
        });
    } else if (nonModal === 28.2) {
        Object.keys(axisWords).forEach(function (a) {
            self.mpo[a] = 0;
        });
    } else if (nonModal === 92) {
        Object.keys(axisWords).forEach(function (a) {
            self.g92[a] = self.mpo[a] - self.offsets[self.coor][a] - self.toMM(a, axisWords[a]);
        });
    } else if (hasAxis || ((this.momo === 2 || this.momo === 3) && (firstWord(block, "I") !== undefined || firstWord(block, "J") !== undefined))) {
        target = {};
        AXES.forEach(function (a) {
            if (a in axisWords) {
                target[a] = self.absolute
                    ? self.machineFor(a, axisWords[a])
                    : self.mpo[a] + self.toMM(a, axisWords[a]);
            } else {
                target[a] = self.mpo[a];
            }
        });
        motion = nonModal === 38.2 || nonModal === 38.3 ? "probe" : this.momo;
    }

    if (target) {
        this.startMove(motion, target, block);
        return false;
    }

    // Program stop and end happen in order with the motion around them.
    for (var i = 0; i < ms.length; i++) {
        if (ms[i] === 0 || ms[i] === 1 || ms[i] === 60) {
            // M0 is a program stop: stat 3 even from idle (the engine prepends one to
            // every job for exactly this). Execution carries on with the next block.
            this._hadMotion = false;
            if (this.stat === STAT.STOP) {
                this.report(true);
            } else {
                this.setStat(STAT.STOP);
            }
        }
        if (ms[i] === 2 || ms[i] === 30) {
            this.io.out1 = 0;
            this.spc = 0;
            this.absolute = true;
            this.unit = this.config.gun === 1 ? 1 : 0;
            this.momo = 0;
            this.vel = 0;
            this._hadWork = false;
            this.stat = -1; // force the report
            this.setStat(STAT.END);
            return true;
        }
    }
    return false;
};

FakeBoard.prototype.startMove = function (motion, target, block) {
    var start = Object.assign({}, this.mpo);
    var move = { type: "line", start: start, target: target, t: 0, motion: motion };
    var linDist = Math.sqrt(
        Math.pow(target.x - start.x, 2) + Math.pow(target.y - start.y, 2) + Math.pow(target.z - start.z, 2)
    );
    var rotDist = Math.sqrt(
        Math.pow(target.a - start.a, 2) + Math.pow(target.b - start.b, 2) + Math.pow(target.c - start.c, 2)
    );
    var length = linDist || rotDist;

    if (motion === 2 || motion === 3) {
        var I = firstWord(block, "I") || 0;
        var J = firstWord(block, "J") || 0;
        var cx = start.x + this.toMM("x", I);
        var cy = start.y + this.toMM("y", J);
        var r = Math.hypot(start.x - cx, start.y - cy);
        var a0 = Math.atan2(start.y - cy, start.x - cx);
        var a1 = Math.atan2(target.y - cy, target.x - cx);
        var sweep = a1 - a0;
        if (motion === 2) {
            // clockwise
            if (sweep >= 0) sweep -= 2 * Math.PI;
        } else if (sweep <= 0) {
            sweep += 2 * Math.PI;
        }
        if (r > 0) {
            move.type = "arc";
            move.cx = cx;
            move.cy = cy;
            move.r = r;
            move.a0 = a0;
            move.sweep = sweep;
            length = Math.hypot(r * sweep, target.z - start.z);
        }
    }

    var feedMM;
    if (motion === 0) {
        feedMM = RAPID_MM_PER_MIN;
    } else {
        var f = this.feed || 60;
        feedMM = linDist ? this.toMM("x", f) : f;
    }
    feedMM *= this.fro || 1;
    move.duration = length > 0 ? (length / feedMM) * 60000 : 0;
    move.speed = this.fromMM("x", feedMM); // current units/min, for "vel"
    this.move = move;
    this._hadMotion = true;
    this.setStat(motion === "probe" ? STAT.PROBE : STAT.RUNNING);
};

FakeBoard.prototype._interpolate = function (move, frac) {
    var self = this;
    AXES.forEach(function (a) {
        self.mpo[a] = move.start[a] + (move.target[a] - move.start[a]) * frac;
    });
    if (move.type === "arc") {
        var ang = move.a0 + move.sweep * frac;
        this.mpo.x = move.cx + move.r * Math.cos(ang);
        this.mpo.y = move.cy + move.r * Math.sin(ang);
    }
};

FakeBoard.prototype._finishMove = function () {
    var move = this.move;
    this.move = null;
    if (move.type !== "dwell") {
        this._interpolate(move, 1);
    }
    if (move.motion === "probe") {
        this._send({
            r: {},
            prb: {
                e: 0,
                x: round(this.workPos("x"), 4),
                y: round(this.workPos("y"), 4),
                z: round(this.workPos("z"), 4),
                a: round(this.workPos("a"), 4),
                b: round(this.workPos("b"), 4),
                c: round(this.workPos("c"), 4),
            },
            f: [1, 0, 0],
        });
        this.stat = STAT.RUNNING;
    }
};

// --- velocity jog ----------------------------------------------------------

FakeBoard.prototype.setJog = function (axis, v) {
    if (!this.jog) {
        this.jog = { v: { x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 }, last: Date.now() };
    }
    this.jog.v[axis] = v;
};

FakeBoard.prototype.jogUpdated = function () {
    if (!this.jog) {
        return;
    }
    this.jog.last = Date.now();
    var moving = AXES.some(function (a) {
        return this.jog.v[a] !== 0;
    }, this);
    if (moving) {
        this.setStat(STAT.RUNNING);
    } else {
        this._endJog();
    }
};

FakeBoard.prototype._endJog = function () {
    this.jog = null;
    this.vel = 0;
    this._send({ jgv: 0 });
    this._hadWork = true;
    this._hadMotion = true;
    this._advancePlanner();
};

// --- holds, flushes, kills -------------------------------------------------

FakeBoard.prototype.feedhold = function () {
    var busy = this.move || this.jog || this.planner.length;
    if (!busy || this.stat === STAT.HOLDING) {
        this.report();
        return;
    }
    this.stat = STAT.HOLDING;
    this.hold = 1;
    this.report();
    var self = this;
    clearTimeout(this._holdTimer);
    this._holdTimer = setTimeout(function () {
        if (self.stat === STAT.HOLDING) {
            self.vel = 0;
            self.hold = 10;
            self.report();
        }
    }, HOLD_DECEL_MS);
};

FakeBoard.prototype.cycleStart = function () {
    if (this.stat !== STAT.HOLDING) {
        return;
    }
    clearTimeout(this._holdTimer);
    this.hold = 0;
    if (this.move || this.planner.length) {
        this.stat = STAT.RUNNING;
        this.report();
    } else {
        this.stat = STAT.STOP;
        this.report();
    }
};

FakeBoard.prototype._dropMotion = function () {
    this.planner = [];
    this.pendingAcks = [];
    this.move = null;
    this.jog = null;
    this.vel = 0;
    this._hadWork = false;
    this._hadMotion = false;
    clearTimeout(this._holdTimer);
};

FakeBoard.prototype.flush = function () {
    if (this.stat === STAT.HOLDING) {
        this._dropMotion();
        this.hold = 0;
        this.stat = STAT.STOP;
    }
    this.report();
};

FakeBoard.prototype.kill = function () {
    this._dropMotion();
    this.hold = 0;
    this.io.out1 = 0;
    this.spc = 0;
    this.stat = STAT.END;
    this.report();
};

FakeBoard.prototype.softReset = function () {
    var port = this.port;
    this._dropMotion();
    this.reset();
    if (port) {
        setTimeout(function () {
            port._remoteClose();
        }, 50);
    }
};

// --- the clock ---------------------------------------------------------------

FakeBoard.prototype._tick = function () {
    if (!this.port || !this.port._booted) {
        return;
    }
    var now = Date.now();
    if (this.stat !== STAT.HOLDING) {
        if (this.jog) {
            if (now - this.jog.last > JOG_WATCHDOG_MS) {
                this._endJog();
            } else {
                var dt = TICK_MS / 60000;
                var speed2 = 0;
                AXES.forEach(function (a) {
                    var v = this.jog.v[a] * (this.fro || 1);
                    this.mpo[a] += this.toMM(a, v) * dt;
                    speed2 += v * v;
                }, this);
                this.vel = Math.sqrt(speed2);
            }
        } else if (SPEED > 1) {
            // Spend SPEED ticks of machine time, across as many queued moves as that covers.
            var budget = TICK_MS * SPEED;
            var guard = 0;
            while (budget > 0 && this.stat !== STAT.HOLDING && guard++ < 5000) {
                if (!this.move) {
                    if (!this.planner.length) {
                        break;
                    }
                    this._advancePlanner(true);
                    if (!this.move) {
                        break;
                    }
                }
                var left = this.move.duration - this.move.t;
                if (left <= budget) {
                    budget -= Math.max(left, 0.001);
                    this._finishMove();
                } else {
                    this.move.t += budget;
                    budget = 0;
                    if (this.move.type !== "dwell") {
                        this._interpolate(this.move, this.move.t / this.move.duration);
                        this.vel = this.move.speed;
                    }
                }
            }
        } else if (this.move) {
            this.move.t += TICK_MS;
            if (this.move.t >= this.move.duration) {
                this._finishMove();
            } else if (this.move.type !== "dwell") {
                this._interpolate(this.move, this.move.t / this.move.duration);
                this.vel = this.move.speed;
            }
        }
        if (!this.move && !this.jog) {
            this._advancePlanner();
        }
    }
    var interval = Number(this.config.si) || DEFAULT_REPORT_MS;
    if (now - this._lastReportAt >= interval) {
        this.report();
    }
};

var board = new FakeBoard();

// ---------------------------------------------------------------------------
// Control panel: a local web page for the things a real machine has buttons
// for. http://127.0.0.1:8811 (FAKE_G2_PANEL_PORT to change, 0 to turn off).
// ---------------------------------------------------------------------------
var PANEL_PORT = process.env.FAKE_G2_PANEL_PORT === undefined ? 8811 : Number(process.env.FAKE_G2_PANEL_PORT);
var panelServer = null;

var PANEL_HTML = [
    "<!doctype html><html><head><meta charset='utf-8'><title>Fake G2 panel</title>",
    "<style>",
    "body{font-family:system-ui,Segoe UI,sans-serif;margin:24px;max-width:640px;color:#222}",
    "h1{font-size:20px;margin:0 0 4px}p.sub{margin:0 0 20px;color:#666;font-size:13px}",
    "#start{font-size:20px;padding:14px 28px;background:#2a8f3a;color:#fff;border:0;border-radius:8px;cursor:pointer}",
    "#start:active{background:#1d6a2a}",
    "table{border-collapse:collapse;margin-top:20px}td,th{padding:4px 10px;text-align:left;font-size:14px}",
    ".pos{font:16px ui-monospace,Consolas,monospace;margin-top:16px}",
    ".grid{display:grid;grid-template-columns:repeat(6,1fr);gap:6px;margin-top:8px}",
    ".grid button{padding:8px 0;border:1px solid #bbb;border-radius:6px;background:#f4f4f4;cursor:pointer}",
    ".grid button.on{background:#d33;color:#fff;border-color:#d33}",
    "</style></head><body>",
    "<h1>Fake G2 control panel</h1>",
    "<p class='sub'>Stands in for the machine's physical buttons and switches.</p>",
    "<button id='start' title='Pulses the input set as the Start/authorize button'>Press START (input <span id='authn'>5</span>)</button>",
    "<div class='pos' id='pos'>…</div>",
    "<p class='sub' style='margin-top:16px'>Fast-forward: <span id='speeds'></span> <span id='spd'></span></p>",
    "<h3 style='margin:24px 0 0;font-size:15px'>Inputs <small style='color:#666;font-weight:normal'>(click to toggle; red = active)</small></h3>",
    "<div class='grid' id='inputs'></div>",
    "<script>",
    "var auth=5;",
    "function post(q){return fetch('/input?'+q,{method:'POST'}).then(function(){refresh()})}",
    "document.getElementById('start').onclick=function(){post('n='+auth+'&v=pulse')};",
    "var sp=document.getElementById('speeds');",
    "[1,10,50,200].forEach(function(x){var b=document.createElement('button');b.textContent=x+'x';b.style.marginRight='6px';b.onclick=function(){fetch('/speed?x='+x,{method:'POST'}).then(function(){refresh()})};sp.appendChild(b)});",
    "var grid=document.getElementById('inputs');",
    "for(var i=1;i<=12;i++){(function(n){var b=document.createElement('button');b.id='in'+n;b.textContent=n;b.onclick=function(){post('n='+n+'&v=toggle')};grid.appendChild(b)})(i)}",
    "var names={1:'ready',2:'alarm',3:'stop',4:'end',5:'running',6:'holding',7:'probe',9:'homing'};",
    "function refresh(){fetch('/state').then(function(r){return r.json()}).then(function(s){",
    "document.getElementById('pos').textContent='X '+s.pos.x.toFixed(3)+'  Y '+s.pos.y.toFixed(3)+'  Z '+s.pos.z.toFixed(3)+'  '+(s.unit?'mm':'in')+'   stat '+s.stat+' ('+(names[s.stat]||'?')+')'+(s.connected?'':'   [engine not connected]');",
    "document.getElementById('spd').textContent=s.speed>1?'running at '+s.speed+'x':'real time';",
    "for(var i=1;i<=12;i++){document.getElementById('in'+i).className=s.inputs['in'+i]?'on':''}",
    "})}",
    "refresh();setInterval(refresh,300);",
    "</script></body></html>",
].join("\n");

function startPanel() {
    if (panelServer || !PANEL_PORT) {
        return;
    }
    var http = require("http");
    panelServer = http.createServer(function (req, res) {
        var url = new URL(req.url, "http://127.0.0.1");
        if (req.method === "GET" && url.pathname === "/") {
            res.writeHead(200, { "Content-Type": "text/html; charset=utf-8" });
            return res.end(PANEL_HTML);
        }
        if (req.method === "GET" && url.pathname === "/state") {
            var inputs = {};
            for (var i = 1; i <= 12; i++) {
                inputs["in" + i] = board.io["in" + i];
            }
            res.writeHead(200, { "Content-Type": "application/json" });
            return res.end(
                JSON.stringify({
                    connected: !!board.port,
                    stat: board.stat,
                    unit: board.unit,
                    speed: SPEED,
                    pos: { x: board.workPos("x"), y: board.workPos("y"), z: board.workPos("z") },
                    inputs: inputs,
                })
            );
        }
        if (req.method === "POST" && url.pathname === "/speed") {
            SPEED = clampSpeed(url.searchParams.get("x"));
            res.writeHead(204);
            return res.end();
        }
        if (req.method === "POST" && url.pathname === "/input") {
            var n = Number(url.searchParams.get("n"));
            var v = url.searchParams.get("v");
            if (!(n >= 1 && n <= 15)) {
                res.writeHead(400);
                return res.end("n must be 1..15");
            }
            board.setInput(n, v);
            res.writeHead(204);
            return res.end();
        }
        res.writeHead(404);
        res.end();
    });
    panelServer.on("error", function (e) {
        // eslint-disable-next-line no-console
        console.warn("fake_g2: control panel not started on port " + PANEL_PORT + ": " + e.message);
        panelServer = null;
    });
    panelServer.listen(PANEL_PORT, "127.0.0.1", function () {
        // eslint-disable-next-line no-console
        console.log("fake_g2: control panel at http://127.0.0.1:" + PANEL_PORT + "/");
    });
    panelServer.unref();
}

// Set an input: v = "1"/"0", "toggle", or "pulse" (press and release, like a button).
FakeBoard.prototype.setInput = function (n, v) {
    var key = "in" + n;
    var self = this;
    if (v === "pulse") {
        this.io[key] = 1;
        this.report();
        setTimeout(function () {
            self.io[key] = 0;
            self.report();
        }, 300);
        return;
    }
    this.io[key] = v === "toggle" ? (this.io[key] ? 0 : 1) : Number(v) ? 1 : 0;
    this.report();
};

// ---------------------------------------------------------------------------
// The port: the subset of serialport's SerialPort that g2.js uses.
// ---------------------------------------------------------------------------
function FakeSerialPort(opts) {
    events.EventEmitter.call(this);
    this.path = (opts && opts.path) || "fake";
    this.isOpen = false;
    this._booted = false;
    this._rx = "";
}
util.inherits(FakeSerialPort, events.EventEmitter);

FakeSerialPort.prototype.open = function (callback) {
    var self = this;
    startPanel();
    setImmediate(function () {
        self.isOpen = true;
        board.attach(self);
        callback && callback(null);
        self.emit("open");
        // Boot banner, as g2core sends it after enumerating
        setTimeout(function () {
            if (!self.isOpen) return;
            board.reset();
            board._lastReported = {};
            self._booted = true;
            self._deliver(
                JSON.stringify({
                    r: { fv: 0.99, fb: 101.57, hp: 3, hv: 0, id: "FAKE-G2", msg: "SYSTEM READY" },
                    f: [1, 0, 1],
                }) + "\n"
            );
        }, 100);
    });
};

FakeSerialPort.prototype.write = function (data, callback) {
    if (!this.isOpen) {
        var err = new Error("Port is not open");
        if (callback) setImmediate(callback, err);
        return false;
    }
    var s = Buffer.isBuffer(data) ? data.toString("ascii") : String(data);
    trace(">", s);
    for (var i = 0; i < s.length; i++) {
        var c = s[i];
        if (c === "!" || c === "~" || c === "\x04" || c === "\x18") {
            board.controlChar(c);
        } else if (c === "\n") {
            var line = this._rx;
            this._rx = "";
            board.line_in(line);
        } else {
            this._rx += c;
        }
    }
    if (callback) setImmediate(callback, null);
    return true;
};

FakeSerialPort.prototype.drain = function (callback) {
    if (callback) setImmediate(callback, null);
};

FakeSerialPort.prototype.close = function (callback) {
    var self = this;
    var wasOpen = this.isOpen;
    this.isOpen = false;
    board.detach(this);
    setImmediate(function () {
        callback && callback(wasOpen ? null : new Error("Port is not open"));
        if (wasOpen) self.emit("close");
    });
};

FakeSerialPort.prototype._remoteClose = function () {
    if (!this.isOpen) return;
    this.isOpen = false;
    board.detach(this);
    this.emit("close");
};

FakeSerialPort.prototype._deliver = function (s) {
    var self = this;
    trace("<", s.replace(/\n$/, ""));
    setImmediate(function () {
        if (self.isOpen) {
            self.emit("data", Buffer.from(s, "ascii"));
        }
    });
};

exports.isFakePath = isFakePath;
exports.FakeSerialPort = FakeSerialPort;
exports.board = board;
