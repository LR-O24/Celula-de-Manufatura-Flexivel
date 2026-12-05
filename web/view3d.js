/* Renderizador 3D leve e 100% offline (zero CDN) estilo RViz 3D:
 * - Paredes extrudadas diretamente do maps/arena.pgm (walls_3d)
 * - Grade metrica, postos C1..C4, bancadas de deposito esquerda/direita
 * - Pioneer 3DX 3D + SICK LMS291 + feixes /scan + plano global/local + peca carregada
 * - Braco 6-DOF Techman TM5X-900 com cinematica direta real acionada por /joint_states
 */
(function (global) {
  "use strict";

  var TM_BASE = { x: 0.0, y: -0.62, z: 0.28 };
  var CORES_PECA = { P1: "#f59e0b", P2: "#22d3ee", P3: "#a855f7" };

  function clamp(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
  }

  function hexShade(hex, factor) {
    var c = hex.replace("#", "");
    var r = clamp(Math.round(parseInt(c.substring(0, 2), 16) * factor), 0, 255);
    var g = clamp(Math.round(parseInt(c.substring(2, 4), 16) * factor), 0, 255);
    var b = clamp(Math.round(parseInt(c.substring(4, 6), 16) * factor), 0, 255);
    return "rgb(" + r + "," + g + "," + b + ")";
  }

  /* Cinematica direta aproximada fiel as juntas reais do TM5X-900:
   * Base em TM_BASE; quando J1 = 0, o braco aponta em +Y (sobre o Pioneer em C4 = (0,0)).
   * J1 > 0 gira anti-horario (+Z) para a Mesa Esquerda (-X); J1 < 0 gira para a Mesa Direita (+X).
   */
  function calcularCinematicaTM(juntasDeg) {
    var j1 = ((juntasDeg[0] || 0) * Math.PI) / 180;
    var j2 = ((juntasDeg[1] || 0) * Math.PI) / 180;
    var j3 = ((juntasDeg[2] || 0) * Math.PI) / 180;
    var j4 = ((juntasDeg[3] || 0) * Math.PI) / 180;
    var j5 = ((juntasDeg[4] || 90) * Math.PI) / 180;

    // Vetor horizontal radial no plano XY
    var ux = -Math.sin(j1);
    var uy = Math.cos(j1);
    // Vetor lateral perpendicular
    var vx = Math.cos(j1);
    var vy = Math.sin(j1);

    var p0 = { x: TM_BASE.x, y: TM_BASE.y, z: 0.0 };
    var pBase = { x: TM_BASE.x, y: TM_BASE.y, z: TM_BASE.z };
    var pOmbro = { x: TM_BASE.x, y: TM_BASE.y, z: TM_BASE.z + 0.145 };

    // Elo 2 (braco superior ~0.42 m), angulo j2 a partir de +Z na direcao radial u
    var L2 = 0.42;
    var pCotovelo = {
      x: pOmbro.x + ux * L2 * Math.sin(j2) + vx * 0.06,
      y: pOmbro.y + uy * L2 * Math.sin(j2) + vy * 0.06,
      z: pOmbro.z + L2 * Math.cos(j2),
    };

    // Elo 3 (antebraco ~0.39 m), angulo acumulado a3 = j2 + j3
    var a3 = j2 + j3;
    var L3 = 0.39;
    var pPunho1 = {
      x: pCotovelo.x + ux * L3 * Math.sin(a3) - vx * 0.05,
      y: pCotovelo.y + uy * L3 * Math.sin(a3) - vy * 0.05,
      z: pCotovelo.z + L3 * Math.cos(a3),
    };

    // Punho 2 (a4 = j2 + j3 + j4 ~ 90 graus -> horizontal)
    var a4 = a3 + j4;
    var L4 = 0.11;
    var pPunho2 = {
      x: pPunho1.x + ux * L4 * Math.sin(a4),
      y: pPunho1.y + uy * L4 * Math.sin(a4),
      z: pPunho1.z + L4 * Math.cos(a4),
    };

    // Ferramenta / garra (com j5 ~ 90 graus aponta verticalmente para baixo)
    var inclinacaoGarra = a4 + j5;
    var Ltool = 0.13;
    var pGarra = {
      x: pPunho2.x + ux * Ltool * Math.sin(inclinacaoGarra),
      y: pPunho2.y + uy * Ltool * Math.sin(inclinacaoGarra),
      z: pPunho2.z + Ltool * Math.cos(inclinacaoGarra),
    };

    return {
      p0: p0,
      pBase: pBase,
      pOmbro: pOmbro,
      pCotovelo: pCotovelo,
      pPunho1: pPunho1,
      pPunho2: pPunho2,
      pGarra: pGarra,
      latX: vx,
      latY: vy,
    };
  }

  function Cena3D(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.cam = {
      yaw: -1.18,
      pitch: 0.68,
      dist: 6.4,
      tx: 1.0,
      ty: 0.35,
      tz: 0.15,
      followPioneer: false,
    };
    this._drag = null;
    this._bindEvents();
  }

  Cena3D.prototype.setPreset = function (nome) {
    this.cam.followPioneer = false;
    if (nome === "overview") {
      this.cam.yaw = -1.18;
      this.cam.pitch = 0.68;
      this.cam.dist = 6.4;
      this.cam.tx = 1.0;
      this.cam.ty = 0.35;
      this.cam.tz = 0.15;
    } else if (nome === "c4") {
      this.cam.yaw = -0.82;
      this.cam.pitch = 0.56;
      this.cam.dist = 2.45;
      this.cam.tx = 0.0;
      this.cam.ty = -0.22;
      this.cam.tz = 0.32;
    } else if (nome === "pioneer") {
      this.cam.followPioneer = true;
      this.cam.pitch = 0.62;
      this.cam.dist = 2.8;
    } else if (nome === "top") {
      this.cam.yaw = -Math.PI / 2;
      this.cam.pitch = 1.48;
      this.cam.dist = 7.2;
      this.cam.tx = 1.1;
      this.cam.ty = 0.45;
      this.cam.tz = 0.0;
    }
  };

  Cena3D.prototype._bindEvents = function () {
    var self = this;
    var c = this.canvas;

    c.addEventListener("mousedown", function (e) {
      self._drag = {
        x: e.clientX,
        y: e.clientY,
        pan: e.shiftKey || e.button === 2 || e.button === 1,
      };
    });
    window.addEventListener("mouseup", function () {
      self._drag = null;
    });
    window.addEventListener("mousemove", function (e) {
      if (!self._drag) return;
      var dx = e.clientX - self._drag.x;
      var dy = e.clientY - self._drag.y;
      self._drag.x = e.clientX;
      self._drag.y = e.clientY;
      if (self._drag.pan) {
        self.cam.followPioneer = false;
        var escala = self.cam.dist * 0.0018;
        var cy = Math.cos(self.cam.yaw);
        var sy = Math.sin(self.cam.yaw);
        self.cam.tx -= (-sy * dx + cy * dy * Math.sin(self.cam.pitch)) * escala;
        self.cam.ty -= (cy * dx + sy * dy * Math.sin(self.cam.pitch)) * escala;
      } else {
        self.cam.yaw -= dx * 0.007;
        self.cam.pitch = clamp(self.cam.pitch + dy * 0.006, 0.14, 1.52);
      }
    });
    c.addEventListener("contextmenu", function (e) {
      e.preventDefault();
    });
    c.addEventListener(
      "wheel",
      function (e) {
        e.preventDefault();
        var fator = e.deltaY > 0 ? 1.1 : 0.9;
        self.cam.dist = clamp(self.cam.dist * fator, 1.3, 15.0);
      },
      { passive: false }
    );
  };

  Cena3D.prototype._buildProjector = function (w, h) {
    var cam = this.cam;
    var cp = Math.cos(cam.pitch);
    var sp = Math.sin(cam.pitch);
    var cy = Math.cos(cam.yaw);
    var sy = Math.sin(cam.yaw);

    // Posicao da camera orbitando (tx, ty, tz)
    var eyeX = cam.tx + cam.dist * cp * cy;
    var eyeY = cam.ty + cam.dist * cp * sy;
    var eyeZ = cam.tz + cam.dist * sp;

    // Vetor forward (camera -> alvo)
    var fx = -cp * cy;
    var fy = -cp * sy;
    var fz = -sp;

    // Vetor right = normalize(forward x [0,0,1]) = [fy, -fx, 0] / cp
    var rx = sy;
    var ry = -cy;
    var rz = 0;

    // Vetor up = right x forward
    var ux = -sp * cy;
    var uy = -sp * sy;
    var uz = cp;

    var fov = Math.min(w, h) * 1.05;
    var cx = w * 0.5;
    var cyScreen = h * 0.52;

    return function (px, py, pz) {
      var dx = px - eyeX;
      var dy = py - eyeY;
      var dz = pz - eyeZ;
      var zCam = dx * fx + dy * fy + dz * fz;
      if (zCam < 0.12) return null;
      var xCam = dx * rx + dy * ry + dz * rz;
      var yCam = dx * ux + dy * uy + dz * uz;
      var inv = fov / zCam;
      return {
        sx: cx + xCam * inv,
        sy: cyScreen - yCam * inv,
        depth: zCam,
        scale: inv,
      };
    };
  };

  Cena3D.prototype._pushBox = function (tris, proj, cx, cy, z0, sx, sy, sz, yaw, cor) {
    var c = Math.cos(yaw || 0);
    var s = Math.sin(yaw || 0);
    var hx = sx * 0.5;
    var hy = sy * 0.5;
    var cantosLoc = [
      [-hx, -hy],
      [hx, -hy],
      [hx, hy],
      [-hx, hy],
    ];
    var inf = [];
    var sup = [];
    for (var i = 0; i < 4; i++) {
      var lx = cantosLoc[i][0];
      var ly = cantosLoc[i][1];
      var wx = cx + lx * c - ly * s;
      var wy = cy + lx * s + ly * c;
      var pInf = proj(wx, wy, z0);
      var pSup = proj(wx, wy, z0 + sz);
      if (!pInf || !pSup) return;
      inf.push(pInf);
      sup.push(pSup);
    }

    // Topo
    var dTop = (sup[0].depth + sup[1].depth + sup[2].depth + sup[3].depth) * 0.25;
    tris.push({ pts: sup, fill: hexShade(cor, 1.12), stroke: hexShade(cor, 0.7), depth: dTop - 0.01 });

    // 4 faces laterais
    var tons = [0.92, 0.78, 0.86, 0.72];
    for (var f = 0; f < 4; f++) {
      var nf = (f + 1) % 4;
      var quad = [inf[f], inf[nf], sup[nf], sup[f]];
      // Backface culling 2D opcional? Mantemos ordenacao por profundidade para solidez
      var dFace = (quad[0].depth + quad[1].depth + quad[2].depth + quad[3].depth) * 0.25;
      tris.push({ pts: quad, fill: hexShade(cor, tons[f]), stroke: null, depth: dFace });
    }
  };

  Cena3D.prototype._pushSegment = function (tris, proj, a, b, larguraPx, cor) {
    var pa = proj(a.x, a.y, a.z);
    var pb = proj(b.x, b.y, b.z);
    if (!pa || !pb) return;
    tris.push({
      line: [pa, pb],
      width: Math.max(2, larguraPx * ((pa.scale + pb.scale) * 0.5) * 0.012),
      stroke: cor,
      depth: (pa.depth + pb.depth) * 0.5,
    });
  };

  Cena3D.prototype.render = function (cfg, state) {
    var canvas = this.canvas;
    var rect = canvas.parentElement.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;
    var dpr = window.devicePixelRatio || 1;
    var w = Math.floor(rect.width);
    var h = Math.floor(rect.height);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
    }

    var ctx = this.ctx;
    ctx.save();
    ctx.scale(dpr, dpr);

    // Fundo espacial estilo RViz escuro
    var grad = ctx.createLinearGradient(0, 0, 0, h);
    grad.addColorStop(0, "#090f1c");
    grad.addColorStop(1, "#0d1628");
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, w, h);

    if (!cfg || !state) {
      ctx.restore();
      return;
    }

    if (this.cam.followPioneer && state.pioneer && state.pioneer.pose) {
      this.cam.tx = state.pioneer.pose.x;
      this.cam.ty = state.pioneer.pose.y;
      this.cam.tz = 0.2;
    }

    var proj = this._buildProjector(w, h);

    // 1) Grade metrica no chao (z = 0)
    ctx.strokeStyle = "rgba(56, 82, 122, 0.32)";
    ctx.lineWidth = 1;
    for (var gx = -3; gx <= 5; gx++) {
      var p1 = proj(gx, -2, 0);
      var p2 = proj(gx, 3, 0);
      if (p1 && p2) {
        ctx.beginPath();
        ctx.moveTo(p1.sx, p1.sy);
        ctx.lineTo(p2.sx, p2.sy);
        ctx.stroke();
      }
    }
    for (var gy = -2; gy <= 3; gy++) {
      var q1 = proj(-3, gy, 0);
      var q2 = proj(5, gy, 0);
      if (q1 && q2) {
        ctx.beginPath();
        ctx.moveTo(q1.sx, q1.sy);
        ctx.lineTo(q2.sx, q2.sy);
        ctx.stroke();
      }
    }

    // Setor de seguranca J1 [-90, 90] no chao em torno da base do TM
    ctx.beginPath();
    var pCentroTM = proj(TM_BASE.x, TM_BASE.y, 0.01);
    if (pCentroTM) {
      ctx.moveTo(pCentroTM.sx, pCentroTM.sy);
      for (var ang = -90; ang <= 90; ang += 10) {
        var r = (ang * Math.PI) / 180;
        var sx = TM_BASE.x - Math.sin(r) * 0.85;
        var sy = TM_BASE.y + Math.cos(r) * 0.85;
        var ps = proj(sx, sy, 0.01);
        if (ps) ctx.lineTo(ps.sx, ps.sy);
      }
      ctx.closePath();
      ctx.fillStyle = "rgba(168, 85, 247, 0.09)";
      ctx.fill();
      ctx.strokeStyle = "rgba(168, 85, 247, 0.35)";
      ctx.stroke();
    }

    // 2) Planos de navegacao no piso
    var drawFloorPath = function (pts, color, width) {
      if (!pts || pts.length < 2) return;
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.beginPath();
      var started = false;
      for (var i = 0; i < pts.length; i++) {
        var pp = proj(pts[i][0], pts[i][1], 0.03);
        if (!pp) continue;
        if (!started) {
          ctx.moveTo(pp.sx, pp.sy);
          started = true;
        } else {
          ctx.lineTo(pp.sx, pp.sy);
        }
      }
      ctx.stroke();
    };
    drawFloorPath(state.pioneer.global_plan, "#10b981", 2.6);
    drawFloorPath(state.pioneer.local_plan, "#38bdf8", 2.0);

    // 3) Postos C1..C4 no chao
    var locais = cfg.locais || {};
    var labels3d = [];
    Object.keys(locais).forEach(function (nome) {
      var loc = locais[nome];
      var pc = proj(loc[0], loc[1], 0.015);
      if (!pc) return;
      var raioPx = Math.max(5, 0.22 * pc.scale);
      ctx.beginPath();
      ctx.arc(pc.sx, pc.sy, raioPx, 0, Math.PI * 2);
      ctx.fillStyle = nome === "C4" ? "rgba(34, 211, 238, 0.22)" : "rgba(245, 158, 11, 0.20)";
      ctx.fill();
      ctx.strokeStyle = nome === "C4" ? "#22d3ee" : "#f59e0b";
      ctx.lineWidth = 1.6;
      ctx.stroke();
      labels3d.push({ x: loc[0], y: loc[1], z: 0.14, txt: nome, cor: nome === "C4" ? "#67e8f9" : "#fde68a" });
    });

    // Lista de primitivas 3D ordenadas por profundidade (algoritmo do pintor)
    var prims = [];

    // 4) Paredes 3D extrudadas da arena (altura 0.34 m para nao esconder o robo)
    var walls = (cfg.mapa && cfg.mapa.walls_3d) || [];
    for (var wi = 0; wi < walls.length; wi++) {
      var wl = walls[wi];
      this._pushBox(prims, proj, wl[0], wl[1], 0.0, wl[2], wl[3], 0.32, 0.0, "#334155");
    }

    // 5) Bancada central do TM + Mesas Esquerda e Direita
    this._pushBox(prims, proj, TM_BASE.x, TM_BASE.y, 0.0, 0.34, 0.34, TM_BASE.z, 0.0, "#475569");
    this._pushBox(prims, proj, -0.58, -0.62, 0.0, 0.38, 0.34, 0.32, 0.0, "#1e3a5f");
    this._pushBox(prims, proj, 0.56, -0.46, 0.0, 0.38, 0.34, 0.32, -0.25, "#1e3a5f");
    labels3d.push({ x: -0.58, y: -0.62, z: 0.42, txt: "Mesa Esq", cor: "#93c5fd" });
    labels3d.push({ x: 0.56, y: -0.46, z: 0.42, txt: "Mesa Dir", cor: "#93c5fd" });

    // 6) Robo Movel Pioneer 3DX
    var pPose = state.pioneer.pose;
    var rx = pPose.x;
    var ry = pPose.y;
    var rth = pPose.theta_rad;
    var cr = Math.cos(rth);
    var sr = Math.sin(rth);
    // Centro geometrico do chassi fica -0.055m atras do base_link ([-0.28..+0.17])
    var chassiX = rx - 0.055 * cr;
    var chassiY = ry - 0.055 * sr;
    this._pushBox(prims, proj, chassiX, chassiY, 0.04, 0.45, 0.38, 0.20, rth, "#dc2626");
    // Bandeja superior preta
    this._pushBox(prims, proj, chassiX, chassiY, 0.24, 0.36, 0.32, 0.03, rth, "#1e293b");
    // Lidar SICK LMS291 azul na frente (+0.05m, z=0.27m)
    var lidX = rx + 0.05 * cr;
    var lidY = ry + 0.05 * sr;
    this._pushBox(prims, proj, lidX, lidY, 0.27, 0.12, 0.12, 0.11, rth, "#2563eb");

    // Peca carregada sobre o Pioneer
    var pecaPioneer = state.pioneer.peca_carregada;
    if (pecaPioneer) {
      this._pushBox(
        prims,
        proj,
        rx - 0.05 * cr,
        ry - 0.05 * sr,
        0.27,
        0.09,
        0.09,
        0.09,
        rth,
        CORES_PECA[pecaPioneer] || "#f59e0b"
      );
    }

    // 7) Braco Robotico 6-DOF Techman TM5X-900
    var fk = calcularCinematicaTM(state.tm.juntas_deg || [0, 0, 0, 0, 90, 0]);
    this._pushSegment(prims, proj, fk.pBase, fk.pOmbro, 18, "#94a3b8");
    this._pushSegment(prims, proj, fk.pOmbro, fk.pCotovelo, 15, "#cbd5e1");
    this._pushSegment(prims, proj, fk.pCotovelo, fk.pPunho1, 13, "#38bdf8");
    this._pushSegment(prims, proj, fk.pPunho1, fk.pPunho2, 10, "#94a3b8");
    this._pushSegment(prims, proj, fk.pPunho2, fk.pGarra, 8, "#f8fafc");

    // Dedos da garra paralela
    var abertura = state.tm.garra === "fechada" ? 0.025 : 0.065;
    var d1Top = {
      x: fk.pGarra.x + fk.latX * abertura,
      y: fk.pGarra.y + fk.latY * abertura,
      z: fk.pGarra.z,
    };
    var d1Bot = { x: d1Top.x, y: d1Top.y, z: d1Top.z - 0.06 };
    var d2Top = {
      x: fk.pGarra.x - fk.latX * abertura,
      y: fk.pGarra.y - fk.latY * abertura,
      z: fk.pGarra.z,
    };
    var d2Bot = { x: d2Top.x, y: d2Top.y, z: d2Top.z - 0.06 };
    this._pushSegment(prims, proj, d1Top, d1Bot, 5, state.tm.garra === "fechada" ? "#10b981" : "#f59e0b");
    this._pushSegment(prims, proj, d2Top, d2Bot, 5, state.tm.garra === "fechada" ? "#10b981" : "#f59e0b");

    if (state.tm.peca_em_garra) {
      this._pushBox(
        prims,
        proj,
        fk.pGarra.x,
        fk.pGarra.y,
        fk.pGarra.z - 0.08,
        0.08,
        0.08,
        0.08,
        0,
        CORES_PECA[state.tm.peca_em_garra] || "#f59e0b"
      );
    }

    // Ordena do mais distante para o mais proximo
    prims.sort(function (a, b) {
      return b.depth - a.depth;
    });

    for (var pi = 0; pi < prims.length; pi++) {
      var pr = prims[pi];
      if (pr.pts) {
        ctx.beginPath();
        ctx.moveTo(pr.pts[0].sx, pr.pts[0].sy);
        for (var k = 1; k < pr.pts.length; k++) {
          ctx.lineTo(pr.pts[k].sx, pr.pts[k].sy);
        }
        ctx.closePath();
        ctx.fillStyle = pr.fill;
        ctx.fill();
        if (pr.stroke) {
          ctx.strokeStyle = pr.stroke;
          ctx.lineWidth = 0.7;
          ctx.stroke();
        }
      } else if (pr.line) {
        ctx.beginPath();
        ctx.moveTo(pr.line[0].sx, pr.line[0].sy);
        ctx.lineTo(pr.line[1].sx, pr.line[1].sy);
        ctx.strokeStyle = pr.stroke;
        ctx.lineWidth = pr.width;
        ctx.lineCap = "round";
        ctx.stroke();
      }
    }

    // Pontos 3D do laser /scan na altura z = 0.30 m
    var scan = state.pioneer.scan || [];
    ctx.fillStyle = "#ef4444";
    for (var si = 0; si < scan.length; si++) {
      var sp3 = proj(scan[si][0], scan[si][1], 0.3);
      if (sp3) {
        ctx.fillRect(sp3.sx - 1.5, sp3.sy - 1.5, 3, 3);
      }
    }

    // Rotulos espaciais
    ctx.font = "bold 11px sans-serif";
    ctx.textAlign = "center";
    for (var li = 0; li < labels3d.length; li++) {
      var lb = labels3d[li];
      var pl = proj(lb.x, lb.y, lb.z);
      if (!pl) continue;
      ctx.fillStyle = "rgba(11, 15, 23, 0.75)";
      var tw = ctx.measureText(lb.txt).width + 8;
      ctx.fillRect(pl.sx - tw * 0.5, pl.sy - 10, tw, 15);
      ctx.fillStyle = lb.cor;
      ctx.fillText(lb.txt, pl.sx, pl.sy + 1);
    }

    ctx.restore();
  };

  global.Cena3D = Cena3D;
})(window);
