/* Logica principal da IHM Online:
 * - Conexao SSE em tempo real (/api/stream) com fallback automatico de polling (/api/state)
 * - Renderizador 2D interativo estilo RViz (mapa, laser, planos, footprint, TM e postos C1..C4)
 * - Integracao com Cena3D (view3d.js)
 * - Comandos: Pioneer C1..C4, TM esquerda/direita/home, velocidades, missao completa, plano, emergencia e reset
 */
(function () {
  "use strict";

  var ETAPAS_TM = ["IR_PRE_PICK", "PICK_STARTED", "PICK_CLEAR", "IR_PLACE", "PLACING", "HOME"];
  var CORES_PECA = { P1: "#f59e0b", P2: "#22d3ee", P3: "#a855f7" };

  var cfg = null;
  var state = null;
  var mapOffscreen = null;

  // Camera 2D (metros -> pixels)
  var cam2d = { cx: 1.15, cy: 0.55, scale: 68, initialized: false, drag: null };
  var cena3d = null;
  var vizMode = "split";

  function $(id) {
    return document.getElementById(id);
  }

  function showToast(msg, isErr) {
    var t = $("toast");
    t.textContent = msg;
    t.style.borderColor = isErr ? "#ef4444" : "#22d3ee";
    t.classList.add("show");
    clearTimeout(showToast._tm);
    showToast._tm = setTimeout(function () {
      t.classList.remove("show");
    }, 2800);
  }

  function postJSON(url, body) {
    return fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body || {}),
    })
      .then(function (r) {
        return r.json().then(function (d) {
          return { status: r.status, data: d };
        });
      })
      .then(function (res) {
        if (!res.data.ok) {
          showToast(res.data.message || "Comando recusado", true);
        } else if (res.data.message) {
          showToast(res.data.message, false);
        }
        return res.data;
      })
      .catch(function (err) {
        showToast("Erro de rede: " + err.message, true);
      });
  }

  // ==================== MAPA 2D OFFSCREEN ====================
  function construirTexturaMapa(m) {
    var c = document.createElement("canvas");
    c.width = m.width;
    c.height = m.height;
    var ctx = c.getContext("2d");
    var img = ctx.createImageData(m.width, m.height);
    var d = img.data;
    for (var r = 0; r < m.height; r++) {
      var row = m.grid[r];
      for (var col = 0; col < m.width; col++) {
        var v = row[col];
        var idx = (r * m.width + col) * 4;
        if (v === 100) {
          // Parede ocupada
          d[idx] = 226;
          d[idx + 1] = 232;
          d[idx + 2] = 240;
          d[idx + 3] = 255;
        } else if (v === 0) {
          // Piso livre navegavel
          d[idx] = 22;
          d[idx + 1] = 33;
          d[idx + 2] = 52;
          d[idx + 3] = 255;
        } else {
          // Desconhecido
          d[idx] = 10;
          d[idx + 1] = 15;
          d[idx + 2] = 25;
          d[idx + 3] = 255;
        }
      }
    }
    ctx.putImageData(img, 0, 0);
    return c;
  }

  function ajustarCamera2D(canvas) {
    if (!cfg || !cfg.mapa) return;
    var b = cfg.mapa.bounds;
    var rect = canvas.parentElement.getBoundingClientRect();
    if (rect.width < 20 || rect.height < 20) return;
    var spanX = b.x_max - b.x_min;
    var spanY = b.y_max - b.y_min;
    cam2d.cx = (b.x_min + b.x_max) * 0.5;
    cam2d.cy = (b.y_min + b.y_max) * 0.5;
    cam2d.scale = Math.min((rect.width - 36) / spanX, (rect.height - 46) / spanY);
    cam2d.initialized = true;
  }

  function render2D() {
    var canvas = $("canvas2d");
    var pane = $("pane2d");
    if (pane.classList.contains("hidden")) return;
    var rect = pane.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;

    var dpr = window.devicePixelRatio || 1;
    var w = Math.floor(rect.width);
    var h = Math.floor(rect.height);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
      if (!cam2d.initialized) ajustarCamera2D(canvas);
    }
    if (!cam2d.initialized && cfg) ajustarCamera2D(canvas);

    var ctx = canvas.getContext("2d");
    ctx.save();
    ctx.scale(dpr, dpr);
    ctx.fillStyle = "#0a0f19";
    ctx.fillRect(0, 0, w, h);

    if (!cfg || !state) {
      ctx.restore();
      return;
    }

    var toScreen = function (wx, wy) {
      return {
        x: w * 0.5 + (wx - cam2d.cx) * cam2d.scale,
        y: h * 0.5 - (wy - cam2d.cy) * cam2d.scale,
      };
    };

    // 1) Desenha ocupacao do arena.pgm
    var m = cfg.mapa;
    if (mapOffscreen) {
      var topLeft = toScreen(m.origin_x, m.origin_y + m.height * m.resolution);
      var drawW = m.width * m.resolution * cam2d.scale;
      var drawH = m.height * m.resolution * cam2d.scale;
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(mapOffscreen, topLeft.x, topLeft.y, drawW, drawH);
    }

    // 2) Grade metrica 1m x 1m
    ctx.strokeStyle = "rgba(100, 116, 139, 0.2)";
    ctx.lineWidth = 1;
    for (var gx = -3; gx <= 5; gx++) {
      var a = toScreen(gx, -2.5);
      var b = toScreen(gx, 3.5);
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    for (var gy = -2; gy <= 3; gy++) {
      var c1 = toScreen(-3.5, gy);
      var c2 = toScreen(5.5, gy);
      ctx.beginPath();
      ctx.moveTo(c1.x, c1.y);
      ctx.lineTo(c2.x, c2.y);
      ctx.stroke();
    }

    // 3) Planos Global e Local do move_base
    var drawPath = function (pts, color, lw) {
      if (!pts || pts.length < 2) return;
      ctx.strokeStyle = color;
      ctx.lineWidth = lw;
      ctx.beginPath();
      for (var i = 0; i < pts.length; i++) {
        var s = toScreen(pts[i][0], pts[i][1]);
        if (i === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
      }
      ctx.stroke();
    };
    drawPath(state.pioneer.global_plan, "#10b981", 2.5);
    drawPath(state.pioneer.local_plan, "#38bdf8", 2.0);

    // 4) Base e alcance do braco TM5X-900 ao lado de C4
    var tmBase = toScreen(0.0, -0.62);
    ctx.beginPath();
    ctx.moveTo(tmBase.x, tmBase.y);
    // No canvas Y cresce p/ baixo; J1=+90 aponta p/ -X (pi), J1=-90 aponta p/ +X (0), J1=0 aponta p/ +Y (-pi/2)
    ctx.arc(tmBase.x, tmBase.y, 0.78 * cam2d.scale, Math.PI, Math.PI * 2, false);
    ctx.closePath();
    ctx.fillStyle = "rgba(168, 85, 247, 0.10)";
    ctx.fill();
    ctx.strokeStyle = "rgba(168, 85, 247, 0.4)";
    ctx.lineWidth = 1;
    ctx.stroke();

    // Elo 2D da orientacao J1 do TM
    var j1Rad = (((state.tm.juntas_deg && state.tm.juntas_deg[0]) || 0) * Math.PI) / 180;
    var j2Rad = (((state.tm.juntas_deg && state.tm.juntas_deg[1]) || 0) * Math.PI) / 180;
    var alcance2d = 0.52 + 0.14 * Math.sin(j2Rad);
    var tmTip = toScreen(-Math.sin(j1Rad) * alcance2d, -0.62 + Math.cos(j1Rad) * alcance2d);
    ctx.strokeStyle = "#c084fc";
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(tmBase.x, tmBase.y);
    ctx.lineTo(tmTip.x, tmTip.y);
    ctx.stroke();
    ctx.fillStyle = "#a855f7";
    ctx.beginPath();
    ctx.arc(tmBase.x, tmBase.y, 5, 0, Math.PI * 2);
    ctx.fill();

    // 5) Postos C1..C4 (duplo clique envia o Pioneer)
    Object.keys(cfg.locais).forEach(function (nome) {
      var loc = cfg.locais[nome];
      var sc = toScreen(loc[0], loc[1]);
      var rPx = Math.max(8, 0.2 * cam2d.scale);
      ctx.beginPath();
      ctx.arc(sc.x, sc.y, rPx, 0, Math.PI * 2);
      ctx.fillStyle = nome === "C4" ? "rgba(34, 211, 238, 0.18)" : "rgba(245, 158, 11, 0.18)";
      ctx.fill();
      ctx.strokeStyle = nome === "C4" ? "#22d3ee" : "#f59e0b";
      ctx.lineWidth = 1.8;
      ctx.stroke();

      // Seta de orientacao desejada no ponto
      var ax = sc.x + Math.cos(loc[2]) * (rPx + 6);
      var ay = sc.y - Math.sin(loc[2]) * (rPx + 6);
      ctx.beginPath();
      ctx.moveTo(sc.x, sc.y);
      ctx.lineTo(ax, ay);
      ctx.stroke();

      ctx.fillStyle = "#f8fafc";
      ctx.font = "bold 11px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(nome, sc.x, sc.y + 4);
    });

    // 6) Nuvem de pontos do laser LMS291 (/scan)
    var scan = state.pioneer.scan || [];
    ctx.fillStyle = "#ef4444";
    for (var i = 0; i < scan.length; i++) {
      var sp = toScreen(scan[i][0], scan[i][1]);
      ctx.fillRect(sp.x - 1.5, sp.y - 1.5, 3, 3);
    }

    // 7) Footprint real do Pioneer 3DX + seta de yaw + peca carregada
    var pose = state.pioneer.pose;
    var fp = m.footprint || [
      [-0.28, -0.19],
      [-0.28, 0.19],
      [0.17, 0.19],
      [0.17, -0.19],
    ];
    var ct = Math.cos(pose.theta_rad);
    var st = Math.sin(pose.theta_rad);
    ctx.beginPath();
    for (var fi = 0; fi < fp.length; fi++) {
      var wx = pose.x + fp[fi][0] * ct - fp[fi][1] * st;
      var wy = pose.y + fp[fi][0] * st + fp[fi][1] * ct;
      var sfp = toScreen(wx, wy);
      if (fi === 0) ctx.moveTo(sfp.x, sfp.y);
      else ctx.lineTo(sfp.x, sfp.y);
    }
    ctx.closePath();
    ctx.fillStyle = "rgba(239, 68, 68, 0.78)";
    ctx.fill();
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 2;
    ctx.stroke();

    var pCenter = toScreen(pose.x, pose.y);
    var pFront = toScreen(pose.x + 0.28 * ct, pose.y + 0.28 * st);
    ctx.strokeStyle = "#fef08a";
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(pCenter.x, pCenter.y);
    ctx.lineTo(pFront.x, pFront.y);
    ctx.stroke();

    if (state.pioneer.peca_carregada) {
      ctx.fillStyle = CORES_PECA[state.pioneer.peca_carregada] || "#f59e0b";
      ctx.beginPath();
      ctx.arc(pCenter.x, pCenter.y, 5.5, 0, Math.PI * 2);
      ctx.fill();
    }

    ctx.restore();
  }

  function bind2DEvents() {
    var c = $("canvas2d");
    c.addEventListener("mousedown", function (e) {
      cam2d.drag = { x: e.clientX, y: e.clientY };
    });
    window.addEventListener("mouseup", function () {
      cam2d.drag = null;
    });
    window.addEventListener("mousemove", function (e) {
      if (!cam2d.drag) return;
      var dx = e.clientX - cam2d.drag.x;
      var dy = e.clientY - cam2d.drag.y;
      cam2d.drag.x = e.clientX;
      cam2d.drag.y = e.clientY;
      cam2d.cx -= dx / cam2d.scale;
      cam2d.cy += dy / cam2d.scale;
    });
    c.addEventListener(
      "wheel",
      function (e) {
        e.preventDefault();
        var fator = e.deltaY < 0 ? 1.12 : 0.89;
        cam2d.scale = Math.max(20, Math.min(320, cam2d.scale * fator));
      },
      { passive: false }
    );
    // Duplo clique num ponto C1..C4 manda o Pioneer direto para la
    c.addEventListener("dblclick", function (e) {
      if (!cfg) return;
      var rect = c.getBoundingClientRect();
      var sx = e.clientX - rect.left;
      var sy = e.clientY - rect.top;
      var wx = cam2d.cx + (sx - rect.width * 0.5) / cam2d.scale;
      var wy = cam2d.cy - (sy - rect.height * 0.5) / cam2d.scale;
      var melhor = null;
      var menorDist = 0.45;
      Object.keys(cfg.locais).forEach(function (nome) {
        var l = cfg.locais[nome];
        var d = Math.hypot(wx - l[0], wy - l[1]);
        if (d < menorDist) {
          menorDist = d;
          melhor = nome;
        }
      });
      if (melhor) {
        postJSON("/api/pioneer/goto", {
          local: melhor,
          validar_c4: $("chkValidarC4").checked,
        });
      }
    });
  }

  // ==================== ATUALIZACAO DE DOM ====================
  function setPill(el, status, texto) {
    el.className = "pill " + status;
    if (texto) el.textContent = texto;
  }

  function atualizarUI(s) {
    state = s;
    var ocupado = s.controlador.ocupado;
    var emEmerg = s.emergencia;

    $("emergencyBanner").classList.toggle("visible", emEmerg);
    $("ctrlDesc").textContent = s.controlador.descricao + " (" + s.controlador.modo + ")";
    var dot = $("sysDot");
    dot.className = "brand-dot " + (emEmerg ? "err" : ocupado ? "warn" : "");

    // Pills de conexao
    setPill($("pillMode"), s.modo_backend === "mock" ? "warn" : "ok", "MODO: " + s.modo_backend.toUpperCase());
    setPill($("pillPioneer"), s.conexoes.pioneer_ok ? "ok" : "err", "Pioneer / AMCL");
    setPill($("pillMB"), s.conexoes.move_base_ok ? "ok" : "warn", "move_base");

    if (s.conexoes.tm_5891_svr === null) {
      setPill($("pill5891"), "", "TM 5891: n/d");
    } else {
      setPill($("pill5891"), s.conexoes.tm_5891_svr ? "ok" : "err", "TM 5891: " + (s.conexoes.tm_5891_svr ? "ON" : "OFF"));
    }
    if (s.conexoes.tm_5890_link === null) {
      setPill($("pill5890"), "", "TM 5890: n/d");
    } else {
      setPill($("pill5890"), s.conexoes.tm_5890_link ? "ok" : "err", "TM 5890: " + (s.conexoes.tm_5890_link ? "ON" : "OFF"));
    }

    var tmEst = s.tm.estado || "--";
    setPill(
      $("pillTMState"),
      tmEst === "HOME" ? "ok" : tmEst === "OCUPADO" ? "warn" : "err",
      "TM: " + tmEst
    );

    // Pioneer Card
    var p = s.pioneer;
    $("pioneerActionTxt").textContent = p.acao;
    $("pioneerStateSub").textContent =
      "Estado: " + p.estado + (p.destino ? " • Destino: " + p.destino : "");
    $("pioneerStateBadge").textContent = p.estado;
    var pBan = $("pioneerBanner");
    pBan.className =
      "action-banner " +
      (p.estado === "EMERGENCIA" || p.estado === "ERRO"
        ? "err"
        : p.estado !== "IDLE"
        ? "active"
        : "");

    $("pioneerCargoBadge").textContent = p.peca_carregada
      ? "Carregando: " + p.peca_carregada
      : "Sem peça";
    $("mPioneerXY").textContent = p.pose.x.toFixed(2) + ", " + p.pose.y.toFixed(2) + " m";
    $("mPioneerTh").textContent = p.pose.theta_deg.toFixed(1) + "°";
    $("mPioneerVel").textContent = p.vel_linear.toFixed(2) + " m/s";
    $("mPioneerErrC4").textContent =
      (p.erro_c4.pos_m * 100).toFixed(1) + " cm / " + p.erro_c4.ang_deg.toFixed(1) + "°";
    $("lblPioneerVelReq").textContent = p.max_vel_solicitada.toFixed(2);
    $("lblPioneerVelApp").textContent = p.max_vel_aplicada.toFixed(2);

    // TM Card
    var tm = s.tm;
    $("tmActionTxt").textContent = tm.acao;
    $("tmStateSub").textContent = "Alvo: " + (tm.pose_alvo || "--") + " • Etapa: " + tm.etapa;
    $("tmStateBadge").textContent = tm.estado;
    $("tmGripperBadge").textContent =
      "Garra: " + tm.garra + (tm.peca_em_garra ? " (" + tm.peca_em_garra + ")" : "");
    var tBan = $("tmBanner");
    tBan.className =
      "action-banner " +
      (tm.etapa === "ERRO" || tm.etapa === "EMERGENCIA"
        ? "err"
        : tm.estado === "OCUPADO"
        ? "active"
        : tm.estado === "FORA_DE_HOME"
        ? "warn"
        : "");

    // Stepper do TM
    var idxEtapa = ETAPAS_TM.indexOf(tm.etapa);
    var nodes = document.querySelectorAll("#tmStepper .step-node");
    for (var i = 0; i < nodes.length; i++) {
      var nd = nodes[i];
      nd.classList.remove("done", "current");
      if (idxEtapa >= 0) {
        if (i < idxEtapa) nd.classList.add("done");
        else if (i === idxEtapa) nd.classList.add("current");
      }
    }

    // Juntas J1..J6
    for (var j = 0; j < 6; j++) {
      var val = (tm.juntas_deg && tm.juntas_deg[j]) || 0;
      var elJ = $("jVal" + j);
      if (elJ) {
        elJ.textContent = val.toFixed(1) + "°";
        if (j === 0) {
          elJ.style.color = Math.abs(val) > 90.0 ? "#f87171" : "#6ee7b7";
        }
      }
    }
    $("lblTmVel").textContent = Math.round((tm.vel_scaling || 0.2) * 100) + "%";

    // Bloqueia botoes de movimento enquanto ocupado ou em emergencia (exceto Emergencia e Reset)
    var bloquear = ocupado || emEmerg;
    var botoesMov = document.querySelectorAll(
      ".cmd-goto, #btnTmEsq, #btnTmDir, #btnTmHome, #btnRunMission, #btnRunPlan"
    );
    for (var bi = 0; bi < botoesMov.length; bi++) {
      botoesMov[bi].disabled = bloquear;
    }

    // Fila do Maestro
    $("maestroStateTxt").textContent = s.maestro.estado || "INATIVO";
    var fila = s.maestro.fila || (cfg && cfg.fila_ordenada) || [];
    var statusItens = s.maestro.status_itens || [];
    var qHtml = "";
    for (var qi = 0; qi < fila.length; qi++) {
      var f = fila[qi];
      var cls = statusItens[qi] || "";
      if (s.maestro.ativo && s.maestro.missao === qi) cls = "executando";
      qHtml +=
        '<div class="queue-item ' +
        cls +
        '">' +
        "<strong>#" +
        (qi + 1) +
        " " +
        f.peca +
        "@" +
        f.origem +
        "</strong>" +
        "<span>→ " +
        f.destino_tm +
        " (" +
        f.max_vel +
        " m/s, p" +
        f.prioridade +
        ")</span></div>";
    }
    $("queueList").innerHTML = qHtml;

    // Log em tempo real
    var logBox = $("logBox");
    var noFim = logBox.scrollHeight - logBox.scrollTop - logBox.clientHeight < 30;
    var evs = s.eventos || [];
    var lHtml = "";
    for (var ei = 0; ei < evs.length; ei++) {
      var ev = evs[ei];
      lHtml +=
        '<div class="log-line">' +
        '<span class="log-time">' +
        ev.hora +
        "</span>" +
        '<span class="log-src ' +
        ev.origem +
        '">[' +
        ev.origem +
        "]</span>" +
        '<span class="log-lvl-' +
        ev.nivel +
        '">' +
        ev.texto +
        "</span></div>";
    }
    if (logBox._lastHtml !== lHtml) {
      logBox.innerHTML = lHtml;
      logBox._lastHtml = lHtml;
      if (noFim) logBox.scrollTop = logBox.scrollHeight;
    }
  }

  // ==================== LOOP DE RENDERIZACAO ====================
  function loopAnimacao() {
    if (vizMode === "split" || vizMode === "2d") {
      render2D();
    }
    if ((vizMode === "split" || vizMode === "3d") && cena3d) {
      cena3d.render(cfg, state);
    }
    requestAnimationFrame(loopAnimacao);
  }

  // ==================== EVENTOS DE CONTROLE ====================
  function bindControls() {
    // Abas 2D / 3D / Split / Stream
    var tabs = document.querySelectorAll(".tab-btn");
    for (var i = 0; i < tabs.length; i++) {
      tabs[i].addEventListener("click", function () {
        vizMode = this.getAttribute("data-viz");
        for (var k = 0; k < tabs.length; k++) tabs[k].classList.remove("active");
        this.classList.add("active");
        var grid = $("vizGrid");
        grid.className = "viz-grid mode-" + vizMode;
        $("pane2d").classList.toggle("hidden", vizMode !== "split" && vizMode !== "2d");
        $("pane3d").classList.toggle("hidden", vizMode !== "split" && vizMode !== "3d");
        $("paneStream").classList.toggle("hidden", vizMode !== "stream");
        cam2d.initialized = false;
      });
    }

    $("btn2dFit").addEventListener("click", function () {
      ajustarCamera2D($("canvas2d"));
    });

    $("btnInitPoseC4").addEventListener("click", function () {
      postJSON("/api/pioneer/initialpose", { local: "C4" });
    });

    var camBtns = document.querySelectorAll("[data-cam]");
    for (var ci = 0; ci < camBtns.length; ci++) {
      camBtns[ci].addEventListener("click", function () {
        if (cena3d) cena3d.setPreset(this.getAttribute("data-cam"));
      });
    }

    $("btnLoadStream").addEventListener("click", function () {
      var url = $("streamUrlInput").value.trim();
      var wrap = $("streamFrameWrap");
      if (!url) return;
      if (url.indexOf("stream") >= 0 || url.indexOf("mjpg") >= 0 || url.indexOf("mjpeg") >= 0) {
        wrap.innerHTML = '<img src="' + url + '" alt="RViz Stream" />';
      } else {
        wrap.innerHTML = '<iframe src="' + url + '"></iframe>';
      }
    });

    // Emergencia e Reset
    $("btnEmergency").addEventListener("click", function () {
      postJSON("/api/emergency", {});
    });
    $("btnReset").addEventListener("click", function () {
      postJSON("/api/reset", {});
    });

    // Velocidade Pioneer
    $("rngPioneerVel").addEventListener("input", function () {
      $("lblPioneerVelReq").textContent = parseFloat(this.value).toFixed(2);
    });
    $("btnSetPioneerVel").addEventListener("click", function () {
      postJSON("/api/velocity", { pioneer_max_vel: parseFloat($("rngPioneerVel").value) });
    });
    var pChips = document.querySelectorAll("[data-pvel]");
    for (var pi = 0; pi < pChips.length; pi++) {
      pChips[pi].addEventListener("click", function () {
        var v = parseFloat(this.getAttribute("data-pvel"));
        $("rngPioneerVel").value = v;
        postJSON("/api/velocity", { pioneer_max_vel: v });
      });
    }

    // Destinos Pioneer C1..C4
    var gotoBtns = document.querySelectorAll(".cmd-goto");
    for (var gi = 0; gi < gotoBtns.length; gi++) {
      gotoBtns[gi].addEventListener("click", function () {
        postJSON("/api/pioneer/goto", {
          local: this.getAttribute("data-goto"),
          validar_c4: $("chkValidarC4").checked,
        });
      });
    }

    // Velocidade TM
    $("btnSetTmVel").addEventListener("click", function () {
      var pct = parseFloat($("rngTmVel").value) / 100.0;
      postJSON("/api/velocity", { tm_vel_scaling: pct });
    });
    var tChips = document.querySelectorAll("[data-tvel]");
    for (var ti = 0; ti < tChips.length; ti++) {
      tChips[ti].addEventListener("click", function () {
        var pct = parseFloat(this.getAttribute("data-tvel"));
        $("rngTmVel").value = pct;
        postJSON("/api/velocity", { tm_vel_scaling: pct / 100.0 });
      });
    }

    // Comandos TM
    $("btnTmEsq").addEventListener("click", function () {
      postJSON("/api/tm/transfer", {
        peca: $("selTmPeca").value,
        destino: "esquerda",
        exigir_c4: $("chkExigirC4").checked,
      });
    });
    $("btnTmDir").addEventListener("click", function () {
      postJSON("/api/tm/transfer", {
        peca: $("selTmPeca").value,
        destino: "direita",
        exigir_c4: $("chkExigirC4").checked,
      });
    });
    $("btnTmHome").addEventListener("click", function () {
      postJSON("/api/tm/home", {});
    });

    // Ao trocar a peca na Missao Completa, sugere automaticamente o lado do catalogo (mas permite mudar)
    $("selMissaoPeca").addEventListener("change", function () {
      if (cfg && cfg.catalogo_pecas && cfg.catalogo_pecas[this.value]) {
        $("selMissaoDestino").value = cfg.catalogo_pecas[this.value].destino_tm;
      }
    });

    $("btnRunMission").addEventListener("click", function () {
      postJSON("/api/mission/run", {
        origem: $("selMissaoOrigem").value,
        peca: $("selMissaoPeca").value,
        destino: $("selMissaoDestino").value,
      });
    });

    $("btnRunPlan").addEventListener("click", function () {
      postJSON("/api/plan/run", {});
    });
  }

  // ==================== CONEXAO COM O SERVIDOR ====================
  function conectarStream() {
    if (window.EventSource) {
      var es = new EventSource("/api/stream");
      es.onmessage = function (ev) {
        try {
          atualizarUI(JSON.parse(ev.data));
        } catch (_e) {}
      };
      es.onerror = function () {
        es.close();
        setTimeout(iniciarPollingFallback, 1000);
      };
    } else {
      iniciarPollingFallback();
    }
  }

  function iniciarPollingFallback() {
    setInterval(function () {
      fetch("/api/state")
        .then(function (r) {
          return r.json();
        })
        .then(atualizarUI)
        .catch(function () {});
    }, 250);
  }

  function init() {
    cena3d = new window.Cena3D($("canvas3d"));
    bind2DEvents();
    bindControls();

    fetch("/api/config")
      .then(function (r) {
        return r.json();
      })
      .then(function (dados) {
        cfg = dados;
        if (cfg.mapa) {
          mapOffscreen = construirTexturaMapa(cfg.mapa);
        }
        conectarStream();
        requestAnimationFrame(loopAnimacao);
      })
      .catch(function (err) {
        $("ctrlDesc").textContent = "Falha ao carregar configuracao: " + err.message;
      });
  }

  document.addEventListener("DOMContentLoaded", init);
})();
