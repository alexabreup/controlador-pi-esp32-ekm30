// Interface Conectada Electrolux EKM30 — JavaScript puro, sem dependências externas.
// Apenas monitora e envia comandos: nunca participa da malha de controle PI (núcleo 1 do ESP32).
(function () {
  'use strict';

  var HB_MS = 500;
  var JANELA_S = 60;
  var STALE_MS = 2000;
  var LOG_MAX = 20000;
  var PASSO_DUTY = 0.5;
  var REGIME_LIMITE_S = 600; // 10:00 de regime contínuo do fabricante
  var LED_MEIO_PERIODO = [0, 0, 500, 250, 125, 1000, 2500, 500, 500, 250, 250];
  var LED_FASE_OPOSTA = { 8: true, 10: true };
  var NIVEL_RPM_DIRETO = 255;
  var DADO_FRESCO_MS = 2000;
  var EQ_REDE_V = 127, EQ_MOTOR_MIN_V = 20, EQ_MOTOR_MAX_V = 40;
  var NOMES_LPA = ['NIVEL0', 'P_RISCO', 'PQ_RISCO', 'Q_CRITICO', 'Q_CONTRADICAO', 'P_CONTRADICAO', 'P_CRITICO', 'FALHA'];
  var CLASSE_LPA = { 1: 'risco', 2: 'risco', 3: 'critico', 4: 'contradicao', 5: 'contradicao', 6: 'critico', 7: 'critico' };
  var COR_LPA = { risco: '#D97706', contradicao: '#E05A47', critico: '#D9383A' };

  var NOMES_ESTADO = {
    DESLIGADO: 'DESLIGADO',
    PARTINDO: 'PARTINDO',
    OPERANDO: 'OPERANDO',
    CALIBRACAO: 'CALIBRAÇÃO',
    FALHA: 'FALHA',
    EMERGENCIA: 'EMERGÊNCIA'
  };

  var NOMES_FALHA = {
    SEM_ROTACAO: 'sem rotação',
    SOBRE_ROTACAO: 'sobre-rotação',
    SOBRECORRENTE: 'sobrecorrente',
    COMUNICACAO: 'perda de comunicação',
    PRAZO: 'prazo perdido',
    REGIME: 'bloqueio de regime',
    SCT_INVALIDO: 'sensor SCT inválido'
  };

  // Tradução de códigos industriais para linguagem natural + passo a passo de verificação
  var DIAGNOSTICOS = {
    EMERGENCIA: {
      kicker: 'Parada de segurança ativa',
      titulo: 'Parada de emergência acionada',
      resumo: 'O PWM foi zerado imediatamente e o relé K1 e a bomba foram abertos no mesmo ciclo de 20 ms.',
      passos: [
        'Verifique se a tigela, o batedor e a bancada estão livres e seguros.',
        'Confirme se a chave física da rede está sob controle antes de retomar.',
        'Clique em “Rearmar sistema” para liberar a batedeira novamente em DESLIGADO.'
      ]
    },
    SEM_ROTACAO: {
      kicker: 'Proteção mecânica / sensor',
      titulo: 'Motor sem rotação detectada',
      resumo: 'O controlador aplicou duty acima de 10 % com relé fechado, mas nenhum pulso de rotação chegou ao GPIO27 por 3 segundos.',
      passos: [
        'Confirme se a alimentação da batedeira e o relé K1 estão energizando o motor.',
        'Verifique o optoacoplador de leitura (PC817 U3) e o resistor pull-up de 10 kΩ no GPIO27.',
        'Se estiver realizando teste de bancada sem motor conectado, ative “Teste de bancada sem motor” em Calibração.',
        'Após corrigir, clique em “Rearmar sistema”.'
      ]
    },
    SOBRE_ROTACAO: {
      kicker: 'Proteção de velocidade',
      titulo: 'Rotação acima do limite de segurança',
      resumo: 'A velocidade medida ultrapassou o teto configurado (RPM máximo). O motor foi desligado para evitar danos.',
      passos: [
        'Verifique se o parâmetro PPR (pulsos por volta) está calibrado corretamente em Calibração.',
        'Inspecione se há ruído elétrico na linha do sensor de rotação (GPIO27).',
        'Aguarde a parada completa do eixo e clique em “Rearmar sistema”.'
      ]
    },
    SOBRECORRENTE: {
      kicker: 'Proteção elétrica',
      titulo: 'Corrente do motor acima do limite',
      resumo: 'A corrente RMS medida pelo sensor SCT excedeu o limite configurado e o sistema abriu o relé por segurança.',
      passos: [
        'Verifique se há sobrecarga mecânica ou travamento no batedor da EKM30.',
        'Confira o limite de Corrente máxima (A) e a integridade do sensor SCT no GPIO35 (D35).',
        'Alivie a carga e clique em “Rearmar sistema”.'
      ]
    },
    COMUNICACAO: {
      kicker: 'Proteção do enlace UART',
      titulo: 'Perda de comunicação com o supervisor ESP32-S3',
      resumo: 'No modo REMOTO, mais de 150 ms se passaram sem receber quadros CMD válidos pela UART2 (921600 bps).',
      passos: [
        'Confira os fios cruzados TX/RX entre o ESP32-S3 (GPIO17/18) e este nó (GPIO16/17).',
        'Verifique se o GND comum entre os dois microcontroladores está conectado.',
        'Consulte os contadores de bytes e CRC na aba Telemetria ou envie comando de rearme pelo supervisor.'
      ]
    },
    PRAZO: {
      kicker: 'Determinismo de tempo real',
      titulo: 'Estouro de prazo na tarefa de controle (20 ms)',
      resumo: 'Cinco ciclos consecutivos ultrapassaram o prazo de execução ou atraso máximo permitido. O motor foi colocado em estado seguro.',
      passos: [
        'Abra a aba Telemetria e exporte o histograma de jitter (CSV) para análise.',
        'Verifique se o firmware está compilado com disparo por timer de hardware no núcleo 1.',
        'Clique em “Rearmar sistema” após inspecionar as métricas de determinismo.'
      ]
    }
  };

  var TITULOS_TELA = {
    painel: ['Painel da Batedeira EKM30', 'Cozinha · Controle PI em tempo real (20 ms)'],
    comando: ['Comando & Acionamento', 'Operação direta, velocidades, bomba e segurança'],
    graficos: ['Telemetria & Diagnósticos', 'Curvas PI, lógica paraconsistente, DAQ e determinismo'],
    calibracao: ['Calibração & Configurações', 'Duty manual, tabela ff(), ensaio de degrau e rede Wi-Fi']
  };

  var $ = function (id) { return document.getElementById(id); };

  var est = null;
  var ultimaTel = 0;
  var ws = null;
  var wsAberto = false;
  var reconectarTimer = null;
  var serie = [];
  var registro = [];
  var sliderEditando = false;
  var ultimoEnvioSlider = 0;
  var pendentes = {}; // cmd -> { timer, btn }
  var modoDemo = /[?&]demo=1\b/.test(location.search);

  // ---------- Tema Claro / Escuro ----------
  function temaAtual() {
    return document.documentElement.getAttribute('data-theme') === 'dark' ? 'dark' : 'light';
  }

  function aplicarTema(tema, redesenhar) {
    if (tema === 'dark') document.documentElement.setAttribute('data-theme', 'dark');
    else document.documentElement.removeAttribute('data-theme');
    try { localStorage.setItem('ekm30_tema', tema); } catch (e) { /* ignora */ }
    var lbls = document.querySelectorAll('.tema-label');
    Array.prototype.forEach.call(lbls, function (el) {
      el.textContent = tema === 'dark' ? 'Modo Claro' : 'Modo Escuro';
    });
    var metaTheme = document.querySelector('meta[name="theme-color"]');
    if (metaTheme) metaTheme.setAttribute('content', tema === 'dark' ? '#121820' : '#001E36');
    if (redesenhar !== false) {
      desenhaGrafico();
      desenhaTudoMulti();
    }
  }

  function alternarTema() {
    aplicarTema(temaAtual() === 'dark' ? 'light' : 'dark', true);
  }

  (function initTema() {
    var salvo = null;
    try { salvo = localStorage.getItem('ekm30_tema'); } catch (e) { /* ignora */ }
    if (salvo === 'dark' || salvo === 'light') aplicarTema(salvo, false);
    else aplicarTema('light', false);
  })();

  // ---------- Sidebar Colapsável (Desktop) ----------
  (function initSidebar() {
    var shell = $('app-shell');
    var btn = $('btn-sidebar-toggle');
    if (!shell || !btn) return;
    try {
      if (localStorage.getItem('ekm30_sidebar') === 'collapsed') {
        shell.classList.add('sidebar-collapsed');
        btn.setAttribute('aria-expanded', 'false');
      }
    } catch (e) { /* ignora */ }
    btn.addEventListener('click', function () {
      var col = shell.classList.toggle('sidebar-collapsed');
      btn.setAttribute('aria-expanded', col ? 'false' : 'true');
      try { localStorage.setItem('ekm30_sidebar', col ? 'collapsed' : 'expanded'); } catch (e) { /* ignora */ }
      setTimeout(function () { desenhaGrafico(); desenhaTudoMulti(); }, 220);
    });
  })();

  // ---------- Utilidades ----------
  function toast(msg) {
    var t = $('toast');
    if (!t) return;
    t.textContent = msg;
    t.hidden = false;
    clearTimeout(toast.h);
    toast.h = setTimeout(function () { t.hidden = true; }, 3500);
  }

  function mmss(s) {
    s = Math.max(0, Math.round(s));
    var m = Math.floor(s / 60), r = s % 60;
    return m + ':' + (r < 10 ? '0' : '') + r;
  }

  function horaCurta(ms) {
    var d = new Date(ms);
    var p = function (n) { return n < 10 ? '0' + n : String(n); };
    return p(d.getHours()) + ':' + p(d.getMinutes()) + ':' + p(d.getSeconds());
  }

  function fixed(v, n) { return (typeof v === 'number' && isFinite(v) ? v : 0).toFixed(n); }

  function marca(id, tipo) {
    var el = $(id);
    if (!el) return;
    el.className = 'tag tag-' + tipo;
    el.textContent = tipo === 'sim' ? 'SIMULADO' : (tipo === 'est' ? 'ESTIMADO' : 'REAL');
  }

  function txt(id, v) {
    var el = $(id);
    if (el) el.textContent = v;
  }

  function setDisabled(id, dis) {
    var el = $(id);
    if (el) el.disabled = !!dis;
  }

  function cssVar(nome, fallback) {
    var v = getComputedStyle(document.documentElement).getPropertyValue(nome);
    return (v && v.trim()) || fallback;
  }

  function traduzFalhas(causa) {
    if (!causa) return '';
    return causa.split('+').map(function (f) { return NOMES_FALHA[f] || f; }).join(', ');
  }

  function baixar(url, nome) {
    if (modoDemo) { toast('Modo demonstração: exportação indisponível sem ESP32.'); return; }
    fetch(url).then(function (r) {
      if (!r.ok) throw new Error(r.status);
      return r.blob();
    }).then(function (b) {
      salvaBlob(b, nome);
    }).catch(function () { toast('Nada para baixar ainda'); });
  }

  function salvaBlob(blob, nome) {
    var a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = nome;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    setTimeout(function () { URL.revokeObjectURL(a.href); }, 1000);
  }

  function carimbo() { return new Date().toISOString().replace(/[:.]/g, '-'); }

  // ---------- Modais Acessíveis ----------
  function abrirModal(id) {
    var m = $(id);
    if (m) m.hidden = false;
  }

  function fecharModal(id) {
    var m = $(id);
    if (m) m.hidden = true;
  }

  Array.prototype.forEach.call(document.querySelectorAll('[data-close-modal]'), function (btn) {
    btn.addEventListener('click', function () { fecharModal(btn.getAttribute('data-close-modal')); });
  });

  Array.prototype.forEach.call(document.querySelectorAll('.modal-backdrop'), function (bd) {
    bd.addEventListener('click', function (ev) { if (ev.target === bd) bd.hidden = true; });
  });

  document.addEventListener('keydown', function (ev) {
    if (ev.key === 'Escape') {
      fecharModal('modal-reconexao');
      fecharModal('modal-confirm');
    }
  });

  function confirmarAcao(titulo, mensagem, aoConfirmar) {
    txt('modal-conf-title', titulo);
    txt('modal-conf-msg', mensagem);
    var okBtn = $('modal-conf-ok');
    var cancelBtn = $('modal-conf-cancel');
    okBtn.onclick = function () { fecharModal('modal-confirm'); aoConfirmar(); };
    cancelBtn.onclick = function () { fecharModal('modal-confirm'); };
    abrirModal('modal-confirm');
  }

  // ---------- Feedback Assíncrono (Prevenção de Falsos Acionamentos) ----------
  function atualizaBannerPendente() {
    var ativos = Object.keys(pendentes);
    var box = $('cmd-status');
    if (!box) return;
    if (ativos.length) {
      txt('cmd-status-txt', 'Enviando comando...');
      box.hidden = false;
    } else {
      box.hidden = true;
    }
  }

  function iniciarPendente(cmd, btn) {
    if (cmd === 'emerg' || cmd === 'duty') return; // emergência nunca trava; slider é contínuo
    limparPendente(cmd);
    if (btn) btn.classList.add('is-loading');
    pendentes[cmd] = {
      btn: btn || null,
      timer: setTimeout(function () { limparPendente(cmd); }, 2000)
    };
    atualizaBannerPendente();
  }

  function limparPendente(cmd) {
    var p = pendentes[cmd];
    if (!p) return;
    clearTimeout(p.timer);
    if (p.btn) p.btn.classList.remove('is-loading');
    delete pendentes[cmd];
    atualizaBannerPendente();
  }

  // ---------- Comunicação WebSocket + Fallback REST ----------
  function enviar(cmd, valor, btnOrigem) {
    if (cmd !== 'emerg' && cmd !== 'duty' && cmd !== 'pulse' && pendentes[cmd]) return false;

    if (modoDemo) {
      iniciarPendente(cmd, btnOrigem);
      setTimeout(function () {
        limparPendente(cmd);
        demoAplicarCmd(cmd, valor);
      }, cmd === 'emerg' ? 10 : 180);
      return true;
    }

    var obj = { cmd: cmd };
    if (valor !== undefined) obj.valor = valor;
    iniciarPendente(cmd, btnOrigem);

    if (ws && wsAberto) {
      try {
        ws.send(JSON.stringify(obj));
        return true;
      } catch (e) {
        limparPendente(cmd);
      }
    }

    fetch('/api/cmd', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(obj)
    })
      .then(function (r) { return r.json(); })
      .then(function (j) {
        limparPendente(cmd);
        if (!j.ok) toast('Comando recusado: ' + j.msg);
      })
      .catch(function () {
        limparPendente(cmd);
        toast('Sem conexão com a bancada EKM30');
      });
    return false;
  }

  function conectar(forcar) {
    if (modoDemo) return;
    if (reconectarTimer) { clearTimeout(reconectarTimer); reconectarTimer = null; }
    if (forcar && ws) {
      try { ws.onclose = null; ws.close(); } catch (e) { /* ignora */ }
      wsAberto = false;
    }
    var proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
    try {
      ws = new WebSocket(proto + location.host + '/ws');
    } catch (e) {
      atualizaConexao();
      reconectarTimer = setTimeout(conectar, 1500);
      return;
    }
    ws.onopen = function () { wsAberto = true; atualizaConexao(); };
    ws.onclose = function () {
      wsAberto = false;
      atualizaConexao();
      reconectarTimer = setTimeout(conectar, 1200);
    };
    ws.onerror = function () { try { ws.close(); } catch (e) { /* ignora */ } };
    ws.onmessage = function (ev) {
      var j;
      try { j = JSON.parse(ev.data); } catch (e) { return; }
      if (j.ack !== undefined) {
        limparPendente(j.ack);
        if (!j.ok) toast('Recusado: ' + j.msg);
        return;
      }
      recebeTelemetria(j);
    };
  }

  function emOperacao() {
    return est && (est.estado === 'PARTINDO' || est.estado === 'OPERANDO' || est.estado === 'CALIBRACAO');
  }

  // Heartbeat (homem-morto 500 ms)
  setInterval(function () {
    if (!modoDemo && wsAberto && emOperacao()) {
      try { ws.send('{"cmd":"hb"}'); } catch (e) { /* ignora */ }
    }
  }, HB_MS);

  function atualizaConexao() {
    var viva = modoDemo ? true : (wsAberto && (Date.now() - ultimaTel) < STALE_MS);
    var aguardandoPrimeira = !modoDemo && ultimaTel === 0 && wsAberto;

    document.body.classList.toggle('is-offline', !viva && !aguardandoPrimeira);

    var banner = $('aviso-conexao');
    if (banner) banner.hidden = viva || aguardandoPrimeira;

    var tsTxt = ultimaTel > 0
      ? 'Offline — Último estado reportado às ' + horaCurta(ultimaTel) + '.'
      : 'Aguardando primeira comunicação com a bancada.';
    txt('offline-ts', tsTxt);
    txt('side-ts', ultimaTel > 0 ? 'Última leitura: ' + horaCurta(ultimaTel) : 'Última leitura: —');

    var chip = $('chip-conn');
    if (chip) {
      chip.className = 'chip chip-conn ' + (viva ? 'online' : 'offline');
      txt('chip-conn-txt', modoDemo ? 'Demo' : (viva ? 'Online' : 'Offline'));
    }

    var dot = $('side-dot');
    if (dot) dot.className = 'status-dot' + (viva ? ' online' : '');
    txt('side-conn', modoDemo ? 'Simulação local' : (viva ? 'Online · 4 Hz' : 'Offline'));

    var vc = $('v-conexao');
    if (vc) {
      vc.textContent = modoDemo ? 'MODO DEMONSTRAÇÃO (4 Hz)' : (viva ? 'CONECTADO (WebSocket · 4 Hz)' : 'OFFLINE — Última leitura ' + (ultimaTel > 0 ? horaCurta(ultimaTel) : '—'));
      vc.style.color = viva ? 'var(--eco-text)' : 'var(--danger-text)';
    }
  }
  setInterval(atualizaConexao, 500);

  // ---------- Telemetria ----------
  function recebeTelemetria(t) {
    est = t;
    ultimaTel = Date.now();
    var agora = ultimaTel;

    var u = t.uart || {};
    var dq = (t.daq && t.daq.idade_ms < DADO_FRESCO_MS) ? t.daq : null;
    var lp = (t.lpa && t.lpa.idade_ms < DADO_FRESCO_MS * 3) ? t.lpa : null;
    var ligadoEq = t.rele && t.estado !== 'FALHA' && t.estado !== 'EMERGENCIA';
    var num = function (v) { return typeof v === 'number' ? v : NaN; };

    serie.push({
      t: agora, alvo: t.rpm_alvo, rpm: t.rpm, duty: t.duty,
      cursor: t.v_cursor, corrente: t.i_valida ? t.i_rms : 0, hz: t.hz,
      dc: t.dc_v, uart: u.err || 0, estado: t.estado_id || 0,
      erro: t.rpm_alvo - t.rpm, duty_alvo: t.duty_alvo, integral: t.integral, sat: t.pi_sat ? 1 : 0,
      pwm_banco: dq ? num(dq.pwm) : NaN, cursor_banco: dq ? num(dq.cursor) : NaN, op_hz: dq ? num(dq.op_hz) : NaN,
      v_rede_sim: dq ? num(dq.vcc_eq) : NaN, v_motor_sim: dq ? num(dq.v_motor_eq) : NaN,
      v_rede_est: dq ? NaN : (ligadoEq ? EQ_REDE_V : 0),
      v_motor_est: dq ? NaN : (ligadoEq && t.estado === 'OPERANDO' ? EQ_MOTOR_MIN_V + (EQ_MOTOR_MAX_V - EQ_MOTOR_MIN_V) * Math.min(1, t.duty / 100) : 0),
      cursor_est: t.v_cursor,
      mu_p: lp ? num(lp.mu_p) : NaN, lam_p: lp ? num(lp.lam_p) : NaN, mu_q: lp ? num(lp.mu_q) : NaN,
      lam_q: lp ? num(lp.lam_q) : NaN, lpa_estado: lp ? lp.estado_id : NaN
    });
    while (serie.length && agora - serie[0].t > JANELA_S * 1000) serie.shift();
    registraEventoLpa(lp, agora);

    registro.push([
      new Date(agora).toISOString(), t.t, t.estado, t.modo, t.causa, t.rele ? 1 : 0, t.nivel,
      fixed(t.rpm_alvo, 0), fixed(t.rpm, 0), fixed(t.duty, 1), fixed(t.v_cursor, 3), fixed(t.i_rms, 2),
      fixed(t.hz, 1), fixed(t.periodo_us, 0), t.ppr, fixed(t.kp, 4), fixed(t.ki, 4)
    ]);
    if (registro.length > LOG_MAX) registro.shift();
    txt('r-n', registro.length);

    atualizaTela();
    atualizaConexao();
  }

  function atualizaDiagnosticoFalha(t) {
    var box = $('diag-falha');
    if (!box) return;
    var parada = t.estado === 'FALHA' || t.estado === 'EMERGENCIA';
    if (!parada) {
      box.hidden = true;
      return;
    }

    var chave = t.estado === 'EMERGENCIA' ? 'EMERGENCIA' : ((t.causa || '').split('+')[0] || '');
    var info = DIAGNOSTICOS[chave] || {
      kicker: 'Proteção do firmware acionada',
      titulo: 'Falha detectada: ' + (traduzFalhas(t.causa) || 'verificação necessária'),
      resumo: 'O controlador desligou a saída PWM e abriu o relé de potência para manter a bancada segura.',
      passos: [
        'Inspecione as conexões físicas da batedeira e dos sensores na bancada.',
        'Verifique os detalhes técnicos na aba Telemetria.',
        'Clique em “Rearmar sistema” para retornar ao estado DESLIGADO.'
      ]
    };

    txt('diag-kicker', info.kicker);
    txt('diag-titulo', info.titulo);
    txt('diag-resumo', info.resumo);

    var ol = $('diag-passos');
    if (ol) {
      ol.innerHTML = info.passos.map(function (p) { return '<li>' + p + '</li>'; }).join('');
    }

    setDisabled('diag-btn-rearma', !parada);
    box.hidden = false;
  }

  function atualizaStepperFases(estadoNome) {
    var steps = document.querySelectorAll('.phase-step');
    Array.prototype.forEach.call(steps, function (el) {
      el.classList.toggle('active', el.getAttribute('data-phase') === estadoNome);
    });
  }

  function atualizaTela() {
    var t = est;
    if (!t) return;
    var det = t.det || {};
    var u = t.uart || {};
    var b = t.bomba || {};

    // Hero RPM & Gauge
    var rpmMax = t.rpm_max || 7000;
    txt('v-rpm', Math.round(t.rpm));
    txt('v-alvo', Math.round(t.rpm_alvo));
    txt('v-duty-inline', fixed(t.duty, 1));
    txt('v-malha', t.malha ? 'Malha fechada (PI)' : (t.rot_valida ? 'Malha aberta' : 'Sem rotação medida'));
    txt('gauge-max-lbl', Math.round(rpmMax) + ' rpm');

    var pctRpm = Math.max(0, Math.min(100, (t.rpm / rpmMax) * 100));
    var pctAlvo = Math.max(0, Math.min(100, (t.rpm_alvo / rpmMax) * 100));
    var gRpm = $('gauge-rpm'), gAlvo = $('gauge-alvo'), mxBar = $('mx-rpm-bar');
    if (gRpm) gRpm.style.width = pctRpm.toFixed(1) + '%';
    if (gAlvo) gAlvo.style.left = pctAlvo.toFixed(1) + '%';
    if (mxBar) mxBar.setAttribute('width', (48 * pctRpm / 100).toFixed(1));

    // Esquemático da Batedeira EKM30
    var stage = $('mixer-stage');
    if (stage) stage.setAttribute('data-running', (t.rpm > 30 || (t.rele && t.duty > 1)) ? 'true' : 'false');
    var badgeRele = $('badge-rele');
    if (badgeRele) {
      badgeRele.textContent = t.rele ? 'Relé K1 fechado' : 'Relé aberto';
      badgeRele.className = 'pill ' + (t.rele ? 'pill-eco' : 'pill-muted');
    }
    var pRing = $('mx-pump-ring'), pDot = $('mx-pump-dot');
    if (pRing) pRing.classList.toggle('on', !!b.on);
    if (pDot) pDot.classList.toggle('on', !!b.on);
    atualizaStepperFases(t.estado);

    // Métricas Coluna 3
    txt('v-hz', fixed(t.hz, 1));
    txt('v-periodo', Math.round(t.periodo_us));
    txt('v-bordas', Math.round(t.bordas_s));
    txt('v-duty', fixed(t.duty, 1));
    txt('v-duty-alvo', fixed(t.duty_alvo, 1));
    txt('v-vcursor', fixed(t.v_cursor, 2));
    txt('v-corrente', t.i_valida ? fixed(t.i_rms, 2) : '—');
    txt('v-estado', NOMES_ESTADO[t.estado] || t.estado);
    txt('v-causa', t.causa ? traduzFalhas(t.causa) : 'Nenhuma');
    txt('v-kp', fixed(t.kp, 4));
    txt('v-ki', fixed(t.ki, 4));
    txt('v-ligado', mmss(t.t_ligado_s));
    txt('v-bloqueio', t.bloqueio_s > 0 ? mmss(t.bloqueio_s) + ' restantes' : 'Liberado');
    txt('v-bomba', b.ms || 0);
    txt('v-bomba-on', b.on ? '· DOSANDO' : '');
    txt('v-dc', fixed(t.dc_v, 2));

    // Barra de regime térmico (10 min)
    var barReg = $('bar-regime');
    if (barReg) {
      var pctReg = Math.max(0, Math.min(100, ((t.t_ligado_s || 0) / REGIME_LIMITE_S) * 100));
      barReg.style.width = pctReg.toFixed(1) + '%';
      barReg.className = 'progress-fill ' + (t.bloqueio_s > 0 ? 'danger' : (pctReg > 80 ? 'warm' : 'eco'));
    }

    // Origem da corrente e DC do SCT
    marca('t-corrente', t.i_sim ? 'sim' : 'real');
    marca('t-dc', t.i_sim ? 'sim' : 'real');
    var vcEl = $('v-corrente'), vdEl = $('v-dc');
    if (vcEl && vcEl.parentNode) vcEl.parentNode.classList.toggle('valor-sim', !!t.i_sim);
    if (vdEl && vdEl.parentNode) vdEl.parentNode.classList.toggle('valor-sim', !!t.i_sim);
    txt('v-corrente-nota', t.i_sim ? 'SIMULADA (proporcional ao duty)' : '');
    $('msg-sct-sim').hidden = !t.i_sim;

    var dqv = (t.daq && t.daq.idade_ms < DADO_FRESCO_MS) ? t.daq : null;
    txt('v-cursor-real', dqv ? 'medido no banco (GPIO4): ' + fixed(dqv.cursor, 3) + ' V (REAL)' : 'medido real: só no DAQ do banco');
    $('t-op-sim').hidden = !dqv;

    // Enlace UART
    var idade = u.idade_ms;
    var semRetorno = t.modo === 'REMOTO' && (!(u.cmd > 0) || !(u.tel > 0));
    var timeout = idade >= 0 && idade > (u.timeout_ms || 150);
    txt('u-idade', idade < 0 ? 'nenhum CMD' : idade + ' ms');
    txt('u-timeout', timeout ? 'SIM (> ' + (u.timeout_ms || 150) + ' ms)' : 'não');

    var mu = $('msg-uart');
    if (semRetorno) {
      mu.hidden = false;
      mu.className = 'notice ' + (t.modo === 'REMOTO' ? 'notice-danger' : 'notice-info');
      mu.textContent = 'Enlace UART sem retorno: CMD=' + (u.cmd || 0) + ', TEL=' + (u.tel || 0) +
        ', bytes_rx=' + (u.bytes || 0) + ', descartados=' + (u.desc || 0) + ', CRC=' + (u.crc || 0) +
        '. Confira TX/RX cruzados e o GND comum com o supervisor ESP32-S3.';
    } else if (t.modo === 'REMOTO' && t.web_override_remoto) {
      mu.hidden = false;
      mu.className = 'notice notice-warm';
      mu.textContent = 'Comando local ativo: CMDs do S3 ignorados.';
      var devolve = document.createElement('button');
      devolve.type = 'button';
      devolve.className = 'btn btn-sm btn-primary';
      devolve.textContent = 'Devolver controle ao S3';
      devolve.onclick = function () { enviar('devolve_s3', undefined, devolve); };
      mu.appendChild(document.createTextNode(' '));
      mu.appendChild(devolve);
    } else if (timeout && t.modo === 'REMOTO') {
      mu.hidden = false;
      mu.className = 'notice notice-danger';
      mu.textContent = 'Timeout na UART2: último CMD válido há ' + idade + ' ms (CMD=' + u.cmd + ', TEL=' + u.tel + ', CRC=' + u.crc + ').';
    } else if (t.modo === 'LOCAL' && ((u.bytes || 0) > 0 || (u.desc || 0) > 0 || (u.err || 0) > 0)) {
      mu.hidden = false;
      mu.className = 'notice notice-info';
      mu.textContent = 'Ruído na UART (GPIO16): ' + (u.bytes || 0) + ' bytes recebidos, ' +
        (u.desc || 0) + ' descartados, CRC=' + (u.crc || 0) + '.';
    } else {
      mu.hidden = true;
    }

    atualizaLpaTexto();

    // Chips da Topbar & Sidebar
    var chip = $('chip-estado');
    chip.textContent = NOMES_ESTADO[t.estado] || t.estado;
    chip.className = 'chip e-' + t.estado;
    txt('chip-modo', 'Modo ' + t.modo);
    txt('chip-rede', t.rede + ' · ' + t.ip);
    txt('side-meta', 'Modo ' + t.modo + ' · ' + t.rede + ' ' + t.ip);

    var ma = $('msg-aviso');
    ma.hidden = !t.aviso;
    ma.textContent = t.aviso || '';
    atualizaDiagnosticoFalha(t);
    $('msg-sct').hidden = !t.sct_inv;
    $('msg-semmotor').hidden = !t.sem_motor;
    $('msg-gravacao').hidden = !t.grav_pend;

    // Determinismo (Telemetria + Resumo do Painel)
    var ok = det.ok;
    txt('d-jmin', ok ? det.jmin : '—');
    txt('d-jmed', ok ? det.jmed : '—');
    txt('d-jmax', ok ? det.jmax : '—');
    txt('d-atraso', ok ? det.atraso : '—');
    txt('d-wcet', ok ? det.wcet : '—');
    txt('d-perd', ok ? det.perd : '—');
    txt('d-wcet-tot', det.wcet_tot !== undefined ? det.wcet_tot : '—');
    txt('d-perd-tot', det.perd_tot !== undefined ? det.perd_tot : '—');
    txt('d-ciclos', det.ciclos !== undefined ? det.ciclos : '—');
    txt('d-pulados', det.pulados !== undefined ? det.pulados : '—');
    var adcStr = fixed(t.adc_taxa_hz, 1) + ' Hz (N=' + t.adc_n + ')';
    txt('d-adc', adcStr);
    txt('d-disparo', t.disparo || '—');

    txt('sum-jmax', ok ? det.jmax : '—');
    txt('sum-wcet', ok ? det.wcet : '—');
    txt('sum-perd', det.perd_tot !== undefined ? det.perd_tot : '—');
    txt('sum-uart', (u.cmd || 0) + ' / ' + (u.tel || 0));
    txt('sum-adc', adcStr);

    txt('u-cmd', u.cmd || 0); txt('u-perd', u.perd || 0); txt('u-crc', u.crc || 0); txt('u-tipo', u.tipo || 0);
    txt('u-rep', u.rep || 0); txt('u-tel', u.tel || 0); txt('u-resp', u.resp || 0); txt('u-resp-max', u.resp_max || 0);
    txt('u-late', u.resp_late || 0); txt('u-bytes', u.bytes || 0); txt('u-desc', u.desc || 0); txt('u-err', u.err || 0);
    txt('b-dose', b.dose || 0); txt('b-conc', b.conc || 0); txt('b-abort', b.abort || 0); txt('b-rej', b.rej || 0);
    txt('b-neg', b.neg || 0); txt('b-lim', b.lim || 0);

    // Permissões de Comando (Painel + Comando sincronizados)
    var remoto = t.modo === 'REMOTO';
    var operando = t.estado === 'OPERANDO';
    var ligado = t.estado === 'PARTINDO' || t.estado === 'OPERANDO' || t.estado === 'CALIBRACAO';
    var livre = t.estado === 'DESLIGADO' && !t.rele;
    var podeRearmar = t.estado === 'FALHA' || t.estado === 'EMERGENCIA';

    $('aviso-remoto').hidden = !remoto;

    var disLiga = !remoto && (t.estado !== 'DESLIGADO' || t.bloqueio_s > 0);
    var disDesliga = !remoto && !ligado;
    var disOper = !remoto && !operando;
    var disRearma = !remoto && !podeRearmar;

    setDisabled('b-liga', disLiga); setDisabled('q-liga', disLiga);
    setDisabled('b-desliga', disDesliga); setDisabled('q-desliga', disDesliga);
    setDisabled('q-nivel', disOper); setDisabled('b-nivel', disOper);
    setDisabled('q-pulse', disOper); setDisabled('b-pulse', disOper);
    setDisabled('c-rpm-b', disOper); setDisabled('q-rpm-b', disOper);
    setDisabled('b-rearma', disRearma); setDisabled('q-rearma', disRearma);
    setDisabled('c-dose-b', disOper);
    setDisabled('m-local', !livre || !remoto);
    setDisabled('m-remoto', !livre || remoto);

    var posTexto = t.pulse ? 'PULSE' : (t.nivel === NIVEL_RPM_DIRETO ? 'rpm direto' : t.nivel);
    txt('v-niveis', 'Nível atual: ' + posTexto +
      (t.bloqueio_s > 0 ? ' · bloqueado pelo regime' : ''));
    var posSeletor = (t.nivel !== NIVEL_RPM_DIRETO && t.nivel <= 12) ? t.nivel : 0;
    foco($('q-nivel'), posSeletor);
    foco($('b-nivel'), posSeletor);

    // Calibração
    var cal = t.estado === 'CALIBRACAO';
    setDisabled('b-cal-on', !remoto && !operando);
    setDisabled('b-cal-off', !remoto && !cal);
    setDisabled('c-slider', !remoto && !cal);
    setDisabled('c-menos', !remoto && !cal);
    setDisabled('c-mais', !remoto && !cal);
    setDisabled('c-salva1', !remoto && !cal);
    setDisabled('c-salva2', !remoto && !cal);
    setDisabled('c-ponto', !remoto && !cal);
    setDisabled('c-ff-salva', !remoto && !(t.pontos_cal >= 2));
    setDisabled('c-ff-limpa', !remoto && !(t.pontos_cal > 0));
    $('c-slider').max = t.duty_max;
    if (!sliderEditando) $('c-slider').value = t.duty_alvo;

    txt('c-duty-alvo', fixed(t.duty_alvo, 1));
    txt('c-duty', fixed(t.duty, 1));
    txt('c-vcursor', fixed(t.v_cursor, 2));
    txt('c-rpm', Math.round(t.rpm));
    txt('c-rot-ok', t.rot_valida ? 'rotação válida' : 'sem rotação válida');
    txt('c-v1', fixed(t.rpm_v1, 0) + ' (' + fixed(t.duty_v1, 1) + ' %)');
    txt('c-v2', fixed(t.rpm_v2, 0) + ' (' + fixed(t.duty_v2, 1) + ' %)');
    txt('c-v1p', t.v1_prov ? '(PROVISÓRIO)' : '(calibrado)');
    txt('c-v2p', t.v2_prov ? '(PROVISÓRIO)' : '(calibrado)');
    txt('c-ff-n', t.ff_n);
    desenhaPontos(t.pontos || []);

    // Ensaio de degrau
    setDisabled('e-inicia', !remoto && (!operando || t.ensaio === 1 || !t.rot_valida));
    setDisabled('e-baixa', t.ensaio !== 2);
    var barEnsaio = $('bar-ensaio');
    if (barEnsaio) {
      var pctEns = t.ensaio === 2 ? 100 : (t.ensaio === 1 ? Math.min(100, (t.ensaio_n / 500) * 100) : 0);
      barEnsaio.style.width = pctEns.toFixed(0) + '%';
    }
    txt('e-status', t.ensaio === 1 ? 'Gravando: ' + t.ensaio_n + ' / 500 amostras' :
      (t.ensaio === 2 ? 'Concluído: ' + t.ensaio_n + ' amostras prontas.' : 'Parado'));

    setDisabled('sm-on', !remoto && (t.estado !== 'DESLIGADO' || t.sem_motor));
    setDisabled('sm-off', !remoto && (t.estado !== 'DESLIGADO' || !t.sem_motor));

    foco($('p-ppr'), t.ppr);
    foco($('p-dmax'), t.duty_max);
    foco($('p-rmax'), t.rpm_max);
    foco($('p-kp'), t.kp);
    foco($('p-ki'), t.ki);
    foco($('p-imax'), t.i_max);
  }

  function foco(el, valor) {
    if (el && document.activeElement !== el) el.value = valor;
  }

  function desenhaPontos(pontos) {
    var el = $('c-pontos');
    if (!el) return;
    if (!pontos.length) { el.textContent = 'Nenhum ponto registrado.'; return; }
    var s = '<table><tr><th>#</th><th>Duty (%)</th><th>Rotação (rpm)</th></tr>';
    for (var i = 0; i < pontos.length; i++) {
      s += '<tr><td>' + (i + 1) + '</td><td>' + fixed(pontos[i][0], 1) + '</td><td>' + Math.round(pontos[i][1]) + '</td></tr>';
    }
    el.innerHTML = s + '</table>';
  }

  // ---------- LEDs Espelhados ----------
  function atualizaLeds() {
    var ids = ['led-verde', 'led-amarelo', 'led-vermelho'];
    var agora = Date.now();
    for (var i = 0; i < 3; i++) {
      var p = (est && est.leds) ? est.leds[i] : 0;
      var on = false;
      if (p === 1) on = true;
      else if (p >= 2 && LED_MEIO_PERIODO[p]) {
        on = Math.floor(agora / LED_MEIO_PERIODO[p]) % 2 === 0;
        if (LED_FASE_OPOSTA[p]) on = !on;
      }
      var el = $(ids[i]);
      if (el) el.classList.toggle('on', on);
    }
  }
  setInterval(atualizaLeds, 50);

  // ---------- Gráfico Principal (60 s) ----------
  function desenhaGrafico() {
    var c = $('grafico');
    if (!c) return;
    var dpr = window.devicePixelRatio || 1;
    var w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    var g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);

    var corGrid = cssVar('--canvas-grid', '#DCE4EE');
    var corTexto = cssVar('--canvas-text', '#475569');
    var corAlvo = cssVar('--eco', '#00A86B');
    var corRpm = cssVar('--cool', '#00A3E0');
    var corDuty = cssVar('--warm', '#E05A47');

    var ml = 48, mr = 42, mt = 10, mb = 24;
    var pw = w - ml - mr, ph = h - mt - mb;
    var agora = Date.now();

    var rpmMax = 1000;
    for (var i = 0; i < serie.length; i++) {
      if (serie[i].rpm > rpmMax) rpmMax = serie[i].rpm;
      if (serie[i].alvo > rpmMax) rpmMax = serie[i].alvo;
    }
    rpmMax = Math.ceil(rpmMax / 1000) * 1000;
    var dutyMax = 100;

    g.font = '11px Inter, system-ui, sans-serif';
    g.lineWidth = 1;
    for (var k = 0; k <= 4; k++) {
      var y = mt + ph - ph * k / 4;
      g.strokeStyle = corGrid;
      g.beginPath(); g.moveTo(ml, y); g.lineTo(ml + pw, y); g.stroke();
      g.fillStyle = corRpm; g.textAlign = 'right';
      g.fillText(Math.round(rpmMax * k / 4), ml - 6, y + 4);
      g.fillStyle = corDuty; g.textAlign = 'left';
      g.fillText(Math.round(dutyMax * k / 4) + '%', ml + pw + 6, y + 4);
    }
    g.fillStyle = corTexto; g.textAlign = 'center';
    for (var s = 0; s <= 60; s += 10) {
      var x = ml + pw - pw * s / JANELA_S;
      g.fillText(s === 0 ? 'agora' : '-' + s + 's', x, h - 6);
    }

    function linha(campo, max, cor, tracejada) {
      g.strokeStyle = cor; g.lineWidth = 2.2; g.beginPath();
      g.setLineDash(tracejada ? [6, 4] : []);
      var ini = false;
      for (var j = 0; j < serie.length; j++) {
        var px = ml + pw - pw * (agora - serie[j].t) / (JANELA_S * 1000);
        var py = mt + ph - ph * Math.min(serie[j][campo], max) / max;
        if (!ini) { g.moveTo(px, py); ini = true; } else g.lineTo(px, py);
      }
      g.stroke();
      g.setLineDash([]);
    }
    linha('alvo', rpmMax, corAlvo, true);
    linha('rpm', rpmMax, corRpm, false);
    linha('duty', dutyMax, corDuty, false);
  }
  setInterval(desenhaGrafico, 250);
  window.addEventListener('resize', desenhaGrafico);

  // ---------- Gráficos Multicanal (Telemetria) ----------
  var TRACO = { real: [], sim: [8, 4], est: [2, 3] };
  var NOME_ORIGEM = { real: 'REAL', sim: 'SIMULADO', est: 'ESTIMADO' };
  function origemLpa() { return (est && est.i_sim) ? 'sim' : 'real'; }

  var CANAIS_PI_RPM = [
    { k: 'alvo', nome: 'rpm alvo', cor: '#00A86B', origem: 'real', eixo: 'L' },
    { k: 'rpm', nome: 'rpm medida', cor: '#00A3E0', origem: 'real', eixo: 'L' },
    { k: 'erro', nome: 'erro (alvo − medido)', cor: '#D9383A', origem: 'est', eixo: 'R' }
  ];
  var CANAIS_PI_DUTY = [
    { k: 'duty_alvo', nome: 'duty alvo (%)', cor: '#D97706', origem: 'real', eixo: 'L' },
    { k: 'duty', nome: 'duty aplicado (%)', cor: '#E05A47', origem: 'real', eixo: 'L' },
    { k: 'integral', nome: 'integral do PI (%)', cor: '#7C3AED', origem: 'est', eixo: 'L' },
    { k: 'sat', nome: 'PI saturado', cor: '#D9383A', origem: 'real', faixa: true }
  ];
  var CANAIS_LPA = [
    { k: 'mu_p', nome: 'μP', cor: '#E05A47', origem: origemLpa, eixo: 'L' },
    { k: 'lam_p', nome: 'λP', cor: '#D97706', origem: origemLpa, eixo: 'L' },
    { k: 'mu_q', nome: 'μQ', cor: '#00A3E0', origem: origemLpa, eixo: 'L' },
    { k: 'lam_q', nome: 'λQ', cor: '#00A86B', origem: origemLpa, eixo: 'L' },
    { k: 'lpa_estado', nome: 'estado LPA (0–7)', cor: '#64748B', origem: origemLpa, eixo: 'R', passo: true }
  ];
  var CANAIS_DAQ = [
    { k: 'pwm_banco', nome: 'PWM GPIO5 (0–100 %)', cor: '#D97706', origem: 'real', eixo: 'N', max: 100 },
    { k: 'cursor_banco', nome: 'cursor GPIO4 (0–3,3 V)', cor: '#E05A47', origem: 'real', eixo: 'N', max: 3.3 },
    { k: 'cursor_est', nome: 'cursor DevKit (0–5 V)', cor: '#E05A47', origem: 'est', eixo: 'N', max: 5 },
    { k: 'op_hz', nome: 'OP gerado (0–100 Hz)', cor: '#7C3AED', origem: 'sim', eixo: 'N', max: 100 },
    { k: 'hz', nome: 'freq. DevKit (0–100 Hz)', cor: '#00A86B', origem: 'real', eixo: 'N', max: 100 },
    { k: 'v_rede_sim', nome: 'rede eq. (0–150 V)', cor: '#D9383A', origem: 'sim', eixo: 'N', max: 150 },
    { k: 'v_rede_est', nome: 'rede eq. (0–150 V)', cor: '#D9383A', origem: 'est', eixo: 'N', max: 150 },
    { k: 'v_motor_sim', nome: 'motor eq. (0–50 V)', cor: '#00A3E0', origem: 'sim', eixo: 'N', max: 50 },
    { k: 'v_motor_est', nome: 'motor eq. (0–50 V)', cor: '#00A3E0', origem: 'est', eixo: 'N', max: 50 }
  ];

  function origemDe(ch) { return typeof ch.origem === 'function' ? ch.origem() : ch.origem; }

  function legenda(id, canais) {
    var el = $(id);
    if (!el) return;
    var h = canais.map(function (ch) {
      var o = origemDe(ch);
      var estilo = o === 'real' ? 'solid' : (o === 'sim' ? 'dashed' : 'dotted');
      return '<span><i style="border-color:' + ch.cor + ';border-top-style:' + estilo + '"></i>' + ch.nome +
        ' <b class="tag tag-' + o + '">' + NOME_ORIGEM[o] + '</b></span>';
    }).join('');
    if (el.getAttribute('data-h') !== h) { el.innerHTML = h; el.setAttribute('data-h', h); }
  }

  function escalaAuto(canais, eixo, fixo) {
    if (fixo) return fixo;
    var lo = 0, hi = -Infinity;
    canais.forEach(function (ch) {
      if (ch.eixo !== eixo) return;
      serie.forEach(function (p) {
        var v = p[ch.k];
        if (typeof v !== 'number' || !isFinite(v)) return;
        if (v > hi) hi = v;
        if (v < lo) lo = v;
      });
    });
    if (hi === -Infinity) hi = 1;
    if (hi - lo < 1e-6) hi = lo + 1;
    var span = hi - lo, p = Math.pow(10, Math.floor(Math.log10(span)));
    var passo = span / p < 2 ? p / 4 : (span / p < 5 ? p / 2 : p);
    return [Math.floor(lo / passo) * passo, Math.ceil(hi / passo) * passo];
  }

  function rotulo(v) {
    var a = Math.abs(v);
    return a >= 100 ? String(Math.round(v)) : (a >= 10 ? v.toFixed(0) : v.toFixed(2).replace(/\.?0+$/, ''));
  }

  function desenhaGraf(id, canais, op) {
    var c = $(id);
    if (!c) return;
    var dpr = window.devicePixelRatio || 1;
    var w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    var g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    op = op || {};

    var corGrid = cssVar('--canvas-grid', '#DCE4EE');
    var corTexto = cssVar('--canvas-text', '#475569');
    var ml = 48, mr = 46, mt = 10, mb = 24, pw = w - ml - mr, ph = h - mt - mb;
    var agora = Date.now();
    var temN = canais.some(function (ch) { return ch.eixo === 'N'; });
    var eL = escalaAuto(canais, 'L', op.fixoL), eR = escalaAuto(canais, 'R', op.fixoR);
    var temR = canais.some(function (ch) { return ch.eixo === 'R'; });

    g.font = '11px Inter, system-ui, sans-serif';
    g.lineWidth = 1;
    for (var k = 0; k <= 4; k++) {
      var y = mt + ph - ph * k / 4;
      g.strokeStyle = corGrid;
      g.beginPath(); g.moveTo(ml, y); g.lineTo(ml + pw, y); g.stroke();
      g.fillStyle = corTexto; g.textAlign = 'right';
      g.fillText(temN ? (k * 25) + '%' : rotulo(eL[0] + (eL[1] - eL[0]) * k / 4), ml - 6, y + 4);
      if (temR) { g.textAlign = 'left'; g.fillText(rotulo(eR[0] + (eR[1] - eR[0]) * k / 4), ml + pw + 6, y + 4); }
    }
    g.fillStyle = corTexto; g.textAlign = 'center';
    for (var s = 0; s <= 60; s += 10) {
      g.fillText(s === 0 ? 'agora' : '-' + s + 's', ml + pw - pw * s / JANELA_S, h - 6);
    }

    function px(t) { return ml + pw - pw * (agora - t) / (JANELA_S * 1000); }

    canais.forEach(function (ch) {
      if (!ch.faixa) return;
      g.fillStyle = 'rgba(217, 56, 58, 0.2)';
      for (var j = 0; j < serie.length; j++) {
        if (!(serie[j][ch.k] > 0)) continue;
        var x0 = px(serie[j].t), x1 = j + 1 < serie.length ? px(serie[j + 1].t) : ml + pw;
        g.fillRect(x0, mt, Math.max(1, x1 - x0), ph);
      }
    });

    (op.eventos || []).forEach(function (ev) {
      if (agora - ev.t > JANELA_S * 1000) return;
      g.strokeStyle = COR_LPA[ev.classe] || '#64748B';
      g.lineWidth = 2; g.setLineDash([]);
      var x = px(ev.t);
      g.beginPath(); g.moveTo(x, mt); g.lineTo(x, mt + ph); g.stroke();
    });

    canais.forEach(function (ch) {
      if (ch.faixa) return;
      var lo = ch.eixo === 'N' ? 0 : (ch.eixo === 'R' ? eR[0] : eL[0]);
      var hi = ch.eixo === 'N' ? ch.max : (ch.eixo === 'R' ? eR[1] : eL[1]);
      g.strokeStyle = ch.cor; g.lineWidth = 2;
      g.setLineDash(TRACO[origemDe(ch)]);
      g.beginPath();
      var ini = false, yAnt = 0;
      for (var j = 0; j < serie.length; j++) {
        var v = serie[j][ch.k];
        if (typeof v !== 'number' || !isFinite(v)) { ini = false; continue; }
        var f = Math.max(0, Math.min(1, (v - lo) / (hi - lo)));
        var yy = mt + ph - ph * f, xx = px(serie[j].t);
        if (!ini) { g.moveTo(xx, yy); ini = true; }
        else { if (ch.passo) g.lineTo(xx, yAnt); g.lineTo(xx, yy); }
        yAnt = yy;
      }
      g.stroke();
      g.setLineDash([]);
    });
  }

  // ---------- Eventos LPA ----------
  var eventosLpa = [];
  var ultimoEstadoLpa = null;

  function registraEventoLpa(lp, agora) {
    if (!lp) return;
    var e = lp.estado_id;
    if (e === ultimoEstadoLpa) return;
    var primeiro = ultimoEstadoLpa === null;
    ultimoEstadoLpa = e;
    var classe = CLASSE_LPA[e];
    if (!classe && primeiro) return;
    eventosLpa.push({ t: agora, estado: NOMES_LPA[e] || '?', classe: classe || 'normal' });
    if (eventosLpa.length > 60) eventosLpa.shift();
    var el = $('lpa-eventos');
    if (el) {
      el.innerHTML = eventosLpa.slice().reverse().slice(0, 12).map(function (x) {
        var cor = COR_LPA[x.classe] || '#00A86B';
        return '<div><b style="color:' + cor + '">' + (x.classe === 'normal' ? 'normalizou' : x.classe) + '</b> · ' +
          x.estado + ' · ' + horaCurta(x.t) + '</div>';
      }).join('');
    }
  }

  function atualizaLpaTexto() {
    var el = $('lpa-estado'), dq = $('daq-fonte');
    if (!el || !est) return;
    var lp = est.lpa;
    if (lp && lp.idade_ms < DADO_FRESCO_MS * 3) {
      el.textContent = 'Estado LPA: ' + lp.estado + ' · μP=' + (lp.mu_p === undefined ? '—' : fixed(lp.mu_p, 2)) +
        ' λP=' + (lp.lam_p === undefined ? '—' : fixed(lp.lam_p, 2)) + ' μQ=' + (lp.mu_q === undefined ? '—' : fixed(lp.mu_q, 2)) +
        ' λQ=' + (lp.lam_q === undefined ? '—' : fixed(lp.lam_q, 2)) +
        (lp.temp === undefined ? ' · sem temperatura (MLX ausente no banco)' : ' · T=' + fixed(lp.temp, 1) + ' °C') +
        (est.i_sim ? ' · λ com corrente SIMULADA' : '');
    } else {
      el.textContent = 'Sem dados do supervisor. Rode tools/ponte_banco.py com o supervisor (COM14) ligado.';
    }
    var d = est.daq;
    if (dq) {
      dq.textContent = (d && d.idade_ms < DADO_FRESCO_MS)
        ? 'DAQ do banco recebido: entrada ' + d.entrada + ', falha simulada ' + d.falha + ', energizada ' + (d.energ ? 'sim' : 'não') +
          '. Tensões equivalentes são SIMULADAS (3,3 V = 127 V didático).'
        : 'Sem DAQ do banco. Rode tools/ponte_banco.py; enquanto isso as tensões equivalentes são ESTIMADAS a partir do DevKit.';
    }
  }

  function desenhaTudoMulti() {
    if (!CANAIS_PI_RPM || !CANAIS_PI_DUTY || !CANAIS_LPA || !CANAIS_DAQ) return;
    legenda('leg-pi', CANAIS_PI_RPM.concat(CANAIS_PI_DUTY));
    legenda('leg-lpa', CANAIS_LPA);
    legenda('leg-daq', CANAIS_DAQ);
    desenhaGraf('g-pi-rpm', CANAIS_PI_RPM);
    desenhaGraf('g-pi-duty', CANAIS_PI_DUTY);
    desenhaGraf('g-lpa', CANAIS_LPA, { fixoL: [0, 1], fixoR: [0, 7], eventos: eventosLpa });
    desenhaGraf('g-daq', CANAIS_DAQ);
  }
  setInterval(desenhaTudoMulti, 250);
  window.addEventListener('resize', desenhaTudoMulti);

  // ---------- Navegação Sincronizada (Sidebar + Bottom Bar + Links) ----------
  function irParaTela(alvo) {
    Array.prototype.forEach.call(document.querySelectorAll('.aba'), function (b) {
      var ativo = b.dataset.tela === alvo;
      b.classList.toggle('ativa', ativo);
      b.setAttribute('aria-selected', ativo ? 'true' : 'false');
    });
    Array.prototype.forEach.call(document.querySelectorAll('.tela'), function (t) {
      t.classList.toggle('ativa', t.id === 'tela-' + alvo);
    });
    var meta = TITULOS_TELA[alvo] || TITULOS_TELA.painel;
    txt('page-title-desk', meta[0]);
    txt('page-subtitle-desk', meta[1]);
    desenhaGrafico();
    desenhaTudoMulti();
  }

  Array.prototype.forEach.call(document.querySelectorAll('.aba'), function (b) {
    b.addEventListener('click', function () { irParaTela(b.dataset.tela); });
  });

  Array.prototype.forEach.call(document.querySelectorAll('[data-jump]'), function (b) {
    b.addEventListener('click', function () { irParaTela(b.getAttribute('data-jump')); });
  });

  // Botões Incrementais (+/-) para Setpoints e Dose
  Array.prototype.forEach.call(document.querySelectorAll('[data-step-target]'), function (btn) {
    btn.addEventListener('click', function () {
      var inp = $(btn.getAttribute('data-step-target'));
      if (!inp) return;
      var delta = parseFloat(btn.getAttribute('data-step')) || 0;
      var min = inp.min !== '' ? parseFloat(inp.min) : -Infinity;
      var max = inp.max !== '' ? parseFloat(inp.max) : Infinity;
      var atual = parseFloat(inp.value);
      if (isNaN(atual)) atual = 0;
      var novo = Math.min(max, Math.max(min, atual + delta));
      inp.value = novo;
      // Mantém sincronizados os dois campos de RPM alvo (Painel e Comando)
      if (inp.id === 'q-rpm-alvo' && $('c-rpm-alvo')) $('c-rpm-alvo').value = novo;
      if (inp.id === 'c-rpm-alvo' && $('q-rpm-alvo')) $('q-rpm-alvo').value = novo;
    });
  });

  // ---------- Handlers de Ação ----------
  function numero(id) {
    var v = parseFloat($(id).value);
    if (isNaN(v)) { toast('Informe um valor numérico válido'); return null; }
    return v;
  }
  function aplica(idCampo, cmd, btn) {
    var v = numero(idCampo);
    if (v === null) return;
    enviar(cmd, v, btn);
    $(idCampo).blur();
  }

  // Tema e Guia de Conexão
  $('btn-tema-side').onclick = alternarTema;
  $('btn-tema-top').onclick = alternarTema;
  $('btn-tema-cfg').onclick = alternarTema;
  $('btn-guia-side').onclick = function () { abrirModal('modal-reconexao'); };
  $('btn-abrir-guia').onclick = function () { abrirModal('modal-reconexao'); };
  $('diag-btn-guia').onclick = function () { abrirModal('modal-reconexao'); };
  $('btn-reconectar').onclick = function () { conectar(true); toast('Tentando reconectar à bancada...'); };
  $('modal-btn-reconectar').onclick = function () { fecharModal('modal-reconexao'); conectar(true); toast('Tentando reconectar à bancada...'); };

  // Emergência (NUNCA bloqueada)
  $('btn-emerg-top').onclick = function () { enviar('emerg'); };
  $('q-emerg').onclick = function () { enviar('emerg'); };
  $('b-emerg').onclick = function () { enviar('emerg'); };

  // Controles Rápidos (Painel) & Comando
  $('q-liga').onclick = function () { enviar('liga', undefined, this); };
  $('b-liga').onclick = function () { enviar('liga', undefined, this); };
  $('q-desliga').onclick = function () { enviar('desliga', undefined, this); };
  $('b-desliga').onclick = function () { enviar('desliga', undefined, this); };
  // Seletor de 12 velocidades (posições 0 a 12) + botão PULSE momentâneo.
  // O Pulse vale só enquanto pressionado: o painel renova a cada 200 ms e,
  // ao soltar, envia pulse=0 (o nó também derruba sozinho sem renovação).
  function montaNiveis(sel) {
    if (!sel) return;
    sel.innerHTML = '';
    for (var v = 0; v <= 12; v++) {
      var o = document.createElement('option');
      o.value = v;
      o.textContent = v === 0 ? '0 (parado)'
        : (v === 12 ? '12 · 6600 rpm (máx)' : 'Vel. ' + v + ' · ' + Math.round(6600 * v / 12) + ' rpm');
      sel.appendChild(o);
    }
    sel.onchange = function () { enviar('nivel', parseInt(this.value, 10), this); };
  }
  montaNiveis($('q-nivel'));
  montaNiveis($('b-nivel'));

  var renovaPulse = null;
  function pulseInicia(btn) {
    if (renovaPulse) return;
    enviar('pulse', 1, btn);
    renovaPulse = setInterval(function () { enviar('pulse', 1, btn); }, 200);
  }
  function pulseTermina(btn) {
    if (!renovaPulse) return;
    clearInterval(renovaPulse);
    renovaPulse = null;
    enviar('pulse', 0, btn || undefined);
  }
  ['q-pulse', 'b-pulse'].forEach(function (id) {
    var b = $(id);
    if (!b) return;
    b.addEventListener('pointerdown', function (e) { e.preventDefault(); pulseInicia(b); });
    b.addEventListener('pointerup', function () { pulseTermina(b); });
    b.addEventListener('pointerleave', function () { pulseTermina(b); });
    b.addEventListener('pointercancel', function () { pulseTermina(b); });
    b.addEventListener('contextmenu', function (e) { e.preventDefault(); });
  });
  window.addEventListener('blur', function () { pulseTermina(); });
  $('q-rearma').onclick = function () { enviar('rearma', undefined, this); };
  $('b-rearma').onclick = function () { enviar('rearma', undefined, this); };
  $('diag-btn-rearma').onclick = function () { enviar('rearma', undefined, this); };
  $('q-rpm-b').onclick = function () { aplica('q-rpm-alvo', 'rpm', this); };
  $('c-rpm-b').onclick = function () { aplica('c-rpm-alvo', 'rpm', this); };
  $('c-dose-b').onclick = function () { aplica('c-dose', 'dose', this); };

  $('m-local').onclick = function () { enviar('modo', 0, this); };
  $('m-remoto').onclick = function () {
    var btn = this;
    confirmarAcao('Ativar modo REMOTO', 'Transferir o comando do motor para o supervisor ESP32-S3 via UART2?', function () {
      enviar('modo', 1, btn);
    });
  };

  // Calibração
  function dutyAlvo() { return est ? est.duty_alvo : 0; }
  function envDuty(v) {
    var max = est ? est.duty_max : 60;
    v = Math.min(Math.max(Math.round(v / PASSO_DUTY) * PASSO_DUTY, 0), max);
    enviar('duty', v);
  }

  $('b-cal-on').onclick = function () { enviar('cal', 1, this); };
  $('b-cal-off').onclick = function () { enviar('cal', 0, this); };
  $('c-menos').onclick = function () { envDuty(dutyAlvo() - PASSO_DUTY); };
  $('c-mais').onclick = function () { envDuty(dutyAlvo() + PASSO_DUTY); };
  $('c-salva1').onclick = function () {
    var btn = this;
    confirmarAcao('Salvar VEL 1', 'Salvar ' + fixed(dutyAlvo(), 1) + ' % e a rotação atual como VEL 1?', function () {
      enviar('salva_v1', undefined, btn);
    });
  };
  $('c-salva2').onclick = function () {
    var btn = this;
    confirmarAcao('Salvar VEL 2', 'Salvar ' + fixed(dutyAlvo(), 1) + ' % e a rotação atual como VEL 2?', function () {
      enviar('salva_v2', undefined, btn);
    });
  };
  $('c-ponto').onclick = function () { enviar('ponto', undefined, this); };
  $('c-ff-salva').onclick = function () {
    var btn = this;
    confirmarAcao('Salvar tabela ff()', 'Gerar e salvar a tabela de feedforward ff() com os pontos registrados?', function () {
      enviar('ff_salva', undefined, btn);
    });
  };
  $('c-ff-limpa').onclick = function () { enviar('ff_limpa', undefined, this); };
  $('sm-on').onclick = function () {
    var btn = this;
    confirmarAcao('Ativar teste sem motor', 'Desativar a proteção “sem rotação”? Confirme que os contatos do relé K1 estão sem carga.', function () {
      enviar('sem_motor', 1, btn);
    });
  };
  $('sm-off').onclick = function () { enviar('sem_motor', 0, this); };

  var sl = $('c-slider');
  sl.addEventListener('input', function () {
    sliderEditando = true;
    txt('c-duty-alvo', fixed(parseFloat(sl.value), 1));
    var agora = Date.now();
    if (agora - ultimoEnvioSlider > 150) { ultimoEnvioSlider = agora; envDuty(parseFloat(sl.value)); }
  });
  sl.addEventListener('change', function () { envDuty(parseFloat(sl.value)); sliderEditando = false; });

  $('e-inicia').onclick = function () {
    var v = numero('e-rpm');
    if (v !== null) enviar('degrau', v, this);
  };
  $('e-baixa').onclick = function () { baixar('/api/degrau.csv', 'ekm30_degrau_' + carimbo() + '.csv'); };

  $('p-ppr-b').onclick = function () { aplica('p-ppr', 'ppr', this); };
  $('p-dmax-b').onclick = function () { aplica('p-dmax', 'duty_max', this); };
  $('p-rmax-b').onclick = function () { aplica('p-rmax', 'rpm_max', this); };
  $('p-kp-b').onclick = function () { aplica('p-kp', 'kp', this); };
  $('p-ki-b').onclick = function () { aplica('p-ki', 'ki', this); };
  $('p-imax-b').onclick = function () { aplica('p-imax', 'i_max', this); };

  // Determinismo & CSV
  $('d-zera').onclick = function () {
    var btn = this;
    confirmarAcao('Zerar estatísticas', 'Deseja zerar os contadores acumulados de determinismo?', function () {
      enviar('stats_zera', undefined, btn);
    });
  };
  $('d-hist').onclick = function () { baixar('/api/hist', 'ekm30_histograma_jitter_' + carimbo() + '.csv'); };

  $('r-exporta').onclick = function () {
    if (!registro.length) { toast('Registro vazio'); return; }
    var cab = 'data_hora,ms_bancada,estado,modo,falhas,rele,nivel,rpm_alvo,rpm,duty_pct,v_cursor_V,i_rms_A,hz,periodo_us,ppr,kp,ki';
    var corpo = registro.map(function (l) { return l.join(','); }).join('\n');
    salvaBlob(new Blob([cab + '\n' + corpo + '\n'], { type: 'text/csv;charset=utf-8' }), 'ekm30_painel_' + carimbo() + '.csv');
  };
  $('r-limpa').onclick = function () { registro = []; txt('r-n', 0); toast('Registro do painel limpo'); };

  // Rede Wi-Fi local
  $('w-salva').onclick = function () {
    var ssid = $('w-ssid').value, pass = $('w-pass').value;
    confirmarAcao(
      ssid ? 'Salvar rede Wi-Fi' : 'Restaurar ponto de acesso',
      ssid ? 'Salvar a rede "' + ssid + '" e reiniciar o ESP32?' : 'Apagar a rede salva e voltar ao AP EKM30-Bancada?',
      function () {
        if (modoDemo) { toast('Modo demonstração: configuração Wi-Fi simulada.'); return; }
        fetch('/api/wifi', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ ssid: ssid, pass: pass })
        })
          .then(function (r) { return r.json(); })
          .then(function (j) { toast(j.ok ? 'Salvo. Reiniciando ESP32...' : 'Recusado: ' + j.msg); })
          .catch(function () { toast('Falha ao enviar configuração Wi-Fi'); });
      }
    );
  };

  // ---------- Simulador Opcional de Pré-Visualização (?demo=1) ----------
  var demo = null;
  function demoAplicarCmd(cmd, valor) {
    if (!demo) return;
    if (cmd === 'emerg') { demo.estado = 'EMERGENCIA'; demo.rele = false; demo.rpm_alvo = 0; demo.duty_alvo = 0; demo.causa = ''; }
    else if (cmd === 'rearma') { demo.estado = 'DESLIGADO'; demo.causa = ''; }
    else if (cmd === 'liga') { demo.estado = 'OPERANDO'; demo.rele = true; demo.rpm_alvo = 550; demo.nivel = 1; }
    else if (cmd === 'desliga') { demo.estado = 'DESLIGADO'; demo.rele = false; demo.rpm_alvo = 0; demo.nivel = 0; demo.pulse = false; }
    else if (cmd === 'nivel') { demo.nivel = valor; demo.pulse = false; demo.rpm_alvo = 6600 * valor / 12; }
    else if (cmd === 'pulse') { demo.pulse = !!valor; demo.pulse_ate = Date.now() + 1000; demo.nivel = valor ? 13 : 0; demo.rpm_alvo = valor ? 6600 : 0; }
    else if (cmd === 'rpm') { demo.nivel = 255; demo.rpm_alvo = valor; }
    else if (cmd === 'cal') { demo.estado = valor ? 'CALIBRACAO' : 'OPERANDO'; }
    else if (cmd === 'duty') { demo.duty_alvo = valor; }
    else if (cmd === 'dose') { demo.bomba.on = true; demo.bomba.dose++; demo.bomba.ms += valor; setTimeout(function () { demo.bomba.on = false; demo.bomba.conc++; }, Math.min(valor, 1200)); }
    toast('Comando "' + cmd + '" aplicado (Demo)');
  }

  function iniciarDemo() {
    demo = {
      t: 0, estado: 'OPERANDO', estado_id: 2, falhas: 0, causa: '', aviso: '', emerg: false, sem_motor: false,
      modo: 'LOCAL', rele: true, malha: true, nivel: 1, pulse: false, rpm_alvo: 550, rpm: 540, rot_valida: true,
      hz: 24.8, periodo_us: 40320, bordas_s: 25, duty: 22.4, duty_alvo: 22.6, v_cursor: 1.10, integral: 2.3,
      i_rms: 1.42, i_valida: true, i_sim: false, pi_sat: false, ff: 20.1, dc_v: 1.65, sct_inv: false,
      adc_taxa_hz: 1971.4, adc_n: 197, t_ligado_s: 138, bloqueio_s: 0, leds: [2, 0, 0],
      ppr: 1, duty_max: 100, rpm_max: 7000, i_max: 6.5, kp: 0.005, ki: 0.01,
      duty_v1: 20, duty_v2: 35, rpm_v1: 1500, rpm_v2: 3000, v1_prov: false, v2_prov: true,
      ff_n: 6, grav_pend: false, pontos_cal: 0, ensaio: 0, ensaio_n: 0, pontos: [],
      det: { ok: true, jmin: -4, jmed: 0, jmax: 5, wcet: 512, atraso: 11, perd: 0, ciclos: 14280, perd_tot: 0, wcet_tot: 528, pulados: 0 },
      uart: { cmd: 420, crc: 0, tipo: 0, rep: 0, perd: 0, tel: 420, resp: 310, resp_max: 680, resp_late: 0, bytes: 6720, desc: 0, err: 0, idade_ms: 42, timeout_ms: 150 },
      bomba: { on: false, ms: 1500, dose: 3, conc: 3, abort: 0, rej: 0, neg: 0, lim: 0 },
      disparo: 'TIMER_HW', rede: 'AP', ip: '192.168.4.1',
      lpa: { idade_ms: 100, mu_p: 0.22, lam_p: 0.14, mu_q: 0.18, lam_q: 0.10, temp: 34.2, estado: 'NIVEL0', estado_id: 0, dev_ok: true }
    };
    setInterval(function () {
      demo.t += 250;
      if (demo.estado === 'OPERANDO') {
        if (demo.pulse && Date.now() > demo.pulse_ate) { demo.pulse = false; demo.nivel = 0; demo.rpm_alvo = 0; }  // Pulse cai sozinho (demo)
        demo.t_ligado_s += 0.25;
        demo.rpm += (demo.rpm_alvo - demo.rpm) * 0.22 + (Math.random() - 0.5) * 14;
        demo.duty_alvo = Math.min(100, Math.max(0, demo.rpm_alvo / 66));
        demo.duty += (demo.duty_alvo - demo.duty) * 0.3;
        demo.leds = [2, 0, 0];
      } else if (demo.estado === 'DESLIGADO') {
        demo.rpm = Math.max(0, demo.rpm * 0.6);
        demo.duty = 0; demo.duty_alvo = 0; demo.leds = [1, 0, 0];
      } else if (demo.estado === 'EMERGENCIA') {
        demo.rpm = Math.max(0, demo.rpm * 0.5);
        demo.duty = 0; demo.duty_alvo = 0; demo.leds = [0, 0, 4];
      }
      demo.hz = demo.rpm / 60;
      demo.periodo_us = demo.hz > 0.5 ? 1e6 / demo.hz : 0;
      demo.bordas_s = Math.round(demo.hz);
      demo.v_cursor = demo.duty * 0.049;
      demo.i_rms = demo.rele ? 0.55 + demo.duty * 0.04 : 0.02;
      demo.det.ciclos += 12;
      recebeTelemetria(JSON.parse(JSON.stringify(demo)));
    }, 250);
  }

  atualizaConexao();
  if (modoDemo) iniciarDemo();
  else conectar();
  desenhaGrafico();
})();
