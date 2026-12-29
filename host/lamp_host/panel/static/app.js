/* S04 面板前端：原生 JS，无外部依赖，断线自动降级为轮询 */
(() => {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
  // 服务端在首页里注入本次会话的随机 token。fetch 用请求头，
  // <img> 和 WebSocket 没法自定义头，所以走 ?token= 查询参数。
  const TOKEN = $('panel-token') ? $('panel-token').content : '';
  const withToken = (url) => {
    const u = new URL(url, location.href);
    u.searchParams.set('token', TOKEN);
    return u.pathname + u.search;
  };
  const MAX_LOGS = 800;
  const MAX_LOG_DOM = 400;

  const app = {
    state: null,
    ws: null,
    wsOk: false,
    wsRetry: 0,
    wsPing: 0,
    lastSeq: 0,
    logs: [],
    logPaused: false,
    logSearchTimer: 0,
    paused: false,
    chatBusy: false,
    lastUser: null,
    lastAssistantSeq: 0,
    poseDirty: false,
    jointDirty: false,
    radialBusy: false,
    failCount: 0,
    activeTab: 'control',
    streamAt: 0,
    listening: false,
  };

  // ------------------------------------------------------------ 基础
  function esc(v) {
    return String(v == null ? '' : v)
      .replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;').replace(/'/g, '&#39;');
  }
  function num(v, d = 1) {
    const n = Number(v);
    return Number.isFinite(n) ? n.toFixed(d) : '—';
  }
  function clamp(v, lo, hi) { return Math.min(hi, Math.max(lo, v)); }
  function nowTime(ts) {
    const d = ts ? new Date(ts * 1000) : new Date();
    const p = (n, l = 2) => String(n).padStart(l, '0');
    return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}.${p(d.getMilliseconds(), 3)}`;
  }
  function toast(msg, type = 'info', ms = 3200) {
    const box = $('toasts');
    const el = document.createElement('div');
    el.className = `toast ${type}`;
    el.textContent = String(msg);
    box.appendChild(el);
    setTimeout(() => { el.style.opacity = '0'; el.style.transform = 'translateY(6px)'; }, ms - 220);
    setTimeout(() => el.remove(), ms);
  }
  function setBadge(id, cls, text) {
    const b = $(id);
    if (!b) return;
    b.className = 'badge' + (cls ? ' ' + cls : '');
    const span = b.querySelector('span');
    if (span) span.textContent = text;
  }
  async function api(path, opts = {}) {
    const { method = 'GET', body, timeout = 12000 } = opts;
    const ctrl = new AbortController();
    const timer = setTimeout(() => ctrl.abort(), timeout);
    try {
      const init = { method, signal: ctrl.signal, cache: 'no-store' };
      const headers = { 'X-Panel-Token': TOKEN };
      if (body !== undefined) {
        headers['Content-Type'] = 'application/json';
        init.body = JSON.stringify(body);
      }
      init.headers = headers;
      const res = await fetch(path, init);
      const text = await res.text();
      let data = null;
      try { data = text ? JSON.parse(text) : null; } catch (_) { data = text; }
      if (!res.ok) {
        let msg = data && data.detail !== undefined ? data.detail : data;
        if (Array.isArray(msg)) msg = msg.map((x) => x.msg || JSON.stringify(x)).join('；');
        throw new Error(msg || `HTTP ${res.status}`);
      }
      return data;
    } catch (err) {
      if (err && err.name === 'AbortError') throw new Error('请求超时（设备可能离线）');
      throw err;
    } finally {
      clearTimeout(timer);
    }
  }

  // ------------------------------------------------------------ 状态渲染
  function applyState(s) {
    const archive=s?.panel;
    $('log-archive').textContent=archive?.log_error?'自动保存失败，请检查日志目录':
      archive?.log_file?'自动保存中 · '+archive.log_file:'未开启自动保存';
    if (!s) return;
    app.state = s;
    const active = !!s.voice?.running;
    $('always').textContent = active ? '● 持续聆听中 · 关闭' : '开启持续聆听';
    $('always').classList.toggle('on',active);
    $('always').setAttribute('aria-pressed',String(active));
    $('always').disabled = !s.voice?.enabled || app.listening;
    if(!app.listening) $('btn-mic').disabled = active || !s.voice?.enabled;
    const h = s.perception || {};
    $('reminders').textContent=s.reminder_paused?'恢复主动提醒':s.reminders?'关闭主动提醒':'开启主动提醒';
    $('senses').textContent=[({present:'检测到人',absent:'未检测到人',unknown:'视觉未接入'}[h.presence]||'等待视觉')
      +(h.calibrating?' · 坐姿标定中':h.calibrated?.length?' · 已标定':' · 默认基准'),
      ...Object.values(h.behaviors||{}).map(v=>v.label+'   '+(v.active==null?'无法判断':v.active?v.seconds+' / '+v.threshold+' 秒':'未触发'))].join('\n');
    app.failCount = 0;
    renderTracking(s.tracking || {});
    renderBadges(s);
    renderReadouts(s);
    renderVideo(s);
    renderControl(s);
    renderStateTab(s);
    renderChatStatus(s);
  }

  function renderTracking(follow) {
    $('tracking-box').hidden = !follow.active;
    renderRadial(follow);
    if (!follow.active) return;
    const focus = follow.auto_focus ? '自动聚光 ' + (follow.focus ?? '待确认') : '手动聚光';
    const [dx, dy] = follow.offset_cm || [0, 0];
    const shift = [dx && (dx < 0 ? '后' : '前') + Math.abs(dx),
                   dy && (dy < 0 ? '右' : '左') + Math.abs(dy)].filter(Boolean).join(' / ');
    const status = $('tracking-status');
    status.textContent = [follow.name, follow.state, focus, shift && '偏移 ' + shift + ' cm'].filter(Boolean).join(' · ');
    const details = $('tracking-details');
    details.hidden = !('observed_xyz' in follow || follow.goal_xyz || follow.pose);
    const seen = Number.isFinite(follow.observed_xyz?.[2]);
    const holding = follow.state !== '跟踪中' || (!details.hidden && !seen);
    status.classList.toggle('warn-text', holding);
    if (details.hidden) return;

    // 空值表示没有有效观测，不能转成 0 cm。无解或等待时显示最近一次下发的指令。
    const value = (v, unit = ' cm') => Number.isFinite(v) ? num(v) + unit : '—';
    $('tracking-observed').textContent = value(follow.observed_xyz?.[2]);
    $('tracking-goal-label').textContent = holding ? '上次目标 Z' : '本步目标 Z';
    $('tracking-goal').textContent = value(follow.goal_xyz?.[2]);
    $('tracking-source-label').textContent = holding ? '上次光源 Z' : '光源指令 Z';
    $('tracking-source').textContent = value(follow.pose?.[2]);
    $('tracking-pitch-label').textContent = holding ? '上次俯仰' : '指令俯仰';
    $('tracking-pitch').textContent = value(follow.pose?.[3], '°');
    const gap = $('tracking-gap');
    gap.textContent = !seen ? '暂无有效观测，保留上次指令' :
      (holding ? '上次目标' : '本步目标') + '距当前所需照射点 ' + value(follow.remaining_cm) +
      '（含偏移及桌面修正）';
    gap.classList.toggle('warn-text', holding || follow.remaining_cm >= 1.2);

    const fb = follow.feedback;
    const feedback = $('tracking-feedback');
    if (!fb) {
      feedback.textContent = '暂无编码器回读';
      return;
    }
    const deviation = (v, negative, positive) => {
      if (!Number.isFinite(v)) return '—';
      if (Math.abs(v) < .05) return '0.0 cm';
      return (v < 0 ? negative : positive) + ' ' + value(Math.abs(v));
    };
    const radial = deviation(fb.spot_error_cm, '偏近（靠底座）', '偏远');
    const height = deviation(fb.height_error_cm, '偏低', '偏高');
    feedback.textContent = '编码器估算 · 光源 Z ' + value(fb.pose?.[2]) + ' · 俯仰 ' + value(fb.pose?.[3], '°') +
      '\n相对已下发目标 · 径向 ' + radial + ' · 高度 ' + height + '\n以上为模型估算，未实测光斑。';
  }

  function hasRadial(follow) {
    return follow?.active && follow.object_id && Number.isFinite(follow.radial_cm) &&
      typeof follow.radial_ready === 'boolean';
  }

  function renderRadial(follow) {
    const row = $('tracking-radial');
    row.hidden = !hasRadial(follow);
    $$('[data-radial]', row).forEach((b) => {
      b.disabled = row.hidden || app.radialBusy || !follow.radial_ready;
    });
    if (row.hidden) return;
    const cm = follow.radial_cm;
    const amount = (cm > 0 ? '向外 ' : cm < 0 ? '向内 ' : '') + Math.abs(cm) + ' cm';
    const state = app.radialBusy ? ' · 正在提交' : follow.radial_ready ? '' : ' · 暂不可调';
    $('tracking-radial-state').textContent = '累计 ' + amount + state;
  }

  async function adjustRadial(step) {
    const follow = app.state?.tracking;
    if (!hasRadial(follow) || !follow.radial_ready || app.radialBusy || ![-1, 0, 1].includes(step)) return;
    app.radialBusy = true;
    renderRadial(follow);
    try {
      const result = await api('/api/tracking/radial', {
        method: 'POST', body: {object_id: follow.object_id, step_cm: step}, timeout: 15000,
      });
      const ok = result?.ok === true;
      const detail = result?.detail || (ok ? '桌面光斑修正已提交' : '桌面光斑修正失败');
      const same = app.state?.tracking?.object_id === follow.object_id;
      toast(same ? detail : '上次跟踪 · ' + detail, ok ? 'ok' : 'warn');
    } catch (e) {
      toast(e.message, 'err');
    } finally {
      // 请求期间可能已换目标或抬起物品；使用最新状态判断能否继续。
      app.radialBusy = false;
      renderRadial(app.state?.tracking);
    }
  }

  function renderBadges(s) {
    const d = s.device || {};
    const v = s.video || {};
    const b = s.brain || {};
    const voice = s.voice || {};
    const voicePhase = { listening: '语音聆听中', thinking: '语音思考中', speaking: '语音播报中' }[voice.phase] || '';
    const online = !!d.online;
    setBadge('badge-device',
      online ? 'ok' : (d.connected === false ? 'err' : 'warn'),
      online ? '设备在线' : (d.connected === false ? '设备离线' : '设备连接中'));
    setBadge('badge-camera', v.online ? 'ok' : 'warn',
      v.online ? `画面 ${v.width || '?'}×${v.height || '?'}` : '摄像头离线');
    if (b.mode === 'cloud') {
      setBadge('badge-brain', b.degraded ? 'warn' : 'ok',
        b.degraded ? '云端异常' : `云端 ${b.model || ''}`.trim());
    } else {
      setBadge('badge-brain', 'warn', '手动调试');
    }
    if (app.listening) {
      const btn = $('btn-mic');
      const label = { connecting: '正在连接…', listening: '请说话 · 自动提交', thinking: '正在处理…', speaking: '正在播报…' }[voice.phase];
      if (label) {
        btn.disabled = ['thinking', 'speaking'].includes(voice.phase);
        btn.classList.toggle('recording', voice.phase === 'listening');
        btn.textContent = btn.disabled ? label : label + '（点此取消）';
        setBadge('badge-voice', 'warn', label);
      }
    } else if (!voice.enabled) setBadge('badge-voice', '', '语音关闭');
    else if (voice.phase === 'listening') setBadge('badge-voice', 'warn', '录音中…');
    else if (voice.running) setBadge('badge-voice', voice.phase === 'speaking' ? 'warn' : 'ok',
      voicePhase || '语音就绪');
    else setBadge('badge-voice', 'ok', voice.mode === 'push' ? '语音就绪（点按钮录音）' : (voicePhase || '语音就绪'));
    if (!app.wsOk) setBadge('badge-ws', 'warn', '轮询模式');
  }

  function poseOf(s) {
    const d = (s && s.device) || {};
    const st = d.status || {};
    const w = (s && s.world) || {};
    return st.pose || d.pose || w.arm || null;
  }
  function jointsOf(s) {
    const d = (s && s.device) || {};
    const st = d.status || {};
    return st.joints || d.joints || {};
  }

  function renderReadouts(s) {
    const st = (s.device || {}).status || {};
    const w = s.world || {};
    const p = poseOf(s) || {};
    const j = jointsOf(s) || {};
    const light = st.light || {};
    const ov = s.overlay || {};
    $('ro-mode').textContent = st.mode || w.mode || '—';
    $('ro-pose').textContent = (p && p.x !== undefined)
      ? `${num(p.x)}, ${num(p.y)}, ${num(p.z)} · ${num(p.pitch, 0)}°` : '—';
    $('ro-joints').textContent = (j && j.base !== undefined)
      ? `${num(j.base, 0)} / ${num(j.shoulder, 0)} / ${num(j.elbow, 0)} / ${num(j.wrist, 0)}°` : '—';
    $('ro-light').textContent = (light.brightness !== undefined)
      ? `${light.brightness} / ${light.cct}` : '—';
    $('ro-vision').textContent = ov.count
      ? `${ov.count} 目标${ov.pose ? ' · 骨架' : ''}` : (ov.stale ? '无数据' : '0 目标');
    $('ro-event').textContent = w.last_event || '—';
    $('video-meta').textContent = videoMeta(s.video || {});
  }

  function videoMeta(v) {
    if (!v || !v.online) return v && v.status === 'offline' ? '占位画面 · 等待 RTSP' : '—';
    return `${v.width || '?'}×${v.height || '?'} · ${num(v.fps, 1)} fps · ${Math.max(1, Math.round((v.bytes || 0) / 1024))} KB`;
  }

  function renderVideo(s) {
    const v = s.video || {};
    const mask = $('video-mask');
    const img = $('stream');
    if (app.paused) {
      mask.classList.add('show');
      $('video-mask-title').textContent = '画面已暂停';
      $('video-mask-detail').textContent = '点「继续」恢复 MJPEG 推流';
      return;
    }
    if (v.online) {
      mask.classList.remove('show');
      if (!img.src || img.src.startsWith('data:') || img.src === '' || img.dataset.dead === '1') {
        reloadStream();
      }
    } else {
      mask.classList.add('show');
      $('video-mask-title').textContent = v.status === 'offline' ? '摄像头离线' : '等待视频流…';
      $('video-mask-detail').textContent = v.url
        ? `目标：${v.url}`
        : '未配置 camera.stream_vision，面板只显示占位画面';
    }
  }

  function renderControl(s) {
    const compatible = $('panel-version').content === s.panel?.version &&
      s.panel?.focus_max === Number($('focus-target').max);
    $('old-panel').hidden = compatible;
    focusConnection(compatible && !!s.device?.online);
    if (!compatible) focusMessage('请重启上位机加载聚散接口', 'warn-text');
    const limits = axesLimits();
    if (!limits) {
      $('pose-limits').textContent = '未收到当前手动范围，暂不能下发。';
      return;
    }
    const ranges = ['x', 'y', 'z', 'pitch'].map((key) => {
      const [lo, hi] = limits[key];
      const input = $('pose-' + key);
      input.min = lo;
      input.max = hi;
      return key === 'pitch' ? `俯仰 ${lo}° 至 ${hi}°` : `${key.toUpperCase()} ${lo} 至 ${hi} cm`;
    });
    $('pose-limits').textContent = '手动范围为 ' + ranges.join('、') + '。';
    const st = (s.device || {}).status || {};
    const light = st.light || {};
    const max = light.bri_max === 200 ? 200 : 100;
    const ready = compatible && !!s.device?.online && light.brightness !== undefined;
    const bri = $('light-bri'), number = $('out-bri'), cct = $('light-cct');
    bri.disabled = number.disabled = cct.disabled = !ready;
    $$('[data-preset]').forEach(b => { b.disabled = !ready; });
    if (Number(bri.max) !== max) bri.max = number.max = max;
    $('light-range').textContent = ready ? '亮度 0–' + max : '等待读取主控范围';
    $('light-hint').textContent = !ready ? '' : max === 200
      ? '高亮前请确认灯板供电和散热。仅 USB 供电时请勿调至高亮。'
      : '当前主控上限为 100。先更新 C3 灯板，再更新机械臂主控，可调至 200。';
    if (light.brightness !== undefined) {
      if (!isEditing(['light-bri', 'out-bri'])) {
        bri.value = light.brightness;
        number.value = light.brightness;
      }
      if (document.activeElement !== cct) {
        cct.value = light.cct;
        $('out-cct').textContent = light.cct;
      }
    }

    const p = poseOf(s);
    if (p && !app.poseDirty && !isEditing(['pose-x', 'pose-y', 'pose-z', 'pose-pitch'])) {
      $('pose-x').value = num(p.x, 1);
      $('pose-y').value = num(p.y, 1);
      $('pose-z').value = num(p.z, 1);
      $('pose-pitch').value = num(p.pitch, 1);
    }
    previewHeights();
    const j = jointsOf(s);
    if (j && j.base !== undefined && !app.jointDirty
        && !isEditing(['joint-base', 'joint-shoulder', 'joint-elbow', 'joint-wrist'])) {
      $('joint-base').value = num(j.base, 0);
      $('joint-shoulder').value = num(j.shoulder, 0);
      $('joint-elbow').value = num(j.elbow, 0);
      $('joint-wrist').value = num(j.wrist, 0);
    }
    $$('#mode-buttons button').forEach((b) => {
      b.classList.toggle('on', b.dataset.mode === (st.mode || (s.world || {}).mode));
    });
  }

  function isEditing(ids) {
    return ids.some((id) => document.activeElement === $(id));
  }

  // ------------------------------------------------------------ 状态页
  function kvRows(items) {
    return items.map(([k, v, cls]) => (
      `<div class="kv"><span>${esc(k)}</span><b class="${cls || ''}">${esc(v == null || v === '' ? '—' : v)}</b></div>`
    )).join('');
  }

  function renderStateTab(s) {
    const d = s.device || {};
    const st = d.status || {};
    const w = s.world || {};
    const v = s.video || {};
    const ov = s.overlay || {};
    const b = s.brain || {};
    const voice = s.voice || {};
    const panel = s.panel || {};
    const p = poseOf(s) || {};
    const j = jointsOf(s) || {};
    const light = st.light || {};

    $('st-device').innerHTML = kvRows([
      ['连接', d.connected === true ? '在线' : d.connected === false ? '离线' : '未知', d.online ? 'ok-text' : 'warn-text'],
      ['地址', d.host ? `${d.host}:${d.port || ''}` : '—'],
      ['模式', st.mode || w.mode],
      ['固件状态', st.arm || '—'],
      ['网络', st.net || '—'],
      ['肩轴离桌', d.shoulder_height_cm != null ? `${num(d.shoulder_height_cm, 2)} cm` : '—'],
      ['腕轴到光源的轴向投影', d.outlet_length_cm != null ? `${num(d.outlet_length_cm, 2)} cm` : '—'],
      ['光轴安装俯仰', d.outlet_pitch_deg != null ? `${num(d.outlet_pitch_deg, 2)}°` : '—'],
      ['出光口法向偏移', d.outlet_offset_cm != null ? `${num(d.outlet_offset_cm, 2)} cm` : '—'],
      ['出光口右偏', d.outlet_right_cm != null ? `${num(d.outlet_right_cm)} cm` : '—'],
      ['自动照射光源高度下限', d.min_light_z_cm != null ? `${num(d.min_light_z_cm)} cm` : '—'],
      ['固件参考长度 L4', st.l4 ? `${num(st.l4, 2)} cm` : '—'],
      ['位姿可信', st.pose_known ? 'yes' : 'no / 需 sync'],
      ['状态延时', d.latency_ms != null ? `${num(d.latency_ms, 0)} ms` : '—'],
      ['快照年龄', d.age_s != null ? `${num(d.age_s, 1)} s` : '—'],
      ['错误', d.error || '无', d.error ? 'err-text' : ''],
    ]);

    $('st-arm').innerHTML = kvRows([
      ['灯头 X', p.x !== undefined ? `${num(p.x)} cm` : '—'],
      ['灯头 Y', p.y !== undefined ? `${num(p.y)} cm` : '—'],
      ['灯头 Z', p.z !== undefined ? `${num(p.z)} cm` : '—'],
      ['灯罩最低点离桌（估算）', d.shade_lowest_z_cm != null ? `${num(d.shade_lowest_z_cm)} cm` : '—',
        d.shade_lowest_z_cm != null && d.shade_lowest_z_cm <= d.shade_clearance_cm ? 'warn-text' : ''],
      ['俯仰', p.pitch !== undefined ? `${num(p.pitch)}°` : '—'],
      ['底座 base', j.base !== undefined ? `${num(j.base)}°` : '—'],
      ['肩 shoulder', j.shoulder !== undefined ? `${num(j.shoulder)}°` : '—'],
      ['肘 elbow', j.elbow !== undefined ? `${num(j.elbow)}°` : '—'],
      ['腕 wrist', j.wrist !== undefined ? `${num(j.wrist)}°` : '—'],
      ['逆解 ik', st.ik || '—'],
      ['忙碌', st.busy ? `是（${st.action || '动作'}）` : '否'],
      ['驼背计数', st.alert_count != null ? st.alert_count : '—'],
    ]);

    $('st-light').innerHTML = kvRows([
      ['亮度', light.brightness != null ? `${light.brightness} / ${light.bri_max ?? 100}` : '—'],
      ['色温', light.cct != null ? `${light.cct} / 100（0 暖 100 冷）` : '—'],
      ['调光模块', light.module || '—'],
    ]);

    $('st-world').innerHTML = kvRows([
      ['模式', w.mode], ['姿态', w.posture], ['在线', w.online ? '是' : '否'],
      ['灯光（上下文）', `${w.light_bri ?? '—'} / ${w.light_cct ?? '—'}`],
      ['机械臂', w.busy ? '执行中' : '空闲'],
      ['最近事件', w.last_event],
    ]) + `<pre class="raw" style="margin-top:8px">${esc(s.world_line || '—')}</pre>`;

    const objects = w.objects || [];
    const labels = {new: '待确认', stable: '稳定', moving: '移动中',
      missing: '暂时丢失', occluded: '可能遮挡', depth_lost: '深度缺失'};
    $('st-objects').innerHTML = objects.length
      ? `<div style="overflow:auto"><table class="mini"><thead><tr><th>物品 / ID</th><th>XYZ (cm)</th><th>状态</th><th>最后可见</th></tr></thead><tbody>` +
        objects.map(o => {
          const id = String(o.id || '').split('-').pop();
          const pos = o.x == null ? '—' : [o.x, o.y, o.z].map(v => num(v)).join(', ');
          const age = o.age_s == null ? '—' : num(o.age_s) + ' s';
          const state = labels[o.status] || (o.approx ? '未标定' : '实时');
          const cached = o.valid && ['missing', 'occluded', 'depth_lost'].includes(o.status);
          const detail = cached ? ' · 记忆 ' + num(o.coord_age_s) + ' s' : '';
          return `<tr><td title="${esc(o.id || '')}">${esc(o.name)} #${esc(id)}</td><td>${esc(pos)}</td>` +
            `<td class="${o.status === 'stable' ? 'ok-text' : 'warn-text'}">${esc(state + detail)}</td><td>${age}</td></tr>`;
        }).join('') + '</tbody></table></div>'
      : '<div class="hint">暂无桌面物品。短暂丢失时保留可信坐标，过期后自动移除。</div>';

    $('st-vision').innerHTML = kvRows([
      ['目标数', ov.count],
      ['骨架', ov.pose ? '有' : '无'],
      ['前倾角', ov.angle != null ? `${num(ov.angle)}°` : '—'],
      ['数据年龄', ov.age_s != null ? `${num(ov.age_s, 1)} s` : '—'],
      ['状态', ov.stale ? '已过期 / 未接入' : '新鲜', ov.stale ? 'warn-text' : 'ok-text'],
      ['来源', ov.source || '—'],
    ]);
    $('st-overlay').innerHTML = (ov.detections && ov.detections.length)
      ? `<table class="mini"><thead><tr><th>物品</th><th>桌面坐标 (x, y, z) cm</th><th>状态</th><th>conf</th></tr></thead><tbody>` +
        ov.detections.slice(0, 12).map((o) => {
          const noPos = o.valid === false || o.x == null;
          const pos = noPos ? (o.reason || 'no_depth') : `${num(o.x)}, ${num(o.y)}, ${num(o.z)}`;
          const state = noPos ? '无坐标' : (o.stable === true ? '稳定' : (o.stable === false ? '采样中' : '有效'));
          return `<tr><td>${esc(o.name)}</td><td>${esc(pos)}</td><td>${esc(state)}</td><td>${num(o.conf, 2)}</td></tr>`;
        }).join('') +
        '</tbody></table>'
      : '<div class="hint">当前没有目标；视觉进程每帧把检测结果写入 runs/state.json，画面叠加会显示物品坐标与桌面原点。</div>';

    $('st-brain').innerHTML = kvRows([
      ['模式', b.mode === 'cloud' ? '云端' : '手动调试'],
      ['模型', b.model || '—'],
      ['云端异常', b.degraded ? '是' : '否', b.degraded ? 'warn-text' : ''],
      ['最近错误', b.last_error || '无', b.last_error ? 'err-text' : ''],
      ['语音', voice.enabled ? (voice.running ? (voice.phase || '运行中') : '已配置未运行') : '未配置'],
      ['语音最近听到', voice.last_text || '—'],
      ['语音最近回复', voice.last_reply || '—'],
      ['播报来源', voice.last_audio_source || '—'],
      ['语音错误', voice.last_error || '无', voice.last_error ? 'err-text' : ''],
    ]);

    $('st-video').innerHTML = kvRows([
      ['状态', v.online ? '在线' : (v.status || '等待'), v.online ? 'ok-text' : 'warn-text'],
      ['分辨率', v.width ? `${v.width}×${v.height}` : '—'],
      ['编码帧率', `${num(v.fps, 1)} fps`],
      ['源帧率', `${num(v.source_fps, 1)} fps`],
      ['帧字节', v.bytes ? `${Math.round(v.bytes / 1024)} KB` : '—'],
      ['帧年龄', v.age_s != null ? `${num(v.age_s, 2)} s` : '—'],
      ['视频源', v.url || '—'],
    ]);

    $('st-system').innerHTML = kvRows([
      ['面板版本', panel.version || '—'],
      ['运行时长', panel.uptime_s != null ? `${num(panel.uptime_s, 0)} s` : '—'],
      ['WebSocket', app.wsOk ? '已连接' : '未连接（轮询）'],
      ['在线浏览器', panel.clients ?? '—'],
      ['事件序号', panel.events ?? '—'],
      ['绑定', `${panel.host || '—'}:${panel.port || '—'}`],
      ['时间', s.server_time || '—'],
    ]);

    $('st-raw').textContent = st.raw || '（设备离线或尚未取到 status）';
  }

  function renderChatStatus(s) {
    const b = s.brain || {};
    const el = $('chat-status');
    const manual = b.mode === 'manual';
    $('btn-brain-reset').disabled = manual;
    $('chat-input').disabled = manual;
    if (manual) {
      $('btn-send').disabled = true;
      $('chat-input').placeholder = '手动调试中，请使用控制按钮';
    }
    if (b.degraded) {
      el.innerHTML = `<span class="warn-text">云端请求失败，本轮未执行。</span> ${esc(b.last_error || '')}`;
    } else if (b.mode === 'manual') {
      el.textContent = '手动调试中，请使用控制按钮。选择「全部启动」后可用语音和文字指令。';
    } else {
      el.textContent = `云端大脑：${b.model || 'qwen-plus'}。仅执行通过校验的结构化指令。`;
    }
  }

  // ------------------------------------------------------------ 视频
  function reloadStream() {
    if (app.paused) return;
    const img = $('stream');
    img.dataset.dead = '0';
    img.src = withToken(`/stream.mjpg?t=${Date.now()}`);
    app.streamAt = Date.now();
  }

  // ------------------------------------------------------------ 控制动作
  function lightValues() {
    return { brightness: Number($('light-bri').value), cct: Number($('light-cct').value) };
  }
  async function sendLight(quiet = true) {
    const body = lightValues();
    try {
      const r = await api('/api/light', { method: 'POST', body, timeout: 6000 });
      if (!r.ok) toast(`设备拒绝灯光 ${body.brightness}/${body.cct}（看日志）`, 'warn');
      else if (!quiet) toast(`灯光 ${body.brightness}/${body.cct} 已下发`, 'ok');
    } catch (e) { toast(e.message, 'err'); }
  }

  // ID2 位置与亮度、四轴位姿独立。只在连接时、取当前和下发时回读。
  let focusOnline = null, focusBusy = false, focusSession = 0;
  function focusMessage(text, cls = '') {
    $('focus-status').textContent = text;
    $('focus-status').className = cls;
  }
  function focusControls() {
    const input = $('focus-target');
    const locked = !focusOnline || focusBusy;
    $$('#focus-box input, #focus-box button').forEach(el => { el.disabled = locked; });
    $('btn-focus-send').disabled = locked || !input.validity.valid;
    $$('[data-focus]').forEach(b => {
      const selected = Number(b.dataset.focus) === input.valueAsNumber;
      b.classList.toggle('on', selected);
      b.setAttribute('aria-pressed', String(selected));
    });
  }
  function previewFocus(value) {
    const input = $('focus-target');
    if (value !== undefined) input.value = value;
    if (input.validity.valid) {
      $('focus-slider').value = input.value;
      focusMessage('目标 ' + input.value + '，尚未下发');
    } else {
      focusMessage('请输入 0–' + input.max + ' 的整数位置', 'warn-text');
    }
    focusControls();
  }
  function focusConnection(online) {
    if (online === focusOnline) return;
    focusOnline = online;
    focusSession++;
    $('focus-actual').textContent = '—';
    $('focus-target').value = '';
    if (online && !focusBusy) requestFocus(false);
    else {
      focusMessage(online ? '请重新取当前值' : '设备离线，无法调节', 'warn-text');
      focusControls();
    }
  }
  async function requestFocus(send) {
    const input = $('focus-target');
    if (!focusOnline || focusBusy || (send && !input.validity.valid)) return;
    const target = input.valueAsNumber, session = focusSession;
    focusBusy = true;
    focusControls();
    focusMessage(send ? '正在调节并回读位置…' : '正在读取 2 号舵机…');
    try {
      const data = await api('/api/focus', send
        ? { method: 'POST', body: { target }, timeout: 18000 } : {});
      if (session !== focusSession) return;
      $('focus-actual').textContent = data.actual;
      if (!Number.isInteger(data.actual) || data.actual < 0 || data.actual > Number(input.max)) {
        input.value = '';
        focusMessage('实测超出 0–' + input.max + '，请检查灯罩行程', 'warn-text');
      } else if (!send) {
        input.value = data.actual;
        $('focus-slider').value = data.actual;
        focusMessage('已读取当前位置');
      } else {
        const msg = '目标 ' + target + '，实测 ' + data.actual;
        focusMessage(data.ok ? '已到位 · ' + msg : '未到位 · ' + msg + '，请检查灯罩', data.ok ? 'ok-text' : 'warn-text');
      }
    } catch (err) {
      if (session !== focusSession) return;
      $('focus-actual').textContent = '—';
      focusMessage(err.message, 'err-text');
    } finally {
      focusBusy = false;
      focusControls();
    }
  }

  function readPose() {
    return {
      x: $('pose-x').valueAsNumber, y: $('pose-y').valueAsNumber,
      z: $('pose-z').valueAsNumber, pitch: $('pose-pitch').valueAsNumber,
      ms: Number($('pose-ms').value) || 1500,
    };
  }
  function fillPose(p) {
    if (!p) return;
    $('pose-x').value = num(p.x, 1);
    $('pose-y').value = num(p.y, 1);
    $('pose-z').value = num(p.z, 1);
    $('pose-pitch').value = num(p.pitch, 1);
    app.poseDirty = false;
    $('pose-feedback').textContent = '';
    previewHeights();
  }
  // 静态试算只依赖 X、Y、俯仰。保留不连续的高度区间，不把目标吸附到边界。
  let heightKey = '', heightTimer, heights = null;
  function previewHeights() {
    if (!$('old-panel').hidden || !app.state?.device?.min_light_z_cm) return;
    const {x, y, z, pitch} = readPose();
    const el = $('pose-heights');
    const key = [x, y, pitch].every(Number.isFinite)
      ? new URLSearchParams({x, y, pitch}).toString() : '';
    if (heightKey !== key) {
      clearTimeout(heightTimer);
      heightKey = key;
      heights = null;
      el.className = '';
      el.textContent = key ? '正在试算可达高度…' : '';
      if (key) heightTimer = setTimeout(async () => {
        try {
          const data = await api('/api/pose/heights?' + key, { timeout: 4000 });
          if (heightKey !== key) return;
          heights = data.intervals;
          previewHeights();
        } catch (_) {
          if (heightKey === key) el.textContent = '未能试算高度，下发时仍会校验位姿。';
        }
      }, 250);
    }
    if (!heights) return;
    const allowed = heights.some(([lo, hi]) => z >= lo && z <= hi);
    el.classList.toggle('warn-text', !allowed);
    const spans = heights.map(([lo, hi]) => lo === hi ? num(lo) : num(lo) + '–' + num(hi));
    el.textContent = spans.length
      ? (allowed ? '' : '此高度不可达。') + '固定 X、Y 和俯仰，可选 Z 约 ' + spans.join('、') + ' cm。下发时另验路径。'
      : '固定 X、Y 和俯仰时无可达高度，请调整其中一项。';
  }
  async function sendPose(body, label = '位姿') {
    if (!body && !app.poseDirty) {
      toast('请先修改位姿参数', 'warn');
      return;
    }
    const p = body || readPose();
    const limits = axesLimits();
    if (!limits) { toast('还未收到后台手动范围', 'warn'); return; }
    $('pose-feedback').textContent = '';
    for (const key of ['x', 'y', 'z', 'pitch']) {
      const [lo, hi] = limits[key];
      if (!Number.isFinite(p[key]) || p[key] < lo || p[key] > hi) {
        toast(`请将 ${key.toUpperCase()} 设在手动范围 ${lo} 至 ${hi} 内`, 'warn');
        return;
      }
    }
    try {
      const r = await api('/api/pose', { method: 'POST', body: p, timeout: 8000 });
      if (r.ok) {
        app.poseDirty = false;
        const [x, y, z, pitch] = r.pose || [p.x, p.y, p.z, p.pitch];
        toast(`${label}${r.adjusted ? '已调整为可达位置' : '已下发'} (${num(x)}, ${num(y)}, ${num(z)}) · ${num(pitch)}°`, 'ok');
      } else {
        toast('设备拒绝位姿，检查限位 / 逆解可达性（看日志）', 'warn');
      }
    } catch (e) {
      $('pose-feedback').textContent = e.message;
      toast(e.message, 'err');
    }
  }

  function axesLimits() {
    const limits = app.state?.limits;
    return ['x', 'y', 'z', 'pitch'].every(k =>
      Array.isArray(limits?.[k]) && limits[k].length === 2 && limits[k].every(Number.isFinite)
    ) ? limits : null;
  }

  function jog(axis, dir) {
    const stepCm = Number($('jog-step').value) || 2;
    const stepDeg = stepCm >= 5 ? 10 : 5;
    const p = readPose();
    if (!Number.isFinite(p[axis])) { toast('当前位姿不是数字', 'warn'); return; }
    const limits = axesLimits();
    if (!limits) { toast('还未收到后台手动范围', 'warn'); return; }
    // 回零或固定关节动作可能在手动限位框外。不可把整个超限差值当作一步微调。
    const current = poseOf(app.state);
    for (const key of ['x', 'y', 'z', 'pitch']) {
      const [lo, hi] = limits[key];
      if ((current && (current[key] < lo || current[key] > hi)) ||
          !Number.isFinite(p[key]) || p[key] < lo || p[key] > hi) {
        toast(`${key.toUpperCase()} 超出手动范围 ${lo} 至 ${hi}，已取消微调。请单独设定可达位姿。`, 'warn');
        return;
      }
    }
    const lim = limits[axis];
    let next = p[axis] + dir * (axis === 'pitch' ? stepDeg : stepCm);
    if (lim) next = clamp(next, Number(lim[0]), Number(lim[1]));
    p[axis] = Math.round(next * 10) / 10;
    fillPose(p);
    sendPose(p, `${axis} 微调 `);
  }

  async function postSimple(path, body, okText, btn) {
    if (btn) btn.disabled = true;
    try {
      const r = await api(path, { method: 'POST', body, timeout: 15000 });
      if (r && r.ok === false) toast(`设备拒绝：${okText}（看日志里的 ERR）`, 'warn');
      else toast(okText, 'ok');
      return r;
    } catch (e) {
      toast(e.message, 'err');
      return null;
    } finally {
      if (btn) btn.disabled = false;
    }
  }

  // ------------------------------------------------------------ 原始命令
  function showCmd(text, r, err) {
    const out = $('cmd-output');
    if (err) { out.textContent = `→ ${text}\n✗ ${err}`; return; }
    const lines = (r && r.lines && r.lines.length) ? r.lines.join('\n') : '（无附加应答）';
    out.textContent = `→ ${text}\n${lines}\n${r && r.ok ? 'OK' : 'ERR'}`;
  }
  async function sendRaw(line) {
    const text = String(line || $('cmd-input').value || '').trim();
    if (!text) return;
    $('cmd-input').value = text;
    $('cmd-output').textContent = `→ ${text}\n…等待设备应答`;
    try {
      const r = await api('/api/command', { method: 'POST', body: { line: text }, timeout: 10000 });
      showCmd(text, r);
      toast(r.ok ? `OK ${text}` : `设备回 ERR：${text}`, r.ok ? 'ok' : 'warn');
    } catch (e) {
      showCmd(text, null, e.message);
      toast(e.message, 'err');
    }
  }

  // ------------------------------------------------------------ 对话
  function chatLogEl() { return $('chat-log'); }
  function hideChatEmpty() {
    const e = $('chat-empty');
    if (e) e.remove();
  }
  function appendBubble(role, text, tags = []) {
    hideChatEmpty();
    const box = document.createElement('div');
    box.className = `bubble ${role}`;
    const who = document.createElement('div');
    who.className = 'who';
    who.textContent = role === 'user' ? '你' : role === 'assistant' ? '小灯' : '系统';
    const body = document.createElement('div');
    body.className = 'txt';
    body.textContent = text;
    box.append(who, body);
    if (tags.length) {
      const meta = document.createElement('div');
      meta.className = 'meta';
      tags.forEach((t) => {
        const span = document.createElement('span');
        span.className = 'tag' + (t.cls ? ' ' + t.cls : '');
        span.textContent = t.text;
        meta.appendChild(span);
      });
      box.appendChild(meta);
    }
    chatLogEl().appendChild(box);
    chatLogEl().scrollTop = chatLogEl().scrollHeight;
    return box;
  }
  function setTyping(on) {
    $('chat-typing').classList.toggle('hidden', !on);
  }
  function handleChatEvent(ev) {
    const t = ev.text || '';
    const via = (ev.data && ev.data.via) || '';
    const tags = via === 'voice' ? [{ text: '语音', cls: 'ok' }] : [];
    if (t.startsWith('你说：')) {
      const text = t.slice(3);
      const last = app.lastUser;
      if (via !== 'voice' && last && last.text === text && Date.now() - last.at < 3000) {
        app.lastUser = null; return;
      }
      appendBubble('user', text, tags);
    } else if (t.startsWith('小灯：')) {
      if (ev.seq && ev.seq === app.lastAssistantSeq) return;   // 和 HTTP 应答重复
      app.lastAssistantSeq = ev.seq || 0;
      const data = ev.data || {};
      (data.actions || []).forEach((a) => tags.push({
        text: `${a.ok ? '✓' : '✗'} ${a.name}`, cls: a.ok ? 'ok' : 'err',
      }));
      if (data.elapsed_ms != null) tags.push({ text: `${Math.round(data.elapsed_ms)} ms` });
      if (data.degraded) tags.push({ text: '云端异常', cls: 'warn' });
      appendBubble('assistant', t.slice(3), tags);
    }
  }
  // ------------------------------------------------------------ 语音（按需录音）
  async function toggleMic() {
    const btn = $('btn-mic');
    if (app.listening) {
      try { await api('/api/voice/cancel', { method: 'POST', body: {}, timeout: 4000 }); }
      catch (_) { /* 取消失败也会在录音超时后自然结束 */ }
      toast('已取消录音', 'info', 1600);
      return;
    }
    if (app.chatBusy) { toast('上一句还在处理，请稍等', 'warn', 1800); return; }
    app.listening = true;
    btn.textContent = '正在连接…（点此取消）';
    setBadge('badge-voice', 'warn', '正在连接…');
    toast('等按钮变红再说话，说完自动提交，无需再点', 'info', 3000);
    try {
      const r = await api('/api/voice/listen', { method: 'POST', body: {}, timeout: 75000 });
      if (r && r.ok && r.error) toast('播报失败：' + r.error, 'warn', 6000);
      else if (r && r.ok) toast(`听到：${r.text || ''}`, 'ok', 2600);
      else if (r && r.cancelled) toast('已取消录音', 'info', 1600);
      else toast((r && r.error) || '没听清，请再试一次', 'warn', 4000);
      // 识别与回复由 runtime 的 turn 事件推进对话气泡/日志（来源标为「语音」），这里不重复渲染
    } catch (e) {
      toast(e.message || '语音请求失败', 'err', 4000);
    } finally {
      app.listening = false;
      btn.disabled = false;
      btn.classList.remove('recording');
      btn.textContent = '点一下说话';
      refreshState();
    }
  }

  async function sendChat() {
    const input = $('chat-input');
    const text = input.value.trim();
    if (!text || app.chatBusy) return;
    app.chatBusy = true;
    $('btn-send').disabled = true;
    input.value = '';
    appendBubble('user', text);
    app.lastUser = { text, at: Date.now() };
    setTyping(true);
    try {
      const r = await api('/api/chat', { method: 'POST', body: { text }, timeout: 75000 });
      setTyping(false);
      const reply = r.reply || '（没有收到回复，请再试一次）';
      let bubble = null;
      // WS 可能比 HTTP 先到：同一个事件 seq 只渲染一次
      const duplicated = r.event_seq && r.event_seq === app.lastAssistantSeq;
      if (!duplicated) {
        const tags = (r.calls || []).map((c) => ({ text: `工具 ${c.name}` }));
        (r.actions || []).forEach((a) => tags.push({
          text: `${a.ok ? '✓' : '✗'} ${a.name}`, cls: a.ok ? 'ok' : 'err',
        }));
        tags.push({ text: `${Math.round(r.elapsed_ms || 0)} ms` });
        bubble = appendBubble('assistant', reply, tags);
        app.lastAssistantSeq = r.event_seq || 0;
      }
      if (bubble && r.brain && r.brain.degraded) {
        const meta = document.createElement('span');
        meta.className = 'tag warn';
        meta.textContent = '云端异常';
        bubble.querySelector('.meta').appendChild(meta);
      }
    } catch (e) {
      setTyping(false);
      appendBubble('system', `请求失败：${e.message}`);
      toast(e.message, 'err', 4500);
    } finally {
      app.chatBusy = false;
      $('btn-send').disabled = false;
      input.focus();
    }
  }

  // ------------------------------------------------------------ 日志
  function addEvent(ev) {
    if (!ev || !ev.seq || ev.seq <= app.lastSeq) return;
    app.lastSeq = ev.seq;
    app.logs.push(ev);
    if (app.logs.length > MAX_LOGS) app.logs.splice(0, app.logs.length - MAX_LOGS);
    $('log-count').textContent = app.logs.length;
    if (ev.kind === 'chat') handleChatEvent(ev);
    appendLogRow(ev);
  }

  function logMatches(ev) {
    const kind = $('log-filter').value;
    if (kind !== 'all' && ev.kind !== kind) return false;
    const q = ($('log-search').value || '').trim().toLowerCase();
    if (!q) return true;
    return `${ev.text || ''} ${ev.source || ''} ${ev.name || ''}`.toLowerCase().includes(q);
  }

  function extraOf(ev) {
    const data = ev.data || {};
    if (Array.isArray(data.lines) && data.lines.length) return data.lines.join(' | ');
    if (Array.isArray(data.args) && data.args.length) return `args: ${data.args.join(' ')}`;
    return '';
  }

  function makeLogRow(ev) {
    const row = document.createElement('div');
    row.className = `log-row ${ev.level || ''} ${ev.kind || ''}`;
    const time = document.createElement('span');
    time.className = 't';
    time.textContent = nowTime(ev.ts).slice(0, 8);
    const src = document.createElement('span');
    src.className = 'src';
    src.textContent = ev.source || ev.kind || '—';
    const txt = document.createElement('span');
    txt.className = 'txt';
    txt.textContent = ev.text || '';
    const extra = extraOf(ev);
    if (extra) {
      const e = document.createElement('span');
      e.className = 'extra';
      e.textContent = extra.length > 260 ? extra.slice(0, 260) + '…' : extra;
      txt.appendChild(document.createElement('br'));
      txt.appendChild(e);
    }
    row.append(time, src, txt);
    return row;
  }

  function appendLogRow(ev) {
    if (!logMatches(ev)) return;
    const list = $('log-list');
    const empty = list.querySelector('.log-empty');
    if (empty) empty.remove();
    list.appendChild(makeLogRow(ev));
    while (list.children.length > MAX_LOG_DOM) list.removeChild(list.firstElementChild);
    if (!app.logPaused) list.scrollTop = list.scrollHeight;
  }

  function renderLogs() {
    const list = $('log-list');
    list.innerHTML = '';
    const rows = app.logs.filter(logMatches).slice(-MAX_LOG_DOM);
    if (!rows.length) {
      list.innerHTML = '<div class="log-empty">没有符合条件的日志。</div>';
      return;
    }
    rows.forEach((ev) => list.appendChild(makeLogRow(ev)));
    if (!app.logPaused) list.scrollTop = list.scrollHeight;
  }

  function exportLogs() {
    const rows = app.logs.filter(logMatches);
    const text = rows.map((ev) => {
      const extra = extraOf(ev);
      return `[${nowTime(ev.ts)}] ${String(ev.level || '').toUpperCase().padEnd(7)} ${String(ev.source || '').padEnd(6)} ${ev.text}${extra ? '  | ' + extra : ''}`;
    }).join('\n');
    const blob = new Blob([`# 小灯面板日志 ${new Date().toLocaleString('zh-CN')}\n` + text],
      { type: 'text/plain;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `lamp-panel-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.txt`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 3000);
  }

  async function refreshEvents() {
    try {
      const r = await api(`/api/events?after=${app.lastSeq}&limit=300`, { timeout: 6000 });
      if (r.last < app.lastSeq) {           // 面板重启，序号回绕
        app.lastSeq = 0;
        return refreshEvents();
      }
      (r.events || []).forEach(addEvent);
    } catch (_) { /* 状态轮询会兜底提示 */ }
  }

  // ------------------------------------------------------------ 实时通道
  function connectWS() {
    if (app.ws) { try { app.ws.close(); } catch (_) {} }
    const proto = location.protocol === 'https:' ? 'wss' : 'ws';
    let ws;
    try { ws = new WebSocket(`${proto}://${location.host}/ws?token=${encodeURIComponent(TOKEN)}`); }
    catch (_) { setTimeout(connectWS, 1500); return; }
    app.ws = ws;
    ws.onopen = () => {
      app.wsOk = true;
      setBadge('badge-ws', 'ok', '实时通道');
      refreshEvents();
      clearInterval(app.wsPing);
      app.wsPing = setInterval(() => {
        if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ type: 'ping' }));
      }, 20000);
    };
    ws.onmessage = (e) => {
      let msg;
      try { msg = JSON.parse(e.data); } catch (_) { return; }
      if (msg.type === 'state') applyState(msg.data);
      else if (msg.type === 'event') addEvent(msg.data);
      else if (msg.type === 'hello') {
        setBadge('badge-ws', 'ok', `实时通道 v${msg.version || ''}`.trim());
      }
    };
    ws.onclose = () => {
      app.wsOk = false;
      setBadge('badge-ws', 'warn', '轮询模式');
      clearInterval(app.wsPing);
      clearTimeout(app.wsRetry);
      app.wsRetry = setTimeout(connectWS, 1500);
    };
    ws.onerror = () => { try { ws.close(); } catch (_) {} };
  }

  // ------------------------------------------------------------ 轮询 / 状态
  async function refreshState() {
    try {
      const s = await api('/api/state', { timeout: 5000 });
      applyState(s);
    } catch (e) {
      app.failCount += 1;
      if (app.failCount === 1) {
        if (!app.wsOk) focusConnection(false);
        toast(`状态接口不可用：${e.message}`, 'err', 4000);
        setBadge('badge-device', 'err', '面板断开');
        setBadge('badge-camera', 'err', '状态不可用');
      }
    }
  }

  // ------------------------------------------------------------ 初始化
  function switchTab(name) {
    if (!['control', 'state', 'chat', 'logs'].includes(name)) name = 'control';
    app.activeTab = name;
    $$('.tab').forEach((t) => t.classList.toggle('active', t.dataset.tab === name));
    $$('.tab-panel').forEach((p) => p.classList.toggle('active', p.id === `tab-${name}`));
    if (location.hash !== `#${name}`) history.replaceState(null, '', `#${name}`);
    if (name === 'logs') renderLogs();
    if (name === 'chat') {
      const log = $('chat-log');
      log.scrollTop = log.scrollHeight;
    }
  }

  function bind() {
    // 标签
    $$('.tab').forEach((t) => t.addEventListener('click', () => switchTab(t.dataset.tab)));

    // 灯光
    ['light-bri', 'light-cct'].forEach((id) => {
      const el = $(id);
      el.addEventListener('input', () => {
        if (id === 'light-bri') $('out-bri').value = el.value;
        else $('out-cct').textContent = el.value;
      });
      el.addEventListener('change', () => sendLight(false));
    });
    $('out-bri').addEventListener('keydown', e => {
      if (e.key !== 'Enter') return;
      e.preventDefault();
      if (!e.target.reportValidity()) return;
      $('light-bri').value = e.target.valueAsNumber;
      sendLight(false);
    });
    $$('[data-preset]').forEach((b) => b.addEventListener('click', () => {
      const p = (app.state && app.state.presets || []).find((x) => x.name === b.dataset.preset);
      if (!p) return;
      $('light-bri').value = p.brightness; $('out-bri').value = p.brightness;
      $('light-cct').value = p.cct; $('out-cct').textContent = p.cct;
      sendLight(false);
    }));

    $('focus-slider').addEventListener('input', e => previewFocus(e.target.value));
    $('focus-target').addEventListener('input', () => previewFocus());
    $$('[data-focus]').forEach(b => b.addEventListener('click', () => previewFocus(b.dataset.focus)));
    $('btn-focus-read').addEventListener('click', () => requestFocus(false));
    $('btn-focus-send').addEventListener('click', () => requestFocus(true));

    // 位姿
    ['pose-x', 'pose-y', 'pose-z', 'pose-pitch'].forEach((id) => {
      $(id).addEventListener('input', () => {
        app.poseDirty = true;
        $('pose-feedback').textContent = '';
        previewHeights();
      });
    });
    $('btn-pose-send').addEventListener('click', () => sendPose());
    $('btn-pose-current').addEventListener('click', () => {
      const p = poseOf(app.state || {});
      if (p) fillPose(p); else toast('还没有从设备读到位姿', 'warn');
    });
    $$('[data-jog]').forEach((b) => b.addEventListener('click', () => {
      jog(b.dataset.jog, Number(b.dataset.dir));
    }));

    // 关节
    ['joint-base', 'joint-shoulder', 'joint-elbow', 'joint-wrist'].forEach((id) => {
      $(id).addEventListener('input', () => { app.jointDirty = true; });
    });
    $('btn-joint-send').addEventListener('click', async () => {
      const body = {
        base: Number($('joint-base').value), shoulder: Number($('joint-shoulder').value),
        elbow: Number($('joint-elbow').value), wrist: Number($('joint-wrist').value),
        ms: 1500,
      };
      if (Object.values(body).some((v) => !Number.isFinite(v))) {
        toast('关节角必须是数字', 'warn'); return;
      }
      const r = await postSimple('/api/joint', body, '关节角已下发', $('btn-joint-send'));
      if (r && r.ok) app.jointDirty = false;
    });
    $('btn-joint-current').addEventListener('click', () => {
      const j = jointsOf(app.state || {});
      if (!j || j.base === undefined) { toast('还没有关节角数据', 'warn'); return; }
      $('joint-base').value = num(j.base, 0);
      $('joint-shoulder').value = num(j.shoulder, 0);
      $('joint-elbow').value = num(j.elbow, 0);
      $('joint-wrist').value = num(j.wrist, 0);
      app.jointDirty = false;
    });

    // 动作 / 模式
    $('btn-sajiao').addEventListener('click', async () => {
      const b = $('btn-sajiao');
      b.disabled = true;
      b.textContent = '撒娇中…';
      try {
        const r = await api('/api/custom-actions', { method: 'POST', body: { name: 'builtin.sajiao' }, timeout: 75000 });
        const ok = r.ok;
        toast(r.detail || '未收到动作结果', ok ? 'ok' : 'warn');
      } catch (e) { toast(e.message, 'err'); }
      finally { b.disabled = false; b.textContent = '撒娇'; }
    });
    $$('[data-action]').forEach((b) => b.addEventListener('click', () => {
      postSimple('/api/action', { name: b.dataset.action }, `动作 ${b.textContent} 已下发`, b);
    }));
    $$('[data-mode]').forEach((b) => b.addEventListener('click', () => {
      postSimple('/api/mode', { name: b.dataset.mode }, `模式切到「${b.textContent}」`, b);
    }));

    $$('[data-radial]').forEach((b) => b.addEventListener('click', () => adjustRadial(Number(b.dataset.radial))));
    // 急停 / 回零 / 同步
    $('btn-unfollow').addEventListener('click', () =>
      postSimple('/api/tracking/stop', {}, '已停止跟踪', $('btn-unfollow')));
    $('btn-stop').addEventListener('click', async () => {
      const btn = $('btn-stop');
      btn.disabled = true;
      try {
        const r = await api('/api/stop', { method: 'POST', body: {}, timeout: 6000 });
        toast(r.ok ? '已急停' : '急停应答 ERR，检查链路', r.ok ? 'ok' : 'err');
      } catch (e) { toast(e.message, 'err'); }
      finally { btn.disabled = false; }
    });
    $('btn-home').addEventListener('click', () => {
      postSimple('/api/home', {}, '已回零并切到待机', $('btn-home'));
    });
    $('btn-sync').addEventListener('click', async () => {
      const btn = $('btn-sync');
      btn.disabled = true; const old = btn.textContent; btn.textContent = '同步中…';
      try {
        const r = await api('/api/sync', { method: 'POST', body: {}, timeout: 15000 });
        toast(r.ok ? '已回读舵机并同步软位姿' : 'sync 失败（看日志）', r.ok ? 'ok' : 'warn');
      } catch (e) { toast(e.message, 'err'); }
      finally { btn.disabled = false; btn.textContent = old; }
    });

    // 原始命令
    $('btn-cmd-send').addEventListener('click', () => sendRaw());
    $('cmd-input').addEventListener('keydown', (e) => {
      if (e.key === 'Enter') { e.preventDefault(); sendRaw(); }
    });
    $$('[data-cmd]').forEach((b) => b.addEventListener('click', () => sendRaw(b.dataset.cmd)));

    // 大脑
    $('btn-brain-reset').addEventListener('click', async () => {
      try {
        await api('/api/brain/reset', { method: 'POST', body: {} });
        toast('已允许再次尝试云端', 'ok');
        refreshState();
      } catch (e) { toast(e.message, 'err'); }
    });

    // 对话
    $('btn-send').addEventListener('click', sendChat);
    async function switchMode(path, enabled) {
      try {
        const r=await api(path,{method:'POST',body:{enabled}});
        if(!r.ok) toast(r.error||'切换失败','warn');
        refreshState();
      } catch(e){toast(e.message,'err');}
    }
    $('always').onclick=()=>{
      const on=!app.state?.voice?.running;
      if(!on || confirm('持续聆听会将麦克风音频发送至云端识别，并可能触发机械臂动作。现在开启？'))
        switchMode('/api/voice/continuous',on);
    };
    $('reminders').onclick=()=>switchMode('/api/reminders',Boolean(app.state?.reminder_paused || !app.state?.reminders));
    $('posture').onclick=()=>switchMode('/api/calibrate-posture',true);
    $('inspect').onclick=async()=>{try{$('decision').textContent=JSON.stringify(await api('/api/decision'),null,2);}catch(e){toast(e.message,'err');}};
    async function reloadActions(){
      try{
        const data=await api('/api/custom-actions'), box=$('custom-actions');
        box.replaceChildren();
        for(const [name,label] of Object.entries(data)){
          const b=document.createElement('button'); b.textContent=label;
          b.onclick=async()=>{b.disabled=true;try{
            const r=await api('/api/custom-actions',{method:'POST',body:{name},timeout:60000});
            toast(r.detail,r.ok?'ok':'warn');
          }catch(e){toast(e.message,'err');}finally{b.disabled=false;}};
          box.appendChild(b);
        }
        if(!box.children.length) box.textContent='暂无非循环预设';
      }catch(e){toast(e.message,'err');}
    }
    $('reload-actions').onclick=reloadActions;
    reloadActions();
    setInterval(()=>{if(!document.hidden && !$('custom-actions').querySelector('button:disabled')) reloadActions();},15000);
    $('btn-mic').addEventListener('click', toggleMic);
    $('chat-input').addEventListener('keydown', (e) => {
      if (e.key === 'Enter') { e.preventDefault(); sendChat(); }
    });

    // 视频
    $('btn-pause').addEventListener('click', () => {
      app.paused = !app.paused;
      const img = $('stream');
      $('btn-pause').textContent = app.paused ? '继续' : '暂停';
      if (app.paused) {
        img.dataset.dead = '1';
        img.src = 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///ywAAAAAAQABAAACAUwAOw==';
        renderVideo(app.state || {});
      } else {
        reloadStream();
      }
    });
    $('btn-reload').addEventListener('click', () => { app.paused = false; $('btn-pause').textContent = '暂停'; reloadStream(); });
    $('btn-mask-retry').addEventListener('click', () => { app.paused = false; $('btn-pause').textContent = '暂停'; reloadStream(); refreshState(); });
    $('btn-snapshot').addEventListener('click', () => {
      const a = document.createElement('a');
      a.href = withToken(`/snapshot.jpg?t=${Date.now()}`);
      a.download = `lamp-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.jpg`;
      a.click();
      toast('已保存当前画面', 'ok', 1800);
    });
    $('btn-fullscreen').addEventListener('click', () => {
      const w = $('video-wrap');
      if (document.fullscreenElement) document.exitFullscreen();
      else if (w.requestFullscreen) w.requestFullscreen();
    });

    // 日志
    $('log-filter').addEventListener('change', renderLogs);
    $('log-search').addEventListener('input', () => {
      clearTimeout(app.logSearchTimer);
      app.logSearchTimer = setTimeout(renderLogs, 160);
    });
    $('btn-log-pause').addEventListener('click', () => {
      app.logPaused = !app.logPaused;
      $('btn-log-pause').textContent = app.logPaused ? '继续' : '暂停';
      if (!app.logPaused) $('log-list').scrollTop = $('log-list').scrollHeight;
    });
    $('btn-log-clear').addEventListener('click', () => {
      app.logs = [];
      $('log-count').textContent = '0';
      renderLogs();
    });
    $('btn-log-export').addEventListener('click', exportLogs);

    $('quit-all').onclick=async()=>{
      if(!confirm('停止机械臂并退出本次启动的全部服务？'))return;
      $('quit-all').disabled=true;
      try{
        await api('/api/show',{method:'POST',body:{quit:true}});
        const notice=document.createElement('dialog');
        notice.textContent='正在关闭全部服务，可以关闭此页面。';
        notice.style.padding='2rem';
        document.body.append(notice);
        notice.showModal();
      }catch(e){$('quit-all').disabled=false;alert(e.message);}
    };
    // 帮助
    $('btn-help').addEventListener('click', () => $('help').showModal());
    $('help-close').addEventListener('click', () => $('help').close());
    $('help').addEventListener('click', (e) => { if (e.target === $('help')) $('help').close(); });

    // 快捷键
    document.addEventListener('keydown', (e) => {
      const typing = /^(INPUT|TEXTAREA|SELECT)$/.test((e.target && e.target.tagName) || '');
      if (e.key === 'Escape' && $('help').open) $('help').close();
      if (!typing && ['1', '2', '3', '4'].includes(e.key)) {
        switchTab(['control', 'state', 'chat', 'logs'][Number(e.key) - 1]);
      }
    });

    // 视频失败自动重试（MJPEG 连接被摄像头断开时）
    $('stream').addEventListener('error', () => {
      if (app.paused) return;
      $('stream').dataset.dead = '1';
      setTimeout(() => { if (!app.paused) reloadStream(); }, 2000);
    });
  }

  function init() {
    if (!TOKEN) {
      document.body.innerHTML = '<p style="padding:2rem">面板令牌缺失，请重新打开页面。</p>';
      return;
    }
    bind();
    reloadStream();
    if (location.hash) switchTab(location.hash.slice(1));
    window.addEventListener('hashchange', () => switchTab(location.hash.slice(1)));
    setInterval(() => {
      const d = new Date();
      $('clock').textContent = d.toLocaleTimeString('zh-CN', { hour12: false });
    }, 1000);
    refreshState();
    refreshEvents();
    connectWS();
    setInterval(refreshState, 2000);
    setInterval(() => { if (app.wsOk) refreshEvents(); }, 15000);
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
})();
