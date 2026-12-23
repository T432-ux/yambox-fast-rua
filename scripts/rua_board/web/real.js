import { $, all, screen, state, t, esc, icon } from './shared.js';

const roles = ['top', 'left', 'right'];
const title = (id) => ({
  top: t('顶视', 'Overhead'), left: t('左腕', 'Left wrist'), right: t('右腕', 'Right wrist'),
})[id];
const depthLabel = () => t('深度', 'Depth');
const palette = [[250, 200, 78], [85, 210, 151], [25, 166, 197], [44, 99, 191], [60, 42, 119]];
const extent = (role) => role === 'top' ? [0.3, 1.8] : [0.05, 1];

function paletteTable(role, scale) {
  const [low, high] = extent(role);
  const out = new Uint8ClampedArray(4 * 65536);
  out.set([8, 15, 26, 255]);
  for (let i = 1; i < 65536; i++) {
    const s = Math.min(4, Math.max(0, 4 * (i * scale - low) / (high - low)));
    const a = Math.min(3, Math.floor(s)), f = s - a;
    for (let j = 0; j < 3; j++) out[i * 4 + j] = (1 - f) * palette[a][j] + f * palette[a + 1][j];
    out[4 * i + 3] = 255;
  }
  return new Uint32Array(out.buffer);
}

async function decode(raw) {
  const n = new DataView(raw).getUint32(0);
  const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(raw, 4, n)));
  let offset = n + 4;
  const jobs = roles.map(async (role) => {
    const c = meta.cameras[role];
    const color = new Uint8Array(raw, offset, c.jpeg);
    const depth = new Uint8Array(raw, offset + c.jpeg, c.z16);
    offset += c.jpeg + c.z16;
    if (!c.jpeg) return;
    if (c.z16) {
      const stream = new Blob([depth]).stream().pipeThrough(new DecompressionStream('deflate'));
      const bytes = await new Response(stream).arrayBuffer();
      if (bytes.byteLength !== c.width * c.height * 2) throw Error('Invalid Z16');
      c.z = new Uint16Array(bytes);
    }
    c.bitmap = await createImageBitmap(new Blob([color], { type: 'image/jpeg' }));
    if (c.bitmap.width !== c.width || c.bitmap.height !== c.height) throw Error('Invalid RGB');
  });
  await Promise.all(jobs);
  return meta;
}

function reasonText(why) {
  const whyText = {
    teleop: t('现场遥操作中', 'Teleoperation active'),
    recording: t('现场采集中', 'Recording active'),
    deploying: t('现场任务运行中', 'Deployment active'),
    occupied: t('原采集台已连接', 'Station connected'),
    other_owner: t('有其他进程正在使用相机', 'Another process is using the cameras'),
    camera_missing: t('未找到标定对应的三台 D405', 'Could not match all three calibrated D405s'),
  };
  const text = whyText[why] || t('等待相机就绪', 'Waiting for cameras');
  return ['camera_missing', 'other_owner'].includes(why) ? text :
    text + t('，共享彩色预览。原会话结束后自动接入深度。', '. Sharing RGB previews until the station releases the cameras.');
}

function view(kind) {
  return `<div class="yam-view yam-${kind}">
    <div class="yam-plane" hidden><canvas hidden></canvas><div class="yam-cross" hidden></div></div>
    <span class="yam-caption">${kind === 'rgb' ? 'RGB' : depthLabel() + ' · Z16'}</span>
    <div class="yam-wait">${icon(kind === 'rgb' ? 'camera' : 'layers', 26)}<span>—</span></div>
  </div>`;
}

function panel(role) {
  const limits = extent(role).map((v) => v * 1000);
  return `<section class="panel yam-card" data-cam="${role}">
    <div class="panel-head"><div class="row"><h2>${title(role)}</h2><small class="yam-size"></small></div>
      <button type="button" class="plain icon-only yam-expand" title="${t('放大', 'Expand')}" aria-label="${t('放大', 'Expand')} ${title(role)}">${icon('full', 16)}</button>
    </div>
    <div class="yam-pair">${view('rgb')}${view('depth')}</div>
      <div class="yam-legend"><span>≤${limits[0]}</span><i></i><span>≥${limits[1]} mm</span>
      <span class="yam-valid"></span></div>
  </section>`;
}

function renderImage(root, c, role, tables) {
  const hasRgb = Boolean(c?.bitmap), hasDepth = Boolean(c?.z);
  for (const [kind, show] of [['rgb', hasRgb], ['depth', hasDepth]]) {
    const box = $('.yam-' + kind, root), canvas = $('canvas', box);
    canvas.hidden = !show;
    canvas.parentElement.hidden = !show;
    $('.yam-wait', box).hidden = show;
    if (!show) {
      $('.yam-wait span', box).textContent = c?.error ? t('暂无画面', 'Unavailable')
        : hasRgb ? t('等待深度流', 'Waiting for depth') : t('等待连接', 'Waiting for connection');
      canvas.width = 0;
      continue;
    }
    if (canvas.width !== c.width || canvas.height !== c.height) {
      canvas.width = c.width;
      canvas.height = c.height;
    }
    const ctx = canvas.getContext('2d', { alpha: false });
    if (kind === 'rgb') {
      ctx.drawImage(c.bitmap, 0, 0);
      c.bitmap.close();
      delete c.bitmap;
    } else {
      if (tables[role]?.scale !== c.scale) {
        tables[role] = { scale: c.scale, table: paletteTable(role, c.scale), image: ctx.createImageData(c.width, c.height) };
      }
      const { table, image } = tables[role], pixels = new Uint32Array(image.data.buffer);
      for (let k = 0; k < pixels.length; k++) pixels[k] = table[c.z[k]];
      ctx.putImageData(image, 0, 0);
    }
  }
  $('.yam-size', root).textContent = hasRgb ? `${c.width} × ${c.height}` : 'D405';
  $('.yam-legend', root).hidden = !hasDepth;
  $('.yam-valid', root).textContent = hasDepth
    ? t('覆盖 ', 'Coverage ') + (100 * c.valid / c.z.length).toFixed(1) + '%' : '';
}

export function real() {
  if (!state.data.yambox02) {
    screen.innerHTML = `<div class="page-wrap yam-off"><div class="panel">
      ${icon('camera', 32)}<h1>yambox02</h1><p>${t('当前操作台未启用真机观测。请在已配好 SSH 的本机核对标定，再启用相机页面。', 'Camera access is disabled. Verify calibration on the SSH-configured workstation, then start with camera access.')}</p>
      <pre>python3 -m yambox02.station\nbash Start-RUA.sh --yambox02</pre>
      <p>${t('只读接入三路彩色和深度。此页面不提供运动控制。', 'Read-only access to three RGB-D streams. No motion control.')}</p>
    </div></div>`;
    return;
  }
  const panels = {}, tables = {};
  let current, latestPacket, timer, watchdog, controller, generation = 0, stamps = [];
  let active = true, paused = false, disposed = false, expanded = '';
  screen.innerHTML = `<div class="page-wrap yam" data-mode="both">
    <div class="page-title"><div><h1>yambox02 <span class="yam-device">RealSense D405 × 3</span></h1>
      <p id="yam-metrics" aria-live="off"></p></div>
      <div class="yam-controls">
        <div class="seg">${[['both', t('彩色 + 深度', 'RGB + depth')], ['rgb', t('彩色', 'RGB')], ['depth', depthLabel()]]
          .map(([k, name]) => `<button data-view="${k}" class="${k === 'both' ? 'on' : ''}" aria-pressed="${k === 'both'}">${name}</button>`).join('')}</div>
        <button id="yam-bright" aria-pressed="false" title="${t('仅调亮显示，不改变相机设置与原始数据', 'Display only. No camera or data changes.')}">${icon('image', 15)}${t('提亮', 'Brighten')}</button>
        <button id="yam-hold" disabled></button><button id="yam-connect"></button>
      </div>
    </div>
    <div id="yam-status" role="status"><i></i><span></span></div>
    <div class="yam-grid">${roles.map(panel).join('')}</div>
    <div class="yam-inspect panel">${icon('target', 19)}<strong>${t('取点测距', 'Inspect')}</strong>
      <output id="yam-point"></output><button id="yam-clear" class="plain small" hidden>${t('清除', 'Clear')}</button>
      <button id="yam-save" class="small" hidden>${icon('save', 15)}${t('保存帧组', 'Save frames')}</button>
    </div>
    <div class="yam-notes"><span>${t('D405 理想范围 70–500 mm。黑色表示无深度。三机未做硬件同步。', 'D405 ideal range 70–500 mm. Black means no return. No hardware sync between cameras.')}</span>
      <span>${esc(state.data.yambox02.replace('yambox02_', ''))} · ${t('顶视已标定，双腕外参待复核', 'Overhead calibrated, wrist extrinsics unverified')}</span>
    </div>
  </div>`;
  const page = $('.yam'), status = $('#yam-status'), metrics = $('#yam-metrics');
  const hold = $('#yam-hold'), connect = $('#yam-connect'), output = $('#yam-point'), clear = $('#yam-clear');
  const save = $('#yam-save'), bright = $('#yam-bright');
  function message(mode, text) {
    status.dataset.state = mode;
    $('span', status).textContent = text;
  }
  function buttons() {
    hold.disabled = !current;
    save.hidden = !paused || !latestPacket;
    hold.innerHTML = paused ? icon('play', 14) + t('继续实时', 'Resume') : icon('pause', 14) + t('定格', 'Freeze');
    connect.innerHTML = active ? icon('stop', 14) + t('断开预览', 'Disconnect') : icon('link') + t('连接相机', 'Connect');
    connect.classList.toggle('primary', !active);
  }
  function point(role, x, y) {
    for (const key of roles) {
      for (const el of all('.yam-cross', panels[key])) {
        el.hidden = key !== role || $('canvas', el.parentElement).hidden;
        if (!el.hidden) {
          const c = current.cameras[key];
          el.style.left = (100 * (x + .5) / c.width) + '%';
          el.style.top = (100 * (y + .5) / c.height) + '%';
        }
      }
    }
    clear.hidden = !role;
    output.classList.remove('outside');
    if (!role) {
      output.textContent = t('点图定格，读取该像素沿光轴的深度。', 'Click to freeze and read depth along the optical axis.');
      return;
    }
    const c = current.cameras[role], raw = c.z?.[y * c.width + x];
    const dist = !c.z ? t('当前只有彩色预览', 'RGB preview only') :
      raw ? (raw * c.scale * 1000).toFixed(1) + ' mm' : t('此处无有效深度', 'No valid return');
    const mm = Math.round(raw * c.scale * 10000) / 10;
    const outside = raw && (mm < 70 || mm > 500);
    output.classList.toggle('outside', Boolean(outside));
    output.textContent = `${title(role)}  (${x}, ${y})   ·   ${dist}`
      + (outside ? t('（超出理想范围，仅供参考）', ' (Outside ideal range)') : '')
      + (c.z ? `   ·   RGB #${c.rgb_n} / Z16 #${c.depth_n}` : '');
  }
  function reset() {
    current = null;
    latestPacket = null;
    stamps = [];
    for (const role of roles) renderImage(panels[role], null, role, tables);
    metrics.textContent = t('彩色 0/3　深度 0/3', 'RGB 0/3　Depth 0/3');
    point();
    buttons();
  }
  function interrupt() {
    generation++;
    clearTimeout(timer);
    clearTimeout(watchdog);
    controller?.abort();
  }
  function freeze() {
    interrupt();
    paused = true;
    buttons();
    message('idle', t('已定格，当前画面不会更新。', 'Frozen. The image will not update.'));
    metrics.textContent = metrics.textContent.split(' · ')[0];
  }
  function show(data) {
    current = data;
    const cams = Object.values(data.cameras), n = cams.filter(c => c.jpeg).length, m = cams.filter(c => c.z).length;
    for (const role of roles) renderImage(panels[role], data.cameras[role], role, tables);
    const now = performance.now();
    stamps = stamps.filter(x => now - x < 2400);
    stamps.push(now);
    const fps = now - stamps[0] > 600 ? ((stamps.length - 1) * 1000 / (now - stamps[0])).toFixed(1) : '—';
    page.classList.toggle('shared', data.source === 'preview' && n > 0);
    metrics.textContent = t('彩色', 'RGB') + ` ${n}/3　${depthLabel()} ${m}/3 · ${fps} fps`;
    if (data.reason && cams.some(c => c.error === 'stale_preview')) {
      message('waiting', t('采集台预览停止更新，已隐藏停滞的画面。', 'Station preview stopped updating. Stale images are hidden.'));
    } else if (data.reason) message('waiting', reasonText(data.reason));
    else if (m < 3) message('waiting', t('部分相机缺帧，已隐藏对应画面。', 'Missing streams are hidden.'));
    else if (cams.some(c => !c.valid)) message('waiting', t('深度流已连接，部分相机暂时没有有效距离。', 'Depth connected. Some cameras have no valid returns.'));
    else message('live', t('实时观测中，三路深度均已对齐各自的彩色画面。', 'Live. Each depth stream is aligned to its own RGB image.'));
    hold.disabled = !n;
  }
  async function poll(key) {
    if (key !== generation || !active || paused || disposed || document.hidden) return;
    const start = performance.now();
    const request = controller = new AbortController();
    const timeout = setTimeout(() => request.abort(), current ? 3500 : 20000);
    let delay = 2500;
    try {
      const response = await fetch('/work/yambox02/frame', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}',
        signal: request.signal, cache: 'no-store',
      });
      if (!response.ok) throw Error((await response.json()).error);
      const packet = await response.arrayBuffer();
      const data = await decode(packet);
      if (key !== generation || data.time_ns === current?.time_ns) {
        Object.values(data.cameras).forEach(c => c.bitmap?.close());
        delay = 25;
        return;
      }
      latestPacket = packet;
      show(data);
      if (state.data.offline) {
        paused = true;
        hold.hidden = connect.hidden = true;
        buttons();
        metrics.textContent = metrics.textContent.split(' · ')[0];
        message('idle', t('离线样例，当前为已保存的帧组。点击画面取点测距。', 'Saved frames. Click to inspect depth. No live camera connection.'));
        return;
      }
      clearTimeout(watchdog);
      watchdog = setTimeout(() => {
        reset();
        message('error', t('画面超时，正在重新连接…', 'Stale images cleared. Reconnecting…'));
      }, 1800);
      const cadence = data.source === 'preview' ? 172 : 70;
      delay = stamps.length === 1 ? cadence : Math.max(0, cadence - (performance.now() - start));
    } catch (err) {
      if (key !== generation) return;
      clearTimeout(watchdog);
      reset();
      message('error', t('相机连接未就绪，自动重试中。', 'Unable to connect. Retrying. ') + (err.name === 'AbortError' ? '' : err.message));
    } finally {
      clearTimeout(timeout);
      if (key === generation) timer = setTimeout(() => poll(key), delay);
    }
  }
  function restart() {
    interrupt();
    paused = false;
    reset();
    if (!active || document.hidden) {
      message('idle', t('预览已断开', 'Disconnected'));
      return;
    }
    message('idle', state.data.offline ? t('正在读取已保存的帧组…', 'Reading saved frames…')
      : t('正在连接 yambox02 并核对相机…', 'Connecting to yambox02 and verifying cameras…'));
    poll(generation);
  }
  function expand(id) {
    expanded = expanded === id ? '' : id;
    page.classList.toggle('expanded', !!expanded);
    for (const role of roles) {
      panels[role].hidden = !!expanded && role !== expanded;
      const btn = $('.yam-expand', panels[role]);
      btn.innerHTML = icon(expanded ? 'columns' : 'full', 16);
      btn.title = expanded ? t('返回三视角', 'Show all views') : t('放大', 'Expand');
      btn.setAttribute('aria-label', btn.title + ' ' + title(role));
    }
  }
  function visibility() { if (!paused) restart(); }
  function escape(e) { if (e.key === 'Escape' && expanded && !$('#modal')?.open) expand(expanded); }
  for (const role of roles) {
    const card = panels[role] = $(`[data-cam="${role}"]`);
    $('.yam-expand', card).onclick = () => expand(role);
    for (const canvas of all('canvas', card)) {
      canvas.onclick = (e) => {
        if (!current || canvas.hidden) return;
        const r = canvas.getBoundingClientRect();
        const x = Math.min(canvas.width - 1, Math.max(0, Math.floor((e.clientX - r.left) * canvas.width / r.width)));
        const y = Math.min(canvas.height - 1, Math.max(0, Math.floor((e.clientY - r.top) * canvas.height / r.height)));
        if (!paused) freeze();
        point(role, x, y);
      };
    }
  }
  for (const btn of all('[data-view]', page)) btn.onclick = () => {
    page.dataset.mode = btn.dataset.view;
    for (const other of all('[data-view]', page)) {
      other.classList.toggle('on', other === btn);
      other.setAttribute('aria-pressed', String(other === btn));
    }
  };
  connect.onclick = () => { active = !active; restart(); };
  hold.onclick = () => paused ? restart() : freeze();
  clear.onclick = () => point();
  bright.onclick = () => {
    const on = page.classList.toggle('brighter');
    bright.setAttribute('aria-pressed', String(on));
  };
  save.onclick = () => {
    if (!paused || !latestPacket) return;
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([latestPacket], { type: 'application/octet-stream' }));
    a.download = `yambox02-${current.source}-${Math.floor(current.time_ns / 1e6)}.rgbd`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 15000);
  };
  document.addEventListener('visibilitychange', visibility);
  document.addEventListener('keydown', escape);
  restart();
  return () => {
    disposed = true;
    interrupt();
    document.removeEventListener('visibilitychange', visibility);
    document.removeEventListener('keydown', escape);
  };
}
