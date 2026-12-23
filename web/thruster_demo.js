/**
 * Interactive 4-Ducted-Fan Mid-Cone Vector Control Explainer (#thruster-control)
 * Lightweight 2D HTML5 Canvas with IntersectionObserver off-screen pause.
 */

export function initThrusterDemo() {
  const canvas = document.getElementById('thruster-canvas');
  if (!canvas) return;
  const ctx = canvas.getContext('2d');

  const windSlider = document.getElementById('thruster-wind-slider');
  const dirSlider = document.getElementById('thruster-dir-slider');
  const windValEl = document.getElementById('thruster-wind-val');
  const dirValEl = document.getElementById('thruster-dir-val');
  const modeBtns = document.querySelectorAll('.thruster-mode-btn');
  const readoutEl = document.getElementById('thruster-readout');

  // 4 orthogonal ducts at 45, 135, 225, 315 deg (matching B07_MidCone_Thruster_Ring_v6)
  const DUCTS = [
    { id: 'T1', label: 'T1 (45°)',  deg: 45,  rad: Math.PI * 0.25 },
    { id: 'T2', label: 'T2 (135°)', deg: 135, rad: Math.PI * 0.75 },
    { id: 'T3', label: 'T3 (225°)', deg: 225, rad: Math.PI * 1.25 },
    { id: 'T4', label: 'T4 (315°)', deg: 315, rad: Math.PI * 1.75 },
  ];

  const state = {
    mode: 'wind6',       // wind6 | moveX | moveY | locked
    windMs: 10.8,        // m/s (Beaufort 6 ~ 10.8 m/s)
    dirDeg: 35,          // wind / disturbance direction (deg)
    locked: false,
    bladeAngles: [0, 0.7, 1.4, 2.1],
    tSmooth: [0, 0, 0, 0],
    visible: true,
  };

  function setMode(mode) {
    state.mode = mode;
    modeBtns.forEach((b) => b.classList.toggle('active', b.dataset.mode === mode));
    if (mode === 'wind6') {
      state.locked = false;
      state.windMs = 10.8;
      state.dirDeg = 35;
    } else if (mode === 'moveX') {
      state.locked = false;
      state.windMs = 9.0;
      state.dirDeg = 180; // push +X
    } else if (mode === 'moveY') {
      state.locked = false;
      state.windMs = 9.0;
      state.dirDeg = 270; // push +Y
    } else if (mode === 'locked') {
      state.locked = true;
      state.windMs = 0.0;
    }
    if (windSlider) windSlider.value = String(state.windMs);
    if (dirSlider) dirSlider.value = String(state.dirDeg);
    syncLabels();
  }

  function syncLabels() {
    if (windValEl) {
      const bf = state.windMs < 0.5 ? '0 级 (断电停转)'
        : state.windMs < 5.5 ? '3 级微风'
        : state.windMs < 8.0 ? '4 级和风'
        : state.windMs < 10.8 ? '5 级清风'
        : '6 级强风';
      windValEl.textContent = `${state.windMs.toFixed(1)} m/s · ${bf}`;
    }
    if (dirValEl) dirValEl.textContent = `${Math.round(state.dirDeg)}°`;
  }

  modeBtns.forEach((btn) => {
    btn.addEventListener('click', () => setMode(btn.dataset.mode));
  });
  windSlider?.addEventListener('input', (e) => {
    state.windMs = parseFloat(e.target.value) || 0;
    state.locked = state.windMs < 0.05;
    modeBtns.forEach((b) => b.classList.remove('active'));
    syncLabels();
  });
  dirSlider?.addEventListener('input', (e) => {
    state.dirDeg = parseFloat(e.target.value) || 0;
    if (state.locked) {
      state.locked = false;
      if (state.windMs < 1) {
        state.windMs = 8.0;
        if (windSlider) windSlider.value = '8.0';
      }
    }
    modeBtns.forEach((b) => b.classList.remove('active'));
    syncLabels();
  });

  // Compute aerodynamic drag force on 66-hole perforated Ø580 funnel: F_drag = 0.5 * rho * Cd * A_eff * v^2
  // Effective Cd*A ~ 0.145 m^2 => at 10.8 m/s -> ~10.4 N (well within 15 N 4-duct peak!)
  function computeTargets() {
    if (state.locked || state.windMs < 0.05) {
      return { fx: 0, fy: 0, fMag: 0, ducts: [0, 0, 0, 0], windFx: 0, windFy: 0 };
    }
    const rad = (state.dirDeg * Math.PI) / 180;
    const fWind = Math.min(14.8, 0.5 * 1.225 * 0.148 * state.windMs * state.windMs);
    const windFx = fWind * Math.cos(rad);
    const windFy = fWind * Math.sin(rad);
    // Required net control thrust opposes wind force
    const fx = -windFx;
    const fy = -windFy;
    // Orthogonal mixing: each duct radial unit vector u_i = (cos(a_i), sin(a_i))
    // Positive T_i means duct pushes funnel INWARD (-u_i), blowing air OUTWARD (+u_i)
    // Wait: sum(-T_i * u_i) = (fx, fy) => T_i = -0.5 * (fx * cos(a_i) + fy * sin(a_i))
    const ducts = DUCTS.map((d) => {
      const val = -0.5 * (fx * Math.cos(d.rad) + fy * Math.sin(d.rad));
      return Math.max(-4.5, Math.min(4.5, val));
    });
    return { fx, fy, fMag: Math.hypot(fx, fy), ducts, windFx, windFy };
  }

  function drawArrow(x1, y1, x2, y2, color, width = 3, head = 10) {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const len = Math.hypot(dx, dy);
    if (len < 4) return;
    const ang = Math.atan2(dy, dx);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2 - Math.cos(ang) * head * 0.7, y2 - Math.sin(ang) * head * 0.7);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(x2, y2);
    ctx.lineTo(x2 - Math.cos(ang - 0.42) * head, y2 - Math.sin(ang - 0.42) * head);
    ctx.lineTo(x2 - Math.cos(ang + 0.42) * head, y2 - Math.sin(ang + 0.42) * head);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  let lastTs = performance.now();
  function render(now) {
    requestAnimationFrame(render);
    if (!state.visible) {
      lastTs = now;
      return;
    }
    const dt = Math.min(0.05, Math.max(0.001, (now - lastTs) / 1000));
    lastTs = now;

    const W = canvas.width;
    const H = canvas.height;
    const cx = W * 0.5;
    const cy = H * 0.52;
    const R_rim = Math.min(W, H) * 0.34;
    const R_ring = R_rim * 0.48;
    const R_duct = R_rim * 0.81;

    const tgt = computeTargets();
    for (let i = 0; i < 4; i++) {
      state.tSmooth[i] += (tgt.ducts[i] - state.tSmooth[i]) * Math.min(1, dt * 10);
      const rpmNorm = Math.abs(state.tSmooth[i]) / 4.5;
      const spinDir = state.tSmooth[i] >= 0 ? 1 : -1;
      // Alternating base chirality on opposite pairs to cancel reaction torque
      const chirality = (i % 2 === 0 ? 1 : -1);
      if (rpmNorm > 0.015) {
        state.bladeAngles[i] += spinDir * chirality * (6 + rpmNorm * 28) * dt;
      }
    }

    // Background
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#0d1626';
    ctx.fillRect(0, 0, W, H);

    // Subtle polar grid
    ctx.strokeStyle = 'rgba(148,163,184,0.12)';
    ctx.lineWidth = 1;
    [R_rim * 0.5, R_rim, R_rim * 1.28].forEach((r) => {
      ctx.beginPath();
      ctx.arc(cx, cy, r, 0, Math.PI * 2);
      ctx.stroke();
    });
    ctx.beginPath();
    ctx.moveTo(cx - R_rim * 1.38, cy); ctx.lineTo(cx + R_rim * 1.38, cy);
    ctx.moveTo(cx, cy - R_rim * 1.38); ctx.lineTo(cx, cy + R_rim * 1.38);
    ctx.stroke();

    // Axis labels
    ctx.fillStyle = '#64748b';
    ctx.font = '600 11px system-ui, sans-serif';
    ctx.fillText('+X', cx + R_rim * 1.32, cy - 6);
    ctx.fillText('+Y', cx + 6, cy - R_rim * 1.28);

    // Wind gust streamlines in background when active
    if (!state.locked && state.windMs >= 0.5) {
      const wRad = (-state.dirDeg * Math.PI) / 180; // canvas Y is down, so negate for standard math +Y up
      const wx = Math.cos(wRad);
      const wy = Math.sin(wRad);
      const px = -wy;
      const py = wx;
      const shift = ((now * 0.06 * state.windMs) % 60) - 30;
      ctx.save();
      ctx.strokeStyle = 'rgba(251, 146, 60, 0.34)';
      ctx.lineWidth = 1.6;
      for (let k = -2; k <= 2; k++) {
        const ox = cx + px * k * 42 - wx * (R_rim * 1.35 - shift);
        const oy = cy + py * k * 42 - wy * (R_rim * 1.35 - shift);
        drawArrow(ox, oy, ox + wx * 48, oy + wy * 48, 'rgba(251,146,60,0.45)', 1.8, 7);
      }
      ctx.restore();
    }

    // Ø580 Perforated Funnel Cone (top-down silhouette)
    const grad = ctx.createRadialGradient(cx, cy, R_rim * 0.12, cx, cy, R_rim);
    grad.addColorStop(0, '#475569');
    grad.addColorStop(0.55, '#334155');
    grad.addColorStop(1, '#1e293b');
    ctx.beginPath();
    ctx.arc(cx, cy, R_rim, 0, Math.PI * 2);
    ctx.fillStyle = grad;
    ctx.fill();
    ctx.strokeStyle = '#f59e0b';
    ctx.lineWidth = 2.5;
    ctx.stroke();

    // 66-hole perforated vents (2 concentric rings for clean visual cue)
    ctx.fillStyle = '#0f172a';
    [0.64, 0.84].forEach((rf, ringIdx) => {
      const nH = ringIdx === 0 ? 16 : 24;
      for (let h = 0; h < nH; h++) {
        const a = (h / nH) * Math.PI * 2;
        ctx.beginPath();
        ctx.arc(cx + Math.cos(a) * R_rim * rf, cy + Math.sin(a) * R_rim * rf, 3.3, 0, Math.PI * 2);
        ctx.fill();
      }
    });

    // Mid-cone green mounting ring (B07)
    ctx.beginPath();
    ctx.arc(cx, cy, R_ring, 0, Math.PI * 2);
    ctx.strokeStyle = '#10b981';
    ctx.lineWidth = 6;
    ctx.stroke();

    // 4 Radial arms + Ducted Thrusters + Spinning Impellers + Airflow Plumes
    DUCTS.forEach((d, idx) => {
      // Canvas Y is inverted relative to +Y up
      const ca = Math.cos(d.rad);
      const sa = -Math.sin(d.rad);
      const x0 = cx + ca * R_ring;
      const y0 = cy + sa * R_ring;
      const xd = cx + ca * R_duct;
      const yd = cy + sa * R_duct;

      // Support arm
      ctx.strokeStyle = '#059669';
      ctx.lineWidth = 5;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(xd, yd);
      ctx.stroke();

      const tVal = state.tSmooth[idx];
      const absT = Math.abs(tVal);

      // Airflow jet plume (if tVal > 0, pushes inward -> blows OUTWARD along +u; if tVal < 0, blows INWARD along -u)
      if (absT > 0.12) {
        const blowDir = tVal > 0 ? 1 : -1;
        const plumeLen = 18 + (absT / 4.5) * 46;
        const pGrad = ctx.createLinearGradient(
          xd + ca * blowDir * 12, yd + sa * blowDir * 12,
          xd + ca * blowDir * (12 + plumeLen), yd + sa * blowDir * (12 + plumeLen)
        );
        pGrad.addColorStop(0, tVal > 0 ? 'rgba(56, 189, 248, 0.72)' : 'rgba(167, 139, 250, 0.65)');
        pGrad.addColorStop(1, 'rgba(56, 189, 248, 0.0)');
        ctx.save();
        ctx.translate(xd, yd);
        ctx.rotate(Math.atan2(sa, ca));
        ctx.beginPath();
        ctx.moveTo(blowDir * 10, -10);
        ctx.lineTo(blowDir * (12 + plumeLen), -20);
        ctx.lineTo(blowDir * (12 + plumeLen), 20);
        ctx.lineTo(blowDir * 10, 10);
        ctx.closePath();
        ctx.fillStyle = pGrad;
        ctx.fill();
        ctx.restore();
      }

      // Duct shroud (top-down view + mini rotor preview inset right on the duct)
      ctx.save();
      ctx.translate(xd, yd);
      ctx.rotate(Math.atan2(sa, ca));
      // Green duct cylinder body
      ctx.fillStyle = '#047857';
      ctx.strokeStyle = '#34d399';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.roundRect(-10, -21, 20, 42, 4);
      ctx.fill();
      ctx.stroke();

      // Animated spinning impeller disc inside duct (shows blades sweeping across the duct opening)
      const phase = state.bladeAngles[idx];
      ctx.strokeStyle = absT > 0.12 ? '#fbbf24' : '#94a3b8';
      ctx.lineWidth = 2.4;
      for (let b = 0; b < 4; b++) {
        const by = Math.sin(phase + (b * Math.PI) / 2) * 16;
        ctx.beginPath();
        ctx.moveTo(-4, by);
        ctx.lineTo(4, by);
        ctx.stroke();
      }
      ctx.restore();

      // Circular front-view mini spinner badge next to duct so blade rotation is unmistakable
      const bx = cx + ca * (R_rim * 1.15);
      const by = cy + sa * (R_rim * 1.15);
      ctx.save();
      ctx.translate(bx, by);
      ctx.beginPath();
      ctx.arc(0, 0, 17, 0, Math.PI * 2);
      ctx.fillStyle = '#0f172a';
      ctx.fill();
      ctx.strokeStyle = absT > 0.12 ? '#34d399' : '#475569';
      ctx.lineWidth = 2;
      ctx.stroke();
      // 5 spinning blades
      ctx.rotate(state.bladeAngles[idx]);
      ctx.fillStyle = absT > 0.12 ? '#fbbf24' : '#64748b';
      for (let k = 0; k < 5; k++) {
        ctx.rotate((Math.PI * 2) / 5);
        ctx.beginPath();
        ctx.ellipse(7.5, 0, 6.5, 2.3, 0.25, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.beginPath();
      ctx.arc(0, 0, 3.5, 0, Math.PI * 2);
      ctx.fillStyle = '#e2e8f0';
      ctx.fill();
      ctx.restore();

      // Duct label + live thrust badge
      ctx.fillStyle = '#e2e8f0';
      ctx.font = '700 11px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(d.id, bx, by - 22);
      ctx.fillStyle = absT > 0.12 ? (tVal > 0 ? '#7dd3fc' : '#c4b5fd') : '#64748b';
      ctx.font = '600 11px ui-monospace, monospace';
      ctx.fillText(`${tVal >= 0 ? '+' : ''}${tVal.toFixed(1)} N`, bx, by + 30);
    });

    // Center Latch Housing (B01_v2 blue hub + status LED ring)
    ctx.beginPath();
    ctx.arc(cx, cy, R_rim * 0.20, 0, Math.PI * 2);
    ctx.fillStyle = '#1d4ed8';
    ctx.fill();
    ctx.strokeStyle = state.locked ? '#22c55e' : '#ef4444';
    ctx.lineWidth = 3.5;
    ctx.stroke();

    // Resultant Net Thrust Vector (Emerald) & Wind Vector (Orange) from Center
    if (tgt.fMag > 0.2) {
      const scale = 7.5;
      drawArrow(cx, cy, cx + tgt.windFx * scale, cy - tgt.windFy * scale, '#fb923c', 3, 10);
      drawArrow(cx, cy, cx + tgt.fx * scale, cy - tgt.fy * scale, '#34d399', 3.5, 11);
    }

    // Center status text
    ctx.textAlign = 'center';
    ctx.fillStyle = '#f8fafc';
    ctx.font = '700 11px system-ui, sans-serif';
    ctx.fillText(state.locked ? '已锁止' : '对中', cx, cy + 4);

    // Top-left Legend
    ctx.textAlign = 'left';
    ctx.font = '600 11.5px system-ui, sans-serif';
    ctx.fillStyle = '#fb923c';
    ctx.fillText('● 橙箭：阵风/侧向扰动力', 14, 22);
    ctx.fillStyle = '#34d399';
    ctx.fillText('● 绿箭：4 涵道合成抗风推力', 14, 40);
    ctx.fillStyle = '#7dd3fc';
    ctx.fillText('● 蓝焰：涵道喷流方向（+外吹推内 / -反吹拉外）', 14, 58);

    // Update telemetry readout DOM (throttled visually by text equality)
    if (readoutEl) {
      const powerText = state.locked || tgt.fMag < 0.2
        ? '<span style="color:#4ade80;font-weight:700;">已入锁 · 全面断电 (0 W)</span>'
        : `<span style="color:#38bdf8;font-weight:700;">主动纠偏中 · 合推力 ${tgt.fMag.toFixed(1)} N</span>`;
      const html = `
        <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;">
          <span>实时混控状态</span>${powerText}
        </div>
        <div style="display:grid;grid-template-columns:repeat(4,1fr);gap:6px;text-align:center;">
          ${DUCTS.map((d, i) => {
            const tv = state.tSmooth[i];
            const rpm = Math.round((Math.abs(tv) / 4.5) * 14500);
            const dir = Math.abs(tv) < 0.12 ? '停转' : (tv > 0 ? '正转外吹' : '反转内吹');
            return `<div style="background:rgba(15,23,42,0.85);border:1px solid #334155;border-radius:6px;padding:6px 4px;">
              <div style="font-weight:700;color:#f8fafc;font-size:12px;">${d.id}</div>
              <div style="color:${Math.abs(tv) > 0.12 ? '#fbbf24' : '#64748b'};font-size:11.5px;font-family:ui-monospace,monospace;">${tv >= 0 ? '+' : ''}${tv.toFixed(1)} N</div>
              <div style="color:#94a3b8;font-size:10.5px;">${rpm} RPM · ${dir}</div>
            </div>`;
          }).join('')}
        </div>`;
      if (readoutEl._lastHtml !== html) {
        readoutEl.innerHTML = html;
        readoutEl._lastHtml = html;
      }
    }
  }

  // Pause animation when off-screen
  if ('IntersectionObserver' in window) {
    const io = new IntersectionObserver((entries) => {
      state.visible = entries[0]?.isIntersecting ?? true;
    }, { threshold: 0.05 });
    io.observe(canvas);
  }

  setMode('wind6');
  requestAnimationFrame(render);
}
