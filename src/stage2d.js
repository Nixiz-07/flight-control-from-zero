/* 2D fallback of the film stage (no WebGL, or ?nogl in the URL): the same state and the same chapter overlays as
   K.stage3d (src/stage3d.js), drawn as an inline SVG in one of three orthographic views:
     rear (from behind: right is right, up is up), side (from the right: forward is right), top (from above: forward is up).
   The view follows the camera of the state (cel > 1 -> top; caz ≈ π/2 -> side; else rear) unless st.v2 names one.
   One SVG unit = one CSS pixel, so text keeps its size on a phone.  Same interface as K.stage3d:
   K.stage2d(host, o) -> { draw(dt, st), project(target), legend(st), landH(), dispose(), kind: '2d' } */
(function () {
  const PI = Math.PI;
  const NS = 'http://www.w3.org/2000/svg';
  K.stage2d = function (host, o) {
    o = Object.assign({ phys: {}, kf: 0.028, overlays: {}, legends: {}, offset: true }, o || {});
    const P = Object.assign({ m: 2.74, twr: 1.95 }, o.phys), W = P.m * K.g, F1 = P.twr * W / 4, HOV = W / 4, KF = o.kf;
    const LEG = Object.assign({}, K.STAGE_LEGENDS, o.legends);
    const OV = o.overlays || {};
    const GROUND = K.STAGE_GROUND, opOf = K.stageOp, valOf = K.stageVal;
    const MOT = K.X500.motors;
    const svg = document.createElementNS(NS, 'svg'); svg.setAttribute('class', 'stg-2d'); host.appendChild(svg);
    const ck = k => ({ acc: 'accent', accent: 'accent', b: 'b', warn: 'warn', bad: 'bad', ink: 'ink', ok: 'ok', soft: 'soft' }[k] || 'accent');
    /* body rotation (three.js order 'YZX' = Ry(-yaw) Rz(pitch) Rx(roll)) acting on three-frame vectors [X fwd, Y up, Z right] */
    function rotM(st) {
      const r = K.rad(st.roll), p = K.rad(st.pitch), y = -K.rad(st.yaw);
      const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
      const Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]], Rz = [[cp, -sp, 0], [sp, cp, 0], [0, 0, 1]], Ry = [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]];
      const mul = (A, B) => A.map((row, i) => [0, 1, 2].map(j => row[0] * B[0][j] + row[1] * B[1][j] + row[2] * B[2][j]));
      return mul(mul(Ry, Rz), Rx);
    }
    const ap = (R, v) => [R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2], R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2], R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2]];
    const T3 = v => [+v[0] || 0, +v[2] || 0, +v[1] || 0];      // author [f, r, u] -> three [X, Y, Z]
    const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]], mulS = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
    const n3 = a => { const l = Math.hypot(a[0], a[1], a[2]); return l > 1e-9 ? mulS(a, 1 / l) : null; };
    let landY = GROUND + 0.22 + 0.003;
    const viewOf = st => st.v2 || (st.cel > 1 ? 'top' : Math.abs((((st.caz % (2 * PI)) + 2 * PI) % (2 * PI)) - PI / 2) < 0.35 ? 'side' : 'rear');
    let last = null, fr = null;
    const stage = {
      kind: '2d',
      landH: () => landY,
      setModel() {},
      draw(dt, st) {
        last = st;
        const w = host.clientWidth || innerWidth, h = host.clientHeight || innerHeight, portrait = w <= 760 || w / h <= 1;
        svg.setAttribute('viewBox', `0 0 ${w} ${h}`);
        const view = viewOf(st);
        let k = Math.min(w * (portrait ? 0.9 : 0.5), h * (portrait ? 0.5 : 0.85)) / 1.7;
        k *= K.clamp(1.9 / (st.cdist || 1.9), 0.42, 1.25) * (view === 'top' ? 1.25 : 1);
        /* frame the vehicle in the part of the screen the text column leaves free (o.avoid() = its box, as K.stage3d) */
        let tcx = o.offset ? (portrait ? w / 2 : w * 0.64) : w / 2, tcy = o.offset ? (portrait ? h * 0.3 : h * 0.46) : h * 0.5, tz = 1;
        const ar = o.offset && o.avoid && o.avoid();
        if (ar && portrait) { const top = 56, free = K.clamp(ar.y - 8, top + 60, h) - top; tcy = Math.min(tcy, top + free / 2); tz = K.clamp(0.34 * h / free, 1, 1.7); }
        else if (ar) { const L = K.clamp(ar.x + ar.w + 12, 0, w * 0.8), free = w - L; tcx = Math.max(tcx, L + free / 2); tz = K.clamp(0.62 * h / Math.max(1, free), 1, 1.6); }
        if (!fr || fr.w !== w || fr.h !== h || K.RM && K.RM()) fr = { w, h, cx: tcx, cy: tcy, z: tz };
        else { const a = 1 - Math.exp(-(dt || 0) * 5); fr.cx += (tcx - fr.cx) * a; fr.cy += (tcy - fr.cy) * a; fr.z += (tz - fr.z) * a; }
        const cx = fr.cx, cy = fr.cy; k /= fr.z;
        const hh = st.h === 'land' ? landY : st.h, fol = st.cfol == null ? 1 : st.cfol;
        const look = [st.x * fol, hh * fol + (view === 'top' ? 0 : st.cty || 0), st.y * fol];
        const pr = p => { const d = [p[0] - look[0], p[1] - look[1], p[2] - look[2]];
          return view === 'rear' ? [cx + k * d[2], cy - k * d[1]] : view === 'side' ? [cx + k * d[0], cy - k * d[1]] : [cx + k * d[2], cy - k * d[0]]; };
        const R = rotM(st), com = [st.x, hh, st.y];
        /* the vehicle is drawn VS times its real size (forces keep the true scale), so a 0.5 m drone stays readable next to
           arrows that are 0.028 m per newton long; body-frame offsets and lengths of overlays scale with it */
        const VS = view === 'top' ? 1.6 : 2;
        const bp = v => add(com, mulS(ap(R, v), VS));           // body offset (three frame) -> world
        const up = ap(R, [0, 1, 0]);
        const f = [st.f1, st.f2, st.f3, st.f4];
        const PY = 0.06;
        let s = '';
        const line = (a, b, c, wd, op, extra) => `<line x1="${a[0].toFixed(1)}" y1="${a[1].toFixed(1)}" x2="${b[0].toFixed(1)}" y2="${b[1].toFixed(1)}" stroke="var(--${c})" stroke-width="${wd}" stroke-linecap="round" opacity="${(op == null ? 1 : op).toFixed(2)}"${extra || ''}/>`;
        const arrow = (a, b, c, wd, op, kk) => {
          const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy); if (L < 3 || op < 0.02) return '';
          const ux = dx / L, uy = dy / L, hd = Math.min(16, L * 0.4), bx = b[0] - ux * hd, by = b[1] - uy * hd, hw = Math.max(5, wd * 1.4);
          return `<g opacity="${Math.min(1, op).toFixed(2)}"${kk ? ` data-k="${kk}"` : ''}>${line(a, [bx, by], c, wd, 1)}<path d="M${b[0].toFixed(1)} ${b[1].toFixed(1)} L${(bx - uy * hw).toFixed(1)} ${(by + ux * hw).toFixed(1)} L${(bx + uy * hw).toFixed(1)} ${(by - ux * hw).toFixed(1)}Z" fill="var(--${c})"/></g>`;
        };
        const txt = (p, t, c, anchor, size) => `<text x="${p[0].toFixed(1)}" y="${p[1].toFixed(1)}" fill="var(--${c || 'ink'})" font-size="${size || 15}" font-weight="700" text-anchor="${anchor || 'middle'}" font-family="var(--f-body)" paint-order="stroke" stroke="var(--bg)" stroke-width="4" stroke-linejoin="round">${t}</text>`;
        /* ground (rear / side): a line with world-fixed hatch marks */
        if (view !== 'top') {
          const gy = Math.max(pr([0, GROUND, 0])[1], pr(com)[1] + 0.3 * VS * k);
          s += `<line x1="0" y1="${gy}" x2="${w}" y2="${gy}" stroke="var(--line)" stroke-width="2"/>`;
          const lat = view === 'rear' ? look[2] : look[0], step = 0.5;
          for (let m = Math.floor((lat - w / k) / step) * step; m < lat + w / k; m += step) { const x = cx + k * (m - lat); s += `<line x1="${x.toFixed(1)}" y1="${gy}" x2="${(x - 14).toFixed(1)}" y2="${gy + 12}" stroke="var(--line)" stroke-width="2"/>`; }
        }
        const mp = MOT.map(m => bp([m.f, PY, m.r]));            // prop centres (world)
        const mlab = (i) => { const m = MOT[i], lt = st.lt || 'num', fs = f[i] > HOV + 0.1 ? ' 快' : f[i] < HOV - 0.1 ? ' 慢' : '';
          return lt === 'name' ? `${m.n} ${m.f > 0 ? (m.r > 0 ? '右前' : '左前') : (m.r > 0 ? '右后' : '左后')}` : lt === 'spin' ? `${m.n} ${m.spin > 0 ? '逆' : '顺'}` : lt === 'fs' ? `${m.n}${fs}` : String(m.n); };
        /* the vehicle */
        let v = `<g data-k="body">`;
        if (view === 'top') {
          MOT.forEach((m, i) => { v += line(pr(com), pr(mp[i]), 'ink', 7, 1); });
          const c0 = pr(com), nz = pr(bp([0.16, 0, 0])), ang = Math.atan2(nz[1] - c0[1], nz[0] - c0[0]) * 180 / PI + 90;
          v += `<g transform="translate(${c0[0].toFixed(1)} ${c0[1].toFixed(1)}) rotate(${ang.toFixed(1)})"><rect x="-17" y="-22" width="34" height="44" rx="6" fill="var(--panel)" stroke="var(--ink)" stroke-width="2"/><path d="M0 -${(0.2 * k * VS).toFixed(0)} l-8 13 h16z" fill="var(--warn)"/></g>`;
          MOT.forEach((m, i) => {
            const c = pr(mp[i]), rr = 0.127 * k * VS, hl = st['h' + (i + 1)] || 0, ccw = m.spin > 0;
            v += `<g data-k="m${i + 1}"><circle cx="${c[0].toFixed(1)}" cy="${c[1].toFixed(1)}" r="${rr.toFixed(1)}" fill="color-mix(in oklab,var(--panel) 70%,transparent)" stroke="var(--line)" stroke-width="1.5"/>`;
            if (hl > 0.05) v += `<circle cx="${c[0].toFixed(1)}" cy="${c[1].toFixed(1)}" r="${(rr + 6).toFixed(1)}" fill="none" stroke="var(--accent)" stroke-width="4" opacity="${hl.toFixed(2)}"/>`;
            const arc = (r, cc, col, op) => { const a0 = -150, a1 = 110, p = a => [c[0] + r * Math.cos(K.rad(a)), c[1] + r * Math.sin(K.rad(a))], q0 = p(cc ? a1 : a0), q1 = p(cc ? a0 : a1);
              return `<path d="M${q0[0].toFixed(1)} ${q0[1].toFixed(1)} A${r} ${r} 0 1 ${cc ? 0 : 1} ${q1[0].toFixed(1)} ${q1[1].toFixed(1)}" fill="none" stroke="var(--${col})" stroke-width="3.5" opacity="${op.toFixed(2)}" marker-end="url(#stgAH-${col})"/>`; };
            if (st.arcS > 0.02) v += arc(rr * 0.78, ccw, ccw ? 'accent' : 'b', st.arcS);
            if (st.arcR > 0.02) v += arc(rr * 1.35, !ccw, 'warn', st.arcR);
            if (st.lab > 0.5) v += txt([c[0], c[1] + 6], mlab(i), 'warn');
            v += '</g>';
          });
        } else {
          const ax = view === 'rear' ? [0, 0, 1] : [1, 0, 0];           // in-plane body axis (three frame)
          const e1 = pr(bp(mulS(ax, 0.2))), e0 = pr(bp(mulS(ax, -0.2)));   /* arm line across the view */
          v += line(e0, e1, 'ink', 8, 1);
          const c0 = pr(com), ang = Math.atan2(e1[1] - e0[1], e1[0] - e0[0]) * 180 / PI;
          v += `<g transform="translate(${c0[0].toFixed(1)} ${c0[1].toFixed(1)}) rotate(${ang.toFixed(1)})"><rect x="-24" y="-11" width="48" height="22" rx="5" fill="var(--panel)" stroke="var(--ink)" stroke-width="2"/>${view === 'side' ? `<path d="M${(0.2 * k * VS + 4).toFixed(0)} 0 l-14 -8 v16z" fill="var(--warn)"/>` : ''}</g>`;
          const groups = {};
          MOT.forEach((m, i) => {
            const a = pr(add(mp[i], ap(R, mulS(ax, -0.127 * VS)))), b = pr(add(mp[i], ap(R, mulS(ax, 0.127 * VS)))), hl = st['h' + (i + 1)] || 0;
            v += `<g data-k="m${i + 1}">${line(a, b, 'soft', 5, 0.9)}`;
            if (hl > 0.05) v += line(a, b, 'accent', 11, hl * 0.45);
            v += '</g>';
            const key = Math.round(pr(mp[i])[0] / 10); (groups[key] = groups[key] || []).push(i);
          });
          if (st.lab > 0.5) Object.values(groups).forEach(ix => {
            const p = pr(mp[ix[0]]), lt = st.lt || 'num';
            const sfx = ix.map(i => mlab(i).replace(/^\d+\s?/, '')), same = sfx.every(x => x === sfx[0]);
            const t = lt === 'name' || !same ? ix.map(mlab).join(' · ') : ix.map(i => MOT[i].n).join('、') + ' 号' + (sfx[0] ? ' ' + sfx[0].trim() : '');
            v += txt([p[0], p[1] + 38], t, 'warn');
          });
          if ((st.flow || 0) > 0.6) MOT.forEach((m, i) => { const a = pr(add(mp[i], mulS(up, -0.03))), b = pr(add(mp[i], mulS(up, -0.4))); v += line(a, b, 'accent', 2, 0.35 * st.flow, ' stroke-dasharray="4 7"'); });
        }
        v += '</g>';
        s += v;
        /* rotor thrust arrows (+ ghosts at max thrust), along the body up axis */
        const U = n3(up);
        MOT.forEach((m, i) => {
          const a = pr(add(mp[i], mulS(U, 0.02)));
          if (view === 'top') return;
          if (st.ghost > 0.02) s += arrow(a, pr(add(mp[i], mulS(U, 0.02 + F1 * KF))), 'accent', 6, st.ghost * 0.25);
          s += arrow(a, pr(add(mp[i], mulS(U, 0.02 + f[i] * KF))), 'accent', 3.5, st.rot);
        });
        /* chapter overlays */
        const wdir = (v3, frame) => { const d = T3(v3); return frame === 'body' ? ap(R, d) : d; };
        const woff = (v3, frame) => frame === 'body' ? mulS(wdir(v3, frame), VS) : wdir(v3, frame);
        const org = a => { const at = valOf(a.at, st, 'com');
          if (typeof at === 'string' && /^m[1-4]$/.test(at)) return mp[+at[1] - 1];
          if (Array.isArray(at)) return add(com, woff(at, a.frame)); return com; };
        (OV.lines || []).forEach(a => {
          const op = opOf(a.op, st); if (op < 0.02) return;
          const ps = a.pts.map(p => pr(add(com, woff(p, a.frame))));
          s += `<polyline points="${ps.map(p => p.map(x => x.toFixed(1)).join(',')).join(' ')}" fill="none" stroke="var(--${ck(a.color)})" stroke-width="2.5" opacity="${op.toFixed(2)}"${a.dash ? ' stroke-dasharray="7 6"' : ''}/>`;
        });
        (OV.arcs || []).forEach(a => {
          const op = opOf(a.op, st); if (op < 0.02 || view !== 'top') return;
          const c = pr(org(a)), r = (a.r || 0.36) * k, col = ck(a.color), q = an => [c[0] + r * Math.cos(an), c[1] + r * Math.sin(an)];
          const a0 = -PI / 2 - 1.6, a1 = -PI / 2 + 1.6, p0 = q(a.ccw ? a1 : a0), p1 = q(a.ccw ? a0 : a1);
          s += `<path d="M${p0[0].toFixed(1)} ${p0[1].toFixed(1)} A${r.toFixed(1)} ${r.toFixed(1)} 0 0 ${a.ccw ? 0 : 1} ${p1[0].toFixed(1)} ${p1[1].toFixed(1)}" fill="none" stroke="var(--${col})" stroke-width="5" opacity="${op.toFixed(2)}" marker-end="url(#stgAH-${col})"/>`;
        });
        (OV.arrows || []).forEach(a => {
          const op = opOf(a.op, st); if (op < 0.02) return;
          const o0 = org(a), d = n3(wdir(valOf(a.dir, st, [0, 0, 1]), a.frame)); if (!d) return;
          const len = a.N != null ? Math.abs(valOf(a.N, st, 0)) * KF : valOf(a.len, st, 0.3) * (a.frame === 'body' ? VS : 1);
          const p0 = pr(o0), p1 = pr(add(o0, mulS(d, len))), col = ck(a.color);
          s += arrow(p0, p1, col, Math.max(3, (a.w || 0.009) * 620), op, 'arrow:' + a.id);
          if (a.label && op > 0.5 && Math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 6) {
            const off = T3(valOf(a.loff, st, [0, 0, 0])), lp = pr(add(add(o0, mulS(d, len + (a.lpad || 0.08))), off));
            s += txt([lp[0], lp[1] + 5], valOf(a.label, st, ''), col);
          }
        });
        (OV.labels || []).forEach(a => { const op = opOf(a.op, st); if (op < 0.5) return; const p = pr(add(com, woff(valOf(a.at, st, [0, 0, 0]), a.frame))); s += txt(p, valOf(a.text, st, ''), ck(a.color)); });
        const defs = `<defs>${['accent', 'b', 'warn', 'bad', 'ink'].map(c => `<marker id="stgAH-${c}" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="4" markerHeight="4" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="var(--${c})"/></marker>`).join('')}</defs>`;
        svg.innerHTML = defs + s;
      },
      project(t) {
        const key = t === 'com' ? 'body' : typeof t === 'string' ? t : 'body';
        const el = svg.querySelector(`[data-k="${key}"]`); if (!el) return null;
        const r = el.getBoundingClientRect(), hr = host.getBoundingClientRect(); if (!r.width && !r.height) return null;
        const pad = 6; return { x: r.left - hr.left - pad, y: r.top - hr.top - pad, w: r.width + 2 * pad, h: r.height + 2 * pad };
      },
      legend(st) {
        const L = [];
        if (st.rot > 0.5 && LEG.rot && viewOf(st) !== 'top') L.push(['acc', LEG.rot]);
        if (st.ghost > 0.5 && LEG.ghost) L.push(['acc', LEG.ghost]);
        (OV.arrows || []).concat(OV.arcs || [], OV.lines || []).forEach(a => { if (a.legend && opOf(a.op, st) > 0.5) L.push([a.color === 'accent' ? 'acc' : a.color || 'acc', a.legend]); });
        if (st.arcS > 0.5 && LEG.arcS) L.push(['acc', LEG.arcS[0]], ['b', LEG.arcS[1]]);
        if (st.arcR > 0.5 && LEG.arcR) L.push(['warn', LEG.arcR]);
        return L;
      },
      dispose() { svg.remove(); }
    };
    return stage;
  };
})();
