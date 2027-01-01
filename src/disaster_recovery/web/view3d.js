// The view from behind the robot (#127): photographed floor, measured walls, and what the camera sees at this moment.
// Plain WebGL 1 without libraries, so the page works without internet. Map frame: x, y in metres, z up.
// Where nothing was measured or photographed the ground stays plain; nothing is made up.
window.createView3D = function createView3D(canvas) {
  'use strict';
  const gl = canvas.getContext('webgl', { stencil: true, antialias: true, alpha: false, powerPreference: 'low-power' });
  if (!gl) return null;
  const WALL_H = 0.28, LIDAR_Z = 0.182, FOG = [0.043, 0.051, 0.067];
  const view = { ok: true };
  canvas.addEventListener('webglcontextlost', () => { view.ok = false; });

  // ---- small matrix helpers (column-major) ----
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const unit = (a) => { const n = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
  function viewProjection(eye, at, fovY, aspect, near, far) {
    const f = unit(sub(at, eye)), r = unit(cross(f, [0, 0, 1])), u = cross(r, f), t = 1 / Math.tan(fovY / 2);
    const row = [
      [r, t / aspect], [u, t]].map(([a, k]) => [a[0] * k, a[1] * k, a[2] * k, -dot(a, eye) * k]);
    const zf = (far + near) / (near - far), zn = 2 * far * near / (near - far), d = -dot(f, eye);
    const z = [-zf * f[0], -zf * f[1], -zf * f[2], -zf * d + zn], w = [f[0], f[1], f[2], d];
    const m = new Float32Array(16);
    [row[0], row[1], z, w].forEach((v, i) => { for (let j = 0; j < 4; j++) m[j * 4 + i] = v[j]; });
    return m;
  }

  // ---- shaders ----
  function program(vs, fs) {
    const p = gl.createProgram();
    for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
      const s = gl.createShader(type);
      gl.shaderSource(s, 'precision highp float;\n' + src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS) && !gl.isContextLost()) throw new Error(gl.getShaderInfoLog(s));
      gl.attachShader(p, s);
      gl.deleteShader(s);                   // goes together with the program
    }
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS) && !gl.isContextLost()) throw new Error(gl.getProgramInfoLog(p));
    const out = { p, a: {}, u: {} };
    for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_ATTRIBUTES); i++) {
      const n = gl.getActiveAttrib(p, i).name; out.a[n] = gl.getAttribLocation(p, n);
    }
    for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i++) {
      const n = gl.getActiveUniform(p, i).name; out.u[n] = gl.getUniformLocation(p, n);
    }
    return out;
  }
  const FOG_FN = `
    uniform vec3 eye; uniform vec3 fog; uniform float reach;
    vec3 fogged(vec3 c, vec3 at) { float d = distance(at, eye); return mix(c, fog, smoothstep(reach * 0.55, reach * 1.6, d)); }`;
  // Leaves the robot visible: what stands between it and the viewer is drawn as a fine grid only
  const SEE_THROUGH = `
    uniform vec3 robot;
    void seeThrough(vec3 at) {
      vec3 way = robot - eye; float len = length(way); way /= len;
      float along = dot(at - eye, way), side = length(at - eye - way * along);
      if (along < len - 0.12 && side < 0.34 * (0.35 + 0.65 * along / len)
          && mod(gl_FragCoord.x, 4.0) + mod(gl_FragCoord.y, 4.0) > 1.0) discard;
    }`;
  const PHOTO_WINS = `
    uniform sampler2D photo; uniform vec3 photoAt;
    void photoWins(vec3 at) {
      vec2 q = (at.xy - photoAt.xy) * photoAt.z;                        // outside of the window nothing is known
      if (q.x > 0.0 && q.y > 0.0 && q.x < 1.0 && q.y < 1.0 && texture2D(photo, q).r > 0.5) discard;
    }`;
  // Drawn where it is, but its depth as if it lay m metres nearer to the viewer, at most half the way (vp * eye has w = 0)
  const NEARER = `
    uniform mat4 vp; uniform vec3 eye;
    vec4 nearer(vec3 p, float m, vec3 reference) {
      vec4 q = vp * vec4(p, 1.0); float s = min(m / max(distance(eye, reference), 0.001), 0.5);
      q.z += (vp * vec4(eye, 1.0)).z * s / (1.0 - s); return q;
    }
    vec4 nearer(vec3 p, float m) { return nearer(p, m, p); }`;
  const flat = 'attribute vec3 pos; uniform mat4 vp; varying vec3 at; void main() { at = pos; gl_Position = vp * vec4(pos, 1.0); }';
  const pGround = program(flat, FOG_FN + `
    varying vec3 at; uniform sampler2D map; uniform vec4 rect; uniform float hasMap; uniform float raised;
    void main() {
      vec3 c = vec3(0.075, 0.088, 0.112);
      vec2 uv = (at.xy - rect.xy) / rect.zw;
      if (hasMap > 0.5 && uv.x > 0.0 && uv.y > 0.0 && uv.x < 1.0 && uv.y < 1.0) {
        vec4 m = texture2D(map, vec2(uv.x, 1.0 - uv.y));
        c = c * (1.0 - m.a) + mix(m.rgb * 0.85, min(m.rgb, vec3(0.20, 0.23, 0.29)), raised);     // walls that stand are not also painted
      }
      vec2 g = abs(fract(at.xy + 0.5) - 0.5); float d = distance(at, eye), w = 0.004 + 0.0014 * d;
      c += 0.055 * (1.0 - smoothstep(w * 0.5, w, min(g.x, g.y)));
      gl_FragColor = vec4(fogged(c, at), 1.0);
    }`);
  const pTile = program('attribute vec3 pos; uniform mat4 vp; uniform vec3 place; varying vec3 at; varying vec2 uv;'
    + 'void main() { uv = pos.xy; at = vec3(place.xy + pos.xy * place.z, 0.0); gl_Position = vp * vec4(at, 1.0); }',
    FOG_FN + 'varying vec3 at; varying vec2 uv; uniform sampler2D tex; void main() {'
    + 'vec4 t = texture2D(tex, vec2(uv.x, 1.0 - uv.y)); if (t.a < 0.02) discard;'
    + 'gl_FragColor = vec4(fogged(t.rgb / t.a, at) * t.a, t.a); }');
  const pWall = program('attribute vec4 pos; attribute vec2 n; uniform mat4 vp; varying vec3 at; varying float sure; varying vec2 nn;'
    + 'void main() { at = pos.xyz; sure = pos.w; nn = n; gl_Position = vp * vec4(at, 1.0); }',
    FOG_FN + SEE_THROUGH + PHOTO_WINS + `
    varying vec3 at; varying float sure; varying vec2 nn; uniform float height;
    void main() {
      seeThrough(at); photoWins(at);
      float side = 0.72 + 0.28 * abs(dot(normalize(nn), vec2(0.80, 0.60)));
      vec3 c = mix(vec3(0.27, 0.31, 0.37), vec3(0.74, 0.78, 0.84), sure) * side * (0.62 + 0.38 * at.z / height);
      gl_FragColor = vec4(fogged(c, at), 1.0);
    }`);
  const pCap = program(flat, FOG_FN + SEE_THROUGH + PHOTO_WINS + `
    varying vec3 at; uniform sampler2D map; uniform vec4 rect;
    void main() {
      seeThrough(at); photoWins(at);
      vec2 uv = (at.xy - rect.xy) / rect.zw; vec4 m = texture2D(map, vec2(uv.x, 1.0 - uv.y));
      gl_FragColor = vec4(fogged(m.rgb * 0.98 + 0.03, at), 1.0);
    }`);
  const pSolid = program(
    NEARER + 'attribute vec3 pos; attribute vec3 n; attribute vec3 col; uniform vec3 place; uniform vec2 turn;'
    + 'uniform vec3 size; uniform float veil; varying vec3 at; varying vec3 nn; varying vec3 cc;'
    + 'vec3 rot(vec3 v) { return vec3(turn.x * v.x - turn.y * v.y, turn.y * v.x + turn.x * v.y, v.z); }'
    // A single depth bias across the hull keeps the flush grilles visible at close range.
    + 'void main() { at = rot(pos * size) + place; nn = rot(n); cc = col;'
    + 'gl_Position = nearer(at, 0.09, veil < 0.5 ? place + vec3(0., 0., 0.1) : at); }',
    FOG_FN + SEE_THROUGH + 'varying vec3 at; varying vec3 nn; varying vec3 cc; uniform vec4 tint; uniform float veil; void main() {'
    + 'if (veil > 0.5) seeThrough(at);'
    + 'vec3 l = normalize(vec3(0.35, -0.45, 0.82)); float light = max(0.0, dot(normalize(nn), l));'
    + 'float d = veil < 0.5 ? 0.69 + 0.31 * light : 0.48 + 0.52 * light;'
    + 'gl_FragColor = vec4(fogged(cc * tint.rgb * d, at) * tint.a, tint.a); }');
  const pLine = program(NEARER + 'attribute vec3 pos; varying vec3 at; uniform float dot; uniform float px;'
    + 'void main() { at = pos; gl_Position = nearer(pos, 0.12); gl_PointSize = max(2.0, dot * px / gl_Position.w); }',
    FOG_FN + 'varying vec3 at; uniform vec4 tint; void main() { gl_FragColor = vec4(fogged(tint.rgb, at) * tint.a, tint.a); }');
  const pShadow = program('attribute vec3 pos; uniform mat4 vp; uniform vec3 place; varying vec2 q;'
    + 'void main() { q = pos.xy * 2.0 - 1.0; gl_Position = vp * vec4(place.xy + q * place.z, 0.0, 1.0); }',
    'varying vec2 q; void main() { float a = 0.6 * (1.0 - smoothstep(0.45, 1.0, length(q))); gl_FragColor = vec4(0.0, 0.0, 0.0, a); }');
  // In front of the plain wall from the LiDAR map: what was passed (6 cm), what the camera sees now, the robot and the
  // signs (9 cm), the LiDAR points (12 cm). So each of them stays visible where they lie on each other.
  const photographed = NEARER + 'attribute vec3 pos; attribute vec2 uv; varying vec3 at; varying vec2 t;'
    + 'void main() { at = pos; t = uv; gl_Position = nearer(pos, 0.09); }';
  const pShape = program(photographed,
    FOG_FN + SEE_THROUGH + 'varying vec3 at; varying vec2 t; uniform sampler2D tex; uniform float fade; void main() { seeThrough(at);'
    + 'if (fract(dot(floor(gl_FragCoord.xy), vec2(0.5, 0.25))) > fade - 0.001 && fade < 1.0) discard;'
    + 'gl_FragColor = vec4(fogged(texture2D(tex, t).rgb, at), 1.0); }');

  // What was passed earlier: one surface with the colours of the pictures, and not where the camera sees something now
  const pRelief = program(NEARER + 'attribute vec4 pos; attribute vec4 col; uniform vec3 place; varying vec3 at; varying vec3 c;'
    + 'void main() { at = place + pos.xyz * vec3(0.001); c = col.rgb; gl_Position = nearer(at, 0.06); }',
    FOG_FN + SEE_THROUGH + `
    varying vec3 at; varying vec3 c;
    uniform sampler2D now; uniform mat4 toLens; uniform vec4 lens; uniform vec2 picture; uniform float live;
    void main() {
      seeThrough(at);
      vec3 q = (toLens * vec4(at, 1.0)).xyz;
      if (live > 0.5 && q.z > 0.1) {
        vec2 uv = (q.xy / q.z * lens.xy + lens.zw + 0.5) / picture;
        if (uv.x > 0.0 && uv.y > 0.0 && uv.x < 1.0 && uv.y < 1.0) {
          vec4 k = texture2D(now, uv); float seen = (k.r * 255.0 + k.a * 65280.0) / 1000.0;
          if (seen > 0.0 && q.z < seen * 1.2 + 0.05) discard;
        }
      }
      gl_FragColor = vec4(fogged(c * 0.92, at), 1.0);
    }`);

  // ---- buffers and textures ----
  function buffer(data, target = gl.ARRAY_BUFFER, usage = gl.STATIC_DRAW) {
    const b = gl.createBuffer(); gl.bindBuffer(target, b); gl.bufferData(target, data, usage); return b;
  }
  function texture(image) {
    const t = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, t);
    gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, true);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, image);
    for (const [k, v] of [[gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE],
      [gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    return t;
  }
  function attribute(prog, name, buf, size, stride = 0, offset = 0, type = gl.FLOAT, toOne = false) {
    const at = prog.a[name];
    if (at === undefined) return;
    gl.bindBuffer(gl.ARRAY_BUFFER, buf); gl.enableVertexAttribArray(at);
    gl.vertexAttribPointer(at, size, type, toOne, stride, offset);
  }
  const unitQuad = buffer(new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0]));
  const stream = gl.createBuffer();
  const blank = texture(new ImageData(1, 1));

  // A solid body made of cylinders, boxes and balls: [x, y, z, nx, ny, nz, r, g, b] for each corner
  function body(parts) {
    const v = [];
    const tri = (a, b, c, na, nb, nc, col) => { for (const [p, n] of [[a, na], [b, nb], [c, nc]]) v.push(...p, ...n, ...col); };
    for (const part of parts) {
      const col = part.col, [x, y, z] = part.at || [0, 0, 0];
      if (part.r) {                                           // cylinder, upright or lying along y
        const N = part.n || 28, h = part.h, lie = part.lie, R1 = part.top ?? part.r;
        const axial = (u, v, w) => part.forward ? [w, u, v] : lie ? [u, w, v] : [u, v, w];
        const P = (a, k, r) => {
          const [dx, dy, dz] = axial(r * Math.cos(a), r * Math.sin(a), k * h);
          return [x + dx, y + dy, z + dz];
        };
        const D = (a) => axial(Math.cos(a), Math.sin(a), 0);
        for (let i = 0; i < N; i++) {
          const a = i / N * 2 * Math.PI, b = (i + 1) / N * 2 * Math.PI;
          tri(P(a, 0, part.r), P(b, 0, part.r), P(b, 1, R1), D(a), D(b), D(b), col); tri(P(a, 0, part.r), P(b, 1, R1), P(a, 1, R1), D(a), D(b), D(a), col);
          for (const k of [0, 1]) {
            const m = P(0, k, 0), n = axial(0, 0, 2 * k - 1), r = k ? R1 : part.r;
            tri(m, P(a, k, r), P(b, k, r), n, n, n, col);
          }
        }
      } else if (part.guard) {
        const side = part.guard;
        const P = (a, r, y) => [r * Math.cos(a), side * y, .033 + r * Math.sin(a)];
        const N = (a, d) => d ? [d * Math.cos(a), 0, d * Math.sin(a)] : [0, side, 0];
        // Upper surface, outer lip and underside of the wheel guard.
        for (let i = 0; i < 16; i++) {
          const lo = (.18 + .04*i) * Math.PI, hi = lo + .04 * Math.PI;
          for (const [r0,y0,r1,y1,d] of [[.037,.065,.037,.089,1],[.037,.089,.0345,.089,0],[.0345,.089,.0345,.065,-1]]) {
            const a = P(lo,r0,y0), b = P(hi,r0,y0), c = P(hi,r1,y1), e = P(lo,r1,y1);
            tri(a,b,c,N(lo,d),N(hi,d),N(hi,d),col); tri(a,c,e,N(lo,d),N(hi,d),N(lo,d),col);
          }
        }
      } else if (part.cover) {
        // A rounded rectangle swept through a bevel profile. Match drive_scene.robot_body.
        const [x0, x1, half, radius] = part.cover, outline = [];
        for (let k = 0; k < 4; k++) {
          const cx = k === 0 || k === 3 ? x1 - radius : x0 + radius;
          const cy = k < 2 ? half - radius : radius - half;
          for (let j = 0; j <= 6; j++) {
            const a = (k + j / 6) * Math.PI / 2;
            outline.push([cx, cy, Math.cos(a), Math.sin(a)]);
          }
        }
        const rings = part.profile.map(([z, inset, angle]) => outline.map(([cx, cy, u, v]) => ({
          p: [cx + (radius - inset) * u, cy + (radius - inset) * v, z],
          n: [u * Math.cos(angle), v * Math.cos(angle), Math.sin(angle)]
        })));
        for (let i = 0; i < outline.length; i++) {
          const j = (i + 1) % outline.length;
          for (let k = 1; k < rings.length; k++) {
            const a = rings[k-1][i], b = rings[k-1][j], c = rings[k][j], d = rings[k][i];
            tri(a.p,b.p,c.p,a.n,b.n,c.n,col); tri(a.p,c.p,d.p,a.n,c.n,d.n,col);
          }
          for (const sign of [-1, 1]) {
            const ring = sign > 0 ? rings[rings.length - 1] : rings[0], n = [0, 0, sign];
            tri([(x0+x1)/2, 0, ring[i].p[2]], ring[i].p, ring[j].p, n,n,n,col);
          }
        }
      } else if (part.ball) {
        const N = 12, S = (i, j) => { const a = i / N * Math.PI, b = j / N * 2 * Math.PI; return [Math.sin(a) * Math.cos(b), Math.sin(a) * Math.sin(b), Math.cos(a)]; };
        const Q = (n) => [x + n[0] * part.ball, y + n[1] * part.ball, z + n[2] * part.ball];
        for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
          const [a, b, c, d] = [S(i, j), S(i + 1, j), S(i + 1, j + 1), S(i, j + 1)];
          tri(Q(a), Q(b), Q(c), a, b, c, col); tri(Q(a), Q(c), Q(d), a, c, d, col);
        }
      } else {
        const [sx, sy, sz] = part.box.map((k) => k / 2);
        for (let k = 0; k < 3; k++) for (const s of [-1, 1]) {
          const n = [0, 0, 0]; n[k] = s; const i = (k + 1) % 3, j = (k + 2) % 3, S = [sx, sy, sz];
          const c = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([p, q]) => { const o = [x, y, z]; o[k] += s * S[k]; o[i] += p * S[i]; o[j] += q * S[j]; return o; });
          tri(c[0], c[1], c[2], n, n, n, col); tri(c[0], c[2], c[3], n, n, n, col);
        }
      }
    }
    return { buf: buffer(new Float32Array(v)), n: v.length / 9 };
  }
  // Burger: +X is the camera direction, drive axle at x=0, rear caster at x=-87 mm.
  const dark = [.095,.115,.145], plate = [.225,.275,.34], brass = [.78,.51,.19];
  const trim = [.025,.74,.65], alloy = [.65,.72,.77], glass = [.045,.10,.15];
  const pearl = [.76,.77,.79], blue = [.035,.235,.89];
  const parts = [
    {ball:.012, at:[-.087,0,.012], col:alloy}, {r:.014,h:.015,at:[-.087,0,.021],col:dark},
    {box:[.099,.086,.029],at:[-.032,0,.055],col:dark},
    {box:[.085,.056,.003],at:[-.032,0,.083],col:[.055,.24,.42]},
    {box:[.042,.022,.009],at:[-.03,0,.089],col:dark},
    // Raspberry Pi, mounting foot and CSI ribbon on the camera deck.
    {box:[.085,.056,.0016],at:[-.042,0,.108],col:[.045,.51,.31]},
    {box:[.016,.016,.003],at:[-.03,.003,.1105],col:alloy},
    {box:[.012,.011,.002],at:[-.051,.003,.11],col:dark},
    {box:[.051,.005,.004],at:[-.034,.025,.111],col:dark},
    {box:[.004,.029,.005],at:[.016,.009,.104],col:dark},
    {box:[.024,.012,.001],at:[.002,.009,.114],col:[.95,.73,.40]},
    {box:[.002,.012,.006],at:[-.009,.009,.112],col:alloy},
    {box:[.004,.026,.026],at:[.016,.009,.117],col:[.035,.38,.29]},
    {box:[.008,.016,.016],at:[.022,.009,.117],col:dark},
  ];
  const hull = [-.102, .020, .0695, .017], bevel = Math.PI / 4;
  parts.push(
    {cover:hull, col:pearl, profile:[[.024,.005,-2*bevel],[.0255,.0015,-bevel],[.029,0,0],[.083,0,0],[.084,.0005,bevel]]},
    {cover:hull, col:blue, profile:[[.084,.0005,0],[.087,.0005,0]]},
    {cover:hull, col:pearl, profile:[[.087,.0005,-bevel],[.088,0,0],[.136,0,0],[.140,.0015,bevel],[.142,.006,2*bevel]]},
    {cover:[.020,.039,.066,.008], col:pearl, profile:[[.017,.003,-2*bevel],[.020,0,0],[.037,0,0],[.040,.003,2*bevel]]}
  );
  for (const [r,x,h,col] of [[.017,.020,.002,alloy],[.015,.022,.003,dark],[.012,.025,.002,[.02,.03,.05]],
    [.009,.027,.001,glass],[.0065,.028,.001,[.025,.065,.19]]]) {
    parts.push({r,h,col,forward:true,at:[x,.009,.117]});
  }
  parts.push({r:.0018,h:.0004,n:12,forward:true,at:[.029,.012,.120],col:[.28,.68,1]});
  for (let i=-5; i<=5; i++) parts.push({box:[.001,.0035,.013],at:[-.102,i*.006,.114],col:plate});
  for (const y of [-.018,0,.018]) {
    parts.push({box:[.018,.015,.016],at:[-.080,y,.117],col:alloy});
    if (y < 0) {
      parts.push({box:[.001,.012,.010],at:[-.089,y,.117],col:dark},
        {box:[.001,.003,.002],at:[-.089,y+.005,.124],col:[.37,.97,.26]});
    } else for (const z of [.1135,.1205]) {
      parts.push({box:[.001,.012,.005],at:[-.089,y,z],col:glass},
        {box:[.001,.010,.0018],at:[-.0896,y,z],col:y === 0 ? [.08,.37,.85] : dark});
    }
  }
  for (const x of [-.016,-.033,-.046]) {
    parts.push({box:[.009,.007,.004],at:[x,-.027,.111],col:alloy},
      {box:[.007,.001,.002],at:[x,-.0305,.111],col:dark});
  }
  for (let i=0; i<20; i++) for (const y of [.0237,.0263]) {
    parts.push({box:[.001,.001,.006],at:[-.058+.048*i/19,y,.116],col:brass});
  }
  for (const side of [-1,1]) {
    const y = side * .080;
    parts.push({guard:side, col:pearl});
    parts.push({box:[.045,.024,.031],at:[-.009,side*.052,.051],col:dark},
      {r:.01,h:.014,lie:true,at:[0,side*.067-.007,.033],col:alloy},
      {box:[.076,.006,.009],at:[-.032,side*.022,.089],col:dark});
    for (const x of [-.069,-.011]) {
      parts.push({r:.0025,h:.006,n:8,at:[x,side*.022,.102],col:brass},
        {r:.002,h:.001,n:8,at:[x,side*.022,.1088],col:alloy});
    }
    for (let i=0; i<6; i++) {
      const a = i * Math.PI / 3;
      parts.push({r:.0022,h:.0195,n:8,lie:true,at:[.013*Math.cos(a),y-.00975,.033+.013*Math.sin(a)],col:dark});
    }
    for (const [r,h,col] of [[.033,.018,dark],[.022,.0185,alloy],[.017,.019,plate],[.009,.0195,blue]]) {
      parts.push({r,h,lie:true,at:[0,y-h/2,.033],col});
    }
    for (let i=0; i<24; i++) {
      const a = i * Math.PI / 12;
      parts.push({r:.0013,h:.017,n:6,lie:true,at:[.032*Math.cos(a),y-.0085,.033+.032*Math.sin(a)],col:plate});
    }
    for (const x of [-.079,.008]) {
      parts.push({r:.0035,h:.001,n:12,at:[x,side*.046,.142],col:alloy},
        {r:.0014,h:.0012,n:8,at:[x,side*.046,.142],col:plate});
    }
    for (let i=0; i<11; i++) parts.push({box:[.0034,.001,.017],at:[-.075+i*.006,side*.0695,.115],col:dark});
    parts.push({r:.0025,h:.002,n:12,lie:true,at:[-.005,side*.0695-.001,.115],col:trim},
      {r:.0026,h:.0008,n:12,forward:true,at:[.039,side*.048,.028],col:plate});
    for (let i=0; i<6; i++) parts.push({box:[.0035,.004,.0015],at:[-.019-.002*i,side*.0018*i,.190],col:trim});
  }
  for (const [r,z,h,col] of [[.036,.142,.010,dark],[.035,.152,.004,[.04,1,.89]],[.033,.156,.017,glass],
    [.035,.173,.009,dark],[.031,.182,.005,plate],[.024,.187,.002,dark]]) {
    parts.push({r,h,at:[-.032,0,z],col});
  }
  const robotBody = body(parts);
  // A sign for a person, not their size: 0.24 m high, a little lower than the walls (also drawn low), to leave the map free
  const personBody = body([{ r: 0.045, top: 0.03, h: 0.17, at: [0, 0, 0], col: [1, 1, 1] }, { ball: 0.04, at: [0, 0, 0.2], col: [1, 1, 1] }]);
  // A thing has its true size, but is cut off where the walls are. A flat plate: nobody has measured how high it is
  const thingBody = body([{ box: [1, 1, 1], at: [0, 0, 0.5], col: [1, 1, 1] }]), PLATE = [0.26, 0.26, 0.012];
  const sizeOf = (o) => (o.size ? [o.size[0], o.size[1], Math.min(o.size[2], WALL_H)] : PLATE);

  // ---- what the page hands over ----
  const map = { tex: blank, rect: [0, 0, 1, 1], has: false };
  view.setMap = (meta, image) => {
    if (map.tex !== blank) gl.deleteTexture(map.tex);
    map.has = Boolean(meta && image);
    map.tex = map.has ? texture(image) : blank;
    if (map.has) map.rect = [meta.origin_x, meta.origin_y, meta.width * meta.resolution, meta.height * meta.resolution];
  };
  const walls = { side: gl.createBuffer(), n: 0, fan: gl.createBuffer(), m: 0 };
  view.setWalls = (outlines) => {
    const side = [], fan = [];
    for (const w of outlines) {
      const n = w.length / 3, at = (i) => { const k = (i % n) * 3; return [w[k], w[k + 1], w[k + 2]]; };
      for (let i = 0; i < n; i++) {
        const [ax, ay, as] = at(i), [bx, by, bs] = at(i + 1), nx = by - ay, ny = ax - bx;
        for (const [x, y, z, s] of [[ax, ay, 0, as], [bx, by, 0, bs], [bx, by, WALL_H, bs], [ax, ay, 0, as], [bx, by, WALL_H, bs], [ax, ay, WALL_H, as]]) side.push(x, y, z, s, nx, ny);
        if (i > 0 && i < n - 1) fan.push(w[0], w[1], WALL_H, ax, ay, WALL_H, bx, by, WALL_H);
      }
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, walls.side); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(side), gl.STATIC_DRAW); walls.n = side.length / 6;
    gl.bindBuffer(gl.ARRAY_BUFFER, walls.fan); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(fan), gl.STATIC_DRAW); walls.m = fan.length / 3;
  };
  const tiles = new Map();
  view.setTile = (key, x, y, size, image) => {
    if (tiles.has(key)) gl.deleteTexture(tiles.get(key).tex);
    tiles.set(key, { x, y, size, tex: texture(image) });
  };
  view.keepTiles = (keys) => { for (const [k, t] of tiles) if (!keys.has(k)) { gl.deleteTexture(t.tex); tiles.delete(k); } };

  // A picture as a relief: neighbouring points are joined unless the depth jumps between them
  let grid = { rows: 0, cols: 0, uv: gl.createBuffer() };             // the same for every picture of one camera
  function relief(cam, pose, depth, image) {
    const { rows, cols } = cam, M = cam.foot_from_cam, c = Math.cos(pose[2]), s = Math.sin(pose[2]);
    const pos = new Float32Array(rows * cols * 3), idx = [];
    if (grid.rows !== rows || grid.cols !== cols) {
      const uv = new Float32Array(rows * cols * 2);
      for (let k = 0; k < rows * cols; k++) { uv[k * 2] = (k % cols + 0.5) / cols; uv[k * 2 + 1] = (Math.floor(k / cols) + 0.5) / rows; }
      gl.bindBuffer(gl.ARRAY_BUFFER, grid.uv); gl.bufferData(gl.ARRAY_BUFFER, uv, gl.STATIC_DRAW);
      Object.assign(grid, { rows, cols });
    }
    const joined = (a, b, e) => {
      const x = depth[a], y = depth[b], z = depth[e], lo = Math.min(x, y, z);
      if (lo > 0 && Math.max(x, y, z) < lo * 1.07) idx.push(a, b, e);
    };
    for (let r = 0, k = 0; r < rows; r++) for (let q = 0; q < cols; q++, k++) {
      if (!depth[k]) continue;
      const u = (q + 0.5) / cols, v = (r + 0.5) / rows, d = depth[k] / 1000;
      const X = (u * cam.width - 0.5 - cam.cx) / cam.fx * d, Y = (v * cam.height - 0.5 - cam.cy) / cam.fy * d;    // pixel 0 has its middle at 0
      const f = M.map((m) => m[0] * X + m[1] * Y + m[2] * d + m[3]);
      pos[k * 3] = pose[0] + c * f[0] - s * f[1]; pos[k * 3 + 1] = pose[1] + s * f[0] + c * f[1]; pos[k * 3 + 2] = f[2];
    }
    for (let r = 1; r < rows; r++) for (let q = 1, k = r * cols + 1; q < cols; q++, k++) {
      const a = depth[k - cols - 1], b = depth[k - cols], e = depth[k - 1], f = depth[k];
      const steep = (p, o) => (p && o ? Math.max(p, o) / Math.min(p, o) : 9);
      if (steep(e, b) <= steep(a, f)) { joined(k, k - 1, k - cols); joined(k - 1, k - cols - 1, k - cols); }          // cut along the shallower diagonal
      else { joined(k, k - 1, k - cols - 1); joined(k, k - cols - 1, k - cols); }
    }
    return { pos: buffer(pos), idx: buffer(new Uint16Array(idx), gl.ELEMENT_ARRAY_BUFFER), n: idx.length, tex: texture(image) };
  }
  const forget = (r) => { gl.deleteBuffer(r.pos); gl.deleteBuffer(r.idx); gl.deleteTexture(r.tex); };
  // What the camera sees at this moment, and its depth, to know which of the earlier things it replaces
  let shape = null;
  const present = { tex: texture(new ImageData(1, 1)), toLens: new Float32Array(16), lens: [1, 1, 0, 0], picture: [1, 1] };
  view.setShape = (cam, pose, depth, image) => {
    if (shape) forget(shape);
    shape = relief(cam, pose, depth, image);
    gl.bindTexture(gl.TEXTURE_2D, present.tex);
    gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false); gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.LUMINANCE_ALPHA, cam.cols, cam.rows, 0, gl.LUMINANCE_ALPHA, gl.UNSIGNED_BYTE,
      new Uint8Array(depth.buffer, depth.byteOffset, depth.byteLength));                 // low byte, high byte
    for (const [k, v] of [[gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE],
      [gl.TEXTURE_MIN_FILTER, gl.NEAREST], [gl.TEXTURE_MAG_FILTER, gl.NEAREST]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    // map -> robot -> lens; the turning parts are undone by their transposes
    const M = cam.foot_from_cam, c = Math.cos(pose[2]), s = Math.sin(pose[2]);
    for (let i = 0; i < 3; i++) {
      const [a, b, e] = [M[0][i], M[1][i], M[2][i]];
      const x = a * c - b * s, y = a * s + b * c;
      const away = [M[0][3], M[1][3], M[2][3]], lens = [pose[0] + c * away[0] - s * away[1], pose[1] + s * away[0] + c * away[1], away[2]];
      present.toLens[i] = x; present.toLens[4 + i] = y; present.toLens[8 + i] = e; present.toLens[12 + i] = -(x * lens[0] + y * lens[1] + e * lens[2]);
    }
    present.toLens[15] = 1;
    Object.assign(present, { lens: [cam.fx, cam.fy, cam.cx, cam.cy], picture: [cam.width, cam.height] });
  };
  const blocks = new Map();
  // Where photographed things stand (cells of 5 cm around the robot): the plain walls from the LiDAR map give way there
  const COVER_M = 0.05, COVER_N = 512, covered = { tex: texture(new ImageData(1, 1)), x: 0, y: 0, old: true };
  function cover(robot) {
    const i0 = Math.floor(robot.x / COVER_M) - COVER_N / 2, j0 = Math.floor(robot.y / COVER_M) - COVER_N / 2;
    if (!covered.old && Math.abs(i0 - covered.x) < 60 && Math.abs(j0 - covered.y) < 60) return;
    const seen = new Uint8Array(COVER_N * COVER_N);
    for (const b of blocks.values()) for (const cell of b.low) {
      const i = Math.floor(cell / 65536), j = cell - i * 65536, near = j > 32767 ? [i + 1, j - 65536] : [i, j];
      for (let a = -3; a <= 3; a++) for (let e = -3; e <= 3; e++) {
        const p = near[0] + a - i0, q = near[1] + e - j0;
        if (a * a + e * e <= 9 && p >= 0 && q >= 0 && p < COVER_N && q < COVER_N) seen[q * COVER_N + p] = 255;
      }
    }
    gl.bindTexture(gl.TEXTURE_2D, covered.tex); gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.LUMINANCE, COVER_N, COVER_N, 0, gl.LUMINANCE, gl.UNSIGNED_BYTE, seen);
    for (const [k, v] of [[gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE],
      [gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    Object.assign(covered, { x: i0, y: j0, old: false });
  }
  view.setRelief = (key, x, y, data) => {                              // data: see ReliefMap.mesh
    const [n, m] = new Uint32Array(data, 0, 2), old = blocks.get(key), points = new Uint16Array(data, 8, n * 4), low = new Set();
    if (old) dropBlock(old);
    x -= 0.1; y -= 0.1;                                                 // JOIN_M in relief_map.py
    for (let i = 0; i < points.length; i += 4) if (points[i + 2] < 250) low.add(Math.floor((x + points[i] / 1000) / COVER_M) * 65536 + Math.floor((y + points[i + 1] / 1000) / COVER_M));
    covered.old ||= !old || old.low.size !== low.size || [...low].some((cell) => !old.low.has(cell));
    blocks.set(key, { x, y, low, n: m, pos: buffer(points), col: buffer(new Uint8Array(data, 8 + n * 8, n * 4)),
      idx: buffer(new Uint16Array(data, 8 + n * 12, m), gl.ELEMENT_ARRAY_BUFFER) });
  };
  const dropBlock = (b) => { for (const k of [b.pos, b.col, b.idx]) gl.deleteBuffer(k); };
  view.keepRelief = (keys) => { for (const [k, b] of blocks) if (!keys.has(k)) { dropBlock(b); blocks.delete(k); covered.old = true; } };

  // ---- viewer: behind the robot, moved with the mouse ----
  const START = { turn: 0, tilt: 0.52, dist: 2.3 };
  const cam = { ...START, x: 0, y: 0, yaw: 0, set: false };
  view.orbit = (dTurn, dTilt) => { cam.turn += dTurn; cam.tilt = Math.max(0.12, Math.min(1.5, cam.tilt + dTilt)); };
  view.zoom = (factor) => { cam.dist = Math.max(0.9, Math.min(14, cam.dist * factor)); };
  view.resetViewer = () => Object.assign(cam, START);
  let vp = null, size = [1, 1];
  view.project = (x, y, z) => {
    if (!vp) return null;
    const m = vp, w = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (w < 0.1) return null;
    return [((m[0] * x + m[4] * y + m[8] * z + m[12]) / w + 1) / 2 * size[0], (1 - (m[1] * x + m[5] * y + m[9] * z + m[13]) / w) / 2 * size[1], w];
  };

  view.draw = (scene, dt) => {
    if (!view.ok || gl.isContextLost()) { view.ok = false; return; }
    const dpr = Math.min(window.devicePixelRatio || 1, 1.5), box = canvas.getBoundingClientRect();
    const W = Math.max(1, Math.round(box.width * dpr)), H = Math.max(1, Math.round(box.height * dpr));
    if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; }
    size = [box.width, box.height];
    const r = scene.robot;
    if (!cam.set || Math.hypot(r.x - cam.x, r.y - cam.y) > 1.0) Object.assign(cam, { x: r.x, y: r.y, yaw: r.yaw, set: true });
    const near = 1 - Math.exp(-dt / 0.12), slow = 1 - Math.exp(-dt / 0.35), left = r.yaw - cam.yaw;
    cam.x += (r.x - cam.x) * near; cam.y += (r.y - cam.y) * near; cam.yaw += Math.atan2(Math.sin(left), Math.cos(left)) * slow;
    const yaw = cam.yaw + cam.turn, ahead = 0.32 * cam.dist * Math.cos(cam.tilt), flatD = cam.dist * Math.cos(cam.tilt);
    const at = [cam.x + ahead * Math.cos(yaw), cam.y + ahead * Math.sin(yaw), 0.05];
    const eye = [at[0] - flatD * Math.cos(yaw), at[1] - flatD * Math.sin(yaw), 0.05 + cam.dist * Math.sin(cam.tilt)];
    vp = viewProjection(eye, at, 0.87, W / H, 0.05, 80);
    const reach = 3.2 + 1.8 * cam.dist, robot = [r.x, r.y, 0.1];
    const use = (p) => {
      gl.useProgram(p.p); gl.uniformMatrix4fv(p.u.vp, false, vp);
      if (p.u.eye) gl.uniform3fv(p.u.eye, eye);
      if (p.u.fog) gl.uniform3fv(p.u.fog, FOG);
      if (p.u.reach) gl.uniform1f(p.u.reach, reach);
      if (p.u.robot) gl.uniform3fv(p.u.robot, robot);
      if (p.u.rect) gl.uniform4fv(p.u.rect, map.rect);
      if (p.u.photo) {
        gl.uniform1i(p.u.photo, 1);
        gl.uniform3f(p.u.photoAt, covered.x * COVER_M, covered.y * COVER_M, scene.showPhoto && blocks.size ? 1 / (COVER_N * COVER_M) : 0);
      }
    };
    const withTexture = (t) => { gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, t); };
    const dynamic = (data) => { gl.bindBuffer(gl.ARRAY_BUFFER, stream); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(data), gl.STREAM_DRAW); };

    gl.viewport(0, 0, W, H); gl.clearColor(...FOG, 1); gl.clearStencil(0); gl.depthMask(true); gl.colorMask(true, true, true, true);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT | gl.STENCIL_BUFFER_BIT);
    gl.disable(gl.CULL_FACE); gl.disable(gl.STENCIL_TEST); gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

    // Everything flat on the floor, one after the other
    gl.disable(gl.DEPTH_TEST);
    use(pGround); withTexture(map.tex); gl.uniform1f(pGround.u.hasMap, map.has ? 1 : 0); gl.uniform1f(pGround.u.raised, scene.showWalls && walls.n ? 1 : 0);
    const R = reach * 1.8, [gx, gy] = [r.x, r.y];
    dynamic([gx - R, gy - R, 0, gx + R, gy - R, 0, gx - R, gy + R, 0, gx + R, gy + R, 0]);
    attribute(pGround, 'pos', stream, 3); gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    use(pTile); attribute(pTile, 'pos', unitQuad, 3);
    if (scene.showPhoto) for (const t of tiles.values()) { withTexture(t.tex); gl.uniform3f(pTile.u.place, t.x, t.y, t.size); gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4); }
    const strip = (all, half, tint) => {                      // a ribbon; neighbouring pieces share their edge, so no seams
      const points = all.filter((p, i) => i === 0 || Math.hypot(p.x - all[i - 1].x, p.y - all[i - 1].y) > 0.004);
      if (points.length < 2) return;
      const v = [], closed = Math.hypot(points[0].x - points.at(-1).x, points[0].y - points.at(-1).y) < 0.004;
      points.forEach((p, i) => {
        const a = points[i - 1] || (closed ? points.at(-2) : p), b = points[i + 1] || (closed ? points[1] : p);
        const n = Math.hypot(b.x - a.x, b.y - a.y) || 1, ox = -(b.y - a.y) / n * half, oy = (b.x - a.x) / n * half;
        v.push(p.x + ox, p.y + oy, 0, p.x - ox, p.y - oy, 0);
      });
      dynamic(v); use(pLine); gl.uniform4fv(pLine.u.tint, tint); attribute(pLine, 'pos', stream, 3); gl.drawArrays(gl.TRIANGLE_STRIP, 0, v.length / 3);
    };
    const circle = (x, y, rad) => Array.from({ length: 41 }, (_, i) => ({ x: x + rad * Math.cos(i * Math.PI / 20), y: y + rad * Math.sin(i * Math.PI / 20) }));
    if (scene.trail.length) strip([...scene.trail, r], 0.016, [0.22, 0.74, 0.97, 0.75]);
    if (scene.home) strip(circle(scene.home.x, scene.home.y, 0.17), 0.013, [0.23, 0.51, 0.96, 0.95]);
    for (const o of scene.objects) strip(circle(o.x, o.y, o.radius), 0.006, [...o.colour, o.unsure ? 0.25 : 0.45]);
    use(pShadow); gl.uniform3f(pShadow.u.place, r.x - .032 * Math.cos(r.yaw), r.y - .032 * Math.sin(r.yaw), 0.19); attribute(pShadow, 'pos', unitQuad, 3); gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);

    // Standing things
    gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL);
    if (walls.n && scene.showWalls) {
      if (scene.showPhoto && blocks.size) cover(r);
      gl.activeTexture(gl.TEXTURE1); gl.bindTexture(gl.TEXTURE_2D, covered.tex);
      use(pWall); gl.uniform1f(pWall.u.height, WALL_H); attribute(pWall, 'pos', walls.side, 4, 24, 0); attribute(pWall, 'n', walls.side, 2, 24, 16);
      gl.drawArrays(gl.TRIANGLES, 0, walls.n);
      // Tops: mark the inside of the outlines (holes cancel out), then paint one sheet at that height through the marks
      gl.enable(gl.STENCIL_TEST); gl.stencilFunc(gl.ALWAYS, 0, 1); gl.stencilOp(gl.KEEP, gl.INVERT, gl.INVERT); gl.colorMask(false, false, false, false); gl.depthMask(false);
      use(pLine); attribute(pLine, 'pos', walls.fan, 3); gl.drawArrays(gl.TRIANGLES, 0, walls.m);
      gl.colorMask(true, true, true, true); gl.depthMask(true); gl.stencilFunc(gl.NOTEQUAL, 0, 1); gl.stencilOp(gl.KEEP, gl.KEEP, gl.KEEP);
      const [x0, y0, w, h] = map.rect;
      use(pCap); withTexture(map.tex); dynamic([x0, y0, WALL_H, x0 + w, y0, WALL_H, x0, y0 + h, WALL_H, x0 + w, y0 + h, WALL_H]);
      attribute(pCap, 'pos', stream, 3); gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4); gl.disable(gl.STENCIL_TEST);
    }
    const drawRelief = (p, r) => {
      withTexture(r.tex); attribute(p, 'pos', r.pos, 3); attribute(p, 'uv', grid.uv, 2);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, r.idx); gl.drawElements(gl.TRIANGLES, r.n, gl.UNSIGNED_SHORT, 0);
    };
    if (blocks.size && scene.showPhoto) {
      use(pRelief); withTexture(present.tex); gl.uniform1f(pRelief.u.live, shape && scene.shapeFade >= 1 ? 1 : 0);
      gl.uniformMatrix4fv(pRelief.u.toLens, false, present.toLens); gl.uniform4fv(pRelief.u.lens, present.lens); gl.uniform2fv(pRelief.u.picture, present.picture);
      for (const b of blocks.values()) {
        if (!b.n) continue;
        gl.uniform3f(pRelief.u.place, b.x, b.y, 0);
        attribute(pRelief, 'pos', b.pos, 4, 0, 0, gl.UNSIGNED_SHORT); attribute(pRelief, 'col', b.col, 4, 0, 0, gl.UNSIGNED_BYTE, true);
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, b.idx); gl.drawElements(gl.TRIANGLES, b.n, gl.UNSIGNED_SHORT, 0);
      }
    }
    if (shape?.n && scene.shapeFade > 0) { use(pShape); gl.uniform1f(pShape.u.fade, scene.shapeFade); drawRelief(pShape, shape); }
    const solid = (b, x, y, z, a, sz, tint, veil = 1) => {
      use(pSolid); gl.uniform1f(pSolid.u.veil, veil); gl.uniform3f(pSolid.u.place, x, y, z); gl.uniform2f(pSolid.u.turn, Math.cos(a), Math.sin(a)); gl.uniform3fv(pSolid.u.size, sz); gl.uniform4fv(pSolid.u.tint, tint);
      attribute(pSolid, 'pos', b.buf, 3, 36, 0); attribute(pSolid, 'n', b.buf, 3, 36, 12); attribute(pSolid, 'col', b.buf, 3, 36, 24); gl.drawArrays(gl.TRIANGLES, 0, b.n);
    };
    solid(robotBody, r.x, r.y, 0, r.yaw, [1, 1, 1], [1.25, 1.25, 1.25, 1], 0);
    if (scene.scan.length) {
      dynamic(scene.scan.flatMap((p) => [p.x, p.y, LIDAR_Z])); use(pLine); gl.uniform1f(pLine.u.dot, 0.016); gl.uniform1f(pLine.u.px, H); gl.uniform4f(pLine.u.tint, 0.38, 0.72, 1, 0.95);
      attribute(pLine, 'pos', stream, 3); gl.drawArrays(gl.POINTS, 0, scene.scan.length);
    }
    const away = (o) => Math.hypot(o.x - eye[0], o.y - eye[1]);         // half transparent: the farthest first
    for (const o of scene.objects.filter((k) => k.body).sort((a, b) => away(b) - away(a))) {
      const person = o.body === 'person';
      solid(person ? personBody : thingBody, o.x, o.y, 0, o.yaw || 0, person ? [1, 1, 1] : sizeOf(o), [...o.colour.map((k) => k * 0.95), o.unsure ? 0.5 : 0.92]);
    }
    const err = gl.getError();
    if (err && err !== gl.CONTEXT_LOST_WEBGL && !view.error) { view.error = err; console.error('view3d: WebGL error ' + err); }
  };
  return view;
};
