/*
 * Chip and coolant physics for the Super Mini Mill simulator.
 *
 * Chips leave the cutter where each tooth exits the material, at a speed set
 * by the cutter's surface speed, lifted by the flute helix. They fly with
 * gravity and air drag, collide with the real machine geometry (enclosure
 * walls, door glass, table, vise, part, chip trough, spindle head) and settle
 * on whatever they hit. A wet chip or a coolant-wetted surface damps the
 * bounce and holds chips by adhesion, so chips stick to walls and glass when
 * flood coolant is on and slide off steep faces when dry.
 *
 * Coolant leaves the nozzles as jets, hits the tool, and is flung off by the
 * spinning cutter or runs down onto the part. Droplets splash on impact and
 * run down steep surfaces. Flowing coolant also flushes chips away from the
 * cut and washes them down sloped surfaces into the chip trough, where the
 * auger carries them out.
 *
 * Collision meshes are copied from the rendered scene into one uniform grid
 * per moving part (frame). Settled chips are drawn as instances parented to
 * their frame, so they ride along with the table, saddle, doors and head.
 * Most frames only translate; the hinged side doors also rotate, and are
 * collided in their own swinging coordinates.
 *
 * Loaded as a classic script before the main bundle. The bundle calls
 * window.__ChipFX(three, scene) and gets back update(state, dt) -> busy.
 * Units: millimetres and seconds. World +Y is up; machine Y is world -Z.
 */
(function () {
  'use strict';

  var G = 9810; // gravity, mm/s^2
  var rnd = Math.random;
  function uni(a, b) {
    return a + (b - a) * rnd();
  }
  function lerp(a, b, t) {
    return a + (b - a) * t;
  }
  function clamp(v, a, b) {
    return v < a ? a : v > b ? b : v;
  }

  // ---------------------------------------------------------------------------
  // Triangle soup in a uniform grid, with a segment cast (3D DDA).
  // ---------------------------------------------------------------------------
  function TriGrid(src, cell) {
    var n = (src.length / 9) | 0;
    var T = new Float32Array(n * 12);
    var mnx = Infinity, mny = Infinity, mnz = Infinity;
    var mxx = -Infinity, mxy = -Infinity, mxz = -Infinity;
    var k, o, i;
    for (k = 0; k < n; k++) {
      o = k * 9;
      var ax = src[o], ay = src[o + 1], az = src[o + 2];
      var e1x = src[o + 3] - ax, e1y = src[o + 4] - ay, e1z = src[o + 5] - az;
      var e2x = src[o + 6] - ax, e2y = src[o + 7] - ay, e2z = src[o + 8] - az;
      var cx = e1y * e2z - e1z * e2y, cy = e1z * e2x - e1x * e2z, cz = e1x * e2y - e1y * e2x;
      var cl = Math.sqrt(cx * cx + cy * cy + cz * cz);
      i = k * 12;
      T[i] = ax; T[i + 1] = ay; T[i + 2] = az;
      T[i + 3] = e1x; T[i + 4] = e1y; T[i + 5] = e1z;
      T[i + 6] = e2x; T[i + 7] = e2y; T[i + 8] = e2z;
      if (cl > 1e-9) {
        T[i + 9] = cx / cl; T[i + 10] = cy / cl; T[i + 11] = cz / cl;
      }
      for (var v = 0; v < 9; v += 3) {
        var x = src[o + v], y = src[o + v + 1], z = src[o + v + 2];
        if (x < mnx) mnx = x; if (x > mxx) mxx = x;
        if (y < mny) mny = y; if (y > mxy) mxy = y;
        if (z < mnz) mnz = z; if (z > mxz) mxz = z;
      }
    }
    mnx -= 1; mny -= 1; mnz -= 1; mxx += 1; mxy += 1; mxz += 1;
    // keep the cell count bounded for very large frames
    while (((mxx - mnx) / cell) * ((mxy - mny) / cell) * ((mxz - mnz) / cell) > 9e5) cell *= 1.25;
    var nx = Math.max(1, Math.ceil((mxx - mnx) / cell));
    var ny = Math.max(1, Math.ceil((mxy - mny) / cell));
    var nz = Math.max(1, Math.ceil((mxz - mnz) / cell));
    var cells = nx * ny * nz;
    var start = new Uint32Array(cells + 1);
    var half = cell * 0.5 + 0.05;
    var pass = function (fill, cursor, list) {
      for (var k = 0; k < n; k++) {
        var i = k * 12;
        var nX = T[i + 9], nY = T[i + 10], nZ = T[i + 11];
        if (nX === 0 && nY === 0 && nZ === 0) continue;
        var ax = T[i], ay = T[i + 1], az = T[i + 2];
        var bx = ax + T[i + 3], by = ay + T[i + 4], bz = az + T[i + 5];
        var qx = ax + T[i + 6], qy = ay + T[i + 7], qz = az + T[i + 8];
        var x0 = Math.max(0, Math.floor((Math.min(ax, bx, qx) - mnx) / cell));
        var x1 = Math.min(nx - 1, Math.floor((Math.max(ax, bx, qx) - mnx) / cell));
        var y0 = Math.max(0, Math.floor((Math.min(ay, by, qy) - mny) / cell));
        var y1 = Math.min(ny - 1, Math.floor((Math.max(ay, by, qy) - mny) / cell));
        var z0 = Math.max(0, Math.floor((Math.min(az, bz, qz) - mnz) / cell));
        var z1 = Math.min(nz - 1, Math.floor((Math.max(az, bz, qz) - mnz) / cell));
        var rad = half * (Math.abs(nX) + Math.abs(nY) + Math.abs(nZ));
        for (var iz = z0; iz <= z1; iz++) {
          var pz = mnz + (iz + 0.5) * cell - az;
          for (var iy = y0; iy <= y1; iy++) {
            var py = mny + (iy + 0.5) * cell - ay;
            for (var ix = x0; ix <= x1; ix++) {
              var px = mnx + (ix + 0.5) * cell - ax;
              var d = nX * px + nY * py + nZ * pz;
              if (d > rad || d < -rad) continue;
              var c = ix + nx * (iy + ny * iz);
              if (fill) list[cursor[c]++] = k;
              else start[c + 1]++;
            }
          }
        }
      }
    };
    pass(false);
    for (i = 0; i < cells; i++) start[i + 1] += start[i];
    var list = new Uint32Array(start[cells]);
    var cursor = start.slice(0, cells);
    pass(true, cursor, list);

    this.T = T;
    this.count = n;
    this.cell = cell;
    this.inv = 1 / cell;
    this.nx = nx; this.ny = ny; this.nz = nz;
    this.mnx = mnx; this.mny = mny; this.mnz = mnz;
    this.mxx = mnx + nx * cell; this.mxy = mny + ny * cell; this.mxz = mnz + nz * cell;
    this.start = start;
    this.list = list;
    this.stamp = new Uint32Array(n);
    this.q = 0;
    this.hx = 0; this.hy = 1; this.hz = 0;
  }

  // Segment o + d*t, t in [0, tmax). Returns the first hit t or Infinity and
  // leaves the hit normal, facing against d, in hx/hy/hz.
  TriGrid.prototype.cast = function (ox, oy, oz, dx, dy, dz, tmax) {
    var t0 = 0, t1 = tmax, a, b, s;
    if (Math.abs(dx) < 1e-12) { if (ox < this.mnx || ox > this.mxx) return Infinity; }
    else { a = (this.mnx - ox) / dx; b = (this.mxx - ox) / dx; if (a > b) { s = a; a = b; b = s; } if (a > t0) t0 = a; if (b < t1) t1 = b; if (t0 > t1) return Infinity; }
    if (Math.abs(dy) < 1e-12) { if (oy < this.mny || oy > this.mxy) return Infinity; }
    else { a = (this.mny - oy) / dy; b = (this.mxy - oy) / dy; if (a > b) { s = a; a = b; b = s; } if (a > t0) t0 = a; if (b < t1) t1 = b; if (t0 > t1) return Infinity; }
    if (Math.abs(dz) < 1e-12) { if (oz < this.mnz || oz > this.mxz) return Infinity; }
    else { a = (this.mnz - oz) / dz; b = (this.mxz - oz) / dz; if (a > b) { s = a; a = b; b = s; } if (a > t0) t0 = a; if (b < t1) t1 = b; if (t0 > t1) return Infinity; }

    var cell = this.cell, ic = this.inv, nx = this.nx, ny = this.ny, nz = this.nz;
    var px = ox + dx * t0, py = oy + dy * t0, pz = oz + dz * t0;
    var ix = clamp(Math.floor((px - this.mnx) * ic), 0, nx - 1);
    var iy = clamp(Math.floor((py - this.mny) * ic), 0, ny - 1);
    var iz = clamp(Math.floor((pz - this.mnz) * ic), 0, nz - 1);
    var sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1, sz = dz > 0 ? 1 : -1;
    var tdx = dx !== 0 ? Math.abs(cell / dx) : Infinity;
    var tdy = dy !== 0 ? Math.abs(cell / dy) : Infinity;
    var tdz = dz !== 0 ? Math.abs(cell / dz) : Infinity;
    var tnx = dx > 0 ? (this.mnx + (ix + 1) * cell - ox) / dx : dx < 0 ? (this.mnx + ix * cell - ox) / dx : Infinity;
    var tny = dy > 0 ? (this.mny + (iy + 1) * cell - oy) / dy : dy < 0 ? (this.mny + iy * cell - oy) / dy : Infinity;
    var tnz = dz > 0 ? (this.mnz + (iz + 1) * cell - oz) / dz : dz < 0 ? (this.mnz + iz * cell - oz) / dz : Infinity;

    var q = ++this.q;
    if (q >= 0xfffffff0) { this.stamp.fill(0); this.q = q = 1; }
    var T = this.T, st = this.stamp, start = this.start, list = this.list;
    var best = tmax, hit = -1;
    for (;;) {
      var c = ix + nx * (iy + ny * iz);
      for (var j = start[c], je = start[c + 1]; j < je; j++) {
        var k = list[j];
        if (st[k] === q) continue;
        st[k] = q;
        var i = k * 12;
        var e1x = T[i + 3], e1y = T[i + 4], e1z = T[i + 5];
        var e2x = T[i + 6], e2y = T[i + 7], e2z = T[i + 8];
        var pvx = dy * e2z - dz * e2y, pvy = dz * e2x - dx * e2z, pvz = dx * e2y - dy * e2x;
        var det = e1x * pvx + e1y * pvy + e1z * pvz;
        if (det > -1e-12 && det < 1e-12) continue;
        var inv = 1 / det;
        var tvx = ox - T[i], tvy = oy - T[i + 1], tvz = oz - T[i + 2];
        var u = (tvx * pvx + tvy * pvy + tvz * pvz) * inv;
        if (u < 0 || u > 1) continue;
        var qvx = tvy * e1z - tvz * e1y, qvy = tvz * e1x - tvx * e1z, qvz = tvx * e1y - tvy * e1x;
        var w = (dx * qvx + dy * qvy + dz * qvz) * inv;
        if (w < 0 || u + w > 1) continue;
        var t = (e2x * qvx + e2y * qvy + e2z * qvz) * inv;
        if (t >= -1e-7 && t < best) { best = t; hit = k; }
      }
      var te = tnx < tny ? (tnx < tnz ? tnx : tnz) : tny < tnz ? tny : tnz;
      if (best <= te || te > t1) break;
      if (te === tnx) { ix += sx; if (ix < 0 || ix >= nx) break; tnx += tdx; }
      else if (te === tny) { iy += sy; if (iy < 0 || iy >= ny) break; tny += tdy; }
      else { iz += sz; if (iz < 0 || iz >= nz) break; tnz += tdz; }
    }
    if (hit < 0) return Infinity;
    var h = hit * 12, hx = T[h + 9], hy = T[h + 10], hz = T[h + 11];
    if (hx * dx + hy * dy + hz * dz > 0) { hx = -hx; hy = -hy; hz = -hz; }
    this.hx = hx; this.hy = hy; this.hz = hz;
    return best < 0 ? 0 : best;
  };

  // ---------------------------------------------------------------------------
  // Settled chips of one frame, drawn as instances parented to that frame.
  // ---------------------------------------------------------------------------
  function RestSet(three, parent, cap, geo, mat) {
    var mesh = new three.InstancedMesh(geo, mat, cap);
    mesh.count = 0;
    mesh.frustumCulled = false;
    mesh.userData.noCollide = 1;
    mesh.raycast = function () {};
    mesh.instanceMatrix.setUsage(three.DynamicDrawUsage);
    parent.add(mesh);
    this.mesh = mesh;
    this.m = mesh.instanceMatrix.array;
    this.cap = cap;
    this.n = 0;
    this.p = new Float32Array(cap * 3); // frame-local position
    this.nrm = new Float32Array(cap * 3); // frame-local surface normal
    this.s = new Float32Array(cap); // size
    this.dirty = false;
  }
  RestSet.prototype.remove = function (i) {
    var last = --this.n, p = this.p, q = this.nrm, m = this.m;
    if (i !== last) {
      p[i * 3] = p[last * 3]; p[i * 3 + 1] = p[last * 3 + 1]; p[i * 3 + 2] = p[last * 3 + 2];
      q[i * 3] = q[last * 3]; q[i * 3 + 1] = q[last * 3 + 1]; q[i * 3 + 2] = q[last * 3 + 2];
      this.s[i] = this.s[last];
      for (var k = 0; k < 16; k++) m[i * 16 + k] = m[last * 16 + k];
    }
    this.mesh.count = this.n;
    this.dirty = true;
  };
  RestSet.prototype.clear = function () {
    this.n = 0;
    this.mesh.count = 0;
    this.dirty = true;
  };
  RestSet.prototype.flush = function () {
    if (!this.dirty) return;
    this.dirty = false;
    this.mesh.instanceMatrix.needsUpdate = true;
    this.mesh.visible = this.n > 0;
  };

  // ---------------------------------------------------------------------------
  function create(three, sc) {
    var Vector3 = three.Vector3, Matrix4 = three.Matrix4, Quaternion = three.Quaternion;
    var chipGeo = new three.TorusGeometry(0.84, 0.22, 4, 8, Math.PI * 1.44);
    var chipMat = sc.material;
    var tools = sc.tools;

    var _m = new Matrix4(), _q = new Quaternion(), _q2 = new Quaternion(), _qi = new Quaternion();
    var _v1 = new Vector3(), _v2 = new Vector3(), _v3 = new Vector3(), _sc = new Vector3();
    var _fv = new Vector3(); // frame velocity at a point (see velAt)
    var _p = new Vector3(), _s = new Vector3(), _n = new Vector3(), _a = new Vector3();
    var Z = new Vector3(0, 0, 1);

    // Writes a chip instance matrix lying on a surface with normal n.
    function flatMatrix(out, o, x, y, z, nx, ny, nz, size, spin, tilt) {
      _n.set(nx, ny, nz);
      _q.setFromUnitVectors(Z, _n);
      _q2.setFromAxisAngle(Z, spin);
      _q.multiply(_q2);
      if (tilt) {
        _a.set(Math.cos(spin * 3.1), Math.sin(spin * 3.1), 0);
        _q2.setFromAxisAngle(_a, tilt);
        _q.multiply(_q2);
      }
      var lift = 0.2 * size;
      _p.set(x + nx * lift, y + ny * lift, z + nz * lift);
      _s.set(size, size, size);
      _m.compose(_p, _q, _s);
      _m.toArray(out, o);
    }

    // ----- frames -------------------------------------------------------------
    function Frame(name, obj, opt) {
      this.name = name;
      this.obj = obj;
      this.skip = opt.skip || null;
      this.cell = opt.cell;
      this.stock = !!opt.stock;
      this.grid = null;
      this.built = false;
      this.pos = new Vector3();
      this.prev = new Vector3();
      this.vel = new Vector3();
      this.a = new Vector3(); // substep start position
      this.b = new Vector3(); // substep end position
      this.first = true;
      this.rot = !!opt.rot; // frame rotates as well as translates (hinged doors)
      this.q = new Quaternion(); // world orientation
      this.qp = new Quaternion(); // previous orientation
      this.qa = new Quaternion(); // substep start orientation
      this.qb = new Quaternion(); // substep end orientation
      this.qaI = new Quaternion(); // their inverses, for world -> local
      this.qbI = new Quaternion();
      this.w = new Vector3(); // angular velocity, rad/s
      this.box = [0, 0, 0, 0, 0, 0]; // world AABB
      this.rest = new RestSet(three, obj, opt.cap, chipGeo, chipMat);
      this.scan = 0;
    }
    Frame.prototype.build = function () {
      var obj = this.obj, skip = this.skip;
      obj.updateWorldMatrix(true, true);
      var inv = new Matrix4().copy(obj.matrixWorld).invert();
      var rel = new Matrix4(), v = new Vector3();
      var out = [];
      (function visit(o) {
        if (skip && skip(o)) return;
        if (o !== obj && !o.visible) return;
        if (o.isMesh && !o.isInstancedMesh && !o.userData.noCollide) {
          var mat = o.material;
          var decal = mat && !Array.isArray(mat) && ((mat.transparent && mat.map) || mat.isShadowMaterial);
          var pos = o.geometry && o.geometry.attributes.position;
          if (!decal && pos) {
            rel.multiplyMatrices(inv, o.matrixWorld);
            var idx = o.geometry.index, cnt = idx ? idx.count : pos.count;
            for (var j = 0; j + 2 < cnt; j++) {
              v.fromBufferAttribute(pos, idx ? idx.getX(j) : j).applyMatrix4(rel);
              out.push(v.x, v.y, v.z);
            }
            // trim a partial triangle at the end, if any
            out.length -= (out.length % 9);
          }
        }
        for (var c = 0; c < o.children.length; c++) visit(o.children[c]);
      })(obj);
      this.grid = out.length ? new TriGrid(out, this.cell) : null;
      this.built = true;
    };
    Frame.prototype.sync = function (dt) {
      this.obj.updateWorldMatrix(true, false);
      this.prev.copy(this.pos);
      if (this.rot) {
        this.qp.copy(this.q);
        this.obj.matrixWorld.decompose(this.pos, this.q, _sc);
        if (this.first) this.qp.copy(this.q);
        this.qa.copy(this.q); this.qb.copy(this.q);
        this.qaI.copy(this.q).invert(); this.qbI.copy(this.qaI);
      } else this.pos.setFromMatrixPosition(this.obj.matrixWorld);
      if (this.first) { this.prev.copy(this.pos); this.first = false; }
      this.vel.subVectors(this.pos, this.prev).multiplyScalar(dt > 0 ? 1 / dt : 0);
      if (this.rot) return this.syncRot(dt);
      var g = this.grid, b = this.box, p = this.pos;
      var lo = Math.min(p.x, this.prev.x), hi = Math.max(p.x, this.prev.x);
      if (g) {
        b[0] = g.mnx + lo; b[3] = g.mxx + hi;
        b[1] = g.mny + Math.min(p.y, this.prev.y); b[4] = g.mxy + Math.max(p.y, this.prev.y);
        b[2] = g.mnz + Math.min(p.z, this.prev.z); b[5] = g.mxz + Math.max(p.z, this.prev.z);
      } else {
        b[0] = b[1] = b[2] = Infinity; b[3] = b[4] = b[5] = -Infinity;
      }
      if (this.stock && stock) {
        var hx = stock.halfX + 1, hz = stock.halfY + 1;
        b[0] = Math.min(b[0], lo - hx); b[3] = Math.max(b[3], hi + hx);
        b[1] = Math.min(b[1], p.y + stock.top - stock.blank.height - 1); b[4] = Math.max(b[4], p.y + stock.top + 1);
        b[2] = Math.min(b[2], Math.min(p.z, this.prev.z) - hz); b[5] = Math.max(b[5], Math.max(p.z, this.prev.z) + hz);
      }
    };

    // Rotating frame: angular velocity and a world box around the grid as it
    // stands at the start and the end of the step.
    Frame.prototype.syncRot = function (dt) {
      _q.copy(this.qp).invert().premultiply(this.q); // q * qp^-1
      if (_q.w < 0) { _q.x = -_q.x; _q.y = -_q.y; _q.z = -_q.z; _q.w = -_q.w; }
      var sn = Math.sqrt(_q.x * _q.x + _q.y * _q.y + _q.z * _q.z);
      var ang = 2 * Math.atan2(sn, _q.w);
      if (sn > 1e-9 && dt > 0) this.w.set(_q.x, _q.y, _q.z).multiplyScalar(ang / sn / dt);
      else this.w.set(0, 0, 0);
      var g = this.grid, b = this.box;
      b[0] = b[1] = b[2] = Infinity; b[3] = b[4] = b[5] = -Infinity;
      if (!g) return;
      // the arc between the two poses bulges past both by at most r(1 - cos(ang/2))
      var pad = 2 + Math.hypot(g.mxx - g.mnx, g.mxy - g.mny, g.mxz - g.mnz) * (1 - Math.cos(ang / 2));
      for (var s = 0; s < 2; s++) {
        var Q = s ? this.q : this.qp, P = s ? this.pos : this.prev;
        for (var c = 0; c < 8; c++) {
          _v1.set(c & 1 ? g.mxx : g.mnx, c & 2 ? g.mxy : g.mny, c & 4 ? g.mxz : g.mnz).applyQuaternion(Q).add(P);
          if (_v1.x < b[0]) b[0] = _v1.x; if (_v1.x > b[3]) b[3] = _v1.x;
          if (_v1.y < b[1]) b[1] = _v1.y; if (_v1.y > b[4]) b[4] = _v1.y;
          if (_v1.z < b[2]) b[2] = _v1.z; if (_v1.z > b[5]) b[5] = _v1.z;
        }
      }
      b[0] -= pad; b[1] -= pad; b[2] -= pad; b[3] += pad; b[4] += pad; b[5] += pad;
    };
    // Velocity of frame F's material at world point (x, y, z), into _fv.
    function velAt(F, x, y, z) {
      if (!F.rot) return _fv.copy(F.vel);
      var w = F.w, rx = x - F.pos.x, ry = y - F.pos.y, rz = z - F.pos.z;
      return _fv.set(F.vel.x + w.y * rz - w.z * ry, F.vel.y + w.z * rx - w.x * rz, F.vel.z + w.x * ry - w.y * rx);
    }
    // World <-> frame-local (current pose) for settled chips.
    function toLocal(F, x, y, z, out) {
      out.set(x - F.pos.x, y - F.pos.y, z - F.pos.z);
      if (F.rot) out.applyQuaternion(_qi.copy(F.q).invert());
      return out;
    }
    function toWorld(F, x, y, z, out) {
      out.set(x, y, z);
      if (F.rot) out.applyQuaternion(F.q);
      return out.add(F.pos);
    }
    function dirWorld(F, x, y, z, out) {
      out.set(x, y, z);
      return F.rot ? out.applyQuaternion(F.q) : out;
    }

    var frames = [];
    function addFrame(name, obj, opt) {
      if (!obj) return null;
      var f = new Frame(name, obj, opt);
      f.index = frames.length;
      frames.push(f);
      return f;
    }
    var headSkip = (sc.headSkip || []).filter(Boolean);
    var fStatic = addFrame('static', sc.statics || sc.root, { cell: 40, cap: 2000 });
    var sides = (sc.sides || []).filter(Boolean);
    var fEncl = addFrame('enclosure', sc.enclosure, {
      cell: 36, cap: 7000,
      skip: function (o) { return o === sc.door || o === sc.pendant || sides.indexOf(o) >= 0; },
    });
    var fDoor = addFrame('door', sc.door, { cell: 24, cap: 3000 });
    sides.forEach(function (o, k) {
      addFrame(sides.length === 2 ? (k ? 'sideR' : 'sideL') : 'side' + k, o, { cell: 24, cap: 2500, rot: true });
    });
    var fTrough = addFrame('trough', sc.trough, { cell: 30, cap: 2000 });
    addFrame('saddle', sc.saddle, { cell: 24, cap: 1500, skip: function (o) { return o === sc.slide; } });
    var fTable = addFrame('table', sc.slide, { cell: 10, cap: 6000, stock: true });
    var fHead = addFrame('head', sc.head, {
      cell: 16, cap: 800,
      skip: function (o) { return headSkip.indexOf(o) >= 0; },
    });
    var troughBox = sc.trough && sc.trough.userData.trough; // [x0, x1, zc, yb, halfWidth]

    // ----- stock heightfield (table-frame local coordinates) ----------------
    var stock = null;
    function H(x, z) {
      var s = Math.round((x + stock.halfX) / stock.pitchX);
      var c = Math.round((-z + stock.halfY) / stock.pitchY);
      if (s < 0 || s >= stock.cols || c < 0 || c >= stock.rows) return -1e9;
      return stock.top + stock.heights[c * stock.cols + s];
    }
    function Hc(x, z) {
      return H(clamp(x, -stock.halfX, stock.halfX), clamp(z, -stock.halfY, stock.halfY));
    }
    // material height relative to the stock top at machine (x, y)
    function Hm(x, y) {
      if (Math.abs(x) > stock.halfX || Math.abs(y) > stock.halfY) return -Infinity;
      var s = Math.round((x + stock.halfX) / stock.pitchX);
      var c = Math.round((y + stock.halfY) / stock.pitchY);
      return stock.heights[c * stock.cols + s];
    }
    var sHit = { x: 0, y: 1, z: 0, fix: NaN };
    function stockCast(ax, ay, az, dx, dy, dz, tmax) {
      var hx = stock.halfX, hz = stock.halfY, top = stock.top, bot = top - stock.blank.height;
      var t0 = 0, t1 = tmax, axis = -1, sign = 0, a, b, s, sg;
      if (Math.abs(dx) < 1e-12) { if (ax < -hx || ax > hx) return Infinity; }
      else { a = (-hx - ax) / dx; b = (hx - ax) / dx; sg = -1; if (a > b) { s = a; a = b; b = s; sg = 1; } if (a > t0) { t0 = a; axis = 0; sign = sg; } if (b < t1) t1 = b; if (t0 > t1) return Infinity; }
      if (Math.abs(dy) < 1e-12) { if (ay < bot || ay > top + 0.01) return Infinity; }
      else { a = (bot - ay) / dy; b = (top + 0.01 - ay) / dy; sg = -1; if (a > b) { s = a; a = b; b = s; sg = 1; } if (a > t0) { t0 = a; axis = 1; sign = sg; } if (b < t1) t1 = b; if (t0 > t1) return Infinity; }
      if (Math.abs(dz) < 1e-12) { if (az < -hz || az > hz) return Infinity; }
      else { a = (-hz - az) / dz; b = (hz - az) / dz; sg = -1; if (a > b) { s = a; a = b; b = s; sg = 1; } if (a > t0) { t0 = a; axis = 2; sign = sg; } if (b < t1) t1 = b; if (t0 > t1) return Infinity; }
      sHit.fix = NaN;
      var px = ax + dx * t0, py = ay + dy * t0, pz = az + dz * t0;
      var h = H(px, pz);
      if (py < h) {
        if (t0 > 0 && axis === 0) { sHit.x = sign; sHit.y = 0; sHit.z = 0; return t0; }
        if (t0 > 0 && axis === 2) { sHit.x = 0; sHit.y = 0; sHit.z = sign; return t0; }
        if (t0 > 0 && axis === 1 && sign < 0) { sHit.x = 0; sHit.y = -1; sHit.z = 0; return t0; }
        // started inside material: push out on top
        sHit.x = 0; sHit.y = 1; sHit.z = 0; sHit.fix = h + 0.25;
        return 0;
      }
      var len = Math.sqrt(dx * dx + dy * dy + dz * dz);
      var steps = clamp(Math.ceil(((t1 - t0) * len) / 0.9), 1, 180);
      var tp = t0;
      for (var i = 1; i <= steps; i++) {
        var t = t0 + ((t1 - t0) * i) / steps;
        px = ax + dx * t; py = ay + dy * t; pz = az + dz * t;
        if (py < H(px, pz)) {
          var lo = tp, hi = t;
          for (var r = 0; r < 5; r++) {
            var m = (lo + hi) * 0.5;
            if (ay + dy * m < H(ax + dx * m, az + dz * m)) hi = m;
            else lo = m;
          }
          px = ax + dx * hi; pz = az + dz * hi;
          var e = Math.max(0.6, stock.pitchX * 2);
          var gx = (Hc(px + e, pz) - Hc(px - e, pz)) / (2 * e);
          var gz = (Hc(px, pz + e) - Hc(px, pz - e)) / (2 * e);
          var nx = -gx, ny = 1, nz = -gz, nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
          // wall hit from the side with a weak gradient: face back along travel
          if (ay + dy * lo < H(px, pz) - 0.3 && Math.abs(gx) + Math.abs(gz) < 0.3) {
            nx = -dx; ny = 0; nz = -dz; nl = Math.sqrt(nx * nx + nz * nz) || 1;
          }
          sHit.x = nx / nl; sHit.y = ny / nl; sHit.z = nz / nl;
          return lo;
        }
        tp = t;
      }
      return Infinity;
    }

    // ----- cast a world segment against every frame ---------------------------
    // hit.px/py/pz: the contact point where it lies on the frame at the end of
    // the step (the frame may have moved or turned since the segment started)
    var hit = { t: 1, x: 0, y: 1, z: 0, f: null, fix: NaN, px: 0, py: 0, pz: 0 };
    function castAll(ax, ay, az, bx, by, bz, settled) {
      var best = 1, fr = null, nx = 0, ny = 1, nz = 0, fix = NaN;
      var lax = 0, lay = 0, laz = 0, ldx = 0, ldy = 0, ldz = 0;
      var lx = ax < bx ? ax : bx, hx = ax < bx ? bx : ax;
      var ly = ay < by ? ay : by, hy = ay < by ? by : ay;
      var lz = az < bz ? az : bz, hz = az < bz ? bz : az;
      for (var k = 0; k < frames.length; k++) {
        var F = frames[k], B = F.box;
        if (lx > B[3] || hx < B[0] || ly > B[4] || hy < B[1] || lz > B[5] || hz < B[2]) continue;
        var A = settled ? F.b : F.a;
        var oax = ax - A.x, oay = ay - A.y, oaz = az - A.z;
        var dx = bx - F.b.x - oax, dy = by - F.b.y - oay, dz = bz - F.b.z - oaz;
        if (F.rot) {
          // segment start in the frame's pose at the start, end in its pose at the end
          _v1.set(oax, oay, oaz).applyQuaternion(settled ? F.qbI : F.qaI);
          _v2.set(bx - F.b.x, by - F.b.y, bz - F.b.z).applyQuaternion(F.qbI);
          oax = _v1.x; oay = _v1.y; oaz = _v1.z;
          dx = _v2.x - oax; dy = _v2.y - oay; dz = _v2.z - oaz;
        }
        var t;
        if (F.grid) {
          t = F.grid.cast(oax, oay, oaz, dx, dy, dz, best);
          if (t < best) {
            best = t; fr = F; nx = F.grid.hx; ny = F.grid.hy; nz = F.grid.hz; fix = NaN;
            lax = oax; lay = oay; laz = oaz; ldx = dx; ldy = dy; ldz = dz;
          }
        }
        if (F.stock && stock) {
          t = stockCast(oax, oay, oaz, dx, dy, dz, best);
          if (t < best || (t === 0 && best === 0)) {
            best = t; fr = F; nx = sHit.x; ny = sHit.y; nz = sHit.z;
            fix = isNaN(sHit.fix) ? NaN : sHit.fix + F.b.y;
            lax = oax; lay = oay; laz = oaz; ldx = dx; ldy = dy; ldz = dz;
          }
        }
      }
      if (by < 0 && ay >= 0) {
        var tf = ay / (ay - by);
        if (tf < best) {
          best = tf; fr = null; nx = 0; ny = 1; nz = 0; fix = NaN;
          hit.t = best; hit.x = 0; hit.y = 1; hit.z = 0; hit.f = fStatic; hit.fix = NaN;
          hit.px = ax + (bx - ax) * tf; hit.py = 0; hit.pz = az + (bz - az) * tf;
          return true;
        }
      }
      if (!fr) return false;
      _v3.set(lax + ldx * best, lay + ldy * best, laz + ldz * best);
      if (fr.rot) {
        _v3.applyQuaternion(fr.qb);
        _v1.set(nx, ny, nz).applyQuaternion(fr.qb);
        nx = _v1.x; ny = _v1.y; nz = _v1.z;
      }
      hit.px = _v3.x + fr.b.x; hit.py = _v3.y + fr.b.y; hit.pz = _v3.z + fr.b.z;
      hit.t = best; hit.x = nx; hit.y = ny; hit.z = nz; hit.f = fr; hit.fix = fix;
      return true;
    }

    // ----- dynamic chips ------------------------------------------------------
    var MAXC = 1100;
    var C = {
      px: new Float32Array(MAXC), py: new Float32Array(MAXC), pz: new Float32Array(MAXC),
      vx: new Float32Array(MAXC), vy: new Float32Array(MAXC), vz: new Float32Array(MAXC),
      nx: new Float32Array(MAXC), ny: new Float32Array(MAXC), nz: new Float32Array(MAXC),
      ct: new Float32Array(MAXC), // time since last contact
      rest: new Float32Array(MAXC), // time spent nearly still in contact
      fr: new Int8Array(MAXC), // frame index of last contact
      size: new Float32Array(MAXC),
      wet: new Float32Array(MAXC),
      wash: new Float32Array(MAXC), // time left being carried by flowing coolant
      adh: new Float32Array(MAXC), // per-chip adhesion factor
      spin: new Float32Array(MAXC), rate: new Float32Array(MAXC),
      ax: new Float32Array(MAXC), ay: new Float32Array(MAXC), az: new Float32Array(MAXC),
      age: new Float32Array(MAXC),
      n: 0,
    };
    var flyMesh = new three.InstancedMesh(chipGeo, chipMat, MAXC);
    flyMesh.count = 0;
    flyMesh.frustumCulled = false;
    flyMesh.userData.noCollide = 1;
    flyMesh.raycast = function () {};
    flyMesh.instanceMatrix.setUsage(three.DynamicDrawUsage);
    sc.root.add(flyMesh);

    function addChip(x, y, z, vx, vy, vz, size, wet) {
      if (C.n >= MAXC) return -1;
      var i = C.n++;
      C.px[i] = x; C.py[i] = y; C.pz[i] = z;
      C.vx[i] = vx; C.vy[i] = vy; C.vz[i] = vz;
      C.nx[i] = 0; C.ny[i] = 1; C.nz[i] = 0;
      C.ct[i] = 10; C.rest[i] = 0; C.fr[i] = -1;
      C.size[i] = size; C.wet[i] = wet; C.wash[i] = 0;
      C.adh[i] = uni(0.6, 1.4);
      C.spin[i] = rnd() * 6.283; C.rate[i] = uni(15, 70) * (rnd() < 0.5 ? -1 : 1);
      var ax = rnd() - 0.5, ay = rnd() - 0.5, az = rnd() - 0.5, al = Math.sqrt(ax * ax + ay * ay + az * az) || 1;
      C.ax[i] = ax / al; C.ay[i] = ay / al; C.az[i] = az / al;
      C.age[i] = 0;
      return i;
    }
    function removeChip(i) {
      var l = --C.n;
      if (i === l) return;
      for (var key in C) {
        if (key !== 'n') C[key][i] = C[key][l];
      }
    }
    function sleepChip(i) {
      var F = frames[C.fr[i]] || fStatic;
      var R = F.rest;
      if (R.n >= R.cap) R.remove((rnd() * R.n) | 0);
      var j = R.n++;
      toLocal(F, C.px[i], C.py[i], C.pz[i], _v1);
      var x = _v1.x, y = _v1.y, z = _v1.z;
      _v2.set(C.nx[i], C.ny[i], C.nz[i]);
      if (F.rot) _v2.applyQuaternion(_qi.copy(F.q).invert());
      R.p[j * 3] = x; R.p[j * 3 + 1] = y; R.p[j * 3 + 2] = z;
      R.nrm[j * 3] = _v2.x; R.nrm[j * 3 + 1] = _v2.y; R.nrm[j * 3 + 2] = _v2.z;
      R.s[j] = C.size[i];
      flatMatrix(R.m, j * 16, x, y, z, _v2.x, _v2.y, _v2.z, C.size[i], C.spin[i], uni(-0.35, 0.35));
      R.mesh.count = R.n;
      R.dirty = true;
      removeChip(i);
    }
    // Turns settled chip j of frame F back into a moving chip.
    function wake(F, j, vx, vy, vz, wash) {
      var R = F.rest;
      toWorld(F, R.p[j * 3], R.p[j * 3 + 1], R.p[j * 3 + 2], _v1);
      velAt(F, _v1.x, _v1.y, _v1.z);
      var i = addChip(_v1.x, _v1.y, _v1.z, vx + _fv.x, vy + _fv.y, vz + _fv.z, R.s[j], 1);
      if (i < 0) return -1; // no room to simulate it: leave it where it lies
      dirWorld(F, R.nrm[j * 3], R.nrm[j * 3 + 1], R.nrm[j * 3 + 2], _v2);
      C.nx[i] = _v2.x; C.ny[i] = _v2.y; C.nz[i] = _v2.z;
      C.ct[i] = 0; C.fr[i] = F.index; C.wash[i] = wash || 0;
      // lift slightly off the surface so the first cast sees it
      C.px[i] += C.nx[i] * 0.3; C.py[i] += C.ny[i] * 0.3; C.pz[i] += C.nz[i] * 0.3;
      R.remove(j);
      return i;
    }

    // ----- coolant droplets ---------------------------------------------------
    var MAXD = 1500, MAXR = 600;
    var D = {
      px: new Float32Array(MAXD), py: new Float32Array(MAXD), pz: new Float32Array(MAXD),
      vx: new Float32Array(MAXD), vy: new Float32Array(MAXD), vz: new Float32Array(MAXD),
      life: new Float32Array(MAXD), gen: new Uint8Array(MAXD), n: 0,
    };
    var Rn = {
      px: new Float32Array(MAXR), py: new Float32Array(MAXR), pz: new Float32Array(MAXR),
      nx: new Float32Array(MAXR), ny: new Float32Array(MAXR), nz: new Float32Array(MAXR),
      sp: new Float32Array(MAXR), life: new Float32Array(MAXR), ph: new Float32Array(MAXR),
      n: 0,
    };
    function addDrop(x, y, z, vx, vy, vz, life, gen) {
      if (D.n >= MAXD) return -1;
      var i = D.n++;
      D.px[i] = x; D.py[i] = y; D.pz[i] = z;
      D.vx[i] = vx; D.vy[i] = vy; D.vz[i] = vz;
      D.life[i] = life; D.gen[i] = gen;
      return i;
    }
    function removeDrop(i) {
      var l = --D.n;
      if (i === l) return;
      D.px[i] = D.px[l]; D.py[i] = D.py[l]; D.pz[i] = D.pz[l];
      D.vx[i] = D.vx[l]; D.vy[i] = D.vy[l]; D.vz[i] = D.vz[l];
      D.life[i] = D.life[l]; D.gen[i] = D.gen[l];
    }
    function addRunner(x, y, z, nx, ny, nz) {
      if (Rn.n >= MAXR) return;
      var i = Rn.n++;
      Rn.px[i] = x; Rn.py[i] = y; Rn.pz[i] = z;
      Rn.nx[i] = nx; Rn.ny[i] = ny; Rn.nz[i] = nz;
      Rn.sp[i] = uni(35, 170); Rn.life[i] = uni(0.6, 2.4); Rn.ph[i] = rnd() * 6.283;
    }
    function removeRunner(i) {
      var l = --Rn.n;
      if (i === l) return;
      for (var key in Rn) {
        if (key !== 'n') Rn[key][i] = Rn[key][l];
      }
    }

    var sprite = sc.texture(32, 32, function (g) {
      var r = g.createRadialGradient(16, 16, 1, 16, 16, 15);
      r.addColorStop(0, '#fff');
      r.addColorStop(1, '#fff0');
      g.fillStyle = r;
      g.fillRect(0, 0, 32, 32);
    });
    function makePoints(cap, size, opacity) {
      var geo = new three.BufferGeometry();
      var attr = new three.BufferAttribute(new Float32Array(cap * 3), 3);
      attr.setUsage(three.DynamicDrawUsage);
      geo.setAttribute('position', attr);
      geo.setDrawRange(0, 0);
      var pts = new three.Points(geo, new three.PointsMaterial({
        color: 13759231, size: size, opacity: opacity, transparent: true, depthWrite: false, map: sprite,
      }));
      pts.frustumCulled = false;
      pts.userData.noCollide = 1;
      pts.raycast = function () {};
      sc.root.add(pts);
      return pts;
    }
    var dropPts = makePoints(MAXD, 2.3, 0.72);
    var runPts = makePoints(MAXR, 3.2, 0.5);

    // ----- per-run state ------------------------------------------------------
    var gen = -1, sig = '', lastRemoved = 0, lastRev = -1, spawnAcc = 0, dropAcc = 0;
    var surfWet = 0; // how wet the machine's surfaces are, 0..1
    var builtAll = false;
    var eng = new Float32Array(32);

    function clearAll() {
      C.n = 0; D.n = 0; Rn.n = 0;
      for (var k = 0; k < frames.length; k++) frames[k].rest.clear();
    }

    // ----- chip generation at the cutter --------------------------------------
    function spawnChips(st, dt) {
      var dv = st.stock.removed - lastRemoved;
      lastRemoved = st.stock.removed;
      var P = st.physical;
      var cutting = dv > 0 && st.rpm > 0 && (st.running || st.jogDir);
      if (!cutting) return;
      var tool = tools[st.modal.tool - 1];
      if (!tool || !tool.diameter) return;
      var r = tool.diameter / 2;
      var spin = st.modal.spindle < 0 ? -1 : 1;
      var vs = (st.rpm * Math.PI / 30) * r; // cutter surface speed, mm/s
      var per = clamp(r * 0.7, 1.5, 10); // mm^3 of stock per drawn chip
      spawnAcc = Math.min(spawnAcc + dv / per, 16);
      var n = Math.min(Math.floor(spawnAcc), 14);
      spawnAcc -= n;
      if (!n) return;

      var kind = tool.kind || '';
      var drill = /Drill|Tap|Reamer/.test(kind);
      var face = /Face/.test(kind);
      var size0 = clamp(r / 3, 0.8, 2.2);
      var wet = st.modal.coolant ? 1 : 0;
      var fv = fTable.vel, top = stock.top;

      // which part of the cutter's rim is in material
      var K = 32, list = [], exits = [];
      for (var k = 0; k < K; k++) {
        var th = (k / K) * Math.PI * 2;
        var h = Hm(P.x + (r + 0.5) * Math.cos(th), P.y + (r + 0.5) * Math.sin(th));
        eng[k] = h > P.z + 0.05 ? h : NaN;
        if (eng[k] === eng[k]) list.push(k);
      }
      for (var q = 0; q < list.length; q++) {
        // a tooth moving with the spindle leaves the material here
        var nk = (list[q] - spin + K) % K;
        if (eng[nk] !== eng[nk]) exits.push(list[q]);
      }

      for (var c = 0; c < n; c++) {
        var ki = exits.length && rnd() < 0.75 ? exits[(rnd() * exits.length) | 0]
          : list.length ? list[(rnd() * list.length) | 0] : -1;
        var a = ki >= 0 ? ((ki + uni(-0.5, 0.5)) / K) * Math.PI * 2 : rnd() * Math.PI * 2;
        var cs = Math.cos(a), sn = Math.sin(a);
        var cutTop = ki >= 0 ? Math.min(eng[ki], 0) : Math.min(0, P.z + 1);
        var depth = Math.max(0.3, cutTop - P.z);
        var rr = r * uni(0.72, 0.95);
        var mx = P.x + rr * cs, my = P.y + rr * sn;
        var y = drill ? top + cutTop + 0.6 : top + P.z + uni(0.2, depth);
        // world position: table-frame local + frame position (frames only translate)
        var x = mx + fTable.pos.x, wy = y + fTable.pos.y, z = -my + fTable.pos.z;
        // radial (cs, 0, -sn) and tangential spin*(sn, 0, cs) in world axes
        var sp, vx, vy, vz;
        if (drill) {
          sp = vs * uni(0.1, 0.35);
          vy = uni(600, 1900);
          vx = spin * sn * sp + cs * uni(100, 400);
          vz = spin * cs * sp - sn * uni(100, 400);
        } else {
          sp = vs * (face ? uni(0.5, 0.95) : uni(0.35, 0.85));
          vy = sp * (face ? uni(0.03, 0.2) : uni(0.18, 0.6));
          var out = sp * uni(0, 0.25);
          vx = spin * sn * sp + cs * out;
          vz = spin * cs * sp - sn * out;
        }
        var j = sp * 0.12 + 60;
        vx += uni(-j, j) + fv.x; vy += uni(-j, j) * 0.5 + fv.y; vz += uni(-j, j) + fv.z;
        var vmax = 14000, vl = Math.sqrt(vx * vx + vy * vy + vz * vz);
        if (vl > vmax) { vx *= vmax / vl; vy *= vmax / vl; vz *= vmax / vl; }
        addChip(x, wy, z, vx, vy, vz, size0 * uni(0.6, 1.35), wet);
      }
    }

    // ----- coolant spray off the tool -----------------------------------------
    function spawnDrops(st, dt) {
      var cool = sc.coolant;
      if (!st.modal.coolant || !cool || !cool.on || !cool.jets) return;
      var jets = cool.jets;
      dropAcc += dt * 320 * jets.length;
      var n = Math.min(Math.floor(dropAcc), 60);
      dropAcc -= n;
      if (!n || !fHead) return;
      var axx = fHead.pos.x, axz = fHead.pos.z;
      var spin = st.rpm > 0 ? (st.modal.spindle < 0 ? -1 : 1) : 0;
      for (var c = 0; c < n; c++) {
        var J = jets[c % jets.length];
        var fx = J.from.x, fy = J.from.y, fz = J.from.z, tx = J.to.x, ty = J.to.y, tz = J.to.z;
        var dx = tx - fx, dy = ty - fy, dz = tz - fz, dl = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (dl < 1) continue;
        dx /= dl; dy /= dl; dz /= dl;
        var rx = tx - axx, rz = tz - axz, rl = Math.sqrt(rx * rx + rz * rz) || 1;
        rx /= rl; rz /= rl;
        var us = (st.rpm * Math.PI / 30) * (J.w || 4);
        var js = uni(3500, 5200), vx, vy, vz;
        if (spin && rnd() < 0.6) {
          // flung off the spinning cutter: tangential speed plus a little radial
          var ts = us * uni(0.25, 0.8), rs = uni(200, 900);
          vx = spin * -rz * ts + rx * rs;
          vz = spin * rx * ts + rz * rs;
          vy = uni(-500, 600);
        } else {
          // deflected by the tool body and carried down onto the part
          var vjx = dx * js, vjy = dy * js, vjz = dz * js;
          var vr = vjx * rx + vjz * rz, k = 1 + uni(0.1, 0.5), f = uni(0.3, 0.6);
          vx = (vjx - rx * vr * k) * f;
          vz = (vjz - rz * vr * k) * f;
          vy = vjy * f - uni(300, 1500);
        }
        vx += uni(-220, 220); vy += uni(-160, 160); vz += uni(-220, 220);
        addDrop(tx + uni(-1.2, 1.2), ty + uni(-1.5, 1.5), tz + uni(-1.2, 1.2), vx, vy, vz, uni(1.2, 2.6), 0);
      }
    }

    // ----- one physics step for chips -----------------------------------------
    var DRAG_CHIP = G / (5200 * 5200); // terminal speed ~5.2 m/s
    var DRAG_DROP = G / (3600 * 3600); // terminal speed ~3.6 m/s
    function stepChips(h) {
      for (var i = C.n - 1; i >= 0; i--) {
        var vx = C.vx[i], vy = C.vy[i], vz = C.vz[i];
        var w = Math.max(C.wet[i], surfWet);
        var washing = C.wash[i] > 0;
        if (washing) { C.wash[i] -= h; w = 0; }
        vy -= G * h;
        var sp = Math.sqrt(vx * vx + vy * vy + vz * vz);
        var k = DRAG_CHIP * sp * h;
        if (k > 0.5) k = 0.5;
        vx -= vx * k; vy -= vy * k; vz -= vz * k;
        if (C.ct[i] < 0.025) {
          var cn = C.nx[i], cy = C.ny[i], cz = C.nz[i];
          var CF = frames[C.fr[i]] || fStatic, fv = velAt(CF, C.px[i], C.py[i], C.pz[i]);
          // a coolant film resists sliding in proportion to speed
          var rx0 = vx - fv.x, ry0 = vy - fv.y, rz0 = vz - fv.z;
          var vn0 = rx0 * cn + ry0 * cy + rz0 * cz;
          var damp = Math.exp(-(washing ? 2 : lerp(1, 30, w)) * h);
          vx = (rx0 - vn0 * cn) * damp + vn0 * cn + fv.x;
          vy = (ry0 - vn0 * cy) * damp + vn0 * cy + fv.y;
          vz = (rz0 - vn0 * cz) * damp + vn0 * cz + fv.z;
          // adhesion toward the surface the chip is touching
          var ad = lerp(0.06, 1.8, w) * G * C.adh[i] * h;
          vx -= cn * ad; vy -= cy * ad; vz -= cz * ad;
          if (washing) {
            // flowing coolant drags it down the surface
            var gx = cy * cn, gy = -1 + cy * cy, gz = cy * cz;
            var gl = Math.sqrt(gx * gx + gy * gy + gz * gz);
            if (gl > 0.05) { var fl = 2600 * h / gl; vx += gx * fl; vy += gy * fl; vz += gz * fl; }
          }
        }
        var px = C.px[i], py = C.py[i], pz = C.pz[i];
        var rem = h, touched = false, rs = 0;
        // move, and on contact slide the rest of the step along the surface
        for (var it = 0; it < 3 && rem > 1e-7; it++) {
          var bx = px + vx * rem, by = py + vy * rem, bz = pz + vz * rem;
          if (!castAll(px, py, pz, bx, by, bz, it > 0)) { px = bx; py = by; pz = bz; break; }
          var F = hit.f, nx = hit.x, ny = hit.y, nz = hit.z, t = hit.t;
          // the contact point on the frame as it stands at the end of the step
          var hx = hit.px, hy = hit.py, hz = hit.pz;
          if (hit.fix === hit.fix) hy = hit.fix;
          px = hx + nx * 0.15; py = hy + ny * 0.15; pz = hz + nz * 0.15;
          velAt(F, hx, hy, hz);
          var fvx = _fv.x, fvy = _fv.y, fvz = _fv.z;
          var rx = vx - fvx, ry = vy - fvy, rz = vz - fvz;
          var vn = rx * nx + ry * ny + rz * nz;
          if (vn < 0) {
            var tx = rx - vn * nx, ty = ry - vn * ny, tz = rz - vn * nz;
            var vt = Math.sqrt(tx * tx + ty * ty + tz * tz);
            var jn = -vn;
            var e = lerp(0.34, 0.05, w) * uni(0.55, 1.45);
            var mu = washing ? 0.12 : lerp(0.42, 0.68, w);
            var cap = lerp(40, 480, w);
            var out = e * jn;
            if (out < cap) out = 0;
            var dvt = mu * (jn + out);
            var f = vt > dvt ? (vt - dvt) / vt : 0;
            tx *= f; ty *= f; tz *= f;
            if (out > 150) {
              // curly chips tumble off at odd angles
              var sj = out * 0.45;
              tx += uni(-sj, sj); ty += uni(-sj, sj); tz += uni(-sj, sj);
              var tn = tx * nx + ty * ny + tz * nz;
              tx -= tn * nx; ty -= tn * ny; tz -= tn * nz;
            }
            rx = tx + nx * out; ry = ty + ny * out; rz = tz + nz * out;
          }
          vx = rx + fvx; vy = ry + fvy; vz = rz + fvz;
          rs = Math.sqrt(rx * rx + ry * ry + rz * rz);
          C.nx[i] = nx; C.ny[i] = ny; C.nz[i] = nz;
          C.fr[i] = F.index;
          touched = true;
          rem *= 1 - t;
        }
        C.px[i] = px; C.py[i] = py; C.pz[i] = pz;
        C.vx[i] = vx; C.vy[i] = vy; C.vz[i] = vz;
        if (touched) {
          C.ct[i] = 0;
          if (rs < 70) C.rest[i] += h;
          else C.rest[i] = 0;
        } else {
          C.ct[i] += h;
          C.rest[i] = 0;
          C.spin[i] += C.rate[i] * h;
        }
        C.age[i] += h;
        if (py < -40 || C.age[i] > 25) { removeChip(i); continue; }
        if (C.rest[i] > 0.12 && !washing) sleepChip(i);
      }
    }

    // ----- one physics step for droplets and runners --------------------------
    function stepDrops(h) {
      for (var i = D.n - 1; i >= 0; i--) {
        var vx = D.vx[i], vy = D.vy[i] - G * h, vz = D.vz[i];
        var sp = Math.sqrt(vx * vx + vy * vy + vz * vz);
        var k = DRAG_DROP * sp * h;
        if (k > 0.5) k = 0.5;
        vx -= vx * k; vy -= vy * k; vz -= vz * k;
        var ax = D.px[i], ay = D.py[i], az = D.pz[i];
        var bx = ax + vx * h, by = ay + vy * h, bz = az + vz * h;
        D.life[i] -= h;
        if (castAll(ax, ay, az, bx, by, bz)) {
          var F = hit.f, nx = hit.x, ny = hit.y, nz = hit.z, t = hit.t;
          var hx = hit.px + nx * 0.15, hy = hit.py + ny * 0.15, hz = hit.pz + nz * 0.15;
          if (hit.fix === hit.fix) hy = hit.fix;
          velAt(F, hx, hy, hz);
          var fvx = _fv.x, fvy = _fv.y, fvz = _fv.z;
          var rx = vx - fvx, ry = vy - fvy, rz = vz - fvz;
          var vn = rx * nx + ry * ny + rz * nz;
          if (vn < -700 && D.gen[i] < 2) {
            // splash: most of the drop's momentum skims along the surface
            var tx = rx - vn * nx, ty = ry - vn * ny, tz = rz - vn * nz;
            var vl = Math.sqrt(rx * rx + ry * ry + rz * rz) * 0.18;
            var g2 = D.gen[i] + 1;
            for (var c = 0; c < 2; c++) {
              var ft = uni(0.25, 0.55), fn = -vn * uni(0.08, 0.3);
              var sx = tx * ft + nx * fn + uni(-vl, vl) + fvx;
              var sy = ty * ft + ny * fn + uni(-vl, vl) + fvy;
              var sz = tz * ft + nz * fn + uni(-vl, vl) + fvz;
              if (c === 0) {
                D.px[i] = hx; D.py[i] = hy; D.pz[i] = hz;
                D.vx[i] = sx; D.vy[i] = sy; D.vz[i] = sz;
                D.gen[i] = g2; D.life[i] = Math.min(D.life[i], uni(0.3, 0.9));
              } else if (rnd() < 0.55) addDrop(hx, hy, hz, sx, sy, sz, uni(0.25, 0.8), g2);
            }
            continue;
          }
          if (ny < 0.8) addRunner(hx, hy, hz, nx, ny, nz);
          removeDrop(i);
          continue;
        }
        D.px[i] = bx; D.py[i] = by; D.pz[i] = bz;
        D.vx[i] = vx; D.vy[i] = vy; D.vz[i] = vz;
        if (D.life[i] <= 0 || by < -20) removeDrop(i);
      }
    }
    function stepRunners(h) {
      for (var i = Rn.n - 1; i >= 0; i--) {
        Rn.life[i] -= h;
        if (Rn.life[i] <= 0) { removeRunner(i); continue; }
        var nx = Rn.nx[i], ny = Rn.ny[i], nz = Rn.nz[i];
        // downhill direction along the surface, with a slight meander
        var gx = ny * nx, gy = -1 + ny * ny, gz = ny * nz;
        var gl = Math.sqrt(gx * gx + gy * gy + gz * gz);
        if (gl < 0.1) { removeRunner(i); continue; }
        Rn.ph[i] += h * 3;
        var wob = Math.sin(Rn.ph[i]) * 0.3;
        var sx = -nz, sz = nx; // sideways along the surface
        var sp = Rn.sp[i] * h;
        var mx = (gx / gl + sx * wob) * sp, my = (gy / gl) * sp, mz = (gz / gl + sz * wob) * sp;
        var px = Rn.px[i] + mx, py = Rn.py[i] + my, pz = Rn.pz[i] + mz;
        // stay on the surface: probe back along the normal
        if (castAll(px + nx * 0.6, py + ny * 0.6, pz + nz * 0.6, px - nx * 1.4, py - ny * 1.4, pz - nz * 1.4)) {
          var t = hit.t;
          Rn.px[i] = px + nx * 0.6 - nx * 2 * t + hit.x * 0.15;
          Rn.py[i] = py + ny * 0.6 - ny * 2 * t + hit.y * 0.15;
          Rn.pz[i] = pz + nz * 0.6 - nz * 2 * t + hit.z * 0.15;
          Rn.nx[i] = hit.x; Rn.ny[i] = hit.y; Rn.nz[i] = hit.z;
          if (hit.y > 0.85) removeRunner(i); // reached a floor: joins the puddle
        } else {
          // ran off an edge: drips
          addDrop(px, py, pz, mx / h, my / h, mz / h, uni(0.6, 1.4), 2);
          removeRunner(i);
        }
      }
    }

    // ----- settled chips: cut away, hit by the tool, flushed, conveyed --------
    function disturbTable(st, dt) {
      var R = fTable.rest;
      if (!R.n || !stock) return;
      var P = st.physical, top = stock.top;
      var tool = tools[st.modal.tool - 1];
      var r = tool && tool.diameter ? tool.diameter / 2 : 0;
      var len = tool ? tool.length || 100 : 100;
      var cool = st.modal.coolant;
      var revised = stock.revision !== lastRev;
      lastRev = stock.revision;
      var tx = P.x, tz = -P.y, tip = top + P.z;
      var spin = st.modal.spindle < 0 ? -1 : 1, vs = (st.rpm * Math.PI / 30) * r;
      var flushR = r + 45, flushP = 1 - Math.exp(-5 * dt);
      var hx = stock.halfX, hz = stock.halfY, bot = top - stock.blank.height;
      for (var j = R.n - 1; j >= 0; j--) {
        var x = R.p[j * 3], y = R.p[j * 3 + 1], z = R.p[j * 3 + 2];
        var ddx = x - tx, ddz = z - tz, d = Math.sqrt(ddx * ddx + ddz * ddz);
        if (revised && x >= -hx && x <= hx && z >= -hz && z <= hz && y > bot - 1 && y < top + 2 && H(x, z) < y - 0.6) {
          wake(fTable, j, 0, 0, 0, 0); // the surface under it was cut away
          continue;
        }
        if (r && st.rpm > 0 && d < r + 1.2 && y > tip - 1 && y < tip + len) {
          // struck by the spinning cutter
          var s = vs * uni(0.2, 0.5), ux = ddx / (d || 1), uz = ddz / (d || 1);
          wake(fTable, j, (spin * -uz * s + ux * s * 0.3), uni(200, 900), (spin * ux * s + uz * s * 0.3), 0);
          continue;
        }
        if (cool && d < flushR && y > bot - 30 && rnd() < flushP) {
          // flood coolant flushes chips away from the cut
          var fs = uni(250, 850), fx = d > 0.01 ? ddx / d : rnd() - 0.5, fz = d > 0.01 ? ddz / d : rnd() - 0.5;
          wake(fTable, j, fx * fs, uni(60, 260), fz * fs, uni(0.3, 0.7));
        }
      }
    }
    // Coolant running down sloped and vertical surfaces carries chips with it.
    function washSlopes(dt) {
      for (var k = 0; k < frames.length; k++) {
        var F = frames[k], R = F.rest;
        if (!R.n) continue;
        var cnt = Math.min(R.n, 250);
        var visits = R.n / cnt; // each chip is seen about once every `visits` frames
        var pSteep = 1 - Math.exp(-0.025 * dt * visits);
        var pSlope = 1 - Math.exp(-0.06 * dt * visits);
        for (var c = 0; c < cnt; c++) {
          if (F.scan >= R.n) F.scan = 0;
          var j = F.scan++;
          dirWorld(F, R.nrm[j * 3], R.nrm[j * 3 + 1], R.nrm[j * 3 + 2], _v2);
          var ny = _v2.y;
          if (ny > 0.97) continue; // level: coolant pools, chips stay
          if (rnd() < (ny < 0.6 ? pSteep : pSlope)) {
            var nx = _v2.x, nz = _v2.z;
            var gx = ny * nx, gy = -1 + ny * ny, gz = ny * nz, gl = Math.sqrt(gx * gx + gy * gy + gz * gz) || 1;
            var s = uni(30, 120) / gl;
            if (wake(F, j, gx * s, gy * s, gz * s, uni(1.2, 2.5)) >= 0) F.scan--;
          }
        }
      }
    }
    // The auger moves chips lying in the trough toward the chip bin. Chips that
    // wash down the enclosure pan collect in its channel under the trough and
    // are carried out the same way.
    function convey(st, dt) {
      if (!troughBox || !st.auger) return false;
      var x0 = troughBox[0], x1 = troughBox[1], zc = troughBox[2], yb = troughBox[3], hw = troughBox[4];
      var lanes = [[fTrough, hw + 2, yb + 70], [fEncl, 85, yb - 215]];
      var dx = -st.auger * 26 * dt, moved = false;
      for (var l = 0; l < lanes.length; l++) {
        var F = lanes[l][0];
        if (!F) continue;
        var R = F.rest, half = lanes[l][1], ymax = lanes[l][2];
        for (var j = R.n - 1; j >= 0; j--) {
          var x = R.p[j * 3], y = R.p[j * 3 + 1], z = R.p[j * 3 + 2];
          if (Math.abs(z - zc) > half || y > ymax || x < x0 - 6 || x > x1 + 6) continue;
          var nxp = x + dx * uni(0.7, 1.3);
          if (nxp < x0 + 4) { R.remove(j); continue; } // discharged into the bin
          if (nxp > x1 - 6) nxp = x1 - 6; // piles up against the far end in reverse
          R.m[j * 16 + 12] += nxp - x;
          R.p[j * 3] = nxp;
          R.dirty = true;
          moved = true;
        }
      }
      return moved;
    }

    // ----- drawing ------------------------------------------------------------
    var _mtx = flyMesh.instanceMatrix.array;
    function drawChips() {
      for (var i = 0; i < C.n; i++) {
        if (C.ct[i] < 0.05) {
          flatMatrix(_mtx, i * 16, C.px[i], C.py[i], C.pz[i], C.nx[i], C.ny[i], C.nz[i], C.size[i], C.spin[i], 0);
        } else {
          _a.set(C.ax[i], C.ay[i], C.az[i]);
          _q.setFromAxisAngle(_a, C.spin[i]);
          _p.set(C.px[i], C.py[i], C.pz[i]);
          _s.set(C.size[i], C.size[i], C.size[i]);
          _m.compose(_p, _q, _s);
          _m.toArray(_mtx, i * 16);
        }
      }
      flyMesh.count = C.n;
      flyMesh.visible = C.n > 0;
      flyMesh.instanceMatrix.needsUpdate = true;
      var a = dropPts.geometry.attributes.position.array;
      for (var d = 0; d < D.n; d++) { a[d * 3] = D.px[d]; a[d * 3 + 1] = D.py[d]; a[d * 3 + 2] = D.pz[d]; }
      dropPts.geometry.setDrawRange(0, D.n);
      dropPts.geometry.attributes.position.needsUpdate = true;
      dropPts.visible = D.n > 0;
      var b = runPts.geometry.attributes.position.array;
      for (var r = 0; r < Rn.n; r++) { b[r * 3] = Rn.px[r]; b[r * 3 + 1] = Rn.py[r]; b[r * 3 + 2] = Rn.pz[r]; }
      runPts.geometry.setDrawRange(0, Rn.n);
      runPts.geometry.attributes.position.needsUpdate = true;
      runPts.visible = Rn.n > 0;
      for (var k = 0; k < frames.length; k++) frames[k].rest.flush();
    }

    // ----- per frame ----------------------------------------------------------
    function update(st, dtIn) {
      var dt = Math.min(dtIn || 0, 0.05);
      stock = st.stock;
      if (!builtAll) {
        // build one collision grid per frame to avoid a long first frame
        builtAll = true;
        for (var b = 0; b < frames.length; b++) {
          if (frames[b].stock || frames[b].built) continue;
          if (builtAll) { frames[b].build(); builtAll = false; } else { builtAll = false; break; }
        }
      }
      if (gen !== stock.generation) {
        gen = stock.generation;
        chipMat.color.setHex(sc.chipColor(stock.blank.material));
        clearAll();
        lastRemoved = 0;
        lastRev = -1;
        spawnAcc = 0;
      }
      var s = gen + '|' + (st.viseOpen ? 1 : 0);
      for (var f = 0; f < frames.length; f++) frames[f].sync(dt);
      if (s !== sig) {
        sig = s;
        fTable.build();
        fTable.sync(0);
        // vise moved: let chips on the table settle again
        for (var j = fTable.rest.n - 1; j >= 0; j--) wake(fTable, j, 0, 0, 0, 0);
      }
      if (dt <= 0) { drawChips(); return C.n + D.n + Rn.n > 0; }

      surfWet = st.modal.coolant ? Math.min(1, surfWet + dt / 1.5) : Math.max(0, surfWet - dt / 90);
      spawnChips(st, dt);
      spawnDrops(st, dt);

      var nsub = clamp(Math.ceil(dt / 0.006), 1, 4), h = dt / nsub;
      for (var k = 0; k < nsub; k++) {
        var u0 = k / nsub, u1 = (k + 1) / nsub;
        for (f = 0; f < frames.length; f++) {
          var F = frames[f];
          F.a.lerpVectors(F.prev, F.pos, u0);
          F.b.lerpVectors(F.prev, F.pos, u1);
          if (F.rot) {
            F.qa.slerpQuaternions(F.qp, F.q, u0); F.qb.slerpQuaternions(F.qp, F.q, u1);
            F.qaI.copy(F.qa).invert(); F.qbI.copy(F.qb).invert();
          }
        }
        if (C.n) stepChips(h);
        if (D.n && (nsub < 3 || k % 2 === 1)) stepDrops(nsub < 3 ? h : h * 2);
      }
      for (f = 0; f < frames.length; f++) {
        frames[f].a.copy(frames[f].pos); frames[f].b.copy(frames[f].pos);
        frames[f].qa.copy(frames[f].q); frames[f].qb.copy(frames[f].q);
        frames[f].qaI.copy(frames[f].q).invert(); frames[f].qbI.copy(frames[f].qaI);
      }
      if (Rn.n) stepRunners(dt);
      disturbTable(st, dt);
      if (st.modal.coolant) washSlopes(dt);
      var moving = convey(st, dt);
      drawChips();
      return C.n + D.n + Rn.n > 0 || moving;
    }

    update.stats = function () {
      var rest = {};
      for (var k = 0; k < frames.length; k++) rest[frames[k].name] = frames[k].rest.n;
      return {
        flying: C.n, drops: D.n, runners: Rn.n, rest: rest,
        tris: frames.map(function (f) { return f.name + ':' + (f.grid ? f.grid.count : 0); }).join(' '),
      };
    };
    update.clear = clearAll;
    update.debug = function () {
      return { chips: C, drops: D, runners: Rn, frames: frames };
    };
    return update;
  }

  window.__ChipFX = create;
})();
