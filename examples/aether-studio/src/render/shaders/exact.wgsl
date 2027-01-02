struct Cell {
    rect: vec4<f32>,    // where it starts and ends on its piece
    piece: vec4<u32>,   // unused, first point, degrees
    trims: vec4<u32>,   // first, count, whether `known` is inside
    known: vec4<f32>,
};

@group(1) @binding(0) var<storage, read> points: array<vec4<f32>>;
@group(1) @binding(1) var<storage, read> trims: array<vec4<f32>>;
@group(1) @binding(2) var<storage, read> cells: array<Cell>;

struct ExactOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) at: vec2<f32>,
    @location(1) @interpolate(flat) cell: u32,
};

struct Place {
    p: vec3<f32>,
    pu: vec3<f32>,
    pv: vec3<f32>,
    puu: vec3<f32>,
    puv: vec3<f32>,
    pvv: vec3<f32>,
};

// The next factor binomial(n, k) * t^k, from the one before.
fn next(f: f32, n: i32, k: i32, t: f32) -> f32 {
    if (k == 0) { return 1.0; }
    return f * t * f32(n - k + 1) / f32(k);
}

struct Row {
    p: vec4<f32>,
    d: vec4<f32>,
    dd: vec4<f32>,
};

// A Bezier curve with its derivatives, from points beside each other. The compiler of DirectX
// cannot do loops that write to arrays, so the sums run along with the points.
fn row(first: u32, n: i32, t: f32) -> Row {
    let s = 1.0 - t;
    var r: Row;
    var f = vec3<f32>(0.0);
    var q1 = vec4<f32>(0.0);
    var q2 = vec4<f32>(0.0);
    for (var i = 0; i <= n; i++) {
        let q = points[first + u32(i)];
        f.x = next(f.x, n, i, t);
        r.p = r.p * s + f.x * q;
        if (i >= 1) {
            f.y = next(f.y, n - 1, i - 1, t);
            r.d = r.d * s + f.y * (q - q1);
        }
        if (i >= 2) {
            f.z = next(f.z, n - 2, i - 2, t);
            r.dd = r.dd * s + f.z * (q - 2.0 * q1 + q2);
        }
        q2 = q1;
        q1 = q;
    }
    r.d *= f32(n);
    r.dd *= f32(n * (n - 1));
    return r;
}

fn place(c: Cell, at: vec2<f32>) -> Place {
    let uv = c.rect.xy * (1.0 - at) + c.rect.zw * at;
    let o = c.piece.y;
    var r: Place;
    let n = i32(c.piece.z);
    let m = i32(c.piece.w);
    let t = uv.x;
    let s = 1.0 - t;
    var f = vec3<f32>(0.0);
    var q1: Row;
    var q2 = vec4<f32>(0.0);
    var h = vec4<f32>(0.0);
    var hu = vec4<f32>(0.0);
    var hv = vec4<f32>(0.0);
    var huu = vec4<f32>(0.0);
    var huv = vec4<f32>(0.0);
    var hvv = vec4<f32>(0.0);
    for (var i = 0; i <= n; i++) {
        let q = row(o + u32(i * (m + 1)), m, uv.y);
        f.x = next(f.x, n, i, t);
        h = h * s + f.x * q.p;
        hv = hv * s + f.x * q.d;
        hvv = hvv * s + f.x * q.dd;
        if (i >= 1) {
            f.y = next(f.y, n - 1, i - 1, t);
            hu = hu * s + f.y * (q.p - q1.p);
            huv = huv * s + f.y * (q.d - q1.d);
        }
        if (i >= 2) {
            f.z = next(f.z, n - 2, i - 2, t);
            huu = huu * s + f.z * (q.p - 2.0 * q1.p + q2);
        }
        q2 = q1.p;
        q1 = q;
    }
    hu *= f32(n);
    huv *= f32(n);
    huu *= f32(n * (n - 1));
    r.p = h.xyz / h.w;
    r.pu = (hu.xyz - hu.w * r.p) / h.w;
    r.pv = (hv.xyz - hv.w * r.p) / h.w;
    r.puu = (huu.xyz - 2.0 * hu.w * r.pu - huu.w * r.p) / h.w;
    r.puv = (huv.xyz - hu.w * r.pv - hv.w * r.pu - huv.w * r.p) / h.w;
    r.pvv = (hvv.xyz - 2.0 * hv.w * r.pv - hvv.w * r.p) / h.w;
    return r;
}

// A place on a side of the cell, moved to where the grid of the side has a point.
fn on_side(t: f32, levels: u32, side: u32) -> f32 {
    let n = f32(1u << ((levels >> (8u * side)) & 255u));
    return floor(t * n + 0.5) / n;
}

@vertex
fn vs_exact(
    @builtin(vertex_index) index: u32,
    @location(0) cell: u32,
    @location(1) level: u32,
    @location(2) sides: u32,
) -> ExactOut {
    let n = 1u << level;
    let i = index / (n + 1u);
    let j = index % (n + 1u);
    var at = vec2<f32>(f32(i), f32(j)) / f32(n);
    if (j == 0u) { at.x = on_side(at.x, sides, 0u); }
    else if (j == n) { at.x = on_side(at.x, sides, 1u); }
    if (i == 0u) { at.y = on_side(at.y, sides, 2u); }
    else if (i == n) { at.y = on_side(at.y, sides, 3u); }
    var out: ExactOut;
    out.at = at;
    out.cell = cell;
    out.clip_pos = u.vp * (u.model * vec4<f32>(place(cells[cell], at).p, 1.0));
    return out;
}

fn turn(a: vec2<f32>, b: vec2<f32>, c: vec2<f32>) -> f32 {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// Whether this place is left after trimming.
fn is_left(c: Cell, at: vec2<f32>) -> bool {
    var left = c.trims.z == 1u;
    let k = c.known.xy;
    for (var i = c.trims.x; i < c.trims.x + c.trims.y; i++) {
        let l = trims[i];
        if (((turn(k, at, l.xy) > 0.0) != (turn(k, at, l.zw) > 0.0))
            && ((turn(l.xy, l.zw, k) > 0.0) != (turn(l.xy, l.zw, at) > 0.0))) {
            left = !left;
        }
    }
    return left;
}

struct ExactPixel {
    @location(0) color: vec4<f32>,
    @builtin(sample_mask) samples: u32,
};

@fragment
fn fs_exact(in: ExactOut, @builtin(front_facing) front: bool) -> ExactPixel {
    let c = cells[in.cell];
    let dx = dpdx(in.at);
    let dy = dpdy(in.at);
    let at = clamp(in.at, vec2<f32>(0.0), vec2<f32>(1.0));
    let m3 = mat3x3<f32>(u.model[0].xyz, u.model[1].xyz, u.model[2].xyz);
    var q = place(c, at);
    // At the pole of a sphere and where a side is a point, the normal is that of a place nearby.
    if (length(cross(q.pu, q.pv)) < 1e-5 * (dot(q.pu, q.pu) + dot(q.pv, q.pv)) + 1e-20) {
        let near = place(c, mix(at, vec2<f32>(0.5), 0.004));
        q.pu = near.pu;
        q.pv = near.pv;
        q.puu = near.puu;
        q.puv = near.puv;
        q.pvv = near.pvv;
    }
    let own = normalize(cross(q.pu, q.pv));
    let e = dot(q.pu, q.pu);
    let f = dot(q.pu, q.pv);
    let g = dot(q.pv, q.pv);
    let det = max(e * g - f * f, 1e-30);
    let l = dot(q.puu, own);
    let m = dot(q.puv, own);
    let n = dot(q.pvv, own);
    let kh = vec2<f32>((l * n - m * m) / det, (e * n - 2.0 * f * m + g * l) / (2.0 * det));
    let nrm = normalize(cross(m3 * q.pu, m3 * q.pv));
    let w_pos = (u.model * vec4<f32>(q.p, 1.0)).xyz;
    // Which side is seen. At the outline the triangles know it better.
    var to_eye = u.cam_alpha.xyz - w_pos;
    if (dot(vec3<f32>(u.vp[0].w, u.vp[1].w, u.vp[2].w), vec3<f32>(u.vp[0].w, u.vp[1].w, u.vp[2].w)) < 1e-12) {
        to_eye = -vec3<f32>(u.vp[0].z, u.vp[1].z, u.vp[2].z);
    }
    let facing = dot(nrm, normalize(to_eye));
    let is_front = select(facing > 0.0, front, abs(facing) < 0.05);
    var out: ExactPixel;
    out.color = dithered(shade(w_pos, nrm, kh, is_front), in.clip_pos.xy);
    out.samples = 15u;
    if (c.trims.y > 0u) {
        out.samples = 0u;
        if (is_left(c, in.at - 0.125 * dx - 0.375 * dy)) { out.samples |= 1u; }
        if (is_left(c, in.at + 0.375 * dx - 0.125 * dy)) { out.samples |= 2u; }
        if (is_left(c, in.at - 0.375 * dx + 0.125 * dy)) { out.samples |= 4u; }
        if (is_left(c, in.at + 0.125 * dx + 0.375 * dy)) { out.samples |= 8u; }
        if (out.samples == 0u) { discard; }
    }
    return out;
}
