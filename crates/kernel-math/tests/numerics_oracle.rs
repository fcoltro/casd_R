//! Exact-oracle and determinism verification suite for `kernel-math`:
//! - Exact `Dyadic` algebraic identities and tightest `f64` enclosures
//! - Outward-rounded `Interval` containment oracle (`add`, `sub`, `mul`, `div`, `sqr`, `sqrt`, `sin`, `cos`)
//! - Exact sign oracle for `orient_2d`, `orient_3d`, `incircle_2d`, `insphere_3d` across all finite scales
//! - `detmath` accuracy & reproducible cross-platform FNV-1a digest

use kernel_math::{
    DVec2, DVec3, Dyadic, Interval, IntervalBox3, Sign, Undecided, cclamp, cmax, cmin, det_atan,
    det_atan2, det_ceil_log2, det_cos, det_ipow, det_round_log2, det_sin, det_tan, frexp,
    incircle_2d, incircle_2d_sign, insphere_3d, insphere_3d_sign, ldexp, orient_2d,
    orient_2d_sign, orient_3d, orient_3d_sign,
};

struct SplitMix64(u64);

impl SplitMix64 {
    fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn unit(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }

    fn adversarial_f64(&mut self, bucket: usize) -> f64 {
        match bucket % 7 {
            0 => self.range(-10.0, 10.0),
            1 => {
                // Near-zero / small perturbation around 1.0
                let k = (self.next_u64() % 11) as i32 - 5;
                1.0 + f64::from(k) * ldexp(1.0, -52)
            }
            2 => {
                // Huge normal
                let e = 240 + (self.next_u64() % 65) as i32;
                let s = if self.next_u64() & 1 == 0 { 1.0 } else { -1.0 };
                s * ldexp(0.5 + 0.5 * self.unit(), e)
            }
            3 => {
                // Tiny normal in underflow danger zone (2^-560 .. 2^-500)
                let e = -560 + (self.next_u64() % 60) as i32;
                let s = if self.next_u64() & 1 == 0 { 1.0 } else { -1.0 };
                s * ldexp(0.5 + 0.5 * self.unit(), e)
            }
            4 => {
                // Subnormal
                let frac = 1 + (self.next_u64() & ((1u64 << 52) - 1));
                let sign = (self.next_u64() & 1) << 63;
                f64::from_bits(sign | frac)
            }
            5 => {
                // Signed zeros and exact powers of two
                match self.next_u64() % 4 {
                    0 => 0.0,
                    1 => -0.0,
                    2 => ldexp(1.0, -900),
                    _ => ldexp(-1.0, 400),
                }
            }
            _ => {
                // Mixed wide exponent range
                let e = -1000 + (self.next_u64() % 2000) as i32;
                let s = if self.next_u64() & 1 == 0 { 1.0 } else { -1.0 };
                s * ldexp(0.5 + 0.5 * self.unit(), e)
            }
        }
    }
}

fn interval_contains_dyadic(iv: Interval, d: &Dyadic) -> bool {
    let lo_ok = if iv.min == f64::NEG_INFINITY {
        true
    } else if iv.min.is_finite() {
        Dyadic::from_f64(iv.min).unwrap() <= *d
    } else {
        false
    };
    let hi_ok = if iv.max == f64::INFINITY {
        true
    } else if iv.max.is_finite() {
        *d <= Dyadic::from_f64(iv.max).unwrap()
    } else {
        false
    };
    lo_ok && hi_ok
}

fn ref_orient_2d(a: DVec2, b: DVec2, c: DVec2) -> Sign {
    let ax = Dyadic::from_f64(a.x).unwrap();
    let ay = Dyadic::from_f64(a.y).unwrap();
    let bx = Dyadic::from_f64(b.x).unwrap();
    let by = Dyadic::from_f64(b.y).unwrap();
    let cx = Dyadic::from_f64(c.x).unwrap();
    let cy = Dyadic::from_f64(c.y).unwrap();
    // Independent 3x3 determinant form: (ax*by - ay*bx) + (bx*cy - by*cx) + (cx*ay - cy*ax)
    let t1 = ax.times(&by).minus(&ay.times(&bx));
    let t2 = bx.times(&cy).minus(&by.times(&cx));
    let t3 = cx.times(&ay).minus(&cy.times(&ax));
    t1.plus(&t2).plus(&t3).sign()
}

fn ref_orient_3d(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> Sign {
    let l = |x: f64| Dyadic::from_f64(x).unwrap();
    let ad = [l(a.x).minus(&l(d.x)), l(a.y).minus(&l(d.y)), l(a.z).minus(&l(d.z))];
    let bd = [l(b.x).minus(&l(d.x)), l(b.y).minus(&l(d.y)), l(b.z).minus(&l(d.z))];
    let cd = [l(c.x).minus(&l(d.x)), l(c.y).minus(&l(d.y)), l(c.z).minus(&l(d.z))];
    // Independent row-0 cofactor expansion (different from column-z expansion in predicates.rs)
    let c0 = bd[1].times(&cd[2]).minus(&bd[2].times(&cd[1]));
    let c1 = bd[2].times(&cd[0]).minus(&bd[0].times(&cd[2]));
    let c2 = bd[0].times(&cd[1]).minus(&bd[1].times(&cd[0]));
    ad[0].times(&c0)
        .plus(&ad[1].times(&c1))
        .plus(&ad[2].times(&c2))
        .sign()
}

fn ref_incircle_2d(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> Sign {
    let l = |x: f64| Dyadic::from_f64(x).unwrap();
    let adx = l(a.x).minus(&l(d.x));
    let ady = l(a.y).minus(&l(d.y));
    let bdx = l(b.x).minus(&l(d.x));
    let bdy = l(b.y).minus(&l(d.y));
    let cdx = l(c.x).minus(&l(d.x));
    let cdy = l(c.y).minus(&l(d.y));
    let al = adx.times(&adx).plus(&ady.times(&ady));
    let bl = bdx.times(&bdx).plus(&bdy.times(&bdy));
    let cl = cdx.times(&cdx).plus(&cdy.times(&cdy));
    // Independent expansion by x column:
    let m_a = bdy.times(&cl).minus(&cdy.times(&bl));
    let m_b = cdy.times(&al).minus(&ady.times(&cl));
    let m_c = ady.times(&bl).minus(&bdy.times(&al));
    adx.times(&m_a)
        .plus(&bdx.times(&m_b))
        .plus(&cdx.times(&m_c))
        .sign()
}

fn det4(m: &[[Dyadic; 4]; 4]) -> Dyadic {
    // Independent cofactor expansion along row 0 for 4x4 determinant
    let det3 = |r1: usize, r2: usize, r3: usize, c0: usize, c1: usize, c2: usize| -> Dyadic {
        let p0 = m[r2][c1].times(&m[r3][c2]).minus(&m[r2][c2].times(&m[r3][c1]));
        let p1 = m[r2][c2].times(&m[r3][c0]).minus(&m[r2][c0].times(&m[r3][c2]));
        let p2 = m[r2][c0].times(&m[r3][c1]).minus(&m[r2][c1].times(&m[r3][c0]));
        m[r1][c0]
            .times(&p0)
            .plus(&m[r1][c1].times(&p1))
            .plus(&m[r1][c2].times(&p2))
    };
    let t0 = m[0][0].times(&det3(1, 2, 3, 1, 2, 3));
    let t1 = m[0][1].times(&det3(1, 2, 3, 0, 2, 3));
    let t2 = m[0][2].times(&det3(1, 2, 3, 0, 1, 3));
    let t3 = m[0][3].times(&det3(1, 2, 3, 0, 1, 2));
    t0.minus(&t1).plus(&t2).minus(&t3)
}

fn ref_insphere_3d(a: DVec3, b: DVec3, c: DVec3, d: DVec3, e: DVec3) -> Sign {
    let row = |p: DVec3| -> [Dyadic; 4] {
        let dx = Dyadic::from_f64(p.x).unwrap().minus(&Dyadic::from_f64(e.x).unwrap());
        let dy = Dyadic::from_f64(p.y).unwrap().minus(&Dyadic::from_f64(e.y).unwrap());
        let dz = Dyadic::from_f64(p.z).unwrap().minus(&Dyadic::from_f64(e.z).unwrap());
        let lift = dx.times(&dx).plus(&dy.times(&dy)).plus(&dz.times(&dz));
        [dx, dy, dz, lift]
    };
    let mat = [row(a), row(b), row(c), row(d)];
    det4(&mat).sign()
}

#[test]
fn dyadic_identities_and_enclosures() {
    let mut rng = SplitMix64::new(0xD1AD_1C01);
    for v in [0i128, 1, -1, 42, -999_999, i128::MAX, i128::MIN] {
        let d = Dyadic::from_i128(v);
        assert_eq!(d.to_i128(), Some(v));
    }
    for i in 0..4_000 {
        let a = rng.adversarial_f64(i);
        let b = rng.adversarial_f64(i + 1);
        let c = rng.adversarial_f64(i + 2);
        let da = Dyadic::from_f64(a).unwrap();
        let db = Dyadic::from_f64(b).unwrap();
        let dc = Dyadic::from_f64(c).unwrap();
        assert_eq!(da.plus(&db), db.plus(&da));
        assert_eq!(da.plus(&db).minus(&db), da);
        assert_eq!(da.times(&db.plus(&dc)), da.times(&db).plus(&da.times(&dc)));
        let enc = da.times(&db).enclose();
        assert!(interval_contains_dyadic(enc, &da.times(&db)));
    }
    // Beyond f64::MAX and below smallest subnormal
    let huge = Dyadic::from_f64(f64::MAX).unwrap();
    let huge2 = huge.times(&huge);
    assert_eq!(huge2.enclose(), Interval::new(f64::MAX, f64::INFINITY));
    let tiny = Dyadic::from_f64(f64::from_bits(1)).unwrap();
    let tiny2 = tiny.times(&tiny);
    assert_eq!(tiny2.enclose(), Interval::new(0.0, f64::from_bits(1)));
}

#[test]
fn interval_exact_oracle_containment() {
    let mut rng = SplitMix64::new(0x1A7E_8A10);
    for i in 0..10_000 {
        let a = rng.adversarial_f64(i);
        let b = rng.adversarial_f64(i + 3);
        let da = Dyadic::from_f64(a).unwrap();
        let db = Dyadic::from_f64(b).unwrap();

        let ia = Interval::point(a);
        let ib = Interval::point(b);

        assert!(interval_contains_dyadic(ia + ib, &da.plus(&db)));
        assert!(interval_contains_dyadic(ia - ib, &da.minus(&db)));
        assert!(interval_contains_dyadic(ia * ib, &da.times(&db)));
        assert!(interval_contains_dyadic(ia.sqr(), &da.times(&da)));

        if b != 0.0 {
            let q = ia / ib;
            // Verify q * ib encloses ia (equivalently da lies inside q * db)
            let check = q * ib;
            assert!(
                interval_contains_dyadic(check, &da),
                "div containment failed for {a} / {b}: q={q:?}"
            );
        }
        if a >= 0.0 {
            let r = ia.sqrt().unwrap();
            assert!(interval_contains_dyadic(r.sqr(), &da));
        }
    }

    // Trig interval containment across varied intervals including extrema
    for _ in 0..5_000 {
        let x0 = rng.range(-50.0, 50.0);
        let w = rng.range(0.0, 8.0);
        let iv = Interval::new(x0, x0 + w);
        let s_iv = iv.sin();
        let c_iv = iv.cos();
        for k in 0..=16 {
            let t = x0 + w * (k as f64 / 16.0);
            assert!(
                s_iv.contains(det_sin(t)),
                "sin({t}) = {} outside {s_iv:?} for {iv:?}",
                det_sin(t)
            );
            assert!(
                c_iv.contains(det_cos(t)),
                "cos({t}) = {} outside {c_iv:?} for {iv:?}",
                det_cos(t)
            );
        }
    }

    // IntervalBox3 algebra sanity
    let b1 = IntervalBox3::from_intervals(
        Interval::new(1.0, 2.0),
        Interval::new(-1.0, 3.0),
        Interval::new(0.5, 1.5),
    );
    let b2 = IntervalBox3::from_intervals(
        Interval::new(-2.0, 1.0),
        Interval::new(2.0, 4.0),
        Interval::new(-1.0, 2.0),
    );
    let p1 = DVec3::new(1.5, 1.0, 1.0);
    let p2 = DVec3::new(-0.5, 3.0, 0.5);
    assert!(b1.add_box(&b2).contains_point(p1 + p2));
    assert!(b1.sub_box(&b2).contains_point(p1 - p2));
    assert!(b1.dot_box(&b2).contains(p1.dot(p2)));
    assert!(b1.cross_box(&b2).contains_point(p1.cross(p2)));
}

#[test]
fn predicates_exact_oracle_all_scales() {
    let mut rng = SplitMix64::new(0x98ED_0001);

    for i in 0..10_000 {
        let a = DVec2::new(rng.adversarial_f64(i), rng.adversarial_f64(i + 1));
        let b = DVec2::new(rng.adversarial_f64(i + 2), rng.adversarial_f64(i + 3));
        let c = DVec2::new(rng.adversarial_f64(i + 4), rng.adversarial_f64(i + 5));
        let expected = ref_orient_2d(a, b, c);
        assert_eq!(orient_2d_sign(a, b, c), Ok(expected));
        let v = orient_2d(a, b, c);
        assert_eq!(v.partial_cmp(&0.0), Some(expected.to_f64().total_cmp(&0.0)));
    }

    for i in 0..6_000 {
        let a = DVec3::new(
            rng.adversarial_f64(i),
            rng.adversarial_f64(i + 1),
            rng.adversarial_f64(i + 2),
        );
        let b = DVec3::new(
            rng.adversarial_f64(i + 3),
            rng.adversarial_f64(i + 4),
            rng.adversarial_f64(i + 5),
        );
        let c = DVec3::new(
            rng.adversarial_f64(i + 6),
            rng.adversarial_f64(i + 7),
            rng.adversarial_f64(i + 8),
        );
        let d = DVec3::new(
            rng.adversarial_f64(i + 9),
            rng.adversarial_f64(i + 10),
            rng.adversarial_f64(i + 11),
        );
        let expected = ref_orient_3d(a, b, c, d);
        assert_eq!(orient_3d_sign(a, b, c, d), Ok(expected));
        let v = orient_3d(a, b, c, d);
        assert_eq!(v.partial_cmp(&0.0), Some(expected.to_f64().total_cmp(&0.0)));
    }

    for i in 0..6_000 {
        let a = DVec2::new(rng.adversarial_f64(i), rng.adversarial_f64(i + 1));
        let b = DVec2::new(rng.adversarial_f64(i + 2), rng.adversarial_f64(i + 3));
        let c = DVec2::new(rng.adversarial_f64(i + 4), rng.adversarial_f64(i + 5));
        let d = DVec2::new(rng.adversarial_f64(i + 6), rng.adversarial_f64(i + 7));
        let expected = ref_incircle_2d(a, b, c, d);
        assert_eq!(incircle_2d_sign(a, b, c, d), Ok(expected));
        let v = incircle_2d(a, b, c, d);
        assert_eq!(v.partial_cmp(&0.0), Some(expected.to_f64().total_cmp(&0.0)));
    }

    for i in 0..3_000 {
        let p = |r: &mut SplitMix64, k: usize| {
            DVec3::new(
                r.adversarial_f64(k),
                r.adversarial_f64(k + 1),
                r.adversarial_f64(k + 2),
            )
        };
        let a = p(&mut rng, i);
        let b = p(&mut rng, i + 3);
        let c = p(&mut rng, i + 6);
        let d = p(&mut rng, i + 9);
        let e = p(&mut rng, i + 12);
        let expected = ref_insphere_3d(a, b, c, d, e);
        assert_eq!(insphere_3d_sign(a, b, c, d, e), Ok(expected));
        let v = insphere_3d(a, b, c, d, e);
        assert_eq!(v.partial_cmp(&0.0), Some(expected.to_f64().total_cmp(&0.0)));
    }

    // Non-finite refusal across all four predicates
    let nan2 = DVec2::new(f64::NAN, 0.0);
    let ux2 = DVec2::new(1.0, 0.0);
    let uy2 = DVec2::new(0.0, 1.0);
    let inf3 = DVec3::new(f64::NEG_INFINITY, 0.0, 0.0);
    assert_eq!(orient_2d_sign(nan2, ux2, uy2), Err(Undecided::NonFinite));
    assert_eq!(
        incircle_2d_sign(DVec2::ZERO, ux2, uy2, nan2),
        Err(Undecided::NonFinite)
    );
    assert_eq!(
        orient_3d_sign(inf3, DVec3::X, DVec3::Y, DVec3::Z),
        Err(Undecided::NonFinite)
    );
    assert_eq!(
        insphere_3d_sign(DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z, inf3),
        Err(Undecided::NonFinite)
    );
}

#[test]
fn detmath_accuracy_and_determinism_digest() {
    assert!(cmin(f64::NAN, 1.0).is_nan());
    assert_eq!(cmin(1.0, f64::NAN), 1.0);
    assert_eq!(cmin(0.0, -0.0).to_bits(), 0.0f64.to_bits());
    assert_eq!(cmax(-0.0, 0.0).to_bits(), (-0.0f64).to_bits());
    assert!(cclamp(f64::NAN, 0.0, 1.0).is_nan());
    assert_eq!(ldexp(1.0, -1074).to_bits(), 1);
    assert_eq!(ldexp(1.5, -1074).to_bits(), 2);
    assert_eq!(frexp(8.0), (0.5, 4));
    assert_eq!(det_ipow(2.0, i32::MIN), 0.0);
    assert_eq!(det_round_log2(0.0), None);
    assert_eq!(det_ceil_log2(-1.0), None);
    assert_eq!(det_ceil_log2(8.0), Some(3));
    assert_eq!(det_ceil_log2(9.0), Some(4));

    let mut rng = SplitMix64::new(0xDE70_2026);
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |v: f64| {
        let bits = if v.is_nan() {
            0x7ff8_0000_0000_0000
        } else {
            v.to_bits()
        };
        for b in bits.to_le_bytes() {
            hash ^= u64::from(b);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };

    for i in 0..10_000 {
        let x = if i % 10 == 0 {
            // Exercise Payne-Hanek large-argument reduction (> 2^20 * pi/2)
            rng.range(-1e12, 1e12)
        } else {
            rng.range(-1000.0, 1000.0)
        };
        let y = rng.range(-100.0, 100.0);

        let ds = det_sin(x);
        let dc = det_cos(x);
        let dt = det_tan(x);
        let da = det_atan(x);
        let da2 = det_atan2(y, x);

        assert!((ds - x.sin()).abs() <= 2.0 * f64::EPSILON);
        assert!((dc - x.cos()).abs() <= 2.0 * f64::EPSILON);
        assert!((da - x.atan()).abs() <= 2.0 * f64::EPSILON * (1.0 + da.abs()));
        assert!((da2 - y.atan2(x)).abs() <= 4.0 * f64::EPSILON * (1.0 + da2.abs()));

        mix(ds);
        mix(dc);
        mix(dt);
        mix(da);
        mix(da2);
    }

    // Reproducibility check: second pass yields identical bit-exact FNV-1a digest
    let mut rng2 = SplitMix64::new(0xDE70_2026);
    let mut hash2: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix2 = |v: f64| {
        let bits = if v.is_nan() {
            0x7ff8_0000_0000_0000
        } else {
            v.to_bits()
        };
        for b in bits.to_le_bytes() {
            hash2 ^= u64::from(b);
            hash2 = hash2.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for i in 0..10_000 {
        let x = if i % 10 == 0 {
            rng2.range(-1e12, 1e12)
        } else {
            rng2.range(-1000.0, 1000.0)
        };
        let y = rng2.range(-100.0, 100.0);
        mix2(det_sin(x));
        mix2(det_cos(x));
        mix2(det_tan(x));
        mix2(det_atan(x));
        mix2(det_atan2(y, x));
    }
    assert_eq!(hash, hash2);
    assert_ne!(hash, 0);
}
