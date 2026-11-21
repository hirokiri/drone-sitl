//! The transform from the camera image to the map, from point matches.
//!
//! Looking straight down at flat ground from a known height, the image and
//! the map differ by a similarity: a rotation (the heading), a translation
//! (the position) and a scale (the error of the assumed height). Two matches
//! fix it; RANSAC finds the one most matches agree on and so discards the
//! wrong ones.

use crate::rng::Rng;

/// `p -> s R p + t`, stored as the complex number `a + ib = s e^{i angle}`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Similarity {
    pub a: f32,
    pub b: f32,
    pub tx: f32,
    pub ty: f32,
}

impl Similarity {
    pub const IDENTITY: Self = Self { a: 1.0, b: 0.0, tx: 0.0, ty: 0.0 };

    #[inline]
    pub fn apply(&self, p: [f32; 2]) -> [f32; 2] {
        [self.a * p[0] - self.b * p[1] + self.tx, self.b * p[0] + self.a * p[1] + self.ty]
    }

    pub fn scale(&self) -> f32 {
        self.a.hypot(self.b)
    }

    /// Rotation angle in radians, from the x axis towards the y axis.
    pub fn angle(&self) -> f32 {
        self.b.atan2(self.a)
    }

    /// The similarity taking `p0 -> q0` and `p1 -> q1`.
    fn from_two(p0: [f32; 2], q0: [f32; 2], p1: [f32; 2], q1: [f32; 2]) -> Option<Self> {
        let (dpx, dpy) = (p1[0] - p0[0], p1[1] - p0[1]);
        let (dqx, dqy) = (q1[0] - q0[0], q1[1] - q0[1]);
        let norm = dpx * dpx + dpy * dpy;
        if norm < 1e-6 {
            return None;
        }
        // (a + ib) = dq / dp as complex numbers.
        let a = (dqx * dpx + dqy * dpy) / norm;
        let b = (dqy * dpx - dqx * dpy) / norm;
        Some(Self {
            a,
            b,
            tx: q0[0] - (a * p0[0] - b * p0[1]),
            ty: q0[1] - (b * p0[0] + a * p0[1]),
        })
    }

    /// Least-squares similarity over the pairs selected by `inliers`.
    fn fit(pairs: &[([f32; 2], [f32; 2])], inliers: &[u32]) -> Option<Self> {
        let n = inliers.len() as f32;
        if inliers.len() < 2 {
            return None;
        }
        let (mut px, mut py, mut qx, mut qy) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for &i in inliers {
            let (p, q) = pairs[i as usize];
            px += p[0];
            py += p[1];
            qx += q[0];
            qy += q[1];
        }
        let (px, py, qx, qy) = (px / n, py / n, qx / n, qy / n);
        let (mut num_a, mut num_b, mut den) = (0.0f32, 0.0f32, 0.0f32);
        for &i in inliers {
            let (p, q) = pairs[i as usize];
            let (dpx, dpy) = (p[0] - px, p[1] - py);
            let (dqx, dqy) = (q[0] - qx, q[1] - qy);
            num_a += dqx * dpx + dqy * dpy;
            num_b += dqy * dpx - dqx * dpy;
            den += dpx * dpx + dpy * dpy;
        }
        if den < 1e-6 {
            return None;
        }
        let (a, b) = (num_a / den, num_b / den);
        Some(Self { a, b, tx: qx - (a * px - b * py), ty: qy - (b * px + a * py) })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RansacConfig {
    pub iterations: u32,
    /// A match agrees with a transform if it lands within this distance of
    /// its partner, in the units of the target points.
    pub inlier_distance: f32,
    /// Hypotheses whose scale is outside `1 / max_scale ..= max_scale` are
    /// not considered.
    pub max_scale: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    pub transform: Similarity,
    pub inliers: u32,
    /// Root-mean-square distance of the inliers from their partners.
    pub rms: f32,
}

/// Find the similarity most of `pairs` (source point, target point) agree
/// on. On return `inliers` holds the indices of the agreeing pairs.
pub fn estimate_similarity(
    pairs: &[([f32; 2], [f32; 2])],
    config: &RansacConfig,
    rng: &mut Rng,
    inliers: &mut Vec<u32>,
) -> Option<Fit> {
    inliers.clear();
    if pairs.len() < 2 {
        return None;
    }
    let limit = config.inlier_distance * config.inlier_distance;
    let scale_ok = |t: &Similarity| {
        let scale = t.scale();
        scale <= config.max_scale && scale * config.max_scale >= 1.0
    };
    let count = |t: &Similarity| {
        pairs.iter().filter(|(p, q)| distance_squared(t.apply(*p), *q) <= limit).count()
    };

    let mut best: Option<(Similarity, usize)> = None;
    for _ in 0..config.iterations {
        let i = rng.below(pairs.len());
        let j = rng.below(pairs.len());
        if i == j {
            continue;
        }
        let Some(candidate) = Similarity::from_two(pairs[i].0, pairs[i].1, pairs[j].0, pairs[j].1)
        else {
            continue;
        };
        if !scale_ok(&candidate) {
            continue;
        }
        let support = count(&candidate);
        if best.is_none_or(|(_, most)| support > most) {
            best = Some((candidate, support));
        }
    }
    let (mut transform, _) = best?;

    // Refit on the supporters, twice: the refined transform usually gathers
    // a few more.
    for _ in 0..2 {
        inliers.clear();
        inliers.extend((0..pairs.len() as u32).filter(|&i| {
            distance_squared(transform.apply(pairs[i as usize].0), pairs[i as usize].1) <= limit
        }));
        transform = Similarity::fit(pairs, inliers)?;
    }
    inliers.clear();
    let mut sum = 0.0f32;
    for (i, (p, q)) in pairs.iter().enumerate() {
        let d = distance_squared(transform.apply(*p), *q);
        if d <= limit {
            inliers.push(i as u32);
            sum += d;
        }
    }
    if inliers.len() < 2 || !scale_ok(&transform) {
        inliers.clear();
        return None;
    }
    Some(Fit { transform, inliers: inliers.len() as u32, rms: (sum / inliers.len() as f32).sqrt() })
}

fn distance_squared(a: [f32; 2], b: [f32; 2]) -> f32 {
    (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    const CONFIG: RansacConfig =
        RansacConfig { iterations: 200, inlier_distance: 0.5, max_scale: 1.5 };

    fn truth() -> Similarity {
        let (sin, cos) = 0.7f32.sin_cos();
        Similarity { a: 1.1 * cos, b: 1.1 * sin, tx: 30.0, ty: -12.0 }
    }

    fn pairs(good: usize, bad: usize, noise: f32) -> Vec<([f32; 2], [f32; 2])> {
        let mut rng = Rng::new(3);
        let transform = truth();
        let mut point = |spread: f32| [rng.unit() * spread, rng.unit() * spread];
        let mut pairs = Vec::new();
        for _ in 0..good {
            let p = point(40.0);
            let q = transform.apply(p);
            let jitter = point(noise);
            pairs.push((p, [q[0] + jitter[0] - noise / 2.0, q[1] + jitter[1] - noise / 2.0]));
        }
        for _ in 0..bad {
            pairs.push((point(40.0), point(200.0)));
        }
        pairs
    }

    #[test]
    fn two_points_define_a_similarity() {
        let t = truth();
        let (p0, p1) = ([1.0, 2.0], [-4.0, 9.0]);
        let found = Similarity::from_two(p0, t.apply(p0), p1, t.apply(p1)).unwrap();
        assert!((found.scale() - 1.1).abs() < 1e-4);
        assert!((found.angle() - 0.7).abs() < 1e-4);
        assert!(Similarity::from_two(p0, p0, p0, p1).is_none());
    }

    #[test]
    fn recovers_the_transform_despite_outliers() {
        let pairs = pairs(40, 80, 0.2);
        let mut inliers = Vec::new();
        let fit = estimate_similarity(&pairs, &CONFIG, &mut Rng::new(1), &mut inliers).unwrap();
        assert!(fit.inliers >= 38 && fit.inliers <= 44, "{} inliers", fit.inliers);
        assert!((fit.transform.scale() - 1.1).abs() < 0.01);
        assert!((fit.transform.angle() - 0.7).abs() < 0.01);
        let moved = fit.transform.apply([20.0, 20.0]);
        let expected = truth().apply([20.0, 20.0]);
        assert!(distance_squared(moved, expected).sqrt() < 0.1);
        assert!(fit.rms < 0.2);
        assert!(inliers.iter().filter(|&&i| i < 40).count() >= 38);
    }

    #[test]
    fn same_seed_same_answer() {
        let pairs = pairs(30, 60, 0.3);
        let mut inliers = Vec::new();
        let a = estimate_similarity(&pairs, &CONFIG, &mut Rng::new(9), &mut inliers);
        let b = estimate_similarity(&pairs, &CONFIG, &mut Rng::new(9), &mut inliers);
        assert_eq!(a, b);
    }

    #[test]
    fn pure_outliers_give_little_support() {
        let pairs = pairs(0, 100, 0.0);
        let mut inliers = Vec::new();
        let fit = estimate_similarity(&pairs, &CONFIG, &mut Rng::new(1), &mut inliers);
        assert!(fit.is_none_or(|fit| fit.inliers < 6));
    }

    #[test]
    fn rejects_transforms_of_implausible_scale() {
        let double = Similarity { a: 2.0, b: 0.0, tx: 0.0, ty: 0.0 };
        let pairs: Vec<_> =
            (0..20).map(|i| [i as f32, (i * i % 7) as f32]).map(|p| (p, double.apply(p))).collect();
        let mut inliers = Vec::new();
        assert!(estimate_similarity(&pairs, &CONFIG, &mut Rng::new(1), &mut inliers).is_none());
    }

    #[test]
    fn too_few_pairs() {
        let mut inliers = Vec::new();
        assert!(
            estimate_similarity(
                &[([0.0, 0.0], [1.0, 1.0])],
                &CONFIG,
                &mut Rng::new(1),
                &mut inliers
            )
            .is_none()
        );
    }
}
