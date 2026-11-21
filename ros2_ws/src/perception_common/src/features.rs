//! Oriented FAST corners with rotated BRIEF descriptors (ORB-style).
//!
//! * Detection: FAST-9 on a 16-pixel ring, non-maximum suppression, then the
//!   strongest few corners per grid cell so features spread over the image
//!   instead of piling up on its busiest part.
//! * Orientation: the direction from the corner to the intensity centroid of
//!   the patch around it. It makes the descriptor independent of how the
//!   image is rotated, i.e. of the vehicle's heading.
//! * Description: 256 brightness comparisons between pixel pairs of the
//!   blurred patch, sampled in the corner's own orientation.
//!
//! One scale only: the caller brings images to the map's ground resolution
//! before extracting.

use crate::image::{GrayImage, blur};
use crate::rng::Rng;

/// 256 bits; compared by Hamming distance.
pub type Descriptor = [u64; 4];

pub const DESCRIPTOR_BITS: usize = 256;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feature {
    /// Position in pixels, in the image the feature was extracted from.
    pub x: f32,
    pub y: f32,
    /// Patch orientation in radians, in image axes (x right, y down).
    pub angle: f32,
    /// Corner strength.
    pub score: f32,
    pub descriptor: Descriptor,
}

#[derive(Clone, Copy, Debug)]
pub struct ExtractorConfig {
    /// Minimum brightness difference between a corner's centre and its ring.
    pub fast_threshold: u8,
    /// Side of the grid cells features are spread over, in pixels.
    pub cell_size: usize,
    /// Corners kept per grid cell.
    pub per_cell: usize,
}

impl Default for ExtractorConfig {
    fn default() -> Self {
        Self { fast_threshold: 12, cell_size: 24, per_cell: 4 }
    }
}

/// Radius of the patch a descriptor samples and an orientation is measured
/// over.
const PATCH_RADIUS: i32 = 13;
/// Features keep this distance from the image border: the patch, plus the
/// rounding of rotated sample positions.
const BORDER: usize = PATCH_RADIUS as usize + 2;
/// The descriptor sampling pattern is a constant of the map format: a map
/// can only be matched by an extractor using the same pattern.
const PATTERN_SEED: u64 = 0x0D50_F1E1_D5EE_D001;

/// Offsets of the 16-pixel FAST ring, clockwise from the top.
const RING: [(i32, i32); 16] = [
    (0, -3),
    (1, -3),
    (2, -2),
    (3, -1),
    (3, 0),
    (3, 1),
    (2, 2),
    (1, 3),
    (0, 3),
    (-1, 3),
    (-2, 2),
    (-3, 1),
    (-3, 0),
    (-3, -1),
    (-2, -2),
    (-1, -3),
];
const ARC: u32 = 9;

#[derive(Clone, Copy)]
struct Corner {
    x: u16,
    y: u16,
    score: u16,
}

/// Extracts features; owns the buffers it needs, so extracting from frames
/// of a steady size allocates nothing after the first.
pub struct Extractor {
    config: ExtractorConfig,
    /// Pixel pairs (x1, y1, x2, y2) compared by the descriptor, unrotated.
    pattern: Vec<[f32; 4]>,
    blurred: GrayImage,
    scratch: GrayImage,
    scores: Vec<u16>,
    corners: Vec<Corner>,
}

impl Extractor {
    pub fn new(config: ExtractorConfig) -> Self {
        assert!(config.cell_size > 0 && config.per_cell > 0);
        Self {
            config,
            pattern: sampling_pattern(),
            blurred: GrayImage::default(),
            scratch: GrayImage::default(),
            scores: Vec::new(),
            corners: Vec::new(),
        }
    }

    /// Replace the contents of `out` with the features of `image`.
    pub fn extract(&mut self, image: &GrayImage, out: &mut Vec<Feature>) {
        out.clear();
        let (width, height) = (image.width(), image.height());
        if width <= 2 * BORDER || height <= 2 * BORDER {
            return;
        }
        self.detect(image);
        self.select();
        blur(image, &mut self.scratch, &mut self.blurred);
        for corner in &self.corners {
            let (x, y) = (corner.x as i32, corner.y as i32);
            let angle = orientation(&self.blurred, x, y);
            out.push(Feature {
                x: x as f32,
                y: y as f32,
                angle,
                score: corner.score as f32,
                descriptor: describe(&self.blurred, &self.pattern, x, y, angle),
            });
        }
    }

    /// FAST-9 with 3 x 3 non-maximum suppression; fills `self.corners`.
    fn detect(&mut self, image: &GrayImage) {
        let (width, height) = (image.width(), image.height());
        let data = image.data();
        let threshold = self.config.fast_threshold as i32;
        self.scores.clear();
        self.scores.resize(width * height, 0);
        let offsets: [isize; 16] =
            std::array::from_fn(|i| RING[i].1 as isize * width as isize + RING[i].0 as isize);

        for y in BORDER..height - BORDER {
            for x in BORDER..width - BORDER {
                let index = y * width + x;
                let centre = data[index] as i32;
                let at = |i: usize| data[(index as isize + offsets[i]) as usize] as i32;
                // A 9-pixel arc always contains one of each pair of opposite
                // ring pixels at least; most pixels fail this cheap test.
                let (top, bottom) = (at(0), at(8));
                let (right, left) = (at(4), at(12));
                let brighter = |v: i32| v > centre + threshold;
                let darker = |v: i32| v < centre - threshold;
                let may_be_bright =
                    (brighter(top) || brighter(bottom)) && (brighter(right) || brighter(left));
                let may_be_dark =
                    (darker(top) || darker(bottom)) && (darker(right) || darker(left));
                if !may_be_bright && !may_be_dark {
                    continue;
                }
                let mut bright_mask = 0u32;
                let mut dark_mask = 0u32;
                let mut bright_sum = 0i32;
                let mut dark_sum = 0i32;
                for i in 0..16 {
                    let value = at(i);
                    if brighter(value) {
                        bright_mask |= 1 << i;
                        bright_sum += value - centre - threshold;
                    } else if darker(value) {
                        dark_mask |= 1 << i;
                        dark_sum += centre - value - threshold;
                    }
                }
                let score = if has_arc(bright_mask) {
                    bright_sum
                } else if has_arc(dark_mask) {
                    dark_sum
                } else {
                    continue;
                };
                self.scores[index] = score.clamp(1, u16::MAX as i32) as u16;
            }
        }

        self.corners.clear();
        for y in BORDER..height - BORDER {
            for x in BORDER..width - BORDER {
                let index = y * width + x;
                let score = self.scores[index];
                if score == 0 {
                    continue;
                }
                let mut is_max = true;
                'neighbours: for dy in -1isize..=1 {
                    for dx in -1isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let other =
                            self.scores[(index as isize + dy * width as isize + dx) as usize];
                        // Ties go to the earlier pixel in scan order.
                        if other > score || (other == score && (dy < 0 || (dy == 0 && dx < 0))) {
                            is_max = false;
                            break 'neighbours;
                        }
                    }
                }
                if is_max {
                    self.corners.push(Corner { x: x as u16, y: y as u16, score });
                }
            }
        }
    }

    /// Keep the strongest `per_cell` corners of each grid cell.
    fn select(&mut self) {
        let cell = self.config.cell_size;
        let per_cell = self.config.per_cell;
        let key = |c: &Corner| ((c.y as usize / cell) << 32) | (c.x as usize / cell);
        // By cell, then strongest first; position breaks ties so the order
        // does not depend on the sort's internals.
        self.corners.sort_unstable_by(|a, b| {
            key(a).cmp(&key(b)).then(b.score.cmp(&a.score)).then(a.y.cmp(&b.y)).then(a.x.cmp(&b.x))
        });
        let mut kept = 0;
        let mut run_key = usize::MAX;
        let mut run_length = 0;
        for i in 0..self.corners.len() {
            let corner = self.corners[i];
            if key(&corner) != run_key {
                run_key = key(&corner);
                run_length = 0;
            }
            if run_length < per_cell {
                self.corners[kept] = corner;
                kept += 1;
            }
            run_length += 1;
        }
        self.corners.truncate(kept);
    }
}

/// Whether the 16-bit ring mask has `ARC` consecutive bits set (circularly).
fn has_arc(mask: u32) -> bool {
    if mask.count_ones() < ARC {
        return false;
    }
    let doubled = mask | (mask << 16);
    let mut run = doubled;
    for _ in 1..ARC {
        run &= run >> 1;
    }
    run != 0
}

/// Direction from the patch centre to its intensity centroid.
fn orientation(image: &GrayImage, x: i32, y: i32) -> f32 {
    let (mut m10, mut m01) = (0i64, 0i64);
    for dy in -PATCH_RADIUS..=PATCH_RADIUS {
        // Circular patch: the same pixels whatever the rotation.
        let half = ((PATCH_RADIUS * PATCH_RADIUS - dy * dy) as f32).sqrt() as i32;
        for dx in -half..=half {
            let value = image.get((x + dx) as usize, (y + dy) as usize) as i64;
            m10 += dx as i64 * value;
            m01 += dy as i64 * value;
        }
    }
    (m01 as f32).atan2(m10 as f32)
}

fn describe(image: &GrayImage, pattern: &[[f32; 4]], x: i32, y: i32, angle: f32) -> Descriptor {
    let (sin, cos) = angle.sin_cos();
    let sample = |px: f32, py: f32| {
        let rx = (cos * px - sin * py).round() as i32;
        let ry = (sin * px + cos * py).round() as i32;
        image.get((x + rx) as usize, (y + ry) as usize)
    };
    let mut descriptor = [0u64; 4];
    for (bit, pair) in pattern.iter().enumerate() {
        if sample(pair[0], pair[1]) < sample(pair[2], pair[3]) {
            descriptor[bit / 64] |= 1 << (bit % 64);
        }
    }
    descriptor
}

/// The pixel pairs compared by the descriptor: points drawn around the patch
/// centre, denser towards it, all within the patch radius.
fn sampling_pattern() -> Vec<[f32; 4]> {
    let mut rng = Rng::new(PATTERN_SEED);
    let radius = PATCH_RADIUS as f32;
    let mut point = || loop {
        let (px, py) = (rng.normal() * radius * 0.4, rng.normal() * radius * 0.4);
        if px * px + py * py <= radius * radius {
            return (px.round(), py.round());
        }
    };
    (0..DESCRIPTOR_BITS)
        .map(|_| {
            let (a, b) = (point(), point());
            [a.0, a.1, b.0, b.1]
        })
        .collect()
}

/// Number of differing bits between two descriptors.
#[inline]
pub fn hamming(a: &Descriptor, b: &Descriptor) -> u32 {
    (a[0] ^ b[0]).count_ones()
        + (a[1] ^ b[1]).count_ones()
        + (a[2] ^ b[2]).count_ones()
        + (a[3] ^ b[3]).count_ones()
}

#[cfg(test)]
pub(crate) mod test_images {
    use crate::image::GrayImage;
    use crate::rng::Rng;

    /// A scene with plenty of corners that does not repeat: overlapping
    /// rectangles of random size and brightness on a mottled background.
    pub fn scene(width: usize, height: usize, seed: u64) -> GrayImage {
        let mut rng = Rng::new(seed);
        let mut image = GrayImage::new(width, height);
        for value in image.data_mut() {
            *value = 110 + rng.below(20) as u8;
        }
        for _ in 0..width * height / 500 {
            let (w, h) = (4 + rng.below(28), 4 + rng.below(28));
            let (x0, y0) = (rng.below(width - w), rng.below(height - h));
            let value = 20 + rng.below(215) as u8;
            for y in y0..y0 + h {
                for x in x0..x0 + w {
                    image.set(x, y, value);
                }
            }
        }
        image
    }

    /// `scene` seen through a rotation about `centre` and a shift: output
    /// pixel p shows input pixel R(angle) (p - out_centre) + centre.
    pub fn view(
        input: &GrayImage,
        width: usize,
        height: usize,
        centre: (f32, f32),
        angle: f32,
    ) -> GrayImage {
        let mut out = GrayImage::new(width, height);
        let (sin, cos) = angle.sin_cos();
        for y in 0..height {
            for x in 0..width {
                let (dx, dy) = (x as f32 - width as f32 / 2.0, y as f32 - height as f32 / 2.0);
                let sx = (cos * dx - sin * dy + centre.0).round();
                let sy = (sin * dx + cos * dy + centre.1).round();
                if sx >= 0.0
                    && sy >= 0.0
                    && (sx as usize) < input.width()
                    && (sy as usize) < input.height()
                {
                    out.set(x, y, input.get(sx as usize, sy as usize));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::test_images::{scene, view};
    use super::*;

    #[test]
    fn arc_needs_nine_consecutive_ring_pixels() {
        assert!(has_arc(0b0000_0001_1111_1111));
        assert!(has_arc(0b1111_0000_0001_1111)); // wraps around
        assert!(!has_arc(0b0000_0000_1111_1111));
        assert!(!has_arc(0b0101_0101_0101_0101 | 0b1111));
    }

    #[test]
    fn hamming_counts_differing_bits() {
        let a = [0u64; 4];
        assert_eq!(hamming(&a, &a), 0);
        assert_eq!(hamming(&a, &[1, 3, 0, u64::MAX]), 67);
    }

    #[test]
    fn finds_the_corners_of_a_square() {
        let mut image = GrayImage::new(96, 96);
        for y in 40..60 {
            for x in 40..60 {
                image.set(x, y, 220);
            }
        }
        let mut features = Vec::new();
        Extractor::new(ExtractorConfig::default()).extract(&image, &mut features);
        for corner in [(40.0, 40.0), (59.0, 40.0), (40.0, 59.0), (59.0, 59.0)] {
            assert!(
                features
                    .iter()
                    .any(|f| (f.x - corner.0).abs() <= 2.0 && (f.y - corner.1).abs() <= 2.0),
                "no feature near {corner:?}"
            );
        }
        assert!(features.len() <= 12, "{} features on a single square", features.len());
    }

    #[test]
    fn flat_image_has_no_features() {
        let mut features = vec![];
        let mut extractor = Extractor::new(ExtractorConfig::default());
        extractor.extract(&GrayImage::new(64, 64), &mut features);
        assert!(features.is_empty());
        extractor.extract(&GrayImage::new(8, 8), &mut features);
        assert!(features.is_empty());
    }

    #[test]
    fn features_are_spread_over_the_grid() {
        let image = scene(240, 240, 3);
        let config = ExtractorConfig { cell_size: 24, per_cell: 2, ..Default::default() };
        let mut features = Vec::new();
        Extractor::new(config).extract(&image, &mut features);
        assert!(features.len() > 60);
        let mut per_cell = std::collections::HashMap::new();
        for f in &features {
            *per_cell.entry((f.x as usize / 24, f.y as usize / 24)).or_insert(0) += 1;
        }
        assert!(per_cell.values().all(|&n| n <= 2));
    }

    #[test]
    fn extraction_is_deterministic() {
        let image = scene(200, 160, 5);
        let (mut a, mut b) = (Vec::new(), Vec::new());
        let mut extractor = Extractor::new(ExtractorConfig::default());
        extractor.extract(&image, &mut a);
        extractor.extract(&scene(100, 100, 9), &mut b);
        extractor.extract(&image, &mut b);
        assert_eq!(a, b);
    }

    #[test]
    fn descriptors_survive_rotation_of_the_image() {
        let world = scene(400, 400, 11);
        let upright = view(&world, 200, 200, (200.0, 200.0), 0.0);
        let angle = 1.1f32;
        let rotated = view(&world, 200, 200, (200.0, 200.0), angle);
        let mut extractor = Extractor::new(ExtractorConfig::default());
        let (mut a, mut b) = (Vec::new(), Vec::new());
        extractor.extract(&upright, &mut a);
        extractor.extract(&rotated, &mut b);

        // A point at p in the rotated view sits at R(angle) (p - c) + c in
        // the upright one. For features found in both, the descriptors must
        // be close and the orientations differ by the rotation.
        let (sin, cos) = angle.sin_cos();
        let mut pairs = 0;
        let mut close = 0;
        for fb in &b {
            let (dx, dy) = (fb.x - 100.0, fb.y - 100.0);
            let (ux, uy) = (cos * dx - sin * dy + 100.0, sin * dx + cos * dy + 100.0);
            let Some(fa) = a.iter().find(|f| (f.x - ux).abs() <= 1.5 && (f.y - uy).abs() <= 1.5)
            else {
                continue;
            };
            pairs += 1;
            let turn = (fa.angle - fb.angle - angle).rem_euclid(std::f32::consts::TAU);
            let turn = turn.min(std::f32::consts::TAU - turn);
            if hamming(&fa.descriptor, &fb.descriptor) < 64 && turn < 0.3 {
                close += 1;
            }
        }
        assert!(pairs >= 20, "only {pairs} corners found in both views");
        assert!(close * 10 >= pairs * 6, "{close} of {pairs} descriptors survived");
    }
}
