//! From a downward camera frame to a position on the map.
//!
//! 1. Bring the frame to the map's ground resolution, using the height above
//!    ground (from the autopilot's barometric estimate, not from GNSS).
//! 2. Extract features and match them against the map: near the previous
//!    fix when there is one, against the whole map otherwise.
//! 3. Find the similarity most matches agree on (RANSAC) and gate it: enough
//!    agreeing matches, plausible scale.
//! 4. The vehicle is above the point the image shows straight below the
//!    camera. With the vehicle tilted that is not the image centre, so the
//!    attitude is used to find it.

use std::ops::Range;

use crate::features::{Extractor, ExtractorConfig, Feature};
use crate::geometry::{RansacConfig, Similarity, estimate_similarity};
use crate::image::{GrayImage, resample};
use crate::map::FeatureMap;
use crate::matching::{Match, MatchConfig, match_features};
use crate::rng::Rng;

/// Pinhole model of the downward camera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// Focal length in pixels.
    pub focal_px: f32,
    /// Principal point in pixels.
    pub cx: f32,
    pub cy: f32,
}

impl Camera {
    pub fn from_horizontal_fov(width_px: u32, height_px: u32, horizontal_fov_rad: f32) -> Self {
        Self {
            focal_px: width_px as f32 / 2.0 / (horizontal_fov_rad / 2.0).tan(),
            cx: width_px as f32 / 2.0,
            cy: height_px as f32 / 2.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LocalizerConfig {
    pub extractor: ExtractorConfig,
    pub matching: MatchConfig,
    pub ransac: RansacConfig,
    /// A fix needs at least this many matches agreeing on one transform ...
    pub min_inliers: u32,
    /// ... and a scale within `1 / max_scale ..= max_scale` of the expected
    /// one (1.0 if the height is right).
    pub max_scale: f32,
    /// Frames narrower than this once at map resolution show too little
    /// ground to be located (the vehicle is too low).
    pub min_width_px: usize,
    /// With a previous fix, only map features within this distance of it
    /// are considered.
    pub search_radius_m: f32,
    /// Seed of the RANSAC sampling.
    pub seed: u64,
}

impl Default for LocalizerConfig {
    fn default() -> Self {
        Self {
            extractor: ExtractorConfig::default(),
            matching: MatchConfig::default(),
            ransac: RansacConfig { iterations: 400, inlier_distance: 0.6, max_scale: 1.3 },
            min_inliers: 12,
            max_scale: 1.2,
            min_width_px: 140,
            search_radius_m: 45.0,
            seed: 42,
        }
    }
}

/// One camera frame and what is known about the vehicle when it was taken.
#[derive(Clone, Copy, Debug)]
pub struct Frame<'a> {
    pub image: &'a GrayImage,
    /// Height of the camera above the ground in metres.
    pub height_m: f32,
    /// Direction of gravity ("straight down") in camera axes: x to the right
    /// of the image, y down the image, z along the optical axis. `[0, 0, 1]`
    /// when the camera looks straight down.
    pub down: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fix {
    /// Position of the camera, metres east / north of the map origin.
    pub east_m: f32,
    pub north_m: f32,
    /// Height above ground implied by the scale of the match.
    pub height_m: f32,
    /// Compass direction the top of the image points to, radians clockwise
    /// from north.
    pub heading_rad: f32,
    /// Matches agreeing with the transform, and their RMS distance from it.
    pub inliers: u32,
    pub rms_m: f32,
    /// Measured ground scale over the scale expected from the height.
    pub scale: f32,
}

/// Why a frame gave no fix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rejection {
    /// The frame covers too little ground at this height.
    TooLow,
    /// Fewer than two matches, or no transform fits any.
    NoTransform,
    /// A transform was found but too few matches agree on it.
    TooFewInliers,
    /// The transform's scale contradicts the height.
    ScaleMismatch,
}

/// Counts along the pipeline for the last frame, for logs and tuning.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub features: u32,
    pub candidates: u32,
    pub matches: u32,
    pub inliers: u32,
}

pub struct Localizer {
    config: LocalizerConfig,
    extractor: Extractor,
    scaled: GrayImage,
    features: Vec<Feature>,
    ranges: Vec<Range<u32>>,
    matches: Vec<Match>,
    pairs: Vec<([f32; 2], [f32; 2])>,
    inliers: Vec<u32>,
    stats: Stats,
}

impl Localizer {
    pub fn new(config: LocalizerConfig) -> Self {
        Self {
            config,
            extractor: Extractor::new(config.extractor),
            scaled: GrayImage::default(),
            features: Vec::new(),
            ranges: Vec::new(),
            matches: Vec::new(),
            pairs: Vec::new(),
            inliers: Vec::new(),
            stats: Stats::default(),
        }
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Locate `frame` on `map`. `prior` is a recent position (east, north)
    /// to search around; without it the whole map is searched.
    pub fn locate(
        &mut self,
        map: &FeatureMap,
        camera: &Camera,
        frame: &Frame,
        prior: Option<(f32, f32)>,
    ) -> Result<Fix, Rejection> {
        self.stats = Stats::default();
        let metres_per_pixel = map.metres_per_pixel();
        // Ground covered by one camera pixel, over that of one map pixel.
        let resize = frame.height_m / camera.focal_px / metres_per_pixel;
        let too_narrow = (frame.image.width() as f32 * resize) < self.config.min_width_px as f32;
        if !resize.is_finite() || resize <= 0.0 || too_narrow {
            return Err(Rejection::TooLow);
        }
        resample(frame.image, resize, &mut self.scaled);
        self.extractor.extract(&self.scaled, &mut self.features);
        self.stats.features = self.features.len() as u32;

        match prior {
            Some((east, north)) => {
                map.near(east, north, self.config.search_radius_m, &mut self.ranges)
            }
            None => {
                self.ranges.clear();
                self.ranges.push(0..map.len() as u32);
            }
        }
        self.stats.candidates = self.ranges.iter().map(|r| r.end - r.start).sum();
        match_features(&self.features, map, &self.ranges, &self.config.matching, &mut self.matches);
        self.stats.matches = self.matches.len() as u32;

        // Both point sets in metres with x right / east and y down / south,
        // so the transform between them is a proper rotation.
        self.pairs.clear();
        let map_features = map.features();
        self.pairs.extend(self.matches.iter().map(|m| {
            let (q, f) = (&self.features[m.query as usize], &map_features[m.map as usize]);
            ([q.x * metres_per_pixel, q.y * metres_per_pixel], [f.east, -f.north])
        }));
        // Reseeded per frame: a frame's answer does not depend on the ones
        // before it.
        let mut rng = Rng::new(self.config.seed);
        let fit =
            estimate_similarity(&self.pairs, &self.config.ransac, &mut rng, &mut self.inliers)
                .ok_or(Rejection::NoTransform)?;
        self.stats.inliers = fit.inliers;
        if fit.inliers < self.config.min_inliers {
            return Err(Rejection::TooFewInliers);
        }
        let scale = fit.transform.scale();
        if scale > self.config.max_scale || scale * self.config.max_scale < 1.0 {
            return Err(Rejection::ScaleMismatch);
        }

        let nadir = nadir_pixel(camera, frame.down);
        let below = fit
            .transform
            .apply([nadir[0] * resize * metres_per_pixel, nadir[1] * resize * metres_per_pixel]);
        Ok(Fix {
            east_m: below[0],
            north_m: -below[1],
            height_m: frame.height_m * scale,
            heading_rad: heading(&fit.transform),
            inliers: fit.inliers,
            rms_m: fit.rms,
            scale,
        })
    }
}

/// The pixel showing the ground straight below the camera.
fn nadir_pixel(camera: &Camera, down: [f32; 3]) -> [f32; 2] {
    // Tilted beyond use: fall back to the optical axis.
    if down[2] < 0.5 {
        return [camera.cx, camera.cy];
    }
    [
        camera.cx + camera.focal_px * down[0] / down[2],
        camera.cy + camera.focal_px * down[1] / down[2],
    ]
}

/// Compass direction of the image's "up" under an image-to-map transform
/// whose target axes are east and south.
fn heading(transform: &Similarity) -> f32 {
    // Image up is (0, -1); only the rotation part matters.
    let (east, south) = (transform.b, -transform.a);
    east.atan2(-south).rem_euclid(std::f32::consts::TAU)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::features::test_images::{scene, view};
    use crate::map::GeoReference;

    const METRES_PER_PIXEL: f32 = 0.1;

    /// A 60 m square of ground at 0.1 m per pixel, and the map made from it.
    fn world() -> (GrayImage, FeatureMap, GeoReference) {
        let orthophoto = scene(600, 600, 21);
        let georeference = GeoReference {
            metres_per_pixel: METRES_PER_PIXEL,
            width_px: 600,
            height_px: 600,
            centre_east_m: 0.0,
            centre_north_m: 0.0,
            origin_latitude_deg: 47.4,
            origin_longitude_deg: 8.5,
        };
        let mut features = Vec::new();
        Extractor::new(ExtractorConfig::default()).extract(&orthophoto, &mut features);
        (orthophoto.clone(), FeatureMap::from_orthophoto(&features, &georeference), georeference)
    }

    /// What a level camera sees from above (`east`, `north`), its image top
    /// pointing `heading` radians clockwise from north. One camera pixel
    /// covers one map pixel when `HEIGHT` and `CAMERA` are used.
    fn photo(orthophoto: &GrayImage, east: f32, north: f32, heading: f32) -> GrayImage {
        let centre = (east / METRES_PER_PIXEL + 300.0, 300.0 - north / METRES_PER_PIXEL);
        view(orthophoto, 240, 180, centre, heading)
    }

    const CAMERA: Camera = Camera { focal_px: 200.0, cx: 120.0, cy: 90.0 };
    const HEIGHT: f32 = 20.0; // 20 m / 200 px = 0.1 m per pixel
    const LEVEL: [f32; 3] = [0.0, 0.0, 1.0];

    fn angle_between(a: f32, b: f32) -> f32 {
        let d = (a - b).rem_euclid(std::f32::consts::TAU);
        d.min(std::f32::consts::TAU - d)
    }

    #[test]
    fn locates_a_frame_anywhere_on_the_map() {
        let (orthophoto, map, _) = world();
        let mut localizer = Localizer::new(LocalizerConfig::default());
        for (east, north, heading) in [(0.0, 0.0, 0.0), (8.0, -5.0, 1.57), (-10.0, 12.0, 4.0)] {
            let image = photo(&orthophoto, east, north, heading);
            let frame = Frame { image: &image, height_m: HEIGHT, down: LEVEL };
            let fix = localizer.locate(&map, &CAMERA, &frame, None).unwrap();
            assert!((fix.east_m - east).abs() < 0.3, "east {} vs {east}", fix.east_m);
            assert!((fix.north_m - north).abs() < 0.3, "north {} vs {north}", fix.north_m);
            assert!(angle_between(fix.heading_rad, heading) < 0.02, "heading {}", fix.heading_rad);
            assert!((fix.scale - 1.0).abs() < 0.03);
            assert!((fix.height_m - HEIGHT).abs() < 0.6);
            assert!(fix.inliers >= 20);
        }
    }

    #[test]
    fn a_prior_narrows_the_search_without_changing_the_answer() {
        let (orthophoto, map, _) = world();
        let mut localizer =
            Localizer::new(LocalizerConfig { search_radius_m: 12.0, ..Default::default() });
        let image = photo(&orthophoto, 6.0, 4.0, 0.5);
        let frame = Frame { image: &image, height_m: HEIGHT, down: LEVEL };
        let global = localizer.locate(&map, &CAMERA, &frame, None).unwrap();
        let everything = localizer.stats().candidates;
        let local = localizer.locate(&map, &CAMERA, &frame, Some((5.0, 5.0))).unwrap();
        assert!(localizer.stats().candidates < everything);
        assert!((global.east_m - local.east_m).abs() < 0.2);
        assert!((global.north_m - local.north_m).abs() < 0.2);
    }

    #[test]
    fn a_wrong_prior_gives_no_fix() {
        let (orthophoto, map, _) = world();
        let mut localizer =
            Localizer::new(LocalizerConfig { search_radius_m: 8.0, ..Default::default() });
        let image = photo(&orthophoto, 15.0, 15.0, 0.0);
        let frame = Frame { image: &image, height_m: HEIGHT, down: LEVEL };
        assert!(localizer.locate(&map, &CAMERA, &frame, Some((-20.0, -20.0))).is_err());
    }

    #[test]
    fn same_frame_same_fix() {
        let (orthophoto, map, _) = world();
        let mut localizer = Localizer::new(LocalizerConfig::default());
        let image = photo(&orthophoto, 3.0, -7.0, 2.0);
        let frame = Frame { image: &image, height_m: HEIGHT, down: LEVEL };
        let first = localizer.locate(&map, &CAMERA, &frame, None);
        let other = photo(&orthophoto, -9.0, 9.0, 0.3);
        let _ = localizer.locate(&map, &CAMERA, &Frame { image: &other, ..frame }, None);
        assert_eq!(localizer.locate(&map, &CAMERA, &frame, None), first);
    }

    #[test]
    fn unknown_ground_gives_no_fix() {
        let (_, map, _) = world();
        let mut localizer = Localizer::new(LocalizerConfig::default());
        let elsewhere = scene(240, 180, 99);
        let frame = Frame { image: &elsewhere, height_m: HEIGHT, down: LEVEL };
        assert!(localizer.locate(&map, &CAMERA, &frame, None).is_err());
    }

    #[test]
    fn too_low_to_see_enough_ground() {
        let (orthophoto, map, _) = world();
        let mut localizer = Localizer::new(LocalizerConfig::default());
        let image = photo(&orthophoto, 0.0, 0.0, 0.0);
        let frame = Frame { image: &image, height_m: 3.0, down: LEVEL };
        assert_eq!(localizer.locate(&map, &CAMERA, &frame, None), Err(Rejection::TooLow));
    }

    #[test]
    fn a_wrong_height_is_caught_by_the_scale() {
        let (orthophoto, map, _) = world();
        let mut localizer = Localizer::new(LocalizerConfig::default());
        let image = photo(&orthophoto, 0.0, 0.0, 0.0);
        // Told 21 m while the picture was taken from 20 m: the frame is
        // resampled 5 % too large and the match reports the ratio.
        let frame = Frame { image: &image, height_m: 21.0, down: LEVEL };
        let fix = localizer.locate(&map, &CAMERA, &frame, None).unwrap();
        assert!((fix.scale - 20.0 / 21.0).abs() < 0.02, "scale {}", fix.scale);
        assert!((fix.height_m - 20.0).abs() < 0.5);
    }

    #[test]
    fn tilt_moves_the_point_below_the_camera() {
        let nose_down = [0.0, -(0.1f32.sin()), 0.1f32.cos()];
        let pixel = nadir_pixel(&CAMERA, nose_down);
        assert_eq!(pixel[0], CAMERA.cx);
        assert!((CAMERA.cy - pixel[1] - 200.0 * 0.1f32.tan()).abs() < 1e-3);
        assert_eq!(nadir_pixel(&CAMERA, LEVEL), [CAMERA.cx, CAMERA.cy]);
        assert_eq!(nadir_pixel(&CAMERA, [1.0, 0.0, 0.0]), [CAMERA.cx, CAMERA.cy]);
    }

    #[test]
    fn heading_is_the_compass_direction_of_image_up() {
        // Identity: image up is map north.
        assert!(angle_between(heading(&Similarity::IDENTITY), 0.0) < 1e-6);
        // Rotating the image axes a quarter turn from x (east) towards y
        // (south) turns image up from north to east.
        let quarter = Similarity { a: 0.0, b: 1.0, tx: 0.0, ty: 0.0 };
        assert!(angle_between(heading(&quarter), std::f32::consts::FRAC_PI_2) < 1e-6);
    }

    #[test]
    fn camera_from_field_of_view() {
        let camera = Camera::from_horizontal_fov(640, 480, 1.5);
        assert_eq!((camera.cx, camera.cy), (320.0, 240.0));
        assert!((camera.focal_px - 343.5).abs() < 0.1);
    }
}
