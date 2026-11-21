//! The georeferenced feature map: what the map builder writes ahead of a
//! flight and the matcher locates camera frames in.
//!
//! Positions are metres east and north of the map's origin, a point with
//! known latitude and longitude. A coarse grid over the features answers
//! "which features lie near here" without scanning the whole map.

use std::fs;
use std::io::{self, Read, Write};
use std::path::Path;

use crate::features::{Descriptor, Feature};

const MAGIC: &[u8; 4] = b"DSFM";
const VERSION: u32 = 1;
/// Side of the lookup grid's cells in metres.
const CELL_M: f32 = 16.0;
/// WGS84 semi-major axis. A sphere of this radius is exact enough over the
/// few hundred metres a map spans.
const EARTH_RADIUS_M: f64 = 6_378_137.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapFeature {
    pub east: f32,
    pub north: f32,
    pub descriptor: Descriptor,
}

/// How the pixels of a north-up orthophoto relate to the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeoReference {
    pub metres_per_pixel: f32,
    pub width_px: u32,
    pub height_px: u32,
    /// Position of the image centre, metres east / north of the origin.
    pub centre_east_m: f32,
    pub centre_north_m: f32,
    pub origin_latitude_deg: f64,
    pub origin_longitude_deg: f64,
}

impl GeoReference {
    /// Ground position of a pixel: columns run east, rows run south.
    pub fn pixel_to_ground(&self, x: f32, y: f32) -> (f32, f32) {
        let east = (x + 0.5 - self.width_px as f32 / 2.0) * self.metres_per_pixel;
        let north = (self.height_px as f32 / 2.0 - y - 0.5) * self.metres_per_pixel;
        (east + self.centre_east_m, north + self.centre_north_m)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct FeatureMap {
    /// Ground resolution the features were extracted at. Query images must
    /// be brought to the same resolution before extracting.
    metres_per_pixel: f32,
    origin_latitude_deg: f64,
    origin_longitude_deg: f64,
    /// Sorted by grid cell.
    features: Vec<MapFeature>,
    // Lookup grid over the features' bounding box.
    min_east: f32,
    min_north: f32,
    columns: usize,
    rows: usize,
    /// `features[cell_start[c]..cell_start[c + 1]]` lie in cell `c`.
    cell_start: Vec<u32>,
}

impl FeatureMap {
    /// Build the map from the features of an orthophoto.
    pub fn from_orthophoto(features: &[Feature], georeference: &GeoReference) -> Self {
        let features = features
            .iter()
            .map(|f| {
                let (east, north) = georeference.pixel_to_ground(f.x, f.y);
                MapFeature { east, north, descriptor: f.descriptor }
            })
            .collect();
        Self::new(
            georeference.metres_per_pixel,
            georeference.origin_latitude_deg,
            georeference.origin_longitude_deg,
            features,
        )
    }

    pub fn new(
        metres_per_pixel: f32,
        origin_latitude_deg: f64,
        origin_longitude_deg: f64,
        mut features: Vec<MapFeature>,
    ) -> Self {
        let bound = |pick: fn(&MapFeature) -> f32, fold: fn(f32, f32) -> f32, start: f32| {
            features.iter().map(pick).fold(start, fold)
        };
        let min_east = bound(|f| f.east, f32::min, f32::INFINITY);
        let max_east = bound(|f| f.east, f32::max, f32::NEG_INFINITY);
        let min_north = bound(|f| f.north, f32::min, f32::INFINITY);
        let max_north = bound(|f| f.north, f32::max, f32::NEG_INFINITY);
        let (min_east, min_north) =
            if features.is_empty() { (0.0, 0.0) } else { (min_east, min_north) };
        let span = |min: f32, max: f32| {
            if features.is_empty() { 1 } else { ((max - min) / CELL_M) as usize + 1 }
        };
        let (columns, rows) = (span(min_east, max_east), span(min_north, max_north));

        let cell_of = |f: &MapFeature| {
            let column = (((f.east - min_east) / CELL_M) as usize).min(columns - 1);
            let row = (((f.north - min_north) / CELL_M) as usize).min(rows - 1);
            row * columns + column
        };
        // Stable: features keep their extraction order within a cell.
        features.sort_by_key(cell_of);
        let mut cell_start = vec![0u32; columns * rows + 1];
        for feature in &features {
            cell_start[cell_of(feature) + 1] += 1;
        }
        for cell in 0..columns * rows {
            cell_start[cell + 1] += cell_start[cell];
        }
        Self {
            metres_per_pixel,
            origin_latitude_deg,
            origin_longitude_deg,
            features,
            min_east,
            min_north,
            columns,
            rows,
            cell_start,
        }
    }

    pub fn metres_per_pixel(&self) -> f32 {
        self.metres_per_pixel
    }

    pub fn features(&self) -> &[MapFeature] {
        &self.features
    }

    pub fn len(&self) -> usize {
        self.features.len()
    }

    pub fn is_empty(&self) -> bool {
        self.features.is_empty()
    }

    /// Latitude and longitude of a point given in metres east / north of the
    /// map origin.
    pub fn to_geodetic(&self, east: f64, north: f64) -> (f64, f64) {
        let latitude = self.origin_latitude_deg + (north / EARTH_RADIUS_M).to_degrees();
        let parallel = EARTH_RADIUS_M * self.origin_latitude_deg.to_radians().cos();
        (latitude, self.origin_longitude_deg + (east / parallel).to_degrees())
    }

    /// Replace `out` with the index ranges of the features in all grid
    /// cells touching the square of half-side `radius_m` around a point: a
    /// superset of the features within `radius_m` of it.
    pub fn near(&self, east: f32, north: f32, radius_m: f32, out: &mut Vec<std::ops::Range<u32>>) {
        out.clear();
        let clamp =
            |value: f32, count: usize| (value / CELL_M).floor().clamp(0.0, count as f32 - 1.0);
        if east + radius_m < self.min_east || north + radius_m < self.min_north {
            return;
        }
        let first_column = clamp(east - radius_m - self.min_east, self.columns) as usize;
        let last_column = clamp(east + radius_m - self.min_east, self.columns) as usize;
        let first_row = clamp(north - radius_m - self.min_north, self.rows) as usize;
        let last_row = clamp(north + radius_m - self.min_north, self.rows) as usize;
        let extent_east = self.min_east + self.columns as f32 * CELL_M;
        let extent_north = self.min_north + self.rows as f32 * CELL_M;
        if east - radius_m > extent_east || north - radius_m > extent_north {
            return;
        }
        for row in first_row..=last_row {
            // The cells of a row are contiguous in the sorted feature list.
            let start = self.cell_start[row * self.columns + first_column];
            let end = self.cell_start[row * self.columns + last_column + 1];
            if end > start {
                out.push(start..end);
            }
        }
    }

    pub fn save(&self, path: &Path) -> io::Result<()> {
        let mut bytes = Vec::with_capacity(32 + self.features.len() * 40);
        bytes.extend_from_slice(MAGIC);
        bytes.extend_from_slice(&VERSION.to_le_bytes());
        bytes.extend_from_slice(&self.metres_per_pixel.to_le_bytes());
        bytes.extend_from_slice(&self.origin_latitude_deg.to_le_bytes());
        bytes.extend_from_slice(&self.origin_longitude_deg.to_le_bytes());
        bytes.extend_from_slice(&(self.features.len() as u32).to_le_bytes());
        for feature in &self.features {
            bytes.extend_from_slice(&feature.east.to_le_bytes());
            bytes.extend_from_slice(&feature.north.to_le_bytes());
            for word in feature.descriptor {
                bytes.extend_from_slice(&word.to_le_bytes());
            }
        }
        fs::File::create(path)?.write_all(&bytes)
    }

    pub fn load(path: &Path) -> io::Result<Self> {
        let mut bytes = Vec::new();
        fs::File::open(path)?.read_to_end(&mut bytes)?;
        let invalid = |what: &str| io::Error::new(io::ErrorKind::InvalidData, what.to_owned());
        let mut cursor = 0usize;
        let mut take = |count: usize| {
            let slice =
                bytes.get(cursor..cursor + count).ok_or_else(|| invalid("truncated map file"));
            cursor += count;
            slice
        };
        if take(4)? != MAGIC {
            return Err(invalid("not a Drone SITL feature map"));
        }
        let version = u32::from_le_bytes(take(4)?.try_into().unwrap());
        if version != VERSION {
            return Err(invalid(&format!("map format version {version}, expected {VERSION}")));
        }
        let metres_per_pixel = f32::from_le_bytes(take(4)?.try_into().unwrap());
        let origin_latitude_deg = f64::from_le_bytes(take(8)?.try_into().unwrap());
        let origin_longitude_deg = f64::from_le_bytes(take(8)?.try_into().unwrap());
        let count = u32::from_le_bytes(take(4)?.try_into().unwrap()) as usize;
        let mut features = Vec::with_capacity(count);
        for _ in 0..count {
            let east = f32::from_le_bytes(take(4)?.try_into().unwrap());
            let north = f32::from_le_bytes(take(4)?.try_into().unwrap());
            let mut descriptor = [0u64; 4];
            for word in &mut descriptor {
                *word = u64::from_le_bytes(take(8)?.try_into().unwrap());
            }
            features.push(MapFeature { east, north, descriptor });
        }
        Ok(Self::new(metres_per_pixel, origin_latitude_deg, origin_longitude_deg, features))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feature(east: f32, north: f32, tag: u64) -> MapFeature {
        MapFeature { east, north, descriptor: [tag, 0, 0, tag] }
    }

    fn sample_map() -> FeatureMap {
        let mut features = Vec::new();
        for i in 0..40 {
            for j in 0..30 {
                features.push(feature(
                    i as f32 * 5.0 - 100.0,
                    j as f32 * 5.0 - 70.0,
                    (i * 100 + j) as u64,
                ));
            }
        }
        FeatureMap::new(0.1, 47.4, 8.5, features)
    }

    #[test]
    fn pixels_map_to_ground_north_up() {
        let georeference = GeoReference {
            metres_per_pixel: 0.5,
            width_px: 200,
            height_px: 100,
            centre_east_m: 10.0,
            centre_north_m: -20.0,
            origin_latitude_deg: 0.0,
            origin_longitude_deg: 0.0,
        };
        // Centre of the image, then its top-left pixel.
        assert_eq!(georeference.pixel_to_ground(99.5, 49.5), (10.0, -20.0));
        assert_eq!(georeference.pixel_to_ground(0.0, 0.0), (-39.75, 4.75));
    }

    #[test]
    fn near_returns_every_feature_within_the_radius() {
        let map = sample_map();
        let mut ranges = Vec::new();
        for (east, north, radius) in [(0.0, 0.0, 12.0), (-100.0, -70.0, 30.0), (93.0, 71.0, 8.0)] {
            map.near(east, north, radius, &mut ranges);
            let found: Vec<&MapFeature> = ranges
                .iter()
                .flat_map(|r| &map.features()[r.start as usize..r.end as usize])
                .collect();
            let wanted = map
                .features()
                .iter()
                .filter(|f| (f.east - east).hypot(f.north - north) <= radius)
                .count();
            assert!(wanted > 0);
            let got =
                found.iter().filter(|f| (f.east - east).hypot(f.north - north) <= radius).count();
            assert_eq!(got, wanted);
            assert!(found.len() < map.len() / 2, "window should not be the whole map");
        }
    }

    #[test]
    fn near_is_empty_away_from_the_map() {
        let map = sample_map();
        let mut ranges = Vec::new();
        map.near(500.0, 0.0, 20.0, &mut ranges);
        assert!(ranges.is_empty());
        map.near(0.0, -400.0, 20.0, &mut ranges);
        assert!(ranges.is_empty());
    }

    #[test]
    fn origin_maps_to_its_latitude_and_longitude() {
        let map = sample_map();
        assert_eq!(map.to_geodetic(0.0, 0.0), (47.4, 8.5));
        let (latitude, longitude) = map.to_geodetic(100.0, 111.0);
        assert!(((latitude - 47.4) * 111_320.0 - 111.0).abs() < 0.5);
        let metres_per_degree = 111_320.0 * 47.4f64.to_radians().cos();
        assert!(((longitude - 8.5) * metres_per_degree - 100.0).abs() < 0.5);
    }

    #[test]
    fn save_and_load_round_trip() {
        let map = sample_map();
        let path = std::env::temp_dir().join(format!("dsfm-test-{}.fmap", std::process::id()));
        map.save(&path).unwrap();
        let loaded = FeatureMap::load(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(loaded, map);
    }

    #[test]
    fn load_rejects_other_files() {
        let path = std::env::temp_dir().join(format!("dsfm-bad-{}.fmap", std::process::id()));
        std::fs::write(&path, b"not a map at all").unwrap();
        assert!(FeatureMap::load(&path).is_err());
        std::fs::remove_file(&path).unwrap();
    }
}
