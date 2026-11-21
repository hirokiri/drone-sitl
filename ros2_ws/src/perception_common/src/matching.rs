//! Descriptor matching: for each feature of the camera frame, the most
//! similar feature of the map.

use std::ops::Range;

use crate::features::{Feature, hamming};
use crate::map::FeatureMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Match {
    /// Index into the query features.
    pub query: u32,
    /// Index into the map's features.
    pub map: u32,
    /// Hamming distance between the two descriptors.
    pub distance: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct MatchConfig {
    /// Matches with more differing bits than this are dropped.
    pub max_distance: u32,
    /// A match is kept only if its distance is below this fraction of the
    /// distance to the second-best candidate somewhere else on the map
    /// (the ratio test): a descriptor that fits two places says nothing
    /// about which one is seen.
    pub ratio: f32,
    /// Candidates closer than this to the best one count as the same place
    /// for the ratio test, since neighbouring corners overlap.
    pub same_place_m: f32,
}

impl Default for MatchConfig {
    fn default() -> Self {
        Self { max_distance: 70, ratio: 0.9, same_place_m: 2.0 }
    }
}

/// Match `query` against the map features in `ranges` (index ranges into
/// `map.features()`), replacing the contents of `out`.
///
/// Exhaustive: every query descriptor is compared with every candidate.
pub fn match_features(
    query: &[Feature],
    map: &FeatureMap,
    ranges: &[Range<u32>],
    config: &MatchConfig,
    out: &mut Vec<Match>,
) {
    out.clear();
    let features = map.features();
    for (query_index, feature) in query.iter().enumerate() {
        let mut best = (u32::MAX, u32::MAX);
        let mut second = (u32::MAX, u32::MAX);
        for range in ranges {
            for index in range.clone() {
                let distance = hamming(&feature.descriptor, &features[index as usize].descriptor);
                if distance < best.0 {
                    second = best;
                    best = (distance, index);
                } else if distance < second.0 {
                    second = (distance, index);
                }
            }
        }
        if best.0 > config.max_distance {
            continue;
        }
        if second.1 != u32::MAX {
            let (a, b) = (&features[best.1 as usize], &features[second.1 as usize]);
            let elsewhere = (a.east - b.east).hypot(a.north - b.north) > config.same_place_m;
            if elsewhere && best.0 as f32 >= config.ratio * second.0 as f32 {
                continue;
            }
        }
        out.push(Match { query: query_index as u32, map: best.1, distance: best.0 });
    }
}

#[cfg(test)]
// A single range of candidates is exactly what these tests mean.
#[allow(clippy::single_range_in_vec_init)]
mod tests {
    use super::*;
    use crate::map::MapFeature;

    fn query(descriptor: [u64; 4]) -> Feature {
        Feature { x: 0.0, y: 0.0, angle: 0.0, score: 1.0, descriptor }
    }

    fn map_of(features: Vec<MapFeature>) -> (FeatureMap, Vec<Range<u32>>) {
        let count = features.len() as u32;
        (FeatureMap::new(0.1, 0.0, 0.0, features), vec![0..count])
    }

    fn at(east: f32, descriptor: [u64; 4]) -> MapFeature {
        MapFeature { east, north: 0.0, descriptor }
    }

    #[test]
    fn picks_the_closest_descriptor() {
        let (map, all) = map_of(vec![
            at(0.0, [u64::MAX, 0, 0, 0]),
            at(50.0, [0b111, 0, 0, 0]),
            at(100.0, [0, u64::MAX, u64::MAX, 0]),
        ]);
        let mut matches = Vec::new();
        match_features(
            &[query([0b101, 0, 0, 0])],
            &map,
            &all,
            &MatchConfig::default(),
            &mut matches,
        );
        assert_eq!(matches.len(), 1);
        let found = &map.features()[matches[0].map as usize];
        assert_eq!((found.east, matches[0].distance), (50.0, 1));
    }

    #[test]
    fn drops_matches_that_are_too_far() {
        let (map, all) = map_of(vec![at(0.0, [u64::MAX, u64::MAX, 0, 0])]);
        let mut matches = Vec::new();
        match_features(&[query([0; 4])], &map, &all, &MatchConfig::default(), &mut matches);
        assert!(matches.is_empty());
    }

    #[test]
    fn drops_descriptors_that_fit_two_places() {
        let (map, all) = map_of(vec![at(0.0, [0b1, 0, 0, 0]), at(80.0, [0b10, 0, 0, 0])]);
        let mut matches = Vec::new();
        match_features(&[query([0; 4])], &map, &all, &MatchConfig::default(), &mut matches);
        assert!(matches.is_empty());
    }

    #[test]
    fn neighbouring_corners_do_not_fail_the_ratio_test() {
        let (map, all) = map_of(vec![at(0.0, [0b1, 0, 0, 0]), at(0.5, [0b10, 0, 0, 0])]);
        let mut matches = Vec::new();
        match_features(&[query([0; 4])], &map, &all, &MatchConfig::default(), &mut matches);
        assert_eq!(matches.len(), 1);
    }

    #[test]
    fn only_the_given_ranges_are_searched() {
        let (map, _) = map_of(vec![at(0.0, [0; 4]), at(50.0, [u64::MAX, 0, 0, 0])]);
        let far = map.features().iter().position(|f| f.east == 50.0).unwrap() as u32;
        let mut matches = Vec::new();
        let config = MatchConfig { max_distance: 256, ..Default::default() };
        match_features(&[query([0; 4])], &map, &[far..far + 1], &config, &mut matches);
        assert_eq!(matches.len(), 1);
        assert_eq!(matches[0].map, far);
    }
}
