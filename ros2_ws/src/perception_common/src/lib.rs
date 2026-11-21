//! Perception core of Drone SITL.
//!
//! Everything needed to turn a downward camera frame into a position on a
//! pre-built map, as plain Rust with no ROS and no dependencies:
//!
//! * [`image`] — grayscale images, blur and resampling;
//! * [`features`] — oriented FAST corners with rotated BRIEF descriptors;
//! * [`map`] — the georeferenced feature map and its file format;
//! * [`matching`] — descriptor matching against the map;
//! * [`geometry`] — the image-to-map transform from matches (RANSAC);
//! * [`localizer`] — the pipeline tying these together.
//!
//! The offline map builder and the real-time matcher both extract features
//! through this crate, so map and query descriptors are comparable by
//! construction. Scratch buffers are owned by the long-lived objects
//! ([`features::Extractor`], [`localizer::Localizer`]) and reused from frame
//! to frame, and every random choice comes from a seeded generator, so a
//! frame always gives the same answer.

pub mod features;
pub mod geometry;
pub mod image;
pub mod localizer;
pub mod map;
pub mod matching;
pub mod rng;
