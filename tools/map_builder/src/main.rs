//! Offline map builder: orthophoto in, feature map out.
//!
//! ```text
//! map_builder build  <georef.json> <map.fmap>
//! map_builder locate <map.fmap> <image> --height <m> [--hfov <rad>] [--down <x,y,z>]
//! ```
//!
//! `build` reads the georeference of a north-up orthophoto (the JSON written
//! by tools/world_gen/make_orthophoto.py, which names the image next to it),
//! extracts features from the image with the same extractor the real-time
//! matcher uses, and writes them with their ground positions.
//!
//! `locate` runs the matcher's pipeline on one picture from a downward
//! camera and prints where on the map it was taken: a way to try a map, or
//! a camera frame saved from the simulator, without flying.

use std::error::Error;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use perception_common::features::{Extractor, ExtractorConfig};
use perception_common::image::GrayImage;
use perception_common::localizer::{Camera, Frame, Localizer, LocalizerConfig};
use perception_common::map::{FeatureMap, GeoReference};
use serde::Deserialize;

const USAGE: &str = "usage:
  map_builder build  <georef.json> <map.fmap>
  map_builder locate <map.fmap> <image> --height <m> [--hfov <rad>] [--down <x,y,z>]";

/// The georeference file written next to an orthophoto.
#[derive(Deserialize)]
struct GeoReferenceFile {
    /// Path of the orthophoto, relative to this file.
    image: PathBuf,
    metres_per_pixel: f32,
    width_px: u32,
    height_px: u32,
    centre_east_m: f32,
    centre_north_m: f32,
    origin_latitude_deg: f64,
    origin_longitude_deg: f64,
}

fn load_gray(path: &Path) -> Result<GrayImage, Box<dyn Error>> {
    let rgb = image::open(path)
        .map_err(|e| format!("{}: {e}", path.display()))?
        .to_rgb8();
    let (width, height) = (rgb.width() as usize, rgb.height() as usize);
    let mut gray = GrayImage::default();
    gray.assign_from_colour(width, height, width * 3, 3, false, rgb.as_raw());
    Ok(gray)
}

fn build(georef_path: &Path, map_path: &Path) -> Result<(), Box<dyn Error>> {
    let text = std::fs::read_to_string(georef_path)
        .map_err(|e| format!("{}: {e}", georef_path.display()))?;
    let file: GeoReferenceFile =
        serde_json::from_str(&text).map_err(|e| format!("{}: {e}", georef_path.display()))?;
    let image_path = georef_path
        .parent()
        .unwrap_or(Path::new("."))
        .join(&file.image);
    let orthophoto = load_gray(&image_path)?;
    if (orthophoto.width() as u32, orthophoto.height() as u32) != (file.width_px, file.height_px) {
        return Err(format!(
            "{} is {} x {} pixels, the georeference says {} x {}",
            image_path.display(),
            orthophoto.width(),
            orthophoto.height(),
            file.width_px,
            file.height_px
        )
        .into());
    }
    let georeference = GeoReference {
        metres_per_pixel: file.metres_per_pixel,
        width_px: file.width_px,
        height_px: file.height_px,
        centre_east_m: file.centre_east_m,
        centre_north_m: file.centre_north_m,
        origin_latitude_deg: file.origin_latitude_deg,
        origin_longitude_deg: file.origin_longitude_deg,
    };

    let mut features = Vec::new();
    Extractor::new(ExtractorConfig::default()).extract(&orthophoto, &mut features);
    let map = FeatureMap::from_orthophoto(&features, &georeference);
    if let Some(directory) = map_path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(directory)?;
    }
    map.save(map_path)?;
    let side = |pixels: u32| pixels as f32 * file.metres_per_pixel;
    println!(
        "{}: {} features from {} ({:.1} m x {:.1} m at {} m per pixel)",
        map_path.display(),
        map.len(),
        image_path.display(),
        side(file.width_px),
        side(file.height_px),
        file.metres_per_pixel
    );
    Ok(())
}

fn locate(map_path: &Path, image_path: &Path, options: &[String]) -> Result<(), Box<dyn Error>> {
    let mut height = None;
    let mut hfov = 1.5f32;
    let mut down = [0.0f32, 0.0, 1.0];
    let mut options = options.iter();
    while let Some(option) = options.next() {
        let value = options
            .next()
            .ok_or_else(|| format!("{option} needs a value"))?;
        match option.as_str() {
            "--height" => height = Some(value.parse::<f32>()?),
            "--hfov" => hfov = value.parse()?,
            "--down" => {
                let parts: Vec<f32> = value.split(',').map(str::parse).collect::<Result<_, _>>()?;
                down = parts.try_into().map_err(|_| "--down takes x,y,z")?;
            }
            other => return Err(format!("unknown option {other}").into()),
        }
    }
    let height_m = height.ok_or("--height is required")?;

    let map = FeatureMap::load(map_path).map_err(|e| format!("{}: {e}", map_path.display()))?;
    let image = load_gray(image_path)?;
    let camera = Camera::from_horizontal_fov(image.width() as u32, image.height() as u32, hfov);
    let mut localizer = Localizer::new(LocalizerConfig::default());
    let frame = Frame {
        image: &image,
        height_m,
        down,
    };
    let started = Instant::now();
    let result = localizer.locate(&map, &camera, &frame, None);
    let elapsed_ms = started.elapsed().as_secs_f64() * 1e3;
    let stats = localizer.stats();
    match result {
        Ok(fix) => {
            let (latitude, longitude) = map.to_geodetic(fix.east_m as f64, fix.north_m as f64);
            println!(
                "fix east={:.2} north={:.2} height={:.2} heading_deg={:.1} lat={:.7} lon={:.7} \
                 inliers={} rms={:.2} scale={:.3} features={} matches={} ms={:.1}",
                fix.east_m,
                fix.north_m,
                fix.height_m,
                fix.heading_rad.to_degrees(),
                latitude,
                longitude,
                fix.inliers,
                fix.rms_m,
                fix.scale,
                stats.features,
                stats.matches,
                elapsed_ms
            );
        }
        Err(reason) => println!(
            "no fix ({reason:?}) features={} matches={} inliers={} ms={:.1}",
            stats.features, stats.matches, stats.inliers, elapsed_ms
        ),
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args
        .iter()
        .map(String::as_str)
        .collect::<Vec<_>>()
        .as_slice()
    {
        ["build", georef, map] => build(Path::new(georef), Path::new(map)),
        ["locate", map, image, ..] => locate(Path::new(map), Path::new(image), &args[3..]),
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("map_builder: {error}");
            ExitCode::FAILURE
        }
    }
}
