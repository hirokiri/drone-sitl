//! visual_matcher: where is the vehicle, judging by what its camera sees?
//!
//! ```text
//! ros2 run visual_matcher visual_matcher --ros-args -p map:=/path/to/map.fmap
//! ```
//!
//! Subscribes to the downward camera and, for every frame, looks for the
//! place on the offline-built feature map that shows the same ground
//! (`perception_common`). A frame that is found gives the vehicle's
//! position, published as
//!
//! * `/visual_matcher/pose` — `geometry_msgs/PoseWithCovarianceStamped` in
//!   the `map` frame (east-north-up, metres from the map's origin), stamped
//!   with the frame's capture time;
//! * `/visual_matcher/fix` — the same position as latitude / longitude.
//!
//! A frame that is not found gives nothing: no message is better than a
//! wrong one.
//!
//! Besides the picture it needs the height above ground, to know how much
//! ground a pixel covers, and the attitude, to know which pixel is straight
//! below. Both come from PX4 (`vehicle_local_position`, `vehicle_attitude`)
//! and neither depends on GNSS: the height is barometric, the attitude
//! inertial. Simulator ground truth is not read.

mod frames;

use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::{Duration, Instant};

use futures::StreamExt;
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use perception_common::image::GrayImage;
use perception_common::localizer::{Camera, Fix, Frame, Localizer, LocalizerConfig};
use perception_common::map::FeatureMap;
use r2r::geometry_msgs::msg::PoseWithCovarianceStamped;
use r2r::px4_msgs::msg::{VehicleAttitude, VehicleLocalPosition};
use r2r::sensor_msgs::msg::{CameraInfo, Image, NavSatFix, NavSatStatus};
use r2r::{QosProfile, log_error, log_info, log_warn};

const NODE: &str = "visual_matcher";
const IMAGE_TOPIC: &str = "/camera/down/image";
const CAMERA_INFO_TOPIC: &str = "/camera/down/camera_info";
const ATTITUDE_TOPIC: &str = "/fmu/out/vehicle_attitude";
const POSE_TOPIC: &str = "/visual_matcher/pose";
const FIX_TOPIC: &str = "/visual_matcher/fix";
const MAP_FRAME: &str = "map";
const REPORT_PERIOD: Duration = Duration::from_secs(10);

/// 1-sigma horizontal accuracy claimed for a fix: the scatter of the matches
/// averaged over their number, but never better than what flights against
/// ground truth have shown.
fn horizontal_sigma_m(fix: &Fix) -> f64 {
    const FLOOR_M: f64 = 0.3;
    (3.0 * fix.rms_m as f64 / (fix.inliers as f64).sqrt()).max(FLOOR_M)
}
/// Height comes from the scale of the match, a weak measurement.
const HEIGHT_SIGMA_FRACTION: f64 = 0.05;
const HEADING_SIGMA_RAD: f64 = 0.03;

struct Config {
    map: PathBuf,
    camera_below_body_m: f32,
    search_radius_m: f32,
    prior_timeout_s: f64,
    min_inliers: u32,
    seed: u64,
}

impl Config {
    fn from_parameters(node: &r2r::Node) -> Result<Self, String> {
        let map: String = node
            .get_parameter("map")
            .map_err(|e| format!("parameter `map` (path of the feature map) is required: {e}"))?;
        let number = |name: &str, default: f64| node.get_parameter::<f64>(name).unwrap_or(default);
        let integer = |name: &str, default: i64| node.get_parameter::<i64>(name).unwrap_or(default);
        let defaults = LocalizerConfig::default();
        Ok(Self {
            map: PathBuf::from(map),
            camera_below_body_m: number("camera_below_body_m", 0.0) as f32,
            search_radius_m: number("search_radius_m", defaults.search_radius_m as f64) as f32,
            prior_timeout_s: number("prior_timeout_s", 2.0),
            min_inliers: integer("min_inliers", defaults.min_inliers as i64).max(2) as u32,
            seed: integer("seed", defaults.seed as i64) as u64,
        })
    }
}

/// Running totals for the periodic log line.
#[derive(Default)]
struct Totals {
    frames: u32,
    fixes: u32,
    relocalized: u32,
    busy: Duration,
}

struct Matcher {
    config: Config,
    map: FeatureMap,
    localizer: Localizer,
    gray: GrayImage,
    camera: Option<Camera>,
    /// Height of PX4's reference point above the ground it started on.
    height_m: Option<f32>,
    /// Gravity in camera axes, from PX4's attitude.
    down: Option<[f32; 3]>,
    /// Last fix (east, north) and the capture time of its frame in seconds.
    last_fix: Option<(f32, f32, f64)>,
    totals: Totals,
    waiting_for: &'static str,
}

impl Matcher {
    /// Locate one camera frame; `None` if it could not be (or not yet).
    fn on_image(&mut self, image: &Image, logger: &str) -> Option<Fix> {
        let (Some(camera), Some(height_m), Some(down)) = (self.camera, self.height_m, self.down)
        else {
            let missing = if self.camera.is_none() {
                CAMERA_INFO_TOPIC
            } else if self.height_m.is_none() {
                "a valid height from PX4"
            } else {
                ATTITUDE_TOPIC
            };
            if missing != self.waiting_for {
                self.waiting_for = missing;
                log_info!(logger, "Waiting for {missing}...");
            }
            return None;
        };
        if let Err(problem) = frames::to_gray(image, &mut self.gray) {
            log_warn!(logger, "Skipping a camera frame: {problem}");
            return None;
        }
        let stamp_s = image.header.stamp.sec as f64 + image.header.stamp.nanosec as f64 * 1e-9;
        let frame =
            Frame { image: &self.gray, height_m: height_m - self.config.camera_below_body_m, down };
        let prior = self
            .last_fix
            .filter(|&(_, _, at)| (stamp_s - at).abs() <= self.config.prior_timeout_s)
            .map(|(east, north, _)| (east, north));

        let started = Instant::now();
        let mut result = self.localizer.locate(&self.map, &camera, &frame, prior);
        if result.is_err() && prior.is_some() {
            // Not where the last fix suggests: look everywhere.
            result = self.localizer.locate(&self.map, &camera, &frame, None);
            self.totals.relocalized += result.is_ok() as u32;
        }
        self.totals.busy += started.elapsed();
        self.totals.frames += 1;

        let fix = result.ok()?;
        self.totals.fixes += 1;
        self.last_fix = Some((fix.east_m, fix.north_m, stamp_s));
        Some(fix)
    }

    fn report(&mut self, logger: &str) {
        let totals = std::mem::take(&mut self.totals);
        if totals.frames == 0 {
            return;
        }
        log_info!(
            logger,
            "{} of {} frames located ({} after searching the whole map), {:.1} ms per frame.",
            totals.fixes,
            totals.frames,
            totals.relocalized,
            totals.busy.as_secs_f64() * 1e3 / totals.frames as f64
        );
    }
}

fn pose_message(fix: &Fix, image: &Image) -> PoseWithCovarianceStamped {
    let mut message = PoseWithCovarianceStamped::default();
    message.header.stamp = image.header.stamp.clone();
    message.header.frame_id = MAP_FRAME.to_owned();
    let pose = &mut message.pose.pose;
    pose.position.x = fix.east_m as f64;
    pose.position.y = fix.north_m as f64;
    pose.position.z = fix.height_m as f64;
    // The top of the image is the vehicle's nose. In the east-north-up map
    // frame, yaw is counter-clockwise from east.
    let yaw = std::f64::consts::FRAC_PI_2 - fix.heading_rad as f64;
    pose.orientation.z = (yaw / 2.0).sin();
    pose.orientation.w = (yaw / 2.0).cos();

    // Row-major 6 x 6 over (x, y, z, roll, pitch, yaw). Roll and pitch are
    // not measured.
    let horizontal = horizontal_sigma_m(fix).powi(2);
    let covariance = &mut message.pose.covariance;
    covariance.resize(36, 0.0);
    covariance[0] = horizontal;
    covariance[7] = horizontal;
    covariance[14] = (HEIGHT_SIGMA_FRACTION * fix.height_m as f64).powi(2);
    covariance[21] = f64::MAX;
    covariance[28] = f64::MAX;
    covariance[35] = HEADING_SIGMA_RAD.powi(2);
    message
}

fn fix_message(fix: &Fix, image: &Image, map: &FeatureMap) -> NavSatFix {
    let (latitude, longitude) = map.to_geodetic(fix.east_m as f64, fix.north_m as f64);
    let horizontal = horizontal_sigma_m(fix).powi(2);
    let mut message = NavSatFix::default();
    message.header.stamp = image.header.stamp.clone();
    message.header.frame_id = MAP_FRAME.to_owned();
    message.status.status = NavSatStatus::STATUS_FIX as i8;
    message.latitude = latitude;
    message.longitude = longitude;
    // Height above ground is known, altitude above the ellipsoid is not.
    message.altitude = f64::NAN;
    message.position_covariance.resize(9, 0.0);
    message.position_covariance[0] = horizontal;
    message.position_covariance[4] = horizontal;
    message.position_covariance_type = NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN as u8;
    message
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let context = r2r::Context::create()?;
    let mut node = r2r::Node::create(context, NODE, "")?;
    let logger = node.logger().to_owned();

    let config = Config::from_parameters(&node)?;
    let map = FeatureMap::load(&config.map)
        .map_err(|e| format!("cannot load the feature map {}: {e}", config.map.display()))?;
    if map.is_empty() {
        return Err(format!("the feature map {} is empty", config.map.display()).into());
    }
    log_info!(
        &logger,
        "Map {}: {} features at {} m per pixel.",
        config.map.display(),
        map.len(),
        map.metres_per_pixel()
    );
    let localizer = Localizer::new(LocalizerConfig {
        min_inliers: config.min_inliers,
        search_radius_m: config.search_radius_m,
        seed: config.seed,
        ..Default::default()
    });

    let sensor = QosProfile::sensor_data;
    let mut images = node.subscribe::<Image>(IMAGE_TOPIC, sensor())?;
    let mut camera_infos = node.subscribe::<CameraInfo>(CAMERA_INFO_TOPIC, sensor())?;
    let mut attitudes = node.subscribe::<VehicleAttitude>(ATTITUDE_TOPIC, sensor())?;
    let local_position_topic = format!(
        "/fmu/out/vehicle_local_position_v{}",
        VehicleLocalPosition::MESSAGE_VERSION as u32
    );
    let mut local_positions =
        node.subscribe::<VehicleLocalPosition>(&local_position_topic, sensor())?;
    let pose_publisher =
        node.create_publisher::<PoseWithCovarianceStamped>(POSE_TOPIC, QosProfile::default())?;
    let fix_publisher = node.create_publisher::<NavSatFix>(FIX_TOPIC, QosProfile::default())?;

    let matcher = Rc::new(RefCell::new(Matcher {
        config,
        map,
        localizer,
        gray: GrayImage::default(),
        camera: None,
        height_m: None,
        down: None,
        last_fix: None,
        totals: Totals::default(),
        waiting_for: "",
    }));

    let mut pool = LocalPool::new();
    let spawner = pool.spawner();
    {
        let matcher = matcher.clone();
        spawner.spawn_local(async move {
            while let Some(info) = camera_infos.next().await {
                matcher.borrow_mut().camera = frames::camera_from_info(&info);
            }
        })?;
    }
    {
        let matcher = matcher.clone();
        spawner.spawn_local(async move {
            while let Some(attitude) = attitudes.next().await {
                matcher.borrow_mut().down = frames::down_in_camera(&attitude.q);
            }
        })?;
    }
    {
        let matcher = matcher.clone();
        spawner.spawn_local(async move {
            while let Some(position) = local_positions.next().await {
                // PX4's z points down; its origin is on the ground.
                matcher.borrow_mut().height_m = position.z_valid.then_some(-position.z);
            }
        })?;
    }
    {
        let matcher = matcher.clone();
        let logger = logger.clone();
        spawner.spawn_local(async move {
            while let Some(image) = images.next().await {
                let mut matcher = matcher.borrow_mut();
                let Some(fix) = matcher.on_image(&image, &logger) else {
                    continue;
                };
                let sent = pose_publisher
                    .publish(&pose_message(&fix, &image))
                    .and(fix_publisher.publish(&fix_message(&fix, &image, &matcher.map)));
                if let Err(error) = sent {
                    log_error!(&logger, "Cannot publish a fix: {error}");
                }
            }
        })?;
    }

    log_info!(&logger, "Locating frames of {IMAGE_TOPIC}; publishing {POSE_TOPIC}.");
    let mut last_report = Instant::now();
    loop {
        node.spin_once(Duration::from_millis(50));
        pool.run_until_stalled();
        if last_report.elapsed() >= REPORT_PERIOD {
            last_report = Instant::now();
            matcher.borrow_mut().report(&logger);
        }
    }
}

fn main() {
    if let Err(error) = run() {
        eprintln!("{NODE}: {error}");
        std::process::exit(1);
    }
}
