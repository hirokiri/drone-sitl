//! Between ROS 2 messages and what the localizer takes: pixel formats,
//! camera intrinsics, and the axes of the camera relative to PX4's.

use perception_common::image::GrayImage;
use perception_common::localizer::Camera;
use r2r::sensor_msgs::msg::{CameraInfo, Image};

/// Convert a camera frame to grayscale, reusing `out`'s buffer.
pub fn to_gray(image: &Image, out: &mut GrayImage) -> Result<(), String> {
    let (width, height, step) = (image.width as usize, image.height as usize, image.step as usize);
    let (channels, bgr) = match image.encoding.as_str() {
        "rgb8" => (3, false),
        "bgr8" => (3, true),
        "rgba8" => (4, false),
        "bgra8" => (4, true),
        other => return Err(format!("unsupported image encoding `{other}`")),
    };
    if width == 0 || height == 0 || step < width * channels || image.data.len() < step * height {
        return Err(format!(
            "malformed {width} x {height} image ({} bytes, step {step})",
            image.data.len()
        ));
    }
    out.assign_from_colour(width, height, step, channels, bgr, &image.data);
    Ok(())
}

/// The pinhole model from a `CameraInfo`'s intrinsic matrix K (row-major
/// `[fx 0 cx; 0 fy cy; 0 0 1]`); `None` until it holds a focal length.
pub fn camera_from_info(info: &CameraInfo) -> Option<Camera> {
    let &[fx, _, cx, _, _, cy, ..] = info.k.as_slice() else {
        return None;
    };
    (fx > 0.0).then_some(Camera { focal_px: fx as f32, cx: cx as f32, cy: cy as f32 })
}

/// The direction of gravity in camera axes (x right in the image, y down
/// the image, z along the optical axis), from PX4's attitude quaternion
/// `q = [w, x, y, z]`, the rotation from the body frame (front-right-down)
/// to the world frame (north-east-down).
///
/// The camera looks along the body's down axis with the top of its image
/// towards the nose, so: image right = body right, image down = body back,
/// optical axis = body down.
pub fn down_in_camera(q: &[f32]) -> Option<[f32; 3]> {
    let &[w, x, y, z] = q else {
        return None;
    };
    // World down (0, 0, 1) in body axes: the third row of the rotation
    // matrix of q.
    let down_front = 2.0 * (x * z - w * y);
    let down_right = 2.0 * (y * z + w * x);
    let down_down = 1.0 - 2.0 * (x * x + y * y);
    Some([down_right, -down_front, down_down])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quaternion(roll: f32, pitch: f32, yaw: f32) -> [f32; 4] {
        let (sr, cr) = (roll / 2.0).sin_cos();
        let (sp, cp) = (pitch / 2.0).sin_cos();
        let (sy, cy) = (yaw / 2.0).sin_cos();
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    }

    fn down(q: &[f32; 4]) -> [f32; 3] {
        down_in_camera(q).unwrap()
    }

    fn assert_close(a: [f32; 3], b: [f32; 3]) {
        assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-5), "{a:?} vs {b:?}");
    }

    #[test]
    fn a_malformed_quaternion_gives_nothing() {
        assert!(down_in_camera(&[1.0, 0.0, 0.0]).is_none());
    }

    #[test]
    fn level_camera_looks_straight_down_whatever_the_heading() {
        assert_close(down(&quaternion(0.0, 0.0, 0.0)), [0.0, 0.0, 1.0]);
        assert_close(down(&quaternion(0.0, 0.0, 2.0)), [0.0, 0.0, 1.0]);
    }

    #[test]
    fn nose_down_puts_the_ground_below_towards_the_image_top() {
        // PX4 pitch is positive nose up.
        let below = down(&quaternion(0.0, -0.1, 0.7));
        assert_close(below, [0.0, -(0.1f32.sin()), 0.1f32.cos()]);
    }

    #[test]
    fn rolling_right_puts_the_ground_below_towards_the_image_right() {
        let below = down(&quaternion(0.1, 0.0, -1.0));
        assert_close(below, [0.1f32.sin(), 0.0, 0.1f32.cos()]);
    }

    #[test]
    fn rgb_and_bgr_frames_become_the_same_gray() {
        let mut rgb =
            Image { width: 2, height: 1, step: 6, encoding: "rgb8".into(), ..Default::default() };
        rgb.data = vec![255, 0, 0, 0, 0, 255];
        let mut bgr = rgb.clone();
        bgr.encoding = "bgr8".into();
        bgr.data = vec![0, 0, 255, 255, 0, 0];
        let (mut a, mut b) = (GrayImage::default(), GrayImage::default());
        to_gray(&rgb, &mut a).unwrap();
        to_gray(&bgr, &mut b).unwrap();
        assert_eq!(a, b);
        assert_eq!(a.data(), &[76, 28]);
    }

    #[test]
    fn malformed_frames_are_refused() {
        let mut image =
            Image { width: 4, height: 4, step: 12, encoding: "rgb8".into(), ..Default::default() };
        image.data = vec![0; 10];
        assert!(to_gray(&image, &mut GrayImage::default()).is_err());
        image.encoding = "mono16".into();
        assert!(to_gray(&image, &mut GrayImage::default()).is_err());
    }

    #[test]
    fn intrinsics_come_from_k() {
        let mut info = CameraInfo::default();
        assert!(camera_from_info(&info).is_none());
        info.k = vec![343.5, 0.0, 320.0, 0.0, 343.5, 240.0, 0.0, 0.0, 1.0];
        let camera = camera_from_info(&info).unwrap();
        assert_eq!((camera.focal_px, camera.cx, camera.cy), (343.5, 320.0, 240.0));
    }
}
