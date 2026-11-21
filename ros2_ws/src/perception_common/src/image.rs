//! Grayscale images and the two operations the pipeline needs on them.

/// An 8-bit grayscale image, row-major.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct GrayImage {
    width: usize,
    height: usize,
    data: Vec<u8>,
}

impl GrayImage {
    pub fn new(width: usize, height: usize) -> Self {
        Self { width, height, data: vec![0; width * height] }
    }

    pub fn from_raw(width: usize, height: usize, data: Vec<u8>) -> Self {
        assert_eq!(data.len(), width * height, "pixel buffer does not match the size");
        Self { width, height, data }
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn data(&self) -> &[u8] {
        &self.data
    }

    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }

    #[inline]
    pub fn get(&self, x: usize, y: usize) -> u8 {
        self.data[y * self.width + x]
    }

    #[inline]
    pub fn set(&mut self, x: usize, y: usize, value: u8) {
        self.data[y * self.width + x] = value;
    }

    /// Change the size, keeping the allocation when it is large enough.
    pub fn resize(&mut self, width: usize, height: usize) {
        self.width = width;
        self.height = height;
        self.data.resize(width * height, 0);
    }

    /// Fill from interleaved 8-bit colour (`channels` bytes per pixel, the
    /// first three being red, green, blue or blue, green, red), with rows
    /// `step` bytes apart.
    pub fn assign_from_colour(
        &mut self,
        width: usize,
        height: usize,
        step: usize,
        channels: usize,
        bgr: bool,
        pixels: &[u8],
    ) {
        assert!(channels >= 3 && step >= width * channels);
        assert!(pixels.len() >= step * (height.max(1) - 1) + width * channels);
        self.resize(width, height);
        let (r, b) = if bgr { (2, 0) } else { (0, 2) };
        for y in 0..height {
            let row = &pixels[y * step..y * step + width * channels];
            let out = &mut self.data[y * width..(y + 1) * width];
            for (value, pixel) in out.iter_mut().zip(row.chunks_exact(channels)) {
                // Rec. 601 luma in 8.8 fixed point.
                let luma = 77 * pixel[r] as u32 + 150 * pixel[1] as u32 + 29 * pixel[b] as u32;
                *value = (luma >> 8) as u8;
            }
        }
    }
}

/// Bilinear resampling by `scale` (output pixels per input pixel) into `out`.
///
/// Meant for moderate changes of scale (roughly 0.4 to 2): there is no
/// prefiltering, so strong reductions alias.
pub fn resample(input: &GrayImage, scale: f32, out: &mut GrayImage) {
    assert!(scale > 0.0);
    let width = ((input.width as f32 * scale).round() as usize).max(1);
    let height = ((input.height as f32 * scale).round() as usize).max(1);
    out.resize(width, height);
    let (max_x, max_y) = (input.width - 1, input.height - 1);
    for y in 0..height {
        // Pixel centres: output centre (y + 0.5) maps to input (y + 0.5) / scale.
        let sy = ((y as f32 + 0.5) / scale - 0.5).clamp(0.0, max_y as f32);
        let y0 = sy as usize;
        let y1 = (y0 + 1).min(max_y);
        let fy = sy - y0 as f32;
        for x in 0..width {
            let sx = ((x as f32 + 0.5) / scale - 0.5).clamp(0.0, max_x as f32);
            let x0 = sx as usize;
            let x1 = (x0 + 1).min(max_x);
            let fx = sx - x0 as f32;
            let top = input.get(x0, y0) as f32 * (1.0 - fx) + input.get(x1, y0) as f32 * fx;
            let bottom = input.get(x0, y1) as f32 * (1.0 - fx) + input.get(x1, y1) as f32 * fx;
            out.data[y * width + x] = (top * (1.0 - fy) + bottom * fy + 0.5) as u8;
        }
    }
}

/// 7-tap binomial blur (close to a Gaussian of sigma 1.2), borders clamped.
///
/// `scratch` holds the intermediate horizontal pass.
pub fn blur(input: &GrayImage, scratch: &mut GrayImage, out: &mut GrayImage) {
    const KERNEL: [u32; 7] = [1, 6, 15, 20, 15, 6, 1];
    const SHIFT: u32 = 6;
    let (width, height) = (input.width, input.height);
    scratch.resize(width, height);
    out.resize(width, height);
    if width == 0 || height == 0 {
        return;
    }
    for y in 0..height {
        let row = &input.data[y * width..(y + 1) * width];
        for x in 0..width {
            let mut sum = 0u32;
            for (k, weight) in KERNEL.iter().enumerate() {
                let sx = (x + k).saturating_sub(3).min(width - 1);
                sum += weight * row[sx] as u32;
            }
            scratch.data[y * width + x] = ((sum + (1 << (SHIFT - 1))) >> SHIFT) as u8;
        }
    }
    for y in 0..height {
        for x in 0..width {
            let mut sum = 0u32;
            for (k, weight) in KERNEL.iter().enumerate() {
                let sy = (y + k).saturating_sub(3).min(height - 1);
                sum += weight * scratch.data[sy * width + x] as u32;
            }
            out.data[y * width + x] = ((sum + (1 << (SHIFT - 1))) >> SHIFT) as u8;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp(width: usize, height: usize) -> GrayImage {
        let mut image = GrayImage::new(width, height);
        for y in 0..height {
            for x in 0..width {
                image.set(x, y, (x * 2 + y) as u8);
            }
        }
        image
    }

    #[test]
    fn colour_becomes_luma() {
        let mut gray = GrayImage::default();
        // 2 x 1 image, 4 bytes per pixel, one padding byte per row.
        let pixels = [255, 0, 0, 9, 0, 255, 0, 9, 0];
        gray.assign_from_colour(2, 1, 9, 4, false, &pixels);
        assert_eq!(gray.data(), &[76, 149]);
        gray.assign_from_colour(2, 1, 9, 4, true, &pixels);
        assert_eq!(gray.data(), &[28, 149]);
    }

    #[test]
    fn resample_by_one_is_identity() {
        let input = ramp(31, 17);
        let mut out = GrayImage::default();
        resample(&input, 1.0, &mut out);
        assert_eq!(out, input);
    }

    #[test]
    fn resample_changes_size_and_keeps_content() {
        let input = ramp(80, 40);
        let mut out = GrayImage::default();
        resample(&input, 0.5, &mut out);
        assert_eq!((out.width(), out.height()), (40, 20));
        // Output pixel (10, 5) covers input pixels (20..22, 10..12).
        let expected = (input.get(20, 10) as i32 + input.get(21, 11) as i32) / 2;
        assert!((out.get(10, 5) as i32 - expected).abs() <= 1);
    }

    #[test]
    fn blur_keeps_flat_areas_and_softens_edges() {
        let mut input = GrayImage::new(32, 32);
        for y in 0..32 {
            for x in 16..32 {
                input.set(x, y, 200);
            }
        }
        let (mut scratch, mut out) = (GrayImage::default(), GrayImage::default());
        blur(&input, &mut scratch, &mut out);
        assert_eq!(out.get(4, 16), 0);
        assert_eq!(out.get(28, 16), 200);
        let edge = out.get(16, 16);
        assert!(edge > 60 && edge < 180, "edge pixel {edge}");
    }
}
