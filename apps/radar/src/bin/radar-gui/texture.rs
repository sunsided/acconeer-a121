//! Conversion of grids into heatmap textures.

use eframe::egui::{ColorImage, Context, TextureHandle, TextureOptions};
use radar_core::Grid;
use radar_core::colormap::{DbScale, viridis};

/// A texture that is updated in place from grids of changing content.
pub struct HeatmapTexture {
    /// Texture name, for debugging.
    name: &'static str,
    /// The texture. `None` until the first update.
    handle: Option<TextureHandle>,
}

impl HeatmapTexture {
    /// Creates an empty texture slot.
    pub fn new(name: &'static str) -> Self {
        Self { name, handle: None }
    }

    /// Uploads `grid` as a viridis dB image and returns the texture.
    ///
    /// `flip_rows` puts grid row 0 at the bottom of the image.
    pub fn update(
        &mut self,
        ctx: &Context,
        grid: &Grid,
        dynamic_range_db: f32,
        flip_rows: bool,
    ) -> &TextureHandle {
        let image = to_image(grid, dynamic_range_db, flip_rows);
        let options = TextureOptions::NEAREST;

        match &mut self.handle {
            Some(handle) => {
                handle.set(image, options);
                handle
            }
            slot => slot.insert(ctx.load_texture(self.name, image, options)),
        }
    }
}

/// Renders a grid into an RGB image. Each grid cell is one pixel.
fn to_image(grid: &Grid, dynamic_range_db: f32, flip_rows: bool) -> ColorImage {
    let scale = DbScale::new(grid.max().unwrap_or(1.0), dynamic_range_db);
    let (rows, cols) = (grid.rows().max(1), grid.cols().max(1));
    let mut rgb = Vec::with_capacity(rows * cols * 3);

    for y in 0..rows {
        let row = if flip_rows { rows - 1 - y } else { y };
        for col in 0..cols {
            let value = grid.get(row, col).unwrap_or(0.0);
            rgb.extend_from_slice(&viridis(scale.normalize(value)));
        }
    }

    ColorImage::from_rgb([cols, rows], &rgb)
}
