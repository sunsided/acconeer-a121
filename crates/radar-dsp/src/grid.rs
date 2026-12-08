//! A dense two-dimensional array of `f32` values.

use crate::prelude::*;

/// A dense `rows × cols` array of `f32` values in row-major order.
///
/// A distance-velocity map uses rows for velocity bins and columns for distance points.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Grid {
    /// Number of rows.
    rows: usize,
    /// Number of columns.
    cols: usize,
    /// The values. The length is always `rows * cols`.
    data: Vec<f32>,
}

impl Grid {
    /// Creates a grid of zeros.
    ///
    /// # Panics
    ///
    /// Panics if `rows * cols` overflows `usize`.
    #[must_use]
    pub fn zeros(rows: usize, cols: usize) -> Self {
        let len = rows
            .checked_mul(cols)
            .expect("grid size must fit into usize");

        Self {
            rows,
            cols,
            data: vec![0.0; len],
        }
    }

    /// Returns the number of rows.
    #[must_use]
    pub fn rows(&self) -> usize {
        self.rows
    }

    /// Returns the number of columns.
    #[must_use]
    pub fn cols(&self) -> usize {
        self.cols
    }

    /// Returns the value at `row`, `col`, or `None` outside the grid.
    #[must_use]
    pub fn get(&self, row: usize, col: usize) -> Option<f32> {
        if col >= self.cols {
            return None;
        }

        self.data
            .get(row.checked_mul(self.cols)?.checked_add(col)?)
            .copied()
    }

    /// Sets the value at `row`, `col`. Does nothing outside the grid.
    pub fn set(&mut self, row: usize, col: usize, value: f32) {
        if col >= self.cols {
            return;
        }

        if let Some(slot) = row
            .checked_mul(self.cols)
            .and_then(|start| start.checked_add(col))
            .and_then(|index| self.data.get_mut(index))
        {
            *slot = value;
        }
    }

    /// Returns row `row`, or `None` if it does not exist.
    #[must_use]
    pub fn row(&self, row: usize) -> Option<&[f32]> {
        let start = row.checked_mul(self.cols)?;
        self.data.get(start..start.checked_add(self.cols)?)
    }

    /// Returns all values in row-major order.
    #[must_use]
    pub fn data(&self) -> &[f32] {
        &self.data
    }

    /// Returns all values in row-major order, for in-place changes.
    pub fn data_mut(&mut self) -> &mut [f32] {
        &mut self.data
    }

    /// Returns the largest value, or `None` for an empty grid. NaN values are ignored.
    #[must_use]
    pub fn max(&self) -> Option<f32> {
        self.data
            .iter()
            .copied()
            .filter(|v| !v.is_nan())
            .max_by(f32::total_cmp)
    }
}
