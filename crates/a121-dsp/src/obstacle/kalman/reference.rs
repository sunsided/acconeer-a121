//! The hand-written Kalman filter of the first port, kept as a reference for the tests.
//!
//! It does the matrix math of `_KalmanFilter` in
//! `acconeer.exptool.a121.algo.obstacle._processors` (Clear BSD, Copyright Acconeer AB) step
//! by step, as the Python tool does. In a test build, each [`super::KalmanFilter`] steps one
//! of these next to its `minikalman` filter, so the tests can compare the two.

use super::{MEASUREMENT_NOISE_STD, process_noise};

/// A 2 × 2 matrix, row-major.
pub(super) type Matrix = [[f64; 2]; 2];

/// The identity matrix.
const IDENTITY: Matrix = [[1.0, 0.0], [0.0, 1.0]];

/// A Kalman filter with the state distance and speed, and a constant speed model.
#[derive(Debug, Clone)]
pub(super) struct KalmanFilter {
    /// Time between two frames, in seconds.
    dt: f64,
    /// Process noise covariance.
    q: Matrix,
    /// State: distance in meters, speed in meters per second.
    pub(super) x: [f64; 2],
    /// State covariance.
    pub(super) p: Matrix,
}

impl KalmanFilter {
    /// Creates a filter at a measured distance and speed.
    pub(super) fn new(dt: f64, sensitivity: f64, distance_m: f64, velocity_mps: f64) -> Self {
        Self {
            dt,
            q: process_noise(dt, sensitivity),
            x: [distance_m, velocity_mps],
            p: IDENTITY,
        }
    }

    /// Moves the state one frame ahead with the constant speed model.
    pub(super) fn predict(&mut self) {
        let a = [[1.0, self.dt], [0.0, 1.0]];

        self.x = [self.x[0] + self.dt * self.x[1], self.x[1]];
        self.p = add(&mul(&mul(&a, &self.p), &transpose(&a)), &self.q);
    }

    /// Corrects the state with a measured distance and speed.
    ///
    /// The measurement matrix is the identity. As in the Python tool, the scalar
    /// measurement noise goes into all 4 cells of the innovation covariance.
    pub(super) fn update(&mut self, z: [f64; 2]) {
        let r = MEASUREMENT_NOISE_STD.powi(2);
        let s = self.p.map(|row| row.map(|v| v + r));
        let k = mul(&self.p, &inverse(&s));
        let innovation = [z[0] - self.x[0], z[1] - self.x[1]];

        for (x, row) in self.x.iter_mut().zip(&k) {
            *x += row[0] * innovation[0] + row[1] * innovation[1];
        }

        self.p = mul(&sub(&IDENTITY, &k), &self.p);
    }
}

/// Returns `a + b`.
fn add(a: &Matrix, b: &Matrix) -> Matrix {
    [
        [a[0][0] + b[0][0], a[0][1] + b[0][1]],
        [a[1][0] + b[1][0], a[1][1] + b[1][1]],
    ]
}

/// Returns `a - b`.
fn sub(a: &Matrix, b: &Matrix) -> Matrix {
    [
        [a[0][0] - b[0][0], a[0][1] - b[0][1]],
        [a[1][0] - b[1][0], a[1][1] - b[1][1]],
    ]
}

/// Returns the matrix product `a b`.
fn mul(a: &Matrix, b: &Matrix) -> Matrix {
    [
        [
            a[0][0] * b[0][0] + a[0][1] * b[1][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1],
        ],
        [
            a[1][0] * b[0][0] + a[1][1] * b[1][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1],
        ],
    ]
}

/// Returns the transpose of `a`.
fn transpose(a: &Matrix) -> Matrix {
    [[a[0][0], a[1][0]], [a[0][1], a[1][1]]]
}

/// Returns the inverse of `a`. A singular matrix gives infinite or NaN cells.
fn inverse(a: &Matrix) -> Matrix {
    let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];

    [
        [a[1][1] / det, -a[0][1] / det],
        [-a[1][0] / det, a[0][0] / det],
    ]
}
