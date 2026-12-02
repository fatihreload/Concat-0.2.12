// SPDX-License-Identifier: AGPL-3.0-or-later

//! One object followed through a run of frames.
//!
//! Stabilization measures how the whole picture moved; this follows one
//! patch of it. The patch is a region chosen on the first frame. Corners
//! inside it are tracked from frame to frame by the same Lucas-Kanade flow
//! the stabilizer uses (followed back again to drop the lost ones), and the
//! tracks that agree are fitted by [`super::stabilize::fit::ransac`] to one
//! similarity: a shift, a turn and a zoom. Composing those frame by frame
//! says where the region's centre is now, and how much bigger or turned the
//! object has become since the first frame.
//!
//! Plain arithmetic, no model, and the pictures are the stabilizer's:
//! [`Gray`] at the analysis size.

use crate::stabilize::fit::{self, Pair};
use crate::stabilize::track::{Gray, Pyramid};

/// Cells about this many pixels square when the region's corners are
/// picked: small, since a region is a small part of the picture.
const CELL: usize = 12;
/// Corners a cell may hold.
const PER_CELL: usize = 3;
/// The nearest two corners may be, in pixels.
const SPACING: f32 = 4.0;
/// A track agreeing with the object lands within this many pixels of where
/// the object's movement sends it.
const AGREE: f64 = 1.5;
/// A point followed forward and back must return within this many pixels.
const ROUND_TRIP: f32 = 0.7;
/// Fewer agreeing tracks than this is no answer for a frame.
const MIN_AGREEING: usize = 4;
/// Fewer corners than this at the start and the region has too little
/// texture to follow.
const MIN_START: usize = 6;

/// The patch to follow, as fractions of the first picture: `(0, 0)` its
/// top-left, `(1, 1)` its bottom-right.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Region {
    /// Left edge.
    pub x: f64,
    /// Top edge.
    pub y: f64,
    /// Width.
    pub width: f64,
    /// Height.
    pub height: f64,
}

impl Region {
    /// A square-ish patch about a point, `size` being a fraction of the
    /// picture's height: the way a piece of text is placed on an object.
    pub fn around(x: f64, y: f64, size: f64, aspect: f64) -> Region {
        let height = size.clamp(0.02, 1.0);
        let width = (height / aspect.max(0.01)).clamp(0.02, 1.0);
        Region {
            x: x - width / 2.0,
            y: y - height / 2.0,
            width,
            height,
        }
    }
}

/// Where the object is, relative to the first frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// The region's centre, as a fraction of the picture's width.
    pub x: f64,
    /// The same down the picture, as a fraction of its height.
    pub y: f64,
    /// How much bigger the object is than on the first frame.
    pub scale: f64,
    /// How far it has turned since, in radians, clockwise on screen.
    pub angle: f64,
}

/// Follows one region through frames, one at a time.
pub struct ObjectTracker {
    previous: Pyramid,
    points: Vec<(f32, f32)>,
    width: f64,
    height: f64,
    /// The region's centre now, in pixels.
    centre: (f64, f64),
    /// The region's half-size on the first frame, in pixels.
    half: (f64, f64),
    scale: f64,
    angle: f64,
}

impl ObjectTracker {
    /// Starts on the first frame. `None` when the region has too little
    /// texture to follow: a plain wall, a clear sky.
    pub fn start(first: Gray, region: Region) -> Option<ObjectTracker> {
        let (width, height) = (first.width as f64, first.height as f64);
        let pyramid = Pyramid::of(first);
        let centre = (
            (region.x + region.width / 2.0) * width,
            (region.y + region.height / 2.0) * height,
        );
        let half = (region.width * width / 2.0, region.height * height / 2.0);
        let points = corners_in(&pyramid, centre, half, &[]);
        if points.len() < MIN_START {
            return None;
        }
        Some(ObjectTracker {
            previous: pyramid,
            points,
            width,
            height,
            centre,
            half,
            scale: 1.0,
            angle: 0.0,
        })
    }

    /// Where the object is now.
    pub fn pose(&self) -> Pose {
        Pose {
            x: self.centre.0 / self.width,
            y: self.centre.1 / self.height,
            scale: self.scale,
            angle: self.angle,
        }
    }

    /// Takes the next frame. `Some` with the object's new pose, or `None`
    /// when too few tracks agreed to say: the pose then stays where it was.
    pub fn push(&mut self, image: Gray) -> Option<Pose> {
        let next = Pyramid::of(image);
        let tracked: Vec<((f32, f32), (f32, f32))> = self
            .points
            .iter()
            .filter_map(|&from| {
                let to = self.previous.flow(&next, from)?;
                let back = next.flow(&self.previous, to)?;
                ((back.0 - from.0).powi(2) + (back.1 - from.1).powi(2)
                    <= ROUND_TRIP * ROUND_TRIP)
                    .then_some((from, to))
            })
            .collect();
        let pairs: Vec<Pair> = tracked
            .iter()
            .map(|&(from, to)| {
                (
                    (f64::from(from.0), f64::from(from.1)),
                    (f64::from(to.0), f64::from(to.1)),
                )
            })
            .collect();
        let Some(robust) = fit::ransac(&pairs, AGREE, MIN_AGREEING) else {
            // Lost this frame: keep the points and the last picture, so a
            // frame later the flow tries again from where it was.
            return None;
        };
        let similarity = robust.similarity;
        self.centre = similarity.apply(self.centre);
        self.scale *= similarity.scale();
        self.angle += similarity.angle();
        let mut survivors: Vec<(f32, f32)> = tracked
            .iter()
            .zip(&robust.inliers)
            .filter(|(_, inlier)| **inlier)
            .map(|((_, to), _)| *to)
            .collect();
        // Topped up from the region's present box when the tracks thin out.
        if survivors.len() < MIN_START * 2 {
            let half = (self.half.0 * self.scale, self.half.1 * self.scale);
            let fresh = corners_in(&next, self.centre, half, &survivors);
            survivors.extend(fresh);
        }
        self.points = survivors;
        self.previous = next;
        Some(self.pose())
    }
}

/// The picture's corners inside a box about `centre`, none nearer than the
/// spacing to one of `taken`.
fn corners_in(
    pyramid: &Pyramid,
    centre: (f64, f64),
    half: (f64, f64),
    taken: &[(f32, f32)],
) -> Vec<(f32, f32)> {
    let (left, right) = (centre.0 - half.0, centre.0 + half.0);
    let (top, bottom) = (centre.1 - half.1, centre.1 + half.1);
    pyramid
        .corners(CELL, PER_CELL, SPACING, taken)
        .into_iter()
        .filter(|&(x, y)| {
            f64::from(x) >= left
                && f64::from(x) <= right
                && f64::from(y) >= top
                && f64::from(y) <= bottom
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A smooth, busy pattern, drawn as if the scene had moved by `(dx, dy)`.
    fn scene(width: usize, height: usize, dx: f32, dy: f32) -> Gray {
        let mut gray = Gray::filled(width, height, 0.0);
        for y in 0..height {
            for x in 0..width {
                let (u, v) = (x as f32 - dx, y as f32 - dy);
                let value = 128.0
                    + 50.0 * (u * 0.31).sin() * (v * 0.27).cos()
                    + 40.0 * (u * 0.13 + v * 0.17).sin();
                gray.data[y * width + x] = value;
            }
        }
        gray
    }

    #[test]
    fn follows_a_steady_drift() {
        let region = Region {
            x: 0.35,
            y: 0.35,
            width: 0.3,
            height: 0.3,
        };
        let mut tracker =
            ObjectTracker::start(scene(240, 160, 0.0, 0.0), region).expect("texture to follow");
        let mut last = tracker.pose();
        for frame in 1..=6 {
            let step = frame as f32;
            last = tracker
                .push(scene(240, 160, 2.0 * step, 1.0 * step))
                .unwrap_or(last);
        }
        let start = (0.5 * 240.0, 0.5 * 160.0);
        let moved = (last.x * 240.0 - start.0, last.y * 160.0 - start.1);
        assert!((moved.0 - 12.0).abs() < 1.5, "across: {moved:?}");
        assert!((moved.1 - 6.0).abs() < 1.5, "down: {moved:?}");
    }

    #[test]
    fn a_flat_region_is_refused() {
        let region = Region::around(0.5, 0.5, 0.3, 1.0);
        assert!(ObjectTracker::start(Gray::filled(240, 160, 100.0), region).is_none());
    }
}
