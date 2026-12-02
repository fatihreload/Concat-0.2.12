// SPDX-License-Identifier: AGPL-3.0-or-later

//! Following an object through a clip's picture, for text that rides on it.
//!
//! The media is decoded small and grey, as the stabilizer's analysis does,
//! along the stretch of source a text clip and a video clip share. The
//! region the text sits over is followed by
//! [`concat_vision::object_track::ObjectTracker`], and the poses it
//! reports become keys on the text's position (`offsetX`, `offsetY`), so
//! the text moves with the object and stays editable like any keyed clip.
//!
//! Two parts, apart on purpose: [`follow`] reads the media and is the slow
//! one, so it runs on its own thread; [`write_keys`] only turns poses into
//! keys, and is the part the window applies to the project as one edit.

use std::path::PathBuf;

use concat_core::time::Rational;
use concat_media::{DecodeOptions, Decoder, FrameSource};
use concat_project::model::{Clip, KeyEase, KeyProperty};
use concat_vision::object_track::{ObjectTracker, Pose, Region};
use concat_vision::stabilize::track::Gray;

use crate::stabilize::{StabilizeRequest, analysis_size};

/// What to follow: one region of one media file over a stretch of source.
#[derive(Clone, Debug, PartialEq)]
pub struct FollowRequest {
    /// The media file.
    pub media_path: String,
    /// The media's picture size, when the document knows it.
    pub media_size: Option<(u32, u32)>,
    /// The stretch of source to follow through, in seconds.
    pub from: f64,
    /// Its end.
    pub to: f64,
    /// The patch of the picture at `from`, as fractions of it.
    pub region: Region,
}

/// Where the object was at one instant of the source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Seconds into the media.
    pub at: f64,
    /// Where the object was.
    pub pose: Pose,
}

/// Follows the request's region through its stretch. Blocks for the whole
/// run, so run it on its own thread. `cancelled` is asked before each
/// frame; `progress` is told `0..=1` as it goes. A frame the tracker could
/// not read keeps the pose before it, so the answer has a sample for every
/// frame decoded.
pub fn follow(
    request: &FollowRequest,
    cancelled: &dyn Fn() -> bool,
    progress: &mut dyn FnMut(f32),
) -> Result<Vec<Sample>, String> {
    if request.to <= request.from {
        return Err("nothing to follow: the stretch is empty".to_owned());
    }
    let size = analysis_size(&StabilizeRequest {
        project: PathBuf::new(),
        media_path: request.media_path.clone(),
        media_size: request.media_size,
        ranges: Vec::new(),
    })?;
    let options = DecodeOptions::default()
        .starting_at(Rational::approximate(request.from).unwrap_or(Rational::ZERO))
        .scaled_to(size.0, size.1);
    let mut decoder = Decoder::open(&request.media_path, &options)
        .map_err(|error| format!("{}: {error}", request.media_path))?;
    progress(0.0);

    let span = request.to - request.from;
    let mut tracker: Option<ObjectTracker> = None;
    let mut samples: Vec<Sample> = Vec::new();
    loop {
        if cancelled() {
            return Err("following cancelled".to_owned());
        }
        let Some(frame) = decoder.next_frame().map_err(|error| error.to_string())? else {
            break;
        };
        let at = decoder
            .position()
            .map(|position| position.as_f64())
            .unwrap_or_else(|| samples.last().map_or(request.from, |last| last.at + 1.0 / 30.0));
        let gray = Gray::of_frame(&frame);
        let pose = match tracker.take() {
            Some(mut active) => {
                let pose = active.push(gray).unwrap_or_else(|| active.pose());
                tracker = Some(active);
                pose
            }
            None => {
                let started = ObjectTracker::start(gray, request.region).ok_or_else(|| {
                    "too little detail there to follow: pick something with texture".to_owned()
                })?;
                let pose = started.pose();
                tracker = Some(started);
                pose
            }
        };
        samples.push(Sample { at, pose });
        progress((((at - request.from) / span).clamp(0.0, 1.0)) as f32);
        if at >= request.to {
            break;
        }
    }
    progress(1.0);
    if samples.len() < 2 {
        return Err("no picture to follow in that stretch".to_owned());
    }
    Ok(samples)
}

/// The nearest two keys may be, in seconds of the text clip: enough keys
/// to follow a hand-held shot without a key on every frame.
const KEY_SPACING: f64 = 0.1;

/// Writes the object's path onto `text` as keys on its position, replacing
/// any it had there. `video` is the clip whose picture was followed: the
/// samples are in its media's seconds, and the picture is taken to fill
/// the frame (scaled and moved by the video clip's own scale and offset).
/// Returns how many keys each of the two properties now has.
pub fn write_keys(text: &mut Clip, video: &Clip, samples: &[Sample]) -> Result<usize, String> {
    if video.speed_curve.is_some() {
        return Err("a clip with a speed curve cannot be followed yet".to_owned());
    }
    if video.speed <= 0.0 || text.duration <= 0.0 {
        return Err("nothing to follow: a clip has no length".to_owned());
    }
    // Poses smoothed over three frames: the flow is exact to a fraction of
    // a pixel, but a pixel at the analysis size is a visible tremble once
    // the text is set big.
    let smooth = |index: usize, pick: &dyn Fn(&Pose) -> f64| -> f64 {
        let low = index.saturating_sub(1);
        let high = (index + 1).min(samples.len() - 1);
        let window = &samples[low..=high];
        window.iter().map(|sample| pick(&sample.pose)).sum::<f64>() / window.len() as f64
    };
    let spacing = (KEY_SPACING / text.duration).max(0.004);
    text.clear_keys(KeyProperty::OffsetX);
    text.clear_keys(KeyProperty::OffsetY);
    let mut last_at = f64::NEG_INFINITY;
    let mut written = 0usize;
    for (index, sample) in samples.iter().enumerate() {
        let timeline = video.start + (sample.at - video.source_start) / video.speed;
        let at = (timeline - text.start) / text.duration;
        if !(0.0..=1.0).contains(&at) || at - last_at < spacing {
            continue;
        }
        let x = smooth(index, &|pose| pose.x);
        let y = smooth(index, &|pose| pose.y);
        text.set_key(
            KeyProperty::OffsetX,
            at,
            video.offset_x + (x - 0.5) * video.scale,
            KeyEase::LINEAR,
        );
        text.set_key(
            KeyProperty::OffsetY,
            at,
            video.offset_y + (y - 0.5) * video.scale,
            KeyEase::LINEAR,
        );
        last_at = at;
        written += 1;
    }
    if written < 2 {
        return Err("the text and the picture barely overlap there".to_owned());
    }
    Ok(written)
}

/// Where in the video's picture a text clip sits at one instant, as the
/// fractions the tracker's [`Region`] wants: the start of a follow. The
/// inverse of the mapping [`write_keys`] applies.
pub fn picture_position(text_offset: (f64, f64), video: &Clip) -> (f64, f64) {
    let scale = video.scale.max(0.01);
    (
        0.5 + (text_offset.0 - video.offset_x) / scale,
        0.5 + (text_offset.1 - video.offset_y) / scale,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use concat_project::model::ClipKind;

    fn clip(start: f64, duration: f64) -> Clip {
        Clip::blank("c", "t", ClipKind::Video, "clip", start, duration)
    }

    fn drifting(seconds: f64) -> Vec<Sample> {
        // An object crossing the picture left to right in `seconds`.
        (0..=(seconds * 30.0) as usize)
            .map(|frame| {
                let at = frame as f64 / 30.0;
                Sample {
                    at,
                    pose: Pose {
                        x: 0.25 + 0.5 * at / seconds,
                        y: 0.5,
                        scale: 1.0,
                        angle: 0.0,
                    },
                }
            })
            .collect()
    }

    #[test]
    fn keys_follow_the_object_across_the_frame() {
        let video = clip(0.0, 4.0);
        let mut text = clip(0.0, 4.0);
        let written = write_keys(&mut text, &video, &drifting(4.0)).expect("keys");
        assert!(written > 10);
        let first = text.value_at(KeyProperty::OffsetX, 0.0);
        let last = text.value_at(KeyProperty::OffsetX, 1.0);
        assert!((first - (-0.25)).abs() < 0.02, "first {first}");
        assert!((last - 0.25).abs() < 0.04, "last {last}");
    }

    #[test]
    fn a_text_clip_that_misses_the_picture_is_refused() {
        let video = clip(0.0, 2.0);
        let mut text = clip(10.0, 2.0);
        assert!(write_keys(&mut text, &video, &drifting(2.0)).is_err());
    }

    #[test]
    fn the_picture_position_undoes_the_keys() {
        let mut video = clip(0.0, 4.0);
        video.scale = 1.0;
        let (x, y) = picture_position((0.1, -0.2), &video);
        assert!((x - 0.6).abs() < 1e-9 && (y - 0.3).abs() < 1e-9);
    }
}
