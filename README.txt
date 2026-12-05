Concat 0.2.12 - Effect Timeline Touch Fix

Files changed:
- src/crates/concat/ui/timeline/lanes.slint
- .github/src/crates/concat/ui/timeline/lanes.slint (mirrored copy)

Changes:
1. Touch resize hit area is 20 logical pixels (desktop remains unchanged).
2. A finger placed on a clip edge starts a trim immediately, even if the clip
   was not selected before. The selection callback runs before the trim.
3. Tapping an effect layer continues to use the existing clip-selection and
   inspector flow, exposing its effect controls in the editor.

Apply by replacing the two files at the matching paths in the source tree.
This is a focused source patch, not a compiled APK. Rebuild the Android app
with the repository's existing build workflow to test it on-device.
