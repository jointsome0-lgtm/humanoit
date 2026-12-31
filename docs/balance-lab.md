# Balance lab (local experiment)

Compare two feedback controllers on the same fitted body. This is **not**
a before/after comparison with the regular editor. No tracking, keyframe
baking or changes to the current character are required.

## Reproduce

Start with the [local preview setup](local-setup.md) (`npm ci`, then
`npm run setup:local` if the local model is not installed). Run:

```sh
node scripts/balance-lab.mjs 5874
```

Open the loopback URL printed by the script with WebGL2 enabled. Under
**Dynamics → Load**, click **Balance lab · experimental**. This launcher
serves the local editor on 127.0.0.1 only. It does not install a model or
start Companion. The normal development and distribution builds do not
enable the lab.

1. **Two shifts** compares the original research controller (V18) with
   Clasp. On Petite, try **After rising**, 70 kg and **11 cm** per shift.
   Check the foot placements at 7.1–7.5 s. Also try 13 cm: staying upright
   and keeping the peak force low are different objectives.
2. **Shift + push** compares Clasp with Harbor. On the default preview
   body, try the preset: 70 kg, two 9 cm shifts after rising and a backward
   18 N·s impulse. Press **Go to push**. Pause and alternate **Before** and
   **After** at the same instant. Use **Support** to see the load transfer.
   Try a rightward impulse at the same instant (sample 818, about 6.82 s).
   Both controllers now share the moving-support response, so the two
   tracks can agree. This compares policies, not Git revisions.
3. Drag the chart or step one sample at a time. Use **Angles** or
   **Muscles** to inspect a leg. Choose a time and apply another push to
   replace the previous one. Changing mass or deck motion keeps this push;
   selecting a different comparison resets its preset.
4. Close with **Back to editor** or Escape. Computation uses a dedicated
   worker and a separate viewer, not the editor's animation loop.

## What the stepping controllers do

Clasp and Harbor estimate support motion from loaded feet. During a rear
catch the supporting leg manages pressure while the other leg steps. If
the feet end up far apart, the trailing foot can follow. The controller
reduces its load request and checks for release before swinging that foot.
Once pressure and motion settle over both soles, the next correction starts
from the new stance. This changes motor requests, not recorded poses or
contact forces. Harbor also responds to a simultaneous torso impulse.

## How to read a run

The model has a free root. The editor's rest joints supply segment lengths.
Mass, soft contact, actuator dynamics and strength are estimates. The solver
integrates contact at 720 Hz, updates control at 240 Hz and records at 120 Hz
for up to 9.6 s. Each half-cosine deck shift lasts 0.25 s. Only the world
sees the deck schedule and the 16-sample impulse; both controllers receive
the same two voluntary commands: lower by 10 cm at 2.05 s and stand up at
5.60 s. Playback speed does not change simulation timing.

- Vertical forces are divided by body weight. The chart samples the load at
  the recording rate. The instantaneous peak and the largest **50 ms rolling
  mean** are computed at the integration rate, not from the chart.
- **Drop vs cue** uses hip height at the squat command, not the start of
  the recording. **Drop vs stance** uses the mean of samples 79–102,
  before any deck motion. It is blank if a push starts earlier. A positive
  drop means lower hips. The final label flags a completed task more than
  1.5 cm from that initial stance without changing the task score.
- A measured step requires unloading below 1.5% of weight, at least two
  samples with 5 mm of clearance, reloading above 4%, and at least 3 cm
  of displacement **relative to the deck**. A requested step may not count.
- Settling requires a full run and a final 0.4 s with speed below 0.08 m/s,
  tilt below 8° relative to the initial pitch, and both feet loaded above
  4% each. Completing the task also requires five loaded samples within
  15 mm of the target squat depth just before rising, and final height
  within 15 mm of the squat cue height.
- A stop is **not** a simulated impact or a successful recovery. Only the
  feet model ground contact here. No trajectory is filled in after a stop.
  Muscle overlays are modeled activations, not EMG. These are controlled
  comparisons, not validation against measurements on people.

## Focused checks

```sh
node --test tests/dynamics/balance-lab.test.mjs
```

The test builds a synthetic stick rig. It needs no downloads or model pack.
For UI checks, start a run, change one setting, close while computing, then
open it again. Check that the editor pose is unchanged, the lab recomputes
both traces and charts stop at the last simulated sample.
