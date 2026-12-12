# Scene author's reference — 惯性测量单元

Read this whole file before writing a scene. It is the contract every scene file obeys.
The worked examples are `scenes/10-open.js` (a 3D scene with no panel) and
`scenes/40-drift.js` (the world on the left, a panel of plots on the right): copy their
structure.

## What this film is

A Chinese-narrated, 3D explainer on how an inertial measurement unit works, for robotics
readers: the principle (what a MEMS gyro and accelerometer really measure), what goes wrong
when you integrate them, how estimators make them usable (complementary and Mahony filters,
an error-state Kalman filter, preintegration), and the two applications (the rate loop of a
flight controller; lidar- and visual-inertial odometry).

Its one rule: **what is on screen is computed, not drawn.** Every curve, vector, table
number and failure in the film comes out of `imu-core.js`, which runs once when the page
loads and puts everything in `RUN`. A scene's job is to decide *what to reveal when*. Never
hard-code a number that the core produces; read it from `RUN`. Never draw a curve that is
meant to be a measurement by hand.

The film has a second rule that is unusual: **nobody who checks your scene can look at a
picture.** Your work is checked by the tools in "How to check" below, which read what the
page says it drew and the colour balance of the result. Compose for those readings, and
then also render the sheets and look at them yourself.

## The commands

All from the project directory `imu-promo/`. Python:
`C:\Users\Polaris\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe`
(set `PYTHONIOENCODING=utf-8`). Put `..\tools\ffmpeg` on `PATH` before `shots.py`.

    python build_page.py --only gyro --out preview_gyro.html
                                                     a page with just your scene
    python frameshot.py gyro                        the gate: a frame at every
                                                     narration line and one at its end; prints every
                                                     problem (a text off the frame, under a cinema
                                                     bar, overlapping another, in the subtitle
                                                     band or the chapter tag's corner; a frame
                                                     too dark, too full, or with no colour of its own).
                                                     Exit code 1 if it printed anything.
                                                     Add --show to see every text it drew.
    python shots.py --scenes gyro --cues "0+1,2+2,4+1,7+2,9+3"
                                                     renders one frame at each of those moments into
                                                     shots/ and tiles them six to a sheet.
                                                     `--cues i+x` = x seconds after line i starts.
                                                     LOOK at the sheets: the gate cannot see
                                                     whether a curve is behind a box or a label
                                                     sits on a line.
    node whatshot.mjs preview_gyro.html 3 9 15      every text of those frames, with its box
    node palette.mjs preview_gyro.html 3 9 15       how much of the frame is lit, and its colours
    node findcam.mjs preview_gyro.html              where a grid of cameras puts a given point
    node test_core.mjs                              the core's own checks (all must pass;
                                                     do not change imu-core.js or this test)

Scene files live in `src/scenes/NN-key.js` and are included by `build_page.py` in filename
order. Only edit the files you are assigned. If you believe a shared file (`registry.js`,
`tiny3d.js`, `viz.js`, `tail.js`, `head.html`, `imu-core.js`) has a bug, report it; do not
edit it.

## The scene contract

```js
(() => {                                   // file-local scope; no globals leak
  // anything you want to compute once (indices, maxima, sampled paths) goes here, at load
  scene({
    key: 'gyro',                           // must match the id in script.json
    mb: 1,                                 // no motion blur (3D scenes): keep it
    bloom: .9,                             // optional, multiplies the global bloom
    ch: ['Ⅰ', '原理', 'THE PRINCIPLE'],      // chapter tag for the first seconds; omit for none
    wide: false,                           // true only for cinema-bar scenes (the cold open,
                                          // the title, the finale): then keep clear of the top
                                          // and bottom 92 px
    sfx: [{ k: 4, off: -.2, name: 'hit' }], // optional sound cues: k = line index
    draw(lt, d, t) { ... }                 // lt: seconds into the scene; d: its length; t: film time
  });
})();
```

Rules, all of which the exporter depends on:

- `draw` is a **pure function of `lt`**. No `Math.random`, no `Date`, no state kept between
  frames, no `let` outside `draw` that `draw` modifies. Frames are rendered out of order by
  four parallel processes; anything carried over would make the film flicker.
- No asynchronous work, no network, no new canvases. Draw with `ctx` (Canvas 2D), `T3`, `VIZ`.
- Text that a viewer reads is Chinese; small caps English is fine for panel titles and units.
  Keep every sentence on screen short. Labels next to 3D points use `T3.label`.
- The subtitle sits at the bottom centre (y ≈ 916–1008, and it is wide: x ≈ 470–1450) and the
  chapter tag at the top left (x 84–420, y 70–130). Keep those two areas clear.
- A scene with a HUD panel keeps the 3D world to the left of x ≈ 1340: draw the world inside
  `ctx.save(); ctx.translate(-300, 20); ... T3.begin() ... T3.end(); T3.drawLabels(); ctx.restore();`
  and the panel at `x = 1368, w = 478`, from `y = 150` down to about `y = 860`. A scene without
  a panel may use the full width.
- Fade in and out are done for you (the whole scene fades over its first and last 0.45 s).
- **Global names you must not shadow** (the engine uses them everywhere): `W`, `H`, `C`, `SC`,
  `TL`, `NARR`, `RUN`, `CUR`, `T3`, `VIZ`, `IMU`, `text`, `panel`, `kpi`, `tag`, `table`, `num`,
  `pct`, `bg`, `rr`, `DEG`, `ctx`, `gl`. Use `WD`, `D2R`, `TT`, `FL`, `IN` and the like for
  your own.

## Timing: hang everything on the narration

The page inlines `narration.json`, which says when each line is spoken. Inside `draw`, with
`CUR` set for you:

    cue(k)          seconds into the scene at which line k starts being spoken
    cue(k, off)     that plus an offset (negative = before the line)
    seg(k)          [start, end] of the stretch line k is spoken over, up to the next line
    ph(k, lt)       0..1, how far lt is into that stretch
    CUR.lines       the lines themselves: [{ t (absolute), dur, zh, en }]
    CUR.d           the length of the scene

The lines are in `script.json`; read your scene's lines and their order before you draw
anything. Let each thing appear when the sentence that explains it is spoken, not before:

    const aCurve = sstep(cue(3) - .3, cue(3) + .8, lt);      // comes in as line 3 starts
    const tNow = eio(clamp((lt - cue(3)) / (cue(7) - cue(3)))) * T;   // a simulation that plays
                                                                        // from line 3 to line 7

Easings from the head: `sstep(a, b, x)`, `eout(t)`, `eio(t)`, `eexpo(t)`, `win(t, a, b, fi, fo)`,
`clamp(x, a, b)`, `lerp(a, b, t)`.

## What is already computed: `RUN` (from `IMU.buildAll()`)

The core is in SI units and radians. Show degrees (`x / IMU.D2R`, or the global `DEG`) and
put the unit next to the number. `IMU.G = 9.80665`.

**The flight** `RUN.flight` (`FL`): 22 s of a quadrotor flying a banked figure-eight with a
gust at t = 10.5 s, at 400 Hz. `{ T, dt, p: [[x,y,z] ×8800], v, a, j (jerk), R: [9 numbers
×8800] the attitude, w: [[wx,wy,wz]] the body angular rate in rad/s, wd, euler: [[roll,
pitch, yaw]], psi (the heading), thr (the specific force the airframe pulls, ≈9.8 at a
hover), tau, rpm, wind }`. A rotation `R` maps body vectors to the world; **its columns are
the body axes** in world coordinates: x_b = [R[0], R[3], R[6]], y_b = [R[1], R[4], R[7]],
z_b = [R[2], R[5], R[8]]. `IMU.mulv(R, v)` applies it; `IMU.mulvt(R, v)` is its transpose.
The flight starts and ends at a hover at the origin (z = 1.25), peaks at 1.49 m/s, a 12.9°
tilt, 26°/s.

**The sensor** `RUN.imu` (consumer grade) and `RUN.imuT` (tactical): the same flight as a
200 Hz IMU would report it. `{ T, dt = .005, gyro: [[wx,wy,wz]] rad/s in the body frame, acc:
[[fx,fy,fz]] the specific force in m/s² in the body frame (≈ +9.8 on z at a hover), gyroTrue,
accTrue: what a perfect sensor would read, biasG: [[…]] the gyro bias at that instant,
biasA, rawG/rawA: before quantisation, idealG/idealA: without noise, temp, bias0: the
biases at power-on, grade: the part's figures, lsbG, lsbA }`. Consumer: gyro bias 2°/s,
angle random walk 0.02°/√s, 16-bit over ±2000°/s. Tactical: 0.05°/s, 0.003°/√s, 20-bit.

**The bench** `RUN.static`: a sensor tilted by hand for 20 s, shaken from 5 to 9 s, turned
about z throughout. At 200 Hz: `roll, pitch, yaw` (the truth, rad); `gyro: [[…]]`, `acc:
[[…]]` (its readings); and four estimates of roll and pitch: `accRoll/accPitch` (from the
accelerometer alone), `gyroRoll/gyroPitch` (the gyro integrated alone, with its 0.6°/s
bias), `compRoll/compPitch` (a complementary filter), `mahonyRoll/mahonyPitch/mahonyYaw`
(Mahony's filter). The errors `accErr, gyroErr, compErr, mahonyErr` (rad). `vib` (0..1),
`t`. Reference values: while it vibrates the accelerometer is off by 14.3°, the complementary
filter by 0.48°, Mahony by 0.43°; when still, 0.14°, 0.99°, 0.31°. The gyro alone is 16° out
after 20 s. The yaw from Mahony is 2.9° off after 20 s (gravity cannot see it).

**Integration** `RUN.integ` (consumer) and `RUN.integT` (tactical): the strap-down
integration of the IMU alone, from the true starting pose. `{ R, p, v }`, each 4400 long.
Position error after 3 / 10 / 22 s: consumer 0.22 / 19.7 / 192 m; tactical 0.11 / 2.4 / 32 m.
The attitude error grows at the gyro's bias (0.95°/s consumer, 0.087°/s tactical); after 22 s
it is 15.6° against 1.6°, and gravity leaks into the horizontal acceleration at 2.63 against
0.28 m/s².

**The filter** `RUN.eskf` (position fixes at 10 Hz), `eskfSlow` (2 Hz), `eskfFast` (50 Hz),
`eskfAtt` (position at 30 Hz and a visual attitude fix of 0.3° at 30 Hz), `eskfNoUp` (no fix
at all), `eskfT` (tactical). Each: `{ dt, R, p, v, bg, ba (the estimated biases), pErr (the
position error, m, 4400 long), attErr (rad), pStd: [[σx,σy,σz]] what the filter believes,
attStd, z: the position fixes, update: 1 where a fix was taken, pTruth, vTruth, eul, eulTruth,
bgTruth, baTruth }`. Mean position error over 4–22 s: no fix 58.7 m; 2 Hz 0.339 m; 10 Hz
0.199 m; 50 Hz 0.101 m; with the attitude fix 0.107 m. Attitude error at the end: 15.6°
alone, 1.93° with position only, 0.04° with the attitude fix. It finds the gyro bias to 22 %.
`RUN.figures.filter` and `.attitudeAtEnd` hold these.

**Preintegration** `RUN.pre`: `{ s10, s50, s100 }` the IMU folded into a rotation, a velocity
and a position delta over 0.1, 0.5 and 1 s windows (`{ dR (9), dv, dp, JR, Jv, Jp, Ja, Jpa
the sensitivities to the biases, hist: [{ ang, speed, dist }] }`), and `fix`: the 0.5 s
window with the biases off (`base`), re-integrated with the true biases (`exact`), and the
first-order correction without re-integrating (`dvLin`, `dpLin`): good to 4.5 %.

**The rate loop** `RUN.fly`: `{ live, dead (no gyro feedback), noisy, slow (sampled at 50 Hz),
delaySweep: [12 runs, the gyro 0…80 ms late], noiseSweep }`. Each run: `{ dt = 1/400, T = 6,
t, rollCmd (the commanded roll, rad), roll (what it did), w, wMeas (what the gyro reported),
tau, err, rms (rad), hold (the error while the command is held flat: the hunting), peak,
reversals, stable, delay }`. The loop is about 13 rad/s wide. rms error: 2.1° live, 2.1°
noisy, 2.1° at 50 Hz, 178° dead. Error while held: 0.04° with no delay, 0.05° at 20 ms,
0.22° at 35, 0.62° at 40, 4.3° at 50, 18° at 60: it comes apart between 40 and 45 ms.

**Lidar-inertial odometry** `RUN.lidar.slow` (a lap at 0.9 m/s), `.mid` (3.1 m/s), `.fast`
(4.6 m/s). Each: `{ T, world: the room as line segments [[x,y],[x,y]] ×20, path(t), heading(t),
truth: [{ t, pose: [x, y, θ] }] at 200 Hz, sweeps: [{ t, sweep: [[x,y] | null] ×180 in the
sensor frame, sweepT: when each ray was fired, pose: the truth at the start of the sweep }],
est: { still, const, imu, deskew }, figures }`. The robot drives a figure-eight; the lidar
sweeps at 10 Hz, so a sweep takes 100 ms and the robot moves 9 / 31 / 46 cm during one. Each
estimator is a way of guessing where the sweep started: `still` assumes no motion, `const`
a constant velocity, `imu` the IMU's integral, `deskew` the same plus the sweep undistorted
with the gyro. Each has `results: [{ t, guess, pose (what the registration found), residual,
iters, err (m), errTh, guessErr }]` and `traj`. Figures, at 4.6 m/s: mean guess error still
2.14 m, const 0.33, imu 0.30; registrations off by more than 20 cm: still 37 of 39, imu 27,
deskew 24; registration residual 0.155 m without de-skewing, 0.088 with; in the corners the
residual falls from 0.19 to 0.07 m. At 0.9 m/s every way registers every sweep, and the
residual falls from 0.041 to 0.030 m.

`RUN.figures` collects the numbers above: `{ drift: { consumer: [3 s, 10 s, 22 s], tactical },
filter: { none, pos2, pos10, pos50, withAtt }, attitudeAtEnd: { none, pos, withAtt }, fly: {
live, dead, noisy, slow }, lidar: { slow, mid, fast } }`.

## Drawing

**2D** — `text(s, x, y, { font, size, weight, color, alpha, align, ls, glow, blur })`,
`panel(x, y, w, h, { alpha, title })`, `kpi(x, y, label, value, { unit, unitDx, color, size,
gap, align })` (a small label over a big mono number), `tag(x, y, s, { color, align })` (a
pill), `barsH(x, y, w, rows, { rh, lw, rw })` with rows `{ label, v, max, color, note, alpha }`,
`table(x, y, cols, rows, { rh, hs, fs })` with `cols = [{ label, w, align }]` and
`rows = [{ cells: […], color, alpha }]`, `num(v, d)`, `pct(v, d)`, `rr(x, y, w, h, r)`,
`bg(lt, amp, [r, g, b])` (the faint nebula; call it first, with amp ≈ .6–.9). Fonts:
`F_ZH`, `F_EN`, `F_MONO`.

**Plots** — `VIZ.wave(x, y, w, h, series, { T, vmin, vmax, ticks, cursor, alpha, pad })` draws
signals against time. A series is `{ t: array of times, v: array of values, color, lw, to (the
time it is drawn up to), alpha, glow }`. The time axis runs 0…T over the width; give `ticks`
to label the seconds. `VIZ.scope(...)` draws the frame of a plot with a zero line.
`VIZ.needle(x, y, r, angle, { color })` a dial. `VIZ.axisH(x, y, w, max)` a labelled axis for
bars. `VIZ.legend(x, y, [[label, color], …], { alpha, size, gap })`.

**3D** — everything happens between `T3.begin()` and `T3.end()`, then `T3.drawLabels()`.

    T3.orbit(target, dist, yawRad, pitchRad, fovDeg)   camera; z is up, yaw 0 looks from +x
    VIZ.floor({ at, r, pool, alpha, step, far })        the floor: a lit pool under `at` and a grid
    VIZ.frame(R, at, { len, labels, alpha, lw, head })  a body frame: x red, y green, z blue
    VIZ.drone(p, R, size, { alpha, glow, color, body, lift, liftLen, shadow })
    VIZ.vec(p, v, { color, scale, lw, label, dx, dy, align, size, glow })   a vector as an arrow
    VIZ.rotArc(c, axis, from, angle, r, { color, lw, alpha })   the arc a rotation sweeps
    VIZ.path(points, { color, lw, alpha, glow })       a whole path, [[x,y,z] …]
    VIZ.trail(samples, t, { color, lw, alpha, stride, glow })   a path up to time t; samples
                                                     are [[x,y,z,t] …]; stride thins them
    T3.box([x0,y0,z0,x1,y1,z1], { fill:[r,g,b], stroke, lw, alpha })   flat shaded, back faces culled
    T3.voxel([x,y,z], halfSize, { fill:'rgba()' | null, stroke, lw, alpha })           cheap small box
    T3.line([[x,y,z], …], { stroke, lw, alpha, glow })                polyline (one depth for the whole line)
    T3.dots([[x,y,z], …], { stroke, size (metres) | r (px), alpha })  many points in one primitive
    T3.disc(c, r, normal, st) / T3.ring(c, r, normal, { stroke, lw, alpha, seg })
    T3.arrow(a, b, { stroke, lw, alpha, head })
    T3.label('文字', [x,y,z], { dx, dy, align, color, size, font, weight, alpha, tick })   text pinned to a
         point, with a leader line when dx/dy are given; drawn on top by T3.drawLabels()
    T3.proj(p) → [sx, sy, depth]      screen position (inside the translated context)
    T3.mix(a, b, t), T3.unit, T3.add, T3.sub, T3.scl, T3.dot, T3.cross   (also IMU.* for these)

The draw list is sorted far-to-near, so a long line that passes behind a box is drawn either
in front of or behind it as a whole. Where a curve must weave through solid things, draw it
with `noFog: true` in a second `begin()/end()` pass, or split it into short pieces.

**The palette `C` carries meaning.** Use each colour for what it means and nothing else:

    gyro #5ad0e6, gyroHi #c2f3fb   the gyro, rotation, anything the gyro measures
    acc  #ffb454, accHi  #ffe9c2   the accelerometer, specific force
    est  #b48cff, estHi  #e3d6ff   an estimate: a filter's output
    truth #6fe3a0, truthHi #c9f7dc the truth, the simulation's own pose
    bad  #ff5c6c, badHi  #ffc5ca   an error, a drift, a failure
    warn #ffd166                     a warning, an angle between two things
    ink #e9eef5, dim #8595ab         text; faint, line   hairlines
    axis #44546e; the body axes are always x #ff7a6b, y #6fe3a0, z #6fa8ff

## Light

A frame has to be lit like the finished films: **8–52 % of the frame above near-black**
(the gate fails under 8 % and over 56 %; the planner film measured 8, 20, 25, 40 and 52 %
at five points of it). Lines alone never get there. Every 3D scene stands on
`VIZ.floor(...)`, which provides the base; add what the scene is about on top of it
(a lit airframe, a pool under the subject, panels). A panel counts: its fill is lit.

The floor's pool is a gradient whose lit core is 0.55 r across. From a low camera (a pitch
under 30°) the pool fills more of the frame: the cold open, the drift scene and the finale
all use r ≈ 3.6 at a pitch of 26°, and sit at 30–45 %. From a high camera the same r is a
small patch, and a scene needs more of its own light. Check with the gate, not by eye.

Looking straight down (a pitch near 89°): the painter's algorithm sorts by depth, and depth
then changes by under 2 cm per metre across the room, so anything within a few centimetres
of the ground sorts behind the floor's grid whatever its z. Lift the whole scene off the
ground (`Z = .1`, which is under 2 mm on screen) as `90-lio.js` does.

## How to check, and what each tool sees

1. `python frameshot.py <key>` is the gate. It must print `no layout problems` and a `lit`
   range inside 8–56 %. Fix everything it lists. It cannot see curves behind boxes or a label
   sitting on a line. It stops at a frame whose `draw()` throws and says so.
2. `python shots.py --scenes <key> --cues "0+1,1+1,…"` and **look at every sheet**. Fix what
   is wrong there: things overlapping, text unreadable on top of something bright, a label
   colliding with a line, a curve hidden behind a box, something appearing before its
   sentence. If your model cannot read images (the ones that wrote this film could not),
   stand in for the look with numbers: decode the rendered JPEGs, and for every text box
   `whatshot.mjs` lists, measure the luminance behind it (light text over a background above
   150/255 is unreadable, and so is text across an edge); and for each line k render one
   frame just before `cue(k)` and one at `cue(k) + 0.6`, and check that whatever the line
   explains is absent before and present after.
3. `node findcam.mjs preview_<key>.html` if a 3D point lands where you do not want it: it
   prints where a grid of cameras puts the point (edit the point at the top of the file).

If a 3D label goes off the frame, do not nudge the camera by trial and error: decide where
the thing should be on screen, solve for the camera with `findcam.mjs`, and put the numbers
in a comment.

## Performance

A frame has to be drawn in well under 50 ms. Keep the primitives per frame to a few
thousand: `T3.dots` for many points (one primitive), at most ~400 voxels, and `glow` on no
more than two or three lines. Never sample a series inside `draw`: do it once at load. In
`VIZ.wave`, a series of 4400 points is fine (it draws one point per pixel column).

## How to work

1. Read your brief, `script.json` (your scene's lines, in order) and the two worked examples.
2. Write the whole scene file in one go (150–250 lines is normal). Build it, run the gate,
   render the sheets, look at them.
3. Two or three rounds of that are normal. Stop when the gate is clean and every sheet reads
   cleanly.
4. Save the file after every round; an interrupted run must leave a working file behind.
5. When done, reply with: the file written, the gate's last line, the frames you looked at,
   anything you could not make right, and any bug you found in the shared files. No code in
   the reply.
