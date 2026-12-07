# How Visual Odometry Works

Visual Odometry (VO) estimates where a camera is moving by looking at changes between images. It's like tracking your movement by watching how the world changes around you.

## Basic Idea

1. **Take two pictures** from slightly different positions
2. **Find matching features** (corners, edges) in both images  
3. **Calculate how the camera moved** between the two positions
4. **Repeat** for each new image to build a path

## Step-by-Step Process

### 1. Feature Detection
Find interesting points in the image that are easy to track:

**FAST Method** (Traditional):
- Looks for corners by comparing pixel brightness
- Very fast but basic
- Good enough for most cases

**LightGlue Method** (AI-based):
- Uses neural networks to find better features
- Slower but more accurate in challenging conditions
- Better in difficult conditions (low light, repetitive patterns)

### 2. Feature Matching
Connect the same real-world point across different images:

```
Image 1: Feature at (100, 200)
Image 2: Same feature at (105, 205) 
→ Camera moved right and down
```

**Optical Flow Tracking**:
- Follows features from one image to the next
- Assumes features don't change much between frames
- Works well when camera moves slowly

### 3. Motion Calculation
Use the matched features to figure out camera movement:

**Essential Matrix**: Mathematical way to describe camera motion
**RANSAC**: Method to ignore bad feature matches and keep good ones

The math finds:
- **Rotation**: How much the camera turned
- **Direction**: Which way the camera moved (but not how far)


# How Visual Odometry Works

Visual Odometry (VO) estimates where a camera is moving by looking at changes between images. It's like tracking your movement by watching how the world changes around you.

## Visual Pipeline

```
Frame N-1              Frame N               Motion Estimation
┌─────────────┐       ┌─────────────┐       ┌─────────────────┐
│ ●     ●   ● │       │  ●     ●  ● │       │                 │
│   ●       ● │  -->  │    ●     ●  │  -->  │ Essential Matrix│
│     ●   ●   │       │      ● ●    │       │    + RANSAC     │
│ ●   ●     ● │       │  ●   ●   ●  │       │                 │
└─────────────┘       └─────────────┘       └─────────────────┘
FAST or Lightglue       Optitcalflow          Calculate movement
```
Optical flow computes feature tracking until there are not enough features in the image, at which point it re-performs the feature detection step. 
It is worth mentioning that the remaining features from optical flow are transferred to the new feature detection to ensure spatial consistency between detections.

### 4. Scale Problem
**The Big Issue**: Single cameras can't tell distance!

A small nearby object looks identical to a large distant object. So we can't tell if we moved 1 meter or 10 meters.

**What this system does**:
- **Stereo (default, `kitti_stereo_vo.launch.py`)**: a second camera at a known distance (the
  baseline, 0.537 m on KITTI) gives the depth of each feature, Z = fx · baseline / disparity.
  Motion is then estimated in metres, with no ground truth.
- **Monocular (`kitti_visual_odom_fast/lightglue.launch.py`)**: the step length is taken from
  ground truth. Useful only for testing the front-end.

Other options not implemented: an IMU (visual-inertial odometry) or known landmarks.

## Stereo Pipeline

```
left(k-1) ──KLT──► left(k)            temporal tracking, forward-backward checked
    │                 │
 depth(k-1)        right(k)           stereo matching: KLT left → right on the same row
    │                 │
    └── PnP RANSAC ───┘               3D points of k-1 ↔ pixels of k → metric motion
              │
     GTSAM fixed-lag smoother         stereo factors on landmarks + weak motion factor,
     (last 10 frames)                 older frames are marginalized
```

1. **Temporal tracking**: features of the previous left image are tracked into the current one
   with KLT. A feature is kept only if tracking it back lands within 1 px of where it started.
2. **Stereo matching**: every feature is tracked from the left to the right image. KITTI images
   are rectified, so a match must be on the same row (±1.5 px), with a disparity of 1–250 px
   and a right → left check. Depth is fx · baseline / disparity, up to 80 m.
3. **Motion**: the 3D points of the previous frame and their pixels in the current frame give
   the camera motion with PnP + RANSAC, refined with Levenberg-Marquardt. Outliers are dropped
   from tracking. If PnP fails, the previous motion is reused (constant velocity).
4. **Bundle adjustment**: GTSAM's `IncrementalFixedLagSmoother` keeps the last
   `smoother_lag_frames` poses and the landmarks they see. Each stereo observation is a
   `GenericStereoFactor` (uL, uR, v with 1 px noise and a Huber kernel). A landmark is only
   added once its feature has been matched in stereo in two frames. At most
   `max_stereo_factors` observations are added per frame, oldest tracks first.

Settings are in [config/kitti.yaml](../config/kitti.yaml): `stereo_baseline`, `stereo_max_depth`,
`smoother_lag_frames`, `pnp_min_inliers`, `max_stereo_factors`.


## Two Methods in This System

### Method 1: FAST + Optical Flow
1. **FAST** detects corner features quickly
2. **Optical Flow** tracks them to the next frame
3. When tracking fails, detect new FAST features
4. **Best for**: Visual Odometry, limited processing power

### Method 2: LightGlue + Optical Flow  
1. **LightGlue** finds better feature matches between frames in challenging conditions
2. **Optical Flow** tracks features between LightGlue updates
3. Re-run LightGlue when tracking degrades
4. **Best for**: Loop closure

So far, FAST has proven to be more effective, robust, and efficient. However, challenging conditions (low light, rain, fog, repetitive textures) might prove otherwise. That’s why it’s good to have it and be able to switch between methods