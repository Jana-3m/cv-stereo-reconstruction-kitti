# Assignment 3 Report
# Part 1: The Same Point in Two Views

## Overview

Part 1 uses the Virtual KITTI 2 left camera at source frames 190 and 212. `project_points`, `fundamental_from_pose` and `triangulate_linear` were implemented in `geometry.py` with NumPy, and all six checks in `check.py geometry` pass. All 20 supplied landmarks were recovered.

## Q1.1 Projection

Each world point is moved into the camera frame, mapped through the intrinsics and divided by its homogeneous scale:

$$X_c = R\,(X_w - C), \qquad \lambda\,\tilde{x} = K X_c, \qquad P = K\,[\,R \mid -RC\,]$$

Points are stored one per row, so the transform is written as (Xw − C) Rᵀ and the intrinsics as Xc Kᵀ. The signed depth Z of the camera frame is returned for every point, including points behind the camera. A point is valid only when its projection is finite and Z > EPS = 10⁻⁹. Invalid pixels stay NaN, and valid pixels are neither rounded nor clipped to the image.

## Q1.2 Epipolar geometry

The fundamental matrix is built from the known relative pose, so no matching or fitting is needed. R rotates camera-1 directions into camera 2, and t is camera 2's centre expressed in camera 1:

$$X_2 = R\,(X_1 - t), \qquad E = R\,[t]_\times, \qquad F = K_2^{-T} E\, K_1^{-1}, \qquad \lVert F \rVert_F = 1$$

[t]× is the 3 × 3 skew-symmetric matrix with [t]× x = t × x. A point x₁ in view 1 gives the line ℓ₂ = F x₁ in view 2, and a true match satisfies x₂ᵀ F x₁ = 0.

Figure 1 shows the result. Each supplied match lies on the line computed from its partner. Every line passes through one point, the epipole: the image of the other camera's centre. The lines meet close to the image centre because the car moves mostly forward along the road.

![Epipolar lines in source frames 190 and 212](results/geometry/epipolar_geometry.png)

*Figure 1: Epipolar lines for 10 supplied matches. Virtual KITTI 2, left camera, source frames 190 (top) and 212 (bottom). Points and lines with the same colour belong together.*

## Q1.3 Linear triangulation

With p₁, p₂ and p₃ the rows of a camera matrix, each image point (u, v) adds two rows to a homogeneous system. Stacking both views gives a 4 × 4 matrix:

$$A = \begin{bmatrix} v_1 p^{(1)}_3 - p^{(1)}_2 \\ p^{(1)}_1 - u_1 p^{(1)}_3 \\ v_2 p^{(2)}_3 - p^{(2)}_2 \\ p^{(2)}_1 - u_2 p^{(2)}_3 \end{bmatrix}, \qquad A\,X_h = 0$$

The solution Xₕ is the last row of Vh from NumPy's SVD of A, which minimises ‖A Xₕ‖ under ‖Xₕ‖ = 1. The point is divided by its last coordinate w only when |w| > 10⁻⁹; otherwise it lies at infinity and stays invalid. A point is kept only if `positive_depth_in_both` confirms it lies in front of both cameras.

Figure 2 shows the 20 recovered landmarks with the rays from both camera centres. Each pair of rays meets at its landmark, which agrees with the sub-picometre 3D error in the results table.

![Triangulated landmarks and viewing rays](results/geometry/triangulation_rays.png)

*Figure 2: Triangulated landmarks (dots) and viewing rays from the camera centres (triangles) at source frames 190 (green) and 212 (orange). Virtual KITTI 2, world frame in metres.*

## Results

All errors are at floating-point round-off level, because the supplied matches are exact projections of the landmarks.

| Metric | Mean | Max |
| --- | --- | --- |
| Projection error (px) | 3.79 × 10⁻¹⁴ | 1.45 × 10⁻¹³ |
| Epipolar error (px) | 4.81 × 10⁻⁶ | 1.02 × 10⁻⁵ |
| Triangulation reprojection error (px) | 1.87 × 10⁻¹³ | 4.23 × 10⁻¹³ |
| 3D error (m) | 1.53 × 10⁻¹³ | — |
| Valid triangulated points | 20 of 20 | — |

*Table 1: Part 1 geometry metrics from geometry_metrics.csv. Virtual KITTI 2, left camera, source frames 190 and 212.*

## Sensitivity to pixel noise

Triangulation error grows roughly linearly with pixel noise, reaching a median of about 1 m per pixel of noise. For the experiment, Gaussian noise with standard deviation σ was added to both image points, and the triangulation was repeated over 20 draws for each σ. All 400 points per level stayed valid.

The 90th percentile is about four times the median, so some landmarks are much more sensitive than others. These are points whose two viewing rays meet at a narrow angle, where a small image shift moves the intersection far along the ray.

![3D error against pixel noise](results/geometry/triangulation_noise.png)

*Figure 3: Median and 90th-percentile 3D error against added pixel noise (σ = 0, 0.25, 0.5, 1 and 2 px). Virtual KITTI 2, source frames 190 and 212; 20 noise draws per level.*

# Part 3: Put the Points in One World
## Q3.1: From Disparity to a Local Cloud
Converting pixels into a depth map requires the camera intrinsics matrix (K). First, disparities with valid values are masked to obtain the corresponding pixel coordinates (u) and (v). Because disparity is measured horizontally, the horizontal focal length (f_x) is used in the depth calculation. The coordinates are then shifted relative to the principal point ((c_x) and (c_y)) and converted into  coordinates using the similarity equations.
## Q 3.2: From a Local Cloud to the Map
Camera intrinsics are first used to transform image pixels into camera coordinates. Camera extrinsics then convert these coordinates into the absolute world coordinate system. This transformation enables multiple views to be stacked, producing a denser point cloud or extending the field of view.
## Results:
- Local Point Cloud (Camera Coordinates):
![first-pair](results/vkitti/local_cloud.png)
- Accumulated Point Cloud (World Coordinates):
![accumulated-pcl](results/vkitti/map.png) 
![accumulated-pcl-viewer](results/report/map_view_v.png)

# Part 4: Try the Real Clip
This section tests the real (non-synthetic) dataset
- Disparity Panel
![disparity-panel](results/kitti/diagnostics_000000.png)
- Map View
![map-view](results/kitti/map.png)
![viewer](results/report/map_view.png)

# Bonus: Match Through a Brightness Change
This section aims to make disparity estimation robust to brightness changes between the stereo images. Zero-normalized cross-correlation (ZNCC) compares the normalized patterns within corresponding image patches and is therefore insensitive to affine variations in brightness, unlike sum-of-squared differences (SSD). Initially it computes the pixel variance within the left and right patches, measures the similarity, covariance between the patches, then normalizes this similarity to produce a correlation score close to 1 for matching patches. 
## Results
1. Brightness Comparison Panel
    
    - ![brightness-comparison-a](results/bonus/brightness_comparison_000190.png)
    - ![brightness-comparison-b](results/bonus/brightness_comparison_000214.png)

2. Brightness Comparison Table

| condition | method | mae_px | coverage_percent | bad2_all_percent |
|---|---|---|---|---|
| original|ssd|1.5066042198948422|88.86100619717593|19.055838274726604 |
| original|zncc|1.1088291913466002|92.06086352837771|13.957339481679162 |
| darker|ssd|23.08777542054101|23.72824141598782|92.60224066442898 |
| darker|zncc|1.1088291913466002|92.06086352837771|13.957339481679162 |
| brighter|ssd|24.957352559960587|20.47997859968027|92.1895202124746 |
| brighter|zncc|1.1088291913466002|92.06086352837771|13.957339481679162 |
