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

# Part 2: Find the Match Along a Row

## Overview

Part 2 estimates dense integer disparities on rectified stereo pairs and filters unreliable matches with a left-right consistency check. `block_match_ssd` and `left_right_consistent` were implemented in `stereo.py` using NumPy and the supplied helpers, and all four checks in `check.py stereo` pass. The window experiment evaluates 5 × 5, 9 × 9, and 15 × 15 windows on Virtual KITTI 2 source frames 190 and 214.

## Q2.1 Block matching with SSD

Because the stereo pairs are rectified, corresponding points lie on the same image row with horizontal disparity $d = u_L - u_R$. For each candidate disparity $d \in [d_{\min}, d_{\max}]$, the cost over a square window $\mathcal{W}$ is the sum of squared intensity differences:

$$C(u, v, d) = \sum_{(i, j) \in \mathcal{W}} \bigl[I_L(u + i, v + j) - I_R(u + i - d, v + j)\bigr]^2$$

The supplied loop streams one aligned candidate image and its full-window support mask at a time. Squared differences are aggregated with `box_sum`, and a pixel's best disparity is updated only where the window has full support and `cost < best_cost`. Visiting disparities in ascending order with strict inequality ensures ties keep the smallest disparity. Right-reference matching uses the same routine with the left image aligned at $u + d$, storing nonnegative disparity magnitudes in both directions. Pixels with no fully supported candidate remain `NaN`, while zero disparity is kept as a valid match.

## Q2.2 Left-right consistency

To enforce the uniqueness constraint, disparity maps $d_L$ and $d_R$ are computed independently from the left and right images. For each valid, finite, nonnegative left disparity $d_L(u_L, v)$, the predicted right column $u_R = u_L - d_L(u_L, v)$ is looked up via `sample_disparity_rows`, and the pixel is retained if the sampled right match is also valid, finite, nonnegative, in bounds, and satisfies:

$$\lvert d_L(u_L, v) - d_R(u_R, v) \rvert \le \tau$$

The function returns a Boolean mask in the left image without modifying the input maps. All experiments use $\tau = 1$ pixel.

## Stereo experiment results

Increasing the window size suppresses matching noise in low-texture regions (such as the road and building facades) at the cost of blurring depth discontinuities and losing thin structures. On source frame 190 (Figure 4), the 5 × 5 window produces speckled outliers across the building and road, whereas 9 × 9 and 15 × 15 yield much cleaner disparity maps. Although 15 × 15 edges out 9 × 9 on frame 190 alone (18.4% vs. 19.0% unfiltered Bad-2), 9 × 9 performs substantially better on frame 214 (12.1% vs. 13.8%) and therefore achieves the lowest pooled unfiltered Bad-2 across both selection pairs.

![Three-window SSD disparity comparison on source frame 190](results/experiments/window_comparison_000190.png)

*Figure 4: Raw SSD disparity maps for 5 × 5, 9 × 9, and 15 × 15 windows. Virtual KITTI 2, left camera, source frame 190. Per-frame MAE and unfiltered Bad-2 are shown above each panel.*

Applying the left-right consistency check (Figure 5) rejects pixels that are occluded in the right view—most visibly along the left image border and beside foreground edges—as well as ambiguous mismatches on the road and foliage. Removing these gross errors nearly halves the MAE of the retained estimates (from 2.84 px to 1.51 px for 9 × 9), while lowering coverage from 100.00% to 88.86%. Because Bad-2 counts missing pixels as bad, filtered Bad-2 rises slightly even though the remaining points are far cleaner for 3D reconstruction.

![Raw SSD versus left-right consistency filtered disparity on source frame 190](results/experiments/consistency_comparison_000190.png)

*Figure 5: Disparity before (left) and after (right) left-right consistency filtering (τ = 1 px). Virtual KITTI 2, source frame 190, selected window 9 × 9. Dark pixels are invalid or rejected.*

| Window | State | MAE (px) | Coverage (%) | Bad-2 incl. missing (%) |
| --- | --- | --- | --- | --- |
| 5 × 5 | raw | 4.02 | 100.00 | 20.94 |
| 5 × 5 | filtered | 1.91 | 82.50 | 26.44 |
| 9 × 9 | raw | 2.84 | 100.00 | 15.58 |
| 9 × 9 | filtered | 1.51 | 88.86 | 19.06 |
| 15 × 15 | raw | 2.34 | 100.00 | 16.13 |
| 15 × 15 | filtered | 1.47 | 92.47 | 18.30 |

*Table 2: Pooled stereo experiment metrics from window_summary.csv across Virtual KITTI 2 source frames 190 and 214 (`raw` before and `filtered` after left-right consistency, τ = 1 px). Selected window from window_metrics.json: `chosen_window = 9` (9 × 9), chosen by lowest pooled unfiltered Bad-2 (15.58%).*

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
