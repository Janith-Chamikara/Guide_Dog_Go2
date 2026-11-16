# The maths and algorithms in the LiDAR tracker

Status on 2026-10-21. Each section gives the problem, the method with its equations, the values we use, and where it is in the code. Sections marked **planned** are not built yet. For the plain-language story see [OVERVIEW.md](OVERVIEW.md); for parameters and measurements, [README.md](README.md).

Notation: positions in metres, angles in radians unless written in degrees, $t$ is time in seconds. A transform $T_{a\leftarrow b}$ takes a point from frame $b$ to frame $a$.

## Contents

| # | Step | Methods | Status |
|---|---|---|---|
| 1 | [Clean up and deskew](#1-clean-up-and-deskew) | Range and box filters, per-point pose interpolation, voxel-grid hashing | Built |
| 2 | [Map match](#2-map-match) | Distance-field scoring, coarse-to-fine grid search with a prior, carried start pose | Built |
| 3 | [Foreground mask](#3-foreground-mask) | Occupancy-grid inflation (disc brush), planar transform | Built |
| 4 | [Clusters](#4-clusters) | Grid-hash flood fill (Euclidean clustering), 2D PCA | Built |
| 5 | [Shape filter](#5-shape-filter) | Footprint rules, ray-elevation geometry with the robot's tilt | Built |
| 6 | [Tracking](#6-tracking) | Kalman filter (damped constant velocity), Mahalanobis gating, Hungarian assignment, track logic, voting, still mode | Built |
| 7 | [Splitting merged clusters](#7-splitting-merged-clusters) | Track-guided point assignment | Built (2026-10-22) |
| 8 | [Later](#8-later-planned) | Re-identification, learned background, point-displacement voting, two-model filter (IMM), camera bearing match | Planned |

## 1. Clean up and deskew

`src/cloud_preprocessor.cpp`

**Filters.** A point $p$ in the sensor frame is kept if it is valid (finite, not $(0,0,0)$), its horizontal range $\sqrt{p_x^2+p_y^2}$ is in $[0.4, 10]$ m, it is outside the robot's body box in `base_link`, and its height in `odom` is in $[0.2, 2.1]$ m.

**Deskewing.** One scan takes $D \approx 0.1$ s, and every point carries its own time $t_j$. The cloud's stamp $t_0$ is the first point's time. We look up the robot pose $T_{odom\leftarrow base}$ at $n+1$ evenly spaced times

$$
t_i = t_0 + i\,\Delta,\qquad n = \left\lceil D / 0.01 \right\rceil,\qquad \Delta = D/n
$$

and move each point with the pose nearest its own time:

$$
i_j = \operatorname{round}\!\left(\frac{t_j - t_0}{\Delta}\right),\qquad
p^{odom}_j = T_{odom\leftarrow base}(t_{i_j})\; T_{base\leftarrow sensor}\; p_j
$$

The time error is at most $\Delta/2 \approx 5$ ms (0.26° at 0.9 rad/s).

**Voxel grid.** Points are binned into 0.1 m cubes with a hashed key ($\lfloor x/0.1 \rfloor$ etc., 21 bits per axis), and each cube becomes the average of its points. This cuts ~64,000 points to ~3,000 and merges the XT16's dual returns.

## 2. Map match

`src/map_matcher.cpp`, `matchMap()` in `src/lidar_tracker.cpp`

**Problem.** AMCL's pose is typically 0.1-0.3 m and 1-3° off, sometimes up to 0.47 m and 7° while walking. The mask needs better than its 0.2 m margin.

**Planar transform.** AMCL's `map → odom` also undoes the robot's height and tilt, so only its planar part (x, y, yaw) is used:

$$
T^{2D}_{map\leftarrow odom} = \operatorname{planar}\!\left(T_{map\leftarrow odom}\,T_{odom\leftarrow base}\right)\;\operatorname{planar}\!\left(T_{odom\leftarrow base}\right)^{-1}
$$

**Score field.** Built once from the map. For every cell, with $d$ its distance to the nearest occupied cell and $d_{max} = 0.2$ m:

$$
s(d) = \operatorname{round}\!\left(100\,\max\!\left(0,\; 1 - \frac{d}{d_{max}}\right)\right)
$$

A point is a **hit** when $s \ge 50$, i.e. $d \le 0.1$ m. The field is built by stamping a disc of these values around every occupied cell (taking the maximum).

**Search.** Take the voxels 0.5-1.0 m high (the slice the map was built from; ~700 per scan), place them in `map` with the start pose, and try corrections $(\Delta x, \Delta y, \Delta\theta)$, turning about the robot's position $c$:

$$
p' = c + R(\Delta\theta)\,(p - c) + (\Delta x, \Delta y)
$$

maximizing the mean score minus a small pull towards the start pose:

$$
J = \frac{1}{100\,N}\sum_{k=1}^{N} s\!\left(p'_k\right)
\;-\; 0.02\left[\left(\frac{\Delta x}{0.4}\right)^2 + \left(\frac{\Delta y}{0.4}\right)^2 + \left(\frac{\Delta\theta}{5^\circ}\right)^2\right]
$$

The pull only matters where the walls do not pin the pose down (a plain corridor). The search is **coarse to fine**:

- coarse: $\Delta\theta$ in $[-5°, 5°]$ in steps of 1°, $\Delta x, \Delta y$ in $[-0.4, 0.4]$ m in steps of 0.1 m: $11 \times 9 \times 9 = 891$ poses;
- fine, around the best: $\pm 0.5°$ in 0.25° steps, $\pm 0.05$ m in 0.05 m steps: $5 \times 3 \times 3 = 45$ poses.

This is a correlative scan matcher (Olson 2009; Cartographer's real-time matcher has the same pull term), on a likelihood-field style score (Thrun, Burgard, Fox, *Probabilistic Robotics*, ch. 6).

**Gate.** The pose is trusted only with at least 50 points, at least 30 % hits, and the best pose not on the window's edge.

**Start pose.** The last good corrected `map → odom` if it is at most 2 s old and within 1 m and 10° of AMCL's; otherwise AMCL's. Odometry is continuous, so the last match stays right to a few cm however far AMCL lags.

## 3. Foreground mask

`src/map_mask.cpp`

A map cell is **foreground-eligible** when it is known free ($0 \le$ value $< 65$) and at least $r = 0.2$ m from every occupied cell. Built once by stamping a disc of radius $r$ around every occupied cell. A voxel is foreground when $T^{2D}_{map\leftarrow odom}\,(x, y)$ (corrected by step 2) falls on an eligible cell.

## 4. Clusters

`src/clusterer.cpp`

**Euclidean clustering in 2D.** Two voxels are connected when their horizontal distance is at most $\varepsilon = 0.25$ m (height ignored); a cluster is a connected group of at least 4 voxels.

**Grid hash instead of a k-d tree.** Voxels are bucketed into cells of size $\varepsilon$ (sorted by cell key), so the neighbours of a voxel are in the $3 \times 3$ cells around it. A flood fill from each unvisited voxel collects its cluster. Well under 1 ms for a few thousand voxels, without PCL.

**Shape by 2D PCA.** For a cluster's points with mean $(\bar x, \bar y)$ and sums $S_{xx} = \sum (x-\bar x)^2$, $S_{yy}$, $S_{xy}$, the main axis is

$$
\phi = \tfrac{1}{2}\operatorname{atan2}\!\left(2 S_{xy},\; S_{xx} - S_{yy}\right)
$$

**length** is the extent along $\phi$, **width** across it (between voxel centres, so up to a voxel short), and $z_{min}, z_{max}$ the height range.

## 5. Shape filter

`src/shape_filter.cpp`

A cluster is a **candidate** (person-shaped; only the camera can say it is a person, 8.5) if, in this order:

| Check | Rule |
|---|---|
| Not too large | length $\le 1.0$ m and width $\le 0.8$ m |
| Not too thin | length $\ge 0.15$ m |
| Stands on the floor | $z_{min} \le 0.8$ m |
| Tall enough | $z_{max} \ge \min(1.2\text{ m},\; h_{ring})$ |

**Ring height.** The LiDAR cannot see above its top ring (15° up in the sensor frame; we use $e = 12°$ for a margin). For a cluster at horizontal range $\rho$ and bearing $b$ (in the sensor frame), the ring's direction is turned into `odom` with the LiDAR's rotation $R$, so the robot's pitch and roll count:

$$
\mathbf{u} = R \begin{pmatrix} \cos e \cos b \\ \cos e \sin b \\ \sin e \end{pmatrix},\qquad
h_{ring} = z_{sensor} + \rho\,\frac{u_z}{\sqrt{u_x^2 + u_y^2}}
$$

Example: level robot, LiDAR 0.42 m up, 2 m away: $h_{ring} = 0.42 + 2\tan 12° \approx 0.85$ m. A cluster's $z_{max}$ is only its real top when $z_{max} < h_{ring}$; the tracker uses that (step 6).

## 6. Tracking

`src/tracker.cpp`

### 6.1 Motion model: damped constant velocity (Kalman filter)

Each track has, per axis independently ($x$ and $y$), a state $\mathbf{s} = (p, v)$ and a $2 \times 2$ covariance $P$. Prediction over $\Delta t$:

$$
\mathbf{s} \leftarrow F\,\mathbf{s},\qquad P \leftarrow F P F^\top + Q,\qquad
F = \begin{pmatrix} 1 & \Delta t \\ 0 & a \end{pmatrix},\qquad
Q = q \begin{pmatrix} \Delta t^3/3 & \Delta t^2/2 \\ \Delta t^2/2 & \Delta t \end{pmatrix}
$$

- $a = e^{-\Delta t/\tau}$ with $\tau = 1.5$ s: the velocity fades towards zero, so a track that is not seen slows down instead of running off (like an Ornstein-Uhlenbeck velocity model, a common choice for pedestrians).
- $q = \sigma_a^2$, the white-noise acceleration: $\sigma_a = 1.5$ m/s² (how quickly people change velocity), or 0.05 m/s² in still mode (6.6).

**Update** with a cluster centre $z$, measurement noise $r = \sigma_z^2$ ($\sigma_z = 0.12$ m; 0.06 m in still mode):

$$
S = P_{pp} + r,\qquad K = \frac{1}{S}\begin{pmatrix} P_{pp} \\ P_{pv} \end{pmatrix},\qquad
\mathbf{s} \leftarrow \mathbf{s} + K\,(z - p),\qquad P \leftarrow (I - K H) P
$$

with $H = (1\;\; 0)$. Then the speed is capped: if $\lVert \mathbf{v} \rVert > 2$ m/s, it is scaled down to 2 m/s. A new track starts at the cluster with $v = 0$, $P_{pp} = r$, $P_{vv} = (1\text{ m/s})^2$.

Why x and y independently: with this model and the same noise in both axes, the covariance between them stays zero, so two $2 \times 2$ filters are exact and simpler than one $4 \times 4$.

### 6.2 Pairing score (our feature vector)

For track $k$ (predicted to the scan's time) and cluster $c$:

$$
d^2_{kc} = \frac{(x_c - \hat x_k)^2}{P^{x}_{pp,k} + r_k} + \frac{(y_c - \hat y_k)^2}{P^{y}_{pp,k} + r_k}
$$

is the **squared Mahalanobis distance** of the position: the distance in units of how unsure the track is. The full score adds weak shape terms, each divided by how much that feature normally varies:

$$
C_{kc} = d^2_{kc}
+ \left(\frac{\ell_c - \bar\ell_k}{0.20}\right)^2
+ \left(\frac{w_c - \bar w_k}{0.15}\right)^2
+ \left[\text{both tops seen}\right]\left(\frac{z_{max,c} - \bar h_k}{0.25}\right)^2
$$

$\bar\ell_k, \bar w_k, \bar h_k$ are the track's averages (exponential, $\alpha = 0.2$ per detection; the top only from detections with $z_{max} < h_{ring}$). The 0.20 / 0.15 m scales come from how much a walking person's footprint varied (median 0.63 x 0.39 m, 90 % up to 0.75 x 0.58 m).

**Gate.** A pair is ruled out when $d^2_{kc} > 9.21$, the 99 % point of a $\chi^2$ distribution with 2 degrees of freedom (a real match falls outside only 1 % of the time), or when the centres are more than 1.5 m apart.

**Compared with LV-DOT** (`dynamicDetector.cpp` at commit 449bf2c): its feature vector is position relative to the robot, size and point-cloud centre, multiplied by weights $(3, 3, 0.1, 0.5, 0.5, 0.05, 0, 0, 0)$, and compared by **cosine similarity**. Cosine measures the angle between vectors, not the distance, so the same 0.3 m error counts about 25x more at 1 m than at 5 m ($1-\cos 0.3 \approx 0.045$ against $1-\cos 0.06 \approx 0.0018$); dividing by the expected variation, as above, avoids that.

### 6.3 One-to-one assignment (Hungarian algorithm)

Find the pairs with the lowest total score, each track and each cluster used at most once, any track allowed to stay unpaired:

$$
\min \sum_{(k,c)\,\in\,\text{pairs}} C_{kc}
$$

Solved as a square assignment problem with the Hungarian algorithm (the $O(n^3)$ version with potentials): rows are tracks; columns are the clusters plus one "unpaired" column per track with cost $10^4$; ruled-out pairs cost $10^9$. Since every real pair costs less than $10^4$, it first pairs as many tracks as possible, then takes the lowest total. Under 0.1 ms for ~20 tracks.

Example where "best pair first" fails: costs A-1 = 1.0, A-2 = 2.0, B-1 = 1.5, B-2 = 8.0. Best first takes A-1, leaving B-2: total 9.0. The optimum is A-2 + B-1 = 3.5.

### 6.4 Track life

Each track keeps the last scans as bits (1 = detected):

- **tentative → confirmed** when detected in at least 3 of the last 5 scans;
- a tentative track is deleted after 3 misses in a row;
- a confirmed track **coasts** (prediction only) when missed, and is deleted when unseen for more than 1 s (3 s in still mode).

### 6.5 Candidate vote and moving

**Candidate track.** Over the last $n \le 20$ detections, with $m$ of them labelled candidate:

$$
\text{candidate} \iff n \ge 5 \;\text{and}\; m \ge 0.6\,n
$$

**Moving.** $\lVert \mathbf{v} \rVert > 0.3$ m/s continuously for at least 1 s, **or** the track moved at least 0.5 m within the last 2 s:

$$
\lVert \mathbf{p}(t) - \mathbf{p}(t - 2\,\text{s}) \rVert \ge 0.5\ \text{m}
$$

### 6.6 Still mode

A track that is **not** a candidate track and has had $\lVert \mathbf{v} \rVert < 0.2$ m/s for at least 2 s switches to still mode: $\sigma_a = 0.05$ m/s², $\sigma_z = 0.06$ m (the jitter measured on static objects' tracks: 0.03-0.07 m), coasting up to 3 s. Its covariance shrinks, so its gate $\sqrt{9.21 \cdot S}$ shrinks to about 0.2 m, and a person walking past cannot drag it off. Candidate tracks never switch, so a person who stood still can walk off with their track.

This is a simplified form of a two-model tracker (6.10 below): the label decides the model instead of the filter estimating which one fits.

## 7. Splitting merged clusters

`src/cluster_splitter.cpp`, run after clustering (step 4) and before labelling (step 5) and pairing (step 6), with the tracks already predicted to the scan.

**Problem.** Clustering joins anything closer than 0.25 m: two people side by side, or a person passing furniture, become one cluster. Its centre is wrong for both, its label is "too large", and only one track can take it. In a test scene with two people side by side for ~1.3 s per pass, that gave 11-13 IDs per person in 40 s.

**Reach and claims.** For each confirmed or coasting track $k$, with average length $\bar\ell_k$ and position covariance $P_k$:

$$
R_k = \tfrac12 \bar\ell_k + 0.15 + \sqrt{\max\left(P^{x}_{pp,k}, P^{y}_{pp,k}\right)}
$$

Track $k$ **claims** cluster $c$ when at least 3 of the cluster's points lie within $R_k$ of the track's predicted position $\hat{\mathbf{p}}_k$.

**When to cut.** Among the claiming tracks, any closer than 0.3 m to a stronger one (more points claimed) is dropped: two tracks on one object. The cluster is cut when

- at least two claiming tracks remain;
- the cluster is longer than each of them: $\ell_c > \max_k \bar\ell_k + 0.15$. Here the spread does the detecting: PCA length carries the same information as a per-axis standard deviation ($\sigma \approx \ell/\sqrt{12}$ for evenly spread points);
- it is within 6 m of the LiDAR;
- at least one claiming track is a candidate track, moving, or labelled candidate in most of its detections so far.

The last two conditions came from the bags. Without them, long furniture carrying several tracks along it was cut up to 4 times per scan; each piece kept its track alive, and some pieces were person-sized, so false candidate tracks increased. A candidate or a moving track is the reason to cut; furniture alone is one object.

**Cut.** Each point $q$ goes to the claiming track nearest to it in units of that track's reach:

$$
k^*(q) = \arg\min_{k} \frac{\lVert q - \hat{\mathbf{p}}_k \rVert}{R_k}
$$

A track in still mode only takes points with $\lVert q - \hat{\mathbf{p}}_k \rVert \le R_k$, so a chair keeps its own footprint and the rest goes to the person. Points further than $1.5\,R_k$ from every claiming track form a part of their own (an object nobody tracked yet). Each part with at least 4 voxels becomes a cluster: centroid, PCA shape and height range recomputed (step 4), then labelled (step 5) and paired (step 6) as usual.

**Result.** Two people side by side: 1 ID each, 99 % (was 11-13 IDs each). Bag `walk_around`: the walker kept 1 ID for 59 s (was 2). Other scenes and bags unchanged.

LV-DOT splits clusters the same way with camera evidence: when several YOLO person boxes fall on one LiDAR cluster, it projects each point into the image and gives it to the nearest box (`dynamicDetector.cpp`, around lines 1530-1680). We use the tracks instead, because they cover 360°.

## 8. Later (planned)

### 8.1 Re-identification after longer occlusion

A person hidden for 3-5 s (bag `hide`) gets a new ID. When a new track starts, compare it with candidate tracks that ended within the last few seconds: reachable ($\lVert \mathbf{p}_{new} - \mathbf{p}_{end} \rVert \le v_{max}\,\Delta t + 0.5$ m) and similar top height ($|\bar h_{new} - \bar h_{old}| \le 0.15$ m). The best match within the gate inherits the old ID. Needed for GUIDE's follow check.

### 8.2 Learned background layer

Far furniture becomes candidate tracks (bag `empty`). From an empty walk-through, count for each map cell how often it was foreground, $f_i$, out of the scans in which it was in view, $o_i$. Cells with $f_i / o_i$ above a threshold become background, saved next to the map. Equivalent in log-odds form, as in occupancy mapping. Plus a "not a person" list in map coordinates for clusters the camera rejected.

### 8.3 Point-displacement voting (LV-DOT)

If the per-track "moving" flag proves unreliable within 6 m (so far it did not), add LV-DOT's check: for each point of the cluster now, find the nearest point in the same track's cluster $K = 5$ scans ago; it votes "moving" when $\lVert \Delta q \rVert / (K\,\Delta t) > 0.2$ m/s in the direction of the track's motion; the track is moving when at least 80 % vote so. A static object whose visible side changes moves its centre, but not its points.

### 8.4 Two-model filter (IMM)

The principled form of still mode: an Interacting Multiple Model filter runs a "standing" and a "moving" Kalman filter per track and mixes them by how well each explains the detections. Worth it only if still mode's label-based switch turns out too blunt.

### 8.5 Matching the camera to tracks

From the perception contract (RealSense 1280 x 720, $f_x = 912$): a detection's horizontal offset $o \in [-1, 1]$ (positive = right) has the bearing

$$
\theta_{cam} = -\arctan(0.70\,o)
$$

(positive = left, as the tracks). A camera detection of a person confirms the candidate track whose bearing from the robot is within $\pm 10°$ (`plan.new.md`, ORIENT state): only then is the track a person. The LiDAR's shape and motion checks alone never make it one.

## References

- Z. Xu et al., *LV-DOT: LiDAR-visual dynamic obstacle detection and tracking for autonomous robot navigation*, 2025, <https://github.com/Zhefan-Xu/LV-DOT> (MIT): feature association, Kalman tracking, point-displacement voting, camera-based cluster splitting. Our code is written new, not ported.
- E. Olson, *Real-Time Correlative Scan Matching*, ICRA 2009: the grid search in step 2.
- W. Hess et al., *Real-Time Loop Closure in 2D LIDAR SLAM* (Cartographer), ICRA 2016: correlative matcher with a pull towards the initial pose.
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, 2005: likelihood-field sensor model (ch. 6), Kalman filter.
- H. W. Kuhn, *The Hungarian Method for the Assignment Problem*, 1955.
- Y. Bar-Shalom et al., *Estimation with Applications to Tracking and Navigation*, 2001: gating, data association, IMM.
