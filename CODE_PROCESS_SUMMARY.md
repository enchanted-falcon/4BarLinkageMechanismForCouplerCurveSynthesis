# Code Process Summary — ME252

## Table of Contents

1. [Data Structures](#data-structures)
2. [Kinematics Engine](#kinematics-engine)
3. [Objective Function](#objective-function)
4. [Optimization Pipeline](#optimization-pipeline)
5. [Synthesis Workflow](#synthesis-workflow)
6. [Interactive GUI](#interactive-gui)
7. [Execution Flow](#execution-flow)

\---

## Data Structures

### Pt (Point Record)

```
Pt(double x, double y)
  - distTo(Pt): Euclidean distance
  - dist2To(Pt): Squared distance (faster)
```

Immutable 2D point used for precision targets and curve points.

### Pose (Mechanism Configuration)

```
Pose {
  Pt A, B, P          // Joint positions: crank endpoint, coupler endpoint, coupler point
  double phi, psi     // Link angles: coupler and follower
  boolean ok          // Validity flag
}
```

Represents the complete kinematic state at one crank angle.

### Mech (Four-Bar Mechanism)

```
Mech {
  double g, a, b, c   // Link lengths: ground, crank, coupler, follower
  double ux, uy       // Coupler point offset in local frame
  double x0, y0       // Ground pivot position in world frame
  double gamma        // Ground frame orientation
  double\[] theta      // Crank angles at each precision point
}
```

Complete mechanism definition. Methods:

* `copy()`: Deep copy
* `toVec()`: Convert to 9+n parameter vector
* `fromVec()`: Reconstruct from vector

### SynthResult (Solution Container)

```
SynthResult {
  Mech mech           // Optimized mechanism
  double rmse, maxErr // Fitting errors
  List<Pt> curve      // Sampled coupler curve
  List<Pt> fitted     // Fitted positions at precision points
  int pairI, pairJ    // Which point pair drove this mechanism
  String label        // Display label
}
```

### PermCandidate (Permutation Tracking)

```
PermCandidate {
  int\[] perm          // Point permutation
  SynthResult result  // Solution for this permutation
  double err          // Fitting error
}
```

Used during permutation rescue to track candidates.

### C (Complex Number)

```
C {
  double re, im       // Real and imaginary parts
  add(), sub(), scale(), abs()
  expi(angle)         // e^(i\*angle) = cos(angle) + i\*sin(angle)
}
```

Used for compact loop closure calculations.

\---

## Kinematics Engine

### poseAt(Mech m, double th, Pt prevB, Pose out)

**Purpose**: Compute mechanism pose at crank angle θ

**Algorithm**:

1. **Crank endpoint**: A = (a·cos(θ), a·sin(θ)) in local frame
2. **Loop closure**: Find B such that |A-B| = b and |B-O4| = c

   * Compute distance d = |O4-A|
   * Check if solution exists: |b-c| ≤ d ≤ b+c
   * Use circle-circle intersection formula
   * Two solutions: B1 and B2
3. **Branch selection**: Choose B closer to prevB (continuity)
4. **Angle refinement**: Solve loop equations iteratively for exact angles
5. **Coupler point**: P = A + (ux·cos(φ) - uy·sin(φ), ux·sin(φ) + uy·cos(φ))
6. **Transform to world**: Apply rotation by γ and translation by (x0, y0)

**Key Insight**: Branch continuity (using prevB) ensures smooth curves without jumps.

### solveLoopAngles(Mech m, double th, double phi0, double psi0, double\[] out)

**Purpose**: Refine coupler and follower angles using Newton-Raphson

**Equations**:

```
f1 = a·cos(θ) + b·cos(φ) - g - c·cos(ψ) = 0
f2 = a·sin(θ) + b·sin(φ) - c·sin(ψ) = 0
```

**Jacobian**:

```
J = \[\[-b·sin(φ),  c·sin(ψ)],
     \[ b·cos(φ), -c·cos(ψ)]]
```

**Iteration**: φ, ψ updated using damped Newton step (0.8 factor for stability)

### generateCurve(Mech m, int samples)

**Purpose**: Generate coupler curve by sampling crank angles

**Process**:

1. Determine theta bounds from precision point angles
2. Solve poses at all precision points (solveTargetPoses)
3. Create waypoints: start, precision points, end
4. Interpolate between waypoints with adaptive sampling
5. Use branch continuity (prevB) to maintain smooth path
6. Return list of curve points

**Sampling Strategy**: More samples in regions with larger angle changes

### solveTargetPoses(Mech m)

**Purpose**: Compute poses at all precision points in order

**Algorithm**:

1. Sort precision points by crank angle
2. For first point: solve directly
3. For subsequent points: interpolate intermediate poses to maintain branch continuity
4. Return array of Pose objects indexed by original point order

\---

## Objective Function

### objective(Mech m, List<Pt> targets)

**Computes**:

```
Cost = (Position Error + Theta Penalty) / SCALE\_NORM²
```

**Position Error**:

```
Σ |P\_i - Target\_i|²
```

Sum of squared distances between fitted and target positions.

**Theta Penalty**:

```
Σ (Δθ\_i - mean\_Δθ)² + 1000·Σ max(0, MIN\_THETA\_GAP - Δθ\_i)²
```

Encourages uniform crank angle spacing and prevents angles from bunching.

**Scaling**: Dividing by SCALE\_NORM² makes cost independent of problem size.

### posResiduals(Mech m, List<Pt> targets)

**Returns**: 2n-element array of normalized position errors

```
r\[2i]   = (P\_i.x - Target\_i.x) / SCALE\_NORM
r\[2i+1] = (P\_i.y - Target\_i.y) / SCALE\_NORM
```

Used by Newton-Raphson for Jacobian-based optimization.

### isValidMech(Mech m, int n)

**Checks**:

* All parameters are finite (not NaN or Inf)
* All link lengths ≥ MIN\_LINK (1e-3)
* Theta array has correct length n

\---

## Optimization Pipeline

### Stage 1: Initial Guessing

#### randomGuess(List<Pt> targets, Random rng)

* Compute bounding box of targets
* Generate random mechanism within reasonable bounds
* Distribute crank angles uniformly

#### pairSeedGuess(List<Pt> targets, int pi, int pj, Random rng)

* Place O2 on perpendicular bisector of Pi–Pj at 6 offsets
* For each offset, generate mechanism and fit coupler
* Return best of 6 candidates

#### burmesterSeeds(List<Pt> targets)

* Compute centroid of all points
* Compute circumcenters of all C(n,3) point triples
* Deduplicate centers
* For each pair of centers (O2, O4):

  * Compute crank angles from O2 to each target
  * Estimate link lengths from geometry
  * Fit coupler offset
* Return list of seed mechanisms

### Stage 2: Simulated Annealing

#### mutate(Mech m, Random rng, double temp)

* Scale mutation magnitude by temperature
* Perturb each parameter with Gaussian noise
* Clamp link lengths to valid range
* Normalize angles

**Temperature Schedule**: Exponential cooling

```
temp(t) = T\_start · (T\_end / T\_start)^(t / max\_iter)
```

**Acceptance Criterion**:

```
Accept if: cost\_new < cost\_old  OR  random() < exp((cost\_old - cost\_new) / temp)
```

### Stage 3: Nelder-Mead Simplex

#### nelderMead(double\[] x0, List<Pt> targets, int maxIter)

**Simplex Operations**:

1. **Reflection**: xr = xo + (xo - xw)
2. **Expansion**: xe = xo + 2(xo - xw)
3. **Contraction**: xc = xo - 0.5(xo - xw)
4. **Shrinkage**: Replace all but best with midpoint

**Termination**: When best cost < 1e-16 or max iterations reached

### Stage 4: Gradient Descent

#### gradientDescent(Mech m, List<Pt> targets)

**Gradient Computation**: Numerical finite differences

```
grad\[i] = (f(x + h·e\_i) - f(x - h·e\_i)) / (2h)
```

**Step Update**:

```
x\_new = x - (alpha / ||grad||) · grad
```

**Line Search**: Backtracking with 0.5 factor until cost decreases

### Stage 5: Coordinate Descent

#### coordinateDescent(Mech m, List<Pt> targets)

**Algorithm**:

1. For each step size (1e-2, 1e-3, 1e-4):
2. For each parameter:
3. Try ±step in both directions
4. Accept if cost decreases
5. Repeat until no improvement

**Advantage**: Handles non-smooth regions better than gradient methods

### Stage 6: Newton-Raphson (Levenberg-Marquardt)

#### newtonRefine(Mech seed, List<Pt> targets, int maxIter)

**Jacobian Computation**:

* **Analytical**: Exact derivatives (preferred)
* **Numerical**: Finite differences (fallback)

**Normal Equations**:

```
(J^T·J + λ·I)·Δx = -J^T·r
```

**Damping Strategy**:

* If step accepted: λ ← λ · 0.35 (reduce damping)
* If step rejected: λ ← λ · 5 (increase damping)

**Line Search**: Backtracking with 0.5 factor

### Stage 7: Coupler Fitting

#### fitCouplerLS(Mech m, List<Pt> targets)

**Purpose**: Optimize coupler offset (ux, uy) via least squares

**Formulation**: For each precision point i:

```
Target\_i = A\_i + ux·cos(φ\_i) - uy·sin(φ\_i)
           + uy·sin(φ\_i) + uy·cos(φ\_i)
```

**Least Squares**:

```
\[ux]   \[s11  s12]^-1  \[b1]
\[uy] = \[s12  s22]     \[b2]
```

where s\_ij and b\_i are accumulated from all precision points.

\---

## Synthesis Workflow

### synthesizeSingleOrder(List<Pt> targets, int pairI, int pairJ, int RESTARTS, int SA\_ITERS, int NM\_ITERS, long rngSeed, boolean deepPolish)

**Purpose**: Solve for one point ordering

**Process**:

1. **Initialization**: Generate 12 seed mechanisms

   * 3 pair-biased seeds
   * 5 Burmester seeds (mutated)
   * 4 random seeds
2. **Simulated Annealing**: 1400-2600 iterations
3. **Nelder-Mead**: 450 iterations
4. **Gradient Descent**: 120 iterations
5. **Coordinate Descent**: Multiple sweeps
6. **Newton-Raphson**: 120 iterations
7. **Deep Polish** (if requested):

   * Coordinate Descent
   * Newton-Raphson (300 iters)
   * Newton-Raphson (300 iters)

**Returns**: Best SynthResult found

### synthesizePair(List<Pt> targets, int pairI, int pairJ, long rngSeed)

**Purpose**: Solve for one point pair with permutation rescue

**Phases**:

**Phase 1: Base Solve**

* Run synthesizeSingleOrder with deep polish
* If error ≤ tolerance: return

**Phase 2: Permutation Rescue**

* Try all n! permutations of precision points
* For each permutation:

  * Solve on permuted targets
  * Remap solution back to original order
  * Deep polish
* Rank by error

**Phase 3: Polish Top Candidates**

* Take top 8-12 candidates
* Apply deep polish with coordinate descent
* Update rankings

**Phase 4: Deep Rescue**

* Take top 4-6 candidates
* Try 2 additional solve attempts each
* Apply ultra-deep polish

**Phase 5: Final Ultra-Deep Polish**

* Apply 700 + 420 Newton iterations
* Fit coupler offset

**Returns**: Best SynthResult across all phases

### synthesizeAll(List<Pt> targets)

**Purpose**: Generate all C(n,2) mechanisms

**Algorithm**:

1. Enumerate all C(n,2) point pairs
2. For each pair:

   * Call synthesizePair
   * Store result with pair indices
3. Sort results by RMSE
4. Relabel with final rankings
5. Return sorted list

**Output**: List of SynthResult objects, best first

\---

## Interactive GUI

### InteractiveApp (JFrame)

**Layout**:

* **Left Panel**: Input controls, mechanism list
* **Center**: DrawCanvas for visualization
* **Right Panel**: Tuning controls, display options

### DrawCanvas (JPanel)

**Rendering**:

1. **Grid**: Adaptive grid with axis labels
2. **Coupler Curve**: Gradient-colored line
3. **Linkage**: Neon-glowing bars and joints
4. **Coupler Point**: Glowing dot with crosshair
5. **Trail**: Fading history of coupler point
6. **Precision Points**: Colored circles with labels
7. **Error Callouts**: Distance lines and error values

**Interaction**:

* **Left-click**: Place precision point
* **Right-click**: Remove last point
* **Alt-drag**: Pan
* **Scroll**: Zoom

### Animation Loop

**tick()** (called every 16ms):

1. Advance crank angle: animTheta += speed · 0.001
2. Wrap around at curve end
3. Call poseAt() to get current pose
4. Add coupler point to trail
5. Repaint canvas

**Key Property**: Uses same kinematic model as generateCurve(), so point always lies on curve.

\---

## Execution Flow

### Console Mode

```
main("--console")
  ↓
runConsole()
  ├─ Read n (4 or 5)
  ├─ Read n precision points
  ├─ Call synthesizeAll(targets)
  │   ├─ For each C(n,2) pair:
  │   │   └─ synthesizePair()
  │   │       ├─ Phase 1-5 optimization
  │   │       └─ Return SynthResult
  │   └─ Sort by RMSE
  ├─ Print results
  └─ exportResults() → CSV files
```

### GUI Mode

```
main()
  ↓
InteractiveApp()
  ├─ Build UI panels
  ├─ Start animation timer
  └─ Show window
  
User clicks "SOLVE ALL"
  ↓
runSolve()
  ├─ Spawn SwingWorker thread
  ├─ Call synthesizeAll(userPoints)
  ├─ Update mechList with results
  └─ Display first mechanism
  
User selects mechanism
  ↓
rebuildDisplay()
  ├─ Generate coupler curve
  ├─ Reset animation
  └─ Repaint canvas
  
Animation loop (every 16ms)
  ├─ tick()
  │   ├─ Advance crank angle
  │   ├─ Compute pose
  │   └─ Add to trail
  └─ paintComponent()
      ├─ Draw grid, curve, linkage
      └─ Display telemetry
```

\---

## Key Algorithms Summary

|Algorithm|Purpose|Iterations|Convergence|
|-|-|-|-|
|Simulated Annealing|Global search|1400-2600|Probabilistic|
|Nelder-Mead|Derivative-free|450|Simplex shrinkage|
|Gradient Descent|Local refinement|120|Gradient norm|
|Coordinate Descent|Non-smooth regions|Multiple|No improvement|
|Newton-Raphson|High precision|120-700|Residual norm|
|Permutation Rescue|Escape local minima|n! attempts|Error threshold|

\---

## Performance Characteristics

* **4-point**: 20-30 sec per mechanism (6 total = 2-3 min)
* **5-point**: 60-90 sec per mechanism (10 total = 10-15 min)
* **Bottleneck**: Newton-Raphson Jacobian computation
* **Memory**: \~10-50 MB for typical problems

\---

## Numerical Stability Measures

1. **Clamping**: Link lengths always ≥ MIN\_LINK (1e-3)
2. **Normalization**: Angles wrapped to (-π, π]
3. **Scaling**: Objective divided by SCALE\_NORM²
4. **Damping**: Levenberg-Marquardt λ prevents singular matrices
5. **Branch Continuity**: prevB selection avoids discontinuities
6. **Finite Difference Step**: Adaptive h based on parameter magnitude

\---

## Extension Points

To modify or extend this code:

1. **Change optimization stages**: Modify synthesizeSingleOrder()
2. **Add new seeding methods**: Extend burmesterSeeds()
3. **Adjust tolerances**: Modify REQ\_TOL, ROCKER\_TOL, MIN\_THETA\_GAP
4. **Parallel processing**: Parallelize C(n,2) pair enumeration
5. **Different linkage types**: Modify poseAt() and loop closure
6. **Custom visualization**: Override DrawCanvas.paintComponent()

