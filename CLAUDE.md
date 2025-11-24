# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

---

## Project Overview

AFP (Automated Fiber Placement) Pressure Vessel Path Planning System - A production-ready implementation of curvature-adaptive offset algorithm for single-tow fiber placement on pressure vessel surfaces.

**Status**: Production-ready (v1.0)
**Language**: Python 3.8+
**Code Quality**: Production-grade (27/27 issues resolved, SOLID/KISS/DRY/YAGNI compliant)

### Core Purpose

Generate fiber placement trajectories for composite pressure vessels (ellipsoidal heads + cylindrical body) with:
- Curvature-adaptive offset distance calculation
- Arc-length alignment for defect detection
- Adaptive thresholding based on normalized curvature
- Global coverage evaluation

---

## Quick Start

### Dependencies Installation
```bash
pip install -r requirements.txt
```

Required packages: numpy, scipy, matplotlib, trimesh, scikit-learn, pandas

### Running Examples

**Basic demo (synthetic geometry):**
```bash
python examples/main_demo.py
```

**Using existing STL file:**
```bash
python examples/use_ylrq_forced.py  # For ylrq.stl (included)
python examples/use_existing_stl.py  # Auto-analyzes any STL
```

### Output Files
- `data/vessel_mesh.obj` - 3D mesh (OBJ format)
- `data/trajectories.csv` - All trajectory points (CSV format)
- `data/trajectories_ylrq_forced.csv` - Trajectories from STL input

---

## Architecture Overview

### Module Hierarchy

```
src/
├── geometry/           # Vessel geometry (ellipsoid + cylinder)
│   └── vessel_geometry.py
├── meshing/            # Adaptive triangular mesh generation
│   └── adaptive_mesh.py
├── trajectory/         # Reference trajectory (geodesic)
│   └── reference_trajectory.py
├── pathplanning/       # Main path planner (curvature-adaptive offset)
│   └── adaptive_path_planner.py
├── defects/            # Defect detection (gap/overlap/wrinkle)
│   └── defect_detector.py
├── utils/              # STL export, mesh utilities
│   └── stl_support.py
├── optimization/       # Adaptive controller
│   └── adaptive_controller.py
└── visualization/      # 3D plotting utilities
    └── visualizer.py
```

### Data Flow

1. **VesselGeometry** → Arc-length parameterization, Gaussian curvature
2. **AdaptiveMeshGenerator** → Triangular mesh (with curvature-based refinement)
3. **ReferenceTrajectory** → Geodesic from pole-to-pole (Clairaut's constant)
4. **AdaptiveSingleTowPathPlanner** → Offset trajectory family
   - `predict_gap_overlap()` → Arc-length aligned defect detection
   - `is_fully_covered()` → Coverage evaluation (ratio + max_gap)
   - `plan_full_coverage_paths()` → Main planning loop
5. Export → CSV (trajectories), OBJ/STL (mesh)

---

## Key Technical Details

### 1. Coordinate System
- **Cylindrical coordinates**: [r, θ, z] throughout the system
- **Arc-length parameter**: s (mm) for trajectory parameterization
- **Conversion**: Use `cyl_to_cart()` in utils for visualization

### 2. Critical Algorithms (Recently Fixed)

**Arc-Length Alignment** (`pathplanning/adaptive_path_planner.py:225-271`):
- Resamples trajectories to common arc-length grid
- Uses `np.unwrap()` for θ to avoid 0/2π crossing errors
- Returns empty list if no common arc-length region

**Adaptive Thresholding** (`pathplanning/adaptive_path_planner.py:355-391`):
- Normalized curvature: `K_norm = K × R²` (dimensionless)
- Threshold formula: `threshold = base × (1 + k × K_norm)`
- Prevents numerical instability from raw curvature values

**Coverage Evaluation** (`pathplanning/adaptive_path_planner.py:491-540`):
- Sampling strategy: last 3 pairs + 5 middle pairs (O(1) complexity)
- Global max_gap tracking across all trajectory pairs
- Stops when `coverage_ratio ≥ 0.95 AND max_gap ≤ 0.2W`

### 3. TrajectoryPoint Structure

```python
@dataclass
class TrajectoryPoint:
    position: np.ndarray        # [r, θ, z]
    arc_length: float           # s (mm)
    laying_angle: float         # α (radians)
    gaussian_curvature: float   # K (1/mm²)
    curvature_derivative: float # dK/ds
    normal: np.ndarray          # Surface normal
    tangent: np.ndarray         # Tangent vector
```

### 4. Defect Types

- **gap**: spacing > ideal + threshold (e.g., > 1.1W)
- **overlap**: spacing < ideal - threshold (e.g., < 0.95W)
- **wrinkle**: Curvature + gradient + normal angle (composite criteria)
- **bridge**: Incorrect normal offset (uses binormal instead)

---

## Common Development Tasks

### Adjusting Geometry Parameters

Edit parameters in example files or create new instances:

```python
from src.geometry import VesselGeometry

vessel = VesselGeometry(
    R=183.8,    # Ellipsoid major axis (equatorial radius, mm)
    b=160.0,    # Ellipsoid minor axis (polar radius, mm)
    r0=10.0,    # Polar opening radius (mm)
    L=250.0     # Cylinder length (mm)
)
```

### Relaxing Defect Thresholds

For practical applications (when strict detection causes early termination):

```python
planner = AdaptiveSingleTowPathPlanner(vessel, W=12.7, Rmin=500.0)
planner.threshold_gap = 0.3 * W       # 30% tow width (default: 10%)
planner.threshold_overlap = 0.2 * W   # 20% tow width (default: 5%)

# Or override severe defect detection:
def relaxed_severe(defects):
    severe = sum(1 for d in defects if d.magnitude > 0.8 * W)
    return severe / len(defects) > 0.5 if defects else False

planner.has_severe_defects = relaxed_severe
```

### Working with STL Files

The system can analyze existing STL files:

```python
import trimesh

mesh = trimesh.load_mesh('ylrq.stl')
bounds = mesh.bounds  # [[x_min, y_min, z_min], [x_max, y_max, z_max]]

# Extract geometry parameters (manual adjustment needed)
max_radius = max(bounds[1][0] - bounds[0][0],
                 bounds[1][2] - bounds[0][2]) / 2.0

# Create geometry matching STL dimensions
vessel = VesselGeometry(R=max_radius*0.95, b=max_radius*0.9, ...)
```

### Reading Output Data

```python
import pandas as pd

df = pd.read_csv('data/trajectories.csv')
# Columns: trajectory_id, point_id, r, theta, z, arc_length,
#          laying_angle, gaussian_curvature

# Extract single trajectory
traj_0 = df[df['trajectory_id'] == 0]

# Convert to Cartesian
x = traj_0['r'] * np.cos(traj_0['theta'])
y = traj_0['r'] * np.sin(traj_0['theta'])
z = traj_0['z']
```

---

## Code Quality Standards

All code follows strict engineering principles:

- **SOLID**: Single responsibility, open-closed, dependency inversion
- **KISS**: Simplicity over complexity (e.g., sampling strategy for coverage)
- **DRY**: No code duplication (extracted common methods)
- **YAGNI**: Only implemented necessary features

### Numerical Stability Guarantees

- Division-by-zero protection: `if r > 1e-6`
- Angle normalization: `np.mod(theta, 2π)`, `np.unwrap()`
- Boundary checks: `if s_max <= s_min`
- Upper bound protection: `min(adaptive, max_threshold)`

---

## Important Implementation Notes

### Recent Major Fixes (P2-3, P2-4)

**Problem**: Direct index-based trajectory alignment caused false positives/negatives in defect detection.

**Solution** (`predict_gap_overlap`):
1. Arc-length alignment via resampling
2. Circumferential spacing (not 3D Euclidean distance)
3. Normalized curvature adaptive thresholds
4. Theta unwrap for 0/2π crossing

**Problem**: Coverage determination only checked first/last angle difference.

**Solution** (`is_fully_covered`):
1. Use coverage_ratio (≥95%) + max_gap (≤20%W) criteria
2. Global max gap statistics with sampling strategy
3. Removed hardcoded `len>50` termination

### Mesh Generation Details

- **End alignment**: Uses unified arc-length sequence (first-to-last closure)
- **Normal smoothing**: Sliding window averaging (window_size=5)
- **Adaptive refinement**: Higher curvature → denser sampling

### Offset Calculation

**Lateral offset uses binormal** (not normal):
- `binormal = tangent × normal` (normalized)
- Direction continuity check (dot product < 0 → flip)
- Zero-vector degradation handling

---

## Testing

### Running Integration Test
```bash
python tests/phase1_integration_test.py
```

### Manual Testing Checklist

1. Verify geometry: `vessel.total_arc_length` reasonable?
2. Check trajectory: `len(reference_trajectory)` matches `num_points`?
3. Inspect output: `data/trajectories.csv` has expected columns?
4. Validate coverage: `coverage_ratio > 0.8` for good parameters?

---

## Documentation

- **README.md** - Project overview and quick start
- **AFP_PROJECT_USER_GUIDE.md** - Complete user guide (modules, configuration, troubleshooting)
- **AFP_FINAL_COMPLETION_REPORT.md** - Final completion report (all fixes documented)
- **DOCS_INDEX.md** - Documentation index (15 archived documents in `docs/archive/`)

For detailed module documentation, see AFP_PROJECT_USER_GUIDE.md sections 4-7.

---

## Parameter Reference

### Geometry Parameters
- `R`: Ellipsoid major axis (mm) - typical: 50-300
- `b`: Ellipsoid minor axis (mm) - typical: 0.8-0.95 × R
- `r0`: Polar opening radius (mm) - typical: 0.05-0.2 × R
- `L`: Cylinder length (mm) - typical: 0.5-2 × R

### Path Planning Parameters
- `W`: Tow width (mm) - standard: 6.35 (1/4"), 12.7 (1/2"), 25.4 (1")
- `Rmin`: Minimum forming radius (mm) - typical: 300-600
- `epsilon`: Curvature compensation (0.5-1.0) - default: 0.8
- `alpha_0`: Initial laying angle (degrees) - typical: 45-70
- `theta_0`: Initial circumferential angle (degrees) - default: 0

### Threshold Parameters
- `threshold_gap`: Gap detection (×W) - default: 0.1 (10%)
- `threshold_overlap`: Overlap detection (×W) - default: 0.05 (5%)
- `target_coverage_ratio`: Coverage target - default: 0.95 (95%)
- `max_gap_threshold`: Max acceptable gap (×W) - default: 0.2 (20%)

---

## Troubleshooting Common Issues

**Only 1-2 trajectories generated**:
- Defect thresholds too strict → Relax to 30%/20%
- Geometry mismatch with STL → Verify R, b, r0, L
- Initial angle unsuitable → Try 45°-70°

**High overlap values**:
- Tow width too large → Reduce W (try 6.35mm)
- Geometry parameters incorrect → Match STL dimensions

**ImportError**:
- Missing dependencies → `pip install -r requirements.txt`
- Path issues → Run from project root directory

**KeyError in metrics**:
- Early termination → Check `has_severe_defects()` logic
- Not all metrics computed → Use forced generation mode
