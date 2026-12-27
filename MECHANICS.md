# MECHANICS — values, formulas and where they came from

This sheet lists every number and rule the app uses, with its source. Sources are public
literature and open-source software. "Estimated"
means the value is my own engineering choice (standard CFD practice or my tests); every such
value is a pre-filled, editable input in the app.

## 1. Screen design

The workflow concept comes from the user's description and photos: a toolbox on the left, a
project canvas where each analysis is a chain of stages with a status, stage sharing between
analyses by drag and drop, and a messages panel. PhysForge's layout, names, colours and icon
are its own: each analysis is a horizontal lane of blocks geometry → mesh → setup → solve →
results.

## 2. Material presets

| Value | Number | Source |
|---|---|---|
| air density (preset `air`) | 1.225 kg/m³ | International Standard Atmosphere / U.S. Standard Atmosphere 1976, sea level, 15 °C |
| air dynamic viscosity | 1.7894e-05 Pa·s | same (Sutherland's law at 288.15 K) |
| liquid water density (preset `water`) | 998.2 kg/m³ | IAPWS-95, 20 °C, 101.325 kPa (998.21 kg/m³) |
| liquid water dynamic viscosity | 1.0016e-03 Pa·s | IAPWS 2008 viscosity formulation, 20 °C, 101.325 kPa |
| air 25 °C, 1 atm (preset `air_25c`) | 1.184 kg/m³, 1.849e-05 Pa·s | standard air property table (e.g. Çengel & Cimbala, *Fluid Mechanics*, Table A-9) |
| water 15 °C (preset `water_15c`) | 999.1 kg/m³, 1.138e-03 Pa·s | standard water property table (e.g. Çengel & Cimbala, Table A-3) |

## 3. Solver controls

| Value | Number | Source |
|---|---|---|
| under-relaxation factor range | 0 < α ≤ 1 (outside → error) | Patankar (1980) §6.7: under-relaxation means 0 < α < 1, α = 1 is no relaxation; 0 is refused because it would freeze the solution |
| SIMPLE pressure / momentum relaxation | 0.3 / 0.7 | Ferziger & Perić, *Computational Methods for Fluid Dynamics* (α_p = 1 − α_u with α_u ≈ 0.7); same values in the default case template of the open-source BaramFlow / OpenFOAM (`relaxationFactors`: p 0.3, U 0.7) |
| SIMPLEC pressure / momentum relaxation | 1.0 / 0.9 | estimated (my tests: 64×64 cavity converges in 416 iterations vs 1301 with SIMPLE 0.3/0.7) |
| k, ω relaxation | 0.8 | estimated |
| convergence tolerance (all scaled residuals) | 1e-5 | estimated, my choice |
| maximum iterations | 2000 | estimated |
| default convection scheme | second-order upwind (deferred correction) | estimated (standard second-order choice) |
| inlet turbulence intensity default | 5 % | estimated (common engineering guideline for "medium" turbulence) |
| inlet turbulent viscosity ratio default | 10 | estimated (common engineering guideline) |

All of these are pre-filled input boxes in the GUI and keys in the case JSON (user's rule:
default value + editable, no hidden "advanced" section).

## 4. Discretisation (implemented in `physforge/physics/cfd`)

* Grid: structured Cartesian box, 2D or 3D, per-axis grading (`uniform`, `one_sided` ratio,
  `two_sided` ratio, `wall_refined` first-cell height). Staggered arrangement: velocity
  component d on faces normal to axis d, pressure / k / ω at cell centres.
* Each transported φ: `aP φP = Σ a_nb φ_nb + b`, Patankar (1980).
  Face coefficient `a_nb = D·A(|Pe|) + max(∓F, 0)`, `aP = Σ a_nb + Σ a_boundary + max(ΣF_out, 0)`.
  A(|P|): upwind 1, hybrid max(0, 1−0.5|P|), power law max(0, (1−0.1|P|)^5).
  Second-order upwind and central use deferred correction on the upwind operator:
  `b −= Σ F_out (φ_HO − φ_UD)`.
* Under-relaxation (Patankar): `aP/α φ = Σ a_nb φ_nb + b + (1−α)/α aP φ_old`.
* SIMPLE: `d = A/(aP/α)`; SIMPLEC: `d = A/(aP/α − Σ a_nb)`. Pressure correction
  `Σ ρ d A (p'P − p'N) = −(mass imbalance)`; `u += d Δp'`, `p += α_p p'`.
  Fluid regions without a pressure outlet get a reference cell (see Pressure reference below).
* Boundary conditions (per box side):
  * velocity inlet — normal velocity fixed, profile `uniform`, `parabolic` (1.5·U·(2w−w²), w = wall
    distance fraction; one-sided if only one neighbouring side is a wall) or `power_1_7`
    ((8/7)·U·w^(1/7)); tangential velocity 0; k = 1.5 (U I)², ω = ρk/(μ·ratio).
  * pressure outlet — half control volume on the boundary face with `(p_cell − p_b)·A`
    driving force, zero-gradient tangential velocity, backflow carries zero tangential velocity
    and the outlet's k, ω.
  * wall — no slip; moving wall — tangential velocity prescribed, normal velocity 0.
  * symmetry — zero normal velocity, zero gradient of the rest.
  * obstacles — cells whose centre lies in a box are solid; faces touching them are fixed at 0.
    An obstacle surface is treated exactly like a box wall: molecular viscosity over half the fluid
    cell, velocity 0 on the surface itself, k = 0 and the ω wall value of that very face, first-order
    upwind next to it. Values stored in solid cells are for display only and never enter an equation.
    A momentum CV face half on a block corner is split into its wall half and its fluid half.
* Residuals: momentum `Σ|r| / (Σ|aP φ| + 1e-3·U_ref·Σ aP)`; k / ω `Σ|r| / Σ|aP φ|`;
  continuity `Σ|mass imbalance|` divided by its largest value in the first 5 iterations, but never by
  less than `1e-6·ρ·U_ref·V^((d−1)/d)` (so an already exact start converges).
* Pressure reference: every face-connected fluid region without a pressure outlet gets its own
  reference cell (p′ = 0, p = 0 there); regions are found with a face-connectivity labelling.
* Viscosity and diffusivity at faces/edges: linear (distance-weighted) interpolation, exact for
  affine fields on graded grids.

## 5. Turbulence: k-ω SST (Menter, Kuntz & Langtry 2003), wall resolved

| Constant | Value | Source |
|---|---|---|
| β* | 0.09 | Menter et al. 2003 |
| a1 | 0.31 | Menter et al. 2003 |
| α1, β1, σk1, σω1 | 5/9, 0.075, 0.85, 0.5 | Menter et al. 2003 |
| α2, β2, σk2, σω2 | 0.44, 0.0828, 1.0, 0.856 | Menter et al. 2003 |
| production limiter | P̃k = min(Pk, 10 β* ρ k ω) | Menter et al. 2003 |
| wall ω | 60 ν / (β1 y1²) at the wall face (y1 = first-cell-centre distance) | Menter 1994 |
| wall k | 0 | Menter 1994 |

`μt = ρ a1 k / max(a1 ω, S F2)`, S = √(2 Sij Sij); blending F1, F2 with the exact wall
distance (planes of the box walls, exact distance to the obstacle boxes). The transpose part of the
effective stress, ∂/∂x_j(μ_eff ∂u_j/∂x_i) = (∂μ_eff/∂x_j)(∂u_j/∂x_i) for incompressible flow, is
added explicitly (cell-centred, interpolated to the staggered faces). Obstacle faces use the
fluid half-cell distance and molecular viscosity for k and ω diffusion; the ω held in a solid
cell is the wall value for the neighbouring fluid cell's half size.

## 6. Derived results

* Wall shear (wall-resolved): `τ = μ (u_t,P − u_wall)/(Δ/2)`; force on a wall = Σ(p·A·n_out + τ·A).
* Obstacle force: Σ over fluid/solid faces of pressure·area (direction fluid → solid) plus
  `μ u_t/(Δ/2)·A` (molecular viscosity, as for the box walls). 2D forces are per unit depth (N/m).
* Pressure drop: area-weighted boundary pressure of the inlets minus that of the outlets; outlets
  use their prescribed pressure, other sides a linear extrapolation from the first two cell layers.
* Mass flow per open side, positive = leaving the domain.
* y+ = u_τ (Δ/2) ρ/μ with u_τ = √(|τ|/ρ).

## 7. Verification targets (automatic tests in `tests/`)

| Test | Target | Measured |
|---|---|---|
| Parallel plates, Re≈10, 60×20 | outlet profile within 1 % of 1.5U(1−(2y/H−1)²); dp/dx within 2 % of −12μU/H² | 0.25 % / 0.5 % |
| Lid-driven cavity Re=100, 64×64 | max abs error of u and v vs Ghia < 0.01 | u 0.0053, v 0.0079 |
| Cavity Re=400 96×96 / Re=1000 128×128 (PHYSFORGE_SLOW=1) | < 0.02 / < 0.03 | 0.0035 / 0.0109 |
| 3D square duct, 24×12×12 | Darcy f·Re within 3 % of 56.91 | 55.4 (−2.6 %, inlet flow now exactly nominal) |
| Turbulent half channel, Re_2h=13 750, SST | Cf within 10 % of Dean 0.073 Re^-0.25; log law within 10 % | Cf ratio 0.928, log law 5.3 % |

Ghia, Ghia & Shin (1982), J. Comput. Phys. 48, 387–411, Tables I–II (transcribed in
`physforge/physics/cfd/reference.py` and `tests/data/ghia1982.json`; please check against the paper).
One point looks like a misprint: Re=400, x=0.9063, v=−0.23827 breaks the monotone trend of its
neighbours (our 96×96 value is −0.3835 while the other 33 points agree within 0.0035). The test
prints it but leaves it out of the maximum error (`suspect_points` in the JSON).

Inlet profiles are normalised with the discrete face areas, so the delivered flow equals
speed × open inlet area exactly, also when an obstacle covers part of the inlet (found by the tests: before the fix a 12×12 parabolic inlet gave +0.7 %).

## 8. Added in 0.2.0

### 8.1 Shapes and CAD import (`physforge/geometry`)
* A cell is solid when its centre is inside a shape; shapes apply in order, `hole` removes solid.
* NACA 4-digit sections: Abbott & von Doenhoff, *Theory of Wing Sections* (thickness polynomial
  0.2969, -0.1260, -0.3516, 0.2843, -0.1036 for a closed trailing edge; cosine spacing).
* Triangle meshes (STL, OBJ, 3MF, PLY, OFF, glTF, STEP/IGES tessellated by OpenCASCADE) use ray
  parity along x through every grid column; 2D domains cut a 3D model at `section_z`.
* STEP/IGES tessellation tolerance: 0.2 % of the model's bounding-box diagonal (estimated).
* DXF outlines with OpenCASCADE (`physforge/geometry/dxf_occ.py`, used when OCP is installed - it is in
  the installer): the exact curve pieces of parts that may touch (polylines within 1e-4 x their size,
  estimated) are fused together by OCCT's General Fuse in their own frame (moved to the cluster centre,
  scaled by a power of two to about 1024 units; fuzzy value 1e-9 x that size + 2 units in the last place
  of the original coordinates, estimated): crossings, touching and overlapping curves are cut and
  merged on the exact curves. Pieces are first halved until their control polygon turns by at most
  90 deg (a curve turning by less than 180 deg cannot cross itself, and the kernel only cuts where
  different edges meet). Bridges are removed from the fused edges (topology only); a connected group
  whose vertices all join two edges is followed edge to edge, any other group is handed to OCCT's
  face splitter (a rectangle around it) and the holes of the face around the group are its outline -
  how edges meet at a vertex (tangency of any order) is decided by the kernel on the exact curves;
  the rectangle's own wire is told apart by tight bounding boxes of the exact curves. The face
  splitter can lose whole outlines where features come close to the kernel's own limit (found by random
  drawings: tangles 1e-9 to 1e-7 of the drawing in size, about one in fifty). All edges of a group lie
  inside its outline or on it, so this is checked: an edge whose middle is not inside must be part of the
  outline, or stay within 1e-8 of the group's size of it at nine places along it (curves: plus 4 x the
  flattening distance of that curve; both estimated). Where an edge is outside, the faces are made again
  with small tangles gathered into points: groups of edges shorter than 1e-7 of the group's size
  (TINY_REL, estimated) go, and the vertices they join within that distance of a point become that
  point - never along a chain, so a curve drawn in tiny steps stays a curve. A spot that two lines leave
  side by side (as far as the shorter one goes they part by less than 0.1 of the way, PLATE_SLOPE,
  estimated) may be the end of a thin plate: it is left alone at first, then gathered only if its lines
  also close or cross there, and in any case only after all the distances below failed. As a rule one
  spot upsets the kernel, and thin plates, steps and notches elsewhere must not pay for it: when the
  outline comes out right, halves of the spots are left out again as long as it stays right (QuickXplain,
  Junker 2004; at most 60 tries, estimated), so only what has to be is gathered. Lines ending at a
  gathered tangle end in the point, i.e. a wall end moves by at most that distance (the flattening
  distance is 2e-5), and a message tells where. Then with 10 and 100 times that distance (estimated;
  the check allows 3 x the distance more). If no try covers every edge, the one that lacks the least
  length of line is used (the plain graph method included) and a warning gives the place and the
  length. A plate thinner than about 4 x the kernel's same-point distance (1e-9 of the size), at its
  narrowest place, may become a line there and disappear, without a message; so may a plate up to about 12 x
  as thick whose end is drawn with points closer together than that distance.
* Tiny closed shapes: a closed outline smaller than 1e-7 of the largest closed outline of the drawing
  (TINY_REL, estimated) is merged with the face it lies in - a tiny hole is filled, a tiny speck becomes
  empty space - and the import says how many and where the first one is. Its area is not spread over
  the wall: that would move the wall by about 1e-14 of the size, less than the coordinates hold.
  The largest *closed* outline is the measure, so a long open line does not make a small part vanish.
* Closed parts below 1e-8 of their cluster's size (MIN_PART_REL, estimated) that touch nothing else in
  it are worked out in their own frame; whatever touches goes to the kernel together (taken out, such
  a part would leave a gap in an outline that runs through it). Where a long open line sets the
  cluster's scale (largest outline below 1 % of the cluster, estimated), a tiny part that touches is
  worked out on its own as well: dropped when it lies on a finished outline and inside its solid, kept
  otherwise. "Touching" is measured between the exact curves (Bezier pieces halved until the chord
  distances, which bound the curve distance both ways, give a clear answer): closer than 4 x the
  fuzzy value for the outline's own size plus 8 units in the last place of the coordinates (this limit
  is met to 0.1 %). How far apart two polylines are does not matter, so a small hole beside a wall,
  straight or curved, stays a hole. (Its polyline may still cross the wall's polyline when the gap is
  below the flattening distance, 2e-5 x the curve's size.)
* In the DXF kernel path, a cluster the kernel cannot handle uses the plain graph method.
  Candidate clusters: two parts are measured only when their extents overlap along x, y and the
  normals of up to 8 most common line directions (1 deg bins by total length; MAX_DIRECTIONS,
  estimated: only the speed depends on it); along its normal a line has no width, so hatchings of
  several mixed angles are told apart without measuring. Segments touch only when they cross
  properly or one end lies on the other (collinear pieces must overlap). Without OpenCASCADE the
  plain graph method is used and the import warns that crossing or touching outlines may be wrong.
* DXF block references (INSERT, `cadio._DxfReader`): the entities of a block are read once, as exact
  curve pieces, and placed by moving the control points (base point, scales, rotation, extrusion;
  a rational Bezier curve keeps its weights under any affine map, so unequal scales, mirrored and
  nested references and arrays stay exact). Below a reference tilted out of the drawing plane the
  entities are moved in space by the product of the references' matrices and projected. Entities that cannot be read as curves (SOLID, HATCH, REGION, 3D polylines,
  ...), external references and blocks that contain themselves are named in a warning; notes (text,
  dimensions, points, ...) and invisible entities are left out. Entities on layers that are off or
  frozen are left out with a warning naming the layers, by the rules CAD programs use: layer 0 inside a
  block is the layer the block is placed on; a reference on a frozen layer shows nothing, one on a layer
  that is off still shows what its block has on other layers.
* DXF curves (`physforge/geometry/flatten.py`): every curve becomes (rational) Bezier pieces —
  SPLINEs with control points through their blossoms (de Boor, exactly as stored: knots, weights,
  degree); circles, arcs, ellipses and polyline bulges as rational quadratic Bezier pieces of at most
  90 deg, which are exact (Piegl & Tiller, The NURBS Book, ch. 7). A piece is
  halved until all its control points are within 2e-5 x (curve size) of its chord; with positive
  weights the curve lies in its control points' convex hull, so the polyline is within that
  distance of the curve (estimated tolerance, guaranteed bound). Pieces are first put in standard
  form (weights w_i c^i with w_0 = w_n), which keeps the curve but spreads its parameter evenly; a
  piece that is still not flat after 52 halvings is reported as an error, never accepted. A knot of
  multiplicity degree+1 splits a spline into separate parts. Closure and equal points: 1e-9 x the
  curve's size in its own local coordinates (a single open entity never closes otherwise); separate
  entities join when their ends are within 1e-6 x the larger piece (estimated) or 4 units in the last
  place of their coordinates (each entity's ends are rounded where they lie). Weights are handled as
  logarithms (no floor, no overflow); a spline is broken only at an inner knot of multiplicity
  degree+1 (read from the knots, not guessed from distances), and its parts are never re-joined by
  the looser entity-to-entity rule. Outlines come from a plane graph of ALL curves (closed ones too;
  polylines cut at their vertices): ends grouped into nodes, bridges removed (tails, construction
  lines, a line joining an outline to a hole), and for each connected group left its outer boundary
  is one outline - lines inside it (diagonals, shared edges, duplicates) only divide the same solid.
  Before that the graph is made a proper plane drawing: an edge is cut where a node lies on it (within
  2 x CURVE_REL_TOL x its size for a curve, how far a polyline may be from it, also when it is shallow
  enough for two points; within 1e-6 x its size for an edge drawn straight, which is exact), and edges between the same
  two nodes lying on each other (within 4 x CURVE_REL_TOL) become one (duplicates, one circle drawn as
  a bulge polyline and as ARCs, arcs split at different angles, overlapping collinear lines).
  Faces are walked with the edges at a node ordered by the exact direction where they leave (first
  control leg), then by exact curvature (Farin's end-point formula; equal within 1e-9 relative) for
  tangent curves, then coinciding edges in opposite order at their two ends. Lines that cross without
  an end point at the crossing are not cut (known limit). Outlines combine by even-odd (separate inner loops are holes). The result does not depend
  on the order or direction of the entities. Polyline bulges are built from the bulge value itself. Each part is computed relative to its first point and scaled by
  a power of two, so any finite size works; fit-point splines (the only curves left to ezdxf) are
  moved to their first fit point and scaled by a power of two before their path is built.
* Focus grading: uniform cells inside the chosen zone, geometric growth (default 1.1, estimated)
  outside, total cell count unchanged. The counts come from the requested growth; each outer part
  then gets its own growth g >= 1 (bisection on h (g + g^2 + ... + g^m) = part length) so cells never
  shrink away from the zone; an outer gap thinner than one inner cell joins the zone.

### 8.2 Energy equation (`physforge/physics/cfd/energy.py`)
* rho cp u.grad(T) = div((k + cp mu_t / Pr_t) grad T) in the fluid, div(k_s grad T) + q''' = 0 in solids.
* Face conductivity: distance-weighted harmonic mean (series resistance), exact for 1D layers.
* Turbulent Prandtl number Pr_t = 0.85 (standard value, e.g. Kays & Crawford).
* Boussinesq buoyancy: -rho beta (T - T_ref) g added to the momentum equations.
* Wall heat flux reported from the first cell (k (T_w - T_P)/(dy/2) or the series resistance with h).
* Heat balance: convective enthalpy rho cp u T through open sides (inflow at the side's temperature,
  else the initial temperature, as in the solver) plus conduction k (T_P - T_in)/(dx/2) through
  inlets equals the wall heat (+ solid heat sources) at steady state.

### 8.3 Automatic wall treatment (`physforge/physics/cfd/wallfunc.py`)
* u_tau = (u_vis^4 + u_log^4)^(1/4), u_vis = sqrt(nu U / y), u_log = U/(ln(y+)/kappa + B) with
  kappa = 0.41, B = 5.2 (log law); blending as in Menter & Esch (2001) "automatic" wall treatment.
* omega in wall cells = sqrt(omega_vis^2 + omega_log^2), omega_vis = 6 nu/(beta1 y^2),
  omega_log = u_tau/(sqrt(beta*) kappa y); k production tau_w u_tau/(kappa y) when y+ > 11.06.
* Wall friction in the momentum equations: every staggered CV face on a wall is split into the
  halves lying in the two pressure cells it straddles, each with its own cell's mu_w (box walls and
  obstacle faces alike), so the reported wall force sum(mu_w dx u_cell)/(dy/2) is exactly the
  friction taken from the flow, also on graded meshes.

### 8.4 Thermal material data (standard property tables, e.g. Çengel & Cimbala, Tables A-3 and A-9)

| Preset | cp J/(kg K) | k W/(m K) | beta 1/K |
|---|---|---|---|
| air 15 °C | 1007 | 0.02476 | 0.00347 (ideal gas 1/T) |
| water 20 °C | 4182 | 0.598 | 2.07e-4 |
| air 25 °C | 1007 | 0.02551 | 0.003354 |
| water 15 °C | 4185 | 0.589 | 1.51e-4 |
| solids | aluminium 237, copper 401, carbon steel 60.5, stainless 304 14.9, glass 1.4, ABS-like plastic 0.2 | | |

### 8.5 CFX exchange (`physforge/interop/cfx.py`)
Only CFX's own command-line tools (cfx5cmds for CCL text, cfx5export for EnSight Gold) and
documented text formats are used. CFX node values are moved to the PhysForge grid with
inverse-distance weights of the 8 nearest nodes; a cell is solid when its nearest node is more
than 2.5 local node spacings (+ half a cell) away (estimated rule).
* CFX units are converted to SI (unit table in `interop/cfx.py`, standard conversion factors,
  e.g. 1 atm = 101325 Pa, 1 psi = 6894.757 Pa, 1 in = 0.0254 m). A lone temperature unit is an
  absolute temperature (25 [C] = 298.15 K, 68 [F] = 293.15 K); inside a compound unit it is a
  difference (W m^-1 C^-1 = W m^-1 K^-1). Unknown units: the value is not used.

## 9. Identification: values from measurements (`physforge/core/identify.py`, `estimate.py`, `measurement.py`)

| Value | Number | Source |
|---|---|---|
| global search | CMA-ES, default strategy parameters, 3 starts, 150 evaluations per unknown | Hansen, *The CMA Evolution Strategy: A Tutorial*, arXiv:1604.00772; starts and budget estimated |
| loss | soft L1, residuals beyond 3 σ count less | the soft-L1 loss as in SciPy `least_squares`; the 3 σ is estimated |
| local fit | Levenberg–Marquardt with bounds, three damping values at once, at most 30 iterations | Marquardt 1963; numbers estimated |
| finite-difference step | 0.002 of the search range; mechanical 0.005, cfd 0.02 | estimated (above the solvers' own noise) |
| slopes compared | steps × 1, 3, 9; twice the difference is not counted as information. If that is more than 0.3 of a slope: also × 27 …, up to 0.1 of the range | estimated |
| does the model jump | slopes over steps of 1, 3 and 9 may differ, beyond curvature (which grows with the step), by 0.3 of the effect of one σ of the answer. Then pairs of points along the direction in which these slopes differ most, from 0.1 of the range down to one σ, each distance 1/3 of the one before. Allowed is what is more than the square (sum of a pair) or the cube (difference) of the distance leaves: 0.15 σ of the noise + 0.2 of what the next distance shows + 0.3 of what the distance really does beyond one σ of the noise. Nothing is asked of places where the model has changed by more than 3 times the error that is left: jumps are in both, and a vibration is smooth and yet wraps around far from the answer. Within one σ the pairs have to do what the slopes say, to 0.3 + 0.15 / distance | estimated; tried on 20 combinations of model and jump size, 15 smooth shapes with answers inside and at the limits, vibrations, and answers known to 1e-2, 1e-4 and 1e-6 of the range. A smooth model that levels off within the step of the slopes is taken for one that jumps: more points and a wider interval |
| cloud for a model that jumps | 4n + 4 points a round, at most 0.1 of the range wide (σ), at most 14 rounds (a round in which it still shrinks to less than half counts half); its variance falls to no less than 1/4 a round, and not below where jumps make 0.1 of the information of the slopes; settled when the answer moves by less than 0.3 σ or twice its own jumps and new points agree | estimated; the most even of the values compared on the same jumps |
| reach of a calculation | may miss one of its own steps at the ends of a segment, at most 0.05 of the segment. With a sensor delay to be found: for at least one delay of the range; compared are the samples that every delay of the range leaves inside the calculated time | estimated |
| value at a limit | not accepted if one more step without the limit goes beyond it by more than 1.5 half widths | estimated (3 standard deviations) |
| search range as knowledge | standard deviation 0.5 of the range | estimated |
| pull to the initial values | 0.03 per range, in the global search and fit only | estimated; far below one σ of data |
| "determined" | 95 % half width ≤ 0.2 of the value | estimated, input per unknown |
| accepted | error left ≤ 3 × noise; within 3 σ of prior knowledge; the held-out records improve in total and at least 2/3 of them one by one | estimated |
| repeated check | 5 parts, each left out once | common practice (k-fold cross-validation) |

* Residual = (calculated − measured) / σ. σ comes from the file or, for records, from the median of the second
  differences (1.4826 · median |Δ²| / √6), which a smooth signal does not enter.
* Width of a value: Student t × square root of the diagonal of (JᵀJ + prior)⁻¹, times the remaining error when that is above
  the noise; widened to what the jackknife over whole records (from two on) and the re-fits without one part (from four parts on) give.
  Records are the units, because neighbouring samples of one record are not independent; with two records their segments are
  tried as units as well. The jackknife standard error is multiplied by the number that makes a 95 % interval when the errors of
  the units are normal: error and jackknife variance are a linear and a quadratic form of the same errors, and the probability is
  one integral (Craig's formula for the normal tail). For units that all tell the same this is Student's t with (units − 1) degrees of freedom:
  12.7 for two, 4.3 for three; for units of unequal length or information, or few units for many unknowns, it is larger. Three ways
  for a record to be wrong are tried (every sample by itself, a whole column shifted, values of its own) and the widest is used.
  Counted (12 layouts of 2 to 8 records and 1 to 3 unknowns, 4 kinds of error, 500 trials each): 94–100 % of the intervals contain the
  truth. White noise in records of unequal length gives intervals wider than needed.
* A model that jumps (contacts that stick and slip, adaptive steps): when a value changes by a little, every sample changes by a little
  at random. With m samples the sum of squares then has accidental hollows of a depth of about (jump / noise) · √m, least squares ends in one
  of them, and the slopes measured there say that the value is known well. If the model jumps, the answer is that of the best smooth
  model through a cloud of points as wide as the answer is uncertain: r = c + B x + squares by regression (points come in pairs), a Gauss–Newton step
  with c and B, and the next cloud from the width of the answer. This is statistical linearisation as in ensemble Kalman methods
  (Chada, Chen, Sanz-Alonso, arXiv:2010.13299), with points used again and a lower limit for the cloud as in derivative-free least squares
  (Cartis et al., arXiv:1804.00154; Larson, Menickelly, Shi, arXiv:2401.10121). The combination and its numbers are our own.
  * Rows are weighted by 1 / √(1 + jump²), one jump size per column and segment.
  * Jumps add to BᵀB on average; twice that is taken away in the directions that have any information, never more than there is.
  * What the jumps leave uncertain in the answer is added to the covariance: from what every single point has done to the answer, so that
    samples that jump together are not counted as independent.
  * What was measured may have jumped as the model does. The covariance of the answer from one such jump of all samples, beyond
    what independent samples would give, is part of the interval: jumps that all records share cannot be seen by comparing them.
  * The interval holds if the jumps have no preferred direction. A model that is wrong on average is wrong here, too.
  * A cloud can be too wide for a shape that the model really has (waves shorter than the cloud). The likelihood shows it (soft L1, with
    ½ ln(1 + jump²) per sample): among N independent places the best accidental hollow lies at most about d·x − x²/2 ≤ d²/2 = ln N below the smooth
    model (x = jump/noise · √m, d = √(2 ln N) standard deviations). If least squares is better by more than 20 (N = 5e8), the user is told to
    narrow the range. Its value is not used: such a shape may have many hollows that are equally good, and a few more starts do not show it.
  * Slow jumps look like slopes from close by, and a cloud beside a steep wall sees the wall and not the floor behind it. So each value is moved
    out of its interval to both sides (the others as the covariance says), by 4 standard deviations and then by 8. Is the change there what the
    slopes say? What differs is measured by how far it would move the answer (J^T weighted, so that jumps hardly matter); less than 0.3 of the
    distance (of 8 standard deviations at most) is enough. If it is more, the mean of four more points on the way is taken instead, since the
    first may have jumped. If it still is, the place is a floor, or only a bend: the others are fitted with this value held (the same regression), and
    the place counts as one that fits as well if the model has changed by less than 0.7 of what the slopes say in the way the others cannot make
    up for, and the cost is alike. From such a place it goes on twice as far in the same direction.
  * Fits from the other starts are settled as well, whatever their cost: least squares may have stopped in a hollow on the way. What fits
    better than the answer replaces it, and the look around begins again.
  * The interval reaches every place that fits as well, with all values that moved there: the covariance is widened by the least multiple of
    d dᵀ that brings the move d within √2 standard deviations, farthest first. 1.96 / √2 = 1.4 d lies between this place and the next, 2 d.
  * "Alike" allows for the jumps: the sum of squares of one place varies by √(2 Σ jump² / (1 + jump²)), and twice that is allowed. A regression
    with few points keeps a part of the jumps in its residuals, Σ (its weights)² of their variance; the cost is reduced by that part.
    Otherwise the answer, with more points, would always seem better than the places it is compared with. If that part is more than the jumps
    of a single calculation, the answer is too far from the points: it has not settled, and more are calculated around it. In 1200 made-up
    models (1 to 6 values, some held, some that cannot be calculated everywhere) 1150 settled; the cost of 4 was lower and of 15 higher than that of
    the model without jumps by more than what counts as alike, mostly by up to 1.5 times as much.
  * Where the cloud is seen from one side only (a limit, or no calculation beyond), slow jumps draw the answer towards the middle of the points:
    they make slopes, and slopes that are not there make steps too short. How far is not known, so the whole way from the middle to the answer is
    added to the interval. If there is no calculation at the answer, a place close to it is given instead, found by halving the way to the closest
    point at which one succeeds; it is calculated to make sure, and all that is said of the answer (its remaining error, its cost, whether it has
    settled, its interval) is worked out for that place. Values that are held do not move. If nothing succeeds with them held, the fit is not
    used for the answer or its checks; the look around still widens the interval to it.
  * Counted (made-up shapes; values applied, and how many of them wrong). A wall with a floor beside it, 60 shapes, 8 kinds of run each: before looking
    around 456 / 148, now 238 / 7. Three values and a floor that is bent, askew, 48 shapes: straight ahead only 61 / 32, now 26 / 4 (the same shapes
    without any jumps, fitted in the ordinary way: 21 / 16). Two equal valleys, 24 shapes: 13 / 7, and 8 / 7 in 12 shapes without jumps: the
    second valley was not found by a global search of 120 points. An answer beside the edge of what can be calculated, 60 shapes: 54 intervals contain it.
    The price: of two values that hardly differ in what they do, with jumps of 0.3 times the noise, 41 instead of 89 of 120 are applied (0 and
    2 of them wrong); with jumps of up to 0.1 times the noise nothing changes.
* The noise of a column without σ is taken from the records of the fit only; the held-out ones do not change a weight.
* Values that only a combination of is known (eigenvectors of the information with a half axis wider than wanted) are
  reported as a group and are not applied unless asked for.
* Stages: what one stage has determined is held in the next, with its value and without its uncertainty; the widths of the
  later stage therefore do not contain the error of the earlier one. Each stage is judged by the rules above on its own.
* Next experiment: the candidate that narrows the undetermined values most (expected information, no measured values needed).

## 10. Structures (`physforge/physics/mechanical`)

| Value | Number | Source |
|---|---|---|
| aluminium 6061 | E 68.9 GPa, ν 0.33, 2700 kg/m³ | handbook values as commonly tabulated (e.g. ASM Metals Handbook, MatWeb) |
| steel | E 200 GPa, ν 0.3, 7850 kg/m³ | the same |
| PLA, ABS (printed parts) | E 3.0 and 2.2 GPa, ν 0.35, 1240 and 1050 kg/m³ | **estimated**: printing direction and filling change E several times. Measure and identify it |
| damping ratio | 0.02 | estimated; decides the height of resonance peaks nearly alone |
| direct factorisation | up to 20 000 unknowns, else conjugate gradients to 1e-10 | estimated (speed only; both give the same answer) |

* Element: 10-node tetrahedron, isoparametric, small strain, isotropic Hooke's law (Zienkiewicz & Taylor, *The Finite Element
  Method*; Hughes, *The Finite Element Method*). Quadrature: stiffness 4 points (degree 2), mass and curved volumes 14 points
  (degree 5, Walkington 2000), faces 6 points (degree 4, Dunavant 1985). Consistent mass.
* A force or moment on a face is spread as the traction a + b × r with the wanted resultant; the face is not made rigid.
  Attached masses follow the mean motion of their face (area-weighted) and are rigid themselves.
* Large systems: conjugate gradients with a two-level smoothed-aggregation preconditioner that contains the rigid motions
  (Vaněk, Mandel & Brezina 1996). Frequencies: block preconditioned conjugate gradients (LOBPCG,
  Knyazev 2001) started from one inverse iteration; residual ≤ 1e-6 λ. Free rigid motions are projected out.
* Vibration: modal superposition with a damping ratio per mode plus the static share of the modes left out (mode acceleration).
* Stiffness between attachments: static condensation on rigid faces (Guyan 1965).
* Stress: from the element to the nodes by volume-weighted averages; error estimate = energy norm of (averaged − element)
  stress (Zienkiewicz & Zhu 1987).
* Loads from a flow result: the force of every wall cell of the flow is handed to the part of the structure's surface nearest to
  it (facing the same way), so the total force is kept exactly; the moment only as well as the two surfaces coincide.

## 11. Motion (`physforge/physics/motion`)

* Rigid bodies, joints, contacts and motors: MuJoCo 3.3.0 (Todorov, Erez & Tassa 2012; documentation at mujoco.readthedocs.io).
  Default time step 0.002 s is MuJoCo's own default.
* `damping` is −d·q̇, `frictionloss` is MuJoCo's dry friction (a constraint, regularised), `armature` is added to the joint's inertia.
* A command holds until the next one. `command.delay`: at every step the newest command at least that old; `lag`: a first-order
  filter after it, k = 1 − exp(−Δt/τ).
* Drag tables: force / speed² is interpolated against speed and held constant outside the table (F ∝ v² for bluff bodies).
* Start of a compared segment: value and speed from a parabola through the first 0.15 s of the record (estimated). Their standard
  deviations come from σ, or from the misfit of the parabola where that is larger (a quick movement is not a parabola). Then the
  start is adjusted within them to the whole segment: Gauss–Newton with step control on the soft-L1 cost, at most 12 corrections
  (estimated; 2 or 3 are usual). A vehicle is let settle (≤ 5 s) and simulated 1 s ahead (estimated).

* A joint that follows its record: angle and speed are set at every step from a monotone cubic (PCHIP, Fritsch & Carlson 1980)
  through the samples. Within a step it gets the acceleration of the record and an additional inertia of 10⁴ × the largest one of
  the model (estimated), so that contacts and motors cannot change its speed noticeably; they act on the rest of the model.

## 12. Values read from a flow for identification (`physforge/physics/cfd/observe.py`)

Linear interpolation: velocity between the faces where it is calculated, with the boundary values at the sides; pressure and
temperature between cell centres (extended linearly to the sides); pressure beside an obstacle from the fluid cells only.
Forces, flow rates and heat are those of sections 6 and 8.2.
