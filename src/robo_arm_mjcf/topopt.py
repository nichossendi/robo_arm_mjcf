"""
Plane-stress finite elements, SIMP topology optimisation and print-aware evaluation of plate-like parts.

The upper arm, the forearm and the turret cheeks are plates of constant thickness loaded in their own plane (the arm
plane x-z), so a 2D plane-stress model is the right level: a design is a raster of the part's profile, extruded through
its thickness. Everything is in mm, N and MPa (N/mm2), masses in g.

Three uses:

* `analyse` runs a static analysis of a binary design with print-aware properties and returns compliance, peak material
  stress, printed mass and manufacturing measures.
* `simp` runs a density-based topology optimisation (SIMP, density filter, optimality-criteria update, after Andreassen
  et al. 2011, "Efficient topology optimization in MATLAB using 88 lines of code") on solid material, the usual
  formulation of a "topology-optimised design".
* `first_frequency` gives the first in-plane natural frequency with the carried masses attached.

Print-aware properties. An FDM part is not solid: within one wall thickness of every in-plane edge it is solid
perimeter, and inside it is two solid skins (top and bottom of the plate) plus sparse infill. Each element's material
fraction is therefore 1.0 near an edge and `core_fraction` inside. In-plane stiffness and mass scale with that fraction
(a membrane model). The stress reported is the stress in the material itself: solid modulus times strain, which is
what fatigue is judged on.

Limits. Linear elastic, small strain, isotropic (printed parts are weaker across layers, the links print with their
plane on the bed, so in-plane loads run along the layers). Q4 elements on a 0.5 mm grid: stresses at sharp re-entrant
corners are singular and grow with refinement, so peak stresses are compared between designs on the same grid, not
read as absolute values. Loads are applied at the screw holes and supports at the horn disc. Elements within
`EXCLUDE_MM` of them are left out of the peak-stress search.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla
from scipy import ndimage

NU = 0.35                   # Poisson's ratio of PLA and PETG (typical value)
E_SOLID = 2200.0            # MPa: PETG elastic modulus (makeitfrom.com), the lower of PLA (3500) and PETG
DENSITY = 1.24e-3           # g/mm3 (PLA 1.24, PETG 1.27, the project's print density)
EXCLUDE_MM = 2.0            # elements this close to a load or support are left out of the peak-stress search
TCD_RADIUS_MM = 0.5         # averaging radius for the notch stress (Theory of Critical Distances, area method):
                            # an assumption; the method is validated for printed PLA (Ezeh and Susmel 2020) but the
                            # material length was not available, so results are also reported at 1.0 mm

# ----------------------------------------------------------------------------------------------------------------
# Grid and element
# ----------------------------------------------------------------------------------------------------------------

@dataclass
class Grid:
    x0: float
    z0: float
    nx: int
    nz: int
    h: float

    @property
    def xc(self) -> np.ndarray:
        """Element centre x, shape (nx, nz)."""
        return self.x0 + (np.arange(self.nx)[:, None] + 0.5) * self.h + 0 * np.arange(self.nz)[None, :]

    @property
    def zc(self) -> np.ndarray:
        return self.z0 + (np.arange(self.nz)[None, :] + 0.5) * self.h + 0 * np.arange(self.nx)[:, None]

    @property
    def node_xz(self) -> Tuple[np.ndarray, np.ndarray]:
        i, j = np.meshgrid(np.arange(self.nx + 1), np.arange(self.nz + 1), indexing = "ij")
        return self.x0 + i * self.h, self.z0 + j * self.h

    def node(self, i, j):
        return i * (self.nz + 1) + j

    @property
    def n_nodes(self) -> int:
        return (self.nx + 1) * (self.nz + 1)

    def edof(self) -> np.ndarray:
        """(n_el, 8) global dof indices, nodes counter-clockwise from the lower left, element order (i, j) row-major."""
        i, j = np.meshgrid(np.arange(self.nx), np.arange(self.nz), indexing = "ij")
        i, j = i.ravel(), j.ravel()
        n = [self.node(i, j), self.node(i + 1, j), self.node(i + 1, j + 1), self.node(i, j + 1)]
        return np.stack([d for nd in n for d in (2 * nd, 2 * nd + 1)], axis = 1)

def make_grid(xmin: float, xmax: float, zmin: float, zmax: float, h: float) -> Grid:
    nx = int(round((xmax - xmin) / h))
    nz = int(round((zmax - zmin) / h))
    return Grid(xmin, zmin, nx, nz, h)

def d_matrix(E: float = 1.0, nu: float = NU) -> np.ndarray:
    return E / (1 - nu * nu) * np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]])

def _b_matrix(xi: float, eta: float, h: float) -> np.ndarray:
    """Strain-displacement matrix of a square Q4 element of side h at natural coordinates (xi, eta)."""
    dN = 0.25 * np.array([[-(1 - eta), (1 - eta), (1 + eta), -(1 + eta)],
                          [-(1 - xi), -(1 + xi), (1 + xi), (1 - xi)]]) * (2.0 / h)
    B = np.zeros((3, 8))
    B[0, 0::2] = dN[0]
    B[1, 1::2] = dN[1]
    B[2, 0::2] = dN[1]
    B[2, 1::2] = dN[0]
    return B

def element_stiffness(h: float, t: float, nu: float = NU) -> np.ndarray:
    """Unit-modulus stiffness of a square Q4 element (2 x 2 Gauss), thickness t."""
    D = d_matrix(1.0, nu)
    g = 1.0 / np.sqrt(3.0)
    K = np.zeros((8, 8))
    for xi in (-g, g):
        for eta in (-g, g):
            B = _b_matrix(xi, eta, h)
            K += B.T @ D @ B * (h * h / 4.0) * t
    return K

# ----------------------------------------------------------------------------------------------------------------
# Problem definition
# ----------------------------------------------------------------------------------------------------------------

@dataclass
class Problem:
    """A part profile on a grid, with fixed solid and void regions, supports and load cases."""
    name: str
    grid: Grid
    t: float                                   # plate thickness (mm)
    solid: np.ndarray                          # (nx, nz) bool: non-design material
    void: np.ndarray                           # (nx, nz) bool: non-design holes
    design: np.ndarray                         # (nx, nz) bool: free to optimise
    fixed_dofs: np.ndarray
    loads: np.ndarray                          # (n_dof, n_cases) static loads
    load_zone: np.ndarray                      # (nx, nz) bool: near loads or supports (excluded from peak stress)
    point_masses: List[Tuple[np.ndarray, float]] = field(default_factory = list)   # (node ids, mass in g) carried masses
    dynamic_factor: float = 2.0                # peak load / static load for strength and fatigue

    @property
    def n_dof(self) -> int:
        return 2 * self.grid.n_nodes

def ring_nodes(g: Grid, cx: float, cz: float, r_in: float, r_out: float) -> np.ndarray:
    x, z = g.node_xz
    d = np.hypot(x - cx, z - cz)
    return g.node(*np.nonzero((d >= r_in - 1e-9) & (d <= r_out + 1e-9)))

def add_force(f: np.ndarray, nodes: np.ndarray, fx: float, fz: float) -> None:
    if len(nodes) == 0:
        raise ValueError("no nodes to load")
    f[2 * nodes] += fx / len(nodes)
    f[2 * nodes + 1] += fz / len(nodes)

def add_wrench(f: np.ndarray, g: Grid, points: List[Tuple[float, float]], r_in: float, r_out: float,
               centre: Tuple[float, float], fx: float, fz: float, my: float) -> None:
    """Spread a force (fx, fz) and a couple my (positive turns +x towards +z) over the screw holes at `points`."""
    rs = [(px - centre[0], pz - centre[1]) for px, pz in points]
    s2 = sum(rx * rx + rz * rz for rx, rz in rs)
    for (px, pz), (rx, rz) in zip(points, rs):
        nodes = ring_nodes(g, px, pz, r_in, r_out)
        # couple: force perpendicular to the radius, magnitude my * r / sum(r^2), +x towards +z rotation
        cfx, cfz = (-rz * my / s2, rx * my / s2) if s2 > 0 else (0.0, 0.0)
        add_force(f, nodes, fx / len(points) + cfx, fz / len(points) + cfz)

# ----------------------------------------------------------------------------------------------------------------
# Print-aware properties and static analysis
# ----------------------------------------------------------------------------------------------------------------

def core_fraction(t: float, wall: float, infill: float) -> float:
    """Material fraction through the thickness away from in-plane edges: two skins plus infill."""
    skins = min(t, 2.0 * wall)
    return (skins + infill * (t - skins)) / t

def printed_fraction(mask: np.ndarray, h: float, t: float, wall: float, infill: float) -> np.ndarray:
    """Element material fraction of a binary design: 1 within `wall` of an in-plane edge, core fraction inside, 0 in voids."""
    # distance from each solid element centre to the nearest void, the pad makes the grid edge count as an edge
    inside = ndimage.distance_transform_edt(np.pad(mask, 1))[1:-1, 1:-1] * h
    frac = np.where(inside <= wall + 0.5 * h, 1.0, core_fraction(t, wall, infill))
    return np.where(mask, frac, 0.0)

def assemble(p: Problem, emod: np.ndarray) -> sp.csc_matrix:
    g = p.grid
    KE = element_stiffness(g.h, p.t)
    edof = g.edof()
    vals = (KE.ravel()[None, :] * emod.ravel()[:, None]).ravel()
    rows = np.repeat(edof, 8, axis=1).ravel()
    cols = np.tile(edof, (1, 8)).ravel()
    K = sp.coo_matrix((vals, (rows, cols)), shape = (p.n_dof, p.n_dof)).tocsc()
    return K

def solve(p: Problem, emod: np.ndarray, loads: Optional[np.ndarray] = None) -> np.ndarray:
    """Displacements (n_dof, n_cases). Elements with zero modulus get a tiny one so the system stays regular."""
    K = assemble(p, np.maximum(emod, 1e-9 * E_SOLID))
    free = np.setdiff1d(np.arange(p.n_dof), p.fixed_dofs)
    F = p.loads if loads is None else loads
    U = np.zeros_like(F)
    lu = spla.splu(K[free][:, free].tocsc())
    U[free] = lu.solve(np.ascontiguousarray(F[free]))
    return U

def von_mises_material(p: Problem, U: np.ndarray, E: float = E_SOLID) -> np.ndarray:
    """Von Mises stress in the material (solid modulus x strain) at element centres, (nx, nz, n_cases)."""
    g = p.grid
    B = _b_matrix(0.0, 0.0, g.h)
    D = d_matrix(E)
    ue = U[g.edof()]                                   # (n_el, 8, n_cases)
    s = np.einsum("ij,jk,ekc->eic", D, B, ue)          # (n_el, 3, n_cases)
    vm = np.sqrt(s[:, 0] ** 2 - s[:, 0] * s[:, 1] + s[:, 1] ** 2 + 3 * s[:, 2] ** 2)
    return vm.reshape(g.nx, g.nz, -1)

@dataclass
class Evaluation:
    name: str
    compliance: float          # sum over load cases of F.u (N.mm), static loads
    max_disp_mm: float         # largest displacement of a loaded node, static
    peak_stress_mpa: float     # peak material von Mises stress at the dynamic load, outside load/support zones (grid-dependent)
    p99_stress_mpa: float      # 99th percentile, a mesh-robust companion to the peak
    notch_stress_mpa: float    # largest stress averaged over a disc of TCD_RADIUS_MM: the value judged against fatigue
    notch_stress_1mm_mpa: float  # the same with a 1.0 mm radius (sensitivity)
    printed_mass_g: float
    solid_area_mm2: float
    perimeter_mm: float        # total in-plane edge length: each mm is printed as perimeters on every layer
    n_holes: int               # enclosed voids, each one a separate perimeter loop with its own seam and retractions
    min_member_mm: float       # thinnest solid member (twice the largest inscribed distance along its skeleton, minimum)
    first_freq_hz: Optional[float] = None

def _perimeter(mask: np.ndarray, h: float) -> float:
    m = np.pad(mask, 1).astype(int)
    edges = np.abs(np.diff(m, axis = 0)).sum() + np.abs(np.diff(m, axis = 1)).sum()
    return float(edges) * h

def _n_holes(mask: np.ndarray) -> int:
    lab, n = ndimage.label(~np.pad(mask, 1))
    return int(n - 1)                                   # the outside region is one label

def _min_member(mask: np.ndarray, h: float, design: np.ndarray) -> float:
    """Thinnest member in the design region: minimum of 2 x distance-to-void over the medial skeleton points."""
    dist = ndimage.distance_transform_edt(np.pad(mask, 1))[1:-1, 1:-1] * h
    # local maxima of the distance field approximate the medial axis
    mx = ndimage.maximum_filter(dist, size = 3)
    skel = mask & design & (dist >= mx - 1e-9) & (dist > 0)
    return float(2.0 * dist[skel].min()) if skel.any() else float("nan")

def averaged_stress(vm: np.ndarray, mask: np.ndarray, h: float, radius: float) -> np.ndarray:
    """Mean of the material stress over the solid elements within `radius` of each element (area method of the TCD)."""
    r = max(1, int(round(radius / h)))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = ((xx * xx + yy * yy) * h * h <= radius * radius + 1e-9).astype(float)
    s = ndimage.convolve(np.where(mask, vm, 0.0), disk, mode = "constant")
    n = ndimage.convolve(mask.astype(float), disk, mode = "constant")
    return np.where(mask, s / np.maximum(n, 1.0), 0.0)

def analyse(p: Problem, mask: np.ndarray, name: str, wall: float = 1.2, infill: float = 0.25,
            with_frequency: bool = True) -> Evaluation:
    g = p.grid
    frac = printed_fraction(mask, g.h, p.t, wall, infill)
    U = solve(p, E_SOLID * frac)
    comp = float(np.einsum("ic,ic->", p.loads, U))
    loaded = np.nonzero(np.abs(p.loads).sum(axis = 1))[0]
    disp = np.hypot(U[0::2], U[1::2])
    maxd = float(disp[loaded // 2].max())
    vm = von_mises_material(p, U * p.dynamic_factor).max(axis = 2)
    ok = mask & ~p.load_zone
    peak = float(vm[ok].max())
    p99 = float(np.percentile(vm[ok], 99))
    notch = float(averaged_stress(vm, mask, g.h, TCD_RADIUS_MM)[ok].max())
    notch1 = float(averaged_stress(vm, mask, g.h, 1.0)[ok].max())
    mass = float(frac.sum() * g.h * g.h * p.t * DENSITY)
    f1 = first_frequency(p, frac) if with_frequency else None
    return Evaluation(name, comp, maxd, peak, p99, notch, notch1, mass, float(mask.sum() * g.h * g.h), _perimeter(mask, g.h),
                      _n_holes(mask), _min_member(mask, g.h, p.design), f1)

def first_frequency(p: Problem, frac: np.ndarray) -> float:
    """Lowest in-plane natural frequency (Hz) with lumped structural mass plus the carried point masses."""
    g = p.grid
    K = assemble(p, np.maximum(E_SOLID * frac, 1e-9 * E_SOLID))          # N/mm
    m_el = frac.ravel() * g.h * g.h * p.t * DENSITY                         # g
    m_node = np.zeros(g.n_nodes)
    np.add.at(m_node, g.edof()[:, 0::2] // 2, np.repeat(m_el[:, None] / 4.0, 4, axis = 1))
    for nodes, mg in p.point_masses:
        m_node[nodes] += mg / len(nodes)
    m_node = np.maximum(m_node, 1e-9)
    M = np.repeat(m_node, 2) * 1e-3                                         # kg
    free = np.setdiff1d(np.arange(p.n_dof), p.fixed_dofs)
    Kf = K[free][:, free] * 1e3                                             # N/m
    Mf = sp.diags(M[free])
    w2 = spla.eigsh(Kf, k = 1, M = Mf, sigma = 0.0, which = "LM", return_eigenvectors = False)
    return float(np.sqrt(max(w2[0], 0.0)) / (2 * np.pi))

# ----------------------------------------------------------------------------------------------------------------
# SIMP
# ----------------------------------------------------------------------------------------------------------------

def _filter_matrix(g: Grid, rmin: float) -> Tuple[sp.csr_matrix, np.ndarray]:
    r = int(np.ceil(rmin / g.h))
    i, j = np.meshgrid(np.arange(g.nx), np.arange(g.nz), indexing = "ij")
    i, j = i.ravel(), j.ravel()
    rows, cols, vals = [], [], []
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            w = rmin - np.hypot(di, dj) * g.h
            if w <= 0:
                continue
            ii, jj = i + di, j + dj
            ok = (ii >= 0) & (ii < g.nx) & (jj >= 0) & (jj < g.nz)
            rows.append((i * g.nz + j)[ok])
            cols.append((ii * g.nz + jj)[ok])
            vals.append(np.full(ok.sum(), w))
    H = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape = (g.nx * g.nz,) * 2)
    return H, np.asarray(H.sum(axis = 1)).ravel()

def simp(p: Problem, volfrac: float, penal: float = 3.0, rmin: float = 1.5, iters: int = 120,
         move: float = 0.2, tol: float = 0.01) -> Tuple[np.ndarray, Dict[str, float]]:
    """
    Minimum compliance (sum over load cases) for a solid material volume fraction of the design region.

    Returns the filtered physical density field (nx, nz) with the non-design regions imposed, and a history summary.
    """
    g = p.grid
    design = p.design.ravel()
    solid = p.solid.ravel()
    x = np.where(design, volfrac, 0.0)
    x[solid] = 1.0
    H, Hs = _filter_matrix(g, rmin)
    KE = element_stiffness(g.h, p.t)
    edof = g.edof()
    free = np.setdiff1d(np.arange(p.n_dof), p.fixed_dofs)
    xphys = x.copy()
    hist = []
    for it in range(iters):
        emod = 1e-9 + xphys ** penal * (1.0 - 1e-9)
        K = assemble(p, (E_SOLID * emod).reshape(g.nx, g.nz))
        U = np.zeros_like(p.loads)
        U[free] = spla.splu(K[free][:, free].tocsc()).solve(np.ascontiguousarray(p.loads[free]))
        ue = U[edof]                                                       # (n_el, 8, n_cases)
        ce = np.einsum("eic,ij,ejc->e", ue, KE, ue) * E_SOLID              # element strain energy x2, summed
        c = float((emod * ce).sum())
        dc = -penal * xphys ** (penal - 1) * ce
        dv = np.ones_like(x)
        dc = H @ (dc / Hs)                                                 # density filter chain rule
        dv = H @ (dv / Hs)
        l1, l2 = 0.0, 1e12
        target = volfrac * design.sum()
        while (l2 - l1) / (l1 + l2 + 1e-30) > 1e-4:
            lm = 0.5 * (l1 + l2)
            xnew = np.clip(x * np.sqrt(np.maximum(-dc, 0) / (dv * lm)), np.maximum(0, x - move), np.minimum(1, x + move))
            xnew[~design] = x[~design]
            xp = (H @ xnew) / Hs
            xp[solid] = 1.0
            xp[p.void.ravel()] = 0.0
            if xp[design].sum() > target:
                l1 = lm
            else:
                l2 = lm
        change = float(np.abs(xnew - x).max())
        x, xphys = xnew, xp
        hist.append(c)
        if it > 20 and change < tol:
            break
    return xphys.reshape(g.nx, g.nz), {"iterations": len(hist), "compliance_solid": hist[-1]}

def threshold(p: Problem, xphys: np.ndarray, level: float = 0.5) -> np.ndarray:
    """Binary design from a density field, with the non-design regions imposed and loose islands removed."""
    m = (xphys >= level) | p.solid
    m &= ~p.void
    lab, n = ndimage.label(m)
    if n > 1:                                          # keep only the piece connected to the supports
        sizes = ndimage.sum(m, lab, range(1, n + 1))
        m = lab == (1 + int(np.argmax(sizes)))
    return m

def fillet(mask: np.ndarray, h: float, radius: float, keep_void: np.ndarray) -> np.ndarray:
    """Round the concave corners of a design with a morphological closing, then re-open the non-design holes."""
    r = int(round(radius / h))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = (xx * xx + yy * yy) <= r * r
    m = ndimage.binary_closing(np.pad(mask, r + 1), structure = disk)[r + 1:-(r + 1), r + 1:-(r + 1)]
    return m & ~keep_void