"""Result export ("physforge.result" 1.2.0) and the command-line interface.

Tiny cases with a handful of iterations: convergence is not required, only
the file format and the consistency between files and the in-memory result.
"""
import copy
import csv
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

import numpy as np  # noqa: E402

from physforge.core.case import load_case, save_case, stamp  # noqa: E402
from physforge.physics.cfd import post  # noqa: E402
from physforge.physics.cfd.export import export_result  # noqa: E402
from physforge.physics.cfd.module import template_cases  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402

MAIN_PY = os.path.join(APP_DIR, "main.py")
AXES = "xyz"


def tiny_channel_2d(name="tiny_channel", iters=30):
    case = copy.deepcopy(template_cases()["channel"][1])
    case["name"] = name
    case["mesh"]["cells"] = [12, 6]
    case["solver"]["max_iterations"] = iters
    return case


def tiny_duct_3d(name="tiny_duct", iters=30):
    case = copy.deepcopy(template_cases()["duct3d"][1])
    case["name"] = name
    case["mesh"]["cells"] = [6, 4, 3]
    case["solver"]["max_iterations"] = iters
    return case


def tiny_block_2d(name="tiny_block", iters=20):
    case = copy.deepcopy(template_cases()["block"][1])
    case["name"] = name
    case["mesh"]["cells"] = [25, 10]
    case["solver"]["max_iterations"] = iters
    return case


def tiny_turbulent(dim, name, iters=5):
    if dim == 2:
        case = copy.deepcopy(template_cases()["turbulent_channel"][1])
        case["mesh"]["cells"] = [8, 8]
    else:
        case = tiny_duct_3d(name, iters)
        case["model"]["turbulence"] = "k-omega-sst"
    case["name"] = name
    case["solver"]["max_iterations"] = iters
    return case


def solve(case):
    return FlowSolver(case).run()


def read_csv(path):
    """Return (comment lines without '# ', header list, rows as lists of str)."""
    text = Path(path).read_text(encoding="utf-8")
    lines = text.splitlines()
    meta = []
    k = 0
    while k < len(lines) and lines[k].startswith("#"):
        meta.append(lines[k][1:].strip())
        k += 1
    body = list(csv.reader(io.StringIO("\n".join(lines[k:]))))
    return meta, body[0], body[1:]


def flat_index(idx, shape):
    """x-fastest flat index: i + nx*j (+ nx*ny*k)."""
    out = 0
    stride = 1
    for a, i in enumerate(idx):
        out += i * stride
        stride *= shape[a]
    return out


class ExportFormatMixin:
    """Shared checks; subclasses set make_case()."""

    case = None
    res = None
    tmp = None
    files = None
    doc = None

    @classmethod
    def make_case(cls):
        raise NotImplementedError

    @classmethod
    def setUpClass(cls):
        cls.case = cls.make_case()
        cls.res = solve(cls.case)
        cls._td = tempfile.TemporaryDirectory()
        cls.tmp = Path(cls._td.name)
        cls.files = export_result(cls.case, cls.res, cls.tmp)
        cls.name = cls.case["name"]
        cls.doc = json.loads((cls.tmp / f"{cls.name}.result.json").read_text(encoding="utf-8"))

    @classmethod
    def tearDownClass(cls):
        cls._td.cleanup()

    # ------------------------------------------------------------------
    def test_files_written(self):
        n = self.name
        expected = {f"{n}.result.json", f"{n}.cells.csv", f"{n}.walls.csv", f"{n}.residuals.csv", f"{n}.case.json"}
        extra = {"obstacles_csv": f"{n}.obstacles.csv"} if self.res.solid.any() else {}
        self.assertEqual({p.name for p in self.files}, expected | set(extra.values()))
        for p in self.files:
            self.assertTrue(p.exists(), p)
        self.assertEqual(self.doc["files"], {"cells_csv": f"{n}.cells.csv", "walls_csv": f"{n}.walls.csv",
                                             "residuals_csv": f"{n}.residuals.csv", "case_json": f"{n}.case.json", **extra})

    def test_obstacle_file_adds_up_to_the_reported_force(self):
        if not self.res.solid.any():
            self.skipTest("no obstacle")
        with open(next(p for p in self.files if p.name.endswith(".obstacles.csv")), encoding="utf-8") as fh:
            rows = list(csv.DictReader(line for line in fh if not line.startswith("#")))
        force = [sum((float(r["pressure"]) * float(r[f"n{a}"]) + float(r[f"tau_{a}"])) * float(r["area"]) for r in rows) for a in AXES[:self.res.grid.dim]]
        np.testing.assert_allclose(force, self.doc["derived"]["obstacles"]["force_total"], rtol=1e-6, atol=1e-12)

    def test_header(self):
        d = self.doc
        self.assertEqual(d["format"], "physforge.result")
        self.assertEqual(d["format_version"], "1.2.0")
        self.assertEqual(d["units"]["system"], "SI")
        cs = d["coordinate_system"]
        self.assertEqual(cs["handedness"], "right")
        self.assertEqual(cs["type"], "cartesian")
        dim = self.res.grid.dim
        self.assertEqual(cs["axes"], list(AXES[:dim]))
        self.assertEqual(cs["domain_min"], self.res.grid.origin)
        self.assertEqual(d["case_name"], self.name)
        self.assertEqual(d["generator"]["name"], "PhysForge")
        self.assertIn("created_utc", d)

    def test_grid(self):
        g = self.res.grid
        gi = self.doc["grid"]
        self.assertEqual(gi["dimension"], g.dim)
        self.assertEqual(gi["cells"], list(g.n))
        self.assertEqual(gi["cell_count"], int(np.prod(g.n)))
        for a in range(g.dim):
            faces = gi[f"{AXES[a]}_faces"]
            centres = gi[f"{AXES[a]}_centers"]
            self.assertEqual(len(faces), g.n[a] + 1)
            self.assertEqual(len(centres), g.n[a])
            np.testing.assert_allclose(faces, g.xf[a], rtol=1e-11, atol=1e-15)
            np.testing.assert_allclose(centres, g.xc[a], rtol=1e-11, atol=1e-15)
            self.assertTrue(np.all(np.diff(faces) > 0))
        self.assertTrue(gi["index_order"].startswith("x fastest"))

    def test_field_lengths(self):
        ncell = self.doc["grid"]["cell_count"]
        fields = self.doc["fields"]
        self.assertEqual(fields["location"], "cell_center")
        names = [k for k in fields if k not in ("location", "info")]
        expected = ["solid"] + ["u", "v", "w"][: self.res.grid.dim] + ["p", "speed", "vorticity"]
        if self.res.k is not None:
            expected += ["k", "omega", "nu_t"]
        self.assertEqual(sorted(names), sorted(expected))
        for k in names:
            self.assertEqual(len(fields[k]), ncell, k)
            self.assertIn(k, fields["info"])
            self.assertIn("unit", fields["info"][k])

    def test_x_fastest_ordering(self):
        g = self.res.grid
        uc = post.cell_velocity(self.res)
        fields = self.doc["fields"]
        for d in range(g.dim):
            name = "uvw"[d]
            flat = np.asarray(fields[name])
            for idx in np.ndindex(*g.n):  # values are written with 9 significant digits
                self.assertAlmostEqual(flat[flat_index(idx, g.n)], uc[d][idx],
                                       delta=1e-8 * abs(uc[d][idx]) + 1e-300, msg=f"{name}{idx}")
        p = np.asarray(fields["p"])
        for idx in np.ndindex(*g.n):
            self.assertAlmostEqual(p[flat_index(idx, g.n)], self.res.p[idx],
                                   delta=1e-8 * abs(self.res.p[idx]) + 1e-300)
        # explicit formula for one cell
        i, j = g.n[0] - 1, 1
        k = (g.n[2] - 1) if g.dim == 3 else 0
        nx, ny = g.n[0], g.n[1]
        cell = (i, j, k)[: g.dim]
        self.assertAlmostEqual(fields["u"][i + nx * j + nx * ny * k], uc[0][cell], delta=1e-8 * abs(uc[0][cell]))

    def test_face_velocity(self):
        g = self.res.grid
        fv = self.doc["face_velocity"]
        for d in range(g.dim):
            key = f"{AXES[d]}_faces_{'uvw'[d]}"
            shape = [g.n[a] + (1 if a == d else 0) for a in range(g.dim)]
            self.assertEqual(fv[key]["shape"], shape)
            vals = np.asarray(fv[key]["values"])
            self.assertEqual(len(vals), int(np.prod(shape)))
            np.testing.assert_allclose(vals.reshape(shape, order="F"), self.res.U[d], rtol=1e-8, atol=1e-300)

    def test_solid_mask(self):
        solid = np.asarray(self.doc["fields"]["solid"])
        self.assertTrue(set(solid.tolist()) <= {0, 1})
        np.testing.assert_array_equal(solid.reshape(self.res.grid.n, order="F"), self.res.solid.astype(int))

    def test_derived(self):
        der = self.doc["derived"]
        mf = der["mass_flow"]
        open_sides = {s for s, bc in self.res.bcs.items() if bc["type"] in ("velocity_inlet", "pressure_outlet")}
        self.assertEqual(set(mf), open_sides)
        if "xmin" in mf and self.res.bcs["xmin"]["type"] == "velocity_inlet":
            self.assertLess(mf["xmin"], 0.0)              # entering = negative
            self.assertGreater(mf["xmax"], 0.0)           # leaving = positive
            self.assertAlmostEqual(sum(mf.values()) / abs(mf["xmin"]), 0.0, delta=1e-6)
        inlets = [s for s, bc in self.res.bcs.items() if bc["type"] == "velocity_inlet"]
        outlets = [s for s, bc in self.res.bcs.items() if bc["type"] == "pressure_outlet"]
        if inlets and outlets:
            self.assertIsInstance(der["pressure_drop"], float)
        for side, w in der["walls"].items():
            self.assertEqual(self.res.bcs[side]["type"] in ("wall", "moving_wall"), True)
            for key in ("force_pressure", "force_viscous", "force_total"):
                self.assertEqual(len(w[key]), self.res.grid.dim)
            np.testing.assert_allclose(np.add(w["force_pressure"], w["force_viscous"]), w["force_total"])

    def test_wall_force_sign_convention(self):
        """Forces are exerted BY the fluid ON the wall: pressure pushes along the outward normal."""
        g = self.res.grid
        if self.res.bcs["ymin"]["type"] != "wall":
            self.skipTest("no ymin wall")
        w = self.doc["derived"]["walls"]["ymin"]
        area = np.multiply.outer(g.dx[0], g.dx[2]) if g.dim == 3 else g.dx[0]  # face areas of the ymin side
        sl = (slice(None), 0) + ((slice(None),) if g.dim == 3 else ())
        p_first = self.res.p[sl]
        fy = -float((p_first * area).sum())   # outward normal of ymin is -y
        self.assertAlmostEqual(w["force_pressure"][1], fy, delta=1e-9 * max(1.0, abs(fy)))
        # stream along +x drags the stationary wall in +x
        self.assertGreater(w["force_viscous"][0], 0.0)

    def test_cells_csv(self):
        g = self.res.grid
        meta, header, rows = read_csv(self.tmp / f"{self.name}.cells.csv")
        self.assertTrue(meta[0].startswith("format=physforge.result.cells"))
        self.assertIn("format_version=1.2.0", meta)
        self.assertTrue(any(m.startswith("order=x fastest") for m in meta), meta)
        self.assertTrue(any(m.startswith("units=SI") for m in meta), meta)
        idx_cols = ["ix", "iy", "iz"][: g.dim]
        coord_cols = list(AXES[: g.dim])
        vel_cols = ["u", "v", "w"][: g.dim]
        self.assertEqual(header[: 3 * g.dim + 1], idx_cols + coord_cols + vel_cols + ["p"])
        self.assertEqual(header[3 * g.dim + 1: 3 * g.dim + 3], ["speed", "vorticity"])
        self.assertEqual(header[-1], "solid")
        self.assertEqual(len(rows), g.ncells)
        uc = post.cell_velocity(self.res)
        centres = g.cell_centres()
        for n, row in enumerate(rows):
            self.assertEqual(len(row), len(header))
            idx = tuple(int(row[a]) for a in range(g.dim))
            self.assertEqual(flat_index(idx, g.n), n)  # x fastest
            for a in range(g.dim):
                self.assertAlmostEqual(float(row[g.dim + a]), centres[a][idx], delta=1e-8 * abs(centres[a][idx]))
            self.assertAlmostEqual(float(row[2 * g.dim]), uc[0][idx], delta=1e-8 * abs(uc[0][idx]) + 1e-300)

    def test_walls_csv(self):
        g = self.res.grid
        meta, header, rows = read_csv(self.tmp / f"{self.name}.walls.csv")
        self.assertTrue(meta[0].startswith("format=physforge.result.walls"))
        self.assertIn("format_version=1.2.0", meta)
        expected = (["side"] + list(AXES[: g.dim]) + ["area"] + [f"n{a}" for a in AXES[: g.dim]] + ["pressure"]
                    + [f"tau_{a}" for a in AXES[: g.dim]] + ["yplus"])
        self.assertEqual(header, expected)
        walls = [s for s, bc in self.res.bcs.items() if bc["type"] in ("wall", "moving_wall")]
        nfaces = 0
        for s in walls:
            a = AXES.index(s[0])
            nfaces += int(np.prod([g.n[b] for b in range(g.dim) if b != a]))
        self.assertEqual(len(rows), nfaces)
        self.assertEqual({r[0] for r in rows}, set(walls))

    def test_residuals_csv(self):
        meta, header, rows = read_csv(self.tmp / f"{self.name}.residuals.csv")
        self.assertTrue(meta[0].startswith("format=physforge.result.residuals"))
        self.assertEqual(header, ["iteration"] + self.res.residual_names)
        self.assertEqual(len(rows), self.res.iterations)
        self.assertEqual([int(r[0]) for r in rows], list(range(1, self.res.iterations + 1)))

    def test_case_json_round_trip(self):
        back = load_case(self.tmp / f"{self.name}.case.json")
        self.assertEqual(back, stamp(self.case))
        self.assertEqual(self.doc["case"], json.loads(json.dumps(self.case)))

    def test_convergence_block(self):
        c = self.doc["convergence"]
        self.assertEqual(c["iterations"], self.res.iterations)
        self.assertEqual(c["converged"], self.res.converged)
        self.assertEqual(set(c["final_residuals"]), set(self.res.residual_names))


class Export2D(ExportFormatMixin, unittest.TestCase):
    @classmethod
    def make_case(cls):
        return tiny_channel_2d()


class Export3D(ExportFormatMixin, unittest.TestCase):
    @classmethod
    def make_case(cls):
        return tiny_duct_3d()


class Export2DObstacle(ExportFormatMixin, unittest.TestCase):
    @classmethod
    def make_case(cls):
        return tiny_block_2d()

    def test_obstacle_fields(self):
        self.assertTrue(self.res.solid.any())
        fields = self.doc["fields"]
        solid = np.asarray(fields["solid"], dtype=bool)
        for k in ("u", "v", "p", "speed", "vorticity"):
            self.assertTrue(np.all(np.asarray(fields[k])[solid] == 0.0), k)
        ob = self.doc["derived"]["obstacles"]
        self.assertIsNotNone(ob)
        self.assertEqual(len(ob["force_total"]), 2)
        self.assertGreater(ob["force_total"][0], 0.0)  # drag points downstream (+x)


class ExportOptions(unittest.TestCase):
    def test_json_only_and_no_faces(self):
        case = tiny_channel_2d("json_only", iters=3)
        res = solve(case)
        with tempfile.TemporaryDirectory() as tmp:
            files = export_result(case, res, tmp, formats=("json",), include_faces=False)
            self.assertEqual({p.name for p in files}, {"json_only.result.json", "json_only.case.json"})
            doc = json.loads((Path(tmp) / "json_only.result.json").read_text(encoding="utf-8"))
        self.assertNotIn("face_velocity", doc)
        self.assertEqual(doc["files"], {"case_json": "json_only.case.json"})

    def test_csv_only(self):
        case = tiny_channel_2d("csv_only", iters=3)
        res = solve(case)
        with tempfile.TemporaryDirectory() as tmp:
            files = export_result(case, res, tmp, formats=("csv",))
            names = {p.name for p in files}
        self.assertNotIn("csv_only.result.json", names)
        self.assertIn("csv_only.cells.csv", names)

    def test_turbulent_fields_2d(self):
        case = tiny_turbulent(2, "turb2d")
        res = solve(case)
        with tempfile.TemporaryDirectory() as tmp:
            export_result(case, res, tmp)
            doc = json.loads((Path(tmp) / "turb2d.result.json").read_text(encoding="utf-8"))
            _meta, header, rows = read_csv(Path(tmp) / "turb2d.cells.csv")
        for k in ("k", "omega", "nu_t"):
            self.assertEqual(len(doc["fields"][k]), res.grid.ncells)
        np.testing.assert_allclose(np.asarray(doc["fields"]["nu_t"]).reshape(res.grid.n, order="F"),
                                   res.mu_t / res.rho, rtol=1e-8, atol=1e-300)
        self.assertEqual(len(header), len(set(header)), header)
        self.assertEqual(len(rows), res.grid.ncells)

    def test_result_json_is_strict_json_with_nonfinite_values(self):
        """A run that diverges to NaN is still exported; the file must stay standard JSON (RFC 8259)
        so strict readers such as nlohmann::json can open it (e.g. NaN -> null)."""
        case = tiny_channel_2d("nan_case", iters=2)
        res = solve(case)
        res.U[0][3, 2] = float("nan")  # what a NaN divergence leaves behind
        res.diverged = True

        def reject(token):
            raise ValueError(f"non-standard JSON constant {token}")

        with tempfile.TemporaryDirectory() as tmp:
            export_result(case, res, tmp)
            text = (Path(tmp) / "nan_case.result.json").read_text(encoding="utf-8")
        json.loads(text, parse_constant=reject)

    def test_turbulent_cells_csv_unique_columns_3d(self):
        case = tiny_turbulent(3, "turb3d")
        res = solve(case)
        with tempfile.TemporaryDirectory() as tmp:
            export_result(case, res, tmp)
            _meta, header, _rows = read_csv(Path(tmp) / "turb3d.cells.csv")
        # index columns are ix,iy,iz so the turbulent k column is unique
        self.assertEqual(len(header), len(set(header)), header)


def run_cli(*args, timeout=300):
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    return subprocess.run([sys.executable, MAIN_PY, *args], capture_output=True, timeout=timeout,
                          cwd=APP_DIR, env=env)


def _decode(b):
    return b.decode("utf-8", errors="replace")


class CommandLine(unittest.TestCase):
    def test_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            case_path = save_case(tiny_channel_2d("cli_run", iters=20), tmp / "cli_run.json")
            out = tmp / "out"
            p = run_cli("run", str(case_path), "-o", str(out), "-q")
            msg = _decode(p.stdout) + _decode(p.stderr)
            self.assertIn(p.returncode, (0, 1), msg)
            for suffix in ("result.json", "cells.csv", "walls.csv", "residuals.csv", "case.json"):
                self.assertTrue((out / f"cli_run.{suffix}").exists(), suffix + "\n" + msg)
            doc = json.loads((out / "cli_run.result.json").read_text(encoding="utf-8"))
            self.assertEqual(doc["format"], "physforge.result")
            self.assertEqual(doc["convergence"]["converged"], p.returncode == 0)
            if p.returncode == 1:  # not converged -> stopped at max_iterations
                self.assertEqual(doc["convergence"]["iterations"], 20)

    def test_run_invalid_case_returns_2(self):
        with tempfile.TemporaryDirectory() as tmp:
            case = tiny_channel_2d("bad", iters=5)
            case["boundaries"]["xmax"] = {"type": "wall"}
            case_path = save_case(case, Path(tmp) / "bad.json")
            p = run_cli("run", str(case_path), "-o", str(Path(tmp) / "o"), "-q")
            self.assertEqual(p.returncode, 2, _decode(p.stdout) + _decode(p.stderr))
            self.assertFalse((Path(tmp) / "o").exists())

    def test_batch_sweep(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            save_case(tiny_channel_2d("sweep", iters=10), tmp / "base.json")
            spec = {"format": "physforge.batch", "format_version": "1.0", "base_case": "base.json",
                    "sweep": {"boundaries.xmin.speed": [0.05, 0.1]}}
            bpath = tmp / "batch.json"
            bpath.write_text(json.dumps(spec), encoding="utf-8")
            out = tmp / "bout"
            p = run_cli("batch", str(bpath), "-o", str(out))
            msg = _decode(p.stdout) + _decode(p.stderr)
            self.assertIn(p.returncode, (0, 1), msg)
            summary = out / "batch_summary.csv"
            self.assertTrue(summary.exists(), msg)
            with summary.open(encoding="utf-8", newline="") as fh:
                rows = list(csv.reader(fh))
            self.assertEqual(rows[0], ["name", "status", "iterations", "elapsed_s", "max_speed", "pressure_drop",
                                       "message"])
            self.assertEqual(len(rows), 3, rows)
            names = sorted(r[0] for r in rows[1:])
            self.assertEqual(names, ["sweep_speed_0.05", "sweep_speed_0.1"])
            for r in rows[1:]:
                self.assertIn(r[1], ("converged", "not_converged"), r)
                self.assertTrue((out / f"{r[0]}.result.json").exists())
            js = json.loads((out / "batch_summary.json").read_text(encoding="utf-8"))
            self.assertEqual(js["format"], "physforge.batch_summary")
            self.assertEqual(len(js["runs"]), 2)

    def test_validate_and_templates(self):
        p = run_cli("templates")
        self.assertEqual(p.returncode, 0, _decode(p.stderr))
        self.assertIn("cavity", _decode(p.stdout))
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "cav.json"
            p = run_cli("new", "cavity", "-o", str(target))
            self.assertEqual(p.returncode, 0, _decode(p.stderr))
            self.assertEqual(load_case(target)["name"], "cavity_re100")
            p = run_cli("validate", str(target))
            self.assertEqual(p.returncode, 0, _decode(p.stdout) + _decode(p.stderr))


if __name__ == "__main__":
    unittest.main(verbosity=2)
