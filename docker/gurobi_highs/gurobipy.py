"""Stand-in for the few gurobipy names that cvxpy's GUROBI interface uses, solved with HiGHS.

This is NOT Gurobi. It lets the unmodified task_alloc_solver.py (cvxpy, solver=cp.GUROBI)
run without a Gurobi licence. Put this folder on PYTHONPATH only when the real gurobipy
is not wanted. Linear and mixed-integer linear problems only.

MIPGap, TimeLimit, OutputFlag and variable start values are passed on to HiGHS. As in
Gurobi, letter case and underscores in parameter names are ignored (TIME_LIMIT = TimeLimit).
Integer variables are returned as exact integers, because the caller tests `x.value == 1`.

Environment: HIGHS_THREADS (default 1), MILP_LOG (file that gets one JSON line per solve).
"""
import json
import os

import highspy
import numpy as np
import scipy.sparse as sp

__version__ = "0.0 (HiGHS stand-in)"


class GurobiError(Exception):
    pass


class GRB:
    INFINITY = 1e100
    UNDEFINED = 1e101
    BINARY = "B"
    INTEGER = "I"
    CONTINUOUS = "C"
    EQUAL = "="
    LESS_EQUAL = "<"
    # status codes of Gurobi
    OPTIMAL = 2
    INFEASIBLE = 3
    INF_OR_UNBD = 4
    UNBOUNDED = 5
    TIME_LIMIT = 9
    NUMERIC = 12


class Var:
    def __init__(self, obj, vtype, lb, ub):
        self.obj, self.vtype = float(obj), vtype
        self.lb, self.ub = lb, ub
        self.start = GRB.UNDEFINED
        self._x = None

    @property
    def X(self):
        if self._x is None:
            raise GurobiError("no solution available")
        return self._x


class Model:
    # Accepted and without effect on a linear problem solved by HiGHS.
    NO_EFFECT = ("qcpdual", "dualreductions")

    def __init__(self, name="", env=None):
        self.name, self.env = name, env
        self.vars, self.blocks, self.offset = [], [], 0.0
        self.params = {"mipgap": 1e-4, "timelimit": None, "outputflag": 0}
        self.Status = 1
        self.SolCount = 0
        self.Runtime = 0.0
        self.ObjVal = self.ObjBound = None

    @property
    def solCount(self):
        return self.SolCount

    @property
    def objVal(self):
        return self.ObjVal

    def setParam(self, name, value):
        key = name.lower().replace("_", "")
        if key in self.params:
            self.params[key] = value
        elif key not in self.NO_EFFECT:
            raise GurobiError("parameter not supported by the stand-in: " + name)

    def addVar(self, lb=0.0, ub=GRB.INFINITY, obj=0.0, vtype=GRB.CONTINUOUS, name=""):
        var = Var(obj, vtype, lb, ub)
        self.vars.append(var)
        return var

    def addVars(self, count, lb, ub, vtype):
        return {i: self.addVar(lb=lb[i], ub=ub[i], vtype=vtype[i]) for i in range(count)}

    def getVars(self):
        return list(self.vars)

    def getConstrs(self):
        return [None] * sum(b[2].size for b in self.blocks)

    def setMObjective(self, quadratic, linear, constant):
        if sp.coo_matrix(quadratic).count_nonzero():
            raise GurobiError("quadratic objectives are not supported by the stand-in")
        for var, cost in zip(self.vars, np.asarray(linear, dtype=float).ravel()):
            var.obj = float(cost)
        self.offset = float(constant)

    def update(self):
        """Nothing is buffered."""

    def addMConstr(self, matrix, variables, sense, rhs):
        if variables is not None:
            raise GurobiError("only variables=None is supported")
        if sense not in (GRB.EQUAL, GRB.LESS_EQUAL):
            raise GurobiError("sense not supported")
        rhs = np.asarray(rhs, dtype=float)
        self.blocks.append((sp.csr_matrix(matrix), sense, rhs))
        return np.arange(rhs.size)

    def optimize(self):
        count = len(self.vars)
        matrix = sp.vstack([b[0] for b in self.blocks], format="csr")
        upper = np.concatenate([b[2] for b in self.blocks])
        lower = np.concatenate([
            b[2] if b[1] == GRB.EQUAL else np.full(b[2].size, -highspy.kHighsInf)
            for b in self.blocks])
        whole = np.array([v.vtype != GRB.CONTINUOUS for v in self.vars])
        binary = np.array([v.vtype == GRB.BINARY for v in self.vars])
        var_lo = np.array([v.lb for v in self.vars], dtype=float)
        var_up = np.array([v.ub for v in self.vars], dtype=float)
        var_lo[var_lo <= -GRB.INFINITY] = -highspy.kHighsInf
        var_up[var_up >= GRB.INFINITY] = highspy.kHighsInf
        var_lo[binary] = np.maximum(var_lo[binary], 0.0)
        var_up[binary] = np.minimum(var_up[binary], 1.0)

        lp = highspy.HighsLp()
        lp.num_col_, lp.num_row_ = count, matrix.shape[0]
        lp.col_cost_ = np.array([v.obj for v in self.vars])
        lp.col_lower_, lp.col_upper_ = var_lo, var_up
        lp.offset_ = self.offset
        lp.row_lower_, lp.row_upper_ = lower, upper
        lp.a_matrix_.format_ = highspy.MatrixFormat.kRowwise
        lp.a_matrix_.start_ = matrix.indptr
        lp.a_matrix_.index_ = matrix.indices
        lp.a_matrix_.value_ = matrix.data
        lp.integrality_ = [
            highspy.HighsVarType.kInteger if w else highspy.HighsVarType.kContinuous
            for w in whole]

        solver = highspy.Highs()
        solver.setOptionValue("output_flag", bool(self.params["outputflag"]))
        solver.setOptionValue("threads", int(os.environ.get("HIGHS_THREADS", "1")))
        solver.setOptionValue("mip_rel_gap", float(self.params["mipgap"]))
        if self.params["timelimit"] is not None:
            solver.setOptionValue("time_limit", float(self.params["timelimit"]))
        solver.passModel(lp)
        starts = [v.start for v in self.vars]
        if all(s is not None and abs(s) < GRB.INFINITY for s in starts):
            start = highspy.HighsSolution()
            start.col_value = [float(s) for s in starts]
            solver.setSolution(start)
        solver.run()

        info = solver.getInfo()
        code = {
            highspy.HighsModelStatus.kOptimal: GRB.OPTIMAL,
            highspy.HighsModelStatus.kInfeasible: GRB.INFEASIBLE,
            highspy.HighsModelStatus.kUnboundedOrInfeasible: GRB.INF_OR_UNBD,
            highspy.HighsModelStatus.kUnbounded: GRB.UNBOUNDED,
            highspy.HighsModelStatus.kTimeLimit: GRB.TIME_LIMIT,
        }
        self.Status = code.get(solver.getModelStatus(), GRB.NUMERIC)
        self.Runtime = solver.getRunTime()
        found = (info.primal_solution_status == 2
                 and self.Status in (GRB.OPTIMAL, GRB.TIME_LIMIT))
        self.SolCount = int(found)
        rounding = violation = None
        if found:
            raw = np.array(solver.getSolution().col_value)
            values = np.where(whole, np.round(raw), raw)
            rounding = float(np.abs(values - raw).max())
            rows = matrix @ values
            violation = float(max((rows - upper).max(), (lower - rows).max(), 0.0))
            for var, value in zip(self.vars, values):
                var._x = float(value)
            self.ObjVal = info.objective_function_value
            self.ObjBound = info.mip_dual_bound
        self._log(rounding, violation)

    def _log(self, rounding, violation):
        path = os.environ.get("MILP_LOG")
        if path:
            with open(path, "a", encoding="utf-8") as log:
                log.write(json.dumps({
                    "status": self.Status, "seconds": self.Runtime, "objective": self.ObjVal,
                    "bound": self.ObjBound, "gap_asked": self.params["mipgap"],
                    "cols": len(self.vars), "rows": sum(b[2].size for b in self.blocks),
                    "largest_rounding": rounding, "largest_violation": violation}) + "\n")
