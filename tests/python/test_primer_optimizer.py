from __future__ import annotations

import importlib.util
import math
from pathlib import Path

MODULE_PATH = Path(__file__).resolve().parents[2] / "api" / "py" / "primer_optimizer.py"
spec = importlib.util.spec_from_file_location("primer_optimizer", MODULE_PATH)
assert spec and spec.loader
primer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(primer)


def test_square_solution_is_recovered():
    A = [[1.0 if i == j else 0.0 for j in range(6)] for i in range(6)]
    b = [1.0, -2.0, 3.0, 0.5, -1.0, 0.25]
    solution = primer.solve_l1(A, b)
    assert solution is not None
    assert abs(solution["cost"] - sum(abs(value) for value in b)) < 1e-10
    for actual, expected in zip(solution["u"], b):
        assert abs(actual - expected) < 1e-10


def test_redundant_columns_never_beat_triangle_bound():
    A = [[1.0 if i == j else 0.0 for j in range(6)] * 2 for i in range(6)]
    b = [1.0, -2.0, 3.0, 0.5, -1.0, 0.25]
    solution = primer.solve_l1(A, b)
    assert solution is not None
    assert abs(solution["cost"] - sum(abs(value) for value in b)) < 1e-8


def test_rank_deficient_sparse_optimum():
    solution = primer.solve_l1([[1.0, 1.0, 1.0], [0.0, 1.0, 1.0]], [1.0, 0.0])
    assert solution is not None
    assert abs(solution["cost"] - 1.0) < 1e-8
    assert abs(solution["u"][0] - 1.0) < 1e-8


def test_dual_certificate_bounds_every_column():
    A = [[2.0, -1.0, 0.5, 1.0], [0.0, 1.0, -2.0, 0.5], [1.0, 0.5, 1.0, -1.0]]
    reference = [1.0, -1.0, 0.5, 2.0]
    b = [sum(A[i][j] * reference[j] for j in range(4)) for i in range(3)]
    solution = primer.solve_l1(A, b)
    assert solution is not None
    for j in range(len(A[0])):
        projection = sum(A[i][j] * solution["dual"][i] for i in range(len(A)))
        assert abs(projection) <= 1 + 1e-7
    for k, index in enumerate(solution["support"]):
        assert abs(solution["u"][index]) > 0


def test_run_optimizer_validates_payload():
    result = primer.run_optimizer({"A": [[1.0, 0.0], [0.0, 1.0]], "b": [2.0, -3.0]})
    assert result["feasible"]
    assert abs(result["cost"] - 5.0) < 1e-10
    assert result["residualNorm"] < 1e-10
    try:
        primer.run_optimizer({"A": [[1.0]], "b": [1.0, 2.0]})
    except ValueError:
        pass
    else:
        raise AssertionError("expected ValueError for mismatched b")
