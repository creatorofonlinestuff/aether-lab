/**
 * Dense linear algebra primitives shared by the astrodynamics solvers.
 *
 * Leaf module with no astrodynamics imports: Gauss-Jordan elimination with
 * partial pivoting, matrix inversion, matrix multiplication and matrix-vector
 * products. Keeping these here prevents solver modules from importing each
 * other just to reach a numerical helper.
 */

// ---------------------------------------------------------------------------
// Linear algebra helpers
// ---------------------------------------------------------------------------

export function solveLinearSystem(matrix: number[][], b: number[]): number[] | null {
  const n = b.length;
  const m = matrix.map((row, i) => [...row.slice(0, n), b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) pivot = row;
    if (Math.abs(m[pivot][col]) < 1e-18) return null;
    [m[col], m[pivot]] = [m[pivot], m[col]];
    const p = m[col][col];
    for (let j = col; j <= n; j++) m[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = m[row][col];
      if (factor === 0) continue;
      for (let j = col; j <= n; j++) m[row][j] -= factor * m[col][j];
    }
  }
  return m.map((row) => row[n]);
}

/** Gauss-Jordan inverse with partial pivoting. */
export function invertMatrix(M: number[][]): number[][] | null {
  const n = M.length;
  const columns: number[][] = [];
  for (let col = 0; col < n; col++) {
    const solution = solveLinearSystem(M, Array.from({ length: n }, (_, row) => (row === col ? 1 : 0)));
    if (!solution) return null;
    columns.push(solution);
  }
  return Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => columns[j][i]));
}

export function matMul(A: number[][], B: number[][]): number[][] {
  const out = A.map(() => B[0].map(() => 0));
  for (let i = 0; i < A.length; i++)
    for (let k = 0; k < B.length; k++) {
      const a = A[i][k];
      if (a === 0) continue;
      for (let j = 0; j < B[0].length; j++) out[i][j] += a * B[k][j];
    }
  return out;
}

export function matVec(A: number[][], v: number[]): number[] {
  return A.map((row) => row.reduce((sum, value, j) => sum + value * v[j], 0));
}
