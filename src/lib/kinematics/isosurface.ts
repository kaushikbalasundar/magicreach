import type { Vec3, WorkspaceSample } from "./types";

export interface IsoSurfaceMeshData {
  /** Flat vertex positions in ROS Z-up meters: [x0, y0, z0, x1, y1, z1, ...]. */
  positions: Float32Array;
  /** Per-vertex local reachability value (0..100) for smooth color shading. */
  values: Float32Array;
  /** Triangle index buffer (3 indices per triangle). */
  indices: Uint32Array;
  /** Estimated enclosed volume in Liters from grid cells above iso threshold. */
  volumeLiters: number;
}

/**
 * Generates a smooth, watertight, arbitrary-shape 3D freeform workspace bubble mesh
 * using a Gaussian-splatted 3D reachability scalar field + Naive Surface Nets + Taubin smoothing.
 *
 * Unlike spheres or boxes, the extracted surface naturally follows the true non-convex
 * topology of the robot's useful workspace (domes, toroidal shells with singular dead-zones
 * carved out, curved crescents around obstacles, or multi-lobe ±270° roll pockets).
 */
export function buildFreeformIsoSurface(
  samples: WorkspaceSample[],
  thresholdPct: number,
  options?: { gridStep?: number; smoothingPasses?: number }
): IsoSurfaceMeshData {
  const empty: IsoSurfaceMeshData = {
    positions: new Float32Array(0),
    values: new Float32Array(0),
    indices: new Uint32Array(0),
    volumeLiters: 0,
  };
  if (samples.length < 4) return empty;

  // 1. Compute bounding box of samples
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (const s of samples) {
    const [x, y, z] = s.position;
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }

  const spanMax = Math.max(maxX - minX, maxY - minY, maxZ - minZ, 0.3);
  const h = options?.gridStep ?? Math.max(0.055, Math.min(0.105, spanMax / 18));
  const pad = 2;

  const x0 = minX - pad * h;
  const y0 = minY - pad * h;
  const z0 = minZ - pad * h;

  const nx = Math.min(34, Math.max(8, Math.ceil((maxX - minX) / h) + 2 * pad + 1));
  const ny = Math.min(34, Math.max(8, Math.ceil((maxY - minY) / h) + 2 * pad + 1));
  const nz = Math.min(34, Math.max(8, Math.ceil((maxZ - minZ) / h) + 2 * pad + 1));

  const totalCells = nx * ny * nz;
  const totalWeight = new Float32Array(totalCells);
  const usefulWeight = new Float32Array(totalCells);

  const idx = (ix: number, iy: number, iz: number) => (ix * ny + iy) * nz + iz;

  // 2. Smooth Gaussian splatting of all samples onto the 3D regular grid
  const sigma = h * 1.15;
  const inv2Sig2 = 1 / (2 * sigma * sigma);
  const splatRad = 2; // +/- 2 grid cells

  for (const s of samples) {
    const gx = (s.position[0] - x0) / h;
    const gy = (s.position[1] - y0) / h;
    const gz = (s.position[2] - z0) / h;
    const cx = Math.round(gx);
    const cy = Math.round(gy);
    const cz = Math.round(gz);

    const ixLo = Math.max(1, cx - splatRad);
    const ixHi = Math.min(nx - 2, cx + splatRad);
    const iyLo = Math.max(1, cy - splatRad);
    const iyHi = Math.min(ny - 2, cy + splatRad);
    const izLo = Math.max(1, cz - splatRad);
    const izHi = Math.min(nz - 2, cz + splatRad);

    for (let ix = ixLo; ix <= ixHi; ix++) {
      const dx = (ix - gx) * h;
      const dx2 = dx * dx;
      for (let iy = iyLo; iy <= iyHi; iy++) {
        const dy = (iy - gy) * h;
        const dxy2 = dx2 + dy * dy;
        for (let iz = izLo; iz <= izHi; iz++) {
          const dz = (iz - gz) * h;
          const d2 = dxy2 + dz * dz;
          const w = Math.exp(-d2 * inv2Sig2);
          const id = idx(ix, iy, iz);
          totalWeight[id] += w;
          if (s.useful) usefulWeight[id] += w;
        }
      }
    }
  }

  // 3. Build continuous scalar field F(ix, iy, iz) in [0..100] with smooth boundary fade
  const field = new Float32Array(totalCells);
  const reachRaw = new Float32Array(totalCells);

  // Adaptive density reference so sparse outer edges fade cleanly to 0
  let sumNonZero = 0;
  let nonZeroCount = 0;
  for (let i = 0; i < totalCells; i++) {
    if (totalWeight[i] > 0.08) {
      sumNonZero += totalWeight[i];
      nonZeroCount++;
    }
  }
  const meanDensity = nonZeroCount > 0 ? sumNonZero / nonZeroCount : 1;
  const supportFloor = Math.max(0.18, meanDensity * 0.28);

  const iso =
    thresholdPct <= 0
      ? 18 // At 0%, extract the full smooth reachable envelope
      : thresholdPct >= 100
      ? 92 // At 100%, extract the strict high-confidence core
      : thresholdPct;

  let insideCount = 0;
  for (let i = 0; i < totalCells; i++) {
    const tw = totalWeight[i];
    if (tw <= 1e-4) continue;
    // Smooth occupancy envelope [0..1]
    const occ = Math.min(1, tw / supportFloor);
    const pct = (usefulWeight[i] / tw) * 100;
    reachRaw[i] = pct;

    if (thresholdPct <= 0) {
      field[i] = occ * 100;
    } else {
      // Multiply local reachability by smooth occupancy so outside-reach space drops cleanly below iso
      field[i] = pct * occ;
    }
    if (field[i] >= iso) insideCount++;
  }

  if (insideCount === 0) return empty;

  // 4. Naive Surface Nets vertex extraction (one vertex per sign-changing cube)
  const cubeVertIdx = new Int32Array(totalCells).fill(-1);
  const vertPos: number[] = [];
  const vertVal: number[] = [];

  const CUBE_CORNERS: ReadonlyArray<[number, number, number]> = [
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
    [1, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [0, 1, 1],
    [1, 1, 1],
  ];
  const CUBE_EDGES: ReadonlyArray<[number, number]> = [
    [0, 1], [2, 3], [4, 5], [6, 7], // X edges
    [0, 2], [1, 3], [4, 6], [5, 7], // Y edges
    [0, 4], [1, 5], [2, 6], [3, 7], // Z edges
  ];

  const vals = new Float32Array(8);
  const raws = new Float32Array(8);

  for (let ix = 0; ix < nx - 1; ix++) {
    for (let iy = 0; iy < ny - 1; iy++) {
      for (let iz = 0; iz < nz - 1; iz++) {
        let mask = 0;
        for (let c = 0; c < 8; c++) {
          const [dx, dy, dz] = CUBE_CORNERS[c];
          const id = idx(ix + dx, iy + dy, iz + dz);
          const v = field[id];
          vals[c] = v;
          raws[c] = reachRaw[id];
          if (v >= iso) mask |= 1 << c;
        }
        if (mask === 0 || mask === 255) continue;

        let sx = 0, sy = 0, sz = 0, sv = 0, count = 0;
        for (let e = 0; e < 12; e++) {
          const [a, b] = CUBE_EDGES[e];
          const va = vals[a];
          const vb = vals[b];
          if ((va >= iso) === (vb >= iso)) continue;
          const t = Math.abs(vb - va) > 1e-6 ? (iso - va) / (vb - va) : 0.5;
          const ca = CUBE_CORNERS[a];
          const cb = CUBE_CORNERS[b];
          sx += ca[0] + t * (cb[0] - ca[0]);
          sy += ca[1] + t * (cb[1] - ca[1]);
          sz += ca[2] + t * (cb[2] - ca[2]);
          sv += raws[a] + t * (raws[b] - raws[a]);
          count++;
        }

        if (count > 0) {
          const vIdx = vertPos.length / 3;
          cubeVertIdx[idx(ix, iy, iz)] = vIdx;
          vertPos.push(
            x0 + (ix + sx / count) * h,
            y0 + (iy + sy / count) * h,
            z0 + (iz + sz / count) * h
          );
          vertVal.push(sv / count);
        }
      }
    }
  }

  // 5. Emit watertight manifold quads -> triangles for every sign-changing interior grid edge
  const triList: number[] = [];
  const emitQuad = (v0: number, v1: number, v2: number, v3: number, flip: boolean) => {
    if (v0 < 0 || v1 < 0 || v2 < 0 || v3 < 0) return;
    if (flip) {
      triList.push(v0, v2, v1, v0, v3, v2);
    } else {
      triList.push(v0, v1, v2, v0, v2, v3);
    }
  };

  for (let ix = 1; ix < nx - 1; ix++) {
    for (let iy = 1; iy < ny - 1; iy++) {
      for (let iz = 1; iz < nz - 1; iz++) {
        const f0 = field[idx(ix, iy, iz)] >= iso;

        // X-aligned edge (ix, iy, iz) -> (ix+1, iy, iz)
        if (ix < nx - 1) {
          const fx = field[idx(ix + 1, iy, iz)] >= iso;
          if (f0 !== fx) {
            emitQuad(
              cubeVertIdx[idx(ix, iy - 1, iz - 1)],
              cubeVertIdx[idx(ix, iy, iz - 1)],
              cubeVertIdx[idx(ix, iy, iz)],
              cubeVertIdx[idx(ix, iy - 1, iz)],
              !f0
            );
          }
        }

        // Y-aligned edge (ix, iy, iz) -> (ix, iy+1, iz)
        if (iy < ny - 1) {
          const fy = field[idx(ix, iy + 1, iz)] >= iso;
          if (f0 !== fy) {
            emitQuad(
              cubeVertIdx[idx(ix - 1, iy, iz - 1)],
              cubeVertIdx[idx(ix - 1, iy, iz)],
              cubeVertIdx[idx(ix, iy, iz)],
              cubeVertIdx[idx(ix, iy, iz - 1)],
              !f0
            );
          }
        }

        // Z-aligned edge (ix, iy, iz) -> (ix, iy, iz+1)
        if (iz < nz - 1) {
          const fz = field[idx(ix, iy, iz + 1)] >= iso;
          if (f0 !== fz) {
            emitQuad(
              cubeVertIdx[idx(ix - 1, iy - 1, iz)],
              cubeVertIdx[idx(ix, iy - 1, iz)],
              cubeVertIdx[idx(ix, iy, iz)],
              cubeVertIdx[idx(ix - 1, iy, iz)],
              !f0
            );
          }
        }
      }
    }
  }

  const numVerts = vertPos.length / 3;
  if (numVerts === 0 || triList.length === 0) return empty;

  // 6. Volume-preserving Taubin smoothing (lambda = +0.48, mu = -0.50) for organic glass-like finish
  const passes = options?.smoothingPasses ?? 3;
  let pos: Float32Array = new Float32Array(vertPos);
  if (passes > 0) {
    // Build vertex adjacency lists
    const adj: number[][] = Array.from({ length: numVerts }, () => []);
    for (let i = 0; i < triList.length; i += 3) {
      const a = triList[i], b = triList[i + 1], c = triList[i + 2];
      adj[a].push(b, c);
      adj[b].push(a, c);
      adj[c].push(a, b);
    }

    const stepSmooth = (src: Float32Array, factor: number): Float32Array => {
      const dst = new Float32Array(src.length);
      for (let v = 0; v < numVerts; v++) {
        const nbs = adj[v];
        const px = src[v * 3], py = src[v * 3 + 1], pz = src[v * 3 + 2];
        if (nbs.length === 0) {
          dst[v * 3] = px; dst[v * 3 + 1] = py; dst[v * 3 + 2] = pz;
          continue;
        }
        let ax = 0, ay = 0, az = 0;
        for (let k = 0; k < nbs.length; k++) {
          const nb = nbs[k];
          ax += src[nb * 3];
          ay += src[nb * 3 + 1];
          az += src[nb * 3 + 2];
        }
        const inv = 1 / nbs.length;
        dst[v * 3] = px + factor * (ax * inv - px);
        dst[v * 3 + 1] = py + factor * (ay * inv - py);
        dst[v * 3 + 2] = pz + factor * (az * inv - pz);
      }
      return dst;
    };

    for (let p = 0; p < passes; p++) {
      pos = stepSmooth(pos, 0.48);
      pos = stepSmooth(pos, -0.5);
    }
  }

  const volumeLiters = Number((insideCount * h * h * h * 1000).toFixed(1));
  return {
    positions: pos,
    values: new Float32Array(vertVal),
    indices: new Uint32Array(triList),
    volumeLiters,
  };
}

/**
 * Clips a triangle mesh against an optional ROS Z-up cross-section slab if needed.
 */
export function filterIsoCenterBounds(positions: Float32Array): { min: Vec3; max: Vec3 } {
  const min: Vec3 = [Infinity, Infinity, Infinity];
  const max: Vec3 = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < positions.length; i += 3) {
    if (positions[i] < min[0]) min[0] = positions[i];
    if (positions[i + 1] < min[1]) min[1] = positions[i + 1];
    if (positions[i + 2] < min[2]) min[2] = positions[i + 2];
    if (positions[i] > max[0]) max[0] = positions[i];
    if (positions[i + 1] > max[1]) max[1] = positions[i + 1];
    if (positions[i + 2] > max[2]) max[2] = positions[i + 2];
  }
  return { min, max };
}
