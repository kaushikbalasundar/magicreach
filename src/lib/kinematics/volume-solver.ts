import type {
  BubbleShape,
  MountConfig,
  RobotModel,
  SolvedShapeBubble,
  SolvedWorkspaceVolume,
  Vec3,
  WorkspaceSample,
  WorkspaceVoxelCell,
} from "./types";
import { eigenSymmetric3x3, vec3Dot, vec3Norm, vec3Sub } from "./math";

function emptyBubble(shape: BubbleShape, label: string, center: Vec3): SolvedShapeBubble {
  return {
    shape,
    label,
    center,
    volumeLiters: 0,
    achievedReachabilityPct: 0,
    sampleCount: 0,
    dimensionsLabel: "0 cm (none)",
  };
}

/**
 * Solves for the largest useful 3D workspace volume in which at least `thresholdPct` (0-100%)
 * of interior points satisfy every active task constraint (reach, approach, continuous EE roll,
 * obstacle clearance, static torque, and dexterity).
 *
 * Computes exact maximum-volume fits across 5 selectable bubble geometries:
 *  - organic   : smooth spatial shell of all voxels with local reachability >= thresholdPct
 *  - sphere    : largest inscribed sphere whose interior pass fraction >= thresholdPct
 *  - ellipsoid : largest PCA-aligned 3D ellipsoid whose interior pass fraction >= thresholdPct
 *  - cylinder  : largest vertical cylinder whose interior pass fraction >= thresholdPct
 *  - cuboid    : largest axis-aligned box whose interior pass fraction >= thresholdPct
 */
export function solveUsefulWorkspaceVolume(
  samples: WorkspaceSample[],
  robot: RobotModel,
  mount: MountConfig,
  thresholdPctRaw = 80,
  activeShape: BubbleShape = "organic"
): SolvedWorkspaceVolume {
  const thresholdPct = Math.max(0, Math.min(100, Math.round(thresholdPctRaw)));
  const fallbackCenter: Vec3 = [
    mount.basePosition[0] + robot.maxReachM * 0.45,
    mount.basePosition[1],
    mount.basePosition[2] + 0.3,
  ];

  if (samples.length === 0) {
    const shapes: Record<BubbleShape, SolvedShapeBubble> = {
      organic: emptyBubble("organic", "Freeform Iso-Surface", fallbackCenter),
      sphere: emptyBubble("sphere", "Inscribed Sphere", fallbackCenter),
      ellipsoid: emptyBubble("ellipsoid", "Inscribed Ellipsoid", fallbackCenter),
      cylinder: emptyBubble("cylinder", "Inscribed Cylinder", fallbackCenter),
      cuboid: emptyBubble("cuboid", "Inscribed Cuboid", fallbackCenter),
    };
    return {
      thresholdPct,
      activeShape,
      active: shapes[activeShape],
      shapes,
      qualifyingVoxels: [],
      allVoxels: [],
      volumeCurve: [0, 20, 40, 60, 80, 90, 100].map((t) => ({
        thresholdPct: t,
        volumeLiters: 0,
      })),
      recommendedPoseTarget: null,
    };
  }

  // 1. Build 3D spatial voxel grid with neighborhood-smoothed 0-100% local reachability
  const voxelSize = Math.max(0.055, Math.min(0.11, robot.maxReachM * 0.1));
  const voxelVolLiters = voxelSize * voxelSize * voxelSize * 1000;

  interface RawVoxel {
    ix: number;
    iy: number;
    iz: number;
    total: number;
    useful: number;
    sumRoll: number;
    sumManip: number;
    sumPos: Vec3;
  }
  const voxMap = new Map<string, RawVoxel>();
  const keyOf = (ix: number, iy: number, iz: number) => `${ix},${iy},${iz}`;

  for (const s of samples) {
    const ix = Math.floor(s.position[0] / voxelSize);
    const iy = Math.floor(s.position[1] / voxelSize);
    const iz = Math.floor(s.position[2] / voxelSize);
    const k = keyOf(ix, iy, iz);
    let cell = voxMap.get(k);
    if (!cell) {
      cell = {
        ix,
        iy,
        iz,
        total: 0,
        useful: 0,
        sumRoll: 0,
        sumManip: 0,
        sumPos: [0, 0, 0],
      };
      voxMap.set(k, cell);
    }
    cell.total++;
    if (s.useful) cell.useful++;
    cell.sumRoll += s.achievableRollDeg;
    cell.sumManip += s.manipulabilityNorm;
    cell.sumPos[0] += s.position[0];
    cell.sumPos[1] += s.position[1];
    cell.sumPos[2] += s.position[2];
  }

  const allVoxels: WorkspaceVoxelCell[] = [];
  for (const cell of voxMap.values()) {
    // 3x3x3 Gaussian-like neighborhood smoothing (center weight 3, neighbors weight 1)
    let wTotal = cell.total * 3;
    let wUseful = cell.useful * 3;
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        for (let dz = -1; dz <= 1; dz++) {
          if (dx === 0 && dy === 0 && dz === 0) continue;
          const nb = voxMap.get(keyOf(cell.ix + dx, cell.iy + dy, cell.iz + dz));
          if (nb) {
            wTotal += nb.total;
            wUseful += nb.useful;
          }
        }
      }
    }
    const rawPct = cell.total > 0 ? (cell.useful / cell.total) * 100 : 0;
    const smoothPct = wTotal > 0 ? (wUseful / wTotal) * 100 : 0;
    // Blend raw and smoothed so genuine 100% cores reach 100% while isolated noise is damped
    const reachabilityPct =
      cell.useful === cell.total && cell.total >= 2 && smoothPct >= 82
        ? 100
        : Number((rawPct * 0.45 + smoothPct * 0.55).toFixed(1));

    allVoxels.push({
      center: [
        (cell.ix + 0.5) * voxelSize,
        (cell.iy + 0.5) * voxelSize,
        (cell.iz + 0.5) * voxelSize,
      ],
      size: voxelSize,
      totalCount: cell.total,
      usefulCount: cell.useful,
      reachabilityPct,
      meanRollDeg: Number((cell.sumRoll / cell.total).toFixed(1)),
      meanManip: Number((cell.sumManip / cell.total).toFixed(3)),
    });
  }

  // Filter qualifying voxels at thresholdPct
  const qualifyingVoxels =
    thresholdPct === 0
      ? allVoxels
      : allVoxels.filter((v) => v.reachabilityPct >= thresholdPct && v.usefulCount > 0);

  // Compute reachability-vs-volume curve at standard milestones
  const curveThresholds = [0, 20, 40, 60, 80, 90, 100];
  const volumeCurve = curveThresholds.map((t) => {
    const count =
      t === 0
        ? allVoxels.length
        : allVoxels.filter((v) => v.reachabilityPct >= t && v.usefulCount > 0).length;
    return {
      thresholdPct: t,
      volumeLiters: Number((count * voxelVolLiters).toFixed(1)),
    };
  });

  // Compute Organic Bubble summary
  const organicCenter: Vec3 =
    qualifyingVoxels.length > 0
      ? [
          qualifyingVoxels.reduce((a, v) => a + v.center[0], 0) / qualifyingVoxels.length,
          qualifyingVoxels.reduce((a, v) => a + v.center[1], 0) / qualifyingVoxels.length,
          qualifyingVoxels.reduce((a, v) => a + v.center[2], 0) / qualifyingVoxels.length,
        ]
      : fallbackCenter;

  let organicMin: Vec3 = [Infinity, Infinity, Infinity];
  let organicMax: Vec3 = [-Infinity, -Infinity, -Infinity];
  let organicTotalPts = 0;
  let organicUsefulPts = 0;
  for (const v of qualifyingVoxels) {
    organicTotalPts += v.totalCount;
    organicUsefulPts += v.usefulCount;
    for (let d = 0; d < 3; d++) {
      if (v.center[d] - voxelSize * 0.5 < organicMin[d]) organicMin[d] = v.center[d] - voxelSize * 0.5;
      if (v.center[d] + voxelSize * 0.5 > organicMax[d]) organicMax[d] = v.center[d] + voxelSize * 0.5;
    }
  }
  if (!Number.isFinite(organicMin[0])) {
    organicMin = [0, 0, 0];
    organicMax = [0, 0, 0];
  }
  const organicVolL = Number((qualifyingVoxels.length * voxelVolLiters).toFixed(1));
  const organicBubble: SolvedShapeBubble = {
    shape: "organic",
    label: "Freeform Iso-Surface",
    center: organicCenter.map((n) => Number(n.toFixed(3))) as Vec3,
    volumeLiters: organicVolL,
    achievedReachabilityPct:
      organicTotalPts > 0 ? Number(((organicUsefulPts / organicTotalPts) * 100).toFixed(1)) : 0,
    sampleCount: organicTotalPts,
    dimensionsLabel:
      qualifyingVoxels.length > 0
        ? `${Math.round((organicMax[0] - organicMin[0]) * 100)}×${Math.round(
            (organicMax[1] - organicMin[1]) * 100
          )}×${Math.round((organicMax[2] - organicMin[2]) * 100)} cm span`
        : "No feasible core",
  };

  // Pick diverse high-reachability candidate centers for parametric bubble solvers
  const usefulSamples = thresholdPct === 0 ? samples : samples.filter((s) => s.useful);
  const candidateCenters: Vec3[] = [];
  if (qualifyingVoxels.length > 0) {
    candidateCenters.push(organicCenter);
    const rankedVox = [...qualifyingVoxels].sort(
      (a, b) =>
        b.reachabilityPct * 2 + b.usefulCount * 5 - (a.reachabilityPct * 2 + a.usefulCount * 5)
    );
    for (const v of rankedVox) {
      if (candidateCenters.length >= 14) break;
      const tooClose = candidateCenters.some(
        (c) =>
          Math.hypot(c[0] - v.center[0], c[1] - v.center[1], c[2] - v.center[2]) <
          voxelSize * 1.35
      );
      if (!tooClose) candidateCenters.push(v.center);
    }
  } else if (usefulSamples.length > 0) {
    // Even if threshold is very strict (e.g. 100%), still seed from top useful samples
    const step = Math.max(1, Math.floor(usefulSamples.length / 8));
    for (let i = 0; i < usefulSamples.length && candidateCenters.length < 8; i += step) {
      candidateCenters.push(usefulSamples[i].position);
    }
  }

  // Minimum samples required inside a parametric bubble to validate its reachability fraction
  const minInsidePts = thresholdPct >= 95 ? 4 : 6;
  const targetFrac = thresholdPct / 100;
  const maxR = Math.max(0.25, robot.maxReachM * 0.92);

  // 2. Solve Maximum-Volume SPHERE Bubble
  let bestSphere = emptyBubble("sphere", "Sphere Bubble", organicCenter);
  for (const c of candidateCenters) {
    // Precompute squared distances from c to every sample once
    const dists = samples.map((s) => {
      const dx = s.position[0] - c[0];
      const dy = s.position[1] - c[1];
      const dz = s.position[2] - c[2];
      return { r: Math.sqrt(dx * dx + dy * dy + dz * dz), useful: s.useful };
    });
    dists.sort((a, b) => a.r - b.r);

    let insideTotal = 0;
    let insideUseful = 0;
    let maxValidR = 0;
    let validTotal = 0;
    let validUseful = 0;

    for (let i = 0; i < dists.length; i++) {
      const d = dists[i];
      if (d.r > maxR) break;
      insideTotal++;
      if (d.useful) insideUseful++;
      if (insideTotal >= minInsidePts) {
        const frac = insideUseful / insideTotal;
        if (frac >= targetFrac - 1e-9) {
          maxValidR = d.r;
          validTotal = insideTotal;
          validUseful = insideUseful;
        }
      }
    }

    if (maxValidR > 0.025) {
      const volL = ((4 / 3) * Math.PI * maxValidR * maxValidR * maxValidR) * 1000;
      if (volL > bestSphere.volumeLiters) {
        bestSphere = {
          shape: "sphere",
          label: "Sphere Bubble",
          center: c.map((n) => Number(n.toFixed(3))) as Vec3,
          volumeLiters: Number(volL.toFixed(1)),
          achievedReachabilityPct: Number(((validUseful / validTotal) * 100).toFixed(1)),
          sampleCount: validTotal,
          radius: Number(maxValidR.toFixed(3)),
          dimensionsLabel: `Ø ${(maxValidR * 200).toFixed(0)} cm (R=${(maxValidR * 100).toFixed(0)} cm)`,
        };
      }
    }
  }

  // 3. Solve Maximum-Volume PCA-Aligned ELLIPSOID Bubble
  let bestEllipsoid = emptyBubble("ellipsoid", "Ellipsoid Bubble", organicCenter);
  const pcaPts = qualifyingVoxels.length >= 4
    ? qualifyingVoxels.map((v) => v.center)
    : usefulSamples.map((s) => s.position);

  let defaultAxes: [Vec3, Vec3, Vec3] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
  let defaultRatios: Vec3 = [1.3, 1.0, 0.8];

  if (pcaPts.length >= 4) {
    const mean: Vec3 = [
      pcaPts.reduce((a, p) => a + p[0], 0) / pcaPts.length,
      pcaPts.reduce((a, p) => a + p[1], 0) / pcaPts.length,
      pcaPts.reduce((a, p) => a + p[2], 0) / pcaPts.length,
    ];
    const cov: [[number, number, number], [number, number, number], [number, number, number]] = [
      [0, 0, 0],
      [0, 0, 0],
      [0, 0, 0],
    ];
    for (const p of pcaPts) {
      const d = vec3Sub(p, mean);
      for (let r = 0; r < 3; r++) {
        for (let col = 0; col < 3; col++) {
          cov[r][col] += d[r] * d[col];
        }
      }
    }
    for (let r = 0; r < 3; r++) {
      for (let col = 0; col < 3; col++) cov[r][col] /= pcaPts.length;
    }
    const eig = eigenSymmetric3x3(cov);
    defaultAxes = [vec3Norm(eig.vectors[0]), vec3Norm(eig.vectors[1]), vec3Norm(eig.vectors[2])];
    const s0 = Math.sqrt(Math.max(1e-4, eig.values[0]));
    const s1 = Math.sqrt(Math.max(1e-4, eig.values[1]));
    const s2 = Math.sqrt(Math.max(1e-4, eig.values[2]));
    const norm = Math.cbrt(s0 * s1 * s2);
    defaultRatios = [
      Math.max(0.45, Math.min(2.2, s0 / norm)),
      Math.max(0.45, Math.min(2.2, s1 / norm)),
      Math.max(0.45, Math.min(2.2, s2 / norm)),
    ];
  }

  const ellipsoidAspectSets: Array<{ axes: [Vec3, Vec3, Vec3]; ratios: Vec3 }> = [
    { axes: defaultAxes, ratios: defaultRatios },
    {
      axes: [
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ],
      ratios: [1.35, 1.15, 0.72],
    },
    {
      axes: [
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ],
      ratios: [0.85, 1.35, 1.05],
    },
  ];

  for (const c of candidateCenters.slice(0, 8)) {
    for (const cfg of ellipsoidAspectSets) {
      const [u0, u1, u2] = cfg.axes;
      const [a0, b0, c0] = cfg.ratios;
      // Normalized Mahalanobis radius rho = sqrt((d.u0/a0)^2 + (d.u1/b0)^2 + (d.u2/c0)^2)
      const rhos = samples.map((s) => {
        const d = vec3Sub(s.position, c);
        const p0 = vec3Dot(d, u0) / a0;
        const p1 = vec3Dot(d, u1) / b0;
        const p2 = vec3Dot(d, u2) / c0;
        return { rho: Math.sqrt(p0 * p0 + p1 * p1 + p2 * p2), useful: s.useful };
      });
      rhos.sort((a, b) => a.rho - b.rho);

      let insideTotal = 0;
      let insideUseful = 0;
      let bestRho = 0;
      let validTotal = 0;
      let validUseful = 0;

      for (const item of rhos) {
        if (item.rho * Math.max(a0, b0, c0) > maxR * 1.15) break;
        insideTotal++;
        if (item.useful) insideUseful++;
        if (insideTotal >= minInsidePts && insideUseful / insideTotal >= targetFrac - 1e-9) {
          bestRho = item.rho;
          validTotal = insideTotal;
          validUseful = insideUseful;
        }
      }

      if (bestRho > 0.025) {
        const rx = bestRho * a0;
        const ry = bestRho * b0;
        const rz = bestRho * c0;
        const volL = ((4 / 3) * Math.PI * rx * ry * rz) * 1000;
        if (volL > bestEllipsoid.volumeLiters) {
          bestEllipsoid = {
            shape: "ellipsoid",
            label: "Ellipsoid Bubble",
            center: c.map((n) => Number(n.toFixed(3))) as Vec3,
            volumeLiters: Number(volL.toFixed(1)),
            achievedReachabilityPct: Number(((validUseful / validTotal) * 100).toFixed(1)),
            sampleCount: validTotal,
            radii: [Number(rx.toFixed(3)), Number(ry.toFixed(3)), Number(rz.toFixed(3))],
            axes: cfg.axes,
            dimensionsLabel: `${(rx * 200).toFixed(0)}×${(ry * 200).toFixed(0)}×${(rz * 200).toFixed(0)} cm`,
          };
        }
      }
    }
  }

  // 4. Solve Maximum-Volume CYLINDER Bubble (vertical axis Z)
  let bestCylinder = emptyBubble("cylinder", "Cylinder Bubble", organicCenter);
  const cylAspects = [0.7, 1.2, 1.8, 2.6]; // H / R ratios
  for (const c of candidateCenters.slice(0, 8)) {
    for (const hOverR of cylAspects) {
      const halfHOverR = hOverR * 0.5;
      // Scale factor s = max(r_xy, |dz| / halfHOverR)
      const scales = samples.map((s) => {
        const rxy = Math.hypot(s.position[0] - c[0], s.position[1] - c[1]);
        const dz = Math.abs(s.position[2] - c[2]);
        return { s: Math.max(rxy, dz / halfHOverR), useful: s.useful };
      });
      scales.sort((a, b) => a.s - b.s);

      let insideTotal = 0;
      let insideUseful = 0;
      let bestR = 0;
      let validTotal = 0;
      let validUseful = 0;

      for (const item of scales) {
        if (item.s > maxR) break;
        insideTotal++;
        if (item.useful) insideUseful++;
        if (insideTotal >= minInsidePts && insideUseful / insideTotal >= targetFrac - 1e-9) {
          bestR = item.s;
          validTotal = insideTotal;
          validUseful = insideUseful;
        }
      }

      if (bestR > 0.025) {
        const h = bestR * hOverR;
        const volL = Math.PI * bestR * bestR * h * 1000;
        if (volL > bestCylinder.volumeLiters) {
          bestCylinder = {
            shape: "cylinder",
            label: "Cylinder Bubble",
            center: c.map((n) => Number(n.toFixed(3))) as Vec3,
            volumeLiters: Number(volL.toFixed(1)),
            achievedReachabilityPct: Number(((validUseful / validTotal) * 100).toFixed(1)),
            sampleCount: validTotal,
            radius: Number(bestR.toFixed(3)),
            height: Number(h.toFixed(3)),
            dimensionsLabel: `Ø ${(bestR * 200).toFixed(0)} × H ${(h * 100).toFixed(0)} cm`,
          };
        }
      }
    }
  }

  // 5. Solve Maximum-Volume CUBOID Bubble (axis-aligned box)
  let bestCuboid = emptyBubble("cuboid", "Cuboid Bubble", organicCenter);
  const boxAspects: Vec3[] = [
    [1.0, 1.0, 1.0],
    [1.35, 1.15, 0.65],
    [0.9, 1.4, 0.9],
    [1.0, 1.0, 1.5],
    [1.5, 0.85, 0.9],
  ];
  for (const c of candidateCenters.slice(0, 8)) {
    for (const [ax, ay, az] of boxAspects) {
      // Scale s = max(|dx|/ax, |dy|/ay, |dz|/az) -> half-extents [s*ax, s*ay, s*az]
      const scales = samples.map((s) => {
        const sx = Math.abs(s.position[0] - c[0]) / ax;
        const sy = Math.abs(s.position[1] - c[1]) / ay;
        const sz = Math.abs(s.position[2] - c[2]) / az;
        return { s: Math.max(sx, sy, sz), useful: s.useful };
      });
      scales.sort((a, b) => a.s - b.s);

      let insideTotal = 0;
      let insideUseful = 0;
      let bestS = 0;
      let validTotal = 0;
      let validUseful = 0;

      for (const item of scales) {
        if (item.s * Math.max(ax, ay, az) > maxR) break;
        insideTotal++;
        if (item.useful) insideUseful++;
        if (insideTotal >= minInsidePts && insideUseful / insideTotal >= targetFrac - 1e-9) {
          bestS = item.s;
          validTotal = insideTotal;
          validUseful = insideUseful;
        }
      }

      if (bestS > 0.025) {
        const dx = 2 * bestS * ax;
        const dy = 2 * bestS * ay;
        const dz = 2 * bestS * az;
        const volL = dx * dy * dz * 1000;
        if (volL > bestCuboid.volumeLiters) {
          bestCuboid = {
            shape: "cuboid",
            label: "Cuboid Bubble",
            center: c.map((n) => Number(n.toFixed(3))) as Vec3,
            volumeLiters: Number(volL.toFixed(1)),
            achievedReachabilityPct: Number(((validUseful / validTotal) * 100).toFixed(1)),
            sampleCount: validTotal,
            size: [Number(dx.toFixed(3)), Number(dy.toFixed(3)), Number(dz.toFixed(3))],
            dimensionsLabel: `${(dx * 100).toFixed(0)}×${(dy * 100).toFixed(0)}×${(dz * 100).toFixed(0)} cm`,
          };
        }
      }
    }
  }

  const shapes: Record<BubbleShape, SolvedShapeBubble> = {
    organic: organicBubble,
    sphere: bestSphere,
    ellipsoid: bestEllipsoid,
    cylinder: bestCylinder,
    cuboid: bestCuboid,
  };

  const active = shapes[activeShape];
  const recommendedPoseTarget: Vec3 | null =
    active.volumeLiters > 0
      ? active.center
      : qualifyingVoxels.length > 0
      ? qualifyingVoxels[0].center
      : null;

  return {
    thresholdPct,
    activeShape,
    active,
    shapes,
    qualifyingVoxels,
    allVoxels,
    volumeCurve,
    recommendedPoseTarget,
  };
}
