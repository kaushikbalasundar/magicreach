"use client";

import React, { forwardRef, useEffect, useImperativeHandle, useRef } from "react";
import { QoS } from "zenoh-ros-web/ros";
import {
  createViewer,
  MeshLoader,
  type CreatedViewer,
  type DisplayHandle,
} from "zenoh-ros-web/viz";

import type { Vec3 } from "@/lib/kinematics";

export type CameraPreset = "iso" | "top" | "front" | "side";

export interface SnapshotHudMeta {
  robotName: string;
  robotSpec: string;
  feasibleLabel: string;
  maxReachLabel: string;
  constraintsLabel: string;
  filename: string;
}

export interface ZenohViewportHandle {
  setCameraPreset: (preset: CameraPreset) => void;
  captureSnapshot: (meta: SnapshotHudMeta) => Promise<boolean>;
}

export type PointColorMode =
  | "useful"
  | "manipulability"
  | "torque"
  | "velocity"
  | "roll"
  | "clearance"
  | "reach_score";

export type VizMode =
  | "bubbles"
  | PointColorMode
  | "voxels"
  | "target-grid";

export type ZenohVizMode = Exclude<VizMode, "voxels">;
export type SliceAxis = "none" | "xy" | "xz" | "yz";
export type InteractionMode = "ik" | "waypoint";

export interface PinnedWaypoint {
  id: string;
  label: string;
  position: Vec3;
  reachable: boolean;
  feasible: boolean;
  reason?: string;
  achievableRzDeg?: number;
  jointAngles?: number[];
}

interface ZenohViewportProps {
  wsUrl: string;
  showIsoSurface: boolean;
  showReachEnvelope: boolean;
  showPoints: boolean;
  pointColorMode: PointColorMode;
  showSingularities: boolean;
  showFloorGrid: boolean;
  showTargetGrid: boolean;
  showBaseGrid: boolean;
  showWorkpiece: boolean;
  showGizmos: boolean;
  showObstacles: boolean;
  publishPointActive: boolean;
  pinGroundZ?: number;
  onPointClicked?: (pt: [number, number, number]) => void;
  onViewerReady?: (ready: boolean) => void;
}

/**
 * Pure upstream zenoh-ros-web/viz 3D ROS 2 viewport.
 * Every layer (iso-surface, max-reach, sampled points, singularities, floor/target/IRM grids,
 * workpiece heatmap + 3D interactive drag gizmo, tool gizmos, obstacles) toggles independently.
 */
export const ZenohViewport = forwardRef<ZenohViewportHandle, ZenohViewportProps>(function ZenohViewport({
  wsUrl,
  showIsoSurface,
  showReachEnvelope,
  showPoints,
  pointColorMode,
  showSingularities,
  showFloorGrid,
  showTargetGrid,
  showBaseGrid,
  showWorkpiece,
  showGizmos,
  showObstacles,
  publishPointActive,
  pinGroundZ = 0.25,
  onPointClicked,
  onViewerReady,
}, ref) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const viewerRef = useRef<CreatedViewer | null>(null);
  const handlesRef = useRef<{
    floorGrid?: DisplayHandle;
    envelope?: DisplayHandle;
    reachEnvelope?: DisplayHandle;
    singularities?: DisplayHandle;
    gizmos?: DisplayHandle;
    obstacleBoxes?: DisplayHandle;
    targetZone?: DisplayHandle;
    ellipsoid?: DisplayHandle;
    targetGrid?: DisplayHandle;
    cloud?: DisplayHandle;
    obstacles?: DisplayHandle;
    workpieceHeatmap?: DisplayHandle;
    workpieceControl?: DisplayHandle;
    basePlacementMap?: DisplayHandle;
  }>({});
  const onPointClickedRef = useRef(onPointClicked);
  onPointClickedRef.current = onPointClicked;
  const layerPropsRef = useRef({
    showIsoSurface,
    showReachEnvelope,
    showPoints,
    pointColorMode,
    showSingularities,
    showFloorGrid,
    showTargetGrid,
    showBaseGrid,
    showWorkpiece,
    showGizmos,
    showObstacles,
  });
  layerPropsRef.current = {
    showIsoSurface,
    showReachEnvelope,
    showPoints,
    pointColorMode,
    showSingularities,
    showFloorGrid,
    showTargetGrid,
    showBaseGrid,
    showWorkpiece,
    showGizmos,
    showObstacles,
  };

  const applyLayerVisibility = (viewer: CreatedViewer | null) => {
    const {
      floorGrid,
      envelope,
      reachEnvelope,
      singularities,
      gizmos,
      obstacleBoxes,
      targetZone,
      ellipsoid,
      targetGrid,
      cloud,
      obstacles,
      workpieceHeatmap,
      workpieceControl,
      basePlacementMap,
    } = handlesRef.current;
    if (!envelope || !cloud) return;
    const p = layerPropsRef.current;

    // GridDisplay's LineBasicMaterial writes to the depth buffer even at opacity 0 (punching dark
    // grid lines through translucent shells) and FramePlacer resets Object3D.visible each frame.
    // Toggle material.visible & depthWrite directly so turning Grid OFF skips drawing completely.
    floorGrid?.setOptions({ alpha: p.showFloorGrid ? 0.99 : 0.0 });
    const host = (viewer as unknown as {
      host?: {
        display: (id: number) => {
          pickRoot?: {
            visible: boolean;
            userData: Record<string, unknown>;
            material?: { visible: boolean; depthWrite: boolean; transparent: boolean; needsUpdate: boolean };
          };
        } | undefined;
      };
    } | null)?.host;
    if (floorGrid && host) {
      const floorObj = host.display(floorGrid.id)?.pickRoot;
      if (floorObj?.material) {
        floorObj.material.visible = p.showFloorGrid;
        floorObj.material.depthWrite = false;
        floorObj.material.transparent = true;
        floorObj.material.needsUpdate = true;
      }
    }

    envelope.setOptions({ alpha: p.showIsoSurface ? 1.0 : 0.0 });
    reachEnvelope?.setOptions({ alpha: p.showReachEnvelope ? 1.0 : 0.0 });
    singularities?.setOptions({ alpha: p.showSingularities ? 1.0 : 0.0 });
    targetGrid?.setOptions({ alpha: p.showTargetGrid ? 1.0 : 0.0 });
    targetZone?.setOptions({ alpha: p.showTargetGrid ? 1.0 : 0.0 });
    basePlacementMap?.setOptions({ alpha: p.showBaseGrid ? 1.0 : 0.0 });
    workpieceHeatmap?.setOptions({ alpha: p.showWorkpiece ? 1.0 : 0.0 });
    workpieceControl?.setTopic(p.showWorkpiece ? "/magicreach/workpiece_control" : null);
    gizmos?.setOptions({ alpha: p.showGizmos ? 1.0 : 0.0 });
    ellipsoid?.setOptions({ alpha: p.showGizmos ? 1.0 : 0.0 });
    obstacleBoxes?.setOptions({ alpha: p.showObstacles ? 1.0 : 0.0 });
    obstacles?.setTopic(p.showObstacles ? "/magicreach/obstacles" : null);

    if (!p.showPoints) {
      cloud.setOptions({ alpha: 0.0, size: 0.001 });
    } else if (p.pointColorMode === "useful") {
      cloud.setOptions({ alpha: 0.85, size: 0.02, colorBy: "rgb" });
    } else if (p.pointColorMode === "manipulability") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "manipulability",
        min: 0,
        max: 1,
        colormap: "viridis",
      });
    } else if (p.pointColorMode === "torque") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "torque",
        min: 0,
        max: 1.2,
        colormap: "turbo",
      });
    } else if (p.pointColorMode === "velocity") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "speed",
        min: 0,
        max: 2.0,
        colormap: "turbo",
      });
    } else if (p.pointColorMode === "roll") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "spin",
        min: 0,
        max: 360,
        colormap: "viridis",
      });
    } else if (p.pointColorMode === "clearance") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "clearance_m",
        min: 0,
        max: 0.25,
        colormap: "viridis",
      });
    } else if (p.pointColorMode === "reach_score") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "reach_score",
        min: 0,
        max: 1.0,
        colormap: "turbo",
      });
    }
    viewer?.requestRender();
  };

  useImperativeHandle(
    ref,
    () => ({
      setCameraPreset(preset: CameraPreset) {
        const viewer = viewerRef.current;
        if (!viewer) return;
        const presets: Record<
          CameraPreset,
          { distance: number; yaw: number; pitch: number; target: { x: number; y: number; z: number } }
        > = {
          iso: { distance: 1.75, yaw: 0.78, pitch: 0.52, target: { x: 0.12, y: 0, z: 0.35 } },
          top: { distance: 2.15, yaw: 0.0, pitch: 1.54, target: { x: 0.05, y: 0, z: 0.30 } },
          front: { distance: 1.95, yaw: 0.0, pitch: 0.06, target: { x: 0.0, y: 0, z: 0.40 } },
          side: { distance: 1.95, yaw: Math.PI / 2, pitch: 0.06, target: { x: 0.12, y: 0, z: 0.40 } },
        };
        const v = presets[preset];
        viewer.setView({ mode: "orbit", ...v });
        viewer.requestRender();
      },
      async captureSnapshot(meta: SnapshotHudMeta) {
        const viewer = viewerRef.current;
        const canvas = canvasRef.current;
        if (!viewer || !canvas) return false;
        try {
          await viewer.renderNow();
          const w = canvas.width || canvas.clientWidth || 1280;
          const h = canvas.height || canvas.clientHeight || 720;
          const out = document.createElement("canvas");
          out.width = w;
          out.height = h;
          const ctx = out.getContext("2d");
          if (!ctx) return false;
          ctx.fillStyle = "#0e1014";
          ctx.fillRect(0, 0, w, h);
          ctx.drawImage(canvas, 0, 0, w, h);

          // Composite crisp CAD spec watermark card at bottom-left
          const pad = Math.max(16, Math.round(w * 0.015));
          const cardW = Math.min(w - pad * 2, Math.max(460, Math.round(w * 0.46)));
          const cardH = 74;
          const cardX = pad;
          const cardY = h - cardH - pad;

          ctx.fillStyle = "rgba(19, 21, 26, 0.88)";
          ctx.strokeStyle = "rgba(63, 71, 86, 0.85)";
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          ctx.roundRect(cardX, cardY, cardW, cardH, 8);
          ctx.fill();
          ctx.stroke();

          ctx.fillStyle = "#f4f4f5";
          ctx.font = "600 15px ui-sans-serif, system-ui, -apple-system, sans-serif";
          ctx.fillText(`MagicReach · ${meta.robotName}`, cardX + 14, cardY + 24);

          ctx.fillStyle = "#a1a1aa";
          ctx.font = "12px ui-monospace, SFMono-Regular, Menlo, monospace";
          ctx.fillText(meta.robotSpec, cardX + 14, cardY + 43);

          ctx.fillStyle = "#34d399";
          ctx.font = "600 12px ui-monospace, SFMono-Regular, Menlo, monospace";
          const line3 = `${meta.feasibleLabel}  ·  ${meta.maxReachLabel}  ·  ${meta.constraintsLabel}`;
          ctx.fillText(line3, cardX + 14, cardY + 61, cardW - 28);

          const dataUrl = out.toDataURL("image/png");
          const a = document.createElement("a");
          a.href = dataUrl;
          a.download = meta.filename;
          a.click();
          return true;
        } catch {
          return false;
        }
      },
    }),
    []
  );

  // Initialize upstream zenoh-ros-web viewer once per wsUrl
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    let cancelled = false;
    let created: CreatedViewer | null = null;

    (async () => {
      try {
        const origin = typeof window !== "undefined" ? window.location.origin : "http://localhost:3005";
        created = await createViewer({
          canvas,
          url: wsUrl,
          fixedFrame: "world",
          mode: "main",
          background: 0x0e1014,
          view: {
            mode: "orbit",
            distance: 1.75,
            yaw: 0.78,
            pitch: 0.52,
            target: { x: 0.15, y: 0, z: 0.35 },
          },
          onToolEvent: (ev) => {
            if (ev.tool === "publish-point") {
              onPointClickedRef.current?.([ev.x, ev.y, ev.z]);
            }
          },
        });
        if (cancelled) {
          created.dispose();
          return;
        }
        viewerRef.current = created;

        const init = layerPropsRef.current;
        const floorGrid = created.addDisplay("grid", {
          cells: 24,
          cellSize: 0.25,
          color: 0x262b36,
          alpha: init.showFloorGrid ? 0.99 : 0.0,
        });
        // Retry-resilient mesh fetcher + self-healing MeshLoader cache so transient failures
        // (e.g. during server restarts) never permanently poison a robot's STL/DAE meshes.
        const resilientMeshFetch = async (url: string): Promise<Response> => {
          const backoffs = [250, 500, 1000, 1500];
          let lastErr: unknown;
          for (let attempt = 0; attempt <= backoffs.length; attempt++) {
            try {
              const res = await fetch(url);
              if (res.ok || res.status === 404) return res;
              lastErr = new Error(`HTTP ${res.status}`);
            } catch (err) {
              lastErr = err;
            }
            if (attempt < backoffs.length) {
              await new Promise((r) => setTimeout(r, backoffs[attempt]));
            }
          }
          throw lastErr instanceof Error ? lastErr : new Error(String(lastErr));
        };
        const meshLoader = new MeshLoader(resilientMeshFetch);
        const rawLoad = meshLoader.load.bind(meshLoader);
        meshLoader.load = (url: string, nameForFormat?: string) => {
          const promise = rawLoad(url, nameForFormat);
          promise.catch(() => {
            const templates = (meshLoader as unknown as { templates?: Map<string, Promise<unknown>> }).templates;
            templates?.delete(url);
          });
          return promise;
        };
        const robotModel = created.addDisplay("robot-model", {
          topic: "/robot_description",
          mode: "tf",
          packageUrls: {
            magicreach_meshes: `${origin}/meshes`,
          },
          meshLoader,
          effort: false,
        });

        const envelope = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["iso_surface", "inscribed_shape", "slice_plane"],
          alpha: init.showIsoSurface ? 1.0 : 0.0,
        });
        const reachEnvelope = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["reach_envelope"],
          alpha: init.showReachEnvelope ? 1.0 : 0.0,
        });
        const singularities = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["singularities"],
          alpha: init.showSingularities ? 1.0 : 0.0,
        });
        const gizmos = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["approach_cone", "spin_spiral"],
          alpha: init.showGizmos ? 1.0 : 0.0,
        });
        const obstacleBoxes = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["obstacles"],
          alpha: init.showObstacles ? 1.0 : 0.0,
        });
        const targetZone = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["target_zone_box"],
          alpha: init.showTargetGrid ? 1.0 : 0.0,
        });
        const ellipsoid = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["ellipsoid"],
          alpha: init.showGizmos ? 1.0 : 0.0,
        });
        const targetGrid = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["target_grid"],
          alpha: init.showTargetGrid ? 1.0 : 0.0,
        });
        const cloud = created.addDisplay("point-cloud", {
          topic: "/magicreach/workspace_cloud",
          qos: QoS.transientLocal,
          colorBy: "rgb",
          alpha: init.showPoints ? 0.85 : 0.0,
          size: init.showPoints ? 0.02 : 0.001,
          sizeMetres: true,
        });
        const obstacles = created.addDisplay("interactive-markers", {
          namespace: init.showObstacles ? "/magicreach/obstacles" : "",
          showDescriptions: true,
          showAxes: false,
          feedbackRate: 20,
        });
        const waypointsDisplay = created.addDisplay("marker-array", {
          topic: "/magicreach/waypoints",
          qos: QoS.transientLocal,
        });
        const replayDisplay = created.addDisplay("marker-array", {
          topic: "/magicreach/replay_markers",
          qos: QoS.transientLocal,
        });
        const workpieceHeatmap = created.addDisplay("marker-array", {
          topic: "/magicreach/workpiece_heatmap",
          qos: QoS.transientLocal,
          alpha: init.showWorkpiece ? 1.0 : 0.0,
        });
        const workpieceControl = created.addDisplay("interactive-markers", {
          namespace: init.showWorkpiece ? "/magicreach/workpiece_control" : "",
          showDescriptions: true,
          showAxes: false,
          feedbackRate: 20,
        });
        const basePlacementMap = created.addDisplay("marker-array", {
          topic: "/magicreach/base_placement_map",
          qos: QoS.transientLocal,
          alpha: init.showBaseGrid ? 1.0 : 0.0,
        });

        // Mark non-interactive translucent overlays & robot meshes unpickable so raycasts pass straight
        // through the surrounding workspace shells to grab the 3D Workpiece & Obstacle drag gizmos!
        const host = (created as unknown as { host?: { display: (id: number) => { pickRoot?: { userData: Record<string, unknown> } } | undefined } }).host;
        if (host) {
          for (const h of [
            floorGrid,
            robotModel,
            envelope,
            reachEnvelope,
            singularities,
            gizmos,
            obstacleBoxes,
            targetZone,
            ellipsoid,
            targetGrid,
            cloud,
            waypointsDisplay,
            replayDisplay,
            workpieceHeatmap,
            basePlacementMap,
          ]) {
            const root = host.display(h.id)?.pickRoot;
            if (root) root.userData["pickable"] = false;
          }
        }

        handlesRef.current = {
          floorGrid,
          envelope,
          reachEnvelope,
          singularities,
          gizmos,
          obstacleBoxes,
          targetZone,
          ellipsoid,
          targetGrid,
          cloud,
          obstacles,
          workpieceHeatmap,
          workpieceControl,
          basePlacementMap,
        };

        // Immediately sync initial React layer state (ensures Singularities start OFF on frame 1!)
        applyLayerVisibility(created);
        onViewerReady?.(true);
      } catch {
        onViewerReady?.(false);
      }
    })();

    return () => {
      cancelled = true;
      handlesRef.current = {};
      if (created) {
        created.dispose();
      }
      viewerRef.current = null;
    };
  }, [wsUrl, onViewerReady]);

  // Update RViz display visibility & GPU point-cloud coloring independently (zero lost latched markers)
  useEffect(() => {
    applyLayerVisibility(viewerRef.current);
  }, [
    showIsoSurface,
    showReachEnvelope,
    showPoints,
    pointColorMode,
    showSingularities,
    showFloorGrid,
    showTargetGrid,
    showBaseGrid,
    showWorkpiece,
    showGizmos,
    showObstacles,
  ]);

  // Toggle native zenoh-ros-web Publish Point tool for Click-to-IK & Pin Waypoint
  useEffect(() => {
    const viewer = viewerRef.current;
    if (!viewer) return;
    viewer.setTool(
      publishPointActive ? { type: "publish-point", groundZ: pinGroundZ } : null
    );
  }, [publishPointActive, pinGroundZ]);

  return (
    <div className="relative h-full w-full bg-[#0e1014]">
      <canvas ref={canvasRef} className="block h-full w-full outline-none" />
    </div>
  );
});
