"use client";

import React, { useEffect, useRef } from "react";
import { QoS } from "zenoh-ros-web/ros";
import {
  createViewer,
  type CreatedViewer,
  type DisplayHandle,
} from "zenoh-ros-web/viz";

import type { Vec3 } from "@/lib/kinematics";

export type VizMode =
  | "bubbles"
  | "useful"
  | "manipulability"
  | "torque"
  | "velocity"
  | "roll"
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
  vizMode: ZenohVizMode;
  showReachEnvelope: boolean;
  showEllipsoid: boolean;
  showSingularities: boolean;
  showObstacles: boolean;
  showTargetZoneBox: boolean;
  publishPointActive: boolean;
  pinGroundZ?: number;
  onPointClicked?: (pt: [number, number, number]) => void;
  onViewerReady?: (ready: boolean) => void;
}

/**
 * Pure upstream zenoh-ros-web/viz 3D ROS 2 viewport.
 * Renders /robot_description (official STL/DAE CAD meshes), /tf, /joint_states,
 * /magicreach/workspace_markers (Surface Nets / inscribed shapes, singularities, target grid),
 * /magicreach/live_gizmos (approach cone, spin spiral, ellipsoid, obstacles, oriented target zone),
 * /magicreach/workspace_cloud (GPU color-by switching), and /magicreach/obstacles InteractiveMarkers.
 */
export function ZenohViewport({
  wsUrl,
  vizMode,
  showReachEnvelope,
  showEllipsoid,
  showSingularities,
  showObstacles,
  showTargetZoneBox,
  publishPointActive,
  pinGroundZ = 0.25,
  onPointClicked,
  onViewerReady,
}: ZenohViewportProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const viewerRef = useRef<CreatedViewer | null>(null);
  const handlesRef = useRef<{
    envelope?: DisplayHandle;
    reachEnvelope?: DisplayHandle;
    singularities?: DisplayHandle;
    gizmos?: DisplayHandle;
    obstacleBoxes?: DisplayHandle;
    targetZone?: DisplayHandle;
    ellipsoid?: DisplayHandle;
    grid?: DisplayHandle;
    cloud?: DisplayHandle;
    obstacles?: DisplayHandle;
  }>({});
  const onPointClickedRef = useRef(onPointClicked);
  onPointClickedRef.current = onPointClicked;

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

        created.addDisplay("grid", {
          cells: 24,
          cellSize: 0.25,
          color: 0x262b36,
        });
        // Retry-resilient mesh fetcher so brief server restarts never permanently cache a failed STL/DAE fetch
        const resilientMeshFetch = async (url: string): Promise<Response> => {
          let lastErr: unknown;
          for (let attempt = 0; attempt < 3; attempt++) {
            try {
              const res = await fetch(url);
              if (res.ok || res.status === 404) return res;
              lastErr = new Error(`HTTP ${res.status}`);
            } catch (err) {
              lastErr = err;
            }
            await new Promise((r) => setTimeout(r, 250 * (attempt + 1)));
          }
          throw lastErr instanceof Error ? lastErr : new Error(String(lastErr));
        };
        created.addDisplay("robot-model", {
          topic: "/robot_description",
          mode: "tf",
          packageUrls: {
            magicreach_meshes: `${origin}/meshes`,
          },
          fetch: resilientMeshFetch,
          effort: false,
        });

        const envelope = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["iso_surface", "inscribed_shape", "slice_plane"],
        });
        const reachEnvelope = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["reach_envelope"],
        });
        const singularities = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["singularities"],
        });
        const gizmos = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["approach_cone", "spin_spiral"],
        });
        const obstacleBoxes = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["obstacles"],
        });
        const targetZone = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["target_zone_box"],
        });
        const ellipsoid = created.addDisplay("marker-array", {
          topic: "/magicreach/live_gizmos",
          qos: QoS.transientLocal,
          namespaces: ["ellipsoid"],
        });
        const grid = created.addDisplay("marker-array", {
          topic: "/magicreach/workspace_markers",
          qos: QoS.transientLocal,
          namespaces: ["target_grid"],
          alpha: 0,
        });
        const cloud = created.addDisplay("point-cloud", {
          topic: "/magicreach/workspace_cloud",
          qos: QoS.transientLocal,
          colorBy: "rgb",
          alpha: 0.0,
          size: 0.001,
          sizeMetres: true,
        });
        const obstacles = created.addDisplay("interactive-markers", {
          namespace: "/magicreach/obstacles",
          showDescriptions: true,
          showAxes: false,
          feedbackRate: 20,
        });
        created.addDisplay("marker-array", {
          topic: "/magicreach/waypoints",
          qos: QoS.transientLocal,
        });
        created.addDisplay("marker-array", {
          topic: "/magicreach/replay_markers",
          qos: QoS.transientLocal,
        });

        handlesRef.current = {
          envelope,
          reachEnvelope,
          singularities,
          gizmos,
          obstacleBoxes,
          targetZone,
          ellipsoid,
          grid,
          cloud,
          obstacles,
        };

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

  // Update RViz display visibility & GPU point-cloud coloring live (zero lost latched markers)
  useEffect(() => {
    const {
      envelope,
      reachEnvelope,
      singularities,
      obstacleBoxes,
      targetZone,
      ellipsoid,
      grid,
      cloud,
      obstacles,
    } = handlesRef.current;
    if (!envelope || !cloud) return;

    envelope.setOptions({ alpha: vizMode === "bubbles" ? 1.0 : 0.0 });
    reachEnvelope?.setOptions({ alpha: vizMode === "bubbles" && showReachEnvelope ? 1.0 : 0.0 });
    singularities?.setOptions({ alpha: showSingularities ? 1.0 : 0.0 });
    grid?.setOptions({ alpha: vizMode === "target-grid" ? 1.0 : 0.0 });
    ellipsoid?.setOptions({ alpha: showEllipsoid ? 1.0 : 0.0 });
    obstacleBoxes?.setOptions({ alpha: showObstacles ? 1.0 : 0.0 });
    targetZone?.setOptions({ alpha: showTargetZoneBox || vizMode === "target-grid" ? 1.0 : 0.0 });

    const isCloud =
      vizMode === "useful" ||
      vizMode === "manipulability" ||
      vizMode === "torque" ||
      vizMode === "velocity" ||
      vizMode === "roll";

    if (!isCloud) {
      cloud.setOptions({ alpha: 0.0, size: 0.001 });
    } else if (vizMode === "useful") {
      cloud.setOptions({ alpha: 0.85, size: 0.02, colorBy: "rgb" });
    } else if (vizMode === "manipulability") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "manipulability",
        min: 0,
        max: 1,
        colormap: "viridis",
      });
    } else if (vizMode === "torque") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "torque",
        min: 0,
        max: 1.2,
        colormap: "turbo",
      });
    } else if (vizMode === "velocity") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "speed",
        min: 0,
        max: 2.0,
        colormap: "turbo",
      });
    } else if (vizMode === "roll") {
      cloud.setOptions({
        alpha: 0.85,
        size: 0.02,
        colorBy: "intensity",
        field: "spin",
        min: 0,
        max: 360,
        colormap: "viridis",
      });
    }

    if (obstacles) {
      obstacles.setOptions({ showDescriptions: showObstacles });
    }
  }, [vizMode, showReachEnvelope, showEllipsoid, showSingularities, showObstacles, showTargetZoneBox]);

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
}
