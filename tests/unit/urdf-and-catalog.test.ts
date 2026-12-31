import { describe, expect, it } from "vitest";
import JSZip from "jszip";
import {
  computeForwardKinematics,
  computeManipulabilityEllipsoid,
  computeStaticTorques,
  DEFAULT_MOUNT,
  parseUrdf,
  parseUrdfFromZip,
  vec3Dist,
  vec3Len,
} from "../../src/lib/kinematics";
import { getRobotById, getRobotCatalog } from "../../src/lib/robots/catalog";

describe("URDF Parser Error Handling", () => {
  it("throws on malformed/non-XML strings and missing <robot> root", () => {
    expect(() => parseUrdf("this is not xml at all")).toThrow(/missing <robot>/i);
    expect(() => parseUrdf("<world><link name='a'/></world>")).toThrow(/missing <robot>/i);
    expect(() => parseUrdf("")).toThrow(/missing <robot>/i);
  });

  it("throws when URDF has zero links", () => {
    expect(() => parseUrdf(`<?xml version="1.0"?><robot name="empty_bot"></robot>`)).toThrow(
      /no <link>/i
    );
  });

  it("throws when URDF has only fixed joints and zero movable joints", () => {
    const fixedOnly = `<?xml version="1.0"?>
    <robot name="statue">
      <link name="base"/>
      <link name="top"/>
      <joint name="weld" type="fixed">
        <parent link="base"/><child link="top"/>
        <origin xyz="0 0 0.5" rpy="0 0 0"/>
      </joint>
    </robot>`;
    expect(() => parseUrdf(fixedOnly)).toThrow(/no movable/i);
  });

  it("throws when ZIP archive contains no .urdf file", async () => {
    const zip = new JSZip();
    zip.file("meshes/link.stl", new Uint8Array([0, 1, 2]));
    zip.file("README.txt", "no urdf here");
    const buf = await zip.generateAsync({ type: "uint8array" });
    await expect(parseUrdfFromZip(buf, "empty.zip")).rejects.toThrow(/no \.urdf/i);
  });
});

describe("URDF Parser Feature Coverage", () => {
  it("parses revolute, continuous, prismatic, and fixed joints accurately", () => {
    const urdf = `<?xml version="1.0"?>
    <robot name="mixed_joints_arm">
      <link name="base_link"/>
      <joint name="j_base_fixed" type="fixed">
        <parent link="base_link"/><child link="pedestal"/>
        <origin xyz="0 0 0.1" rpy="0 0 0"/>
      </joint>
      <link name="pedestal"/>
      <joint name="j_cont" type="continuous">
        <parent link="pedestal"/><child link="turret"/>
        <origin xyz="0 0 0.05" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
      </joint>
      <link name="turret"/>
      <joint name="j_pris" type="prismatic">
        <parent link="turret"/><child link="slider"/>
        <origin xyz="0.1 0 0" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
        <limit lower="0.0" upper="0.4" effort="80" velocity="0.5"/>
      </joint>
      <link name="slider"/>
      <joint name="j_rev" type="revolute">
        <parent link="slider"/><child link="tip"/>
        <origin xyz="0.2 0 0" rpy="0 0 0"/>
        <axis xyz="0 1 0"/>
        <limit lower="-1.5" upper="1.5" effort="30" velocity="2.0"/>
      </joint>
      <link name="tip"/>
    </robot>`;

    const model = parseUrdf(urdf);
    expect(model.dof).toBe(3);
    expect(model.chainJoints.length).toBe(4);
    expect(model.activeJoints.map((j) => j.type)).toEqual([
      "continuous",
      "prismatic",
      "revolute",
    ]);
    expect(model.activeJoints[0].limit.lower).toBeCloseTo(-2 * Math.PI, 6);
    expect(model.activeJoints[0].limit.upper).toBeCloseTo(2 * Math.PI, 6);
    expect(model.activeJoints[1].limit.lower).toBe(0);
    expect(model.activeJoints[1].limit.upper).toBe(0.4);

    // Verify prismatic translation & continuous unclamped angle in FK
    const zeroTcp = { ...DEFAULT_MOUNT, tcpOffset: [0, 0, 0] as [number, number, number] };
    const fk = computeForwardKinematics(model, [Math.PI / 2, 0.25, 0], zeroTcp);
    // Rotating +X (0.1 + 0.2 = 0.3) by +90 deg about Z maps to +Y = 0.3; Z = 0.1 + 0.05 + 0.25 = 0.40
    expect(vec3Dist(fk.tcpPosition, [0, 0.3, 0.4])).toBeLessThan(1e-6);
  });

  it("resolves global named materials and inline RGBA materials to hex colors", () => {
    const urdf = `<?xml version="1.0"?>
    <robot name="colored_arm">
      <material name="cobalt">
        <color rgba="0.0 0.5 1.0 1.0"/>
      </material>
      <link name="base_link">
        <visual>
          <geometry><box size="0.1 0.1 0.1"/></geometry>
          <material name="cobalt"/>
        </visual>
      </link>
      <joint name="j1" type="revolute">
        <parent link="base_link"/><child link="arm_link"/>
        <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 1 0"/>
        <limit lower="-1.5" upper="1.5" effort="20" velocity="2"/>
      </joint>
      <link name="arm_link">
        <visual>
          <geometry><cylinder radius="0.03" length="0.2"/></geometry>
          <material name="inline_red"><color rgba="1.0 0.0 0.0 1.0"/></material>
        </visual>
        <visual>
          <geometry><sphere radius="0.02"/></geometry>
          <material name="cobalt"/>
        </visual>
      </link>
    </robot>`;

    const model = parseUrdf(urdf);
    expect(model.links["base_link"].visuals[0].color).toBe("#0080ff");
    expect(model.links["arm_link"].visuals[0].color).toBe("#ff0000");
    expect(model.links["arm_link"].visuals[1].color).toBe("#0080ff");
  });

  it("selects longest active chain in branching trees and respects explicit tipLink override", () => {
    const branchingUrdf = `<?xml version="1.0"?>
    <robot name="branching_bot">
      <link name="base"/>
      <!-- Short branch (1 active joint) defined FIRST -->
      <joint name="short_j1" type="revolute">
        <parent link="base"/><child link="camera_mount"/>
        <origin xyz="0 0.1 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/>
      </joint>
      <link name="camera_mount"/>

      <!-- Main arm branch (3 active joints) defined SECOND -->
      <joint name="arm_j1" type="revolute">
        <parent link="base"/><child link="a1"/>
        <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
        <limit lower="-3" upper="3" effort="20" velocity="2"/>
      </joint>
      <link name="a1"/>
      <joint name="arm_j2" type="revolute">
        <parent link="a1"/><child link="a2"/>
        <origin xyz="0 0 0.25" rpy="0 0 0"/><axis xyz="0 1 0"/>
        <limit lower="-2" upper="2" effort="20" velocity="2"/>
      </joint>
      <link name="a2"/>
      <joint name="arm_j3" type="revolute">
        <parent link="a2"/><child link="arm_tip"/>
        <origin xyz="0.25 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
        <limit lower="-2" upper="2" effort="20" velocity="2"/>
      </joint>
      <link name="arm_tip"/>

      <!-- Secondary shorter branch (2 active joints) defined LAST -->
      <joint name="aux_j1" type="revolute">
        <parent link="a1"/><child link="aux_tip"/>
        <origin xyz="0.1 0.1 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/>
      </joint>
      <link name="aux_tip"/>
    </robot>`;

    // Default selects longest active chain -> arm_tip (3 DOF)
    const defaultModel = parseUrdf(branchingUrdf);
    expect(defaultModel.tipLink).toBe("arm_tip");
    expect(defaultModel.dof).toBe(3);

    // Explicit tipLink on branch defined AFTER longest branch
    const auxModel = parseUrdf(branchingUrdf, { tipLink: "aux_tip" });
    expect(auxModel.tipLink).toBe("aux_tip");
    expect(auxModel.dof).toBe(2);

    // Explicit tipLink on branch defined BEFORE longest branch (order-independence!)
    const camModel = parseUrdf(branchingUrdf, { tipLink: "camera_mount" });
    expect(camModel.tipLink).toBe("camera_mount");
    expect(camModel.dof).toBe(1);
  });

  it("extracts URDF & meshes from ZIP, ignores __MACOSX metadata, and resolves package:// paths", async () => {
    const validUrdf = `<?xml version="1.0"?>
    <robot name="zip_arm">
      <link name="base_link">
        <visual><geometry><mesh filename="package://my_pkg/meshes/Base_Link.STL" scale="1 1 1"/></geometry></visual>
      </link>
      <joint name="j1" type="revolute">
        <parent link="base_link"/><child link="link1"/>
        <origin xyz="0 0 0.2" rpy="0 0 0"/><axis xyz="0 0 1"/>
        <limit lower="-3.14" upper="3.14" effort="30" velocity="2"/>
      </joint>
      <link name="link1">
        <visual><geometry><mesh filename="package://my_pkg/meshes/arm.obj"/></geometry></visual>
      </link>
    </robot>`;

    const zip = new JSZip();
    // macOS junk files that must be ignored
    zip.file("__MACOSX/my_pkg/._robot.urdf", "corrupt macos fork");
    zip.file("__MACOSX/my_pkg/meshes/._Base_Link.STL", new Uint8Array([9, 9]));
    // Real files
    zip.file("my_pkg/urdf/robot.urdf", validUrdf);
    zip.file("my_pkg/meshes/Base_Link.STL", new Uint8Array([10, 20, 30]));
    zip.file("my_pkg/meshes/arm.obj", new Uint8Array([40, 50, 60, 70]));

    const buf = await zip.generateAsync({ type: "uint8array" });
    const model = await parseUrdfFromZip(buf, "my_pkg.zip");

    expect(model.dof).toBe(1);
    expect(model.baseLink).toBe("base_link");
    expect(model.tipLink).toBe("link1");
    expect(model.meshBuffers).toBeDefined();
    // Full path, original basename, and lowercase basename all indexed
    expect(model.meshBuffers!["my_pkg/meshes/Base_Link.STL"]).toEqual(new Uint8Array([10, 20, 30]));
    expect(model.meshBuffers!["Base_Link.STL"]).toEqual(new Uint8Array([10, 20, 30]));
    expect(model.meshBuffers!["base_link.stl"]).toEqual(new Uint8Array([10, 20, 30]));
    expect(model.meshBuffers!["arm.obj"]).toEqual(new Uint8Array([40, 50, 60, 70]));
    // __MACOSX junk must NOT be indexed
    expect(model.meshBuffers!["._Base_Link.STL"]).toBeUndefined();
  });
});

describe("Built-in 12-Arm Catalog Invariants", () => {
  const catalog = getRobotCatalog();

  it("contains exactly 12 unique arms with valid metadata", () => {
    expect(catalog.length).toBe(12);
    const uniqueIds = new Set(catalog.map((r) => r.id));
    expect(uniqueIds.size).toBe(12);
    for (const arm of catalog) {
      expect(getRobotById(arm.id)?.id).toBe(arm.id);
      expect(arm.maxReachM).toBeGreaterThan(0.2);
      expect(arm.payloadKg).toBeGreaterThan(0);
      expect(arm.dof).toBe(arm.activeJoints.length);
      expect(arm.homeAngles.length).toBe(arm.dof);
    }
  });

  it("passes URDF round-trip, home-angle limit checks, and finite FK/manipulability for all 12 arms", () => {
    for (const arm of catalog) {
      // 1. Valid URDF XML and faithful parseUrdf round-trip
      expect(arm.urdfXml).toContain("<?xml");
      expect(arm.urdfXml).toContain(`<robot name="${arm.id}">`);
      expect(arm.urdfXml).toContain("</robot>");

      const reparsed = parseUrdf(arm.urdfXml);
      expect(reparsed.dof).toBe(arm.dof);
      expect(reparsed.baseLink).toBe(arm.baseLink);
      expect(reparsed.tipLink).toBe(arm.tipLink);
      expect(reparsed.activeJoints.map((j) => j.name)).toEqual(
        arm.activeJoints.map((j) => j.name)
      );

      // 2. Every home angle strictly inside [lower, upper]
      for (let i = 0; i < arm.dof; i++) {
        const j = arm.activeJoints[i];
        const q = arm.homeAngles[i];
        expect(Number.isFinite(q)).toBe(true);
        expect(q).toBeGreaterThanOrEqual(j.limit.lower);
        expect(q).toBeLessThanOrEqual(j.limit.upper);
        expect(j.limit.upper).toBeGreaterThan(j.limit.lower);
        expect(j.limit.effort).toBeGreaterThan(0);
        expect(j.limit.velocity).toBeGreaterThan(0);
      }

      // 3. Finite FK, valid unit toolAxis, finite manipulability, finite torque at home pose
      const fk = computeForwardKinematics(arm, arm.homeAngles, DEFAULT_MOUNT);
      expect(fk.tcpPosition.every(Number.isFinite)).toBe(true);
      expect(vec3Len(fk.toolAxis)).toBeCloseTo(1, 8);

      const ell = computeManipulabilityEllipsoid(fk);
      expect(Number.isFinite(ell.yoshikawa)).toBe(true);
      expect(ell.yoshikawa).toBeGreaterThanOrEqual(0);
      expect(ell.isotropy).toBeGreaterThanOrEqual(0);
      expect(ell.isotropy).toBeLessThanOrEqual(1);

      const tau = computeStaticTorques(arm, fk, arm.payloadKg * 0.5);
      expect(tau.torquesNm.length).toBe(arm.dof);
      expect(tau.torquesNm.every(Number.isFinite)).toBe(true);
      expect(Number.isFinite(tau.maxTorqueRatio)).toBe(true);
    }
  });
});
