# AI Task Assistant & Configuration Envisioner

> **30-Second Workflow Summary**
>
> Type your task in plain English (e.g., *"Scan a 35×30 cm patient torso with a 2.5 kg ultrasound probe"*). MagicReach extracts 3D target bounds, approach cones, payloads, and keep-out obstacles, **asks clickable clarifying questions** for any missing parameters, maps the 3D useful workspace, and **envisions 6 mount archetypes + 11 alternative arms** that you can preview as translucent 3D ghosts and apply in one click.

---

## 1. Natural Language Constraint Extraction & Clarifying Questions

```mermaid
sequenceDiagram
    participant User
    participant UI as Task AI Sidebar
    participant API as /api/assistant
    participant Engine as LLM or Built-in NLP
    participant Worker as Kinematics Worker

    User->>UI: "Pick parts from a 40x30cm tray"
    UI->>API: POST message + currentTask + robotSummary
    API->>Engine: Extract taskPatch + detect missing constraints
    Engine-->>UI: Updated TaskConstraintSpec + Clarifying Chips (Payload? Approach? Obstacles?)
    UI->>Worker: Re-analyze 3D workspace & envision configs
    User->>UI: Clicks chip "1.5 kg (Standard Gripper + Part)"
    UI->>API: Refines task spec & closes ambiguity
    Worker-->>UI: Updated 3D heatmap + 30-Second Decision Brief
```

### What the Built-in Robotics NLP Engine Understands (Zero API Keys Required)
- **Domain Presets:** `surgical`/`ultrasound`/`medical` (tight dexterity + 1.4× torque safety), `palletizing`, `shelf`/`CNC`/`machine tending` (horizontal `+X` insertion), `deep bin`/`crate` (adds front bin rim collision wall), `PCB`/`soldering`/`inspection`/`pipetting` (flat surface ±18° vertical).
- **Dimensions & Distances:** `"45x35cm"`, `"0.6m by 0.4m by 0.2m"`, `"500 × 300 mm"`, `"at 55cm away"`, `"height 40cm"`.
- **Payload Weights:** `"2.5 kg"`, `"500g"`, `"8 lbs"`, `"lightweight"`, `"heavy"`.
- **Approach Orientation & Tilt Cones:** `"top-down"`/`"vertical"`, `"horizontal"`/`"front insertion"`, `"bottom-up"`, `"any orientation"`, `"within ±20 deg"`, `"strict"`, `"flexible"`.
- **Scene Obstacles:** `"workbench only"`, `"rear wall"`, `"side partition"`, `"fume hood"`/`"overhead enclosure"`, `"bin rim"`, `"no obstacles"`.

### Enabling External LLMs (Optional)
MagicReach supports **Google Gemini** (default), **OpenAI**, and **Anthropic Claude** through two options:

1. **Server `.env.local`** (keys never exposed to browser):
   ```bash
   MAGICREACH_LLM_PROVIDER=gemini
   GEMINI_API_KEY=your_key_here
   GEMINI_MODEL=gemini-2.5-flash
   ```
   Or set `OPENAI_API_KEY` / `ANTHROPIC_API_KEY`.
2. **In-App Settings Modal (BYOK):** Click the top-right AI status pill to pick `Auto`, `Built-in Robotics NLP Engine`, `Google Gemini`, `OpenAI`, or `Anthropic Claude` for the current session.

If a key is missing or an upstream LLM call fails, `/api/assistant` transparently falls back to the built-in deterministic parser so the studio never breaks.

---

## 2. Configuration Envisioner (Maximizing Useful Workspace)

When a standard tabletop mount fails due to collisions, approach limits, or singularities, the **Envision** tab (`src/lib/kinematics/optimizer.ts`) systematically tests **6 physical mounting & tooling configurations** for your current arm plus benchmarks **alternative arms** from the 12-arm catalog:

| # | Configuration Archetype | What It Changes | When It Wins |
| --- | --- | --- | --- |
| 1 | **Optimized Tabletop Placement** | Moves base horizontally to ~56% of `maxReachM` from target centroid | Eliminates over-extension singularities & reduces shoulder lever arm torque |
| 2 | **Elevated Pedestal Mount** | Raises base $+16\text{ to }+42\text{ cm}$ above the workbench | Clears tabletop obstacles, bin rims, and fixtures while keeping upright geometry |
| 3 | **Overhead / Ceiling Inverted Mount** | Rotates base $180^\circ$ (`roll = π`) above target top face | Massive boost for **top-down bin picking** & tray sorting; zero table collisions |
| 4 | **35° Forward-Tilted Pedestal** | Pitches base $+35^\circ$ toward the task centroid | Rotates the vertical shoulder singularity cone completely out of the work zone |
| 5 | **Rear Wall Horizontal Mount** | Mounts base horizontally (`pitch = 90°`) on rear bulkhead | Frees floor/bench space; excels at **shelf picking & horizontal CNC loading** |
| 6 | **Extended Reach + 45° Angled Wrist TCP** | Adds 140 mm TCP extension + $45^\circ$ pitch bracket | Lets 4-DOF / 5-DOF hobbyist arms hit constrained approach angles without hitting wrist stops |

### Comparing Visually with 3D Ghost Overlays
- **Hover** any candidate card in the **Envision** tab to project a translucent purple holographic ghost of that arm + mount directly in the 3D scene alongside your current arm.
- Click **Ghost** to pin the comparison while orbiting/slicing the 3D viewport.
- Click **Apply** (or **Apply Top Fix** in the 30-Second Decision Brief) to immediately switch arm/mount and recompute the full high-resolution workspace.
