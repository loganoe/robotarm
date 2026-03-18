/**
 * Inverse Kinematics Solver — 4DOF Robot Arm
 *
 * Robot structure (all lengths in mm):
 *   Joint 1 — Base rotation (yaw around Z-axis)
 *   Joint 2 — Shoulder pitch
 *   Joint 3 — Elbow pitch
 *   Joint 4 — Wrist pitch (auto-levelled: always parallel to table)
 *
 *   Base height (floor → shoulder pivot): 100 mm
 *   L1 (shoulder → elbow):               222 mm
 *   L2 (elbow → wrist):                  234 mm
 *
 * Angle conventions (output in degrees):
 *
 *   θ1 — Base yaw       0° = forward (+Y axis), positive = rotate right
 *
 *   θ2 — Shoulder pitch 0° = arm pointing STRAIGHT UP (vertical)
 *                       +° = tilting the upper arm FORWARD (toward target)
 *                       -° = tilting backward
 *
 *   θ3 — Elbow joint    0° = fully extended (collinear with upper arm)
 *                       +° = elbow-UP config  (forearm bends toward body/inward)
 *                       -° = elbow-DOWN config
 *
 *   θ4 — Wrist pitch    Auto-set so the wrist is horizontal (parallel to table)
 *                       θ4 = θ2 + θ3 − 90°
 *
 * All-zero pose: arm points straight up. θ4 = −90° to keep wrist level.
 *
 * Origin: floor directly below the base rotation axis.
 */

"use strict";

// ─── Robot Parameters ────────────────────────────────────────────────────────
const BASE_HEIGHT = 100; // mm  (floor to shoulder pivot)
const L1 = 222; // mm  (shoulder → elbow)
const L2 = 234; // mm  (elbow   → wrist)

// ─── Math Helpers ─────────────────────────────────────────────────────────────
const toRad = (deg) => (deg * Math.PI) / 180;
const toDeg = (rad) => (rad * 180) / Math.PI;
const clamp = (v, lo, hi) => Math.min(Math.max(v, lo), hi);

// ─── Forward Kinematics ───────────────────────────────────────────────────────
/**
 * Compute wrist position from joint angles (world frame, mm).
 *
 * @param {number} theta1  Base yaw  (deg, 0 = +Y forward)
 * @param {number} theta2  Shoulder  (deg, 0 = straight up, + = forward)
 * @param {number} theta3  Elbow     (deg, 0 = extended,    + = elbow-up)
 * @returns {{ x, y, z }}
 */
function forwardKinematics(theta1, theta2, theta3) {
  const t1 = toRad(theta1);
  const t2 = toRad(theta2);
  const t3 = toRad(theta3);

  // Geometric angle of upper arm from horizontal:
  //   θ2 = 0 → straight up = 90° from horizontal
  //   θ2 positive → tilting forward → geometric angle decreases below 90°
  const absShoulderAngle = Math.PI / 2 - t2;

  // θ3 positive (elbow-up) means the forearm bends "inward/backward"
  // relative to the upper arm direction, so we subtract it:
  const absForearmAngle = absShoulderAngle - t3;

  // Radial reach and height of wrist
  const r_sag =
    L1 * Math.cos(absShoulderAngle) + L2 * Math.cos(absForearmAngle);
  const z =
    BASE_HEIGHT +
    L1 * Math.sin(absShoulderAngle) +
    L2 * Math.sin(absForearmAngle);

  // θ1 = 0 points along +Y, so: x = r*sin(t1), y = r*cos(t1)
  return {
    x: +(r_sag * Math.sin(t1)).toFixed(3),
    y: +(r_sag * Math.cos(t1)).toFixed(3),
    z: +z.toFixed(3),
  };
}

// ─── Inverse Kinematics ───────────────────────────────────────────────────────
/**
 * Solve IK for a target wrist position in mm (world frame).
 *
 * @param {number}  x, y, z  Target wrist position (mm)
 * @param {boolean} elbowUp  true = elbow-up / +θ3 (default), false = elbow-down / -θ3
 * @returns {{ theta1, theta2, theta3, theta4, reachable, warnings }}
 */
function solveIK(x, y, z, elbowUp = true) {
  const warnings = [];

  // ── θ1: base yaw ─────────────────────────────────────────────────────────
  // 0° = +Y axis → use atan2(x, y) so pointing along +Y gives 0°
  const theta1 = toDeg(Math.atan2(x, y));

  // ── Project into the 2-D sagittal plane ──────────────────────────────────
  const r_horiz = Math.sqrt(x * x + y * y); // horizontal distance from base axis
  const zRel = z - BASE_HEIGHT; // height above shoulder pivot

  const dist = Math.sqrt(r_horiz * r_horiz + zRel * zRel);
  const maxReach = L1 + L2;
  const minReach = Math.abs(L1 - L2);

  if (dist > maxReach) {
    warnings.push(
      `Target beyond max reach: ${dist.toFixed(1)} mm > ${maxReach} mm. ` +
        `Solving for nearest point along that direction.`,
    );
  }
  if (dist < minReach) {
    warnings.push(
      `Target too close: ${dist.toFixed(1)} mm < min reach ${minReach} mm. ` +
        `Solving for nearest reachable point.`,
    );
  }

  const d = clamp(dist, minReach + 1e-9, maxReach - 1e-9);

  // ── θ3: elbow bending angle ──────────────────────────────────────────────
  //
  //   d² = L1² + L2² + 2·L1·L2·cos(θ3)
  //   → cos(θ3) = (d² − L1² − L2²) / (2·L1·L2)
  //
  //   θ3 = 0  → fully extended (d = L1 + L2)
  //   θ3 > 0  → elbow-up  (forearm bends toward body)
  //   θ3 < 0  → elbow-down

  const cosTheta3 = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  const theta3Mag = toDeg(Math.acos(clamp(cosTheta3, -1, 1)));
  const theta3 = elbowUp ? theta3Mag : -theta3Mag;

  // ── θ2: shoulder angle ───────────────────────────────────────────────────
  //
  //   phi  = angle of shoulder-to-wrist line above horizontal
  //   beta = angle at shoulder inside the IK triangle (law of cosines)
  //   theta2_geo = geometric shoulder angle from horizontal
  //   theta2     = 90° − theta2_geo  (convert to "0 = vertical, + = forward")

  const phi = toDeg(Math.atan2(zRel, r_horiz));
  const cosBeta = (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d);
  const beta = toDeg(Math.acos(clamp(cosBeta, -1, 1)));

  // Elbow-up:   shoulder aims above the shoulder-wrist line → theta2_geo = phi + beta
  // Elbow-down: shoulder aims below                         → theta2_geo = phi - beta
  const theta2_geo = elbowUp ? phi + beta : phi - beta;
  const theta2 = 90 - theta2_geo;

  // ── θ4: wrist level compensation ─────────────────────────────────────────
  //
  //   θ4 = 0  → wrist inline with forearm (collinear)
  //   θ4 > 0  → wrist tilts upward  relative to forearm
  //   θ4 < 0  → wrist tilts downward relative to forearm
  //
  //   absShoulderAngle (from horizontal) = 90° − θ2
  //   absForearmAngle  (from horizontal) = (90° − θ2) − θ3
  //   For horizontal hand:  forearmAngle + θ4 = 0
  //   → θ4 = −(90° − θ2 − θ3) = θ2 + θ3 − 90°

  const theta4Raw = theta2 + theta3 - 90;

  // Wrist servo limited to ±90°
  const WRIST_LIMIT = 90;
  let theta4 = theta4Raw;
  if (Math.abs(theta4Raw) > WRIST_LIMIT) {
    warnings.push(
      `Wrist angle ${theta4Raw.toFixed(1)}° exceeds ±${WRIST_LIMIT}° servo limit. ` +
        `Clamped to ${clamp(theta4Raw, -WRIST_LIMIT, WRIST_LIMIT).toFixed(1)}° — ` +
        `wrist cannot be perfectly level at this target.`,
    );
    theta4 = clamp(theta4Raw, -WRIST_LIMIT, WRIST_LIMIT);
  }

  return {
    theta1: +theta1.toFixed(4),
    theta2: +theta2.toFixed(4),
    theta3: +theta3.toFixed(4),
    theta4: +theta4.toFixed(4),
    reachable: warnings.length === 0,
    warnings,
  };
}

// ─── Pretty Console Output ────────────────────────────────────────────────────
function printResult(point, solution) {
  const { x, y, z } = point;
  const { theta1, theta2, theta3, theta4, reachable, warnings } = solution;
  const line = "─".repeat(60);

  console.log(line);
  console.log(`  Target  →  X: ${x} mm   Y: ${y} mm   Z: ${z} mm`);
  console.log(line);

  if (warnings.length) {
    warnings.forEach((w) => console.warn(`  ⚠  ${w}`));
    console.log();
  }

  console.log(
    `  Reachable    :  ${reachable ? "✓ Yes" : "✗ No  (clamped to workspace boundary)"}`,
  );
  console.log();
  console.log(
    `  θ1  Base     :  ${String(theta1.toFixed(2)).padStart(9)}°   (yaw,     0° = +Y forward)`,
  );
  console.log(
    `  θ2  Shoulder :  ${String(theta2.toFixed(2)).padStart(9)}°   (pitch,   0° = straight up, +° = forward)`,
  );
  console.log(
    `  θ3  Elbow    :  ${String(theta3.toFixed(2)).padStart(9)}°   (pitch,   0° = extended,   +° = elbow-up)`,
  );
  console.log(
    `  θ4  Wrist    :  ${String(theta4.toFixed(2)).padStart(9)}°   (pitch,   auto-levelled, parallel to table)`,
  );
  console.log(line);
}

// ─── Solve, Print & Verify ────────────────────────────────────────────────────
function solveAndPrint(x, y, z, elbowUp = true) {
  const sol = solveIK(x, y, z, elbowUp);
  printResult({ x, y, z }, sol);

  const fk = forwardKinematics(sol.theta1, sol.theta2, sol.theta3);
  const err = Math.sqrt((fk.x - x) ** 2 + (fk.y - y) ** 2 + (fk.z - z) ** 2);

  // Wrist absolute angle from horizontal = (90° - θ2) - θ3 + θ4  (should = 0)
  const wristAngle = 90 - sol.theta2 - sol.theta3 + sol.theta4;

  console.log(
    `  FK verify    →  X: ${fk.x}  Y: ${fk.y}  Z: ${fk.z}` +
      `   (position error: ${err.toFixed(3)} mm)`,
  );
  console.log(
    `  Wrist angle  →  ${wristAngle.toFixed(4)}° from horizontal   (0° = perfectly level)`,
  );
  console.log();

  return sol;
}

// ─── CLI Entry Point ──────────────────────────────────────────────────────────
// Usage:  node ik_solver.js <x> <y> <z> [elbow-up|elbow-down]
const args = process.argv.slice(2);

if (args.length >= 3) {
  const [x, y, z] = args.map(Number);
  const elbowUp = args[3] !== "elbow-down";
  solveAndPrint(x, y, z, elbowUp);
} else {
  console.log("\n  No arguments — running demo points.\n");
  console.log("  Usage: node ik_solver.js <x> <y> <z> [elbow-up|elbow-down]\n");

  console.log("  — Original reported case —\n");
  solveAndPrint(0, 100, 100, true); // should give θ1=0, θ2 small+, θ3 large+

  console.log(
    "  — All-zero pose verification (should be straight up: X=0 Y=0 Z=556) —\n",
  );
  console.log("  FK(0,0,0) →", forwardKinematics(0, 0, 0), "\n");

  console.log("  — General demo —\n");
  solveAndPrint(0, 300, 100, true); // Straight ahead
  solveAndPrint(150, 150, 200, true); // Diagonal raised
  solveAndPrint(150, 150, 200, false); // Same point, elbow-down
  solveAndPrint(0, 450, 100, true); // Near max reach (will warn)
}

module.exports = { solveIK, forwardKinematics, solveAndPrint };
