// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// Opens a finished robot with MuJoCo's own web build and lets it stand for two seconds.
// Used by the page's worker and by tests/pyodide_runner.mjs.

export function tryRobot(mujoco, xml, meshes, signals) {
  // meshes: [name as in robot.xml, Uint8Array]. Throws if MuJoCo refuses the robot.
  const vfs = new mujoco.MjVFS();
  let model = null;
  let data = null;
  try {
    for (const [name, bytes] of meshes) vfs.addBuffer(name, bytes);
    model = mujoco.MjModel.from_xml_string(xml, vfs);
    data = new mujoco.MjData(model);
    for (const s of signals) data.ctrl[s.actuator_id] = s.start;
    while (data.time < 2) mujoco.mj_step(model, data);
    const [, x, y] = data.qpos.slice(3, 7); // the robot's turn, as w x y z
    const lean = (Math.acos(Math.max(-1, Math.min(1, 1 - 2 * (x * x + y * y)))) * 180) / Math.PI;
    if (!Number.isFinite(lean)) throw new Error("the robot became unstable");
    return { lean, actuators: model.nu, bodies: model.nbody };
  } finally {
    if (data) data.delete();
    if (model) model.delete();
    vfs.delete();
  }
}
