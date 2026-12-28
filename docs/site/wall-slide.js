// Project the rejected motion onto the local wall tangent. The Jacobian
// maps a small change in joint angles to movement of the contact point.
// Validate every corrected pose against the entire visible shaft.
export class WallSlide {
  constructor(mj, model, guard, followers) {
    this.mj = mj;
    this.model = model;
    this.guard = guard;
    this.jacobian = new mj.DoubleBuffer(3 * model.nv);
    this.delta = new mj.DoubleBuffer(model.nv);
    this.weights = new Float64Array(model.nv);
    this.followers = followers;
    // v1 also has rod torsion coordinates after the steering hinges.
    for (let id = 0; id < model.njnt; id++) {
      const name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_JOINT.value, id);
      if (/^section_[12]_joint_\d+_[yz]$/.test(name)) this.weights[model.jnt_dofadr[id]] = 1;
    }
  }

  resolve(data, previous, dt, insertion) {
    const { mj, model, guard, weights } = this;
    const n = model.nv;
    const delta = this.delta.GetView();
    // Only joints outside the support may yield. Keep the insertion
    // coordinate fixed so a correction can never drive the scope forward.
    for (const { dof, guideExit } of this.followers) {
      weights.fill(insertion > guideExit ? .025 : 0, dof, dof + 3);
    }
    for (let iteration = 0; iteration < 14; iteration++) {
      const hit = guard.hit;
      if (!hit || guard.gap < 0 || guard.gap > .003) break;
      mj.mj_comPos(model, data);
      mj.mj_jac(model, data, this.jacobian, null, hit.next.toArray(), model.geom_bodyid[hit.id]);
      const j = this.jacobian.GetView();
      const normal = guard.normal;
      let norm = 0;
      for (let i = 0; i < n; i++) {
        const g = j[i] * normal.x + j[i + n] * normal.y + j[i + n * 2] * normal.z;
        delta[i] = g * weights[i];
        norm += g * delta[i];
      }
      if (norm < 1e-10) break;
      const scale = (guard.gap + .000017) / norm;
      for (let i = 0; i < n; i++) delta[i] *= scale;
      mj.mj_integratePos(model, data.qpos, delta, 1);
      mj.mj_kinematics(model, data);
      if (guard.accept(data)) {
        mj.mj_differentiatePos(model, data.qvel, dt, previous, data.qpos);
        data.qacc_warmstart.fill(0);
        return true;
      }
    }
    return false;
  }

  dispose() {
    this.jacobian.delete();
    this.delta.delete();
  }
}
