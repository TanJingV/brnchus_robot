import * as THREE from "three";

const forward = new THREE.Vector3(1, 0, 0);

// Operator-paced inverse kinematics, separate from the manual tendon dynamics.
// Fit actual link chords to a clearance-aware guide. Never move the rendered
// meshes independently of MuJoCo and never override a rejected wall check.
export class BendGuide {
  constructor(mj, model, data, feed, tip, guard, passive) {
    this.yielding = false;
    this.mj = mj;
    this.model = model;
    this.feed = feed;
    this.guard = guard;
    this.tip = tip;
    this.home = new THREE.Vector3().fromArray(data.site_xpos, 3 * tip);
    this.links = passive.slice(20).map(({ id, qpos, maximumAngle }) => ({
      qpos, limit: maximumAngle, ball: true, x: data.xanchor[3 * id],
    }));
    for (const section of [1, 2]) {
      for (let i = 0; i < 12; ++i) {
        const id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT.value, 'section_' + section + '_joint_' + i + '_y');
        this.links.push({
          qpos: model.jnt_qposadr[id], limit: model.jnt_range[2 * id + 1],
          x: data.xanchor[3 * id], section,
        });
      }
    }
    this.links.forEach((link, i) => {
      link.length = (this.links[i + 1]?.x ?? this.home.x) - link.x;
      if (!(link.length > 0)) throw new Error("Invalid guide link length");
    });
    this.active = this.links.filter(link => !link.ball);
    this.anchor = new THREE.Vector3();
    this.dir = new THREE.Vector3();
    this.temp = new THREE.Vector3();
    this.axis = new THREE.Vector3();
    this.rot = new THREE.Quaternion();
    this.local = new THREE.Quaternion();
    this.restore = new Float64Array(model.nq);
  }

  select(points, matrix) {
    const home = this.home;
    this.points = [home.clone()];
    for (const coords of points) {
      const p = new THREE.Vector3().fromArray(coords).applyMatrix4(matrix);
      if (p.x < home.x + .002 && this.points.length < 3) continue;
      if (this.points.at(-1).x < home.x + .045) {
        const t = THREE.MathUtils.smoothstep(p.x - home.x, 0, .045);
        p.y = THREE.MathUtils.lerp(home.y, p.y, t);
        p.z = THREE.MathUtils.lerp(home.z, p.z, t);
      }
      if (p.distanceToSquared(this.points.at(-1)) > 1e-14) this.points.push(p);
    }
    const end = this.points.at(-1);
    this.points.push(end.clone().addScaledVector(end.clone().sub(this.points.at(-2)).normalize(), .03));
  }

  fit(data, depth, proximal, distal) {
    const { links, points, home, anchor, dir, rot, local, temp, axis } = this;
    const q = data.qpos;
    q[this.feed] = depth;
    anchor.copy(home);
    anchor.x = links[0].x + depth;
    rot.identity();
    let k = 1;
    for (const link of links) {
      const len = link.length;
      if (anchor.x + len <= home.x && k === 1) {
        dir.copy(forward);
      } else {
        // Intersect the forward polyline with a sphere of the link length.
        while (k < points.length && points[k].distanceToSquared(anchor) < len * len) k++;
        if (k === points.length) return false;
        axis.subVectors(points[k], points[k - 1]).normalize();
        temp.subVectors(points[k - 1], anchor);
        const dot = temp.dot(axis);
        const gap = dot * dot + len * len - temp.lengthSq();
        dir.copy(temp).addScaledVector(axis, -dot + Math.sqrt(Math.max(0, gap))).normalize();
      }
      dir.applyQuaternion(local.copy(rot).invert());
      const a = link.qpos;
      if (link.ball) {
        local.setFromUnitVectors(forward, dir);
        const angle = 2 * Math.acos(Math.min(1, local.w));
        if (angle > link.limit) {
          axis.set(local.x, local.y, local.z).normalize();
          local.setFromAxisAngle(axis, link.limit);
        }
        q[a] = local.w; q[a + 1] = local.x; q[a + 2] = local.y; q[a + 3] = local.z;
      } else {
        const y = Math.atan2(-dir.z, dir.x);
        const z = Math.asin(THREE.MathUtils.clamp(dir.y, -1, 1));
        q[a] = y; q[a + 1] = z;
        const sy = Math.sin(y / 2), cy = Math.cos(y / 2);
        const sz = Math.sin(z / 2), cz = Math.cos(z / 2);
        local.set(sy * sz, sy * cz, cy * sz, cy * cz);
      }
      rot.multiply(local);
      anchor.addScaledVector(dir.copy(forward).applyQuaternion(rot), len);
    }
    // Distribute curvature that exceeds a hinge limit across adjacent hinges.
    // Preserve both the net bend and its first moment around the rigid sleeve.
    for (const axis of [0, 1]) {
      for (let pass = 0; pass < 12; ++pass) {
        let moved = false;
        for (let i = 0; i < this.active.length; ++i) {
          const joint = this.active[i], j = joint.qpos + axis;
          const extra = q[j] - THREE.MathUtils.clamp(q[j], -joint.limit, joint.limit);
          if (extra === 0) continue;
          q[j] -= extra;
          if (pass === 11 || Math.abs(extra) < .00001) continue;
          const left = this.active[i - 1], right = this.active[i + 1];
          const ratio = !left ? 0 : !right ? 1 : joint.length / (left.length + joint.length);
          if (left) q[left.qpos + axis] += ratio * extra;
          if (right) q[right.qpos + axis] += (1 - ratio) * extra;
          moved = true;
        }
        if (!moved) break;
      }
    }
    for (const link of this.active) {
      const control = link.section === 1 ? proximal : distal;
      const { qpos: a, limit } = link;
      q[a] = THREE.MathUtils.clamp(q[a] + .007 * control.y, -limit, limit);
      q[a + 1] = THREE.MathUtils.clamp(q[a + 1] - .007 * control.x, -limit, limit);
    }
    return true;
  }

  tryStep(data, depth, proximal, distal) {
    this.restore.set(data.qpos);
    if (this.fit(data, depth, proximal, distal)) {
      this.mj.mj_kinematics(this.model, data);
      if (this.yielding ? this.guard.acceptWithYield(data) : this.guard.accept(data)) return true;
    }
    data.qpos.set(this.restore);
    this.mj.mj_kinematics(this.model, data);
    return false;
  }
}
