import * as THREE from "three";

// MuJoCo resolves contact with a simplified flex. Independently check the
// rendered surface, including the wider couplers and unmasked shaft joints.
const CELL = .003;
const SLICE = .0008;
const STRIDE = .00032;
const MAX_JUMP = .015;
const gridKey = (x, y, z) => x + 256 * y + 65536 * z;
const cell = v => Math.floor(v / CELL);

// Optional, bounded contact deformation for the kinematic demonstration.
// Only the neighbourhood under pressure moves. Recompute from rest on each
// candidate and recheck the whole scope before committing any new geometry.
const MAX_YIELD = .00015;
class WallPatch {
  constructor(surface, grid) {
    this.grid = grid;
    this.inverse = surface.matrixWorld.clone().invert();
    this.geometry = surface.geometry;
    this.original = this.geometry.attributes.position.clone();
    this.rest = grid.vertices.clone();
    this.active = new Map();
    this.dirty = false;
  }

  apply(vertices) {
    const local = this.geometry.attributes.position;
    for (const id of this.active.keys()) {
      this.grid.vertices.copyAt(id, this.rest, id);
      local.copyAt(id, this.original, id);
    }
    for (const [id, position] of vertices) {
      this.grid.vertices.setXYZ(id, position.x, position.y, position.z);
      const p = position.clone().applyMatrix4(this.inverse);
      local.setXYZ(id, p.x, p.y, p.z);
    }
    if (vertices.size || this.active.size) {
      local.needsUpdate = true;
      this.dirty = true;
    }
    this.active = vertices;
  }

  deflect(point, inward, amount) {
    const { cells, indices, vertices } = this.grid;
    const x = cell(point.x), y = cell(point.y), z = cell(point.z);
    const visited = new Set();
    const next = new Map(this.active);
    let moved = false;
    for (let i = x - 1; i <= x + 1; i++) {
      for (let j = y - 1; j <= y + 1; j++) {
        for (let k = z - 1; k <= z + 1; k++) {
          const faces = cells.get(gridKey(i, j, k));
          if (!faces) continue;
          for (const face of faces) {
            for (let corner = 0; corner < 3; corner++) {
              const id = indices[face + corner];
              if (visited.has(id)) continue;
              visited.add(id);
              const rest = new THREE.Vector3().fromBufferAttribute(this.rest, id);
              const weight = 1 - THREE.MathUtils.smoothstep(rest.distanceTo(point), .0006, .0026);
              if (!weight) continue;
              const before = new THREE.Vector3().fromBufferAttribute(vertices, id);
              const after = before.clone().addScaledVector(inward, -amount * weight)
                .sub(rest).clampLength(0, MAX_YIELD).add(rest);
              if (after.distanceToSquared(before) < 1e-16) continue;
              next.set(id, after);
              moved = true;
            }
          }
        }
      }
    }
    if (moved) this.apply(next);
    return moved;
  }

  syncNormals() {
    if (this.dirty) this.geometry.computeVertexNormals();
    this.dirty = false;
  }
}

class SurfaceGrid {
  constructor(surface) {
    const geometry = surface.geometry;
    this.vertices = geometry.attributes.position.clone().applyMatrix4(surface.matrixWorld);
    this.indices = geometry.index.array;
    this.cells = new Map();
    this.triangle = new THREE.Triangle();
    this.nearest = new THREE.Vector3();
    this.contact = new THREE.Vector3();
    const bounds = new THREE.Box3();
    for (let i = 0; i < this.indices.length; i += 3) {
      const { a, b, c } = this.readTriangle(i);
      bounds.makeEmpty().expandByPoint(a).expandByPoint(b).expandByPoint(c).expandByScalar(MAX_YIELD);
      for (let x = cell(bounds.min.x); x <= cell(bounds.max.x); x++) {
        for (let y = cell(bounds.min.y); y <= cell(bounds.max.y); y++) {
          for (let z = cell(bounds.min.z); z <= cell(bounds.max.z); z++) {
            const key = gridKey(x, y, z);
            if (!this.cells.has(key)) this.cells.set(key, []);
            this.cells.get(key).push(i);
          }
        }
      }
    }
  }

  readTriangle(i) {
    const { triangle, vertices, indices } = this;
    triangle.a.fromBufferAttribute(vertices, indices[i]);
    triangle.b.fromBufferAttribute(vertices, indices[i + 1]);
    triangle.c.fromBufferAttribute(vertices, indices[i + 2]);
    return triangle;
  }

  // Distance capped at one cell, so the 27 adjacent cells suffice.
  clearance(point, radius) {
    const x = cell(point.x), y = cell(point.y), z = cell(point.z);
    let distance2 = CELL * CELL;
    for (let i = x - 1; i <= x + 1; i++) {
      for (let j = y - 1; j <= y + 1; j++) {
        for (let k = z - 1; k <= z + 1; k++) {
          const faces = this.cells.get(gridKey(i, j, k));
          if (!faces) continue;
          for (const face of faces) {
            this.readTriangle(face).closestPointToPoint(point, this.nearest);
            const d2 = this.nearest.distanceToSquared(point);
            if (d2 < distance2) {
              distance2 = d2;
              if (d2 <= radius * radius) this.contact.copy(this.nearest);
            }
          }
        }
      }
    }
    return Math.sqrt(distance2) - radius;
  }
}

export class WallGuard {
  constructor(airway, model, mujoco) {
    this.surface = new SurfaceGrid(airway.surface);
    this.patch = new WallPatch(airway.surface, this.surface);
    this.bounds = airway.bounds.clone().expandByScalar(CELL);
    this.samples = [];
    this.point = new THREE.Vector3();
    this.normal = new THREE.Vector3();
    const types = model.geom_type, sizes = model.geom_size;
    for (let id = 0; id < model.ngeom; id++) {
      if (types[id] !== 5) continue; // mjGEOM_CYLINDER
      const name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM.value, id);
      if (!/^(cable_stiffG(?:_transition_)?\d+(?:_sub\d+)?|base_disk|section_[12]_element_\d+|inter_section_rigid|distal_tip_rigid_collision__core)$/.test(name)) continue;
      // The v1 optical shell is a mesh. Its coaxial collision core is
      // shorter than the visible shell, which spans the full 6 mm.
      const tip = name === "distal_tip_rigid_collision__core";
      const radius = sizes[3 * id], half = tip ? .003 : sizes[3 * id + 1];
      const count = Math.ceil(2 * half / (tip || radius > .002 ? .00046 : SLICE));
      // Bound each cylinder slice by a sphere. Additional padding covers the
      // swept volume between successive checks along a linear displacement.
      const envelope = Math.hypot(radius, half / count, STRIDE / 2);
      if (envelope >= CELL) {
        throw new Error("Unsupported scope diameter");
      }
      for (let i = 0; i < count; i++) {
        this.samples.push({
          id, offset: half * ((2 * i + 1) / count - 1), radius: envelope,
          last: new THREE.Vector3(), next: new THREE.Vector3(),
          anchor: new THREE.Vector3(), clearance: 0,
        });
      }
    }
  }

  restoreWall(vertices = new Map()) {
    this.patch.apply(vertices);
    for (const sample of this.samples) sample.clearance = 0;
  }

  acceptWithYield(data) {
    const before = this.patch.active;
    if (before.size) this.restoreWall();
    for (let i = 0; i <= 16; ++i) {
      if (this.accept(data, false, true)) return true;
      if (!this.hit || this.overlap > MAX_YIELD || i === 16) break;
      const move = Math.min(MAX_YIELD, 1.35 * this.overlap + .000004);
      if (!this.patch.deflect(this.surface.contact, this.normal, move)) break;
      for (const sample of this.samples) sample.clearance = 0;
    }
    this.restoreWall(before);
    return false;
  }

  // Called after forward kinematics, before accepting each 2 ms step. Never
  // advance the reference points on a rejected step, even for retraction.
  accept(data, home = false, includeStart = false) {
    this.hit = null;
    const pos = data.geom_xpos, mat = data.geom_xmat;
    for (const sample of this.samples) {
      const { id, offset, radius, last, next, anchor } = sample;
      const p = 3 * id, r = 9 * id;
      next.set(pos[p] + offset * mat[r + 2], pos[p + 1] + offset * mat[r + 5], pos[p + 2] + offset * mat[r + 8]);
      const travel2 = home ? 0 : last.distanceToSquared(next);
      if (!Number.isFinite(travel2) || travel2 > MAX_JUMP * MAX_JUMP) return false;
      if (!this.bounds.containsPoint(next) && (home || !this.bounds.containsPoint(last)) && travel2 < STRIDE * STRIDE) continue;
      const steps = travel2 <= STRIDE * STRIDE ? 1 : Math.ceil(Math.sqrt(travel2) / STRIDE);
      for (let step = includeStart ? 0 : 1; step <= steps; step++) {
        const point = step === steps ? next : this.point.lerpVectors(last, next, step / steps);
        // A point moving less than its last measured clearance remains safe.
        if (anchor.distanceToSquared(point) < sample.clearance ** 2) continue;
        sample.clearance = this.surface.clearance(point, radius);
        if (sample.clearance <= 0) {
          // Use the side occupied by the previously verified pose, including
          // on a swept test that intercepted the wall before the endpoint.
          this.hit = sample;
          this.overlap = -sample.clearance;
          const closest = this.surface.contact;
          this.normal.subVectors(point, closest).normalize();
          if (this.normal.dot(last) < this.normal.dot(closest)) this.normal.negate();
          this.gap = radius - this.normal.dot(next) + this.normal.dot(closest);
          sample.clearance = 0;
          return false;
        }
        anchor.copy(point);
      }
    }
    for (const sample of this.samples) sample.last.copy(sample.next);
    return true;
  }
}
