import * as THREE from "three";
import { STLLoader } from "three/addons/loaders/STLLoader.js";

// The STL and the 65 centerlines use the same local millimetre coordinates.
// Weld repeated STL corners before computing normals for the endoscopic view.
function smoothSurface(bytes) {
  const buffer = bytes.byteOffset || bytes.byteLength !== bytes.buffer.byteLength
    ? bytes.slice().buffer : bytes.buffer;
  const source = new STLLoader().parse(buffer).getAttribute("position").array;
  const vertices = [];
  const indices = new Uint32Array(source.length / 3);
  const ids = new Map();
  for (let i = 0; i < source.length; i += 3) {
    const key = source[i] + "," + source[i + 1] + "," + source[i + 2];
    let id = ids.get(key);
    if (id === undefined) {
      id = vertices.length / 3;
      ids.set(key, id);
      vertices.push(source[i], source[i + 1], source[i + 2]);
    }
    indices[i / 3] = id;
  }
  const mesh = new THREE.BufferGeometry();
  mesh.setAttribute("position", new THREE.Float32BufferAttribute(vertices, 3));
  mesh.setIndex(new THREE.BufferAttribute(indices, 1));
  mesh.computeVertexNormals();
  return mesh;
}

const vertexShader = `
  varying vec3 localPoint, localNormal, viewPoint, viewNormal;
  void main() {
    localPoint = position;
    localNormal = normal;
    viewPoint = (modelViewMatrix * vec4(position, 1.)).xyz;
    viewNormal = normalMatrix * normal;
    gl_Position = projectionMatrix * vec4(viewPoint, 1.);
  }
`;

// Approximate the two lights and local 20 mm box projection from BronchTwin.
// Only the airway is rendered into the scope. Guides never enter this pass.
function mucosaMaterial(texture) {
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  return new THREE.ShaderMaterial({
    side: THREE.DoubleSide,
    uniforms: { tissue: { value: texture } },
    vertexShader,
    fragmentShader: `
      uniform sampler2D tissue;
      varying vec3 localPoint, localNormal, viewPoint, viewNormal;
      vec3 illuminate(vec3 light, vec3 base, vec3 N, vec3 V) {
        vec3 delta = light - viewPoint * 1000.;
        vec3 L = normalize(delta);
        float cone = smoothstep(.46, .94, L.z);
        float wrap = max(0., (dot(N, L) + .27) / 1.27);
        float shine = pow(max(dot(N, normalize(L + V)), 0.), 72.);
        return (base * wrap + vec3(.45) * shine) * cone / (1. + dot(delta, delta) / 190.);
      }
      void main() {
        vec3 V = normalize(-viewPoint);
        vec3 N = normalize(viewNormal);
        if (dot(N, V) < 0.) N = -N;
        vec3 w = pow(abs(normalize(localNormal)), vec3(4.));
        w /= max(dot(w, vec3(1.)), .0001);
        vec3 p = localPoint / 20.;
        vec3 base = texture2D(tissue, p.yz).rgb * w.x
                  + texture2D(tissue, p.xz).rgb * w.y
                  + texture2D(tissue, p.xy).rgb * w.z;
        vec3 color = .78 * illuminate(vec3(1.05, .4, -.25), base, N, V)
                   + .39 * illuminate(vec3(-1.05, .4, -.25), base, N, V);
        color += base * .055 / (1. + dot(viewPoint, viewPoint) * 1200.);
        gl_FragColor = vec4(color, 1.);
        #include <colorspace_fragment>
      }`,
  });
}

function atlasMaterial() {
  return new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, vertexShader,
    fragmentShader: `
      varying vec3 viewPoint, viewNormal;
      void main() {
        vec3 N = normalize(viewNormal);
        float edge = pow(1. - abs(dot(N, normalize(viewPoint))), 1.45);
        float key = max(.0, dot(N, normalize(vec3(-.42, .65, .78))));
        vec3 color = mix(vec3(.03, .28, .38), vec3(.30, .84, .80), key);
        gl_FragColor = vec4(color + edge * vec3(.21, .4, .38), .26 + .42 * edge);
        #include <colorspace_fragment>
      }`,
  });
}

function marker(radius, color) {
  const mesh = new THREE.Mesh(new THREE.SphereGeometry(radius, 20, 16),
    new THREE.MeshBasicMaterial({ color, toneMapped: false, depthTest: false, transparent: true }));
  mesh.renderOrder = 4;
  return mesh;
}

export class Airway {
  constructor(scene, bytes, texture, routes, origin, rotation) {
    const geometry = smoothSurface(bytes);
    this.surface = new THREE.Mesh(geometry, atlasMaterial());
    this.surface.scale.setScalar(.001);
    this.surface.quaternion.copy(rotation);
    this.surface.position.set(.0072, -.004, 0).applyQuaternion(rotation).add(origin);
    this.surface.updateMatrixWorld();
    this.bounds = new THREE.Box3().setFromObject(this.surface, true);
    this.routes = routes;
    this.scope = new THREE.Scene();
    this.scope.background = new THREE.Color(0x10080b);
    this.interior = this.surface.clone();
    this.interior.material = mucosaMaterial(texture);
    this.scope.add(this.interior);

    this.path = new THREE.Mesh(new THREE.BufferGeometry(),
      new THREE.MeshBasicMaterial({ color: 0xffbf49, transparent: true, toneMapped: false, depthWrite: false }));
    this.path.renderOrder = 2;
    this.target = marker(.0031, 0xffbf49);
    this.cursor = marker(.0034, 0xffffff);
    this.cursor.visible = false;
    this.group = new THREE.Group();
    this.group.add(this.surface, this.path, this.target, this.cursor);
    scene.add(this.group);
  }

  set visible(enabled) {
    this.group.visible = this.interior.visible = enabled;
  }

  select(index) {
    const points = this.routes[index].map(p => new THREE.Vector3().fromArray(p)
      .applyMatrix4(this.surface.matrixWorld));
    this.curve = new THREE.CatmullRomCurve3(points);
    this.curve.arcLengthDivisions = 500;
    this.target.position.copy(points[points.length - 1]);
    this.path.geometry.dispose();
    this.path.geometry = new THREE.TubeGeometry(this.curve, 200, .00085, 8, false);
    // Parallel transport an up vector to prevent camera roll at tight bends.
    const up = new THREE.Vector3(0, 0, 1);
    this.ups = this.path.geometry.tangents.map(tangent => {
      up.addScaledVector(tangent, -up.dot(tangent)).normalize();
      return up.clone();
    });
  }

  preview(camera, fraction) {
    // Stop the lens just short of the terminal opening.
    const t = Math.min(fraction, 1 - .005 / this.curve.getLength());
    const eye = this.curve.getPointAt(t);
    const aim = this.curve.getPointAt(Math.min(1, t + .032));
    camera.position.copy(eye);
    camera.up.copy(this.ups[Math.round(t * (this.ups.length - 1))]);
    camera.lookAt(aim);
    this.cursor.position.copy(this.curve.getPointAt(fraction));
  }
}
