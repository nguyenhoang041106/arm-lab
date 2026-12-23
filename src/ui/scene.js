// Three.js view of the arm and its cell. Z is up. The scene is redrawn only
// when something changed.
import * as THREE from 'three';
import { OrbitControls } from '../../vendor/three/OrbitControls.js';
import { TransformControls } from '../../vendor/three/TransformControls.js';
import { fk } from '../core/robot.js';
import { column } from '../core/math.js';

const V = (p) => new THREE.Vector3(p[0], p[1], p[2]);
const UP = new THREE.Vector3(0, 1, 0);

export function quaternionOf(R) {
  const m = new THREE.Matrix4().set(
    R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1,
  );
  return new THREE.Quaternion().setFromRotationMatrix(m);
}

/** Visual model of the arm, posed from forward kinematics. */
class ArmMesh {
  constructor({ ghost = false } = {}) {
    this.group = new THREE.Group();
    const mat = (color, extra = {}) => new THREE.MeshStandardMaterial({
      color, roughness: 0.55, metalness: 0.15,
      ...(ghost ? { transparent: true, opacity: 0.28, depthWrite: false } : {}), ...extra,
    });
    this.body = mat(ghost ? 0x55c2ff : 0xf0862b);
    this.dark = mat(ghost ? 0x55c2ff : 0x3a4048, { metalness: 0.4 });
    this.hit = mat(0xff3b30, { emissive: 0x661008 });
    this.parts = {};
    const make = (name, geometry, material) => {
      const mesh = new THREE.Mesh(geometry, material);
      mesh.userData.material = material;
      mesh.castShadow = !ghost;
      this.group.add(mesh);
      this.parts[name] = mesh;
      return mesh;
    };
    const cyl = (r, r2 = r) => new THREE.CylinderGeometry(r2, r, 1, 28);
    const ball = (r) => new THREE.SphereGeometry(r, 24, 16);
    make('base', cyl(0.092, 0.075), this.dark);
    make('column', cyl(0.062), this.body);
    make('shoulder', cyl(0.070), this.dark);
    make('upper', cyl(0.050, 0.044), this.body);
    make('elbow', cyl(0.056), this.dark);
    make('offset', cyl(0.047), this.body);
    make('elbowBall', ball(0.048), this.body);
    make('forearm', cyl(0.045, 0.032), this.body);
    make('wrist', cyl(0.036), this.dark);
    make('hand', cyl(0.030), this.body);
    make('wristBall', ball(0.033), this.body);
    make('flange', cyl(0.033), this.dark);
    // Gripper, built in the flange frame (Z out of the flange).
    this.gripper = new THREE.Group();
    this.group.add(this.gripper);
    const box = (name, x, y, z, material) => {
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(x, y, z), material);
      mesh.userData.material = material;
      mesh.castShadow = !ghost;
      this.gripper.add(mesh);
      this.parts[name] = mesh;
      return mesh;
    };
    box('palm', 0.044, 0.090, 0.040, this.dark).position.set(0, 0, 0.020);
    box('fingerL', 0.020, 0.012, 0.055, this.body);
    box('fingerR', 0.020, 0.012, 0.055, this.body);
  }

  span(name, a, b) {
    const mesh = this.parts[name];
    const d = V(b).sub(V(a));
    const length = d.length();
    mesh.position.copy(V(a)).addScaledVector(d, 0.5);
    mesh.quaternion.setFromUnitVectors(UP, d.normalize());
    mesh.scale.set(1, Math.max(length, 1e-4), 1);
  }

  drum(name, centre, axis, width) {
    const mesh = this.parts[name];
    mesh.position.copy(V(centre));
    mesh.quaternion.setFromUnitVectors(UP, V(axis));
    mesh.scale.set(1, width, 1);
  }

  /** opening: clear distance between the fingers, metres. */
  pose(q, opening) {
    const { frames, flange } = fk(q);
    const P = frames.map((f) => f.p);
    const z = (i) => column(frames[i].R, 2);
    const along = (p, axis, k) => p.map((v, i) => v + axis[i] * k);
    this.span('base', [0, 0, 0], [0, 0, 0.11]);
    this.span('column', [0, 0, 0.11], P[1]);
    this.drum('shoulder', P[1], z(1), 0.165);
    this.span('upper', P[1], P[2]);
    this.drum('elbow', P[2], z(2), 0.135);
    this.span('offset', P[2], P[3]);
    this.parts.elbowBall.position.copy(V(P[3]));
    this.span('forearm', P[3], P[4]);
    this.drum('wrist', P[4], z(4), 0.085);
    this.parts.wristBall.position.copy(V(P[4]));
    this.span('hand', P[4], along(flange.p, z(6), -0.012));
    this.drum('flange', along(flange.p, z(6), -0.006), z(6), 0.012);
    this.gripper.position.copy(V(flange.p));
    this.gripper.quaternion.copy(quaternionOf(flange.R));
    this.parts.fingerL.position.set(0, opening / 2 + 0.006, 0.0675);
    this.parts.fingerR.position.set(0, -opening / 2 - 0.006, 0.0675);
  }

  /** Paint the named visual parts red. */
  highlight(names) {
    for (const [name, mesh] of Object.entries(this.parts)) {
      mesh.material = names.has(name) ? this.hit : mesh.userData.material;
    }
  }
}

export class Scene {
  constructor(container) {
    this.container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    container.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x14181e);
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.02, 20);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.addEventListener('change', () => this.render());

    this.scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x2a2e36, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 1.7);
    sun.position.set(0.8, -0.6, 1.6);
    sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    Object.assign(sun.shadow.camera, { left: -1, right: 1, top: 1, bottom: -1 });
    this.scene.add(sun);

    const floor = new THREE.Mesh(
      new THREE.CircleGeometry(0.85, 64),
      new THREE.MeshStandardMaterial({ color: 0x2a313b, roughness: 0.95 }),
    );
    floor.receiveShadow = true;
    floor.position.z = -0.001;
    this.scene.add(floor);
    const grid = new THREE.GridHelper(1.6, 16, 0x46505e, 0x353d49);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(grid);
    this.scene.add(new THREE.AxesHelper(0.18));

    this.arm = new ArmMesh();
    this.ghost = new ArmMesh({ ghost: true });
    this.ghost.group.visible = false;
    this.scene.add(this.arm.group, this.ghost.group);

    this.tcpFrame = new THREE.AxesHelper(0.07);
    this.scene.add(this.tcpFrame);

    this.path = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x55c2ff }),
    );
    this.path.frustumCulled = false;
    this.path.visible = false;
    this.scene.add(this.path);

    this.shapes = new THREE.Group();
    this.shapes.visible = false;
    this.cell = new THREE.Group();
    this.scene.add(this.shapes, this.cell);

    this.target = new THREE.Object3D();
    this.target.add(new THREE.AxesHelper(0.09));
    this.target.visible = false;
    this.scene.add(this.target);
    this.gizmo = new TransformControls(this.camera, this.renderer.domElement);
    this.gizmo.setSize(0.8);
    this.gizmo.addEventListener('change', () => this.render());
    this.gizmo.addEventListener('dragging-changed', (e) => (this.controls.enabled = !e.value));
    this.scene.add(this.gizmo.getHelper());

    this.view('iso');
    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
  }

  resize() {
    const { clientWidth: w, clientHeight: h } = this.container;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    // Narrow viewports need a wider vertical angle to keep the cell in frame.
    this.camera.fov = w / h < 1 ? 52 : 40;
    this.camera.updateProjectionMatrix();
    this.render();
  }

  view(name) {
    const at = { iso: [1.15, -0.85, 0.85], front: [1.6, 0, 0.45], side: [0.15, -1.6, 0.45], top: [0.2, -0.001, 1.9] };
    this.camera.position.set(...at[name]);
    this.controls.target.set(0.15, 0, name === 'top' ? 0 : 0.27);
    this.controls.update();
    this.render();
  }

  render() {
    if (this.pending) return;
    this.pending = true;
    requestAnimationFrame(() => {
      this.pending = false;
      this.renderer.render(this.scene, this.camera);
    });
  }

  setArm(q, opening) {
    this.arm.pose(q, opening);
    const { tcp } = fk(q);
    this.tcpFrame.position.copy(V(tcp.p));
    this.tcpFrame.quaternion.copy(quaternionOf(tcp.R));
    this.render();
  }

  setGhost(q, opening = 0.06) {
    this.ghost.group.visible = !!q;
    if (q) this.ghost.pose(q, opening);
    this.render();
  }

  setPath(points, color = 0x55c2ff) {
    this.path.visible = points.length > 1;
    if (this.path.visible) {
      this.path.geometry.dispose();
      this.path.geometry = new THREE.BufferGeometry().setFromPoints(points.map(V));
      this.path.material.color.set(color);
    }
    this.render();
  }

  setTarget(pose) {
    this.target.position.copy(V(pose.p));
    this.target.quaternion.copy(quaternionOf(pose.R));
    this.render();
  }

  /** Show the drag handle; onDrag receives { p, R }. */
  enableGizmo(mode, onDrag) {
    this.target.visible = !!mode;
    if (this.onDrag) this.gizmo.removeEventListener('objectChange', this.onDrag);
    this.onDrag = null;
    if (!mode) {
      this.gizmo.detach();
      return this.render();
    }
    this.gizmo.attach(this.target);
    this.gizmo.setMode(mode);
    this.onDrag = () => {
      const m = new THREE.Matrix4().makeRotationFromQuaternion(this.target.quaternion).elements;
      onDrag({
        p: this.target.position.toArray(),
        R: [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]],
      });
    };
    this.gizmo.addEventListener('objectChange', this.onDrag);
    this.render();
  }
}
