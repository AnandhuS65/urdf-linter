// The 3D viewer of the dashboard.
//
// It rebuilds the robot from the data the server sends:
//   links   -> groups that hold the triangle meshes
//   joints  -> two nested groups between a parent link and a child link:
//              one for the fixed <origin> of the joint, one for its motion
// Moving a slider only changes the "motion" group of one joint; three.js
// then moves everything below it, exactly like forward kinematics.

// three.js (bundled in static/vendor, MIT licence)
import * as THREE from "three";
// Mouse control: rotate, zoom, pan
import { OrbitControls } from "/static/vendor/OrbitControls.js";

// Highlight colours (the legend under the viewer names them in words)
const COLOR_ERROR = new THREE.Color("#d93a40");
const COLOR_WARN = new THREE.Color("#e8961e");
const COLOR_SELECT = new THREE.Color("#257de0");
// Meshes with fewer triangles than this are drawn with flat faces (boxes look right)
const FLAT_SHADING_BELOW = 2000;

export class RobotViewer {
  // container: the <div> the picture is drawn into
  constructor(container) {
    this.container = container;
    // The scene holds everything that is drawn
    this.scene = new THREE.Scene();
    // Camera with a 45 degree opening angle; robots use z as "up"
    this.camera = new THREE.PerspectiveCamera(45, 1, 0.01, 200);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(2, -2, 1.5);
    // alpha: true lets the page background (light or dark) show through
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    container.appendChild(this.renderer.domElement);
    // Mouse control
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    // Two lights: soft light from everywhere and one lamp that follows the camera
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x667080, 1.6));
    this.lamp = new THREE.DirectionalLight(0xffffff, 1.8);
    this.scene.add(this.lamp);
    // Floor grid, 4 m wide with 0.25 m squares; turned so it lies in the x-y plane
    const grid = new THREE.GridHelper(4, 16, 0x8894a6, 0x8894a6);
    grid.rotation.x = Math.PI / 2;
    grid.material.transparent = true;
    grid.material.opacity = 0.35;
    this.scene.add(grid);
    // Small coordinate axes at the origin: x red, y green, z blue
    this.scene.add(new THREE.AxesHelper(0.25));
    // Everything that belongs to the current robot (removed on the next load)
    this.robot = null;
    // name -> data of links and joints
    this.links = {};
    this.joints = {};
    this.selected = null;
    this.shape = "visual";
    // Keep the picture as large as its container
    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
    // Draw again and again (the browser calls this before every screen refresh)
    const loop = () => {
      this.controls.update();
      // The lamp sits at the camera, so the visible side is always lit
      this.lamp.position.copy(this.camera.position);
      this.renderer.render(this.scene, this.camera);
      requestAnimationFrame(loop);
    };
    loop();
  }

  // Fit the drawing area to the container size
  resize() {
    const width = this.container.clientWidth || 1;
    const height = this.container.clientHeight || 1;
    this.renderer.setSize(width, height);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  // Remove the current robot and free its memory
  clear() {
    if (this.robot) {
      this.scene.remove(this.robot);
      this.robot.traverse((object) => {
        if (object.geometry) object.geometry.dispose();
        if (object.material) object.material.dispose();
      });
    }
    this.robot = null;
    this.links = {};
    this.joints = {};
    this.selected = null;
  }

  // Build a robot.  scene: data from the server; fetchMesh(number) returns an ArrayBuffer
  async load(scene, fetchMesh) {
    this.clear();
    this.robot = new THREE.Group();
    this.scene.add(this.robot);
    // --- links -------------------------------------------------------------
    const jobs = [];
    for (const link of scene.links) {
      const group = new THREE.Group();
      group.name = link.name;
      const entry = { group, meshes: {}, color: new THREE.Color(...link.color), highlight: scene.highlight[link.name] || null };
      this.links[link.name] = entry;
      // Load the visual and the collision shape (each is optional)
      for (const kind of ["visual", "collision"]) {
        if (link[kind] === null) continue;
        jobs.push(fetchMesh(link[kind]).then((buffer) => {
          const mesh = this.makeMesh(buffer);
          entry.meshes[kind] = mesh;
          group.add(mesh);
        }));
      }
    }
    await Promise.all(jobs);
    // --- joints --------------------------------------------------------------
    for (const joint of scene.joints) {
      const parent = this.links[joint.parent];
      const child = this.links[joint.child];
      if (!parent || !child) continue;
      // Fixed part: the <origin> of the joint as a 4x4 matrix (row by row)
      const origin = new THREE.Group();
      origin.matrix.set(...joint.origin);
      origin.matrixAutoUpdate = false;
      // Moving part: turned or shifted by the slider
      const motion = new THREE.Group();
      parent.group.add(origin);
      origin.add(motion);
      motion.add(child.group);
      child.hasParent = true;
      this.joints[joint.name] = { data: joint, motion, axis: new THREE.Vector3(...joint.axis).normalize(), value: 0 };
    }
    // Links without a parent joint are the roots of the robot
    for (const entry of Object.values(this.links)) {
      if (!entry.hasParent) this.robot.add(entry.group);
    }
    // --- reach samples (hidden until the checkbox is ticked) -------------------
    const positions = new Float32Array(scene.reach_points.flat());
    const cloud = new THREE.BufferGeometry();
    cloud.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    this.reach = new THREE.Points(cloud, new THREE.PointsMaterial({ color: 0x257de0, size: 0.012, transparent: true, opacity: 0.55 }));
    this.reach.visible = false;
    this.robot.add(this.reach);
    // Show the right shapes and colours, then look at the robot
    this.setShape(this.shape);
    this.fitCamera();
  }

  // Turn the bytes from the server into a three.js mesh (layout: see scene.py)
  makeMesh(buffer) {
    const header = new DataView(buffer);
    const pointCount = header.getUint32(0, true);
    const triangleCount = header.getUint32(4, true);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(buffer, 8, pointCount * 3), 3));
    geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(buffer, 8 + pointCount * 12, triangleCount * 3), 1));
    // Normals tell the light which way each surface faces
    geometry.computeVertexNormals();
    const material = new THREE.MeshStandardMaterial({
      roughness: 0.65, metalness: 0.1, side: THREE.DoubleSide, flatShading: triangleCount < FLAT_SHADING_BELOW,
    });
    return new THREE.Mesh(geometry, material);
  }

  // Show "visual" or "collision" shapes.  A link without the wanted kind shows the other one.
  setShape(kind) {
    this.shape = kind;
    const other = kind === "visual" ? "collision" : "visual";
    for (const entry of Object.values(this.links)) {
      const wanted = entry.meshes[kind] || entry.meshes[other];
      for (const mesh of Object.values(entry.meshes)) mesh.visible = mesh === wanted;
    }
    this.paint();
  }

  // Give every link its colour: selected > error > warning > own colour
  paint() {
    for (const [name, entry] of Object.entries(this.links)) {
      let color = entry.color;
      if (entry.highlight === "WARN") color = COLOR_WARN;
      if (entry.highlight === "ERROR") color = COLOR_ERROR;
      if (name === this.selected) color = COLOR_SELECT;
      for (const mesh of Object.values(entry.meshes)) mesh.material.color.copy(color);
    }
  }

  // Mark one link (or none with null)
  select(linkName) {
    this.selected = this.links[linkName] ? linkName : null;
    this.paint();
  }

  // Show or hide the sampled tool positions
  setReachVisible(visible) {
    if (this.reach) this.reach.visible = visible;
  }

  // Set one joint to a value (radians or metres) and update the joints that mimic it
  setJoint(name, value) {
    const joint = this.joints[name];
    if (!joint) return;
    joint.value = value;
    if (joint.data.type === "prismatic") {
      // Shift along the axis
      joint.motion.position.copy(joint.axis).multiplyScalar(value);
    } else {
      // Turn around the axis
      joint.motion.quaternion.setFromAxisAngle(joint.axis, value);
    }
    for (const [otherName, other] of Object.entries(this.joints)) {
      const mimic = other.data.mimic;
      if (mimic && mimic.joint === name) this.setJoint(otherName, mimic.multiplier * value + mimic.offset);
    }
  }

  // Put the camera where the whole robot is visible
  fitCamera() {
    const box = new THREE.Box3();
    // Only the link shapes count, not the reach samples
    for (const entry of Object.values(this.links)) box.expandByObject(entry.group);
    if (box.isEmpty()) box.set(new THREE.Vector3(-0.5, -0.5, 0), new THREE.Vector3(0.5, 0.5, 1));
    const center = box.getCenter(new THREE.Vector3());
    const radius = Math.max(box.getSize(new THREE.Vector3()).length() / 2, 0.1);
    this.controls.target.copy(center);
    this.camera.position.set(center.x + radius * 1.7, center.y - radius * 1.7, center.z + radius * 0.9);
    this.camera.near = radius / 100;
    this.camera.far = radius * 100;
    this.camera.updateProjectionMatrix();
  }
}
