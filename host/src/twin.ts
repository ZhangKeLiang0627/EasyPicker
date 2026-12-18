// Three.js digital twin: GLB from structure/easypicker-shell-2808.step (see tools/step_to_glb.py).

import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { RoomEnvironment } from "three/examples/jsm/environments/RoomEnvironment.js";
import type { StatusFrame } from "./proto";

const GRIP_TRAVEL_MM = 24.1;
const PINION_PITCH_RADIUS_MM = 7.2;

const HOME_CAMERA = new THREE.Vector3(168, 138, 236);
const HOME_TARGET = new THREE.Vector3(0, 58, 0);

// Sensor frame -> model frame: sensor X -> model X, sensor Y -> model Z, sensor Z -> model -Y.
// (Model +Y is "up" along the gripper; the IMU reads accel ~= (0, 0, -1) g when upright.)
const SENSOR_TO_MODEL = new THREE.Quaternion().setFromRotationMatrix(
  new THREE.Matrix4().makeBasis(
    new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0, 0, 1),
    new THREE.Vector3(0, -1, 0),
  ),
);

export interface Twin {
  setStatus(status: StatusFrame | null): void;
  setAttitude(frame: { roll: number; pitch: number; yaw: number } | null): void;
  setReference(): void;
  resetView(): void;
  setStale(stale: boolean): void;
}

export async function createTwin(container: HTMLElement): Promise<Twin> {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setClearColor(0x000000, 0);
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.12;
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(32, 1, 1, 4000);
  camera.position.copy(HOME_CAMERA);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.copy(HOME_TARGET);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 110;
  controls.maxDistance = 900;
  controls.maxPolarAngle = Math.PI * 0.94;
  controls.update();

  // Lighting: soft image-based environment + key/fill so metals read well on dark bg.
  const pmrem = new THREE.PMREMGenerator(renderer);
  const envTexture = pmrem.fromScene(new RoomEnvironment(), 0.05).texture;
  scene.environment = envTexture;
  scene.environmentIntensity = 0.9;

  const hemi = new THREE.HemisphereLight(0xdfeeff, 0x1a2230, 0.55);
  scene.add(hemi);
  const key = new THREE.DirectionalLight(0xffffff, 2.2);
  key.position.set(140, 320, 200);
  scene.add(key);
  const fill = new THREE.DirectionalLight(0x7fb0ff, 0.9);
  fill.position.set(-220, 120, -160);
  scene.add(fill);
  const rim = new THREE.DirectionalLight(0xffc38a, 0.55);
  rim.position.set(40, 180, -260);
  scene.add(rim);

  const grid = new THREE.GridHelper(560, 28, 0x2b3d52, 0x1a2838);
  grid.position.y = -20;
  const gridMat = grid.material as THREE.Material;
  gridMat.transparent = true;
  gridMat.opacity = 0.55;
  gridMat.depthWrite = false;
  scene.add(grid);

  // attitudePivot rotates about the model centre; modelOffset cancels the pivot offset so
  // the GLB vertices stay in their assembly coordinates.
  const attitudePivot = new THREE.Group();
  attitudePivot.position.set(0, 58, 0);
  scene.add(attitudePivot);
  const modelOffset = new THREE.Group();
  modelOffset.position.set(0, -58, 0);
  attitudePivot.add(modelOffset);

  const assetUrl = `${import.meta.env.BASE_URL}assets/easypicker.glb`;
  const gltf = await new GLTFLoader().loadAsync(assetUrl);
  modelOffset.add(gltf.scene);

  const found: { gripL: THREE.Mesh | null; gripR: THREE.Mesh | null; gear: THREE.Mesh | null } = {
    gripL: null,
    gripR: null,
    gear: null,
  };
  gltf.scene.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (!mesh.isMesh) return;
    if (mesh.name === "gripL") found.gripL = mesh;
    else if (mesh.name === "gripR") found.gripR = mesh;
    else if (mesh.name === "gear") found.gear = mesh;
  });
  if (!found.gripL || !found.gripR || !found.gear) {
    console.warn("twin: expected nodes missing in GLB", found);
  }
  // Debug handle for the dev console / automated checks.
  (window as unknown as Record<string, unknown>).__twinDebug = { scene, camera, controls, glbScene: gltf.scene };

  const gripMaterials: THREE.MeshStandardMaterial[] = [];
  for (const mesh of [found.gripL, found.gripR]) {
    if (!mesh) continue;
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    const cloned = materials.map((material) => {
      const copy = (material as THREE.MeshStandardMaterial).clone();
      copy.emissive = new THREE.Color(0x000000);
      copy.emissiveIntensity = 1;
      return copy;
    });
    mesh.material = cloned.length === 1 ? cloned[0]! : cloned;
    gripMaterials.push(...cloned);
  }
  for (const mesh of [found.gripL, found.gripR, found.gear]) {
    if (mesh) mesh.frustumCulled = false; // positions shift with animation
  }

  function resize(): void {
    const w = container.clientWidth;
    const h = container.clientHeight;
    if (w <= 0 || h <= 0) return;
    renderer.setSize(w, h, false);
    renderer.domElement.style.width = "100%";
    renderer.domElement.style.height = "100%";
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  const observer = new ResizeObserver(resize);
  observer.observe(container);
  resize();

  let glowLevel = 0;
  const renderLoop = (): void => {
    controls.update();
    if (glowLevel > 0) {
      const t = performance.now() * 0.0035;
      const pulse = 0.82 + 0.18 * Math.sin(t);
      for (const material of gripMaterials) {
        material.emissive.setRGB(1.0 * glowLevel * pulse, 0.42 * glowLevel * pulse, 0.1 * glowLevel * pulse);
      }
    } else {
      for (const material of gripMaterials) material.emissive.setRGB(0, 0, 0);
    }
    renderer.render(scene, camera);
    requestAnimationFrame(renderLoop);
  };
  requestAnimationFrame(renderLoop);

  let referenceQuat: THREE.Quaternion | null = null;
  let currentQuat: THREE.Quaternion | null = null;
  const deltaQuat = new THREE.Quaternion();
  const modelQuat = new THREE.Quaternion();
  const inverseSensorToModel = SENSOR_TO_MODEL.clone().invert();

  function applyAttitude(): void {
    if (!currentQuat) return;
    if (!referenceQuat) referenceQuat = currentQuat.clone();
    deltaQuat.copy(referenceQuat).invert().multiply(currentQuat);
    modelQuat.copy(SENSOR_TO_MODEL).multiply(deltaQuat).multiply(inverseSensorToModel);
    attitudePivot.quaternion.copy(modelQuat);
  }

  return {
    setStatus(status: StatusFrame | null): void {
      if (!status) {
        if (found.gripL) found.gripL.position.x = 0;
        if (found.gripR) found.gripR.position.x = 0;
        if (found.gear) {
          found.gear.position.x = 0;
          found.gear.rotation.y = 0;
        }
        glowLevel = 0;
        return;
      }
      const u = Math.max(0, Math.min(1, status.opening / 100));
      const travel = (1 - u) * GRIP_TRAVEL_MM;
      if (found.gripL) found.gripL.position.x = travel;
      if (found.gripR) found.gripR.position.x = -travel;
      if (found.gear) {
        found.gear.position.x = 0;
        found.gear.rotation.y = -travel / PINION_PITCH_RADIUS_MM;
      }
      let glow = 0;
      if (status.state === 4) glow = 0.5;
      else if (status.state === 3) glow = 0.28;
      else if (status.state === 2 || status.state === 5) glow = 0.07;
      if (status.object === 1 || status.object === 2) glow = Math.max(glow, 0.28);
      glowLevel = glow;
    },

    setAttitude(frame: { roll: number; pitch: number; yaw: number } | null): void {
      if (!frame) {
        currentQuat = null;
        return;
      }
      const d2r = Math.PI / 180;
      const euler = new THREE.Euler(frame.roll * d2r, frame.pitch * d2r, frame.yaw * d2r, "ZYX");
      currentQuat = new THREE.Quaternion().setFromEuler(euler);
      applyAttitude();
    },

    setReference(): void {
      if (currentQuat) referenceQuat = currentQuat.clone();
      applyAttitude();
    },

    resetView(): void {
      camera.position.copy(HOME_CAMERA);
      controls.target.copy(HOME_TARGET);
      controls.update();
    },

    setStale(_stale: boolean): void {
      // Visual dimming is handled with CSS classes on the viewport (keeps last real frame).
    },
  };
}
