// Three.js digital twin: GLB from structure/easypicker-shell-2808.step (see tools/step_to_glb.py).

import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { RoomEnvironment } from "three/examples/jsm/environments/RoomEnvironment.js";
import { t, type MessageKey } from "./i18n";
import type { LedFrame, StatusFrame } from "./proto";
import { DEFAULT_SKIN_COLORS, type SkinColors, type SkinPart } from "./settings";

const GRIP_TRAVEL_MM = 24.1;
const PINION_PITCH_RADIUS_MM = 7.2;

// RGB-Ring: 24 LEDs evenly spaced on the strip PCB (measured from the STEP assembly).
// CAD angle -90° - 15°·i at radius 21.22 mm, z = -13.56 mm; glTF maps (x, y, z) -> (x, z, -y).
const RING_LED_COUNT = 24;
const RING_LED_RADIUS_MM = 21.22;
const RING_LED_Y_MM = -13.56;
const RING_LED_START_DEG = -90;
const RING_LED_STEP_DEG = -15;

const HOME_CAMERA = new THREE.Vector3(168, 138, 236);
const HOME_TARGET = new THREE.Vector3(0, 58, 0);

export type TwinViewPreset = "iso" | "front" | "side" | "top";

const VIEW_POSITIONS: Record<TwinViewPreset, THREE.Vector3> = {
  iso: HOME_CAMERA.clone(),
  front: new THREE.Vector3(0, 62, 300),
  side: new THREE.Vector3(300, 62, 0),
  top: new THREE.Vector3(0, 370, 0.01),
};

const PART_LABEL_KEYS: Record<string, MessageKey> = {
  body: "skin.part.body.name",
  gripL: "skin.part.gripL.name",
  gripR: "skin.part.gripR.name",
  gear: "skin.part.gear.name",
  ring: "skin.part.ring.name",
};

// Sensor frame -> model frame: sensor X -> model X, sensor Y -> model Z, sensor Z -> model -Y.
// (Model +Y is "up" along the gripper; the IMU reads accel ~= (0, 0, -1) g when upright.)
const SENSOR_TO_MODEL = new THREE.Quaternion().setFromRotationMatrix(
  new THREE.Matrix4().makeBasis(
    new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0, 0, 1),
    new THREE.Vector3(0, -1, 0),
  ),
);

export interface TwinRenderOptions {
  showGrid: boolean;
  showGlow: boolean;
}

export interface TwinOptions {
  onHoverPart?: (label: string | null, clientX: number, clientY: number) => void;
  onSelectPart?: (part: SkinPart) => void;
  onOrbitStart?: () => void;
}

export interface Twin {
  setStatus(status: StatusFrame | null): void;
  setAttitude(frame: { roll: number; pitch: number; yaw: number } | null): void;
  setLedFrame(frame: LedFrame | null): void;
  setReference(): void;
  resetView(): void;
  setViewPreset(preset: TwinViewPreset): void;
  setAutoRotate(enabled: boolean): void;
  setStale(stale: boolean): void;
  setTheme(theme: "light" | "dark"): void;
  setSkin(colors: SkinColors): void;
  setRenderOptions(options: Partial<TwinRenderOptions>): void;
}

export async function createTwin(container: HTMLElement, options: TwinOptions = {}): Promise<Twin> {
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
  controls.autoRotateSpeed = 1.6;
  controls.update();

  let autoRotate = false;
  let tween: {
    fromPos: THREE.Vector3;
    toPos: THREE.Vector3;
    fromTarget: THREE.Vector3;
    toTarget: THREE.Vector3;
    start: number;
    duration: number;
  } | null = null;
  controls.addEventListener("start", () => {
    tween = null;
    options.onOrbitStart?.();
  });

  function flyTo(position: THREE.Vector3, target: THREE.Vector3 = HOME_TARGET, duration = 420): void {
    tween = {
      fromPos: camera.position.clone(),
      toPos: position.clone(),
      fromTarget: controls.target.clone(),
      toTarget: target.clone(),
      start: performance.now(),
      duration,
    };
  }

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

  function makeGrid(primary: number, secondary: number): THREE.GridHelper {
    const helper = new THREE.GridHelper(560, 28, primary, secondary);
    helper.position.y = -20;
    const material = helper.material as THREE.Material;
    material.transparent = true;
    material.opacity = 0.55;
    material.depthWrite = false;
    helper.visible = false;
    scene.add(helper);
    return helper;
  }
  const gridDark = makeGrid(0x2b3d52, 0x1a2838);
  const gridLight = makeGrid(0xb8c3d1, 0xd9e0e8);

  // attitudePivot rotates about the model centre; modelOffset cancels the pivot offset so
  // the GLB vertices stay in their assembly coordinates.
  const attitudePivot = new THREE.Group();
  attitudePivot.position.set(0, 58, 0);
  scene.add(attitudePivot);
  const modelFlip = new THREE.Group();
  modelFlip.rotation.y = Math.PI;
  attitudePivot.add(modelFlip);
  const modelOffset = new THREE.Group();
  modelOffset.position.set(0, -58, 0);
  modelFlip.add(modelOffset);

  const assetUrl = `${import.meta.env.BASE_URL}assets/easypicker.glb`;
  const gltf = await new GLTFLoader().loadAsync(assetUrl);
  modelOffset.add(gltf.scene);

  const found: {
    body: THREE.Mesh | null;
    gripL: THREE.Mesh | null;
    gripR: THREE.Mesh | null;
    gear: THREE.Mesh | null;
    ring: THREE.Mesh | null;
  } = {
    body: null,
    gripL: null,
    gripR: null,
    gear: null,
    ring: null,
  };
  gltf.scene.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (!mesh.isMesh) return;
    if (mesh.name === "body") found.body = mesh;
    else if (mesh.name === "gripL") found.gripL = mesh;
    else if (mesh.name === "gripR") found.gripR = mesh;
    else if (mesh.name === "gear") found.gear = mesh;
    else if (mesh.name === "ring") found.ring = mesh;
  });
  if (!found.gripL || !found.gripR || !found.gear) {
    console.warn("twin: expected nodes missing in GLB", found);
  }

  // Hover inspection: map a raycast hit back to the nearest named part.
  function partKeyOf(object: THREE.Object3D | null): SkinPart | null {
    let current: THREE.Object3D | null = object;
    while (current && current !== gltf.scene) {
      if (PART_LABEL_KEYS[current.name]) return current.name as SkinPart;
      current = current.parent;
    }
    return null;
  }
  const raycaster = new THREE.Raycaster();
  const pointerNdc = new THREE.Vector2();
  let pointerDown = false;
  let pointerDownAt: { x: number; y: number } | null = null;
  let lastHoverCheck = 0;
  const canvas = renderer.domElement;
  function pickPartAt(clientX: number, clientY: number): SkinPart | null {
    const rect = canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return null;
    pointerNdc.x = ((clientX - rect.left) / rect.width) * 2 - 1;
    pointerNdc.y = -((clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointerNdc, camera);
    const hits = raycaster.intersectObject(gltf.scene, true);
    for (const hit of hits) {
      const part = partKeyOf(hit.object);
      if (part) return part;
    }
    return null;
  }
  canvas.addEventListener("pointerdown", (event) => {
    pointerDown = true;
    pointerDownAt = { x: event.clientX, y: event.clientY };
    options.onHoverPart?.(null, 0, 0);
  });
  window.addEventListener("pointerup", () => {
    pointerDown = false;
  });
  canvas.addEventListener("pointerup", (event) => {
    const down = pointerDownAt;
    pointerDownAt = null;
    if (!down) return;
    if (Math.hypot(event.clientX - down.x, event.clientY - down.y) > 5) return;
    const part = pickPartAt(event.clientX, event.clientY);
    if (part) options.onSelectPart?.(part);
  });
  canvas.addEventListener("pointerleave", () => options.onHoverPart?.(null, 0, 0));
  canvas.addEventListener("pointermove", (event) => {
    if (pointerDown) return;
    const stamp = performance.now();
    if (stamp - lastHoverCheck < 40) return;
    lastHoverCheck = stamp;
    const part = pickPartAt(event.clientX, event.clientY);
    const labelKey = part ? PART_LABEL_KEYS[part] : undefined;
    options.onHoverPart?.(labelKey ? t(labelKey) : null, event.clientX, event.clientY);
  });

  // RGB-Ring shell: frosted diffuser band around the 24 LEDs; LED colours come
  // from telemetry frame 0x04 (picker_led's rendered frame).
  let ringShellMaterial: THREE.MeshStandardMaterial | null = null;
  if (found.ring) {
    ringShellMaterial = new THREE.MeshStandardMaterial({
      color: 0x4a5260,
      roughness: 0.3,
      metalness: 0.0,
      transparent: true,
      opacity: 0.42,
      depthWrite: false,
      emissive: new THREE.Color(0x000000),
      emissiveIntensity: 1.0,
    });
    found.ring.material = ringShellMaterial;
    found.ring.renderOrder = 2;
  }

  function ringLedPosition(index: number, radius = RING_LED_RADIUS_MM): THREE.Vector3 {
    const deg = RING_LED_START_DEG + RING_LED_STEP_DEG * index;
    const a = (deg * Math.PI) / 180;
    return new THREE.Vector3(radius * Math.cos(a), RING_LED_Y_MM, -radius * Math.sin(a));
  }

  const glowCanvas = document.createElement("canvas");
  glowCanvas.width = glowCanvas.height = 64;
  const glowCtx = glowCanvas.getContext("2d");
  if (glowCtx) {
    const gradient = glowCtx.createRadialGradient(32, 32, 0, 32, 32, 32);
    gradient.addColorStop(0, "rgba(255,255,255,1)");
    gradient.addColorStop(0.35, "rgba(255,255,255,0.55)");
    gradient.addColorStop(1, "rgba(255,255,255,0)");
    glowCtx.fillStyle = gradient;
    glowCtx.fillRect(0, 0, 64, 64);
  }
  const glowTexture = new THREE.CanvasTexture(glowCanvas);
  glowTexture.colorSpace = THREE.SRGBColorSpace;

  const ledGroup = new THREE.Group();
  ledGroup.name = "ringLeds";
  gltf.scene.add(ledGroup);
  const ledGeometry = new THREE.SphereGeometry(1.3, 12, 8);
  const ledMaterials: THREE.MeshBasicMaterial[] = [];
  const glowMaterials: THREE.SpriteMaterial[] = [];
  const glowSprites: THREE.Sprite[] = [];
  for (let i = 0; i < RING_LED_COUNT; i++) {
    const mat = new THREE.MeshBasicMaterial({ color: 0x000000, toneMapped: false });
    ledMaterials.push(mat);
    const dot = new THREE.Mesh(ledGeometry, mat);
    dot.position.copy(ringLedPosition(i));
    dot.renderOrder = 1;
    ledGroup.add(dot);

    const glowMat = new THREE.SpriteMaterial({
      map: glowTexture,
      color: 0x000000,
      transparent: true,
      opacity: 0,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
      toneMapped: false,
    });
    glowMaterials.push(glowMat);
    const glow = new THREE.Sprite(glowMat);
    glow.position.copy(ringLedPosition(i, 22.9));
    glow.scale.set(7.5, 7.5, 1);
    glow.renderOrder = 3;
    glowSprites.push(glow);
    ledGroup.add(glow);
  }

  let theme: "light" | "dark" = "dark";
  let showGrid = true;
  let showGlow = true;
  let skinColors: SkinColors = { ...DEFAULT_SKIN_COLORS };

  function ringUsesThemeColor(): boolean {
    return skinColors.ring.toUpperCase() === DEFAULT_SKIN_COLORS.ring;
  }

  function applyRingColor(): void {
    if (!ringShellMaterial) return;
    const light = theme === "light";
    ringShellMaterial.color.set(ringUsesThemeColor() ? (light ? 0xaab4c2 : 0x4a5260) : skinColors.ring);
    ringShellMaterial.opacity = light ? 0.5 : 0.42;
  }
  applyRingColor();

  function applySceneTheme(): void {
    const light = theme === "light";
    gridDark.visible = showGrid && !light;
    gridLight.visible = showGrid && light;
    scene.environmentIntensity = light ? 1.1 : 0.9;
    hemi.intensity = light ? 0.95 : 0.55;
    hemi.groundColor.setHex(light ? 0x7a8696 : 0x1a2230);
    fill.intensity = light ? 0.5 : 0.9;
    rim.intensity = light ? 0.3 : 0.55;
    applyRingColor();
    for (const sprite of glowSprites) sprite.visible = showGlow;
    for (const material of glowMaterials) {
      const blending = light ? THREE.NormalBlending : THREE.AdditiveBlending;
      if (material.blending !== blending) {
        material.blending = blending;
        material.needsUpdate = true;
      }
    }
    applyLedFrame();
  }

  let ledFrame: LedFrame | null = null;
  const tmpLedColor = new THREE.Color();
  function applyLedFrame(): void {
    let sumR = 0;
    let sumG = 0;
    let sumB = 0;
    for (let i = 0; i < RING_LED_COUNT; i++) {
      let r = 0;
      let g = 0;
      let b = 0;
      if (ledFrame && i < ledFrame.count) {
        r = ledFrame.rgb[i * 3] ?? 0;
        g = ledFrame.rgb[i * 3 + 1] ?? 0;
        b = ledFrame.rgb[i * 3 + 2] ?? 0;
      }
      tmpLedColor.setRGB(r / 255, g / 255, b / 255, THREE.SRGBColorSpace);
      ledMaterials[i]!.color.copy(tmpLedColor);
      const peak = Math.max(r, g, b) / 255;
      const glowMat = glowMaterials[i]!;
      glowMat.color.copy(tmpLedColor);
      const light = theme === "light";
      glowMat.opacity = peak > 0 ? (light ? 0.08 + 0.5 * peak : 0.18 + 0.8 * peak) : 0;
      sumR += r;
      sumG += g;
      sumB += b;
    }
    if (ringShellMaterial) {
      tmpLedColor.setRGB(
        sumR / (RING_LED_COUNT * 255),
        sumG / (RING_LED_COUNT * 255),
        sumB / (RING_LED_COUNT * 255),
        THREE.SRGBColorSpace,
      );
      ringShellMaterial.emissive.copy(tmpLedColor).multiplyScalar(theme === "light" ? 0.7 : 1.6);
    }
  }
  applyLedFrame();

  const gripMaterials: THREE.MeshStandardMaterial[] = [];
  for (const part of ["gripL", "gripR", "body", "gear"] as const) {
    const mesh = found[part];
    if (!mesh) continue;
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    const cloned = materials.map((material) => {
      const copy = (material as THREE.MeshStandardMaterial).clone();
      copy.vertexColors = true;
      copy.emissive = new THREE.Color(0x000000);
      copy.emissiveIntensity = 1;
      return copy;
    });
    mesh.material = cloned.length === 1 ? cloned[0]! : cloned;
    if (part === "gripL" || part === "gripR") gripMaterials.push(...cloned);
  }
  for (const mesh of [found.gripL, found.gripR, found.gear]) {
    if (mesh) mesh.frustumCulled = false; // positions shift with animation
  }

  interface SkinData {
    attr: THREE.BufferAttribute;
    array: Float32Array;
    count: number;
    lums: Float32Array;
    mask: Uint8Array | null;
  }
  function prepareSkin(mesh: THREE.Mesh | null, selective: boolean): SkinData | null {
    const attr = mesh?.geometry.attributes.color;
    if (!attr) return null;
    const array = attr.array as Float32Array;
    const count = Math.floor(array.length / 3);
    const lums = new Float32Array(count);
    const mask = selective ? new Uint8Array(count) : null;
    for (let i = 0; i < count; i++) {
      const r = array[i * 3]!;
      const g = array[i * 3 + 1]!;
      const b = array[i * 3 + 2]!;
      lums[i] = 0.2126 * r + 0.7152 * g + 0.0722 * b;
      if (mask) {
        const max = Math.max(r, g, b);
        const min = Math.min(r, g, b);
        mask[i] = max > 0.02 && (max - min) / max > 0.35 ? 1 : 0;
      }
    }
    return { attr: attr as THREE.BufferAttribute, array, count, lums, mask };
  }
  const skinData: Partial<Record<"gripL" | "gripR" | "body" | "gear", SkinData | null>> = {
    gripL: prepareSkin(found.gripL, true),
    gripR: prepareSkin(found.gripR, true),
    body: prepareSkin(found.body, false),
    gear: prepareSkin(found.gear, false),
  };
  const skinColor = new THREE.Color();

  function recolorPart(part: "gripL" | "gripR" | "body" | "gear", hex: string): void {
    const data = skinData[part];
    if (!data) return;
    skinColor.set(hex);
    const { array, count, lums, mask, attr } = data;
    const lum = 0.2126 * skinColor.r + 0.7152 * skinColor.g + 0.0722 * skinColor.b;
    if (lum < 0.0008) {
      for (let i = 0; i < count; i++) {
        if (mask && !mask[i]) continue;
        array[i * 3] = 0;
        array[i * 3 + 1] = 0;
        array[i * 3 + 2] = 0;
      }
    } else {
      const nr = skinColor.r / lum;
      const ng = skinColor.g / lum;
      const nb = skinColor.b / lum;
      for (let i = 0; i < count; i++) {
        if (mask && !mask[i]) continue;
        const l = lums[i]!;
        const j = i * 3;
        array[j] = Math.min(1, nr * l);
        array[j + 1] = Math.min(1, ng * l);
        array[j + 2] = Math.min(1, nb * l);
      }
    }
    attr.needsUpdate = true;
  }

  function applySkin(): void {
    for (const part of ["gripL", "gripR", "body", "gear"] as const) recolorPart(part, skinColors[part]);
    applyRingColor();
  }
  applySkin();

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
    if (tween) {
      const k = Math.min(1, (performance.now() - tween.start) / tween.duration);
      const eased = k < 0.5 ? 4 * k * k * k : 1 - Math.pow(-2 * k + 2, 3) / 2;
      camera.position.lerpVectors(tween.fromPos, tween.toPos, eased);
      controls.target.lerpVectors(tween.fromTarget, tween.toTarget, eased);
      if (k >= 1) tween = null;
    }
    controls.autoRotate = autoRotate && !tween;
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

  const api: Twin = {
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

    setLedFrame(frame: LedFrame | null): void {
      ledFrame = frame;
      applyLedFrame();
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
      flyTo(VIEW_POSITIONS.iso);
    },

    setViewPreset(preset: TwinViewPreset): void {
      const target = VIEW_POSITIONS[preset];
      if (target) flyTo(target);
    },

    setAutoRotate(enabled: boolean): void {
      autoRotate = enabled;
    },

    setStale(_stale: boolean): void {
      // Visual dimming is handled with CSS classes on the viewport (keeps last real frame).
    },

    setTheme(next: "light" | "dark"): void {
      if (theme === next) return;
      theme = next;
      applySceneTheme();
    },

    setSkin(colors: SkinColors): void {
      skinColors = { ...colors };
      applySkin();
    },

    setRenderOptions(options: Partial<TwinRenderOptions>): void {
      if (options.showGrid !== undefined) showGrid = options.showGrid;
      if (options.showGlow !== undefined) showGlow = options.showGlow;
      applySceneTheme();
    },
  };
  // Debug handle for the dev console / automated checks.
  (window as unknown as Record<string, unknown>).__twinDebug = {
    scene,
    camera,
    controls,
    glbScene: gltf.scene,
    api,
    ring: found.ring,
  };
  return api;
}
