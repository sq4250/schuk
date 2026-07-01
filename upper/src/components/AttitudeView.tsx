import { useRef, useEffect } from "react";
import * as THREE from "three";
import "./AttitudeView.css";

interface Props {
  roll: number;
  pitch: number;
  yaw: number;
  label: string;
  accent: string;
}

function makeLabelSprite(text: string, color: string): THREE.Sprite {
  const canvas = document.createElement("canvas");
  canvas.width = 64;
  canvas.height = 64;
  const ctx = canvas.getContext("2d")!;
  ctx.fillStyle = color;
  ctx.font = "bold 42px 'Segoe UI', 'Microsoft YaHei', monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, 32, 32);
  const tex = new THREE.CanvasTexture(canvas);
  tex.minFilter = THREE.LinearFilter;
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false, depthWrite: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(0.25, 0.25, 1);
  return sprite;
}

function createAxis(dir: THREE.Vector3, color: number, length: number): THREE.Group {
  const group = new THREE.Group();

  const shaftLen = length * 0.78;
  const tipLen = length * 0.22;
  const shaftR = 0.028;
  const tipR = 0.065;

  // Shaft: thin cylinder
  const shaftGeo = new THREE.CylinderGeometry(shaftR, shaftR, shaftLen, 16);
  const shaftMat = new THREE.MeshStandardMaterial({ color, roughness: 0.35, metalness: 0.1 });
  const shaft = new THREE.Mesh(shaftGeo, shaftMat);
  shaft.position.y = shaftLen / 2;
  group.add(shaft);

  // Arrow tip: cone
  const tipGeo = new THREE.ConeGeometry(tipR, tipLen, 16);
  const tipMat = new THREE.MeshStandardMaterial({ color, roughness: 0.3, metalness: 0.15, emissive: color, emissiveIntensity: 0.2 });
  const tip = new THREE.Mesh(tipGeo, tipMat);
  tip.position.y = shaftLen + tipLen / 2;
  group.add(tip);

  // Point the group toward `dir`
  const up = new THREE.Vector3(0, 1, 0);
  const quat = new THREE.Quaternion().setFromUnitVectors(up, dir.normalize());
  group.setRotationFromQuaternion(quat);

  return group;
}

export default function AttitudeView({ roll, pitch, yaw, label, accent }: Props) {
  const containerRef = useRef<HTMLDivElement>(null);
  const mountRef = useRef<{
    renderer: THREE.WebGLRenderer;
    scene: THREE.Scene;
    camera: THREE.PerspectiveCamera;
    gizmo: THREE.Group;
  } | null>(null);

  // Init once
  useEffect(() => {
    const container = containerRef.current;
    if (!container || mountRef.current) return;

    const W = 300, H = 300;

    // Renderer
    const renderer = new THREE.WebGLRenderer({ alpha: true, antialias: true });
    renderer.setSize(W, H);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.2;
    container.appendChild(renderer.domElement);

    // Scene
    const scene = new THREE.Scene();
    scene.background = null;

    // Camera
    const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 20);
    camera.position.set(2.4, 1.8, 2.8);
    camera.lookAt(0, 0.2, 0);

    // Lights
    const ambient = new THREE.AmbientLight(0x8899bb, 1.8);
    scene.add(ambient);
    const key = new THREE.DirectionalLight(0xffffff, 3);
    key.position.set(2, 4, 3);
    scene.add(key);
    const fill = new THREE.DirectionalLight(0x8899cc, 1.2);
    fill.position.set(-2, 0.5, -1);
    scene.add(fill);
    const rim = new THREE.DirectionalLight(0xaaccff, 2);
    rim.position.set(0, -0.3, 1.5);
    scene.add(rim);

    // Gizmo group (rotated by attitude)
    const gizmo = new THREE.Group();

    const L = 0.9;

    // NWU → Three.js: X=forward(+Z), Y=left(-X), Z=up(+Y)
    const v3 = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z);
    const axisX = v3(0, 0, 1);   // forward
    const axisY = v3(-1, 0, 0);  // left
    const axisZ = v3(0, 1, 0);   // up

    gizmo.add(createAxis(axisX, 0xe04040, L)); // X = red
    gizmo.add(createAxis(axisY, 0x30b830, L)); // Y = green
    gizmo.add(createAxis(axisZ, 0x3070d0, L)); // Z = blue

    const sphereGeo = new THREE.SphereGeometry(0.065, 24, 24);
    const sphereMat = new THREE.MeshStandardMaterial({ color: 0xeeeeee, roughness: 0.25, metalness: 0.3 });
    gizmo.add(new THREE.Mesh(sphereGeo, sphereMat));

    const labelPos = L * 1.12;
    const addLabel = (txt: string, dir: THREE.Vector3, color: string) => {
      const s = makeLabelSprite(txt, color);
      s.position.copy(dir.clone().multiplyScalar(labelPos));
      gizmo.add(s);
    };
    addLabel("X", axisX, "#ff5555");
    addLabel("Y", axisY, "#55ee55");
    addLabel("Z", axisZ, "#5599ff");

    // Shadow disc
    const shadowGeo = new THREE.CircleGeometry(0.25, 24);
    const shadowMat = new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.2, side: THREE.DoubleSide });
    const shadow = new THREE.Mesh(shadowGeo, shadowMat);
    shadow.rotation.x = -Math.PI / 2;
    shadow.position.y = -0.45;
    gizmo.add(shadow);

    scene.add(gizmo);

    mountRef.current = { renderer, scene, camera, gizmo };
    renderer.render(scene, camera);

    return () => {
      renderer.dispose();
      container.removeChild(renderer.domElement);
      mountRef.current = null;
    };
  }, []);

  // Update rotation each frame
  useEffect(() => {
    const m = mountRef.current;
    if (!m) return;
    const d2r = Math.PI / 180;
    const y = yaw * d2r, p = pitch * d2r, r = roll * d2r;
    m.gizmo.rotation.set(0, 0, 0);
    m.gizmo.rotateOnWorldAxis(new THREE.Vector3(0, 1, 0), y);   // yaw around up
    m.gizmo.rotateOnWorldAxis(new THREE.Vector3(-1, 0, 0), p);  // pitch around left
    m.gizmo.rotateOnWorldAxis(new THREE.Vector3(0, 0, 1), r);   // roll around forward
    m.renderer.render(m.scene, m.camera);
  }, [roll, pitch, yaw]);

  return (
    <div className="attitude-view">
      <div className="attitude-canvas-wrap" ref={containerRef} />
      <div className="attitude-label">{label}</div>
      <div className="attitude-numbers" style={{ color: accent }}>
        <span>R {roll.toFixed(1)}°</span>
        <span>P {pitch.toFixed(1)}°</span>
        <span>Y {yaw.toFixed(1)}°</span>
      </div>
    </div>
  );
}
