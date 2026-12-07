/** 浏览器三维可视化：机械臂、路径/采样点、障碍安全边界、碰撞点与执行进度。 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RobotController } from './robotController.js';
import { forwardKinematics } from './fk.js';

const STATE_COLORS = {
  IDLE: 0x86a6c7,
  PLANNING: 0xefb84d,
  EXECUTING: 0x54b8ff,
  DONE: 0x45d6a0,
  ERROR: 0xef6674,
};

function disposeObject(object) {
  object.traverse((child) => {
    child.geometry?.dispose?.();
    if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose?.());
    else child.material?.dispose?.();
  });
}

function toVector3(values) {
  return new THREE.Vector3(values[0], values[1], values[2]);
}

export class SimulationView {
  constructor(container, options = {}) {
    if (!container) throw new TypeError('SimulationView 需要容器元素');
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0b1220);
    this.scene.fog = new THREE.Fog(0x0b1220, 35, 75);
    this.camera = new THREE.PerspectiveCamera(48, 1, 0.05, 200);
    this.camera.position.set(26, 22, 26);
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.shadowMap.enabled = true;
    container.replaceChildren(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(-2, 8, -2);
    this.controls.enableDamping = true;
    this.controls.maxDistance = 90;
    this.controls.minDistance = 8;

    this.robotController = null;
    this.robotRoot = null;
    this.obstacleGroup = new THREE.Group();
    this.overlayGroup = new THREE.Group();
    this.scene.add(this.obstacleGroup, this.overlayGroup);
    this._executionToken = 0;
    this._resizeObserver = new ResizeObserver(() => this.resize());
    this._resizeObserver.observe(container);

    this.scene.add(new THREE.HemisphereLight(0xbad7ff, 0x162136, 2.2));
    const key = new THREE.DirectionalLight(0xffffff, 2.8);
    key.position.set(15, 28, 18);
    key.castShadow = true;
    this.scene.add(key);
    const grid = new THREE.GridHelper(42, 42, 0x426083, 0x24344b);
    grid.position.y = 0;
    this.scene.add(grid);
    const axes = new THREE.AxesHelper(3);
    this.scene.add(axes);

    this.resize();
    this._animate = this._animate.bind(this);
    this.renderer.setAnimationLoop(this._animate);
    if (options.obstacles) this.setObstacles(options.obstacles, options.safetyMargin);
  }

  async loadRobot(modelUrl, jointMapUrl) {
    const response = await fetch(jointMapUrl);
    if (!response.ok) throw new Error(`关节配置加载失败：${response.status}`);
    const jointMap = await response.json();
    const controller = new RobotController();
    const { robot } = await controller.loadRobot(modelUrl, jointMap, { expectJointCount: 6 });
    robot.traverse((child) => {
      if (child.isMesh) {
        child.castShadow = true;
        child.receiveShadow = true;
      }
    });
    this.robotController = controller;
    this.robotRoot = robot;
    this.scene.add(robot);
    return controller;
  }

  resize() {
    const width = Math.max(1, this.container.clientWidth);
    const height = Math.max(1, this.container.clientHeight);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height, false);
  }

  _animate() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  setObstacles(obstacles = [], safetyMargin = 0.4) {
    disposeObject(this.obstacleGroup);
    this.obstacleGroup.clear();
    for (const obstacle of obstacles) {
      const min = toVector3(obstacle.min);
      const max = toVector3(obstacle.max);
      const size = max.clone().sub(min);
      const center = min.clone().add(max).multiplyScalar(0.5);
      const mesh = new THREE.Mesh(
        new THREE.BoxGeometry(size.x, size.y, size.z),
        new THREE.MeshStandardMaterial({ color: 0xef6674, transparent: true, opacity: 0.58 })
      );
      mesh.position.copy(center);
      mesh.name = `obstacle:${obstacle.id ?? 'unnamed'}`;
      this.obstacleGroup.add(mesh);

      const safeSize = size.clone().addScalar(safetyMargin * 2);
      const edges = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.BoxGeometry(safeSize.x, safeSize.y, safeSize.z)),
        new THREE.LineBasicMaterial({ color: 0xefb84d, transparent: true, opacity: 0.8 })
      );
      edges.position.copy(center);
      edges.name = `safety:${obstacle.id ?? 'unnamed'}`;
      this.obstacleGroup.add(edges);
    }
  }

  clearOverlays() {
    disposeObject(this.overlayGroup);
    this.overlayGroup.clear();
  }

  setJointPath(path, model, options = {}) {
    this.clearOverlays();
    if (!Array.isArray(path) || path.length < 1) return;
    const points = path.map((q) => toVector3(forwardKinematics(model, q).tcp.p));
    this._addPolyline(points, options.color ?? 0x45d6a0, 'planned-path');
    this._addPoints(points, options.pointColor ?? 0xb9ffe6, options.pointSize ?? 0.12, 'path-samples');
    const marker = new THREE.Mesh(
      new THREE.SphereGeometry(0.24, 18, 12),
      new THREE.MeshBasicMaterial({ color: 0xffffff })
    );
    marker.position.copy(points[0]);
    marker.name = 'execution-marker';
    this.overlayGroup.add(marker);
  }

  setPoseTrack(poses, options = {}) {
    this.clearOverlays();
    const points = poses.map((pose) => toVector3(pose.position));
    this._addPolyline(points, options.color ?? 0x54b8ff, 'pose-track');
    this._addPoints(points, options.pointColor ?? 0xcdeaff, options.pointSize ?? 0.14, 'pose-samples');
  }

  setSearchSamples(samples, model, options = {}) {
    const points = samples.map((sample) =>
      toVector3(forwardKinematics(model, sample.q ?? sample).tcp.p)
    );
    this._addPoints(points, options.color ?? 0x9b8cff, options.size ?? 0.07, 'search-samples');
  }

  showCollisionPoint(position, message = '') {
    const marker = new THREE.Mesh(
      new THREE.SphereGeometry(0.34, 20, 14),
      new THREE.MeshBasicMaterial({ color: 0xff304f })
    );
    marker.position.copy(toVector3(position));
    marker.userData.message = message;
    marker.name = 'collision-hit';
    this.overlayGroup.add(marker);
  }

  _addPolyline(points, color, name) {
    if (points.length < 2) return;
    const geometry = new THREE.BufferGeometry().setFromPoints(points);
    const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color }));
    line.name = name;
    this.overlayGroup.add(line);
  }

  _addPoints(points, color, size, name) {
    if (!points.length) return;
    const geometry = new THREE.BufferGeometry().setFromPoints(points);
    const cloud = new THREE.Points(
      geometry,
      new THREE.PointsMaterial({ color, size, sizeAttenuation: true })
    );
    cloud.name = name;
    this.overlayGroup.add(cloud);
  }

  setStatus(status, stateElement = null) {
    const normalized = String(status || 'IDLE').toUpperCase();
    if (stateElement) {
      stateElement.textContent = normalized;
      const color = new THREE.Color(STATE_COLORS[normalized] ?? STATE_COLORS.IDLE);
      stateElement.style.color = `#${color.getHexString()}`;
      stateElement.style.borderColor = `#${color.getHexString()}`;
    }
  }

  stopExecution() {
    this._executionToken += 1;
  }

  async executeJointPath(path, model, options = {}) {
    if (!this.robotController) throw new Error('机械臂模型尚未加载');
    if (!Array.isArray(path) || path.length < 2) throw new Error('可执行路径至少需要 2 个点');
    const token = ++this._executionToken;
    const segmentDurationMs = options.segmentDurationMs ?? 120;
    const steps = options.stepsPerSegment ?? 5;
    const marker = this.overlayGroup.getObjectByName('execution-marker');

    for (let i = 1; i < path.length; i += 1) {
      for (let k = 1; k <= steps; k += 1) {
        if (token !== this._executionToken) return { ok: false, message: '执行已停止', progress: i / path.length };
        const t = k / steps;
        const q = path[i - 1].map((v, axis) => v + (path[i][axis] - v) * t);
        this.robotController.setAllJoints(q);
        if (marker) marker.position.copy(toVector3(forwardKinematics(model, q).tcp.p));
        options.onProgress?.({ index: i, total: path.length - 1, progress: (i - 1 + t) / (path.length - 1), joints: q });
        await new Promise((resolve) => setTimeout(resolve, segmentDurationMs / steps));
      }
    }
    return { ok: true, message: '轨迹执行预览完成', progress: 1 };
  }

  dispose() {
    this.stopExecution();
    this._resizeObserver.disconnect();
    this.renderer.setAnimationLoop(null);
    disposeObject(this.scene);
    this.renderer.dispose();
    this.controls.dispose();
  }
}

export async function createSimulationView(container, options = {}) {
  const view = new SimulationView(container, options);
  await view.loadRobot(options.modelUrl ?? './images/robot_articulated.glb',
    options.jointMapUrl ?? './images/joint_map.json');
  return view;
}
