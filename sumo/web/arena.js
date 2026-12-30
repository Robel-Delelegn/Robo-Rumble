// The 3D hall, ring, crowd and robots. Units are metres, z is up, as in the physics.
import * as THREE from './vendor/three.module.js';
import { RoomEnvironment } from './vendor/RoomEnvironment.js';
import { OrbitControls } from './vendor/OrbitControls.js';

export function unpack(buffer) {
  const size = new DataView(buffer).getUint32(0, true);
  const head = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, size)));
  for (const a of head.arrays) {
    const n = a.shape.reduce((x, y) => x * y, 1);
    head[a.name] = new (a.type === 'uint32' ? Uint32Array : Float32Array)(buffer, 4 + size + a.offset, n);
  }
  return head;
}

function random(seed) {           // the hall looks the same every time
  return () => ((seed = Math.imul(seed ^ (seed >>> 15), 2246822519) + 0x9e3779b9 | 0) >>> 0) / 4294967296;
}

function canvas(w, h, draw) {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  draw(c.getContext('2d'), w, h);
  return c;
}

function texture(c, color = true) {
  const t = new THREE.CanvasTexture(c);
  if (color) t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

function grain(size, spread, seed, blur = 0) {
  const rnd = random(seed);
  const base = canvas(size, size, (g) => {
    const d = g.createImageData(size, size);
    for (let i = 0; i < d.data.length; i += 4) {
      d.data[i] = d.data[i + 1] = d.data[i + 2] = 128 + (rnd() - .5) * spread; d.data[i + 3] = 255;
    }
    g.putImageData(d, 0, 0);
  });
  if (!blur) return base;
  return canvas(size, size, (g) => { g.filter = `blur(${blur}px)`; g.drawImage(base, 0, 0); });
}

export class Arena {
  constructor(element, scene, colors, still, info) {
    this.data = scene;
    this.colors = colors;
    const r = this.renderer = new THREE.WebGLRenderer({ canvas: element, antialias: true, preserveDrawingBuffer: still, powerPreference: 'high-performance' });
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.05;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x07080a);
    this.scene.fog = new THREE.Fog(0x07080a, 9, 24);
    const pm = new THREE.PMREMGenerator(r);
    this.scene.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.32;
    this.camera = new THREE.PerspectiveCamera(36, 1, 0.05, 60);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(0, -5, 2.4);
    this.look = new THREE.Vector3(0, 0, .4);
    this.angle = -Math.PI / 2; this.distance = 5; this.height = 2;
    this.orbit = new OrbitControls(this.camera, element);
    this.orbit.enabled = false; this.orbit.enableDamping = true;
    this.orbit.minDistance = 1.2; this.orbit.maxDistance = 8; this.orbit.maxPolarAngle = 1.5;
    this.free = false;
    this.excited = 0;
    this.lights(); this.hall(); this.ring(); this.crowd(); this.robots(); this.tags(info);
  }

  lights() {
    const spot = (x, y, z, color, power, shadow, angle = .62) => {
      const l = new THREE.SpotLight(color, power, 0, angle, .55, 1.6);
      l.position.set(x, y, z); l.target.position.set(0, 0, .2);
      if (shadow) {
        l.castShadow = true; l.shadow.mapSize.set(2048, 2048); l.shadow.radius = 4;
        l.shadow.camera.near = 2; l.shadow.camera.far = 11; l.shadow.bias = -0.0002; l.shadow.normalBias = 0.012;
      }
      this.scene.add(l, l.target);
    };
    spot(2.6, -2.8, 5.6, 0xfff1df, 150, true); spot(-3, 2.2, 5.6, 0xe6efff, 105, true);
    spot(-3.2, -3.2, 5.2, 0xfff6ea, 40, false); spot(3.4, 3, 5, 0xffffff, 45, false);
    this.scene.add(new THREE.HemisphereLight(0x9fb4d8, 0x2a2622, .25));
    // Lighting truss with visible lamps
    const metal = new THREE.MeshStandardMaterial({ color: 0x9a9fa8, metalness: .9, roughness: .4 });
    const glow = new THREE.MeshBasicMaterial({ color: new THREE.Color(5, 4.8, 4.4) });
    const bar = (a, b, w = .03) => {
      const d = b.clone().sub(a), m = new THREE.Mesh(new THREE.CylinderGeometry(w, w, d.length(), 8), metal);
      m.position.copy(a).addScaledVector(d, .5); m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize());
      this.scene.add(m);
    };
    const corners = [[-3.4, -3.4], [3.4, -3.4], [3.4, 3.4], [-3.4, 3.4]];
    corners.forEach(([x, y], i) => {
      const [X, Y] = corners[(i + 1) % 4], a = new THREE.Vector3(x, y, 5.9), b = new THREE.Vector3(X, Y, 5.9);
      for (const up of [0, .3]) bar(a.clone().setZ(5.9 + up), b.clone().setZ(5.9 + up));
      for (let k = 0; k < 14; k++) {
        const p = a.clone().lerp(b, k / 14), q = a.clone().lerp(b, (k + 1) / 14);
        bar(k % 2 ? p : p.clone().setZ(6.2), k % 2 ? q.clone().setZ(6.2) : q, .014);
        if (k % 3 === 1) {
          const lamp = new THREE.Mesh(new THREE.CylinderGeometry(.1, .15, .26, 20), new THREE.MeshStandardMaterial({ color: 0x15171b, roughness: .6 }));
          const face = new THREE.Mesh(new THREE.CircleGeometry(.12, 20), glow);
          lamp.position.copy(p).setZ(5.72); lamp.lookAt(0, 0, .2); lamp.rotateX(-Math.PI / 2);
          face.position.copy(lamp.position); face.lookAt(0, 0, .2); face.translateZ(.14);
          this.scene.add(lamp, face);
        }
      }
    });
  }

  hall() {
    const bump = texture(grain(512, 90, 7, 1), false);
    bump.wrapS = bump.wrapT = THREE.RepeatWrapping; bump.repeat.set(14, 14);
    const stain = texture(canvas(1024, 1024, (g, w) => {
      g.fillStyle = '#34373c'; g.fillRect(0, 0, w, w);
      const rnd = random(3);
      for (let i = 0; i < 260; i++) {
        const x = rnd() * w, y = rnd() * w, s = 20 + rnd() * 130, a = g.createRadialGradient(x, y, 0, x, y, s);
        a.addColorStop(0, rnd() < .5 ? 'rgba(20,21,24,.16)' : 'rgba(92,96,104,.10)'); a.addColorStop(1, 'transparent');
        g.fillStyle = a; g.fillRect(x - s, y - s, 2 * s, 2 * s);
      }
    }));
    stain.wrapS = stain.wrapT = THREE.RepeatWrapping; stain.repeat.set(5, 5);
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.MeshStandardMaterial({
      map: stain, bumpMap: bump, bumpScale: .5, roughness: .42, metalness: .05 }));
    floor.receiveShadow = true;
    this.scene.add(floor);
    // Low barriers around the floor
    const board = texture(canvas(2048, 128, (g, w, h) => {
      g.fillStyle = '#101216'; g.fillRect(0, 0, w, h);
      g.fillStyle = '#e9ebee'; g.font = '700 84px Barlow, sans-serif'; g.textBaseline = 'middle';
      for (let i = 0; i < 3; i++) g.fillText('ROBO-RUMBLE', 120 + i * 700, h / 2 + 4);
    }));
    const wall = new THREE.MeshStandardMaterial({ map: board, roughness: .5 });
    const plain = new THREE.MeshStandardMaterial({ color: 0x1a1d22, roughness: .6 });
    for (let i = 0; i < 4; i++) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(8.6, .12, .56), [plain, plain, wall, wall, plain, plain]);
      b.material = [plain, plain, plain, wall, plain, plain];
      const face = new THREE.Mesh(new THREE.PlaneGeometry(8.6, .54), wall), a = i * Math.PI / 2;
      b.position.set(4.36 * Math.sin(a), -4.36 * Math.cos(a), .28); b.rotation.z = a;
      face.position.set(4.295 * Math.sin(a), -4.295 * Math.cos(a), .28); face.rotation.set(Math.PI / 2, a + Math.PI, 0);
      b.castShadow = b.receiveShadow = true;
      this.scene.add(b, face);
    }
  }

  ring() {
    const R = this.data.ring_radius, H = this.data.ring_height;
    const mat = canvas(2048, 2048, (g, w) => {
      const c = w / 2, px = c / R;
      g.fillStyle = '#b3a48c'; g.fillRect(0, 0, w, w);
      const rnd = random(11);
      for (let i = 0; i < 420; i++) {        // wear and dust
        const x = rnd() * w, y = rnd() * w, s = 20 + rnd() * 170, a = g.createRadialGradient(x, y, 0, x, y, s);
        a.addColorStop(0, rnd() < .5 ? 'rgba(84,70,52,.10)' : 'rgba(214,202,180,.10)'); a.addColorStop(1, 'transparent');
        g.fillStyle = a; g.fillRect(x - s, y - s, 2 * s, 2 * s);
      }
      g.lineCap = 'round';
      for (let i = 0; i < 260; i++) {        // scuffs
        const x = rnd() * w, y = rnd() * w, a = rnd() * 7, l = 10 + rnd() * 90;
        g.strokeStyle = `rgba(48,40,30,${.03 + rnd() * .10})`; g.lineWidth = 1 + rnd() * 4;
        g.beginPath(); g.moveTo(x, y); g.lineTo(x + Math.cos(a) * l, y + Math.sin(a) * l); g.stroke();
      }
      g.strokeStyle = '#efe9dc'; g.lineWidth = .05 * px;
      g.beginPath(); g.arc(c, c, (R - .045) * px, 0, 7); g.stroke();
      g.lineWidth = .025 * px;
      for (const s of [-1, 1]) { g.beginPath(); g.moveTo(c + s * .45 * px, c - .22 * px); g.lineTo(c + s * .45 * px, c + .22 * px); g.stroke(); }
      g.fillStyle = 'rgba(52,43,32,.55)'; g.font = `700 ${.2 * px}px Barlow, sans-serif`; g.textAlign = 'center'; g.textBaseline = 'middle';
      g.fillText('ROBO-RUMBLE', c, c + .85 * px);
      g.save(); g.translate(c, c); g.rotate(Math.PI); g.fillText('ROBO-RUMBLE', 0, .85 * px); g.restore();
    });
    const bump = texture(grain(1024, 150, 5, .7), false);
    const top = new THREE.Mesh(new THREE.CircleGeometry(R, 128), new THREE.MeshStandardMaterial({
      map: texture(mat), bumpMap: bump, bumpScale: .8, roughness: .88 }));
    top.position.z = H + .0005; top.receiveShadow = true;
    const side = new THREE.Mesh(new THREE.CylinderGeometry(R, R, H, 128, 1, true), new THREE.MeshStandardMaterial({ color: 0x1b1d22, roughness: .5, metalness: .4 }));
    side.rotation.x = Math.PI / 2; side.position.z = H / 2; side.castShadow = side.receiveShadow = true;
    const glow = (k) => { const c = new THREE.Color(this.colors[k]); return c.multiplyScalar(3 / Math.max(.05, c.r, c.g, c.b)); };
    const strip = (color, from) => {
      const m = new THREE.Mesh(new THREE.TorusGeometry(R + .004, .012, 10, 96, Math.PI), new THREE.MeshBasicMaterial({ color }));
      m.position.z = H * .55; m.rotation.z = from; return m;
    };
    this.scene.add(top, side, strip(glow(0), Math.PI / 2), strip(glow(1), -Math.PI / 2));
  }

  crowd() {
    const rnd = random(21), rows = 6, people = [];
    const seat = new THREE.MeshStandardMaterial({ color: 0x121419, roughness: .9 });
    for (let side = 0; side < 4; side++) {
      const a = side * Math.PI / 2;
      for (let row = 0; row < rows; row++) {
        const d = 5.5 + row * .75, z = .15 + row * .42, step = new THREE.Mesh(new THREE.BoxGeometry(2 * d, .75, z), seat);
        step.position.set(d * Math.sin(a), -d * Math.cos(a), z / 2); step.rotation.z = a; step.receiveShadow = true;
        this.scene.add(step);
        for (let x = -d + .5; x < d - .4; x += .52) {
          if (rnd() < .13) continue;
          const u = x + (rnd() - .5) * .16;
          people.push({ x: d * Math.sin(a) + u * Math.cos(a), y: -d * Math.cos(a) + u * Math.sin(a), z, a, phase: rnd() * 7, size: .9 + rnd() * .2, eager: rnd() });
        }
      }
    }
    const body = new THREE.CapsuleGeometry(.17, .42, 6, 12), head = new THREE.SphereGeometry(.105, 14, 12);
    body.rotateX(Math.PI / 2); body.scale(1.15, .75, 1);
    this.people = people;
    this.bodies = new THREE.InstancedMesh(body, new THREE.MeshStandardMaterial({ roughness: .95 }), people.length);
    this.heads = new THREE.InstancedMesh(head, new THREE.MeshStandardMaterial({ roughness: .8 }), people.length);
    const cloth = [0x23272f, 0x3a3f4a, 0x57303a, 0x2c4359, 0x4b4a3c, 0x6b6f78, 0x7a2b22, 0x234a7a], skin = [0x8d5a3c, 0xc68e6a, 0x5b3826, 0xe0b092, 0x3f281c];
    people.forEach((_, i) => {
      this.bodies.setColorAt(i, new THREE.Color(cloth[Math.floor(rnd() * cloth.length)]));
      this.heads.setColorAt(i, new THREE.Color(skin[Math.floor(rnd() * skin.length)]));
    });
    this.scene.add(this.bodies, this.heads);
    this.bodies.frustumCulled = this.heads.frustumCulled = false;
  }

  robots() {
    const d = this.data;
    this.links = [];
    const shapes = d.parts.map((p, k) => {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(d[`p${k}`], 3));
      g.setAttribute('normal', new THREE.BufferAttribute(d[`n${k}`], 3));
      g.setIndex(new THREE.BufferAttribute(d[`i${k}`], 1));
      return g;
    });
    for (const team of this.colors) {
      const paint = new THREE.MeshPhysicalMaterial({ color: team, roughness: .42, metalness: .1, clearcoat: .7, clearcoatRoughness: .25 });
      const others = new Map();
      const links = Array.from({ length: d.bodies }, () => new THREE.Group());
      d.parts.forEach((p, k) => {
        let m = paint;
        if (!p.team) {
          const key = p.rgba.join();
          if (!others.has(key)) {
            const dark = p.rgba[0] < .2;
            others.set(key, new THREE.MeshStandardMaterial({ color: new THREE.Color(...(dark ? [.018, .019, .022] : p.rgba.slice(0, 3).map(c => c * .72))), roughness: dark ? .55 : .35, metalness: dark ? .1 : .65 }));
          }
          m = others.get(key);
        }
        const mesh = new THREE.Mesh(shapes[k], m);
        mesh.position.set(...p.pos); mesh.quaternion.set(p.quat[1], p.quat[2], p.quat[3], p.quat[0]);
        mesh.castShadow = mesh.receiveShadow = true;
        links[p.body].add(mesh);
      });
      this.scene.add(...links);
      this.links.push(...links);
    }
    this.bases = [this.links[0], this.links[d.bodies]];
  }

  // Name and competitor float above each robot, in its colour.
  tags(info) {
    this.order = 1;
    this.labels = info.names.map((name, k) => {
      let wide = 0;
      const c = canvas(1024, 256, (g, w) => {
        const fit = (text, weight, size, most) => {
          do g.font = `${weight} ${size}px Barlow, sans-serif`; while (g.measureText(text).width > most && --size > 20);
          return g.measureText(text).width;
        };
        g.textAlign = 'center'; g.textBaseline = 'middle';
        wide = Math.max(fit(info.people[k], 500, 58, 900), fit(name, 700, 104, 900)) + 70;
        g.fillStyle = 'rgba(11,12,15,.72)'; g.beginPath(); g.roundRect((w - wide) / 2, 8, wide, 226, 24); g.fill();
        g.fillStyle = this.colors[k]; g.fillRect((w - wide) / 2 + 24, 218, wide - 48, 10);
        g.fillStyle = info.text[k]; g.fillText(name, w / 2, 82);
        fit(info.people[k], 500, 58, 900); g.fillStyle = '#d5d8dd'; g.fillText(info.people[k], w / 2, 172);
      });
      const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture(c), transparent: true, depthWrite: false, depthTest: false, toneMapped: false, fog: false }));
      s.wide = wide / 1024 * .88;
      s.scale.set(.88, .22, 1); s.renderOrder = 5 + k;
      this.scene.add(s);
      return s;
    });
  }

  // Robot poses at a (fractional) frame of a recorded round.
  pose(round, frame) {
    const last = round.frames - 1, i = Math.min(last, Math.max(0, Math.floor(frame))), j = Math.min(last, i + 1);
    const f = Math.min(1, Math.max(0, frame - i)), n = this.links.length, p = round.poses;
    const a = new THREE.Quaternion(), b = new THREE.Quaternion();
    this.links.forEach((g, k) => {
      const u = (i * n + k) * 7, v = (j * n + k) * 7;
      g.position.set(p[u] + (p[v] - p[u]) * f, p[u + 1] + (p[v + 1] - p[u + 1]) * f, p[u + 2] + (p[v + 2] - p[u + 2]) * f);
      a.set(p[u + 4], p[u + 5], p[u + 6], p[u + 3]); b.set(p[v + 4], p[v + 5], p[v + 6], p[v + 3]);
      g.quaternion.slerpQuaternions(a, b, f);
    });
  }

  moveCrowd(clock) {
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), z = new THREE.Vector3(0, 0, 1), s = new THREE.Vector3(), v = new THREE.Vector3();
    const e = this.excited;
    this.people.forEach((p, i) => {
      const jump = Math.max(0, Math.sin(clock * (5 + 3 * p.eager) + p.phase)) * .16 * Math.max(0, e * 1.5 - p.eager);
      const sway = .015 * Math.sin(clock * 1.3 + p.phase);
      q.setFromAxisAngle(z, p.a + sway * 4); s.setScalar(p.size);
      m.compose(v.set(p.x + sway, p.y + sway, p.z + .4 + jump), q, s); this.bodies.setMatrixAt(i, m);
      m.compose(v.set(p.x + sway * 1.5, p.y + sway, p.z + .4 + .53 * p.size + jump), q, s); this.heads.setMatrixAt(i, m);
    });
    this.bodies.instanceMatrix.needsUpdate = this.heads.instanceMatrix.needsUpdate = true;
  }

  // mode: intro, ready, fight, result, final. dt = 0 jumps straight to the wanted view.
  direct(mode, clock, dt, winner) {
    const [a, b] = this.bases.map(g => g.position), mid = a.clone().add(b).multiplyScalar(.5);
    const apart = Math.hypot(a.x - b.x, a.y - b.y);
    let want, dist, high, fov = 36;
    if (mode === 'intro') { want = this.angle + .22; dist = 4.7 - Math.min(1.2, clock * .24); high = 1.5; mid.set(0, 0, .35); }
    else if (mode === 'final' || (mode === 'result' && winner !== null)) {
      const w = this.bases[winner ?? 0].position; mid.copy(w); want = this.angle + .3; dist = 2.6; high = .75;
    } else {
      // Look at the pair from the side, and stay on the side where the camera already is.
      const line = Math.atan2(b.y - a.y, b.x - a.x);
      want = line - Math.PI / 2 + .3;
      while (want - this.angle > Math.PI / 2) want -= Math.PI;
      while (want - this.angle < -Math.PI / 2) want += Math.PI;
      dist = 2.7 + .85 * Math.max(0, apart - .6); high = 1.2 + .25 * apart;
    }
    const follow = (rate) => dt ? 1 - Math.exp(-dt * rate) : 1;
    this.angle += (want - this.angle) * follow(mode === 'fight' ? .55 : .8);
    this.distance += (dist - this.distance) * follow(1.3);
    this.height += (high - this.height) * follow(1.3);
    mid.z = Math.max(.3, mid.z * .8);
    this.look.lerp(mid, follow(3));
    if (this.free) { this.orbit.target.lerp(this.look, follow(2)); this.orbit.update(); return; }
    this.camera.fov = fov;
    this.camera.position.set(this.look.x + Math.cos(this.angle) * this.distance, this.look.y + Math.sin(this.angle) * this.distance, this.height);
    this.camera.lookAt(this.look);
  }

  size(w, h, ratio) {
    this.renderer.setPixelRatio(ratio); this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
  }

  // Above the robots, side by side when the robots are too close for both.
  placeTags(shown) {
    const right = new THREE.Vector3().setFromMatrixColumn(this.camera.matrixWorld, 0);
    const apart = this.bases[1].position.clone().sub(this.bases[0].position).dot(right);
    if (Math.abs(apart) > .12) this.order = Math.sign(apart);        // no jumping while they are level
    const push = Math.max(0, (this.labels[0].wide + this.labels[1].wide) / 2 + .03 - apart * this.order) / 2 * this.order;
    this.labels.forEach((s, k) => {
      const p = this.bases[k].position;
      s.visible = shown; s.position.set(p.x, p.y, p.z + .34).addScaledVector(right, k ? push : -push);
    });
  }

  render() { this.camera.updateProjectionMatrix(); this.renderer.render(this.scene, this.camera); }
}
