// Render and input layer of the tunnel digger demo (Pages/DigGame.razor, Demos/DigGame.cs). All geometry, digging and checks are computed in C#;
// this file draws the chunk meshes with three.js, moves the camera (z is up, as in the library), and picks the point under the pointer.
// Controls:
//  - Tunnel / Road tunnel: drag = look, W A S D = move, Q / E = down / up, Shift = fast, click = dig
//  - Lignite mine (orbit mode): left-drag = orbit, right/middle-drag (or Shift+left-drag) = pan, scroll = zoom, W A S D / Q E = move target, F = focus excavator, click = action
import * as THREE from 'three';

let renderer, scene, camera, canvasEl, dotnet, ghost;
const chunks = new Map();
const keys = new Set();
let yaw = 0.6, pitch = -0.5, brushRadius = 0.5, running = false, hover = null;
const raycaster = new THREE.Raycaster();
const pos = new THREE.Vector3(-6, -6, 12);
const target = new THREE.Vector3(16, 16, 6);
let orbitMode = false, orbitDist = 26, followExcavator = false, camGoal = null;
let mineCenter = new THREE.Vector3(16, 16, 6), mineSize = [32, 32, 12];

function lookDir() {
    return new THREE.Vector3(Math.cos(pitch) * Math.cos(yaw), Math.cos(pitch) * Math.sin(yaw), Math.sin(pitch));
}

function applyCamera() {
    if (orbitMode) pos.copy(target).addScaledVector(lookDir(), -orbitDist);
    camera.position.copy(pos);
    camera.lookAt(orbitMode ? target : pos.clone().add(lookDir()));
}

window.addEventListener('keydown', e => {
    if (!running) return;
    if (e.code === 'KeyF' && orbitMode && !e.target?.matches('input,select,textarea')) { focusExcavator(); return; }
    keys.add(e.code);
});
window.addEventListener('keyup', e => keys.delete(e.code));
let frontSide = false, mineStyle = false, excavator = null, undercarriage = null, superstructure = null, wheelBoomGroup = null, dischargeBoomGroup = null, hoistCableL = null, hoistCableR = null, wheel = null, wheelSpin = 0.9, spoilLumps = [];

// a tab (Tunnel digger, Lignite mine) calls init with its own canvas; a canvas of an earlier tab is released first
export function init(canvas, ref, size, front = false, style = '') {
    dotnet = ref;
    frontSide = front;
    mineStyle = style === 'mine';
    orbitMode = mineStyle;
    mineSize = size ? [...size] : [32, 32, 12];
    mineCenter.set(mineSize[0] / 2, mineSize[1] / 2, mineSize[2] * 0.5);
    if (renderer && canvasEl !== canvas) {
        running = false;
        for (const m of chunks.values()) { m.geometry.dispose(); m.material.dispose(); }
        chunks.clear();
        renderer.dispose();
        renderer = null;
    }
    canvasEl = canvas;
    if (!renderer) {
        renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
        renderer.setPixelRatio(window.devicePixelRatio || 1);
        if (mineStyle) { renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap; }
        scene = new THREE.Scene();
        scene.background = new THREE.Color(0xcfd8e3);
        camera = new THREE.PerspectiveCamera(60, 1, 0.05, 1500);
        camera.up.set(0, 0, 1);
        scene.add(new THREE.HemisphereLight(0xffffff, 0x706a60, 1.5));
        const sun = new THREE.DirectionalLight(0xffffff, 1.6);
        sun.position.set(6, -4, 12);
        scene.add(sun);
        ghost = new THREE.Mesh(new THREE.SphereGeometry(1, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff3b30, transparent: true, opacity: 0.35, depthWrite: false }));
        ghost.visible = false;
        scene.add(ghost);
        if (mineStyle) {
            buildMineScene(size);
            target.copy(mineCenter);
            orbitDist = Math.max(mineSize[0], mineSize[1]) * 0.95;
            yaw = 0.85; pitch = -0.62; camGoal = null;
        } else {
        const box = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(size[0], size[1], size[2])), new THREE.LineBasicMaterial({ color: 0x475569 }));
        box.position.set(size[0] / 2, size[1] / 2, size[2] / 2);
        scene.add(box);
        }
        let lastW = 0, lastH = 0;
        const resize = () => {
            const w = canvas.clientWidth || 800, h = canvas.clientHeight || 500;
            if (w === lastW && h === lastH) return;
            lastW = w; lastH = h;
            renderer.setSize(w, h, false);
            camera.aspect = w / h;
            camera.updateProjectionMatrix();
        };
        new ResizeObserver(() => requestAnimationFrame(resize)).observe(canvas);
        resize();
        let down = null;
        canvas.addEventListener('contextmenu', e => { if (orbitMode) e.preventDefault(); });
        canvas.addEventListener('wheel', e => {
            if (!orbitMode) return;
            e.preventDefault();
            camGoal = null;
            const maxDist = Math.max(220, Math.max(mineSize[0], mineSize[1]) * 4);
            orbitDist = Math.max(2.5, Math.min(maxDist, orbitDist * Math.exp(e.deltaY * 0.0012)));
            applyCamera();
        }, { passive: false });
        canvas.addEventListener('pointerdown', e => {
            down = { x: e.clientX, y: e.clientY, button: e.button, shift: e.shiftKey, moved: false };
            canvas.setPointerCapture(e.pointerId);
        });
        canvas.addEventListener('pointermove', e => {
            if (down) {
                const dx = e.clientX - down.x, dy = e.clientY - down.y;
                if (Math.abs(dx) + Math.abs(dy) > 3) down.moved = true;
                if (down.moved) {
                    camGoal = null;
                    if (orbitMode && (down.button === 2 || down.button === 1 || down.shift)) {
                        const f = lookDir();
                        const flat = new THREE.Vector3(f.x, f.y, 0);
                        if (flat.lengthSq() > 1e-6) flat.normalize(); else flat.set(1, 0, 0);
                        const right = new THREE.Vector3(flat.y, -flat.x, 0);
                        const panScale = orbitDist * 0.0016;
                        target.addScaledVector(right, -dx * panScale);
                        target.addScaledVector(flat, dy * panScale);
                    } else {
                        const sens = orbitMode ? 0.006 : 0.005;
                        yaw -= dx * sens;
                        const maxPitch = orbitMode ? 0.35 : 1.5;
                        pitch = Math.max(-1.52, Math.min(maxPitch, pitch - dy * sens));
                    }
                    down.x = e.clientX; down.y = e.clientY;
                }
            }
            hover = { x: e.clientX, y: e.clientY };
        });
        canvas.addEventListener('pointerup', async e => {
            const d = down; down = null;
            if (d && !d.moved && d.button === 0) await digAt(e.clientX, e.clientY);
        });
        let last = performance.now();
        const loop = now => {
            if (!running) return;
            const dt = Math.min(0.1, (now - last) / 1000); last = now;
            const fast = keys.has('ShiftLeft') || keys.has('ShiftRight');
            const f = lookDir(), flat = new THREE.Vector3(f.x, f.y, 0);
            if (flat.lengthSq() > 1e-6) flat.normalize(); else flat.set(1, 0, 0);
            const right = new THREE.Vector3(flat.y, -flat.x, 0);
            if (orbitMode) {
                const moveSpeed = orbitDist * (fast ? 1.5 : 0.65) * dt;
                const moved = keys.has('KeyW') || keys.has('KeyS') || keys.has('KeyA') || keys.has('KeyD') || keys.has('KeyE') || keys.has('KeyQ') ||
                    keys.has('ArrowUp') || keys.has('ArrowDown') || keys.has('ArrowLeft') || keys.has('ArrowRight');
                if (moved) camGoal = null;
                if (keys.has('KeyW') || keys.has('ArrowUp')) target.addScaledVector(flat, moveSpeed);
                if (keys.has('KeyS') || keys.has('ArrowDown')) target.addScaledVector(flat, -moveSpeed);
                if (keys.has('KeyD') || keys.has('ArrowRight')) target.addScaledVector(right, moveSpeed);
                if (keys.has('KeyA') || keys.has('ArrowLeft')) target.addScaledVector(right, -moveSpeed);
                if (keys.has('KeyE')) target.z += moveSpeed * 0.6;
                if (keys.has('KeyQ')) target.z -= moveSpeed * 0.6;
                if (camGoal) {
                    const a = 1 - Math.exp(-7 * dt);
                    target.lerp(camGoal.target, a);
                    orbitDist += (camGoal.dist - orbitDist) * a;
                    yaw += (camGoal.yaw - yaw) * a;
                    pitch += (camGoal.pitch - pitch) * a;
                    if (target.distanceTo(camGoal.target) < 0.05 && Math.abs(orbitDist - camGoal.dist) < 0.05) camGoal = null;
                } else if (followExcavator && excavator && excavator.visible) {
                    const a = 1 - Math.exp(-5 * dt);
                    target.lerp(new THREE.Vector3(pose.x, pose.y, pose.z + 1.5), a);
                }
            } else {
                const speed = (fast ? 10 : 4) * dt;
                if (keys.has('KeyW')) pos.addScaledVector(f, speed);
                if (keys.has('KeyS')) pos.addScaledVector(f, -speed);
                if (keys.has('KeyD')) pos.addScaledVector(right, speed);
                if (keys.has('KeyA')) pos.addScaledVector(right, -speed);
                if (keys.has('KeyE')) pos.z += speed;
                if (keys.has('KeyQ')) pos.z -= speed;
            }
            if (wheel) wheel.rotation.y += dt * wheelSpin;
            updateExcavator(dt);
            updateCart(dt);
            applyCamera();
            updateGhost();
            renderer.render(scene, camera);
            requestAnimationFrame(loop);
        };
        window.__digLoop = () => { if (!running) { running = true; last = performance.now(); requestAnimationFrame(loop); } };
    }
    applyCamera();
    window.__digLoop();
    return true;
}

export function stop() { running = false; keys.clear(); }

// mesh: { positions, indices, colors } or null (an empty chunk)
export function setChunk(idx, mesh) {
    const old = chunks.get(idx);
    if (old) { scene.remove(old); old.geometry.dispose(); old.material.dispose(); chunks.delete(idx); }
    if (!mesh || mesh.indices.length === 0) return;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(mesh.positions, 3));
    g.setAttribute('color', new THREE.Float32BufferAttribute(mesh.colors, 3));
    g.setIndex(mesh.indices);
    g.computeVertexNormals();
    const mat = new THREE.MeshStandardMaterial({ vertexColors: true, flatShading: true, roughness: 0.9, metalness: 0, side: frontSide ? THREE.FrontSide : THREE.DoubleSide });
    if (mineStyle) strataMaterial(mat);
    const m = new THREE.Mesh(g, mat);
    m.castShadow = m.receiveShadow = mineStyle;
    scene.add(m);
    chunks.set(idx, m);
}

// segment lining rings of the boring machine (not pickable: a click goes to the wall behind them)
const rings = new Map();
export function setRing(idx, mesh) {
    const old = rings.get(idx);
    if (old) { scene.remove(old); old.geometry.dispose(); old.material.dispose(); rings.delete(idx); }
    if (!mesh || mesh.indices.length === 0) return;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(mesh.positions, 3));
    g.setAttribute('color', new THREE.Float32BufferAttribute(mesh.colors, 3));
    g.setIndex(mesh.indices);
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ vertexColors: true, flatShading: true, roughness: 0.6, metalness: 0.2, side: THREE.DoubleSide }));
    scene.add(m);
    rings.set(idx, m);
}
export function clearRings() { for (const m of rings.values()) { scene.remove(m); m.geometry.dispose(); m.material.dispose(); } rings.clear(); }
export function ringCount() { return rings.size; }

// ore veins (gold) and water pockets (blue) inside the rock; they sit on the rock's cut wall, so they are pulled toward the camera (polygon offset), and 'x-ray' draws them through the rock
const bodies = new Map();
let xrayOn = false;
export function setBody(id, kind, mesh) {
    const old = bodies.get(id);
    if (old) { scene.remove(old); old.geometry.dispose(); old.material.dispose(); bodies.delete(id); }
    if (!mesh || mesh.indices.length === 0) return;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(mesh.positions, 3));
    g.setIndex(mesh.indices);
    g.computeVertexNormals();
    const mat = new THREE.MeshStandardMaterial({ color: kind === 0 ? 0xd9a520 : kind === 2 ? 0xe5251b : kind === 3 ? 0x2fbf5b : 0x2f7de1, flatShading: true, roughness: kind === 0 ? 0.35 : 0.1, metalness: kind === 0 ? 0.7 : 0, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
    const m = new THREE.Mesh(g, mat);
    m.userData.kind = kind;
    applyXray(m);
    scene.add(m);
    bodies.set(id, m);
}
function applyXray(m) {
    if (m.userData.kind >= 2) return;                       // the flagged roofs are drawn on the ceiling, like the ore at a wall
    m.material.transparent = xrayOn;
    m.material.opacity = xrayOn ? 0.55 : 1;
    m.material.depthTest = !xrayOn;
    m.renderOrder = xrayOn ? 10 : 0;
    m.material.needsUpdate = true;
}
export function setXray(on) { xrayOn = on; for (const m of bodies.values()) applyXray(m); }
export function clearBodies() { for (const m of bodies.values()) { scene.remove(m); m.geometry.dispose(); m.material.dispose(); } bodies.clear(); }
export function bodyCount() { return bodies.size; }

// the water surface of the lake: { positions, indices, colors } or null; not part of the pick targets
let waterMesh = null;
export function setWater(mesh) {
    if (waterMesh) { scene.remove(waterMesh); waterMesh.geometry.dispose(); waterMesh.material.dispose(); waterMesh = null; }
    if (!mesh || mesh.indices.length === 0) return;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(mesh.positions, 3));
    g.setIndex(mesh.indices);
    g.computeVertexNormals();
    const mat = new THREE.MeshStandardMaterial({ color: 0x2a6cb0, transparent: true, opacity: 0.72, roughness: 0.15, metalness: 0.1, side: THREE.DoubleSide, depthWrite: false });
    waterMesh = new THREE.Mesh(g, mat);
    waterMesh.receiveShadow = true;
    scene.add(waterMesh);
}

// the minecart: a path [x, y, z, x, y, z, ...] (or null to remove it), ridden back and forth at `speed` units per second (the same ping-pong as Minecart in C#); the box turns to the heading and sits on the rails
let cart = null, cartPath = null, cartCum = null, cartS = 0, cartDir = 1, cartSpeed = 2;
export function setCart(pts, speed) {
    if (cart) { scene.remove(cart); cart.geometry.dispose(); cart.material.dispose(); cart = null; }
    cartPath = null;
    if (!pts || pts.length < 6) return;
    cartPath = []; cartCum = [0];
    for (let i = 0; i < pts.length; i += 3) {
        const v = new THREE.Vector3(pts[i], pts[i + 1], pts[i + 2]);
        if (cartPath.length) cartCum.push(cartCum[cartCum.length - 1] + v.distanceTo(cartPath[cartPath.length - 1]));
        cartPath.push(v);
    }
    cartS = 0; cartDir = 1; cartSpeed = speed || 2;
    cart = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.32, 0.22), new THREE.MeshStandardMaterial({ color: 0xff9f1a, roughness: 0.5 }));
    scene.add(cart);
}
function updateCart(dt) {
    if (!cart || !cartPath) return;
    const len = cartCum[cartCum.length - 1];
    let d = cartSpeed * dt;
    while (d > 0) {
        const room = cartDir > 0 ? len - cartS : cartS;
        if (d < room) { cartS += cartDir * d; d = 0; } else { cartS = cartDir > 0 ? len : 0; d -= room; cartDir = -cartDir; if (room === 0 && d === 0) break; }
    }
    let k = 0;
    while (k < cartCum.length - 2 && cartCum[k + 1] <= cartS) ++k;
    const a = cartPath[k], b = cartPath[k + 1], seg = cartCum[k + 1] - cartCum[k];
    const t = seg > 0 ? (cartS - cartCum[k]) / seg : 0;
    cart.position.lerpVectors(a, b, t);
    cart.position.z += 0.16;
    const h = b.clone().sub(a).multiplyScalar(cartDir);
    cart.rotation.z = Math.atan2(h.y, h.x);
}
export function cartInfo() { return cart ? { s: cartS, dir: cartDir, x: cart.position.x, y: cart.position.y, z: cart.position.z } : null; }

// a file for the user: the bytes arrive as a base64 string-free byte array from .NET
export function downloadBytes(filename, mime, bytes) {
    const blob = new Blob([bytes], { type: mime || 'application/octet-stream' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
}

export function setBrush(radius) { brushRadius = radius; }
export function clear() { for (const m of chunks.values()) { scene.remove(m); m.geometry.dispose(); m.material.dispose(); } chunks.clear(); }

function pick(cx, cy) {
    const r = canvasEl.getBoundingClientRect();
    const ndc = new THREE.Vector2(((cx - r.left) / r.width) * 2 - 1, -((cy - r.top) / r.height) * 2 + 1);
    camera.updateMatrixWorld();
    raycaster.setFromCamera(ndc, camera);
    const hits = raycaster.intersectObjects([...chunks.values()], false);
    return hits.length ? hits[0] : null;
}

function updateGhost() {
    if (!hover) { ghost.visible = false; return; }
    const h = pick(hover.x, hover.y);
    if (!h) { ghost.visible = false; return; }
    ghost.visible = true;
    ghost.scale.setScalar(brushRadius);
    ghost.position.copy(h.point).addScaledVector(raycaster.ray.direction, brushRadius * 0.5);
}

// one dig at a time: a click while the machine is still driving or cutting is ignored (it used to queue up and send the machine back and forth)
let digBusy = false;
async function digAt(cx, cy) {
    if (digBusy) return;
    const h = pick(cx, cy);
    if (!h) return;
    const d = raycaster.ray.direction.clone();
    // the brush centre sits slightly inside the surface, along the ray
    const p = h.point.clone().addScaledVector(d, brushRadius * 0.5);
    digBusy = true;
    try { await dotnet.invokeMethodAsync('OnDig', p.x, p.y, p.z, d.x, d.y, d.z); }
    finally { digBusy = false; }
}

// for the browser check: the camera, and a pointer click at a canvas position given as fractions
export function setCamera(x, y, z, yawRad, pitchRad) {
    camGoal = null;
    pos.set(x, y, z); yaw = yawRad; pitch = pitchRad;
    if (orbitMode) target.copy(pos).addScaledVector(lookDir(), orbitDist);
    applyCamera();
}
export function setFollowExcavator(on) { followExcavator = !!on; }
export function focusExcavator() {
    if (!orbitMode) return;
    if (excavator && excavator.visible) {
        camGoal = { target: new THREE.Vector3(pose.x, pose.y, pose.z + 1.5), dist: Math.max(10, Math.min(orbitDist, 20)), yaw, pitch: Math.min(-0.35, Math.max(-1.1, pitch)) };
    } else {
        setCameraPreset('overview');
    }
}
export function setCameraPreset(preset) {
    if (!orbitMode) return;
    const d = Math.max(mineSize[0], mineSize[1]) * 0.95;
    if (preset === 'overview') camGoal = { target: mineCenter.clone(), dist: d, yaw: 0.85, pitch: -0.62 };
    else if (preset === 'top') camGoal = { target: mineCenter.clone(), dist: d * 1.1, yaw: Math.PI / 2, pitch: -1.48 };
    else if (preset === 'side') camGoal = { target: mineCenter.clone(), dist: d * 0.85, yaw: 0.15, pitch: -0.28 };
    else if (preset === 'excavator') focusExcavator();
}
export function pickInfo(fx, fy) {
    const r = canvasEl.getBoundingClientRect();
    camera.updateMatrixWorld();
    const h = pick(r.left + fx * r.width, r.top + fy * r.height);
    return h ? [h.point.x, h.point.y, h.point.z] : null;
}
export function screenPoint(fx, fy) { const r = canvasEl.getBoundingClientRect(); return [r.left + fx * r.width, r.top + fy * r.height]; }
export function chunkCount() { return chunks.size; }

// ---- open pit look (Lignite mine tab): strata by height in the fragment shader, sun with shadows, apron, fog, a bucket-wheel excavator ----
const strataUniforms = { uTop: { value: 10.0 }, uTerrain: { value: 0.0 } };
let apron = null;

function strataMaterial(mat) {
    mat.onBeforeCompile = shader => {
        shader.uniforms.uTop = strataUniforms.uTop;
        shader.uniforms.uTerrain = strataUniforms.uTerrain;
        shader.vertexShader = shader.vertexShader
            .replace('#include <common>', '#include <common>\nvarying vec3 vWp;\nvarying float vWz;')
            .replace('#include <begin_vertex>', '#include <begin_vertex>\nvWp = (modelMatrix * vec4(transformed, 1.0)).xyz;\nvWz = normal.z;');
        shader.fragmentShader = shader.fragmentShader
            .replace('#include <common>', `#include <common>
uniform float uTop;
uniform float uTerrain;
varying vec3 vWp;
varying float vWz;
vec3 strata(float z, vec2 xy) {
    z -= 0.01;
    vec3 c;
    if (uTerrain > 0.5) {
        if (z < 2.0) c = vec3(0.07, 0.065, 0.06);
        else {
            float u = clamp((z - 2.0) / max(1.0, uTop - 2.0), 0.0, 1.0);
            if (u >= 0.72 && vWz >= 0.90) c = mix(vec3(0.32, 0.38, 0.20), vec3(0.24, 0.31, 0.16), clamp((u - 0.72) * 3.5, 0.0, 1.0));
            else if (u >= 0.58) c = vec3(0.84, 0.76, 0.56);   // upper loess / sand benches
            else if (u >= 0.42) c = vec3(0.76, 0.67, 0.46);   // sand
            else if (u >= 0.26) c = vec3(0.56, 0.52, 0.46);   // grey clay
            else if (u >= 0.14) c = vec3(0.40, 0.31, 0.24);   // brown clay
            else c = vec3(0.11, 0.095, 0.085);                // exposed lignite seam floor
        }
    } else {
        if (z >= 9.7) c = vec3(0.30, 0.34, 0.18);
        else if (z >= 8.0) c = vec3(0.74, 0.63, 0.40);
        else if (z >= 6.0) c = vec3(0.86, 0.80, 0.58);
        else if (z >= 4.0) c = vec3(0.50, 0.55, 0.60);
        else if (z >= 2.0) c = vec3(0.42, 0.32, 0.24);
        else c = vec3(0.07, 0.065, 0.06);
    }
    float n = fract(sin(dot(floor(xy * 1.5), vec2(12.9898, 78.233))) * 43758.5453);
    return c * (0.92 + 0.16 * n);
}`)
            .replace('#include <color_fragment>', 'diffuseColor.rgb = strata(vWp.z, vWp.xy);');
    };
}

export function setMineBounds(sx, sy, topZ, isTerrain) {
    mineSize = [sx, sy, topZ];
    mineCenter.set(sx / 2, sy / 2, topZ * 0.5);
    strataUniforms.uTop.value = topZ;
    strataUniforms.uTerrain.value = isTerrain ? 1.0 : 0.0;
    // master keeps the apron for terrain mines and sets its height in setApronZ
    const maxDim = Math.max(sx, sy);
    if (camera) { camera.far = Math.max(1200, maxDim * 12); camera.updateProjectionMatrix(); }
    if (scene && scene.fog) { scene.fog.near = Math.max(70, maxDim * 2.2); scene.fog.far = Math.max(190, maxDim * 6.0); }
    const sun = scene ? scene.children.find(o => o.isDirectionalLight) : null;
    if (sun) {
        const cx = sx / 2, cy = sy / 2, r = Math.max(34, maxDim * 0.72);
        sun.position.set(cx - maxDim * 0.65, cy - maxDim * 0.85, Math.max(24, maxDim * 0.8));
        sun.target.position.set(cx, cy, topZ * 0.4);
        const cam = sun.shadow.camera;
        cam.left = -r; cam.right = r; cam.top = r; cam.bottom = -r; cam.far = Math.max(120, maxDim * 3.5);
        cam.updateProjectionMatrix();
    }
}
let apronMesh = null;
// the ground around the field starts at the height of the field's border (a terrain mine has no flat top)
export function setApronZ(z) { if (apronMesh) apronMesh.position.z = z; }
// the real-terrain option is offered only when the page runs on this computer
export function isLocalHost() { const h = location.hostname; return h === 'localhost' || h === '127.0.0.1' || h === '[::1]' || h === '::1'; }

function buildMineScene(size) {
    scene.background = new THREE.Color(0xbfd3e6);
    scene.fog = new THREE.Fog(0xbfd3e6, 70, 190);
    const cx = size[0] / 2, cy = size[1] / 2;
    // the apron is the ground around the field: a plane with the field cut out (a full plane would cover the pit)
    const shape = new THREE.Shape([new THREE.Vector2(-200, -200), new THREE.Vector2(200, -200), new THREE.Vector2(200, 200), new THREE.Vector2(-200, 200)]);
    shape.holes.push(new THREE.Path([new THREE.Vector2(-cx, -cy), new THREE.Vector2(-cx, cy), new THREE.Vector2(cx, cy), new THREE.Vector2(cx, -cy)]));
    apron = new THREE.Mesh(new THREE.ShapeGeometry(shape), new THREE.MeshStandardMaterial({ color: 0x77805a, roughness: 1, side: THREE.DoubleSide }));
    apron.position.set(cx, cy, size[2]);
    apron.receiveShadow = true;
    scene.add(apron);
    apronMesh = apron;
    const sun = scene.children.find(o => o.isDirectionalLight);
    sun.position.set(cx - 22, cy - 28, 24);
    sun.target.position.set(cx, cy, size[2] / 2);
    scene.add(sun.target);
    sun.intensity = 2.3;
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    const cam = sun.shadow.camera;
    cam.left = -34; cam.right = 34; cam.top = 34; cam.bottom = -34; cam.near = 1; cam.far = 120;
    cam.updateProjectionMatrix();
    sun.shadow.bias = -0.0008;
    scene.children.filter(o => o.isHemisphereLight).forEach(h => { h.intensity = 0.65; });
}

// A bucket-wheel excavator drawn in metres from its spec { length, width, height, wheel, reach, buckets } (Bagger 288/289/293: 220-225 m long, 45-46 m undercarriage, 96 m high,
// wheel 21.6 m, 18 buckets, 12 crawler tracks in 3 rows, tilted/skewed wheel with Austragsschurre + Radband, A-frame pylon, counterweight boom, and Verladebrücke + Beladegerät).
let excKey = '', excSpec = null;
function buildExcavator(EXC) {
    excSpec = EXC;
    spoilLumps = [];
    const reach = EXC.reach;
    const yellow = new THREE.MeshStandardMaterial({ color: 0xf0a800, roughness: 0.6 });
    const dark = new THREE.MeshStandardMaterial({ color: 0x33363b, roughness: 0.8 });
    const steel = new THREE.MeshStandardMaterial({ color: 0x8a8f98, roughness: 0.5, metalness: 0.4 });
    const beltMat = new THREE.MeshStandardMaterial({ color: 0x1e2024, roughness: 0.95 });
    const lumpMat = new THREE.MeshStandardMaterial({ color: 0x8b6f47, roughness: 0.9 });
    const g = new THREE.Group();
    const box = (parent, sx, sy, sz, mat, x, y, z) => {
        const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat);
        m.position.set(x, y, z); m.castShadow = true; m.receiveShadow = true; parent.add(m); return m;
    };
    const rod = (parent, a, b, w, mat) => {
        const d = b.clone().sub(a), len = d.length();
        const m = new THREE.Mesh(new THREE.BoxGeometry(len, w, w), mat);
        m.position.copy(a).add(b).multiplyScalar(0.5);
        m.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), d.normalize());
        m.castShadow = true; parent.add(m); return m;
    };
    const V = (x, y, z) => new THREE.Vector3(x, y, z);

    // 1. Undercarriage (12 crawler tracks in 3 rows + portal + slewing ring Drehkranz): stays planted during slewing cuts
    undercarriage = new THREE.Group();
    const track = Math.min(3.8, EXC.width / 12);
    for (const x of [-14, 0, 14]) {
        for (let k = 0; k < 4; ++k) box(undercarriage, 18, track, 4.5, dark, x, -EXC.width / 2 + track / 2 + k * (EXC.width - track) / 3, 2.25);
        box(undercarriage, 10, EXC.width - 2, 2.5, steel, x, 0, 5.5);
    }
    const ringCollar = new THREE.Mesh(new THREE.CylinderGeometry(13, 14, 3.5, 24), steel);
    ringCollar.rotation.x = Math.PI / 2; ringCollar.position.set(0, 0, 7.5); ringCollar.castShadow = true;
    undercarriage.add(ringCollar);
    g.add(undercarriage);

    // 2. Superstructure (Oberwagen): slews on the Drehkranz
    superstructure = new THREE.Group();
    box(superstructure, 42, 26, 13, yellow, -2, 0, 14);
    box(superstructure, 14, 10, 8, yellow, 10, 5.5, 24.5);                   // forward operator cabin (side-mounted like 288)
    box(superstructure, 24, 16, 12, dark, -28, 0, 19);                        // machinery house
    // A-frame twin-leg pylon (96 m high)
    const topL = V(-6, 4.5, EXC.height), topR = V(-6, -4.5, EXC.height);
    rod(superstructure, V(-10, 9, 20), topL, 3.2, steel);
    rod(superstructure, V(-10, -9, 20), topR, 3.2, steel);
    rod(superstructure, topL, topR, 3.0, steel);
    // Counterweight boom & counterweight
    box(superstructure, 28, 16, 13, dark, -56, 0, 31);
    rod(superstructure, V(-12, 5, 32), V(-56, 5, 33), 2.4, yellow);
    rod(superstructure, V(-12, -5, 32), V(-56, -5, 33), 2.4, yellow);
    rod(superstructure, topL, V(-56, 5, 36), 0.7, steel);
    rod(superstructure, topR, V(-56, -5, 36), 0.7, steel);

    // 3. Wheel boom (Schaufelradausleger) with Radband conveyor & tilted/skewed Schaufelrad + Austragsschurre
    const hubZ = EXC.wheel / 2 + 1;
    const root = V(4, 0, 30), hub = V(reach, 0, hubZ);
    wheelBoomGroup = new THREE.Group();
    wheelBoomGroup.position.copy(root);
    const relHub = hub.clone().sub(root);
    rod(wheelBoomGroup, V(0, 2.8, 0), relHub.clone().add(V(0, 2.8, 0)), 2.2, yellow);
    rod(wheelBoomGroup, V(0, -2.8, 0), relHub.clone().add(V(0, -2.8, 0)), 2.2, yellow);
    rod(wheelBoomGroup, V(0, 0, 3.2), relHub.clone().add(V(0, 0, 3.2)), 1.4, yellow);
    rod(wheelBoomGroup, V(0, 0, -0.5), relHub.clone().add(V(0, 0, -0.5)), 3.2, beltMat); // Radband conveyor belt
    // Animated spoil lumps on the Radband
    for (let i = 0; i < 6; ++i) {
        const lump = new THREE.Mesh(new THREE.BoxGeometry(2.2, 2.2, 1.4), lumpMat);
        lump.visible = false;
        lump.userData.phase = i / 6;
        lump.userData.relHub = relHub;
        wheelBoomGroup.add(lump);
        spoilLumps.push(lump);
    }
    // Tilted & skewed wheel mount (Freischnittwinkel + Verkippung)
    const wheelMount = new THREE.Group();
    wheelMount.position.copy(relHub);
    wheelMount.rotation.z = 0.08;
    wheelMount.rotation.x = 0.09;
    wheel = new THREE.Group();
    const R = EXC.wheel / 2;
    const ring = new THREE.Mesh(new THREE.TorusGeometry(R - 0.6, 0.7, 8, 36), steel);
    ring.rotation.x = Math.PI / 2; ring.castShadow = true; wheel.add(ring);
    for (let i = 0; i < EXC.buckets; ++i) {
        const a = (i / EXC.buckets) * Math.PI * 2;
        const b = new THREE.Mesh(new THREE.BoxGeometry(2.4, 3.4, 2.6), yellow);
        b.position.set(Math.cos(a) * R, 0, Math.sin(a) * R);
        b.rotation.y = -a; b.castShadow = true; wheel.add(b);
    }
    wheel.add(new THREE.Mesh(new THREE.BoxGeometry(3.5, 5.5, 3.5), steel));
    wheelMount.add(wheel);
    // Schaufelradaustragsschurre (45 deg chute transferring material onto the Radband)
    const chute = new THREE.Mesh(new THREE.BoxGeometry(5, 3.6, 6), steel);
    chute.position.set(-3.5, -2.5, -1.5); chute.rotation.y = 0.75; chute.castShadow = true;
    wheelMount.add(chute);
    wheelBoomGroup.add(wheelMount);
    superstructure.add(wheelBoomGroup);

    // Twin hoist cables from A-frame pylon top to wheel boom tip
    hoistCableL = new THREE.Mesh(new THREE.BoxGeometry(1, 0.6, 0.6), steel);
    hoistCableR = new THREE.Mesh(new THREE.BoxGeometry(1, 0.6, 0.6), steel);
    superstructure.add(hoistCableL);
    superstructure.add(hoistCableR);

    // 4. Verladebrücke + Beladegerät (Trichterwagen on crawlers) at the rear
    dischargeBoomGroup = new THREE.Group();
    dischargeBoomGroup.position.set(-14, 0, 22);
    const bridgeLen = Math.max(45, EXC.length * 0.36);
    const bridgeEnd = V(-bridgeLen, 0, -8);
    rod(dischargeBoomGroup, V(0, 1.5, 0), bridgeEnd.clone().add(V(0, 1.5, 0)), 1.6, yellow);
    rod(dischargeBoomGroup, V(0, -1.5, 0), bridgeEnd.clone().add(V(0, -1.5, 0)), 1.6, yellow);
    rod(dischargeBoomGroup, V(0, 0, 0.6), bridgeEnd.clone().add(V(0, 0, 0.6)), 2.4, beltMat);
    // Beladegerät / Trichterwagen (crawler-mounted hopper unit at the end of the bridge)
    const tr = new THREE.Group();
    tr.position.set(-bridgeLen, 0, -22);
    box(tr, 14, 3.2, 3.2, dark, 0, 6.5, 1.6);
    box(tr, 14, 3.2, 3.2, dark, 0, -6.5, 1.6);
    box(tr, 10, 14, 3, steel, 0, 0, 4.5);
    box(tr, 8, 8, 9, yellow, 0, 0, 11);
    dischargeBoomGroup.add(tr);
    superstructure.add(dischargeBoomGroup);

    g.add(superstructure);
    return g;
}

function updateHoistCable() {
    if (!hoistCableL || !hoistCableR || !excSpec || !wheelBoomGroup) return;
    const setCable = (mesh, topY, tipY) => {
        const top = new THREE.Vector3(-6, topY, excSpec.height);
        const root = new THREE.Vector3(4, 0, 30);
        const relHub = new THREE.Vector3(excSpec.reach - 4, tipY, excSpec.wheel / 2 + 1 - 30 + 2);
        relHub.applyAxisAngle(new THREE.Vector3(0, 1, 0), pose.boomPitch);
        const tip = root.add(relHub);
        const d = tip.clone().sub(top), len = d.length();
        mesh.scale.set(len, 1, 1);
        mesh.position.copy(top).add(tip).multiplyScalar(0.5);
        mesh.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), d.normalize());
    };
    setCable(hoistCableL, 4.5, 2.8);
    setCable(hoistCableR, -4.5, -2.8);
}

// The machine: undercarriage heading `yaw`, superstructure slewing angle `slewYaw`, boom hoist `boomPitch`, discharge boom `dischargeYaw`.
const pose = { x: 0, y: 0, z: 0, yaw: 0, slewYaw: 0, boomPitch: 0, dischargeYaw: 0, scale: 1 };
let driveGoal = null, driveDone = null, slewGoal = null, slewDone = null, slewDir = 1;
function placeExcavator(metres, spec) {
    if (!scene) return;
    const key = JSON.stringify(spec);
    if (!excavator || excKey !== key) {
        const wasVisible = excavator ? excavator.visible : false;
        if (excavator) { scene.remove(excavator); excavator.traverse(o => { if (o.geometry) o.geometry.dispose(); }); }
        excavator = buildExcavator(spec);
        excavator.visible = wasVisible;
        scene.add(excavator);
        excKey = key;
    }
    pose.scale = 1 / metres;
    applyExcavator();
}
function applyExcavator() {
    if (!excavator) return;
    excavator.position.set(pose.x, pose.y, pose.z);
    excavator.rotation.z = pose.yaw;
    if (superstructure) superstructure.rotation.z = pose.slewYaw;
    if (wheelBoomGroup) wheelBoomGroup.rotation.y = pose.boomPitch;
    if (dischargeBoomGroup) dischargeBoomGroup.rotation.z = pose.dischargeYaw;
    updateHoistCable();
    excavator.scale.setScalar(pose.scale);
}
// the ground under (x, y): the highest drawn surface, so the machine follows the floor it drives on
function groundZ(x, y, fallback) {
    const rc = new THREE.Raycaster(new THREE.Vector3(x, y, Math.max(100, (mineSize[2] || 40) + 20)), new THREE.Vector3(0, 0, -1));
    const hits = rc.intersectObjects([...chunks.values()], false);
    return hits.length ? hits[0].point.z : fallback;
}
function turnsToYaw(turns) { return turns * Math.PI * 2; }
function wrapAngle(a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

export function showExcavator(x, y, z, turns, metres, spec) {
    driveGoal = null; slewGoal = null;
    if (driveDone) { driveDone(); driveDone = null; }
    if (slewDone) { slewDone(); slewDone = null; }
    pose.x = x; pose.y = y; pose.z = z;
    pose.yaw = turnsToYaw(turns); pose.slewYaw = 0; pose.boomPitch = 0; pose.dischargeYaw = 0;
    wheelSpin = 0.9;
    placeExcavator(metres, spec);
    excavator.visible = true;
}
export function driveExcavator(x, y, z, turns, metres, spec) {
    if (!excavator) { showExcavator(x, y, z, turns, metres, spec); return Promise.resolve(); }
    if (driveDone) { driveDone(); driveDone = null; }
    if (slewDone) { slewDone(); slewDone = null; }
    slewGoal = null;
    placeExcavator(metres, spec);
    excavator.visible = true;
    driveGoal = { x, y, z, workYaw: turnsToYaw(turns) };
    return new Promise(resolve => { driveDone = resolve; });
}
// Real BWE Schwenkbetrieb: crawlers stay stationary while the superstructure slews across the face arc and the boom pitches (Hochschnitt/Tiefschnitt)
export function slewCut(sweepHalfRad, cutHeightMetres, benchHeightMetres) {
    if (!excavator || !excSpec) return Promise.resolve();
    if (slewDone) { slewDone(); slewDone = null; }
    const baseSlew = pose.slewYaw;
    const half = Math.max(0.18, Math.min(1.1, sweepHalfRad || 0.45));
    // Hochschnitt: boom pitches up to sweep the bench height; Tiefschnitt if cutHeight is very low
    const maxLift = Math.min(0.32, Math.max(0.08, (cutHeightMetres || 20) / Math.max(40, excSpec.reach) * 0.65));
    const startAngle = baseSlew - slewDir * half;
    const endAngle = baseSlew + slewDir * half;
    slewDir = -slewDir;
    slewGoal = { baseSlew, startAngle, endAngle, maxLift, t: 0, duration: 1.05 };
    wheelSpin = 2.8;
    return new Promise(resolve => { slewDone = resolve; });
}

const DRIVE_SPEED = 5.5, TURN_SPEED = 1.6, SLEW_SPEED = 2.0;
function updateExcavator(dt) {
    if (!excavator) return;
    if (driveGoal) {
        const g = driveGoal;
        const dx = g.x - pose.x, dy = g.y - pose.y, dist = Math.hypot(dx, dy);
        const turnCrawler = targetYaw => {
            const d = wrapAngle(targetYaw - pose.yaw), step = TURN_SPEED * dt;
            if (Math.abs(d) <= step) { pose.yaw = targetYaw; return true; }
            pose.yaw += Math.sign(d) * step;
            return false;
        };
        const targetSlew = wrapAngle(g.workYaw - pose.yaw);
        const ds = wrapAngle(targetSlew - pose.slewYaw), slewStep = SLEW_SPEED * dt;
        if (Math.abs(ds) <= slewStep) pose.slewYaw = targetSlew;
        else pose.slewYaw = wrapAngle(pose.slewYaw + Math.sign(ds) * slewStep);
        pose.boomPitch += (0 - pose.boomPitch) * Math.min(1, 6 * dt);
        pose.dischargeYaw += (0 - pose.dischargeYaw) * Math.min(1, 4 * dt);

        if (dist > 1e-3) {
            const travel = Math.atan2(dy, dx);
            const forward = Math.abs(wrapAngle(travel - pose.yaw)) <= Math.PI / 2;
            const aim = forward ? travel : travel + Math.PI;
            if (Math.abs(wrapAngle(aim - pose.yaw)) > 0.08) turnCrawler(aim);
            else {
                const step = Math.min(dist, Math.max(DRIVE_SPEED, dist / 1.5) * dt);
                pose.x += dx / dist * step; pose.y += dy / dist * step;
            }
            pose.z = groundZ(pose.x, pose.y, g.z);
            applyExcavator();
        } else if (Math.abs(wrapAngle(targetSlew - pose.slewYaw)) <= 0.02) {
            pose.x = g.x; pose.y = g.y;
            pose.slewYaw = wrapAngle(g.workYaw - pose.yaw);
            pose.z = groundZ(g.x, g.y, g.z);
            applyExcavator();
            driveGoal = null;
            const r = driveDone; driveDone = null; if (r) r();
        } else {
            pose.z = groundZ(pose.x, pose.y, g.z);
            applyExcavator();
        }
        return;
    }
    if (slewGoal) {
        const s = slewGoal;
        s.t = Math.min(1, s.t + dt / s.duration);
        // Two-terrace Schwenkbetrieb: sweep across the face on lower slice, hoist boom (Hochschnitt), sweep back across upper slice
        const terrace = s.t < 0.5 ? 0 : 1;
        const lt = terrace === 0 ? s.t * 2 : (s.t - 0.5) * 2;
        const u = lt * lt * (3 - 2 * lt);
        const curSlew = terrace === 0 ? (s.startAngle + (s.endAngle - s.startAngle) * u) : (s.endAngle + (s.startAngle - s.endAngle) * u);
        const delta = curSlew - s.baseSlew;
        pose.slewYaw = curSlew;
        pose.dischargeYaw = -delta * 0.85; // Verladebrücke + Beladegerät stay aligned toward bench conveyor
        pose.boomPitch = -s.maxLift * (terrace === 0 ? 0.25 : 0.95); // Hochschnitt terrace step
        for (const lump of spoilLumps) {
            lump.visible = true;
            const p = (lump.userData.phase + s.t * 3.0) % 1.0;
            const rh = lump.userData.relHub;
            lump.position.set(rh.x * (1 - p), 0, rh.z * (1 - p) + 0.5);
        }
        applyExcavator();
        if (s.t >= 1) {
            pose.slewYaw = s.baseSlew;
            pose.dischargeYaw = 0;
            pose.boomPitch = 0;
            wheelSpin = 0.9;
            for (const lump of spoilLumps) lump.visible = false;
            applyExcavator();
            slewGoal = null;
            const r = slewDone; slewDone = null; if (r) r();
        }
    }
}
export function excavatorPose() { return excavator ? { x: pose.x, y: pose.y, z: pose.z, yaw: wrapAngle(pose.yaw + pose.slewYaw), crawlerYaw: pose.yaw, slewYaw: pose.slewYaw, moving: !!(driveGoal || slewGoal) } : null; }

// the conveyor: a belt through the points [x, y, z, x, y, z, ...] on posts to the ground, the last segment is the boom of the spreader; an empty list removes it
let conveyor = null;
export function showConveyor(pts) {
    if (!scene) return;
    if (conveyor) { scene.remove(conveyor); conveyor.traverse(o => { if (o.geometry) o.geometry.dispose(); }); conveyor = null; }
    if (!pts || pts.length < 6) return;
    const belt = new THREE.MeshStandardMaterial({ color: 0x2b2d31, roughness: 0.9 });
    const frame = new THREE.MeshStandardMaterial({ color: 0xc9a227, roughness: 0.6 });
    const g = new THREE.Group();
    const n = pts.length / 3;
    const seg = (a, b, mat, w, hgt) => {
        const len = a.distanceTo(b);
        if (len < 1e-6) return;
        const m = new THREE.Mesh(new THREE.BoxGeometry(len, w, hgt), mat);
        m.position.copy(a).add(b).multiplyScalar(0.5);
        m.rotation.z = Math.atan2(b.y - a.y, b.x - a.x);
        m.rotation.y = -Math.asin(Math.max(-1, Math.min(1, (b.z - a.z) / len)));
        m.rotation.order = 'ZYX';
        m.castShadow = true; m.receiveShadow = true;
        g.add(m);
    };
    for (let i = 0; i + 1 < n; ++i) {
        const a = new THREE.Vector3(pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]);
        const b = new THREE.Vector3(pts[3 * i + 3], pts[3 * i + 4], pts[3 * i + 5]);
        const boom = i + 2 == n;
        seg(a, b, boom ? frame : belt, boom ? 0.5 : 0.8, boom ? 0.35 : 0.2);
        const len = a.distanceTo(b), k = Math.max(1, Math.floor(len / 6));
        if (!boom) for (let j = 0; j <= k; ++j) {                    // posts down to the ground below the belt
            const p = a.clone().lerp(b, j / k);
            const h = Math.max(0.5, p.z - 9.5);
            const post = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.3, h), frame);
            post.position.set(p.x, p.y, p.z - h / 2); post.castShadow = true; g.add(post);
        }
    }
    const t = new THREE.Vector3(pts[3 * n - 3], pts[3 * n - 2], pts[3 * n - 1]);
    const tower = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.9, 3), frame);
    tower.position.set(pts[3 * n - 9], pts[3 * n - 8], pts[3 * n - 7] - 1.5);
    tower.castShadow = true; g.add(tower);
    scene.add(g);
    conveyor = g;
}

// the marked path: the planned route as a yellow line and the marked points as red spheres, drawn over the ground (not pickable); flat [x, y, z, ...] lists, empty to remove
let pathGroup = null;
export function setPath(route, marks) {
    if (!scene) return;
    if (pathGroup) { scene.remove(pathGroup); pathGroup.traverse(o => { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); }); pathGroup = null; }
    if ((!route || route.length === 0) && (!marks || marks.length === 0)) return;
    pathGroup = new THREE.Group();
    if (route && route.length >= 6) {
        const pts = [];
        for (let i = 0; i < route.length; i += 3) pts.push(new THREE.Vector3(route[i], route[i + 1], route[i + 2] + 0.08));
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0xffe000, depthTest: false }));
        line.renderOrder = 20;
        pathGroup.add(line);
    }
    for (let i = 0; marks && i < marks.length; i += 3) {
        const m = new THREE.Mesh(new THREE.SphereGeometry(0.22, 12, 8), new THREE.MeshBasicMaterial({ color: i === 0 ? 0x2fbf5b : 0xe5251b, depthTest: false }));
        m.position.set(marks[i], marks[i + 1], marks[i + 2] + 0.1);
        m.renderOrder = 21;
        pathGroup.add(m);
    }
    scene.add(pathGroup);
}
export function pathInfo() { return pathGroup ? pathGroup.children.length : 0; }

export function setExcavatorVisible(v) { if (excavator) excavator.visible = v; }

// labels next to a section: [{ x, y, z, text, color: '#rrggbb' }]; an empty list removes them
let labelGroup = null;
export function setLabels(labels) {
    if (!scene) return;
    if (labelGroup) { scene.remove(labelGroup); labelGroup.children.forEach(o => { o.material.map.dispose(); o.material.dispose(); }); labelGroup = null; }
    if (!labels || labels.length === 0) return;
    labelGroup = new THREE.Group();
    for (const l of labels) {
        const c = document.createElement('canvas');
        c.width = 512; c.height = 96;
        const g = c.getContext('2d');
        g.font = 'bold 38px sans-serif';
        g.fillStyle = 'rgba(255,255,255,0.88)';
        g.fillRect(0, 0, 512, 96);
        g.fillStyle = l.color;
        g.fillRect(0, 0, 18, 96);
        g.fillStyle = '#1e293b';
        g.textBaseline = 'middle';
        g.fillText(l.text, 30, 48);
        const t = new THREE.CanvasTexture(c);
        t.colorSpace = THREE.SRGBColorSpace;
        const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: t, depthTest: false, transparent: true }));
        sp.scale.set(7, 1.3, 1);
        sp.position.set(l.x, l.y, l.z);
        sp.renderOrder = 10;
        labelGroup.add(sp);
    }
    scene.add(labelGroup);
}
