// Render and input layer of the tunnel digger demo (Pages/DigGame.razor, Demos/DigGame.cs). All geometry, digging and checks are computed in C#;
// this file draws the chunk meshes with three.js, moves the camera (z is up, as in the library), and picks the point under the pointer.
// Controls: drag = look, W A S D = move, Q / E = down / up, Shift = fast, click (without dragging) = dig at the pointer.
import * as THREE from 'three';

let renderer, scene, camera, canvasEl, dotnet, ghost;
const chunks = new Map();
const keys = new Set();
let yaw = 0.6, pitch = -0.5, brushRadius = 0.5, running = false, hover = null;
const raycaster = new THREE.Raycaster();
const pos = new THREE.Vector3(-6, -6, 12);

function lookDir() {
    return new THREE.Vector3(Math.cos(pitch) * Math.cos(yaw), Math.cos(pitch) * Math.sin(yaw), Math.sin(pitch));
}

function applyCamera() {
    camera.position.copy(pos);
    camera.lookAt(pos.clone().add(lookDir()));
}

window.addEventListener('keydown', e => { if (running) keys.add(e.code); });
window.addEventListener('keyup', e => keys.delete(e.code));
let frontSide = false;

// a tab (Tunnel digger, Lignite mine) calls init with its own canvas; a canvas of an earlier tab is released first
export function init(canvas, ref, size, front = false) {
    dotnet = ref;
    frontSide = front;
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
        scene = new THREE.Scene();
        scene.background = new THREE.Color(0xcfd8e3);
        camera = new THREE.PerspectiveCamera(60, 1, 0.05, 500);
        camera.up.set(0, 0, 1);
        scene.add(new THREE.HemisphereLight(0xffffff, 0x706a60, 1.5));
        const sun = new THREE.DirectionalLight(0xffffff, 1.6);
        sun.position.set(6, -4, 12);
        scene.add(sun);
        ghost = new THREE.Mesh(new THREE.SphereGeometry(1, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff3b30, transparent: true, opacity: 0.35, depthWrite: false }));
        ghost.visible = false;
        scene.add(ghost);
        const box = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(size[0], size[1], size[2])), new THREE.LineBasicMaterial({ color: 0x475569 }));
        box.position.set(size[0] / 2, size[1] / 2, size[2] / 2);
        scene.add(box);
        const resize = () => {
            const w = canvas.clientWidth || 800, h = canvas.clientHeight || 500;
            renderer.setSize(w, h, false);
            camera.aspect = w / h;
            camera.updateProjectionMatrix();
        };
        new ResizeObserver(() => requestAnimationFrame(resize)).observe(canvas);
        resize();
        let down = null;
        canvas.addEventListener('pointerdown', e => { down = { x: e.clientX, y: e.clientY, moved: false }; canvas.setPointerCapture(e.pointerId); });
        canvas.addEventListener('pointermove', e => {
            if (down) {
                const dx = e.clientX - down.x, dy = e.clientY - down.y;
                if (Math.abs(dx) + Math.abs(dy) > 3) down.moved = true;
                if (down.moved) { yaw -= dx * 0.005; pitch = Math.max(-1.5, Math.min(1.5, pitch - dy * 0.005)); down.x = e.clientX; down.y = e.clientY; }
            }
            hover = { x: e.clientX, y: e.clientY };
        });
        canvas.addEventListener('pointerup', async e => {
            const d = down; down = null;
            if (d && !d.moved) await digAt(e.clientX, e.clientY);
        });
        let last = performance.now();
        const loop = now => {
            if (!running) return;
            const dt = Math.min(0.1, (now - last) / 1000); last = now;
            const speed = (keys.has('ShiftLeft') ? 10 : 4) * dt;
            const f = lookDir(), flat = new THREE.Vector3(f.x, f.y, 0).normalize(), right = new THREE.Vector3(flat.y, -flat.x, 0);
            if (keys.has('KeyW')) pos.addScaledVector(f, speed);
            if (keys.has('KeyS')) pos.addScaledVector(f, -speed);
            if (keys.has('KeyD')) pos.addScaledVector(right, speed);
            if (keys.has('KeyA')) pos.addScaledVector(right, -speed);
            if (keys.has('KeyE')) pos.z += speed;
            if (keys.has('KeyQ')) pos.z -= speed;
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
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ vertexColors: true, flatShading: true, roughness: 0.9, metalness: 0, side: frontSide ? THREE.FrontSide : THREE.DoubleSide }));
    scene.add(m);
    chunks.set(idx, m);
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

async function digAt(cx, cy) {
    const h = pick(cx, cy);
    if (!h) return;
    const d = raycaster.ray.direction;
    // the brush centre sits slightly inside the surface, along the ray
    const p = h.point.clone().addScaledVector(d, brushRadius * 0.5);
    await dotnet.invokeMethodAsync('OnDig', p.x, p.y, p.z, d.x, d.y, d.z);
}

// for the browser check: the camera, and a pointer click at a canvas position given as fractions
export function setCamera(x, y, z, yawRad, pitchRad) { pos.set(x, y, z); yaw = yawRad; pitch = pitchRad; applyCamera(); }
export function pickInfo(fx, fy) {
    const r = canvasEl.getBoundingClientRect();
    camera.updateMatrixWorld();
    const h = pick(r.left + fx * r.width, r.top + fy * r.height);
    return h ? [h.point.x, h.point.y, h.point.z] : null;
}
export function screenPoint(fx, fy) { const r = canvasEl.getBoundingClientRect(); return [r.left + fx * r.width, r.top + fy * r.height]; }
export function chunkCount() { return chunks.size; }
