/* The car's 3D model drawn on a canvas of its own, for a page to copy into its
   drawing. Served at /ui/car3d.js by scripts/webui.py; a module, and the page's
   import map must name "three" and "three/addons/".

   const car = await load(url)   rejects without a model or without WebGL
   car.draw(w, h, dpr, k, az, el, roll, pitch, yaw) -> the canvas, null once WebGL is lost
     from above at (az, el) radians, k pixels a meter, the car's middle in the
     middle; angles in radians, x forward, y left, z up. */
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const FLOOR = -0.1;  // the wheels stand here when the car is level, meters
const LIFT = new THREE.Color(0x9a9aac);

export async function load(url) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
  let lost = false;
  renderer.domElement.addEventListener('webglcontextlost', () => { lost = true; });
  const model = (await new GLTFLoader().loadAsync(url)).scene;
  const box = new THREE.Box3().setFromObject(model), mid = box.getCenter(new THREE.Vector3());
  model.position.set(-mid.x, -mid.y, FLOOR - box.min.z);
  model.traverse((o) => {
    if (!o.isMesh) return;
    // The car is mostly black: lifted toward gray, so its sides can be told apart.
    o.material.color.lerp(LIFT, 0.22);
    o.material.metalness = 0;
    o.material.roughness = 0.75;
    o.material.side = THREE.DoubleSide;
  });
  const car = new THREE.Group();
  car.add(model);
  car.rotation.order = 'ZYX';
  const scene = new THREE.Scene();
  const sky = new THREE.HemisphereLight(0xffffff, 0x55556a, 2.2);
  sky.position.set(0, 0, 1);
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  scene.add(car, sky, sun);
  const camera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.1, 4);
  camera.up.set(0, 0, 1);

  function draw(w, h, dpr, k, az, el, roll, pitch, yaw) {
    if (lost) return null;
    renderer.setPixelRatio(dpr);
    renderer.setSize(w, h, false);
    const out = [Math.cos(az) * Math.cos(el), Math.sin(az) * Math.cos(el), Math.sin(el)];
    camera.position.set(...out).multiplyScalar(2);
    camera.lookAt(0, 0, 0);
    camera.right = w / 2 / k; camera.left = -camera.right;
    camera.top = h / 2 / k; camera.bottom = -camera.top;
    camera.updateProjectionMatrix();
    // Over the viewer's left shoulder, whichever way the view is turned.
    sun.position.set(out[0] + 0.7 * Math.sin(az), out[1] - 0.7 * Math.cos(az), out[2] + 0.8);
    car.rotation.set(roll, pitch, yaw);
    renderer.render(scene, camera);
    return renderer.domElement;
  }
  return { draw };
}
