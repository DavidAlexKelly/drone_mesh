#!/bin/sh
# Remakes crates/view/assets/three.js. Needs Node.js. Only for changing the viewer's library.
set -e
here=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
cd "$work"
npm init -y >/dev/null
npm install --silent three@0.188.0 esbuild
cat > e.js <<'JS'
export { AmbientLight, BoxGeometry, BufferAttribute, BufferGeometry, Color, ConeGeometry, CylinderGeometry, DirectionalLight, Fog, GridHelper, Group, HemisphereLight, InstancedMesh, Line, LineBasicMaterial, LineSegments, Matrix4, Mesh, MeshBasicMaterial, MeshLambertMaterial, PerspectiveCamera, PlaneGeometry, Points, PointsMaterial, Quaternion, Raycaster, Euler, Scene, ShapeUtils, SphereGeometry, Vector2, Vector3, WebGLRenderer, DoubleSide } from 'three';
export { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
export { LineSegments2 } from 'three/examples/jsm/lines/LineSegments2.js';
export { LineSegmentsGeometry } from 'three/examples/jsm/lines/LineSegmentsGeometry.js';
export { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
JS
npx esbuild e.js --bundle --minify --format=esm --legal-comments=inline --banner:js="/* three.js 0.188.0, MIT licence, https://github.com/mrdoob/three.js - only the parts the viewer uses. Made by scripts/bundle_three.sh */" --outfile="$here/crates/view/assets/three.js"
