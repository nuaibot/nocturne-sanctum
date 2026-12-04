// src/scene/SanctumScene.ts
import * as THREE3 from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { EffectComposer } from "three/addons/postprocessing/EffectComposer.js";
import { RenderPass } from "three/addons/postprocessing/RenderPass.js";
import { UnrealBloomPass } from "three/addons/postprocessing/UnrealBloomPass.js";
import { OutputPass } from "three/addons/postprocessing/OutputPass.js";

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/BVH.js
import { Box3 as Box33 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/Constants.js
var CENTER = 0;
var AVERAGE = 1;
var SAH = 2;
var CONTAINED = 2;
var PRIMITIVE_INTERSECT_COST = 1.25;
var TRAVERSAL_COST = 1;
var BYTES_PER_NODE = 6 * 4 + 4 + 4;
var UINT32_PER_NODE = BYTES_PER_NODE / 4;
var IS_LEAFNODE_FLAG = 65535;
var LEAFNODE_MASK_32 = IS_LEAFNODE_FLAG << 16;
var FLOAT32_EPSILON = Math.pow(2, -24);
var SKIP_GENERATION = /* @__PURE__ */ Symbol("SKIP_GENERATION");
var DEFAULT_OPTIONS = {
  strategy: CENTER,
  maxDepth: 40,
  targetLeafSize: 10,
  useSharedArrayBuffer: false,
  setBoundingBox: true,
  onProgress: null,
  indirect: false,
  verbose: true,
  range: null,
  [SKIP_GENERATION]: false
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ArrayBoxUtilities.js
function arrayToBox(nodeIndex32, array, target) {
  target.min.x = array[nodeIndex32];
  target.min.y = array[nodeIndex32 + 1];
  target.min.z = array[nodeIndex32 + 2];
  target.max.x = array[nodeIndex32 + 3];
  target.max.y = array[nodeIndex32 + 4];
  target.max.z = array[nodeIndex32 + 5];
  return target;
}
function getLongestEdgeIndex(bounds) {
  let splitDimIdx = -1;
  let splitDist = -Infinity;
  for (let i = 0; i < 3; i++) {
    const dist = bounds[i + 3] - bounds[i];
    if (dist > splitDist) {
      splitDist = dist;
      splitDimIdx = i;
    }
  }
  return splitDimIdx;
}
function expandByPrimitiveBounds(startIndex, primitiveBounds, bounds) {
  for (let d = 0; d < 3; d++) {
    const tCenter = primitiveBounds[startIndex + 2 * d];
    const tHalf = primitiveBounds[startIndex + 2 * d + 1];
    const tMin = tCenter - tHalf;
    const tMax = tCenter + tHalf;
    if (tMin < bounds[d]) {
      bounds[d] = tMin;
    }
    if (tMax > bounds[d + 3]) {
      bounds[d + 3] = tMax;
    }
  }
}
function computeSurfaceArea(bounds) {
  const d0 = bounds[3] - bounds[0];
  const d1 = bounds[4] - bounds[1];
  const d2 = bounds[5] - bounds[2];
  return 2 * (d0 * d1 + d1 * d2 + d2 * d0);
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/nodeBufferUtils.js
function IS_LEAF(n16, uint16Array) {
  return uint16Array[n16 + 15] === IS_LEAFNODE_FLAG;
}
function OFFSET(n32, uint32Array) {
  return uint32Array[n32 + 6];
}
function COUNT(n16, uint16Array) {
  return uint16Array[n16 + 14];
}
function LEFT_NODE(n32) {
  return n32 + UINT32_PER_NODE;
}
function RIGHT_NODE(n32, uint32Array) {
  const relativeOffset = uint32Array[n32 + 6];
  return n32 + relativeOffset * UINT32_PER_NODE;
}
function SPLIT_AXIS(n32, uint32Array) {
  return uint32Array[n32 + 7];
}
function BOUNDING_DATA_INDEX(n32) {
  return n32;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/computeBoundsUtils.js
function getBounds(primitiveBounds, offset, count, target, centroidTarget) {
  let minx = Infinity;
  let miny = Infinity;
  let minz = Infinity;
  let maxx = -Infinity;
  let maxy = -Infinity;
  let maxz = -Infinity;
  let cminx = Infinity;
  let cminy = Infinity;
  let cminz = Infinity;
  let cmaxx = -Infinity;
  let cmaxy = -Infinity;
  let cmaxz = -Infinity;
  const boundsOffset = primitiveBounds.offset || 0;
  for (let i = (offset - boundsOffset) * 6, end = (offset + count - boundsOffset) * 6; i < end; i += 6) {
    const cx = primitiveBounds[i + 0];
    const hx = primitiveBounds[i + 1];
    const lx = cx - hx;
    const rx = cx + hx;
    if (lx < minx) minx = lx;
    if (rx > maxx) maxx = rx;
    if (cx < cminx) cminx = cx;
    if (cx > cmaxx) cmaxx = cx;
    const cy = primitiveBounds[i + 2];
    const hy = primitiveBounds[i + 3];
    const ly = cy - hy;
    const ry = cy + hy;
    if (ly < miny) miny = ly;
    if (ry > maxy) maxy = ry;
    if (cy < cminy) cminy = cy;
    if (cy > cmaxy) cmaxy = cy;
    const cz = primitiveBounds[i + 4];
    const hz = primitiveBounds[i + 5];
    const lz = cz - hz;
    const rz = cz + hz;
    if (lz < minz) minz = lz;
    if (rz > maxz) maxz = rz;
    if (cz < cminz) cminz = cz;
    if (cz > cmaxz) cmaxz = cz;
  }
  target[0] = minx;
  target[1] = miny;
  target[2] = minz;
  target[3] = maxx;
  target[4] = maxy;
  target[5] = maxz;
  centroidTarget[0] = cminx;
  centroidTarget[1] = cminy;
  centroidTarget[2] = cminz;
  centroidTarget[3] = cmaxx;
  centroidTarget[4] = cmaxy;
  centroidTarget[5] = cmaxz;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/splitUtils.js
var BIN_COUNT = 8;
var SWEEP_COUNT = 8;
var binCounts = /* @__PURE__ */ new Int32Array(BIN_COUNT);
var binBounds = /* @__PURE__ */ new Float32Array(BIN_COUNT * 6);
var binRightBounds = /* @__PURE__ */ new Float32Array(BIN_COUNT * 6);
var leftBounds = /* @__PURE__ */ new Float32Array(6);
var rightBounds = /* @__PURE__ */ new Float32Array(6);
var sweepOrder = /* @__PURE__ */ new Int32Array(SWEEP_COUNT);
var sweepRightBounds = /* @__PURE__ */ new Float32Array(SWEEP_COUNT * 6);
function expandBoundsAt(startIndex, primitiveBounds, bounds, offset) {
  for (let d = 0; d < 3; d++) {
    const center = primitiveBounds[startIndex + 2 * d];
    const half = primitiveBounds[startIndex + 2 * d + 1];
    const min = center - half;
    const max = center + half;
    if (min < bounds[offset + d]) bounds[offset + d] = min;
    if (max > bounds[offset + d + 3]) bounds[offset + d + 3] = max;
  }
}
function computeSurfaceAreaAt(array, offset) {
  const d0 = array[offset + 3] - array[offset];
  const d1 = array[offset + 4] - array[offset + 1];
  const d2 = array[offset + 5] - array[offset + 2];
  return 2 * (d0 * d1 + d1 * d2 + d2 * d0);
}
function getOptimalSplit(nodeBoundingData, centroidBoundingData, primitiveBounds, offset, count, strategy) {
  let axis = -1;
  let pos = 0;
  if (strategy === CENTER) {
    axis = getLongestEdgeIndex(centroidBoundingData);
    if (axis !== -1) {
      pos = (centroidBoundingData[axis] + centroidBoundingData[axis + 3]) / 2;
    }
  } else if (strategy === AVERAGE) {
    axis = getLongestEdgeIndex(nodeBoundingData);
    if (axis !== -1) {
      pos = getAverage(primitiveBounds, offset, count, axis);
    }
  } else if (strategy === SAH) {
    const rootSurfaceArea = computeSurfaceArea(nodeBoundingData);
    let bestCost = PRIMITIVE_INTERSECT_COST * count;
    const boundsOffset = primitiveBounds.offset || 0;
    const cStart = (offset - boundsOffset) * 6;
    const cEnd = (offset + count - boundsOffset) * 6;
    for (let a = 0; a < 3; a++) {
      const axisLeft = centroidBoundingData[a];
      const axisRight = centroidBoundingData[a + 3];
      const axisLength = axisRight - axisLeft;
      const binWidth = axisLength / BIN_COUNT;
      if (count < SWEEP_COUNT) {
        for (let i = 0; i < count; i++) {
          const c = cStart + i * 6;
          const center = primitiveBounds[c + 2 * a];
          let j = i;
          while (j > 0 && primitiveBounds[sweepOrder[j - 1] + 2 * a] > center) {
            sweepOrder[j] = sweepOrder[j - 1];
            j--;
          }
          sweepOrder[j] = c;
        }
        for (let d = 0; d < 3; d++) {
          leftBounds[d] = Infinity;
          leftBounds[d + 3] = -Infinity;
          rightBounds[d] = Infinity;
          rightBounds[d + 3] = -Infinity;
        }
        for (let i = count - 1; i >= 0; i--) {
          expandByPrimitiveBounds(sweepOrder[i], primitiveBounds, rightBounds);
          sweepRightBounds.set(rightBounds, i * 6);
        }
        for (let i = 0; i < count - 1; i++) {
          expandByPrimitiveBounds(sweepOrder[i], primitiveBounds, leftBounds);
          const candidate = primitiveBounds[sweepOrder[i + 1] + 2 * a];
          if (primitiveBounds[sweepOrder[i] + 2 * a] === candidate) {
            continue;
          }
          const leftCount = i + 1;
          const rightCount = count - leftCount;
          const leftProb = computeSurfaceArea(leftBounds) / rootSurfaceArea;
          const rightProb = computeSurfaceAreaAt(sweepRightBounds, leftCount * 6) / rootSurfaceArea;
          const cost = TRAVERSAL_COST + PRIMITIVE_INTERSECT_COST * (leftProb * leftCount + rightProb * rightCount);
          if (cost < bestCost) {
            axis = a;
            bestCost = cost;
            pos = candidate;
          }
        }
      } else {
        for (let i = 0; i < BIN_COUNT; i++) {
          binCounts[i] = 0;
          for (let d = 0; d < 3; d++) {
            binBounds[i * 6 + d] = Infinity;
            binBounds[i * 6 + d + 3] = -Infinity;
          }
        }
        for (let c = cStart; c < cEnd; c += 6) {
          const triCenter = primitiveBounds[c + 2 * a];
          const relativeCenter = triCenter - axisLeft;
          let binIndex = ~~(relativeCenter / binWidth);
          if (binIndex >= BIN_COUNT) binIndex = BIN_COUNT - 1;
          binCounts[binIndex]++;
          expandBoundsAt(c, primitiveBounds, binBounds, binIndex * 6);
        }
        const last = (BIN_COUNT - 1) * 6;
        for (let d = 0; d < 6; d++) {
          binRightBounds[last + d] = binBounds[last + d];
        }
        for (let i = BIN_COUNT - 2; i >= 0; i--) {
          const o = i * 6;
          const next = o + 6;
          for (let d = 0; d < 3; d++) {
            binRightBounds[o + d] = Math.min(binBounds[o + d], binRightBounds[next + d]);
            binRightBounds[o + d + 3] = Math.max(binBounds[o + d + 3], binRightBounds[next + d + 3]);
          }
        }
        let leftCount = 0;
        for (let i = 0; i < BIN_COUNT - 1; i++) {
          const o = i * 6;
          const binCount = binCounts[i];
          if (binCount !== 0) {
            for (let d = 0; d < 3; d++) {
              if (leftCount === 0) {
                leftBounds[d] = binBounds[o + d];
                leftBounds[d + 3] = binBounds[o + d + 3];
              } else {
                leftBounds[d] = Math.min(leftBounds[d], binBounds[o + d]);
                leftBounds[d + 3] = Math.max(leftBounds[d + 3], binBounds[o + d + 3]);
              }
            }
          }
          leftCount += binCount;
          let leftProb = 0;
          let rightProb = 0;
          if (leftCount !== 0) {
            leftProb = computeSurfaceArea(leftBounds) / rootSurfaceArea;
          }
          const rightCount = count - leftCount;
          if (rightCount !== 0) {
            rightProb = computeSurfaceAreaAt(binRightBounds, o + 6) / rootSurfaceArea;
          }
          const cost = TRAVERSAL_COST + PRIMITIVE_INTERSECT_COST * (leftProb * leftCount + rightProb * rightCount);
          if (cost < bestCost) {
            axis = a;
            bestCost = cost;
            pos = axisLeft + binWidth + i * binWidth;
          }
        }
      }
    }
  } else {
    console.warn(`BVH: Invalid build strategy value ${strategy} used.`);
  }
  return { axis, pos };
}
function getAverage(primitiveBounds, offset, count, axis) {
  let avg = 0;
  const boundsOffset = primitiveBounds.offset;
  for (let i = offset, end = offset + count; i < end; i++) {
    avg += primitiveBounds[(i - boundsOffset) * 6 + axis * 2];
  }
  return avg / count;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/sortUtils.js
function partition(buffer, stride, primitiveBounds, offset, count, split) {
  let left = offset;
  let right = offset + count - 1;
  const pos = split.pos;
  const axisOffset = split.axis * 2;
  const boundsOffset = primitiveBounds.offset || 0;
  while (true) {
    while (left <= right && primitiveBounds[(left - boundsOffset) * 6 + axisOffset] < pos) {
      left++;
    }
    while (left <= right && primitiveBounds[(right - boundsOffset) * 6 + axisOffset] >= pos) {
      right--;
    }
    if (left < right) {
      for (let i = 0; i < stride; i++) {
        let t0 = buffer[left * stride + i];
        buffer[left * stride + i] = buffer[right * stride + i];
        buffer[right * stride + i] = t0;
      }
      for (let i = 0; i < 6; i++) {
        const l = left - boundsOffset;
        const r = right - boundsOffset;
        const tb = primitiveBounds[l * 6 + i];
        primitiveBounds[l * 6 + i] = primitiveBounds[r * 6 + i];
        primitiveBounds[r * 6 + i] = tb;
      }
      left++;
      right--;
    } else {
      return left;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/buildTree.js
var MAX_POINTER = Math.pow(2, 32);
var _nodeBounds = /* @__PURE__ */ new Float32Array(6);
var _centroidBounds = /* @__PURE__ */ new Float32Array(6);
function buildTree(bvh, primitiveBounds, offset, count, options, loadRange) {
  const {
    maxDepth,
    verbose,
    targetLeafSize,
    _strictLeafSize = Infinity,
    strategy,
    onProgress,
    useSharedArrayBuffer = false
  } = options;
  const partitionBuffer = bvh.primitiveBuffer;
  const partitionStride = bvh.primitiveBufferStride;
  const BufferConstructor = useSharedArrayBuffer ? SharedArrayBuffer : ArrayBuffer;
  const buffer = new BufferConstructor(BYTES_PER_NODE * Math.max(1, 2 * Math.ceil(count) - 1));
  const float32Array = new Float32Array(buffer);
  const uint32Array = new Uint32Array(buffer);
  const uint16Array = new Uint16Array(buffer);
  let nodeCount = 0;
  let reachedMaxDepth = false;
  getBounds(primitiveBounds, offset, count, _nodeBounds, _centroidBounds);
  splitNode(offset, count, 0);
  return buffer.slice(0, nodeCount * BYTES_PER_NODE);
  function triggerProgress(primitivesProcessed) {
    if (onProgress) {
      onProgress((primitivesProcessed - loadRange.offset) / loadRange.count);
    }
  }
  function writeLeaf(node32, offset2, count2) {
    const node16 = node32 * 2;
    uint32Array[node32 + 6] = offset2;
    uint16Array[node16 + 14] = count2;
    uint16Array[node16 + 15] = IS_LEAFNODE_FLAG;
    triggerProgress(offset2 + count2);
  }
  function splitNode(offset2, count2, depth) {
    const nodeIndex = nodeCount++;
    const node32 = nodeIndex * UINT32_PER_NODE;
    float32Array.set(_nodeBounds, node32);
    if (!reachedMaxDepth && depth >= maxDepth) {
      reachedMaxDepth = true;
      if (verbose) {
        console.warn(`BVH: Max depth of ${maxDepth} reached when generating BVH. Consider increasing maxDepth.`);
      }
    }
    const mustSplit = count2 > _strictLeafSize;
    if (count2 <= targetLeafSize && !mustSplit || depth >= maxDepth) {
      writeLeaf(node32, offset2, count2);
      return;
    }
    const split = getOptimalSplit(_nodeBounds, _centroidBounds, primitiveBounds, offset2, count2, strategy);
    let splitOffset = split.axis === -1 ? -1 : partition(partitionBuffer, partitionStride, primitiveBounds, offset2, count2, split);
    if (split.axis === -1 || splitOffset === offset2 || splitOffset === offset2 + count2) {
      if (!mustSplit) {
        writeLeaf(node32, offset2, count2);
        return;
      }
      split.axis = Math.max(0, getLongestEdgeIndex(_nodeBounds));
      splitOffset = offset2 + Math.max(1, Math.floor(count2 / 2));
    }
    uint32Array[node32 + 7] = split.axis;
    const leftCount = splitOffset - offset2;
    getBounds(primitiveBounds, offset2, leftCount, _nodeBounds, _centroidBounds);
    splitNode(offset2, leftCount, depth + 1);
    const relativeRightIndex = nodeCount - nodeIndex;
    if (relativeRightIndex > MAX_POINTER) {
      throw new Error("MeshBVH: Cannot store relative child node offset greater than 32 bits.");
    }
    uint32Array[node32 + 6] = relativeRightIndex;
    const rightCount = count2 - leftCount;
    getBounds(primitiveBounds, splitOffset, rightCount, _nodeBounds, _centroidBounds);
    splitNode(splitOffset, rightCount, depth + 1);
  }
}
function buildPackedTree(bvh, options) {
  const rootRanges = bvh.getRootRanges(options.range);
  const firstRange = rootRanges[0];
  const lastRange = rootRanges[rootRanges.length - 1];
  const fullRange = {
    offset: firstRange.offset,
    count: lastRange.offset + lastRange.count - firstRange.offset
  };
  const primitiveBounds = new Float32Array(6 * fullRange.count);
  primitiveBounds.offset = fullRange.offset;
  bvh.computePrimitiveBounds(fullRange.offset, fullRange.count, primitiveBounds);
  bvh._roots = rootRanges.map((range) => {
    return buildTree(bvh, primitiveBounds, range.offset, range.count, options, fullRange);
  });
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/shapecast.js
import { Box3 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/PrimitivePool.js
var PrimitivePool = class {
  constructor(getNewPrimitive) {
    this._getNewPrimitive = getNewPrimitive;
    this._primitives = [];
  }
  getPrimitive() {
    const primitives = this._primitives;
    if (primitives.length === 0) {
      return this._getNewPrimitive();
    } else {
      return primitives.pop();
    }
  }
  releasePrimitive(primitive) {
    this._primitives.push(primitive);
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/BufferStack.js
var _BufferStack = class {
  constructor() {
    this.float32Array = null;
    this.uint16Array = null;
    this.uint32Array = null;
    const stack = [];
    let prevBuffer = null;
    this.setBuffer = (buffer) => {
      if (prevBuffer) {
        stack.push(prevBuffer);
      }
      prevBuffer = buffer;
      this.float32Array = new Float32Array(buffer);
      this.uint16Array = new Uint16Array(buffer);
      this.uint32Array = new Uint32Array(buffer);
    };
    this.clearBuffer = () => {
      prevBuffer = null;
      this.float32Array = null;
      this.uint16Array = null;
      this.uint32Array = null;
      if (stack.length !== 0) {
        this.setBuffer(stack.pop());
      }
    };
  }
};
var BufferStack = /* @__PURE__ */ new _BufferStack();

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/shapecast.js
var _box1;
var _box2;
var boxStack = [];
var boxPool = /* @__PURE__ */ new PrimitivePool(() => new Box3());
function shapecast(bvh, root, intersectsBounds, intersectsRange, boundsTraverseOrder, nodeOffset) {
  _box1 = boxPool.getPrimitive();
  _box2 = boxPool.getPrimitive();
  boxStack.push(_box1, _box2);
  BufferStack.setBuffer(bvh._roots[root]);
  const result = shapecastTraverse(0, bvh.geometry, intersectsBounds, intersectsRange, boundsTraverseOrder, nodeOffset);
  BufferStack.clearBuffer();
  boxPool.releasePrimitive(_box1);
  boxPool.releasePrimitive(_box2);
  boxStack.pop();
  boxStack.pop();
  const length = boxStack.length;
  if (length > 0) {
    _box2 = boxStack[length - 1];
    _box1 = boxStack[length - 2];
  }
  return result;
}
function shapecastTraverse(nodeIndex32, geometry, intersectsBoundsFunc, intersectsRangeFunc, nodeScoreFunc = null, nodeIndexOffset = 0, depth = 0) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    arrayToBox(BOUNDING_DATA_INDEX(nodeIndex32), float32Array, _box1);
    return intersectsRangeFunc(offset, count, false, depth, nodeIndexOffset + nodeIndex32 / UINT32_PER_NODE, _box1);
  } else {
    let getLeftOffset = function(nodeIndex322) {
      const { uint16Array: uint16Array2, uint32Array: uint32Array2 } = BufferStack;
      let nodeIndex162 = nodeIndex322 * 2;
      while (!IS_LEAF(nodeIndex162, uint16Array2)) {
        nodeIndex322 = LEFT_NODE(nodeIndex322);
        nodeIndex162 = nodeIndex322 * 2;
      }
      return OFFSET(nodeIndex322, uint32Array2);
    }, getRightEndOffset = function(nodeIndex322) {
      const { uint16Array: uint16Array2, uint32Array: uint32Array2 } = BufferStack;
      let nodeIndex162 = nodeIndex322 * 2;
      while (!IS_LEAF(nodeIndex162, uint16Array2)) {
        nodeIndex322 = RIGHT_NODE(nodeIndex322, uint32Array2);
        nodeIndex162 = nodeIndex322 * 2;
      }
      return OFFSET(nodeIndex322, uint32Array2) + COUNT(nodeIndex162, uint16Array2);
    };
    const left = LEFT_NODE(nodeIndex32);
    const right = RIGHT_NODE(nodeIndex32, uint32Array);
    let c1 = left;
    let c2 = right;
    let score1, score2;
    let box1, box2;
    if (nodeScoreFunc) {
      box1 = _box1;
      box2 = _box2;
      arrayToBox(BOUNDING_DATA_INDEX(c1), float32Array, box1);
      arrayToBox(BOUNDING_DATA_INDEX(c2), float32Array, box2);
      score1 = nodeScoreFunc(box1);
      score2 = nodeScoreFunc(box2);
      if (score2 < score1) {
        c1 = right;
        c2 = left;
        const temp5 = score1;
        score1 = score2;
        score2 = temp5;
        box1 = box2;
      }
    }
    if (!box1) {
      box1 = _box1;
      arrayToBox(BOUNDING_DATA_INDEX(c1), float32Array, box1);
    }
    const isC1Leaf = IS_LEAF(c1 * 2, uint16Array);
    const c1Intersection = intersectsBoundsFunc(box1, isC1Leaf, score1, depth + 1, nodeIndexOffset + c1 / UINT32_PER_NODE);
    let c1StopTraversal;
    if (c1Intersection === CONTAINED) {
      const offset = getLeftOffset(c1);
      const end = getRightEndOffset(c1);
      const count = end - offset;
      c1StopTraversal = intersectsRangeFunc(offset, count, true, depth + 1, nodeIndexOffset + c1 / UINT32_PER_NODE, box1);
    } else {
      c1StopTraversal = c1Intersection && shapecastTraverse(
        c1,
        geometry,
        intersectsBoundsFunc,
        intersectsRangeFunc,
        nodeScoreFunc,
        nodeIndexOffset,
        depth + 1
      );
    }
    if (c1StopTraversal) return true;
    box2 = _box2;
    arrayToBox(BOUNDING_DATA_INDEX(c2), float32Array, box2);
    const isC2Leaf = IS_LEAF(c2 * 2, uint16Array);
    const c2Intersection = intersectsBoundsFunc(box2, isC2Leaf, score2, depth + 1, nodeIndexOffset + c2 / UINT32_PER_NODE);
    let c2StopTraversal;
    if (c2Intersection === CONTAINED) {
      const offset = getLeftOffset(c2);
      const end = getRightEndOffset(c2);
      const count = end - offset;
      c2StopTraversal = intersectsRangeFunc(offset, count, true, depth + 1, nodeIndexOffset + c2 / UINT32_PER_NODE, box2);
    } else {
      c2StopTraversal = c2Intersection && shapecastTraverse(
        c2,
        geometry,
        intersectsBoundsFunc,
        intersectsRangeFunc,
        nodeScoreFunc,
        nodeIndexOffset,
        depth + 1
      );
    }
    if (c2StopTraversal) return true;
    return false;
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/bvhcast.js
import { Box3 as Box32, Matrix4 } from "three";
var _bufferStack1 = /* @__PURE__ */ new BufferStack.constructor();
var _bufferStack2 = /* @__PURE__ */ new BufferStack.constructor();
var _boxPool = /* @__PURE__ */ new PrimitivePool(() => new Box32());
var _leftBox1 = /* @__PURE__ */ new Box32();
var _rightBox1 = /* @__PURE__ */ new Box32();
var _leftBox2 = /* @__PURE__ */ new Box32();
var _rightBox2 = /* @__PURE__ */ new Box32();
var _active = false;
function bvhcast(bvh, otherBvh, matrixToLocal, intersectsRanges) {
  if (_active) {
    throw new Error("MeshBVH: Recursive calls to bvhcast not supported.");
  }
  _active = true;
  const roots = bvh._roots;
  const otherRoots = otherBvh._roots;
  let result;
  let nodeOffset1 = 0;
  let nodeOffset2 = 0;
  const invMat = new Matrix4().copy(matrixToLocal).invert();
  for (let i = 0, il = roots.length; i < il; i++) {
    _bufferStack1.setBuffer(roots[i]);
    nodeOffset2 = 0;
    const localBox = _boxPool.getPrimitive();
    arrayToBox(BOUNDING_DATA_INDEX(0), _bufferStack1.float32Array, localBox);
    localBox.applyMatrix4(invMat);
    for (let j = 0, jl = otherRoots.length; j < jl; j++) {
      _bufferStack2.setBuffer(otherRoots[j]);
      result = _traverse(
        0,
        0,
        matrixToLocal,
        invMat,
        intersectsRanges,
        nodeOffset1,
        nodeOffset2,
        0,
        0,
        localBox
      );
      _bufferStack2.clearBuffer();
      nodeOffset2 += otherRoots[j].byteLength / BYTES_PER_NODE;
      if (result) {
        break;
      }
    }
    _boxPool.releasePrimitive(localBox);
    _bufferStack1.clearBuffer();
    nodeOffset1 += roots[i].byteLength / BYTES_PER_NODE;
    if (result) {
      break;
    }
  }
  _active = false;
  return result;
}
function _traverse(node1Index32, node2Index32, matrix2to1, matrix1to2, intersectsRangesFunc, node1IndexOffset = 0, node2IndexOffset = 0, depth1 = 0, depth2 = 0, currBox = null, reversed = false) {
  let bufferStack1, bufferStack2;
  if (reversed) {
    bufferStack1 = _bufferStack2;
    bufferStack2 = _bufferStack1;
  } else {
    bufferStack1 = _bufferStack1;
    bufferStack2 = _bufferStack2;
  }
  const float32Array1 = bufferStack1.float32Array, uint32Array1 = bufferStack1.uint32Array, uint16Array1 = bufferStack1.uint16Array, float32Array2 = bufferStack2.float32Array, uint32Array2 = bufferStack2.uint32Array, uint16Array2 = bufferStack2.uint16Array;
  const node1Index16 = node1Index32 * 2;
  const node2Index16 = node2Index32 * 2;
  const isLeaf1 = IS_LEAF(node1Index16, uint16Array1);
  const isLeaf2 = IS_LEAF(node2Index16, uint16Array2);
  let result = false;
  if (isLeaf2 && isLeaf1) {
    if (reversed) {
      result = intersectsRangesFunc(
        OFFSET(node2Index32, uint32Array2),
        COUNT(node2Index32 * 2, uint16Array2),
        OFFSET(node1Index32, uint32Array1),
        COUNT(node1Index32 * 2, uint16Array1),
        depth2,
        node2IndexOffset + node2Index32 / UINT32_PER_NODE,
        depth1,
        node1IndexOffset + node1Index32 / UINT32_PER_NODE
      );
    } else {
      result = intersectsRangesFunc(
        OFFSET(node1Index32, uint32Array1),
        COUNT(node1Index32 * 2, uint16Array1),
        OFFSET(node2Index32, uint32Array2),
        COUNT(node2Index32 * 2, uint16Array2),
        depth1,
        node1IndexOffset + node1Index32 / UINT32_PER_NODE,
        depth2,
        node2IndexOffset + node2Index32 / UINT32_PER_NODE
      );
    }
  } else if (isLeaf2) {
    const newBox = _boxPool.getPrimitive();
    arrayToBox(BOUNDING_DATA_INDEX(node2Index32), float32Array2, newBox);
    newBox.applyMatrix4(matrix2to1);
    const cl1 = LEFT_NODE(node1Index32);
    const cr1 = RIGHT_NODE(node1Index32, uint32Array1);
    arrayToBox(BOUNDING_DATA_INDEX(cl1), float32Array1, _leftBox1);
    arrayToBox(BOUNDING_DATA_INDEX(cr1), float32Array1, _rightBox1);
    const intersectCl1 = newBox.intersectsBox(_leftBox1);
    const intersectCr1 = newBox.intersectsBox(_rightBox1);
    result = intersectCl1 && _traverse(
      node2Index32,
      cl1,
      matrix1to2,
      matrix2to1,
      intersectsRangesFunc,
      node2IndexOffset,
      node1IndexOffset,
      depth2,
      depth1 + 1,
      newBox,
      !reversed
    ) || intersectCr1 && _traverse(
      node2Index32,
      cr1,
      matrix1to2,
      matrix2to1,
      intersectsRangesFunc,
      node2IndexOffset,
      node1IndexOffset,
      depth2,
      depth1 + 1,
      newBox,
      !reversed
    );
    _boxPool.releasePrimitive(newBox);
  } else {
    const cl2 = LEFT_NODE(node2Index32);
    const cr2 = RIGHT_NODE(node2Index32, uint32Array2);
    arrayToBox(BOUNDING_DATA_INDEX(cl2), float32Array2, _leftBox2);
    arrayToBox(BOUNDING_DATA_INDEX(cr2), float32Array2, _rightBox2);
    const leftIntersects = currBox.intersectsBox(_leftBox2);
    const rightIntersects = currBox.intersectsBox(_rightBox2);
    if (leftIntersects && rightIntersects) {
      result = _traverse(
        node1Index32,
        cl2,
        matrix2to1,
        matrix1to2,
        intersectsRangesFunc,
        node1IndexOffset,
        node2IndexOffset,
        depth1,
        depth2 + 1,
        currBox,
        reversed
      ) || _traverse(
        node1Index32,
        cr2,
        matrix2to1,
        matrix1to2,
        intersectsRangesFunc,
        node1IndexOffset,
        node2IndexOffset,
        depth1,
        depth2 + 1,
        currBox,
        reversed
      );
    } else if (leftIntersects) {
      if (isLeaf1) {
        result = _traverse(
          node1Index32,
          cl2,
          matrix2to1,
          matrix1to2,
          intersectsRangesFunc,
          node1IndexOffset,
          node2IndexOffset,
          depth1,
          depth2 + 1,
          currBox,
          reversed
        );
      } else {
        const newBox = _boxPool.getPrimitive();
        newBox.copy(_leftBox2).applyMatrix4(matrix2to1);
        const cl1 = LEFT_NODE(node1Index32);
        const cr1 = RIGHT_NODE(node1Index32, uint32Array1);
        arrayToBox(BOUNDING_DATA_INDEX(cl1), float32Array1, _leftBox1);
        arrayToBox(BOUNDING_DATA_INDEX(cr1), float32Array1, _rightBox1);
        const intersectCl1 = newBox.intersectsBox(_leftBox1);
        const intersectCr1 = newBox.intersectsBox(_rightBox1);
        result = intersectCl1 && _traverse(
          cl2,
          cl1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        ) || intersectCr1 && _traverse(
          cl2,
          cr1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        );
        _boxPool.releasePrimitive(newBox);
      }
    } else if (rightIntersects) {
      if (isLeaf1) {
        result = _traverse(
          node1Index32,
          cr2,
          matrix2to1,
          matrix1to2,
          intersectsRangesFunc,
          node1IndexOffset,
          node2IndexOffset,
          depth1,
          depth2 + 1,
          currBox,
          reversed
        );
      } else {
        const newBox = _boxPool.getPrimitive();
        newBox.copy(_rightBox2).applyMatrix4(matrix2to1);
        const cl1 = LEFT_NODE(node1Index32);
        const cr1 = RIGHT_NODE(node1Index32, uint32Array1);
        arrayToBox(BOUNDING_DATA_INDEX(cl1), float32Array1, _leftBox1);
        arrayToBox(BOUNDING_DATA_INDEX(cr1), float32Array1, _rightBox1);
        const intersectCl1 = newBox.intersectsBox(_leftBox1);
        const intersectCr1 = newBox.intersectsBox(_rightBox1);
        result = intersectCl1 && _traverse(
          cr2,
          cl1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        ) || intersectCr1 && _traverse(
          cr2,
          cr1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        );
        _boxPool.releasePrimitive(newBox);
      }
    }
  }
  return result;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/BVHTraversalHelper.js
var BVHTraversalHelper = new class {
  constructor() {
    let buffer = null;
    let uint32Array = null;
    let uint16Array = null;
    let traversing = false;
    this.root = null;
    this.buffer = null;
    this.uint32Array = null;
    this.uint16Array = null;
    this.setBVH = (bvh, root) => {
      if (traversing) {
        throw new Error("BVHTraversalHelper: cannot call setBVH during an active traversal.");
      }
      this.root = root;
      this.buffer = buffer = bvh._roots[root];
      this.uint16Array = uint16Array = new Uint16Array(buffer);
      this.uint32Array = uint32Array = new Uint32Array(buffer);
    };
    this.reset = () => {
      this.root = null;
      this.buffer = buffer = null;
      this.uint16Array = uint16Array = null;
      this.uint32Array = uint32Array = null;
    };
    this.getRangeStart = (node32Index) => {
      let node16Index = node32Index * 2;
      while (!IS_LEAF(node16Index, uint16Array)) {
        node32Index = LEFT_NODE(node32Index);
        node16Index = node32Index * 2;
      }
      return OFFSET(node32Index, uint32Array);
    };
    this.getRangeEnd = (node32Index) => {
      let node16Index = node32Index * 2;
      while (!IS_LEAF(node16Index, uint16Array)) {
        node32Index = RIGHT_NODE(node32Index, uint32Array);
        node16Index = node32Index * 2;
      }
      return OFFSET(node32Index, uint32Array) + COUNT(node16Index, uint16Array);
    };
    const walk = (callback, node32Index, depth) => {
      const node16Index = node32Index * 2;
      const isLeaf = IS_LEAF(node16Index, uint16Array);
      const stopTraversal = callback(depth, isLeaf, node32Index);
      if (!stopTraversal && !isLeaf) {
        const left = LEFT_NODE(node32Index);
        const right = RIGHT_NODE(node32Index, uint32Array);
        walk(callback, left, depth + 1);
        walk(callback, right, depth + 1);
      }
    };
    this.traverseBuffer = (callback) => {
      if (traversing) {
        throw new Error("BVHTraversalHelper: cannot start a traversal during an active traversal.");
      }
      traversing = true;
      try {
        walk(callback, 0, 0);
      } finally {
        traversing = false;
      }
    };
    this.traverse = (callback) => {
      this.traverseBuffer((depth, isLeaf, node32Index) => {
        if (isLeaf) {
          const node16Index = node32Index * 2;
          const offset = uint32Array[node32Index + 6];
          const count = uint16Array[node16Index + 14];
          return callback(depth, isLeaf, new Float32Array(buffer, node32Index * 4, 6), offset, count);
        } else {
          const splitAxis = SPLIT_AXIS(node32Index, uint32Array);
          return callback(depth, isLeaf, new Float32Array(buffer, node32Index * 4, 6), splitAxis);
        }
      });
    };
  }
}();

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/BVH.js
var _tempBox = /* @__PURE__ */ new Box33();
var _tempBuffer = /* @__PURE__ */ new Float32Array(6);
var BVH = class {
  constructor() {
    this._roots = null;
    this.primitiveBuffer = null;
    this.primitiveBufferStride = null;
  }
  init(options) {
    options = {
      ...DEFAULT_OPTIONS,
      ...options
    };
    if ("maxLeafSize" in options) {
      console.warn('BVH: "maxLeafSize" option has been deprecated. Use "targetLeafSize", instead.');
      options = {
        ...options,
        targetLeafSize: options.maxLeafSize
      };
    }
    buildPackedTree(this, options);
  }
  getRootRanges() {
    throw new Error("BVH: getRootRanges() not implemented");
  }
  // write the i-th primitive bounds in a 6-value min / max format to the buffer
  // starting at the given "writeOffset"
  writePrimitiveBounds() {
    throw new Error("BVH: writePrimitiveBounds() not implemented");
  }
  // writes the union bounds of all primitives in the given range in a min / max format
  // to the buffer
  writePrimitiveRangeBounds(offset, count, targetBuffer, baseIndex) {
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;
    for (let i = offset, end = offset + count; i < end; i++) {
      this.writePrimitiveBounds(i, _tempBuffer, 0);
      const [lx, ly, lz, rx, ry, rz] = _tempBuffer;
      if (lx < minX) minX = lx;
      if (rx > maxX) maxX = rx;
      if (ly < minY) minY = ly;
      if (ry > maxY) maxY = ry;
      if (lz < minZ) minZ = lz;
      if (rz > maxZ) maxZ = rz;
    }
    targetBuffer[baseIndex + 0] = minX;
    targetBuffer[baseIndex + 1] = minY;
    targetBuffer[baseIndex + 2] = minZ;
    targetBuffer[baseIndex + 3] = maxX;
    targetBuffer[baseIndex + 4] = maxY;
    targetBuffer[baseIndex + 5] = maxZ;
    return targetBuffer;
  }
  computePrimitiveBounds(offset, count, targetBuffer) {
    const boundsOffset = targetBuffer.offset || 0;
    for (let i = offset, end = offset + count; i < end; i++) {
      this.writePrimitiveBounds(i, _tempBuffer, 0);
      const [lx, ly, lz, rx, ry, rz] = _tempBuffer;
      const cx = (lx + rx) / 2;
      const cy = (ly + ry) / 2;
      const cz = (lz + rz) / 2;
      const hx = (rx - lx) / 2;
      const hy = (ry - ly) / 2;
      const hz = (rz - lz) / 2;
      const baseIndex = (i - boundsOffset) * 6;
      targetBuffer[baseIndex + 0] = cx;
      targetBuffer[baseIndex + 1] = hx + (Math.abs(cx) + hx) * FLOAT32_EPSILON;
      targetBuffer[baseIndex + 2] = cy;
      targetBuffer[baseIndex + 3] = hy + (Math.abs(cy) + hy) * FLOAT32_EPSILON;
      targetBuffer[baseIndex + 4] = cz;
      targetBuffer[baseIndex + 5] = hz + (Math.abs(cz) + hz) * FLOAT32_EPSILON;
    }
    return targetBuffer;
  }
  /**
   * Adjusts all primitive offsets stored in the BVH leaf nodes by the given value. Useful when
   * geometry buffers have been shifted or compacted (e.g. when merging geometries).
   * @param {number} offset
   */
  shiftPrimitiveOffsets(offset) {
    const indirectBuffer = this._indirectBuffer;
    if (indirectBuffer) {
      for (let i = 0, l = indirectBuffer.length; i < l; i++) {
        indirectBuffer[i] += offset;
      }
    } else {
      const roots = this._roots;
      for (let rootIndex = 0; rootIndex < roots.length; rootIndex++) {
        const root = roots[rootIndex];
        const uint32Array = new Uint32Array(root);
        const uint16Array = new Uint16Array(root);
        const totalNodes = root.byteLength / BYTES_PER_NODE;
        for (let node = 0; node < totalNodes; node++) {
          const node32Index = UINT32_PER_NODE * node;
          const node16Index = 2 * node32Index;
          if (IS_LEAF(node16Index, uint16Array)) {
            uint32Array[node32Index + 6] += offset;
          }
        }
      }
    }
  }
  /**
   * Traverses all nodes of the BVH, invoking a callback for each node.
   *
   * For leaf nodes the callback receives `( depth, isLeaf, boundingData, offset, count )`.
   * For internal nodes it receives `( depth, isLeaf, boundingData, splitAxis )` and may
   * return `true` to stop descending into that node's children.
   *
   * @param {Function} callback
   * @param {number} [rootIndex=0]
   */
  traverse(callback, rootIndex = 0) {
    BVHTraversalHelper.setBVH(this, rootIndex);
    BVHTraversalHelper.traverse(callback);
    BVHTraversalHelper.reset();
  }
  /**
   * Refits all BVH node bounds to reflect the current primitive positions. Faster than
   * rebuilding the BVH but produces a less optimal tree after large vertex deformations.
   */
  refit() {
    const roots = this._roots;
    for (let rootIndex = 0, rootCount = roots.length; rootIndex < rootCount; rootIndex++) {
      const buffer = roots[rootIndex];
      const uint32Array = new Uint32Array(buffer);
      const uint16Array = new Uint16Array(buffer);
      const float32Array = new Float32Array(buffer);
      const totalNodes = buffer.byteLength / BYTES_PER_NODE;
      for (let nodeIndex = totalNodes - 1; nodeIndex >= 0; nodeIndex--) {
        const nodeIndex32 = nodeIndex * UINT32_PER_NODE;
        const nodeIndex16 = nodeIndex32 * 2;
        const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
        if (isLeaf) {
          const offset = OFFSET(nodeIndex32, uint32Array);
          const count = COUNT(nodeIndex16, uint16Array);
          this.writePrimitiveRangeBounds(offset, count, _tempBuffer, 0);
          float32Array.set(_tempBuffer, nodeIndex32);
        } else {
          const left = LEFT_NODE(nodeIndex32);
          const right = RIGHT_NODE(nodeIndex32, uint32Array);
          for (let i = 0; i < 3; i++) {
            const leftMin = float32Array[left + i];
            const leftMax = float32Array[left + i + 3];
            const rightMin = float32Array[right + i];
            const rightMax = float32Array[right + i + 3];
            float32Array[nodeIndex32 + i] = leftMin < rightMin ? leftMin : rightMin;
            float32Array[nodeIndex32 + i + 3] = leftMax > rightMax ? leftMax : rightMax;
          }
        }
      }
    }
  }
  /**
   * Computes the axis-aligned bounding box of all primitives in the BVH.
   * @param {Box3} target - Target box to write the result into.
   * @returns {Box3}
   */
  getBoundingBox(target) {
    target.makeEmpty();
    const roots = this._roots;
    roots.forEach((buffer) => {
      arrayToBox(0, new Float32Array(buffer), _tempBox);
      target.union(_tempBox);
    });
    return target;
  }
  /**
   * A generalized traversal function for performing spatial queries against the BVH. Returns
   * `true` as soon as a primitive has been reported as intersected. The tree is traversed
   * depth-first; `boundsTraverseOrder` controls which child is visited first. Returning
   * `CONTAINED` from `intersectsBounds` skips further child traversal and intersects all
   * primitives in that subtree immediately.
   *
   * @param {Object} callbacks
   * @param {IntersectsBoundsCallback} callbacks.intersectsBounds
   * @param {IntersectsRangeCallback} [callbacks.intersectsRange]
   * @param {BoundsTraverseOrderCallback} [callbacks.boundsTraverseOrder]
   * @returns {boolean}
   */
  // TODO: see if we can get rid of "iterateFunc" here as well as the primitive so the function
  // API aligns with the "shapecast" implementation
  shapecast(callbacks) {
    let {
      boundsTraverseOrder,
      intersectsBounds,
      intersectsRange,
      intersectsPrimitive,
      scratchPrimitive,
      iterate
    } = callbacks;
    if (intersectsRange && intersectsPrimitive) {
      const originalIntersectsRange = intersectsRange;
      intersectsRange = (offset, count, contained, depth, nodeIndex) => {
        if (!originalIntersectsRange(offset, count, contained, depth, nodeIndex)) {
          return iterate(offset, count, this, intersectsPrimitive, contained, depth, scratchPrimitive);
        }
        return true;
      };
    } else if (!intersectsRange) {
      if (intersectsPrimitive) {
        intersectsRange = (offset, count, contained, depth) => {
          return iterate(offset, count, this, intersectsPrimitive, contained, depth, scratchPrimitive);
        };
      } else {
        intersectsRange = (offset, count, contained) => {
          return contained;
        };
      }
    }
    let result = false;
    let nodeOffset = 0;
    const roots = this._roots;
    for (let i = 0, l = roots.length; i < l; i++) {
      const root = roots[i];
      result = shapecast(this, i, intersectsBounds, intersectsRange, boundsTraverseOrder, nodeOffset);
      if (result) {
        break;
      }
      nodeOffset += root.byteLength / BYTES_PER_NODE;
    }
    return result;
  }
  /**
   * Simultaneously traverses two BVH structures to find intersecting primitive pairs. Returns
   * `true` as soon as any intersection is reported. Both trees are traversed depth-first with
   * alternating descent. `matrixToLocal` transforms `otherBvh` into the local space of this BVH.
   *
   * @param {BVH} otherBvh
   * @param {Matrix4} matrixToLocal
   * @param {Object} callbacks
   * @param {IntersectsRangesCallback} callbacks.intersectsRanges
   * @returns {boolean}
   */
  bvhcast(otherBvh, matrixToLocal, callbacks) {
    let { intersectsRanges } = callbacks;
    return bvhcast(this, otherBvh, matrixToLocal, intersectsRanges);
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/GeometryBVH.js
import { Box3 as Box34 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/BufferUtils.js
function isSharedArrayBufferSupported() {
  return typeof SharedArrayBuffer !== "undefined";
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/geometryUtils.js
import { BufferAttribute } from "three";
function getVertexCount(geo) {
  return geo.index ? geo.index.count : geo.attributes.position.count;
}
function getTriCount(geo) {
  return getVertexCount(geo) / 3;
}
function getIndexArray(vertexCount, BufferConstructor = ArrayBuffer) {
  if (vertexCount > 65535) {
    return new Uint32Array(new BufferConstructor(4 * vertexCount));
  } else {
    return new Uint16Array(new BufferConstructor(2 * vertexCount));
  }
}
function ensureIndex(geo, options) {
  if (!geo.index) {
    const vertexCount = geo.attributes.position.count;
    const BufferConstructor = options.useSharedArrayBuffer ? SharedArrayBuffer : ArrayBuffer;
    const index = getIndexArray(vertexCount, BufferConstructor);
    geo.setIndex(new BufferAttribute(index, 1));
    for (let i = 0; i < vertexCount; i++) {
      index[i] = i;
    }
  }
}
function getFullPrimitiveRange(geo, range, stride) {
  const primitiveCount = getVertexCount(geo) / stride;
  const drawRange = range ? range : geo.drawRange;
  const start = drawRange.start / stride;
  const end = (drawRange.start + drawRange.count) / stride;
  const offset = Math.max(0, start);
  const count = Math.min(primitiveCount, end) - offset;
  return {
    offset: Math.floor(offset),
    count: Math.floor(count)
  };
}
function getPrimitiveGroupRanges(geo, stride) {
  return geo.groups.map((group) => ({
    offset: group.start / stride,
    count: group.count / stride
  }));
}
function getRootPrimitiveRanges(geo, range, stride) {
  const drawRange = getFullPrimitiveRange(geo, range, stride);
  const primitiveRanges = getPrimitiveGroupRanges(geo, stride);
  if (!primitiveRanges.length) {
    return [drawRange];
  }
  const ranges = [];
  const drawRangeStart = drawRange.offset;
  const drawRangeEnd = drawRange.offset + drawRange.count;
  const primitiveCount = getVertexCount(geo) / stride;
  const events = [];
  for (const group of primitiveRanges) {
    const { offset, count } = group;
    const groupStart = offset;
    const groupCount = isFinite(count) ? count : primitiveCount - offset;
    const groupEnd = offset + groupCount;
    if (groupStart < drawRangeEnd && groupEnd > drawRangeStart) {
      events.push({ pos: Math.max(drawRangeStart, groupStart), isStart: true });
      events.push({ pos: Math.min(drawRangeEnd, groupEnd), isStart: false });
    }
  }
  events.sort((a, b) => {
    if (a.pos !== b.pos) {
      return a.pos - b.pos;
    } else {
      return a.type === "end" ? -1 : 1;
    }
  });
  let activeGroups = 0;
  let lastPos = null;
  for (const event of events) {
    const newPos = event.pos;
    if (activeGroups !== 0 && newPos !== lastPos) {
      ranges.push({
        offset: lastPos,
        count: newPos - lastPos
      });
    }
    activeGroups += event.isStart ? 1 : -1;
    lastPos = newPos;
  }
  return ranges;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/GeometryBVH.js
function generateIndirectBuffer(ranges, useSharedArrayBuffer) {
  const lastRange = ranges[ranges.length - 1];
  const useUint32 = lastRange.offset + lastRange.count > 2 ** 16;
  const length = ranges.reduce((acc, val) => acc + val.count, 0);
  const byteCount = useUint32 ? 4 : 2;
  const buffer = useSharedArrayBuffer ? new SharedArrayBuffer(length * byteCount) : new ArrayBuffer(length * byteCount);
  const indirectBuffer = useUint32 ? new Uint32Array(buffer) : new Uint16Array(buffer);
  let index = 0;
  for (let r = 0; r < ranges.length; r++) {
    const { offset, count } = ranges[r];
    for (let i = 0; i < count; i++) {
      indirectBuffer[index + i] = offset + i;
    }
    index += count;
  }
  return indirectBuffer;
}
var GeometryBVH = class extends BVH {
  /**
   * Whether the BVH was built in indirect mode.
   * @type {boolean}
   * @readonly
   */
  get indirect() {
    return !!this._indirectBuffer;
  }
  get primitiveStride() {
    return null;
  }
  get primitiveBufferStride() {
    return this.indirect ? 1 : this.primitiveStride;
  }
  set primitiveBufferStride(v) {
  }
  get primitiveBuffer() {
    return this.indirect ? this._indirectBuffer : this.geometry.index.array;
  }
  set primitiveBuffer(v) {
  }
  constructor(geometry, options = {}) {
    if (!geometry.isBufferGeometry) {
      throw new Error("BVH: Only BufferGeometries are supported.");
    } else if (geometry.index && geometry.index.isInterleavedBufferAttribute) {
      throw new Error("BVH: InterleavedBufferAttribute is not supported for the index attribute.");
    }
    if (options.useSharedArrayBuffer && !isSharedArrayBufferSupported()) {
      throw new Error("BVH: SharedArrayBuffer is not available.");
    }
    super();
    this.geometry = geometry;
    this.resolvePrimitiveIndex = options.indirect ? (i) => this._indirectBuffer[i] : (i) => i;
    this.primitiveBuffer = null;
    this.primitiveBufferStride = null;
    this._indirectBuffer = null;
    options = {
      ...DEFAULT_OPTIONS,
      ...options
    };
    if (!options[SKIP_GENERATION]) {
      this.init(options);
    }
  }
  init(options) {
    const { geometry, primitiveStride } = this;
    if (options.indirect) {
      const ranges = getRootPrimitiveRanges(geometry, options.range, primitiveStride);
      const indirectBuffer = generateIndirectBuffer(ranges, options.useSharedArrayBuffer);
      this._indirectBuffer = indirectBuffer;
    } else {
      ensureIndex(geometry, options);
    }
    super.init(options);
    if (!geometry.boundingBox && options.setBoundingBox) {
      geometry.boundingBox = this.getBoundingBox(new Box34());
    }
  }
  // Abstract methods to be implemented by subclasses
  getRootRanges(range) {
    if (this.indirect) {
      return [{ offset: 0, count: this._indirectBuffer.length }];
    } else {
      return getRootPrimitiveRanges(this.geometry, range, this.primitiveStride);
    }
  }
  raycastObject3D() {
    throw new Error("BVH: raycastObject3D() not implemented");
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/MeshBVH.js
import { BufferAttribute as BufferAttribute2, FrontSide, Ray, Vector3 as Vector310, Matrix4 as Matrix47 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/OrientedBox.js
import { Vector3 as Vector34, Matrix4 as Matrix42, Line3 as Line33 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/SeparatingAxisBounds.js
import { Vector3 } from "three";
var SeparatingAxisBounds = class {
  constructor() {
    this.min = Infinity;
    this.max = -Infinity;
  }
  setFromPointsField(points, field) {
    let min = Infinity;
    let max = -Infinity;
    for (let i = 0, l = points.length; i < l; i++) {
      const p = points[i];
      const val = p[field];
      min = val < min ? val : min;
      max = val > max ? val : max;
    }
    this.min = min;
    this.max = max;
  }
  setFromPoints(axis, points) {
    let min = Infinity;
    let max = -Infinity;
    for (let i = 0, l = points.length; i < l; i++) {
      const p = points[i];
      const val = axis.dot(p);
      min = val < min ? val : min;
      max = val > max ? val : max;
    }
    this.min = min;
    this.max = max;
  }
  isSeparated(other) {
    return this.min > other.max || other.min > this.max;
  }
};
SeparatingAxisBounds.prototype.setFromBox = /* @__PURE__ */ (function() {
  const p = /* @__PURE__ */ new Vector3();
  return function setFromBox(axis, box) {
    const boxMin = box.min;
    const boxMax = box.max;
    let min = Infinity;
    let max = -Infinity;
    for (let x = 0; x <= 1; x++) {
      for (let y = 0; y <= 1; y++) {
        for (let z = 0; z <= 1; z++) {
          p.x = boxMin.x * x + boxMax.x * (1 - x);
          p.y = boxMin.y * y + boxMax.y * (1 - y);
          p.z = boxMin.z * z + boxMax.z * (1 - z);
          const val = axis.dot(p);
          min = Math.min(val, min);
          max = Math.max(val, max);
        }
      }
    }
    this.min = min;
    this.max = max;
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/ExtendedTriangle.js
import { Triangle, Vector3 as Vector33, Vector2 as Vector22, Line3 as Line32, Plane as Plane2 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/MathUtilities.js
import { Vector3 as Vector32, Vector2, Plane, Line3 } from "three";
var closestPointLineToLine = /* @__PURE__ */ (function() {
  const dir1 = /* @__PURE__ */ new Vector32();
  const dir2 = /* @__PURE__ */ new Vector32();
  const v02 = /* @__PURE__ */ new Vector32();
  return function closestPointLineToLine2(l1, l2, result) {
    const v0 = l1.start;
    const v10 = dir1;
    const v2 = l2.start;
    const v32 = dir2;
    v02.subVectors(v0, v2);
    dir1.subVectors(l1.end, l1.start);
    dir2.subVectors(l2.end, l2.start);
    const d0232 = v02.dot(v32);
    const d3210 = v32.dot(v10);
    const d3232 = v32.dot(v32);
    const d0210 = v02.dot(v10);
    const d1010 = v10.dot(v10);
    const denom = d1010 * d3232 - d3210 * d3210;
    let d, d2;
    if (denom !== 0) {
      d = (d0232 * d3210 - d0210 * d3232) / denom;
    } else {
      d = 0;
    }
    d2 = (d0232 + d * d3210) / d3232;
    result.x = d;
    result.y = d2;
  };
})();
var closestPointsSegmentToSegment = /* @__PURE__ */ (function() {
  const paramResult = /* @__PURE__ */ new Vector2();
  const temp14 = /* @__PURE__ */ new Vector32();
  const temp23 = /* @__PURE__ */ new Vector32();
  return function closestPointsSegmentToSegment2(l1, l2, target1, target2) {
    closestPointLineToLine(l1, l2, paramResult);
    let d = paramResult.x;
    let d2 = paramResult.y;
    if (d >= 0 && d <= 1 && d2 >= 0 && d2 <= 1) {
      l1.at(d, target1);
      l2.at(d2, target2);
      return;
    } else if (d >= 0 && d <= 1) {
      if (d2 < 0) {
        l2.at(0, target2);
      } else {
        l2.at(1, target2);
      }
      l1.closestPointToPoint(target2, true, target1);
      return;
    } else if (d2 >= 0 && d2 <= 1) {
      if (d < 0) {
        l1.at(0, target1);
      } else {
        l1.at(1, target1);
      }
      l2.closestPointToPoint(target1, true, target2);
      return;
    } else {
      let p;
      if (d < 0) {
        p = l1.start;
      } else {
        p = l1.end;
      }
      let p2;
      if (d2 < 0) {
        p2 = l2.start;
      } else {
        p2 = l2.end;
      }
      const closestPoint = temp14;
      const closestPoint2 = temp23;
      l1.closestPointToPoint(p2, true, temp14);
      l2.closestPointToPoint(p, true, temp23);
      if (closestPoint.distanceToSquared(p2) <= closestPoint2.distanceToSquared(p)) {
        target1.copy(closestPoint);
        target2.copy(p2);
        return;
      } else {
        target1.copy(p);
        target2.copy(closestPoint2);
        return;
      }
    }
  };
})();
var sphereIntersectTriangle = /* @__PURE__ */ (function() {
  const closestPointTemp = /* @__PURE__ */ new Vector32();
  const projectedPointTemp = /* @__PURE__ */ new Vector32();
  const planeTemp = /* @__PURE__ */ new Plane();
  const lineTemp = /* @__PURE__ */ new Line3();
  return function sphereIntersectTriangle2(sphere, triangle4) {
    const { radius, center } = sphere;
    const { a, b, c } = triangle4;
    lineTemp.start = a;
    lineTemp.end = b;
    const closestPoint1 = lineTemp.closestPointToPoint(center, true, closestPointTemp);
    if (closestPoint1.distanceTo(center) <= radius) return true;
    lineTemp.start = a;
    lineTemp.end = c;
    const closestPoint2 = lineTemp.closestPointToPoint(center, true, closestPointTemp);
    if (closestPoint2.distanceTo(center) <= radius) return true;
    lineTemp.start = b;
    lineTemp.end = c;
    const closestPoint3 = lineTemp.closestPointToPoint(center, true, closestPointTemp);
    if (closestPoint3.distanceTo(center) <= radius) return true;
    const plane = triangle4.getPlane(planeTemp);
    const dp = Math.abs(plane.distanceToPoint(center));
    if (dp <= radius) {
      const pp = plane.projectPoint(center, projectedPointTemp);
      const cp = triangle4.containsPoint(pp);
      if (cp) return true;
    }
    return false;
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/ExtendedTriangle.js
var componentKeys = ["x", "y", "z"];
var ZERO_EPSILON = 1e-15;
var ZERO_EPSILON_SQR = ZERO_EPSILON * ZERO_EPSILON;
function isNearZero(value) {
  return Math.abs(value) < ZERO_EPSILON;
}
var ExtendedTriangle = class extends Triangle {
  constructor(...args) {
    super(...args);
    this.isExtendedTriangle = true;
    this.satAxes = new Array(4).fill().map(() => new Vector33());
    this.satBounds = new Array(4).fill().map(() => new SeparatingAxisBounds());
    this.points = [this.a, this.b, this.c];
    this.plane = new Plane2();
    this.isDegenerateIntoSegment = false;
    this.isDegenerateIntoPoint = false;
    this.degenerateSegment = new Line32();
    this.needsUpdate = true;
  }
  /**
   * Returns whether the triangle intersects the given sphere.
   * @param {Sphere} sphere
   * @returns {boolean}
   */
  intersectsSphere(sphere) {
    return sphereIntersectTriangle(sphere, this);
  }
  update() {
    const a = this.a;
    const b = this.b;
    const c = this.c;
    const points = this.points;
    const satAxes = this.satAxes;
    const satBounds = this.satBounds;
    const axis0 = satAxes[0];
    const sab0 = satBounds[0];
    this.getNormal(axis0);
    sab0.setFromPoints(axis0, points);
    const axis1 = satAxes[1];
    const sab1 = satBounds[1];
    axis1.subVectors(a, b);
    sab1.setFromPoints(axis1, points);
    const axis2 = satAxes[2];
    const sab2 = satBounds[2];
    axis2.subVectors(b, c);
    sab2.setFromPoints(axis2, points);
    const axis3 = satAxes[3];
    const sab3 = satBounds[3];
    axis3.subVectors(c, a);
    sab3.setFromPoints(axis3, points);
    const lengthAB = axis1.length();
    const lengthBC = axis2.length();
    const lengthCA = axis3.length();
    this.isDegenerateIntoPoint = false;
    this.isDegenerateIntoSegment = false;
    if (lengthAB < ZERO_EPSILON) {
      if (lengthBC < ZERO_EPSILON || lengthCA < ZERO_EPSILON) {
        this.isDegenerateIntoPoint = true;
      } else {
        this.isDegenerateIntoSegment = true;
        this.degenerateSegment.start.copy(a);
        this.degenerateSegment.end.copy(c);
      }
    } else if (lengthBC < ZERO_EPSILON) {
      if (lengthCA < ZERO_EPSILON) {
        this.isDegenerateIntoPoint = true;
      } else {
        this.isDegenerateIntoSegment = true;
        this.degenerateSegment.start.copy(b);
        this.degenerateSegment.end.copy(a);
      }
    } else if (lengthCA < ZERO_EPSILON) {
      this.isDegenerateIntoSegment = true;
      this.degenerateSegment.start.copy(c);
      this.degenerateSegment.end.copy(b);
    }
    this.plane.setFromNormalAndCoplanarPoint(axis0, a);
    this.needsUpdate = false;
  }
};
ExtendedTriangle.prototype.closestPointToSegment = /* @__PURE__ */ (function() {
  const point1 = /* @__PURE__ */ new Vector33();
  const point2 = /* @__PURE__ */ new Vector33();
  const edge = /* @__PURE__ */ new Line32();
  return function distanceToSegment(segment, target1 = null, target2 = null) {
    if (this.needsUpdate) {
      this.update();
    }
    const { start, end } = segment;
    const points = this.points;
    let distSq;
    let closestDistanceSq = Infinity;
    const startDist = this.plane.distanceToPoint(start);
    const endDist = this.plane.distanceToPoint(end);
    if (startDist * endDist < 0 && this.plane.intersectLine(segment, point1) !== null && this.containsPoint(point1)) {
      if (target1) target1.copy(point1);
      if (target2) target2.copy(point1);
      return 0;
    }
    for (let i = 0; i < 3; i++) {
      const nexti = (i + 1) % 3;
      edge.start.copy(points[i]);
      edge.end.copy(points[nexti]);
      closestPointsSegmentToSegment(edge, segment, point1, point2);
      distSq = point1.distanceToSquared(point2);
      if (distSq < closestDistanceSq) {
        closestDistanceSq = distSq;
        if (target1) target1.copy(point1);
        if (target2) target2.copy(point2);
      }
    }
    this.closestPointToPoint(start, point1);
    distSq = start.distanceToSquared(point1);
    if (distSq < closestDistanceSq) {
      closestDistanceSq = distSq;
      if (target1) target1.copy(point1);
      if (target2) target2.copy(start);
    }
    this.closestPointToPoint(end, point1);
    distSq = end.distanceToSquared(point1);
    if (distSq < closestDistanceSq) {
      closestDistanceSq = distSq;
      if (target1) target1.copy(point1);
      if (target2) target2.copy(end);
    }
    return Math.sqrt(closestDistanceSq);
  };
})();
ExtendedTriangle.prototype.intersectsTriangle = /* @__PURE__ */ (function() {
  const saTri2 = /* @__PURE__ */ new ExtendedTriangle();
  const cachedSatBounds = /* @__PURE__ */ new SeparatingAxisBounds();
  const cachedSatBounds2 = /* @__PURE__ */ new SeparatingAxisBounds();
  const tmpVec = /* @__PURE__ */ new Vector33();
  const dir1 = /* @__PURE__ */ new Vector33();
  const dir2 = /* @__PURE__ */ new Vector33();
  const tempDir = /* @__PURE__ */ new Vector33();
  const edge1 = /* @__PURE__ */ new Line32();
  const edge2 = /* @__PURE__ */ new Line32();
  const tempPoint = /* @__PURE__ */ new Vector33();
  const bounds1 = /* @__PURE__ */ new Vector22();
  const bounds2 = /* @__PURE__ */ new Vector22();
  function coplanarIntersectsTriangle(self, other, target, suppressLog) {
    const planeNormal = tmpVec;
    if (!self.isDegenerateIntoPoint && !self.isDegenerateIntoSegment) {
      planeNormal.copy(self.plane.normal);
    } else {
      planeNormal.copy(other.plane.normal);
    }
    const satBounds1 = self.satBounds;
    const satAxes1 = self.satAxes;
    for (let i = 1; i < 4; i++) {
      const sb = satBounds1[i];
      const sa = satAxes1[i];
      cachedSatBounds.setFromPoints(sa, other.points);
      if (sb.isSeparated(cachedSatBounds)) return false;
      tempDir.copy(planeNormal).cross(sa);
      cachedSatBounds.setFromPoints(tempDir, self.points);
      cachedSatBounds2.setFromPoints(tempDir, other.points);
      if (cachedSatBounds.isSeparated(cachedSatBounds2)) return false;
    }
    const satBounds2 = other.satBounds;
    const satAxes2 = other.satAxes;
    for (let i = 1; i < 4; i++) {
      const sb = satBounds2[i];
      const sa = satAxes2[i];
      cachedSatBounds.setFromPoints(sa, self.points);
      if (sb.isSeparated(cachedSatBounds)) return false;
      tempDir.crossVectors(planeNormal, sa);
      cachedSatBounds.setFromPoints(tempDir, self.points);
      cachedSatBounds2.setFromPoints(tempDir, other.points);
      if (cachedSatBounds.isSeparated(cachedSatBounds2)) return false;
    }
    if (target) {
      if (!suppressLog) {
        console.warn("ExtendedTriangle.intersectsTriangle: Triangles are coplanar which does not support an output edge. Setting edge to 0, 0, 0.");
      }
      target.start.set(0, 0, 0);
      target.end.set(0, 0, 0);
    }
    return true;
  }
  function findSingleBounds(a, b, c, aProj, bProj, cProj, aDist, bDist, cDist, bounds, edge) {
    let t = aDist / (aDist - bDist);
    bounds.x = aProj + (bProj - aProj) * t;
    edge.start.subVectors(b, a).multiplyScalar(t).add(a);
    t = aDist / (aDist - cDist);
    bounds.y = aProj + (cProj - aProj) * t;
    edge.end.subVectors(c, a).multiplyScalar(t).add(a);
  }
  function findIntersectionLineBounds(self, aProj, bProj, cProj, abDist, acDist, aDist, bDist, cDist, bounds, edge) {
    if (abDist > 0) {
      findSingleBounds(self.c, self.a, self.b, cProj, aProj, bProj, cDist, aDist, bDist, bounds, edge);
    } else if (acDist > 0) {
      findSingleBounds(self.b, self.a, self.c, bProj, aProj, cProj, bDist, aDist, cDist, bounds, edge);
    } else if (bDist * cDist > 0 || aDist != 0) {
      findSingleBounds(self.a, self.b, self.c, aProj, bProj, cProj, aDist, bDist, cDist, bounds, edge);
    } else if (bDist != 0) {
      findSingleBounds(self.b, self.a, self.c, bProj, aProj, cProj, bDist, aDist, cDist, bounds, edge);
    } else if (cDist != 0) {
      findSingleBounds(self.c, self.a, self.b, cProj, aProj, bProj, cDist, aDist, bDist, bounds, edge);
    } else {
      return true;
    }
    return false;
  }
  function intersectTriangleSegment(triangle4, degenerateTriangle, target, suppressLog) {
    const segment = degenerateTriangle.degenerateSegment;
    const startDist = triangle4.plane.distanceToPoint(segment.start);
    const endDist = triangle4.plane.distanceToPoint(segment.end);
    if (isNearZero(startDist)) {
      if (isNearZero(endDist)) {
        return coplanarIntersectsTriangle(triangle4, degenerateTriangle, target, suppressLog);
      } else {
        if (target) {
          target.start.copy(segment.start);
          target.end.copy(segment.start);
        }
        return triangle4.containsPoint(segment.start);
      }
    } else if (isNearZero(endDist)) {
      if (target) {
        target.start.copy(segment.end);
        target.end.copy(segment.end);
      }
      return triangle4.containsPoint(segment.end);
    } else {
      if (triangle4.plane.intersectLine(segment, tmpVec) != null) {
        if (target) {
          target.start.copy(tmpVec);
          target.end.copy(tmpVec);
        }
        return triangle4.containsPoint(tmpVec);
      } else {
        return false;
      }
    }
  }
  function intersectTrianglePoint(triangle4, degenerateTriangle, target) {
    const point = degenerateTriangle.a;
    if (isNearZero(triangle4.plane.distanceToPoint(point)) && triangle4.containsPoint(point)) {
      if (target) {
        target.start.copy(point);
        target.end.copy(point);
      }
      return true;
    } else {
      return false;
    }
  }
  function intersectSegmentPoint(segmentTri, pointTri, target) {
    const segment = segmentTri.degenerateSegment;
    const point = pointTri.a;
    segment.closestPointToPoint(point, true, tmpVec);
    if (point.distanceToSquared(tmpVec) < ZERO_EPSILON_SQR) {
      if (target) {
        target.start.copy(point);
        target.end.copy(point);
      }
      return true;
    } else {
      return false;
    }
  }
  function handleDegenerateCases(self, other, target, suppressLog) {
    if (self.isDegenerateIntoSegment) {
      if (other.isDegenerateIntoSegment) {
        const segment1 = self.degenerateSegment;
        const segment2 = other.degenerateSegment;
        const delta1 = dir1;
        const delta2 = dir2;
        segment1.delta(delta1);
        segment2.delta(delta2);
        const startDelta = tmpVec.subVectors(segment2.start, segment1.start);
        const denom = delta1.x * delta2.y - delta1.y * delta2.x;
        if (isNearZero(denom)) {
          return false;
        }
        const t = (startDelta.x * delta2.y - startDelta.y * delta2.x) / denom;
        const u = -(delta1.x * startDelta.y - delta1.y * startDelta.x) / denom;
        if (t < 0 || t > 1 || u < 0 || u > 1) {
          return false;
        }
        const z1 = segment1.start.z + delta1.z * t;
        const z2 = segment2.start.z + delta2.z * u;
        if (isNearZero(z1 - z2)) {
          if (target) {
            target.start.copy(segment1.start).addScaledVector(delta1, t);
            target.end.copy(segment1.start).addScaledVector(delta1, t);
          }
          return true;
        } else {
          return false;
        }
      } else if (other.isDegenerateIntoPoint) {
        return intersectSegmentPoint(self, other, target);
      } else {
        return intersectTriangleSegment(other, self, target, suppressLog);
      }
    } else if (self.isDegenerateIntoPoint) {
      if (other.isDegenerateIntoPoint) {
        if (other.a.distanceToSquared(self.a) < ZERO_EPSILON_SQR) {
          if (target) {
            target.start.copy(self.a);
            target.end.copy(self.a);
          }
          return true;
        } else {
          return false;
        }
      } else if (other.isDegenerateIntoSegment) {
        return intersectSegmentPoint(other, self, target);
      } else {
        return intersectTrianglePoint(other, self, target);
      }
    } else {
      if (other.isDegenerateIntoPoint) {
        return intersectTrianglePoint(self, other, target);
      } else if (other.isDegenerateIntoSegment) {
        return intersectTriangleSegment(self, other, target, suppressLog);
      }
    }
  }
  return function intersectsTriangle(other, target = null, suppressLog = false) {
    if (this.needsUpdate) {
      this.update();
    }
    if (!other.isExtendedTriangle) {
      saTri2.copy(other);
      saTri2.update();
      other = saTri2;
    } else if (other.needsUpdate) {
      other.update();
    }
    const res = handleDegenerateCases(this, other, target, suppressLog);
    if (res !== void 0) {
      return res;
    }
    const plane1 = this.plane;
    const plane2 = other.plane;
    let a1Dist = plane2.distanceToPoint(this.a);
    let b1Dist = plane2.distanceToPoint(this.b);
    let c1Dist = plane2.distanceToPoint(this.c);
    if (isNearZero(a1Dist))
      a1Dist = 0;
    if (isNearZero(b1Dist))
      b1Dist = 0;
    if (isNearZero(c1Dist))
      c1Dist = 0;
    const a1b1Dist = a1Dist * b1Dist;
    const a1c1Dist = a1Dist * c1Dist;
    if (a1b1Dist > 0 && a1c1Dist > 0) {
      return false;
    }
    let a2Dist = plane1.distanceToPoint(other.a);
    let b2Dist = plane1.distanceToPoint(other.b);
    let c2Dist = plane1.distanceToPoint(other.c);
    if (isNearZero(a2Dist))
      a2Dist = 0;
    if (isNearZero(b2Dist))
      b2Dist = 0;
    if (isNearZero(c2Dist))
      c2Dist = 0;
    const a2b2Dist = a2Dist * b2Dist;
    const a2c2Dist = a2Dist * c2Dist;
    if (a2b2Dist > 0 && a2c2Dist > 0) {
      return false;
    }
    dir1.copy(plane1.normal);
    dir2.copy(plane2.normal);
    const intersectionLine = dir1.cross(dir2);
    let componentIndex = 0;
    let maxComponent = Math.abs(intersectionLine.x);
    const comp1 = Math.abs(intersectionLine.y);
    if (comp1 > maxComponent) {
      maxComponent = comp1;
      componentIndex = 1;
    }
    const comp2 = Math.abs(intersectionLine.z);
    if (comp2 > maxComponent) {
      componentIndex = 2;
    }
    const key = componentKeys[componentIndex];
    const a1Proj = this.a[key];
    const b1Proj = this.b[key];
    const c1Proj = this.c[key];
    const a2Proj = other.a[key];
    const b2Proj = other.b[key];
    const c2Proj = other.c[key];
    if (findIntersectionLineBounds(this, a1Proj, b1Proj, c1Proj, a1b1Dist, a1c1Dist, a1Dist, b1Dist, c1Dist, bounds1, edge1)) {
      return coplanarIntersectsTriangle(this, other, target, suppressLog);
    }
    if (findIntersectionLineBounds(other, a2Proj, b2Proj, c2Proj, a2b2Dist, a2c2Dist, a2Dist, b2Dist, c2Dist, bounds2, edge2)) {
      return coplanarIntersectsTriangle(this, other, target, suppressLog);
    }
    if (bounds1.y < bounds1.x) {
      const tmp = bounds1.y;
      bounds1.y = bounds1.x;
      bounds1.x = tmp;
      tempPoint.copy(edge1.start);
      edge1.start.copy(edge1.end);
      edge1.end.copy(tempPoint);
    }
    if (bounds2.y < bounds2.x) {
      const tmp = bounds2.y;
      bounds2.y = bounds2.x;
      bounds2.x = tmp;
      tempPoint.copy(edge2.start);
      edge2.start.copy(edge2.end);
      edge2.end.copy(tempPoint);
    }
    if (bounds1.y < bounds2.x || bounds2.y < bounds1.x) {
      return false;
    }
    if (target) {
      if (bounds2.x > bounds1.x) {
        target.start.copy(edge2.start);
      } else {
        target.start.copy(edge1.start);
      }
      if (bounds2.y < bounds1.y) {
        target.end.copy(edge2.end);
      } else {
        target.end.copy(edge1.end);
      }
    }
    return true;
  };
})();
ExtendedTriangle.prototype.distanceToPoint = /* @__PURE__ */ (function() {
  const target = /* @__PURE__ */ new Vector33();
  return function distanceToPoint(point) {
    this.closestPointToPoint(point, target);
    return point.distanceTo(target);
  };
})();
ExtendedTriangle.prototype.distanceToTriangle = /* @__PURE__ */ (function() {
  const point = /* @__PURE__ */ new Vector33();
  const point2 = /* @__PURE__ */ new Vector33();
  const cornerFields = ["a", "b", "c"];
  const line1 = /* @__PURE__ */ new Line32();
  const line2 = /* @__PURE__ */ new Line32();
  return function distanceToTriangle(other, target1 = null, target2 = null) {
    const lineTarget = target1 || target2 ? line1 : null;
    if (this.intersectsTriangle(other, lineTarget, true)) {
      if (target1 || target2) {
        if (target1) lineTarget.getCenter(target1);
        if (target2) lineTarget.getCenter(target2);
      }
      return 0;
    }
    let closestDistanceSq = Infinity;
    for (let i = 0; i < 3; i++) {
      let dist;
      const field = cornerFields[i];
      const otherVec = other[field];
      this.closestPointToPoint(otherVec, point);
      dist = otherVec.distanceToSquared(point);
      if (dist < closestDistanceSq) {
        closestDistanceSq = dist;
        if (target1) target1.copy(point);
        if (target2) target2.copy(otherVec);
      }
      const thisVec = this[field];
      other.closestPointToPoint(thisVec, point);
      dist = thisVec.distanceToSquared(point);
      if (dist < closestDistanceSq) {
        closestDistanceSq = dist;
        if (target1) target1.copy(thisVec);
        if (target2) target2.copy(point);
      }
    }
    for (let i = 0; i < 3; i++) {
      const f11 = cornerFields[i];
      const f12 = cornerFields[(i + 1) % 3];
      line1.set(this[f11], this[f12]);
      for (let i2 = 0; i2 < 3; i2++) {
        const f21 = cornerFields[i2];
        const f22 = cornerFields[(i2 + 1) % 3];
        line2.set(other[f21], other[f22]);
        closestPointsSegmentToSegment(line1, line2, point, point2);
        const dist = point.distanceToSquared(point2);
        if (dist < closestDistanceSq) {
          closestDistanceSq = dist;
          if (target1) target1.copy(point);
          if (target2) target2.copy(point2);
        }
      }
    }
    return Math.sqrt(closestDistanceSq);
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/OrientedBox.js
var OrientedBox = class {
  constructor(min, max, matrix) {
    this.isOrientedBox = true;
    this.min = new Vector34();
    this.max = new Vector34();
    this.matrix = new Matrix42();
    this.invMatrix = new Matrix42();
    this.points = new Array(8).fill().map(() => new Vector34());
    this.satAxes = new Array(3).fill().map(() => new Vector34());
    this.satBounds = new Array(3).fill().map(() => new SeparatingAxisBounds());
    this.alignedSatBounds = new Array(3).fill().map(() => new SeparatingAxisBounds());
    this.needsUpdate = false;
    if (min) this.min.copy(min);
    if (max) this.max.copy(max);
    if (matrix) this.matrix.copy(matrix);
  }
  /**
   * Sets the oriented box parameters.
   * @param {Vector3} min
   * @param {Vector3} max
   * @param {Matrix4} matrix
   */
  set(min, max, matrix) {
    this.min.copy(min);
    this.max.copy(max);
    this.matrix.copy(matrix);
    this.needsUpdate = true;
  }
  copy(other) {
    this.min.copy(other.min);
    this.max.copy(other.max);
    this.matrix.copy(other.matrix);
    this.needsUpdate = true;
  }
};
OrientedBox.prototype.update = /* @__PURE__ */ (function() {
  return function update() {
    const matrix = this.matrix;
    const min = this.min;
    const max = this.max;
    const points = this.points;
    for (let x = 0; x <= 1; x++) {
      for (let y = 0; y <= 1; y++) {
        for (let z = 0; z <= 1; z++) {
          const i = (1 << 0) * x | (1 << 1) * y | (1 << 2) * z;
          const v = points[i];
          v.x = x ? max.x : min.x;
          v.y = y ? max.y : min.y;
          v.z = z ? max.z : min.z;
          v.applyMatrix4(matrix);
        }
      }
    }
    const satBounds = this.satBounds;
    const satAxes = this.satAxes;
    const minVec = points[0];
    for (let i = 0; i < 3; i++) {
      const axis = satAxes[i];
      const sb = satBounds[i];
      const index = 1 << i;
      const pi = points[index];
      axis.subVectors(minVec, pi);
      sb.setFromPoints(axis, points);
    }
    const alignedSatBounds = this.alignedSatBounds;
    alignedSatBounds[0].setFromPointsField(points, "x");
    alignedSatBounds[1].setFromPointsField(points, "y");
    alignedSatBounds[2].setFromPointsField(points, "z");
    this.invMatrix.copy(this.matrix).invert();
    this.needsUpdate = false;
  };
})();
OrientedBox.prototype.intersectsBox = /* @__PURE__ */ (function() {
  const aabbBounds = /* @__PURE__ */ new SeparatingAxisBounds();
  return function intersectsBox(box) {
    if (this.needsUpdate) {
      this.update();
    }
    const min = box.min;
    const max = box.max;
    const satBounds = this.satBounds;
    const satAxes = this.satAxes;
    const alignedSatBounds = this.alignedSatBounds;
    aabbBounds.min = min.x;
    aabbBounds.max = max.x;
    if (alignedSatBounds[0].isSeparated(aabbBounds)) return false;
    aabbBounds.min = min.y;
    aabbBounds.max = max.y;
    if (alignedSatBounds[1].isSeparated(aabbBounds)) return false;
    aabbBounds.min = min.z;
    aabbBounds.max = max.z;
    if (alignedSatBounds[2].isSeparated(aabbBounds)) return false;
    for (let i = 0; i < 3; i++) {
      const axis = satAxes[i];
      const sb = satBounds[i];
      aabbBounds.setFromBox(axis, box);
      if (sb.isSeparated(aabbBounds)) return false;
    }
    return true;
  };
})();
OrientedBox.prototype.intersectsTriangle = /* @__PURE__ */ (function() {
  const saTri = /* @__PURE__ */ new ExtendedTriangle();
  const pointsArr = /* @__PURE__ */ new Array(3);
  const cachedSatBounds = /* @__PURE__ */ new SeparatingAxisBounds();
  const cachedSatBounds2 = /* @__PURE__ */ new SeparatingAxisBounds();
  const cachedAxis = /* @__PURE__ */ new Vector34();
  return function intersectsTriangle(triangle4) {
    if (this.needsUpdate) {
      this.update();
    }
    if (!triangle4.isExtendedTriangle) {
      saTri.copy(triangle4);
      saTri.update();
      triangle4 = saTri;
    } else if (triangle4.needsUpdate) {
      triangle4.update();
    }
    const satBounds = this.satBounds;
    const satAxes = this.satAxes;
    pointsArr[0] = triangle4.a;
    pointsArr[1] = triangle4.b;
    pointsArr[2] = triangle4.c;
    for (let i = 0; i < 3; i++) {
      const sb = satBounds[i];
      const sa = satAxes[i];
      cachedSatBounds.setFromPoints(sa, pointsArr);
      if (sb.isSeparated(cachedSatBounds)) return false;
    }
    const triSatBounds = triangle4.satBounds;
    const triSatAxes = triangle4.satAxes;
    const points = this.points;
    for (let i = 0; i < 3; i++) {
      const sb = triSatBounds[i];
      const sa = triSatAxes[i];
      cachedSatBounds.setFromPoints(sa, points);
      if (sb.isSeparated(cachedSatBounds)) return false;
    }
    for (let i = 0; i < 3; i++) {
      const sa1 = satAxes[i];
      for (let i2 = 0; i2 < 4; i2++) {
        const sa2 = triSatAxes[i2];
        cachedAxis.crossVectors(sa1, sa2);
        cachedSatBounds.setFromPoints(cachedAxis, pointsArr);
        cachedSatBounds2.setFromPoints(cachedAxis, points);
        if (cachedSatBounds.isSeparated(cachedSatBounds2)) return false;
      }
    }
    return true;
  };
})();
OrientedBox.prototype.closestPointToPoint = /* @__PURE__ */ (function() {
  return function closestPointToPoint2(point, target1) {
    if (this.needsUpdate) {
      this.update();
    }
    target1.copy(point).applyMatrix4(this.invMatrix).clamp(this.min, this.max).applyMatrix4(this.matrix);
    return target1;
  };
})();
OrientedBox.prototype.distanceToPoint = (function() {
  const target = new Vector34();
  return function distanceToPoint(point) {
    this.closestPointToPoint(point, target);
    return point.distanceTo(target);
  };
})();
OrientedBox.prototype.distanceToBox = /* @__PURE__ */ (function() {
  const xyzFields = ["x", "y", "z"];
  const segments1 = /* @__PURE__ */ new Array(12).fill().map(() => new Line33());
  const segments2 = /* @__PURE__ */ new Array(12).fill().map(() => new Line33());
  const point1 = /* @__PURE__ */ new Vector34();
  const point2 = /* @__PURE__ */ new Vector34();
  return function distanceToBox(box, threshold = 0, target1 = null, target2 = null) {
    if (this.needsUpdate) {
      this.update();
    }
    if (this.intersectsBox(box)) {
      if (target1 || target2) {
        box.getCenter(point2);
        this.closestPointToPoint(point2, point1);
        box.closestPointToPoint(point1, point2);
        if (target1) target1.copy(point1);
        if (target2) target2.copy(point2);
      }
      return 0;
    }
    const threshold2 = threshold * threshold;
    const min = box.min;
    const max = box.max;
    const points = this.points;
    let closestDistanceSq = Infinity;
    for (let i = 0; i < 8; i++) {
      const p = points[i];
      point2.copy(p).clamp(min, max);
      const dist = p.distanceToSquared(point2);
      if (dist < closestDistanceSq) {
        closestDistanceSq = dist;
        if (target1) target1.copy(p);
        if (target2) target2.copy(point2);
        if (dist < threshold2) return Math.sqrt(dist);
      }
    }
    let count = 0;
    for (let i = 0; i < 3; i++) {
      for (let i1 = 0; i1 <= 1; i1++) {
        for (let i2 = 0; i2 <= 1; i2++) {
          const nextIndex = (i + 1) % 3;
          const nextIndex2 = (i + 2) % 3;
          const index = i1 << nextIndex | i2 << nextIndex2;
          const index2 = 1 << i | i1 << nextIndex | i2 << nextIndex2;
          const p1 = points[index];
          const p2 = points[index2];
          const line1 = segments1[count];
          line1.set(p1, p2);
          const f1 = xyzFields[i];
          const f2 = xyzFields[nextIndex];
          const f3 = xyzFields[nextIndex2];
          const line2 = segments2[count];
          const start = line2.start;
          const end = line2.end;
          start[f1] = min[f1];
          start[f2] = i1 ? min[f2] : max[f2];
          start[f3] = i2 ? min[f3] : max[f3];
          end[f1] = max[f1];
          end[f2] = i1 ? min[f2] : max[f2];
          end[f3] = i2 ? min[f3] : max[f3];
          count++;
        }
      }
    }
    for (let x = 0; x <= 1; x++) {
      for (let y = 0; y <= 1; y++) {
        for (let z = 0; z <= 1; z++) {
          point2.x = x ? max.x : min.x;
          point2.y = y ? max.y : min.y;
          point2.z = z ? max.z : min.z;
          this.closestPointToPoint(point2, point1);
          const dist = point2.distanceToSquared(point1);
          if (dist < closestDistanceSq) {
            closestDistanceSq = dist;
            if (target1) target1.copy(point1);
            if (target2) target2.copy(point2);
            if (dist < threshold2) return Math.sqrt(dist);
          }
        }
      }
    }
    for (let i = 0; i < 12; i++) {
      const l1 = segments1[i];
      for (let i2 = 0; i2 < 12; i2++) {
        const l2 = segments2[i2];
        closestPointsSegmentToSegment(l1, l2, point1, point2);
        const dist = point1.distanceToSquared(point2);
        if (dist < closestDistanceSq) {
          closestDistanceSq = dist;
          if (target1) target1.copy(point1);
          if (target2) target2.copy(point2);
          if (dist < threshold2) return Math.sqrt(dist);
        }
      }
    }
    return Math.sqrt(closestDistanceSq);
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ExtendedTrianglePool.js
var ExtendedTrianglePoolBase = class extends PrimitivePool {
  constructor() {
    super(() => new ExtendedTriangle());
  }
};
var ExtendedTrianglePool = /* @__PURE__ */ new ExtendedTrianglePoolBase();

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/closestPointToPoint.js
import { Vector3 as Vector35 } from "three";
var temp = /* @__PURE__ */ new Vector35();
var temp1 = /* @__PURE__ */ new Vector35();
function closestPointToPoint(bvh, point, target = {}, minThreshold = 0, maxThreshold = Infinity) {
  const minThresholdSq = minThreshold * minThreshold;
  const maxThresholdSq = maxThreshold * maxThreshold;
  let closestDistanceSq = Infinity;
  let closestDistanceTriIndex = null;
  bvh.shapecast(
    {
      boundsTraverseOrder: (box) => {
        temp.copy(point).clamp(box.min, box.max);
        return temp.distanceToSquared(point);
      },
      intersectsBounds: (box, isLeaf, score) => {
        return score < closestDistanceSq && score < maxThresholdSq;
      },
      intersectsTriangle: (tri, triIndex) => {
        tri.closestPointToPoint(point, temp);
        const distSq = point.distanceToSquared(temp);
        if (distSq < closestDistanceSq) {
          temp1.copy(temp);
          closestDistanceSq = distSq;
          closestDistanceTriIndex = triIndex;
        }
        if (distSq < minThresholdSq) {
          return true;
        } else {
          return false;
        }
      }
    }
  );
  if (closestDistanceSq === Infinity) return null;
  const closestDistance = Math.sqrt(closestDistanceSq);
  if (!target.point) target.point = temp1.clone();
  else target.point.copy(temp1);
  target.distance = closestDistance, target.faceIndex = closestDistanceTriIndex;
  return target;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ThreeRayIntersectUtilities.js
import { Vector3 as Vector36, Vector2 as Vector23, Triangle as Triangle2, DoubleSide, BackSide, REVISION } from "three";
var IS_GT_REVISION_169 = parseInt(REVISION) >= 169;
var IS_LT_REVISION_161 = parseInt(REVISION) <= 161;
var _vA = /* @__PURE__ */ new Vector36();
var _vB = /* @__PURE__ */ new Vector36();
var _vC = /* @__PURE__ */ new Vector36();
var _uvA = /* @__PURE__ */ new Vector23();
var _uvB = /* @__PURE__ */ new Vector23();
var _uvC = /* @__PURE__ */ new Vector23();
var _normalA = /* @__PURE__ */ new Vector36();
var _normalB = /* @__PURE__ */ new Vector36();
var _normalC = /* @__PURE__ */ new Vector36();
var _intersectionPoint = /* @__PURE__ */ new Vector36();
function checkIntersection(ray, pA, pB, pC, point, side, near, far) {
  let intersect;
  if (side === BackSide) {
    intersect = ray.intersectTriangle(pC, pB, pA, true, point);
  } else {
    intersect = ray.intersectTriangle(pA, pB, pC, side !== DoubleSide, point);
  }
  if (intersect === null) return null;
  const distance = ray.origin.distanceTo(point);
  if (distance < near || distance > far) return null;
  return {
    distance,
    point: point.clone()
  };
}
function checkBufferGeometryIntersection(ray, position, normal, uv, uv1, a, b, c, side, near, far) {
  _vA.fromBufferAttribute(position, a);
  _vB.fromBufferAttribute(position, b);
  _vC.fromBufferAttribute(position, c);
  const intersection = checkIntersection(ray, _vA, _vB, _vC, _intersectionPoint, side, near, far);
  if (intersection) {
    if (uv) {
      _uvA.fromBufferAttribute(uv, a);
      _uvB.fromBufferAttribute(uv, b);
      _uvC.fromBufferAttribute(uv, c);
      intersection.uv = new Vector23();
      const res = Triangle2.getInterpolation(_intersectionPoint, _vA, _vB, _vC, _uvA, _uvB, _uvC, intersection.uv);
      if (!IS_GT_REVISION_169) {
        intersection.uv = res;
      }
    }
    if (uv1) {
      _uvA.fromBufferAttribute(uv1, a);
      _uvB.fromBufferAttribute(uv1, b);
      _uvC.fromBufferAttribute(uv1, c);
      intersection.uv1 = new Vector23();
      const res = Triangle2.getInterpolation(_intersectionPoint, _vA, _vB, _vC, _uvA, _uvB, _uvC, intersection.uv1);
      if (!IS_GT_REVISION_169) {
        intersection.uv1 = res;
      }
      if (IS_LT_REVISION_161) {
        intersection.uv2 = intersection.uv1;
      }
    }
    if (normal) {
      _normalA.fromBufferAttribute(normal, a);
      _normalB.fromBufferAttribute(normal, b);
      _normalC.fromBufferAttribute(normal, c);
      intersection.normal = new Vector36();
      const res = Triangle2.getInterpolation(_intersectionPoint, _vA, _vB, _vC, _normalA, _normalB, _normalC, intersection.normal);
      if (intersection.normal.dot(ray.direction) > 0) {
        intersection.normal.multiplyScalar(-1);
      }
      if (!IS_GT_REVISION_169) {
        intersection.normal = res;
      }
    }
    const face = {
      a,
      b,
      c,
      normal: new Vector36(),
      materialIndex: 0
    };
    Triangle2.getNormal(_vA, _vB, _vC, face.normal);
    intersection.face = face;
    intersection.faceIndex = a;
    if (IS_GT_REVISION_169) {
      const barycoord = new Vector36();
      Triangle2.getBarycoord(_intersectionPoint, _vA, _vB, _vC, barycoord);
      intersection.barycoord = barycoord;
    }
  }
  return intersection;
}
function getSide(materialOrSide) {
  return materialOrSide && materialOrSide.isMaterial ? materialOrSide.side : materialOrSide;
}
function intersectTri(geometry, materialOrSide, ray, tri, intersections, near, far) {
  const triOffset = tri * 3;
  let a = triOffset + 0;
  let b = triOffset + 1;
  let c = triOffset + 2;
  const { index, groups } = geometry;
  if (geometry.index) {
    a = index.getX(a);
    b = index.getX(b);
    c = index.getX(c);
  }
  const { position, normal, uv, uv1 } = geometry.attributes;
  if (Array.isArray(materialOrSide)) {
    const firstIndex = tri * 3;
    for (let i = 0, l = groups.length; i < l; i++) {
      const { start, count, materialIndex } = groups[i];
      if (firstIndex >= start && firstIndex < start + count) {
        const side = getSide(materialOrSide[materialIndex]);
        const intersection = checkBufferGeometryIntersection(ray, position, normal, uv, uv1, a, b, c, side, near, far);
        if (intersection) {
          intersection.faceIndex = tri;
          intersection.face.materialIndex = materialIndex;
          if (intersections) {
            intersections.push(intersection);
          } else {
            return intersection;
          }
        }
      }
    }
  } else {
    const side = getSide(materialOrSide);
    const intersection = checkBufferGeometryIntersection(ray, position, normal, uv, uv1, a, b, c, side, near, far);
    if (intersection) {
      intersection.faceIndex = tri;
      intersection.face.materialIndex = 0;
      if (intersections) {
        intersections.push(intersection);
      } else {
        return intersection;
      }
    }
  }
  return null;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/TriangleUtilities.js
import { Vector2 as Vector24, Vector3 as Vector37, Triangle as Triangle3 } from "three";
function setTriangle(tri, i, index, pos) {
  const ta = tri.a;
  const tb = tri.b;
  const tc = tri.c;
  let i0 = i;
  let i1 = i + 1;
  let i2 = i + 2;
  if (index) {
    i0 = index.getX(i0);
    i1 = index.getX(i1);
    i2 = index.getX(i2);
  }
  ta.x = pos.getX(i0);
  ta.y = pos.getY(i0);
  ta.z = pos.getZ(i0);
  tb.x = pos.getX(i1);
  tb.y = pos.getY(i1);
  tb.z = pos.getZ(i1);
  tc.x = pos.getX(i2);
  tc.y = pos.getY(i2);
  tc.z = pos.getZ(i2);
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/iterationUtils.generated.js
function intersectTris(bvh, materialOrSide, ray, offset, count, intersections, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  for (let i = offset, end = offset + count; i < end; i++) {
    intersectTri(geometry, materialOrSide, ray, i, intersections, near, far);
  }
}
function intersectClosestTri(bvh, materialOrSide, ray, offset, count, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  let dist = Infinity;
  let res = null;
  for (let i = offset, end = offset + count; i < end; i++) {
    let intersection;
    intersection = intersectTri(geometry, materialOrSide, ray, i, null, near, far);
    if (intersection && intersection.distance < dist) {
      res = intersection;
      dist = intersection.distance;
    }
  }
  return res;
}
function iterateOverTriangles(offset, count, bvh, intersectsTriangleFunc, contained, depth, triangle4) {
  const { geometry } = bvh;
  const { index } = geometry;
  const pos = geometry.attributes.position;
  for (let i = offset, l = count + offset; i < l; i++) {
    let tri;
    tri = i;
    setTriangle(triangle4, tri * 3, index, pos);
    triangle4.needsUpdate = true;
    if (intersectsTriangleFunc(triangle4, tri, contained, depth)) {
      return true;
    }
  }
  return false;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/refit.generated.js
function refit(bvh, nodeIndices = null) {
  if (nodeIndices && Array.isArray(nodeIndices)) {
    nodeIndices = new Set(nodeIndices);
  }
  const geometry = bvh.geometry;
  const indexArr = geometry.index ? geometry.index.array : null;
  const posAttr = geometry.attributes.position;
  let buffer, uint32Array, uint16Array, float32Array;
  let byteOffset = 0;
  const roots = bvh._roots;
  for (let i = 0, l = roots.length; i < l; i++) {
    buffer = roots[i];
    uint32Array = new Uint32Array(buffer);
    uint16Array = new Uint16Array(buffer);
    float32Array = new Float32Array(buffer);
    _traverse2(0, byteOffset);
    byteOffset += buffer.byteLength;
  }
  function _traverse2(nodeIndex32, byteOffset2, force = false) {
    const nodeIndex16 = nodeIndex32 * 2;
    if (IS_LEAF(nodeIndex16, uint16Array)) {
      const offset = OFFSET(nodeIndex32, uint32Array);
      const count = COUNT(nodeIndex16, uint16Array);
      let minx = Infinity;
      let miny = Infinity;
      let minz = Infinity;
      let maxx = -Infinity;
      let maxy = -Infinity;
      let maxz = -Infinity;
      for (let i = 3 * offset, l = 3 * (offset + count); i < l; i++) {
        let index = indexArr[i];
        const x = posAttr.getX(index);
        const y = posAttr.getY(index);
        const z = posAttr.getZ(index);
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
        if (z < minz) minz = z;
        if (z > maxz) maxz = z;
      }
      if (float32Array[nodeIndex32 + 0] !== minx || float32Array[nodeIndex32 + 1] !== miny || float32Array[nodeIndex32 + 2] !== minz || float32Array[nodeIndex32 + 3] !== maxx || float32Array[nodeIndex32 + 4] !== maxy || float32Array[nodeIndex32 + 5] !== maxz) {
        float32Array[nodeIndex32 + 0] = minx;
        float32Array[nodeIndex32 + 1] = miny;
        float32Array[nodeIndex32 + 2] = minz;
        float32Array[nodeIndex32 + 3] = maxx;
        float32Array[nodeIndex32 + 4] = maxy;
        float32Array[nodeIndex32 + 5] = maxz;
        return true;
      } else {
        return false;
      }
    } else {
      const left = LEFT_NODE(nodeIndex32);
      const right = RIGHT_NODE(nodeIndex32, uint32Array);
      let forceChildren = force;
      let includesLeft = false;
      let includesRight = false;
      if (nodeIndices) {
        if (!forceChildren) {
          const leftNodeId = left / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          const rightNodeId = right / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          includesLeft = nodeIndices.has(leftNodeId);
          includesRight = nodeIndices.has(rightNodeId);
          forceChildren = !includesLeft && !includesRight;
        }
      } else {
        includesLeft = true;
        includesRight = true;
      }
      const traverseLeft = forceChildren || includesLeft;
      const traverseRight = forceChildren || includesRight;
      let leftChange = false;
      if (traverseLeft) {
        leftChange = _traverse2(left, byteOffset2, forceChildren);
      }
      let rightChange = false;
      if (traverseRight) {
        rightChange = _traverse2(right, byteOffset2, forceChildren);
      }
      const didChange = leftChange || rightChange;
      if (didChange) {
        for (let i = 0; i < 3; i++) {
          const left_i = left + i;
          const right_i = right + i;
          const minLeftValue = float32Array[left_i];
          const maxLeftValue = float32Array[left_i + 3];
          const minRightValue = float32Array[right_i];
          const maxRightValue = float32Array[right_i + 3];
          float32Array[nodeIndex32 + i] = minLeftValue < minRightValue ? minLeftValue : minRightValue;
          float32Array[nodeIndex32 + i + 3] = maxLeftValue > maxRightValue ? maxLeftValue : maxRightValue;
        }
      }
      return didChange;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/intersectUtils.js
function intersectsNodeBounds(nodeIndex32, array, ray, near, far) {
  let tmin, tmax, tymin, tymax, tzmin, tzmax;
  const invdirx = 1 / ray.direction.x, invdiry = 1 / ray.direction.y, invdirz = 1 / ray.direction.z;
  const ox = ray.origin.x;
  const oy = ray.origin.y;
  const oz = ray.origin.z;
  let minx = array[nodeIndex32];
  let maxx = array[nodeIndex32 + 3];
  let miny = array[nodeIndex32 + 1];
  let maxy = array[nodeIndex32 + 3 + 1];
  let minz = array[nodeIndex32 + 2];
  let maxz = array[nodeIndex32 + 3 + 2];
  if (invdirx >= 0) {
    tmin = (minx - ox) * invdirx;
    tmax = (maxx - ox) * invdirx;
  } else {
    tmin = (maxx - ox) * invdirx;
    tmax = (minx - ox) * invdirx;
  }
  if (invdiry >= 0) {
    tymin = (miny - oy) * invdiry;
    tymax = (maxy - oy) * invdiry;
  } else {
    tymin = (maxy - oy) * invdiry;
    tymax = (miny - oy) * invdiry;
  }
  if (tmin > tymax || tymin > tmax) return false;
  if (tymin > tmin || isNaN(tmin)) tmin = tymin;
  if (tymax < tmax || isNaN(tmax)) tmax = tymax;
  if (invdirz >= 0) {
    tzmin = (minz - oz) * invdirz;
    tzmax = (maxz - oz) * invdirz;
  } else {
    tzmin = (maxz - oz) * invdirz;
    tzmax = (minz - oz) * invdirz;
  }
  if (tmin > tzmax || tzmin > tmax) return false;
  if (tzmin > tmin || tmin !== tmin) tmin = tzmin;
  if (tzmax < tmax || tmax !== tmax) tmax = tzmax;
  return tmin <= far && tmax >= near;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/iterationUtils_indirect.generated.js
function intersectTris_indirect(bvh, materialOrSide, ray, offset, count, intersections, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  for (let i = offset, end = offset + count; i < end; i++) {
    let vi = _indirectBuffer ? _indirectBuffer[i] : i;
    intersectTri(geometry, materialOrSide, ray, vi, intersections, near, far);
  }
}
function intersectClosestTri_indirect(bvh, materialOrSide, ray, offset, count, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  let dist = Infinity;
  let res = null;
  for (let i = offset, end = offset + count; i < end; i++) {
    let intersection;
    intersection = intersectTri(geometry, materialOrSide, ray, _indirectBuffer ? _indirectBuffer[i] : i, null, near, far);
    if (intersection && intersection.distance < dist) {
      res = intersection;
      dist = intersection.distance;
    }
  }
  return res;
}
function iterateOverTriangles_indirect(offset, count, bvh, intersectsTriangleFunc, contained, depth, triangle4) {
  const { geometry } = bvh;
  const { index } = geometry;
  const pos = geometry.attributes.position;
  for (let i = offset, l = count + offset; i < l; i++) {
    let tri;
    tri = bvh.resolveTriangleIndex(i);
    setTriangle(triangle4, tri * 3, index, pos);
    triangle4.needsUpdate = true;
    if (intersectsTriangleFunc(triangle4, tri, contained, depth)) {
      return true;
    }
  }
  return false;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycast.generated.js
function raycast(bvh, root, materialOrSide, ray, intersects, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    _raycast(0, bvh, materialOrSide, ray, intersects, near, far);
  }
  BufferStack.clearBuffer();
}
function _raycast(nodeIndex32, bvh, materialOrSide, ray, intersects, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  const nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    intersectTris(bvh, materialOrSide, ray, offset, count, intersects, near, far);
  } else {
    const leftIndex = LEFT_NODE(nodeIndex32);
    if (intersectsNodeBounds(leftIndex, float32Array, ray, near, far)) {
      _raycast(leftIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
    const rightIndex = RIGHT_NODE(nodeIndex32, uint32Array);
    if (intersectsNodeBounds(rightIndex, float32Array, ray, near, far)) {
      _raycast(rightIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycastFirst.generated.js
var _xyzFields = ["x", "y", "z"];
function raycastFirst(bvh, root, materialOrSide, ray, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  let result = null;
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    result = _raycastFirst(0, bvh, materialOrSide, ray, near, far);
  }
  BufferStack.clearBuffer();
  return result;
}
function _raycastFirst(nodeIndex32, bvh, materialOrSide, ray, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    return intersectClosestTri(bvh, materialOrSide, ray, offset, count, near, far);
  } else {
    const splitAxis = SPLIT_AXIS(nodeIndex32, uint32Array);
    const xyzAxis = _xyzFields[splitAxis];
    const rayDir = ray.direction[xyzAxis];
    const leftToRight = rayDir >= 0;
    let c1, c2;
    if (leftToRight) {
      c1 = LEFT_NODE(nodeIndex32);
      c2 = RIGHT_NODE(nodeIndex32, uint32Array);
    } else {
      c1 = RIGHT_NODE(nodeIndex32, uint32Array);
      c2 = LEFT_NODE(nodeIndex32);
    }
    const c1Intersection = intersectsNodeBounds(c1, float32Array, ray, near, far);
    const c1Result = c1Intersection ? _raycastFirst(c1, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result) {
      const point = c1Result.point[xyzAxis];
      const isOutside = leftToRight ? point <= float32Array[c2 + splitAxis] : (
        // min bounding data
        point >= float32Array[c2 + splitAxis + 3]
      );
      if (isOutside) {
        return c1Result;
      }
    }
    const c2Intersection = intersectsNodeBounds(c2, float32Array, ray, near, far);
    const c2Result = c2Intersection ? _raycastFirst(c2, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result && c2Result) {
      return c1Result.distance <= c2Result.distance ? c1Result : c2Result;
    } else {
      return c1Result || c2Result || null;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/intersectsGeometry.generated.js
import { Box3 as Box35, Matrix4 as Matrix43 } from "three";
var boundingBox = /* @__PURE__ */ new Box35();
var triangle = /* @__PURE__ */ new ExtendedTriangle();
var triangle2 = /* @__PURE__ */ new ExtendedTriangle();
var invertedMat = /* @__PURE__ */ new Matrix43();
var obb = /* @__PURE__ */ new OrientedBox();
var obb2 = /* @__PURE__ */ new OrientedBox();
function intersectsGeometry(bvh, root, otherGeometry, geometryToBvh) {
  BufferStack.setBuffer(bvh._roots[root]);
  const result = _intersectsGeometry(0, bvh, otherGeometry, geometryToBvh);
  BufferStack.clearBuffer();
  return result;
}
function _intersectsGeometry(nodeIndex32, bvh, otherGeometry, geometryToBvh, cachedObb = null) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  if (cachedObb === null) {
    if (!otherGeometry.boundingBox) {
      otherGeometry.computeBoundingBox();
    }
    obb.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
    cachedObb = obb;
  }
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const thisGeometry = bvh.geometry;
    const thisIndex = thisGeometry.index;
    const thisPos = thisGeometry.attributes.position;
    const otherIndex = otherGeometry.index;
    const otherPos = otherGeometry.attributes.position;
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    invertedMat.copy(geometryToBvh).invert();
    if (otherGeometry.boundsTree) {
      arrayToBox(BOUNDING_DATA_INDEX(nodeIndex32), float32Array, obb2);
      obb2.matrix.copy(invertedMat);
      obb2.needsUpdate = true;
      const res = otherGeometry.boundsTree.shapecast({
        intersectsBounds: (box) => obb2.intersectsBox(box),
        intersectsTriangle: (tri) => {
          tri.a.applyMatrix4(geometryToBvh);
          tri.b.applyMatrix4(geometryToBvh);
          tri.c.applyMatrix4(geometryToBvh);
          tri.needsUpdate = true;
          for (let i = offset * 3, l = (count + offset) * 3; i < l; i += 3) {
            setTriangle(triangle2, i, thisIndex, thisPos);
            triangle2.needsUpdate = true;
            if (tri.intersectsTriangle(triangle2)) {
              return true;
            }
          }
          return false;
        }
      });
      return res;
    } else {
      const otherTriangleCount = getTriCount(otherGeometry);
      for (let i = offset * 3, l = (count + offset) * 3; i < l; i += 3) {
        setTriangle(triangle, i, thisIndex, thisPos);
        triangle.a.applyMatrix4(invertedMat);
        triangle.b.applyMatrix4(invertedMat);
        triangle.c.applyMatrix4(invertedMat);
        triangle.needsUpdate = true;
        for (let i2 = 0, l2 = otherTriangleCount * 3; i2 < l2; i2 += 3) {
          setTriangle(triangle2, i2, otherIndex, otherPos);
          triangle2.needsUpdate = true;
          if (triangle.intersectsTriangle(triangle2)) {
            return true;
          }
        }
      }
    }
  } else {
    const left = LEFT_NODE(nodeIndex32);
    const right = RIGHT_NODE(nodeIndex32, uint32Array);
    arrayToBox(BOUNDING_DATA_INDEX(left), float32Array, boundingBox);
    const leftIntersection = cachedObb.intersectsBox(boundingBox) && _intersectsGeometry(left, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (leftIntersection) return true;
    arrayToBox(BOUNDING_DATA_INDEX(right), float32Array, boundingBox);
    const rightIntersection = cachedObb.intersectsBox(boundingBox) && _intersectsGeometry(right, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (rightIntersection) return true;
    return false;
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/closestPointToGeometry.generated.js
import { Matrix4 as Matrix44, Vector3 as Vector38 } from "three";
var tempMatrix = /* @__PURE__ */ new Matrix44();
var obb3 = /* @__PURE__ */ new OrientedBox();
var obb22 = /* @__PURE__ */ new OrientedBox();
var temp12 = /* @__PURE__ */ new Vector38();
var temp2 = /* @__PURE__ */ new Vector38();
var temp3 = /* @__PURE__ */ new Vector38();
var temp4 = /* @__PURE__ */ new Vector38();
function closestPointToGeometry(bvh, otherGeometry, geometryToBvh, target1 = {}, target2 = {}, minThreshold = 0, maxThreshold = Infinity) {
  if (!otherGeometry.boundingBox) {
    otherGeometry.computeBoundingBox();
  }
  obb3.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
  obb3.needsUpdate = true;
  const geometry = bvh.geometry;
  const pos = geometry.attributes.position;
  const index = geometry.index;
  const otherPos = otherGeometry.attributes.position;
  const otherIndex = otherGeometry.index;
  const triangle4 = ExtendedTrianglePool.getPrimitive();
  const triangle23 = ExtendedTrianglePool.getPrimitive();
  let tempTarget1 = temp12;
  let tempTargetDest1 = temp2;
  let tempTarget2 = null;
  let tempTargetDest2 = null;
  if (target2) {
    tempTarget2 = temp3;
    tempTargetDest2 = temp4;
  }
  let closestDistance = Infinity;
  let closestDistanceTriIndex = null;
  let closestDistanceOtherTriIndex = null;
  tempMatrix.copy(geometryToBvh).invert();
  obb22.matrix.copy(tempMatrix);
  bvh.shapecast(
    {
      boundsTraverseOrder: (box) => {
        return obb3.distanceToBox(box);
      },
      intersectsBounds: (box, isLeaf, score) => {
        if (score < closestDistance && score < maxThreshold) {
          if (isLeaf) {
            obb22.min.copy(box.min);
            obb22.max.copy(box.max);
            obb22.needsUpdate = true;
          }
          return true;
        }
        return false;
      },
      intersectsRange: (offset, count) => {
        if (otherGeometry.boundsTree) {
          const otherBvh = otherGeometry.boundsTree;
          return otherBvh.shapecast({
            boundsTraverseOrder: (box) => {
              return obb22.distanceToBox(box);
            },
            intersectsBounds: (box, isLeaf, score) => {
              return score < closestDistance && score < maxThreshold;
            },
            intersectsRange: (otherOffset, otherCount) => {
              for (let i2 = otherOffset, l2 = otherOffset + otherCount; i2 < l2; i2++) {
                setTriangle(triangle23, 3 * i2, otherIndex, otherPos);
                triangle23.a.applyMatrix4(geometryToBvh);
                triangle23.b.applyMatrix4(geometryToBvh);
                triangle23.c.applyMatrix4(geometryToBvh);
                triangle23.needsUpdate = true;
                for (let i = offset, l = offset + count; i < l; i++) {
                  setTriangle(triangle4, 3 * i, index, pos);
                  triangle4.needsUpdate = true;
                  const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
                  if (dist < closestDistance) {
                    tempTargetDest1.copy(tempTarget1);
                    if (tempTargetDest2) {
                      tempTargetDest2.copy(tempTarget2);
                    }
                    closestDistance = dist;
                    closestDistanceTriIndex = i;
                    closestDistanceOtherTriIndex = i2;
                  }
                  if (dist < minThreshold) {
                    return true;
                  }
                }
              }
            }
          });
        } else {
          const triCount = getTriCount(otherGeometry);
          for (let i2 = 0, l2 = triCount; i2 < l2; i2++) {
            setTriangle(triangle23, 3 * i2, otherIndex, otherPos);
            triangle23.a.applyMatrix4(geometryToBvh);
            triangle23.b.applyMatrix4(geometryToBvh);
            triangle23.c.applyMatrix4(geometryToBvh);
            triangle23.needsUpdate = true;
            for (let i = offset, l = offset + count; i < l; i++) {
              setTriangle(triangle4, 3 * i, index, pos);
              triangle4.needsUpdate = true;
              const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
              if (dist < closestDistance) {
                tempTargetDest1.copy(tempTarget1);
                if (tempTargetDest2) {
                  tempTargetDest2.copy(tempTarget2);
                }
                closestDistance = dist;
                closestDistanceTriIndex = i;
                closestDistanceOtherTriIndex = i2;
              }
              if (dist < minThreshold) {
                return true;
              }
            }
          }
        }
      }
    }
  );
  ExtendedTrianglePool.releasePrimitive(triangle4);
  ExtendedTrianglePool.releasePrimitive(triangle23);
  if (closestDistance === Infinity) {
    return null;
  }
  if (!target1.point) {
    target1.point = tempTargetDest1.clone();
  } else {
    target1.point.copy(tempTargetDest1);
  }
  target1.distance = closestDistance, target1.faceIndex = closestDistanceTriIndex;
  if (target2) {
    if (!target2.point) target2.point = tempTargetDest2.clone();
    else target2.point.copy(tempTargetDest2);
    target2.point.applyMatrix4(tempMatrix);
    tempTargetDest1.applyMatrix4(tempMatrix);
    target2.distance = tempTargetDest1.sub(target2.point).length();
    target2.faceIndex = closestDistanceOtherTriIndex;
  }
  return target1;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/refit_indirect.generated.js
function refit_indirect(bvh, nodeIndices = null) {
  if (nodeIndices && Array.isArray(nodeIndices)) {
    nodeIndices = new Set(nodeIndices);
  }
  const geometry = bvh.geometry;
  const indexArr = geometry.index ? geometry.index.array : null;
  const posAttr = geometry.attributes.position;
  let buffer, uint32Array, uint16Array, float32Array;
  let byteOffset = 0;
  const roots = bvh._roots;
  for (let i = 0, l = roots.length; i < l; i++) {
    buffer = roots[i];
    uint32Array = new Uint32Array(buffer);
    uint16Array = new Uint16Array(buffer);
    float32Array = new Float32Array(buffer);
    _traverse2(0, byteOffset);
    byteOffset += buffer.byteLength;
  }
  function _traverse2(nodeIndex32, byteOffset2, force = false) {
    const nodeIndex16 = nodeIndex32 * 2;
    if (IS_LEAF(nodeIndex16, uint16Array)) {
      const offset = OFFSET(nodeIndex32, uint32Array);
      const count = COUNT(nodeIndex16, uint16Array);
      let minx = Infinity;
      let miny = Infinity;
      let minz = Infinity;
      let maxx = -Infinity;
      let maxy = -Infinity;
      let maxz = -Infinity;
      for (let i = offset, l = offset + count; i < l; i++) {
        const t = 3 * bvh.resolveTriangleIndex(i);
        for (let j = 0; j < 3; j++) {
          let index = t + j;
          index = indexArr ? indexArr[index] : index;
          const x = posAttr.getX(index);
          const y = posAttr.getY(index);
          const z = posAttr.getZ(index);
          if (x < minx) minx = x;
          if (x > maxx) maxx = x;
          if (y < miny) miny = y;
          if (y > maxy) maxy = y;
          if (z < minz) minz = z;
          if (z > maxz) maxz = z;
        }
      }
      if (float32Array[nodeIndex32 + 0] !== minx || float32Array[nodeIndex32 + 1] !== miny || float32Array[nodeIndex32 + 2] !== minz || float32Array[nodeIndex32 + 3] !== maxx || float32Array[nodeIndex32 + 4] !== maxy || float32Array[nodeIndex32 + 5] !== maxz) {
        float32Array[nodeIndex32 + 0] = minx;
        float32Array[nodeIndex32 + 1] = miny;
        float32Array[nodeIndex32 + 2] = minz;
        float32Array[nodeIndex32 + 3] = maxx;
        float32Array[nodeIndex32 + 4] = maxy;
        float32Array[nodeIndex32 + 5] = maxz;
        return true;
      } else {
        return false;
      }
    } else {
      const left = LEFT_NODE(nodeIndex32);
      const right = RIGHT_NODE(nodeIndex32, uint32Array);
      let forceChildren = force;
      let includesLeft = false;
      let includesRight = false;
      if (nodeIndices) {
        if (!forceChildren) {
          const leftNodeId = left / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          const rightNodeId = right / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          includesLeft = nodeIndices.has(leftNodeId);
          includesRight = nodeIndices.has(rightNodeId);
          forceChildren = !includesLeft && !includesRight;
        }
      } else {
        includesLeft = true;
        includesRight = true;
      }
      const traverseLeft = forceChildren || includesLeft;
      const traverseRight = forceChildren || includesRight;
      let leftChange = false;
      if (traverseLeft) {
        leftChange = _traverse2(left, byteOffset2, forceChildren);
      }
      let rightChange = false;
      if (traverseRight) {
        rightChange = _traverse2(right, byteOffset2, forceChildren);
      }
      const didChange = leftChange || rightChange;
      if (didChange) {
        for (let i = 0; i < 3; i++) {
          const left_i = left + i;
          const right_i = right + i;
          const minLeftValue = float32Array[left_i];
          const maxLeftValue = float32Array[left_i + 3];
          const minRightValue = float32Array[right_i];
          const maxRightValue = float32Array[right_i + 3];
          float32Array[nodeIndex32 + i] = minLeftValue < minRightValue ? minLeftValue : minRightValue;
          float32Array[nodeIndex32 + i + 3] = maxLeftValue > maxRightValue ? maxLeftValue : maxRightValue;
        }
      }
      return didChange;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycast_indirect.generated.js
function raycast_indirect(bvh, root, materialOrSide, ray, intersects, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    _raycast2(0, bvh, materialOrSide, ray, intersects, near, far);
  }
  BufferStack.clearBuffer();
}
function _raycast2(nodeIndex32, bvh, materialOrSide, ray, intersects, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  const nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    intersectTris_indirect(bvh, materialOrSide, ray, offset, count, intersects, near, far);
  } else {
    const leftIndex = LEFT_NODE(nodeIndex32);
    if (intersectsNodeBounds(leftIndex, float32Array, ray, near, far)) {
      _raycast2(leftIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
    const rightIndex = RIGHT_NODE(nodeIndex32, uint32Array);
    if (intersectsNodeBounds(rightIndex, float32Array, ray, near, far)) {
      _raycast2(rightIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycastFirst_indirect.generated.js
var _xyzFields2 = ["x", "y", "z"];
function raycastFirst_indirect(bvh, root, materialOrSide, ray, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  let result = null;
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    result = _raycastFirst2(0, bvh, materialOrSide, ray, near, far);
  }
  BufferStack.clearBuffer();
  return result;
}
function _raycastFirst2(nodeIndex32, bvh, materialOrSide, ray, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    return intersectClosestTri_indirect(bvh, materialOrSide, ray, offset, count, near, far);
  } else {
    const splitAxis = SPLIT_AXIS(nodeIndex32, uint32Array);
    const xyzAxis = _xyzFields2[splitAxis];
    const rayDir = ray.direction[xyzAxis];
    const leftToRight = rayDir >= 0;
    let c1, c2;
    if (leftToRight) {
      c1 = LEFT_NODE(nodeIndex32);
      c2 = RIGHT_NODE(nodeIndex32, uint32Array);
    } else {
      c1 = RIGHT_NODE(nodeIndex32, uint32Array);
      c2 = LEFT_NODE(nodeIndex32);
    }
    const c1Intersection = intersectsNodeBounds(c1, float32Array, ray, near, far);
    const c1Result = c1Intersection ? _raycastFirst2(c1, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result) {
      const point = c1Result.point[xyzAxis];
      const isOutside = leftToRight ? point <= float32Array[c2 + splitAxis] : (
        // min bounding data
        point >= float32Array[c2 + splitAxis + 3]
      );
      if (isOutside) {
        return c1Result;
      }
    }
    const c2Intersection = intersectsNodeBounds(c2, float32Array, ray, near, far);
    const c2Result = c2Intersection ? _raycastFirst2(c2, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result && c2Result) {
      return c1Result.distance <= c2Result.distance ? c1Result : c2Result;
    } else {
      return c1Result || c2Result || null;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/intersectsGeometry_indirect.generated.js
import { Box3 as Box36, Matrix4 as Matrix45 } from "three";
var boundingBox2 = /* @__PURE__ */ new Box36();
var triangle3 = /* @__PURE__ */ new ExtendedTriangle();
var triangle22 = /* @__PURE__ */ new ExtendedTriangle();
var invertedMat2 = /* @__PURE__ */ new Matrix45();
var obb4 = /* @__PURE__ */ new OrientedBox();
var obb23 = /* @__PURE__ */ new OrientedBox();
function intersectsGeometry_indirect(bvh, root, otherGeometry, geometryToBvh) {
  BufferStack.setBuffer(bvh._roots[root]);
  const result = _intersectsGeometry2(0, bvh, otherGeometry, geometryToBvh);
  BufferStack.clearBuffer();
  return result;
}
function _intersectsGeometry2(nodeIndex32, bvh, otherGeometry, geometryToBvh, cachedObb = null) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  if (cachedObb === null) {
    if (!otherGeometry.boundingBox) {
      otherGeometry.computeBoundingBox();
    }
    obb4.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
    cachedObb = obb4;
  }
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const thisGeometry = bvh.geometry;
    const thisIndex = thisGeometry.index;
    const thisPos = thisGeometry.attributes.position;
    const otherIndex = otherGeometry.index;
    const otherPos = otherGeometry.attributes.position;
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    invertedMat2.copy(geometryToBvh).invert();
    if (otherGeometry.boundsTree) {
      arrayToBox(BOUNDING_DATA_INDEX(nodeIndex32), float32Array, obb23);
      obb23.matrix.copy(invertedMat2);
      obb23.needsUpdate = true;
      const res = otherGeometry.boundsTree.shapecast({
        intersectsBounds: (box) => obb23.intersectsBox(box),
        intersectsTriangle: (tri) => {
          tri.a.applyMatrix4(geometryToBvh);
          tri.b.applyMatrix4(geometryToBvh);
          tri.c.applyMatrix4(geometryToBvh);
          tri.needsUpdate = true;
          for (let i = offset, l = count + offset; i < l; i++) {
            setTriangle(triangle22, 3 * bvh.resolveTriangleIndex(i), thisIndex, thisPos);
            triangle22.needsUpdate = true;
            if (tri.intersectsTriangle(triangle22)) {
              return true;
            }
          }
          return false;
        }
      });
      return res;
    } else {
      const otherTriangleCount = getTriCount(otherGeometry);
      for (let i = offset, l = count + offset; i < l; i++) {
        const ti = bvh.resolveTriangleIndex(i);
        setTriangle(triangle3, 3 * ti, thisIndex, thisPos);
        triangle3.a.applyMatrix4(invertedMat2);
        triangle3.b.applyMatrix4(invertedMat2);
        triangle3.c.applyMatrix4(invertedMat2);
        triangle3.needsUpdate = true;
        for (let i2 = 0, l2 = otherTriangleCount * 3; i2 < l2; i2 += 3) {
          setTriangle(triangle22, i2, otherIndex, otherPos);
          triangle22.needsUpdate = true;
          if (triangle3.intersectsTriangle(triangle22)) {
            return true;
          }
        }
      }
    }
  } else {
    const left = LEFT_NODE(nodeIndex32);
    const right = RIGHT_NODE(nodeIndex32, uint32Array);
    arrayToBox(BOUNDING_DATA_INDEX(left), float32Array, boundingBox2);
    const leftIntersection = cachedObb.intersectsBox(boundingBox2) && _intersectsGeometry2(left, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (leftIntersection) return true;
    arrayToBox(BOUNDING_DATA_INDEX(right), float32Array, boundingBox2);
    const rightIntersection = cachedObb.intersectsBox(boundingBox2) && _intersectsGeometry2(right, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (rightIntersection) return true;
    return false;
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/closestPointToGeometry_indirect.generated.js
import { Matrix4 as Matrix46, Vector3 as Vector39 } from "three";
var tempMatrix2 = /* @__PURE__ */ new Matrix46();
var obb5 = /* @__PURE__ */ new OrientedBox();
var obb24 = /* @__PURE__ */ new OrientedBox();
var temp13 = /* @__PURE__ */ new Vector39();
var temp22 = /* @__PURE__ */ new Vector39();
var temp32 = /* @__PURE__ */ new Vector39();
var temp42 = /* @__PURE__ */ new Vector39();
function closestPointToGeometry_indirect(bvh, otherGeometry, geometryToBvh, target1 = {}, target2 = {}, minThreshold = 0, maxThreshold = Infinity) {
  if (!otherGeometry.boundingBox) {
    otherGeometry.computeBoundingBox();
  }
  obb5.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
  obb5.needsUpdate = true;
  const geometry = bvh.geometry;
  const pos = geometry.attributes.position;
  const index = geometry.index;
  const otherPos = otherGeometry.attributes.position;
  const otherIndex = otherGeometry.index;
  const triangle4 = ExtendedTrianglePool.getPrimitive();
  const triangle23 = ExtendedTrianglePool.getPrimitive();
  let tempTarget1 = temp13;
  let tempTargetDest1 = temp22;
  let tempTarget2 = null;
  let tempTargetDest2 = null;
  if (target2) {
    tempTarget2 = temp32;
    tempTargetDest2 = temp42;
  }
  let closestDistance = Infinity;
  let closestDistanceTriIndex = null;
  let closestDistanceOtherTriIndex = null;
  tempMatrix2.copy(geometryToBvh).invert();
  obb24.matrix.copy(tempMatrix2);
  bvh.shapecast(
    {
      boundsTraverseOrder: (box) => {
        return obb5.distanceToBox(box);
      },
      intersectsBounds: (box, isLeaf, score) => {
        if (score < closestDistance && score < maxThreshold) {
          if (isLeaf) {
            obb24.min.copy(box.min);
            obb24.max.copy(box.max);
            obb24.needsUpdate = true;
          }
          return true;
        }
        return false;
      },
      intersectsRange: (offset, count) => {
        if (otherGeometry.boundsTree) {
          const otherBvh = otherGeometry.boundsTree;
          return otherBvh.shapecast({
            boundsTraverseOrder: (box) => {
              return obb24.distanceToBox(box);
            },
            intersectsBounds: (box, isLeaf, score) => {
              return score < closestDistance && score < maxThreshold;
            },
            intersectsRange: (otherOffset, otherCount) => {
              for (let i2 = otherOffset, l2 = otherOffset + otherCount; i2 < l2; i2++) {
                const ti2 = otherBvh.resolveTriangleIndex(i2);
                setTriangle(triangle23, 3 * ti2, otherIndex, otherPos);
                triangle23.a.applyMatrix4(geometryToBvh);
                triangle23.b.applyMatrix4(geometryToBvh);
                triangle23.c.applyMatrix4(geometryToBvh);
                triangle23.needsUpdate = true;
                for (let i = offset, l = offset + count; i < l; i++) {
                  const ti = bvh.resolveTriangleIndex(i);
                  setTriangle(triangle4, 3 * ti, index, pos);
                  triangle4.needsUpdate = true;
                  const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
                  if (dist < closestDistance) {
                    tempTargetDest1.copy(tempTarget1);
                    if (tempTargetDest2) {
                      tempTargetDest2.copy(tempTarget2);
                    }
                    closestDistance = dist;
                    closestDistanceTriIndex = i;
                    closestDistanceOtherTriIndex = i2;
                  }
                  if (dist < minThreshold) {
                    return true;
                  }
                }
              }
            }
          });
        } else {
          const triCount = getTriCount(otherGeometry);
          for (let i2 = 0, l2 = triCount; i2 < l2; i2++) {
            setTriangle(triangle23, 3 * i2, otherIndex, otherPos);
            triangle23.a.applyMatrix4(geometryToBvh);
            triangle23.b.applyMatrix4(geometryToBvh);
            triangle23.c.applyMatrix4(geometryToBvh);
            triangle23.needsUpdate = true;
            for (let i = offset, l = offset + count; i < l; i++) {
              const ti = bvh.resolveTriangleIndex(i);
              setTriangle(triangle4, 3 * ti, index, pos);
              triangle4.needsUpdate = true;
              const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
              if (dist < closestDistance) {
                tempTargetDest1.copy(tempTarget1);
                if (tempTargetDest2) {
                  tempTargetDest2.copy(tempTarget2);
                }
                closestDistance = dist;
                closestDistanceTriIndex = i;
                closestDistanceOtherTriIndex = i2;
              }
              if (dist < minThreshold) {
                return true;
              }
            }
          }
        }
      }
    }
  );
  ExtendedTrianglePool.releasePrimitive(triangle4);
  ExtendedTrianglePool.releasePrimitive(triangle23);
  if (closestDistance === Infinity) {
    return null;
  }
  if (!target1.point) {
    target1.point = tempTargetDest1.clone();
  } else {
    target1.point.copy(tempTargetDest1);
  }
  target1.distance = closestDistance, target1.faceIndex = closestDistanceTriIndex;
  if (target2) {
    if (!target2.point) target2.point = tempTargetDest2.clone();
    else target2.point.copy(tempTargetDest2);
    target2.point.applyMatrix4(tempMatrix2);
    tempTargetDest1.applyMatrix4(tempMatrix2);
    target2.distance = tempTargetDest1.sub(target2.point).length();
    target2.faceIndex = closestDistanceOtherTriIndex;
  }
  return target1;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/GeometryRayIntersectUtilities.js
function convertRaycastIntersect(hit, object, raycaster) {
  if (hit === null) {
    return null;
  }
  hit.point.applyMatrix4(object.matrixWorld);
  hit.distance = hit.point.distanceTo(raycaster.ray.origin);
  hit.object = object;
  return hit;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/MeshBVH.js
var _obb = /* @__PURE__ */ new OrientedBox();
var _ray = /* @__PURE__ */ new Ray();
var _direction = /* @__PURE__ */ new Vector310();
var _inverseMatrix = /* @__PURE__ */ new Matrix47();
var _worldScale = /* @__PURE__ */ new Vector310();
var _getters = ["getX", "getY", "getZ"];
var MeshBVH = class _MeshBVH extends GeometryBVH {
  /**
   * Generates a representation of the complete bounds tree and the geometry index buffer which
   * can be used to recreate a bounds tree using the `deserialize` function. The `serialize` and
   * `deserialize` functions can be used to generate a MeshBVH asynchronously in a background web
   * worker to prevent the main thread from stuttering. The BVH roots buffer stored in the
   * serialized representation are the same as the ones used by the original BVH so they should
   * not be modified. If `SharedArrayBuffers` are used then the same BVH memory can be used for
   * multiple BVH in multiple WebWorkers.
   *
   * @static
   * @param {MeshBVH} bvh - The BVH to serialize.
   * @param {Object} [options]
   * @param {boolean} [options.cloneBuffers=true] - If `true`, the index and BVH root buffers
   *   are cloned so the serialized data is independent of the live BVH.
   * @returns {SerializedBVH}
   */
  static serialize(bvh, options = {}) {
    options = {
      cloneBuffers: true,
      ...options
    };
    const geometry = bvh.geometry;
    const rootData = bvh._roots;
    const indirectBuffer = bvh._indirectBuffer;
    const indexAttribute = geometry.getIndex();
    const result = {
      version: 1,
      roots: null,
      index: null,
      indirectBuffer: null
    };
    if (options.cloneBuffers) {
      result.roots = rootData.map((root) => root.slice());
      result.index = indexAttribute ? indexAttribute.array.slice() : null;
      result.indirectBuffer = indirectBuffer ? indirectBuffer.slice() : null;
    } else {
      result.roots = rootData;
      result.index = indexAttribute ? indexAttribute.array : null;
      result.indirectBuffer = indirectBuffer;
    }
    return result;
  }
  /**
   * Returns a new MeshBVH instance from the serialized data. `geometry` is the geometry used
   * to generate the original BVH `data` was derived from. The root buffers stored in `data`
   * are set directly on the new BVH so the memory is shared.
   *
   * @static
   * @param {SerializedBVH} data - Serialized BVH data.
   * @param {BufferGeometry} geometry - The geometry the BVH was originally built from.
   * @param {Object} [options]
   * @param {boolean} [options.setIndex=true] - If `true`, sets `geometry.index` from the
   *   serialized index buffer (creating one if none exists).
   * @returns {MeshBVH}
   */
  static deserialize(data, geometry, options = {}) {
    options = {
      setIndex: true,
      indirect: Boolean(data.indirectBuffer),
      ...options
    };
    const { index, roots, indirectBuffer } = data;
    if (!data.version) {
      console.warn(
        "MeshBVH.deserialize: Serialization format has been changed and will be fixed up. It is recommended to regenerate any stored serialized data."
      );
      fixupVersion0(roots);
    }
    const bvh = new _MeshBVH(geometry, { ...options, [SKIP_GENERATION]: true });
    bvh._roots = roots;
    bvh._indirectBuffer = indirectBuffer || null;
    if (options.setIndex) {
      const indexAttribute = geometry.getIndex();
      if (indexAttribute === null) {
        const newIndex = new BufferAttribute2(data.index, 1, false);
        geometry.setIndex(newIndex);
      } else if (indexAttribute.array !== index) {
        indexAttribute.array.set(index);
        indexAttribute.needsUpdate = true;
      }
    }
    return bvh;
    function fixupVersion0(roots2) {
      for (let rootIndex = 0; rootIndex < roots2.length; rootIndex++) {
        const root = roots2[rootIndex];
        const uint32Array = new Uint32Array(root);
        const uint16Array = new Uint16Array(root);
        for (let node = 0, l = root.byteLength / BYTES_PER_NODE; node < l; node++) {
          const node32Index = UINT32_PER_NODE * node;
          const node16Index = 2 * node32Index;
          if (!IS_LEAF(node16Index, uint16Array)) {
            uint32Array[node32Index + 6] = uint32Array[node32Index + 6] / UINT32_PER_NODE - node;
          }
        }
      }
    }
  }
  get primitiveStride() {
    return 3;
  }
  /**
   * Helper function for use when `indirect` is set to true. This function takes a triangle
   * index in the BVH layout and returns the associated triangle index in the geometry index
   * buffer or position attribute.
   * @type {function(number): number}
   * @readonly
   */
  get resolveTriangleIndex() {
    return this.resolvePrimitiveIndex;
  }
  constructor(geometry, options = {}) {
    if (options.maxLeafTris) {
      console.warn('MeshBVH: "maxLeafTris" option has been deprecated. Use "targetLeafSize", instead.');
      options = {
        ...options,
        targetLeafSize: options.maxLeafTris
      };
    }
    super(geometry, options);
  }
  /**
   * Adjusts all triangle offsets stored in the BVH by the given offset. This is useful when the
   * triangle data has been compacted or shifted in the geometry buffers (e.g. in `BatchedMesh`
   * when geometries are compacted using the 'optimize' function or constructing a 'merged' BVH).
   * This function only adjusts the BVH to point to different triangles in the geometry. The
   * geometry's index buffer and/or position attributes must be updated separately to match.
   *
   * @param {number} offset
   * @returns {void}
   */
  // implement abstract methods from BVH base class
  shiftTriangleOffsets(offset) {
    return super.shiftPrimitiveOffsets(offset);
  }
  // write primitive bounds to the buffer - used only for validateBounds at the moment
  writePrimitiveBounds(i, targetBuffer, baseIndex) {
    const geometry = this.geometry;
    const indirectBuffer = this._indirectBuffer;
    const posAttr = geometry.attributes.position;
    const index = geometry.index ? geometry.index.array : null;
    const tri = indirectBuffer ? indirectBuffer[i] : i;
    const tri3 = tri * 3;
    let ai = tri3 + 0;
    let bi = tri3 + 1;
    let ci = tri3 + 2;
    if (index) {
      ai = index[ai];
      bi = index[bi];
      ci = index[ci];
    }
    for (let el = 0; el < 3; el++) {
      const a = posAttr[_getters[el]](ai);
      const b = posAttr[_getters[el]](bi);
      const c = posAttr[_getters[el]](ci);
      let min = a;
      if (b < min) min = b;
      if (c < min) min = c;
      let max = a;
      if (b > max) max = b;
      if (c > max) max = c;
      targetBuffer[baseIndex + el] = min;
      targetBuffer[baseIndex + el + 3] = max;
    }
    return targetBuffer;
  }
  // precomputes the bounding box for each triangle; required for quickly calculating tree splits.
  // result is an array of size count * 6 where triangle i maps to a
  // [x_center, x_delta, y_center, y_delta, z_center, z_delta] tuple starting at index (i - offset) * 6,
  // representing the center and half-extent in each dimension of triangle i
  computePrimitiveBounds(offset, count, targetBuffer) {
    const geometry = this.geometry;
    const indirectBuffer = this._indirectBuffer;
    const posAttr = geometry.attributes.position;
    const index = geometry.index ? geometry.index.array : null;
    const normalized = posAttr.normalized;
    if (offset < 0 || count + offset - targetBuffer.offset > targetBuffer.length / 6) {
      throw new Error("MeshBVH: compute triangle bounds range is invalid.");
    }
    const posArr = posAttr.array;
    const bufferOffset = posAttr.offset || 0;
    let stride = 3;
    if (posAttr.isInterleavedBufferAttribute) {
      stride = posAttr.data.stride;
    }
    const getters = ["getX", "getY", "getZ"];
    const writeOffset = targetBuffer.offset;
    for (let i = offset, l = offset + count; i < l; i++) {
      const tri = indirectBuffer ? indirectBuffer[i] : i;
      const tri3 = tri * 3;
      const boundsIndexOffset = (i - writeOffset) * 6;
      let ai = tri3 + 0;
      let bi = tri3 + 1;
      let ci = tri3 + 2;
      if (index) {
        ai = index[ai];
        bi = index[bi];
        ci = index[ci];
      }
      if (!normalized) {
        ai = ai * stride + bufferOffset;
        bi = bi * stride + bufferOffset;
        ci = ci * stride + bufferOffset;
      }
      for (let el = 0; el < 3; el++) {
        let a, b, c;
        if (normalized) {
          a = posAttr[getters[el]](ai);
          b = posAttr[getters[el]](bi);
          c = posAttr[getters[el]](ci);
        } else {
          a = posArr[ai + el];
          b = posArr[bi + el];
          c = posArr[ci + el];
        }
        let min = a;
        if (b < min) min = b;
        if (c < min) min = c;
        let max = a;
        if (b > max) max = b;
        if (c > max) max = c;
        const halfExtents = (max - min) / 2;
        const el2 = el * 2;
        targetBuffer[boundsIndexOffset + el2 + 0] = min + halfExtents;
        targetBuffer[boundsIndexOffset + el2 + 1] = halfExtents + (Math.abs(min) + halfExtents) * FLOAT32_EPSILON;
      }
    }
    return targetBuffer;
  }
  /**
   * A convenience function for performing a raycast based on a mesh. Results are formed like
   * three.js raycast results in world frame.
   *
   * @param {Object3D} object
   * @param {Raycaster} raycaster
   * @param {Array<Intersection>} [intersects=[]]
   * @returns {Array<Intersection>}
   */
  raycastObject3D(object, raycaster, intersects = []) {
    const { material } = object;
    if (material === void 0) {
      return;
    }
    _inverseMatrix.copy(object.matrixWorld).invert();
    _ray.copy(raycaster.ray).applyMatrix4(_inverseMatrix);
    _worldScale.setFromMatrixScale(object.matrixWorld);
    _direction.copy(_ray.direction).multiply(_worldScale);
    const scaleFactor = _direction.length();
    const near = raycaster.near / scaleFactor;
    const far = raycaster.far / scaleFactor;
    if (raycaster.firstHitOnly === true) {
      let hit = this.raycastFirst(_ray, material, near, far);
      hit = convertRaycastIntersect(hit, object, raycaster);
      if (hit) {
        intersects.push(hit);
      }
    } else {
      const hits = this.raycast(_ray, material, near, far);
      for (let i = 0, l = hits.length; i < l; i++) {
        const hit = convertRaycastIntersect(hits[i], object, raycaster);
        if (hit) {
          intersects.push(hit);
        }
      }
    }
    return intersects;
  }
  /**
   * Refit the node bounds to the current triangle positions. This is quicker than regenerating
   * a new BVH but will not be optimal after significant changes to the vertices. `nodeIndices`
   * is a set of node indices (provided by the `shapecast` function) that need to be refit
   * including all internal nodes.
   *
   * @param {Set<number>|Array<number>|null} [nodeIndices=null]
   */
  refit(nodeIndices = null) {
    const refitFunc = this.indirect ? refit_indirect : refit;
    return refitFunc(this, nodeIndices);
  }
  /* Core Cast Functions */
  /**
   * Returns all raycast triangle hits in unsorted order. It is expected that `ray` is in the
   * frame of the BVH already. Likewise the returned results are also provided in the local
   * frame of the BVH. The `side` identifier is used to determine the side to check when
   * raycasting or a material with the given side field can be passed. If an array of materials
   * is provided then it is expected that the geometry has groups and the appropriate material
   * side is used per group.
   *
   * Note that unlike three.js' Raycaster results the points and distances in the intersections
   * returned from this function are relative to the local frame of the MeshBVH. When using the
   * `acceleratedRaycast` function as an override for `Mesh.raycast` they are transformed into
   * world space to be consistent with three's results.
   *
   * @param {Ray} ray
   * @param {number|Material|Array<Material>} [materialOrSide=FrontSide]
   * @param {number} [near=0]
   * @param {number} [far=Infinity]
   * @returns {Array<Intersection>}
   */
  raycast(ray, materialOrSide = FrontSide, near = 0, far = Infinity) {
    const roots = this._roots;
    const intersects = [];
    const raycastFunc = this.indirect ? raycast_indirect : raycast;
    for (let i = 0, l = roots.length; i < l; i++) {
      raycastFunc(this, i, materialOrSide, ray, intersects, near, far);
    }
    return intersects;
  }
  /**
   * Returns the first raycast hit in the model. This is typically much faster than returning
   * all hits. See `raycast` for information on the side and material options as well as the
   * frame of the returned intersections.
   *
   * @param {Ray} ray
   * @param {number|Material|Array<Material>} [materialOrSide=FrontSide]
   * @param {number} [near=0]
   * @param {number} [far=Infinity]
   * @returns {Intersection|null}
   */
  raycastFirst(ray, materialOrSide = FrontSide, near = 0, far = Infinity) {
    const roots = this._roots;
    let closestResult = null;
    const raycastFirstFunc = this.indirect ? raycastFirst_indirect : raycastFirst;
    for (let i = 0, l = roots.length; i < l; i++) {
      const result = raycastFirstFunc(this, i, materialOrSide, ray, near, far);
      if (result != null && (closestResult == null || result.distance < closestResult.distance)) {
        closestResult = result;
      }
    }
    return closestResult;
  }
  /**
   * Returns whether or not the mesh intersects the given geometry.
   *
   * The `geometryToBvh` parameter is the transform of the geometry in the BVH's local frame.
   *
   * Performance improves considerably if the provided geometry also has a `boundsTree`.
   *
   * @param {BufferGeometry} otherGeometry
   * @param {Matrix4} geometryToBvh - Transform of `otherGeometry` into the local space of
   *   this BVH.
   * @returns {boolean}
   */
  intersectsGeometry(otherGeometry, geomToMesh) {
    let result = false;
    const roots = this._roots;
    const intersectsGeometryFunc = this.indirect ? intersectsGeometry_indirect : intersectsGeometry;
    for (let i = 0, l = roots.length; i < l; i++) {
      result = intersectsGeometryFunc(this, i, otherGeometry, geomToMesh);
      if (result) {
        break;
      }
    }
    return result;
  }
  /**
   * A generalized cast function that can be used to implement intersection logic for custom
   * shapes. This is used internally for `intersectsBox`, `intersectsSphere`, and more. The
   * function returns as soon as a triangle has been reported as intersected and returns `true`
   * if a triangle has been intersected.
   *
   * @param {Object} callbacks
   * @param {IntersectsBoundsCallback} callbacks.intersectsBounds
   * @param {IntersectsTriangleCallback} [callbacks.intersectsTriangle]
   * @param {IntersectsRangeCallback} [callbacks.intersectsRange]
   * @param {BoundsTraverseOrderCallback} [callbacks.boundsTraverseOrder]
   * @returns {boolean}
   */
  shapecast(callbacks) {
    const triangle4 = ExtendedTrianglePool.getPrimitive();
    const result = super.shapecast(
      {
        ...callbacks,
        intersectsPrimitive: callbacks.intersectsTriangle,
        scratchPrimitive: triangle4,
        // TODO: is the performance significant enough for the added complexity here?
        // can we just use one function?
        iterate: this.indirect ? iterateOverTriangles_indirect : iterateOverTriangles
      }
    );
    ExtendedTrianglePool.releasePrimitive(triangle4);
    return result;
  }
  /**
   * A generalized cast function that traverses two BVH structures simultaneously to perform
   * intersection tests between them. This is used internally by `intersectsGeometry`. The
   * function returns `true` as soon as a triangle pair has been reported as intersected by
   * the callbacks.
   *
   * `matrixToLocal` is a Matrix4 that transforms `otherBvh` into the local space of this BVH.
   * The other BVH's triangles are transformed by this matrix before intersection tests.
   *
   * @param {MeshBVH} otherBvh
   * @param {Matrix4} matrixToLocal - Transforms `otherBvh` into the local space of this BVH.
   * @param {Object} callbacks
   * @param {IntersectsRangesCallback} [callbacks.intersectsRanges]
   * @param {IntersectsTrianglesCallback} [callbacks.intersectsTriangles]
   * @returns {boolean}
   */
  bvhcast(otherBvh, matrixToLocal, callbacks) {
    let {
      intersectsRanges,
      intersectsTriangles
    } = callbacks;
    const triangle1 = ExtendedTrianglePool.getPrimitive();
    const indexAttr1 = this.geometry.index;
    const positionAttr1 = this.geometry.attributes.position;
    const assignTriangle1 = this.indirect ? (i1) => {
      const ti = this.resolveTriangleIndex(i1);
      setTriangle(triangle1, ti * 3, indexAttr1, positionAttr1);
    } : (i1) => {
      setTriangle(triangle1, i1 * 3, indexAttr1, positionAttr1);
    };
    const triangle23 = ExtendedTrianglePool.getPrimitive();
    const indexAttr2 = otherBvh.geometry.index;
    const positionAttr2 = otherBvh.geometry.attributes.position;
    const assignTriangle2 = otherBvh.indirect ? (i2) => {
      const ti2 = otherBvh.resolveTriangleIndex(i2);
      setTriangle(triangle23, ti2 * 3, indexAttr2, positionAttr2);
    } : (i2) => {
      setTriangle(triangle23, i2 * 3, indexAttr2, positionAttr2);
    };
    if (intersectsTriangles) {
      if (!(otherBvh instanceof _MeshBVH)) {
        throw new Error('MeshBVH: "intersectsTriangles" callback can only be used with another MeshBVH.');
      }
      const iterateOverDoubleTriangles = (offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2) => {
        for (let i2 = offset2, l2 = offset2 + count2; i2 < l2; i2++) {
          assignTriangle2(i2);
          triangle23.a.applyMatrix4(matrixToLocal);
          triangle23.b.applyMatrix4(matrixToLocal);
          triangle23.c.applyMatrix4(matrixToLocal);
          triangle23.needsUpdate = true;
          for (let i1 = offset1, l1 = offset1 + count1; i1 < l1; i1++) {
            assignTriangle1(i1);
            triangle1.needsUpdate = true;
            if (intersectsTriangles(triangle1, triangle23, i1, i2, depth1, nodeIndex1, depth2, nodeIndex2)) {
              return true;
            }
          }
        }
        return false;
      };
      if (intersectsRanges) {
        const originalIntersectsRanges = intersectsRanges;
        intersectsRanges = function(offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2) {
          if (!originalIntersectsRanges(offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2)) {
            return iterateOverDoubleTriangles(offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2);
          }
          return true;
        };
      } else {
        intersectsRanges = iterateOverDoubleTriangles;
      }
    }
    return super.bvhcast(otherBvh, matrixToLocal, { intersectsRanges });
  }
  /* Derived Cast Functions */
  /**
   * Returns whether or not the mesh intersects the given box.
   *
   * The `boxToBvh` parameter is the transform of the box in the meshes frame.
   *
   * @param {Box3} box
   * @param {Matrix4} boxToBvh - Transform of the box in the local space of this BVH.
   * @returns {boolean}
   */
  intersectsBox(box, boxToMesh) {
    _obb.set(box.min, box.max, boxToMesh);
    _obb.needsUpdate = true;
    return this.shapecast(
      {
        intersectsBounds: (box2) => _obb.intersectsBox(box2),
        intersectsTriangle: (tri) => _obb.intersectsTriangle(tri)
      }
    );
  }
  /**
   * Returns whether or not the mesh intersects the given sphere.
   *
   * @param {Sphere} sphere
   * @returns {boolean}
   */
  intersectsSphere(sphere) {
    return this.shapecast(
      {
        intersectsBounds: (box) => sphere.intersectsBox(box),
        intersectsTriangle: (tri) => tri.intersectsSphere(sphere)
      }
    );
  }
  /**
   * Computes the closest distance from the geometry to the mesh and puts the closest point on
   * the mesh in `target1` (in the frame of the BVH) and the closest point on the other
   * geometry in `target2` (in the geometry frame). If `target1` is not provided a new Object
   * is created and returned from the function.
   *
   * The `geometryToBvh` parameter is the transform of the geometry in the BVH's local frame.
   *
   * If a point is found that is closer than `minThreshold` then the function will return that
   * result early. Any triangles or points outside of `maxThreshold` are ignored. If no point
   * is found within the min / max thresholds then `null` is returned and the target objects
   * are not modified.
   *
   * The returned faceIndex in `target1` and `target2` can be used with the standalone function
   * `getTriangleHitPointInfo` to obtain more information like UV coordinates, triangle normal
   * and materialIndex.
   *
   * @note This function can be very slow if `geometry` does not have a `geometry.boundsTree`
   * computed.
   *
   * @param {BufferGeometry} otherGeometry
   * @param {Matrix4} geometryToBvh - Transform of `otherGeometry` into the local space of
   *   this BVH.
   * @param {HitPointInfo} [target1={}]
   * @param {HitPointInfo} [target2={}]
   * @param {number} [minThreshold=0]
   * @param {number} [maxThreshold=Infinity]
   * @returns {HitPointInfo|null}
   */
  closestPointToGeometry(otherGeometry, geometryToBvh, target1 = {}, target2 = {}, minThreshold = 0, maxThreshold = Infinity) {
    const closestPointToGeometryFunc = this.indirect ? closestPointToGeometry_indirect : closestPointToGeometry;
    return closestPointToGeometryFunc(
      this,
      otherGeometry,
      geometryToBvh,
      target1,
      target2,
      minThreshold,
      maxThreshold
    );
  }
  /**
   * Computes the closest distance from the point to the mesh and gives additional information
   * in `target`. The target can be left undefined to default to a new object which is
   * ultimately returned by the function.
   *
   * If a point is found that is closer than `minThreshold` then the function will return that
   * result early. Any triangles or points outside of `maxThreshold` are ignored. If no point
   * is found within the min / max thresholds then `null` is returned and the `target` object
   * is not modified.
   *
   * The returned faceIndex can be used with the standalone function `getTriangleHitPointInfo`
   * to obtain more information like UV coordinates, triangle normal and materialIndex.
   *
   * @param {Vector3} point
   * @param {HitPointInfo} [target={}]
   * @param {number} [minThreshold=0]
   * @param {number} [maxThreshold=Infinity]
   * @returns {HitPointInfo|null}
   */
  closestPointToPoint(point, target = {}, minThreshold = 0, maxThreshold = Infinity) {
    return closestPointToPoint(
      this,
      point,
      target,
      minThreshold,
      maxThreshold
    );
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ExtensionUtilities.js
import { Mesh, Points, Line, LineLoop, LineSegments, Sphere, BatchedMesh, REVISION as REVISION2 } from "three";
var IS_REVISION_166 = parseInt(REVISION2) >= 166;
var _raycastFunctions = {
  "Mesh": Mesh.prototype.raycast,
  "Line": Line.prototype.raycast,
  "LineSegments": LineSegments.prototype.raycast,
  "LineLoop": LineLoop.prototype.raycast,
  "Points": Points.prototype.raycast,
  "BatchedMesh": BatchedMesh.prototype.raycast
};
var _mesh = /* @__PURE__ */ new Mesh();
var _batchIntersects = [];
function acceleratedRaycast(raycaster, intersects) {
  if (this.isBatchedMesh) {
    acceleratedBatchedMeshRaycast.call(this, raycaster, intersects);
  } else {
    const { geometry } = this;
    if (geometry.boundsTree) {
      geometry.boundsTree.raycastObject3D(this, raycaster, intersects);
    } else {
      let raycastFunction;
      if (this instanceof Mesh) {
        raycastFunction = _raycastFunctions.Mesh;
      } else if (this instanceof LineSegments) {
        raycastFunction = _raycastFunctions.LineSegments;
      } else if (this instanceof LineLoop) {
        raycastFunction = _raycastFunctions.LineLoop;
      } else if (this instanceof Line) {
        raycastFunction = _raycastFunctions.Line;
      } else if (this instanceof Points) {
        raycastFunction = _raycastFunctions.Points;
      } else {
        throw new Error("BVH: Fallback raycast function not found.");
      }
      raycastFunction.call(this, raycaster, intersects);
    }
  }
}
function acceleratedBatchedMeshRaycast(raycaster, intersects) {
  if (this.boundsTrees) {
    const boundsTrees = this.boundsTrees;
    const drawInfo = this._drawInfo || this._instanceInfo;
    const drawRanges = this._drawRanges || this._geometryInfo;
    const matrixWorld = this.matrixWorld;
    _mesh.material = this.material;
    _mesh.geometry = this.geometry;
    const oldBoundsTree = _mesh.geometry.boundsTree;
    const oldDrawRange = _mesh.geometry.drawRange;
    if (_mesh.geometry.boundingSphere === null) {
      _mesh.geometry.boundingSphere = new Sphere();
    }
    for (let i = 0, l = drawInfo.length; i < l; i++) {
      if (!this.getVisibleAt(i)) {
        continue;
      }
      const geometryId = drawInfo[i].geometryIndex;
      _mesh.geometry.boundsTree = boundsTrees[geometryId];
      this.getMatrixAt(i, _mesh.matrixWorld).premultiply(matrixWorld);
      if (!_mesh.geometry.boundsTree) {
        this.getBoundingBoxAt(geometryId, _mesh.geometry.boundingBox);
        this.getBoundingSphereAt(geometryId, _mesh.geometry.boundingSphere);
        const drawRange = drawRanges[geometryId];
        _mesh.geometry.setDrawRange(drawRange.start, drawRange.count);
      }
      _mesh.raycast(raycaster, _batchIntersects);
      for (let j = 0, l2 = _batchIntersects.length; j < l2; j++) {
        const intersect = _batchIntersects[j];
        intersect.object = this;
        intersect.batchId = i;
        intersects.push(intersect);
      }
      _batchIntersects.length = 0;
    }
    _mesh.geometry.boundsTree = oldBoundsTree;
    _mesh.geometry.drawRange = oldDrawRange;
    _mesh.material = null;
    _mesh.geometry = null;
  } else {
    _raycastFunctions.BatchedMesh.call(this, raycaster, intersects);
  }
}
function computeBoundsTree(options = {}) {
  const { type = MeshBVH } = options;
  this.boundsTree = new type(this, options);
  return this.boundsTree;
}
function disposeBoundsTree() {
  this.boundsTree = null;
}

// src/platform.ts
function sendSanctumEvent(payload) {
  try {
    if (window.parent && window.parent !== window) {
      window.parent.postMessage(payload, "*");
    } else {
      window.postMessage(payload, "*");
    }
  } catch {
  }
}
function isEmbeddedInParent() {
  try {
    return window.parent !== window;
  } catch {
    return true;
  }
}

// src/audio/SanctumAudio.ts
var SanctumAudio = class {
  ctx = null;
  buffers = /* @__PURE__ */ new Map();
  ambientEl = null;
  started = false;
  loadingStarted = false;
  muted = false;
  unlockAndStart() {
    if (this.muted) return;
    if (!this.ctx) {
      const AudioCtx = window.AudioContext || window.webkitAudioContext;
      if (AudioCtx) {
        this.ctx = new AudioCtx();
      }
    }
    if (this.ctx && this.ctx.state === "suspended") {
      void this.ctx.resume().catch(() => {
      });
    }
    if (!this.loadingStarted) {
      this.loadingStarted = true;
      void this.preloadAll();
    }
    if (!this.started) {
      this.started = true;
      this.startAmbient();
    } else if (this.ambientEl && this.ambientEl.paused) {
      void this.ambientEl.play().catch(() => {
      });
    }
  }
  startAmbient() {
    try {
      const audio = new Audio("assets/audio/sanctum_ambient.mp3");
      audio.loop = true;
      audio.volume = 0.34;
      this.ambientEl = audio;
      void audio.play().catch(() => {
      });
    } catch {
    }
  }
  async preloadAll() {
    const names = [
      "candle_ignite",
      "relic_unlock",
      "wraith_banish",
      "prop_chime",
      "phase_shift"
    ];
    await Promise.all(
      names.map(async (name) => {
        if (!this.ctx) return;
        try {
          const res = await fetch(`assets/audio/${name}.wav`);
          if (!res.ok) return;
          const arr = await res.arrayBuffer();
          const buf = await this.ctx.decodeAudioData(arr);
          this.buffers.set(name, buf);
        } catch {
        }
      })
    );
  }
  play(name, volume = 0.55) {
    if (this.muted || !this.ctx) return;
    if (this.ctx.state === "suspended") {
      void this.ctx.resume().catch(() => {
      });
    }
    const buf = this.buffers.get(name);
    if (buf) {
      const src = this.ctx.createBufferSource();
      src.buffer = buf;
      const gain = this.ctx.createGain();
      gain.gain.value = volume;
      src.connect(gain);
      gain.connect(this.ctx.destination);
      src.start();
      return;
    }
    this.playFallbackSynth(name, volume);
  }
  playFallbackSynth(name, volume) {
    if (!this.ctx) return;
    const now = this.ctx.currentTime;
    const osc = this.ctx.createOscillator();
    const gain = this.ctx.createGain();
    const freqMap = {
      candle_ignite: 587.33,
      relic_unlock: 880,
      wraith_banish: 1174.66,
      prop_chime: 783.99,
      phase_shift: 440
    };
    osc.type = name === "wraith_banish" ? "triangle" : "sine";
    osc.frequency.setValueAtTime(freqMap[name], now);
    gain.gain.setValueAtTime(1e-3, now);
    gain.gain.exponentialRampToValueAtTime(volume * 0.25, now + 0.02);
    gain.gain.exponentialRampToValueAtTime(1e-4, now + 0.45);
    osc.connect(gain);
    gain.connect(this.ctx.destination);
    osc.start(now);
    osc.stop(now + 0.48);
  }
  dispose() {
    if (this.ambientEl) {
      this.ambientEl.pause();
      this.ambientEl = null;
    }
    if (this.ctx) {
      void this.ctx.close().catch(() => {
      });
      this.ctx = null;
    }
  }
};

// src/shaders/SanctumShaders.ts
import * as THREE from "three";
function createRainWindowMaterial() {
  return new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 },
      uMoonBoost: { value: 1 },
      uEmeraldTint: { value: 0 }
    },
    vertexShader: (
      /* glsl */
      `
      varying vec2 vUv;
      void main() {
        vUv = uv;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }
    `
    ),
    fragmentShader: (
      /* glsl */
      `
      uniform float uTime;
      uniform float uMoonBoost;
      uniform float uEmeraldTint;
      varying vec2 vUv;

      float hash(vec2 p) {
        return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
      }

      float noise(vec2 p) {
        vec2 i = floor(p);
        vec2 f = fract(p);
        f = f * f * (3.0 - 2.0 * f);
        float a = hash(i);
        float b = hash(i + vec2(1.0, 0.0));
        float c = hash(i + vec2(0.0, 1.0));
        float d = hash(i + vec2(1.0, 1.0));
        return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
      }

      float rainLayer(vec2 uv, float scale, float speed, float time) {
        vec2 st = uv * vec2(scale * 2.2, scale * 0.45);
        float colId = floor(st.x);
        float colRand = hash(vec2(colId, scale));
        st.y += time * speed * (0.75 + 0.5 * colRand) + colRand * 17.0;
        vec2 cell = fract(st);
        float cellId = floor(st.y);
        float seed = hash(vec2(colId, cellId));

        float xOff = 0.5 + 0.22 * sin(st.y * 2.5 + seed * 6.28);
        float dx = abs(cell.x - xOff);
        float drop = smoothstep(0.11, 0.015, dx) * smoothstep(0.0, 0.25, cell.y) * smoothstep(1.0, 0.15, cell.y);
        float head = smoothstep(0.16, 0.02, length(vec2((cell.x - xOff) * 1.1, (cell.y - 0.16) * 2.2)));
        return (drop * 0.65 + head * 1.15) * step(0.28, seed);
      }

      void main() {
        vec2 uv = vUv;

        // Midnight storm sky gradient with subtle silver-blue depth
        vec3 skyBot = vec3(0.035, 0.07, 0.18);
        vec3 skyTop = vec3(0.08, 0.16, 0.38);
        vec3 col = mix(skyBot, skyTop, smoothstep(0.0, 1.0, uv.y));

        // Glowing full moon in upper pane
        vec2 moonPos = vec2(0.56, 0.68);
        float distMoon = length((uv - moonPos) * vec2(0.75, 1.0));
        float moonDisc = smoothstep(0.125, 0.105, distMoon);
        float moonHalo = exp(-distMoon * 4.2) * 0.95 + exp(-distMoon * 1.65) * 0.32;

        // Drifting night clouds
        float cloud = noise(uv * vec2(3.5, 5.0) + vec2(uTime * 0.035, 0.0));
        float cloud2 = noise(uv * vec2(7.0, 9.0) - vec2(uTime * 0.055, 0.0));
        float clouds = mix(cloud, cloud2, 0.4) * 0.55;

        vec3 moonColor = mix(vec3(0.42, 0.68, 1.0), vec3(0.32, 0.90, 0.72), uEmeraldTint * 0.45);
        col += moonColor * moonHalo * (0.88 - clouds * 0.36) * uMoonBoost;
        col = mix(col, vec3(0.76, 0.88, 1.0) * uMoonBoost, moonDisc * (1.0 - clouds * 0.30));

        // Faint leaded diamond lattice
        vec2 diag1 = abs(fract((uv * vec2(8.0, 14.0)) + vec2(uv.y * 6.0, 0.0)) - 0.5);
        vec2 diag2 = abs(fract((uv * vec2(8.0, 14.0)) - vec2(uv.y * 6.0, 0.0)) - 0.5);
        float lead = smoothstep(0.045, 0.012, min(diag1.x, diag2.x));
        col = mix(col, vec3(0.015, 0.02, 0.04), lead * 0.65);

        // Multi-layered animated rain streaks sliding down glass
        float r1 = rainLayer(uv, 14.0, 1.35, uTime);
        float r2 = rainLayer(uv + vec2(0.37, 0.11), 22.0, 1.85, uTime);
        float streaks = clamp(r1 + r2 * 0.75, 0.0, 1.4);
        col += moonColor * streaks * (0.44 + 0.38 * moonHalo) * uMoonBoost;

        // Wet edge vignette
        float edge = smoothstep(0.0, 0.12, uv.x) * smoothstep(1.0, 0.88, uv.x) * smoothstep(0.0, 0.08, uv.y);
        col *= mix(0.45, 1.0, edge);

        gl_FragColor = vec4(col, 0.95);
      }
    `
    ),
    transparent: true,
    depthWrite: true
  });
}
function createCandleFlameMaterial(isCore = false) {
  return new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 },
      uSeed: { value: 0 },
      uLit: { value: 0 },
      uFlare: { value: 0 },
      uIsCore: { value: isCore ? 1 : 0 }
    },
    vertexShader: (
      /* glsl */
      `
      uniform float uTime;
      uniform float uSeed;
      uniform float uLit;
      uniform float uFlare;
      uniform float uIsCore;
      varying vec2 vUv;
      varying vec3 vNormal;
      varying vec3 vViewDir;
      void main() {
        vUv = uv;
        vec3 pos = position;
        float h = smoothstep(0.0, 1.0, uv.y);
        float swayAmp = mix(0.016, 0.009, uIsCore);
        float sway = sin(uTime * 7.8 + uSeed * 6.28 + pos.y * 14.0) * swayAmp * h;
        float swayZ = cos(uTime * 6.4 + uSeed * 4.1 + pos.y * 11.0) * (swayAmp * 0.75) * h;
        pos.x += sway;
        pos.z += swayZ;
        float pulse = 1.0 + 0.09 * sin(uTime * 11.5 + uSeed * 3.1) + uFlare * 0.48;
        pos *= uLit * pulse;

        vec4 mvPos = modelViewMatrix * vec4(pos, 1.0);
        vNormal = normalize(normalMatrix * normal);
        vViewDir = normalize(-mvPos.xyz);
        gl_Position = projectionMatrix * mvPos;
      }
    `
    ),
    fragmentShader: (
      /* glsl */
      `
      uniform float uTime;
      uniform float uSeed;
      uniform float uLit;
      uniform float uFlare;
      uniform float uIsCore;
      varying vec2 vUv;
      varying vec3 vNormal;
      varying vec3 vViewDir;
      void main() {
        if (uLit <= 0.01) discard;
        float y = clamp(vUv.y, 0.0, 1.0);
        float facing = abs(dot(normalize(vNormal), normalize(vViewDir)));

        vec3 col;
        float alpha;
        float flicker = 0.92 + 0.14 * sin(uTime * 13.5 + uSeed * 5.0) + 0.06 * cos(uTime * 23.0 + uSeed);

        if (uIsCore > 0.5) {
          vec3 hot = vec3(1.0, 0.94, 0.76);
          vec3 gold = vec3(1.0, 0.68, 0.18);
          col = mix(hot, gold, smoothstep(0.15, 0.85, y)) * (1.28 + uFlare * 0.75) * flicker;
          alpha = smoothstep(0.0, 0.16, y) * smoothstep(1.0, 0.22, y) * pow(facing, 0.75) * uLit;
        } else {
          vec3 baseCol = vec3(0.45, 0.58, 1.0);
          vec3 midCol = vec3(1.0, 0.52, 0.12);
          vec3 tipCol = vec3(0.76, 0.34, 1.0);
          col = mix(baseCol, midCol, smoothstep(0.02, 0.28, y));
          col = mix(col, tipCol, smoothstep(0.55, 0.96, y));
          col *= (1.05 + uFlare * 0.7) * flicker;
          alpha = smoothstep(0.0, 0.14, y) * smoothstep(1.0, 0.24, y) * (0.35 + 0.65 * facing) * 0.76 * uLit;
        }

        gl_FragColor = vec4(col, alpha);
      }
    `
    ),
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    side: THREE.DoubleSide
  });
}
function createFireFlameMaterial() {
  return new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 }
    },
    vertexShader: (
      /* glsl */
      `
      uniform float uTime;
      varying vec2 vUv;
      void main() {
        vUv = uv;
        vec3 pos = position;
        float h = clamp(uv.y, 0.0, 1.0);
        pos.x += sin(uTime * 8.0 + pos.y * 6.0 + pos.z * 5.0) * 0.045 * h;
        pos.z += cos(uTime * 6.5 + pos.x * 7.0) * 0.03 * h;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(pos, 1.0);
      }
    `
    ),
    fragmentShader: (
      /* glsl */
      `
      uniform float uTime;
      varying vec2 vUv;

      float hash(vec2 p) {
        return fract(sin(dot(p, vec2(41.3, 289.1))) * 43758.5453);
      }

      float noise(vec2 p) {
        vec2 i = floor(p);
        vec2 f = fract(p);
        f = f * f * (3.0 - 2.0 * f);
        return mix(
          mix(hash(i), hash(i + vec2(1.0, 0.0)), f.x),
          mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), f.x),
          f.y
        );
      }

      void main() {
        vec2 uv = vUv;
        float n1 = noise(vec2(uv.x * 5.5, uv.y * 4.5 - uTime * 3.8));
        float n2 = noise(vec2(uv.x * 11.0 + 3.1, uv.y * 8.0 - uTime * 5.4));
        float shape = (1.0 - abs(uv.x - 0.5) * 2.0);
        float flame = smoothstep(0.18, 0.72, shape * (1.0 - uv.y * 0.82) + (n1 * 0.42 + n2 * 0.25) - 0.22);
        if (flame < 0.02) discard;

        vec3 core = vec3(1.0, 0.86, 0.46);
        vec3 mid = vec3(1.0, 0.42, 0.06);
        vec3 outer = vec3(0.80, 0.12, 0.02);
        vec3 col = mix(outer, mid, smoothstep(0.15, 0.6, flame));
        col = mix(col, core, smoothstep(0.6, 0.95, flame) * (1.0 - uv.y * 0.7));

        gl_FragColor = vec4(col * 1.28, flame * 0.88);
      }
    `
    ),
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    side: THREE.DoubleSide
  });
}
function createMoonShaftMaterial(isCone = false) {
  return new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 },
      uColor: { value: new THREE.Color(8961279) },
      uOpacity: { value: 0.14 },
      uIsCone: { value: isCone ? 1 : 0 }
    },
    vertexShader: (
      /* glsl */
      `
      varying vec2 vUv;
      varying vec3 vNormal;
      varying vec3 vViewDir;
      void main() {
        vUv = uv;
        vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
        vNormal = normalize(normalMatrix * normal);
        vViewDir = normalize(-mvPos.xyz);
        gl_Position = projectionMatrix * mvPos;
      }
    `
    ),
    fragmentShader: (
      /* glsl */
      `
      uniform float uTime;
      uniform vec3 uColor;
      uniform float uOpacity;
      uniform float uIsCone;
      varying vec2 vUv;
      varying vec3 vNormal;
      varying vec3 vViewDir;

      void main() {
        float facing = abs(dot(normalize(vNormal), normalize(vViewDir)));
        float radialFade = mix(
          smoothstep(0.0, 0.36, vUv.x) * smoothstep(1.0, 0.64, vUv.x),
          pow(facing, 1.45),
          uIsCone
        );
        float vertFade = smoothstep(0.0, 0.28, vUv.y) * smoothstep(1.0, 0.78, vUv.y);
        float streak = 0.80 + 0.20 * sin(vUv.x * 22.0 + uTime * 0.45) * cos(vUv.y * 5.0 - uTime * 0.3);
        float a = radialFade * vertFade * streak * uOpacity;
        vec3 silverBlue = mix(uColor, vec3(0.88, 0.94, 1.0), 0.30);
        gl_FragColor = vec4(silverBlue, a);
      }
    `
    ),
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    side: THREE.DoubleSide
  });
}
function createWraithMaterial(isCore = false) {
  return new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 },
      uHover: { value: 0 },
      uSeed: { value: 0 },
      uIsCore: { value: isCore ? 1 : 0 }
    },
    vertexShader: (
      /* glsl */
      `
      uniform float uTime;
      uniform float uSeed;
      uniform float uIsCore;
      varying vec3 vNormal;
      varying vec3 vViewDir;
      varying vec2 vUv;
      void main() {
        vUv = uv;
        vec3 pos = position;
        float hem = smoothstep(0.75, 0.0, uv.y);
        float sway = sin(uTime * 3.8 + uSeed + pos.y * 7.5 + pos.x * 5.0) * (0.022 + 0.045 * hem);
        float flutter = cos(uTime * 4.9 + uSeed * 1.7 + pos.z * 8.0) * 0.024 * hem;
        pos.x += sway;
        pos.z += flutter;
        if (uIsCore < 0.5) {
          pos += normal * (sin(uTime * 5.4 + uv.x * 12.56 + uv.y * 7.0) * 0.015 * hem);
        }
        vec4 mvPos = modelViewMatrix * vec4(pos, 1.0);
        vNormal = normalize(normalMatrix * normal);
        vViewDir = normalize(-mvPos.xyz);
        gl_Position = projectionMatrix * mvPos;
      }
    `
    ),
    fragmentShader: (
      /* glsl */
      `
      uniform float uTime;
      uniform float uHover;
      uniform float uSeed;
      uniform float uIsCore;
      varying vec3 vNormal;
      varying vec3 vViewDir;
      varying vec2 vUv;
      void main() {
        float ndotv = abs(dot(normalize(vNormal), normalize(vViewDir)));
        float fresnel = pow(1.0 - ndotv, 1.85);
        float wisp = 0.55 + 0.45 * sin(vUv.x * 18.84 + vUv.y * 8.0 - uTime * 3.6 + uSeed);
        float pulse = 0.85 + 0.15 * sin(uTime * 4.2 + uSeed);

        vec3 violet = vec3(0.44, 0.16, 0.96);
        vec3 cyan = vec3(0.16, 0.94, 1.0);
        vec3 hoverGold = vec3(1.0, 0.86, 0.38);

        if (uIsCore > 0.5) {
          // Soft translucent inner wisp (never hard-edged or opaque)
          float softCenter = pow(ndotv, 2.2);
          vec3 coreCol = mix(violet, cyan, 0.55 + 0.35 * fresnel);
          coreCol = mix(coreCol, hoverGold, uHover * 0.55);
          float coreAlpha = softCenter * (0.22 + uHover * 0.22) * pulse;
          gl_FragColor = vec4(coreCol * 0.95, coreAlpha);
        } else {
          // Translucent violet-cyan spectral cloak with soft torn hem
          float vertFade = smoothstep(0.0, 0.36, vUv.y) * smoothstep(1.0, 0.90, vUv.y);
          vec3 rimCol = mix(cyan, hoverGold, uHover * 0.60);
          vec3 col = mix(violet, rimCol, clamp(fresnel * 1.25 + 0.18, 0.0, 1.0));
          float alpha = clamp((0.05 + fresnel * 0.58) * wisp * vertFade + uHover * 0.14 * vertFade, 0.0, 0.62);
          gl_FragColor = vec4(col * (0.98 + uHover * 0.55) * pulse, alpha);
        }
      }
    `
    ),
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    side: THREE.DoubleSide
  });
}
function createDustMoteMaterial() {
  return new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 },
      uPixelRatio: { value: 1 },
      uTint: { value: new THREE.Color(10208511) }
    },
    vertexShader: (
      /* glsl */
      `
      attribute float aScale;
      attribute float aPhase;
      uniform float uTime;
      uniform float uPixelRatio;
      varying float vAlpha;
      void main() {
        vec3 pos = position;
        pos.y += mod(uTime * 0.065 + aPhase * 3.0, 2.8) - 1.4;
        pos.x += sin(uTime * 0.45 + aPhase * 6.28) * 0.16;
        pos.z += cos(uTime * 0.38 + aPhase * 5.13) * 0.14;
        vec4 mvPos = modelViewMatrix * vec4(pos, 1.0);
        gl_Position = projectionMatrix * mvPos;
        gl_PointSize = aScale * uPixelRatio * (180.0 / max(1.0, -mvPos.z));
        vAlpha = 0.28 + 0.32 * sin(uTime * 1.4 + aPhase * 9.0);
      }
    `
    ),
    fragmentShader: (
      /* glsl */
      `
      uniform vec3 uTint;
      varying float vAlpha;
      void main() {
        float d = length(gl_PointCoord - vec2(0.5));
        if (d > 0.5) discard;
        float glow = pow(1.0 - d * 2.0, 2.0);
        gl_FragColor = vec4(uTint * 1.4, glow * vAlpha);
      }
    `
    ),
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending
  });
}
function createGoldenMoteMaterial() {
  return new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 },
      uPixelRatio: { value: 1 }
    },
    vertexShader: (
      /* glsl */
      `
      attribute float aPhase;
      attribute float aRadius;
      attribute float aScale;
      uniform float uTime;
      uniform float uPixelRatio;
      varying float vAlpha;
      void main() {
        float cycle = fract(uTime * 0.28 + aPhase);
        float angle = aPhase * 6.2831 + uTime * 0.85;
        vec3 pos = position;
        pos.x += cos(angle) * aRadius * (0.65 + 0.45 * cycle);
        pos.z += sin(angle) * aRadius * 0.65;
        pos.y += cycle * 0.62;
        vec4 mvPos = modelViewMatrix * vec4(pos, 1.0);
        gl_Position = projectionMatrix * mvPos;
        gl_PointSize = aScale * uPixelRatio * (165.0 / max(1.0, -mvPos.z));
        vAlpha = smoothstep(0.0, 0.18, cycle) * smoothstep(1.0, 0.45, cycle) * 0.92;
      }
    `
    ),
    fragmentShader: (
      /* glsl */
      `
      varying float vAlpha;
      void main() {
        float d = length(gl_PointCoord - vec2(0.5));
        if (d > 0.5) discard;
        float glow = pow(1.0 - d * 2.0, 1.8);
        vec3 col = mix(vec3(1.0, 0.74, 0.22), vec3(1.0, 0.95, 0.72), glow);
        gl_FragColor = vec4(col * 1.8, glow * vAlpha);
      }
    `
    ),
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending
  });
}

// src/scene/SanctumDetails.ts
import * as THREE2 from "three";
function createGrimoirePageTextures() {
  const w = 1024;
  const h = 512;
  const colorCanvas = document.createElement("canvas");
  colorCanvas.width = w;
  colorCanvas.height = h;
  const ctx = colorCanvas.getContext("2d");
  const emCanvas = document.createElement("canvas");
  emCanvas.width = w;
  emCanvas.height = h;
  const ectx = emCanvas.getContext("2d");
  const bg = ctx.createLinearGradient(0, 0, w, 0);
  bg.addColorStop(0, "#5a462c");
  bg.addColorStop(0.1, "#7a6240");
  bg.addColorStop(0.45, "#866c47");
  bg.addColorStop(0.5, "#46341e");
  bg.addColorStop(0.55, "#866c47");
  bg.addColorStop(0.9, "#7a6240");
  bg.addColorStop(1, "#5a462c");
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, w, h);
  for (let i = 0; i < 400; i++) {
    const rx2 = i * 73 % w;
    const ry2 = i * 139 % h;
    const rr = 8 + i % 24;
    ctx.fillStyle = i % 2 === 0 ? "rgba(130, 95, 52, 0.04)" : "rgba(255, 248, 226, 0.05)";
    ctx.beginPath();
    ctx.arc(rx2, ry2, rr, 0, Math.PI * 2);
    ctx.fill();
  }
  ectx.fillStyle = "#000000";
  ectx.fillRect(0, 0, w, h);
  const drawGlow = (drawFn) => {
    drawFn(ctx, false);
    drawFn(ectx, true);
  };
  drawGlow((c, isEm) => {
    c.strokeStyle = isEm ? "#ffd45a" : "#8b6220";
    c.lineWidth = isEm ? 4 : 3;
    c.strokeRect(28, 28, 456, 456);
    c.strokeRect(540, 28, 456, 456);
    c.lineWidth = 1.5;
    c.strokeStyle = isEm ? "#ffb838" : "#7a541a";
    c.strokeRect(38, 38, 436, 436);
    c.strokeRect(550, 38, 436, 436);
  });
  const lx = 256;
  const ly = 220;
  drawGlow((c, isEm) => {
    c.save();
    c.translate(lx, ly);
    c.strokeStyle = isEm ? "#ffe078" : "#8b5c18";
    c.fillStyle = isEm ? "#ffe078" : "#6c4212";
    for (const r of [128, 114, 86, 52, 22]) {
      c.lineWidth = r === 128 || r === 86 ? 3 : 1.8;
      c.beginPath();
      c.arc(0, 0, r, 0, Math.PI * 2);
      c.stroke();
    }
    for (let i = 0; i < 12; i++) {
      const ang = i / 12 * Math.PI * 2;
      c.beginPath();
      c.moveTo(Math.cos(ang) * 114, Math.sin(ang) * 114);
      c.lineTo(Math.cos(ang) * 128, Math.sin(ang) * 128);
      c.stroke();
      const gx = Math.cos(ang + Math.PI / 12) * 100;
      const gy = Math.sin(ang + Math.PI / 12) * 100;
      c.beginPath();
      c.arc(gx, gy, 3.2, 0, Math.PI * 2);
      c.fill();
    }
    for (const rot of [0, Math.PI]) {
      c.beginPath();
      for (let k = 0; k < 3; k++) {
        const a = rot + k / 3 * Math.PI * 2 - Math.PI / 2;
        const px = Math.cos(a) * 86;
        const py = Math.sin(a) * 86;
        if (k === 0) c.moveTo(px, py);
        else c.lineTo(px, py);
      }
      c.closePath();
      c.lineWidth = 2.4;
      c.stroke();
    }
    c.restore();
  });
  ctx.strokeStyle = "#4e351c";
  ctx.lineWidth = 2.2;
  for (let row = 0; row < 4; row++) {
    const yy = 382 + row * 20;
    ctx.beginPath();
    ctx.moveTo(72, yy);
    for (let x = 76; x < 440; x += 14) {
      const jitter = Math.sin(x * 0.35 + row * 2.1) * 3.5;
      ctx.lineTo(x, yy + jitter);
    }
    ctx.stroke();
  }
  drawGlow((c, isEm) => {
    c.fillStyle = isEm ? "#ffd45e" : "#9c6818";
    c.fillRect(58, 376, 10, 26);
    c.fillRect(190, 396, 48, 5);
    c.fillRect(280, 416, 62, 5);
  });
  const rx = 768;
  const ry = 200;
  drawGlow((c, isEm) => {
    c.save();
    c.translate(rx, ry);
    c.strokeStyle = isEm ? "#ffdf70" : "#855816";
    c.fillStyle = isEm ? "#ffdf70" : "#734a14";
    c.lineWidth = 2.6;
    c.beginPath();
    c.arc(0, 0, 118, 0, Math.PI * 2);
    c.stroke();
    c.lineWidth = 1.6;
    c.beginPath();
    c.arc(0, 0, 96, 0, Math.PI * 2);
    c.stroke();
    c.lineWidth = 2.4;
    c.beginPath();
    for (let i = 0; i <= 8; i++) {
      const a = i * 3 / 8 * Math.PI * 2 - Math.PI / 2;
      const px = Math.cos(a) * 96;
      const py = Math.sin(a) * 96;
      if (i === 0) c.moveTo(px, py);
      else c.lineTo(px, py);
    }
    c.stroke();
    for (let i = 0; i < 4; i++) {
      const a = i / 4 * Math.PI * 2;
      const mx = Math.cos(a) * 107;
      const my = Math.sin(a) * 107;
      c.beginPath();
      c.arc(mx, my, 7.5, 0, Math.PI * 2);
      c.fill();
    }
    c.restore();
    c.strokeStyle = isEm ? "#ffc94a" : "#7e5418";
    c.lineWidth = 2.2;
    for (const cx of [645, 768, 891]) {
      c.beginPath();
      c.arc(cx, 396, 26, 0, Math.PI * 2);
      c.stroke();
      c.beginPath();
      c.moveTo(cx - 14, 396);
      c.lineTo(cx, 382);
      c.lineTo(cx + 14, 396);
      c.lineTo(cx, 410);
      c.closePath();
      c.stroke();
    }
  });
  ctx.strokeStyle = "#4e351c";
  ctx.lineWidth = 2;
  for (let row = 0; row < 2; row++) {
    const yy = 342 + row * 18;
    ctx.beginPath();
    ctx.moveTo(580, yy);
    for (let x = 584; x < 955; x += 14) {
      ctx.lineTo(x, yy + Math.cos(x * 0.4 + row) * 3);
    }
    ctx.stroke();
  }
  const map = new THREE2.CanvasTexture(colorCanvas);
  map.colorSpace = THREE2.SRGBColorSpace;
  map.anisotropy = 4;
  const emissiveMap = new THREE2.CanvasTexture(emCanvas);
  emissiveMap.colorSpace = THREE2.SRGBColorSpace;
  emissiveMap.anisotropy = 4;
  return { map, emissiveMap };
}
function createGrimoireSpellbook() {
  const group = new THREE2.Group();
  const { map, emissiveMap } = createGrimoirePageTextures();
  const leatherMat = new THREE2.MeshStandardMaterial({
    color: 3873561,
    roughness: 0.62,
    metalness: 0.08
  });
  const brassMat = new THREE2.MeshStandardMaterial({
    color: 14264908,
    roughness: 0.28,
    metalness: 0.86
  });
  const giltEdgeMat = new THREE2.MeshStandardMaterial({
    color: 13212742,
    roughness: 0.42,
    metalness: 0.55
  });
  const ribbonMat = new THREE2.MeshStandardMaterial({
    color: 9379116,
    roughness: 0.72,
    metalness: 0.05
  });
  const coverGeo = new THREE2.BoxGeometry(0.3, 0.018, 0.4);
  const coverL = new THREE2.Mesh(coverGeo, leatherMat);
  coverL.position.set(-0.155, 0.014, 0);
  coverL.rotation.z = -0.09;
  coverL.castShadow = true;
  coverL.receiveShadow = true;
  group.add(coverL);
  const coverR = new THREE2.Mesh(coverGeo, leatherMat);
  coverR.position.set(0.155, 0.014, 0);
  coverR.rotation.z = 0.09;
  coverR.castShadow = true;
  coverR.receiveShadow = true;
  group.add(coverR);
  const spineGeo = new THREE2.CylinderGeometry(0.026, 0.026, 0.405, 12, 1, false, 0, Math.PI);
  spineGeo.rotateX(Math.PI / 2);
  spineGeo.rotateZ(Math.PI);
  const spine = new THREE2.Mesh(spineGeo, leatherMat);
  spine.position.set(0, 0.015, 0);
  spine.castShadow = true;
  group.add(spine);
  for (const rz of [-0.14, -0.07, 0, 0.07, 0.14]) {
    const rib = new THREE2.Mesh(new THREE2.BoxGeometry(0.048, 0.012, 0.014), brassMat);
    rib.position.set(0, 8e-3, rz);
    group.add(rib);
  }
  const cornerGeo = new THREE2.BoxGeometry(0.036, 0.022, 0.036);
  const corners = [
    [-0.29, 0.026, -0.185, -0.09],
    [-0.29, 0.026, 0.185, -0.09],
    [0.29, 0.026, -0.185, 0.09],
    [0.29, 0.026, 0.185, 0.09]
  ];
  for (const [cx, cy, cz, rotZ] of corners) {
    const c = new THREE2.Mesh(cornerGeo, brassMat);
    c.position.set(cx, cy, cz);
    c.rotation.z = rotZ;
    group.add(c);
  }
  const stackGeo = new THREE2.BoxGeometry(0.265, 0.034, 0.365);
  const stackL = new THREE2.Mesh(stackGeo, giltEdgeMat);
  stackL.position.set(-0.142, 0.036, 0);
  stackL.rotation.z = -0.08;
  stackL.castShadow = true;
  stackL.receiveShadow = true;
  group.add(stackL);
  const stackR = new THREE2.Mesh(stackGeo, giltEdgeMat);
  stackR.position.set(0.142, 0.036, 0);
  stackR.rotation.z = 0.08;
  stackR.castShadow = true;
  stackR.receiveShadow = true;
  group.add(stackR);
  const buildCurvedPage = (isLeft) => {
    const geo = new THREE2.PlaneGeometry(0.265, 0.362, 16, 4);
    geo.rotateX(-Math.PI / 2);
    const pos = geo.attributes.position;
    const uv = geo.attributes.uv;
    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i);
      const t = isLeft ? (0.1325 - x) / 0.265 : (x + 0.1325) / 0.265;
      const arch = Math.sin(t * Math.PI) * 0.022 + (1 - t) * -8e-3;
      pos.setY(i, arch);
      const origU = uv.getX(i);
      uv.setX(i, isLeft ? origU * 0.49 : 0.51 + origU * 0.49);
    }
    geo.computeVertexNormals();
    const mat = new THREE2.MeshStandardMaterial({
      map,
      emissiveMap,
      emissive: new THREE2.Color(16763213),
      emissiveIntensity: 0.95,
      roughness: 0.85,
      metalness: 0.04
    });
    const mesh = new THREE2.Mesh(geo, mat);
    mesh.position.set(isLeft ? -0.14 : 0.14, 0.054, 0);
    mesh.rotation.z = isLeft ? -0.08 : 0.08;
    mesh.receiveShadow = true;
    return { mesh, mat };
  };
  const leftPage = buildCurvedPage(true);
  const rightPage = buildCurvedPage(false);
  group.add(leftPage.mesh);
  group.add(rightPage.mesh);
  const ribbonGeo = new THREE2.BoxGeometry(0.016, 4e-3, 0.24);
  const ribbon = new THREE2.Mesh(ribbonGeo, ribbonMat);
  ribbon.position.set(0.015, 0.042, 0.16);
  ribbon.rotation.set(0.18, 0.08, 0);
  group.add(ribbon);
  const glowLight = new THREE2.PointLight(16763736, 0.45, 1.35, 2);
  glowLight.position.set(0, 0.24, 0);
  group.add(glowLight);
  const moteCount = 52;
  const positions = new Float32Array(moteCount * 3);
  const phases = new Float32Array(moteCount);
  const radii = new Float32Array(moteCount);
  const scales = new Float32Array(moteCount);
  for (let i = 0; i < moteCount; i++) {
    positions[i * 3] = (Math.random() - 0.5) * 0.18;
    positions[i * 3 + 1] = 0.07;
    positions[i * 3 + 2] = (Math.random() - 0.5) * 0.18;
    phases[i] = Math.random();
    radii[i] = 0.06 + Math.random() * 0.18;
    scales[i] = 0.075 + Math.random() * 0.065;
  }
  const moteGeo = new THREE2.BufferGeometry();
  moteGeo.setAttribute("position", new THREE2.BufferAttribute(positions, 3));
  moteGeo.setAttribute("aPhase", new THREE2.BufferAttribute(phases, 1));
  moteGeo.setAttribute("aRadius", new THREE2.BufferAttribute(radii, 1));
  moteGeo.setAttribute("aScale", new THREE2.BufferAttribute(scales, 1));
  const moteMat = createGoldenMoteMaterial();
  const motes = new THREE2.Points(moteGeo, moteMat);
  motes.frustumCulled = false;
  group.add(motes);
  return {
    group,
    pageMats: [leftPage.mat, rightPage.mat],
    moteMat,
    glowLight
  };
}
function createPedestalRuneTexture() {
  const size = 512;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, size, size);
  ctx.translate(size / 2, size / 2);
  ctx.strokeStyle = "#ffffff";
  ctx.fillStyle = "#ffffff";
  for (const [r, lw] of [
    [238, 6],
    [222, 2.5],
    [186, 4],
    [152, 2]
  ]) {
    ctx.lineWidth = lw;
    ctx.beginPath();
    ctx.arc(0, 0, r, 0, Math.PI * 2);
    ctx.stroke();
  }
  for (let i = 0; i < 16; i++) {
    const a = i / 16 * Math.PI * 2;
    ctx.lineWidth = i % 2 === 0 ? 4 : 2;
    ctx.beginPath();
    ctx.moveTo(Math.cos(a) * 186, Math.sin(a) * 186);
    ctx.lineTo(Math.cos(a) * 222, Math.sin(a) * 222);
    ctx.stroke();
    const ga = a + Math.PI / 16;
    const gx = Math.cos(ga) * 204;
    const gy = Math.sin(ga) * 204;
    ctx.save();
    ctx.translate(gx, gy);
    ctx.rotate(ga + Math.PI / 2);
    ctx.lineWidth = 2.6;
    ctx.beginPath();
    ctx.moveTo(-6, -8);
    ctx.lineTo(0, 8);
    ctx.lineTo(6, -8);
    ctx.moveTo(-5, 0);
    ctx.lineTo(5, 0);
    ctx.stroke();
    ctx.restore();
  }
  ctx.lineWidth = 2.6;
  for (const offset of [0, Math.PI / 4]) {
    ctx.beginPath();
    for (let k = 0; k < 4; k++) {
      const a = offset + k / 4 * Math.PI * 2;
      const px = Math.cos(a) * 186;
      const py = Math.sin(a) * 186;
      if (k === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.closePath();
    ctx.stroke();
  }
  const tex = new THREE2.CanvasTexture(canvas);
  tex.colorSpace = THREE2.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}
function createRadialGlowTexture(innerHex, outerHex) {
  const size = 256;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");
  const grad = ctx.createRadialGradient(size / 2, size / 2, 4, size / 2, size / 2, size / 2);
  grad.addColorStop(0, innerHex);
  grad.addColorStop(0.38, outerHex);
  grad.addColorStop(1, "rgba(0,0,0,0)");
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE2.CanvasTexture(canvas);
  tex.colorSpace = THREE2.SRGBColorSpace;
  return tex;
}
function enhanceRelicVisuals(propName, relicGroup) {
  let lightColor = 16764782;
  let baseColor = new THREE2.Color(16764782);
  let orbitGroup;
  let pulseMat;
  relicGroup.traverse((obj) => {
    if (!(obj instanceof THREE2.Mesh)) return;
    const mat = obj.material;
    if (!(mat instanceof THREE2.MeshStandardMaterial)) return;
    const name = mat.name.toLowerCase();
    if (propName === "relic_hourglass") {
      lightColor = 16760136;
      baseColor.setHex(16763228);
      if (name.includes("obsidian")) {
        mat.color.setHex(1446948);
        mat.roughness = 0.14;
        mat.metalness = 0.36;
        mat.emissive.setHex(2233412);
        mat.emissiveIntensity = 0.25;
      } else if (name.includes("brass")) {
        mat.color.setHex(15252832);
        mat.roughness = 0.24;
        mat.metalness = 0.88;
        mat.emissive.setHex(3810822);
        mat.emissiveIntensity = 0.18;
      } else if (name.includes("glass")) {
        mat.color.setHex(13363455);
        mat.transparent = true;
        mat.opacity = 0.28;
        mat.roughness = 0.08;
        mat.metalness = 0.12;
      } else if (name.includes("sand")) {
        mat.color.setHex(16769140);
        mat.emissive.setHex(16758832);
        mat.emissiveIntensity = 1.25;
      }
    } else if (propName === "relic_raven_skull") {
      lightColor = 4976383;
      baseColor.setHex(5436159);
      if (name.includes("bone")) {
        mat.color.setHex(15590091);
        mat.roughness = 0.48;
        mat.emissive.setHex(1978962);
        mat.emissiveIntensity = 0.3;
      } else if (name.includes("brass")) {
        mat.color.setHex(14463060);
        mat.roughness = 0.28;
        mat.metalness = 0.85;
      } else if (name.includes("spectral") || name.includes("eye")) {
        if (!name.includes("hollow")) {
          mat.color.setHex(7405567);
          mat.emissive.setHex(2943231);
          mat.emissiveIntensity = 1.95;
        }
      }
    } else if (propName === "relic_spectral_lantern") {
      lightColor = 4128706;
      baseColor.setHex(4587467);
      if (name.includes("iron")) {
        mat.color.setHex(2634302);
        mat.roughness = 0.34;
        mat.metalness = 0.84;
        mat.emissive.setHex(730660);
        mat.emissiveIntensity = 0.22;
      } else if (name.includes("glass")) {
        mat.color.setHex(8978402);
        mat.transparent = true;
        mat.opacity = 0.3;
        mat.emissive.setHex(1346672);
        mat.emissiveIntensity = 0.42;
      } else if (name.includes("wisp")) {
        mat.color.setHex(8454120);
        mat.emissive.setHex(3080120);
        mat.emissiveIntensity = 1.55;
      }
    } else if (propName === "relic_philosopher_crystal") {
      lightColor = 16735456;
      baseColor.setHex(16738021);
      if (name.includes("cradle") || name.includes("brass")) {
        mat.color.setHex(15450210);
        mat.roughness = 0.24;
        mat.metalness = 0.88;
        mat.emissive.setHex(4857920);
        mat.emissiveIntensity = 0.2;
      } else if (name.includes("crystal")) {
        mat.color.setHex(16740052);
        mat.emissive.setHex(14690559);
        mat.emissiveIntensity = 1.4;
        mat.roughness = 0.08;
        mat.metalness = 0.22;
      }
    }
    mat.needsUpdate = true;
  });
  const glowTex = createRadialGlowTexture(
    propName === "relic_hourglass" ? "rgba(255,215,110,0.65)" : propName === "relic_raven_skull" ? "rgba(110,248,255,0.72)" : propName === "relic_spectral_lantern" ? "rgba(95,255,205,0.70)" : "rgba(255,120,235,0.75)",
    "rgba(120,80,255,0.16)"
  );
  pulseMat = new THREE2.SpriteMaterial({
    map: glowTex,
    transparent: true,
    opacity: 0.45,
    depthWrite: false,
    blending: THREE2.AdditiveBlending
  });
  const sprite = new THREE2.Sprite(pulseMat);
  sprite.position.set(0, 0.14, 0);
  sprite.scale.set(0.42, 0.42, 0.42);
  relicGroup.add(sprite);
  if (propName === "relic_philosopher_crystal" || propName === "relic_hourglass") {
    const ringGeo = new THREE2.TorusGeometry(0.145, 5e-3, 8, 32);
    const ringMat = new THREE2.MeshBasicMaterial({
      color: propName === "relic_hourglass" ? 16765544 : 16745194,
      transparent: true,
      opacity: 0.72,
      blending: THREE2.AdditiveBlending,
      depthWrite: false
    });
    const ring = new THREE2.Mesh(ringGeo, ringMat);
    ring.position.set(0, 0.14, 0);
    ring.rotation.x = Math.PI / 2.4;
    relicGroup.add(ring);
    orbitGroup = ring;
  }
  const light = new THREE2.PointLight(lightColor, 0, 2.6, 1.8);
  light.position.set(0, 0.22, 0.06);
  light.visible = false;
  relicGroup.add(light);
  return { light, orbitGroup, pulseMat, baseColor };
}

// src/scene/SanctumScene.ts
THREE3.BufferGeometry.prototype.computeBoundsTree = computeBoundsTree;
THREE3.BufferGeometry.prototype.disposeBoundsTree = disposeBoundsTree;
THREE3.Mesh.prototype.raycast = acceleratedRaycast;
var CANDLE_LIGHT_ORDER = [3, 1, 5, 2, 4, 0, 6];
var SanctumScene = class {
  canvas;
  renderer;
  scene;
  camera;
  controls;
  composer;
  bloomPass;
  audio;
  elapsed = 0;
  paused = false;
  hostControlled = false;
  rafId = 0;
  timer = new THREE3.Timer();
  // State
  candlesLitCount = 0;
  phase = "idle";
  relicsUnlockedCount = 0;
  wraithsBanished = 0;
  lastPropClicked = null;
  nextWraithSpawnIn = 12;
  wraithIdCounter = 1;
  // Interactive & animated references
  interactiveHits = [];
  hoveredHit = null;
  candles = [];
  relics = [];
  wraiths = [];
  grimoire = null;
  // Astrolabe
  astrolabeGroup = new THREE3.Group();
  astrolabeOuter = null;
  astrolabeMid = null;
  astrolabeInner = null;
  astrolabeCore = null;
  astrolabeBrassMats = [];
  astrolabeCoreMat = null;
  astrolabeAuraMat = null;
  astrolabeLight = new THREE3.PointLight(16763740, 2.2, 4.8, 1.7);
  astrolabeVioletLight = new THREE3.PointLight(10901759, 1.35, 3.6, 1.8);
  astrolabePulse = 0;
  astrolabeSpeedCur = 1;
  emeraldLerp = 0;
  focusLerp = 0;
  // Lighting & shaders
  hemiLight;
  moonLight;
  moonRimSpot;
  fireLight;
  fireBounceLight;
  rainMat;
  fireFlameMat;
  dustMat;
  moonShaftMats = [];
  emberPoints = null;
  emberPositions = null;
  // Burst & wraith trail particle system
  burstParticles = [];
  burstGeo;
  burstPositions;
  burstColors;
  burstSizes;
  burstPoints;
  maxBurstParticles = 420;
  // Camera breathing & drag detection
  baseTarget = new THREE3.Vector3(0, 1.14, -0.14);
  prevBreathX = 0;
  prevBreathY = 0;
  pointerDownPos = new THREE3.Vector2();
  pointerNdc = new THREE3.Vector2();
  pointerIsDown = false;
  raycaster = new THREE3.Raycaster();
  // Bound event listeners for cleanup
  onResizeBound = () => this.handleResize();
  onPointerDownBound = (e) => this.handlePointerDown(e);
  onPointerMoveBound = (e) => this.handlePointerMove(e);
  onPointerUpBound = (e) => this.handlePointerUp(e);
  onMessageBound = (e) => this.handleMessage(e);
  onContextLostBound = (e) => e.preventDefault();
  constructor(canvas) {
    this.canvas = canvas;
    this.audio = new SanctumAudio();
    this.renderer = new THREE3.WebGLRenderer({
      canvas,
      antialias: true,
      powerPreference: "high-performance"
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(window.innerWidth, window.innerHeight, false);
    this.renderer.outputColorSpace = THREE3.SRGBColorSpace;
    this.renderer.toneMapping = THREE3.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.35;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE3.PCFShadowMap;
    this.scene = new THREE3.Scene();
    this.scene.background = new THREE3.Color(395543);
    this.scene.fog = new THREE3.FogExp2(461336, 0.024);
    this.camera = new THREE3.PerspectiveCamera(
      43,
      Math.max(1, window.innerWidth) / Math.max(1, window.innerHeight),
      0.1,
      50
    );
    this.camera.position.set(0, 2.35, 5.25);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.target.copy(this.baseTarget);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.065;
    this.controls.enablePan = false;
    this.controls.minAzimuthAngle = -80 * Math.PI / 180;
    this.controls.maxAzimuthAngle = 80 * Math.PI / 180;
    this.controls.minPolarAngle = 0.42;
    this.controls.maxPolarAngle = 1.38;
    this.controls.minDistance = 3.1;
    this.controls.maxDistance = 7.6;
    this.controls.update();
    this.composer = new EffectComposer(this.renderer);
    this.composer.addPass(new RenderPass(this.scene, this.camera));
    this.bloomPass = new UnrealBloomPass(
      new THREE3.Vector2(window.innerWidth, window.innerHeight),
      0.28,
      0.32,
      0.88
    );
    this.composer.addPass(this.bloomPass);
    this.composer.addPass(new OutputPass());
    this.hemiLight = new THREE3.HemisphereLight(6521564, 3679516, 1.32);
    this.scene.add(this.hemiLight);
    this.moonLight = new THREE3.DirectionalLight(9356543, 2.5);
    this.moonLight.position.set(0.35, 4.4, -5.2);
    this.moonLight.target.position.set(0, 0.75, 0.15);
    this.moonLight.castShadow = true;
    this.moonLight.shadow.mapSize.set(1024, 1024);
    this.moonLight.shadow.camera.near = 1;
    this.moonLight.shadow.camera.far = 14;
    this.moonLight.shadow.camera.left = -4.2;
    this.moonLight.shadow.camera.right = 4.2;
    this.moonLight.shadow.camera.top = 4.2;
    this.moonLight.shadow.camera.bottom = -2.2;
    this.moonLight.shadow.bias = -8e-4;
    this.scene.add(this.moonLight);
    this.scene.add(this.moonLight.target);
    this.moonRimSpot = new THREE3.SpotLight(10670335, 7.6, 10.5, 0.62, 0.88, 1.4);
    this.moonRimSpot.position.set(0, 3.05, -2.42);
    this.moonRimSpot.target.position.set(0, 0.08, 0.25);
    this.scene.add(this.moonRimSpot);
    this.scene.add(this.moonRimSpot.target);
    this.fireLight = new THREE3.PointLight(16744235, 4.8, 7.6, 1.65);
    this.fireLight.position.set(-2.32, 0.58, -1.25);
    this.scene.add(this.fireLight);
    this.fireBounceLight = new THREE3.SpotLight(16751422, 9.5, 6.8, 0.86, 0.92, 1.45);
    this.fireBounceLight.position.set(-2.12, 0.88, -1.04);
    this.fireBounceLight.target.position.set(0.08, 0.78, 0.16);
    this.scene.add(this.fireBounceLight);
    this.scene.add(this.fireBounceLight.target);
    this.scene.add(this.astrolabeLight);
    this.scene.add(this.astrolabeVioletLight);
    this.rainMat = createRainWindowMaterial();
    this.fireFlameMat = createFireFlameMaterial();
    this.dustMat = createDustMoteMaterial();
    this.dustMat.uniforms.uPixelRatio.value = Math.min(window.devicePixelRatio || 1, 2);
    this.burstPositions = new Float32Array(this.maxBurstParticles * 3);
    this.burstColors = new Float32Array(this.maxBurstParticles * 3);
    this.burstSizes = new Float32Array(this.maxBurstParticles);
    this.burstGeo = new THREE3.BufferGeometry();
    this.burstGeo.setAttribute("position", new THREE3.BufferAttribute(this.burstPositions, 3));
    this.burstGeo.setAttribute("aColor", new THREE3.BufferAttribute(this.burstColors, 3));
    this.burstGeo.setAttribute("aSize", new THREE3.BufferAttribute(this.burstSizes, 1));
    const burstMat = new THREE3.ShaderMaterial({
      uniforms: {
        uPixelRatio: { value: Math.min(window.devicePixelRatio || 1, 2) }
      },
      vertexShader: (
        /* glsl */
        `
        attribute vec3 aColor;
        attribute float aSize;
        uniform float uPixelRatio;
        varying vec3 vColor;
        varying float vAlpha;
        void main() {
          vColor = aColor;
          vAlpha = step(0.001, aSize);
          vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
          gl_Position = projectionMatrix * mvPos;
          gl_PointSize = max(1.0, aSize * uPixelRatio * (190.0 / max(1.0, -mvPos.z)));
        }
      `
      ),
      fragmentShader: (
        /* glsl */
        `
        varying vec3 vColor;
        varying float vAlpha;
        void main() {
          if (vAlpha < 0.5) discard;
          float d = length(gl_PointCoord - vec2(0.5));
          if (d > 0.5) discard;
          float g = pow(1.0 - d * 2.0, 1.6);
          gl_FragColor = vec4(vColor * 2.2, g);
        }
      `
      ),
      transparent: true,
      depthWrite: false,
      blending: THREE3.AdditiveBlending
    });
    this.burstPoints = new THREE3.Points(this.burstGeo, burstMat);
    this.burstPoints.frustumCulled = false;
    this.scene.add(this.burstPoints);
    window.addEventListener("resize", this.onResizeBound);
    canvas.addEventListener("pointerdown", this.onPointerDownBound);
    canvas.addEventListener("pointermove", this.onPointerMoveBound);
    window.addEventListener("pointerup", this.onPointerUpBound);
    window.addEventListener("message", this.onMessageBound);
    canvas.addEventListener("webglcontextlost", this.onContextLostBound);
  }
  async init() {
    const texLoader = new THREE3.TextureLoader();
    const gltfLoader = new GLTFLoader();
    const loadTexSet = (prefix, repX, repY) => {
      const cfg = (url, isColor) => {
        const t = texLoader.load(url);
        t.wrapS = THREE3.RepeatWrapping;
        t.wrapT = THREE3.RepeatWrapping;
        t.repeat.set(repX, repY);
        if (isColor) {
          t.colorSpace = THREE3.SRGBColorSpace;
        }
        return t;
      };
      return {
        map: cfg(`assets/textures/${prefix}.png`, true),
        normalMap: cfg(`assets/textures/${prefix}_normal.png`, false),
        roughnessMap: cfg(`assets/textures/${prefix}_roughness.png`, false)
      };
    };
    const wallTex = loadTexSet("stone_wall", 2.4, 2);
    const floorTex = loadTexSet("stone_floor", 4, 3.2);
    const oakTex = loadTexSet("dark_oak", 1.6, 1.6);
    const rugTex = texLoader.load("assets/textures/arcane_rug.png");
    rugTex.colorSpace = THREE3.SRGBColorSpace;
    this.buildArchitecture(wallTex, floorTex, rugTex);
    this.buildRainWindowAndShafts();
    this.buildHearthFireAndEmbers();
    this.buildDustMotes();
    const [
      deskGltf,
      astrolabeGltf,
      candlestickGltf,
      pedestalGltf,
      hourglassGltf,
      ravenGltf,
      lanternGltf,
      crystalGltf,
      fireplaceGltf,
      windowGltf,
      bookshelfGltf,
      chairGltf
    ] = await Promise.all([
      gltfLoader.loadAsync("assets/models/desk.glb"),
      gltfLoader.loadAsync("assets/models/astrolabe.glb"),
      gltfLoader.loadAsync("assets/models/candlestick.glb"),
      gltfLoader.loadAsync("assets/models/pedestal.glb"),
      gltfLoader.loadAsync("assets/models/relic_hourglass.glb"),
      gltfLoader.loadAsync("assets/models/relic_raven_skull.glb"),
      gltfLoader.loadAsync("assets/models/relic_lantern.glb"),
      gltfLoader.loadAsync("assets/models/relic_crystal.glb"),
      gltfLoader.loadAsync("assets/models/fireplace.glb"),
      gltfLoader.loadAsync("assets/models/gothic_window.glb"),
      gltfLoader.loadAsync("assets/models/bookshelf.glb"),
      gltfLoader.loadAsync("assets/models/chair.glb")
    ]);
    this.applyMaterialTextures(deskGltf.scene, oakTex, wallTex);
    this.applyMaterialTextures(bookshelfGltf.scene, oakTex, wallTex);
    this.applyMaterialTextures(chairGltf.scene, oakTex, wallTex);
    this.applyMaterialTextures(fireplaceGltf.scene, oakTex, wallTex);
    this.applyMaterialTextures(windowGltf.scene, oakTex, wallTex);
    this.applyMaterialTextures(pedestalGltf.scene, oakTex, wallTex);
    this.setupFurniture(deskGltf.scene, fireplaceGltf.scene, windowGltf.scene, bookshelfGltf.scene, chairGltf.scene);
    this.setupAstrolabe(astrolabeGltf.scene);
    this.setupCandlesticks(candlestickGltf.scene);
    this.setupRelics(pedestalGltf.scene, [
      { prop: "relic_hourglass", scene: hourglassGltf.scene, pos: new THREE3.Vector3(-2.06, 0, 0.56) },
      { prop: "relic_raven_skull", scene: ravenGltf.scene, pos: new THREE3.Vector3(-1.6, 0, -0.78) },
      { prop: "relic_spectral_lantern", scene: lanternGltf.scene, pos: new THREE3.Vector3(1.6, 0, -0.78) },
      { prop: "relic_philosopher_crystal", scene: crystalGltf.scene, pos: new THREE3.Vector3(2.06, 0, 0.56) }
    ]);
    this.igniteStartupCandles(3);
    this.spawnWraith(0.35);
    this.spawnWraith(3.49);
    this.handleResize();
    this.startLoop();
  }
  applyMaterialTextures(root, oakTex, stoneTex) {
    root.traverse((obj) => {
      if (!(obj instanceof THREE3.Mesh)) return;
      obj.castShadow = true;
      obj.receiveShadow = true;
      if (obj.geometry && !obj.geometry.boundsTree) {
        obj.geometry.computeBoundsTree();
      }
      const mat = obj.material;
      if (!(mat instanceof THREE3.MeshStandardMaterial)) return;
      const n = mat.name.toLowerCase();
      if (n.includes("oak") || n.includes("wood")) {
        mat.map = oakTex.map;
        mat.normalMap = oakTex.normalMap;
        mat.roughnessMap = oakTex.roughnessMap;
        mat.color.setHex(16777215);
        mat.roughness = 0.68;
        mat.needsUpdate = true;
      } else if (n.includes("stone")) {
        mat.map = stoneTex.map;
        mat.normalMap = stoneTex.normalMap;
        mat.roughnessMap = stoneTex.roughnessMap;
        mat.color.setHex(14212584);
        mat.roughness = 0.86;
        mat.needsUpdate = true;
      }
    });
  }
  buildArchitecture(wallTex, floorTex, rugTex) {
    const stoneWallMat = new THREE3.MeshStandardMaterial({
      map: wallTex.map,
      normalMap: wallTex.normalMap,
      roughnessMap: wallTex.roughnessMap,
      color: 13160416,
      roughness: 0.88,
      metalness: 0.05
    });
    const floorMat = new THREE3.MeshStandardMaterial({
      map: floorTex.map,
      normalMap: floorTex.normalMap,
      roughnessMap: floorTex.roughnessMap,
      color: 12765916,
      roughness: 0.78,
      metalness: 0.08
    });
    const trimMat = new THREE3.MeshStandardMaterial({
      color: 1448230,
      roughness: 0.85,
      metalness: 0.15
    });
    const floorShape = new THREE3.Shape();
    floorShape.moveTo(-3.65, -0.45);
    floorShape.lineTo(-2.78, -2.72);
    floorShape.lineTo(2.78, -2.72);
    floorShape.lineTo(3.65, -0.45);
    floorShape.lineTo(3.35, 1.85);
    floorShape.lineTo(-3.35, 1.85);
    floorShape.closePath();
    const floorGeo = new THREE3.ExtrudeGeometry(floorShape, {
      depth: 0.24,
      bevelEnabled: true,
      bevelThickness: 0.03,
      bevelSize: 0.03,
      bevelSegments: 2
    });
    floorGeo.rotateX(Math.PI / 2);
    const pos = floorGeo.attributes.position;
    const uvs = new Float32Array(pos.count * 2);
    for (let i = 0; i < pos.count; i++) {
      uvs[i * 2] = (pos.getX(i) + 4) / 8;
      uvs[i * 2 + 1] = (pos.getZ(i) + 3) / 5.5;
    }
    floorGeo.setAttribute("uv", new THREE3.BufferAttribute(uvs, 2));
    floorGeo.computeBoundsTree();
    const floorMesh = new THREE3.Mesh(floorGeo, [floorMat, trimMat]);
    floorMesh.position.y = 0;
    floorMesh.receiveShadow = true;
    this.scene.add(floorMesh);
    const rugGeo = new THREE3.PlaneGeometry(3.4, 2.55);
    rugGeo.rotateX(-Math.PI / 2);
    const rugMat = new THREE3.MeshStandardMaterial({
      map: rugTex,
      roughness: 0.9,
      metalness: 0.02
    });
    const rug = new THREE3.Mesh(rugGeo, rugMat);
    rug.position.set(0, 8e-3, 0.12);
    rug.receiveShadow = true;
    this.scene.add(rug);
    const wallH = 3.65;
    const makeWallPanel = (w, h, d, x, y, z, ry = 0) => {
      const geo = new THREE3.BoxGeometry(w, h, d);
      geo.computeBoundsTree();
      const mesh = new THREE3.Mesh(geo, stoneWallMat);
      mesh.position.set(x, y, z);
      mesh.rotation.y = ry;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.scene.add(mesh);
      return mesh;
    };
    makeWallPanel(1.78, wallH, 0.28, -1.94, wallH / 2, -2.68);
    makeWallPanel(1.78, wallH, 0.28, 1.94, wallH / 2, -2.68);
    makeWallPanel(2.14, 0.38, 0.28, 0, 0.19, -2.68);
    makeWallPanel(5.72, 0.36, 0.34, 0, 3.7, -2.66);
    makeWallPanel(0.84, 0.82, 0.28, -1.24, 3.3, -2.68, 0);
    makeWallPanel(0.84, 0.82, 0.28, 1.24, 3.3, -2.68, 0);
    makeWallPanel(2.42, wallH, 0.26, -3.15, wallH / 2, -1.55, 1.22);
    makeWallPanel(2.42, wallH, 0.26, 3.15, wallH / 2, -1.55, -1.22);
    for (const px of [-2.76, 2.76]) {
      makeWallPanel(0.28, wallH + 0.16, 0.28, px, (wallH + 0.16) / 2, -2.6);
    }
  }
  buildRainWindowAndShafts() {
    const glassShape = new THREE3.Shape();
    glassShape.moveTo(-0.92, 0.14);
    glassShape.lineTo(0.92, 0.14);
    glassShape.lineTo(0.92, 2.18);
    glassShape.quadraticCurveTo(0.72, 2.86, 0, 3.26);
    glassShape.quadraticCurveTo(-0.72, 2.86, -0.92, 2.18);
    glassShape.closePath();
    const glassGeo = new THREE3.ShapeGeometry(glassShape, 24);
    const pos = glassGeo.attributes.position;
    const uvs = new Float32Array(pos.count * 2);
    for (let i = 0; i < pos.count; i++) {
      uvs[i * 2] = (pos.getX(i) + 0.95) / 1.9;
      uvs[i * 2 + 1] = (pos.getY(i) - 0.14) / 3.15;
    }
    glassGeo.setAttribute("uv", new THREE3.BufferAttribute(uvs, 2));
    const glassMesh = new THREE3.Mesh(glassGeo, this.rainMat);
    glassMesh.position.set(0, 0.36, -2.66);
    this.scene.add(glassMesh);
    const addVolumetricCone = (topR, botR, len, origin, target, opacity) => {
      const geo = new THREE3.CylinderGeometry(topR, botR, len, 28, 1, true);
      const mat = createMoonShaftMaterial(true);
      mat.uniforms.uOpacity.value = opacity;
      const mesh = new THREE3.Mesh(geo, mat);
      const mid = origin.clone().add(target).multiplyScalar(0.5);
      mesh.position.copy(mid);
      const dir = target.clone().sub(origin).normalize();
      mesh.quaternion.setFromUnitVectors(new THREE3.Vector3(0, -1, 0), dir);
      this.moonShaftMats.push(mat);
      this.scene.add(mesh);
    };
    addVolumetricCone(0.36, 1.15, 4.45, new THREE3.Vector3(0, 2.85, -2.48), new THREE3.Vector3(0, 0.02, 0.55), 0.125);
    addVolumetricCone(0.22, 0.78, 4.25, new THREE3.Vector3(-0.46, 2.48, -2.48), new THREE3.Vector3(-0.88, 0.02, 0.45), 0.105);
    addVolumetricCone(0.22, 0.78, 4.25, new THREE3.Vector3(0.46, 2.48, -2.48), new THREE3.Vector3(0.88, 0.02, 0.45), 0.105);
    const shaftGeo = new THREE3.PlaneGeometry(1.75, 4.15);
    const makeShaftPlane = (rotY, rotX, x, y, z, opacity) => {
      const mat = createMoonShaftMaterial(false);
      mat.uniforms.uOpacity.value = opacity;
      const m = new THREE3.Mesh(shaftGeo, mat);
      m.position.set(x, y, z);
      m.rotation.set(rotX, rotY, 0);
      this.moonShaftMats.push(mat);
      this.scene.add(m);
    };
    makeShaftPlane(0.16, -0.82, -0.14, 1.48, -1.02, 0.1);
    makeShaftPlane(-0.22, -0.86, 0.16, 1.44, -0.96, 0.095);
  }
  buildHearthFireAndEmbers() {
    const fireGroup = new THREE3.Group();
    fireGroup.position.set(-2.55, 0.24, -1.42);
    fireGroup.rotation.y = 1.22;
    const fGeo = new THREE3.PlaneGeometry(0.68, 0.62, 6, 6);
    for (let i = 0; i < 3; i++) {
      const m = new THREE3.Mesh(fGeo, this.fireFlameMat);
      m.position.set(0, 0.3, (i - 1) * 0.07);
      m.rotation.y = (i - 1) * 0.35;
      fireGroup.add(m);
    }
    const count = 28;
    const pos = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      pos[i * 3] = (Math.random() - 0.5) * 0.48;
      pos[i * 3 + 1] = Math.random() * 0.85;
      pos[i * 3 + 2] = (Math.random() - 0.5) * 0.22;
    }
    this.emberPositions = pos;
    const emberGeo = new THREE3.BufferGeometry();
    emberGeo.setAttribute("position", new THREE3.BufferAttribute(pos, 3));
    const emberMat = new THREE3.PointsMaterial({
      color: 16752704,
      size: 0.045,
      transparent: true,
      opacity: 0.85,
      depthWrite: false,
      blending: THREE3.AdditiveBlending
    });
    this.emberPoints = new THREE3.Points(emberGeo, emberMat);
    fireGroup.add(this.emberPoints);
    this.scene.add(fireGroup);
  }
  buildDustMotes() {
    const count = 135;
    const pos = new Float32Array(count * 3);
    const scale = new Float32Array(count);
    const phase = new Float32Array(count);
    for (let i = 0; i < count; i++) {
      pos[i * 3] = (Math.random() - 0.5) * 6;
      pos[i * 3 + 1] = 0.5 + Math.random() * 2.5;
      pos[i * 3 + 2] = -2.2 + Math.random() * 3.6;
      scale[i] = 0.06 + Math.random() * 0.1;
      phase[i] = Math.random();
    }
    const geo = new THREE3.BufferGeometry();
    geo.setAttribute("position", new THREE3.BufferAttribute(pos, 3));
    geo.setAttribute("aScale", new THREE3.BufferAttribute(scale, 1));
    geo.setAttribute("aPhase", new THREE3.BufferAttribute(phase, 1));
    const motes = new THREE3.Points(geo, this.dustMat);
    motes.frustumCulled = false;
    this.scene.add(motes);
  }
  registerHitProxy(propName, geometry, position, parent = this.scene) {
    geometry.computeBoundsTree();
    const hitMat = new THREE3.MeshBasicMaterial({ visible: false });
    const mesh = new THREE3.Mesh(geometry, hitMat);
    mesh.position.copy(position);
    mesh.userData.propName = propName;
    parent.add(mesh);
    this.interactiveHits.push(mesh);
    return mesh;
  }
  setupFurniture(desk, fireplace, gothicWindow, bookshelfTemplate, chair) {
    desk.position.set(0, 0, 0.08);
    desk.traverse((obj) => {
      if (obj.name.startsWith("Grimoire")) {
        obj.visible = false;
      }
    });
    this.scene.add(desk);
    this.grimoire = createGrimoireSpellbook();
    this.grimoire.group.position.set(0, 0.782, 0.22);
    this.grimoire.group.rotation.y = 0.03;
    this.grimoire.moteMat.uniforms.uPixelRatio.value = Math.min(window.devicePixelRatio || 1, 2);
    this.scene.add(this.grimoire.group);
    this.registerHitProxy("grimoire", new THREE3.BoxGeometry(0.64, 0.16, 0.44), new THREE3.Vector3(0, 0.85, 0.22));
    this.registerHitProxy("desk", new THREE3.BoxGeometry(2.32, 0.78, 1.16), new THREE3.Vector3(0, 0.39, 0.08));
    chair.position.set(-0.96, 0, 0.98);
    chair.rotation.y = 2.68;
    this.scene.add(chair);
    gothicWindow.position.set(0, 0.36, -2.56);
    this.scene.add(gothicWindow);
    this.registerHitProxy("window", new THREE3.BoxGeometry(2.1, 3.1, 0.35), new THREE3.Vector3(0, 1.9, -2.56));
    fireplace.position.set(-2.74, 0, -1.48);
    fireplace.rotation.y = 1.22;
    this.scene.add(fireplace);
    this.registerHitProxy("fireplace", new THREE3.BoxGeometry(1.85, 2.2, 0.85), new THREE3.Vector3(-2.68, 1.1, -1.48));
    const shelfPlacements = [
      { pos: new THREE3.Vector3(-1.84, 0, -2.3), ry: 0 },
      { pos: new THREE3.Vector3(1.84, 0, -2.3), ry: 0 },
      { pos: new THREE3.Vector3(2.8, 0, -1.5), ry: -1.22 }
    ];
    for (let i = 0; i < shelfPlacements.length; i++) {
      const s = bookshelfTemplate.clone();
      s.position.copy(shelfPlacements[i].pos);
      s.rotation.y = shelfPlacements[i].ry;
      this.scene.add(s);
    }
    this.registerHitProxy("potions", new THREE3.BoxGeometry(1.55, 2.6, 0.48), new THREE3.Vector3(1.84, 1.3, -2.3));
    this.registerHitProxy("potions", new THREE3.BoxGeometry(1.55, 2.6, 0.48), new THREE3.Vector3(-1.84, 1.3, -2.3));
    this.populateGlowingPotions(shelfPlacements);
  }
  populateGlowingPotions(placements) {
    const vialSlotsLocal = [
      new THREE3.Vector3(-0.04, 0.805, 0.04),
      new THREE3.Vector3(0.08, 0.805, -0.02),
      new THREE3.Vector3(0.2, 0.805, 0.05),
      new THREE3.Vector3(-0.56, 1.365, 0.04),
      new THREE3.Vector3(-0.44, 1.365, -0.02),
      new THREE3.Vector3(0.34, 1.365, 0.04),
      new THREE3.Vector3(0.48, 1.365, -0.01),
      new THREE3.Vector3(0.58, 1.365, 0.04),
      new THREE3.Vector3(-0.06, 1.925, 0.03),
      new THREE3.Vector3(0.06, 1.925, -0.03),
      new THREE3.Vector3(0.18, 1.925, 0.04),
      new THREE3.Vector3(-0.42, 2.485, 0.02),
      new THREE3.Vector3(-0.22, 2.485, 0.04),
      new THREE3.Vector3(0.04, 2.485, 0.01),
      new THREE3.Vector3(0.28, 2.485, 0.04),
      new THREE3.Vector3(0.46, 2.485, -0.02)
    ];
    const total = placements.length * vialSlotsLocal.length;
    const glassGeo = new THREE3.CylinderGeometry(0.036, 0.044, 0.16, 12);
    const liquidGeo = new THREE3.CylinderGeometry(0.028, 0.036, 0.11, 10);
    const corkGeo = new THREE3.CylinderGeometry(0.016, 0.018, 0.035, 8);
    const glassMat = new THREE3.MeshStandardMaterial({
      color: 13363455,
      roughness: 0.1,
      metalness: 0.1,
      transparent: true,
      opacity: 0.34
    });
    const liquidMat = new THREE3.MeshBasicMaterial({
      color: 16777215,
      toneMapped: false
    });
    const corkMat = new THREE3.MeshStandardMaterial({ color: 7031594, roughness: 0.85 });
    const glassInst = new THREE3.InstancedMesh(glassGeo, glassMat, total);
    const liquidInst = new THREE3.InstancedMesh(liquidGeo, liquidMat, total);
    const corkInst = new THREE3.InstancedMesh(corkGeo, corkMat, total);
    const palette = [
      new THREE3.Color(1630328).multiplyScalar(1.35),
      new THREE3.Color(10634495).multiplyScalar(1.45),
      new THREE3.Color(2280703).multiplyScalar(1.35),
      new THREE3.Color(16750624).multiplyScalar(1.35),
      new THREE3.Color(16723562).multiplyScalar(1.4)
    ];
    const dummy = new THREE3.Object3D();
    let idx = 0;
    for (let p = 0; p < placements.length; p++) {
      const shelfPos = placements[p].pos;
      const shelfRy = placements[p].ry;
      const q = new THREE3.Quaternion().setFromAxisAngle(new THREE3.Vector3(0, 1, 0), shelfRy);
      for (let v = 0; v < vialSlotsLocal.length; v++) {
        const local = vialSlotsLocal[v].clone().applyQuaternion(q).add(shelfPos);
        const scaleH = 0.82 + idx * 37 % 10 * 0.04;
        dummy.position.set(local.x, local.y + 0.08 * scaleH, local.z);
        dummy.rotation.set(0, shelfRy, 0);
        dummy.scale.set(1, scaleH, 1);
        dummy.updateMatrix();
        glassInst.setMatrixAt(idx, dummy.matrix);
        dummy.position.set(local.x, local.y + 0.06 * scaleH, local.z);
        dummy.scale.set(1, scaleH, 1);
        dummy.updateMatrix();
        liquidInst.setMatrixAt(idx, dummy.matrix);
        liquidInst.setColorAt(idx, palette[(idx + p) % palette.length]);
        dummy.position.set(local.x, local.y + 0.17 * scaleH, local.z);
        dummy.scale.set(1, 1, 1);
        dummy.updateMatrix();
        corkInst.setMatrixAt(idx, dummy.matrix);
        idx++;
      }
    }
    glassInst.instanceMatrix.needsUpdate = true;
    liquidInst.instanceMatrix.needsUpdate = true;
    if (liquidInst.instanceColor) liquidInst.instanceColor.needsUpdate = true;
    corkInst.instanceMatrix.needsUpdate = true;
    this.scene.add(glassInst);
    this.scene.add(liquidInst);
    this.scene.add(corkInst);
  }
  setupAstrolabe(astroScene) {
    this.astrolabeGroup.position.set(0, 1.65, -0.04);
    this.astrolabeGroup.add(astroScene);
    this.scene.add(this.astrolabeGroup);
    this.astrolabeOuter = astroScene.getObjectByName("AstrolabeOuterRing") ?? null;
    this.astrolabeMid = astroScene.getObjectByName("AstrolabeMidRing") ?? null;
    this.astrolabeInner = astroScene.getObjectByName("AstrolabeInnerRing") ?? null;
    this.astrolabeCore = astroScene.getObjectByName("AstrolabeCore") ?? null;
    astroScene.traverse((obj) => {
      if (!(obj instanceof THREE3.Mesh)) return;
      obj.castShadow = true;
      if (obj.geometry && !obj.geometry.boundsTree) obj.geometry.computeBoundsTree();
      const mat = obj.material;
      if (mat instanceof THREE3.MeshStandardMaterial) {
        if (mat.name.includes("Core")) {
          this.astrolabeCoreMat = mat;
        } else {
          mat.metalness = 0.88;
          mat.roughness = 0.24;
          mat.needsUpdate = true;
          this.astrolabeBrassMats.push(mat);
        }
      }
    });
    const auraTex = createRadialGlowTexture("rgba(255,214,110,0.52)", "rgba(154,82,255,0.26)");
    this.astrolabeAuraMat = new THREE3.SpriteMaterial({
      map: auraTex,
      transparent: true,
      opacity: 0.42,
      depthWrite: false,
      blending: THREE3.AdditiveBlending
    });
    const auraSprite = new THREE3.Sprite(this.astrolabeAuraMat);
    auraSprite.scale.set(0.86, 0.86, 0.86);
    this.astrolabeGroup.add(auraSprite);
    this.astrolabeLight.position.copy(this.astrolabeGroup.position);
    this.astrolabeVioletLight.position.set(0, this.astrolabeGroup.position.y + 0.14, -0.18);
    const hitSphere = new THREE3.SphereGeometry(0.38, 12, 10);
    this.registerHitProxy("astrolabe", hitSphere, new THREE3.Vector3(0, 0, 0), this.astrolabeGroup);
  }
  setupCandlesticks(candleTemplate) {
    const center = new THREE3.Vector3(0, 0.78, 0.14);
    const rx = 1.02;
    const rz = 0.44;
    const outerFlamePoints = [
      new THREE3.Vector2(0, 0),
      new THREE3.Vector2(0.021, 0.018),
      new THREE3.Vector2(0.025, 0.048),
      new THREE3.Vector2(0.015, 0.088),
      new THREE3.Vector2(0, 0.128)
    ];
    const outerFlameGeo = new THREE3.LatheGeometry(outerFlamePoints, 14);
    const coreFlameGeo = new THREE3.LatheGeometry(outerFlamePoints, 12);
    const haloTex = createRadialGlowTexture("rgba(255,220,130,0.9)", "rgba(255,140,40,0.22)");
    for (let i = 0; i < 7; i++) {
      const t = i / 6;
      const theta = Math.PI * (0.94 - t * 0.88);
      const x = center.x + rx * Math.cos(theta);
      const z = center.z - rz * Math.sin(theta);
      const root = new THREE3.Group();
      root.position.set(x, center.y, z);
      root.scale.set(1.42, 1.48, 1.42);
      const model = candleTemplate.clone();
      model.traverse((obj) => {
        if (!(obj instanceof THREE3.Mesh)) return;
        obj.castShadow = true;
        obj.receiveShadow = true;
        const mat = obj.material;
        if (mat instanceof THREE3.MeshStandardMaterial) {
          const n = mat.name.toLowerCase();
          if (n.includes("brass")) {
            mat.color.setHex(15054936);
            mat.metalness = 0.86;
            mat.roughness = 0.25;
            mat.needsUpdate = true;
          } else if (n.includes("wax")) {
            mat.color.setHex(16050124);
            mat.roughness = 0.62;
            mat.needsUpdate = true;
          }
        }
      });
      root.add(model);
      const flameOuterMat = createCandleFlameMaterial(false);
      flameOuterMat.uniforms.uSeed.value = i * 1.37 + 0.5;
      const flameMesh = new THREE3.Mesh(outerFlameGeo, flameOuterMat);
      flameMesh.position.set(0, 0.296, 0);
      root.add(flameMesh);
      const flameCoreMat = createCandleFlameMaterial(true);
      flameCoreMat.uniforms.uSeed.value = i * 1.37 + 0.5;
      const coreMesh = new THREE3.Mesh(coreFlameGeo, flameCoreMat);
      coreMesh.position.set(0, 0.298, 0);
      coreMesh.scale.set(0.6, 0.74, 0.6);
      root.add(coreMesh);
      const haloMat = new THREE3.SpriteMaterial({
        map: haloTex,
        transparent: true,
        opacity: 0,
        depthWrite: false,
        blending: THREE3.AdditiveBlending
      });
      const haloSprite = new THREE3.Sprite(haloMat);
      haloSprite.position.set(0, 0.34, 0);
      haloSprite.scale.set(0.24, 0.24, 0.24);
      root.add(haloSprite);
      const light = new THREE3.PointLight(16755789, 0, 3.2, 1.8);
      light.position.set(0, 0.39, 0);
      light.visible = false;
      root.add(light);
      const propName = `candlestick_${i + 1}`;
      const hitMesh = this.registerHitProxy(
        propName,
        new THREE3.CylinderGeometry(0.085, 0.085, 0.42, 10),
        new THREE3.Vector3(0, 0.21, 0),
        root
      );
      hitMesh.userData.candleIndex = i;
      this.scene.add(root);
      this.candles.push({
        index: i,
        propName,
        root,
        flameMesh,
        flameOuterMat,
        flameCoreMat,
        haloMat,
        light,
        hitMesh,
        lit: false,
        litAmount: 0,
        flare: 0
      });
    }
  }
  igniteStartupCandles(count) {
    const clamped = Math.max(0, Math.min(7, Math.round(count)));
    this.candlesLitCount = clamped;
    const activeSet = new Set(CANDLE_LIGHT_ORDER.slice(0, clamped));
    for (let i = 0; i < this.candles.length; i++) {
      const c = this.candles[i];
      const isLit = activeSet.has(i);
      c.lit = isLit;
      c.litAmount = isLit ? 1 : 0;
      c.light.visible = isLit;
      c.light.intensity = isLit ? 1.25 : 0;
      c.flameOuterMat.uniforms.uLit.value = c.litAmount;
      c.flameCoreMat.uniforms.uLit.value = c.litAmount;
      c.haloMat.opacity = isLit ? 0.42 : 0;
    }
  }
  setupRelics(pedestalTemplate, items) {
    const baseRuneTex = createPedestalRuneTexture();
    const baseRuneGeo = new THREE3.PlaneGeometry(0.96, 0.96);
    baseRuneGeo.rotateX(-Math.PI / 2);
    const topRuneGeo = new THREE3.RingGeometry(0.11, 0.165, 24);
    topRuneGeo.rotateX(-Math.PI / 2);
    for (let i = 0; i < items.length; i++) {
      const item = items[i];
      const pedGroup = pedestalTemplate.clone();
      pedGroup.position.copy(item.pos);
      pedGroup.traverse((obj) => {
        if (obj instanceof THREE3.Mesh) {
          obj.castShadow = true;
          obj.receiveShadow = true;
        }
      });
      const baseRuneMat = new THREE3.MeshBasicMaterial({
        map: baseRuneTex,
        color: 7044351,
        transparent: true,
        opacity: 0.56,
        depthWrite: false,
        blending: THREE3.AdditiveBlending
      });
      const baseRuneMesh = new THREE3.Mesh(baseRuneGeo, baseRuneMat);
      baseRuneMesh.position.set(0, 0.018, 0);
      pedGroup.add(baseRuneMesh);
      const topRuneMat = new THREE3.MeshBasicMaterial({
        color: 8088831,
        transparent: true,
        opacity: 0.34,
        depthWrite: false,
        blending: THREE3.AdditiveBlending
      });
      const topRuneMesh = new THREE3.Mesh(topRuneGeo, topRuneMat);
      topRuneMesh.position.set(0, 0.906, 0);
      pedGroup.add(topRuneMesh);
      const relicGroup = item.scene;
      relicGroup.position.set(0, 0.905, 0);
      relicGroup.rotation.y = item.pos.x < 0 ? 0.38 : -0.38;
      relicGroup.scale.setScalar(1e-3);
      relicGroup.visible = false;
      relicGroup.traverse((obj) => {
        if (obj instanceof THREE3.Mesh) {
          obj.castShadow = true;
          obj.receiveShadow = true;
        }
      });
      const extras = enhanceRelicVisuals(item.prop, relicGroup);
      pedGroup.add(relicGroup);
      const hitMesh = this.registerHitProxy(
        item.prop,
        new THREE3.CylinderGeometry(0.28, 0.28, 1.44, 10),
        new THREE3.Vector3(0, 0.72, 0),
        pedGroup
      );
      hitMesh.userData.relicIndex = i;
      this.scene.add(pedGroup);
      this.relics.push({
        index: i,
        propName: item.prop,
        pedestalGroup: pedGroup,
        relicGroup,
        baseRuneMesh,
        baseRuneMat,
        topRuneMat,
        extras,
        hitMesh,
        unlocked: false,
        revealProgress: 0,
        anchorPos: new THREE3.Vector3(item.pos.x, 1.15, item.pos.z)
      });
    }
  }
  spawnWraith(initialPhase) {
    if (this.wraiths.filter((w) => !w.banishing).length >= 3) return;
    const id = this.wraithIdCounter++;
    const root = new THREE3.Group();
    const seed = id * 1.93;
    const coreMat = createWraithMaterial(true);
    coreMat.uniforms.uSeed.value = seed;
    const veilMat = createWraithMaterial(false);
    veilMat.uniforms.uSeed.value = seed;
    const mantleProfile = [
      new THREE3.Vector2(0.155, -0.26),
      new THREE3.Vector2(0.13, -0.12),
      new THREE3.Vector2(0.118, 0.02),
      new THREE3.Vector2(0.105, 0.13),
      new THREE3.Vector2(0.062, 0.22),
      new THREE3.Vector2(0, 0.25)
    ];
    const mantleGeo = new THREE3.LatheGeometry(mantleProfile, 22);
    const mantleMesh = new THREE3.Mesh(mantleGeo, veilMat);
    root.add(mantleMesh);
    const coreGeo = new THREE3.SphereGeometry(0.082, 16, 12);
    const coreMesh = new THREE3.Mesh(coreGeo, coreMat);
    coreMesh.position.y = 0.07;
    coreMesh.scale.set(0.85, 1.35, 0.85);
    root.add(coreMesh);
    const wispTex = createRadialGlowTexture("rgba(110,245,255,0.65)", "rgba(130,90,255,0.16)");
    const wispSprite = new THREE3.Sprite(
      new THREE3.SpriteMaterial({
        map: wispTex,
        transparent: true,
        opacity: 0.28,
        depthWrite: false,
        blending: THREE3.AdditiveBlending
      })
    );
    wispSprite.position.set(0, 0.08, 0);
    wispSprite.scale.set(0.32, 0.38, 0.32);
    root.add(wispSprite);
    const tendrilGeo = new THREE3.CylinderGeometry(0.016, 2e-3, 0.28, 8, 4, true);
    for (let t = 0; t < 4; t++) {
      const ang = t / 4 * Math.PI * 2;
      const tendril = new THREE3.Mesh(tendrilGeo, veilMat);
      tendril.position.set(Math.cos(ang) * 0.072, -0.28, Math.sin(ang) * 0.072);
      tendril.rotation.z = Math.cos(ang) * 0.16;
      tendril.rotation.x = Math.sin(ang) * 0.16;
      root.add(tendril);
    }
    const hitGeo = new THREE3.SphereGeometry(0.32, 10, 8);
    const hitMesh = new THREE3.Mesh(hitGeo, new THREE3.MeshBasicMaterial({ visible: false }));
    hitMesh.userData.wraithId = id;
    root.add(hitMesh);
    this.interactiveHits.push(hitMesh);
    const entry = {
      id,
      root,
      coreMat,
      veilMat,
      hitMesh,
      phaseOffset: initialPhase ?? Math.random() * Math.PI * 2,
      age: 0,
      orbitRadiusX: 1.15 + id % 2 * 0.35 + Math.random() * 0.2,
      orbitRadiusZ: 0.42 + Math.random() * 0.35,
      baseY: 1.72 + id % 2 * 0.26,
      speed: 0.46 + id % 2 * 0.12,
      trailTimer: 0,
      banishing: false,
      banishTimer: 0
    };
    this.updateWraithPosition(entry);
    this.scene.add(root);
    this.wraiths.push(entry);
  }
  updateWraithPosition(w) {
    const t = w.age * w.speed + w.phaseOffset;
    const x = Math.sin(t) * w.orbitRadiusX;
    const z = 0.05 + Math.sin(t * 2) * w.orbitRadiusZ;
    const y = w.baseY + Math.sin(w.age * 2.1 + w.phaseOffset) * 0.13;
    w.root.position.set(x, y, z);
    w.root.rotation.y = Math.atan2(Math.cos(t) * w.orbitRadiusX, Math.cos(t * 2) * w.orbitRadiusZ * 2);
  }
  emitParticleBurst(origin, colors, count, speedRange, gravity = 1.1, lifeRange = [0.65, 1.15], sizeRange = [0.08, 0.17]) {
    for (let i = 0; i < count; i++) {
      if (this.burstParticles.length >= this.maxBurstParticles) {
        this.burstParticles.shift();
      }
      const theta = Math.random() * Math.PI * 2;
      const phi = Math.acos(2 * Math.random() - 1);
      const spd = speedRange[0] + Math.random() * (speedRange[1] - speedRange[0]);
      const vel = new THREE3.Vector3(
        Math.sin(phi) * Math.cos(theta) * spd,
        Math.abs(Math.cos(phi)) * spd * 0.85 + (gravity > 0 ? 0.42 : 0.05),
        Math.sin(phi) * Math.sin(theta) * spd
      );
      const hex = colors[i % colors.length];
      this.burstParticles.push({
        pos: origin.clone(),
        vel,
        color: new THREE3.Color(hex),
        life: 0,
        maxLife: lifeRange[0] + Math.random() * (lifeRange[1] - lifeRange[0]),
        size: sizeRange[0] + Math.random() * (sizeRange[1] - sizeRange[0]),
        gravity
      });
    }
  }
  setCandlesLit(count) {
    const clamped = Math.max(0, Math.min(7, Math.round(count)));
    const prev = this.candlesLitCount;
    this.candlesLitCount = clamped;
    const activeSet = new Set(CANDLE_LIGHT_ORDER.slice(0, clamped));
    for (let i = 0; i < this.candles.length; i++) {
      const shouldLit = activeSet.has(i);
      if (shouldLit && !this.candles[i].lit) {
        this.candles[i].flare = 1;
        const p = new THREE3.Vector3();
        this.candles[i].flameMesh.getWorldPosition(p);
        this.emitParticleBurst(p, [16765546, 12807935, 16752187], 12, [0.25, 0.75]);
      }
      this.candles[i].lit = shouldLit;
    }
    if (clamped > prev) {
      this.audio.play("candle_ignite", 0.45);
    }
  }
  setPhase(phase) {
    if (phase !== "idle" && phase !== "focus" && phase !== "break") return;
    if (this.phase !== phase) {
      this.phase = phase;
      this.astrolabePulse = 1;
      this.audio.play("phase_shift", 0.42);
    }
  }
  setRelicsUnlocked(count) {
    const clamped = Math.max(0, Math.min(4, Math.round(count)));
    const prev = this.relicsUnlockedCount;
    this.relicsUnlockedCount = clamped;
    for (let i = 0; i < this.relics.length; i++) {
      const shouldUnlock = i < clamped;
      const relic = this.relics[i];
      if (shouldUnlock && !relic.unlocked) {
        relic.unlocked = true;
        if (relic.relicGroup) {
          relic.relicGroup.visible = true;
        }
        this.emitParticleBurst(relic.anchorPos, [16767083, 11037695, 5107967], 36, [0.45, 1.55]);
      } else if (!shouldUnlock && relic.unlocked) {
        relic.unlocked = false;
      }
    }
    if (clamped > prev) {
      this.audio.play("relic_unlock", 0.55);
    }
  }
  banishWraith(wraith) {
    if (wraith.banishing) return;
    wraith.banishing = true;
    wraith.banishTimer = 0;
    this.wraithsBanished += 1;
    const worldPos = wraith.root.position.clone();
    this.emitParticleBurst(
      worldPos,
      [16771192, 16760368, 16775372, 16751908],
      65,
      [0.85, 2.6],
      0.85,
      [0.7, 1.3],
      [0.1, 0.22]
    );
    this.audio.play("wraith_banish", 0.65);
    const idx = this.interactiveHits.indexOf(wraith.hitMesh);
    if (idx >= 0) this.interactiveHits.splice(idx, 1);
    sendSanctumEvent({ type: "SANCTUM_3D_EVENT", event: "WRAITH_BANISHED" });
  }
  banishNearestWraith() {
    const active = this.wraiths.find((w) => !w.banishing);
    if (!active) return false;
    this.banishWraith(active);
    return true;
  }
  clickProp(propName) {
    if (propName.startsWith("candlestick_")) {
      const idx = parseInt(propName.replace("candlestick_", ""), 10) - 1;
      const candle = this.candles[idx];
      if (!candle) return false;
      this.handlePropActivation(propName, candle.hitMesh);
      return true;
    }
    const hit = this.interactiveHits.find((h) => h.userData.propName === propName);
    if (!hit) return false;
    this.handlePropActivation(propName, hit);
    return true;
  }
  handlePropActivation(propName, hitMesh) {
    this.lastPropClicked = propName;
    if (propName.startsWith("candlestick_")) {
      const idx = hitMesh.userData.candleIndex;
      const candle = this.candles[idx];
      if (candle) {
        if (!this.hostControlled) {
          candle.lit = !candle.lit;
          this.candlesLitCount = this.candles.filter((c) => c.lit).length;
          if (candle.lit) {
            candle.flare = 1;
            const p = new THREE3.Vector3();
            candle.flameMesh.getWorldPosition(p);
            this.emitParticleBurst(p, [16765546, 12807935, 16752187], 14, [0.3, 0.85]);
            this.audio.play("candle_ignite", 0.55);
          } else {
            this.audio.play("prop_chime", 0.35);
          }
        } else {
          candle.flare = 1;
          this.audio.play("prop_chime", 0.4);
        }
      }
    } else if (propName === "astrolabe") {
      this.astrolabePulse = 1;
      this.emitParticleBurst(this.astrolabeGroup.position, [16769140, 7798718, 12616447], 24, [0.35, 1.1]);
      if (!this.hostControlled) {
        const order = ["idle", "focus", "break"];
        const next = order[(order.indexOf(this.phase) + 1) % order.length];
        this.setPhase(next);
      } else {
        this.audio.play("prop_chime", 0.5);
      }
    } else if (propName.startsWith("relic_")) {
      const idx = hitMesh.userData.relicIndex;
      const relic = this.relics[idx];
      if (relic) {
        if (!relic.unlocked && !this.hostControlled) {
          relic.unlocked = true;
          if (relic.relicGroup) relic.relicGroup.visible = true;
          this.relicsUnlockedCount = this.relics.filter((r) => r.unlocked).length;
          this.emitParticleBurst(relic.anchorPos, [16767083, 11037695, 5107967], 38, [0.45, 1.6]);
          this.audio.play("relic_unlock", 0.6);
        } else {
          this.emitParticleBurst(relic.anchorPos, [16769930, 9369599], 16, [0.25, 0.85]);
          this.audio.play("prop_chime", 0.45);
        }
      }
    } else if (propName === "grimoire") {
      const worldPos = new THREE3.Vector3();
      hitMesh.getWorldPosition(worldPos);
      this.emitParticleBurst(worldPos.add(new THREE3.Vector3(0, 0.08, 0)), [16769658, 16758840, 16774592], 22, [0.25, 0.8]);
      this.audio.play("prop_chime", 0.45);
    } else {
      const worldPos = new THREE3.Vector3();
      hitMesh.getWorldPosition(worldPos);
      this.emitParticleBurst(worldPos, [16766072, 10074367], 10, [0.2, 0.6]);
      this.audio.play("prop_chime", 0.35);
    }
    sendSanctumEvent({ type: "SANCTUM_3D_EVENT", event: "PROP_CLICKED", prop: propName });
  }
  handleMessage(ev) {
    const data = ev.data;
    if (!data || typeof data !== "object" || data.type !== "SANCTUM_CMD") return;
    this.hostControlled = true;
    if (typeof data.candlesLit === "number") {
      this.setCandlesLit(data.candlesLit);
    }
    if (data.phase === "idle" || data.phase === "focus" || data.phase === "break") {
      this.setPhase(data.phase);
    }
    if (typeof data.relicsUnlocked === "number") {
      this.setRelicsUnlocked(data.relicsUnlocked);
    }
    if (data.spawnWraith) {
      this.spawnWraith();
    }
  }
  handlePointerDown(e) {
    this.audio.unlockAndStart();
    this.pointerIsDown = true;
    this.pointerDownPos.set(e.clientX, e.clientY);
  }
  handlePointerMove(e) {
    const rect = this.canvas.getBoundingClientRect();
    this.pointerNdc.set(
      (e.clientX - rect.left) / Math.max(1, rect.width) * 2 - 1,
      -((e.clientY - rect.top) / Math.max(1, rect.height)) * 2 + 1
    );
    if (this.pointerIsDown) return;
    this.raycaster.setFromCamera(this.pointerNdc, this.camera);
    const hits = this.raycaster.intersectObjects(this.interactiveHits, false);
    this.hoveredHit = hits.length > 0 ? hits[0].object : null;
    this.canvas.style.cursor = this.hoveredHit ? "pointer" : "grab";
  }
  handlePointerUp(e) {
    if (!this.pointerIsDown) return;
    this.pointerIsDown = false;
    const dx = e.clientX - this.pointerDownPos.x;
    const dy = e.clientY - this.pointerDownPos.y;
    if (dx * dx + dy * dy > 36) return;
    const rect = this.canvas.getBoundingClientRect();
    this.pointerNdc.set(
      (e.clientX - rect.left) / Math.max(1, rect.width) * 2 - 1,
      -((e.clientY - rect.top) / Math.max(1, rect.height)) * 2 + 1
    );
    this.raycaster.setFromCamera(this.pointerNdc, this.camera);
    const hits = this.raycaster.intersectObjects(this.interactiveHits, false);
    if (hits.length === 0) return;
    const hitObj = hits[0].object;
    if (typeof hitObj.userData.wraithId === "number") {
      const wraith = this.wraiths.find((w) => w.id === hitObj.userData.wraithId);
      if (wraith) {
        this.banishWraith(wraith);
      }
      return;
    }
    const propName = hitObj.userData.propName;
    if (propName) {
      this.handlePropActivation(propName, hitObj);
    }
  }
  handleResize() {
    const w = Math.max(1, window.innerWidth);
    const h = Math.max(1, window.innerHeight);
    this.camera.aspect = w / h;
    if (this.camera.aspect < 1) {
      this.camera.fov = Math.min(58, 43 / Math.max(0.68, this.camera.aspect));
    } else {
      this.camera.fov = 43;
    }
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h, false);
    this.composer.setSize(w, h);
    this.bloomPass.resolution.set(w, h);
    const pr = Math.min(window.devicePixelRatio || 1, 2);
    this.dustMat.uniforms.uPixelRatio.value = pr;
    if (this.grimoire) {
      this.grimoire.moteMat.uniforms.uPixelRatio.value = pr;
    }
  }
  pollGamepad(dt) {
    if (!navigator.getGamepads) return;
    const pads = navigator.getGamepads();
    const pad = pads?.[0];
    if (!pad) return;
    const ax0 = Math.abs(pad.axes[0] ?? 0) > 0.14 ? pad.axes[0] : 0;
    const ax1 = Math.abs(pad.axes[1] ?? 0) > 0.14 ? pad.axes[1] : 0;
    if (ax0 !== 0 || ax1 !== 0) {
      const offset = this.camera.position.clone().sub(this.controls.target);
      const sph = new THREE3.Spherical().setFromVector3(offset);
      sph.theta = THREE3.MathUtils.clamp(
        sph.theta - ax0 * dt * 1.4,
        this.controls.minAzimuthAngle,
        this.controls.maxAzimuthAngle
      );
      sph.phi = THREE3.MathUtils.clamp(
        sph.phi + ax1 * dt * 1,
        this.controls.minPolarAngle,
        this.controls.maxPolarAngle
      );
      offset.setFromSpherical(sph);
      this.camera.position.copy(this.controls.target).add(offset);
    }
  }
  step(dt) {
    const clampedDt = Math.min(0.05, Math.max(1e-4, dt));
    this.elapsed += clampedDt;
    const t = this.elapsed;
    const breathX = Math.sin(t * 0.42) * 0.018;
    const breathY = Math.sin(t * 0.72) * 0.015;
    this.controls.target.x += breathX - this.prevBreathX;
    this.controls.target.y += breathY - this.prevBreathY;
    this.prevBreathX = breathX;
    this.prevBreathY = breathY;
    this.pollGamepad(clampedDt);
    this.controls.update();
    this.rainMat.uniforms.uTime.value = t;
    this.fireFlameMat.uniforms.uTime.value = t;
    this.dustMat.uniforms.uTime.value = t;
    if (this.grimoire) {
      this.grimoire.moteMat.uniforms.uTime.value = t;
      const runePulse = 0.9 + 0.28 * Math.sin(t * 2.1);
      for (const pMat of this.grimoire.pageMats) {
        pMat.emissiveIntensity = runePulse;
      }
      this.grimoire.glowLight.intensity = 0.42 + 0.12 * Math.sin(t * 2.1);
    }
    const targetEmerald = this.phase === "break" ? 1 : 0;
    const targetFocus = this.phase === "focus" ? 1 : 0;
    this.emeraldLerp = THREE3.MathUtils.lerp(this.emeraldLerp, targetEmerald, clampedDt * 2.5);
    this.focusLerp = THREE3.MathUtils.lerp(this.focusLerp, targetFocus, clampedDt * 2.5);
    this.rainMat.uniforms.uEmeraldTint.value = this.emeraldLerp;
    this.rainMat.uniforms.uMoonBoost.value = 0.78 - this.focusLerp * 0.16 + this.emeraldLerp * 0.1;
    const moonIdle = new THREE3.Color(9356543);
    const moonFocus = new THREE3.Color(7247086);
    const moonBreak = new THREE3.Color(5433008);
    this.moonLight.color.copy(moonIdle).lerp(moonFocus, this.focusLerp).lerp(moonBreak, this.emeraldLerp);
    this.moonLight.intensity = 2.5 - this.focusLerp * 0.35 + this.emeraldLerp * 0.25;
    this.moonRimSpot.color.copy(this.moonLight.color);
    for (const shaftMat of this.moonShaftMats) {
      shaftMat.uniforms.uTime.value = t;
      shaftMat.uniforms.uColor.value.copy(this.moonLight.color);
    }
    const fireFlicker = 0.9 + 0.14 * Math.sin(t * 8.3) + 0.08 * Math.sin(t * 19.7);
    this.fireLight.intensity = 4.2 * fireFlicker;
    this.fireLight.position.x = -2.32 + Math.sin(t * 11.1) * 0.025;
    this.fireLight.position.y = 0.58 + Math.cos(t * 13.4) * 0.02;
    this.fireBounceLight.intensity = 8.4 * fireFlicker;
    if (this.emberPositions && this.emberPoints) {
      for (let i = 0; i < this.emberPositions.length / 3; i++) {
        this.emberPositions[i * 3 + 1] += clampedDt * (0.35 + i % 5 * 0.06);
        this.emberPositions[i * 3] += Math.sin(t * 3 + i) * clampedDt * 0.08;
        if (this.emberPositions[i * 3 + 1] > 0.95) {
          this.emberPositions[i * 3 + 1] = 0.02;
          this.emberPositions[i * 3] = (Math.random() - 0.5) * 0.46;
        }
      }
      this.emberPoints.geometry.attributes.position.needsUpdate = true;
    }
    const targetSpeed = this.phase === "focus" ? 3.8 : this.phase === "break" ? 0.68 : 1;
    this.astrolabeSpeedCur = THREE3.MathUtils.lerp(this.astrolabeSpeedCur, targetSpeed, clampedDt * 3);
    this.astrolabePulse = Math.max(0, this.astrolabePulse - clampedDt * 1.8);
    const spin = clampedDt * (this.astrolabeSpeedCur + this.astrolabePulse * 3.5);
    this.astrolabeGroup.position.y = 1.65 + Math.sin(t * 1.65) * 0.04;
    if (this.astrolabeOuter) {
      this.astrolabeOuter.rotation.y += spin * 0.55;
      this.astrolabeOuter.rotation.z += spin * 0.12;
    }
    if (this.astrolabeMid) {
      this.astrolabeMid.rotation.x += spin * 0.85;
      this.astrolabeMid.rotation.y -= spin * 0.4;
    }
    if (this.astrolabeInner) {
      this.astrolabeInner.rotation.z += spin * 1.25;
      this.astrolabeInner.rotation.x -= spin * 0.48;
    }
    if (this.astrolabeCore) {
      this.astrolabeCore.rotation.y += spin * 1.6;
    }
    const coreIdle = new THREE3.Color(16764250);
    const coreFocus = new THREE3.Color(15113983);
    const coreBreak = new THREE3.Color(2686856);
    const activeCoreCol = coreIdle.clone().lerp(coreFocus, this.focusLerp).lerp(coreBreak, this.emeraldLerp);
    if (this.astrolabeCoreMat) {
      this.astrolabeCoreMat.color.copy(activeCoreCol);
      this.astrolabeCoreMat.emissive.copy(activeCoreCol);
      this.astrolabeCoreMat.emissiveIntensity = 1.55 + this.focusLerp * 0.55 + this.emeraldLerp * 0.95 + this.astrolabePulse * 1;
    }
    const brassViolet = new THREE3.Color(7224575);
    const brassBreak = new THREE3.Color(1507194);
    const activeBrassRim = brassViolet.clone().lerp(brassBreak, this.emeraldLerp);
    for (const bMat of this.astrolabeBrassMats) {
      bMat.emissive.copy(activeBrassRim);
      bMat.emissiveIntensity = 0.24 + this.emeraldLerp * 0.55 + this.astrolabePulse * 0.3;
    }
    this.astrolabeLight.color.copy(activeCoreCol);
    this.astrolabeLight.intensity = 1.65 + this.focusLerp * 0.65 + this.emeraldLerp * 1 + this.astrolabePulse * 0.9;
    this.astrolabeLight.position.y = this.astrolabeGroup.position.y;
    this.astrolabeVioletLight.position.y = this.astrolabeGroup.position.y + 0.14;
    this.astrolabeVioletLight.intensity = 1.35 + 0.25 * Math.sin(t * 2.4) + this.astrolabePulse * 0.8;
    if (this.astrolabeAuraMat) {
      this.astrolabeAuraMat.opacity = 0.38 + 0.1 * Math.sin(t * 2.2) + this.astrolabePulse * 0.22;
    }
    for (const c of this.candles) {
      const targetLit = c.lit ? 1 : 0;
      c.litAmount = THREE3.MathUtils.lerp(c.litAmount, targetLit, clampedDt * 6.5);
      c.flare = Math.max(0, c.flare - clampedDt * 2.2);
      c.flameOuterMat.uniforms.uTime.value = t;
      c.flameOuterMat.uniforms.uLit.value = c.litAmount;
      c.flameOuterMat.uniforms.uFlare.value = c.flare;
      c.flameCoreMat.uniforms.uTime.value = t;
      c.flameCoreMat.uniforms.uLit.value = c.litAmount;
      c.flameCoreMat.uniforms.uFlare.value = c.flare;
      const flicker = 0.88 + 0.15 * Math.sin(t * 10.5 + c.index * 2.1) + 0.06 * Math.cos(t * 17.3 + c.index);
      c.haloMat.opacity = c.litAmount * (0.32 + c.flare * 0.3) * flicker;
      if (c.litAmount > 0.01) {
        c.light.visible = true;
        c.light.intensity = c.litAmount * (1.15 + c.flare * 1) * flicker;
      } else {
        c.light.visible = false;
        c.light.intensity = 0;
      }
    }
    for (const r of this.relics) {
      const targetReveal = r.unlocked ? 1 : 0;
      r.revealProgress = THREE3.MathUtils.lerp(r.revealProgress, targetReveal, clampedDt * 4.5);
      r.baseRuneMesh.rotation.z += clampedDt * (r.unlocked ? 0.38 : 0.14);
      if (r.relicGroup) {
        if (r.revealProgress > 0.01) {
          r.relicGroup.visible = true;
          const mult = r.propName === "relic_raven_skull" ? 1.42 : 1.24;
          const s = r.revealProgress * mult;
          r.relicGroup.scale.setScalar(s);
          if (r.propName === "relic_philosopher_crystal") {
            r.relicGroup.position.y = 0.905 + Math.sin(t * 2.2) * 0.025;
            r.relicGroup.rotation.y += clampedDt * 0.45;
          } else if (r.propName === "relic_spectral_lantern") {
            r.relicGroup.position.y = 0.905 + Math.sin(t * 1.8 + 1) * 0.016;
          } else if (r.propName === "relic_hourglass") {
            r.relicGroup.position.y = 0.905 + Math.sin(t * 1.4 + 0.5) * 0.01;
          }
        } else {
          r.relicGroup.visible = false;
        }
      }
      if (r.extras) {
        if (r.revealProgress > 0.05) {
          r.extras.light.visible = true;
          r.extras.light.intensity = r.revealProgress * (1.8 + 0.3 * Math.sin(t * 3.1 + r.index));
          if (r.extras.orbitGroup) {
            r.extras.orbitGroup.rotation.z += clampedDt * 1.15;
            r.extras.orbitGroup.rotation.y += clampedDt * 0.65;
          }
          if (r.extras.pulseMat) {
            r.extras.pulseMat.opacity = r.revealProgress * (0.62 + 0.16 * Math.sin(t * 3.4 + r.index));
          }
        } else {
          r.extras.light.visible = false;
          r.extras.light.intensity = 0;
        }
      }
      const hoverBoost = this.hoveredHit === r.hitMesh ? 0.35 : 0;
      const pulse = 0.5 + 0.12 * Math.sin(t * 2.2 + r.index * 1.3);
      r.baseRuneMat.opacity = Math.min(1, (r.unlocked ? 0.88 : pulse) + hoverBoost);
      if (r.unlocked && r.extras) {
        r.baseRuneMat.color.copy(r.extras.baseColor);
        r.topRuneMat.color.copy(r.extras.baseColor);
      } else {
        r.baseRuneMat.color.setHex(7044351);
        r.topRuneMat.color.setHex(8088831);
      }
      r.topRuneMat.opacity = Math.min(1, (r.unlocked ? 0.72 : 0.24 + 0.08 * Math.sin(t * 2.4 + r.index)) + hoverBoost);
    }
    if (!this.hostControlled) {
      this.nextWraithSpawnIn -= clampedDt;
      if (this.nextWraithSpawnIn <= 0) {
        this.spawnWraith();
        this.nextWraithSpawnIn = 14;
      }
    }
    for (let i = this.wraiths.length - 1; i >= 0; i--) {
      const w = this.wraiths[i];
      w.age += clampedDt;
      w.coreMat.uniforms.uTime.value = t;
      w.veilMat.uniforms.uTime.value = t;
      const isHovered = this.hoveredHit === w.hitMesh ? 1 : 0;
      w.coreMat.uniforms.uHover.value = isHovered;
      w.veilMat.uniforms.uHover.value = isHovered;
      if (w.banishing) {
        w.banishTimer += clampedDt;
        const p = Math.min(1, w.banishTimer / 0.32);
        w.root.scale.setScalar(1 + p * 0.65);
        w.root.position.y += clampedDt * 0.95;
        if (p >= 1) {
          this.scene.remove(w.root);
          this.wraiths.splice(i, 1);
        }
      } else {
        this.updateWraithPosition(w);
        w.trailTimer += clampedDt;
        if (w.trailTimer >= 0.036) {
          w.trailTimer = 0;
          const tailOrigin = w.root.position.clone().add(
            new THREE3.Vector3((Math.random() - 0.5) * 0.1, -0.14 + (Math.random() - 0.5) * 0.08, (Math.random() - 0.5) * 0.1)
          );
          this.emitParticleBurst(
            tailOrigin,
            [4647679, 10179327, 7525631],
            2,
            [0.04, 0.16],
            -0.08,
            [0.55, 0.95],
            [0.055, 0.095]
          );
        }
      }
    }
    for (let i = this.burstParticles.length - 1; i >= 0; i--) {
      const p = this.burstParticles[i];
      p.life += clampedDt;
      if (p.life >= p.maxLife) {
        this.burstParticles.splice(i, 1);
        continue;
      }
      p.vel.y -= clampedDt * p.gravity;
      p.pos.addScaledVector(p.vel, clampedDt);
    }
    for (let i = 0; i < this.maxBurstParticles; i++) {
      if (i < this.burstParticles.length) {
        const p = this.burstParticles[i];
        const fade = 1 - p.life / p.maxLife;
        this.burstPositions[i * 3] = p.pos.x;
        this.burstPositions[i * 3 + 1] = p.pos.y;
        this.burstPositions[i * 3 + 2] = p.pos.z;
        this.burstColors[i * 3] = p.color.r * fade;
        this.burstColors[i * 3 + 1] = p.color.g * fade;
        this.burstColors[i * 3 + 2] = p.color.b * fade;
        this.burstSizes[i] = p.size * fade;
      } else {
        this.burstSizes[i] = 0;
      }
    }
    this.burstGeo.attributes.position.needsUpdate = true;
    this.burstGeo.attributes.aColor.needsUpdate = true;
    this.burstGeo.attributes.aSize.needsUpdate = true;
  }
  getState() {
    const offset = this.camera.position.clone().sub(this.controls.target);
    const sph = new THREE3.Spherical().setFromVector3(offset);
    return {
      screen: "playing",
      score: this.wraithsBanished,
      lives: 1,
      candlesLit: this.candlesLitCount,
      phase: this.phase,
      relicsUnlocked: this.relicsUnlockedCount,
      activeWraiths: this.wraiths.filter((w) => !w.banishing).length,
      wraithsBanished: this.wraithsBanished,
      lastPropClicked: this.lastPropClicked,
      embedded: isEmbeddedInParent(),
      player: {
        azimuthDeg: Math.round(sph.theta * 180 / Math.PI),
        polarDeg: Math.round(sph.phi * 180 / Math.PI),
        distance: Number(sph.radius.toFixed(2))
      }
    };
  }
  sim(seconds) {
    const steps = Math.max(1, Math.round(seconds / (1 / 60)));
    for (let i = 0; i < steps; i++) {
      this.step(1 / 60);
    }
    this.composer.render();
  }
  pause() {
    this.paused = true;
  }
  resume() {
    this.paused = false;
  }
  startLoop() {
    const tick = (now) => {
      this.rafId = requestAnimationFrame(tick);
      this.timer.update(now);
      const dt = this.timer.getDelta();
      if (!this.paused) {
        this.step(dt);
      }
      this.composer.render();
    };
    this.rafId = requestAnimationFrame(tick);
  }
  dispose() {
    cancelAnimationFrame(this.rafId);
    window.removeEventListener("resize", this.onResizeBound);
    this.canvas.removeEventListener("pointerdown", this.onPointerDownBound);
    this.canvas.removeEventListener("pointermove", this.onPointerMoveBound);
    window.removeEventListener("pointerup", this.onPointerUpBound);
    window.removeEventListener("message", this.onMessageBound);
    this.canvas.removeEventListener("webglcontextlost", this.onContextLostBound);
    this.controls.dispose();
    this.composer.dispose();
    this.renderer.dispose();
    this.audio.dispose();
  }
};

// src/main.ts
async function bootstrap() {
  const canvas = document.getElementById("sanctum-canvas");
  if (!canvas) {
    throw new Error("Missing #sanctum-canvas element");
  }
  const sanctum = new SanctumScene(canvas);
  await sanctum.init();
  const handle = {
    get state() {
      return sanctum.getState();
    },
    sim(seconds) {
      sanctum.sim(seconds);
    },
    pause() {
      sanctum.pause();
    },
    resume() {
      sanctum.resume();
    },
    setCandlesLit(count) {
      sanctum.setCandlesLit(count);
    },
    setPhase(phase) {
      sanctum.setPhase(phase);
    },
    setRelicsUnlocked(count) {
      sanctum.setRelicsUnlocked(count);
    },
    spawnWraith() {
      sanctum.spawnWraith();
    },
    clickProp(propName) {
      return sanctum.clickProp(propName);
    },
    banishNearestWraith() {
      return sanctum.banishNearestWraith();
    }
  };
  window.game = handle;
}
void bootstrap().catch((err) => {
  console.error("[Nocturne Sanctum] Bootstrap failed:", err);
});
//# sourceMappingURL=data:application/json;base64,ewogICJ2ZXJzaW9uIjogMywKICAic291cmNlcyI6IFsiLi4vc3JjL3NjZW5lL1NhbmN0dW1TY2VuZS50cyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL0JWSC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL0NvbnN0YW50cy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9BcnJheUJveFV0aWxpdGllcy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2J1aWxkL2NvbXB1dGVCb3VuZHNVdGlscy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2J1aWxkL3NwbGl0VXRpbHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9idWlsZC9zb3J0VXRpbHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9idWlsZC9idWlsZFRyZWUuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9jYXN0L3NoYXBlY2FzdC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9QcmltaXRpdmVQb29sLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvdXRpbHMvQnVmZmVyU3RhY2suanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9jYXN0L2J2aGNhc3QuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9CVkhUcmF2ZXJzYWxIZWxwZXIuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9HZW9tZXRyeUJWSC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9CdWZmZXJVdGlscy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2J1aWxkL2dlb21ldHJ5VXRpbHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9NZXNoQlZILmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL21hdGgvT3JpZW50ZWRCb3guanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvbWF0aC9TZXBhcmF0aW5nQXhpc0JvdW5kcy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9tYXRoL0V4dGVuZGVkVHJpYW5nbGUuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvbWF0aC9NYXRoVXRpbGl0aWVzLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL3V0aWxzL0V4dGVuZGVkVHJpYW5nbGVQb29sLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9jbG9zZXN0UG9pbnRUb1BvaW50LmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL3V0aWxzL1RocmVlUmF5SW50ZXJzZWN0VXRpbGl0aWVzLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL3V0aWxzL1RyaWFuZ2xlVXRpbGl0aWVzLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvdXRpbHMvaXRlcmF0aW9uVXRpbHMuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9yZWZpdC5nZW5lcmF0ZWQuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS91dGlscy9pbnRlcnNlY3RVdGlscy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL3V0aWxzL2l0ZXJhdGlvblV0aWxzX2luZGlyZWN0LmdlbmVyYXRlZC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2Nhc3QvcmF5Y2FzdC5nZW5lcmF0ZWQuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9jYXN0L3JheWNhc3RGaXJzdC5nZW5lcmF0ZWQuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9jYXN0L2ludGVyc2VjdHNHZW9tZXRyeS5nZW5lcmF0ZWQuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9jYXN0L2Nsb3Nlc3RQb2ludFRvR2VvbWV0cnkuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9yZWZpdF9pbmRpcmVjdC5nZW5lcmF0ZWQuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9jYXN0L3JheWNhc3RfaW5kaXJlY3QuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9yYXljYXN0Rmlyc3RfaW5kaXJlY3QuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9pbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9jbG9zZXN0UG9pbnRUb0dlb21ldHJ5X2luZGlyZWN0LmdlbmVyYXRlZC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9HZW9tZXRyeVJheUludGVyc2VjdFV0aWxpdGllcy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9FeHRlbnNpb25VdGlsaXRpZXMuanMiLCAiLi4vc3JjL3BsYXRmb3JtLnRzIiwgIi4uL3NyYy9hdWRpby9TYW5jdHVtQXVkaW8udHMiLCAiLi4vc3JjL3NoYWRlcnMvU2FuY3R1bVNoYWRlcnMudHMiLCAiLi4vc3JjL3NjZW5lL1NhbmN0dW1EZXRhaWxzLnRzIiwgIi4uL3NyYy9tYWluLnRzIl0sCiAgInNvdXJjZXNDb250ZW50IjogWyJpbXBvcnQgKiBhcyBUSFJFRSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBPcmJpdENvbnRyb2xzIH0gZnJvbSAndGhyZWUvYWRkb25zL2NvbnRyb2xzL09yYml0Q29udHJvbHMuanMnO1xuaW1wb3J0IHsgR0xURkxvYWRlciB9IGZyb20gJ3RocmVlL2FkZG9ucy9sb2FkZXJzL0dMVEZMb2FkZXIuanMnO1xuaW1wb3J0IHsgRWZmZWN0Q29tcG9zZXIgfSBmcm9tICd0aHJlZS9hZGRvbnMvcG9zdHByb2Nlc3NpbmcvRWZmZWN0Q29tcG9zZXIuanMnO1xuaW1wb3J0IHsgUmVuZGVyUGFzcyB9IGZyb20gJ3RocmVlL2FkZG9ucy9wb3N0cHJvY2Vzc2luZy9SZW5kZXJQYXNzLmpzJztcbmltcG9ydCB7IFVucmVhbEJsb29tUGFzcyB9IGZyb20gJ3RocmVlL2FkZG9ucy9wb3N0cHJvY2Vzc2luZy9VbnJlYWxCbG9vbVBhc3MuanMnO1xuaW1wb3J0IHsgT3V0cHV0UGFzcyB9IGZyb20gJ3RocmVlL2FkZG9ucy9wb3N0cHJvY2Vzc2luZy9PdXRwdXRQYXNzLmpzJztcbmltcG9ydCB7IGNvbXB1dGVCb3VuZHNUcmVlLCBkaXNwb3NlQm91bmRzVHJlZSwgYWNjZWxlcmF0ZWRSYXljYXN0IH0gZnJvbSAndGhyZWUtbWVzaC1idmgnO1xuaW1wb3J0IHR5cGUgeyBQaGFzZU1vZGUsIFNhbmN0dW1DbWRQYXlsb2FkLCBTYW5jdHVtU3RhdGUgfSBmcm9tICcuLi90eXBlcyc7XG5pbXBvcnQgeyBzZW5kU2FuY3R1bUV2ZW50LCBpc0VtYmVkZGVkSW5QYXJlbnQgfSBmcm9tICcuLi9wbGF0Zm9ybSc7XG5pbXBvcnQgeyBTYW5jdHVtQXVkaW8gfSBmcm9tICcuLi9hdWRpby9TYW5jdHVtQXVkaW8nO1xuaW1wb3J0IHtcbiAgY3JlYXRlQ2FuZGxlRmxhbWVNYXRlcmlhbCxcbiAgY3JlYXRlRHVzdE1vdGVNYXRlcmlhbCxcbiAgY3JlYXRlRmlyZUZsYW1lTWF0ZXJpYWwsXG4gIGNyZWF0ZU1vb25TaGFmdE1hdGVyaWFsLFxuICBjcmVhdGVSYWluV2luZG93TWF0ZXJpYWwsXG4gIGNyZWF0ZVdyYWl0aE1hdGVyaWFsLFxufSBmcm9tICcuLi9zaGFkZXJzL1NhbmN0dW1TaGFkZXJzJztcbmltcG9ydCB7XG4gIGNyZWF0ZUdyaW1vaXJlU3BlbGxib29rLFxuICBjcmVhdGVQZWRlc3RhbFJ1bmVUZXh0dXJlLFxuICBjcmVhdGVSYWRpYWxHbG93VGV4dHVyZSxcbiAgZW5oYW5jZVJlbGljVmlzdWFscyxcbiAgdHlwZSBHcmltb2lyZVJpZyxcbiAgdHlwZSBSZWxpY1Zpc3VhbEV4dHJhcyxcbn0gZnJvbSAnLi9TYW5jdHVtRGV0YWlscyc7XG5cblRIUkVFLkJ1ZmZlckdlb21ldHJ5LnByb3RvdHlwZS5jb21wdXRlQm91bmRzVHJlZSA9IGNvbXB1dGVCb3VuZHNUcmVlO1xuVEhSRUUuQnVmZmVyR2VvbWV0cnkucHJvdG90eXBlLmRpc3Bvc2VCb3VuZHNUcmVlID0gZGlzcG9zZUJvdW5kc1RyZWU7XG5USFJFRS5NZXNoLnByb3RvdHlwZS5yYXljYXN0ID0gYWNjZWxlcmF0ZWRSYXljYXN0O1xuXG5jb25zdCBDQU5ETEVfTElHSFRfT1JERVIgPSBbMywgMSwgNSwgMiwgNCwgMCwgNl07XG5cbmludGVyZmFjZSBDYW5kbGVFbnRyeSB7XG4gIGluZGV4OiBudW1iZXI7XG4gIHByb3BOYW1lOiBzdHJpbmc7XG4gIHJvb3Q6IFRIUkVFLkdyb3VwO1xuICBmbGFtZU1lc2g6IFRIUkVFLk1lc2g7XG4gIGZsYW1lT3V0ZXJNYXQ6IFRIUkVFLlNoYWRlck1hdGVyaWFsO1xuICBmbGFtZUNvcmVNYXQ6IFRIUkVFLlNoYWRlck1hdGVyaWFsO1xuICBoYWxvTWF0OiBUSFJFRS5TcHJpdGVNYXRlcmlhbDtcbiAgbGlnaHQ6IFRIUkVFLlBvaW50TGlnaHQ7XG4gIGhpdE1lc2g6IFRIUkVFLk1lc2g7XG4gIGxpdDogYm9vbGVhbjtcbiAgbGl0QW1vdW50OiBudW1iZXI7XG4gIGZsYXJlOiBudW1iZXI7XG59XG5cbmludGVyZmFjZSBSZWxpY0VudHJ5IHtcbiAgaW5kZXg6IG51bWJlcjtcbiAgcHJvcE5hbWU6IHN0cmluZztcbiAgcGVkZXN0YWxHcm91cDogVEhSRUUuR3JvdXA7XG4gIHJlbGljR3JvdXA6IFRIUkVFLkdyb3VwIHwgbnVsbDtcbiAgYmFzZVJ1bmVNZXNoOiBUSFJFRS5NZXNoO1xuICBiYXNlUnVuZU1hdDogVEhSRUUuTWVzaEJhc2ljTWF0ZXJpYWw7XG4gIHRvcFJ1bmVNYXQ6IFRIUkVFLk1lc2hCYXNpY01hdGVyaWFsO1xuICBleHRyYXM6IFJlbGljVmlzdWFsRXh0cmFzIHwgbnVsbDtcbiAgaGl0TWVzaDogVEhSRUUuTWVzaDtcbiAgdW5sb2NrZWQ6IGJvb2xlYW47XG4gIHJldmVhbFByb2dyZXNzOiBudW1iZXI7XG4gIGFuY2hvclBvczogVEhSRUUuVmVjdG9yMztcbn1cblxuaW50ZXJmYWNlIFdyYWl0aEVudHJ5IHtcbiAgaWQ6IG51bWJlcjtcbiAgcm9vdDogVEhSRUUuR3JvdXA7XG4gIGNvcmVNYXQ6IFRIUkVFLlNoYWRlck1hdGVyaWFsO1xuICB2ZWlsTWF0OiBUSFJFRS5TaGFkZXJNYXRlcmlhbDtcbiAgaGl0TWVzaDogVEhSRUUuTWVzaDtcbiAgcGhhc2VPZmZzZXQ6IG51bWJlcjtcbiAgYWdlOiBudW1iZXI7XG4gIG9yYml0UmFkaXVzWDogbnVtYmVyO1xuICBvcmJpdFJhZGl1c1o6IG51bWJlcjtcbiAgYmFzZVk6IG51bWJlcjtcbiAgc3BlZWQ6IG51bWJlcjtcbiAgdHJhaWxUaW1lcjogbnVtYmVyO1xuICBiYW5pc2hpbmc6IGJvb2xlYW47XG4gIGJhbmlzaFRpbWVyOiBudW1iZXI7XG59XG5cbmludGVyZmFjZSBCdXJzdFBhcnRpY2xlIHtcbiAgcG9zOiBUSFJFRS5WZWN0b3IzO1xuICB2ZWw6IFRIUkVFLlZlY3RvcjM7XG4gIGNvbG9yOiBUSFJFRS5Db2xvcjtcbiAgbGlmZTogbnVtYmVyO1xuICBtYXhMaWZlOiBudW1iZXI7XG4gIHNpemU6IG51bWJlcjtcbiAgZ3Jhdml0eTogbnVtYmVyO1xufVxuXG5pbnRlcmZhY2UgVGV4dHVyZVNldCB7XG4gIG1hcDogVEhSRUUuVGV4dHVyZTtcbiAgbm9ybWFsTWFwOiBUSFJFRS5UZXh0dXJlO1xuICByb3VnaG5lc3NNYXA6IFRIUkVFLlRleHR1cmU7XG59XG5cbmV4cG9ydCBjbGFzcyBTYW5jdHVtU2NlbmUge1xuICBwcml2YXRlIGNhbnZhczogSFRNTENhbnZhc0VsZW1lbnQ7XG4gIHByaXZhdGUgcmVuZGVyZXI6IFRIUkVFLldlYkdMUmVuZGVyZXI7XG4gIHByaXZhdGUgc2NlbmU6IFRIUkVFLlNjZW5lO1xuICBwcml2YXRlIGNhbWVyYTogVEhSRUUuUGVyc3BlY3RpdmVDYW1lcmE7XG4gIHByaXZhdGUgY29udHJvbHM6IE9yYml0Q29udHJvbHM7XG4gIHByaXZhdGUgY29tcG9zZXI6IEVmZmVjdENvbXBvc2VyO1xuICBwcml2YXRlIGJsb29tUGFzczogVW5yZWFsQmxvb21QYXNzO1xuICBwcml2YXRlIGF1ZGlvOiBTYW5jdHVtQXVkaW87XG5cbiAgcHJpdmF0ZSBlbGFwc2VkID0gMDtcbiAgcHJpdmF0ZSBwYXVzZWQgPSBmYWxzZTtcbiAgcHJpdmF0ZSBob3N0Q29udHJvbGxlZCA9IGZhbHNlO1xuICBwcml2YXRlIHJhZklkID0gMDtcbiAgcHJpdmF0ZSB0aW1lciA9IG5ldyBUSFJFRS5UaW1lcigpO1xuXG4gIC8vIFN0YXRlXG4gIHByaXZhdGUgY2FuZGxlc0xpdENvdW50ID0gMDtcbiAgcHJpdmF0ZSBwaGFzZTogUGhhc2VNb2RlID0gJ2lkbGUnO1xuICBwcml2YXRlIHJlbGljc1VubG9ja2VkQ291bnQgPSAwO1xuICBwcml2YXRlIHdyYWl0aHNCYW5pc2hlZCA9IDA7XG4gIHByaXZhdGUgbGFzdFByb3BDbGlja2VkOiBzdHJpbmcgfCBudWxsID0gbnVsbDtcbiAgcHJpdmF0ZSBuZXh0V3JhaXRoU3Bhd25JbiA9IDEyLjA7XG4gIHByaXZhdGUgd3JhaXRoSWRDb3VudGVyID0gMTtcblxuICAvLyBJbnRlcmFjdGl2ZSAmIGFuaW1hdGVkIHJlZmVyZW5jZXNcbiAgcHJpdmF0ZSBpbnRlcmFjdGl2ZUhpdHM6IFRIUkVFLk9iamVjdDNEW10gPSBbXTtcbiAgcHJpdmF0ZSBob3ZlcmVkSGl0OiBUSFJFRS5PYmplY3QzRCB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIGNhbmRsZXM6IENhbmRsZUVudHJ5W10gPSBbXTtcbiAgcHJpdmF0ZSByZWxpY3M6IFJlbGljRW50cnlbXSA9IFtdO1xuICBwcml2YXRlIHdyYWl0aHM6IFdyYWl0aEVudHJ5W10gPSBbXTtcbiAgcHJpdmF0ZSBncmltb2lyZTogR3JpbW9pcmVSaWcgfCBudWxsID0gbnVsbDtcblxuICAvLyBBc3Ryb2xhYmVcbiAgcHJpdmF0ZSBhc3Ryb2xhYmVHcm91cCA9IG5ldyBUSFJFRS5Hcm91cCgpO1xuICBwcml2YXRlIGFzdHJvbGFiZU91dGVyOiBUSFJFRS5PYmplY3QzRCB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIGFzdHJvbGFiZU1pZDogVEhSRUUuT2JqZWN0M0QgfCBudWxsID0gbnVsbDtcbiAgcHJpdmF0ZSBhc3Ryb2xhYmVJbm5lcjogVEhSRUUuT2JqZWN0M0QgfCBudWxsID0gbnVsbDtcbiAgcHJpdmF0ZSBhc3Ryb2xhYmVDb3JlOiBUSFJFRS5PYmplY3QzRCB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIGFzdHJvbGFiZUJyYXNzTWF0czogVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWxbXSA9IFtdO1xuICBwcml2YXRlIGFzdHJvbGFiZUNvcmVNYXQ6IFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsIHwgbnVsbCA9IG51bGw7XG4gIHByaXZhdGUgYXN0cm9sYWJlQXVyYU1hdDogVEhSRUUuU3ByaXRlTWF0ZXJpYWwgfCBudWxsID0gbnVsbDtcbiAgcHJpdmF0ZSBhc3Ryb2xhYmVMaWdodCA9IG5ldyBUSFJFRS5Qb2ludExpZ2h0KDB4ZmZjYjVjLCAyLjIsIDQuOCwgMS43KTtcbiAgcHJpdmF0ZSBhc3Ryb2xhYmVWaW9sZXRMaWdodCA9IG5ldyBUSFJFRS5Qb2ludExpZ2h0KDB4YTY1OGZmLCAxLjM1LCAzLjYsIDEuOCk7XG4gIHByaXZhdGUgYXN0cm9sYWJlUHVsc2UgPSAwO1xuICBwcml2YXRlIGFzdHJvbGFiZVNwZWVkQ3VyID0gMS4wO1xuICBwcml2YXRlIGVtZXJhbGRMZXJwID0gMDtcbiAgcHJpdmF0ZSBmb2N1c0xlcnAgPSAwO1xuXG4gIC8vIExpZ2h0aW5nICYgc2hhZGVyc1xuICBwcml2YXRlIGhlbWlMaWdodDogVEhSRUUuSGVtaXNwaGVyZUxpZ2h0O1xuICBwcml2YXRlIG1vb25MaWdodDogVEhSRUUuRGlyZWN0aW9uYWxMaWdodDtcbiAgcHJpdmF0ZSBtb29uUmltU3BvdDogVEhSRUUuU3BvdExpZ2h0O1xuICBwcml2YXRlIGZpcmVMaWdodDogVEhSRUUuUG9pbnRMaWdodDtcbiAgcHJpdmF0ZSBmaXJlQm91bmNlTGlnaHQ6IFRIUkVFLlNwb3RMaWdodDtcbiAgcHJpdmF0ZSByYWluTWF0OiBUSFJFRS5TaGFkZXJNYXRlcmlhbDtcbiAgcHJpdmF0ZSBmaXJlRmxhbWVNYXQ6IFRIUkVFLlNoYWRlck1hdGVyaWFsO1xuICBwcml2YXRlIGR1c3RNYXQ6IFRIUkVFLlNoYWRlck1hdGVyaWFsO1xuICBwcml2YXRlIG1vb25TaGFmdE1hdHM6IFRIUkVFLlNoYWRlck1hdGVyaWFsW10gPSBbXTtcbiAgcHJpdmF0ZSBlbWJlclBvaW50czogVEhSRUUuUG9pbnRzIHwgbnVsbCA9IG51bGw7XG4gIHByaXZhdGUgZW1iZXJQb3NpdGlvbnM6IEZsb2F0MzJBcnJheSB8IG51bGwgPSBudWxsO1xuXG4gIC8vIEJ1cnN0ICYgd3JhaXRoIHRyYWlsIHBhcnRpY2xlIHN5c3RlbVxuICBwcml2YXRlIGJ1cnN0UGFydGljbGVzOiBCdXJzdFBhcnRpY2xlW10gPSBbXTtcbiAgcHJpdmF0ZSBidXJzdEdlbzogVEhSRUUuQnVmZmVyR2VvbWV0cnk7XG4gIHByaXZhdGUgYnVyc3RQb3NpdGlvbnM6IEZsb2F0MzJBcnJheTtcbiAgcHJpdmF0ZSBidXJzdENvbG9yczogRmxvYXQzMkFycmF5O1xuICBwcml2YXRlIGJ1cnN0U2l6ZXM6IEZsb2F0MzJBcnJheTtcbiAgcHJpdmF0ZSBidXJzdFBvaW50czogVEhSRUUuUG9pbnRzO1xuICBwcml2YXRlIHJlYWRvbmx5IG1heEJ1cnN0UGFydGljbGVzID0gNDIwO1xuXG4gIC8vIENhbWVyYSBicmVhdGhpbmcgJiBkcmFnIGRldGVjdGlvblxuICBwcml2YXRlIGJhc2VUYXJnZXQgPSBuZXcgVEhSRUUuVmVjdG9yMygwLCAxLjE0LCAtMC4xNCk7XG4gIHByaXZhdGUgcHJldkJyZWF0aFggPSAwO1xuICBwcml2YXRlIHByZXZCcmVhdGhZID0gMDtcbiAgcHJpdmF0ZSBwb2ludGVyRG93blBvcyA9IG5ldyBUSFJFRS5WZWN0b3IyKCk7XG4gIHByaXZhdGUgcG9pbnRlck5kYyA9IG5ldyBUSFJFRS5WZWN0b3IyKCk7XG4gIHByaXZhdGUgcG9pbnRlcklzRG93biA9IGZhbHNlO1xuICBwcml2YXRlIHJheWNhc3RlciA9IG5ldyBUSFJFRS5SYXljYXN0ZXIoKTtcblxuICAvLyBCb3VuZCBldmVudCBsaXN0ZW5lcnMgZm9yIGNsZWFudXBcbiAgcHJpdmF0ZSBvblJlc2l6ZUJvdW5kID0gKCkgPT4gdGhpcy5oYW5kbGVSZXNpemUoKTtcbiAgcHJpdmF0ZSBvblBvaW50ZXJEb3duQm91bmQgPSAoZTogUG9pbnRlckV2ZW50KSA9PiB0aGlzLmhhbmRsZVBvaW50ZXJEb3duKGUpO1xuICBwcml2YXRlIG9uUG9pbnRlck1vdmVCb3VuZCA9IChlOiBQb2ludGVyRXZlbnQpID0+IHRoaXMuaGFuZGxlUG9pbnRlck1vdmUoZSk7XG4gIHByaXZhdGUgb25Qb2ludGVyVXBCb3VuZCA9IChlOiBQb2ludGVyRXZlbnQpID0+IHRoaXMuaGFuZGxlUG9pbnRlclVwKGUpO1xuICBwcml2YXRlIG9uTWVzc2FnZUJvdW5kID0gKGU6IE1lc3NhZ2VFdmVudCkgPT4gdGhpcy5oYW5kbGVNZXNzYWdlKGUpO1xuICBwcml2YXRlIG9uQ29udGV4dExvc3RCb3VuZCA9IChlOiBFdmVudCkgPT4gZS5wcmV2ZW50RGVmYXVsdCgpO1xuXG4gIGNvbnN0cnVjdG9yKGNhbnZhczogSFRNTENhbnZhc0VsZW1lbnQpIHtcbiAgICB0aGlzLmNhbnZhcyA9IGNhbnZhcztcbiAgICB0aGlzLmF1ZGlvID0gbmV3IFNhbmN0dW1BdWRpbygpO1xuXG4gICAgdGhpcy5yZW5kZXJlciA9IG5ldyBUSFJFRS5XZWJHTFJlbmRlcmVyKHtcbiAgICAgIGNhbnZhcyxcbiAgICAgIGFudGlhbGlhczogdHJ1ZSxcbiAgICAgIHBvd2VyUHJlZmVyZW5jZTogJ2hpZ2gtcGVyZm9ybWFuY2UnLFxuICAgIH0pO1xuICAgIHRoaXMucmVuZGVyZXIuc2V0UGl4ZWxSYXRpbyhNYXRoLm1pbih3aW5kb3cuZGV2aWNlUGl4ZWxSYXRpbyB8fCAxLCAyKSk7XG4gICAgdGhpcy5yZW5kZXJlci5zZXRTaXplKHdpbmRvdy5pbm5lcldpZHRoLCB3aW5kb3cuaW5uZXJIZWlnaHQsIGZhbHNlKTtcbiAgICB0aGlzLnJlbmRlcmVyLm91dHB1dENvbG9yU3BhY2UgPSBUSFJFRS5TUkdCQ29sb3JTcGFjZTtcbiAgICB0aGlzLnJlbmRlcmVyLnRvbmVNYXBwaW5nID0gVEhSRUUuQUNFU0ZpbG1pY1RvbmVNYXBwaW5nO1xuICAgIHRoaXMucmVuZGVyZXIudG9uZU1hcHBpbmdFeHBvc3VyZSA9IDEuMzU7XG4gICAgdGhpcy5yZW5kZXJlci5zaGFkb3dNYXAuZW5hYmxlZCA9IHRydWU7XG4gICAgdGhpcy5yZW5kZXJlci5zaGFkb3dNYXAudHlwZSA9IFRIUkVFLlBDRlNoYWRvd01hcDtcblxuICAgIHRoaXMuc2NlbmUgPSBuZXcgVEhSRUUuU2NlbmUoKTtcbiAgICB0aGlzLnNjZW5lLmJhY2tncm91bmQgPSBuZXcgVEhSRUUuQ29sb3IoMHgwNjA5MTcpO1xuICAgIHRoaXMuc2NlbmUuZm9nID0gbmV3IFRIUkVFLkZvZ0V4cDIoMHgwNzBhMTgsIDAuMDI0KTtcblxuICAgIHRoaXMuY2FtZXJhID0gbmV3IFRIUkVFLlBlcnNwZWN0aXZlQ2FtZXJhKFxuICAgICAgNDMsXG4gICAgICBNYXRoLm1heCgxLCB3aW5kb3cuaW5uZXJXaWR0aCkgLyBNYXRoLm1heCgxLCB3aW5kb3cuaW5uZXJIZWlnaHQpLFxuICAgICAgMC4xLFxuICAgICAgNTBcbiAgICApO1xuICAgIHRoaXMuY2FtZXJhLnBvc2l0aW9uLnNldCgwLCAyLjM1LCA1LjI1KTtcblxuICAgIHRoaXMuY29udHJvbHMgPSBuZXcgT3JiaXRDb250cm9scyh0aGlzLmNhbWVyYSwgY2FudmFzKTtcbiAgICB0aGlzLmNvbnRyb2xzLnRhcmdldC5jb3B5KHRoaXMuYmFzZVRhcmdldCk7XG4gICAgdGhpcy5jb250cm9scy5lbmFibGVEYW1waW5nID0gdHJ1ZTtcbiAgICB0aGlzLmNvbnRyb2xzLmRhbXBpbmdGYWN0b3IgPSAwLjA2NTtcbiAgICB0aGlzLmNvbnRyb2xzLmVuYWJsZVBhbiA9IGZhbHNlO1xuICAgIC8vIENsYW1wIG9yYml0IHN0cmljdGx5IHRvIHRoZSBmcm9udCAxNjAgZGVncmVlcyAoLTgwIGRlZyB0byArODAgZGVnKVxuICAgIHRoaXMuY29udHJvbHMubWluQXppbXV0aEFuZ2xlID0gKC04MCAqIE1hdGguUEkpIC8gMTgwO1xuICAgIHRoaXMuY29udHJvbHMubWF4QXppbXV0aEFuZ2xlID0gKDgwICogTWF0aC5QSSkgLyAxODA7XG4gICAgdGhpcy5jb250cm9scy5taW5Qb2xhckFuZ2xlID0gMC40MjtcbiAgICB0aGlzLmNvbnRyb2xzLm1heFBvbGFyQW5nbGUgPSAxLjM4O1xuICAgIHRoaXMuY29udHJvbHMubWluRGlzdGFuY2UgPSAzLjE7XG4gICAgdGhpcy5jb250cm9scy5tYXhEaXN0YW5jZSA9IDcuNjtcbiAgICB0aGlzLmNvbnRyb2xzLnVwZGF0ZSgpO1xuXG4gICAgLy8gUG9zdC1wcm9jZXNzaW5nIHBpcGVsaW5lIChSZW5kZXJQYXNzIC0+IFVucmVhbEJsb29tUGFzcyAtPiBPdXRwdXRQYXNzKVxuICAgIHRoaXMuY29tcG9zZXIgPSBuZXcgRWZmZWN0Q29tcG9zZXIodGhpcy5yZW5kZXJlcik7XG4gICAgdGhpcy5jb21wb3Nlci5hZGRQYXNzKG5ldyBSZW5kZXJQYXNzKHRoaXMuc2NlbmUsIHRoaXMuY2FtZXJhKSk7XG4gICAgdGhpcy5ibG9vbVBhc3MgPSBuZXcgVW5yZWFsQmxvb21QYXNzKFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjIod2luZG93LmlubmVyV2lkdGgsIHdpbmRvdy5pbm5lckhlaWdodCksXG4gICAgICAwLjI4LFxuICAgICAgMC4zMixcbiAgICAgIDAuODhcbiAgICApO1xuICAgIHRoaXMuY29tcG9zZXIuYWRkUGFzcyh0aGlzLmJsb29tUGFzcyk7XG4gICAgdGhpcy5jb21wb3Nlci5hZGRQYXNzKG5ldyBPdXRwdXRQYXNzKCkpO1xuXG4gICAgLy8gMS4gUmljaCBhdG1vc3BoZXJpYyAmIHJpbSBsaWdodGluZ1xuICAgIHRoaXMuaGVtaUxpZ2h0ID0gbmV3IFRIUkVFLkhlbWlzcGhlcmVMaWdodCgweDYzODJkYywgMHgzODI1MWMsIDEuMzIpO1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMuaGVtaUxpZ2h0KTtcblxuICAgIHRoaXMubW9vbkxpZ2h0ID0gbmV3IFRIUkVFLkRpcmVjdGlvbmFsTGlnaHQoMHg4ZWM0ZmYsIDIuNSk7XG4gICAgdGhpcy5tb29uTGlnaHQucG9zaXRpb24uc2V0KDAuMzUsIDQuNCwgLTUuMik7XG4gICAgdGhpcy5tb29uTGlnaHQudGFyZ2V0LnBvc2l0aW9uLnNldCgwLCAwLjc1LCAwLjE1KTtcbiAgICB0aGlzLm1vb25MaWdodC5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICB0aGlzLm1vb25MaWdodC5zaGFkb3cubWFwU2l6ZS5zZXQoMTAyNCwgMTAyNCk7XG4gICAgdGhpcy5tb29uTGlnaHQuc2hhZG93LmNhbWVyYS5uZWFyID0gMS4wO1xuICAgIHRoaXMubW9vbkxpZ2h0LnNoYWRvdy5jYW1lcmEuZmFyID0gMTQuMDtcbiAgICB0aGlzLm1vb25MaWdodC5zaGFkb3cuY2FtZXJhLmxlZnQgPSAtNC4yO1xuICAgIHRoaXMubW9vbkxpZ2h0LnNoYWRvdy5jYW1lcmEucmlnaHQgPSA0LjI7XG4gICAgdGhpcy5tb29uTGlnaHQuc2hhZG93LmNhbWVyYS50b3AgPSA0LjI7XG4gICAgdGhpcy5tb29uTGlnaHQuc2hhZG93LmNhbWVyYS5ib3R0b20gPSAtMi4yO1xuICAgIHRoaXMubW9vbkxpZ2h0LnNoYWRvdy5iaWFzID0gLTAuMDAwODtcbiAgICB0aGlzLnNjZW5lLmFkZCh0aGlzLm1vb25MaWdodCk7XG4gICAgdGhpcy5zY2VuZS5hZGQodGhpcy5tb29uTGlnaHQudGFyZ2V0KTtcblxuICAgIC8vIEJsdWUtc2lsdmVyIG1vb25saWdodCByaW0gJiBzdG9uZSBmbG9vciBwb29sIGZyb20gdGhlIGFyY2hlZCBnb3RoaWMgd2luZG93XG4gICAgdGhpcy5tb29uUmltU3BvdCA9IG5ldyBUSFJFRS5TcG90TGlnaHQoMHhhMmQwZmYsIDcuNiwgMTAuNSwgMC42MiwgMC44OCwgMS40KTtcbiAgICB0aGlzLm1vb25SaW1TcG90LnBvc2l0aW9uLnNldCgwLCAzLjA1LCAtMi40Mik7XG4gICAgdGhpcy5tb29uUmltU3BvdC50YXJnZXQucG9zaXRpb24uc2V0KDAsIDAuMDgsIDAuMjUpO1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMubW9vblJpbVNwb3QpO1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMubW9vblJpbVNwb3QudGFyZ2V0KTtcblxuICAgIC8vIEhlYXJ0aCBmaXJlICsgd2FybSBhbWJlciBmaXJlbGlnaHQgYm91bmNlIG9udG8gdGhlIGNhcnZlZCBvYWsgZGVza1xuICAgIHRoaXMuZmlyZUxpZ2h0ID0gbmV3IFRIUkVFLlBvaW50TGlnaHQoMHhmZjdmMmIsIDQuOCwgNy42LCAxLjY1KTtcbiAgICB0aGlzLmZpcmVMaWdodC5wb3NpdGlvbi5zZXQoLTIuMzIsIDAuNTgsIC0xLjI1KTtcbiAgICB0aGlzLnNjZW5lLmFkZCh0aGlzLmZpcmVMaWdodCk7XG5cbiAgICB0aGlzLmZpcmVCb3VuY2VMaWdodCA9IG5ldyBUSFJFRS5TcG90TGlnaHQoMHhmZjliM2UsIDkuNSwgNi44LCAwLjg2LCAwLjkyLCAxLjQ1KTtcbiAgICB0aGlzLmZpcmVCb3VuY2VMaWdodC5wb3NpdGlvbi5zZXQoLTIuMTIsIDAuODgsIC0xLjA0KTtcbiAgICB0aGlzLmZpcmVCb3VuY2VMaWdodC50YXJnZXQucG9zaXRpb24uc2V0KDAuMDgsIDAuNzgsIDAuMTYpO1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMuZmlyZUJvdW5jZUxpZ2h0KTtcbiAgICB0aGlzLnNjZW5lLmFkZCh0aGlzLmZpcmVCb3VuY2VMaWdodC50YXJnZXQpO1xuXG4gICAgdGhpcy5zY2VuZS5hZGQodGhpcy5hc3Ryb2xhYmVMaWdodCk7XG4gICAgdGhpcy5zY2VuZS5hZGQodGhpcy5hc3Ryb2xhYmVWaW9sZXRMaWdodCk7XG5cbiAgICAvLyBDdXN0b20gc2hhZGVyIG1hdGVyaWFsc1xuICAgIHRoaXMucmFpbk1hdCA9IGNyZWF0ZVJhaW5XaW5kb3dNYXRlcmlhbCgpO1xuICAgIHRoaXMuZmlyZUZsYW1lTWF0ID0gY3JlYXRlRmlyZUZsYW1lTWF0ZXJpYWwoKTtcbiAgICB0aGlzLmR1c3RNYXQgPSBjcmVhdGVEdXN0TW90ZU1hdGVyaWFsKCk7XG4gICAgdGhpcy5kdXN0TWF0LnVuaWZvcm1zLnVQaXhlbFJhdGlvLnZhbHVlID0gTWF0aC5taW4od2luZG93LmRldmljZVBpeGVsUmF0aW8gfHwgMSwgMik7XG5cbiAgICAvLyBCdXJzdCAmIHRyYWlsIHBhcnRpY2xlIGJ1ZmZlclxuICAgIHRoaXMuYnVyc3RQb3NpdGlvbnMgPSBuZXcgRmxvYXQzMkFycmF5KHRoaXMubWF4QnVyc3RQYXJ0aWNsZXMgKiAzKTtcbiAgICB0aGlzLmJ1cnN0Q29sb3JzID0gbmV3IEZsb2F0MzJBcnJheSh0aGlzLm1heEJ1cnN0UGFydGljbGVzICogMyk7XG4gICAgdGhpcy5idXJzdFNpemVzID0gbmV3IEZsb2F0MzJBcnJheSh0aGlzLm1heEJ1cnN0UGFydGljbGVzKTtcbiAgICB0aGlzLmJ1cnN0R2VvID0gbmV3IFRIUkVFLkJ1ZmZlckdlb21ldHJ5KCk7XG4gICAgdGhpcy5idXJzdEdlby5zZXRBdHRyaWJ1dGUoJ3Bvc2l0aW9uJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZSh0aGlzLmJ1cnN0UG9zaXRpb25zLCAzKSk7XG4gICAgdGhpcy5idXJzdEdlby5zZXRBdHRyaWJ1dGUoJ2FDb2xvcicsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUodGhpcy5idXJzdENvbG9ycywgMykpO1xuICAgIHRoaXMuYnVyc3RHZW8uc2V0QXR0cmlidXRlKCdhU2l6ZScsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUodGhpcy5idXJzdFNpemVzLCAxKSk7XG4gICAgY29uc3QgYnVyc3RNYXQgPSBuZXcgVEhSRUUuU2hhZGVyTWF0ZXJpYWwoe1xuICAgICAgdW5pZm9ybXM6IHtcbiAgICAgICAgdVBpeGVsUmF0aW86IHsgdmFsdWU6IE1hdGgubWluKHdpbmRvdy5kZXZpY2VQaXhlbFJhdGlvIHx8IDEsIDIpIH0sXG4gICAgICB9LFxuICAgICAgdmVydGV4U2hhZGVyOiAvKiBnbHNsICovIGBcbiAgICAgICAgYXR0cmlidXRlIHZlYzMgYUNvbG9yO1xuICAgICAgICBhdHRyaWJ1dGUgZmxvYXQgYVNpemU7XG4gICAgICAgIHVuaWZvcm0gZmxvYXQgdVBpeGVsUmF0aW87XG4gICAgICAgIHZhcnlpbmcgdmVjMyB2Q29sb3I7XG4gICAgICAgIHZhcnlpbmcgZmxvYXQgdkFscGhhO1xuICAgICAgICB2b2lkIG1haW4oKSB7XG4gICAgICAgICAgdkNvbG9yID0gYUNvbG9yO1xuICAgICAgICAgIHZBbHBoYSA9IHN0ZXAoMC4wMDEsIGFTaXplKTtcbiAgICAgICAgICB2ZWM0IG12UG9zID0gbW9kZWxWaWV3TWF0cml4ICogdmVjNChwb3NpdGlvbiwgMS4wKTtcbiAgICAgICAgICBnbF9Qb3NpdGlvbiA9IHByb2plY3Rpb25NYXRyaXggKiBtdlBvcztcbiAgICAgICAgICBnbF9Qb2ludFNpemUgPSBtYXgoMS4wLCBhU2l6ZSAqIHVQaXhlbFJhdGlvICogKDE5MC4wIC8gbWF4KDEuMCwgLW12UG9zLnopKSk7XG4gICAgICAgIH1cbiAgICAgIGAsXG4gICAgICBmcmFnbWVudFNoYWRlcjogLyogZ2xzbCAqLyBgXG4gICAgICAgIHZhcnlpbmcgdmVjMyB2Q29sb3I7XG4gICAgICAgIHZhcnlpbmcgZmxvYXQgdkFscGhhO1xuICAgICAgICB2b2lkIG1haW4oKSB7XG4gICAgICAgICAgaWYgKHZBbHBoYSA8IDAuNSkgZGlzY2FyZDtcbiAgICAgICAgICBmbG9hdCBkID0gbGVuZ3RoKGdsX1BvaW50Q29vcmQgLSB2ZWMyKDAuNSkpO1xuICAgICAgICAgIGlmIChkID4gMC41KSBkaXNjYXJkO1xuICAgICAgICAgIGZsb2F0IGcgPSBwb3coMS4wIC0gZCAqIDIuMCwgMS42KTtcbiAgICAgICAgICBnbF9GcmFnQ29sb3IgPSB2ZWM0KHZDb2xvciAqIDIuMiwgZyk7XG4gICAgICAgIH1cbiAgICAgIGAsXG4gICAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICAgIGRlcHRoV3JpdGU6IGZhbHNlLFxuICAgICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gICAgfSk7XG4gICAgdGhpcy5idXJzdFBvaW50cyA9IG5ldyBUSFJFRS5Qb2ludHModGhpcy5idXJzdEdlbywgYnVyc3RNYXQpO1xuICAgIHRoaXMuYnVyc3RQb2ludHMuZnJ1c3R1bUN1bGxlZCA9IGZhbHNlO1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMuYnVyc3RQb2ludHMpO1xuXG4gICAgLy8gQXR0YWNoIGxpc3RlbmVyc1xuICAgIHdpbmRvdy5hZGRFdmVudExpc3RlbmVyKCdyZXNpemUnLCB0aGlzLm9uUmVzaXplQm91bmQpO1xuICAgIGNhbnZhcy5hZGRFdmVudExpc3RlbmVyKCdwb2ludGVyZG93bicsIHRoaXMub25Qb2ludGVyRG93bkJvdW5kKTtcbiAgICBjYW52YXMuYWRkRXZlbnRMaXN0ZW5lcigncG9pbnRlcm1vdmUnLCB0aGlzLm9uUG9pbnRlck1vdmVCb3VuZCk7XG4gICAgd2luZG93LmFkZEV2ZW50TGlzdGVuZXIoJ3BvaW50ZXJ1cCcsIHRoaXMub25Qb2ludGVyVXBCb3VuZCk7XG4gICAgd2luZG93LmFkZEV2ZW50TGlzdGVuZXIoJ21lc3NhZ2UnLCB0aGlzLm9uTWVzc2FnZUJvdW5kKTtcbiAgICBjYW52YXMuYWRkRXZlbnRMaXN0ZW5lcignd2ViZ2xjb250ZXh0bG9zdCcsIHRoaXMub25Db250ZXh0TG9zdEJvdW5kKTtcbiAgfVxuXG4gIHB1YmxpYyBhc3luYyBpbml0KCk6IFByb21pc2U8dm9pZD4ge1xuICAgIGNvbnN0IHRleExvYWRlciA9IG5ldyBUSFJFRS5UZXh0dXJlTG9hZGVyKCk7XG4gICAgY29uc3QgZ2x0ZkxvYWRlciA9IG5ldyBHTFRGTG9hZGVyKCk7XG5cbiAgICBjb25zdCBsb2FkVGV4U2V0ID0gKHByZWZpeDogc3RyaW5nLCByZXBYOiBudW1iZXIsIHJlcFk6IG51bWJlcik6IFRleHR1cmVTZXQgPT4ge1xuICAgICAgY29uc3QgY2ZnID0gKHVybDogc3RyaW5nLCBpc0NvbG9yOiBib29sZWFuKTogVEhSRUUuVGV4dHVyZSA9PiB7XG4gICAgICAgIGNvbnN0IHQgPSB0ZXhMb2FkZXIubG9hZCh1cmwpO1xuICAgICAgICB0LndyYXBTID0gVEhSRUUuUmVwZWF0V3JhcHBpbmc7XG4gICAgICAgIHQud3JhcFQgPSBUSFJFRS5SZXBlYXRXcmFwcGluZztcbiAgICAgICAgdC5yZXBlYXQuc2V0KHJlcFgsIHJlcFkpO1xuICAgICAgICBpZiAoaXNDb2xvcikge1xuICAgICAgICAgIHQuY29sb3JTcGFjZSA9IFRIUkVFLlNSR0JDb2xvclNwYWNlO1xuICAgICAgICB9XG4gICAgICAgIHJldHVybiB0O1xuICAgICAgfTtcbiAgICAgIHJldHVybiB7XG4gICAgICAgIG1hcDogY2ZnKGBhc3NldHMvdGV4dHVyZXMvJHtwcmVmaXh9LnBuZ2AsIHRydWUpLFxuICAgICAgICBub3JtYWxNYXA6IGNmZyhgYXNzZXRzL3RleHR1cmVzLyR7cHJlZml4fV9ub3JtYWwucG5nYCwgZmFsc2UpLFxuICAgICAgICByb3VnaG5lc3NNYXA6IGNmZyhgYXNzZXRzL3RleHR1cmVzLyR7cHJlZml4fV9yb3VnaG5lc3MucG5nYCwgZmFsc2UpLFxuICAgICAgfTtcbiAgICB9O1xuXG4gICAgY29uc3Qgd2FsbFRleCA9IGxvYWRUZXhTZXQoJ3N0b25lX3dhbGwnLCAyLjQsIDIuMCk7XG4gICAgY29uc3QgZmxvb3JUZXggPSBsb2FkVGV4U2V0KCdzdG9uZV9mbG9vcicsIDQuMCwgMy4yKTtcbiAgICBjb25zdCBvYWtUZXggPSBsb2FkVGV4U2V0KCdkYXJrX29haycsIDEuNiwgMS42KTtcbiAgICBjb25zdCBydWdUZXggPSB0ZXhMb2FkZXIubG9hZCgnYXNzZXRzL3RleHR1cmVzL2FyY2FuZV9ydWcucG5nJyk7XG4gICAgcnVnVGV4LmNvbG9yU3BhY2UgPSBUSFJFRS5TUkdCQ29sb3JTcGFjZTtcblxuICAgIC8vIEJ1aWxkIHJvb20gc2hlbGwsIHdpbmRvdywgdm9sdW1ldHJpYyBtb29ubGlnaHQgYmVhbXMsIGhlYXJ0aCBmaXJlLCBkdXN0IG1vdGVzXG4gICAgdGhpcy5idWlsZEFyY2hpdGVjdHVyZSh3YWxsVGV4LCBmbG9vclRleCwgcnVnVGV4KTtcbiAgICB0aGlzLmJ1aWxkUmFpbldpbmRvd0FuZFNoYWZ0cygpO1xuICAgIHRoaXMuYnVpbGRIZWFydGhGaXJlQW5kRW1iZXJzKCk7XG4gICAgdGhpcy5idWlsZER1c3RNb3RlcygpO1xuXG4gICAgLy8gTG9hZCBhbGwgQmxlbmRlciAuZ2xiIGhlcm8gYXNzZXRzIGluIHBhcmFsbGVsXG4gICAgY29uc3QgW1xuICAgICAgZGVza0dsdGYsXG4gICAgICBhc3Ryb2xhYmVHbHRmLFxuICAgICAgY2FuZGxlc3RpY2tHbHRmLFxuICAgICAgcGVkZXN0YWxHbHRmLFxuICAgICAgaG91cmdsYXNzR2x0ZixcbiAgICAgIHJhdmVuR2x0ZixcbiAgICAgIGxhbnRlcm5HbHRmLFxuICAgICAgY3J5c3RhbEdsdGYsXG4gICAgICBmaXJlcGxhY2VHbHRmLFxuICAgICAgd2luZG93R2x0ZixcbiAgICAgIGJvb2tzaGVsZkdsdGYsXG4gICAgICBjaGFpckdsdGYsXG4gICAgXSA9IGF3YWl0IFByb21pc2UuYWxsKFtcbiAgICAgIGdsdGZMb2FkZXIubG9hZEFzeW5jKCdhc3NldHMvbW9kZWxzL2Rlc2suZ2xiJyksXG4gICAgICBnbHRmTG9hZGVyLmxvYWRBc3luYygnYXNzZXRzL21vZGVscy9hc3Ryb2xhYmUuZ2xiJyksXG4gICAgICBnbHRmTG9hZGVyLmxvYWRBc3luYygnYXNzZXRzL21vZGVscy9jYW5kbGVzdGljay5nbGInKSxcbiAgICAgIGdsdGZMb2FkZXIubG9hZEFzeW5jKCdhc3NldHMvbW9kZWxzL3BlZGVzdGFsLmdsYicpLFxuICAgICAgZ2x0ZkxvYWRlci5sb2FkQXN5bmMoJ2Fzc2V0cy9tb2RlbHMvcmVsaWNfaG91cmdsYXNzLmdsYicpLFxuICAgICAgZ2x0ZkxvYWRlci5sb2FkQXN5bmMoJ2Fzc2V0cy9tb2RlbHMvcmVsaWNfcmF2ZW5fc2t1bGwuZ2xiJyksXG4gICAgICBnbHRmTG9hZGVyLmxvYWRBc3luYygnYXNzZXRzL21vZGVscy9yZWxpY19sYW50ZXJuLmdsYicpLFxuICAgICAgZ2x0ZkxvYWRlci5sb2FkQXN5bmMoJ2Fzc2V0cy9tb2RlbHMvcmVsaWNfY3J5c3RhbC5nbGInKSxcbiAgICAgIGdsdGZMb2FkZXIubG9hZEFzeW5jKCdhc3NldHMvbW9kZWxzL2ZpcmVwbGFjZS5nbGInKSxcbiAgICAgIGdsdGZMb2FkZXIubG9hZEFzeW5jKCdhc3NldHMvbW9kZWxzL2dvdGhpY193aW5kb3cuZ2xiJyksXG4gICAgICBnbHRmTG9hZGVyLmxvYWRBc3luYygnYXNzZXRzL21vZGVscy9ib29rc2hlbGYuZ2xiJyksXG4gICAgICBnbHRmTG9hZGVyLmxvYWRBc3luYygnYXNzZXRzL21vZGVscy9jaGFpci5nbGInKSxcbiAgICBdKTtcblxuICAgIHRoaXMuYXBwbHlNYXRlcmlhbFRleHR1cmVzKGRlc2tHbHRmLnNjZW5lLCBvYWtUZXgsIHdhbGxUZXgpO1xuICAgIHRoaXMuYXBwbHlNYXRlcmlhbFRleHR1cmVzKGJvb2tzaGVsZkdsdGYuc2NlbmUsIG9ha1RleCwgd2FsbFRleCk7XG4gICAgdGhpcy5hcHBseU1hdGVyaWFsVGV4dHVyZXMoY2hhaXJHbHRmLnNjZW5lLCBvYWtUZXgsIHdhbGxUZXgpO1xuICAgIHRoaXMuYXBwbHlNYXRlcmlhbFRleHR1cmVzKGZpcmVwbGFjZUdsdGYuc2NlbmUsIG9ha1RleCwgd2FsbFRleCk7XG4gICAgdGhpcy5hcHBseU1hdGVyaWFsVGV4dHVyZXMod2luZG93R2x0Zi5zY2VuZSwgb2FrVGV4LCB3YWxsVGV4KTtcbiAgICB0aGlzLmFwcGx5TWF0ZXJpYWxUZXh0dXJlcyhwZWRlc3RhbEdsdGYuc2NlbmUsIG9ha1RleCwgd2FsbFRleCk7XG5cbiAgICB0aGlzLnNldHVwRnVybml0dXJlKGRlc2tHbHRmLnNjZW5lLCBmaXJlcGxhY2VHbHRmLnNjZW5lLCB3aW5kb3dHbHRmLnNjZW5lLCBib29rc2hlbGZHbHRmLnNjZW5lLCBjaGFpckdsdGYuc2NlbmUpO1xuICAgIHRoaXMuc2V0dXBBc3Ryb2xhYmUoYXN0cm9sYWJlR2x0Zi5zY2VuZSk7XG4gICAgdGhpcy5zZXR1cENhbmRsZXN0aWNrcyhjYW5kbGVzdGlja0dsdGYuc2NlbmUpO1xuICAgIHRoaXMuc2V0dXBSZWxpY3MocGVkZXN0YWxHbHRmLnNjZW5lLCBbXG4gICAgICB7IHByb3A6ICdyZWxpY19ob3VyZ2xhc3MnLCBzY2VuZTogaG91cmdsYXNzR2x0Zi5zY2VuZSwgcG9zOiBuZXcgVEhSRUUuVmVjdG9yMygtMi4wNiwgMCwgMC41NikgfSxcbiAgICAgIHsgcHJvcDogJ3JlbGljX3JhdmVuX3NrdWxsJywgc2NlbmU6IHJhdmVuR2x0Zi5zY2VuZSwgcG9zOiBuZXcgVEhSRUUuVmVjdG9yMygtMS42MCwgMCwgLTAuNzgpIH0sXG4gICAgICB7IHByb3A6ICdyZWxpY19zcGVjdHJhbF9sYW50ZXJuJywgc2NlbmU6IGxhbnRlcm5HbHRmLnNjZW5lLCBwb3M6IG5ldyBUSFJFRS5WZWN0b3IzKDEuNjAsIDAsIC0wLjc4KSB9LFxuICAgICAgeyBwcm9wOiAncmVsaWNfcGhpbG9zb3BoZXJfY3J5c3RhbCcsIHNjZW5lOiBjcnlzdGFsR2x0Zi5zY2VuZSwgcG9zOiBuZXcgVEhSRUUuVmVjdG9yMygyLjA2LCAwLCAwLjU2KSB9LFxuICAgIF0pO1xuXG4gICAgLy8gRGVmYXVsdCBzdGFydHVwIHN0YXRlOiAzIGxpdCBjYW5kbGVzICsgMiBvcmJpdGluZyBEaXN0cmFjdGlvbiBXcmFpdGhzXG4gICAgdGhpcy5pZ25pdGVTdGFydHVwQ2FuZGxlcygzKTtcbiAgICB0aGlzLnNwYXduV3JhaXRoKDAuMzUpO1xuICAgIHRoaXMuc3Bhd25XcmFpdGgoMy40OSk7XG5cbiAgICB0aGlzLmhhbmRsZVJlc2l6ZSgpO1xuICAgIHRoaXMuc3RhcnRMb29wKCk7XG4gIH1cblxuICBwcml2YXRlIGFwcGx5TWF0ZXJpYWxUZXh0dXJlcyhyb290OiBUSFJFRS5PYmplY3QzRCwgb2FrVGV4OiBUZXh0dXJlU2V0LCBzdG9uZVRleDogVGV4dHVyZVNldCk6IHZvaWQge1xuICAgIHJvb3QudHJhdmVyc2UoKG9iaikgPT4ge1xuICAgICAgaWYgKCEob2JqIGluc3RhbmNlb2YgVEhSRUUuTWVzaCkpIHJldHVybjtcbiAgICAgIG9iai5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICAgIG9iai5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICAgIGlmIChvYmouZ2VvbWV0cnkgJiYgIW9iai5nZW9tZXRyeS5ib3VuZHNUcmVlKSB7XG4gICAgICAgIG9iai5nZW9tZXRyeS5jb21wdXRlQm91bmRzVHJlZSgpO1xuICAgICAgfVxuICAgICAgY29uc3QgbWF0ID0gb2JqLm1hdGVyaWFsO1xuICAgICAgaWYgKCEobWF0IGluc3RhbmNlb2YgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwpKSByZXR1cm47XG4gICAgICBjb25zdCBuID0gbWF0Lm5hbWUudG9Mb3dlckNhc2UoKTtcbiAgICAgIGlmIChuLmluY2x1ZGVzKCdvYWsnKSB8fCBuLmluY2x1ZGVzKCd3b29kJykpIHtcbiAgICAgICAgbWF0Lm1hcCA9IG9ha1RleC5tYXA7XG4gICAgICAgIG1hdC5ub3JtYWxNYXAgPSBvYWtUZXgubm9ybWFsTWFwO1xuICAgICAgICBtYXQucm91Z2huZXNzTWFwID0gb2FrVGV4LnJvdWdobmVzc01hcDtcbiAgICAgICAgbWF0LmNvbG9yLnNldEhleCgweGZmZmZmZik7XG4gICAgICAgIG1hdC5yb3VnaG5lc3MgPSAwLjY4O1xuICAgICAgICBtYXQubmVlZHNVcGRhdGUgPSB0cnVlO1xuICAgICAgfSBlbHNlIGlmIChuLmluY2x1ZGVzKCdzdG9uZScpKSB7XG4gICAgICAgIG1hdC5tYXAgPSBzdG9uZVRleC5tYXA7XG4gICAgICAgIG1hdC5ub3JtYWxNYXAgPSBzdG9uZVRleC5ub3JtYWxNYXA7XG4gICAgICAgIG1hdC5yb3VnaG5lc3NNYXAgPSBzdG9uZVRleC5yb3VnaG5lc3NNYXA7XG4gICAgICAgIG1hdC5jb2xvci5zZXRIZXgoMHhkOGRkZTgpO1xuICAgICAgICBtYXQucm91Z2huZXNzID0gMC44NjtcbiAgICAgICAgbWF0Lm5lZWRzVXBkYXRlID0gdHJ1ZTtcbiAgICAgIH1cbiAgICB9KTtcbiAgfVxuXG4gIHByaXZhdGUgYnVpbGRBcmNoaXRlY3R1cmUod2FsbFRleDogVGV4dHVyZVNldCwgZmxvb3JUZXg6IFRleHR1cmVTZXQsIHJ1Z1RleDogVEhSRUUuVGV4dHVyZSk6IHZvaWQge1xuICAgIGNvbnN0IHN0b25lV2FsbE1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXA6IHdhbGxUZXgubWFwLFxuICAgICAgbm9ybWFsTWFwOiB3YWxsVGV4Lm5vcm1hbE1hcCxcbiAgICAgIHJvdWdobmVzc01hcDogd2FsbFRleC5yb3VnaG5lc3NNYXAsXG4gICAgICBjb2xvcjogMHhjOGNmZTAsXG4gICAgICByb3VnaG5lc3M6IDAuODgsXG4gICAgICBtZXRhbG5lc3M6IDAuMDUsXG4gICAgfSk7XG5cbiAgICBjb25zdCBmbG9vck1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXA6IGZsb29yVGV4Lm1hcCxcbiAgICAgIG5vcm1hbE1hcDogZmxvb3JUZXgubm9ybWFsTWFwLFxuICAgICAgcm91Z2huZXNzTWFwOiBmbG9vclRleC5yb3VnaG5lc3NNYXAsXG4gICAgICBjb2xvcjogMHhjMmNhZGMsXG4gICAgICByb3VnaG5lc3M6IDAuNzgsXG4gICAgICBtZXRhbG5lc3M6IDAuMDgsXG4gICAgfSk7XG5cbiAgICBjb25zdCB0cmltTWF0ID0gbmV3IFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsKHtcbiAgICAgIGNvbG9yOiAweDE2MTkyNixcbiAgICAgIHJvdWdobmVzczogMC44NSxcbiAgICAgIG1ldGFsbmVzczogMC4xNSxcbiAgICB9KTtcblxuICAgIC8vIE1haW4gZGlvcmFtYSBmbG9vciBzbGFiIChvY3RhZ29uYWwvY2hhbWZlcmVkIGZvb3RwcmludCBrZWVwaW5nIGZyb250IG9wZW4pXG4gICAgY29uc3QgZmxvb3JTaGFwZSA9IG5ldyBUSFJFRS5TaGFwZSgpO1xuICAgIGZsb29yU2hhcGUubW92ZVRvKC0zLjY1LCAtMC40NSk7XG4gICAgZmxvb3JTaGFwZS5saW5lVG8oLTIuNzgsIC0yLjcyKTtcbiAgICBmbG9vclNoYXBlLmxpbmVUbygyLjc4LCAtMi43Mik7XG4gICAgZmxvb3JTaGFwZS5saW5lVG8oMy42NSwgLTAuNDUpO1xuICAgIGZsb29yU2hhcGUubGluZVRvKDMuMzUsIDEuODUpO1xuICAgIGZsb29yU2hhcGUubGluZVRvKC0zLjM1LCAxLjg1KTtcbiAgICBmbG9vclNoYXBlLmNsb3NlUGF0aCgpO1xuXG4gICAgY29uc3QgZmxvb3JHZW8gPSBuZXcgVEhSRUUuRXh0cnVkZUdlb21ldHJ5KGZsb29yU2hhcGUsIHtcbiAgICAgIGRlcHRoOiAwLjI0LFxuICAgICAgYmV2ZWxFbmFibGVkOiB0cnVlLFxuICAgICAgYmV2ZWxUaGlja25lc3M6IDAuMDMsXG4gICAgICBiZXZlbFNpemU6IDAuMDMsXG4gICAgICBiZXZlbFNlZ21lbnRzOiAyLFxuICAgIH0pO1xuICAgIGZsb29yR2VvLnJvdGF0ZVgoTWF0aC5QSSAvIDIpO1xuICAgIGNvbnN0IHBvcyA9IGZsb29yR2VvLmF0dHJpYnV0ZXMucG9zaXRpb247XG4gICAgY29uc3QgdXZzID0gbmV3IEZsb2F0MzJBcnJheShwb3MuY291bnQgKiAyKTtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IHBvcy5jb3VudDsgaSsrKSB7XG4gICAgICB1dnNbaSAqIDJdID0gKHBvcy5nZXRYKGkpICsgNC4wKSAvIDguMDtcbiAgICAgIHV2c1tpICogMiArIDFdID0gKHBvcy5nZXRaKGkpICsgMy4wKSAvIDUuNTtcbiAgICB9XG4gICAgZmxvb3JHZW8uc2V0QXR0cmlidXRlKCd1dicsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUodXZzLCAyKSk7XG4gICAgZmxvb3JHZW8uY29tcHV0ZUJvdW5kc1RyZWUoKTtcblxuICAgIGNvbnN0IGZsb29yTWVzaCA9IG5ldyBUSFJFRS5NZXNoKGZsb29yR2VvLCBbZmxvb3JNYXQsIHRyaW1NYXRdKTtcbiAgICBmbG9vck1lc2gucG9zaXRpb24ueSA9IDA7XG4gICAgZmxvb3JNZXNoLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuc2NlbmUuYWRkKGZsb29yTWVzaCk7XG5cbiAgICAvLyBPcm5hdGUgQXJjYW5lIFJ1ZyB1bmRlciB0aGUgZGVza1xuICAgIGNvbnN0IHJ1Z0dlbyA9IG5ldyBUSFJFRS5QbGFuZUdlb21ldHJ5KDMuNCwgMi41NSk7XG4gICAgcnVnR2VvLnJvdGF0ZVgoLU1hdGguUEkgLyAyKTtcbiAgICBjb25zdCBydWdNYXQgPSBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoe1xuICAgICAgbWFwOiBydWdUZXgsXG4gICAgICByb3VnaG5lc3M6IDAuOTAsXG4gICAgICBtZXRhbG5lc3M6IDAuMDIsXG4gICAgfSk7XG4gICAgY29uc3QgcnVnID0gbmV3IFRIUkVFLk1lc2gocnVnR2VvLCBydWdNYXQpO1xuICAgIHJ1Zy5wb3NpdGlvbi5zZXQoMCwgMC4wMDgsIDAuMTIpO1xuICAgIHJ1Zy5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICB0aGlzLnNjZW5lLmFkZChydWcpO1xuXG4gICAgLy8gQmFjayB3YWxsIHdpdGggZ290aGljIHdpbmRvdyBjdXRvdXRcbiAgICBjb25zdCB3YWxsSCA9IDMuNjU7XG4gICAgY29uc3QgbWFrZVdhbGxQYW5lbCA9ICh3OiBudW1iZXIsIGg6IG51bWJlciwgZDogbnVtYmVyLCB4OiBudW1iZXIsIHk6IG51bWJlciwgejogbnVtYmVyLCByeSA9IDApID0+IHtcbiAgICAgIGNvbnN0IGdlbyA9IG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSh3LCBoLCBkKTtcbiAgICAgIGdlby5jb21wdXRlQm91bmRzVHJlZSgpO1xuICAgICAgY29uc3QgbWVzaCA9IG5ldyBUSFJFRS5NZXNoKGdlbywgc3RvbmVXYWxsTWF0KTtcbiAgICAgIG1lc2gucG9zaXRpb24uc2V0KHgsIHksIHopO1xuICAgICAgbWVzaC5yb3RhdGlvbi55ID0gcnk7XG4gICAgICBtZXNoLmNhc3RTaGFkb3cgPSB0cnVlO1xuICAgICAgbWVzaC5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICAgIHRoaXMuc2NlbmUuYWRkKG1lc2gpO1xuICAgICAgcmV0dXJuIG1lc2g7XG4gICAgfTtcblxuICAgIG1ha2VXYWxsUGFuZWwoMS43OCwgd2FsbEgsIDAuMjgsIC0xLjk0LCB3YWxsSCAvIDIsIC0yLjY4KTtcbiAgICBtYWtlV2FsbFBhbmVsKDEuNzgsIHdhbGxILCAwLjI4LCAxLjk0LCB3YWxsSCAvIDIsIC0yLjY4KTtcbiAgICBtYWtlV2FsbFBhbmVsKDIuMTQsIDAuMzgsIDAuMjgsIDAsIDAuMTksIC0yLjY4KTtcbiAgICBtYWtlV2FsbFBhbmVsKDUuNzIsIDAuMzYsIDAuMzQsIDAsIDMuNzAsIC0yLjY2KTtcbiAgICBtYWtlV2FsbFBhbmVsKDAuODQsIDAuODIsIDAuMjgsIC0xLjI0LCAzLjMwLCAtMi42OCwgMC4wKTtcbiAgICBtYWtlV2FsbFBhbmVsKDAuODQsIDAuODIsIDAuMjgsIDEuMjQsIDMuMzAsIC0yLjY4LCAwLjApO1xuXG4gICAgbWFrZVdhbGxQYW5lbCgyLjQyLCB3YWxsSCwgMC4yNiwgLTMuMTUsIHdhbGxIIC8gMiwgLTEuNTUsIDEuMjIpO1xuICAgIG1ha2VXYWxsUGFuZWwoMi40Miwgd2FsbEgsIDAuMjYsIDMuMTUsIHdhbGxIIC8gMiwgLTEuNTUsIC0xLjIyKTtcblxuICAgIGZvciAoY29uc3QgcHggb2YgWy0yLjc2LCAyLjc2XSkge1xuICAgICAgbWFrZVdhbGxQYW5lbCgwLjI4LCB3YWxsSCArIDAuMTYsIDAuMjgsIHB4LCAod2FsbEggKyAwLjE2KSAvIDIsIC0yLjYwKTtcbiAgICB9XG4gIH1cblxuICBwcml2YXRlIGJ1aWxkUmFpbldpbmRvd0FuZFNoYWZ0cygpOiB2b2lkIHtcbiAgICBjb25zdCBnbGFzc1NoYXBlID0gbmV3IFRIUkVFLlNoYXBlKCk7XG4gICAgZ2xhc3NTaGFwZS5tb3ZlVG8oLTAuOTIsIDAuMTQpO1xuICAgIGdsYXNzU2hhcGUubGluZVRvKDAuOTIsIDAuMTQpO1xuICAgIGdsYXNzU2hhcGUubGluZVRvKDAuOTIsIDIuMTgpO1xuICAgIGdsYXNzU2hhcGUucXVhZHJhdGljQ3VydmVUbygwLjcyLCAyLjg2LCAwLCAzLjI2KTtcbiAgICBnbGFzc1NoYXBlLnF1YWRyYXRpY0N1cnZlVG8oLTAuNzIsIDIuODYsIC0wLjkyLCAyLjE4KTtcbiAgICBnbGFzc1NoYXBlLmNsb3NlUGF0aCgpO1xuXG4gICAgY29uc3QgZ2xhc3NHZW8gPSBuZXcgVEhSRUUuU2hhcGVHZW9tZXRyeShnbGFzc1NoYXBlLCAyNCk7XG4gICAgY29uc3QgcG9zID0gZ2xhc3NHZW8uYXR0cmlidXRlcy5wb3NpdGlvbjtcbiAgICBjb25zdCB1dnMgPSBuZXcgRmxvYXQzMkFycmF5KHBvcy5jb3VudCAqIDIpO1xuICAgIGZvciAobGV0IGkgPSAwOyBpIDwgcG9zLmNvdW50OyBpKyspIHtcbiAgICAgIHV2c1tpICogMl0gPSAocG9zLmdldFgoaSkgKyAwLjk1KSAvIDEuOTA7XG4gICAgICB1dnNbaSAqIDIgKyAxXSA9IChwb3MuZ2V0WShpKSAtIDAuMTQpIC8gMy4xNTtcbiAgICB9XG4gICAgZ2xhc3NHZW8uc2V0QXR0cmlidXRlKCd1dicsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUodXZzLCAyKSk7XG5cbiAgICBjb25zdCBnbGFzc01lc2ggPSBuZXcgVEhSRUUuTWVzaChnbGFzc0dlbywgdGhpcy5yYWluTWF0KTtcbiAgICBnbGFzc01lc2gucG9zaXRpb24uc2V0KDAsIDAuMzYsIC0yLjY2KTtcbiAgICB0aGlzLnNjZW5lLmFkZChnbGFzc01lc2gpO1xuXG4gICAgLy8gVm9sdW1ldHJpYyB0cmFuc2x1Y2VudCBibHVlLXNpbHZlciBtb29ubGlnaHQgY29uZXMgc2xhbnRpbmcgZnJvbSB0aGUgYXJjaGVkIHJhaW4gd2luZG93IG9udG8gdGhlIHN0b25lIGZsb29yXG4gICAgY29uc3QgYWRkVm9sdW1ldHJpY0NvbmUgPSAoXG4gICAgICB0b3BSOiBudW1iZXIsXG4gICAgICBib3RSOiBudW1iZXIsXG4gICAgICBsZW46IG51bWJlcixcbiAgICAgIG9yaWdpbjogVEhSRUUuVmVjdG9yMyxcbiAgICAgIHRhcmdldDogVEhSRUUuVmVjdG9yMyxcbiAgICAgIG9wYWNpdHk6IG51bWJlclxuICAgICkgPT4ge1xuICAgICAgY29uc3QgZ2VvID0gbmV3IFRIUkVFLkN5bGluZGVyR2VvbWV0cnkodG9wUiwgYm90UiwgbGVuLCAyOCwgMSwgdHJ1ZSk7XG4gICAgICBjb25zdCBtYXQgPSBjcmVhdGVNb29uU2hhZnRNYXRlcmlhbCh0cnVlKTtcbiAgICAgIG1hdC51bmlmb3Jtcy51T3BhY2l0eS52YWx1ZSA9IG9wYWNpdHk7XG4gICAgICBjb25zdCBtZXNoID0gbmV3IFRIUkVFLk1lc2goZ2VvLCBtYXQpO1xuICAgICAgY29uc3QgbWlkID0gb3JpZ2luLmNsb25lKCkuYWRkKHRhcmdldCkubXVsdGlwbHlTY2FsYXIoMC41KTtcbiAgICAgIG1lc2gucG9zaXRpb24uY29weShtaWQpO1xuICAgICAgY29uc3QgZGlyID0gdGFyZ2V0LmNsb25lKCkuc3ViKG9yaWdpbikubm9ybWFsaXplKCk7XG4gICAgICBtZXNoLnF1YXRlcm5pb24uc2V0RnJvbVVuaXRWZWN0b3JzKG5ldyBUSFJFRS5WZWN0b3IzKDAsIC0xLCAwKSwgZGlyKTtcbiAgICAgIHRoaXMubW9vblNoYWZ0TWF0cy5wdXNoKG1hdCk7XG4gICAgICB0aGlzLnNjZW5lLmFkZChtZXNoKTtcbiAgICB9O1xuXG4gICAgLy8gTWFpbiBjZW50cmFsIHNpbHZlci1ibHVlIGJlYW0gZnJvbSB1cHBlciBhcmNoIHRvIGZsb29yIGluIGZyb250L2Fyb3VuZCBkZXNrXG4gICAgYWRkVm9sdW1ldHJpY0NvbmUoMC4zNiwgMS4xNSwgNC40NSwgbmV3IFRIUkVFLlZlY3RvcjMoMC4wLCAyLjg1LCAtMi40OCksIG5ldyBUSFJFRS5WZWN0b3IzKDAuMCwgMC4wMiwgMC41NSksIDAuMTI1KTtcbiAgICAvLyBMZWZ0ICYgcmlnaHQgc2xhbnRlZCBtdWxsaW9uIGJlYW1zIG9udG8gc3RvbmUgZmxvb3JcbiAgICBhZGRWb2x1bWV0cmljQ29uZSgwLjIyLCAwLjc4LCA0LjI1LCBuZXcgVEhSRUUuVmVjdG9yMygtMC40NiwgMi40OCwgLTIuNDgpLCBuZXcgVEhSRUUuVmVjdG9yMygtMC44OCwgMC4wMiwgMC40NSksIDAuMTA1KTtcbiAgICBhZGRWb2x1bWV0cmljQ29uZSgwLjIyLCAwLjc4LCA0LjI1LCBuZXcgVEhSRUUuVmVjdG9yMygwLjQ2LCAyLjQ4LCAtMi40OCksIG5ldyBUSFJFRS5WZWN0b3IzKDAuODgsIDAuMDIsIDAuNDUpLCAwLjEwNSk7XG5cbiAgICAvLyBGZWF0aGVyZWQgY3Jvc3NlZCBsaWdodCBwbGFuZXMgZm9yIHJpY2ggb2JsaXF1ZSBzaGltbWVyXG4gICAgY29uc3Qgc2hhZnRHZW8gPSBuZXcgVEhSRUUuUGxhbmVHZW9tZXRyeSgxLjc1LCA0LjE1KTtcbiAgICBjb25zdCBtYWtlU2hhZnRQbGFuZSA9IChyb3RZOiBudW1iZXIsIHJvdFg6IG51bWJlciwgeDogbnVtYmVyLCB5OiBudW1iZXIsIHo6IG51bWJlciwgb3BhY2l0eTogbnVtYmVyKSA9PiB7XG4gICAgICBjb25zdCBtYXQgPSBjcmVhdGVNb29uU2hhZnRNYXRlcmlhbChmYWxzZSk7XG4gICAgICBtYXQudW5pZm9ybXMudU9wYWNpdHkudmFsdWUgPSBvcGFjaXR5O1xuICAgICAgY29uc3QgbSA9IG5ldyBUSFJFRS5NZXNoKHNoYWZ0R2VvLCBtYXQpO1xuICAgICAgbS5wb3NpdGlvbi5zZXQoeCwgeSwgeik7XG4gICAgICBtLnJvdGF0aW9uLnNldChyb3RYLCByb3RZLCAwKTtcbiAgICAgIHRoaXMubW9vblNoYWZ0TWF0cy5wdXNoKG1hdCk7XG4gICAgICB0aGlzLnNjZW5lLmFkZChtKTtcbiAgICB9O1xuICAgIG1ha2VTaGFmdFBsYW5lKDAuMTYsIC0wLjgyLCAtMC4xNCwgMS40OCwgLTEuMDIsIDAuMTApO1xuICAgIG1ha2VTaGFmdFBsYW5lKC0wLjIyLCAtMC44NiwgMC4xNiwgMS40NCwgLTAuOTYsIDAuMDk1KTtcbiAgfVxuXG4gIHByaXZhdGUgYnVpbGRIZWFydGhGaXJlQW5kRW1iZXJzKCk6IHZvaWQge1xuICAgIGNvbnN0IGZpcmVHcm91cCA9IG5ldyBUSFJFRS5Hcm91cCgpO1xuICAgIGZpcmVHcm91cC5wb3NpdGlvbi5zZXQoLTIuNTUsIDAuMjQsIC0xLjQyKTtcbiAgICBmaXJlR3JvdXAucm90YXRpb24ueSA9IDEuMjI7XG5cbiAgICBjb25zdCBmR2VvID0gbmV3IFRIUkVFLlBsYW5lR2VvbWV0cnkoMC42OCwgMC42MiwgNiwgNik7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCAzOyBpKyspIHtcbiAgICAgIGNvbnN0IG0gPSBuZXcgVEhSRUUuTWVzaChmR2VvLCB0aGlzLmZpcmVGbGFtZU1hdCk7XG4gICAgICBtLnBvc2l0aW9uLnNldCgwLCAwLjMwLCAoaSAtIDEpICogMC4wNyk7XG4gICAgICBtLnJvdGF0aW9uLnkgPSAoaSAtIDEpICogMC4zNTtcbiAgICAgIGZpcmVHcm91cC5hZGQobSk7XG4gICAgfVxuXG4gICAgY29uc3QgY291bnQgPSAyODtcbiAgICBjb25zdCBwb3MgPSBuZXcgRmxvYXQzMkFycmF5KGNvdW50ICogMyk7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCBjb3VudDsgaSsrKSB7XG4gICAgICBwb3NbaSAqIDNdID0gKE1hdGgucmFuZG9tKCkgLSAwLjUpICogMC40ODtcbiAgICAgIHBvc1tpICogMyArIDFdID0gTWF0aC5yYW5kb20oKSAqIDAuODU7XG4gICAgICBwb3NbaSAqIDMgKyAyXSA9IChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDAuMjI7XG4gICAgfVxuICAgIHRoaXMuZW1iZXJQb3NpdGlvbnMgPSBwb3M7XG4gICAgY29uc3QgZW1iZXJHZW8gPSBuZXcgVEhSRUUuQnVmZmVyR2VvbWV0cnkoKTtcbiAgICBlbWJlckdlby5zZXRBdHRyaWJ1dGUoJ3Bvc2l0aW9uJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZShwb3MsIDMpKTtcbiAgICBjb25zdCBlbWJlck1hdCA9IG5ldyBUSFJFRS5Qb2ludHNNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogMHhmZmEwNDAsXG4gICAgICBzaXplOiAwLjA0NSxcbiAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgb3BhY2l0eTogMC44NSxcbiAgICAgIGRlcHRoV3JpdGU6IGZhbHNlLFxuICAgICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gICAgfSk7XG4gICAgdGhpcy5lbWJlclBvaW50cyA9IG5ldyBUSFJFRS5Qb2ludHMoZW1iZXJHZW8sIGVtYmVyTWF0KTtcbiAgICBmaXJlR3JvdXAuYWRkKHRoaXMuZW1iZXJQb2ludHMpO1xuXG4gICAgdGhpcy5zY2VuZS5hZGQoZmlyZUdyb3VwKTtcbiAgfVxuXG4gIHByaXZhdGUgYnVpbGREdXN0TW90ZXMoKTogdm9pZCB7XG4gICAgY29uc3QgY291bnQgPSAxMzU7XG4gICAgY29uc3QgcG9zID0gbmV3IEZsb2F0MzJBcnJheShjb3VudCAqIDMpO1xuICAgIGNvbnN0IHNjYWxlID0gbmV3IEZsb2F0MzJBcnJheShjb3VudCk7XG4gICAgY29uc3QgcGhhc2UgPSBuZXcgRmxvYXQzMkFycmF5KGNvdW50KTtcblxuICAgIGZvciAobGV0IGkgPSAwOyBpIDwgY291bnQ7IGkrKykge1xuICAgICAgcG9zW2kgKiAzXSA9IChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDYuMDtcbiAgICAgIHBvc1tpICogMyArIDFdID0gMC41ICsgTWF0aC5yYW5kb20oKSAqIDIuNTtcbiAgICAgIHBvc1tpICogMyArIDJdID0gLTIuMiArIE1hdGgucmFuZG9tKCkgKiAzLjY7XG4gICAgICBzY2FsZVtpXSA9IDAuMDYgKyBNYXRoLnJhbmRvbSgpICogMC4xMDtcbiAgICAgIHBoYXNlW2ldID0gTWF0aC5yYW5kb20oKTtcbiAgICB9XG5cbiAgICBjb25zdCBnZW8gPSBuZXcgVEhSRUUuQnVmZmVyR2VvbWV0cnkoKTtcbiAgICBnZW8uc2V0QXR0cmlidXRlKCdwb3NpdGlvbicsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUocG9zLCAzKSk7XG4gICAgZ2VvLnNldEF0dHJpYnV0ZSgnYVNjYWxlJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZShzY2FsZSwgMSkpO1xuICAgIGdlby5zZXRBdHRyaWJ1dGUoJ2FQaGFzZScsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUocGhhc2UsIDEpKTtcblxuICAgIGNvbnN0IG1vdGVzID0gbmV3IFRIUkVFLlBvaW50cyhnZW8sIHRoaXMuZHVzdE1hdCk7XG4gICAgbW90ZXMuZnJ1c3R1bUN1bGxlZCA9IGZhbHNlO1xuICAgIHRoaXMuc2NlbmUuYWRkKG1vdGVzKTtcbiAgfVxuXG4gIHByaXZhdGUgcmVnaXN0ZXJIaXRQcm94eShcbiAgICBwcm9wTmFtZTogc3RyaW5nLFxuICAgIGdlb21ldHJ5OiBUSFJFRS5CdWZmZXJHZW9tZXRyeSxcbiAgICBwb3NpdGlvbjogVEhSRUUuVmVjdG9yMyxcbiAgICBwYXJlbnQ6IFRIUkVFLk9iamVjdDNEID0gdGhpcy5zY2VuZVxuICApOiBUSFJFRS5NZXNoIHtcbiAgICBnZW9tZXRyeS5jb21wdXRlQm91bmRzVHJlZSgpO1xuICAgIGNvbnN0IGhpdE1hdCA9IG5ldyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCh7IHZpc2libGU6IGZhbHNlIH0pO1xuICAgIGNvbnN0IG1lc2ggPSBuZXcgVEhSRUUuTWVzaChnZW9tZXRyeSwgaGl0TWF0KTtcbiAgICBtZXNoLnBvc2l0aW9uLmNvcHkocG9zaXRpb24pO1xuICAgIG1lc2gudXNlckRhdGEucHJvcE5hbWUgPSBwcm9wTmFtZTtcbiAgICBwYXJlbnQuYWRkKG1lc2gpO1xuICAgIHRoaXMuaW50ZXJhY3RpdmVIaXRzLnB1c2gobWVzaCk7XG4gICAgcmV0dXJuIG1lc2g7XG4gIH1cblxuICBwcml2YXRlIHNldHVwRnVybml0dXJlKFxuICAgIGRlc2s6IFRIUkVFLkdyb3VwLFxuICAgIGZpcmVwbGFjZTogVEhSRUUuR3JvdXAsXG4gICAgZ290aGljV2luZG93OiBUSFJFRS5Hcm91cCxcbiAgICBib29rc2hlbGZUZW1wbGF0ZTogVEhSRUUuR3JvdXAsXG4gICAgY2hhaXI6IFRIUkVFLkdyb3VwXG4gICk6IHZvaWQge1xuICAgIC8vIERlc2sgYXQgY2VudGVyIFx1MjAxNCBoaWRlIHRoZSBwbGFjZWhvbGRlciBmbGF0IGdyaW1vaXJlIG1lc2hlcyBpbnNpZGUgZGVzay5nbGJcbiAgICBkZXNrLnBvc2l0aW9uLnNldCgwLCAwLCAwLjA4KTtcbiAgICBkZXNrLnRyYXZlcnNlKChvYmopID0+IHtcbiAgICAgIGlmIChvYmoubmFtZS5zdGFydHNXaXRoKCdHcmltb2lyZScpKSB7XG4gICAgICAgIG9iai52aXNpYmxlID0gZmFsc2U7XG4gICAgICB9XG4gICAgfSk7XG4gICAgdGhpcy5zY2VuZS5hZGQoZGVzayk7XG5cbiAgICAvLyBIZXJvIE9wZW4gTGVhdGhlciBHcmltb2lyZSBTcGVsbGJvb2sgd2l0aCBnbG93aW5nIGdvbGRlbiBydW5lIHBhZ2VzICYgcmlzaW5nIGdvbGRlbiBtb3Rlc1xuICAgIHRoaXMuZ3JpbW9pcmUgPSBjcmVhdGVHcmltb2lyZVNwZWxsYm9vaygpO1xuICAgIHRoaXMuZ3JpbW9pcmUuZ3JvdXAucG9zaXRpb24uc2V0KDAsIDAuNzgyLCAwLjIyKTtcbiAgICB0aGlzLmdyaW1vaXJlLmdyb3VwLnJvdGF0aW9uLnkgPSAwLjAzO1xuICAgIHRoaXMuZ3JpbW9pcmUubW90ZU1hdC51bmlmb3Jtcy51UGl4ZWxSYXRpby52YWx1ZSA9IE1hdGgubWluKHdpbmRvdy5kZXZpY2VQaXhlbFJhdGlvIHx8IDEsIDIpO1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMuZ3JpbW9pcmUuZ3JvdXApO1xuXG4gICAgdGhpcy5yZWdpc3RlckhpdFByb3h5KCdncmltb2lyZScsIG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSgwLjY0LCAwLjE2LCAwLjQ0KSwgbmV3IFRIUkVFLlZlY3RvcjMoMCwgMC44NSwgMC4yMikpO1xuICAgIHRoaXMucmVnaXN0ZXJIaXRQcm94eSgnZGVzaycsIG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSgyLjMyLCAwLjc4LCAxLjE2KSwgbmV3IFRIUkVFLlZlY3RvcjMoMCwgMC4zOSwgMC4wOCkpO1xuXG4gICAgLy8gQ2hhaXIgdHVja2VkIG9mZiB0byBmcm9udC1sZWZ0IGFuZ2xlZCBpbndhcmRcbiAgICBjaGFpci5wb3NpdGlvbi5zZXQoLTAuOTYsIDAsIDAuOTgpO1xuICAgIGNoYWlyLnJvdGF0aW9uLnkgPSAyLjY4O1xuICAgIHRoaXMuc2NlbmUuYWRkKGNoYWlyKTtcblxuICAgIC8vIFRhbGwgQXJjaGVkIEdvdGhpYyBXaW5kb3cgaW4gYmFjay1jZW50ZXJcbiAgICBnb3RoaWNXaW5kb3cucG9zaXRpb24uc2V0KDAsIDAuMzYsIC0yLjU2KTtcbiAgICB0aGlzLnNjZW5lLmFkZChnb3RoaWNXaW5kb3cpO1xuICAgIHRoaXMucmVnaXN0ZXJIaXRQcm94eSgnd2luZG93JywgbmV3IFRIUkVFLkJveEdlb21ldHJ5KDIuMSwgMy4xLCAwLjM1KSwgbmV3IFRIUkVFLlZlY3RvcjMoMCwgMS45LCAtMi41NikpO1xuXG4gICAgLy8gRmlyZXBsYWNlIG9uIHNwbGF5ZWQgbGVmdCB3YWxsXG4gICAgZmlyZXBsYWNlLnBvc2l0aW9uLnNldCgtMi43NCwgMCwgLTEuNDgpO1xuICAgIGZpcmVwbGFjZS5yb3RhdGlvbi55ID0gMS4yMjtcbiAgICB0aGlzLnNjZW5lLmFkZChmaXJlcGxhY2UpO1xuICAgIHRoaXMucmVnaXN0ZXJIaXRQcm94eSgnZmlyZXBsYWNlJywgbmV3IFRIUkVFLkJveEdlb21ldHJ5KDEuODUsIDIuMiwgMC44NSksIG5ldyBUSFJFRS5WZWN0b3IzKC0yLjY4LCAxLjEsIC0xLjQ4KSk7XG5cbiAgICAvLyAzIEJvb2tzaGVsdmVzXG4gICAgY29uc3Qgc2hlbGZQbGFjZW1lbnRzID0gW1xuICAgICAgeyBwb3M6IG5ldyBUSFJFRS5WZWN0b3IzKC0xLjg0LCAwLCAtMi4zMCksIHJ5OiAwLjAgfSxcbiAgICAgIHsgcG9zOiBuZXcgVEhSRUUuVmVjdG9yMygxLjg0LCAwLCAtMi4zMCksIHJ5OiAwLjAgfSxcbiAgICAgIHsgcG9zOiBuZXcgVEhSRUUuVmVjdG9yMygyLjgwLCAwLCAtMS41MCksIHJ5OiAtMS4yMiB9LFxuICAgIF07XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCBzaGVsZlBsYWNlbWVudHMubGVuZ3RoOyBpKyspIHtcbiAgICAgIGNvbnN0IHMgPSBib29rc2hlbGZUZW1wbGF0ZS5jbG9uZSgpO1xuICAgICAgcy5wb3NpdGlvbi5jb3B5KHNoZWxmUGxhY2VtZW50c1tpXS5wb3MpO1xuICAgICAgcy5yb3RhdGlvbi55ID0gc2hlbGZQbGFjZW1lbnRzW2ldLnJ5O1xuICAgICAgdGhpcy5zY2VuZS5hZGQocyk7XG4gICAgfVxuICAgIHRoaXMucmVnaXN0ZXJIaXRQcm94eSgncG90aW9ucycsIG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSgxLjU1LCAyLjYsIDAuNDgpLCBuZXcgVEhSRUUuVmVjdG9yMygxLjg0LCAxLjMsIC0yLjMwKSk7XG4gICAgdGhpcy5yZWdpc3RlckhpdFByb3h5KCdwb3Rpb25zJywgbmV3IFRIUkVFLkJveEdlb21ldHJ5KDEuNTUsIDIuNiwgMC40OCksIG5ldyBUSFJFRS5WZWN0b3IzKC0xLjg0LCAxLjMsIC0yLjMwKSk7XG5cbiAgICB0aGlzLnBvcHVsYXRlR2xvd2luZ1BvdGlvbnMoc2hlbGZQbGFjZW1lbnRzKTtcbiAgfVxuXG4gIHByaXZhdGUgcG9wdWxhdGVHbG93aW5nUG90aW9ucyhwbGFjZW1lbnRzOiB7IHBvczogVEhSRUUuVmVjdG9yMzsgcnk6IG51bWJlciB9W10pOiB2b2lkIHtcbiAgICBjb25zdCB2aWFsU2xvdHNMb2NhbCA9IFtcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IzKC0wLjA0LCAwLjgwNSwgMC4wNCksXG4gICAgICBuZXcgVEhSRUUuVmVjdG9yMygwLjA4LCAwLjgwNSwgLTAuMDIpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjMoMC4yMCwgMC44MDUsIDAuMDUpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjMoLTAuNTYsIDEuMzY1LCAwLjA0KSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IzKC0wLjQ0LCAxLjM2NSwgLTAuMDIpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjMoMC4zNCwgMS4zNjUsIDAuMDQpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjMoMC40OCwgMS4zNjUsIC0wLjAxKSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IzKDAuNTgsIDEuMzY1LCAwLjA0KSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IzKC0wLjA2LCAxLjkyNSwgMC4wMyksXG4gICAgICBuZXcgVEhSRUUuVmVjdG9yMygwLjA2LCAxLjkyNSwgLTAuMDMpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjMoMC4xOCwgMS45MjUsIDAuMDQpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjMoLTAuNDIsIDIuNDg1LCAwLjAyKSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IzKC0wLjIyLCAyLjQ4NSwgMC4wNCksXG4gICAgICBuZXcgVEhSRUUuVmVjdG9yMygwLjA0LCAyLjQ4NSwgMC4wMSksXG4gICAgICBuZXcgVEhSRUUuVmVjdG9yMygwLjI4LCAyLjQ4NSwgMC4wNCksXG4gICAgICBuZXcgVEhSRUUuVmVjdG9yMygwLjQ2LCAyLjQ4NSwgLTAuMDIpLFxuICAgIF07XG5cbiAgICBjb25zdCB0b3RhbCA9IHBsYWNlbWVudHMubGVuZ3RoICogdmlhbFNsb3RzTG9jYWwubGVuZ3RoO1xuICAgIGNvbnN0IGdsYXNzR2VvID0gbmV3IFRIUkVFLkN5bGluZGVyR2VvbWV0cnkoMC4wMzYsIDAuMDQ0LCAwLjE2LCAxMik7XG4gICAgY29uc3QgbGlxdWlkR2VvID0gbmV3IFRIUkVFLkN5bGluZGVyR2VvbWV0cnkoMC4wMjgsIDAuMDM2LCAwLjExLCAxMCk7XG4gICAgY29uc3QgY29ya0dlbyA9IG5ldyBUSFJFRS5DeWxpbmRlckdlb21ldHJ5KDAuMDE2LCAwLjAxOCwgMC4wMzUsIDgpO1xuXG4gICAgY29uc3QgZ2xhc3NNYXQgPSBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoe1xuICAgICAgY29sb3I6IDB4Y2JlOGZmLFxuICAgICAgcm91Z2huZXNzOiAwLjEsXG4gICAgICBtZXRhbG5lc3M6IDAuMSxcbiAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgb3BhY2l0eTogMC4zNCxcbiAgICB9KTtcbiAgICBjb25zdCBsaXF1aWRNYXQgPSBuZXcgVEhSRUUuTWVzaEJhc2ljTWF0ZXJpYWwoe1xuICAgICAgY29sb3I6IDB4ZmZmZmZmLFxuICAgICAgdG9uZU1hcHBlZDogZmFsc2UsXG4gICAgfSk7XG4gICAgY29uc3QgY29ya01hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7IGNvbG9yOiAweDZiNGIyYSwgcm91Z2huZXNzOiAwLjg1IH0pO1xuXG4gICAgY29uc3QgZ2xhc3NJbnN0ID0gbmV3IFRIUkVFLkluc3RhbmNlZE1lc2goZ2xhc3NHZW8sIGdsYXNzTWF0LCB0b3RhbCk7XG4gICAgY29uc3QgbGlxdWlkSW5zdCA9IG5ldyBUSFJFRS5JbnN0YW5jZWRNZXNoKGxpcXVpZEdlbywgbGlxdWlkTWF0LCB0b3RhbCk7XG4gICAgY29uc3QgY29ya0luc3QgPSBuZXcgVEhSRUUuSW5zdGFuY2VkTWVzaChjb3JrR2VvLCBjb3JrTWF0LCB0b3RhbCk7XG5cbiAgICBjb25zdCBwYWxldHRlID0gW1xuICAgICAgbmV3IFRIUkVFLkNvbG9yKDB4MThlMDc4KS5tdWx0aXBseVNjYWxhcigxLjM1KSxcbiAgICAgIG5ldyBUSFJFRS5Db2xvcigweGEyNDRmZikubXVsdGlwbHlTY2FsYXIoMS40NSksXG4gICAgICBuZXcgVEhSRUUuQ29sb3IoMHgyMmNjZmYpLm11bHRpcGx5U2NhbGFyKDEuMzUpLFxuICAgICAgbmV3IFRIUkVFLkNvbG9yKDB4ZmY5ODIwKS5tdWx0aXBseVNjYWxhcigxLjM1KSxcbiAgICAgIG5ldyBUSFJFRS5Db2xvcigweGZmMmU2YSkubXVsdGlwbHlTY2FsYXIoMS40MCksXG4gICAgXTtcblxuICAgIGNvbnN0IGR1bW15ID0gbmV3IFRIUkVFLk9iamVjdDNEKCk7XG4gICAgbGV0IGlkeCA9IDA7XG4gICAgZm9yIChsZXQgcCA9IDA7IHAgPCBwbGFjZW1lbnRzLmxlbmd0aDsgcCsrKSB7XG4gICAgICBjb25zdCBzaGVsZlBvcyA9IHBsYWNlbWVudHNbcF0ucG9zO1xuICAgICAgY29uc3Qgc2hlbGZSeSA9IHBsYWNlbWVudHNbcF0ucnk7XG4gICAgICBjb25zdCBxID0gbmV3IFRIUkVFLlF1YXRlcm5pb24oKS5zZXRGcm9tQXhpc0FuZ2xlKG5ldyBUSFJFRS5WZWN0b3IzKDAsIDEsIDApLCBzaGVsZlJ5KTtcblxuICAgICAgZm9yIChsZXQgdiA9IDA7IHYgPCB2aWFsU2xvdHNMb2NhbC5sZW5ndGg7IHYrKykge1xuICAgICAgICBjb25zdCBsb2NhbCA9IHZpYWxTbG90c0xvY2FsW3ZdLmNsb25lKCkuYXBwbHlRdWF0ZXJuaW9uKHEpLmFkZChzaGVsZlBvcyk7XG4gICAgICAgIGNvbnN0IHNjYWxlSCA9IDAuODIgKyAoKGlkeCAqIDM3KSAlIDEwKSAqIDAuMDQ7XG5cbiAgICAgICAgZHVtbXkucG9zaXRpb24uc2V0KGxvY2FsLngsIGxvY2FsLnkgKyAwLjA4ICogc2NhbGVILCBsb2NhbC56KTtcbiAgICAgICAgZHVtbXkucm90YXRpb24uc2V0KDAsIHNoZWxmUnksIDApO1xuICAgICAgICBkdW1teS5zY2FsZS5zZXQoMSwgc2NhbGVILCAxKTtcbiAgICAgICAgZHVtbXkudXBkYXRlTWF0cml4KCk7XG4gICAgICAgIGdsYXNzSW5zdC5zZXRNYXRyaXhBdChpZHgsIGR1bW15Lm1hdHJpeCk7XG5cbiAgICAgICAgZHVtbXkucG9zaXRpb24uc2V0KGxvY2FsLngsIGxvY2FsLnkgKyAwLjA2ICogc2NhbGVILCBsb2NhbC56KTtcbiAgICAgICAgZHVtbXkuc2NhbGUuc2V0KDEsIHNjYWxlSCwgMSk7XG4gICAgICAgIGR1bW15LnVwZGF0ZU1hdHJpeCgpO1xuICAgICAgICBsaXF1aWRJbnN0LnNldE1hdHJpeEF0KGlkeCwgZHVtbXkubWF0cml4KTtcbiAgICAgICAgbGlxdWlkSW5zdC5zZXRDb2xvckF0KGlkeCwgcGFsZXR0ZVsoaWR4ICsgcCkgJSBwYWxldHRlLmxlbmd0aF0pO1xuXG4gICAgICAgIGR1bW15LnBvc2l0aW9uLnNldChsb2NhbC54LCBsb2NhbC55ICsgMC4xNyAqIHNjYWxlSCwgbG9jYWwueik7XG4gICAgICAgIGR1bW15LnNjYWxlLnNldCgxLCAxLCAxKTtcbiAgICAgICAgZHVtbXkudXBkYXRlTWF0cml4KCk7XG4gICAgICAgIGNvcmtJbnN0LnNldE1hdHJpeEF0KGlkeCwgZHVtbXkubWF0cml4KTtcbiAgICAgICAgaWR4Kys7XG4gICAgICB9XG4gICAgfVxuXG4gICAgZ2xhc3NJbnN0Lmluc3RhbmNlTWF0cml4Lm5lZWRzVXBkYXRlID0gdHJ1ZTtcbiAgICBsaXF1aWRJbnN0Lmluc3RhbmNlTWF0cml4Lm5lZWRzVXBkYXRlID0gdHJ1ZTtcbiAgICBpZiAobGlxdWlkSW5zdC5pbnN0YW5jZUNvbG9yKSBsaXF1aWRJbnN0Lmluc3RhbmNlQ29sb3IubmVlZHNVcGRhdGUgPSB0cnVlO1xuICAgIGNvcmtJbnN0Lmluc3RhbmNlTWF0cml4Lm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuICAgIHRoaXMuc2NlbmUuYWRkKGdsYXNzSW5zdCk7XG4gICAgdGhpcy5zY2VuZS5hZGQobGlxdWlkSW5zdCk7XG4gICAgdGhpcy5zY2VuZS5hZGQoY29ya0luc3QpO1xuICB9XG5cbiAgcHJpdmF0ZSBzZXR1cEFzdHJvbGFiZShhc3Ryb1NjZW5lOiBUSFJFRS5Hcm91cCk6IHZvaWQge1xuICAgIHRoaXMuYXN0cm9sYWJlR3JvdXAucG9zaXRpb24uc2V0KDAsIDEuNjUsIC0wLjA0KTtcbiAgICB0aGlzLmFzdHJvbGFiZUdyb3VwLmFkZChhc3Ryb1NjZW5lKTtcbiAgICB0aGlzLnNjZW5lLmFkZCh0aGlzLmFzdHJvbGFiZUdyb3VwKTtcblxuICAgIHRoaXMuYXN0cm9sYWJlT3V0ZXIgPSBhc3Ryb1NjZW5lLmdldE9iamVjdEJ5TmFtZSgnQXN0cm9sYWJlT3V0ZXJSaW5nJykgPz8gbnVsbDtcbiAgICB0aGlzLmFzdHJvbGFiZU1pZCA9IGFzdHJvU2NlbmUuZ2V0T2JqZWN0QnlOYW1lKCdBc3Ryb2xhYmVNaWRSaW5nJykgPz8gbnVsbDtcbiAgICB0aGlzLmFzdHJvbGFiZUlubmVyID0gYXN0cm9TY2VuZS5nZXRPYmplY3RCeU5hbWUoJ0FzdHJvbGFiZUlubmVyUmluZycpID8/IG51bGw7XG4gICAgdGhpcy5hc3Ryb2xhYmVDb3JlID0gYXN0cm9TY2VuZS5nZXRPYmplY3RCeU5hbWUoJ0FzdHJvbGFiZUNvcmUnKSA/PyBudWxsO1xuXG4gICAgYXN0cm9TY2VuZS50cmF2ZXJzZSgob2JqKSA9PiB7XG4gICAgICBpZiAoIShvYmogaW5zdGFuY2VvZiBUSFJFRS5NZXNoKSkgcmV0dXJuO1xuICAgICAgb2JqLmNhc3RTaGFkb3cgPSB0cnVlO1xuICAgICAgaWYgKG9iai5nZW9tZXRyeSAmJiAhb2JqLmdlb21ldHJ5LmJvdW5kc1RyZWUpIG9iai5nZW9tZXRyeS5jb21wdXRlQm91bmRzVHJlZSgpO1xuICAgICAgY29uc3QgbWF0ID0gb2JqLm1hdGVyaWFsO1xuICAgICAgaWYgKG1hdCBpbnN0YW5jZW9mIFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsKSB7XG4gICAgICAgIGlmIChtYXQubmFtZS5pbmNsdWRlcygnQ29yZScpKSB7XG4gICAgICAgICAgdGhpcy5hc3Ryb2xhYmVDb3JlTWF0ID0gbWF0O1xuICAgICAgICB9IGVsc2Uge1xuICAgICAgICAgIG1hdC5tZXRhbG5lc3MgPSAwLjg4O1xuICAgICAgICAgIG1hdC5yb3VnaG5lc3MgPSAwLjI0O1xuICAgICAgICAgIG1hdC5uZWVkc1VwZGF0ZSA9IHRydWU7XG4gICAgICAgICAgdGhpcy5hc3Ryb2xhYmVCcmFzc01hdHMucHVzaChtYXQpO1xuICAgICAgICB9XG4gICAgICB9XG4gICAgfSk7XG5cbiAgICAvLyBTdWJ0bGUgdmlvbGV0LWdvbGQgbWFnaWNhbCBhdXJhIHNwcml0ZSBhcm91bmQgdGhlIHNwaW5uaW5nIGJyYXNzIGFzdHJvbGFiZVxuICAgIGNvbnN0IGF1cmFUZXggPSBjcmVhdGVSYWRpYWxHbG93VGV4dHVyZSgncmdiYSgyNTUsMjE0LDExMCwwLjUyKScsICdyZ2JhKDE1NCw4MiwyNTUsMC4yNiknKTtcbiAgICB0aGlzLmFzdHJvbGFiZUF1cmFNYXQgPSBuZXcgVEhSRUUuU3ByaXRlTWF0ZXJpYWwoe1xuICAgICAgbWFwOiBhdXJhVGV4LFxuICAgICAgdHJhbnNwYXJlbnQ6IHRydWUsXG4gICAgICBvcGFjaXR5OiAwLjQyLFxuICAgICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgICBibGVuZGluZzogVEhSRUUuQWRkaXRpdmVCbGVuZGluZyxcbiAgICB9KTtcbiAgICBjb25zdCBhdXJhU3ByaXRlID0gbmV3IFRIUkVFLlNwcml0ZSh0aGlzLmFzdHJvbGFiZUF1cmFNYXQpO1xuICAgIGF1cmFTcHJpdGUuc2NhbGUuc2V0KDAuODYsIDAuODYsIDAuODYpO1xuICAgIHRoaXMuYXN0cm9sYWJlR3JvdXAuYWRkKGF1cmFTcHJpdGUpO1xuXG4gICAgdGhpcy5hc3Ryb2xhYmVMaWdodC5wb3NpdGlvbi5jb3B5KHRoaXMuYXN0cm9sYWJlR3JvdXAucG9zaXRpb24pO1xuICAgIHRoaXMuYXN0cm9sYWJlVmlvbGV0TGlnaHQucG9zaXRpb24uc2V0KDAsIHRoaXMuYXN0cm9sYWJlR3JvdXAucG9zaXRpb24ueSArIDAuMTQsIC0wLjE4KTtcblxuICAgIGNvbnN0IGhpdFNwaGVyZSA9IG5ldyBUSFJFRS5TcGhlcmVHZW9tZXRyeSgwLjM4LCAxMiwgMTApO1xuICAgIHRoaXMucmVnaXN0ZXJIaXRQcm94eSgnYXN0cm9sYWJlJywgaGl0U3BoZXJlLCBuZXcgVEhSRUUuVmVjdG9yMygwLCAwLCAwKSwgdGhpcy5hc3Ryb2xhYmVHcm91cCk7XG4gIH1cblxuICBwcml2YXRlIHNldHVwQ2FuZGxlc3RpY2tzKGNhbmRsZVRlbXBsYXRlOiBUSFJFRS5Hcm91cCk6IHZvaWQge1xuICAgIC8vIDcgbGFyZ2VyIGJyYXNzIGNhbmRsZXN0aWNrcyBpbiBhIGdyYWNlZnVsIHNlbWktY2lyY2xlIGFyb3VuZCB0aGUgZGVza1xuICAgIGNvbnN0IGNlbnRlciA9IG5ldyBUSFJFRS5WZWN0b3IzKDAsIDAuNzgsIDAuMTQpO1xuICAgIGNvbnN0IHJ4ID0gMS4wMjtcbiAgICBjb25zdCByeiA9IDAuNDQ7XG5cbiAgICAvLyAyLWxheWVyIHRlYXJkcm9wIGZsYW1lIGdlb21ldHJpZXMgKG91dGVyIGVudmVsb3BlICsgYnJpZ2h0IGlubmVyIGNvcmUpXG4gICAgY29uc3Qgb3V0ZXJGbGFtZVBvaW50czogVEhSRUUuVmVjdG9yMltdID0gW1xuICAgICAgbmV3IFRIUkVFLlZlY3RvcjIoMC4wLCAwLjApLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjIoMC4wMjEsIDAuMDE4KSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IyKDAuMDI1LCAwLjA0OCksXG4gICAgICBuZXcgVEhSRUUuVmVjdG9yMigwLjAxNSwgMC4wODgpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjIoMC4wLCAwLjEyOCksXG4gICAgXTtcbiAgICBjb25zdCBvdXRlckZsYW1lR2VvID0gbmV3IFRIUkVFLkxhdGhlR2VvbWV0cnkob3V0ZXJGbGFtZVBvaW50cywgMTQpO1xuICAgIGNvbnN0IGNvcmVGbGFtZUdlbyA9IG5ldyBUSFJFRS5MYXRoZUdlb21ldHJ5KG91dGVyRmxhbWVQb2ludHMsIDEyKTtcbiAgICBjb25zdCBoYWxvVGV4ID0gY3JlYXRlUmFkaWFsR2xvd1RleHR1cmUoJ3JnYmEoMjU1LDIyMCwxMzAsMC45KScsICdyZ2JhKDI1NSwxNDAsNDAsMC4yMiknKTtcblxuICAgIGZvciAobGV0IGkgPSAwOyBpIDwgNzsgaSsrKSB7XG4gICAgICBjb25zdCB0ID0gaSAvIDY7XG4gICAgICBjb25zdCB0aGV0YSA9IE1hdGguUEkgKiAoMC45NCAtIHQgKiAwLjg4KTtcbiAgICAgIGNvbnN0IHggPSBjZW50ZXIueCArIHJ4ICogTWF0aC5jb3ModGhldGEpO1xuICAgICAgY29uc3QgeiA9IGNlbnRlci56IC0gcnogKiBNYXRoLnNpbih0aGV0YSk7XG5cbiAgICAgIGNvbnN0IHJvb3QgPSBuZXcgVEhSRUUuR3JvdXAoKTtcbiAgICAgIHJvb3QucG9zaXRpb24uc2V0KHgsIGNlbnRlci55LCB6KTtcbiAgICAgIC8vIExhcmdlciwgbW9yZSBwcm9taW5lbnQgY2FuZGxlc3RpY2tzIG9uIHRoZSBvYWsgZGVza1xuICAgICAgcm9vdC5zY2FsZS5zZXQoMS40MiwgMS40OCwgMS40Mik7XG5cbiAgICAgIGNvbnN0IG1vZGVsID0gY2FuZGxlVGVtcGxhdGUuY2xvbmUoKTtcbiAgICAgIG1vZGVsLnRyYXZlcnNlKChvYmopID0+IHtcbiAgICAgICAgaWYgKCEob2JqIGluc3RhbmNlb2YgVEhSRUUuTWVzaCkpIHJldHVybjtcbiAgICAgICAgb2JqLmNhc3RTaGFkb3cgPSB0cnVlO1xuICAgICAgICBvYmoucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgICAgIGNvbnN0IG1hdCA9IG9iai5tYXRlcmlhbDtcbiAgICAgICAgaWYgKG1hdCBpbnN0YW5jZW9mIFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsKSB7XG4gICAgICAgICAgY29uc3QgbiA9IG1hdC5uYW1lLnRvTG93ZXJDYXNlKCk7XG4gICAgICAgICAgaWYgKG4uaW5jbHVkZXMoJ2JyYXNzJykpIHtcbiAgICAgICAgICAgIG1hdC5jb2xvci5zZXRIZXgoMHhlNWI4NTgpO1xuICAgICAgICAgICAgbWF0Lm1ldGFsbmVzcyA9IDAuODY7XG4gICAgICAgICAgICBtYXQucm91Z2huZXNzID0gMC4yNTtcbiAgICAgICAgICAgIG1hdC5uZWVkc1VwZGF0ZSA9IHRydWU7XG4gICAgICAgICAgfSBlbHNlIGlmIChuLmluY2x1ZGVzKCd3YXgnKSkge1xuICAgICAgICAgICAgbWF0LmNvbG9yLnNldEhleCgweGY0ZTdjYyk7XG4gICAgICAgICAgICBtYXQucm91Z2huZXNzID0gMC42MjtcbiAgICAgICAgICAgIG1hdC5uZWVkc1VwZGF0ZSA9IHRydWU7XG4gICAgICAgICAgfVxuICAgICAgICB9XG4gICAgICB9KTtcbiAgICAgIHJvb3QuYWRkKG1vZGVsKTtcblxuICAgICAgY29uc3QgZmxhbWVPdXRlck1hdCA9IGNyZWF0ZUNhbmRsZUZsYW1lTWF0ZXJpYWwoZmFsc2UpO1xuICAgICAgZmxhbWVPdXRlck1hdC51bmlmb3Jtcy51U2VlZC52YWx1ZSA9IGkgKiAxLjM3ICsgMC41O1xuICAgICAgY29uc3QgZmxhbWVNZXNoID0gbmV3IFRIUkVFLk1lc2gob3V0ZXJGbGFtZUdlbywgZmxhbWVPdXRlck1hdCk7XG4gICAgICBmbGFtZU1lc2gucG9zaXRpb24uc2V0KDAsIDAuMjk2LCAwKTtcbiAgICAgIHJvb3QuYWRkKGZsYW1lTWVzaCk7XG5cbiAgICAgIGNvbnN0IGZsYW1lQ29yZU1hdCA9IGNyZWF0ZUNhbmRsZUZsYW1lTWF0ZXJpYWwodHJ1ZSk7XG4gICAgICBmbGFtZUNvcmVNYXQudW5pZm9ybXMudVNlZWQudmFsdWUgPSBpICogMS4zNyArIDAuNTtcbiAgICAgIGNvbnN0IGNvcmVNZXNoID0gbmV3IFRIUkVFLk1lc2goY29yZUZsYW1lR2VvLCBmbGFtZUNvcmVNYXQpO1xuICAgICAgY29yZU1lc2gucG9zaXRpb24uc2V0KDAsIDAuMjk4LCAwKTtcbiAgICAgIGNvcmVNZXNoLnNjYWxlLnNldCgwLjYwLCAwLjc0LCAwLjYwKTtcbiAgICAgIHJvb3QuYWRkKGNvcmVNZXNoKTtcblxuICAgICAgY29uc3QgaGFsb01hdCA9IG5ldyBUSFJFRS5TcHJpdGVNYXRlcmlhbCh7XG4gICAgICAgIG1hcDogaGFsb1RleCxcbiAgICAgICAgdHJhbnNwYXJlbnQ6IHRydWUsXG4gICAgICAgIG9wYWNpdHk6IDAsXG4gICAgICAgIGRlcHRoV3JpdGU6IGZhbHNlLFxuICAgICAgICBibGVuZGluZzogVEhSRUUuQWRkaXRpdmVCbGVuZGluZyxcbiAgICAgIH0pO1xuICAgICAgY29uc3QgaGFsb1Nwcml0ZSA9IG5ldyBUSFJFRS5TcHJpdGUoaGFsb01hdCk7XG4gICAgICBoYWxvU3ByaXRlLnBvc2l0aW9uLnNldCgwLCAwLjM0LCAwKTtcbiAgICAgIGhhbG9TcHJpdGUuc2NhbGUuc2V0KDAuMjQsIDAuMjQsIDAuMjQpO1xuICAgICAgcm9vdC5hZGQoaGFsb1Nwcml0ZSk7XG5cbiAgICAgIGNvbnN0IGxpZ2h0ID0gbmV3IFRIUkVFLlBvaW50TGlnaHQoMHhmZmFjNGQsIDAsIDMuMiwgMS44KTtcbiAgICAgIGxpZ2h0LnBvc2l0aW9uLnNldCgwLCAwLjM5LCAwKTtcbiAgICAgIGxpZ2h0LnZpc2libGUgPSBmYWxzZTtcbiAgICAgIHJvb3QuYWRkKGxpZ2h0KTtcblxuICAgICAgY29uc3QgcHJvcE5hbWUgPSBgY2FuZGxlc3RpY2tfJHtpICsgMX1gO1xuICAgICAgY29uc3QgaGl0TWVzaCA9IHRoaXMucmVnaXN0ZXJIaXRQcm94eShcbiAgICAgICAgcHJvcE5hbWUsXG4gICAgICAgIG5ldyBUSFJFRS5DeWxpbmRlckdlb21ldHJ5KDAuMDg1LCAwLjA4NSwgMC40MiwgMTApLFxuICAgICAgICBuZXcgVEhSRUUuVmVjdG9yMygwLCAwLjIxLCAwKSxcbiAgICAgICAgcm9vdFxuICAgICAgKTtcbiAgICAgIGhpdE1lc2gudXNlckRhdGEuY2FuZGxlSW5kZXggPSBpO1xuXG4gICAgICB0aGlzLnNjZW5lLmFkZChyb290KTtcbiAgICAgIHRoaXMuY2FuZGxlcy5wdXNoKHtcbiAgICAgICAgaW5kZXg6IGksXG4gICAgICAgIHByb3BOYW1lLFxuICAgICAgICByb290LFxuICAgICAgICBmbGFtZU1lc2gsXG4gICAgICAgIGZsYW1lT3V0ZXJNYXQsXG4gICAgICAgIGZsYW1lQ29yZU1hdCxcbiAgICAgICAgaGFsb01hdCxcbiAgICAgICAgbGlnaHQsXG4gICAgICAgIGhpdE1lc2gsXG4gICAgICAgIGxpdDogZmFsc2UsXG4gICAgICAgIGxpdEFtb3VudDogMCxcbiAgICAgICAgZmxhcmU6IDAsXG4gICAgICB9KTtcbiAgICB9XG4gIH1cblxuICBwcml2YXRlIGlnbml0ZVN0YXJ0dXBDYW5kbGVzKGNvdW50OiBudW1iZXIpOiB2b2lkIHtcbiAgICBjb25zdCBjbGFtcGVkID0gTWF0aC5tYXgoMCwgTWF0aC5taW4oNywgTWF0aC5yb3VuZChjb3VudCkpKTtcbiAgICB0aGlzLmNhbmRsZXNMaXRDb3VudCA9IGNsYW1wZWQ7XG4gICAgY29uc3QgYWN0aXZlU2V0ID0gbmV3IFNldChDQU5ETEVfTElHSFRfT1JERVIuc2xpY2UoMCwgY2xhbXBlZCkpO1xuICAgIGZvciAobGV0IGkgPSAwOyBpIDwgdGhpcy5jYW5kbGVzLmxlbmd0aDsgaSsrKSB7XG4gICAgICBjb25zdCBjID0gdGhpcy5jYW5kbGVzW2ldO1xuICAgICAgY29uc3QgaXNMaXQgPSBhY3RpdmVTZXQuaGFzKGkpO1xuICAgICAgYy5saXQgPSBpc0xpdDtcbiAgICAgIGMubGl0QW1vdW50ID0gaXNMaXQgPyAxLjAgOiAwLjA7XG4gICAgICBjLmxpZ2h0LnZpc2libGUgPSBpc0xpdDtcbiAgICAgIGMubGlnaHQuaW50ZW5zaXR5ID0gaXNMaXQgPyAxLjI1IDogMDtcbiAgICAgIGMuZmxhbWVPdXRlck1hdC51bmlmb3Jtcy51TGl0LnZhbHVlID0gYy5saXRBbW91bnQ7XG4gICAgICBjLmZsYW1lQ29yZU1hdC51bmlmb3Jtcy51TGl0LnZhbHVlID0gYy5saXRBbW91bnQ7XG4gICAgICBjLmhhbG9NYXQub3BhY2l0eSA9IGlzTGl0ID8gMC40MiA6IDA7XG4gICAgfVxuICB9XG5cbiAgcHJpdmF0ZSBzZXR1cFJlbGljcyhcbiAgICBwZWRlc3RhbFRlbXBsYXRlOiBUSFJFRS5Hcm91cCxcbiAgICBpdGVtczogeyBwcm9wOiBzdHJpbmc7IHNjZW5lOiBUSFJFRS5Hcm91cDsgcG9zOiBUSFJFRS5WZWN0b3IzIH1bXVxuICApOiB2b2lkIHtcbiAgICBjb25zdCBiYXNlUnVuZVRleCA9IGNyZWF0ZVBlZGVzdGFsUnVuZVRleHR1cmUoKTtcbiAgICBjb25zdCBiYXNlUnVuZUdlbyA9IG5ldyBUSFJFRS5QbGFuZUdlb21ldHJ5KDAuOTYsIDAuOTYpO1xuICAgIGJhc2VSdW5lR2VvLnJvdGF0ZVgoLU1hdGguUEkgLyAyKTtcblxuICAgIGNvbnN0IHRvcFJ1bmVHZW8gPSBuZXcgVEhSRUUuUmluZ0dlb21ldHJ5KDAuMTEsIDAuMTY1LCAyNCk7XG4gICAgdG9wUnVuZUdlby5yb3RhdGVYKC1NYXRoLlBJIC8gMik7XG5cbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IGl0ZW1zLmxlbmd0aDsgaSsrKSB7XG4gICAgICBjb25zdCBpdGVtID0gaXRlbXNbaV07XG4gICAgICBjb25zdCBwZWRHcm91cCA9IHBlZGVzdGFsVGVtcGxhdGUuY2xvbmUoKTtcbiAgICAgIHBlZEdyb3VwLnBvc2l0aW9uLmNvcHkoaXRlbS5wb3MpO1xuICAgICAgcGVkR3JvdXAudHJhdmVyc2UoKG9iaikgPT4ge1xuICAgICAgICBpZiAob2JqIGluc3RhbmNlb2YgVEhSRUUuTWVzaCkge1xuICAgICAgICAgIG9iai5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICAgICAgICBvYmoucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgICAgIH1cbiAgICAgIH0pO1xuXG4gICAgICAvLyBHbG93aW5nIGFyY2FuZSBydW5lIHJpbmcgYXJvdW5kIHRoZSBiYXNlIG9mIHRoZSBwZWRlc3RhbFxuICAgICAgY29uc3QgYmFzZVJ1bmVNYXQgPSBuZXcgVEhSRUUuTWVzaEJhc2ljTWF0ZXJpYWwoe1xuICAgICAgICBtYXA6IGJhc2VSdW5lVGV4LFxuICAgICAgICBjb2xvcjogMHg2YjdjZmYsXG4gICAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgICBvcGFjaXR5OiAwLjU2LFxuICAgICAgICBkZXB0aFdyaXRlOiBmYWxzZSxcbiAgICAgICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gICAgICB9KTtcbiAgICAgIGNvbnN0IGJhc2VSdW5lTWVzaCA9IG5ldyBUSFJFRS5NZXNoKGJhc2VSdW5lR2VvLCBiYXNlUnVuZU1hdCk7XG4gICAgICBiYXNlUnVuZU1lc2gucG9zaXRpb24uc2V0KDAsIDAuMDE4LCAwKTtcbiAgICAgIHBlZEdyb3VwLmFkZChiYXNlUnVuZU1lc2gpO1xuXG4gICAgICAvLyBTZWNvbmRhcnkgdG9wIHNpZ2lsIHJpbmcgb24gcGVkZXN0YWwgY2FwXG4gICAgICBjb25zdCB0b3BSdW5lTWF0ID0gbmV3IFRIUkVFLk1lc2hCYXNpY01hdGVyaWFsKHtcbiAgICAgICAgY29sb3I6IDB4N2I2Y2ZmLFxuICAgICAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICAgICAgb3BhY2l0eTogMC4zNCxcbiAgICAgICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgfSk7XG4gICAgICBjb25zdCB0b3BSdW5lTWVzaCA9IG5ldyBUSFJFRS5NZXNoKHRvcFJ1bmVHZW8sIHRvcFJ1bmVNYXQpO1xuICAgICAgdG9wUnVuZU1lc2gucG9zaXRpb24uc2V0KDAsIDAuOTA2LCAwKTtcbiAgICAgIHBlZEdyb3VwLmFkZCh0b3BSdW5lTWVzaCk7XG5cbiAgICAgIGNvbnN0IHJlbGljR3JvdXAgPSBpdGVtLnNjZW5lO1xuICAgICAgcmVsaWNHcm91cC5wb3NpdGlvbi5zZXQoMCwgMC45MDUsIDApO1xuICAgICAgcmVsaWNHcm91cC5yb3RhdGlvbi55ID0gaXRlbS5wb3MueCA8IDAgPyAwLjM4IDogLTAuMzg7XG4gICAgICByZWxpY0dyb3VwLnNjYWxlLnNldFNjYWxhcigwLjAwMSk7XG4gICAgICByZWxpY0dyb3VwLnZpc2libGUgPSBmYWxzZTtcbiAgICAgIHJlbGljR3JvdXAudHJhdmVyc2UoKG9iaikgPT4ge1xuICAgICAgICBpZiAob2JqIGluc3RhbmNlb2YgVEhSRUUuTWVzaCkge1xuICAgICAgICAgIG9iai5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICAgICAgICBvYmoucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgICAgIH1cbiAgICAgIH0pO1xuICAgICAgY29uc3QgZXh0cmFzID0gZW5oYW5jZVJlbGljVmlzdWFscyhpdGVtLnByb3AsIHJlbGljR3JvdXApO1xuICAgICAgcGVkR3JvdXAuYWRkKHJlbGljR3JvdXApO1xuXG4gICAgICBjb25zdCBoaXRNZXNoID0gdGhpcy5yZWdpc3RlckhpdFByb3h5KFxuICAgICAgICBpdGVtLnByb3AsXG4gICAgICAgIG5ldyBUSFJFRS5DeWxpbmRlckdlb21ldHJ5KDAuMjgsIDAuMjgsIDEuNDQsIDEwKSxcbiAgICAgICAgbmV3IFRIUkVFLlZlY3RvcjMoMCwgMC43MiwgMCksXG4gICAgICAgIHBlZEdyb3VwXG4gICAgICApO1xuICAgICAgaGl0TWVzaC51c2VyRGF0YS5yZWxpY0luZGV4ID0gaTtcblxuICAgICAgdGhpcy5zY2VuZS5hZGQocGVkR3JvdXApO1xuICAgICAgdGhpcy5yZWxpY3MucHVzaCh7XG4gICAgICAgIGluZGV4OiBpLFxuICAgICAgICBwcm9wTmFtZTogaXRlbS5wcm9wLFxuICAgICAgICBwZWRlc3RhbEdyb3VwOiBwZWRHcm91cCxcbiAgICAgICAgcmVsaWNHcm91cCxcbiAgICAgICAgYmFzZVJ1bmVNZXNoLFxuICAgICAgICBiYXNlUnVuZU1hdCxcbiAgICAgICAgdG9wUnVuZU1hdCxcbiAgICAgICAgZXh0cmFzLFxuICAgICAgICBoaXRNZXNoLFxuICAgICAgICB1bmxvY2tlZDogZmFsc2UsXG4gICAgICAgIHJldmVhbFByb2dyZXNzOiAwLFxuICAgICAgICBhbmNob3JQb3M6IG5ldyBUSFJFRS5WZWN0b3IzKGl0ZW0ucG9zLngsIDEuMTUsIGl0ZW0ucG9zLnopLFxuICAgICAgfSk7XG4gICAgfVxuICB9XG5cbiAgcHVibGljIHNwYXduV3JhaXRoKGluaXRpYWxQaGFzZT86IG51bWJlcik6IHZvaWQge1xuICAgIGlmICh0aGlzLndyYWl0aHMuZmlsdGVyKCh3KSA9PiAhdy5iYW5pc2hpbmcpLmxlbmd0aCA+PSAzKSByZXR1cm47XG4gICAgY29uc3QgaWQgPSB0aGlzLndyYWl0aElkQ291bnRlcisrO1xuICAgIGNvbnN0IHJvb3QgPSBuZXcgVEhSRUUuR3JvdXAoKTtcbiAgICBjb25zdCBzZWVkID0gaWQgKiAxLjkzO1xuXG4gICAgY29uc3QgY29yZU1hdCA9IGNyZWF0ZVdyYWl0aE1hdGVyaWFsKHRydWUpO1xuICAgIGNvcmVNYXQudW5pZm9ybXMudVNlZWQudmFsdWUgPSBzZWVkO1xuICAgIGNvbnN0IHZlaWxNYXQgPSBjcmVhdGVXcmFpdGhNYXRlcmlhbChmYWxzZSk7XG4gICAgdmVpbE1hdC51bmlmb3Jtcy51U2VlZC52YWx1ZSA9IHNlZWQ7XG5cbiAgICAvLyBHcmFjZWZ1bCBob29kZWQvdGFwZXJlZCBzcGVjdHJhbCBtYW50bGUgdmlhIExhdGhlR2VvbWV0cnlcbiAgICBjb25zdCBtYW50bGVQcm9maWxlOiBUSFJFRS5WZWN0b3IyW10gPSBbXG4gICAgICBuZXcgVEhSRUUuVmVjdG9yMigwLjE1NSwgLTAuMjYpLFxuICAgICAgbmV3IFRIUkVFLlZlY3RvcjIoMC4xMzAsIC0wLjEyKSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IyKDAuMTE4LCAwLjAyKSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IyKDAuMTA1LCAwLjEzKSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IyKDAuMDYyLCAwLjIyKSxcbiAgICAgIG5ldyBUSFJFRS5WZWN0b3IyKDAuMCwgMC4yNSksXG4gICAgXTtcbiAgICBjb25zdCBtYW50bGVHZW8gPSBuZXcgVEhSRUUuTGF0aGVHZW9tZXRyeShtYW50bGVQcm9maWxlLCAyMik7XG4gICAgY29uc3QgbWFudGxlTWVzaCA9IG5ldyBUSFJFRS5NZXNoKG1hbnRsZUdlbywgdmVpbE1hdCk7XG4gICAgcm9vdC5hZGQobWFudGxlTWVzaCk7XG5cbiAgICAvLyBTb2Z0IGlubmVyIHRyYW5zbHVjZW50IHNwZWN0cmFsIHdpc3AgKGJsZW5kcyBzbW9vdGhseSB3aXRob3V0IGhhcnNoIGVkZ2UpXG4gICAgY29uc3QgY29yZUdlbyA9IG5ldyBUSFJFRS5TcGhlcmVHZW9tZXRyeSgwLjA4MiwgMTYsIDEyKTtcbiAgICBjb25zdCBjb3JlTWVzaCA9IG5ldyBUSFJFRS5NZXNoKGNvcmVHZW8sIGNvcmVNYXQpO1xuICAgIGNvcmVNZXNoLnBvc2l0aW9uLnkgPSAwLjA3O1xuICAgIGNvcmVNZXNoLnNjYWxlLnNldCgwLjg1LCAxLjM1LCAwLjg1KTtcbiAgICByb290LmFkZChjb3JlTWVzaCk7XG5cbiAgICAvLyBTdWJ0bGUgZ2xvd2luZyBjeWFuIHNwaXJpdCB3aXNwcy9leWVzXG4gICAgY29uc3Qgd2lzcFRleCA9IGNyZWF0ZVJhZGlhbEdsb3dUZXh0dXJlKCdyZ2JhKDExMCwyNDUsMjU1LDAuNjUpJywgJ3JnYmEoMTMwLDkwLDI1NSwwLjE2KScpO1xuICAgIGNvbnN0IHdpc3BTcHJpdGUgPSBuZXcgVEhSRUUuU3ByaXRlKFxuICAgICAgbmV3IFRIUkVFLlNwcml0ZU1hdGVyaWFsKHtcbiAgICAgICAgbWFwOiB3aXNwVGV4LFxuICAgICAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICAgICAgb3BhY2l0eTogMC4yOCxcbiAgICAgICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgfSlcbiAgICApO1xuICAgIHdpc3BTcHJpdGUucG9zaXRpb24uc2V0KDAsIDAuMDgsIDApO1xuICAgIHdpc3BTcHJpdGUuc2NhbGUuc2V0KDAuMzIsIDAuMzgsIDAuMzIpO1xuICAgIHJvb3QuYWRkKHdpc3BTcHJpdGUpO1xuXG4gICAgLy8gNCBmbG93aW5nIHNwZWN0cmFsIHJpYmJvbiB0ZW5kcmlscyB0cmFpbGluZyBiZW5lYXRoIHRoZSBtYW50bGVcbiAgICBjb25zdCB0ZW5kcmlsR2VvID0gbmV3IFRIUkVFLkN5bGluZGVyR2VvbWV0cnkoMC4wMTYsIDAuMDAyLCAwLjI4LCA4LCA0LCB0cnVlKTtcbiAgICBmb3IgKGxldCB0ID0gMDsgdCA8IDQ7IHQrKykge1xuICAgICAgY29uc3QgYW5nID0gKHQgLyA0KSAqIE1hdGguUEkgKiAyO1xuICAgICAgY29uc3QgdGVuZHJpbCA9IG5ldyBUSFJFRS5NZXNoKHRlbmRyaWxHZW8sIHZlaWxNYXQpO1xuICAgICAgdGVuZHJpbC5wb3NpdGlvbi5zZXQoTWF0aC5jb3MoYW5nKSAqIDAuMDcyLCAtMC4yOCwgTWF0aC5zaW4oYW5nKSAqIDAuMDcyKTtcbiAgICAgIHRlbmRyaWwucm90YXRpb24ueiA9IE1hdGguY29zKGFuZykgKiAwLjE2O1xuICAgICAgdGVuZHJpbC5yb3RhdGlvbi54ID0gTWF0aC5zaW4oYW5nKSAqIDAuMTY7XG4gICAgICByb290LmFkZCh0ZW5kcmlsKTtcbiAgICB9XG5cbiAgICBjb25zdCBoaXRHZW8gPSBuZXcgVEhSRUUuU3BoZXJlR2VvbWV0cnkoMC4zMiwgMTAsIDgpO1xuICAgIGNvbnN0IGhpdE1lc2ggPSBuZXcgVEhSRUUuTWVzaChoaXRHZW8sIG5ldyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCh7IHZpc2libGU6IGZhbHNlIH0pKTtcbiAgICBoaXRNZXNoLnVzZXJEYXRhLndyYWl0aElkID0gaWQ7XG4gICAgcm9vdC5hZGQoaGl0TWVzaCk7XG4gICAgdGhpcy5pbnRlcmFjdGl2ZUhpdHMucHVzaChoaXRNZXNoKTtcblxuICAgIGNvbnN0IGVudHJ5OiBXcmFpdGhFbnRyeSA9IHtcbiAgICAgIGlkLFxuICAgICAgcm9vdCxcbiAgICAgIGNvcmVNYXQsXG4gICAgICB2ZWlsTWF0LFxuICAgICAgaGl0TWVzaCxcbiAgICAgIHBoYXNlT2Zmc2V0OiBpbml0aWFsUGhhc2UgPz8gTWF0aC5yYW5kb20oKSAqIE1hdGguUEkgKiAyLFxuICAgICAgYWdlOiAwLFxuICAgICAgb3JiaXRSYWRpdXNYOiAxLjE1ICsgKGlkICUgMikgKiAwLjM1ICsgTWF0aC5yYW5kb20oKSAqIDAuMixcbiAgICAgIG9yYml0UmFkaXVzWjogMC40MiArIE1hdGgucmFuZG9tKCkgKiAwLjM1LFxuICAgICAgYmFzZVk6IDEuNzIgKyAoaWQgJSAyKSAqIDAuMjYsXG4gICAgICBzcGVlZDogMC40NiArIChpZCAlIDIpICogMC4xMixcbiAgICAgIHRyYWlsVGltZXI6IDAsXG4gICAgICBiYW5pc2hpbmc6IGZhbHNlLFxuICAgICAgYmFuaXNoVGltZXI6IDAsXG4gICAgfTtcblxuICAgIHRoaXMudXBkYXRlV3JhaXRoUG9zaXRpb24oZW50cnkpO1xuICAgIHRoaXMuc2NlbmUuYWRkKHJvb3QpO1xuICAgIHRoaXMud3JhaXRocy5wdXNoKGVudHJ5KTtcbiAgfVxuXG4gIHByaXZhdGUgdXBkYXRlV3JhaXRoUG9zaXRpb24odzogV3JhaXRoRW50cnkpOiB2b2lkIHtcbiAgICBjb25zdCB0ID0gdy5hZ2UgKiB3LnNwZWVkICsgdy5waGFzZU9mZnNldDtcbiAgICBjb25zdCB4ID0gTWF0aC5zaW4odCkgKiB3Lm9yYml0UmFkaXVzWDtcbiAgICBjb25zdCB6ID0gMC4wNSArIE1hdGguc2luKHQgKiAyLjApICogdy5vcmJpdFJhZGl1c1o7XG4gICAgY29uc3QgeSA9IHcuYmFzZVkgKyBNYXRoLnNpbih3LmFnZSAqIDIuMSArIHcucGhhc2VPZmZzZXQpICogMC4xMztcbiAgICB3LnJvb3QucG9zaXRpb24uc2V0KHgsIHksIHopO1xuICAgIHcucm9vdC5yb3RhdGlvbi55ID0gTWF0aC5hdGFuMihNYXRoLmNvcyh0KSAqIHcub3JiaXRSYWRpdXNYLCBNYXRoLmNvcyh0ICogMi4wKSAqIHcub3JiaXRSYWRpdXNaICogMi4wKTtcbiAgfVxuXG4gIHByaXZhdGUgZW1pdFBhcnRpY2xlQnVyc3QoXG4gICAgb3JpZ2luOiBUSFJFRS5WZWN0b3IzLFxuICAgIGNvbG9yczogbnVtYmVyW10sXG4gICAgY291bnQ6IG51bWJlcixcbiAgICBzcGVlZFJhbmdlOiBbbnVtYmVyLCBudW1iZXJdLFxuICAgIGdyYXZpdHkgPSAxLjEsXG4gICAgbGlmZVJhbmdlOiBbbnVtYmVyLCBudW1iZXJdID0gWzAuNjUsIDEuMTVdLFxuICAgIHNpemVSYW5nZTogW251bWJlciwgbnVtYmVyXSA9IFswLjA4LCAwLjE3XVxuICApOiB2b2lkIHtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IGNvdW50OyBpKyspIHtcbiAgICAgIGlmICh0aGlzLmJ1cnN0UGFydGljbGVzLmxlbmd0aCA+PSB0aGlzLm1heEJ1cnN0UGFydGljbGVzKSB7XG4gICAgICAgIHRoaXMuYnVyc3RQYXJ0aWNsZXMuc2hpZnQoKTtcbiAgICAgIH1cbiAgICAgIGNvbnN0IHRoZXRhID0gTWF0aC5yYW5kb20oKSAqIE1hdGguUEkgKiAyO1xuICAgICAgY29uc3QgcGhpID0gTWF0aC5hY29zKDIgKiBNYXRoLnJhbmRvbSgpIC0gMSk7XG4gICAgICBjb25zdCBzcGQgPSBzcGVlZFJhbmdlWzBdICsgTWF0aC5yYW5kb20oKSAqIChzcGVlZFJhbmdlWzFdIC0gc3BlZWRSYW5nZVswXSk7XG4gICAgICBjb25zdCB2ZWwgPSBuZXcgVEhSRUUuVmVjdG9yMyhcbiAgICAgICAgTWF0aC5zaW4ocGhpKSAqIE1hdGguY29zKHRoZXRhKSAqIHNwZCxcbiAgICAgICAgTWF0aC5hYnMoTWF0aC5jb3MocGhpKSkgKiBzcGQgKiAwLjg1ICsgKGdyYXZpdHkgPiAwID8gMC40MiA6IDAuMDUpLFxuICAgICAgICBNYXRoLnNpbihwaGkpICogTWF0aC5zaW4odGhldGEpICogc3BkXG4gICAgICApO1xuICAgICAgY29uc3QgaGV4ID0gY29sb3JzW2kgJSBjb2xvcnMubGVuZ3RoXTtcbiAgICAgIHRoaXMuYnVyc3RQYXJ0aWNsZXMucHVzaCh7XG4gICAgICAgIHBvczogb3JpZ2luLmNsb25lKCksXG4gICAgICAgIHZlbCxcbiAgICAgICAgY29sb3I6IG5ldyBUSFJFRS5Db2xvcihoZXgpLFxuICAgICAgICBsaWZlOiAwLFxuICAgICAgICBtYXhMaWZlOiBsaWZlUmFuZ2VbMF0gKyBNYXRoLnJhbmRvbSgpICogKGxpZmVSYW5nZVsxXSAtIGxpZmVSYW5nZVswXSksXG4gICAgICAgIHNpemU6IHNpemVSYW5nZVswXSArIE1hdGgucmFuZG9tKCkgKiAoc2l6ZVJhbmdlWzFdIC0gc2l6ZVJhbmdlWzBdKSxcbiAgICAgICAgZ3Jhdml0eSxcbiAgICAgIH0pO1xuICAgIH1cbiAgfVxuXG4gIHB1YmxpYyBzZXRDYW5kbGVzTGl0KGNvdW50OiBudW1iZXIpOiB2b2lkIHtcbiAgICBjb25zdCBjbGFtcGVkID0gTWF0aC5tYXgoMCwgTWF0aC5taW4oNywgTWF0aC5yb3VuZChjb3VudCkpKTtcbiAgICBjb25zdCBwcmV2ID0gdGhpcy5jYW5kbGVzTGl0Q291bnQ7XG4gICAgdGhpcy5jYW5kbGVzTGl0Q291bnQgPSBjbGFtcGVkO1xuICAgIGNvbnN0IGFjdGl2ZVNldCA9IG5ldyBTZXQoQ0FORExFX0xJR0hUX09SREVSLnNsaWNlKDAsIGNsYW1wZWQpKTtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IHRoaXMuY2FuZGxlcy5sZW5ndGg7IGkrKykge1xuICAgICAgY29uc3Qgc2hvdWxkTGl0ID0gYWN0aXZlU2V0LmhhcyhpKTtcbiAgICAgIGlmIChzaG91bGRMaXQgJiYgIXRoaXMuY2FuZGxlc1tpXS5saXQpIHtcbiAgICAgICAgdGhpcy5jYW5kbGVzW2ldLmZsYXJlID0gMS4wO1xuICAgICAgICBjb25zdCBwID0gbmV3IFRIUkVFLlZlY3RvcjMoKTtcbiAgICAgICAgdGhpcy5jYW5kbGVzW2ldLmZsYW1lTWVzaC5nZXRXb3JsZFBvc2l0aW9uKHApO1xuICAgICAgICB0aGlzLmVtaXRQYXJ0aWNsZUJ1cnN0KHAsIFsweGZmZDI2YSwgMHhjMzZlZmYsIDB4ZmY5ZTNiXSwgMTIsIFswLjI1LCAwLjc1XSk7XG4gICAgICB9XG4gICAgICB0aGlzLmNhbmRsZXNbaV0ubGl0ID0gc2hvdWxkTGl0O1xuICAgIH1cbiAgICBpZiAoY2xhbXBlZCA+IHByZXYpIHtcbiAgICAgIHRoaXMuYXVkaW8ucGxheSgnY2FuZGxlX2lnbml0ZScsIDAuNDUpO1xuICAgIH1cbiAgfVxuXG4gIHB1YmxpYyBzZXRQaGFzZShwaGFzZTogUGhhc2VNb2RlKTogdm9pZCB7XG4gICAgaWYgKHBoYXNlICE9PSAnaWRsZScgJiYgcGhhc2UgIT09ICdmb2N1cycgJiYgcGhhc2UgIT09ICdicmVhaycpIHJldHVybjtcbiAgICBpZiAodGhpcy5waGFzZSAhPT0gcGhhc2UpIHtcbiAgICAgIHRoaXMucGhhc2UgPSBwaGFzZTtcbiAgICAgIHRoaXMuYXN0cm9sYWJlUHVsc2UgPSAxLjA7XG4gICAgICB0aGlzLmF1ZGlvLnBsYXkoJ3BoYXNlX3NoaWZ0JywgMC40Mik7XG4gICAgfVxuICB9XG5cbiAgcHVibGljIHNldFJlbGljc1VubG9ja2VkKGNvdW50OiBudW1iZXIpOiB2b2lkIHtcbiAgICBjb25zdCBjbGFtcGVkID0gTWF0aC5tYXgoMCwgTWF0aC5taW4oNCwgTWF0aC5yb3VuZChjb3VudCkpKTtcbiAgICBjb25zdCBwcmV2ID0gdGhpcy5yZWxpY3NVbmxvY2tlZENvdW50O1xuICAgIHRoaXMucmVsaWNzVW5sb2NrZWRDb3VudCA9IGNsYW1wZWQ7XG5cbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IHRoaXMucmVsaWNzLmxlbmd0aDsgaSsrKSB7XG4gICAgICBjb25zdCBzaG91bGRVbmxvY2sgPSBpIDwgY2xhbXBlZDtcbiAgICAgIGNvbnN0IHJlbGljID0gdGhpcy5yZWxpY3NbaV07XG4gICAgICBpZiAoc2hvdWxkVW5sb2NrICYmICFyZWxpYy51bmxvY2tlZCkge1xuICAgICAgICByZWxpYy51bmxvY2tlZCA9IHRydWU7XG4gICAgICAgIGlmIChyZWxpYy5yZWxpY0dyb3VwKSB7XG4gICAgICAgICAgcmVsaWMucmVsaWNHcm91cC52aXNpYmxlID0gdHJ1ZTtcbiAgICAgICAgfVxuICAgICAgICB0aGlzLmVtaXRQYXJ0aWNsZUJ1cnN0KHJlbGljLmFuY2hvclBvcywgWzB4ZmZkODZiLCAweGE4NmJmZiwgMHg0ZGYwZmZdLCAzNiwgWzAuNDUsIDEuNTVdKTtcbiAgICAgIH0gZWxzZSBpZiAoIXNob3VsZFVubG9jayAmJiByZWxpYy51bmxvY2tlZCkge1xuICAgICAgICByZWxpYy51bmxvY2tlZCA9IGZhbHNlO1xuICAgICAgfVxuICAgIH1cblxuICAgIGlmIChjbGFtcGVkID4gcHJldikge1xuICAgICAgdGhpcy5hdWRpby5wbGF5KCdyZWxpY191bmxvY2snLCAwLjU1KTtcbiAgICB9XG4gIH1cblxuICBwdWJsaWMgYmFuaXNoV3JhaXRoKHdyYWl0aDogV3JhaXRoRW50cnkpOiB2b2lkIHtcbiAgICBpZiAod3JhaXRoLmJhbmlzaGluZykgcmV0dXJuO1xuICAgIHdyYWl0aC5iYW5pc2hpbmcgPSB0cnVlO1xuICAgIHdyYWl0aC5iYW5pc2hUaW1lciA9IDA7XG4gICAgdGhpcy53cmFpdGhzQmFuaXNoZWQgKz0gMTtcblxuICAgIGNvbnN0IHdvcmxkUG9zID0gd3JhaXRoLnJvb3QucG9zaXRpb24uY2xvbmUoKTtcbiAgICAvLyBEcmFtYXRpYyBnb2xkZW4gc3BhcmsgYnVyc3RcbiAgICB0aGlzLmVtaXRQYXJ0aWNsZUJ1cnN0KFxuICAgICAgd29ybGRQb3MsXG4gICAgICBbMHhmZmU4NzgsIDB4ZmZiZTMwLCAweGZmZjhjYywgMHhmZjlkMjRdLFxuICAgICAgNjUsXG4gICAgICBbMC44NSwgMi42XSxcbiAgICAgIDAuODUsXG4gICAgICBbMC43LCAxLjNdLFxuICAgICAgWzAuMTAsIDAuMjJdXG4gICAgKTtcbiAgICB0aGlzLmF1ZGlvLnBsYXkoJ3dyYWl0aF9iYW5pc2gnLCAwLjY1KTtcblxuICAgIGNvbnN0IGlkeCA9IHRoaXMuaW50ZXJhY3RpdmVIaXRzLmluZGV4T2Yod3JhaXRoLmhpdE1lc2gpO1xuICAgIGlmIChpZHggPj0gMCkgdGhpcy5pbnRlcmFjdGl2ZUhpdHMuc3BsaWNlKGlkeCwgMSk7XG5cbiAgICBzZW5kU2FuY3R1bUV2ZW50KHsgdHlwZTogJ1NBTkNUVU1fM0RfRVZFTlQnLCBldmVudDogJ1dSQUlUSF9CQU5JU0hFRCcgfSk7XG4gIH1cblxuICBwdWJsaWMgYmFuaXNoTmVhcmVzdFdyYWl0aCgpOiBib29sZWFuIHtcbiAgICBjb25zdCBhY3RpdmUgPSB0aGlzLndyYWl0aHMuZmluZCgodykgPT4gIXcuYmFuaXNoaW5nKTtcbiAgICBpZiAoIWFjdGl2ZSkgcmV0dXJuIGZhbHNlO1xuICAgIHRoaXMuYmFuaXNoV3JhaXRoKGFjdGl2ZSk7XG4gICAgcmV0dXJuIHRydWU7XG4gIH1cblxuICBwdWJsaWMgY2xpY2tQcm9wKHByb3BOYW1lOiBzdHJpbmcpOiBib29sZWFuIHtcbiAgICBpZiAocHJvcE5hbWUuc3RhcnRzV2l0aCgnY2FuZGxlc3RpY2tfJykpIHtcbiAgICAgIGNvbnN0IGlkeCA9IHBhcnNlSW50KHByb3BOYW1lLnJlcGxhY2UoJ2NhbmRsZXN0aWNrXycsICcnKSwgMTApIC0gMTtcbiAgICAgIGNvbnN0IGNhbmRsZSA9IHRoaXMuY2FuZGxlc1tpZHhdO1xuICAgICAgaWYgKCFjYW5kbGUpIHJldHVybiBmYWxzZTtcbiAgICAgIHRoaXMuaGFuZGxlUHJvcEFjdGl2YXRpb24ocHJvcE5hbWUsIGNhbmRsZS5oaXRNZXNoKTtcbiAgICAgIHJldHVybiB0cnVlO1xuICAgIH1cbiAgICBjb25zdCBoaXQgPSB0aGlzLmludGVyYWN0aXZlSGl0cy5maW5kKChoKSA9PiBoLnVzZXJEYXRhLnByb3BOYW1lID09PSBwcm9wTmFtZSk7XG4gICAgaWYgKCFoaXQpIHJldHVybiBmYWxzZTtcbiAgICB0aGlzLmhhbmRsZVByb3BBY3RpdmF0aW9uKHByb3BOYW1lLCBoaXQpO1xuICAgIHJldHVybiB0cnVlO1xuICB9XG5cbiAgcHJpdmF0ZSBoYW5kbGVQcm9wQWN0aXZhdGlvbihwcm9wTmFtZTogc3RyaW5nLCBoaXRNZXNoOiBUSFJFRS5PYmplY3QzRCk6IHZvaWQge1xuICAgIHRoaXMubGFzdFByb3BDbGlja2VkID0gcHJvcE5hbWU7XG5cbiAgICBpZiAocHJvcE5hbWUuc3RhcnRzV2l0aCgnY2FuZGxlc3RpY2tfJykpIHtcbiAgICAgIGNvbnN0IGlkeCA9IGhpdE1lc2gudXNlckRhdGEuY2FuZGxlSW5kZXggYXMgbnVtYmVyO1xuICAgICAgY29uc3QgY2FuZGxlID0gdGhpcy5jYW5kbGVzW2lkeF07XG4gICAgICBpZiAoY2FuZGxlKSB7XG4gICAgICAgIGlmICghdGhpcy5ob3N0Q29udHJvbGxlZCkge1xuICAgICAgICAgIGNhbmRsZS5saXQgPSAhY2FuZGxlLmxpdDtcbiAgICAgICAgICB0aGlzLmNhbmRsZXNMaXRDb3VudCA9IHRoaXMuY2FuZGxlcy5maWx0ZXIoKGMpID0+IGMubGl0KS5sZW5ndGg7XG4gICAgICAgICAgaWYgKGNhbmRsZS5saXQpIHtcbiAgICAgICAgICAgIGNhbmRsZS5mbGFyZSA9IDEuMDtcbiAgICAgICAgICAgIGNvbnN0IHAgPSBuZXcgVEhSRUUuVmVjdG9yMygpO1xuICAgICAgICAgICAgY2FuZGxlLmZsYW1lTWVzaC5nZXRXb3JsZFBvc2l0aW9uKHApO1xuICAgICAgICAgICAgdGhpcy5lbWl0UGFydGljbGVCdXJzdChwLCBbMHhmZmQyNmEsIDB4YzM2ZWZmLCAweGZmOWUzYl0sIDE0LCBbMC4zLCAwLjg1XSk7XG4gICAgICAgICAgICB0aGlzLmF1ZGlvLnBsYXkoJ2NhbmRsZV9pZ25pdGUnLCAwLjU1KTtcbiAgICAgICAgICB9IGVsc2Uge1xuICAgICAgICAgICAgdGhpcy5hdWRpby5wbGF5KCdwcm9wX2NoaW1lJywgMC4zNSk7XG4gICAgICAgICAgfVxuICAgICAgICB9IGVsc2Uge1xuICAgICAgICAgIGNhbmRsZS5mbGFyZSA9IDEuMDtcbiAgICAgICAgICB0aGlzLmF1ZGlvLnBsYXkoJ3Byb3BfY2hpbWUnLCAwLjQpO1xuICAgICAgICB9XG4gICAgICB9XG4gICAgfSBlbHNlIGlmIChwcm9wTmFtZSA9PT0gJ2FzdHJvbGFiZScpIHtcbiAgICAgIHRoaXMuYXN0cm9sYWJlUHVsc2UgPSAxLjA7XG4gICAgICB0aGlzLmVtaXRQYXJ0aWNsZUJ1cnN0KHRoaXMuYXN0cm9sYWJlR3JvdXAucG9zaXRpb24sIFsweGZmZTA3NCwgMHg3NmZmYmUsIDB4YzA4MmZmXSwgMjQsIFswLjM1LCAxLjFdKTtcbiAgICAgIGlmICghdGhpcy5ob3N0Q29udHJvbGxlZCkge1xuICAgICAgICBjb25zdCBvcmRlcjogUGhhc2VNb2RlW10gPSBbJ2lkbGUnLCAnZm9jdXMnLCAnYnJlYWsnXTtcbiAgICAgICAgY29uc3QgbmV4dCA9IG9yZGVyWyhvcmRlci5pbmRleE9mKHRoaXMucGhhc2UpICsgMSkgJSBvcmRlci5sZW5ndGhdO1xuICAgICAgICB0aGlzLnNldFBoYXNlKG5leHQpO1xuICAgICAgfSBlbHNlIHtcbiAgICAgICAgdGhpcy5hdWRpby5wbGF5KCdwcm9wX2NoaW1lJywgMC41KTtcbiAgICAgIH1cbiAgICB9IGVsc2UgaWYgKHByb3BOYW1lLnN0YXJ0c1dpdGgoJ3JlbGljXycpKSB7XG4gICAgICBjb25zdCBpZHggPSBoaXRNZXNoLnVzZXJEYXRhLnJlbGljSW5kZXggYXMgbnVtYmVyO1xuICAgICAgY29uc3QgcmVsaWMgPSB0aGlzLnJlbGljc1tpZHhdO1xuICAgICAgaWYgKHJlbGljKSB7XG4gICAgICAgIGlmICghcmVsaWMudW5sb2NrZWQgJiYgIXRoaXMuaG9zdENvbnRyb2xsZWQpIHtcbiAgICAgICAgICByZWxpYy51bmxvY2tlZCA9IHRydWU7XG4gICAgICAgICAgaWYgKHJlbGljLnJlbGljR3JvdXApIHJlbGljLnJlbGljR3JvdXAudmlzaWJsZSA9IHRydWU7XG4gICAgICAgICAgdGhpcy5yZWxpY3NVbmxvY2tlZENvdW50ID0gdGhpcy5yZWxpY3MuZmlsdGVyKChyKSA9PiByLnVubG9ja2VkKS5sZW5ndGg7XG4gICAgICAgICAgdGhpcy5lbWl0UGFydGljbGVCdXJzdChyZWxpYy5hbmNob3JQb3MsIFsweGZmZDg2YiwgMHhhODZiZmYsIDB4NGRmMGZmXSwgMzgsIFswLjQ1LCAxLjZdKTtcbiAgICAgICAgICB0aGlzLmF1ZGlvLnBsYXkoJ3JlbGljX3VubG9jaycsIDAuNik7XG4gICAgICAgIH0gZWxzZSB7XG4gICAgICAgICAgdGhpcy5lbWl0UGFydGljbGVCdXJzdChyZWxpYy5hbmNob3JQb3MsIFsweGZmZTM4YSwgMHg4ZWY3ZmZdLCAxNiwgWzAuMjUsIDAuODVdKTtcbiAgICAgICAgICB0aGlzLmF1ZGlvLnBsYXkoJ3Byb3BfY2hpbWUnLCAwLjQ1KTtcbiAgICAgICAgfVxuICAgICAgfVxuICAgIH0gZWxzZSBpZiAocHJvcE5hbWUgPT09ICdncmltb2lyZScpIHtcbiAgICAgIGNvbnN0IHdvcmxkUG9zID0gbmV3IFRIUkVFLlZlY3RvcjMoKTtcbiAgICAgIGhpdE1lc2guZ2V0V29ybGRQb3NpdGlvbih3b3JsZFBvcyk7XG4gICAgICB0aGlzLmVtaXRQYXJ0aWNsZUJ1cnN0KHdvcmxkUG9zLmFkZChuZXcgVEhSRUUuVmVjdG9yMygwLCAwLjA4LCAwKSksIFsweGZmZTI3YSwgMHhmZmI4MzgsIDB4ZmZmNWMwXSwgMjIsIFswLjI1LCAwLjhdKTtcbiAgICAgIHRoaXMuYXVkaW8ucGxheSgncHJvcF9jaGltZScsIDAuNDUpO1xuICAgIH0gZWxzZSB7XG4gICAgICBjb25zdCB3b3JsZFBvcyA9IG5ldyBUSFJFRS5WZWN0b3IzKCk7XG4gICAgICBoaXRNZXNoLmdldFdvcmxkUG9zaXRpb24od29ybGRQb3MpO1xuICAgICAgdGhpcy5lbWl0UGFydGljbGVCdXJzdCh3b3JsZFBvcywgWzB4ZmZkNDc4LCAweDk5YjhmZl0sIDEwLCBbMC4yLCAwLjZdKTtcbiAgICAgIHRoaXMuYXVkaW8ucGxheSgncHJvcF9jaGltZScsIDAuMzUpO1xuICAgIH1cblxuICAgIHNlbmRTYW5jdHVtRXZlbnQoeyB0eXBlOiAnU0FOQ1RVTV8zRF9FVkVOVCcsIGV2ZW50OiAnUFJPUF9DTElDS0VEJywgcHJvcDogcHJvcE5hbWUgfSk7XG4gIH1cblxuICBwcml2YXRlIGhhbmRsZU1lc3NhZ2UoZXY6IE1lc3NhZ2VFdmVudCk6IHZvaWQge1xuICAgIGNvbnN0IGRhdGEgPSBldi5kYXRhIGFzIFNhbmN0dW1DbWRQYXlsb2FkIHwgbnVsbDtcbiAgICBpZiAoIWRhdGEgfHwgdHlwZW9mIGRhdGEgIT09ICdvYmplY3QnIHx8IGRhdGEudHlwZSAhPT0gJ1NBTkNUVU1fQ01EJykgcmV0dXJuO1xuXG4gICAgdGhpcy5ob3N0Q29udHJvbGxlZCA9IHRydWU7XG5cbiAgICBpZiAodHlwZW9mIGRhdGEuY2FuZGxlc0xpdCA9PT0gJ251bWJlcicpIHtcbiAgICAgIHRoaXMuc2V0Q2FuZGxlc0xpdChkYXRhLmNhbmRsZXNMaXQpO1xuICAgIH1cbiAgICBpZiAoZGF0YS5waGFzZSA9PT0gJ2lkbGUnIHx8IGRhdGEucGhhc2UgPT09ICdmb2N1cycgfHwgZGF0YS5waGFzZSA9PT0gJ2JyZWFrJykge1xuICAgICAgdGhpcy5zZXRQaGFzZShkYXRhLnBoYXNlKTtcbiAgICB9XG4gICAgaWYgKHR5cGVvZiBkYXRhLnJlbGljc1VubG9ja2VkID09PSAnbnVtYmVyJykge1xuICAgICAgdGhpcy5zZXRSZWxpY3NVbmxvY2tlZChkYXRhLnJlbGljc1VubG9ja2VkKTtcbiAgICB9XG4gICAgaWYgKGRhdGEuc3Bhd25XcmFpdGgpIHtcbiAgICAgIHRoaXMuc3Bhd25XcmFpdGgoKTtcbiAgICB9XG4gIH1cblxuICBwcml2YXRlIGhhbmRsZVBvaW50ZXJEb3duKGU6IFBvaW50ZXJFdmVudCk6IHZvaWQge1xuICAgIHRoaXMuYXVkaW8udW5sb2NrQW5kU3RhcnQoKTtcbiAgICB0aGlzLnBvaW50ZXJJc0Rvd24gPSB0cnVlO1xuICAgIHRoaXMucG9pbnRlckRvd25Qb3Muc2V0KGUuY2xpZW50WCwgZS5jbGllbnRZKTtcbiAgfVxuXG4gIHByaXZhdGUgaGFuZGxlUG9pbnRlck1vdmUoZTogUG9pbnRlckV2ZW50KTogdm9pZCB7XG4gICAgY29uc3QgcmVjdCA9IHRoaXMuY2FudmFzLmdldEJvdW5kaW5nQ2xpZW50UmVjdCgpO1xuICAgIHRoaXMucG9pbnRlck5kYy5zZXQoXG4gICAgICAoKGUuY2xpZW50WCAtIHJlY3QubGVmdCkgLyBNYXRoLm1heCgxLCByZWN0LndpZHRoKSkgKiAyIC0gMSxcbiAgICAgIC0oKGUuY2xpZW50WSAtIHJlY3QudG9wKSAvIE1hdGgubWF4KDEsIHJlY3QuaGVpZ2h0KSkgKiAyICsgMVxuICAgICk7XG5cbiAgICBpZiAodGhpcy5wb2ludGVySXNEb3duKSByZXR1cm47XG5cbiAgICB0aGlzLnJheWNhc3Rlci5zZXRGcm9tQ2FtZXJhKHRoaXMucG9pbnRlck5kYywgdGhpcy5jYW1lcmEpO1xuICAgIGNvbnN0IGhpdHMgPSB0aGlzLnJheWNhc3Rlci5pbnRlcnNlY3RPYmplY3RzKHRoaXMuaW50ZXJhY3RpdmVIaXRzLCBmYWxzZSk7XG4gICAgdGhpcy5ob3ZlcmVkSGl0ID0gaGl0cy5sZW5ndGggPiAwID8gaGl0c1swXS5vYmplY3QgOiBudWxsO1xuICAgIHRoaXMuY2FudmFzLnN0eWxlLmN1cnNvciA9IHRoaXMuaG92ZXJlZEhpdCA/ICdwb2ludGVyJyA6ICdncmFiJztcbiAgfVxuXG4gIHByaXZhdGUgaGFuZGxlUG9pbnRlclVwKGU6IFBvaW50ZXJFdmVudCk6IHZvaWQge1xuICAgIGlmICghdGhpcy5wb2ludGVySXNEb3duKSByZXR1cm47XG4gICAgdGhpcy5wb2ludGVySXNEb3duID0gZmFsc2U7XG5cbiAgICBjb25zdCBkeCA9IGUuY2xpZW50WCAtIHRoaXMucG9pbnRlckRvd25Qb3MueDtcbiAgICBjb25zdCBkeSA9IGUuY2xpZW50WSAtIHRoaXMucG9pbnRlckRvd25Qb3MueTtcbiAgICBpZiAoZHggKiBkeCArIGR5ICogZHkgPiAzNikgcmV0dXJuO1xuXG4gICAgY29uc3QgcmVjdCA9IHRoaXMuY2FudmFzLmdldEJvdW5kaW5nQ2xpZW50UmVjdCgpO1xuICAgIHRoaXMucG9pbnRlck5kYy5zZXQoXG4gICAgICAoKGUuY2xpZW50WCAtIHJlY3QubGVmdCkgLyBNYXRoLm1heCgxLCByZWN0LndpZHRoKSkgKiAyIC0gMSxcbiAgICAgIC0oKGUuY2xpZW50WSAtIHJlY3QudG9wKSAvIE1hdGgubWF4KDEsIHJlY3QuaGVpZ2h0KSkgKiAyICsgMVxuICAgICk7XG5cbiAgICB0aGlzLnJheWNhc3Rlci5zZXRGcm9tQ2FtZXJhKHRoaXMucG9pbnRlck5kYywgdGhpcy5jYW1lcmEpO1xuICAgIGNvbnN0IGhpdHMgPSB0aGlzLnJheWNhc3Rlci5pbnRlcnNlY3RPYmplY3RzKHRoaXMuaW50ZXJhY3RpdmVIaXRzLCBmYWxzZSk7XG4gICAgaWYgKGhpdHMubGVuZ3RoID09PSAwKSByZXR1cm47XG5cbiAgICBjb25zdCBoaXRPYmogPSBoaXRzWzBdLm9iamVjdDtcbiAgICBpZiAodHlwZW9mIGhpdE9iai51c2VyRGF0YS53cmFpdGhJZCA9PT0gJ251bWJlcicpIHtcbiAgICAgIGNvbnN0IHdyYWl0aCA9IHRoaXMud3JhaXRocy5maW5kKCh3KSA9PiB3LmlkID09PSBoaXRPYmoudXNlckRhdGEud3JhaXRoSWQpO1xuICAgICAgaWYgKHdyYWl0aCkge1xuICAgICAgICB0aGlzLmJhbmlzaFdyYWl0aCh3cmFpdGgpO1xuICAgICAgfVxuICAgICAgcmV0dXJuO1xuICAgIH1cblxuICAgIGNvbnN0IHByb3BOYW1lID0gaGl0T2JqLnVzZXJEYXRhLnByb3BOYW1lIGFzIHN0cmluZyB8IHVuZGVmaW5lZDtcbiAgICBpZiAocHJvcE5hbWUpIHtcbiAgICAgIHRoaXMuaGFuZGxlUHJvcEFjdGl2YXRpb24ocHJvcE5hbWUsIGhpdE9iaik7XG4gICAgfVxuICB9XG5cbiAgcHJpdmF0ZSBoYW5kbGVSZXNpemUoKTogdm9pZCB7XG4gICAgY29uc3QgdyA9IE1hdGgubWF4KDEsIHdpbmRvdy5pbm5lcldpZHRoKTtcbiAgICBjb25zdCBoID0gTWF0aC5tYXgoMSwgd2luZG93LmlubmVySGVpZ2h0KTtcbiAgICB0aGlzLmNhbWVyYS5hc3BlY3QgPSB3IC8gaDtcbiAgICBpZiAodGhpcy5jYW1lcmEuYXNwZWN0IDwgMS4wKSB7XG4gICAgICB0aGlzLmNhbWVyYS5mb3YgPSBNYXRoLm1pbig1OCwgNDMgLyBNYXRoLm1heCgwLjY4LCB0aGlzLmNhbWVyYS5hc3BlY3QpKTtcbiAgICB9IGVsc2Uge1xuICAgICAgdGhpcy5jYW1lcmEuZm92ID0gNDM7XG4gICAgfVxuICAgIHRoaXMuY2FtZXJhLnVwZGF0ZVByb2plY3Rpb25NYXRyaXgoKTtcbiAgICB0aGlzLnJlbmRlcmVyLnNldFNpemUodywgaCwgZmFsc2UpO1xuICAgIHRoaXMuY29tcG9zZXIuc2V0U2l6ZSh3LCBoKTtcbiAgICB0aGlzLmJsb29tUGFzcy5yZXNvbHV0aW9uLnNldCh3LCBoKTtcbiAgICBjb25zdCBwciA9IE1hdGgubWluKHdpbmRvdy5kZXZpY2VQaXhlbFJhdGlvIHx8IDEsIDIpO1xuICAgIHRoaXMuZHVzdE1hdC51bmlmb3Jtcy51UGl4ZWxSYXRpby52YWx1ZSA9IHByO1xuICAgIGlmICh0aGlzLmdyaW1vaXJlKSB7XG4gICAgICB0aGlzLmdyaW1vaXJlLm1vdGVNYXQudW5pZm9ybXMudVBpeGVsUmF0aW8udmFsdWUgPSBwcjtcbiAgICB9XG4gIH1cblxuICBwcml2YXRlIHBvbGxHYW1lcGFkKGR0OiBudW1iZXIpOiB2b2lkIHtcbiAgICBpZiAoIW5hdmlnYXRvci5nZXRHYW1lcGFkcykgcmV0dXJuO1xuICAgIGNvbnN0IHBhZHMgPSBuYXZpZ2F0b3IuZ2V0R2FtZXBhZHMoKTtcbiAgICBjb25zdCBwYWQgPSBwYWRzPy5bMF07XG4gICAgaWYgKCFwYWQpIHJldHVybjtcbiAgICBjb25zdCBheDAgPSBNYXRoLmFicyhwYWQuYXhlc1swXSA/PyAwKSA+IDAuMTQgPyBwYWQuYXhlc1swXSA6IDA7XG4gICAgY29uc3QgYXgxID0gTWF0aC5hYnMocGFkLmF4ZXNbMV0gPz8gMCkgPiAwLjE0ID8gcGFkLmF4ZXNbMV0gOiAwO1xuICAgIGlmIChheDAgIT09IDAgfHwgYXgxICE9PSAwKSB7XG4gICAgICBjb25zdCBvZmZzZXQgPSB0aGlzLmNhbWVyYS5wb3NpdGlvbi5jbG9uZSgpLnN1Yih0aGlzLmNvbnRyb2xzLnRhcmdldCk7XG4gICAgICBjb25zdCBzcGggPSBuZXcgVEhSRUUuU3BoZXJpY2FsKCkuc2V0RnJvbVZlY3RvcjMob2Zmc2V0KTtcbiAgICAgIHNwaC50aGV0YSA9IFRIUkVFLk1hdGhVdGlscy5jbGFtcChcbiAgICAgICAgc3BoLnRoZXRhIC0gYXgwICogZHQgKiAxLjQsXG4gICAgICAgIHRoaXMuY29udHJvbHMubWluQXppbXV0aEFuZ2xlLFxuICAgICAgICB0aGlzLmNvbnRyb2xzLm1heEF6aW11dGhBbmdsZVxuICAgICAgKTtcbiAgICAgIHNwaC5waGkgPSBUSFJFRS5NYXRoVXRpbHMuY2xhbXAoXG4gICAgICAgIHNwaC5waGkgKyBheDEgKiBkdCAqIDEuMCxcbiAgICAgICAgdGhpcy5jb250cm9scy5taW5Qb2xhckFuZ2xlLFxuICAgICAgICB0aGlzLmNvbnRyb2xzLm1heFBvbGFyQW5nbGVcbiAgICAgICk7XG4gICAgICBvZmZzZXQuc2V0RnJvbVNwaGVyaWNhbChzcGgpO1xuICAgICAgdGhpcy5jYW1lcmEucG9zaXRpb24uY29weSh0aGlzLmNvbnRyb2xzLnRhcmdldCkuYWRkKG9mZnNldCk7XG4gICAgfVxuICB9XG5cbiAgcHVibGljIHN0ZXAoZHQ6IG51bWJlcik6IHZvaWQge1xuICAgIGNvbnN0IGNsYW1wZWREdCA9IE1hdGgubWluKDAuMDUsIE1hdGgubWF4KDAuMDAwMSwgZHQpKTtcbiAgICB0aGlzLmVsYXBzZWQgKz0gY2xhbXBlZER0O1xuICAgIGNvbnN0IHQgPSB0aGlzLmVsYXBzZWQ7XG5cbiAgICAvLyAxLiBTdWJ0bGUgaWRsZSBjYW1lcmEgYnJlYXRoaW5nXG4gICAgY29uc3QgYnJlYXRoWCA9IE1hdGguc2luKHQgKiAwLjQyKSAqIDAuMDE4O1xuICAgIGNvbnN0IGJyZWF0aFkgPSBNYXRoLnNpbih0ICogMC43MikgKiAwLjAxNTtcbiAgICB0aGlzLmNvbnRyb2xzLnRhcmdldC54ICs9IGJyZWF0aFggLSB0aGlzLnByZXZCcmVhdGhYO1xuICAgIHRoaXMuY29udHJvbHMudGFyZ2V0LnkgKz0gYnJlYXRoWSAtIHRoaXMucHJldkJyZWF0aFk7XG4gICAgdGhpcy5wcmV2QnJlYXRoWCA9IGJyZWF0aFg7XG4gICAgdGhpcy5wcmV2QnJlYXRoWSA9IGJyZWF0aFk7XG5cbiAgICB0aGlzLnBvbGxHYW1lcGFkKGNsYW1wZWREdCk7XG4gICAgdGhpcy5jb250cm9scy51cGRhdGUoKTtcblxuICAgIC8vIDIuIFNoYWRlciB0aW1lIHVuaWZvcm1zXG4gICAgdGhpcy5yYWluTWF0LnVuaWZvcm1zLnVUaW1lLnZhbHVlID0gdDtcbiAgICB0aGlzLmZpcmVGbGFtZU1hdC51bmlmb3Jtcy51VGltZS52YWx1ZSA9IHQ7XG4gICAgdGhpcy5kdXN0TWF0LnVuaWZvcm1zLnVUaW1lLnZhbHVlID0gdDtcblxuICAgIGlmICh0aGlzLmdyaW1vaXJlKSB7XG4gICAgICB0aGlzLmdyaW1vaXJlLm1vdGVNYXQudW5pZm9ybXMudVRpbWUudmFsdWUgPSB0O1xuICAgICAgY29uc3QgcnVuZVB1bHNlID0gMC45MCArIDAuMjggKiBNYXRoLnNpbih0ICogMi4xKTtcbiAgICAgIGZvciAoY29uc3QgcE1hdCBvZiB0aGlzLmdyaW1vaXJlLnBhZ2VNYXRzKSB7XG4gICAgICAgIHBNYXQuZW1pc3NpdmVJbnRlbnNpdHkgPSBydW5lUHVsc2U7XG4gICAgICB9XG4gICAgICB0aGlzLmdyaW1vaXJlLmdsb3dMaWdodC5pbnRlbnNpdHkgPSAwLjQyICsgMC4xMiAqIE1hdGguc2luKHQgKiAyLjEpO1xuICAgIH1cblxuICAgIC8vIDMuIFBoYXNlIGxpZ2h0aW5nIG1vb2QgdHJhbnNpdGlvbnNcbiAgICBjb25zdCB0YXJnZXRFbWVyYWxkID0gdGhpcy5waGFzZSA9PT0gJ2JyZWFrJyA/IDEuMCA6IDAuMDtcbiAgICBjb25zdCB0YXJnZXRGb2N1cyA9IHRoaXMucGhhc2UgPT09ICdmb2N1cycgPyAxLjAgOiAwLjA7XG4gICAgdGhpcy5lbWVyYWxkTGVycCA9IFRIUkVFLk1hdGhVdGlscy5sZXJwKHRoaXMuZW1lcmFsZExlcnAsIHRhcmdldEVtZXJhbGQsIGNsYW1wZWREdCAqIDIuNSk7XG4gICAgdGhpcy5mb2N1c0xlcnAgPSBUSFJFRS5NYXRoVXRpbHMubGVycCh0aGlzLmZvY3VzTGVycCwgdGFyZ2V0Rm9jdXMsIGNsYW1wZWREdCAqIDIuNSk7XG5cbiAgICB0aGlzLnJhaW5NYXQudW5pZm9ybXMudUVtZXJhbGRUaW50LnZhbHVlID0gdGhpcy5lbWVyYWxkTGVycDtcbiAgICB0aGlzLnJhaW5NYXQudW5pZm9ybXMudU1vb25Cb29zdC52YWx1ZSA9IDAuNzggLSB0aGlzLmZvY3VzTGVycCAqIDAuMTYgKyB0aGlzLmVtZXJhbGRMZXJwICogMC4xMDtcblxuICAgIGNvbnN0IG1vb25JZGxlID0gbmV3IFRIUkVFLkNvbG9yKDB4OGVjNGZmKTtcbiAgICBjb25zdCBtb29uRm9jdXMgPSBuZXcgVEhSRUUuQ29sb3IoMHg2ZTk0ZWUpO1xuICAgIGNvbnN0IG1vb25CcmVhayA9IG5ldyBUSFJFRS5Db2xvcigweDUyZTZiMCk7XG4gICAgdGhpcy5tb29uTGlnaHQuY29sb3IuY29weShtb29uSWRsZSkubGVycChtb29uRm9jdXMsIHRoaXMuZm9jdXNMZXJwKS5sZXJwKG1vb25CcmVhaywgdGhpcy5lbWVyYWxkTGVycCk7XG4gICAgdGhpcy5tb29uTGlnaHQuaW50ZW5zaXR5ID0gMi41IC0gdGhpcy5mb2N1c0xlcnAgKiAwLjM1ICsgdGhpcy5lbWVyYWxkTGVycCAqIDAuMjU7XG4gICAgdGhpcy5tb29uUmltU3BvdC5jb2xvci5jb3B5KHRoaXMubW9vbkxpZ2h0LmNvbG9yKTtcblxuICAgIGZvciAoY29uc3Qgc2hhZnRNYXQgb2YgdGhpcy5tb29uU2hhZnRNYXRzKSB7XG4gICAgICBzaGFmdE1hdC51bmlmb3Jtcy51VGltZS52YWx1ZSA9IHQ7XG4gICAgICBzaGFmdE1hdC51bmlmb3Jtcy51Q29sb3IudmFsdWUuY29weSh0aGlzLm1vb25MaWdodC5jb2xvcik7XG4gICAgfVxuXG4gICAgLy8gSGVhcnRoIGZpcmUgZmxpY2tlciArIHdhcm0gYW1iZXIgYm91bmNlIG9udG8gdGhlIGNhcnZlZCBvYWsgZGVza1xuICAgIGNvbnN0IGZpcmVGbGlja2VyID0gMC45MCArIDAuMTQgKiBNYXRoLnNpbih0ICogOC4zKSArIDAuMDggKiBNYXRoLnNpbih0ICogMTkuNyk7XG4gICAgdGhpcy5maXJlTGlnaHQuaW50ZW5zaXR5ID0gNC4yICogZmlyZUZsaWNrZXI7XG4gICAgdGhpcy5maXJlTGlnaHQucG9zaXRpb24ueCA9IC0yLjMyICsgTWF0aC5zaW4odCAqIDExLjEpICogMC4wMjU7XG4gICAgdGhpcy5maXJlTGlnaHQucG9zaXRpb24ueSA9IDAuNTggKyBNYXRoLmNvcyh0ICogMTMuNCkgKiAwLjAyO1xuICAgIHRoaXMuZmlyZUJvdW5jZUxpZ2h0LmludGVuc2l0eSA9IDguNCAqIGZpcmVGbGlja2VyO1xuXG4gICAgaWYgKHRoaXMuZW1iZXJQb3NpdGlvbnMgJiYgdGhpcy5lbWJlclBvaW50cykge1xuICAgICAgZm9yIChsZXQgaSA9IDA7IGkgPCB0aGlzLmVtYmVyUG9zaXRpb25zLmxlbmd0aCAvIDM7IGkrKykge1xuICAgICAgICB0aGlzLmVtYmVyUG9zaXRpb25zW2kgKiAzICsgMV0gKz0gY2xhbXBlZER0ICogKDAuMzUgKyAoaSAlIDUpICogMC4wNik7XG4gICAgICAgIHRoaXMuZW1iZXJQb3NpdGlvbnNbaSAqIDNdICs9IE1hdGguc2luKHQgKiAzLjAgKyBpKSAqIGNsYW1wZWREdCAqIDAuMDg7XG4gICAgICAgIGlmICh0aGlzLmVtYmVyUG9zaXRpb25zW2kgKiAzICsgMV0gPiAwLjk1KSB7XG4gICAgICAgICAgdGhpcy5lbWJlclBvc2l0aW9uc1tpICogMyArIDFdID0gMC4wMjtcbiAgICAgICAgICB0aGlzLmVtYmVyUG9zaXRpb25zW2kgKiAzXSA9IChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDAuNDY7XG4gICAgICAgIH1cbiAgICAgIH1cbiAgICAgIHRoaXMuZW1iZXJQb2ludHMuZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbi5uZWVkc1VwZGF0ZSA9IHRydWU7XG4gICAgfVxuXG4gICAgLy8gNC4gQXN0cm9sYWJlIHJpbmcgcm90YXRpb24gJiB2aW9sZXQtZ29sZCBtYWdpY2FsIGdsb3dcbiAgICBjb25zdCB0YXJnZXRTcGVlZCA9IHRoaXMucGhhc2UgPT09ICdmb2N1cycgPyAzLjggOiB0aGlzLnBoYXNlID09PSAnYnJlYWsnID8gMC42OCA6IDEuMDtcbiAgICB0aGlzLmFzdHJvbGFiZVNwZWVkQ3VyID0gVEhSRUUuTWF0aFV0aWxzLmxlcnAodGhpcy5hc3Ryb2xhYmVTcGVlZEN1ciwgdGFyZ2V0U3BlZWQsIGNsYW1wZWREdCAqIDMuMCk7XG4gICAgdGhpcy5hc3Ryb2xhYmVQdWxzZSA9IE1hdGgubWF4KDAsIHRoaXMuYXN0cm9sYWJlUHVsc2UgLSBjbGFtcGVkRHQgKiAxLjgpO1xuXG4gICAgY29uc3Qgc3BpbiA9IGNsYW1wZWREdCAqICh0aGlzLmFzdHJvbGFiZVNwZWVkQ3VyICsgdGhpcy5hc3Ryb2xhYmVQdWxzZSAqIDMuNSk7XG4gICAgdGhpcy5hc3Ryb2xhYmVHcm91cC5wb3NpdGlvbi55ID0gMS42NSArIE1hdGguc2luKHQgKiAxLjY1KSAqIDAuMDQ7XG4gICAgaWYgKHRoaXMuYXN0cm9sYWJlT3V0ZXIpIHtcbiAgICAgIHRoaXMuYXN0cm9sYWJlT3V0ZXIucm90YXRpb24ueSArPSBzcGluICogMC41NTtcbiAgICAgIHRoaXMuYXN0cm9sYWJlT3V0ZXIucm90YXRpb24ueiArPSBzcGluICogMC4xMjtcbiAgICB9XG4gICAgaWYgKHRoaXMuYXN0cm9sYWJlTWlkKSB7XG4gICAgICB0aGlzLmFzdHJvbGFiZU1pZC5yb3RhdGlvbi54ICs9IHNwaW4gKiAwLjg1O1xuICAgICAgdGhpcy5hc3Ryb2xhYmVNaWQucm90YXRpb24ueSAtPSBzcGluICogMC40MDtcbiAgICB9XG4gICAgaWYgKHRoaXMuYXN0cm9sYWJlSW5uZXIpIHtcbiAgICAgIHRoaXMuYXN0cm9sYWJlSW5uZXIucm90YXRpb24ueiArPSBzcGluICogMS4yNTtcbiAgICAgIHRoaXMuYXN0cm9sYWJlSW5uZXIucm90YXRpb24ueCAtPSBzcGluICogMC40ODtcbiAgICB9XG4gICAgaWYgKHRoaXMuYXN0cm9sYWJlQ29yZSkge1xuICAgICAgdGhpcy5hc3Ryb2xhYmVDb3JlLnJvdGF0aW9uLnkgKz0gc3BpbiAqIDEuNjtcbiAgICB9XG5cbiAgICBjb25zdCBjb3JlSWRsZSA9IG5ldyBUSFJFRS5Db2xvcigweGZmY2Q1YSk7XG4gICAgY29uc3QgY29yZUZvY3VzID0gbmV3IFRIUkVFLkNvbG9yKDB4ZTY5ZWZmKTtcbiAgICBjb25zdCBjb3JlQnJlYWsgPSBuZXcgVEhSRUUuQ29sb3IoMHgyOGZmODgpO1xuICAgIGNvbnN0IGFjdGl2ZUNvcmVDb2wgPSBjb3JlSWRsZS5jbG9uZSgpLmxlcnAoY29yZUZvY3VzLCB0aGlzLmZvY3VzTGVycCkubGVycChjb3JlQnJlYWssIHRoaXMuZW1lcmFsZExlcnApO1xuXG4gICAgaWYgKHRoaXMuYXN0cm9sYWJlQ29yZU1hdCkge1xuICAgICAgdGhpcy5hc3Ryb2xhYmVDb3JlTWF0LmNvbG9yLmNvcHkoYWN0aXZlQ29yZUNvbCk7XG4gICAgICB0aGlzLmFzdHJvbGFiZUNvcmVNYXQuZW1pc3NpdmUuY29weShhY3RpdmVDb3JlQ29sKTtcbiAgICAgIHRoaXMuYXN0cm9sYWJlQ29yZU1hdC5lbWlzc2l2ZUludGVuc2l0eSA9XG4gICAgICAgIDEuNTUgKyB0aGlzLmZvY3VzTGVycCAqIDAuNTUgKyB0aGlzLmVtZXJhbGRMZXJwICogMC45NSArIHRoaXMuYXN0cm9sYWJlUHVsc2UgKiAxLjA7XG4gICAgfVxuICAgIGNvbnN0IGJyYXNzVmlvbGV0ID0gbmV3IFRIUkVFLkNvbG9yKDB4NmUzY2ZmKTtcbiAgICBjb25zdCBicmFzc0JyZWFrID0gbmV3IFRIUkVFLkNvbG9yKDB4MTZmZjdhKTtcbiAgICBjb25zdCBhY3RpdmVCcmFzc1JpbSA9IGJyYXNzVmlvbGV0LmNsb25lKCkubGVycChicmFzc0JyZWFrLCB0aGlzLmVtZXJhbGRMZXJwKTtcbiAgICBmb3IgKGNvbnN0IGJNYXQgb2YgdGhpcy5hc3Ryb2xhYmVCcmFzc01hdHMpIHtcbiAgICAgIGJNYXQuZW1pc3NpdmUuY29weShhY3RpdmVCcmFzc1JpbSk7XG4gICAgICBiTWF0LmVtaXNzaXZlSW50ZW5zaXR5ID0gMC4yNCArIHRoaXMuZW1lcmFsZExlcnAgKiAwLjU1ICsgdGhpcy5hc3Ryb2xhYmVQdWxzZSAqIDAuMztcbiAgICB9XG4gICAgdGhpcy5hc3Ryb2xhYmVMaWdodC5jb2xvci5jb3B5KGFjdGl2ZUNvcmVDb2wpO1xuICAgIHRoaXMuYXN0cm9sYWJlTGlnaHQuaW50ZW5zaXR5ID0gMS42NSArIHRoaXMuZm9jdXNMZXJwICogMC42NSArIHRoaXMuZW1lcmFsZExlcnAgKiAxLjAgKyB0aGlzLmFzdHJvbGFiZVB1bHNlICogMC45O1xuICAgIHRoaXMuYXN0cm9sYWJlTGlnaHQucG9zaXRpb24ueSA9IHRoaXMuYXN0cm9sYWJlR3JvdXAucG9zaXRpb24ueTtcbiAgICB0aGlzLmFzdHJvbGFiZVZpb2xldExpZ2h0LnBvc2l0aW9uLnkgPSB0aGlzLmFzdHJvbGFiZUdyb3VwLnBvc2l0aW9uLnkgKyAwLjE0O1xuICAgIHRoaXMuYXN0cm9sYWJlVmlvbGV0TGlnaHQuaW50ZW5zaXR5ID0gMS4zNSArIDAuMjUgKiBNYXRoLnNpbih0ICogMi40KSArIHRoaXMuYXN0cm9sYWJlUHVsc2UgKiAwLjg7XG4gICAgaWYgKHRoaXMuYXN0cm9sYWJlQXVyYU1hdCkge1xuICAgICAgdGhpcy5hc3Ryb2xhYmVBdXJhTWF0Lm9wYWNpdHkgPSAwLjM4ICsgMC4xMCAqIE1hdGguc2luKHQgKiAyLjIpICsgdGhpcy5hc3Ryb2xhYmVQdWxzZSAqIDAuMjI7XG4gICAgfVxuXG4gICAgLy8gNS4gQ2FuZGxlc3RpY2tzIHVwZGF0ZSAobGF5ZXJlZCBmbGFtZXMgKyB3YXJtIGZsaWNrZXJpbmcgbGlnaHRzKVxuICAgIGZvciAoY29uc3QgYyBvZiB0aGlzLmNhbmRsZXMpIHtcbiAgICAgIGNvbnN0IHRhcmdldExpdCA9IGMubGl0ID8gMS4wIDogMC4wO1xuICAgICAgYy5saXRBbW91bnQgPSBUSFJFRS5NYXRoVXRpbHMubGVycChjLmxpdEFtb3VudCwgdGFyZ2V0TGl0LCBjbGFtcGVkRHQgKiA2LjUpO1xuICAgICAgYy5mbGFyZSA9IE1hdGgubWF4KDAsIGMuZmxhcmUgLSBjbGFtcGVkRHQgKiAyLjIpO1xuXG4gICAgICBjLmZsYW1lT3V0ZXJNYXQudW5pZm9ybXMudVRpbWUudmFsdWUgPSB0O1xuICAgICAgYy5mbGFtZU91dGVyTWF0LnVuaWZvcm1zLnVMaXQudmFsdWUgPSBjLmxpdEFtb3VudDtcbiAgICAgIGMuZmxhbWVPdXRlck1hdC51bmlmb3Jtcy51RmxhcmUudmFsdWUgPSBjLmZsYXJlO1xuXG4gICAgICBjLmZsYW1lQ29yZU1hdC51bmlmb3Jtcy51VGltZS52YWx1ZSA9IHQ7XG4gICAgICBjLmZsYW1lQ29yZU1hdC51bmlmb3Jtcy51TGl0LnZhbHVlID0gYy5saXRBbW91bnQ7XG4gICAgICBjLmZsYW1lQ29yZU1hdC51bmlmb3Jtcy51RmxhcmUudmFsdWUgPSBjLmZsYXJlO1xuXG4gICAgICBjb25zdCBmbGlja2VyID0gMC44OCArIDAuMTUgKiBNYXRoLnNpbih0ICogMTAuNSArIGMuaW5kZXggKiAyLjEpICsgMC4wNiAqIE1hdGguY29zKHQgKiAxNy4zICsgYy5pbmRleCk7XG4gICAgICBjLmhhbG9NYXQub3BhY2l0eSA9IGMubGl0QW1vdW50ICogKDAuMzIgKyBjLmZsYXJlICogMC4zKSAqIGZsaWNrZXI7XG4gICAgICBpZiAoYy5saXRBbW91bnQgPiAwLjAxKSB7XG4gICAgICAgIGMubGlnaHQudmlzaWJsZSA9IHRydWU7XG4gICAgICAgIGMubGlnaHQuaW50ZW5zaXR5ID0gYy5saXRBbW91bnQgKiAoMS4xNSArIGMuZmxhcmUgKiAxLjApICogZmxpY2tlcjtcbiAgICAgIH0gZWxzZSB7XG4gICAgICAgIGMubGlnaHQudmlzaWJsZSA9IGZhbHNlO1xuICAgICAgICBjLmxpZ2h0LmludGVuc2l0eSA9IDA7XG4gICAgICB9XG4gICAgfVxuXG4gICAgLy8gNi4gUmVsaWNzIG1hdGVyaWFsaXphdGlvbiwgYmFzZSBydW5lIHJpbmdzLCAmIHZpdmlkIGx1bWlub3VzIGRldGFpbHNcbiAgICBmb3IgKGNvbnN0IHIgb2YgdGhpcy5yZWxpY3MpIHtcbiAgICAgIGNvbnN0IHRhcmdldFJldmVhbCA9IHIudW5sb2NrZWQgPyAxLjAgOiAwLjA7XG4gICAgICByLnJldmVhbFByb2dyZXNzID0gVEhSRUUuTWF0aFV0aWxzLmxlcnAoci5yZXZlYWxQcm9ncmVzcywgdGFyZ2V0UmV2ZWFsLCBjbGFtcGVkRHQgKiA0LjUpO1xuICAgICAgci5iYXNlUnVuZU1lc2gucm90YXRpb24ueiArPSBjbGFtcGVkRHQgKiAoci51bmxvY2tlZCA/IDAuMzggOiAwLjE0KTtcblxuICAgICAgaWYgKHIucmVsaWNHcm91cCkge1xuICAgICAgICBpZiAoci5yZXZlYWxQcm9ncmVzcyA+IDAuMDEpIHtcbiAgICAgICAgICByLnJlbGljR3JvdXAudmlzaWJsZSA9IHRydWU7XG4gICAgICAgICAgY29uc3QgbXVsdCA9IHIucHJvcE5hbWUgPT09ICdyZWxpY19yYXZlbl9za3VsbCcgPyAxLjQyIDogMS4yNDtcbiAgICAgICAgICBjb25zdCBzID0gci5yZXZlYWxQcm9ncmVzcyAqIG11bHQ7XG4gICAgICAgICAgci5yZWxpY0dyb3VwLnNjYWxlLnNldFNjYWxhcihzKTtcbiAgICAgICAgICBpZiAoci5wcm9wTmFtZSA9PT0gJ3JlbGljX3BoaWxvc29waGVyX2NyeXN0YWwnKSB7XG4gICAgICAgICAgICByLnJlbGljR3JvdXAucG9zaXRpb24ueSA9IDAuOTA1ICsgTWF0aC5zaW4odCAqIDIuMikgKiAwLjAyNTtcbiAgICAgICAgICAgIHIucmVsaWNHcm91cC5yb3RhdGlvbi55ICs9IGNsYW1wZWREdCAqIDAuNDU7XG4gICAgICAgICAgfSBlbHNlIGlmIChyLnByb3BOYW1lID09PSAncmVsaWNfc3BlY3RyYWxfbGFudGVybicpIHtcbiAgICAgICAgICAgIHIucmVsaWNHcm91cC5wb3NpdGlvbi55ID0gMC45MDUgKyBNYXRoLnNpbih0ICogMS44ICsgMS4wKSAqIDAuMDE2O1xuICAgICAgICAgIH0gZWxzZSBpZiAoci5wcm9wTmFtZSA9PT0gJ3JlbGljX2hvdXJnbGFzcycpIHtcbiAgICAgICAgICAgIHIucmVsaWNHcm91cC5wb3NpdGlvbi55ID0gMC45MDUgKyBNYXRoLnNpbih0ICogMS40ICsgMC41KSAqIDAuMDEwO1xuICAgICAgICAgIH1cbiAgICAgICAgfSBlbHNlIHtcbiAgICAgICAgICByLnJlbGljR3JvdXAudmlzaWJsZSA9IGZhbHNlO1xuICAgICAgICB9XG4gICAgICB9XG5cbiAgICAgIGlmIChyLmV4dHJhcykge1xuICAgICAgICBpZiAoci5yZXZlYWxQcm9ncmVzcyA+IDAuMDUpIHtcbiAgICAgICAgICByLmV4dHJhcy5saWdodC52aXNpYmxlID0gdHJ1ZTtcbiAgICAgICAgICByLmV4dHJhcy5saWdodC5pbnRlbnNpdHkgPSByLnJldmVhbFByb2dyZXNzICogKDEuOCArIDAuMyAqIE1hdGguc2luKHQgKiAzLjEgKyByLmluZGV4KSk7XG4gICAgICAgICAgaWYgKHIuZXh0cmFzLm9yYml0R3JvdXApIHtcbiAgICAgICAgICAgIHIuZXh0cmFzLm9yYml0R3JvdXAucm90YXRpb24ueiArPSBjbGFtcGVkRHQgKiAxLjE1O1xuICAgICAgICAgICAgci5leHRyYXMub3JiaXRHcm91cC5yb3RhdGlvbi55ICs9IGNsYW1wZWREdCAqIDAuNjU7XG4gICAgICAgICAgfVxuICAgICAgICAgIGlmIChyLmV4dHJhcy5wdWxzZU1hdCkge1xuICAgICAgICAgICAgci5leHRyYXMucHVsc2VNYXQub3BhY2l0eSA9IHIucmV2ZWFsUHJvZ3Jlc3MgKiAoMC42MiArIDAuMTYgKiBNYXRoLnNpbih0ICogMy40ICsgci5pbmRleCkpO1xuICAgICAgICAgIH1cbiAgICAgICAgfSBlbHNlIHtcbiAgICAgICAgICByLmV4dHJhcy5saWdodC52aXNpYmxlID0gZmFsc2U7XG4gICAgICAgICAgci5leHRyYXMubGlnaHQuaW50ZW5zaXR5ID0gMDtcbiAgICAgICAgfVxuICAgICAgfVxuXG4gICAgICBjb25zdCBob3ZlckJvb3N0ID0gdGhpcy5ob3ZlcmVkSGl0ID09PSByLmhpdE1lc2ggPyAwLjM1IDogMC4wO1xuICAgICAgY29uc3QgcHVsc2UgPSAwLjUwICsgMC4xMiAqIE1hdGguc2luKHQgKiAyLjIgKyByLmluZGV4ICogMS4zKTtcbiAgICAgIHIuYmFzZVJ1bmVNYXQub3BhY2l0eSA9IE1hdGgubWluKDEuMCwgKHIudW5sb2NrZWQgPyAwLjg4IDogcHVsc2UpICsgaG92ZXJCb29zdCk7XG4gICAgICBpZiAoci51bmxvY2tlZCAmJiByLmV4dHJhcykge1xuICAgICAgICByLmJhc2VSdW5lTWF0LmNvbG9yLmNvcHkoci5leHRyYXMuYmFzZUNvbG9yKTtcbiAgICAgICAgci50b3BSdW5lTWF0LmNvbG9yLmNvcHkoci5leHRyYXMuYmFzZUNvbG9yKTtcbiAgICAgIH0gZWxzZSB7XG4gICAgICAgIHIuYmFzZVJ1bmVNYXQuY29sb3Iuc2V0SGV4KDB4NmI3Y2ZmKTtcbiAgICAgICAgci50b3BSdW5lTWF0LmNvbG9yLnNldEhleCgweDdiNmNmZik7XG4gICAgICB9XG4gICAgICByLnRvcFJ1bmVNYXQub3BhY2l0eSA9IE1hdGgubWluKDEuMCwgKHIudW5sb2NrZWQgPyAwLjcyIDogMC4yNCArIDAuMDggKiBNYXRoLnNpbih0ICogMi40ICsgci5pbmRleCkpICsgaG92ZXJCb29zdCk7XG4gICAgfVxuXG4gICAgLy8gNy4gRGlzdHJhY3Rpb24gV3JhaXRocyB1cGRhdGUsIHRyYWlsaW5nIHBhcnRpY2xlcywgJiBzdGFuZGFsb25lIHBlcmlvZGljIHNwYXduaW5nXG4gICAgaWYgKCF0aGlzLmhvc3RDb250cm9sbGVkKSB7XG4gICAgICB0aGlzLm5leHRXcmFpdGhTcGF3bkluIC09IGNsYW1wZWREdDtcbiAgICAgIGlmICh0aGlzLm5leHRXcmFpdGhTcGF3bkluIDw9IDApIHtcbiAgICAgICAgdGhpcy5zcGF3bldyYWl0aCgpO1xuICAgICAgICB0aGlzLm5leHRXcmFpdGhTcGF3bkluID0gMTQuMDtcbiAgICAgIH1cbiAgICB9XG5cbiAgICBmb3IgKGxldCBpID0gdGhpcy53cmFpdGhzLmxlbmd0aCAtIDE7IGkgPj0gMDsgaS0tKSB7XG4gICAgICBjb25zdCB3ID0gdGhpcy53cmFpdGhzW2ldO1xuICAgICAgdy5hZ2UgKz0gY2xhbXBlZER0O1xuICAgICAgdy5jb3JlTWF0LnVuaWZvcm1zLnVUaW1lLnZhbHVlID0gdDtcbiAgICAgIHcudmVpbE1hdC51bmlmb3Jtcy51VGltZS52YWx1ZSA9IHQ7XG4gICAgICBjb25zdCBpc0hvdmVyZWQgPSB0aGlzLmhvdmVyZWRIaXQgPT09IHcuaGl0TWVzaCA/IDEuMCA6IDAuMDtcbiAgICAgIHcuY29yZU1hdC51bmlmb3Jtcy51SG92ZXIudmFsdWUgPSBpc0hvdmVyZWQ7XG4gICAgICB3LnZlaWxNYXQudW5pZm9ybXMudUhvdmVyLnZhbHVlID0gaXNIb3ZlcmVkO1xuXG4gICAgICBpZiAody5iYW5pc2hpbmcpIHtcbiAgICAgICAgdy5iYW5pc2hUaW1lciArPSBjbGFtcGVkRHQ7XG4gICAgICAgIGNvbnN0IHAgPSBNYXRoLm1pbigxLCB3LmJhbmlzaFRpbWVyIC8gMC4zMik7XG4gICAgICAgIHcucm9vdC5zY2FsZS5zZXRTY2FsYXIoMS4wICsgcCAqIDAuNjUpO1xuICAgICAgICB3LnJvb3QucG9zaXRpb24ueSArPSBjbGFtcGVkRHQgKiAwLjk1O1xuICAgICAgICBpZiAocCA+PSAxKSB7XG4gICAgICAgICAgdGhpcy5zY2VuZS5yZW1vdmUody5yb290KTtcbiAgICAgICAgICB0aGlzLndyYWl0aHMuc3BsaWNlKGksIDEpO1xuICAgICAgICB9XG4gICAgICB9IGVsc2Uge1xuICAgICAgICB0aGlzLnVwZGF0ZVdyYWl0aFBvc2l0aW9uKHcpO1xuICAgICAgICAvLyBFbWl0IGx1bWlub3VzIHRyYWlsaW5nIHZpb2xldC1jeWFuIHBhcnRpY2xlcyBiZWhpbmQgb3JiaXRpbmcgd3JhaXRoXG4gICAgICAgIHcudHJhaWxUaW1lciArPSBjbGFtcGVkRHQ7XG4gICAgICAgIGlmICh3LnRyYWlsVGltZXIgPj0gMC4wMzYpIHtcbiAgICAgICAgICB3LnRyYWlsVGltZXIgPSAwO1xuICAgICAgICAgIGNvbnN0IHRhaWxPcmlnaW4gPSB3LnJvb3QucG9zaXRpb24uY2xvbmUoKS5hZGQoXG4gICAgICAgICAgICBuZXcgVEhSRUUuVmVjdG9yMygoTWF0aC5yYW5kb20oKSAtIDAuNSkgKiAwLjEwLCAtMC4xNCArIChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDAuMDgsIChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDAuMTApXG4gICAgICAgICAgKTtcbiAgICAgICAgICB0aGlzLmVtaXRQYXJ0aWNsZUJ1cnN0KFxuICAgICAgICAgICAgdGFpbE9yaWdpbixcbiAgICAgICAgICAgIFsweDQ2ZWFmZiwgMHg5YjUyZmYsIDB4NzJkNGZmXSxcbiAgICAgICAgICAgIDIsXG4gICAgICAgICAgICBbMC4wNCwgMC4xNl0sXG4gICAgICAgICAgICAtMC4wOCxcbiAgICAgICAgICAgIFswLjU1LCAwLjk1XSxcbiAgICAgICAgICAgIFswLjA1NSwgMC4wOTVdXG4gICAgICAgICAgKTtcbiAgICAgICAgfVxuICAgICAgfVxuICAgIH1cblxuICAgIC8vIDguIEJ1cnN0ICYgdHJhaWwgcGFydGljbGVzIHVwZGF0ZVxuICAgIGZvciAobGV0IGkgPSB0aGlzLmJ1cnN0UGFydGljbGVzLmxlbmd0aCAtIDE7IGkgPj0gMDsgaS0tKSB7XG4gICAgICBjb25zdCBwID0gdGhpcy5idXJzdFBhcnRpY2xlc1tpXTtcbiAgICAgIHAubGlmZSArPSBjbGFtcGVkRHQ7XG4gICAgICBpZiAocC5saWZlID49IHAubWF4TGlmZSkge1xuICAgICAgICB0aGlzLmJ1cnN0UGFydGljbGVzLnNwbGljZShpLCAxKTtcbiAgICAgICAgY29udGludWU7XG4gICAgICB9XG4gICAgICBwLnZlbC55IC09IGNsYW1wZWREdCAqIHAuZ3Jhdml0eTtcbiAgICAgIHAucG9zLmFkZFNjYWxlZFZlY3RvcihwLnZlbCwgY2xhbXBlZER0KTtcbiAgICB9XG5cbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IHRoaXMubWF4QnVyc3RQYXJ0aWNsZXM7IGkrKykge1xuICAgICAgaWYgKGkgPCB0aGlzLmJ1cnN0UGFydGljbGVzLmxlbmd0aCkge1xuICAgICAgICBjb25zdCBwID0gdGhpcy5idXJzdFBhcnRpY2xlc1tpXTtcbiAgICAgICAgY29uc3QgZmFkZSA9IDEuMCAtIHAubGlmZSAvIHAubWF4TGlmZTtcbiAgICAgICAgdGhpcy5idXJzdFBvc2l0aW9uc1tpICogM10gPSBwLnBvcy54O1xuICAgICAgICB0aGlzLmJ1cnN0UG9zaXRpb25zW2kgKiAzICsgMV0gPSBwLnBvcy55O1xuICAgICAgICB0aGlzLmJ1cnN0UG9zaXRpb25zW2kgKiAzICsgMl0gPSBwLnBvcy56O1xuICAgICAgICB0aGlzLmJ1cnN0Q29sb3JzW2kgKiAzXSA9IHAuY29sb3IuciAqIGZhZGU7XG4gICAgICAgIHRoaXMuYnVyc3RDb2xvcnNbaSAqIDMgKyAxXSA9IHAuY29sb3IuZyAqIGZhZGU7XG4gICAgICAgIHRoaXMuYnVyc3RDb2xvcnNbaSAqIDMgKyAyXSA9IHAuY29sb3IuYiAqIGZhZGU7XG4gICAgICAgIHRoaXMuYnVyc3RTaXplc1tpXSA9IHAuc2l6ZSAqIGZhZGU7XG4gICAgICB9IGVsc2Uge1xuICAgICAgICB0aGlzLmJ1cnN0U2l6ZXNbaV0gPSAwO1xuICAgICAgfVxuICAgIH1cbiAgICB0aGlzLmJ1cnN0R2VvLmF0dHJpYnV0ZXMucG9zaXRpb24ubmVlZHNVcGRhdGUgPSB0cnVlO1xuICAgIHRoaXMuYnVyc3RHZW8uYXR0cmlidXRlcy5hQ29sb3IubmVlZHNVcGRhdGUgPSB0cnVlO1xuICAgIHRoaXMuYnVyc3RHZW8uYXR0cmlidXRlcy5hU2l6ZS5uZWVkc1VwZGF0ZSA9IHRydWU7XG4gIH1cblxuICBwdWJsaWMgZ2V0U3RhdGUoKTogU2FuY3R1bVN0YXRlIHtcbiAgICBjb25zdCBvZmZzZXQgPSB0aGlzLmNhbWVyYS5wb3NpdGlvbi5jbG9uZSgpLnN1Yih0aGlzLmNvbnRyb2xzLnRhcmdldCk7XG4gICAgY29uc3Qgc3BoID0gbmV3IFRIUkVFLlNwaGVyaWNhbCgpLnNldEZyb21WZWN0b3IzKG9mZnNldCk7XG4gICAgcmV0dXJuIHtcbiAgICAgIHNjcmVlbjogJ3BsYXlpbmcnLFxuICAgICAgc2NvcmU6IHRoaXMud3JhaXRoc0JhbmlzaGVkLFxuICAgICAgbGl2ZXM6IDEsXG4gICAgICBjYW5kbGVzTGl0OiB0aGlzLmNhbmRsZXNMaXRDb3VudCxcbiAgICAgIHBoYXNlOiB0aGlzLnBoYXNlLFxuICAgICAgcmVsaWNzVW5sb2NrZWQ6IHRoaXMucmVsaWNzVW5sb2NrZWRDb3VudCxcbiAgICAgIGFjdGl2ZVdyYWl0aHM6IHRoaXMud3JhaXRocy5maWx0ZXIoKHcpID0+ICF3LmJhbmlzaGluZykubGVuZ3RoLFxuICAgICAgd3JhaXRoc0JhbmlzaGVkOiB0aGlzLndyYWl0aHNCYW5pc2hlZCxcbiAgICAgIGxhc3RQcm9wQ2xpY2tlZDogdGhpcy5sYXN0UHJvcENsaWNrZWQsXG4gICAgICBlbWJlZGRlZDogaXNFbWJlZGRlZEluUGFyZW50KCksXG4gICAgICBwbGF5ZXI6IHtcbiAgICAgICAgYXppbXV0aERlZzogTWF0aC5yb3VuZCgoc3BoLnRoZXRhICogMTgwKSAvIE1hdGguUEkpLFxuICAgICAgICBwb2xhckRlZzogTWF0aC5yb3VuZCgoc3BoLnBoaSAqIDE4MCkgLyBNYXRoLlBJKSxcbiAgICAgICAgZGlzdGFuY2U6IE51bWJlcihzcGgucmFkaXVzLnRvRml4ZWQoMikpLFxuICAgICAgfSxcbiAgICB9O1xuICB9XG5cbiAgcHVibGljIHNpbShzZWNvbmRzOiBudW1iZXIpOiB2b2lkIHtcbiAgICBjb25zdCBzdGVwcyA9IE1hdGgubWF4KDEsIE1hdGgucm91bmQoc2Vjb25kcyAvICgxIC8gNjApKSk7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCBzdGVwczsgaSsrKSB7XG4gICAgICB0aGlzLnN0ZXAoMSAvIDYwKTtcbiAgICB9XG4gICAgdGhpcy5jb21wb3Nlci5yZW5kZXIoKTtcbiAgfVxuXG4gIHB1YmxpYyBwYXVzZSgpOiB2b2lkIHtcbiAgICB0aGlzLnBhdXNlZCA9IHRydWU7XG4gIH1cblxuICBwdWJsaWMgcmVzdW1lKCk6IHZvaWQge1xuICAgIHRoaXMucGF1c2VkID0gZmFsc2U7XG4gIH1cblxuICBwcml2YXRlIHN0YXJ0TG9vcCgpOiB2b2lkIHtcbiAgICBjb25zdCB0aWNrID0gKG5vdzogbnVtYmVyKSA9PiB7XG4gICAgICB0aGlzLnJhZklkID0gcmVxdWVzdEFuaW1hdGlvbkZyYW1lKHRpY2spO1xuICAgICAgdGhpcy50aW1lci51cGRhdGUobm93KTtcbiAgICAgIGNvbnN0IGR0ID0gdGhpcy50aW1lci5nZXREZWx0YSgpO1xuICAgICAgaWYgKCF0aGlzLnBhdXNlZCkge1xuICAgICAgICB0aGlzLnN0ZXAoZHQpO1xuICAgICAgfVxuICAgICAgdGhpcy5jb21wb3Nlci5yZW5kZXIoKTtcbiAgICB9O1xuICAgIHRoaXMucmFmSWQgPSByZXF1ZXN0QW5pbWF0aW9uRnJhbWUodGljayk7XG4gIH1cblxuICBwdWJsaWMgZGlzcG9zZSgpOiB2b2lkIHtcbiAgICBjYW5jZWxBbmltYXRpb25GcmFtZSh0aGlzLnJhZklkKTtcbiAgICB3aW5kb3cucmVtb3ZlRXZlbnRMaXN0ZW5lcigncmVzaXplJywgdGhpcy5vblJlc2l6ZUJvdW5kKTtcbiAgICB0aGlzLmNhbnZhcy5yZW1vdmVFdmVudExpc3RlbmVyKCdwb2ludGVyZG93bicsIHRoaXMub25Qb2ludGVyRG93bkJvdW5kKTtcbiAgICB0aGlzLmNhbnZhcy5yZW1vdmVFdmVudExpc3RlbmVyKCdwb2ludGVybW92ZScsIHRoaXMub25Qb2ludGVyTW92ZUJvdW5kKTtcbiAgICB3aW5kb3cucmVtb3ZlRXZlbnRMaXN0ZW5lcigncG9pbnRlcnVwJywgdGhpcy5vblBvaW50ZXJVcEJvdW5kKTtcbiAgICB3aW5kb3cucmVtb3ZlRXZlbnRMaXN0ZW5lcignbWVzc2FnZScsIHRoaXMub25NZXNzYWdlQm91bmQpO1xuICAgIHRoaXMuY2FudmFzLnJlbW92ZUV2ZW50TGlzdGVuZXIoJ3dlYmdsY29udGV4dGxvc3QnLCB0aGlzLm9uQ29udGV4dExvc3RCb3VuZCk7XG4gICAgdGhpcy5jb250cm9scy5kaXNwb3NlKCk7XG4gICAgdGhpcy5jb21wb3Nlci5kaXNwb3NlKCk7XG4gICAgdGhpcy5yZW5kZXJlci5kaXNwb3NlKCk7XG4gICAgdGhpcy5hdWRpby5kaXNwb3NlKCk7XG4gIH1cbn1cbiIsICIvKiogQGltcG9ydCB7IE1hdHJpeDQgfSBmcm9tICd0aHJlZScgKi9cbmltcG9ydCB7IEJveDMgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBCWVRFU19QRVJfTk9ERSwgVUlOVDMyX1BFUl9OT0RFLCBERUZBVUxUX09QVElPTlMsIEZMT0FUMzJfRVBTSUxPTiB9IGZyb20gJy4vQ29uc3RhbnRzLmpzJztcbmltcG9ydCB7IGFycmF5VG9Cb3ggfSBmcm9tICcuLi91dGlscy9BcnJheUJveFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBJU19MRUFGLCBMRUZUX05PREUsIFJJR0hUX05PREUsIENPVU5ULCBPRkZTRVQgfSBmcm9tICcuL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBidWlsZFBhY2tlZFRyZWUgfSBmcm9tICcuL2J1aWxkL2J1aWxkVHJlZS5qcyc7XG5pbXBvcnQgeyBzaGFwZWNhc3QgYXMgc2hhcGVjYXN0RnVuYyB9IGZyb20gJy4vY2FzdC9zaGFwZWNhc3QuanMnO1xuaW1wb3J0IHsgYnZoY2FzdCB9IGZyb20gJy4vY2FzdC9idmhjYXN0LmpzJztcbmltcG9ydCB7IEJWSFRyYXZlcnNhbEhlbHBlciB9IGZyb20gJy4vQlZIVHJhdmVyc2FsSGVscGVyLmpzJztcblxuY29uc3QgX3RlbXBCb3ggPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcbmNvbnN0IF90ZW1wQnVmZmVyID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIDYgKTtcblxuLyoqXG4gKiBAY2FsbGJhY2sgQm91bmRzVHJhdmVyc2VPcmRlckNhbGxiYWNrXG4gKiBAcGFyYW0ge0JveDN9IGJveFxuICogQHJldHVybnMge251bWJlcn1cbiAqL1xuXG4vKipcbiAqIEBjYWxsYmFjayBJbnRlcnNlY3RzQm91bmRzQ2FsbGJhY2tcbiAqIEBwYXJhbSB7Qm94M30gYm94XG4gKiBAcGFyYW0ge2Jvb2xlYW59IGlzTGVhZlxuICogQHBhcmFtIHtudW1iZXJ8dW5kZWZpbmVkfSBzY29yZVxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoXG4gKiBAcGFyYW0ge251bWJlcn0gbm9kZUluZGV4XG4gKiBAcmV0dXJucyB7bnVtYmVyfVxuICovXG5cbi8qKlxuICogQGNhbGxiYWNrIEludGVyc2VjdHNSYW5nZUNhbGxiYWNrXG4gKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0XG4gKiBAcGFyYW0ge251bWJlcn0gY291bnRcbiAqIEBwYXJhbSB7Ym9vbGVhbn0gY29udGFpbmVkXG4gKiBAcGFyYW0ge251bWJlcn0gZGVwdGhcbiAqIEBwYXJhbSB7bnVtYmVyfSBub2RlSW5kZXhcbiAqIEBwYXJhbSB7Qm94M30gYm94XG4gKiBAcmV0dXJucyB7Ym9vbGVhbn1cbiAqL1xuXG4vKipcbiAqIEBjYWxsYmFjayBJbnRlcnNlY3RzUmFuZ2VzQ2FsbGJhY2tcbiAqIEBwYXJhbSB7bnVtYmVyfSBvZmZzZXQxXG4gKiBAcGFyYW0ge251bWJlcn0gY291bnQxXG4gKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0MlxuICogQHBhcmFtIHtudW1iZXJ9IGNvdW50MlxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoMVxuICogQHBhcmFtIHtudW1iZXJ9IG5vZGVJbmRleDFcbiAqIEBwYXJhbSB7bnVtYmVyfSBkZXB0aDJcbiAqIEBwYXJhbSB7bnVtYmVyfSBub2RlSW5kZXgyXG4gKiBAcmV0dXJucyB7Ym9vbGVhbn1cbiAqL1xuXG4vKipcbiAqIEFic3RyYWN0IGJhc2UgY2xhc3MgZm9yIEJWSCBpbXBsZW1lbnRhdGlvbnMuIFByb3ZpZGVzIGNvcmUgdHJlZSB0cmF2ZXJzYWwgYW5kIHNwYXRpYWwgcXVlcnlcbiAqIG1ldGhvZHMuIFN1YmNsYXNzZXMgaW1wbGVtZW50IHByaW1pdGl2ZS1zcGVjaWZpYyBsb2dpYyBieSBvdmVycmlkaW5nIGB3cml0ZVByaW1pdGl2ZUJvdW5kc2BcbiAqIGFuZCByZWxhdGVkIGludGVybmFsIG1ldGhvZHMuXG4gKi9cbmV4cG9ydCBjbGFzcyBCVkgge1xuXG5cdGNvbnN0cnVjdG9yKCkge1xuXG5cdFx0dGhpcy5fcm9vdHMgPSBudWxsO1xuXHRcdHRoaXMucHJpbWl0aXZlQnVmZmVyID0gbnVsbDtcblx0XHR0aGlzLnByaW1pdGl2ZUJ1ZmZlclN0cmlkZSA9IG51bGw7XG5cblx0fVxuXG5cdGluaXQoIG9wdGlvbnMgKSB7XG5cblx0XHRvcHRpb25zID0ge1xuXHRcdFx0Li4uREVGQVVMVF9PUFRJT05TLFxuXHRcdFx0Li4ub3B0aW9ucyxcblx0XHR9O1xuXG5cdFx0aWYgKCAnbWF4TGVhZlNpemUnIGluIG9wdGlvbnMgKSB7XG5cblx0XHRcdGNvbnNvbGUud2FybiggJ0JWSDogXCJtYXhMZWFmU2l6ZVwiIG9wdGlvbiBoYXMgYmVlbiBkZXByZWNhdGVkLiBVc2UgXCJ0YXJnZXRMZWFmU2l6ZVwiLCBpbnN0ZWFkLicgKTtcblx0XHRcdG9wdGlvbnMgPSB7XG5cdFx0XHRcdC4uLm9wdGlvbnMsXG5cdFx0XHRcdHRhcmdldExlYWZTaXplOiBvcHRpb25zLm1heExlYWZTaXplLFxuXHRcdFx0fTtcblxuXHRcdH1cblxuXHRcdGJ1aWxkUGFja2VkVHJlZSggdGhpcywgb3B0aW9ucyApO1xuXG5cdH1cblxuXHRnZXRSb290UmFuZ2VzKCAvKiByYW5nZSAqLyApIHtcblxuXHRcdC8vIFRPRE86IGNhbiB3ZSBhdm9pZCBwYXNzaW5nIHJhbmdlIGluIGhlcmU/XG5cdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIOiBnZXRSb290UmFuZ2VzKCkgbm90IGltcGxlbWVudGVkJyApO1xuXG5cdH1cblxuXHQvLyB3cml0ZSB0aGUgaS10aCBwcmltaXRpdmUgYm91bmRzIGluIGEgNi12YWx1ZSBtaW4gLyBtYXggZm9ybWF0IHRvIHRoZSBidWZmZXJcblx0Ly8gc3RhcnRpbmcgYXQgdGhlIGdpdmVuIFwid3JpdGVPZmZzZXRcIlxuXHR3cml0ZVByaW1pdGl2ZUJvdW5kcyggLyogaSwgYnVmZmVyLCB3cml0ZU9mZnNldCAqLyApIHtcblxuXHRcdHRocm93IG5ldyBFcnJvciggJ0JWSDogd3JpdGVQcmltaXRpdmVCb3VuZHMoKSBub3QgaW1wbGVtZW50ZWQnICk7XG5cblx0fVxuXG5cdC8vIHdyaXRlcyB0aGUgdW5pb24gYm91bmRzIG9mIGFsbCBwcmltaXRpdmVzIGluIHRoZSBnaXZlbiByYW5nZSBpbiBhIG1pbiAvIG1heCBmb3JtYXRcblx0Ly8gdG8gdGhlIGJ1ZmZlclxuXHR3cml0ZVByaW1pdGl2ZVJhbmdlQm91bmRzKCBvZmZzZXQsIGNvdW50LCB0YXJnZXRCdWZmZXIsIGJhc2VJbmRleCApIHtcblxuXHRcdC8vIEluaXRpYWxpemUgYm91bmRzXG5cdFx0bGV0IG1pblggPSBJbmZpbml0eTtcblx0XHRsZXQgbWluWSA9IEluZmluaXR5O1xuXHRcdGxldCBtaW5aID0gSW5maW5pdHk7XG5cdFx0bGV0IG1heFggPSAtIEluZmluaXR5O1xuXHRcdGxldCBtYXhZID0gLSBJbmZpbml0eTtcblx0XHRsZXQgbWF4WiA9IC0gSW5maW5pdHk7XG5cblx0XHQvLyBjb21wdXRlIHVuaW9uIG9mIGFsbCBib3VuZHNcblx0XHRmb3IgKCBsZXQgaSA9IG9mZnNldCwgZW5kID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBlbmQ7IGkgKysgKSB7XG5cblx0XHRcdHRoaXMud3JpdGVQcmltaXRpdmVCb3VuZHMoIGksIF90ZW1wQnVmZmVyLCAwICk7XG5cblx0XHRcdC8vIGNvbXB1dGUgdW5pb25cblx0XHRcdGNvbnN0IFsgbHgsIGx5LCBseiwgcngsIHJ5LCByeiBdID0gX3RlbXBCdWZmZXI7XG5cdFx0XHRpZiAoIGx4IDwgbWluWCApIG1pblggPSBseDtcblx0XHRcdGlmICggcnggPiBtYXhYICkgbWF4WCA9IHJ4O1xuXHRcdFx0aWYgKCBseSA8IG1pblkgKSBtaW5ZID0gbHk7XG5cdFx0XHRpZiAoIHJ5ID4gbWF4WSApIG1heFkgPSByeTtcblx0XHRcdGlmICggbHogPCBtaW5aICkgbWluWiA9IGx6O1xuXHRcdFx0aWYgKCByeiA+IG1heFogKSBtYXhaID0gcno7XG5cblx0XHR9XG5cblx0XHQvLyB3cml0ZSBib3VuZHNcblx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDAgXSA9IG1pblg7XG5cdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyAxIF0gPSBtaW5ZO1xuXHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgMiBdID0gbWluWjtcblx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDMgXSA9IG1heFg7XG5cdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyA0IF0gPSBtYXhZO1xuXHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgNSBdID0gbWF4WjtcblxuXHRcdHJldHVybiB0YXJnZXRCdWZmZXI7XG5cblx0fVxuXG5cdGNvbXB1dGVQcmltaXRpdmVCb3VuZHMoIG9mZnNldCwgY291bnQsIHRhcmdldEJ1ZmZlciApIHtcblxuXHRcdGNvbnN0IGJvdW5kc09mZnNldCA9IHRhcmdldEJ1ZmZlci5vZmZzZXQgfHwgMDtcblx0XHRmb3IgKCBsZXQgaSA9IG9mZnNldCwgZW5kID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBlbmQ7IGkgKysgKSB7XG5cblx0XHRcdHRoaXMud3JpdGVQcmltaXRpdmVCb3VuZHMoIGksIF90ZW1wQnVmZmVyLCAwICk7XG5cblx0XHRcdC8vIGNvbnN0cnVjdGlvbiBwcmltaXRpdmUgYm91bmRzIHJlcXVpcmVzIGEgY2VudGVyICsgaGFsZiBleHRlbnRzIGZvcm1hdFxuXHRcdFx0Y29uc3QgWyBseCwgbHksIGx6LCByeCwgcnksIHJ6IF0gPSBfdGVtcEJ1ZmZlcjtcblxuXHRcdFx0Y29uc3QgY3ggPSAoIGx4ICsgcnggKSAvIDI7XG5cdFx0XHRjb25zdCBjeSA9ICggbHkgKyByeSApIC8gMjtcblx0XHRcdGNvbnN0IGN6ID0gKCBseiArIHJ6ICkgLyAyO1xuXG5cdFx0XHRjb25zdCBoeCA9ICggcnggLSBseCApIC8gMjtcblx0XHRcdGNvbnN0IGh5ID0gKCByeSAtIGx5ICkgLyAyO1xuXHRcdFx0Y29uc3QgaHogPSAoIHJ6IC0gbHogKSAvIDI7XG5cblx0XHRcdGNvbnN0IGJhc2VJbmRleCA9ICggaSAtIGJvdW5kc09mZnNldCApICogNjtcblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgMCBdID0gY3g7XG5cdFx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDEgXSA9IGh4ICsgKCBNYXRoLmFicyggY3ggKSArIGh4ICkgKiBGTE9BVDMyX0VQU0lMT047XG5cdFx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDIgXSA9IGN5O1xuXHRcdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyAzIF0gPSBoeSArICggTWF0aC5hYnMoIGN5ICkgKyBoeSApICogRkxPQVQzMl9FUFNJTE9OO1xuXHRcdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyA0IF0gPSBjejtcblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgNSBdID0gaHogKyAoIE1hdGguYWJzKCBjeiApICsgaHogKSAqIEZMT0FUMzJfRVBTSUxPTjtcblxuXHRcdH1cblxuXHRcdHJldHVybiB0YXJnZXRCdWZmZXI7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBBZGp1c3RzIGFsbCBwcmltaXRpdmUgb2Zmc2V0cyBzdG9yZWQgaW4gdGhlIEJWSCBsZWFmIG5vZGVzIGJ5IHRoZSBnaXZlbiB2YWx1ZS4gVXNlZnVsIHdoZW5cblx0ICogZ2VvbWV0cnkgYnVmZmVycyBoYXZlIGJlZW4gc2hpZnRlZCBvciBjb21wYWN0ZWQgKGUuZy4gd2hlbiBtZXJnaW5nIGdlb21ldHJpZXMpLlxuXHQgKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0XG5cdCAqL1xuXHRzaGlmdFByaW1pdGl2ZU9mZnNldHMoIG9mZnNldCApIHtcblxuXHRcdGNvbnN0IGluZGlyZWN0QnVmZmVyID0gdGhpcy5faW5kaXJlY3RCdWZmZXI7XG5cdFx0aWYgKCBpbmRpcmVjdEJ1ZmZlciApIHtcblxuXHRcdFx0Ly8gdGhlIG9mZnNldHMgYXJlIGVtYmVkZGVkIGluIHRoZSBpbmRpcmVjdCBidWZmZXJcblx0XHRcdGZvciAoIGxldCBpID0gMCwgbCA9IGluZGlyZWN0QnVmZmVyLmxlbmd0aDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0aW5kaXJlY3RCdWZmZXJbIGkgXSArPSBvZmZzZXQ7XG5cblx0XHRcdH1cblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdC8vIG9mZnNldHMgYXJlIGVtYmVkZGVkIGluIHRoZSBsZWFmIG5vZGVzXG5cdFx0XHRjb25zdCByb290cyA9IHRoaXMuX3Jvb3RzO1xuXHRcdFx0Zm9yICggbGV0IHJvb3RJbmRleCA9IDA7IHJvb3RJbmRleCA8IHJvb3RzLmxlbmd0aDsgcm9vdEluZGV4ICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IHJvb3QgPSByb290c1sgcm9vdEluZGV4IF07XG5cdFx0XHRcdGNvbnN0IHVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCByb290ICk7XG5cdFx0XHRcdGNvbnN0IHVpbnQxNkFycmF5ID0gbmV3IFVpbnQxNkFycmF5KCByb290ICk7XG5cdFx0XHRcdGNvbnN0IHRvdGFsTm9kZXMgPSByb290LmJ5dGVMZW5ndGggLyBCWVRFU19QRVJfTk9ERTtcblx0XHRcdFx0Zm9yICggbGV0IG5vZGUgPSAwOyBub2RlIDwgdG90YWxOb2Rlczsgbm9kZSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG5vZGUzMkluZGV4ID0gVUlOVDMyX1BFUl9OT0RFICogbm9kZTtcblx0XHRcdFx0XHRjb25zdCBub2RlMTZJbmRleCA9IDIgKiBub2RlMzJJbmRleDtcblx0XHRcdFx0XHRpZiAoIElTX0xFQUYoIG5vZGUxNkluZGV4LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdFx0XHQvLyBvZmZzZXQgdmFsdWVcblx0XHRcdFx0XHRcdHVpbnQzMkFycmF5WyBub2RlMzJJbmRleCArIDYgXSArPSBvZmZzZXQ7XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBUcmF2ZXJzZXMgYWxsIG5vZGVzIG9mIHRoZSBCVkgsIGludm9raW5nIGEgY2FsbGJhY2sgZm9yIGVhY2ggbm9kZS5cblx0ICpcblx0ICogRm9yIGxlYWYgbm9kZXMgdGhlIGNhbGxiYWNrIHJlY2VpdmVzIGAoIGRlcHRoLCBpc0xlYWYsIGJvdW5kaW5nRGF0YSwgb2Zmc2V0LCBjb3VudCApYC5cblx0ICogRm9yIGludGVybmFsIG5vZGVzIGl0IHJlY2VpdmVzIGAoIGRlcHRoLCBpc0xlYWYsIGJvdW5kaW5nRGF0YSwgc3BsaXRBeGlzIClgIGFuZCBtYXlcblx0ICogcmV0dXJuIGB0cnVlYCB0byBzdG9wIGRlc2NlbmRpbmcgaW50byB0aGF0IG5vZGUncyBjaGlsZHJlbi5cblx0ICpcblx0ICogQHBhcmFtIHtGdW5jdGlvbn0gY2FsbGJhY2tcblx0ICogQHBhcmFtIHtudW1iZXJ9IFtyb290SW5kZXg9MF1cblx0ICovXG5cdHRyYXZlcnNlKCBjYWxsYmFjaywgcm9vdEluZGV4ID0gMCApIHtcblxuXHRcdEJWSFRyYXZlcnNhbEhlbHBlci5zZXRCVkgoIHRoaXMsIHJvb3RJbmRleCApO1xuXHRcdEJWSFRyYXZlcnNhbEhlbHBlci50cmF2ZXJzZSggY2FsbGJhY2sgKTtcblx0XHRCVkhUcmF2ZXJzYWxIZWxwZXIucmVzZXQoKTtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJlZml0cyBhbGwgQlZIIG5vZGUgYm91bmRzIHRvIHJlZmxlY3QgdGhlIGN1cnJlbnQgcHJpbWl0aXZlIHBvc2l0aW9ucy4gRmFzdGVyIHRoYW5cblx0ICogcmVidWlsZGluZyB0aGUgQlZIIGJ1dCBwcm9kdWNlcyBhIGxlc3Mgb3B0aW1hbCB0cmVlIGFmdGVyIGxhcmdlIHZlcnRleCBkZWZvcm1hdGlvbnMuXG5cdCAqL1xuXHRyZWZpdCggLyogbm9kZUluZGljZXMgPSBudWxsICovICkge1xuXG5cdFx0Ly8gVE9ETzogYWRkIHN1cHBvcnQgZm9yIFwibm9kZUluZGljZXNcIlxuXHRcdC8vIGlmICggbm9kZUluZGljZXMgJiYgQXJyYXkuaXNBcnJheSggbm9kZUluZGljZXMgKSApIHtcblxuXHRcdC8vIFx0bm9kZUluZGljZXMgPSBuZXcgU2V0KCBub2RlSW5kaWNlcyApO1xuXG5cdFx0Ly8gfVxuXG5cdFx0Y29uc3Qgcm9vdHMgPSB0aGlzLl9yb290cztcblx0XHRmb3IgKCBsZXQgcm9vdEluZGV4ID0gMCwgcm9vdENvdW50ID0gcm9vdHMubGVuZ3RoOyByb290SW5kZXggPCByb290Q291bnQ7IHJvb3RJbmRleCArKyApIHtcblxuXHRcdFx0Y29uc3QgYnVmZmVyID0gcm9vdHNbIHJvb3RJbmRleCBdO1xuXHRcdFx0Y29uc3QgdWludDMyQXJyYXkgPSBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApO1xuXHRcdFx0Y29uc3QgdWludDE2QXJyYXkgPSBuZXcgVWludDE2QXJyYXkoIGJ1ZmZlciApO1xuXHRcdFx0Y29uc3QgZmxvYXQzMkFycmF5ID0gbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICk7XG5cdFx0XHRjb25zdCB0b3RhbE5vZGVzID0gYnVmZmVyLmJ5dGVMZW5ndGggLyBCWVRFU19QRVJfTk9ERTtcblxuXHRcdFx0Ly8gVHJhdmVyc2Ugbm9kZXMgZnJvbSByaWdodCB0byBsZWZ0IHNvIGNoaWxkcmVuIGFyZSB1cGRhdGVkIGJlZm9yZSBwYXJlbnRzXG5cdFx0XHRmb3IgKCBsZXQgbm9kZUluZGV4ID0gdG90YWxOb2RlcyAtIDE7IG5vZGVJbmRleCA+PSAwOyBub2RlSW5kZXggLS0gKSB7XG5cblx0XHRcdFx0Y29uc3Qgbm9kZUluZGV4MzIgPSBub2RlSW5kZXggKiBVSU5UMzJfUEVSX05PREU7XG5cdFx0XHRcdGNvbnN0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXHRcdFx0XHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblxuXHRcdFx0XHRpZiAoIGlzTGVhZiApIHtcblxuXHRcdFx0XHRcdC8vIGdldCB0aGUgYm91bmRzXG5cdFx0XHRcdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdFx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0XHRcdFx0XHR0aGlzLndyaXRlUHJpbWl0aXZlUmFuZ2VCb3VuZHMoIG9mZnNldCwgY291bnQsIF90ZW1wQnVmZmVyLCAwICk7XG5cblx0XHRcdFx0XHQvLyB3cml0ZSBkaXJlY3RseSB0byBub2RlIGJvdW5kcyAoYWxyZWFkeSBpbiBtaW4vbWF4IGZvcm1hdClcblx0XHRcdFx0XHRmbG9hdDMyQXJyYXkuc2V0KCBfdGVtcEJ1ZmZlciwgbm9kZUluZGV4MzIgKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0Y29uc3QgbGVmdCA9IExFRlRfTk9ERSggbm9kZUluZGV4MzIgKTtcblx0XHRcdFx0XHRjb25zdCByaWdodCA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXG5cdFx0XHRcdFx0Ly8gVW5pb24gdGhlIGJvdW5kcyBvZiBsZWZ0IGFuZCByaWdodCBjaGlsZHJlblxuXHRcdFx0XHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRcdGNvbnN0IGxlZnRNaW4gPSBmbG9hdDMyQXJyYXlbIGxlZnQgKyBpIF07XG5cdFx0XHRcdFx0XHRjb25zdCBsZWZ0TWF4ID0gZmxvYXQzMkFycmF5WyBsZWZ0ICsgaSArIDMgXTtcblx0XHRcdFx0XHRcdGNvbnN0IHJpZ2h0TWluID0gZmxvYXQzMkFycmF5WyByaWdodCArIGkgXTtcblx0XHRcdFx0XHRcdGNvbnN0IHJpZ2h0TWF4ID0gZmxvYXQzMkFycmF5WyByaWdodCArIGkgKyAzIF07XG5cblx0XHRcdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyBpIF0gPSBsZWZ0TWluIDwgcmlnaHRNaW4gPyBsZWZ0TWluIDogcmlnaHRNaW47XG5cdFx0XHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgaSArIDMgXSA9IGxlZnRNYXggPiByaWdodE1heCA/IGxlZnRNYXggOiByaWdodE1heDtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9XG5cblx0LyoqXG5cdCAqIENvbXB1dGVzIHRoZSBheGlzLWFsaWduZWQgYm91bmRpbmcgYm94IG9mIGFsbCBwcmltaXRpdmVzIGluIHRoZSBCVkguXG5cdCAqIEBwYXJhbSB7Qm94M30gdGFyZ2V0IC0gVGFyZ2V0IGJveCB0byB3cml0ZSB0aGUgcmVzdWx0IGludG8uXG5cdCAqIEByZXR1cm5zIHtCb3gzfVxuXHQgKi9cblx0Z2V0Qm91bmRpbmdCb3goIHRhcmdldCApIHtcblxuXHRcdHRhcmdldC5tYWtlRW1wdHkoKTtcblxuXHRcdGNvbnN0IHJvb3RzID0gdGhpcy5fcm9vdHM7XG5cdFx0cm9vdHMuZm9yRWFjaCggYnVmZmVyID0+IHtcblxuXHRcdFx0YXJyYXlUb0JveCggMCwgbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICksIF90ZW1wQm94ICk7XG5cdFx0XHR0YXJnZXQudW5pb24oIF90ZW1wQm94ICk7XG5cblx0XHR9ICk7XG5cblx0XHRyZXR1cm4gdGFyZ2V0O1xuXG5cdH1cblxuXHQvKipcblx0ICogQSBnZW5lcmFsaXplZCB0cmF2ZXJzYWwgZnVuY3Rpb24gZm9yIHBlcmZvcm1pbmcgc3BhdGlhbCBxdWVyaWVzIGFnYWluc3QgdGhlIEJWSC4gUmV0dXJuc1xuXHQgKiBgdHJ1ZWAgYXMgc29vbiBhcyBhIHByaW1pdGl2ZSBoYXMgYmVlbiByZXBvcnRlZCBhcyBpbnRlcnNlY3RlZC4gVGhlIHRyZWUgaXMgdHJhdmVyc2VkXG5cdCAqIGRlcHRoLWZpcnN0OyBgYm91bmRzVHJhdmVyc2VPcmRlcmAgY29udHJvbHMgd2hpY2ggY2hpbGQgaXMgdmlzaXRlZCBmaXJzdC4gUmV0dXJuaW5nXG5cdCAqIGBDT05UQUlORURgIGZyb20gYGludGVyc2VjdHNCb3VuZHNgIHNraXBzIGZ1cnRoZXIgY2hpbGQgdHJhdmVyc2FsIGFuZCBpbnRlcnNlY3RzIGFsbFxuXHQgKiBwcmltaXRpdmVzIGluIHRoYXQgc3VidHJlZSBpbW1lZGlhdGVseS5cblx0ICpcblx0ICogQHBhcmFtIHtPYmplY3R9IGNhbGxiYWNrc1xuXHQgKiBAcGFyYW0ge0ludGVyc2VjdHNCb3VuZHNDYWxsYmFja30gY2FsbGJhY2tzLmludGVyc2VjdHNCb3VuZHNcblx0ICogQHBhcmFtIHtJbnRlcnNlY3RzUmFuZ2VDYWxsYmFja30gW2NhbGxiYWNrcy5pbnRlcnNlY3RzUmFuZ2VdXG5cdCAqIEBwYXJhbSB7Qm91bmRzVHJhdmVyc2VPcmRlckNhbGxiYWNrfSBbY2FsbGJhY2tzLmJvdW5kc1RyYXZlcnNlT3JkZXJdXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0Ly8gVE9ETzogc2VlIGlmIHdlIGNhbiBnZXQgcmlkIG9mIFwiaXRlcmF0ZUZ1bmNcIiBoZXJlIGFzIHdlbGwgYXMgdGhlIHByaW1pdGl2ZSBzbyB0aGUgZnVuY3Rpb25cblx0Ly8gQVBJIGFsaWducyB3aXRoIHRoZSBcInNoYXBlY2FzdFwiIGltcGxlbWVudGF0aW9uXG5cdHNoYXBlY2FzdCggY2FsbGJhY2tzICkge1xuXG5cdFx0Ly8gVE9ETzogY2FuIHdlIGdldCByaWQgb2YgXCJzY3JhdGNoUHJpbWl0aXZlXCIgYW5kIC8gb3IgXCJpdGVyYXRlXCI/IE9yIG1lcmdlIHRoZW0gc29tZWhvd1xuXHRcdGxldCB7XG5cdFx0XHRib3VuZHNUcmF2ZXJzZU9yZGVyLFxuXHRcdFx0aW50ZXJzZWN0c0JvdW5kcyxcblx0XHRcdGludGVyc2VjdHNSYW5nZSxcblx0XHRcdGludGVyc2VjdHNQcmltaXRpdmUsXG5cdFx0XHRzY3JhdGNoUHJpbWl0aXZlLFxuXHRcdFx0aXRlcmF0ZSxcblx0XHR9ID0gY2FsbGJhY2tzO1xuXG5cdFx0Ly8gd3JhcCB0aGUgaW50ZXJzZWN0c1JhbmdlIGZ1bmN0aW9uXG5cdFx0aWYgKCBpbnRlcnNlY3RzUmFuZ2UgJiYgaW50ZXJzZWN0c1ByaW1pdGl2ZSApIHtcblxuXHRcdFx0Y29uc3Qgb3JpZ2luYWxJbnRlcnNlY3RzUmFuZ2UgPSBpbnRlcnNlY3RzUmFuZ2U7XG5cdFx0XHRpbnRlcnNlY3RzUmFuZ2UgPSAoIG9mZnNldCwgY291bnQsIGNvbnRhaW5lZCwgZGVwdGgsIG5vZGVJbmRleCApID0+IHtcblxuXHRcdFx0XHRpZiAoICEgb3JpZ2luYWxJbnRlcnNlY3RzUmFuZ2UoIG9mZnNldCwgY291bnQsIGNvbnRhaW5lZCwgZGVwdGgsIG5vZGVJbmRleCApICkge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGl0ZXJhdGUoIG9mZnNldCwgY291bnQsIHRoaXMsIGludGVyc2VjdHNQcmltaXRpdmUsIGNvbnRhaW5lZCwgZGVwdGgsIHNjcmF0Y2hQcmltaXRpdmUgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdH07XG5cblx0XHR9IGVsc2UgaWYgKCAhIGludGVyc2VjdHNSYW5nZSApIHtcblxuXHRcdFx0aWYgKCBpbnRlcnNlY3RzUHJpbWl0aXZlICkge1xuXG5cdFx0XHRcdGludGVyc2VjdHNSYW5nZSA9ICggb2Zmc2V0LCBjb3VudCwgY29udGFpbmVkLCBkZXB0aCApID0+IHtcblxuXHRcdFx0XHRcdHJldHVybiBpdGVyYXRlKCBvZmZzZXQsIGNvdW50LCB0aGlzLCBpbnRlcnNlY3RzUHJpbWl0aXZlLCBjb250YWluZWQsIGRlcHRoLCBzY3JhdGNoUHJpbWl0aXZlICk7XG5cblx0XHRcdFx0fTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2UgPSAoIG9mZnNldCwgY291bnQsIGNvbnRhaW5lZCApID0+IHtcblxuXHRcdFx0XHRcdHJldHVybiBjb250YWluZWQ7XG5cblx0XHRcdFx0fTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gcnVuIHNoYXBlY2FzdFxuXHRcdGxldCByZXN1bHQgPSBmYWxzZTtcblx0XHRsZXQgbm9kZU9mZnNldCA9IDA7XG5cdFx0Y29uc3Qgcm9vdHMgPSB0aGlzLl9yb290cztcblx0XHRmb3IgKCBsZXQgaSA9IDAsIGwgPSByb290cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCByb290ID0gcm9vdHNbIGkgXTtcblx0XHRcdHJlc3VsdCA9IHNoYXBlY2FzdEZ1bmMoIHRoaXMsIGksIGludGVyc2VjdHNCb3VuZHMsIGludGVyc2VjdHNSYW5nZSwgYm91bmRzVHJhdmVyc2VPcmRlciwgbm9kZU9mZnNldCApO1xuXG5cdFx0XHRpZiAoIHJlc3VsdCApIHtcblxuXHRcdFx0XHRicmVhaztcblxuXHRcdFx0fVxuXG5cdFx0XHRub2RlT2Zmc2V0ICs9IHJvb3QuYnl0ZUxlbmd0aCAvIEJZVEVTX1BFUl9OT0RFO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFNpbXVsdGFuZW91c2x5IHRyYXZlcnNlcyB0d28gQlZIIHN0cnVjdHVyZXMgdG8gZmluZCBpbnRlcnNlY3RpbmcgcHJpbWl0aXZlIHBhaXJzLiBSZXR1cm5zXG5cdCAqIGB0cnVlYCBhcyBzb29uIGFzIGFueSBpbnRlcnNlY3Rpb24gaXMgcmVwb3J0ZWQuIEJvdGggdHJlZXMgYXJlIHRyYXZlcnNlZCBkZXB0aC1maXJzdCB3aXRoXG5cdCAqIGFsdGVybmF0aW5nIGRlc2NlbnQuIGBtYXRyaXhUb0xvY2FsYCB0cmFuc2Zvcm1zIGBvdGhlckJ2aGAgaW50byB0aGUgbG9jYWwgc3BhY2Ugb2YgdGhpcyBCVkguXG5cdCAqXG5cdCAqIEBwYXJhbSB7QlZIfSBvdGhlckJ2aFxuXHQgKiBAcGFyYW0ge01hdHJpeDR9IG1hdHJpeFRvTG9jYWxcblx0ICogQHBhcmFtIHtPYmplY3R9IGNhbGxiYWNrc1xuXHQgKiBAcGFyYW0ge0ludGVyc2VjdHNSYW5nZXNDYWxsYmFja30gY2FsbGJhY2tzLmludGVyc2VjdHNSYW5nZXNcblx0ICogQHJldHVybnMge2Jvb2xlYW59XG5cdCAqL1xuXHRidmhjYXN0KCBvdGhlckJ2aCwgbWF0cml4VG9Mb2NhbCwgY2FsbGJhY2tzICkge1xuXG5cdFx0bGV0IHsgaW50ZXJzZWN0c1JhbmdlcyB9ID0gY2FsbGJhY2tzO1xuXHRcdHJldHVybiBidmhjYXN0KCB0aGlzLCBvdGhlckJ2aCwgbWF0cml4VG9Mb2NhbCwgaW50ZXJzZWN0c1JhbmdlcyApO1xuXG5cblx0fVxuXG59XG4iLCAiLy8gU3BsaXQgc3RyYXRlZ3kgY29uc3RhbnRzXG5cbi8qKlxuICogT3B0aW9uIGZvciBzcGxpdHRpbmcgZWFjaCBCVkggbm9kZSBkb3duIHRoZSBjZW50ZXIgb2YgdGhlIGxvbmdlc3QgYXhpcyBvZiB0aGUgYm91bmRzLlxuICpcbiAqIFRoaXMgaXMgdGhlIGZhc3Rlc3QgY29uc3RydWN0aW9uIG9wdGlvbiBhbmQgd2lsbCB5aWVsZCBhIGdvb2QsIHBlcmZvcm1hbnQgYm91bmRzLlxuICogQHR5cGUge251bWJlcn1cbiAqL1xuZXhwb3J0IGNvbnN0IENFTlRFUiA9IDA7XG5cbi8qKlxuICogT3B0aW9uIGZvciBzcGxpdHRpbmcgZWFjaCBCVkggbm9kZSBhdCB0aGUgYXZlcmFnZSBwb2ludCBhbG9uZyB0aGUgbG9uZ2VzdCBheGlzIGZvclxuICogYWxsIHRyaWFuZ2xlIGNlbnRyb2lkcyBpbiB0aGUgYm91bmRzLlxuICpcbiAqIFRoaXMgc3RyYXRlZ3kgbWF5IGJlIGJldHRlciB0aGFuIGBDRU5URVJgIHdpdGggc29tZSBnZW9tZXRyeS5cbiAqIEB0eXBlIHtudW1iZXJ9XG4gKi9cbmV4cG9ydCBjb25zdCBBVkVSQUdFID0gMTtcblxuLyoqXG4gKiBPcHRpb24gdG8gdXNlIGEgU3VyZmFjZSBBcmVhIEhldXJpc3RpYyB0byBzcGxpdCB0aGUgYm91bmRzIG1vcmUgb3B0aW1hbGx5LiBUaGlzIFNBSFxuICogaW1wbGVtZW50YXRpb24gdGVzdHMgOCBkaXNjcmV0ZSBzcGxpdHMgaW4gZWFjaCBub2RlIGFsb25nIGVhY2ggYXhpcyB0byBkZXRlcm1pbmVcbiAqIHdoaWNoIHNwbGl0IGlzIHRoZSBsb3dlc3QgY29zdCwgb3IgZXZlcnkgcHJpbWl0aXZlIGNlbnRlciBpbiBzbWFsbCBub2Rlcy5cbiAqXG4gKiBUaGlzIGlzIHRoZSBzbG93ZXN0IGNvbnN0cnVjdGlvbiBvcHRpb24gYnV0IHdpbGwgeWllbGQgdGhlIGJlc3QgYm91bmRzIG9mIHRoZSB0aHJlZVxuICogb3B0aW9ucyBhbmQgdXNlIHRoZSBsZWFzdCBtZW1vcnkuXG4gKiBAdHlwZSB7bnVtYmVyfVxuICovXG5leHBvcnQgY29uc3QgU0FIID0gMjtcblxuLy8gVHJhdmVyc2FsIGNvbnN0YW50c1xuXG4vKipcbiAqIEluZGljYXRlcyB0aGUgc2hhcGUgZGlkIG5vdCBpbnRlcnNlY3QgdGhlIGdpdmVuIGJvdW5kaW5nIGJveC5cbiAqIEB0eXBlIHtudW1iZXJ9XG4gKi9cbmV4cG9ydCBjb25zdCBOT1RfSU5URVJTRUNURUQgPSAwO1xuXG4vKipcbiAqIEluZGljYXRlcyB0aGUgc2hhcGUgZGlkIGludGVyc2VjdCB0aGUgZ2l2ZW4gYm91bmRpbmcgYm94LlxuICogQHR5cGUge251bWJlcn1cbiAqL1xuZXhwb3J0IGNvbnN0IElOVEVSU0VDVEVEID0gMTtcblxuLyoqXG4gKiBJbmRpY2F0ZSB0aGUgc2hhcGUgZW50aXJlbHkgY29udGFpbnMgdGhlIGdpdmVuIGJvdW5kaW5nIGJveC5cbiAqIEB0eXBlIHtudW1iZXJ9XG4gKi9cbmV4cG9ydCBjb25zdCBDT05UQUlORUQgPSAyO1xuXG4vKipcbiAqIEluZGljYXRlcyB0aGUgc2hhcGUgaW50ZXJzZWN0ZWQgdGhlIGdpdmVuIHJhbmdlIGFuZCB0aGUgdHJhdmVyc2FsIHNob3VsZCBzdG9wLlxuICogQHR5cGUge251bWJlcn1cbiAqL1xuZXhwb3J0IGNvbnN0IFNUT1BfVFJBVkVSU0FMID0gMztcblxuLy8gU0FIIGNvc3QgY29uc3RhbnRzXG4vLyBUT0RPOiBob25lIHRoZXNlIGNvc3RzIG1vcmUuIFRoZSByZWxhdGl2ZSBkaWZmZXJlbmNlIGJldHdlZW4gdGhlbSBzaG91bGQgYmUgdGhlXG4vLyBkaWZmZXJlbmNlIGluIG1lYXN1cmVkIHRpbWUgdG8gcGVyZm9ybSBhIHByaW1pdGl2ZSBpbnRlcnNlY3Rpb24gdnMgdHJhdmVyc2luZ1xuLy8gYm91bmRzLlxuLy8gVE9ETzogY291bGQgYmUgdHVuZWQgcGVyIHByaW1pdGl2ZSB0eXBlICh0cmlhbmdsZXMgdnMgbGluZXMgdnMgcG9pbnRzKVxuZXhwb3J0IGNvbnN0IFBSSU1JVElWRV9JTlRFUlNFQ1RfQ09TVCA9IDEuMjU7XG5leHBvcnQgY29uc3QgVFJBVkVSU0FMX0NPU1QgPSAxO1xuXG5cbi8vIEJ1aWxkIGNvbnN0YW50c1xuZXhwb3J0IGNvbnN0IEJZVEVTX1BFUl9OT0RFID0gNiAqIDQgKyA0ICsgNDtcbmV4cG9ydCBjb25zdCBVSU5UMzJfUEVSX05PREUgPSBCWVRFU19QRVJfTk9ERSAvIDQ7XG5leHBvcnQgY29uc3QgSVNfTEVBRk5PREVfRkxBRyA9IDB4RkZGRjtcblxuLy8gQml0IG1hc2tzIGZvciAzMiBiaXQgbm9kZSBkYXRhXG5leHBvcnQgY29uc3QgTEVBRk5PREVfTUFTS18zMiA9IElTX0xFQUZOT0RFX0ZMQUcgPDwgMTY7XG5cbi8vIEVQU0lMT04gZm9yIGNvbXB1dGluZyBmbG9hdGluZyBwb2ludCBlcnJvciBkdXJpbmcgYnVpbGRcbi8vIGh0dHBzOi8vZW4ud2lraXBlZGlhLm9yZy93aWtpL01hY2hpbmVfZXBzaWxvbiNWYWx1ZXNfZm9yX3N0YW5kYXJkX2hhcmR3YXJlX2Zsb2F0aW5nX3BvaW50X2FyaXRobWV0aWNzXG5leHBvcnQgY29uc3QgRkxPQVQzMl9FUFNJTE9OID0gTWF0aC5wb3coIDIsIC0gMjQgKTtcblxuZXhwb3J0IGNvbnN0IFNLSVBfR0VORVJBVElPTiA9IFN5bWJvbCggJ1NLSVBfR0VORVJBVElPTicgKTtcblxuZXhwb3J0IGNvbnN0IERFRkFVTFRfT1BUSU9OUyA9IHtcblx0c3RyYXRlZ3k6IENFTlRFUixcblx0bWF4RGVwdGg6IDQwLFxuXHR0YXJnZXRMZWFmU2l6ZTogMTAsXG5cdHVzZVNoYXJlZEFycmF5QnVmZmVyOiBmYWxzZSxcblx0c2V0Qm91bmRpbmdCb3g6IHRydWUsXG5cdG9uUHJvZ3Jlc3M6IG51bGwsXG5cdGluZGlyZWN0OiBmYWxzZSxcblx0dmVyYm9zZTogdHJ1ZSxcblx0cmFuZ2U6IG51bGwsXG5cdFsgU0tJUF9HRU5FUkFUSU9OIF06IGZhbHNlLFxufTtcblxuIiwgImV4cG9ydCBmdW5jdGlvbiBhcnJheVRvQm94KCBub2RlSW5kZXgzMiwgYXJyYXksIHRhcmdldCApIHtcblxuXHR0YXJnZXQubWluLnggPSBhcnJheVsgbm9kZUluZGV4MzIgXTtcblx0dGFyZ2V0Lm1pbi55ID0gYXJyYXlbIG5vZGVJbmRleDMyICsgMSBdO1xuXHR0YXJnZXQubWluLnogPSBhcnJheVsgbm9kZUluZGV4MzIgKyAyIF07XG5cblx0dGFyZ2V0Lm1heC54ID0gYXJyYXlbIG5vZGVJbmRleDMyICsgMyBdO1xuXHR0YXJnZXQubWF4LnkgPSBhcnJheVsgbm9kZUluZGV4MzIgKyA0IF07XG5cdHRhcmdldC5tYXgueiA9IGFycmF5WyBub2RlSW5kZXgzMiArIDUgXTtcblxuXHRyZXR1cm4gdGFyZ2V0O1xuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBtYWtlRW1wdHlCb3VuZHMoIHRhcmdldCApIHtcblxuXHR0YXJnZXRbIDAgXSA9IHRhcmdldFsgMSBdID0gdGFyZ2V0WyAyIF0gPSBJbmZpbml0eTtcblx0dGFyZ2V0WyAzIF0gPSB0YXJnZXRbIDQgXSA9IHRhcmdldFsgNSBdID0gLSBJbmZpbml0eTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0TG9uZ2VzdEVkZ2VJbmRleCggYm91bmRzICkge1xuXG5cdGxldCBzcGxpdERpbUlkeCA9IC0gMTtcblx0bGV0IHNwbGl0RGlzdCA9IC0gSW5maW5pdHk7XG5cblx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdGNvbnN0IGRpc3QgPSBib3VuZHNbIGkgKyAzIF0gLSBib3VuZHNbIGkgXTtcblx0XHRpZiAoIGRpc3QgPiBzcGxpdERpc3QgKSB7XG5cblx0XHRcdHNwbGl0RGlzdCA9IGRpc3Q7XG5cdFx0XHRzcGxpdERpbUlkeCA9IGk7XG5cblx0XHR9XG5cblx0fVxuXG5cdHJldHVybiBzcGxpdERpbUlkeDtcblxufVxuXG4vLyBleHBhbmRzIHRoZSBnaXZlbiBib3VuZHMgYnkgdGhlIHByb3ZpZGVkIHByaW1pdGl2ZSBib3VuZHNcbmV4cG9ydCBmdW5jdGlvbiBleHBhbmRCeVByaW1pdGl2ZUJvdW5kcyggc3RhcnRJbmRleCwgcHJpbWl0aXZlQm91bmRzLCBib3VuZHMgKSB7XG5cblx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdGNvbnN0IHRDZW50ZXIgPSBwcmltaXRpdmVCb3VuZHNbIHN0YXJ0SW5kZXggKyAyICogZCBdO1xuXHRcdGNvbnN0IHRIYWxmID0gcHJpbWl0aXZlQm91bmRzWyBzdGFydEluZGV4ICsgMiAqIGQgKyAxIF07XG5cblx0XHRjb25zdCB0TWluID0gdENlbnRlciAtIHRIYWxmO1xuXHRcdGNvbnN0IHRNYXggPSB0Q2VudGVyICsgdEhhbGY7XG5cblx0XHRpZiAoIHRNaW4gPCBib3VuZHNbIGQgXSApIHtcblxuXHRcdFx0Ym91bmRzWyBkIF0gPSB0TWluO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCB0TWF4ID4gYm91bmRzWyBkICsgMyBdICkge1xuXG5cdFx0XHRib3VuZHNbIGQgKyAzIF0gPSB0TWF4O1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG4vLyBjb21wdXRlIGJvdW5kcyBzdXJmYWNlIGFyZWFcbmV4cG9ydCBmdW5jdGlvbiBjb21wdXRlU3VyZmFjZUFyZWEoIGJvdW5kcyApIHtcblxuXHRjb25zdCBkMCA9IGJvdW5kc1sgMyBdIC0gYm91bmRzWyAwIF07XG5cdGNvbnN0IGQxID0gYm91bmRzWyA0IF0gLSBib3VuZHNbIDEgXTtcblx0Y29uc3QgZDIgPSBib3VuZHNbIDUgXSAtIGJvdW5kc1sgMiBdO1xuXG5cdHJldHVybiAyICogKCBkMCAqIGQxICsgZDEgKiBkMiArIGQyICogZDAgKTtcblxufVxuIiwgImltcG9ydCB7IElTX0xFQUZOT0RFX0ZMQUcsIFVJTlQzMl9QRVJfTk9ERSB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5cbmV4cG9ydCBmdW5jdGlvbiBJU19MRUFGKCBuMTYsIHVpbnQxNkFycmF5ICkge1xuXG5cdHJldHVybiB1aW50MTZBcnJheVsgbjE2ICsgMTUgXSA9PT0gSVNfTEVBRk5PREVfRkxBRztcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gT0ZGU0VUKCBuMzIsIHVpbnQzMkFycmF5ICkge1xuXG5cdHJldHVybiB1aW50MzJBcnJheVsgbjMyICsgNiBdO1xuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBDT1VOVCggbjE2LCB1aW50MTZBcnJheSApIHtcblxuXHRyZXR1cm4gdWludDE2QXJyYXlbIG4xNiArIDE0IF07XG5cbn1cblxuLy8gUmV0dXJucyB0aGUgdWludDMyLWFsaWduZWQgb2Zmc2V0IG9mIHRoZSBsZWZ0IGNoaWxkIG5vZGUgZm9yIHBlcmZvcm1hbmNlXG5leHBvcnQgZnVuY3Rpb24gTEVGVF9OT0RFKCBuMzIgKSB7XG5cblx0cmV0dXJuIG4zMiArIFVJTlQzMl9QRVJfTk9ERTtcblxufVxuXG4vLyBSZXR1cm5zIHRoZSB1aW50MzItYWxpZ25lZCBvZmZzZXQgb2YgdGhlIHJpZ2h0IGNoaWxkIG5vZGUgZm9yIHBlcmZvcm1hbmNlXG5leHBvcnQgZnVuY3Rpb24gUklHSFRfTk9ERSggbjMyLCB1aW50MzJBcnJheSApIHtcblxuXHQvLyBzdG9yZWQgdmFsdWUgaXMgcmVsYXRpdmUgb2Zmc2V0IGZyb20gcGFyZW50LCBjb252ZXJ0IHRvIGFic29sdXRlIHVpbnQzMiBpbmRleFxuXHRjb25zdCByZWxhdGl2ZU9mZnNldCA9IHVpbnQzMkFycmF5WyBuMzIgKyA2IF07XG5cdHJldHVybiBuMzIgKyByZWxhdGl2ZU9mZnNldCAqIFVJTlQzMl9QRVJfTk9ERTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gU1BMSVRfQVhJUyggbjMyLCB1aW50MzJBcnJheSApIHtcblxuXHRyZXR1cm4gdWludDMyQXJyYXlbIG4zMiArIDcgXTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gQk9VTkRJTkdfREFUQV9JTkRFWCggbjMyICkge1xuXG5cdHJldHVybiBuMzI7XG5cbn1cbiIsICIvLyBjb21wdXRlcyB0aGUgdW5pb24gb2YgdGhlIGJvdW5kcyBvZiBhbGwgb2YgdGhlIGdpdmVuIHByaW1pdGl2ZXMgYW5kIHB1dHMgdGhlIHJlc3VsdGluZyBib3ggaW4gXCJ0YXJnZXRcIi5cbi8vIEEgYm91bmRpbmcgYm94IGlzIGNvbXB1dGVkIGZvciB0aGUgY2VudHJvaWRzIG9mIHRoZSBwcmltaXRpdmVzLCBhcyB3ZWxsLCBhbmQgcGxhY2VkIGluIFwiY2VudHJvaWRUYXJnZXRcIi5cbi8vIFRoZXNlIGFyZSBjb21wdXRlZCB0b2dldGhlciB0byBhdm9pZCByZWR1bmRhbnQgYWNjZXNzZXMgdG8gYm91bmRzIGFycmF5LlxuZXhwb3J0IGZ1bmN0aW9uIGdldEJvdW5kcyggcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCB0YXJnZXQsIGNlbnRyb2lkVGFyZ2V0ICkge1xuXG5cdGxldCBtaW54ID0gSW5maW5pdHk7XG5cdGxldCBtaW55ID0gSW5maW5pdHk7XG5cdGxldCBtaW56ID0gSW5maW5pdHk7XG5cdGxldCBtYXh4ID0gLSBJbmZpbml0eTtcblx0bGV0IG1heHkgPSAtIEluZmluaXR5O1xuXHRsZXQgbWF4eiA9IC0gSW5maW5pdHk7XG5cblx0bGV0IGNtaW54ID0gSW5maW5pdHk7XG5cdGxldCBjbWlueSA9IEluZmluaXR5O1xuXHRsZXQgY21pbnogPSBJbmZpbml0eTtcblx0bGV0IGNtYXh4ID0gLSBJbmZpbml0eTtcblx0bGV0IGNtYXh5ID0gLSBJbmZpbml0eTtcblx0bGV0IGNtYXh6ID0gLSBJbmZpbml0eTtcblxuXHRjb25zdCBib3VuZHNPZmZzZXQgPSBwcmltaXRpdmVCb3VuZHMub2Zmc2V0IHx8IDA7XG5cdGZvciAoIGxldCBpID0gKCBvZmZzZXQgLSBib3VuZHNPZmZzZXQgKSAqIDYsIGVuZCA9ICggb2Zmc2V0ICsgY291bnQgLSBib3VuZHNPZmZzZXQgKSAqIDY7IGkgPCBlbmQ7IGkgKz0gNiApIHtcblxuXHRcdGNvbnN0IGN4ID0gcHJpbWl0aXZlQm91bmRzWyBpICsgMCBdO1xuXHRcdGNvbnN0IGh4ID0gcHJpbWl0aXZlQm91bmRzWyBpICsgMSBdO1xuXHRcdGNvbnN0IGx4ID0gY3ggLSBoeDtcblx0XHRjb25zdCByeCA9IGN4ICsgaHg7XG5cdFx0aWYgKCBseCA8IG1pbnggKSBtaW54ID0gbHg7XG5cdFx0aWYgKCByeCA+IG1heHggKSBtYXh4ID0gcng7XG5cdFx0aWYgKCBjeCA8IGNtaW54ICkgY21pbnggPSBjeDtcblx0XHRpZiAoIGN4ID4gY21heHggKSBjbWF4eCA9IGN4O1xuXG5cdFx0Y29uc3QgY3kgPSBwcmltaXRpdmVCb3VuZHNbIGkgKyAyIF07XG5cdFx0Y29uc3QgaHkgPSBwcmltaXRpdmVCb3VuZHNbIGkgKyAzIF07XG5cdFx0Y29uc3QgbHkgPSBjeSAtIGh5O1xuXHRcdGNvbnN0IHJ5ID0gY3kgKyBoeTtcblx0XHRpZiAoIGx5IDwgbWlueSApIG1pbnkgPSBseTtcblx0XHRpZiAoIHJ5ID4gbWF4eSApIG1heHkgPSByeTtcblx0XHRpZiAoIGN5IDwgY21pbnkgKSBjbWlueSA9IGN5O1xuXHRcdGlmICggY3kgPiBjbWF4eSApIGNtYXh5ID0gY3k7XG5cblx0XHRjb25zdCBjeiA9IHByaW1pdGl2ZUJvdW5kc1sgaSArIDQgXTtcblx0XHRjb25zdCBoeiA9IHByaW1pdGl2ZUJvdW5kc1sgaSArIDUgXTtcblx0XHRjb25zdCBseiA9IGN6IC0gaHo7XG5cdFx0Y29uc3QgcnogPSBjeiArIGh6O1xuXHRcdGlmICggbHogPCBtaW56ICkgbWlueiA9IGx6O1xuXHRcdGlmICggcnogPiBtYXh6ICkgbWF4eiA9IHJ6O1xuXHRcdGlmICggY3ogPCBjbWlueiApIGNtaW56ID0gY3o7XG5cdFx0aWYgKCBjeiA+IGNtYXh6ICkgY21heHogPSBjejtcblxuXHR9XG5cblx0dGFyZ2V0WyAwIF0gPSBtaW54O1xuXHR0YXJnZXRbIDEgXSA9IG1pbnk7XG5cdHRhcmdldFsgMiBdID0gbWluejtcblxuXHR0YXJnZXRbIDMgXSA9IG1heHg7XG5cdHRhcmdldFsgNCBdID0gbWF4eTtcblx0dGFyZ2V0WyA1IF0gPSBtYXh6O1xuXG5cdGNlbnRyb2lkVGFyZ2V0WyAwIF0gPSBjbWlueDtcblx0Y2VudHJvaWRUYXJnZXRbIDEgXSA9IGNtaW55O1xuXHRjZW50cm9pZFRhcmdldFsgMiBdID0gY21pbno7XG5cblx0Y2VudHJvaWRUYXJnZXRbIDMgXSA9IGNtYXh4O1xuXHRjZW50cm9pZFRhcmdldFsgNCBdID0gY21heHk7XG5cdGNlbnRyb2lkVGFyZ2V0WyA1IF0gPSBjbWF4ejtcblxufVxuIiwgImltcG9ydCB7IGdldExvbmdlc3RFZGdlSW5kZXgsIGNvbXB1dGVTdXJmYWNlQXJlYSwgZXhwYW5kQnlQcmltaXRpdmVCb3VuZHMgfSBmcm9tICcuLi8uLi91dGlscy9BcnJheUJveFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBDRU5URVIsIEFWRVJBR0UsIFNBSCwgUFJJTUlUSVZFX0lOVEVSU0VDVF9DT1NULCBUUkFWRVJTQUxfQ09TVCB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5cbmNvbnN0IEJJTl9DT1VOVCA9IDg7XG5cbi8vIG5vZGVzIHdpdGggZmV3ZXIgcHJpbWl0aXZlcyB0aGFuIHRoaXMgdGVzdCBhIHNwbGl0IGF0IGV2ZXJ5IHByaW1pdGl2ZSBjZW50ZXIgaW5zdGVhZCBvZiBiaW5uaW5nXG5jb25zdCBTV0VFUF9DT1VOVCA9IDg7XG5cbi8vIHBlciBiaW4gcHJpbWl0aXZlIGNvdW50IGFuZCBib3VuZHMsIGFuZCB0aGUgdW5pb24gb2YgdGhlIGJvdW5kcyBmcm9tIGVhY2ggYmluIHRvIHRoZSBsYXN0XG5jb25zdCBiaW5Db3VudHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IEludDMyQXJyYXkoIEJJTl9DT1VOVCApO1xuY29uc3QgYmluQm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIEJJTl9DT1VOVCAqIDYgKTtcbmNvbnN0IGJpblJpZ2h0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIEJJTl9DT1VOVCAqIDYgKTtcbmNvbnN0IGxlZnRCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IEZsb2F0MzJBcnJheSggNiApO1xuY29uc3QgcmlnaHRCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IEZsb2F0MzJBcnJheSggNiApO1xuXG4vLyB0aGUgcHJpbWl0aXZlcyBvZiBhIHNtYWxsIG5vZGUgb3JkZXJlZCBhbG9uZyBhbiBheGlzLCBhbmQgdGhlIGJvdW5kcyBvZiB0aGUgdGFpbCBmcm9tIGVhY2ggcG9zaXRpb25cbmNvbnN0IHN3ZWVwT3JkZXIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEludDMyQXJyYXkoIFNXRUVQX0NPVU5UICk7XG5jb25zdCBzd2VlcFJpZ2h0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIFNXRUVQX0NPVU5UICogNiApO1xuXG4vLyBleHBhbmRzIHRoZSBib3VuZHMgc3RvcmVkIGF0IFwib2Zmc2V0XCIgaW4gXCJib3VuZHNcIiBieSB0aGUgcHJpbWl0aXZlIGF0IFwic3RhcnRJbmRleFwiXG5mdW5jdGlvbiBleHBhbmRCb3VuZHNBdCggc3RhcnRJbmRleCwgcHJpbWl0aXZlQm91bmRzLCBib3VuZHMsIG9mZnNldCApIHtcblxuXHRmb3IgKCBsZXQgZCA9IDA7IGQgPCAzOyBkICsrICkge1xuXG5cdFx0Y29uc3QgY2VudGVyID0gcHJpbWl0aXZlQm91bmRzWyBzdGFydEluZGV4ICsgMiAqIGQgXTtcblx0XHRjb25zdCBoYWxmID0gcHJpbWl0aXZlQm91bmRzWyBzdGFydEluZGV4ICsgMiAqIGQgKyAxIF07XG5cdFx0Y29uc3QgbWluID0gY2VudGVyIC0gaGFsZjtcblx0XHRjb25zdCBtYXggPSBjZW50ZXIgKyBoYWxmO1xuXHRcdGlmICggbWluIDwgYm91bmRzWyBvZmZzZXQgKyBkIF0gKSBib3VuZHNbIG9mZnNldCArIGQgXSA9IG1pbjtcblx0XHRpZiAoIG1heCA+IGJvdW5kc1sgb2Zmc2V0ICsgZCArIDMgXSApIGJvdW5kc1sgb2Zmc2V0ICsgZCArIDMgXSA9IG1heDtcblxuXHR9XG5cbn1cblxuZnVuY3Rpb24gY29tcHV0ZVN1cmZhY2VBcmVhQXQoIGFycmF5LCBvZmZzZXQgKSB7XG5cblx0Y29uc3QgZDAgPSBhcnJheVsgb2Zmc2V0ICsgMyBdIC0gYXJyYXlbIG9mZnNldCBdO1xuXHRjb25zdCBkMSA9IGFycmF5WyBvZmZzZXQgKyA0IF0gLSBhcnJheVsgb2Zmc2V0ICsgMSBdO1xuXHRjb25zdCBkMiA9IGFycmF5WyBvZmZzZXQgKyA1IF0gLSBhcnJheVsgb2Zmc2V0ICsgMiBdO1xuXG5cdHJldHVybiAyICogKCBkMCAqIGQxICsgZDEgKiBkMiArIGQyICogZDAgKTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0T3B0aW1hbFNwbGl0KCBub2RlQm91bmRpbmdEYXRhLCBjZW50cm9pZEJvdW5kaW5nRGF0YSwgcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCBzdHJhdGVneSApIHtcblxuXHRsZXQgYXhpcyA9IC0gMTtcblx0bGV0IHBvcyA9IDA7XG5cblx0Ly8gQ2VudGVyXG5cdGlmICggc3RyYXRlZ3kgPT09IENFTlRFUiApIHtcblxuXHRcdGF4aXMgPSBnZXRMb25nZXN0RWRnZUluZGV4KCBjZW50cm9pZEJvdW5kaW5nRGF0YSApO1xuXHRcdGlmICggYXhpcyAhPT0gLSAxICkge1xuXG5cdFx0XHRwb3MgPSAoIGNlbnRyb2lkQm91bmRpbmdEYXRhWyBheGlzIF0gKyBjZW50cm9pZEJvdW5kaW5nRGF0YVsgYXhpcyArIDMgXSApIC8gMjtcblxuXHRcdH1cblxuXHR9IGVsc2UgaWYgKCBzdHJhdGVneSA9PT0gQVZFUkFHRSApIHtcblxuXHRcdGF4aXMgPSBnZXRMb25nZXN0RWRnZUluZGV4KCBub2RlQm91bmRpbmdEYXRhICk7XG5cdFx0aWYgKCBheGlzICE9PSAtIDEgKSB7XG5cblx0XHRcdHBvcyA9IGdldEF2ZXJhZ2UoIHByaW1pdGl2ZUJvdW5kcywgb2Zmc2V0LCBjb3VudCwgYXhpcyApO1xuXG5cdFx0fVxuXG5cdH0gZWxzZSBpZiAoIHN0cmF0ZWd5ID09PSBTQUggKSB7XG5cblx0XHRjb25zdCByb290U3VyZmFjZUFyZWEgPSBjb21wdXRlU3VyZmFjZUFyZWEoIG5vZGVCb3VuZGluZ0RhdGEgKTtcblx0XHRsZXQgYmVzdENvc3QgPSBQUklNSVRJVkVfSU5URVJTRUNUX0NPU1QgKiBjb3VudDtcblxuXHRcdC8vIGl0ZXJhdGUgb3ZlciBhbGwgYXhlc1xuXHRcdGNvbnN0IGJvdW5kc09mZnNldCA9IHByaW1pdGl2ZUJvdW5kcy5vZmZzZXQgfHwgMDtcblx0XHRjb25zdCBjU3RhcnQgPSAoIG9mZnNldCAtIGJvdW5kc09mZnNldCApICogNjtcblx0XHRjb25zdCBjRW5kID0gKCBvZmZzZXQgKyBjb3VudCAtIGJvdW5kc09mZnNldCApICogNjtcblx0XHRmb3IgKCBsZXQgYSA9IDA7IGEgPCAzOyBhICsrICkge1xuXG5cdFx0XHRjb25zdCBheGlzTGVmdCA9IGNlbnRyb2lkQm91bmRpbmdEYXRhWyBhIF07XG5cdFx0XHRjb25zdCBheGlzUmlnaHQgPSBjZW50cm9pZEJvdW5kaW5nRGF0YVsgYSArIDMgXTtcblx0XHRcdGNvbnN0IGF4aXNMZW5ndGggPSBheGlzUmlnaHQgLSBheGlzTGVmdDtcblx0XHRcdGNvbnN0IGJpbldpZHRoID0gYXhpc0xlbmd0aCAvIEJJTl9DT1VOVDtcblxuXHRcdFx0Ly8gSWYgd2UgaGF2ZSBmZXdlciBwcmltaXRpdmVzIHRoYW4gd2UncmUgcGxhbm5pbmcgdG8gc3BsaXQgdGhlbiBqdXN0IGNoZWNrIGFsbFxuXHRcdFx0Ly8gdGhlIHByaW1pdGl2ZSBwb3NpdGlvbnMgYmVjYXVzZSBpdCB3aWxsIGJlIGZhc3Rlci5cblx0XHRcdGlmICggY291bnQgPCBTV0VFUF9DT1VOVCApIHtcblxuXHRcdFx0XHQvLyBvcmRlciB0aGUgcHJpbWl0aXZlcyBieSBjZW50ZXIgYWxvbmcgdGhlIGF4aXNcblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgY291bnQ7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRjb25zdCBjID0gY1N0YXJ0ICsgaSAqIDY7XG5cdFx0XHRcdFx0Y29uc3QgY2VudGVyID0gcHJpbWl0aXZlQm91bmRzWyBjICsgMiAqIGEgXTtcblx0XHRcdFx0XHRsZXQgaiA9IGk7XG5cdFx0XHRcdFx0d2hpbGUgKCBqID4gMCAmJiBwcmltaXRpdmVCb3VuZHNbIHN3ZWVwT3JkZXJbIGogLSAxIF0gKyAyICogYSBdID4gY2VudGVyICkge1xuXG5cdFx0XHRcdFx0XHRzd2VlcE9yZGVyWyBqIF0gPSBzd2VlcE9yZGVyWyBqIC0gMSBdO1xuXHRcdFx0XHRcdFx0aiAtLTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdHN3ZWVwT3JkZXJbIGogXSA9IGM7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdC8vIHRoZSBib3VuZHMgb2YgdGhlIHByaW1pdGl2ZXMgZnJvbSBlYWNoIHBvc2l0aW9uIHRvIHRoZSBlbmRcblx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgXSA9IEluZmluaXR5O1xuXHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgKyAzIF0gPSAtIEluZmluaXR5O1xuXHRcdFx0XHRcdHJpZ2h0Qm91bmRzWyBkIF0gPSBJbmZpbml0eTtcblx0XHRcdFx0XHRyaWdodEJvdW5kc1sgZCArIDMgXSA9IC0gSW5maW5pdHk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdGZvciAoIGxldCBpID0gY291bnQgLSAxOyBpID49IDA7IGkgLS0gKSB7XG5cblx0XHRcdFx0XHRleHBhbmRCeVByaW1pdGl2ZUJvdW5kcyggc3dlZXBPcmRlclsgaSBdLCBwcmltaXRpdmVCb3VuZHMsIHJpZ2h0Qm91bmRzICk7XG5cdFx0XHRcdFx0c3dlZXBSaWdodEJvdW5kcy5zZXQoIHJpZ2h0Qm91bmRzLCBpICogNiApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHQvLyBzd2VlcCB0aGUgc3BsaXRzIGJldHdlZW4gY29uc2VjdXRpdmUgY2VudGVycywgZ3Jvd2luZyB0aGUgbGVmdCBib3VuZHMgYXMgd2UgZ29cblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgY291bnQgLSAxOyBpICsrICkge1xuXG5cdFx0XHRcdFx0ZXhwYW5kQnlQcmltaXRpdmVCb3VuZHMoIHN3ZWVwT3JkZXJbIGkgXSwgcHJpbWl0aXZlQm91bmRzLCBsZWZ0Qm91bmRzICk7XG5cblx0XHRcdFx0XHQvLyBhIHByaW1pdGl2ZSB3aG9zZSBjZW50ZXIgbGllcyBvbiB0aGUgc3BsaXQgcGxhbmUgaXMgY29uc2lkZXJlZCB0byBiZSBvbiB0aGUgcmlnaHRcblx0XHRcdFx0XHQvLyBzaWRlLCBzbyBlcXVhbCBjZW50ZXJzIGNhbm5vdCBiZSBzcGxpdCBhcGFydFxuXHRcdFx0XHRcdGNvbnN0IGNhbmRpZGF0ZSA9IHByaW1pdGl2ZUJvdW5kc1sgc3dlZXBPcmRlclsgaSArIDEgXSArIDIgKiBhIF07XG5cdFx0XHRcdFx0aWYgKCBwcmltaXRpdmVCb3VuZHNbIHN3ZWVwT3JkZXJbIGkgXSArIDIgKiBhIF0gPT09IGNhbmRpZGF0ZSApIHtcblxuXHRcdFx0XHRcdFx0Y29udGludWU7XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHQvLyBjaGVjayB0aGUgY29zdCBvZiB0aGlzIHNwbGl0XG5cdFx0XHRcdFx0Y29uc3QgbGVmdENvdW50ID0gaSArIDE7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHRDb3VudCA9IGNvdW50IC0gbGVmdENvdW50O1xuXHRcdFx0XHRcdGNvbnN0IGxlZnRQcm9iID0gY29tcHV0ZVN1cmZhY2VBcmVhKCBsZWZ0Qm91bmRzICkgLyByb290U3VyZmFjZUFyZWE7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHRQcm9iID0gY29tcHV0ZVN1cmZhY2VBcmVhQXQoIHN3ZWVwUmlnaHRCb3VuZHMsIGxlZnRDb3VudCAqIDYgKSAvIHJvb3RTdXJmYWNlQXJlYTtcblx0XHRcdFx0XHRjb25zdCBjb3N0ID0gVFJBVkVSU0FMX0NPU1QgKyBQUklNSVRJVkVfSU5URVJTRUNUX0NPU1QgKiAoXG5cdFx0XHRcdFx0XHRsZWZ0UHJvYiAqIGxlZnRDb3VudCArIHJpZ2h0UHJvYiAqIHJpZ2h0Q291bnRcblx0XHRcdFx0XHQpO1xuXG5cdFx0XHRcdFx0aWYgKCBjb3N0IDwgYmVzdENvc3QgKSB7XG5cblx0XHRcdFx0XHRcdGF4aXMgPSBhO1xuXHRcdFx0XHRcdFx0YmVzdENvc3QgPSBjb3N0O1xuXHRcdFx0XHRcdFx0cG9zID0gY2FuZGlkYXRlO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHQvLyByZXNldCB0aGUgYmluc1xuXHRcdFx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCBCSU5fQ09VTlQ7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRiaW5Db3VudHNbIGkgXSA9IDA7XG5cdFx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdFx0XHRcdFx0YmluQm91bmRzWyBpICogNiArIGQgXSA9IEluZmluaXR5O1xuXHRcdFx0XHRcdFx0YmluQm91bmRzWyBpICogNiArIGQgKyAzIF0gPSAtIEluZmluaXR5O1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHQvLyBpdGVyYXRlIG92ZXIgYWxsIGNlbnRlciBwb3NpdGlvbnNcblx0XHRcdFx0Zm9yICggbGV0IGMgPSBjU3RhcnQ7IGMgPCBjRW5kOyBjICs9IDYgKSB7XG5cblx0XHRcdFx0XHRjb25zdCB0cmlDZW50ZXIgPSBwcmltaXRpdmVCb3VuZHNbIGMgKyAyICogYSBdO1xuXHRcdFx0XHRcdGNvbnN0IHJlbGF0aXZlQ2VudGVyID0gdHJpQ2VudGVyIC0gYXhpc0xlZnQ7XG5cblx0XHRcdFx0XHQvLyBpbiB0aGUgcGFydGl0aW9uIGZ1bmN0aW9uIGlmIHRoZSBjZW50cm9pZCBsaWVzIG9uIHRoZSBzcGxpdCBwbGFuZSB0aGVuIGl0IGlzXG5cdFx0XHRcdFx0Ly8gY29uc2lkZXJlZCB0byBiZSBvbiB0aGUgcmlnaHQgc2lkZSBvZiB0aGUgc3BsaXRcblx0XHRcdFx0XHRsZXQgYmluSW5kZXggPSB+IH4gKCByZWxhdGl2ZUNlbnRlciAvIGJpbldpZHRoICk7XG5cdFx0XHRcdFx0aWYgKCBiaW5JbmRleCA+PSBCSU5fQ09VTlQgKSBiaW5JbmRleCA9IEJJTl9DT1VOVCAtIDE7XG5cblx0XHRcdFx0XHRiaW5Db3VudHNbIGJpbkluZGV4IF0gKys7XG5cdFx0XHRcdFx0ZXhwYW5kQm91bmRzQXQoIGMsIHByaW1pdGl2ZUJvdW5kcywgYmluQm91bmRzLCBiaW5JbmRleCAqIDYgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0Ly8gY2FjaGUgdGhlIHVuaW9uZWQgYm91bmRzIGZyb20gcmlnaHQgdG8gbGVmdCBzbyB3ZSBkb24ndCBoYXZlIHRvIHJlZ2VuZXJhdGUgdGhlbSBlYWNoIHRpbWVcblx0XHRcdFx0Y29uc3QgbGFzdCA9ICggQklOX0NPVU5UIC0gMSApICogNjtcblx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgNjsgZCArKyApIHtcblxuXHRcdFx0XHRcdGJpblJpZ2h0Qm91bmRzWyBsYXN0ICsgZCBdID0gYmluQm91bmRzWyBsYXN0ICsgZCBdO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRmb3IgKCBsZXQgaSA9IEJJTl9DT1VOVCAtIDI7IGkgPj0gMDsgaSAtLSApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG8gPSBpICogNjtcblx0XHRcdFx0XHRjb25zdCBuZXh0ID0gbyArIDY7XG5cdFx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdFx0XHRcdFx0YmluUmlnaHRCb3VuZHNbIG8gKyBkIF0gPSBNYXRoLm1pbiggYmluQm91bmRzWyBvICsgZCBdLCBiaW5SaWdodEJvdW5kc1sgbmV4dCArIGQgXSApO1xuXHRcdFx0XHRcdFx0YmluUmlnaHRCb3VuZHNbIG8gKyBkICsgMyBdID0gTWF0aC5tYXgoIGJpbkJvdW5kc1sgbyArIGQgKyAzIF0sIGJpblJpZ2h0Qm91bmRzWyBuZXh0ICsgZCArIDMgXSApO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRsZXQgbGVmdENvdW50ID0gMDtcblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgQklOX0NPVU5UIC0gMTsgaSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG8gPSBpICogNjtcblx0XHRcdFx0XHRjb25zdCBiaW5Db3VudCA9IGJpbkNvdW50c1sgaSBdO1xuXG5cdFx0XHRcdFx0Ly8gZG9uJ3QgZG8gYW55dGhpbmcgd2l0aCB0aGUgYm91bmRzIGlmIHRoZSBuZXcgYm91bmRzIGhhdmUgbm8gcHJpbWl0aXZlc1xuXHRcdFx0XHRcdGlmICggYmluQ291bnQgIT09IDAgKSB7XG5cblx0XHRcdFx0XHRcdGZvciAoIGxldCBkID0gMDsgZCA8IDM7IGQgKysgKSB7XG5cblx0XHRcdFx0XHRcdFx0aWYgKCBsZWZ0Q291bnQgPT09IDAgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRsZWZ0Qm91bmRzWyBkIF0gPSBiaW5Cb3VuZHNbIG8gKyBkIF07XG5cdFx0XHRcdFx0XHRcdFx0bGVmdEJvdW5kc1sgZCArIDMgXSA9IGJpbkJvdW5kc1sgbyArIGQgKyAzIF07XG5cblx0XHRcdFx0XHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgXSA9IE1hdGgubWluKCBsZWZ0Qm91bmRzWyBkIF0sIGJpbkJvdW5kc1sgbyArIGQgXSApO1xuXHRcdFx0XHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgKyAzIF0gPSBNYXRoLm1heCggbGVmdEJvdW5kc1sgZCArIDMgXSwgYmluQm91bmRzWyBvICsgZCArIDMgXSApO1xuXG5cdFx0XHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0bGVmdENvdW50ICs9IGJpbkNvdW50O1xuXG5cdFx0XHRcdFx0Ly8gY2hlY2sgdGhlIGNvc3Qgb2YgdGhpcyBzcGxpdFxuXHRcdFx0XHRcdGxldCBsZWZ0UHJvYiA9IDA7XG5cdFx0XHRcdFx0bGV0IHJpZ2h0UHJvYiA9IDA7XG5cblx0XHRcdFx0XHRpZiAoIGxlZnRDb3VudCAhPT0gMCApIHtcblxuXHRcdFx0XHRcdFx0bGVmdFByb2IgPSBjb21wdXRlU3VyZmFjZUFyZWEoIGxlZnRCb3VuZHMgKSAvIHJvb3RTdXJmYWNlQXJlYTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdGNvbnN0IHJpZ2h0Q291bnQgPSBjb3VudCAtIGxlZnRDb3VudDtcblx0XHRcdFx0XHRpZiAoIHJpZ2h0Q291bnQgIT09IDAgKSB7XG5cblx0XHRcdFx0XHRcdHJpZ2h0UHJvYiA9IGNvbXB1dGVTdXJmYWNlQXJlYUF0KCBiaW5SaWdodEJvdW5kcywgbyArIDYgKSAvIHJvb3RTdXJmYWNlQXJlYTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdGNvbnN0IGNvc3QgPSBUUkFWRVJTQUxfQ09TVCArIFBSSU1JVElWRV9JTlRFUlNFQ1RfQ09TVCAqIChcblx0XHRcdFx0XHRcdGxlZnRQcm9iICogbGVmdENvdW50ICsgcmlnaHRQcm9iICogcmlnaHRDb3VudFxuXHRcdFx0XHRcdCk7XG5cblx0XHRcdFx0XHRpZiAoIGNvc3QgPCBiZXN0Q29zdCApIHtcblxuXHRcdFx0XHRcdFx0YXhpcyA9IGE7XG5cdFx0XHRcdFx0XHRiZXN0Q29zdCA9IGNvc3Q7XG5cdFx0XHRcdFx0XHRwb3MgPSBheGlzTGVmdCArIGJpbldpZHRoICsgaSAqIGJpbldpZHRoO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdH0gZWxzZSB7XG5cblx0XHRjb25zb2xlLndhcm4oIGBCVkg6IEludmFsaWQgYnVpbGQgc3RyYXRlZ3kgdmFsdWUgJHsgc3RyYXRlZ3kgfSB1c2VkLmAgKTtcblxuXHR9XG5cblx0cmV0dXJuIHsgYXhpcywgcG9zIH07XG5cbn1cblxuLy8gcmV0dXJucyB0aGUgYXZlcmFnZSBjb29yZGluYXRlIG9uIHRoZSBzcGVjaWZpZWQgYXhpcyBvZiBhbGwgdGhlIHByb3ZpZGVkIHByaW1pdGl2ZXNcbmZ1bmN0aW9uIGdldEF2ZXJhZ2UoIHByaW1pdGl2ZUJvdW5kcywgb2Zmc2V0LCBjb3VudCwgYXhpcyApIHtcblxuXHRsZXQgYXZnID0gMDtcblx0Y29uc3QgYm91bmRzT2Zmc2V0ID0gcHJpbWl0aXZlQm91bmRzLm9mZnNldDtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGVuZCA9IG9mZnNldCArIGNvdW50OyBpIDwgZW5kOyBpICsrICkge1xuXG5cdFx0YXZnICs9IHByaW1pdGl2ZUJvdW5kc1sgKCBpIC0gYm91bmRzT2Zmc2V0ICkgKiA2ICsgYXhpcyAqIDIgXTtcblxuXHR9XG5cblx0cmV0dXJuIGF2ZyAvIGNvdW50O1xuXG59XG4iLCAiLy8gcmVvcmRlcnMgdGhlIHBhcnRpdGlvbiBidWZmZXIgc3VjaCB0aGF0IGZvciBgY291bnRgIGVsZW1lbnRzIGFmdGVyIGBvZmZzZXRgLCBlbGVtZW50cyBvbiB0aGUgbGVmdCBzaWRlIG9mIHRoZSBzcGxpdFxuLy8gd2lsbCBiZSBvbiB0aGUgbGVmdCBhbmQgZWxlbWVudHMgb24gdGhlIHJpZ2h0IHNpZGUgb2YgdGhlIHNwbGl0IHdpbGwgYmUgb24gdGhlIHJpZ2h0LiByZXR1cm5zIHRoZSBpbmRleFxuLy8gb2YgdGhlIGZpcnN0IGVsZW1lbnQgb24gdGhlIHJpZ2h0IHNpZGUsIG9yIG9mZnNldCArIGNvdW50IGlmIHRoZXJlIGFyZSBubyBlbGVtZW50cyBvbiB0aGUgcmlnaHQgc2lkZS5cbmV4cG9ydCBmdW5jdGlvbiBwYXJ0aXRpb24oIGJ1ZmZlciwgc3RyaWRlLCBwcmltaXRpdmVCb3VuZHMsIG9mZnNldCwgY291bnQsIHNwbGl0ICkge1xuXG5cdGxldCBsZWZ0ID0gb2Zmc2V0O1xuXHRsZXQgcmlnaHQgPSBvZmZzZXQgKyBjb3VudCAtIDE7XG5cdGNvbnN0IHBvcyA9IHNwbGl0LnBvcztcblx0Y29uc3QgYXhpc09mZnNldCA9IHNwbGl0LmF4aXMgKiAyO1xuXHRjb25zdCBib3VuZHNPZmZzZXQgPSBwcmltaXRpdmVCb3VuZHMub2Zmc2V0IHx8IDA7XG5cblx0Ly8gaG9hcmUgcGFydGl0aW9uaW5nLCBzZWUgZS5nLiBodHRwczovL2VuLndpa2lwZWRpYS5vcmcvd2lraS9RdWlja3NvcnQjSG9hcmVfcGFydGl0aW9uX3NjaGVtZVxuXHR3aGlsZSAoIHRydWUgKSB7XG5cblx0XHR3aGlsZSAoIGxlZnQgPD0gcmlnaHQgJiYgcHJpbWl0aXZlQm91bmRzWyAoIGxlZnQgLSBib3VuZHNPZmZzZXQgKSAqIDYgKyBheGlzT2Zmc2V0IF0gPCBwb3MgKSB7XG5cblx0XHRcdGxlZnQgKys7XG5cblx0XHR9XG5cblx0XHQvLyBpZiBhIHByaW1pdGl2ZSBjZW50ZXIgbGllcyBvbiB0aGUgcGFydGl0aW9uIHBsYW5lIGl0IGlzIGNvbnNpZGVyZWQgdG8gYmUgb24gdGhlIHJpZ2h0IHNpZGVcblx0XHR3aGlsZSAoIGxlZnQgPD0gcmlnaHQgJiYgcHJpbWl0aXZlQm91bmRzWyAoIHJpZ2h0IC0gYm91bmRzT2Zmc2V0ICkgKiA2ICsgYXhpc09mZnNldCBdID49IHBvcyApIHtcblxuXHRcdFx0cmlnaHQgLS07XG5cblx0XHR9XG5cblx0XHRpZiAoIGxlZnQgPCByaWdodCApIHtcblxuXHRcdFx0Ly8gd2UgbmVlZCB0byBzd2FwIGFsbCBvZiB0aGUgaW5mb3JtYXRpb24gYXNzb2NpYXRlZCB3aXRoIHRoZSBwcmltaXRpdmVzIGF0IGluZGV4XG5cdFx0XHQvLyBsZWZ0IGFuZCByaWdodDsgdGhhdCdzIHRoZSBlbGVtZW50cyBpbiB0aGUgcGFydGl0aW9uIGJ1ZmZlciBhbmQgdGhlIGJvdW5kc1xuXHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgc3RyaWRlOyBpICsrICkge1xuXG5cdFx0XHRcdGxldCB0MCA9IGJ1ZmZlclsgbGVmdCAqIHN0cmlkZSArIGkgXTtcblx0XHRcdFx0YnVmZmVyWyBsZWZ0ICogc3RyaWRlICsgaSBdID0gYnVmZmVyWyByaWdodCAqIHN0cmlkZSArIGkgXTtcblx0XHRcdFx0YnVmZmVyWyByaWdodCAqIHN0cmlkZSArIGkgXSA9IHQwO1xuXG5cdFx0XHR9XG5cblx0XHRcdC8vIHN3YXAgYm91bmRzXG5cdFx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCA2OyBpICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGwgPSBsZWZ0IC0gYm91bmRzT2Zmc2V0O1xuXHRcdFx0XHRjb25zdCByID0gcmlnaHQgLSBib3VuZHNPZmZzZXQ7XG5cdFx0XHRcdGNvbnN0IHRiID0gcHJpbWl0aXZlQm91bmRzWyBsICogNiArIGkgXTtcblx0XHRcdFx0cHJpbWl0aXZlQm91bmRzWyBsICogNiArIGkgXSA9IHByaW1pdGl2ZUJvdW5kc1sgciAqIDYgKyBpIF07XG5cdFx0XHRcdHByaW1pdGl2ZUJvdW5kc1sgciAqIDYgKyBpIF0gPSB0YjtcblxuXHRcdFx0fVxuXG5cdFx0XHRsZWZ0ICsrO1xuXHRcdFx0cmlnaHQgLS07XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gbGVmdDtcblxuXHRcdH1cblxuXHR9XG5cbn1cbiIsICJpbXBvcnQgeyBnZXRCb3VuZHMgfSBmcm9tICcuL2NvbXB1dGVCb3VuZHNVdGlscy5qcyc7XG5pbXBvcnQgeyBnZXRPcHRpbWFsU3BsaXQgfSBmcm9tICcuL3NwbGl0VXRpbHMuanMnO1xuaW1wb3J0IHsgZ2V0TG9uZ2VzdEVkZ2VJbmRleCB9IGZyb20gJy4uLy4uL3V0aWxzL0FycmF5Qm94VXRpbGl0aWVzLmpzJztcbmltcG9ydCB7IEJZVEVTX1BFUl9OT0RFLCBVSU5UMzJfUEVSX05PREUsIElTX0xFQUZOT0RFX0ZMQUcgfSBmcm9tICcuLi9Db25zdGFudHMuanMnO1xuaW1wb3J0IHsgcGFydGl0aW9uIH0gZnJvbSAnLi9zb3J0VXRpbHMuanMnO1xuXG5jb25zdCBNQVhfUE9JTlRFUiA9IE1hdGgucG93KCAyLCAzMiApO1xuXG4vLyB0aGUgYm91bmRzIGFuZCBjZW50cm9pZCBib3VuZHMgb2YgdGhlIG5vZGUgYWJvdXQgdG8gYmUgc3BsaXRcbmNvbnN0IF9ub2RlQm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIDYgKTtcbmNvbnN0IF9jZW50cm9pZEJvdW5kcyA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgRmxvYXQzMkFycmF5KCA2ICk7XG5cbi8vIEJ1aWxkcyB0aGUgdHJlZSBvdmVyIHRoZSBnaXZlbiBwcmltaXRpdmUgcmFuZ2UgZGlyZWN0bHkgaW50byBhIHBhY2tlZCBub2RlIGJ1ZmZlciBhbmQgcmV0dXJuc1xuLy8gaXQgdHJpbW1lZCB0byB0aGUgbm9kZXMgd3JpdHRlbi4gTm9kZXMgYXJlIHdyaXR0ZW4gZGVwdGggZmlyc3QsIHNvIGEgbGVmdCBjaGlsZCBkaXJlY3RseSBmb2xsb3dzXG4vLyBpdHMgcGFyZW50IGFuZCB0aGUgcmlnaHQgY2hpbGQgaXMgc3RvcmVkIGFzIGEgcmVsYXRpdmUgbm9kZSBvZmZzZXQuXG4vL1xuLy8gcGFjayBzdHJ1Y3R1cmVcbi8vIGJvdW5kaW5nRGF0YSAgXHRcdFx0XHQ6IDYgZmxvYXQzMlxuLy8gcmlnaHQgLyBvZmZzZXQgXHRcdFx0XHQ6IDEgdWludDMyXG4vLyBzcGxpdEF4aXMgLyBpc0xlYWYgKyBjb3VudCBcdDogMSB1aW50MzIgLyAyIHVpbnQxNlxuZXhwb3J0IGZ1bmN0aW9uIGJ1aWxkVHJlZSggYnZoLCBwcmltaXRpdmVCb3VuZHMsIG9mZnNldCwgY291bnQsIG9wdGlvbnMsIGxvYWRSYW5nZSApIHtcblxuXHQvLyBleHBhbmQgdmFyaWFibGVzXG5cdGNvbnN0IHtcblx0XHRtYXhEZXB0aCxcblx0XHR2ZXJib3NlLFxuXHRcdHRhcmdldExlYWZTaXplLFxuXHRcdF9zdHJpY3RMZWFmU2l6ZSA9IEluZmluaXR5LFxuXHRcdHN0cmF0ZWd5LFxuXHRcdG9uUHJvZ3Jlc3MsXG5cdFx0dXNlU2hhcmVkQXJyYXlCdWZmZXIgPSBmYWxzZSxcblx0fSA9IG9wdGlvbnM7XG5cblx0Y29uc3QgcGFydGl0aW9uQnVmZmVyID0gYnZoLnByaW1pdGl2ZUJ1ZmZlcjtcblx0Y29uc3QgcGFydGl0aW9uU3RyaWRlID0gYnZoLnByaW1pdGl2ZUJ1ZmZlclN0cmlkZTtcblxuXHQvLyBhIGJpbmFyeSB0cmVlIHdpdGggYXQgbGVhc3Qgb25lIHByaW1pdGl2ZSBwZXIgbGVhZiBoYXMgYXQgbW9zdCAybiAtIDEgbm9kZXMuIEdyb3VwIHJhbmdlcyB0aGF0XG5cdC8vIGRvbid0IGxpbmUgdXAgd2l0aCB0cmlhbmdsZXMgZ2l2ZSBhIGZyYWN0aW9uYWwgY291bnQuXG5cdGNvbnN0IEJ1ZmZlckNvbnN0cnVjdG9yID0gdXNlU2hhcmVkQXJyYXlCdWZmZXIgPyBTaGFyZWRBcnJheUJ1ZmZlciA6IEFycmF5QnVmZmVyO1xuXHRjb25zdCBidWZmZXIgPSBuZXcgQnVmZmVyQ29uc3RydWN0b3IoIEJZVEVTX1BFUl9OT0RFICogTWF0aC5tYXgoIDEsIDIgKiBNYXRoLmNlaWwoIGNvdW50ICkgLSAxICkgKTtcblx0Y29uc3QgZmxvYXQzMkFycmF5ID0gbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICk7XG5cdGNvbnN0IHVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCBidWZmZXIgKTtcblx0Y29uc3QgdWludDE2QXJyYXkgPSBuZXcgVWludDE2QXJyYXkoIGJ1ZmZlciApO1xuXHRsZXQgbm9kZUNvdW50ID0gMDtcblx0bGV0IHJlYWNoZWRNYXhEZXB0aCA9IGZhbHNlO1xuXG5cdGdldEJvdW5kcyggcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCBfbm9kZUJvdW5kcywgX2NlbnRyb2lkQm91bmRzICk7XG5cdHNwbGl0Tm9kZSggb2Zmc2V0LCBjb3VudCwgMCApO1xuXHRyZXR1cm4gYnVmZmVyLnNsaWNlKCAwLCBub2RlQ291bnQgKiBCWVRFU19QRVJfTk9ERSApO1xuXG5cdGZ1bmN0aW9uIHRyaWdnZXJQcm9ncmVzcyggcHJpbWl0aXZlc1Byb2Nlc3NlZCApIHtcblxuXHRcdGlmICggb25Qcm9ncmVzcyApIHtcblxuXHRcdFx0b25Qcm9ncmVzcyggKCBwcmltaXRpdmVzUHJvY2Vzc2VkIC0gbG9hZFJhbmdlLm9mZnNldCApIC8gbG9hZFJhbmdlLmNvdW50ICk7XG5cblx0XHR9XG5cblx0fVxuXG5cdGZ1bmN0aW9uIHdyaXRlTGVhZiggbm9kZTMyLCBvZmZzZXQsIGNvdW50ICkge1xuXG5cdFx0Y29uc3Qgbm9kZTE2ID0gbm9kZTMyICogMjtcblx0XHR1aW50MzJBcnJheVsgbm9kZTMyICsgNiBdID0gb2Zmc2V0O1xuXHRcdHVpbnQxNkFycmF5WyBub2RlMTYgKyAxNCBdID0gY291bnQ7XG5cdFx0dWludDE2QXJyYXlbIG5vZGUxNiArIDE1IF0gPSBJU19MRUFGTk9ERV9GTEFHO1xuXHRcdHRyaWdnZXJQcm9ncmVzcyggb2Zmc2V0ICsgY291bnQgKTtcblxuXHR9XG5cblx0Ly8gd3JpdGVzIHRoZSBub2RlIHdob3NlIGJvdW5kcyBhcmUgaW4gXCJfbm9kZUJvdW5kc1wiIGFuZCBlaXRoZXIgcmVjdXJzaXZlbHkgc3BsaXRzIGl0LCBjcmVhdGluZyBsZWZ0IGFuZCByaWdodFxuXHQvLyBzdWJ0cmVlcyBmb3IgaXQsIG9yIG1ha2VzIGl0IGEgbGVhZiBub2RlLCByZWNvcmRpbmcgdGhlIG9mZnNldCBhbmQgY291bnQgb2YgaXRzIHByaW1pdGl2ZXMuXG5cdGZ1bmN0aW9uIHNwbGl0Tm9kZSggb2Zmc2V0LCBjb3VudCwgZGVwdGggKSB7XG5cblx0XHRjb25zdCBub2RlSW5kZXggPSBub2RlQ291bnQgKys7XG5cdFx0Y29uc3Qgbm9kZTMyID0gbm9kZUluZGV4ICogVUlOVDMyX1BFUl9OT0RFO1xuXHRcdGZsb2F0MzJBcnJheS5zZXQoIF9ub2RlQm91bmRzLCBub2RlMzIgKTtcblxuXHRcdGlmICggISByZWFjaGVkTWF4RGVwdGggJiYgZGVwdGggPj0gbWF4RGVwdGggKSB7XG5cblx0XHRcdHJlYWNoZWRNYXhEZXB0aCA9IHRydWU7XG5cdFx0XHRpZiAoIHZlcmJvc2UgKSB7XG5cblx0XHRcdFx0Y29uc29sZS53YXJuKCBgQlZIOiBNYXggZGVwdGggb2YgJHsgbWF4RGVwdGggfSByZWFjaGVkIHdoZW4gZ2VuZXJhdGluZyBCVkguIENvbnNpZGVyIGluY3JlYXNpbmcgbWF4RGVwdGguYCApO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyBBIGhhcmQgZ3VhcmFudGVlIHRoYXQgbm8gbGVhZiBleGNlZWRzIFwiX3N0cmljdExlYWZTaXplXCIgcHJpbWl0aXZlcy4gV2hlbiB0aGlzIG5vZGUgaXMgb3ZlclxuXHRcdC8vIHRoYXQgbGltaXQgaXQgbXVzdCBrZWVwIHNwbGl0dGluZyByZWdhcmRsZXNzIG9mIHRoZSBoZXVyaXN0aWMuXG5cdFx0Y29uc3QgbXVzdFNwbGl0ID0gY291bnQgPiBfc3RyaWN0TGVhZlNpemU7XG5cblx0XHQvLyBlYXJseSBvdXQgaWYgd2UndmUgbWV0IG91ciBjYXBhY2l0eSAtIHVubGVzcyB0aGUgc3RyaWN0IGd1YXJhbnRlZSBzdGlsbCByZXF1aXJlcyBhIHNwbGl0XG5cdFx0aWYgKCAoIGNvdW50IDw9IHRhcmdldExlYWZTaXplICYmICEgbXVzdFNwbGl0ICkgfHwgZGVwdGggPj0gbWF4RGVwdGggKSB7XG5cblx0XHRcdHdyaXRlTGVhZiggbm9kZTMyLCBvZmZzZXQsIGNvdW50ICk7XG5cdFx0XHRyZXR1cm47XG5cblx0XHR9XG5cblx0XHQvLyBGaW5kIHdoZXJlIHRvIHNwbGl0IHRoZSB2b2x1bWVcblx0XHRjb25zdCBzcGxpdCA9IGdldE9wdGltYWxTcGxpdCggX25vZGVCb3VuZHMsIF9jZW50cm9pZEJvdW5kcywgcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCBzdHJhdGVneSApO1xuXHRcdGxldCBzcGxpdE9mZnNldCA9IHNwbGl0LmF4aXMgPT09IC0gMSA/IC0gMSA6IHBhcnRpdGlvbiggcGFydGl0aW9uQnVmZmVyLCBwYXJ0aXRpb25TdHJpZGUsIHByaW1pdGl2ZUJvdW5kcywgb2Zmc2V0LCBjb3VudCwgc3BsaXQgKTtcblxuXHRcdC8vIElmIHRoZSBoZXVyaXN0aWMgY2FuJ3QgcHJvZHVjZSBhIHVzYWJsZSBzcGxpdCB0aGVuIG1ha2UgYSBsZWFmIHVubGVzcyB0aGUgc3RyaWN0IGd1YXJhbnRlZSByZXF1aXJlcyB0aGUgc3BsaXQgLVxuXHRcdC8vIGluIHdoaWNoIGNhc2UgZm9yY2UgYW4gYXJiaXRyYXJ5IG1lZGlhbiBzcGxpdC4gVGhlIGF4aXMgY29tZXMgZnJvbSB0aGUgbm9kZSBib3VuZHMgc28gcGFyYWxsZWwgYW5kIHNlcmlhbFxuXHRcdC8vIGJ1aWxkcyBwcm9kdWNlIGlkZW50aWNhbCB0cmVlcy5cblx0XHRpZiAoIHNwbGl0LmF4aXMgPT09IC0gMSB8fCBzcGxpdE9mZnNldCA9PT0gb2Zmc2V0IHx8IHNwbGl0T2Zmc2V0ID09PSBvZmZzZXQgKyBjb3VudCApIHtcblxuXHRcdFx0aWYgKCAhIG11c3RTcGxpdCApIHtcblxuXHRcdFx0XHR3cml0ZUxlYWYoIG5vZGUzMiwgb2Zmc2V0LCBjb3VudCApO1xuXHRcdFx0XHRyZXR1cm47XG5cblx0XHRcdH1cblxuXHRcdFx0c3BsaXQuYXhpcyA9IE1hdGgubWF4KCAwLCBnZXRMb25nZXN0RWRnZUluZGV4KCBfbm9kZUJvdW5kcyApICk7XG5cdFx0XHRzcGxpdE9mZnNldCA9IG9mZnNldCArIE1hdGgubWF4KCAxLCBNYXRoLmZsb29yKCBjb3VudCAvIDIgKSApO1xuXG5cdFx0fVxuXG5cdFx0dWludDMyQXJyYXlbIG5vZGUzMiArIDcgXSA9IHNwbGl0LmF4aXM7XG5cblx0XHQvLyB0aGUgbGVmdCBjaGlsZCBkaXJlY3RseSBmb2xsb3dzIHRoaXMgbm9kZVxuXHRcdGNvbnN0IGxlZnRDb3VudCA9IHNwbGl0T2Zmc2V0IC0gb2Zmc2V0O1xuXHRcdGdldEJvdW5kcyggcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGxlZnRDb3VudCwgX25vZGVCb3VuZHMsIF9jZW50cm9pZEJvdW5kcyApO1xuXHRcdHNwbGl0Tm9kZSggb2Zmc2V0LCBsZWZ0Q291bnQsIGRlcHRoICsgMSApO1xuXG5cdFx0Ly8gdGhlIHJpZ2h0IGNoaWxkIGZvbGxvd3MgdGhlIGxlZnQgc3VidHJlZSwgc3RvcmVkIGFzIGFuIG9mZnNldCByZWxhdGl2ZSB0byB0aGlzIG5vZGVcblx0XHRjb25zdCByZWxhdGl2ZVJpZ2h0SW5kZXggPSBub2RlQ291bnQgLSBub2RlSW5kZXg7XG5cdFx0aWYgKCByZWxhdGl2ZVJpZ2h0SW5kZXggPiBNQVhfUE9JTlRFUiApIHtcblxuXHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnTWVzaEJWSDogQ2Fubm90IHN0b3JlIHJlbGF0aXZlIGNoaWxkIG5vZGUgb2Zmc2V0IGdyZWF0ZXIgdGhhbiAzMiBiaXRzLicgKTtcblxuXHRcdH1cblxuXHRcdHVpbnQzMkFycmF5WyBub2RlMzIgKyA2IF0gPSByZWxhdGl2ZVJpZ2h0SW5kZXg7XG5cblx0XHRjb25zdCByaWdodENvdW50ID0gY291bnQgLSBsZWZ0Q291bnQ7XG5cdFx0Z2V0Qm91bmRzKCBwcmltaXRpdmVCb3VuZHMsIHNwbGl0T2Zmc2V0LCByaWdodENvdW50LCBfbm9kZUJvdW5kcywgX2NlbnRyb2lkQm91bmRzICk7XG5cdFx0c3BsaXROb2RlKCBzcGxpdE9mZnNldCwgcmlnaHRDb3VudCwgZGVwdGggKyAxICk7XG5cblx0fVxuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBidWlsZFBhY2tlZFRyZWUoIGJ2aCwgb3B0aW9ucyApIHtcblxuXHQvLyBnZXQgdGhlIHJhbmdlIG9mIGJ1ZmZlciBkYXRhIHRvIGNvbnN0cnVjdCAvIGFycmFuZ2Vcblx0Y29uc3Qgcm9vdFJhbmdlcyA9IGJ2aC5nZXRSb290UmFuZ2VzKCBvcHRpb25zLnJhbmdlICk7XG5cdGNvbnN0IGZpcnN0UmFuZ2UgPSByb290UmFuZ2VzWyAwIF07XG5cdGNvbnN0IGxhc3RSYW5nZSA9IHJvb3RSYW5nZXNbIHJvb3RSYW5nZXMubGVuZ3RoIC0gMSBdO1xuXHRjb25zdCBmdWxsUmFuZ2UgPSB7XG5cdFx0b2Zmc2V0OiBmaXJzdFJhbmdlLm9mZnNldCxcblx0XHRjb3VudDogbGFzdFJhbmdlLm9mZnNldCArIGxhc3RSYW5nZS5jb3VudCAtIGZpcnN0UmFuZ2Uub2Zmc2V0LFxuXHR9O1xuXG5cdC8vIGNvbnN0cnVjdCB0aGUgcHJpbWl0aXZlIGJvdW5kcyBmb3Igc29ydGluZ1xuXHRjb25zdCBwcmltaXRpdmVCb3VuZHMgPSBuZXcgRmxvYXQzMkFycmF5KCA2ICogZnVsbFJhbmdlLmNvdW50ICk7XG5cdHByaW1pdGl2ZUJvdW5kcy5vZmZzZXQgPSBmdWxsUmFuZ2Uub2Zmc2V0O1xuXHRidmguY29tcHV0ZVByaW1pdGl2ZUJvdW5kcyggZnVsbFJhbmdlLm9mZnNldCwgZnVsbFJhbmdlLmNvdW50LCBwcmltaXRpdmVCb3VuZHMgKTtcblxuXHQvLyBCdWlsZCBCVkggcm9vdHNcblx0YnZoLl9yb290cyA9IHJvb3RSYW5nZXMubWFwKCByYW5nZSA9PiB7XG5cblx0XHRyZXR1cm4gYnVpbGRUcmVlKCBidmgsIHByaW1pdGl2ZUJvdW5kcywgcmFuZ2Uub2Zmc2V0LCByYW5nZS5jb3VudCwgb3B0aW9ucywgZnVsbFJhbmdlICk7XG5cblx0fSApO1xuXG59XG4iLCAiaW1wb3J0IHsgQm94MyB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IENPTlRBSU5FRCwgVUlOVDMyX1BFUl9OT0RFIH0gZnJvbSAnLi4vQ29uc3RhbnRzLmpzJztcbmltcG9ydCB7IGFycmF5VG9Cb3ggfSBmcm9tICcuLi8uLi91dGlscy9BcnJheUJveFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBQcmltaXRpdmVQb29sIH0gZnJvbSAnLi4vLi4vdXRpbHMvUHJpbWl0aXZlUG9vbC5qcyc7XG5pbXBvcnQgeyBDT1VOVCwgT0ZGU0VULCBMRUZUX05PREUsIFJJR0hUX05PREUsIElTX0xFQUYsIEJPVU5ESU5HX0RBVEFfSU5ERVggfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuaW1wb3J0IHsgQnVmZmVyU3RhY2sgfSBmcm9tICcuLi91dGlscy9CdWZmZXJTdGFjay5qcyc7XG5cbmxldCBfYm94MSwgX2JveDI7XG5jb25zdCBib3hTdGFjayA9IFtdO1xuY29uc3QgYm94UG9vbCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgUHJpbWl0aXZlUG9vbCggKCkgPT4gbmV3IEJveDMoKSApO1xuXG5leHBvcnQgZnVuY3Rpb24gc2hhcGVjYXN0KCBidmgsIHJvb3QsIGludGVyc2VjdHNCb3VuZHMsIGludGVyc2VjdHNSYW5nZSwgYm91bmRzVHJhdmVyc2VPcmRlciwgbm9kZU9mZnNldCApIHtcblxuXHQvLyBzZXR1cFxuXHRfYm94MSA9IGJveFBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdF9ib3gyID0gYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0Ym94U3RhY2sucHVzaCggX2JveDEsIF9ib3gyICk7XG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cblx0Y29uc3QgcmVzdWx0ID0gc2hhcGVjYXN0VHJhdmVyc2UoIDAsIGJ2aC5nZW9tZXRyeSwgaW50ZXJzZWN0c0JvdW5kcywgaW50ZXJzZWN0c1JhbmdlLCBib3VuZHNUcmF2ZXJzZU9yZGVyLCBub2RlT2Zmc2V0ICk7XG5cblx0Ly8gY2xlYW51cFxuXHRCdWZmZXJTdGFjay5jbGVhckJ1ZmZlcigpO1xuXHRib3hQb29sLnJlbGVhc2VQcmltaXRpdmUoIF9ib3gxICk7XG5cdGJveFBvb2wucmVsZWFzZVByaW1pdGl2ZSggX2JveDIgKTtcblx0Ym94U3RhY2sucG9wKCk7XG5cdGJveFN0YWNrLnBvcCgpO1xuXG5cdGNvbnN0IGxlbmd0aCA9IGJveFN0YWNrLmxlbmd0aDtcblx0aWYgKCBsZW5ndGggPiAwICkge1xuXG5cdFx0X2JveDIgPSBib3hTdGFja1sgbGVuZ3RoIC0gMSBdO1xuXHRcdF9ib3gxID0gYm94U3RhY2tbIGxlbmd0aCAtIDIgXTtcblxuXHR9XG5cblx0cmV0dXJuIHJlc3VsdDtcblxufVxuXG5mdW5jdGlvbiBzaGFwZWNhc3RUcmF2ZXJzZShcblx0bm9kZUluZGV4MzIsXG5cdGdlb21ldHJ5LFxuXHRpbnRlcnNlY3RzQm91bmRzRnVuYyxcblx0aW50ZXJzZWN0c1JhbmdlRnVuYyxcblx0bm9kZVNjb3JlRnVuYyA9IG51bGwsXG5cdG5vZGVJbmRleE9mZnNldCA9IDAsIC8vIG9mZnNldCBmb3IgdW5pcXVlIG5vZGUgaWRlbnRpZmllclxuXHRkZXB0aCA9IDBcbikge1xuXG5cdGNvbnN0IHsgZmxvYXQzMkFycmF5LCB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRsZXQgbm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cblx0Y29uc3QgaXNMZWFmID0gSVNfTEVBRiggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cdGlmICggaXNMZWFmICkge1xuXG5cdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBub2RlSW5kZXgzMiApLCBmbG9hdDMyQXJyYXksIF9ib3gxICk7XG5cdFx0cmV0dXJuIGludGVyc2VjdHNSYW5nZUZ1bmMoIG9mZnNldCwgY291bnQsIGZhbHNlLCBkZXB0aCwgbm9kZUluZGV4T2Zmc2V0ICsgbm9kZUluZGV4MzIgLyBVSU5UMzJfUEVSX05PREUsIF9ib3gxICk7XG5cblx0fSBlbHNlIHtcblxuXHRcdGNvbnN0IGxlZnQgPSBMRUZUX05PREUoIG5vZGVJbmRleDMyICk7XG5cdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRsZXQgYzEgPSBsZWZ0O1xuXHRcdGxldCBjMiA9IHJpZ2h0O1xuXG5cdFx0bGV0IHNjb3JlMSwgc2NvcmUyO1xuXHRcdGxldCBib3gxLCBib3gyO1xuXHRcdGlmICggbm9kZVNjb3JlRnVuYyApIHtcblxuXHRcdFx0Ym94MSA9IF9ib3gxO1xuXHRcdFx0Ym94MiA9IF9ib3gyO1xuXG5cdFx0XHQvLyBib3VuZGluZyBkYXRhIGlzIG5vdCBvZmZzZXRcblx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGMxICksIGZsb2F0MzJBcnJheSwgYm94MSApO1xuXHRcdFx0YXJyYXlUb0JveCggQk9VTkRJTkdfREFUQV9JTkRFWCggYzIgKSwgZmxvYXQzMkFycmF5LCBib3gyICk7XG5cblx0XHRcdHNjb3JlMSA9IG5vZGVTY29yZUZ1bmMoIGJveDEgKTtcblx0XHRcdHNjb3JlMiA9IG5vZGVTY29yZUZ1bmMoIGJveDIgKTtcblxuXHRcdFx0aWYgKCBzY29yZTIgPCBzY29yZTEgKSB7XG5cblx0XHRcdFx0YzEgPSByaWdodDtcblx0XHRcdFx0YzIgPSBsZWZ0O1xuXG5cdFx0XHRcdGNvbnN0IHRlbXAgPSBzY29yZTE7XG5cdFx0XHRcdHNjb3JlMSA9IHNjb3JlMjtcblx0XHRcdFx0c2NvcmUyID0gdGVtcDtcblxuXHRcdFx0XHRib3gxID0gYm94Mjtcblx0XHRcdFx0Ly8gYm94MiBpcyBhbHdheXMgc2V0IGJlZm9yZSB1c2UgYmVsb3dcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gQ2hlY2sgYm94IDEgaW50ZXJzZWN0aW9uXG5cdFx0aWYgKCAhIGJveDEgKSB7XG5cblx0XHRcdGJveDEgPSBfYm94MTtcblx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGMxICksIGZsb2F0MzJBcnJheSwgYm94MSApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgaXNDMUxlYWYgPSBJU19MRUFGKCBjMSAqIDIsIHVpbnQxNkFycmF5ICk7XG5cdFx0Y29uc3QgYzFJbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RzQm91bmRzRnVuYyggYm94MSwgaXNDMUxlYWYsIHNjb3JlMSwgZGVwdGggKyAxLCBub2RlSW5kZXhPZmZzZXQgKyBjMSAvIFVJTlQzMl9QRVJfTk9ERSApO1xuXG5cdFx0bGV0IGMxU3RvcFRyYXZlcnNhbDtcblx0XHRpZiAoIGMxSW50ZXJzZWN0aW9uID09PSBDT05UQUlORUQgKSB7XG5cblx0XHRcdGNvbnN0IG9mZnNldCA9IGdldExlZnRPZmZzZXQoIGMxICk7XG5cdFx0XHRjb25zdCBlbmQgPSBnZXRSaWdodEVuZE9mZnNldCggYzEgKTtcblx0XHRcdGNvbnN0IGNvdW50ID0gZW5kIC0gb2Zmc2V0O1xuXG5cdFx0XHRjMVN0b3BUcmF2ZXJzYWwgPSBpbnRlcnNlY3RzUmFuZ2VGdW5jKCBvZmZzZXQsIGNvdW50LCB0cnVlLCBkZXB0aCArIDEsIG5vZGVJbmRleE9mZnNldCArIGMxIC8gVUlOVDMyX1BFUl9OT0RFLCBib3gxICk7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRjMVN0b3BUcmF2ZXJzYWwgPVxuXHRcdFx0XHRjMUludGVyc2VjdGlvbiAmJlxuXHRcdFx0XHRzaGFwZWNhc3RUcmF2ZXJzZShcblx0XHRcdFx0XHRjMSxcblx0XHRcdFx0XHRnZW9tZXRyeSxcblx0XHRcdFx0XHRpbnRlcnNlY3RzQm91bmRzRnVuYyxcblx0XHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2VGdW5jLFxuXHRcdFx0XHRcdG5vZGVTY29yZUZ1bmMsXG5cdFx0XHRcdFx0bm9kZUluZGV4T2Zmc2V0LFxuXHRcdFx0XHRcdGRlcHRoICsgMVxuXHRcdFx0XHQpO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBjMVN0b3BUcmF2ZXJzYWwgKSByZXR1cm4gdHJ1ZTtcblxuXHRcdC8vIENoZWNrIGJveCAyIGludGVyc2VjdGlvblxuXHRcdC8vIGNhY2hlZCBib3gyIHdpbGwgaGF2ZSBiZWVuIG92ZXJ3cml0dGVuIGJ5IHByZXZpb3VzIHRyYXZlcnNhbFxuXHRcdGJveDIgPSBfYm94Mjtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjMiApLCBmbG9hdDMyQXJyYXksIGJveDIgKTtcblxuXHRcdGNvbnN0IGlzQzJMZWFmID0gSVNfTEVBRiggYzIgKiAyLCB1aW50MTZBcnJheSApO1xuXHRcdGNvbnN0IGMySW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0c0JvdW5kc0Z1bmMoIGJveDIsIGlzQzJMZWFmLCBzY29yZTIsIGRlcHRoICsgMSwgbm9kZUluZGV4T2Zmc2V0ICsgYzIgLyBVSU5UMzJfUEVSX05PREUgKTtcblxuXHRcdGxldCBjMlN0b3BUcmF2ZXJzYWw7XG5cdFx0aWYgKCBjMkludGVyc2VjdGlvbiA9PT0gQ09OVEFJTkVEICkge1xuXG5cdFx0XHRjb25zdCBvZmZzZXQgPSBnZXRMZWZ0T2Zmc2V0KCBjMiApO1xuXHRcdFx0Y29uc3QgZW5kID0gZ2V0UmlnaHRFbmRPZmZzZXQoIGMyICk7XG5cdFx0XHRjb25zdCBjb3VudCA9IGVuZCAtIG9mZnNldDtcblxuXHRcdFx0YzJTdG9wVHJhdmVyc2FsID0gaW50ZXJzZWN0c1JhbmdlRnVuYyggb2Zmc2V0LCBjb3VudCwgdHJ1ZSwgZGVwdGggKyAxLCBub2RlSW5kZXhPZmZzZXQgKyBjMiAvIFVJTlQzMl9QRVJfTk9ERSwgYm94MiApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0YzJTdG9wVHJhdmVyc2FsID1cblx0XHRcdFx0YzJJbnRlcnNlY3Rpb24gJiZcblx0XHRcdFx0c2hhcGVjYXN0VHJhdmVyc2UoXG5cdFx0XHRcdFx0YzIsXG5cdFx0XHRcdFx0Z2VvbWV0cnksXG5cdFx0XHRcdFx0aW50ZXJzZWN0c0JvdW5kc0Z1bmMsXG5cdFx0XHRcdFx0aW50ZXJzZWN0c1JhbmdlRnVuYyxcblx0XHRcdFx0XHRub2RlU2NvcmVGdW5jLFxuXHRcdFx0XHRcdG5vZGVJbmRleE9mZnNldCxcblx0XHRcdFx0XHRkZXB0aCArIDFcblx0XHRcdFx0KTtcblxuXHRcdH1cblxuXHRcdGlmICggYzJTdG9wVHJhdmVyc2FsICkgcmV0dXJuIHRydWU7XG5cblx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHQvLyBEZWZpbmUgdGhlc2UgaW5zaWRlIHRoZSBmdW5jdGlvbiBzbyBpdCBoYXMgYWNjZXNzIHRvIHRoZSBsb2NhbCB2YXJpYWJsZXMgbmVlZGVkXG5cdFx0Ly8gd2hlbiBjb252ZXJ0aW5nIHRvIHRoZSBidWZmZXIgZXF1aXZhbGVudHNcblx0XHRmdW5jdGlvbiBnZXRMZWZ0T2Zmc2V0KCBub2RlSW5kZXgzMiApIHtcblxuXHRcdFx0Y29uc3QgeyB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRcdFx0bGV0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXG5cdFx0XHQvLyB0cmF2ZXJzZSB1bnRpbCB3ZSBmaW5kIGEgbGVhZlxuXHRcdFx0d2hpbGUgKCAhIElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdG5vZGVJbmRleDMyID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0XHRub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdH1cblxuXHRcdGZ1bmN0aW9uIGdldFJpZ2h0RW5kT2Zmc2V0KCBub2RlSW5kZXgzMiApIHtcblxuXHRcdFx0Y29uc3QgeyB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRcdFx0bGV0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXG5cdFx0XHQvLyB0cmF2ZXJzZSB1bnRpbCB3ZSBmaW5kIGEgbGVhZlxuXHRcdFx0d2hpbGUgKCAhIElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdC8vIGFkanVzdCBvZmZzZXQgdG8gcG9pbnQgdG8gdGhlIHJpZ2h0IG5vZGVcblx0XHRcdFx0bm9kZUluZGV4MzIgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdFx0bm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cblx0XHRcdH1cblxuXHRcdFx0Ly8gcmV0dXJuIHRoZSBlbmQgb2Zmc2V0IG9mIHRoZSB0cmlhbmdsZSByYW5nZVxuXHRcdFx0cmV0dXJuIE9GRlNFVCggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICkgKyBDT1VOVCggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cblx0XHR9XG5cblx0fVxuXG59XG4iLCAiZXhwb3J0IGNsYXNzIFByaW1pdGl2ZVBvb2wge1xuXG5cdGNvbnN0cnVjdG9yKCBnZXROZXdQcmltaXRpdmUgKSB7XG5cblx0XHR0aGlzLl9nZXROZXdQcmltaXRpdmUgPSBnZXROZXdQcmltaXRpdmU7XG5cdFx0dGhpcy5fcHJpbWl0aXZlcyA9IFtdO1xuXG5cdH1cblxuXHRnZXRQcmltaXRpdmUoKSB7XG5cblx0XHRjb25zdCBwcmltaXRpdmVzID0gdGhpcy5fcHJpbWl0aXZlcztcblx0XHRpZiAoIHByaW1pdGl2ZXMubGVuZ3RoID09PSAwICkge1xuXG5cdFx0XHRyZXR1cm4gdGhpcy5fZ2V0TmV3UHJpbWl0aXZlKCk7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gcHJpbWl0aXZlcy5wb3AoKTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmVsZWFzZVByaW1pdGl2ZSggcHJpbWl0aXZlICkge1xuXG5cdFx0dGhpcy5fcHJpbWl0aXZlcy5wdXNoKCBwcmltaXRpdmUgKTtcblxuXHR9XG5cbn1cbiIsICJjbGFzcyBfQnVmZmVyU3RhY2sge1xuXG5cdGNvbnN0cnVjdG9yKCkge1xuXG5cdFx0dGhpcy5mbG9hdDMyQXJyYXkgPSBudWxsO1xuXHRcdHRoaXMudWludDE2QXJyYXkgPSBudWxsO1xuXHRcdHRoaXMudWludDMyQXJyYXkgPSBudWxsO1xuXG5cdFx0Y29uc3Qgc3RhY2sgPSBbXTtcblx0XHRsZXQgcHJldkJ1ZmZlciA9IG51bGw7XG5cdFx0dGhpcy5zZXRCdWZmZXIgPSBidWZmZXIgPT4ge1xuXG5cdFx0XHRpZiAoIHByZXZCdWZmZXIgKSB7XG5cblx0XHRcdFx0c3RhY2sucHVzaCggcHJldkJ1ZmZlciApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHByZXZCdWZmZXIgPSBidWZmZXI7XG5cdFx0XHR0aGlzLmZsb2F0MzJBcnJheSA9IG5ldyBGbG9hdDMyQXJyYXkoIGJ1ZmZlciApO1xuXHRcdFx0dGhpcy51aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggYnVmZmVyICk7XG5cdFx0XHR0aGlzLnVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCBidWZmZXIgKTtcblxuXHRcdH07XG5cblx0XHR0aGlzLmNsZWFyQnVmZmVyID0gKCkgPT4ge1xuXG5cdFx0XHRwcmV2QnVmZmVyID0gbnVsbDtcblx0XHRcdHRoaXMuZmxvYXQzMkFycmF5ID0gbnVsbDtcblx0XHRcdHRoaXMudWludDE2QXJyYXkgPSBudWxsO1xuXHRcdFx0dGhpcy51aW50MzJBcnJheSA9IG51bGw7XG5cblx0XHRcdGlmICggc3RhY2subGVuZ3RoICE9PSAwICkge1xuXG5cdFx0XHRcdHRoaXMuc2V0QnVmZmVyKCBzdGFjay5wb3AoKSApO1xuXG5cdFx0XHR9XG5cblx0XHR9O1xuXG5cdH1cblxufVxuXG5leHBvcnQgY29uc3QgQnVmZmVyU3RhY2sgPSAvKiBAX19QVVJFX18gKi8gbmV3IF9CdWZmZXJTdGFjaygpO1xuIiwgImltcG9ydCB7IEJveDMsIE1hdHJpeDQgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBCdWZmZXJTdGFjayB9IGZyb20gJy4uL3V0aWxzL0J1ZmZlclN0YWNrLmpzJztcbmltcG9ydCB7IEJPVU5ESU5HX0RBVEFfSU5ERVgsIENPVU5ULCBJU19MRUFGLCBMRUZUX05PREUsIE9GRlNFVCwgUklHSFRfTk9ERSB9IGZyb20gJy4uL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBhcnJheVRvQm94IH0gZnJvbSAnLi4vLi4vdXRpbHMvQXJyYXlCb3hVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgUHJpbWl0aXZlUG9vbCB9IGZyb20gJy4uLy4uL3V0aWxzL1ByaW1pdGl2ZVBvb2wuanMnO1xuaW1wb3J0IHsgQllURVNfUEVSX05PREUsIFVJTlQzMl9QRVJfTk9ERSB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5cbmNvbnN0IF9idWZmZXJTdGFjazEgPSAvKiBAX19QVVJFX18gKi8gbmV3IEJ1ZmZlclN0YWNrLmNvbnN0cnVjdG9yKCk7XG5jb25zdCBfYnVmZmVyU3RhY2syID0gLyogQF9fUFVSRV9fICovIG5ldyBCdWZmZXJTdGFjay5jb25zdHJ1Y3RvcigpO1xuY29uc3QgX2JveFBvb2wgPSAvKiBAX19QVVJFX18gKi8gbmV3IFByaW1pdGl2ZVBvb2woICgpID0+IG5ldyBCb3gzKCkgKTtcbmNvbnN0IF9sZWZ0Qm94MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgQm94MygpO1xuY29uc3QgX3JpZ2h0Qm94MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgQm94MygpO1xuXG5jb25zdCBfbGVmdEJveDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcbmNvbnN0IF9yaWdodEJveDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcblxubGV0IF9hY3RpdmUgPSBmYWxzZTtcblxuZXhwb3J0IGZ1bmN0aW9uIGJ2aGNhc3QoIGJ2aCwgb3RoZXJCdmgsIG1hdHJpeFRvTG9jYWwsIGludGVyc2VjdHNSYW5nZXMgKSB7XG5cblx0aWYgKCBfYWN0aXZlICkge1xuXG5cdFx0dGhyb3cgbmV3IEVycm9yKCAnTWVzaEJWSDogUmVjdXJzaXZlIGNhbGxzIHRvIGJ2aGNhc3Qgbm90IHN1cHBvcnRlZC4nICk7XG5cblx0fVxuXG5cdF9hY3RpdmUgPSB0cnVlO1xuXG5cdGNvbnN0IHJvb3RzID0gYnZoLl9yb290cztcblx0Y29uc3Qgb3RoZXJSb290cyA9IG90aGVyQnZoLl9yb290cztcblx0bGV0IHJlc3VsdDtcblx0bGV0IG5vZGVPZmZzZXQxID0gMDtcblx0bGV0IG5vZGVPZmZzZXQyID0gMDtcblx0Y29uc3QgaW52TWF0ID0gbmV3IE1hdHJpeDQoKS5jb3B5KCBtYXRyaXhUb0xvY2FsICkuaW52ZXJ0KCk7XG5cblx0Ly8gaXRlcmF0ZSBvdmVyIHRoZSBmaXJzdCBzZXQgb2Ygcm9vdHNcblx0Zm9yICggbGV0IGkgPSAwLCBpbCA9IHJvb3RzLmxlbmd0aDsgaSA8IGlsOyBpICsrICkge1xuXG5cdFx0X2J1ZmZlclN0YWNrMS5zZXRCdWZmZXIoIHJvb3RzWyBpIF0gKTtcblx0XHRub2RlT2Zmc2V0MiA9IDA7XG5cblx0XHQvLyBwcmVwIHRoZSBpbml0aWFsIHJvb3QgYm94XG5cdFx0Y29uc3QgbG9jYWxCb3ggPSBfYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCAwICksIF9idWZmZXJTdGFjazEuZmxvYXQzMkFycmF5LCBsb2NhbEJveCApO1xuXHRcdGxvY2FsQm94LmFwcGx5TWF0cml4NCggaW52TWF0ICk7XG5cblx0XHQvLyBpdGVyYXRlIG92ZXIgdGhlIHNlY29uZCBzZXQgb2Ygcm9vdHNcblx0XHRmb3IgKCBsZXQgaiA9IDAsIGpsID0gb3RoZXJSb290cy5sZW5ndGg7IGogPCBqbDsgaiArKyApIHtcblxuXHRcdFx0X2J1ZmZlclN0YWNrMi5zZXRCdWZmZXIoIG90aGVyUm9vdHNbIGogXSApO1xuXG5cdFx0XHRyZXN1bHQgPSBfdHJhdmVyc2UoXG5cdFx0XHRcdDAsIDAsIG1hdHJpeFRvTG9jYWwsIGludk1hdCwgaW50ZXJzZWN0c1Jhbmdlcyxcblx0XHRcdFx0bm9kZU9mZnNldDEsIG5vZGVPZmZzZXQyLCAwLCAwLFxuXHRcdFx0XHRsb2NhbEJveCxcblx0XHRcdCk7XG5cblx0XHRcdF9idWZmZXJTdGFjazIuY2xlYXJCdWZmZXIoKTtcblx0XHRcdG5vZGVPZmZzZXQyICs9IG90aGVyUm9vdHNbIGogXS5ieXRlTGVuZ3RoIC8gQllURVNfUEVSX05PREU7XG5cblx0XHRcdGlmICggcmVzdWx0ICkge1xuXG5cdFx0XHRcdGJyZWFrO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyByZWxlYXNlIHN0YWNrIGluZm9cblx0XHRfYm94UG9vbC5yZWxlYXNlUHJpbWl0aXZlKCBsb2NhbEJveCApO1xuXHRcdF9idWZmZXJTdGFjazEuY2xlYXJCdWZmZXIoKTtcblx0XHRub2RlT2Zmc2V0MSArPSByb290c1sgaSBdLmJ5dGVMZW5ndGggLyBCWVRFU19QRVJfTk9ERTtcblxuXHRcdGlmICggcmVzdWx0ICkge1xuXG5cdFx0XHRicmVhaztcblxuXHRcdH1cblxuXHR9XG5cblx0X2FjdGl2ZSA9IGZhbHNlO1xuXHRyZXR1cm4gcmVzdWx0O1xuXG59XG5cbmZ1bmN0aW9uIF90cmF2ZXJzZShcblx0bm9kZTFJbmRleDMyLFxuXHRub2RlMkluZGV4MzIsXG5cdG1hdHJpeDJ0bzEsXG5cdG1hdHJpeDF0bzIsXG5cdGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXG5cdC8vIG9mZnNldHMgZm9yIGlkc1xuXHRub2RlMUluZGV4T2Zmc2V0ID0gMCxcblx0bm9kZTJJbmRleE9mZnNldCA9IDAsXG5cblx0Ly8gdHJlZSBkZXB0aFxuXHRkZXB0aDEgPSAwLFxuXHRkZXB0aDIgPSAwLFxuXG5cdGN1cnJCb3ggPSBudWxsLFxuXHRyZXZlcnNlZCA9IGZhbHNlLFxuXG4pIHtcblxuXHQvLyBnZXQgdGhlIGJ1ZmZlciBzdGFja3MgYXNzb2NpYXRlZCB3aXRoIHRoZSBjdXJyZW50IGluZGljZXNcblx0bGV0IGJ1ZmZlclN0YWNrMSwgYnVmZmVyU3RhY2syO1xuXHRpZiAoIHJldmVyc2VkICkge1xuXG5cdFx0YnVmZmVyU3RhY2sxID0gX2J1ZmZlclN0YWNrMjtcblx0XHRidWZmZXJTdGFjazIgPSBfYnVmZmVyU3RhY2sxO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRidWZmZXJTdGFjazEgPSBfYnVmZmVyU3RhY2sxO1xuXHRcdGJ1ZmZlclN0YWNrMiA9IF9idWZmZXJTdGFjazI7XG5cblx0fVxuXG5cdC8vIGdldCB0aGUgbG9jYWwgaW5zdGFuY2VzIG9mIHRoZSB0eXBlZCBidWZmZXJzXG5cdGNvbnN0XG5cdFx0ZmxvYXQzMkFycmF5MSA9IGJ1ZmZlclN0YWNrMS5mbG9hdDMyQXJyYXksXG5cdFx0dWludDMyQXJyYXkxID0gYnVmZmVyU3RhY2sxLnVpbnQzMkFycmF5LFxuXHRcdHVpbnQxNkFycmF5MSA9IGJ1ZmZlclN0YWNrMS51aW50MTZBcnJheSxcblx0XHRmbG9hdDMyQXJyYXkyID0gYnVmZmVyU3RhY2syLmZsb2F0MzJBcnJheSxcblx0XHR1aW50MzJBcnJheTIgPSBidWZmZXJTdGFjazIudWludDMyQXJyYXksXG5cdFx0dWludDE2QXJyYXkyID0gYnVmZmVyU3RhY2syLnVpbnQxNkFycmF5O1xuXG5cdGNvbnN0IG5vZGUxSW5kZXgxNiA9IG5vZGUxSW5kZXgzMiAqIDI7XG5cdGNvbnN0IG5vZGUySW5kZXgxNiA9IG5vZGUySW5kZXgzMiAqIDI7XG5cdGNvbnN0IGlzTGVhZjEgPSBJU19MRUFGKCBub2RlMUluZGV4MTYsIHVpbnQxNkFycmF5MSApO1xuXHRjb25zdCBpc0xlYWYyID0gSVNfTEVBRiggbm9kZTJJbmRleDE2LCB1aW50MTZBcnJheTIgKTtcblx0bGV0IHJlc3VsdCA9IGZhbHNlO1xuXHRpZiAoIGlzTGVhZjIgJiYgaXNMZWFmMSApIHtcblxuXHRcdC8vIGlmIGJvdGggYm91bmRzIGFyZSBsZWFmIG5vZGVzIHRoZW4gZmlyZSB0aGUgY2FsbGJhY2sgaWYgdGhlIGJveGVzIGludGVyc2VjdFxuXHRcdC8vIE5vdGUgdGhlIFwibm9kZUluZGV4XCIgdmFsdWVzIGFyZSBqdXN0IGludGVuZGVkIHRvIGJlIHVzZWQgYXMgdW5pcXVlIGlkZW50aWZpZXJzIGluIHRoZSB0cmVlIGFuZFxuXHRcdC8vIG5vdCB1c2VkIGZvciBhY2Nlc3NpbmcgZGF0YVxuXHRcdGlmICggcmV2ZXJzZWQgKSB7XG5cblx0XHRcdHJlc3VsdCA9IGludGVyc2VjdHNSYW5nZXNGdW5jKFxuXHRcdFx0XHRPRkZTRVQoIG5vZGUySW5kZXgzMiwgdWludDMyQXJyYXkyICksIENPVU5UKCBub2RlMkluZGV4MzIgKiAyLCB1aW50MTZBcnJheTIgKSxcblx0XHRcdFx0T0ZGU0VUKCBub2RlMUluZGV4MzIsIHVpbnQzMkFycmF5MSApLCBDT1VOVCggbm9kZTFJbmRleDMyICogMiwgdWludDE2QXJyYXkxICksXG5cdFx0XHRcdGRlcHRoMiwgbm9kZTJJbmRleE9mZnNldCArIG5vZGUySW5kZXgzMiAvIFVJTlQzMl9QRVJfTk9ERSxcblx0XHRcdFx0ZGVwdGgxLCBub2RlMUluZGV4T2Zmc2V0ICsgbm9kZTFJbmRleDMyIC8gVUlOVDMyX1BFUl9OT0RFLFxuXHRcdFx0KTtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdHJlc3VsdCA9IGludGVyc2VjdHNSYW5nZXNGdW5jKFxuXHRcdFx0XHRPRkZTRVQoIG5vZGUxSW5kZXgzMiwgdWludDMyQXJyYXkxICksIENPVU5UKCBub2RlMUluZGV4MzIgKiAyLCB1aW50MTZBcnJheTEgKSxcblx0XHRcdFx0T0ZGU0VUKCBub2RlMkluZGV4MzIsIHVpbnQzMkFycmF5MiApLCBDT1VOVCggbm9kZTJJbmRleDMyICogMiwgdWludDE2QXJyYXkyICksXG5cdFx0XHRcdGRlcHRoMSwgbm9kZTFJbmRleE9mZnNldCArIG5vZGUxSW5kZXgzMiAvIFVJTlQzMl9QRVJfTk9ERSxcblx0XHRcdFx0ZGVwdGgyLCBub2RlMkluZGV4T2Zmc2V0ICsgbm9kZTJJbmRleDMyIC8gVUlOVDMyX1BFUl9OT0RFLFxuXHRcdFx0KTtcblxuXHRcdH1cblxuXHR9IGVsc2UgaWYgKCBpc0xlYWYyICkge1xuXG5cdFx0Ly8gU1dBUFxuXHRcdC8vIElmIHdlJ3ZlIHRyYXZlcnNlZCB0byB0aGUgbGVhZiBub2RlIG9uIHRoZSBvdGhlciBidmggdGhlbiB3ZSBuZWVkIHRvIHN3YXAgb3ZlclxuXHRcdC8vIHRvIHRyYXZlcnNlIGRvd24gdGhlIGZpcnN0IG9uZVxuXG5cdFx0Ly8gZ2V0IHRoZSBuZXcgYm94IHRvIHVzZVxuXHRcdGNvbnN0IG5ld0JveCA9IF9ib3hQb29sLmdldFByaW1pdGl2ZSgpO1xuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIG5vZGUySW5kZXgzMiApLCBmbG9hdDMyQXJyYXkyLCBuZXdCb3ggKTtcblx0XHRuZXdCb3guYXBwbHlNYXRyaXg0KCBtYXRyaXgydG8xICk7XG5cblx0XHQvLyBnZXQgdGhlIGNoaWxkIGJvdW5kcyB0byBjaGVjayBiZWZvcmUgdHJhdmVyc2FsXG5cdFx0Y29uc3QgY2wxID0gTEVGVF9OT0RFKCBub2RlMUluZGV4MzIgKTtcblx0XHRjb25zdCBjcjEgPSBSSUdIVF9OT0RFKCBub2RlMUluZGV4MzIsIHVpbnQzMkFycmF5MSApO1xuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNsMSApLCBmbG9hdDMyQXJyYXkxLCBfbGVmdEJveDEgKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjcjEgKSwgZmxvYXQzMkFycmF5MSwgX3JpZ2h0Qm94MSApO1xuXG5cdFx0Ly8gcHJlY29tcHV0ZSB0aGUgaW50ZXJzZWN0aW9ucyBvdGhlcndpc2UgdGhlIGdsb2JhbCBib3hlcyB3aWxsIGJlIG1vZGlmaWVkIGR1cmluZyB0cmF2ZXJzYWxcblx0XHRjb25zdCBpbnRlcnNlY3RDbDEgPSBuZXdCb3guaW50ZXJzZWN0c0JveCggX2xlZnRCb3gxICk7XG5cdFx0Y29uc3QgaW50ZXJzZWN0Q3IxID0gbmV3Qm94LmludGVyc2VjdHNCb3goIF9yaWdodEJveDEgKTtcblx0XHRyZXN1bHQgPSAoXG5cdFx0XHRpbnRlcnNlY3RDbDEgJiYgX3RyYXZlcnNlKFxuXHRcdFx0XHRub2RlMkluZGV4MzIsIGNsMSwgbWF0cml4MXRvMiwgbWF0cml4MnRvMSwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdG5vZGUySW5kZXhPZmZzZXQsIG5vZGUxSW5kZXhPZmZzZXQsIGRlcHRoMiwgZGVwdGgxICsgMSxcblx0XHRcdFx0bmV3Qm94LCAhIHJldmVyc2VkLFxuXHRcdFx0KVxuXHRcdCkgfHwgKFxuXHRcdFx0aW50ZXJzZWN0Q3IxICYmIF90cmF2ZXJzZShcblx0XHRcdFx0bm9kZTJJbmRleDMyLCBjcjEsIG1hdHJpeDF0bzIsIG1hdHJpeDJ0bzEsIGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXHRcdFx0XHRub2RlMkluZGV4T2Zmc2V0LCBub2RlMUluZGV4T2Zmc2V0LCBkZXB0aDIsIGRlcHRoMSArIDEsXG5cdFx0XHRcdG5ld0JveCwgISByZXZlcnNlZCxcblx0XHRcdClcblx0XHQpO1xuXG5cdFx0X2JveFBvb2wucmVsZWFzZVByaW1pdGl2ZSggbmV3Qm94ICk7XG5cblx0fSBlbHNlIHtcblxuXHRcdC8vIGlmIG5laXRoZXIgYXJlIGxlYXZlcyB0aGVuIHdlIHNob3VsZCBzd2FwIGlmIG9uZSBvZiB0aGUgY2hpbGRyZW4gZG9lcyBub3Rcblx0XHQvLyBpbnRlcnNlY3Qgd2l0aCB0aGUgY3VycmVudCBib3VuZHNcblxuXHRcdC8vIGdldCB0aGUgY2hpbGQgYm91bmRzIHRvIGNoZWNrXG5cdFx0Y29uc3QgY2wyID0gTEVGVF9OT0RFKCBub2RlMkluZGV4MzIgKTtcblx0XHRjb25zdCBjcjIgPSBSSUdIVF9OT0RFKCBub2RlMkluZGV4MzIsIHVpbnQzMkFycmF5MiApO1xuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNsMiApLCBmbG9hdDMyQXJyYXkyLCBfbGVmdEJveDIgKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjcjIgKSwgZmxvYXQzMkFycmF5MiwgX3JpZ2h0Qm94MiApO1xuXG5cdFx0Y29uc3QgbGVmdEludGVyc2VjdHMgPSBjdXJyQm94LmludGVyc2VjdHNCb3goIF9sZWZ0Qm94MiApO1xuXHRcdGNvbnN0IHJpZ2h0SW50ZXJzZWN0cyA9IGN1cnJCb3guaW50ZXJzZWN0c0JveCggX3JpZ2h0Qm94MiApO1xuXHRcdGlmICggbGVmdEludGVyc2VjdHMgJiYgcmlnaHRJbnRlcnNlY3RzICkge1xuXG5cdFx0XHQvLyBjb250aW51ZSB0byB0cmF2ZXJzZSBib3RoIGNoaWxkcmVuIGlmIHRoZXkgYm90aCBpbnRlcnNlY3Rcblx0XHRcdHJlc3VsdCA9IF90cmF2ZXJzZShcblx0XHRcdFx0bm9kZTFJbmRleDMyLCBjbDIsIG1hdHJpeDJ0bzEsIG1hdHJpeDF0bzIsIGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXHRcdFx0XHRub2RlMUluZGV4T2Zmc2V0LCBub2RlMkluZGV4T2Zmc2V0LCBkZXB0aDEsIGRlcHRoMiArIDEsXG5cdFx0XHRcdGN1cnJCb3gsIHJldmVyc2VkLFxuXHRcdFx0KSB8fCBfdHJhdmVyc2UoXG5cdFx0XHRcdG5vZGUxSW5kZXgzMiwgY3IyLCBtYXRyaXgydG8xLCBtYXRyaXgxdG8yLCBpbnRlcnNlY3RzUmFuZ2VzRnVuYyxcblx0XHRcdFx0bm9kZTFJbmRleE9mZnNldCwgbm9kZTJJbmRleE9mZnNldCwgZGVwdGgxLCBkZXB0aDIgKyAxLFxuXHRcdFx0XHRjdXJyQm94LCByZXZlcnNlZCxcblx0XHRcdCk7XG5cblx0XHR9IGVsc2UgaWYgKCBsZWZ0SW50ZXJzZWN0cyApIHtcblxuXHRcdFx0aWYgKCBpc0xlYWYxICkge1xuXG5cdFx0XHRcdC8vIGlmIHRoZSBjdXJyZW50IGJveCBpcyBhIGxlYWYgdGhlbiBqdXN0IGNvbnRpbnVlXG5cdFx0XHRcdHJlc3VsdCA9IF90cmF2ZXJzZShcblx0XHRcdFx0XHRub2RlMUluZGV4MzIsIGNsMiwgbWF0cml4MnRvMSwgbWF0cml4MXRvMiwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdFx0bm9kZTFJbmRleE9mZnNldCwgbm9kZTJJbmRleE9mZnNldCwgZGVwdGgxLCBkZXB0aDIgKyAxLFxuXHRcdFx0XHRcdGN1cnJCb3gsIHJldmVyc2VkLFxuXHRcdFx0XHQpO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdC8vIFNXQVBcblx0XHRcdFx0Ly8gaWYgb25seSBvbmUgYm94IGludGVyc2VjdHMgdGhlbiB3ZSBoYXZlIHRvIHN3YXAgdG8gdGhlIG90aGVyIGJ2aCB0byBjb250aW51ZVxuXHRcdFx0XHRjb25zdCBuZXdCb3ggPSBfYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRcdFx0bmV3Qm94LmNvcHkoIF9sZWZ0Qm94MiApLmFwcGx5TWF0cml4NCggbWF0cml4MnRvMSApO1xuXG5cdFx0XHRcdGNvbnN0IGNsMSA9IExFRlRfTk9ERSggbm9kZTFJbmRleDMyICk7XG5cdFx0XHRcdGNvbnN0IGNyMSA9IFJJR0hUX05PREUoIG5vZGUxSW5kZXgzMiwgdWludDMyQXJyYXkxICk7XG5cdFx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNsMSApLCBmbG9hdDMyQXJyYXkxLCBfbGVmdEJveDEgKTtcblx0XHRcdFx0YXJyYXlUb0JveCggQk9VTkRJTkdfREFUQV9JTkRFWCggY3IxICksIGZsb2F0MzJBcnJheTEsIF9yaWdodEJveDEgKTtcblxuXHRcdFx0XHQvLyBwcmVjb21wdXRlIHRoZSBpbnRlcnNlY3Rpb25zIG90aGVyd2lzZSB0aGUgZ2xvYmFsIGJveGVzIHdpbGwgYmUgbW9kaWZpZWQgZHVyaW5nIHRyYXZlcnNhbFxuXHRcdFx0XHRjb25zdCBpbnRlcnNlY3RDbDEgPSBuZXdCb3guaW50ZXJzZWN0c0JveCggX2xlZnRCb3gxICk7XG5cdFx0XHRcdGNvbnN0IGludGVyc2VjdENyMSA9IG5ld0JveC5pbnRlcnNlY3RzQm94KCBfcmlnaHRCb3gxICk7XG5cdFx0XHRcdHJlc3VsdCA9IChcblx0XHRcdFx0XHRpbnRlcnNlY3RDbDEgJiYgX3RyYXZlcnNlKFxuXHRcdFx0XHRcdFx0Y2wyLCBjbDEsIG1hdHJpeDF0bzIsIG1hdHJpeDJ0bzEsIGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXHRcdFx0XHRcdFx0bm9kZTJJbmRleE9mZnNldCwgbm9kZTFJbmRleE9mZnNldCwgZGVwdGgyLCBkZXB0aDEgKyAxLFxuXHRcdFx0XHRcdFx0bmV3Qm94LCAhIHJldmVyc2VkLFxuXHRcdFx0XHRcdClcblx0XHRcdFx0KSB8fCAoXG5cdFx0XHRcdFx0aW50ZXJzZWN0Q3IxICYmIF90cmF2ZXJzZShcblx0XHRcdFx0XHRcdGNsMiwgY3IxLCBtYXRyaXgxdG8yLCBtYXRyaXgydG8xLCBpbnRlcnNlY3RzUmFuZ2VzRnVuYyxcblx0XHRcdFx0XHRcdG5vZGUySW5kZXhPZmZzZXQsIG5vZGUxSW5kZXhPZmZzZXQsIGRlcHRoMiwgZGVwdGgxICsgMSxcblx0XHRcdFx0XHRcdG5ld0JveCwgISByZXZlcnNlZCxcblx0XHRcdFx0XHQpXG5cdFx0XHRcdCk7XG5cblx0XHRcdFx0X2JveFBvb2wucmVsZWFzZVByaW1pdGl2ZSggbmV3Qm94ICk7XG5cblx0XHRcdH1cblxuXHRcdH0gZWxzZSBpZiAoIHJpZ2h0SW50ZXJzZWN0cyApIHtcblxuXHRcdFx0aWYgKCBpc0xlYWYxICkge1xuXG5cdFx0XHRcdC8vIGlmIHRoZSBjdXJyZW50IGJveCBpcyBhIGxlYWYgdGhlbiBqdXN0IGNvbnRpbnVlXG5cdFx0XHRcdHJlc3VsdCA9IF90cmF2ZXJzZShcblx0XHRcdFx0XHRub2RlMUluZGV4MzIsIGNyMiwgbWF0cml4MnRvMSwgbWF0cml4MXRvMiwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdFx0bm9kZTFJbmRleE9mZnNldCwgbm9kZTJJbmRleE9mZnNldCwgZGVwdGgxLCBkZXB0aDIgKyAxLFxuXHRcdFx0XHRcdGN1cnJCb3gsIHJldmVyc2VkLFxuXHRcdFx0XHQpO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdC8vIFNXQVBcblx0XHRcdFx0Ly8gaWYgb25seSBvbmUgYm94IGludGVyc2VjdHMgdGhlbiB3ZSBoYXZlIHRvIHN3YXAgdG8gdGhlIG90aGVyIGJ2aCB0byBjb250aW51ZVxuXHRcdFx0XHRjb25zdCBuZXdCb3ggPSBfYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRcdFx0bmV3Qm94LmNvcHkoIF9yaWdodEJveDIgKS5hcHBseU1hdHJpeDQoIG1hdHJpeDJ0bzEgKTtcblxuXHRcdFx0XHRjb25zdCBjbDEgPSBMRUZUX05PREUoIG5vZGUxSW5kZXgzMiApO1xuXHRcdFx0XHRjb25zdCBjcjEgPSBSSUdIVF9OT0RFKCBub2RlMUluZGV4MzIsIHVpbnQzMkFycmF5MSApO1xuXHRcdFx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjbDEgKSwgZmxvYXQzMkFycmF5MSwgX2xlZnRCb3gxICk7XG5cdFx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNyMSApLCBmbG9hdDMyQXJyYXkxLCBfcmlnaHRCb3gxICk7XG5cblx0XHRcdFx0Ly8gcHJlY29tcHV0ZSB0aGUgaW50ZXJzZWN0aW9ucyBvdGhlcndpc2UgdGhlIGdsb2JhbCBib3hlcyB3aWxsIGJlIG1vZGlmaWVkIGR1cmluZyB0cmF2ZXJzYWxcblx0XHRcdFx0Y29uc3QgaW50ZXJzZWN0Q2wxID0gbmV3Qm94LmludGVyc2VjdHNCb3goIF9sZWZ0Qm94MSApO1xuXHRcdFx0XHRjb25zdCBpbnRlcnNlY3RDcjEgPSBuZXdCb3guaW50ZXJzZWN0c0JveCggX3JpZ2h0Qm94MSApO1xuXHRcdFx0XHRyZXN1bHQgPSAoXG5cdFx0XHRcdFx0aW50ZXJzZWN0Q2wxICYmIF90cmF2ZXJzZShcblx0XHRcdFx0XHRcdGNyMiwgY2wxLCBtYXRyaXgxdG8yLCBtYXRyaXgydG8xLCBpbnRlcnNlY3RzUmFuZ2VzRnVuYyxcblx0XHRcdFx0XHRcdG5vZGUySW5kZXhPZmZzZXQsIG5vZGUxSW5kZXhPZmZzZXQsIGRlcHRoMiwgZGVwdGgxICsgMSxcblx0XHRcdFx0XHRcdG5ld0JveCwgISByZXZlcnNlZCxcblx0XHRcdFx0XHQpXG5cdFx0XHRcdCkgfHwgKFxuXHRcdFx0XHRcdGludGVyc2VjdENyMSAmJiBfdHJhdmVyc2UoXG5cdFx0XHRcdFx0XHRjcjIsIGNyMSwgbWF0cml4MXRvMiwgbWF0cml4MnRvMSwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdFx0XHRub2RlMkluZGV4T2Zmc2V0LCBub2RlMUluZGV4T2Zmc2V0LCBkZXB0aDIsIGRlcHRoMSArIDEsXG5cdFx0XHRcdFx0XHRuZXdCb3gsICEgcmV2ZXJzZWQsXG5cdFx0XHRcdFx0KVxuXHRcdFx0XHQpO1xuXG5cdFx0XHRcdF9ib3hQb29sLnJlbGVhc2VQcmltaXRpdmUoIG5ld0JveCApO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0fVxuXG5cdHJldHVybiByZXN1bHQ7XG5cbn1cblxuIiwgImltcG9ydCB7IENPVU5ULCBJU19MRUFGLCBMRUZUX05PREUsIE9GRlNFVCwgUklHSFRfTk9ERSwgU1BMSVRfQVhJUyB9IGZyb20gJy4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcblxuZXhwb3J0IGNvbnN0IEJWSFRyYXZlcnNhbEhlbHBlciA9IG5ldyAoIGNsYXNzIHtcblxuXHRjb25zdHJ1Y3RvcigpIHtcblxuXHRcdGxldCBidWZmZXIgPSBudWxsO1xuXHRcdGxldCB1aW50MzJBcnJheSA9IG51bGw7XG5cdFx0bGV0IHVpbnQxNkFycmF5ID0gbnVsbDtcblx0XHRsZXQgdHJhdmVyc2luZyA9IGZhbHNlO1xuXG5cdFx0dGhpcy5yb290ID0gbnVsbDtcblx0XHR0aGlzLmJ1ZmZlciA9IG51bGw7XG5cdFx0dGhpcy51aW50MzJBcnJheSA9IG51bGw7XG5cdFx0dGhpcy51aW50MTZBcnJheSA9IG51bGw7XG5cblx0XHR0aGlzLnNldEJWSCA9ICggYnZoLCByb290ICkgPT4ge1xuXG5cdFx0XHRpZiAoIHRyYXZlcnNpbmcgKSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIVHJhdmVyc2FsSGVscGVyOiBjYW5ub3QgY2FsbCBzZXRCVkggZHVyaW5nIGFuIGFjdGl2ZSB0cmF2ZXJzYWwuJyApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHRoaXMucm9vdCA9IHJvb3Q7XG5cdFx0XHR0aGlzLmJ1ZmZlciA9IGJ1ZmZlciA9IGJ2aC5fcm9vdHNbIHJvb3QgXTtcblx0XHRcdHRoaXMudWludDE2QXJyYXkgPSB1aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggYnVmZmVyICk7XG5cdFx0XHR0aGlzLnVpbnQzMkFycmF5ID0gdWludDMyQXJyYXkgPSBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApO1xuXG5cdFx0fTtcblxuXHRcdHRoaXMucmVzZXQgPSAoKSA9PiB7XG5cblx0XHRcdHRoaXMucm9vdCA9IG51bGw7XG5cdFx0XHR0aGlzLmJ1ZmZlciA9IGJ1ZmZlciA9IG51bGw7XG5cdFx0XHR0aGlzLnVpbnQxNkFycmF5ID0gdWludDE2QXJyYXkgPSBudWxsO1xuXHRcdFx0dGhpcy51aW50MzJBcnJheSA9IHVpbnQzMkFycmF5ID0gbnVsbDtcblxuXHRcdH07XG5cblx0XHR0aGlzLmdldFJhbmdlU3RhcnQgPSBub2RlMzJJbmRleCA9PiB7XG5cblx0XHRcdGxldCBub2RlMTZJbmRleCA9IG5vZGUzMkluZGV4ICogMjtcblx0XHRcdHdoaWxlICggISBJU19MRUFGKCBub2RlMTZJbmRleCwgdWludDE2QXJyYXkgKSApIHtcblxuXHRcdFx0XHRub2RlMzJJbmRleCA9IExFRlRfTk9ERSggbm9kZTMySW5kZXggKTtcblx0XHRcdFx0bm9kZTE2SW5kZXggPSBub2RlMzJJbmRleCAqIDI7XG5cblx0XHRcdH1cblxuXHRcdFx0cmV0dXJuIE9GRlNFVCggbm9kZTMySW5kZXgsIHVpbnQzMkFycmF5ICk7XG5cblx0XHR9O1xuXG5cdFx0dGhpcy5nZXRSYW5nZUVuZCA9IG5vZGUzMkluZGV4ID0+IHtcblxuXHRcdFx0bGV0IG5vZGUxNkluZGV4ID0gbm9kZTMySW5kZXggKiAyO1xuXHRcdFx0d2hpbGUgKCAhIElTX0xFQUYoIG5vZGUxNkluZGV4LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdG5vZGUzMkluZGV4ID0gUklHSFRfTk9ERSggbm9kZTMySW5kZXgsIHVpbnQzMkFycmF5ICk7XG5cdFx0XHRcdG5vZGUxNkluZGV4ID0gbm9kZTMySW5kZXggKiAyO1xuXG5cdFx0XHR9XG5cblx0XHRcdHJldHVybiBPRkZTRVQoIG5vZGUzMkluZGV4LCB1aW50MzJBcnJheSApICsgQ09VTlQoIG5vZGUxNkluZGV4LCB1aW50MTZBcnJheSApO1xuXG5cdFx0fTtcblxuXHRcdC8vIGludGVybmFsIHJlY3Vyc2l2ZSB3YWxrIC0gdGhlIHB1YmxpYyBcInRyYXZlcnNlQnVmZmVyXCIgd3JhcHMgdGhpcyB3aXRoIHRoZSByZS1lbnRyYW5jeSBndWFyZFxuXHRcdGNvbnN0IHdhbGsgPSAoIGNhbGxiYWNrLCBub2RlMzJJbmRleCwgZGVwdGggKSA9PiB7XG5cblx0XHRcdGNvbnN0IG5vZGUxNkluZGV4ID0gbm9kZTMySW5kZXggKiAyO1xuXHRcdFx0Y29uc3QgaXNMZWFmID0gSVNfTEVBRiggbm9kZTE2SW5kZXgsIHVpbnQxNkFycmF5ICk7XG5cdFx0XHRjb25zdCBzdG9wVHJhdmVyc2FsID0gY2FsbGJhY2soIGRlcHRoLCBpc0xlYWYsIG5vZGUzMkluZGV4ICk7XG5cdFx0XHRpZiAoICEgc3RvcFRyYXZlcnNhbCAmJiAhIGlzTGVhZiApIHtcblxuXHRcdFx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlMzJJbmRleCApO1xuXHRcdFx0XHRjb25zdCByaWdodCA9IFJJR0hUX05PREUoIG5vZGUzMkluZGV4LCB1aW50MzJBcnJheSApO1xuXHRcdFx0XHR3YWxrKCBjYWxsYmFjaywgbGVmdCwgZGVwdGggKyAxICk7XG5cdFx0XHRcdHdhbGsoIGNhbGxiYWNrLCByaWdodCwgZGVwdGggKyAxICk7XG5cblx0XHRcdH1cblxuXHRcdH07XG5cblx0XHR0aGlzLnRyYXZlcnNlQnVmZmVyID0gY2FsbGJhY2sgPT4ge1xuXG5cdFx0XHRpZiAoIHRyYXZlcnNpbmcgKSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIVHJhdmVyc2FsSGVscGVyOiBjYW5ub3Qgc3RhcnQgYSB0cmF2ZXJzYWwgZHVyaW5nIGFuIGFjdGl2ZSB0cmF2ZXJzYWwuJyApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHRyYXZlcnNpbmcgPSB0cnVlO1xuXHRcdFx0dHJ5IHtcblxuXHRcdFx0XHR3YWxrKCBjYWxsYmFjaywgMCwgMCApO1xuXG5cdFx0XHR9IGZpbmFsbHkge1xuXG5cdFx0XHRcdHRyYXZlcnNpbmcgPSBmYWxzZTtcblxuXHRcdFx0fVxuXG5cdFx0fTtcblxuXHRcdHRoaXMudHJhdmVyc2UgPSBjYWxsYmFjayA9PiB7XG5cblx0XHRcdHRoaXMudHJhdmVyc2VCdWZmZXIoICggZGVwdGgsIGlzTGVhZiwgbm9kZTMySW5kZXggKSA9PiB7XG5cblx0XHRcdFx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRcdFx0XHRjb25zdCBub2RlMTZJbmRleCA9IG5vZGUzMkluZGV4ICogMjtcblx0XHRcdFx0XHRjb25zdCBvZmZzZXQgPSB1aW50MzJBcnJheVsgbm9kZTMySW5kZXggKyA2IF07XG5cdFx0XHRcdFx0Y29uc3QgY291bnQgPSB1aW50MTZBcnJheVsgbm9kZTE2SW5kZXggKyAxNCBdO1xuXHRcdFx0XHRcdHJldHVybiBjYWxsYmFjayggZGVwdGgsIGlzTGVhZiwgbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyLCBub2RlMzJJbmRleCAqIDQsIDYgKSwgb2Zmc2V0LCBjb3VudCApO1xuXG5cdFx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0XHRjb25zdCBzcGxpdEF4aXMgPSBTUExJVF9BWElTKCBub2RlMzJJbmRleCwgdWludDMyQXJyYXkgKTtcblx0XHRcdFx0XHRyZXR1cm4gY2FsbGJhY2soIGRlcHRoLCBpc0xlYWYsIG5ldyBGbG9hdDMyQXJyYXkoIGJ1ZmZlciwgbm9kZTMySW5kZXggKiA0LCA2ICksIHNwbGl0QXhpcyApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fSApO1xuXG5cdFx0fTtcblxuXHR9XG5cbn0gKSgpO1xuIiwgIi8qKiBAaW1wb3J0IHsgQnVmZmVyR2VvbWV0cnkgfSBmcm9tICd0aHJlZScgKi9cbmltcG9ydCB7IEJveDMgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBTS0lQX0dFTkVSQVRJT04sIERFRkFVTFRfT1BUSU9OUyB9IGZyb20gJy4vQ29uc3RhbnRzLmpzJztcbmltcG9ydCB7IGlzU2hhcmVkQXJyYXlCdWZmZXJTdXBwb3J0ZWQgfSBmcm9tICcuLi91dGlscy9CdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBlbnN1cmVJbmRleCwgZ2V0Um9vdFByaW1pdGl2ZVJhbmdlcyB9IGZyb20gJy4vYnVpbGQvZ2VvbWV0cnlVdGlscy5qcyc7XG5pbXBvcnQgeyBCVkggfSBmcm9tICcuL0JWSC5qcyc7XG5cbi8vIGNvbnN0cnVjdCBhIG5ldyBidWZmZXIgdGhhdCBwb2ludHMgdG8gdGhlIHNldCBvZiB0cmlhbmdsZXMgcmVwcmVzZW50ZWQgYnkgdGhlIGdpdmVuIHJhbmdlc1xuZXhwb3J0IGZ1bmN0aW9uIGdlbmVyYXRlSW5kaXJlY3RCdWZmZXIoIHJhbmdlcywgdXNlU2hhcmVkQXJyYXlCdWZmZXIgKSB7XG5cblx0Y29uc3QgbGFzdFJhbmdlID0gcmFuZ2VzWyByYW5nZXMubGVuZ3RoIC0gMSBdO1xuXHRjb25zdCB1c2VVaW50MzIgPSBsYXN0UmFuZ2Uub2Zmc2V0ICsgbGFzdFJhbmdlLmNvdW50ID4gMiAqKiAxNjtcblxuXHQvLyB1c2UgZ2V0Um9vdEluZGV4UmFuZ2VzIHdoaWNoIGV4Y2x1ZGVzIGdhcHNcblx0Y29uc3QgbGVuZ3RoID0gcmFuZ2VzLnJlZHVjZSggKCBhY2MsIHZhbCApID0+IGFjYyArIHZhbC5jb3VudCwgMCApO1xuXHRjb25zdCBieXRlQ291bnQgPSB1c2VVaW50MzIgPyA0IDogMjtcblx0Y29uc3QgYnVmZmVyID0gdXNlU2hhcmVkQXJyYXlCdWZmZXIgPyBuZXcgU2hhcmVkQXJyYXlCdWZmZXIoIGxlbmd0aCAqIGJ5dGVDb3VudCApIDogbmV3IEFycmF5QnVmZmVyKCBsZW5ndGggKiBieXRlQ291bnQgKTtcblx0Y29uc3QgaW5kaXJlY3RCdWZmZXIgPSB1c2VVaW50MzIgPyBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApIDogbmV3IFVpbnQxNkFycmF5KCBidWZmZXIgKTtcblxuXHQvLyBjb25zdHJ1Y3QgYSBjb21wYWN0IGZvcm0gb2YgdGhlIHRyaWFuZ2xlcyBpbiB0aGVzZSByYW5nZXNcblx0bGV0IGluZGV4ID0gMDtcblx0Zm9yICggbGV0IHIgPSAwOyByIDwgcmFuZ2VzLmxlbmd0aDsgciArKyApIHtcblxuXHRcdGNvbnN0IHsgb2Zmc2V0LCBjb3VudCB9ID0gcmFuZ2VzWyByIF07XG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgY291bnQ7IGkgKysgKSB7XG5cblx0XHRcdGluZGlyZWN0QnVmZmVyWyBpbmRleCArIGkgXSA9IG9mZnNldCArIGk7XG5cblx0XHR9XG5cblx0XHRpbmRleCArPSBjb3VudDtcblxuXHR9XG5cblx0cmV0dXJuIGluZGlyZWN0QnVmZmVyO1xuXG59XG5cbi8qKlxuICogQWJzdHJhY3QgYmFzZSBjbGFzcyBmb3IgZ2VvbWV0cnktYmFja2VkIEJWSCBpbXBsZW1lbnRhdGlvbnMuIEhhbmRsZXMgZ2VvbWV0cnlcbiAqIGluZGV4aW5nLCBpbmRpcmVjdCBtb2RlLCBhbmQgYm91bmRpbmcgYm94IGluaXRpYWxpemF0aW9uLiBTdWJjbGFzc2VzIGltcGxlbWVudFxuICogcHJpbWl0aXZlLXNwZWNpZmljIGJvdW5kcyBjb21wdXRhdGlvbiBhbmQgcmF5Y2FzdGluZyB2aWEgYHdyaXRlUHJpbWl0aXZlQm91bmRzYFxuICogYW5kIGByYXljYXN0T2JqZWN0M0RgLlxuICpcbiAqIEBwYXJhbSB7QnVmZmVyR2VvbWV0cnl9IGdlb21ldHJ5XG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG4gKiBAcGFyYW0ge251bWJlcn0gW29wdGlvbnMuc3RyYXRlZ3k9Q0VOVEVSXSAtIFNwbGl0IHN0cmF0ZWd5OiBgQ0VOVEVSYCwgYEFWRVJBR0VgLCBvciBgU0FIYC5cbiAqIEBwYXJhbSB7bnVtYmVyfSBbb3B0aW9ucy5tYXhEZXB0aD00MF0gLSBNYXhpbXVtIHRyZWUgZGVwdGguIE5vdGUgdGhhdCB0aGlzIGNhbiBjYXVzZSB0aGUgdGFyZ2V0IGxlYWYgc2l6ZSB0byBub3RcbiAqIGJlIG1ldCBpZiB0aGUgdHJlZSBpcyB0cnVuY2F0ZWQuXG4gKiBAcGFyYW0ge251bWJlcn0gW29wdGlvbnMudGFyZ2V0TGVhZlNpemU9MTBdIC0gVGhlIHRhcmdldCBudW1iZXIgb2YgcHJpbWl0aXZlcyBwZXIgbGVhZiBub2RlLiBOb3RlIHRoYXQgdGhpcyBpc1xuICogYSBzb2Z0IGxpbWl0IGFuZCBnZW5lcmF0aW9uIHN0cmF0ZWdpZXMgbGlrZSBTQUggd2lsbCB0ZXJtaW5hdGUgZWFybHkgaWYgdGhlIGhldXJpc3RpYyBkZXRlcm1pbmVzLlxuICogQHBhcmFtIHtib29sZWFufSBbb3B0aW9ucy5zZXRCb3VuZGluZ0JveD10cnVlXSAtIFNldCBgZ2VvbWV0cnkuYm91bmRpbmdCb3hgIGlmIG5vdCBhbHJlYWR5IHByZXNlbnQuXG4gKiBAcGFyYW0ge2Jvb2xlYW59IFtvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyPWZhbHNlXSAtIFVzZSBgU2hhcmVkQXJyYXlCdWZmZXJgIGZvciBCVkggcm9vdCBidWZmZXJzLlxuICogQHBhcmFtIHtib29sZWFufSBbb3B0aW9ucy5pbmRpcmVjdD1mYWxzZV0gLSBCdWlsZCB1c2luZyBhbiBpbmRpcmVjdCBidWZmZXIsIGxlYXZpbmcgdGhlIG9yaWdpbmFsIGluZGV4IHVubW9kaWZpZWQuXG4gKiBAcGFyYW0ge2Jvb2xlYW59IFtvcHRpb25zLnZlcmJvc2U9dHJ1ZV0gLSBMb2cgYnVpbGQgcHJvZ3Jlc3MgdG8gdGhlIGNvbnNvbGUuXG4gKiBAcGFyYW0ge0Z1bmN0aW9ufG51bGx9IFtvcHRpb25zLm9uUHJvZ3Jlc3M9bnVsbF0gLSBDYWxsZWQgd2l0aCBhIHByb2dyZXNzIHZhbHVlIGluIFswLCAxXSBkdXJpbmcgYnVpbGQuXG4gKiBAcGFyYW0ge09iamVjdHxudWxsfSBbb3B0aW9ucy5yYW5nZT1udWxsXSAtIFJlc3RyaWN0IHRoZSBCVkggdG8gYSBzcGVjaWZpYyBnZW9tZXRyeSBncm91cCByYW5nZS5cbiAqIEBleHRlbmRzIEJWSFxuICovXG5leHBvcnQgY2xhc3MgR2VvbWV0cnlCVkggZXh0ZW5kcyBCVkgge1xuXG5cdC8qKlxuXHQgKiBXaGV0aGVyIHRoZSBCVkggd2FzIGJ1aWx0IGluIGluZGlyZWN0IG1vZGUuXG5cdCAqIEB0eXBlIHtib29sZWFufVxuXHQgKiBAcmVhZG9ubHlcblx0ICovXG5cdGdldCBpbmRpcmVjdCgpIHtcblxuXHRcdHJldHVybiAhICEgdGhpcy5faW5kaXJlY3RCdWZmZXI7XG5cblx0fVxuXG5cdGdldCBwcmltaXRpdmVTdHJpZGUoKSB7XG5cblx0XHRyZXR1cm4gbnVsbDtcblxuXHR9XG5cblx0Z2V0IHByaW1pdGl2ZUJ1ZmZlclN0cmlkZSgpIHtcblxuXHRcdHJldHVybiB0aGlzLmluZGlyZWN0ID8gMSA6IHRoaXMucHJpbWl0aXZlU3RyaWRlO1xuXG5cdH1cblx0c2V0IHByaW1pdGl2ZUJ1ZmZlclN0cmlkZSggdiApIHt9XG5cblx0Z2V0IHByaW1pdGl2ZUJ1ZmZlcigpIHtcblxuXHRcdHJldHVybiB0aGlzLmluZGlyZWN0ID8gdGhpcy5faW5kaXJlY3RCdWZmZXIgOiB0aGlzLmdlb21ldHJ5LmluZGV4LmFycmF5O1xuXG5cdH1cblx0c2V0IHByaW1pdGl2ZUJ1ZmZlciggdiApIHt9XG5cblx0Y29uc3RydWN0b3IoIGdlb21ldHJ5LCBvcHRpb25zID0ge30gKSB7XG5cblx0XHRpZiAoICEgZ2VvbWV0cnkuaXNCdWZmZXJHZW9tZXRyeSApIHtcblxuXHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIOiBPbmx5IEJ1ZmZlckdlb21ldHJpZXMgYXJlIHN1cHBvcnRlZC4nICk7XG5cblx0XHR9IGVsc2UgaWYgKCBnZW9tZXRyeS5pbmRleCAmJiBnZW9tZXRyeS5pbmRleC5pc0ludGVybGVhdmVkQnVmZmVyQXR0cmlidXRlICkge1xuXG5cdFx0XHR0aHJvdyBuZXcgRXJyb3IoICdCVkg6IEludGVybGVhdmVkQnVmZmVyQXR0cmlidXRlIGlzIG5vdCBzdXBwb3J0ZWQgZm9yIHRoZSBpbmRleCBhdHRyaWJ1dGUuJyApO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyICYmICEgaXNTaGFyZWRBcnJheUJ1ZmZlclN1cHBvcnRlZCgpICkge1xuXG5cdFx0XHR0aHJvdyBuZXcgRXJyb3IoICdCVkg6IFNoYXJlZEFycmF5QnVmZmVyIGlzIG5vdCBhdmFpbGFibGUuJyApO1xuXG5cdFx0fVxuXG5cdFx0c3VwZXIoKTtcblxuXHRcdC8vIHJldGFpbiByZWZlcmVuY2VzIHRvIHRoZSBnZW9tZXRyeSBzbyB3ZSBjYW4gdXNlIHRoZW0gaXQgd2l0aG91dCBoYXZpbmcgdG9cblx0XHQvLyB0YWtlIGEgZ2VvbWV0cnkgcmVmZXJlbmNlIGluIGV2ZXJ5IGZ1bmN0aW9uLlxuXG5cdFx0LyoqXG5cdFx0ICogVGhlIGdlb21ldHJ5IHRoaXMgQlZIIHdhcyBidWlsdCBmcm9tLlxuXHRcdCAqIEB0eXBlIHtCdWZmZXJHZW9tZXRyeX1cblx0XHQgKiBAcmVhZG9ubHlcblx0XHQgKi9cblx0XHR0aGlzLmdlb21ldHJ5ID0gZ2VvbWV0cnk7XG5cdFx0dGhpcy5yZXNvbHZlUHJpbWl0aXZlSW5kZXggPSBvcHRpb25zLmluZGlyZWN0ID8gaSA9PiB0aGlzLl9pbmRpcmVjdEJ1ZmZlclsgaSBdIDogaSA9PiBpO1xuXHRcdHRoaXMucHJpbWl0aXZlQnVmZmVyID0gbnVsbDtcblx0XHR0aGlzLnByaW1pdGl2ZUJ1ZmZlclN0cmlkZSA9IG51bGw7XG5cdFx0dGhpcy5faW5kaXJlY3RCdWZmZXIgPSBudWxsO1xuXG5cdFx0b3B0aW9ucyA9IHtcblx0XHRcdC4uLkRFRkFVTFRfT1BUSU9OUyxcblx0XHRcdC4uLm9wdGlvbnMsXG5cdFx0fTtcblxuXHRcdC8vIGJ1aWxkIHRoZSBCVkggdW5sZXNzIHdlJ3JlIGRlc2VyaWFsaXppbmdcblx0XHRpZiAoICEgb3B0aW9uc1sgU0tJUF9HRU5FUkFUSU9OIF0gKSB7XG5cblx0XHRcdHRoaXMuaW5pdCggb3B0aW9ucyApO1xuXG5cdFx0fVxuXG5cdH1cblxuXHRpbml0KCBvcHRpb25zICkge1xuXG5cdFx0Y29uc3QgeyBnZW9tZXRyeSwgcHJpbWl0aXZlU3RyaWRlIH0gPSB0aGlzO1xuXG5cdFx0aWYgKCBvcHRpb25zLmluZGlyZWN0ICkge1xuXG5cdFx0XHQvLyBjb25zdHJ1Y3QgYW4gYnVmZmVyIHRoYXQgaXMgaW5kaXJlY3RseSBzb3J0cyB0aGUgdHJpYW5nbGVzIHVzZWQgZm9yIHRoZSBCVkhcblx0XHRcdGNvbnN0IHJhbmdlcyA9IGdldFJvb3RQcmltaXRpdmVSYW5nZXMoIGdlb21ldHJ5LCBvcHRpb25zLnJhbmdlLCBwcmltaXRpdmVTdHJpZGUgKTtcblx0XHRcdGNvbnN0IGluZGlyZWN0QnVmZmVyID0gZ2VuZXJhdGVJbmRpcmVjdEJ1ZmZlciggcmFuZ2VzLCBvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyICk7XG5cdFx0XHR0aGlzLl9pbmRpcmVjdEJ1ZmZlciA9IGluZGlyZWN0QnVmZmVyO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0ZW5zdXJlSW5kZXgoIGdlb21ldHJ5LCBvcHRpb25zICk7XG5cblx0XHR9XG5cblx0XHRzdXBlci5pbml0KCBvcHRpb25zICk7XG5cblx0XHRpZiAoICEgZ2VvbWV0cnkuYm91bmRpbmdCb3ggJiYgb3B0aW9ucy5zZXRCb3VuZGluZ0JveCApIHtcblxuXHRcdFx0Z2VvbWV0cnkuYm91bmRpbmdCb3ggPSB0aGlzLmdldEJvdW5kaW5nQm94KCBuZXcgQm94MygpICk7XG5cblx0XHR9XG5cblx0fVxuXG5cdC8vIEFic3RyYWN0IG1ldGhvZHMgdG8gYmUgaW1wbGVtZW50ZWQgYnkgc3ViY2xhc3Nlc1xuXHRnZXRSb290UmFuZ2VzKCByYW5nZSApIHtcblxuXHRcdC8vIFRPRE86IGNhbiB3ZSBhdm9pZCBwYXNzaW5nIG9wdGlvbnMgaW4gaGVyZVxuXHRcdGlmICggdGhpcy5pbmRpcmVjdCApIHtcblxuXHRcdFx0cmV0dXJuIFsgeyBvZmZzZXQ6IDAsIGNvdW50OiB0aGlzLl9pbmRpcmVjdEJ1ZmZlci5sZW5ndGggfSBdO1xuXG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gZ2V0Um9vdFByaW1pdGl2ZVJhbmdlcyggdGhpcy5nZW9tZXRyeSwgcmFuZ2UsIHRoaXMucHJpbWl0aXZlU3RyaWRlICk7XG5cblx0XHR9XG5cblx0fVxuXG5cdHJheWNhc3RPYmplY3QzRCggLyogb2JqZWN0LCByYXljYXN0ZXIsIGludGVyc2VjdHMgPSBbXSAqLyApIHtcblxuXHRcdHRocm93IG5ldyBFcnJvciggJ0JWSDogcmF5Y2FzdE9iamVjdDNEKCkgbm90IGltcGxlbWVudGVkJyApO1xuXG5cdH1cblxufVxuIiwgImV4cG9ydCBmdW5jdGlvbiBpc1NoYXJlZEFycmF5QnVmZmVyU3VwcG9ydGVkKCkge1xuXG5cdHJldHVybiB0eXBlb2YgU2hhcmVkQXJyYXlCdWZmZXIgIT09ICd1bmRlZmluZWQnO1xuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBjb252ZXJ0VG9CdWZmZXJUeXBlKCBhcnJheSwgQnVmZmVyQ29uc3RydWN0b3IgKSB7XG5cblx0aWYgKCBhcnJheSA9PT0gbnVsbCApIHtcblxuXHRcdHJldHVybiBhcnJheTtcblxuXHR9IGVsc2UgaWYgKCBhcnJheS5idWZmZXIgKSB7XG5cblx0XHRjb25zdCBidWZmZXIgPSBhcnJheS5idWZmZXI7XG5cdFx0aWYgKCBidWZmZXIuY29uc3RydWN0b3IgPT09IEJ1ZmZlckNvbnN0cnVjdG9yICkge1xuXG5cdFx0XHRyZXR1cm4gYXJyYXk7XG5cblx0XHR9XG5cblx0XHRjb25zdCBBcnJheUNvbnN0cnVjdG9yID0gYXJyYXkuY29uc3RydWN0b3I7XG5cdFx0Y29uc3QgcmVzdWx0ID0gbmV3IEFycmF5Q29uc3RydWN0b3IoIG5ldyBCdWZmZXJDb25zdHJ1Y3RvciggYnVmZmVyLmJ5dGVMZW5ndGggKSApO1xuXHRcdHJlc3VsdC5zZXQoIGFycmF5ICk7XG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9IGVsc2Uge1xuXG5cdFx0aWYgKCBhcnJheS5jb25zdHJ1Y3RvciA9PT0gQnVmZmVyQ29uc3RydWN0b3IgKSB7XG5cblx0XHRcdHJldHVybiBhcnJheTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IHJlc3VsdCA9IG5ldyBCdWZmZXJDb25zdHJ1Y3RvciggYXJyYXkuYnl0ZUxlbmd0aCApO1xuXHRcdG5ldyBVaW50OEFycmF5KCByZXN1bHQgKS5zZXQoIG5ldyBVaW50OEFycmF5KCBhcnJheSApICk7XG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cbn1cbiIsICJpbXBvcnQgeyBCdWZmZXJBdHRyaWJ1dGUgfSBmcm9tICd0aHJlZSc7XG5cbmV4cG9ydCBmdW5jdGlvbiBnZXRWZXJ0ZXhDb3VudCggZ2VvICkge1xuXG5cdHJldHVybiBnZW8uaW5kZXggPyBnZW8uaW5kZXguY291bnQgOiBnZW8uYXR0cmlidXRlcy5wb3NpdGlvbi5jb3VudDtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0VHJpQ291bnQoIGdlbyApIHtcblxuXHRyZXR1cm4gZ2V0VmVydGV4Q291bnQoIGdlbyApIC8gMztcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0SW5kZXhBcnJheSggdmVydGV4Q291bnQsIEJ1ZmZlckNvbnN0cnVjdG9yID0gQXJyYXlCdWZmZXIgKSB7XG5cblx0aWYgKCB2ZXJ0ZXhDb3VudCA+IDY1NTM1ICkge1xuXG5cdFx0cmV0dXJuIG5ldyBVaW50MzJBcnJheSggbmV3IEJ1ZmZlckNvbnN0cnVjdG9yKCA0ICogdmVydGV4Q291bnQgKSApO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRyZXR1cm4gbmV3IFVpbnQxNkFycmF5KCBuZXcgQnVmZmVyQ29uc3RydWN0b3IoIDIgKiB2ZXJ0ZXhDb3VudCApICk7XG5cblx0fVxuXG59XG5cbi8vIGVuc3VyZXMgdGhhdCBhbiBpbmRleCBpcyBwcmVzZW50IG9uIHRoZSBnZW9tZXRyeVxuZXhwb3J0IGZ1bmN0aW9uIGVuc3VyZUluZGV4KCBnZW8sIG9wdGlvbnMgKSB7XG5cblx0aWYgKCAhIGdlby5pbmRleCApIHtcblxuXHRcdGNvbnN0IHZlcnRleENvdW50ID0gZ2VvLmF0dHJpYnV0ZXMucG9zaXRpb24uY291bnQ7XG5cdFx0Y29uc3QgQnVmZmVyQ29uc3RydWN0b3IgPSBvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyID8gU2hhcmVkQXJyYXlCdWZmZXIgOiBBcnJheUJ1ZmZlcjtcblx0XHRjb25zdCBpbmRleCA9IGdldEluZGV4QXJyYXkoIHZlcnRleENvdW50LCBCdWZmZXJDb25zdHJ1Y3RvciApO1xuXHRcdGdlby5zZXRJbmRleCggbmV3IEJ1ZmZlckF0dHJpYnV0ZSggaW5kZXgsIDEgKSApO1xuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgdmVydGV4Q291bnQ7IGkgKysgKSB7XG5cblx0XHRcdGluZGV4WyBpIF0gPSBpO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG4vLyBDb21wdXRlcyB0aGUgc2V0IG9mIHsgb2Zmc2V0LCBjb3VudCB9IHJhbmdlcyB3aGljaCBuZWVkIGluZGVwZW5kZW50IEJWSCByb290cy4gRWFjaFxuLy8gcmVnaW9uIGluIHRoZSBnZW9tZXRyeSBpbmRleCB0aGF0IGJlbG9uZ3MgdG8gYSBkaWZmZXJlbnQgc2V0IG9mIG1hdGVyaWFsIGdyb3VwcyByZXF1aXJlc1xuLy8gYSBzZXBhcmF0ZSBCVkggcm9vdCwgc28gdGhhdCB0cmlhbmdsZXMgaW5kaWNlcyBiZWxvbmdpbmcgdG8gb25lIGdyb3VwIG5ldmVyIGdldCBzd2FwcGVkXG4vLyB3aXRoIHRyaWFuZ2xlIGluZGljZXMgYmVsb25ncyB0byBhbm90aGVyIGdyb3VwLiBGb3IgZXhhbXBsZSwgaWYgdGhlIGdyb3VwcyB3ZXJlIGxpa2UgdGhpczpcbi8vXG4vLyBbLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLV1cbi8vIHxfX19fX19fX19fX19fX19fX198XG4vLyAgIGcwID0gWzAsIDIwXSAgfF9fX19fX19fX19fX19fX19fX19fX198fF9fX19fX19fX19fX19fX19fX19fX3xcbi8vICAgICAgICAgICAgICAgICAgICAgIGcxID0gWzE2LCA0MF0gICAgICAgICAgIGcyID0gWzQxLCA2MF1cbi8vXG4vLyB3ZSB3b3VsZCBuZWVkIGZvdXIgQlZIIHJvb3RzOiBbMCwgMTVdLCBbMTYsIDIwXSwgWzIxLCA0MF0sIFs0MSwgNjBdLlxuZnVuY3Rpb24gZ2V0RnVsbFByaW1pdGl2ZVJhbmdlKCBnZW8sIHJhbmdlLCBzdHJpZGUgKSB7XG5cblx0Y29uc3QgcHJpbWl0aXZlQ291bnQgPSBnZXRWZXJ0ZXhDb3VudCggZ2VvICkgLyBzdHJpZGU7XG5cdGNvbnN0IGRyYXdSYW5nZSA9IHJhbmdlID8gcmFuZ2UgOiBnZW8uZHJhd1JhbmdlO1xuXHRjb25zdCBzdGFydCA9IGRyYXdSYW5nZS5zdGFydCAvIHN0cmlkZTtcblx0Y29uc3QgZW5kID0gKCBkcmF3UmFuZ2Uuc3RhcnQgKyBkcmF3UmFuZ2UuY291bnQgKSAvIHN0cmlkZTtcblxuXHRjb25zdCBvZmZzZXQgPSBNYXRoLm1heCggMCwgc3RhcnQgKTtcblx0Y29uc3QgY291bnQgPSBNYXRoLm1pbiggcHJpbWl0aXZlQ291bnQsIGVuZCApIC0gb2Zmc2V0O1xuXHRyZXR1cm4ge1xuXHRcdG9mZnNldDogTWF0aC5mbG9vciggb2Zmc2V0ICksXG5cdFx0Y291bnQ6IE1hdGguZmxvb3IoIGNvdW50ICksXG5cdH07XG5cbn1cblxuZnVuY3Rpb24gZ2V0UHJpbWl0aXZlR3JvdXBSYW5nZXMoIGdlbywgc3RyaWRlICkge1xuXG5cdHJldHVybiBnZW8uZ3JvdXBzLm1hcCggZ3JvdXAgPT4gKCB7XG5cdFx0b2Zmc2V0OiBncm91cC5zdGFydCAvIHN0cmlkZSxcblx0XHRjb3VudDogZ3JvdXAuY291bnQgLyBzdHJpZGUsXG5cdH0gKSk7XG5cbn1cblxuLy8gRnVuY3Rpb24gdGhhdCBleHRyYWN0cyBhIHNldCBvZiBtdXR1YWxseSBleGNsdXNpdmUgcmFuZ2VzIHJlcHJlc2VudGluZyB0aGUgcHJpbWl0aXZlcyBiZWluZ1xuLy8gZHJhd24gYXMgZGV0ZXJtaW5lZCBieSB0aGUgZ2VvbWV0cnkgZ3JvdXBzLCBkcmF3IHJhbmdlLCBhbmQgdXNlciBzcGVjaWZpZWQgcmFuZ2VcbmV4cG9ydCBmdW5jdGlvbiBnZXRSb290UHJpbWl0aXZlUmFuZ2VzKCBnZW8sIHJhbmdlLCBzdHJpZGUgKSB7XG5cblx0Y29uc3QgZHJhd1JhbmdlID0gZ2V0RnVsbFByaW1pdGl2ZVJhbmdlKCBnZW8sIHJhbmdlLCBzdHJpZGUgKTtcblx0Y29uc3QgcHJpbWl0aXZlUmFuZ2VzID0gZ2V0UHJpbWl0aXZlR3JvdXBSYW5nZXMoIGdlbywgc3RyaWRlICk7XG5cdGlmICggISBwcmltaXRpdmVSYW5nZXMubGVuZ3RoICkge1xuXG5cdFx0cmV0dXJuIFsgZHJhd1JhbmdlIF07XG5cblx0fVxuXG5cdGNvbnN0IHJhbmdlcyA9IFtdO1xuXHRjb25zdCBkcmF3UmFuZ2VTdGFydCA9IGRyYXdSYW5nZS5vZmZzZXQ7XG5cdGNvbnN0IGRyYXdSYW5nZUVuZCA9IGRyYXdSYW5nZS5vZmZzZXQgKyBkcmF3UmFuZ2UuY291bnQ7XG5cblx0Ly8gQ3JlYXRlIGV2ZW50cyBmb3IgZ3JvdXAgYm91bmRhcmllc1xuXHRjb25zdCBwcmltaXRpdmVDb3VudCA9IGdldFZlcnRleENvdW50KCBnZW8gKSAvIHN0cmlkZTtcblx0Y29uc3QgZXZlbnRzID0gW107XG5cdGZvciAoIGNvbnN0IGdyb3VwIG9mIHByaW1pdGl2ZVJhbmdlcyApIHtcblxuXHRcdC8vIEFjY291bnQgZm9yIGNhc2VzIHdoZXJlIGdyb3VwIHNpemUgaXMgc2V0IHRvIEluZmluaXR5XG5cdFx0Y29uc3QgeyBvZmZzZXQsIGNvdW50IH0gPSBncm91cDtcblx0XHRjb25zdCBncm91cFN0YXJ0ID0gb2Zmc2V0O1xuXHRcdGNvbnN0IGdyb3VwQ291bnQgPSBpc0Zpbml0ZSggY291bnQgKSA/IGNvdW50IDogKCBwcmltaXRpdmVDb3VudCAtIG9mZnNldCApO1xuXHRcdGNvbnN0IGdyb3VwRW5kID0gKCBvZmZzZXQgKyBncm91cENvdW50ICk7XG5cblx0XHQvLyBPbmx5IGFkZCBldmVudHMgaWYgdGhlIGdyb3VwIGludGVyc2VjdHMgd2l0aCB0aGUgZHJhdyByYW5nZVxuXHRcdGlmICggZ3JvdXBTdGFydCA8IGRyYXdSYW5nZUVuZCAmJiBncm91cEVuZCA+IGRyYXdSYW5nZVN0YXJ0ICkge1xuXG5cdFx0XHRldmVudHMucHVzaCggeyBwb3M6IE1hdGgubWF4KCBkcmF3UmFuZ2VTdGFydCwgZ3JvdXBTdGFydCApLCBpc1N0YXJ0OiB0cnVlIH0gKTtcblx0XHRcdGV2ZW50cy5wdXNoKCB7IHBvczogTWF0aC5taW4oIGRyYXdSYW5nZUVuZCwgZ3JvdXBFbmQgKSwgaXNTdGFydDogZmFsc2UgfSApO1xuXG5cdFx0fVxuXG5cdH1cblxuXHQvLyBTb3J0IGV2ZW50cyBieSBwb3NpdGlvbiwgd2l0aCAnZW5kJyBldmVudHMgYmVmb3JlICdzdGFydCcgZXZlbnRzIGF0IHRoZSBzYW1lIHBvc2l0aW9uXG5cdGV2ZW50cy5zb3J0KCAoIGEsIGIgKSA9PiB7XG5cblx0XHRpZiAoIGEucG9zICE9PSBiLnBvcyApIHtcblxuXHRcdFx0cmV0dXJuIGEucG9zIC0gYi5wb3M7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gYS50eXBlID09PSAnZW5kJyA/IC0gMSA6IDE7XG5cblx0XHR9XG5cblx0fSApO1xuXG5cdC8vIHN3ZWVwIHRocm91Z2ggZXZlbnRzIGFuZCBjcmVhdGUgcmFuZ2VzIHdoZXJlIGFjdGl2ZUdyb3VwcyA+IDBcblx0bGV0IGFjdGl2ZUdyb3VwcyA9IDA7XG5cdGxldCBsYXN0UG9zID0gbnVsbDtcblx0Zm9yICggY29uc3QgZXZlbnQgb2YgZXZlbnRzICkge1xuXG5cdFx0Y29uc3QgbmV3UG9zID0gZXZlbnQucG9zO1xuXHRcdGlmICggYWN0aXZlR3JvdXBzICE9PSAwICYmIG5ld1BvcyAhPT0gbGFzdFBvcyApIHtcblxuXHRcdFx0cmFuZ2VzLnB1c2goIHtcblx0XHRcdFx0b2Zmc2V0OiBsYXN0UG9zLFxuXHRcdFx0XHRjb3VudDogbmV3UG9zIC0gbGFzdFBvcyxcblx0XHRcdH0gKTtcblxuXHRcdH1cblxuXHRcdGFjdGl2ZUdyb3VwcyArPSBldmVudC5pc1N0YXJ0ID8gMSA6IC0gMTtcblx0XHRsYXN0UG9zID0gbmV3UG9zO1xuXG5cdH1cblxuXHRyZXR1cm4gcmFuZ2VzO1xuXG59XG4iLCAiLyoqIEBpbXBvcnQgeyBCdWZmZXJHZW9tZXRyeSwgU3BoZXJlLCBCb3gzLCBJbnRlcnNlY3Rpb24sIE1hdGVyaWFsLCBPYmplY3QzRCwgUmF5Y2FzdGVyIH0gZnJvbSAndGhyZWUnICovXG4vKiogQGltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGUgfSBmcm9tICcuLi9tYXRoL0V4dGVuZGVkVHJpYW5nbGUuanMnICovXG4vKiogQGltcG9ydCB7IEludGVyc2VjdHNCb3VuZHNDYWxsYmFjaywgSW50ZXJzZWN0c1JhbmdlQ2FsbGJhY2ssIEJvdW5kc1RyYXZlcnNlT3JkZXJDYWxsYmFjaywgSW50ZXJzZWN0c1Jhbmdlc0NhbGxiYWNrIH0gZnJvbSAnLi9CVkguanMnICovXG5pbXBvcnQgeyBCdWZmZXJBdHRyaWJ1dGUsIEZyb250U2lkZSwgUmF5LCBWZWN0b3IzLCBNYXRyaXg0IH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgU0tJUF9HRU5FUkFUSU9OLCBCWVRFU19QRVJfTk9ERSwgVUlOVDMyX1BFUl9OT0RFLCBGTE9BVDMyX0VQU0lMT04gfSBmcm9tICcuL0NvbnN0YW50cy5qcyc7XG5pbXBvcnQgeyBPcmllbnRlZEJveCB9IGZyb20gJy4uL21hdGgvT3JpZW50ZWRCb3guanMnO1xuaW1wb3J0IHsgRXh0ZW5kZWRUcmlhbmdsZVBvb2wgfSBmcm9tICcuLi91dGlscy9FeHRlbmRlZFRyaWFuZ2xlUG9vbC5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRUb1BvaW50IH0gZnJvbSAnLi9jYXN0L2Nsb3Nlc3RQb2ludFRvUG9pbnQuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiB9IGZyb20gJy4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcblxuaW1wb3J0IHsgaXRlcmF0ZU92ZXJUcmlhbmdsZXMgfSBmcm9tICcuL3V0aWxzL2l0ZXJhdGlvblV0aWxzLmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByZWZpdCB9IGZyb20gJy4vY2FzdC9yZWZpdC5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0IHsgcmF5Y2FzdCB9IGZyb20gJy4vY2FzdC9yYXljYXN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByYXljYXN0Rmlyc3QgfSBmcm9tICcuL2Nhc3QvcmF5Y2FzdEZpcnN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzR2VvbWV0cnkgfSBmcm9tICcuL2Nhc3QvaW50ZXJzZWN0c0dlb21ldHJ5LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5IH0gZnJvbSAnLi9jYXN0L2Nsb3Nlc3RQb2ludFRvR2VvbWV0cnkuZ2VuZXJhdGVkLmpzJztcblxuaW1wb3J0IHsgaXRlcmF0ZU92ZXJUcmlhbmdsZXNfaW5kaXJlY3QgfSBmcm9tICcuL3V0aWxzL2l0ZXJhdGlvblV0aWxzX2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByZWZpdF9pbmRpcmVjdCB9IGZyb20gJy4vY2FzdC9yZWZpdF9pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0IHsgcmF5Y2FzdF9pbmRpcmVjdCB9IGZyb20gJy4vY2FzdC9yYXljYXN0X2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByYXljYXN0Rmlyc3RfaW5kaXJlY3QgfSBmcm9tICcuL2Nhc3QvcmF5Y2FzdEZpcnN0X2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QgfSBmcm9tICcuL2Nhc3QvaW50ZXJzZWN0c0dlb21ldHJ5X2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5X2luZGlyZWN0IH0gZnJvbSAnLi9jYXN0L2Nsb3Nlc3RQb2ludFRvR2VvbWV0cnlfaW5kaXJlY3QuZ2VuZXJhdGVkLmpzJztcbmltcG9ydCB7IHNldFRyaWFuZ2xlIH0gZnJvbSAnLi4vdXRpbHMvVHJpYW5nbGVVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgY29udmVydFJheWNhc3RJbnRlcnNlY3QgfSBmcm9tICcuLi91dGlscy9HZW9tZXRyeVJheUludGVyc2VjdFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBHZW9tZXRyeUJWSCB9IGZyb20gJy4vR2VvbWV0cnlCVkguanMnO1xuXG5jb25zdCBfb2JiID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuY29uc3QgX3JheSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgUmF5KCk7XG5jb25zdCBfZGlyZWN0aW9uID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCBfaW52ZXJzZU1hdHJpeCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTWF0cml4NCgpO1xuY29uc3QgX3dvcmxkU2NhbGUgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IF9nZXR0ZXJzID0gWyAnZ2V0WCcsICdnZXRZJywgJ2dldFonIF07XG5cbi8qKlxuICogQGNhbGxiYWNrIEludGVyc2VjdHNUcmlhbmdsZUNhbGxiYWNrXG4gKiBAcGFyYW0ge0V4dGVuZGVkVHJpYW5nbGV9IHRyaWFuZ2xlIC0gVGhlIHRyaWFuZ2xlIHByaW1pdGl2ZSBpbiBsb2NhbCBzcGFjZS5cbiAqIEBwYXJhbSB7bnVtYmVyfSB0cmlhbmdsZUluZGV4IC0gVGhlIGluZGV4IG9mIHRoZSB0cmlhbmdsZSBpbiB0aGUgZ2VvbWV0cnkuXG4gKiBAcGFyYW0ge2Jvb2xlYW59IGNvbnRhaW5lZCAtIFdoZXRoZXIgdGhlIG5vZGUgYm91bmRzIGFyZSBmdWxseSBjb250YWluZWQgYnkgdGhlIHF1ZXJ5IHNoYXBlLlxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoIC0gVGhlIGRlcHRoIG9mIHRoZSBub2RlIGluIHRoZSB0cmVlLlxuICogQHJldHVybnMge2Jvb2xlYW59IFJldHVybiBgdHJ1ZWAgdG8gc3RvcCB0cmF2ZXJzYWwuXG4gKi9cblxuLyoqXG4gKiBAY2FsbGJhY2sgSW50ZXJzZWN0c1RyaWFuZ2xlc0NhbGxiYWNrXG4gKiBAcGFyYW0ge0V4dGVuZGVkVHJpYW5nbGV9IHRyaWFuZ2xlMSAtIFRyaWFuZ2xlIGZyb20gdGhpcyBCVkggaW4gbG9jYWwgc3BhY2UuXG4gKiBAcGFyYW0ge0V4dGVuZGVkVHJpYW5nbGV9IHRyaWFuZ2xlMiAtIFRyaWFuZ2xlIGZyb20gYG90aGVyQnZoYCwgdHJhbnNmb3JtZWQgaW50byBsb2NhbCBzcGFjZS5cbiAqIEBwYXJhbSB7bnVtYmVyfSB0cmlhbmdsZUluZGV4MSAtIFRyaWFuZ2xlIGluZGV4IGluIHRoZSBmaXJzdCBnZW9tZXRyeS5cbiAqIEBwYXJhbSB7bnVtYmVyfSB0cmlhbmdsZUluZGV4MiAtIFRyaWFuZ2xlIGluZGV4IGluIHRoZSBzZWNvbmQgZ2VvbWV0cnkuXG4gKiBAcGFyYW0ge251bWJlcn0gZGVwdGgxIC0gRGVwdGggb2YgdGhlIG5vZGUgaW4gdGhlIGZpcnN0IEJWSC5cbiAqIEBwYXJhbSB7bnVtYmVyfSBub2RlSW5kZXgxIC0gTm9kZSBpbmRleCBpbiB0aGUgZmlyc3QgQlZILlxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoMiAtIERlcHRoIG9mIHRoZSBub2RlIGluIHRoZSBzZWNvbmQgQlZILlxuICogQHBhcmFtIHtudW1iZXJ9IG5vZGVJbmRleDIgLSBOb2RlIGluZGV4IGluIHRoZSBzZWNvbmQgQlZILlxuICogQHJldHVybnMge2Jvb2xlYW59IFJldHVybiBgdHJ1ZWAgdG8gc3RvcCB0cmF2ZXJzYWwuXG4gKi9cblxuLyoqXG4gKiBQbGFpbi1vYmplY3QgcmVwcmVzZW50YXRpb24gb2YgYSBgTWVzaEJWSGAgcHJvZHVjZWQgYnkgYE1lc2hCVkguc2VyaWFsaXplYCBhbmRcbiAqIGNvbnN1bWVkIGJ5IGBNZXNoQlZILmRlc2VyaWFsaXplYC4gU3VpdGFibGUgZm9yIHRyYW5zZmVyIGFjcm9zcyBXZWJXb3JrZXIgYm91bmRhcmllc1xuICogb3Igc3RvcmFnZSwgd2l0aCBvcHRpb25hbCBidWZmZXIgc2hhcmluZyB2aWEgYFNoYXJlZEFycmF5QnVmZmVyYC5cbiAqXG4gKiBAdHlwZWRlZiB7T2JqZWN0fSBTZXJpYWxpemVkQlZIXG4gKiBAcHJvcGVydHkge0FycmF5PEFycmF5QnVmZmVyPn0gcm9vdHMgLSBCVkggcm9vdCBub2RlIGJ1ZmZlcnMuXG4gKiBAcHJvcGVydHkge0ludDMyQXJyYXl8VWludDMyQXJyYXl8VWludDE2QXJyYXl8bnVsbH0gaW5kZXggLSBTZXJpYWxpemVkIGdlb21ldHJ5IGluZGV4IGJ1ZmZlci5cbiAqIEBwcm9wZXJ0eSB7VWludDMyQXJyYXl8VWludDE2QXJyYXl8bnVsbH0gaW5kaXJlY3RCdWZmZXIgLSBJbmRpcmVjdCBwcmltaXRpdmUgaW5kZXggYnVmZmVyLCBvciBgbnVsbGBcbiAqICAgaWYgdGhlIEJWSCB3YXMgbm90IGJ1aWx0IGluIGluZGlyZWN0IG1vZGUuXG4gKi9cblxuLyoqXG4gKiBAdHlwZWRlZiB7T2JqZWN0fSBIaXRQb2ludEluZm9cbiAqIEBwcm9wZXJ0eSB7VmVjdG9yM30gcG9pbnQgLSBUaGUgY2xvc2VzdCBwb2ludCBvbiB0aGUgbWVzaCBzdXJmYWNlLlxuICogQHByb3BlcnR5IHtudW1iZXJ9IGRpc3RhbmNlIC0gRGlzdGFuY2UgZnJvbSB0aGUgcXVlcnkgcG9pbnQgdG8gdGhlIGNsb3Nlc3QgcG9pbnQuXG4gKiBAcHJvcGVydHkge251bWJlcn0gZmFjZUluZGV4IC0gSW5kZXggb2YgdGhlIHRyaWFuZ2xlIGNvbnRhaW5pbmcgdGhlIGNsb3Nlc3QgcG9pbnQuIENhbiBiZVxuICogICBwYXNzZWQgdG8gYGdldFRyaWFuZ2xlSGl0UG9pbnRJbmZvYCB0byByZXRyaWV2ZSBVViwgbm9ybWFsLCBhbmQgbWF0ZXJpYWwgaW5kZXguXG4gKi9cblxuLyoqXG4gKiBUaGUgTWVzaEJWSCBnZW5lcmF0aW9uIHByb2Nlc3MgbW9kaWZpZXMgdGhlIGdlb21ldHJ5J3MgaW5kZXggYnVmZmVyQXR0cmlidXRlIGluIHBsYWNlIHRvIHNhdmVcbiAqIG1lbW9yeS4gVGhlIEJWSCBjb25zdHJ1Y3Rpb24gd2lsbCB1c2UgdGhlIGdlb21ldHJ5J3MgYm91bmRpbmdCb3ggaWYgaXQgZXhpc3RzIG9yIHNldCBpdCBpZiBpdFxuICogZG9lcyBub3QuIFRoZSBCVkggd2lsbCBubyBsb25nZXIgd29yayBjb3JyZWN0bHkgaWYgdGhlIGluZGV4IGJ1ZmZlciBpcyBtb2RpZmllZC5cbiAqXG4gKiBPbmx5IHRyaWFuZ2xlcyB3aXRoaW4gdGhlIGdlb21ldHJ5J3MgZHJhdyByYW5nZSAob3IgcHJvdmlkZWQgYHJhbmdlYCBvcHRpb24pIGFyZSBpbmNsdWRlZCBpbiB0aGVcbiAqIEJWSC4gV2hlbiBhIGdlb21ldHJ5IGhhcyBtdWx0aXBsZSBncm91cHMsIG9ubHkgdHJpYW5nbGVzIHdpdGhpbiB0aGUgZGVmaW5lZCBncm91cCByYW5nZXMgYXJlXG4gKiBpbmNsdWRlZC4gVHJpYW5nbGVzIGluIGdhcHMgYmV0d2VlbiBncm91cHMgYXJlIGV4Y2x1ZGVkLlxuICpcbiAqIE5vdGUgdGhhdCBhbGwgcXVlcnkgZnVuY3Rpb25zIGV4cGVjdCBhcmd1bWVudHMgaW4gbG9jYWwgc3BhY2Ugb2YgdGhlIEJWSCBhbmQgcmV0dXJuIHJlc3VsdHMgaW5cbiAqIGxvY2FsIHNwYWNlLCBhcyB3ZWxsLiBJZiB3b3JsZCBzcGFjZSByZXN1bHRzIGFyZSBuZWVkZWQgdGhleSBtdXN0IGJlIHRyYW5zZm9ybWVkIGludG8gd29ybGQgc3BhY2VcbiAqIHVzaW5nIGBvYmplY3QubWF0cml4V29ybGRgLlxuICpcbiAqIEBwYXJhbSB7QnVmZmVyR2VvbWV0cnl9IGdlb21ldHJ5XG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdIC0gU2FtZSBvcHRpb25zIGFzIHtAbGluayBHZW9tZXRyeUJWSH0uXG4gKiBAZXh0ZW5kcyBHZW9tZXRyeUJWSFxuICovXG5leHBvcnQgY2xhc3MgTWVzaEJWSCBleHRlbmRzIEdlb21ldHJ5QlZIIHtcblxuXHQvKipcblx0ICogR2VuZXJhdGVzIGEgcmVwcmVzZW50YXRpb24gb2YgdGhlIGNvbXBsZXRlIGJvdW5kcyB0cmVlIGFuZCB0aGUgZ2VvbWV0cnkgaW5kZXggYnVmZmVyIHdoaWNoXG5cdCAqIGNhbiBiZSB1c2VkIHRvIHJlY3JlYXRlIGEgYm91bmRzIHRyZWUgdXNpbmcgdGhlIGBkZXNlcmlhbGl6ZWAgZnVuY3Rpb24uIFRoZSBgc2VyaWFsaXplYCBhbmRcblx0ICogYGRlc2VyaWFsaXplYCBmdW5jdGlvbnMgY2FuIGJlIHVzZWQgdG8gZ2VuZXJhdGUgYSBNZXNoQlZIIGFzeW5jaHJvbm91c2x5IGluIGEgYmFja2dyb3VuZCB3ZWJcblx0ICogd29ya2VyIHRvIHByZXZlbnQgdGhlIG1haW4gdGhyZWFkIGZyb20gc3R1dHRlcmluZy4gVGhlIEJWSCByb290cyBidWZmZXIgc3RvcmVkIGluIHRoZVxuXHQgKiBzZXJpYWxpemVkIHJlcHJlc2VudGF0aW9uIGFyZSB0aGUgc2FtZSBhcyB0aGUgb25lcyB1c2VkIGJ5IHRoZSBvcmlnaW5hbCBCVkggc28gdGhleSBzaG91bGRcblx0ICogbm90IGJlIG1vZGlmaWVkLiBJZiBgU2hhcmVkQXJyYXlCdWZmZXJzYCBhcmUgdXNlZCB0aGVuIHRoZSBzYW1lIEJWSCBtZW1vcnkgY2FuIGJlIHVzZWQgZm9yXG5cdCAqIG11bHRpcGxlIEJWSCBpbiBtdWx0aXBsZSBXZWJXb3JrZXJzLlxuXHQgKlxuXHQgKiBAc3RhdGljXG5cdCAqIEBwYXJhbSB7TWVzaEJWSH0gYnZoIC0gVGhlIEJWSCB0byBzZXJpYWxpemUuXG5cdCAqIEBwYXJhbSB7T2JqZWN0fSBbb3B0aW9uc11cblx0ICogQHBhcmFtIHtib29sZWFufSBbb3B0aW9ucy5jbG9uZUJ1ZmZlcnM9dHJ1ZV0gLSBJZiBgdHJ1ZWAsIHRoZSBpbmRleCBhbmQgQlZIIHJvb3QgYnVmZmVyc1xuXHQgKiAgIGFyZSBjbG9uZWQgc28gdGhlIHNlcmlhbGl6ZWQgZGF0YSBpcyBpbmRlcGVuZGVudCBvZiB0aGUgbGl2ZSBCVkguXG5cdCAqIEByZXR1cm5zIHtTZXJpYWxpemVkQlZIfVxuXHQgKi9cblx0c3RhdGljIHNlcmlhbGl6ZSggYnZoLCBvcHRpb25zID0ge30gKSB7XG5cblx0XHRvcHRpb25zID0ge1xuXHRcdFx0Y2xvbmVCdWZmZXJzOiB0cnVlLFxuXHRcdFx0Li4ub3B0aW9ucyxcblx0XHR9O1xuXG5cdFx0Y29uc3QgZ2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdFx0Y29uc3Qgcm9vdERhdGEgPSBidmguX3Jvb3RzO1xuXHRcdGNvbnN0IGluZGlyZWN0QnVmZmVyID0gYnZoLl9pbmRpcmVjdEJ1ZmZlcjtcblx0XHRjb25zdCBpbmRleEF0dHJpYnV0ZSA9IGdlb21ldHJ5LmdldEluZGV4KCk7XG5cdFx0Y29uc3QgcmVzdWx0ID0ge1xuXHRcdFx0dmVyc2lvbjogMSxcblx0XHRcdHJvb3RzOiBudWxsLFxuXHRcdFx0aW5kZXg6IG51bGwsXG5cdFx0XHRpbmRpcmVjdEJ1ZmZlcjogbnVsbCxcblx0XHR9O1xuXHRcdGlmICggb3B0aW9ucy5jbG9uZUJ1ZmZlcnMgKSB7XG5cblx0XHRcdHJlc3VsdC5yb290cyA9IHJvb3REYXRhLm1hcCggcm9vdCA9PiByb290LnNsaWNlKCkgKTtcblx0XHRcdHJlc3VsdC5pbmRleCA9IGluZGV4QXR0cmlidXRlID8gaW5kZXhBdHRyaWJ1dGUuYXJyYXkuc2xpY2UoKSA6IG51bGw7XG5cdFx0XHRyZXN1bHQuaW5kaXJlY3RCdWZmZXIgPSBpbmRpcmVjdEJ1ZmZlciA/IGluZGlyZWN0QnVmZmVyLnNsaWNlKCkgOiBudWxsO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cmVzdWx0LnJvb3RzID0gcm9vdERhdGE7XG5cdFx0XHRyZXN1bHQuaW5kZXggPSBpbmRleEF0dHJpYnV0ZSA/IGluZGV4QXR0cmlidXRlLmFycmF5IDogbnVsbDtcblx0XHRcdHJlc3VsdC5pbmRpcmVjdEJ1ZmZlciA9IGluZGlyZWN0QnVmZmVyO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJldHVybnMgYSBuZXcgTWVzaEJWSCBpbnN0YW5jZSBmcm9tIHRoZSBzZXJpYWxpemVkIGRhdGEuIGBnZW9tZXRyeWAgaXMgdGhlIGdlb21ldHJ5IHVzZWRcblx0ICogdG8gZ2VuZXJhdGUgdGhlIG9yaWdpbmFsIEJWSCBgZGF0YWAgd2FzIGRlcml2ZWQgZnJvbS4gVGhlIHJvb3QgYnVmZmVycyBzdG9yZWQgaW4gYGRhdGFgXG5cdCAqIGFyZSBzZXQgZGlyZWN0bHkgb24gdGhlIG5ldyBCVkggc28gdGhlIG1lbW9yeSBpcyBzaGFyZWQuXG5cdCAqXG5cdCAqIEBzdGF0aWNcblx0ICogQHBhcmFtIHtTZXJpYWxpemVkQlZIfSBkYXRhIC0gU2VyaWFsaXplZCBCVkggZGF0YS5cblx0ICogQHBhcmFtIHtCdWZmZXJHZW9tZXRyeX0gZ2VvbWV0cnkgLSBUaGUgZ2VvbWV0cnkgdGhlIEJWSCB3YXMgb3JpZ2luYWxseSBidWlsdCBmcm9tLlxuXHQgKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG5cdCAqIEBwYXJhbSB7Ym9vbGVhbn0gW29wdGlvbnMuc2V0SW5kZXg9dHJ1ZV0gLSBJZiBgdHJ1ZWAsIHNldHMgYGdlb21ldHJ5LmluZGV4YCBmcm9tIHRoZVxuXHQgKiAgIHNlcmlhbGl6ZWQgaW5kZXggYnVmZmVyIChjcmVhdGluZyBvbmUgaWYgbm9uZSBleGlzdHMpLlxuXHQgKiBAcmV0dXJucyB7TWVzaEJWSH1cblx0ICovXG5cdHN0YXRpYyBkZXNlcmlhbGl6ZSggZGF0YSwgZ2VvbWV0cnksIG9wdGlvbnMgPSB7fSApIHtcblxuXHRcdG9wdGlvbnMgPSB7XG5cdFx0XHRzZXRJbmRleDogdHJ1ZSxcblx0XHRcdGluZGlyZWN0OiBCb29sZWFuKCBkYXRhLmluZGlyZWN0QnVmZmVyICksXG5cdFx0XHQuLi5vcHRpb25zLFxuXHRcdH07XG5cblx0XHRjb25zdCB7IGluZGV4LCByb290cywgaW5kaXJlY3RCdWZmZXIgfSA9IGRhdGE7XG5cblx0XHQvLyBoYW5kbGUgYmFja3dhcmRzIGNvbXBhdGliaWxpdHkgYnkgZml4aW5nIHVwIHRoZSBidWZmZXIgcm9vdHNcblx0XHQvLyBzZWUgaXNzdWUgZ2tqb2huc29uL3RocmVlLW1lc2gtYnZoIzc1OVxuXHRcdGlmICggISBkYXRhLnZlcnNpb24gKSB7XG5cblx0XHRcdGNvbnNvbGUud2Fybihcblx0XHRcdFx0J01lc2hCVkguZGVzZXJpYWxpemU6IFNlcmlhbGl6YXRpb24gZm9ybWF0IGhhcyBiZWVuIGNoYW5nZWQgYW5kIHdpbGwgYmUgZml4ZWQgdXAuICcgK1xuXHRcdFx0XHQnSXQgaXMgcmVjb21tZW5kZWQgdG8gcmVnZW5lcmF0ZSBhbnkgc3RvcmVkIHNlcmlhbGl6ZWQgZGF0YS4nXG5cdFx0XHQpO1xuXHRcdFx0Zml4dXBWZXJzaW9uMCggcm9vdHMgKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGJ2aCA9IG5ldyBNZXNoQlZIKCBnZW9tZXRyeSwgeyAuLi5vcHRpb25zLCBbIFNLSVBfR0VORVJBVElPTiBdOiB0cnVlIH0gKTtcblx0XHRidmguX3Jvb3RzID0gcm9vdHM7XG5cdFx0YnZoLl9pbmRpcmVjdEJ1ZmZlciA9IGluZGlyZWN0QnVmZmVyIHx8IG51bGw7XG5cblx0XHRpZiAoIG9wdGlvbnMuc2V0SW5kZXggKSB7XG5cblx0XHRcdGNvbnN0IGluZGV4QXR0cmlidXRlID0gZ2VvbWV0cnkuZ2V0SW5kZXgoKTtcblx0XHRcdGlmICggaW5kZXhBdHRyaWJ1dGUgPT09IG51bGwgKSB7XG5cblx0XHRcdFx0Y29uc3QgbmV3SW5kZXggPSBuZXcgQnVmZmVyQXR0cmlidXRlKCBkYXRhLmluZGV4LCAxLCBmYWxzZSApO1xuXHRcdFx0XHRnZW9tZXRyeS5zZXRJbmRleCggbmV3SW5kZXggKTtcblxuXHRcdFx0fSBlbHNlIGlmICggaW5kZXhBdHRyaWJ1dGUuYXJyYXkgIT09IGluZGV4ICkge1xuXG5cdFx0XHRcdGluZGV4QXR0cmlidXRlLmFycmF5LnNldCggaW5kZXggKTtcblx0XHRcdFx0aW5kZXhBdHRyaWJ1dGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gYnZoO1xuXG5cdFx0Ly8gY29udmVydCB2ZXJzaW9uIDAgc2VyaWFsaXplZCBkYXRhICh1aW50MzIgaW5kaWNlcykgdG8gdmVyc2lvbiAxIChub2RlIGluZGljZXMpXG5cdFx0ZnVuY3Rpb24gZml4dXBWZXJzaW9uMCggcm9vdHMgKSB7XG5cblx0XHRcdGZvciAoIGxldCByb290SW5kZXggPSAwOyByb290SW5kZXggPCByb290cy5sZW5ndGg7IHJvb3RJbmRleCArKyApIHtcblxuXHRcdFx0XHRjb25zdCByb290ID0gcm9vdHNbIHJvb3RJbmRleCBdO1xuXHRcdFx0XHRjb25zdCB1aW50MzJBcnJheSA9IG5ldyBVaW50MzJBcnJheSggcm9vdCApO1xuXHRcdFx0XHRjb25zdCB1aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggcm9vdCApO1xuXG5cdFx0XHRcdC8vIGl0ZXJhdGUgb3ZlciBub2RlcyBhbmQgY29udmVydCByaWdodCBjaGlsZCBvZmZzZXRzXG5cdFx0XHRcdGZvciAoIGxldCBub2RlID0gMCwgbCA9IHJvb3QuYnl0ZUxlbmd0aCAvIEJZVEVTX1BFUl9OT0RFOyBub2RlIDwgbDsgbm9kZSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG5vZGUzMkluZGV4ID0gVUlOVDMyX1BFUl9OT0RFICogbm9kZTtcblx0XHRcdFx0XHRjb25zdCBub2RlMTZJbmRleCA9IDIgKiBub2RlMzJJbmRleDtcblx0XHRcdFx0XHRpZiAoICEgSVNfTEVBRiggbm9kZTE2SW5kZXgsIHVpbnQxNkFycmF5ICkgKSB7XG5cblx0XHRcdFx0XHRcdC8vIGNvbnZlcnQgYWJzb2x1dGUgcmlnaHQgY2hpbGQgb2Zmc2V0IHRvIHJlbGF0aXZlIG9mZnNldFxuXHRcdFx0XHRcdFx0dWludDMyQXJyYXlbIG5vZGUzMkluZGV4ICsgNiBdID0gdWludDMyQXJyYXlbIG5vZGUzMkluZGV4ICsgNiBdIC8gVUlOVDMyX1BFUl9OT0RFIC0gbm9kZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9XG5cblx0Z2V0IHByaW1pdGl2ZVN0cmlkZSgpIHtcblxuXHRcdHJldHVybiAzO1xuXG5cdH1cblxuXHQvKipcblx0ICogSGVscGVyIGZ1bmN0aW9uIGZvciB1c2Ugd2hlbiBgaW5kaXJlY3RgIGlzIHNldCB0byB0cnVlLiBUaGlzIGZ1bmN0aW9uIHRha2VzIGEgdHJpYW5nbGVcblx0ICogaW5kZXggaW4gdGhlIEJWSCBsYXlvdXQgYW5kIHJldHVybnMgdGhlIGFzc29jaWF0ZWQgdHJpYW5nbGUgaW5kZXggaW4gdGhlIGdlb21ldHJ5IGluZGV4XG5cdCAqIGJ1ZmZlciBvciBwb3NpdGlvbiBhdHRyaWJ1dGUuXG5cdCAqIEB0eXBlIHtmdW5jdGlvbihudW1iZXIpOiBudW1iZXJ9XG5cdCAqIEByZWFkb25seVxuXHQgKi9cblx0Z2V0IHJlc29sdmVUcmlhbmdsZUluZGV4KCkge1xuXG5cdFx0cmV0dXJuIHRoaXMucmVzb2x2ZVByaW1pdGl2ZUluZGV4O1xuXG5cdH1cblxuXHRjb25zdHJ1Y3RvciggZ2VvbWV0cnksIG9wdGlvbnMgPSB7fSApIHtcblxuXHRcdGlmICggb3B0aW9ucy5tYXhMZWFmVHJpcyApIHtcblxuXHRcdFx0Y29uc29sZS53YXJuKCAnTWVzaEJWSDogXCJtYXhMZWFmVHJpc1wiIG9wdGlvbiBoYXMgYmVlbiBkZXByZWNhdGVkLiBVc2UgXCJ0YXJnZXRMZWFmU2l6ZVwiLCBpbnN0ZWFkLicgKTtcblx0XHRcdG9wdGlvbnMgPSB7XG5cdFx0XHRcdC4uLm9wdGlvbnMsXG5cdFx0XHRcdHRhcmdldExlYWZTaXplOiBvcHRpb25zLm1heExlYWZUcmlzLFxuXHRcdFx0fTtcblxuXHRcdH1cblxuXHRcdHN1cGVyKCBnZW9tZXRyeSwgb3B0aW9ucyApO1xuXG5cdH1cblxuXHQvKipcblx0ICogQWRqdXN0cyBhbGwgdHJpYW5nbGUgb2Zmc2V0cyBzdG9yZWQgaW4gdGhlIEJWSCBieSB0aGUgZ2l2ZW4gb2Zmc2V0LiBUaGlzIGlzIHVzZWZ1bCB3aGVuIHRoZVxuXHQgKiB0cmlhbmdsZSBkYXRhIGhhcyBiZWVuIGNvbXBhY3RlZCBvciBzaGlmdGVkIGluIHRoZSBnZW9tZXRyeSBidWZmZXJzIChlLmcuIGluIGBCYXRjaGVkTWVzaGBcblx0ICogd2hlbiBnZW9tZXRyaWVzIGFyZSBjb21wYWN0ZWQgdXNpbmcgdGhlICdvcHRpbWl6ZScgZnVuY3Rpb24gb3IgY29uc3RydWN0aW5nIGEgJ21lcmdlZCcgQlZIKS5cblx0ICogVGhpcyBmdW5jdGlvbiBvbmx5IGFkanVzdHMgdGhlIEJWSCB0byBwb2ludCB0byBkaWZmZXJlbnQgdHJpYW5nbGVzIGluIHRoZSBnZW9tZXRyeS4gVGhlXG5cdCAqIGdlb21ldHJ5J3MgaW5kZXggYnVmZmVyIGFuZC9vciBwb3NpdGlvbiBhdHRyaWJ1dGVzIG11c3QgYmUgdXBkYXRlZCBzZXBhcmF0ZWx5IHRvIG1hdGNoLlxuXHQgKlxuXHQgKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0XG5cdCAqIEByZXR1cm5zIHt2b2lkfVxuXHQgKi9cblx0Ly8gaW1wbGVtZW50IGFic3RyYWN0IG1ldGhvZHMgZnJvbSBCVkggYmFzZSBjbGFzc1xuXHRzaGlmdFRyaWFuZ2xlT2Zmc2V0cyggb2Zmc2V0ICkge1xuXG5cdFx0cmV0dXJuIHN1cGVyLnNoaWZ0UHJpbWl0aXZlT2Zmc2V0cyggb2Zmc2V0ICk7XG5cblx0fVxuXG5cdC8vIHdyaXRlIHByaW1pdGl2ZSBib3VuZHMgdG8gdGhlIGJ1ZmZlciAtIHVzZWQgb25seSBmb3IgdmFsaWRhdGVCb3VuZHMgYXQgdGhlIG1vbWVudFxuXHR3cml0ZVByaW1pdGl2ZUJvdW5kcyggaSwgdGFyZ2V0QnVmZmVyLCBiYXNlSW5kZXggKSB7XG5cblx0XHRjb25zdCBnZW9tZXRyeSA9IHRoaXMuZ2VvbWV0cnk7XG5cdFx0Y29uc3QgaW5kaXJlY3RCdWZmZXIgPSB0aGlzLl9pbmRpcmVjdEJ1ZmZlcjtcblx0XHRjb25zdCBwb3NBdHRyID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0XHRjb25zdCBpbmRleCA9IGdlb21ldHJ5LmluZGV4ID8gZ2VvbWV0cnkuaW5kZXguYXJyYXkgOiBudWxsO1xuXG5cdFx0Y29uc3QgdHJpID0gaW5kaXJlY3RCdWZmZXIgPyBpbmRpcmVjdEJ1ZmZlclsgaSBdIDogaTtcblx0XHRjb25zdCB0cmkzID0gdHJpICogMztcblxuXHRcdGxldCBhaSA9IHRyaTMgKyAwO1xuXHRcdGxldCBiaSA9IHRyaTMgKyAxO1xuXHRcdGxldCBjaSA9IHRyaTMgKyAyO1xuXG5cdFx0aWYgKCBpbmRleCApIHtcblxuXHRcdFx0YWkgPSBpbmRleFsgYWkgXTtcblx0XHRcdGJpID0gaW5kZXhbIGJpIF07XG5cdFx0XHRjaSA9IGluZGV4WyBjaSBdO1xuXG5cdFx0fVxuXG5cdFx0Zm9yICggbGV0IGVsID0gMDsgZWwgPCAzOyBlbCArKyApIHtcblxuXHRcdFx0Y29uc3QgYSA9IHBvc0F0dHJbIF9nZXR0ZXJzWyBlbCBdIF0oIGFpICk7XG5cdFx0XHRjb25zdCBiID0gcG9zQXR0clsgX2dldHRlcnNbIGVsIF0gXSggYmkgKTtcblx0XHRcdGNvbnN0IGMgPSBwb3NBdHRyWyBfZ2V0dGVyc1sgZWwgXSBdKCBjaSApO1xuXG5cdFx0XHRsZXQgbWluID0gYTtcblx0XHRcdGlmICggYiA8IG1pbiApIG1pbiA9IGI7XG5cdFx0XHRpZiAoIGMgPCBtaW4gKSBtaW4gPSBjO1xuXG5cdFx0XHRsZXQgbWF4ID0gYTtcblx0XHRcdGlmICggYiA+IG1heCApIG1heCA9IGI7XG5cdFx0XHRpZiAoIGMgPiBtYXggKSBtYXggPSBjO1xuXG5cdFx0XHQvLyBXcml0ZSBpbiBtaW4vbWF4IGZvcm1hdCBbbWlueCwgbWlueSwgbWlueiwgbWF4eCwgbWF4eSwgbWF4el1cblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgZWwgXSA9IG1pbjtcblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgZWwgKyAzIF0gPSBtYXg7XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gdGFyZ2V0QnVmZmVyO1xuXG5cdH1cblxuXHQvLyBwcmVjb21wdXRlcyB0aGUgYm91bmRpbmcgYm94IGZvciBlYWNoIHRyaWFuZ2xlOyByZXF1aXJlZCBmb3IgcXVpY2tseSBjYWxjdWxhdGluZyB0cmVlIHNwbGl0cy5cblx0Ly8gcmVzdWx0IGlzIGFuIGFycmF5IG9mIHNpemUgY291bnQgKiA2IHdoZXJlIHRyaWFuZ2xlIGkgbWFwcyB0byBhXG5cdC8vIFt4X2NlbnRlciwgeF9kZWx0YSwgeV9jZW50ZXIsIHlfZGVsdGEsIHpfY2VudGVyLCB6X2RlbHRhXSB0dXBsZSBzdGFydGluZyBhdCBpbmRleCAoaSAtIG9mZnNldCkgKiA2LFxuXHQvLyByZXByZXNlbnRpbmcgdGhlIGNlbnRlciBhbmQgaGFsZi1leHRlbnQgaW4gZWFjaCBkaW1lbnNpb24gb2YgdHJpYW5nbGUgaVxuXHRjb21wdXRlUHJpbWl0aXZlQm91bmRzKCBvZmZzZXQsIGNvdW50LCB0YXJnZXRCdWZmZXIgKSB7XG5cblx0XHRjb25zdCBnZW9tZXRyeSA9IHRoaXMuZ2VvbWV0cnk7XG5cdFx0Y29uc3QgaW5kaXJlY3RCdWZmZXIgPSB0aGlzLl9pbmRpcmVjdEJ1ZmZlcjtcblx0XHRjb25zdCBwb3NBdHRyID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0XHRjb25zdCBpbmRleCA9IGdlb21ldHJ5LmluZGV4ID8gZ2VvbWV0cnkuaW5kZXguYXJyYXkgOiBudWxsO1xuXHRcdGNvbnN0IG5vcm1hbGl6ZWQgPSBwb3NBdHRyLm5vcm1hbGl6ZWQ7XG5cblx0XHRpZiAoIG9mZnNldCA8IDAgfHwgY291bnQgKyBvZmZzZXQgLSB0YXJnZXRCdWZmZXIub2Zmc2V0ID4gdGFyZ2V0QnVmZmVyLmxlbmd0aCAvIDYgKSB7XG5cblx0XHRcdHRocm93IG5ldyBFcnJvciggJ01lc2hCVkg6IGNvbXB1dGUgdHJpYW5nbGUgYm91bmRzIHJhbmdlIGlzIGludmFsaWQuJyApO1xuXG5cdFx0fVxuXG5cdFx0Ly8gdXNlZCBmb3Igbm9uLW5vcm1hbGl6ZWQgcG9zaXRpb25zXG5cdFx0Y29uc3QgcG9zQXJyID0gcG9zQXR0ci5hcnJheTtcblxuXHRcdC8vIHN1cHBvcnQgZm9yIGFuIGludGVybGVhdmVkIHBvc2l0aW9uIGJ1ZmZlclxuXHRcdGNvbnN0IGJ1ZmZlck9mZnNldCA9IHBvc0F0dHIub2Zmc2V0IHx8IDA7XG5cdFx0bGV0IHN0cmlkZSA9IDM7XG5cdFx0aWYgKCBwb3NBdHRyLmlzSW50ZXJsZWF2ZWRCdWZmZXJBdHRyaWJ1dGUgKSB7XG5cblx0XHRcdHN0cmlkZSA9IHBvc0F0dHIuZGF0YS5zdHJpZGU7XG5cblx0XHR9XG5cblx0XHQvLyB1c2VkIGZvciBub3JtYWxpemVkIHBvc2l0aW9uc1xuXHRcdGNvbnN0IGdldHRlcnMgPSBbICdnZXRYJywgJ2dldFknLCAnZ2V0WicgXTtcblx0XHRjb25zdCB3cml0ZU9mZnNldCA9IHRhcmdldEJ1ZmZlci5vZmZzZXQ7XG5cblx0XHQvLyBpdGVyYXRlIG92ZXIgdGhlIHRyaWFuZ2xlIHJhbmdlXG5cdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IHRyaSA9IGluZGlyZWN0QnVmZmVyID8gaW5kaXJlY3RCdWZmZXJbIGkgXSA6IGk7XG5cdFx0XHRjb25zdCB0cmkzID0gdHJpICogMztcblx0XHRcdGNvbnN0IGJvdW5kc0luZGV4T2Zmc2V0ID0gKCBpIC0gd3JpdGVPZmZzZXQgKSAqIDY7XG5cblx0XHRcdGxldCBhaSA9IHRyaTMgKyAwO1xuXHRcdFx0bGV0IGJpID0gdHJpMyArIDE7XG5cdFx0XHRsZXQgY2kgPSB0cmkzICsgMjtcblxuXHRcdFx0aWYgKCBpbmRleCApIHtcblxuXHRcdFx0XHRhaSA9IGluZGV4WyBhaSBdO1xuXHRcdFx0XHRiaSA9IGluZGV4WyBiaSBdO1xuXHRcdFx0XHRjaSA9IGluZGV4WyBjaSBdO1xuXG5cdFx0XHR9XG5cblx0XHRcdC8vIHdlIGFkZCB0aGUgc3RyaWRlIGFuZCBvZmZzZXQgaGVyZSBzaW5jZSB3ZSBhY2Nlc3MgdGhlIGFycmF5IGRpcmVjdGx5XG5cdFx0XHQvLyBiZWxvdyBmb3IgdGhlIHNha2Ugb2YgcGVyZm9ybWFuY2Vcblx0XHRcdGlmICggISBub3JtYWxpemVkICkge1xuXG5cdFx0XHRcdGFpID0gYWkgKiBzdHJpZGUgKyBidWZmZXJPZmZzZXQ7XG5cdFx0XHRcdGJpID0gYmkgKiBzdHJpZGUgKyBidWZmZXJPZmZzZXQ7XG5cdFx0XHRcdGNpID0gY2kgKiBzdHJpZGUgKyBidWZmZXJPZmZzZXQ7XG5cblx0XHRcdH1cblxuXHRcdFx0Zm9yICggbGV0IGVsID0gMDsgZWwgPCAzOyBlbCArKyApIHtcblxuXHRcdFx0XHRsZXQgYSwgYiwgYztcblxuXHRcdFx0XHRpZiAoIG5vcm1hbGl6ZWQgKSB7XG5cblx0XHRcdFx0XHRhID0gcG9zQXR0clsgZ2V0dGVyc1sgZWwgXSBdKCBhaSApO1xuXHRcdFx0XHRcdGIgPSBwb3NBdHRyWyBnZXR0ZXJzWyBlbCBdIF0oIGJpICk7XG5cdFx0XHRcdFx0YyA9IHBvc0F0dHJbIGdldHRlcnNbIGVsIF0gXSggY2kgKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0YSA9IHBvc0FyclsgYWkgKyBlbCBdO1xuXHRcdFx0XHRcdGIgPSBwb3NBcnJbIGJpICsgZWwgXTtcblx0XHRcdFx0XHRjID0gcG9zQXJyWyBjaSArIGVsIF07XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdGxldCBtaW4gPSBhO1xuXHRcdFx0XHRpZiAoIGIgPCBtaW4gKSBtaW4gPSBiO1xuXHRcdFx0XHRpZiAoIGMgPCBtaW4gKSBtaW4gPSBjO1xuXG5cdFx0XHRcdGxldCBtYXggPSBhO1xuXHRcdFx0XHRpZiAoIGIgPiBtYXggKSBtYXggPSBiO1xuXHRcdFx0XHRpZiAoIGMgPiBtYXggKSBtYXggPSBjO1xuXG5cdFx0XHRcdC8vIEluY3JlYXNlIHRoZSBib3VuZHMgc2l6ZSBieSBmbG9hdDMyIGVwc2lsb24gdG8gYXZvaWQgcHJlY2lzaW9uIGVycm9ycyB3aGVuXG5cdFx0XHRcdC8vIGNvbnZlcnRpbmcgdG8gMzIgYml0IGZsb2F0LiBTY2FsZSB0aGUgZXBzaWxvbiBieSB0aGUgc2l6ZSBvZiB0aGUgbnVtYmVycyBiZWluZ1xuXHRcdFx0XHQvLyB3b3JrZWQgd2l0aC5cblx0XHRcdFx0Y29uc3QgaGFsZkV4dGVudHMgPSAoIG1heCAtIG1pbiApIC8gMjtcblx0XHRcdFx0Y29uc3QgZWwyID0gZWwgKiAyO1xuXHRcdFx0XHR0YXJnZXRCdWZmZXJbIGJvdW5kc0luZGV4T2Zmc2V0ICsgZWwyICsgMCBdID0gbWluICsgaGFsZkV4dGVudHM7XG5cdFx0XHRcdHRhcmdldEJ1ZmZlclsgYm91bmRzSW5kZXhPZmZzZXQgKyBlbDIgKyAxIF0gPSBoYWxmRXh0ZW50cyArICggTWF0aC5hYnMoIG1pbiApICsgaGFsZkV4dGVudHMgKSAqIEZMT0FUMzJfRVBTSUxPTjtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHRhcmdldEJ1ZmZlcjtcblxuXHR9XG5cblx0LyoqXG5cdCAqIEEgY29udmVuaWVuY2UgZnVuY3Rpb24gZm9yIHBlcmZvcm1pbmcgYSByYXljYXN0IGJhc2VkIG9uIGEgbWVzaC4gUmVzdWx0cyBhcmUgZm9ybWVkIGxpa2Vcblx0ICogdGhyZWUuanMgcmF5Y2FzdCByZXN1bHRzIGluIHdvcmxkIGZyYW1lLlxuXHQgKlxuXHQgKiBAcGFyYW0ge09iamVjdDNEfSBvYmplY3Rcblx0ICogQHBhcmFtIHtSYXljYXN0ZXJ9IHJheWNhc3RlclxuXHQgKiBAcGFyYW0ge0FycmF5PEludGVyc2VjdGlvbj59IFtpbnRlcnNlY3RzPVtdXVxuXHQgKiBAcmV0dXJucyB7QXJyYXk8SW50ZXJzZWN0aW9uPn1cblx0ICovXG5cdHJheWNhc3RPYmplY3QzRCggb2JqZWN0LCByYXljYXN0ZXIsIGludGVyc2VjdHMgPSBbXSApIHtcblxuXHRcdGNvbnN0IHsgbWF0ZXJpYWwgfSA9IG9iamVjdDtcblx0XHRpZiAoIG1hdGVyaWFsID09PSB1bmRlZmluZWQgKSB7XG5cblx0XHRcdHJldHVybjtcblxuXHRcdH1cblxuXHRcdF9pbnZlcnNlTWF0cml4LmNvcHkoIG9iamVjdC5tYXRyaXhXb3JsZCApLmludmVydCgpO1xuXHRcdF9yYXkuY29weSggcmF5Y2FzdGVyLnJheSApLmFwcGx5TWF0cml4NCggX2ludmVyc2VNYXRyaXggKTtcblxuXHRcdF93b3JsZFNjYWxlLnNldEZyb21NYXRyaXhTY2FsZSggb2JqZWN0Lm1hdHJpeFdvcmxkICk7XG5cdFx0X2RpcmVjdGlvbi5jb3B5KCBfcmF5LmRpcmVjdGlvbiApLm11bHRpcGx5KCBfd29ybGRTY2FsZSApO1xuXG5cdFx0Y29uc3Qgc2NhbGVGYWN0b3IgPSBfZGlyZWN0aW9uLmxlbmd0aCgpO1xuXHRcdGNvbnN0IG5lYXIgPSByYXljYXN0ZXIubmVhciAvIHNjYWxlRmFjdG9yO1xuXHRcdGNvbnN0IGZhciA9IHJheWNhc3Rlci5mYXIgLyBzY2FsZUZhY3RvcjtcblxuXHRcdGlmICggcmF5Y2FzdGVyLmZpcnN0SGl0T25seSA9PT0gdHJ1ZSApIHtcblxuXHRcdFx0bGV0IGhpdCA9IHRoaXMucmF5Y2FzdEZpcnN0KCBfcmF5LCBtYXRlcmlhbCwgbmVhciwgZmFyICk7XG5cdFx0XHRoaXQgPSBjb252ZXJ0UmF5Y2FzdEludGVyc2VjdCggaGl0LCBvYmplY3QsIHJheWNhc3RlciApO1xuXHRcdFx0aWYgKCBoaXQgKSB7XG5cblx0XHRcdFx0aW50ZXJzZWN0cy5wdXNoKCBoaXQgKTtcblxuXHRcdFx0fVxuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0Y29uc3QgaGl0cyA9IHRoaXMucmF5Y2FzdCggX3JheSwgbWF0ZXJpYWwsIG5lYXIsIGZhciApO1xuXHRcdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gaGl0cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGhpdCA9IGNvbnZlcnRSYXljYXN0SW50ZXJzZWN0KCBoaXRzWyBpIF0sIG9iamVjdCwgcmF5Y2FzdGVyICk7XG5cdFx0XHRcdGlmICggaGl0ICkge1xuXG5cdFx0XHRcdFx0aW50ZXJzZWN0cy5wdXNoKCBoaXQgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdHJldHVybiBpbnRlcnNlY3RzO1xuXG5cdH1cblxuXHQvKipcblx0ICogUmVmaXQgdGhlIG5vZGUgYm91bmRzIHRvIHRoZSBjdXJyZW50IHRyaWFuZ2xlIHBvc2l0aW9ucy4gVGhpcyBpcyBxdWlja2VyIHRoYW4gcmVnZW5lcmF0aW5nXG5cdCAqIGEgbmV3IEJWSCBidXQgd2lsbCBub3QgYmUgb3B0aW1hbCBhZnRlciBzaWduaWZpY2FudCBjaGFuZ2VzIHRvIHRoZSB2ZXJ0aWNlcy4gYG5vZGVJbmRpY2VzYFxuXHQgKiBpcyBhIHNldCBvZiBub2RlIGluZGljZXMgKHByb3ZpZGVkIGJ5IHRoZSBgc2hhcGVjYXN0YCBmdW5jdGlvbikgdGhhdCBuZWVkIHRvIGJlIHJlZml0XG5cdCAqIGluY2x1ZGluZyBhbGwgaW50ZXJuYWwgbm9kZXMuXG5cdCAqXG5cdCAqIEBwYXJhbSB7U2V0PG51bWJlcj58QXJyYXk8bnVtYmVyPnxudWxsfSBbbm9kZUluZGljZXM9bnVsbF1cblx0ICovXG5cdHJlZml0KCBub2RlSW5kaWNlcyA9IG51bGwgKSB7XG5cblx0XHRjb25zdCByZWZpdEZ1bmMgPSB0aGlzLmluZGlyZWN0ID8gcmVmaXRfaW5kaXJlY3QgOiByZWZpdDtcblx0XHRyZXR1cm4gcmVmaXRGdW5jKCB0aGlzLCBub2RlSW5kaWNlcyApO1xuXG5cdH1cblxuXHQvKiBDb3JlIENhc3QgRnVuY3Rpb25zICovXG5cblx0LyoqXG5cdCAqIFJldHVybnMgYWxsIHJheWNhc3QgdHJpYW5nbGUgaGl0cyBpbiB1bnNvcnRlZCBvcmRlci4gSXQgaXMgZXhwZWN0ZWQgdGhhdCBgcmF5YCBpcyBpbiB0aGVcblx0ICogZnJhbWUgb2YgdGhlIEJWSCBhbHJlYWR5LiBMaWtld2lzZSB0aGUgcmV0dXJuZWQgcmVzdWx0cyBhcmUgYWxzbyBwcm92aWRlZCBpbiB0aGUgbG9jYWxcblx0ICogZnJhbWUgb2YgdGhlIEJWSC4gVGhlIGBzaWRlYCBpZGVudGlmaWVyIGlzIHVzZWQgdG8gZGV0ZXJtaW5lIHRoZSBzaWRlIHRvIGNoZWNrIHdoZW5cblx0ICogcmF5Y2FzdGluZyBvciBhIG1hdGVyaWFsIHdpdGggdGhlIGdpdmVuIHNpZGUgZmllbGQgY2FuIGJlIHBhc3NlZC4gSWYgYW4gYXJyYXkgb2YgbWF0ZXJpYWxzXG5cdCAqIGlzIHByb3ZpZGVkIHRoZW4gaXQgaXMgZXhwZWN0ZWQgdGhhdCB0aGUgZ2VvbWV0cnkgaGFzIGdyb3VwcyBhbmQgdGhlIGFwcHJvcHJpYXRlIG1hdGVyaWFsXG5cdCAqIHNpZGUgaXMgdXNlZCBwZXIgZ3JvdXAuXG5cdCAqXG5cdCAqIE5vdGUgdGhhdCB1bmxpa2UgdGhyZWUuanMnIFJheWNhc3RlciByZXN1bHRzIHRoZSBwb2ludHMgYW5kIGRpc3RhbmNlcyBpbiB0aGUgaW50ZXJzZWN0aW9uc1xuXHQgKiByZXR1cm5lZCBmcm9tIHRoaXMgZnVuY3Rpb24gYXJlIHJlbGF0aXZlIHRvIHRoZSBsb2NhbCBmcmFtZSBvZiB0aGUgTWVzaEJWSC4gV2hlbiB1c2luZyB0aGVcblx0ICogYGFjY2VsZXJhdGVkUmF5Y2FzdGAgZnVuY3Rpb24gYXMgYW4gb3ZlcnJpZGUgZm9yIGBNZXNoLnJheWNhc3RgIHRoZXkgYXJlIHRyYW5zZm9ybWVkIGludG9cblx0ICogd29ybGQgc3BhY2UgdG8gYmUgY29uc2lzdGVudCB3aXRoIHRocmVlJ3MgcmVzdWx0cy5cblx0ICpcblx0ICogQHBhcmFtIHtSYXl9IHJheVxuXHQgKiBAcGFyYW0ge251bWJlcnxNYXRlcmlhbHxBcnJheTxNYXRlcmlhbD59IFttYXRlcmlhbE9yU2lkZT1Gcm9udFNpZGVdXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbbmVhcj0wXVxuXHQgKiBAcGFyYW0ge251bWJlcn0gW2Zhcj1JbmZpbml0eV1cblx0ICogQHJldHVybnMge0FycmF5PEludGVyc2VjdGlvbj59XG5cdCAqL1xuXHRyYXljYXN0KCByYXksIG1hdGVyaWFsT3JTaWRlID0gRnJvbnRTaWRlLCBuZWFyID0gMCwgZmFyID0gSW5maW5pdHkgKSB7XG5cblx0XHRjb25zdCByb290cyA9IHRoaXMuX3Jvb3RzO1xuXHRcdGNvbnN0IGludGVyc2VjdHMgPSBbXTtcblx0XHRjb25zdCByYXljYXN0RnVuYyA9IHRoaXMuaW5kaXJlY3QgPyByYXljYXN0X2luZGlyZWN0IDogcmF5Y2FzdDtcblx0XHRmb3IgKCBsZXQgaSA9IDAsIGwgPSByb290cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRyYXljYXN0RnVuYyggdGhpcywgaSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gaW50ZXJzZWN0cztcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJldHVybnMgdGhlIGZpcnN0IHJheWNhc3QgaGl0IGluIHRoZSBtb2RlbC4gVGhpcyBpcyB0eXBpY2FsbHkgbXVjaCBmYXN0ZXIgdGhhbiByZXR1cm5pbmdcblx0ICogYWxsIGhpdHMuIFNlZSBgcmF5Y2FzdGAgZm9yIGluZm9ybWF0aW9uIG9uIHRoZSBzaWRlIGFuZCBtYXRlcmlhbCBvcHRpb25zIGFzIHdlbGwgYXMgdGhlXG5cdCAqIGZyYW1lIG9mIHRoZSByZXR1cm5lZCBpbnRlcnNlY3Rpb25zLlxuXHQgKlxuXHQgKiBAcGFyYW0ge1JheX0gcmF5XG5cdCAqIEBwYXJhbSB7bnVtYmVyfE1hdGVyaWFsfEFycmF5PE1hdGVyaWFsPn0gW21hdGVyaWFsT3JTaWRlPUZyb250U2lkZV1cblx0ICogQHBhcmFtIHtudW1iZXJ9IFtuZWFyPTBdXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbZmFyPUluZmluaXR5XVxuXHQgKiBAcmV0dXJucyB7SW50ZXJzZWN0aW9ufG51bGx9XG5cdCAqL1xuXHRyYXljYXN0Rmlyc3QoIHJheSwgbWF0ZXJpYWxPclNpZGUgPSBGcm9udFNpZGUsIG5lYXIgPSAwLCBmYXIgPSBJbmZpbml0eSApIHtcblxuXHRcdGNvbnN0IHJvb3RzID0gdGhpcy5fcm9vdHM7XG5cdFx0bGV0IGNsb3Nlc3RSZXN1bHQgPSBudWxsO1xuXG5cdFx0Y29uc3QgcmF5Y2FzdEZpcnN0RnVuYyA9IHRoaXMuaW5kaXJlY3QgPyByYXljYXN0Rmlyc3RfaW5kaXJlY3QgOiByYXljYXN0Rmlyc3Q7XG5cdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gcm9vdHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgcmVzdWx0ID0gcmF5Y2FzdEZpcnN0RnVuYyggdGhpcywgaSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICk7XG5cdFx0XHRpZiAoIHJlc3VsdCAhPSBudWxsICYmICggY2xvc2VzdFJlc3VsdCA9PSBudWxsIHx8IHJlc3VsdC5kaXN0YW5jZSA8IGNsb3Nlc3RSZXN1bHQuZGlzdGFuY2UgKSApIHtcblxuXHRcdFx0XHRjbG9zZXN0UmVzdWx0ID0gcmVzdWx0O1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gY2xvc2VzdFJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJldHVybnMgd2hldGhlciBvciBub3QgdGhlIG1lc2ggaW50ZXJzZWN0cyB0aGUgZ2l2ZW4gZ2VvbWV0cnkuXG5cdCAqXG5cdCAqIFRoZSBgZ2VvbWV0cnlUb0J2aGAgcGFyYW1ldGVyIGlzIHRoZSB0cmFuc2Zvcm0gb2YgdGhlIGdlb21ldHJ5IGluIHRoZSBCVkgncyBsb2NhbCBmcmFtZS5cblx0ICpcblx0ICogUGVyZm9ybWFuY2UgaW1wcm92ZXMgY29uc2lkZXJhYmx5IGlmIHRoZSBwcm92aWRlZCBnZW9tZXRyeSBhbHNvIGhhcyBhIGBib3VuZHNUcmVlYC5cblx0ICpcblx0ICogQHBhcmFtIHtCdWZmZXJHZW9tZXRyeX0gb3RoZXJHZW9tZXRyeVxuXHQgKiBAcGFyYW0ge01hdHJpeDR9IGdlb21ldHJ5VG9CdmggLSBUcmFuc2Zvcm0gb2YgYG90aGVyR2VvbWV0cnlgIGludG8gdGhlIGxvY2FsIHNwYWNlIG9mXG5cdCAqICAgdGhpcyBCVkguXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0aW50ZXJzZWN0c0dlb21ldHJ5KCBvdGhlckdlb21ldHJ5LCBnZW9tVG9NZXNoICkge1xuXG5cdFx0bGV0IHJlc3VsdCA9IGZhbHNlO1xuXHRcdGNvbnN0IHJvb3RzID0gdGhpcy5fcm9vdHM7XG5cdFx0Y29uc3QgaW50ZXJzZWN0c0dlb21ldHJ5RnVuYyA9IHRoaXMuaW5kaXJlY3QgPyBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QgOiBpbnRlcnNlY3RzR2VvbWV0cnk7XG5cdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gcm9vdHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0cmVzdWx0ID0gaW50ZXJzZWN0c0dlb21ldHJ5RnVuYyggdGhpcywgaSwgb3RoZXJHZW9tZXRyeSwgZ2VvbVRvTWVzaCApO1xuXG5cdFx0XHRpZiAoIHJlc3VsdCApIHtcblxuXHRcdFx0XHRicmVhaztcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIEEgZ2VuZXJhbGl6ZWQgY2FzdCBmdW5jdGlvbiB0aGF0IGNhbiBiZSB1c2VkIHRvIGltcGxlbWVudCBpbnRlcnNlY3Rpb24gbG9naWMgZm9yIGN1c3RvbVxuXHQgKiBzaGFwZXMuIFRoaXMgaXMgdXNlZCBpbnRlcm5hbGx5IGZvciBgaW50ZXJzZWN0c0JveGAsIGBpbnRlcnNlY3RzU3BoZXJlYCwgYW5kIG1vcmUuIFRoZVxuXHQgKiBmdW5jdGlvbiByZXR1cm5zIGFzIHNvb24gYXMgYSB0cmlhbmdsZSBoYXMgYmVlbiByZXBvcnRlZCBhcyBpbnRlcnNlY3RlZCBhbmQgcmV0dXJucyBgdHJ1ZWBcblx0ICogaWYgYSB0cmlhbmdsZSBoYXMgYmVlbiBpbnRlcnNlY3RlZC5cblx0ICpcblx0ICogQHBhcmFtIHtPYmplY3R9IGNhbGxiYWNrc1xuXHQgKiBAcGFyYW0ge0ludGVyc2VjdHNCb3VuZHNDYWxsYmFja30gY2FsbGJhY2tzLmludGVyc2VjdHNCb3VuZHNcblx0ICogQHBhcmFtIHtJbnRlcnNlY3RzVHJpYW5nbGVDYWxsYmFja30gW2NhbGxiYWNrcy5pbnRlcnNlY3RzVHJpYW5nbGVdXG5cdCAqIEBwYXJhbSB7SW50ZXJzZWN0c1JhbmdlQ2FsbGJhY2t9IFtjYWxsYmFja3MuaW50ZXJzZWN0c1JhbmdlXVxuXHQgKiBAcGFyYW0ge0JvdW5kc1RyYXZlcnNlT3JkZXJDYWxsYmFja30gW2NhbGxiYWNrcy5ib3VuZHNUcmF2ZXJzZU9yZGVyXVxuXHQgKiBAcmV0dXJucyB7Ym9vbGVhbn1cblx0ICovXG5cdHNoYXBlY2FzdCggY2FsbGJhY2tzICkge1xuXG5cdFx0Y29uc3QgdHJpYW5nbGUgPSBFeHRlbmRlZFRyaWFuZ2xlUG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRjb25zdCByZXN1bHQgPSBzdXBlci5zaGFwZWNhc3QoXG5cdFx0XHR7XG5cdFx0XHRcdC4uLmNhbGxiYWNrcyxcblx0XHRcdFx0aW50ZXJzZWN0c1ByaW1pdGl2ZTogY2FsbGJhY2tzLmludGVyc2VjdHNUcmlhbmdsZSxcblx0XHRcdFx0c2NyYXRjaFByaW1pdGl2ZTogdHJpYW5nbGUsXG5cblx0XHRcdFx0Ly8gVE9ETzogaXMgdGhlIHBlcmZvcm1hbmNlIHNpZ25pZmljYW50IGVub3VnaCBmb3IgdGhlIGFkZGVkIGNvbXBsZXhpdHkgaGVyZT9cblx0XHRcdFx0Ly8gY2FuIHdlIGp1c3QgdXNlIG9uZSBmdW5jdGlvbj9cblx0XHRcdFx0aXRlcmF0ZTogdGhpcy5pbmRpcmVjdCA/IGl0ZXJhdGVPdmVyVHJpYW5nbGVzX2luZGlyZWN0IDogaXRlcmF0ZU92ZXJUcmlhbmdsZXMsXG5cdFx0XHR9XG5cdFx0KTtcblx0XHRFeHRlbmRlZFRyaWFuZ2xlUG9vbC5yZWxlYXNlUHJpbWl0aXZlKCB0cmlhbmdsZSApO1xuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIEEgZ2VuZXJhbGl6ZWQgY2FzdCBmdW5jdGlvbiB0aGF0IHRyYXZlcnNlcyB0d28gQlZIIHN0cnVjdHVyZXMgc2ltdWx0YW5lb3VzbHkgdG8gcGVyZm9ybVxuXHQgKiBpbnRlcnNlY3Rpb24gdGVzdHMgYmV0d2VlbiB0aGVtLiBUaGlzIGlzIHVzZWQgaW50ZXJuYWxseSBieSBgaW50ZXJzZWN0c0dlb21ldHJ5YC4gVGhlXG5cdCAqIGZ1bmN0aW9uIHJldHVybnMgYHRydWVgIGFzIHNvb24gYXMgYSB0cmlhbmdsZSBwYWlyIGhhcyBiZWVuIHJlcG9ydGVkIGFzIGludGVyc2VjdGVkIGJ5XG5cdCAqIHRoZSBjYWxsYmFja3MuXG5cdCAqXG5cdCAqIGBtYXRyaXhUb0xvY2FsYCBpcyBhIE1hdHJpeDQgdGhhdCB0cmFuc2Zvcm1zIGBvdGhlckJ2aGAgaW50byB0aGUgbG9jYWwgc3BhY2Ugb2YgdGhpcyBCVkguXG5cdCAqIFRoZSBvdGhlciBCVkgncyB0cmlhbmdsZXMgYXJlIHRyYW5zZm9ybWVkIGJ5IHRoaXMgbWF0cml4IGJlZm9yZSBpbnRlcnNlY3Rpb24gdGVzdHMuXG5cdCAqXG5cdCAqIEBwYXJhbSB7TWVzaEJWSH0gb3RoZXJCdmhcblx0ICogQHBhcmFtIHtNYXRyaXg0fSBtYXRyaXhUb0xvY2FsIC0gVHJhbnNmb3JtcyBgb3RoZXJCdmhgIGludG8gdGhlIGxvY2FsIHNwYWNlIG9mIHRoaXMgQlZILlxuXHQgKiBAcGFyYW0ge09iamVjdH0gY2FsbGJhY2tzXG5cdCAqIEBwYXJhbSB7SW50ZXJzZWN0c1Jhbmdlc0NhbGxiYWNrfSBbY2FsbGJhY2tzLmludGVyc2VjdHNSYW5nZXNdXG5cdCAqIEBwYXJhbSB7SW50ZXJzZWN0c1RyaWFuZ2xlc0NhbGxiYWNrfSBbY2FsbGJhY2tzLmludGVyc2VjdHNUcmlhbmdsZXNdXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0YnZoY2FzdCggb3RoZXJCdmgsIG1hdHJpeFRvTG9jYWwsIGNhbGxiYWNrcyApIHtcblxuXHRcdGxldCB7XG5cdFx0XHRpbnRlcnNlY3RzUmFuZ2VzLFxuXHRcdFx0aW50ZXJzZWN0c1RyaWFuZ2xlcyxcblx0XHR9ID0gY2FsbGJhY2tzO1xuXG5cdFx0Y29uc3QgdHJpYW5nbGUxID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdFx0Y29uc3QgaW5kZXhBdHRyMSA9IHRoaXMuZ2VvbWV0cnkuaW5kZXg7XG5cdFx0Y29uc3QgcG9zaXRpb25BdHRyMSA9IHRoaXMuZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0XHRjb25zdCBhc3NpZ25UcmlhbmdsZTEgPSB0aGlzLmluZGlyZWN0ID9cblx0XHRcdGkxID0+IHtcblxuXG5cdFx0XHRcdGNvbnN0IHRpID0gdGhpcy5yZXNvbHZlVHJpYW5nbGVJbmRleCggaTEgKTtcblx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMSwgdGkgKiAzLCBpbmRleEF0dHIxLCBwb3NpdGlvbkF0dHIxICk7XG5cblx0XHRcdH0gOlxuXHRcdFx0aTEgPT4ge1xuXG5cdFx0XHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZTEsIGkxICogMywgaW5kZXhBdHRyMSwgcG9zaXRpb25BdHRyMSApO1xuXG5cdFx0XHR9O1xuXG5cdFx0Y29uc3QgdHJpYW5nbGUyID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdFx0Y29uc3QgaW5kZXhBdHRyMiA9IG90aGVyQnZoLmdlb21ldHJ5LmluZGV4O1xuXHRcdGNvbnN0IHBvc2l0aW9uQXR0cjIgPSBvdGhlckJ2aC5nZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXHRcdGNvbnN0IGFzc2lnblRyaWFuZ2xlMiA9IG90aGVyQnZoLmluZGlyZWN0ID9cblx0XHRcdGkyID0+IHtcblxuXHRcdFx0XHRjb25zdCB0aTIgPSBvdGhlckJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaTIgKTtcblx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgdGkyICogMywgaW5kZXhBdHRyMiwgcG9zaXRpb25BdHRyMiApO1xuXG5cdFx0XHR9IDpcblx0XHRcdGkyID0+IHtcblxuXHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCBpMiAqIDMsIGluZGV4QXR0cjIsIHBvc2l0aW9uQXR0cjIgKTtcblxuXHRcdFx0fTtcblxuXHRcdC8vIGdlbmVyYXRlIHRyaWFuZ2xlIGNhbGxiYWNrIGlmIG5lZWRlZFxuXHRcdGlmICggaW50ZXJzZWN0c1RyaWFuZ2xlcyApIHtcblxuXHRcdFx0aWYgKCAhICggb3RoZXJCdmggaW5zdGFuY2VvZiBNZXNoQlZIICkgKSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnTWVzaEJWSDogXCJpbnRlcnNlY3RzVHJpYW5nbGVzXCIgY2FsbGJhY2sgY2FuIG9ubHkgYmUgdXNlZCB3aXRoIGFub3RoZXIgTWVzaEJWSC4nICk7XG5cblx0XHRcdH1cblxuXHRcdFx0Y29uc3QgaXRlcmF0ZU92ZXJEb3VibGVUcmlhbmdsZXMgPSAoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApID0+IHtcblxuXHRcdFx0XHRmb3IgKCBsZXQgaTIgPSBvZmZzZXQyLCBsMiA9IG9mZnNldDIgKyBjb3VudDI7IGkyIDwgbDI7IGkyICsrICkge1xuXG5cdFx0XHRcdFx0YXNzaWduVHJpYW5nbGUyKCBpMiApO1xuXG5cdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBtYXRyaXhUb0xvY2FsICk7XG5cdFx0XHRcdFx0dHJpYW5nbGUyLmIuYXBwbHlNYXRyaXg0KCBtYXRyaXhUb0xvY2FsICk7XG5cdFx0XHRcdFx0dHJpYW5nbGUyLmMuYXBwbHlNYXRyaXg0KCBtYXRyaXhUb0xvY2FsICk7XG5cdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdGZvciAoIGxldCBpMSA9IG9mZnNldDEsIGwxID0gb2Zmc2V0MSArIGNvdW50MTsgaTEgPCBsMTsgaTEgKysgKSB7XG5cblx0XHRcdFx0XHRcdGFzc2lnblRyaWFuZ2xlMSggaTEgKTtcblxuXHRcdFx0XHRcdFx0dHJpYW5nbGUxLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0aWYgKCBpbnRlcnNlY3RzVHJpYW5nbGVzKCB0cmlhbmdsZTEsIHRyaWFuZ2xlMiwgaTEsIGkyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApICkge1xuXG5cdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0fTtcblxuXHRcdFx0aWYgKCBpbnRlcnNlY3RzUmFuZ2VzICkge1xuXG5cdFx0XHRcdGNvbnN0IG9yaWdpbmFsSW50ZXJzZWN0c1JhbmdlcyA9IGludGVyc2VjdHNSYW5nZXM7XG5cdFx0XHRcdGludGVyc2VjdHNSYW5nZXMgPSBmdW5jdGlvbiAoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApIHtcblxuXHRcdFx0XHRcdGlmICggISBvcmlnaW5hbEludGVyc2VjdHNSYW5nZXMoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApICkge1xuXG5cdFx0XHRcdFx0XHRyZXR1cm4gaXRlcmF0ZU92ZXJEb3VibGVUcmlhbmdsZXMoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdFx0fTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2VzID0gaXRlcmF0ZU92ZXJEb3VibGVUcmlhbmdsZXM7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdHJldHVybiBzdXBlci5idmhjYXN0KCBvdGhlckJ2aCwgbWF0cml4VG9Mb2NhbCwgeyBpbnRlcnNlY3RzUmFuZ2VzIH0gKTtcblxuXHR9XG5cblxuXHQvKiBEZXJpdmVkIENhc3QgRnVuY3Rpb25zICovXG5cblx0LyoqXG5cdCAqIFJldHVybnMgd2hldGhlciBvciBub3QgdGhlIG1lc2ggaW50ZXJzZWN0cyB0aGUgZ2l2ZW4gYm94LlxuXHQgKlxuXHQgKiBUaGUgYGJveFRvQnZoYCBwYXJhbWV0ZXIgaXMgdGhlIHRyYW5zZm9ybSBvZiB0aGUgYm94IGluIHRoZSBtZXNoZXMgZnJhbWUuXG5cdCAqXG5cdCAqIEBwYXJhbSB7Qm94M30gYm94XG5cdCAqIEBwYXJhbSB7TWF0cml4NH0gYm94VG9CdmggLSBUcmFuc2Zvcm0gb2YgdGhlIGJveCBpbiB0aGUgbG9jYWwgc3BhY2Ugb2YgdGhpcyBCVkguXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0aW50ZXJzZWN0c0JveCggYm94LCBib3hUb01lc2ggKSB7XG5cblx0XHRfb2JiLnNldCggYm94Lm1pbiwgYm94Lm1heCwgYm94VG9NZXNoICk7XG5cdFx0X29iYi5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblx0XHRyZXR1cm4gdGhpcy5zaGFwZWNhc3QoXG5cdFx0XHR7XG5cdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6IGJveCA9PiBfb2JiLmludGVyc2VjdHNCb3goIGJveCApLFxuXHRcdFx0XHRpbnRlcnNlY3RzVHJpYW5nbGU6IHRyaSA9PiBfb2JiLmludGVyc2VjdHNUcmlhbmdsZSggdHJpIClcblx0XHRcdH1cblx0XHQpO1xuXG5cdH1cblxuXHQvKipcblx0ICogUmV0dXJucyB3aGV0aGVyIG9yIG5vdCB0aGUgbWVzaCBpbnRlcnNlY3RzIHRoZSBnaXZlbiBzcGhlcmUuXG5cdCAqXG5cdCAqIEBwYXJhbSB7U3BoZXJlfSBzcGhlcmVcblx0ICogQHJldHVybnMge2Jvb2xlYW59XG5cdCAqL1xuXHRpbnRlcnNlY3RzU3BoZXJlKCBzcGhlcmUgKSB7XG5cblx0XHRyZXR1cm4gdGhpcy5zaGFwZWNhc3QoXG5cdFx0XHR7XG5cdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6IGJveCA9PiBzcGhlcmUuaW50ZXJzZWN0c0JveCggYm94ICksXG5cdFx0XHRcdGludGVyc2VjdHNUcmlhbmdsZTogdHJpID0+IHRyaS5pbnRlcnNlY3RzU3BoZXJlKCBzcGhlcmUgKVxuXHRcdFx0fVxuXHRcdCk7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBDb21wdXRlcyB0aGUgY2xvc2VzdCBkaXN0YW5jZSBmcm9tIHRoZSBnZW9tZXRyeSB0byB0aGUgbWVzaCBhbmQgcHV0cyB0aGUgY2xvc2VzdCBwb2ludCBvblxuXHQgKiB0aGUgbWVzaCBpbiBgdGFyZ2V0MWAgKGluIHRoZSBmcmFtZSBvZiB0aGUgQlZIKSBhbmQgdGhlIGNsb3Nlc3QgcG9pbnQgb24gdGhlIG90aGVyXG5cdCAqIGdlb21ldHJ5IGluIGB0YXJnZXQyYCAoaW4gdGhlIGdlb21ldHJ5IGZyYW1lKS4gSWYgYHRhcmdldDFgIGlzIG5vdCBwcm92aWRlZCBhIG5ldyBPYmplY3Rcblx0ICogaXMgY3JlYXRlZCBhbmQgcmV0dXJuZWQgZnJvbSB0aGUgZnVuY3Rpb24uXG5cdCAqXG5cdCAqIFRoZSBgZ2VvbWV0cnlUb0J2aGAgcGFyYW1ldGVyIGlzIHRoZSB0cmFuc2Zvcm0gb2YgdGhlIGdlb21ldHJ5IGluIHRoZSBCVkgncyBsb2NhbCBmcmFtZS5cblx0ICpcblx0ICogSWYgYSBwb2ludCBpcyBmb3VuZCB0aGF0IGlzIGNsb3NlciB0aGFuIGBtaW5UaHJlc2hvbGRgIHRoZW4gdGhlIGZ1bmN0aW9uIHdpbGwgcmV0dXJuIHRoYXRcblx0ICogcmVzdWx0IGVhcmx5LiBBbnkgdHJpYW5nbGVzIG9yIHBvaW50cyBvdXRzaWRlIG9mIGBtYXhUaHJlc2hvbGRgIGFyZSBpZ25vcmVkLiBJZiBubyBwb2ludFxuXHQgKiBpcyBmb3VuZCB3aXRoaW4gdGhlIG1pbiAvIG1heCB0aHJlc2hvbGRzIHRoZW4gYG51bGxgIGlzIHJldHVybmVkIGFuZCB0aGUgdGFyZ2V0IG9iamVjdHNcblx0ICogYXJlIG5vdCBtb2RpZmllZC5cblx0ICpcblx0ICogVGhlIHJldHVybmVkIGZhY2VJbmRleCBpbiBgdGFyZ2V0MWAgYW5kIGB0YXJnZXQyYCBjYW4gYmUgdXNlZCB3aXRoIHRoZSBzdGFuZGFsb25lIGZ1bmN0aW9uXG5cdCAqIGBnZXRUcmlhbmdsZUhpdFBvaW50SW5mb2AgdG8gb2J0YWluIG1vcmUgaW5mb3JtYXRpb24gbGlrZSBVViBjb29yZGluYXRlcywgdHJpYW5nbGUgbm9ybWFsXG5cdCAqIGFuZCBtYXRlcmlhbEluZGV4LlxuXHQgKlxuXHQgKiBAbm90ZSBUaGlzIGZ1bmN0aW9uIGNhbiBiZSB2ZXJ5IHNsb3cgaWYgYGdlb21ldHJ5YCBkb2VzIG5vdCBoYXZlIGEgYGdlb21ldHJ5LmJvdW5kc1RyZWVgXG5cdCAqIGNvbXB1dGVkLlxuXHQgKlxuXHQgKiBAcGFyYW0ge0J1ZmZlckdlb21ldHJ5fSBvdGhlckdlb21ldHJ5XG5cdCAqIEBwYXJhbSB7TWF0cml4NH0gZ2VvbWV0cnlUb0J2aCAtIFRyYW5zZm9ybSBvZiBgb3RoZXJHZW9tZXRyeWAgaW50byB0aGUgbG9jYWwgc3BhY2Ugb2Zcblx0ICogICB0aGlzIEJWSC5cblx0ICogQHBhcmFtIHtIaXRQb2ludEluZm99IFt0YXJnZXQxPXt9XVxuXHQgKiBAcGFyYW0ge0hpdFBvaW50SW5mb30gW3RhcmdldDI9e31dXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbbWluVGhyZXNob2xkPTBdXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbbWF4VGhyZXNob2xkPUluZmluaXR5XVxuXHQgKiBAcmV0dXJucyB7SGl0UG9pbnRJbmZvfG51bGx9XG5cdCAqL1xuXHRjbG9zZXN0UG9pbnRUb0dlb21ldHJ5KCBvdGhlckdlb21ldHJ5LCBnZW9tZXRyeVRvQnZoLCB0YXJnZXQxID0geyB9LCB0YXJnZXQyID0geyB9LCBtaW5UaHJlc2hvbGQgPSAwLCBtYXhUaHJlc2hvbGQgPSBJbmZpbml0eSApIHtcblxuXHRcdGNvbnN0IGNsb3Nlc3RQb2ludFRvR2VvbWV0cnlGdW5jID0gdGhpcy5pbmRpcmVjdCA/IGNsb3Nlc3RQb2ludFRvR2VvbWV0cnlfaW5kaXJlY3QgOiBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5O1xuXHRcdHJldHVybiBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5RnVuYyhcblx0XHRcdHRoaXMsXG5cdFx0XHRvdGhlckdlb21ldHJ5LFxuXHRcdFx0Z2VvbWV0cnlUb0J2aCxcblx0XHRcdHRhcmdldDEsXG5cdFx0XHR0YXJnZXQyLFxuXHRcdFx0bWluVGhyZXNob2xkLFxuXHRcdFx0bWF4VGhyZXNob2xkLFxuXHRcdCk7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBDb21wdXRlcyB0aGUgY2xvc2VzdCBkaXN0YW5jZSBmcm9tIHRoZSBwb2ludCB0byB0aGUgbWVzaCBhbmQgZ2l2ZXMgYWRkaXRpb25hbCBpbmZvcm1hdGlvblxuXHQgKiBpbiBgdGFyZ2V0YC4gVGhlIHRhcmdldCBjYW4gYmUgbGVmdCB1bmRlZmluZWQgdG8gZGVmYXVsdCB0byBhIG5ldyBvYmplY3Qgd2hpY2ggaXNcblx0ICogdWx0aW1hdGVseSByZXR1cm5lZCBieSB0aGUgZnVuY3Rpb24uXG5cdCAqXG5cdCAqIElmIGEgcG9pbnQgaXMgZm91bmQgdGhhdCBpcyBjbG9zZXIgdGhhbiBgbWluVGhyZXNob2xkYCB0aGVuIHRoZSBmdW5jdGlvbiB3aWxsIHJldHVybiB0aGF0XG5cdCAqIHJlc3VsdCBlYXJseS4gQW55IHRyaWFuZ2xlcyBvciBwb2ludHMgb3V0c2lkZSBvZiBgbWF4VGhyZXNob2xkYCBhcmUgaWdub3JlZC4gSWYgbm8gcG9pbnRcblx0ICogaXMgZm91bmQgd2l0aGluIHRoZSBtaW4gLyBtYXggdGhyZXNob2xkcyB0aGVuIGBudWxsYCBpcyByZXR1cm5lZCBhbmQgdGhlIGB0YXJnZXRgIG9iamVjdFxuXHQgKiBpcyBub3QgbW9kaWZpZWQuXG5cdCAqXG5cdCAqIFRoZSByZXR1cm5lZCBmYWNlSW5kZXggY2FuIGJlIHVzZWQgd2l0aCB0aGUgc3RhbmRhbG9uZSBmdW5jdGlvbiBgZ2V0VHJpYW5nbGVIaXRQb2ludEluZm9gXG5cdCAqIHRvIG9idGFpbiBtb3JlIGluZm9ybWF0aW9uIGxpa2UgVVYgY29vcmRpbmF0ZXMsIHRyaWFuZ2xlIG5vcm1hbCBhbmQgbWF0ZXJpYWxJbmRleC5cblx0ICpcblx0ICogQHBhcmFtIHtWZWN0b3IzfSBwb2ludFxuXHQgKiBAcGFyYW0ge0hpdFBvaW50SW5mb30gW3RhcmdldD17fV1cblx0ICogQHBhcmFtIHtudW1iZXJ9IFttaW5UaHJlc2hvbGQ9MF1cblx0ICogQHBhcmFtIHtudW1iZXJ9IFttYXhUaHJlc2hvbGQ9SW5maW5pdHldXG5cdCAqIEByZXR1cm5zIHtIaXRQb2ludEluZm98bnVsbH1cblx0ICovXG5cdGNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0YXJnZXQgPSB7IH0sIG1pblRocmVzaG9sZCA9IDAsIG1heFRocmVzaG9sZCA9IEluZmluaXR5ICkge1xuXG5cdFx0cmV0dXJuIGNsb3Nlc3RQb2ludFRvUG9pbnQoXG5cdFx0XHR0aGlzLFxuXHRcdFx0cG9pbnQsXG5cdFx0XHR0YXJnZXQsXG5cdFx0XHRtaW5UaHJlc2hvbGQsXG5cdFx0XHRtYXhUaHJlc2hvbGQsXG5cdFx0KTtcblxuXHR9XG5cbn1cbiIsICIvKiogQGltcG9ydCB7IEJveDMsIFRyaWFuZ2xlIH0gZnJvbSAndGhyZWUnICovXG5pbXBvcnQgeyBWZWN0b3IzLCBNYXRyaXg0LCBMaW5lMyB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IFNlcGFyYXRpbmdBeGlzQm91bmRzIH0gZnJvbSAnLi9TZXBhcmF0aW5nQXhpc0JvdW5kcy5qcyc7XG5pbXBvcnQgeyBFeHRlbmRlZFRyaWFuZ2xlIH0gZnJvbSAnLi9FeHRlbmRlZFRyaWFuZ2xlLmpzJztcbmltcG9ydCB7IGNsb3Nlc3RQb2ludHNTZWdtZW50VG9TZWdtZW50IH0gZnJvbSAnLi9NYXRoVXRpbGl0aWVzLmpzJztcblxuLyoqXG4gKiBBbiBvcmllbnRlZCB2ZXJzaW9uIG9mIHRocmVlLmpzJyBCb3gzIGNsYXNzLiBBIHZhcmlldHkgb2YgZGVyaXZhdGl2ZSB2YWx1ZXMgYXJlIGNhY2hlZCBvbiB0aGVcbiAqIG9iamVjdCB0byBhY2NlbGVyYXRlIHRoZSBpbnRlcnNlY3Rpb24gZnVuY3Rpb25zLiBgLm5lZWRzVXBkYXRlYCBtdXN0IGJlIHNldCB0byB0cnVlIHdoZW5cbiAqIG1vZGlmeWluZyB0aGUgYm94IHBhcmFtZXRlcnMuXG4gKlxuICogQHBhcmFtIHtWZWN0b3IzfSBbbWluXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbbWF4XVxuICogQHBhcmFtIHtNYXRyaXg0fSBbbWF0cml4XVxuICovXG5leHBvcnQgY2xhc3MgT3JpZW50ZWRCb3gge1xuXG5cdGNvbnN0cnVjdG9yKCBtaW4sIG1heCwgbWF0cml4ICkge1xuXG5cdFx0dGhpcy5pc09yaWVudGVkQm94ID0gdHJ1ZTtcblxuXHRcdC8qKiBAdHlwZSB7VmVjdG9yM30gKi9cblx0XHR0aGlzLm1pbiA9IG5ldyBWZWN0b3IzKCk7XG5cblx0XHQvKiogQHR5cGUge1ZlY3RvcjN9ICovXG5cdFx0dGhpcy5tYXggPSBuZXcgVmVjdG9yMygpO1xuXG5cdFx0LyoqXG5cdFx0ICogTWF0cml4IHRyYW5zZm9ybWF0aW9uIGFwcGxpZWQgdG8gdGhlIGJveC5cblx0XHQgKiBAdHlwZSB7TWF0cml4NH1cblx0XHQgKi9cblx0XHR0aGlzLm1hdHJpeCA9IG5ldyBNYXRyaXg0KCk7XG5cdFx0dGhpcy5pbnZNYXRyaXggPSBuZXcgTWF0cml4NCgpO1xuXHRcdHRoaXMucG9pbnRzID0gbmV3IEFycmF5KCA4ICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFZlY3RvcjMoKSApO1xuXHRcdHRoaXMuc2F0QXhlcyA9IG5ldyBBcnJheSggMyApLmZpbGwoKS5tYXAoICgpID0+IG5ldyBWZWN0b3IzKCkgKTtcblx0XHR0aGlzLnNhdEJvdW5kcyA9IG5ldyBBcnJheSggMyApLmZpbGwoKS5tYXAoICgpID0+IG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpICk7XG5cdFx0dGhpcy5hbGlnbmVkU2F0Qm91bmRzID0gbmV3IEFycmF5KCAzICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCkgKTtcblx0XHQvKipcblx0XHQgKiBJbmRpY2F0ZXMgdGhhdCB0aGUgYm91bmRpbmcgYm94IGZpZWxkcyBoYXZlIGNoYW5nZWQgc28gY2FjaGVkIHZhcmlhYmxlcyB0byBhY2NlbGVyYXRlXG5cdFx0ICogb3RoZXIgZnVuY3Rpb24gZXhlY3V0aW9uIGNhbiBiZSB1cGRhdGVkLiBNdXN0IGJlIHNldCB0byB0cnVlIGFmdGVyIG1vZGlmeWluZyB0aGVcblx0XHQgKiBvcmllbnRlZCBib3ggYG1pbmAsIGBtYXhgLCBgbWF0cml4YCBmaWVsZHMuXG5cdFx0ICogQHR5cGUge2Jvb2xlYW59XG5cdFx0ICovXG5cdFx0dGhpcy5uZWVkc1VwZGF0ZSA9IGZhbHNlO1xuXG5cdFx0aWYgKCBtaW4gKSB0aGlzLm1pbi5jb3B5KCBtaW4gKTtcblx0XHRpZiAoIG1heCApIHRoaXMubWF4LmNvcHkoIG1heCApO1xuXHRcdGlmICggbWF0cml4ICkgdGhpcy5tYXRyaXguY29weSggbWF0cml4ICk7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBTZXRzIHRoZSBvcmllbnRlZCBib3ggcGFyYW1ldGVycy5cblx0ICogQHBhcmFtIHtWZWN0b3IzfSBtaW5cblx0ICogQHBhcmFtIHtWZWN0b3IzfSBtYXhcblx0ICogQHBhcmFtIHtNYXRyaXg0fSBtYXRyaXhcblx0ICovXG5cdHNldCggbWluLCBtYXgsIG1hdHJpeCApIHtcblxuXHRcdHRoaXMubWluLmNvcHkoIG1pbiApO1xuXHRcdHRoaXMubWF4LmNvcHkoIG1heCApO1xuXHRcdHRoaXMubWF0cml4LmNvcHkoIG1hdHJpeCApO1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdH1cblxuXHRjb3B5KCBvdGhlciApIHtcblxuXHRcdHRoaXMubWluLmNvcHkoIG90aGVyLm1pbiApO1xuXHRcdHRoaXMubWF4LmNvcHkoIG90aGVyLm1heCApO1xuXHRcdHRoaXMubWF0cml4LmNvcHkoIG90aGVyLm1hdHJpeCApO1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdH1cblxufVxuXG5PcmllbnRlZEJveC5wcm90b3R5cGUudXBkYXRlID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0cmV0dXJuIGZ1bmN0aW9uIHVwZGF0ZSgpIHtcblxuXHRcdGNvbnN0IG1hdHJpeCA9IHRoaXMubWF0cml4O1xuXHRcdGNvbnN0IG1pbiA9IHRoaXMubWluO1xuXHRcdGNvbnN0IG1heCA9IHRoaXMubWF4O1xuXG5cdFx0Y29uc3QgcG9pbnRzID0gdGhpcy5wb2ludHM7XG5cdFx0Zm9yICggbGV0IHggPSAwOyB4IDw9IDE7IHggKysgKSB7XG5cblx0XHRcdGZvciAoIGxldCB5ID0gMDsgeSA8PSAxOyB5ICsrICkge1xuXG5cdFx0XHRcdGZvciAoIGxldCB6ID0gMDsgeiA8PSAxOyB6ICsrICkge1xuXG5cdFx0XHRcdFx0Y29uc3QgaSA9ICggKCAxIDw8IDAgKSAqIHggKSB8ICggKCAxIDw8IDEgKSAqIHkgKSB8ICggKCAxIDw8IDIgKSAqIHogKTtcblx0XHRcdFx0XHRjb25zdCB2ID0gcG9pbnRzWyBpIF07XG5cdFx0XHRcdFx0di54ID0geCA/IG1heC54IDogbWluLng7XG5cdFx0XHRcdFx0di55ID0geSA/IG1heC55IDogbWluLnk7XG5cdFx0XHRcdFx0di56ID0geiA/IG1heC56IDogbWluLno7XG5cblx0XHRcdFx0XHR2LmFwcGx5TWF0cml4NCggbWF0cml4ICk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRjb25zdCBzYXRCb3VuZHMgPSB0aGlzLnNhdEJvdW5kcztcblx0XHRjb25zdCBzYXRBeGVzID0gdGhpcy5zYXRBeGVzO1xuXHRcdGNvbnN0IG1pblZlYyA9IHBvaW50c1sgMCBdO1xuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IGF4aXMgPSBzYXRBeGVzWyBpIF07XG5cdFx0XHRjb25zdCBzYiA9IHNhdEJvdW5kc1sgaSBdO1xuXHRcdFx0Y29uc3QgaW5kZXggPSAxIDw8IGk7XG5cdFx0XHRjb25zdCBwaSA9IHBvaW50c1sgaW5kZXggXTtcblxuXHRcdFx0YXhpcy5zdWJWZWN0b3JzKCBtaW5WZWMsIHBpICk7XG5cdFx0XHRzYi5zZXRGcm9tUG9pbnRzKCBheGlzLCBwb2ludHMgKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGFsaWduZWRTYXRCb3VuZHMgPSB0aGlzLmFsaWduZWRTYXRCb3VuZHM7XG5cdFx0YWxpZ25lZFNhdEJvdW5kc1sgMCBdLnNldEZyb21Qb2ludHNGaWVsZCggcG9pbnRzLCAneCcgKTtcblx0XHRhbGlnbmVkU2F0Qm91bmRzWyAxIF0uc2V0RnJvbVBvaW50c0ZpZWxkKCBwb2ludHMsICd5JyApO1xuXHRcdGFsaWduZWRTYXRCb3VuZHNbIDIgXS5zZXRGcm9tUG9pbnRzRmllbGQoIHBvaW50cywgJ3onICk7XG5cblx0XHR0aGlzLmludk1hdHJpeC5jb3B5KCB0aGlzLm1hdHJpeCApLmludmVydCgpO1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSBmYWxzZTtcblxuXHR9O1xuXG59ICkoKTtcblxuLyoqXG4gKiBSZXR1cm5zIHRydWUgaWYgaW50ZXJzZWN0aW5nIHdpdGggdGhlIHByb3ZpZGVkIGJveC5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtCb3gzfSBib3hcbiAqIEByZXR1cm5zIHtib29sZWFufVxuICovXG5PcmllbnRlZEJveC5wcm90b3R5cGUuaW50ZXJzZWN0c0JveCA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IGFhYmJCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCk7XG5cdHJldHVybiBmdW5jdGlvbiBpbnRlcnNlY3RzQm94KCBib3ggKSB7XG5cblx0XHQvLyBUT0RPOiBzaG91bGQgdGhpcyBiZSBkb2luZyBTQVQgYWdhaW5zdCB0aGUgQUFCQj9cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHRjb25zdCBtaW4gPSBib3gubWluO1xuXHRcdGNvbnN0IG1heCA9IGJveC5tYXg7XG5cdFx0Y29uc3Qgc2F0Qm91bmRzID0gdGhpcy5zYXRCb3VuZHM7XG5cdFx0Y29uc3Qgc2F0QXhlcyA9IHRoaXMuc2F0QXhlcztcblx0XHRjb25zdCBhbGlnbmVkU2F0Qm91bmRzID0gdGhpcy5hbGlnbmVkU2F0Qm91bmRzO1xuXG5cdFx0YWFiYkJvdW5kcy5taW4gPSBtaW4ueDtcblx0XHRhYWJiQm91bmRzLm1heCA9IG1heC54O1xuXHRcdGlmICggYWxpZ25lZFNhdEJvdW5kc1sgMCBdLmlzU2VwYXJhdGVkKCBhYWJiQm91bmRzICkgKSByZXR1cm4gZmFsc2U7XG5cblx0XHRhYWJiQm91bmRzLm1pbiA9IG1pbi55O1xuXHRcdGFhYmJCb3VuZHMubWF4ID0gbWF4Lnk7XG5cdFx0aWYgKCBhbGlnbmVkU2F0Qm91bmRzWyAxIF0uaXNTZXBhcmF0ZWQoIGFhYmJCb3VuZHMgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdGFhYmJCb3VuZHMubWluID0gbWluLno7XG5cdFx0YWFiYkJvdW5kcy5tYXggPSBtYXguejtcblx0XHRpZiAoIGFsaWduZWRTYXRCb3VuZHNbIDIgXS5pc1NlcGFyYXRlZCggYWFiYkJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgYXhpcyA9IHNhdEF4ZXNbIGkgXTtcblx0XHRcdGNvbnN0IHNiID0gc2F0Qm91bmRzWyBpIF07XG5cdFx0XHRhYWJiQm91bmRzLnNldEZyb21Cb3goIGF4aXMsIGJveCApO1xuXHRcdFx0aWYgKCBzYi5pc1NlcGFyYXRlZCggYWFiYkJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHRydWU7XG5cblx0fTtcblxufSApKCk7XG5cbi8qKlxuICogUmV0dXJucyB0cnVlIGlmIGludGVyc2VjdGluZyB3aXRoIHRoZSBwcm92aWRlZCB0cmlhbmdsZS5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtUcmlhbmdsZX0gdHJpYW5nbGVcbiAqIEByZXR1cm5zIHtib29sZWFufVxuICovXG5PcmllbnRlZEJveC5wcm90b3R5cGUuaW50ZXJzZWN0c1RyaWFuZ2xlID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Y29uc3Qgc2FUcmkgPSAvKiBAX19QVVJFX18gKi8gbmV3IEV4dGVuZGVkVHJpYW5nbGUoKTtcblx0Y29uc3QgcG9pbnRzQXJyID0gLyogQF9fUFVSRV9fICovIG5ldyBBcnJheSggMyApO1xuXHRjb25zdCBjYWNoZWRTYXRCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCk7XG5cdGNvbnN0IGNhY2hlZFNhdEJvdW5kczIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCk7XG5cdGNvbnN0IGNhY2hlZEF4aXMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0cmV0dXJuIGZ1bmN0aW9uIGludGVyc2VjdHNUcmlhbmdsZSggdHJpYW5nbGUgKSB7XG5cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHRpZiAoICEgdHJpYW5nbGUuaXNFeHRlbmRlZFRyaWFuZ2xlICkge1xuXG5cdFx0XHRzYVRyaS5jb3B5KCB0cmlhbmdsZSApO1xuXHRcdFx0c2FUcmkudXBkYXRlKCk7XG5cdFx0XHR0cmlhbmdsZSA9IHNhVHJpO1xuXG5cdFx0fSBlbHNlIGlmICggdHJpYW5nbGUubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRyaWFuZ2xlLnVwZGF0ZSgpO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3Qgc2F0Qm91bmRzID0gdGhpcy5zYXRCb3VuZHM7XG5cdFx0Y29uc3Qgc2F0QXhlcyA9IHRoaXMuc2F0QXhlcztcblxuXHRcdHBvaW50c0FyclsgMCBdID0gdHJpYW5nbGUuYTtcblx0XHRwb2ludHNBcnJbIDEgXSA9IHRyaWFuZ2xlLmI7XG5cdFx0cG9pbnRzQXJyWyAyIF0gPSB0cmlhbmdsZS5jO1xuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3Qgc2IgPSBzYXRCb3VuZHNbIGkgXTtcblx0XHRcdGNvbnN0IHNhID0gc2F0QXhlc1sgaSBdO1xuXHRcdFx0Y2FjaGVkU2F0Qm91bmRzLnNldEZyb21Qb2ludHMoIHNhLCBwb2ludHNBcnIgKTtcblx0XHRcdGlmICggc2IuaXNTZXBhcmF0ZWQoIGNhY2hlZFNhdEJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgdHJpU2F0Qm91bmRzID0gdHJpYW5nbGUuc2F0Qm91bmRzO1xuXHRcdGNvbnN0IHRyaVNhdEF4ZXMgPSB0cmlhbmdsZS5zYXRBeGVzO1xuXHRcdGNvbnN0IHBvaW50cyA9IHRoaXMucG9pbnRzO1xuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IHNiID0gdHJpU2F0Qm91bmRzWyBpIF07XG5cdFx0XHRjb25zdCBzYSA9IHRyaVNhdEF4ZXNbIGkgXTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBzYSwgcG9pbnRzICk7XG5cdFx0XHRpZiAoIHNiLmlzU2VwYXJhdGVkKCBjYWNoZWRTYXRCb3VuZHMgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHRcdC8vIGNoZWNrIGNyb3NzZWQgYXhlc1xuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IHNhMSA9IHNhdEF4ZXNbIGkgXTtcblx0XHRcdGZvciAoIGxldCBpMiA9IDA7IGkyIDwgNDsgaTIgKysgKSB7XG5cblx0XHRcdFx0Y29uc3Qgc2EyID0gdHJpU2F0QXhlc1sgaTIgXTtcblx0XHRcdFx0Y2FjaGVkQXhpcy5jcm9zc1ZlY3RvcnMoIHNhMSwgc2EyICk7XG5cdFx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBjYWNoZWRBeGlzLCBwb2ludHNBcnIgKTtcblx0XHRcdFx0Y2FjaGVkU2F0Qm91bmRzMi5zZXRGcm9tUG9pbnRzKCBjYWNoZWRBeGlzLCBwb2ludHMgKTtcblx0XHRcdFx0aWYgKCBjYWNoZWRTYXRCb3VuZHMuaXNTZXBhcmF0ZWQoIGNhY2hlZFNhdEJvdW5kczIgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHRydWU7XG5cblx0fTtcblxufSApKCk7XG5cbi8qKlxuICogUmV0dXJucyB0aGUgZGlzdGFuY2UgdG8gdGhlIHByb3ZpZGVkIHBvaW50LiBTZXRzIGB0YXJnZXRgIHRvIHRoZSBjbG9zZXN0IHBvaW50IG9uIHRoZSBzdXJmYWNlXG4gKiBvZiB0aGUgYm94IGlmIHByb3ZpZGVkLlxuICogQGZ1bmN0aW9uXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IHBvaW50XG4gKiBAcGFyYW0ge1ZlY3RvcjN9IHRhcmdldFxuICogQHJldHVybnMge251bWJlcn1cbiAqL1xuT3JpZW50ZWRCb3gucHJvdG90eXBlLmNsb3Nlc3RQb2ludFRvUG9pbnQgPSAoIGZ1bmN0aW9uICgpIHtcblxuXHRyZXR1cm4gZnVuY3Rpb24gY2xvc2VzdFBvaW50VG9Qb2ludCggcG9pbnQsIHRhcmdldDEgKSB7XG5cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHR0YXJnZXQxXG5cdFx0XHQuY29weSggcG9pbnQgKVxuXHRcdFx0LmFwcGx5TWF0cml4NCggdGhpcy5pbnZNYXRyaXggKVxuXHRcdFx0LmNsYW1wKCB0aGlzLm1pbiwgdGhpcy5tYXggKVxuXHRcdFx0LmFwcGx5TWF0cml4NCggdGhpcy5tYXRyaXggKTtcblxuXHRcdHJldHVybiB0YXJnZXQxO1xuXG5cdH07XG5cbn0gKSgpO1xuXG4vKipcbiAqIFJldHVybnMgdGhlIGRpc3RhbmNlIHRvIHRoZSBwcm92aWRlZCBwb2ludC5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtWZWN0b3IzfSBwb2ludFxuICogQHJldHVybnMge251bWJlcn1cbiAqL1xuT3JpZW50ZWRCb3gucHJvdG90eXBlLmRpc3RhbmNlVG9Qb2ludCA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IHRhcmdldCA9IG5ldyBWZWN0b3IzKCk7XG5cdHJldHVybiBmdW5jdGlvbiBkaXN0YW5jZVRvUG9pbnQoIHBvaW50ICkge1xuXG5cdFx0dGhpcy5jbG9zZXN0UG9pbnRUb1BvaW50KCBwb2ludCwgdGFyZ2V0ICk7XG5cdFx0cmV0dXJuIHBvaW50LmRpc3RhbmNlVG8oIHRhcmdldCApO1xuXG5cdH07XG5cbn0gKSgpO1xuXG4vKipcbiAqIFJldHVybnMgdGhlIGRpc3RhbmNlIHRvIHRoZSBwcm92aWRlZCBib3guIGB0aHJlc2hvbGRgIGlzIGFuIG9wdGlvbmFsIGRpc3RhbmNlIHRvIHJldHVybiBlYXJseVxuICogaWYgdGhlIGRpc3RhbmNlIGlzIGZvdW5kIHRvIGJlIHdpdGhpbiBpdC4gYHRhcmdldDFgIGFuZCBgdGFyZ2V0MmAgYXJlIHNldCB0byB0aGUgcG9pbnRzIG9uIHRoZVxuICogc3VyZmFjZSBvZiB0aGlzIGJveCBhbmQgdGhlIGBib3hgIGFyZ3VtZW50IHJlc3BlY3RpdmVseS5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtCb3gzfSBib3hcbiAqIEBwYXJhbSB7bnVtYmVyfSBbdGhyZXNob2xkPTBdXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IFt0YXJnZXQxXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbdGFyZ2V0Ml1cbiAqIEByZXR1cm5zIHtudW1iZXJ9XG4gKi9cbk9yaWVudGVkQm94LnByb3RvdHlwZS5kaXN0YW5jZVRvQm94ID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Y29uc3QgeHl6RmllbGRzID0gWyAneCcsICd5JywgJ3onIF07XG5cdGNvbnN0IHNlZ21lbnRzMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgQXJyYXkoIDEyICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IExpbmUzKCkgKTtcblx0Y29uc3Qgc2VnbWVudHMyID0gLyogQF9fUFVSRV9fICovIG5ldyBBcnJheSggMTIgKS5maWxsKCkubWFwKCAoKSA9PiBuZXcgTGluZTMoKSApO1xuXG5cdGNvbnN0IHBvaW50MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBwb2ludDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblxuXHQvLyBlYXJseSBvdXQgaWYgd2UgZmluZCBhIHZhbHVlIGJlbG93IHRocmVzaG9sZFxuXHRyZXR1cm4gZnVuY3Rpb24gZGlzdGFuY2VUb0JveCggYm94LCB0aHJlc2hvbGQgPSAwLCB0YXJnZXQxID0gbnVsbCwgdGFyZ2V0MiA9IG51bGwgKSB7XG5cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHRpZiAoIHRoaXMuaW50ZXJzZWN0c0JveCggYm94ICkgKSB7XG5cblx0XHRcdGlmICggdGFyZ2V0MSB8fCB0YXJnZXQyICkge1xuXG5cdFx0XHRcdGJveC5nZXRDZW50ZXIoIHBvaW50MiApO1xuXHRcdFx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50MiwgcG9pbnQxICk7XG5cdFx0XHRcdGJveC5jbG9zZXN0UG9pbnRUb1BvaW50KCBwb2ludDEsIHBvaW50MiApO1xuXG5cdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRcdGlmICggdGFyZ2V0MiApIHRhcmdldDIuY29weSggcG9pbnQyICk7XG5cblx0XHRcdH1cblxuXHRcdFx0cmV0dXJuIDA7XG5cblx0XHR9XG5cblx0XHRjb25zdCB0aHJlc2hvbGQyID0gdGhyZXNob2xkICogdGhyZXNob2xkO1xuXHRcdGNvbnN0IG1pbiA9IGJveC5taW47XG5cdFx0Y29uc3QgbWF4ID0gYm94Lm1heDtcblx0XHRjb25zdCBwb2ludHMgPSB0aGlzLnBvaW50cztcblxuXG5cdFx0Ly8gaXRlcmF0ZSBvdmVyIGV2ZXJ5IGVkZ2UgYW5kIGNvbXBhcmUgZGlzdGFuY2VzXG5cdFx0bGV0IGNsb3Nlc3REaXN0YW5jZVNxID0gSW5maW5pdHk7XG5cblx0XHQvLyBjaGVjayBvdmVyIGFsbCB0aGVzZSBwb2ludHNcblx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCA4OyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBwID0gcG9pbnRzWyBpIF07XG5cdFx0XHRwb2ludDIuY29weSggcCApLmNsYW1wKCBtaW4sIG1heCApO1xuXG5cdFx0XHRjb25zdCBkaXN0ID0gcC5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQyICk7XG5cdFx0XHRpZiAoIGRpc3QgPCBjbG9zZXN0RGlzdGFuY2VTcSApIHtcblxuXHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3Q7XG5cdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcCApO1xuXHRcdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHBvaW50MiApO1xuXG5cdFx0XHRcdGlmICggZGlzdCA8IHRocmVzaG9sZDIgKSByZXR1cm4gTWF0aC5zcXJ0KCBkaXN0ICk7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdC8vIGdlbmVyYXRlIGFuZCBjaGVjayBhbGwgbGluZSBzZWdtZW50IGRpc3RhbmNlc1xuXHRcdGxldCBjb3VudCA9IDA7XG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Zm9yICggbGV0IGkxID0gMDsgaTEgPD0gMTsgaTEgKysgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IGkyID0gMDsgaTIgPD0gMTsgaTIgKysgKSB7XG5cblx0XHRcdFx0XHRjb25zdCBuZXh0SW5kZXggPSAoIGkgKyAxICkgJSAzO1xuXHRcdFx0XHRcdGNvbnN0IG5leHRJbmRleDIgPSAoIGkgKyAyICkgJSAzO1xuXG5cdFx0XHRcdFx0Ly8gZ2V0IG9iYiBsaW5lIHNlZ21lbnRzXG5cdFx0XHRcdFx0Y29uc3QgaW5kZXggPSBpMSA8PCBuZXh0SW5kZXggfCBpMiA8PCBuZXh0SW5kZXgyO1xuXHRcdFx0XHRcdGNvbnN0IGluZGV4MiA9IDEgPDwgaSB8IGkxIDw8IG5leHRJbmRleCB8IGkyIDw8IG5leHRJbmRleDI7XG5cdFx0XHRcdFx0Y29uc3QgcDEgPSBwb2ludHNbIGluZGV4IF07XG5cdFx0XHRcdFx0Y29uc3QgcDIgPSBwb2ludHNbIGluZGV4MiBdO1xuXHRcdFx0XHRcdGNvbnN0IGxpbmUxID0gc2VnbWVudHMxWyBjb3VudCBdO1xuXHRcdFx0XHRcdGxpbmUxLnNldCggcDEsIHAyICk7XG5cblxuXHRcdFx0XHRcdC8vIGdldCBhYWJiIGxpbmUgc2VnbWVudHNcblx0XHRcdFx0XHRjb25zdCBmMSA9IHh5ekZpZWxkc1sgaSBdO1xuXHRcdFx0XHRcdGNvbnN0IGYyID0geHl6RmllbGRzWyBuZXh0SW5kZXggXTtcblx0XHRcdFx0XHRjb25zdCBmMyA9IHh5ekZpZWxkc1sgbmV4dEluZGV4MiBdO1xuXHRcdFx0XHRcdGNvbnN0IGxpbmUyID0gc2VnbWVudHMyWyBjb3VudCBdO1xuXHRcdFx0XHRcdGNvbnN0IHN0YXJ0ID0gbGluZTIuc3RhcnQ7XG5cdFx0XHRcdFx0Y29uc3QgZW5kID0gbGluZTIuZW5kO1xuXG5cdFx0XHRcdFx0c3RhcnRbIGYxIF0gPSBtaW5bIGYxIF07XG5cdFx0XHRcdFx0c3RhcnRbIGYyIF0gPSBpMSA/IG1pblsgZjIgXSA6IG1heFsgZjIgXTtcblx0XHRcdFx0XHRzdGFydFsgZjMgXSA9IGkyID8gbWluWyBmMyBdIDogbWF4WyBmMyBdO1xuXG5cdFx0XHRcdFx0ZW5kWyBmMSBdID0gbWF4WyBmMSBdO1xuXHRcdFx0XHRcdGVuZFsgZjIgXSA9IGkxID8gbWluWyBmMiBdIDogbWF4WyBmMiBdO1xuXHRcdFx0XHRcdGVuZFsgZjMgXSA9IGkyID8gbWluWyBmMyBdIDogbWF4WyBmMyBdO1xuXG5cdFx0XHRcdFx0Y291bnQgKys7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyBjaGVjayBhbGwgdGhlIG90aGVyIGJveGVzIHBvaW50XG5cdFx0Zm9yICggbGV0IHggPSAwOyB4IDw9IDE7IHggKysgKSB7XG5cblx0XHRcdGZvciAoIGxldCB5ID0gMDsgeSA8PSAxOyB5ICsrICkge1xuXG5cdFx0XHRcdGZvciAoIGxldCB6ID0gMDsgeiA8PSAxOyB6ICsrICkge1xuXG5cdFx0XHRcdFx0cG9pbnQyLnggPSB4ID8gbWF4LnggOiBtaW4ueDtcblx0XHRcdFx0XHRwb2ludDIueSA9IHkgPyBtYXgueSA6IG1pbi55O1xuXHRcdFx0XHRcdHBvaW50Mi56ID0geiA/IG1heC56IDogbWluLno7XG5cblx0XHRcdFx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50MiwgcG9pbnQxICk7XG5cdFx0XHRcdFx0Y29uc3QgZGlzdCA9IHBvaW50Mi5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQxICk7XG5cdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlU3EgKSB7XG5cblx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVNxID0gZGlzdDtcblx0XHRcdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRcdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHBvaW50MiApO1xuXG5cdFx0XHRcdFx0XHRpZiAoIGRpc3QgPCB0aHJlc2hvbGQyICkgcmV0dXJuIE1hdGguc3FydCggZGlzdCApO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMTI7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IGwxID0gc2VnbWVudHMxWyBpIF07XG5cdFx0XHRmb3IgKCBsZXQgaTIgPSAwOyBpMiA8IDEyOyBpMiArKyApIHtcblxuXHRcdFx0XHRjb25zdCBsMiA9IHNlZ21lbnRzMlsgaTIgXTtcblx0XHRcdFx0Y2xvc2VzdFBvaW50c1NlZ21lbnRUb1NlZ21lbnQoIGwxLCBsMiwgcG9pbnQxLCBwb2ludDIgKTtcblx0XHRcdFx0Y29uc3QgZGlzdCA9IHBvaW50MS5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQyICk7XG5cdFx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0O1xuXHRcdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRcdFx0aWYgKCB0YXJnZXQyICkgdGFyZ2V0Mi5jb3B5KCBwb2ludDIgKTtcblxuXHRcdFx0XHRcdGlmICggZGlzdCA8IHRocmVzaG9sZDIgKSByZXR1cm4gTWF0aC5zcXJ0KCBkaXN0ICk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gTWF0aC5zcXJ0KCBjbG9zZXN0RGlzdGFuY2VTcSApO1xuXG5cdH07XG5cbn0gKSgpO1xuIiwgImltcG9ydCB7IFZlY3RvcjMgfSBmcm9tICd0aHJlZSc7XG5cbmV4cG9ydCBjbGFzcyBTZXBhcmF0aW5nQXhpc0JvdW5kcyB7XG5cblx0Y29uc3RydWN0b3IoKSB7XG5cblx0XHR0aGlzLm1pbiA9IEluZmluaXR5O1xuXHRcdHRoaXMubWF4ID0gLSBJbmZpbml0eTtcblxuXHR9XG5cblx0c2V0RnJvbVBvaW50c0ZpZWxkKCBwb2ludHMsIGZpZWxkICkge1xuXG5cdFx0bGV0IG1pbiA9IEluZmluaXR5O1xuXHRcdGxldCBtYXggPSAtIEluZmluaXR5O1xuXHRcdGZvciAoIGxldCBpID0gMCwgbCA9IHBvaW50cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBwID0gcG9pbnRzWyBpIF07XG5cdFx0XHRjb25zdCB2YWwgPSBwWyBmaWVsZCBdO1xuXHRcdFx0bWluID0gdmFsIDwgbWluID8gdmFsIDogbWluO1xuXHRcdFx0bWF4ID0gdmFsID4gbWF4ID8gdmFsIDogbWF4O1xuXG5cdFx0fVxuXG5cdFx0dGhpcy5taW4gPSBtaW47XG5cdFx0dGhpcy5tYXggPSBtYXg7XG5cblx0fVxuXG5cdHNldEZyb21Qb2ludHMoIGF4aXMsIHBvaW50cyApIHtcblxuXHRcdGxldCBtaW4gPSBJbmZpbml0eTtcblx0XHRsZXQgbWF4ID0gLSBJbmZpbml0eTtcblx0XHRmb3IgKCBsZXQgaSA9IDAsIGwgPSBwb2ludHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgcCA9IHBvaW50c1sgaSBdO1xuXHRcdFx0Y29uc3QgdmFsID0gYXhpcy5kb3QoIHAgKTtcblx0XHRcdG1pbiA9IHZhbCA8IG1pbiA/IHZhbCA6IG1pbjtcblx0XHRcdG1heCA9IHZhbCA+IG1heCA/IHZhbCA6IG1heDtcblxuXHRcdH1cblxuXHRcdHRoaXMubWluID0gbWluO1xuXHRcdHRoaXMubWF4ID0gbWF4O1xuXG5cdH1cblxuXHRpc1NlcGFyYXRlZCggb3RoZXIgKSB7XG5cblx0XHRyZXR1cm4gdGhpcy5taW4gPiBvdGhlci5tYXggfHwgb3RoZXIubWluID4gdGhpcy5tYXg7XG5cblx0fVxuXG59XG5cblNlcGFyYXRpbmdBeGlzQm91bmRzLnByb3RvdHlwZS5zZXRGcm9tQm94ID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Y29uc3QgcCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gc2V0RnJvbUJveCggYXhpcywgYm94ICkge1xuXG5cdFx0Y29uc3QgYm94TWluID0gYm94Lm1pbjtcblx0XHRjb25zdCBib3hNYXggPSBib3gubWF4O1xuXHRcdGxldCBtaW4gPSBJbmZpbml0eTtcblx0XHRsZXQgbWF4ID0gLSBJbmZpbml0eTtcblx0XHRmb3IgKCBsZXQgeCA9IDA7IHggPD0gMTsgeCArKyApIHtcblxuXHRcdFx0Zm9yICggbGV0IHkgPSAwOyB5IDw9IDE7IHkgKysgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IHogPSAwOyB6IDw9IDE7IHogKysgKSB7XG5cblx0XHRcdFx0XHRwLnggPSBib3hNaW4ueCAqIHggKyBib3hNYXgueCAqICggMSAtIHggKTtcblx0XHRcdFx0XHRwLnkgPSBib3hNaW4ueSAqIHkgKyBib3hNYXgueSAqICggMSAtIHkgKTtcblx0XHRcdFx0XHRwLnogPSBib3hNaW4ueiAqIHogKyBib3hNYXgueiAqICggMSAtIHogKTtcblxuXHRcdFx0XHRcdGNvbnN0IHZhbCA9IGF4aXMuZG90KCBwICk7XG5cdFx0XHRcdFx0bWluID0gTWF0aC5taW4oIHZhbCwgbWluICk7XG5cdFx0XHRcdFx0bWF4ID0gTWF0aC5tYXgoIHZhbCwgbWF4ICk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHR0aGlzLm1pbiA9IG1pbjtcblx0XHR0aGlzLm1heCA9IG1heDtcblxuXHR9O1xuXG59ICkoKTtcblxuZXhwb3J0IGNvbnN0IGFyZUludGVyc2VjdGluZyA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IGNhY2hlU2F0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gYXJlSW50ZXJzZWN0aW5nKCBzaGFwZTEsIHNoYXBlMiApIHtcblxuXHRcdGNvbnN0IHBvaW50czEgPSBzaGFwZTEucG9pbnRzO1xuXHRcdGNvbnN0IHNhdEF4ZXMxID0gc2hhcGUxLnNhdEF4ZXM7XG5cdFx0Y29uc3Qgc2F0Qm91bmRzMSA9IHNoYXBlMS5zYXRCb3VuZHM7XG5cblx0XHRjb25zdCBwb2ludHMyID0gc2hhcGUyLnBvaW50cztcblx0XHRjb25zdCBzYXRBeGVzMiA9IHNoYXBlMi5zYXRBeGVzO1xuXHRcdGNvbnN0IHNhdEJvdW5kczIgPSBzaGFwZTIuc2F0Qm91bmRzO1xuXG5cdFx0Ly8gY2hlY2sgYXhlcyBvZiB0aGUgZmlyc3Qgc2hhcGVcblx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCAzOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBzYiA9IHNhdEJvdW5kczFbIGkgXTtcblx0XHRcdGNvbnN0IHNhID0gc2F0QXhlczFbIGkgXTtcblx0XHRcdGNhY2hlU2F0Qm91bmRzLnNldEZyb21Qb2ludHMoIHNhLCBwb2ludHMyICk7XG5cdFx0XHRpZiAoIHNiLmlzU2VwYXJhdGVkKCBjYWNoZVNhdEJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0Ly8gY2hlY2sgYXhlcyBvZiB0aGUgc2Vjb25kIHNoYXBlXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3Qgc2IgPSBzYXRCb3VuZHMyWyBpIF07XG5cdFx0XHRjb25zdCBzYSA9IHNhdEF4ZXMyWyBpIF07XG5cdFx0XHRjYWNoZVNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBzYSwgcG9pbnRzMSApO1xuXHRcdFx0aWYgKCBzYi5pc1NlcGFyYXRlZCggY2FjaGVTYXRCb3VuZHMgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHR9O1xuXG59ICkoKTtcbiIsICIvKiogQGltcG9ydCB7IFNwaGVyZSB9IGZyb20gJ3RocmVlJyAqL1xuaW1wb3J0IHsgVHJpYW5nbGUsIFZlY3RvcjMsIFZlY3RvcjIsIExpbmUzLCBQbGFuZSB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IFNlcGFyYXRpbmdBeGlzQm91bmRzIH0gZnJvbSAnLi9TZXBhcmF0aW5nQXhpc0JvdW5kcy5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRzU2VnbWVudFRvU2VnbWVudCwgc3BoZXJlSW50ZXJzZWN0VHJpYW5nbGUgfSBmcm9tICcuL01hdGhVdGlsaXRpZXMuanMnO1xuXG5jb25zdCBjb21wb25lbnRLZXlzID0gWyAneCcsICd5JywgJ3onIF07XG5jb25zdCBaRVJPX0VQU0lMT04gPSAxZS0xNTtcbmNvbnN0IFpFUk9fRVBTSUxPTl9TUVIgPSBaRVJPX0VQU0lMT04gKiBaRVJPX0VQU0lMT047XG5mdW5jdGlvbiBpc05lYXJaZXJvKCB2YWx1ZSApIHtcblxuXHRyZXR1cm4gTWF0aC5hYnMoIHZhbHVlICkgPCBaRVJPX0VQU0lMT047XG5cbn1cblxuLyoqXG4gKiBBbiBleHRlbmRlZCB2ZXJzaW9uIG9mIHRocmVlLmpzJyBUcmlhbmdsZSBjbGFzcy4gQSB2YXJpZXR5IG9mIGRlcml2YXRpdmUgdmFsdWVzIGFyZSBjYWNoZWQgb25cbiAqIHRoZSBvYmplY3QgdG8gYWNjZWxlcmF0ZSB0aGUgaW50ZXJzZWN0aW9uIGZ1bmN0aW9ucy4gYC5uZWVkc1VwZGF0ZWAgbXVzdCBiZSBzZXQgdG8gdHJ1ZSB3aGVuXG4gKiBtb2RpZnlpbmcgdGhlIHRyaWFuZ2xlIHBhcmFtZXRlcnMuXG4gKiBAZXh0ZW5kcyBUcmlhbmdsZVxuICovXG5leHBvcnQgY2xhc3MgRXh0ZW5kZWRUcmlhbmdsZSBleHRlbmRzIFRyaWFuZ2xlIHtcblxuXHRjb25zdHJ1Y3RvciggLi4uYXJncyApIHtcblxuXHRcdHN1cGVyKCAuLi5hcmdzICk7XG5cblx0XHR0aGlzLmlzRXh0ZW5kZWRUcmlhbmdsZSA9IHRydWU7XG5cdFx0dGhpcy5zYXRBeGVzID0gbmV3IEFycmF5KCA0ICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFZlY3RvcjMoKSApO1xuXHRcdHRoaXMuc2F0Qm91bmRzID0gbmV3IEFycmF5KCA0ICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCkgKTtcblx0XHR0aGlzLnBvaW50cyA9IFsgdGhpcy5hLCB0aGlzLmIsIHRoaXMuYyBdO1xuXHRcdHRoaXMucGxhbmUgPSBuZXcgUGxhbmUoKTtcblx0XHR0aGlzLmlzRGVnZW5lcmF0ZUludG9TZWdtZW50ID0gZmFsc2U7XG5cdFx0dGhpcy5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgPSBmYWxzZTtcblx0XHR0aGlzLmRlZ2VuZXJhdGVTZWdtZW50ID0gbmV3IExpbmUzKCk7XG5cblx0XHQvKipcblx0XHQgKiBJbmRpY2F0ZXMgdGhhdCB0aGUgdHJpYW5nbGUgZmllbGRzIGhhdmUgY2hhbmdlZCBzbyBjYWNoZWQgdmFyaWFibGVzIHRvIGFjY2VsZXJhdGUgb3RoZXJcblx0XHQgKiBmdW5jdGlvbiBleGVjdXRpb24gY2FuIGJlIHVwZGF0ZWQuIE11c3QgYmUgc2V0IHRvIHRydWUgYWZ0ZXIgbW9kaWZ5aW5nIHRoZSB0cmlhbmdsZVxuXHRcdCAqIGBhYCwgYGJgLCBgY2AgZmllbGRzLlxuXHRcdCAqIEB0eXBlIHtib29sZWFufVxuXHRcdCAqL1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdH1cblxuXHQvKipcblx0ICogUmV0dXJucyB3aGV0aGVyIHRoZSB0cmlhbmdsZSBpbnRlcnNlY3RzIHRoZSBnaXZlbiBzcGhlcmUuXG5cdCAqIEBwYXJhbSB7U3BoZXJlfSBzcGhlcmVcblx0ICogQHJldHVybnMge2Jvb2xlYW59XG5cdCAqL1xuXHRpbnRlcnNlY3RzU3BoZXJlKCBzcGhlcmUgKSB7XG5cblx0XHRyZXR1cm4gc3BoZXJlSW50ZXJzZWN0VHJpYW5nbGUoIHNwaGVyZSwgdGhpcyApO1xuXG5cdH1cblxuXHR1cGRhdGUoKSB7XG5cblx0XHRjb25zdCBhID0gdGhpcy5hO1xuXHRcdGNvbnN0IGIgPSB0aGlzLmI7XG5cdFx0Y29uc3QgYyA9IHRoaXMuYztcblx0XHRjb25zdCBwb2ludHMgPSB0aGlzLnBvaW50cztcblxuXHRcdGNvbnN0IHNhdEF4ZXMgPSB0aGlzLnNhdEF4ZXM7XG5cdFx0Y29uc3Qgc2F0Qm91bmRzID0gdGhpcy5zYXRCb3VuZHM7XG5cblx0XHRjb25zdCBheGlzMCA9IHNhdEF4ZXNbIDAgXTtcblx0XHRjb25zdCBzYWIwID0gc2F0Qm91bmRzWyAwIF07XG5cdFx0dGhpcy5nZXROb3JtYWwoIGF4aXMwICk7XG5cdFx0c2FiMC5zZXRGcm9tUG9pbnRzKCBheGlzMCwgcG9pbnRzICk7XG5cblx0XHRjb25zdCBheGlzMSA9IHNhdEF4ZXNbIDEgXTtcblx0XHRjb25zdCBzYWIxID0gc2F0Qm91bmRzWyAxIF07XG5cdFx0YXhpczEuc3ViVmVjdG9ycyggYSwgYiApO1xuXHRcdHNhYjEuc2V0RnJvbVBvaW50cyggYXhpczEsIHBvaW50cyApO1xuXG5cdFx0Y29uc3QgYXhpczIgPSBzYXRBeGVzWyAyIF07XG5cdFx0Y29uc3Qgc2FiMiA9IHNhdEJvdW5kc1sgMiBdO1xuXHRcdGF4aXMyLnN1YlZlY3RvcnMoIGIsIGMgKTtcblx0XHRzYWIyLnNldEZyb21Qb2ludHMoIGF4aXMyLCBwb2ludHMgKTtcblxuXHRcdGNvbnN0IGF4aXMzID0gc2F0QXhlc1sgMyBdO1xuXHRcdGNvbnN0IHNhYjMgPSBzYXRCb3VuZHNbIDMgXTtcblx0XHRheGlzMy5zdWJWZWN0b3JzKCBjLCBhICk7XG5cdFx0c2FiMy5zZXRGcm9tUG9pbnRzKCBheGlzMywgcG9pbnRzICk7XG5cblx0XHRjb25zdCBsZW5ndGhBQiA9IGF4aXMxLmxlbmd0aCgpO1xuXHRcdGNvbnN0IGxlbmd0aEJDID0gYXhpczIubGVuZ3RoKCk7XG5cdFx0Y29uc3QgbGVuZ3RoQ0EgPSBheGlzMy5sZW5ndGgoKTtcblxuXHRcdHRoaXMuaXNEZWdlbmVyYXRlSW50b1BvaW50ID0gZmFsc2U7XG5cdFx0dGhpcy5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCA9IGZhbHNlO1xuXG5cdFx0aWYgKCBsZW5ndGhBQiA8IFpFUk9fRVBTSUxPTiApIHtcblxuXHRcdFx0aWYgKCBsZW5ndGhCQyA8IFpFUk9fRVBTSUxPTiB8fCBsZW5ndGhDQSA8IFpFUk9fRVBTSUxPTiApIHtcblxuXHRcdFx0XHR0aGlzLmlzRGVnZW5lcmF0ZUludG9Qb2ludCA9IHRydWU7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0dGhpcy5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCA9IHRydWU7XG5cdFx0XHRcdHRoaXMuZGVnZW5lcmF0ZVNlZ21lbnQuc3RhcnQuY29weSggYSApO1xuXHRcdFx0XHR0aGlzLmRlZ2VuZXJhdGVTZWdtZW50LmVuZC5jb3B5KCBjICk7XG5cblx0XHRcdH1cblxuXHRcdH0gZWxzZSBpZiAoIGxlbmd0aEJDIDwgWkVST19FUFNJTE9OICkge1xuXG5cdFx0XHRpZiAoIGxlbmd0aENBIDwgWkVST19FUFNJTE9OICkge1xuXG5cdFx0XHRcdHRoaXMuaXNEZWdlbmVyYXRlSW50b1BvaW50ID0gdHJ1ZTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHR0aGlzLmlzRGVnZW5lcmF0ZUludG9TZWdtZW50ID0gdHJ1ZTtcblx0XHRcdFx0dGhpcy5kZWdlbmVyYXRlU2VnbWVudC5zdGFydC5jb3B5KCBiICk7XG5cdFx0XHRcdHRoaXMuZGVnZW5lcmF0ZVNlZ21lbnQuZW5kLmNvcHkoIGEgKTtcblxuXHRcdFx0fVxuXG5cdFx0fSBlbHNlIGlmICggbGVuZ3RoQ0EgPCBaRVJPX0VQU0lMT04gKSB7XG5cblx0XHRcdHRoaXMuaXNEZWdlbmVyYXRlSW50b1NlZ21lbnQgPSB0cnVlO1xuXHRcdFx0dGhpcy5kZWdlbmVyYXRlU2VnbWVudC5zdGFydC5jb3B5KCBjICk7XG5cdFx0XHR0aGlzLmRlZ2VuZXJhdGVTZWdtZW50LmVuZC5jb3B5KCBiICk7XG5cblx0XHR9XG5cblx0XHR0aGlzLnBsYW5lLnNldEZyb21Ob3JtYWxBbmRDb3BsYW5hclBvaW50KCBheGlzMCwgYSApO1xuXG5cdFx0dGhpcy5uZWVkc1VwZGF0ZSA9IGZhbHNlO1xuXG5cdH1cblxufVxuXG4vKipcbiAqIFJldHVybnMgdGhlIGRpc3RhbmNlIHRvIHRoZSBwcm92aWRlZCBsaW5lIHNlZ21lbnQuIGB0YXJnZXQxYCBhbmQgYHRhcmdldDJgIGFyZSBzZXQgdG8gdGhlXG4gKiBjbG9zZXN0IHBvaW50cyBvbiB0aGUgdHJpYW5nbGUgYW5kIHNlZ21lbnQgcmVzcGVjdGl2ZWx5LlxuICogQGZ1bmN0aW9uXG4gKiBAcGFyYW0ge0xpbmUzfSBzZWdtZW50XG4gKiBAcGFyYW0ge1ZlY3RvcjN9IFt0YXJnZXQxXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbdGFyZ2V0Ml1cbiAqIEByZXR1cm5zIHtudW1iZXJ9XG4gKi9cbkV4dGVuZGVkVHJpYW5nbGUucHJvdG90eXBlLmNsb3Nlc3RQb2ludFRvU2VnbWVudCA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IHBvaW50MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBwb2ludDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgZWRnZSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTGluZTMoKTtcblxuXHRyZXR1cm4gZnVuY3Rpb24gZGlzdGFuY2VUb1NlZ21lbnQoIHNlZ21lbnQsIHRhcmdldDEgPSBudWxsLCB0YXJnZXQyID0gbnVsbCApIHtcblxuXHRcdGlmICggdGhpcy5uZWVkc1VwZGF0ZSApIHtcblxuXHRcdFx0dGhpcy51cGRhdGUoKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IHsgc3RhcnQsIGVuZCB9ID0gc2VnbWVudDtcblx0XHRjb25zdCBwb2ludHMgPSB0aGlzLnBvaW50cztcblx0XHRsZXQgZGlzdFNxO1xuXHRcdGxldCBjbG9zZXN0RGlzdGFuY2VTcSA9IEluZmluaXR5O1xuXG5cdFx0Y29uc3Qgc3RhcnREaXN0ID0gdGhpcy5wbGFuZS5kaXN0YW5jZVRvUG9pbnQoIHN0YXJ0ICk7XG5cdFx0Y29uc3QgZW5kRGlzdCA9IHRoaXMucGxhbmUuZGlzdGFuY2VUb1BvaW50KCBlbmQgKTtcblx0XHRpZiAoXG5cdFx0XHRzdGFydERpc3QgKiBlbmREaXN0IDwgMCAmJlxuXHRcdFx0dGhpcy5wbGFuZS5pbnRlcnNlY3RMaW5lKCBzZWdtZW50LCBwb2ludDEgKSAhPT0gbnVsbCAmJlxuXHRcdFx0dGhpcy5jb250YWluc1BvaW50KCBwb2ludDEgKVxuXHRcdCkge1xuXG5cdFx0XHRpZiAoIHRhcmdldDEgKSB0YXJnZXQxLmNvcHkoIHBvaW50MSApO1xuXHRcdFx0aWYgKCB0YXJnZXQyICkgdGFyZ2V0Mi5jb3B5KCBwb2ludDEgKTtcblx0XHRcdHJldHVybiAwO1xuXG5cdFx0fVxuXG5cdFx0Ly8gY2hlY2sgdGhlIHRyaWFuZ2xlIGVkZ2VzXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgbmV4dGkgPSAoIGkgKyAxICkgJSAzO1xuXHRcdFx0ZWRnZS5zdGFydC5jb3B5KCBwb2ludHNbIGkgXSApO1xuXHRcdFx0ZWRnZS5lbmQuY29weSggcG9pbnRzWyBuZXh0aSBdICk7XG5cblx0XHRcdGNsb3Nlc3RQb2ludHNTZWdtZW50VG9TZWdtZW50KCBlZGdlLCBzZWdtZW50LCBwb2ludDEsIHBvaW50MiApO1xuXG5cdFx0XHRkaXN0U3EgPSBwb2ludDEuZGlzdGFuY2VUb1NxdWFyZWQoIHBvaW50MiApO1xuXHRcdFx0aWYgKCBkaXN0U3EgPCBjbG9zZXN0RGlzdGFuY2VTcSApIHtcblxuXHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3RTcTtcblx0XHRcdFx0aWYgKCB0YXJnZXQxICkgdGFyZ2V0MS5jb3B5KCBwb2ludDEgKTtcblx0XHRcdFx0aWYgKCB0YXJnZXQyICkgdGFyZ2V0Mi5jb3B5KCBwb2ludDIgKTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gY2hlY2sgZW5kIHBvaW50c1xuXHRcdHRoaXMuY2xvc2VzdFBvaW50VG9Qb2ludCggc3RhcnQsIHBvaW50MSApO1xuXHRcdGRpc3RTcSA9IHN0YXJ0LmRpc3RhbmNlVG9TcXVhcmVkKCBwb2ludDEgKTtcblx0XHRpZiAoIGRpc3RTcSA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3RTcTtcblx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHN0YXJ0ICk7XG5cblx0XHR9XG5cblx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIGVuZCwgcG9pbnQxICk7XG5cdFx0ZGlzdFNxID0gZW5kLmRpc3RhbmNlVG9TcXVhcmVkKCBwb2ludDEgKTtcblx0XHRpZiAoIGRpc3RTcSA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3RTcTtcblx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIGVuZCApO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIE1hdGguc3FydCggY2xvc2VzdERpc3RhbmNlU3EgKTtcblxuXHR9O1xuXG59ICkoKTtcblxuLyoqXG4gKiBSZXR1cm5zIHdoZXRoZXIgdGhlIHRyaWFuZ2xlcyBpbnRlcnNlY3QuIGB0YXJnZXRgIGlzIHNldCB0byB0aGUgbGluZSBzZWdtZW50IHJlcHJlc2VudGluZ1xuICogdGhlIGludGVyc2VjdGlvbi5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtUcmlhbmdsZX0gb3RoZXJcbiAqIEBwYXJhbSB7TGluZTN9IFt0YXJnZXRdXG4gKiBAcGFyYW0ge2Jvb2xlYW59IFtzdXBwcmVzc0xvZz1mYWxzZV1cbiAqIEByZXR1cm5zIHtib29sZWFufVxuICovXG5FeHRlbmRlZFRyaWFuZ2xlLnByb3RvdHlwZS5pbnRlcnNlY3RzVHJpYW5nbGUgPSAoIGZ1bmN0aW9uICgpIHtcblxuXHRjb25zdCBzYVRyaTIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEV4dGVuZGVkVHJpYW5nbGUoKTtcblx0Y29uc3QgY2FjaGVkU2F0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpO1xuXHRjb25zdCBjYWNoZWRTYXRCb3VuZHMyID0gLyogQF9fUFVSRV9fICovIG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpO1xuXHRjb25zdCB0bXBWZWMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgZGlyMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBkaXIyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHRlbXBEaXIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgZWRnZTEgPSAvKiBAX19QVVJFX18gKi8gbmV3IExpbmUzKCk7XG5cdGNvbnN0IGVkZ2UyID0gLyogQF9fUFVSRV9fICovIG5ldyBMaW5lMygpO1xuXHRjb25zdCB0ZW1wUG9pbnQgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgYm91bmRzMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMigpO1xuXHRjb25zdCBib3VuZHMyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5cblx0ZnVuY3Rpb24gY29wbGFuYXJJbnRlcnNlY3RzVHJpYW5nbGUoIHNlbGYsIG90aGVyLCB0YXJnZXQsIHN1cHByZXNzTG9nICkge1xuXG5cdFx0Ly8gUGVyZm9ybSBzZXBhcmF0aW5nIGF4aXMgaW50ZXJzZWN0aW9uIHRlc3Qgb25seSBmb3IgY29wbGFuYXIgdHJpYW5nbGVzXG5cdFx0Ly8gVGhlcmUgc2hvdWxkIGJlIGF0IGxlYXN0IG9uZSBub24tZGVnZW5lcmF0ZSB0cmlhbmdsZSB3aGVuIGNhbGxpbmcgdGhpc1xuXHRcdC8vIE90aGVyd2lzZSB3ZSB3b24ndCBrbm93IHRoZSBwbGFuZSBub3JtYWxcblx0XHRjb25zdCBwbGFuZU5vcm1hbCA9IHRtcFZlYztcblx0XHRpZiAoICEgc2VsZi5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgJiYgISBzZWxmLmlzRGVnZW5lcmF0ZUludG9TZWdtZW50ICkge1xuXG5cdFx0XHRwbGFuZU5vcm1hbC5jb3B5KCBzZWxmLnBsYW5lLm5vcm1hbCApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cGxhbmVOb3JtYWwuY29weSggb3RoZXIucGxhbmUubm9ybWFsICk7XG5cblx0XHR9XG5cblx0XHRjb25zdCBzYXRCb3VuZHMxID0gc2VsZi5zYXRCb3VuZHM7XG5cdFx0Y29uc3Qgc2F0QXhlczEgPSBzZWxmLnNhdEF4ZXM7XG5cdFx0Zm9yICggbGV0IGkgPSAxOyBpIDwgNDsgaSArKyApIHtcblxuXHRcdFx0Y29uc3Qgc2IgPSBzYXRCb3VuZHMxWyBpIF07XG5cdFx0XHRjb25zdCBzYSA9IHNhdEF4ZXMxWyBpIF07XG5cdFx0XHRjYWNoZWRTYXRCb3VuZHMuc2V0RnJvbVBvaW50cyggc2EsIG90aGVyLnBvaW50cyApO1xuXHRcdFx0aWYgKCBzYi5pc1NlcGFyYXRlZCggY2FjaGVkU2F0Qm91bmRzICkgKSByZXR1cm4gZmFsc2U7XG5cblx0XHRcdHRlbXBEaXIuY29weSggcGxhbmVOb3JtYWwgKS5jcm9zcyggc2EgKTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCB0ZW1wRGlyLCBzZWxmLnBvaW50cyApO1xuXHRcdFx0Y2FjaGVkU2F0Qm91bmRzMi5zZXRGcm9tUG9pbnRzKCB0ZW1wRGlyLCBvdGhlci5wb2ludHMgKTtcblx0XHRcdGlmICggY2FjaGVkU2F0Qm91bmRzLmlzU2VwYXJhdGVkKCBjYWNoZWRTYXRCb3VuZHMyICkgKSByZXR1cm4gZmFsc2U7XG5cblx0XHR9XG5cblx0XHRjb25zdCBzYXRCb3VuZHMyID0gb3RoZXIuc2F0Qm91bmRzO1xuXHRcdGNvbnN0IHNhdEF4ZXMyID0gb3RoZXIuc2F0QXhlcztcblx0XHRmb3IgKCBsZXQgaSA9IDE7IGkgPCA0OyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBzYiA9IHNhdEJvdW5kczJbIGkgXTtcblx0XHRcdGNvbnN0IHNhID0gc2F0QXhlczJbIGkgXTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBzYSwgc2VsZi5wb2ludHMgKTtcblx0XHRcdGlmICggc2IuaXNTZXBhcmF0ZWQoIGNhY2hlZFNhdEJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0XHR0ZW1wRGlyLmNyb3NzVmVjdG9ycyggcGxhbmVOb3JtYWwsIHNhICk7XG5cdFx0XHRjYWNoZWRTYXRCb3VuZHMuc2V0RnJvbVBvaW50cyggdGVtcERpciwgc2VsZi5wb2ludHMgKTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kczIuc2V0RnJvbVBvaW50cyggdGVtcERpciwgb3RoZXIucG9pbnRzICk7XG5cdFx0XHRpZiAoIGNhY2hlZFNhdEJvdW5kcy5pc1NlcGFyYXRlZCggY2FjaGVkU2F0Qm91bmRzMiApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdC8vIFRPRE8gZmluZCB0d28gcG9pbnRzIHRoYXQgaW50ZXJzZWN0IG9uIHRoZSBlZGdlcyBhbmQgbWFrZSB0aGF0IHRoZSByZXN1bHRcblx0XHRcdGlmICggISBzdXBwcmVzc0xvZyApIHtcblxuXHRcdFx0XHRjb25zb2xlLndhcm4oICdFeHRlbmRlZFRyaWFuZ2xlLmludGVyc2VjdHNUcmlhbmdsZTogVHJpYW5nbGVzIGFyZSBjb3BsYW5hciB3aGljaCBkb2VzIG5vdCBzdXBwb3J0IGFuIG91dHB1dCBlZGdlLiBTZXR0aW5nIGVkZ2UgdG8gMCwgMCwgMC4nICk7XG5cblx0XHRcdH1cblxuXHRcdFx0dGFyZ2V0LnN0YXJ0LnNldCggMCwgMCwgMCApO1xuXHRcdFx0dGFyZ2V0LmVuZC5zZXQoIDAsIDAsIDAgKTtcblxuXHRcdH1cblxuXHRcdHJldHVybiB0cnVlO1xuXG5cdH1cblxuXHRmdW5jdGlvbiBmaW5kU2luZ2xlQm91bmRzKCBhLCBiLCBjLCBhUHJvaiwgYlByb2osIGNQcm9qLCBhRGlzdCwgYkRpc3QsIGNEaXN0LCBib3VuZHMsIGVkZ2UgKSB7XG5cblx0XHRsZXQgdCA9IGFEaXN0IC8gKCBhRGlzdCAtIGJEaXN0ICk7XG5cdFx0Ym91bmRzLnggPSBhUHJvaiArICggYlByb2ogLSBhUHJvaiApICogdDtcblx0XHRlZGdlLnN0YXJ0LnN1YlZlY3RvcnMoIGIsIGEgKS5tdWx0aXBseVNjYWxhciggdCApLmFkZCggYSApO1xuXG5cdFx0dCA9IGFEaXN0IC8gKCBhRGlzdCAtIGNEaXN0ICk7XG5cdFx0Ym91bmRzLnkgPSBhUHJvaiArICggY1Byb2ogLSBhUHJvaiApICogdDtcblx0XHRlZGdlLmVuZC5zdWJWZWN0b3JzKCBjLCBhICkubXVsdGlwbHlTY2FsYXIoIHQgKS5hZGQoIGEgKTtcblxuXHR9XG5cblx0LyoqXG5cdCAqIENhbGN1bGF0ZXMgaW50ZXJzZWN0aW9uIHNlZ21lbnQgb2YgYSB0cmlhbmdsZSB3aXRoIGludGVyc2VjdGlvbiBsaW5lLlxuXHQgKiBJbnRlcnNlY3Rpb24gbGluZSBpcyBzbmFwcGVkIHRvIGl0cyBiaWdnZXN0IGNvbXBvbmVudC5cblx0ICogQW5kIHRyaWFuZ2xlIHBvaW50cyBhcmUgcGFzc2VkIGFzIGEgcHJvamVjdGlvbiBvbiB0aGF0IGNvbXBvbmVudC5cblx0ICogQHJldHVybnMge2Jvb2xlYW59IHdoZXRoZXIgdGhpcyBpcyBhIGNvcGxhbmFyIGNhc2Ugb3Igbm90XG5cdCAqL1xuXHRmdW5jdGlvbiBmaW5kSW50ZXJzZWN0aW9uTGluZUJvdW5kcyggc2VsZiwgYVByb2osIGJQcm9qLCBjUHJvaiwgYWJEaXN0LCBhY0Rpc3QsIGFEaXN0LCBiRGlzdCwgY0Rpc3QsIGJvdW5kcywgZWRnZSApIHtcblxuXHRcdGlmICggYWJEaXN0ID4gMCApIHtcblxuXHRcdFx0Ly8gdGhlbiBiY0Rpc3QgPCAwXG5cdFx0XHRmaW5kU2luZ2xlQm91bmRzKCBzZWxmLmMsIHNlbGYuYSwgc2VsZi5iLCBjUHJvaiwgYVByb2osIGJQcm9qLCBjRGlzdCwgYURpc3QsIGJEaXN0LCBib3VuZHMsIGVkZ2UgKTtcblxuXHRcdH0gZWxzZSBpZiAoIGFjRGlzdCA+IDAgKSB7XG5cblx0XHRcdGZpbmRTaW5nbGVCb3VuZHMoIHNlbGYuYiwgc2VsZi5hLCBzZWxmLmMsIGJQcm9qLCBhUHJvaiwgY1Byb2osIGJEaXN0LCBhRGlzdCwgY0Rpc3QsIGJvdW5kcywgZWRnZSApO1xuXG5cdFx0fSBlbHNlIGlmICggYkRpc3QgKiBjRGlzdCA+IDAgfHwgYURpc3QgIT0gMCApIHtcblxuXHRcdFx0ZmluZFNpbmdsZUJvdW5kcyggc2VsZi5hLCBzZWxmLmIsIHNlbGYuYywgYVByb2osIGJQcm9qLCBjUHJvaiwgYURpc3QsIGJEaXN0LCBjRGlzdCwgYm91bmRzLCBlZGdlICk7XG5cblx0XHR9IGVsc2UgaWYgKCBiRGlzdCAhPSAwICkge1xuXG5cdFx0XHRmaW5kU2luZ2xlQm91bmRzKCBzZWxmLmIsIHNlbGYuYSwgc2VsZi5jLCBiUHJvaiwgYVByb2osIGNQcm9qLCBiRGlzdCwgYURpc3QsIGNEaXN0LCBib3VuZHMsIGVkZ2UgKTtcblxuXHRcdH0gZWxzZSBpZiAoIGNEaXN0ICE9IDAgKSB7XG5cblx0XHRcdGZpbmRTaW5nbGVCb3VuZHMoIHNlbGYuYywgc2VsZi5hLCBzZWxmLmIsIGNQcm9qLCBhUHJvaiwgYlByb2osIGNEaXN0LCBhRGlzdCwgYkRpc3QsIGJvdW5kcywgZWRnZSApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gZmFsc2U7XG5cblx0fVxuXG5cdGZ1bmN0aW9uIGludGVyc2VjdFRyaWFuZ2xlU2VnbWVudCggdHJpYW5nbGUsIGRlZ2VuZXJhdGVUcmlhbmdsZSwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApIHtcblxuXHRcdGNvbnN0IHNlZ21lbnQgPSBkZWdlbmVyYXRlVHJpYW5nbGUuZGVnZW5lcmF0ZVNlZ21lbnQ7XG5cdFx0Y29uc3Qgc3RhcnREaXN0ID0gdHJpYW5nbGUucGxhbmUuZGlzdGFuY2VUb1BvaW50KCBzZWdtZW50LnN0YXJ0ICk7XG5cdFx0Y29uc3QgZW5kRGlzdCA9IHRyaWFuZ2xlLnBsYW5lLmRpc3RhbmNlVG9Qb2ludCggc2VnbWVudC5lbmQgKTtcblx0XHRpZiAoIGlzTmVhclplcm8oIHN0YXJ0RGlzdCApICkge1xuXG5cdFx0XHRpZiAoIGlzTmVhclplcm8oIGVuZERpc3QgKSApIHtcblxuXHRcdFx0XHRyZXR1cm4gY29wbGFuYXJJbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlLCBkZWdlbmVyYXRlVHJpYW5nbGUsIHRhcmdldCwgc3VwcHJlc3NMb2cgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHQvLyBJcyB0aGlzIGZpbmUgdG8gbW9kaWZ5IHRhcmdldCBldmVuIGlmIHRoZXJlIG1pZ2h0IGJlIG5vIGludGVyc2VjdGlvbj9cblx0XHRcdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggc2VnbWVudC5zdGFydCApO1xuXHRcdFx0XHRcdHRhcmdldC5lbmQuY29weSggc2VnbWVudC5zdGFydCApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRyZXR1cm4gdHJpYW5nbGUuY29udGFpbnNQb2ludCggc2VnbWVudC5zdGFydCApO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2UgaWYgKCBpc05lYXJaZXJvKCBlbmREaXN0ICkgKSB7XG5cblx0XHRcdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0XHRcdHRhcmdldC5zdGFydC5jb3B5KCBzZWdtZW50LmVuZCApO1xuXHRcdFx0XHR0YXJnZXQuZW5kLmNvcHkoIHNlZ21lbnQuZW5kICk7XG5cblx0XHRcdH1cblxuXHRcdFx0cmV0dXJuIHRyaWFuZ2xlLmNvbnRhaW5zUG9pbnQoIHNlZ21lbnQuZW5kICk7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRpZiAoIHRyaWFuZ2xlLnBsYW5lLmludGVyc2VjdExpbmUoIHNlZ21lbnQsIHRtcFZlYyApICE9IG51bGwgKSB7XG5cblx0XHRcdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggdG1wVmVjICk7XG5cdFx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCB0bXBWZWMgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0cmV0dXJuIHRyaWFuZ2xlLmNvbnRhaW5zUG9pbnQoIHRtcFZlYyApO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdH1cblxuXHRmdW5jdGlvbiBpbnRlcnNlY3RUcmlhbmdsZVBvaW50KCB0cmlhbmdsZSwgZGVnZW5lcmF0ZVRyaWFuZ2xlLCB0YXJnZXQgKSB7XG5cblx0XHRjb25zdCBwb2ludCA9IGRlZ2VuZXJhdGVUcmlhbmdsZS5hO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCB0cmlhbmdsZS5wbGFuZS5kaXN0YW5jZVRvUG9pbnQoIHBvaW50ICkgKSAmJiB0cmlhbmdsZS5jb250YWluc1BvaW50KCBwb2ludCApICkge1xuXG5cdFx0XHRpZiAoIHRhcmdldCApIHtcblxuXHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggcG9pbnQgKTtcblx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCBwb2ludCApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdH1cblxuXHRmdW5jdGlvbiBpbnRlcnNlY3RTZWdtZW50UG9pbnQoIHNlZ21lbnRUcmksIHBvaW50VHJpLCB0YXJnZXQgKSB7XG5cblx0XHRjb25zdCBzZWdtZW50ID0gc2VnbWVudFRyaS5kZWdlbmVyYXRlU2VnbWVudDtcblx0XHRjb25zdCBwb2ludCA9IHBvaW50VHJpLmE7XG5cblx0XHRzZWdtZW50LmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0cnVlLCB0bXBWZWMgKTtcblxuXHRcdGlmICggcG9pbnQuZGlzdGFuY2VUb1NxdWFyZWQoIHRtcFZlYyApIDwgWkVST19FUFNJTE9OX1NRUiApIHtcblxuXHRcdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdFx0dGFyZ2V0LnN0YXJ0LmNvcHkoIHBvaW50ICk7XG5cdFx0XHRcdHRhcmdldC5lbmQuY29weSggcG9pbnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHR9XG5cblx0ZnVuY3Rpb24gaGFuZGxlRGVnZW5lcmF0ZUNhc2VzKCBzZWxmLCBvdGhlciwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApIHtcblxuXHRcdGlmICggc2VsZi5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCApIHtcblxuXHRcdFx0aWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCApIHtcblxuXHRcdFx0XHQvLyBUT0RPOiByZXBsYWNlIHdpdGggTGluZS5kaXN0YW5jZVNxVG9MaW5lMyBhZnRlciByMTc5XG5cdFx0XHRcdGNvbnN0IHNlZ21lbnQxID0gc2VsZi5kZWdlbmVyYXRlU2VnbWVudDtcblx0XHRcdFx0Y29uc3Qgc2VnbWVudDIgPSBvdGhlci5kZWdlbmVyYXRlU2VnbWVudDtcblx0XHRcdFx0Y29uc3QgZGVsdGExID0gZGlyMTtcblx0XHRcdFx0Y29uc3QgZGVsdGEyID0gZGlyMjtcblx0XHRcdFx0c2VnbWVudDEuZGVsdGEoIGRlbHRhMSApO1xuXHRcdFx0XHRzZWdtZW50Mi5kZWx0YSggZGVsdGEyICk7XG5cdFx0XHRcdGNvbnN0IHN0YXJ0RGVsdGEgPSB0bXBWZWMuc3ViVmVjdG9ycyggc2VnbWVudDIuc3RhcnQsIHNlZ21lbnQxLnN0YXJ0ICk7XG5cblx0XHRcdFx0Y29uc3QgZGVub20gPSBkZWx0YTEueCAqIGRlbHRhMi55IC0gZGVsdGExLnkgKiBkZWx0YTIueDtcblx0XHRcdFx0aWYgKCBpc05lYXJaZXJvKCBkZW5vbSApICkge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRjb25zdCB0ID0gKCBzdGFydERlbHRhLnggKiBkZWx0YTIueSAtIHN0YXJ0RGVsdGEueSAqIGRlbHRhMi54ICkgLyBkZW5vbTtcblx0XHRcdFx0Y29uc3QgdSA9IC0gKCBkZWx0YTEueCAqIHN0YXJ0RGVsdGEueSAtIGRlbHRhMS55ICogc3RhcnREZWx0YS54ICkgLyBkZW5vbTtcblxuXHRcdFx0XHRpZiAoIHQgPCAwIHx8IHQgPiAxIHx8IHUgPCAwIHx8IHUgPiAxICkge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRjb25zdCB6MSA9IHNlZ21lbnQxLnN0YXJ0LnogKyBkZWx0YTEueiAqIHQ7XG5cdFx0XHRcdGNvbnN0IHoyID0gc2VnbWVudDIuc3RhcnQueiArIGRlbHRhMi56ICogdTtcblxuXHRcdFx0XHRpZiAoIGlzTmVhclplcm8oIHoxIC0gejIgKSApIHtcblxuXHRcdFx0XHRcdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0XHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggc2VnbWVudDEuc3RhcnQgKS5hZGRTY2FsZWRWZWN0b3IoIGRlbHRhMSwgdCApO1xuXHRcdFx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCBzZWdtZW50MS5zdGFydCApLmFkZFNjYWxlZFZlY3RvciggZGVsdGExLCB0ICk7XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fSBlbHNlIGlmICggb3RoZXIuaXNEZWdlbmVyYXRlSW50b1BvaW50ICkge1xuXG5cdFx0XHRcdHJldHVybiBpbnRlcnNlY3RTZWdtZW50UG9pbnQoIHNlbGYsIG90aGVyLCB0YXJnZXQgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRyZXR1cm4gaW50ZXJzZWN0VHJpYW5nbGVTZWdtZW50KCBvdGhlciwgc2VsZiwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2UgaWYgKCBzZWxmLmlzRGVnZW5lcmF0ZUludG9Qb2ludCApIHtcblxuXHRcdFx0aWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgKSB7XG5cblx0XHRcdFx0aWYgKCBvdGhlci5hLmRpc3RhbmNlVG9TcXVhcmVkKCBzZWxmLmEgKSA8IFpFUk9fRVBTSUxPTl9TUVIgKSB7XG5cblx0XHRcdFx0XHRpZiAoIHRhcmdldCApIHtcblxuXHRcdFx0XHRcdFx0dGFyZ2V0LnN0YXJ0LmNvcHkoIHNlbGYuYSApO1xuXHRcdFx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCBzZWxmLmEgKTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9IGVsc2UgaWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCApIHtcblxuXHRcdFx0XHRyZXR1cm4gaW50ZXJzZWN0U2VnbWVudFBvaW50KCBvdGhlciwgc2VsZiwgdGFyZ2V0ICk7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cmV0dXJuIGludGVyc2VjdFRyaWFuZ2xlUG9pbnQoIG90aGVyLCBzZWxmLCB0YXJnZXQgKTtcblxuXHRcdFx0fVxuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0aWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgKSB7XG5cblx0XHRcdFx0cmV0dXJuIGludGVyc2VjdFRyaWFuZ2xlUG9pbnQoIHNlbGYsIG90aGVyLCB0YXJnZXQgKTtcblxuXHRcdFx0fSBlbHNlIGlmICggb3RoZXIuaXNEZWdlbmVyYXRlSW50b1NlZ21lbnQgKSB7XG5cblx0XHRcdFx0cmV0dXJuIGludGVyc2VjdFRyaWFuZ2xlU2VnbWVudCggc2VsZiwgb3RoZXIsIHRhcmdldCwgc3VwcHJlc3NMb2cgKTtcblxuXHRcdFx0fSAvKiBlbHNlIHRoaXMgaXMgYSBnZW5lcmFsIHRyaWFuZ2xlLXRyYWluZ2xlIGNhc2UsIHNvIHJldHVybiB1bmRlZmluZWQgKi9cblxuXHRcdH1cblxuXHR9XG5cblx0LyogVE9ETzogSWYgdGhlIHRyaWFuZ2xlcyBhcmUgY29wbGFuYXIgYW5kIGludGVyc2VjdGluZyB0aGUgdGFyZ2V0IGlzIG5vbnNlbnNpY2FsLiBJdCBzaG91bGQgYXQgbGVhc3Rcblx0ICogYmUgYSBsaW5lIGNvbnRhaW5lZCBieSBib3RoIHRyaWFuZ2xlcyBpZiBub3QgYSBkaWZmZXJlbnQgc3BlY2lhbCBjYXNlIHNvbWVob3cgcmVwcmVzZW50ZWQgaW4gdGhlIHJldHVybiByZXN1bHQuXG5cdCAqXG5cdCAqIEdlbmVyYWwgdHJpYW5nbGUgaW50ZXJzZWN0aW9uIGNvZGUgaXMgYmFzZWQgb24gTW9sbGVyJ3MgYWxnb3JpdGhtIGZyb20gaGVyZTogaHR0cHM6Ly93ZWIuc3RhbmZvcmQuZWR1L2NsYXNzL2NzMjc3L3Jlc291cmNlcy9wYXBlcnMvTW9sbGVyMTk5N2IucGRmXG5cdCAqIFJlZmVyZW5jZSBpbXBsZW1lbnRhdGlvbiBmcm9tIGhlcmU6IGh0dHBzOi8vZ2l0aHViLmNvbS9lcmljaDY2Ni9qZ3QtY29kZS9ibG9iL21hc3Rlci9Wb2x1bWVfMDgvTnVtYmVyXzEvU2hlbjIwMDMvdHJpX3RyaV90ZXN0L2luY2x1ZGUvTW9sbGVyOTcuYyNMNTcwXG5cdCAqIEFsbCBkZWdlbmVyYWNpZXMgYXJlIGhhbmRsZWQgYmVmb3JlIHRoZSBnZW5lcmFsIGFsZ29yaXRobS5cblx0ICogQ29wbGFuYXIgY2hlY2sgaXMgZGlmZmVyZW50IGZyb20gTW9sbGVyJ3MgYW5kIGJhc2VkIG9uIFNBVCB0ZXN0cy5cblx0ICovXG5cdHJldHVybiBmdW5jdGlvbiBpbnRlcnNlY3RzVHJpYW5nbGUoIG90aGVyLCB0YXJnZXQgPSBudWxsLCBzdXBwcmVzc0xvZyA9IGZhbHNlICkge1xuXG5cdFx0aWYgKCB0aGlzLm5lZWRzVXBkYXRlICkge1xuXG5cdFx0XHR0aGlzLnVwZGF0ZSgpO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCAhIG90aGVyLmlzRXh0ZW5kZWRUcmlhbmdsZSApIHtcblxuXHRcdFx0c2FUcmkyLmNvcHkoIG90aGVyICk7XG5cdFx0XHRzYVRyaTIudXBkYXRlKCk7XG5cdFx0XHRvdGhlciA9IHNhVHJpMjtcblxuXHRcdH0gZWxzZSBpZiAoIG90aGVyLm5lZWRzVXBkYXRlICkge1xuXG5cdFx0XHRvdGhlci51cGRhdGUoKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IHJlcyA9IGhhbmRsZURlZ2VuZXJhdGVDYXNlcyggdGhpcywgb3RoZXIsIHRhcmdldCwgc3VwcHJlc3NMb2cgKTtcblx0XHRpZiAoIHJlcyAhPT0gdW5kZWZpbmVkICkge1xuXG5cdFx0XHRyZXR1cm4gcmVzO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgcGxhbmUxID0gdGhpcy5wbGFuZTtcblx0XHRjb25zdCBwbGFuZTIgPSBvdGhlci5wbGFuZTtcblxuXHRcdGxldCBhMURpc3QgPSBwbGFuZTIuZGlzdGFuY2VUb1BvaW50KCB0aGlzLmEgKTtcblx0XHRsZXQgYjFEaXN0ID0gcGxhbmUyLmRpc3RhbmNlVG9Qb2ludCggdGhpcy5iICk7XG5cdFx0bGV0IGMxRGlzdCA9IHBsYW5lMi5kaXN0YW5jZVRvUG9pbnQoIHRoaXMuYyApO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCBhMURpc3QgKSApXG5cdFx0XHRhMURpc3QgPSAwO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCBiMURpc3QgKSApXG5cdFx0XHRiMURpc3QgPSAwO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCBjMURpc3QgKSApXG5cdFx0XHRjMURpc3QgPSAwO1xuXG5cdFx0Y29uc3QgYTFiMURpc3QgPSBhMURpc3QgKiBiMURpc3Q7XG5cdFx0Y29uc3QgYTFjMURpc3QgPSBhMURpc3QgKiBjMURpc3Q7XG5cdFx0aWYgKCBhMWIxRGlzdCA+IDAgJiYgYTFjMURpc3QgPiAwICkge1xuXG5cdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHR9XG5cblx0XHRsZXQgYTJEaXN0ID0gcGxhbmUxLmRpc3RhbmNlVG9Qb2ludCggb3RoZXIuYSApO1xuXHRcdGxldCBiMkRpc3QgPSBwbGFuZTEuZGlzdGFuY2VUb1BvaW50KCBvdGhlci5iICk7XG5cdFx0bGV0IGMyRGlzdCA9IHBsYW5lMS5kaXN0YW5jZVRvUG9pbnQoIG90aGVyLmMgKTtcblxuXHRcdGlmICggaXNOZWFyWmVybyggYTJEaXN0ICkgKVxuXHRcdFx0YTJEaXN0ID0gMDtcblxuXHRcdGlmICggaXNOZWFyWmVybyggYjJEaXN0ICkgKVxuXHRcdFx0YjJEaXN0ID0gMDtcblxuXHRcdGlmICggaXNOZWFyWmVybyggYzJEaXN0ICkgKVxuXHRcdFx0YzJEaXN0ID0gMDtcblxuXHRcdGNvbnN0IGEyYjJEaXN0ID0gYTJEaXN0ICogYjJEaXN0O1xuXHRcdGNvbnN0IGEyYzJEaXN0ID0gYTJEaXN0ICogYzJEaXN0O1xuXHRcdGlmICggYTJiMkRpc3QgPiAwICYmIGEyYzJEaXN0ID4gMCApIHtcblxuXHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0ZGlyMS5jb3B5KCBwbGFuZTEubm9ybWFsICk7XG5cdFx0ZGlyMi5jb3B5KCBwbGFuZTIubm9ybWFsICk7XG5cdFx0Y29uc3QgaW50ZXJzZWN0aW9uTGluZSA9IGRpcjEuY3Jvc3MoIGRpcjIgKTtcblxuXHRcdGxldCBjb21wb25lbnRJbmRleCA9IDA7XG5cdFx0bGV0IG1heENvbXBvbmVudCA9IE1hdGguYWJzKCBpbnRlcnNlY3Rpb25MaW5lLnggKTtcblx0XHRjb25zdCBjb21wMSA9IE1hdGguYWJzKCBpbnRlcnNlY3Rpb25MaW5lLnkgKTtcblx0XHRpZiAoIGNvbXAxID4gbWF4Q29tcG9uZW50ICkge1xuXG5cdFx0XHRtYXhDb21wb25lbnQgPSBjb21wMTtcblx0XHRcdGNvbXBvbmVudEluZGV4ID0gMTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGNvbXAyID0gTWF0aC5hYnMoIGludGVyc2VjdGlvbkxpbmUueiApO1xuXHRcdGlmICggY29tcDIgPiBtYXhDb21wb25lbnQgKSB7XG5cblx0XHRcdGNvbXBvbmVudEluZGV4ID0gMjtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGtleSA9IGNvbXBvbmVudEtleXNbIGNvbXBvbmVudEluZGV4IF07XG5cdFx0Y29uc3QgYTFQcm9qID0gdGhpcy5hWyBrZXkgXTtcblx0XHRjb25zdCBiMVByb2ogPSB0aGlzLmJbIGtleSBdO1xuXHRcdGNvbnN0IGMxUHJvaiA9IHRoaXMuY1sga2V5IF07XG5cblx0XHRjb25zdCBhMlByb2ogPSBvdGhlci5hWyBrZXkgXTtcblx0XHRjb25zdCBiMlByb2ogPSBvdGhlci5iWyBrZXkgXTtcblx0XHRjb25zdCBjMlByb2ogPSBvdGhlci5jWyBrZXkgXTtcblxuXHRcdGlmICggZmluZEludGVyc2VjdGlvbkxpbmVCb3VuZHMoIHRoaXMsIGExUHJvaiwgYjFQcm9qLCBjMVByb2osIGExYjFEaXN0LCBhMWMxRGlzdCwgYTFEaXN0LCBiMURpc3QsIGMxRGlzdCwgYm91bmRzMSwgZWRnZTEgKSApIHtcblxuXHRcdFx0cmV0dXJuIGNvcGxhbmFySW50ZXJzZWN0c1RyaWFuZ2xlKCB0aGlzLCBvdGhlciwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBmaW5kSW50ZXJzZWN0aW9uTGluZUJvdW5kcyggb3RoZXIsIGEyUHJvaiwgYjJQcm9qLCBjMlByb2osIGEyYjJEaXN0LCBhMmMyRGlzdCwgYTJEaXN0LCBiMkRpc3QsIGMyRGlzdCwgYm91bmRzMiwgZWRnZTIgKSApIHtcblxuXHRcdFx0cmV0dXJuIGNvcGxhbmFySW50ZXJzZWN0c1RyaWFuZ2xlKCB0aGlzLCBvdGhlciwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBib3VuZHMxLnkgPCBib3VuZHMxLnggKSB7XG5cblx0XHRcdGNvbnN0IHRtcCA9IGJvdW5kczEueTtcblx0XHRcdGJvdW5kczEueSA9IGJvdW5kczEueDtcblx0XHRcdGJvdW5kczEueCA9IHRtcDtcblxuXHRcdFx0dGVtcFBvaW50LmNvcHkoIGVkZ2UxLnN0YXJ0ICk7XG5cdFx0XHRlZGdlMS5zdGFydC5jb3B5KCBlZGdlMS5lbmQgKTtcblx0XHRcdGVkZ2UxLmVuZC5jb3B5KCB0ZW1wUG9pbnQgKTtcblxuXHRcdH1cblxuXHRcdGlmICggYm91bmRzMi55IDwgYm91bmRzMi54ICkge1xuXG5cdFx0XHRjb25zdCB0bXAgPSBib3VuZHMyLnk7XG5cdFx0XHRib3VuZHMyLnkgPSBib3VuZHMyLng7XG5cdFx0XHRib3VuZHMyLnggPSB0bXA7XG5cblx0XHRcdHRlbXBQb2ludC5jb3B5KCBlZGdlMi5zdGFydCApO1xuXHRcdFx0ZWRnZTIuc3RhcnQuY29weSggZWRnZTIuZW5kICk7XG5cdFx0XHRlZGdlMi5lbmQuY29weSggdGVtcFBvaW50ICk7XG5cblx0XHR9XG5cblx0XHRpZiAoIGJvdW5kczEueSA8IGJvdW5kczIueCB8fCBib3VuZHMyLnkgPCBib3VuZHMxLnggKSB7XG5cblx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHRcdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0XHRpZiAoIGJvdW5kczIueCA+IGJvdW5kczEueCApIHtcblxuXHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggZWRnZTIuc3RhcnQgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggZWRnZTEuc3RhcnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRpZiAoIGJvdW5kczIueSA8IGJvdW5kczEueSApIHtcblxuXHRcdFx0XHR0YXJnZXQuZW5kLmNvcHkoIGVkZ2UyLmVuZCApO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdHRhcmdldC5lbmQuY29weSggZWRnZTEuZW5kICk7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdHJldHVybiB0cnVlO1xuXG5cdH07XG5cbn0gKSgpO1xuXG5cbi8qKlxuICogUmV0dXJucyB0aGUgZGlzdGFuY2UgdG8gdGhlIHByb3ZpZGVkIHBvaW50LlxuICogQGZ1bmN0aW9uXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IHBvaW50XG4gKiBAcmV0dXJucyB7bnVtYmVyfVxuICovXG5FeHRlbmRlZFRyaWFuZ2xlLnByb3RvdHlwZS5kaXN0YW5jZVRvUG9pbnQgPSAoIGZ1bmN0aW9uICgpIHtcblxuXHRjb25zdCB0YXJnZXQgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0cmV0dXJuIGZ1bmN0aW9uIGRpc3RhbmNlVG9Qb2ludCggcG9pbnQgKSB7XG5cblx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0YXJnZXQgKTtcblx0XHRyZXR1cm4gcG9pbnQuZGlzdGFuY2VUbyggdGFyZ2V0ICk7XG5cblx0fTtcblxufSApKCk7XG5cblxuLyoqXG4gKiBSZXR1cm5zIHRoZSBkaXN0YW5jZSB0byB0aGUgcHJvdmlkZWQgdHJpYW5nbGUuXG4gKiBAZnVuY3Rpb25cbiAqIEBwYXJhbSB7VHJpYW5nbGV9IG90aGVyXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IFt0YXJnZXQxXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbdGFyZ2V0Ml1cbiAqIEByZXR1cm5zIHtudW1iZXJ9XG4gKi9cbkV4dGVuZGVkVHJpYW5nbGUucHJvdG90eXBlLmRpc3RhbmNlVG9UcmlhbmdsZSA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IHBvaW50ID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHBvaW50MiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBjb3JuZXJGaWVsZHMgPSBbICdhJywgJ2InLCAnYycgXTtcblx0Y29uc3QgbGluZTEgPSAvKiBAX19QVVJFX18gKi8gbmV3IExpbmUzKCk7XG5cdGNvbnN0IGxpbmUyID0gLyogQF9fUFVSRV9fICovIG5ldyBMaW5lMygpO1xuXG5cdHJldHVybiBmdW5jdGlvbiBkaXN0YW5jZVRvVHJpYW5nbGUoIG90aGVyLCB0YXJnZXQxID0gbnVsbCwgdGFyZ2V0MiA9IG51bGwgKSB7XG5cblx0XHRjb25zdCBsaW5lVGFyZ2V0ID0gdGFyZ2V0MSB8fCB0YXJnZXQyID8gbGluZTEgOiBudWxsO1xuXHRcdC8vIGBpbnRlcnNlY3RzVHJpYW5nbGVgIHJldHVybnMgYSB6ZXJvLWxlbmd0aCBzZWdtZW50IGZvciBjb3BsYW5hclxuXHRcdC8vIGludGVyc2VjdGluZyB0cmlhbmdsZXMsIHdoaWNoIGlzIGZpbmUgZm9yIG91ciBwdXJwb3NlcyBoZXJlLiBXZVxuXHRcdC8vIGRvbid0IG5lZWQgdGhlIHNlZ21lbnQgaXRzZWxmIGluIHRoaXMgZnVuY3Rpb24uIFNvIHdlIGNhbiBzdXBwcmVzc1xuXHRcdC8vIHRoZSB3YXJuaW5nIGFib3V0IGNvcGxhbmFyIHRyaWFuZ2xlcy5cblx0XHRpZiAoIHRoaXMuaW50ZXJzZWN0c1RyaWFuZ2xlKCBvdGhlciwgbGluZVRhcmdldCwgdHJ1ZSApICkge1xuXG5cdFx0XHRpZiAoIHRhcmdldDEgfHwgdGFyZ2V0MiApIHtcblxuXHRcdFx0XHRpZiAoIHRhcmdldDEgKSBsaW5lVGFyZ2V0LmdldENlbnRlciggdGFyZ2V0MSApO1xuXHRcdFx0XHRpZiAoIHRhcmdldDIgKSBsaW5lVGFyZ2V0LmdldENlbnRlciggdGFyZ2V0MiApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHJldHVybiAwO1xuXG5cdFx0fVxuXG5cdFx0bGV0IGNsb3Nlc3REaXN0YW5jZVNxID0gSW5maW5pdHk7XG5cblx0XHQvLyBjaGVjayBhbGwgcG9pbnQgZGlzdGFuY2VzXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0bGV0IGRpc3Q7XG5cdFx0XHRjb25zdCBmaWVsZCA9IGNvcm5lckZpZWxkc1sgaSBdO1xuXHRcdFx0Y29uc3Qgb3RoZXJWZWMgPSBvdGhlclsgZmllbGQgXTtcblx0XHRcdHRoaXMuY2xvc2VzdFBvaW50VG9Qb2ludCggb3RoZXJWZWMsIHBvaW50ICk7XG5cblx0XHRcdGRpc3QgPSBvdGhlclZlYy5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQgKTtcblxuXHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlU3EgKSB7XG5cblx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0O1xuXHRcdFx0XHRpZiAoIHRhcmdldDEgKSB0YXJnZXQxLmNvcHkoIHBvaW50ICk7XG5cdFx0XHRcdGlmICggdGFyZ2V0MiApIHRhcmdldDIuY29weSggb3RoZXJWZWMgKTtcblxuXHRcdFx0fVxuXG5cblx0XHRcdGNvbnN0IHRoaXNWZWMgPSB0aGlzWyBmaWVsZCBdO1xuXHRcdFx0b3RoZXIuY2xvc2VzdFBvaW50VG9Qb2ludCggdGhpc1ZlYywgcG9pbnQgKTtcblxuXHRcdFx0ZGlzdCA9IHRoaXNWZWMuZGlzdGFuY2VUb1NxdWFyZWQoIHBvaW50ICk7XG5cblx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVNxID0gZGlzdDtcblx0XHRcdFx0aWYgKCB0YXJnZXQxICkgdGFyZ2V0MS5jb3B5KCB0aGlzVmVjICk7XG5cdFx0XHRcdGlmICggdGFyZ2V0MiApIHRhcmdldDIuY29weSggcG9pbnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgZjExID0gY29ybmVyRmllbGRzWyBpIF07XG5cdFx0XHRjb25zdCBmMTIgPSBjb3JuZXJGaWVsZHNbICggaSArIDEgKSAlIDMgXTtcblx0XHRcdGxpbmUxLnNldCggdGhpc1sgZjExIF0sIHRoaXNbIGYxMiBdICk7XG5cdFx0XHRmb3IgKCBsZXQgaTIgPSAwOyBpMiA8IDM7IGkyICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGYyMSA9IGNvcm5lckZpZWxkc1sgaTIgXTtcblx0XHRcdFx0Y29uc3QgZjIyID0gY29ybmVyRmllbGRzWyAoIGkyICsgMSApICUgMyBdO1xuXHRcdFx0XHRsaW5lMi5zZXQoIG90aGVyWyBmMjEgXSwgb3RoZXJbIGYyMiBdICk7XG5cblx0XHRcdFx0Y2xvc2VzdFBvaW50c1NlZ21lbnRUb1NlZ21lbnQoIGxpbmUxLCBsaW5lMiwgcG9pbnQsIHBvaW50MiApO1xuXG5cdFx0XHRcdGNvbnN0IGRpc3QgPSBwb2ludC5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQyICk7XG5cdFx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0O1xuXHRcdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQgKTtcblx0XHRcdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHBvaW50MiApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIE1hdGguc3FydCggY2xvc2VzdERpc3RhbmNlU3EgKTtcblxuXHR9O1xuXG59ICkoKTtcbiIsICJpbXBvcnQgeyBWZWN0b3IzLCBWZWN0b3IyLCBQbGFuZSwgTGluZTMgfSBmcm9tICd0aHJlZSc7XG5cbmV4cG9ydCBjb25zdCBjbG9zZXN0UG9pbnRMaW5lVG9MaW5lID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Ly8gaHR0cHM6Ly9naXRodWIuY29tL2p1ai9NYXRoR2VvTGliL2Jsb2IvbWFzdGVyL3NyYy9HZW9tZXRyeS9MaW5lLmNwcCNMNTZcblx0Y29uc3QgZGlyMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBkaXIyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHYwMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gY2xvc2VzdFBvaW50TGluZVRvTGluZSggbDEsIGwyLCByZXN1bHQgKSB7XG5cblx0XHRjb25zdCB2MCA9IGwxLnN0YXJ0O1xuXHRcdGNvbnN0IHYxMCA9IGRpcjE7XG5cdFx0Y29uc3QgdjIgPSBsMi5zdGFydDtcblx0XHRjb25zdCB2MzIgPSBkaXIyO1xuXG5cdFx0djAyLnN1YlZlY3RvcnMoIHYwLCB2MiApO1xuXHRcdGRpcjEuc3ViVmVjdG9ycyggbDEuZW5kLCBsMS5zdGFydCApO1xuXHRcdGRpcjIuc3ViVmVjdG9ycyggbDIuZW5kLCBsMi5zdGFydCApO1xuXG5cdFx0Ly8gZmxvYXQgZDAyMzIgPSB2MDIuRG90KHYzMik7XG5cdFx0Y29uc3QgZDAyMzIgPSB2MDIuZG90KCB2MzIgKTtcblxuXHRcdC8vIGZsb2F0IGQzMjEwID0gdjMyLkRvdCh2MTApO1xuXHRcdGNvbnN0IGQzMjEwID0gdjMyLmRvdCggdjEwICk7XG5cblx0XHQvLyBmbG9hdCBkMzIzMiA9IHYzMi5Eb3QodjMyKTtcblx0XHRjb25zdCBkMzIzMiA9IHYzMi5kb3QoIHYzMiApO1xuXG5cdFx0Ly8gZmxvYXQgZDAyMTAgPSB2MDIuRG90KHYxMCk7XG5cdFx0Y29uc3QgZDAyMTAgPSB2MDIuZG90KCB2MTAgKTtcblxuXHRcdC8vIGZsb2F0IGQxMDEwID0gdjEwLkRvdCh2MTApO1xuXHRcdGNvbnN0IGQxMDEwID0gdjEwLmRvdCggdjEwICk7XG5cblx0XHQvLyBmbG9hdCBkZW5vbSA9IGQxMDEwKmQzMjMyIC0gZDMyMTAqZDMyMTA7XG5cdFx0Y29uc3QgZGVub20gPSBkMTAxMCAqIGQzMjMyIC0gZDMyMTAgKiBkMzIxMDtcblxuXHRcdGxldCBkLCBkMjtcblx0XHRpZiAoIGRlbm9tICE9PSAwICkge1xuXG5cdFx0XHRkID0gKCBkMDIzMiAqIGQzMjEwIC0gZDAyMTAgKiBkMzIzMiApIC8gZGVub207XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRkID0gMDtcblxuXHRcdH1cblxuXHRcdGQyID0gKCBkMDIzMiArIGQgKiBkMzIxMCApIC8gZDMyMzI7XG5cblx0XHRyZXN1bHQueCA9IGQ7XG5cdFx0cmVzdWx0LnkgPSBkMjtcblxuXHR9O1xuXG59ICkoKTtcblxuZXhwb3J0IGNvbnN0IGNsb3Nlc3RQb2ludHNTZWdtZW50VG9TZWdtZW50ID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Ly8gaHR0cHM6Ly9naXRodWIuY29tL2p1ai9NYXRoR2VvTGliL2Jsb2IvbWFzdGVyL3NyYy9HZW9tZXRyeS9MaW5lU2VnbWVudC5jcHAjTDE4N1xuXHRjb25zdCBwYXJhbVJlc3VsdCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMigpO1xuXHRjb25zdCB0ZW1wMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCB0ZW1wMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gY2xvc2VzdFBvaW50c1NlZ21lbnRUb1NlZ21lbnQoIGwxLCBsMiwgdGFyZ2V0MSwgdGFyZ2V0MiApIHtcblxuXHRcdGNsb3Nlc3RQb2ludExpbmVUb0xpbmUoIGwxLCBsMiwgcGFyYW1SZXN1bHQgKTtcblxuXHRcdGxldCBkID0gcGFyYW1SZXN1bHQueDtcblx0XHRsZXQgZDIgPSBwYXJhbVJlc3VsdC55O1xuXHRcdGlmICggZCA+PSAwICYmIGQgPD0gMSAmJiBkMiA+PSAwICYmIGQyIDw9IDEgKSB7XG5cblx0XHRcdGwxLmF0KCBkLCB0YXJnZXQxICk7XG5cdFx0XHRsMi5hdCggZDIsIHRhcmdldDIgKTtcblxuXHRcdFx0cmV0dXJuO1xuXG5cdFx0fSBlbHNlIGlmICggZCA+PSAwICYmIGQgPD0gMSApIHtcblxuXHRcdFx0Ly8gT25seSBkMiBpcyBvdXQgb2YgYm91bmRzLlxuXHRcdFx0aWYgKCBkMiA8IDAgKSB7XG5cblx0XHRcdFx0bDIuYXQoIDAsIHRhcmdldDIgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRsMi5hdCggMSwgdGFyZ2V0MiApO1xuXG5cdFx0XHR9XG5cblx0XHRcdGwxLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHRhcmdldDIsIHRydWUsIHRhcmdldDEgKTtcblx0XHRcdHJldHVybjtcblxuXHRcdH0gZWxzZSBpZiAoIGQyID49IDAgJiYgZDIgPD0gMSApIHtcblxuXHRcdFx0Ly8gT25seSBkIGlzIG91dCBvZiBib3VuZHMuXG5cdFx0XHRpZiAoIGQgPCAwICkge1xuXG5cdFx0XHRcdGwxLmF0KCAwLCB0YXJnZXQxICk7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0bDEuYXQoIDEsIHRhcmdldDEgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRsMi5jbG9zZXN0UG9pbnRUb1BvaW50KCB0YXJnZXQxLCB0cnVlLCB0YXJnZXQyICk7XG5cdFx0XHRyZXR1cm47XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHQvLyBCb3RoIHUgYW5kIHUyIGFyZSBvdXQgb2YgYm91bmRzLlxuXHRcdFx0bGV0IHA7XG5cdFx0XHRpZiAoIGQgPCAwICkge1xuXG5cdFx0XHRcdHAgPSBsMS5zdGFydDtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRwID0gbDEuZW5kO1xuXG5cdFx0XHR9XG5cblx0XHRcdGxldCBwMjtcblx0XHRcdGlmICggZDIgPCAwICkge1xuXG5cdFx0XHRcdHAyID0gbDIuc3RhcnQ7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cDIgPSBsMi5lbmQ7XG5cblx0XHRcdH1cblxuXHRcdFx0Y29uc3QgY2xvc2VzdFBvaW50ID0gdGVtcDE7XG5cdFx0XHRjb25zdCBjbG9zZXN0UG9pbnQyID0gdGVtcDI7XG5cdFx0XHRsMS5jbG9zZXN0UG9pbnRUb1BvaW50KCBwMiwgdHJ1ZSwgdGVtcDEgKTtcblx0XHRcdGwyLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHAsIHRydWUsIHRlbXAyICk7XG5cblx0XHRcdGlmICggY2xvc2VzdFBvaW50LmRpc3RhbmNlVG9TcXVhcmVkKCBwMiApIDw9IGNsb3Nlc3RQb2ludDIuZGlzdGFuY2VUb1NxdWFyZWQoIHAgKSApIHtcblxuXHRcdFx0XHR0YXJnZXQxLmNvcHkoIGNsb3Nlc3RQb2ludCApO1xuXHRcdFx0XHR0YXJnZXQyLmNvcHkoIHAyICk7XG5cdFx0XHRcdHJldHVybjtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHR0YXJnZXQxLmNvcHkoIHAgKTtcblx0XHRcdFx0dGFyZ2V0Mi5jb3B5KCBjbG9zZXN0UG9pbnQyICk7XG5cdFx0XHRcdHJldHVybjtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdH07XG5cbn0gKSgpO1xuXG5cbmV4cG9ydCBjb25zdCBzcGhlcmVJbnRlcnNlY3RUcmlhbmdsZSA9ICggZnVuY3Rpb24gKCkge1xuXG5cdC8vIGh0dHBzOi8vc3RhY2tvdmVyZmxvdy5jb20vcXVlc3Rpb25zLzM0MDQzOTU1L2RldGVjdC1jb2xsaXNpb24tYmV0d2Vlbi1zcGhlcmUtYW5kLXRyaWFuZ2xlLWluLXRocmVlLWpzXG5cdGNvbnN0IGNsb3Nlc3RQb2ludFRlbXAgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgcHJvamVjdGVkUG9pbnRUZW1wID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHBsYW5lVGVtcCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgUGxhbmUoKTtcblx0Y29uc3QgbGluZVRlbXAgPSAvKiBAX19QVVJFX18gKi8gbmV3IExpbmUzKCk7XG5cdHJldHVybiBmdW5jdGlvbiBzcGhlcmVJbnRlcnNlY3RUcmlhbmdsZSggc3BoZXJlLCB0cmlhbmdsZSApIHtcblxuXHRcdGNvbnN0IHsgcmFkaXVzLCBjZW50ZXIgfSA9IHNwaGVyZTtcblx0XHRjb25zdCB7IGEsIGIsIGMgfSA9IHRyaWFuZ2xlO1xuXG5cdFx0Ly8gcGhhc2UgMVxuXHRcdGxpbmVUZW1wLnN0YXJ0ID0gYTtcblx0XHRsaW5lVGVtcC5lbmQgPSBiO1xuXHRcdGNvbnN0IGNsb3Nlc3RQb2ludDEgPSBsaW5lVGVtcC5jbG9zZXN0UG9pbnRUb1BvaW50KCBjZW50ZXIsIHRydWUsIGNsb3Nlc3RQb2ludFRlbXAgKTtcblx0XHRpZiAoIGNsb3Nlc3RQb2ludDEuZGlzdGFuY2VUbyggY2VudGVyICkgPD0gcmFkaXVzICkgcmV0dXJuIHRydWU7XG5cblx0XHRsaW5lVGVtcC5zdGFydCA9IGE7XG5cdFx0bGluZVRlbXAuZW5kID0gYztcblx0XHRjb25zdCBjbG9zZXN0UG9pbnQyID0gbGluZVRlbXAuY2xvc2VzdFBvaW50VG9Qb2ludCggY2VudGVyLCB0cnVlLCBjbG9zZXN0UG9pbnRUZW1wICk7XG5cdFx0aWYgKCBjbG9zZXN0UG9pbnQyLmRpc3RhbmNlVG8oIGNlbnRlciApIDw9IHJhZGl1cyApIHJldHVybiB0cnVlO1xuXG5cdFx0bGluZVRlbXAuc3RhcnQgPSBiO1xuXHRcdGxpbmVUZW1wLmVuZCA9IGM7XG5cdFx0Y29uc3QgY2xvc2VzdFBvaW50MyA9IGxpbmVUZW1wLmNsb3Nlc3RQb2ludFRvUG9pbnQoIGNlbnRlciwgdHJ1ZSwgY2xvc2VzdFBvaW50VGVtcCApO1xuXHRcdGlmICggY2xvc2VzdFBvaW50My5kaXN0YW5jZVRvKCBjZW50ZXIgKSA8PSByYWRpdXMgKSByZXR1cm4gdHJ1ZTtcblxuXHRcdC8vIHBoYXNlIDJcblx0XHRjb25zdCBwbGFuZSA9IHRyaWFuZ2xlLmdldFBsYW5lKCBwbGFuZVRlbXAgKTtcblx0XHRjb25zdCBkcCA9IE1hdGguYWJzKCBwbGFuZS5kaXN0YW5jZVRvUG9pbnQoIGNlbnRlciApICk7XG5cdFx0aWYgKCBkcCA8PSByYWRpdXMgKSB7XG5cblx0XHRcdGNvbnN0IHBwID0gcGxhbmUucHJvamVjdFBvaW50KCBjZW50ZXIsIHByb2plY3RlZFBvaW50VGVtcCApO1xuXHRcdFx0Y29uc3QgY3AgPSB0cmlhbmdsZS5jb250YWluc1BvaW50KCBwcCApO1xuXHRcdFx0aWYgKCBjcCApIHJldHVybiB0cnVlO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIGZhbHNlO1xuXG5cdH07XG5cbn0gKSgpO1xuIiwgImltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGUgfSBmcm9tICcuLi9tYXRoL0V4dGVuZGVkVHJpYW5nbGUuanMnO1xuaW1wb3J0IHsgUHJpbWl0aXZlUG9vbCB9IGZyb20gJy4vUHJpbWl0aXZlUG9vbC5qcyc7XG5cbmNsYXNzIEV4dGVuZGVkVHJpYW5nbGVQb29sQmFzZSBleHRlbmRzIFByaW1pdGl2ZVBvb2wge1xuXG5cdGNvbnN0cnVjdG9yKCkge1xuXG5cdFx0c3VwZXIoICgpID0+IG5ldyBFeHRlbmRlZFRyaWFuZ2xlKCkgKTtcblxuXHR9XG5cbn1cblxuZXhwb3J0IGNvbnN0IEV4dGVuZGVkVHJpYW5nbGVQb29sID0gLyogQF9fUFVSRV9fICovIG5ldyBFeHRlbmRlZFRyaWFuZ2xlUG9vbEJhc2UoKTtcbiIsICJpbXBvcnQgeyBWZWN0b3IzIH0gZnJvbSAndGhyZWUnO1xuXG5jb25zdCB0ZW1wID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXG5leHBvcnQgZnVuY3Rpb24gY2xvc2VzdFBvaW50VG9Qb2ludChcblx0YnZoLFxuXHRwb2ludCxcblx0dGFyZ2V0ID0geyB9LFxuXHRtaW5UaHJlc2hvbGQgPSAwLFxuXHRtYXhUaHJlc2hvbGQgPSBJbmZpbml0eSxcbikge1xuXG5cdC8vIGVhcmx5IG91dCBpZiB1bmRlciBtaW5UaHJlc2hvbGRcblx0Ly8gc2tpcCBjaGVja2luZyBpZiBvdmVyIG1heFRocmVzaG9sZFxuXHQvLyBzZXQgbWluVGhyZXNob2xkID0gbWF4VGhyZXNob2xkIHRvIHF1aWNrbHkgY2hlY2sgaWYgYSBwb2ludCBpcyB3aXRoaW4gYSB0aHJlc2hvbGRcblx0Ly8gcmV0dXJucyBJbmZpbml0eSBpZiBubyB2YWx1ZSBmb3VuZFxuXHRjb25zdCBtaW5UaHJlc2hvbGRTcSA9IG1pblRocmVzaG9sZCAqIG1pblRocmVzaG9sZDtcblx0Y29uc3QgbWF4VGhyZXNob2xkU3EgPSBtYXhUaHJlc2hvbGQgKiBtYXhUaHJlc2hvbGQ7XG5cdGxldCBjbG9zZXN0RGlzdGFuY2VTcSA9IEluZmluaXR5O1xuXHRsZXQgY2xvc2VzdERpc3RhbmNlVHJpSW5kZXggPSBudWxsO1xuXHRidmguc2hhcGVjYXN0KFxuXG5cdFx0e1xuXG5cdFx0XHRib3VuZHNUcmF2ZXJzZU9yZGVyOiBib3ggPT4ge1xuXG5cdFx0XHRcdHRlbXAuY29weSggcG9pbnQgKS5jbGFtcCggYm94Lm1pbiwgYm94Lm1heCApO1xuXHRcdFx0XHRyZXR1cm4gdGVtcC5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQgKTtcblxuXHRcdFx0fSxcblxuXHRcdFx0aW50ZXJzZWN0c0JvdW5kczogKCBib3gsIGlzTGVhZiwgc2NvcmUgKSA9PiB7XG5cblx0XHRcdFx0cmV0dXJuIHNjb3JlIDwgY2xvc2VzdERpc3RhbmNlU3EgJiYgc2NvcmUgPCBtYXhUaHJlc2hvbGRTcTtcblxuXHRcdFx0fSxcblxuXHRcdFx0aW50ZXJzZWN0c1RyaWFuZ2xlOiAoIHRyaSwgdHJpSW5kZXggKSA9PiB7XG5cblx0XHRcdFx0dHJpLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0ZW1wICk7XG5cdFx0XHRcdGNvbnN0IGRpc3RTcSA9IHBvaW50LmRpc3RhbmNlVG9TcXVhcmVkKCB0ZW1wICk7XG5cdFx0XHRcdGlmICggZGlzdFNxIDwgY2xvc2VzdERpc3RhbmNlU3EgKSB7XG5cblx0XHRcdFx0XHR0ZW1wMS5jb3B5KCB0ZW1wICk7XG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0U3E7XG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlVHJpSW5kZXggPSB0cmlJbmRleDtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0aWYgKCBkaXN0U3EgPCBtaW5UaHJlc2hvbGRTcSApIHtcblxuXHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9LFxuXG5cdFx0fVxuXG5cdCk7XG5cblx0aWYgKCBjbG9zZXN0RGlzdGFuY2VTcSA9PT0gSW5maW5pdHkgKSByZXR1cm4gbnVsbDtcblxuXHRjb25zdCBjbG9zZXN0RGlzdGFuY2UgPSBNYXRoLnNxcnQoIGNsb3Nlc3REaXN0YW5jZVNxICk7XG5cblx0aWYgKCAhIHRhcmdldC5wb2ludCApIHRhcmdldC5wb2ludCA9IHRlbXAxLmNsb25lKCk7XG5cdGVsc2UgdGFyZ2V0LnBvaW50LmNvcHkoIHRlbXAxICk7XG5cdHRhcmdldC5kaXN0YW5jZSA9IGNsb3Nlc3REaXN0YW5jZSxcblx0dGFyZ2V0LmZhY2VJbmRleCA9IGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4O1xuXG5cdHJldHVybiB0YXJnZXQ7XG5cbn1cbiIsICJpbXBvcnQgeyBWZWN0b3IzLCBWZWN0b3IyLCBUcmlhbmdsZSwgRG91YmxlU2lkZSwgQmFja1NpZGUsIFJFVklTSU9OIH0gZnJvbSAndGhyZWUnO1xuXG5jb25zdCBJU19HVF9SRVZJU0lPTl8xNjkgPSBwYXJzZUludCggUkVWSVNJT04gKSA+PSAxNjk7XG5jb25zdCBJU19MVF9SRVZJU0lPTl8xNjEgPSBwYXJzZUludCggUkVWSVNJT04gKSA8PSAxNjE7XG5cbi8vIFJpcHBlZCBhbmQgbW9kaWZpZWQgRnJvbSBUSFJFRS5qcyBNZXNoIHJheWNhc3Rcbi8vIGh0dHBzOi8vZ2l0aHViLmNvbS9tcmRvb2IvdGhyZWUuanMvYmxvYi8wYWE4N2M5OTlmZTYxZTIxNmMxMTMzZmJhN2E5NTc3MmI1MDNlZGRmL3NyYy9vYmplY3RzL01lc2guanMjTDExNVxuY29uc3QgX3ZBID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCBfdkIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IF92QyA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXG5jb25zdCBfdXZBID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCBfdXZCID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCBfdXZDID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5cbmNvbnN0IF9ub3JtYWxBID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCBfbm9ybWFsQiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgX25vcm1hbEMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblxuY29uc3QgX2ludGVyc2VjdGlvblBvaW50ID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5mdW5jdGlvbiBjaGVja0ludGVyc2VjdGlvbiggcmF5LCBwQSwgcEIsIHBDLCBwb2ludCwgc2lkZSwgbmVhciwgZmFyICkge1xuXG5cdGxldCBpbnRlcnNlY3Q7XG5cdGlmICggc2lkZSA9PT0gQmFja1NpZGUgKSB7XG5cblx0XHRpbnRlcnNlY3QgPSByYXkuaW50ZXJzZWN0VHJpYW5nbGUoIHBDLCBwQiwgcEEsIHRydWUsIHBvaW50ICk7XG5cblx0fSBlbHNlIHtcblxuXHRcdGludGVyc2VjdCA9IHJheS5pbnRlcnNlY3RUcmlhbmdsZSggcEEsIHBCLCBwQywgc2lkZSAhPT0gRG91YmxlU2lkZSwgcG9pbnQgKTtcblxuXHR9XG5cblx0aWYgKCBpbnRlcnNlY3QgPT09IG51bGwgKSByZXR1cm4gbnVsbDtcblxuXHRjb25zdCBkaXN0YW5jZSA9IHJheS5vcmlnaW4uZGlzdGFuY2VUbyggcG9pbnQgKTtcblxuXHRpZiAoIGRpc3RhbmNlIDwgbmVhciB8fCBkaXN0YW5jZSA+IGZhciApIHJldHVybiBudWxsO1xuXG5cdHJldHVybiB7XG5cblx0XHRkaXN0YW5jZTogZGlzdGFuY2UsXG5cdFx0cG9pbnQ6IHBvaW50LmNsb25lKCksXG5cblx0fTtcblxufVxuXG5mdW5jdGlvbiBjaGVja0J1ZmZlckdlb21ldHJ5SW50ZXJzZWN0aW9uKCByYXksIHBvc2l0aW9uLCBub3JtYWwsIHV2LCB1djEsIGEsIGIsIGMsIHNpZGUsIG5lYXIsIGZhciApIHtcblxuXHRfdkEuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggcG9zaXRpb24sIGEgKTtcblx0X3ZCLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHBvc2l0aW9uLCBiICk7XG5cdF92Qy5mcm9tQnVmZmVyQXR0cmlidXRlKCBwb3NpdGlvbiwgYyApO1xuXG5cdGNvbnN0IGludGVyc2VjdGlvbiA9IGNoZWNrSW50ZXJzZWN0aW9uKCByYXksIF92QSwgX3ZCLCBfdkMsIF9pbnRlcnNlY3Rpb25Qb2ludCwgc2lkZSwgbmVhciwgZmFyICk7XG5cblx0aWYgKCBpbnRlcnNlY3Rpb24gKSB7XG5cblx0XHRpZiAoIHV2ICkge1xuXG5cdFx0XHRfdXZBLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2LCBhICk7XG5cdFx0XHRfdXZCLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2LCBiICk7XG5cdFx0XHRfdXZDLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2LCBjICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi51diA9IG5ldyBWZWN0b3IyKCk7XG5cdFx0XHRjb25zdCByZXMgPSBUcmlhbmdsZS5nZXRJbnRlcnBvbGF0aW9uKCBfaW50ZXJzZWN0aW9uUG9pbnQsIF92QSwgX3ZCLCBfdkMsIF91dkEsIF91dkIsIF91dkMsIGludGVyc2VjdGlvbi51diApO1xuXHRcdFx0aWYgKCAhIElTX0dUX1JFVklTSU9OXzE2OSApIHtcblxuXHRcdFx0XHRpbnRlcnNlY3Rpb24udXYgPSByZXM7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdGlmICggdXYxICkge1xuXG5cdFx0XHRfdXZBLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2MSwgYSApO1xuXHRcdFx0X3V2Qi5mcm9tQnVmZmVyQXR0cmlidXRlKCB1djEsIGIgKTtcblx0XHRcdF91dkMuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggdXYxLCBjICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi51djEgPSBuZXcgVmVjdG9yMigpO1xuXHRcdFx0Y29uc3QgcmVzID0gVHJpYW5nbGUuZ2V0SW50ZXJwb2xhdGlvbiggX2ludGVyc2VjdGlvblBvaW50LCBfdkEsIF92QiwgX3ZDLCBfdXZBLCBfdXZCLCBfdXZDLCBpbnRlcnNlY3Rpb24udXYxICk7XG5cdFx0XHRpZiAoICEgSVNfR1RfUkVWSVNJT05fMTY5ICkge1xuXG5cdFx0XHRcdGludGVyc2VjdGlvbi51djEgPSByZXM7XG5cblx0XHRcdH1cblxuXHRcdFx0aWYgKCBJU19MVF9SRVZJU0lPTl8xNjEgKSB7XG5cblx0XHRcdFx0aW50ZXJzZWN0aW9uLnV2MiA9IGludGVyc2VjdGlvbi51djE7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdGlmICggbm9ybWFsICkge1xuXG5cdFx0XHRfbm9ybWFsQS5mcm9tQnVmZmVyQXR0cmlidXRlKCBub3JtYWwsIGEgKTtcblx0XHRcdF9ub3JtYWxCLmZyb21CdWZmZXJBdHRyaWJ1dGUoIG5vcm1hbCwgYiApO1xuXHRcdFx0X25vcm1hbEMuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggbm9ybWFsLCBjICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi5ub3JtYWwgPSBuZXcgVmVjdG9yMygpO1xuXHRcdFx0Y29uc3QgcmVzID0gVHJpYW5nbGUuZ2V0SW50ZXJwb2xhdGlvbiggX2ludGVyc2VjdGlvblBvaW50LCBfdkEsIF92QiwgX3ZDLCBfbm9ybWFsQSwgX25vcm1hbEIsIF9ub3JtYWxDLCBpbnRlcnNlY3Rpb24ubm9ybWFsICk7XG5cdFx0XHRpZiAoIGludGVyc2VjdGlvbi5ub3JtYWwuZG90KCByYXkuZGlyZWN0aW9uICkgPiAwICkge1xuXG5cdFx0XHRcdGludGVyc2VjdGlvbi5ub3JtYWwubXVsdGlwbHlTY2FsYXIoIC0gMSApO1xuXG5cdFx0XHR9XG5cblx0XHRcdGlmICggISBJU19HVF9SRVZJU0lPTl8xNjkgKSB7XG5cblx0XHRcdFx0aW50ZXJzZWN0aW9uLm5vcm1hbCA9IHJlcztcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Y29uc3QgZmFjZSA9IHtcblx0XHRcdGE6IGEsXG5cdFx0XHRiOiBiLFxuXHRcdFx0YzogYyxcblx0XHRcdG5vcm1hbDogbmV3IFZlY3RvcjMoKSxcblx0XHRcdG1hdGVyaWFsSW5kZXg6IDBcblx0XHR9O1xuXG5cdFx0VHJpYW5nbGUuZ2V0Tm9ybWFsKCBfdkEsIF92QiwgX3ZDLCBmYWNlLm5vcm1hbCApO1xuXG5cdFx0aW50ZXJzZWN0aW9uLmZhY2UgPSBmYWNlO1xuXHRcdGludGVyc2VjdGlvbi5mYWNlSW5kZXggPSBhO1xuXG5cdFx0aWYgKCBJU19HVF9SRVZJU0lPTl8xNjkgKSB7XG5cblx0XHRcdGNvbnN0IGJhcnljb29yZCA9IG5ldyBWZWN0b3IzKCk7XG5cdFx0XHRUcmlhbmdsZS5nZXRCYXJ5Y29vcmQoIF9pbnRlcnNlY3Rpb25Qb2ludCwgX3ZBLCBfdkIsIF92QywgYmFyeWNvb3JkICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi5iYXJ5Y29vcmQgPSBiYXJ5Y29vcmQ7XG5cblx0XHR9XG5cblx0fVxuXG5cdHJldHVybiBpbnRlcnNlY3Rpb247XG5cbn1cblxuZnVuY3Rpb24gZ2V0U2lkZSggbWF0ZXJpYWxPclNpZGUgKSB7XG5cblx0cmV0dXJuIG1hdGVyaWFsT3JTaWRlICYmIG1hdGVyaWFsT3JTaWRlLmlzTWF0ZXJpYWwgPyBtYXRlcmlhbE9yU2lkZS5zaWRlIDogbWF0ZXJpYWxPclNpZGU7XG5cbn1cblxuLy8gaHR0cHM6Ly9naXRodWIuY29tL21yZG9vYi90aHJlZS5qcy9ibG9iLzBhYTg3Yzk5OWZlNjFlMjE2YzExMzNmYmE3YTk1NzcyYjUwM2VkZGYvc3JjL29iamVjdHMvTWVzaC5qcyNMMjU4XG5leHBvcnQgZnVuY3Rpb24gaW50ZXJzZWN0VHJpKCBnZW9tZXRyeSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgdHJpLCBpbnRlcnNlY3Rpb25zLCBuZWFyLCBmYXIgKSB7XG5cblx0Y29uc3QgdHJpT2Zmc2V0ID0gdHJpICogMztcblx0bGV0IGEgPSB0cmlPZmZzZXQgKyAwO1xuXHRsZXQgYiA9IHRyaU9mZnNldCArIDE7XG5cdGxldCBjID0gdHJpT2Zmc2V0ICsgMjtcblxuXHRjb25zdCB7IGluZGV4LCBncm91cHMgfSA9IGdlb21ldHJ5O1xuXHRpZiAoIGdlb21ldHJ5LmluZGV4ICkge1xuXG5cdFx0YSA9IGluZGV4LmdldFgoIGEgKTtcblx0XHRiID0gaW5kZXguZ2V0WCggYiApO1xuXHRcdGMgPSBpbmRleC5nZXRYKCBjICk7XG5cblx0fVxuXG5cdGNvbnN0IHsgcG9zaXRpb24sIG5vcm1hbCwgdXYsIHV2MSB9ID0gZ2VvbWV0cnkuYXR0cmlidXRlcztcblx0aWYgKCBBcnJheS5pc0FycmF5KCBtYXRlcmlhbE9yU2lkZSApICkge1xuXG5cdFx0Ly8gY2hlY2sgd2hpY2ggZ3JvdXBzIGEgdHJpYW5nbGUgaXMgcHJlc2VudCBpbiBhbmQgcnVuIHRoZSBpbnRlcnNlY3Rpb25zXG5cdFx0Ly8gVE9ETzogd2Ugc2hvdWxkbid0IG5lZWQgdG8gcnVuIGFuZCBpbnRlcnNlY3Rpb24gdGVzdCBtdWx0aXBsZSB0aW1lc1xuXHRcdGNvbnN0IGZpcnN0SW5kZXggPSB0cmkgKiAzO1xuXHRcdGZvciAoIGxldCBpID0gMCwgbCA9IGdyb3Vwcy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCB7IHN0YXJ0LCBjb3VudCwgbWF0ZXJpYWxJbmRleCB9ID0gZ3JvdXBzWyBpIF07XG5cdFx0XHRpZiAoIGZpcnN0SW5kZXggPj0gc3RhcnQgJiYgZmlyc3RJbmRleCA8IHN0YXJ0ICsgY291bnQgKSB7XG5cblx0XHRcdFx0Y29uc3Qgc2lkZSA9IGdldFNpZGUoIG1hdGVyaWFsT3JTaWRlWyBtYXRlcmlhbEluZGV4IF0gKTtcblx0XHRcdFx0Y29uc3QgaW50ZXJzZWN0aW9uID0gY2hlY2tCdWZmZXJHZW9tZXRyeUludGVyc2VjdGlvbiggcmF5LCBwb3NpdGlvbiwgbm9ybWFsLCB1diwgdXYxLCBhLCBiLCBjLCBzaWRlLCBuZWFyLCBmYXIgKTtcblx0XHRcdFx0aWYgKCBpbnRlcnNlY3Rpb24gKSB7XG5cblx0XHRcdFx0XHRpbnRlcnNlY3Rpb24uZmFjZUluZGV4ID0gdHJpO1xuXHRcdFx0XHRcdGludGVyc2VjdGlvbi5mYWNlLm1hdGVyaWFsSW5kZXggPSBtYXRlcmlhbEluZGV4O1xuXG5cdFx0XHRcdFx0aWYgKCBpbnRlcnNlY3Rpb25zICkge1xuXG5cdFx0XHRcdFx0XHRpbnRlcnNlY3Rpb25zLnB1c2goIGludGVyc2VjdGlvbiApO1xuXG5cdFx0XHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRcdFx0cmV0dXJuIGludGVyc2VjdGlvbjtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9IGVsc2Uge1xuXG5cdFx0Ly8gcnVuIHRoZSBpbnRlcnNlY3Rpb24gZm9yIHRoZSBzaW5nbGUgbWF0ZXJpYWxcblx0XHRjb25zdCBzaWRlID0gZ2V0U2lkZSggbWF0ZXJpYWxPclNpZGUgKTtcblx0XHRjb25zdCBpbnRlcnNlY3Rpb24gPSBjaGVja0J1ZmZlckdlb21ldHJ5SW50ZXJzZWN0aW9uKCByYXksIHBvc2l0aW9uLCBub3JtYWwsIHV2LCB1djEsIGEsIGIsIGMsIHNpZGUsIG5lYXIsIGZhciApO1xuXHRcdGlmICggaW50ZXJzZWN0aW9uICkge1xuXG5cdFx0XHRpbnRlcnNlY3Rpb24uZmFjZUluZGV4ID0gdHJpO1xuXHRcdFx0aW50ZXJzZWN0aW9uLmZhY2UubWF0ZXJpYWxJbmRleCA9IDA7XG5cblx0XHRcdGlmICggaW50ZXJzZWN0aW9ucyApIHtcblxuXHRcdFx0XHRpbnRlcnNlY3Rpb25zLnB1c2goIGludGVyc2VjdGlvbiApO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdHJldHVybiBpbnRlcnNlY3Rpb247XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIG51bGw7XG5cbn1cbiIsICIvKiogQGltcG9ydCB7IEJ1ZmZlckdlb21ldHJ5IH0gZnJvbSAndGhyZWUnICovXG5pbXBvcnQgeyBWZWN0b3IyLCBWZWN0b3IzLCBUcmlhbmdsZSB9IGZyb20gJ3RocmVlJztcblxuLy8gc2V0cyB0aGUgdmVydGljZXMgb2YgdHJpYW5nbGUgYHRyaWAgd2l0aCB0aGUgMyB2ZXJ0aWNlcyBhZnRlciBpXG5leHBvcnQgZnVuY3Rpb24gc2V0VHJpYW5nbGUoIHRyaSwgaSwgaW5kZXgsIHBvcyApIHtcblxuXHRjb25zdCB0YSA9IHRyaS5hO1xuXHRjb25zdCB0YiA9IHRyaS5iO1xuXHRjb25zdCB0YyA9IHRyaS5jO1xuXG5cdGxldCBpMCA9IGk7XG5cdGxldCBpMSA9IGkgKyAxO1xuXHRsZXQgaTIgPSBpICsgMjtcblx0aWYgKCBpbmRleCApIHtcblxuXHRcdGkwID0gaW5kZXguZ2V0WCggaTAgKTtcblx0XHRpMSA9IGluZGV4LmdldFgoIGkxICk7XG5cdFx0aTIgPSBpbmRleC5nZXRYKCBpMiApO1xuXG5cdH1cblxuXHR0YS54ID0gcG9zLmdldFgoIGkwICk7XG5cdHRhLnkgPSBwb3MuZ2V0WSggaTAgKTtcblx0dGEueiA9IHBvcy5nZXRaKCBpMCApO1xuXG5cdHRiLnggPSBwb3MuZ2V0WCggaTEgKTtcblx0dGIueSA9IHBvcy5nZXRZKCBpMSApO1xuXHR0Yi56ID0gcG9zLmdldFooIGkxICk7XG5cblx0dGMueCA9IHBvcy5nZXRYKCBpMiApO1xuXHR0Yy55ID0gcG9zLmdldFkoIGkyICk7XG5cdHRjLnogPSBwb3MuZ2V0WiggaTIgKTtcblxufVxuXG5jb25zdCB0ZW1wVjEgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IHRlbXBWMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgdGVtcFYzID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wVVYxID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCB0ZW1wVVYyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCB0ZW1wVVYzID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5cbi8qKlxuICogQHR5cGVkZWYge09iamVjdH0gSGl0VHJpYW5nbGVJbmZvXG4gKiBAcHJvcGVydHkge3sgYTogbnVtYmVyLCBiOiBudW1iZXIsIGM6IG51bWJlciwgbWF0ZXJpYWxJbmRleDogbnVtYmVyLCBub3JtYWw6IFZlY3RvcjMgfX0gZmFjZVxuICogICBUcmlhbmdsZSB2ZXJ0ZXggaW5kaWNlcywgbWF0ZXJpYWwgaW5kZXgsIGFuZCBmYWNlIG5vcm1hbC5cbiAqIEBwcm9wZXJ0eSB7VmVjdG9yMnxudWxsfSB1diAtIFVWIGNvb3JkaW5hdGVzIGF0IHRoZSBoaXQgcG9pbnQsIG9yIGBudWxsYCBpZiBubyBVViBhdHRyaWJ1dGUgaXMgcHJlc2VudC5cbiAqIEBwcm9wZXJ0eSB7VmVjdG9yM30gYmFyeWNvb3JkIC0gQmFyeWNlbnRyaWMgY29vcmRpbmF0ZXMgb2YgdGhlIGhpdCBwb2ludCB3aXRoaW4gdGhlIHRyaWFuZ2xlLlxuICovXG5cbi8qKlxuICogQ29tcHV0ZXMgaGl0LXBvaW50IGluZm9ybWF0aW9uIGZvciBhIHBvaW50IG9uIGEgdHJpYW5nbGUgd2l0aGluIGEgYEJ1ZmZlckdlb21ldHJ5YC4gUmV0dXJuc1xuICogdGhlIGZhY2UgdmVydGV4IGluZGljZXMsIGZhY2Ugbm9ybWFsLCBtYXRlcmlhbCBpbmRleCwgVVYgY29vcmRpbmF0ZXMsIGFuZCBiYXJ5Y2VudHJpYyBjb29yZGluYXRlcy5cbiAqIFVzZWZ1bCBmb3IgcmV0cmlldmluZyBkZXRhaWxlZCBoaXQgZGF0YSBhZnRlciBhIGNhbGwgdG8gYE1lc2hCVkguY2xvc2VzdFBvaW50VG9Qb2ludGAgb3JcbiAqIGBNZXNoQlZILmNsb3Nlc3RQb2ludFRvR2VvbWV0cnlgLlxuICpcbiAqIEBzZWN0aW9uIEZ1bmN0aW9uc1xuICogQHBhcmFtIHtWZWN0b3IzfSBwb2ludCAtIFRoZSBwb2ludCBvbiB0aGUgdHJpYW5nbGUgc3VyZmFjZSAoaW4gdGhlIGdlb21ldHJ5J3MgbG9jYWwgc3BhY2UpLlxuICogQHBhcmFtIHtCdWZmZXJHZW9tZXRyeX0gZ2VvbWV0cnkgLSBUaGUgZ2VvbWV0cnkgY29udGFpbmluZyB0aGUgdHJpYW5nbGUuXG4gKiBAcGFyYW0ge251bWJlcn0gdHJpYW5nbGVJbmRleCAtIFRoZSBpbmRleCBvZiB0aGUgdHJpYW5nbGUgd2l0aGluIHRoZSBnZW9tZXRyeS5cbiAqIEBwYXJhbSB7SGl0VHJpYW5nbGVJbmZvfSBbdGFyZ2V0XSAtIE9wdGlvbmFsIG9iamVjdCB0byB3cml0ZSByZXN1bHRzIGludG8uIFJldXNlcyBleGlzdGluZ1xuICogICBgZmFjZWAsIGB1dmAsIGFuZCBgYmFyeWNvb3JkYCBzdWItb2JqZWN0cyBpZiBwcmVzZW50LlxuICogQHJldHVybnMge0hpdFRyaWFuZ2xlSW5mb31cbiAqL1xuZXhwb3J0IGZ1bmN0aW9uIGdldFRyaWFuZ2xlSGl0UG9pbnRJbmZvKCBwb2ludCwgZ2VvbWV0cnksIHRyaWFuZ2xlSW5kZXgsIHRhcmdldCApIHtcblxuXHRjb25zdCBpbmRpY2VzID0gZ2VvbWV0cnkuZ2V0SW5kZXgoKS5hcnJheTtcblx0Y29uc3QgcG9zaXRpb25zID0gZ2VvbWV0cnkuZ2V0QXR0cmlidXRlKCAncG9zaXRpb24nICk7XG5cdGNvbnN0IHV2cyA9IGdlb21ldHJ5LmdldEF0dHJpYnV0ZSggJ3V2JyApO1xuXG5cdGNvbnN0IGEgPSBpbmRpY2VzWyB0cmlhbmdsZUluZGV4ICogMyBdO1xuXHRjb25zdCBiID0gaW5kaWNlc1sgdHJpYW5nbGVJbmRleCAqIDMgKyAxIF07XG5cdGNvbnN0IGMgPSBpbmRpY2VzWyB0cmlhbmdsZUluZGV4ICogMyArIDIgXTtcblxuXHR0ZW1wVjEuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggcG9zaXRpb25zLCBhICk7XG5cdHRlbXBWMi5mcm9tQnVmZmVyQXR0cmlidXRlKCBwb3NpdGlvbnMsIGIgKTtcblx0dGVtcFYzLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHBvc2l0aW9ucywgYyApO1xuXG5cdC8vIGZpbmQgdGhlIGFzc29jaWF0ZWQgbWF0ZXJpYWwgaW5kZXhcblx0bGV0IG1hdGVyaWFsSW5kZXggPSAwO1xuXHRjb25zdCBncm91cHMgPSBnZW9tZXRyeS5ncm91cHM7XG5cdGNvbnN0IGZpcnN0VmVydGV4SW5kZXggPSB0cmlhbmdsZUluZGV4ICogMztcblx0Zm9yICggbGV0IGkgPSAwLCBsID0gZ3JvdXBzLmxlbmd0aDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRjb25zdCBncm91cCA9IGdyb3Vwc1sgaSBdO1xuXHRcdGNvbnN0IHsgc3RhcnQsIGNvdW50IH0gPSBncm91cDtcblx0XHRpZiAoIGZpcnN0VmVydGV4SW5kZXggPj0gc3RhcnQgJiYgZmlyc3RWZXJ0ZXhJbmRleCA8IHN0YXJ0ICsgY291bnQgKSB7XG5cblx0XHRcdG1hdGVyaWFsSW5kZXggPSBncm91cC5tYXRlcmlhbEluZGV4O1xuXHRcdFx0YnJlYWs7XG5cblx0XHR9XG5cblx0fVxuXG5cdC8vIGV4dHJhY3QgYmFyeWNvb3JkXG5cdGNvbnN0IGJhcnljb29yZCA9IHRhcmdldCAmJiB0YXJnZXQuYmFyeWNvb3JkID8gdGFyZ2V0LmJhcnljb29yZCA6IG5ldyBWZWN0b3IzKCk7XG5cdFRyaWFuZ2xlLmdldEJhcnljb29yZCggcG9pbnQsIHRlbXBWMSwgdGVtcFYyLCB0ZW1wVjMsIGJhcnljb29yZCApO1xuXG5cdC8vIGV4dHJhY3QgdXZzXG5cdGxldCB1diA9IG51bGw7XG5cdGlmICggdXZzICkge1xuXG5cdFx0dGVtcFVWMS5mcm9tQnVmZmVyQXR0cmlidXRlKCB1dnMsIGEgKTtcblx0XHR0ZW1wVVYyLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2cywgYiApO1xuXHRcdHRlbXBVVjMuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggdXZzLCBjICk7XG5cblx0XHRpZiAoIHRhcmdldCAmJiB0YXJnZXQudXYgKSB1diA9IHRhcmdldC51djtcblx0XHRlbHNlIHV2ID0gbmV3IFZlY3RvcjIoKTtcblxuXHRcdFRyaWFuZ2xlLmdldEludGVycG9sYXRpb24oIHBvaW50LCB0ZW1wVjEsIHRlbXBWMiwgdGVtcFYzLCB0ZW1wVVYxLCB0ZW1wVVYyLCB0ZW1wVVYzLCB1diApO1xuXG5cdH1cblxuXHQvLyBhZGp1c3QgdGhlIHByb3ZpZGVkIHRhcmdldCBvciBjcmVhdGUgYSBuZXcgb25lXG5cdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0aWYgKCAhIHRhcmdldC5mYWNlICkgdGFyZ2V0LmZhY2UgPSB7IH07XG5cdFx0dGFyZ2V0LmZhY2UuYSA9IGE7XG5cdFx0dGFyZ2V0LmZhY2UuYiA9IGI7XG5cdFx0dGFyZ2V0LmZhY2UuYyA9IGM7XG5cdFx0dGFyZ2V0LmZhY2UubWF0ZXJpYWxJbmRleCA9IG1hdGVyaWFsSW5kZXg7XG5cdFx0aWYgKCAhIHRhcmdldC5mYWNlLm5vcm1hbCApIHRhcmdldC5mYWNlLm5vcm1hbCA9IG5ldyBWZWN0b3IzKCk7XG5cdFx0VHJpYW5nbGUuZ2V0Tm9ybWFsKCB0ZW1wVjEsIHRlbXBWMiwgdGVtcFYzLCB0YXJnZXQuZmFjZS5ub3JtYWwgKTtcblxuXHRcdGlmICggdXYgKSB0YXJnZXQudXYgPSB1djtcblx0XHR0YXJnZXQuYmFyeWNvb3JkID0gYmFyeWNvb3JkO1xuXG5cdFx0cmV0dXJuIHRhcmdldDtcblxuXHR9IGVsc2Uge1xuXG5cdFx0cmV0dXJuIHtcblx0XHRcdGZhY2U6IHtcblx0XHRcdFx0YTogYSxcblx0XHRcdFx0YjogYixcblx0XHRcdFx0YzogYyxcblx0XHRcdFx0bWF0ZXJpYWxJbmRleDogbWF0ZXJpYWxJbmRleCxcblx0XHRcdFx0bm9ybWFsOiBUcmlhbmdsZS5nZXROb3JtYWwoIHRlbXBWMSwgdGVtcFYyLCB0ZW1wVjMsIG5ldyBWZWN0b3IzKCkgKVxuXHRcdFx0fSxcblx0XHRcdHV2OiB1dixcblx0XHRcdGJhcnljb29yZDogYmFyeWNvb3JkLFxuXHRcdH07XG5cblx0fVxuXG59XG4iLCAiaW1wb3J0IHsgaW50ZXJzZWN0VHJpIH0gZnJvbSAnLi4vLi4vdXRpbHMvVGhyZWVSYXlJbnRlcnNlY3RVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiaXRlcmF0aW9uVXRpbHMudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5mdW5jdGlvbiBpbnRlcnNlY3RUcmlzKCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIGludGVyc2VjdGlvbnMsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGVuZCA9IG9mZnNldCArIGNvdW50OyBpIDwgZW5kOyBpICsrICkge1xuXG5cblx0XHRpbnRlcnNlY3RUcmkoIGdlb21ldHJ5LCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpLCBpbnRlcnNlY3Rpb25zLCBuZWFyLCBmYXIgKTtcblxuXG5cdH1cblxufVxuXG5mdW5jdGlvbiBpbnRlcnNlY3RDbG9zZXN0VHJpKCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0bGV0IGRpc3QgPSBJbmZpbml0eTtcblx0bGV0IHJlcyA9IG51bGw7XG5cdGZvciAoIGxldCBpID0gb2Zmc2V0LCBlbmQgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGVuZDsgaSArKyApIHtcblxuXHRcdGxldCBpbnRlcnNlY3Rpb247XG5cblx0XHRpbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RUcmkoIGdlb21ldHJ5LCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpLCBudWxsLCBuZWFyLCBmYXIgKTtcblxuXG5cdFx0aWYgKCBpbnRlcnNlY3Rpb24gJiYgaW50ZXJzZWN0aW9uLmRpc3RhbmNlIDwgZGlzdCApIHtcblxuXHRcdFx0cmVzID0gaW50ZXJzZWN0aW9uO1xuXHRcdFx0ZGlzdCA9IGludGVyc2VjdGlvbi5kaXN0YW5jZTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIHJlcztcblxufVxuXG5mdW5jdGlvbiBpdGVyYXRlT3ZlclRyaWFuZ2xlcyhcblx0b2Zmc2V0LFxuXHRjb3VudCxcblx0YnZoLFxuXHRpbnRlcnNlY3RzVHJpYW5nbGVGdW5jLFxuXHRjb250YWluZWQsXG5cdGRlcHRoLFxuXHR0cmlhbmdsZVxuKSB7XG5cblx0Y29uc3QgeyBnZW9tZXRyeSB9ID0gYnZoO1xuXHRjb25zdCB7IGluZGV4IH0gPSBnZW9tZXRyeTtcblx0Y29uc3QgcG9zID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRsZXQgdHJpO1xuXG5cdFx0dHJpID0gaTtcblxuXHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZSwgdHJpICogMywgaW5kZXgsIHBvcyApO1xuXHRcdHRyaWFuZ2xlLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdGlmICggaW50ZXJzZWN0c1RyaWFuZ2xlRnVuYyggdHJpYW5nbGUsIHRyaSwgY29udGFpbmVkLCBkZXB0aCApICkge1xuXG5cdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIGZhbHNlO1xuXG59XG5cbmV4cG9ydCB7IGludGVyc2VjdENsb3Nlc3RUcmksIGludGVyc2VjdFRyaXMsIGl0ZXJhdGVPdmVyVHJpYW5nbGVzIH07XG4iLCAiaW1wb3J0IHsgVUlOVDMyX1BFUl9OT0RFLCBCWVRFU19QRVJfTk9ERSB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5pbXBvcnQgeyBJU19MRUFGLCBPRkZTRVQsIENPVU5ULCBMRUZUX05PREUsIFJJR0hUX05PREUgfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cbi8qIFRoaXMgZmlsZSBpcyBnZW5lcmF0ZWQgZnJvbSBcInJlZml0LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuZnVuY3Rpb24gcmVmaXQoIGJ2aCwgbm9kZUluZGljZXMgPSBudWxsICkge1xuXG5cdGlmICggbm9kZUluZGljZXMgJiYgQXJyYXkuaXNBcnJheSggbm9kZUluZGljZXMgKSApIHtcblxuXHRcdG5vZGVJbmRpY2VzID0gbmV3IFNldCggbm9kZUluZGljZXMgKTtcblxuXHR9XG5cblx0Y29uc3QgZ2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdGNvbnN0IGluZGV4QXJyID0gZ2VvbWV0cnkuaW5kZXggPyBnZW9tZXRyeS5pbmRleC5hcnJheSA6IG51bGw7XG5cdGNvbnN0IHBvc0F0dHIgPSBnZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXG5cdGxldCBidWZmZXIsIHVpbnQzMkFycmF5LCB1aW50MTZBcnJheSwgZmxvYXQzMkFycmF5O1xuXHRsZXQgYnl0ZU9mZnNldCA9IDA7XG5cdGNvbnN0IHJvb3RzID0gYnZoLl9yb290cztcblx0Zm9yICggbGV0IGkgPSAwLCBsID0gcm9vdHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdGJ1ZmZlciA9IHJvb3RzWyBpIF07XG5cdFx0dWludDMyQXJyYXkgPSBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApO1xuXHRcdHVpbnQxNkFycmF5ID0gbmV3IFVpbnQxNkFycmF5KCBidWZmZXIgKTtcblx0XHRmbG9hdDMyQXJyYXkgPSBuZXcgRmxvYXQzMkFycmF5KCBidWZmZXIgKTtcblxuXHRcdF90cmF2ZXJzZSggMCwgYnl0ZU9mZnNldCApO1xuXHRcdGJ5dGVPZmZzZXQgKz0gYnVmZmVyLmJ5dGVMZW5ndGg7XG5cblx0fVxuXG5cdGZ1bmN0aW9uIF90cmF2ZXJzZSggbm9kZUluZGV4MzIsIGJ5dGVPZmZzZXQsIGZvcmNlID0gZmFsc2UgKSB7XG5cblx0XHRjb25zdCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblx0XHRpZiAoIElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdFx0Y29uc3QgY291bnQgPSBDT1VOVCggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cblx0XHRcdGxldCBtaW54ID0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWlueSA9IEluZmluaXR5O1xuXHRcdFx0bGV0IG1pbnogPSBJbmZpbml0eTtcblx0XHRcdGxldCBtYXh4ID0gLSBJbmZpbml0eTtcblx0XHRcdGxldCBtYXh5ID0gLSBJbmZpbml0eTtcblx0XHRcdGxldCBtYXh6ID0gLSBJbmZpbml0eTtcblxuXG5cdFx0XHRmb3IgKCBsZXQgaSA9IDMgKiBvZmZzZXQsIGwgPSAzICogKCBvZmZzZXQgKyBjb3VudCApOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0XHRsZXQgaW5kZXggPSBpbmRleEFyclsgaSBdO1xuXHRcdFx0XHRjb25zdCB4ID0gcG9zQXR0ci5nZXRYKCBpbmRleCApO1xuXHRcdFx0XHRjb25zdCB5ID0gcG9zQXR0ci5nZXRZKCBpbmRleCApO1xuXHRcdFx0XHRjb25zdCB6ID0gcG9zQXR0ci5nZXRaKCBpbmRleCApO1xuXG5cdFx0XHRcdGlmICggeCA8IG1pbnggKSBtaW54ID0geDtcblx0XHRcdFx0aWYgKCB4ID4gbWF4eCApIG1heHggPSB4O1xuXG5cdFx0XHRcdGlmICggeSA8IG1pbnkgKSBtaW55ID0geTtcblx0XHRcdFx0aWYgKCB5ID4gbWF4eSApIG1heHkgPSB5O1xuXG5cdFx0XHRcdGlmICggeiA8IG1pbnogKSBtaW56ID0gejtcblx0XHRcdFx0aWYgKCB6ID4gbWF4eiApIG1heHogPSB6O1xuXG5cdFx0XHR9XG5cblxuXHRcdFx0aWYgKFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdICE9PSBtaW54IHx8XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAxIF0gIT09IG1pbnkgfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDIgXSAhPT0gbWlueiB8fFxuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gIT09IG1heHggfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDQgXSAhPT0gbWF4eSB8fFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNSBdICE9PSBtYXh6XG5cdFx0XHQpIHtcblxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdID0gbWlueDtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDEgXSA9IG1pbnk7XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAyIF0gPSBtaW56O1xuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gPSBtYXh4O1xuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNCBdID0gbWF4eTtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDUgXSA9IG1heHo7XG5cblx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdFx0Ly8gdGhlIGlkZW50aWZ5aW5nIG5vZGUgaW5kaWNlcyBwcm92aWRlZCBieSB0aGUgc2hhcGVjYXN0IGZ1bmN0aW9uIGluY2x1ZGUgb2Zmc2V0cyBvZiBhbGxcblx0XHRcdC8vIHJvb3QgYnVmZmVycyB0byBndWFyYW50ZWUgdGhleSdyZSB1bmlxdWUgYmV0d2VlbiByb290cyBzbyBvZmZzZXQgbGVmdCBhbmQgcmlnaHQgaW5kaWNlcyBoZXJlLlxuXHRcdFx0bGV0IGZvcmNlQ2hpbGRyZW4gPSBmb3JjZTtcblx0XHRcdGxldCBpbmNsdWRlc0xlZnQgPSBmYWxzZTtcblx0XHRcdGxldCBpbmNsdWRlc1JpZ2h0ID0gZmFsc2U7XG5cblx0XHRcdGlmICggbm9kZUluZGljZXMgKSB7XG5cblx0XHRcdFx0Ly8gaWYgd2Ugc2VlIHRoYXQgbmVpdGhlciB0aGUgbGVmdCBvciByaWdodCBjaGlsZCBhcmUgaW5jbHVkZWQgaW4gdGhlIHNldCB0aGF0IG5lZWQgdG8gYmUgdXBkYXRlZFxuXHRcdFx0XHQvLyB0aGVuIHdlIGFzc3VtZSB0aGF0IGFsbCBjaGlsZHJlbiBuZWVkIHRvIGJlIHVwZGF0ZWQuXG5cdFx0XHRcdGlmICggISBmb3JjZUNoaWxkcmVuICkge1xuXG5cdFx0XHRcdFx0Y29uc3QgbGVmdE5vZGVJZCA9IGxlZnQgLyBVSU5UMzJfUEVSX05PREUgKyBieXRlT2Zmc2V0IC8gQllURVNfUEVSX05PREU7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHROb2RlSWQgPSByaWdodCAvIFVJTlQzMl9QRVJfTk9ERSArIGJ5dGVPZmZzZXQgLyBCWVRFU19QRVJfTk9ERTtcblx0XHRcdFx0XHRpbmNsdWRlc0xlZnQgPSBub2RlSW5kaWNlcy5oYXMoIGxlZnROb2RlSWQgKTtcblx0XHRcdFx0XHRpbmNsdWRlc1JpZ2h0ID0gbm9kZUluZGljZXMuaGFzKCByaWdodE5vZGVJZCApO1xuXHRcdFx0XHRcdGZvcmNlQ2hpbGRyZW4gPSAhIGluY2x1ZGVzTGVmdCAmJiAhIGluY2x1ZGVzUmlnaHQ7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdGluY2x1ZGVzTGVmdCA9IHRydWU7XG5cdFx0XHRcdGluY2x1ZGVzUmlnaHQgPSB0cnVlO1xuXG5cdFx0XHR9XG5cblx0XHRcdGNvbnN0IHRyYXZlcnNlTGVmdCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNMZWZ0O1xuXHRcdFx0Y29uc3QgdHJhdmVyc2VSaWdodCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNSaWdodDtcblxuXHRcdFx0bGV0IGxlZnRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VMZWZ0ICkge1xuXG5cdFx0XHRcdGxlZnRDaGFuZ2UgPSBfdHJhdmVyc2UoIGxlZnQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRsZXQgcmlnaHRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VSaWdodCApIHtcblxuXHRcdFx0XHRyaWdodENoYW5nZSA9IF90cmF2ZXJzZSggcmlnaHQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRjb25zdCBkaWRDaGFuZ2UgPSBsZWZ0Q2hhbmdlIHx8IHJpZ2h0Q2hhbmdlO1xuXHRcdFx0aWYgKCBkaWRDaGFuZ2UgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IGxlZnRfaSA9IGxlZnQgKyBpO1xuXHRcdFx0XHRcdGNvbnN0IHJpZ2h0X2kgPSByaWdodCArIGk7XG5cdFx0XHRcdFx0Y29uc3QgbWluTGVmdFZhbHVlID0gZmxvYXQzMkFycmF5WyBsZWZ0X2kgXTtcblx0XHRcdFx0XHRjb25zdCBtYXhMZWZ0VmFsdWUgPSBmbG9hdDMyQXJyYXlbIGxlZnRfaSArIDMgXTtcblx0XHRcdFx0XHRjb25zdCBtaW5SaWdodFZhbHVlID0gZmxvYXQzMkFycmF5WyByaWdodF9pIF07XG5cdFx0XHRcdFx0Y29uc3QgbWF4UmlnaHRWYWx1ZSA9IGZsb2F0MzJBcnJheVsgcmlnaHRfaSArIDMgXTtcblxuXHRcdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyBpIF0gPSBtaW5MZWZ0VmFsdWUgPCBtaW5SaWdodFZhbHVlID8gbWluTGVmdFZhbHVlIDogbWluUmlnaHRWYWx1ZTtcblx0XHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgaSArIDMgXSA9IG1heExlZnRWYWx1ZSA+IG1heFJpZ2h0VmFsdWUgPyBtYXhMZWZ0VmFsdWUgOiBtYXhSaWdodFZhbHVlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gZGlkQ2hhbmdlO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5leHBvcnQgeyByZWZpdCB9O1xuIiwgIlxuZXhwb3J0IGZ1bmN0aW9uIGludGVyc2VjdHNOb2RlQm91bmRzKCBub2RlSW5kZXgzMiwgYXJyYXksIHJheSwgbmVhciwgZmFyICkge1xuXG5cdC8vIFRoaXMgZnVuY3Rpb24gcGVyZm9ybXMgaW50ZXJzZWN0aW9uIHRlc3RzIHNpbWlsYXIgdG8gUmF5LmludGVyc2VjdEJveCBpbiB0aHJlZS5qcyxcblx0Ly8gd2l0aCB0aGUgZGlmZmVyZW5jZSB0aGF0IHRoZSBib3ggdmFsdWVzIGFyZSByZWFkIGZyb20gYW4gYXJyYXkgdG8gaW1wcm92ZSBwZXJmb3JtYW5jZS5cblxuXHRsZXQgdG1pbiwgdG1heCwgdHltaW4sIHR5bWF4LCB0em1pbiwgdHptYXg7XG5cblx0Y29uc3QgaW52ZGlyeCA9IDEgLyByYXkuZGlyZWN0aW9uLngsXG5cdFx0aW52ZGlyeSA9IDEgLyByYXkuZGlyZWN0aW9uLnksXG5cdFx0aW52ZGlyeiA9IDEgLyByYXkuZGlyZWN0aW9uLno7XG5cblx0Y29uc3Qgb3ggPSByYXkub3JpZ2luLng7XG5cdGNvbnN0IG95ID0gcmF5Lm9yaWdpbi55O1xuXHRjb25zdCBveiA9IHJheS5vcmlnaW4uejtcblxuXHRsZXQgbWlueCA9IGFycmF5WyBub2RlSW5kZXgzMiBdO1xuXHRsZXQgbWF4eCA9IGFycmF5WyBub2RlSW5kZXgzMiArIDMgXTtcblxuXHRsZXQgbWlueSA9IGFycmF5WyBub2RlSW5kZXgzMiArIDEgXTtcblx0bGV0IG1heHkgPSBhcnJheVsgbm9kZUluZGV4MzIgKyAzICsgMSBdO1xuXG5cdGxldCBtaW56ID0gYXJyYXlbIG5vZGVJbmRleDMyICsgMiBdO1xuXHRsZXQgbWF4eiA9IGFycmF5WyBub2RlSW5kZXgzMiArIDMgKyAyIF07XG5cblx0aWYgKCBpbnZkaXJ4ID49IDAgKSB7XG5cblx0XHR0bWluID0gKCBtaW54IC0gb3ggKSAqIGludmRpcng7XG5cdFx0dG1heCA9ICggbWF4eCAtIG94ICkgKiBpbnZkaXJ4O1xuXG5cdH0gZWxzZSB7XG5cblx0XHR0bWluID0gKCBtYXh4IC0gb3ggKSAqIGludmRpcng7XG5cdFx0dG1heCA9ICggbWlueCAtIG94ICkgKiBpbnZkaXJ4O1xuXG5cdH1cblxuXHRpZiAoIGludmRpcnkgPj0gMCApIHtcblxuXHRcdHR5bWluID0gKCBtaW55IC0gb3kgKSAqIGludmRpcnk7XG5cdFx0dHltYXggPSAoIG1heHkgLSBveSApICogaW52ZGlyeTtcblxuXHR9IGVsc2Uge1xuXG5cdFx0dHltaW4gPSAoIG1heHkgLSBveSApICogaW52ZGlyeTtcblx0XHR0eW1heCA9ICggbWlueSAtIG95ICkgKiBpbnZkaXJ5O1xuXG5cdH1cblxuXHRpZiAoICggdG1pbiA+IHR5bWF4ICkgfHwgKCB0eW1pbiA+IHRtYXggKSApIHJldHVybiBmYWxzZTtcblxuXHRpZiAoIHR5bWluID4gdG1pbiB8fCBpc05hTiggdG1pbiApICkgdG1pbiA9IHR5bWluO1xuXG5cdGlmICggdHltYXggPCB0bWF4IHx8IGlzTmFOKCB0bWF4ICkgKSB0bWF4ID0gdHltYXg7XG5cblx0aWYgKCBpbnZkaXJ6ID49IDAgKSB7XG5cblx0XHR0em1pbiA9ICggbWlueiAtIG96ICkgKiBpbnZkaXJ6O1xuXHRcdHR6bWF4ID0gKCBtYXh6IC0gb3ogKSAqIGludmRpcno7XG5cblx0fSBlbHNlIHtcblxuXHRcdHR6bWluID0gKCBtYXh6IC0gb3ogKSAqIGludmRpcno7XG5cdFx0dHptYXggPSAoIG1pbnogLSBveiApICogaW52ZGlyejtcblxuXHR9XG5cblx0aWYgKCAoIHRtaW4gPiB0em1heCApIHx8ICggdHptaW4gPiB0bWF4ICkgKSByZXR1cm4gZmFsc2U7XG5cblx0aWYgKCB0em1pbiA+IHRtaW4gfHwgdG1pbiAhPT0gdG1pbiApIHRtaW4gPSB0em1pbjtcblxuXHRpZiAoIHR6bWF4IDwgdG1heCB8fCB0bWF4ICE9PSB0bWF4ICkgdG1heCA9IHR6bWF4O1xuXG5cdC8vcmV0dXJuIHBvaW50IGNsb3Nlc3QgdG8gdGhlIHJheSAocG9zaXRpdmUgc2lkZSlcblxuXHRyZXR1cm4gdG1pbiA8PSBmYXIgJiYgdG1heCA+PSBuZWFyO1xuXG59XG4iLCAiaW1wb3J0IHsgaW50ZXJzZWN0VHJpIH0gZnJvbSAnLi4vLi4vdXRpbHMvVGhyZWVSYXlJbnRlcnNlY3RVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiaXRlcmF0aW9uVXRpbHMudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5mdW5jdGlvbiBpbnRlcnNlY3RUcmlzX2luZGlyZWN0KCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIGludGVyc2VjdGlvbnMsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGVuZCA9IG9mZnNldCArIGNvdW50OyBpIDwgZW5kOyBpICsrICkge1xuXG5cdFx0bGV0IHZpID0gX2luZGlyZWN0QnVmZmVyID8gX2luZGlyZWN0QnVmZmVyWyBpIF0gOiBpO1xuXHRcdGludGVyc2VjdFRyaSggZ2VvbWV0cnksIG1hdGVyaWFsT3JTaWRlLCByYXksIHZpLCBpbnRlcnNlY3Rpb25zLCBuZWFyLCBmYXIgKTtcblxuXG5cdH1cblxufVxuXG5mdW5jdGlvbiBpbnRlcnNlY3RDbG9zZXN0VHJpX2luZGlyZWN0KCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0bGV0IGRpc3QgPSBJbmZpbml0eTtcblx0bGV0IHJlcyA9IG51bGw7XG5cdGZvciAoIGxldCBpID0gb2Zmc2V0LCBlbmQgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGVuZDsgaSArKyApIHtcblxuXHRcdGxldCBpbnRlcnNlY3Rpb247XG5cdFx0aW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0VHJpKCBnZW9tZXRyeSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgX2luZGlyZWN0QnVmZmVyID8gX2luZGlyZWN0QnVmZmVyWyBpIF0gOiBpLCBudWxsLCBuZWFyLCBmYXIgKTtcblxuXG5cdFx0aWYgKCBpbnRlcnNlY3Rpb24gJiYgaW50ZXJzZWN0aW9uLmRpc3RhbmNlIDwgZGlzdCApIHtcblxuXHRcdFx0cmVzID0gaW50ZXJzZWN0aW9uO1xuXHRcdFx0ZGlzdCA9IGludGVyc2VjdGlvbi5kaXN0YW5jZTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIHJlcztcblxufVxuXG5mdW5jdGlvbiBpdGVyYXRlT3ZlclRyaWFuZ2xlc19pbmRpcmVjdChcblx0b2Zmc2V0LFxuXHRjb3VudCxcblx0YnZoLFxuXHRpbnRlcnNlY3RzVHJpYW5nbGVGdW5jLFxuXHRjb250YWluZWQsXG5cdGRlcHRoLFxuXHR0cmlhbmdsZVxuKSB7XG5cblx0Y29uc3QgeyBnZW9tZXRyeSB9ID0gYnZoO1xuXHRjb25zdCB7IGluZGV4IH0gPSBnZW9tZXRyeTtcblx0Y29uc3QgcG9zID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRsZXQgdHJpO1xuXHRcdHRyaSA9IGJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaSApO1xuXG5cdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCB0cmkgKiAzLCBpbmRleCwgcG9zICk7XG5cdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0aWYgKCBpbnRlcnNlY3RzVHJpYW5nbGVGdW5jKCB0cmlhbmdsZSwgdHJpLCBjb250YWluZWQsIGRlcHRoICkgKSB7XG5cblx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0fVxuXG5cdH1cblxuXHRyZXR1cm4gZmFsc2U7XG5cbn1cblxuZXhwb3J0IHsgaW50ZXJzZWN0Q2xvc2VzdFRyaV9pbmRpcmVjdCwgaW50ZXJzZWN0VHJpc19pbmRpcmVjdCwgaXRlcmF0ZU92ZXJUcmlhbmdsZXNfaW5kaXJlY3QgfTtcbiIsICJpbXBvcnQgeyBpbnRlcnNlY3RzTm9kZUJvdW5kcyB9IGZyb20gJy4uL3V0aWxzL2ludGVyc2VjdFV0aWxzLmpzJztcbmltcG9ydCB7IElTX0xFQUYsIE9GRlNFVCwgQ09VTlQsIExFRlRfTk9ERSwgUklHSFRfTk9ERSB9IGZyb20gJy4uL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBCdWZmZXJTdGFjayB9IGZyb20gJy4uL3V0aWxzL0J1ZmZlclN0YWNrLmpzJztcbmltcG9ydCB7IGludGVyc2VjdFRyaXMgfSBmcm9tICcuLi91dGlscy9pdGVyYXRpb25VdGlscy5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0ICcuLi91dGlscy9pdGVyYXRpb25VdGlsc19pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwicmF5Y2FzdC50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuZnVuY3Rpb24gcmF5Y2FzdCggYnZoLCByb290LCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpbnRlcnNlY3RzLCBuZWFyLCBmYXIgKSB7XG5cblx0QnVmZmVyU3RhY2suc2V0QnVmZmVyKCBidmguX3Jvb3RzWyByb290IF0gKTtcblx0aWYgKCBpbnRlcnNlY3RzTm9kZUJvdW5kcyggMCwgQnVmZmVyU3RhY2suZmxvYXQzMkFycmF5LCByYXksIG5lYXIsIGZhciApICkge1xuXG5cdFx0X3JheWNhc3QoIDAsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0fVxuXG5cdEJ1ZmZlclN0YWNrLmNsZWFyQnVmZmVyKCk7XG5cbn1cblxuZnVuY3Rpb24gX3JheWNhc3QoIG5vZGVJbmRleDMyLCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGZsb2F0MzJBcnJheSwgdWludDE2QXJyYXksIHVpbnQzMkFycmF5IH0gPSBCdWZmZXJTdGFjaztcblx0Y29uc3Qgbm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cdGNvbnN0IGlzTGVhZiA9IElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXHRpZiAoIGlzTGVhZiApIHtcblxuXHRcdGNvbnN0IG9mZnNldCA9IE9GRlNFVCggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICk7XG5cdFx0Y29uc3QgY291bnQgPSBDT1VOVCggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cblxuXHRcdGludGVyc2VjdFRyaXMoIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgb2Zmc2V0LCBjb3VudCwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblxuXHR9IGVsc2Uge1xuXG5cdFx0Y29uc3QgbGVmdEluZGV4ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIGxlZnRJbmRleCwgZmxvYXQzMkFycmF5LCByYXksIG5lYXIsIGZhciApICkge1xuXG5cdFx0XHRfcmF5Y2FzdCggbGVmdEluZGV4LCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgcmlnaHRJbmRleCA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIHJpZ2h0SW5kZXgsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdFx0X3JheWNhc3QoIHJpZ2h0SW5kZXgsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0XHR9XG5cblx0fVxuXG59XG5cbmV4cG9ydCB7IHJheWNhc3QgfTtcbiIsICJpbXBvcnQgeyBJU19MRUFGLCBPRkZTRVQsIENPVU5ULCBTUExJVF9BWElTLCBMRUZUX05PREUsIFJJR0hUX05PREUgfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuaW1wb3J0IHsgQnVmZmVyU3RhY2sgfSBmcm9tICcuLi91dGlscy9CdWZmZXJTdGFjay5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzTm9kZUJvdW5kcyB9IGZyb20gJy4uL3V0aWxzL2ludGVyc2VjdFV0aWxzLmpzJztcbmltcG9ydCB7IGludGVyc2VjdENsb3Nlc3RUcmkgfSBmcm9tICcuLi91dGlscy9pdGVyYXRpb25VdGlscy5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0ICcuLi91dGlscy9pdGVyYXRpb25VdGlsc19pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyYXljYXN0Rmlyc3QudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuY29uc3QgX3h5ekZpZWxkcyA9IFsgJ3gnLCAneScsICd6JyBdO1xuXG5mdW5jdGlvbiByYXljYXN0Rmlyc3QoIGJ2aCwgcm9vdCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkge1xuXG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cblx0bGV0IHJlc3VsdCA9IG51bGw7XG5cdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIDAsIEJ1ZmZlclN0YWNrLmZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdHJlc3VsdCA9IF9yYXljYXN0Rmlyc3QoIDAsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICk7XG5cblx0fVxuXG5cdEJ1ZmZlclN0YWNrLmNsZWFyQnVmZmVyKCk7XG5cblx0cmV0dXJuIHJlc3VsdDtcblxufVxuXG5mdW5jdGlvbiBfcmF5Y2FzdEZpcnN0KCBub2RlSW5kZXgzMiwgYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBuZWFyLCBmYXIgKSB7XG5cblx0Y29uc3QgeyBmbG9hdDMyQXJyYXksIHVpbnQxNkFycmF5LCB1aW50MzJBcnJheSB9ID0gQnVmZmVyU3RhY2s7XG5cdGxldCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cblx0XHQvLyBlc2xpbnQtZGlzYWJsZS1uZXh0LWxpbmUgbm8tdW5yZWFjaGFibGVcblx0XHRyZXR1cm4gaW50ZXJzZWN0Q2xvc2VzdFRyaSggYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBvZmZzZXQsIGNvdW50LCBuZWFyLCBmYXIgKTtcblxuXG5cdH0gZWxzZSB7XG5cblx0XHQvLyBjb25zaWRlciB0aGUgcG9zaXRpb24gb2YgdGhlIHNwbGl0IHBsYW5lIHdpdGggcmVzcGVjdCB0byB0aGUgb25jb21pbmcgcmF5OyB3aGljaGV2ZXIgZGlyZWN0aW9uXG5cdFx0Ly8gdGhlIHJheSBpcyBjb21pbmcgZnJvbSwgbG9vayBmb3IgYW4gaW50ZXJzZWN0aW9uIGFtb25nIHRoYXQgc2lkZSBvZiB0aGUgdHJlZSBmaXJzdFxuXHRcdGNvbnN0IHNwbGl0QXhpcyA9IFNQTElUX0FYSVMoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IHh5ekF4aXMgPSBfeHl6RmllbGRzWyBzcGxpdEF4aXMgXTtcblx0XHRjb25zdCByYXlEaXIgPSByYXkuZGlyZWN0aW9uWyB4eXpBeGlzIF07XG5cdFx0Y29uc3QgbGVmdFRvUmlnaHQgPSByYXlEaXIgPj0gMDtcblxuXHRcdC8vIGMxIGlzIHRoZSBjaGlsZCB0byBjaGVjayBmaXJzdFxuXHRcdGxldCBjMSwgYzI7XG5cdFx0aWYgKCBsZWZ0VG9SaWdodCApIHtcblxuXHRcdFx0YzEgPSBMRUZUX05PREUoIG5vZGVJbmRleDMyICk7XG5cdFx0XHRjMiA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0YzEgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdGMyID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgYzFJbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RzTm9kZUJvdW5kcyggYzEsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKTtcblx0XHRjb25zdCBjMVJlc3VsdCA9IGMxSW50ZXJzZWN0aW9uID8gX3JheWNhc3RGaXJzdCggYzEsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkgOiBudWxsO1xuXG5cdFx0Ly8gaWYgd2UgZ290IGFuIGludGVyc2VjdGlvbiBpbiB0aGUgZmlyc3Qgbm9kZSBhbmQgaXQncyBjbG9zZXIgdGhhbiB0aGUgc2Vjb25kIG5vZGUncyBib3VuZGluZ1xuXHRcdC8vIGJveCwgd2UgZG9uJ3QgbmVlZCB0byBjb25zaWRlciB0aGUgc2Vjb25kIG5vZGUgYmVjYXVzZSBpdCBjb3VsZG4ndCBwb3NzaWJseSBiZSBhIGJldHRlciByZXN1bHRcblx0XHRpZiAoIGMxUmVzdWx0ICkge1xuXG5cdFx0XHQvLyBjaGVjayBpZiB0aGUgcG9pbnQgaXMgd2l0aGluIHRoZSBzZWNvbmQgYm91bmRzXG5cdFx0XHQvLyBcInBvaW50XCIgaXMgaW4gdGhlIGxvY2FsIGZyYW1lIG9mIHRoZSBidmhcblx0XHRcdGNvbnN0IHBvaW50ID0gYzFSZXN1bHQucG9pbnRbIHh5ekF4aXMgXTtcblx0XHRcdGNvbnN0IGlzT3V0c2lkZSA9IGxlZnRUb1JpZ2h0ID9cblx0XHRcdFx0cG9pbnQgPD0gZmxvYXQzMkFycmF5WyBjMiArIHNwbGl0QXhpcyBdIDogLy8gbWluIGJvdW5kaW5nIGRhdGFcblx0XHRcdFx0cG9pbnQgPj0gZmxvYXQzMkFycmF5WyBjMiArIHNwbGl0QXhpcyArIDMgXTsgLy8gbWF4IGJvdW5kaW5nIGRhdGFcblxuXHRcdFx0aWYgKCBpc091dHNpZGUgKSB7XG5cblx0XHRcdFx0cmV0dXJuIGMxUmVzdWx0O1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyBlaXRoZXIgdGhlcmUgd2FzIG5vIGludGVyc2VjdGlvbiBpbiB0aGUgZmlyc3Qgbm9kZSwgb3IgdGhlcmUgY291bGQgc3RpbGwgYmUgYSBjbG9zZXJcblx0XHQvLyBpbnRlcnNlY3Rpb24gaW4gdGhlIHNlY29uZCwgc28gY2hlY2sgdGhlIHNlY29uZCBub2RlIGFuZCB0aGVuIHRha2UgdGhlIGJldHRlciBvZiB0aGUgdHdvXG5cdFx0Y29uc3QgYzJJbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RzTm9kZUJvdW5kcyggYzIsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKTtcblx0XHRjb25zdCBjMlJlc3VsdCA9IGMySW50ZXJzZWN0aW9uID8gX3JheWNhc3RGaXJzdCggYzIsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkgOiBudWxsO1xuXG5cdFx0aWYgKCBjMVJlc3VsdCAmJiBjMlJlc3VsdCApIHtcblxuXHRcdFx0cmV0dXJuIGMxUmVzdWx0LmRpc3RhbmNlIDw9IGMyUmVzdWx0LmRpc3RhbmNlID8gYzFSZXN1bHQgOiBjMlJlc3VsdDtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdHJldHVybiBjMVJlc3VsdCB8fCBjMlJlc3VsdCB8fCBudWxsO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5leHBvcnQgeyByYXljYXN0Rmlyc3QgfTtcbiIsICJpbXBvcnQgeyBCb3gzLCBNYXRyaXg0IH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgT3JpZW50ZWRCb3ggfSBmcm9tICcuLi8uLi9tYXRoL09yaWVudGVkQm94LmpzJztcbmltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGUgfSBmcm9tICcuLi8uLi9tYXRoL0V4dGVuZGVkVHJpYW5nbGUuanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBhcnJheVRvQm94IH0gZnJvbSAnLi4vLi4vdXRpbHMvQXJyYXlCb3hVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiwgT0ZGU0VULCBDT1VOVCwgQk9VTkRJTkdfREFUQV9JTkRFWCwgTEVGVF9OT0RFLCBSSUdIVF9OT0RFIH0gZnJvbSAnLi4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcbmltcG9ydCB7IEJ1ZmZlclN0YWNrIH0gZnJvbSAnLi4vdXRpbHMvQnVmZmVyU3RhY2suanMnO1xuaW1wb3J0IHsgZ2V0VHJpQ291bnQgfSBmcm9tICcuLi9idWlsZC9nZW9tZXRyeVV0aWxzLmpzJztcblxuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiaW50ZXJzZWN0c0dlb21ldHJ5LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBlc2xpbnQtZGlzYWJsZSBpbmRlbnQgKi9cblxuY29uc3QgYm91bmRpbmdCb3ggPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcbmNvbnN0IHRyaWFuZ2xlID0gLyogQF9fUFVSRV9fICovIG5ldyBFeHRlbmRlZFRyaWFuZ2xlKCk7XG5jb25zdCB0cmlhbmdsZTIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEV4dGVuZGVkVHJpYW5nbGUoKTtcbmNvbnN0IGludmVydGVkTWF0ID0gLyogQF9fUFVSRV9fICovIG5ldyBNYXRyaXg0KCk7XG5cbmNvbnN0IG9iYiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgT3JpZW50ZWRCb3goKTtcbmNvbnN0IG9iYjIgPSAvKiBAX19QVVJFX18gKi8gbmV3IE9yaWVudGVkQm94KCk7XG5cbmZ1bmN0aW9uIGludGVyc2VjdHNHZW9tZXRyeSggYnZoLCByb290LCBvdGhlckdlb21ldHJ5LCBnZW9tZXRyeVRvQnZoICkge1xuXG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cdGNvbnN0IHJlc3VsdCA9IF9pbnRlcnNlY3RzR2VvbWV0cnkoIDAsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCApO1xuXHRCdWZmZXJTdGFjay5jbGVhckJ1ZmZlcigpO1xuXG5cdHJldHVybiByZXN1bHQ7XG5cbn1cblxuZnVuY3Rpb24gX2ludGVyc2VjdHNHZW9tZXRyeSggbm9kZUluZGV4MzIsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCwgY2FjaGVkT2JiID0gbnVsbCApIHtcblxuXHRjb25zdCB7IGZsb2F0MzJBcnJheSwgdWludDE2QXJyYXksIHVpbnQzMkFycmF5IH0gPSBCdWZmZXJTdGFjaztcblx0bGV0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXG5cdGlmICggY2FjaGVkT2JiID09PSBudWxsICkge1xuXG5cdFx0aWYgKCAhIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3ggKSB7XG5cblx0XHRcdG90aGVyR2VvbWV0cnkuY29tcHV0ZUJvdW5kaW5nQm94KCk7XG5cblx0XHR9XG5cblx0XHRvYmIuc2V0KCBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94Lm1pbiwgb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveC5tYXgsIGdlb21ldHJ5VG9CdmggKTtcblx0XHRjYWNoZWRPYmIgPSBvYmI7XG5cblx0fVxuXG5cdGNvbnN0IGlzTGVhZiA9IElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXHRpZiAoIGlzTGVhZiApIHtcblxuXHRcdGNvbnN0IHRoaXNHZW9tZXRyeSA9IGJ2aC5nZW9tZXRyeTtcblx0XHRjb25zdCB0aGlzSW5kZXggPSB0aGlzR2VvbWV0cnkuaW5kZXg7XG5cdFx0Y29uc3QgdGhpc1BvcyA9IHRoaXNHZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXG5cdFx0Y29uc3Qgb3RoZXJJbmRleCA9IG90aGVyR2VvbWV0cnkuaW5kZXg7XG5cdFx0Y29uc3Qgb3RoZXJQb3MgPSBvdGhlckdlb21ldHJ5LmF0dHJpYnV0ZXMucG9zaXRpb247XG5cblx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cdFx0Ly8gZ2V0IHRoZSBpbnZlcnNlIG9mIHRoZSBnZW9tZXRyeSBtYXRyaXggc28gd2UgY2FuIHRyYW5zZm9ybSBvdXIgdHJpYW5nbGVzIGludG8gdGhlXG5cdFx0Ly8gZ2VvbWV0cnkgc3BhY2Ugd2UncmUgdHJ5aW5nIHRvIHRlc3QuIFdlIGFzc3VtZSB0aGVyZSBhcmUgZmV3ZXIgdHJpYW5nbGVzIGJlaW5nIGNoZWNrZWRcblx0XHQvLyBoZXJlLlxuXHRcdGludmVydGVkTWF0LmNvcHkoIGdlb21ldHJ5VG9CdmggKS5pbnZlcnQoKTtcblxuXHRcdGlmICggb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlICkge1xuXG5cdFx0XHQvLyBpZiB0aGVyZSdzIGEgYm91bmRzIHRyZWVcblx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIG5vZGVJbmRleDMyICksIGZsb2F0MzJBcnJheSwgb2JiMiApO1xuXHRcdFx0b2JiMi5tYXRyaXguY29weSggaW52ZXJ0ZWRNYXQgKTtcblx0XHRcdG9iYjIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHQvLyBUT0RPOiB1c2UgYSB0cmlhbmdsZSBpdGVyYXRpb24gZnVuY3Rpb24gaGVyZVxuXHRcdFx0Y29uc3QgcmVzID0gb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlLnNoYXBlY2FzdCgge1xuXG5cdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6IGJveCA9PiBvYmIyLmludGVyc2VjdHNCb3goIGJveCApLFxuXG5cdFx0XHRcdGludGVyc2VjdHNUcmlhbmdsZTogdHJpID0+IHtcblxuXHRcdFx0XHRcdHRyaS5hLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdHRyaS5iLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdHRyaS5jLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdHRyaS5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblxuXHRcdFx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0ICogMywgbCA9ICggY291bnQgKyBvZmZzZXQgKSAqIDM7IGkgPCBsOyBpICs9IDMgKSB7XG5cblx0XHRcdFx0XHRcdC8vIHRoaXMgdHJpYW5nbGUgbmVlZHMgdG8gYmUgdHJhbnNmb3JtZWQgaW50byB0aGUgY3VycmVudCBCVkggY29vcmRpbmF0ZSBmcmFtZVxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgaSwgdGhpc0luZGV4LCB0aGlzUG9zICk7XG5cdFx0XHRcdFx0XHR0cmlhbmdsZTIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXHRcdFx0XHRcdFx0aWYgKCB0cmkuaW50ZXJzZWN0c1RyaWFuZ2xlKCB0cmlhbmdsZTIgKSApIHtcblxuXHRcdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0fVxuXG5cblx0XHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9ICk7XG5cblx0XHRcdHJldHVybiByZXM7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHQvLyBpZiB3ZSdyZSBqdXN0IGRlYWxpbmcgd2l0aCByYXcgZ2VvbWV0cnlcblx0XHRcdGNvbnN0IG90aGVyVHJpYW5nbGVDb3VudCA9IGdldFRyaUNvdW50KCBvdGhlckdlb21ldHJ5ICk7XG5cblxuXHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQgKiAzLCBsID0gKCBjb3VudCArIG9mZnNldCApICogMzsgaSA8IGw7IGkgKz0gMyApIHtcblxuXHRcdFx0XHQvLyB0aGlzIHRyaWFuZ2xlIG5lZWRzIHRvIGJlIHRyYW5zZm9ybWVkIGludG8gdGhlIGN1cnJlbnQgQlZIIGNvb3JkaW5hdGUgZnJhbWVcblx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCBpLCB0aGlzSW5kZXgsIHRoaXNQb3MgKTtcblxuXG5cdFx0XHRcdHRyaWFuZ2xlLmEuYXBwbHlNYXRyaXg0KCBpbnZlcnRlZE1hdCApO1xuXHRcdFx0XHR0cmlhbmdsZS5iLmFwcGx5TWF0cml4NCggaW52ZXJ0ZWRNYXQgKTtcblx0XHRcdFx0dHJpYW5nbGUuYy5hcHBseU1hdHJpeDQoIGludmVydGVkTWF0ICk7XG5cdFx0XHRcdHRyaWFuZ2xlLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IG90aGVyVHJpYW5nbGVDb3VudCAqIDM7IGkyIDwgbDI7IGkyICs9IDMgKSB7XG5cblx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCBpMiwgb3RoZXJJbmRleCwgb3RoZXJQb3MgKTtcblx0XHRcdFx0XHR0cmlhbmdsZTIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0aWYgKCB0cmlhbmdsZS5pbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlMiApICkge1xuXG5cdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblxuXHRcdFx0fVxuXG5cblx0XHR9XG5cblx0fSBlbHNlIHtcblxuXHRcdGNvbnN0IGxlZnQgPSBMRUZUX05PREUoIG5vZGVJbmRleDMyICk7XG5cdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGxlZnQgKSwgZmxvYXQzMkFycmF5LCBib3VuZGluZ0JveCApO1xuXHRcdGNvbnN0IGxlZnRJbnRlcnNlY3Rpb24gPVxuXHRcdFx0Y2FjaGVkT2JiLmludGVyc2VjdHNCb3goIGJvdW5kaW5nQm94ICkgJiZcblx0XHRcdF9pbnRlcnNlY3RzR2VvbWV0cnkoIGxlZnQsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCwgY2FjaGVkT2JiICk7XG5cblx0XHRpZiAoIGxlZnRJbnRlcnNlY3Rpb24gKSByZXR1cm4gdHJ1ZTtcblxuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIHJpZ2h0ICksIGZsb2F0MzJBcnJheSwgYm91bmRpbmdCb3ggKTtcblx0XHRjb25zdCByaWdodEludGVyc2VjdGlvbiA9XG5cdFx0XHRjYWNoZWRPYmIuaW50ZXJzZWN0c0JveCggYm91bmRpbmdCb3ggKSAmJlxuXHRcdFx0X2ludGVyc2VjdHNHZW9tZXRyeSggcmlnaHQsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCwgY2FjaGVkT2JiICk7XG5cblx0XHRpZiAoIHJpZ2h0SW50ZXJzZWN0aW9uICkgcmV0dXJuIHRydWU7XG5cblx0XHRyZXR1cm4gZmFsc2U7XG5cblx0fVxuXG59XG5cbmV4cG9ydCB7IGludGVyc2VjdHNHZW9tZXRyeSB9O1xuIiwgImltcG9ydCB7IE1hdHJpeDQsIFZlY3RvcjMgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBPcmllbnRlZEJveCB9IGZyb20gJy4uLy4uL21hdGgvT3JpZW50ZWRCb3guanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBnZXRUcmlDb3VudCB9IGZyb20gJy4uL2J1aWxkL2dlb21ldHJ5VXRpbHMuanMnO1xuaW1wb3J0IHsgRXh0ZW5kZWRUcmlhbmdsZVBvb2wgfSBmcm9tICcuLi8uLi91dGlscy9FeHRlbmRlZFRyaWFuZ2xlUG9vbC5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJjbG9zZXN0UG9pbnRUb0dlb21ldHJ5LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5jb25zdCB0ZW1wTWF0cml4ID0gLyogQF9fUFVSRV9fICovIG5ldyBNYXRyaXg0KCk7XG5jb25zdCBvYmIgPSAvKiBAX19QVVJFX18gKi8gbmV3IE9yaWVudGVkQm94KCk7XG5jb25zdCBvYmIyID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuY29uc3QgdGVtcDEgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IHRlbXAyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wMyA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgdGVtcDQgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblxuZnVuY3Rpb24gY2xvc2VzdFBvaW50VG9HZW9tZXRyeShcblx0YnZoLFxuXHRvdGhlckdlb21ldHJ5LFxuXHRnZW9tZXRyeVRvQnZoLFxuXHR0YXJnZXQxID0geyB9LFxuXHR0YXJnZXQyID0geyB9LFxuXHRtaW5UaHJlc2hvbGQgPSAwLFxuXHRtYXhUaHJlc2hvbGQgPSBJbmZpbml0eSxcbikge1xuXG5cdGlmICggISBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94ICkge1xuXG5cdFx0b3RoZXJHZW9tZXRyeS5jb21wdXRlQm91bmRpbmdCb3goKTtcblxuXHR9XG5cblx0b2JiLnNldCggb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveC5taW4sIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3gubWF4LCBnZW9tZXRyeVRvQnZoICk7XG5cdG9iYi5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblx0Y29uc3QgZ2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdGNvbnN0IHBvcyA9IGdlb21ldHJ5LmF0dHJpYnV0ZXMucG9zaXRpb247XG5cdGNvbnN0IGluZGV4ID0gZ2VvbWV0cnkuaW5kZXg7XG5cdGNvbnN0IG90aGVyUG9zID0gb3RoZXJHZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXHRjb25zdCBvdGhlckluZGV4ID0gb3RoZXJHZW9tZXRyeS5pbmRleDtcblx0Y29uc3QgdHJpYW5nbGUgPSBFeHRlbmRlZFRyaWFuZ2xlUG9vbC5nZXRQcmltaXRpdmUoKTtcblx0Y29uc3QgdHJpYW5nbGUyID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cblx0bGV0IHRlbXBUYXJnZXQxID0gdGVtcDE7XG5cdGxldCB0ZW1wVGFyZ2V0RGVzdDEgPSB0ZW1wMjtcblx0bGV0IHRlbXBUYXJnZXQyID0gbnVsbDtcblx0bGV0IHRlbXBUYXJnZXREZXN0MiA9IG51bGw7XG5cblx0aWYgKCB0YXJnZXQyICkge1xuXG5cdFx0dGVtcFRhcmdldDIgPSB0ZW1wMztcblx0XHR0ZW1wVGFyZ2V0RGVzdDIgPSB0ZW1wNDtcblxuXHR9XG5cblx0bGV0IGNsb3Nlc3REaXN0YW5jZSA9IEluZmluaXR5O1xuXHRsZXQgY2xvc2VzdERpc3RhbmNlVHJpSW5kZXggPSBudWxsO1xuXHRsZXQgY2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IG51bGw7XG5cdHRlbXBNYXRyaXguY29weSggZ2VvbWV0cnlUb0J2aCApLmludmVydCgpO1xuXHRvYmIyLm1hdHJpeC5jb3B5KCB0ZW1wTWF0cml4ICk7XG5cdGJ2aC5zaGFwZWNhc3QoXG5cdFx0e1xuXG5cdFx0XHRib3VuZHNUcmF2ZXJzZU9yZGVyOiBib3ggPT4ge1xuXG5cdFx0XHRcdHJldHVybiBvYmIuZGlzdGFuY2VUb0JveCggYm94ICk7XG5cblx0XHRcdH0sXG5cblx0XHRcdGludGVyc2VjdHNCb3VuZHM6ICggYm94LCBpc0xlYWYsIHNjb3JlICkgPT4ge1xuXG5cdFx0XHRcdGlmICggc2NvcmUgPCBjbG9zZXN0RGlzdGFuY2UgJiYgc2NvcmUgPCBtYXhUaHJlc2hvbGQgKSB7XG5cblx0XHRcdFx0XHQvLyBpZiB3ZSBrbm93IHRoZSB0cmlhbmdsZXMgb2YgdGhpcyBib3VuZHMgd2lsbCBiZSBpbnRlcnNlY3RlZCBuZXh0IHRoZW5cblx0XHRcdFx0XHQvLyBzYXZlIHRoZSBib3VuZHMgdG8gdXNlIGR1cmluZyB0cmlhbmdsZSBjaGVja3MuXG5cdFx0XHRcdFx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRcdFx0XHRcdG9iYjIubWluLmNvcHkoIGJveC5taW4gKTtcblx0XHRcdFx0XHRcdG9iYjIubWF4LmNvcHkoIGJveC5tYXggKTtcblx0XHRcdFx0XHRcdG9iYjIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0fSxcblxuXHRcdFx0aW50ZXJzZWN0c1JhbmdlOiAoIG9mZnNldCwgY291bnQgKSA9PiB7XG5cblx0XHRcdFx0aWYgKCBvdGhlckdlb21ldHJ5LmJvdW5kc1RyZWUgKSB7XG5cblx0XHRcdFx0XHQvLyBpZiB0aGUgb3RoZXIgZ2VvbWV0cnkgaGFzIGEgYnZoIHRoZW4gdXNlIHRoZSBhY2NlbGVyYXRlZCBwYXRoIHdoZXJlIHdlIHVzZSBzaGFwZWNhc3QgdG8gZmluZFxuXHRcdFx0XHRcdC8vIHRoZSBjbG9zZXN0IGJvdW5kcyBpbiB0aGUgb3RoZXIgZ2VvbWV0cnkgdG8gY2hlY2suXG5cdFx0XHRcdFx0Y29uc3Qgb3RoZXJCdmggPSBvdGhlckdlb21ldHJ5LmJvdW5kc1RyZWU7XG5cdFx0XHRcdFx0cmV0dXJuIG90aGVyQnZoLnNoYXBlY2FzdCgge1xuXHRcdFx0XHRcdFx0Ym91bmRzVHJhdmVyc2VPcmRlcjogYm94ID0+IHtcblxuXHRcdFx0XHRcdFx0XHRyZXR1cm4gb2JiMi5kaXN0YW5jZVRvQm94KCBib3ggKTtcblxuXHRcdFx0XHRcdFx0fSxcblxuXHRcdFx0XHRcdFx0aW50ZXJzZWN0c0JvdW5kczogKCBib3gsIGlzTGVhZiwgc2NvcmUgKSA9PiB7XG5cblx0XHRcdFx0XHRcdFx0cmV0dXJuIHNjb3JlIDwgY2xvc2VzdERpc3RhbmNlICYmIHNjb3JlIDwgbWF4VGhyZXNob2xkO1xuXG5cdFx0XHRcdFx0XHR9LFxuXG5cdFx0XHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2U6ICggb3RoZXJPZmZzZXQsIG90aGVyQ291bnQgKSA9PiB7XG5cblx0XHRcdFx0XHRcdFx0Zm9yICggbGV0IGkyID0gb3RoZXJPZmZzZXQsIGwyID0gb3RoZXJPZmZzZXQgKyBvdGhlckNvdW50OyBpMiA8IGwyOyBpMiArKyApIHtcblxuXG5cdFx0XHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmIuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmMuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0LCBsID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBsOyBpICsrICkge1xuXG5cblx0XHRcdFx0XHRcdFx0XHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZSwgMyAqIGksIGluZGV4LCBwb3MgKTtcblxuXHRcdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRjb25zdCBkaXN0ID0gdHJpYW5nbGUuZGlzdGFuY2VUb1RyaWFuZ2xlKCB0cmlhbmdsZTIsIHRlbXBUYXJnZXQxLCB0ZW1wVGFyZ2V0MiApO1xuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0MS5jb3B5KCB0ZW1wVGFyZ2V0MSApO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGlmICggdGVtcFRhcmdldERlc3QyICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QyLmNvcHkoIHRlbXBUYXJnZXQyICk7XG5cblx0XHRcdFx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZSA9IGRpc3Q7XG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gaTtcblx0XHRcdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IGkyO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHRcdC8vIHN0b3AgdHJhdmVyc2FsIGlmIHdlIGZpbmQgYSBwb2ludCB0aGF0J3MgdW5kZXIgdGhlIGdpdmVuIHRocmVzaG9sZFxuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgbWluVGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHR9LFxuXHRcdFx0XHRcdH0gKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0Ly8gSWYgbm8gYm91bmRzIHRyZWUgdGhlbiB3ZSdsbCBqdXN0IGNoZWNrIGV2ZXJ5IHRyaWFuZ2xlLlxuXHRcdFx0XHRcdGNvbnN0IHRyaUNvdW50ID0gZ2V0VHJpQ291bnQoIG90aGVyR2VvbWV0cnkgKTtcblx0XHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IHRyaUNvdW50OyBpMiA8IGwyOyBpMiArKyApIHtcblxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHR0cmlhbmdsZTIuYi5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHRcdHRyaWFuZ2xlMi5jLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGw7IGkgKysgKSB7XG5cblxuXHRcdFx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUsIDMgKiBpLCBpbmRleCwgcG9zICk7XG5cblx0XHRcdFx0XHRcdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdGNvbnN0IGRpc3QgPSB0cmlhbmdsZS5kaXN0YW5jZVRvVHJpYW5nbGUoIHRyaWFuZ2xlMiwgdGVtcFRhcmdldDEsIHRlbXBUYXJnZXQyICk7XG5cdFx0XHRcdFx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZSApIHtcblxuXHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0MS5jb3B5KCB0ZW1wVGFyZ2V0MSApO1xuXG5cdFx0XHRcdFx0XHRcdFx0aWYgKCB0ZW1wVGFyZ2V0RGVzdDIgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0Mi5jb3B5KCB0ZW1wVGFyZ2V0MiApO1xuXG5cdFx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlID0gZGlzdDtcblx0XHRcdFx0XHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VUcmlJbmRleCA9IGk7XG5cdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IGkyO1xuXG5cdFx0XHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdFx0XHQvLyBzdG9wIHRyYXZlcnNhbCBpZiB3ZSBmaW5kIGEgcG9pbnQgdGhhdCdzIHVuZGVyIHRoZSBnaXZlbiB0aHJlc2hvbGRcblx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgbWluVGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9LFxuXG5cdFx0fVxuXG5cdCk7XG5cblx0RXh0ZW5kZWRUcmlhbmdsZVBvb2wucmVsZWFzZVByaW1pdGl2ZSggdHJpYW5nbGUgKTtcblx0RXh0ZW5kZWRUcmlhbmdsZVBvb2wucmVsZWFzZVByaW1pdGl2ZSggdHJpYW5nbGUyICk7XG5cblx0aWYgKCBjbG9zZXN0RGlzdGFuY2UgPT09IEluZmluaXR5ICkge1xuXG5cdFx0cmV0dXJuIG51bGw7XG5cblx0fVxuXG5cdGlmICggISB0YXJnZXQxLnBvaW50ICkge1xuXG5cdFx0dGFyZ2V0MS5wb2ludCA9IHRlbXBUYXJnZXREZXN0MS5jbG9uZSgpO1xuXG5cdH0gZWxzZSB7XG5cblx0XHR0YXJnZXQxLnBvaW50LmNvcHkoIHRlbXBUYXJnZXREZXN0MSApO1xuXG5cdH1cblxuXHR0YXJnZXQxLmRpc3RhbmNlID0gY2xvc2VzdERpc3RhbmNlLFxuXHR0YXJnZXQxLmZhY2VJbmRleCA9IGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4O1xuXG5cdGlmICggdGFyZ2V0MiApIHtcblxuXHRcdGlmICggISB0YXJnZXQyLnBvaW50ICkgdGFyZ2V0Mi5wb2ludCA9IHRlbXBUYXJnZXREZXN0Mi5jbG9uZSgpO1xuXHRcdGVsc2UgdGFyZ2V0Mi5wb2ludC5jb3B5KCB0ZW1wVGFyZ2V0RGVzdDIgKTtcblx0XHR0YXJnZXQyLnBvaW50LmFwcGx5TWF0cml4NCggdGVtcE1hdHJpeCApO1xuXHRcdHRlbXBUYXJnZXREZXN0MS5hcHBseU1hdHJpeDQoIHRlbXBNYXRyaXggKTtcblx0XHR0YXJnZXQyLmRpc3RhbmNlID0gdGVtcFRhcmdldERlc3QxLnN1YiggdGFyZ2V0Mi5wb2ludCApLmxlbmd0aCgpO1xuXHRcdHRhcmdldDIuZmFjZUluZGV4ID0gY2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleDtcblxuXHR9XG5cblx0cmV0dXJuIHRhcmdldDE7XG5cbn1cblxuZXhwb3J0IHsgY2xvc2VzdFBvaW50VG9HZW9tZXRyeSB9O1xuIiwgImltcG9ydCB7IFVJTlQzMl9QRVJfTk9ERSwgQllURVNfUEVSX05PREUgfSBmcm9tICcuLi9Db25zdGFudHMuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiwgT0ZGU0VULCBDT1VOVCwgTEVGVF9OT0RFLCBSSUdIVF9OT0RFIH0gZnJvbSAnLi4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcblxuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyZWZpdC50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG5cbmZ1bmN0aW9uIHJlZml0X2luZGlyZWN0KCBidmgsIG5vZGVJbmRpY2VzID0gbnVsbCApIHtcblxuXHRpZiAoIG5vZGVJbmRpY2VzICYmIEFycmF5LmlzQXJyYXkoIG5vZGVJbmRpY2VzICkgKSB7XG5cblx0XHRub2RlSW5kaWNlcyA9IG5ldyBTZXQoIG5vZGVJbmRpY2VzICk7XG5cblx0fVxuXG5cdGNvbnN0IGdlb21ldHJ5ID0gYnZoLmdlb21ldHJ5O1xuXHRjb25zdCBpbmRleEFyciA9IGdlb21ldHJ5LmluZGV4ID8gZ2VvbWV0cnkuaW5kZXguYXJyYXkgOiBudWxsO1xuXHRjb25zdCBwb3NBdHRyID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblxuXHRsZXQgYnVmZmVyLCB1aW50MzJBcnJheSwgdWludDE2QXJyYXksIGZsb2F0MzJBcnJheTtcblx0bGV0IGJ5dGVPZmZzZXQgPSAwO1xuXHRjb25zdCByb290cyA9IGJ2aC5fcm9vdHM7XG5cdGZvciAoIGxldCBpID0gMCwgbCA9IHJvb3RzLmxlbmd0aDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRidWZmZXIgPSByb290c1sgaSBdO1xuXHRcdHVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCBidWZmZXIgKTtcblx0XHR1aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggYnVmZmVyICk7XG5cdFx0ZmxvYXQzMkFycmF5ID0gbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICk7XG5cblx0XHRfdHJhdmVyc2UoIDAsIGJ5dGVPZmZzZXQgKTtcblx0XHRieXRlT2Zmc2V0ICs9IGJ1ZmZlci5ieXRlTGVuZ3RoO1xuXG5cdH1cblxuXHRmdW5jdGlvbiBfdHJhdmVyc2UoIG5vZGVJbmRleDMyLCBieXRlT2Zmc2V0LCBmb3JjZSA9IGZhbHNlICkge1xuXG5cdFx0Y29uc3Qgbm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cdFx0aWYgKCBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKSApIHtcblxuXHRcdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cdFx0XHRsZXQgbWlueCA9IEluZmluaXR5O1xuXHRcdFx0bGV0IG1pbnkgPSBJbmZpbml0eTtcblx0XHRcdGxldCBtaW56ID0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWF4eCA9IC0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWF4eSA9IC0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWF4eiA9IC0gSW5maW5pdHk7XG5cblx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0LCBsID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IHQgPSAzICogYnZoLnJlc29sdmVUcmlhbmdsZUluZGV4KCBpICk7XG5cdFx0XHRcdGZvciAoIGxldCBqID0gMDsgaiA8IDM7IGogKysgKSB7XG5cblx0XHRcdFx0XHRsZXQgaW5kZXggPSB0ICsgajtcblx0XHRcdFx0XHRpbmRleCA9IGluZGV4QXJyID8gaW5kZXhBcnJbIGluZGV4IF0gOiBpbmRleDtcblxuXHRcdFx0XHRcdGNvbnN0IHggPSBwb3NBdHRyLmdldFgoIGluZGV4ICk7XG5cdFx0XHRcdFx0Y29uc3QgeSA9IHBvc0F0dHIuZ2V0WSggaW5kZXggKTtcblx0XHRcdFx0XHRjb25zdCB6ID0gcG9zQXR0ci5nZXRaKCBpbmRleCApO1xuXG5cdFx0XHRcdFx0aWYgKCB4IDwgbWlueCApIG1pbnggPSB4O1xuXHRcdFx0XHRcdGlmICggeCA+IG1heHggKSBtYXh4ID0geDtcblxuXHRcdFx0XHRcdGlmICggeSA8IG1pbnkgKSBtaW55ID0geTtcblx0XHRcdFx0XHRpZiAoIHkgPiBtYXh5ICkgbWF4eSA9IHk7XG5cblx0XHRcdFx0XHRpZiAoIHogPCBtaW56ICkgbWlueiA9IHo7XG5cdFx0XHRcdFx0aWYgKCB6ID4gbWF4eiApIG1heHogPSB6O1xuXG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblxuXHRcdFx0aWYgKFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdICE9PSBtaW54IHx8XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAxIF0gIT09IG1pbnkgfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDIgXSAhPT0gbWlueiB8fFxuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gIT09IG1heHggfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDQgXSAhPT0gbWF4eSB8fFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNSBdICE9PSBtYXh6XG5cdFx0XHQpIHtcblxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdID0gbWlueDtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDEgXSA9IG1pbnk7XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAyIF0gPSBtaW56O1xuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gPSBtYXh4O1xuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNCBdID0gbWF4eTtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDUgXSA9IG1heHo7XG5cblx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdFx0Ly8gdGhlIGlkZW50aWZ5aW5nIG5vZGUgaW5kaWNlcyBwcm92aWRlZCBieSB0aGUgc2hhcGVjYXN0IGZ1bmN0aW9uIGluY2x1ZGUgb2Zmc2V0cyBvZiBhbGxcblx0XHRcdC8vIHJvb3QgYnVmZmVycyB0byBndWFyYW50ZWUgdGhleSdyZSB1bmlxdWUgYmV0d2VlbiByb290cyBzbyBvZmZzZXQgbGVmdCBhbmQgcmlnaHQgaW5kaWNlcyBoZXJlLlxuXHRcdFx0bGV0IGZvcmNlQ2hpbGRyZW4gPSBmb3JjZTtcblx0XHRcdGxldCBpbmNsdWRlc0xlZnQgPSBmYWxzZTtcblx0XHRcdGxldCBpbmNsdWRlc1JpZ2h0ID0gZmFsc2U7XG5cblx0XHRcdGlmICggbm9kZUluZGljZXMgKSB7XG5cblx0XHRcdFx0Ly8gaWYgd2Ugc2VlIHRoYXQgbmVpdGhlciB0aGUgbGVmdCBvciByaWdodCBjaGlsZCBhcmUgaW5jbHVkZWQgaW4gdGhlIHNldCB0aGF0IG5lZWQgdG8gYmUgdXBkYXRlZFxuXHRcdFx0XHQvLyB0aGVuIHdlIGFzc3VtZSB0aGF0IGFsbCBjaGlsZHJlbiBuZWVkIHRvIGJlIHVwZGF0ZWQuXG5cdFx0XHRcdGlmICggISBmb3JjZUNoaWxkcmVuICkge1xuXG5cdFx0XHRcdFx0Y29uc3QgbGVmdE5vZGVJZCA9IGxlZnQgLyBVSU5UMzJfUEVSX05PREUgKyBieXRlT2Zmc2V0IC8gQllURVNfUEVSX05PREU7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHROb2RlSWQgPSByaWdodCAvIFVJTlQzMl9QRVJfTk9ERSArIGJ5dGVPZmZzZXQgLyBCWVRFU19QRVJfTk9ERTtcblx0XHRcdFx0XHRpbmNsdWRlc0xlZnQgPSBub2RlSW5kaWNlcy5oYXMoIGxlZnROb2RlSWQgKTtcblx0XHRcdFx0XHRpbmNsdWRlc1JpZ2h0ID0gbm9kZUluZGljZXMuaGFzKCByaWdodE5vZGVJZCApO1xuXHRcdFx0XHRcdGZvcmNlQ2hpbGRyZW4gPSAhIGluY2x1ZGVzTGVmdCAmJiAhIGluY2x1ZGVzUmlnaHQ7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdGluY2x1ZGVzTGVmdCA9IHRydWU7XG5cdFx0XHRcdGluY2x1ZGVzUmlnaHQgPSB0cnVlO1xuXG5cdFx0XHR9XG5cblx0XHRcdGNvbnN0IHRyYXZlcnNlTGVmdCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNMZWZ0O1xuXHRcdFx0Y29uc3QgdHJhdmVyc2VSaWdodCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNSaWdodDtcblxuXHRcdFx0bGV0IGxlZnRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VMZWZ0ICkge1xuXG5cdFx0XHRcdGxlZnRDaGFuZ2UgPSBfdHJhdmVyc2UoIGxlZnQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRsZXQgcmlnaHRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VSaWdodCApIHtcblxuXHRcdFx0XHRyaWdodENoYW5nZSA9IF90cmF2ZXJzZSggcmlnaHQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRjb25zdCBkaWRDaGFuZ2UgPSBsZWZ0Q2hhbmdlIHx8IHJpZ2h0Q2hhbmdlO1xuXHRcdFx0aWYgKCBkaWRDaGFuZ2UgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IGxlZnRfaSA9IGxlZnQgKyBpO1xuXHRcdFx0XHRcdGNvbnN0IHJpZ2h0X2kgPSByaWdodCArIGk7XG5cdFx0XHRcdFx0Y29uc3QgbWluTGVmdFZhbHVlID0gZmxvYXQzMkFycmF5WyBsZWZ0X2kgXTtcblx0XHRcdFx0XHRjb25zdCBtYXhMZWZ0VmFsdWUgPSBmbG9hdDMyQXJyYXlbIGxlZnRfaSArIDMgXTtcblx0XHRcdFx0XHRjb25zdCBtaW5SaWdodFZhbHVlID0gZmxvYXQzMkFycmF5WyByaWdodF9pIF07XG5cdFx0XHRcdFx0Y29uc3QgbWF4UmlnaHRWYWx1ZSA9IGZsb2F0MzJBcnJheVsgcmlnaHRfaSArIDMgXTtcblxuXHRcdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyBpIF0gPSBtaW5MZWZ0VmFsdWUgPCBtaW5SaWdodFZhbHVlID8gbWluTGVmdFZhbHVlIDogbWluUmlnaHRWYWx1ZTtcblx0XHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgaSArIDMgXSA9IG1heExlZnRWYWx1ZSA+IG1heFJpZ2h0VmFsdWUgPyBtYXhMZWZ0VmFsdWUgOiBtYXhSaWdodFZhbHVlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gZGlkQ2hhbmdlO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5leHBvcnQgeyByZWZpdF9pbmRpcmVjdCB9O1xuIiwgImltcG9ydCB7IGludGVyc2VjdHNOb2RlQm91bmRzIH0gZnJvbSAnLi4vdXRpbHMvaW50ZXJzZWN0VXRpbHMuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiwgT0ZGU0VULCBDT1VOVCwgTEVGVF9OT0RFLCBSSUdIVF9OT0RFIH0gZnJvbSAnLi4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcbmltcG9ydCB7IEJ1ZmZlclN0YWNrIH0gZnJvbSAnLi4vdXRpbHMvQnVmZmVyU3RhY2suanMnO1xuaW1wb3J0ICcuLi91dGlscy9pdGVyYXRpb25VdGlscy5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0IHsgaW50ZXJzZWN0VHJpc19pbmRpcmVjdCB9IGZyb20gJy4uL3V0aWxzL2l0ZXJhdGlvblV0aWxzX2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyYXljYXN0LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5mdW5jdGlvbiByYXljYXN0X2luZGlyZWN0KCBidmgsIHJvb3QsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApIHtcblxuXHRCdWZmZXJTdGFjay5zZXRCdWZmZXIoIGJ2aC5fcm9vdHNbIHJvb3QgXSApO1xuXHRpZiAoIGludGVyc2VjdHNOb2RlQm91bmRzKCAwLCBCdWZmZXJTdGFjay5mbG9hdDMyQXJyYXksIHJheSwgbmVhciwgZmFyICkgKSB7XG5cblx0XHRfcmF5Y2FzdCggMCwgYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpbnRlcnNlY3RzLCBuZWFyLCBmYXIgKTtcblxuXHR9XG5cblx0QnVmZmVyU3RhY2suY2xlYXJCdWZmZXIoKTtcblxufVxuXG5mdW5jdGlvbiBfcmF5Y2FzdCggbm9kZUluZGV4MzIsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICkge1xuXG5cdGNvbnN0IHsgZmxvYXQzMkFycmF5LCB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRjb25zdCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblx0Y29uc3QgaXNMZWFmID0gSVNfTEVBRiggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cdGlmICggaXNMZWFmICkge1xuXG5cdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblxuXHRcdGludGVyc2VjdFRyaXNfaW5kaXJlY3QoIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgb2Zmc2V0LCBjb3VudCwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblxuXHR9IGVsc2Uge1xuXG5cdFx0Y29uc3QgbGVmdEluZGV4ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIGxlZnRJbmRleCwgZmxvYXQzMkFycmF5LCByYXksIG5lYXIsIGZhciApICkge1xuXG5cdFx0XHRfcmF5Y2FzdCggbGVmdEluZGV4LCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgcmlnaHRJbmRleCA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIHJpZ2h0SW5kZXgsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdFx0X3JheWNhc3QoIHJpZ2h0SW5kZXgsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0XHR9XG5cblx0fVxuXG59XG5cbmV4cG9ydCB7IHJheWNhc3RfaW5kaXJlY3QgfTtcbiIsICJpbXBvcnQgeyBJU19MRUFGLCBPRkZTRVQsIENPVU5ULCBTUExJVF9BWElTLCBMRUZUX05PREUsIFJJR0hUX05PREUgfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuaW1wb3J0IHsgQnVmZmVyU3RhY2sgfSBmcm9tICcuLi91dGlscy9CdWZmZXJTdGFjay5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzTm9kZUJvdW5kcyB9IGZyb20gJy4uL3V0aWxzL2ludGVyc2VjdFV0aWxzLmpzJztcbmltcG9ydCAnLi4vdXRpbHMvaXRlcmF0aW9uVXRpbHMuZ2VuZXJhdGVkLmpzJztcbmltcG9ydCB7IGludGVyc2VjdENsb3Nlc3RUcmlfaW5kaXJlY3QgfSBmcm9tICcuLi91dGlscy9pdGVyYXRpb25VdGlsc19pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyYXljYXN0Rmlyc3QudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuY29uc3QgX3h5ekZpZWxkcyA9IFsgJ3gnLCAneScsICd6JyBdO1xuXG5mdW5jdGlvbiByYXljYXN0Rmlyc3RfaW5kaXJlY3QoIGJ2aCwgcm9vdCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkge1xuXG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cblx0bGV0IHJlc3VsdCA9IG51bGw7XG5cdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIDAsIEJ1ZmZlclN0YWNrLmZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdHJlc3VsdCA9IF9yYXljYXN0Rmlyc3QoIDAsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICk7XG5cblx0fVxuXG5cdEJ1ZmZlclN0YWNrLmNsZWFyQnVmZmVyKCk7XG5cblx0cmV0dXJuIHJlc3VsdDtcblxufVxuXG5mdW5jdGlvbiBfcmF5Y2FzdEZpcnN0KCBub2RlSW5kZXgzMiwgYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBuZWFyLCBmYXIgKSB7XG5cblx0Y29uc3QgeyBmbG9hdDMyQXJyYXksIHVpbnQxNkFycmF5LCB1aW50MzJBcnJheSB9ID0gQnVmZmVyU3RhY2s7XG5cdGxldCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cdFx0cmV0dXJuIGludGVyc2VjdENsb3Nlc3RUcmlfaW5kaXJlY3QoIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgb2Zmc2V0LCBjb3VudCwgbmVhciwgZmFyICk7XG5cblxuXHR9IGVsc2Uge1xuXG5cdFx0Ly8gY29uc2lkZXIgdGhlIHBvc2l0aW9uIG9mIHRoZSBzcGxpdCBwbGFuZSB3aXRoIHJlc3BlY3QgdG8gdGhlIG9uY29taW5nIHJheTsgd2hpY2hldmVyIGRpcmVjdGlvblxuXHRcdC8vIHRoZSByYXkgaXMgY29taW5nIGZyb20sIGxvb2sgZm9yIGFuIGludGVyc2VjdGlvbiBhbW9uZyB0aGF0IHNpZGUgb2YgdGhlIHRyZWUgZmlyc3Rcblx0XHRjb25zdCBzcGxpdEF4aXMgPSBTUExJVF9BWElTKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCB4eXpBeGlzID0gX3h5ekZpZWxkc1sgc3BsaXRBeGlzIF07XG5cdFx0Y29uc3QgcmF5RGlyID0gcmF5LmRpcmVjdGlvblsgeHl6QXhpcyBdO1xuXHRcdGNvbnN0IGxlZnRUb1JpZ2h0ID0gcmF5RGlyID49IDA7XG5cblx0XHQvLyBjMSBpcyB0aGUgY2hpbGQgdG8gY2hlY2sgZmlyc3Rcblx0XHRsZXQgYzEsIGMyO1xuXHRcdGlmICggbGVmdFRvUmlnaHQgKSB7XG5cblx0XHRcdGMxID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0YzIgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdGMxID0gUklHSFRfTk9ERSggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICk7XG5cdFx0XHRjMiA9IExFRlRfTk9ERSggbm9kZUluZGV4MzIgKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGMxSW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0c05vZGVCb3VuZHMoIGMxLCBmbG9hdDMyQXJyYXksIHJheSwgbmVhciwgZmFyICk7XG5cdFx0Y29uc3QgYzFSZXN1bHQgPSBjMUludGVyc2VjdGlvbiA/IF9yYXljYXN0Rmlyc3QoIGMxLCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG5lYXIsIGZhciApIDogbnVsbDtcblxuXHRcdC8vIGlmIHdlIGdvdCBhbiBpbnRlcnNlY3Rpb24gaW4gdGhlIGZpcnN0IG5vZGUgYW5kIGl0J3MgY2xvc2VyIHRoYW4gdGhlIHNlY29uZCBub2RlJ3MgYm91bmRpbmdcblx0XHQvLyBib3gsIHdlIGRvbid0IG5lZWQgdG8gY29uc2lkZXIgdGhlIHNlY29uZCBub2RlIGJlY2F1c2UgaXQgY291bGRuJ3QgcG9zc2libHkgYmUgYSBiZXR0ZXIgcmVzdWx0XG5cdFx0aWYgKCBjMVJlc3VsdCApIHtcblxuXHRcdFx0Ly8gY2hlY2sgaWYgdGhlIHBvaW50IGlzIHdpdGhpbiB0aGUgc2Vjb25kIGJvdW5kc1xuXHRcdFx0Ly8gXCJwb2ludFwiIGlzIGluIHRoZSBsb2NhbCBmcmFtZSBvZiB0aGUgYnZoXG5cdFx0XHRjb25zdCBwb2ludCA9IGMxUmVzdWx0LnBvaW50WyB4eXpBeGlzIF07XG5cdFx0XHRjb25zdCBpc091dHNpZGUgPSBsZWZ0VG9SaWdodCA/XG5cdFx0XHRcdHBvaW50IDw9IGZsb2F0MzJBcnJheVsgYzIgKyBzcGxpdEF4aXMgXSA6IC8vIG1pbiBib3VuZGluZyBkYXRhXG5cdFx0XHRcdHBvaW50ID49IGZsb2F0MzJBcnJheVsgYzIgKyBzcGxpdEF4aXMgKyAzIF07IC8vIG1heCBib3VuZGluZyBkYXRhXG5cblx0XHRcdGlmICggaXNPdXRzaWRlICkge1xuXG5cdFx0XHRcdHJldHVybiBjMVJlc3VsdDtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gZWl0aGVyIHRoZXJlIHdhcyBubyBpbnRlcnNlY3Rpb24gaW4gdGhlIGZpcnN0IG5vZGUsIG9yIHRoZXJlIGNvdWxkIHN0aWxsIGJlIGEgY2xvc2VyXG5cdFx0Ly8gaW50ZXJzZWN0aW9uIGluIHRoZSBzZWNvbmQsIHNvIGNoZWNrIHRoZSBzZWNvbmQgbm9kZSBhbmQgdGhlbiB0YWtlIHRoZSBiZXR0ZXIgb2YgdGhlIHR3b1xuXHRcdGNvbnN0IGMySW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0c05vZGVCb3VuZHMoIGMyLCBmbG9hdDMyQXJyYXksIHJheSwgbmVhciwgZmFyICk7XG5cdFx0Y29uc3QgYzJSZXN1bHQgPSBjMkludGVyc2VjdGlvbiA/IF9yYXljYXN0Rmlyc3QoIGMyLCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG5lYXIsIGZhciApIDogbnVsbDtcblxuXHRcdGlmICggYzFSZXN1bHQgJiYgYzJSZXN1bHQgKSB7XG5cblx0XHRcdHJldHVybiBjMVJlc3VsdC5kaXN0YW5jZSA8PSBjMlJlc3VsdC5kaXN0YW5jZSA/IGMxUmVzdWx0IDogYzJSZXN1bHQ7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gYzFSZXN1bHQgfHwgYzJSZXN1bHQgfHwgbnVsbDtcblxuXHRcdH1cblxuXHR9XG5cbn1cblxuZXhwb3J0IHsgcmF5Y2FzdEZpcnN0X2luZGlyZWN0IH07XG4iLCAiaW1wb3J0IHsgQm94MywgTWF0cml4NCB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IE9yaWVudGVkQm94IH0gZnJvbSAnLi4vLi4vbWF0aC9PcmllbnRlZEJveC5qcyc7XG5pbXBvcnQgeyBFeHRlbmRlZFRyaWFuZ2xlIH0gZnJvbSAnLi4vLi4vbWF0aC9FeHRlbmRlZFRyaWFuZ2xlLmpzJztcbmltcG9ydCB7IHNldFRyaWFuZ2xlIH0gZnJvbSAnLi4vLi4vdXRpbHMvVHJpYW5nbGVVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgYXJyYXlUb0JveCB9IGZyb20gJy4uLy4uL3V0aWxzL0FycmF5Qm94VXRpbGl0aWVzLmpzJztcbmltcG9ydCB7IElTX0xFQUYsIE9GRlNFVCwgQ09VTlQsIEJPVU5ESU5HX0RBVEFfSU5ERVgsIExFRlRfTk9ERSwgUklHSFRfTk9ERSB9IGZyb20gJy4uL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBCdWZmZXJTdGFjayB9IGZyb20gJy4uL3V0aWxzL0J1ZmZlclN0YWNrLmpzJztcbmltcG9ydCB7IGdldFRyaUNvdW50IH0gZnJvbSAnLi4vYnVpbGQvZ2VvbWV0cnlVdGlscy5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cbi8qIFRoaXMgZmlsZSBpcyBnZW5lcmF0ZWQgZnJvbSBcImludGVyc2VjdHNHZW9tZXRyeS50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogZXNsaW50LWRpc2FibGUgaW5kZW50ICovXG5cbmNvbnN0IGJvdW5kaW5nQm94ID0gLyogQF9fUFVSRV9fICovIG5ldyBCb3gzKCk7XG5jb25zdCB0cmlhbmdsZSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgRXh0ZW5kZWRUcmlhbmdsZSgpO1xuY29uc3QgdHJpYW5nbGUyID0gLyogQF9fUFVSRV9fICovIG5ldyBFeHRlbmRlZFRyaWFuZ2xlKCk7XG5jb25zdCBpbnZlcnRlZE1hdCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTWF0cml4NCgpO1xuXG5jb25zdCBvYmIgPSAvKiBAX19QVVJFX18gKi8gbmV3IE9yaWVudGVkQm94KCk7XG5jb25zdCBvYmIyID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuXG5mdW5jdGlvbiBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QoIGJ2aCwgcm9vdCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCApIHtcblxuXHRCdWZmZXJTdGFjay5zZXRCdWZmZXIoIGJ2aC5fcm9vdHNbIHJvb3QgXSApO1xuXHRjb25zdCByZXN1bHQgPSBfaW50ZXJzZWN0c0dlb21ldHJ5KCAwLCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmggKTtcblx0QnVmZmVyU3RhY2suY2xlYXJCdWZmZXIoKTtcblxuXHRyZXR1cm4gcmVzdWx0O1xuXG59XG5cbmZ1bmN0aW9uIF9pbnRlcnNlY3RzR2VvbWV0cnkoIG5vZGVJbmRleDMyLCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmgsIGNhY2hlZE9iYiA9IG51bGwgKSB7XG5cblx0Y29uc3QgeyBmbG9hdDMyQXJyYXksIHVpbnQxNkFycmF5LCB1aW50MzJBcnJheSB9ID0gQnVmZmVyU3RhY2s7XG5cdGxldCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRpZiAoIGNhY2hlZE9iYiA9PT0gbnVsbCApIHtcblxuXHRcdGlmICggISBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94ICkge1xuXG5cdFx0XHRvdGhlckdlb21ldHJ5LmNvbXB1dGVCb3VuZGluZ0JveCgpO1xuXG5cdFx0fVxuXG5cdFx0b2JiLnNldCggb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveC5taW4sIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3gubWF4LCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0Y2FjaGVkT2JiID0gb2JiO1xuXG5cdH1cblxuXHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRjb25zdCB0aGlzR2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdFx0Y29uc3QgdGhpc0luZGV4ID0gdGhpc0dlb21ldHJ5LmluZGV4O1xuXHRcdGNvbnN0IHRoaXNQb3MgPSB0aGlzR2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblxuXHRcdGNvbnN0IG90aGVySW5kZXggPSBvdGhlckdlb21ldHJ5LmluZGV4O1xuXHRcdGNvbnN0IG90aGVyUG9zID0gb3RoZXJHZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXG5cdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblxuXHRcdC8vIGdldCB0aGUgaW52ZXJzZSBvZiB0aGUgZ2VvbWV0cnkgbWF0cml4IHNvIHdlIGNhbiB0cmFuc2Zvcm0gb3VyIHRyaWFuZ2xlcyBpbnRvIHRoZVxuXHRcdC8vIGdlb21ldHJ5IHNwYWNlIHdlJ3JlIHRyeWluZyB0byB0ZXN0LiBXZSBhc3N1bWUgdGhlcmUgYXJlIGZld2VyIHRyaWFuZ2xlcyBiZWluZyBjaGVja2VkXG5cdFx0Ly8gaGVyZS5cblx0XHRpbnZlcnRlZE1hdC5jb3B5KCBnZW9tZXRyeVRvQnZoICkuaW52ZXJ0KCk7XG5cblx0XHRpZiAoIG90aGVyR2VvbWV0cnkuYm91bmRzVHJlZSApIHtcblxuXHRcdFx0Ly8gaWYgdGhlcmUncyBhIGJvdW5kcyB0cmVlXG5cdFx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBub2RlSW5kZXgzMiApLCBmbG9hdDMyQXJyYXksIG9iYjIgKTtcblx0XHRcdG9iYjIubWF0cml4LmNvcHkoIGludmVydGVkTWF0ICk7XG5cdFx0XHRvYmIyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0Ly8gVE9ETzogdXNlIGEgdHJpYW5nbGUgaXRlcmF0aW9uIGZ1bmN0aW9uIGhlcmVcblx0XHRcdGNvbnN0IHJlcyA9IG90aGVyR2VvbWV0cnkuYm91bmRzVHJlZS5zaGFwZWNhc3QoIHtcblxuXHRcdFx0XHRpbnRlcnNlY3RzQm91bmRzOiBib3ggPT4gb2JiMi5pbnRlcnNlY3RzQm94KCBib3ggKSxcblxuXHRcdFx0XHRpbnRlcnNlY3RzVHJpYW5nbGU6IHRyaSA9PiB7XG5cblx0XHRcdFx0XHR0cmkuYS5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHR0cmkuYi5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHR0cmkuYy5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHR0cmkubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRcdC8vIHRoaXMgdHJpYW5nbGUgbmVlZHMgdG8gYmUgdHJhbnNmb3JtZWQgaW50byB0aGUgY3VycmVudCBCVkggY29vcmRpbmF0ZSBmcmFtZVxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaSApLCB0aGlzSW5kZXgsIHRoaXNQb3MgKTtcblx0XHRcdFx0XHRcdHRyaWFuZ2xlMi5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cdFx0XHRcdFx0XHRpZiAoIHRyaS5pbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlMiApICkge1xuXG5cdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHR9XG5cblxuXHRcdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdH0gKTtcblxuXHRcdFx0cmV0dXJuIHJlcztcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdC8vIGlmIHdlJ3JlIGp1c3QgZGVhbGluZyB3aXRoIHJhdyBnZW9tZXRyeVxuXHRcdFx0Y29uc3Qgb3RoZXJUcmlhbmdsZUNvdW50ID0gZ2V0VHJpQ291bnQoIG90aGVyR2VvbWV0cnkgKTtcblxuXHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0Ly8gdGhpcyB0cmlhbmdsZSBuZWVkcyB0byBiZSB0cmFuc2Zvcm1lZCBpbnRvIHRoZSBjdXJyZW50IEJWSCBjb29yZGluYXRlIGZyYW1lXG5cdFx0XHRcdGNvbnN0IHRpID0gYnZoLnJlc29sdmVUcmlhbmdsZUluZGV4KCBpICk7XG5cdFx0XHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZSwgMyAqIHRpLCB0aGlzSW5kZXgsIHRoaXNQb3MgKTtcblxuXG5cdFx0XHRcdHRyaWFuZ2xlLmEuYXBwbHlNYXRyaXg0KCBpbnZlcnRlZE1hdCApO1xuXHRcdFx0XHR0cmlhbmdsZS5iLmFwcGx5TWF0cml4NCggaW52ZXJ0ZWRNYXQgKTtcblx0XHRcdFx0dHJpYW5nbGUuYy5hcHBseU1hdHJpeDQoIGludmVydGVkTWF0ICk7XG5cdFx0XHRcdHRyaWFuZ2xlLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IG90aGVyVHJpYW5nbGVDb3VudCAqIDM7IGkyIDwgbDI7IGkyICs9IDMgKSB7XG5cblx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCBpMiwgb3RoZXJJbmRleCwgb3RoZXJQb3MgKTtcblx0XHRcdFx0XHR0cmlhbmdsZTIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0aWYgKCB0cmlhbmdsZS5pbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlMiApICkge1xuXG5cdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXG5cdFx0fVxuXG5cdH0gZWxzZSB7XG5cblx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdGNvbnN0IHJpZ2h0ID0gUklHSFRfTk9ERSggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICk7XG5cblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBsZWZ0ICksIGZsb2F0MzJBcnJheSwgYm91bmRpbmdCb3ggKTtcblx0XHRjb25zdCBsZWZ0SW50ZXJzZWN0aW9uID1cblx0XHRcdGNhY2hlZE9iYi5pbnRlcnNlY3RzQm94KCBib3VuZGluZ0JveCApICYmXG5cdFx0XHRfaW50ZXJzZWN0c0dlb21ldHJ5KCBsZWZ0LCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmgsIGNhY2hlZE9iYiApO1xuXG5cdFx0aWYgKCBsZWZ0SW50ZXJzZWN0aW9uICkgcmV0dXJuIHRydWU7XG5cblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCByaWdodCApLCBmbG9hdDMyQXJyYXksIGJvdW5kaW5nQm94ICk7XG5cdFx0Y29uc3QgcmlnaHRJbnRlcnNlY3Rpb24gPVxuXHRcdFx0Y2FjaGVkT2JiLmludGVyc2VjdHNCb3goIGJvdW5kaW5nQm94ICkgJiZcblx0XHRcdF9pbnRlcnNlY3RzR2VvbWV0cnkoIHJpZ2h0LCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmgsIGNhY2hlZE9iYiApO1xuXG5cdFx0aWYgKCByaWdodEludGVyc2VjdGlvbiApIHJldHVybiB0cnVlO1xuXG5cdFx0cmV0dXJuIGZhbHNlO1xuXG5cdH1cblxufVxuXG5leHBvcnQgeyBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QgfTtcbiIsICJpbXBvcnQgeyBNYXRyaXg0LCBWZWN0b3IzIH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgT3JpZW50ZWRCb3ggfSBmcm9tICcuLi8uLi9tYXRoL09yaWVudGVkQm94LmpzJztcbmltcG9ydCB7IHNldFRyaWFuZ2xlIH0gZnJvbSAnLi4vLi4vdXRpbHMvVHJpYW5nbGVVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgZ2V0VHJpQ291bnQgfSBmcm9tICcuLi9idWlsZC9nZW9tZXRyeVV0aWxzLmpzJztcbmltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGVQb29sIH0gZnJvbSAnLi4vLi4vdXRpbHMvRXh0ZW5kZWRUcmlhbmdsZVBvb2wuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiY2xvc2VzdFBvaW50VG9HZW9tZXRyeS50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuY29uc3QgdGVtcE1hdHJpeCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTWF0cml4NCgpO1xuY29uc3Qgb2JiID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuY29uc3Qgb2JiMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgT3JpZW50ZWRCb3goKTtcbmNvbnN0IHRlbXAxID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgdGVtcDMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IHRlbXA0ID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cbmZ1bmN0aW9uIGNsb3Nlc3RQb2ludFRvR2VvbWV0cnlfaW5kaXJlY3QoXG5cdGJ2aCxcblx0b3RoZXJHZW9tZXRyeSxcblx0Z2VvbWV0cnlUb0J2aCxcblx0dGFyZ2V0MSA9IHsgfSxcblx0dGFyZ2V0MiA9IHsgfSxcblx0bWluVGhyZXNob2xkID0gMCxcblx0bWF4VGhyZXNob2xkID0gSW5maW5pdHksXG4pIHtcblxuXHRpZiAoICEgb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveCApIHtcblxuXHRcdG90aGVyR2VvbWV0cnkuY29tcHV0ZUJvdW5kaW5nQm94KCk7XG5cblx0fVxuXG5cdG9iYi5zZXQoIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3gubWluLCBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94Lm1heCwgZ2VvbWV0cnlUb0J2aCApO1xuXHRvYmIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdGNvbnN0IGdlb21ldHJ5ID0gYnZoLmdlb21ldHJ5O1xuXHRjb25zdCBwb3MgPSBnZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXHRjb25zdCBpbmRleCA9IGdlb21ldHJ5LmluZGV4O1xuXHRjb25zdCBvdGhlclBvcyA9IG90aGVyR2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0Y29uc3Qgb3RoZXJJbmRleCA9IG90aGVyR2VvbWV0cnkuaW5kZXg7XG5cdGNvbnN0IHRyaWFuZ2xlID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdGNvbnN0IHRyaWFuZ2xlMiA9IEV4dGVuZGVkVHJpYW5nbGVQb29sLmdldFByaW1pdGl2ZSgpO1xuXG5cdGxldCB0ZW1wVGFyZ2V0MSA9IHRlbXAxO1xuXHRsZXQgdGVtcFRhcmdldERlc3QxID0gdGVtcDI7XG5cdGxldCB0ZW1wVGFyZ2V0MiA9IG51bGw7XG5cdGxldCB0ZW1wVGFyZ2V0RGVzdDIgPSBudWxsO1xuXG5cdGlmICggdGFyZ2V0MiApIHtcblxuXHRcdHRlbXBUYXJnZXQyID0gdGVtcDM7XG5cdFx0dGVtcFRhcmdldERlc3QyID0gdGVtcDQ7XG5cblx0fVxuXG5cdGxldCBjbG9zZXN0RGlzdGFuY2UgPSBJbmZpbml0eTtcblx0bGV0IGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gbnVsbDtcblx0bGV0IGNsb3Nlc3REaXN0YW5jZU90aGVyVHJpSW5kZXggPSBudWxsO1xuXHR0ZW1wTWF0cml4LmNvcHkoIGdlb21ldHJ5VG9CdmggKS5pbnZlcnQoKTtcblx0b2JiMi5tYXRyaXguY29weSggdGVtcE1hdHJpeCApO1xuXHRidmguc2hhcGVjYXN0KFxuXHRcdHtcblxuXHRcdFx0Ym91bmRzVHJhdmVyc2VPcmRlcjogYm94ID0+IHtcblxuXHRcdFx0XHRyZXR1cm4gb2JiLmRpc3RhbmNlVG9Cb3goIGJveCApO1xuXG5cdFx0XHR9LFxuXG5cdFx0XHRpbnRlcnNlY3RzQm91bmRzOiAoIGJveCwgaXNMZWFmLCBzY29yZSApID0+IHtcblxuXHRcdFx0XHRpZiAoIHNjb3JlIDwgY2xvc2VzdERpc3RhbmNlICYmIHNjb3JlIDwgbWF4VGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0Ly8gaWYgd2Uga25vdyB0aGUgdHJpYW5nbGVzIG9mIHRoaXMgYm91bmRzIHdpbGwgYmUgaW50ZXJzZWN0ZWQgbmV4dCB0aGVuXG5cdFx0XHRcdFx0Ly8gc2F2ZSB0aGUgYm91bmRzIHRvIHVzZSBkdXJpbmcgdHJpYW5nbGUgY2hlY2tzLlxuXHRcdFx0XHRcdGlmICggaXNMZWFmICkge1xuXG5cdFx0XHRcdFx0XHRvYmIyLm1pbi5jb3B5KCBib3gubWluICk7XG5cdFx0XHRcdFx0XHRvYmIyLm1heC5jb3B5KCBib3gubWF4ICk7XG5cdFx0XHRcdFx0XHRvYmIyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdH0sXG5cblx0XHRcdGludGVyc2VjdHNSYW5nZTogKCBvZmZzZXQsIGNvdW50ICkgPT4ge1xuXG5cdFx0XHRcdGlmICggb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlICkge1xuXG5cdFx0XHRcdFx0Ly8gaWYgdGhlIG90aGVyIGdlb21ldHJ5IGhhcyBhIGJ2aCB0aGVuIHVzZSB0aGUgYWNjZWxlcmF0ZWQgcGF0aCB3aGVyZSB3ZSB1c2Ugc2hhcGVjYXN0IHRvIGZpbmRcblx0XHRcdFx0XHQvLyB0aGUgY2xvc2VzdCBib3VuZHMgaW4gdGhlIG90aGVyIGdlb21ldHJ5IHRvIGNoZWNrLlxuXHRcdFx0XHRcdGNvbnN0IG90aGVyQnZoID0gb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlO1xuXHRcdFx0XHRcdHJldHVybiBvdGhlckJ2aC5zaGFwZWNhc3QoIHtcblx0XHRcdFx0XHRcdGJvdW5kc1RyYXZlcnNlT3JkZXI6IGJveCA9PiB7XG5cblx0XHRcdFx0XHRcdFx0cmV0dXJuIG9iYjIuZGlzdGFuY2VUb0JveCggYm94ICk7XG5cblx0XHRcdFx0XHRcdH0sXG5cblx0XHRcdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6ICggYm94LCBpc0xlYWYsIHNjb3JlICkgPT4ge1xuXG5cdFx0XHRcdFx0XHRcdHJldHVybiBzY29yZSA8IGNsb3Nlc3REaXN0YW5jZSAmJiBzY29yZSA8IG1heFRocmVzaG9sZDtcblxuXHRcdFx0XHRcdFx0fSxcblxuXHRcdFx0XHRcdFx0aW50ZXJzZWN0c1JhbmdlOiAoIG90aGVyT2Zmc2V0LCBvdGhlckNvdW50ICkgPT4ge1xuXG5cdFx0XHRcdFx0XHRcdGZvciAoIGxldCBpMiA9IG90aGVyT2Zmc2V0LCBsMiA9IG90aGVyT2Zmc2V0ICsgb3RoZXJDb3VudDsgaTIgPCBsMjsgaTIgKysgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRjb25zdCB0aTIgPSBvdGhlckJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaTIgKTtcblx0XHRcdFx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCAzICogdGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmIuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmMuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0LCBsID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRjb25zdCB0aSA9IGJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaSApO1xuXHRcdFx0XHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCAzICogdGksIGluZGV4LCBwb3MgKTtcblxuXHRcdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRjb25zdCBkaXN0ID0gdHJpYW5nbGUuZGlzdGFuY2VUb1RyaWFuZ2xlKCB0cmlhbmdsZTIsIHRlbXBUYXJnZXQxLCB0ZW1wVGFyZ2V0MiApO1xuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0MS5jb3B5KCB0ZW1wVGFyZ2V0MSApO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGlmICggdGVtcFRhcmdldERlc3QyICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QyLmNvcHkoIHRlbXBUYXJnZXQyICk7XG5cblx0XHRcdFx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZSA9IGRpc3Q7XG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gaTtcblx0XHRcdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IGkyO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHRcdC8vIHN0b3AgdHJhdmVyc2FsIGlmIHdlIGZpbmQgYSBwb2ludCB0aGF0J3MgdW5kZXIgdGhlIGdpdmVuIHRocmVzaG9sZFxuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgbWluVGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHR9LFxuXHRcdFx0XHRcdH0gKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0Ly8gSWYgbm8gYm91bmRzIHRyZWUgdGhlbiB3ZSdsbCBqdXN0IGNoZWNrIGV2ZXJ5IHRyaWFuZ2xlLlxuXHRcdFx0XHRcdGNvbnN0IHRyaUNvdW50ID0gZ2V0VHJpQ291bnQoIG90aGVyR2VvbWV0cnkgKTtcblx0XHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IHRyaUNvdW50OyBpMiA8IGwyOyBpMiArKyApIHtcblxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHR0cmlhbmdsZTIuYi5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHRcdHRyaWFuZ2xlMi5jLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRcdFx0Y29uc3QgdGkgPSBidmgucmVzb2x2ZVRyaWFuZ2xlSW5kZXgoIGkgKTtcblx0XHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCAzICogdGksIGluZGV4LCBwb3MgKTtcblxuXHRcdFx0XHRcdFx0XHR0cmlhbmdsZS5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblx0XHRcdFx0XHRcdFx0Y29uc3QgZGlzdCA9IHRyaWFuZ2xlLmRpc3RhbmNlVG9UcmlhbmdsZSggdHJpYW5nbGUyLCB0ZW1wVGFyZ2V0MSwgdGVtcFRhcmdldDIgKTtcblx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QxLmNvcHkoIHRlbXBUYXJnZXQxICk7XG5cblx0XHRcdFx0XHRcdFx0XHRpZiAoIHRlbXBUYXJnZXREZXN0MiApIHtcblxuXHRcdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QyLmNvcHkoIHRlbXBUYXJnZXQyICk7XG5cblx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHRjbG9zZXN0RGlzdGFuY2UgPSBkaXN0O1xuXHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gaTtcblx0XHRcdFx0XHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VPdGhlclRyaUluZGV4ID0gaTI7XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdC8vIHN0b3AgdHJhdmVyc2FsIGlmIHdlIGZpbmQgYSBwb2ludCB0aGF0J3MgdW5kZXIgdGhlIGdpdmVuIHRocmVzaG9sZFxuXHRcdFx0XHRcdFx0XHRpZiAoIGRpc3QgPCBtaW5UaHJlc2hvbGQgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH0sXG5cblx0XHR9XG5cblx0KTtcblxuXHRFeHRlbmRlZFRyaWFuZ2xlUG9vbC5yZWxlYXNlUHJpbWl0aXZlKCB0cmlhbmdsZSApO1xuXHRFeHRlbmRlZFRyaWFuZ2xlUG9vbC5yZWxlYXNlUHJpbWl0aXZlKCB0cmlhbmdsZTIgKTtcblxuXHRpZiAoIGNsb3Nlc3REaXN0YW5jZSA9PT0gSW5maW5pdHkgKSB7XG5cblx0XHRyZXR1cm4gbnVsbDtcblxuXHR9XG5cblx0aWYgKCAhIHRhcmdldDEucG9pbnQgKSB7XG5cblx0XHR0YXJnZXQxLnBvaW50ID0gdGVtcFRhcmdldERlc3QxLmNsb25lKCk7XG5cblx0fSBlbHNlIHtcblxuXHRcdHRhcmdldDEucG9pbnQuY29weSggdGVtcFRhcmdldERlc3QxICk7XG5cblx0fVxuXG5cdHRhcmdldDEuZGlzdGFuY2UgPSBjbG9zZXN0RGlzdGFuY2UsXG5cdHRhcmdldDEuZmFjZUluZGV4ID0gY2xvc2VzdERpc3RhbmNlVHJpSW5kZXg7XG5cblx0aWYgKCB0YXJnZXQyICkge1xuXG5cdFx0aWYgKCAhIHRhcmdldDIucG9pbnQgKSB0YXJnZXQyLnBvaW50ID0gdGVtcFRhcmdldERlc3QyLmNsb25lKCk7XG5cdFx0ZWxzZSB0YXJnZXQyLnBvaW50LmNvcHkoIHRlbXBUYXJnZXREZXN0MiApO1xuXHRcdHRhcmdldDIucG9pbnQuYXBwbHlNYXRyaXg0KCB0ZW1wTWF0cml4ICk7XG5cdFx0dGVtcFRhcmdldERlc3QxLmFwcGx5TWF0cml4NCggdGVtcE1hdHJpeCApO1xuXHRcdHRhcmdldDIuZGlzdGFuY2UgPSB0ZW1wVGFyZ2V0RGVzdDEuc3ViKCB0YXJnZXQyLnBvaW50ICkubGVuZ3RoKCk7XG5cdFx0dGFyZ2V0Mi5mYWNlSW5kZXggPSBjbG9zZXN0RGlzdGFuY2VPdGhlclRyaUluZGV4O1xuXG5cdH1cblxuXHRyZXR1cm4gdGFyZ2V0MTtcblxufVxuXG5leHBvcnQgeyBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5X2luZGlyZWN0IH07XG4iLCAiLy8gY29udmVydHMgdGhlIGdpdmVuIEJWSCByYXljYXN0IGludGVyc2VjdGlvbiB0byBhbGlnbiB3aXRoIHRoZSB0aHJlZS5qcyByYXljYXN0XG4vLyBzdHJ1Y3R1cmUgKGluY2x1ZGUgb2JqZWN0LCB3b3JsZCBzcGFjZSBkaXN0YW5jZSBhbmQgcG9pbnQpLlxuZXhwb3J0IGZ1bmN0aW9uIGNvbnZlcnRSYXljYXN0SW50ZXJzZWN0KCBoaXQsIG9iamVjdCwgcmF5Y2FzdGVyICkge1xuXG5cdGlmICggaGl0ID09PSBudWxsICkge1xuXG5cdFx0cmV0dXJuIG51bGw7XG5cblx0fVxuXG5cdGhpdC5wb2ludC5hcHBseU1hdHJpeDQoIG9iamVjdC5tYXRyaXhXb3JsZCApO1xuXHRoaXQuZGlzdGFuY2UgPSBoaXQucG9pbnQuZGlzdGFuY2VUbyggcmF5Y2FzdGVyLnJheS5vcmlnaW4gKTtcblx0aGl0Lm9iamVjdCA9IG9iamVjdDtcblxuXHRyZXR1cm4gaGl0O1xuXG59XG4iLCAiLyoqIEBpbXBvcnQgeyBSYXljYXN0ZXIsIEludGVyc2VjdGlvbiB9IGZyb20gJ3RocmVlJyAqL1xuLyoqIEBpbXBvcnQgeyBHZW9tZXRyeUJWSCB9IGZyb20gJy4uL2NvcmUvR2VvbWV0cnlCVkguanMnICovXG5pbXBvcnQgeyBNZXNoLCBQb2ludHMsIExpbmUsIExpbmVMb29wLCBMaW5lU2VnbWVudHMsIFNwaGVyZSwgQmF0Y2hlZE1lc2gsIFJFVklTSU9OIH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgTWVzaEJWSCB9IGZyb20gJy4uL2NvcmUvTWVzaEJWSC5qcyc7XG5cbmNvbnN0IElTX1JFVklTSU9OXzE2NiA9IHBhcnNlSW50KCBSRVZJU0lPTiApID49IDE2NjtcblxuLy8gVE9ETzogaG93IGNhbiB3ZSBleHBhbmQgdGhlc2UgcmF5Y2FzdCBmdW5jdGlvbnM/XG5jb25zdCBfcmF5Y2FzdEZ1bmN0aW9ucyA9IHtcblx0J01lc2gnOiBNZXNoLnByb3RvdHlwZS5yYXljYXN0LFxuXHQnTGluZSc6IExpbmUucHJvdG90eXBlLnJheWNhc3QsXG5cdCdMaW5lU2VnbWVudHMnOiBMaW5lU2VnbWVudHMucHJvdG90eXBlLnJheWNhc3QsXG5cdCdMaW5lTG9vcCc6IExpbmVMb29wLnByb3RvdHlwZS5yYXljYXN0LFxuXHQnUG9pbnRzJzogUG9pbnRzLnByb3RvdHlwZS5yYXljYXN0LFxuXHQnQmF0Y2hlZE1lc2gnOiBCYXRjaGVkTWVzaC5wcm90b3R5cGUucmF5Y2FzdCxcbn07XG5cbmNvbnN0IF9tZXNoID0gLyogQF9fUFVSRV9fICovIG5ldyBNZXNoKCk7XG5jb25zdCBfYmF0Y2hJbnRlcnNlY3RzID0gW107XG5cbi8qKlxuICogQW4gYWNjZWxlcmF0ZWQgcmF5Y2FzdCBmdW5jdGlvbiB3aXRoIHRoZSBzYW1lIHNpZ25hdHVyZSBhcyBgVEhSRUUuTWVzaC5yYXljYXN0YC4gVXNlcyB0aGUgQlZIXG4gKiBmb3IgcmF5Y2FzdGluZyBpZiBpdCdzIGF2YWlsYWJsZSBvdGhlcndpc2UgaXQgZmFsbHMgYmFjayB0byB0aGUgYnVpbHQtaW4gYXBwcm9hY2guIFRoZSByZXN1bHRzXG4gKiBvZiB0aGUgZnVuY3Rpb24gYXJlIGRlc2lnbmVkIHRvIGJlIGlkZW50aWNhbCB0byB0aGUgcmVzdWx0cyBvZiB0aGUgY29udmVudGlvbmFsXG4gKiBgVEhSRUUuTWVzaC5yYXljYXN0YCByZXN1bHRzLlxuICpcbiAqIElmIHRoZSByYXljYXN0ZXIgb2JqZWN0IGJlaW5nIHVzZWQgaGFzIGEgcHJvcGVydHkgYGZpcnN0SGl0T25seWAgc2V0IHRvIGB0cnVlYCwgdGhlbiB0aGVcbiAqIHJheWNhc3Rpbmcgd2lsbCB0ZXJtaW5hdGUgYXMgc29vbiBhcyBpdCBmaW5kcyB0aGUgY2xvc2VzdCBpbnRlcnNlY3Rpb24gdG8gdGhlIHJheSdzIG9yaWdpbiBhbmRcbiAqIHJldHVybiBvbmx5IHRoYXQgaW50ZXJzZWN0aW9uLiBUaGlzIGlzIHR5cGljYWxseSBzZXZlcmFsIHRpbWVzIGZhc3RlciB0aGFuIHNlYXJjaGluZyBmb3IgYWxsXG4gKiBpbnRlcnNlY3Rpb25zLlxuICpcbiAqIEBzZWN0aW9uIEV4dGVuc2lvbiBVdGlsaXRpZXNcbiAqIEBwYXJhbSB7UmF5Y2FzdGVyfSByYXljYXN0ZXJcbiAqIEBwYXJhbSB7QXJyYXk8SW50ZXJzZWN0aW9uPn0gaW50ZXJzZWN0c1xuICogQHJldHVybnMge3ZvaWR9XG4gKi9cbmV4cG9ydCBmdW5jdGlvbiBhY2NlbGVyYXRlZFJheWNhc3QoIHJheWNhc3RlciwgaW50ZXJzZWN0cyApIHtcblxuXHRpZiAoIHRoaXMuaXNCYXRjaGVkTWVzaCApIHtcblxuXHRcdGFjY2VsZXJhdGVkQmF0Y2hlZE1lc2hSYXljYXN0LmNhbGwoIHRoaXMsIHJheWNhc3RlciwgaW50ZXJzZWN0cyApO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRjb25zdCB7IGdlb21ldHJ5IH0gPSB0aGlzO1xuXHRcdGlmICggZ2VvbWV0cnkuYm91bmRzVHJlZSApIHtcblxuXHRcdFx0Z2VvbWV0cnkuYm91bmRzVHJlZS5yYXljYXN0T2JqZWN0M0QoIHRoaXMsIHJheWNhc3RlciwgaW50ZXJzZWN0cyApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0bGV0IHJheWNhc3RGdW5jdGlvbjtcblx0XHRcdGlmICggdGhpcyBpbnN0YW5jZW9mIE1lc2ggKSB7XG5cblx0XHRcdFx0cmF5Y2FzdEZ1bmN0aW9uID0gX3JheWNhc3RGdW5jdGlvbnMuTWVzaDtcblxuXHRcdFx0fSBlbHNlIGlmICggdGhpcyBpbnN0YW5jZW9mIExpbmVTZWdtZW50cyApIHtcblxuXHRcdFx0XHRyYXljYXN0RnVuY3Rpb24gPSBfcmF5Y2FzdEZ1bmN0aW9ucy5MaW5lU2VnbWVudHM7XG5cblx0XHRcdH0gZWxzZSBpZiAoIHRoaXMgaW5zdGFuY2VvZiBMaW5lTG9vcCApIHtcblxuXHRcdFx0XHRyYXljYXN0RnVuY3Rpb24gPSBfcmF5Y2FzdEZ1bmN0aW9ucy5MaW5lTG9vcDtcblxuXHRcdFx0fSBlbHNlIGlmICggdGhpcyBpbnN0YW5jZW9mIExpbmUgKSB7XG5cblx0XHRcdFx0cmF5Y2FzdEZ1bmN0aW9uID0gX3JheWNhc3RGdW5jdGlvbnMuTGluZTtcblxuXHRcdFx0fSBlbHNlIGlmICggdGhpcyBpbnN0YW5jZW9mIFBvaW50cyApIHtcblxuXHRcdFx0XHRyYXljYXN0RnVuY3Rpb24gPSBfcmF5Y2FzdEZ1bmN0aW9ucy5Qb2ludHM7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIOiBGYWxsYmFjayByYXljYXN0IGZ1bmN0aW9uIG5vdCBmb3VuZC4nICk7XG5cblx0XHRcdH1cblxuXHRcdFx0cmF5Y2FzdEZ1bmN0aW9uLmNhbGwoIHRoaXMsIHJheWNhc3RlciwgaW50ZXJzZWN0cyApO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5mdW5jdGlvbiBhY2NlbGVyYXRlZEJhdGNoZWRNZXNoUmF5Y2FzdCggcmF5Y2FzdGVyLCBpbnRlcnNlY3RzICkge1xuXG5cdGlmICggdGhpcy5ib3VuZHNUcmVlcyApIHtcblxuXHRcdC8vIFRPRE86IHJlbW92ZSB1c2Ugb2YgZ2VvbWV0cnkgaW5mbywgaW5zdGFuY2UgaW5mbyB3aGVuIHIxNzAgaXMgbWluaW11bSB2ZXJzaW9uXG5cdFx0Y29uc3QgYm91bmRzVHJlZXMgPSB0aGlzLmJvdW5kc1RyZWVzO1xuXHRcdGNvbnN0IGRyYXdJbmZvID0gdGhpcy5fZHJhd0luZm8gfHwgdGhpcy5faW5zdGFuY2VJbmZvO1xuXHRcdGNvbnN0IGRyYXdSYW5nZXMgPSB0aGlzLl9kcmF3UmFuZ2VzIHx8IHRoaXMuX2dlb21ldHJ5SW5mbztcblx0XHRjb25zdCBtYXRyaXhXb3JsZCA9IHRoaXMubWF0cml4V29ybGQ7XG5cblx0XHRfbWVzaC5tYXRlcmlhbCA9IHRoaXMubWF0ZXJpYWw7XG5cdFx0X21lc2guZ2VvbWV0cnkgPSB0aGlzLmdlb21ldHJ5O1xuXG5cdFx0Y29uc3Qgb2xkQm91bmRzVHJlZSA9IF9tZXNoLmdlb21ldHJ5LmJvdW5kc1RyZWU7XG5cdFx0Y29uc3Qgb2xkRHJhd1JhbmdlID0gX21lc2guZ2VvbWV0cnkuZHJhd1JhbmdlO1xuXG5cdFx0aWYgKCBfbWVzaC5nZW9tZXRyeS5ib3VuZGluZ1NwaGVyZSA9PT0gbnVsbCApIHtcblxuXHRcdFx0X21lc2guZ2VvbWV0cnkuYm91bmRpbmdTcGhlcmUgPSBuZXcgU3BoZXJlKCk7XG5cblx0XHR9XG5cblx0XHQvLyBUT0RPOiBwcm92aWRlIG5ldyBtZXRob2QgdG8gZ2V0IGluc3RhbmNlcyBjb3VudCBpbnN0ZWFkIG9mICdkcmF3SW5mby5sZW5ndGgnXG5cdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gZHJhd0luZm8ubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0aWYgKCAhIHRoaXMuZ2V0VmlzaWJsZUF0KCBpICkgKSB7XG5cblx0XHRcdFx0Y29udGludWU7XG5cblx0XHRcdH1cblxuXHRcdFx0Ly8gVE9ETzogdXNlIGdldEdlb21ldHJ5SW5kZXhcblx0XHRcdGNvbnN0IGdlb21ldHJ5SWQgPSBkcmF3SW5mb1sgaSBdLmdlb21ldHJ5SW5kZXg7XG5cblx0XHRcdF9tZXNoLmdlb21ldHJ5LmJvdW5kc1RyZWUgPSBib3VuZHNUcmVlc1sgZ2VvbWV0cnlJZCBdO1xuXG5cdFx0XHR0aGlzLmdldE1hdHJpeEF0KCBpLCBfbWVzaC5tYXRyaXhXb3JsZCApLnByZW11bHRpcGx5KCBtYXRyaXhXb3JsZCApO1xuXG5cdFx0XHRpZiAoICEgX21lc2guZ2VvbWV0cnkuYm91bmRzVHJlZSApIHtcblxuXHRcdFx0XHR0aGlzLmdldEJvdW5kaW5nQm94QXQoIGdlb21ldHJ5SWQsIF9tZXNoLmdlb21ldHJ5LmJvdW5kaW5nQm94ICk7XG5cdFx0XHRcdHRoaXMuZ2V0Qm91bmRpbmdTcGhlcmVBdCggZ2VvbWV0cnlJZCwgX21lc2guZ2VvbWV0cnkuYm91bmRpbmdTcGhlcmUgKTtcblxuXHRcdFx0XHRjb25zdCBkcmF3UmFuZ2UgPSBkcmF3UmFuZ2VzWyBnZW9tZXRyeUlkIF07XG5cdFx0XHRcdF9tZXNoLmdlb21ldHJ5LnNldERyYXdSYW5nZSggZHJhd1JhbmdlLnN0YXJ0LCBkcmF3UmFuZ2UuY291bnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRfbWVzaC5yYXljYXN0KCByYXljYXN0ZXIsIF9iYXRjaEludGVyc2VjdHMgKTtcblxuXHRcdFx0Zm9yICggbGV0IGogPSAwLCBsID0gX2JhdGNoSW50ZXJzZWN0cy5sZW5ndGg7IGogPCBsOyBqICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGludGVyc2VjdCA9IF9iYXRjaEludGVyc2VjdHNbIGogXTtcblx0XHRcdFx0aW50ZXJzZWN0Lm9iamVjdCA9IHRoaXM7XG5cdFx0XHRcdGludGVyc2VjdC5iYXRjaElkID0gaTtcblx0XHRcdFx0aW50ZXJzZWN0cy5wdXNoKCBpbnRlcnNlY3QgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRfYmF0Y2hJbnRlcnNlY3RzLmxlbmd0aCA9IDA7XG5cblx0XHR9XG5cblx0XHRfbWVzaC5nZW9tZXRyeS5ib3VuZHNUcmVlID0gb2xkQm91bmRzVHJlZTtcblx0XHRfbWVzaC5nZW9tZXRyeS5kcmF3UmFuZ2UgPSBvbGREcmF3UmFuZ2U7XG5cdFx0X21lc2gubWF0ZXJpYWwgPSBudWxsO1xuXHRcdF9tZXNoLmdlb21ldHJ5ID0gbnVsbDtcblxuXHR9IGVsc2Uge1xuXG5cdFx0X3JheWNhc3RGdW5jdGlvbnMuQmF0Y2hlZE1lc2guY2FsbCggdGhpcywgcmF5Y2FzdGVyLCBpbnRlcnNlY3RzICk7XG5cblx0fVxuXG59XG5cbi8qKlxuICogQSBwcmUtbWFkZSBCdWZmZXJHZW9tZXRyeSBleHRlbnNpb24gZnVuY3Rpb24gdGhhdCBidWlsZHMgYSBuZXcgQlZILCBhc3NpZ25zIGl0IHRvIGBib3VuZHNUcmVlYFxuICogZm9yIEJ1ZmZlckdlb21ldHJ5LCBhbmQgYXBwbGllcyB0aGUgbmV3IGluZGV4IGJ1ZmZlciB0byB0aGUgZ2VvbWV0cnkuIENvbXBhcmFibGUgdG9cbiAqIGBjb21wdXRlQm91bmRpbmdCb3hgIGFuZCBgY29tcHV0ZUJvdW5kaW5nU3BoZXJlYC5cbiAqXG4gKiBgYGBqc1xuICogVEhSRUUuQnVmZmVyR2VvbWV0cnkucHJvdG90eXBlLmNvbXB1dGVCb3VuZHNUcmVlID0gY29tcHV0ZUJvdW5kc1RyZWU7XG4gKiBgYGBcbiAqXG4gKiBAc2VjdGlvbiBFeHRlbnNpb24gVXRpbGl0aWVzXG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG4gKiBAcmV0dXJucyB7R2VvbWV0cnlCVkh9XG4gKi9cbmV4cG9ydCBmdW5jdGlvbiBjb21wdXRlQm91bmRzVHJlZSggb3B0aW9ucyA9IHt9ICkge1xuXG5cdGNvbnN0IHsgdHlwZSA9IE1lc2hCVkggfSA9IG9wdGlvbnM7XG5cdHRoaXMuYm91bmRzVHJlZSA9IG5ldyB0eXBlKCB0aGlzLCBvcHRpb25zICk7XG5cdHJldHVybiB0aGlzLmJvdW5kc1RyZWU7XG5cbn1cblxuLyoqXG4gKiBBIEJ1ZmZlckdlb21ldHJ5IGV4dGVuc2lvbiBmdW5jdGlvbiB0aGF0IGRpc3Bvc2VzIG9mIHRoZSBCVkguXG4gKlxuICogYGBganNcbiAqIFRIUkVFLkJ1ZmZlckdlb21ldHJ5LnByb3RvdHlwZS5kaXNwb3NlQm91bmRzVHJlZSA9IGRpc3Bvc2VCb3VuZHNUcmVlO1xuICogYGBgXG4gKlxuICogQHNlY3Rpb24gRXh0ZW5zaW9uIFV0aWxpdGllc1xuICogQHJldHVybnMge3ZvaWR9XG4gKi9cbmV4cG9ydCBmdW5jdGlvbiBkaXNwb3NlQm91bmRzVHJlZSgpIHtcblxuXHR0aGlzLmJvdW5kc1RyZWUgPSBudWxsO1xuXG59XG5cbi8qKlxuICogRXF1aXZhbGVudCBvZiBgY29tcHV0ZUJvdW5kc1RyZWVgIGZvciBgQmF0Y2hlZE1lc2hgLiBDcmVhdGVzIHRoZVxuICogYEJhdGNoZWRNZXNoLmJvdW5kc1RyZWVzYCBhcnJheSBpZiBpdCBkb2VzIG5vdCBleGlzdC4gSWYgYGluZGV4YCBpcyBgLTFgXG4gKiBCVkhzIGZvciBhbGwgYXZhaWxhYmxlIGdlb21ldHJpZXMgYXJlIGdlbmVyYXRlZCBhbmQgdGhlIGZ1bGwgYXJyYXkgaXNcbiAqIHJldHVybmVkOyBvdGhlcndpc2Ugb25seSB0aGUgQlZIIGF0IHRoYXQgZ2VvbWV0cnkgaW5kZXggaXMgZ2VuZXJhdGVkIGFuZFxuICogcmV0dXJuZWQuXG4gKlxuICogYGBganNcbiAqIFRIUkVFLkJhdGNoZWRNZXNoLnByb3RvdHlwZS5jb21wdXRlQm91bmRzVHJlZSA9IGNvbXB1dGVCYXRjaGVkQm91bmRzVHJlZTtcbiAqIGBgYFxuICpcbiAqIEBzZWN0aW9uIEV4dGVuc2lvbiBVdGlsaXRpZXNcbiAqIEBwYXJhbSB7bnVtYmVyfSBbaW5kZXg9LTFdXG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG4gKiBAcmV0dXJucyB7R2VvbWV0cnlCVkggfCBBcnJheTxHZW9tZXRyeUJWSD4gfCBudWxsfVxuICovXG5leHBvcnQgZnVuY3Rpb24gY29tcHV0ZUJhdGNoZWRCb3VuZHNUcmVlKCBpbmRleCA9IC0gMSwgb3B0aW9ucyA9IHt9ICkge1xuXG5cdGlmICggISBJU19SRVZJU0lPTl8xNjYgKSB7XG5cblx0XHR0aHJvdyBuZXcgRXJyb3IoICdCYXRjaGVkTWVzaDogVGhyZWUgcjE2NisgaXMgcmVxdWlyZWQgdG8gY29tcHV0ZSBib3VuZHMgdHJlZXMuJyApO1xuXG5cdH1cblxuXHRvcHRpb25zID0ge1xuXHRcdC4uLm9wdGlvbnMsXG5cdFx0cmFuZ2U6IG51bGxcblx0fTtcblxuXHRjb25zdCBkcmF3UmFuZ2VzID0gdGhpcy5fZHJhd1JhbmdlcyB8fCB0aGlzLl9nZW9tZXRyeUluZm87XG5cdGNvbnN0IGdlb21ldHJ5Q291bnQgPSB0aGlzLl9nZW9tZXRyeUNvdW50O1xuXHRpZiAoICEgdGhpcy5ib3VuZHNUcmVlcyApIHtcblxuXHRcdHRoaXMuYm91bmRzVHJlZXMgPSBuZXcgQXJyYXkoIGdlb21ldHJ5Q291bnQgKS5maWxsKCBudWxsICk7XG5cblx0fVxuXG5cdGNvbnN0IGJvdW5kc1RyZWVzID0gdGhpcy5ib3VuZHNUcmVlcztcblx0d2hpbGUgKCBib3VuZHNUcmVlcy5sZW5ndGggPCBnZW9tZXRyeUNvdW50ICkge1xuXG5cdFx0Ym91bmRzVHJlZXMucHVzaCggbnVsbCApO1xuXG5cdH1cblxuXHRpZiAoIGluZGV4IDwgMCApIHtcblxuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IGdlb21ldHJ5Q291bnQ7IGkgKysgKSB7XG5cblx0XHRcdG9wdGlvbnMucmFuZ2UgPSBkcmF3UmFuZ2VzWyBpIF07XG5cdFx0XHRib3VuZHNUcmVlc1sgaSBdID0gbmV3IE1lc2hCVkgoIHRoaXMuZ2VvbWV0cnksIG9wdGlvbnMgKTtcblxuXHRcdH1cblxuXHRcdHJldHVybiBib3VuZHNUcmVlcztcblxuXHR9IGVsc2Uge1xuXG5cdFx0aWYgKCBpbmRleCA8IGRyYXdSYW5nZXMubGVuZ3RoICkge1xuXG5cdFx0XHRvcHRpb25zLnJhbmdlID0gZHJhd1Jhbmdlc1sgaW5kZXggXTtcblx0XHRcdGJvdW5kc1RyZWVzWyBpbmRleCBdID0gbmV3IE1lc2hCVkgoIHRoaXMuZ2VvbWV0cnksIG9wdGlvbnMgKTtcblxuXHRcdH1cblxuXHRcdHJldHVybiBib3VuZHNUcmVlc1sgaW5kZXggXSB8fCBudWxsO1xuXG5cdH1cblxufVxuXG4vKipcbiAqIEVxdWl2YWxlbnQgb2YgYGRpc3Bvc2VCb3VuZHNUcmVlYCBmb3IgYEJhdGNoZWRNZXNoYC4gU2V0cyBlbnRyaWVzIGluXG4gKiBgQmF0Y2hlZE1lc2guYm91bmRzVHJlZXNgIHRvIGBudWxsYC4gSWYgYGluZGV4YCBpcyBgLTFgIGFsbCBCVkhzIGFyZVxuICogZGlzcG9zZWQ7IG90aGVyd2lzZSBvbmx5IHRoZSBCVkggYXQgdGhhdCBnZW9tZXRyeSBpbmRleCBpcyBkaXNwb3NlZC5cbiAqXG4gKiBgYGBqc1xuICogVEhSRUUuQmF0Y2hlZE1lc2gucHJvdG90eXBlLmRpc3Bvc2VCb3VuZHNUcmVlID0gZGlzcG9zZUJhdGNoZWRCb3VuZHNUcmVlO1xuICogYGBgXG4gKlxuICogQHNlY3Rpb24gRXh0ZW5zaW9uIFV0aWxpdGllc1xuICogQHBhcmFtIHtudW1iZXJ9IFtpbmRleD0tMV1cbiAqIEByZXR1cm5zIHt2b2lkfVxuICovXG5leHBvcnQgZnVuY3Rpb24gZGlzcG9zZUJhdGNoZWRCb3VuZHNUcmVlKCBpbmRleCA9IC0gMSApIHtcblxuXHRpZiAoIGluZGV4IDwgMCApIHtcblxuXHRcdHRoaXMuYm91bmRzVHJlZXMuZmlsbCggbnVsbCApO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRpZiAoIGluZGV4IDwgdGhpcy5ib3VuZHNUcmVlcy5sZW5ndGggKSB7XG5cblx0XHRcdHRoaXMuYm91bmRzVHJlZXNbIGluZGV4IF0gPSBudWxsO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuIiwgImltcG9ydCB0eXBlIHsgU2FuY3R1bUV2ZW50UGF5bG9hZCB9IGZyb20gJy4vdHlwZXMnO1xuXG5leHBvcnQgZnVuY3Rpb24gc2VuZFNhbmN0dW1FdmVudChwYXlsb2FkOiBTYW5jdHVtRXZlbnRQYXlsb2FkKTogdm9pZCB7XG4gIHRyeSB7XG4gICAgaWYgKHdpbmRvdy5wYXJlbnQgJiYgd2luZG93LnBhcmVudCAhPT0gd2luZG93KSB7XG4gICAgICB3aW5kb3cucGFyZW50LnBvc3RNZXNzYWdlKHBheWxvYWQsICcqJyk7XG4gICAgfSBlbHNlIHtcbiAgICAgIHdpbmRvdy5wb3N0TWVzc2FnZShwYXlsb2FkLCAnKicpO1xuICAgIH1cbiAgfSBjYXRjaCB7XG4gICAgLy8gSWdub3JlIGNyb3NzLW9yaWdpbiBwb3N0TWVzc2FnZSByZXN0cmljdGlvbnNcbiAgfVxufVxuXG5leHBvcnQgZnVuY3Rpb24gaXNFbWJlZGRlZEluUGFyZW50KCk6IGJvb2xlYW4ge1xuICB0cnkge1xuICAgIHJldHVybiB3aW5kb3cucGFyZW50ICE9PSB3aW5kb3c7XG4gIH0gY2F0Y2gge1xuICAgIHJldHVybiB0cnVlO1xuICB9XG59XG4iLCAiZXhwb3J0IHR5cGUgU2Z4TmFtZSA9XG4gIHwgJ2NhbmRsZV9pZ25pdGUnXG4gIHwgJ3JlbGljX3VubG9jaydcbiAgfCAnd3JhaXRoX2JhbmlzaCdcbiAgfCAncHJvcF9jaGltZSdcbiAgfCAncGhhc2Vfc2hpZnQnO1xuXG5leHBvcnQgY2xhc3MgU2FuY3R1bUF1ZGlvIHtcbiAgcHJpdmF0ZSBjdHg6IEF1ZGlvQ29udGV4dCB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIGJ1ZmZlcnMgPSBuZXcgTWFwPFNmeE5hbWUsIEF1ZGlvQnVmZmVyPigpO1xuICBwcml2YXRlIGFtYmllbnRFbDogSFRNTEF1ZGlvRWxlbWVudCB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIHN0YXJ0ZWQgPSBmYWxzZTtcbiAgcHJpdmF0ZSBsb2FkaW5nU3RhcnRlZCA9IGZhbHNlO1xuICBwcml2YXRlIG11dGVkID0gZmFsc2U7XG5cbiAgcHVibGljIHVubG9ja0FuZFN0YXJ0KCk6IHZvaWQge1xuICAgIGlmICh0aGlzLm11dGVkKSByZXR1cm47XG5cbiAgICBpZiAoIXRoaXMuY3R4KSB7XG4gICAgICBjb25zdCBBdWRpb0N0eCA9IHdpbmRvdy5BdWRpb0NvbnRleHQgfHwgKHdpbmRvdyBhcyB1bmtub3duIGFzIHsgd2Via2l0QXVkaW9Db250ZXh0OiB0eXBlb2YgQXVkaW9Db250ZXh0IH0pLndlYmtpdEF1ZGlvQ29udGV4dDtcbiAgICAgIGlmIChBdWRpb0N0eCkge1xuICAgICAgICB0aGlzLmN0eCA9IG5ldyBBdWRpb0N0eCgpO1xuICAgICAgfVxuICAgIH1cblxuICAgIGlmICh0aGlzLmN0eCAmJiB0aGlzLmN0eC5zdGF0ZSA9PT0gJ3N1c3BlbmRlZCcpIHtcbiAgICAgIHZvaWQgdGhpcy5jdHgucmVzdW1lKCkuY2F0Y2goKCkgPT4ge30pO1xuICAgIH1cblxuICAgIGlmICghdGhpcy5sb2FkaW5nU3RhcnRlZCkge1xuICAgICAgdGhpcy5sb2FkaW5nU3RhcnRlZCA9IHRydWU7XG4gICAgICB2b2lkIHRoaXMucHJlbG9hZEFsbCgpO1xuICAgIH1cblxuICAgIGlmICghdGhpcy5zdGFydGVkKSB7XG4gICAgICB0aGlzLnN0YXJ0ZWQgPSB0cnVlO1xuICAgICAgdGhpcy5zdGFydEFtYmllbnQoKTtcbiAgICB9IGVsc2UgaWYgKHRoaXMuYW1iaWVudEVsICYmIHRoaXMuYW1iaWVudEVsLnBhdXNlZCkge1xuICAgICAgdm9pZCB0aGlzLmFtYmllbnRFbC5wbGF5KCkuY2F0Y2goKCkgPT4ge30pO1xuICAgIH1cbiAgfVxuXG4gIHByaXZhdGUgc3RhcnRBbWJpZW50KCk6IHZvaWQge1xuICAgIHRyeSB7XG4gICAgICBjb25zdCBhdWRpbyA9IG5ldyBBdWRpbygnYXNzZXRzL2F1ZGlvL3NhbmN0dW1fYW1iaWVudC5tcDMnKTtcbiAgICAgIGF1ZGlvLmxvb3AgPSB0cnVlO1xuICAgICAgYXVkaW8udm9sdW1lID0gMC4zNDtcbiAgICAgIHRoaXMuYW1iaWVudEVsID0gYXVkaW87XG4gICAgICB2b2lkIGF1ZGlvLnBsYXkoKS5jYXRjaCgoKSA9PiB7fSk7XG4gICAgfSBjYXRjaCB7XG4gICAgICAvLyBBdWRpbyBwbGF5YmFjayBibG9ja2VkIHVudGlsIHVzZXIgZ2VzdHVyZVxuICAgIH1cbiAgfVxuXG4gIHByaXZhdGUgYXN5bmMgcHJlbG9hZEFsbCgpOiBQcm9taXNlPHZvaWQ+IHtcbiAgICBjb25zdCBuYW1lczogU2Z4TmFtZVtdID0gW1xuICAgICAgJ2NhbmRsZV9pZ25pdGUnLFxuICAgICAgJ3JlbGljX3VubG9jaycsXG4gICAgICAnd3JhaXRoX2JhbmlzaCcsXG4gICAgICAncHJvcF9jaGltZScsXG4gICAgICAncGhhc2Vfc2hpZnQnLFxuICAgIF07XG4gICAgYXdhaXQgUHJvbWlzZS5hbGwoXG4gICAgICBuYW1lcy5tYXAoYXN5bmMgKG5hbWUpID0+IHtcbiAgICAgICAgaWYgKCF0aGlzLmN0eCkgcmV0dXJuO1xuICAgICAgICB0cnkge1xuICAgICAgICAgIGNvbnN0IHJlcyA9IGF3YWl0IGZldGNoKGBhc3NldHMvYXVkaW8vJHtuYW1lfS53YXZgKTtcbiAgICAgICAgICBpZiAoIXJlcy5vaykgcmV0dXJuO1xuICAgICAgICAgIGNvbnN0IGFyciA9IGF3YWl0IHJlcy5hcnJheUJ1ZmZlcigpO1xuICAgICAgICAgIGNvbnN0IGJ1ZiA9IGF3YWl0IHRoaXMuY3R4LmRlY29kZUF1ZGlvRGF0YShhcnIpO1xuICAgICAgICAgIHRoaXMuYnVmZmVycy5zZXQobmFtZSwgYnVmKTtcbiAgICAgICAgfSBjYXRjaCB7XG4gICAgICAgICAgLy8gU2FmZSBmYWxsYmFjayB0byBzeW50aCBpZiBmZXRjaCBmYWlsc1xuICAgICAgICB9XG4gICAgICB9KVxuICAgICk7XG4gIH1cblxuICBwdWJsaWMgcGxheShuYW1lOiBTZnhOYW1lLCB2b2x1bWUgPSAwLjU1KTogdm9pZCB7XG4gICAgaWYgKHRoaXMubXV0ZWQgfHwgIXRoaXMuY3R4KSByZXR1cm47XG4gICAgaWYgKHRoaXMuY3R4LnN0YXRlID09PSAnc3VzcGVuZGVkJykge1xuICAgICAgdm9pZCB0aGlzLmN0eC5yZXN1bWUoKS5jYXRjaCgoKSA9PiB7fSk7XG4gICAgfVxuXG4gICAgY29uc3QgYnVmID0gdGhpcy5idWZmZXJzLmdldChuYW1lKTtcbiAgICBpZiAoYnVmKSB7XG4gICAgICBjb25zdCBzcmMgPSB0aGlzLmN0eC5jcmVhdGVCdWZmZXJTb3VyY2UoKTtcbiAgICAgIHNyYy5idWZmZXIgPSBidWY7XG4gICAgICBjb25zdCBnYWluID0gdGhpcy5jdHguY3JlYXRlR2FpbigpO1xuICAgICAgZ2Fpbi5nYWluLnZhbHVlID0gdm9sdW1lO1xuICAgICAgc3JjLmNvbm5lY3QoZ2Fpbik7XG4gICAgICBnYWluLmNvbm5lY3QodGhpcy5jdHguZGVzdGluYXRpb24pO1xuICAgICAgc3JjLnN0YXJ0KCk7XG4gICAgICByZXR1cm47XG4gICAgfVxuXG4gICAgLy8gSW1tZWRpYXRlIHByb2NlZHVyYWwgZmFsbGJhY2sgYmVmb3JlIFdBViBkZWNvZGUgY29tcGxldGVzXG4gICAgdGhpcy5wbGF5RmFsbGJhY2tTeW50aChuYW1lLCB2b2x1bWUpO1xuICB9XG5cbiAgcHJpdmF0ZSBwbGF5RmFsbGJhY2tTeW50aChuYW1lOiBTZnhOYW1lLCB2b2x1bWU6IG51bWJlcik6IHZvaWQge1xuICAgIGlmICghdGhpcy5jdHgpIHJldHVybjtcbiAgICBjb25zdCBub3cgPSB0aGlzLmN0eC5jdXJyZW50VGltZTtcbiAgICBjb25zdCBvc2MgPSB0aGlzLmN0eC5jcmVhdGVPc2NpbGxhdG9yKCk7XG4gICAgY29uc3QgZ2FpbiA9IHRoaXMuY3R4LmNyZWF0ZUdhaW4oKTtcblxuICAgIGNvbnN0IGZyZXFNYXA6IFJlY29yZDxTZnhOYW1lLCBudW1iZXI+ID0ge1xuICAgICAgY2FuZGxlX2lnbml0ZTogNTg3LjMzLFxuICAgICAgcmVsaWNfdW5sb2NrOiA4ODAuMCxcbiAgICAgIHdyYWl0aF9iYW5pc2g6IDExNzQuNjYsXG4gICAgICBwcm9wX2NoaW1lOiA3ODMuOTksXG4gICAgICBwaGFzZV9zaGlmdDogNDQwLjAsXG4gICAgfTtcblxuICAgIG9zYy50eXBlID0gbmFtZSA9PT0gJ3dyYWl0aF9iYW5pc2gnID8gJ3RyaWFuZ2xlJyA6ICdzaW5lJztcbiAgICBvc2MuZnJlcXVlbmN5LnNldFZhbHVlQXRUaW1lKGZyZXFNYXBbbmFtZV0sIG5vdyk7XG4gICAgZ2Fpbi5nYWluLnNldFZhbHVlQXRUaW1lKDAuMDAxLCBub3cpO1xuICAgIGdhaW4uZ2Fpbi5leHBvbmVudGlhbFJhbXBUb1ZhbHVlQXRUaW1lKHZvbHVtZSAqIDAuMjUsIG5vdyArIDAuMDIpO1xuICAgIGdhaW4uZ2Fpbi5leHBvbmVudGlhbFJhbXBUb1ZhbHVlQXRUaW1lKDAuMDAwMSwgbm93ICsgMC40NSk7XG5cbiAgICBvc2MuY29ubmVjdChnYWluKTtcbiAgICBnYWluLmNvbm5lY3QodGhpcy5jdHguZGVzdGluYXRpb24pO1xuICAgIG9zYy5zdGFydChub3cpO1xuICAgIG9zYy5zdG9wKG5vdyArIDAuNDgpO1xuICB9XG5cbiAgcHVibGljIGRpc3Bvc2UoKTogdm9pZCB7XG4gICAgaWYgKHRoaXMuYW1iaWVudEVsKSB7XG4gICAgICB0aGlzLmFtYmllbnRFbC5wYXVzZSgpO1xuICAgICAgdGhpcy5hbWJpZW50RWwgPSBudWxsO1xuICAgIH1cbiAgICBpZiAodGhpcy5jdHgpIHtcbiAgICAgIHZvaWQgdGhpcy5jdHguY2xvc2UoKS5jYXRjaCgoKSA9PiB7fSk7XG4gICAgICB0aGlzLmN0eCA9IG51bGw7XG4gICAgfVxuICB9XG59XG4iLCAiaW1wb3J0ICogYXMgVEhSRUUgZnJvbSAndGhyZWUnO1xuXG5leHBvcnQgZnVuY3Rpb24gY3JlYXRlUmFpbldpbmRvd01hdGVyaWFsKCk6IFRIUkVFLlNoYWRlck1hdGVyaWFsIHtcbiAgcmV0dXJuIG5ldyBUSFJFRS5TaGFkZXJNYXRlcmlhbCh7XG4gICAgdW5pZm9ybXM6IHtcbiAgICAgIHVUaW1lOiB7IHZhbHVlOiAwIH0sXG4gICAgICB1TW9vbkJvb3N0OiB7IHZhbHVlOiAxLjAgfSxcbiAgICAgIHVFbWVyYWxkVGludDogeyB2YWx1ZTogMC4wIH0sXG4gICAgfSxcbiAgICB2ZXJ0ZXhTaGFkZXI6IC8qIGdsc2wgKi8gYFxuICAgICAgdmFyeWluZyB2ZWMyIHZVdjtcbiAgICAgIHZvaWQgbWFpbigpIHtcbiAgICAgICAgdlV2ID0gdXY7XG4gICAgICAgIGdsX1Bvc2l0aW9uID0gcHJvamVjdGlvbk1hdHJpeCAqIG1vZGVsVmlld01hdHJpeCAqIHZlYzQocG9zaXRpb24sIDEuMCk7XG4gICAgICB9XG4gICAgYCxcbiAgICBmcmFnbWVudFNoYWRlcjogLyogZ2xzbCAqLyBgXG4gICAgICB1bmlmb3JtIGZsb2F0IHVUaW1lO1xuICAgICAgdW5pZm9ybSBmbG9hdCB1TW9vbkJvb3N0O1xuICAgICAgdW5pZm9ybSBmbG9hdCB1RW1lcmFsZFRpbnQ7XG4gICAgICB2YXJ5aW5nIHZlYzIgdlV2O1xuXG4gICAgICBmbG9hdCBoYXNoKHZlYzIgcCkge1xuICAgICAgICByZXR1cm4gZnJhY3Qoc2luKGRvdChwLCB2ZWMyKDEyNy4xLCAzMTEuNykpKSAqIDQzNzU4LjU0NTMxMjMpO1xuICAgICAgfVxuXG4gICAgICBmbG9hdCBub2lzZSh2ZWMyIHApIHtcbiAgICAgICAgdmVjMiBpID0gZmxvb3IocCk7XG4gICAgICAgIHZlYzIgZiA9IGZyYWN0KHApO1xuICAgICAgICBmID0gZiAqIGYgKiAoMy4wIC0gMi4wICogZik7XG4gICAgICAgIGZsb2F0IGEgPSBoYXNoKGkpO1xuICAgICAgICBmbG9hdCBiID0gaGFzaChpICsgdmVjMigxLjAsIDAuMCkpO1xuICAgICAgICBmbG9hdCBjID0gaGFzaChpICsgdmVjMigwLjAsIDEuMCkpO1xuICAgICAgICBmbG9hdCBkID0gaGFzaChpICsgdmVjMigxLjAsIDEuMCkpO1xuICAgICAgICByZXR1cm4gbWl4KG1peChhLCBiLCBmLngpLCBtaXgoYywgZCwgZi54KSwgZi55KTtcbiAgICAgIH1cblxuICAgICAgZmxvYXQgcmFpbkxheWVyKHZlYzIgdXYsIGZsb2F0IHNjYWxlLCBmbG9hdCBzcGVlZCwgZmxvYXQgdGltZSkge1xuICAgICAgICB2ZWMyIHN0ID0gdXYgKiB2ZWMyKHNjYWxlICogMi4yLCBzY2FsZSAqIDAuNDUpO1xuICAgICAgICBmbG9hdCBjb2xJZCA9IGZsb29yKHN0LngpO1xuICAgICAgICBmbG9hdCBjb2xSYW5kID0gaGFzaCh2ZWMyKGNvbElkLCBzY2FsZSkpO1xuICAgICAgICBzdC55ICs9IHRpbWUgKiBzcGVlZCAqICgwLjc1ICsgMC41ICogY29sUmFuZCkgKyBjb2xSYW5kICogMTcuMDtcbiAgICAgICAgdmVjMiBjZWxsID0gZnJhY3Qoc3QpO1xuICAgICAgICBmbG9hdCBjZWxsSWQgPSBmbG9vcihzdC55KTtcbiAgICAgICAgZmxvYXQgc2VlZCA9IGhhc2godmVjMihjb2xJZCwgY2VsbElkKSk7XG5cbiAgICAgICAgZmxvYXQgeE9mZiA9IDAuNSArIDAuMjIgKiBzaW4oc3QueSAqIDIuNSArIHNlZWQgKiA2LjI4KTtcbiAgICAgICAgZmxvYXQgZHggPSBhYnMoY2VsbC54IC0geE9mZik7XG4gICAgICAgIGZsb2F0IGRyb3AgPSBzbW9vdGhzdGVwKDAuMTEsIDAuMDE1LCBkeCkgKiBzbW9vdGhzdGVwKDAuMCwgMC4yNSwgY2VsbC55KSAqIHNtb290aHN0ZXAoMS4wLCAwLjE1LCBjZWxsLnkpO1xuICAgICAgICBmbG9hdCBoZWFkID0gc21vb3Roc3RlcCgwLjE2LCAwLjAyLCBsZW5ndGgodmVjMigoY2VsbC54IC0geE9mZikgKiAxLjEsIChjZWxsLnkgLSAwLjE2KSAqIDIuMikpKTtcbiAgICAgICAgcmV0dXJuIChkcm9wICogMC42NSArIGhlYWQgKiAxLjE1KSAqIHN0ZXAoMC4yOCwgc2VlZCk7XG4gICAgICB9XG5cbiAgICAgIHZvaWQgbWFpbigpIHtcbiAgICAgICAgdmVjMiB1diA9IHZVdjtcblxuICAgICAgICAvLyBNaWRuaWdodCBzdG9ybSBza3kgZ3JhZGllbnQgd2l0aCBzdWJ0bGUgc2lsdmVyLWJsdWUgZGVwdGhcbiAgICAgICAgdmVjMyBza3lCb3QgPSB2ZWMzKDAuMDM1LCAwLjA3LCAwLjE4KTtcbiAgICAgICAgdmVjMyBza3lUb3AgPSB2ZWMzKDAuMDgsIDAuMTYsIDAuMzgpO1xuICAgICAgICB2ZWMzIGNvbCA9IG1peChza3lCb3QsIHNreVRvcCwgc21vb3Roc3RlcCgwLjAsIDEuMCwgdXYueSkpO1xuXG4gICAgICAgIC8vIEdsb3dpbmcgZnVsbCBtb29uIGluIHVwcGVyIHBhbmVcbiAgICAgICAgdmVjMiBtb29uUG9zID0gdmVjMigwLjU2LCAwLjY4KTtcbiAgICAgICAgZmxvYXQgZGlzdE1vb24gPSBsZW5ndGgoKHV2IC0gbW9vblBvcykgKiB2ZWMyKDAuNzUsIDEuMCkpO1xuICAgICAgICBmbG9hdCBtb29uRGlzYyA9IHNtb290aHN0ZXAoMC4xMjUsIDAuMTA1LCBkaXN0TW9vbik7XG4gICAgICAgIGZsb2F0IG1vb25IYWxvID0gZXhwKC1kaXN0TW9vbiAqIDQuMikgKiAwLjk1ICsgZXhwKC1kaXN0TW9vbiAqIDEuNjUpICogMC4zMjtcblxuICAgICAgICAvLyBEcmlmdGluZyBuaWdodCBjbG91ZHNcbiAgICAgICAgZmxvYXQgY2xvdWQgPSBub2lzZSh1diAqIHZlYzIoMy41LCA1LjApICsgdmVjMih1VGltZSAqIDAuMDM1LCAwLjApKTtcbiAgICAgICAgZmxvYXQgY2xvdWQyID0gbm9pc2UodXYgKiB2ZWMyKDcuMCwgOS4wKSAtIHZlYzIodVRpbWUgKiAwLjA1NSwgMC4wKSk7XG4gICAgICAgIGZsb2F0IGNsb3VkcyA9IG1peChjbG91ZCwgY2xvdWQyLCAwLjQpICogMC41NTtcblxuICAgICAgICB2ZWMzIG1vb25Db2xvciA9IG1peCh2ZWMzKDAuNDIsIDAuNjgsIDEuMCksIHZlYzMoMC4zMiwgMC45MCwgMC43MiksIHVFbWVyYWxkVGludCAqIDAuNDUpO1xuICAgICAgICBjb2wgKz0gbW9vbkNvbG9yICogbW9vbkhhbG8gKiAoMC44OCAtIGNsb3VkcyAqIDAuMzYpICogdU1vb25Cb29zdDtcbiAgICAgICAgY29sID0gbWl4KGNvbCwgdmVjMygwLjc2LCAwLjg4LCAxLjApICogdU1vb25Cb29zdCwgbW9vbkRpc2MgKiAoMS4wIC0gY2xvdWRzICogMC4zMCkpO1xuXG4gICAgICAgIC8vIEZhaW50IGxlYWRlZCBkaWFtb25kIGxhdHRpY2VcbiAgICAgICAgdmVjMiBkaWFnMSA9IGFicyhmcmFjdCgodXYgKiB2ZWMyKDguMCwgMTQuMCkpICsgdmVjMih1di55ICogNi4wLCAwLjApKSAtIDAuNSk7XG4gICAgICAgIHZlYzIgZGlhZzIgPSBhYnMoZnJhY3QoKHV2ICogdmVjMig4LjAsIDE0LjApKSAtIHZlYzIodXYueSAqIDYuMCwgMC4wKSkgLSAwLjUpO1xuICAgICAgICBmbG9hdCBsZWFkID0gc21vb3Roc3RlcCgwLjA0NSwgMC4wMTIsIG1pbihkaWFnMS54LCBkaWFnMi54KSk7XG4gICAgICAgIGNvbCA9IG1peChjb2wsIHZlYzMoMC4wMTUsIDAuMDIsIDAuMDQpLCBsZWFkICogMC42NSk7XG5cbiAgICAgICAgLy8gTXVsdGktbGF5ZXJlZCBhbmltYXRlZCByYWluIHN0cmVha3Mgc2xpZGluZyBkb3duIGdsYXNzXG4gICAgICAgIGZsb2F0IHIxID0gcmFpbkxheWVyKHV2LCAxNC4wLCAxLjM1LCB1VGltZSk7XG4gICAgICAgIGZsb2F0IHIyID0gcmFpbkxheWVyKHV2ICsgdmVjMigwLjM3LCAwLjExKSwgMjIuMCwgMS44NSwgdVRpbWUpO1xuICAgICAgICBmbG9hdCBzdHJlYWtzID0gY2xhbXAocjEgKyByMiAqIDAuNzUsIDAuMCwgMS40KTtcbiAgICAgICAgY29sICs9IG1vb25Db2xvciAqIHN0cmVha3MgKiAoMC40NCArIDAuMzggKiBtb29uSGFsbykgKiB1TW9vbkJvb3N0O1xuXG4gICAgICAgIC8vIFdldCBlZGdlIHZpZ25ldHRlXG4gICAgICAgIGZsb2F0IGVkZ2UgPSBzbW9vdGhzdGVwKDAuMCwgMC4xMiwgdXYueCkgKiBzbW9vdGhzdGVwKDEuMCwgMC44OCwgdXYueCkgKiBzbW9vdGhzdGVwKDAuMCwgMC4wOCwgdXYueSk7XG4gICAgICAgIGNvbCAqPSBtaXgoMC40NSwgMS4wLCBlZGdlKTtcblxuICAgICAgICBnbF9GcmFnQ29sb3IgPSB2ZWM0KGNvbCwgMC45NSk7XG4gICAgICB9XG4gICAgYCxcbiAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICBkZXB0aFdyaXRlOiB0cnVlLFxuICB9KTtcbn1cblxuZXhwb3J0IGZ1bmN0aW9uIGNyZWF0ZUNhbmRsZUZsYW1lTWF0ZXJpYWwoaXNDb3JlID0gZmFsc2UpOiBUSFJFRS5TaGFkZXJNYXRlcmlhbCB7XG4gIHJldHVybiBuZXcgVEhSRUUuU2hhZGVyTWF0ZXJpYWwoe1xuICAgIHVuaWZvcm1zOiB7XG4gICAgICB1VGltZTogeyB2YWx1ZTogMCB9LFxuICAgICAgdVNlZWQ6IHsgdmFsdWU6IDAgfSxcbiAgICAgIHVMaXQ6IHsgdmFsdWU6IDAgfSxcbiAgICAgIHVGbGFyZTogeyB2YWx1ZTogMCB9LFxuICAgICAgdUlzQ29yZTogeyB2YWx1ZTogaXNDb3JlID8gMS4wIDogMC4wIH0sXG4gICAgfSxcbiAgICB2ZXJ0ZXhTaGFkZXI6IC8qIGdsc2wgKi8gYFxuICAgICAgdW5pZm9ybSBmbG9hdCB1VGltZTtcbiAgICAgIHVuaWZvcm0gZmxvYXQgdVNlZWQ7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVMaXQ7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVGbGFyZTtcbiAgICAgIHVuaWZvcm0gZmxvYXQgdUlzQ29yZTtcbiAgICAgIHZhcnlpbmcgdmVjMiB2VXY7XG4gICAgICB2YXJ5aW5nIHZlYzMgdk5vcm1hbDtcbiAgICAgIHZhcnlpbmcgdmVjMyB2Vmlld0RpcjtcbiAgICAgIHZvaWQgbWFpbigpIHtcbiAgICAgICAgdlV2ID0gdXY7XG4gICAgICAgIHZlYzMgcG9zID0gcG9zaXRpb247XG4gICAgICAgIGZsb2F0IGggPSBzbW9vdGhzdGVwKDAuMCwgMS4wLCB1di55KTtcbiAgICAgICAgZmxvYXQgc3dheUFtcCA9IG1peCgwLjAxNiwgMC4wMDksIHVJc0NvcmUpO1xuICAgICAgICBmbG9hdCBzd2F5ID0gc2luKHVUaW1lICogNy44ICsgdVNlZWQgKiA2LjI4ICsgcG9zLnkgKiAxNC4wKSAqIHN3YXlBbXAgKiBoO1xuICAgICAgICBmbG9hdCBzd2F5WiA9IGNvcyh1VGltZSAqIDYuNCArIHVTZWVkICogNC4xICsgcG9zLnkgKiAxMS4wKSAqIChzd2F5QW1wICogMC43NSkgKiBoO1xuICAgICAgICBwb3MueCArPSBzd2F5O1xuICAgICAgICBwb3MueiArPSBzd2F5WjtcbiAgICAgICAgZmxvYXQgcHVsc2UgPSAxLjAgKyAwLjA5ICogc2luKHVUaW1lICogMTEuNSArIHVTZWVkICogMy4xKSArIHVGbGFyZSAqIDAuNDg7XG4gICAgICAgIHBvcyAqPSB1TGl0ICogcHVsc2U7XG5cbiAgICAgICAgdmVjNCBtdlBvcyA9IG1vZGVsVmlld01hdHJpeCAqIHZlYzQocG9zLCAxLjApO1xuICAgICAgICB2Tm9ybWFsID0gbm9ybWFsaXplKG5vcm1hbE1hdHJpeCAqIG5vcm1hbCk7XG4gICAgICAgIHZWaWV3RGlyID0gbm9ybWFsaXplKC1tdlBvcy54eXopO1xuICAgICAgICBnbF9Qb3NpdGlvbiA9IHByb2plY3Rpb25NYXRyaXggKiBtdlBvcztcbiAgICAgIH1cbiAgICBgLFxuICAgIGZyYWdtZW50U2hhZGVyOiAvKiBnbHNsICovIGBcbiAgICAgIHVuaWZvcm0gZmxvYXQgdVRpbWU7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVTZWVkO1xuICAgICAgdW5pZm9ybSBmbG9hdCB1TGl0O1xuICAgICAgdW5pZm9ybSBmbG9hdCB1RmxhcmU7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVJc0NvcmU7XG4gICAgICB2YXJ5aW5nIHZlYzIgdlV2O1xuICAgICAgdmFyeWluZyB2ZWMzIHZOb3JtYWw7XG4gICAgICB2YXJ5aW5nIHZlYzMgdlZpZXdEaXI7XG4gICAgICB2b2lkIG1haW4oKSB7XG4gICAgICAgIGlmICh1TGl0IDw9IDAuMDEpIGRpc2NhcmQ7XG4gICAgICAgIGZsb2F0IHkgPSBjbGFtcCh2VXYueSwgMC4wLCAxLjApO1xuICAgICAgICBmbG9hdCBmYWNpbmcgPSBhYnMoZG90KG5vcm1hbGl6ZSh2Tm9ybWFsKSwgbm9ybWFsaXplKHZWaWV3RGlyKSkpO1xuXG4gICAgICAgIHZlYzMgY29sO1xuICAgICAgICBmbG9hdCBhbHBoYTtcbiAgICAgICAgZmxvYXQgZmxpY2tlciA9IDAuOTIgKyAwLjE0ICogc2luKHVUaW1lICogMTMuNSArIHVTZWVkICogNS4wKSArIDAuMDYgKiBjb3ModVRpbWUgKiAyMy4wICsgdVNlZWQpO1xuXG4gICAgICAgIGlmICh1SXNDb3JlID4gMC41KSB7XG4gICAgICAgICAgdmVjMyBob3QgPSB2ZWMzKDEuMCwgMC45NCwgMC43Nik7XG4gICAgICAgICAgdmVjMyBnb2xkID0gdmVjMygxLjAsIDAuNjgsIDAuMTgpO1xuICAgICAgICAgIGNvbCA9IG1peChob3QsIGdvbGQsIHNtb290aHN0ZXAoMC4xNSwgMC44NSwgeSkpICogKDEuMjggKyB1RmxhcmUgKiAwLjc1KSAqIGZsaWNrZXI7XG4gICAgICAgICAgYWxwaGEgPSBzbW9vdGhzdGVwKDAuMCwgMC4xNiwgeSkgKiBzbW9vdGhzdGVwKDEuMCwgMC4yMiwgeSkgKiBwb3coZmFjaW5nLCAwLjc1KSAqIHVMaXQ7XG4gICAgICAgIH0gZWxzZSB7XG4gICAgICAgICAgdmVjMyBiYXNlQ29sID0gdmVjMygwLjQ1LCAwLjU4LCAxLjApO1xuICAgICAgICAgIHZlYzMgbWlkQ29sID0gdmVjMygxLjAsIDAuNTIsIDAuMTIpO1xuICAgICAgICAgIHZlYzMgdGlwQ29sID0gdmVjMygwLjc2LCAwLjM0LCAxLjApO1xuICAgICAgICAgIGNvbCA9IG1peChiYXNlQ29sLCBtaWRDb2wsIHNtb290aHN0ZXAoMC4wMiwgMC4yOCwgeSkpO1xuICAgICAgICAgIGNvbCA9IG1peChjb2wsIHRpcENvbCwgc21vb3Roc3RlcCgwLjU1LCAwLjk2LCB5KSk7XG4gICAgICAgICAgY29sICo9ICgxLjA1ICsgdUZsYXJlICogMC43KSAqIGZsaWNrZXI7XG4gICAgICAgICAgYWxwaGEgPSBzbW9vdGhzdGVwKDAuMCwgMC4xNCwgeSkgKiBzbW9vdGhzdGVwKDEuMCwgMC4yNCwgeSkgKiAoMC4zNSArIDAuNjUgKiBmYWNpbmcpICogMC43NiAqIHVMaXQ7XG4gICAgICAgIH1cblxuICAgICAgICBnbF9GcmFnQ29sb3IgPSB2ZWM0KGNvbCwgYWxwaGEpO1xuICAgICAgfVxuICAgIGAsXG4gICAgdHJhbnNwYXJlbnQ6IHRydWUsXG4gICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gICAgc2lkZTogVEhSRUUuRG91YmxlU2lkZSxcbiAgfSk7XG59XG5cbmV4cG9ydCBmdW5jdGlvbiBjcmVhdGVGaXJlRmxhbWVNYXRlcmlhbCgpOiBUSFJFRS5TaGFkZXJNYXRlcmlhbCB7XG4gIHJldHVybiBuZXcgVEhSRUUuU2hhZGVyTWF0ZXJpYWwoe1xuICAgIHVuaWZvcm1zOiB7XG4gICAgICB1VGltZTogeyB2YWx1ZTogMCB9LFxuICAgIH0sXG4gICAgdmVydGV4U2hhZGVyOiAvKiBnbHNsICovIGBcbiAgICAgIHVuaWZvcm0gZmxvYXQgdVRpbWU7XG4gICAgICB2YXJ5aW5nIHZlYzIgdlV2O1xuICAgICAgdm9pZCBtYWluKCkge1xuICAgICAgICB2VXYgPSB1djtcbiAgICAgICAgdmVjMyBwb3MgPSBwb3NpdGlvbjtcbiAgICAgICAgZmxvYXQgaCA9IGNsYW1wKHV2LnksIDAuMCwgMS4wKTtcbiAgICAgICAgcG9zLnggKz0gc2luKHVUaW1lICogOC4wICsgcG9zLnkgKiA2LjAgKyBwb3MueiAqIDUuMCkgKiAwLjA0NSAqIGg7XG4gICAgICAgIHBvcy56ICs9IGNvcyh1VGltZSAqIDYuNSArIHBvcy54ICogNy4wKSAqIDAuMDMgKiBoO1xuICAgICAgICBnbF9Qb3NpdGlvbiA9IHByb2plY3Rpb25NYXRyaXggKiBtb2RlbFZpZXdNYXRyaXggKiB2ZWM0KHBvcywgMS4wKTtcbiAgICAgIH1cbiAgICBgLFxuICAgIGZyYWdtZW50U2hhZGVyOiAvKiBnbHNsICovIGBcbiAgICAgIHVuaWZvcm0gZmxvYXQgdVRpbWU7XG4gICAgICB2YXJ5aW5nIHZlYzIgdlV2O1xuXG4gICAgICBmbG9hdCBoYXNoKHZlYzIgcCkge1xuICAgICAgICByZXR1cm4gZnJhY3Qoc2luKGRvdChwLCB2ZWMyKDQxLjMsIDI4OS4xKSkpICogNDM3NTguNTQ1Myk7XG4gICAgICB9XG5cbiAgICAgIGZsb2F0IG5vaXNlKHZlYzIgcCkge1xuICAgICAgICB2ZWMyIGkgPSBmbG9vcihwKTtcbiAgICAgICAgdmVjMiBmID0gZnJhY3QocCk7XG4gICAgICAgIGYgPSBmICogZiAqICgzLjAgLSAyLjAgKiBmKTtcbiAgICAgICAgcmV0dXJuIG1peChcbiAgICAgICAgICBtaXgoaGFzaChpKSwgaGFzaChpICsgdmVjMigxLjAsIDAuMCkpLCBmLngpLFxuICAgICAgICAgIG1peChoYXNoKGkgKyB2ZWMyKDAuMCwgMS4wKSksIGhhc2goaSArIHZlYzIoMS4wLCAxLjApKSwgZi54KSxcbiAgICAgICAgICBmLnlcbiAgICAgICAgKTtcbiAgICAgIH1cblxuICAgICAgdm9pZCBtYWluKCkge1xuICAgICAgICB2ZWMyIHV2ID0gdlV2O1xuICAgICAgICBmbG9hdCBuMSA9IG5vaXNlKHZlYzIodXYueCAqIDUuNSwgdXYueSAqIDQuNSAtIHVUaW1lICogMy44KSk7XG4gICAgICAgIGZsb2F0IG4yID0gbm9pc2UodmVjMih1di54ICogMTEuMCArIDMuMSwgdXYueSAqIDguMCAtIHVUaW1lICogNS40KSk7XG4gICAgICAgIGZsb2F0IHNoYXBlID0gKDEuMCAtIGFicyh1di54IC0gMC41KSAqIDIuMCk7XG4gICAgICAgIGZsb2F0IGZsYW1lID0gc21vb3Roc3RlcCgwLjE4LCAwLjcyLCBzaGFwZSAqICgxLjAgLSB1di55ICogMC44MikgKyAobjEgKiAwLjQyICsgbjIgKiAwLjI1KSAtIDAuMjIpO1xuICAgICAgICBpZiAoZmxhbWUgPCAwLjAyKSBkaXNjYXJkO1xuXG4gICAgICAgIHZlYzMgY29yZSA9IHZlYzMoMS4wLCAwLjg2LCAwLjQ2KTtcbiAgICAgICAgdmVjMyBtaWQgPSB2ZWMzKDEuMCwgMC40MiwgMC4wNik7XG4gICAgICAgIHZlYzMgb3V0ZXIgPSB2ZWMzKDAuODAsIDAuMTIsIDAuMDIpO1xuICAgICAgICB2ZWMzIGNvbCA9IG1peChvdXRlciwgbWlkLCBzbW9vdGhzdGVwKDAuMTUsIDAuNiwgZmxhbWUpKTtcbiAgICAgICAgY29sID0gbWl4KGNvbCwgY29yZSwgc21vb3Roc3RlcCgwLjYsIDAuOTUsIGZsYW1lKSAqICgxLjAgLSB1di55ICogMC43KSk7XG5cbiAgICAgICAgZ2xfRnJhZ0NvbG9yID0gdmVjNChjb2wgKiAxLjI4LCBmbGFtZSAqIDAuODgpO1xuICAgICAgfVxuICAgIGAsXG4gICAgdHJhbnNwYXJlbnQ6IHRydWUsXG4gICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gICAgc2lkZTogVEhSRUUuRG91YmxlU2lkZSxcbiAgfSk7XG59XG5cbmV4cG9ydCBmdW5jdGlvbiBjcmVhdGVNb29uU2hhZnRNYXRlcmlhbChpc0NvbmUgPSBmYWxzZSk6IFRIUkVFLlNoYWRlck1hdGVyaWFsIHtcbiAgcmV0dXJuIG5ldyBUSFJFRS5TaGFkZXJNYXRlcmlhbCh7XG4gICAgdW5pZm9ybXM6IHtcbiAgICAgIHVUaW1lOiB7IHZhbHVlOiAwIH0sXG4gICAgICB1Q29sb3I6IHsgdmFsdWU6IG5ldyBUSFJFRS5Db2xvcigweDg4YmNmZikgfSxcbiAgICAgIHVPcGFjaXR5OiB7IHZhbHVlOiAwLjE0IH0sXG4gICAgICB1SXNDb25lOiB7IHZhbHVlOiBpc0NvbmUgPyAxLjAgOiAwLjAgfSxcbiAgICB9LFxuICAgIHZlcnRleFNoYWRlcjogLyogZ2xzbCAqLyBgXG4gICAgICB2YXJ5aW5nIHZlYzIgdlV2O1xuICAgICAgdmFyeWluZyB2ZWMzIHZOb3JtYWw7XG4gICAgICB2YXJ5aW5nIHZlYzMgdlZpZXdEaXI7XG4gICAgICB2b2lkIG1haW4oKSB7XG4gICAgICAgIHZVdiA9IHV2O1xuICAgICAgICB2ZWM0IG12UG9zID0gbW9kZWxWaWV3TWF0cml4ICogdmVjNChwb3NpdGlvbiwgMS4wKTtcbiAgICAgICAgdk5vcm1hbCA9IG5vcm1hbGl6ZShub3JtYWxNYXRyaXggKiBub3JtYWwpO1xuICAgICAgICB2Vmlld0RpciA9IG5vcm1hbGl6ZSgtbXZQb3MueHl6KTtcbiAgICAgICAgZ2xfUG9zaXRpb24gPSBwcm9qZWN0aW9uTWF0cml4ICogbXZQb3M7XG4gICAgICB9XG4gICAgYCxcbiAgICBmcmFnbWVudFNoYWRlcjogLyogZ2xzbCAqLyBgXG4gICAgICB1bmlmb3JtIGZsb2F0IHVUaW1lO1xuICAgICAgdW5pZm9ybSB2ZWMzIHVDb2xvcjtcbiAgICAgIHVuaWZvcm0gZmxvYXQgdU9wYWNpdHk7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVJc0NvbmU7XG4gICAgICB2YXJ5aW5nIHZlYzIgdlV2O1xuICAgICAgdmFyeWluZyB2ZWMzIHZOb3JtYWw7XG4gICAgICB2YXJ5aW5nIHZlYzMgdlZpZXdEaXI7XG5cbiAgICAgIHZvaWQgbWFpbigpIHtcbiAgICAgICAgZmxvYXQgZmFjaW5nID0gYWJzKGRvdChub3JtYWxpemUodk5vcm1hbCksIG5vcm1hbGl6ZSh2Vmlld0RpcikpKTtcbiAgICAgICAgZmxvYXQgcmFkaWFsRmFkZSA9IG1peChcbiAgICAgICAgICBzbW9vdGhzdGVwKDAuMCwgMC4zNiwgdlV2LngpICogc21vb3Roc3RlcCgxLjAsIDAuNjQsIHZVdi54KSxcbiAgICAgICAgICBwb3coZmFjaW5nLCAxLjQ1KSxcbiAgICAgICAgICB1SXNDb25lXG4gICAgICAgICk7XG4gICAgICAgIGZsb2F0IHZlcnRGYWRlID0gc21vb3Roc3RlcCgwLjAsIDAuMjgsIHZVdi55KSAqIHNtb290aHN0ZXAoMS4wLCAwLjc4LCB2VXYueSk7XG4gICAgICAgIGZsb2F0IHN0cmVhayA9IDAuODAgKyAwLjIwICogc2luKHZVdi54ICogMjIuMCArIHVUaW1lICogMC40NSkgKiBjb3ModlV2LnkgKiA1LjAgLSB1VGltZSAqIDAuMyk7XG4gICAgICAgIGZsb2F0IGEgPSByYWRpYWxGYWRlICogdmVydEZhZGUgKiBzdHJlYWsgKiB1T3BhY2l0eTtcbiAgICAgICAgdmVjMyBzaWx2ZXJCbHVlID0gbWl4KHVDb2xvciwgdmVjMygwLjg4LCAwLjk0LCAxLjApLCAwLjMwKTtcbiAgICAgICAgZ2xfRnJhZ0NvbG9yID0gdmVjNChzaWx2ZXJCbHVlLCBhKTtcbiAgICAgIH1cbiAgICBgLFxuICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgIGRlcHRoV3JpdGU6IGZhbHNlLFxuICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgIHNpZGU6IFRIUkVFLkRvdWJsZVNpZGUsXG4gIH0pO1xufVxuXG5leHBvcnQgZnVuY3Rpb24gY3JlYXRlV3JhaXRoTWF0ZXJpYWwoaXNDb3JlID0gZmFsc2UpOiBUSFJFRS5TaGFkZXJNYXRlcmlhbCB7XG4gIHJldHVybiBuZXcgVEhSRUUuU2hhZGVyTWF0ZXJpYWwoe1xuICAgIHVuaWZvcm1zOiB7XG4gICAgICB1VGltZTogeyB2YWx1ZTogMCB9LFxuICAgICAgdUhvdmVyOiB7IHZhbHVlOiAwIH0sXG4gICAgICB1U2VlZDogeyB2YWx1ZTogMCB9LFxuICAgICAgdUlzQ29yZTogeyB2YWx1ZTogaXNDb3JlID8gMS4wIDogMC4wIH0sXG4gICAgfSxcbiAgICB2ZXJ0ZXhTaGFkZXI6IC8qIGdsc2wgKi8gYFxuICAgICAgdW5pZm9ybSBmbG9hdCB1VGltZTtcbiAgICAgIHVuaWZvcm0gZmxvYXQgdVNlZWQ7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVJc0NvcmU7XG4gICAgICB2YXJ5aW5nIHZlYzMgdk5vcm1hbDtcbiAgICAgIHZhcnlpbmcgdmVjMyB2Vmlld0RpcjtcbiAgICAgIHZhcnlpbmcgdmVjMiB2VXY7XG4gICAgICB2b2lkIG1haW4oKSB7XG4gICAgICAgIHZVdiA9IHV2O1xuICAgICAgICB2ZWMzIHBvcyA9IHBvc2l0aW9uO1xuICAgICAgICBmbG9hdCBoZW0gPSBzbW9vdGhzdGVwKDAuNzUsIDAuMCwgdXYueSk7XG4gICAgICAgIGZsb2F0IHN3YXkgPSBzaW4odVRpbWUgKiAzLjggKyB1U2VlZCArIHBvcy55ICogNy41ICsgcG9zLnggKiA1LjApICogKDAuMDIyICsgMC4wNDUgKiBoZW0pO1xuICAgICAgICBmbG9hdCBmbHV0dGVyID0gY29zKHVUaW1lICogNC45ICsgdVNlZWQgKiAxLjcgKyBwb3MueiAqIDguMCkgKiAwLjAyNCAqIGhlbTtcbiAgICAgICAgcG9zLnggKz0gc3dheTtcbiAgICAgICAgcG9zLnogKz0gZmx1dHRlcjtcbiAgICAgICAgaWYgKHVJc0NvcmUgPCAwLjUpIHtcbiAgICAgICAgICBwb3MgKz0gbm9ybWFsICogKHNpbih1VGltZSAqIDUuNCArIHV2LnggKiAxMi41NiArIHV2LnkgKiA3LjApICogMC4wMTUgKiBoZW0pO1xuICAgICAgICB9XG4gICAgICAgIHZlYzQgbXZQb3MgPSBtb2RlbFZpZXdNYXRyaXggKiB2ZWM0KHBvcywgMS4wKTtcbiAgICAgICAgdk5vcm1hbCA9IG5vcm1hbGl6ZShub3JtYWxNYXRyaXggKiBub3JtYWwpO1xuICAgICAgICB2Vmlld0RpciA9IG5vcm1hbGl6ZSgtbXZQb3MueHl6KTtcbiAgICAgICAgZ2xfUG9zaXRpb24gPSBwcm9qZWN0aW9uTWF0cml4ICogbXZQb3M7XG4gICAgICB9XG4gICAgYCxcbiAgICBmcmFnbWVudFNoYWRlcjogLyogZ2xzbCAqLyBgXG4gICAgICB1bmlmb3JtIGZsb2F0IHVUaW1lO1xuICAgICAgdW5pZm9ybSBmbG9hdCB1SG92ZXI7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVTZWVkO1xuICAgICAgdW5pZm9ybSBmbG9hdCB1SXNDb3JlO1xuICAgICAgdmFyeWluZyB2ZWMzIHZOb3JtYWw7XG4gICAgICB2YXJ5aW5nIHZlYzMgdlZpZXdEaXI7XG4gICAgICB2YXJ5aW5nIHZlYzIgdlV2O1xuICAgICAgdm9pZCBtYWluKCkge1xuICAgICAgICBmbG9hdCBuZG90diA9IGFicyhkb3Qobm9ybWFsaXplKHZOb3JtYWwpLCBub3JtYWxpemUodlZpZXdEaXIpKSk7XG4gICAgICAgIGZsb2F0IGZyZXNuZWwgPSBwb3coMS4wIC0gbmRvdHYsIDEuODUpO1xuICAgICAgICBmbG9hdCB3aXNwID0gMC41NSArIDAuNDUgKiBzaW4odlV2LnggKiAxOC44NCArIHZVdi55ICogOC4wIC0gdVRpbWUgKiAzLjYgKyB1U2VlZCk7XG4gICAgICAgIGZsb2F0IHB1bHNlID0gMC44NSArIDAuMTUgKiBzaW4odVRpbWUgKiA0LjIgKyB1U2VlZCk7XG5cbiAgICAgICAgdmVjMyB2aW9sZXQgPSB2ZWMzKDAuNDQsIDAuMTYsIDAuOTYpO1xuICAgICAgICB2ZWMzIGN5YW4gPSB2ZWMzKDAuMTYsIDAuOTQsIDEuMCk7XG4gICAgICAgIHZlYzMgaG92ZXJHb2xkID0gdmVjMygxLjAsIDAuODYsIDAuMzgpO1xuXG4gICAgICAgIGlmICh1SXNDb3JlID4gMC41KSB7XG4gICAgICAgICAgLy8gU29mdCB0cmFuc2x1Y2VudCBpbm5lciB3aXNwIChuZXZlciBoYXJkLWVkZ2VkIG9yIG9wYXF1ZSlcbiAgICAgICAgICBmbG9hdCBzb2Z0Q2VudGVyID0gcG93KG5kb3R2LCAyLjIpO1xuICAgICAgICAgIHZlYzMgY29yZUNvbCA9IG1peCh2aW9sZXQsIGN5YW4sIDAuNTUgKyAwLjM1ICogZnJlc25lbCk7XG4gICAgICAgICAgY29yZUNvbCA9IG1peChjb3JlQ29sLCBob3ZlckdvbGQsIHVIb3ZlciAqIDAuNTUpO1xuICAgICAgICAgIGZsb2F0IGNvcmVBbHBoYSA9IHNvZnRDZW50ZXIgKiAoMC4yMiArIHVIb3ZlciAqIDAuMjIpICogcHVsc2U7XG4gICAgICAgICAgZ2xfRnJhZ0NvbG9yID0gdmVjNChjb3JlQ29sICogMC45NSwgY29yZUFscGhhKTtcbiAgICAgICAgfSBlbHNlIHtcbiAgICAgICAgICAvLyBUcmFuc2x1Y2VudCB2aW9sZXQtY3lhbiBzcGVjdHJhbCBjbG9hayB3aXRoIHNvZnQgdG9ybiBoZW1cbiAgICAgICAgICBmbG9hdCB2ZXJ0RmFkZSA9IHNtb290aHN0ZXAoMC4wLCAwLjM2LCB2VXYueSkgKiBzbW9vdGhzdGVwKDEuMCwgMC45MCwgdlV2LnkpO1xuICAgICAgICAgIHZlYzMgcmltQ29sID0gbWl4KGN5YW4sIGhvdmVyR29sZCwgdUhvdmVyICogMC42MCk7XG4gICAgICAgICAgdmVjMyBjb2wgPSBtaXgodmlvbGV0LCByaW1Db2wsIGNsYW1wKGZyZXNuZWwgKiAxLjI1ICsgMC4xOCwgMC4wLCAxLjApKTtcbiAgICAgICAgICBmbG9hdCBhbHBoYSA9IGNsYW1wKCgwLjA1ICsgZnJlc25lbCAqIDAuNTgpICogd2lzcCAqIHZlcnRGYWRlICsgdUhvdmVyICogMC4xNCAqIHZlcnRGYWRlLCAwLjAsIDAuNjIpO1xuICAgICAgICAgIGdsX0ZyYWdDb2xvciA9IHZlYzQoY29sICogKDAuOTggKyB1SG92ZXIgKiAwLjU1KSAqIHB1bHNlLCBhbHBoYSk7XG4gICAgICAgIH1cbiAgICAgIH1cbiAgICBgLFxuICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgIGRlcHRoV3JpdGU6IGZhbHNlLFxuICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgIHNpZGU6IFRIUkVFLkRvdWJsZVNpZGUsXG4gIH0pO1xufVxuXG5leHBvcnQgZnVuY3Rpb24gY3JlYXRlRHVzdE1vdGVNYXRlcmlhbCgpOiBUSFJFRS5TaGFkZXJNYXRlcmlhbCB7XG4gIHJldHVybiBuZXcgVEhSRUUuU2hhZGVyTWF0ZXJpYWwoe1xuICAgIHVuaWZvcm1zOiB7XG4gICAgICB1VGltZTogeyB2YWx1ZTogMCB9LFxuICAgICAgdVBpeGVsUmF0aW86IHsgdmFsdWU6IDEgfSxcbiAgICAgIHVUaW50OiB7IHZhbHVlOiBuZXcgVEhSRUUuQ29sb3IoMHg5YmM0ZmYpIH0sXG4gICAgfSxcbiAgICB2ZXJ0ZXhTaGFkZXI6IC8qIGdsc2wgKi8gYFxuICAgICAgYXR0cmlidXRlIGZsb2F0IGFTY2FsZTtcbiAgICAgIGF0dHJpYnV0ZSBmbG9hdCBhUGhhc2U7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVUaW1lO1xuICAgICAgdW5pZm9ybSBmbG9hdCB1UGl4ZWxSYXRpbztcbiAgICAgIHZhcnlpbmcgZmxvYXQgdkFscGhhO1xuICAgICAgdm9pZCBtYWluKCkge1xuICAgICAgICB2ZWMzIHBvcyA9IHBvc2l0aW9uO1xuICAgICAgICBwb3MueSArPSBtb2QodVRpbWUgKiAwLjA2NSArIGFQaGFzZSAqIDMuMCwgMi44KSAtIDEuNDtcbiAgICAgICAgcG9zLnggKz0gc2luKHVUaW1lICogMC40NSArIGFQaGFzZSAqIDYuMjgpICogMC4xNjtcbiAgICAgICAgcG9zLnogKz0gY29zKHVUaW1lICogMC4zOCArIGFQaGFzZSAqIDUuMTMpICogMC4xNDtcbiAgICAgICAgdmVjNCBtdlBvcyA9IG1vZGVsVmlld01hdHJpeCAqIHZlYzQocG9zLCAxLjApO1xuICAgICAgICBnbF9Qb3NpdGlvbiA9IHByb2plY3Rpb25NYXRyaXggKiBtdlBvcztcbiAgICAgICAgZ2xfUG9pbnRTaXplID0gYVNjYWxlICogdVBpeGVsUmF0aW8gKiAoMTgwLjAgLyBtYXgoMS4wLCAtbXZQb3MueikpO1xuICAgICAgICB2QWxwaGEgPSAwLjI4ICsgMC4zMiAqIHNpbih1VGltZSAqIDEuNCArIGFQaGFzZSAqIDkuMCk7XG4gICAgICB9XG4gICAgYCxcbiAgICBmcmFnbWVudFNoYWRlcjogLyogZ2xzbCAqLyBgXG4gICAgICB1bmlmb3JtIHZlYzMgdVRpbnQ7XG4gICAgICB2YXJ5aW5nIGZsb2F0IHZBbHBoYTtcbiAgICAgIHZvaWQgbWFpbigpIHtcbiAgICAgICAgZmxvYXQgZCA9IGxlbmd0aChnbF9Qb2ludENvb3JkIC0gdmVjMigwLjUpKTtcbiAgICAgICAgaWYgKGQgPiAwLjUpIGRpc2NhcmQ7XG4gICAgICAgIGZsb2F0IGdsb3cgPSBwb3coMS4wIC0gZCAqIDIuMCwgMi4wKTtcbiAgICAgICAgZ2xfRnJhZ0NvbG9yID0gdmVjNCh1VGludCAqIDEuNCwgZ2xvdyAqIHZBbHBoYSk7XG4gICAgICB9XG4gICAgYCxcbiAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICBkZXB0aFdyaXRlOiBmYWxzZSxcbiAgICBibGVuZGluZzogVEhSRUUuQWRkaXRpdmVCbGVuZGluZyxcbiAgfSk7XG59XG5cbmV4cG9ydCBmdW5jdGlvbiBjcmVhdGVHb2xkZW5Nb3RlTWF0ZXJpYWwoKTogVEhSRUUuU2hhZGVyTWF0ZXJpYWwge1xuICByZXR1cm4gbmV3IFRIUkVFLlNoYWRlck1hdGVyaWFsKHtcbiAgICB1bmlmb3Jtczoge1xuICAgICAgdVRpbWU6IHsgdmFsdWU6IDAgfSxcbiAgICAgIHVQaXhlbFJhdGlvOiB7IHZhbHVlOiAxIH0sXG4gICAgfSxcbiAgICB2ZXJ0ZXhTaGFkZXI6IC8qIGdsc2wgKi8gYFxuICAgICAgYXR0cmlidXRlIGZsb2F0IGFQaGFzZTtcbiAgICAgIGF0dHJpYnV0ZSBmbG9hdCBhUmFkaXVzO1xuICAgICAgYXR0cmlidXRlIGZsb2F0IGFTY2FsZTtcbiAgICAgIHVuaWZvcm0gZmxvYXQgdVRpbWU7XG4gICAgICB1bmlmb3JtIGZsb2F0IHVQaXhlbFJhdGlvO1xuICAgICAgdmFyeWluZyBmbG9hdCB2QWxwaGE7XG4gICAgICB2b2lkIG1haW4oKSB7XG4gICAgICAgIGZsb2F0IGN5Y2xlID0gZnJhY3QodVRpbWUgKiAwLjI4ICsgYVBoYXNlKTtcbiAgICAgICAgZmxvYXQgYW5nbGUgPSBhUGhhc2UgKiA2LjI4MzEgKyB1VGltZSAqIDAuODU7XG4gICAgICAgIHZlYzMgcG9zID0gcG9zaXRpb247XG4gICAgICAgIHBvcy54ICs9IGNvcyhhbmdsZSkgKiBhUmFkaXVzICogKDAuNjUgKyAwLjQ1ICogY3ljbGUpO1xuICAgICAgICBwb3MueiArPSBzaW4oYW5nbGUpICogYVJhZGl1cyAqIDAuNjU7XG4gICAgICAgIHBvcy55ICs9IGN5Y2xlICogMC42MjtcbiAgICAgICAgdmVjNCBtdlBvcyA9IG1vZGVsVmlld01hdHJpeCAqIHZlYzQocG9zLCAxLjApO1xuICAgICAgICBnbF9Qb3NpdGlvbiA9IHByb2plY3Rpb25NYXRyaXggKiBtdlBvcztcbiAgICAgICAgZ2xfUG9pbnRTaXplID0gYVNjYWxlICogdVBpeGVsUmF0aW8gKiAoMTY1LjAgLyBtYXgoMS4wLCAtbXZQb3MueikpO1xuICAgICAgICB2QWxwaGEgPSBzbW9vdGhzdGVwKDAuMCwgMC4xOCwgY3ljbGUpICogc21vb3Roc3RlcCgxLjAsIDAuNDUsIGN5Y2xlKSAqIDAuOTI7XG4gICAgICB9XG4gICAgYCxcbiAgICBmcmFnbWVudFNoYWRlcjogLyogZ2xzbCAqLyBgXG4gICAgICB2YXJ5aW5nIGZsb2F0IHZBbHBoYTtcbiAgICAgIHZvaWQgbWFpbigpIHtcbiAgICAgICAgZmxvYXQgZCA9IGxlbmd0aChnbF9Qb2ludENvb3JkIC0gdmVjMigwLjUpKTtcbiAgICAgICAgaWYgKGQgPiAwLjUpIGRpc2NhcmQ7XG4gICAgICAgIGZsb2F0IGdsb3cgPSBwb3coMS4wIC0gZCAqIDIuMCwgMS44KTtcbiAgICAgICAgdmVjMyBjb2wgPSBtaXgodmVjMygxLjAsIDAuNzQsIDAuMjIpLCB2ZWMzKDEuMCwgMC45NSwgMC43MiksIGdsb3cpO1xuICAgICAgICBnbF9GcmFnQ29sb3IgPSB2ZWM0KGNvbCAqIDEuOCwgZ2xvdyAqIHZBbHBoYSk7XG4gICAgICB9XG4gICAgYCxcbiAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICBkZXB0aFdyaXRlOiBmYWxzZSxcbiAgICBibGVuZGluZzogVEhSRUUuQWRkaXRpdmVCbGVuZGluZyxcbiAgfSk7XG59XG4iLCAiaW1wb3J0ICogYXMgVEhSRUUgZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgY3JlYXRlR29sZGVuTW90ZU1hdGVyaWFsIH0gZnJvbSAnLi4vc2hhZGVycy9TYW5jdHVtU2hhZGVycyc7XG5cbmV4cG9ydCBpbnRlcmZhY2UgR3JpbW9pcmVSaWcge1xuICBncm91cDogVEhSRUUuR3JvdXA7XG4gIHBhZ2VNYXRzOiBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbFtdO1xuICBtb3RlTWF0OiBUSFJFRS5TaGFkZXJNYXRlcmlhbDtcbiAgZ2xvd0xpZ2h0OiBUSFJFRS5Qb2ludExpZ2h0O1xufVxuXG5leHBvcnQgaW50ZXJmYWNlIFJlbGljVmlzdWFsRXh0cmFzIHtcbiAgbGlnaHQ6IFRIUkVFLlBvaW50TGlnaHQ7XG4gIG9yYml0R3JvdXA/OiBUSFJFRS5PYmplY3QzRDtcbiAgcHVsc2VNYXQ/OiBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCB8IFRIUkVFLlNwcml0ZU1hdGVyaWFsO1xuICBiYXNlQ29sb3I6IFRIUkVFLkNvbG9yO1xufVxuXG5mdW5jdGlvbiBjcmVhdGVHcmltb2lyZVBhZ2VUZXh0dXJlcygpOiB7IG1hcDogVEhSRUUuQ2FudmFzVGV4dHVyZTsgZW1pc3NpdmVNYXA6IFRIUkVFLkNhbnZhc1RleHR1cmUgfSB7XG4gIGNvbnN0IHcgPSAxMDI0O1xuICBjb25zdCBoID0gNTEyO1xuXG4gIGNvbnN0IGNvbG9yQ2FudmFzID0gZG9jdW1lbnQuY3JlYXRlRWxlbWVudCgnY2FudmFzJyk7XG4gIGNvbG9yQ2FudmFzLndpZHRoID0gdztcbiAgY29sb3JDYW52YXMuaGVpZ2h0ID0gaDtcbiAgY29uc3QgY3R4ID0gY29sb3JDYW52YXMuZ2V0Q29udGV4dCgnMmQnKSE7XG5cbiAgY29uc3QgZW1DYW52YXMgPSBkb2N1bWVudC5jcmVhdGVFbGVtZW50KCdjYW52YXMnKTtcbiAgZW1DYW52YXMud2lkdGggPSB3O1xuICBlbUNhbnZhcy5oZWlnaHQgPSBoO1xuICBjb25zdCBlY3R4ID0gZW1DYW52YXMuZ2V0Q29udGV4dCgnMmQnKSE7XG5cbiAgLy8gUmljaCBhbnRpcXVlZCB2ZWxsdW0gYmFja2dyb3VuZCBzbyBnb2xkZW4gcnVuZXMgY29udHJhc3Qgc2hhcnBseSB1bmRlciBBQ0VTRmlsbWljIDEuMzVcbiAgY29uc3QgYmcgPSBjdHguY3JlYXRlTGluZWFyR3JhZGllbnQoMCwgMCwgdywgMCk7XG4gIGJnLmFkZENvbG9yU3RvcCgwLCAnIzVhNDYyYycpO1xuICBiZy5hZGRDb2xvclN0b3AoMC4xLCAnIzdhNjI0MCcpO1xuICBiZy5hZGRDb2xvclN0b3AoMC40NSwgJyM4NjZjNDcnKTtcbiAgYmcuYWRkQ29sb3JTdG9wKDAuNSwgJyM0NjM0MWUnKTsgLy8gY2VudGVyIHNwaW5lIGd1dHRlciBzaGFkb3dcbiAgYmcuYWRkQ29sb3JTdG9wKDAuNTUsICcjODY2YzQ3Jyk7XG4gIGJnLmFkZENvbG9yU3RvcCgwLjksICcjN2E2MjQwJyk7XG4gIGJnLmFkZENvbG9yU3RvcCgxLCAnIzVhNDYyYycpO1xuICBjdHguZmlsbFN0eWxlID0gYmc7XG4gIGN0eC5maWxsUmVjdCgwLCAwLCB3LCBoKTtcblxuICAvLyBTdWJ0bGUgcGFyY2htZW50IG1vdHRsaW5nXG4gIGZvciAobGV0IGkgPSAwOyBpIDwgNDAwOyBpKyspIHtcbiAgICBjb25zdCByeCA9ICgoaSAqIDczKSAlIHcpO1xuICAgIGNvbnN0IHJ5ID0gKChpICogMTM5KSAlIGgpO1xuICAgIGNvbnN0IHJyID0gOCArIChpICUgMjQpO1xuICAgIGN0eC5maWxsU3R5bGUgPSBpICUgMiA9PT0gMCA/ICdyZ2JhKDEzMCwgOTUsIDUyLCAwLjA0KScgOiAncmdiYSgyNTUsIDI0OCwgMjI2LCAwLjA1KSc7XG4gICAgY3R4LmJlZ2luUGF0aCgpO1xuICAgIGN0eC5hcmMocngsIHJ5LCByciwgMCwgTWF0aC5QSSAqIDIpO1xuICAgIGN0eC5maWxsKCk7XG4gIH1cblxuICAvLyBEYXJrIGJhY2tncm91bmQgb24gZW1pc3NpdmUgY2FudmFzIHNvIG9ubHkgcnVuZXMgZ2xvd1xuICBlY3R4LmZpbGxTdHlsZSA9ICcjMDAwMDAwJztcbiAgZWN0eC5maWxsUmVjdCgwLCAwLCB3LCBoKTtcblxuICBjb25zdCBkcmF3R2xvdyA9IChkcmF3Rm46IChjOiBDYW52YXNSZW5kZXJpbmdDb250ZXh0MkQsIGlzRW06IGJvb2xlYW4pID0+IHZvaWQpID0+IHtcbiAgICBkcmF3Rm4oY3R4LCBmYWxzZSk7XG4gICAgZHJhd0ZuKGVjdHgsIHRydWUpO1xuICB9O1xuXG4gIC8vIE9ybmF0ZSBib3JkZXJzIGZvciBib3RoIHBhZ2VzXG4gIGRyYXdHbG93KChjLCBpc0VtKSA9PiB7XG4gICAgYy5zdHJva2VTdHlsZSA9IGlzRW0gPyAnI2ZmZDQ1YScgOiAnIzhiNjIyMCc7XG4gICAgYy5saW5lV2lkdGggPSBpc0VtID8gNCA6IDM7XG4gICAgYy5zdHJva2VSZWN0KDI4LCAyOCwgNDU2LCA0NTYpO1xuICAgIGMuc3Ryb2tlUmVjdCg1NDAsIDI4LCA0NTYsIDQ1Nik7XG5cbiAgICBjLmxpbmVXaWR0aCA9IDEuNTtcbiAgICBjLnN0cm9rZVN0eWxlID0gaXNFbSA/ICcjZmZiODM4JyA6ICcjN2E1NDFhJztcbiAgICBjLnN0cm9rZVJlY3QoMzgsIDM4LCA0MzYsIDQzNik7XG4gICAgYy5zdHJva2VSZWN0KDU1MCwgMzgsIDQzNiwgNDM2KTtcbiAgfSk7XG5cbiAgLy8gTGVmdCBQYWdlOiBBbGNoZW1pY2FsIEFzdHJvbGFiZSBUcmFuc211dGF0aW9uIENpcmNsZVxuICBjb25zdCBseCA9IDI1NjtcbiAgY29uc3QgbHkgPSAyMjA7XG4gIGRyYXdHbG93KChjLCBpc0VtKSA9PiB7XG4gICAgYy5zYXZlKCk7XG4gICAgYy50cmFuc2xhdGUobHgsIGx5KTtcbiAgICBjLnN0cm9rZVN0eWxlID0gaXNFbSA/ICcjZmZlMDc4JyA6ICcjOGI1YzE4JztcbiAgICBjLmZpbGxTdHlsZSA9IGlzRW0gPyAnI2ZmZTA3OCcgOiAnIzZjNDIxMic7XG5cbiAgICBmb3IgKGNvbnN0IHIgb2YgWzEyOCwgMTE0LCA4NiwgNTIsIDIyXSkge1xuICAgICAgYy5saW5lV2lkdGggPSByID09PSAxMjggfHwgciA9PT0gODYgPyAzIDogMS44O1xuICAgICAgYy5iZWdpblBhdGgoKTtcbiAgICAgIGMuYXJjKDAsIDAsIHIsIDAsIE1hdGguUEkgKiAyKTtcbiAgICAgIGMuc3Ryb2tlKCk7XG4gICAgfVxuXG4gICAgLy8gMTIgcmFkaWFsIHRpY2tzIGFuZCBydW5lIGdseXBocyBhcm91bmQgb3V0ZXIgcmluZ1xuICAgIGZvciAobGV0IGkgPSAwOyBpIDwgMTI7IGkrKykge1xuICAgICAgY29uc3QgYW5nID0gKGkgLyAxMikgKiBNYXRoLlBJICogMjtcbiAgICAgIGMuYmVnaW5QYXRoKCk7XG4gICAgICBjLm1vdmVUbyhNYXRoLmNvcyhhbmcpICogMTE0LCBNYXRoLnNpbihhbmcpICogMTE0KTtcbiAgICAgIGMubGluZVRvKE1hdGguY29zKGFuZykgKiAxMjgsIE1hdGguc2luKGFuZykgKiAxMjgpO1xuICAgICAgYy5zdHJva2UoKTtcblxuICAgICAgLy8gVGlueSBkaWFtb25kL2dseXBoIG5vZGVcbiAgICAgIGNvbnN0IGd4ID0gTWF0aC5jb3MoYW5nICsgTWF0aC5QSSAvIDEyKSAqIDEwMDtcbiAgICAgIGNvbnN0IGd5ID0gTWF0aC5zaW4oYW5nICsgTWF0aC5QSSAvIDEyKSAqIDEwMDtcbiAgICAgIGMuYmVnaW5QYXRoKCk7XG4gICAgICBjLmFyYyhneCwgZ3ksIDMuMiwgMCwgTWF0aC5QSSAqIDIpO1xuICAgICAgYy5maWxsKCk7XG4gICAgfVxuXG4gICAgLy8gSW5zY3JpYmVkIHRyaWFuZ2xlICsgaW52ZXJ0ZWQgdHJpYW5nbGVcbiAgICBmb3IgKGNvbnN0IHJvdCBvZiBbMCwgTWF0aC5QSV0pIHtcbiAgICAgIGMuYmVnaW5QYXRoKCk7XG4gICAgICBmb3IgKGxldCBrID0gMDsgayA8IDM7IGsrKykge1xuICAgICAgICBjb25zdCBhID0gcm90ICsgKGsgLyAzKSAqIE1hdGguUEkgKiAyIC0gTWF0aC5QSSAvIDI7XG4gICAgICAgIGNvbnN0IHB4ID0gTWF0aC5jb3MoYSkgKiA4NjtcbiAgICAgICAgY29uc3QgcHkgPSBNYXRoLnNpbihhKSAqIDg2O1xuICAgICAgICBpZiAoayA9PT0gMCkgYy5tb3ZlVG8ocHgsIHB5KTtcbiAgICAgICAgZWxzZSBjLmxpbmVUbyhweCwgcHkpO1xuICAgICAgfVxuICAgICAgYy5jbG9zZVBhdGgoKTtcbiAgICAgIGMubGluZVdpZHRoID0gMi40O1xuICAgICAgYy5zdHJva2UoKTtcbiAgICB9XG4gICAgYy5yZXN0b3JlKCk7XG4gIH0pO1xuXG4gIC8vIExlZnQgcGFnZSBhcmNhbmUgY2FsbGlncmFwaHkgbGluZXMgYmVsb3cgY2lyY2xlXG4gIGN0eC5zdHJva2VTdHlsZSA9ICcjNGUzNTFjJztcbiAgY3R4LmxpbmVXaWR0aCA9IDIuMjtcbiAgZm9yIChsZXQgcm93ID0gMDsgcm93IDwgNDsgcm93KyspIHtcbiAgICBjb25zdCB5eSA9IDM4MiArIHJvdyAqIDIwO1xuICAgIGN0eC5iZWdpblBhdGgoKTtcbiAgICBjdHgubW92ZVRvKDcyLCB5eSk7XG4gICAgZm9yIChsZXQgeCA9IDc2OyB4IDwgNDQwOyB4ICs9IDE0KSB7XG4gICAgICBjb25zdCBqaXR0ZXIgPSBNYXRoLnNpbih4ICogMC4zNSArIHJvdyAqIDIuMSkgKiAzLjU7XG4gICAgICBjdHgubGluZVRvKHgsIHl5ICsgaml0dGVyKTtcbiAgICB9XG4gICAgY3R4LnN0cm9rZSgpO1xuICB9XG4gIC8vIEdsb3dpbmcgZ29sZGVuIGRyb3AtY2FwICYga2V5IHJ1bmUgd29yZHMgb24gbGVmdCBwYWdlXG4gIGRyYXdHbG93KChjLCBpc0VtKSA9PiB7XG4gICAgYy5maWxsU3R5bGUgPSBpc0VtID8gJyNmZmQ0NWUnIDogJyM5YzY4MTgnO1xuICAgIGMuZmlsbFJlY3QoNTgsIDM3NiwgMTAsIDI2KTtcbiAgICBjLmZpbGxSZWN0KDE5MCwgMzk2LCA0OCwgNSk7XG4gICAgYy5maWxsUmVjdCgyODAsIDQxNiwgNjIsIDUpO1xuICB9KTtcblxuICAvLyBSaWdodCBQYWdlOiBDZWxlc3RpYWwgU3RhciBTaWdpbCAmIElsbHVtaW5hdGVkIEZvcm11bGEgRGlhZ3JhbXNcbiAgY29uc3QgcnggPSA3Njg7XG4gIGNvbnN0IHJ5ID0gMjAwO1xuICBkcmF3R2xvdygoYywgaXNFbSkgPT4ge1xuICAgIGMuc2F2ZSgpO1xuICAgIGMudHJhbnNsYXRlKHJ4LCByeSk7XG4gICAgYy5zdHJva2VTdHlsZSA9IGlzRW0gPyAnI2ZmZGY3MCcgOiAnIzg1NTgxNic7XG4gICAgYy5maWxsU3R5bGUgPSBpc0VtID8gJyNmZmRmNzAnIDogJyM3MzRhMTQnO1xuXG4gICAgYy5saW5lV2lkdGggPSAyLjY7XG4gICAgYy5iZWdpblBhdGgoKTtcbiAgICBjLmFyYygwLCAwLCAxMTgsIDAsIE1hdGguUEkgKiAyKTtcbiAgICBjLnN0cm9rZSgpO1xuICAgIGMubGluZVdpZHRoID0gMS42O1xuICAgIGMuYmVnaW5QYXRoKCk7XG4gICAgYy5hcmMoMCwgMCwgOTYsIDAsIE1hdGguUEkgKiAyKTtcbiAgICBjLnN0cm9rZSgpO1xuXG4gICAgLy8gOC1wb2ludCBjZWxlc3RpYWwgc3RhclxuICAgIGMubGluZVdpZHRoID0gMi40O1xuICAgIGMuYmVnaW5QYXRoKCk7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPD0gODsgaSsrKSB7XG4gICAgICBjb25zdCBhID0gKGkgKiAzIC8gOCkgKiBNYXRoLlBJICogMiAtIE1hdGguUEkgLyAyO1xuICAgICAgY29uc3QgcHggPSBNYXRoLmNvcyhhKSAqIDk2O1xuICAgICAgY29uc3QgcHkgPSBNYXRoLnNpbihhKSAqIDk2O1xuICAgICAgaWYgKGkgPT09IDApIGMubW92ZVRvKHB4LCBweSk7XG4gICAgICBlbHNlIGMubGluZVRvKHB4LCBweSk7XG4gICAgfVxuICAgIGMuc3Ryb2tlKCk7XG5cbiAgICAvLyBNb29uIGNyZXNjZW50cyBhcm91bmQgc3RhclxuICAgIGZvciAobGV0IGkgPSAwOyBpIDwgNDsgaSsrKSB7XG4gICAgICBjb25zdCBhID0gKGkgLyA0KSAqIE1hdGguUEkgKiAyO1xuICAgICAgY29uc3QgbXggPSBNYXRoLmNvcyhhKSAqIDEwNztcbiAgICAgIGNvbnN0IG15ID0gTWF0aC5zaW4oYSkgKiAxMDc7XG4gICAgICBjLmJlZ2luUGF0aCgpO1xuICAgICAgYy5hcmMobXgsIG15LCA3LjUsIDAsIE1hdGguUEkgKiAyKTtcbiAgICAgIGMuZmlsbCgpO1xuICAgIH1cbiAgICBjLnJlc3RvcmUoKTtcblxuICAgIC8vIExvd2VyIHJpZ2h0IGdsb3dpbmcgcnVuZSBzZWFsICsgZm9ybXVsYSBsaW5lc1xuICAgIGMuc3Ryb2tlU3R5bGUgPSBpc0VtID8gJyNmZmM5NGEnIDogJyM3ZTU0MTgnO1xuICAgIGMubGluZVdpZHRoID0gMi4yO1xuICAgIGZvciAoY29uc3QgY3ggb2YgWzY0NSwgNzY4LCA4OTFdKSB7XG4gICAgICBjLmJlZ2luUGF0aCgpO1xuICAgICAgYy5hcmMoY3gsIDM5NiwgMjYsIDAsIE1hdGguUEkgKiAyKTtcbiAgICAgIGMuc3Ryb2tlKCk7XG4gICAgICBjLmJlZ2luUGF0aCgpO1xuICAgICAgYy5tb3ZlVG8oY3ggLSAxNCwgMzk2KTtcbiAgICAgIGMubGluZVRvKGN4LCAzODIpO1xuICAgICAgYy5saW5lVG8oY3ggKyAxNCwgMzk2KTtcbiAgICAgIGMubGluZVRvKGN4LCA0MTApO1xuICAgICAgYy5jbG9zZVBhdGgoKTtcbiAgICAgIGMuc3Ryb2tlKCk7XG4gICAgfVxuICB9KTtcblxuICAvLyBJbmsgc2NyaXB0IGxpbmVzIG9uIHJpZ2h0IHBhZ2VcbiAgY3R4LnN0cm9rZVN0eWxlID0gJyM0ZTM1MWMnO1xuICBjdHgubGluZVdpZHRoID0gMi4wO1xuICBmb3IgKGxldCByb3cgPSAwOyByb3cgPCAyOyByb3crKykge1xuICAgIGNvbnN0IHl5ID0gMzQyICsgcm93ICogMTg7XG4gICAgY3R4LmJlZ2luUGF0aCgpO1xuICAgIGN0eC5tb3ZlVG8oNTgwLCB5eSk7XG4gICAgZm9yIChsZXQgeCA9IDU4NDsgeCA8IDk1NTsgeCArPSAxNCkge1xuICAgICAgY3R4LmxpbmVUbyh4LCB5eSArIE1hdGguY29zKHggKiAwLjQgKyByb3cpICogMy4wKTtcbiAgICB9XG4gICAgY3R4LnN0cm9rZSgpO1xuICB9XG5cbiAgY29uc3QgbWFwID0gbmV3IFRIUkVFLkNhbnZhc1RleHR1cmUoY29sb3JDYW52YXMpO1xuICBtYXAuY29sb3JTcGFjZSA9IFRIUkVFLlNSR0JDb2xvclNwYWNlO1xuICBtYXAuYW5pc290cm9weSA9IDQ7XG5cbiAgY29uc3QgZW1pc3NpdmVNYXAgPSBuZXcgVEhSRUUuQ2FudmFzVGV4dHVyZShlbUNhbnZhcyk7XG4gIGVtaXNzaXZlTWFwLmNvbG9yU3BhY2UgPSBUSFJFRS5TUkdCQ29sb3JTcGFjZTtcbiAgZW1pc3NpdmVNYXAuYW5pc290cm9weSA9IDQ7XG5cbiAgcmV0dXJuIHsgbWFwLCBlbWlzc2l2ZU1hcCB9O1xufVxuXG5leHBvcnQgZnVuY3Rpb24gY3JlYXRlR3JpbW9pcmVTcGVsbGJvb2soKTogR3JpbW9pcmVSaWcge1xuICBjb25zdCBncm91cCA9IG5ldyBUSFJFRS5Hcm91cCgpO1xuICBjb25zdCB7IG1hcCwgZW1pc3NpdmVNYXAgfSA9IGNyZWF0ZUdyaW1vaXJlUGFnZVRleHR1cmVzKCk7XG5cbiAgY29uc3QgbGVhdGhlck1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgY29sb3I6IDB4M2IxYjE5LFxuICAgIHJvdWdobmVzczogMC42MixcbiAgICBtZXRhbG5lc3M6IDAuMDgsXG4gIH0pO1xuICBjb25zdCBicmFzc01hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgY29sb3I6IDB4ZDlhYTRjLFxuICAgIHJvdWdobmVzczogMC4yOCxcbiAgICBtZXRhbG5lc3M6IDAuODYsXG4gIH0pO1xuICBjb25zdCBnaWx0RWRnZU1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgY29sb3I6IDB4Yzk5YzQ2LFxuICAgIHJvdWdobmVzczogMC40MixcbiAgICBtZXRhbG5lc3M6IDAuNTUsXG4gIH0pO1xuICBjb25zdCByaWJib25NYXQgPSBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoe1xuICAgIGNvbG9yOiAweDhmMWQyYyxcbiAgICByb3VnaG5lc3M6IDAuNzIsXG4gICAgbWV0YWxuZXNzOiAwLjA1LFxuICB9KTtcblxuICAvLyBPcGVuIGxlYXRoZXIgY292ZXJzIGFuZ2xlZCBzbGlnaHRseSB1cHdhcmQgaW4gViBzaGFwZVxuICBjb25zdCBjb3ZlckdlbyA9IG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSgwLjMwLCAwLjAxOCwgMC40MCk7XG4gIGNvbnN0IGNvdmVyTCA9IG5ldyBUSFJFRS5NZXNoKGNvdmVyR2VvLCBsZWF0aGVyTWF0KTtcbiAgY292ZXJMLnBvc2l0aW9uLnNldCgtMC4xNTUsIDAuMDE0LCAwKTtcbiAgY292ZXJMLnJvdGF0aW9uLnogPSAtMC4wOTtcbiAgY292ZXJMLmNhc3RTaGFkb3cgPSB0cnVlO1xuICBjb3ZlckwucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gIGdyb3VwLmFkZChjb3ZlckwpO1xuXG4gIGNvbnN0IGNvdmVyUiA9IG5ldyBUSFJFRS5NZXNoKGNvdmVyR2VvLCBsZWF0aGVyTWF0KTtcbiAgY292ZXJSLnBvc2l0aW9uLnNldCgwLjE1NSwgMC4wMTQsIDApO1xuICBjb3ZlclIucm90YXRpb24ueiA9IDAuMDk7XG4gIGNvdmVyUi5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgY292ZXJSLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICBncm91cC5hZGQoY292ZXJSKTtcblxuICAvLyBTcGluZSArIHJpYmJlZCBsZWF0aGVyIGJhbmRzXG4gIGNvbnN0IHNwaW5lR2VvID0gbmV3IFRIUkVFLkN5bGluZGVyR2VvbWV0cnkoMC4wMjYsIDAuMDI2LCAwLjQwNSwgMTIsIDEsIGZhbHNlLCAwLCBNYXRoLlBJKTtcbiAgc3BpbmVHZW8ucm90YXRlWChNYXRoLlBJIC8gMik7XG4gIHNwaW5lR2VvLnJvdGF0ZVooTWF0aC5QSSk7XG4gIGNvbnN0IHNwaW5lID0gbmV3IFRIUkVFLk1lc2goc3BpbmVHZW8sIGxlYXRoZXJNYXQpO1xuICBzcGluZS5wb3NpdGlvbi5zZXQoMCwgMC4wMTUsIDApO1xuICBzcGluZS5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgZ3JvdXAuYWRkKHNwaW5lKTtcblxuICBmb3IgKGNvbnN0IHJ6IG9mIFstMC4xNCwgLTAuMDcsIDAsIDAuMDcsIDAuMTRdKSB7XG4gICAgY29uc3QgcmliID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkJveEdlb21ldHJ5KDAuMDQ4LCAwLjAxMiwgMC4wMTQpLCBicmFzc01hdCk7XG4gICAgcmliLnBvc2l0aW9uLnNldCgwLCAwLjAwOCwgcnopO1xuICAgIGdyb3VwLmFkZChyaWIpO1xuICB9XG5cbiAgLy8gQnJhc3MgY29ybmVyIGNsYXNwcyBvbiBjb3ZlcnNcbiAgY29uc3QgY29ybmVyR2VvID0gbmV3IFRIUkVFLkJveEdlb21ldHJ5KDAuMDM2LCAwLjAyMiwgMC4wMzYpO1xuICBjb25zdCBjb3JuZXJzID0gW1xuICAgIFstMC4yOSwgMC4wMjYsIC0wLjE4NSwgLTAuMDldLFxuICAgIFstMC4yOSwgMC4wMjYsIDAuMTg1LCAtMC4wOV0sXG4gICAgWzAuMjksIDAuMDI2LCAtMC4xODUsIDAuMDldLFxuICAgIFswLjI5LCAwLjAyNiwgMC4xODUsIDAuMDldLFxuICBdO1xuICBmb3IgKGNvbnN0IFtjeCwgY3ksIGN6LCByb3RaXSBvZiBjb3JuZXJzKSB7XG4gICAgY29uc3QgYyA9IG5ldyBUSFJFRS5NZXNoKGNvcm5lckdlbywgYnJhc3NNYXQpO1xuICAgIGMucG9zaXRpb24uc2V0KGN4LCBjeSwgY3opO1xuICAgIGMucm90YXRpb24ueiA9IHJvdFo7XG4gICAgZ3JvdXAuYWRkKGMpO1xuICB9XG5cbiAgLy8gVGhpY2sgcGFnZSBzdGFja3MgdW5kZXIgdGhlIGFyY2hlZCB0b3AgcGFnZXNcbiAgY29uc3Qgc3RhY2tHZW8gPSBuZXcgVEhSRUUuQm94R2VvbWV0cnkoMC4yNjUsIDAuMDM0LCAwLjM2NSk7XG4gIGNvbnN0IHN0YWNrTCA9IG5ldyBUSFJFRS5NZXNoKHN0YWNrR2VvLCBnaWx0RWRnZU1hdCk7XG4gIHN0YWNrTC5wb3NpdGlvbi5zZXQoLTAuMTQyLCAwLjAzNiwgMCk7XG4gIHN0YWNrTC5yb3RhdGlvbi56ID0gLTAuMDg7XG4gIHN0YWNrTC5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgc3RhY2tMLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICBncm91cC5hZGQoc3RhY2tMKTtcblxuICBjb25zdCBzdGFja1IgPSBuZXcgVEhSRUUuTWVzaChzdGFja0dlbywgZ2lsdEVkZ2VNYXQpO1xuICBzdGFja1IucG9zaXRpb24uc2V0KDAuMTQyLCAwLjAzNiwgMCk7XG4gIHN0YWNrUi5yb3RhdGlvbi56ID0gMC4wODtcbiAgc3RhY2tSLmNhc3RTaGFkb3cgPSB0cnVlO1xuICBzdGFja1IucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gIGdyb3VwLmFkZChzdGFja1IpO1xuXG4gIC8vIEN1cnZlZCBhcmNoZWQgcGFyY2htZW50IHBhZ2VzIHdpdGggZ2xvd2luZyBnb2xkZW4gcnVuZSB0ZXh0dXJlXG4gIGNvbnN0IGJ1aWxkQ3VydmVkUGFnZSA9IChpc0xlZnQ6IGJvb2xlYW4pOiB7IG1lc2g6IFRIUkVFLk1lc2g7IG1hdDogVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwgfSA9PiB7XG4gICAgY29uc3QgZ2VvID0gbmV3IFRIUkVFLlBsYW5lR2VvbWV0cnkoMC4yNjUsIDAuMzYyLCAxNiwgNCk7XG4gICAgZ2VvLnJvdGF0ZVgoLU1hdGguUEkgLyAyKTtcblxuICAgIGNvbnN0IHBvcyA9IGdlby5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuICAgIGNvbnN0IHV2ID0gZ2VvLmF0dHJpYnV0ZXMudXY7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCBwb3MuY291bnQ7IGkrKykge1xuICAgICAgY29uc3QgeCA9IHBvcy5nZXRYKGkpOyAvLyAtMC4xMzI1IC4uICswLjEzMjVcbiAgICAgIC8vIE5vcm1hbGl6ZWQgZGlzdGFuY2UgZnJvbSBpbm5lciBzcGluZSBlZGdlICgwIGF0IHNwaW5lLCAxIGF0IG91dGVyIGVkZ2UpXG4gICAgICBjb25zdCB0ID0gaXNMZWZ0ID8gKDAuMTMyNSAtIHgpIC8gMC4yNjUgOiAoeCArIDAuMTMyNSkgLyAwLjI2NTtcbiAgICAgIC8vIFJlYWxpc3RpYyBvcGVuIGJvb2sgYXJjaDogcmlzZXMgZnJvbSBzcGluZSBndXR0ZXIsIHNldHRsZXMgdG93YXJkIG91dGVyIGVkZ2VcbiAgICAgIGNvbnN0IGFyY2ggPSBNYXRoLnNpbih0ICogTWF0aC5QSSkgKiAwLjAyMiArICgxIC0gdCkgKiAtMC4wMDg7XG4gICAgICBwb3Muc2V0WShpLCBhcmNoKTtcblxuICAgICAgLy8gTWFwIFVWcyB0byBsZWZ0IGhhbGYgWzAuLjAuNDldIG9yIHJpZ2h0IGhhbGYgWzAuNTEuLjEuMF0gb2YgdGhlIHNwcmVhZCB0ZXh0dXJlXG4gICAgICBjb25zdCBvcmlnVSA9IHV2LmdldFgoaSk7XG4gICAgICB1di5zZXRYKGksIGlzTGVmdCA/IG9yaWdVICogMC40OSA6IDAuNTEgKyBvcmlnVSAqIDAuNDkpO1xuICAgIH1cbiAgICBnZW8uY29tcHV0ZVZlcnRleE5vcm1hbHMoKTtcblxuICAgIGNvbnN0IG1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXAsXG4gICAgICBlbWlzc2l2ZU1hcCxcbiAgICAgIGVtaXNzaXZlOiBuZXcgVEhSRUUuQ29sb3IoMHhmZmM5NGQpLFxuICAgICAgZW1pc3NpdmVJbnRlbnNpdHk6IDAuOTUsXG4gICAgICByb3VnaG5lc3M6IDAuODUsXG4gICAgICBtZXRhbG5lc3M6IDAuMDQsXG4gICAgfSk7XG4gICAgY29uc3QgbWVzaCA9IG5ldyBUSFJFRS5NZXNoKGdlbywgbWF0KTtcbiAgICBtZXNoLnBvc2l0aW9uLnNldChpc0xlZnQgPyAtMC4xNDAgOiAwLjE0MCwgMC4wNTQsIDApO1xuICAgIG1lc2gucm90YXRpb24ueiA9IGlzTGVmdCA/IC0wLjA4IDogMC4wODtcbiAgICBtZXNoLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHJldHVybiB7IG1lc2gsIG1hdCB9O1xuICB9O1xuXG4gIGNvbnN0IGxlZnRQYWdlID0gYnVpbGRDdXJ2ZWRQYWdlKHRydWUpO1xuICBjb25zdCByaWdodFBhZ2UgPSBidWlsZEN1cnZlZFBhZ2UoZmFsc2UpO1xuICBncm91cC5hZGQobGVmdFBhZ2UubWVzaCk7XG4gIGdyb3VwLmFkZChyaWdodFBhZ2UubWVzaCk7XG5cbiAgLy8gRHJhcGVkIGNyaW1zb24gYm9va21hcmsgcmliYm9uXG4gIGNvbnN0IHJpYmJvbkdlbyA9IG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSgwLjAxNiwgMC4wMDQsIDAuMjQpO1xuICBjb25zdCByaWJib24gPSBuZXcgVEhSRUUuTWVzaChyaWJib25HZW8sIHJpYmJvbk1hdCk7XG4gIHJpYmJvbi5wb3NpdGlvbi5zZXQoMC4wMTUsIDAuMDQyLCAwLjE2KTtcbiAgcmliYm9uLnJvdGF0aW9uLnNldCgwLjE4LCAwLjA4LCAwKTtcbiAgZ3JvdXAuYWRkKHJpYmJvbik7XG5cbiAgLy8gU3VidGxlIHdhcm0gZ29sZGVuIGxpZ2h0IGZyb20gdGhlIGVuY2hhbnRlZCBydW5lIHBhZ2VzXG4gIGNvbnN0IGdsb3dMaWdodCA9IG5ldyBUSFJFRS5Qb2ludExpZ2h0KDB4ZmZjYjU4LCAwLjQ1LCAxLjM1LCAyLjApO1xuICBnbG93TGlnaHQucG9zaXRpb24uc2V0KDAsIDAuMjQsIDApO1xuICBncm91cC5hZGQoZ2xvd0xpZ2h0KTtcblxuICAvLyBSaXNpbmcgZ29sZGVuIG1vdGVzIGRyaWZ0aW5nIHVwd2FyZCBmcm9tIHRoZSBvcGVuIEdyaW1vaXJlXG4gIGNvbnN0IG1vdGVDb3VudCA9IDUyO1xuICBjb25zdCBwb3NpdGlvbnMgPSBuZXcgRmxvYXQzMkFycmF5KG1vdGVDb3VudCAqIDMpO1xuICBjb25zdCBwaGFzZXMgPSBuZXcgRmxvYXQzMkFycmF5KG1vdGVDb3VudCk7XG4gIGNvbnN0IHJhZGlpID0gbmV3IEZsb2F0MzJBcnJheShtb3RlQ291bnQpO1xuICBjb25zdCBzY2FsZXMgPSBuZXcgRmxvYXQzMkFycmF5KG1vdGVDb3VudCk7XG5cbiAgZm9yIChsZXQgaSA9IDA7IGkgPCBtb3RlQ291bnQ7IGkrKykge1xuICAgIHBvc2l0aW9uc1tpICogM10gPSAoTWF0aC5yYW5kb20oKSAtIDAuNSkgKiAwLjE4O1xuICAgIHBvc2l0aW9uc1tpICogMyArIDFdID0gMC4wNztcbiAgICBwb3NpdGlvbnNbaSAqIDMgKyAyXSA9IChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDAuMTg7XG4gICAgcGhhc2VzW2ldID0gTWF0aC5yYW5kb20oKTtcbiAgICByYWRpaVtpXSA9IDAuMDYgKyBNYXRoLnJhbmRvbSgpICogMC4xODtcbiAgICBzY2FsZXNbaV0gPSAwLjA3NSArIE1hdGgucmFuZG9tKCkgKiAwLjA2NTtcbiAgfVxuXG4gIGNvbnN0IG1vdGVHZW8gPSBuZXcgVEhSRUUuQnVmZmVyR2VvbWV0cnkoKTtcbiAgbW90ZUdlby5zZXRBdHRyaWJ1dGUoJ3Bvc2l0aW9uJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZShwb3NpdGlvbnMsIDMpKTtcbiAgbW90ZUdlby5zZXRBdHRyaWJ1dGUoJ2FQaGFzZScsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUocGhhc2VzLCAxKSk7XG4gIG1vdGVHZW8uc2V0QXR0cmlidXRlKCdhUmFkaXVzJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZShyYWRpaSwgMSkpO1xuICBtb3RlR2VvLnNldEF0dHJpYnV0ZSgnYVNjYWxlJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZShzY2FsZXMsIDEpKTtcblxuICBjb25zdCBtb3RlTWF0ID0gY3JlYXRlR29sZGVuTW90ZU1hdGVyaWFsKCk7XG4gIGNvbnN0IG1vdGVzID0gbmV3IFRIUkVFLlBvaW50cyhtb3RlR2VvLCBtb3RlTWF0KTtcbiAgbW90ZXMuZnJ1c3R1bUN1bGxlZCA9IGZhbHNlO1xuICBncm91cC5hZGQobW90ZXMpO1xuXG4gIHJldHVybiB7XG4gICAgZ3JvdXAsXG4gICAgcGFnZU1hdHM6IFtsZWZ0UGFnZS5tYXQsIHJpZ2h0UGFnZS5tYXRdLFxuICAgIG1vdGVNYXQsXG4gICAgZ2xvd0xpZ2h0LFxuICB9O1xufVxuXG5leHBvcnQgZnVuY3Rpb24gY3JlYXRlUGVkZXN0YWxSdW5lVGV4dHVyZSgpOiBUSFJFRS5DYW52YXNUZXh0dXJlIHtcbiAgY29uc3Qgc2l6ZSA9IDUxMjtcbiAgY29uc3QgY2FudmFzID0gZG9jdW1lbnQuY3JlYXRlRWxlbWVudCgnY2FudmFzJyk7XG4gIGNhbnZhcy53aWR0aCA9IHNpemU7XG4gIGNhbnZhcy5oZWlnaHQgPSBzaXplO1xuICBjb25zdCBjdHggPSBjYW52YXMuZ2V0Q29udGV4dCgnMmQnKSE7XG5cbiAgY3R4LmNsZWFyUmVjdCgwLCAwLCBzaXplLCBzaXplKTtcbiAgY3R4LnRyYW5zbGF0ZShzaXplIC8gMiwgc2l6ZSAvIDIpO1xuXG4gIGN0eC5zdHJva2VTdHlsZSA9ICcjZmZmZmZmJztcbiAgY3R4LmZpbGxTdHlsZSA9ICcjZmZmZmZmJztcblxuICAvLyBPdXRlciAmIGlubmVyIGFyY2FuZSByaW5nc1xuICBmb3IgKGNvbnN0IFtyLCBsd10gb2YgW1xuICAgIFsyMzgsIDZdLFxuICAgIFsyMjIsIDIuNV0sXG4gICAgWzE4NiwgNF0sXG4gICAgWzE1MiwgMl0sXG4gIF0pIHtcbiAgICBjdHgubGluZVdpZHRoID0gbHc7XG4gICAgY3R4LmJlZ2luUGF0aCgpO1xuICAgIGN0eC5hcmMoMCwgMCwgciwgMCwgTWF0aC5QSSAqIDIpO1xuICAgIGN0eC5zdHJva2UoKTtcbiAgfVxuXG4gIC8vIDE2IHJ1bmUgbm90Y2hlcyAmIGRpYW1vbmQgbm9kZXNcbiAgZm9yIChsZXQgaSA9IDA7IGkgPCAxNjsgaSsrKSB7XG4gICAgY29uc3QgYSA9IChpIC8gMTYpICogTWF0aC5QSSAqIDI7XG4gICAgY3R4LmxpbmVXaWR0aCA9IGkgJSAyID09PSAwID8gNCA6IDI7XG4gICAgY3R4LmJlZ2luUGF0aCgpO1xuICAgIGN0eC5tb3ZlVG8oTWF0aC5jb3MoYSkgKiAxODYsIE1hdGguc2luKGEpICogMTg2KTtcbiAgICBjdHgubGluZVRvKE1hdGguY29zKGEpICogMjIyLCBNYXRoLnNpbihhKSAqIDIyMik7XG4gICAgY3R4LnN0cm9rZSgpO1xuXG4gICAgLy8gUnVuZSBnbHlwaCB0aWNrcyBiZXR3ZWVuIHNwb2tlc1xuICAgIGNvbnN0IGdhID0gYSArIE1hdGguUEkgLyAxNjtcbiAgICBjb25zdCBneCA9IE1hdGguY29zKGdhKSAqIDIwNDtcbiAgICBjb25zdCBneSA9IE1hdGguc2luKGdhKSAqIDIwNDtcbiAgICBjdHguc2F2ZSgpO1xuICAgIGN0eC50cmFuc2xhdGUoZ3gsIGd5KTtcbiAgICBjdHgucm90YXRlKGdhICsgTWF0aC5QSSAvIDIpO1xuICAgIGN0eC5saW5lV2lkdGggPSAyLjY7XG4gICAgY3R4LmJlZ2luUGF0aCgpO1xuICAgIGN0eC5tb3ZlVG8oLTYsIC04KTtcbiAgICBjdHgubGluZVRvKDAsIDgpO1xuICAgIGN0eC5saW5lVG8oNiwgLTgpO1xuICAgIGN0eC5tb3ZlVG8oLTUsIDApO1xuICAgIGN0eC5saW5lVG8oNSwgMCk7XG4gICAgY3R4LnN0cm9rZSgpO1xuICAgIGN0eC5yZXN0b3JlKCk7XG4gIH1cblxuICAvLyBPY3RhZ3JhbSBpbnNjcmliZWQgc3RhclxuICBjdHgubGluZVdpZHRoID0gMi42O1xuICBmb3IgKGNvbnN0IG9mZnNldCBvZiBbMCwgTWF0aC5QSSAvIDRdKSB7XG4gICAgY3R4LmJlZ2luUGF0aCgpO1xuICAgIGZvciAobGV0IGsgPSAwOyBrIDwgNDsgaysrKSB7XG4gICAgICBjb25zdCBhID0gb2Zmc2V0ICsgKGsgLyA0KSAqIE1hdGguUEkgKiAyO1xuICAgICAgY29uc3QgcHggPSBNYXRoLmNvcyhhKSAqIDE4NjtcbiAgICAgIGNvbnN0IHB5ID0gTWF0aC5zaW4oYSkgKiAxODY7XG4gICAgICBpZiAoayA9PT0gMCkgY3R4Lm1vdmVUbyhweCwgcHkpO1xuICAgICAgZWxzZSBjdHgubGluZVRvKHB4LCBweSk7XG4gICAgfVxuICAgIGN0eC5jbG9zZVBhdGgoKTtcbiAgICBjdHguc3Ryb2tlKCk7XG4gIH1cblxuICBjb25zdCB0ZXggPSBuZXcgVEhSRUUuQ2FudmFzVGV4dHVyZShjYW52YXMpO1xuICB0ZXguY29sb3JTcGFjZSA9IFRIUkVFLlNSR0JDb2xvclNwYWNlO1xuICB0ZXguYW5pc290cm9weSA9IDQ7XG4gIHJldHVybiB0ZXg7XG59XG5cbmV4cG9ydCBmdW5jdGlvbiBjcmVhdGVSYWRpYWxHbG93VGV4dHVyZShpbm5lckhleDogc3RyaW5nLCBvdXRlckhleDogc3RyaW5nKTogVEhSRUUuQ2FudmFzVGV4dHVyZSB7XG4gIGNvbnN0IHNpemUgPSAyNTY7XG4gIGNvbnN0IGNhbnZhcyA9IGRvY3VtZW50LmNyZWF0ZUVsZW1lbnQoJ2NhbnZhcycpO1xuICBjYW52YXMud2lkdGggPSBzaXplO1xuICBjYW52YXMuaGVpZ2h0ID0gc2l6ZTtcbiAgY29uc3QgY3R4ID0gY2FudmFzLmdldENvbnRleHQoJzJkJykhO1xuICBjb25zdCBncmFkID0gY3R4LmNyZWF0ZVJhZGlhbEdyYWRpZW50KHNpemUgLyAyLCBzaXplIC8gMiwgNCwgc2l6ZSAvIDIsIHNpemUgLyAyLCBzaXplIC8gMik7XG4gIGdyYWQuYWRkQ29sb3JTdG9wKDAsIGlubmVySGV4KTtcbiAgZ3JhZC5hZGRDb2xvclN0b3AoMC4zOCwgb3V0ZXJIZXgpO1xuICBncmFkLmFkZENvbG9yU3RvcCgxLCAncmdiYSgwLDAsMCwwKScpO1xuICBjdHguZmlsbFN0eWxlID0gZ3JhZDtcbiAgY3R4LmZpbGxSZWN0KDAsIDAsIHNpemUsIHNpemUpO1xuICBjb25zdCB0ZXggPSBuZXcgVEhSRUUuQ2FudmFzVGV4dHVyZShjYW52YXMpO1xuICB0ZXguY29sb3JTcGFjZSA9IFRIUkVFLlNSR0JDb2xvclNwYWNlO1xuICByZXR1cm4gdGV4O1xufVxuXG5leHBvcnQgZnVuY3Rpb24gZW5oYW5jZVJlbGljVmlzdWFscyhwcm9wTmFtZTogc3RyaW5nLCByZWxpY0dyb3VwOiBUSFJFRS5Hcm91cCk6IFJlbGljVmlzdWFsRXh0cmFzIHtcbiAgbGV0IGxpZ2h0Q29sb3IgPSAweGZmY2Y2ZTtcbiAgbGV0IGJhc2VDb2xvciA9IG5ldyBUSFJFRS5Db2xvcigweGZmY2Y2ZSk7XG4gIGxldCBvcmJpdEdyb3VwOiBUSFJFRS5PYmplY3QzRCB8IHVuZGVmaW5lZDtcbiAgbGV0IHB1bHNlTWF0OiBUSFJFRS5TcHJpdGVNYXRlcmlhbCB8IHVuZGVmaW5lZDtcblxuICByZWxpY0dyb3VwLnRyYXZlcnNlKChvYmopID0+IHtcbiAgICBpZiAoIShvYmogaW5zdGFuY2VvZiBUSFJFRS5NZXNoKSkgcmV0dXJuO1xuICAgIGNvbnN0IG1hdCA9IG9iai5tYXRlcmlhbDtcbiAgICBpZiAoIShtYXQgaW5zdGFuY2VvZiBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCkpIHJldHVybjtcbiAgICBjb25zdCBuYW1lID0gbWF0Lm5hbWUudG9Mb3dlckNhc2UoKTtcblxuICAgIGlmIChwcm9wTmFtZSA9PT0gJ3JlbGljX2hvdXJnbGFzcycpIHtcbiAgICAgIGxpZ2h0Q29sb3IgPSAweGZmYmQ0ODtcbiAgICAgIGJhc2VDb2xvci5zZXRIZXgoMHhmZmM5NWMpO1xuICAgICAgaWYgKG5hbWUuaW5jbHVkZXMoJ29ic2lkaWFuJykpIHtcbiAgICAgICAgbWF0LmNvbG9yLnNldEhleCgweDE2MTQyNCk7XG4gICAgICAgIG1hdC5yb3VnaG5lc3MgPSAwLjE0O1xuICAgICAgICBtYXQubWV0YWxuZXNzID0gMC4zNjtcbiAgICAgICAgbWF0LmVtaXNzaXZlLnNldEhleCgweDIyMTQ0NCk7XG4gICAgICAgIG1hdC5lbWlzc2l2ZUludGVuc2l0eSA9IDAuMjU7XG4gICAgICB9IGVsc2UgaWYgKG5hbWUuaW5jbHVkZXMoJ2JyYXNzJykpIHtcbiAgICAgICAgbWF0LmNvbG9yLnNldEhleCgweGU4YmQ2MCk7XG4gICAgICAgIG1hdC5yb3VnaG5lc3MgPSAwLjI0O1xuICAgICAgICBtYXQubWV0YWxuZXNzID0gMC44ODtcbiAgICAgICAgbWF0LmVtaXNzaXZlLnNldEhleCgweDNhMjYwNik7XG4gICAgICAgIG1hdC5lbWlzc2l2ZUludGVuc2l0eSA9IDAuMTg7XG4gICAgICB9IGVsc2UgaWYgKG5hbWUuaW5jbHVkZXMoJ2dsYXNzJykpIHtcbiAgICAgICAgbWF0LmNvbG9yLnNldEhleCgweGNiZThmZik7XG4gICAgICAgIG1hdC50cmFuc3BhcmVudCA9IHRydWU7XG4gICAgICAgIG1hdC5vcGFjaXR5ID0gMC4yODtcbiAgICAgICAgbWF0LnJvdWdobmVzcyA9IDAuMDg7XG4gICAgICAgIG1hdC5tZXRhbG5lc3MgPSAwLjEyO1xuICAgICAgfSBlbHNlIGlmIChuYW1lLmluY2x1ZGVzKCdzYW5kJykpIHtcbiAgICAgICAgbWF0LmNvbG9yLnNldEhleCgweGZmZTA3NCk7XG4gICAgICAgIG1hdC5lbWlzc2l2ZS5zZXRIZXgoMHhmZmI4MzApO1xuICAgICAgICBtYXQuZW1pc3NpdmVJbnRlbnNpdHkgPSAxLjI1O1xuICAgICAgfVxuICAgIH0gZWxzZSBpZiAocHJvcE5hbWUgPT09ICdyZWxpY19yYXZlbl9za3VsbCcpIHtcbiAgICAgIGxpZ2h0Q29sb3IgPSAweDRiZWVmZjtcbiAgICAgIGJhc2VDb2xvci5zZXRIZXgoMHg1MmYyZmYpO1xuICAgICAgaWYgKG5hbWUuaW5jbHVkZXMoJ2JvbmUnKSkge1xuICAgICAgICBtYXQuY29sb3Iuc2V0SGV4KDB4ZWRlMmNiKTtcbiAgICAgICAgbWF0LnJvdWdobmVzcyA9IDAuNDg7XG4gICAgICAgIG1hdC5lbWlzc2l2ZS5zZXRIZXgoMHgxZTMyNTIpO1xuICAgICAgICBtYXQuZW1pc3NpdmVJbnRlbnNpdHkgPSAwLjMwO1xuICAgICAgfSBlbHNlIGlmIChuYW1lLmluY2x1ZGVzKCdicmFzcycpKSB7XG4gICAgICAgIG1hdC5jb2xvci5zZXRIZXgoMHhkY2IwNTQpO1xuICAgICAgICBtYXQucm91Z2huZXNzID0gMC4yODtcbiAgICAgICAgbWF0Lm1ldGFsbmVzcyA9IDAuODU7XG4gICAgICB9IGVsc2UgaWYgKG5hbWUuaW5jbHVkZXMoJ3NwZWN0cmFsJykgfHwgbmFtZS5pbmNsdWRlcygnZXllJykpIHtcbiAgICAgICAgaWYgKCFuYW1lLmluY2x1ZGVzKCdob2xsb3cnKSkge1xuICAgICAgICAgIG1hdC5jb2xvci5zZXRIZXgoMHg3MGZmZmYpO1xuICAgICAgICAgIG1hdC5lbWlzc2l2ZS5zZXRIZXgoMHgyY2U4ZmYpO1xuICAgICAgICAgIG1hdC5lbWlzc2l2ZUludGVuc2l0eSA9IDEuOTU7XG4gICAgICAgIH1cbiAgICAgIH1cbiAgICB9IGVsc2UgaWYgKHByb3BOYW1lID09PSAncmVsaWNfc3BlY3RyYWxfbGFudGVybicpIHtcbiAgICAgIGxpZ2h0Q29sb3IgPSAweDNlZmZjMjtcbiAgICAgIGJhc2VDb2xvci5zZXRIZXgoMHg0NWZmY2IpO1xuICAgICAgaWYgKG5hbWUuaW5jbHVkZXMoJ2lyb24nKSkge1xuICAgICAgICBtYXQuY29sb3Iuc2V0SGV4KDB4MjgzMjNlKTtcbiAgICAgICAgbWF0LnJvdWdobmVzcyA9IDAuMzQ7XG4gICAgICAgIG1hdC5tZXRhbG5lc3MgPSAwLjg0O1xuICAgICAgICBtYXQuZW1pc3NpdmUuc2V0SGV4KDB4MGIyNjI0KTtcbiAgICAgICAgbWF0LmVtaXNzaXZlSW50ZW5zaXR5ID0gMC4yMjtcbiAgICAgIH0gZWxzZSBpZiAobmFtZS5pbmNsdWRlcygnZ2xhc3MnKSkge1xuICAgICAgICBtYXQuY29sb3Iuc2V0SGV4KDB4ODhmZmUyKTtcbiAgICAgICAgbWF0LnRyYW5zcGFyZW50ID0gdHJ1ZTtcbiAgICAgICAgbWF0Lm9wYWNpdHkgPSAwLjMwO1xuICAgICAgICBtYXQuZW1pc3NpdmUuc2V0SGV4KDB4MTQ4YzcwKTtcbiAgICAgICAgbWF0LmVtaXNzaXZlSW50ZW5zaXR5ID0gMC40MjtcbiAgICAgIH0gZWxzZSBpZiAobmFtZS5pbmNsdWRlcygnd2lzcCcpKSB7XG4gICAgICAgIG1hdC5jb2xvci5zZXRIZXgoMHg4MGZmZTgpO1xuICAgICAgICBtYXQuZW1pc3NpdmUuc2V0SGV4KDB4MmVmZmI4KTtcbiAgICAgICAgbWF0LmVtaXNzaXZlSW50ZW5zaXR5ID0gMS41NTtcbiAgICAgIH1cbiAgICB9IGVsc2UgaWYgKHByb3BOYW1lID09PSAncmVsaWNfcGhpbG9zb3BoZXJfY3J5c3RhbCcpIHtcbiAgICAgIGxpZ2h0Q29sb3IgPSAweGZmNWNlMDtcbiAgICAgIGJhc2VDb2xvci5zZXRIZXgoMHhmZjY2ZTUpO1xuICAgICAgaWYgKG5hbWUuaW5jbHVkZXMoJ2NyYWRsZScpIHx8IG5hbWUuaW5jbHVkZXMoJ2JyYXNzJykpIHtcbiAgICAgICAgbWF0LmNvbG9yLnNldEhleCgweGViYzA2Mik7XG4gICAgICAgIG1hdC5yb3VnaG5lc3MgPSAwLjI0O1xuICAgICAgICBtYXQubWV0YWxuZXNzID0gMC44ODtcbiAgICAgICAgbWF0LmVtaXNzaXZlLnNldEhleCgweDRhMjA0MCk7XG4gICAgICAgIG1hdC5lbWlzc2l2ZUludGVuc2l0eSA9IDAuMjA7XG4gICAgICB9IGVsc2UgaWYgKG5hbWUuaW5jbHVkZXMoJ2NyeXN0YWwnKSkge1xuICAgICAgICBtYXQuY29sb3Iuc2V0SGV4KDB4ZmY2ZWQ0KTtcbiAgICAgICAgbWF0LmVtaXNzaXZlLnNldEhleCgweGUwMjhmZik7XG4gICAgICAgIG1hdC5lbWlzc2l2ZUludGVuc2l0eSA9IDEuNDA7XG4gICAgICAgIG1hdC5yb3VnaG5lc3MgPSAwLjA4O1xuICAgICAgICBtYXQubWV0YWxuZXNzID0gMC4yMjtcbiAgICAgIH1cbiAgICB9XG4gICAgbWF0Lm5lZWRzVXBkYXRlID0gdHJ1ZTtcbiAgfSk7XG5cbiAgLy8gQWRkIHN1YnRsZSBsdW1pbm91cyBhdXJhIHNwcml0ZSBhbmQvb3Igb3JiaXRpbmcgYXJjYW5lIGFjY2VudCByaW5nXG4gIGNvbnN0IGdsb3dUZXggPSBjcmVhdGVSYWRpYWxHbG93VGV4dHVyZShcbiAgICBwcm9wTmFtZSA9PT0gJ3JlbGljX2hvdXJnbGFzcydcbiAgICAgID8gJ3JnYmEoMjU1LDIxNSwxMTAsMC42NSknXG4gICAgICA6IHByb3BOYW1lID09PSAncmVsaWNfcmF2ZW5fc2t1bGwnXG4gICAgICAgID8gJ3JnYmEoMTEwLDI0OCwyNTUsMC43MiknXG4gICAgICAgIDogcHJvcE5hbWUgPT09ICdyZWxpY19zcGVjdHJhbF9sYW50ZXJuJ1xuICAgICAgICAgID8gJ3JnYmEoOTUsMjU1LDIwNSwwLjcwKSdcbiAgICAgICAgICA6ICdyZ2JhKDI1NSwxMjAsMjM1LDAuNzUpJyxcbiAgICAncmdiYSgxMjAsODAsMjU1LDAuMTYpJ1xuICApO1xuICBwdWxzZU1hdCA9IG5ldyBUSFJFRS5TcHJpdGVNYXRlcmlhbCh7XG4gICAgbWFwOiBnbG93VGV4LFxuICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgIG9wYWNpdHk6IDAuNDUsXG4gICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gIH0pO1xuICBjb25zdCBzcHJpdGUgPSBuZXcgVEhSRUUuU3ByaXRlKHB1bHNlTWF0KTtcbiAgc3ByaXRlLnBvc2l0aW9uLnNldCgwLCAwLjE0LCAwKTtcbiAgc3ByaXRlLnNjYWxlLnNldCgwLjQyLCAwLjQyLCAwLjQyKTtcbiAgcmVsaWNHcm91cC5hZGQoc3ByaXRlKTtcblxuICBpZiAocHJvcE5hbWUgPT09ICdyZWxpY19waGlsb3NvcGhlcl9jcnlzdGFsJyB8fCBwcm9wTmFtZSA9PT0gJ3JlbGljX2hvdXJnbGFzcycpIHtcbiAgICBjb25zdCByaW5nR2VvID0gbmV3IFRIUkVFLlRvcnVzR2VvbWV0cnkoMC4xNDUsIDAuMDA1LCA4LCAzMik7XG4gICAgY29uc3QgcmluZ01hdCA9IG5ldyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogcHJvcE5hbWUgPT09ICdyZWxpY19ob3VyZ2xhc3MnID8gMHhmZmQyNjggOiAweGZmODJlYSxcbiAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgb3BhY2l0eTogMC43MixcbiAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgfSk7XG4gICAgY29uc3QgcmluZyA9IG5ldyBUSFJFRS5NZXNoKHJpbmdHZW8sIHJpbmdNYXQpO1xuICAgIHJpbmcucG9zaXRpb24uc2V0KDAsIDAuMTQsIDApO1xuICAgIHJpbmcucm90YXRpb24ueCA9IE1hdGguUEkgLyAyLjQ7XG4gICAgcmVsaWNHcm91cC5hZGQocmluZyk7XG4gICAgb3JiaXRHcm91cCA9IHJpbmc7XG4gIH1cblxuICBjb25zdCBsaWdodCA9IG5ldyBUSFJFRS5Qb2ludExpZ2h0KGxpZ2h0Q29sb3IsIDAsIDIuNiwgMS44KTtcbiAgbGlnaHQucG9zaXRpb24uc2V0KDAsIDAuMjIsIDAuMDYpO1xuICBsaWdodC52aXNpYmxlID0gZmFsc2U7XG4gIHJlbGljR3JvdXAuYWRkKGxpZ2h0KTtcblxuICByZXR1cm4geyBsaWdodCwgb3JiaXRHcm91cCwgcHVsc2VNYXQsIGJhc2VDb2xvciB9O1xufVxuIiwgImltcG9ydCB7IFNhbmN0dW1TY2VuZSB9IGZyb20gJy4vc2NlbmUvU2FuY3R1bVNjZW5lJztcbmltcG9ydCB0eXBlIHsgR2FtZUhhbmRsZSwgUGhhc2VNb2RlIH0gZnJvbSAnLi90eXBlcyc7XG5cbmFzeW5jIGZ1bmN0aW9uIGJvb3RzdHJhcCgpOiBQcm9taXNlPHZvaWQ+IHtcbiAgY29uc3QgY2FudmFzID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ3NhbmN0dW0tY2FudmFzJykgYXMgSFRNTENhbnZhc0VsZW1lbnQgfCBudWxsO1xuICBpZiAoIWNhbnZhcykge1xuICAgIHRocm93IG5ldyBFcnJvcignTWlzc2luZyAjc2FuY3R1bS1jYW52YXMgZWxlbWVudCcpO1xuICB9XG5cbiAgY29uc3Qgc2FuY3R1bSA9IG5ldyBTYW5jdHVtU2NlbmUoY2FudmFzKTtcbiAgYXdhaXQgc2FuY3R1bS5pbml0KCk7XG5cbiAgY29uc3QgaGFuZGxlOiBHYW1lSGFuZGxlID0ge1xuICAgIGdldCBzdGF0ZSgpIHtcbiAgICAgIHJldHVybiBzYW5jdHVtLmdldFN0YXRlKCk7XG4gICAgfSxcbiAgICBzaW0oc2Vjb25kczogbnVtYmVyKSB7XG4gICAgICBzYW5jdHVtLnNpbShzZWNvbmRzKTtcbiAgICB9LFxuICAgIHBhdXNlKCkge1xuICAgICAgc2FuY3R1bS5wYXVzZSgpO1xuICAgIH0sXG4gICAgcmVzdW1lKCkge1xuICAgICAgc2FuY3R1bS5yZXN1bWUoKTtcbiAgICB9LFxuICAgIHNldENhbmRsZXNMaXQoY291bnQ6IG51bWJlcikge1xuICAgICAgc2FuY3R1bS5zZXRDYW5kbGVzTGl0KGNvdW50KTtcbiAgICB9LFxuICAgIHNldFBoYXNlKHBoYXNlOiBQaGFzZU1vZGUpIHtcbiAgICAgIHNhbmN0dW0uc2V0UGhhc2UocGhhc2UpO1xuICAgIH0sXG4gICAgc2V0UmVsaWNzVW5sb2NrZWQoY291bnQ6IG51bWJlcikge1xuICAgICAgc2FuY3R1bS5zZXRSZWxpY3NVbmxvY2tlZChjb3VudCk7XG4gICAgfSxcbiAgICBzcGF3bldyYWl0aCgpIHtcbiAgICAgIHNhbmN0dW0uc3Bhd25XcmFpdGgoKTtcbiAgICB9LFxuICAgIGNsaWNrUHJvcChwcm9wTmFtZTogc3RyaW5nKSB7XG4gICAgICByZXR1cm4gc2FuY3R1bS5jbGlja1Byb3AocHJvcE5hbWUpO1xuICAgIH0sXG4gICAgYmFuaXNoTmVhcmVzdFdyYWl0aCgpIHtcbiAgICAgIHJldHVybiBzYW5jdHVtLmJhbmlzaE5lYXJlc3RXcmFpdGgoKTtcbiAgICB9LFxuICB9O1xuXG4gIHdpbmRvdy5nYW1lID0gaGFuZGxlO1xufVxuXG52b2lkIGJvb3RzdHJhcCgpLmNhdGNoKChlcnIpID0+IHtcbiAgY29uc29sZS5lcnJvcignW05vY3R1cm5lIFNhbmN0dW1dIEJvb3RzdHJhcCBmYWlsZWQ6JywgZXJyKTtcbn0pO1xuIl0sCiAgIm1hcHBpbmdzIjogIjtBQUFBLFlBQVlBLFlBQVc7QUFDdkIsU0FBUyxxQkFBcUI7QUFDOUIsU0FBUyxrQkFBa0I7QUFDM0IsU0FBUyxzQkFBc0I7QUFDL0IsU0FBUyxrQkFBa0I7QUFDM0IsU0FBUyx1QkFBdUI7QUFDaEMsU0FBUyxrQkFBa0I7OztBQ0wzQixTQUFTLFFBQUFDLGFBQVk7OztBQ09kLElBQU0sU0FBUztBQVNmLElBQU0sVUFBVTtBQVdoQixJQUFNLE1BQU07QUFvQlosSUFBTSxZQUFZO0FBYWxCLElBQU0sMkJBQTJCO0FBQ2pDLElBQU0saUJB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LE1BQUksQ0FBQyxRQUFRO0FBQ1gsVUFBTSxJQUFJLE1BQU0saUNBQWlDO0FBQUEsRUFDbkQ7QUFFQSxRQUFNLFVBQVUsSUFBSSxhQUFhLE1BQU07QUFDdkMsUUFBTSxRQUFRLEtBQUs7QUFFbkIsUUFBTSxTQUFxQjtBQUFBLElBQ3pCLElBQUksUUFBUTtBQUNWLGFBQU8sUUFBUSxTQUFTO0FBQUEsSUFDMUI7QUFBQSxJQUNBLElBQUksU0FBaUI7QUFDbkIsY0FBUSxJQUFJLE9BQU87QUFBQSxJQUNyQjtBQUFBLElBQ0EsUUFBUTtBQUNOLGNBQVEsTUFBTTtBQUFBLElBQ2hCO0FBQUEsSUFDQSxTQUFTO0FBQ1AsY0FBUSxPQUFPO0FBQUEsSUFDakI7QUFBQSxJQUNBLGNBQWMsT0FBZTtBQUMzQixjQUFRLGNBQWMsS0FBSztBQUFBLElBQzdCO0FBQUEsSUFDQSxTQUFTLE9BQWtCO0FBQ3pCLGNBQVEsU0FBUyxLQUFLO0FBQUEsSUFDeEI7QUFBQSxJQUNBLGtCQUFrQixPQUFlO0FBQy9CLGNBQVEsa0JBQWtCLEtBQUs7QUFBQSxJQUNqQztBQUFBLElBQ0EsY0FBYztBQUNaLGNBQVEsWUFBWTtBQUFBLElBQ3RCO0FBQUEsSUFDQSxVQUFVLFVBQWtCO0FBQzFCLGFBQU8sUUFBUSxVQUFVLFFBQVE7QUFBQSxJQUNuQztBQUFBLElBQ0Esc0JBQXNCO0FBQ3BCLGFBQU8sUUFBUSxvQkFBb0I7QUFBQSxJQUNyQztBQUFBLEVBQ0Y7QUFFQSxTQUFPLE9BQU87QUFDaEI7QUFFQSxLQUFLLFVBQVUsRUFBRSxNQUFNLENBQUMsUUFBUTtBQUM5QixVQUFRLE1BQU0sd0NBQXdDLEdBQUc7QUFDM0QsQ0FBQzsiLAogICJuYW1lcyI6IFsiVEhSRUUiLCAiQm94MyIsICJvZmZzZXQiLCAiY291bnQiLCAibm9kZUluZGV4MzIiLCAidWludDE2QXJyYXkiLCAidWludDMyQXJyYXkiLCAibm9kZUluZGV4MTYiLCAidGVtcCIsICJCb3gzIiwgIkJveDMiLCAiQm94MyIsICJCb3gzIiwgIkJveDMiLCAiQnVmZmVyQXR0cmlidXRlIiwgIlZlY3RvcjMiLCAiTWF0cml4NCIsICJWZWN0b3IzIiwgIk1hdHJpeDQiLCAiTGluZTMiLCAiVmVjdG9yMyIsICJWZWN0b3IyIiwgIkxpbmUzIiwgIlBsYW5lIiwgIlZlY3RvcjMiLCAiY2xvc2VzdFBvaW50TGluZVRvTGluZSIsICJ0ZW1wMSIsICJ0ZW1wMiIsICJjbG9zZXN0UG9pbnRzU2VnbWVudFRvU2VnbWVudCIsICJzcGhlcmVJbnRlcnNlY3RUcmlhbmdsZSIsICJ0cmlhbmdsZSIsICJWZWN0b3IzIiwgIlBsYW5lIiwgIkxpbmUzIiwgIlZlY3RvcjIiLCAidHJpYW5nbGUiLCAiVmVjdG9yMyIsICJNYXRyaXg0IiwgInRyaWFuZ2xlIiwgImNsb3Nlc3RQb2ludFRvUG9pbnQiLCAiTGluZTMiLCAiVmVjdG9yMyIsICJWZWN0b3IzIiwgIlZlY3RvcjIiLCAiVHJpYW5nbGUiLCAiVmVjdG9yMiIsICJWZWN0b3IzIiwgIlRyaWFuZ2xlIiwgInRyaWFuZ2xlIiwgIl90cmF2ZXJzZSIsICJieXRlT2Zmc2V0IiwgInRyaWFuZ2xlIiwgIkJveDMiLCAiTWF0cml4NCIsICJCb3gzIiwgIk1hdHJpeDQiLCAiTWF0cml4NCIsICJWZWN0b3IzIiwgIk1hdHJpeDQiLCAib2JiIiwgIm9iYjIiLCAidGVtcDEiLCAiVmVjdG9yMyIsICJ0cmlhbmdsZSIsICJ0cmlhbmdsZTIiLCAiX3RyYXZlcnNlIiwgImJ5dGVPZmZzZXQiLCAiX3JheWNhc3QiLCAiX3h5ekZpZWxkcyIsICJfcmF5Y2FzdEZpcnN0IiwgIkJveDMiLCAiTWF0cml4NCIsICJib3VuZGluZ0JveCIsICJCb3gzIiwgInRyaWFuZ2xlIiwgInRyaWFuZ2xlMiIsICJpbnZlcnRlZE1hdCIsICJNYXRyaXg0IiwgIm9iYiIsICJvYmIyIiwgIl9pbnRlcnNlY3RzR2VvbWV0cnkiLCAiTWF0cml4NCIsICJWZWN0b3IzIiwgInRlbXBNYXRyaXgiLCAiTWF0cml4NCIsICJvYmIiLCAib2JiMiIsICJ0ZW1wMSIsICJWZWN0b3IzIiwgInRlbXAyIiwgInRlbXAzIiwgInRlbXA0IiwgInRyaWFuZ2xlIiwgInRyaWFuZ2xlMiIsICJWZWN0b3IzIiwgIk1hdHJpeDQiLCAiQnVmZmVyQXR0cmlidXRlIiwgInJvb3RzIiwgInRyaWFuZ2xlIiwgInRyaWFuZ2xlMiIsICJib3giLCAiUkVWSVNJT04iLCAiUkVWSVNJT04iLCAibCIsICJUSFJFRSIsICJyeCIsICJyeSJdCn0K
