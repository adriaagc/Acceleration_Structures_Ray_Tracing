#include "bvh.h"

#include <algorithm>
#include <limits>

namespace {

    // Vector3D has no operator[], so index a component by axis (0=x,1=y,2=z).
    inline double axisVal(const Vector3D& v, int a) {
        return (a == 0) ? v.x : (a == 1 ? v.y : v.z);
    }

    // Surface area of an AABB. Used by the SAH cost model.
    // An "empty" box (min > max) returns 0.
    inline double surfaceArea(const AABB& b) {
        Vector3D d = b.max - b.min;
        if (d.x < 0 || d.y < 0 || d.z < 0) return 0.0;
        return 2.0 * (d.x * d.y + d.y * d.z + d.z * d.x);
    }

    // Number of buckets used by the binned SAH.
    constexpr int kNumBins = 12;

    // Fast ray/AABB slab test for traversal.
    //
    // The expensive part of a box test is the division (bmin-o)/dir. Here the
    // caller precomputes invD = 1/dir ONCE per ray, so each node costs only
    // multiplies + min/max. tMin/tMax come in as the ray's [minT, maxT]; since
    // maxT shrinks every time we find a closer hit, boxes beyond the current
    // best hit are rejected for free.
    //
    // For an axis-aligned ray (dir == 0 on some axis) invD is +/-inf and the
    // slab term is +/-inf; the only degenerate case is the ray lying exactly in
    // a face plane (0*inf = NaN), which min/max simply ignore -> treated as a
    // miss on that rare boundary. Good enough for a renderer.
    inline bool slabHit(const AABB& b, const Vector3D& o, const Vector3D& invD,
                        double tMin, double tMax) {
        double t1 = (b.min.x - o.x) * invD.x, t2 = (b.max.x - o.x) * invD.x;
        tMin = std::max(tMin, std::min(t1, t2));
        tMax = std::min(tMax, std::max(t1, t2));
        t1 = (b.min.y - o.y) * invD.y;  t2 = (b.max.y - o.y) * invD.y;
        tMin = std::max(tMin, std::min(t1, t2));
        tMax = std::min(tMax, std::max(t1, t2));
        t1 = (b.min.z - o.z) * invD.z;  t2 = (b.max.z - o.z) * invD.z;
        tMin = std::max(tMin, std::min(t1, t2));
        tMax = std::min(tMax, std::max(t1, t2));
        return tMax >= tMin;
    }

}

void BVH::build(const std::vector<Shape*>& shapes, int maxLeafSize) {
    nodes.clear();
    orderedPrims.clear();
    unboundedShapes.clear();
    numLeaves = 0;
    treeDepth = 0;
    maxLeaf   = std::max(1, maxLeafSize);

    // 1. Split finite vs. infinite shapes and precompute box + centroid.
    std::vector<PrimRef> refs;
    refs.reserve(shapes.size());
    for (Shape* s : shapes) {
        AABB box;
        if (s->getBoundingBox(box)) {
            PrimRef ref;
            ref.box       = box;
            ref.centroid  = (box.min + box.max) * 0.5;
            ref.shapeIndex = (int)refs.size();   // temporary; fixed up below
            // We store the Shape* directly in the ref via a parallel vector:
            refs.push_back(ref);
            orderedPrims.push_back(s);           // provisional order
        } else {
            unboundedShapes.push_back(s);        // InfinitePlan: no finite box
        }
    }

    if (refs.empty()) return;  // nothing to build a tree over

    // refs[i].shapeIndex currently indexes orderedPrims. We'll shuffle refs
    // during the build, then rebuild orderedPrims from the final ref order so
    // that each leaf's primitives sit contiguously in orderedPrims.
    nodes.reserve(refs.size() * 2);
    buildRecursive(refs, 0, (int)refs.size(), 0);

    // 2. Reorder the primitive pointers to match the (now partitioned) refs.
    std::vector<Shape*> reordered;
    reordered.reserve(refs.size());
    for (const PrimRef& r : refs)
        reordered.push_back(orderedPrims[r.shapeIndex]);
    orderedPrims.swap(reordered);
}

int BVH::buildRecursive(std::vector<PrimRef>& refs, int start, int end, int depth) {
    treeDepth = std::max(treeDepth, depth);

    // Reserve this node's slot now (children get later indices).
    int nodeIdx = (int)nodes.size();
    nodes.push_back(Node());

    // Bounds of all primitives in this range + bounds of their centroids.
    AABB nodeBounds, centroidBounds;
    for (int i = start; i < end; ++i) {
        nodeBounds.expand(refs[i].box);
        centroidBounds.expand(refs[i].centroid);
    }
    nodes[nodeIdx].bounds = nodeBounds;

    int nPrims = end - start;

    // Helper to turn this node into a leaf.
    auto makeLeaf = [&]() -> int {
        nodes[nodeIdx].left  = start;   // start index into orderedPrims
        nodes[nodeIdx].count = nPrims;  // >0 marks a leaf
        ++numLeaves;
        return nodeIdx;
    };

    // Stop subdividing once the range is small enough.
    if (nPrims <= maxLeaf)
        return makeLeaf();

    // Split along the axis where the centroids are most spread out.
    int axis = 0;
    Vector3D cext = centroidBounds.max - centroidBounds.min;
    if (cext.y > cext.x) axis = 1;
    if (cext.z > axisVal(cext, axis)) axis = 2;

    double cbMin = axisVal(centroidBounds.min, axis);
    double cbMax = axisVal(centroidBounds.max, axis);

    // All centroids coincide on this axis -> can't separate them; make a leaf.
    if (cbMax - cbMin < 1e-12)
        return makeLeaf();

    // ---- Binned Surface Area Heuristic (SAH) ----
    struct Bin { AABB bounds; int count = 0; };
    Bin bins[kNumBins];

    double scale = kNumBins / (cbMax - cbMin);
    for (int i = start; i < end; ++i) {
        int b = (int)((axisVal(refs[i].centroid, axis) - cbMin) * scale);
        b = std::clamp(b, 0, kNumBins - 1);
        bins[b].count++;
        bins[b].bounds.expand(refs[i].box);
    }

    // Cost of splitting AFTER bin i (i.e. bins [0..i] | [i+1..end]).
    // Sweep left->right and right->left accumulating box + count.
    double cost[kNumBins - 1];
    AABB leftBox;  int leftCount = 0;
    double leftArea[kNumBins - 1];
    int    leftCnt [kNumBins - 1];
    for (int i = 0; i < kNumBins - 1; ++i) {
        leftBox.expand(bins[i].bounds);
        leftCount += bins[i].count;
        leftArea[i] = surfaceArea(leftBox);
        leftCnt [i] = leftCount;
    }
    AABB rightBox; int rightCount = 0;
    for (int i = kNumBins - 2; i >= 0; --i) {
        rightBox.expand(bins[i + 1].bounds);
        rightCount += bins[i + 1].count;
        // SAH: traversal cost + (A_L*N_L + A_R*N_R) / A_node
        cost[i] = 0.125 +
            (leftArea[i] * leftCnt[i] + surfaceArea(rightBox) * rightCount) /
            std::max(surfaceArea(nodeBounds), 1e-12);
    }

    // Pick the cheapest split plane.
    int    bestSplit = -1;
    double bestCost  = std::numeric_limits<double>::infinity();
    for (int i = 0; i < kNumBins - 1; ++i) {
        if (cost[i] < bestCost) { bestCost = cost[i]; bestSplit = i; }
    }

    // We always split here (we only reach this point when nPrims > maxLeaf):
    // the SAH above is used to choose the BEST split PLANE, not whether to
    // split at all. This keeps leaves small (<= maxLeaf) and performs well.
    //
    // Optional "SAH stop" variant: make a leaf when splitting is pure overhead,
    //   double leafCost = (double)nPrims;              // cost of one fat leaf
    //   if (bestCost >= leafCost && nPrims <= HARD_CAP) return makeLeaf();
    // It helps on real meshes but HURTS on uniformly scattered geometry (where
    // sibling boxes overlap, so the SAH almost always says "don't split").

    // Partition refs so that everything in bins [0..bestSplit] comes first.
    double splitPos = cbMin + (bestSplit + 1) / scale;
    PrimRef* midPtr = std::partition(
        refs.data() + start, refs.data() + end,
        [&](const PrimRef& p) {
            return axisVal(p.centroid, axis) < splitPos;
        });
    int mid = (int)(midPtr - refs.data());

    // Safety net: if the partition put everything on one side (ties / FP edge
    // cases), fall back to an equal-count median split so we still make progress.
    if (mid == start || mid == end) {
        mid = start + nPrims / 2;
        std::nth_element(
            refs.data() + start, refs.data() + mid, refs.data() + end,
            [&](const PrimRef& a, const PrimRef& b) {
                return axisVal(a.centroid, axis) < axisVal(b.centroid, axis);
            });
    }

    // Recurse. Note: nodes may reallocate, so index via nodeIdx afterwards.
    int leftChild  = buildRecursive(refs, start, mid, depth + 1);
    int rightChild = buildRecursive(refs, mid,   end, depth + 1);

    nodes[nodeIdx].left  = leftChild;
    nodes[nodeIdx].right = rightChild;
    nodes[nodeIdx].count = 0;        // 0 marks an interior node
    nodes[nodeIdx].axis  = axis;
    return nodeIdx;
}

bool BVH::getClosestIntersection(const Ray& r, Intersection& its) const {
    bool hit = false;

    // Infinite shapes (walls) have no finite box -> always test them.
    for (Shape* s : unboundedShapes) {
        if (s->rayIntersect(r, its)) hit = true;  // rayIntersect tightens r.maxT
    }

    if (nodes.empty()) return hit;

    // Precompute 1/dir once for the fast slab test.
    const Vector3D invD(1.0 / r.d.x, 1.0 / r.d.y, 1.0 / r.d.z);

    // Manual stack of node indices (avoids recursion in the hot path).
    int stack[128];
    int sp = 0;
    stack[sp++] = 0;  // root

    while (sp > 0) {
        const Node& node = nodes[stack[--sp]];

        // Skip if the ray misses the box within [minT, maxT]. r.maxT shrinks as
        // we find closer hits, so boxes beyond the current best are culled here.
        if (!slabHit(node.bounds, r.o, invD, r.minT, r.maxT)) continue;

        if (node.isLeaf()) {
            for (int i = 0; i < node.count; ++i) {
                Shape* s = orderedPrims[node.left + i];
                if (s->rayIntersect(r, its)) hit = true;  // tightens r.maxT
            }
        } else {
            // Visit the nearer child first: a hit there shrinks maxT and often
            // lets AABB::intersect reject the far child when we pop it.
            // LIFO stack -> push the FAR child first.
            if (axisVal(r.d, node.axis) < 0.0) {
                stack[sp++] = node.left;   // far
                stack[sp++] = node.right;  // near (popped first)
            } else {
                stack[sp++] = node.right;  // far
                stack[sp++] = node.left;   // near (popped first)
            }
        }
    }
    return hit;
}

bool BVH::hasIntersection(const Ray& r) const {
    // Any blocker occludes -> no ordering needed, return on first hit.
    for (Shape* s : unboundedShapes) {
        if (s->rayIntersectP(r)) return true;
    }

    if (nodes.empty()) return false;

    const Vector3D invD(1.0 / r.d.x, 1.0 / r.d.y, 1.0 / r.d.z);

    int stack[128];
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        const Node& node = nodes[stack[--sp]];

        if (!slabHit(node.bounds, r.o, invD, r.minT, r.maxT)) continue;

        if (node.isLeaf()) {
            for (int i = 0; i < node.count; ++i) {
                if (orderedPrims[node.left + i]->rayIntersectP(r)) return true;
            }
        } else {
            stack[sp++] = node.left;
            stack[sp++] = node.right;
        }
    }
    return false;
}
