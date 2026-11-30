#ifndef BVH_H
#define BVH_H

#include <vector>
#include "../shapes/shape.h"

class BVH {
public:
    // Build the hierarchy. maxLeafSize = primitives we stop subdividing at.
    void build(const std::vector<Shape*>& shapes, int maxLeafSize = 2);

    // Closest hit along the ray (tightens ray.maxT as it goes).
    bool getClosestIntersection(const Ray& r, Intersection& its) const;

    // Any hit (shadow rays): returns as soon as one blocker is found.
    bool hasIntersection(const Ray& r) const;

    // --- diagnostics (handy for the report / comparison with the grid) ---
    int  nodeCount() const { return (int)nodes.size(); }
    int  leafCount() const { return numLeaves; }
    int  maxDepth()  const { return treeDepth; }

private:
    // One node of the flattened tree. 32 bytes, cache friendly.
    struct Node {
        AABB bounds;      // box enclosing everything under this node
        int  left  = -1;  // inner: index of left child node
                          // leaf : start index into orderedPrims
        int  right = -1;  // inner: index of right child node (leaf: unused)
        int  count = 0;   // leaf : # primitives (>0).  inner: 0
        int  axis  = 0;   // inner: split axis (0/1/2) for ordered traversal
        bool isLeaf() const { return count > 0; }
    };

    // Lightweight per-primitive data used only while building.
    struct PrimRef {
        AABB     box;
        Vector3D centroid;
        int      shapeIndex;   // index into the (bounded) shapes array
    };

    // Recursively build nodes[refs[start..end)] and return the node's index.
    int buildRecursive(std::vector<PrimRef>& refs, int start, int end, int depth);

    std::vector<Node> nodes;            // node pool; nodes[0] is the root
    std::vector<Shape*> orderedPrims;     // finite shapes, reordered so each
                                          // leaf's primitives are contiguous
    std::vector<Shape*> unboundedShapes;  // InfinitePlan & co. (tested always)

    int maxLeaf = 2; // leaf size threshold (set in build())
    int numLeaves = 0;
    int treeDepth = 0;
};

#endif // BVH_H
