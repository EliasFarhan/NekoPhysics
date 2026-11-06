#include "neko/bsh/quadtree.h"

#include <cassert>
#include <span>

#include "neko/core/profile.h"

namespace neko {
namespace {
// Number of nodes of a full tree: 1 + 4 + ... + 4^max_depth
constexpr std::size_t FullTreeNodeCount(std::size_t max_depth) {
  std::size_t count = 0;
  std::size_t level_count = 1;
  for (std::size_t depth = 0; depth <= max_depth; ++depth) {
    count += level_count;
    level_count *= 4;
  }
  return count;
}
}  // namespace

QuadTree::QuadTree(std::size_t max_colliders, std::size_t max_pairs,
                   std::size_t max_depth, std::size_t max_size,
                   Allocator& allocator)
    : max_colliders_(max_colliders),
      max_pairs_(max_pairs),
      max_depth_(max_depth),
      max_size_(max_size),
      nodes_(FullTreeNodeCount(max_depth), QuadNode{},
             StandardAllocator<QuadNode>{allocator}),
      entries_(StandardAllocator<Entry>{allocator}),
      possible_pairs_(StandardAllocator<ColliderPair>{allocator}) {
  assert(nodes_.size() < QuadNode::kNone && max_colliders < QuadNode::kNone);
  entries_.reserve(max_colliders_);
  possible_pairs_.reserve(max_pairs_);
}

void QuadTree::Insert(const ColliderAabb& collider_aabb) {
  NEKO_PROFILE_FUNCTION();
  if (entries_.size() >= max_colliders_) {
    ++dropped_colliders_;
    return;
  }
  entries_.push_back({collider_aabb, QuadNode::kNone});
  InsertEntry(static_cast<Index>(entries_.size() - 1), kRoot, 0);
}

void QuadTree::CalculatePairs() {
  NEKO_PROFILE_FUNCTION();
  AddPairs(kRoot);
}

void QuadTree::Clear() {
  NEKO_PROFILE_FUNCTION();
  entries_.clear();
  possible_pairs_.clear();
  dropped_colliders_ = 0;
  dropped_pairs_ = 0;
  used_nodes_ = 1;
  nodes_[kRoot] = QuadNode{nodes_[kRoot].aabb};
}

void QuadTree::SetWorldAabb(const Aabbf& world_aabb) {
  nodes_[kRoot].aabb = world_aabb;
}

// The functions below keep the tables, the limits and the nodes' links in
// locals: without type-based alias analysis (clang-cl, cl), every store
// (an entry's link, a node's count, a pair) and every call would make the
// compiler reload them. nodes_ never grows after the constructor, and
// entries_ only in Insert, before the walk, so the spans stay valid.

void QuadTree::InsertEntry(Index entry, Index node, std::size_t depth) {
  const std::span<QuadNode> nodes{nodes_};
  const std::span<Entry> entries{entries_};
  const std::size_t max_depth = max_depth_;
  const std::size_t max_size = max_size_;
  // Split moves other entries, never this one's box
  const Aabbf aabb = entries[entry].collider_aabb.aabb;
  // The walk down the tree, one node at a time
  while (true) {
    const QuadNode& quad_node = nodes[node];
    if (quad_node.IsLeaf()) {
      if (depth < max_depth && quad_node.entry_count >= max_size &&
          used_nodes_ + 4 <= nodes.size()) {
        // The node has children now: insert into it again
        Split(node, depth);
        continue;
      }
      PushEntry(nodes, entries, entry, node);
      return;
    }
    // Go down only when a single child overlaps the collider, otherwise it
    // stays in this node
    const Index first_child = quad_node.first_child;
    Index target = QuadNode::kNone;
    int overlap_count = 0;
    for (Index child = first_child; child < first_child + 4; ++child) {
      if (Intersect(aabb, nodes[child].aabb)) {
        ++overlap_count;
        target = child;
      }
    }
    if (overlap_count != 1) {
      PushEntry(nodes, entries, entry, node);
      return;
    }
    node = target;
    ++depth;
  }
}

void QuadTree::PushEntry(std::span<QuadNode> nodes, std::span<Entry> entries,
                         Index entry, Index node) {
  // The node's head read before the stores, which would reload it
  auto& quad_node = nodes[node];
  auto& pushed = entries[entry];
  const Index first_entry = quad_node.first_entry;
  quad_node.first_entry = entry;
  ++quad_node.entry_count;
  pushed.next = first_entry;
}

void QuadTree::Split(Index node, std::size_t depth) {
  const std::span<QuadNode> nodes{nodes_};
  const std::span<const Entry> entries{entries_};
  // The node read before the stores below, which would reload it
  const Aabbf node_aabb = nodes[node].aabb;
  auto entry = nodes[node].first_entry;
  const std::size_t first_child = used_nodes_;
  used_nodes_ = first_child + 4;
  // Exact quadrants: no gap between children because of rounding
  const auto min_bound = node_aabb.min_bound();
  const auto max_bound = node_aabb.max_bound();
  const auto center = node_aabb.GetCenter();
  nodes[first_child] = QuadNode{{min_bound, center}};
  nodes[first_child + 1] =
      QuadNode{{{center.x(), min_bound.y()}, {max_bound.x(), center.y()}}};
  nodes[first_child + 2] =
      QuadNode{{{min_bound.x(), center.y()}, {center.x(), max_bound.y()}}};
  nodes[first_child + 3] = QuadNode{{center, max_bound}};

  nodes[node].first_child = static_cast<Index>(first_child);
  nodes[node].first_entry = QuadNode::kNone;
  nodes[node].entry_count = 0;
  while (entry != QuadNode::kNone) {
    const auto next = entries[entry].next;
    InsertEntry(entry, node, depth);
    entry = next;
  }
}

void QuadTree::AddPairs(Index node) {
  const std::span<const Entry> entries{entries_};
  const QuadNode& quad_node = nodes_[node];
  const Index first_entry = quad_node.first_entry;
  const Index first_child = quad_node.first_child;
  const bool is_leaf = quad_node.IsLeaf();
  for (auto entry = first_entry; entry != QuadNode::kNone;
       entry = entries[entry].next) {
    const ColliderAabb collider_aabb = entries[entry].collider_aabb;
    // The next link read before AddPair's store, which would reload it
    for (auto other = entries[entry].next; other != QuadNode::kNone;) {
      const Entry& other_entry = entries[other];
      other = other_entry.next;
      AddPair(collider_aabb, other_entry.collider_aabb);
    }
    // The table's entry, not the local: passing the local's address would
    // keep it in memory, reloaded after every pair
    if (!is_leaf) {
      for (Index child = first_child; child < first_child + 4; ++child) {
        AddPairsWithSubtree(entries[entry].collider_aabb, child);
      }
    }
  }
  if (!is_leaf) {
    for (Index child = first_child; child < first_child + 4; ++child) {
      AddPairs(child);
    }
  }
}

void QuadTree::AddPairsWithSubtree(const ColliderAabb& collider_aabb,
                                   Index node) {
  const std::span<const Entry> entries{entries_};
  // A copy for the pairs, the reference for the recursion (as in AddPairs)
  const ColliderAabb first = collider_aabb;
  const QuadNode& quad_node = nodes_[node];
  const Index first_entry = quad_node.first_entry;
  const Index first_child = quad_node.first_child;
  for (auto other = first_entry; other != QuadNode::kNone;) {
    const Entry& other_entry = entries[other];
    other = other_entry.next;
    AddPair(first, other_entry.collider_aabb);
  }
  if (first_child != QuadNode::kNone) {
    for (Index child = first_child; child < first_child + 4; ++child) {
      AddPairsWithSubtree(collider_aabb, child);
    }
  }
}

void QuadTree::AddPair(const ColliderAabb& collider_aabb1,
                       const ColliderAabb& collider_aabb2) {
  if (!Intersect(collider_aabb1.aabb, collider_aabb2.aabb)) {
    return;
  }
  if (possible_pairs_.size() < max_pairs_) {
    possible_pairs_.emplace_back(collider_aabb1.collider_index,
                                 collider_aabb2.collider_index);
  } else {
    ++dropped_pairs_;
  }
}

}  // namespace neko
