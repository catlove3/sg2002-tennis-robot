//! Streaming four-connected components on the chroma grid. Store one row
//! of labels, retire components that can no longer reach the next row,
//! and preserve the original two-pass detector's equal-area tie break.

use super::BucketBox;

#[derive(Clone, Copy, Default)]
struct Node {
    parent: usize,
    // Scan index when this label was first issued. Merging the upper root
    // into the left root must keep the left root's number, even after compaction.
    order: usize,
    x0: i32,
    x1: i32,
    y0: i32,
    y1: i32,
    area: i32,
}

impl Node {
    fn merge(&mut self, other: Self) {
        self.x0 = self.x0.min(other.x0);
        self.y0 = self.y0.min(other.y0);
        self.x1 = self.x1.max(other.x1);
        self.y1 = self.y1.max(other.y1);
        self.area += other.area;
    }

    fn extend(&mut self, left: usize, end: usize, y: usize) {
        self.x0 = self.x0.min(left as i32);
        self.x1 = self.x1.max(end as i32 - 1);
        self.y1 = y as i32;
        self.area += (end - left) as i32;
    }

    fn keep_larger(&mut self, other: Self) {
        if (other.area, other.order) > (self.area, self.order) {
            *self = other;
        }
    }

    fn bounds(self) -> BucketBox {
        BucketBox {
            x: self.x0,
            y: self.y0,
            w: self.x1 - self.x0 + 1,
            h: self.y1 - self.y0 + 1,
            area: self.area,
        }
    }
}

fn root(nodes: &mut [Node], mut i: usize) -> usize {
    while nodes[i].parent != i {
        let parent = nodes[i].parent;
        nodes[i].parent = nodes[parent].parent;
        i = nodes[i].parent;
    }
    i
}

fn compact(
    nodes: &mut Vec<Node>,
    scratch: &mut Vec<Node>,
    row: &mut [usize],
    y: usize,
    visit: &mut impl FnMut(Node),
) {
    for id in row.iter_mut() {
        *id = root(nodes, *id);
    }
    scratch.clear();
    scratch.push(Node::default());
    for (i, n) in nodes.iter_mut().enumerate().skip(1) {
        if n.parent == i {
            if n.y1 == y as i32 {
                // All row labels point to roots. Reuse parent as a forwarding
                // index into the next array, including in the copied root.
                n.parent = scratch.len();
                scratch.push(*n);
            } else {
                visit(*n);
            }
        }
    }
    for id in row.iter_mut() {
        *id = nodes[*id].parent;
    }
    std::mem::swap(nodes, scratch);
}

pub(super) fn largest(
    width: usize,
    height: usize,
    min_area: i32,
    is_target: impl FnMut(usize, usize) -> bool,
) -> Option<BucketBox> {
    visit_components(width, height, min_area, is_target, |_| {})
}

/// Emit each finished region once, retaining the original largest-region tie break.
pub(super) fn visit_components(
    width: usize,
    height: usize,
    min_area: i32,
    mut is_target: impl FnMut(usize, usize) -> bool,
    mut emit: impl FnMut(BucketBox),
) -> Option<BucketBox> {
    let mut row = vec![0; width];
    let mut nodes = vec![Node::default()]; // label 0 is always the background
    let mut scratch = Vec::new();
    let mut best = Node::default();
    let mut visit = |n: Node| {
        if n.area >= min_area.max(1) {
            best.keep_larger(n);
            emit(n.bounds());
        }
    };
    for y in 0..height {
        let (mut left, mut start) = (0, 0);
        for (x, up) in row.iter_mut().enumerate() {
            if !is_target(x, y) {
                if left != 0 {
                    nodes[left].extend(start, x, y);
                    left = 0;
                }
                *up = 0;
                continue;
            }
            if left == 0 {
                start = x;
                left = if *up == 0 {
                    let id = nodes.len();
                    nodes.push(Node {
                        parent: id,
                        order: y * width + x,
                        x0: x as i32,
                        x1: x as i32,
                        y0: y as i32,
                        y1: y as i32,
                        area: 0,
                    });
                    id
                } else {
                    root(&mut nodes, *up)
                };
            } else if *up != 0 && *up != left {
                let above = root(&mut nodes, *up);
                if above != left {
                    nodes[above].parent = left;
                    let joined = nodes[above];
                    nodes[left].merge(joined);
                }
            }
            *up = left;
        }
        if left != 0 {
            nodes[left].extend(start, width, y);
        }
        // At most ceil(width/2) labels can start on one row. This limits
        // memory to O(width), even for isolated single-pixel components.
        if nodes.len() > 2 * width {
            compact(&mut nodes, &mut scratch, &mut row, y, &mut visit);
        }
    }
    for (i, n) in nodes.iter().enumerate().skip(1) {
        if n.parent == i {
            visit(*n);
        }
    }
    (best.area >= min_area.max(1)).then(|| best.bounds())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn compare(mask: &[u8], w: usize, h: usize, min: i32) {
        let reference = super::super::find_boxes(mask, w as i32, h as i32, min)
            .into_iter()
            .max_by_key(|b| b.area);
        let streaming = largest(w, h, min, |x, y| mask[y * w + x] != 0);
        assert_eq!(streaming, reference, "dimensions={w}x{h} min={min}");
    }

    #[test]
    fn every_four_by_four_mask_has_the_same_winner_even_with_ties() {
        for bits in 0u32..65536 {
            let mask: [u8; 16] = std::array::from_fn(|i| ((bits >> i) & 1) as u8);
            compare(&mask, 4, 4, 1);
        }
    }

    #[test]
    fn tall_masks_with_many_compactions_match_two_pass_reference() {
        let mut rng = 0xb022_0541u32;
        for w in [1, 2, 5, 16, 31, 71, 320] {
            for density in [0, 4, 23, 48, 65, 88, 100] {
                let mut mask = vec![0; w * 480];
                for item in &mut mask {
                    rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                    *item = u8::from((rng >> 12) % 100 < density);
                }
                compare(&mask, w, 480, 1);
                compare(&mask, w, 480, 500);
            }
        }
    }
}
