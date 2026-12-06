use core::fmt;

/// A zero-based board square, serialized as `[row, col]` with the `serde` feature.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(from = "[i32; 2]", into = "[i32; 2]"))]
pub struct Cell {
    pub row: i32,
    pub col: i32,
}

impl Cell {
    pub const fn new(row: i32, col: i32) -> Self {
        Cell { row, col }
    }
    pub fn manhattan(self, o: Cell) -> i32 {
        (self.row - o.row).abs() + (self.col - o.col).abs()
    }
    /// True when `self -> o` is a non-zero horizontal or vertical move.
    pub fn is_axis_move_to(self, o: Cell) -> bool {
        (self.row == o.row) != (self.col == o.col)
    }
    /// Unit direction (drow, dcol) of an axis move.
    pub fn dir_to(self, o: Cell) -> (i32, i32) {
        ((o.row - self.row).signum(), (o.col - self.col).signum())
    }
}

impl From<[i32; 2]> for Cell {
    fn from(a: [i32; 2]) -> Self {
        Cell::new(a[0], a[1])
    }
}
impl From<Cell> for [i32; 2] {
    fn from(c: Cell) -> Self {
        [c.row, c.col]
    }
}
impl fmt::Display for Cell {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({},{})", self.row, self.col)
    }
}
