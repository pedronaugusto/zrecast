//! Recast takes packed vertices as a pointer to their scalars and hands
//! memory over as a pointer and a size, neither of which carries a length to
//! check: each becomes one, or comes from one, here and nowhere else.
const std = @import("std");

/// How many `T` one `E` is made of: `E` is an array of `T`, however nested.
fn partsIn(comptime T: type, comptime E: type) comptime_int {
    if (E == T) return 1;
    const array = switch (@typeInfo(E)) {
        .array => |array| array,
        else => @compileError(@typeName(E) ++ " is not made of " ++ @typeName(T)),
    };
    comptime std.debug.assert(array.sentinel() == null);
    return array.len * partsIn(T, array.child);
}

/// The scalars `items`' elements are made of, one contiguous run.
pub fn parts(comptime T: type, items: anytype) []const T {
    const many: [*]const T = @ptrCast(items.ptr);
    return many[0 .. items.len * partsIn(T, std.meta.Elem(@TypeOf(items)))];
}

/// The same, for the boundary to write.
pub fn partsMut(comptime T: type, items: anytype) []T {
    const many: [*]T = @ptrCast(items.ptr);
    return many[0 .. items.len * partsIn(T, std.meta.Elem(@TypeOf(items)))];
}

/// The `size` bytes of a block the boundary allocated or lent.
pub fn block(ptr: *anyopaque, size: usize) []u8 {
    return @as([*]u8, @ptrCast(ptr))[0..size];
}

/// The `size` bytes the boundary lent to be read.
pub fn view(ptr: *const anyopaque, size: usize) []const u8 {
    return @as([*]const u8, @ptrCast(ptr))[0..size];
}

/// A pointer to a host's value as the untyped `user` pointer of a hook table.
/// The boundary only hands it back to the hooks, which know its type, and
/// never writes through it.
pub fn context(pointer: anytype) *anyopaque {
    return @ptrCast(@constCast(pointer));
}

test parts {
    const segments = [_][2][3]f32{ .{ .{ 1, 2, 3 }, .{ 4, 5, 6 } }, .{ .{ 7, 8, 9 }, .{ 10, 11, 12 } } };
    try std.testing.expectEqualSlices(f32, &.{ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 }, parts(f32, @as([]const [2][3]f32, &segments)));
}

test partsMut {
    var triangles: [2][4]u8 = @splat(@splat(0));
    const bytes = partsMut(u8, @as([][4]u8, &triangles));
    try std.testing.expectEqual(@as(usize, 8), bytes.len);
    bytes[5] = 9;
    try std.testing.expectEqual(@as(u8, 9), triangles[1][1]);
}

test block {
    var bytes = [_]u8{ 1, 2, 3 };
    try std.testing.expectEqualSlices(u8, bytes[0..2], block(&bytes, 2));
}

test view {
    const bytes = [_]u8{ 1, 2, 3 };
    try std.testing.expectEqualSlices(u8, bytes[0..2], view(&bytes, 2));
}

test context {
    const value: u32 = 7;
    const back: *const u32 = @ptrCast(@alignCast(context(&value)));
    try std.testing.expectEqual(&value, back);
}
