//! zrecast usage: a floor is cooked into navigation bytes, and a path is
//! walked across what loads from them. The block below is README.md's, whole;
//! the tests build it, run it and compare what it prints.

// --- README:usage ---
const std = @import("std");
const zrecast = @import("zrecast");

pub fn main(init: std.process.Init) !void {
    var failure: zrecast.Failure = .{}; // which call was refused, and why
    // The cook: triangles in, right-handed with Y up, and bytes out.
    const floor = [_]f32{ -10, 0, -10, 10, 0, -10, 10, 0, 10, -10, 0, 10 };
    const poly = try zrecast.PolyMesh.bake(zrecast.defaultConfig(), .{ .verts = &floor, .tris = &.{ 0, 2, 1, 0, 3, 2 } }, null, null, &failure);
    defer poly.deinit();
    const baked = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer baked.deinit();
    const image = try baked.serialize(&failure);
    defer image.deinit();

    // The game: bytes in, answers out.
    const mesh = try zrecast.NavMesh.initFromBytes(.init(image.bytes), &failure);
    defer mesh.deinit();
    const query = try zrecast.NavMeshQuery.init(mesh, 2048, &failure);
    defer query.deinit();
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const from = try query.findNearestPoly(.{ -8, 0, -8 }, .{ 2, 4, 2 }, filter, &failure);
    const to = try query.findNearestPoly(.{ 8, 0, 8 }, .{ 2, 4, 2 }, filter, &failure);
    var corridor: [256]zrecast.PolyRef = undefined;
    const path = try query.findPath(from.ref.?, to.ref.?, from.point, to.point, filter, &corridor, &failure);
    var corners: [64][3]f32 = undefined;
    const walk = try query.findStraightPath(from.point, to.point, corridor[0..path.len], .{}, &corners, null, null, &failure);
    var stdout = std.Io.File.stdout().writer(init.io, &.{});
    try stdout.interface.print("{d} corners, the last at {any}\n", .{ walk.len, corners[walk.len - 1] });
}
// --- README:usage ---
