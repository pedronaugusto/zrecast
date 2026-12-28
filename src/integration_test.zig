//! End-to-end tests: bake -> navmesh -> bytes -> navmesh -> queries.
//!
//! The geometry comes from `tests/fixture.cpp`, which generates it rather than
//! shipping it, so the suite carries no third-party meshes and the assertions
//! can be exact about a shape they defined.
//!
//! Compiled only into the test binary; the fixture symbols below live in the
//! test-only `zrecast-fixture` library.

const std = @import("std");
const builtin = @import("builtin");
const shakedown = @import("shakedown");
const zrecast = @import("zrecast.zig");
const c = @import("c.zig");
const err = @import("error.zig");

/// `result` is the refusal `expected`, and that refusal left one frame on
/// `failure`, carrying the result `expected` stands for. The frames are then
/// cleared for the next one.
fn expectRefusal(expected: zrecast.Error, failure: *zrecast.Failure, result: anytype) !void {
    try std.testing.expectError(expected, result);
    if (failure.frames().len != 1) {
        for (failure.frames()) |frame| std.debug.print("frame: {t} {t}\n", .{ frame.call, frame.result });
    }
    try std.testing.expectEqual(@as(usize, 1), failure.frames().len);
    try std.testing.expect(!failure.truncated);
    try std.testing.expectEqual(err.resultOf(expected), failure.frames()[0].result);
    failure.reset();
}

/// A reference no Zig caller can spell: the raw value C may still hand the
/// boundary, 0 or a salt that names nothing, made by hand so a test can prove
/// the boundary refuses it.
fn forge(comptime Ref: type, raw: Ref.Representation) Ref {
    return @fromBackingInt(raw);
}

/// `ref`, as the boundary wrote it, is one its type admits: not 0, which a
/// buffer C fills could hold whatever the Zig type says.
fn expectAdmitted(ref: anytype) !void {
    _ = try @TypeOf(ref).fromRaw(@backingInt(ref));
}

//=============================================================================
// Fixture bindings (tests/fixture.h)
//=============================================================================

extern fn zrcFixtureTriMesh(out: *c.TriMesh) void;
extern fn zrcFixtureUnwalkableTriMesh(out: *c.TriMesh) void;

/// Mirrors the macros in tests/fixture.h. Asserted against the geometry the
/// fixture actually hands over, so the two cannot drift apart silently.
const fixture = struct {
    const vert_count = 24;
    const tri_count = 28;
    const ground_extent = 10.0;
    const wall_end_x = 4.0;
    const island_x = 40.0;
    const island_z = 40.0;

    const start = [3]f32{ -8, 0, -8 };
    const goal = [3]f32{ -8, 0, 8 };
    const island = [3]f32{ island_x, 0, island_z };
};

fn fixtureMesh() zrecast.TriMesh {
    var raw: c.TriMesh = undefined;
    zrcFixtureTriMesh(&raw);
    return .{
        .verts = raw.verts[0..@intCast(raw.vert_count * 3)],
        .tris = raw.tris[0..@intCast(raw.tri_count * 3)],
    };
}

fn unwalkableMesh() zrecast.TriMesh {
    var raw: c.TriMesh = undefined;
    zrcFixtureUnwalkableTriMesh(&raw);
    return .{
        .verts = raw.verts[0..@intCast(raw.vert_count * 3)],
        .tris = raw.tris[0..@intCast(raw.tri_count * 3)],
    };
}

/// The bake is not free, so most tests share one. Each caller still owns what
/// it builds; this only centralises the config.
fn bakeFixture(log: ?[]u8) !zrecast.PolyMesh {
    var failure: zrecast.Failure = .{};
    return zrecast.PolyMesh.bake(zrecast.defaultConfig(), fixtureMesh(), null, log, &failure);
}

const search_extents = [3]f32{ 2, 4, 2 };

//=============================================================================
// The bake
//=============================================================================

test "a refusal names the call that refused it, and what it refused with" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // Refused by the C boundary: Detour's node pool needs at least four.
    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    try std.testing.expectError(zrecast.Error.InvalidArgument, zrecast.NavMeshQuery.init(mesh, 0, &failure));
    // Refused here before C is called: a triangle list C cannot be handed.
    const triangles = fixtureMesh();
    try std.testing.expectError(zrecast.Error.InvalidArgument, zrecast.PolyMesh.bake(zrecast.defaultConfig(), .{
        .verts = triangles.verts,
        .tris = triangles.tris[0 .. triangles.tris.len - 1],
    }, null, null, &failure));
    // Refused with no C call behind it at all.
    try std.testing.expectError(zrecast.Error.InvalidArgument, zrecast.convexVolume(1, 0, 1, &.{ 0, 0, 0, 1, 0, 0 }, &failure));
    try std.testing.expectError(zrecast.Error.BadFormat, zrecast.validate(.init("not a navmesh"), &failure));
    try std.testing.expectEqualSlices(zrecast.Frame, &.{
        .{ .call = .nav_mesh_query_create, .result = .invalid_argument },
        .{ .call = .poly_mesh_bake, .result = .invalid_argument },
        .{ .call = .convex_volume, .result = .invalid_argument },
        .{ .call = .nav_mesh_validate, .result = .bad_format },
    }, failure.frames());
    try std.testing.expect(!failure.truncated);

    // A fifth is not kept, and says so; the four oldest are.
    try std.testing.expectError(zrecast.Error.BadFormat, zrecast.validate(.init(""), &failure));
    try std.testing.expectEqual(@as(usize, 4), failure.frames().len);
    try std.testing.expect(failure.truncated);
    try std.testing.expectEqual(zrecast.Call.nav_mesh_query_create, failure.frames()[0].call);

    // Success leaves the frames as they were.
    failure.reset();
    const query = try zrecast.NavMeshQuery.init(mesh, 2048, &failure);
    defer query.deinit();
    try std.testing.expectEqual(@as(usize, 0), failure.frames().len);
}

test "the fixture geometry is the shape the assertions assume" {
    const mesh = fixtureMesh();
    try std.testing.expectEqual(@as(usize, fixture.vert_count * 3), mesh.verts.len);
    try std.testing.expectEqual(@as(usize, fixture.tri_count * 3), mesh.tris.len);
    for (mesh.tris) |index| {
        try std.testing.expect(index >= 0);
        try std.testing.expect(index < fixture.vert_count);
    }
}

test "baking the fixture produces a mesh that covers the ground" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    var log_buffer: [1024]u8 = undefined;
    const poly = try bakeFixture(&log_buffer);
    defer poly.deinit();

    const baked = try poly.info(&failure);
    try std.testing.expect(baked.poly_count > 0);
    try std.testing.expect(baked.vert_count >= 3);
    // The detail mesh restores the height Recast quantised away; without it
    // Detour has no surface to project a point onto.
    try std.testing.expect(baked.detail_tri_count > 0);

    const bounds = [2][3]f32{ baked.bmin, baked.bmax };
    // The polygon mesh's bounds are the input bounds, which the island widens.
    try std.testing.expect(bounds[0][0] <= -fixture.ground_extent + 0.001);
    try std.testing.expect(bounds[1][0] >= fixture.island_x - 0.001);
    for (bounds[0], bounds[1]) |lo, hi| try std.testing.expect(lo <= hi);

    // A successful bake should not have logged an error.
    try std.testing.expect(
        std.mem.find(u8, zrecast.logText(&log_buffer), "error:") == null,
    );
}

test "geometry with no walkable surface is an empty result, and says why" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    var log_buffer: [512]u8 = undefined;
    @memset(&log_buffer, 0);

    const baked = zrecast.PolyMesh.bake(
        zrecast.defaultConfig(),
        unwalkableMesh(),
        null,
        &log_buffer,
        &failure,
    );
    try expectRefusal(zrecast.Error.EmptyResult, &failure, baked);

    // The whole reason the log exists: a bare error code would not tell the
    // caller their slope threshold was the problem.
    const text = zrecast.logText(&log_buffer);
    try std.testing.expect(text.len > 0);
    try std.testing.expect(std.mem.find(u8, text, "no walkable polygons") != null);
}

test "a bake log smaller than the message is truncated, not overrun" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // A canary either side, so an overrun by even one byte is visible.
    var storage = @as([32]u8, @splat(0xAA));
    const log = storage[8..16];

    const baked = zrecast.PolyMesh.bake(zrecast.defaultConfig(), unwalkableMesh(), null, log, &failure);
    try expectRefusal(zrecast.Error.EmptyResult, &failure, baked);

    for (storage[0..8]) |byte| try std.testing.expectEqual(@as(u8, 0xAA), byte);
    for (storage[16..]) |byte| try std.testing.expectEqual(@as(u8, 0xAA), byte);
    // Written, terminated inside its own bounds, and shorter than the slice.
    try std.testing.expect(zrecast.logText(log).len > 0);
    try std.testing.expect(zrecast.logText(log).len < log.len);
}

test "a malformed configuration is refused before anything is allocated" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const mesh = fixtureMesh();

    var zero_cell = zrecast.defaultConfig();
    zero_cell.cell_size = 0;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(zero_cell, mesh, null, null, &failure),
    );

    var nan_slope = zrecast.defaultConfig();
    nan_slope.agent_max_slope = std.math.nan(f32);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(nan_slope, mesh, null, null, &failure),
    );

    var vertical_slope = zrecast.defaultConfig();
    vertical_slope.agent_max_slope = 90;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(vertical_slope, mesh, null, null, &failure),
    );

    var too_many_verts = zrecast.defaultConfig();
    too_many_verts.verts_per_poly = c.verts_per_polygon + 1;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(too_many_verts, mesh, null, null, &failure),
    );

    // A cell so large the geometry does not fill one voxel.
    var coarse = zrecast.defaultConfig();
    coarse.cell_size = 10000;
    coarse.cell_height = 10000;
    coarse.agent_height = 40000;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(coarse, mesh, null, null, &failure),
    );
}

test "a configuration whose voxel arithmetic overflows an int is refused" {
    var failure: zrecast.Failure = .{};
    // Every voxel count in the bake is a caller-supplied world length divided
    // by a caller-supplied cell size. A float-to-int conversion that does not
    // fit is undefined behaviour rather than a wrap, so each of these would be
    // a sanitizer trap — and, unsanitized, an arbitrary voxel count — if the
    // conversions were not saturating. In the sanitized arm this test
    // is what proves they are.
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const mesh = fixtureMesh();
    const huge: f32 = 1e30;

    // maxEdgeLen = edge_max_len / cell_size, clamped rather than rejected: an
    // edge limit longer than the grid just means "never subdivide", so the
    // bake still succeeds and produces the same mesh.
    var edge = zrecast.defaultConfig();
    edge.edge_max_len = huge;
    const edge_baked = try zrecast.PolyMesh.bake(edge, mesh, null, null, &failure);
    edge_baked.deinit();

    // minRegionArea and mergeRegionArea are squares, so they saturate sooner.
    // Every region is then smaller than the minimum and gets culled, which is
    // an empty result rather than a fault.
    var region = zrecast.defaultConfig();
    region.region_min_size = huge;
    region.region_merge_size = huge;
    try expectRefusal(
        zrecast.Error.EmptyResult,
        &failure,
        zrecast.PolyMesh.bake(region, mesh, null, null, &failure),
    );

    // The agent dimensions are rejected rather than clamped: silently baking
    // for a different agent than the caller described would be worse than an
    // error. Each bound is one of Recast's own storage limits.
    var agent = zrecast.defaultConfig();
    agent.agent_height = huge;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(agent, mesh, null, null, &failure),
    );

    var wide = zrecast.defaultConfig();
    wide.agent_radius = huge;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(wide, mesh, null, null, &failure),
    );

    var steppy = zrecast.defaultConfig();
    steppy.agent_max_climb = huge;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(steppy, mesh, null, null, &failure),
    );

    // And the grid itself: a cell so small the world does not fit in an int.
    var fine = zrecast.defaultConfig();
    fine.cell_size = 1e-30;
    fine.cell_height = 1e-30;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(fine, mesh, null, null, &failure),
    );

    // Geometry so large the grid overflows even at a sane cell size.
    const far = [_]f32{ 0, 0, 0, 1e30, 0, 0, 0, 0, 1e30 };
    const tri = [_]i32{ 0, 1, 2 };
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(zrecast.defaultConfig(), .{ .verts = &far, .tris = &tri }, null, null, &failure),
    );

    // The tile grid reaches rcCalcGridSize too, and reaches it first: a host
    // computes the grid before it bakes a single tile of one. The same bound
    // has to hold there or the conversion is undefined before any bake runs.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.tileGrid(tiledConfig(), .{ .verts = &far, .tris = &tri }, &failure),
    );
    var fine_tiled = tiledConfig();
    fine_tiled.cell_size = 1e-30;
    fine_tiled.cell_height = 1e-30;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.tileGrid(fine_tiled, mesh, &failure),
    );
}

test "the walkable-slope threshold is the angle it says it is" {
    var failure: zrecast.Failure = .{};
    // agent_max_slope becomes a cosine, and that cosine is the only
    // transcendental the bake would reach. It is computed by a polynomial here
    // rather than by the host's `cosf` so that a cook does not depend on the
    // host's libm — which is worth nothing if the polynomial is not also
    // right. A ramp at a known angle either side of the threshold is what says
    // it is: two degrees of slope decide whether this surface exists at all.
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const rise: f32 = 20.0 * std.math.tan(40.0 * std.math.pi / 180.0);
    const verts = [_]f32{
        0,  0,    0,
        20, rise, 0,
        0,  0,    20,
        20, rise, 20,
    };
    const tris = [_]i32{ 0, 2, 1, 1, 2, 3 };
    const ramp = zrecast.TriMesh{ .verts = &verts, .tris = &tris };

    var gentle = zrecast.defaultConfig();
    gentle.agent_max_slope = 41;
    const walkable = try zrecast.PolyMesh.bake(gentle, ramp, null, null, &failure);
    defer walkable.deinit();
    try std.testing.expect((try walkable.info(&failure)).poly_count > 0);

    var strict = zrecast.defaultConfig();
    strict.agent_max_slope = 39;
    try expectRefusal(
        zrecast.Error.EmptyResult,
        &failure,
        zrecast.PolyMesh.bake(strict, ramp, null, null, &failure),
    );
}

test "a slice length that is not a multiple of three is refused by bake itself" {
    var failure: zrecast.Failure = .{};
    // bake.zig has a unit test for the conversion helper, but the helper is not
    // the entry point anyone calls. This drives the same rejection through
    // PolyMesh.bake, which is what a consumer actually reaches.
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = zrecast.defaultConfig();
    const verts = [_]f32{ 0, 0, 0, 1, 0, 0, 0, 0, 1 };
    const tris = [_]i32{ 0, 1, 2 };

    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, .{ .verts = verts[0..8], .tris = &tris }, null, null, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, .{ .verts = &verts, .tris = tris[0..2] }, null, null, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, .{ .verts = &.{}, .tris = &tris }, null, null, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, .{ .verts = &verts, .tris = &.{} }, null, null, &failure),
    );
}

test "geometry with an out-of-range index or a NaN is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = zrecast.defaultConfig();

    // Recast indexes verts[tris[i] * 3] with no bound of its own, so this is
    // the difference between an error and an out-of-bounds read.
    var verts = [_]f32{ 0, 0, 0, 1, 0, 0, 0, 0, 1 };
    const bad_index = [_]i32{ 0, 1, 7 };
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, .{ .verts = &verts, .tris = &bad_index }, null, null, &failure),
    );

    const negative_index = [_]i32{ 0, -1, 2 };
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, .{ .verts = &verts, .tris = &negative_index }, null, null, &failure),
    );

    const good_index = [_]i32{ 0, 1, 2 };
    verts[4] = std.math.nan(f32);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, .{ .verts = &verts, .tris = &good_index }, null, null, &failure),
    );
}

test "every partition mode bakes the fixture" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    inline for (.{ .watershed, .monotone, .layers }) |mode| {
        var config = zrecast.defaultConfig();
        config.partition = mode;
        const poly = try zrecast.PolyMesh.bake(config, fixtureMesh(), null, null, &failure);
        defer poly.deinit();
        try std.testing.expect((try poly.info(&failure)).poly_count > 0);
    }
}

/// Reads `mesh`'s first polygon through `polys`: its first three corners are
/// real, and a buffer that is no whole number of polygons is refused under
/// `call`.
fn expectReadablePolys(mesh: anytype, call: zrecast.Call) !void {
    var failure: zrecast.Failure = .{};
    const info = try mesh.info(&failure);
    try std.testing.expect(info.poly_count > 0);
    var entries: [2 * 16]u16 = undefined;
    const stride = 2 * @as(usize, @intCast(info.verts_per_poly));
    try std.testing.expect(stride <= entries.len);
    try mesh.polys(0, entries[0..stride], &failure);
    for (entries[0..3]) |corner| try std.testing.expect(corner < info.vert_count);
    try std.testing.expectError(zrecast.Error.InvalidArgument, mesh.polys(0, entries[0 .. stride - 1], &failure));
    try std.testing.expectEqual(call, failure.frames()[0].call);
}

test "a poly mesh's polygons read back whole, by the stride its info gives" {
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const poly = try bakeFixture(null);
    defer poly.deinit();
    try expectReadablePolys(poly, .poly_mesh_polys);
}

test "both avoidance samplers choose a velocity and count what they scored" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const avoidance = try zrecast.AvoidanceQuery.init(4, 4, &failure);
    defer avoidance.deinit();
    // An agent running at an obstacle dead ahead has to give way.
    try avoidance.addCircle(.{ 3, 0, 0 }, 1, .{ 0, 0, 0 }, .{ 0, 0, 0 }, &failure);
    const wanted: [3]f32 = .{ 2, 0, 0 };
    var params = zrecast.avoidanceParamsDefault();
    inline for (.{ zrecast.AvoidanceQuery.sampleGrid, zrecast.AvoidanceQuery.sampleAdaptive }) |sample| {
        const chosen = try sample(avoidance, .{ 0, 0, 0 }, 0.5, 2, wanted, wanted, params, null, &failure);
        try std.testing.expect(chosen.samples > 1);
        for (chosen.velocity) |axis| try std.testing.expect(std.math.isFinite(axis));
        try std.testing.expect(!std.mem.eql(f32, &wanted, &chosen.velocity));
    }
    // Each names itself when it refuses.
    params.grid_size = 1;
    try std.testing.expectError(
        zrecast.Error.InvalidArgument,
        avoidance.sampleGrid(.{ 0, 0, 0 }, 0.5, 2, wanted, wanted, params, null, &failure),
    );
    try std.testing.expectEqual(zrecast.Call.avoidance_sample_grid, failure.frames()[0].call);
}

//=============================================================================
// Determinism
//=============================================================================

fn hexDigest(hash: std.crypto.hash.sha2.Sha256) [64]u8 {
    var raw: [32]u8 = undefined;
    var copy = hash;
    copy.final(&raw);
    var hex: [64]u8 = undefined;
    _ = std.mem.print(&hex, "{x}", .{&raw}) catch unreachable;
    return hex;
}

/// Untiled: the whole fixture as one image.
fn cookUntiledDigest() ![64]u8 {
    var failure: zrecast.Failure = .{};
    var untiled = std.crypto.hash.sha2.Sha256.init(.{});
    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    untiled.update(image.bytes);
    return hexDigest(untiled);
}

/// Tiled: every tile of the grid, in grid order, so the digest covers the
/// per-tile path and the order it produces tiles in as well as the bytes.
fn cookTiledDigest() ![64]u8 {
    var failure: zrecast.Failure = .{};
    var tiled = std.crypto.hash.sha2.Sha256.init(.{});
    const config = tiledConfig();
    const geometry = fixtureMesh();
    const grid = try zrecast.tileGrid(config, geometry, &failure);
    var z: i32 = 0;
    while (z < grid.tile_count_z) : (z += 1) {
        var x: i32 = 0;
        while (x < grid.tile_count_x) : (x += 1) {
            const tile = try zrecast.PolyMesh.bakeTile(config, geometry, grid, x, z, null, null, &failure);
            if (tile == null) continue;
            defer tile.?.deinit();
            const bytes = try zrecast.buildTileData(tile.?, x, z, 0, null, &failure);
            defer bytes.deinit();
            tiled.update(bytes.bytes);
        }
    }
    return hexDigest(tiled);
}

/// Authored: all three volume shapes and a flag table, so the cook covers
/// the point-in-polygon test, the radius comparison and the box bound as
/// well as the pipeline they sit in.
fn cookAuthoredDigest() ![64]u8 {
    var failure: zrecast.Failure = .{};
    var authored = std.crypto.hash.sha2.Sha256.init(.{});
    var table = @as([c.max_areas]u16, @splat(0));
    table[zrecast.area_walkable] = zrecast.poly_flag_walkable;
    table[@intCast(marked_area)] = marked_flag;

    const diamond = [_]f32{ -7, 0, -3, -5, 0, -5, -3, 0, -3, -5, 0, -1 };
    const volumes = [_]zrecast.AreaVolume{
        try zrecast.convexVolume(marked_area, -1, 2, &diamond, &failure),
        bandVolume(marked_area),
        zrecast.cylinderVolume(zrecast.area_null, -1, 2, .{ 6, -8 }, 2),
    };
    const poly = try zrecast.PolyMesh.bake(
        zrecast.defaultConfig(),
        fixtureMesh(),
        .{ .volumes = &volumes, .area_flags = &table },
        null,
        &failure,
    );
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    authored.update(image.bytes);
    return hexDigest(authored);
}

// The determinism claim, scoped to what is measured. One target cooking
// twice gets the same bytes — asserted here, on every target that runs the
// suite. Targets sharing a C library also agree; `bay determinism` cooks
// on both architectures of musl and glibc and compares. Two DIFFERENT C
// libraries may disagree: upstream sorts BV items, holes and diagonals with
// qsort, and ties fall to the implementation — docs/design.md has the entry.
test "a cook is deterministic" {
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const untiled = try cookUntiledDigest();
    const tiled = try cookTiledDigest();
    const authored = try cookAuthoredDigest();

    try std.testing.expectEqualStrings(&untiled, &(try cookUntiledDigest()));
    try std.testing.expectEqualStrings(&tiled, &(try cookTiledDigest()));
    try std.testing.expectEqualStrings(&authored, &(try cookAuthoredDigest()));

    // `bay determinism` sets this and collects the three lines to compare
    // across targets; without it the test stays quiet, since the build runner
    // presents any test stderr under a spurious "failed command" banner.
    if (std.testing.environ.getAlloc(gpa, "ZRECAST_COOK_DIGESTS")) |value| {
        defer gpa.free(value);
        std.debug.print(
            "\ncook digest untiled  {s}\ncook digest tiled    {s}\ncook digest authored {s}\n",
            .{ untiled, tiled, authored },
        );
    } else |_| {}
}

//=============================================================================
// Serialisation
//=============================================================================

test "a navmesh survives a round trip through bytes" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();

    const built = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer built.deinit();

    const image = try built.serialize(&failure);
    defer image.deinit();
    const bytes = image.bytes;
    try std.testing.expect(bytes.len > 0);
    try zrecast.validate(.init(bytes), &failure);

    const loaded = try zrecast.NavMesh.initFromBytes(.init(bytes), &failure);
    defer loaded.deinit();

    try std.testing.expectEqual(built.polyCount(), loaded.polyCount());
    try std.testing.expect(loaded.polyCount() > 0);

    const a = try built.bounds(&failure);
    const b = try loaded.bounds(&failure);
    for (a[0], b[0]) |x, y| try std.testing.expectEqual(x, y);
    for (a[1], b[1]) |x, y| try std.testing.expectEqual(x, y);

    // Re-serialising the reloaded mesh must reproduce the same bytes: anything
    // else means the loader is mutating what it was handed.
    const again = try loaded.serialize(&failure);
    defer again.deinit();
    try std.testing.expectEqualSlices(u8, bytes, again.bytes);

    // A lone tile is a 1x1 grid rather than a separate mode, so the tile entry
    // points have to find it — on a mesh that was loaded from bytes just as on
    // one that was built. A loaded mesh that reported no grid would answer
    // "outside the grid" for the only tile it holds.
    for ([_]zrecast.NavMesh{ built, loaded }) |mesh| {
        try std.testing.expectEqual(@as(u32, 1), mesh.tileCount());
        const ref = (try mesh.tileRefAt(0, 0, 0, &failure)).?;
        const tile_bounds = try mesh.tileBounds(ref, &failure);
        const mesh_bounds = try mesh.bounds(&failure);
        for (tile_bounds[0], mesh_bounds[0]) |x, y| try std.testing.expectEqual(x, y);
        for (tile_bounds[1], mesh_bounds[1]) |x, y| try std.testing.expectEqual(x, y);
    }
}

test "an image survives a round trip through the opposite byte order" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();

    const foreign = try zrecast.swapImageEndian(.init(image.bytes), true, &failure);
    defer foreign.deinit();

    // Really the other byte order, not a copy: the header's magic is the first
    // four bytes, and swapping it is what makes the image unreadable here.
    try std.testing.expectEqual(image.bytes.len, foreign.bytes.len);
    try std.testing.expect(!std.mem.eql(u8, image.bytes, foreign.bytes));
    try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(foreign.bytes), &failure));
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        zrecast.NavMesh.initFromBytes(.init(foreign.bytes), &failure),
    );

    // And back again, byte for byte. A swap that lost or reordered anything
    // would show up here rather than as a navmesh that loads and misbehaves.
    const home = try zrecast.swapImageEndian(.init(foreign.bytes), false, &failure);
    defer home.deinit();
    try std.testing.expectEqualSlices(u8, image.bytes, home.bytes);

    // The input is never touched, whichever direction was asked for.
    const again = try mesh.serialize(&failure);
    defer again.deinit();
    try std.testing.expectEqualSlices(u8, again.bytes, image.bytes);

    // Nonsense in either direction is refused rather than swapped.
    var junk = @as([256]u8, @splat(0xAB));
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        zrecast.swapImageEndian(.init(&junk), true, &failure),
    );
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        zrecast.swapImageEndian(.init(&junk), false, &failure),
    );
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        zrecast.swapImageEndian(.init(image.bytes[0..8]), true, &failure),
    );
}

test "every field of an image is swapped, an off-mesh connection's user id with the rest" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // A swap there and back cannot see a field neither half touches, so this
    // reads the swapped bytes themselves. See docs/design.md, Patches.
    const poly = try bakeFixture(null);
    defer poly.deinit();
    var link = wallJump(true);
    link.user_id = 0x11223344;
    const links = [_]zrecast.OffMeshConnection{link};
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = &links }, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    const foreign = try zrecast.swapImageEndian(.init(image.bytes), true, &failure);
    defer foreign.deinit();

    // One dtOffMeshConnection: seven floats, the polygon's index, two single
    // bytes, and the user id.
    const layout = try zrecast.tileLayout(.init(image.bytes), &failure);
    try std.testing.expectEqual(@as(usize, 36), layout.off_mesh_cons.len);
    const native = layout.off_mesh_cons.of(image.bytes)[0..36];
    const swapped = layout.off_mesh_cons.of(foreign.bytes)[0..36];
    try std.testing.expectEqual(link.user_id, std.mem.bytesToValue(u32, native[32..36]));
    for (0..7) |i| {
        try std.testing.expectEqual(@byteSwap(std.mem.bytesToValue(u32, native[i * 4 ..][0..4])), std.mem.bytesToValue(u32, swapped[i * 4 ..][0..4]));
    }
    try std.testing.expectEqual(@byteSwap(std.mem.bytesToValue(u16, native[28..30])), std.mem.bytesToValue(u16, swapped[28..30]));
    try std.testing.expectEqualSlices(u8, native[30..32], swapped[30..32]);
    try std.testing.expectEqual(@byteSwap(link.user_id), std.mem.bytesToValue(u32, swapped[32..36]));
}

test "every truncation of a valid navmesh image is rejected" {
    var failure: zrecast.Failure = .{};
    // The dangerous case is not random bytes — the magic check catches those.
    // It is a VALID image cut short: the header passes, and then Detour derives
    // eight array pointers from counts that describe more data than exists.
    // dtNavMesh::init never compares those against the length it was given, so
    // without the size check here every one of these is an out-of-bounds read.
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    const bytes = image.bytes;

    var len: usize = 0;
    while (len < bytes.len) : (len += 1) {
        if (zrecast.validate(.init(bytes[0..len]), &failure)) |_| {
            std.debug.print("truncated image accepted at {d} bytes\n", .{len});
            return error.TestUnexpectedResult;
        } else |_| {}
        if (zrecast.NavMesh.initFromBytes(.init(bytes[0..len]), &failure)) |loaded| {
            loaded.deinit();
            std.debug.print("truncated image loaded at {d} bytes\n", .{len});
            return error.TestUnexpectedResult;
        } else |_| {}
    }

    // And the whole image must still load, so the test cannot pass by
    // rejecting everything.
    const whole = try zrecast.NavMesh.initFromBytes(.init(bytes), &failure);
    whole.deinit();
}

/// Copies a seed out of every test allocator. Under the fuzzer each input has
/// an allocator of its own and the property's seeds outlive them all, so they
/// live in pages instead.
fn keep(bytes: []const u8) ![]const u8 {
    return std.heap.page_allocator.dupe(u8, bytes);
}

fn release(bytes: []const u8) void {
    std.heap.page_allocator.free(bytes);
}

/// A case's bytes: a seed mutated, or bytes of its own, at an odd address,
/// because a host's bytes have any alignment.
fn caseBytes(case: *shakedown.Case, seeds: []const []const u8) ![]u8 {
    var longest: usize = 0;
    for (seeds) |seed| longest = @max(longest, seed.len);
    // The mutation adds at most eight bytes to a seed.
    const storage = try case.gpa.alignedAlloc(u8, .@"2", longest + 9);
    return shakedown.gen.mutated(case.source, storage[1..], seeds);
}

/// The fixture's navmesh image and a point on it, for the image property.
const ImageSeed = struct {
    image: []const u8,
    anchor: [3]f32,
    /// Cases run, and those whose bytes loaded and reached the queries.
    cases: u32 = 0,
    loaded: u32 = 0,

    const extents = [3]f32{ 100, 100, 100 };

    fn init() !ImageSeed {
        var failure: zrecast.Failure = .{};
        zrecast.setAllocator(std.testing.allocator);
        defer zrecast.resetAllocator();
        const poly = try bakeFixture(null);
        defer poly.deinit();
        const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
        defer mesh.deinit();
        const image = try mesh.serialize(&failure);
        defer image.deinit();
        const query = try zrecast.NavMeshQuery.init(mesh, 256, &failure);
        defer query.deinit();
        // A point on the pristine mesh, so a mutant's queries start from
        // coordinates that mean something.
        const filter = try zrecast.QueryFilter.initDefault(&failure);
        defer filter.deinit();
        const anchor = try query.findNearestPoly(.{ 0, 0, 0 }, extents, filter, &failure);
        if (anchor.ref == null) return error.OffMesh;
        return .{ .image = try keep(image.bytes), .anchor = anchor.point };
    }

    fn deinit(seed: ImageSeed) void {
        release(seed.image);
    }
};

/// Any bytes as a navmesh image: the validator, the loader, the layout, the
/// byte-order swap and the queries over whatever loads.
fn anyImage(seed: *ImageSeed, case: *shakedown.Case) !void {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const bytes = try caseBytes(case, &.{seed.image});
    seed.cases += 1;

    const valid = if (zrecast.validate(.init(bytes), &failure)) |_| true else |_| false;

    // Every range the layout names is inside the bytes, and an image the
    // validator accepts has one.
    if (zrecast.tileLayout(.init(bytes), &failure)) |layout| {
        inline for (@typeInfo(zrecast.TileLayout).@"struct".field_names) |name| {
            const field = @field(layout, name);
            if (@TypeOf(field) == zrecast.Range) {
                if (field.offset > bytes.len or field.len > bytes.len - field.offset) return error.RangeOutsideImage;
            }
        }
        if (layout.total_size > bytes.len) return error.RangeOutsideImage;
    } else |_| if (valid) return error.NoLayoutForValidImage;

    // A valid image swaps to the other byte order and back byte for byte,
    // and whatever swaps into this one's order is an image it can load.
    if (valid) {
        const foreign = try zrecast.swapImageEndian(.init(bytes), true, &failure);
        defer foreign.deinit();
        const home = try zrecast.swapImageEndian(.init(foreign.bytes), false, &failure);
        defer home.deinit();
        try std.testing.expectEqualSlices(u8, bytes, home.bytes);
    }
    if (zrecast.swapImageEndian(.init(bytes), false, &failure)) |native| {
        defer native.deinit();
        try zrecast.validate(.init(native.bytes), &failure);
    } else |_| {}

    // Nothing the validator refuses loads.
    const loaded = zrecast.NavMesh.initFromBytes(.init(bytes), &failure) catch return;
    defer loaded.deinit();
    if (!valid) return error.LoadedInvalidImage;
    seed.loaded += 1;

    // A refusal is an accepted answer to every query; reaching it without a
    // fault is the property, and the sanitizer and the leak check are what
    // would object.
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const query = try zrecast.NavMeshQuery.init(loaded, 256, &failure);
    defer query.deinit();
    const near = query.findNearestPoly(seed.anchor, ImageSeed.extents, filter, &failure) catch return;
    const ref = near.ref orelse return;
    var corridor: [64]zrecast.PolyRef = undefined;
    const path = query.findPath(ref, ref, near.point, seed.anchor, filter, &corridor, &failure) catch return;
    var corners: [16][3]f32 = undefined;
    _ = query.findStraightPath(near.point, seed.anchor, corridor[0..path.len], .{}, &corners, null, null, &failure) catch {};
    _ = query.raycast(ref, near.point, seed.anchor, filter, .{}, null, null, &failure) catch {};
    _ = query.moveAlongSurface(ref, near.point, seed.anchor, filter, null, &failure) catch {};
}

test "any bytes as a navmesh image are refused, or load and answer every query" {
    // Most of the validator's interior checks were FOUND by fuzzing, not by
    // reading Detour: a development campaign of random mutations surfaced
    // three holes the hand-written checks had missed. This is that fuzzer as
    // a property, and under `bay fuzz` Zig's fuzzer drives it.
    var seed = try ImageSeed.init();
    defer seed.deinit();
    try shakedown.check(std.testing.allocator, &seed, anyImage, .{ .cases = 2000 });

    // A property whose mutants all die at the magic check exercises nothing.
    // Measured with seeds 1, 2 and 3: 642, 680 and 651 of the 2000 cases load
    // and reach the queries. The floor is half that on purpose, to notice the
    // share collapsing rather than to pin it. The fuzzer's inputs are its
    // own, so it is not held to it.
    if (!builtin.fuzz) try std.testing.expect(seed.loaded * 6 >= seed.cases);
}

test "a navmesh image with a doctored header is rejected" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    const original = image.bytes;

    // Field offsets in Detour's dtMeshHeader. Anchored by the two assertions
    // below: if the struct ever moves, magic and version stop reading as
    // themselves and this test fails before it can patch the wrong bytes.
    const off_magic = 0;
    const off_version = 4;
    const off_poly_count = 24;
    const off_vert_count = 28;
    const off_max_link_count = 32;
    const off_detail_mesh_count = 36;
    const off_off_mesh_con_count = 52;
    const off_off_mesh_base = 56;
    const off_bmin = 72;
    const off_bmax = 84;
    const off_bv_quant_factor = 96;
    const off_x = 8;
    const off_y = 12;
    const off_layer = 16;
    const dt_navmesh_magic: i32 = ('D' << 24) | ('N' << 16) | ('A' << 8) | 'V';

    try std.testing.expectEqual(
        dt_navmesh_magic,
        std.mem.readInt(i32, original[off_magic..][0..4], .little),
    );
    try std.testing.expectEqual(
        zrecast.dataVersion(),
        std.mem.readInt(i32, original[off_version..][0..4], .little),
    );

    const copy = try gpa.alloc(u8, original.len);
    defer gpa.free(copy);

    const Case = struct {
        name: []const u8,
        offset: usize,
        value: i32,
        expected: zrecast.Error,
        /// The patch leaves a well-formed tile image that only a *lone* tile
        /// may not be. `validate` answers whether the bytes are loadable at
        /// all, so it accepts these; `initFromBytes` builds a mesh with no
        /// neighbours and refuses them. Asserting both directions is what keeps
        /// the split honest instead of letting a check quietly disappear.
        lone_tile_only: bool = false,
    };
    const cases = [_]Case{
        .{ .name = "wrong magic", .offset = off_magic, .value = 0x1234, .expected = zrecast.Error.BadFormat },
        .{ .name = "future version", .offset = off_version, .value = 9999, .expected = zrecast.Error.UnsupportedVersion },
        .{ .name = "zero polygons", .offset = off_poly_count, .value = 0, .expected = zrecast.Error.BadFormat },
        .{ .name = "negative polygons", .offset = off_poly_count, .value = -1, .expected = zrecast.Error.BadFormat },
        .{ .name = "absurd polygons", .offset = off_poly_count, .value = 1 << 30, .expected = zrecast.Error.BadFormat },
        .{ .name = "too few vertices", .offset = off_vert_count, .value = 2, .expected = zrecast.Error.BadFormat },
        // maxLinkCount == 0 makes addTile write links[-1] before it ever looks
        // at the data. That write happens in every build configuration.
        .{ .name = "zero links", .offset = off_max_link_count, .value = 0, .expected = zrecast.Error.BadFormat },
        .{ .name = "detail mesh count mismatch", .offset = off_detail_mesh_count, .value = 1, .expected = zrecast.Error.BadFormat },
        // A connection claimed by a header whose offMeshBase still equals
        // polyCount: the ground and off-mesh spans no longer add up to the
        // polygon count, and the header check refuses that.
        .{ .name = "off-mesh connections claimed", .offset = off_off_mesh_con_count, .value = 1, .expected = zrecast.Error.BadFormat },
        .{ .name = "negative off-mesh count", .offset = off_off_mesh_con_count, .value = -1, .expected = zrecast.Error.BadFormat },
        .{ .name = "off-mesh base out of range", .offset = off_off_mesh_base, .value = 1 << 20, .expected = zrecast.Error.BadFormat },
        // A grid position is legitimate on a tile of a grid and impossible on a
        // lone one, so these are refused by the loader rather than by the
        // format check. A negative coordinate is neither: it would reach
        // getNeighbourTilesAt's `nx--` at INT_MIN, so both layers refuse it.
        .{ .name = "tile x set", .offset = off_x, .value = 1, .expected = zrecast.Error.BadFormat, .lone_tile_only = true },
        .{ .name = "tile y at INT_MIN", .offset = off_y, .value = -2147483648, .expected = zrecast.Error.BadFormat },
        .{ .name = "tile y negative", .offset = off_y, .value = -1, .expected = zrecast.Error.BadFormat },
        .{ .name = "tile x past the coordinate ceiling", .offset = off_x, .value = 1048577, .expected = zrecast.Error.BadFormat },
        .{ .name = "tile layer set", .offset = off_layer, .value = 3, .expected = zrecast.Error.BadFormat, .lone_tile_only = true },
        .{ .name = "tile layer past 255", .offset = off_layer, .value = 256, .expected = zrecast.Error.BadFormat },
    };

    // The float fields, which no integer patch reaches. Every one of these
    // feeds a float-to-integer conversion inside Detour on the query path.
    const FloatCase = struct {
        name: []const u8,
        offset: usize,
        value: f32,
    };
    const float_cases = [_]FloatCase{
        // bvQuantFactor scales a clamped extent into an unsigned short on every
        // single query (DetourNavMeshQuery.cpp:759).
        .{ .name = "huge quantisation factor", .offset = off_bv_quant_factor, .value = 1e30 },
        .{ .name = "zero quantisation factor", .offset = off_bv_quant_factor, .value = 0 },
        .{ .name = "negative quantisation factor", .offset = off_bv_quant_factor, .value = -1 },
        .{ .name = "NaN quantisation factor", .offset = off_bv_quant_factor, .value = std.math.nan(f32) },
        // Opposite extremes make bmax - bmin overflow to infinity, which then
        // propagates into the same conversion.
        .{ .name = "bmin at -3e38", .offset = off_bmin, .value = -3e38 },
        .{ .name = "bmax at +3e38", .offset = off_bmax, .value = 3e38 },
        .{ .name = "NaN in bmin", .offset = off_bmin, .value = std.math.nan(f32) },
        .{ .name = "infinite bmax", .offset = off_bmax, .value = std.math.inf(f32) },
        // bmin above bmax on one axis.
        .{ .name = "inverted bounds", .offset = off_bmin, .value = 1e9 },
    };

    for (cases) |case| {
        @memcpy(copy, original);
        std.mem.writeInt(i32, copy[case.offset..][0..4], case.value, .little);
        if (case.lone_tile_only) {
            zrecast.validate(.init(copy), &failure) catch |e| {
                std.debug.print("case '{s}' is a well-formed tile and was rejected\n", .{case.name});
                return e;
            };
        } else {
            expectRefusal(case.expected, &failure, zrecast.validate(.init(copy), &failure)) catch |e| {
                std.debug.print("case '{s}' was not rejected as expected\n", .{case.name});
                return e;
            };
        }
        expectRefusal(case.expected, &failure, zrecast.NavMesh.initFromBytes(.init(copy), &failure)) catch |e| {
            std.debug.print("case '{s}' loaded despite validation\n", .{case.name});
            return e;
        };
    }

    for (float_cases) |case| {
        @memcpy(copy, original);
        @memcpy(copy[case.offset..][0..4], std.mem.asBytes(&case.value));
        expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure)) catch |e| {
            std.debug.print("float case '{s}' was not rejected\n", .{case.name});
            return e;
        };
        expectRefusal(
            zrecast.Error.BadFormat,
            &failure,
            zrecast.NavMesh.initFromBytes(.init(copy), &failure),
        ) catch |e| {
            std.debug.print("float case '{s}' loaded despite validation\n", .{case.name});
            return e;
        };
    }

    // The untouched copy must still load, proving the loops above rejected the
    // patches and not the fixture.
    @memcpy(copy, original);
    const good = try zrecast.NavMesh.initFromBytes(.init(copy), &failure);
    good.deinit();
}

test "an image whose polygons lie about their own shape is rejected" {
    var failure: zrecast.Failure = .{};
    // A self-consistent header with one polygon's vertCount set to 200: it
    // passes every count check and would overrun Detour's fixed stack array.
    // See docs/design.md, Known upstream behaviour: `dtPoly::vertCount`.
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    const original = image.bytes;

    // Layout of a tile image, mirroring dtNavMesh::addTile. Anchored below by
    // reading the polygon's real corner count back and checking it is sane, so
    // a struct change fails here rather than patching arbitrary bytes.
    const header_size = 100;
    const vert_count = std.mem.readInt(i32, original[28..][0..4], .little);
    const poly_count = std.mem.readInt(i32, original[24..][0..4], .little);
    const verts_size: usize = @intCast((12 * vert_count + 3) & ~@as(i32, 3));
    const polys_at = header_size + verts_size;
    const sizeof_poly = 32;
    const off_poly_vert_count = 30; // dtPoly::vertCount
    const off_poly_verts = 4; // dtPoly::verts[0]
    const off_poly_area_and_type = 31; // dtPoly::areaAndtype
    const off_poly_neis = 16; // dtPoly::neis[0]

    try std.testing.expect(poly_count >= 1);
    try std.testing.expect(vert_count >= 3);
    const real_corners = original[polys_at + off_poly_vert_count];
    try std.testing.expect(real_corners >= 3 and real_corners <= 6);

    const copy = try gpa.alloc(u8, original.len);
    defer gpa.free(copy);

    // Offsets of the remaining arrays, for the neighbour and detail cases.
    const links_at = polys_at + @as(usize, @intCast(poly_count)) * sizeof_poly;
    const max_link_count = std.mem.readInt(i32, original[32..][0..4], .little);
    const links_size: usize = @intCast((12 * max_link_count + 3) & ~@as(i32, 3));
    const detail_meshes_at = links_at + links_size;
    const detail_meshes_size: usize = @intCast((12 * poly_count + 3) & ~@as(i32, 3));
    const detail_verts_at = detail_meshes_at + detail_meshes_size;
    const detail_vert_count = std.mem.readInt(i32, original[40..][0..4], .little);
    const detail_verts_size: usize = @intCast((12 * detail_vert_count + 3) & ~@as(i32, 3));
    const detail_tris_at = detail_verts_at + detail_verts_size;
    const detail_tri_count = std.mem.readInt(i32, original[44..][0..4], .little);
    try std.testing.expect(detail_tri_count >= 1);
    try std.testing.expect(detail_tris_at + 4 <= original.len);

    const Byte = struct {
        name: []const u8,
        offset: usize,
        value: u8,
        /// Well formed as a tile of a grid, impossible only on a lone tile.
        lone_tile_only: bool = false,
    };
    const cases = [_]Byte{
        // The stack overrun.
        .{ .name = "vertCount 200", .offset = polys_at + off_poly_vert_count, .value = 200 },
        .{ .name = "vertCount 7", .offset = polys_at + off_poly_vert_count, .value = 7 },
        .{ .name = "vertCount 0", .offset = polys_at + off_poly_vert_count, .value = 0 },
        // A corner index past the vertex array.
        .{ .name = "corner index out of range", .offset = polys_at + off_poly_verts, .value = 0xff },
        // A ground polygon claiming to be an off-mesh connection sends
        // closestPointOnPoly down its two-vertex segment path instead.
        .{ .name = "polygon type off-mesh", .offset = polys_at + off_poly_area_and_type, .value = (1 << 6) | 63 },
        // A neighbour index past the polygon count. connectIntLinks launders it
        // into a link reference, and every traversal query then resolves that
        // reference with getTileAndPolyByRefUnsafe, which indexes tile->polys
        // and checks nothing — so this is the same stack overrun as a doctored
        // vertCount, reached the long way round. The low byte is enough: the
        // fixture has few polygons, so 0xfe is already out of range.
        .{ .name = "neighbour index out of range", .offset = polys_at + off_poly_neis, .value = 0xfe },
        // A portal edge to an adjacent tile. Legitimate on a tile of a grid, so
        // the format check accepts it and the lone-tile loader refuses it.
        .{ .name = "external link on a lone tile", .offset = polys_at + off_poly_neis + 1, .value = 0x80, .lone_tile_only = true },
    };

    for (cases) |case| {
        @memcpy(copy, original);
        copy[case.offset] = case.value;
        if (case.lone_tile_only) {
            zrecast.validate(.init(copy), &failure) catch |e| {
                std.debug.print("interior case '{s}' is a well-formed tile and was rejected\n", .{case.name});
                return e;
            };
        } else {
            expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure)) catch |e| {
                std.debug.print("interior case '{s}' was not rejected\n", .{case.name});
                return e;
            };
        }
        expectRefusal(
            zrecast.Error.BadFormat,
            &failure,
            zrecast.NavMesh.initFromBytes(.init(copy), &failure),
        ) catch |e| {
            std.debug.print("interior case '{s}' loaded despite validation\n", .{case.name});
            return e;
        };
    }

    // A portal whose side code is none of the four dtCreateNavMeshData emits
    // (4, 2, 0 and 6 — DetourNavMeshBuilder.cpp:534-540). connectExtLinks
    // matches only those (DetourNavMesh.cpp:312), so such an edge could never
    // link to anything and no real bake produces one. Two bytes rather than
    // one, because the flag and the side share a u16.
    @memcpy(copy, original);
    std.mem.writeInt(u16, copy[polys_at + off_poly_neis ..][0..2], 0x8000 | 3, .little);
    try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure));
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        zrecast.NavMesh.initFromBytes(.init(copy), &failure),
    );

    // Detail edge flags with no boundary bit anywhere.
    // closestPointOnDetailEdges instantiated with onlyBoundary = true skips
    // every triangle that has none, then lerps through the null pointers it
    // never assigned. Clearing one triangle is not enough — the check is per
    // sub-mesh — so this clears the flag byte of every detail triangle.
    @memcpy(copy, original);
    for (0..@as(usize, @intCast(detail_tri_count))) |i| {
        copy[detail_tris_at + i * 4 + 3] = 0;
    }
    try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure));
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        zrecast.NavMesh.initFromBytes(.init(copy), &failure),
    );

    // A NaN vertex coordinate. Every distance comparison against it is false,
    // so closestPointOnDetailEdges never records a nearest edge and lerps
    // through the null pointers it left unassigned.
    for ([_]f32{ std.math.nan(f32), std.math.inf(f32), 1e30 }) |poison| {
        @memcpy(copy, original);
        @memcpy(copy[header_size..][0..4], std.mem.asBytes(&poison));
        try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure));
    }
    // And one in the detail vertex array, which is a separate loop.
    if (detail_vert_count > 0) {
        @memcpy(copy, original);
        const poison = std.math.nan(f32);
        @memcpy(copy[detail_verts_at..][0..4], std.mem.asBytes(&poison));
        try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure));
    }

    // A second corner index, on the last polygon rather than the first, so the
    // pass is shown to walk the whole array and not just its head.
    @memcpy(copy, original);
    const last_poly = polys_at + sizeof_poly * @as(usize, @intCast(poly_count - 1));
    copy[last_poly + off_poly_verts] = 0xff;
    try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure));

    // Positive control: the untouched image must still load and still answer a
    // query, or every rejection above proves nothing.
    @memcpy(copy, original);
    const good = try zrecast.NavMesh.initFromBytes(.init(copy), &failure);
    defer good.deinit();
    const query = try zrecast.NavMeshQuery.init(good, 2048, &failure);
    defer query.deinit();
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const near = try query.findNearestPoly(fixture.start, search_extents, filter, &failure);
    try std.testing.expect(near.ref != null);
}

//=============================================================================
// Queries
//=============================================================================

/// Bake, build and load a navmesh plus a query, as a runtime would.
const World = struct {
    poly: zrecast.PolyMesh,
    mesh: zrecast.NavMesh,
    query: zrecast.NavMeshQuery,
    filter: zrecast.QueryFilter,

    fn init() !World {
        var failure: zrecast.Failure = .{};
        const poly = try bakeFixture(null);
        errdefer poly.deinit();
        const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
        errdefer mesh.deinit();
        const query = try zrecast.NavMeshQuery.init(mesh, 2048, &failure);
        errdefer query.deinit();
        const filter = try zrecast.QueryFilter.initDefault(&failure);
        return .{ .poly = poly, .mesh = mesh, .query = query, .filter = filter };
    }

    fn deinit(self: World) void {
        self.filter.deinit();
        self.query.deinit();
        self.mesh.deinit();
        self.poly.deinit();
    }
};

//=============================================================================
// Tiles
//=============================================================================

/// The tiled bake config. 32 voxels at the default 0.3 m cell size puts a tile
/// edge at 9.6 m, which divides the fixture's 20 m ground plane into several
/// tiles and leaves the island at (40, 40) in one of its own, with empty tiles
/// between. That mixture is the point: it exercises a stitched interior and the
/// empty-tile path in the same bake.
fn tiledConfig() zrecast.Config {
    var config = zrecast.defaultConfig();
    config.tile_size = 32;
    return config;
}

/// A tiled navmesh with every non-empty tile of the fixture resident.
const TiledWorld = struct {
    mesh: zrecast.NavMesh,
    query: zrecast.NavMeshQuery,
    filter: zrecast.QueryFilter,
    grid: zrecast.TileGrid,
    baked: u32,
    empty: u32,

    fn init() !TiledWorld {
        var failure: zrecast.Failure = .{};
        const config = tiledConfig();
        const geometry = fixtureMesh();
        const grid = try zrecast.tileGrid(config, geometry, &failure);

        const mesh = try zrecast.NavMesh.initTiled(
            grid,
            @intCast(grid.tile_count_x * grid.tile_count_z),
            1 << 14,
            &failure,
        );
        errdefer mesh.deinit();

        var baked: u32 = 0;
        var empty: u32 = 0;
        var z: i32 = 0;
        while (z < grid.tile_count_z) : (z += 1) {
            var x: i32 = 0;
            while (x < grid.tile_count_x) : (x += 1) {
                const tile = try zrecast.PolyMesh.bakeTile(config, geometry, grid, x, z, null, null, &failure);
                if (tile == null) {
                    empty += 1;
                    continue;
                }
                defer tile.?.deinit();
                const bytes = try zrecast.buildTileData(tile.?, x, z, 0, null, &failure);
                defer bytes.deinit();
                _ = try mesh.addTile(.init(bytes.bytes), &failure);
                baked += 1;
            }
        }

        const query = try zrecast.NavMeshQuery.init(mesh, 4096, &failure);
        errdefer query.deinit();
        const filter = try zrecast.QueryFilter.initDefault(&failure);
        return .{
            .mesh = mesh,
            .query = query,
            .filter = filter,
            .grid = grid,
            .baked = baked,
            .empty = empty,
        };
    }

    fn deinit(self: TiledWorld) void {
        self.filter.deinit();
        self.query.deinit();
        self.mesh.deinit();
    }
};

test "the tile grid covers the geometry and divides it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = tiledConfig();
    const grid = try zrecast.tileGrid(config, fixtureMesh(), &failure);

    try std.testing.expect(grid.tile_count_x > 1);
    try std.testing.expect(grid.tile_count_z > 1);
    try std.testing.expectApproxEqAbs(
        @as(f32, @floatFromInt(config.tile_size)) * config.cell_size,
        grid.tile_world_size,
        1e-4,
    );
    // The grid has to reach every corner of the input, or a tile of geometry
    // would simply never be baked.
    for (0..3) |i| try std.testing.expect(grid.origin[i] <= grid.extent_max[i]);
    const covered_x = grid.origin[0] +
        @as(f32, @floatFromInt(grid.tile_count_x)) * grid.tile_world_size;
    const covered_z = grid.origin[2] +
        @as(f32, @floatFromInt(grid.tile_count_z)) * grid.tile_world_size;
    try std.testing.expect(covered_x >= grid.extent_max[0]);
    try std.testing.expect(covered_z >= grid.extent_max[2]);

    // A single-tile config has no grid, and saying so is better than returning
    // a one-by-one one nobody asked for.
    var solo = zrecast.defaultConfig();
    solo.tile_size = 0;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.tileGrid(solo, fixtureMesh(), &failure),
    );
}

test "a tiled bake fills some tiles and leaves the rest empty, without failing" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();

    // Both halves matter. Several tiles carrying geometry proves the bake is
    // really tiled rather than one tile wearing a grid; several holding nothing
    // proves an empty tile is a fact about the world rather than an error, which
    // is the contract zrcPolyMeshBake does not share.
    try std.testing.expect(world.baked >= 2);
    try std.testing.expect(world.empty >= 1);
    try std.testing.expectEqual(world.baked, world.mesh.tileCount());
    try std.testing.expect(world.mesh.maxTiles() >= world.baked);
    try std.testing.expect(world.mesh.polyCount() > 0);

    // The tiled mesh has to sit where the geometry does. Each tile is baked
    // over a padded window and Recast removes that padding again
    // (RecastContour.cpp:837-850); getting the padding wrong shifts every tile
    // by the same amount, so the tiles still stitch to each other and only
    // their agreement with the world is lost. Comparing against the untiled
    // bake of the same geometry is what notices.
    const solo = try bakeFixture(null);
    defer solo.deinit();
    const solo_info = try solo.info(&failure);
    const solo_bounds = [2][3]f32{ solo_info.bmin, solo_info.bmax };
    const tiled_bounds = try world.mesh.bounds(&failure);
    // x and z only: the tile grid is an xz grid. The minimum corner is exact,
    // since the grid's origin is the untiled bake's minimum and a tolerance
    // wider than a cell would miss a one-cell shift of the tile window; the
    // maximum covers whole tiles past the geometry, so only its direction holds.
    for ([_]usize{ 0, 2 }) |i| {
        try std.testing.expectApproxEqAbs(solo_bounds[0][i], tiled_bounds[0][i], 1e-3);
        try std.testing.expect(tiled_bounds[1][i] >= solo_bounds[1][i] - 0.5);
    }

    // Walking the slots finds exactly the resident tiles and nothing else, and
    // every reference it hands back resolves.
    var found: u32 = 0;
    for (0..world.mesh.maxTiles()) |slot| {
        const ref = try world.mesh.tileRefAtIndex(@intCast(slot), &failure) orelse continue;
        found += 1;
        const tile_bounds = try world.mesh.tileBounds(ref, &failure);
        for (0..3) |i| try std.testing.expect(tile_bounds[0][i] <= tile_bounds[1][i]);
    }
    try std.testing.expectEqual(world.baked, found);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileRefAtIndex(world.mesh.maxTiles(), &failure),
    );

    // A tiled navmesh is not one image. Detour has no container format for a
    // set of tiles and neither does this package, so the answer is an error
    // rather than the bytes of whichever tile happened to be first.
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.serialize(&failure));
}

test "a path crosses a tile boundary, and stops crossing when the tile is removed" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();

    // start and goal sit either side of the wall and, at a 9.6 m tile edge over
    // a 20 m plane, in different tiles. A path between them therefore has to
    // leave one tile and enter another, which it can only do through the portal
    // edges a tiled bake emits — so this fails if the border, the tile bounds or
    // the portal validation are wrong, not merely if tiling is missing.
    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const to = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try std.testing.expect(from.ref != null);
    try std.testing.expect(to.ref != null);

    const start_tile = try tileOf(world, fixture.start);
    const goal_tile = try tileOf(world, fixture.goal);
    try std.testing.expect(start_tile != goal_tile);

    var corridor: [256]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        from.ref.?,
        to.ref.?,
        from.point,
        to.point,
        world.filter,
        &corridor,
        &failure,
    );
    try std.testing.expect(path.len > 0);
    try std.testing.expect(!path.partial);
    try std.testing.expectEqual(to.ref.?, corridor[path.len - 1]);

    // Removing the goal's tile has to break the path. If it does not, the
    // corridor never crossed the boundary and the assertion above was passing
    // for the wrong reason.
    try world.mesh.removeTile(goal_tile, &failure);
    try std.testing.expectEqual(world.baked - 1, world.mesh.tileCount());

    const after = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try std.testing.expect(after.ref == null);
}

/// The reference of the tile holding a world-space point.
fn tileOf(world: TiledWorld, point: [3]f32) !zrecast.TileRef {
    var failure: zrecast.Failure = .{};
    const x: i32 = @intFromFloat(
        @floor((point[0] - world.grid.origin[0]) / world.grid.tile_world_size),
    );
    const z: i32 = @intFromFloat(
        @floor((point[2] - world.grid.origin[2]) / world.grid.tile_world_size),
    );
    return (try world.mesh.tileRefAt(x, z, 0, &failure)).?;
}

test "a tile can be found, measured, removed, and its reference then refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();

    const ref = try tileOf(world, fixture.start);
    const bounds = try world.mesh.tileBounds(ref, &failure);
    for (0..3) |i| try std.testing.expect(bounds[0][i] <= bounds[1][i]);
    // The tile has to contain the point it was looked up by.
    try std.testing.expect(bounds[0][0] <= fixture.start[0] and fixture.start[0] <= bounds[1][0]);
    try std.testing.expect(bounds[0][2] <= fixture.start[2] and fixture.start[2] <= bounds[1][2]);

    const before = world.mesh.tileCount();
    try world.mesh.removeTile(ref, &failure);
    try std.testing.expectEqual(before - 1, world.mesh.tileCount());

    // The slot is empty, and the reference that named it is stale. A stale
    // reference must be refused rather than resolved against whatever now
    // occupies the slot — dtNavMesh::removeTile would otherwise dereference a
    // null header for a slot that was never occupied at all.
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.removeTile(ref, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.tileBounds(ref, &failure));
}

test "the tile entry points refuse what they cannot place" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = tiledConfig();
    const geometry = fixtureMesh();
    const grid = try zrecast.tileGrid(config, geometry, &failure);

    // A tile that exists, so the failures below are about placement rather than
    // about the bytes.
    var tile: ?zrecast.PolyMesh = null;
    var tile_x: i32 = 0;
    var tile_z: i32 = 0;
    outer: while (tile_z < grid.tile_count_z) : (tile_z += 1) {
        tile_x = 0;
        while (tile_x < grid.tile_count_x) : (tile_x += 1) {
            tile = try zrecast.PolyMesh.bakeTile(config, geometry, grid, tile_x, tile_z, null, null, &failure);
            if (tile != null) break :outer;
        }
    }
    try std.testing.expect(tile != null);
    defer tile.?.deinit();

    const bytes = try zrecast.buildTileData(tile.?, tile_x, tile_z, 0, null, &failure);
    defer bytes.deinit();

    {
        const mesh = try zrecast.NavMesh.initTiled(grid, 1, 1 << 14, &failure);
        defer mesh.deinit();
        _ = try mesh.addTile(.init(bytes.bytes), &failure);
        // The same grid position twice.
        try expectRefusal(zrecast.Error.TileOccupied, &failure, mesh.addTile(.init(bytes.bytes), &failure));
        // A second, different position with no slot left for it.
        const elsewhere = try zrecast.buildTileData(tile.?, tile_x, tile_z + 1, 0, null, &failure);
        defer elsewhere.deinit();
        try expectRefusal(zrecast.Error.NavMeshFull, &failure, mesh.addTile(.init(elsewhere.bytes), &failure));
    }

    // A tile whose grid position lies outside the navmesh's grid is refused by
    // the format check, with the navmesh's own bounds as the admission.
    {
        const outside = try zrecast.buildTileData(tile.?, grid.tile_count_x, 0, 0, null, &failure);
        defer outside.deinit();
        const mesh = try zrecast.NavMesh.initTiled(grid, 4, 1 << 14, &failure);
        defer mesh.deinit();
        try expectRefusal(zrecast.Error.BadFormat, &failure, mesh.addTile(.init(outside.bytes), &failure));
        // Well formed all the same: the position is only wrong for this grid.
        try zrecast.validate(.init(outside.bytes), &failure);
    }

    // A tile of a grid is not a lone navmesh, and a lone navmesh has no tiles
    // to serialise as a set.
    {
        const portal_tile = try zrecast.buildTileData(tile.?, tile_x, tile_z, 0, null, &failure);
        defer portal_tile.deinit();
        try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.NavMesh.initFromBytes(.init(portal_tile.bytes), &failure));
    }

    // Out-of-range coordinates never reach Detour.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.buildTileData(tile.?, -1, 0, 0, null, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.buildTileData(tile.?, 0, 0, 256, null, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bakeTile(config, geometry, grid, grid.tile_count_x, 0, null, null, &failure),
    );
}

test "a grid that zrcTileGridCompute could not have produced is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = tiledConfig();
    const geometry = fixtureMesh();
    const good = try zrecast.tileGrid(config, geometry, &failure);

    // A grid is a value, so a host can store one in an asset and read back
    // something that is no longer one. Both halves of a tiled build check it,
    // and they fail differently if they do not: the bake turns a NaN origin
    // into an out-of-range float conversion inside Recast's rasteriser, and the
    // navmesh hands Detour a tile width it divides by.
    const doctored = [_]zrecast.TileGrid{
        blk: {
            var g = good;
            g.origin[0] = std.math.nan(f32);
            break :blk g;
        },
        blk: {
            var g = good;
            g.extent_max[1] = std.math.inf(f32);
            break :blk g;
        },
        blk: {
            var g = good;
            g.tile_world_size = 0;
            break :blk g;
        },
        blk: {
            var g = good;
            g.tile_count_x = 0;
            break :blk g;
        },
        blk: {
            var g = good;
            g.tile_count_z = -1;
            break :blk g;
        },
    };

    for (doctored) |grid| {
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.PolyMesh.bakeTile(config, geometry, grid, 0, 0, null, null, &failure),
        );
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.NavMesh.initTiled(grid, 4, 1 << 14, &failure),
        );
    }
}

/// Drives every stage by hand and hands back the polygon mesh they produce.
///
/// The parameters are the ones `buildCells` derives from `config`, which are
/// the ones `PolyMesh.bake` uses internally, so this is the same cook rather
/// than a similar one. The caller owns the result.
fn stagedCook(gpa: std.mem.Allocator, config: zrecast.Config, geometry: zrecast.TriMesh) !zrecast.PolyMesh {
    var failure: zrecast.Failure = .{};
    const cells = try zrecast.buildCells(config, &failure);
    const bounds = try zrecast.calcBounds(geometry, &failure);
    const grid = try zrecast.calcGridSize(bounds[0], bounds[1], config.cell_size, &failure);

    const field = try zrecast.Heightfield.init(
        null,
        grid.width,
        grid.height,
        bounds[0],
        bounds[1],
        config.cell_size,
        config.cell_height,
        &failure,
    );
    defer field.deinit();

    const tri_areas = try gpa.alloc(u8, geometry.tris.len / 3);
    defer gpa.free(tri_areas);
    @memset(tri_areas, zrecast.area_null);
    try zrecast.markWalkableTriangles(null, config.agent_max_slope, geometry, tri_areas, &failure);
    try field.rasterizeTriangles(null, geometry, tri_areas, cells.walkable_climb, &failure);

    if (config.filter_low_hanging_obstacles != c.c_false) {
        try field.filterLowHangingObstacles(null, cells.walkable_climb, &failure);
    }
    if (config.filter_ledge_spans != c.c_false) {
        try field.filterLedgeSpans(null, cells.walkable_height, cells.walkable_climb, &failure);
    }
    if (config.filter_walkable_low_height_spans != c.c_false) {
        try field.filterWalkableLowHeightSpans(null, cells.walkable_height, &failure);
    }

    const compact = try zrecast.CompactHeightfield.init(
        null,
        cells.walkable_height,
        cells.walkable_climb,
        field,
        &failure,
    );
    defer compact.deinit();
    if (cells.walkable_radius > 0) try compact.erode(null, cells.walkable_radius, &failure);

    switch (config.partition) {
        .watershed => {
            try compact.buildDistanceField(null, &failure);
            try compact.buildRegions(
                null,
                .watershed,
                cells.border_size,
                cells.min_region_area,
                cells.merge_region_area,
                &failure,
            );
        },
        .monotone, .layers => try compact.buildRegions(
            null,
            config.partition,
            cells.border_size,
            cells.min_region_area,
            cells.merge_region_area,
            &failure,
        ),
    }

    const contours = try zrecast.ContourSet.init(
        null,
        compact,
        cells.max_simplification_error,
        cells.max_edge_len,
        .{},
        &failure,
    );
    defer contours.deinit();

    const mesh = try zrecast.PolyMesh.initEmpty(&failure);
    errdefer mesh.deinit();
    try zrecast.polyMeshBuild(null, contours, cells.verts_per_poly, mesh, &failure);
    try zrecast.polyMeshBuildDetail(
        null,
        mesh,
        compact,
        cells.detail_sample_dist,
        cells.detail_sample_max_error,
        &failure,
    );

    // Recast leaves every flag zero, which no nonzero filter admits. A bake
    // assigns them from the area id; a hand-driven cook has to do the same or
    // the mesh is silently unreachable.
    const built = try mesh.info(&failure);
    const poly_count: usize = @intCast(built.poly_count);
    const areas = try gpa.alloc(u8, poly_count);
    defer gpa.free(areas);
    try mesh.polyAreas(0, areas, &failure);
    const flags = try gpa.alloc(u16, poly_count);
    defer gpa.free(flags);
    for (areas, flags) |area, *flag| {
        flag.* = if (area == zrecast.area_null) 0 else zrecast.poly_flag_walkable;
    }
    try mesh.setPolyFlags(0, flags, &failure);

    // Recast carries no agent dimensions and Detour demands three. A bake
    // quantises them to the voxel grid the mesh was actually built on rather
    // than to what was asked for.
    try mesh.setAgentDims(
        @as(f32, @floatFromInt(cells.walkable_height)) * config.cell_height,
        @as(f32, @floatFromInt(cells.walkable_radius)) * config.cell_size,
        @as(f32, @floatFromInt(cells.walkable_climb)) * config.cell_height,
        &failure,
    );
    return mesh;
}

test "the staged pipeline cooks the same bytes a bake does" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const geometry = fixtureMesh();

    // The strongest statement the staged pipeline can make: not that it
    // produces a usable mesh, but that it produces the same asset. Anything
    // wired in the wrong order, given the wrong parameter, or quantised
    // differently moves at least one byte of the serialised tile.
    for ([_]zrecast.Partition{ .watershed, .monotone, .layers }) |mode| {
        var config = zrecast.defaultConfig();
        config.partition = mode;

        const baked = try zrecast.PolyMesh.bake(config, geometry, null, null, &failure);
        defer baked.deinit();
        const baked_mesh = try zrecast.NavMesh.initFromPolyMesh(baked, null, &failure);
        defer baked_mesh.deinit();
        const baked_image = try baked_mesh.serialize(&failure);
        defer baked_image.deinit();

        const staged = try stagedCook(gpa, config, geometry);
        defer staged.deinit();
        const staged_mesh = try zrecast.NavMesh.initFromPolyMesh(staged, null, &failure);
        defer staged_mesh.deinit();
        const staged_image = try staged_mesh.serialize(&failure);
        defer staged_image.deinit();

        try std.testing.expectEqualSlices(u8, baked_image.bytes, staged_image.bytes);
    }
}

test "a hand-built mesh with no flags is a navmesh no query can cross" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = zrecast.defaultConfig();
    const geometry = fixtureMesh();

    // The staged cook minus its one non-Recast step. Recast allocates the flag
    // array and memsets it to zero, and dtCreateNavMeshData copies it
    // verbatim, so the tile is well formed and every polygon is invisible to
    // the default filter. That is a confusing way to get an empty path, and
    // the difference between the two meshes below is exactly the step that
    // avoids it.
    const mesh = try stagedCook(gpa, config, geometry);
    defer mesh.deinit();
    const info = try mesh.info(&failure);
    const zeros = try gpa.alloc(u16, @intCast(info.poly_count));
    defer gpa.free(zeros);
    @memset(zeros, 0);

    const flagged = try zrecast.NavMesh.initFromPolyMesh(mesh, null, &failure);
    defer flagged.deinit();
    var flagged_query = try zrecast.NavMeshQuery.init(flagged, 2048, &failure);
    defer flagged_query.deinit();
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const half = [3]f32{ 2, 4, 2 };
    const found = try flagged_query.findNearestPoly(fixture.start, half, filter, &failure);
    try std.testing.expect(found.ref != null);

    // The same geometry, with the flags Recast left alone.
    const bare = try stagedCook(gpa, config, geometry);
    defer bare.deinit();
    try bare.setPolyFlags(0, zeros, &failure);
    const unreachable_mesh = try zrecast.NavMesh.initFromPolyMesh(bare, null, &failure);
    defer unreachable_mesh.deinit();
    var bare_query = try zrecast.NavMeshQuery.init(unreachable_mesh, 2048, &failure);
    defer bare_query.deinit();
    const missing = try bare_query.findNearestPoly(fixture.start, half, filter, &failure);
    try std.testing.expectEqual(@as(?zrecast.PolyRef, null), missing.ref);
}

test "a hand-built mesh carries the agent it was built for, or is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = zrecast.defaultConfig();
    const geometry = fixtureMesh();

    // Recast carries no agent dimensions and Detour demands three. A bake
    // fills them from its own configuration; a mesh assembled a stage at a
    // time has nowhere to get them from, and one that never received them
    // would describe an agent of size zero — a tile every agent fits through.
    const mesh = try stagedCook(gpa, config, geometry);
    defer mesh.deinit();
    const dims = try mesh.info(&failure);
    try std.testing.expect(dims.walkable_height > 0);
    try std.testing.expect(dims.walkable_climb > 0);

    const fresh = try zrecast.PolyMesh.initEmpty(&failure);
    defer fresh.deinit();
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.NavMesh.initFromPolyMesh(fresh, null, &failure),
    );
}

test "a mesh with no detail half is a navmesh Detour derives the height for" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = zrecast.defaultConfig();
    const geometry = fixtureMesh();

    // Every stage of a staged cook except the detail mesh. Upstream allows a
    // tile with no detail arrays and derives each polygon's surface from its
    // own corners; passing the empty arrays instead would describe a detail
    // mesh covering no polygon while the tile claims many.
    const cells = try zrecast.buildCells(config, &failure);
    const bounds = try zrecast.calcBounds(geometry, &failure);
    const grid = try zrecast.calcGridSize(bounds[0], bounds[1], config.cell_size, &failure);

    const field = try zrecast.Heightfield.init(
        null,
        grid.width,
        grid.height,
        bounds[0],
        bounds[1],
        config.cell_size,
        config.cell_height,
        &failure,
    );
    defer field.deinit();

    const tri_areas = try gpa.alloc(u8, geometry.tris.len / 3);
    defer gpa.free(tri_areas);
    @memset(tri_areas, zrecast.area_null);
    try zrecast.markWalkableTriangles(null, config.agent_max_slope, geometry, tri_areas, &failure);
    try field.rasterizeTriangles(null, geometry, tri_areas, cells.walkable_climb, &failure);
    try field.filterLowHangingObstacles(null, cells.walkable_climb, &failure);
    try field.filterLedgeSpans(null, cells.walkable_height, cells.walkable_climb, &failure);
    try field.filterWalkableLowHeightSpans(null, cells.walkable_height, &failure);

    const compact = try zrecast.CompactHeightfield.init(
        null,
        cells.walkable_height,
        cells.walkable_climb,
        field,
        &failure,
    );
    defer compact.deinit();
    try compact.erode(null, cells.walkable_radius, &failure);
    try compact.buildDistanceField(null, &failure);
    try compact.buildRegions(
        null,
        .watershed,
        cells.border_size,
        cells.min_region_area,
        cells.merge_region_area,
        &failure,
    );

    const contours = try zrecast.ContourSet.init(
        null,
        compact,
        cells.max_simplification_error,
        cells.max_edge_len,
        .{},
        &failure,
    );
    defer contours.deinit();

    const mesh = try zrecast.PolyMesh.initEmpty(&failure);
    defer mesh.deinit();
    try zrecast.polyMeshBuild(null, contours, cells.verts_per_poly, mesh, &failure);

    const built = try mesh.info(&failure);
    try std.testing.expect(built.poly_count > 0);
    try std.testing.expectEqual(@as(i32, 0), built.detail_mesh_count);

    const flags = try gpa.alloc(u16, @intCast(built.poly_count));
    defer gpa.free(flags);
    @memset(flags, zrecast.poly_flag_walkable);
    try mesh.setPolyFlags(0, flags, &failure);
    try mesh.setAgentDims(2, 0.6, 0.9, &failure);

    const navmesh = try zrecast.NavMesh.initFromPolyMesh(mesh, null, &failure);
    defer navmesh.deinit();
    var query = try zrecast.NavMeshQuery.init(navmesh, 2048, &failure);
    defer query.deinit();
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const found = try query.findNearestPoly(fixture.start, .{ 2, 4, 2 }, filter, &failure);
    try std.testing.expect(found.ref != null);
}

/// A small heightfield with two spans in one column, for the argument
/// contracts that need a real container and nothing else.
fn scratchField() !zrecast.Heightfield {
    var failure: zrecast.Failure = .{};
    const bmin = [3]f32{ 0, 0, 0 };
    const bmax = [3]f32{ 4 * 0.3, 10 * 0.2, 4 * 0.3 };
    const field = try zrecast.Heightfield.init(null, 4, 4, bmin, bmax, 0.3, 0.2, &failure);
    errdefer field.deinit();
    try field.addSpan(null, 0, 0, 0, 2, zrecast.area_walkable, 1, &failure);
    try field.addSpan(null, 0, 0, 5, 8, zrecast.area_walkable, 1, &failure);
    return field;
}

test "an erosion radius Recast's threshold cannot express is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const field = try scratchField();
    defer field.deinit();
    const compact = try zrecast.CompactHeightfield.init(null, 4, 2, field, &failure);
    defer compact.deinit();

    // rcErodeWalkableArea reduces the radius to a byte before comparing it
    // against a distance field stored in bytes, so 128 wraps to eroding
    // nothing and 129 erodes as 1 would. Refused rather than quietly wrong.
    try compact.erode(null, 127, &failure);
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, compact.erode(null, 128, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, compact.erode(null, -1, &failure));
}

test "a heightfield whose cell count overflows an int is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const bmin = [3]f32{ 0, 0, 0 };
    const bmax = [3]f32{ 100, 1, 100 };

    // Upstream allocates width * height span pointers with the product taken
    // in plain int, so two sizes that individually look modest overflow before
    // the allocation is attempted, and every later index into that array is
    // the same arithmetic.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.Heightfield.init(null, 32767, 32767, bmin, bmax, 0.3, 0.2, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.Heightfield.init(null, 32768, 4, bmin, bmax, 0.3, 0.2, &failure),
    );

    // The vertical extent is bounded separately, since Recast never turns it
    // into a grid dimension and a rasteriser converts a height to a cell index
    // before it clamps.
    const tall = [3]f32{ 100, 1.0e6, 100 };
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.Heightfield.init(null, 16, 16, bmin, tall, 0.3, 0.2, &failure),
    );
}

test "a vertex no cell index could name is refused before Recast sees it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const field = try scratchField();
    defer field.deinit();

    // Upstream skips a triangle wholly outside the field, but one that
    // straddles it reaches `(int)((triBBMax[2] - hfBBMin[2]) * inverseCellSize)`
    // with whatever the far corner holds. Finite is not enough.
    const inside = [3]f32{ 0.1, 0.1, 0.1 };
    const also_inside = [3]f32{ 0.2, 0.1, 0.1 };
    const far = [3]f32{ 1.0e17, 0.1, 1.0e17 };
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        field.rasterizeTriangle(null, inside, also_inside, far, zrecast.area_walkable, 1, &failure),
    );

    // The same bound on the soup form, which carries no ZrcTriMesh to route
    // through the shared geometry check.
    const soup = [_]f32{
        0.1,    0.1, 0.1,
        0.2,    0.1, 0.1,
        1.0e17, 0.1, 1.0e17,
    };
    const soup_areas = [_]u8{zrecast.area_walkable};
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        field.rasterizeTriangleSoup(null, &soup, &soup_areas, 1, &failure),
    );
}

test "a span field that does not fit its packed width is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const field = try scratchField();
    defer field.deinit();
    const compact = try zrecast.CompactHeightfield.init(null, 4, 2, field, &failure);
    defer compact.deinit();

    const info = try compact.info(&failure);
    try std.testing.expect(info.span_count > 0);

    var read: [1]zrecast.CompactSpan = undefined;
    try compact.spans(0, &read, &failure);

    // con is 24 bits upstream and h is 8. A value that does not fit is
    // truncated silently on the way into the bitfield and reads back as a
    // different span, so the whole batch is refused before any of it lands.
    var wide = read;
    wide[0].con = 1 << 24;
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, compact.setSpans(0, &wide, &failure));
    var tall = read;
    tall[0].h = 256;
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, compact.setSpans(0, &tall, &failure));

    // Nothing was written by either refusal.
    var again: [1]zrecast.CompactSpan = undefined;
    try compact.spans(0, &again, &failure);
    try std.testing.expectEqual(read[0].con, again[0].con);
    try std.testing.expectEqual(read[0].h, again[0].h);

    // A value that does fit round-trips.
    var ok = read;
    ok[0].con = (1 << 24) - 1;
    ok[0].h = 255;
    try compact.setSpans(0, &ok, &failure);
    try compact.spans(0, &again, &failure);
    try std.testing.expectEqual(@as(u32, (1 << 24) - 1), again[0].con);
    try std.testing.expectEqual(@as(u32, 255), again[0].h);
}

test "a span connects only to spans that are there" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const field = try scratchField();
    defer field.deinit();
    try field.addSpan(null, 1, 0, 0, 2, zrecast.area_walkable, 1, &failure);
    try field.addSpan(null, 0, 1, 0, 2, zrecast.area_walkable, 1, &failure);
    const compact = try zrecast.CompactHeightfield.init(null, 4, 2, field, &failure);
    defer compact.deinit();
    const info = try compact.info(&failure);
    const gpa = std.testing.allocator;
    const cells = try gpa.alloc(zrecast.CompactCell, @intCast(info.width * info.height));
    defer gpa.free(cells);
    try compact.cells(0, cells, &failure);
    const all = try gpa.alloc(zrecast.CompactSpan, @intCast(info.span_count));
    defer gpa.free(all);
    try compact.spans(0, all, &failure);

    // Every connection each cell's neighbours offer, and the first they do not.
    const width: i32 = info.width;
    var offered: u32 = 0;
    for (cells, 0..) |cell, at| for (0..cell.count) |k| {
        const first: u32 = @intCast(cell.index + k);
        const original = all[first];
        for (0..4) |d| {
            const dir: u2 = @intCast(d);
            const x = @as(i32, @intCast(at % @as(usize, @intCast(width)))) + zrecast.dirOffsetX(dir);
            const z = @as(i32, @intCast(at / @as(usize, @intCast(width)))) + zrecast.dirOffsetY(dir);
            const beyond = x < 0 or z < 0 or x >= width or z >= info.height;
            const there: u32 = if (beyond) 0 else @intCast(cells[@intCast(x + z * width)].count);
            for (0..there) |n| {
                try compact.setSpans(first, &.{zrecast.setCon(original, dir, @intCast(n))}, &failure);
                offered += 1;
            }
            const absent = zrecast.setCon(original, dir, there);
            try std.testing.expectError(error.InvalidArgument, compact.setSpans(first, &.{absent}, &failure));
            try compact.setSpans(first, &.{zrecast.setCon(original, dir, c.not_connected)}, &failure);
        }
        var region = original;
        region.reg = 1;
        try std.testing.expectError(error.InvalidArgument, compact.setSpans(first, &.{region}, &failure));
        try compact.setSpans(first, &.{original}, &failure);
    };
    try std.testing.expect(offered > 0);

    // One bad span refuses the batch it is in, and the field still builds.
    const batch = try gpa.dupe(zrecast.CompactSpan, all);
    defer gpa.free(batch);
    for (batch) |*span| span.con = 0;
    try std.testing.expectError(error.InvalidArgument, compact.setSpans(0, batch, &failure));
    try compact.setSpans(0, all, &failure);
    try compact.buildDistanceField(null, &failure);
}

test "merging two meshes that pack their polygons differently is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = zrecast.defaultConfig();
    const geometry = fixtureMesh();
    const cells = try zrecast.buildCells(config, &failure);
    const bounds = try zrecast.calcBounds(geometry, &failure);
    const grid = try zrecast.calcGridSize(bounds[0], bounds[1], config.cell_size, &failure);

    const field = try zrecast.Heightfield.init(
        null,
        grid.width,
        grid.height,
        bounds[0],
        bounds[1],
        config.cell_size,
        config.cell_height,
        &failure,
    );
    defer field.deinit();
    const tri_areas = try gpa.alloc(u8, geometry.tris.len / 3);
    defer gpa.free(tri_areas);
    @memset(tri_areas, zrecast.area_null);
    try zrecast.markWalkableTriangles(null, config.agent_max_slope, geometry, tri_areas, &failure);
    try field.rasterizeTriangles(null, geometry, tri_areas, cells.walkable_climb, &failure);
    const compact = try zrecast.CompactHeightfield.init(
        null,
        cells.walkable_height,
        cells.walkable_climb,
        field,
        &failure,
    );
    defer compact.deinit();
    try compact.buildDistanceField(null, &failure);
    try compact.buildRegions(null, .watershed, 0, cells.min_region_area, cells.merge_region_area, &failure);
    const contours = try zrecast.ContourSet.init(
        null,
        compact,
        cells.max_simplification_error,
        cells.max_edge_len,
        .{},
        &failure,
    );
    defer contours.deinit();

    // Same contours, two polygon packings.
    const wide = try zrecast.PolyMesh.initEmpty(&failure);
    defer wide.deinit();
    try zrecast.polyMeshBuild(null, contours, 6, wide, &failure);
    try wide.setAgentDims(2, 0.6, 0.9, &failure);

    const narrow = try zrecast.PolyMesh.initEmpty(&failure);
    defer narrow.deinit();
    try zrecast.polyMeshBuild(null, contours, 3, narrow, &failure);
    try narrow.setAgentDims(2, 0.6, 0.9, &failure);

    try std.testing.expectEqual(@as(i32, 6), (try wide.info(&failure)).verts_per_poly);
    try std.testing.expectEqual(@as(i32, 3), (try narrow.info(&failure)).verts_per_poly);

    // Upstream takes the first mesh's stride as the stride into every input,
    // which reads past the end of any input that packs its polygons at a
    // smaller one.
    const merged = try zrecast.PolyMesh.initEmpty(&failure);
    defer merged.deinit();
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.polyMeshMerge(null, &.{ wide, narrow }, merged, &failure),
    );

    // Two that agree merge, and the result holds both.
    const twin = try zrecast.PolyMesh.initEmpty(&failure);
    defer twin.deinit();
    try zrecast.polyMeshCopy(null, wide, twin, &failure);
    const both = try zrecast.PolyMesh.initEmpty(&failure);
    defer both.deinit();
    try zrecast.polyMeshMerge(null, &.{ wide, twin }, both, &failure);
    try std.testing.expectEqual(
        (try wide.info(&failure)).poly_count * 2,
        (try both.info(&failure)).poly_count,
    );
}

/// What the build-context hooks below recorded.
const LogSpy = struct {
    var calls: u32 = 0;
    var last_category: zrecast.LogCategory = .progress;
    var last_length: i32 = 0;
    var last_first_byte: u8 = 0;
    var resets: u32 = 0;
    var starts: u32 = 0;
    var stops: u32 = 0;
    var user_seen: ?*anyopaque = null;

    fn reset() void {
        calls = 0;
        last_category = .progress;
        last_length = 0;
        last_first_byte = 0;
        resets = 0;
        starts = 0;
        stops = 0;
        user_seen = null;
    }

    fn onLog(
        user: ?*anyopaque,
        category: zrecast.LogCategory,
        message: [*:0]const u8,
        length: i32,
    ) callconv(.c) void {
        calls += 1;
        user_seen = user;
        last_category = category;
        last_length = length;
        last_first_byte = message[0];
    }

    fn onResetLog(_: ?*anyopaque) callconv(.c) void {
        resets += 1;
    }

    fn onStart(_: ?*anyopaque, _: zrecast.TimerLabel) callconv(.c) void {
        starts += 1;
    }

    fn onStop(_: ?*anyopaque, _: zrecast.TimerLabel) callconv(.c) void {
        stops += 1;
    }

    fn onAccumulated(_: ?*anyopaque, _: zrecast.TimerLabel) callconv(.c) i32 {
        return 42;
    }
};

test "a build context's hooks reach the host, and the flags gate them" {
    var failure: zrecast.Failure = .{};
    LogSpy.reset();
    var marker: u32 = 7;
    const context = zrecast.BuildContext{
        .user = &marker,
        .log = LogSpy.onLog,
        .reset_log = LogSpy.onResetLog,
        .start_timer = LogSpy.onStart,
        .stop_timer = LogSpy.onStop,
        .accumulated_time = LogSpy.onAccumulated,
    };

    try zrecast.log(&context, .warning, "a short message", &failure);
    try std.testing.expectEqual(@as(u32, 1), LogSpy.calls);
    try std.testing.expectEqual(zrecast.LogCategory.warning, LogSpy.last_category);
    try std.testing.expectEqual(@as(i32, "a short message".len), LogSpy.last_length);
    try std.testing.expectEqual(@as(u8, 'a'), LogSpy.last_first_byte);
    try std.testing.expectEqual(@as(?*anyopaque, &marker), LogSpy.user_seen);

    // A host's text is data, not a format string. Upstream's log() is
    // varargs and formats what it is given; "%%" would arrive as a single
    // per-cent sign if the message were passed as the format itself.
    LogSpy.reset();
    try zrecast.log(&context, .progress, "%%", &failure);
    try std.testing.expectEqual(@as(i32, 2), LogSpy.last_length);
    try std.testing.expectEqual(@as(u8, '%'), LogSpy.last_first_byte);

    LogSpy.reset();
    try zrecast.resetLog(&context, &failure);
    try std.testing.expectEqual(@as(u32, 1), LogSpy.resets);
    try zrecast.startTimer(&context, .total, &failure);
    try zrecast.stopTimer(&context, .total, &failure);
    try std.testing.expectEqual(@as(u32, 1), LogSpy.starts);
    try std.testing.expectEqual(@as(u32, 1), LogSpy.stops);
    try std.testing.expectEqual(@as(i32, 42), try zrecast.accumulatedTime(&context, .total, &failure));

    // A message of 512 bytes or more arrives as two calls: an error reading
    // "Log message was truncated", at a category the caller did not choose,
    // then the message cut to 511 bytes. A host counting entries or trusting
    // the category would otherwise be wrong.
    LogSpy.reset();
    var long: [600:0]u8 = undefined;
    @memset(long[0..600], 'x');
    long[600] = 0;
    try zrecast.log(&context, .progress, &long, &failure);
    try std.testing.expectEqual(@as(u32, 2), LogSpy.calls);
    try std.testing.expectEqual(zrecast.LogCategory.progress, LogSpy.last_category);
    try std.testing.expectEqual(@as(i32, 511), LogSpy.last_length);

    // The flags gate before the hook is reached. That is what makes them part
    // of the struct rather than a convenience a host could apply itself.
    LogSpy.reset();
    var silent = context;
    silent.log_enabled = false;
    silent.timers_enabled = false;
    try zrecast.log(&silent, .@"error", "unheard", &failure);
    try zrecast.resetLog(&silent, &failure);
    try zrecast.startTimer(&silent, .total, &failure);
    try std.testing.expectEqual(@as(u32, 0), LogSpy.calls);
    try std.testing.expectEqual(@as(u32, 0), LogSpy.resets);
    try std.testing.expectEqual(@as(u32, 0), LogSpy.starts);
    // accumulatedTime answers -1 without asking the hook at all.
    try std.testing.expectEqual(@as(i32, -1), try zrecast.accumulatedTime(&silent, .total, &failure));

    // A null context is one with both flags clear, and every entry point
    // takes it.
    try zrecast.log(null, .warning, "nowhere", &failure);
    try zrecast.resetTimers(null, &failure);
    try std.testing.expectEqual(@as(i32, -1), try zrecast.accumulatedTime(null, .total, &failure));

    // The count of labels is not a label.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.startTimer(&context, .max_timers, &failure),
    );
}

/// The fixture's tile images and the grid they were baked for, for the tile
/// property.
const TileSeeds = struct {
    grid: zrecast.TileGrid,
    max_tiles: u32,
    tiles: [8][]const u8 = undefined,
    count: usize = 0,

    fn init() !TileSeeds {
        var failure: zrecast.Failure = .{};
        zrecast.setAllocator(std.testing.allocator);
        defer zrecast.resetAllocator();
        const config = tiledConfig();
        const geometry = fixtureMesh();
        const grid = try zrecast.tileGrid(config, geometry, &failure);
        var seeds: TileSeeds = .{ .grid = grid, .max_tiles = @intCast(grid.tile_count_x * grid.tile_count_z) };
        errdefer seeds.deinit();
        var z: i32 = 0;
        while (z < grid.tile_count_z) : (z += 1) {
            var x: i32 = 0;
            while (x < grid.tile_count_x and seeds.count < seeds.tiles.len) : (x += 1) {
                const tile = try zrecast.PolyMesh.bakeTile(config, geometry, grid, x, z, null, null, &failure) orelse continue;
                defer tile.deinit();
                const bytes = try zrecast.buildTileData(tile, x, z, 0, null, &failure);
                defer bytes.deinit();
                seeds.tiles[seeds.count] = try keep(bytes.bytes);
                seeds.count += 1;
            }
        }
        if (seeds.count < 2) return error.TooFewTiles;
        return seeds;
    }

    fn deinit(seeds: TileSeeds) void {
        for (seeds.tiles[0..seeds.count]) |tile| release(tile);
    }
};

/// Any bytes as a tile added to a tiled navmesh: refused, or resident,
/// answering queries, and removed again.
fn anyTile(seeds: *const TileSeeds, case: *shakedown.Case) !void {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const bytes = try caseBytes(case, seeds.tiles[0..seeds.count]);
    const mesh = try zrecast.NavMesh.initTiled(seeds.grid, seeds.max_tiles, 1 << 14, &failure);
    defer mesh.deinit();

    const ref = mesh.addTile(.init(bytes), &failure) catch return;
    try std.testing.expectEqual(@as(u32, 1), mesh.tileCount());
    const bounds = try mesh.tileBounds(ref, &failure);
    var centre: [3]f32 = undefined;
    for (&centre, bounds[0], bounds[1]) |*m, lo, hi| m.* = lo + (hi - lo) / 2;

    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const query = try zrecast.NavMeshQuery.init(mesh, 256, &failure);
    defer query.deinit();
    if (query.findNearestPoly(centre, .{ 10, 10, 10 }, filter, &failure)) |near| {
        if (near.ref) |poly| {
            var corridor: [64]zrecast.PolyRef = undefined;
            var points: [64][3]f32 = undefined;
            for ([_][3]f32{ centre, bounds[0], bounds[1] }) |goal| {
                if (query.findPath(poly, poly, near.point, goal, filter, &corridor, &failure)) |path| {
                    _ = query.findStraightPath(near.point, goal, corridor[0..path.len], .{}, &points, null, null, &failure) catch {};
                } else |_| {}
                _ = query.raycast(poly, near.point, goal, filter, .{}, null, null, &failure) catch {};
                _ = query.moveAlongSurface(poly, near.point, goal, filter, null, &failure) catch {};
            }
            _ = query.findDistanceToWall(poly, near.point, 100, filter, &failure) catch {};
        }
    } else |_| {}
    try mesh.removeTile(ref, &failure);
    try std.testing.expectEqual(@as(u32, 0), mesh.tileCount());
}

test "any bytes added as a tile are refused, or resident until removed" {
    var seeds = try TileSeeds.init();
    defer seeds.deinit();
    try shakedown.check(std.testing.allocator, &seeds, anyTile, .{});
}

//=============================================================================
// The tile cache
//=============================================================================

/// A codec that stores its input unchanged.
///
/// No codec is bundled with the package and no container format is invented,
/// so the suite supplies the simplest one that satisfies the interface. It is
/// enough to prove the seam: every byte a cook compresses comes back out of
/// the decompressor a rebuild calls.
const StoreCodec = struct {
    var compress_calls: u32 = 0;
    var decompress_calls: u32 = 0;

    fn reset() void {
        compress_calls = 0;
        decompress_calls = 0;
    }

    fn maxSize(_: ?*anyopaque, buffer_size: i32) callconv(.c) i32 {
        return buffer_size;
    }

    fn compress(
        _: ?*anyopaque,
        buffer: [*]const u8,
        buffer_size: i32,
        out: [*]u8,
        max_out: i32,
        out_size: *i32,
    ) callconv(.c) c.Result {
        if (buffer_size > max_out) return .buffer_too_small;
        const n: usize = @intCast(buffer_size);
        @memcpy(out[0..n], buffer[0..n]);
        out_size.* = buffer_size;
        compress_calls += 1;
        return .ok;
    }

    fn decompress(
        _: ?*anyopaque,
        compressed: [*]const u8,
        compressed_size: i32,
        out: [*]u8,
        max_out: i32,
        out_size: *i32,
    ) callconv(.c) c.Result {
        if (compressed_size > max_out) return .buffer_too_small;
        const n: usize = @intCast(compressed_size);
        @memcpy(out[0..n], compressed[0..n]);
        out_size.* = compressed_size;
        decompress_calls += 1;
        return .ok;
    }

    fn compressor() zrecast.Compressor {
        return .{
            .max_compressed_size = maxSize,
            .compress = compress,
            .decompress = decompress,
        };
    }
};

/// Gives every polygon of a rebuilt tile the walkable flag.
///
/// Recast leaves the flags zero and Detour copies them verbatim, so a tile
/// cache with no callback produces tiles no nonzero filter admits. The areas
/// arrive carrying the ids the cook wrote, so this reads them to decide.
const WalkableFlags = struct {
    var calls: u32 = 0;

    fn process(_: ?*anyopaque, params: *zrecast.TileCacheBuildParams) callconv(.c) c.Result {
        calls += 1;
        const n: usize = @intCast(params.poly_count);
        const areas = params.areas[0..n];
        const flags = params.flags[0..n];
        for (areas, flags) |area, *flag| {
            flag.* = if (area == zrecast.area_null) 0 else zrecast.poly_flag_walkable;
        }
        return .ok;
    }
};

/// A tile cache cooked from the fixture, with every layer resident and every
/// tile built into a navmesh.
const CachedWorld = struct {
    cache: zrecast.TileCache,
    mesh: zrecast.NavMesh,
    query: zrecast.NavMeshQuery,
    filter: zrecast.QueryFilter,
    layers: u32,

    /// Cooks one tile of the grid into compressed layers and adds them.
    ///
    /// The same tile bounds zrcPolyMeshBakeTile computes, taken to the
    /// compact heightfield and then cut into layers rather than into
    /// contours: a layer is what a tile cache stores and recarves.
    fn cookTile(
        gpa: std.mem.Allocator,
        cache: zrecast.TileCache,
        config: zrecast.Config,
        cells: zrecast.BuildCells,
        grid: zrecast.TileGrid,
        geometry: zrecast.TriMesh,
        tile_x: i32,
        tile_y: i32,
    ) !u32 {
        var failure: zrecast.Failure = .{};
        const edge = grid.tile_world_size;
        const border_world = @as(f32, @floatFromInt(cells.border_size)) * config.cell_size;
        const bmin = [3]f32{
            grid.origin[0] + @as(f32, @floatFromInt(tile_x)) * edge - border_world,
            grid.origin[1],
            grid.origin[2] + @as(f32, @floatFromInt(tile_y)) * edge - border_world,
        };
        const bmax = [3]f32{
            grid.origin[0] + @as(f32, @floatFromInt(tile_x + 1)) * edge + border_world,
            grid.extent_max[1],
            grid.origin[2] + @as(f32, @floatFromInt(tile_y + 1)) * edge + border_world,
        };
        const side = config.tile_size + cells.border_size * 2;

        const field = try zrecast.Heightfield.init(
            null,
            side,
            side,
            bmin,
            bmax,
            config.cell_size,
            config.cell_height,
            &failure,
        );
        defer field.deinit();

        const tri_areas = try gpa.alloc(u8, geometry.tris.len / 3);
        defer gpa.free(tri_areas);
        @memset(tri_areas, zrecast.area_null);
        try zrecast.markWalkableTriangles(null, config.agent_max_slope, geometry, tri_areas, &failure);
        try field.rasterizeTriangles(null, geometry, tri_areas, cells.walkable_climb, &failure);
        try field.filterLowHangingObstacles(null, cells.walkable_climb, &failure);
        try field.filterLedgeSpans(null, cells.walkable_height, cells.walkable_climb, &failure);
        try field.filterWalkableLowHeightSpans(null, cells.walkable_height, &failure);

        const compact = try zrecast.CompactHeightfield.init(
            null,
            cells.walkable_height,
            cells.walkable_climb,
            field,
            &failure,
        );
        defer compact.deinit();
        if (cells.walkable_radius > 0) try compact.erode(null, cells.walkable_radius, &failure);

        const layers = try zrecast.HeightfieldLayerSet.init(
            null,
            compact,
            cells.border_size,
            cells.walkable_height,
            &failure,
        );
        defer layers.deinit();

        const layer_count = try layers.count(&failure);
        var added: u32 = 0;
        var i: u32 = 0;
        while (i < layer_count) : (i += 1) {
            const layer = try layers.at(i, &failure);
            const n: usize = @intCast(layer.width * layer.height);
            const heights = try gpa.alloc(u8, n);
            defer gpa.free(heights);
            const areas = try gpa.alloc(u8, n);
            defer gpa.free(areas);
            const cons = try gpa.alloc(u8, n);
            defer gpa.free(cons);
            try layers.heights(i, 0, heights, &failure);
            try layers.areas(i, 0, areas, &failure);
            try layers.cons(i, 0, cons, &failure);

            const header = zrecast.TileCacheLayerHeader{
                .tile_x = tile_x,
                .tile_y = tile_y,
                .tile_layer = @intCast(i),
                .bmin = layer.bmin,
                .bmax = layer.bmax,
                .height_min = layer.height_min,
                .height_max = layer.height_max,
                .width = layer.width,
                .height = layer.height,
                .min_x = layer.min_x,
                .max_x = layer.max_x,
                .min_z = layer.min_z,
                .max_z = layer.max_z,
            };
            var codec = StoreCodec.compressor();
            const bytes = try zrecast.buildTileCacheLayer(&codec, header, heights, areas, cons, &failure);
            defer bytes.deinit();
            _ = try cache.addTile(.init(bytes.bytes), &failure);
            added += 1;
        }
        return added;
    }

    fn init(gpa: std.mem.Allocator) !CachedWorld {
        var failure: zrecast.Failure = .{};
        const config = tiledConfig();
        const geometry = fixtureMesh();
        const grid = try zrecast.tileGrid(config, geometry, &failure);
        const cells = try zrecast.buildCells(config, &failure);

        const tiles_per_axis: u32 = @intCast(grid.tile_count_x * grid.tile_count_z);
        const cache_params = zrecast.TileCacheParams{
            .origin = grid.origin,
            .cell_size = config.cell_size,
            .cell_height = config.cell_height,
            .width = config.tile_size,
            .height = config.tile_size,
            .walkable_height = @as(f32, @floatFromInt(cells.walkable_height)) * config.cell_height,
            .walkable_radius = @as(f32, @floatFromInt(cells.walkable_radius)) * config.cell_size,
            .walkable_climb = @as(f32, @floatFromInt(cells.walkable_climb)) * config.cell_height,
            .max_simplification_error = cells.max_simplification_error,
            .max_tiles = @intCast(tiles_per_axis * 4),
            .max_obstacles = 64,
        };

        var codec = StoreCodec.compressor();
        const cache = try zrecast.TileCache.init(
            cache_params,
            &codec,
            null,
            .{ .process = WalkableFlags.process },
            &failure,
        );
        errdefer cache.deinit();

        var layers: u32 = 0;
        var z: i32 = 0;
        while (z < grid.tile_count_z) : (z += 1) {
            var x: i32 = 0;
            while (x < grid.tile_count_x) : (x += 1) {
                layers += try cookTile(gpa, cache, config, cells, grid, geometry, x, z);
            }
        }

        const mesh = try zrecast.NavMesh.initTiled(grid, tiles_per_axis * 4, 1 << 14, &failure);
        errdefer mesh.deinit();
        z = 0;
        while (z < grid.tile_count_z) : (z += 1) {
            var x: i32 = 0;
            while (x < grid.tile_count_x) : (x += 1) {
                try cache.buildNavMeshTilesAt(x, z, mesh, &failure);
            }
        }

        const query = try zrecast.NavMeshQuery.init(mesh, 4096, &failure);
        errdefer query.deinit();
        const filter = try zrecast.QueryFilter.initDefault(&failure);
        return .{
            .cache = cache,
            .mesh = mesh,
            .query = query,
            .filter = filter,
            .layers = layers,
        };
    }

    fn deinit(self: *CachedWorld) void {
        self.filter.deinit();
        self.query.deinit();
        self.mesh.deinit();
        self.cache.deinit();
    }

    /// Drives the update loop to completion, the way a frame would spend a
    /// budget on it. Bounded so a cache that never settles fails the test
    /// rather than hanging it.
    fn settle(self: *CachedWorld) !void {
        var failure: zrecast.Failure = .{};
        var spins: u32 = 0;
        while (spins < 512) : (spins += 1) {
            if (try self.cache.update(self.mesh, &failure)) return;
        }
        return error.TileCacheNeverSettled;
    }

    /// Whether a complete corridor exists from the fixture's start to its
    /// goal, which is only true while the wall's gap is open.
    fn goalReachable(self: *CachedWorld) !bool {
        var failure: zrecast.Failure = .{};
        const half = [3]f32{ 2, 4, 2 };
        const from = try self.query.findNearestPoly(fixture.start, half, self.filter, &failure);
        const to = try self.query.findNearestPoly(fixture.goal, half, self.filter, &failure);
        if (from.ref == null or to.ref == null) return false;
        var corridor: [256]zrecast.PolyRef = undefined;
        const path = try self.query.findPath(
            from.ref.?,
            to.ref.?,
            from.point,
            to.point,
            self.filter,
            &corridor,
            &failure,
        );
        return !path.partial;
    }
};

test "an obstacle in the wall's gap closes the way, and removing it opens it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    StoreCodec.reset();
    WalkableFlags.calls = 0;

    var world = try CachedWorld.init(gpa);
    defer world.deinit();

    // The cook and the first build both went through the host's codec, and
    // every tile went through the host's mesh-process callback. Without the
    // callback the tiles would be well formed and invisible to every filter.
    try std.testing.expect(world.layers > 0);
    try std.testing.expect(StoreCodec.compress_calls > 0);
    try std.testing.expect(StoreCodec.decompress_calls > 0);
    try std.testing.expect(WalkableFlags.calls > 0);

    // The fixture's wall runs from the -x edge to wall_end_x, so the only way
    // from start to goal is round its far end.
    try std.testing.expect(try world.goalReachable());

    const gap_min = [3]f32{ fixture.wall_end_x - 1.0, -1.0, -1.5 };
    const gap_max = [3]f32{ fixture.ground_extent + 1.0, 3.0, 1.5 };
    const plug = try world.cache.addBoxObstacle(gap_min, gap_max, &failure);

    // Queued, not applied. The tiles it overlaps are not even known yet:
    // upstream fills `touched` on the first update that processes the
    // request, so a host reading the obstacle back before then sees the
    // shape it asked for and nothing about where it lands.
    const queued = try world.cache.obstacleInfo(plug, &failure);
    try std.testing.expectEqual(zrecast.ObstacleShape.box, queued.shape);
    try std.testing.expectEqual(zrecast.ObstacleState.processing, queued.state);
    try std.testing.expectEqual(@as(i32, 0), queued.touched_count);
    try std.testing.expect(try world.goalReachable());

    try world.settle();
    const carved = try world.cache.obstacleInfo(plug, &failure);
    try std.testing.expectEqual(zrecast.ObstacleState.processed, carved.state);
    try std.testing.expect(carved.touched_count > 0);
    try std.testing.expect(!try world.goalReachable());

    // Removing it restores the mesh the cook produced.
    try world.cache.removeObstacle(plug, &failure);
    try world.settle();
    try std.testing.expect(try world.goalReachable());
}

test "a layer built from a header reads that header back, field for field" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // `TileCacheLayer.header` is spelled apart from the `info` family because
    // it hands back the same struct `buildTileCacheLayer` takes rather than a
    // shape invented for reading. That asymmetry is only worth carrying if the
    // round trip is exact, so this asserts the whole struct at once.
    const header = zrecast.TileCacheLayerHeader{
        .tile_x = 3,
        .tile_y = 5,
        .tile_layer = 2,
        .bmin = .{ -4.5, 0.25, -8.0 },
        .bmax = .{ 4.5, 3.25, 8.0 },
        .height_min = 1,
        .height_max = 40,
        .width = 8,
        .height = 6,
        .min_x = 1,
        .max_x = 6,
        .min_z = 0,
        .max_z = 5,
    };
    const n: usize = @intCast(header.width * header.height);
    const width: usize = @intCast(header.width);
    const heights = try gpa.alloc(u8, n);
    defer gpa.free(heights);
    const areas = try gpa.alloc(u8, n);
    defer gpa.free(areas);
    const cons = try gpa.alloc(u8, n);
    defer gpa.free(cons);
    for (heights, areas, cons, 0..) |*h, *a, *con, i| {
        h.* = @intCast(i % 32);
        a.* = if (i % 3 == 0) 0 else 1;
        con.* = onGrid(@intCast(i % 16), i % width, i / width, width, n / width);
    }

    var codec = StoreCodec.compressor();
    const bytes = try zrecast.buildTileCacheLayer(&codec, header, heights, areas, cons, &failure);
    defer bytes.deinit();

    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
    defer layer.deinit();
    try std.testing.expectEqual(header, try layer.header(&failure));

    // The three grids come back as they went in, which is what makes the
    // header's width and height mean anything at all.
    const back = try gpa.alloc(u8, n);
    defer gpa.free(back);
    try layer.heights(0, back, &failure);
    try std.testing.expectEqualSlices(u8, heights, back);
    try layer.areas(0, back, &failure);
    try std.testing.expectEqualSlices(u8, areas, back);
    try layer.cons(0, back, &failure);
    try std.testing.expectEqualSlices(u8, cons, back);

    // At any alignment: upstream reads the bytes through a header struct, and
    // a caller's bytes may sit at an odd address.
    const odd = try gpa.alignedAlloc(u8, .@"2", bytes.bytes.len + 1);
    defer gpa.free(odd);
    @memcpy(odd[1..], bytes.bytes);
    const moved = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(odd[1..]), &failure);
    defer moved.deinit();
    try std.testing.expectEqual(header, try moved.header(&failure));
    try zrecast.swapTileCacheHeaderEndian(odd[1..], &failure);
    try std.testing.expect(!std.mem.eql(u8, bytes.bytes, odd[1..]));
    try zrecast.swapTileCacheHeaderEndian(odd[1..], &failure);
    try std.testing.expectEqualSlices(u8, bytes.bytes, odd[1..]);
}

/// `con` without the connections that would leave a `width` by `height`
/// grid from cell (x, z): -x, +z, +x and -z are its bits 1, 2, 4 and 8.
fn onGrid(con: u8, x: usize, z: usize, width: usize, height: usize) u8 {
    var kept = con;
    if (x == 0) kept &= ~@as(u8, 1);
    if (z == height - 1) kept &= ~@as(u8, 2);
    if (x == width - 1) kept &= ~@as(u8, 4);
    if (z == 0) kept &= ~@as(u8, 8);
    return kept;
}

test "a layer whose connections leave its grid is refused however it arrives" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // Upstream's contour walk follows a connection with no bounds test, so a
    // border cell claiming a neighbour off the grid walks it out of the
    // layer's buffers. Every border is tried, each from a layer that is
    // otherwise connected everywhere it can be.
    const header = zrecast.TileCacheLayerHeader{
        .tile_x = 0,
        .tile_y = 0,
        .tile_layer = 0,
        .bmin = .{ 0, 0, 0 },
        .bmax = .{ 4, 1, 3 },
        .height_min = 0,
        .height_max = 1,
        .width = 4,
        .height = 3,
        .min_x = 0,
        .max_x = 3,
        .min_z = 0,
        .max_z = 2,
    };
    const n = 4 * 3;
    var heights: [n]u8 = @splat(0);
    var areas: [n]u8 = @splat(1);
    var cons: [n]u8 = undefined;
    for (&cons, 0..) |*con, i| con.* = onGrid(0xf, i % 4, i / 4, 4, 3);
    var codec = StoreCodec.compressor();
    const bytes = try zrecast.buildTileCacheLayer(&codec, header, &heights, &areas, &cons, &failure);
    defer bytes.deinit();
    // The store codec copies, so the grids follow the header as they went
    // in, and the connections are the last of them.
    const cons_at = bytes.bytes.len - n;
    try std.testing.expectEqualSlices(u8, &cons, bytes.bytes[cons_at..]);

    var world = try CachedWorld.init(gpa);
    defer world.deinit();
    const cache = try zrecast.TileCache.init(try world.cache.params(&failure), &codec, null, .{ .process = WalkableFlags.process }, &failure);
    defer cache.deinit();

    const off_grid = [_]struct { cell: usize, bit: u8 }{
        .{ .cell = 4, .bit = 1 }, // (0, 1), towards -x
        .{ .cell = 9, .bit = 2 }, // (1, 2), towards +z
        .{ .cell = 7, .bit = 4 }, // (3, 1), towards +x
        .{ .cell = 1, .bit = 8 }, // (1, 0), towards -z
    };
    for (off_grid) |o| {
        var claimed = cons;
        claimed[o.cell] |= o.bit;
        try expectRefusal(zrecast.Error.InvalidArgument, &failure, zrecast.buildTileCacheLayer(&codec, header, &heights, &areas, &claimed, &failure));

        const crafted = try gpa.dupe(u8, bytes.bytes);
        defer gpa.free(crafted);
        crafted[cons_at + o.cell] |= o.bit;
        try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(crafted), &failure));
        try expectRefusal(zrecast.Error.BadFormat, &failure, cache.addTile(.init(crafted), &failure));
    }

    // The layer they were made from goes in, and builds.
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
    layer.deinit();
    const mesh = try zrecast.NavMesh.initTiled(try zrecast.tileGrid(tiledConfig(), fixtureMesh(), &failure), @intCast((try cache.params(&failure)).max_tiles), 1 << 14, &failure);
    defer mesh.deinit();
    const ref = try cache.addTile(.init(bytes.bytes), &failure);
    try cache.buildNavMeshTile(ref, mesh, &failure);
}

test "bytes that are not a compressed layer never reach the tile cache" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    var world = try CachedWorld.init(gpa);
    defer world.deinit();

    // Upstream casts the buffer to a layer header and reads its magic before
    // comparing the length against anything, then stores a compressed length
    // computed by subtraction — negative for a short buffer, and handed to
    // the host's codec as a plain int. Checked here before upstream sees it.
    var stub = @as([8]u8, @splat(0));
    try expectRefusal(zrecast.Error.BadFormat, &failure, world.cache.addTile(.init(&stub), &failure));

    // Long enough to be a header, but not one.
    var wrong = @as([128]u8, @splat(0));
    try expectRefusal(zrecast.Error.BadFormat, &failure, world.cache.addTile(.init(&wrong), &failure));

    // The sharp case: a buffer carrying the right magic and version but too
    // short to be a header. Upstream tests the magic before it looks at the
    // length at all, so this is what reaches the subtraction that goes
    // negative and the read that runs off the end.
    var short_but_labelled = @as([8]u8, @splat(0));
    std.mem.writeInt(i32, short_but_labelled[0..4], c.tilecache_magic, .little);
    std.mem.writeInt(i32, short_but_labelled[4..8], c.tilecache_version, .little);
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        world.cache.addTile(.init(&short_but_labelled), &failure),
    );

    // The length dtTileCacheHeaderSwapEndian takes and discards before
    // dereferencing the header.
    try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.swapTileCacheHeaderEndian(&stub, &failure));

    // Upstream's own index accessors bound nothing at all.
    const params = try world.cache.params(&failure);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.cache.tileRefAt(@intCast(params.max_tiles), &failure),
    );
    _ = try world.cache.tileRefAt(@intCast(params.max_tiles - 1), &failure);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.cache.obstacleRefAt(@intCast(params.max_obstacles), &failure),
    );

    // A reference naming a slot no obstacle occupies is not there, rather
    // than a struct read out of a free slot.
    const free_slot = try world.cache.obstacleRefAt(@intCast(params.max_obstacles - 1), &failure);
    try std.testing.expectEqual(@as(?zrecast.ObstacleRef, null), free_slot);

    // An emptied slot is never reported as empty through a reference:
    // upstream turns the salt over in the same statement that sets the state,
    // so the reference stops resolving first. The free slot above is the only
    // way to observe emptiness.
    const doomed = try world.cache.addBoxObstacle(
        .{ fixture.wall_end_x, -1, -1 },
        .{ fixture.wall_end_x + 1, 2, 1 },
        &failure,
    );
    try world.settle();
    try world.cache.removeObstacle(doomed, &failure);
    try world.settle();
    try expectRefusal(zrecast.Error.NotFound, &failure, world.cache.obstacleInfo(doomed, &failure));
}

/// Compressed layers the fixture cooks, and the cache and grid they were
/// cooked for, for the layer property.
const LayerSeeds = struct {
    params: zrecast.TileCacheParams,
    grid: zrecast.TileGrid,
    layers: [4][]const u8 = undefined,
    count: usize = 0,
    /// Layers of the property's own that were traced: any, those of one cell,
    /// and those with a side past 100 cells.
    traced: u32 = 0,
    single: u32 = 0,
    wide: u32 = 0,

    fn init() !LayerSeeds {
        var failure: zrecast.Failure = .{};
        const gpa = std.testing.allocator;
        zrecast.setAllocator(gpa);
        defer zrecast.resetAllocator();
        var world = try CachedWorld.init(gpa);
        defer world.deinit();
        var seeds: LayerSeeds = .{
            .params = try world.cache.params(&failure),
            .grid = try zrecast.tileGrid(tiledConfig(), fixtureMesh(), &failure),
        };
        errdefer seeds.deinit();
        const slots: u32 = @intCast(seeds.params.max_tiles);
        var slot: u32 = 0;
        while (slot < slots and seeds.count < seeds.layers.len) : (slot += 1) {
            const ref = try world.cache.tileRefAt(slot, &failure) orelse continue;
            const bytes = try world.cache.removeTileTakingData(ref, &failure);
            defer bytes.deinit();
            seeds.layers[seeds.count] = try keep(bytes.bytes);
            seeds.count += 1;
        }
        if (seeds.count < 2) return error.TooFewLayers;
        return seeds;
    }

    fn deinit(seeds: LayerSeeds) void {
        for (seeds.layers[0..seeds.count]) |layer| release(layer);
    }
};

/// A side of a layer: small more often than not, where the tracing has its
/// corner cases, and up to the widest there is.
fn anySide(source: *shakedown.Source) u8 {
    const widest = [_]u8{ 4, 16, 255 };
    return shakedown.gen.intRange(source, u8, 1, widest[shakedown.gen.weighted(source, &.{ 5, 4, 1 })]);
}

/// A layer the boundary takes, of any size and with any cells: heights,
/// areas and connections each noise under a mask that decides how rough.
fn anyLayerImage(source: *shakedown.Source) !zrecast.Serialized {
    const gpa = std.testing.allocator;
    const width = anySide(source);
    const height = anySide(source);
    const n = @as(usize, width) * height;
    const cells = try gpa.alloc(u8, 3 * n);
    defer gpa.free(cells);
    // A choice a cell for a layer small enough to shrink, one for the rest.
    if (n <= 64) source.bytes(cells) else fillNoise(shakedown.gen.int(source, u64), cells);
    return cellLayer(width, height, cells, .{
        .rough = shakedown.gen.oneOf(source, u8, &.{ 0, 1, 3, 255 }),
        .holes = shakedown.gen.oneOf(source, u8, &.{ 0, 16, 128 }),
        .cut = shakedown.gen.oneOf(source, u8, &.{ 0, 8, 128 }),
    });
}

fn fillNoise(seed: u64, cells: []u8) void {
    var noise: std.Random.DefaultPrng = .init(seed);
    noise.random().bytes(cells);
}

/// What a layer's noise becomes: the bits of a height that count, the share
/// of 256 cells that are not plain ground, and the share cut from a neighbour.
const Terrain = struct { rough: u8, holes: u8, cut: u8 };

/// The layer three grids of noise make: heights, areas and connections.
fn cellLayer(width: u8, height: u8, noise: []u8, terrain: Terrain) !zrecast.Serialized {
    var failure: zrecast.Failure = .{};
    const n = noise.len / 3;
    const heights, const areas, const cons = .{ noise[0..n], noise[n..][0..n], noise[2 * n ..] };
    for (heights) |*y| y.* &= terrain.rough;
    for (areas) |*area| area.* = if (area.* < terrain.holes) area.* % c.max_areas else zrecast.area_walkable;
    for (cons, 0..) |*con, i| con.* = onGrid(if (con.* < terrain.cut) con.* else 0xf, i % width, i / width, width, height);
    var codec = StoreCodec.compressor();
    return zrecast.buildTileCacheLayer(&codec, openHeader(0, 0, width, height), heights, areas, cons, &failure);
}

/// Traces a layer into regions, contours and polygons. The limits noise can
/// reach have names of their own: 255 regions, and 48 edges round a corner to
/// be removed.
fn traceLayer(layer: zrecast.TileCacheLayer) !void {
    var failure: zrecast.Failure = .{};
    layer.buildRegions(1, &failure) catch |told| return if (told == error.BufferTooSmall) error.TooManyRegions else told;
    const contours = try zrecast.TileCacheContourSet.init(null, layer, 1, 1.3, &failure);
    defer contours.deinit();
    const polys = zrecast.TileCachePolyMesh.init(null, contours, &failure) catch |told|
        return if (told == error.BufferTooSmall) error.TooManyEdges else told;
    polys.deinit();
}

/// Any bytes as a compressed layer: decompressed, traced, swapped, added to a
/// tile cache and built into a navmesh tile, each refused or done whole. The
/// bytes are a layer the fixture cooked or one of any size and cells, as it
/// was made or mutated.
fn anyLayer(seeds: *LayerSeeds, case: *shakedown.Case) !void {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();

    var params = seeds.params;
    var grid = seeds.grid;
    const own: ?zrecast.Serialized = if (shakedown.gen.boolean(case.source)) try anyLayerImage(case.source) else null;
    defer if (own) |image| image.deinit();
    const bytes = if (own) |image| bytes: {
        const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(image.bytes), &failure);
        defer layer.deinit();
        const header = try layer.header(&failure);
        params = openParams(@intCast(header.width), @intCast(header.height), 4);
        const side = @max(params.width, params.height);
        grid = .{ .origin = .{ 0, 0, 0 }, .extent_max = .{ @floatFromInt(side), 1, @floatFromInt(side) }, .tile_world_size = @floatFromInt(side), .tile_count_x = 1, .tile_count_z = 1 };
        // An outline always has its room, so only these two may stop it.
        traceLayer(layer) catch |told| switch (told) {
            error.TooManyRegions, error.TooManyEdges => {},
            else => return told,
        };
        seeds.traced += 1;
        seeds.single += @intFromBool(header.width == 1 and header.height == 1);
        seeds.wide += @intFromBool(side > 100);
        break :bytes if (shakedown.gen.boolean(case.source)) try caseBytes(case, &.{image.bytes}) else try case.gpa.dupe(u8, image.bytes);
    } else try caseBytes(case, seeds.layers[0..seeds.count]);

    // A layer that decompresses reads back grids of the size its header
    // names.
    if (zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes), &failure)) |layer| {
        defer layer.deinit();
        const header = try layer.header(&failure);
        const cells = try case.gpa.alloc(u8, std.math.cast(usize, @as(i64, header.width) * header.height) orelse
            return error.NegativeLayer);
        try layer.heights(0, cells, &failure);
        try layer.areas(0, cells, &failure);
        try layer.cons(0, cells, &failure);
        traceLayer(layer) catch {};
    } else |_| {}

    // A header that swaps swaps back to the bytes it was.
    const swapped = try case.gpa.dupe(u8, bytes);
    if (zrecast.swapTileCacheHeaderEndian(swapped, &failure)) |_| {
        try zrecast.swapTileCacheHeaderEndian(swapped, &failure);
        try std.testing.expectEqualSlices(u8, bytes, swapped);
    } else |_| {}

    const cache = try zrecast.TileCache.init(params, &codec, null, .{ .process = WalkableFlags.process }, &failure);
    defer cache.deinit();
    const mesh = try zrecast.NavMesh.initTiled(grid, @intCast(params.max_tiles), 1 << 14, &failure);
    defer mesh.deinit();
    const ref = cache.addTile(.init(bytes), &failure) catch return;
    cache.buildNavMeshTile(ref, mesh, &failure) catch {};
    try cache.removeTile(ref, &failure);
}

/// `StoreCodec`, whose decompressor gives `short` bytes fewer than it was asked for and says so, or fails with `says`.
const FaultyCodec = struct {
    var short: i32 = 0;
    var says: c.Result = .ok;

    fn decompress(user: ?*anyopaque, compressed: [*]const u8, compressed_size: i32, out: [*]u8, max_out: i32, out_size: *i32) callconv(.c) c.Result {
        const result = StoreCodec.decompress(user, compressed, compressed_size - short, out, max_out, out_size);
        return if (says != .ok) says else result;
    }

    fn compressor() zrecast.Compressor {
        var made = StoreCodec.compressor();
        made.decompress = decompress;
        return made;
    }
};

test "a layer whose grids come out short, or not at all, is refused however it arrives" {
    var failure: zrecast.Failure = .{};
    const seeds = try LayerSeeds.init();
    defer seeds.deinit();
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    FaultyCodec.short = 0;
    FaultyCodec.says = .ok;
    defer FaultyCodec.short = 0;
    defer FaultyCodec.says = .ok;

    const bytes = seeds.layers[0];
    var codec = FaultyCodec.compressor();
    const cache = try zrecast.TileCache.init(seeds.params, &codec, null, .{ .process = WalkableFlags.process }, &failure);
    defer cache.deinit();

    // The cells upstream leaves at zero where the codec wrote none read as a layer like any other.
    for ([_]struct { i32, c.Result, zrecast.Error }{
        .{ 1, .ok, zrecast.Error.BadFormat },
        .{ 0, .bad_format, zrecast.Error.BadFormat },
        .{ 0, .query_failed, zrecast.Error.BadFormat },
        .{ 0, .out_of_memory, zrecast.Error.OutOfMemory },
    }) |fault| {
        FaultyCodec.short, FaultyCodec.says, const refused = fault;
        try expectRefusal(refused, &failure, cache.addTile(.init(bytes), &failure));
        try expectRefusal(refused, &failure, zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes), &failure));
    }
    FaultyCodec.short = 0;
    FaultyCodec.says = .ok;
    _ = try cache.addTile(.init(bytes), &failure);
}

test "any bytes as a compressed layer are refused, or decompress and build whole" {
    var seeds = try LayerSeeds.init();
    defer seeds.deinit();
    try shakedown.check(std.testing.allocator, &seeds, anyLayer, .{ .cases = 1000 });
    // One seed or one tape is not held to reach every size.
    if (!builtin.fuzz and seeds.traced > 100) {
        try std.testing.expect(seeds.single > 0);
        try std.testing.expect(seeds.wide > 0);
    }
}

/// A flat, walkable layer of `width` by `height` cells of a metre, every cell
/// connected to its neighbours on the grid, at (`x`, `y`) of a grid of tiles
/// that size.
fn openLayer(x: i32, y: i32, width: u8, height: u8) !zrecast.Serialized {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    const n = @as(usize, width) * height;
    const heights = try gpa.alloc(u8, n);
    defer gpa.free(heights);
    const areas = try gpa.alloc(u8, n);
    defer gpa.free(areas);
    const cons = try gpa.alloc(u8, n);
    defer gpa.free(cons);
    @memset(heights, 0);
    @memset(areas, zrecast.area_walkable);
    for (cons, 0..) |*con, i| con.* = onGrid(0xf, i % width, i / width, width, height);
    var codec = StoreCodec.compressor();
    return zrecast.buildTileCacheLayer(&codec, openHeader(x, y, width, height), heights, areas, cons, &failure);
}

/// The header of a layer of metre cells at (`x`, `y`) of a grid of tiles its
/// size.
fn openHeader(x: i32, y: i32, width: u8, height: u8) zrecast.TileCacheLayerHeader {
    const w: f32 = @floatFromInt(width);
    const h: f32 = @floatFromInt(height);
    const at = [3]f32{ @as(f32, @floatFromInt(x)) * w, 0, @as(f32, @floatFromInt(y)) * h };
    return .{
        .tile_x = x,
        .tile_y = y,
        .tile_layer = 0,
        .bmin = at,
        .bmax = .{ at[0] + w, 1, at[2] + h },
        .height_min = 0,
        .height_max = 1,
        .width = width,
        .height = height,
        .min_x = 0,
        .max_x = width - 1,
        .min_z = 0,
        .max_z = height - 1,
    };
}

/// Traces `layer`, holds every contour to the ground of its region, and
/// returns the ground they cover together, in cells.
fn tracedArea(layer: zrecast.TileCacheLayer) !u32 {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    const contours = try zrecast.TileCacheContourSet.init(null, layer, 1, 0, &failure);
    defer contours.deinit();
    var twice: u32 = 0;
    for (0..try contours.count(&failure)) |i| {
        const index: u32 = @intCast(i);
        const verts = try gpa.alloc(zrecast.TileCacheContourVertex, @intCast((try contours.at(index, &failure)).vert_count));
        defer gpa.free(verts);
        try std.testing.expect(verts.len >= 4);
        try contours.verts(index, 0, verts, &failure);
        var doubled: i32 = 0;
        for (verts, 0..) |a, k| {
            const b = verts[(k + 1) % verts.len];
            // An outline follows the grid, so every edge is along one axis;
            // a contour cut open closes with one that is not.
            try std.testing.expect(a[0] == b[0] or a[2] == b[2]);
            doubled += @as(i32, a[0]) * b[2] - @as(i32, b[0]) * a[2];
        }
        twice += @abs(doubled);
    }
    return twice / 2;
}

test "a layer of any size is walked to its closing corner" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();

    const edges = [_]u8{ 1, 2, 3, 4, 5, 6, 255 };
    for (edges) |width| for (edges) |height| {
        const bytes = try openLayer(0, 0, width, height);
        defer bytes.deinit();
        const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
        defer layer.deinit();
        try layer.buildRegions(1, &failure);
        try std.testing.expectEqual(@as(u32, width) * height, try tracedArea(layer));

        // And through the cache, which is how a host's bytes reach the walk.
        const cache = try zrecast.TileCache.init(openParams(width, height, 1), &codec, null, .{ .process = WalkableFlags.process }, &failure);
        defer cache.deinit();
        const w: f32 = @floatFromInt(@max(width, height));
        const mesh = try zrecast.NavMesh.initTiled(.{ .origin = .{ 0, 0, 0 }, .extent_max = .{ w, 1, w }, .tile_world_size = w, .tile_count_x = 1, .tile_count_z = 1 }, 1, 256, &failure);
        defer mesh.deinit();
        const ref = try cache.addTile(.init(bytes.bytes), &failure);
        try cache.buildNavMeshTile(ref, mesh, &failure);
        try std.testing.expect(mesh.polyCount() > 0);
    };

    // A corridor that doubles back on itself: every other row is walkable end
    // to end, and one cell at alternate ends joins it to the next.
    const side = 9;
    var walkable: [side * side]bool = undefined;
    for (&walkable, 0..) |*cell, i| {
        const x = i % side;
        const z = i / side;
        cell.* = z % 2 == 0 or x == @as(usize, if (z % 4 == 1) side - 1 else 0);
    }
    const open = try openLayer(0, 0, side, side);
    defer open.deinit();
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(open.bytes), &failure);
    defer layer.deinit();
    var areas: [side * side]u8 = undefined;
    for (&areas, walkable) |*area, cell| area.* = if (cell) zrecast.area_walkable else zrecast.area_null;
    try layer.setAreas(0, &areas, &failure);
    try layer.buildRegions(1, &failure);
    try std.testing.expectEqual(@as(u32, @intCast(std.mem.count(bool, &walkable, &.{true}))), try tracedArea(layer));
}

test "a layer without regions has no contours to trace" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();

    var scratch: ScratchHooks = .{};
    const hooks = scratch.allocator();
    const bytes = try openLayer(0, 0, 4, 4);
    defer bytes.deinit();
    var codec = StoreCodec.compressor();
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, &hooks, .init(bytes.bytes), &failure);
    defer layer.deinit();
    var ids: [16]u8 = undefined;

    try std.testing.expectError(error.NotFound, zrecast.TileCacheContourSet.init(null, layer, 1, 0, &failure));
    try std.testing.expectError(error.NotFound, layer.regions(0, &ids, &failure));

    try layer.buildRegions(1, &failure);
    try std.testing.expectEqual(@as(u32, 16), try tracedArea(layer));
    try layer.regions(0, &ids, &failure);

    // A second build that fails has already written over the first one's ids.
    scratch.refuse = true;
    try std.testing.expectError(error.OutOfMemory, layer.buildRegions(1, &failure));
    scratch.refuse = false;
    try std.testing.expectError(error.NotFound, zrecast.TileCacheContourSet.init(null, layer, 1, 0, &failure));

    // A layer with nothing walkable has regions, none of them, and no contours.
    try layer.setAreas(0, &@as([16]u8, @splat(zrecast.area_null)), &failure);
    try layer.buildRegions(1, &failure);
    try std.testing.expectEqual(@as(u32, 0), try layer.regionCount(&failure));
    try std.testing.expectEqual(@as(u32, 0), try tracedArea(layer));
    try layer.regions(0, &ids, &failure);
}

test "a layer outside the navmesh's grid is not built into it" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const cache = try zrecast.TileCache.init(openParams(8, 8, 4), &codec, null, .{ .process = WalkableFlags.process }, &failure);
    defer cache.deinit();
    const mesh = try zrecast.NavMesh.initTiled(.{ .origin = .{ 0, 0, 0 }, .extent_max = .{ 16, 1, 8 }, .tile_world_size = 8, .tile_count_x = 2, .tile_count_z = 1 }, 4, 256, &failure);
    defer mesh.deinit();

    const inside = try openLayer(1, 0, 8, 8);
    defer inside.deinit();
    try cache.buildNavMeshTile(try cache.addTile(.init(inside.bytes), &failure), mesh, &failure);
    const built = mesh.polyCount();
    try std.testing.expect(built > 0);

    for ([_][2]i32{ .{ 2, 0 }, .{ 0, 1 }, .{ c.max_tile_coord, c.max_tile_coord } }) |at| {
        const outside = try openLayer(at[0], at[1], 8, 8);
        defer outside.deinit();
        const ref = try cache.addTile(.init(outside.bytes), &failure);
        try std.testing.expectError(error.InvalidArgument, cache.buildNavMeshTile(ref, mesh, &failure));
        try std.testing.expectError(error.InvalidArgument, cache.buildNavMeshTilesAt(at[0], at[1], mesh, &failure));
        try std.testing.expectError(error.InvalidArgument, cache.update(mesh, &failure));
        try std.testing.expectEqual(built, mesh.polyCount());
        // Without it the cache fits the navmesh again.
        try cache.removeTile(ref, &failure);
        try std.testing.expect(try cache.update(mesh, &failure));
    }

    // A position no navmesh tile can have is no layer, built or loaded.
    for ([_][2]i32{ .{ -1, 0 }, .{ 0, -1 }, .{ c.max_tile_coord + 1, 0 }, .{ 0, std.math.maxInt(i32) } }) |at| {
        try std.testing.expectError(error.InvalidArgument, openLayer(at[0], at[1], 8, 8));
        const forged = try std.testing.allocator.dupe(u8, inside.bytes);
        defer std.testing.allocator.free(forged);
        // The position follows the magic and the version.
        std.mem.bytesAsValue([2]i32, forged[8..16]).* = at;
        try std.testing.expectError(error.BadFormat, cache.addTile(.init(forged), &failure));
    }
}

/// Strips two cells wide, a gap between them, that step aside at every row, so
/// each has four corners a row. `joined` puts a row of ground across the top
/// and makes one region of them; else neighbours lie ten cells apart in height
/// and an empty row cuts them every `band` rows.
fn zigzagLayer(width: u8, height: u8, shape: union(enum) { joined, band: u8 }) !zrecast.Serialized {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    const n = @as(usize, width) * height;
    const cells = try gpa.alloc(u8, 3 * n);
    defer gpa.free(cells);
    const heights, const areas, const cons = .{ cells[0..n], cells[n..][0..n], cells[2 * n ..] };
    for (0..n) |i| {
        const x = i % width;
        const z = i / width;
        const aside = z % 2;
        const strip = x >= aside and (x - aside) % 3 < 2;
        const ground, heights[i] = switch (shape) {
            .joined => .{ z == 0 or strip, 0 },
            .band => |band| .{ strip and z % band != band - 1, if (strip) @intCast((((x - aside) / 3) % 2) * 10) else 0 },
        };
        areas[i] = if (ground) zrecast.area_walkable else 0;
        cons[i] = onGrid(0xf, x, z, width, height);
    }
    var codec = StoreCodec.compressor();
    return zrecast.buildTileCacheLayer(&codec, openHeader(0, 0, width, height), heights, areas, cons, &failure);
}

test "an outline has the room it needs" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const bytes = try zigzagLayer(60, 13, .joined);
    defer bytes.deinit();
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
    defer layer.deinit();
    try layer.buildRegions(1, &failure);
    try std.testing.expectEqual(1, try layer.regionCount(&failure));
    // The row across the top, and two cells of twenty strips in each of twelve.
    try std.testing.expectEqual(60 + 20 * 12 * 2, try tracedArea(layer));
    // More than twice around the layer, which is the room there was.
    const contours = try zrecast.TileCacheContourSet.init(null, layer, 1, 0, &failure);
    defer contours.deinit();
    try std.testing.expect((try contours.at(0, &failure)).vert_count > 2 * 2 * (60 + 13));
}

test "a layer that numbers past sixteen bits is refused" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const Case = struct { height: u8, joined: bool };
    for ([_]Case{
        // One outline: more corners than 65535, and more left than 32767.
        .{ .height = 255, .joined = true },
        .{ .height = 120, .joined = true },
        // Many: 57120 corners and more edges than 65535, and more corners too.
        .{ .height = 170, .joined = false },
        .{ .height = 255, .joined = false },
    }) |case| {
        const bytes = try zigzagLayer(255, case.height, if (case.joined) .joined else .{ .band = 85 });
        defer bytes.deinit();
        const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
        defer layer.deinit();
        try layer.buildRegions(1, &failure);
        const contours = zrecast.TileCacheContourSet.init(null, layer, 1, 0, &failure);
        if (case.joined) {
            try std.testing.expectError(error.BufferTooSmall, contours);
            continue;
        }
        defer (contours catch unreachable).deinit();
        try std.testing.expectError(error.BufferTooSmall, zrecast.TileCachePolyMesh.init(null, try contours, &failure));
    }
}

test "a long outline is made into polygons at once" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const bytes = try zigzagLayer(255, 9, .joined);
    defer bytes.deinit();
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
    defer layer.deinit();
    try layer.buildRegions(1, &failure);
    try std.testing.expectEqual(1, try layer.regionCount(&failure));
    const contours = try zrecast.TileCacheContourSet.init(null, layer, 1, 0, &failure);
    defer contours.deinit();
    const mesh = try zrecast.TileCachePolyMesh.init(null, contours, &failure);
    defer mesh.deinit();
    // Compared pair by pair after every merge, its corners take minutes.
    try std.testing.expect((try mesh.info(&failure)).vert_count > 2000);
}

test "a region has as many neighbours as touch it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    // A comb: one row of ground, and a tooth below every other cell of it.
    // Each tooth touches the row once, so all of it is one region.
    for ([_]u8{ 16, 17, 20, 128 }) |teeth| {
        const width: u8 = @intCast(2 * @as(u16, teeth) - 1);
        const bytes = try openLayer(0, 0, width, 2);
        defer bytes.deinit();
        const forged = try gpa.dupe(u8, bytes.bytes);
        defer gpa.free(forged);
        // StoreCodec stores: heights, areas, connections, a row after a row.
        const areas = forged[forged.len - 4 * @as(usize, width) ..][0 .. 2 * @as(usize, width)];
        for (0..width) |x| if (x % 2 == 1) {
            areas[width + x] = 0;
        };
        const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(forged), &failure);
        defer layer.deinit();
        try layer.buildRegions(1, &failure);
        try std.testing.expectEqual(1, try layer.regionCount(&failure));
        try std.testing.expectEqual(@as(u32, width) + teeth, try tracedArea(layer));
    }
}

test "a vertex whose polygons leave no outline is removed without one" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const bytes = try openLayer(0, 0, 4, 4);
    defer bytes.deinit();
    const forged = try gpa.dupe(u8, bytes.bytes);
    defer gpa.free(forged);
    // StoreCodec stores: the heights, the areas, then the connections. A
    // search of small layers found these: links that go one way, and portals.
    const grids = forged[forged.len - 48 ..];
    grids[0..16].* = .{ 0, 0, 2, 0, 2, 0, 4, 0, 2, 4, 0, 0, 2, 2, 2, 2 };
    grids[32..48].* = .{ 70, 135, 199, 163, 110, 175, 191, 139, 78, 127, 255, 203, 12, 221, 157, 73 };

    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(forged), &failure);
    defer layer.deinit();
    try layer.buildRegions(1, &failure);
    const contours = try zrecast.TileCacheContourSet.init(null, layer, 1, 2.1, &failure);
    defer contours.deinit();
    const mesh = try zrecast.TileCachePolyMesh.init(null, contours, &failure);
    defer mesh.deinit();
    const info = try mesh.info(&failure);
    // The two corners left over are not a fourth polygon.
    try std.testing.expectEqual(3, info.poly_count);
    const polys = try gpa.alloc(u16, @intCast(info.poly_count * info.verts_per_poly * 2));
    defer gpa.free(polys);
    try mesh.polys(0, polys, &failure);
    var corners = std.mem.window(u16, polys, 12, 12);
    while (corners.next()) |poly| for (poly[0..6]) |corner| {
        try std.testing.expect(corner == std.math.maxInt(u16) or corner < info.vert_count);
    };
}

test "a tile removed while it waits to be rebuilt is skipped" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const cache = try zrecast.TileCache.init(openParams(8, 8, 4), &codec, null, .{ .process = WalkableFlags.process }, &failure);
    defer cache.deinit();
    const mesh = try zrecast.NavMesh.initTiled(.{ .origin = .{ 0, 0, 0 }, .extent_max = .{ 24, 1, 8 }, .tile_world_size = 8, .tile_count_x = 3, .tile_count_z = 1 }, 4, 256, &failure);
    defer mesh.deinit();
    var refs: [3]zrecast.CompressedTileRef = undefined;
    for (&refs, 0..) |*ref, x| {
        const bytes = try openLayer(@intCast(x), 0, 8, 8);
        defer bytes.deinit();
        ref.* = try cache.addTile(.init(bytes.bytes), &failure);
    }

    // The obstacle touches all three. One update queues them and builds one;
    // whichever of the others goes, the rest are still built.
    _ = try cache.addBoxObstacle(.{ 2, -1, 2 }, .{ 22, 2, 6 }, &failure);
    try std.testing.expect(!try cache.update(mesh, &failure));
    const built = mesh.polyCount();
    try std.testing.expect(built > 0);
    var removed: u32 = 0;
    for (refs, 0..) |ref, x| {
        if (removed == 0 and try mesh.tileRefAt(@intCast(x), 0, 0, &failure) == null) {
            try cache.removeTile(ref, &failure);
            removed += 1;
        }
    }
    try std.testing.expectEqual(@as(u32, 1), removed);
    while (!try cache.update(mesh, &failure)) {}
    try std.testing.expect(mesh.polyCount() > built);
}

test "a layer's areas are ones a polygon can carry" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const bytes = try openLayer(0, 0, 2, 2);
    defer bytes.deinit();
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
    defer layer.deinit();
    const header = try layer.header(&failure);
    var cons: [4]u8 = undefined;
    try layer.cons(0, &cons, &failure);

    // StoreCodec stores: heights, areas and connections follow the header.
    const forged = try gpa.dupe(u8, bytes.bytes);
    defer gpa.free(forged);
    const at = forged.len - 8;
    try std.testing.expectEqual(zrecast.area_walkable, forged[at]);
    for ([_]u8{ 0, 63, 64, 255 }) |area| {
        forged[at] = area;
        const areas = [4]u8{ area, 0, 0, 0 };
        const built = zrecast.buildTileCacheLayer(&codec, header, &@as([4]u8, @splat(0)), &areas, &cons, &failure);
        const loaded = zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(forged), &failure);
        if (area < c.max_areas) {
            (try built).deinit();
            (try loaded).deinit();
        } else {
            try std.testing.expectError(error.InvalidArgument, built);
            try std.testing.expectError(error.BadFormat, loaded);
        }
    }
}

test "what the documents say of an order, a limit and a boundary point holds" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();
    const cache = try zrecast.TileCache.init(openParams(8, 8, 2), &codec, null, .{ .process = WalkableFlags.process }, &failure);
    defer cache.deinit();
    const mesh = try zrecast.NavMesh.initTiled(.{ .origin = .{ 0, 0, 0 }, .extent_max = .{ 8, 1, 8 }, .tile_world_size = 8, .tile_count_x = 1, .tile_count_z = 1 }, 2, 256, &failure);
    defer mesh.deinit();

    // Two layers of one position, the upper one added first: both lookups
    // answer the last added first.
    const bytes = try openLayer(0, 0, 8, 8);
    defer bytes.deinit();
    const upper = try gpa.dupe(u8, bytes.bytes);
    defer gpa.free(upper);
    // The layer follows the magic, the version and the position.
    std.mem.bytesAsValue(i32, upper[16..20]).* = 1;
    const first = try cache.addTile(.init(upper), &failure);
    const second = try cache.addTile(.init(bytes.bytes), &failure);
    var layers: [2]zrecast.CompressedTileRef = undefined;
    try std.testing.expectEqual(@as(usize, 2), try cache.tilesAt(0, 0, &layers, &failure));
    try std.testing.expectEqualSlices(zrecast.CompressedTileRef, &.{ second, first }, &layers);
    try cache.buildNavMeshTile(first, mesh, &failure);
    try cache.buildNavMeshTile(second, mesh, &failure);
    var tiles: [2]zrecast.TileRef = undefined;
    try std.testing.expectEqual(@as(usize, 2), try mesh.tileRefsAt(0, 0, &tiles, &failure));
    try std.testing.expectEqual(try mesh.tileRefAt(0, 0, 0, &failure), tiles[0]);
    try std.testing.expectEqual(try mesh.tileRefAt(0, 0, 1, &failure), tiles[1]);

    // Over the polygon a point is its own answer, height and all; beside it,
    // the answer is on the edge.
    const query = try zrecast.NavMeshQuery.init(mesh, 64, &failure);
    defer query.deinit();
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const poly = (try query.findNearestPoly(.{ 4, 0, 4 }, .{ 1, 2, 1 }, filter, &failure)).ref.?;
    try std.testing.expectEqual([3]f32{ 4, 5, 4 }, try query.closestPointOnPolyBoundary(poly, .{ 4, 5, 4 }, &failure));
    const beside = try query.closestPointOnPolyBoundary(poly, .{ 20, 5, 4 }, &failure);
    try std.testing.expectEqual(@as(f32, 8), beside[0]);
    try std.testing.expect(beside[1] < 5);

    // The queue takes 64 requests between updates, a removal being one.
    const obstacle = try cache.addBoxObstacle(.{ 2, -1, 2 }, .{ 4, 2, 4 }, &failure);
    for (1..64) |_| try cache.removeObstacle(obstacle, &failure);
    try std.testing.expectError(error.BufferTooSmall, cache.removeObstacle(obstacle, &failure));
    try std.testing.expectError(error.BufferTooSmall, cache.addCylinderObstacle(.{ 4, 0, 4 }, 1, 1, &failure));

    // A path queue searches with no fewer than four nodes.
    try std.testing.expectError(error.InvalidArgument, zrecast.PathQueue.init(mesh, 1, 3, &failure));
    const queue = try zrecast.PathQueue.init(mesh, 1, 4, &failure);
    queue.deinit();
}

/// The parameters of a cache of `openLayer`s of one size.
fn openParams(width: u8, height: u8, max_tiles: i32) zrecast.TileCacheParams {
    return .{
        .origin = .{ 0, 0, 0 },
        .cell_size = 1,
        .cell_height = 1,
        .width = width,
        .height = height,
        .walkable_height = 2,
        .walkable_radius = 0,
        .walkable_climb = 1,
        .max_simplification_error = 0,
        .max_tiles = max_tiles,
        .max_obstacles = 16,
    };
}

/// A tile cache allocator over the testing allocator, counting its blocks.
const ScratchHooks = struct {
    live: usize = 0,
    allocations: usize = 0,
    resets: usize = 0,
    refuse: bool = false,

    fn allocator(self: *ScratchHooks) zrecast.Allocator {
        return .{ .user = self, .reset = reset, .allocate = allocate, .deallocate = deallocate };
    }

    fn reset(user: ?*anyopaque) callconv(.c) void {
        const self: *ScratchHooks = @ptrCast(@alignCast(user.?));
        self.resets += 1;
    }

    fn allocate(user: ?*anyopaque, size: usize) callconv(.c) ?*anyopaque {
        const self: *ScratchHooks = @ptrCast(@alignCast(user.?));
        if (self.refuse) return null;
        const block = std.testing.allocator.alignedAlloc(u8, .@"16", size + 16) catch return null;
        std.mem.bytesAsValue(usize, block[0..@sizeOf(usize)]).* = block.len;
        self.live += 1;
        self.allocations += 1;
        return block.ptr + 16;
    }

    fn deallocate(user: ?*anyopaque, block: ?*anyopaque) callconv(.c) void {
        const self: *ScratchHooks = @ptrCast(@alignCast(user.?));
        const payload: [*]align(16) u8 = @ptrCast(@alignCast(block orelse return));
        const start = payload - 16;
        const len = std.mem.bytesAsValue(usize, start[0..@sizeOf(usize)]).*;
        self.live -= 1;
        std.testing.allocator.free(@as([]align(16) u8, @alignCast(start[0..len])));
    }
};

test "every object made with a tile cache allocator keeps its hooks, not the caller's struct" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();

    var scratch: ScratchHooks = .{};
    const bytes = try openLayer(0, 0, 8, 8);
    defer bytes.deinit();
    var codec = StoreCodec.compressor();

    // Each object is made with a struct that is gone, and overwritten, before
    // the object is used and destroyed.
    var hooks = scratch.allocator();
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, &hooks, .init(bytes.bytes), &failure);
    hooks = .{};
    {
        defer layer.deinit();
        try layer.buildRegions(1, &failure);
        hooks = scratch.allocator();
        const contours = try zrecast.TileCacheContourSet.init(&hooks, layer, 1, 0, &failure);
        hooks = .{};
        defer contours.deinit();
        hooks = scratch.allocator();
        const polys = try zrecast.TileCachePolyMesh.init(&hooks, contours, &failure);
        hooks = .{};
        defer polys.deinit();
        try std.testing.expect(scratch.live > 0);
        try std.testing.expect((try polys.info(&failure)).poly_count > 0);
    }
    try std.testing.expectEqual(@as(usize, 0), scratch.live);

    hooks = scratch.allocator();
    const cache = try zrecast.TileCache.init(openParams(8, 8, 4), &codec, &hooks, .{ .process = WalkableFlags.process }, &failure);
    hooks = .{};
    defer cache.deinit();
    const mesh = try zrecast.NavMesh.initTiled(.{ .origin = .{ 0, 0, 0 }, .extent_max = .{ 8, 1, 8 }, .tile_world_size = 8, .tile_count_x = 1, .tile_count_z = 1 }, 4, 256, &failure);
    defer mesh.deinit();
    const ref = try cache.addTile(.init(bytes.bytes), &failure);
    const before = scratch.allocations;
    try cache.buildNavMeshTile(ref, mesh, &failure);
    _ = try cache.addBoxObstacle(.{ 2, -1, 2 }, .{ 4, 2, 4 }, &failure);
    while (!try cache.update(mesh, &failure)) {}
    try std.testing.expect(scratch.allocations > before);
    try std.testing.expectEqual(@as(usize, 2), scratch.resets);
    try std.testing.expectEqual(@as(usize, 0), scratch.live);
}

/// The one tile of a navmesh made by `initFromPolyMesh`.
fn onlyTile(mesh: zrecast.NavMesh) !zrecast.TileRef {
    var failure: zrecast.Failure = .{};
    var refs: [1]zrecast.TileRef = undefined;
    try std.testing.expectEqual(@as(usize, 1), try mesh.tileRefsAt(0, 0, &refs, &failure));
    return refs[0];
}

/// A bake of walkable ripples, whose polygons need detail vertices of their own.
fn bakeRipples() !zrecast.PolyMesh {
    var failure: zrecast.Failure = .{};
    const side = 33;
    var verts: [side * side * 3]f32 = undefined;
    var tris: [(side - 1) * (side - 1) * 6]i32 = undefined;
    for (0..side * side) |i| {
        const x: f32 = @as(f32, @floatFromInt(i % side)) * 0.5;
        const z: f32 = @as(f32, @floatFromInt(i / side)) * 0.5;
        verts[i * 3 ..][0..3].* = .{ x, 0.5 * (@sin(x) + @cos(z)), z };
    }
    for (0..(side - 1) * (side - 1)) |i| {
        const at: i32 = @intCast(i % (side - 1) + (i / (side - 1)) * side);
        tris[i * 6 ..][0..6].* = .{ at, at + side, at + 1, at + 1, at + side, at + side + 1 };
    }
    var config = zrecast.defaultConfig();
    config.detail_sample_dist = 1;
    config.detail_sample_max_error = 0.02;
    return zrecast.PolyMesh.bake(config, .{ .verts = &verts, .tris = &tris }, null, null, &failure);
}

test "a tile numbers what it stores or is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // The most connections the fixture's vertices leave room for, each
    // starting where only it does.
    const poly = try bakeFixture(null);
    defer poly.deinit();
    const vert_count: usize = @intCast((try poly.info(&failure)).vert_count);
    const room = (65536 - vert_count) / 2;
    const links = try gpa.alloc(zrecast.OffMeshConnection, room + 1);
    defer gpa.free(links);
    for (links, 0..) |*link, i| {
        link.* = wallJump(true);
        const along = @as(f32, @floatFromInt(i)) / 65536.0;
        link.start[0] += along;
        link.end[0] += along;
        link.user_id = @intCast(i);
    }
    {
        const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = links[0..room] }, &failure);
        defer mesh.deinit();
        const tile = try onlyTile(mesh);
        const info = try mesh.tileInfo(tile, &failure);
        try std.testing.expectEqual(@as(i32, @intCast(room)), info.off_mesh_con_count);
        for (links[0..room], 0..) |link, i| {
            const ref = try mesh.tilePolyRef(tile, @intCast(@as(usize, @intCast(info.ground_poly_count)) + i), &failure);
            const stored = try mesh.offMeshConnection(ref, &failure);
            try std.testing.expectEqual(link.user_id, stored.user_id);
            try std.testing.expectEqual(link.start, stored.start);
            try std.testing.expectEqual(link.end, stored.end);
        }
    }
    try std.testing.expectError(error.InvalidArgument, zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = links }, &failure));
    // One that starts outside the tile is another tile's, and takes no room.
    links[room].start[0] = 1000;
    (try zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = links }, &failure)).deinit();
    links[room].start = .{ -8, 1000, -2 };
    (try zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = links }, &failure)).deinit();

    // As many copies of one mesh as fit, which share its vertices and have a
    // polygon and detail vertices each.
    const ripples = try bakeRipples();
    defer ripples.deinit();
    const each: usize = @intCast((try ripples.info(&failure)).poly_count);
    const fits = 32767 / each;
    const copies = try gpa.alloc(zrecast.PolyMesh, fits + 1);
    defer gpa.free(copies);
    @memset(copies, ripples);
    {
        const most = try zrecast.PolyMesh.initEmpty(&failure);
        defer most.deinit();
        try zrecast.polyMeshMerge(null, copies[0..fits], most, &failure);
        const mesh = try zrecast.NavMesh.initFromPolyMesh(most, null, &failure);
        defer mesh.deinit();
        const tile = try onlyTile(mesh);
        try std.testing.expect((try mesh.tileInfo(tile, &failure)).detail_vert_count > 65535);
        var base: u32 = 0;
        for (0..fits * each) |i| {
            const stored = try mesh.polyInfo(try mesh.tilePolyRef(tile, @intCast(i), &failure), &failure);
            try std.testing.expectEqual(base, stored.detail_vert_base);
            base += stored.detail_vert_count;
        }
    }
    const over = try zrecast.PolyMesh.initEmpty(&failure);
    defer over.deinit();
    try zrecast.polyMeshMerge(null, copies, over, &failure);
    try std.testing.expectError(error.InvalidArgument, zrecast.NavMesh.initFromPolyMesh(over, null, &failure));
}

test "a position past 1e18 is refused by every call that takes one" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const world = try World.init();
    defer world.deinit();
    const q = world.query;
    const near = fixture.start;
    const at = (try q.findNearestPoly(near, search_extents, world.filter, &failure)).ref.?;
    const queue = try zrecast.PathQueue.init(world.mesh, 16, 64, &failure);
    defer queue.deinit();
    var codec = StoreCodec.compressor();
    const cache = try zrecast.TileCache.init(openParams(8, 8, 1), &codec, null, .{}, &failure);
    defer cache.deinit();
    const bytes = try openLayer(0, 0, 8, 8);
    defer bytes.deinit();
    const layer = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
    defer layer.deinit();
    const scratch = try scratchField();
    defer scratch.deinit();
    const compact = try zrecast.CompactHeightfield.init(null, 4, 2, scratch, &failure);
    defer compact.deinit();

    // The largest a position may be is answered, whatever the answer is.
    for ([_]f32{ 1e18, -1e18 }) |edge| for (0..3) |axis| {
        var pos = near;
        pos[axis] = edge;
        const closest = try q.closestPointOnPoly(at, pos, &failure);
        for (closest.point) |v| try std.testing.expect(std.math.isFinite(v));
        _ = try q.closestPointOnPolyBoundary(at, pos, &failure);
    };

    for ([_]f32{ 1.0001e18, 1e20, -1e20, std.math.floatMax(f32), std.math.inf(f32), std.math.nan(f32) }) |far| for (0..3) |axis| {
        var pos = near;
        pos[axis] = far;
        const bad = error.InvalidArgument;
        errdefer std.debug.print("coordinate {d} of {any}\n", .{ axis, pos });
        const f = &failure;
        const filter = world.filter;
        const expect = std.testing.expectError;
        var refs: [8]zrecast.PolyRef = undefined;
        var parents: [8]zrecast.Maybe(zrecast.PolyRef) = undefined;
        var costs: [8]f32 = undefined;
        var points: [8][3]f32 = undefined;
        try expect(bad, q.closestPointOnPoly(at, pos, f));
        try expect(bad, q.closestPointOnPolyBoundary(at, pos, f));
        try expect(bad, q.polyHeight(at, pos, f));
        try expect(bad, q.findNearestPoly(pos, search_extents, filter, f));
        try expect(bad, q.queryPolygons(pos, search_extents, filter, &refs, f));
        try expect(bad, q.findPath(at, at, pos, near, filter, &refs, f));
        try expect(bad, q.findPath(at, at, near, pos, filter, &refs, f));
        try expect(bad, q.slicedFindPathInit(at, at, pos, near, filter, .{}, f));
        try expect(bad, q.slicedFindPathInit(at, at, near, pos, filter, .{}, f));
        try expect(bad, q.findStraightPath(pos, near, &.{at}, .{}, &points, null, null, f));
        try expect(bad, q.findStraightPath(near, pos, &.{at}, .{}, &points, null, null, f));
        try expect(bad, q.moveAlongSurface(at, near, pos, filter, null, f));
        try expect(bad, q.raycast(at, near, pos, filter, .{}, null, null, f));
        try expect(bad, q.findPolysAroundCircle(at, pos, 1, filter, &refs, &parents, &costs, f));
        try expect(bad, q.findPolysAroundShape(at, &.{ near, .{ near[0] + 1, near[1], near[2] }, pos }, filter, &refs, &parents, &costs, f));
        try expect(bad, q.findDistanceToWall(at, pos, 1, filter, f));
        try expect(bad, queue.request(at, at, pos, near, filter, f));
        try expect(bad, queue.request(at, at, near, pos, filter, f));
        try expect(bad, world.mesh.calcTileLoc(pos, f));
        var low = near;
        var high = near;
        (if (far < 0) &low else &high)[axis] = far;
        var tiles: [1]zrecast.CompressedTileRef = undefined;
        try expect(bad, cache.queryTiles(low, high, &tiles, f));
        try expect(bad, cache.addCylinderObstacle(pos, 1, 1, f));
        try expect(bad, cache.addBoxObstacle(low, high, f));
        try expect(bad, cache.addOrientedBoxObstacle(pos, .{ 1, 1, 1 }, 0, f));
        try expect(bad, layer.markCylinder(@splat(0), 1, 1, pos, 1, 1, 0, f));
        try expect(bad, layer.markCylinder(pos, 1, 1, @splat(0), 1, 1, 0, f));
        try expect(bad, layer.markBox(@splat(0), 1, 1, low, high, 0, f));
        try expect(bad, layer.markOrientedBox(@splat(0), 1, 1, pos, .{ 1, 1, 1 }, 0, 0, f));

        var recorder = DrawRecorder{};
        const draw = zrecast.DebugDraw.of(&recorder);
        const faces: [6]u32 = @splat(0);
        try expect(bad, draw.boxWire(low, high, 0, 1, f));
        try expect(bad, draw.cylinderWire(low, high, 0, 1, f));
        try expect(bad, draw.arc(pos, near, 1, 0, 0, 0, 1, f));
        try expect(bad, draw.arc(near, pos, 1, 0, 0, 0, 1, f));
        try expect(bad, draw.arrow(pos, near, 0, 0, 0, 1, f));
        try expect(bad, draw.arrow(near, pos, 0, 0, 0, 1, f));
        try expect(bad, draw.circle(pos, 1, 0, 1, f));
        try expect(bad, draw.cross(pos, 1, 0, 1, f));
        try expect(bad, draw.box(low, high, &faces, f));
        try expect(bad, draw.cylinder(low, high, 0, f));
        try expect(bad, draw.gridXz(pos, 1, 1, 1, 0, 1, f));
        try expect(bad, draw.appendBoxWire(low, high, 0, f));
        try expect(bad, draw.appendBoxPoints(low, high, 0, f));
        try expect(bad, draw.appendCylinderWire(low, high, 0, f));
        try expect(bad, draw.appendArc(pos, near, 1, 0, 0, 0, f));
        try expect(bad, draw.appendArc(near, pos, 1, 0, 0, 0, f));
        try expect(bad, draw.appendArrow(pos, near, 0, 0, 0, f));
        try expect(bad, draw.appendArrow(near, pos, 0, 0, 0, f));
        try expect(bad, draw.appendCircle(pos, 1, 0, f));
        try expect(bad, draw.appendCross(pos, 1, 0, f));
        try expect(bad, draw.appendBox(low, high, &faces, f));
        try expect(bad, draw.appendCylinder(low, high, 0, f));
        try std.testing.expectEqual(@as(u32, 0), recorder.runs() + recorder.total());

        const verts = near ++ pos ++ [3]f32{ near[0], near[1], near[2] + 1 };
        const convex = try zrecast.convexVolume(1, 0, 1, &verts, f);
        try expect(bad, compact.markAreas(null, .{ .volumes = &.{convex} }, f));
        if (axis != 1) {
            const ground: [2]f32 = .{ pos[0], pos[2] };
            try expect(bad, compact.markAreas(null, .{ .volumes = &.{zrecast.boxVolume(1, 0, 1, .{ low[0], low[2] }, .{ high[0], high[2] })} }, f));
            try expect(bad, compact.markAreas(null, .{ .volumes = &.{zrecast.cylinderVolume(1, 0, 1, ground, 1)} }, f));
        }
        try expect(bad, zrecast.calcBounds(.{ .verts = &verts, .tris = &.{ 0, 1, 2 } }, f));
    };
}

test "an obstacle of any size is answered at once, and marks what it covers" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    var codec = StoreCodec.compressor();

    // Four tiles of eight metres, away from the origin on both sides of it.
    const cache = try zrecast.TileCache.init(openParams(8, 8, 8), &codec, null, .{ .process = WalkableFlags.process }, &failure);
    defer cache.deinit();
    const mesh = try zrecast.NavMesh.initTiled(.{ .origin = .{ 0, 0, 0 }, .extent_max = .{ 16, 1, 16 }, .tile_world_size = 8, .tile_count_x = 2, .tile_count_z = 2 }, 8, 256, &failure);
    defer mesh.deinit();
    for ([_][2]i32{ .{ 0, 0 }, .{ 1, 0 }, .{ 0, 1 }, .{ 1, 1 } }) |at| {
        const bytes = try openLayer(at[0], at[1], 8, 8);
        defer bytes.deinit();
        _ = try cache.addTile(.init(bytes.bytes), &failure);
        try cache.buildNavMeshTilesAt(at[0], at[1], mesh, &failure);
    }
    const open = mesh.polyCount();
    try std.testing.expect(open > 0);

    for ([_]f32{ 1e3, 1e6, 1e9, 1e12, 1e18 }) |size| {
        var refs: [8]zrecast.CompressedTileRef = undefined;
        try std.testing.expectEqual(@as(usize, 4), try cache.queryTiles(@splat(-size), @splat(size), &refs, &failure));
        // Half of the world, and a box that only reaches it.
        try std.testing.expectEqual(@as(usize, 2), try cache.queryTiles(.{ 9, -size, -size }, @splat(size), &refs, &failure));
        try std.testing.expectEqual(@as(usize, 0), try cache.queryTiles(.{ 17, -size, -size }, @splat(size), &refs, &failure));

        const obstacles = [_]zrecast.ObstacleRef{
            try cache.addCylinderObstacle(.{ 8, -1, 8 }, size, 4, &failure),
            try cache.addBoxObstacle(@splat(-size), @splat(size), &failure),
            try cache.addOrientedBoxObstacle(.{ 8, 0, 8 }, @splat(size), 0.5, &failure),
        };
        for (obstacles) |ref| try cache.removeObstacle(ref, &failure);
        while (!try cache.update(mesh, &failure)) {}
        // One at a time, each covers all of the ground, and gives it back.
        for (0..3) |shape| {
            const ref = switch (shape) {
                0 => try cache.addCylinderObstacle(.{ 8, -1, 8 }, size, 4, &failure),
                1 => try cache.addBoxObstacle(@splat(-size), @splat(size), &failure),
                else => try cache.addOrientedBoxObstacle(.{ 8, 0, 8 }, @splat(size), 0.5, &failure),
            };
            while (!try cache.update(mesh, &failure)) {}
            try std.testing.expectEqual(@as(u32, 0), mesh.polyCount());
            try cache.removeObstacle(ref, &failure);
            while (!try cache.update(mesh, &failure)) {}
            try std.testing.expectEqual(open, mesh.polyCount());
        }
    }
}

test "an obstacle touching more tiles than the cache can track is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    var world = try CachedWorld.init(gpa);
    defer world.deinit();

    // Upstream tracks eight touched tiles per obstacle and carves an obstacle
    // that overlaps more into the first eight, leaving the rest untouched
    // without saying so. Refused here instead: a hole in the navmesh nothing
    // reports is worse than an error.
    const whole_world = [3]f32{ 1000, 1000, 1000 };
    const everything_min = [3]f32{ -1000, -1000, -1000 };
    var refs: [64]zrecast.CompressedTileRef = undefined;
    const overlapped = try world.cache.queryTiles(everything_min, whole_world, &refs, &failure);
    try std.testing.expect(overlapped > 8);

    // A short buffer still reports how many there were. Upstream writes only
    // what fits and returns success either way, so a caller that trusted the
    // count it got back would size its next allocation from a number that had
    // already been clipped to the buffer it was complaining about.
    var one: [1]zrecast.CompressedTileRef = undefined;
    const still_all = try world.cache.queryTiles(everything_min, whole_world, &one, &failure);
    try std.testing.expectEqual(overlapped, still_all);
    try std.testing.expectEqual(refs[0], one[0]);

    // The navmesh's own stacked lookup answers the same question on the
    // other side of the cache: a tile cache is what puts more than one layer
    // at a grid position, and this is how a host enumerates them without
    // knowing how many there are.
    var navmesh_layers: [16]zrecast.TileRef = undefined;
    const resident = try world.mesh.tileRefsAt(0, 0, &navmesh_layers, &failure);
    try std.testing.expect(resident > 0);
    var no_room: [0]zrecast.TileRef = undefined;
    try std.testing.expectEqual(resident, try world.mesh.tileRefsAt(0, 0, &no_room, &failure));

    // The same for the stacked-layer lookup, which truncates the same way.
    // An empty buffer is the sharpest form of the question: it asks only for
    // the count, and a count clipped to the buffer would be zero.
    var layers_here: [16]zrecast.CompressedTileRef = undefined;
    const stacked = try world.cache.tilesAt(0, 0, &layers_here, &failure);
    try std.testing.expect(stacked > 0);
    var none: [0]zrecast.CompressedTileRef = undefined;
    try std.testing.expectEqual(stacked, try world.cache.tilesAt(0, 0, &none, &failure));
    try std.testing.expectEqual(overlapped, try world.cache.queryTiles(everything_min, whole_world, &none, &failure));
    try expectRefusal(
        zrecast.Error.BufferTooSmall,
        &failure,
        world.cache.addBoxObstacle(everything_min, whole_world, &failure),
    );

    // One that fits is accepted, so the refusal is about the count rather
    // than about box obstacles.
    const small_min = [3]f32{ fixture.wall_end_x, -1, -1 };
    const small_max = [3]f32{ fixture.wall_end_x + 1, 2, 1 };
    _ = try world.cache.addBoxObstacle(small_min, small_max, &failure);
}

test "a tile baked from one config into another config's grid is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const geometry = fixtureMesh();

    // A grid carries the tile edge it was computed from, and a bake recomputes
    // it from the config it is handed. Nothing else compares the two, so a
    // host that computes a grid with one config and bakes with another gets
    // tiles cooked at one spacing under a navmesh addressing them at another,
    // with every call reporting success.
    const coarse = tiledConfig();
    var fine = coarse;
    fine.cell_size = coarse.cell_size / 2;

    const coarse_grid = try zrecast.tileGrid(coarse, geometry, &failure);
    const fine_grid = try zrecast.tileGrid(fine, geometry, &failure);

    // The misplacement is measured rather than assumed: these two configs
    // really do lay tiles out at different spacings.
    try std.testing.expect(coarse_grid.tile_world_size != fine_grid.tile_world_size);

    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bakeTile(fine, geometry, coarse_grid, 0, 0, null, null, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bakeTile(coarse, geometry, fine_grid, 0, 0, null, null, &failure),
    );

    // What is checked is the spacing, not the two fields separately: halving
    // the cell and doubling the tile leaves the same tile edge, and a config
    // that agrees on the edge bakes into the grid whatever its fields say.
    var same_edge = fine;
    same_edge.tile_size = coarse.tile_size * 2;
    const same_edge_grid = try zrecast.tileGrid(same_edge, geometry, &failure);
    try std.testing.expectEqual(coarse_grid.tile_world_size, same_edge_grid.tile_world_size);

    const tile = try zrecast.PolyMesh.bakeTile(same_edge, geometry, coarse_grid, 0, 0, null, null, &failure);
    if (tile) |mesh| mesh.deinit();
}

test "a reference naming a free slot is refused rather than dereferenced" {
    var failure: zrecast.Failure = .{};
    // A reference to a never-occupied slot of a fresh navmesh, forged one slot
    // past two consecutive tiles' references: it carries their salt, so it
    // passes getTileByRef's checks and reaches removeTile's null header.
    // See docs/design.md, Known upstream behaviour: `dtNavMesh::removeTile`.
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();

    var refs: [2]zrecast.TileRef = undefined;
    var slots: [2]u32 = .{ 0, 0 };
    var found: usize = 0;
    var free_slot: ?u32 = null;
    for (0..world.mesh.maxTiles()) |i| {
        const slot: u32 = @intCast(i);
        const ref = try world.mesh.tileRefAtIndex(slot, &failure) orelse {
            if (free_slot == null) free_slot = slot;
            continue;
        };
        if (found < 2) {
            refs[found] = ref;
            slots[found] = slot;
            found += 1;
        }
    }
    try std.testing.expectEqual(@as(usize, 2), found);
    // Above the first resident slot, so the step below is a forward one and the
    // unsigned arithmetic cannot wrap into a reference naming something else.
    try std.testing.expect(free_slot != null and free_slot.? > slots[0]);

    // a test forging a reference from two real ones, to prove the boundary refuses it
    const span = refs[1].raw() - refs[0].raw();
    const slot_step = span / (slots[1] - slots[0]);
    try std.testing.expect(slot_step > 0);
    try std.testing.expectEqual(span, slot_step * (slots[1] - slots[0]));

    // Same salt as the two resident references, an index that has never held a
    // tile: everything getTileByRef looks at, and nothing it does not.
    // the forged reference, the two real ones' salt at a slot never filled
    const forged = forge(zrecast.TileRef, refs[0].raw() +% slot_step *% (free_slot.? -% slots[0]));
    try std.testing.expect(forged != refs[0] and forged != refs[1]);

    const before = world.mesh.tileCount();
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.removeTile(forged, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.tileBounds(forged, &failure));
    // If the forged reference had happened to name an occupied slot, the
    // removal above would have succeeded and this is what would say so.
    try std.testing.expectEqual(before, world.mesh.tileCount());
}

test "a tile count and polygon count that leave Detour no salt are refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const grid = try zrecast.tileGrid(tiledConfig(), fixtureMesh(), &failure);

    // Detour splits 32 reference bits between a tile index, a polygon index and
    // a salt, and refuses fewer than 10 bits of salt (DetourNavMesh.cpp:255-261).
    // Rounded up to powers of two the first two may claim 22 bits together;
    // 2^12 tiles of 2^12 polygons claims 24.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.NavMesh.initTiled(grid, 1 << 12, 1 << 12, &failure),
    );

    // Refused at the door, not by Detour. dtNavMesh::init reaches the same
    // verdict, but only after allocating a navmesh and half-initialising it,
    // and unwinding that is the delicate path docs/design.md describes. Counting
    // allocations is what tells the two apart: the check here has to happen
    // before anything is taken.
    {
        var counting: shakedown.alloc.Counting = .init(gpa);
        zrecast.setAllocator(counting.allocator());
        defer zrecast.setAllocator(gpa);
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.NavMesh.initTiled(grid, 1 << 12, 1 << 12, &failure),
        );
        try std.testing.expectEqual(@as(u64, 0), counting.allocations);
    }
    // One bit less on each side fits exactly.
    {
        const mesh = try zrecast.NavMesh.initTiled(grid, 1 << 11, 1 << 11, &failure);
        defer mesh.deinit();
        try std.testing.expectEqual(@as(u32, 0), mesh.tileCount());
        try std.testing.expectEqual(@as(u32, 1 << 11), mesh.maxTiles());
        // 0 polygons is what a navmesh with no tile resident answers, so it
        // cannot double as the failure a NULL handle reports. The C boundary
        // gives that -1 and tests/c_smoke.c reads it back.
        try std.testing.expectEqual(@as(u32, 0), mesh.polyCount());
    }
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.NavMesh.initTiled(grid, 0, 1 << 11, &failure),
    );
}

test "findNearestPoly locates the ground and reports nothing off the mesh" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(near.ref != null);
    // The projected point must be on the floor, near the requested point.
    try std.testing.expectApproxEqAbs(fixture.start[0], near.point[0], 1.0);
    try std.testing.expectApproxEqAbs(fixture.start[2], near.point[2], 1.0);
    try std.testing.expectApproxEqAbs(@as(f32, 0), near.point[1], 0.5);

    // Far outside the mesh, with a search box too small to reach it.
    const nowhere = try world.query.findNearestPoly(
        .{ 500, 500, 500 },
        search_extents,
        world.filter,
        &failure,
    );
    try std.testing.expect(nowhere.ref == null);
    // Not finding anything is not an error, and the point is left as asked.
    try std.testing.expectEqual(@as(f32, 500), nowhere.point[0]);
}

test "a filter that admits nothing finds nothing" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    var blind_desc = zrecast.defaultFilterDesc();
    blind_desc.include_flags = 0;
    const blind = try zrecast.QueryFilter.init(blind_desc, &failure);
    defer blind.deinit();
    const near = try world.query.findNearestPoly(fixture.start, search_extents, blind, &failure);
    try std.testing.expect(near.ref == null);

    // And excluding exactly the flag the bake assigns has the same effect,
    // which is the check that the bake really did assign it.
    var excluded_desc = zrecast.defaultFilterDesc();
    excluded_desc.exclude_flags = zrecast.poly_flag_walkable;
    const excluded = try zrecast.QueryFilter.init(excluded_desc, &failure);
    defer excluded.deinit();
    const also_none = try world.query.findNearestPoly(fixture.start, search_extents, excluded, &failure);
    try std.testing.expect(also_none.ref == null);
}

test "a path across the wall has to round its end" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const to = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try std.testing.expect(from.ref != null);
    try std.testing.expect(to.ref != null);

    var corridor: [256]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        from.ref.?,
        to.ref.?,
        from.point,
        to.point,
        world.filter,
        &corridor,
        &failure,
    );
    try std.testing.expect(path.len > 0);
    try std.testing.expect(!path.partial);
    try std.testing.expectEqual(from.ref.?, corridor[0]);
    try std.testing.expectEqual(to.ref.?, corridor[path.len - 1]);
    // No reference in a corridor may be zero.
    for (corridor[0..path.len]) |ref| try expectAdmitted(ref);

    var corners: [64][3]f32 = undefined;
    var flags: [64]u8 = undefined;
    var refs: [64]zrecast.Maybe(zrecast.PolyRef) = undefined;
    const straight = try world.query.findStraightPath(
        from.point,
        to.point,
        corridor[0..path.len],
        .{},
        &corners,
        &flags,
        &refs,
        &failure,
    );

    try std.testing.expect(straight.len >= 2);
    try std.testing.expect(!straight.partial);
    try std.testing.expect(flags[0] & zrecast.straightpath_start != 0);
    try std.testing.expect(flags[straight.len - 1] & zrecast.straightpath_end != 0);

    // The wall makes a straight line impossible: there must be at least one
    // corner between the ends, and it must be past the wall's tip.
    try std.testing.expect(straight.len >= 3);
    var rounded_the_wall = false;
    for (corners[1 .. straight.len - 1]) |corner| {
        if (corner[0] > fixture.wall_end_x - 0.5) rounded_the_wall = true;
    }
    try std.testing.expect(rounded_the_wall);

    // Consecutive corners must actually differ, and every one must be finite
    // and inside the world.
    for (corners[0..straight.len]) |corner| {
        for (corner) |v| try std.testing.expect(std.math.isFinite(v));
        try std.testing.expect(@abs(corner[0]) <= fixture.ground_extent + 1);
        try std.testing.expect(@abs(corner[2]) <= fixture.ground_extent + 1);
    }
}

test "an unreachable goal yields a partial path rather than a lie" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const island = try world.query.findNearestPoly(fixture.island, search_extents, world.filter, &failure);
    try std.testing.expect(from.ref != null);
    // The island must have baked, or this test proves nothing.
    try std.testing.expect(island.ref != null);
    try std.testing.expect(from.ref.? != island.ref.?);

    var corridor: [256]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        from.ref.?,
        island.ref.?,
        from.point,
        island.point,
        world.filter,
        &corridor,
        &failure,
    );
    try std.testing.expect(path.partial);
    try std.testing.expect(path.len > 0);
    // A partial corridor still starts where asked and never reaches the goal.
    try std.testing.expectEqual(from.ref.?, corridor[0]);
    try std.testing.expect(corridor[path.len - 1] != island.ref.?);
}

test "a corridor buffer that is too small reports partial, not overflow" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const to = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);

    var single: [1]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        from.ref.?,
        to.ref.?,
        from.point,
        to.point,
        world.filter,
        &single,
        &failure,
    );
    try std.testing.expectEqual(@as(usize, 1), path.len);
    try std.testing.expect(path.partial);
    try std.testing.expectEqual(from.ref.?, single[0]);
}

test "moveAlongSurface slides along the wall instead of through it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(from.ref != null);

    var visited: [32]zrecast.PolyRef = undefined;
    const moved = try world.query.moveAlongSurface(
        from.ref.?,
        from.point,
        fixture.goal,
        world.filter,
        &visited,
        &failure,
    );

    for (moved.position) |v| try std.testing.expect(std.math.isFinite(v));
    try std.testing.expect(moved.visited_len > 0);
    try std.testing.expect(moved.visited_len <= visited.len);
    // It must have moved towards the goal but been stopped by the wall well
    // short of it: the wall sits at z = 0 and the goal is at z = +8.
    try std.testing.expect(moved.position[2] > from.point[2]);
    try std.testing.expect(moved.position[2] < 0.5);

    // A visited buffer too small to hold the crossing must say so rather than
    // look like a complete list: Detour reports the clip as a plain success.
    var single: [1]zrecast.PolyRef = undefined;
    const clipped = try world.query.moveAlongSurface(
        from.ref.?,
        from.point,
        fixture.goal,
        world.filter,
        &single,
        &failure,
    );
    try std.testing.expect(clipped.truncated);
    try std.testing.expectEqual(@as(usize, 1), clipped.visited_len);
    // The position reached is unaffected by the buffer being short.
    for (moved.position, clipped.position) |a, b| {
        try std.testing.expectApproxEqAbs(a, b, 1e-5);
    }
    try std.testing.expect(!moved.truncated);

    // The same call without a visited buffer must behave identically.
    const again = try world.query.moveAlongSurface(
        from.ref.?,
        from.point,
        fixture.goal,
        world.filter,
        null,
        &failure,
    );
    try std.testing.expectEqual(@as(usize, 0), again.visited_len);
    // No buffer means no list to report as cut short, even though the move
    // itself crosses more polygons than the internal discard buffer holds.
    try std.testing.expect(!again.truncated);
    for (moved.position, again.position) |a, b| {
        try std.testing.expectApproxEqAbs(a, b, 1e-5);
    }
}

test "a ray ends in a tile whose polygons lead back to one another" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const poly = try bakeFixture(null);
    defer poly.deinit();
    const baked = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer baked.deinit();
    const image = try baked.serialize(&failure);
    defer image.deinit();
    const bytes = try gpa.alloc(u8, image.bytes.len);
    defer gpa.free(bytes);
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();

    // dtPoly: a link, six corners, six neighbours numbered from 1, flags, and
    // the count of corners.
    const header = 100;
    const vert_count: usize = @intCast(std.mem.readInt(i32, image.bytes[28..][0..4], .little));
    const poly_count: usize = @intCast(std.mem.readInt(i32, image.bytes[24..][0..4], .little));
    const polys = image.bytes[header + 12 * vert_count ..][0 .. 32 * poly_count];
    const Ground = struct {
        verts: []const u8,
        polys: []const u8,

        fn short(ground: @This(), of: usize, at: usize) u16 {
            return std.mem.readInt(u16, ground.polys[32 * of + at ..][0..2], .little);
        }

        fn centre(ground: @This(), of: usize) [3]f32 {
            const corners = ground.polys[32 * of + 30];
            var sum: [3]f32 = @splat(0);
            for (0..corners) |corner| for (&sum, 0..) |*axis, i| {
                axis.* += @bitCast(std.mem.readInt(u32, ground.verts[12 * @as(usize, ground.short(of, 4 + 2 * corner)) + 4 * i ..][0..4], .little));
            };
            for (&sum) |*axis| axis.* /= @floatFromInt(corners);
            return sum;
        }
    };
    const ground: Ground = .{ .verts = image.bytes[header..], .polys = polys };

    var rays: usize = 0;
    for (0..poly_count) |from| for (0..polys[32 * from + 30]) |edge| {
        const neighbour = ground.short(from, 16 + 2 * edge);
        if (neighbour == 0) continue;
        // Itself, then the two of them each other's.
        for ([_]usize{ from, neighbour - 1 }) |to| {
            @memcpy(bytes, image.bytes);
            const written = bytes[header + 12 * vert_count ..];
            for (0..polys[32 * from + 30]) |i| std.mem.writeInt(u16, written[32 * from + 16 + 2 * i ..][0..2], @intCast(to + 1), .little);
            for (0..polys[32 * to + 30]) |i| std.mem.writeInt(u16, written[32 * to + 16 + 2 * i ..][0..2], @intCast(from + 1), .little);
            const mesh = try zrecast.NavMesh.initFromBytes(.init(bytes), &failure);
            defer mesh.deinit();
            const query = try zrecast.NavMeshQuery.init(mesh, 64, &failure);
            defer query.deinit();

            const start = ground.centre(from);
            const through = ground.centre(neighbour - 1);
            var end = start;
            for (&end, through) |*axis, other| axis.* += (other - axis.*) * 100;
            const near = try query.findNearestPoly(start, search_extents, filter, &failure);
            const cast = try query.raycast(near.ref.?, near.point, end, filter, .{}, null, null, &failure);
            try std.testing.expect(cast.hit.hit);
            try std.testing.expect(cast.hit.t > 0 and cast.hit.t < 1);
            rays += 1;
        }
    };
    try std.testing.expect(rays >= 2);
}

test "a raycast stops at the wall and passes through open ground" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(from.ref != null);

    var crossed: [32]zrecast.PolyRef = undefined;
    const blocked_result = try world.query.raycast(
        from.ref.?,
        from.point,
        fixture.goal,
        world.filter,
        .{},
        null,
        &crossed,
        &failure,
    );
    const blocked = blocked_result.hit;
    // The ray crossed at least the polygon it started in, and every reported
    // reference is real.
    try std.testing.expect(blocked_result.path_len > 0);
    try std.testing.expect(blocked_result.path_len <= crossed.len);
    try std.testing.expectEqual(from.ref.?, crossed[0]);
    try std.testing.expect(!blocked_result.truncated);

    // And a path buffer too short to hold the crossing reports the clip.
    var one: [1]zrecast.PolyRef = undefined;
    const clipped = try world.query.raycast(
        from.ref.?,
        from.point,
        fixture.goal,
        world.filter,
        .{},
        null,
        &one,
        &failure,
    );
    try std.testing.expect(clipped.truncated);
    try std.testing.expectEqual(@as(usize, 1), clipped.path_len);
    // The hit itself is unaffected by the buffer being short.
    try std.testing.expectApproxEqAbs(blocked.t, clipped.hit.t, 1e-6);
    try std.testing.expect(blocked.hit);
    try std.testing.expect(blocked.t > 0);
    try std.testing.expect(blocked.t < 1);
    // The normal of a wall on the xz plane is horizontal and unit length.
    const n = blocked.normal;
    const length = @sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    try std.testing.expectApproxEqAbs(@as(f32, 1), length, 1e-3);
    // The reported position must be the lerp its own `t` describes.
    for (blocked.position, 0..) |p, i| {
        const expected = from.point[i] + (fixture.goal[i] - from.point[i]) * blocked.t;
        try std.testing.expectApproxEqAbs(expected, p, 1e-4);
    }

    // A short ray entirely inside open ground hits nothing, and then `t` must
    // be exactly 1 rather than Detour's FLT_MAX.
    var short_target = from.point;
    short_target[0] += 1.0;
    const clear_result = try world.query.raycast(
        from.ref.?,
        from.point,
        short_target,
        world.filter,
        .{},
        null,
        null,
        &failure,
    );
    const clear = clear_result.hit;
    try std.testing.expectEqual(@as(usize, 0), clear_result.path_len);
    try std.testing.expect(!clear.hit);
    try std.testing.expectEqual(@as(f32, 1.0), clear.t);
    for (clear.normal) |v| try std.testing.expectEqual(@as(f32, 0), v);
    for (clear.position, short_target) |p, expected| {
        try std.testing.expectApproxEqAbs(expected, p, 1e-4);
    }
}

test "a filter checks its costs where it is made and where one is set" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // A negative or non-finite cost makes A* incoherent, so no filter holds
    // one and no query has to check for it.
    const bad = [_]f32{ -1, std.math.nan(f32), std.math.inf(f32), -std.math.inf(f32) };
    for (bad) |cost| {
        var desc = zrecast.defaultFilterDesc();
        desc.area_cost[zrecast.area_walkable] = cost;
        try expectRefusal(zrecast.Error.InvalidArgument, &failure, zrecast.QueryFilter.init(desc, &failure));
    }

    var desc = zrecast.defaultFilterDesc();
    desc.area_cost[7] = 3.5;
    desc.include_flags = 0x00ff;
    desc.exclude_flags = 0x0010;
    const filter = try zrecast.QueryFilter.init(desc, &failure);
    defer filter.deinit();
    try std.testing.expectEqual(desc, filter.describe());

    for (bad) |cost| {
        try expectRefusal(zrecast.Error.InvalidArgument, &failure, filter.setAreaCost(7, cost, &failure));
    }
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, filter.setAreaCost(zrecast.max_areas, 1, &failure));
    try std.testing.expectEqual(desc, filter.describe());

    try filter.setAreaCost(7, 0, &failure);
    filter.setIncludeFlags(0xffff);
    filter.setExcludeFlags(0);
    desc.area_cost[7] = 0;
    desc.include_flags = 0xffff;
    desc.exclude_flags = 0;
    try std.testing.expectEqual(desc, filter.describe());
}

test "a query a crowd or a path queue lends checks a box as an owned one does" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const crowd = try zrecast.Crowd.init(world.mesh, 8, 0.6, &failure);
    defer crowd.deinit();
    const queue = try zrecast.PathQueue.init(world.mesh, 256, 2048, &failure);
    defer queue.deinit();

    // Each of the three is a handle the package builds around a query
    // upstream owns, and each reads the navmesh's tile grid when it is made.
    // One built without it would check every box against no grid at all. The
    // box is fourteen million cells, over the ceiling on their product.
    const lent = [_]zrecast.BorrowedNavMeshQuery{
        try crowd.navMeshQuery(&failure),
        try (try crowd.pathQueue(&failure)).navMeshQuery(&failure),
        try queue.navMeshQuery(&failure),
    };
    for (lent) |query| {
        try expectRefusal(error.InvalidArgument, &failure, query.findNearestPoly(
            .{ 0, 0, 0 },
            .{ 1e5, 1, 1e5 },
            world.filter,
            &failure,
        ));
        const near = try query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
        try std.testing.expect(near.ref != null);
    }
}

test "a slice, a path request and a crowd keep their own copy of a filter" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const to = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    var whole: [256]zrecast.PolyRef = undefined;
    const one_shot = try world.query.findPath(from.ref.?, to.ref.?, from.point, to.point, world.filter, &whole, &failure);
    try std.testing.expect(!one_shot.partial);

    // Destroyed the moment the slice begins: Detour reads the filter on every
    // update, so the slice must be reading a copy.
    const lent = try zrecast.QueryFilter.initDefault(&failure);
    try world.query.slicedFindPathInit(from.ref.?, to.ref.?, from.point, to.point, lent, .{}, &failure);
    lent.deinit();
    var rounds: u32 = 0;
    while (rounds < 1000) : (rounds += 1) {
        if (!(try world.query.slicedFindPathUpdate(2, &failure)).in_progress) break;
    }
    var sliced: [256]zrecast.PolyRef = undefined;
    const finished = try world.query.slicedFindPathFinalize(&sliced, &failure);
    try std.testing.expectEqualSlices(zrecast.PolyRef, whole[0..one_shot.len], sliced[0..finished.len]);

    // The same for a path queue's request.
    const queue = try zrecast.PathQueue.init(world.mesh, 256, 2048, &failure);
    defer queue.deinit();
    const queued = try zrecast.QueryFilter.initDefault(&failure);
    const requested = try queue.request(from.ref.?, to.ref.?, from.point, to.point, queued, &failure);
    queued.deinit();
    try std.testing.expect(requested != null);
    const ref = requested.?;
    rounds = 0;
    while (rounds < 1000) : (rounds += 1) {
        try queue.update(64, &failure);
        if (try queue.requestStatus(ref, &failure) != .running) break;
    }
    try std.testing.expectEqual(zrecast.PathRequestState.ready, try queue.requestStatus(ref, &failure));
    var queued_path: [256]zrecast.PolyRef = undefined;
    const queued_len = try queue.result(ref, &queued_path, &failure);
    try std.testing.expectEqualSlices(zrecast.PolyRef, whole[0..one_shot.len], queued_path[0..queued_len]);

    // And a crowd's table: what it reads back is what it was given, after
    // the filter it was given is gone.
    const crowd = try zrecast.Crowd.init(world.mesh, 8, 0.6, &failure);
    defer crowd.deinit();
    var desc = zrecast.defaultFilterDesc();
    desc.area_cost[zrecast.area_walkable] = 2;
    desc.exclude_flags = 0x8000;
    const shared = try zrecast.QueryFilter.init(desc, &failure);
    try crowd.setFilter(2, shared, &failure);
    shared.deinit();
    try std.testing.expectEqual(desc, try crowd.filter(2, &failure));
}

test "queries reject the arguments that would fault inside Detour" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const to = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);

    const nan = std.math.nan(f32);
    var corridor: [16]zrecast.PolyRef = undefined;

    // A NaN position would poison every distance comparison in the search.
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.query.findPath(
        from.ref.?,
        to.ref.?,
        .{ nan, 0, 0 },
        to.point,
        world.filter,
        &corridor,
        &failure,
    ));

    // A zero reference is "no polygon" and cannot start a search.
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.query.findPath(
        forge(zrecast.PolyRef, 0),
        to.ref.?,
        from.point,
        to.point,
        world.filter,
        &corridor,
        &failure,
    ));

    // An empty output buffer.
    var none: [0]zrecast.PolyRef = .{};
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.query.findPath(
        from.ref.?,
        to.ref.?,
        from.point,
        to.point,
        world.filter,
        &none,
        &failure,
    ));

    // A companion array shorter than the point array: Detour writes all three
    // in lockstep and bounds-checks only the first.
    var corners: [8][3]f32 = undefined;
    var short_flags: [2]u8 = undefined;
    try expectRefusal(zrecast.Error.BufferTooSmall, &failure, world.query.findStraightPath(
        from.point,
        to.point,
        &.{from.ref.?},
        .{},
        &corners,
        &short_flags,
        null,
        &failure,
    ));

    // A corridor containing a zero reference.
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.query.findStraightPath(
        from.point,
        to.point,
        &.{ from.ref.?, forge(zrecast.PolyRef, 0) },
        .{},
        &corners,
        null,
        null,
        &failure,
    ));

    // A node pool of zero, and one past what Detour can index.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.NavMeshQuery.init(world.mesh, 0, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.NavMeshQuery.init(world.mesh, 65536, &failure),
    );

    // And 1 through 3, which Detour accepts and then corrupts the heap over:
    // its node pool sizes its hash table as dtNextPow2(max_nodes / 4), which is
    // zero below four, after which every bucket index is out of bounds. The
    // smallest accepted value must still produce a query that works.
    for ([_]u32{ 1, 2, 3 }) |too_few| {
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.NavMeshQuery.init(world.mesh, too_few, &failure),
        );
    }
    const smallest = try zrecast.NavMeshQuery.init(world.mesh, 4, &failure);
    defer smallest.deinit();
    const found = try smallest.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(found.ref != null);
}

test "a stale polygon reference from another navmesh is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(from.ref != null);

    // A reference with a plausible index but a salt that belongs to nothing.
    const bogus = forge(zrecast.PolyRef, from.ref.?.raw() ^ 0x8000_0000);
    var corridor: [16]zrecast.PolyRef = undefined;
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.query.findPath(
        bogus,
        from.ref.?,
        from.point,
        from.point,
        world.filter,
        &corridor,
        &failure,
    ));
}

//=============================================================================
// Area authoring
//=============================================================================

/// An area id for the tests below, clear of both `area_walkable` and
/// `area_null` so a polygon carrying it cannot be either by accident.
const marked_area: i32 = 7;

/// A flag bit no bake sets by default, so a filter keyed on it is testing the
/// authored table rather than the default one.
const marked_flag: u16 = 0x0002;

/// A band across the open half of the fixture, south of the wall.
///
/// It spans the straight line from (-8, -8) to (8, -8) and stops at z = -6,
/// which leaves the strip between it and the wall open. That is what makes a
/// detour possible, and so what makes a cost difference observable: with the
/// band cheap the corridor crosses it, with the band expensive it does not.
fn bandVolume(area: i32) zrecast.AreaVolume {
    return zrecast.boxVolume(area, -1, 2, .{ -3, -12 }, .{ 3, -6 });
}

/// A block over the gap at the wall's +X end — the only way from one half of
/// the fixture to the other.
fn gapVolume(area: i32) zrecast.AreaVolume {
    return zrecast.boxVolume(area, -1, 4, .{ 3, -3 }, .{ 12, 3 });
}

/// Bake, load and query the fixture, with authoring applied.
const AuthoredWorld = struct {
    poly: zrecast.PolyMesh,
    mesh: zrecast.NavMesh,
    query: zrecast.NavMeshQuery,

    fn init(authoring: zrecast.AreaAuthoring) !AuthoredWorld {
        var failure: zrecast.Failure = .{};
        const poly = try zrecast.PolyMesh.bake(
            zrecast.defaultConfig(),
            fixtureMesh(),
            authoring,
            null,
            &failure,
        );
        errdefer poly.deinit();
        const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
        errdefer mesh.deinit();
        const query = try zrecast.NavMeshQuery.init(mesh, 2048, &failure);
        return .{ .poly = poly, .mesh = mesh, .query = query };
    }

    fn deinit(self: AuthoredWorld) void {
        self.query.deinit();
        self.mesh.deinit();
        self.poly.deinit();
    }
};

/// Two points in the open half, on a straight line that crosses `bandVolume`.
const south_west = [3]f32{ -8, 0, -8 };
const south_east = [3]f32{ 8, 0, -8 };

/// How many polygons of a corridor carry `area`.
fn corridorAreaCount(
    mesh: zrecast.NavMesh,
    corridor: []const zrecast.PolyRef,
    area: i32,
) !usize {
    var failure: zrecast.Failure = .{};
    var found: usize = 0;
    for (corridor) |ref| {
        if (try mesh.polyArea(ref, &failure) == area) found += 1;
    }
    return found;
}

/// Finds a corridor between two points, or fails the test if either end is off
/// the mesh.
fn corridorBetween(
    world: AuthoredWorld,
    filter: zrecast.QueryFilter,
    from: [3]f32,
    to: [3]f32,
    out: []zrecast.PolyRef,
) !zrecast.PathResult {
    var failure: zrecast.Failure = .{};
    const start = try world.query.findNearestPoly(from, search_extents, filter, &failure);
    const end = try world.query.findNearestPoly(to, search_extents, filter, &failure);
    try std.testing.expect(start.ref != null);
    try std.testing.expect(end.ref != null);
    return world.query.findPath(
        start.ref.?,
        end.ref.?,
        start.point,
        end.point,
        filter,
        out,
        &failure,
    );
}

test "a costly area sends the path around it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const volumes = [_]zrecast.AreaVolume{bandVolume(marked_area)};
    const world = try AuthoredWorld.init(.{ .volumes = &volumes });
    defer world.deinit();

    var corridor: [128]zrecast.PolyRef = undefined;

    // Cheap: the corridor is free to cross the band, and the shortest route
    // does. Without this the expensive case below proves nothing.
    const cheap = try zrecast.QueryFilter.initDefault(&failure);
    defer cheap.deinit();
    const through = try corridorBetween(world, cheap, south_west, south_east, &corridor);
    try std.testing.expect(!through.partial);
    const crossed = try corridorAreaCount(world.mesh, corridor[0..through.len], marked_area);
    try std.testing.expect(crossed > 0);

    // Expensive: the same query, the same navmesh, a filter that charges more
    // for the band than the detour costs.
    var costly_desc = zrecast.defaultFilterDesc();
    costly_desc.area_cost[@intCast(marked_area)] = 50;
    const costly = try zrecast.QueryFilter.init(costly_desc, &failure);
    defer costly.deinit();
    const around = try corridorBetween(world, costly, south_west, south_east, &corridor);
    try std.testing.expect(!around.partial);
    const avoided = try corridorAreaCount(world.mesh, corridor[0..around.len], marked_area);
    try std.testing.expectEqual(@as(usize, 0), avoided);
}

test "a volume marked unwalkable carves a hole a path cannot cross" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    var corridor: [128]zrecast.PolyRef = undefined;

    // The gap at the wall's end is the only route between the two halves, and
    // an unauthored bake finds it.
    {
        const open = try AuthoredWorld.init(.{});
        defer open.deinit();
        const path = try corridorBetween(open, filter, fixture.start, fixture.goal, &corridor);
        try std.testing.expect(!path.partial);
    }

    // Blocking it with an area_null volume leaves the goal unreachable, which
    // Detour reports as a partial path rather than a short one.
    const volumes = [_]zrecast.AreaVolume{gapVolume(zrecast.area_null)};
    const blocked = try AuthoredWorld.init(.{ .volumes = &volumes });
    defer blocked.deinit();
    const path = try corridorBetween(blocked, filter, fixture.start, fixture.goal, &corridor);
    try std.testing.expect(path.partial);
}

test "the area-to-flag table decides which polygons a filter admits" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    var table = @as([c.max_areas]u16, @splat(0));
    table[zrecast.area_walkable] = zrecast.poly_flag_walkable;
    table[@intCast(marked_area)] = marked_flag;

    const volumes = [_]zrecast.AreaVolume{bandVolume(marked_area)};
    const world = try AuthoredWorld.init(.{
        .volumes = &volumes,
        .area_flags = &table,
    });
    defer world.deinit();

    // A point inside the band carries the table's flag, not the default one.
    const inside = [3]f32{ 0, 0, -8 };
    var admits_all_desc = zrecast.defaultFilterDesc();
    admits_all_desc.include_flags = zrecast.poly_flag_walkable | marked_flag;
    const admits_all = try zrecast.QueryFilter.init(admits_all_desc, &failure);
    defer admits_all.deinit();
    const found = try world.query.findNearestPoly(inside, search_extents, admits_all, &failure);
    try std.testing.expect(found.ref != null);
    try std.testing.expectEqual(marked_area, try world.mesh.polyArea(found.ref.?, &failure));
    try std.testing.expectEqual(marked_flag, try world.mesh.polyFlags(found.ref.?, &failure));

    // A filter that excludes that flag cannot see the polygon at all, which is
    // the difference between an area and a flag: one costs, the other refuses.
    var excludes_band_desc = zrecast.defaultFilterDesc();
    excludes_band_desc.include_flags = zrecast.poly_flag_walkable | marked_flag;
    excludes_band_desc.exclude_flags = marked_flag;
    const excludes_band = try zrecast.QueryFilter.init(excludes_band_desc, &failure);
    defer excludes_band.deinit();
    const hidden = try world.query.findNearestPoly(inside, search_extents, excludes_band, &failure);
    if (hidden.ref) |ref| {
        try std.testing.expect(try world.mesh.polyArea(ref, &failure) != marked_area);
    }
}

test "a polygon's area and flags can be rewritten after the bake" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(near.ref != null);
    const ref = near.ref.?;

    // What the bake decided.
    try std.testing.expectEqual(@as(i32, zrecast.area_walkable), try world.mesh.polyArea(ref, &failure));
    try std.testing.expectEqual(zrecast.poly_flag_walkable, try world.mesh.polyFlags(ref, &failure));

    try world.mesh.setPolyArea(ref, marked_area, &failure);
    try std.testing.expectEqual(marked_area, try world.mesh.polyArea(ref, &failure));

    // Clearing the flags takes the polygon out of every query that filters on
    // them, which is what makes this a runtime mechanism rather than a label.
    try world.mesh.setPolyFlags(ref, 0, &failure);
    try std.testing.expectEqual(@as(u16, 0), try world.mesh.polyFlags(ref, &failure));
    const after = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    if (after.ref) |other| try std.testing.expect(other != ref);
}

test "the polygon accessors refuse a reference they cannot resolve" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(near.ref != null);
    const ref = near.ref.?;

    // Zero is "no polygon" everywhere else in the API, and is not a query that
    // failed.
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.polyArea(forge(zrecast.PolyRef, 0), &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.polyFlags(forge(zrecast.PolyRef, 0), &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.setPolyArea(forge(zrecast.PolyRef, 0), 1, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.setPolyFlags(forge(zrecast.PolyRef, 0), 1, &failure));

    // An area id Detour would silently truncate into its six-bit field.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.setPolyArea(ref, c.max_areas, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.setPolyArea(ref, -1, &failure),
    );

    // A plausible index carrying a salt that belongs to nothing.
    const bogus = forge(zrecast.PolyRef, ref.raw() ^ 0x8000_0000);
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.polyArea(bogus, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.setPolyFlags(bogus, 1, &failure));
}

test "area authoring Recast could not read is refused before anything is baked" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const mesh = fixtureMesh();
    const config = zrecast.defaultConfig();

    const square = [_]f32{ -1, 0, -1, 1, 0, -1, 1, 0, 1, -1, 0, 1 };
    const good_convex = try zrecast.convexVolume(marked_area, -1, 2, &square, &failure);

    // Each of these is a way for a volume to describe geometry Recast would
    // read past the end of, rasterise as a NaN comparison, or index an
    // area-cost table with.
    var out_of_range_area = good_convex;
    out_of_range_area.area = c.max_areas;

    var negative_area = good_convex;
    negative_area.area = -1;

    var inverted_extent = good_convex;
    inverted_extent.y_min = 2;
    inverted_extent.y_max = -1;

    var nan_extent = good_convex;
    nan_extent.y_max = std.math.nan(f32);

    const nan_square = [_]f32{ -1, 0, -1, 1, 0, -1, 1, std.math.nan(f32), 1, -1, 0, 1 };
    const nan_vertex = try zrecast.convexVolume(marked_area, -1, 2, &nan_square, &failure);

    var no_verts = good_convex;
    no_verts.verts = null;

    var too_few_verts = good_convex;
    too_few_verts.vert_count = 2;

    const zero_radius = zrecast.cylinderVolume(marked_area, -1, 2, .{ 0, 0 }, 0);
    const nan_radius = zrecast.cylinderVolume(marked_area, -1, 2, .{ 0, 0 }, std.math.nan(f32));
    const inverted_box = zrecast.boxVolume(marked_area, -1, 2, .{ 3, 3 }, .{ -3, -3 });

    const bad = [_]zrecast.AreaVolume{
        out_of_range_area, negative_area, inverted_extent, nan_extent,
        nan_vertex,        no_verts,      too_few_verts,   zero_radius,
        nan_radius,        inverted_box,
    };
    for (bad) |volume| {
        const volumes = [_]zrecast.AreaVolume{volume};
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.PolyMesh.bake(config, mesh, .{ .volumes = &volumes }, null, &failure),
        );
    }

    // A flag on area_null admits a polygon nothing may stand on.
    var walkable_null = @as([c.max_areas]u16, @splat(0));
    walkable_null[zrecast.area_null] = zrecast.poly_flag_walkable;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.PolyMesh.bake(config, mesh, .{ .area_flags = &walkable_null }, null, &failure),
    );

    // A vertex array that is not whole vertices cannot become a footprint.
    const ragged = [_]f32{ 0, 0, 0, 1, 0 };
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.convexVolume(marked_area, -1, 2, &ragged, &failure),
    );
    const two_verts = [_]f32{ 0, 0, 0, 1, 0, 1 };
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.convexVolume(marked_area, -1, 2, &two_verts, &failure),
    );

    // The positive control: the same volume, unbroken, bakes.
    const ok_volumes = [_]zrecast.AreaVolume{good_convex};
    const baked = try zrecast.PolyMesh.bake(config, mesh, .{ .volumes = &ok_volumes }, null, &failure);
    baked.deinit();
}

test "a tile bake applies the same authoring the whole-world bake does" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const config = tiledConfig();
    const grid = try zrecast.tileGrid(config, fixtureMesh(), &failure);

    const volumes = [_]zrecast.AreaVolume{bandVolume(marked_area)};
    const authoring = zrecast.AreaAuthoring{ .volumes = &volumes };

    const mesh = try zrecast.NavMesh.initTiled(grid, 64, 1 << 14, &failure);
    defer mesh.deinit();

    var z: i32 = 0;
    while (z < grid.tile_count_z) : (z += 1) {
        var x: i32 = 0;
        while (x < grid.tile_count_x) : (x += 1) {
            const tile = try zrecast.PolyMesh.bakeTile(
                config,
                fixtureMesh(),
                grid,
                x,
                z,
                authoring,
                null,
                &failure,
            ) orelse continue;
            defer tile.deinit();

            const bytes = try zrecast.buildTileData(tile, x, z, 0, null, &failure);
            defer bytes.deinit();
            _ = try mesh.addTile(.init(bytes.bytes), &failure);
        }
    }

    // The band lies inside the tiled world, so the polygon under a point in it
    // carries the authored area rather than the default one.
    const query = try zrecast.NavMeshQuery.init(mesh, 2048, &failure);
    defer query.deinit();
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const found = try query.findNearestPoly(.{ 0, 0, -8 }, search_extents, filter, &failure);
    try std.testing.expect(found.ref != null);
    try std.testing.expectEqual(marked_area, try mesh.polyArea(found.ref.?, &failure));
}

//=============================================================================
// Off-mesh connections
//=============================================================================

/// A jump over the wall, well clear of its ends.
///
/// Both endpoints sit on ground the fixture really has — the wall occupies
/// z in [-0.3, 0.3] and erosion clears a little more — so each end attaches to
/// a polygon, and the pair is far shorter than rounding the wall at x = 4.
fn wallJump(bidirectional: bool) zrecast.OffMeshConnection {
    return .{
        .start = .{ -8, 0, -2 },
        .end = .{ -8, 0, 2 },
        .radius = 2,
        .area = zrecast.area_walkable,
        .flags = zrecast.poly_flag_walkable,
        .bidirectional = if (bidirectional) c.c_true else c.c_false,
        .user_id = 0x5AFE,
    };
}

/// Bake, load and query the fixture with `authoring` on its single tile.
const LinkedWorld = struct {
    poly: zrecast.PolyMesh,
    mesh: zrecast.NavMesh,
    query: zrecast.NavMeshQuery,
    filter: zrecast.QueryFilter,

    fn init(authoring: ?zrecast.TileAuthoring) !LinkedWorld {
        var failure: zrecast.Failure = .{};
        const poly = try bakeFixture(null);
        errdefer poly.deinit();
        const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, authoring, &failure);
        errdefer mesh.deinit();
        const query = try zrecast.NavMeshQuery.init(mesh, 2048, &failure);
        errdefer query.deinit();
        const filter = try zrecast.QueryFilter.initDefault(&failure);
        return .{
            .poly = poly,
            .mesh = mesh,
            .query = query,
            .filter = filter,
        };
    }

    fn deinit(self: LinkedWorld) void {
        self.filter.deinit();
        self.query.deinit();
        self.mesh.deinit();
        self.poly.deinit();
    }

    /// Whether a path between two points routes through an off-mesh
    /// connection, judged two ways at once: a corner the string-pull flags,
    /// and a polygon in the corridor whose type says so. Both have to agree.
    fn crossesLink(self: LinkedWorld, from: [3]f32, to: [3]f32) !bool {
        var failure: zrecast.Failure = .{};
        const start = try self.query.findNearestPoly(from, search_extents, self.filter, &failure);
        const end = try self.query.findNearestPoly(to, search_extents, self.filter, &failure);
        try std.testing.expect(start.ref != null);
        try std.testing.expect(end.ref != null);

        var corridor: [128]zrecast.PolyRef = undefined;
        const path = try self.query.findPath(
            start.ref.?,
            end.ref.?,
            start.point,
            end.point,
            self.filter,
            &corridor,
            &failure,
        );
        try std.testing.expect(!path.partial);

        var by_type = false;
        for (corridor[0..path.len]) |ref| {
            if (try self.mesh.polyType(ref, &failure) == .offmesh_connection) by_type = true;
        }

        var points: [32][3]f32 = undefined;
        var flags: [32]u8 = undefined;
        const pulled = try self.query.findStraightPath(
            start.point,
            end.point,
            corridor[0..path.len],
            .{},
            &points,
            &flags,
            null,
            &failure,
        );
        var by_flag = false;
        for (flags[0..pulled.len]) |flag| {
            if (flag & zrecast.straightpath_offmesh_connection != 0) by_flag = true;
        }

        try std.testing.expectEqual(by_type, by_flag);
        return by_type;
    }
};

test "an off-mesh connection is a corner a path can be told to animate" {
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // Without one, the only route is around the wall's end and nothing in the
    // package can produce a ZRC_STRAIGHTPATH_OFFMESH_CONNECTION corner.
    {
        const plain = try LinkedWorld.init(null);
        defer plain.deinit();
        try std.testing.expect(!try plain.crossesLink(fixture.start, fixture.goal));
    }

    const links = [_]zrecast.OffMeshConnection{wallJump(true)};
    const linked = try LinkedWorld.init(.{ .connections = &links });
    defer linked.deinit();
    try std.testing.expect(try linked.crossesLink(fixture.start, fixture.goal));
}

test "a corridor crosses an off-mesh connection, and says when it was not at one" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const links = [_]zrecast.OffMeshConnection{wallJump(true)};
    const world = try LinkedWorld.init(.{ .connections = &links });
    defer world.deinit();
    const start = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const end = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    var polys: [128]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(start.ref.?, end.ref.?, start.point, end.point, world.filter, &polys, &failure);
    const at = for (polys[0..path.len], 0..) |ref, i| {
        if (try world.mesh.polyType(ref, &failure) == .offmesh_connection) break i;
    } else return error.NoConnectionOnThePath;
    try std.testing.expect(at > 0);

    const corridor = try zrecast.PathCorridor.init(polys.len, &failure);
    defer corridor.deinit();
    try corridor.reset(start.ref, start.point, &failure);
    try corridor.setCorridor(end.point, polys[0..path.len], &failure);

    const crossed = try corridor.moveOverOffMeshConnection(polys[at], world.query, &failure);
    try std.testing.expect(crossed.moved);
    try std.testing.expectEqual(polys[at - 1], crossed.from.?);
    try std.testing.expectEqual(polys[at], crossed.connection.?);

    // The connection is behind the corridor now, so a second crossing is
    // answered "not there" with no polygon in it.
    const again = try corridor.moveOverOffMeshConnection(polys[at], world.query, &failure);
    try std.testing.expect(!again.moved);
    try std.testing.expectEqual(@as(?zrecast.PolyRef, null), again.from);
    try std.testing.expectEqual(@as(?zrecast.PolyRef, null), again.connection);
}

test "a one-way connection cannot be discovered from the far end" {
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const links = [_]zrecast.OffMeshConnection{wallJump(false)};
    const world = try LinkedWorld.init(.{ .connections = &links });
    defer world.deinit();

    // A to B is what the connection is for.
    try std.testing.expect(try world.crossesLink(fixture.start, fixture.goal));
    // B to A is the same two points the other way round. DT_OFFMESH_CON_BIDIR
    // gates exactly one link — the entry onto the connection from B's ground
    // polygon — so without it pathfinding never finds the connection from that
    // side and takes the long way round instead.
    try std.testing.expect(!try world.crossesLink(fixture.goal, fixture.start));
}

test "a connection reads back as it was authored" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const authored = wallJump(true);
    const links = [_]zrecast.OffMeshConnection{authored};
    const world = try LinkedWorld.init(.{ .connections = &links, .user_id = 0xC0FFEE });
    defer world.deinit();

    // The connection owns the tile's last polygon, so walking a corridor that
    // uses it is how to find its reference without assuming an encoding.
    const start = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const end = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try std.testing.expect(start.ref != null and end.ref != null);
    var corridor: [128]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        start.ref.?,
        end.ref.?,
        start.point,
        end.point,
        world.filter,
        &corridor,
        &failure,
    );
    var link_ref: ?zrecast.PolyRef = null;
    var ground_ref: ?zrecast.PolyRef = null;
    var before_link: ?zrecast.PolyRef = null;
    var previous: ?zrecast.PolyRef = null;
    for (corridor[0..path.len]) |ref| {
        switch (try world.mesh.polyType(ref, &failure)) {
            .offmesh_connection => {
                link_ref = ref;
                before_link = previous;
            },
            .ground => ground_ref = ref,
        }
        previous = ref;
    }
    try std.testing.expect(link_ref != null);
    try std.testing.expect(ground_ref != null);
    try std.testing.expect(before_link != null);

    // An off-mesh polygon is two vertices and no detail sub-mesh. The detail
    // array is sized for ground polygons only, so reading one for this polygon
    // would run past its end.
    const link_poly = try world.mesh.polyInfo(link_ref.?, &failure);
    try std.testing.expectEqual(@as(u8, 2), link_poly.vert_count);
    try std.testing.expectEqual(@as(u8, 0), link_poly.detail_tri_count);
    try std.testing.expectEqual(@as(u8, 0), link_poly.detail_vert_count);
    try std.testing.expectEqual(@as(u32, 0), link_poly.detail_tri_base);
    try std.testing.expectEqual(@as(u32, 0), link_poly.detail_vert_base);
    const ground_poly = try world.mesh.polyInfo(ground_ref.?, &failure);
    try std.testing.expect(ground_poly.detail_tri_count > 0);

    const read = try world.mesh.offMeshConnection(link_ref.?, &failure);
    try std.testing.expectEqual(authored.start, read.start);
    try std.testing.expectEqual(authored.end, read.end);
    try std.testing.expectEqual(authored.radius, read.radius);
    try std.testing.expectEqual(authored.user_id, read.user_id);
    try std.testing.expectEqual(c.c_true, read.bidirectional);
    try std.testing.expectEqual(authored.flags, read.flags);
    try std.testing.expectEqual(authored.area, read.area);
    // Both endpoints are inside the one tile, which is the only case a
    // single-tile navmesh wires at both ends.
    try std.testing.expectEqual(@as(i32, 255), read.end_side);

    // The endpoints Detour attached to are near the authored ones but snapped
    // onto polygons, so they agree in xz to well inside the search radius.
    // `prev_ref` is the corridor's polygon before the link, which is what makes
    // the pair come back the way round it was authored.
    const ends = try world.mesh.offMeshConnectionEndPoints(before_link, link_ref.?, &failure);
    for ([_]usize{ 0, 2 }) |axis| {
        try std.testing.expect(@abs(ends[0][axis] - authored.start[axis]) < authored.radius);
        try std.testing.expect(@abs(ends[1][axis] - authored.end[axis]) < authored.radius);
    }

    // Zero is not a neutral previous polygon: it is "arrived from somewhere
    // that is not endpoint A", so the pair comes back reversed. Asserting that
    // is what keeps the header's rule from being a sentence nothing checks.
    const reversed = try world.mesh.offMeshConnectionEndPoints(null, link_ref.?, &failure);
    try std.testing.expectEqual(ends[0], reversed[1]);
    try std.testing.expectEqual(ends[1], reversed[0]);

    // The tile carries the opaque id it was built with.
    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    try std.testing.expectEqual(@as(u32, 0xC0FFEE), try world.mesh.tileUserId(tile, &failure));

    // Refusals. A ground polygon is not a connection, and zero is not a
    // polygon at all.
    try expectRefusal(
        zrecast.Error.QueryFailed,
        &failure,
        world.mesh.offMeshConnection(ground_ref.?, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.offMeshConnection(forge(zrecast.PolyRef, 0), &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.offMeshConnectionEndPoints(null, forge(zrecast.PolyRef, 0), &failure),
    );
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.polyType(forge(zrecast.PolyRef, 0), &failure));
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileUserId(forge(zrecast.TileRef, 0), &failure),
    );
}

test "a connection Detour could not wire is refused before anything is built" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();

    const good = wallJump(true);

    var nan_start = good;
    nan_start.start[1] = std.math.nan(f32);

    var infinite_end = good;
    infinite_end.end[0] = std.math.inf(f32);

    var zero_radius = good;
    zero_radius.radius = 0;

    var negative_radius = good;
    negative_radius.radius = -1;

    var nan_radius = good;
    nan_radius.radius = std.math.nan(f32);

    var out_of_range_area = good;
    out_of_range_area.area = c.max_areas;

    var negative_area = good;
    negative_area.area = -1;

    const bad = [_]zrecast.OffMeshConnection{
        nan_start,  infinite_end,      zero_radius,   negative_radius,
        nan_radius, out_of_range_area, negative_area,
    };
    for (bad) |connection| {
        const links = [_]zrecast.OffMeshConnection{connection};
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = &links }, &failure),
        );
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.buildTileData(poly, 0, 0, 0, .{ .connections = &links }, &failure),
        );
    }

    // The positive control: the same connection, unbroken, builds.
    const ok = [_]zrecast.OffMeshConnection{good};
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = &ok }, &failure);
    mesh.deinit();
}

test "an image whose off-mesh header fields disagree is rejected" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const links = [_]zrecast.OffMeshConnection{wallJump(true)};
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = &links }, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    const original = image.bytes;

    // The same dtMeshHeader offsets the doctored-header test anchors.
    const off_poly_count = 24;
    const off_detail_mesh_count = 36;
    const off_bv_node_count = 48;
    const off_off_mesh_con_count = 52;
    const off_off_mesh_base = 56;

    const poly_count = std.mem.readInt(i32, original[off_poly_count..][0..4], .little);
    const off_mesh_base = std.mem.readInt(i32, original[off_off_mesh_base..][0..4], .little);
    const con_count = std.mem.readInt(i32, original[off_off_mesh_con_count..][0..4], .little);

    // The image really does carry the connection, or nothing below is testing
    // the off-mesh path at all.
    try std.testing.expectEqual(@as(i32, 1), con_count);
    try std.testing.expectEqual(poly_count, off_mesh_base + con_count);
    try std.testing.expectEqual(
        off_mesh_base,
        std.mem.readInt(i32, original[off_detail_mesh_count..][0..4], .little),
    );
    try std.testing.expectEqual(
        off_mesh_base * 2,
        std.mem.readInt(i32, original[off_bv_node_count..][0..4], .little),
    );

    const Case = struct { name: []const u8, offset: usize, value: i32 };
    const cases = [_]Case{
        // offMeshBase and offMeshConCount must together cover polyCount
        // exactly: a gap leaves ground polygons typed as connections, and an
        // overlap leaves connections indexing off the end of offMeshCons.
        .{ .name = "offMeshBase one low", .offset = off_off_mesh_base, .value = off_mesh_base - 1 },
        .{ .name = "offMeshBase one high", .offset = off_off_mesh_base, .value = off_mesh_base + 1 },
        // The value that would make the sum itself overflow, in the check
        // written to catch it.
        .{ .name = "offMeshBase at INT_MAX", .offset = off_off_mesh_base, .value = std.math.maxInt(i32) },
        .{ .name = "a negative offMeshBase", .offset = off_off_mesh_base, .value = -1 },
        .{ .name = "a negative connection count", .offset = off_off_mesh_con_count, .value = -1 },
        .{ .name = "one connection too many", .offset = off_off_mesh_con_count, .value = con_count + 1 },
        // detailMeshCount covers ground polygons only; claiming one per
        // polygon would read a sub-mesh past the end of the array.
        .{ .name = "a detail mesh per polygon", .offset = off_detail_mesh_count, .value = poly_count },
        // The BV tree is two nodes per ground polygon, not per polygon.
        .{ .name = "a BV tree sized for every polygon", .offset = off_bv_node_count, .value = poly_count * 2 },
    };

    const copy = try gpa.alloc(u8, original.len);
    defer gpa.free(copy);
    for (cases) |case| {
        @memcpy(copy, original);
        std.mem.writeInt(i32, copy[case.offset..][0..4], case.value, .little);
        expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure)) catch |e| {
            std.debug.print("accepted: {s}\n", .{case.name});
            return e;
        };
    }

    // Each case below shrinks its array to match the patched count, so the
    // layout still adds up and only the count itself can be what rejects it.
    // dtMeshHeader is 100 bytes and every array before the detail meshes has a
    // stride that is a multiple of four, so TileLayoutOf inserts no padding here.
    const off_vert_count = 28;
    const off_max_link_count = 32;
    const vert_count = std.mem.readInt(i32, original[off_vert_count..][0..4], .little);
    const max_link_count = std.mem.readInt(i32, original[off_max_link_count..][0..4], .little);
    const detail_meshes: usize = @intCast(100 + 12 * vert_count + 32 * poly_count +
        12 * max_link_count);

    {
        // One detail sub-mesh short of a ground polygon. Detour indexes
        // detailMeshes by polygon index with no bound of its own, so the last
        // ground polygon would read a sub-mesh past the end of the array.
        const short = try gpa.alloc(u8, original.len - 12);
        defer gpa.free(short);
        const cut = detail_meshes + 12 * @as(usize, @intCast(off_mesh_base - 1));
        @memcpy(short[0..cut], original[0..cut]);
        @memcpy(short[cut..], original[cut + 12 ..]);
        std.mem.writeInt(i32, short[off_detail_mesh_count..][0..4], off_mesh_base - 1, .little);

        // Filled with a plausible dtPolyDetail — no vertices of its own, one
        // triangle borrowed from the front of the array — so the sub-mesh that
        // polygon now reads is not rejected for some incidental reason. The
        // header's detailMeshCount check is a well-formedness assertion no mutation
        // here can fail: a short array is caught by the detail-mesh bounds.
        @memset(short[cut..][0..12], 0);
        short[cut + 9] = 1;
        try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(short), &failure));
    }

    // The untouched image must still load, or every rejection above proves
    // nothing.
    @memcpy(copy, original);
    const reloaded = try zrecast.NavMesh.initFromBytes(.init(copy), &failure);
    reloaded.deinit();
}

test "an image whose off-mesh connection lies about itself is rejected" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const links = [_]zrecast.OffMeshConnection{wallJump(true)};
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, .{ .connections = &links }, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    const original = image.bytes;

    // dtOffMeshConnection is the last array in a tile image and is 36 bytes, so
    // the single connection this navmesh carries is its final record. Field
    // offsets within it, anchored by the assertions below.
    const record = original.len - 36;
    const off_pos = 0;
    const off_rad = 24;
    const off_poly = 28;
    const off_flags = 30;
    const off_side = 31;
    const off_off_mesh_base = 56;

    const off_mesh_base = std.mem.readInt(i32, original[off_off_mesh_base..][0..4], .little);
    // The record really is where it is assumed to be: connection 0 owns the
    // first off-mesh polygon, its side says "inside this tile", and its only
    // flag is the bidirectional one it was authored with.
    try std.testing.expectEqual(
        @as(u16, @intCast(off_mesh_base)),
        std.mem.readInt(u16, original[record + off_poly ..][0..2], .little),
    );
    try std.testing.expectEqual(@as(u8, 255), original[record + off_side]);
    try std.testing.expectEqual(@as(u8, 1), original[record + off_flags]);

    const copy = try gpa.alloc(u8, original.len);
    defer gpa.free(copy);

    const Patch = struct { name: []const u8, offset: usize, bytes: []const u8 };
    const nan = std.mem.toBytes(std.math.nan(f32));
    const negative = std.mem.toBytes(@as(f32, -1));
    const patches = [_]Patch{
        // The sharpest one. baseOffMeshLinks indexes tile->polys with this and
        // then writes through tile->verts[poly->verts[0] * 3], so a wrong value
        // is an out-of-bounds write and not merely a wrong answer.
        .{ .name = "a connection pointing at a ground polygon", .offset = record + off_poly, .bytes = &.{ 0, 0 } },
        .{ .name = "a connection pointing past the polygons", .offset = record + off_poly, .bytes = &.{ 0xff, 0xff } },
        // classifyOffMeshPoint emits 0-7 or 255 and nothing else.
        .{ .name = "a side code no classification produces", .offset = record + off_side, .bytes = &.{8} },
        .{ .name = "a side code just below the inside marker", .offset = record + off_side, .bytes = &.{254} },
        // DT_OFFMESH_CON_BIDIR is the only bit the builder ever sets.
        .{ .name = "a connection flag Detour never sets", .offset = record + off_flags, .bytes = &.{2} },
        // A radius that is not a number makes every distance comparison in
        // baseOffMeshLinks false, and a negative one an inverted search box.
        .{ .name = "a radius that is not a number", .offset = record + off_rad, .bytes = &nan },
        .{ .name = "a negative radius", .offset = record + off_rad, .bytes = &negative },
        .{ .name = "an endpoint that is not a number", .offset = record + off_pos, .bytes = &nan },
    };

    for (patches) |patch| {
        @memcpy(copy, original);
        @memcpy(copy[patch.offset..][0..patch.bytes.len], patch.bytes);
        expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure)) catch |e| {
            std.debug.print("accepted: {s}\n", .{patch.name});
            return e;
        };
    }

    // A BV-tree leaf naming an off-mesh polygon. The tree sits immediately
    // before the connection array, sixteen bytes per node with the polygon
    // index in the last four; such a leaf would let findNearestPolyInTile
    // return a connection's own polygon as ground.
    // See docs/design.md, Known upstream behaviour: `queryPolygonsInTile`.
    const off_bv_node_count = 48;
    const bv_node_count = std.mem.readInt(i32, original[off_bv_node_count..][0..4], .little);
    try std.testing.expect(bv_node_count > 0);
    const bvtree = record - @as(usize, @intCast(bv_node_count)) * 16;
    var leaf: ?usize = null;
    for (0..@intCast(bv_node_count)) |i| {
        const at = bvtree + i * 16 + 12;
        if (std.mem.readInt(i32, original[at..][0..4], .little) >= 0) {
            leaf = at;
            break;
        }
    }
    try std.testing.expect(leaf != null);
    @memcpy(copy, original);
    std.mem.writeInt(i32, copy[leaf.?..][0..4], off_mesh_base, .little);
    try expectRefusal(zrecast.Error.BadFormat, &failure, zrecast.validate(.init(copy), &failure));

    // The untouched image must still load.
    @memcpy(copy, original);
    const reloaded = try zrecast.NavMesh.initFromBytes(.init(copy), &failure);
    reloaded.deinit();
}

//=============================================================================
// Tile state
//=============================================================================

test "a tile's state saves and restores the flags a query can see" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(near.ref != null);
    const ref = near.ref.?;

    try world.mesh.setPolyFlags(ref, marked_flag, &failure);
    try world.mesh.setPolyArea(ref, marked_area, &failure);

    const size = try world.mesh.tileStateSize(tile, &failure);
    try std.testing.expect(size > 0);
    const saved = try gpa.alloc(u8, size);
    defer gpa.free(saved);
    try world.mesh.storeTileState(tile, saved, &failure);

    // Change both, and observe the change through a query rather than through
    // the accessor that wrote it.
    try world.mesh.setPolyFlags(ref, 0, &failure);
    try world.mesh.setPolyArea(ref, zrecast.area_walkable, &failure);
    const gone = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    if (gone.ref) |other| try std.testing.expect(other != ref);

    try world.mesh.restoreTileState(tile, .init(saved), &failure);
    try std.testing.expectEqual(marked_flag, try world.mesh.polyFlags(ref, &failure));
    try std.testing.expectEqual(marked_area, try world.mesh.polyArea(ref, &failure));

    // The length has to be exact, because nothing else would catch a blob and
    // a tile that have since disagreed: upstream sizes the polygon array it
    // reads back from the live tile, not from the blob.
    try expectRefusal(
        zrecast.Error.BufferTooSmall,
        &failure,
        world.mesh.storeTileState(tile, saved[0 .. size - 1], &failure),
    );
    const oversized = try gpa.alloc(u8, size + 1);
    defer gpa.free(oversized);
    @memcpy(oversized[0..size], saved);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.storeTileState(tile, oversized, &failure),
    );
    try expectRefusal(
        zrecast.Error.BufferTooSmall,
        &failure,
        world.mesh.restoreTileState(tile, .init(saved[0 .. size - 1]), &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.restoreTileState(tile, .init(oversized), &failure),
    );

    // A reference to no tile at all.
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.tileStateSize(forge(zrecast.TileRef, 0), &failure));
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.storeTileState(forge(zrecast.TileRef, 0), saved, &failure),
    );

    // The blob carries a magic and a version of its own, distinct from the
    // tile image's, and restoring one that is not this format is refused
    // before any polygon is touched.
    const doctored = try gpa.alloc(u8, size);
    defer gpa.free(doctored);

    @memcpy(doctored, saved);
    std.mem.writeInt(i32, doctored[0..4], 0, .little);
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        world.mesh.restoreTileState(tile, .init(doctored), &failure),
    );

    @memcpy(doctored, saved);
    std.mem.writeInt(i32, doctored[4..8], 99, .little);
    try expectRefusal(
        zrecast.Error.UnsupportedVersion,
        &failure,
        world.mesh.restoreTileState(tile, .init(doctored), &failure),
    );

    // And the untouched blob still restores, so the two rejections above are
    // about what was changed rather than about the blob at large.
    try world.mesh.restoreTileState(tile, .init(saved), &failure);
    try std.testing.expectEqual(marked_flag, try world.mesh.polyFlags(ref, &failure));

    // At any alignment: upstream writes and reads the blob as structs, and a
    // caller's bytes may sit at an odd address.
    const odd = try gpa.alignedAlloc(u8, .@"2", size + 1);
    defer gpa.free(odd);
    try world.mesh.storeTileState(tile, odd[1..], &failure);
    try std.testing.expectEqualSlices(u8, saved, odd[1..]);
    try world.mesh.restoreTileState(tile, .init(odd[1..]), &failure);
    try std.testing.expectEqual(marked_flag, try world.mesh.polyFlags(ref, &failure));
}

test "state from one tile does not restore onto another" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();
    try std.testing.expect(world.mesh.tileCount() >= 2);

    const first = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    const second = (try world.mesh.tileRefAtIndex(1, &failure)).?;

    const size = try world.mesh.tileStateSize(first, &failure);
    const saved = try gpa.alloc(u8, size);
    defer gpa.free(saved);
    try world.mesh.storeTileState(first, saved, &failure);

    // The blob carries the reference it came from. Restoring it onto a
    // different tile is refused even when the two happen to be the same size,
    // which is the only thing standing between a save file and a tile it does
    // not describe.
    const second_size = try world.mesh.tileStateSize(second, &failure);
    if (second_size == size) {
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            world.mesh.restoreTileState(second, .init(saved), &failure),
        );
    }
    try world.mesh.restoreTileState(first, .init(saved), &failure);
}

/// The fixture's image and the state its one tile stores, for the
/// tile-state property.
const StateSeed = struct {
    image: []const u8,
    state: []const u8,

    fn init() !StateSeed {
        var failure: zrecast.Failure = .{};
        zrecast.setAllocator(std.testing.allocator);
        defer zrecast.resetAllocator();
        const world = try World.init();
        defer world.deinit();
        const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
        const state = try std.testing.allocator.alloc(u8, try world.mesh.tileStateSize(tile, &failure));
        defer std.testing.allocator.free(state);
        try world.mesh.storeTileState(tile, state, &failure);
        const image = try world.mesh.serialize(&failure);
        defer image.deinit();
        const image_copy = try keep(image.bytes);
        errdefer release(image_copy);
        return .{ .image = image_copy, .state = try keep(state) };
    }

    fn deinit(seed: StateSeed) void {
        release(seed.image);
        release(seed.state);
    }
};

/// Any bytes restored as a tile's state: refused, or exactly the tile's
/// size and onto a navmesh that still answers.
fn anyState(seed: *const StateSeed, case: *shakedown.Case) !void {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const bytes = try caseBytes(case, &.{seed.state});
    const mesh = try zrecast.NavMesh.initFromBytes(.init(seed.image), &failure);
    defer mesh.deinit();
    const tile = (try mesh.tileRefAtIndex(0, &failure)).?;

    mesh.restoreTileState(tile, .init(bytes), &failure) catch return;
    try std.testing.expectEqual(try mesh.tileStateSize(tile, &failure), bytes.len);
    const query = try zrecast.NavMeshQuery.init(mesh, 256, &failure);
    defer query.deinit();
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    _ = query.findNearestPoly(fixture.start, search_extents, filter, &failure) catch {};
}

test "any bytes restored as a tile's state are refused, or fit the tile exactly" {
    var seed = try StateSeed.init();
    defer seed.deinit();
    try shakedown.check(std.testing.allocator, &seed, anyState, .{});
}

//=============================================================================
// Reading a navmesh back
//=============================================================================

// Every accessor below is checked against something that reached the same fact
// by another route — a query, a bake count, a tile bound — rather than against
// another accessor. A read-back that only agrees with itself would pass while
// reporting the wrong array.

test "a polygon read back is the polygon a query found" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(near.ref != null);
    const ref = near.ref.?;

    const info = try world.mesh.polyInfo(ref, &failure);
    try std.testing.expect(info.vert_count >= 3);
    try std.testing.expect(info.vert_count <= c.verts_per_polygon);
    try std.testing.expectEqual(zrecast.PolyType.ground, @as(zrecast.PolyType, @fromBackingInt(@intCast(info.type))));

    // The area and flags reached two ways: through the accessor this tranche
    // adds, and through the one tranche 3a added.
    try std.testing.expectEqual(try world.mesh.polyArea(ref, &failure), @as(i32, info.area));
    try std.testing.expectEqual(try world.mesh.polyFlags(ref, &failure), info.flags);

    // The point the query snapped to has to lie inside the corners the
    // accessor reports, or the vertex indices name the wrong polygon.
    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    var corners: [c.verts_per_polygon][3]f32 = undefined;
    var lo = [2]f32{ std.math.floatMax(f32), std.math.floatMax(f32) };
    var hi = [2]f32{ -std.math.floatMax(f32), -std.math.floatMax(f32) };
    for (0..info.vert_count) |k| {
        try world.mesh.tileVerts(tile, info.verts[k], corners[k .. k + 1], &failure);
        for ([_]usize{ 0, 2 }, 0..) |axis, a| {
            lo[a] = @min(lo[a], corners[k][axis]);
            hi[a] = @max(hi[a], corners[k][axis]);
        }
    }
    const eps: f32 = 1e-3;
    try std.testing.expect(near.point[0] >= lo[0] - eps and near.point[0] <= hi[0] + eps);
    try std.testing.expect(near.point[2] >= lo[1] - eps and near.point[2] <= hi[1] + eps);

    // Every corner index is inside the tile's vertex array, and every internal
    // neighbour inside its polygon array.
    const tile_info = try world.mesh.tileInfo(tile, &failure);
    for (0..info.vert_count) |k| {
        try std.testing.expect(info.verts[k] < tile_info.vert_count);
        const nei = info.neis[k];
        if (nei == 0) continue;
        if (nei & zrecast.ext_link != 0) continue;
        try std.testing.expect(nei <= tile_info.poly_count);
    }
}

test "the links read back are the links a path walked" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const start = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const end = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try std.testing.expect(start.ref != null and end.ref != null);

    var corridor: [128]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        start.ref.?,
        end.ref.?,
        start.point,
        end.point,
        world.filter,
        &corridor,
        &failure,
    );
    try std.testing.expect(!path.partial);
    try std.testing.expect(path.len >= 2);

    // Consecutive polygons of a corridor are, by construction, linked. Walking
    // the chain the accessors report has to find each step, or the link array
    // being read is not the one the pathfinder used.
    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    const link_capacity: u32 = @intCast((try world.mesh.tileInfo(tile, &failure)).max_link_count);
    for (corridor[0 .. path.len - 1], corridor[1..path.len]) |from, to| {
        const info = try world.mesh.polyInfo(from, &failure);
        var at = info.first_link;
        var found = false;
        var steps: u32 = 0;
        while (at != zrecast.null_link) : (steps += 1) {
            // A chain longer than the tile's whole link array is a cycle.
            try std.testing.expect(steps <= link_capacity);
            const link = try world.mesh.tileLink(tile, at, &failure);
            if (link.ref.get() == to) found = true;
            at = link.next;
        }
        try std.testing.expect(found);
    }
}

test "a tile read back is the tile the bake placed" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();

    var total_polys: i32 = 0;
    var index: u32 = 0;
    while (index < world.mesh.tileCount()) : (index += 1) {
        const ref = (try world.mesh.tileRefAtIndex(index, &failure)).?;
        const info = try world.mesh.tileInfo(ref, &failure);

        // The bounds two ways.
        const bounds = try world.mesh.tileBounds(ref, &failure);
        try std.testing.expectEqual(bounds[0], info.bmin);
        try std.testing.expectEqual(bounds[1], info.bmax);

        // The grid position the tile was cooked at is the one calcTileLoc gives
        // for its own centre.
        const centre = [3]f32{
            (info.bmin[0] + info.bmax[0]) * 0.5,
            0,
            (info.bmin[2] + info.bmax[2]) * 0.5,
        };
        const at = try world.mesh.calcTileLoc(centre, &failure);
        try std.testing.expectEqual(info.tile_x, at.x);
        try std.testing.expectEqual(info.tile_z, at.z);

        // Ground polygons and off-mesh polygons together are the whole tile,
        // and a bake with no connections has only the first kind.
        try std.testing.expectEqual(@as(i32, 0), info.off_mesh_con_count);
        try std.testing.expectEqual(info.poly_count, info.ground_poly_count);
        try std.testing.expectEqual(info.ground_poly_count, info.detail_mesh_count);
        try std.testing.expect(info.vert_count >= 3);
        try std.testing.expectEqual(zrecast.tile_free_data, info.flags);
        total_polys += info.poly_count;
    }

    // Summed across the tiles, the accessor agrees with the count the navmesh
    // reports for itself.
    try std.testing.expectEqual(world.mesh.polyCount(), @as(u32, @intCast(total_polys)));

    // Grid parameters, against the grid the tiles were baked from.
    const params = try world.mesh.params(&failure);
    try std.testing.expectEqual(world.grid.origin[0], params.origin[0]);
    try std.testing.expectEqual(world.grid.origin[2], params.origin[2]);
    try std.testing.expectEqual(world.grid.tile_world_size, params.tile_width);
    try std.testing.expectEqual(world.grid.tile_world_size, params.tile_height);
}

test "the detail mesh read back covers every polygon exactly once" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();

    const tile = (try mesh.tileRefAtIndex(0, &failure)).?;
    const info = try mesh.tileInfo(tile, &failure);

    // The sub-meshes tile against the detail triangle array with no gaps and no
    // overlaps, which is what makes a height query well defined. Checked
    // against the count the bake reported for the polygon mesh, not against the
    // tile's own header.
    var covered: u32 = 0;
    var index: i32 = 0;
    while (index < info.ground_poly_count) : (index += 1) {
        const p = try mesh.polyInfo(try mesh.tilePolyRef(tile, @intCast(index), &failure), &failure);
        try std.testing.expect(p.detail_tri_count >= 1);
        try std.testing.expectEqual(covered, p.detail_tri_base);
        covered += p.detail_tri_count;
    }
    try std.testing.expectEqual(@as(u32, @intCast(info.detail_tri_count)), covered);
    try std.testing.expectEqual(
        @as(u32, @intCast((try poly.info(&failure)).detail_tri_count)),
        covered,
    );
}

test "a range outside an array is an error rather than a short read" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    const info = try world.mesh.tileInfo(tile, &failure);

    var one: [1][3]f32 = undefined;
    // The last entry is readable; one past it is not.
    try world.mesh.tileVerts(tile, @intCast(info.vert_count - 1), &one, &failure);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileVerts(tile, @intCast(info.vert_count), &one, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileVerts(tile, std.math.maxInt(u32), &one, &failure),
    );

    var many: [4][3]f32 = undefined;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileVerts(tile, @intCast(info.vert_count - 2), &many, &failure),
    );

    // An empty range is a success that reads nothing.
    var none: [0][3]f32 = undefined;
    try world.mesh.tileVerts(tile, @intCast(info.vert_count), &none, &failure);

    var tri: [1][4]u8 = undefined;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileDetailTris(tile, @intCast(info.detail_tri_count), &tri, &failure),
    );

    // Indices into the link and BV arrays are bounded the same way.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileLink(tile, @intCast(info.max_link_count), &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileBvNode(tile, @intCast(info.bv_node_count), &failure),
    );
    // A range whose end does not fit in the int the C side counts with. Added
    // to the count as an int this wraps negative and passes a bound it should
    // fail, so the arithmetic has to be done wider than the fields.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tileVerts(tile, std.math.maxInt(i32), &one, &failure),
    );

    // Every polygon of the tile is nameable, and one past the last is not.
    var index: u32 = 0;
    while (index < @as(u32, @intCast(info.poly_count))) : (index += 1) {
        const ref = try world.mesh.tilePolyRef(tile, index, &failure);
        try expectAdmitted(ref);
        // The reference really names that polygon, and not merely some
        // polygon: its area is what the accessor keyed by the same index says.
        _ = try world.mesh.polyInfo(ref, &failure);
    }
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.tilePolyRef(tile, @intCast(info.poly_count), &failure),
    );

    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.tileInfo(forge(zrecast.TileRef, 0), &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, world.mesh.polyInfo(forge(zrecast.PolyRef, 0), &failure));
}

test "a tile built without a bounding-volume tree answers the same questions" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();

    const with = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer with.deinit();
    const without = try zrecast.NavMesh.initFromPolyMesh(poly, .{ .skip_bv_tree = true }, &failure);
    defer without.deinit();

    const with_info = try with.tileInfo((try with.tileRefAtIndex(0, &failure)).?, &failure);
    const without_info = try without.tileInfo((try without.tileRefAtIndex(0, &failure)).?, &failure);
    try std.testing.expect(with_info.bv_node_count > 0);
    try std.testing.expectEqual(@as(i32, 0), without_info.bv_node_count);

    // Smaller on disk, because the tree is the only thing that changed.
    const with_bytes = try with.serialize(&failure);
    defer with_bytes.deinit();
    const without_bytes = try without.serialize(&failure);
    defer without_bytes.deinit();
    try std.testing.expect(without_bytes.bytes.len < with_bytes.bytes.len);

    // And the same answers: without the tree Detour scans every polygon
    // instead, which is slower and not different.
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const a = try zrecast.NavMeshQuery.init(with, 2048, &failure);
    defer a.deinit();
    const b = try zrecast.NavMeshQuery.init(without, 2048, &failure);
    defer b.deinit();
    for ([_][3]f32{ fixture.start, fixture.goal, .{ 0, 0, -8 } }) |at| {
        const found_a = try a.findNearestPoly(at, search_extents, filter, &failure);
        const found_b = try b.findNearestPoly(at, search_extents, filter, &failure);
        try std.testing.expect(found_a.ref != null and found_b.ref != null);
        try std.testing.expectEqual(found_a.point, found_b.point);
    }
}

test "a position no tile coordinate could name is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();

    // Inside the grid, and outside it, are both answers rather than errors:
    // the coordinate a position would have is well defined either way.
    _ = try world.mesh.calcTileLoc(fixture.start, &failure);
    _ = try world.mesh.calcTileLoc(.{ 1000, 0, 1000 }, &failure);

    // A position far enough out that the tile index does not fit in an int.
    // Upstream divides and casts without checking, and a float-to-int
    // conversion whose value does not fit is undefined behaviour, so this has
    // to be refused before Detour sees it rather than after.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.calcTileLoc(.{ 1e30, 0, 0 }, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.calcTileLoc(.{ 0, 0, -1e30 }, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.calcTileLoc(.{ std.math.nan(f32), 0, 0 }, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        world.mesh.calcTileLoc(.{ std.math.inf(f32), 0, 0 }, &failure),
    );
}

test "a tile side has an opposite, and it is an involution" {
    var failure: zrecast.Failure = .{};
    var side: i32 = 0;
    while (side < 8) : (side += 1) {
        const opposite = try zrecast.oppositeTileSide(side, &failure);
        try std.testing.expect(opposite >= 0 and opposite < 8);
        try std.testing.expect(opposite != side);
        try std.testing.expectEqual(side, try zrecast.oppositeTileSide(opposite, &failure));
    }
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, zrecast.oppositeTileSide(-1, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, zrecast.oppositeTileSide(8, &failure));
}

//=============================================================================
// Value math
//=============================================================================

// src/vec.zig re-implements arithmetic that already exists in C, which is only
// worth doing if the two answer identically. `tests/reference.cpp` gives each
// upstream inline function a linkable name; every assertion below compares
// against one of those rather than against a number written here, so the C is
// the oracle and not a second opinion.

extern fn zrcRefDtVcross(d: *[3]f32, a: *const [3]f32, b: *const [3]f32) void;
extern fn zrcRefDtVdot(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefDtVmad(d: *[3]f32, a: *const [3]f32, b: *const [3]f32, s: f32) void;
extern fn zrcRefDtVlerp(d: *[3]f32, a: *const [3]f32, b: *const [3]f32, t: f32) void;
extern fn zrcRefDtVadd(d: *[3]f32, a: *const [3]f32, b: *const [3]f32) void;
extern fn zrcRefDtVsub(d: *[3]f32, a: *const [3]f32, b: *const [3]f32) void;
extern fn zrcRefDtVscale(d: *[3]f32, v: *const [3]f32, t: f32) void;
extern fn zrcRefDtVmin(mn: *[3]f32, v: *const [3]f32) void;
extern fn zrcRefDtVmax(mx: *[3]f32, v: *const [3]f32) void;
extern fn zrcRefDtVset(d: *[3]f32, x: f32, y: f32, z: f32) void;
extern fn zrcRefDtVcopy(d: *[3]f32, a: *const [3]f32) void;
extern fn zrcRefDtVlen(v: *const [3]f32) f32;
extern fn zrcRefDtVlenSqr(v: *const [3]f32) f32;
extern fn zrcRefDtVdist(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefDtVdistSqr(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefDtVdist2D(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefDtVdist2DSqr(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefDtVnormalize(v: *[3]f32) void;
extern fn zrcRefDtVequal(a: *const [3]f32, b: *const [3]f32) c_int;
extern fn zrcRefDtVisfinite(v: *const [3]f32) c_int;
extern fn zrcRefDtVisfinite2D(v: *const [3]f32) c_int;
extern fn zrcRefDtVdot2D(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefDtVperp2D(a: *const [3]f32, b: *const [3]f32) f32;

extern fn zrcRefRcVcross(d: *[3]f32, a: *const [3]f32, b: *const [3]f32) void;
extern fn zrcRefRcVdot(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefRcVmad(d: *[3]f32, a: *const [3]f32, b: *const [3]f32, s: f32) void;
extern fn zrcRefRcVadd(d: *[3]f32, a: *const [3]f32, b: *const [3]f32) void;
extern fn zrcRefRcVsub(d: *[3]f32, a: *const [3]f32, b: *const [3]f32) void;
extern fn zrcRefRcVmin(mn: *[3]f32, v: *const [3]f32) void;
extern fn zrcRefRcVmax(mx: *[3]f32, v: *const [3]f32) void;
extern fn zrcRefRcVcopy(d: *[3]f32, v: *const [3]f32) void;
extern fn zrcRefRcVdist(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefRcVdistSqr(a: *const [3]f32, b: *const [3]f32) f32;
extern fn zrcRefRcVnormalize(v: *[3]f32) void;

extern fn zrcRefDtNextPow2(v: u32) u32;
extern fn zrcRefDtIlog2(v: u32) u32;
extern fn zrcRefDtAlign4(x: i32) i32;
extern fn zrcRefDtMinF(a: f32, b: f32) f32;
extern fn zrcRefDtMaxF(a: f32, b: f32) f32;
extern fn zrcRefDtAbsF(a: f32) f32;
extern fn zrcRefDtSqrF(a: f32) f32;
extern fn zrcRefDtClampF(v: f32, mn: f32, mx: f32) f32;
extern fn zrcRefRcMinF(a: f32, b: f32) f32;
extern fn zrcRefRcMaxF(a: f32, b: f32) f32;
extern fn zrcRefRcAbsF(a: f32) f32;
extern fn zrcRefRcSqrF(a: f32) f32;
extern fn zrcRefRcClampF(v: f32, mn: f32, mx: f32) f32;
extern fn zrcRefRcSqrt(x: f32) f32;
extern fn zrcRefDtMathSqrtf(x: f32) f32;
extern fn zrcRefDtMathFabsf(x: f32) f32;
extern fn zrcRefDtMathFloorf(x: f32) f32;
extern fn zrcRefDtMathCeilf(x: f32) f32;
extern fn zrcRefDtMathIsfinite(x: f32) c_int;

extern fn zrcRefTileArrayOffsets(data: *const anyopaque, out_offsets: *[8]i64) void;

const vec = zrecast.vec;

/// Bit-for-bit, not approximately. A tolerance here would hide exactly the
/// difference this whole file exists to rule out: a fused multiply-add rounds
/// once where the separate operations round twice, and the gap is one ulp.
fn expectSameBits(want: f32, got: f32) !void {
    const w: u32 = @bitCast(want);
    const g: u32 = @bitCast(got);
    if (w == g) return;
    std.debug.print(
        "C gave {x:0>8} ({d}), Zig gave {x:0>8} ({d})\n",
        .{ w, want, g, got },
    );
    return error.NotBitIdentical;
}

fn expectSameVec(want: [3]f32, got: [3]f32) !void {
    for (want, got) |w, g| try expectSameBits(w, g);
}

/// Finite inputs only, and deliberately so: the strict claim is that every
/// finite argument produces identical bits. Non-finite arguments are a
/// separate test below, because a NaN produced by two different square-root
/// instructions may carry a different payload while being equally a NaN, and
/// asserting on that would be asserting about the hardware.
const parity_table = [_][3]f32{
    .{ 0, 0, 0 },
    .{ -0.0, -0.0, -0.0 },
    .{ 1, 2, 3 },
    .{ -1, -2, -3 },
    .{ 0.1, 0.2, 0.3 },
    .{ 3, -0.0, 0 },
    // Denormals: the smallest positive float, and one just above it.
    .{ std.math.floatTrueMin(f32), -std.math.floatTrueMin(f32), 2 * std.math.floatTrueMin(f32) },
    // The bottom and top of the normal range in one vector.
    .{ std.math.floatMin(f32), 1, std.math.floatMax(f32) },
    .{ 1e18, -1e-18, 1e-30 },
    // The threshold dtVequal is written around, and its square.
    .{ 1.0 / 16384.0, -1.0 / 16384.0, 1.0 / 268435456.0 },
    .{ 16384, -16384, 0.5 },
    .{ 1e-4, 1e4, -7.25 },
};

const parity_scalars = [_]f32{ 0, -0.0, 1, -1, 0.5, -0.25, 3, 1e-30, 1e18 };

test "the Zig vector math is bit-identical to the C, for every finite input" {
    var out: [3]f32 = undefined;

    for (parity_table) |a| {
        for (parity_table) |b| {
            zrcRefDtVadd(&out, &a, &b);
            try expectSameVec(out, vec.add(a, b));
            zrcRefDtVsub(&out, &a, &b);
            try expectSameVec(out, vec.sub(a, b));
            zrcRefDtVcross(&out, &a, &b);
            try expectSameVec(out, vec.cross(a, b));

            try expectSameBits(zrcRefDtVdot(&a, &b), vec.dot(a, b));
            try expectSameBits(zrcRefDtVdot2D(&a, &b), vec.dot2D(a, b));
            try expectSameBits(zrcRefDtVperp2D(&a, &b), vec.perp2D(a, b));
            try expectSameBits(zrcRefDtVdist(&a, &b), vec.dist(a, b));
            try expectSameBits(zrcRefDtVdistSqr(&a, &b), vec.distSqr(a, b));
            try expectSameBits(zrcRefDtVdist2D(&a, &b), vec.dist2D(a, b));
            try expectSameBits(zrcRefDtVdist2DSqr(&a, &b), vec.dist2DSqr(a, b));

            // dtVmin and dtVmax mutate their first argument, and the operand
            // order decides the answer at a tie, so the copy has to be `a`.
            out = a;
            zrcRefDtVmin(&out, &b);
            try expectSameVec(out, vec.min(a, b));
            out = a;
            zrcRefDtVmax(&out, &b);
            try expectSameVec(out, vec.max(a, b));

            try std.testing.expectEqual(
                zrcRefDtVequal(&a, &b) != 0,
                vec.equal(a, b),
            );

            for (parity_scalars) |s| {
                zrcRefDtVmad(&out, &a, &b, s);
                try expectSameVec(out, vec.mad(a, b, s));
                zrcRefDtVlerp(&out, &a, &b, s);
                try expectSameVec(out, vec.lerp(a, b, s));
            }
        }

        try expectSameBits(zrcRefDtVlen(&a), vec.len(a));
        try expectSameBits(zrcRefDtVlenSqr(&a), vec.lenSqr(a));
        try std.testing.expectEqual(zrcRefDtVisfinite(&a) != 0, vec.isFinite(a));
        try std.testing.expectEqual(zrcRefDtVisfinite2D(&a) != 0, vec.isFinite2D(a));

        for (parity_scalars) |s| {
            zrcRefDtVscale(&out, &a, s);
            try expectSameVec(out, vec.scale(a, s));
        }

        // A zero vector normalises to NaN in both, which the payload-blind
        // comparison below covers; every other row is finite and compared bit
        // for bit.
        out = a;
        zrcRefDtVnormalize(&out);
        const zig_normalized = vec.normalize(a);
        for (out, zig_normalized) |w, g| {
            if (std.math.isNan(w)) {
                try std.testing.expect(std.math.isNan(g));
            } else {
                try expectSameBits(w, g);
            }
        }
    }
}

test "a set and a copy are the value semantics of a Vec3" {
    var out: [3]f32 = undefined;
    for (parity_table) |a| {
        zrcRefDtVset(&out, a[0], a[1], a[2]);
        try expectSameVec(out, vec.Vec3{ a[0], a[1], a[2] });
        var copied: [3]f32 = undefined;
        zrcRefDtVcopy(&copied, &a);
        const assigned: vec.Vec3 = a;
        try expectSameVec(copied, assigned);
    }
}

test "the rc and dt spellings of the same vector function are the same function" {
    // Both families are bound to one Zig implementation each, which is only
    // honest if upstream's two spellings agree. They are separate inline
    // definitions in separate headers, so nothing but this checks it.
    var dt_out: [3]f32 = undefined;
    var rc_out: [3]f32 = undefined;

    for (parity_table) |a| {
        for (parity_table) |b| {
            zrcRefDtVadd(&dt_out, &a, &b);
            zrcRefRcVadd(&rc_out, &a, &b);
            try expectSameVec(dt_out, rc_out);
            zrcRefDtVsub(&dt_out, &a, &b);
            zrcRefRcVsub(&rc_out, &a, &b);
            try expectSameVec(dt_out, rc_out);
            zrcRefDtVcross(&dt_out, &a, &b);
            zrcRefRcVcross(&rc_out, &a, &b);
            try expectSameVec(dt_out, rc_out);

            try expectSameBits(zrcRefDtVdot(&a, &b), zrcRefRcVdot(&a, &b));
            try expectSameBits(zrcRefDtVdist(&a, &b), zrcRefRcVdist(&a, &b));
            try expectSameBits(zrcRefDtVdistSqr(&a, &b), zrcRefRcVdistSqr(&a, &b));

            dt_out = a;
            zrcRefDtVmin(&dt_out, &b);
            rc_out = a;
            zrcRefRcVmin(&rc_out, &b);
            try expectSameVec(dt_out, rc_out);
            dt_out = a;
            zrcRefDtVmax(&dt_out, &b);
            rc_out = a;
            zrcRefRcVmax(&rc_out, &b);
            try expectSameVec(dt_out, rc_out);

            for (parity_scalars) |s| {
                zrcRefDtVmad(&dt_out, &a, &b, s);
                zrcRefRcVmad(&rc_out, &a, &b, s);
                try expectSameVec(dt_out, rc_out);
            }
        }

        zrcRefDtVcopy(&dt_out, &a);
        zrcRefRcVcopy(&rc_out, &a);
        try expectSameVec(dt_out, rc_out);

        dt_out = a;
        zrcRefDtVnormalize(&dt_out);
        rc_out = a;
        zrcRefRcVnormalize(&rc_out);
        for (dt_out, rc_out) |d, r| {
            if (std.math.isNan(d)) {
                try std.testing.expect(std.math.isNan(r));
            } else {
                try expectSameBits(d, r);
            }
        }
    }
}

test "a non-finite argument is answered the same way, NaN for NaN" {
    const nan = std.math.nan(f32);
    const inf = std.math.inf(f32);
    const rows = [_][3]f32{
        .{ nan, 0, 0 },
        .{ 0, inf, 0 },
        .{ -inf, 1, 2 },
        .{ nan, inf, -inf },
    };
    for (rows) |v| {
        try std.testing.expectEqual(zrcRefDtVisfinite(&v) != 0, vec.isFinite(v));
        try std.testing.expectEqual(zrcRefDtVisfinite2D(&v) != 0, vec.isFinite2D(v));
        // A length over a non-finite component is non-finite in both, and
        // whether it lands on NaN or on infinity has to agree.
        const c_len = zrcRefDtVlen(&v);
        const zig_len = vec.len(v);
        try std.testing.expectEqual(std.math.isNan(c_len), std.math.isNan(zig_len));
        if (!std.math.isNan(c_len)) try expectSameBits(c_len, zig_len);
    }
}

test "the scalar helpers answer what upstream answers, not what Zig would" {
    const nan = std.math.nan(f32);

    // Each of these is a value at which the obvious Zig spelling gives a
    // different answer, so each one is the reason its function is written out
    // rather than delegated to a builtin.
    try expectSameBits(zrcRefDtMinF(3, nan), vec.scalar.min(@as(f32, 3), nan));
    try expectSameBits(zrcRefDtMinF(nan, 3), vec.scalar.min(nan, @as(f32, 3)));
    try expectSameBits(zrcRefDtMaxF(3, nan), vec.scalar.max(@as(f32, 3), nan));
    try expectSameBits(zrcRefDtMaxF(nan, 3), vec.scalar.max(nan, @as(f32, 3)));
    // The asymmetry itself: swapping the operands changes the answer, which is
    // a promise @min and @max do not make.
    try std.testing.expect(std.math.isNan(zrcRefDtMinF(3, nan)));
    try std.testing.expect(!std.math.isNan(zrcRefDtMinF(nan, 3)));

    try expectSameBits(zrcRefDtAbsF(-0.0), vec.scalar.abs(@as(f32, -0.0)));
    try std.testing.expectEqual(
        @as(u32, 0x80000000),
        @as(u32, @bitCast(vec.scalar.abs(@as(f32, -0.0)))),
    );

    try expectSameBits(zrcRefDtClampF(nan, 0, 1), vec.scalar.clamp(nan, @as(f32, 0), @as(f32, 1)));
    try std.testing.expect(std.math.isNan(vec.scalar.clamp(nan, @as(f32, 0), @as(f32, 1))));

    for (parity_scalars) |s| {
        try expectSameBits(zrcRefDtSqrF(s), vec.scalar.sqr(s));
        try expectSameBits(zrcRefRcSqrF(s), vec.scalar.sqr(s));
        try expectSameBits(zrcRefRcAbsF(s), vec.scalar.abs(s));
        for (parity_scalars) |t| {
            try expectSameBits(zrcRefDtMinF(s, t), vec.scalar.min(s, t));
            try expectSameBits(zrcRefRcMinF(s, t), vec.scalar.min(s, t));
            try expectSameBits(zrcRefDtMaxF(s, t), vec.scalar.max(s, t));
            try expectSameBits(zrcRefRcMaxF(s, t), vec.scalar.max(s, t));
            try expectSameBits(zrcRefDtClampF(s, t, 1), vec.scalar.clamp(s, t, @as(f32, 1)));
            try expectSameBits(zrcRefRcClampF(s, t, 1), vec.scalar.clamp(s, t, @as(f32, 1)));
        }
    }

    // rcSqrt and dtMathSqrtf are both a plain sqrtf, which IEEE-754 requires
    // to be correctly rounded, so @sqrt is exact parity rather than close.
    for (parity_scalars) |s| {
        if (s < 0) continue;
        try expectSameBits(zrcRefRcSqrt(s), @sqrt(s));
        try expectSameBits(zrcRefDtMathSqrtf(s), @sqrt(s));
        try expectSameBits(zrcRefDtMathFabsf(s), @abs(s));
        try expectSameBits(zrcRefDtMathFloorf(s), @floor(s));
        try expectSameBits(zrcRefDtMathCeilf(s), @ceil(s));
    }
    try std.testing.expect(zrcRefDtMathIsfinite(1) != 0);
    try std.testing.expect(zrcRefDtMathIsfinite(nan) == 0);
}

test "the integer helpers answer at zero, where the obvious spelling does not" {
    // dtNextPow2 reaches 0 for 0 through an unsigned decrement that wraps to
    // 0xFFFFFFFF and an increment that wraps back. std.math.ceilPowerOfTwo
    // answers 1, and a plain `-` panics.
    try std.testing.expectEqual(@as(u32, 0), zrcRefDtNextPow2(0));
    try std.testing.expectEqual(zrcRefDtNextPow2(0), vec.scalar.nextPow2(0));

    // dtIlog2 answers 0 for 0. `31 - @clz(v)` answers -1.
    try std.testing.expectEqual(@as(u32, 0), zrcRefDtIlog2(0));
    try std.testing.expectEqual(zrcRefDtIlog2(0), vec.scalar.ilog2(0));

    var v: u32 = 0;
    while (v < 4096) : (v += 1) {
        try std.testing.expectEqual(zrcRefDtNextPow2(v), vec.scalar.nextPow2(v));
        try std.testing.expectEqual(zrcRefDtIlog2(v), vec.scalar.ilog2(v));
    }
    for ([_]u32{ 0xffff, 0x10000, 0x7fffffff, 0x80000000, 0xffffffff }) |big| {
        try std.testing.expectEqual(zrcRefDtNextPow2(big), vec.scalar.nextPow2(big));
        try std.testing.expectEqual(zrcRefDtIlog2(big), vec.scalar.ilog2(big));
    }

    for ([_]i32{ -8, -1, 0, 1, 2, 3, 4, 5, 1024, std.math.maxInt(i32) - 3 }) |x| {
        try std.testing.expectEqual(zrcRefDtAlign4(x), vec.scalar.align4(x));
    }
    // Past that the C is not an oracle: `x + 3` is signed overflow, which the
    // undefined-behaviour sanitizer traps rather than answering. So the Zig
    // side is checked against the wrap it defines, and the C is not called.
    try std.testing.expectEqual(
        @as(i32, std.math.minInt(i32)),
        vec.scalar.align4(std.math.maxInt(i32)),
    );
}

//=============================================================================
// Geometry primitives
//=============================================================================

// Each one is checked against a fact reached through a different subsystem —
// a polygon a query snapped to, a bounding-volume node read out of a tile, a
// tile's own bounds — rather than against a shape written here. A primitive
// that only agrees with a literal in this file would pass while disagreeing
// with the navmesh it is meant to reason about.

const geom = zrecast.geom;

/// The corners of a live navmesh polygon, in world space, read back through
/// the tile accessors.
fn polygonCorners(
    mesh: zrecast.NavMesh,
    ref: zrecast.PolyRef,
    out: *[c.verts_per_polygon][3]f32,
) ![]const [3]f32 {
    var failure: zrecast.Failure = .{};
    const info = try mesh.polyInfo(ref, &failure);
    const tile = (try mesh.tileRefAtIndex(0, &failure)).?;
    for (0..info.vert_count) |k| {
        try mesh.tileVerts(tile, info.verts[k], out[k .. k + 1], &failure);
    }
    return out[0..info.vert_count];
}

test "the point a query snapped to is inside the polygon it snapped to" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(near.ref != null);

    var storage: [c.verts_per_polygon][3]f32 = undefined;
    const corners = try polygonCorners(world.mesh, near.ref.?, &storage);
    try std.testing.expect(corners.len >= 3);

    // Detour placed the point on this polygon. If dtPointInPolygon disagrees,
    // either the vertex indices name a different polygon or the test is
    // reading the wrong array.
    try std.testing.expect(try geom.pointInPolygon(near.point, corners, &failure));

    // The centroid of the same corners has to be inside it too, which ties
    // dtCalcPolyCenter to the same polygon.
    var indices: [c.verts_per_polygon]u16 = undefined;
    for (0..corners.len) |k| indices[k] = @intCast(k);
    const full_centre = try geom.polyCenter(corners, indices[0..corners.len], &failure);
    try std.testing.expect(try geom.pointInPolygon(full_centre, corners, &failure));

    // A point far outside is outside.
    try std.testing.expect(!try geom.pointInPolygon(fixture.island, corners, &failure));
}

test "a polygon read back has the winding Detour wraps in" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    var storage: [c.verts_per_polygon][3]f32 = undefined;
    const corners = try polygonCorners(world.mesh, near.ref.?, &storage);

    // Fanned from the first corner, every triangle of a convex polygon wound
    // Detour's way has positive signed area, and the total is the polygon's.
    var total: f32 = 0;
    for (1..corners.len - 1) |k| {
        const area = try geom.triArea2D(corners[0], corners[k], corners[k + 1], &failure);
        try std.testing.expect(area >= 0);
        total += area;
    }
    try std.testing.expect(total > 0);

    // Reversing two corners negates the sign, exactly. That property is what
    // makes the function usable as a left-of-line test.
    const forward = try geom.triArea2D(corners[0], corners[1], corners[2], &failure);
    const reversed = try geom.triArea2D(corners[0], corners[2], corners[1], &failure);
    try std.testing.expectEqual(forward, -reversed);
}

test "a random point in a polygon is in the polygon" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    var storage: [c.verts_per_polygon][3]f32 = undefined;
    const corners = try polygonCorners(world.mesh, near.ref.?, &storage);

    // Scratch through the package's own allocator seam, which is the reason
    // that seam is reachable at all: upstream's dtRandomPointInConvexPoly
    // takes a working buffer it does not allocate.
    const scratch_bytes = try zrecast.alloc(corners.len * @sizeOf(f32), .perm, &failure);
    defer zrecast.free(scratch_bytes);
    const scratch: []f32 = @alignCast(std.mem.bytesAsSlice(f32, scratch_bytes));

    // Containment is in the CLOSED polygon, and the boundary is reachable
    // rather than exotic: t = 0 makes upstream's `v = sqrt(t)` zero, which
    // places the point exactly on the polygon's first vertex, and s = 1 sends
    // it onto the last edge because the area weights are floored at 0.001
    // while the running total is not. dtPointInPolygon is a strict crossing
    // test, so both land outside it.
    var edge_dist: [c.verts_per_polygon]f32 = undefined;
    var edge_t: [c.verts_per_polygon]f32 = undefined;
    var s: f32 = 0;
    while (s <= 1.0) : (s += 0.25) {
        var t: f32 = 0;
        while (t <= 1.0) : (t += 0.25) {
            const point = try geom.randomPointInConvexPoly(corners, scratch, s, t, &failure);
            if (try geom.pointInPolygon(point, corners, &failure)) continue;
            _ = try geom.distancePointToPolyEdges(
                point,
                corners,
                edge_dist[0..corners.len],
                edge_t[0..corners.len],
                &failure,
            );
            var nearest: f32 = std.math.floatMax(f32);
            for (edge_dist[0..corners.len]) |d| nearest = @min(nearest, d);
            try std.testing.expect(nearest < 1e-6);
        }
    }

    // Strictly inside, away from those ends.
    const middle = try geom.randomPointInConvexPoly(corners, scratch, 0.5, 0.5, &failure);
    try std.testing.expect(try geom.pointInPolygon(middle, corners, &failure));

    // The same two numbers give the same point: a placement is reproducible
    // from a seed rather than from hidden state.
    const first = try geom.randomPointInConvexPoly(corners, scratch, 0.3, 0.7, &failure);
    const again = try geom.randomPointInConvexPoly(corners, scratch, 0.3, 0.7, &failure);
    try std.testing.expectEqual(first, again);

    // Fewer than three vertices is upstream's read from before the array.
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.randomPointInConvexPoly(corners[0..2], scratch, 0.5, 0.5, &failure),
    );
    // Scratch shorter than the polygon is a write past the end of it.
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.randomPointInConvexPoly(corners, scratch[0 .. corners.len - 1], 0.5, 0.5, &failure),
    );
    // s and t are fractions; upstream takes the square root of t.
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.randomPointInConvexPoly(corners, scratch, 0.5, -0.5, &failure),
    );
}

test "a segment out of a polygon leaves it at the boundary" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    var storage: [c.verts_per_polygon][3]f32 = undefined;
    const corners = try polygonCorners(world.mesh, near.ref.?, &storage);

    var indices: [c.verts_per_polygon]u16 = undefined;
    for (0..corners.len) |k| indices[k] = @intCast(k);
    const inside = try geom.polyCenter(corners, indices[0..corners.len], &failure);
    const outside = zrecast.Vec3{ fixture.island_x, inside[1], fixture.island_z };

    const hit = try geom.intersectSegmentPoly2D(inside, outside, corners, &failure);
    try std.testing.expect(hit.intersects);
    // Starting inside, the segment never enters; it only leaves.
    try std.testing.expectEqual(@as(f32, 0), hit.t_min);
    try std.testing.expect(hit.t_max > 0 and hit.t_max < 1);
    try std.testing.expect(hit.seg_max >= 0);
    try std.testing.expect(hit.seg_max < @as(i32, @intCast(corners.len)));

    // The point where it leaves is on the polygon's boundary, which the edge
    // distances have to agree with.
    const exit = vec.lerp(inside, outside, hit.t_max);
    var edge_dist: [c.verts_per_polygon]f32 = undefined;
    var edge_t: [c.verts_per_polygon]f32 = undefined;
    _ = try geom.distancePointToPolyEdges(
        exit,
        corners,
        edge_dist[0..corners.len],
        edge_t[0..corners.len],
        &failure,
    );
    var nearest: f32 = std.math.floatMax(f32);
    for (edge_dist[0..corners.len]) |d| nearest = @min(nearest, d);
    try std.testing.expect(nearest < 1e-3);

    // A segment wholly inside reports the whole of itself.
    const whole = try geom.intersectSegmentPoly2D(inside, inside, corners, &failure);
    try std.testing.expect(whole.intersects);
    try std.testing.expectEqual(@as(f32, 0), whole.t_min);
    try std.testing.expectEqual(@as(f32, 1), whole.t_max);
}

test "two segments meet at the point both parametrisations name" {
    var failure: zrecast.Failure = .{};
    const a0 = zrecast.Vec3{ -1, 0, 0 };
    const a1 = zrecast.Vec3{ 1, 0, 0 };
    const b0 = zrecast.Vec3{ 0, 5, -1 };
    const b1 = zrecast.Vec3{ 0, -5, 1 };

    const hit = (try geom.intersectSegSeg2D(a0, a1, b0, b1, &failure)).?;
    const from_a = vec.lerp(a0, a1, hit.s);
    const from_b = vec.lerp(b0, b1, hit.t);
    // The crossing is on the xz-plane, so only x and z have to agree; y is
    // whatever each segment carries.
    try std.testing.expectApproxEqAbs(from_a[0], from_b[0], 1e-5);
    try std.testing.expectApproxEqAbs(from_a[2], from_b[2], 1e-5);

    // Parallel lines have no crossing, reported as no answer rather than as a
    // flag beside two meaningless numbers.
    const parallel = try geom.intersectSegSeg2D(
        a0,
        a1,
        .{ -1, 0, 1 },
        .{ 1, 0, 1 },
        &failure,
    );
    try std.testing.expect(parallel == null);
}

test "a shrunk polygon lies inside the one it came from" {
    var failure: zrecast.Failure = .{};
    const square = [_]zrecast.Vec3{
        .{ -4, 0, -4 },
        .{ 4, 0, -4 },
        .{ 4, 0, 4 },
        .{ -4, 0, 4 },
    };

    var out: [16]zrecast.Vec3 = undefined;
    const written = try geom.offsetPoly(&square, -1.0, &out, &failure);
    try std.testing.expect(written >= square.len);

    for (out[0..written]) |v| {
        try std.testing.expect(try geom.pointInPolygon(v, &square, &failure));
    }

    // Grown the other way, every original corner is inside the result.
    const grown = try geom.offsetPoly(&square, 1.0, &out, &failure);
    for (square) |v| {
        try std.testing.expect(try geom.pointInPolygon(v, out[0..grown], &failure));
    }

    // Upstream's own bound refuses to fill the last slot, so a buffer sized
    // exactly to the result is reported as too small rather than filled.
    var exact: [4]zrecast.Vec3 = undefined;
    try expectRefusal(
        error.BufferTooSmall,
        &failure,
        geom.offsetPoly(&square, -1.0, &exact, &failure),
    );
}

test "a bounding-volume node overlaps the leaves beneath it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    const info = try world.mesh.tileInfo(tile, &failure);
    try std.testing.expect(info.bv_node_count > 0);

    const root = try world.mesh.tileBvNode(tile, 0, &failure);

    // A tile reserves two nodes per polygon and the tree fills 2n - 1 of them,
    // so the last is spare. zrecast seals it as an internal node; upstream
    // leaves it zeroed, which reads as a leaf naming polygon 0. See docs/design.md.
    const tree_nodes: u32 = @intCast(info.bv_node_count - 1);
    const sealed = try world.mesh.tileBvNode(tile, tree_nodes, &failure);
    try std.testing.expect(sealed.i < 0);

    // Every node of a bounding-volume hierarchy is inside its root, so the
    // test Detour runs during a query has to say so for all of them.
    var index: u32 = 0;
    while (index < tree_nodes) : (index += 1) {
        const node = try world.mesh.tileBvNode(tile, index, &failure);
        try std.testing.expect(try geom.overlapQuantBounds(
            root.bmin,
            root.bmax,
            node.bmin,
            node.bmax,
            &failure,
        ));
    }

    // Two boxes on opposite sides of the quantised space do not overlap.
    try std.testing.expect(!try geom.overlapQuantBounds(
        .{ 0, 0, 0 },
        .{ 1, 1, 1 },
        .{ 100, 100, 100 },
        .{ 200, 200, 200 },
        &failure,
    ));
}

test "a tile overlaps itself and not a tile across the world" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try TiledWorld.init();
    defer world.deinit();
    try std.testing.expect(world.mesh.tileCount() >= 2);

    const first = try world.mesh.tileBounds((try world.mesh.tileRefAtIndex(0, &failure)).?, &failure);
    try std.testing.expect(try geom.overlapBounds(first[0], first[1], first[0], first[1], &failure));

    // The fixture's island sits at (40, 40) with the ground plane around the
    // origin, so some pair of resident tiles is far enough apart to be
    // disjoint. Finding one proves the test is not vacuous.
    var disjoint = false;
    var i: u32 = 0;
    while (i < world.mesh.tileCount()) : (i += 1) {
        const a = try world.mesh.tileBounds((try world.mesh.tileRefAtIndex(i, &failure)).?, &failure);
        var j: u32 = 0;
        while (j < world.mesh.tileCount()) : (j += 1) {
            const b = try world.mesh.tileBounds((try world.mesh.tileRefAtIndex(j, &failure)).?, &failure);
            if (!try geom.overlapBounds(a[0], a[1], b[0], b[1], &failure)) disjoint = true;
        }
    }
    try std.testing.expect(disjoint);
}

test "the closest point on a triangle is the point itself when it is on it" {
    var failure: zrecast.Failure = .{};
    const a = zrecast.Vec3{ 0, 0, 0 };
    const b = zrecast.Vec3{ 4, 0, 0 };
    const t = zrecast.Vec3{ 0, 0, 4 };

    const inside = zrecast.Vec3{ 1, 0, 1 };
    const on = try geom.closestPointOnTriangle(inside, a, b, t, &failure);
    for (inside, on) |want, got| try std.testing.expectApproxEqAbs(want, got, 1e-5);

    // Outside past a corner, the closest point is that corner exactly.
    const past_a = zrecast.Vec3{ -5, 0, -5 };
    try std.testing.expectEqual(a, try geom.closestPointOnTriangle(past_a, a, b, t, &failure));

    // Outside across an edge, the closest point is on that edge, so its
    // distance to the segment is zero.
    const past_edge = zrecast.Vec3{ 2, 0, -5 };
    const on_edge = try geom.closestPointOnTriangle(past_edge, a, b, t, &failure);
    const to_ab = try geom.distancePointToSegment2D(on_edge, a, b, &failure);
    try std.testing.expect(to_ab.dist_sqr < 1e-6);
    try std.testing.expect(to_ab.t > 0 and to_ab.t < 1);
}

test "an array length the C cannot check is checked here" {
    var failure: zrecast.Failure = .{};
    const square = [_]zrecast.Vec3{
        .{ -1, 0, -1 },
        .{ 1, 0, -1 },
        .{ 1, 0, 1 },
        .{ -1, 0, 1 },
    };
    var dist: [4]f32 = undefined;
    var t: [4]f32 = undefined;

    // Both output arrays take one entry per edge. The C entry point is handed
    // bare pointers and cannot tell that either is short.
    _ = try geom.distancePointToPolyEdges(.{ 0, 0, 0 }, &square, &dist, &t, &failure);
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.distancePointToPolyEdges(.{ 0, 0, 0 }, &square, dist[0..3], &t, &failure),
    );
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.distancePointToPolyEdges(.{ 0, 0, 0 }, &square, &dist, t[0..3], &failure),
    );

    // An index past the end of the vertex array: upstream's dtCalcPolyCenter
    // takes no vertex count at all and would read through it.
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.polyCenter(&square, &[_]u16{ 0, 1, 4 }, &failure),
    );
    try expectRefusal(error.InvalidArgument, &failure, geom.polyCenter(&square, &[_]u16{}, &failure));

    // Two vertices is not a polygon, and for the overlap test it is upstream's
    // read of the first vertex of an empty one.
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.pointInPolygon(.{ 0, 0, 0 }, square[0..2], &failure),
    );
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        geom.overlapPolyPoly2D(&square, square[0..1], &failure),
    );
}

test "two polygons overlap when they share ground" {
    var failure: zrecast.Failure = .{};
    const a = [_]zrecast.Vec3{
        .{ 0, 0, 0 },
        .{ 2, 0, 0 },
        .{ 2, 0, 2 },
        .{ 0, 0, 2 },
    };
    const shifted = [_]zrecast.Vec3{
        .{ 1, 0, 1 },
        .{ 3, 0, 1 },
        .{ 3, 0, 3 },
        .{ 1, 0, 3 },
    };
    const far = [_]zrecast.Vec3{
        .{ 10, 0, 10 },
        .{ 12, 0, 10 },
        .{ 12, 0, 12 },
        .{ 10, 0, 12 },
    };
    try std.testing.expect(try geom.overlapPolyPoly2D(&a, &shifted, &failure));
    try std.testing.expect(!try geom.overlapPolyPoly2D(&a, &far, &failure));
}

//=============================================================================
// The layout of a tile image
//=============================================================================

test "the tile layout is the one Detour derives from the same bytes" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();

    const layout = try zrecast.tileLayout(.init(image.bytes), &failure);
    try std.testing.expectEqual(image.bytes.len, layout.total_size);

    // The oracle walks the same buffer with dtGetThenAdvanceBufferPointer, the
    // primitive dtNavMesh::addTile itself lays a tile out with. Reproducing
    // the arithmetic and reproducing the walk have to agree.
    var offsets: [8]i64 = undefined;
    zrcRefTileArrayOffsets(image.bytes.ptr, &offsets);
    const reported = [_]usize{
        layout.verts.offset,
        layout.polys.offset,
        layout.links.offset,
        layout.detail_meshes.offset,
        layout.detail_verts.offset,
        layout.detail_tris.offset,
        layout.bv_tree.offset,
        layout.off_mesh_cons.offset,
    };
    for (offsets, reported) |want, got| {
        try std.testing.expectEqual(@as(usize, @intCast(want)), got);
    }

    // Every range is inside the image and none of them overlaps the next.
    var at: usize = layout.verts.offset;
    for ([_]zrecast.Range{
        layout.verts,        layout.polys,
        layout.links,        layout.detail_meshes,
        layout.detail_verts, layout.detail_tris,
        layout.bv_tree,      layout.off_mesh_cons,
    }) |range| {
        try std.testing.expect(range.offset >= at);
        try std.testing.expect(range.offset + range.len <= image.bytes.len);
        at = range.offset + range.len;
    }
}

test "the vertices at the layout's offset are the vertices the accessor reports" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const image = try mesh.serialize(&failure);
    defer image.deinit();

    const loaded = try zrecast.NavMesh.initFromBytes(.init(image.bytes), &failure);
    defer loaded.deinit();
    const tile = (try loaded.tileRefAtIndex(0, &failure)).?;
    const info = try loaded.tileInfo(tile, &failure);

    const layout = try zrecast.tileLayout(.init(image.bytes), &failure);
    try std.testing.expectEqual(
        @as(usize, @intCast(info.vert_count)) * 3 * @sizeOf(f32),
        layout.verts.len,
    );

    // Read the raw bytes at the offset the layout names, and compare against
    // what the tile accessor hands back from the loaded navmesh. Two routes to
    // the same floats: one through the image, one through dtNavMesh.
    const raw = layout.verts.of(image.bytes);
    const from_image: []align(1) const f32 = std.mem.bytesAsSlice(f32, raw);

    const from_tile = try gpa.alloc([3]f32, @intCast(info.vert_count));
    defer gpa.free(from_tile);
    try loaded.tileVerts(tile, 0, from_tile, &failure);

    for (from_tile, 0..) |want, k| {
        for (want, 0..) |component, axis| {
            try std.testing.expectEqual(component, from_image[k * 3 + axis]);
        }
    }
}

test "a buffer that is not a tile image has no layout" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    var junk = @as([256]u8, @splat(0));
    try expectRefusal(error.BadFormat, &failure, zrecast.tileLayout(.init(&junk), &failure));
    try expectRefusal(error.BadFormat, &failure, zrecast.tileLayout(.init(junk[0..4]), &failure));
}

//=============================================================================
// The seams
//=============================================================================

test "a block from the allocator seam is the host's own block" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    // The test allocator fails the test if this leaks or is freed wrongly,
    // which is what makes the round trip an assertion rather than a smoke
    // test: zrcAlloc has to reach the installed Zig allocator, and zrcFree has
    // to unwind the private header the bridge puts ahead of the payload.
    var size: usize = 1;
    while (size <= 4096) : (size *= 4) {
        const block = try zrecast.alloc(size, .perm, &failure);
        try std.testing.expectEqual(size, block.len);
        try std.testing.expect(@intFromPtr(block.ptr) % c.alloc_alignment == 0);
        @memset(block, 0x5A);
        zrecast.free(block);
    }

    const temp = try zrecast.alloc(64, .temp, &failure);
    zrecast.free(temp);
}

test "the assertion seam reports the build it was compiled into" {
    // The only thing tying the C entry point to how build.zig compiled the
    // library. Upstream's whole hook family is inside `#else NDEBUG`, so a
    // release build cannot call a handler at all, and a host that could not
    // ask would have no way to know.
    try std.testing.expectEqual(
        @import("zrecast_variant").asserts,
        zrecast.assertsEnabled(),
    );

    // Nothing here can make an assertion fire: every entry point checks its
    // arguments before upstream sees them, which is the whole point of the
    // validation layer, and in a release build the assertions are not compiled
    // in at all. What is checkable is that the seam holds a handler and gives
    // it back, and that it reports the build honestly.
    const Sink = struct {
        fn fail(user: ?*anyopaque, failure: zrecast.AssertFailure) void {
            _ = user;
            _ = failure;
        }
    };

    var context: u32 = 7;
    zrecast.setAssertHandler(.{ .fail = Sink.fail, .user = &context });
    const installed = zrecast.assertHandler() orelse
        return error.TestUnexpectedResult;
    try std.testing.expect(installed.fail == &Sink.fail);
    try std.testing.expectEqual(@as(?*anyopaque, &context), installed.user);

    zrecast.setAssertHandler(null);
    try std.testing.expect(zrecast.assertHandler() == null);
}

test "a query box no tile range could hold is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    // Two finite floats whose sum is not. dtVisfinite is upstream's whole
    // check, and it looks at each argument on its own, so this pair reaches
    // dtNavMesh::calcTileLoc as an infinity and converts it to an int — which
    // the undefined-behaviour sanitizer reports as "outside the range of
    // representable values of type 'int'". Reachable from findNearestPoly,
    // which shipped before this check existed.
    const half = std.math.floatMax(f32) * 0.5;
    try expectRefusal(error.InvalidArgument, &failure, world.query.findNearestPoly(
        .{ half, 0, 0 },
        .{ half, 1, 1 },
        world.filter,
        &failure,
    ));

    // Finite the whole way, and still not a query: the box spans more grid
    // cells than Detour's scan could walk in any reasonable time, because that
    // scan visits every cell of the range whether a tile is there or not. Far
    // enough out that a single axis is over the limit.
    try expectRefusal(error.InvalidArgument, &failure, world.query.findNearestPoly(
        .{ 0, 0, 0 },
        .{ 1e9, 1, 1e9 },
        world.filter,
        &failure,
    ));

    // And again with each axis comfortably under the limit and only their
    // product over it, which is the case a per-axis bound alone would miss:
    // the fixture's tile is about 53 m, so this is roughly 3,800 cells on a
    // side and 14 million in total.
    try expectRefusal(error.InvalidArgument, &failure, world.query.findNearestPoly(
        .{ 0, 0, 0 },
        .{ 1e5, 1, 1e5 },
        world.filter,
        &failure,
    ));

    // A negative extent is not a box at all.
    try expectRefusal(error.InvalidArgument, &failure, world.query.findNearestPoly(
        fixture.start,
        .{ -1, 1, 1 },
        world.filter,
        &failure,
    ));

    // And an extent large enough to cover the whole navmesh several times over
    // is still an ordinary query.
    const generous = try world.query.findNearestPoly(fixture.start, .{ 500, 500, 500 }, world.filter, &failure);
    try std.testing.expect(generous.ref != null);
}

//=============================================================================
// Sliced pathfinding
//=============================================================================

/// A start and goal on opposite sides of the fixture's wall, snapped to the
/// navmesh. The corridor between them is several polygons long, which is what
/// makes a sliced search take more than one update.
const Endpoints = struct {
    start: zrecast.NearestPoly,
    goal: zrecast.NearestPoly,

    fn find(world: World) !Endpoints {
        var failure: zrecast.Failure = .{};
        const s = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
        const g = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
        try std.testing.expect(s.ref != null and g.ref != null);
        return .{ .start = s, .goal = g };
    }
};

test "a sliced path is the path found all at once" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const ends = try Endpoints.find(world);

    var whole: [256]zrecast.PolyRef = undefined;
    const one_shot = try world.query.findPath(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        &whole,
        &failure,
    );
    try std.testing.expect(!one_shot.partial);
    try std.testing.expect(one_shot.len > 2);

    try std.testing.expect(!world.query.slicedFindPathActive());
    try world.query.slicedFindPathInit(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        .{},
        &failure,
    );
    try std.testing.expect(world.query.slicedFindPathActive());

    // Two iterations at a time, so the budget is doing something: a search
    // that finished in one round would prove nothing about slicing.
    var rounds: u32 = 0;
    var total_iterations: u32 = 0;
    while (rounds < 1000) : (rounds += 1) {
        const progress = try world.query.slicedFindPathUpdate(2, &failure);
        total_iterations += progress.iterations;
        if (!progress.in_progress) break;
    }
    try std.testing.expect(rounds > 1);
    try std.testing.expect(total_iterations > 0);

    var sliced: [256]zrecast.PolyRef = undefined;
    const finished = try world.query.slicedFindPathFinalize(&sliced, &failure);
    try std.testing.expect(!finished.partial);
    try std.testing.expectEqualSlices(
        zrecast.PolyRef,
        whole[0..one_shot.len],
        sliced[0..finished.len],
    );
    try std.testing.expect(!world.query.slicedFindPathActive());
}

test "a search that would clear the pool under a slice is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const ends = try Endpoints.find(world);

    try world.query.slicedFindPathInit(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        .{},
        &failure,
    );
    // unreachable: cancel refuses only a query without a handle, and `world.query` holds one.
    defer world.query.slicedFindPathCancel();

    // The five that begin by clearing the shared node pool. Detour's own class
    // comment says every const method is safe alongside a slice; these are the
    // five for which that is false.
    var refs: [16]zrecast.PolyRef = undefined;
    var parents: [16]zrecast.Maybe(zrecast.PolyRef) = undefined;
    var costs: [16]f32 = undefined;
    var path: [16]zrecast.PolyRef = undefined;
    try expectRefusal(error.SearchInProgress, &failure, world.query.findPath(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        &path,
        &failure,
    ));
    try expectRefusal(error.SearchInProgress, &failure, world.query.findPolysAroundCircle(
        ends.start.ref.?,
        ends.start.point,
        5,
        world.filter,
        &refs,
        &parents,
        &costs,
        &failure,
    ));
    const shape = [_]zrecast.Vec3{
        .{ -1, 0, -1 }, .{ 1, 0, -1 }, .{ 1, 0, 1 }, .{ -1, 0, 1 },
    };
    try expectRefusal(error.SearchInProgress, &failure, world.query.findPolysAroundShape(
        ends.start.ref.?,
        &shape,
        world.filter,
        &refs,
        &parents,
        &costs,
        &failure,
    ));
    try expectRefusal(error.SearchInProgress, &failure, world.query.findDistanceToWall(
        ends.start.ref.?,
        ends.start.point,
        5,
        world.filter,
        &failure,
    ));
    try expectRefusal(error.SearchInProgress, &failure, world.query.findRandomPointAroundCircle(
        ends.start.ref.?,
        ends.start.point,
        5,
        world.filter,
        fixed_random,
        &failure,
    ));

    // And the ones that touch no shared node keep working, because refusing
    // them would be a restriction the defect does not justify: a game loop
    // calls these between slices.
    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expectEqual(ends.start.ref, near.ref);
    var boxed: [64]zrecast.PolyRef = undefined;
    _ = try world.query.queryPolygons(fixture.start, search_extents, world.filter, &boxed, &failure);
    _ = try world.query.raycast(
        ends.start.ref.?,
        ends.start.point,
        fixture.goal,
        world.filter,
        .{},
        null,
        null,
        &failure,
    );
    var visited: [16]zrecast.PolyRef = undefined;
    _ = try world.query.moveAlongSurface(
        ends.start.ref.?,
        ends.start.point,
        fixture.goal,
        world.filter,
        &visited,
        &failure,
    );
    var local: [16]zrecast.PolyRef = undefined;
    _ = try world.query.findLocalNeighbourhood(
        ends.start.ref.?,
        ends.start.point,
        3,
        world.filter,
        &local,
        &.{},
        &failure,
    );
    _ = try world.query.findRandomPoint(world.filter, fixed_random, &failure);

    // The slice survived all of that.
    try std.testing.expect(world.query.slicedFindPathActive());
    var sliced: [256]zrecast.PolyRef = undefined;
    var rounds: u32 = 0;
    while (rounds < 1000) : (rounds += 1) {
        if (!(try world.query.slicedFindPathUpdate(64, &failure)).in_progress) break;
    }
    const finished = try world.query.slicedFindPathFinalize(&sliced, &failure);
    try std.testing.expect(finished.len > 0);
    try std.testing.expectEqual(ends.start.ref.?, sliced[0]);
    try std.testing.expectEqual(ends.goal.ref.?, sliced[finished.len - 1]);
}

test "a slice finalised twice is refused, and cancelling releases it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const ends = try Endpoints.find(world);

    // Nothing in flight: there is nothing to advance or finalise.
    var path: [64]zrecast.PolyRef = undefined;
    try expectRefusal(error.NoSearch, &failure, world.query.slicedFindPathUpdate(4, &failure));
    try expectRefusal(error.NoSearch, &failure, world.query.slicedFindPathFinalize(&path, &failure));

    try world.query.slicedFindPathInit(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        .{},
        &failure,
    );
    var rounds: u32 = 0;
    while (rounds < 1000) : (rounds += 1) {
        if (!(try world.query.slicedFindPathUpdate(64, &failure)).in_progress) break;
    }
    _ = try world.query.slicedFindPathFinalize(&path, &failure);

    // Upstream would zero its own query state here, misread that as "start and
    // end are the same polygon" — both being 0 — and hand back a one-element
    // path holding the null reference, reported as success.
    try expectRefusal(error.NoSearch, &failure, world.query.slicedFindPathFinalize(&path, &failure));

    // A bad buffer is an error and nothing more: the slice is not thrown away
    // as a side effect of getting the arguments wrong.
    try world.query.slicedFindPathInit(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        .{},
        &failure,
    );
    try expectRefusal(error.InvalidArgument, &failure, world.query.slicedFindPathFinalize(&.{}, &failure));
    try std.testing.expect(world.query.slicedFindPathActive());

    world.query.slicedFindPathCancel();
    try std.testing.expect(!world.query.slicedFindPathActive());
    // Cancelling twice is not an error, and the pool is free again.
    world.query.slicedFindPathCancel();
    _ = try world.query.findPath(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        &path,
        &failure,
    );
}

test "a slice finalised early keeps the corridor it was re-planning" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const ends = try Endpoints.find(world);

    var whole: [256]zrecast.PolyRef = undefined;
    const one_shot = try world.query.findPath(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        &whole,
        &failure,
    );

    // Re-plan from the goal back to the start while walking the corridor the
    // other way, then stop the search early and splice what it has onto what
    // is already known.
    try world.query.slicedFindPathInit(
        ends.goal.ref.?,
        ends.start.ref.?,
        ends.goal.point,
        ends.start.point,
        world.filter,
        .{},
        &failure,
    );
    _ = try world.query.slicedFindPathUpdate(1, &failure);

    var joined: [256]zrecast.PolyRef = undefined;
    const partial = try world.query.slicedFindPathFinalizePartial(
        whole[0..one_shot.len],
        &joined,
        &failure,
    );
    try std.testing.expect(partial.len > 0);
    // Whatever it returns starts at the polygon the search started from.
    try std.testing.expectEqual(ends.goal.ref.?, joined[0]);
    try std.testing.expect(!world.query.slicedFindPathActive());
}

//=============================================================================
// Query breadth
//=============================================================================

/// A random source with no randomness in it: two numbers that step through a
/// fixed cycle. Placement has to be a pure function of what this returns, and
/// a fixed cycle is what makes that testable.
var fixed_random_state: u32 = 0;
fn fixedRandomNext(user: ?*anyopaque) callconv(.c) f32 {
    _ = user;
    fixed_random_state = fixed_random_state *% 1664525 +% 1013904223;
    return @as(f32, @floatFromInt(fixed_random_state >> 8)) / 16777216.0;
}
const fixed_random = zrecast.RandomSource{ .next = fixedRandomNext };

test "a random point is on the navmesh, and the same numbers give the same point" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    fixed_random_state = 12345;
    const first = try world.query.findRandomPoint(world.filter, fixed_random, &failure);
    try expectAdmitted(first.ref);

    // On the navmesh, checked through a different entry point entirely.
    const snapped = try world.query.findNearestPoly(first.point, .{ 1, 1, 1 }, world.filter, &failure);
    try std.testing.expectEqual(first.ref, snapped.ref.?);
    try std.testing.expect(snapped.over_poly);

    // The same sequence of numbers places the same point, so a host can seed
    // a placement and reproduce it.
    fixed_random_state = 12345;
    const again = try world.query.findRandomPoint(world.filter, fixed_random, &failure);
    try std.testing.expectEqual(first.ref, again.ref);
    try std.testing.expectEqual(first.point, again.point);

    // A different sequence eventually places a different point.
    var moved = false;
    var seed: u32 = 1;
    while (seed < 40 and !moved) : (seed += 1) {
        fixed_random_state = seed;
        const other = try world.query.findRandomPoint(world.filter, fixed_random, &failure);
        if (other.ref != first.ref or !std.meta.eql(other.point, first.point)) moved = true;
    }
    try std.testing.expect(moved);

    // Around a circle, the result has to be reachable from the start, not
    // merely near it — and it is the polygon the radius bounds, not the
    // point: upstream places the point anywhere inside a polygon the search
    // reached, and a polygon reached at the edge of the circle extends past
    // it. What is checkable is that the point is on the polygon it names.
    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    fixed_random_state = 7;
    const around = try world.query.findRandomPointAroundCircle(
        near.ref.?,
        near.point,
        3.0,
        world.filter,
        fixed_random,
        &failure,
    );
    try expectAdmitted(around.ref);
    const on_poly = try world.query.closestPointOnPoly(around.ref, around.point, &failure);
    for (around.point, on_poly.point) |want, got| {
        try std.testing.expectApproxEqAbs(want, got, 1e-3);
    }
    // The polygon is genuinely close, even where the point on it is not.
    const poly_centre = try world.query.closestPointOnPoly(around.ref, near.point, &failure);
    try std.testing.expect(zrecast.vec.dist2D(near.point, poly_centre.point) <= 3.0 + 1e-3);
}

test "every polygon a box returns overlaps the box" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const center = zrecast.Vec3{ fixture.start[0], 0.2, fixture.start[2] };
    const extents = zrecast.Vec3{ 3, 2, 3 };
    var refs: [128]zrecast.PolyRef = undefined;
    const found = try world.query.queryPolygons(center, extents, world.filter, &refs, &failure);
    try std.testing.expect(found.len > 0);
    try std.testing.expect(!found.truncated);

    const box_min = zrecast.vec.sub(center, extents);
    const box_max = zrecast.vec.add(center, extents);
    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    for (refs[0..found.len]) |ref| {
        // Reached by a different route: the polygon's own corners, read out of
        // the tile, must have bounds that meet the box Detour was given.
        const info = try world.mesh.polyInfo(ref, &failure);
        var lo = zrecast.Vec3{ std.math.floatMax(f32), std.math.floatMax(f32), std.math.floatMax(f32) };
        var hi = zrecast.Vec3{ -std.math.floatMax(f32), -std.math.floatMax(f32), -std.math.floatMax(f32) };
        var corner: [1][3]f32 = undefined;
        for (0..info.vert_count) |k| {
            try world.mesh.tileVerts(tile, info.verts[k], &corner, &failure);
            lo = zrecast.vec.min(lo, corner[0]);
            hi = zrecast.vec.max(hi, corner[0]);
        }
        try std.testing.expect(try zrecast.geom.overlapBounds(box_min, box_max, lo, hi, &failure));
    }

    // A buffer too small reports the truncation rather than a short answer.
    var one: [1]zrecast.PolyRef = undefined;
    const clipped = try world.query.queryPolygons(center, extents, world.filter, &one, &failure);
    try std.testing.expect(clipped.truncated);
    try std.testing.expectEqual(@as(usize, 1), clipped.len);
}

test "the batched box query finds what the buffered one finds" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const center = zrecast.Vec3{ 0, 0.2, 0 };
    const extents = zrecast.Vec3{ 12, 4, 12 };
    var refs: [256]zrecast.PolyRef = undefined;
    const buffered = try world.query.queryPolygons(center, extents, world.filter, &refs, &failure);
    try std.testing.expect(buffered.len > 0);
    try std.testing.expect(!buffered.truncated);

    const Collector = struct {
        var seen: [256]zrecast.PolyRef = undefined;
        var count: usize = 0;
        var batches: usize = 0;
        fn process(user: ?*anyopaque, batch: [*]const zrecast.PolyRef, n: i32) callconv(.c) void {
            _ = user;
            batches += 1;
            for (batch[0..@intCast(n)]) |r| {
                if (count < seen.len) {
                    seen[count] = r;
                    count += 1;
                }
            }
        }
    };
    Collector.count = 0;
    Collector.batches = 0;
    try world.query.queryPolygonsBatched(center, extents, world.filter, .{
        .process = Collector.process,
    }, &failure);

    try std.testing.expect(Collector.batches > 0);
    try std.testing.expectEqualSlices(
        zrecast.PolyRef,
        refs[0..buffered.len],
        Collector.seen[0..Collector.count],
    );
}

/// Whether a point is in a polygon or on its boundary.
///
/// `dtPointInPolygon` is a strict crossing test, so a point Detour placed
/// exactly on an edge — which is what closest-point and random-placement both
/// produce — reports as outside. The closed question is the one those answers
/// actually satisfy.
fn onClosedPolygon(point: zrecast.Vec3, corners: []const [3]f32) !bool {
    var failure: zrecast.Failure = .{};
    if (try zrecast.geom.pointInPolygon(point, corners, &failure)) return true;
    var edge_dist: [c.verts_per_polygon]f32 = undefined;
    var edge_t: [c.verts_per_polygon]f32 = undefined;
    _ = try zrecast.geom.distancePointToPolyEdges(
        point,
        corners,
        edge_dist[0..corners.len],
        edge_t[0..corners.len],
        &failure,
    );
    var nearest: f32 = std.math.floatMax(f32);
    for (edge_dist[0..corners.len]) |d| nearest = @min(nearest, d);
    return nearest < 1e-6;
}

test "the closest point on a polygon is on that polygon" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const ref = near.ref.?;

    var storage: [c.verts_per_polygon][3]f32 = undefined;
    const corners = try polygonCorners(world.mesh, ref, &storage);

    // A point already on it comes back unchanged and reported as over it.
    const on = try world.query.closestPointOnPoly(ref, near.point, &failure);
    try std.testing.expect(on.over_poly);
    for (near.point, on.point) |want, got| {
        try std.testing.expectApproxEqAbs(want, got, 1e-3);
    }

    // A point far outside is pulled onto the polygon — onto its boundary,
    // which dtPointInPolygon's strict crossing test reports as outside, so
    // what is checkable is that it lies on the closed polygon.
    const far = zrecast.Vec3{ fixture.island_x, 0, fixture.island_z };
    const pulled = try world.query.closestPointOnPoly(ref, far, &failure);
    try std.testing.expect(!pulled.over_poly);
    try std.testing.expect(try onClosedPolygon(pulled.point, corners));

    // The boundary variant lands on an edge, so its distance to the nearest
    // edge is zero.
    const boundary = try world.query.closestPointOnPolyBoundary(ref, far, &failure);
    var edge_dist: [c.verts_per_polygon]f32 = undefined;
    var edge_t: [c.verts_per_polygon]f32 = undefined;
    _ = try zrecast.geom.distancePointToPolyEdges(
        boundary,
        corners,
        edge_dist[0..corners.len],
        edge_t[0..corners.len],
        &failure,
    );
    var nearest: f32 = std.math.floatMax(f32);
    for (edge_dist[0..corners.len]) |d| nearest = @min(nearest, d);
    try std.testing.expect(nearest < 1e-3);

    // The height under a point over the polygon is the height the closest
    // point reports, reached two ways.
    const height = try world.query.polyHeight(ref, near.point, &failure);
    try std.testing.expectApproxEqAbs(on.point[1], height, 1e-3);
    // And a point nowhere near it has no height on it.
    try expectRefusal(error.InvalidArgument, &failure, world.query.polyHeight(ref, far, &failure));
}

test "the polygons around a circle form a tree the corridor walks back up" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const start = near.ref.?;

    var refs: [128]zrecast.PolyRef = undefined;
    var parents: [128]zrecast.Maybe(zrecast.PolyRef) = undefined;
    var costs: [128]f32 = undefined;
    const reached = try world.query.findPolysAroundCircle(
        start,
        near.point,
        6.0,
        world.filter,
        &refs,
        &parents,
        &costs,
        &failure,
    );
    try std.testing.expect(reached.len > 1);
    try std.testing.expect(!reached.truncated);

    // The search starts where it was told to, at no cost, with no parent.
    try std.testing.expectEqual(start, refs[0]);
    try std.testing.expectEqual(@as(?zrecast.PolyRef, null), parents[0].get());
    try std.testing.expectEqual(@as(f32, 0), costs[0]);

    for (refs[0..reached.len], parents[0..reached.len], costs[0..reached.len], 0..) |ref, parent, cost, i| {
        try expectAdmitted(ref);
        try std.testing.expect(cost >= 0);
        if (i == 0) continue;
        // Every other polygon was reached through one already in the list, so
        // the parents really do form a tree rooted at the start.
        var found_parent = false;
        for (refs[0..reached.len]) |candidate| {
            if (parent.get() == candidate) found_parent = true;
        }
        try std.testing.expect(found_parent);
    }

    // The corridor the search leaves behind, back to one of the polygons it
    // reached, is linked end to end — checked against the tile's own link
    // array rather than against the search that produced it.
    const target = refs[reached.len - 1];
    var corridor: [128]zrecast.PolyRef = undefined;
    const path = try world.query.pathFromDijkstraSearch(target, &corridor, &failure);
    try std.testing.expect(path.len >= 1);
    try std.testing.expectEqual(start, corridor[0]);
    try std.testing.expectEqual(target, corridor[path.len - 1]);

    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    const link_capacity: u32 = @intCast((try world.mesh.tileInfo(tile, &failure)).max_link_count);
    for (corridor[0 .. path.len - 1], corridor[1..path.len]) |from, to| {
        const info = try world.mesh.polyInfo(from, &failure);
        var at = info.first_link;
        var linked = false;
        var steps: u32 = 0;
        while (at != zrecast.null_link) : (steps += 1) {
            try std.testing.expect(steps <= link_capacity);
            const link = try world.mesh.tileLink(tile, at, &failure);
            if (link.ref.get() == to) linked = true;
            at = link.next;
        }
        try std.testing.expect(linked);
    }

    // Every polygon the search closed is reported closed, and one it never
    // reached is not.
    try std.testing.expect(try world.query.isInClosedList(start, &failure));

    // The optional arrays are optional, and mismatched ones are refused.
    const counted = try world.query.findPolysAroundCircle(
        start,
        near.point,
        6.0,
        world.filter,
        &refs,
        &.{},
        &.{},
        &failure,
    );
    try std.testing.expectEqual(reached.len, counted.len);
    try expectRefusal(error.InvalidArgument, &failure, world.query.findPolysAroundCircle(
        start,
        near.point,
        6.0,
        world.filter,
        refs[0..8],
        parents[0..4],
        &.{},
        &failure,
    ));
}

test "the distance to a wall is the distance to the segments the wall is made of" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const ref = near.ref.?;

    var verts: [16][2]zrecast.Vec3 = undefined;
    var neighbours: [16]zrecast.Maybe(zrecast.PolyRef) = undefined;
    const walls = try world.query.polyWallSegments(ref, world.filter, &verts, &neighbours, &failure);
    try std.testing.expect(walls.len > 0);
    try std.testing.expect(!walls.truncated);

    // The nearest wall within reach, and the nearest of those segments, are
    // the same distance away — two routes to one fact.
    const hit = try world.query.findDistanceToWall(ref, near.point, 20.0, world.filter, &failure);
    try std.testing.expect(hit != null);

    var nearest_segment: f32 = std.math.floatMax(f32);
    for (verts[0..walls.len], neighbours[0..walls.len]) |segment, neighbour| {
        // A segment with a neighbour is not a wall; only the unlinked ones are.
        if (neighbour != .none) continue;
        const d = try zrecast.geom.distancePointToSegment2D(near.point, segment[0], segment[1], &failure);
        nearest_segment = @min(nearest_segment, @sqrt(d.dist_sqr));
    }
    try std.testing.expect(nearest_segment < std.math.floatMax(f32));
    try std.testing.expectApproxEqAbs(nearest_segment, hit.?.distance, 1e-2);

    // The normal points away from the wall and is a unit vector.
    const n = hit.?.normal;
    try std.testing.expectApproxEqAbs(@as(f32, 1), zrecast.vec.len(n), 1e-3);

    // Nothing within range is an absent answer, not a hit at distance zero —
    // upstream reports success either way and normalises over an untouched
    // position.
    const nothing = try world.query.findDistanceToWall(ref, near.point, 0.001, world.filter, &failure);
    try std.testing.expect(nothing == null);
}

test "an option a query takes changes what it answers" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const ends = try Endpoints.find(world);

    // Costs are accumulated only when asked for; without the option upstream
    // reports 0 rather than "not computed".
    const plain = try world.query.raycast(
        ends.start.ref.?,
        ends.start.point,
        fixture.goal,
        world.filter,
        .{},
        null,
        null,
        &failure,
    );
    try std.testing.expectEqual(@as(f32, 0), plain.hit.path_cost);
    const costed = try world.query.raycast(
        ends.start.ref.?,
        ends.start.point,
        fixture.goal,
        world.filter,
        .{ .use_costs = true },
        null,
        null,
        &failure,
    );
    try std.testing.expect(costed.hit.path_cost > 0);
    // The hit itself is the same either way.
    try std.testing.expectApproxEqAbs(plain.hit.t, costed.hit.t, 1e-6);
    try std.testing.expect(costed.hit.hit_edge_index != null);

    // Every crossing produces at least as many corners as only the turns do.
    var corridor: [256]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        &corridor,
        &failure,
    );
    var turns: [64][3]f32 = undefined;
    var crossings: [64][3]f32 = undefined;
    const by_turn = try world.query.findStraightPath(
        ends.start.point,
        ends.goal.point,
        corridor[0..path.len],
        .{},
        &turns,
        null,
        null,
        &failure,
    );
    const by_crossing = try world.query.findStraightPath(
        ends.start.point,
        ends.goal.point,
        corridor[0..path.len],
        .{ .all_crossings = true },
        &crossings,
        null,
        null,
        &failure,
    );
    try std.testing.expect(by_crossing.len >= by_turn.len);
    try std.testing.expect(by_crossing.len > 2);
}

test "the node pool remembers the corridor the search walked" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();
    const ends = try Endpoints.find(world);

    const before = try world.query.nodePoolInfo(&failure);
    try std.testing.expect(before.max_nodes > 0);

    var corridor: [256]zrecast.PolyRef = undefined;
    const path = try world.query.findPath(
        ends.start.ref.?,
        ends.goal.ref.?,
        ends.start.point,
        ends.goal.point,
        world.filter,
        &corridor,
        &failure,
    );
    try std.testing.expect(path.len > 2);

    const after = try world.query.nodePoolInfo(&failure);
    try std.testing.expect(after.node_count > 0);
    try std.testing.expect(after.node_count <= after.max_nodes);
    try std.testing.expectEqual(before.max_nodes, after.max_nodes);

    // Walking the parent chain from the end node has to reproduce the corridor
    // findPath returned, backwards. That is the search's own bookkeeping
    // checked against the answer it handed out.
    const end_node = (try world.query.findNode(ends.goal.ref.?, 0, &failure)) orelse
        return error.TestUnexpectedResult;
    try std.testing.expect(end_node.flags.closed);
    try std.testing.expectEqual(ends.goal.ref.?, end_node.ref);

    var walked: [256]zrecast.PolyRef = undefined;
    var n: usize = 0;
    var node: ?zrecast.Node = end_node;
    while (node) |current| {
        try std.testing.expect(n < walked.len);
        walked[n] = current.ref;
        n += 1;
        node = if (current.parent_index) |idx| try world.query.nodeAt(idx, &failure) else null;
    }
    try std.testing.expectEqual(path.len, n);
    for (corridor[0..path.len], 0..) |ref, i| {
        try std.testing.expectEqual(ref, walked[n - 1 - i]);
    }

    // A polygon no search reached has no node; index 0 is not a node either.
    try std.testing.expect((try world.query.nodeAt(0, &failure)) == null);
    var states: [4]zrecast.Node = undefined;
    const found = try world.query.findNodes(ends.goal.ref.?, &states, &failure);
    try std.testing.expect(found >= 1);
    try std.testing.expectEqual(ends.goal.ref.?, states[0].ref);
}

test "a polygon reference splits into the fields packed into it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const tile = (try world.mesh.tileRefAtIndex(0, &failure)).?;
    const info = try world.mesh.tileInfo(tile, &failure);

    // Every polygon of the tile, split and rebuilt.
    var index: u32 = 0;
    while (index < @as(u32, @intCast(info.poly_count))) : (index += 1) {
        const ref = try world.mesh.tilePolyRef(tile, index, &failure);
        const parts = try zrecast.decodePolyRef(world.mesh, ref, &failure);
        try std.testing.expectEqual(index, parts.poly);
        const rebuilt = try zrecast.encodePolyRef(world.mesh, parts.salt, parts.tile, parts.poly, &failure);
        try std.testing.expectEqual(@as(?zrecast.PolyRef, ref), rebuilt);
        try std.testing.expect(try world.query.isValidPolyRef(ref, null, &failure));
    }

    // A field wider than this navmesh's own layout is refused, where upstream
    // would shift it away and mint a reference to something else.
    try expectRefusal(
        error.InvalidArgument,
        &failure,
        zrecast.encodePolyRef(world.mesh, 0, 0, 0xffff, &failure),
    );

    // The query and the navmesh answer the same validity question differently:
    // with a filter that admits nothing, a live polygon is not valid.
    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    var blind_desc = zrecast.defaultFilterDesc();
    blind_desc.include_flags = 0;
    const blind = try zrecast.QueryFilter.init(blind_desc, &failure);
    defer blind.deinit();
    try std.testing.expect(try world.query.isValidPolyRef(near.ref.?, null, &failure));
    try std.testing.expect(!try world.query.isValidPolyRef(near.ref.?, blind, &failure));

    // And the navmesh the query hands back is the one it was made from.
    const attached = try world.query.attachedNavMesh(&failure);
    try std.testing.expectEqual(world.mesh.polyCount(), attached.polyCount());
}

//=============================================================================
// Out of memory
//=============================================================================

/// Serialise a navmesh, check the image, and load it back. Every allocation
/// inside is either zrecast's own or one upstream genuinely checks
/// (`dtAllocNavMesh`, and the two arrays in `dtNavMesh::init`, which report
/// `DT_OUT_OF_MEMORY`).
fn runOwnedArc(mesh: zrecast.NavMesh) !void {
    var failure: zrecast.Failure = .{};
    const image = try mesh.serialize(&failure);
    defer image.deinit();
    try zrecast.validate(.init(image.bytes), &failure);

    const loaded = try zrecast.NavMesh.initFromBytes(.init(image.bytes), &failure);
    defer loaded.deinit();

    if (loaded.polyCount() == 0) return error.EmptyReload;
}

/// The arc for `everyFault`: each allocation it makes refused once.
pub const OwnedArc = struct {
    mesh: zrecast.NavMesh,
    /// What the counting allocator draws from: an arena, because exactly one
    /// refusal leaks by design (see the test), and the testing allocator
    /// would report that upstream limitation as this test's leak. The arena
    /// reclaims it at the end; the counts still see every byte.
    child: std.mem.Allocator,
    counting: shakedown.alloc.Counting = undefined,
    /// Faulted runs that left bytes live.
    leaks: u32 = 0,

    pub fn setUp(arc: *OwnedArc, fio: *shakedown.FaultIo) !void {
        arc.counting = .init(arc.child);
        zrecast.setAllocator(try fio.allocator(arc.counting.allocator()));
    }

    pub fn run(arc: *OwnedArc, io: std.Io) !void {
        _ = io;
        try runOwnedArc(arc.mesh);
    }

    pub fn check(arc: *OwnedArc, io: std.Io, result: anyerror!void, injected: ?shakedown.Injected) !void {
        _ = io;
        if (injected == null) {
            try result;
        } else if (result) |_| {
            return error.SwallowedOutOfMemory;
        } else |e| if (e != error.OutOfMemory) return e;
        if (arc.counting.live_bytes != 0) {
            arc.leaks += 1;
            // The first is upstream's and expected; anything beyond it is a
            // regression here, so only then is the detail worth printing.
            if (arc.leaks > 1) std.debug.print("{any} leaked {d} bytes\n", .{ injected, arc.counting.live_bytes });
        }
    }

    pub fn tearDown(arc: *OwnedArc) void {
        _ = arc;
        zrecast.setAllocator(std.testing.allocator);
    }
};

/// Runs `attempt` once for each allocation it makes, with that one and every
/// one after it refused, then once with none refused. A refusal must come back
/// as `error.OutOfMemory` with every byte given back. Returns the number of
/// allocations refused.
fn refuseEach(context: anytype, attempt: fn (@TypeOf(context)) anyerror!void) !usize {
    const gpa = std.testing.allocator;
    defer zrecast.setAllocator(gpa);
    var index: usize = 0;
    while (true) : (index += 1) {
        var failing: std.testing.FailingAllocator = .init(gpa, .{ .fail_index = index });
        zrecast.setAllocator(failing.allocator());
        const result = attempt(context);
        zrecast.setAllocator(gpa);
        errdefer std.debug.print("allocation {d} refused\n", .{index});
        if (failing.has_induced_failure) {
            try std.testing.expectError(error.OutOfMemory, result);
        } else {
            try result;
        }
        try std.testing.expectEqual(failing.allocated_bytes, failing.freed_bytes);
        if (!failing.has_induced_failure) return index;
    }
}

test "a tile cache that runs out of memory reports it and leaks nothing" {
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();

    const refused = try refuseEach({}, struct {
        fn attempt(_: void) anyerror!void {
            var failure: zrecast.Failure = .{};
            var codec = StoreCodec.compressor();
            const cache = try zrecast.TileCache.init(openParams(8, 8, 4), &codec, null, .{}, &failure);
            cache.deinit();
        }
    }.attempt);
    // The handle, upstream's object, the obstacles, the tile table and the tiles.
    try std.testing.expect(refused >= 5);
}

test "a query or a crowd that runs out of memory reports it and leaks nothing" {
    const world = blk: {
        zrecast.setAllocator(std.testing.allocator);
        break :blk try World.init();
    };
    defer zrecast.resetAllocator();
    defer world.deinit();

    // Upstream's query makes three pools of three arrays and an open list, so a
    // sweep that stopped short of them would refuse fewer than ten.
    const query = try refuseEach(world, struct {
        fn attempt(w: World) anyerror!void {
            var failure: zrecast.Failure = .{};
            const query = try zrecast.NavMeshQuery.init(w.mesh, 64, &failure);
            defer query.deinit();
            // A search touches every one of them.
            const from = try query.findNearestPoly(fixture.start, search_extents, w.filter, &failure);
            try std.testing.expect(from.ref != null);
        }
    }.attempt);
    try std.testing.expect(query > 10);

    const queue = try refuseEach(world, struct {
        fn attempt(w: World) anyerror!void {
            var failure: zrecast.Failure = .{};
            const queue = try zrecast.PathQueue.init(w.mesh, 32, 64, &failure);
            queue.deinit();
        }
    }.attempt);
    try std.testing.expect(queue > query);

    // The second init of a crowd frees what the first made, then fails the
    // same ways, and the crowd is still there to be destroyed.
    const crowd = try refuseEach(world, struct {
        fn attempt(w: World) anyerror!void {
            var failure: zrecast.Failure = .{};
            const crowd = try zrecast.Crowd.init(w.mesh, 2, 0.6, &failure);
            defer crowd.deinit();
            _ = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
            try crowd.reinit(w.mesh, 3, 0.6, &failure);
            _ = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
            try crowd.update(1.0 / 60.0, &failure);
        }
    }.attempt);
    try std.testing.expect(crowd > 2 * queue);
}

test "a failure at any allocation zrecast owns is reported and leaks nothing" {
    var failure: zrecast.Failure = .{};
    // An allocation-failure sweep: the arc runs once per allocation, refusing
    // that one, and each run must return the documented error and give back
    // every byte, through zrcNavMeshDeserialize's multi-step rollback. The bake
    // and `NavMesh.initFromPolyMesh` run before the sweep: upstream does not
    // survive an allocation failure inside them.
    // See docs/design.md, Known upstream behaviour: `rcVectorBase::push_back`.
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    // Both are freed through `gpa`, which every run's tearDown restores.
    defer mesh.deinit();

    var arena = std.heap.ArenaAllocator.init(gpa);
    defer arena.deinit();
    var arc: OwnedArc = .{ .mesh = mesh, .child = arena.allocator() };
    var diagnostics: shakedown.EveryFaultReport = .{};
    defer diagnostics.deinit();
    const report = shakedown.everyFault(gpa, std.testing.io, &arc, .{ .diagnostics = &diagnostics }) catch |e| {
        if (diagnostics.failure) |fault| std.debug.print("{t} with {any} injected; the run:\n{s}", .{ fault.err, fault.injected, fault.trace });
        return e;
    };
    try std.testing.expect(report.steps > 0);

    // Exactly one refusal may leak, upstream's, pinned so a regression in
    // zrecast's own rollback shows up as a second: when dtNavMesh::init's second
    // allocation fails, the first cannot be reclaimed.
    // See docs/design.md, Known upstream behaviour: `~dtNavMesh`.
    try std.testing.expectEqual(@as(u32, 1), arc.leaks);
}

test "a query that reaches no polygon reports none" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    // The tile's own minimum corner: a query box there quantises to zero on all
    // three axes, which overlaps the all-zero BV node upstream reserves past the
    // end of the tree and would answer polygon 0, metres outside the extents.
    // See docs/design.md, Known upstream behaviour: `dtCreateNavMeshData`.
    const bounds = try world.mesh.bounds(&failure);
    const corner = bounds[0];
    const at_corner = try world.query.findNearestPoly(corner, .{ 0.05, 0.05, 0.05 }, world.filter, &failure);
    try std.testing.expect(at_corner.ref == null);

    // Well outside the mesh entirely, which never reached a tile at all and so
    // was never affected — kept so the test above cannot pass for that reason.
    const far = try world.query.findNearestPoly(
        .{ -1000, -1000, -1000 },
        .{ 1, 1, 1 },
        world.filter,
        &failure,
    );
    try std.testing.expect(far.ref == null);

    // And the search still finds what it should.
    const on_ground = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(on_ground.ref != null);
}

//=============================================================================
// Crowds
//=============================================================================

fn crowdAgentParams(radius: f32) zrecast.CrowdAgentParams {
    return .{
        .radius = radius,
        .height = 2.0,
        .max_acceleration = 8.0,
        .max_speed = 3.5,
        .collision_query_range = radius * 12.0,
        .path_optimization_range = radius * 30.0,
        .separation_weight = 2.0,
        .update_flags = zrecast.UpdateFlags.anticipate_turns |
            zrecast.UpdateFlags.obstacle_avoidance |
            zrecast.UpdateFlags.separation |
            zrecast.UpdateFlags.optimize_vis |
            zrecast.UpdateFlags.optimize_topo,
        .obstacle_avoidance_type = 0,
        .query_filter_type = 0,
        .user_data = null,
    };
}

test "an agent reference outlives its slot only until the slot is reused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const crowd = try zrecast.Crowd.init(world.mesh, 4, 0.6, &failure);
    defer crowd.deinit();

    const params = crowdAgentParams(0.6);
    try std.testing.expectEqual(@as(u32, 4), try crowd.agentCapacity(&failure));
    try std.testing.expectEqual(@as(u32, 0), try crowd.activeAgentCount(&failure));

    const first = try crowd.addAgent(fixture.start, params, &failure);
    const first_ever = first;
    try expectAdmitted(first);
    try std.testing.expectEqual(@as(u32, 1), try crowd.activeAgentCount(&failure));
    try std.testing.expectEqual(
        zrecast.CrowdAgentState.walking,
        (try crowd.agent(first, &failure)).state,
    );

    // Upstream's removeAgent only clears a flag, and addAgent hands back the
    // lowest free slot, so the same index answers for whoever took it next.
    // A reference carries a serial the crowd never reissues.
    try crowd.removeAgent(first, &failure);
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.agent(first, &failure));
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.removeAgent(first, &failure));

    const second = try crowd.addAgent(fixture.start, params, &failure);
    try std.testing.expect(second != first);
    _ = try crowd.agent(second, &failure);
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.agent(first, &failure));
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.setAgentParams(first, params, &failure));

    // The slot is the same one, which is what makes the serial load-bearing.
    try std.testing.expectEqual(@as(?zrecast.AgentRef, second), try crowd.agentRefAt(0, &failure));
    try std.testing.expectEqual(@as(?zrecast.AgentRef, null), try crowd.agentRefAt(1, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, crowd.agentRefAt(4, &failure));

    // Re-initialising purges upstream, so every reference minted before it
    // must stop resolving even once the slot is filled again.
    try crowd.reinit(world.mesh, 4, 0.6, &failure);
    try std.testing.expectEqual(@as(u32, 0), try crowd.activeAgentCount(&failure));
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.agent(second, &failure));
    const third = try crowd.addAgent(fixture.start, params, &failure);
    try std.testing.expect(third != second);
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.agent(second, &failure));
    // And the very first reference, whose serial the counter would hand out
    // again if a re-initialisation reset it. This is the reference the reset
    // would collide with, not `second`.
    try std.testing.expect(third != first_ever);
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.agent(first_ever, &failure));

    // A full crowd says so rather than answering with a slot it does not have.
    for (0..3) |_| _ = try crowd.addAgent(fixture.start, params, &failure);
    try expectRefusal(
        zrecast.Error.CrowdFull,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );

    // The total comes back even when the buffer cannot hold it.
    var refs: [4]zrecast.AgentRef = undefined;
    try std.testing.expectEqual(@as(usize, 4), try crowd.activeAgents(&refs, &failure));
    try std.testing.expectEqual(@as(usize, 4), try crowd.activeAgents(refs[0..2], &failure));
    try std.testing.expectEqual(@as(usize, 4), try crowd.activeAgents(&.{}, &failure));
}

test "an agent's parameters are checked where upstream indexes unchecked" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const crowd = try zrecast.Crowd.init(world.mesh, 4, 0.6, &failure);
    defer crowd.deinit();

    // The two fields upstream reads as array indices at fifteen call sites
    // between them, bounding neither. Both are unsigned char, so every value
    // from the table's length to 255 is a read past its end, every frame.
    var params = crowdAgentParams(0.6);
    params.query_filter_type = @intCast(zrecast.crowd_max_filters);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );
    params.query_filter_type = 255;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );
    params = crowdAgentParams(0.6);
    params.obstacle_avoidance_type = @intCast(zrecast.crowd_max_avoidance_params);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );

    // A zero maximum speed gives an infinite off-mesh traversal budget, and a
    // zero collision range is a reciprocal upstream takes without a guard.
    params = crowdAgentParams(0.6);
    params.max_speed = 0;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );
    params = crowdAgentParams(0.6);
    params.collision_query_range = 0;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );

    // A radius the crowd was not sized for, and one no cell index could name.
    params = crowdAgentParams(5.0);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );
    params = crowdAgentParams(std.math.nan(f32));
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.addAgent(fixture.start, params, &failure),
    );

    // A frame is a positive number. Upstream multiplies acceleration by it and
    // asserts nothing, so a NaN frame poisons every position from then on.
    _ = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, crowd.update(0, &failure));
    try expectRefusal(zrecast.Error.InvalidArgument, &failure, crowd.update(-0.1, &failure));
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.update(std.math.nan(f32), &failure),
    );
    try crowd.update(1.0 / 60.0, &failure);

    // Every shared table is bounded here, where upstream answers with null.
    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.setFilter(@intCast(zrecast.crowd_max_filters), filter, &failure),
    );
    try crowd.setFilter(3, filter, &failure);
    var avoidance = zrecast.avoidanceParamsDefault();
    try std.testing.expect(avoidance.grid_size >= 2);
    try crowd.setAvoidanceParams(5, avoidance, &failure);
    try std.testing.expectEqual(avoidance, try crowd.avoidanceParams(5, &failure));
    avoidance.horiz_time = 0;
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.setAvoidanceParams(5, avoidance, &failure),
    );
}

/// Fails when the step from `prev` to `now` passed through the fixture's wall.
///
/// The wall lies along z = 0 from the -x edge to `wall_end_x`, and only a
/// crossing past its far end is legitimate. A snapshot cannot tell an agent
/// that rounded the wall from one through it, so the crossing point is
/// interpolated from the step.
fn expectNoTunnel(prev: [3]f32, now: [3]f32) !void {
    if ((prev[2] < 0) == (now[2] < 0)) return;
    const dz = now[2] - prev[2];
    const t = if (dz == 0) 0 else (0 - prev[2]) / dz;
    const x = prev[0] + (now[0] - prev[0]) * t;
    try std.testing.expect(x > fixture.wall_end_x - 0.5);
}

test "two agents on the same spot separate, and neither crosses the wall" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const crowd = try zrecast.Crowd.init(world.mesh, 8, 0.6, &failure);
    defer crowd.deinit();

    const goal = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try std.testing.expect(goal.ref != null);

    const params = crowdAgentParams(0.6);
    const a_ref = try crowd.addAgent(fixture.start, params, &failure);
    const b_ref = try crowd.addAgent(fixture.start, params, &failure);
    try crowd.requestMoveTarget(a_ref, goal.ref.?, goal.point, &failure);
    try crowd.requestMoveTarget(b_ref, goal.ref.?, goal.point, &failure);

    // A target of no polygon is refused; clearing one is a separate call.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        crowd.requestMoveTarget(a_ref, forge(zrecast.PolyRef, 0), goal.point, &failure),
    );

    var a = try crowd.agent(a_ref, &failure);
    var b = try crowd.agent(b_ref, &failure);
    var a_prev = a.position;
    var b_prev = b.position;
    var frame: u32 = 0;
    while (frame < 600) : (frame += 1) {
        try crowd.update(1.0 / 60.0, &failure);
        a = try crowd.agent(a_ref, &failure);
        b = try crowd.agent(b_ref, &failure);
        try expectNoTunnel(a_prev, a.position);
        try expectNoTunnel(b_prev, b.position);
        a_prev = a.position;
        b_prev = b.position;
        for ([_]zrecast.CrowdAgent{ a, b }) |agent| {
            // Nothing leaves the ground plane, and nothing goes non-finite:
            // a poisoned position would be an infinity or a NaN that every
            // later frame carries.
            try std.testing.expect(@abs(agent.position[0]) <= fixture.ground_extent + 1);
            try std.testing.expect(@abs(agent.position[2]) <= fixture.ground_extent + 1);
            try std.testing.expect(std.math.isFinite(agent.position[0]));
            try std.testing.expect(std.math.isFinite(agent.position[1]));
            try std.testing.expect(std.math.isFinite(agent.position[2]));
        }
    }

    // Started on top of each other, they end at least a radius apart.
    const dx = a.position[0] - b.position[0];
    const dz = a.position[2] - b.position[2];
    try std.testing.expect(dx * dx + dz * dz > params.radius * params.radius);

    // At least one rounded the wall, so the crowd actually pathed rather than
    // shuffling in place.
    try std.testing.expect(a.position[2] > 0 or b.position[2] > 0);
    try std.testing.expect(try crowd.velocitySampleCount(&failure) > 0);

    // The corners and the corridor are readable, and the corridor's first
    // polygon is the one the agent is standing in.
    var corners: [zrecast.crowd_max_corners]zrecast.CrowdCorner = undefined;
    try crowd.agentCorners(a_ref, 0, corners[0..@intCast(a.corner_count)], &failure);
    var neighbours: [zrecast.crowd_max_neighbours]zrecast.CrowdNeighbour = undefined;
    try crowd.agentNeighbours(a_ref, 0, neighbours[0..@intCast(a.neighbour_count)], &failure);

    const corridor = try crowd.agentCorridor(a_ref, &failure);
    try std.testing.expect(corridor.path_count > 0);
    try std.testing.expect(corridor.first_poly != .none);
    const under = try world.query.findNearestPoly(a.position, search_extents, world.filter, &failure);
    try std.testing.expectEqual(under.ref, corridor.first_poly.get());

    // The boundary was collected, so its centre is no longer the sentinel an
    // untouched one carries.
    const centre = try crowd.agentBoundaryCenter(a_ref, &failure);
    try std.testing.expect(centre[0] != std.math.floatMax(f32));

    // Clearing the target stops the agent where it is.
    try crowd.resetMoveTarget(a_ref, &failure);
    try std.testing.expectEqual(
        zrecast.CrowdTargetState.none,
        (try crowd.agent(a_ref, &failure)).target_state,
    );
}

test "a debug view that outlived its agent does not stop the crowd" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const crowd = try zrecast.Crowd.init(world.mesh, 4, 0.6, &failure);
    defer crowd.deinit();

    const watched = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    const other = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);

    const samples = try zrecast.AvoidanceDebug.init(256, &failure);
    defer samples.deinit();
    var debug = zrecast.CrowdAgentDebug{ .agent = watched, .samples = samples };

    const goal = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try crowd.requestMoveTarget(other, goal.ref.?, goal.point, &failure);
    try crowd.updateDebug(1.0 / 60.0, &debug, &failure);

    // The watched agent goes; the reference in the debug struct does not.
    try crowd.removeAgent(watched, &failure);

    // Upstream's own idx is an index into a snapshot that shifts as agents
    // come and go, so a host keeping a reference across frames is the
    // ordinary case rather than a misuse. The frame has to run anyway.
    const before = try crowd.agent(other, &failure);
    var frame: u32 = 0;
    while (frame < 120) : (frame += 1) {
        try crowd.updateDebug(1.0 / 60.0, &debug, &failure);
    }
    const after = try crowd.agent(other, &failure);

    // The surviving agent covered ground, which is what says the updates ran
    // rather than returning early on the reference the debug struct still
    // carries.
    const dx = after.position[0] - before.position[0];
    const dz = after.position[2] - before.position[2];
    try std.testing.expect(dx * dx + dz * dz > 0.25);
    try std.testing.expect(try crowd.velocitySampleCount(&failure) > 0);
}

test "a queued path whose polygons go is failed, not unknown" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const world = try World.init();
    defer world.deinit();
    const queue = try zrecast.PathQueue.init(world.mesh, 64, 256, &failure);
    defer queue.deinit();
    const from = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const to = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    const request = (try queue.request(from.ref.?, to.ref.?, from.point, to.point, world.filter, &failure)).?;
    try queue.update(1, &failure);
    try std.testing.expectEqual(zrecast.PathRequestState.running, try queue.requestStatus(request, &failure));

    // A slice driven by hand says the same of itself, and holds on to a
    // search it is asked to end with no corridor to keep.
    const q = world.query;
    try q.slicedFindPathInit(from.ref.?, to.ref.?, from.point, to.point, world.filter, .{}, &failure);
    _ = try q.slicedFindPathUpdate(1, &failure);
    var path: [64]zrecast.PolyRef = undefined;
    try std.testing.expectError(error.InvalidArgument, q.slicedFindPathFinalizePartial(&.{}, &path, &failure));
    try std.testing.expect(q.slicedFindPathActive());

    try world.mesh.removeTile(try onlyTile(world.mesh), &failure);
    try std.testing.expectError(error.QueryFailed, q.slicedFindPathUpdate(1, &failure));
    try queue.update(1, &failure);
    try std.testing.expectEqual(zrecast.PathRequestState.failed, try queue.requestStatus(request, &failure));
    // Its slot is given up two updates later, and only then is it unknown.
    for (0..3) |_| try queue.update(1, &failure);
    try std.testing.expectEqual(zrecast.PathRequestState.unknown, try queue.requestStatus(request, &failure));
}

test "a corridor put back on the mesh reads its gap as none" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const corridor = try zrecast.PathCorridor.init(256, &failure);
    defer corridor.deinit();

    const gone = try zrecast.PolyRef.fromRaw(5);
    const safe = try zrecast.PolyRef.fromRaw(7);
    try corridor.reset(gone, .{ 0, 0, 0 }, &failure);
    try std.testing.expect(try corridor.fixStart(safe, .{ 1, 0, 0 }, &failure));
    var path: [3]zrecast.Maybe(zrecast.PolyRef) = undefined;
    try corridor.path(0, &path, &failure);
    try std.testing.expectEqual(safe, path[0].get().?);
    try std.testing.expectEqual(@as(?zrecast.PolyRef, null), path[1].get());
    try std.testing.expectEqual(gone, path[2].get().?);

    // The crowd's own corridors read the same way.
    const world = try World.init();
    defer world.deinit();
    const crowd = try zrecast.Crowd.init(world.mesh, 1, 0.6, &failure);
    defer crowd.deinit();
    const agent = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    const goal = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try crowd.requestMoveTarget(agent, goal.ref.?, goal.point, &failure);
    for (0..8) |_| try crowd.update(1.0 / 60.0, &failure);
    const info = try crowd.agentCorridor(agent, &failure);
    var walked: [64]zrecast.Maybe(zrecast.PolyRef) = undefined;
    const count: usize = @intCast(info.path_count);
    try crowd.agentCorridorPath(agent, 0, walked[0..count], &failure);
    for (walked[0..count]) |entry| try std.testing.expect(entry.get() != null);
    try std.testing.expectEqual(info.first_poly, walked[0]);

    // A link slot no polygon has used names none.
    const tile = try onlyTile(world.mesh);
    const links: u32 = @intCast((try world.mesh.tileInfo(tile, &failure)).max_link_count);
    var used: u32 = 0;
    for (0..links) |i| {
        const link = try world.mesh.tileLink(tile, @intCast(i), &failure);
        if (link.ref.get()) |ref| {
            _ = try world.mesh.polyInfo(ref, &failure);
            used += 1;
        }
    }
    try std.testing.expect(used > 0 and used < links);
}

test "a neighbour removed since the update is not whoever took its slot" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const world = try World.init();
    defer world.deinit();
    const crowd = try zrecast.Crowd.init(world.mesh, 4, 0.6, &failure);
    defer crowd.deinit();

    const near = [3]f32{ fixture.start[0] + 0.8, fixture.start[1], fixture.start[2] };
    const watcher = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    const leaver = try crowd.addAgent(near, crowdAgentParams(0.6), &failure);
    try crowd.update(1.0 / 60.0, &failure);
    var neighbours: [1]zrecast.CrowdNeighbour = undefined;
    try std.testing.expectEqual(@as(i32, 1), (try crowd.agent(watcher, &failure)).neighbour_count);
    try crowd.agentNeighbours(watcher, 0, &neighbours, &failure);
    try std.testing.expectEqual(leaver, neighbours[0].agent);

    try crowd.removeAgent(leaver, &failure);
    try crowd.agentNeighbours(watcher, 0, &neighbours, &failure);
    try std.testing.expectEqual(leaver, neighbours[0].agent);
    try std.testing.expectError(error.NotFound, crowd.agent(neighbours[0].agent, &failure));

    // The newcomer takes the slot the leaver had, a long way off.
    const newcomer = try crowd.addAgent(fixture.goal, crowdAgentParams(0.6), &failure);
    try std.testing.expectEqual(@as(?zrecast.AgentRef, newcomer), try crowd.agentRefAt(1, &failure));
    try crowd.agentNeighbours(watcher, 0, &neighbours, &failure);
    try std.testing.expectEqual(leaver, neighbours[0].agent);

    try crowd.update(1.0 / 60.0, &failure);
    try std.testing.expectEqual(@as(i32, 0), (try crowd.agent(watcher, &failure)).neighbour_count);
}

test "an agent removed mid-jump does not carry the next agent with it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const links = [_]zrecast.OffMeshConnection{wallJump(true)};
    const world = try LinkedWorld.init(.{ .connections = &links });
    defer world.deinit();

    const crowd = try zrecast.Crowd.init(world.mesh, 4, 0.6, &failure);
    defer crowd.deinit();

    // Onto the connection's near side, heading for its far side.
    const near = [3]f32{ -8, 0, -2 };
    const far = [3]f32{ -8, 0, 2 };
    const jumper = try crowd.addAgent(near, crowdAgentParams(0.6), &failure);
    const target = try world.query.findNearestPoly(far, search_extents, world.filter, &failure);
    try std.testing.expect(target.ref != null);
    try crowd.requestMoveTarget(jumper, target.ref.?, target.point, &failure);

    // Drive it until it is part way across.
    var crossing = false;
    var frame: u32 = 0;
    while (frame < 600) : (frame += 1) {
        try crowd.update(1.0 / 60.0, &failure);
        if ((try crowd.agent(jumper, &failure)).state == .offmesh) {
            crossing = true;
            break;
        }
    }
    try std.testing.expect(crossing);

    // A debug view of a third agent, in a later slot, walking somewhere.
    const walker = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    const goal = try world.query.findNearestPoly(fixture.goal, search_extents, world.filter, &failure);
    try crowd.requestMoveTarget(walker, goal.ref.?, goal.point, &failure);

    // Removed mid-crossing. Upstream's own removeAgent frees the slot here and
    // leaves the traversal live in a parallel array update() walks by slot, so
    // the next agent added would resume it — its position overwritten every
    // frame by a lerp between the two endpoints above.
    try crowd.removeAgent(jumper, &failure);
    try expectRefusal(zrecast.Error.NotFound, &failure, crowd.agent(jumper, &failure));

    // The jumper is still in upstream's list of active agents, before the
    // walker, whose view must stay the walker's.
    const samples = try zrecast.AvoidanceDebug.init(256, &failure);
    defer samples.deinit();
    var debug = zrecast.CrowdAgentDebug{ .agent = walker, .samples = samples };
    try std.testing.expectEqual([3]f32{ 0, 0, 0 }, debug.opt_end);
    for (0..4) |_| try crowd.updateDebug(1.0 / 60.0, &debug, &failure);
    try std.testing.expect(!std.meta.eql([3]f32{ 0, 0, 0 }, debug.opt_end));
    try crowd.removeAgent(walker, &failure);

    const settler = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    const placed = (try crowd.agent(settler, &failure)).position;
    frame = 0;
    while (frame < 120) : (frame += 1) {
        try crowd.update(1.0 / 60.0, &failure);
        const now = (try crowd.agent(settler, &failure)).position;
        // It has no target, so it stays where it was put. The failure this
        // guards against teleports it four metres, onto the connection.
        const dx = now[0] - placed[0];
        const dz = now[2] - placed[2];
        try std.testing.expect(dx * dx + dz * dz < 1.0);
    }

    // And the slot the jumper held comes back once its crossing finished, so
    // holding it is a delay rather than a leak.
    try std.testing.expectEqual(@as(u32, 1), try crowd.activeAgentCount(&failure));
    var refs: [4]zrecast.AgentRef = undefined;
    try std.testing.expectEqual(@as(usize, 1), try crowd.activeAgents(&refs, &failure));
    for (0..3) |_| _ = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    try std.testing.expectEqual(@as(u32, 4), try crowd.activeAgentCount(&failure));
}

test "a crowd's borrowed pieces are the ones it is driving" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const world = try World.init();
    defer world.deinit();

    const crowd = try zrecast.Crowd.init(world.mesh, 4, 0.6, &failure);
    defer crowd.deinit();
    _ = try crowd.addAgent(fixture.start, crowdAgentParams(0.6), &failure);
    try crowd.update(1.0 / 60.0, &failure);

    // The grid is rebuilt from every agent at the start of each update, so
    // after one it holds the agent that was there.
    const grid = try crowd.grid(&failure);
    const bounds = try grid.bounds(&failure);
    try std.testing.expect(bounds[0] <= bounds[2]);
    try std.testing.expect(try grid.cellSize(&failure) > 0);

    // The query the crowd plans with is against the crowd's own navmesh.
    const query = try crowd.navMeshQuery(&failure);
    const near = try query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    try std.testing.expect(near.ref != null);

    // And the placement box is derived from the radius the crowd was made for.
    const extents = try crowd.queryHalfExtents(&failure);
    try std.testing.expect(extents[0] > 0 and extents[1] > 0 and extents[2] > 0);

    _ = try crowd.pathQueue(&failure);
}

//=============================================================================
// DebugUtils: drawing what a bake produced, and dumping it to a host's bytes
//=============================================================================

/// A renderer that counts instead of drawing.
///
/// The counts are exact, so a release that changes what a host would see on
/// screen changes a number here. `runs` also proves the protocol: every
/// `begin` is closed by an `end`, and no vertex arrives outside a run.
pub const DrawRecorder = struct {
    /// One counter per `DebugDrawPrimitive`, indexed by its tag value.
    begins: [4]u32 = .{ 0, 0, 0, 0 },
    verts: [4]u32 = .{ 0, 0, 0, 0 },
    /// Vertices carrying texture coordinates, which only the two
    /// triangle-soup draws emit.
    textured: u32 = 0,
    ends: u32 = 0,
    depth_masks: u32 = 0,
    textures: u32 = 0,
    area_colors: u32 = 0,
    /// The run currently open, and whether the protocol was ever broken.
    open: ?zrecast.DebugDrawPrimitive = null,
    misordered: bool = false,

    fn index(prim: zrecast.DebugDrawPrimitive) usize {
        return @intCast(@backingInt(prim));
    }

    pub fn depthMask(self: *DrawRecorder, state: bool) void {
        _ = state;
        self.depth_masks += 1;
    }

    pub fn texture(self: *DrawRecorder, state: bool) void {
        _ = state;
        self.textures += 1;
    }

    pub fn begin(self: *DrawRecorder, prim: zrecast.DebugDrawPrimitive, size: f32) void {
        _ = size;
        if (self.open != null) self.misordered = true;
        self.open = prim;
        self.begins[index(prim)] += 1;
    }

    pub fn vertex(self: *DrawRecorder, pos: [3]f32, color: u32) void {
        _ = color;
        for (pos) |component| {
            if (std.math.isNan(component)) self.misordered = true;
        }
        const prim = self.open orelse {
            self.misordered = true;
            return;
        };
        self.verts[index(prim)] += 1;
    }

    pub fn vertexUv(self: *DrawRecorder, pos: [3]f32, color: u32, uv: [2]f32) void {
        _ = uv;
        self.textured += 1;
        self.vertex(pos, color);
    }

    pub fn end(self: *DrawRecorder) void {
        if (self.open == null) self.misordered = true;
        self.open = null;
        self.ends += 1;
    }

    /// Every vertex, whatever it was drawn as.
    fn total(self: DrawRecorder) u32 {
        var n: u32 = 0;
        for (self.verts) |count| n += count;
        return n;
    }

    /// Every run opened, whatever it held.
    fn runs(self: DrawRecorder) u32 {
        var n: u32 = 0;
        for (self.begins) |count| n += count;
        return n;
    }

    fn reset(self: *DrawRecorder) void {
        self.* = .{};
    }

    /// The exact shape of what was drawn: runs opened, then vertices by
    /// primitive in `DebugDrawPrimitive` order.
    fn expectCounts(self: DrawRecorder, run_count: u32, verts: [4]u32) !void {
        try self.expectWellFormed();
        try std.testing.expectEqual(run_count, self.runs());
        try std.testing.expectEqual(verts, self.verts);
    }

    /// Every run was closed, nothing arrived outside one, and something was
    /// actually drawn.
    fn expectWellFormed(self: DrawRecorder) !void {
        try std.testing.expect(!self.misordered);
        try std.testing.expectEqual(self.runs(), self.ends);
        try std.testing.expect(self.open == null);
        try std.testing.expect(self.total() > 0);
    }
};

/// The staged cook's intermediates, kept alive so each can be drawn.
///
/// `stagedCook` above discards everything but the polygon mesh; every draw
/// call in this section needs one of the stages it threw away, so this is the
/// same sequence with the handles retained.
const DrawStages = struct {
    field: zrecast.Heightfield,
    compact: zrecast.CompactHeightfield,
    contours: zrecast.ContourSet,
    mesh: zrecast.PolyMesh,

    fn init(gpa: std.mem.Allocator) !DrawStages {
        var failure: zrecast.Failure = .{};
        const config = zrecast.defaultConfig();
        const geometry = fixtureMesh();
        const cells = try zrecast.buildCells(config, &failure);
        const bounds = try zrecast.calcBounds(geometry, &failure);
        const grid = try zrecast.calcGridSize(bounds[0], bounds[1], config.cell_size, &failure);

        const field = try zrecast.Heightfield.init(
            null,
            grid.width,
            grid.height,
            bounds[0],
            bounds[1],
            config.cell_size,
            config.cell_height,
            &failure,
        );
        errdefer field.deinit();

        const tri_areas = try gpa.alloc(u8, geometry.tris.len / 3);
        defer gpa.free(tri_areas);
        @memset(tri_areas, zrecast.area_null);
        try zrecast.markWalkableTriangles(null, config.agent_max_slope, geometry, tri_areas, &failure);
        try field.rasterizeTriangles(null, geometry, tri_areas, cells.walkable_climb, &failure);
        try field.filterLowHangingObstacles(null, cells.walkable_climb, &failure);
        try field.filterLedgeSpans(null, cells.walkable_height, cells.walkable_climb, &failure);
        try field.filterWalkableLowHeightSpans(null, cells.walkable_height, &failure);

        const compact = try zrecast.CompactHeightfield.init(
            null,
            cells.walkable_height,
            cells.walkable_climb,
            field,
            &failure,
        );
        errdefer compact.deinit();
        try compact.erode(null, cells.walkable_radius, &failure);
        try compact.buildDistanceField(null, &failure);
        try compact.buildRegions(
            null,
            .watershed,
            cells.border_size,
            cells.min_region_area,
            cells.merge_region_area,
            &failure,
        );

        const contours = try zrecast.ContourSet.init(
            null,
            compact,
            cells.max_simplification_error,
            cells.max_edge_len,
            .{},
            &failure,
        );
        errdefer contours.deinit();

        const mesh = try zrecast.PolyMesh.initEmpty(&failure);
        errdefer mesh.deinit();
        try zrecast.polyMeshBuild(null, contours, cells.verts_per_poly, mesh, &failure);
        try zrecast.polyMeshBuildDetail(
            null,
            mesh,
            compact,
            cells.detail_sample_dist,
            cells.detail_sample_max_error,
            &failure,
        );

        return .{ .field = field, .compact = compact, .contours = contours, .mesh = mesh };
    }

    fn deinit(self: DrawStages) void {
        self.mesh.deinit();
        self.contours.deinit();
        self.compact.deinit();
        self.field.deinit();
    }
};

/// One outward-facing normal per triangle, which is what the two triangle-soup
/// draws shade by and refuse to run without.
fn fixtureNormals(gpa: std.mem.Allocator, mesh: zrecast.TriMesh) ![]f32 {
    const tri_count = mesh.tris.len / 3;
    const normals = try gpa.alloc(f32, tri_count * 3);
    errdefer gpa.free(normals);
    for (0..tri_count) |i| {
        const a: usize = @intCast(mesh.tris[i * 3 + 0]);
        const b: usize = @intCast(mesh.tris[i * 3 + 1]);
        const c_index: usize = @intCast(mesh.tris[i * 3 + 2]);
        const va = mesh.verts[a * 3 ..][0..3].*;
        const vb = mesh.verts[b * 3 ..][0..3].*;
        const vc = mesh.verts[c_index * 3 ..][0..3].*;
        const e0 = zrecast.vec.sub(vb, va);
        const e1 = zrecast.vec.sub(vc, va);
        const n = zrecast.vec.normalize(zrecast.vec.cross(e0, e1));
        normals[i * 3 + 0] = n[0];
        normals[i * 3 + 1] = n[1];
        normals[i * 3 + 2] = n[2];
    }
    return normals;
}

test "every Recast container draws into a Zig renderer, and the counts hold" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const stages = try DrawStages.init(gpa);
    defer stages.deinit();

    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);

    // Each count below is what upstream emits for this fixture at the default
    // configuration, asserted exactly: a release that changes tessellation
    // changes what a host sees, and the cook is byte-identical across modes.
    // One quad per span, four vertices each, in a single run. The walkable
    // form draws the same geometry and differs only in the colour it picks.
    try draw.heightfieldSolid(stages.field, &failure);
    try recorder.expectCounts(1, .{ 0, 0, 0, 120120 });
    recorder.reset();

    try draw.heightfieldWalkable(stages.field, &failure);
    try recorder.expectCounts(1, .{ 0, 0, 0, 120120 });
    recorder.reset();

    // The compact heightfield is the open surface rather than every span, so
    // it is an order of magnitude smaller. All three colourings of it walk
    // the same spans.
    try draw.compactHeightfieldSolid(stages.compact, &failure);
    try recorder.expectCounts(1, .{ 0, 0, 0, 18168 });
    recorder.reset();

    try draw.compactHeightfieldRegions(stages.compact, &failure);
    try recorder.expectCounts(1, .{ 0, 0, 0, 18168 });
    recorder.reset();

    try draw.compactHeightfieldDistance(stages.compact, &failure);
    try recorder.expectCounts(1, .{ 0, 0, 0, 18168 });
    recorder.reset();

    // A point per region centre, and a line per connection between two.
    try draw.regionConnections(stages.contours, 1.0, &failure);
    try recorder.expectCounts(2, .{ 4, 72, 0, 0 });
    recorder.reset();

    // Simplification is what the contour stage is for: the traced outline
    // carries seventeen times the vertices of the one the polygon mesh is
    // built from.
    try draw.rawContours(stages.contours, 1.0, &failure);
    try recorder.expectCounts(2, .{ 508, 1016, 0, 0 });
    recorder.reset();

    try draw.contours(stages.contours, 1.0, &failure);
    try recorder.expectCounts(2, .{ 30, 60, 0, 0 });
    recorder.reset();

    // Filled polygons, their internal edges, their boundary edges and their
    // vertices: four runs, and the detail mesh adds vertices to two of them.
    try draw.polyMesh(stages.mesh, &failure);
    try recorder.expectCounts(4, .{ 24, 92, 66, 0 });
    recorder.reset();

    try draw.polyMeshDetail(stages.mesh, &failure);
    try recorder.expectCounts(4, .{ 46, 112, 66, 0 });
    recorder.reset();

    const geometry = fixtureMesh();
    const normals = try fixtureNormals(gpa, geometry);
    defer gpa.free(normals);
    const flags = try gpa.alloc(u8, geometry.tris.len / 3);
    defer gpa.free(flags);
    @memset(flags, 1);

    // The soup is drawn as triangles, three textured vertices each, between
    // one texture-on and one texture-off.
    try draw.triMesh(geometry, normals, flags, 1.0, &failure);
    try recorder.expectCounts(1, .{ 0, 0, fixture.tri_count * 3, 0 });
    try std.testing.expectEqual(@as(u32, fixture.tri_count * 3), recorder.textured);
    try std.testing.expectEqual(@as(u32, 2), recorder.textures);
    recorder.reset();

    try draw.triMeshSlope(geometry, normals, 45.0, 1.0, &failure);
    try recorder.expectCounts(1, .{ 0, 0, fixture.tri_count * 3, 0 });
    try std.testing.expectEqual(@as(u32, fixture.tri_count * 3), recorder.textured);
    recorder.reset();
}

test "a draw call refuses a renderer with a hook missing" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();

    // Upstream declares every one of these pure and reaches whichever the
    // shape it is drawing needs, so a half-filled table would work on some
    // containers and fail on others. It is refused at the door instead.
    var recorder = DrawRecorder{};
    const complete = zrecast.DebugDraw.of(&recorder);
    inline for (.{ "depth_mask", "texture", "begin", "vertex", "vertex_xyz", "vertex_uv", "vertex_xyz_uv", "end" }) |field| {
        var holed = complete;
        @field(holed, field) = null;
        try expectRefusal(zrecast.Error.InvalidArgument, &failure, holed.polyMesh(poly, &failure));
    }

    // area_to_col is the one upstream gives a default for, so a table without
    // it is complete.
    var without_colors = complete;
    without_colors.area_to_col = null;
    try without_colors.polyMesh(poly, &failure);
    try recorder.expectWellFormed();
}

test "a renderer's own area colours are used when it supplies them" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const stages = try DrawStages.init(gpa);
    defer stages.deinit();

    const Colored = struct {
        inner: DrawRecorder = .{},
        asked: u32 = 0,

        pub fn depthMask(self: *@This(), state: bool) void {
            self.inner.depthMask(state);
        }
        pub fn texture(self: *@This(), state: bool) void {
            self.inner.texture(state);
        }
        pub fn begin(self: *@This(), prim: zrecast.DebugDrawPrimitive, size: f32) void {
            self.inner.begin(prim, size);
        }
        pub fn vertex(self: *@This(), pos: [3]f32, color: u32) void {
            self.inner.vertex(pos, color);
        }
        pub fn end(self: *@This()) void {
            self.inner.end();
        }
        pub fn areaToCol(self: *@This(), area: u32) u32 {
            self.asked += 1;
            return zrecast.rgba(@intCast(area), 0, 0, 255);
        }
    };

    var renderer = Colored{};
    const draw = zrecast.DebugDraw.of(&renderer);

    // Upstream colours the two area ids it knows itself — walkable and null —
    // and asks the renderer about every other one, so a cook that paints its
    // own ids is what reaches the hook.
    try draw.compactHeightfieldSolid(stages.compact, &failure);
    try renderer.inner.expectWellFormed();
    try std.testing.expectEqual(@as(u32, 0), renderer.asked);
    renderer.inner.reset();

    const info = try stages.compact.info(&failure);
    const span_count: usize = @intCast(info.span_count);
    const areas = try gpa.alloc(u8, span_count);
    defer gpa.free(areas);
    try stages.compact.areas(0, areas, &failure);
    var painted: u32 = 0;
    for (areas) |*area| {
        if (area.* == zrecast.area_walkable) {
            area.* = 7;
            painted += 1;
        }
    }
    try std.testing.expect(painted > 0);
    try stages.compact.setAreas(0, areas, &failure);

    try draw.compactHeightfieldSolid(stages.compact, &failure);
    try renderer.inner.expectWellFormed();
    try std.testing.expectEqual(painted, renderer.asked);
}

test "every Detour container draws into a Zig renderer" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    const query = try zrecast.NavMeshQuery.init(mesh, 2048, &failure);
    defer query.deinit();

    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);

    try draw.navMesh(mesh, .{}, &failure);
    try recorder.expectWellFormed();
    const plain = recorder.total();
    recorder.reset();

    // Colouring by tile changes no geometry, only the colour of it.
    try draw.navMesh(mesh, .{ .color_tiles = true, .off_mesh_connections = true }, &failure);
    try recorder.expectWellFormed();
    try std.testing.expectEqual(plain, recorder.total());
    recorder.reset();

    try draw.navMeshBvTree(mesh, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    // A single-tile mesh has no tile boundary to portal across, so this is a
    // well-formed empty answer; the tiled mesh below is where the portals are.
    try draw.navMeshPortals(mesh, &failure);
    try std.testing.expectEqual(@as(u32, 0), recorder.total());
    try std.testing.expect(!recorder.misordered);
    recorder.reset();

    const tiled = try TiledWorld.init();
    defer tiled.deinit();
    try draw.navMeshPortals(tiled.mesh, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    try draw.navMeshPolysWithFlags(mesh, zrecast.poly_flag_walkable, zrecast.rgba(0, 192, 255, 64), &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    // A flag word no polygon carries draws nothing at all, which is a
    // well-formed empty answer rather than an error.
    try draw.navMeshPolysWithFlags(mesh, 0x8000, zrecast.rgba(0, 192, 255, 64), &failure);
    try std.testing.expectEqual(@as(u32, 0), recorder.total());
    try std.testing.expect(!recorder.misordered);
    recorder.reset();

    const filter = try zrecast.QueryFilter.initDefault(&failure);
    defer filter.deinit();
    const from = try query.findNearestPoly(fixture.start, search_extents, filter, &failure);
    const to = try query.findNearestPoly(fixture.goal, search_extents, filter, &failure);
    try std.testing.expect(from.ref != null and to.ref != null);

    try draw.navMeshPoly(mesh, from.ref.?, zrecast.rgba(255, 255, 255, 128), &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    // A reference naming no resident polygon draws nothing: upstream's own
    // silence, not an error.
    try draw.navMeshPoly(mesh, forge(zrecast.PolyRef, 0xffffffff), zrecast.rgba(255, 255, 255, 128), &failure);
    try std.testing.expectEqual(@as(u32, 0), recorder.total());
    recorder.reset();

    // Before a search, the node pool is empty and the closed-list shading has
    // nothing to shade; after one, both have something to say.
    try draw.navMeshNodes(query, &failure);
    try std.testing.expectEqual(@as(u32, 0), recorder.total());
    recorder.reset();

    var corridor: [256]zrecast.PolyRef = undefined;
    const path = try query.findPath(
        from.ref.?,
        to.ref.?,
        from.point,
        to.point,
        filter,
        &corridor,
        &failure,
    );
    try std.testing.expect(path.len > 1);

    try draw.navMeshNodes(query, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    try draw.navMeshWithClosedList(mesh, query, .{ .closed_list = true }, &failure);
    try recorder.expectWellFormed();
    recorder.reset();
}

test "the layered heightfield and a tile cache rebuild draw into a Zig renderer" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const stages = try DrawStages.init(gpa);
    defer stages.deinit();

    const config = zrecast.defaultConfig();
    const cells = try zrecast.buildCells(config, &failure);
    const layers = try zrecast.HeightfieldLayerSet.init(
        null,
        stages.compact,
        cells.border_size,
        cells.walkable_height,
        &failure,
    );
    defer layers.deinit();
    const layer_count = try layers.count(&failure);
    try std.testing.expect(layer_count > 0);

    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);

    try draw.heightfieldLayer(layers, 0, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    try draw.heightfieldLayers(layers, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    // An index past the last sheet is refused rather than read.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        draw.heightfieldLayer(layers, layer_count, &failure),
    );

    // The tile cache's own three stages, driven by hand so each can be drawn
    // between one and the next.
    const layer = try layers.at(0, &failure);
    const n: usize = @intCast(layer.width * layer.height);
    const heights = try gpa.alloc(u8, n);
    defer gpa.free(heights);
    const areas = try gpa.alloc(u8, n);
    defer gpa.free(areas);
    const cons = try gpa.alloc(u8, n);
    defer gpa.free(cons);
    try layers.heights(0, 0, heights, &failure);
    try layers.areas(0, 0, areas, &failure);
    try layers.cons(0, 0, cons, &failure);

    const header = zrecast.TileCacheLayerHeader{
        .tile_x = 0,
        .tile_y = 0,
        .tile_layer = 0,
        .bmin = layer.bmin,
        .bmax = layer.bmax,
        .height_min = layer.height_min,
        .height_max = layer.height_max,
        .width = layer.width,
        .height = layer.height,
        .min_x = layer.min_x,
        .max_x = layer.max_x,
        .min_z = layer.min_z,
        .max_z = layer.max_z,
    };
    var codec = StoreCodec.compressor();
    const bytes = try zrecast.buildTileCacheLayer(&codec, header, heights, areas, cons, &failure);
    defer bytes.deinit();

    const decoded = try zrecast.TileCacheLayer.initFromBytes(&codec, null, .init(bytes.bytes), &failure);
    defer decoded.deinit();

    try draw.tileCacheLayerAreas(decoded, config.cell_size, config.cell_height, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    try decoded.buildRegions(cells.walkable_climb, &failure);
    try draw.tileCacheLayerRegions(decoded, config.cell_size, config.cell_height, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    const traced = try zrecast.TileCacheContourSet.init(
        null,
        decoded,
        cells.walkable_climb,
        cells.max_simplification_error,
        &failure,
    );
    defer traced.deinit();
    try draw.tileCacheContours(traced, layer.bmin, config.cell_size, config.cell_height, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    const rebuilt = try zrecast.TileCachePolyMesh.init(null, traced, &failure);
    defer rebuilt.deinit();
    try expectReadablePolys(rebuilt, .tile_cache_poly_mesh_polys);
    try draw.tileCachePolyMesh(rebuilt, layer.bmin, config.cell_size, config.cell_height, &failure);
    try recorder.expectWellFormed();
    recorder.reset();
}

test "the primitive helpers emit the runs they are named for" {
    var failure: zrecast.Failure = .{};
    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);

    const bmin = zrecast.Vec3{ -1, 0, -1 };
    const bmax = zrecast.Vec3{ 1, 2, 1 };
    const col = zrecast.rgba(255, 128, 0, 255);
    const faces = zrecast.boxColors(col, zrecast.darkenCol(col));

    // A wire box is twelve edges, so twenty-four line vertices in one run.
    try draw.boxWire(bmin, bmax, col, 1.0, &failure);
    try std.testing.expectEqual(@as(u32, 1), recorder.runs());
    try std.testing.expectEqual(
        @as(u32, 24),
        recorder.verts[@backingInt(zrecast.DebugDrawPrimitive.lines)],
    );
    try recorder.expectWellFormed();
    recorder.reset();

    // A solid box is six quads, four vertices each.
    try draw.box(bmin, bmax, &faces, &failure);
    try std.testing.expectEqual(
        @as(u32, 24),
        recorder.verts[@backingInt(zrecast.DebugDrawPrimitive.quads)],
    );
    try recorder.expectWellFormed();
    recorder.reset();

    // A cross is three segments through the centre: six line vertices.
    try draw.cross(.{ 0, 0, 0 }, 1.0, col, 1.0, &failure);
    try std.testing.expectEqual(
        @as(u32, 6),
        recorder.verts[@backingInt(zrecast.DebugDrawPrimitive.lines)],
    );
    try recorder.expectWellFormed();
    recorder.reset();

    inline for (.{
        .{ "cylinderWire", .{ bmin, bmax, col, 1.0 } },
        .{ "circle", .{ zrecast.Vec3{ 0, 0, 0 }, 1.0, col, 1.0 } },
        .{ "cylinder", .{ bmin, bmax, col } },
    }) |shape| {
        try @call(.auto, @field(zrecast.DebugDraw, shape[0]), .{draw} ++ shape[1] ++ .{&failure});
        try recorder.expectWellFormed();
        recorder.reset();
    }

    try draw.arc(.{ -1, 0, 0 }, .{ 1, 0, 0 }, 0.25, 0.1, 0.1, col, 1.0, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    try draw.arrow(.{ -1, 0, 0 }, .{ 1, 0, 0 }, 0.1, 0.1, col, 1.0, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    try draw.gridXz(.{ 0, 0, 0 }, 4, 4, 1.0, col, 1.0, &failure);
    try recorder.expectWellFormed();
    recorder.reset();

    // The grid is drawn as fence posts rather than cells: `w + 1` lines one
    // way and `h + 1` the other, so a zero-cell grid is still a cross of two.
    try draw.gridXz(.{ 0, 0, 0 }, 0, 0, 1.0, col, 1.0, &failure);
    try std.testing.expectEqual(@as(u32, 4), recorder.total());
    recorder.reset();

    // The append forms share one run, which is the only way to draw many
    // shapes without a state change between each.
    recorder.begin(.lines, 1.0);
    try draw.appendBoxWire(bmin, bmax, col, &failure);
    try draw.appendCylinderWire(bmin, bmax, col, &failure);
    try draw.appendArc(.{ -1, 0, 0 }, .{ 1, 0, 0 }, 0.25, 0.1, 0.1, col, &failure);
    try draw.appendArrow(.{ -1, 0, 0 }, .{ 1, 0, 0 }, 0.1, 0.1, col, &failure);
    try draw.appendCircle(.{ 0, 0, 0 }, 1.0, col, &failure);
    try draw.appendCross(.{ 0, 0, 0 }, 1.0, col, &failure);
    recorder.end();
    try std.testing.expectEqual(@as(u32, 1), recorder.runs());
    try recorder.expectWellFormed();
    const lines = recorder.verts[@backingInt(zrecast.DebugDrawPrimitive.lines)];
    try std.testing.expect(lines > 24);
    recorder.reset();

    // Sixteen, not eight: upstream emits each of the top and bottom outlines
    // as four segments, so every corner arrives twice.
    recorder.begin(.lines, 1.0);
    try draw.appendBoxPoints(bmin, bmax, col, &failure);
    recorder.end();
    try std.testing.expectEqual(
        @as(u32, 16),
        recorder.verts[@backingInt(zrecast.DebugDrawPrimitive.lines)],
    );
    recorder.reset();

    recorder.begin(.quads, 1.0);
    try draw.appendBox(bmin, bmax, &faces, &failure);
    try draw.appendCylinder(bmin, bmax, col, &failure);
    recorder.end();
    try recorder.expectWellFormed();
    recorder.reset();

    // A non-finite coordinate would be multiplied straight into a host's
    // vertex buffer.
    const nan = std.math.nan(f32);
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        draw.circle(.{ nan, 0, 0 }, 1.0, col, 1.0, &failure),
    );
}

test "the colour helpers pack the channels upstream packs" {
    // 0xAABBGGRR, which is what every colour argument in this section reads.
    try std.testing.expectEqual(@as(u32, 0xFF804020), zrecast.rgba(0x20, 0x40, 0x80, 0xFF));
    try std.testing.expectEqual(@as(u32, 0xFF0000FF), zrecast.rgba(255, 0, 0, 255));
    // Truncation, not rounding: 0.5 * 255 is 127.5 and the cast drops the
    // half, which is what upstream's duRGBAf does.
    try std.testing.expectEqual(zrecast.rgba(255, 127, 0, 255), zrecast.rgbaFloat(1.0, 0.5, 0.0, 1.0));

    // Alpha survives both, which is what makes them usable on an overlay.
    const col = zrecast.rgba(200, 100, 50, 255);
    try std.testing.expectEqual(@as(u32, 0xFF), zrecast.darkenCol(col) >> 24);
    try std.testing.expectEqual(@as(u32, 0xFF), zrecast.multCol(col, 128) >> 24);
    try std.testing.expectEqual(col & 0x00FFFFFF, zrecast.transCol(col, 64) & 0x00FFFFFF);
    try std.testing.expectEqual(@as(u32, 64), zrecast.transCol(col, 64) >> 24);

    const a = zrecast.rgba(0, 0, 0, 0);
    const b = zrecast.rgba(255, 255, 255, 255);
    try std.testing.expectEqual(a, zrecast.lerpCol(a, b, 0));
    try std.testing.expectEqual(b, zrecast.lerpCol(a, b, 255));

    // The integer colour table reads six bits of its argument, so it repeats
    // every 64 entries and not before, and it carries the alpha it was asked
    // for.
    try std.testing.expectEqual(zrecast.intToCol(1, 255), zrecast.intToCol(65, 255));
    try std.testing.expect(zrecast.intToCol(1, 255) != zrecast.intToCol(33, 255));
    try std.testing.expectEqual(@as(u32, 255), zrecast.intToCol(1, 255) >> 24);

    // The float form is upstream's other overload, not the same table: it
    // assigns the bits to different channels and inverts them, so it is
    // deliberately not compared against the packed one.
    const channels = zrecast.intToColFloat(1);
    for (channels) |channel| {
        try std.testing.expect(channel >= 0.0 and channel <= 1.0);
    }
    try std.testing.expectEqual(zrecast.intToColFloat(1), zrecast.intToColFloat(65));

    // Six faces: the top colour, the side colour, and four darkened variants.
    const faces = zrecast.boxColors(zrecast.rgba(255, 255, 255, 255), zrecast.rgba(128, 128, 128, 255));
    try std.testing.expectEqual(@as(usize, 6), faces.len);
    for (faces) |face| try std.testing.expectEqual(@as(u32, 255), face >> 24);
}

test "a display list records a run and replays it into another renderer" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const list = try zrecast.DisplayList.init(16, &failure);
    defer list.deinit();
    try std.testing.expectEqual(@as(u32, 0), try list.count(&failure));

    // An empty list replays nothing at all, not even the begin/end pair.
    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);
    try list.draw(draw, &failure);
    try std.testing.expectEqual(@as(u32, 0), recorder.runs());
    try std.testing.expectEqual(@as(u32, 0), recorder.depth_masks);

    const col = zrecast.rgba(10, 20, 30, 255);
    try list.setDepthMask(false, &failure);
    try list.begin(.lines, 2.0, &failure);
    try list.vertex(.{ 1, 2, 3 }, col, &failure);
    try list.vertexXyz(4, 5, 6, col, &failure);
    try list.end(&failure);
    try std.testing.expectEqual(@as(u32, 2), try list.count(&failure));

    try list.draw(draw, &failure);
    try std.testing.expectEqual(@as(u32, 1), recorder.runs());
    try std.testing.expectEqual(
        @as(u32, 2),
        recorder.verts[@backingInt(zrecast.DebugDrawPrimitive.lines)],
    );
    try std.testing.expectEqual(@as(u32, 1), recorder.depth_masks);
    try recorder.expectWellFormed();
    recorder.reset();

    // Clearing keeps the primitive type and drops the vertices, so the list
    // replays nothing again.
    try list.clear(&failure);
    try std.testing.expectEqual(@as(u32, 0), try list.count(&failure));
    try list.draw(draw, &failure);
    try std.testing.expectEqual(@as(u32, 0), recorder.runs());

    // A list is a renderer as well: a draw call records into it, and the
    // replay puts the same vertices into a recorder. `begin` discards what
    // the list held, so what survives is the draw's last run.
    const recorder_draw = list.recorder();
    try recorder_draw.cross(.{ 0, 0, 0 }, 1.0, col, 1.0, &failure);
    try std.testing.expectEqual(@as(u32, 6), try list.count(&failure));

    try list.draw(draw, &failure);
    try std.testing.expectEqual(
        @as(u32, 6),
        recorder.verts[@backingInt(zrecast.DebugDrawPrimitive.lines)],
    );
    try recorder.expectWellFormed();

    // Refusals, at the door rather than inside upstream. The entry point also
    // refuses a primitive outside the four, which no test here can reach: the
    // Zig enum is exhaustive, and forging one in C is the undefined behaviour
    // the sanitizer stops.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        list.vertex(.{ std.math.nan(f32), 0, 0 }, col, &failure),
    );
}

/// A byte stream over a growable buffer, written and read back through the
/// `FileIo` hooks.
pub const MemoryStream = struct {
    bytes: std.ArrayList(u8),
    gpa: std.mem.Allocator,
    cursor: usize = 0,
    writing: bool,
    /// Set when a read asked for more than the buffer holds, which is the
    /// only failure a stream over memory can have.
    overran: bool = false,

    fn init(gpa: std.mem.Allocator, writing: bool) MemoryStream {
        return .{ .bytes = .empty, .gpa = gpa, .writing = writing };
    }

    fn deinit(self: *MemoryStream) void {
        self.bytes.deinit(self.gpa);
    }

    /// The same bytes, rewound and switched to reading.
    fn rewind(self: *MemoryStream) void {
        self.cursor = 0;
        self.writing = false;
    }

    pub fn isWriting(self: *MemoryStream) bool {
        return self.writing;
    }

    pub fn isReading(self: *MemoryStream) bool {
        return !self.writing;
    }

    pub fn write(self: *MemoryStream, data: []const u8) bool {
        self.bytes.appendSlice(self.gpa, data) catch return false;
        return true;
    }

    pub fn read(self: *MemoryStream, out: []u8) bool {
        if (self.cursor + out.len > self.bytes.items.len) {
            self.overran = true;
            return false;
        }
        @memcpy(out, self.bytes.items[self.cursor..][0..out.len]);
        self.cursor += out.len;
        return true;
    }
};

test "a polygon mesh and its detail mesh dump to OBJ through a Zig stream" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();
    const built = try poly.info(&failure);

    var stream = MemoryStream.init(gpa, true);
    defer stream.deinit();
    try zrecast.dumpPolyMeshToObj(poly, zrecast.FileIo.of(&stream), &failure);

    const text = stream.bytes.items;
    try std.testing.expect(std.mem.startsWith(u8, text, "# Recast Navmesh\n"));

    var vertex_lines: usize = 0;
    var face_lines: usize = 0;
    var lines = std.mem.splitScalar(u8, text, '\n');
    while (lines.next()) |line| {
        if (std.mem.startsWith(u8, line, "v ")) vertex_lines += 1;
        if (std.mem.startsWith(u8, line, "f ")) face_lines += 1;
    }

    // One `v` per mesh vertex, and one `f` per triangle of each polygon's
    // fan — so at least one face per polygon, and more wherever a polygon has
    // more than three corners.
    try std.testing.expectEqual(@as(usize, @intCast(built.vert_count)), vertex_lines);
    try std.testing.expect(face_lines >= @as(usize, @intCast(built.poly_count)));

    // A stream that says it is reading is refused before upstream prints to
    // the host's console about it.
    stream.rewind();
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.dumpPolyMeshToObj(poly, zrecast.FileIo.of(&stream), &failure),
    );

    var detail = MemoryStream.init(gpa, true);
    defer detail.deinit();
    try zrecast.dumpPolyMeshDetailToObj(poly, zrecast.FileIo.of(&detail), &failure);
    try std.testing.expect(detail.bytes.items.len > 0);
    try std.testing.expect(std.mem.find(u8, detail.bytes.items, "\nf ") != null);

    // A mesh whose detail mesh was never built writes the two header lines
    // and no geometry, which is an empty answer rather than an error.
    const bare = try zrecast.PolyMesh.initEmpty(&failure);
    defer bare.deinit();
    var none = MemoryStream.init(gpa, true);
    defer none.deinit();
    try zrecast.dumpPolyMeshDetailToObj(bare, zrecast.FileIo.of(&none), &failure);
    try std.testing.expect(std.mem.find(u8, none.bytes.items, "\nv ") == null);
    try std.testing.expect(std.mem.find(u8, none.bytes.items, "\nf ") == null);
}

/// What a contour set's dump starts with: `cset` and the format's version.
const contour_dump_tag = [_]i32{ (@as(i32, 'c') << 24) | (@as(i32, 's') << 16) | (@as(i32, 'e') << 8) | 't', 2 };

test "a contour set survives a dump and a read" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const stages = try DrawStages.init(gpa);
    defer stages.deinit();

    var stream = MemoryStream.init(gpa, true);
    defer stream.deinit();
    try zrecast.dumpContourSet(stages.contours, zrecast.FileIo.of(&stream), &failure);
    try std.testing.expect(stream.bytes.items.len > 0);

    stream.rewind();
    const read_back = try zrecast.readContourSet(zrecast.FileIo.of(&stream), &failure);
    defer read_back.deinit();

    const before = try stages.contours.info(&failure);
    const after = try read_back.info(&failure);
    // Every field upstream's format carries. `max_error` is not one of them:
    // duDumpContourSet never writes it, so it comes back as the default the
    // container was allocated with.
    try std.testing.expectEqual(before.contour_count, after.contour_count);
    try std.testing.expectEqual(before.bmin, after.bmin);
    try std.testing.expectEqual(before.bmax, after.bmax);
    try std.testing.expectEqual(before.cell_size, after.cell_size);
    try std.testing.expectEqual(before.cell_height, after.cell_height);
    try std.testing.expectEqual(before.width, after.width);
    try std.testing.expectEqual(before.height, after.height);
    try std.testing.expectEqual(before.border_size, after.border_size);

    var index: u32 = 0;
    while (index < @as(u32, @intCast(before.contour_count))) : (index += 1) {
        const one = try stages.contours.at(index, &failure);
        const two = try read_back.at(index, &failure);
        try std.testing.expectEqual(one, two);

        const verts_a = try gpa.alloc(zrecast.ContourVertex, @intCast(one.vert_count));
        defer gpa.free(verts_a);
        const verts_b = try gpa.alloc(zrecast.ContourVertex, @intCast(two.vert_count));
        defer gpa.free(verts_b);
        try stages.contours.verts(index, 0, verts_a, &failure);
        try read_back.verts(index, 0, verts_b, &failure);
        try std.testing.expectEqualSlices(zrecast.ContourVertex, verts_a, verts_b);
    }

    // A read is a draw's opposite in one respect: it builds. The contour set
    // it produced draws exactly as the one it was copied from.
    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);
    try draw.contours(stages.contours, 1.0, &failure);
    const original = recorder.total();
    recorder.reset();
    try draw.contours(read_back, 1.0, &failure);
    try std.testing.expectEqual(original, recorder.total());

    // Bytes that are not a contour set are refused rather than trusted.
    var garbage = MemoryStream.init(gpa, true);
    defer garbage.deinit();
    try std.testing.expect(garbage.write(&@as([64]u8, @splat(0))));
    garbage.rewind();
    try expectRefusal(
        zrecast.Error.BadFormat,
        &failure,
        zrecast.readContourSet(zrecast.FileIo.of(&garbage), &failure),
    );
}

test "a compact heightfield survives a dump and a read" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const stages = try DrawStages.init(gpa);
    defer stages.deinit();

    var stream = MemoryStream.init(gpa, true);
    defer stream.deinit();
    try zrecast.dumpCompactHeightfield(stages.compact, zrecast.FileIo.of(&stream), &failure);

    stream.rewind();
    const read_back = try zrecast.readCompactHeightfield(zrecast.FileIo.of(&stream), &failure);
    defer read_back.deinit();

    // Every field the format carries, in one comparison.
    try std.testing.expectEqual(try stages.compact.info(&failure), try read_back.info(&failure));

    const info = try read_back.info(&failure);
    const span_count: usize = @intCast(info.span_count);
    const areas_a = try gpa.alloc(u8, span_count);
    defer gpa.free(areas_a);
    const areas_b = try gpa.alloc(u8, span_count);
    defer gpa.free(areas_b);
    try stages.compact.areas(0, areas_a, &failure);
    try read_back.areas(0, areas_b, &failure);
    try std.testing.expectEqualSlices(u8, areas_a, areas_b);

    const dist_a = try gpa.alloc(u16, span_count);
    defer gpa.free(dist_a);
    const dist_b = try gpa.alloc(u16, span_count);
    defer gpa.free(dist_b);
    try stages.compact.distances(0, dist_a, &failure);
    try read_back.distances(0, dist_b, &failure);
    try std.testing.expectEqualSlices(u16, dist_a, dist_b);

    // And it draws the same, which is the end-to-end statement: dumped, read
    // and rendered produces the picture the original does.
    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);
    try draw.compactHeightfieldRegions(stages.compact, &failure);
    const original = recorder.total();
    recorder.reset();
    try draw.compactHeightfieldRegions(read_back, &failure);
    try std.testing.expectEqual(original, recorder.total());
}

/// `floors` flights of steps eight cells wide, too high to climb along x, so
/// that no span of a row connects to the next: each is a run of its own.
fn flights(floors: usize) !zrecast.CompactHeightfield {
    var failure: zrecast.Failure = .{};
    const field = try zrecast.Heightfield.init(null, 8, 8, .{ 0, 0, 0 }, .{ 2.4, 32, 2.4 }, 0.3, 0.2, &failure);
    defer field.deinit();
    for (0..8) |z| for (0..8) |x| for (0..floors) |floor| {
        const base: u16 = @intCast(floor * 40 + (x % 2) * 6);
        try field.addSpan(null, @intCast(x), @intCast(z), base, base + 2, zrecast.area_walkable, 1, &failure);
    };
    return zrecast.CompactHeightfield.init(null, 2, 1, field, &failure);
}

/// Splits one to three floors of steps by `partition`. One floor of them is a
/// run too many for an array as long as the row, as they are numbered from 1.
fn splitFlights(partition: zrecast.Partition) !void {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    for (1..4) |floors| {
        const compact = try flights(floors);
        defer compact.deinit();
        try compact.buildRegions(null, partition, 0, 0, 0, &failure);
        const spans = try std.testing.allocator.alloc(zrecast.CompactSpan, 64 * floors);
        defer std.testing.allocator.free(spans);
        try compact.spans(0, spans, &failure);
        // Every span has a region, and in the first row each its own.
        for (spans) |span| try std.testing.expect(span.reg != 0);
        for (spans[0 .. 8 * floors], 0..) |span, i| for (spans[0..i]) |before| try std.testing.expect(span.reg != before.reg);
    }
}

test "a row with more runs than cells is split into monotone regions" {
    try splitFlights(.monotone);
}

test "a row with more runs than cells is split into layer regions" {
    try splitFlights(.layers);
}

test "a row with more runs than cells is split into heightfield layers" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    for (1..4) |floors| {
        const compact = try flights(floors);
        defer compact.deinit();
        const layers = try zrecast.HeightfieldLayerSet.init(null, compact, 0, 2, &failure);
        defer layers.deinit();
        try std.testing.expect(try layers.count(&failure) > 0);
    }
}

/// Bakes three floors under one another, their ground striped with two areas a
/// cell wide, by `partition`: a row has a run for each stripe on each floor.
fn bakeStripes(partition: zrecast.Partition) !void {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var config = zrecast.defaultConfig();
    config.partition = partition;
    config.region_min_size = 0;
    config.region_merge_size = 0;
    const side = config.cell_size * 24;
    var verts: [3 * 4 * 3]f32 = undefined;
    var tris: [3 * 6]i32 = undefined;
    for (0..3) |floor| {
        const y = @as(f32, @floatFromInt(floor)) * config.agent_height * 3;
        verts[floor * 12 ..][0..12].* = .{ 0, y, 0, 0, y, side, side, y, side, side, y, 0 };
        const v: i32 = @intCast(floor * 4);
        tris[floor * 6 ..][0..6].* = .{ v, v + 1, v + 2, v, v + 2, v + 3 };
    }
    var stripes: [12]zrecast.AreaVolume = undefined;
    for (&stripes, 0..) |*stripe, i| {
        const x = config.cell_size * @as(f32, @floatFromInt(2 * i));
        stripe.* = zrecast.boxVolume(5, -1, 100, .{ x + config.cell_size * 0.1, -1 }, .{ x + config.cell_size * 0.9, side + 1 });
    }
    const poly = try zrecast.PolyMesh.bake(config, .{ .verts = &verts, .tris = &tris }, .{ .volumes = &stripes }, null, &failure);
    defer poly.deinit();
    // Every floor has ground, whatever the partition joins the stripes to.
    try std.testing.expect((try poly.info(&failure)).poly_count >= 3);
}

test "floors of striped ground bake by monotone regions" {
    try bakeStripes(.monotone);
}

test "floors of striped ground bake by layer regions" {
    try bakeStripes(.layers);
}

test "more floors than layers are refused" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    for ([_]usize{ 63, 64, 70 }) |floors| {
        const field = try zrecast.Heightfield.init(null, 1, 1, .{ 0, 0, 0 }, .{ 0.3, 200, 0.3 }, 0.3, 0.2, &failure);
        defer field.deinit();
        for (0..floors) |floor| {
            const base: u16 = @intCast(floor * 10);
            try field.addSpan(null, 0, 0, base, base + 2, zrecast.area_walkable, 1, &failure);
        }
        const compact = try zrecast.CompactHeightfield.init(null, 2, 1, field, &failure);
        defer compact.deinit();
        const built = zrecast.HeightfieldLayerSet.init(null, compact, 0, 2, &failure);
        if (floors > 63) {
            try expectRefusal(error.BakeFailed, &failure, built);
            continue;
        }
        const layers = try built;
        defer layers.deinit();
        try std.testing.expectEqual(@as(u32, 63), try layers.count(&failure));
    }
}

/// An allocator whose blocks hold `fill` when they are given out, so that what
/// is read of one before it is written is known.
const Filling = struct {
    child: std.mem.Allocator,
    fill: u8,

    fn allocator(self: *Filling) std.mem.Allocator {
        return .{ .ptr = self, .vtable = &.{ .alloc = alloc, .resize = resize, .remap = remap, .free = free } };
    }

    fn alloc(ctx: *anyopaque, len: usize, alignment: std.mem.Alignment, ret_addr: usize) ?[*]u8 {
        const self: *Filling = @ptrCast(@alignCast(ctx)); // safe: `allocator` puts the Filling there
        const block = self.child.rawAlloc(len, alignment, ret_addr) orelse return null;
        @memset(block[0..len], self.fill);
        return block;
    }

    fn resize(_: *anyopaque, _: []u8, _: std.mem.Alignment, _: usize, _: usize) bool {
        return false;
    }

    fn remap(_: *anyopaque, _: []u8, _: std.mem.Alignment, _: usize, _: usize) ?[*]u8 {
        return null;
    }

    fn free(ctx: *anyopaque, block: []u8, alignment: std.mem.Alignment, ret_addr: usize) void {
        const self: *Filling = @ptrCast(@alignCast(ctx)); // safe: `allocator` puts the Filling there
        self.child.rawFree(block, alignment, ret_addr);
    }
};

/// Twice the area of a, b and c, its sign the side of a to b that c is on.
fn turn(a: zrecast.ContourVertex, b: zrecast.ContourVertex, p: zrecast.ContourVertex) i64 {
    return (@as(i64, b[0]) - a[0]) * (@as(i64, p[2]) - a[2]) - (@as(i64, p[0]) - a[0]) * (@as(i64, b[2]) - a[2]);
}

/// The corners of the one contour of a square of ground with a hole at each of
/// `gone`, `wide` cells by one, which is one region.
fn holedOutline(fill: u8, side: i32, wide: i32, gone: []const [2]i32) ![]zrecast.ContourVertex {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    var filling: Filling = .{ .child = gpa, .fill = fill };
    zrecast.setAllocator(filling.allocator());
    defer zrecast.resetAllocator();
    const extent = @as(f32, @floatFromInt(side)) * 0.3;
    const field = try zrecast.Heightfield.init(null, side, side, .{ 0, 0, 0 }, .{ extent, 8, extent }, 0.3, 0.2, &failure);
    defer field.deinit();
    for (0..@intCast(side)) |z| for (0..@intCast(side)) |x| {
        const cell = [2]i32{ @intCast(x), @intCast(z) };
        for (gone) |hole| {
            if (cell[1] == hole[1] and cell[0] >= hole[0] and cell[0] < hole[0] + wide) break;
        } else try field.addSpan(null, cell[0], cell[1], 0, 2, zrecast.area_walkable, 1, &failure);
    };
    const compact = try zrecast.CompactHeightfield.init(null, 2, 1, field, &failure);
    defer compact.deinit();
    try compact.buildRegions(null, .layers, 0, 0, 0, &failure);
    const contours = try zrecast.ContourSet.init(null, compact, 0, 0, .{}, &failure);
    defer contours.deinit();
    var outline: ?[]zrecast.ContourVertex = null;
    errdefer if (outline) |verts| gpa.free(verts);
    for (0..@intCast((try contours.info(&failure)).contour_count)) |i| {
        const contour = try contours.at(@intCast(i), &failure);
        // A hole that was joined is left with no corners.
        if (contour.vert_count == 0) continue;
        if (outline != null) return error.HoleLeftOut;
        const verts = try gpa.alloc(zrecast.ContourVertex, @intCast(contour.vert_count));
        outline = verts;
        try contours.verts(@intCast(i), 0, verts, &failure);
    }
    return outline orelse error.NoOutline;
}

/// Up to `out.len` holes, `wide` cells by one, at random places apart from one
/// another and from the edge.
fn scatter(random: std.Random, side: i32, wide: i32, out: [][2]i32) [][2]i32 {
    var count: usize = 0;
    place: for (0..out.len * 20) |_| {
        if (count == out.len) break;
        const hole = [2]i32{ random.intRangeLessThan(i32, 1, side - wide), random.intRangeLessThan(i32, 1, side - 1) };
        for (out[0..count]) |other| {
            if (@abs(other[0] - hole[0]) < wide + 1 and @abs(other[1] - hole[1]) < 2) continue :place;
        }
        out[count] = hole;
        count += 1;
    }
    return out[0..count];
}

fn crossesItself(outline: []const zrecast.ContourVertex) bool {
    for (outline, 0..) |a, i| {
        const b = outline[(i + 1) % outline.len];
        for (outline[i + 1 ..], i + 1..) |p, j| {
            const q = outline[(j + 1) % outline.len];
            if (turn(a, b, p) * std.math.sign(turn(a, b, q)) < 0 and turn(p, q, a) * std.math.sign(turn(p, q, b)) < 0) return true;
        }
    }
    return false;
}

test "every hole of one region is joined to its outline, whatever memory held" {
    const gpa = std.testing.allocator;
    var prng = std.Random.DefaultPrng.init(17);
    // Few holes on many fields, and as many as there is room for on a few.
    for ([_]struct { side: i32, holes: usize, fields: usize }{ .{ .side = 20, .holes = 24, .fields = 60 }, .{ .side = 40, .holes = 260, .fields = 3 } }) |size| {
        const places = try gpa.alloc([2]i32, size.holes);
        defer gpa.free(places);
        for (0..size.fields) |_| {
            const gone = scatter(prng.random(), size.side, 2, places);
            const outline = try holedOutline(0, size.side, 2, gone);
            defer gpa.free(outline);
            const again = try holedOutline(0xff, size.side, 2, gone);
            defer gpa.free(again);
            try std.testing.expectEqualSlices(zrecast.ContourVertex, outline, again);
            // Four corners and four a hole, and both ends of each diagonal again.
            try std.testing.expectEqual(4 + 6 * gone.len, outline.len);
            try std.testing.expect(!crossesItself(outline));
        }
    }
}

/// A square of ground with up to `count` walls one cell thick on it, apart
/// from one another, at places `seed` gives.
fn walled(side: i32, count: usize, seed: u64) !zrecast.CompactHeightfield {
    var failure: zrecast.Failure = .{};
    var prng = std.Random.DefaultPrng.init(seed);
    const random = prng.random();
    var gone: [64][64]bool = @splat(@splat(false));
    walls: for (0..count) |_| {
        const long = random.intRangeAtMost(i32, 2, @divTrunc(side * 2, 3));
        const along = random.boolean();
        const w: i32 = if (along) long else 1;
        const h: i32 = if (along) 1 else long;
        const x0: usize = @intCast(random.intRangeAtMost(i32, 1, side - 1 - w));
        const z0: usize = @intCast(random.intRangeAtMost(i32, 1, side - 1 - h));
        const x1 = x0 + @as(usize, @intCast(w));
        const z1 = z0 + @as(usize, @intCast(h));
        for (gone[z0 - 1 .. z1 + 1]) |row| for (row[x0 - 1 .. x1 + 1]) |taken| if (taken) continue :walls;
        for (gone[z0..z1]) |*row| @memset(row[x0..x1], true);
    }
    const extent = @as(f32, @floatFromInt(side)) * 0.3;
    const field = try zrecast.Heightfield.init(null, side, side, .{ 0, 0, 0 }, .{ extent, 8, extent }, 0.3, 0.2, &failure);
    defer field.deinit();
    for (0..@intCast(side)) |z| for (0..@intCast(side)) |x| {
        if (!gone[z][x]) try field.addSpan(null, @intCast(x), @intCast(z), 0, 2, zrecast.area_walkable, 1, &failure);
    };
    const compact = try zrecast.CompactHeightfield.init(null, 2, 1, field, &failure);
    errdefer compact.deinit();
    try compact.buildRegions(null, .layers, 0, 0, 0, &failure);
    return compact;
}

test "an outline joined to its walls does not cross itself" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    // Two of the few fields, of thousands searched, whose outline crossed when
    // the test left out the edges at another corner than the diagonal's.
    for ([_]struct { walls: usize, seed: u64 }{ .{ .walls = 80, .seed = 245 }, .{ .walls = 20, .seed = 635 } }) |place| {
        const compact = try walled(40, place.walls, place.seed);
        defer compact.deinit();
        const contours = try zrecast.ContourSet.init(null, compact, 1.3, 12, .{}, &failure);
        defer contours.deinit();
        for (0..@intCast((try contours.info(&failure)).contour_count)) |i| {
            const contour = try contours.at(@intCast(i), &failure);
            // A hole that was joined is left with no corners.
            if (contour.vert_count == 0) continue;
            const outline = try gpa.alloc(zrecast.ContourVertex, @intCast(contour.vert_count));
            defer gpa.free(outline);
            try contours.verts(@intCast(i), 0, outline, &failure);
            try std.testing.expect(!crossesItself(outline));
        }
    }
}

test "a hole of one cell is a hole" {
    const outline = try holedOutline(0, 5, 1, &.{.{ 2, 2 }});
    defer std.testing.allocator.free(outline);
    try std.testing.expectEqual(@as(usize, 4 + 6), outline.len);
}

test "a mesh of more than 65535 edges knows every neighbour" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    // A set's dump: strips four cells by one side by side, a corner at every
    // cell, which triangles alone make into three edges for each two corners.
    const columns = 80;
    const rows = 80;
    var stream = MemoryStream.init(gpa, true);
    defer stream.deinit();
    const tag = contour_dump_tag ++ [_]i32{columns * rows};
    try std.testing.expect(stream.write(std.mem.asBytes(&tag)));
    try std.testing.expect(stream.write(std.mem.asBytes(&[_]f32{ 0, 0, 0, 96, 1, 24, 0.3, 0.2 })));
    try std.testing.expect(stream.write(std.mem.asBytes(&[_]i32{ 4 * columns, rows, 0 })));
    for (0..rows) |row| for (0..columns) |column| {
        const x: i32 = @intCast(4 * column);
        const z: i32 = @intCast(row);
        var strip: [10][4]i32 = undefined;
        for (0..5) |i| {
            const along: i32 = @intCast(i);
            strip[i] = .{ x + along, 0, z + 1, 0 };
            strip[9 - i] = .{ x + along, 0, z, 0 };
        }
        try std.testing.expect(stream.write(std.mem.asBytes(&[_]i32{ 10, 0 })));
        try std.testing.expect(stream.write(std.mem.asBytes(&@as(u16, 1))));
        try std.testing.expect(stream.write(&.{zrecast.area_walkable}));
        try std.testing.expect(stream.write(std.mem.asBytes(&strip)));
    };
    stream.rewind();
    const contours = try zrecast.readContourSet(zrecast.FileIo.of(&stream), &failure);
    defer contours.deinit();
    const mesh = try zrecast.PolyMesh.initEmpty(&failure);
    defer mesh.deinit();
    try zrecast.polyMeshBuild(null, contours, 3, mesh, &failure);

    const count: usize = @intCast((try mesh.info(&failure)).poly_count);
    try std.testing.expectEqual(@as(usize, columns * rows * 8), count);
    const polys = try gpa.alloc(u16, count * 6);
    defer gpa.free(polys);
    try mesh.polys(0, polys, &failure);
    var alone: usize = 0;
    var joined: usize = 0;
    for (0..count) |i| for (0..3) |edge| {
        const neighbour = polys[i * 6 + 3 + edge];
        if (neighbour == c.mesh_null_idx) {
            alone += 1;
            continue;
        }
        joined += 1;
        // It has the same edge the other way round, and this polygon there.
        const a = polys[i * 6 + edge];
        const b = polys[i * 6 + (edge + 1) % 3];
        const other = polys[@as(usize, neighbour) * 6 ..][0..6];
        for (0..3) |back| {
            if (other[back] == b and other[(back + 1) % 3] == a and other[3 + back] == i) break;
        } else return error.WrongNeighbour;
    };
    // The whole ground's own sides are all that has nothing across it.
    try std.testing.expectEqual(@as(usize, 2 * (4 * columns + rows)), alone);
    try std.testing.expect(joined / 2 + alone > 65535);
}

test "contours whose polygons leave no outline are made into none" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    // A set's dump: three triangles round one vertex that is to be removed,
    // whose far sides, a to b, c to b and a to c, do not follow on.
    const removed = [4]i32{ 4, 0, 4, 0x10000 };
    const a = [4]i32{ 0, 0, 0, 0 };
    const b = [4]i32{ 8, 0, 0, 0 };
    const over = [4]i32{ 4, 0, 8, 0 };
    var stream = MemoryStream.init(gpa, true);
    defer stream.deinit();
    const tag = contour_dump_tag ++ [_]i32{3};
    try std.testing.expect(stream.write(std.mem.asBytes(&tag)));
    try std.testing.expect(stream.write(std.mem.asBytes(&[_]f32{ 0, 0, 0, 2.4, 1, 2.4, 0.3, 0.2 })));
    try std.testing.expect(stream.write(std.mem.asBytes(&[_]i32{ 8, 8, 0 })));
    for ([_][3][4]i32{ .{ removed, a, b }, .{ removed, over, b }, .{ removed, a, over } }) |triangle| {
        try std.testing.expect(stream.write(std.mem.asBytes(&[_]i32{ 3, 0 })));
        try std.testing.expect(stream.write(std.mem.asBytes(&@as(u16, 1))));
        try std.testing.expect(stream.write(&.{zrecast.area_walkable}));
        try std.testing.expect(stream.write(std.mem.asBytes(&triangle)));
    }
    stream.rewind();
    const contours = try zrecast.readContourSet(zrecast.FileIo.of(&stream), &failure);
    defer contours.deinit();
    const mesh = try zrecast.PolyMesh.initEmpty(&failure);
    defer mesh.deinit();
    try zrecast.polyMeshBuild(null, contours, 6, mesh, &failure);
    const info = try mesh.info(&failure);
    try std.testing.expectEqual(@as(@TypeOf(info.poly_count), 0), info.poly_count);
    try std.testing.expectEqual(@as(@TypeOf(info.vert_count), 3), info.vert_count);
}

test "a bake that samples no detail has the polygons' own triangles" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var config = zrecast.defaultConfig();
    config.detail_sample_dist = 0;
    const poly = try zrecast.PolyMesh.bake(config, fixtureMesh(), null, null, &failure);
    defer poly.deinit();
    const info = try poly.info(&failure);
    try std.testing.expect(info.poly_count > 0);
    try std.testing.expectEqual(info.poly_count, info.detail_mesh_count);
    // Each polygon of n corners is n - 2 triangles over those corners.
    const stride: usize = @intCast(2 * info.verts_per_poly);
    const polys = try std.testing.allocator.alloc(u16, @as(usize, @intCast(info.poly_count)) * stride);
    defer std.testing.allocator.free(polys);
    try poly.polys(0, polys, &failure);
    var corners: i32 = 0;
    for (0..@intCast(info.poly_count)) |i| for (polys[i * stride ..][0 .. stride / 2]) |corner| {
        if (corner != c.mesh_null_idx) corners += 1;
    };
    try std.testing.expectEqual(corners, info.detail_vert_count);
    try std.testing.expectEqual(corners - 2 * info.poly_count, info.detail_tri_count);
    const mesh = try zrecast.NavMesh.initFromPolyMesh(poly, null, &failure);
    defer mesh.deinit();
    try std.testing.expect(mesh.polyCount() > 0);
}

test "a detail mesh is not built where the field has no ground" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const ground = try dumpField(12);
    defer ground.deinit();
    const field = try zrecast.CompactHeightfield.init(null, 2, 1, ground, &failure);
    defer field.deinit();
    try field.buildRegions(null, .monotone, 0, 0, 0, &failure);
    const contours = try zrecast.ContourSet.init(null, field, 1.3, 12, .{}, &failure);
    defer contours.deinit();
    const mesh = try zrecast.PolyMesh.initEmpty(&failure);
    defer mesh.deinit();
    try zrecast.polyMeshBuild(null, contours, 6, mesh, &failure);
    // As wide, and with nothing in it but one cell's ground.
    const bare = try zrecast.Heightfield.init(null, 12, 12, .{ 0, 0, 0 }, .{ 3.6, 8, 3.6 }, 0.3, 0.2, &failure);
    defer bare.deinit();
    try bare.addSpan(null, 6, 6, 0, 2, zrecast.area_walkable, 1, &failure);
    const other = try zrecast.CompactHeightfield.init(null, 2, 1, bare, &failure);
    defer other.deinit();
    try expectRefusal(error.BakeFailed, &failure, zrecast.polyMeshBuildDetail(null, mesh, other, 1, 1, &failure));
    // The mesh is as it was, and can be given the detail of its own field.
    try std.testing.expectEqual(0, (try mesh.info(&failure)).detail_mesh_count);
    try zrecast.polyMeshBuildDetail(null, mesh, field, 1, 1, &failure);
    try std.testing.expect((try mesh.info(&failure)).detail_mesh_count > 0);
}

test "a mesh stage that fails leaves its half as empty as it was" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const ground = try dumpField(12);
    defer ground.deinit();
    const field = try zrecast.CompactHeightfield.init(null, 2, 1, ground, &failure);
    defer field.deinit();
    try field.buildRegions(null, .monotone, 0, 0, 0, &failure);
    const contours = try zrecast.ContourSet.init(null, field, 1.3, 12, .{}, &failure);
    defer contours.deinit();
    const built = try zrecast.PolyMesh.initEmpty(&failure);
    defer built.deinit();
    const other = try zrecast.PolyMesh.initEmpty(&failure);
    defer other.deinit();

    // Not the detail's own stage: a vector of upstream's that is refused is
    // written through all the same (docs/design.md, `rcVectorBase`).
    const Stage = enum { build, copy, merge };
    for ([_]Stage{ .build, .copy, .merge }) |stage| {
        errdefer std.debug.print("{t}\n", .{stage});
        const mesh = switch (stage) {
            .build => built,
            .copy => other,
            .merge => try zrecast.PolyMesh.initEmpty(&failure),
        };
        defer if (stage == .merge) mesh.deinit();
        // Each allocation in turn is refused, on the one mesh.
        var refused: usize = 0;
        while (true) : (refused += 1) {
            var failing: std.testing.FailingAllocator = .init(gpa, .{ .fail_index = refused });
            zrecast.setAllocator(failing.allocator());
            const result = switch (stage) {
                .build => zrecast.polyMeshBuild(null, contours, 6, mesh, &failure),
                .copy => zrecast.polyMeshCopy(null, built, mesh, &failure),
                .merge => zrecast.polyMeshMerge(null, &.{built}, mesh, &failure),
            };
            zrecast.setAllocator(gpa);
            const info = try mesh.info(&failure);
            if (!failing.has_induced_failure) {
                try result;
                try std.testing.expect(info.poly_count > 0);
                break;
            }
            errdefer std.debug.print("allocation {d} refused\n", .{refused});
            if (result) |_| return error.TestUnexpectedResult else |refusal| try std.testing.expect(refusal == error.OutOfMemory or refusal == error.BakeFailed);
            failure.reset();
            try std.testing.expectEqual(0, info.poly_count);
            try std.testing.expectEqual(0, info.detail_mesh_count);
            try std.testing.expectEqual(0, info.detail_vert_count);
        }
        try std.testing.expect(refused >= 3);
        if (stage == .build) {
            try zrecast.polyMeshBuildDetail(null, built, field, 1, 1, &failure);
            try built.setAgentDims(2, 0.6, 0.9, &failure);
        }
    }
}

test "a corridor takes a path as long as its room" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const world = try World.init();
    defer world.deinit();
    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const path: [@intCast(c.path_corridor_min_path)]zrecast.PolyRef = @splat(near.ref.?);
    const corridor = try zrecast.PathCorridor.init(path.len, &failure);
    defer corridor.deinit();
    try corridor.reset(near.ref, near.point, &failure);
    try corridor.setCorridor(near.point, &path, &failure);
    try std.testing.expectEqual(path.len, @as(usize, @intCast((try corridor.info(&failure)).path_count)));
    try expectRefusal(error.InvalidArgument, &failure, corridor.setCorridor(near.point, &(path ++ path), &failure));
}

test "a corridor that was put nowhere is not moved or looked along" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const world = try World.init();
    defer world.deinit();
    const near = try world.query.findNearestPoly(fixture.start, search_extents, world.filter, &failure);
    const corridor = try zrecast.PathCorridor.init(64, &failure);
    defer corridor.deinit();
    for ([_]bool{ false, true }) |has_path| {
        if (has_path) try corridor.setCorridor(near.point, &.{near.ref.?}, &failure);
        const bad = error.InvalidArgument;
        const f = &failure;
        var corners: [4]zrecast.CrowdCorner = undefined;
        try expectRefusal(bad, f, corridor.findCorners(world.query, world.filter, &corners, f));
        try expectRefusal(bad, f, corridor.optimizeVisibility(near.point, 10, world.query, world.filter, f));
        try expectRefusal(bad, f, corridor.optimizeTopology(world.query, world.filter, f));
        try expectRefusal(bad, f, corridor.movePosition(near.point, world.query, world.filter, f));
        try expectRefusal(bad, f, corridor.moveTargetPosition(near.point, world.query, world.filter, f));
        try std.testing.expectEqual([3]f32{ 0, 0, 0 }, (try corridor.info(f)).position);
    }
    try corridor.reset(near.ref.?, near.point, &failure);
    try std.testing.expect(try corridor.movePosition(near.point, world.query, world.filter, &failure));
}

test "a detail mesh is not built from a field smaller than the mesh" {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    const wide = try dumpField(12);
    defer wide.deinit();
    const small = try dumpField(6);
    defer small.deinit();
    const field = try zrecast.CompactHeightfield.init(null, 2, 1, wide, &failure);
    defer field.deinit();
    try field.buildRegions(null, .monotone, 0, 0, 0, &failure);
    const other = try zrecast.CompactHeightfield.init(null, 2, 1, small, &failure);
    defer other.deinit();
    const contours = try zrecast.ContourSet.init(null, field, 1.3, 12, .{}, &failure);
    defer contours.deinit();
    const mesh = try zrecast.PolyMesh.initEmpty(&failure);
    defer mesh.deinit();
    try zrecast.polyMeshBuild(null, contours, 6, mesh, &failure);
    try expectRefusal(error.InvalidArgument, &failure, zrecast.polyMeshBuildDetail(null, mesh, other, 1, 1, &failure));
    // Samples closer than the cells they are of are as many as is asked for.
    try expectRefusal(error.InvalidArgument, &failure, zrecast.polyMeshBuildDetail(null, mesh, field, 0.0001, 1, &failure));
    try zrecast.polyMeshBuildDetail(null, mesh, field, 1, 1, &failure);
}

test "a volume that reaches far past the field covers it" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const field = try dumpField(12);
    defer field.deinit();
    const compact = try zrecast.CompactHeightfield.init(null, 2, 1, field, &failure);
    defer compact.deinit();
    const areas = try gpa.alloc(u8, @intCast((try compact.info(&failure)).span_count));
    defer gpa.free(areas);

    // The sides in xz a volume's edge and a cylinder's radius, and the height
    // from as far below to as far above.
    for ([_]f32{ 1e17, 1e18 }) |far| {
        const corners = [_]f32{ -far, 0, -far, -far, 0, far, far, 0, far, far, 0, -far };
        const volumes = [_]zrecast.AreaVolume{
            zrecast.boxVolume(5, -far, far, .{ -far, -far }, .{ far, far }),
            try zrecast.convexVolume(6, -far, far, &corners, &failure),
            zrecast.cylinderVolume(7, -far, far, .{ 0, 0 }, far),
            // Beside it on one axis, and above it, they cover nothing.
            zrecast.boxVolume(8, -far, far, .{ far / 2, -far }, .{ far, far }),
            zrecast.boxVolume(9, far / 2, far, .{ -far, -far }, .{ far, far }),
            zrecast.boxVolume(10, -far, -far / 2, .{ -far, -far }, .{ far, far }),
        };
        for (volumes, [_]u8{ 5, 6, 7, 7, 7, 7 }) |volume, expected| {
            try compact.markAreas(null, .{ .volumes = &.{volume} }, &failure);
            try compact.areas(0, areas, &failure);
            for (areas) |area| try std.testing.expectEqual(expected, area);
        }
        // Half of it: what is on the field's far side of the edge keeps its own.
        try compact.markAreas(null, .{ .volumes = &.{zrecast.boxVolume(11, -far, far, .{ 6 * 0.3, -far }, .{ far, far })} }, &failure);
        try compact.areas(0, areas, &failure);
        const marked = std.mem.countScalar(u8, areas, 11);
        try std.testing.expect(marked > 0 and marked < areas.len);
        try compact.markAreas(null, .{ .volumes = &.{volumes[2]} }, &failure);
    }
}

/// A stream that answers `allowed` transfers and refuses the next, counting
/// what it is asked after that.
const CutStream = struct {
    memory: *MemoryStream,
    allowed: usize,
    refused: usize = 0,

    pub fn isWriting(self: *CutStream) bool {
        return self.memory.isWriting();
    }

    pub fn isReading(self: *CutStream) bool {
        return self.memory.isReading();
    }

    fn admits(self: *CutStream) bool {
        if (self.allowed == 0) {
            self.refused += 1;
            return false;
        }
        self.allowed -= 1;
        return true;
    }

    pub fn write(self: *CutStream, data: []const u8) bool {
        return self.admits() and self.memory.write(data);
    }

    pub fn read(self: *CutStream, out: []u8) bool {
        return self.admits() and self.memory.read(out);
    }
};

test "a stream that refuses any write of a dump fails the dump" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const stages = try DrawStages.init(gpa);
    defer stages.deinit();

    inline for (.{ zrecast.dumpPolyMeshToObj, zrecast.dumpPolyMeshDetailToObj, zrecast.dumpContourSet, zrecast.dumpCompactHeightfield }, .{ stages.mesh, stages.mesh, stages.contours, stages.compact }) |dump, built| {
        var allowed: usize = 0;
        const writes = while (true) : (allowed += 1) {
            var memory = MemoryStream.init(gpa, true);
            defer memory.deinit();
            var stream: CutStream = .{ .memory = &memory, .allowed = allowed };
            dump(built, zrecast.FileIo.of(&stream), &failure) catch |e| {
                try std.testing.expectEqual(error.QueryFailed, e);
                // The write refused is the last one asked for.
                try std.testing.expectEqual(@as(usize, 1), stream.refused);
                failure.reset();
                continue;
            };
            try std.testing.expectEqual(@as(usize, 0), stream.refused);
            break allowed;
        };
        try std.testing.expect(writes > 1);
    }
}

test "a dump cut anywhere is refused, and nothing of it handed back" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const seeds = try DumpSeeds.init();
    defer seeds.deinit();

    inline for (.{ zrecast.readContourSet, zrecast.readCompactHeightfield }, .{ seeds.contours, seeds.field }) |read, dump| {
        // After every byte the stream could end at.
        for (0..dump.len) |end| {
            var memory = MemoryStream.init(gpa, true);
            defer memory.deinit();
            try std.testing.expect(memory.write(dump[0..end]));
            memory.rewind();
            try expectRefusal(error.BadFormat, &failure, read(zrecast.FileIo.of(&memory), &failure));
        }
        // And at every read, by a stream that holds the bytes and stops.
        var allowed: usize = 0;
        while (true) : (allowed += 1) {
            var memory = MemoryStream.init(gpa, true);
            defer memory.deinit();
            try std.testing.expect(memory.write(dump));
            memory.rewind();
            var stream: CutStream = .{ .memory = &memory, .allowed = allowed };
            const whole = read(zrecast.FileIo.of(&stream), &failure) catch |e| {
                try std.testing.expectEqual(error.BadFormat, e);
                try std.testing.expectEqual(@as(usize, 1), stream.refused);
                failure.reset();
                continue;
            };
            whole.deinit();
            break;
        }
        try std.testing.expect(allowed > 4);
    }
}

test "a field whose cells share a span is refused" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const seeds = try DumpSeeds.init();
    defer seeds.deinit();
    // One pair of cells on a span, and every cell of the field on one.
    for ([_]bool{ false, true }) |all| {
        var stream = MemoryStream.init(gpa, true);
        defer stream.deinit();
        try std.testing.expect(stream.write(seeds.shared));
        const cells = stream.bytes.items[DumpSeeds.cells_at..][0 .. 12 * 12 * 4];
        if (all) for (0..12 * 12) |i| @memcpy(cells[i * 4 ..][0..4], seeds.shared[DumpSeeds.cells_at..][0..4]);
        stream.rewind();
        try expectRefusal(error.BadFormat, &failure, zrecast.readCompactHeightfield(zrecast.FileIo.of(&stream), &failure));
    }
}

test "a dump read out of memory gives everything back" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    const seeds = try DumpSeeds.init();
    defer seeds.deinit();
    defer zrecast.resetAllocator();

    inline for (.{ zrecast.readContourSet, zrecast.readCompactHeightfield }, .{ seeds.contours, seeds.field }) |read, dump| {
        var fail_index: usize = 0;
        while (true) : (fail_index += 1) {
            var memory = MemoryStream.init(gpa, true);
            defer memory.deinit();
            try std.testing.expect(memory.write(dump));
            memory.rewind();
            var failing = std.testing.FailingAllocator.init(gpa, .{ .fail_index = fail_index });
            zrecast.setAllocator(failing.allocator());
            const whole = read(zrecast.FileIo.of(&memory), &failure) catch |e| {
                try std.testing.expectEqual(error.OutOfMemory, e);
                failure.reset();
                continue;
            };
            whole.deinit();
            break;
        }
        try std.testing.expect(fail_index > 4);
    }
}

test "a field split into nothing but a border survives a dump and a read" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const field = try dumpField(6);
    defer field.deinit();
    const compact = try zrecast.CompactHeightfield.init(null, 2, 1, field, &failure);
    defer compact.deinit();
    try compact.buildDistanceField(null, &failure);
    try compact.buildRegions(null, .monotone, 3, 0, 0, &failure);
    const info = try compact.info(&failure);
    const spans = try gpa.alloc(zrecast.CompactSpan, @intCast(info.span_count));
    defer gpa.free(spans);
    try compact.spans(0, spans, &failure);
    try std.testing.expect(spans[0].reg != 0);
    try compact.setSpans(0, spans, &failure);
    // A region's number there would put its contour before the grid's corner.
    var astray = spans[0];
    astray.reg = 1;
    try expectRefusal(error.InvalidArgument, &failure, compact.setSpans(0, &.{astray}, &failure));

    var stream = MemoryStream.init(gpa, true);
    defer stream.deinit();
    try zrecast.dumpCompactHeightfield(compact, zrecast.FileIo.of(&stream), &failure);
    stream.rewind();
    const back = try zrecast.readCompactHeightfield(zrecast.FileIo.of(&stream), &failure);
    defer back.deinit();
    try std.testing.expectEqual(info, try back.info(&failure));

    // It has no contour, and a set of none is dumped and read as one.
    const none = try zrecast.ContourSet.init(null, back, 1.3, 12, .{}, &failure);
    defer none.deinit();
    var empty = MemoryStream.init(gpa, true);
    defer empty.deinit();
    try zrecast.dumpContourSet(none, zrecast.FileIo.of(&empty), &failure);
    empty.rewind();
    const still_none = try zrecast.readContourSet(zrecast.FileIo.of(&empty), &failure);
    defer still_none.deinit();
    try std.testing.expectEqual(@as(i32, 0), @as(i32, @intCast((try still_none.info(&failure)).contour_count)));
}

/// A square of ground `side` cells wide at uneven heights, some of it missing.
fn dumpField(side: i32) !zrecast.Heightfield {
    var failure: zrecast.Failure = .{};
    const extent = @as(f32, @floatFromInt(side)) * 0.3;
    const field = try zrecast.Heightfield.init(null, side, side, .{ 0, 0, 0 }, .{ extent, 8, extent }, 0.3, 0.2, &failure);
    errdefer field.deinit();
    for (0..@intCast(side)) |z| for (0..@intCast(side)) |x| {
        if (side > 6 and x % 5 == 4 and z % 4 == 3) continue;
        const top: u16 = @intCast(2 + (x + z) % 2);
        try field.addSpan(null, @intCast(x), @intCast(z), 0, top, zrecast.area_walkable, 1, &failure);
        if (side > 6 and x > 8) try field.addSpan(null, @intCast(x), @intCast(z), 12, 14, zrecast.area_walkable, 1, &failure);
    };
    return field;
}

/// A field's dump and that of the contours traced from it, for the dump
/// property.
const DumpSeeds = struct {
    field: []const u8,
    /// The field's, with its second cell given the first one's spans.
    shared: []const u8,
    contours: []const u8,

    /// Where a field's cells start in its dump, a u32 each.
    const cells_at = 72;

    fn init() !DumpSeeds {
        var failure: zrecast.Failure = .{};
        const gpa = std.testing.allocator;
        zrecast.setAllocator(gpa);
        defer zrecast.resetAllocator();
        const field = try dumpField(12);
        defer field.deinit();
        const compact = try zrecast.CompactHeightfield.init(null, 2, 1, field, &failure);
        defer compact.deinit();
        try compact.buildDistanceField(null, &failure);
        try compact.buildRegions(null, .watershed, 0, 0, 0, &failure);
        const contours = try zrecast.ContourSet.init(null, compact, 1.3, 12, .{}, &failure);
        defer contours.deinit();
        if ((try contours.info(&failure)).contour_count == 0) return error.NoContours;

        var stream = MemoryStream.init(gpa, true);
        defer stream.deinit();
        try zrecast.dumpCompactHeightfield(compact, zrecast.FileIo.of(&stream), &failure);
        const kept = try keep(stream.bytes.items);
        errdefer release(kept);
        const cells = stream.bytes.items[cells_at..];
        @memcpy(cells[4..8], cells[0..4]);
        const shared = try keep(stream.bytes.items);
        errdefer release(shared);
        stream.bytes.clearRetainingCapacity();
        try zrecast.dumpContourSet(contours, zrecast.FileIo.of(&stream), &failure);
        return .{ .field = kept, .shared = shared, .contours = try keep(stream.bytes.items) };
    }

    fn deinit(seeds: DumpSeeds) void {
        release(seeds.field);
        release(seeds.shared);
        release(seeds.contours);
    }
};

/// A case's bytes as a stream to read.
fn dumpStream(case: *shakedown.Case, seeds: []const []const u8) !MemoryStream {
    var stream = MemoryStream.init(case.gpa, true);
    errdefer stream.deinit();
    try stream.bytes.appendSlice(case.gpa, try caseBytes(case, seeds));
    stream.rewind();
    return stream;
}

const ReadCount = struct { seeds: DumpSeeds, loaded: u32 = 0 };

/// Any bytes as a compact heightfield's dump: refused, or a field every later
/// stage takes.
fn anyFieldDump(count: *ReadCount, case: *shakedown.Case) !void {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var stream = try dumpStream(case, &.{ count.seeds.field, count.seeds.shared });
    defer stream.deinit();
    const field = zrecast.readCompactHeightfield(zrecast.FileIo.of(&stream), &failure) catch |e| {
        try std.testing.expectEqual(error.BadFormat, e);
        return;
    };
    defer field.deinit();
    count.loaded += 1;

    // A refusal is an accepted answer to every stage; the sanitizer and the
    // leak check are what would object.
    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);
    try draw.compactHeightfieldSolid(field, &failure);
    try draw.compactHeightfieldRegions(field, &failure);
    contourAndMesh(field);
    field.erode(null, 1, &failure) catch return;
    field.medianFilter(null, &failure) catch return;
    field.buildDistanceField(null, &failure) catch return;
    field.buildRegions(null, shakedown.gen.enumValue(case.source, zrecast.Partition), shakedown.gen.intRange(case.source, i32, 0, 3), 0, 4, &failure) catch return;
    contourAndMesh(field);
}

fn contourAndMesh(field: zrecast.CompactHeightfield) void {
    var failure: zrecast.Failure = .{};
    if (zrecast.HeightfieldLayerSet.init(null, field, 0, 2, &failure)) |layers| layers.deinit() else |_| {}
    const contours = zrecast.ContourSet.init(null, field, 1.3, 12, .{}, &failure) catch return;
    defer contours.deinit();
    const mesh = zrecast.PolyMesh.initEmpty(&failure) catch return;
    defer mesh.deinit();
    zrecast.polyMeshBuild(null, contours, 6, mesh, &failure) catch return;
    zrecast.polyMeshBuildDetail(null, mesh, field, 1, 1, &failure) catch return;
}

/// Any bytes as a contour set's dump: refused, or a set that draws and is made
/// into polygons.
fn anyContourDump(count: *ReadCount, case: *shakedown.Case) !void {
    var failure: zrecast.Failure = .{};
    zrecast.setAllocator(std.testing.allocator);
    defer zrecast.resetAllocator();
    var stream = try dumpStream(case, &.{count.seeds.contours});
    defer stream.deinit();
    const contours = zrecast.readContourSet(zrecast.FileIo.of(&stream), &failure) catch |e| {
        try std.testing.expectEqual(error.BadFormat, e);
        return;
    };
    defer contours.deinit();
    count.loaded += 1;
    var recorder = DrawRecorder{};
    const draw = zrecast.DebugDraw.of(&recorder);
    try draw.contours(contours, 1, &failure);
    try draw.rawContours(contours, 1, &failure);
    try draw.regionConnections(contours, 1, &failure);
    const mesh = try zrecast.PolyMesh.initEmpty(&failure);
    defer mesh.deinit();
    zrecast.polyMeshBuild(null, contours, 6, mesh, &failure) catch return;
}

test "any bytes read as a compact heightfield are refused, or build on" {
    var count: ReadCount = .{ .seeds = try DumpSeeds.init() };
    defer count.seeds.deinit();
    try shakedown.check(std.testing.allocator, &count, anyFieldDump, .{ .cases = 2000 });
    try std.testing.expect(builtin.fuzz or count.loaded > 100);
}

test "any bytes read as a contour set are refused, or build on" {
    var count: ReadCount = .{ .seeds = try DumpSeeds.init() };
    defer count.seeds.deinit();
    try shakedown.check(std.testing.allocator, &count, anyContourDump, .{ .cases = 2000 });
    try std.testing.expect(builtin.fuzz or count.loaded > 100);
}

test "a colour's channel is held to 0..1" {
    try std.testing.expectEqual(zrecast.rgba(127, 0, 255, 255), zrecast.rgbaFloat(0.5, -3, 1e30, std.math.inf(f32)));
    try std.testing.expectEqual(zrecast.rgba(0, 255, 0, 0), zrecast.rgbaFloat(std.math.nan(f32), 1, -std.math.inf(f32), 0));
}

test "a dump refuses a stream with a hook missing" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();

    const poly = try bakeFixture(null);
    defer poly.deinit();

    var stream = MemoryStream.init(gpa, true);
    defer stream.deinit();
    const complete = zrecast.FileIo.of(&stream);
    inline for (.{ "is_writing", "is_reading", "write", "read" }) |field| {
        var holed = complete;
        @field(holed, field) = null;
        try expectRefusal(
            zrecast.Error.InvalidArgument,
            &failure,
            zrecast.dumpPolyMeshToObj(poly, holed, &failure),
        );
    }
    try std.testing.expectEqual(@as(usize, 0), stream.bytes.items.len);
}

test "build times reach a context's log hook" {
    var failure: zrecast.Failure = .{};
    const Timings = struct {
        var lines: u32 = 0;
        var total_seen: bool = false;

        fn log(user: ?*anyopaque, category: zrecast.LogCategory, text: [*]const u8, len: i32) callconv(.c) void {
            _ = user;
            _ = category;
            lines += 1;
            const message = text[0..@intCast(len)];
            if (std.mem.find(u8, message, "TOTAL") != null) total_seen = true;
        }

        fn accumulatedTime(user: ?*anyopaque, label: zrecast.TimerLabel) callconv(.c) i32 {
            _ = user;
            _ = label;
            return 1000;
        }
    };

    Timings.lines = 0;
    Timings.total_seen = false;

    const context = zrecast.BuildContext{
        .log = Timings.log,
        .accumulated_time = Timings.accumulatedTime,
        .log_enabled = true,
        .timers_enabled = true,
    };
    try zrecast.logBuildTimes(&context, 100000, &failure);

    // A heading, twenty-five phases and a total.
    try std.testing.expectEqual(@as(u32, 27), Timings.lines);
    try std.testing.expect(Timings.total_seen);

    // A context with logging off still formats every line, then discards it.
    Timings.lines = 0;
    var quiet = context;
    quiet.log_enabled = false;
    try zrecast.logBuildTimes(&quiet, 100000, &failure);
    try std.testing.expectEqual(@as(u32, 0), Timings.lines);

    // A zero total is a division upstream performs before anything else.
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.logBuildTimes(&context, 0, &failure),
    );
    try expectRefusal(
        zrecast.Error.InvalidArgument,
        &failure,
        zrecast.logBuildTimes(null, -1, &failure),
    );
}

/// The calls of the C boundary that write an array of the caller's and are
/// given another, by name; a test below holds the list whole.
const ArrayCall = enum {
    zrcPolyMeshBake,
    zrcPolyMeshBakeTile,
    zrcMarkWalkableTriangles,
    zrcClearUnwalkableTriangles,
    zrcDistancePointToPolyEdges,
    zrcRandomPointInConvexPoly,
    zrcOffsetPoly,
    zrcFindStraightPath,
    zrcSlicedFindPathFinalizePartial,
    zrcFindPolysAroundCircle,
    zrcFindPolysAroundShape,
    zrcFindLocalNeighbourhood,
    zrcPolyWallSegments,
    zrcMergeCorridorStartMoved,
    zrcMergeCorridorEndMoved,
    zrcMergeCorridorStartShortcut,
};

/// Makes one of those calls with each array where it is told to put it.
const ArrayCaller = struct {
    world: World,
    ends: Endpoints,
    path: []const zrecast.PolyRef,

    const max = 6;
    const room = 16;
    const Place = [*]align(8) u8;
    const square = [12]f32{ -9, 0, -9, -9, 0, -7, -7, 0, -7, -7, 0, -9 };
    const flags: [c.max_areas]u16 = @splat(0);

    /// The bytes of each array, the ones the call writes first.
    const Arrays = struct { written: usize, bytes: []const usize };

    fn arrays(self: ArrayCaller, call: ArrayCall, out: *[max]usize) Arrays {
        const verts = fixture.vert_count * 12;
        const tris = fixture.tri_count * 12;
        const refs = room * @sizeOf(zrecast.PolyRef);
        const path = self.path.len * @sizeOf(zrecast.PolyRef);
        const found: struct { usize, [max]usize, usize } = switch (call) {
            .zrcPolyMeshBake, .zrcPolyMeshBakeTile => .{ 1, .{ 64, verts, tris, @sizeOf(c.AreaVolume), @sizeOf(@TypeOf(square)), @sizeOf(@TypeOf(flags)) }, 6 },
            .zrcMarkWalkableTriangles, .zrcClearUnwalkableTriangles => .{ 1, .{ fixture.tri_count, verts, tris, 0, 0, 0 }, 3 },
            .zrcDistancePointToPolyEdges => .{ 2, .{ 16, 16, 48, 0, 0, 0 }, 3 },
            .zrcRandomPointInConvexPoly => .{ 1, .{ 16, 48, 0, 0, 0, 0 }, 2 },
            .zrcOffsetPoly => .{ 1, .{ room * 12, 48, 0, 0, 0, 0 }, 2 },
            .zrcFindStraightPath => .{ 3, .{ room * 12, room, refs, path, 0, 0 }, 4 },
            .zrcSlicedFindPathFinalizePartial => .{ 1, .{ refs, path, 0, 0, 0, 0 }, 2 },
            .zrcFindPolysAroundCircle => .{ 3, .{ refs, refs, room * 4, 0, 0, 0 }, 3 },
            .zrcFindPolysAroundShape => .{ 3, .{ refs, refs, room * 4, 48, 0, 0 }, 4 },
            .zrcFindLocalNeighbourhood => .{ 2, .{ refs, refs, 0, 0, 0, 0 }, 2 },
            .zrcPolyWallSegments => .{ 2, .{ room * 24, refs, 0, 0, 0, 0 }, 2 },
            .zrcMergeCorridorStartMoved, .zrcMergeCorridorEndMoved, .zrcMergeCorridorStartShortcut => .{ 1, .{ refs, path, 0, 0, 0, 0 }, 2 },
        };
        out.* = found[1];
        return .{ .written = found[0], .bytes = out[0..found[2]] };
    }

    fn put(comptime T: type, at: Place, items: []const T) [*]T {
        const to: [*]T = @ptrCast(@alignCast(at)); // safe: a place is aligned to eight bytes
        @memcpy(to, items);
        return to;
    }

    fn ok(result: c.Result) !void {
        return switch (result) {
            .ok => {},
            .invalid_argument => error.Refused,
            else => error.Unexpected,
        };
    }

    fn run(self: ArrayCaller, call: ArrayCall, at: [max]Place) !void {
        var failure: zrecast.Failure = .{};
        const query = self.world.query.handle;
        const filter = self.world.filter.handle;
        const start = self.ends.start.ref.?; // safe: `Endpoints.find` found both
        const here = self.ends.start.point;
        const there = self.ends.goal.point;
        const n: i32 = @intCast(self.path.len);
        var count: i32 = 0;
        var bit: c.Bool = c.c_false;
        switch (call) {
            .zrcPolyMeshBake, .zrcPolyMeshBakeTile => {
                const geometry = fixtureMesh();
                var volume = std.mem.zeroes(c.AreaVolume);
                volume.area = c.area_walkable;
                volume.y_max = 1;
                volume.verts = @ptrCast(@alignCast(at[4])); // safe: a place is aligned to eight bytes
                volume.vert_count = 4;
                const mesh: c.TriMesh = .{
                    .verts = put(f32, at[1], geometry.verts),
                    .vert_count = fixture.vert_count,
                    .tris = put(i32, at[2], geometry.tris),
                    .tri_count = fixture.tri_count,
                };
                const authoring: c.AreaAuthoring = .{
                    .volumes = put(c.AreaVolume, at[3], &.{volume}),
                    .volume_count = 1,
                    .area_flags = put(u16, at[5], &flags)[0..c.max_areas],
                };
                _ = put(f32, at[4], &square);
                var log: c.BakeLog = .{ .buffer = at[0], .capacity = 64 };
                if (call == .zrcPolyMeshBake) {
                    var baked: *c.PolyMesh = undefined;
                    try ok(c.zrcPolyMeshBake(&zrecast.defaultConfig(), &mesh, &authoring, &log, &baked));
                    c.zrcPolyMeshDestroy(baked);
                } else {
                    const grid = try zrecast.tileGrid(tiledConfig(), geometry, &failure);
                    var baked: ?*c.PolyMesh = null;
                    try ok(c.zrcPolyMeshBakeTile(&tiledConfig(), &mesh, &grid, 0, 0, &authoring, &log, &baked));
                    c.zrcPolyMeshDestroy(baked);
                }
            },
            .zrcMarkWalkableTriangles, .zrcClearUnwalkableTriangles => {
                const geometry = fixtureMesh();
                const mesh: c.TriMesh = .{
                    .verts = put(f32, at[1], geometry.verts),
                    .vert_count = fixture.vert_count,
                    .tris = put(i32, at[2], geometry.tris),
                    .tri_count = fixture.tri_count,
                };
                try ok(if (call == .zrcMarkWalkableTriangles)
                    c.zrcMarkWalkableTriangles(null, 45, &mesh, at[0])
                else
                    c.zrcClearUnwalkableTriangles(null, 45, &mesh, at[0]));
            },
            .zrcDistancePointToPolyEdges => try ok(c.zrcDistancePointToPolyEdges(&here, put(f32, at[2], &square), 4, @ptrCast(at[0]), @ptrCast(at[1]), &bit)),
            .zrcRandomPointInConvexPoly => {
                var point: [3]f32 = undefined;
                try ok(c.zrcRandomPointInConvexPoly(put(f32, at[1], &square), 4, @ptrCast(at[0]), 4, 0.5, 0.5, &point));
            },
            .zrcOffsetPoly => try ok(c.zrcOffsetPoly(put(f32, at[1], &square), 4, 0.5, @ptrCast(at[0]), room, &count)),
            .zrcFindStraightPath => try ok(c.zrcFindStraightPath(query, &here, &there, put(zrecast.PolyRef, at[3], self.path), n, 0, @ptrCast(at[0]), room, at[1], room, @ptrCast(at[2]), room, &count, null)),
            .zrcSlicedFindPathFinalizePartial => {
                try self.world.query.slicedFindPathInit(start, self.ends.goal.ref.?, here, there, self.world.filter, .{}, &failure);
                while ((try self.world.query.slicedFindPathUpdate(64, &failure)).in_progress) {}
                try ok(c.zrcSlicedFindPathFinalizePartial(query, put(zrecast.PolyRef, at[1], self.path), n, @ptrCast(at[0]), room, &count, null));
                const path: [*]const zrecast.PolyRef = @ptrCast(at[0]);
                try std.testing.expectEqualSlices(zrecast.PolyRef, self.path, path[0..@intCast(count)]);
            },
            .zrcFindPolysAroundCircle => try ok(c.zrcFindPolysAroundCircle(query, start, &here, 4, filter, @ptrCast(at[0]), @ptrCast(at[1]), @ptrCast(at[2]), room, &count, null)),
            .zrcFindPolysAroundShape => try ok(c.zrcFindPolysAroundShape(query, start, put(f32, at[3], &square), 4, filter, @ptrCast(at[0]), @ptrCast(at[1]), @ptrCast(at[2]), room, &count, null)),
            .zrcFindLocalNeighbourhood => try ok(c.zrcFindLocalNeighbourhood(query, start, &here, 1, filter, @ptrCast(at[0]), @ptrCast(at[1]), room, &count, null)),
            .zrcPolyWallSegments => try ok(c.zrcPolyWallSegments(query, start, filter, @ptrCast(at[0]), @ptrCast(at[1]), room, &count, null)),
            inline .zrcMergeCorridorStartMoved, .zrcMergeCorridorEndMoved, .zrcMergeCorridorStartShortcut => |merge| {
                const path = put(zrecast.PolyRef, at[0], self.path);
                try ok(@field(c, @tagName(merge))(path, n, room, put(zrecast.PolyRef, at[1], self.path), n, &count));
            },
        }
    }
};

test "an array a call writes shares no byte with another it is given" {
    var failure: zrecast.Failure = .{};
    const gpa = std.testing.allocator;
    zrecast.setAllocator(gpa);
    defer zrecast.resetAllocator();
    const world = try World.init();
    defer world.deinit();
    const ends = try Endpoints.find(world);
    var refs: [ArrayCaller.room]zrecast.PolyRef = undefined;
    const found = try world.query.findPath(ends.start.ref.?, ends.goal.ref.?, ends.start.point, ends.goal.point, world.filter, &refs, &failure);
    try std.testing.expect(found.len > 1);
    const caller: ArrayCaller = .{ .world = world, .ends = ends, .path = refs[0..found.len] };

    const memory = try gpa.alignedAlloc(u8, .@"8", 1024 * ArrayCaller.max);
    defer gpa.free(memory);
    for (std.enums.values(ArrayCall)) |call| {
        errdefer std.debug.print("{t}\n", .{call});
        var sizes: [ArrayCaller.max]usize = undefined;
        const arrays = caller.arrays(call, &sizes);
        // End to end, which is no overlap.
        var at: [ArrayCaller.max]ArrayCaller.Place = @splat(memory.ptr);
        var next: usize = 0;
        for (arrays.bytes, at[0..arrays.bytes.len]) |bytes, *place| {
            place.* = @alignCast(memory.ptr + next);
            next += std.mem.alignForward(usize, bytes, 8);
        }
        try caller.run(call, at);
        for (0..arrays.written) |i| for (i + 1..arrays.bytes.len) |j| for ([_]usize{ arrays.bytes[j] / 2, 8, 0 }) |before| {
            for (&at, 0..) |*place, k| place.* = @alignCast(memory.ptr + 1024 * k + 512);
            at[j] = @alignCast(at[i] - std.mem.alignBackward(usize, before, 8));
            errdefer std.debug.print("array {d} from {d} bytes before array {d}\n", .{ j, before, i });
            // Upstream reads the whole of the path it is given before it
            // writes any of the one it answers with.
            if (call == .zrcSlicedFindPathFinalizePartial) {
                try caller.run(call, at);
            } else try std.testing.expectError(error.Refused, caller.run(call, at));
        };
    }
}

test "every call that writes one of several arrays is held to them being apart" {
    @setEvalBranchQuota(100_000);
    comptime var calls: usize = 0;
    inline for (@typeInfo(c).@"struct".decl_names) |name| {
        const Decl = @TypeOf(@field(c, name));
        if (@typeInfo(Decl) != .@"fn") continue;
        comptime var written: usize = 0;
        comptime var read: usize = 0;
        comptime var logs = false;
        inline for (@typeInfo(Decl).@"fn".param_types) |Param| {
            const Given = switch (@typeInfo(Param orelse continue)) {
                .optional => |o| o.child,
                else => Param.?,
            };
            if (Given == *c.BakeLog) logs = true;
            if (Given == *const c.TriMesh) read += 1;
            const pointer = switch (@typeInfo(Given)) {
                .pointer => |p| p,
                else => continue,
            };
            if (pointer.size != .many) continue;
            if (pointer.attrs.@"const") read += 1 else written += 1;
        }
        if (!logs and (written == 0 or written + read < 2)) continue;
        calls += 1;
        if (!@hasField(ArrayCall, name)) {
            std.debug.print("{s} writes an array and is given another: add it to ArrayCall\n", .{name});
            return error.CallNotHeld;
        }
    }
    try std.testing.expectEqual(std.enums.values(ArrayCall).len, calls);
}
