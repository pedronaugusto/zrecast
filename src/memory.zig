//! Bridges a Zig `std.mem.Allocator` onto Recast's and Detour's allocator seam.
//!
//! Both halves of upstream free with `free(ptr)` — no size, no alignment —
//! while Zig's allocator interface requires the size back. Each block is
//! allocated with a prefix, a multiple of `alignment`, whose last bytes are a
//! `Header` holding the length; the pointer handed to upstream follows it, so
//! it keeps that alignment and the base is recovered by subtracting the prefix.
//! `rcAlloc` and `dtAlloc` take no alignment, so `alignment` is one constant:
//! `ZRC_ALLOC_ALIGNMENT` from the C header, mirrored in `c.alloc_alignment` and
//! checked against the compiled library by the ABI test.
//!
//! `rcAllocSetCustom` and `dtAllocSetCustom` each take a bare pair of function
//! pointers with nowhere to thread a host pointer through, so the seam is
//! process-wide, surfaced rather than hidden behind a per-object parameter.

const std = @import("std");
const aegis = @import("aegis");
const c = @import("c.zig");
const err = @import("error.zig");
const flat = @import("flat.zig");

/// Whether this build stops on a detected bug.
const safe = @import("builtin").optimize.runtimeSafety();

/// The one alignment every block is made with. See the module comment.
const alignment: std.mem.Alignment = .fromByteUnits(c.alloc_alignment);

/// Recorded ahead of every block so `deallocate` can reconstruct the slice
/// Zig's allocator needs — and tell such a block from a pointer into the
/// middle of one.
const Header = struct {
    /// Written by `allocate`, checked by `deallocate`. A length on its own
    /// cannot say whether it was read from a header at all: the bytes ahead
    /// of a pointer into the middle of a block are payload, and payload
    /// holding a plausible length is how a heap gets corrupted quietly. The
    /// tag makes the question answerable.
    tag: usize,
    /// Total bytes taken from the backing allocator, prefix included.
    total_len: usize,
};

/// The value every `Header.tag` holds. Arbitrary — its one job is to be a
/// value payload bytes are unlikely to hold at exactly that offset — and
/// truncated so its width follows `usize` instead of assuming a pointer size.
const header_tag: usize = @truncate(@as(u64, 0x7A72_635F_6864_7200));

/// Bytes reserved before the payload: enough for the header, rounded up so the
/// payload keeps `alignment`.
const prefix_size: usize = alignment.forward(@max(@sizeOf(Header), @alignOf(Header)));

comptime {
    // The header has to fit in the prefix, and the prefix has to preserve the
    // payload's alignment. Both hold for every plausible pointer width, but
    // they are the two invariants the arithmetic below depends on.
    std.debug.assert(prefix_size >= @sizeOf(Header));
    std.debug.assert(prefix_size % c.alloc_alignment == 0);
    std.debug.assert(@backingInt(alignment) >= @backingInt(std.mem.Alignment.of(Header)));
}

fn allocate(user: ?*anyopaque, size: usize, hint: c.AllocHint) callconv(.c) ?*anyopaque {
    // The hint says how long upstream expects to keep the block. Zig's
    // allocator interface has nowhere to put it, and inventing a second arena
    // for temporaries would be a policy this package has no business setting.
    _ = hint;

    _ = user;
    const gpa = current();
    const total = (aegis.int.Checked(usize).init(prefix_size).add(size) catch return null).raw();

    const base = gpa.rawAlloc(total, alignment, @returnAddress()) orelse return null;

    const payload = base + prefix_size;
    const header: *Header = @ptrCast(@alignCast(payload - @sizeOf(Header))); // the header sits right below the payload, in a prefix that keeps it aligned
    header.* = .{ .tag = header_tag, .total_len = total };
    return @ptrCast(payload); // the payload, as the seam's untyped pointer
}

fn deallocate(user: ?*anyopaque, block: ?*anyopaque) callconv(.c) void {
    _ = user;
    const gpa = current();
    const payload: [*]u8 = @ptrCast(block orelse return); // a block is a byte pointer; its header is checked below before it is trusted

    // Only the pointer `allocate` returned can be freed. A pointer into the
    // middle of a block — a sub-slice of a serialised image, classically —
    // has payload where the header should be, so freeing on that basis would
    // hand the backing allocator a base and a length it never issued.
    const header = headerOf(payload) orelse return foreign();
    const base = payload - prefix_size;
    gpa.rawFree(base[0..header.total_len], alignment, @returnAddress());
}

/// The header `allocate` wrote ahead of `payload`, or null when the tag says
/// `payload` is not a pointer `allocate` returned.
fn headerOf(payload: [*]u8) ?*const Header {
    const header: *const Header = @ptrCast(@alignCast(payload - @sizeOf(Header))); // the header sits right below the payload, in a prefix that keeps it aligned
    return if (header.tag == header_tag) header else null;
}

/// A free of a block the bridge did not issue is the caller's bug. A safe
/// build stops on it, naming it; a fast or small build leaves the block
/// alone, so it leaks and the heap the rest of the process runs on stays
/// intact. `tests/foreign_free.zig` holds both.
fn foreign() void {
    if (safe) aegis.assert.never(foreign_free_message);
}

/// What a safe build stops with on a foreign free.
const foreign_free_message = "zrecast: a block was freed that the installed allocator did not issue (a sub-slice of one, or a block from another allocator)";

/// The allocator upstream is currently pointed at, kept alive for as long as it
/// is installed. Upstream's hook is
/// process-wide and allocates on whichever thread bakes or loads, so the
/// allocator sits behind a lock, held only to copy it out.
var installed: aegis.Guarded(std.mem.Allocator) = .init(undefined);

/// The installed allocator, read under its lock.
fn current() std.mem.Allocator {
    var held = installed.acquire();
    defer held.deinit();
    return held.value().*;
}

/// Routes every subsequent Recast and Detour allocation through `gpa`.
///
/// Process-wide. Call once during start-up, before baking or loading anything,
/// and do not swap it while handles are alive — a handle is freed through
/// whichever allocator is installed when it is destroyed.
pub fn setAllocator(gpa: std.mem.Allocator) void {
    {
        var held = installed.acquire();
        defer held.deinit();
        held.value().* = gpa;
    }
    const bridge = c.Allocator{
        .allocate = allocate,
        .deallocate = deallocate,
        .user = null, // the seam is process-wide, and so is `installed`
    };
    // The boundary refuses only a bridge missing a function, and this one
    // has both.
    err.map(c.zrcSetAllocator(&bridge)) catch aegis.assert.never("the Zig bridge has both functions");
}

/// Restores upstream's built-in malloc/free allocators.
///
/// Only safe once every handle allocated through the Zig allocator has been
/// destroyed.
pub fn resetAllocator() void {
    _ = c.zrcSetAllocator(null);
}

/// The lifetime hint an allocation carries through the seam. Passed through
/// to whichever allocator is installed; a host may use it to pick an arena,
/// or ignore it entirely.
pub const AllocHint = c.AllocHint;

/// Allocates through whatever allocator is installed — the Zig bridge above
/// if `setAllocator` was called, upstream's own malloc otherwise. `hint` is
/// upstream's own lifetime hint, passed straight through.
///
/// A host can allocate on the same seam as Recast and Detour, scratch for
/// `geom.randomPointInConvexPoly` say, and have it accounted the same way.
pub fn alloc(size: usize, hint: AllocHint, failure: *err.Failure) err.Error![]u8 {
    const p = c.zrcAlloc(size, hint) orelse return err.refuse(failure, .alloc, error.OutOfMemory);
    return flat.block(p, size);
}

/// `count` of `T` in a block from `alloc`, released with `free` as bytes.
pub fn allocItems(comptime T: type, count: usize, hint: AllocHint, failure: *err.Failure) err.Error![]T {
    comptime std.debug.assert(@alignOf(T) <= c.alloc_alignment);
    const size = (aegis.int.Checked(usize).init(count).mul(@sizeOf(T)) catch return err.refuse(failure, .alloc, error.InvalidArgument)).raw();
    const bytes = try alloc(size, hint, failure);
    const items: [*]T = @ptrCast(@alignCast(bytes.ptr)); // every block is aligned to alloc_alignment, checked against T above
    return items[0..count];
}

/// Releases a block from `alloc` back to whichever allocator is installed.
///
/// `block` must be the slice `alloc` returned, not a sub-slice: the bridge
/// finds its private header just ahead of that pointer. A pointer it did not
/// issue stops a Debug or ReleaseSafe build and leaks in ReleaseFast or
/// ReleaseSmall; upstream's own malloc, without `setAllocator`, has no guard.
pub fn free(block: []u8) void {
    c.zrcFree(block.ptr);
}

test "the bridge round-trips a range of sizes and keeps the promised alignment" {
    const gpa = std.testing.allocator;
    setAllocator(gpa);
    defer resetAllocator();

    var size: usize = 1;
    while (size <= 4096) : (size *= 3) {
        const block = allocate(null, size, .perm) orelse {
            return error.TestUnexpectedResult;
        };
        try std.testing.expect(@intFromPtr(block) % c.alloc_alignment == 0);
        // Write the payload so a too-small allocation trips the test allocator.
        const bytes: [*]u8 = @ptrCast(block);
        @memset(bytes[0..size], 0xAB);
        deallocate(null, block);
    }
}

test "the bridge tolerates a zero-size request and a null free" {
    const gpa = std.testing.allocator;
    setAllocator(gpa);
    defer resetAllocator();

    const block = allocate(null, 0, .temp) orelse {
        return error.TestUnexpectedResult;
    };
    deallocate(null, block);
    deallocate(null, null);
}

test "installing an incomplete allocator is refused" {
    // Straight at the C entry point: half a seam is worse than none, because
    // upstream would allocate through the host and free through malloc.
    const half = c.Allocator{
        .allocate = allocate,
        .deallocate = null,
        .user = null,
    };
    try std.testing.expectEqual(c.Result.invalid_argument, c.zrcSetAllocator(&half));
}

test "alloc and free round-trip through the installed allocator" {
    var failure: err.Failure = .{};
    const gpa = std.testing.allocator;
    setAllocator(gpa);
    defer resetAllocator();

    const block = try alloc(128, .perm, &failure);
    try std.testing.expectEqual(@as(usize, 128), block.len);
    @memset(block, 0xCD);
    free(block);
}

test "the bridge refuses a pointer it did not hand out" {
    // `block[8..]` is the mistake: payload sits where the header would be, so
    // freeing on that basis asks the backing allocator for a region it never
    // issued. The recorder stands in for that allocator, which makes the
    // attempt observable instead of destructive.
    const Recorder = struct {
        buffer: [512]u8 align(c.alloc_alignment) = undefined,
        used: usize = 0,
        frees: usize = 0,
        last: []u8 = &.{},

        fn rawAlloc(ctx: *anyopaque, len: usize, a: std.mem.Alignment, _: usize) ?[*]u8 {
            const self: *@This() = @ptrCast(@alignCast(ctx));
            const start = a.forward(self.used);
            if (start + len > self.buffer.len) return null;
            self.used = start + len;
            return self.buffer[start..].ptr;
        }

        fn rawResize(_: *anyopaque, _: []u8, _: std.mem.Alignment, _: usize, _: usize) bool {
            return false;
        }

        fn rawRemap(_: *anyopaque, _: []u8, _: std.mem.Alignment, _: usize, _: usize) ?[*]u8 {
            return null;
        }

        fn rawFree(ctx: *anyopaque, memory: []u8, _: std.mem.Alignment, _: usize) void {
            const self: *@This() = @ptrCast(@alignCast(ctx));
            self.frees += 1;
            self.last = memory;
        }

        const vtable: std.mem.Allocator.VTable = .{
            .alloc = rawAlloc,
            .resize = rawResize,
            .remap = rawRemap,
            .free = rawFree,
        };
    };

    var recorder: Recorder = .{};
    setAllocator(.{ .ptr = &recorder, .vtable = &Recorder.vtable });
    defer resetAllocator();

    const size = 64;
    const block = allocate(null, size, .perm) orelse {
        return error.TestUnexpectedResult;
    };
    const bytes: [*]u8 = @ptrCast(block);
    // Zeroed payload, so the shifted read below cannot find the tag by luck.
    @memset(bytes[0..size], 0);

    // The tag tells the two apart. What a free of the shifted pointer then
    // does depends on the build: a safe one stops, which tests/foreign_free.zig
    // holds out of process; a fast or small one leaves the backing allocator
    // untouched, which this holds.
    try std.testing.expect(headerOf(bytes + 8) == null);
    try std.testing.expect(headerOf(bytes) != null);
    if (!safe) {
        deallocate(null, bytes + 8);
        try std.testing.expectEqual(@as(usize, 0), recorder.frees);
    }

    // The pointer `allocate` returned still frees, and frees the whole block.
    deallocate(null, block);
    try std.testing.expectEqual(@as(usize, 1), recorder.frees);
    try std.testing.expectEqual(bytes - prefix_size, recorder.last.ptr);
    try std.testing.expectEqual(prefix_size + size, recorder.last.len);
}
