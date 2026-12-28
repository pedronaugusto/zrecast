const std = @import("std");
const retrofit = @import("retrofit");

/// Recast — the navmesh baker.
///
/// This list is explicit rather than a directory glob: a glob would silently
/// start compiling whatever a future release adds.
const recast_sources = [_][]const u8{
    "Recast/Source/Recast.cpp",
    "Recast/Source/RecastAlloc.cpp",
    "Recast/Source/RecastArea.cpp",
    "Recast/Source/RecastAssert.cpp",
    "Recast/Source/RecastContour.cpp",
    "Recast/Source/RecastFilter.cpp",
    "Recast/Source/RecastLayers.cpp",
    "Recast/Source/RecastMesh.cpp",
    "Recast/Source/RecastMeshDetail.cpp",
    "Recast/Source/RecastRasterization.cpp",
    "Recast/Source/RecastRegion.cpp",
};

/// Detour — the runtime query side. Depends on nothing from Recast; the two are
/// linked into one library here only because one package ships both.
const detour_sources = [_][]const u8{
    "Detour/Source/DetourAlloc.cpp",
    "Detour/Source/DetourAssert.cpp",
    "Detour/Source/DetourCommon.cpp",
    "Detour/Source/DetourNavMesh.cpp",
    "Detour/Source/DetourNavMeshBuilder.cpp",
    "Detour/Source/DetourNavMeshQuery.cpp",
    "Detour/Source/DetourNode.cpp",
};

/// DetourTileCache — dynamic obstacles carved into a baked mesh at runtime.
/// Depends on Detour's headers and on nothing from Recast.
const detour_tile_cache_sources = [_][]const u8{
    "DetourTileCache/Source/DetourTileCache.cpp",
    "DetourTileCache/Source/DetourTileCacheBuilder.cpp",
};

/// DetourCrowd — local steering and avoidance for many agents at once.
/// Depends on Detour's headers and on nothing from Recast.
const detour_crowd_sources = [_][]const u8{
    "DetourCrowd/Source/DetourCrowd.cpp",
    "DetourCrowd/Source/DetourLocalBoundary.cpp",
    "DetourCrowd/Source/DetourObstacleAvoidance.cpp",
    "DetourCrowd/Source/DetourPathCorridor.cpp",
    "DetourCrowd/Source/DetourPathQueue.cpp",
    "DetourCrowd/Source/DetourProximityGrid.cpp",
};

/// DebugUtils — what a bake produced, drawn through a host's renderer, and
/// dumped to a host's bytes. Depends on Recast's, Detour's and the tile
/// cache's headers.
const debug_utils_sources = [_][]const u8{
    "DebugUtils/Source/DebugDraw.cpp",
    "DebugUtils/Source/DetourDebugDraw.cpp",
    "DebugUtils/Source/RecastDebugDraw.cpp",
    "DebugUtils/Source/RecastDump.cpp",
};

/// The zrecast C boundary. One translation unit per concern — deliberately not
/// a single monolithic binding file. The bake/navmesh/query split is the same
/// split the two lifecycles have: baking is a cook step, querying is a frame.
const zrecast_ffi_sources = [_][]const u8{
    "ffi/zrecast_core.cpp",
    "ffi/zrecast_bake.cpp",
    "ffi/zrecast_navmesh.cpp",
    "ffi/zrecast_query.cpp",
    "ffi/zrecast_geom.cpp",
    "ffi/zrecast_context.cpp",
    "ffi/zrecast_pipeline.cpp",
    "ffi/zrecast_stages.cpp",
    "ffi/zrecast_layers.cpp",
    "ffi/zrecast_tilecache.cpp",
    "ffi/zrecast_crowd.cpp",
    "ffi/zrecast_steering.cpp",
    "ffi/zrecast_corridor.cpp",
    "ffi/zrecast_debugdraw.cpp",
    "ffi/zrecast_dump.cpp",
    "ffi/zrecast_abi.cpp",
};

/// The upstream include directories the library compiles against.
const upstream_includes = [_][]const u8{
    "Recast/Include",
    "Detour/Include",
    "DetourTileCache/Include",
    "DetourCrowd/Include",
    "DebugUtils/Include",
};

/// How the tests build the C++. What ships has Recast's and Detour's internal
/// asserts in Debug and nowhere else, and no sanitizer: Zig's calls into a
/// runtime linked only into a compilation that is itself sanitized.
const Variant = struct {
    asserts: bool,
    sanitize: std.zig.SanitizeC = .off,

    fn shipped(optimize: std.lang.Optimize) Variant {
        return .{ .asserts = optimize == .debug };
    }
};

/// What a project that depends on zrecast builds: the static `zrecast` library
/// (Recast and Detour at the pinned commit with patches/recastnavigation
/// applied, plus the FFI layer in ffi/) and the `zrecast` module over it.
pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    // The one tree the library, the fixtures and the bench compile.
    const upstream = patchedUpstream(b);
    b.addNamedLazyPath("recastnavigation", upstream);
    const lib = library(b, upstream, target, optimize, .shipped(optimize));
    // Registered unconditionally: `std.Build.Dependency.artifact` scans the
    // dependency's install step, so an artifact not installed here is one
    // `dep.artifact("zrecast")` cannot find.
    b.installArtifact(lib);

    // The Zig module. No include path: the wrapper hand-writes its externs
    // rather than translating the header, so nothing Zig-side compiles C.
    const module = b.addModule("zrecast", .{
        .root_source_file = b.path("src/zrecast.zig"),
        .target = target,
        .optimize = optimize,
        .imports = moduleImports(b, target, optimize),
    });
    module.linkLibrary(lib);
}

/// Upstream's headers and sources at the pinned commit with
/// patches/recastnavigation applied.
fn patchedUpstream(b: *std.Build) std.Build.LazyPath {
    const upstream = b.dependency("recastnavigation", .{});
    const sources = b.addWriteFiles();
    for ([_][]const u8{ "Recast", "Detour", "DetourTileCache", "DetourCrowd", "DebugUtils" }) |name| {
        _ = sources.addCopyDirectory(upstream.path(name), name, .{ .include_extensions = &.{ ".h", ".cpp" } });
    }
    return retrofit.patched(b, sources.getDirectory(), b.path("patches/recastnavigation"));
}

/// The C library: the patched upstream's translation units, plus the zrecast
/// FFI layer.
fn library(b: *std.Build, upstream: std.Build.LazyPath, target: std.Build.ResolvedTarget, optimize: std.lang.Optimize, variant: Variant) *std.Build.Step.Compile {
    const lib = b.addLibrary(.{
        .name = "zrecast",
        .linkage = .static,
        .root_module = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true, .sanitize_c = variant.sanitize }),
    });
    if (target.result.abi != .msvc) lib.root_module.link_libcpp = true;
    for (upstream_includes) |path| lib.root_module.addIncludePath(upstream.path(b, path));
    lib.root_module.addIncludePath(b.path("ffi"));
    const version_header = versionHeader(b);
    lib.root_module.addIncludePath(version_header.dirname());

    const upstream_flags = compileFlags(b, target, false, variant.asserts);
    for ([_][]const []const u8{ &recast_sources, &detour_sources, &detour_tile_cache_sources, &detour_crowd_sources, &debug_utils_sources }) |files| {
        lib.root_module.addCSourceFiles(.{ .root = upstream, .files = files, .flags = upstream_flags });
    }
    lib.root_module.addCSourceFiles(.{ .files = &zrecast_ffi_sources, .flags = compileFlags(b, target, true, variant.asserts) });

    // Consumers get the public header without reaching into the source tree.
    lib.installHeader(b.path("ffi/zrecast.h"), "zrecast.h");
    lib.installHeader(version_header, version_header_name);
    return lib;
}

const version_header_name = "zrecast_version.h";

/// The version macros `ffi/zrecast.h` includes, from build.zig.zon, the one
/// place a release moves.
fn versionHeader(b: *std.Build) std.Build.LazyPath {
    const v = std.SemanticVersion.parse(@import("build.zig.zon").version) catch @panic("build.zig.zon's version is no version");
    return b.addWriteFiles().add(version_header_name, b.fmt(
        \\/* Written by build.zig from build.zig.zon. */
        \\#define ZRC_VERSION_MAJOR {d}
        \\#define ZRC_VERSION_MINOR {d}
        \\#define ZRC_VERSION_PATCH {d}
        \\
    , .{ v.major, v.minor, v.patch }));
}

/// `cxxFlags`, then NDEBUG exactly as `asserts` says. Zig defines
/// NDEBUG for C by itself in ReleaseFast and ReleaseSmall, so keeping the
/// asserts there takes an explicit -UNDEBUG, which follows Zig's own flags.
fn compileFlags(b: *std.Build, target: std.Build.ResolvedTarget, own: bool, asserts: bool) []const []const u8 {
    const ndebug: []const []const u8 = &.{if (asserts) "-UNDEBUG" else "-DNDEBUG"};
    return std.mem.concat(b.allocator, []const u8, &.{ cxxFlags(target, own), ndebug }) catch @panic("out of memory");
}

/// The C++ flags, for upstream's translation units or for the package's own,
/// which alone get -Wall -Wextra. -ffp-contract=off pins one rounding per
/// operation on every target, and the MSVC ABI keeps exceptions and RTTI,
/// whose Clang switches break its standard library headers; docs/design.md,
/// Build hygiene and Cook determinism, has the reasons. No -fno-access-control
/// and no blanket -fno-sanitize=undefined (`Variant.sanitize` decides).
fn cxxFlags(target: std.Build.ResolvedTarget, own: bool) []const []const u8 {
    const msvc = target.result.abi == .msvc;
    if (msvc and own) return &.{ "-std=c++17", "-ffp-contract=off", "-Wall", "-Wextra" };
    if (msvc) return &.{ "-std=c++17", "-ffp-contract=off" };
    const common = .{ "-std=c++17", "-ffp-contract=off", "-fno-exceptions", "-fno-rtti", "-fvisibility=hidden", "-fvisibility-inlines-hidden" };
    if (own) return &(common ++ .{ "-Wall", "-Wextra" });
    return &common;
}

/// What `src/` imports: aegis, and `zrecast_options`, which carries
/// build.zig.zon's version for the test that compares it with the macros C was
/// compiled with. Zig names the file by its bytes, so the option is named after
/// the package: another package's at the same version would be the same file,
/// in two modules.
fn moduleImports(b: *std.Build, target: std.Build.ResolvedTarget, optimize: std.lang.Optimize) []const std.Build.Module.Import {
    const options = b.addOptions();
    options.addOption([]const u8, "zrecast_version", @import("build.zig.zon").version);
    return b.allocator.dupe(std.Build.Module.Import, &.{
        .{ .name = "zrecast_options", .module = options.createModule() },
        .{ .name = "aegis", .module = b.dependency("aegis", .{ .target = target, .optimize = optimize }).module("aegis") },
    }) catch @panic("OOM");
}

/// zrecast's development: its tests, examples and checks, under preflight's
/// gate. Run through bay. The package is reached as a dependency here, the way
/// a consumer reaches it, so the artifact, its installed header and the
/// module are the ones a consumer gets.
pub fn dev(b: *std.Build, tools: type) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});
    const preflight = tools.preflight;
    const package = b.dependency("zrecast", .{ .target = target, .optimize = optimize });
    const p = package.builder;
    const patched = package.namedLazyPath("recastnavigation");

    const test_step = b.step("test", "Run the zrecast tests");
    const check_step = b.step("check", "Compile the zrecast tests, examples and library variants without running them");
    const filters: []const []const u8 = if (b.option([]const u8, "test-filter", "Select tests by name")) |filter| b.allocator.dupe([]const u8, &.{filter}) catch @panic("OOM") else &.{};

    //=====================================================================
    // Tests: against the C++ under Zig's undefined-behaviour sanitizer, as a
    // consumer builds it by default, and with the asserts flipped from the
    // mode's default, so both sides of every NDEBUG seam run. The suite's C++
    // is the dependency's artifact, so the C++ a consumer links is the C++
    // tested.
    //=====================================================================

    const asserts = Variant.shipped(optimize).asserts;
    const arms = [_]struct { name: []const u8, variant: Variant, fuzzed: bool = false }{
        .{ .name = "zrecast-tests-ubsan", .variant = .{ .asserts = asserts, .sanitize = .full }, .fuzzed = true },
        .{ .name = "zrecast-tests", .variant = .shipped(optimize) },
        .{ .name = "zrecast-tests-asserts-flipped", .variant = .{ .asserts = !asserts } },
    };
    // The one binary the hardened tier fuzzes: Zig keeps a fuzz test's corpus
    // by its name, so the same properties in three binaries contend for one.
    const ubsan_step = b.step("test-ubsan", "Run the zrecast tests against the sanitized C++ alone");
    for (arms) |arm| {
        const tests = suite(b, p, patched, target, optimize, arm.name, arm.variant, filters);
        const run = b.addRunArtifact(tests);
        test_step.dependOn(&run.step);
        if (arm.fuzzed) ubsan_step.dependOn(&run.step);
        check_step.dependOn(&tests.step);
    }

    // The C boundary on its own, with no Zig in the picture: plain C11 through
    // the installed <zrecast.h>, baking, building, serialising, reloading and
    // querying with a malloc allocator, and checking every byte came back.
    // Twice: as a consumer links it, and under the sanitizer with the library
    // the sanitized suite arm builds, since some of the boundary's paths only C
    // reaches.
    const smokes = [_]struct { name: []const u8, variant: Variant }{
        .{ .name = "zrecast-c-smoke", .variant = .shipped(optimize) },
        .{ .name = "zrecast-c-smoke-ubsan", .variant = .{ .asserts = asserts, .sanitize = .full } },
    };
    for (smokes) |arm| {
        const linked = if (arm.variant.sanitize == .off) package.artifact("zrecast") else library(p, patched, target, optimize, arm.variant);
        const c_smoke = b.addExecutable(.{
            .name = arm.name,
            .root_module = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true }),
        });
        c_smoke.root_module.sanitize_c = arm.variant.sanitize;
        c_smoke.root_module.addIncludePath(p.path("tests"));
        c_smoke.root_module.addCSourceFile(.{ .file = p.path("tests/c_smoke.c"), .flags = &.{ "-std=c11", "-Wall", "-Wextra" } });
        c_smoke.root_module.linkLibrary(linked);
        c_smoke.root_module.linkLibrary(fixtureLibrary(b, p, patched, target, optimize, arm.variant, linked));
        test_step.dependOn(&b.addRunArtifact(c_smoke).step);
        check_step.dependOn(&c_smoke.step);
    }

    // A foreign free through the allocator seam, out of process: it stops a
    // safe build with the bridge's message and leaves a fast or small one
    // running with the heap intact (tests/foreign_free.zig).
    {
        const foreign_free = b.addExecutable(.{
            .name = "zrecast-foreign-free",
            .root_module = b.createModule(.{
                .root_source_file = p.path("tests/foreign_free.zig"),
                .target = target,
                .optimize = optimize,
                .imports = &.{.{ .name = "zrecast", .module = package.module("zrecast") }},
            }),
        });
        const run = b.addRunArtifact(foreign_free);
        // The mode's runtime safety is std.debug.runtime_safety, which the
        // bridge reads; 86 is the program's `stopped`.
        if (optimize.runtimeSafety()) {
            run.addCheck(.{ .expect_stderr_match = "did not issue" });
            run.expectExitCode(86);
        } else {
            run.expectExitCode(0);
        }
        test_step.dependOn(&run.step);
        check_step.dependOn(&foreign_free.step);
    }

    // The variant no arm above links: the asserts flipped under the sanitizer.
    const flipped = library(p, patched, target, optimize, .{ .asserts = !asserts, .sanitize = .full });
    test_step.dependOn(&flipped.step);
    check_step.dependOn(&flipped.step);

    //=====================================================================
    // Examples, built AND run against the module a consumer gets.
    // examples/usage.zig is also where README.md's Usage block comes from
    // (`bay docs -- usage`), so the snippet a reader copies is code the
    // tests execute.
    //=====================================================================

    const examples_step = b.step("examples", "Build and run the examples");
    for (example_sources) |source| {
        const example = b.addExecutable(.{
            .name = std.Io.Dir.path.stem(source),
            .root_module = b.createModule(.{
                .root_source_file = p.path(source),
                .target = target,
                .optimize = optimize,
                .imports = &.{.{ .name = "zrecast", .module = package.module("zrecast") }},
            }),
        });
        const run = b.addRunArtifact(example);
        run.expectStdOutEqual("2 corners, the last at { 8, 0.2, 8 }\n");
        examples_step.dependOn(&run.step);
        check_step.dependOn(&example.step);
    }
    test_step.dependOn(examples_step);

    //=====================================================================
    // CI wiring
    //=====================================================================

    for (checks) |c| withAegis(p, preflight.addCheck(b, p, c.name, c.source));
    // README.md's numbers block, which the docs check regenerates through
    // this step (ci/preflight.json).
    _ = tool(b, p, test_step, "measurements", "ci/measurements.zig", "Print README.md's numbers block, recomputed from the tree");
    // The coverage record's other modes (`bay coverage -- --record`, `--names`,
    // `--summary AREA`, ...), through the program check-coverage runs.
    const coverage_check = preflight.addCheck(b, p, "check-coverage", "ci/coverage.zig");
    withAegis(p, coverage_check);
    const upstream = b.addOptions();
    upstream.addOptionPathDirectory("path", p.dependency("recastnavigation", .{}).path(""));
    coverage_check.root_module.addOptions("upstream", upstream);
    const coverage = b.addRunArtifact(coverage_check);
    coverage.setCwd(p.path("."));
    coverage.addPassthruArgs();
    b.step("coverage", "Run ci/coverage.zig in the mode given after --").dependOn(&coverage.step);

    // Outside the gate, each a rebuild per input: the mutation probes, and
    // the cook digests across targets. Their own tests run with the suite.
    const probe = tool(b, p, test_step, "probe", "ci/probes.zig", "Mutate each invariant in ci/probes/ and require the named failure (`bay probe [filter]`)");
    probe.addPassthruArgs();
    const determinism = tool(b, p, test_step, "determinism", "ci/determinism.zig", "Cook the fixture on every target this host can run, and compare the digests");
    for (determinism_targets) |entry| {
        const resolved = b.resolveTargetQuery(std.Target.Query.parse(.{ .arch_os_abi = entry.triple }) catch @panic("a determinism target does not parse"));
        determinism.addArgs(&.{ entry.triple, entry.group, entry.runner });
        determinism.addArtifactArg2(suite(b, p, patched, resolved, .debug, b.fmt("zrecast-tests-{s}", .{entry.triple}), .{ .asserts = true }, &.{}), .{});
    }

    // The build a consumer gets, fetching nothing.
    preflight.addConsumerCheck(b, p, .{
        .package = "zrecast",
        .program = p.path("ci/consumer.zig"),
    });

    // The hardened tier fuzzes the properties in src/integration_test.zig,
    // in the sanitized arm alone (`test-ubsan`); zrecast runs no threads of its own.
    preflight.addCi(b, p, .{
        .tests = test_step,
        .hardened = .{ .fuzz_step = "test-ubsan" },
        // Each binding against the same Detour work written in C++.
        .bench = .{
            .programs = &.{.{ .name = "zrecast-bench", .source = "bench/binding.zig" }},
            .imports = preflight.Bench.importsFrom(benchImports),
            .target = target,
            .optimize = optimize,
        },
    });
}

/// What the bench imports, in the mode it builds in: an imported module keeps
/// its own mode, so a ReleaseFast bench over a Debug zrecast would time the
/// Debug one. `baseline` is the bench's C++ twin, bench/baseline.cpp, compiled
/// against upstream's headers with the library's flags and linked to the
/// same library.
fn benchImports(b: *std.Build, target: std.Build.ResolvedTarget, optimize: std.lang.Optimize) []const std.Build.Module.Import {
    const package = b.dependency("zrecast", .{ .target = target, .optimize = optimize });
    const p = package.builder;
    const baseline = b.createModule(.{
        .root_source_file = p.path("bench/baseline.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    if (target.result.abi != .msvc) baseline.link_libcpp = true;
    for (upstream_includes) |path| baseline.addIncludePath(package.namedLazyPath("recastnavigation").path(b, path));
    baseline.addCSourceFile(.{ .file = p.path("bench/baseline.cpp"), .flags = compileFlags(b, target, true, Variant.shipped(optimize).asserts) });
    baseline.linkLibrary(package.artifact("zrecast"));
    // Its polygon references are the binding's type, the same four bytes.
    baseline.addImport("zrecast", package.module("zrecast"));
    return b.allocator.dupe(std.Build.Module.Import, &.{
        .{ .name = "zrecast", .module = package.module("zrecast") },
        .{ .name = "baseline", .module = baseline },
    }) catch @panic("OOM");
}

/// The suite, against the package's library built as `variant`.
fn suite(b: *std.Build, p: *std.Build, patched: std.Build.LazyPath, target: std.Build.ResolvedTarget, optimize: std.lang.Optimize, name: []const u8, variant: Variant, filters: []const []const u8) *std.Build.Step.Compile {
    const lib = library(p, patched, target, optimize, variant);
    const tests = b.addTest(.{
        .name = name,
        .filters = filters,
        .root_module = b.createModule(.{
            .root_source_file = p.path("src/zrecast.zig"),
            .target = target,
            .optimize = optimize,
            .imports = moduleImports(p, target, optimize),
        }),
    });
    tests.root_module.addImport("shakedown", b.dependency("shakedown", .{ .target = target, .optimize = optimize }).module("shakedown"));
    // Whether this arm's C++ keeps its asserts, which the library must report.
    const built = b.addOptions();
    built.addOption(bool, "asserts", variant.asserts);
    tests.root_module.addOptions("zrecast_variant", built);
    tests.root_module.linkLibrary(lib);
    tests.root_module.linkLibrary(fixtureLibrary(b, p, patched, target, optimize, variant, lib));
    // The surface check reads the header translated as `zrecast_h`, on the
    // test module alone, never on the shipped one.
    const header = b.addTranslateC(.{ .root_source_file = p.path("ffi/zrecast.h"), .target = target, .optimize = optimize, .link_libc = true });
    header.addIncludePath(versionHeader(p).dirname());
    tests.root_module.addImport("zrecast_h", header.createModule());
    // The sanitized C++ calls into the sanitizer's runtime, which Zig
    // bundles by itself only into a Debug compilation.
    tests.bundle_ubsan_rt = variant.sanitize == .full;
    return tests;
}

/// The test fixture: synthetic input geometry generated in C++
/// (tests/fixture.cpp), and tests/reference.cpp, which restates upstream's
/// inline vector and scalar math so the Zig ports can be compared against it
/// bit for bit. Built as the arm's library is built.
fn fixtureLibrary(b: *std.Build, p: *std.Build, patched: std.Build.LazyPath, target: std.Build.ResolvedTarget, optimize: std.lang.Optimize, variant: Variant, linked: *std.Build.Step.Compile) *std.Build.Step.Compile {
    const fixture = b.addLibrary(.{
        .name = "zrecast-fixture",
        .linkage = .static,
        .root_module = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true }),
    });
    if (target.result.abi != .msvc) fixture.root_module.link_libcpp = true;
    fixture.root_module.addIncludePath(p.path("tests"));
    fixture.root_module.addIncludePath(patched.path(b, "Recast/Include"));
    fixture.root_module.addIncludePath(patched.path(b, "Detour/Include"));
    fixture.root_module.addCSourceFiles(.{ .root = p.path("."), .files = &.{ "tests/fixture.cpp", "tests/reference.cpp" }, .flags = compileFlags(b, target, true, variant.asserts) });
    fixture.root_module.sanitize_c = variant.sanitize;
    fixture.root_module.linkLibrary(linked);
    return fixture;
}

/// A development tool: a host program run from the package root, its tests
/// run with the suite.
fn tool(b: *std.Build, p: *std.Build, test_step: *std.Build.Step, name: []const u8, source: []const u8, description: []const u8) *std.Build.Step.Run {
    const exe = b.addExecutable(.{
        .name = b.fmt("zrecast-{s}", .{name}),
        .root_module = b.createModule(.{ .root_source_file = p.path(source), .target = b.graph.host, .optimize = .debug }),
    });
    withAegis(p, exe);
    const run = b.addRunArtifact(exe);
    run.setCwd(p.path("."));
    b.step(name, description).dependOn(&run.step);
    test_step.dependOn(&b.addRunArtifact(b.addTest(.{ .root_module = exe.root_module })).step);
    return run;
}

/// Gives a host program under ci/ aegis, whose `own.readFile` reads a file
/// whole with a limit (preflight's P006 holds every package to it).
fn withAegis(p: *std.Build, exe: *std.Build.Step.Compile) void {
    exe.root_module.addImport("aegis", p.dependency("aegis", .{ .target = exe.root_module.resolved_target.?, .optimize = .debug }).module("aegis"));
}

/// What `bay determinism` cooks on: each target, the C library whose qsort
/// it shares (targets in one group must agree to the byte, across groups the
/// difference is reported), and what runs it here.
const determinism_targets = [_]struct { triple: []const u8, group: []const u8, runner: []const u8 }{
    .{ .triple = "native", .group = "host", .runner = "native" },
    .{ .triple = "x86_64-linux-gnu", .group = "gnu", .runner = "docker:debian:bookworm-slim:linux/amd64" },
    .{ .triple = "aarch64-linux-gnu", .group = "gnu", .runner = "docker:debian:bookworm-slim:linux/arm64" },
    .{ .triple = "x86_64-linux-musl", .group = "musl", .runner = "docker:alpine:3.20:linux/amd64" },
    .{ .triple = "aarch64-linux-musl", .group = "musl", .runner = "docker:alpine:3.20:linux/arm64" },
};

/// Every example, listed rather than globbed: a build graph that scans a
/// directory is not reproducible from the manifest alone.
const example_sources = [_][]const u8{
    "examples/usage.zig",
};

/// The repository checks: each is built, its tests run, then it runs over the
/// tree from the repository root. ci/preflight.json names each under `checks`.
const checks = [_]struct { name: []const u8, source: []const u8 }{
    .{ .name = "check-comments", .source = "ci/comments.zig" },
    .{ .name = "check-ignored", .source = "ci/ignored.zig" },
    .{ .name = "check-numbers", .source = "ci/numbers.zig" },
};
