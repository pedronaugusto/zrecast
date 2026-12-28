# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project
adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html); before
1.0 the minor is the breaking one. Each entry says what the old shape could
not express, so a port has the reason and not only the diff.

## [Unreleased]

## [0.3.0] - 2026-12-28

### Breaking

- `Failure`, `Image` and the reference types are aegis 0.6.0's
  types; their members are what they were. A program that hands these to aegis
  itself pins the same version of it.

### Changed

- Pins aegis 0.6.0 and retrofit 0.2.1. Development on preflight 0.27.1 and
  shakedown 0.10.1.
- The README's example is a whole program, and prints what it found.

### Fixed

- `NavMeshQuery.raycast` never returned in a tile whose polygons lead back to
  one another, which bytes from elsewhere can hold. The ray ends there as at a
  wall. Path following and crowds cast such rays too.
- A compressed layer whose grids came out of the host's codec short was taken,
  and the cells the codec left out read as zero. `TileCache.addTile` and
  `TileCacheLayer.initFromBytes` refuse it with `error.BadFormat`. A codec that
  fails is refused with `error.BadFormat` too, as documented, where it was
  `error.QueryFailed`, and one out of memory with `error.OutOfMemory`.

## [0.2.0] - 2026-12-25

### Breaking

- `PolyRef`, `TileRef`, `CompressedTileRef`, `ObstacleRef`, `AgentRef` and
  `PathRequestRef` are distinct `aegis.id.NonZero` types, the same bytes as
  before. As bare integers any of them could be passed for another, a tile
  reference to a polygon query, and 0, "none", could be passed where a
  reference was required. A slot that answers "none" returns an optional:
  `NavMesh.tileRefAt` and `tileRefAtIndex`, `TileCache.tileAt`, `tileRefAt`
  and `obstacleRefAt`, `Crowd.agentRefAt`, `PathQueue.request` (null where
  it returned `path_request_none`, which is gone) and `encodePolyRef`. One
  that takes "none" takes an optional: `offMeshConnectionEndPoints`'s
  `prev_ref`, `PathCorridor.reset`, `LocalBoundary.update` and
  `CrowdAgentDebug.agent`. A buffer or field the boundary may fill with
  "none" holds `Maybe(PolyRef)`, read with `get()`: `findStraightPath`'s
  `out_refs`, the searches' `out_parents`, `polyWallSegments`' `out_refs`,
  `PathCorridor.path` and `Crowd.agentCorridorPath`, the `ref` of `Link`,
  `TileInfo.next_tile`, `PathCorridorInfo.first_poly` and `last_poly`,
  `CrowdAgent.target_ref`, `CrowdCorner.poly` and the off-mesh animation's
  `poly`.
- Every call that can fail takes a `*zrecast.Failure` as its last argument,
  and a refusal pushes a `zrecast.Frame` on it: the `zrecast.Call` that
  refused and the result. An error alone said what went wrong but not which
  call, and a bake, a load or a crowd update runs several. Declare one with
  `var failure: zrecast.Failure = .{};` and pass `&failure`. `TriMesh.toC` and
  `AreaAuthoring.toC` also take the call they prepare for.
- `setAssertHandler` returns `void` and `assertHandler` returns `?AssertHandler`:
  neither can be refused from Zig, so their error unions were never an
  answer.
- `PathCorridor.OffMeshMove` holds `from` and `connection`, optional
  references, where `refs` held two integers that were 0 when nothing moved.
- Builds on Zig 0.17.1, which `build.zig.zon` now requires.
- `ffi/zrecast.h` includes `zrecast_version.h`, which the build writes from the
  package's version and installs beside it: a host that copies the one copies
  the other. `ZRC_VERSION_MAJOR` and its two are defined there.
- The build options are gone, and with them `zrecast.options`: `shared`,
  `enable_asserts` and `sanitize_c`. The library is static and keeps Recast's
  and Detour's asserts in Debug alone; `assertsEnabled` says which build it is.
  Two dependents asking for different options were two copies of the package.
  Nothing takes their place: a host that wants a shared library links this one
  into its own, and no option keeps the asserts in a release build.
- `sanitize_c` was also on by default in Debug, which handed a consumer who
  forgot to forward `optimize` a link failure naming a `__ubsan` symbol.
- `ffi/zrecast.h` no longer reads `ZRECAST_SHARED`: `ZRC_API` marks an entry
  point and expands to nothing.
- recastnavigation is a dependency pinned by commit and hash rather than a copy
  in `libs/`. It is fetched with the package.
- The functions that parse bytes take a `zrecast.Image`, aegis's
  untrusted-input type: `NavMesh.initFromBytes`, `NavMesh.addTile`,
  `NavMesh.restoreTileState`, `validate`, `tileLayout`, `swapImageEndian`,
  `TileCache.addTile` and `TileCacheLayer.initFromBytes`. Wrap the bytes with
  `.init(bytes)`.
- A handle another object owns is lent as a borrowed type:
  `Crowd.grid`, `Crowd.pathQueue` and `Crowd.navMeshQuery`,
  `PathQueue.navMeshQuery` and `NavMeshQuery.attachedNavMesh` return
  `BorrowedProximityGrid`, `BorrowedPathQueue`, `BorrowedNavMeshQuery` and
  `BorrowedNavMesh`. They returned the owning types, built by casting away the
  boundary's `const`, so a caller could free the crowd's own grid, a double
  free, or clear and fill it.
- A query filter is a handle: `QueryFilter.init(desc)` and `deinit`, with
  `describe`, `setAreaCost`, `setIncludeFlags` and `setExcludeFlags`, and in C
  `zrcQueryFilterCreate`, `zrcQueryFilterDestroy`, `zrcQueryFilterDescribe`
  and the three setters. Every query, the corridor, the local boundary, the
  path queue and `Crowd.setFilter` take one. The plain struct it is made from
  is `QueryFilterDesc` (`ZrcQueryFilterDesc`), which `defaultFilterDesc`
  (`zrcQueryFilterDescDefault`) fills and `Crowd.filter` returns. Every call
  checked every area cost and built Detour's filter from the struct again,
  which was most of what `findNearestPoly` and `raycast` cost over the same
  calls made from C++; the handle is checked once, where it is made, and
  handed to Detour as it is. A negative or non-finite cost is now refused by
  `QueryFilter.init` or `setAreaCost` rather than by the query.
- `setAllocator` and `NavMeshQuery.slicedFindPathCancel` return `void`. The
  boundary refuses only a bridge missing a function and a query never made,
  and the Zig side can pass neither.
- These take the `*zrecast.Failure`, as do the methods in the next entry, those
  of `NavMesh`, `HeightfieldLayerSet`, `TileCache` and its layers, contours and
  meshes that can be refused, and the functions outside a type that can:
  `AvoidanceDebug.addSample`,
  `AvoidanceDebug.init`, `AvoidanceDebug.normalize`, `AvoidanceDebug.reset`,
  `AvoidanceDebug.sampleAt`, `AvoidanceDebug.sampleCount`,
  `AvoidanceQuery.addCircle`, `AvoidanceQuery.addSegment`,
  `AvoidanceQuery.circleAt`, `AvoidanceQuery.circleCount`,
  `AvoidanceQuery.init`, `AvoidanceQuery.reset`,
  `AvoidanceQuery.sampleAdaptive`, `AvoidanceQuery.sampleGrid`,
  `AvoidanceQuery.segmentAt`, `AvoidanceQuery.segmentCount`,
  `CompactHeightfield.areas`, `CompactHeightfield.buildDistanceField`,
  `CompactHeightfield.buildRegions`, `CompactHeightfield.cells`,
  `CompactHeightfield.distances`, `CompactHeightfield.erode`,
  `CompactHeightfield.info`, `CompactHeightfield.init`,
  `CompactHeightfield.markAreas`, `CompactHeightfield.medianFilter`,
  `CompactHeightfield.setAreas`, `CompactHeightfield.setSpans`,
  `CompactHeightfield.spans`, `ContourSet.at`, `ContourSet.info`,
  `ContourSet.init`, `ContourSet.rawVerts`, `ContourSet.verts`,
  `Crowd.activeAgentCount`, `Crowd.activeAgents`, `Crowd.addAgent`,
  `Crowd.agent`, `Crowd.agentBoundaryCenter`,
  `Crowd.agentBoundarySegmentCount`, `Crowd.agentBoundarySegments`,
  `Crowd.agentCapacity`, `Crowd.agentCorners`, `Crowd.agentCorridor`,
  `Crowd.agentCorridorPath`, `Crowd.agentNeighbours`, `Crowd.avoidanceParams`,
  `Crowd.init`, `Crowd.queryHalfExtents`, `Crowd.reinit`, `Crowd.removeAgent`,
  `Crowd.requestMoveTarget`, `Crowd.requestMoveVelocity`,
  `Crowd.resetMoveTarget`, `Crowd.setAgentParams`, `Crowd.setAvoidanceParams`,
  `Crowd.update`, `Crowd.updateDebug`, `Crowd.velocitySampleCount`,
  `Heightfield.addSpan`, `Heightfield.column`, `Heightfield.filterLedgeSpans`,
  `Heightfield.filterLowHangingObstacles`,
  `Heightfield.filterWalkableLowHeightSpans`, `Heightfield.info`,
  `Heightfield.init`, `Heightfield.rasterizeTriangle`,
  `Heightfield.rasterizeTriangleSoup`, `Heightfield.rasterizeTriangles`,
  `Heightfield.rasterizeTrianglesU16`, `Heightfield.spanCount`,
  `Heightfield.storage`, `LocalBoundary.center`, `LocalBoundary.init`,
  `LocalBoundary.isValid`, `LocalBoundary.reset`,
  `LocalBoundary.segmentCount`, `LocalBoundary.segments`,
  `PathCorridor.findCorners`, `PathCorridor.fixStart`, `PathCorridor.info`,
  `PathCorridor.init`, `PathCorridor.isValid`,
  `PathCorridor.moveOverOffMeshConnection`, `PathCorridor.movePosition`,
  `PathCorridor.moveTargetPosition`, `PathCorridor.optimizeTopology`,
  `PathCorridor.optimizeVisibility`, `PathCorridor.path`,
  `PathCorridor.setCorridor`, `PathCorridor.trimInvalid`, `PolyMesh.bake`,
  `PolyMesh.bakeTile`, `PolyMesh.detailMeshes`, `PolyMesh.detailTris`,
  `PolyMesh.detailVerts`, `PolyMesh.info`, `PolyMesh.initEmpty`,
  `PolyMesh.polyAreas`, `PolyMesh.polyFlags`, `PolyMesh.polys`,
  `PolyMesh.regions`, `PolyMesh.setAgentDims`, `PolyMesh.setPolyAreas`,
  `PolyMesh.setPolyFlags`, `PolyMesh.verts`,
  `geom.closestHeightPointTriangle`, `geom.closestPointOnTriangle`,
  `geom.distancePointToPolyEdges`, `geom.distancePointToSegment2D`,
  `geom.intersectSegSeg2D`, `geom.intersectSegmentPoly2D`, `geom.offsetPoly`,
  `geom.overlapBounds`, `geom.overlapPolyPoly2D`, `geom.overlapQuantBounds`,
  `geom.pointInPolygon`, `geom.polyCenter`, `geom.randomPointInConvexPoly`,
  `geom.triArea2D`.
- `NavMesh`, `NavMeshQuery`, `PathQueue` and `ProximityGrid` are the owned
  form of a type written once for both, `NavMeshQueryOf(.owned)` and the like,
  whose borrowed form is what another object lends. Every method that could
  fail takes a `*zrecast.Failure`, those that took a `u32` or `u64` reference
  take the typed one, and those that took a `*const Filter` take a
  `QueryFilter`: `NavMeshQuery.closestPointOnPoly`,
  `NavMeshQuery.closestPointOnPolyBoundary`,
  `NavMeshQuery.findDistanceToWall`, `NavMeshQuery.findLocalNeighbourhood`,
  `NavMeshQuery.findNearestPoly`, `NavMeshQuery.findNode`,
  `NavMeshQuery.findNodes`, `NavMeshQuery.findPath`,
  `NavMeshQuery.findPolysAroundCircle`, `NavMeshQuery.findPolysAroundShape`,
  `NavMeshQuery.findRandomPoint`, `NavMeshQuery.findRandomPointAroundCircle`,
  `NavMeshQuery.findStraightPath`, `NavMeshQuery.init`,
  `NavMeshQuery.isInClosedList`, `NavMeshQuery.isValidPolyRef`,
  `NavMeshQuery.moveAlongSurface`, `NavMeshQuery.nodeAt`,
  `NavMeshQuery.nodePoolInfo`, `NavMeshQuery.pathFromDijkstraSearch`,
  `NavMeshQuery.polyHeight`, `NavMeshQuery.polyWallSegments`,
  `NavMeshQuery.queryPolygons`, `NavMeshQuery.queryPolygonsBatched`,
  `NavMeshQuery.raycast`, `NavMeshQuery.slicedFindPathFinalize`,
  `NavMeshQuery.slicedFindPathFinalizePartial`,
  `NavMeshQuery.slicedFindPathInit`, `NavMeshQuery.slicedFindPathUpdate`,
  `PathQueue.init`,
  `PathQueue.requestStatus`, `PathQueue.result`, `PathQueue.update`,
  `ProximityGrid.addItem`, `ProximityGrid.bounds`, `ProximityGrid.cellSize`,
  `ProximityGrid.clear`, `ProximityGrid.init`, `ProximityGrid.itemCountAt`,
  `ProximityGrid.queryItems`. These moved to it and are called as before:
  `NavMeshQuery.deinit`, `NavMeshQuery.handle`,
  `NavMeshQuery.slicedFindPathActive`, `PathQueue.deinit`, `PathQueue.handle`,
  `ProximityGrid.deinit`, `ProximityGrid.handle`.
- `Filter` and `defaultFilter` are gone. `QueryFilter.initDefault` makes the
  filter a query takes where `defaultFilter` was passed to one, and
  `QueryFilterDesc` and `defaultFilterDesc` are the plain values.
  `c.QueryFilter` is opaque: `Filter`,
  `Filter.area_cost`, `Filter.exclude_flags`, `Filter.include_flags`,
  `c.AbiLayout`, `c.AbiLayout.query_filter_align`,
  `c.AbiLayout.query_filter_offset_area_cost`,
  `c.AbiLayout.query_filter_offset_exclude_flags`,
  `c.AbiLayout.query_filter_offset_include_flags`,
  `c.AbiLayout.query_filter_size`, `c.QueryFilter`, `c.QueryFilter.area_cost`,
  `c.QueryFilter.exclude_flags`, `c.QueryFilter.include_flags`,
  `c.zrcQueryFilterDefault`, `defaultFilter`.
- The fields that held a bare reference hold the typed one:
  `CrowdAgentAnimation.poly`, `CrowdNeighbour.agent`, `NearestPoly.ref`,
  `Node.ref`, `PathCorridorInfo.last_poly`, `PolySink.process`,
  `RandomPoint.ref`, `c.AgentRef`, `c.CompressedTileRef`,
  `c.CrowdAgent.target_ref`, `c.CrowdAgentAnimation.poly`,
  `c.CrowdAgentDebug.agent`, `c.CrowdCorner.poly`, `c.CrowdNeighbour.agent`,
  `c.Link.ref`, `c.Node.ref`, `c.ObstacleRef`,
  `c.PathCorridorInfo.first_poly`, `c.PathCorridorInfo.last_poly`,
  `c.PathRequestRef`, `c.PolyQuery.process`, `c.PolyRef`,
  `c.TileInfo.next_tile`, `c.TileRef`, and `PathCorridor.OffMeshMove.refs` is
  `from` and `connection`.
- The raw functions that take a reference take the typed one, an integer of
  the same width in C: `c.zrcClosestPointOnPoly`,
  `c.zrcClosestPointOnPolyBoundary`, `c.zrcCrowdActiveAgents`,
  `c.zrcCrowdAddAgent`, `c.zrcCrowdAgentBoundaryCenter`,
  `c.zrcCrowdAgentBoundarySegmentCount`, `c.zrcCrowdAgentBoundarySegments`,
  `c.zrcCrowdAgentCorners`, `c.zrcCrowdAgentCorridorInfo`,
  `c.zrcCrowdAgentCorridorPath`, `c.zrcCrowdAgentInfo`,
  `c.zrcCrowdAgentNeighbours`, `c.zrcCrowdAgentRefAt`,
  `c.zrcCrowdRemoveAgent`, `c.zrcCrowdRequestMoveTarget`,
  `c.zrcCrowdRequestMoveVelocity`, `c.zrcCrowdResetMoveTarget`,
  `c.zrcCrowdSetAgentParams`, `c.zrcDecodePolyRef`, `c.zrcEncodePolyRef`,
  `c.zrcFindStraightPath`, `c.zrcIsInClosedList`,
  `c.zrcMergeCorridorEndMoved`, `c.zrcMergeCorridorStartMoved`,
  `c.zrcMergeCorridorStartShortcut`, `c.zrcNavMeshAddTile`,
  `c.zrcNavMeshGetPolyArea`, `c.zrcNavMeshGetPolyFlags`,
  `c.zrcNavMeshGetPolyType`, `c.zrcNavMeshOffMeshConnection`,
  `c.zrcNavMeshOffMeshConnectionEndPoints`, `c.zrcNavMeshPolyInfo`,
  `c.zrcNavMeshRemoveTile`, `c.zrcNavMeshRestoreTileState`,
  `c.zrcNavMeshSetPolyArea`, `c.zrcNavMeshSetPolyFlags`,
  `c.zrcNavMeshStoreTileState`, `c.zrcNavMeshTileBounds`,
  `c.zrcNavMeshTileBvNode`, `c.zrcNavMeshTileDetailTris`,
  `c.zrcNavMeshTileDetailVerts`, `c.zrcNavMeshTileInfo`,
  `c.zrcNavMeshTileLink`, `c.zrcNavMeshTilePolyRef`, `c.zrcNavMeshTileRefAt`,
  `c.zrcNavMeshTileRefAtIndex`, `c.zrcNavMeshTileRefsAt`,
  `c.zrcNavMeshTileStateSize`, `c.zrcNavMeshTileUserId`,
  `c.zrcNavMeshTileVerts`, `c.zrcPathCorridorFixStart`,
  `c.zrcPathCorridorMoveOverOffmeshConnection`, `c.zrcPathCorridorPath`,
  `c.zrcPathCorridorReset`, `c.zrcPathCorridorSetCorridor`,
  `c.zrcPathFromDijkstraSearch`, `c.zrcPathQueueRequestStatus`,
  `c.zrcPathQueueResult`, `c.zrcPolyHeight`, `c.zrcQueryFindNode`,
  `c.zrcQueryFindNodes`, `c.zrcSlicedFindPathFinalize`,
  `c.zrcSlicedFindPathFinalizePartial`, `c.zrcTileCacheAddBoxObstacle`,
  `c.zrcTileCacheAddCylinderObstacle`, `c.zrcTileCacheAddOrientedBoxObstacle`,
  `c.zrcTileCacheAddTile`, `c.zrcTileCacheBuildNavMeshTile`,
  `c.zrcTileCacheObstacleInfo`, `c.zrcTileCacheObstacleRefAt`,
  `c.zrcTileCacheQueryTiles`, `c.zrcTileCacheRemoveObstacle`,
  `c.zrcTileCacheRemoveTile`, `c.zrcTileCacheTileAt`,
  `c.zrcTileCacheTileInfo`, `c.zrcTileCacheTileRefAt`,
  `c.zrcTileCacheTilesAt`.
- The raw functions that take a filter take the handle, a `c.QueryFilter`,
  and `c.zrcCrowdFilter` fills a `QueryFilterDesc`: `c.zrcCrowdSetFilter`,
  `c.zrcFindDistanceToWall`, `c.zrcFindLocalNeighbourhood`,
  `c.zrcFindNearestPoly`, `c.zrcFindPath`, `c.zrcFindPolysAroundCircle`,
  `c.zrcFindPolysAroundShape`, `c.zrcFindRandomPoint`,
  `c.zrcFindRandomPointAroundCircle`, `c.zrcIsValidPolyRef`,
  `c.zrcLocalBoundaryIsValid`, `c.zrcLocalBoundaryUpdate`,
  `c.zrcMoveAlongSurface`, `c.zrcPathCorridorFindCorners`,
  `c.zrcPathCorridorIsValid`, `c.zrcPathCorridorMovePosition`,
  `c.zrcPathCorridorMoveTargetPosition`, `c.zrcPathCorridorOptimizeTopology`,
  `c.zrcPathCorridorOptimizeVisibility`, `c.zrcPathCorridorTrimInvalid`,
  `c.zrcPathQueueRequest`, `c.zrcPolyWallSegments`, `c.zrcQueryPolygons`,
  `c.zrcQueryPolygonsBatched`, `c.zrcRaycast`, `c.zrcSlicedFindPathInit`.
- These are as they were, apart from what the entries above say, and are named
  only because the comparison of the two releases cannot read them in 0.1.1,
  whose files Zig 0.17 does not parse: `Allocator`, `BvNode`,
  `CompressedTileInfo`, `Compressor`, `HeightfieldLayer`,
  `HeightfieldLayerSet`, `MeshProcess`, `NavMeshParams`, `ObstacleInfo`,
  `ObstacleShape`, `ObstacleState`, `OffMeshConnection`, `PolyInfo`,
  `PolyType`, `Range`, `Serialized`, `TileAuthoring`, `TileCache`,
  `TileCacheBuildParams`, `TileCacheContourInfo`, `TileCacheContourSet`,
  `TileCacheContourVertex`, `TileCacheLayer`, `TileCacheLayerHeader`,
  `TileCacheParams`, `TileCachePolyMesh`, `TileCachePolyMeshInfo`, `TileInfo`,
  `TileLayout`, `TileLoc`, `c.ObstacleInfo.shape`, `c.ObstacleInfo.state`,
  `c.TileAuthoring.connections`, `c.TileCacheBuildParams.connections`,
  `c.TileCacheMeshProcess`, `c.zrcHeightfieldLayerAt`, `c.zrcNavMeshParams`,
  `c.zrcTileCacheContourAt`, `c.zrcTileCacheCreate`,
  `c.zrcTileCacheLayerBuild`, `c.zrcTileCacheLayerHeaderOf`,
  `c.zrcTileCacheParams`, `c.zrcTileCachePolyMeshInfo`.

### Added

- A compile-time surface check holds every declaration in `src/c.zig` to
  `ffi/zrecast.h`, translated for the tests alone: every function by
  signature, every struct field by name, every callback, enumerator and
  mirrored constant, and every header function bound.
- `bench/` measures each binding against the same Detour work written in C++
  (`bay dev bench`); `bay test` runs it once as a smoke test. Two rows make
  the boundary's own calls from a C++ loop, which tells the wrapper's cost
  from the cost of the boundary's checks.
- `DebugUtils` is bound. Upstream's fifth directory is compiled and every
  public name in it carries a verdict, so the whole upstream tree is now
  accounted for rather than four fifths of it. A host can draw the heightfield,
  the compact heightfield, the layered heightfield, the contours, the polygon
  and detail meshes, a navmesh's polygons, bounding-volume tree, portals and
  off-mesh connections, a search's node pool and closed list, and a tile
  cache's layers, contours and rebuilt mesh — through `DebugDraw`, a renderer
  built from a Zig type's own methods at compile time. Before this there was no
  way to see what a cook produced: a bake that came out wrong could only be
  inspected by reading arrays back a range at a time and drawing them by hand.
- `DisplayList` records one run of primitives and replays it into any
  renderer, so a static overlay is built once instead of re-emitted per frame.
  Upstream's class is abstract as declared — it leaves three of `duDebugDraw`'s
  pure virtuals unoverridden — and the shim completes it.
- `RecastDump` is bound: the polygon mesh and the detail mesh dump to Wavefront
  OBJ, and the contour set and the compact heightfield to upstream's binary
  form and back, through `FileIo` — four hooks a host fills. No file is opened
  or named here, and the two reads create their container rather than filling a
  caller's. A hook that refuses fails the call, and a stream that ends early or
  holds no dump is refused with nothing handed back. `logBuildTimes` sends a
  build's twenty-five phase timings to a build context's log hook.
- One upstream name is declared and defined nowhere:
  `duDebugDrawHeightfieldLayersRegions`. The coverage record gained a verdict
  for exactly that, rechecked against upstream's sources, so a release that
  supplies the definition fails the gate until it is bound rather than passing
  with the name quietly excused.

### Changed

- zrecast depends on [aegis](https://github.com/pedronaugusto/aegis) 0.5.1
  for its untrusted-input type, its checked conversions and its contracts,
  and glint's aegis rules are part of the gate.
- The development gate is preflight's, run with `bay test`: formatting,
  structure layers, lint, documentation drift, the suite three times (under
  the C sanitizer, without it, and with the asserts flipped), the C smoke test
  against the installed header, with the sanitizer and without it, the
  examples, and a consumer build. Every check that was a shell script is
  a Zig program in `ci/`: comments, ignored files, coverage and hand-written
  numbers.
- The mutation probes and the cross-target cook comparison are no longer CI
  jobs. They run on a developer's machine with `bay probe` and
  `bay determinism`, each reporting three outcomes, so a probe the suite
  survives and a target the host could not run are named rather than passed.
  README's numbers come from `bay measurements`, and the gate refuses a stale
  block.
- The tests run on [shakedown](https://github.com/pedronaugusto/shakedown):
  every parser of a host's bytes has a property, under the fuzzer too, and
  the allocation sweep is `everyFault`. The suite's random image mutations
  were a fixed-seed loop, and its failing allocator a hand-written double.
  The hardened tier is on.
- The documentation is two files. README.md says what the package is and
  what it does; `docs/design.md` holds the layers, the bound surface, the
  boundary's checks, the cook's determinism, the record of upstream's
  behaviour and how the package is tested, folding in BINDING.md, UPSTREAM.md
  and the six files under `docs/`.
- Comments are held to a cap, six lines above a declaration and fourteen for a
  file or section header, with a stated cap of sixteen for a doc block in
  `ffi/zrecast.h`, which holds the C contract only. Rationale that lived in
  comments is in `docs/design.md`, whose record of upstream's behaviour is now
  a table: one row per defect, saying what the binding does about it.
- A free through the allocator bridge of a block it did not issue, a
  sub-slice of one or a block from another allocator, stops a Debug or
  ReleaseSafe build with a message naming it. It used to leak silently in
  every build; ReleaseFast and ReleaseSmall still leak it, so the heap stays
  intact.

### Removed

- `ci/*.sh`, `tools/` and `tests/consumer`. The consumer build is preflight's
  consumer check, and the C consumer is the smoke test linked against the
  installed artifact. The coverage record moves to `ci/coverage/`.

### Fixed

- Tile state, a compressed layer and a layer header are read and written at
  any alignment. `storeTileState`, `restoreTileState`,
  `TileCacheLayer.initFromBytes` and `swapTileCacheHeaderEndian` handed the
  caller's pointer to upstream, which reads it as a struct, so bytes at an odd
  address were a misaligned read or write: undefined behaviour, and a fault on
  targets that trap on one. Each now goes through an aligned copy, as the
  navmesh image already did.
- A count the C boundary reports is checked in every build. It was
  `@intCast`, which is undefined behaviour in ReleaseFast and ReleaseSmall
  for a value that does not fit.
- The assertion handler and the allocator upstream's hooks route to are
  read and written under a lock. A thread installing one while another baked
  or failed an assertion read them unsynchronised, and could see half of the
  old value and half of the new.
- `swapImageEndian` swaps an off-mesh connection's `user_id`. Upstream's swap
  leaves that one field in the order it was, so an image converted for a
  machine of the other byte order gave every id back reversed there. The build
  applies the fix to a copy of upstream (`patches/recastnavigation`).
- A tile cache's, a layer's, a contour set's and a tile-cache polygon mesh's
  `Allocator` is copied. The object kept a pointer into the stack of the call
  that made it, so any `Allocator` but null was a use after free from the next
  call on.
- `TileCache.init` survives running out of memory. The cache upstream had
  half made was destroyed through a null or uncleared tile array; it now
  reports `error.OutOfMemory` and gives everything back.
- `NavMeshQuery.init`, `PathQueue.init`, `Crowd.init` and `Crowd.reinit`
  survive running out of memory. Upstream asserted, wrote through null,
  destroyed agents it had never made, or reported success with a node pool
  that had no nodes, which the first search then wrote through.
- A pillar or a gap one cell wide is cut out of the ground. Recast took so small
  a hole for an outline, left it apart from the region round it, and the
  polygons went over it. **A level baked by 0.1.1 can come out with other
  polygons now** where it has such holes: bake it again rather than expect the
  same bytes.
- An outline is joined to its holes by a line that crosses nothing. The test
  left out the wrong edges, so now and then a region with several holes was
  given an outline that crosses itself.
- A mesh with more edges than sixteen bits number knows every polygon's
  neighbours. Polygons past that were left without some, so no path crossed
  there.
- `HeightfieldLayerSet.init` refuses a field with more than 63 floors over one
  another in a cell, as it says, with `error.BakeFailed`. It left the rest out
  of the test that keeps them in different layers.
- Removing a vertex whose polygons leave an outline of one or two corners no
  longer reads past it. No traced contour was seen to do so.
- `PathCorridor.setCorridor` takes a path of exactly `max_path` polygons in a
  Debug build, as it says. An assert upstream stopped the process.
- `polyMeshBuild`, `polyMeshCopy` and `polyMeshMerge` that fail leave the mesh
  empty, not half filled.
- An area volume that reaches far past the field marks what it covers. Its far
  side overflowed an `int`, and it marked nothing.
- A tile that could not number its own contents is `error.InvalidArgument`: one
  whose vertices, two per off-mesh connection with them, are more than sixteen
  bits number, or whose polygons are more than fifteen do. Forty thousand
  connections built, validated and loaded, and a third of them led somewhere
  else. The same limit holds for the connections a tile cache's `MeshProcess`
  adds.
- A tile with more detail vertices than sixteen bits number keeps them apart.
  Upstream counted them in sixteen bits, and later polygons took the heights of
  earlier ones.
- `CrowdNeighbour.agent` names the agent the last update found. After that
  agent was removed it named nothing that could ever have been live, and once
  its slot was taken it named the newcomer, at the old one's distance.
- `Crowd.updateDebug` records the agent it was asked for while another,
  removed in the middle of an off-mesh connection, is still crossing. It
  recorded the agent before it.
- A tile cache no longer builds a tile outside the grid its navmesh was made
  with: `buildNavMeshTile`, `buildNavMeshTilesAt` and `update` are
  `error.InvalidArgument`, as `NavMesh.addTile` already refused such an image.
  A layer's position is held to the range of a navmesh tile's when it is
  built or added; one near the largest `i32` overflowed.
- A queued path whose polygons go away during the search is `.failed`. It was
  `.unknown`, as if it had never been requested.
- `NavMeshQuery.slicedFindPathFinalizePartial` with an empty corridor is
  refused and the search goes on; it was refused and the search thrown away.
- `TileCache.update` skips a tile removed while it waited to be rebuilt. It
  returned `error.InvalidArgument` for a call with nothing wrong with it.
- A compressed layer with an area id a polygon cannot carry is refused when it
  is built or added, not by each later rebuild of its tile.
- A tile cache tile with a long outline builds in the square of its corners,
  not the cube, into the polygons it had.

### Security

0.1.1 and 0.1.0 could be made to read or write memory that was not theirs, to
stop or never to return, by the ground a host bakes, by the bytes of a tile
cache layer and by the positions and sizes it passes on. If any of them comes
from outside, a map a player made, a downloaded level or a position a client
sent, update.
From the ground:
- `PolyMesh.bake` and `PolyMesh.bakeTile` with the `monotone` or the `layers`
  partition, `CompactHeightfield.buildRegions` with either and
  `HeightfieldLayerSet.init` wrote past the end of a heap array. It had room
  for as many runs of connected ground in a row as the row has cells, and a row
  has runs on every floor: several floors under one another, with steps between
  their cells or, for a bake, stripes of different areas, are enough. The
  default partition, `watershed`, has no such array.
- A bake with a `detail_sample_dist` of 0, which is documented to turn height
  detail off, read before an array for every polygon and ended the process. The
  detail is then the polygon's own corners.
- `polyMeshBuildDetail` read outside the field when the mesh reached past it,
  and read and wrote before two arrays when the field had no ground at a
  polygon. It refuses both, as `error.InvalidArgument` and `error.BakeFailed`.
  After a failure the mesh has no detail, and can be given one. A sample
  distance above 0 and below 0.9 cells is `error.InvalidArgument`, as it was
  for a bake: it asked for samples without number, until memory ended.
- `CompactHeightfield.setSpans` refuses a connection to a span the neighbour
  cell does not have, a region the field does not have, and a region in the
  field's border. Each sent a later stage reading outside the field.
- A region with many holes could need more room than the array that joins them
  to its outline had, two places short for each hole joined. This is from
  reading the source; no level was seen to write past it.
- `markWalkableTriangles` and `clearUnwalkableTriangles` read outside the
  vertices when their areas lay over the mesh's triangles, and so could a bake
  whose log did: an index was changed after it was checked. No call takes an
  array to write that shares a byte with another it is given; it is
  `error.InvalidArgument`. That holds for `distancePointToPolyEdges`,
  `randomPointInConvexPoly`, `offsetPoly`, `findStraightPath`,
  `findPolysAroundCircle`, `findPolysAroundShape`, `findLocalNeighbourhood`,
  `polyWallSegments` and the three `mergeCorridor` calls as well, which
  answered with wrong values. `slicedFindPathFinalizePartial` still takes one
  array for both paths.

From a layer's bytes, through `TileCache.addTile`,
`TileCacheLayer.initFromBytes` and what is built of them:
- A tile cache layer whose cells claim a connection off its grid is refused
  wherever it enters: `buildTileCacheLayer` returns `error.InvalidArgument`,
  and `TileCacheLayer.initFromBytes` and `TileCache.addTile` return
  `error.BadFormat`. Upstream's contour walk follows a connection with no
  bounds test, so building such a layer read past the layer's buffers. A
  layer from bytes is also held to the header checks `buildTileCacheLayer`
  makes, which `addTile` never applied; `addTile` now decompresses the layer
  once to check it.
- A compressed layer of one cell builds. Upstream's contour walk stopped after
  width × height steps where one cell needs five, left no vertex and divided by
  their number, so sixty bytes a host loaded could stop the process. The same
  short limit cut open the contour of any layer narrower than five cells and of
  any region that winds. An outline is now walked to its end and has the room
  that takes, so a tile cache can give such a tile more ground than it did.
  What still refuses a layer, with `error.BufferTooSmall`, is one that runs out
  of numbers, at `TileCacheContourSet.init` and `TileCachePolyMesh.init`.
- A tile cache layer in which the polygons round a vertex leave no outline no
  longer reads past an array when that vertex is removed.
- `TileCacheLayer.buildRegions`, and with it every tile cache build, keeps all
  the neighbours of a region. A region that touched more than sixteen others,
  as ground along a railing does, wrote past an array.
- `TileCacheContourSet.init` answers `error.NotFound` for a layer whose
  regions were never built, or whose last `buildRegions` failed. It sized an
  array for no regions and wrote past it. `TileCacheLayer.regions` answers for
  a layer that has none.

From positions and sizes:
- A finite position past 1e18 is `error.InvalidArgument` in every call that
  takes one. The crowd, the corridor and the tile cache already refused it;
  a query, the path queue, a geometry function, a triangle mesh or an area
  volume let it through, and `NavMeshQuery.closestPointOnPoly` at 1e20
  dereferenced null.
- An obstacle or a `TileCache.queryTiles` box of any size is answered in time
  bounded by the tiles the cache holds, not by the size of the box: a cylinder
  of a million metres did not return. A large one also marks what it covers,
  where its far side overflowed an `int` and it could mark nothing.
- A `PathCorridor` that was never put anywhere, by `reset` or `fixStart`, was
  moved and looked along from memory nobody had written, with a path from
  `setCorridor` or without. `findCorners`, `optimizeVisibility`,
  `optimizeTopology`, `trimInvalid`, `movePosition` and `moveTargetPosition`
  are `error.InvalidArgument` on it, and `moveOverOffMeshConnection` moves
  nothing.

## [0.1.1] - 2026-09-04

### Fixed

- The allocator bridge can now tell one of its own blocks from a pointer into
  the middle of one. Every private header carries a tag alongside the length,
  and a free whose tag does not match is refused instead of acted on. Without
  the tag a length read out of payload bytes was indistinguishable from a
  recorded one, so the bridge handed its backing allocator a base pointer and
  a size that allocator never issued, and the damage surfaced somewhere else
  entirely. A refused block leaks, and any allocator that tracks leaks says so.
- `free` no longer offers a serialised navmesh image as a legal argument. An
  image arrives as `Serialized`, which owns its slice and releases it in
  `deinit`; `free` takes exactly the slice `alloc` returned, never a sub-slice
  of it.

## [0.1.0] - 2026-09-03

### Added

First release. Bindings for recastnavigation v1.6.0 — the bake, the staged
pipeline, the navmesh and its serialised image, queries, the corridor and
steering layer, the crowd, and the tile cache — with:

- A real C boundary (`ffi/zrecast.h`, one translation unit per concern) that
  stands on its own: validation before upstream is trusted with an index, a
  length or a tile image, `static_assert`s pinning every mirrored layout, and
  a standalone C smoke test proving the header is a contract rather than a
  private detail of the wrapper.
- A verdict ledger covering every public Recast/Detour name — bound through
  the boundary, C++-only with the reason, or reimplemented in Zig with its
  mirror named — regenerated from the vendored headers by `ci/check-coverage.sh`
  so completeness is a gate, not a claim.
- An idiomatic Zig layer split the way the two libraries actually run: bake
  at build time, queries at runtime, serialisation as the seam between them.
  Slices in, typed results out; partial paths are results, not errors.
- A determinism claim scoped to what is measured: one target cooking twice is
  asserted identical by the suite, targets sharing a C library are gated
  identical across architectures by `ci/determinism.sh`, and cross-library
  divergence — upstream's `qsort` tie order — is documented in UPSTREAM.md
  and reported rather than promised away. `-ffp-contract=off` everywhere and
  a polynomial cosine keep architecture and libm out of the bytes.
- A mutation-probe suite, each probe breaking one invariant and naming the test
  that must notice; a consumer package (`tests/consumer/`) driving the module
  and the installed C artifact the way a downstream `b.dependency` does;
  examples that are built AND run; generated README numbers; and a CI matrix
  over five targets.
