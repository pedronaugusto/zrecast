//===----------------------------------------------------------------------===//
// zrecast — RecastDump: a build written to a host's bytes, and read back.
//
// Upstream's four dump and two read functions take a duFileIO, four hooks and
// no file; HostFileIO wears that interface over the POD the C ABI carries.
// Every case upstream diagnoses by printing to stdout is refused here first,
// but an allocation refused while it reads: its line about that one is all it
// can print from this package.
//
// The two read entry points build their container rather than filling a
// caller's, so a failed read destroys it rather than handing back something
// partly filled. Upstream allocates by the counts a stream names and ignores a
// read that failed, so it never sees the host's stream: the bytes are gathered
// first, as far as each count asks and no further than they arrive, and it
// reads those. What it read is then held to what the later stages index by.
// See docs/design.md, Known upstream behaviour: duReadContourSet.
//===----------------------------------------------------------------------===//

#include "zrecast_internal.h"

namespace {

/// All four hooks are required. A stream that answered `is_writing` but had no
/// `write` would fail partway through a dump, with whatever was already
/// transferred left behind.
ZrcResult ValidateFileIO(const ZrcFileIO* io) {
  if (io == nullptr) return ZRC_ERR_INVALID_ARGUMENT;
  if (io->is_writing == nullptr || io->is_reading == nullptr ||
      io->write == nullptr || io->read == nullptr) {
    return ZRC_ERR_INVALID_ARGUMENT;
  }
  return ZRC_OK;
}

/// The result of a dump: upstream answers true whatever the stream did.
ZrcResult Written(const zrc::HostFileIO& stream, bool dumped) {
  return dumped && !stream.failed() ? ZRC_OK : ZRC_ERR_QUERY_FAILED;
}

/// Upstream's own tags (RecastDump.cpp), private to that file. A dump read
/// back is what holds the two to each other.
const int32_t kContourSetMagic = ('c' << 24) | ('s' << 16) | ('e' << 8) | 't';
const int32_t kContourSetVersion = 2;
const int32_t kCompactFieldMagic = ('r' << 24) | ('c' << 16) | ('h' << 8) | 'f';
const int32_t kCompactFieldVersion = 3;

/// The arrays a compact heightfield's dump says it has.
const int32_t kHasCells = 1, kHasSpans = 2, kHasDist = 4, kHasAreas = 8;

/// The most a stream is asked for at once, and so the most a count that lies
/// costs before the stream is found not to hold it.
const size_t kGatherBytes = 64 * 1024;

/// A dump's bytes, gathered from a host's stream and then read by upstream.
class Gathered final : public duFileIO {
 public:
  explicit Gathered(zrc::HostFileIO& host) : host_(host) {}
  ~Gathered() override { rcFree(bytes_); }

  /// Takes `size` more bytes from the host.
  ZrcResult gather(size_t size) {
    while (size > 0) {
      const size_t step = size < kGatherBytes ? size : kGatherBytes;
      if (!reserve(step)) return ZRC_ERR_OUT_OF_MEMORY;
      if (!host_.read(bytes_ + size_, step)) return ZRC_ERR_BAD_FORMAT;
      size_ += step;
      size -= step;
    }
    return ZRC_OK;
  }

  /// Gathers one value and gives it: what a later count is read from.
  template <typename T>
  ZrcResult take(T* out) {
    const ZrcResult gathered = gather(sizeof(T));
    if (gathered == ZRC_OK) memcpy(out, bytes_ + size_ - sizeof(T), sizeof(T));
    return gathered;
  }

  bool isWriting() const override { return false; }
  bool isReading() const override { return true; }
  bool write(const void*, const size_t) override { return false; }

  /// Upstream reads what was gathered, in the order and sizes it was.
  bool read(void* ptr, const size_t size) override {
    if (size > size_ - at_) return false;
    if (size > 0) memcpy(ptr, bytes_ + at_, size);
    at_ += size;
    return true;
  }

 private:
  Gathered(const Gathered&) = delete;
  Gathered& operator=(const Gathered&) = delete;

  bool reserve(size_t more) {
    if (more <= room_ - size_) return true;
    const size_t room = rcMax(size_ + more, room_ * 2);
    uint8_t* grown = static_cast<uint8_t*>(rcAlloc(room, RC_ALLOC_TEMP));
    if (grown == nullptr) return false;
    if (size_ > 0) memcpy(grown, bytes_, size_);
    rcFree(bytes_);
    bytes_ = grown;
    room_ = room;
    return true;
  }

  zrc::HostFileIO& host_;
  uint8_t* bytes_ = nullptr;
  size_t size_ = 0;
  size_t room_ = 0;
  size_t at_ = 0;
};

ZrcResult GatherTag(Gathered* dump, int32_t magic, int32_t version) {
  int32_t found = 0;
  ZrcResult result = dump->take(&found);
  if (result != ZRC_OK) return result;
  if (found != magic) return ZRC_ERR_BAD_FORMAT;
  result = dump->take(&found);
  if (result != ZRC_OK) return result;
  return found == version ? ZRC_OK : ZRC_ERR_BAD_FORMAT;
}

/// Below the limit and not at it: sixteen bytes for each of 1 << 28 vertices is
/// 0 in a size_t of thirty-two bits.
bool IsCount(int32_t count) {
  return count >= 0 && count < zrc::kMaxTriMeshCount;
}

/// Gathers a contour set's bytes, in the order duReadContourSet reads them.
ZrcResult GatherContourSet(Gathered* dump) {
  ZrcResult result = GatherTag(dump, kContourSetMagic, kContourSetVersion);
  if (result != ZRC_OK) return result;
  int32_t contours = 0;
  result = dump->take(&contours);
  if (result != ZRC_OK) return result;
  // A contour is more bytes in memory than the fewest it is in a stream.
  if (!IsCount(contours) ||
      static_cast<size_t>(contours) > SIZE_MAX / sizeof(rcContour)) {
    return ZRC_ERR_BAD_FORMAT;
  }
  // bmin, bmax, cs, ch, width, height, borderSize.
  result = dump->gather(sizeof(float) * 8 + sizeof(int32_t) * 3);
  for (int32_t i = 0; result == ZRC_OK && i < contours; ++i) {
    int32_t verts = 0;
    int32_t raw_verts = 0;
    result = dump->take(&verts);
    if (result == ZRC_OK) result = dump->take(&raw_verts);
    if (result != ZRC_OK) return result;
    if (!IsCount(verts) || !IsCount(raw_verts)) return ZRC_ERR_BAD_FORMAT;
    // reg and area, then both vertex arrays, four ints a vertex.
    result = dump->gather(sizeof(uint16_t) + sizeof(uint8_t));
    if (result == ZRC_OK) {
      result = dump->gather(sizeof(int32_t) * 4 * static_cast<size_t>(verts));
    }
    if (result == ZRC_OK) {
      result = dump->gather(sizeof(int32_t) * 4 * static_cast<size_t>(raw_verts));
    }
  }
  return result;
}

/// Gathers a compact heightfield's bytes, in the order
/// duReadCompactHeightfield reads them.
ZrcResult GatherCompactHeightfield(Gathered* dump) {
  ZrcResult result = GatherTag(dump, kCompactFieldMagic, kCompactFieldVersion);
  if (result != ZRC_OK) return result;
  int32_t size[3] = {0, 0, 0};  // width, height, spanCount
  result = dump->take(&size);
  if (result != ZRC_OK) return result;
  if (size[0] < 0 || size[0] > zrc::kMaxAxisCells || size[1] < 0 ||
      size[1] > zrc::kMaxAxisCells || !IsCount(size[0] * size[1]) ||
      !IsCount(size[2])) {
    return ZRC_ERR_BAD_FORMAT;
  }
  // walkableHeight, walkableClimb, borderSize, maxDistance, maxRegions, bmin,
  // bmax, cs, ch.
  result = dump->gather(sizeof(int32_t) * 3 + sizeof(uint16_t) * 2 +
                        sizeof(float) * 8);
  if (result != ZRC_OK) return result;
  int32_t has = 0;
  result = dump->take(&has);
  if (result != ZRC_OK) return result;
  // Every field Recast builds has these three, and the later stages read them
  // without asking.
  const int32_t always = kHasCells | kHasSpans | kHasAreas;
  if ((has & ~kHasDist) != always) return ZRC_ERR_BAD_FORMAT;
  const size_t cells = static_cast<size_t>(size[0]) * static_cast<size_t>(size[1]);
  const size_t spans = static_cast<size_t>(size[2]);
  result = dump->gather(sizeof(rcCompactCell) * cells);
  if (result == ZRC_OK) result = dump->gather(sizeof(rcCompactSpan) * spans);
  if (result == ZRC_OK && (has & kHasDist) != 0) {
    result = dump->gather(sizeof(uint16_t) * spans);
  }
  if (result == ZRC_OK) result = dump->gather(sizeof(uint8_t) * spans);
  return result;
}

/// Whether a grid read back is one a build could have: its bounds positions,
/// its cells of a size, and its border no wider than one is made.
bool IsGrid(const float* bmin, const float* bmax, float cs, float ch,
            int border_size) {
  return zrc::IsPosition(bmin) && zrc::IsPosition(bmax) && zrc::IsFinite(cs) &&
         cs > 0.f && zrc::IsFinite(ch) && ch > 0.f && border_size >= 0 &&
         border_size <= zrc::kMaxBorderSizeCells;
}

/// Whether each vertex is a corner of a cell in the set's own grid. A polygon
/// mesh stores one in sixteen bits and multiplies two of them in an int.
bool VertsStayInGrid(const rcContourSet& cset, const int* verts, int count) {
  for (int i = 0; i < count; ++i) {
    const int* v = verts + static_cast<size_t>(i) * 4;
    if (v[0] < 0 || v[0] > cset.width || v[1] < 0 || v[1] > 0xffff ||
        v[2] < 0 || v[2] > cset.height) {
      return false;
    }
  }
  return true;
}

bool IsContourSet(const rcContourSet& cset) {
  if (!IsGrid(cset.bmin, cset.bmax, cset.cs, cset.ch, cset.borderSize) ||
      cset.width > zrc::kMaxAxisCells || cset.height > zrc::kMaxAxisCells) {
    return false;
  }
  for (int i = 0; i < cset.nconts; ++i) {
    const rcContour& cont = cset.conts[i];
    if (cont.area >= ZRC_MAX_AREAS ||
        !VertsStayInGrid(cset, cont.verts, cont.nverts) ||
        !VertsStayInGrid(cset, cont.rverts, cont.nrverts)) {
      return false;
    }
  }
  return true;
}

bool IsCompactHeightfield(const rcCompactHeightfield& chf) {
  if (!IsGrid(chf.bmin, chf.bmax, chf.cs, chf.ch, chf.borderSize) ||
      chf.walkableHeight < 0 || chf.walkableClimb < 0) {
    return false;
  }
  for (int i = 0; i < chf.spanCount; ++i) {
    if (chf.areas[i] >= ZRC_MAX_AREAS) return false;
  }
  // Each span is one cell's: a stage sizes its arrays by the field's spans and
  // fills them by the cells'. A build numbers them cell after cell, and gives a
  // cell of none 0 or the number the next would have.
  int next = 0;
  for (int i = 0; i < chf.width * chf.height; ++i) {
    const int index = static_cast<int>(chf.cells[i].index);
    const int count = static_cast<int>(chf.cells[i].count);
    if (index != next && (count != 0 || index != 0)) return false;
    next += count;
    if (next > chf.spanCount) return false;
  }
  if (next != chf.spanCount) return false;
  for (int z = 0; z < chf.height; ++z) {
    for (int x = 0; x < chf.width; ++x) {
      const rcCompactCell& cell = chf.cells[x + z * chf.width];
      const int first = static_cast<int>(cell.index);
      const int end = first + static_cast<int>(cell.count);
      for (int i = first; i < end; ++i) {
        const rcCompactSpan& span = chf.spans[i];
        if (!zrc::SpanStaysInField(chf, x, z, span.reg, span.con)) return false;
      }
    }
  }
  return true;
}

}  // namespace

namespace zrc {

HostFileIO::HostFileIO(const ZrcFileIO& hooks)
    : hooks_(hooks),
      writing_(hooks.is_writing(hooks.user) != ZRC_FALSE),
      reading_(hooks.is_reading(hooks.user) != ZRC_FALSE) {}

bool HostFileIO::isWriting() const { return writing_; }

bool HostFileIO::isReading() const { return reading_; }

bool HostFileIO::write(const void* ptr, const size_t size) {
  if (!failed_ && size > 0) {
    failed_ = hooks_.write(hooks_.user, ptr, size) == ZRC_FALSE;
  }
  return !failed_;
}

bool HostFileIO::read(void* ptr, const size_t size) {
  if (!failed_ && size > 0) {
    failed_ = hooks_.read(hooks_.user, ptr, size) == ZRC_FALSE;
  }
  return !failed_;
}

}  // namespace zrc

ZRC_API ZrcResult zrcDumpPolyMeshToObj(const ZrcPolyMesh* mesh,
                                       const ZrcFileIO* io) {
  const ZrcResult check = ValidateFileIO(io);
  if (check != ZRC_OK) return check;
  if (mesh == nullptr || mesh->poly == nullptr) {
    return ZRC_ERR_INVALID_ARGUMENT;
  }
  zrc::HostFileIO stream(*io);
  if (!stream.isWriting()) return ZRC_ERR_INVALID_ARGUMENT;
  // Upstream takes the mesh by non-const reference and writes nothing
  // through it; the handle is const, the mesh it points at is not.
  const bool dumped = duDumpPolyMeshToObj(*mesh->poly, &stream);
  return Written(stream, dumped);
}

ZRC_API ZrcResult zrcDumpPolyMeshDetailToObj(const ZrcPolyMesh* mesh,
                                             const ZrcFileIO* io) {
  const ZrcResult check = ValidateFileIO(io);
  if (check != ZRC_OK) return check;
  if (mesh == nullptr || mesh->detail == nullptr) {
    return ZRC_ERR_INVALID_ARGUMENT;
  }
  zrc::HostFileIO stream(*io);
  if (!stream.isWriting()) return ZRC_ERR_INVALID_ARGUMENT;
  const bool dumped = duDumpPolyMeshDetailToObj(*mesh->detail, &stream);
  return Written(stream, dumped);
}

ZRC_API ZrcResult zrcDumpContourSet(const ZrcContourSet* cset,
                                    const ZrcFileIO* io) {
  const ZrcResult check = ValidateFileIO(io);
  if (check != ZRC_OK) return check;
  if (cset == nullptr || cset->impl == nullptr) return ZRC_ERR_INVALID_ARGUMENT;
  zrc::HostFileIO stream(*io);
  if (!stream.isWriting()) return ZRC_ERR_INVALID_ARGUMENT;
  const bool dumped = duDumpContourSet(*cset->impl, &stream);
  return Written(stream, dumped);
}

ZRC_API ZrcResult zrcReadContourSet(const ZrcFileIO* io, ZrcContourSet** out) {
  if (out == nullptr) return ZRC_ERR_INVALID_ARGUMENT;
  *out = nullptr;
  const ZrcResult check = ValidateFileIO(io);
  if (check != ZRC_OK) return check;
  zrc::HostFileIO stream(*io);
  if (!stream.isReading()) return ZRC_ERR_INVALID_ARGUMENT;
  Gathered dump(stream);
  const ZrcResult gathered = GatherContourSet(&dump);
  if (gathered != ZRC_OK) return gathered;

  ZrcContourSet* handle = zrc::New<ZrcContourSet>();
  if (handle == nullptr) return ZRC_ERR_OUT_OF_MEMORY;
  handle->impl = zrc::RcNew<rcContourSet>();
  if (handle->impl == nullptr) {
    zrc::Delete(handle);
    return ZRC_ERR_OUT_OF_MEMORY;
  }
  // The bytes are all there, so all it can still be refused is an array. The
  // container is destroyed with whichever arrays it was given.
  const bool read = duReadContourSet(*handle->impl, &dump);
  if (!read || !IsContourSet(*handle->impl)) {
    // Its destructor walks nconts, which is set before the array is asked for.
    if (handle->impl->conts == nullptr) handle->impl->nconts = 0;
    rcFreeContourSet(handle->impl);
    zrc::Delete(handle);
    return read ? ZRC_ERR_BAD_FORMAT : ZRC_ERR_OUT_OF_MEMORY;
  }
  *out = handle;
  return ZRC_OK;
}

ZRC_API ZrcResult zrcDumpCompactHeightfield(const ZrcCompactHeightfield* chf,
                                            const ZrcFileIO* io) {
  const ZrcResult check = ValidateFileIO(io);
  if (check != ZRC_OK) return check;
  if (chf == nullptr || chf->impl == nullptr) return ZRC_ERR_INVALID_ARGUMENT;
  zrc::HostFileIO stream(*io);
  if (!stream.isWriting()) return ZRC_ERR_INVALID_ARGUMENT;
  const bool dumped = duDumpCompactHeightfield(*chf->impl, &stream);
  return Written(stream, dumped);
}

ZRC_API ZrcResult zrcReadCompactHeightfield(const ZrcFileIO* io,
                                            ZrcCompactHeightfield** out) {
  if (out == nullptr) return ZRC_ERR_INVALID_ARGUMENT;
  *out = nullptr;
  const ZrcResult check = ValidateFileIO(io);
  if (check != ZRC_OK) return check;
  zrc::HostFileIO stream(*io);
  if (!stream.isReading()) return ZRC_ERR_INVALID_ARGUMENT;
  Gathered dump(stream);
  const ZrcResult gathered = GatherCompactHeightfield(&dump);
  if (gathered != ZRC_OK) return gathered;

  ZrcCompactHeightfield* handle = zrc::New<ZrcCompactHeightfield>();
  if (handle == nullptr) return ZRC_ERR_OUT_OF_MEMORY;
  handle->impl = zrc::RcNew<rcCompactHeightfield>();
  if (handle->impl == nullptr) {
    zrc::Delete(handle);
    return ZRC_ERR_OUT_OF_MEMORY;
  }
  // The bytes are all there, so all it can still be refused is an array. The
  // container is destroyed with whichever arrays it was given.
  const bool read = duReadCompactHeightfield(*handle->impl, &dump);
  if (!read || !IsCompactHeightfield(*handle->impl)) {
    rcFreeCompactHeightfield(handle->impl);
    zrc::Delete(handle);
    return read ? ZRC_ERR_BAD_FORMAT : ZRC_ERR_OUT_OF_MEMORY;
  }
  *out = handle;
  return ZRC_OK;
}

ZRC_API ZrcResult zrcLogBuildTimes(const ZrcBuildContext* context,
                                   int32_t total_usec) {
  // Upstream divides 100.0f by this to turn each phase into a percentage, so
  // zero produces an infinity that reaches the host's log as a formatted
  // number, and a negative total produces percentages of the wrong sign.
  if (total_usec <= 0) return ZRC_ERR_INVALID_ARGUMENT;
  zrc::HostContext ctx(context);
  duLogBuildTimes(ctx, total_usec);
  return ZRC_OK;
}
