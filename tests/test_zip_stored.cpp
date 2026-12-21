// Direct tests for zip_stored.hpp -- writeStoredZip()'s own STORED-entry
// round trip, plus reading a DEFLATE-compressed (method 8) entry, which is
// what most third-party ZIP/3MF writers actually emit.
//
// Also what writeDeflateZip() and writeThreeMf() put in the archive. That
// went untested: the round-trip tests pass either way, since the reader
// handles both methods, so a silent regression to STORED would only show
// up as files several times larger. The method byte is read out of the
// central directory here so it cannot regress unnoticed.

#include "openscad_cpp_evaluator/zip_stored.hpp"
#include "test_helpers.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

using namespace oscadeval;
using oscadeval::test::tempPath;

namespace {


template <typename T>
void putLE(std::vector<uint8_t>& out, T v) {
    for (size_t i = 0; i < sizeof(T); ++i) out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));
}

// Hand-builds a single-entry ZIP archive with an explicit compression
// method, bypassing writeStoredZip() (which only ever writes method 0) so
// DEFLATE (method 8) reading can be exercised without a second ZIP-writing
// dependency.
void writeSingleEntryZip(const std::string& path, const std::string& name, uint16_t method, uint32_t crc,
                          uint32_t uncompressedSize, const std::vector<uint8_t>& compressedData) {
    std::vector<uint8_t> out;
    const uint32_t offset = 0;

    putLE<uint32_t>(out, 0x04034b50u);
    putLE<uint16_t>(out, 20);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, method);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint32_t>(out, crc);
    putLE<uint32_t>(out, static_cast<uint32_t>(compressedData.size()));
    putLE<uint32_t>(out, uncompressedSize);
    putLE<uint16_t>(out, static_cast<uint16_t>(name.size()));
    putLE<uint16_t>(out, 0);
    out.insert(out.end(), name.begin(), name.end());
    out.insert(out.end(), compressedData.begin(), compressedData.end());

    const uint32_t cdStart = static_cast<uint32_t>(out.size());
    putLE<uint32_t>(out, 0x02014b50u);
    putLE<uint16_t>(out, 20);
    putLE<uint16_t>(out, 20);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, method);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint32_t>(out, crc);
    putLE<uint32_t>(out, static_cast<uint32_t>(compressedData.size()));
    putLE<uint32_t>(out, uncompressedSize);
    putLE<uint16_t>(out, static_cast<uint16_t>(name.size()));
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint32_t>(out, 0);
    putLE<uint32_t>(out, offset);
    out.insert(out.end(), name.begin(), name.end());
    const uint32_t cdSize = static_cast<uint32_t>(out.size()) - cdStart;

    putLE<uint32_t>(out, 0x06054b50u);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 1);
    putLE<uint16_t>(out, 1);
    putLE<uint32_t>(out, cdSize);
    putLE<uint32_t>(out, cdStart);
    putLE<uint16_t>(out, 0);

    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
}

} // namespace

TEST(ZipStored, StoredRoundTrip) {
    const auto path = tempPath("stored.zip");
    const std::string content = "hello stored world";
    writeStoredZip(path.string(), {ZipEntry{"hello.txt", std::vector<uint8_t>(content.begin(), content.end())}});

    const std::vector<uint8_t> read = readStoredZipEntry(path.string(), "hello.txt");
    EXPECT_EQ(std::string(read.begin(), read.end()), content);
    std::filesystem::remove(path);
}

TEST(ZipStored, ReadsDeflateCompressedEntry) {
    // Raw DEFLATE bytes (zlib wbits=-15, i.e. no header/trailer -- ZIP's
    // own "method 8" stream format) for the 51-byte payload below,
    // precomputed via Python's zlib.compressobj(9, DEFLATED, -15).
    const std::string plaintext = "Hello, DEFLATE ZIP world! Hello, DEFLATE ZIP world!";
    const std::vector<uint8_t> compressed = {
        0xf3, 0x48, 0xcd, 0xc9, 0xc9, 0xd7, 0x51, 0x70, 0x71, 0x75, 0xf3, 0x71, 0x0c, 0x71,
        0x55, 0x88, 0xf2, 0x0c, 0x50, 0x28, 0xcf, 0x2f, 0xca, 0x49, 0x51, 0x54, 0xf0, 0xc0,
        0x25, 0x03, 0x00,
    };
    ASSERT_EQ(plaintext.size(), 51u);

    const auto path = tempPath("deflate.zip");
    writeSingleEntryZip(path.string(), "hello.txt", /*method=*/8, /*crc=*/0xbde53822u,
                        static_cast<uint32_t>(plaintext.size()), compressed);

    const std::vector<uint8_t> read = readStoredZipEntry(path.string(), "hello.txt");
    EXPECT_EQ(std::string(read.begin(), read.end()), plaintext);
    std::filesystem::remove(path);
}

TEST(ZipStored, WriteDeflateRoundTrip) {
    // Highly repetitive text compresses well -- also exercises reading our
    // own DEFLATE output back through readStoredZipEntry's method-8 path,
    // a full write->read round trip through this project's own code both
    // directions.
    const std::string content(500, 'a');
    const auto p = tempPath("deflate_roundtrip.zip");
    writeDeflateZip(p.string(), {ZipEntry{"hello.txt", std::vector<uint8_t>(content.begin(), content.end())}});
    const std::vector<uint8_t> read = readStoredZipEntry(p.string(), "hello.txt");
    EXPECT_EQ(std::string(read.begin(), read.end()), content);
    std::filesystem::remove(p);
}

TEST(ZipStored, WriteDeflateActuallyShrinksCompressibleData) {
    const std::string content(2000, 'x');
    const auto p = tempPath("deflate_shrink.zip");
    writeDeflateZip(p.string(), {ZipEntry{"big.txt", std::vector<uint8_t>(content.begin(), content.end())}});
    EXPECT_LT(std::filesystem::file_size(p), content.size());

    const std::vector<uint8_t> read = readStoredZipEntry(p.string(), "big.txt");
    EXPECT_EQ(std::string(read.begin(), read.end()), content);
    std::filesystem::remove(p);
}

TEST(ZipStored, WriteDeflateFallsBackToStoredForTinyEntry) {
    // A handful of bytes can't shrink under DEFLATE once its own framing
    // overhead is counted -- writeDeflateZip should store it raw instead
    // of writing a larger "compressed" entry.
    const std::string content = "hi";
    const auto p = tempPath("deflate_tiny.zip");
    writeDeflateZip(p.string(), {ZipEntry{"tiny.txt", std::vector<uint8_t>(content.begin(), content.end())}});
    const std::vector<uint8_t> read = readStoredZipEntry(p.string(), "tiny.txt");
    EXPECT_EQ(std::string(read.begin(), read.end()), content);
    std::filesystem::remove(p);
}

TEST(ZipStored, WriteDeflateMultipleEntries) {
    const auto p = tempPath("deflate_multi.zip");
    const std::string a(300, 'a'), b(300, 'b');
    writeDeflateZip(p.string(), {
                                     ZipEntry{"a.txt", std::vector<uint8_t>(a.begin(), a.end())},
                                     ZipEntry{"b.txt", std::vector<uint8_t>(b.begin(), b.end())},
                                 });
    const std::vector<uint8_t> readA = readStoredZipEntry(p.string(), "a.txt");
    const std::vector<uint8_t> readB = readStoredZipEntry(p.string(), "b.txt");
    EXPECT_EQ(std::string(readA.begin(), readA.end()), a);
    EXPECT_EQ(std::string(readB.begin(), readB.end()), b);
    std::filesystem::remove(p);
}

TEST(ZipStored, UnsupportedCompressionMethodThrows) {
    const auto path = tempPath("bogus_method.zip");
    // Method 12 (BZIP2) -- real but genuinely unsupported here.
    writeSingleEntryZip(path.string(), "hello.txt", /*method=*/12, /*crc=*/0, /*uncompressedSize=*/0, {});
    EXPECT_THROW(readStoredZipEntry(path.string(), "hello.txt"), std::runtime_error);
    std::filesystem::remove(path);
}


// --- what we WRITE, not just what we can read -------------------------

namespace {

// The compression method of the first central-directory entry whose name
// ends with `suffix`. Read from the central directory rather than the local
// header, since that is the authoritative copy.
uint16_t centralDirMethodBySuffix(const std::string& path, const std::string& suffix) {
    std::ifstream in(path, std::ios::binary);
    EXPECT_TRUE(in) << "cannot open " << path;
    std::vector<uint8_t> buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    // Walk central-directory headers by signature; these archives are small
    // and have no ZIP comment, so a forward scan is enough.
    for (size_t i = 0; i + 46 <= buf.size(); ++i) {
        if (!(buf[i] == 0x50 && buf[i + 1] == 0x4B && buf[i + 2] == 0x01 && buf[i + 3] == 0x02)) continue;
        const uint16_t method = static_cast<uint16_t>(buf[i + 10] | (buf[i + 11] << 8));
        const uint16_t nameLen = static_cast<uint16_t>(buf[i + 28] | (buf[i + 29] << 8));
        if (i + 46 + nameLen > buf.size()) continue;
        const std::string name(reinterpret_cast<const char*>(&buf[i + 46]), nameLen);
        if (name.size() >= suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0)
            return method;
    }
    ADD_FAILURE() << "no central-directory entry ending in " << suffix;
    return 0xFFFF;
}

// Compressible: long runs, which is what 3MF's indented XML looks like.
std::vector<uint8_t> compressibleBytes(size_t n) {
    std::vector<uint8_t> out;
    out.reserve(n);
    const std::string unit = "\t\t\t\t\t<vertex x=\"0\" y=\"0\" z=\"0\" />\n";
    while (out.size() < n) out.insert(out.end(), unit.begin(), unit.end());
    out.resize(n);
    return out;
}

}  // namespace

TEST(ZipStored, DeflateZipReallyWritesMethod8) {
    const auto path = tempPath("deflate_method.zip");
    const auto data = compressibleBytes(64 * 1024);
    writeDeflateZip(path.string(), {ZipEntry{"3D/3dmodel.model", data}});
    EXPECT_EQ(centralDirMethodBySuffix(path.string(), "3dmodel.model"), 8);
    // And it still reads back byte for byte.
    EXPECT_EQ(readStoredZipEntry(path.string(), "3D/3dmodel.model"), data);
    std::filesystem::remove(path);
}

TEST(ZipStored, DeflateZipActuallyShrinksCompressibleData) {
    const auto path = tempPath("deflate_size.zip");
    const auto data = compressibleBytes(256 * 1024);
    writeDeflateZip(path.string(), {ZipEntry{"3D/3dmodel.model", data}});
    const auto onDisk = std::filesystem::file_size(path);
    // Highly repetitive input; anything near its original size means the
    // compressor did not run.
    EXPECT_LT(onDisk, data.size() / 4) << "archive " << onDisk << " for " << data.size() << " bytes of input";
    std::filesystem::remove(path);
}

TEST(ZipStored, DeflateZipStoresDataThatWouldNotShrink) {
    const auto path = tempPath("deflate_tiny.zip");
    const std::vector<uint8_t> tiny{'x'};
    writeDeflateZip(path.string(), {ZipEntry{"a.txt", tiny}});
    EXPECT_EQ(centralDirMethodBySuffix(path.string(), "a.txt"), 0);
    EXPECT_EQ(readStoredZipEntry(path.string(), "a.txt"), tiny);
    std::filesystem::remove(path);
}

TEST(ZipStored, StoredZipWritesMethod0) {
    // The control for the tests above: same call shape, opposite method.
    const auto path = tempPath("stored_method.zip");
    const auto data = compressibleBytes(64 * 1024);
    writeStoredZip(path.string(), {ZipEntry{"3D/3dmodel.model", data}});
    EXPECT_EQ(centralDirMethodBySuffix(path.string(), "3dmodel.model"), 0);
    std::filesystem::remove(path);
}

TEST(ZipStored, ReadsZip64Archive) {
    // The shape lib3mf writes (BelfrySCAD #800): every size and offset in the
    // central directory and classic end record all ones, the real values in a
    // ZIP64 extra field and a ZIP64 end record found through its locator.
    const std::string name = "3D/3dmodel.model";
    const std::string content = "zip64 payload";
    std::vector<uint8_t> out;

    putLE<uint32_t>(out, 0x04034b50u);
    putLE<uint16_t>(out, 45);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint32_t>(out, 0);
    putLE<uint32_t>(out, static_cast<uint32_t>(content.size()));
    putLE<uint32_t>(out, static_cast<uint32_t>(content.size()));
    putLE<uint16_t>(out, static_cast<uint16_t>(name.size()));
    putLE<uint16_t>(out, 0);
    out.insert(out.end(), name.begin(), name.end());
    out.insert(out.end(), content.begin(), content.end());

    const uint64_t cdStart = out.size();
    putLE<uint32_t>(out, 0x02014b50u);
    putLE<uint16_t>(out, 45);
    putLE<uint16_t>(out, 45);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint32_t>(out, 0);
    putLE<uint32_t>(out, 0xFFFFFFFFu);
    putLE<uint32_t>(out, 0xFFFFFFFFu);
    putLE<uint16_t>(out, static_cast<uint16_t>(name.size()));
    putLE<uint16_t>(out, 4 + 24 + 4 + 4); // an unrelated field first, then ZIP64
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint32_t>(out, 0);
    putLE<uint32_t>(out, 0xFFFFFFFFu);
    out.insert(out.end(), name.begin(), name.end());
    putLE<uint16_t>(out, 0x5455);
    putLE<uint16_t>(out, 4);
    putLE<uint32_t>(out, 0);
    putLE<uint16_t>(out, 0x0001);
    putLE<uint16_t>(out, 24);
    putLE<uint64_t>(out, content.size());
    putLE<uint64_t>(out, content.size());
    putLE<uint64_t>(out, 0);
    const uint64_t cdSize = out.size() - cdStart;

    const uint64_t z64 = out.size();
    putLE<uint32_t>(out, 0x06064b50u);
    putLE<uint64_t>(out, 44);
    putLE<uint16_t>(out, 45);
    putLE<uint16_t>(out, 45);
    putLE<uint32_t>(out, 0);
    putLE<uint32_t>(out, 0);
    putLE<uint64_t>(out, 1);
    putLE<uint64_t>(out, 1);
    putLE<uint64_t>(out, cdSize);
    putLE<uint64_t>(out, cdStart);

    putLE<uint32_t>(out, 0x07064b50u);
    putLE<uint32_t>(out, 0);
    putLE<uint64_t>(out, z64);
    putLE<uint32_t>(out, 1);

    putLE<uint32_t>(out, 0x06054b50u);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0xFFFF);
    putLE<uint16_t>(out, 0xFFFF);
    putLE<uint32_t>(out, 0xFFFFFFFFu);
    putLE<uint32_t>(out, 0xFFFFFFFFu);
    putLE<uint16_t>(out, 0);

    const auto path = tempPath("zip64.zip");
    {
        std::ofstream f(path, std::ios::binary);
        f.write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
    }
    const std::vector<uint8_t> read = readStoredZipEntry(path.string(), name);
    EXPECT_EQ(std::string(read.begin(), read.end()), content);
    std::filesystem::remove(path);
}

namespace {

std::vector<uint8_t> fileBytes(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    return std::vector<uint8_t>(std::istreambuf_iterator<char>(in), {});
}

void putBytes(const std::filesystem::path& p, const std::vector<uint8_t>& b) {
    std::ofstream f(p, std::ios::binary);
    f.write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
}

template <typename T>
void poke(std::vector<uint8_t>& b, size_t at, T v) {
    for (size_t i = 0; i < sizeof(T); ++i) b[at + i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFF);
}

// What reading `bytes` as a ZIP throws, or "" if it reads entry `name`.
std::string readError(const std::vector<uint8_t>& bytes, const std::string& name = "a.txt") {
    const auto p = tempPath("probe.zip");
    putBytes(p, bytes);
    std::string err;
    try {
        readStoredZipEntry(p.string(), name);
    } catch (const std::runtime_error& e) {
        err = e.what();
    }
    std::filesystem::remove(p);
    return err;
}

// One stored entry "a.txt" = "hello", as writeStoredZip lays it out:
// local header 0..35, data 35..40, central directory 40..91, EOCD 91..113.
std::vector<uint8_t> helloZip() {
    const auto p = tempPath("hello.zip");
    writeStoredZip(p.string(), {ZipEntry{"a.txt", {'h', 'e', 'l', 'l', 'o'}}});
    std::vector<uint8_t> b = fileBytes(p);
    std::filesystem::remove(p);
    return b;
}

}  // namespace

// Every way the reader refuses a damaged archive says what is wrong, rather
// than reading past the end of the buffer.
TEST(ZipStored, DamagedArchivesAreRefusedWithTheReason) {
    const std::vector<uint8_t> good = helloZip();
    ASSERT_EQ(good.size(), 113u);
    ASSERT_EQ(readError(good), "");
    constexpr size_t cd = 40, eocd = 91;

    EXPECT_NE(readError({}).find("is not a valid ZIP archive"), std::string::npos);
    EXPECT_NE(readError(std::vector<uint8_t>(10, 0)).find("is not a valid ZIP archive"), std::string::npos);
    EXPECT_NE(readError(std::vector<uint8_t>(40, 'x')).find("no EOCD"), std::string::npos);

    auto b = good;
    poke<uint32_t>(b, eocd + 16, 5000);
    EXPECT_NE(readError(b).find("corrupt central directory offset"), std::string::npos);

    b = good;
    poke<uint32_t>(b, cd, 0x12345678u);
    EXPECT_NE(readError(b).find("corrupt central directory entry"), std::string::npos);

    b = good;  // a second entry the directory does not hold runs into the EOCD
    poke<uint16_t>(b, eocd + 10, 2);
    EXPECT_NE(readError(b).find("corrupt central directory entry"), std::string::npos);

    b = good;
    poke<uint16_t>(b, cd + 28, 500);
    EXPECT_NE(readError(b).find("corrupt central directory entry name"), std::string::npos);

    b = good;
    poke<uint32_t>(b, cd + 42, 100000);
    EXPECT_NE(readError(b).find("corrupt local file header for 'a.txt'"), std::string::npos);

    b = good;
    poke<uint32_t>(b, 0, 0u);
    EXPECT_NE(readError(b).find("corrupt local file header"), std::string::npos);

    b = good;
    poke<uint32_t>(b, cd + 20, 1000);
    EXPECT_NE(readError(b).find("truncated entry 'a.txt'"), std::string::npos);

    // A classic record pointing to ZIP64 with no locator before it.
    b = good;
    poke<uint32_t>(b, eocd + 16, 0xFFFFFFFFu);
    EXPECT_NE(readError(b).find("corrupt central directory offset"), std::string::npos);

    // An archive that is nothing but an end record, too short to hold a locator.
    std::vector<uint8_t> bare(good.begin() + eocd, good.end());
    poke<uint16_t>(bare, 10, 0);
    poke<uint32_t>(bare, 16, 0xFFFFFFFFu);
    EXPECT_NE(readError(bare).find("corrupt central directory offset"), std::string::npos);

    // A ZIP64 locator pointing past the end, and one pointing at the wrong record.
    for (uint64_t z64 : {uint64_t{100000}, uint64_t{0}}) {
        std::vector<uint8_t> z(good.begin(), good.begin() + eocd);
        putLE<uint32_t>(z, 0x07064b50u);
        putLE<uint32_t>(z, 0);
        putLE<uint64_t>(z, z64);
        putLE<uint32_t>(z, 1);
        z.insert(z.end(), good.begin() + eocd, good.end());
        poke<uint32_t>(z, z.size() - 22 + 16, 0xFFFFFFFFu);
        EXPECT_NE(readError(z).find("corrupt ZIP64 end of central directory"), std::string::npos) << z64;
    }

    EXPECT_NE(readError(good, "b.txt").find("no entry named 'b.txt'"), std::string::npos);
    const auto p = tempPath("suffix.zip");
    putBytes(p, good);
    EXPECT_EQ(readStoredZipEntryBySuffix(p.string(), ".TXT").size(), 5u);
    EXPECT_THROW(readStoredZipEntryBySuffix(p.string(), ".model"), std::runtime_error);
    std::filesystem::remove(p);
    EXPECT_THROW(readStoredZipEntry(tempPath("missing.zip").string(), "a.txt"), std::runtime_error);
    EXPECT_THROW(writeStoredZip((tempPath("no_such_dir") / "x.zip").string(), {}), std::runtime_error);
}

// A trailing archive comment puts the end record before the last 22 bytes.
TEST(ZipStored, ReadsPastATrailingComment) {
    std::vector<uint8_t> b = helloZip();
    poke<uint16_t>(b, 91 + 20, 7);
    for (char c : std::string("comment")) b.push_back(static_cast<uint8_t>(c));
    EXPECT_EQ(readError(b), "");
}

// A ZIP64 extra field carries only the sizes whose classic field is all
// ones: here the uncompressed size alone. Cut short, it is refused.
TEST(ZipStored, Zip64ExtraFieldHoldsOnlyTheFieldsMarkedAllOnes) {
    const std::vector<uint8_t> good = helloZip();
    const auto withExtra = [&](uint16_t len) {
        std::vector<uint8_t> z(good.begin(), good.begin() + 91);
        poke<uint32_t>(z, 40 + 24, 0xFFFFFFFFu);
        poke<uint16_t>(z, 40 + 30, static_cast<uint16_t>(4 + len));
        putLE<uint16_t>(z, 0x0001);
        putLE<uint16_t>(z, len);
        if (len >= 8) putLE<uint64_t>(z, 5);
        else
            for (uint16_t i = 0; i < len; ++i) z.push_back(0);
        z.insert(z.end(), good.begin() + 91, good.end());
        poke<uint32_t>(z, z.size() - 22 + 12, static_cast<uint32_t>(51 + 4 + len));
        return z;
    };
    EXPECT_EQ(readError(withExtra(8)), "");
    EXPECT_NE(readError(withExtra(4)).find("corrupt ZIP64 extra field"), std::string::npos);
}

// A DEFLATE entry that will not inflate, or inflates to the wrong size.
TEST(ZipStored, BadDeflateDataIsRefused) {
    const auto p = tempPath("deflate_bad.zip");
    writeDeflateZip(p.string(), {ZipEntry{"a.txt", compressibleBytes(4096)}});
    const std::vector<uint8_t> good = fileBytes(p);
    std::filesystem::remove(p);
    ASSERT_EQ(readError(good), "");
    const size_t cd = good.size() - 22 - 51;

    auto b = good;
    poke<uint32_t>(b, cd + 24, 4097);
    EXPECT_NE(readError(b).find("failed to inflate"), std::string::npos);

    b = good;
    b[35] = 0xFF;  // BFINAL with the reserved block type 3
    EXPECT_NE(readError(b).find("failed to inflate"), std::string::npos);
}

// --- hostile archives (2026-12 security audit) ------------------------------

TEST(ZipStored, Zip64RecordOffsetNearTwoToTheSixtyFourIsRefused) {
    // `z64 + 56 > size` wrapped for z64 near 2^64, and the record was then
    // read from before the start of the file's buffer.
    std::vector<uint8_t> out;
    putLE<uint32_t>(out, 0x07064b50u);           // ZIP64 end-of-central-directory locator
    putLE<uint32_t>(out, 0);
    putLE<uint64_t>(out, ~uint64_t{0} - 8);      // its record's offset
    putLE<uint32_t>(out, 1);
    putLE<uint32_t>(out, 0x06054b50u);           // end of central directory
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0);
    putLE<uint16_t>(out, 0xFFFF);
    putLE<uint16_t>(out, 0xFFFF);
    putLE<uint32_t>(out, 0);
    putLE<uint32_t>(out, 0xFFFFFFFFu);
    putLE<uint16_t>(out, 0);
    const auto path = tempPath("wrap64.zip");
    {
        std::ofstream f(path, std::ios::binary);
        f.write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
    }
    EXPECT_THROW(readStoredZipEntry(path.string(), "x"), std::runtime_error);
    std::filesystem::remove(path);
}

TEST(ZipStored, DeflateEntryDeclaringAnImpossibleSizeIsRefusedBeforeAllocating) {
    // Two compressed bytes claiming 4 GB: the buffer was allocated and zeroed
    // before inflating found out.
    const auto path = tempPath("liar.zip");
    writeSingleEntryZip(path.string(), "x", /*method=*/8, /*crc=*/0, /*uncompressedSize=*/0xFFFFFFF0u, {0x03, 0x00});
    try {
        readStoredZipEntry(path.string(), "x");
        ADD_FAILURE() << "no error";
    } catch (const std::runtime_error& e) {
        EXPECT_NE(std::string(e.what()).find("impossible size"), std::string::npos) << e.what();
    }
    std::filesystem::remove(path);
}
