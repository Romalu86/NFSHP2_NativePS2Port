// Native mounted-directory/physical-resource adaptation for bFileE.
// One existing disc/archive owner is retained; source SDK CD/IOP routines
// are not declared complete by the Windows implementation.

#include "bware/inc/bFile.hpp"
#include "bware/inc/bWare.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <set>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <cwchar>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shlobj.h>
#include <shobjidl.h>
#endif

namespace hp2 {
namespace {
constexpr std::uint64_t kSectorSize = 2048;
constexpr std::uint64_t kPrimaryVolumeSector = 16;

void logResourceSource(const char* event,const std::string& logical,
    const std::filesystem::path& physical,std::uint32_t hash,std::uint64_t bytes,
    bool expanded,std::int64_t entry=-1,std::uint64_t archiveOffset=0) noexcept
{
    try {
        const auto path=physical.u8string();
        char detail[1792]{};
        std::snprintf(detail,sizeof(detail),
            "logical=\"%.500s\" source=\"%.950s\" hash=%08X bytes=%llu encoding=%s archive_entry=%lld archive_offset=%llu",
            logical.c_str(),path.c_str(),static_cast<unsigned>(hash),
            static_cast<unsigned long long>(bytes),expanded ? "expanded" : "original",
            static_cast<long long>(entry),static_cast<unsigned long long>(archiveOffset));
        platform::RecordSessionEvent(event,detail);
    } catch (...) {}
}

std::string TrimRight(std::string s) {
    const auto last = s.find_last_not_of(std::string(" \0", 2));
    s.erase(last == std::string::npos ? 0 : last + 1);
    return s;
}

class IsoReader final {
public:
    explicit IsoReader(std::shared_ptr<RandomAccessFile> image,
                       std::map<std::string, DiscEntry>& files)
        : image_(std::move(image)), files_(files) {
        Require(image_->Size() >= 17 * kSectorSize, "ISO too small for primary volume descriptor");
        const auto pvd = Sector(kPrimaryVolumeSector);
        Require(pvd[0] == 1 && std::memcmp(pvd.data() + 1, "CD001", 5) == 0 && pvd[6] == 1,
                "Unsupported image: ISO9660 primary volume descriptor not found");
        const auto volumeSectors = ReadU32(pvd.data() + 80);
        Require(volumeSectors > kPrimaryVolumeSector &&
                Inside(0, static_cast<std::uint64_t>(volumeSectors) * kSectorSize, image_->Size()),
                "Invalid ISO volume size");
        volumeSize_ = static_cast<std::uint64_t>(volumeSectors) * kSectorSize;
        Require(ReadU16(pvd.data() + 128) == kSectorSize,
                "Unsupported ISO logical block size (expected 2048)");
        volumeName_ = TrimRight(std::string(reinterpret_cast<const char*>(pvd.data() + 40), 32));
        // ISO9660 root directory record is embedded at PVD offset 156.
        const auto rootSize = ReadU32(pvd.data() + 156 + 10);
        const auto rootSector = ReadU32(pvd.data() + 156 + 2);
        VisitDirectory(rootSector, rootSize, "", 0);
    }

    const std::string& VolumeName() const noexcept { return volumeName_; }

private:
    std::array<std::uint8_t, kSectorSize> Sector(std::uint64_t number) const {
        std::array<std::uint8_t, kSectorSize> sector{};
        image_->Read(number * kSectorSize, sector.data(), sector.size());
        return sector;
    }

    void VisitDirectory(std::uint32_t lba, std::uint32_t length,
                        const std::string& prefix, unsigned depth) {
        Require(depth < 20, "Excessive ISO directory depth");
        Require(Inside(static_cast<std::uint64_t>(lba) * kSectorSize, length, volumeSize_),
                "Invalid ISO directory extent");
        Require(length <= (64u << 20), "Unreasonably large ISO directory");
        Require(visitedDirs_.insert({lba, length}).second, "Repeated ISO directory extent");
        // Read complete directory; this disc's directories are small, but multi-sector is supported.
        std::vector<std::uint8_t> directory(length);
        image_->Read(static_cast<std::uint64_t>(lba) * kSectorSize, directory.data(), directory.size());
        for (std::size_t pos = 0; pos < directory.size();) {
            const auto recordLength = directory[pos];
            if (recordLength == 0) {
                pos = ((pos / kSectorSize) + 1) * kSectorSize;
                continue;
            }
            Require(recordLength >= 34 && recordLength <= directory.size() - pos,
                    "Invalid ISO directory record length");
            const auto* record = directory.data() + pos;
            const auto nameLength = record[32];
            Require(static_cast<unsigned>(nameLength) + 33 <= recordLength,
                    "ISO directory name exceeds record length");
            if (nameLength == 1 && (record[33] == 0 || record[33] == 1)) {
                pos += recordLength;
                continue;
            }
            const std::string rawName(reinterpret_cast<const char*>(record + 33), nameLength);
            const std::string name = NormalizePath(rawName);
            const std::string path = prefix.empty() ? name : prefix + "/" + name;
            const auto extent = ReadU32(record + 2);
            const auto fileSize = ReadU32(record + 10);
            Require(Inside(static_cast<std::uint64_t>(extent) * kSectorSize, fileSize, volumeSize_),
                    "ISO file extent out of bounds: " + path);
            Require((record[25] & 0x80u) == 0, "ISO multi-extent file not yet supported: " + path);
            if ((record[25] & 2u) != 0) {
                VisitDirectory(extent, fileSize, path, depth + 1);
            } else {
                Require(files_.find(path) == files_.end(), "Duplicate ISO path: " + path);
                files_.emplace(path, DiscEntry{path,
                    FileRange(image_, static_cast<std::uint64_t>(extent) * kSectorSize, fileSize),
                    extent});
            }
            pos += recordLength;
        }
    }

    std::shared_ptr<RandomAccessFile> image_;
    std::map<std::string, DiscEntry>& files_;
    std::string volumeName_;
    std::uint64_t volumeSize_ = 0;
    std::set<std::pair<std::uint32_t, std::uint32_t>> visitedDirs_;
};
} // namespace

GameFileSystem::GameFileSystem(const std::filesystem::path& source) {
    Require(std::filesystem::exists(source), "Data source does not exist: " + source.u8string());
    if (std::filesystem::is_directory(source)) LoadDirectory(source);
    else LoadIso(source);
    Require(Contains("NFSHP2/ZDIR.BIN") && Contains("NFSHP2/ZZDATA.BIN"),
            "Not an HP2 PS2 disc tree: NFSHP2/ZDIR.BIN or ZZDATA.BIN missing");
}

GameFileSystem::GameFileSystem(const std::filesystem::path& index,
                               const std::filesystem::path& data) {
    Require(std::filesystem::is_regular_file(index),
            "Archive index is not a regular file: " + index.u8string());
    Require(std::filesystem::is_regular_file(data),
            "Archive data is not a regular file: " + data.u8string());
    Require(!std::filesystem::equivalent(index, data),
            "Archive index and data refer to the same file: " + data.u8string());
    isImage_ = false;
    volumeName_ = data.u8string() + " (index " + index.u8string() + ")";
    const auto indexFile = std::make_shared<RandomAccessFile>(index);
    const auto dataFile = std::make_shared<RandomAccessFile>(data);
    files_.emplace("NFSHP2/ZDIR.BIN", DiscEntry{"NFSHP2/ZDIR.BIN",
        FileRange(indexFile, 0, indexFile->Size()), 0});
    files_.emplace("NFSHP2/ZZDATA.BIN", DiscEntry{"NFSHP2/ZZDATA.BIN",
        FileRange(dataFile, 0, dataFile->Size()), 0});
}

void GameFileSystem::LoadIso(const std::filesystem::path& image) {
    isImage_ = true;
    const auto file = std::make_shared<RandomAccessFile>(image);
    IsoReader reader(file, files_);
    volumeName_ = reader.VolumeName();
}

void GameFileSystem::LoadDirectory(const std::filesystem::path& root) {
    isImage_ = false;
    volumeName_ = "DIRECTORY";
    for (std::filesystem::recursive_directory_iterator it(root), end; it != end; ++it) {
        if (it->is_symlink()) { it.disable_recursion_pending(); continue; }
        if (!it->is_regular_file()) continue;
        const auto relative = std::filesystem::relative(it->path(), root);
        const std::string path = NormalizePath(relative.generic_string());
        Require(files_.find(path) == files_.end(), "Case-insensitive duplicate path: " + path);
        const auto file = std::make_shared<RandomAccessFile>(it->path());
        files_.emplace(path, DiscEntry{path, FileRange(file, 0, file->Size()), 0});
    }
}

const DiscEntry& GameFileSystem::Get(const std::string& logicalName) const {
    const auto path = NormalizePath(logicalName);
    const auto it = files_.find(path);
    Require(it != files_.end(), "Missing disc file: " + path);
    return it->second;
}

bool GameFileSystem::Contains(const std::string& logicalName) const {
    return files_.find(NormalizePath(logicalName)) != files_.end();
}

std::string GameFileSystem::DiscBootExecutable() const {
    if (!Contains("SYSTEM.CNF")) return {};
    const auto& range = Get("SYSTEM.CNF").range;
    Require(range.Size() <= 4096, "SYSTEM.CNF unexpectedly large");
    const auto bytes = range.Read(0, static_cast<std::size_t>(range.Size()));
    const std::string configuration(bytes.begin(), bytes.end());
    const auto boot = configuration.find("BOOT2");
    if (boot == std::string::npos) return {};
    const auto slash = configuration.find_last_of("\\/", configuration.find(';', boot));
    if (slash == std::string::npos) return {};
    const auto end = configuration.find_first_of(";\r\n", slash + 1);
    if (end == std::string::npos) return {};
    return NormalizePath(configuration.substr(slash + 1, end - slash - 1));
}

} // namespace hp2

#include "bware/inc/bFile.hpp"
#include "bware/inc/bWare.hpp"

#include <algorithm>
#include <cstring>
#include <map>
#include <cstdio>
#include <set>
#include <sstream>

namespace hp2 {
namespace {
constexpr std::uint64_t kSector = 2048;

// Candidate names are native physical-index discovery only. A name is
// retained below only when its original hash is actually in this ZDIR.
std::vector<std::string> DiscoverCandidateNames() {
    std::vector<std::string> names{
        "GLOBAL\\GLOBALA.BUN", "GLOBAL\\GLOBALB.BUN", "GLOBAL\\GLOBALB.LZC",
        "GLOBAL\\INGAMEA.BUN", "GLOBAL\\INGAMEB.BUN", "GLOBAL\\INGAMEB.LZC",
        "GLOBAL\\DYNTEX.BIN", "GLOBAL\\HUDTEX.BIN", "GLOBAL\\DRIVTEX.BIN",
        "GLOBAL\\PRERACEANIM.LZC", "CARS\\TEXTURES.BIN",
        "FRONTEND\\FRONTA.BUN", "FRONTEND\\FRONTB.BUN",
        "FRONTEND\\FRONTB.LZC", "FRONTEND\\TSELECT.BIN",
        "LANGUAGES\\FE_ENGLISH.BIN", "LANGUAGES\\FE_FRENCH.BIN",
        "LANGUAGES\\FE_GERMAN.BIN", "LANGUAGES\\FE_ITALIAN.BIN",
        "LANGUAGES\\FE_SPANISH.BIN", "LANGUAGES\\FE_SWEDISH.BIN",
        "LANGUAGES\\FE_LONGEST.BIN", "LANGUAGES\\FE_ID.BIN",
        "SOUND\\ENGINE.CTB", "SOUND\\ENGINE.LTB", "SOUND\\JUKEBOXM.JBC",
        "SOUND\\SPEECH\\EVENTS.EVT", "NFS6.ICO", "PAL.TAG",
        "MOVIES\\HOTPURSUIT_MOVIE.AVI", "MOVIES\\MAINMENU_MOVIE.AVI",
        "MOVIES\\OPTIONS_MOVIE.AVI", "MOVIES\\OPTIONS_MOVIE_NEW.AVI",
        "MOVIES\\INTRO\\BBGLOGO_EN.AVI", "MOVIES\\INTRO\\MAKEOF_EN.AVI",
    };
    for (const char* language : {"EN", "FR", "GE", "IT", "SP", "SW"}) {
        names.emplace_back(std::string("MOVIES\\INTRO\\EALOGO_") + language + ".AVI");
    }
    for (const char* language : {"EN", "FR"}) {
        names.emplace_back(std::string("MOVIES\\INTRO\\NFSINTRO_") + language + ".AVI");
        names.emplace_back(std::string("MOVIES\\INTRO\\REWARD_") + language + ".AVI");
    }
    // Original ELF uses decimal track IDs (e.g. TRACKA11, TRACKB12).
    for (int track = 0; track < 100; ++track) {
        for (const char* pattern : {
                "TRACKS\\TRACKA%d.BUN", "TRACKS\\TRACKB%d.BUN", "TRACKS\\TRACKB%d.LZC",
                "TRACKS\\TEX%dLOCATION.BIN", "TRACKS\\TEX%dTRACK.BIN",
                "MARKERS\\MARKERS%d.BIN"}) {
            char value[96]{};
            std::snprintf(value, sizeof(value), pattern, track);
            names.emplace_back(value);
        }
    }
    return names;
}
}

ZDirArchive::ZDirArchive(const GameFileSystem& disc)
    : zzdata_(disc.Get("NFSHP2/ZZDATA.BIN").range) {
    const auto& index = disc.Get("NFSHP2/ZDIR.BIN").range;
    Require(index.Size() > 0 && index.Size() <= (32u << 20) && index.Size() % 12 == 0,
            "Invalid HP2 old-ZDIR index length " + std::to_string(index.Size()) +
            " (expected nonempty 12-byte records): " + disc.VolumeName());
    const auto indexBytes = index.Read(0, static_cast<std::size_t>(index.Size()));
    entries_.reserve(indexBytes.size() / 12);
    for (std::size_t offset = 0; offset < indexBytes.size(); offset += 12) {
        const auto hash = ReadU32(indexBytes.data() + offset);
        const auto sector = ReadU32(indexBytes.data() + offset + 4);
        const auto length = ReadU32(indexBytes.data() + offset + 8);
        const auto byteOffset = static_cast<std::uint64_t>(sector) * kSector;
        Require(Inside(byteOffset, length, zzdata_.Size()),
                "Truncated archive: ZDIR entry " + std::to_string(offset / 12) +
                " requires " + std::to_string(length) + " bytes at offset " +
                std::to_string(byteOffset) + ", but data size is " +
                std::to_string(zzdata_.Size()) + ": " + disc.VolumeName());
        const auto idx = entries_.size();
        entries_.push_back(ArchiveEntry{idx, hash, sector, length, {}});
        indexByHash_[hash].push_back(idx);
    }
    // File hashes are case-insensitive 33*x + ASCII, seeded with 0xffffffff.
    // Keep every matching name because hashes may collide and the index has aliases.
    for (const auto& name : DiscoverCandidateNames()) {
        const auto found = indexByHash_.find(PathHash(name));
        if (found == indexByHash_.end()) continue;
        const auto normalized = NormalizePath(name);
        for (const auto id : found->second) {
            auto& names = entries_[id].knownNames;
            if (std::find(names.begin(), names.end(), normalized) == names.end()) {
                names.push_back(normalized);
            }
        }
    }
}

const std::vector<std::size_t>& ZDirArchive::FindHash(std::uint32_t hash) const {
    static const std::vector<std::size_t> missing;
    const auto it = indexByHash_.find(hash);
    return it == indexByHash_.end() ? missing : it->second;
}

const std::vector<std::size_t>& ZDirArchive::Find(const std::string& archivePath) const {
    return FindHash(PathHash(archivePath));
}

FileRange ZDirArchive::Get(std::size_t index) const {
    Require(index < entries_.size(), "ZDIR index out of range");
    const auto& e = entries_[index];
    return zzdata_.Subrange(static_cast<std::uint64_t>(e.sectorOffset) * kSector, e.length);
}

FileRange ZDirArchive::GetUnique(const std::string& archivePath) const {
    const auto& matches = Find(archivePath);
    Require(!matches.empty(), "Resource hash not found for " + archivePath);
    const auto& first = entries_[matches.front()];
    const auto primary = Get(matches.front());
    if (matches.size() == 1) return primary;
    // A duplicate pair is immutable while the image is mounted. Verify each
    // distinct physical extent once; later opens must not read megabytes
    // again just to establish that identical archive aliases match.
    std::lock_guard<std::mutex> verify(verificationMutex_);
    if (verifiedDuplicateHashes_.count(first.nameHash)) return primary;
    // The disc archive contains two byte-identical copies of the entire
    // CARS/TEXTURES.BIN pack at different physical positions. A hash collision
    // must still fail, but duplicated content is a valid original resource.
    // Compare bounded blocks; never allocate both potentially huge ranges.
    constexpr std::size_t blockSize = 1024 * 1024;
    for (const auto id : matches) {
        const auto& entry = entries_[id];
        Require(entry.length == first.length,
                "Ambiguous resource hash (different lengths): " + archivePath);
        if (entry.sectorOffset == first.sectorOffset) continue;
        const auto candidate = Get(id);
        for (std::uint64_t offset = 0; offset < primary.Size(); offset += blockSize) {
            const auto length = static_cast<std::size_t>(std::min<std::uint64_t>(blockSize,primary.Size()-offset));
            Require(primary.Read(offset,length) == candidate.Read(offset,length),
                    "Ambiguous resource hash (different contents): " + archivePath);
        }
    }
    verifiedDuplicateHashes_.insert(first.nameHash);
    return primary;
}

bool ZDirArchive::CompInfo(std::size_t index, CompHeader& out) const {
    const auto& e = entries_.at(index);
    if (e.length < 16) return false;
    const auto bytes = Get(index).Read(0, 16);
    if (std::memcmp(bytes.data(), "COMP", 4) != 0) return false;
    out.version = ReadU32(bytes.data() + 4);
    out.uncompressedBytes = ReadU32(bytes.data() + 8);
    out.compressedBytes = ReadU32(bytes.data() + 12);
    Require(out.version == 0x1001 && out.compressedBytes == e.length &&
                out.uncompressedBytes > 0 && out.uncompressedBytes <= (128u << 20),
            "Unexpected COMP header at ZDIR index " + std::to_string(index));
    return true;
}

std::size_t ZDirArchive::ValidatePayloadHeaders() const {
    std::size_t compressed = 0;
    for (const auto& entry : entries_) {
        if (entry.length == 0) continue;
        const auto resource = Get(entry.index);
        const auto count = static_cast<std::size_t>(std::min<std::uint64_t>(resource.Size(), 32));
        (void)resource.Read(0, count);
        if (resource.Size() >= 32) (void)resource.Read(resource.Size() - 32, 32);
        CompHeader header{};
        if (CompInfo(entry.index, header)) ++compressed;
    }
    return compressed;
}

} // namespace hp2

#include "bware/inc/bFile.hpp"
#include "bware/inc/bChunk.hpp"
#include "bware/inc/bWare.hpp"

#include <algorithm>
#include <filesystem>
#include <memory>
#include <string>

namespace hp2 {
namespace {
namespace fs = std::filesystem;

std::string UpperAscii(const std::string& input) {
    std::string output = input;
    for (auto& ch : output) {
        const auto value = static_cast<unsigned char>(ch);
        if (value >= 'a' && value <= 'z') ch = static_cast<char>(value - 'a' + 'A');
    }
    return output;
}

fs::path LoosePath(const fs::path& root, const std::string& logicalName) {
    const auto normalized = NormalizePath(logicalName);
    fs::path result = root;
    auto begin = std::size_t{0};
    while (begin < normalized.size()) {
        const auto slash = normalized.find('/', begin);
        const auto end = slash == std::string::npos ? normalized.size() : slash;
        const auto component = normalized.substr(begin, end - begin);
        fs::path found;
        if (!fs::is_directory(result)) return {};
        for (const auto& entry : fs::directory_iterator(result)) {
            if (UpperAscii(entry.path().filename().u8string()) != component) continue;
            Require(!fs::is_symlink(entry.symlink_status()),
                    "Resource path is a symbolic link: " + entry.path().u8string());
            Require(found.empty(), "Case-insensitive duplicate resource path: " +
                    result.u8string() + "/" + component);
            found = entry.path();
        }
        if (found.empty()) return {};
        result = std::move(found);
        begin = end + 1;
    }
    return result;
}

std::vector<std::uint8_t> LoadDecoded(const FileRange& file,std::uint32_t maximumDecodedBytes) {
    Require(file.Size() <= (512ull << 20), "Decoded resource input exceeds 512 MiB");
    if (file.Size() >= 4 && file.Read(0, 4) ==
        std::vector<std::uint8_t>({'C','O','M','P'})) return DecodeComp(file,maximumDecodedBytes);
    return file.Read(0, static_cast<std::size_t>(file.Size()));
}
} // namespace

GameResources::GameResources(const fs::path& input, GameResourceSource source) {
    Require(!input.empty(), "No game resource source was selected");
    sourcePath_ = fs::absolute(input).lexically_normal();
    Require(fs::exists(sourcePath_), "Game resource source does not exist: " + sourcePath_.u8string());
    if (source == GameResourceSource::LooseDirectory) {
        Require(fs::is_directory(sourcePath_),
                "Loose resource source is not a directory: " + sourcePath_.u8string());
        looseRoot_ = sourcePath_;
        LoadLooseIndex();
        return;
    }
    if (source == GameResourceSource::ArchiveData) {
        Require(fs::is_regular_file(sourcePath_),
                "Archive data source must be a file: " + sourcePath_.u8string());
        const auto index = LoosePath(sourcePath_.parent_path(), "ZDIR.BIN");
        Require(!index.empty(), "ZDIR.BIN is required beside the archive data: " + sourcePath_.u8string());
        disc_ = std::make_unique<GameFileSystem>(index, sourcePath_);
    } else if (fs::is_regular_file(sourcePath_)) {
        const auto name = UpperAscii(sourcePath_.filename().u8string());
        if (name == "ZZDATA.BIN") {
            const auto index = LoosePath(sourcePath_.parent_path(), "ZDIR.BIN");
            Require(!index.empty(), "ZDIR.BIN is required beside the archive data: " + sourcePath_.u8string());
            disc_ = std::make_unique<GameFileSystem>(index, sourcePath_);
        } else if (name == "ZDIR.BIN") {
            const auto data = LoosePath(sourcePath_.parent_path(), "ZZDATA.BIN");
            Require(!data.empty(), "ZZDATA.BIN is required beside the archive index: " + sourcePath_.u8string());
            disc_ = std::make_unique<GameFileSystem>(sourcePath_, data);
        } else {
            disc_ = std::make_unique<GameFileSystem>(sourcePath_);
        }
    } else {
        Require(fs::is_directory(sourcePath_),
                "Game resource source is neither a file nor a directory: " + sourcePath_.u8string());
        auto index = LoosePath(sourcePath_, "ZDIR.BIN");
        auto data = LoosePath(sourcePath_, "ZZDATA.BIN");
        if (data.empty()) {
            index = LoosePath(sourcePath_, "NFSHP2/ZDIR.BIN");
            data = LoosePath(sourcePath_, "NFSHP2/ZZDATA.BIN");
        }
        if (!data.empty()) {
            Require(!index.empty(), "Archive data has no adjacent ZDIR.BIN: " + data.u8string());
            // The game needs the two physical archive owners, not handles for
            // every file under the chosen project/save/extraction directory.
            disc_ = std::make_unique<GameFileSystem>(index, data);
        } else {
            looseRoot_ = sourcePath_;
        }
    }
    if (disc_) archive_ = std::make_unique<ZDirArchive>(*disc_);
    else LoadLooseIndex();
}

void GameResources::LoadLooseIndex() {
    looseIndexPath_ = LoosePath(looseRoot_, "__archive/ZDIR.BIN");
    if (looseIndexPath_.empty()) return;
    const auto index = std::make_shared<RandomAccessFile>(looseIndexPath_);
    Require(index->Size() > 0 && index->Size() <= (32u << 20) && index->Size() % 12 == 0,
            "Invalid extracted old-ZDIR index length " + std::to_string(index->Size()) +
            " (expected nonempty 12-byte records): " + looseIndexPath_.u8string());
    const auto bytes = FileRange(index, 0, index->Size()).Read(0,
        static_cast<std::size_t>(index->Size()));
    for (std::size_t offset = 0; offset < bytes.size(); offset += 12) {
        const auto hash = ReadU32(bytes.data() + offset);
        const auto size = ReadU32(bytes.data() + offset + 8);
        const auto inserted = looseLengths_.emplace(hash, size);
        if (!inserted.second && inserted.first->second != size)
            looseAmbiguousHashes_.insert(hash);
    }
    // The extractor compares every original duplicate extent before publishing
    // the directory. Equal-content aliases share one physical file; conflicting
    // payloads are retained separately and their hashes must never be selected.
    const auto markerPath = LoosePath(looseRoot_, "__archive/AMBIGUOUS_HASHES.BIN");
    if (markerPath.empty()) return;
    const auto marker = std::make_shared<RandomAccessFile>(markerPath);
    Require(marker->Size() % 4 == 0 && marker->Size() <= looseLengths_.size() * 4ull,
            "Invalid extracted ambiguity table length: " + markerPath.u8string());
    const auto hashes = FileRange(marker, 0, marker->Size()).Read(0,
        static_cast<std::size_t>(marker->Size()));
    std::uint32_t previous = 0;
    for (std::size_t offset = 0; offset < hashes.size(); offset += 4) {
        const auto hash = ReadU32(hashes.data() + offset);
        Require((offset == 0 || hash > previous) && looseLengths_.count(hash) != 0,
                "Invalid extracted ambiguity table hash/order: " + markerPath.u8string());
        looseAmbiguousHashes_.insert(hash);
        previous = hash;
    }
}

PhysicalResource GameResources::OpenPhysical(const std::string& logicalName) const {
    auto found=TryOpenPhysical(logicalName);
    if (!found)logResourceSource("resource.missing",logicalName,sourcePath_,0,0,false);
    Require(found.has_value(), "Game resource not found: " + logicalName +
            " (source " + sourcePath_.u8string() + ")");
    return std::move(*found);
}

std::optional<PhysicalResource> GameResources::TryOpenPhysical(const std::string& logicalName) const {
    if (archive_) {
        const auto& matches=archive_->Find(logicalName);
        if (matches.empty())return std::nullopt;
        auto range=archive_->GetUnique(logicalName);
        const auto& entry=archive_->Entries().at(matches.front());
        logResourceSource("resource.source",logicalName,sourcePath_,entry.nameHash,range.Size(),false,
            static_cast<std::int64_t>(entry.index),std::uint64_t(entry.sectorOffset)*kSectorSize);
        return PhysicalResource{std::move(range),false};
    }
    const auto hash = PathHash(logicalName);
    Require(looseAmbiguousHashes_.count(hash) == 0,
            "Ambiguous extracted archive hash for " + logicalName +
            " (index " + looseIndexPath_.u8string() + ")");
    const auto expected = looseLengths_.find(hash);
    auto path = LoosePath(looseRoot_, logicalName);
    bool expanded = false;
    if (path.empty() && expected != looseLengths_.end()) {
        std::string hashedName = "__Unknown/00000000.bin";
        constexpr char hexadecimal[] = "0123456789ABCDEF";
        for (unsigned digit = 0; digit < 8; ++digit)
            hashedName[10 + digit] = hexadecimal[(hash >> (28 - digit * 4)) & 15u];
        path = LoosePath(looseRoot_, hashedName);
    }
    if (path.empty()) {
        const auto normalized = NormalizePath(logicalName);
        if (normalized.size() > 4 &&
            normalized.compare(normalized.size() - 4, 4, ".LZC") == 0) {
            auto fallback = normalized;
            fallback.replace(fallback.size() - 4, 4, ".BUN");
            path = LoosePath(looseRoot_, fallback);
            expanded = !path.empty();
        }
    }
    if (path.empty())return std::nullopt;
    Require(fs::is_regular_file(path),"Game resource is not a physical file: " + logicalName);
    auto file = std::make_shared<RandomAccessFile>(path);
    if (expected != looseLengths_.end() && !expanded) {
        Require(file->Size() == expected->second,
                "Extracted resource size mismatch: " + path.u8string() + " for " +
                logicalName + "; ZDIR expects " + std::to_string(expected->second) +
                " bytes, found " + std::to_string(file->Size()));
    }
    logResourceSource("resource.source",logicalName,path,hash,file->Size(),expanded);
    return PhysicalResource{FileRange(file, 0, file->Size()), expanded};
}

std::vector<std::uint8_t> GameResources::Load(const std::string& logicalName,std::uint32_t maximumDecodedBytes) const {
    return LoadDecoded(OpenPhysical(logicalName).range,maximumDecodedBytes);
}


} // namespace hp2

// Native installer and add-only content receipts. Original archives remain
// immutable; installation preserves their exact compressed bytes and index.
namespace hp2 {
namespace {
constexpr const char* InstallReceipt="NFSHP2_INSTALLATION.TXT";
constexpr const char* InstallRootReceipt="NFSHP2_INSTALL_ROOT.TXT";
constexpr const char* InstallDesktopReceipt="NFSHP2_DESKTOP.TXT";
#ifdef _WIN32
fs::path InstallExecutablePath();
#endif
bool KeepInstallerFile(const std::string& name)
{return name=="NFSHP2.EXE" || name=="SDL2.DLL" || name=="SDL2-LICENSE.TXT" || name.compare(0,7,"ADDONS/")==0;}
struct InstalledFile {std::string path;std::uint64_t size{},hash{};};
std::string InstallSafeName(const std::string& name)
{
    Require(!name.empty() && name.size()<240,"Invalid installation filename");
    Require(name.find_first_of(":\\\r\n\t\"<>|?*")==std::string::npos,
        "Unsafe installation filename: "+name);
    const auto normalized=NormalizePath(name);
    std::istringstream parts(normalized);std::string part;
    while(std::getline(parts,part,'/')) {
        Require(!part.empty() && part!="." && part!=".." && part.back()!='.' && part.back()!=' ',
            "Installation path escapes its owner: "+name);
        const auto stem=part.substr(0,part.find('.'));
        Require(stem!="CON" && stem!="PRN" && stem!="AUX" && stem!="NUL" &&
            !(stem.size()==4 && (stem.compare(0,3,"COM")==0 || stem.compare(0,3,"LPT")==0) && stem[3]>='0' && stem[3]<='9'),
            "Reserved installation filename: "+name);
    }
    Require(name.front()!='/' && normalized==name,"Installation path must use canonical relative names: "+name);
    return normalized;
}
void InstallCheckPath(const fs::path& path)
{
    auto absolute=fs::absolute(path).lexically_normal();fs::path current;
    for(const auto& part:absolute) {
        current/=part;std::error_code error;
        const auto status=fs::symlink_status(current,error);
        if(error || !fs::exists(status))continue;
        Require(!fs::is_symlink(status),"Installation cannot traverse a symbolic link: "+current.u8string());
#ifdef _WIN32
        const auto flags=GetFileAttributesW(current.c_str());
        Require(flags==INVALID_FILE_ATTRIBUTES || !(flags&FILE_ATTRIBUTE_REPARSE_POINT),
            "Installation cannot traverse a reparse point: "+current.u8string());
#endif
    }
}
fs::path InstallPath(const fs::path& root,const std::string& name)
{
    auto path=root/fs::u8path(InstallSafeName(name));InstallCheckPath(path);return path;
}
std::uint64_t InstallHash(const fs::path& path)
{
    std::ifstream stream(path,std::ios::binary);Require(bool(stream),"Could not verify "+path.u8string());
    std::array<char,65536> bytes{};std::uint64_t hash=UINT64_C(14695981039346656037);
    while(stream) {stream.read(bytes.data(),bytes.size());for(std::streamsize i=0;i<stream.gcount();++i)hash=(hash^static_cast<unsigned char>(bytes[static_cast<std::size_t>(i)]))*UINT64_C(1099511628211);}
    Require(stream.eof() && !stream.bad(),"File verification failed: "+path.u8string());return hash;
}
void InstallNotify(const NativeInstallCallback& callback,const NativeInstallProgress& progress)
{if(callback && !callback(progress))throw std::runtime_error("Installation cancelled");}
void WriteInstallReceipt(const fs::path& file,const std::vector<InstalledFile>& files)
{
    std::ofstream stream(file,std::ios::binary|std::ios::trunc);Require(bool(stream),"Could not write installation receipt");
    stream<<"NFSHP2_FILES 1\n";
    for(const auto& row:files)stream<<std::quoted(row.path)<<' '<<row.size<<' '<<row.hash<<'\n';
    stream.flush();Require(bool(stream),"Installation receipt write failed");
}
std::vector<InstalledFile> ReadInstallReceipt(const fs::path& root,const fs::path& file,bool checkTargets=true)
{
    InstallCheckPath(file);std::ifstream stream(file,std::ios::binary);std::string line;
    Require(bool(std::getline(stream,line)) && line=="NFSHP2_FILES 1","Invalid installation receipt");
    std::vector<InstalledFile> files;std::set<std::string> names;
    while(std::getline(stream,line)) {
        Require(files.size()<1000000 && line.size()<1024,"Installation receipt exceeds safe bounds");
        std::istringstream row(line);InstalledFile entry;std::string tail;
        Require(bool(row>>std::quoted(entry.path)>>entry.size>>entry.hash) && !(row>>tail),"Malformed installation receipt");
        if(checkTargets)(void)InstallPath(root,entry.path);else (void)InstallSafeName(entry.path);
        Require(entry.path!="SAVES" && entry.path.compare(0,6,"SAVES/")!=0 && names.insert(entry.path).second,
            "Receipt contains a protected or duplicate path");
        files.push_back(std::move(entry));
    }
    Require(stream.eof() && !stream.bad(),"Installation receipt read failed");return files;
}
bool InstallSamePath(const fs::path& a,const fs::path& b)
{
    const auto left=fs::absolute(a).lexically_normal(),right=fs::absolute(b).lexically_normal();
#ifdef _WIN32
    return CompareStringOrdinal(left.c_str(),-1,right.c_str(),-1,TRUE)==CSTR_EQUAL;
#else
    return left==right;
#endif
}
bool InstallInside(const fs::path& path,const fs::path& root)
{
    const auto child=fs::absolute(path).lexically_normal(),owner=fs::absolute(root).lexically_normal();
    auto a=child.begin(),b=owner.begin();
    for(;b!=owner.end();++a,++b) {
        if(a==child.end())return false;
#ifdef _WIN32
        if(CompareStringOrdinal(a->c_str(),-1,b->c_str(),-1,TRUE)!=CSTR_EQUAL)return false;
#else
        if(*a!=*b)return false;
#endif
    }
    return a!=child.end();
}
std::vector<std::string> InstallPreexisting(const fs::path& root)
{
    InstallCheckPath(root);std::vector<std::string> result;
    if(fs::exists(root))for(const auto& item:fs::directory_iterator(root))result.push_back(item.path().filename().u8string());
    return result;
}
void WriteInstallRootReceipt(const fs::path& file,const std::vector<std::string>& protectedEntries)
{
    std::ofstream out(file,std::ios::binary|std::ios::trunc);Require(bool(out),"Could not record installation ownership");
    out<<"NFSHP2_ROOT 1\n";
    for(const auto& name:protectedEntries)out<<std::quoted(name)<<'\n';
    out.flush();Require(bool(out),"Installation ownership write failed");
}
std::set<std::string> ReadInstallRootReceipt(const fs::path& root)
{
    InstallCheckPath(root/InstallRootReceipt);std::ifstream input(root/InstallRootReceipt,std::ios::binary);std::string line;
    Require(bool(std::getline(input,line)) && line=="NFSHP2_ROOT 1","Invalid installation root ownership");
    std::set<std::string> entries;
    while(std::getline(input,line)) {
        std::istringstream row(line);std::string name,tail;
        Require(line.size()<32768 && entries.size()<100000 && bool(row>>std::quoted(name)) && !(row>>tail) &&
            !name.empty() && name!="." && name!=".." && name.find_first_of("/\\:\r\n")==std::string::npos,
            "Invalid protected installation entry");
        entries.insert(UpperAscii(name));
    }
    Require(input.eof() && !input.bad(),"Installation ownership read failed");return entries;
}
#ifdef _WIN32
class InstallCom {
public:
    InstallCom():result_(CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED)) {
        Require(SUCCEEDED(result_) || result_==RPC_E_CHANGED_MODE,"Could not initialize Windows shortcut services");
    }
    ~InstallCom(){if(SUCCEEDED(result_))CoUninitialize();}
private:HRESULT result_;
};
template<class T> struct InstallComDelete {void operator()(T* value)const {if(value)value->Release();}};
template<class T> using InstallComPtr=std::unique_ptr<T,InstallComDelete<T>>;
InstallComPtr<IShellLinkW> InstallNewLink()
{
    IShellLinkW* value{};Require(SUCCEEDED(CoCreateInstance(CLSID_ShellLink,nullptr,CLSCTX_INPROC_SERVER,IID_IShellLinkW,reinterpret_cast<void**>(&value))),"Could not create Windows shortcut");
    return InstallComPtr<IShellLinkW>(value);
}
InstallComPtr<IPersistFile> InstallLinkFile(IShellLinkW* link)
{
    IPersistFile* value{};Require(SUCCEEDED(link->QueryInterface(IID_IPersistFile,reinterpret_cast<void**>(&value))),"Shortcut persistence is unavailable");
    return InstallComPtr<IPersistFile>(value);
}
constexpr const wchar_t* InstallShortcutDescription=L"NFSHP2 native installation";
fs::path InstallDesktop(const NativeInstallOptions& options)
{
    if(!options.desktopDirectory.empty())return fs::absolute(options.desktopDirectory).lexically_normal();
    PWSTR desktop{};const auto result=SHGetKnownFolderPath(FOLDERID_Desktop,0,nullptr,&desktop);
    const fs::path path=SUCCEEDED(result) && desktop?fs::path(desktop):fs::path();CoTaskMemFree(desktop);
    Require(!path.empty(),"Windows Desktop folder is unavailable");return path;
}
bool InstallShortcutMatches(const fs::path& path,const fs::path& root)
{
    const auto flags=GetFileAttributesW(path.c_str());
    if(flags==INVALID_FILE_ATTRIBUTES || (flags&(FILE_ATTRIBUTE_REPARSE_POINT|FILE_ATTRIBUTE_DIRECTORY)))return false;
    auto link=InstallNewLink();auto file=InstallLinkFile(link.get());
    if(FAILED(file->Load(path.c_str(),STGM_READ)))return false;
    std::array<wchar_t,32768> target{},working{};std::array<wchar_t,512> description{},arguments{};
    return SUCCEEDED(link->GetPath(target.data(),static_cast<int>(target.size()),nullptr,SLGP_RAWPATH)) &&
        SUCCEEDED(link->GetWorkingDirectory(working.data(),static_cast<int>(working.size()))) &&
        SUCCEEDED(link->GetDescription(description.data(),static_cast<int>(description.size()))) &&
        SUCCEEDED(link->GetArguments(arguments.data(),static_cast<int>(arguments.size()))) && !arguments[0] &&
        std::wcscmp(description.data(),InstallShortcutDescription)==0 &&
        InstallSamePath(target.data(),root/"NFSHP2.EXE") && InstallSamePath(working.data(),root);
}
class InstallDesktopShortcut {
public:
    InstallDesktopShortcut(const fs::path& root,const NativeInstallOptions& options):root_(fs::absolute(root).lexically_normal()) {
        const auto desktop=InstallDesktop(options);fs::create_directories(desktop);
        for(unsigned number=1;number<1000;++number) {
            path_=desktop/(number==1?L"Need for Speed Hot Pursuit 2.lnk":L"Need for Speed Hot Pursuit 2 ("+std::to_wstring(number)+L").lnk");
            if(fs::exists(path_)){if(InstallShortcutMatches(path_,root_))return;continue;}
            std::array<wchar_t,MAX_PATH> temporary{};
            Require(GetTempFileNameW(desktop.c_str(),L"nfs",0,temporary.data())!=0,"Could not stage Desktop shortcut");
            const fs::path temp(temporary.data());
            try {
                auto link=InstallNewLink();const auto executable=root_/"NFSHP2.EXE";
                Require(SUCCEEDED(link->SetPath(executable.c_str())) && SUCCEEDED(link->SetWorkingDirectory(root_.c_str())) &&
                    SUCCEEDED(link->SetDescription(InstallShortcutDescription)) && SUCCEEDED(link->SetIconLocation(executable.c_str(),0)),"Could not configure Desktop shortcut");
                auto file=InstallLinkFile(link.get());Require(SUCCEEDED(file->Save(temp.c_str(),TRUE)),"Could not write Desktop shortcut");
                if(MoveFileExW(temp.c_str(),path_.c_str(),0)){created_=true;return;}
                const auto error=GetLastError();fs::remove(temp);
                Require(error==ERROR_ALREADY_EXISTS || error==ERROR_FILE_EXISTS,"Could not publish Desktop shortcut");
            }catch(...){std::error_code ignored;fs::remove(temp,ignored);throw;}
        }
        throw std::runtime_error("No available Desktop shortcut name");
    }
    ~InstallDesktopShortcut(){try {if(created_ && !committed_){std::error_code ignored;if(InstallShortcutMatches(path_,root_))fs::remove(path_,ignored);}}catch(...) {}}
    void WriteReceipt(const fs::path& file)const {
        std::ofstream out(file,std::ios::binary|std::ios::trunc);out<<"NFSHP2_DESKTOP 1\n"<<std::quoted(path_.u8string())<<'\n';out.flush();
        Require(bool(out),"Could not record Desktop shortcut ownership");
    }
    void Commit(){committed_=true;}
private:InstallCom com_;fs::path root_,path_;bool created_{},committed_{};
};
void RemoveInstallDesktopShortcut(const fs::path& root,const NativeInstallOptions& options)
{
    const auto receipt=root/InstallDesktopReceipt;if(!fs::exists(receipt))return;InstallCheckPath(receipt);
    std::ifstream input(receipt,std::ios::binary);std::string header,name,tail;
    Require(bool(std::getline(input,header)) && header=="NFSHP2_DESKTOP 1" && bool(input>>std::quoted(name)) && !(input>>tail),"Invalid Desktop shortcut ownership");
    const auto path=fs::u8path(name);InstallCom com;
    if((options.desktopDirectory.empty() || InstallSamePath(path.parent_path(),InstallDesktop(options))) &&
        UpperAscii(path.extension().u8string())==".LNK" && InstallShortcutMatches(path,root))fs::remove(path);
}
#else
void RemoveInstallDesktopShortcut(const fs::path&,const NativeInstallOptions&){}
#endif
class InstallTransaction {
public:
    explicit InstallTransaction(fs::path root):root_(fs::absolute(root).lexically_normal()) {
        InstallCheckPath(root_);fs::create_directories(root_);
        for(unsigned attempt=0;attempt<100;++attempt) {
            const auto suffix=std::chrono::steady_clock::now().time_since_epoch().count();
            stage_=root_/fs::u8path(".NFSHP2-STAGING-"+std::to_string(suffix)+"-"+std::to_string(attempt));
            if(fs::create_directory(stage_))return;
        }
        throw std::runtime_error("Could not create installation staging directory");
    }
    ~InstallTransaction() {
        std::error_code error;
        if(!committed_)for(const auto& name:published_)fs::remove(root_/fs::u8path(name),error);
        fs::remove_all(stage_,error); // Only the uniquely created private stage.
    }
    void Add(const std::string& name,const FileRange& source,NativeInstallProgress& progress,const NativeInstallCallback& callback) {
        Require(names_.insert(name).second,"Duplicate installation destination: "+name);
        const auto target=InstallPath(root_,name);Require(!fs::exists(target),"Installation will not replace an existing file: "+target.u8string());
        const auto output=InstallPath(stage_,name);fs::create_directories(output.parent_path());
        std::ofstream stream(output,std::ios::binary|std::ios::trunc);Require(bool(stream),"Could not create "+output.u8string());
        std::vector<std::uint8_t> buffer(1024*1024);progress.filename=name;++progress.file;
        InstallNotify(callback,progress);
        for(std::uint64_t offset=0;offset<source.Size();) {
            const auto count=static_cast<std::size_t>(std::min<std::uint64_t>(buffer.size(),source.Size()-offset));
            source.Read(offset,buffer.data(),count);stream.write(reinterpret_cast<const char*>(buffer.data()),static_cast<std::streamsize>(count));
            Require(bool(stream),"Write failed (check free disk space): "+output.u8string());
            offset+=count;progress.completed+=count;InstallNotify(callback,progress);
        }
        stream.close();Require(!stream.fail(),"Could not finish "+output.u8string());
        files_.push_back({name,source.Size(),InstallHash(output)});
    }
    void AddFile(const std::string& name,const fs::path& source,NativeInstallProgress& progress,const NativeInstallCallback& callback) {
        InstallCheckPath(source);auto file=std::make_shared<RandomAccessFile>(source);Add(name,FileRange(file,0,file->Size()),progress,callback);
    }
    void Adopt(const std::string& name) {
        Require(names_.insert(name).second,"Duplicate adopted installation file");const auto path=InstallPath(root_,name);
        Require(fs::is_regular_file(path),"Adopted installation file disappeared");files_.push_back({name,fs::file_size(path),InstallHash(path)});adopted_.insert(name);
    }
    const fs::path& StagingDirectory()const{return stage_;}
    void Commit(const std::string& receipt) {
        const auto receiptPath=InstallPath(root_,receipt);Require(!fs::exists(receiptPath),"Content is already installed");
        fs::create_directories(receiptPath.parent_path());
        for(const auto& row:files_) {
            const auto target=InstallPath(root_,row.path);fs::create_directories(target.parent_path());
            if(adopted_.count(row.path)) {
                Require(fs::is_regular_file(target) && fs::file_size(target)==row.size && InstallHash(target)==row.hash,"Adopted installation file changed during installation");continue;
            }
            Require(!fs::exists(target),"Another file appeared during installation: "+row.path);
            fs::rename(InstallPath(stage_,row.path),target);published_.push_back(row.path);
        }
        const auto temporary=stage_/"RECEIPT";WriteInstallReceipt(temporary,files_);
        fs::rename(temporary,receiptPath);committed_=true;
    }
private:
    fs::path root_,stage_;std::vector<InstalledFile> files_;std::set<std::string> names_,adopted_;std::vector<std::string> published_;bool committed_{};
};
void RemoveInstalledFiles(const fs::path& root,const fs::path& receipt,const NativeInstallCallback& callback)
{
    const auto removing=fs::u8path(receipt.u8string()+".REMOVING");
    const auto source=fs::exists(receipt)?receipt:removing;
    const auto files=ReadInstallReceipt(root,source);
    // Validate the entire owned set before deleting anything. Edited content
    // and unrelated files are never removed as part of uninstall.
    NativeInstallProgress verification;verification.files=files.size();
    for(const auto& row:files) {
        verification.filename="Checking "+row.path;InstallNotify(callback,verification);++verification.file;
        if(KeepInstallerFile(row.path))continue;
        const auto path=InstallPath(root,row.path);
        if(fs::exists(path))Require(fs::is_regular_file(path) && fs::file_size(path)==row.size && InstallHash(path)==row.hash,
            "Owned file was modified; preserve it or move it before uninstall: "+row.path);
    }
    if(source==receipt) {Require(!fs::exists(removing),"An earlier removal is still pending");fs::rename(receipt,removing);}
    NativeInstallProgress progress;progress.files=files.size();
    for(const auto& row:files)progress.total+=row.size;
    for(const auto& row:files) {
        progress.filename=row.path;if(callback)(void)callback(progress);
        // Keep the running launcher and its DLLs; removing the game data is
        // sufficient to make the next launch enter the installer.
        if(!KeepInstallerFile(row.path))fs::remove(InstallPath(root,row.path));
        progress.completed+=row.size;++progress.file;
    }
    fs::remove(removing);
    // Receipts own files, never whole directory trees. Prune only empty
    // parents of those validated paths; keep every unrelated file/folder.
    const auto boundary=fs::canonical(root);
    for(const auto& row:files) {
        auto parent=InstallPath(boundary,row.path).parent_path();
        while(parent!=boundary && !parent.empty()) {
            const auto relative=parent.lexically_relative(boundary);
            Require(!relative.empty() && *relative.begin()!=fs::path(".."),"Owned directory escaped the install root");
            InstallCheckPath(parent);
            if(!fs::exists(parent) || !fs::is_directory(parent) || !fs::is_empty(parent))break;
            fs::remove(parent);parent=parent.parent_path();
        }
    }
}
void RemoveNativeInstallation(const fs::path& directory,const NativeInstallCallback& callback,const NativeInstallOptions& options,
    const std::vector<fs::path>& retained={})
{
    InstallCheckPath(directory);const auto root=fs::canonical(directory);
    Require(root!=root.root_path(),"An installation cannot own a filesystem root");
    const auto receipt=root/InstallReceipt,removing=fs::u8path(receipt.u8string()+".REMOVING");
    const auto active=fs::exists(receipt)?receipt:removing;
    const auto files=ReadInstallReceipt(root,active,false);std::set<std::string> owned;
    for(const auto& file:files)owned.insert(file.path);
    owned.insert(InstallReceipt);owned.insert(std::string(InstallReceipt)+".REMOVING");
    // Legacy roots lack an initial ownership snapshot. Remove only their
    // receipts' files, never infer ownership of an ISO's containing folder.
    auto protectedEntries=fs::exists(root/InstallRootReceipt)?ReadInstallRootReceipt(root):std::set<std::string>{};
    const bool fullCleanup=fs::exists(root/InstallRootReceipt);
    if(!fullCleanup)for(const auto& item:fs::directory_iterator(root))protectedEntries.insert(UpperAscii(item.path().filename().u8string()));
    const auto addons=root/"__ADDONS";InstallCheckPath(addons);
    if(fs::is_directory(addons))for(const auto& entry:fs::directory_iterator(addons)) {
        const auto name=UpperAscii(entry.path().filename().u8string());
        if(name.size()>=6 && (name.compare(name.size()-6,6,".FILES")==0 ||
            (name.size()>=14 && name.compare(name.size()-14,14,".FILES.REMOVING")==0))) {
            for(const auto& file:ReadInstallReceipt(root,entry.path(),false))owned.insert(file.path);
            owned.insert(NormalizePath(entry.path().lexically_relative(root).generic_u8string()));
        }
    }
    std::vector<fs::path> nodes;
    const auto retain=[&](const fs::path& path){return std::any_of(retained.begin(),retained.end(),[&](const auto& keep){return InstallSamePath(path,keep) || InstallInside(path,keep);});};
    const auto retainsChild=[&](const fs::path& path){return std::any_of(retained.begin(),retained.end(),[&](const auto& keep){return InstallInside(keep,path);});};
    const auto collect=[&](const auto& self,const fs::path& path,bool protect)->void {
        Require(InstallInside(path,root),"Uninstall entry escaped its installation");
        if(retain(path))return;
        const auto relative=NormalizePath(path.lexically_relative(root).generic_u8string());
        if(protect && !owned.count(relative)) {
            const auto prefix=relative+"/";const auto first=owned.lower_bound(prefix);
            if(first==owned.end() || first->compare(0,prefix.size(),prefix)!=0)return;
        }
        const auto status=fs::symlink_status(path);bool link=fs::is_symlink(status);
#ifdef _WIN32
        const auto attributes=GetFileAttributesW(path.c_str());
        link=link || (attributes!=INVALID_FILE_ATTRIBUTES && (attributes&FILE_ATTRIBUTE_REPARSE_POINT));
#endif
        if(fs::is_directory(status) && !link)for(const auto& child:fs::directory_iterator(path))self(self,child.path(),protect);
        if((!protect || owned.count(relative)) && !retainsChild(path))nodes.push_back(path);
    };
    for(const auto& entry:fs::directory_iterator(root)) {
        const auto name=UpperAscii(entry.path().filename().u8string());
        if(name=="SAVES")continue;
        collect(collect,entry.path(),protectedEntries.count(name)!=0);
    }
    NativeInstallProgress progress;progress.files=nodes.size();
    for(const auto& path:nodes) {
        progress.filename="Checking "+path.lexically_relative(root).generic_u8string();InstallNotify(callback,progress);++progress.file;
        InstallCheckPath(path.parent_path());
    }
    if(active==receipt){Require(!fs::exists(removing),"An earlier removal is still pending");fs::rename(receipt,removing);}
    RemoveInstallDesktopShortcut(root,options);
    progress.file=0;
    std::vector<fs::path> directories,addonReceipts;
    for(const auto& path:nodes) {
        const auto relative=NormalizePath(path.lexically_relative(root).generic_u8string());
        if(relative==InstallReceipt || relative==std::string(InstallReceipt)+".REMOVING" || relative==InstallRootReceipt || relative==InstallDesktopReceipt)continue;
        if(relative.compare(0,9,"__ADDONS/")==0 && (path.extension()==".FILES" || path.extension()==".REMOVING")){addonReceipts.push_back(path);continue;}
        const auto status=fs::symlink_status(path);bool realDirectory=fs::is_directory(status) && !fs::is_symlink(status);
#ifdef _WIN32
        const auto currentAttributes=GetFileAttributesW(path.c_str());
        realDirectory=realDirectory && (currentAttributes==INVALID_FILE_ATTRIBUTES || !(currentAttributes&FILE_ATTRIBUTE_REPARSE_POINT));
#endif
        if(realDirectory){directories.push_back(path);continue;}
        progress.filename=path.lexically_relative(root).generic_u8string();if(callback)(void)callback(progress);
        InstallCheckPath(path.parent_path());
#ifdef _WIN32
        const auto attributes=GetFileAttributesW(path.c_str());
        if(attributes!=INVALID_FILE_ATTRIBUTES && (attributes&FILE_ATTRIBUTE_READONLY) && !(attributes&FILE_ATTRIBUTE_REPARSE_POINT))
            Require(SetFileAttributesW(path.c_str(),attributes&~FILE_ATTRIBUTE_READONLY)!=0,"Could not remove read-only installed file");
#endif
        fs::remove(path);++progress.file;
    }
    for(const auto& path:addonReceipts){InstallCheckPath(path.parent_path());fs::remove(path);}
    for(const auto& path:directories){InstallCheckPath(path.parent_path());fs::remove(path);}
    for(const auto& name:owned) {
        auto parent=(root/fs::u8path(name)).parent_path();
        while(InstallInside(parent,root)) {
            if(retain(parent))break;
            InstallCheckPath(parent);
            if(!fs::exists(parent) || !fs::is_directory(parent) || !fs::is_empty(parent))break;
            fs::remove(parent);parent=parent.parent_path();
        }
    }
    // Keep ownership and the resumable base receipt until all payload
    // removal succeeds. A failure never turns a shared ISO folder into an
    // unprotected tree on the next uninstall attempt.
    fs::remove(root/InstallDesktopReceipt);fs::remove(root/InstallRootReceipt);
    fs::remove(removing);
    // An empty root has no remaining user data; otherwise only protected
    // pre-existing entries and Saves remain. Never follow a junction.
    if(fs::is_empty(root))fs::remove(root);
}
std::string AddonId(const std::string& id) {
    Require(!id.empty() && id.size()<=40 && id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_-")==std::string::npos,"Invalid addon ID");return id;
}
std::string AddonReceipt(const std::string& id) {return "__ADDONS/"+UpperAscii(AddonId(id))+".FILES";}
}

bool nativeGameInstalled(const fs::path& directory)
{
    try {
        if(!fs::is_regular_file(directory/InstallReceipt))return false;
        for(const auto& file:ReadInstallReceipt(directory,directory/InstallReceipt)) {
            if(KeepInstallerFile(file.path))continue;
            const auto path=InstallPath(directory,file.path);
            if(!fs::is_regular_file(path) || fs::file_size(path)!=file.size)return false;
        }
        return fs::is_regular_file(directory/"GLOBAL/GLOBALB.LZC") || fs::is_regular_file(directory/"GLOBAL/GLOBALB.BUN");
    }catch(const std::exception&) {return false;}
}
void installNativeGameIso(const fs::path& image,const fs::path& destination,const fs::path& executable,const NativeInstallCallback& callback,const NativeInstallOptions& options)
{
    GameFileSystem disc(image);Require(disc.IsImage(),"Installation requires an ISO image");ZDirArchive archive(disc);
    Require(!archive.Find("GLOBAL/GLOBALB.LZC").empty() || !archive.Find("GLOBAL/GLOBALB.BUN").empty(),"ISO has no game GLOBAL catalogue");
    static constexpr const char* known[]={
#include "tools/archive/KnownNames.inc"
    };
    std::map<std::uint32_t,std::string> names;
    for(const auto* name:known) {
        const auto normalized=NormalizePath(name);const auto hash=PathHash(normalized);
        const auto found=names.emplace(hash,normalized);Require(found.second || found.first->second==normalized,"Installation name dictionary collision");
    }
    std::map<std::string,FileRange> work;
    for(const auto& entry:archive.Entries()) {
        const auto found=names.find(entry.nameHash);char hash[32]{};std::snprintf(hash,sizeof(hash),"__UNKNOWN/%08X.BIN",entry.nameHash);
        const auto name=found==names.end()?std::string(hash):found->second;
        if(work.count(name))continue;
        // Duplicate authored hashes must contain identical bytes; never pick
        // a different payload silently or drop a conflicting archive record.
        if(found!=names.end())work.emplace(InstallSafeName(name),archive.GetUnique(name));
        else {
            const auto& aliases=archive.FindHash(entry.nameHash);const auto first=archive.Get(aliases.front());
            for(const auto index:aliases) {
                const auto candidate=archive.Get(index);Require(candidate.Size()==first.Size(),"Ambiguous unknown archive ID");
                for(std::uint64_t offset=0;offset<first.Size();offset+=1024*1024) {
                    const auto count=static_cast<std::size_t>(std::min<std::uint64_t>(1024*1024,first.Size()-offset));
                    Require(first.Read(offset,count)==candidate.Read(offset,count),"Ambiguous unknown archive payload");
                }
            }
            work.emplace(name,first);
        }
    }
    work.emplace("__ARCHIVE/ZDIR.BIN",disc.Get("NFSHP2/ZDIR.BIN").range);
    const auto oldReceipt=destination/InstallReceipt;
    if(fs::is_regular_file(oldReceipt) || fs::is_regular_file(fs::u8path(oldReceipt.u8string()+".REMOVING"))) {
        // Repair uses the same ownership cleanup, but its source ISO and
        // source/current host must remain readable/loaded until the new
        // transaction adopts them. Normal uninstall has no retained paths.
        const auto root=fs::absolute(destination).lexically_normal();std::vector<fs::path> retained;
        const auto keep=[&](const fs::path& path){if(fs::exists(path) && InstallInside(path,root)){InstallCheckPath(path);retained.push_back(fs::absolute(path).lexically_normal());}};
        keep(image);keep(executable);keep(executable.parent_path()/"SDL2.DLL");keep(executable.parent_path()/"SDL2-LICENSE.TXT");keep(executable.parent_path()/"Addons");
#ifdef _WIN32
        const auto running=InstallExecutablePath();keep(running);keep(running.parent_path()/"SDL2.DLL");keep(running.parent_path()/"SDL2-LICENSE.TXT");
#endif
        RemoveNativeInstallation(destination,callback,options,retained);
    }
    std::vector<std::pair<std::string,fs::path>> additional;std::vector<std::string> adopted;
    for(const auto* name:{"NFSHP2.EXE","SDL2.DLL","SDL2-LICENSE.TXT"}) {
        const auto source=std::string(name)=="NFSHP2.EXE"?executable:executable.parent_path()/name;
        if(!fs::is_regular_file(source))continue;
        const auto target=InstallPath(destination,name);
        if(fs::exists(target)) {
            Require(fs::equivalent(target,source) || (fs::file_size(target)==fs::file_size(source) && InstallHash(target)==InstallHash(source)),"Destination contains another launcher or DLL");
            adopted.push_back(name);
            continue;
        }
        additional.emplace_back(name,source);
    }
    for(const auto& package:availableNativeAddons(executable.parent_path())) {
        // Distribution folder names may evolve while the manifest/installed
        // receipt ID remains stable. New installs always publish PC Tracks.
        const auto folder=package.id=="pc-alpine"?std::string("pc-tracks"):package.source.filename().generic_u8string();
        auto files=package.files;files.push_back("NFSHP2_ADDON.TXT");
        for(const auto& file:files) {
            const auto source=InstallPath(package.source,file);InstallCheckPath(source);
            Require(fs::is_regular_file(source),"Addon distribution payload is missing");
            const auto name="ADDONS/"+NormalizePath(folder+"/"+file);
            const auto target=InstallPath(destination,name);
            if(fs::is_regular_file(target) && fs::file_size(target)==fs::file_size(source) && InstallHash(target)==InstallHash(source)){adopted.push_back(name);continue;}
            additional.emplace_back(name,source);
        }
    }
    const auto preexisting=InstallPreexisting(destination);
    InstallTransaction transaction(destination);NativeInstallProgress progress;progress.files=work.size()+additional.size();
    for(const auto& item:work)progress.total+=item.second.Size();
    for(const auto& item:additional)progress.total+=fs::file_size(item.second);
    for(const auto& item:work)transaction.Add(item.first,item.second,progress,callback);
    for(const auto& item:additional)transaction.AddFile(item.first,item.second,progress,callback);
    for(const auto& name:adopted)transaction.Adopt(name);
    const auto ownership=transaction.StagingDirectory()/"ROOT";WriteInstallRootReceipt(ownership,preexisting);
    ++progress.files;progress.total+=fs::file_size(ownership);transaction.AddFile(InstallRootReceipt,ownership,progress,callback);
#ifdef _WIN32
    Require(fs::is_regular_file(destination/"NFSHP2.EXE") || std::any_of(additional.begin(),additional.end(),[](const auto& item){return item.first=="NFSHP2.EXE";}),"Installed launcher is missing");
    InstallDesktopShortcut shortcut(destination,options);
    const auto desktop=transaction.StagingDirectory()/"DESKTOP";shortcut.WriteReceipt(desktop);
    ++progress.files;progress.total+=fs::file_size(desktop);transaction.AddFile(InstallDesktopReceipt,desktop,progress,callback);
#endif
    transaction.Commit(InstallReceipt);
#ifdef _WIN32
    shortcut.Commit();
#endif
}
void uninstallNativeGame(const fs::path& directory,const NativeInstallCallback& callback,const NativeInstallOptions& options)
{
    RemoveNativeInstallation(directory,callback,options);
}
void createNativeGameDesktopShortcut(const fs::path& directory,const NativeInstallOptions& options)
{
#ifdef _WIN32
    InstallCheckPath(directory);(void)ReadInstallReceipt(directory,directory/InstallReceipt);
    Require(fs::is_regular_file(directory/"NFSHP2.EXE"),"Installed launcher is missing");
    InstallDesktopShortcut shortcut(directory,options);
    const auto receipt=directory/InstallDesktopReceipt;
    Require(!fs::exists(receipt),"Desktop shortcut ownership is already recorded");shortcut.WriteReceipt(receipt);shortcut.Commit();
#else
    (void)directory;(void)options;
#endif
}
#ifdef _WIN32
namespace {
fs::path InstallExecutablePath()
{
    std::array<wchar_t,32768> path{};const auto length=GetModuleFileNameW(nullptr,path.data(),static_cast<DWORD>(path.size()));
    Require(length && length<path.size(),"Could not resolve the running launcher");return fs::path(path.data());
}
std::uint64_t InstallProcessCreation(HANDLE process)
{
    FILETIME creation{},exit{},kernel{},user{};Require(GetProcessTimes(process,&creation,&exit,&kernel,&user)!=0,"Could not verify uninstall process identity");
    return (std::uint64_t(creation.dwHighDateTime)<<32)|creation.dwLowDateTime;
}
void InstallLaunchHelper(const fs::path& executable,const fs::path& root)
{
    std::array<wchar_t,32768> temp{};Require(GetTempPathW(static_cast<DWORD>(temp.size()),temp.data())!=0,"Windows temporary folder is unavailable");
    std::array<wchar_t,MAX_PATH> unique{};Require(GetTempFileNameW(temp.data(),L"nfu",0,unique.data())!=0,"Could not reserve uninstall helper folder");
    const fs::path helperRoot(unique.data());Require(DeleteFileW(unique.data()) && CreateDirectoryW(unique.data(),nullptr),"Could not create uninstall helper folder");
    bool launched=false;
    try {
        const auto helper=helperRoot/"NFSHP2-Uninstall.exe",token=helperRoot/"NFSHP2_UNINSTALL.TXT";
        fs::copy_file(executable,helper);
        const auto sdl=executable.parent_path()/"SDL2.DLL";
        if(fs::is_regular_file(sdl))fs::copy_file(sdl,helperRoot/"SDL2.DLL");
        {std::ofstream output(token,std::ios::binary);output<<"NFSHP2_UNINSTALL 1\n"<<std::quoted(root.u8string())<<'\n'<<GetCurrentProcessId()<<' '<<InstallProcessCreation(GetCurrentProcess())<<'\n';
            output.flush();Require(bool(output),"Could not write uninstall helper ownership");}
        std::wstring command=L"\""+helper.wstring()+L"\" --native-uninstall-worker \""+token.wstring()+L"\"";
        STARTUPINFOW startup{};startup.cb=sizeof(startup);startup.dwFlags=STARTF_USESHOWWINDOW;startup.wShowWindow=SW_HIDE;PROCESS_INFORMATION process{};
        Require(CreateProcessW(helper.c_str(),command.data(),nullptr,nullptr,FALSE,CREATE_NO_WINDOW|CREATE_UNICODE_ENVIRONMENT,nullptr,helperRoot.c_str(),&startup,&process)!=0,"Could not start the native uninstall helper");
        CloseHandle(process.hThread);CloseHandle(process.hProcess);launched=true;
    }catch(...) {
        if(!launched){std::error_code ignored;fs::remove_all(helperRoot,ignored);} // Only this newly created private folder.
        throw;
    }
}
}
#endif
bool deferNativeGameUninstall(const fs::path& directory)
{
#ifdef _WIN32
    InstallCheckPath(directory);const auto root=fs::canonical(directory),executable=InstallExecutablePath();
    if(!InstallSamePath(executable,root/"NFSHP2.EXE"))return false;
    Require(root!=root.root_path(),"An installation cannot own a filesystem root");
    const auto receipt=root/InstallReceipt;
    (void)ReadInstallReceipt(root,fs::exists(receipt)?receipt:fs::u8path(receipt.u8string()+".REMOVING"),false);
    if(fs::exists(root/InstallRootReceipt))(void)ReadInstallRootReceipt(root);
    InstallLaunchHelper(executable,root);return true;
#else
    (void)directory;return false;
#endif
}
int runNativeGameUninstallHelper(int argc,const wchar_t* const* argv)
{
#ifdef _WIN32
    const bool launch=argc==2 && std::wcscmp(argv[1],L"--native-uninstall-launch")==0;
    const bool worker=argc==3 && std::wcscmp(argv[1],L"--native-uninstall-worker")==0;
    if(!launch && !worker)return -1;
    try {
        const auto executable=InstallExecutablePath();
        if(launch){Require(deferNativeGameUninstall(executable.parent_path()),"Uninstall must run from its installed launcher");return 0;}
        const auto token=fs::absolute(fs::path(argv[2])).lexically_normal();InstallCheckPath(token);
        Require(executable.filename()==L"NFSHP2-Uninstall.exe" && InstallSamePath(token,executable.parent_path()/"NFSHP2_UNINSTALL.TXT"),"Invalid native uninstall helper owner");
        std::ifstream input(token,std::ios::binary);std::string header,path,tail;DWORD parentId{};std::uint64_t creation{};
        Require(bool(std::getline(input,header)) && header=="NFSHP2_UNINSTALL 1" && bool(input>>std::quoted(path)>>parentId>>creation) && !(input>>tail),"Malformed native uninstall helper request");
        const auto root=fs::absolute(fs::u8path(path)).lexically_normal();InstallCheckPath(root);
        Require(!InstallInside(executable,root) && root!=root.root_path(),"Uninstall helper must be outside its installation");
        HANDLE parent=OpenProcess(SYNCHRONIZE|PROCESS_QUERY_LIMITED_INFORMATION,FALSE,parentId);
        if(parent) {
            try {
                std::array<wchar_t,32768> parentPath{};DWORD length=static_cast<DWORD>(parentPath.size());
                Require(InstallProcessCreation(parent)==creation && QueryFullProcessImageNameW(parent,0,parentPath.data(),&length) &&
                    InstallSamePath(parentPath.data(),root/"NFSHP2.EXE"),"Uninstall parent process identity changed");
                Require(WaitForSingleObject(parent,INFINITE)==WAIT_OBJECT_0,"Could not wait for the installed launcher to exit");
            }catch(...){CloseHandle(parent);throw;}
            CloseHandle(parent);
        }else Require(GetLastError()==ERROR_INVALID_PARAMETER,"Could not verify the uninstall parent process");
        uninstallNativeGame(root);fs::remove(token);
        // These files live outside the installation. Windows releases their
        // image mappings on process exit; best-effort cleanup never touches
        // unrelated temporary folders or uses a shell deletion command.
        std::error_code ignored;fs::remove(executable.parent_path()/"SDL2.DLL",ignored);fs::remove(executable,ignored);fs::remove(executable.parent_path(),ignored);
        return 0;
    }catch(const std::exception& error) {
        try {std::ofstream report(InstallExecutablePath().parent_path()/"NFSHP2_UNINSTALL_ERROR.TXT",std::ios::binary);report<<error.what()<<'\n';}catch(...) {}
        return 1;
    }
#else
    (void)argc;(void)argv;return -1;
#endif
}
NativeAddonPackage readNativeAddon(const fs::path& package)
{
    InstallCheckPath(package);NativeAddonPackage result;result.source=fs::absolute(package).lexically_normal();
    std::ifstream stream(package/"NFSHP2_ADDON.txt",std::ios::binary);std::string line;
    Require(bool(std::getline(stream,line)),"Missing addon manifest header");
    if(!line.empty() && line.back()=='\r')line.pop_back();
    Require(line=="NFSHP2_ADDON 1","Unsupported addon manifest");std::set<std::string> files,fields;
    while(std::getline(stream,line)) {
        if(!line.empty() && line.back()=='\r')line.pop_back();if(line.empty() || line[0]=='#')continue;
        Require(line.size()<1024 && result.files.size()<100000,"Addon manifest exceeds safe bounds");
        const auto split=line.find('=');Require(split!=std::string::npos,"Malformed addon manifest");
        const auto key=line.substr(0,split),value=line.substr(split+1);
        if(key=="file") {const auto name=InstallSafeName(value);
            const bool sound=name.compare(0,6,"SOUND/")==0 && name.size()>10 &&
                (name.compare(name.size()-4,4,".MSH")==0 || name.compare(name.size()-4,4,".MSB")==0);
            const bool track=name.compare(0,7,"TRACKS/")==0 && name.size()>11 &&
                (name.compare(name.size()-4,4,".BUN")==0 || name.compare(name.size()-4,4,".BIN")==0 ||
                 name.compare(name.size()-4,4,".LZC")==0);
            Require(name.compare(0,5,"CARS/")==0 || sound || track,
                "Addons may only add native car, track resources or sound banks");
            Require(files.insert(name).second,"Duplicate addon file");result.files.push_back(name);}
        else {
            if(key=="id" || key=="title")Require(fields.insert(key).second,"Duplicate addon manifest field");
            if(key=="id")result.id=AddonId(value);
            else if(key=="title")result.title=value;
            else if(key=="catalog")result.catalogs.push_back(InstallSafeName(value));
            else if(key=="materials")result.materials.push_back(InstallSafeName(value));
            else if(key=="textures")result.textures.push_back(InstallSafeName(value));
            else if(key=="geometry")result.geometry.push_back(InstallSafeName(value));
            else throw std::runtime_error("Unknown addon manifest field: "+key);
        }
    }
    Require(stream.eof() && !stream.bad() && !result.id.empty() && !result.title.empty() && result.title.size()<120 && !result.catalogs.empty(),"Incomplete addon manifest");
    for(const auto* group:{&result.catalogs,&result.materials,&result.textures,&result.geometry})for(const auto& name:*group)Require(files.count(name)!=0,"Addon metadata must be an owned file");
    return result;
}
std::vector<NativeAddonPackage> availableNativeAddons(const fs::path& directory)
{
    const auto root=directory/"Addons";if(!fs::is_directory(root))return {};
    InstallCheckPath(root);std::map<std::string,NativeAddonPackage> packages;
    for(const auto& entry:fs::directory_iterator(root)) {
        if(!entry.is_directory() || !fs::is_regular_file(entry.path()/"NFSHP2_ADDON.txt"))continue;
        auto package=readNativeAddon(entry.path());const auto existing=packages.find(package.id);
        if(existing==packages.end()){packages.emplace(package.id,std::move(package));continue;}
        const auto oldName=UpperAscii(existing->second.source.filename().generic_u8string());
        const auto newName=UpperAscii(package.source.filename().generic_u8string());
        const bool alias=package.id=="pc-alpine" &&
            ((oldName=="PC-ALPINE" && newName=="PC-TRACKS") || (oldName=="PC-TRACKS" && newName=="PC-ALPINE"));
        Require(alias,"Addon distribution repeats an ambiguous manifest ID: "+package.id);
        if(newName=="PC-TRACKS")existing->second=std::move(package);
    }
    std::vector<NativeAddonPackage> result;result.reserve(packages.size());
    for(auto& package:packages)result.push_back(std::move(package.second));return result;
}
std::vector<NativeAddonPackage> installedNativeAddons(const fs::path& directory)
{
    std::vector<NativeAddonPackage> result;const auto root=directory/"__ADDONS";
    if(!fs::is_directory(root))return result;InstallCheckPath(root);
    for(const auto& entry:fs::directory_iterator(root))if(entry.path().extension()==".FILES") {
        InstallCheckPath(entry.path());auto addon=readNativeAddon(entry.path().parent_path()/entry.path().stem());
        Require(fs::is_regular_file(InstallPath(directory,AddonReceipt(addon.id))),"Addon receipt missing");result.push_back(std::move(addon));
    }
    std::sort(result.begin(),result.end(),[](const auto& a,const auto& b){return a.id<b.id;});return result;
}
void enableNativeAddon(const fs::path& directory,const NativeAddonPackage& package,const NativeInstallCallback& callback)
{
    Require(nativeGameInstalled(directory),"Install the game before enabling content");
    const auto checked=readNativeAddon(package.source);Require(checked.id==package.id,"Addon manifest changed");
    const auto previous=InstallPath(directory,AddonReceipt(checked.id));
    if(fs::exists(fs::u8path(previous.u8string()+".REMOVING")))disableNativeAddon(directory,checked.id,callback);
    InstallTransaction transaction(directory);NativeInstallProgress progress;progress.files=checked.files.size();
    for(const auto& name:checked.files)progress.total+=fs::file_size(InstallPath(checked.source,name));
    for(const auto& name:checked.files)transaction.AddFile(name,InstallPath(checked.source,name),progress,callback);
    const auto metadata=directory/"__ADDONS"/UpperAscii(checked.id);InstallCheckPath(metadata);
    Require(!fs::exists(metadata),"Addon metadata already exists");fs::create_directories(metadata);
    try {
        fs::copy_file(checked.source/"NFSHP2_ADDON.txt",metadata/"NFSHP2_ADDON.txt");
        transaction.Commit(AddonReceipt(checked.id));
    } catch(...) {std::error_code error;fs::remove_all(metadata,error);throw;}
}
void disableNativeAddon(const fs::path& directory,const std::string& id,const NativeInstallCallback& callback)
{
    const auto key=UpperAscii(AddonId(id));const auto root=directory/"__ADDONS";
    RemoveInstalledFiles(directory,InstallPath(directory,AddonReceipt(id)),callback);
    InstallCheckPath(root/key);fs::remove(root/(key+".MANIFEST"));fs::remove(root/key/"NFSHP2_ADDON.txt");fs::remove(root/key);
    if(fs::is_empty(root))fs::remove(root);
}
} // namespace hp2
