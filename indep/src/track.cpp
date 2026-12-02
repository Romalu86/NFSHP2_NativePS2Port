#include "indep/inc/Track.hpp"
#include "bware/inc/bMath.hpp"

#include <float.h>
#include <math.h>
#include <string.h>
#include <array>
#include <limits>
#include <algorithm>
#include <map>
#include <set>
#include "bware/inc/bWare.hpp"

// Existing native private operations of this single topology CU.
static inline float terrainSurfaceDot3(const float first[4], const float second[4])
{
    const float x = bScalarMultiply(first[0], second[0]);
    const float y = bScalarMultiply(first[1], second[1]);
    const float z = bScalarMultiply(first[2], second[2]);
    return bScalarAdd(bScalarAdd(x, y), z);
}

static inline void terrainSurfaceCross3(float output[4], const float first[4], const float second[4])
{
    // PAL1516D8 OPMULA,1516DC OPMSUB: the second product's
    // operand order is observable in the source finite multiplier.
    output[0] = bScalarAdd(bScalarMultiply(first[1], second[2]), -bScalarMultiply(second[1], first[2]));
    output[1] = bScalarAdd(bScalarMultiply(first[2], second[0]), -bScalarMultiply(second[2], first[0]));
    output[2] = bScalarAdd(bScalarMultiply(first[0], second[1]), -bScalarMultiply(second[0], first[1]));
    output[3] = 0.0f;
}

static inline void terrainSurfaceDetachPolygon(TerrainTopology *topology, TerrainPolygon *polygon)
{
    if (polygon->previous) polygon->previous->next = polygon->next;
    else topology->oldest = polygon->next;
    if (polygon->next) polygon->next->previous = polygon->previous;
    else topology->newest = polygon->previous;
    polygon->previous = NULL;
    polygon->next = NULL;
}

static inline bool terrainSurfaceEncodedBoundsOverlap(const TerrainEncodedPolygon *polygon,
                                 const float minimum[2], const float maximum[2])
{
    float minX = (float)((int32_t)polygon->x[polygon->extrema & 3] * 8192) * 0.0000152587890625f;
    float minY = (float)((int32_t)polygon->y[(polygon->extrema >> 2) & 3] * 8192) * 0.0000152587890625f;
    float maxX = (float)((int32_t)polygon->x[(polygon->extrema >> 4) & 3] * 8192) * 0.0000152587890625f;
    float maxY = (float)((int32_t)polygon->y[polygon->extrema >> 6] * 8192) * 0.0000152587890625f;
    return minX <= maximum[0] && minY <= maximum[1]
        && minimum[0] <= maxX && minimum[1] <= maxY;
}

static inline float terrainSurfacePolygonElevation(const TerrainPolygon *polygon, const float point[4])
{
    const float x = bScalarMultiply(polygon->plane[0], point[0]);
    const float y = bScalarMultiply(polygon->plane[1], point[1]);
    const float numerator = bScalarAdd(polygon->plane[3], -bScalarAdd(x, y));
    return bScalarDivide(numerator, polygon->plane[2]);
}


bool terrainPolygonContains(const TerrainPolygon *polygon, const float point[4],
                            float *planeDistance)
{
    float vectors[4][4];
    for (int i = 0; i < polygon->vertexCount; ++i) {
        for (size_t axis = 0; axis < 4; ++axis)
            vectors[i][axis] = polygon->vertices[i][axis] - point[axis];
    }
    for (int i = 0; i < polygon->vertexCount; ++i) {
        float edge[4];
        terrainSurfaceCross3(edge, vectors[i], vectors[(i + 1) % polygon->vertexCount]);
        if (terrainSurfaceDot3(edge, polygon->plane) < 0.0f) return false;
    }
    if (planeDistance) *planeDistance = -terrainSurfaceDot3(vectors[0], polygon->plane);
    return true;
}

bool terrainPolygonIntersectSegment(const TerrainPolygon *polygon,
                                    const float first[4], const float second[4],
                                    float intersection[4])
{
    float firstDelta[4], secondDelta[4], point[4];
    for (size_t i = 0; i < 4; ++i) {
        firstDelta[i] = first[i] - polygon->vertices[0][i];
        secondDelta[i] = second[i] - polygon->vertices[0][i];
    }
    float firstDistance = terrainSurfaceDot3(firstDelta, polygon->plane);
    float secondDistance = terrainSurfaceDot3(secondDelta, polygon->plane);
    if (!(firstDistance * secondDistance < 0.0f)) return false;
    float fraction = fabsf(firstDistance) / (fabsf(firstDistance) + fabsf(secondDistance));
    for (size_t i = 0; i < 4; ++i) point[i] = (second[i] - first[i]) * fraction + first[i];
    if (!terrainPolygonContains(polygon, point, NULL)) return false;
    if (intersection) memcpy(intersection, point, sizeof(point));
    return true;
}

bool terrainPolygonTestSegment(const TerrainPolygon *polygon, float *closestDistance,
                               const float first[4], const float second[4],
                               const float minimum[4], const float maximum[4],
                               bool twoSided)
{
    float polygonMinimum[4], polygonMaximum[4], intersection[4], delta[4];
    vectorBoundsFromPoint3(polygonMinimum, polygonMaximum, polygon->vertices[0]);
    for (int i = 1; i < polygon->vertexCount; ++i)
        vectorBoundsExpandPoint3(polygonMinimum, polygonMaximum, polygon->vertices[i]);
    if (!vectorBoundsOverlaps3(polygonMinimum, polygonMaximum, minimum, maximum)) return false;
    if (!terrainPolygonIntersectSegment(polygon, first, second, intersection)) return false;
    for (size_t i = 0; i < 4; ++i) delta[i] = intersection[i] - first[i];
    if (!twoSided && !(terrainSurfaceDot3(delta, polygon->plane) < 0.0f)) return false;
    float distance = sqrtf(terrainSurfaceDot3(delta, delta));
    if (!(distance < *closestDistance)) return false;
    *closestDistance = distance;
    return true;
}

TerrainTopology *terrainTopologyInitialize(TerrainTopology *topology)
{
    memset(topology, 0, sizeof(*topology));
    return topology;
}

bool terrainTopologyUnloadChunk(TerrainTopology *topology, TerrainChunkKind kind)
{
    switch (kind) {
    case TERRAIN_CHUNK_BRANCHES: topology->branches = NULL; topology->branchCount = 0; return true;
    case TERRAIN_CHUNK_SQUARES: topology->squares = NULL; topology->squareCount = 0; return true;
    case TERRAIN_CHUNK_POLYGONS: topology->polygons = NULL; topology->polygonCount = 0; return true;
    case TERRAIN_CHUNK_REFERENCES: topology->references = NULL; topology->referenceCount = 0; return true;
    default: return false;
    }
}

float terrainTopologySquareCorner(float coordinate)
{
    int32_t fixed = (int32_t)(coordinate * 65536.0f);
    fixed = (int32_t)((uint32_t)fixed & UINT32_C(0xFFE00000));
    return (float)fixed * 0.0000152587890625f;
}

const TerrainSquare *terrainTopologyFindSquare(const TerrainTopology *topology,
                                              float x, float y, bool nearest)
{
    if (!topology->branches || !topology->squares) return NULL;
    size_t node = 0;
    float cornerX = -16384.0f, cornerY = -16384.0f;
    for (int level = 10; level >= 1; --level) {
        if (node >= topology->branchCount) return NULL;
        float halfSize = ((float)(1U << level) * 32.0f) * 0.5f;
        float middleX = cornerX + halfSize;
        float middleY = cornerY + halfSize;
        unsigned quadrant = (middleX <= x ? 1U : 0U) + (middleY <= y ? 2U : 0U);
        if (quadrant & 1) cornerX = middleX;
        if (quadrant & 2) cornerY = middleY;
        size_t next = topology->branches[node].children[quadrant];
        if (!next) {
            if (!nearest) return NULL;
            for (size_t i = 0; i < 4; ++i) {
                if (topology->branches[node].children[i]) {
                    next = topology->branches[node].children[i];
                    break;
                }
            }
            if (!next) return NULL;
        }
        if (level == 1) return next < topology->squareCount ? &topology->squares[next] : NULL;
        node = next;
    }
    return NULL;
}

size_t terrainTopologyCollectSquare(TerrainTopology *topology,
                                    TerrainEncodedPolygon **output, size_t capacity,
                                    const TerrainSquare *square,
                                    const float minimum[2], const float maximum[2])
{
    if (!square) return 0;
    size_t count = 0;
    for (int i = 0; i < square->referenceCount; ++i) {
        size_t reference = (size_t)square->firstReference + (size_t)i;
        if (reference >= topology->referenceCount) break;
        size_t index = topology->references[reference];
        if (index >= topology->polygonCount) continue;
        TerrainEncodedPolygon *polygon = &topology->polygons[index];
        if (polygon->visited || !terrainSurfaceEncodedBoundsOverlap(polygon, minimum, maximum) || count >= capacity) continue;
        output[count++] = polygon;
        polygon->visited = 1;
    }
    return count;
}

void terrainTopologyRelease(TerrainTopology *topology, TerrainPolygon *polygon)
{
    (void)topology;
    polygon->references = (uint8_t)(polygon->references - 1U);
}

void terrainTopologyReleaseMany(TerrainTopology *topology,
                                TerrainPolygon *const *polygons, size_t count)
{
    for (size_t i = 0; i < count; ++i) terrainTopologyRelease(topology, polygons[i]);
}

#include "Track.hpp"
#include "bware/inc/bWare.hpp"

const TrackScenarioDefinition* trackScenarioFind(const TrackScenarioCatalog* catalog, int32_t oneBasedIndex)
{
    const TrackScenarioDefinition* scenario;
    if (oneBasedIndex <= 0 || (size_t)oneBasedIndex > catalog->scenarioCount) return NULL;
    scenario = &catalog->scenarios[oneBasedIndex - 1];
    return scenario->name[0] ? scenario : NULL;
}

const TrackLandmark* trackLandmarkFind(const TrackScenarioCatalog* catalog, uint32_t key, int32_t occurrence)
{
    int32_t current = 0;
    for (size_t index = 0; index < catalog->landmarkCount; ++index) {
        const TrackLandmark* landmark = &catalog->landmarks[index];
        if (landmark->key != key) continue;
        if (current++ == occurrence) return landmark;
    }
    return NULL;
}

const TrackLandmark* trackLandmarkFindName(const TrackScenarioCatalog* catalog, const char* name, int32_t occurrence)
{
    return trackLandmarkFind(catalog, hashString(name), occurrence);
}

const TrackSourceMarker* trackSourceMarkerFind(const TrackScenarioCatalog* catalog,uint32_t key,uint32_t ordinal)
{
    if(!catalog || !key)return nullptr;
    for(size_t i=0;i<catalog->sourceMarkerCount;++i) {
        const auto& marker=catalog->sourceMarkers[i];
        if(marker.key==key && marker.ordinal==ordinal && marker.tree==-1 && marker.event==-1)return &marker;
    }
    return nullptr;
}

const TrackSourceMarker* trackSourceMarkerFindKind(const TrackScenarioCatalog* catalog,uint32_t kind,uint32_t index)
{
    if(!catalog)return nullptr;
    for(size_t i=0;i<catalog->sourceMarkerCount;++i) {
        const auto& marker=catalog->sourceMarkers[i];
        if(marker.sourceKind==kind && marker.sourceIndex==index)return &marker;
    }
    return nullptr;
}

// PAL1513C8, GetNumTrackPositionMarkers. The flat native catalogue retains
// the source list order and counts the same key across every authored marker.
int32_t trackLandmarkCount(const TrackScenarioCatalog* catalog,uint32_t key)
{
    uint32_t count=0;
    for (size_t index=0;index<catalog->landmarkCount;++index)
        if (catalog->landmarks[index].key==key) ++count;
    int32_t result;
    memcpy(&result,&count,sizeof(result));
    return result;
}

#include "Track.hpp"
#include "bware/inc/bChunk.hpp"
#include "bware/inc/bWare.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace hp2 {
std::uint32_t TrackNativeTrafficWaypointVersion(const std::vector<std::uint8_t>& track)
{
    std::uint32_t version=0;
    for(const auto& chunk:ReadChunks(track)) {
        if(chunk.id!=0x34146u)continue;
        Require(chunk.size%24u==0,"Track waypoint metadata has a partial native landmark record");
        for(size_t offset=0;offset<chunk.size;offset+=24u) {
            const auto* record=track.data()+chunk.payloadOffset+offset;
            if(ReadU32(record+8)!=hashString("TrafficFlowZonesV1"))continue;
            const auto declared=ReadU32(record+12);
            Require(!version && (declared==1u || declared==2u || declared==4u),"Track waypoint metadata repeats or has an unsupported version");
            version=declared;
        }
    }
    return version;
}
bool TrackHasNativeTrafficWaypoints(const std::vector<std::uint8_t>& track)
{
    return TrackNativeTrafficWaypointVersion(track)!=0;
}
namespace {
float coordinate(const std::uint8_t* bytes)
{
    const auto bits = ReadU32(bytes);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    Require(std::isfinite(value), "Track landmark has a non-finite coordinate");
    return value;
}
}

void DecodeNativeTrackProvider(const std::uint8_t* data,std::size_t bytes,TrackResourceInfo& output)
{
    Require(data && (bytes==40 || bytes==104),"Native track provider has an invalid extent");
    const auto version=ReadU32(data+4),flags=ReadU32(data+8);
    Require(ReadU32(data)==0x31544350u && ((version==1 && bytes==40) || (version==2 && bytes==104)) &&
        (flags==1 || flags==3) && ReadU32(data+12)==3,
        "Unsupported native PC-track provider declaration");
    output.nativeAddonFlags=flags;
    for(std::size_t axis=0;axis<3;++axis) {
        output.nativeSkyKeys[axis]=ReadU32(data+16+axis*4);
        output.nativeSkyOffset[axis]=coordinate(data+28+axis*4);
        Require(output.nativeSkyKeys[axis],"Native PC-track sky binding is incomplete");
    }
    std::memset(output.nativeGeometryFile,0,sizeof(output.nativeGeometryFile));
    if(version==2) {
        const auto* first=reinterpret_cast<const char*>(data+40);
        const auto* end=static_cast<const char*>(std::memchr(first,0,64));
        Require(end && end!=first,"Native geometry resource is empty or unterminated");
        const auto length=static_cast<std::size_t>(end-first);
        std::size_t component=0;
        for(std::size_t index=0;index<=length;++index) {
            if(index==length || first[index]=='/' || first[index]=='\\') {
                const auto count=index-component;
                Require(count && !(count==1 && first[component]=='.') &&
                    !(count==2 && first[component]=='.' && first[component+1]=='.'),
                    "Native geometry resource leaves its relative asset owner");
                component=index+1;
            } else Require(static_cast<unsigned char>(first[index])>=32 && first[index]!=127 && first[index]!=':',
                "Native geometry resource is not a relative asset name");
        }
        std::memcpy(output.nativeGeometryFile,first,length);
    }
}

TrackScenarioData::TrackScenarioData(const std::vector<std::uint8_t>& track,const NativeTrackWorldFrame& frame)
    : worldFrame_(frame),authored_(track)
{
    bool scenariosFound = false;
    const auto visit = [&](const auto& self, std::size_t start, std::size_t length, unsigned depth) -> void {
        Require(depth <= 32, "Track scenario hierarchy is too deep");
        for (const auto& chunk : ReadChunks(track, start, length)) {
            if (chunk.id == 0x34200u) {
                Require(!hasCurrentInfo_ && chunk.size>=0xa4u,"Track repeats or truncates its current34200 header");
                const auto* bytes=track.data()+chunk.payloadOffset;
                std::memcpy(currentInfo_.name,bytes,sizeof(currentInfo_.name));
                std::memcpy(&currentInfo_.number,bytes+0x41,1);
                std::memcpy(currentInfo_.tireBankName,bytes+0x84,sizeof(currentInfo_.tireBankName));
                currentInfo_.mapOriginX=coordinate(bytes+0x5c);
                currentInfo_.mapOriginY=coordinate(bytes+0x60);
                currentInfo_.mapScale=coordinate(bytes+0x64);
                currentInfo_.mapRotation=ReadU16(bytes+0x68);
                currentInfo_.startLineRotation=ReadU16(bytes+0x6a);
                currentInfo_.finishLineRotation=ReadU16(bytes+0x6c);
                Require(std::memchr(currentInfo_.name,0,sizeof(currentInfo_.name)) &&
                    std::memchr(currentInfo_.tireBankName,0,sizeof(currentInfo_.tireBankName)),
                    "Current track name or tire bank is not terminated in the actual header");
                hasCurrentInfo_=true;
            } else if(chunk.id==0x34204u) {
                Require(!currentInfo_.nativeAddonFlags,"Repeated native track provider declaration");
                const auto* data=track.data()+chunk.payloadOffset;
                DecodeNativeTrackProvider(data,chunk.size,currentInfo_);
            } else if (chunk.id == 0x34201u) {
                Require(!scenariosFound, "Track repeats its scenario catalog");
                scenariosFound = true;
                Require(chunk.size % 164u == 0, "Track scenario catalog has a partial record");
                scenarios_.resize(chunk.size / 164u);
                Require(scenarios_.size() <= static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max()),
                        "Track scenario catalog exceeds its original index range");
                for (std::size_t index = 0; index < scenarios_.size(); ++index) {
                    const auto* bytes = track.data() + chunk.payloadOffset + index * 164u;
                    auto& record = scenarios_[index];
                    std::memcpy(record.name, bytes, sizeof(record.name));
                    Require(std::memchr(record.name, 0, sizeof(record.name)) != nullptr,
                            "Track scenario display name is not terminated");
                    std::memcpy(&record.courseAvailable, bytes + 64, 1);
                    const auto courseIndex = ReadU16(bytes + 70);
                    std::memcpy(&record.courseIndex, &courseIndex, sizeof(courseIndex));
                    std::memcpy(&record.number,bytes+65,1);
                    std::memcpy(&record.baseNumber,bytes+66,1);
                    std::memcpy(&record.routeKind,bytes+67,1);
                    const auto timeOfDay=ReadU16(bytes+68);
                    std::memcpy(&record.timeOfDay,&timeOfDay,sizeof(timeOfDay));
                    for (std::size_t direction=0;direction<2;++direction) {
                        const auto id=ReadU32(bytes+0x48+direction*4);
                        std::memcpy(&record.nameLanguageIds[direction],&id,sizeof(id));
                    }
                    record.policeCharacterKey=ReadU32(bytes+0x54);
                    const auto distanceBits=ReadU32(bytes+0x50);
                    std::memcpy(&record.lengthMiles,&distanceBits,sizeof(distanceBits));
                    for (std::size_t axis=0;axis<2;++axis) {
                        const auto elevation=ReadU32(bytes+0x70+axis*4);
                        std::memcpy(record.elevationFeet+axis,&elevation,sizeof(elevation));
                    }
                    const auto difficulty=ReadU32(bytes+0x78);
                    std::memcpy(&record.difficulty,&difficulty,sizeof(difficulty));
                    const auto racerRouteIndex=ReadU32(bytes+0x7c);
                    std::memcpy(&record.racerRouteIndex,&racerRouteIndex,sizeof(racerRouteIndex));
                    const auto activation = ReadU32(bytes + 128);
                    std::memcpy(&record.connectionActivationSeconds, &activation, sizeof(activation));
                }
                // The original loader explicitly clears populated scenario 54.
                if (scenarios_.size() >= 54 && scenarios_[53].name[0]) scenarios_[53] = {};
            } else if(chunk.id==0x3414bu) {
                Require(sourceMarkers_.empty() && chunk.size>=24,"Duplicate or truncated PRS1 source markers");
                const auto* bytes=track.data()+chunk.payloadOffset;const auto count=ReadU32(bytes+8);
                Require(ReadU32(bytes)==0x31535250u && ReadU32(bytes+4)==1 && count>0 && count<=4096 &&
                    ReadU32(bytes+12)==80 && chunk.size==24u+count*80u &&
                    ReadU32(bytes+16)<=255 && ReadU32(bytes+20)<=255,
                    "Unsupported PRS1 source marker schema or extent");
                catalog_.pcCourseNumber=ReadU32(bytes+16);catalog_.pcLayoutNumber=ReadU32(bytes+20);
                sourceMarkers_.resize(count);
                for(size_t i=0;i<count;++i) {
                    const auto* row=bytes+24+i*80;auto& marker=sourceMarkers_[i];
                    marker.key=ReadU32(row);marker.ordinal=ReadU32(row+4);
                    marker.sourceKind=ReadU32(row+8);marker.sourceIndex=ReadU32(row+12);
                    std::memcpy(&marker.tree,row+16,4);std::memcpy(&marker.event,row+20,4);
                    marker.flags=ReadU32(row+24);std::memcpy(&marker.startNode,row+72,4);
                    const bool sprintStartAlias=marker.sourceKind==7 &&
                        (catalog_.pcCourseNumber<12 && catalog_.pcCourseNumber%3==2) &&
                        (catalog_.pcLayoutNumber==2 || catalog_.pcLayoutNumber==5) &&
                        marker.key==hashString(catalog_.pcLayoutNumber==5?"BackwardStartLine":"ForwardStartLine") &&
                        marker.ordinal==0 && marker.sourceIndex==0 && marker.tree==-1 && marker.event==-1 &&
                        marker.flags==2 && marker.startNode==-1;
                    Require((marker.sourceKind<=6 || sprintStartAlias) && marker.sourceIndex<4096 && !(marker.flags&~31u) &&
                        !ReadU32(row+28) && !ReadU32(row+76),"Invalid PRS1 marker identity or flags");
                    for(unsigned axis=0;axis<3;++axis) {
                        marker.position[axis]=coordinate(row+32+axis*4);
                        marker.forward[axis]=coordinate(row+60+axis*4);
                    }
                    for(unsigned axis=0;axis<4;++axis)marker.quaternion[axis]=coordinate(row+44+axis*4);
                    // PRS quaternion is RAW PC, unlike these native vectors.
                    // Downstream consumers apply the frame after deriving a
                    // native orientation from that exact raw quaternion.
                    frame.Point(marker.position);frame.Vector(marker.forward);
                    Require(marker.forward[0]*marker.forward[0]+marker.forward[1]*marker.forward[1]+
                        marker.forward[2]*marker.forward[2]>0,"PRS1 marker has no source orientation");
                    Require(sprintStartAlias || (marker.sourceKind==6 ? ((marker.flags&24u)==24u && marker.startNode>=0) :
                        ((marker.flags&1u) && marker.startNode==-1)),"PRS1 marker does not match its source role");
                }
                // Sprint PC data authors a finish marker and a starting grid.
                // Its native start-line alias must retain that exact first-grid
                // pose; it cannot introduce another generated location.
                const TrackSourceMarker* sprintAlias=nullptr;
                for(const auto& marker:sourceMarkers_)if(marker.sourceKind==7) {
                    Require(!sprintAlias,"PRS1 repeats its sprint start alias");sprintAlias=&marker;
                }
                if(sprintAlias) {
                    const auto gridKey=hashString(catalog_.pcLayoutNumber==5?"BackwardStartingPosition":"ForwardStartingPosition");
                    const auto first=std::find_if(sourceMarkers_.begin(),sourceMarkers_.end(),[&](const auto& marker) {
                        return marker.key==gridKey && marker.ordinal==0 && marker.sourceKind==0 && marker.tree==-1 && marker.event==-1;
                    });
                    Require(first!=sourceMarkers_.end() &&
                        std::equal(first->position,first->position+3,sprintAlias->position) &&
                        std::equal(first->quaternion,first->quaternion+4,sprintAlias->quaternion) &&
                        std::equal(first->forward,first->forward+3,sprintAlias->forward),
                        "PRS1 sprint start alias differs from its authored grid pose");
                }
            } else if (chunk.id == 0x34146u) {
                Require(chunk.size % 24u == 0, "Track landmark catalog has a partial record");
                for (std::size_t offset = 0; offset < chunk.size; offset += 24) {
                    const auto* bytes = track.data() + chunk.payloadOffset + offset;
                    const auto key=ReadU32(bytes+8);
                    if(key==hashString("TrafficZoneSchemaV1") || key==hashString("TrafficZoneBanks") ||
                       key==hashString("TrafficZoneOwner") || key==hashString("TrafficZoneSource") ||
                       key==hashString("TrafficZoneLinks") || key==hashString("TrafficZoneInputVersion")) {
                        // These explicit imported-zone records store signed
                        // owner/endpoint IDs, including -1, in the native
                        // landmark-sized envelope. Their typed decoder owns
                        // validation; they are not geographical coordinates.
                        Require(TrackNativeTrafficWaypointVersion(track)==4u,
                            "Typed traffic zone metadata lacks its explicit version");
                        continue;
                    }
                    landmarks_.push_back({ReadU32(bytes + 8), ReadU32(bytes + 12),
                                          {coordinate(bytes + 16), coordinate(bytes + 20)}});
                    frame.Point(landmarks_.back().position);
                }
            } else if (chunk.IsContainer()) self(self, chunk.payloadOffset, chunk.size, depth + 1);
        }
    };
    visit(visit, 0, track.size(), 0);
    catalog_.scenarios=scenarios_.data();catalog_.scenarioCount=scenarios_.size();
    catalog_.landmarks=landmarks_.data();catalog_.landmarkCount=landmarks_.size();
    catalog_.sourceMarkers=sourceMarkers_.data();catalog_.sourceMarkerCount=sourceMarkers_.size();
}

void TrackScenarioData::LoadAdditionalScenarios(const std::vector<std::uint8_t>& bundle)
{
    // Native PC-track catalogue: original34201 records plus an explicit
    // versioned34203 extension. Original catalogue rows remain immutable.
    TrackScenarioData addition(bundle);
    std::vector<std::array<std::uint32_t,3>> metadata;
    for(const auto& chunk:ReadChunks(bundle))if(chunk.id==0x34203u) {
        Require(metadata.empty() && chunk.size>=8,"Duplicate or truncated addon track metadata");
        const auto* data=bundle.data()+chunk.payloadOffset;
        const auto count=ReadU32(data+4);
        Require(ReadU32(data)==1 && count>0 && count<=127 && chunk.size==8u+count*12u,
            "Unsupported addon track metadata version or extent");
        for(std::uint32_t i=0;i<count;++i)metadata.push_back({ReadU32(data+8+i*12),
            ReadU32(data+12+i*12),ReadU32(data+16+i*12)});
    }
    Require(!metadata.empty(),"Addon track catalogue has no versioned metadata");
    auto records=scenarios_;
    std::size_t added=0;
    for(const auto& source:addition.Records())if(source.name[0]) {
        const auto id=static_cast<int>(source.number);
        const auto meta=std::find_if(metadata.begin(),metadata.end(),[id](const auto& row){return row[0]==static_cast<std::uint32_t>(id);});
        Require(id>0 && id<=127 && source.baseNumber>0 && source.baseNumber<=id && source.courseAvailable &&
            source.timeOfDay>=0 && source.timeOfDay<5 && meta!=metadata.end() &&
            // Addon-only capability bits: imported1, forward-only2,
            // ground police4, road blocks8, airborne corridor16 and an
            // independently authored reverse layout32. Original
            // 34201 records never acquire these explicit metadata fields.
            ((*meta)[1]&1u) && !((*meta)[1]&~63u) &&
            (!((*meta)[1]&24u) || ((*meta)[1]&4u)) && (*meta)[2]<5,
            "Addon track has invalid native identity, direction or vehicle region");
        const bool sourceReverse=((*meta)[1]&32u)!=0;
        Require(sourceReverse==(source.baseNumber!=id),"Authored reverse track has no distinct base-course binding");
        if(sourceReverse) {
            const auto* base=addition.Find(source.baseNumber);
            if(!base || !base->name[0])base=Find(source.baseNumber);
            const auto baseMeta=std::find_if(metadata.begin(),metadata.end(),[&](const auto& row){return row[0]==static_cast<uint32_t>(source.baseNumber);});
            Require(base && base->name[0] && base->number==base->baseNumber && base->timeOfDay==source.timeOfDay &&
                base->routeKind==source.routeKind && ((base->nativeAddonFlags&1u) ||
                    (baseMeta!=metadata.end() && ((*baseMeta)[1]&1u) && !((*baseMeta)[1]&32u))),
                "Authored reverse track does not share an imported base course and time of day");
        }
        Require(static_cast<std::size_t>(id)>records.size() || !records[id-1].name[0],
            "An addon may not replace an existing track");
        if(records.size()<static_cast<std::size_t>(id))records.resize(id);
        auto record=source;record.nativeAddonFlags=(*meta)[1];
        record.nativeVehicleWeightColumn=static_cast<std::int32_t>((*meta)[2]);
        records[id-1]=record;++added;
    }
    Require(added==metadata.size(),"Addon track metadata does not uniquely match its records");
    // Optional courses use bounded native profile banks rather than aliasing
    // the original sixteen-bank PS2 profile layout.
    const auto bases=std::count_if(records.begin(),records.end(),[](const auto& record) {
        return record.name[0] && record.courseAvailable && record.number==record.baseNumber;
    });
    Require(bases<=127,"Installed track count exceeds the native scenario/profile capacity");
    scenarios_.swap(records);
    catalog_.scenarios=scenarios_.data();catalog_.scenarioCount=scenarios_.size();
}

}

/* Camera path support. */
int32_t carCameraTerrainOccludes(TerrainSurface* surface,const float first[4],const float second[4])
{
    const float x=first[0]-second[0],y=first[1]-second[1],z=first[2]-second[2];
    const float xx=x*x,yy=y*y,zz=z*z;
    const float length=sqrtf((xx+yy)+zz);
    if(length<30.0f){
        float middle[4];
        for(int axis=0;axis<4;++axis){const float sum=first[axis]+second[axis];middle[axis]=sum*0.5f;}
        terrainSurfaceUpdate(surface,middle,length*0.5f,NULL);
        return terrainSurfaceIntersectsSegment(surface,first,second,0.5f);
    }
    const float scaled=length*0.03333333507180214f;
    int32_t samples=convertFloatToInt32(scaled);
    if((float)samples<scaled)++samples;
    const float divisor=(float)samples;
    const float stepLength=finiteRatio(length,divisor);
    float delta[4],previous[4];
    for(int axis=0;axis<4;++axis){delta[axis]=first[axis]-second[axis];previous[axis]=second[axis];}
    for(int32_t index=1;index<=samples;++index){
        const float fraction=finiteRatio((float)index,divisor);
        float current[4];
        for(int axis=0;axis<4;++axis){const float offset=delta[axis]*fraction;current[axis]=second[axis]+offset;}
        float middle[4];
        for(int axis=0;axis<4;++axis){const float sum=current[axis]+previous[axis];middle[axis]=sum*0.5f;}
        terrainSurfaceUpdate(surface,middle,stepLength*0.5f,NULL);
        if(terrainSurfaceIntersectsSegment(surface,current,previous,0.5f))return 1;
        memcpy(previous,current,sizeof(previous));
    }
    return 0;
}

// Remaining TrackPolygon/TopologyCoordinate/TopologyTree bodies;
TerrainPolygon *terrainPolygonDecode(TerrainTopology *topology,
                                    TerrainPolygon *polygon,
                                    TerrainEncodedPolygon *encoded)
{
    polygon->materialIndex = encoded->materialIndex;
    polygon->flags = encoded->flags;
    polygon->references = 0;
    polygon->minimum[0] = (float)((int32_t)encoded->x[encoded->extrema & 3] * 8192) * 0.0000152587890625f;
    polygon->minimum[1] = (float)((int32_t)encoded->y[(encoded->extrema >> 2) & 3] * 8192) * 0.0000152587890625f;
    polygon->maximum[0] = (float)((int32_t)encoded->x[(encoded->extrema >> 4) & 3] * 8192) * 0.0000152587890625f;
    polygon->maximum[1] = (float)((int32_t)encoded->y[encoded->extrema >> 6] * 8192) * 0.0000152587890625f;
    for (size_t i = 0; i < 4; ++i) {
        uint32_t heightBits = (uint32_t)(int32_t)encoded->z[i] * 256U
                            + (uint32_t)(int32_t)encoded->elevationBand * 65536U;
        int32_t height;
        memcpy(&height, &heightBits, sizeof(height));
        polygon->vertices[i][0] = (float)((int32_t)encoded->x[i] * 8192) * 0.0000152587890625f;
        polygon->vertices[i][1] = (float)((int32_t)encoded->y[i] * 8192) * 0.0000152587890625f;
        polygon->vertices[i][2] = (float)height * 0.0000152587890625f;
        polygon->vertices[i][3] = 0.0f;
    }
    polygon->vertexCount = (encoded->flags & 16) ? 4 : 3;
    if (encoded->flags & 4) {
        for (size_t i = 0; i < 4; ++i) polygon->vertices[i][2] *= 4.0f;
    }
    const TerrainImportedGround* exact=nullptr;
    if(topology->importedGroundCount) {
        const auto index=encoded-topology->polygons;
        if(index>=0 && static_cast<size_t>(index)<topology->importedGroundCount) {
            exact=&topology->importedGround[index];
            for(int v=0;v<4;++v)for(int a=0;a<3;++a)polygon->vertices[v][a]=exact->corners[v][a];
            for(int a=0;a<2;++a) {
                polygon->minimum[a]=polygon->maximum[a]=polygon->vertices[0][a];
                for(int v=1;v<4;++v) {
                    polygon->minimum[a]=std::min(polygon->minimum[a],polygon->vertices[v][a]);
                    polygon->maximum[a]=std::max(polygon->maximum[a],polygon->vertices[v][a]);
                }
            }
        }
    }
    float first[4], second[4], normal[4];
    for (size_t i = 0; i < 4; ++i) {
        first[i] = bScalarAdd(polygon->vertices[1][i], -polygon->vertices[0][i]);
        second[i] = bScalarAdd(polygon->vertices[2][i], -polygon->vertices[0][i]);
    }
    terrainSurfaceCross3(normal, first, second);
    if(exact)for(int a=0;a<3;++a)normal[a]=exact->normal[a];
    const float inverseLength = bScalarDivide(1.0f, bScalarSquareRoot(terrainSurfaceDot3(normal, normal)));
    for (size_t i = 0; i < 3; ++i) polygon->plane[i] = bScalarMultiply(normal[i], inverseLength);
    polygon->plane[3] = terrainSurfaceDot3(polygon->vertices[0], polygon->plane);
    polygon->encoded = encoded;
    encoded->cacheIndex = (int16_t)(polygon - topology->cache);
    polygon->occupied = true;
    return polygon;
}

void terrainPolygonRelease(TerrainTopology *topology, TerrainPolygon *polygon)
{
    if(topology->importedGroundCount && polygon>=topology->cache &&
       polygon<topology->cache+topology->cacheCapacity)
        topology->importedFirstFreeCache=std::min(topology->importedFirstFreeCache,
            static_cast<size_t>(polygon-topology->cache));
    if (polygon->encoded) polygon->encoded->cacheIndex = -1;
    polygon->occupied = false;
    polygon->encoded = NULL;
}

void terrainTopologyInitializeCache(TerrainTopology *topology,
                                    TerrainPolygon *storage, size_t capacity)
{
    topology->cache = storage;
    topology->cacheCapacity = capacity;
    topology->importedFirstFreeCache = 0;
    topology->oldest = NULL;
    topology->newest = NULL;
    memset(storage, 0, capacity * sizeof(*storage));
}

void terrainTopologyDispose(TerrainTopology *topology)
{
    TerrainPolygon *polygon = topology->oldest;
    while (polygon) {
        TerrainPolygon *next = polygon->next;
        terrainPolygonRelease(topology, polygon);
        polygon = next;
    }
    topology->cache = NULL;
    topology->cacheCapacity = 0;
    topology->oldest = NULL;
    topology->newest = NULL;
}

bool terrainTopologyLoadChunk(TerrainTopology *topology, const TerrainTopologyChunk *chunk)
{
    switch (chunk->kind) {
    case TERRAIN_CHUNK_BRANCHES:
        topology->branches = (const TerrainBranch *)chunk->records;
        topology->branchCount = chunk->count;
        return true;
    case TERRAIN_CHUNK_SQUARES:
        topology->squares = (const TerrainSquare *)chunk->records;
        topology->squareCount = chunk->count;
        return true;
    case TERRAIN_CHUNK_POLYGONS:
        topology->polygons = (TerrainEncodedPolygon *)chunk->records;
        topology->polygonCount = chunk->count;
        for (size_t i = 0; i < chunk->count; ++i) topology->polygons[i].cacheIndex = -1;
        return true;
    case TERRAIN_CHUNK_REFERENCES:
        topology->references = (const uint16_t *)chunk->records;
        topology->referenceCount = chunk->count;
        return true;
    default:
        return false;
    }
}

size_t terrainTopologyPurgeUnused(TerrainTopology *topology)
{
    size_t released = 0;
    TerrainPolygon *polygon = topology->oldest;
    while (polygon && released < 101) {
        TerrainPolygon *next = polygon->next;
        if (!polygon->references) {
            terrainSurfaceDetachPolygon(topology, polygon);
            terrainPolygonRelease(topology, polygon);
            ++released;
        }
        polygon = next;
    }
    return released;
}

TerrainPolygon *terrainTopologyAcquire(TerrainTopology *topology,
                                      TerrainEncodedPolygon *encoded)
{
    TerrainPolygon *polygon = NULL;
    if (encoded->cacheIndex >= 0 && (size_t)encoded->cacheIndex < topology->cacheCapacity) {
        polygon = &topology->cache[encoded->cacheIndex];
    } else {
        for (int attempt = 0; attempt < 2 && !polygon; ++attempt) {
            const size_t first=topology->importedGroundCount ? topology->importedFirstFreeCache:0;
            for (size_t i = first; i < topology->cacheCapacity; ++i) {
                if (!topology->cache[i].occupied) { polygon = &topology->cache[i]; break; }
            }
            if (!polygon && attempt == 0) terrainTopologyPurgeUnused(topology);
        }
        if (!polygon) return NULL;
        terrainPolygonDecode(topology, polygon, encoded);
        if(topology->importedGroundCount)
            topology->importedFirstFreeCache=static_cast<size_t>(polygon-topology->cache)+1;
        polygon->previous = topology->newest;
        polygon->next = NULL;
        if (topology->newest) topology->newest->next = polygon;
        else topology->oldest = polygon;
        topology->newest = polygon;
    }
    polygon->references = (uint8_t)(polygon->references + 1U);
    return polygon;
}

size_t terrainTopologyCollectBounds(TerrainTopology *topology,
                                    TerrainPolygon **output, size_t capacity,
                                    const float minimum[2], const float maximum[2])
{
    if(topology->importedGroundCount) {
        // The imported query uses the same signed16-bit carrier tree as
        // the original branch below. Preserve its bounds admission before
        // converting coordinates or iterating float32 cells. At enormous
        // finite positions, x/y+32 == x/y and those loops cannot advance.
        if(!(-32768.0f<minimum[0] && maximum[0]<32767.0f &&
             -32768.0f<minimum[1] && maximum[1]<32767.0f))return 0;
        // Reuse the querying surface's owned pointer storage directly. A
        // track can contain thousands of source triangles, but a query needs
        // neither a full-track temporary vector nor a per-tick heap buffer.
        size_t acquired=0;
        struct Collected {
            TerrainTopology* topology;TerrainPolygon** output;size_t& count;bool retain{};
            ~Collected() {
                for(size_t i=0;i<count;++i)output[i]->encoded->visited=0;
                if(!retain)terrainTopologyReleaseMany(topology,output,count);
            }
        } collected{topology,output,acquired};
        // The retained PAL carrier tree is an immutable index over legacy
        // resource coordinates. Exact imported corners below are already in
        // the selected world frame; inverse-transform only the tree query.
        const float treeLowY=topology->nativeReflectLegacyY?-maximum[1]:minimum[1];
        const float treeHighY=topology->nativeReflectLegacyY?-minimum[1]:maximum[1];
        for(float y=terrainTopologySquareCorner(treeLowY);y<=treeHighY;y+=32.0f)
            for(float x=terrainTopologySquareCorner(minimum[0]);x<=maximum[0];x+=32.0f) {
                const auto* square=terrainTopologyFindSquare(topology,x,y,false);if(!square)continue;
                for(int i=0;i<square->referenceCount;++i) {
                    auto* encoded=&topology->polygons[topology->references[square->firstReference+i]];
                    if(encoded->visited)continue;
                    const auto index=encoded-topology->polygons;const auto& exact=topology->importedGround[index];
                    float low[2]={exact.corners[0][0],exact.corners[0][1]},high[2]={low[0],low[1]};
                    for(int v=1;v<4;++v)for(int a=0;a<2;++a){low[a]=std::min(low[a],exact.corners[v][a]);high[a]=std::max(high[a],exact.corners[v][a]);}
                    if(low[0]>maximum[0] || low[1]>maximum[1] || high[0]<minimum[0] || high[1]<minimum[1])continue;
                    hp2::Require(output && acquired<capacity,"Imported terrain query exceeds its owned surface storage");
                    auto* polygon=terrainTopologyAcquire(topology,encoded);
                    hp2::Require(polygon,"Imported terrain decoded cache exhausted");
                    output[acquired++]=polygon;encoded->visited=1;
                }
            }
        collected.retain=true;
        return acquired;
    }
    TerrainEncodedPolygon *records[TERRAIN_SURFACE_POLYGON_LIMIT];
    size_t count = 0;
    if (capacity > TERRAIN_SURFACE_POLYGON_LIMIT) capacity = TERRAIN_SURFACE_POLYGON_LIMIT;
    if (-32768.0f < minimum[0] && maximum[0] < 32767.0f
            && -32768.0f < minimum[1] && maximum[1] < 32767.0f) {
        for (float y = terrainTopologySquareCorner(minimum[1]); y <= maximum[1]; y += 32.0f) {
            for (float x = terrainTopologySquareCorner(minimum[0]); x <= maximum[0]; x += 32.0f) {
                const TerrainSquare *square = terrainTopologyFindSquare(topology, x, y, false);
                count += terrainTopologyCollectSquare(topology, records + count, capacity - count, square, minimum, maximum);
            }
        }
    }
    size_t acquired = 0;
    for (size_t i = 0; i < count; ++i) {
        records[i]->visited = 0;
        TerrainPolygon *polygon = terrainTopologyAcquire(topology, records[i]);
        if (polygon) output[acquired++] = polygon;
    }
    return acquired;
}

TerrainSurface *terrainSurfaceInitialize(TerrainSurface *surface, TerrainTopology *topology)
{
    memset(surface, 0, sizeof(*surface));
    surface->topology = topology;
    surface->polygons=surface->inlinePolygons;
    surface->polygonCapacity=TERRAIN_SURFACE_POLYGON_LIMIT;
    if(topology->importedGroundCount>TERRAIN_SURFACE_POLYGON_LIMIT) {
        hp2::Require(topology->importedGroundCount<=topology->cacheCapacity,
            "Imported terrain decoded cache does not cover its authored ground");
        surface->polygons=new TerrainPolygon*[topology->importedGroundCount];
        surface->polygonCapacity=topology->importedGroundCount;
    }
    terrainSurfaceReset(surface);
    return surface;
}

void terrainSurfaceDispose(TerrainSurface *surface)
{
    terrainTopologyReleaseMany(surface->topology, surface->polygons, surface->polygonCount);
    surface->polygonCount = 0;
    surface->lastGround = NULL;
    if(surface->polygons!=surface->inlinePolygons)delete[] surface->polygons;
    surface->polygons=surface->inlinePolygons;
    surface->polygonCapacity=TERRAIN_SURFACE_POLYGON_LIMIT;
}

void terrainSurfaceReset(TerrainSurface *surface)
{
    vectorBoundsInitialize2(surface->queryMinimum, surface->queryMaximum);
    vectorBoundsInitialize2(surface->cacheMinimum, surface->cacheMaximum);
    terrainTopologyReleaseMany(surface->topology, surface->polygons, surface->polygonCount);
    surface->lastGround = NULL;
    surface->polygonCount = 0;
    surface->groundCount = 0;
    surface->barrierCount = 0;
    surface->overheadCount = 0;
    surface->importedGroundLayer = 0;
    surface->importedBoundaryOrdinal = -1;
    surface->importedBoundaryForward = 1;
}

void terrainSurfaceUpdate(TerrainSurface *surface, const float point[2],
                          float radius, const float direction[2])
{
    vectorBoundsInitialize2(surface->queryMinimum, surface->queryMaximum);
    vectorBoundsExpandRadius2(surface->queryMinimum, surface->queryMaximum, point, radius);
    if (vectorBoundsContainsBounds2(surface->cacheMinimum, surface->cacheMaximum,
                                    surface->queryMinimum, surface->queryMaximum)) return;
    terrainTopologyReleaseMany(surface->topology, surface->polygons, surface->polygonCount);
    surface->polygonCount = 0;
    surface->groundCount = 0;
    surface->barrierCount = 0;
    surface->overheadCount = 0;
    surface->lastGround = NULL;
    float padding = radius + 0.5f;
    if (direction) {
        float lookAhead = 0.15000000596046448f;
        for (int attempt = 0; attempt < 5; ++attempt) {
            float target[2];
            vectorBoundsInitialize2(surface->cacheMinimum, surface->cacheMaximum);
            vectorBoundsExpandRadius2(surface->cacheMinimum, surface->cacheMaximum, point, padding);
            vectorMultiplyAdd2(target, point, direction, lookAhead);
            vectorBoundsExpandRadius2(surface->cacheMinimum, surface->cacheMaximum, target, padding);
            float width = surface->cacheMinimum[0] - surface->cacheMaximum[0];
            float height = surface->cacheMinimum[1] - surface->cacheMaximum[1];
            if (sqrtf(width * width + height * height) < 28.799999237060547f) break;
            lookAhead *= 0.75f;
            if (attempt == 3) lookAhead = 0.0f;
        }
    } else {
        vectorBoundsInitialize2(surface->cacheMinimum, surface->cacheMaximum);
        vectorBoundsExpandRadius2(surface->cacheMinimum, surface->cacheMaximum, point, padding);
    }
    if(surface->topology->importedGroundCount) {
        const auto count=terrainTopologyCollectBounds(surface->topology,surface->polygons,
            surface->polygonCapacity,surface->cacheMinimum,surface->cacheMaximum);
        // The original category order is stable: ground, barriers, overhead.
        // Work within this surface's owned list; never truncate or relocate a
        // decoded polygon borrowed by physics/camera/audio/render surfaces.
        surface->polygonCount=count;
        auto* begin=surface->polygons;auto* end=begin+count;
        auto* groundEnd=std::stable_partition(begin,end,[](const TerrainPolygon* p){return !(p->flags&10);});
        auto* barrierEnd=std::stable_partition(groundEnd,end,[](const TerrainPolygon* p){return (p->flags&2)!=0;});
        surface->groundCount=static_cast<size_t>(groundEnd-begin);
        surface->barrierCount=static_cast<size_t>(barrierEnd-groundEnd);
        surface->overheadCount=static_cast<size_t>(end-barrierEnd);
        return;
    }
    TerrainPolygon *polygons[TERRAIN_SURFACE_POLYGON_LIMIT];
    size_t count = terrainTopologyCollectBounds(surface->topology, polygons,
                                                TERRAIN_SURFACE_POLYGON_LIMIT,
                                                surface->cacheMinimum, surface->cacheMaximum);
    size_t written = 0;
    for (size_t i = 0; i < count; ++i) {
        if (!(polygons[i]->flags & 10)) surface->polygons[written++] = polygons[i];
    }
    surface->groundCount = written;
    for (size_t i = 0; i < count; ++i) {
        if (polygons[i]->flags & 2) surface->polygons[written++] = polygons[i];
    }
    surface->barrierCount = written - surface->groundCount;
    for (size_t i = 0; i < count; ++i) {
        if (polygons[i]->flags & 8) surface->polygons[written++] = polygons[i];
    }
    surface->overheadCount = written - surface->groundCount - surface->barrierCount;
    surface->polygonCount = count;
}

static float maximumEdgeSide(const TerrainPolygon *polygon, const float point[4])
{
    static const unsigned edges[4][2] = {{0, 1}, {1, 2}, {3, 0}, {2, 3}};
    float side = -1.0f;
    for (int i = 0; i < polygon->vertexCount; ++i) {
        const float *first = polygon->vertices[edges[i][0]];
        const float *second = polygon->vertices[edges[i][1]];
        const float firstProduct = bScalarMultiply(bScalarAdd(second[1], -first[1]), bScalarAdd(point[0], -first[0]));
        const float secondProduct = bScalarMultiply(bScalarAdd(second[0], -first[0]), bScalarAdd(point[1], -first[1]));
        const float cross = bScalarAdd(firstProduct, -secondProduct);
        if (side < cross) side = cross;
        if (0.0f < side) break;
    }
    return side;
}

static uint32_t importedPolygonLayer(const TerrainTopology* topology,const TerrainPolygon* polygon)
{
    if(!topology || !topology->importedGroundCount || !polygon || !polygon->encoded)return 0;
    const auto index=polygon->encoded-topology->polygons;
    return index>=0 && static_cast<size_t>(index)<topology->importedGroundCount ?
        topology->importedGround[index].flags&15u:0;
}

static const TerrainImportedBoundaryGrid* importedBoundaryGrid(const TerrainTopology* topology,uint32_t compartment)
{
    for(size_t i=0;i<topology->importedBoundaryGridCount;++i)
        if(topology->importedBoundaryGrids[i].compartment==compartment)return &topology->importedBoundaryGrids[i];
    return nullptr;
}

static bool importedBoundaryCellCoordinates(const TerrainTopology* topology,const TerrainImportedBoundaryGrid* grid,const float point[3],long* x,long* z)
{
    if(!grid || grid->scale[0]==0 || grid->scale[1]==0)return false;
    const float pc[]{topology->nativeReflectLegacyY?point[1]:-point[1],-point[0]};long* output[]{x,z};
    for(unsigned axis=0;axis<2;++axis) {
        const float value=static_cast<float>((double(pc[axis])-grid->origin[axis])/grid->scale[axis]);
        if(!std::isfinite(value) || double(value)<double(std::numeric_limits<long>::min()) ||
            double(value)>double(std::numeric_limits<long>::max()))return false;
        // Source spatial_cell applies the active nearest-even integer
        // rounding after its float store; floor/trunc select different cells.
        *output[axis]=std::lrintf(value);
    }
    return true;
}

static bool importedBoundaryContains(const TerrainTopology* topology,uint32_t compartment,const float point[3])
{
    const auto* grid=importedBoundaryGrid(topology,compartment);long x,z;
    if(!importedBoundaryCellCoordinates(topology,grid,point,&x,&z) || x<0 || z<0 ||
        static_cast<uint32_t>(x)>=grid->columns || static_cast<uint32_t>(z)>=grid->rows)return false;
    const auto& cell=topology->importedBoundaryCells[grid->firstCell+static_cast<uint32_t>(z)*grid->columns+static_cast<uint32_t>(x)];
    for(unsigned i=0;i<cell.groundCount;++i) {
        const auto index=topology->importedBoundaryReferences[grid->firstReference+cell.firstReference+i];
        const auto& ground=topology->importedGround[index];bool inside=true;
        for(unsigned edge=0;edge<4;++edge) {
            const auto* a=ground.corners[edge];const auto* b=ground.corners[(edge+1)%4];
            if((double(b[0])-a[0])*(double(point[1])-a[1])-
                (double(b[1])-a[1])*(double(point[0])-a[0])<0.0){inside=false;break;}
        }
        if(inside)return true;
    }
    return false;
}

static bool importedBoundaryOrdinalValid(const TerrainSurface* surface)
{
    return surface && surface->topology && surface->importedBoundaryOrdinal>=0 &&
        static_cast<size_t>(surface->importedBoundaryOrdinal)<surface->topology->importedBoundaryOrderCount;
}

bool terrainImportedCompartmentAllows(const TerrainSurface* surface,uint32_t compartment)
{
    if(!surface || !surface->topology || !surface->topology->importedBoundaryOrderCount)return true;
    if(!importedBoundaryOrdinalValid(surface))return false;
    const auto* topology=surface->topology;const auto count=topology->importedBoundaryOrderCount;
    const auto ordinal=static_cast<size_t>(surface->importedBoundaryOrdinal);
    return compartment==topology->importedBoundaryOrder[ordinal] ||
        compartment==topology->importedBoundaryOrder[(ordinal+1)%count] ||
        compartment==topology->importedBoundaryOrder[(ordinal+count-1)%count];
}

void terrainImportedBoundaryUpdate(TerrainSurface* surface,const float point[3],int32_t forward)
{
    if(!surface || !surface->topology || !surface->topology->importedBoundaryOrderCount)return;
    const auto* topology=surface->topology;const auto count=topology->importedBoundaryOrderCount;
    surface->importedBoundaryForward=forward!=0;
    int32_t selected=surface->importedBoundaryOrdinal;
    const auto contains=[&](size_t ordinal){return importedBoundaryContains(topology,topology->importedBoundaryOrder[ordinal],point);};
    if(importedBoundaryOrdinalValid(surface)) {
        if(contains(static_cast<size_t>(selected)))return;
        const auto next=(static_cast<size_t>(selected)+1)%count,previous=(static_cast<size_t>(selected)+count-1)%count;
        if(contains(forward?next:previous))selected=static_cast<int32_t>(forward?next:previous);
        else if(contains(forward?previous:next))selected=static_cast<int32_t>(forward?previous:next);
        else selected=-1;
    }
    if(selected<0 || static_cast<size_t>(selected)>=count) {
        // Per-body Windows adaptation: unlike the console's three streamed
        // player compartments, every body can be placed/replayed anywhere.
        // Reseed from the authored Drive Path, without a radius or generated
        // centre. Continuous transitions above retain repeated IDs. Native49
        // also admits the finite segment between consecutive points in one
        // occurrence: nearest-point sampling otherwise prefers a dense lower
        // road over a sparsely sampled bridge passing beside this body.
        double best=std::numeric_limits<double>::max();
        for(size_t i=0;i<topology->importedBoundarySeedCount;++i) {
            const auto& seed=topology->importedBoundarySeeds[i];double distance=0;
            for(unsigned a=0;a<3;++a){const double d=double(point[a])-seed.position[a];distance+=d*d;}
            if(topology->nativePreparedInputVersion>=49u && i+1<topology->importedBoundarySeedCount) {
                const auto& next=topology->importedBoundarySeeds[i+1];
                if(next.ordinal==seed.ordinal) {
                    double numerator=0,denominator=0;
                    for(unsigned a=0;a<3;++a) {
                        const double delta=double(next.position[a])-seed.position[a];
                        numerator+=(double(point[a])-seed.position[a])*delta;denominator+=delta*delta;
                    }
                    if(denominator>0) {
                        const double t=std::clamp(numerator/denominator,0.0,1.0);distance=0;
                        for(unsigned a=0;a<3;++a) {
                            const double delta=double(point[a])-(seed.position[a]+t*(double(next.position[a])-seed.position[a]));
                            distance+=delta*delta;
                        }
                    }
                }
            }
            if(distance<best){best=distance;selected=static_cast<int32_t>(seed.ordinal);}
        }
        hp2::Require(selected>=0 && static_cast<size_t>(selected)<count,"Imported boundary window has no authored seed");
        if(!contains(static_cast<size_t>(selected))) {
            const auto seed=static_cast<size_t>(selected);
            for(size_t step=1;step<count;++step) {
                const auto candidate=forward?(seed+step)%count:(seed+count-step)%count;
                if(contains(candidate)){selected=static_cast<int32_t>(candidate);break;}
            }
        }
    }
    if(surface->importedBoundaryOrdinal!=selected)surface->lastGround=nullptr;
    surface->importedBoundaryOrdinal=selected;
}

bool terrainImportedBoundaryAdvance(TerrainSurface* surface,const float point[3],int32_t forward)
{
    if(!surface || !surface->topology || !surface->topology->importedBoundaryOrderCount)return false;
    if(!importedBoundaryOrdinalValid(surface))terrainImportedBoundaryUpdate(surface,point,forward);
    const auto* topology=surface->topology;const auto count=topology->importedBoundaryOrderCount;
    surface->importedBoundaryForward=forward!=0;
    const auto current=static_cast<size_t>(surface->importedBoundaryOrdinal);
    const auto contains=[&](size_t ordinal){return importedBoundaryContains(topology,topology->importedBoundaryOrder[ordinal],point);};
    if(contains(current))return true;
    const auto next=(current+1)%count,previous=(current+count-1)%count;
    int32_t selected=surface->importedBoundaryOrdinal;
    if(contains(forward?next:previous))selected=static_cast<int32_t>(forward?next:previous);
    else if(contains(forward?previous:next))selected=static_cast<int32_t>(forward?previous:next);
    else return false; // Source advance_track retains its phase/window off-road.
    if(surface->importedBoundaryOrdinal!=selected)surface->lastGround=nullptr;
    surface->importedBoundaryOrdinal=selected;
    return true;
}

bool terrainImportedBoundaryEdgeAllows(const TerrainSurface* surface,const TerrainImportedEdge* edge,
    const float minimum[3],const float maximum[3])
{
    if(!surface || !surface->topology || !surface->topology->importedBoundaryOrderCount ||
        edge->groundIndex==std::numeric_limits<uint32_t>::max())return true;
    if(!terrainImportedCompartmentAllows(surface,edge->sourceCompartment))return false;
    const auto* topology=surface->topology;const auto* grid=importedBoundaryGrid(topology,edge->sourceCompartment);
    long x0,z0,x1,z1;
    if(!importedBoundaryCellCoordinates(topology,grid,minimum,&x1,&z1) || !importedBoundaryCellCoordinates(topology,grid,maximum,&x0,&z0))return false;
    if(topology->nativeReflectLegacyY)std::swap(x0,x1);
    x0=std::max(0L,x0);z0=std::max(0L,z0);x1=std::min(static_cast<long>(grid->columns)-1,x1);z1=std::min(static_cast<long>(grid->rows)-1,z1);
    bool indexed=false;
    for(long z=z0;z<=z1 && !indexed;++z)for(long x=x0;x<=x1 && !indexed;++x) {
        const auto& cell=topology->importedBoundaryCells[grid->firstCell+static_cast<uint32_t>(z)*grid->columns+static_cast<uint32_t>(x)];
        for(unsigned i=0;i<cell.boundaryCount;++i)if(topology->importedBoundaryReferences[grid->firstReference+cell.firstReference+i]==edge->groundIndex){indexed=true;break;}
    }
    if(!indexed)return false;
    if(edge->sourceCode==-1) {
        const float outside[]{edge->outsideProbe[0],edge->outsideProbe[1],edge->first[2]};
        const auto ordinal=static_cast<size_t>(surface->importedBoundaryOrdinal),count=topology->importedBoundaryOrderCount;
        for(const auto at:{(ordinal+count-1)%count,ordinal,(ordinal+1)%count}) {
            const auto compartment=topology->importedBoundaryOrder[at];
            if(compartment!=edge->sourceCompartment && importedBoundaryContains(topology,compartment,outside))return false;
        }
    }
    return true;
}

bool terrainImportedLayerAllows(const TerrainSurface* surface,const TerrainPolygon* polygon)
{
    if(!surface || !surface->topology || !surface->topology->importedGroundCount)return true;
    if(polygon && polygon->encoded) {
        const auto index=polygon->encoded-surface->topology->polygons;
        if(index>=0 && static_cast<size_t>(index)<surface->topology->importedGroundCount &&
            !terrainImportedCompartmentAllows(surface,surface->topology->importedGround[index].compartment))return false;
    }
    const auto candidate=importedPolygonLayer(surface->topology,polygon);
    return !surface->importedGroundLayer || !candidate || surface->importedGroundLayer==candidate;
}

static float terrainSurfaceElevationQuery(TerrainSurface *surface, const float point[4],
    int32_t *materialIndex, float normal[4], bool *found,bool updateWindow,
    TerrainPolygon** selectedPolygon=nullptr)
{
    if(selectedPolygon)*selectedPolygon=nullptr;
    if(updateWindow && surface->topology->importedBoundaryOrderCount) {
        bool within=false;
        if(importedBoundaryOrdinalValid(surface)) {
            const auto* topology=surface->topology;const auto ordinal=static_cast<size_t>(surface->importedBoundaryOrdinal),count=topology->importedBoundaryOrderCount;
            for(const auto at:{(ordinal+count-1)%count,ordinal,(ordinal+1)%count})
                within|=importedBoundaryContains(topology,topology->importedBoundaryOrder[at],point);
        }
        if(!within)terrainImportedBoundaryUpdate(surface,point,static_cast<int32_t>(surface->importedBoundaryForward));
    }
    if (found) *found = true;
    if (surface->lastGround && terrainImportedLayerAllows(surface,surface->lastGround) && maximumEdgeSide(surface->lastGround, point) < 0.0f) {
        TerrainPolygon *polygon = surface->lastGround;
        if(selectedPolygon)*selectedPolygon=polygon;
        surface->importedGroundLayer=importedPolygonLayer(surface->topology,polygon);
        float height = terrainSurfacePolygonElevation(polygon, point);
        if (materialIndex) *materialIndex = polygon->materialIndex;
        if (normal) memcpy(normal, polygon->plane, sizeof(polygon->plane));
        return height;
    }
    if (!vectorBoundsContainsPoint2(surface->queryMinimum, surface->queryMaximum, point, 0.0f))
        terrainSurfaceUpdate(surface, point, 8.0f, NULL);
    float height = -FLT_MAX;
    float limit = bScalarAdd(point[2], 1.0f);
    int selected = -1;
    for (int pass = 0; pass < 2 && selected < 0; ++pass) {
        for (size_t i = 0; i < surface->groundCount; ++i) {
            TerrainPolygon *polygon = surface->polygons[i];
            if(!terrainImportedLayerAllows(surface,polygon))continue;
            if (polygon->minimum[0] > point[0] || point[0] > polygon->maximum[0]
                    || polygon->minimum[1] > point[1] || point[1] > polygon->maximum[1]) continue;
            float side = maximumEdgeSide(polygon, point);
            if (!(side <= 0.0f)) continue;
            float candidate = terrainSurfacePolygonElevation(polygon, point);
            if (!(height < candidate && candidate < limit)) continue;
            height = candidate;
            if (!(polygon->flags & 1) && side < 0.0f) {
                surface->lastGround = polygon;
                selected = (int)i;
                break;
            }
            selected = (int)i;
        }
        limit = FLT_MAX;
    }
    if (selected < 0) {
        surface->importedGroundLayer=0;
        if (found) *found = false;
        if (materialIndex) *materialIndex = 1;
        if (normal) { normal[0] = 0.0f; normal[1] = 0.0f; normal[2] = -1.0f; }
        return point[2];
    }
    TerrainPolygon *polygon = surface->polygons[selected];
    if(selectedPolygon)*selectedPolygon=polygon;
    surface->importedGroundLayer=importedPolygonLayer(surface->topology,polygon);
    if (selected > 4) {
        memmove(surface->polygons + 1, surface->polygons,
                (size_t)selected * sizeof(surface->polygons[0]));
        surface->polygons[0] = polygon;
    }
    if (materialIndex) *materialIndex = polygon->materialIndex;
    if (normal) memcpy(normal, polygon->plane, sizeof(polygon->plane));
    return height;
}

float terrainSurfaceElevation(TerrainSurface *surface, const float point[4],
    int32_t *materialIndex, float normal[4], bool *found)
{
    return terrainSurfaceElevationQuery(surface,point,materialIndex,normal,found,true);
}

float terrainSurfaceElevationInWindow(TerrainSurface *surface,const float point[4],
    int32_t *materialIndex,float normal[4],bool *found)
{
    hp2::Require(surface && surface->topology && (!surface->topology->importedBoundaryOrderCount ||
        importedBoundaryOrdinalValid(surface)),"Source candidate ground query has no borrowed player window");
    return terrainSurfaceElevationQuery(surface,point,materialIndex,normal,found,false);
}

bool terrainSurfaceImportedFlightBindGround(TerrainSurface* surface,const float point[4],uint32_t index)
{
    if(!surface)return false;
    if(index==UINT32_MAX){surface->lastGround=nullptr;return true;}
    if(!surface->topology || index>=surface->topology->importedGroundCount)return false;
    const auto find=[&]() -> TerrainPolygon* {
        for(size_t i=0;i<surface->polygonCount;++i)
            if(surface->polygons[i]->encoded==surface->topology->polygons+index)return surface->polygons[i];
        return nullptr;
    };
    auto* polygon=find();
    if(!polygon){terrainSurfaceUpdate(surface,point,8.0f,nullptr);polygon=find();}
    if(!polygon)return false;
    surface->lastGround=polygon;
    surface->importedGroundLayer=surface->topology->importedGround[index].flags&15u;
    return true;
}

float terrainSurfaceImportedFlightElevation(TerrainSurface* surface,const float point[4],
    int32_t* materialIndex,float normal[4],bool* found,bool updateWindow,const TerrainSurface* boundaryOwner)
{
    hp2::Require(surface && surface->topology && surface->topology->importedGroundCount,
        "PC flight ground query has no imported topology");
    auto* topology=surface->topology;if(found)*found=false;
    const auto contains=[&](const TerrainImportedGround& ground) {
        for(unsigned edge=0;edge<4;++edge) {
            const auto* a=ground.corners[edge];const auto* b=ground.corners[(edge+1)%4];
            if((double(b[0])-a[0])*(double(point[1])-a[1])-
                (double(b[1])-a[1])*(double(point[0])-a[0])<0)return false;
        }
        return true;
    };
    const auto publish=[&](uint32_t index) {
        hp2::Require(terrainSurfaceImportedFlightBindGround(surface,point,index),
            "PC flight ground lost its decoded polygon owner");
        const auto& g=topology->importedGround[index];
        hp2::Require(g.normal[2]!=0,"PC flight ground has a vertical contact plane");
        if(found)*found=true;
        if(materialIndex)*materialIndex=surface->lastGround->materialIndex;
        if(normal)std::copy_n(surface->lastGround->plane,4,normal);
        return static_cast<float>(double(g.corners[0][2])-
            (((double(point[0])-g.corners[0][0])*g.normal[0]+
              (double(point[1])-g.corners[0][1])*g.normal[1])/g.normal[2]));
    };
    if(surface->lastGround && surface->lastGround->encoded) {
        const auto index=surface->lastGround->encoded-topology->polygons;
        if(index>=0 && static_cast<size_t>(index)<topology->importedGroundCount && contains(topology->importedGround[index]))
            return publish(static_cast<uint32_t>(index));
    }
    const auto layer=surface->importedGroundLayer;
    if(boundaryOwner) {
        hp2::Require(boundaryOwner->topology==topology && importedBoundaryOrdinalValid(boundaryOwner),
            "PC flight ground has no source player boundary owner");
        surface->importedBoundaryOrdinal=boundaryOwner->importedBoundaryOrdinal;
        surface->importedBoundaryForward=boundaryOwner->importedBoundaryForward;
    } else if(updateWindow)terrainImportedBoundaryUpdate(surface,point,static_cast<int32_t>(surface->importedBoundaryForward));
    hp2::Require(importedBoundaryOrdinalValid(surface),"PC flight ground query has no source boundary window");
    const auto count=topology->importedBoundaryOrderCount,at=static_cast<size_t>(surface->importedBoundaryOrdinal);
    const auto previous=surface->importedBoundaryForward?(at+count-1)%count:(at+1)%count;
    const auto next=surface->importedBoundaryForward?(at+1)%count:(at+count-1)%count;
    // sample_ground asks global player0 boundary(1,0,2): at,+1,-1.
    // Preserve native39's older aircraft-local traversal for its replays.
    const std::array<size_t,3> ordinals=boundaryOwner ?
        std::array<size_t,3>{at,(at+1)%count,(at+count-1)%count} :
        std::array<size_t,3>{at,previous,next};
    for(const auto ordinal:ordinals) {
        const auto* grid=importedBoundaryGrid(topology,topology->importedBoundaryOrder[ordinal]);long x,z;
        if(!importedBoundaryCellCoordinates(topology,grid,point,&x,&z) || x<0 || z<0 ||
            static_cast<uint32_t>(x)>=grid->columns || static_cast<uint32_t>(z)>=grid->rows)continue;
        const auto& cell=topology->importedBoundaryCells[grid->firstCell+static_cast<size_t>(z)*grid->columns+static_cast<size_t>(x)];
        uint32_t selected=UINT32_MAX;
        const float ceiling=static_cast<float>(double(point[2])+2.0);
        for(unsigned i=0;i<cell.groundCount;++i) {
            const auto index=topology->importedBoundaryReferences[grid->firstReference+cell.firstReference+i];
            const auto& ground=topology->importedGround[index];const auto candidateLayer=ground.flags&15u;
            if(!(ground.corners[0][2]<ceiling) || (layer && candidateLayer && layer!=candidateLayer) || !contains(ground))continue;
            selected=index;
            if(double(point[2])-2.0<double(ground.corners[0][2]))break;
        }
        if(selected!=UINT32_MAX)return publish(selected);
    }
    surface->lastGround=nullptr;surface->importedGroundLayer=0;
    if(materialIndex)*materialIndex=1;
    if(normal){normal[0]=normal[1]=normal[3]=0;normal[2]=-1;}
    return point[2];
}

const TerrainImportedGround* terrainSurfaceImportedGround(TerrainSurface* surface,const float point[4])
{
    if(!surface || !surface->topology || !surface->topology->importedGroundCount ||
        (surface->topology->importedBoundaryOrderCount && !importedBoundaryOrdinalValid(surface)))return nullptr;
    // The physical cache is only observed. Even updateWindow=false can
    // replace lastGround/layer and reorder a surface's polygons. A matching
    // cached polygon needs no scratch allocation; the uncommon cache miss
    // borrows an independent surface for the identical existing selection.
    const auto source=[&](const TerrainPolygon* polygon)->const TerrainImportedGround* {
        if(!polygon || !polygon->encoded)return nullptr;
        const auto index=polygon->encoded-surface->topology->polygons;
        hp2::Require(index>=0 && static_cast<size_t>(index)<surface->topology->importedGroundCount,
            "Selected physical ground lost its imported source identity");
        return &surface->topology->importedGround[index];
    };
    TerrainPolygon* selected=surface->lastGround;
    if(!selected || !terrainImportedLayerAllows(surface,selected) || !(maximumEdgeSide(selected,point)<0.0f)) {
        hp2::ScopedTerrainSurface scratch(surface);bool found=false;
        terrainSurfaceElevationQuery(scratch.Get(),point,nullptr,nullptr,&found,false,&selected);
        if(!found)return nullptr;
        return source(selected);
    }
    return source(selected);
}

bool terrainSurfaceImportedPavedSpan(const TerrainSurface* surface,const float anchor[4],
    const float across[2],const float bounds[2],float output[2])
{
    if(!surface || !surface->topology || !surface->topology->importedGroundCount ||
        !anchor || !across || !bounds || !output)return false;
    const auto* topology=surface->topology;
    if(topology->importedBoundaryOrderCount && !importedBoundaryOrdinalValid(surface))return false;
    if(!std::isfinite(anchor[0]) || !std::isfinite(anchor[1]) || !std::isfinite(anchor[2]) || !std::isfinite(across[0]) ||
        !std::isfinite(across[1]) || (across[0]==0.0f && across[1]==0.0f) ||
        !std::isfinite(bounds[0]) || !std::isfinite(bounds[1]) || !(bounds[0]<bounds[1]))return false;
    // The retained32m carrier indexes legacy coordinates. Only inverse the
    // query; exact imported F32 corners already use the chosen world frame.
    float low[2],high[2];
    for(unsigned a=0;a<2;++a) {
        const float first=anchor[a]+across[a]*bounds[0],last=anchor[a]+across[a]*bounds[1];
        low[a]=std::min(first,last);high[a]=std::max(first,last);
    }
    const float lowY=topology->nativeReflectLegacyY?-high[1]:low[1];
    const float highY=topology->nativeReflectLegacyY?-low[1]:high[1];
    std::vector<uint32_t> candidates;
    for(float y=terrainTopologySquareCorner(lowY);y<=highY;y+=32.0f)
        for(float x=terrainTopologySquareCorner(low[0]);x<=high[0];x+=32.0f) {
            const auto* square=terrainTopologyFindSquare(topology,x,y,false);if(!square)continue;
            for(int i=0;i<square->referenceCount;++i) {
                const auto index=topology->references[square->firstReference+i];
                if(index<topology->importedGroundCount)candidates.push_back(index);
            }
        }
    // Preserve immutable source-ground order without touching shared visited
    // bits, decoded cache references or the caller's physical surface.
    std::sort(candidates.begin(),candidates.end());candidates.erase(std::unique(candidates.begin(),candidates.end()),candidates.end());
    const auto paved=[](uint32_t source) {
        // Original solver_saved_data surface_parameters[23][48], word0==22;
        // source0 is separately named kNODRIVE_SURFACE, not a usable road.
        switch(source){case 1:case 11:case 12:case 13:case 17:case 18:case 19:case 20:case 22:return true;default:return false;}
    };
    struct Span {double first,last;uint32_t ground;};std::vector<Span> spans;
    for(const auto index:candidates) {
        const auto& ground=topology->importedGround[index];if(!paved(ground.surface))continue;
        TerrainPolygon owner{};owner.encoded=topology->polygons+index;
        if(!terrainImportedLayerAllows(surface,&owner))continue;
        const unsigned count=(owner.encoded->flags&16u)?4u:3u;
        double area=0;for(unsigned e=0;e<count;++e){const auto* a=ground.corners[e];const auto* b=ground.corners[(e+1)%count];area+=double(a[0])*b[1]-double(b[0])*a[1];}
        if(area==0)continue;const double winding=area>0?1.0:-1.0;
        double first=bounds[0],last=bounds[1];
        for(unsigned e=0;e<count && first<=last;++e) {
            const auto* a=ground.corners[e];const auto* b=ground.corners[(e+1)%count];
            const double x=double(b[0])-a[0],y=double(b[1])-a[1];
            const double side=(x*(double(anchor[1])-a[1])-y*(double(anchor[0])-a[0]))*winding;
            const double rate=(x*across[1]-y*across[0])*winding;
            if(rate>0)first=std::max(first,-side/rate);
            else if(rate<0)last=std::min(last,-side/rate);
            else if(side<0){first=1;last=0;}
        }
        if(first<=last)spans.push_back({first,last,index});
    }
    if(spans.empty())return false;
    struct Edge {std::array<float,6> key;size_t span;};std::vector<Edge> edges;
    std::vector<size_t> parents(spans.size());
    for(size_t i=0;i<spans.size();++i) {
        parents[i]=i;const auto index=spans[i].ground;const auto& ground=topology->importedGround[index];
        const unsigned count=(topology->polygons[index].flags&16u)?4u:3u;
        for(unsigned e=0;e<count;++e) {
            std::array<float,3> a{},b{};std::copy_n(ground.corners[e],3,a.begin());std::copy_n(ground.corners[(e+1)%count],3,b.begin());
            if(a==b)continue;if(b<a)std::swap(a,b);Edge edge{};edge.span=i;
            std::copy(a.begin(),a.end(),edge.key.begin());std::copy(b.begin(),b.end(),edge.key.begin()+3);edges.push_back(edge);
        }
    }
    const auto root=[&](size_t i){while(parents[i]!=i){parents[i]=parents[parents[i]];i=parents[i];}return i;};
    std::sort(edges.begin(),edges.end(),[](const auto& a,const auto& b){return a.key<b.key;});
    for(size_t first=0;first<edges.size();) {
        size_t last=first+1;while(last<edges.size() && edges[last].key==edges[first].key)++last;
        for(size_t a=first;a<last;++a)for(size_t b=a+1;b<last;++b) {
            const auto i=edges[a].span,j=edges[b].span;
            if(spans[i].first<=spans[j].last && spans[j].first<=spans[i].last)parents[root(i)]=root(j);
        }
        first=last;
    }
    struct Component {double first{std::numeric_limits<double>::infinity()},last{-std::numeric_limits<double>::infinity()};uint32_t ground{UINT32_MAX};};
    std::vector<Component> components(spans.size());
    for(size_t i=0;i<spans.size();++i){auto& component=components[root(i)];component.first=std::min(component.first,spans[i].first);
        component.last=std::max(component.last,spans[i].last);component.ground=std::min(component.ground,spans[i].ground);}
    // An AIP centre can lie inside one of two carriageways. Its raw half
    // midpoint is then in the raised median, and the nearest paved piece
    // can still be the SAME carriageway for both travel banks. The authored
    // outer half-edge identifies the requested physical side instead.
    const double outer=std::fabs(bounds[0])>std::fabs(bounds[1])?bounds[0]:bounds[1];
    std::vector<double> heightErrors(spans.size(),std::numeric_limits<double>::infinity());
    for(size_t i=0;i<spans.size();++i) {
        const auto componentIndex=root(i);const auto& component=components[componentIndex];
        const double t=std::clamp(outer,component.first,component.last);
        if(t<spans[i].first || spans[i].last<t)continue;
        const auto& ground=topology->importedGround[spans[i].ground];
        const double constant=double(ground.normal[0])*ground.corners[0][0]+double(ground.normal[1])*ground.corners[0][1]+double(ground.normal[2])*ground.corners[0][2];
        const double z=(constant-double(ground.normal[0])*(double(anchor[0])+across[0]*t)-
            double(ground.normal[1])*(double(anchor[1])+across[1]*t))/ground.normal[2];
        heightErrors[componentIndex]=std::min(heightErrors[componentIndex],std::fabs(z-anchor[2]));
    }
    // Layer0 is unconditional. Vertically separate decks can remain at the
    // same XY. Only equal nearest-outer distances share that same XY on a
    // directed half: use height there, never to rank disjoint carriageways
    // by tiny slope/quantization differences before their physical side.
    double heightError=std::numeric_limits<double>::infinity(),distance=std::numeric_limits<double>::infinity();
    const Component* selected=nullptr;
    for(size_t i=0;i<components.size();++i)if(components[i].first<components[i].last) {
        const auto& component=components[i];
        const double delta=outer<component.first?component.first-outer:outer>component.last?outer-component.last:0.0;
        if(delta<distance || (delta==distance && (heightErrors[i]<heightError ||
            (heightErrors[i]==heightError && selected && component.ground<selected->ground)))) {
            selected=&component;heightError=heightErrors[i];distance=delta;
        }
    }
    if(!selected)return false;
    float first=static_cast<float>(selected->first),last=static_cast<float>(selected->last);
    if(double(first)<selected->first)first=std::nextafter(first,std::numeric_limits<float>::infinity());
    if(double(last)>selected->last)last=std::nextafter(last,-std::numeric_limits<float>::infinity());
    if(!(first<last))return false;output[0]=first;output[1]=last;return true;
}

bool terrainSurfaceHasGround(TerrainSurface *surface, const float point[2])
{
    float sample[4] = {point[0], point[1], 99999.1015625f, 0.0f};
    if(surface->topology->importedBoundaryOrderCount && !importedBoundaryOrdinalValid(surface)) {
        // This retail query supplies XY only. Its sentinel height belongs
        // to the elevation search, never to source occurrence selection.
        // A standalone native 2D query has no body: seed it by authored XY,
        // retaining that seed's actual height for the initial window lookup.
        const auto* topology=surface->topology;double best=std::numeric_limits<double>::max();
        const TerrainImportedBoundarySeed* selected=nullptr;
        for(size_t index=0;index<topology->importedBoundarySeedCount;++index) {
            const auto& seed=topology->importedBoundarySeeds[index];
            const double x=double(point[0])-seed.position[0],y=double(point[1])-seed.position[1],distance=x*x+y*y;
            if(distance<best){best=distance;selected=&seed;}
        }
        hp2::Require(selected,"Source 2D ground query has no authored occurrence seed");
        const float placement[3]{point[0],point[1],selected->position[2]};
        surface->importedBoundaryOrdinal=static_cast<int32_t>(selected->ordinal);
        terrainImportedBoundaryUpdate(surface,placement,1);
    }
    bool found;
    if(surface->topology->importedBoundaryOrderCount) {
        // Preserve the complete physical contact owner, including its
        // height-sensitive lastGround fast cache. A high 2D sentinel may
        // otherwise cache an upper floor for the next real chassis query.
        hp2::ScopedTerrainSurface probe(surface);
        (void)terrainSurfaceElevationQuery(probe.Get(),sample,NULL,NULL,&found,false);
    } else (void)terrainSurfaceElevationQuery(surface,sample,NULL,NULL,&found,false);
    return found;
}

bool terrainSurfaceVisitQueryPolygons(const TerrainSurface* surface,
    const float reference[4],const float minimum[4],const float maximum[4],
    TerrainQueryPolygonVisitor visitor,void* context)
{
    TerrainSurface query=*surface;
    const auto* topology=query.topology;
    if(topology->importedBoundaryOrderCount && !importedBoundaryOrdinalValid(&query))
        terrainImportedBoundaryUpdate(&query,reference,static_cast<int32_t>(query.importedBoundaryForward));
    for(size_t i=0;i<query.polygonCount;++i) {
        const auto* polygon=query.polygons[i];
        if(topology->importedGroundCount && !terrainImportedLayerAllows(&query,polygon))continue;
        if(!visitor(polygon,context))return false;
    }
    if(!topology->importedEdgeCount && !topology->importedFiniteFaceCount)return true;
    // Small local storage is only a scratch allocation. Dense source cells
    // retain every result in a dynamically sized list, without a query cap.
    std::array<uint32_t,48> local{};std::vector<uint32_t> expanded;
    auto count=terrainImportedEdgesCollect(topology,minimum,maximum,local.data(),local.size());
    auto* indices=local.data();
    if(count>local.size()) {
        expanded.resize(count);indices=expanded.data();
        hp2::Require(terrainImportedEdgesCollect(topology,minimum,maximum,indices,count)==count,
            "Imported query edge owner changed during collection");
    }
    for(size_t i=0;i<count;++i) {
        const auto& edge=topology->importedEdges[indices[i]];
        if(query.importedGroundLayer && (edge.sourceFlags&15u) && query.importedGroundLayer!=(edge.sourceFlags&15u))continue;
        if(!terrainImportedBoundaryEdgeAllows(&query,&edge,minimum,maximum))continue;
        TerrainPolygon polygon{};
        if(terrainImportedEdgeClip(&edge,minimum[2],maximum[2],&polygon) && !visitor(&polygon,context))return false;
    }
    count=terrainImportedFiniteFacesCollect(topology,minimum,maximum,local.data(),local.size());indices=local.data();
    if(count>local.size()) {
        expanded.resize(count);indices=expanded.data();
        hp2::Require(terrainImportedFiniteFacesCollect(topology,minimum,maximum,indices,count)==count,
            "Imported query finite-face owner changed during collection");
    }
    for(size_t i=0;i<count;++i) {
        const auto& face=topology->importedFiniteFaces[indices[i]];
        if(terrainImportedFiniteFaceAllows(&query,&face,minimum,maximum) && !visitor(&face.polygon,context))return false;
    }
    return true;
}

bool terrainSurfaceIntersectsSegment(const TerrainSurface *surface,
                                     const float first[4], const float second[4], float radius)
{
    float minimum[4], maximum[4];
    vectorBoundsFromPoint3(minimum, maximum, first);
    terrainBoundsExpandRadius3(minimum, maximum, second, radius);
    struct Query {const float *first,*second,*minimum,*maximum;float closest=999999.0f;bool hit=false;};
    Query query{first,second,minimum,maximum};
    const auto visit=[](const TerrainPolygon* polygon,void* context) {
        auto& q=*static_cast<Query*>(context);
        if(terrainPolygonTestSegment(polygon,&q.closest,q.first,q.second,q.minimum,q.maximum,false))q.hit=true;
        return !q.hit;
    };
    terrainSurfaceVisitQueryPolygons(surface,first,minimum,maximum,visit,&query);
    return query.hit;
}

bool terrainSurfaceConstrainSegment(const TerrainSurface *surface, int mode,
                                    bool twoSided, const float first[4],
                                    float second[4], float radius, float extraHeight)
{
    float minimum[4], maximum[4];
    vectorBoundsFromPoint3(minimum, maximum, first);
    terrainBoundsExpandRadius3(minimum, maximum, second, radius);
    struct Query {const float *first,*second,*minimum,*maximum;bool twoSided;float closest=999999.0f;TerrainPolygon hit{};};
    Query query{first,second,minimum,maximum,twoSided};
    const auto visit=[](const TerrainPolygon* polygon,void* context) {
        auto& q=*static_cast<Query*>(context);
        if(terrainPolygonTestSegment(polygon,&q.closest,q.first,q.second,q.minimum,q.maximum,q.twoSided))q.hit=*polygon;
        return true;
    };
    terrainSurfaceVisitQueryPolygons(surface,first,minimum,maximum,visit,&query);
    const float closestDistance=query.closest;const TerrainPolygon* hit=&query.hit;
    float delta[4];
    for (size_t i = 0; i < 4; ++i) delta[i] = second[i] - first[i];
    float length = sqrtf(terrainSurfaceDot3(delta, delta));
    if (!(closestDistance < length)) return false;
    if (mode == 1 || (mode == 0 && (hit->flags & 2))) {
        float distance = closestDistance - radius;
        float fraction = distance / length;
        vectorSetLength3(delta, delta, distance);
        if (mode == 0) delta[2] += extraHeight * (1.0f - fraction);
        for (size_t i = 0; i < 4; ++i) second[i] = first[i] + delta[i];
        return true;
    }
    if (mode != 0) return true;
    float elevation = terrainSurfacePolygonElevation(hit, second);
    second[2] = (hit->flags & 8) ? elevation - radius : elevation + radius;
    return true;
}

float terrainMaterialNoise(int32_t x, int32_t y)
{
    static const float samples[16] = {
        -0.5f, -0.2f, 0.5f, 0.2f, -0.4f, -0.1f, 0.2f, 0.5f,
        -0.2f, -0.5f, 0.4f, -0.3f, 0.3f, 0.0f, -0.2f, 0.1f
    };
    uint32_t first = (uint32_t)x * (uint32_t)y;
    uint32_t second = ((uint32_t)x + 1U) * ((uint32_t)y + 1U);
    return samples[(first * 11U + second * 13U) & 15U];
}

float terrainMaterialDisplacement(const TerrainMaterial *material, const float point[4])
{
    const float x = bScalarMultiply(point[0], material->displacementFrequency);
    const float y = bScalarMultiply(point[1], material->displacementFrequency);
    float wholeX = (float)(int32_t)x;
    float wholeY = (float)(int32_t)y;
    if (x < wholeX) wholeX = bScalarAdd(wholeX, -1.0f);
    if (y < wholeY) wholeY = bScalarAdd(wholeY, -1.0f);
    int32_t cellX = (int32_t)wholeX, cellY = (int32_t)wholeY;
    const float partX = bScalarAdd(x, -wholeX), partY = bScalarAdd(y, -wholeY);
    const float remainingY = bScalarAdd(1.0f, -partY);
    const float remainingX = bScalarAdd(1.0f, -partX);
    const float first = bScalarMultiply(bScalarMultiply(remainingX, remainingY), terrainMaterialNoise(cellX, cellY));
    const float second = bScalarMultiply(bScalarMultiply(partX, remainingY), terrainMaterialNoise(cellX + 1, cellY));
    float sum = bScalarAdd(first, second);
    const float third = bScalarMultiply(bScalarMultiply(remainingX, partY), terrainMaterialNoise(cellX, cellY + 1));
    sum = bScalarAdd(sum, third);
    const float fourth = bScalarMultiply(bScalarMultiply(partX, partY), terrainMaterialNoise(cellX + 1, cellY + 1));
    sum = bScalarAdd(sum, fourth);
    return bScalarMultiply(sum, material->displacementAmplitude);
}

// Native decoded-resource/cache lifetime of the same identified topology owner.
namespace hp2 {
namespace {
constexpr std::uint32_t kBranches = 0x00034130;
constexpr std::uint32_t kSquares = 0x00034131;
constexpr std::uint32_t kPolygons = 0x00034132;
constexpr std::uint32_t kReferences = 0x00034133;

void FindTopology(const std::vector<std::uint8_t>& bytes,
                  std::size_t begin, std::size_t length, unsigned depth,
                  std::array<Chunk, 4>& found, std::array<bool, 4>& present) {
    Require(depth < 32, "Terrain chunk nesting exceeds limit");
    for (const auto& chunk : ReadChunks(bytes, begin, length)) {
        if (chunk.id >= kBranches && chunk.id <= kReferences) {
            const auto index = chunk.id - kBranches;
            Require(!present[index], "Duplicate topology chunk");
            found[index] = chunk;
            present[index] = true;
        } else if (chunk.IsContainer()) {
            FindTopology(bytes, chunk.payloadOffset, chunk.size, depth + 1, found, present);
        }
    }
}

std::size_t AlignedStart(const Chunk& chunk, std::size_t recordSize) {
    const auto begin = (chunk.payloadOffset + 15) & ~std::size_t(15);
    Require(begin <= chunk.endOffset && (chunk.endOffset - begin) % recordSize == 0,
            "Malformed aligned terrain records");
    return begin;
}
} // namespace

TerrainData::TerrainData(const std::vector<std::uint8_t>& bytes, std::size_t cacheCapacity,const NativeTrackWorldFrame& frame)
    : cache_(cacheCapacity) {
    Require(cacheCapacity > 0 && cacheCapacity <= 32767, "Terrain cache capacity invalid");
    std::array<Chunk, 4> chunks{};
    std::array<bool, 4> present{};
    FindTopology(bytes, 0, bytes.size(), 0, chunks, present);
    for (bool exists : present) Require(exists, "Track bundle is missing collision topology");
    for (auto cursor = AlignedStart(chunks[0], 8); cursor < chunks[0].endOffset; cursor += 8) {
        TerrainBranch branch{};
        for (unsigned i = 0; i < 4; ++i) branch.children[i] = ReadU16(bytes.data() + cursor + i * 2);
        branches_.push_back(branch);
    }
    for (auto cursor = AlignedStart(chunks[1], 12); cursor < chunks[1].endOffset; cursor += 12) {
        TerrainSquare square{};
        square.firstReference = ReadU16(bytes.data() + cursor + 8);
        square.referenceCount = static_cast<std::int16_t>(ReadU16(bytes.data() + cursor + 10));
        Require(square.referenceCount >= 0, "Negative terrain square reference count");
        squares_.push_back(square);
    }
    Require(chunks[2].size % 32 == 0, "Malformed encoded terrain polygon records");
    for (auto cursor = chunks[2].payloadOffset; cursor < chunks[2].endOffset; cursor += 32) {
        const auto* record = bytes.data() + cursor;
        TerrainEncodedPolygon polygon{};
        polygon.visited = record[0];
        polygon.extrema = record[1];
        polygon.materialIndex = static_cast<std::int8_t>(record[2]);
        polygon.flags = record[3];
        Require((polygon.flags & 10) != 10, "Terrain polygon combines barrier and overhead categories");
        polygon.elevationBand = static_cast<std::int16_t>(ReadU16(record + 4));
        polygon.cacheIndex = -1;
        for (unsigned i = 0; i < 4; ++i) {
            polygon.x[i] = static_cast<std::int16_t>(ReadU16(record + 8 + i * 2));
            polygon.y[i] = static_cast<std::int16_t>(ReadU16(record + 16 + i * 2));
            polygon.z[i] = static_cast<std::int16_t>(ReadU16(record + 24 + i * 2));
        }
        polygons_.push_back(polygon);
    }
    Require(chunks[3].size % 2 == 0, "Malformed terrain polygon index list");
    for (auto cursor = chunks[3].payloadOffset; cursor < chunks[3].endOffset; cursor += 2) {
        const auto index = ReadU16(bytes.data() + cursor);
        Require(index < polygons_.size(), "Terrain polygon reference outside table");
        references_.push_back(index);
    }
    Require(!branches_.empty() && !squares_.empty() && !polygons_.empty(), "Empty collision topology");
    for (const auto& branch : branches_) {
        for (auto index : branch.children)
            Require(index < branches_.size() || index < squares_.size(), "Terrain node index outside tables");
    }
    for (const auto& square : squares_)
        Require(static_cast<std::size_t>(square.firstReference) + square.referenceCount <= references_.size(),
                "Terrain square index range outside table");
    terrainTopologyInitialize(&topology_);
    topology_.nativeReflectLegacyY=frame.reflectLegacyY?1:0;
    topology_.nativePreparedInputVersion=frame.nativePreparedInputVersion;
    terrainTopologyInitializeCache(&topology_, cache_.data(), cache_.size());
    const TerrainTopologyChunk views[] = {
        {TERRAIN_CHUNK_BRANCHES, branches_.data(), branches_.size()},
        {TERRAIN_CHUNK_SQUARES, squares_.data(), squares_.size()},
        {TERRAIN_CHUNK_POLYGONS, polygons_.data(), polygons_.size()},
        {TERRAIN_CHUNK_REFERENCES, references_.data(), references_.size()}
    };
    for (const auto& view : views) terrainTopologyLoadChunk(&topology_, &view);
    // Versioned PC-track source descriptors are additional owned data; the
    // original four terrain arrays and every stock track remain unchanged.
    bool imported=false;
    for(const auto& chunk:ReadChunks(bytes))if(chunk.id==0x34134u) {
        Require(!imported && chunk.size>=32,"Imported terrain repeats/truncates its descriptor");imported=true;
        const auto* p=bytes.data()+chunk.payloadOffset;
        const auto version=ReadU32(p),count=ReadU32(p+8),groundStride=ReadU32(p+12),grounds=ReadU32(p+16);
        Require(((version==1 && groundStride==80) || (version==2 && groundStride==84)) && ReadU32(p+4)==80 &&
            coordinate(p+20)==0.10000000149011612f && coordinate(p+24)==32.0f && coordinate(p+28)==10000.0f &&
            grounds==polygons_.size() && count<65536u &&
            std::uint64_t(32)+std::uint64_t(count)*80+std::uint64_t(grounds)*groundStride==chunk.size,
            "Imported terrain descriptor version/count/extent invalid");
        importedEdges_.resize(count);importedGround_.resize(grounds);
        for(std::size_t i=0;i<count;++i) {
            const auto* r=p+32+i*80;auto& e=importedEdges_[i];
            e.sourceCompartment=ReadU32(r);e.sourcePolygon=ReadU32(r+4);e.sourceEdge=ReadU32(r+8);
            const auto code=ReadU32(r+12);std::memcpy(&e.sourceCode,&code,4);
            e.groundIndex=ReadU32(r+16);e.sourceFlags=ReadU32(r+20);e.sourceSurface=ReadU32(r+24);e.materialIndex=ReadU32(r+28);
            for(int a=0;a<3;++a){e.first[a]=coordinate(r+32+a*4);e.second[a]=coordinate(r+44+a*4);e.inward[a]=coordinate(r+56+a*4);}
            e.ceiling=coordinate(r+68);e.outsideProbe[0]=coordinate(r+72);e.outsideProbe[1]=coordinate(r+76);
            frame.Point(e.first);frame.Point(e.second);frame.Vector(e.inward);frame.Point(e.outsideProbe);
            if(frame.reflectLegacyY)for(int a=0;a<3;++a)std::swap(e.first[a],e.second[a]);
            const double dx=double(e.second[0])-e.first[0],dy=double(e.second[1])-e.first[1];
            Require(e.sourceEdge<4 && (e.sourceCode==1 || e.sourceCode==-1) && e.groundIndex<grounds &&
                e.sourceFlags<256 && e.sourceSurface<23 && e.materialIndex==17 && e.ceiling==10000.0f &&
                dx*dx+dy*dy>0 && e.inward[2]==0.0f &&
                std::abs(double(e.inward[0])*e.inward[0]+double(e.inward[1])*e.inward[1]-1.0)<0.00001 &&
                std::abs(dx*e.inward[0]+dy*e.inward[1])<0.0001,
                "Imported terrain edge has invalid source geometry/material");
        }
        for(std::size_t i=0;i<grounds;++i) {
            const auto* r=p+32+std::size_t(count)*80+i*groundStride;auto& g=importedGround_[i];
            Require(ReadU32(r)==i,"Imported terrain ground metadata is not canonical order");
            g.compartment=ReadU32(r+4);g.polygon=ReadU32(r+8);g.flags=ReadU32(r+12);g.surface=ReadU32(r+16);
            Require(g.flags<256 && g.surface<23,"Imported terrain ground metadata invalid");
            for(int v=0;v<4;++v)for(int a=0;a<3;++a)g.corners[v][a]=coordinate(r+20+v*12+a*4);
            for(int a=0;a<3;++a)g.normal[a]=coordinate(r+68+a*4);
            g.hasBrightness=version==2;g.brightness=g.hasBrightness?ReadU32(r+80):0;
            if(frame.reflectLegacyY) {
                for(auto& corner:g.corners)frame.Point(corner);
                const unsigned last=(polygons_[i].flags&16u)?3u:2u;
                for(unsigned a=0;a<3;++a)std::swap(g.corners[1][a],g.corners[last][a]);
                if(last==2u)std::copy_n(g.corners[2],3,g.corners[3]);
                frame.Vector(g.normal);
            }
            const double length=double(g.normal[0])*g.normal[0]+double(g.normal[1])*g.normal[1]+double(g.normal[2])*g.normal[2];
            Require(length>0.99 && length<1.01 && g.normal[2]>0,"Imported source ground normal invalid");
        }
        bool hasStatic=false;
        for(const auto& extra:ReadChunks(bytes))if(extra.id==0x34135u) {
            Require(!hasStatic && extra.size>=24,"Imported static footprints repeat or truncate their descriptor");
            hasStatic=true;const auto* wire=bytes.data()+extra.payloadOffset;
            const auto staticCount=ReadU32(wire+8);
            Require(ReadU32(wire)==0x31435350u && ReadU32(wire+4)==1 && ReadU32(wire+12)==48 &&
                coordinate(wire+16)==10000.0f && ReadU32(wire+20)==0 &&
                std::uint64_t(24)+std::uint64_t(staticCount)*48==extra.size,
                "Imported static footprint version/count/reference invalid");
            importedStatics_.resize(staticCount);
            for(std::size_t i=0;i<staticCount;++i) {
                const auto* row=wire+24+i*48;auto& source=importedStatics_[i];
                source.sourceIndex=ReadU32(row);Require(source.sourceIndex==i,"Imported static footprints are not in source order");
                for(int v=0;v<4;++v)for(int a=0;a<2;++a)source.corners[v][a]=coordinate(row+4+v*8+a*4);
                for(int a=0;a<3;++a)source.sourceTail[a]=ReadU32(row+36+a*4);
                for(int v=0;v<4;++v) {
                    const auto* first=source.corners[v];const auto* second=source.corners[(v+1)%4];
                    const double dx=double(second[0])-first[0],dy=double(second[1])-first[1];
                    const double length=std::hypot(dx,dy);
                    // The source static-shape consumer rejects a zero-length
                    // edge after normalization. Keep that same empty edge.
                    if(length==0)continue;
                    TerrainImportedEdge edge{};edge.sourceCompartment=std::numeric_limits<std::uint32_t>::max();
                    edge.sourcePolygon=source.sourceIndex;edge.sourceEdge=static_cast<std::uint32_t>(v);
                    edge.sourceCode=1;edge.groundIndex=std::numeric_limits<std::uint32_t>::max();
                    edge.materialIndex=17;edge.ceiling=10000.0f;
                    for(int a=0;a<2;++a){edge.first[a]=first[a];edge.second[a]=second[a];}
                    edge.inward[0]=static_cast<float>(dy/length);edge.inward[1]=static_cast<float>(-dx/length);
                    if(frame.reflectLegacyY) {
                        frame.Point(edge.first);frame.Point(edge.second);frame.Vector(edge.inward);
                        for(unsigned a=0;a<3;++a)std::swap(edge.first[a],edge.second[a]);
                    }
                    importedEdges_.push_back(edge);
                }
                for(auto& corner:source.corners)frame.Point(corner);
            }
        }
        std::map<std::pair<int,int>,std::vector<std::uint32_t>> cells;
        for(std::uint32_t i=0;i<importedEdges_.size();++i) {
            const auto& e=importedEdges_[i];
            const int x0=int(std::floor(std::min(e.first[0],e.second[0])/32.0f)),x1=int(std::floor(std::max(e.first[0],e.second[0])/32.0f));
            const int y0=int(std::floor(std::min(e.first[1],e.second[1])/32.0f)),y1=int(std::floor(std::max(e.first[1],e.second[1])/32.0f));
            Require(x0>=-512 && x1<512 && y0>=-512 && y1<512,"Imported edge exceeds native topology bounds");
            for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x)cells[{x,y}].push_back(i);
        }
        for(const auto& [key,refs]:cells) {
            Require(importedReferences_.size()+refs.size()<=std::numeric_limits<std::uint32_t>::max(),"Imported edge grid overflow");
            importedCells_.push_back({key.first,key.second,static_cast<std::uint32_t>(importedReferences_.size()),static_cast<std::uint32_t>(refs.size())});
            importedReferences_.insert(importedReferences_.end(),refs.begin(),refs.end());
        }
        bool hasWindow=false,hasSourceGrids=false;
        for(const auto& extra:ReadChunks(bytes))if(extra.id==0x34136u) {
            Require(!hasWindow && extra.size>=32,"Imported boundary window repeats or truncates its owner");hasWindow=true;
            const auto* wire=bytes.data()+extra.payloadOffset;const auto orderCount=ReadU32(wire+8),seedCount=ReadU32(wire+16);
            Require(ReadU32(wire)==0x31574350u && ReadU32(wire+4)==1 && orderCount>0 && orderCount<=255 &&
                ReadU32(wire+12)==4 && seedCount>0 && seedCount<=65536 && ReadU32(wire+20)==20 &&
                ReadU32(wire+24)<=1 && !ReadU32(wire+28) &&
                std::uint64_t(32)+std::uint64_t(orderCount)*4+std::uint64_t(seedCount)*20==extra.size,
                "Imported boundary window schema/count/extent invalid");
            importedBoundaryOrder_.resize(orderCount);importedBoundarySeeds_.resize(seedCount);
            for(size_t i=0;i<orderCount;++i) {
                const auto compartment=ReadU32(wire+32+i*4);importedBoundaryOrder_[i]=compartment;
                Require(std::any_of(importedGround_.begin(),importedGround_.end(),[&](const auto& ground){return ground.compartment==compartment;}),
                    "Imported boundary ordinal has no owned source ground compartment");
            }
            for(size_t i=0;i<seedCount;++i) {
                const auto* row=wire+32+static_cast<size_t>(orderCount)*4+i*20;auto& seed=importedBoundarySeeds_[i];
                for(unsigned a=0;a<3;++a)seed.position[a]=coordinate(row+a*4);
                frame.Point(seed.position);
                seed.ordinal=ReadU32(row+12);seed.sourcePoint=ReadU32(row+16);
                Require(seed.ordinal<orderCount && seed.sourcePoint==i,"Imported boundary seed lost its original point/ordinal identity");
            }
        }
        for(const auto& extra:ReadChunks(bytes))if(extra.id==0x34137u) {
            Require(!hasSourceGrids && extra.size>=24,"Imported source grids repeat or truncate their owner");hasSourceGrids=true;
            const auto* wire=bytes.data()+extra.payloadOffset;const auto gridCount=ReadU32(wire+8);
            Require(ReadU32(wire)==0x31474350u && ReadU32(wire+4)==1 && gridCount>0 && gridCount<=255 &&
                ReadU32(wire+12)==40 && ReadU32(wire+16)==8 && ReadU32(wire+20)==4,
                "Imported source grid schema/count invalid");
            size_t cursor=24;importedBoundaryGrids_.reserve(gridCount);
            for(size_t i=0;i<gridCount;++i) {
                Require(cursor<=extra.size && extra.size-cursor>=40,"Imported source grid descriptor truncated");
                const auto* row=wire+cursor;TerrainImportedBoundaryGrid grid{};
                grid.compartment=ReadU32(row);grid.columns=ReadU32(row+4);grid.rows=ReadU32(row+8);
                grid.cellCount=ReadU32(row+12);grid.referenceCount=ReadU32(row+16);
                for(unsigned a=0;a<2;++a){grid.origin[a]=coordinate(row+20+a*4);grid.scale[a]=coordinate(row+28+a*4);}
                Require(!ReadU32(row+36) && grid.columns>0 && grid.rows>0 &&
                    std::uint64_t(grid.columns)*grid.rows==grid.cellCount && grid.cellCount<=1048576 && grid.referenceCount<=1048576 &&
                    grid.scale[0]>0 && grid.scale[1]>0 &&
                    std::find(importedBoundaryOrder_.begin(),importedBoundaryOrder_.end(),grid.compartment)!=importedBoundaryOrder_.end() &&
                    std::none_of(importedBoundaryGrids_.begin(),importedBoundaryGrids_.end(),[&](const auto& other){return other.compartment==grid.compartment;}),
                    "Imported source grid has invalid geometry or repeats a compartment");
                cursor+=40;
                Require(std::uint64_t(cursor)+std::uint64_t(grid.cellCount)*8+std::uint64_t(grid.referenceCount)*4<=extra.size,
                    "Imported source grid cell/reference extent invalid");
                grid.firstCell=static_cast<uint32_t>(importedBoundaryCells_.size());
                grid.firstReference=static_cast<uint32_t>(importedBoundaryReferences_.size());
                for(size_t cell=0;cell<grid.cellCount;++cell) {
                    const auto* input=wire+cursor+cell*8;
                    TerrainImportedBoundaryCell value{ReadU16(input),ReadU16(input+2),ReadU32(input+4)};
                    Require(value.boundaryCount<=value.groundCount &&
                        std::uint64_t(value.firstReference)+value.groundCount<=grid.referenceCount,
                        "Imported source cell references outside its exact original grid");
                    importedBoundaryCells_.push_back(value);
                }
                cursor+=static_cast<size_t>(grid.cellCount)*8;
                for(size_t reference=0;reference<grid.referenceCount;++reference) {
                    const auto index=ReadU32(wire+cursor+reference*4);
                    Require(index<importedGround_.size() && importedGround_[index].compartment==grid.compartment,
                        "Imported source cell reference has a foreign ground owner");
                    importedBoundaryReferences_.push_back(index);
                }
                cursor+=static_cast<size_t>(grid.referenceCount)*4;importedBoundaryGrids_.push_back(grid);
            }
            Require(cursor==extra.size,"Imported source grids contain trailing bytes");
        }
        Require(hasWindow==hasSourceGrids,"Imported boundary order and exact source grids have different owners");
        if(hasWindow)for(const auto compartment:importedBoundaryOrder_)
            Require(std::any_of(importedBoundaryGrids_.begin(),importedBoundaryGrids_.end(),[&](const auto& grid){return grid.compartment==compartment;}),
                "Imported boundary window omits an authored compartment grid");
        bool hasFiniteFaces=false;
        for(const auto& extra:ReadChunks(bytes))if(extra.id==0x34138u) {
            Require(!hasFiniteFaces && extra.size>=32,"Imported finite faces repeat/truncate their owner");hasFiniteFaces=true;
            const auto* wire=bytes.data()+extra.payloadOffset;const auto faceCount=ReadU32(wire+8);
            Require(ReadU32(wire)==0x31465750u && ReadU32(wire+4)==1 && ReadU32(wire+12)==80 &&
                !ReadU32(wire+16) && !ReadU32(wire+20) && !ReadU32(wire+24) && !ReadU32(wire+28) &&
                faceCount<65536u && uint64_t(32)+uint64_t(faceCount)*80==extra.size,
                "Imported finite-face schema/count is invalid");
            importedFiniteFaces_.resize(faceCount);
            std::map<std::pair<int32_t,int32_t>,std::vector<uint32_t>> finiteCells;
            for(size_t i=0;i<faceCount;++i) {
                const auto* row=wire+32+i*80;auto& face=importedFiniteFaces_[i];
                face.sourceCompartment=ReadU32(row);face.sourceModelKey=ReadU32(row+4);
                face.sourceMethodAddress=ReadU32(row+8);face.sourceTriangleIndex=ReadU32(row+12);
                face.parentEdgeIndex=ReadU32(row+16);face.groundIndex=ReadU32(row+20);face.sourceLayerSlot=ReadU32(row+68);
                Require(face.parentEdgeIndex<importedEdges_.size() && face.groundIndex<importedGround_.size() &&
                    importedEdges_[face.parentEdgeIndex].sourceCompartment==face.sourceCompartment &&
                    importedEdges_[face.parentEdgeIndex].groundIndex==face.groundIndex && face.sourceLayerSlot<12 && ReadU32(row+24)==17 &&
                    !ReadU32(row+28) && !ReadU32(row+72) && !ReadU32(row+76),
                    "Imported finite face lost its explicit source edge/ground/material owner");
                auto& polygon=face.polygon;polygon.vertexCount=3;polygon.materialIndex=17;polygon.flags=2;polygon.occupied=true;
                for(int v=0;v<3;++v)for(int a=0;a<3;++a)polygon.vertices[v][a]=coordinate(row+32+v*12+a*4);
                if(frame.reflectLegacyY) {
                    for(unsigned v=0;v<3;++v)frame.Point(polygon.vertices[v]);
                    for(unsigned a=0;a<3;++a)std::swap(polygon.vertices[1][a],polygon.vertices[2][a]);
                }
                std::copy_n(polygon.vertices[2],4,polygon.vertices[3]);
                float first[4]{},second[4]{},normal[4]{};
                for(int a=0;a<3;++a){first[a]=polygon.vertices[1][a]-polygon.vertices[0][a];second[a]=polygon.vertices[2][a]-polygon.vertices[0][a];}
                terrainSurfaceCross3(normal,first,second);const float length=std::sqrt(terrainSurfaceDot3(normal,normal));
                Require(std::isfinite(length) && length>0,"Imported finite face is degenerate");
                for(int a=0;a<3;++a)polygon.plane[a]=normal[a]/length;
                polygon.plane[3]=terrainSurfaceDot3(polygon.vertices[0],polygon.plane);
                face.minimumZ=face.maximumZ=polygon.vertices[0][2];
                for(int a=0;a<2;++a) {
                    polygon.minimum[a]=polygon.maximum[a]=polygon.vertices[0][a];
                    for(int v=1;v<3;++v){polygon.minimum[a]=std::min(polygon.minimum[a],polygon.vertices[v][a]);polygon.maximum[a]=std::max(polygon.maximum[a],polygon.vertices[v][a]);}
                    Require(polygon.minimum[a]>=-16384 && polygon.maximum[a]<16384,"Imported finite face exceeds its explicit spatial domain");
                }
                for(int v=1;v<3;++v){face.minimumZ=std::min(face.minimumZ,polygon.vertices[v][2]);face.maximumZ=std::max(face.maximumZ,polygon.vertices[v][2]);}
                for(int32_t x=int32_t(std::floor(polygon.minimum[0]/32));x<=int32_t(std::floor(polygon.maximum[0]/32));++x)
                    for(int32_t y=int32_t(std::floor(polygon.minimum[1]/32));y<=int32_t(std::floor(polygon.maximum[1]/32));++y)
                        finiteCells[{x,y}].push_back(static_cast<uint32_t>(i));
            }
            for(const auto& [key,refs]:finiteCells) {
                Require(importedFiniteReferences_.size()+refs.size()<=UINT32_MAX,"Imported finite-face spatial references overflow");
                importedFiniteCells_.push_back({key.first,key.second,static_cast<uint32_t>(importedFiniteReferences_.size()),static_cast<uint32_t>(refs.size())});
                importedFiniteReferences_.insert(importedFiniteReferences_.end(),refs.begin(),refs.end());
            }
        }
        // No borrower exists during resource construction. Size the decoded
        // pool once for all authored imported ground, so simultaneous dense
        // surfaces cannot exhaust a1024-slot retail cache or invalidate live
        // polygon addresses by growing it later. Native cache indices remain
        // signed16-bit and stock topology keeps its requested capacity.
        Require(importedGround_.size()<=32767,"Imported terrain exceeds native decoded polygon index range");
        if(cache_.size()<importedGround_.size()) {
            cache_.resize(importedGround_.size());
            terrainTopologyInitializeCache(&topology_,cache_.data(),cache_.size());
        }
        topology_.importedEdges=importedEdges_.data();topology_.importedEdgeCount=importedEdges_.size();
        topology_.importedFiniteFaces=importedFiniteFaces_.data();topology_.importedFiniteFaceCount=importedFiniteFaces_.size();
        topology_.importedFiniteCells=importedFiniteCells_.data();topology_.importedFiniteCellCount=importedFiniteCells_.size();
        topology_.importedFiniteReferences=importedFiniteReferences_.data();
        topology_.importedGround=importedGround_.data();topology_.importedGroundCount=importedGround_.size();
        topology_.importedStatics=importedStatics_.data();topology_.importedStaticCount=importedStatics_.size();
        if(!importedStatics_.empty()) {
            // Original track_collision_grid.cpp builds cells from the four
            // source footprint corners. Keep its 50m quantization, clamp,
            // cell traversal and shape-index order; do not use the separate
            // native32m terrain-edge grid as an AI substitute.
            const auto cell=[](float value) {
                const float stored=static_cast<float>(double(value)*double(0.02f)+32.0);
                return std::clamp(static_cast<int>(std::nearbyint(double(stored))),0,63);
            };
            std::vector<std::array<int,4>> bounds;bounds.reserve(importedStatics_.size());
            sourceStaticCells_.resize(64*64);
            for(const auto& shape:importedStatics_) {
                std::array<int,4> range{63,63,0,0};
                for(const auto& point:shape.corners) {
                    const float pcX=frame.reflectLegacyY?point[1]:-point[1],pcZ=-point[0];
                    const int x=cell(pcX),z=cell(pcZ);
                    range[0]=std::min(range[0],x);range[1]=std::min(range[1],z);
                    range[2]=std::max(range[2],x);range[3]=std::max(range[3],z);
                }
                bounds.push_back(range);
                for(int x=range[0];x<=range[2];++x)for(int z=range[1];z<=range[3];++z)
                    ++sourceStaticCells_[x*64+z].count;
            }
            size_t references=0;
            for(int z=0;z<64;++z)for(int x=0;x<64;++x) {
                auto& entry=sourceStaticCells_[x*64+z];entry.x=x;entry.y=z;
                Require(references<=UINT32_MAX,"Source static AI cell references exceed their native index range");
                entry.first=static_cast<uint32_t>(references);references+=entry.count;entry.count=0;
            }
            Require(references<=UINT32_MAX,"Source static AI grid exceeds its native index range");
            sourceStaticReferences_.resize(references);
            for(size_t index=0;index<bounds.size();++index) {
                const auto& range=bounds[index];
                for(int x=range[0];x<=range[2];++x)for(int z=range[1];z<=range[3];++z) {
                    auto& entry=sourceStaticCells_[x*64+z];
                    sourceStaticReferences_[entry.first+entry.count++]=static_cast<uint32_t>(index);
                }
            }
            topology_.sourceStaticCells=sourceStaticCells_.data();
            topology_.sourceStaticReferences=sourceStaticReferences_.data();
        }
        topology_.importedCells=importedCells_.data();topology_.importedCellCount=importedCells_.size();
        topology_.importedReferences=importedReferences_.data();topology_.importedReferenceCount=importedReferences_.size();
        topology_.importedBoundaryOrder=importedBoundaryOrder_.data();topology_.importedBoundaryOrderCount=importedBoundaryOrder_.size();
        topology_.importedBoundarySeeds=importedBoundarySeeds_.data();topology_.importedBoundarySeedCount=importedBoundarySeeds_.size();
        topology_.importedBoundaryGrids=importedBoundaryGrids_.data();topology_.importedBoundaryGridCount=importedBoundaryGrids_.size();
        topology_.importedBoundaryCells=importedBoundaryCells_.data();topology_.importedBoundaryReferences=importedBoundaryReferences_.data();
    }
    for(const auto& chunk:ReadChunks(bytes))if(chunk.id==0x34135u)
        Require(imported,"Imported static footprints have no native ground/collision owner");
    for(const auto& chunk:ReadChunks(bytes))if(chunk.id==0x34136u || chunk.id==0x34137u || chunk.id==0x34138u)
        Require(imported,"Imported source boundary window has no native ground owner");
}

TerrainData::~TerrainData() { terrainTopologyDispose(&topology_); }
} // namespace hp2

size_t terrainImportedEdgesCollect(const TerrainTopology* topology,const float minimum[2],
                                   const float maximum[2],uint32_t* output,size_t capacity)
{
    if(!topology || !topology->importedEdgeCount)return 0;
    hp2::Require(std::isfinite(minimum[0]) && std::isfinite(minimum[1]) &&
        std::isfinite(maximum[0]) && std::isfinite(maximum[1]) &&
        minimum[0]<=maximum[0] && minimum[1]<=maximum[1],"Imported edge query bounds invalid");
    const int x0=std::max(-512,int(std::floor(std::max(-16384.0f,minimum[0])/32.0f)));
    const int y0=std::max(-512,int(std::floor(std::max(-16384.0f,minimum[1])/32.0f)));
    const int x1=std::min(511,int(std::floor(std::min(16383.0f,maximum[0])/32.0f)));
    const int y1=std::min(511,int(std::floor(std::min(16383.0f,maximum[1])/32.0f)));
    std::vector<uint32_t> found;
    for(int x=x0;x<=x1;++x)for(int y=y0;y<=y1;++y) {
        const auto key=std::pair{x,y};
        const auto* end=topology->importedCells+topology->importedCellCount;
        const auto* cell=std::lower_bound(topology->importedCells,end,key,[](const TerrainImportedCell& c,const auto& k){return std::pair{c.x,c.y}<k;});
        if(cell==end || cell->x!=x || cell->y!=y)continue;
        for(uint32_t i=0;i<cell->count;++i) {
            const auto index=topology->importedReferences[cell->first+i];
            const auto& edge=topology->importedEdges[index];
            if(std::min(edge.first[0],edge.second[0])>maximum[0] ||
               std::max(edge.first[0],edge.second[0])<minimum[0] ||
               std::min(edge.first[1],edge.second[1])>maximum[1] ||
               std::max(edge.first[1],edge.second[1])<minimum[1])continue;
            found.push_back(index);
        }
    }
    std::sort(found.begin(),found.end());found.erase(std::unique(found.begin(),found.end()),found.end());
    if(output)std::copy_n(found.begin(),std::min(capacity,found.size()),output);
    return found.size();
}

size_t terrainImportedFiniteFacesCollect(const TerrainTopology* topology,const float minimum[3],
    const float maximum[3],uint32_t* output,size_t capacity)
{
    if(!topology || !topology->importedFiniteFaceCount)return 0;
    hp2::Require(std::isfinite(minimum[0]) && std::isfinite(minimum[1]) && std::isfinite(minimum[2]) &&
        std::isfinite(maximum[0]) && std::isfinite(maximum[1]) && std::isfinite(maximum[2]) &&
        minimum[0]<=maximum[0] && minimum[1]<=maximum[1] && minimum[2]<=maximum[2],"Imported finite-face query bounds invalid");
    const int x0=std::max(-512,int(std::floor(std::max(-16384.0f,minimum[0])/32.0f)));
    const int y0=std::max(-512,int(std::floor(std::max(-16384.0f,minimum[1])/32.0f)));
    const int x1=std::min(511,int(std::floor(std::min(16383.0f,maximum[0])/32.0f)));
    const int y1=std::min(511,int(std::floor(std::min(16383.0f,maximum[1])/32.0f)));
    std::vector<uint32_t> found;
    for(int x=x0;x<=x1;++x)for(int y=y0;y<=y1;++y) {
        const auto key=std::pair{x,y};const auto* end=topology->importedFiniteCells+topology->importedFiniteCellCount;
        const auto* cell=std::lower_bound(topology->importedFiniteCells,end,key,[](const TerrainImportedCell& c,const auto& k){return std::pair{c.x,c.y}<k;});
        if(cell==end || cell->x!=x || cell->y!=y)continue;
        for(uint32_t r=0;r<cell->count;++r) {
            const auto index=topology->importedFiniteReferences[cell->first+r];const auto& face=topology->importedFiniteFaces[index];
            if(face.polygon.minimum[0]>maximum[0] || face.polygon.maximum[0]<minimum[0] ||
                face.polygon.minimum[1]>maximum[1] || face.polygon.maximum[1]<minimum[1] || face.minimumZ>maximum[2] || face.maximumZ<minimum[2])continue;
            found.push_back(index);
        }
    }
    std::sort(found.begin(),found.end());found.erase(std::unique(found.begin(),found.end()),found.end());
    if(output)std::copy_n(found.begin(),std::min(capacity,found.size()),output);return found.size();
}

bool terrainImportedFiniteFaceAllows(const TerrainSurface* surface,const TerrainImportedFiniteFace* face,
    const float minimum[3],const float maximum[3])
{
    if(!surface || !surface->topology || !face || face->parentEdgeIndex>=surface->topology->importedEdgeCount)return false;
    const auto& parent=surface->topology->importedEdges[face->parentEdgeIndex];
    if(surface->importedGroundLayer && (parent.sourceFlags&15u) && surface->importedGroundLayer!=(parent.sourceFlags&15u))return false;
    return face->minimumZ<=maximum[2] && minimum[2]<=face->maximumZ &&
        face->polygon.minimum[0]<=maximum[0] && minimum[0]<=face->polygon.maximum[0] &&
        face->polygon.minimum[1]<=maximum[1] && minimum[1]<=face->polygon.maximum[1] &&
        terrainImportedBoundaryEdgeAllows(surface,&parent,minimum,maximum);
}

bool terrainImportedEdgeClip(const TerrainImportedEdge* edge,float minimumZ,float maximumZ,TerrainPolygon* output)
{
    if(!edge || !output || !std::isfinite(minimumZ) || !std::isfinite(maximumZ))return false;
    maximumZ=std::min(maximumZ,edge->ceiling);
    if(!(minimumZ<maximumZ))return false;
    *output={};output->materialIndex=static_cast<int8_t>(edge->materialIndex);
    output->flags=18;output->vertexCount=4;output->occupied=true;
    for(int a=0;a<2;++a) {
        output->minimum[a]=std::min(edge->first[a],edge->second[a]);
        output->maximum[a]=std::max(edge->first[a],edge->second[a]);
        output->vertices[0][a]=output->vertices[3][a]=edge->first[a];
        output->vertices[1][a]=output->vertices[2][a]=edge->second[a];
    }
    output->vertices[0][2]=output->vertices[1][2]=minimumZ;
    output->vertices[2][2]=output->vertices[3][2]=maximumZ;
    for(int a=0;a<3;++a)output->plane[a]=edge->inward[a];
    output->plane[3]=edge->inward[0]*edge->first[0]+edge->inward[1]*edge->first[1];
    return true;
}

namespace hp2 {
ScopedTerrainSurface::ScopedTerrainSurface(const TerrainSurface* source) noexcept : source_(source) {}
ScopedTerrainSurface::~ScopedTerrainSurface()
{
    if(surface_.topology)terrainSurfaceDispose(&surface_);
}
TerrainSurface* ScopedTerrainSurface::Get()
{
    if(!source_)return nullptr;
    if(!surface_.topology) {
        Require(source_->topology && source_->polygons && source_->polygonCount<=source_->polygonCapacity,
            "Render terrain has no valid source cache");
        terrainSurfaceInitialize(&surface_,source_->topology);
        Require(source_->polygonCount<=surface_.polygonCapacity,"Render terrain storage does not cover its source");
        std::copy_n(source_->queryMinimum,2,surface_.queryMinimum);
        std::copy_n(source_->queryMaximum,2,surface_.queryMaximum);
        std::copy_n(source_->cacheMinimum,2,surface_.cacheMinimum);
        std::copy_n(source_->cacheMaximum,2,surface_.cacheMaximum);
        surface_.groundCount=source_->groundCount;surface_.barrierCount=source_->barrierCount;
        surface_.overheadCount=source_->overheadCount;surface_.lastGround=source_->lastGround;
        surface_.importedGroundLayer=source_->importedGroundLayer;
        surface_.importedBoundaryOrdinal=source_->importedBoundaryOrdinal;
        surface_.importedBoundaryForward=source_->importedBoundaryForward;
        for(std::size_t i=0;i<source_->polygonCount;++i) {
            const auto* polygon=source_->polygons[i];
            Require(polygon && polygon->encoded && polygon->references &&
                polygon->references<(std::numeric_limits<std::uint8_t>::max)(),
                "Render terrain cannot retain its source polygon");
            auto* retained=terrainTopologyAcquire(surface_.topology,polygon->encoded);
            Require(retained,"Render terrain could not retain its source polygon");
            surface_.polygons[surface_.polygonCount++]=retained;
            Require(retained==polygon,"Render terrain source polygon changed during capture");
        }
    }
    return &surface_;
}
}
