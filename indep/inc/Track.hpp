#ifndef NFSHP2_TRACK_HPP
#define NFSHP2_TRACK_HPP

/* Native topology/cache declarations for the individually identified
 * TrackPolygon, TopologyCoordinate and TopologyTree consumers. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "indep/inc/TerrainType.hpp"

#ifdef __cplusplus
extern "C" {
#endif

/* Topology tables and cache storage are borrowed and must outlive their users.
 * Cache capacity is between one and 32767 slots. Release surface references
 * before unloading topology views. Coordinates must
 * be finite and fit source 16.16 conversion range. Polygons are nondegenerate;
 * barrier and overhead flags are mutually exclusive. W is a storage lane for
 * vertices and a plane distance for normals returned by elevation queries. */

#define TERRAIN_SURFACE_POLYGON_LIMIT 160

typedef struct TerrainEncodedPolygon {
    uint8_t visited;
    uint8_t extrema;
    int8_t materialIndex;
    uint8_t flags;
    int16_t elevationBand;
    int16_t cacheIndex;
    int16_t x[4];
    int16_t y[4];
    int16_t z[4];
} TerrainEncodedPolygon;

typedef struct TerrainPolygon {
    struct TerrainPolygon *previous;
    struct TerrainPolygon *next;
    TerrainEncodedPolygon *encoded;
    uint8_t references;
    int8_t vertexCount;
    int8_t materialIndex;
    uint8_t flags;
    bool occupied;
    float minimum[2];
    float maximum[2];
    float vertices[4][4];
    float plane[4];
} TerrainPolygon;

typedef struct TerrainBranch { uint16_t children[4]; } TerrainBranch;
typedef struct TerrainSquare {
    uint16_t firstReference;
    int16_t referenceCount;
} TerrainSquare;

/* Explicit PC-track import v1 data, never interpreted as PAL spare fields.
 * Edges are immutable and have no lower vertical bound. Contact generation
 * clips their extrusion to the actual querying body's swept bounds. */
typedef struct TerrainImportedEdge {
    uint32_t sourceCompartment, sourcePolygon, sourceEdge;
    int32_t sourceCode;
    uint32_t groundIndex, sourceFlags, sourceSurface, materialIndex;
    float first[3], second[3], inward[3], ceiling;
    float outsideProbe[2];
} TerrainImportedEdge;
/* PWF1 stores exact finite source wood faces, with an explicit existing
 * directed-boundary owner. It does not modify the authored ground/edge tables. */
typedef struct TerrainImportedFiniteFace {
    uint32_t sourceCompartment,sourceModelKey,sourceMethodAddress,sourceTriangleIndex;
    uint32_t parentEdgeIndex,groundIndex,sourceLayerSlot;
    TerrainPolygon polygon;
    float minimumZ,maximumZ;
} TerrainImportedFiniteFace;

typedef struct TerrainImportedGround {
    uint32_t compartment, polygon, flags, surface;
    float corners[4][3], normal[3];
    /* Original mesh.sim+48 four vertex-brightness bytes. Version1 has no
     * such field; never infer it from material, layer or a PS2 light alpha. */
    uint32_t brightness;
    bool hasBrightness;
} TerrainImportedGround;

/* PC level.dat static collision footprints are a separate authored resource,
 * not mesh.sim ground or guessed model bounds. Preserve their unused tail. */
typedef struct TerrainImportedStatic {
    uint32_t sourceIndex;
    float corners[4][2];
    uint32_t sourceTail[3];
} TerrainImportedStatic;
typedef struct TerrainImportedCell { int32_t x, y; uint32_t first, count; } TerrainImportedCell;
/* Exact ordered drvpath.ini compartments and source Drive Path seed points.
 * Repeated compartment IDs remain distinct ordinal positions in this owner. */
typedef struct TerrainImportedBoundarySeed {
    float position[3];
    uint32_t ordinal, sourcePoint;
} TerrainImportedBoundarySeed;
typedef struct TerrainImportedBoundaryCell {
    uint16_t groundCount,boundaryCount;
    uint32_t firstReference;
} TerrainImportedBoundaryCell;
typedef struct TerrainImportedBoundaryGrid {
    uint32_t compartment,columns,rows;
    float origin[2],scale[2]; /* original PC world X/Z cell coordinates */
    uint32_t firstCell,cellCount,firstReference,referenceCount;
} TerrainImportedBoundaryGrid;

typedef struct TerrainTopology {
    const TerrainBranch *branches;
    size_t branchCount;
    const TerrainSquare *squares;
    size_t squareCount;
    TerrainEncodedPolygon *polygons;
    size_t polygonCount;
    const uint16_t *references;
    size_t referenceCount;
    TerrainPolygon *cache;
    size_t cacheCapacity;
    /* Native imported-cache search cursor, never serialized. It retains the
     * exact lowest-free-slot allocation order without rescanning the already
     * occupied prefix of a full-track decoded cache on every allocation. */
    size_t importedFirstFreeCache;
    TerrainPolygon *oldest;
    TerrainPolygon *newest;
    const TerrainImportedEdge* importedEdges;
    size_t importedEdgeCount;
    const TerrainImportedFiniteFace* importedFiniteFaces;
    size_t importedFiniteFaceCount;
    const TerrainImportedCell* importedFiniteCells;
    size_t importedFiniteCellCount;
    const uint32_t* importedFiniteReferences;
    const TerrainImportedGround* importedGround;
    size_t importedGroundCount;
    const TerrainImportedStatic* importedStatics;
    size_t importedStaticCount;
    /* PC source collision_grid: immutable 64x64 static-shape cells, with
     * source index order retained. Derived from the existing footprints. */
    const TerrainImportedCell* sourceStaticCells;
    const uint32_t* sourceStaticReferences;
    const TerrainImportedCell* importedCells;
    size_t importedCellCount;
    const uint32_t* importedReferences;
    size_t importedReferenceCount;
    const uint32_t* importedBoundaryOrder;
    size_t importedBoundaryOrderCount;
    const TerrainImportedBoundarySeed* importedBoundarySeeds;
    size_t importedBoundarySeedCount;
    const TerrainImportedBoundaryGrid* importedBoundaryGrids;
    size_t importedBoundaryGridCount;
    const TerrainImportedBoundaryCell* importedBoundaryCells;
    const uint32_t* importedBoundaryReferences;
    uint8_t nativeReflectLegacyY;
    /* Host-only decoded-input policy; never part of terrain/replay bytes. */
    uint32_t nativePreparedInputVersion;
    /* Render-only borrower of the already loaded immutable opaque source
     * geometry. Physical terrain/cache ownership remains independent. */
    const struct AerialNavigation* importedRenderNavigation;
} TerrainTopology;

/* Returns the required count even if output capacity is insufficient. */
size_t terrainImportedEdgesCollect(const TerrainTopology* topology, const float minimum[2],
                                   const float maximum[2], uint32_t* output, size_t capacity);
struct TerrainSurface;
size_t terrainImportedFiniteFacesCollect(const TerrainTopology* topology,const float minimum[3],
    const float maximum[3],uint32_t* output,size_t capacity);
bool terrainImportedFiniteFaceAllows(const struct TerrainSurface* surface,const TerrainImportedFiniteFace* face,
    const float minimum[3],const float maximum[3]);
bool terrainImportedEdgeClip(const TerrainImportedEdge* edge, float minimumZ, float maximumZ,
                              TerrainPolygon* output);

typedef enum TerrainChunkKind {
    TERRAIN_CHUNK_BRANCHES,
    TERRAIN_CHUNK_SQUARES,
    TERRAIN_CHUNK_POLYGONS,
    TERRAIN_CHUNK_REFERENCES
} TerrainChunkKind;

typedef struct TerrainTopologyChunk {
    TerrainChunkKind kind;
    const void *records;
    size_t count;
} TerrainTopologyChunk;

typedef struct TerrainSurface {
    TerrainTopology *topology;
    float queryMinimum[2];
    float queryMaximum[2];
    float cacheMinimum[2];
    float cacheMaximum[2];
    TerrainPolygon **polygons;
    size_t polygonCapacity;
    /* PAL's160 entries remain inline for stock topology. Imported source
     * ground uses one surface-owned pointer array bounded by its authored
     * polygon count; decoded polygon objects remain owned by the topology. */
    TerrainPolygon *inlinePolygons[TERRAIN_SURFACE_POLYGON_LIMIT];
    size_t polygonCount;
    size_t groundCount;
    size_t barrierCount;
    size_t overheadCount;
    TerrainPolygon *lastGround;
    /* Source mesh.sim contact-layer identity is independent of the PAL
     * material/category and of the optional native lastGround fast cache. */
    uint32_t importedGroundLayer;
    int32_t importedBoundaryOrdinal;
    uint32_t importedBoundaryForward;
} TerrainSurface;

bool terrainImportedLayerAllows(const TerrainSurface* surface,const TerrainPolygon* polygon);
void terrainImportedBoundaryUpdate(TerrainSurface* surface,const float point[3],int32_t forward);
/* Continuous PC advance never globally reseeds an initialized occurrence.
 * Returns whether the point belongs to its current/next/previous window. */
bool terrainImportedBoundaryAdvance(TerrainSurface* surface,const float point[3],int32_t forward);
bool terrainImportedCompartmentAllows(const TerrainSurface* surface,uint32_t compartment);
bool terrainImportedBoundaryEdgeAllows(const TerrainSurface* surface,const TerrainImportedEdge* edge,
    const float minimum[3],const float maximum[3]);

TerrainPolygon *terrainPolygonDecode(TerrainTopology *topology,
                                    TerrainPolygon *polygon,
                                    TerrainEncodedPolygon *encoded);
void terrainPolygonRelease(TerrainTopology *topology, TerrainPolygon *polygon);
bool terrainPolygonContains(const TerrainPolygon *polygon, const float point[4],
                            float *planeDistance);
bool terrainPolygonIntersectSegment(const TerrainPolygon *polygon,
                                    const float first[4], const float second[4],
                                    float intersection[4]);
bool terrainPolygonTestSegment(const TerrainPolygon *polygon, float *closestDistance,
                               const float first[4], const float second[4],
                               const float minimum[4], const float maximum[4],
                               bool twoSided);
void terrainBoundsExpandRadius3(float minimum[4], float maximum[4],
                                const float point[4], float radius);
TerrainTopology *terrainTopologyInitialize(TerrainTopology *topology);
void terrainTopologyInitializeCache(TerrainTopology *topology,
                                    TerrainPolygon *storage, size_t capacity);
void terrainTopologyDispose(TerrainTopology *topology);
bool terrainTopologyLoadChunk(TerrainTopology *topology, const TerrainTopologyChunk *chunk);
bool terrainTopologyUnloadChunk(TerrainTopology *topology, TerrainChunkKind kind);
float terrainTopologySquareCorner(float coordinate);
const TerrainSquare *terrainTopologyFindSquare(const TerrainTopology *topology,
                                              float x, float y, bool nearest);
size_t terrainTopologyCollectSquare(TerrainTopology *topology,
                                    TerrainEncodedPolygon **output, size_t capacity,
                                    const TerrainSquare *square,
                                    const float minimum[2], const float maximum[2]);
size_t terrainTopologyPurgeUnused(TerrainTopology *topology);
TerrainPolygon *terrainTopologyAcquire(TerrainTopology *topology,
                                      TerrainEncodedPolygon *polygon);
void terrainTopologyRelease(TerrainTopology *topology, TerrainPolygon *polygon);
size_t terrainTopologyCollectBounds(TerrainTopology *topology,
                                    TerrainPolygon **output, size_t capacity,
                                    const float minimum[2], const float maximum[2]);
void terrainTopologyReleaseMany(TerrainTopology *topology,
                                TerrainPolygon *const *polygons, size_t count);
TerrainSurface *terrainSurfaceInitialize(TerrainSurface *surface, TerrainTopology *topology);
void terrainSurfaceDispose(TerrainSurface *surface);
void terrainSurfaceReset(TerrainSurface *surface);
void terrainSurfaceUpdate(TerrainSurface *surface, const float point[2],
                          float radius, const float direction[2]);

float terrainSurfaceElevation(TerrainSurface *surface, const float point[4],
                              int32_t *materialIndex, float normal[4], bool *found);
/* Imported candidate query in an already borrowed source player window.
 * Never reseed from the candidate. Caller owns this surface/cache (use a
 * ScopedTerrainSurface when the physical reference must stay immutable). */
float terrainSurfaceElevationInWindow(TerrainSurface *surface,const float point[4],
    int32_t *materialIndex,float normal[4],bool *found);
/* PC airborne-body ground contact: source cell order, actual body height,
 * cached surface and native PC +/-2m selection, independent of PAL floors. */
float terrainSurfaceImportedFlightElevation(TerrainSurface* surface,const float point[4],
    int32_t* materialIndex,float normal[4],bool* found,bool updateWindow,const TerrainSurface* boundaryOwner=nullptr);
bool terrainSurfaceImportedFlightBindGround(TerrainSurface* surface,const float point[4],uint32_t index);
/* Same selected physical ground and retained PCW/layer as the elevation
 * consumer. The pointer borrows immutable imported topology storage. */
const TerrainImportedGround* terrainSurfaceImportedGround(TerrainSurface *surface,const float point[4]);
/* Imported finite solid-paved cross-section, in the borrowed PCW/layer.
 * Bounds are the caller's exact directed AIP half along its unit across axis.
 * Select the connected component nearest the authored outer half-edge;
 * overlapping decks use source height, then source-ground order. Zero-length
 * triangle fans participate in connectivity, never become usable spans.
 * Original solid ground classification22 excludes named NoDrive0. This is
 * a native imported-road adaptation, not a lane-count/one-way source flag.
 * Query is read-only; source0/no positive paved component returns false. */
bool terrainSurfaceImportedPavedSpan(const TerrainSurface* surface,const float anchor[4],
    const float across[2],const float bounds[2],float span[2]);
bool terrainSurfaceHasGround(TerrainSurface *surface, const float point[2]);
/* Query-only borrowed polygons. Imported barriers retain the same explicit
 * compartment/layer/finite-face owners as physical contact. The callback
 * must consume a polygon synchronously; clipped edge polygons are local. */
typedef bool (*TerrainQueryPolygonVisitor)(const TerrainPolygon*,void*);
bool terrainSurfaceVisitQueryPolygons(const TerrainSurface* surface,
    const float reference[4],const float minimum[4],const float maximum[4],
    TerrainQueryPolygonVisitor visitor,void* context);
bool terrainSurfaceIntersectsSegment(const TerrainSurface *surface,
                                     const float first[4], const float second[4],
                                     float radius);
bool terrainSurfaceConstrainSegment(const TerrainSurface *surface, int mode,
                                    bool twoSided, const float first[4],
                                    float second[4], float radius, float extraHeight);
float terrainMaterialNoise(int32_t x, int32_t y);
float terrainMaterialDisplacement(const TerrainMaterial *material,
                                 const float point[4]);

#ifdef __cplusplus
}

namespace hp2 {
// A render query keeps the source selection/order but owns every retained
// polygon reference. Cache misses may replace this private surface without
// changing the wheel-contact cache borrowed at construction.
class ScopedTerrainSurface final {
public:
    explicit ScopedTerrainSurface(const TerrainSurface* source) noexcept;
    ~ScopedTerrainSurface();
    ScopedTerrainSurface(const ScopedTerrainSurface&)=delete;
    ScopedTerrainSurface& operator=(const ScopedTerrainSurface&)=delete;
    TerrainSurface* Get();
private:
    const TerrainSurface* source_{};
    TerrainSurface surface_{};
};
}
#endif


#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fields are named from final-game consumers. This is decoded host data,
 * not a packed console record or a prototype-derived layout. */
typedef struct TrackScenarioDefinition {
    char name[64];
    int8_t courseAvailable;
    int16_t courseIndex;
    int32_t connectionActivationSeconds;
    /* Frontend and gameplay share this one decoded34201 record. The course
     * index above is writable by HighScoreTable::InitStatsTables. */
    int8_t number;
    int8_t baseNumber;
    int8_t routeKind;
    int16_t timeOfDay;
    int32_t nameLanguageIds[2];
    uint32_t policeCharacterKey;
    /* Read by SelectTrackScreen: actual mile/foot labels and conversion
     * branches identify these units; difficulty selects three language IDs. */
    float lengthMiles;
    float elevationFeet[2];
    int32_t difficulty;
    /* InitCars consumes scenario+0x7c after GetTrackInfo. */
    int32_t racerRouteIndex;
    /* Explicit native addon metadata. Absent on every original34201 row;
     * these values are never read from unused console record bytes. */
    uint32_t nativeAddonFlags;
    int32_t nativeVehicleWeightColumn;
} TrackScenarioDefinition;

/* Loaded TRACKB34200 is a separate actual record from the GLOBALB34201
 * array. Only consumed semantic fields are projected; no wire layout is
 * asserted. Audio borrows tireBankName from this retained track owner. */
typedef struct TrackResourceInfo {
    char name[64];
    int8_t number;
    char tireBankName[32];
    /* Actual34200 map transform, consumed by TrackMap1BCA50. */
    float mapOriginX,mapOriginY,mapScale;
    uint16_t mapRotation,startLineRotation,finishLineRotation;
    /* PCT1 addon provider declaration, separate from the original34200. */
    uint32_t nativeAddonFlags;
    uint32_t nativeSkyKeys[3];
    float nativeSkyOffset[3];
    /* PCT1v2 explicit native geometry resource. This host field is not
     * part of PAL34200 and never aliases the original tire sound bank. */
    char nativeGeometryFile[64];
} TrackResourceInfo;

typedef struct TrackLandmark {
    uint32_t key;
    uint32_t authoredValue;
    float position[2];
} TrackLandmark;

/* PRS1 is an explicit PC-source marker transport, separate from the released
 * XY-only34146 wire. This immutable catalogue retains original selectors,
 * full source pose and the source-projected INI police starts. */
typedef struct TrackSourceMarker {
    uint32_t key,ordinal,sourceKind,sourceIndex;
    int32_t tree,event;
    uint32_t flags;
    float position[3],quaternion[4],forward[3];
    int32_t startNode;
} TrackSourceMarker;

typedef struct TrackScenarioCatalog {
    const TrackScenarioDefinition* scenarios;
    size_t scenarioCount;
    const TrackLandmark* landmarks;
    size_t landmarkCount;
    const TrackSourceMarker* sourceMarkers;
    size_t sourceMarkerCount;
    uint32_t pcCourseNumber,pcLayoutNumber;
} TrackScenarioCatalog;

const TrackScenarioDefinition* trackScenarioFind(const TrackScenarioCatalog* catalog, int32_t oneBasedIndex);
const TrackLandmark* trackLandmarkFind(const TrackScenarioCatalog* catalog, uint32_t key, int32_t occurrence);
int32_t trackLandmarkCount(const TrackScenarioCatalog* catalog,uint32_t key);
const TrackLandmark* trackLandmarkFindName(const TrackScenarioCatalog* catalog, const char* name, int32_t occurrence);
const TrackSourceMarker* trackSourceMarkerFind(const TrackScenarioCatalog* catalog,uint32_t key,uint32_t ordinal);
const TrackSourceMarker* trackSourceMarkerFindKind(const TrackScenarioCatalog* catalog,uint32_t kind,uint32_t index);

struct TerrainSurface;
int32_t carCameraTerrainOccludes(struct TerrainSurface* surface,const float first[4],const float second[4]);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus



#include <cstdint>
#include <vector>

namespace hp2 {

/* Immutable Windows resource-frame adaptation for an imported PC course.
 * Legacy converted geometry maps raw graphics to(z,-x,y), whose displayed
 * handedness is the PC mirrored course. Ordinary PC courses reflect that
 * legacy native Y axis; the explicit mirrored mode retains it. This value
 * belongs to the actual GameFlow track phase and is borrowed by its files.
 * Identity preserves stock coordinates; versioned flags explicitly select
 * the imported runtime views and legacy replay pose domains. */
struct NativeTrackWorldFrame final {
    bool reflectLegacyY{};
    bool nativeTrafficHandedness{true};
    // The PC Mirror computation group is independent of the coordinate
    // conjugation: default/standalone identity is not a mirrored race.
    bool sourceMirrored{};
    // Derived ground samples satisfy the native route editor's4..24m
    // contract. Old replay pose IDs explicitly request the sparse view.
    bool nativeDenseGround{true};
    // Native24 consumes connected PS2 guidance prepared from the PC graph.
    // Standalone/legacy readers opt in explicitly; GameFlow owns live setup.
    bool nativePreparedPaths{};
    // Native25 arrangement2 corrects the unreflected prepared bank side.
    // Native24 arrangement0/1 retains its recorded group/pose domain.
    bool nativeConditionalTrafficFrame{true};
    // Native26 may select explicitly authored addon traffic input. Older
    // recordings retain the original table carried by the same resource.
    bool nativeAuthoredTrafficWaypoints{true};
    // Immutable host load policy from the actual native replay version.
    // Appended after the original bool fields to preserve aggregate callers.
    std::uint32_t nativePreparedInputVersion{62};
    void Point(float* value) const noexcept {if(reflectLegacyY)value[1]=-value[1];}
    void Vector(float* value) const noexcept {Point(value);}
    void Bounds(float* minimum,float* maximum) const noexcept {
        if(reflectLegacyY){const float low=minimum[1];minimum[1]=-maximum[1];maximum[1]=-low;}
    }
    void Rotation(float* matrix) const noexcept {
        if(reflectLegacyY)for(unsigned column=0;column<3;++column)
            for(unsigned row=0;row<3;++row)if((column==1)!=(row==1))matrix[column*3+row]=-matrix[column*3+row];
    }
    void Matrix(float* matrix) const noexcept {
        if(reflectLegacyY)for(unsigned column=0;column<4;++column)
            for(unsigned row=0;row<4;++row)if((column==1)!=(row==1))matrix[column*4+row]=-matrix[column*4+row];
    }
    void Quaternion(float* value) const noexcept {
        if(reflectLegacyY){value[0]=-value[0];value[2]=-value[2];}
    }
    std::uint16_t Heading(std::uint16_t value) const noexcept {
        return reflectLegacyY?static_cast<std::uint16_t>(0u-value):value;
    }
};

/* Retained typed34130..34133 storage for the same topology owner. */
class TerrainData final {
public:
    explicit TerrainData(const std::vector<std::uint8_t>& trackBundle,
                         std::size_t cacheCapacity = 1024,const NativeTrackWorldFrame& frame={});
    ~TerrainData();
    TerrainData(const TerrainData&) = delete;
    TerrainData& operator=(const TerrainData&) = delete;
    TerrainTopology& Topology() noexcept { return topology_; }
    std::size_t PolygonCount() const noexcept { return polygons_.size(); }

private:
    std::vector<TerrainBranch> branches_;
    std::vector<TerrainSquare> squares_;
    std::vector<TerrainEncodedPolygon> polygons_;
    std::vector<std::uint16_t> references_;
    std::vector<TerrainPolygon> cache_;
    std::vector<TerrainImportedEdge> importedEdges_;
    std::vector<TerrainImportedFiniteFace> importedFiniteFaces_;
    std::vector<TerrainImportedCell> importedFiniteCells_;
    std::vector<std::uint32_t> importedFiniteReferences_;
    std::vector<TerrainImportedGround> importedGround_;
    std::vector<TerrainImportedStatic> importedStatics_;
    std::vector<TerrainImportedCell> sourceStaticCells_;
    std::vector<std::uint32_t> sourceStaticReferences_;
    std::vector<TerrainImportedCell> importedCells_;
    std::vector<std::uint32_t> importedReferences_;
    std::vector<std::uint32_t> importedBoundaryOrder_;
    std::vector<TerrainImportedBoundarySeed> importedBoundarySeeds_;
    std::vector<TerrainImportedBoundaryGrid> importedBoundaryGrids_;
    std::vector<TerrainImportedBoundaryCell> importedBoundaryCells_;
    std::vector<std::uint32_t> importedBoundaryReferences_;
    TerrainTopology topology_{};
};

// Shared checked PC-provider decoder. These fields are an explicit native
// asset binding, not additional recovered PAL metadata or World state.
void DecodeNativeTrackProvider(const std::uint8_t* data,std::size_t bytes,TrackResourceInfo& output);

// Explicit addon authoring metadata in native landmark records. This is a
// host data contract; the original stock track/controller has no such flag.
bool TrackHasNativeTrafficWaypoints(const std::vector<std::uint8_t>& track);
// Native addon transport: V2 permits ordinary inserted traffic controls;
// the original table remains the exact owner for earlier recordings.
std::uint32_t TrackNativeTrafficWaypointVersion(const std::vector<std::uint8_t>& track);

class TrackScenarioData final {
public:
    explicit TrackScenarioData(const std::vector<std::uint8_t>& track,const NativeTrackWorldFrame& frame={});
    TrackScenarioData(const TrackScenarioData&) = delete;
    TrackScenarioData& operator=(const TrackScenarioData&) = delete;
    const TrackScenarioCatalog& Catalog() const noexcept { return catalog_; }
    const std::vector<TrackScenarioDefinition>& Records() const noexcept { return scenarios_; }
    std::vector<TrackScenarioDefinition>& MutableRecords() noexcept { return scenarios_; }
    const std::vector<std::uint8_t>& Authored() const noexcept { return authored_; }
    const NativeTrackWorldFrame& WorldFrame() const noexcept {return worldFrame_;}
    const TrackScenarioDefinition* Find(std::int32_t index) const noexcept { return trackScenarioFind(&catalog_, index); }
    const TrackResourceInfo* CurrentInfo() const noexcept {return hasCurrentInfo_ ? &currentInfo_ : nullptr;}
    void LoadAdditionalScenarios(const std::vector<std::uint8_t>& bundle);

private:
    NativeTrackWorldFrame worldFrame_{};
    std::vector<std::uint8_t> authored_;
    std::vector<TrackScenarioDefinition> scenarios_;
    std::vector<TrackLandmark> landmarks_;
    std::vector<TrackSourceMarker> sourceMarkers_;
    TrackScenarioCatalog catalog_{};
    TrackResourceInfo currentInfo_{};
    bool hasCurrentInfo_{};
};

}

#endif
#endif
