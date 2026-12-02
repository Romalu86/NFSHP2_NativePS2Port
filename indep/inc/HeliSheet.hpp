#ifndef NFSHP2_INDEP_INC_HELISHEET_HPP
#define NFSHP2_INDEP_INC_HELISHEET_HPP

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Authored airborne-road corridor polygons are independent of the authoritative
 * wheel/contact terrain. Height queries retain the original triangulation. */
typedef struct AerialNavigationPolygon {
    float vertices[4][4];
    float minimumX, maximumX;
    int8_t vertexCount;
    uint8_t flags;
} AerialNavigationPolygon;

/* PHG1 retains the PC's linked zero-width air paths. These are not fabricated
 * HeliSheet polygons; Chopper borrows the immutable source provider. */
typedef struct AerialSourceNode {
    float position[3],leftWidth,rightWidth,preference,speed,arcDistance;
} AerialSourceNode;
typedef struct AerialSourceSection {
    uint32_t sourceIndex,firstNode,nodeCount,endpoints[2];
    float length,authoredValue;
    uint32_t initialUseCount,junctions[2];
} AerialSourceSection;
typedef struct AerialSourceProjection {
    uint32_t section,segment;
    float fraction,arcDistance,position[3],speed;
} AerialSourceProjection;

/* Native imported-path adaptation of the PC previous/current/following
 * references. Only stable source indices enter native replay24. */
typedef struct AerialSourceCursor {
    int32_t previousSection,previousDirection,currentSection,currentDirection;
    int32_t currentSegment;
    float fraction;
    int32_t nextSection,nextDirection;
} AerialSourceCursor;

typedef struct AerialNavigation {
    AerialNavigationPolygon* polygons;
    int16_t count;
    int16_t recent[3];
    float minimumX, maximumX, maximumSpan;
    int16_t bins[256];
    const AerialSourceSection* sourceSections;
    const AerialSourceNode* sourceNodes;
    uint32_t sourceSectionCount,sourceNodeCount,sourceJunctionCount;
    struct TerrainSurface* sourceGround;
    const struct TrackRoute* sourceGroundRoute;
    const struct AerialSourceGeometry* sourceGeometry;
    /* Immutable labels derived only from the retained PHG junctions. */
    const uint32_t* sourceComponents;
} AerialNavigation;

void aerialNavigationBind(AerialNavigation* navigation, AerialNavigationPolygon* polygons, int16_t count);
void aerialNavigationPolygonInitialize(AerialNavigationPolygon* polygon, const float vertices[4][4],
                                       int32_t count, uint8_t flags);
int32_t aerialNavigationContains(const AerialNavigationPolygon* polygon, const float point[2]);
float aerialNavigationHeight(const AerialNavigationPolygon* polygon, const float point[2]);
void aerialNavigationBuildLookup(AerialNavigation* navigation);
int32_t aerialNavigationQuery(AerialNavigation* navigation, const float point[2], float* height, uint32_t* flags);
/* Actual finite SIM/opaque support only. The imported AIP ribbon is route
 * guidance and is deliberately excluded from this physical-height query.
 * Existing aerialNavigationQuery retains its versioned ribbon behaviour. */
int32_t aerialNavigationSourcePhysicalQuery(AerialNavigation* navigation,const float point[2],
    float* height,uint32_t* flags);
/* Finite imported obstacle support along an actual requested XY segment.
 * requiredHeight=max(support+5.5-risePerDistance*distance), with the witness
 * retained below. supportHeight and maximumHeight already include the same
 * existing5.5 clearance. Kind0 is opaque source geometry, kind1 source SIM.
 * Native callers supply their existing climb/speed operands.
 * This is a centre-segment observation, not a rotor/body clearance proof. */
typedef struct AerialSupportSweep {
    float requiredHeight,supportHeight,distance,maximumHeight;
    float position[2];
    uint32_t sourceKind,sourceFace;
} AerialSupportSweep;
int32_t aerialNavigationSourceSweep(const AerialNavigation* navigation,const float from[2],
    const float to[2],float risePerDistance,AerialSupportSweep* result);
/* Native33 obstacle admission uses the actual finite3D flight segment.
 * A vertical wall is an obstruction at its own height, not a new floor at
 * the top of the wall. This query neither moves nor acquires a path owner. */
int32_t aerialNavigationSourceSegmentClear(const AerialNavigation* navigation,
    const float from[3],const float to[3]);
/* Native35 uses the aircraft's existing physical PCW/layer owner. The
 * borrowed surface is never advanced or mutated by this finite traversal;
 * legacy global queries above retain their original resource domain. */
int32_t aerialNavigationSourceSegmentClearInContext(const AerialNavigation* navigation,
    const struct TerrainSurface* surface,const float from[3],const float to[3]);
/* Nearest finite source SIM/opaque surface hit vertically BELOW the actual
 * body. A roof above the body and a zero-area vertical wall are not floors.
 * Result supportHeight includes the original5.5m contact clearance;
 * distance is the physical body-to-surface distance, never a PHG height. */
int32_t aerialNavigationSourceContactBelow(const AerialNavigation* navigation,
    const float point[3],AerialSupportSweep* result);
/* Finite opaque landscape fallback ONLY, after the same aircraft's actual
 * SIM query has no floor. Above-body/signed SIM contact remains owned by
 * terrainSurfaceElevation, never by a global highest-below triangle scan. */
int32_t aerialNavigationSourceContactBelowInContext(const AerialNavigation* navigation,
    const struct TerrainSurface* surface,const float point[3],AerialSupportSweep* result);
/* Observation of the SAME finite admission traversal. Returns its first
 * blocking face and exact segment parameter, without moving/clearing it. */
int32_t aerialNavigationSourceSegmentHit(const AerialNavigation* navigation,
    const float from[3],const float to[3],double* parameter,uint32_t* sourceFace,uint32_t* sourceKind,
    double vertices[9],double plane[4]);
/* Nearest finite world-ground/cliff crossing. Surface crossings from below
 * are excluded; a roof above an underpass is not a new altitude command. */
int32_t aerialNavigationSourceGroundCrossing(const AerialNavigation* navigation,
    const float from[3],const float to[3],double* parameter,double vertices[9],double plane[4]);
int32_t aerialNavigationSourceProject(const AerialNavigation* navigation,const float point[3],
    AerialSourceProjection* projection);
int32_t aerialNavigationSourceRoute(const AerialNavigation* navigation,const float from[3],
    const float to[3],float lookahead,AerialSourceProjection* goal);
void aerialNavigationSourceCursorReset(AerialSourceCursor* cursor);
int32_t aerialNavigationSourceCursorValid(const AerialNavigation* navigation,const AerialSourceCursor* cursor);
int32_t aerialNavigationSourceAcquire(const AerialNavigation* navigation,const float point[3],
    const float forward[2],AerialSourceCursor* cursor);
int32_t aerialNavigationSourceUpdate(const AerialNavigation* navigation,const float point[3],
    AerialSourceCursor* cursor);
int32_t aerialNavigationSourceOwnedSample(const AerialNavigation* navigation,const AerialSourceCursor* cursor,
    const float point[2],AerialSourceProjection* projection);
/* Position-aware flight lookup preserves the current connected path's XYZ
 * layer at bridges/crossings. It does not acquire a different component. */
int32_t aerialNavigationSourceOwnedPosition(const AerialNavigation* navigation,const AerialSourceCursor* cursor,
    const float point[3],AerialSourceProjection* projection);
/* Finite authored ground-road ribbon for native attack admission. Airborne
 * navigation validity alone does not make a point an attack work sheet. */
int32_t aerialNavigationSourceRoadQuery(const AerialNavigation* navigation,const float point[2],float* height);
int32_t aerialNavigationSourcePlan(const AerialNavigation* navigation,AerialSourceCursor* cursor,
    const float to[3],float lookahead,AerialSourceProjection* goal);
enum {
    AERIAL_SOURCE_PLAN_INVALID=0,
    AERIAL_SOURCE_PLAN_PLANNED=1,
    AERIAL_SOURCE_PLAN_UNREACHABLE=2
};
/* Native28 pursuit admission. An unreachable target leaves both output
 * owners unchanged so the caller can retain its native ground-flight goal.
 * The legacy planner above keeps its original terminal continuation. */
int32_t aerialNavigationSourcePlanPursuit(const AerialNavigation* navigation,AerialSourceCursor* cursor,
    const float to[3],float lookahead,AerialSourceProjection* goal);
/* Native33 binds PC sample_target to its real body position. The existing
 * legacy planner above retains its old projected-arc sampling contract. */
int32_t aerialNavigationSourcePlanPursuitAtPosition(const AerialNavigation* navigation,AerialSourceCursor* cursor,
    const float position[3],const float to[3],float lookahead,AerialSourceProjection* goal);
/* PC height lookahead follows the already selected current/following links.
 * Sampling never changes the flight cursor or chooses another component. */
int32_t aerialNavigationSourceFlightLookahead(const AerialNavigation* navigation,const AerialSourceCursor* cursor,
    const float position[3],float lookahead,AerialSourceProjection* goal);

#ifdef __cplusplus
}
#include <cstdint>
#include <array>
#include <vector>
#include <memory>
#include "indep/inc/Track.hpp"

namespace hp2 {
class SceneryResources;
class EcstasyFrame;
// Render-call scratch, shared by one car's sun/contact receiver queries.
// Copy only immutable draw admission values; never retain the frame or an
// address in its growing command vector. Strip identity is compared only.
class AerialSourceRenderAdmission final {
public:
    AerialSourceRenderAdmission(const EcstasyFrame& frame,std::int32_t view);
    AerialSourceRenderAdmission(const AerialSourceRenderAdmission&)=delete;
    AerialSourceRenderAdmission& operator=(const AerialSourceRenderAdmission&)=delete;
    bool Allows(const void* strip,const std::array<float,16>& matrix,std::uint32_t triangleEnd) const;
private:
    struct Entry {const void* strip{};std::array<float,16> matrix{};std::uint64_t disabled{};};
    std::vector<Entry> entries_;
};
/* Render-only receivers borrow the already decoded immutable opaque scene.
 * SIM still owns physical contact, its PCW occurrence and its layer. */
struct AerialSourceRenderFace {
    std::array<std::array<float,3>,3> vertices;
    std::array<double,4> plane;
    std::uint32_t sourceFace;
};
void aerialNavigationSourceRenderReceivers(const AerialNavigation* navigation,
    const TerrainSurface* surface,const TerrainPolygon* physical,
    const float minimum[2],const float maximum[2],std::vector<AerialSourceRenderFace>& output,
    const AerialSourceRenderAdmission* activeScene=nullptr);
class AerialNavigationData final {
public:
    explicit AerialNavigationData(const std::vector<std::uint8_t>& track,const NativeTrackWorldFrame& frame={},
        TerrainTopology* sourceTerrain=nullptr,const TrackRoute* sourceRoute=nullptr,
        const SceneryResources* sourceScenery=nullptr);
    ~AerialNavigationData();
    AerialNavigationData(const AerialNavigationData&)=delete;
    AerialNavigationData& operator=(const AerialNavigationData&)=delete;
    AerialNavigation& Native() noexcept { return navigation_; }
    std::size_t SourceObstacleFaceCount() const noexcept;
private:
    std::unique_ptr<AerialSourceGeometry> sourceGeometry_;
    std::vector<AerialNavigationPolygon> polygons_;
    std::vector<AerialSourceSection> sourceSections_;
    std::vector<AerialSourceNode> sourceNodes_;
    std::vector<std::uint32_t> sourceComponents_;
    AerialNavigation navigation_{};
    TerrainSurface sourceGround_{};
};
}

#endif
#endif
